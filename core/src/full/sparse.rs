//! The full-matrix path's sparse backend (W6-A1; classic
//! `src/sim/engine/sparse-mna.ts`, ported line for line):
//! pattern-persistent stamp slots compiled to CSC, the quotient-graph AMD
//! column preorder ([`super::amd`]), and left-looking Gilbert-Peierls LU with
//! threshold partial pivoting on the equilibrated matrix.
//!
//! The observable contract is the dense backend's ([`super::dense`]): the
//! same [`SolveInfo`], the same counters, the same base and overlay, the
//! same singular handling and residual validation in original units. The
//! numbers differ from dense by roundoff only (another elimination order);
//! the backward error is the cross-backend oracle.
//!
//! Value-only restamps (every Newton iteration) take the numeric-only
//! refactorisation fast path: while the pattern is unchanged and the last
//! factorisation was clean (threshold pivoting, full rank, growth under the
//! limit), the stored pivot order and L/U column patterns are replayed with
//! no reachability DFS. Guards inside the replay (pivot tolerance,
//! degradation against the fresh column maximum, running growth) abandon it
//! and rerun the full pass with fresh pivoting, so the fast path only ever
//! trades time, never stability.

use super::amd::amd_order;
use super::{js_max, js_min, SolveInfo, RESIDUAL_SCALE_FLOOR};
use std::collections::BTreeMap;

/// Same acceptance threshold as the dense backend.
const PIVOT_TOLERANCE: f64 = f64::EPSILON / 2.0;
/// SPICE-style threshold pivoting: keep the structural diagonal whenever it
/// is within 1e-3 of the column's best candidate.
const DIAGONAL_PREFERENCE: f64 = 1e-3;
/// Element-growth bound for the threshold-pivoted factorisation; above it
/// the pass reruns with pure partial pivoting.
const GROWTH_LIMIT: f64 = 1e6;
/// Abandon a replay when the stored pivot falls below this fraction of the
/// fresh column maximum.
const REFACTOR_PIVOT_DEGRADATION: f64 = 1e-6;
/// A solve whose validated backward error exceeds this retires the stored
/// pivot order (the engine's acceptance gate).
const REFACTOR_RESIDUAL_LIMIT: f64 = 1e-8;

/// Grow to at least `needed` entries, doubling to amortise (classic's
/// `growInt32` / `growFloat64`: the new tail is zero).
fn grow<T: Copy + Default>(arr: &mut Vec<T>, needed: usize) {
    if arr.len() >= needed {
        return;
    }
    let next = usize::max(usize::max(arr.len() * 2, needed), 256);
    arr.resize(next, T::default());
}

/// Classic's `SparseMNA`.
pub struct SparseMna {
    size: usize,
    /// Diagnostics for the most recent factorise or solve.
    pub last_solve_info: SolveInfo,
    /// Every numeric pass, full or replayed.
    pub factorization_count: u64,
    /// Solves that reused the stored factorisation on an exact restamp.
    pub factorization_reuse_count: u64,
    /// Numeric-only replays (a subset of `factorization_count`).
    pub refactorization_count: u64,

    // Stamp storage: append-only slots, never reordered.
    slot_index: BTreeMap<usize, usize>,
    slot_row: Vec<i32>,
    slot_col: Vec<i32>,
    values: Vec<f64>,
    slot_count: usize,
    b: Vec<f64>,
    pattern_dirty: bool,
    matrix_dirty: bool,

    // Base/overlay snapshot.
    base_slot_count: i64,
    base_values: Option<Vec<f64>>,
    base_rhs: Option<Vec<f64>>,

    // Symbolic analysis.
    col_ptr: Vec<i32>,
    csc_row_idx: Vec<i32>,
    slot_to_csc: Vec<i32>,
    csc_val: Vec<f64>,
    col_order: Vec<i32>,

    // Numeric factorisation.
    has_factorization: bool,
    refactor_eligible: bool,
    row_scale: Vec<f64>,
    col_scale: Vec<f64>,
    prow: Vec<i32>,
    pinv: Vec<i32>,
    l_col_ptr: Vec<i32>,
    l_rows: Vec<i32>,
    l_vals: Vec<f64>,
    l_count: usize,
    u_col_ptr: Vec<i32>,
    u_rows: Vec<i32>,
    u_vals: Vec<f64>,
    u_count: usize,
    u_diag: Vec<f64>,
    f_rank: usize,
    f_min_scaled_pivot: f64,
    last_factorized_values: Option<Vec<f64>>,

    // Scratch.
    mark: Vec<i32>,
    mark_gen: i32,
    dfs_node: Vec<i32>,
    dfs_edge: Vec<i32>,
    reach: Vec<i32>,
    x_work: Vec<f64>,
    solve_w: Vec<f64>,
    solve_y: Vec<f64>,
    ax_scratch: Vec<f64>,
}

impl SparseMna {
    pub fn new(size: usize) -> Self {
        SparseMna {
            size,
            last_solve_info: SolveInfo::default(),
            factorization_count: 0,
            factorization_reuse_count: 0,
            refactorization_count: 0,
            slot_index: BTreeMap::new(),
            slot_row: vec![0; 256],
            slot_col: vec![0; 256],
            values: vec![0.0; 256],
            slot_count: 0,
            b: vec![0.0; size],
            pattern_dirty: true,
            matrix_dirty: true,
            base_slot_count: -1,
            base_values: None,
            base_rhs: None,
            col_ptr: vec![0; size + 1],
            csc_row_idx: Vec::new(),
            slot_to_csc: Vec::new(),
            csc_val: Vec::new(),
            col_order: vec![0; size],
            has_factorization: false,
            refactor_eligible: false,
            row_scale: vec![0.0; size],
            col_scale: vec![0.0; size],
            prow: vec![0; size],
            pinv: vec![0; size],
            l_col_ptr: vec![0; size + 1],
            l_rows: vec![0; 256],
            l_vals: vec![0.0; 256],
            l_count: 0,
            u_col_ptr: vec![0; size + 1],
            u_rows: vec![0; 256],
            u_vals: vec![0.0; 256],
            u_count: 0,
            u_diag: vec![0.0; size],
            f_rank: 0,
            f_min_scaled_pivot: 0.0,
            last_factorized_values: None,
            mark: vec![0; size],
            mark_gen: 0,
            dfs_node: vec![0; size],
            dfs_edge: vec![0; size],
            reach: vec![0; size],
            x_work: vec![0.0; size],
            solve_w: vec![0.0; size],
            solve_y: vec![0.0; size],
            ax_scratch: vec![0.0; size],
        }
    }

    pub fn size(&self) -> usize {
        self.size
    }

    /// Zero values and RHS but keep the discovered pattern.
    pub fn clear(&mut self) {
        self.values[..self.slot_count].fill(0.0);
        self.b.fill(0.0);
        self.matrix_dirty = true;
    }

    /// Accumulate into slot `(row, col)`, minting it on first touch. An
    /// index outside `[0, n)` (NaN included) is dropped; a fractional one is
    /// truncated toward zero first, as classic's `row | 0`.
    pub fn add(&mut self, row: f64, col: f64, val: f64) {
        let n = self.size as f64;
        if !(row >= 0.0 && row < n && col >= 0.0 && col < n) {
            return;
        }
        let r = row as usize;
        let c = col as usize;
        let key = r * self.size + c;
        if let Some(&slot) = self.slot_index.get(&key) {
            self.values[slot] += val;
        } else {
            let s = self.slot_count;
            grow(&mut self.slot_row, s + 1);
            grow(&mut self.slot_col, s + 1);
            grow(&mut self.values, s + 1);
            self.slot_row[s] = r as i32;
            self.slot_col[s] = c as i32;
            self.values[s] = val;
            self.slot_index.insert(key, s);
            self.slot_count = s + 1;
            self.pattern_dirty = true;
        }
        self.matrix_dirty = true;
    }

    /// `b[row] += val`; outside `[0, n)` or not an integer, a no-op (as
    /// classic's typed-array store).
    pub fn add_b(&mut self, row: f64, val: f64) {
        if row < 0.0 || row >= self.size as f64 {
            return;
        }
        if let Some(i) = super::typed_index(row, self.size) {
            self.b[i] += val;
        }
    }

    pub fn capture_base(&mut self) {
        self.base_slot_count = self.slot_count as i64;
        self.base_values = Some(self.values[..self.slot_count].to_vec());
        self.base_rhs = Some(self.b.clone());
    }

    /// The append-only slot watermark (classic's `patternCheckpoint`).
    pub fn pattern_checkpoint(&self) -> usize {
        self.slot_count
    }

    /// Drop every slot appended after `checkpoint`, never into the captured
    /// base; invalidates the symbolic analysis and the stored factors.
    pub fn restore_pattern_checkpoint(&mut self, checkpoint: usize) {
        let floor = i64::max(self.base_slot_count, 0) as usize;
        if checkpoint < floor || checkpoint >= self.slot_count {
            return;
        }
        for slot in checkpoint..self.slot_count {
            let key = self.slot_row[slot] as usize * self.size + self.slot_col[slot] as usize;
            self.slot_index.remove(&key);
        }
        self.slot_count = checkpoint;
        self.pattern_dirty = true;
        self.matrix_dirty = true;
        self.has_factorization = false;
        self.refactor_eligible = false;
        self.last_factorized_values = None;
    }

    /// Drop the pivot-replay and exact-values reuse memory.
    pub fn invalidate_factorization(&mut self) {
        self.has_factorization = false;
        self.refactor_eligible = false;
        self.last_factorized_values = None;
        self.matrix_dirty = true;
    }

    /// Restore the base; overlay slots stay in the pattern at zero.
    pub fn reset_to_base(&mut self) {
        match (&self.base_values, &self.base_rhs) {
            (Some(values), Some(rhs)) if self.base_slot_count >= 0 => {
                let base = self.base_slot_count as usize;
                self.values[..values.len()].copy_from_slice(values);
                if base < self.slot_count {
                    self.values[base..self.slot_count].fill(0.0);
                }
                self.b.copy_from_slice(rhs);
            }
            _ => {
                self.values[..self.slot_count].fill(0.0);
                self.b.fill(0.0);
            }
        }
        self.matrix_dirty = true;
    }

    pub fn solve(&mut self) -> Vec<f64> {
        let rhs = self.b.clone();
        self.solve_with(&rhs)
    }

    /// Solve `G x = rhs`, reusing the factorisation while the values are
    /// exactly those factorised. `Err` (classic's `RangeError`) when `rhs` is
    /// not `n` long.
    pub fn solve_rhs(&mut self, rhs: &[f64]) -> Result<Vec<f64>, String> {
        let n = self.size;
        if n == 0 {
            return Ok(Vec::new());
        }
        if rhs.len() != n {
            return Err(format!("MNA RHS length {} does not match matrix size {}", rhs.len(), n));
        }
        Ok(self.solve_with(rhs))
    }

    fn solve_with(&mut self, rhs: &[f64]) -> Vec<f64> {
        let n = self.size;
        if n == 0 {
            return Vec::new();
        }
        if !self.has_factorization || (self.matrix_dirty && !self.matrix_matches_factorized()) {
            self.factorize();
        } else if self.matrix_dirty {
            self.matrix_dirty = false;
            self.factorization_reuse_count += 1;
        }

        let w = &mut self.solve_w;
        for row in 0..n {
            w[row] = rhs[row] * self.row_scale[row];
        }

        // Forward substitution through unit-diagonal L in pivot-step order,
        // indexed by original rows.
        let y = &mut self.solve_y;
        for k in 0..n {
            let pivot_row = self.prow[k];
            if pivot_row < 0 {
                y[k] = 0.0;
                continue;
            }
            let value = w[pivot_row as usize];
            y[k] = value;
            for p in self.l_col_ptr[k] as usize..self.l_col_ptr[k + 1] as usize {
                w[self.l_rows[p] as usize] -= self.l_vals[p] * value;
            }
        }

        // Column-oriented back substitution through U in step coordinates.
        let mut x = vec![0.0f64; n];
        for k in (0..n).rev() {
            let pivot = self.u_diag[k];
            let z = if pivot.abs() <= PIVOT_TOLERANCE { 0.0 } else { y[k] / pivot };
            y[k] = z;
            for p in self.u_col_ptr[k] as usize..self.u_col_ptr[k + 1] as usize {
                y[self.u_rows[p] as usize] -= self.u_vals[p] * z;
            }
            let original_col = self.col_order[k] as usize;
            x[original_col] = self.col_scale[original_col] * z;
        }

        // Residual validation in original units over the slots.
        let ax = &mut self.ax_scratch;
        ax.fill(0.0);
        let mut max_matrix = 0.0f64;
        let mut max_x = 0.0f64;
        let mut max_rhs = 0.0f64;
        let mut max_residual = 0.0f64;
        let mut non_finite = false;
        for col in 0..n {
            max_x = js_max(max_x, x[col].abs());
            if !x[col].is_finite() {
                non_finite = true;
            }
        }
        for s in 0..self.slot_count {
            let a = self.values[s];
            max_matrix = js_max(max_matrix, a.abs());
            ax[self.slot_row[s] as usize] += a * x[self.slot_col[s] as usize];
        }
        for row in 0..n {
            let rhs_value = rhs[row];
            max_rhs = js_max(max_rhs, rhs_value.abs());
            max_residual = js_max(max_residual, (ax[row] - rhs_value).abs());
            if !ax[row].is_finite() || !rhs_value.is_finite() {
                non_finite = true;
            }
        }
        let residual_scale = js_max(max_matrix * max_x + max_rhs, RESIDUAL_SCALE_FLOOR);
        let relative_residual = max_residual / residual_scale;
        if !relative_residual.is_finite() {
            non_finite = true;
        }
        self.last_solve_info = SolveInfo {
            singular: self.f_rank < n,
            ill_conditioned: self.f_min_scaled_pivot > 0.0 && self.f_min_scaled_pivot < 1e-12,
            rank: self.f_rank,
            min_scaled_pivot: self.f_min_scaled_pivot,
            relative_residual,
            non_finite,
        };
        // Residual backstop feeding the fast path (a NaN retires it too).
        if !(relative_residual <= REFACTOR_RESIDUAL_LIMIT) {
            self.refactor_eligible = false;
        }
        x
    }

    /// Element-wise comparison against the factorised values; slots minted
    /// since then match while they hold an exact zero.
    fn matrix_matches_factorized(&self) -> bool {
        let Some(previous) = &self.last_factorized_values else { return false };
        if previous.len() > self.slot_count {
            return false;
        }
        if self.values[previous.len()..self.slot_count].iter().any(|&v| v != 0.0) {
            return false;
        }
        previous
            .iter()
            .zip(&self.values)
            .all(|(&cached, &current)| current == cached || (current.is_nan() && cached.is_nan()))
    }

    /// Compile the slot pattern to CSC and compute the AMD column preorder.
    fn rebuild_symbolic(&mut self) {
        let n = self.size;
        let nnz = self.slot_count;
        let col_ptr = &mut self.col_ptr;
        col_ptr.fill(0);
        for s in 0..nnz {
            col_ptr[self.slot_col[s] as usize + 1] += 1;
        }
        for col in 0..n {
            col_ptr[col + 1] += col_ptr[col];
        }
        if self.csc_row_idx.len() < nnz {
            let capacity = usize::max(usize::max(nnz, self.csc_row_idx.len() * 2), 256);
            self.csc_row_idx = vec![0; capacity];
            self.slot_to_csc = vec![0; capacity];
            self.csc_val = vec![0.0; capacity];
        }
        let mut cursor: Vec<i32> = col_ptr[..n].to_vec();
        for s in 0..nnz {
            let c = self.slot_col[s] as usize;
            let pos = cursor[c] as usize;
            cursor[c] += 1;
            self.csc_row_idx[pos] = self.slot_row[s];
            self.slot_to_csc[s] = pos as i32;
        }

        self.compute_column_order();

        // Always-on guard: a non-bijective order would scramble the
        // factorisation's coordinates.
        let mut seen = vec![false; n];
        for k in 0..n {
            let col = self.col_order[k];
            assert!(
                col >= 0 && (col as usize) < n && !seen[col as usize],
                "SparseMNA: column ordering is not a permutation"
            );
            seen[col as usize] = true;
        }
        self.pattern_dirty = false;
        self.refactor_eligible = false;
    }

    /// AMD over the deduplicated symmetric pattern of `A + A^T`, no
    /// self-edges.
    fn compute_column_order(&mut self) {
        let n = self.size;
        let nnz = self.slot_count;
        if n == 0 {
            return;
        }
        let mut raw_deg = vec![0i32; n];
        for s in 0..nnz {
            let r = self.slot_row[s] as usize;
            let c = self.slot_col[s] as usize;
            if r != c {
                raw_deg[r] += 1;
                raw_deg[c] += 1;
            }
        }
        let mut raw_ptr = vec![0i32; n + 1];
        for v in 0..n {
            raw_ptr[v + 1] = raw_ptr[v] + raw_deg[v];
        }
        let mut raw_idx = vec![0i32; raw_ptr[n] as usize];
        let mut cursor: Vec<i32> = raw_ptr[..n].to_vec();
        for s in 0..nnz {
            let r = self.slot_row[s] as usize;
            let c = self.slot_col[s] as usize;
            if r != c {
                raw_idx[cursor[r] as usize] = c as i32;
                cursor[r] += 1;
                raw_idx[cursor[c] as usize] = r as i32;
                cursor[c] += 1;
            }
        }
        let mut adj_ptr = vec![0i32; n + 1];
        let mut adj_idx = vec![0i32; raw_ptr[n] as usize];
        let mut stamp = vec![0i32; n];
        let mut out = 0usize;
        for v in 0..n {
            adj_ptr[v] = out as i32;
            let g = v as i32 + 1;
            for t in raw_ptr[v] as usize..raw_ptr[v + 1] as usize {
                let w = raw_idx[t] as usize;
                if stamp[w] != g {
                    stamp[w] = g;
                    adj_idx[out] = w as i32;
                    out += 1;
                }
            }
        }
        adj_ptr[n] = out as i32;
        // The pattern built here is valid CSR by construction, so the
        // ordering's postcondition cannot fail; if it ever did, that is the
        // same broken invariant the permutation guard above refuses.
        let order = amd_order(n, &adj_ptr, &adj_idx).expect("SparseMNA: column ordering is not a permutation");
        self.col_order.copy_from_slice(&order);
    }

    fn next_mark_gen(&mut self) -> i32 {
        self.mark_gen += 1;
        if self.mark_gen == 0x7fff_ffff {
            self.mark.fill(0);
            self.mark_gen = 1;
        }
        self.mark_gen
    }

    /// Depth-first reachability over the partial L from one root of
    /// `A(:, j)`, finished vertices written topologically into `reach` from
    /// `reach_top` downward. Explicit stacks, no recursion.
    fn dfs_reach(&mut self, root: usize, gen: i32, mut reach_top: usize) -> usize {
        let mut head: isize = 0;
        self.dfs_node[0] = root as i32;
        self.mark[root] = gen;
        self.dfs_edge[0] = if self.pinv[root] >= 0 { self.l_col_ptr[self.pinv[root] as usize] } else { 0 };
        while head >= 0 {
            let h = head as usize;
            let node = self.dfs_node[h] as usize;
            let step = self.pinv[node];
            let end = if step >= 0 { self.l_col_ptr[step as usize + 1] } else { 0 };
            let mut p = self.dfs_edge[h];
            let mut descended = false;
            while p < end {
                let child = self.l_rows[p as usize] as usize;
                p += 1;
                if self.mark[child] != gen {
                    self.dfs_edge[h] = p;
                    head += 1;
                    let hh = head as usize;
                    self.dfs_node[hh] = child as i32;
                    self.mark[child] = gen;
                    self.dfs_edge[hh] =
                        if self.pinv[child] >= 0 { self.l_col_ptr[self.pinv[child] as usize] } else { 0 };
                    descended = true;
                    break;
                }
            }
            if descended {
                continue;
            }
            reach_top -= 1;
            self.reach[reach_top] = node as i32;
            head -= 1;
        }
        reach_top
    }

    /// One numeric pass: equilibrate, then replay the stored pivot order or
    /// run the threshold-pivoted elimination (rerun with pure partial
    /// pivoting when growth shows the diagonal preference destabilised it).
    fn factorize(&mut self) {
        self.factorization_count += 1;
        if self.pattern_dirty {
            self.rebuild_symbolic();
        }
        let n = self.size;
        let nnz = self.slot_count;
        self.equilibrate_and_scatter();

        if self.refactor_eligible && self.refactor() {
            self.refactorization_count += 1;
        } else {
            let growth = self.eliminate(true);
            if growth.is_finite() && growth > GROWTH_LIMIT {
                self.eliminate(false);
                self.refactor_eligible = false;
            } else {
                self.refactor_eligible = self.f_rank == n && growth.is_finite();
            }
        }

        self.has_factorization = true;
        match &mut self.last_factorized_values {
            Some(v) if v.len() == nnz => v.copy_from_slice(&self.values[..nnz]),
            _ => self.last_factorized_values = Some(self.values[..nnz].to_vec()),
        }
        self.matrix_dirty = false;
        self.last_solve_info = SolveInfo {
            singular: self.f_rank < n,
            ill_conditioned: self.f_min_scaled_pivot > 0.0 && self.f_min_scaled_pivot < 1e-12,
            rank: self.f_rank,
            min_scaled_pivot: self.f_min_scaled_pivot,
            relative_residual: 0.0,
            non_finite: false,
        };
    }

    /// Recompute the equilibration scales and scatter the equilibrated
    /// values into their CSC positions.
    fn equilibrate_and_scatter(&mut self) {
        let n = self.size;
        let nnz = self.slot_count;
        let row_scale = &mut self.row_scale;
        row_scale.fill(0.0);
        for s in 0..nnz {
            let row = self.slot_row[s] as usize;
            row_scale[row] = js_max(row_scale[row], self.values[s].abs());
        }
        for scale in row_scale.iter_mut().take(n) {
            let max = *scale;
            let inv = 1.0 / max;
            *scale = if max > 0.0 && max.is_finite() { if inv.is_finite() { inv } else { f64::MAX } } else { 1.0 };
        }
        let col_scale = &mut self.col_scale;
        col_scale.fill(0.0);
        for s in 0..nnz {
            let col = self.slot_col[s] as usize;
            col_scale[col] = js_max(col_scale[col], (self.values[s] * row_scale[self.slot_row[s] as usize]).abs());
        }
        for scale in col_scale.iter_mut().take(n) {
            let max = *scale;
            let inv = 1.0 / max;
            *scale = if max > 0.0 && max.is_finite() { if inv.is_finite() { inv } else { f64::MAX } } else { 1.0 };
        }
        for s in 0..nnz {
            self.csc_val[self.slot_to_csc[s] as usize] =
                self.values[s] * row_scale[self.slot_row[s] as usize] * col_scale[self.slot_col[s] as usize];
        }
    }

    /// Numeric-only refactorisation over the stored pivot order and L/U
    /// patterns. `false` abandons it (the caller reruns the full pass).
    fn refactor(&mut self) -> bool {
        let n = self.size;
        let mut min_scaled_pivot = f64::INFINITY;
        let mut growth = 0.0f64;
        for k in 0..n {
            let j = self.col_order[k] as usize;
            let u_start = self.u_col_ptr[k] as usize;
            let u_end = self.u_col_ptr[k + 1] as usize;
            let l_start = self.l_col_ptr[k] as usize;
            let l_end = self.l_col_ptr[k + 1] as usize;
            let pivot_row = self.prow[k] as usize;

            for q in u_start..u_end {
                self.x_work[self.prow[self.u_rows[q] as usize] as usize] = 0.0;
            }
            self.x_work[pivot_row] = 0.0;
            for q in l_start..l_end {
                self.x_work[self.l_rows[q] as usize] = 0.0;
            }
            for t in self.col_ptr[j] as usize..self.col_ptr[j + 1] as usize {
                self.x_work[self.csc_row_idx[t] as usize] = self.csc_val[t];
            }
            for q in u_start..u_end {
                let step = self.u_rows[q] as usize;
                let value = self.x_work[self.prow[step] as usize];
                self.u_vals[q] = value;
                let magnitude = value.abs();
                if magnitude > growth {
                    growth = magnitude;
                }
                for t in self.l_col_ptr[step] as usize..self.l_col_ptr[step + 1] as usize {
                    self.x_work[self.l_rows[t] as usize] -= self.l_vals[t] * value;
                }
            }
            let pivot_value = self.x_work[pivot_row];
            let abs_pivot = pivot_value.abs();
            let mut column_max = abs_pivot;
            for q in l_start..l_end {
                let a = self.x_work[self.l_rows[q] as usize].abs();
                if a > column_max {
                    column_max = a;
                }
            }
            if column_max > growth {
                growth = column_max;
            }
            if !(abs_pivot > PIVOT_TOLERANCE) || !abs_pivot.is_finite() {
                return false;
            }
            if abs_pivot < REFACTOR_PIVOT_DEGRADATION * column_max {
                return false;
            }
            if growth > GROWTH_LIMIT {
                return false;
            }
            if abs_pivot < min_scaled_pivot {
                min_scaled_pivot = abs_pivot;
            }
            self.u_diag[k] = pivot_value;
            for q in l_start..l_end {
                self.l_vals[q] = self.x_work[self.l_rows[q] as usize] / pivot_value;
            }
        }
        self.f_rank = n;
        self.f_min_scaled_pivot = if min_scaled_pivot.is_finite() { min_scaled_pivot } else { 0.0 };
        true
    }

    /// One left-looking Gilbert-Peierls pass over the preordered columns.
    /// Returns the largest intermediate magnitude (the growth factor).
    fn eliminate(&mut self, prefer_diagonal: bool) -> f64 {
        let n = self.size;
        self.pinv.fill(-1);
        self.prow.fill(-1);
        self.x_work.fill(0.0);
        self.l_count = 0;
        self.u_count = 0;
        self.l_col_ptr[0] = 0;
        self.u_col_ptr[0] = 0;
        let mut rank = 0usize;
        let mut min_scaled_pivot = f64::INFINITY;
        let mut growth = 0.0f64;

        for k in 0..n {
            let j = self.col_order[k] as usize;
            let col_start = self.col_ptr[j] as usize;
            let col_end = self.col_ptr[j + 1] as usize;

            let gen = self.next_mark_gen();
            let mut reach_top = n;
            for p in col_start..col_end {
                let row = self.csc_row_idx[p] as usize;
                if self.mark[row] != gen {
                    reach_top = self.dfs_reach(row, gen, reach_top);
                }
            }

            for idx in reach_top..n {
                self.x_work[self.reach[idx] as usize] = 0.0;
            }
            for p in col_start..col_end {
                self.x_work[self.csc_row_idx[p] as usize] = self.csc_val[p];
            }
            for idx in reach_top..n {
                let node = self.reach[idx] as usize;
                let step = self.pinv[node];
                if step < 0 {
                    continue;
                }
                let xi = self.x_work[node];
                for p in self.l_col_ptr[step as usize] as usize..self.l_col_ptr[step as usize + 1] as usize {
                    self.x_work[self.l_rows[p] as usize] -= self.l_vals[p] * xi;
                }
            }

            let mut max_abs = 0.0f64;
            let mut max_row: i64 = -1;
            for idx in reach_top..n {
                let row = self.reach[idx] as usize;
                if self.pinv[row] >= 0 {
                    continue;
                }
                let a = self.x_work[row].abs();
                if a > max_abs {
                    max_abs = a;
                    max_row = row as i64;
                }
            }
            let mut pivot_row = max_row;
            if prefer_diagonal
                && max_row >= 0
                && self.mark[j] == gen
                && self.pinv[j] < 0
                && self.x_work[j].abs() >= DIAGONAL_PREFERENCE * max_abs
            {
                pivot_row = j as i64;
            }
            if max_abs > growth {
                growth = max_abs;
            }

            let pattern_size = n - reach_top;
            if self.u_count + pattern_size > self.u_rows.len() {
                grow(&mut self.u_rows, self.u_count + pattern_size);
                grow(&mut self.u_vals, self.u_count + pattern_size);
            }
            if self.l_count + pattern_size > self.l_rows.len() {
                grow(&mut self.l_rows, self.l_count + pattern_size);
                grow(&mut self.l_vals, self.l_count + pattern_size);
            }

            for idx in reach_top..n {
                let row = self.reach[idx] as usize;
                let step = self.pinv[row];
                if step >= 0 {
                    let entry = self.x_work[row];
                    self.u_rows[self.u_count] = step;
                    self.u_vals[self.u_count] = entry;
                    self.u_count += 1;
                    let magnitude = entry.abs();
                    if magnitude > growth {
                        growth = magnitude;
                    }
                }
            }

            let pivot_value = if pivot_row >= 0 { self.x_work[pivot_row as usize] } else { 0.0 };
            let abs_pivot = pivot_value.abs();
            if abs_pivot > PIVOT_TOLERANCE && abs_pivot.is_finite() {
                let pr = pivot_row as usize;
                rank += 1;
                min_scaled_pivot = js_min(min_scaled_pivot, abs_pivot);
                self.pinv[pr] = k as i32;
                self.prow[k] = pr as i32;
                self.u_diag[k] = pivot_value;
                for idx in reach_top..n {
                    let row = self.reach[idx] as usize;
                    if self.pinv[row] >= 0 {
                        continue;
                    }
                    self.l_rows[self.l_count] = row as i32;
                    self.l_vals[self.l_count] = self.x_work[row] / pivot_value;
                    self.l_count += 1;
                }
            } else {
                self.prow[k] = -1;
                self.u_diag[k] = 0.0;
            }
            self.l_col_ptr[k + 1] = self.l_count as i32;
            self.u_col_ptr[k + 1] = self.u_count as i32;
        }
        self.f_rank = rank;
        self.f_min_scaled_pivot = if min_scaled_pivot.is_finite() { min_scaled_pivot } else { 0.0 };
        growth
    }
}
