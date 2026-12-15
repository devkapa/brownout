//! The full-matrix path's dense backend (W6-A1; classic
//! `src/sim/engine/mna.ts`, ported line for line): a row-major `n x n`
//! matrix plus right-hand side, solved by equilibrated LU with partial
//! pivoting. Used below [`super::SPARSE_BACKEND_THRESHOLD`] unknowns.
//!
//! This is not [`crate::lu`], the partition solver's LU: that one fails on
//! the first zero pivot (the partition contract's `-4`), while the full
//! path has to carry on through a rank-deficient MNA system the way classic
//! does: equilibrate rows then columns, skip a pivot at or below half an
//! ulp of 1 (rank loss), back-substitute that variable to zero, and report
//! it through [`SolveInfo`] together with the backward error against the
//! original unscaled matrix. The factorisation is reused only while the
//! matrix is exactly the one that was factorised.

use super::{js_max, js_min, typed_index, SolveInfo, RESIDUAL_SCALE_FLOOR};

struct Factorization {
    lu: Vec<f64>,
    row_scale: Vec<f64>,
    col_scale: Vec<f64>,
    pivots: Vec<usize>,
    pivot_tolerance: f64,
    rank: usize,
    min_scaled_pivot: f64,
}

/// Classic's `MNA`.
pub struct DenseMna {
    size: usize,
    g: Vec<f64>,
    b: Vec<f64>,
    /// Diagnostics for the most recent factorise or solve.
    pub last_solve_info: SolveInfo,
    factorization: Option<Factorization>,
    factorized_matrix: Option<Vec<f64>>,
    base: Option<(Vec<f64>, Vec<f64>)>,
    matrix_dirty: bool,
    /// Fresh factorisations; never affects validity.
    pub factorization_count: u64,
    /// Solves that reused the stored factorisation on an exact restamp.
    pub factorization_reuse_count: u64,
}

impl DenseMna {
    pub fn new(size: usize) -> Self {
        DenseMna {
            size,
            g: vec![0.0; size * size],
            b: vec![0.0; size],
            last_solve_info: SolveInfo::default(),
            factorization: None,
            factorized_matrix: None,
            base: None,
            matrix_dirty: true,
            factorization_count: 0,
            factorization_reuse_count: 0,
        }
    }

    pub fn size(&self) -> usize {
        self.size
    }

    pub fn clear(&mut self) {
        self.g.fill(0.0);
        self.b.fill(0.0);
        self.matrix_dirty = true;
    }

    /// `G[row * n + col] += val`. Classic writes a flat typed array, so a
    /// pair whose flat index is not an integer inside the array is a no-op
    /// there, and an out-of-range pair that lands inside aliases another
    /// cell; both are kept, so the two backends agree on every input.
    pub fn add(&mut self, row: f64, col: f64, val: f64) {
        if let Some(i) = typed_index(row * self.size as f64 + col, self.g.len()) {
            self.g[i] += val;
        }
        self.matrix_dirty = true;
    }

    pub fn add_b(&mut self, row: f64, val: f64) {
        if let Some(i) = typed_index(row, self.size) {
            self.b[i] += val;
        }
    }

    /// Save the current matrix and RHS as the per-topology stamp base.
    pub fn capture_base(&mut self) {
        self.base = Some((self.g.clone(), self.b.clone()));
    }

    /// Restore the base (or zeros, with none captured) before an overlay.
    pub fn reset_to_base(&mut self) {
        match &self.base {
            Some((g, b)) => {
                self.g.copy_from_slice(g);
                self.b.copy_from_slice(b);
            }
            None => {
                self.g.fill(0.0);
                self.b.fill(0.0);
            }
        }
        self.matrix_dirty = true;
    }

    /// Solve `G x = b` with the stamped right-hand side.
    pub fn solve(&mut self) -> Vec<f64> {
        let rhs = self.b.clone();
        self.solve_with(&rhs)
    }

    /// Solve `G x = rhs`, reusing the factorisation while `G` is unchanged.
    /// `Err` (classic's `RangeError`) when `rhs` is not `n` long.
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
        if self.factorization.is_none() || (self.matrix_dirty && !self.matrix_matches_factorized()) {
            self.factor();
        } else if self.matrix_dirty {
            self.matrix_dirty = false;
            self.factorization_reuse_count += 1;
        }
        let factor = self.factorization.as_ref().expect("factorised above");

        let mut work = vec![0.0f64; n];
        for row in 0..n {
            work[row] = rhs[row] * factor.row_scale[row];
        }
        for col in 0..n {
            let pivot_row = factor.pivots[col];
            if pivot_row != col {
                work.swap(col, pivot_row);
            }
        }
        for row in 0..n {
            let mut sum = work[row];
            for col in 0..row {
                sum -= factor.lu[row * n + col] * work[col];
            }
            work[row] = sum;
        }
        let mut x = vec![0.0f64; n];
        for row in (0..n).rev() {
            let mut sum = work[row];
            for col in row + 1..n {
                sum -= factor.lu[row * n + col] * work[col];
            }
            let pivot = factor.lu[row * n + row];
            work[row] = if pivot.abs() <= factor.pivot_tolerance { 0.0 } else { sum / pivot };
            x[row] = factor.col_scale[row] * work[row];
        }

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
        for row in 0..n {
            let mut ax = 0.0f64;
            for col in 0..n {
                let a = self.g[row * n + col];
                max_matrix = js_max(max_matrix, a.abs());
                ax += a * x[col];
            }
            let rhs_value = rhs[row];
            max_rhs = js_max(max_rhs, rhs_value.abs());
            max_residual = js_max(max_residual, (ax - rhs_value).abs());
            if !ax.is_finite() || !rhs_value.is_finite() {
                non_finite = true;
            }
        }
        let residual_scale = js_max(max_matrix * max_x + max_rhs, RESIDUAL_SCALE_FLOOR);
        let relative_residual = max_residual / residual_scale;
        if !relative_residual.is_finite() {
            non_finite = true;
        }
        self.last_solve_info = SolveInfo {
            singular: factor.rank < n,
            ill_conditioned: factor.min_scaled_pivot > 0.0 && factor.min_scaled_pivot < 1e-12,
            rank: factor.rank,
            min_scaled_pivot: factor.min_scaled_pivot,
            relative_residual,
            non_finite,
        };
        x
    }

    fn factor(&mut self) {
        self.factorization_count += 1;
        let n = self.size;
        let mut lu = vec![0.0f64; n * n];
        let mut row_scale = vec![0.0f64; n];
        let mut col_scale = vec![0.0f64; n];

        for row in 0..n {
            let mut max = 0.0f64;
            for col in 0..n {
                max = js_max(max, self.g[row * n + col].abs());
            }
            let scale = if max > 0.0 && max.is_finite() { 1.0 / max } else { 1.0 };
            row_scale[row] = scale;
            for col in 0..n {
                lu[row * n + col] = self.g[row * n + col] * scale;
            }
        }
        for col in 0..n {
            let mut max = 0.0f64;
            for row in 0..n {
                max = js_max(max, lu[row * n + col].abs());
            }
            col_scale[col] = if max > 0.0 && max.is_finite() { 1.0 / max } else { 1.0 };
            for row in 0..n {
                lu[row * n + col] *= col_scale[col];
            }
        }

        let mut pivots = vec![0usize; n];
        let pivot_tolerance = f64::EPSILON / 2.0;
        let mut rank = 0usize;
        let mut min_scaled_pivot = f64::INFINITY;
        for col in 0..n {
            let mut pivot_row = col;
            let mut max_val = lu[col * n + col].abs();
            for row in col + 1..n {
                let value = lu[row * n + col].abs();
                if value > max_val {
                    max_val = value;
                    pivot_row = row;
                }
            }
            pivots[col] = pivot_row;
            if pivot_row != col {
                for k in 0..n {
                    lu.swap(col * n + k, pivot_row * n + k);
                }
            }
            let pivot = lu[col * n + col];
            let abs_pivot = pivot.abs();
            if abs_pivot <= pivot_tolerance || !abs_pivot.is_finite() {
                continue;
            }
            rank += 1;
            min_scaled_pivot = js_min(min_scaled_pivot, abs_pivot);
            for row in col + 1..n {
                let multiplier = lu[row * n + col] / pivot;
                lu[row * n + col] = multiplier;
                for k in col + 1..n {
                    lu[row * n + k] -= multiplier * lu[col * n + k];
                }
            }
        }
        let min_scaled_pivot_out = if min_scaled_pivot.is_finite() { min_scaled_pivot } else { 0.0 };
        self.factorization = Some(Factorization {
            lu,
            row_scale,
            col_scale,
            pivots,
            pivot_tolerance,
            rank,
            min_scaled_pivot: min_scaled_pivot_out,
        });
        match &mut self.factorized_matrix {
            Some(m) if m.len() == self.g.len() => m.copy_from_slice(&self.g),
            _ => self.factorized_matrix = Some(self.g.clone()),
        }
        self.matrix_dirty = false;
        self.last_solve_info = SolveInfo {
            singular: rank < n,
            ill_conditioned: min_scaled_pivot < 1e-12,
            rank,
            min_scaled_pivot: min_scaled_pivot_out,
            relative_residual: 0.0,
            non_finite: false,
        };
    }

    /// Exact numeric guard: a stale LU is never reused on a changed matrix
    /// (NaN matches NaN, so a poisoned matrix does not refactor forever).
    fn matrix_matches_factorized(&self) -> bool {
        let Some(previous) = &self.factorized_matrix else { return false };
        if previous.len() != self.g.len() {
            return false;
        }
        self.g
            .iter()
            .zip(previous)
            .all(|(&current, &cached)| current == cached || (current.is_nan() && cached.is_nan()))
    }
}
