//! Approximate minimum degree ordering on a quotient graph (W6-A1, plan
//! row "Full-matrix path"; classic `src/sim/engine/amd-ordering.ts`, ported
//! line for line). After Amestoy, Davis and Duff ("An Approximate Minimum
//! Degree Ordering Algorithm", SIAM J. Matrix Anal. Appl. 17(4), 1996) and the
//! SuiteSparse AMD reference implementation.
//!
//! The quotient graph replaces the explicit fill edges of classical minimum
//! degree with elements: eliminating pivot p turns it into an element whose
//! variable list L_p is the union of p's surviving variable neighbours and the
//! variable lists of the elements adjacent to p, which are absorbed in the
//! same step. The pieces are classic's, one for one: approximate external
//! degrees by the three-way bound, element and aggressive absorption,
//! supervariable detection by hash then exact comparison, mass elimination,
//! and dense-row deferral (alpha = 10) for hub rows.
//!
//! Determinism and tie-breaks are classic's exactly (the order is a pure
//! function of the pattern, and the core's order equals classic's for the
//! same input, which `test/core/full-linear-classic.test.ts` checks): the
//! initial degree lists are linked in descending index order, L_p is sorted
//! ascending before it is scanned, hash chains are built ascending so a
//! merged set's representative is its lowest index, and each pivot's update
//! relinks in descending index order.
//!
//! The postcondition (the order is a permutation) is checked on every call;
//! a violation is an `Err`, never a scrambled order.

/// Live principal variable: belongs to a degree list, nv > 0.
const ST_VAR: u8 = 0;
/// Live element: an eliminated pivot's clique list.
const ST_ELEM: u8 = 1;
/// Dead: absorbed element, merged variable, mass-eliminated or emitted pivot.
const ST_DEAD: u8 = 2;
/// Dense variable deferred to the tail of the order (never enters the graph).
const ST_DENSE: u8 = 3;

/// An AMD elimination order for the symmetric pattern given as a
/// deduplicated CSR adjacency WITHOUT self-edges (`adj_ptr` has `n + 1`
/// entries, `adj_idx` at least `adj_ptr[n]`). `order[k]` is the vertex
/// eliminated at step `k`. Duplicate entries are a precondition violation
/// that only inflates degrees: the order still comes back a permutation.
pub fn amd_order(n: usize, adj_ptr: &[i32], adj_idx: &[i32]) -> Result<Vec<i32>, String> {
    let mut order = vec![0i32; n];
    if n == 0 {
        return Ok(order);
    }
    let nnz = adj_ptr[n] as usize;

    // One pooled workspace for every adjacency and element list; see
    // classic's note on the live-memory bound (nnz + n always suffices after
    // a compaction, the extra quarter makes compactions rare).
    let mut iw = vec![0i32; nnz + n + 16 + (nnz >> 2)];
    iw[..nnz].copy_from_slice(&adj_idx[..nnz]);
    let mut pfree = nnz;

    let mut pe = vec![0i32; n];
    let mut len = vec![0i32; n];
    let mut elen = vec![0i32; n];
    let mut nv = vec![0i32; n];
    let mut deg = vec![0i32; n];
    let mut status = vec![ST_VAR; n];
    let mut w_val = vec![0i32; n];
    let mut w_gen = vec![0i32; n];
    let mut mark = vec![0i32; n];
    let mut head = vec![-1i32; n];
    let mut next = vec![-1i32; n];
    let mut prev = vec![-1i32; n];
    let mut hash_bucket = vec![-1i32; n];
    let mut hash_next = vec![0i32; n];
    let mut hash_of = vec![-1i32; n];
    let mut sv_next = vec![-1i32; n];
    let mut sv_tail = vec![0i32; n];
    let mut mass_buf = vec![0i32; n];
    let mut gen: i32 = 0;
    let mut mark_gen: i32 = 0;

    for v in 0..n {
        pe[v] = adj_ptr[v];
        len[v] = adj_ptr[v + 1] - adj_ptr[v];
        deg[v] = len[v];
        nv[v] = 1;
        sv_tail[v] = v as i32;
    }

    // Dense-row deferral (reference AMD, alpha = 10).
    let dense_threshold = f64::max(16.0, 10.0 * (n as f64).sqrt());
    let mut live_vars: i64 = 0;
    let mut n_elim: i64 = 0;
    for v in 0..n {
        if (len[v] as f64) > dense_threshold {
            status[v] = ST_DENSE;
            nv[v] = 0;
            pe[v] = -1;
            len[v] = 0;
            n_elim += 1;
        } else {
            live_vars += 1;
        }
    }

    fn link(v: usize, d: usize, head: &mut [i32], next: &mut [i32], prev: &mut [i32]) {
        prev[v] = -1;
        next[v] = head[d];
        if head[d] >= 0 {
            prev[head[d] as usize] = v as i32;
        }
        head[d] = v as i32;
    }
    fn unlink(v: usize, d: usize, head: &mut [i32], next: &mut [i32], prev: &mut [i32]) {
        if prev[v] >= 0 {
            next[prev[v] as usize] = next[v];
        } else {
            head[d] = next[v];
        }
        if next[v] >= 0 {
            prev[next[v] as usize] = prev[v];
        }
    }
    for v in (0..n).rev() {
        if status[v] == ST_VAR {
            link(v, deg[v] as usize, &mut head, &mut next, &mut prev);
        }
    }

    // Mark-and-slide compaction (the reference implementation's sentinel
    // trick), as classic's `compactPool`.
    fn compact_pool(n: usize, iw: &mut [i32], pfree: &mut usize, pe: &mut [i32], len: &[i32], status: &[u8]) {
        for v in 0..n {
            let st = status[v];
            if (st == ST_VAR || st == ST_ELEM) && len[v] > 0 {
                let start = pe[v] as usize;
                pe[v] = iw[start];
                iw[start] = -(v as i32) - 2;
            }
        }
        let mut src = 0usize;
        let mut dst = 0usize;
        while src < *pfree {
            let x = iw[src];
            src += 1;
            if x <= -2 {
                let v = (-x - 2) as usize;
                iw[dst] = pe[v];
                pe[v] = dst as i32;
                dst += 1;
                let rest = len[v] - 1;
                for _ in 0..rest {
                    iw[dst] = iw[src];
                    dst += 1;
                    src += 1;
                }
            }
        }
        *pfree = dst;
    }

    let mut out_count = 0usize;
    // A write past the end is dropped (as classic's typed-array store is) and
    // still counted, so an over-emitting bug reaches the postcondition below
    // instead of a panic.
    fn emit(v: i32, order: &mut [i32], out_count: &mut usize, sv_next: &[i32]) {
        let mut m = v;
        while m >= 0 {
            if let Some(slot) = order.get_mut(*out_count) {
                *slot = m;
            }
            *out_count += 1;
            m = sv_next[m as usize];
        }
    }

    let mut min_deg = 0usize;
    while live_vars > 0 {
        // ---- Pivot selection: minimum approximate degree, lowest index ----
        while min_deg < n && head[min_deg] < 0 {
            min_deg += 1;
        }
        if min_deg >= n {
            break; // unreachable; the postcondition reports if not
        }
        let p = head[min_deg] as usize;
        unlink(p, deg[p] as usize, &mut head, &mut next, &mut prev);
        live_vars -= 1;
        let nv_pivot = nv[p];
        n_elim += nv_pivot as i64;

        // ---- Build the pivot element L_p ----------------------------------
        let needed = live_vars as usize;
        if pfree + needed > iw.len() {
            compact_pool(n, &mut iw, &mut pfree, &mut pe, &len, &status);
            if pfree + needed > iw.len() {
                let grown = usize::max(iw.len() * 2, pfree + needed);
                iw.resize(grown, 0);
            }
        }
        let pme = pfree;
        nv[p] = -nv_pivot;
        let p_start = pe[p] as usize;
        let p_elen = elen[p] as usize;
        let p_len = len[p] as usize;
        for t in 0..p_elen {
            let e = iw[p_start + t] as usize;
            if status[e] != ST_ELEM {
                continue;
            }
            let e_start = pe[e] as usize;
            let e_len = len[e] as usize;
            for q in 0..e_len {
                let j = iw[e_start + q] as usize;
                if nv[j] > 0 {
                    unlink(j, deg[j] as usize, &mut head, &mut next, &mut prev);
                    nv[j] = -nv[j];
                    iw[pfree] = j as i32;
                    pfree += 1;
                }
            }
            status[e] = ST_DEAD;
            pe[e] = -1;
        }
        for t in p_elen..p_len {
            let j = iw[p_start + t] as usize;
            if nv[j] > 0 {
                unlink(j, deg[j] as usize, &mut head, &mut next, &mut prev);
                nv[j] = -nv[j];
                iw[pfree] = j as i32;
                pfree += 1;
            }
        }
        let lp_len = pfree - pme;
        status[p] = ST_DEAD;
        pe[p] = -1;
        if lp_len == 0 {
            emit(p as i32, &mut order, &mut out_count, &sv_next);
            continue;
        }
        status[p] = ST_ELEM;
        pe[p] = pme as i32;
        len[p] = lp_len as i32;
        elen[p] = 0;
        iw[pme..pfree].sort_unstable();
        let lp_end = pme + lp_len;

        // ---- Pass 1: set counters w[e] = |L_e \ L_p| in weight units ------
        gen += 1;
        for idx in pme..lp_end {
            let i = iw[idx] as usize;
            let i_start = pe[i] as usize;
            let i_elen = elen[i] as usize;
            for t in 0..i_elen {
                let e = iw[i_start + t] as usize;
                if status[e] != ST_ELEM {
                    continue;
                }
                if w_gen[e] != gen {
                    w_gen[e] = gen;
                    w_val[e] = deg[e];
                }
                w_val[e] += nv[i];
            }
        }

        // ---- Pass 2: approximate degrees, list compaction, mass elimination
        let mut mass_count = 0usize;
        for idx in pme..lp_end {
            let i = iw[idx] as usize;
            let p1 = pe[i] as usize;
            let i_elen = elen[i] as usize;
            let i_len = len[i] as usize;
            let mut pdst = p1;
            let mut esum: i64 = 0;
            let mut hash: usize = 0;
            for t in 0..i_elen {
                let e = iw[p1 + t] as usize;
                if status[e] != ST_ELEM {
                    continue;
                }
                let we = w_val[e];
                if we == 0 {
                    status[e] = ST_DEAD;
                    pe[e] = -1;
                } else {
                    esum += we as i64;
                    hash = (hash + e) % n;
                    iw[pdst] = e as i32;
                    pdst += 1;
                }
            }
            let kept_elems = pdst - p1;
            let mut asum: i64 = 0;
            for t in i_elen..i_len {
                let j = iw[p1 + t] as usize;
                if nv[j] > 0 {
                    asum += nv[j] as i64;
                    hash = (hash + j) % n;
                    iw[pdst] = j as i32;
                    pdst += 1;
                }
            }
            let kept_vars = pdst - p1 - kept_elems;
            // Insert p at the head of the element part in O(1) (classic's
            // note: at least one source entry died, so the list still fits).
            if kept_vars > 0 {
                iw[pdst] = iw[p1 + kept_elems];
                iw[p1 + kept_elems] = if kept_elems > 0 { iw[p1] } else { p as i32 };
                if kept_elems > 0 {
                    iw[p1] = p as i32;
                }
            } else {
                iw[pdst] = if kept_elems > 0 { iw[p1] } else { p as i32 };
                if kept_elems > 0 {
                    iw[p1] = p as i32;
                }
            }
            elen[i] = (kept_elems + 1) as i32;
            len[i] = (kept_elems + 1 + kept_vars) as i32;
            let d_ext = esum + asum;
            if d_ext == 0 {
                status[i] = ST_DEAD;
                pe[i] = -1;
                n_elim += -nv[i] as i64;
                nv[i] = 0;
                live_vars -= 1;
                mass_buf[mass_count] = i as i32;
                mass_count += 1;
            } else {
                deg[i] = i64::min(deg[i] as i64, d_ext) as i32;
                hash_of[i] = hash as i32;
            }
        }

        // ---- Pass 3: supervariable detection over the survivors -----------
        for idx in (pme..lp_end).rev() {
            let i = iw[idx] as usize;
            if nv[i] >= 0 {
                continue;
            }
            let b = hash_of[i] as usize;
            hash_next[i] = hash_bucket[b];
            hash_bucket[b] = i as i32;
        }
        if mark_gen >= 0x7fff_fff0 {
            mark.fill(0);
            mark_gen = 0;
        }
        for idx in pme..lp_end {
            let first = iw[idx] as usize;
            if nv[first] >= 0 || hash_of[first] < 0 {
                continue;
            }
            let b = hash_of[first] as usize;
            let mut anchor = hash_bucket[b];
            hash_bucket[b] = -1;
            while anchor >= 0 {
                let a = anchor as usize;
                hash_of[a] = -1;
                let mut cand = hash_next[a];
                if cand >= 0 {
                    mark_gen += 1;
                    let g = mark_gen;
                    let a_start = pe[a] as usize;
                    let a_elen = elen[a];
                    let a_len = len[a];
                    for t in 0..a_len as usize {
                        mark[iw[a_start + t] as usize] = g;
                    }
                    let mut cand_prev = a;
                    while cand >= 0 {
                        let c = cand as usize;
                        let cand_next = hash_next[c];
                        let mut same = elen[c] == a_elen && len[c] == a_len;
                        if same {
                            let c_start = pe[c] as usize;
                            for t in 0..a_len as usize {
                                if mark[iw[c_start + t] as usize] != g {
                                    same = false;
                                    break;
                                }
                            }
                        }
                        if same {
                            nv[a] += nv[c];
                            nv[c] = 0;
                            status[c] = ST_DEAD;
                            pe[c] = -1;
                            hash_of[c] = -1;
                            live_vars -= 1;
                            let tail = sv_tail[a] as usize;
                            sv_next[tail] = c as i32;
                            sv_tail[a] = sv_tail[c];
                            hash_next[cand_prev] = cand_next;
                        } else {
                            cand_prev = c;
                        }
                        cand = cand_next;
                    }
                }
                anchor = hash_next[a];
            }
        }

        // ---- Finalize: element weight, degrees, degree-list relinks -------
        let mut degme: i32 = 0;
        for idx in pme..lp_end {
            let i = iw[idx] as usize;
            if nv[i] < 0 {
                degme += -nv[i];
            }
        }
        deg[p] = degme;
        if degme == 0 {
            status[p] = ST_DEAD;
            pe[p] = -1;
        }
        let n_left = n as i64 - n_elim;
        for idx in (pme..lp_end).rev() {
            let i = iw[idx] as usize;
            if nv[i] >= 0 {
                continue;
            }
            let nvi = -nv[i];
            nv[i] = nvi;
            let mut d = i64::min(deg[i] as i64 + degme as i64 - nvi as i64, n_left - nvi as i64);
            if d < 0 {
                d = 0;
            }
            deg[i] = d as i32;
            link(i, d as usize, &mut head, &mut next, &mut prev);
            if (d as usize) < min_deg {
                min_deg = d as usize;
            }
        }

        emit(p as i32, &mut order, &mut out_count, &sv_next);
        for t in 0..mass_count {
            emit(mass_buf[t], &mut order, &mut out_count, &sv_next);
        }
    }

    // Dense rows come last, in index order.
    for v in 0..n {
        if status[v] == ST_DENSE {
            emit(v as i32, &mut order, &mut out_count, &sv_next);
        }
    }

    if out_count != n {
        return Err(format!("amdOrder: emitted {out_count} of {n} vertices"));
    }
    let mut seen = vec![false; n];
    for &v in &order {
        if v < 0 || v as usize >= n || seen[v as usize] {
            return Err("amdOrder: output is not a permutation".to_string());
        }
        seen[v as usize] = true;
    }
    Ok(order)
}
