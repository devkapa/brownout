//! The full path's linear backends on their own (W6-A1). The host runs
//! classic's four suites on them through the `full-test` exports
//! (test/core/suites/linear/); these are the native checks `cargo test`
//! keeps without a wasm host.

use super::amd::amd_order;
use super::dense::DenseMna;
use super::sparse::SparseMna;
use super::{backend_for, Backend, BackendMode, LinearSystem, SPARSE_BACKEND_THRESHOLD};

fn csr(n: usize, edges: &[(usize, usize)]) -> (Vec<i32>, Vec<i32>) {
    let mut nbr: Vec<Vec<usize>> = vec![Vec::new(); n];
    for &(a, b) in edges {
        if a == b {
            continue;
        }
        if !nbr[a].contains(&b) {
            nbr[a].push(b);
        }
        if !nbr[b].contains(&a) {
            nbr[b].push(a);
        }
    }
    let mut ptr = vec![0i32; n + 1];
    let mut idx = Vec::new();
    for v in 0..n {
        idx.extend(nbr[v].iter().map(|&w| w as i32));
        ptr[v + 1] = idx.len() as i32;
    }
    (ptr, idx)
}

/// Fill of the elimination game on `order` (independent of the ordering's
/// own bookkeeping).
fn elimination_fill(n: usize, ptr: &[i32], idx: &[i32], order: &[i32]) -> usize {
    let mut adj: Vec<std::collections::BTreeSet<usize>> = vec![Default::default(); n];
    for v in 0..n {
        for t in ptr[v] as usize..ptr[v + 1] as usize {
            adj[v].insert(idx[t] as usize);
        }
    }
    let mut fill = 0;
    for &v in order {
        let v = v as usize;
        let nbrs: Vec<usize> = adj[v].iter().copied().collect();
        for &u in &nbrs {
            adj[u].remove(&v);
        }
        for a in 0..nbrs.len() {
            for b in a + 1..nbrs.len() {
                if adj[nbrs[a]].insert(nbrs[b]) {
                    adj[nbrs[b]].insert(nbrs[a]);
                    fill += 1;
                }
            }
        }
        adj[v].clear();
    }
    fill
}

fn is_permutation(order: &[i32], n: usize) -> bool {
    let mut seen = vec![false; n];
    order.len() == n
        && order.iter().all(|&v| {
            let ok = v >= 0 && (v as usize) < n && !seen[v as usize];
            if ok {
                seen[v as usize] = true;
            }
            ok
        })
}

#[test]
fn amd_orders_a_ladder_with_zero_fill() {
    let n = 500;
    let edges: Vec<(usize, usize)> = (0..n - 1).map(|i| (i, i + 1)).collect();
    let (ptr, idx) = csr(n, &edges);
    let order = amd_order(n, &ptr, &idx).unwrap();
    assert!(is_permutation(&order, n));
    assert_eq!(elimination_fill(n, &ptr, &idx, &order), 0);
}

#[test]
fn amd_defers_a_star_hub_to_the_last_position() {
    let n = 501;
    let edges: Vec<(usize, usize)> = (1..n).map(|leaf| (0, leaf)).collect();
    let (ptr, idx) = csr(n, &edges);
    let order = amd_order(n, &ptr, &idx).unwrap();
    assert!(is_permutation(&order, n));
    assert_eq!(order[n - 1], 0);
    assert_eq!(elimination_fill(n, &ptr, &idx, &order), 0);
    assert_eq!(amd_order(n, &ptr, &idx).unwrap(), order);
}

#[test]
fn amd_keeps_a_grid_under_the_loose_fill_bound() {
    let s = 20;
    let n = s * s;
    let mut edges = Vec::new();
    for r in 0..s {
        for c in 0..s {
            let v = r * s + c;
            if c + 1 < s {
                edges.push((v, v + 1));
            }
            if r + 1 < s {
                edges.push((v, v + s));
            }
        }
    }
    let (ptr, idx) = csr(n, &edges);
    let order = amd_order(n, &ptr, &idx).unwrap();
    let fill = elimination_fill(n, &ptr, &idx, &order) as f64;
    assert!(fill > 0.0 && fill < 4.0 * n as f64 * (n as f64).log2(), "fill {fill}");
}

#[test]
fn amd_handles_the_empty_graph_and_a_singleton() {
    assert_eq!(amd_order(0, &[0], &[]).unwrap(), Vec::<i32>::new());
    assert_eq!(amd_order(1, &[0, 0], &[]).unwrap(), vec![0]);
}

/// Resistor ladder bordered by an ideal source's branch row (classic's
/// sparse-mna.test.ts `stampLadder`).
fn stamp_ladder(sys: &mut LinearSystem, size: usize) {
    let nodes = size - 1;
    let branch = (size - 1) as f64;
    for i in 0..nodes - 1 {
        let g = 1.0 / (100.0 + (i % 10) as f64 * 47.0);
        let (a, b) = (i as f64, (i + 1) as f64);
        sys.add(a, a, g);
        sys.add(b, b, g);
        sys.add(a, b, -g);
        sys.add(b, a, -g);
    }
    for i in (0..nodes).step_by(7) {
        sys.add(i as f64, i as f64, 1e-6);
    }
    sys.add(0.0, branch, 1.0);
    sys.add(branch, 0.0, 1.0);
    sys.add_b(branch, 5.0);
    sys.add_b(150.0, 2e-3);
}

#[test]
fn sparse_matches_dense_on_a_300_unknown_ladder() {
    let size = 300;
    let mut dense = LinearSystem::new(size, BackendMode::Dense);
    let mut sparse = LinearSystem::new(size, BackendMode::Sparse);
    stamp_ladder(&mut dense, size);
    stamp_ladder(&mut sparse, size);
    let xd = dense.solve();
    let xs = sparse.solve();
    assert!(!dense.last_solve_info().singular && !sparse.last_solve_info().singular);
    assert!(dense.last_solve_info().relative_residual <= 1e-10);
    assert!(sparse.last_solve_info().relative_residual <= 1e-10);
    for i in 0..size {
        let tol = 1e-9 + 1e-9 * f64::max(xd[i].abs(), xs[i].abs());
        assert!((xd[i] - xs[i]).abs() <= tol, "x[{i}] dense {} sparse {}", xd[i], xs[i]);
    }
}

#[test]
fn both_backends_carry_on_through_a_singular_system_with_finite_output() {
    for mode in [BackendMode::Dense, BackendMode::Sparse] {
        let mut sys = LinearSystem::new(3, mode);
        // Two ideal sources pinning node 0 to the same value.
        sys.add(0.0, 0.0, 1.0);
        sys.add(0.0, 1.0, 1.0);
        sys.add(1.0, 0.0, 1.0);
        sys.add_b(1.0, 5.0);
        sys.add(0.0, 2.0, 1.0);
        sys.add(2.0, 0.0, 1.0);
        sys.add_b(2.0, 5.0);
        let x = sys.solve();
        assert!(sys.last_solve_info().singular);
        assert_eq!(sys.last_solve_info().rank, 2);
        assert!(x.iter().all(|v| v.is_finite()));
    }
}

#[test]
fn a_structural_zero_diagonal_pivots_off_the_diagonal() {
    let mut sys = SparseMna::new(2);
    sys.add(0.0, 0.0, 0.5);
    sys.add(0.0, 1.0, 1.0);
    sys.add(1.0, 0.0, 1.0);
    sys.add_b(1.0, 3.0);
    let x = sys.solve();
    assert!((x[0] - 3.0).abs() < 1e-12 && (x[1] + 1.5).abs() < 1e-12);
    assert!(!sys.last_solve_info.singular);
}

#[test]
fn sparse_replays_a_value_only_restamp_and_reuses_an_exact_one() {
    let size = 40;
    let stamp = |sys: &mut SparseMna, scale: f64| {
        sys.clear();
        for i in 0..size - 2 {
            let g = scale / (100.0 + i as f64);
            let (a, b) = (i as f64, (i + 1) as f64);
            sys.add(a, a, g);
            sys.add(b, b, g);
            sys.add(a, b, -g);
            sys.add(b, a, -g);
        }
        let branch = (size - 1) as f64;
        sys.add(0.0, branch, 1.0);
        sys.add(branch, 0.0, 1.0);
        sys.add_b(branch, 5.0);
        sys.add((size - 2) as f64, (size - 2) as f64, 1e-3);
    };
    let mut sys = SparseMna::new(size);
    stamp(&mut sys, 1.0);
    let first = sys.solve();
    stamp(&mut sys, 1.0);
    assert_eq!(sys.solve(), first);
    assert_eq!((sys.factorization_count, sys.factorization_reuse_count, sys.refactorization_count), (1, 1, 0));
    stamp(&mut sys, 1.001);
    let replayed = sys.solve();
    assert_eq!((sys.factorization_count, sys.factorization_reuse_count, sys.refactorization_count), (2, 1, 1));
    let mut fresh = SparseMna::new(size);
    stamp(&mut fresh, 1.001);
    let reference = fresh.solve();
    for i in 0..size {
        assert!((replayed[i] - reference[i]).abs() <= 1e-9 + 1e-9 * reference[i].abs());
    }
}

#[test]
fn a_nan_stamp_is_reported_not_thrown() {
    for mode in [BackendMode::Dense, BackendMode::Sparse] {
        let mut sys = LinearSystem::new(1, mode);
        sys.add(0.0, 0.0, f64::NAN);
        sys.add_b(0.0, 1.0);
        let x = sys.solve();
        assert!(sys.last_solve_info().non_finite);
        assert_eq!(x.len(), 1);
    }
}

#[test]
fn the_backend_follows_classic_s_size_rule() {
    assert_eq!(backend_for(SPARSE_BACKEND_THRESHOLD - 1, BackendMode::Auto), Backend::Dense);
    assert_eq!(backend_for(SPARSE_BACKEND_THRESHOLD, BackendMode::Auto), Backend::Sparse);
    assert_eq!(backend_for(4, BackendMode::Sparse), Backend::Sparse);
    assert_eq!(backend_for(400, BackendMode::Dense), Backend::Dense);
    let mut dense = DenseMna::new(2);
    assert_eq!(dense.solve_rhs(&[0.0; 3]), Err("MNA RHS length 3 does not match matrix size 2".to_string()));
}
