//! W6-A1 item 1, full assembly: every static partition's stamp (base, live
//! boundary terms, non-IC drivers, switch contacts, IC drivers and pulls, LED
//! junction companions, every device kernel's `KernelSet::stamp`, the exact
//! source row) assembled at its own offset into ONE [`LinearSystem`] and
//! Newton-iterated as one system, as classic's `solveMNA` iterates the whole
//! circuit (plan 1.0.0 row W6-A1: "a full solve equals exact mode on the
//! identity set").
//!
//! The stamps come from `StaticPartitionSolver::stamp_iterate` (one per
//! partition, unchanged); only the solve differs: one matrix over every
//! unknown, factored by the full path's dense or sparse LU (classic's
//! backends, `super::dense`/`super::sparse`) in place of `crate::lu` per
//! partition, one convergence test over every unknown (classic's NW:112-114
//! form, `crate::solve::newton`'s), each kernel partition's `limit` applied
//! to its own slice, and one polish iteration once the whole iterate passes.
//!
//! Test-only for now (`full-test` feature and `cargo test`): nothing shipped
//! reaches it, so the shipped module is unchanged. What it handles and what
//! it declines is listed on [`solve_blocks`]'s caller,
//! `StaticPartitionSolver::full_solve`.

use super::{BackendMode, LinearSystem};
use crate::solve::newton::{NEWTON_ABS, NEWTON_MAX, NEWTON_REL};

/// One full solve's result. `x` is indexed by block offset (`offsets[k]` is
/// block `k`'s first unknown).
#[derive(Debug)]
pub struct BlockSolve {
    pub x: Vec<f64>,
    pub offsets: Vec<usize>,
    /// Every iteration run over both attempts, the polish included.
    pub iterations: u32,
    /// Whether the second attempt (IC supply slopes in the Jacobian) ran.
    pub slopes: bool,
    /// Whether the system was solved sparse (16 unknowns and up).
    pub sparse: bool,
}

/// A block's stamp about its local iterate: `(block, x_local, a, b, slopes)`
/// fills the zeroed row-major `a` (`size * size`) and `b`.
pub type StampFn<'a> =
    dyn FnMut(usize, &[f64], &mut [f64], &mut [f64], bool) -> Result<(), String> + 'a;
/// A block's iterate limit: `(block, new, old)`, `true` when it limited.
pub type LimitFn<'a> = dyn FnMut(usize, &mut [f64], Option<&[f64]>) -> bool + 'a;

/// Newton over the union of `sizes.len()` blocks (block `k` has `sizes[k]`
/// unknowns), from `x0`, stamping each block into one [`LinearSystem`].
/// `polish`: one untested iteration once the iterate passes. `retry_slopes`:
/// when the first attempt does not converge, run once more from `x0` with
/// `slopes` set (`newton_in_m`'s second try for a free IC supply).
pub fn solve_blocks(
    sizes: &[usize],
    x0: &[f64],
    polish: bool,
    retry_slopes: bool,
    stamp: &mut StampFn<'_>,
    limit: &mut LimitFn<'_>,
) -> Result<BlockSolve, String> {
    let mut offsets = Vec::with_capacity(sizes.len());
    let mut total = 0;
    for &s in sizes {
        offsets.push(total);
        total += s;
    }
    debug_assert_eq!(x0.len(), total);
    let mut sys = LinearSystem::new(total, BackendMode::Auto);
    let sparse = sys.backend() == super::Backend::Sparse;
    let mut iterations = 0u32;
    let mut first_err: Option<String> = None;
    for slopes in [false, true] {
        if slopes && !retry_slopes {
            break;
        }
        let mut x = x0.to_vec();
        for (k, &s) in sizes.iter().enumerate() {
            limit(k, &mut x[offsets[k]..offsets[k] + s], None);
        }
        let mut converged = false;
        let mut n_iter = 0u32;
        loop {
            n_iter += 1;
            iterations += 1;
            let mut solved = iterate(&mut sys, sizes, &offsets, &x, slopes, stamp)?;
            let mut limited = false;
            for (k, &s) in sizes.iter().enumerate() {
                let r = offsets[k]..offsets[k] + s;
                limited |= limit(k, &mut solved[r.clone()], Some(&x[r]));
            }
            let pass = !limited
                && solved.iter().zip(&x).all(|(&new, &old)| {
                    (new - old).abs() <= NEWTON_ABS + NEWTON_REL * new.abs().max(old.abs())
                });
            x = solved;
            if pass {
                converged = true;
                break;
            }
            if n_iter >= NEWTON_MAX {
                break;
            }
        }
        if converged {
            if polish {
                iterations += 1;
                let mut polished = iterate(&mut sys, sizes, &offsets, &x, slopes, stamp)?;
                for (k, &s) in sizes.iter().enumerate() {
                    let r = offsets[k]..offsets[k] + s;
                    limit(k, &mut polished[r.clone()], Some(&x[r]));
                }
                x = polished;
            }
            return Ok(BlockSolve {
                x,
                offsets,
                iterations,
                slopes,
                sparse,
            });
        }
        first_err.get_or_insert_with(|| {
            format!(
                "full: {total} unknown(s): Newton did not converge within {NEWTON_MAX} iterations"
            )
        });
    }
    Err(first_err.expect("the first attempt failed"))
}

/// One restamp of every block about `x` into `sys` and one solve.
fn iterate(
    sys: &mut LinearSystem,
    sizes: &[usize],
    offsets: &[usize],
    x: &[f64],
    slopes: bool,
    stamp: &mut StampFn<'_>,
) -> Result<Vec<f64>, String> {
    sys.clear();
    for (k, &s) in sizes.iter().enumerate() {
        let off = offsets[k];
        let mut a = vec![0.0; s * s];
        let mut b = vec![0.0; s];
        stamp(k, &x[off..off + s], &mut a, &mut b, slopes)?;
        for i in 0..s {
            for j in 0..s {
                let v = a[i * s + j];
                if v != 0.0 {
                    sys.add((off + i) as f64, (off + j) as f64, v);
                }
            }
            if b[i] != 0.0 {
                sys.add_b((off + i) as f64, b[i]);
            }
        }
    }
    let solved = sys.solve();
    let info = sys.last_solve_info();
    if info.singular
        || info.non_finite
        || solved.len() != x.len()
        || solved.iter().any(|v| !v.is_finite())
    {
        return Err(format!(
            "full: singular or non-finite system in a Newton iteration (rank {} of {})",
            info.rank,
            x.len()
        ));
    }
    Ok(solved)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Two independent blocks, one linear (a 1 k / 1 k divider of 10 V) and
    /// one nonlinear (`x^2 = 4` by Newton's stamp `2 x0 x = x0^2 + 4`),
    /// solve together to each block's own answer.
    #[test]
    fn two_blocks_solve_as_one_system() {
        let mut stamp = |k: usize,
                         x: &[f64],
                         a: &mut [f64],
                         b: &mut [f64],
                         _slopes: bool|
         -> Result<(), String> {
            if k == 0 {
                a[0] = 2e-3;
                b[0] = 10.0 / 1e3;
            } else {
                let x0 = if x[0] == 0.0 { 1.0 } else { x[0] };
                a[0] = 2.0 * x0;
                b[0] = x0 * x0 + 4.0;
            }
            Ok(())
        };
        let mut limit = |_k: usize, _new: &mut [f64], _old: Option<&[f64]>| false;
        let r = solve_blocks(&[1, 1], &[0.0, 0.0], true, false, &mut stamp, &mut limit).unwrap();
        assert!((r.x[0] - 5.0).abs() < 1e-12, "{:?}", r.x);
        assert!((r.x[1] - 2.0).abs() < 1e-9, "{:?}", r.x);
        assert!(!r.sparse && !r.slopes);
    }

    /// A singular union fails rather than publishing a carried-on rank.
    #[test]
    fn a_singular_block_fails_the_solve() {
        let mut stamp = |_k: usize,
                         _x: &[f64],
                         _a: &mut [f64],
                         b: &mut [f64],
                         _slopes: bool|
         -> Result<(), String> {
            b[0] = 1.0;
            Ok(())
        };
        let mut limit = |_k: usize, _new: &mut [f64], _old: Option<&[f64]>| false;
        assert!(solve_blocks(&[1], &[0.0], false, false, &mut stamp, &mut limit).is_err());
    }
}
