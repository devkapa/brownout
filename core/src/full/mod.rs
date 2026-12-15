//! W6-A1, the full-matrix path's linear backends (plan 1.0.0 row W6-A1;
//! D-K section 4, package F1): one MNA system over every unknown, solved by
//! a dense equilibrated LU below [`SPARSE_BACKEND_THRESHOLD`] unknowns and by
//! sparse Gilbert-Peierls LU over an AMD preorder from there up.
//!
//! - [`amd`]: approximate minimum degree on a quotient graph.
//! - [`dense`]: equilibrated dense LU with rank-deficient carry-on.
//! - [`sparse`]: pattern-persistent slots, CSC, AMD, threshold-pivoted
//!   Gilbert-Peierls LU with the numeric-only refactorisation fast path.
//!
//! Each is a line-for-line port of classic's (`amd-ordering.ts`, `mna.ts`,
//! `sparse-mna.ts`), so the full path's DC operating point (W6-A2) and AC
//! (W6-B) inherit classic's numerics, ordering included. Nothing on the
//! partitioned transient calls into this module: the partition solvers keep
//! [`crate::lu`], and the shipped module is unchanged by it (the exports in
//! [`abi`] exist only with the `full-test` feature, for the host's suites).

pub mod amd;
#[cfg(any(test, feature = "full-test"))]
pub mod assemble;
#[cfg(any(test, feature = "full-test"))]
pub mod dcop;
pub mod dense;
pub mod sparse;
#[cfg(feature = "full-test")]
mod abi;

#[cfg(test)]
mod tests;

use dense::DenseMna;
use sparse::SparseMna;

/// Smallest scale a solve's residual is measured against (classic's
/// `RESIDUAL_SCALE_FLOOR`, mna.ts): below it subnormal rounding, not the
/// solve, decides the ratio.
pub const RESIDUAL_SCALE_FLOOR: f64 = 1e-300;

/// From this many unknowns up the full path solves sparse (classic's
/// `SPARSE_BACKEND_THRESHOLD`, linear-system.ts).
pub const SPARSE_BACKEND_THRESHOLD: usize = 16;

/// Diagnostics of the most recent factorise or solve (classic's
/// `MnaSolveInfo`).
#[derive(Debug, Default, PartialEq)]
pub struct SolveInfo {
    pub singular: bool,
    pub ill_conditioned: bool,
    pub rank: usize,
    /// Smallest accepted pivot after row and column equilibration.
    pub min_scaled_pivot: f64,
    /// Backward error in the original, unscaled units: the largest
    /// `|G x - b|` over `max(|G|max |x|max + |b|max, RESIDUAL_SCALE_FLOOR)`.
    pub relative_residual: f64,
    pub non_finite: bool,
}

/// Which backend a system uses.
#[derive(Debug, PartialEq, Eq)]
pub enum Backend {
    Dense,
    Sparse,
}

/// How the backend is chosen (classic's `LinearBackendMode`): `Auto` by
/// size, or forced.
#[derive(Debug, PartialEq, Eq)]
pub enum BackendMode {
    Auto,
    Dense,
    Sparse,
}

/// The backend a `size`-unknown system gets (classic's `createLinearSystem`).
pub fn backend_for(size: usize, mode: BackendMode) -> Backend {
    match mode {
        BackendMode::Dense => Backend::Dense,
        BackendMode::Sparse => Backend::Sparse,
        BackendMode::Auto if size >= SPARSE_BACKEND_THRESHOLD => Backend::Sparse,
        BackendMode::Auto => Backend::Dense,
    }
}

/// One full-path linear system, either backend behind one surface
/// (classic's `LinearSystem`).
pub enum LinearSystem {
    Dense(DenseMna),
    Sparse(SparseMna),
}

impl LinearSystem {
    pub fn new(size: usize, mode: BackendMode) -> Self {
        match backend_for(size, mode) {
            Backend::Dense => LinearSystem::Dense(DenseMna::new(size)),
            Backend::Sparse => LinearSystem::Sparse(SparseMna::new(size)),
        }
    }

    pub fn backend(&self) -> Backend {
        match self {
            LinearSystem::Dense(_) => Backend::Dense,
            LinearSystem::Sparse(_) => Backend::Sparse,
        }
    }

    pub fn size(&self) -> usize {
        match self {
            LinearSystem::Dense(s) => s.size(),
            LinearSystem::Sparse(s) => s.size(),
        }
    }

    pub fn clear(&mut self) {
        match self {
            LinearSystem::Dense(s) => s.clear(),
            LinearSystem::Sparse(s) => s.clear(),
        }
    }

    pub fn add(&mut self, row: f64, col: f64, val: f64) {
        match self {
            LinearSystem::Dense(s) => s.add(row, col, val),
            LinearSystem::Sparse(s) => s.add(row, col, val),
        }
    }

    pub fn add_b(&mut self, row: f64, val: f64) {
        match self {
            LinearSystem::Dense(s) => s.add_b(row, val),
            LinearSystem::Sparse(s) => s.add_b(row, val),
        }
    }

    pub fn capture_base(&mut self) {
        match self {
            LinearSystem::Dense(s) => s.capture_base(),
            LinearSystem::Sparse(s) => s.capture_base(),
        }
    }

    pub fn reset_to_base(&mut self) {
        match self {
            LinearSystem::Dense(s) => s.reset_to_base(),
            LinearSystem::Sparse(s) => s.reset_to_base(),
        }
    }

    pub fn solve(&mut self) -> Vec<f64> {
        match self {
            LinearSystem::Dense(s) => s.solve(),
            LinearSystem::Sparse(s) => s.solve(),
        }
    }

    pub fn solve_rhs(&mut self, rhs: &[f64]) -> Result<Vec<f64>, String> {
        match self {
            LinearSystem::Dense(s) => s.solve_rhs(rhs),
            LinearSystem::Sparse(s) => s.solve_rhs(rhs),
        }
    }

    pub fn last_solve_info(&self) -> &SolveInfo {
        match self {
            LinearSystem::Dense(s) => &s.last_solve_info,
            LinearSystem::Sparse(s) => &s.last_solve_info,
        }
    }

    /// `(factorizations, exact-restamp reuses, numeric-only replays)`; the
    /// dense backend never replays.
    pub fn counters(&self) -> (u64, u64, u64) {
        match self {
            LinearSystem::Dense(s) => (s.factorization_count, s.factorization_reuse_count, 0),
            LinearSystem::Sparse(s) => (s.factorization_count, s.factorization_reuse_count, s.refactorization_count),
        }
    }
}

/// JavaScript's `Math.max` on two numbers: NaN wins. `f64::max` drops a NaN
/// instead, which would let a NaN row pick a finite equilibration scale
/// where classic falls back to 1, so every port of a `Math.max` uses this.
#[inline]
pub(crate) fn js_max(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else if a > b {
        a
    } else {
        b
    }
}

/// JavaScript's `Math.min` on two numbers: NaN wins.
#[inline]
pub(crate) fn js_min(a: f64, b: f64) -> f64 {
    if a.is_nan() || b.is_nan() {
        f64::NAN
    } else if a < b {
        a
    } else {
        b
    }
}

/// The element a classic typed-array store `arr[i] += v` writes: `i` when it
/// is an integer in `[0, len)` (`-0` is `0`), else none (the store is a
/// no-op on a fractional, negative, too-large or NaN index).
#[inline]
pub(crate) fn typed_index(i: f64, len: usize) -> Option<usize> {
    if i >= 0.0 && i < len as f64 && i.fract() == 0.0 {
        Some(i as usize)
    } else {
        None
    }
}
