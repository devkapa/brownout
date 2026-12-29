//! Newton's method for a partition whose stamp depends on the current
//! solution guess — pec3.mjs's `_solve` (`:407-426`), classic's `newton.ts`
//! (NW:73-130). Three kinds of partition are nonlinear in that sense, and all
//! run through [`solve`] with `linear = false`:
//! - a partition holding a free IC supply node (W1c point 3), whose driver
//!   and pull conductances follow the iterate through `R_out`;
//! - a partition holding a stamped LED junction (W1e, LEDs points 5 and 6),
//!   whose companion is re-linearised about the iterate;
//! - a partition holding both (LEDs point 9), one loop restamping both.
//!
//! A `static_part` partition of those kinds is iterated in place, from its
//! last published voltages, and (when it holds a junction) polished once
//! after it passes; a `stepped` partition iterates each BE/trap step from the
//! step's own start and never polishes. Every other partition is linear
//! (`linear = true`) and takes exactly one iteration.
//!
//! [`solve`] does not turn "hit the cap unconverged" into an `Err`: it
//! returns the last iterate with `converged = false`, because what that
//! means differs by caller (a static partition is `-4`, a stepped step is
//! rejected and retried smaller). It does turn a singular or non-finite
//! pivot, and a non-finite entry in any iterate (NW:109-111), into an `Err`:
//! those are `-4` at once for everyone.

use crate::lu;

/// Newton tolerance and iteration cap (W1 plan row B3; pec3.mjs
/// `NEWTON_ABS`/`NEWTON_REL`/`NEWTON_MAX`, `:28`).
pub const NEWTON_ABS: f64 = 1e-6;
pub const NEWTON_REL: f64 = 1e-3;
pub const NEWTON_MAX: u32 = 50;

/// W3-T2d: the current half of [`solve_checked_on`]'s convergence test, W0's
/// current tolerance (R172: 1 nA + 1e-3 |i|) on each checked row's KCL
/// residual, `|i|` the largest nonlinear device current into that row.
pub const KCL_ABS: f64 = 1e-9;
pub const KCL_REL: f64 = 1e-3;
/// The residual of a stamped row rounds by ulps of its gross terms (`|A_ij
/// x_j|` and `|b_i|`, a 12 V node's companions run to amperes), not of the
/// currents it sums: this many ulps of them are added to the tolerance so a
/// row the solve cannot round better never fails the test.
const KCL_FLOOR_ULPS: f64 = 64.0;
/// W3-T2f: a partition up to this many unknowns keeps the check's current
/// scales on the stack; a larger one allocates them once, at its first check.
const KCL_STACK: usize = 8;
/// W3T10: a checked solve whose checked rows hold at most this many matrix
/// entries copies them before the polish factors the matrix, and takes the
/// residuals from the copy only when the polish does not settle.
const KCL_PACK: usize = 32;

std::thread_local! {
    /// The iteration cap in force: [`NEWTON_MAX`] except inside
    /// [`with_newton_cap`] (W6-A2: classic's DC operating point runs its
    /// ladder at `DC_OP_NEWTON_MAX_ITER`, SPICE's ITL1, through
    /// `_newtonMaxIterOverride`; every other solve keeps the default).
    static NEWTON_CAP: std::cell::Cell<u32> = const { std::cell::Cell::new(NEWTON_MAX) };
}

/// The Newton iteration cap in force (see [`with_newton_cap`]).
pub fn newton_cap() -> u32 {
    NEWTON_CAP.with(|c| c.get())
}

/// Runs `f` with the Newton cap at `cap`, the prior cap restored after it
/// (on unwind too), as classic's `finally` resets its override.
pub fn with_newton_cap<R>(cap: u32, f: impl FnOnce() -> R) -> R {
    struct Restore(u32);
    impl Drop for Restore {
        fn drop(&mut self) {
            NEWTON_CAP.with(|c| c.set(self.0));
        }
    }
    let _restore = Restore(NEWTON_CAP.with(|c| c.replace(cap)));
    f()
}

/// The result of a Newton solve.
#[derive(Debug, Clone)]
pub struct NewtonResult {
    pub x: Vec<f64>,
    /// Every iteration run, the polish included (contract stat 11).
    pub iterations: u32,
    /// Whether every one of the first `n` unknowns satisfied the tolerance
    /// on the iteration that produced `x` — always `true` for a `linear`
    /// solve (the one-shot linear answer is exact, not an iterate that
    /// happened to move less than the tolerance), so a caller that only
    /// cares "did this settle" never has to special-case the linear path.
    pub converged: bool,
}

/// One restamp and one dense solve about `x`, with the factors it solved
/// through (`lu::solve` is exactly this factor and apply).
fn iterate<F>(size: usize, x: &[f64], hub: Option<usize>, stamp: &mut F) -> Result<(Vec<f64>, lu::LuFactorization), String>
where
    F: FnMut(&[f64], &mut [f64], &mut [f64]),
{
    // RAMP6: the matrix, pivots and right-hand side come from the spares a
    // finished iterate left ([`recycle`]), zeroed as `vec!` would give them:
    // the same bits, without an allocation per iteration.
    let (mut a, piv, mut b) = SPARE.with(|s| {
        let mut s = s.borrow_mut();
        (std::mem::take(&mut s.0), std::mem::take(&mut s.1), std::mem::take(&mut s.2))
    });
    a.clear();
    a.resize(size * size, 0.0);
    b.clear();
    b.resize(size, 0.0);
    stamp(x, &mut a, &mut b);
    let fail = |_| "singular or non-finite pivot in a Newton iteration".to_string();
    let factors = match hub.and_then(|h| lu::lu_factor_hub(&a, size, h)) {
        Some(f) => {
            recycle_parts(a, piv, Vec::new());
            f
        }
        None => lu::lu_factor_with(a, size, piv).map_err(fail)?,
    };
    factors.solve(&mut b).map_err(fail)?;
    let solved = b;
    // A finite pivot at every step does not rule out an overflowing entry,
    // and a NaN in the iterate would compare "converged" against itself
    // forever below (NaN > tol is false).
    if solved.iter().any(|v| !v.is_finite()) {
        return Err("non-finite entry in a Newton iterate".to_string());
    }
    Ok((solved, factors))
}

thread_local! {
    /// RAMP6: one spare matrix, pivot and vector buffer for [`iterate`].
    static SPARE: std::cell::RefCell<(Vec<f64>, Vec<usize>, Vec<f64>)> = const { std::cell::RefCell::new((Vec::new(), Vec::new(), Vec::new())) };
}

/// Keeps the larger of each buffer as the spare.
fn recycle_parts(a: Vec<f64>, piv: Vec<usize>, b: Vec<f64>) {
    SPARE.with(|s| {
        let mut s = s.borrow_mut();
        if a.capacity() > s.0.capacity() {
            s.0 = a;
        }
        if piv.capacity() > s.1.capacity() {
            s.1 = piv;
        }
        if b.capacity() > s.2.capacity() {
            s.2 = b;
        }
    });
}

/// Hands an iterate's factors and its superseded vector back as spares.
fn recycle(factors: lu::LuFactorization, x: Vec<f64>) {
    let (a, piv) = factors.into_buffers().unwrap_or_default();
    recycle_parts(a, piv, x);
}

/// Solves `A(x) x = b(x)` starting from `x_init`, re-stamping via `stamp` on
/// every iteration: `stamp(x, a, b)` fills `size x size` row-major `a` and
/// length-`size` `b` from scratch for the CURRENT guess `x` (both arrive
/// zeroed; the closure need not clear them itself).
///
/// `n <= size` is the number of NODE-VOLTAGE unknowns; any further row
/// (`n..size`, a branch-current unknown, as `solve::closed_form`'s segment
/// system or a future nonlinear kind's own extra unknowns might add) settles
/// exactly given the node voltages and is never itself checked for
/// convergence — pec3.mjs's own convergence loop only ever runs `for (let k
/// = 0; k < n; k++)` (`:417`).
///
/// An iterate passes when every node has `|x' - x| <= NEWTON_ABS + NEWTON_REL
/// * max(|x'|, |x|)`, classic's own form (NW:112-114). At most
/// [`NEWTON_MAX`] iterations.
///
/// `linear` short-circuits to exactly one iteration regardless of what the
/// convergence check computes — pec3.mjs's `!part.nonlinear` branch
/// (`:423`): a linear partition's stamp cannot move on a second pass.
/// Passing `false` for an actually-linear stamp would only cost one wasted
/// re-stamp confirming the same answer, never change it.
///
/// `polish` (ignored when `linear`): once an iterate passes, run exactly one
/// more iteration from it, untested, and return its result (LEDs point 6.4).
/// Classic re-solves a quiet partition on every step, so its steady state is
/// the fixed point, not the first passing iterate; a static partition is
/// solved once per change and takes that iteration at once.
pub fn solve<F>(size: usize, n: usize, x_init: &[f64], linear: bool, polish: bool, stamp: F) -> Result<NewtonResult, String>
where
    F: FnMut(&[f64], &mut [f64], &mut [f64]),
{
    solve_keeping_factors(size, n, x_init, linear, polish, stamp).map(|(result, _)| result)
}

/// [`solve`], also returning the factors of the last iteration it ran (the
/// polish included): a hub partition's rail sensitivity solves through the
/// last iteration's Jacobian (README, Rails point 3).
pub fn solve_keeping_factors<F>(size: usize, n: usize, x_init: &[f64], linear: bool, polish: bool, stamp: F) -> Result<(NewtonResult, lu::LuFactorization), String>
where
    F: FnMut(&[f64], &mut [f64], &mut [f64]),
{
    solve_keeping_factors_on(size, n, x_init, linear, polish, None, stamp)
}

/// [`solve_keeping_factors`] whose every iteration factors by block
/// elimination over unknown `hub` where that pays (`lu::lu_factor_hub`,
/// ruling R105 part 2: exact mode's rail, the one unknown the board's
/// blocks share), else whole.
pub fn solve_keeping_factors_on<F>(size: usize, n: usize, x_init: &[f64], linear: bool, polish: bool, hub: Option<usize>, stamp: F) -> Result<(NewtonResult, lu::LuFactorization), String>
where
    F: FnMut(&[f64], &mut [f64], &mut [f64]),
{
    solve_keeping_factors_reusing(size, n, x_init, linear, polish, hub, stamp, |_, _| false)
}

/// [`solve_keeping_factors_on`] that skips the work of an iteration whose
/// stamp is known to be the last one's (PICOADC, blocker 72): `same(at, x)`
/// answers true only when `stamp(x, ..)` fills exactly the bits
/// `stamp(at, ..)` filled, `at` the iterate the last factors were stamped
/// about. That iteration's restamp, factorization and solve would then
/// return the last solve's answer, `x` itself, through the same factors, so
/// both are taken as they stand: the result, the factors and the iteration
/// count (contract stat 11 counts it as run) are the ones the full iteration
/// gives. A partition whose only stamp that moves with `x` is an IC's power
/// on a free supply (EXACT-R1's free-supply partition, polished since
/// 6179a502) passes on the first iterate where its chips' power does not
/// move, and its confirmation and polish then cost no solve: the Pico
/// board's ADC run spent 195,162 polishes, every one returning its iterate
/// to the bit, and took 1.45x the wall time of its unpolished step.
/// Test builds run every skipped iteration anyway and check the bits.
#[allow(clippy::too_many_arguments)]
pub fn solve_keeping_factors_reusing<F, S>(size: usize, n: usize, x_init: &[f64], linear: bool, polish: bool, hub: Option<usize>, mut stamp: F, mut same: S) -> Result<(NewtonResult, lu::LuFactorization), String>
where
    F: FnMut(&[f64], &mut [f64], &mut [f64]),
    S: FnMut(&[f64], &[f64]) -> bool,
{
    debug_assert!(n <= size);
    debug_assert_eq!(x_init.len(), size);
    let (forced_unconverged, polish) = test_overrides(linear, polish);
    #[cfg(test)]
    if !linear {
        hooks::record_initial_guess(x_init);
    }
    let max_iterations = if forced_unconverged { FORCED_UNCONVERGED_ITERATIONS } else { newton_cap() };
    #[cfg(test)]
    let mut same = |a: &[f64], b: &[f64]| !hooks::reuse_is_off() && same(a, b);
    let mut x = x_init.to_vec();
    let mut iterations = 0u32;
    // The last iteration's factors and the iterate they were stamped about,
    // kept for `same`.
    let mut last: Option<(lu::LuFactorization, Vec<f64>)> = None;

    loop {
        iterations += 1;
        let (solved, factors) = match last.take() {
            Some((factors, at)) if !linear && same(&at, &x) => {
                recycle_parts(Vec::new(), Vec::new(), at);
                reused(size, &x, factors, hub, &mut stamp)?
            }
            stale => {
                if let Some((factors, at)) = stale {
                    recycle(factors, at);
                }
                iterate(size, &x, hub, &mut stamp)?
            }
        };

        let mut converged = !forced_unconverged;
        for k in 0..n {
            let (new, old) = (solved[k], x[k]);
            if (new - old).abs() > NEWTON_ABS + NEWTON_REL * new.abs().max(old.abs()) {
                converged = false;
            }
        }
        let old = std::mem::replace(&mut x, solved);

        if linear {
            recycle_parts(Vec::new(), Vec::new(), old);
            return Ok((NewtonResult { x, iterations, converged: true }, factors));
        }
        if converged {
            if polish {
                iterations += 1;
                if same(&old, &x) {
                    recycle_parts(Vec::new(), Vec::new(), old);
                    let (polished, polish_factors) = reused(size, &x, factors, hub, &mut stamp)?;
                    recycle_parts(Vec::new(), Vec::new(), x);
                    return Ok((NewtonResult { x: polished, iterations, converged: true }, polish_factors));
                }
                recycle(factors, old);
                let (polished, polish_factors) = iterate(size, &x, hub, &mut stamp)?;
                recycle_parts(Vec::new(), Vec::new(), x);
                return Ok((NewtonResult { x: polished, iterations, converged: true }, polish_factors));
            }
            recycle_parts(Vec::new(), Vec::new(), old);
            return Ok((NewtonResult { x, iterations, converged: true }, factors));
        }
        if iterations >= max_iterations {
            recycle_parts(Vec::new(), Vec::new(), old);
            return Ok((NewtonResult { x, iterations, converged: false }, factors));
        }
        last = Some((factors, old));
    }
}

/// The iteration about `x` whose stamp is the one `factors` were made from,
/// solved about the iterate that solve returned, `x` itself
/// ([`solve_keeping_factors_reusing`]): `x` and `factors` as they stand.
/// Test builds run the iteration and check it returns them to the bit.
#[cfg_attr(not(test), allow(unused_variables))]
fn reused<F>(size: usize, x: &[f64], factors: lu::LuFactorization, hub: Option<usize>, stamp: &mut F) -> Result<(Vec<f64>, lu::LuFactorization), String>
where
    F: FnMut(&[f64], &mut [f64], &mut [f64]),
{
    #[cfg(test)]
    {
        let (solved, full) = iterate(size, x, hub, stamp)?;
        assert!(solved.len() == x.len() && solved.iter().zip(x).all(|(a, b)| a.to_bits() == b.to_bits()), "a reused Newton iteration's answer is not the full iteration's: {solved:?} vs {x:?}");
        assert_eq!(format!("{full:?}"), format!("{factors:?}"), "a reused Newton iteration's factors are not the full iteration's");
        hooks::note_reused();
    }
    Ok((x.to_vec(), factors))
}

/// [`solve_keeping_factors_on`] with per-iterate Newton limiting (D-K 1.2,
/// a device kernel's `limit`): `limit(new, old)` may pull each solved iterate
/// back toward the one it came from before the convergence test, and an
/// iterate it moved never passes (SPICE's rule: a limited step is not a
/// converged one). `limit(x, None)` first pulls the starting iterate into
/// the laws' domain (a kind's `start`, N4 item 1a): a cold guess can put a
/// fixed 50 V across a junction whose cathode is the unknown, and no limit
/// between iterates repairs the first stamp. A limit that fires on every
/// iterate ends at `NEWTON_MAX` unconverged, as any solve that does not
/// settle. A separate body, so a partition without a kernel keeps the loop
/// it always ran.
#[allow(clippy::too_many_arguments)]
pub fn solve_limited_on<F, L>(size: usize, n: usize, x_init: &[f64], linear: bool, polish: bool, hub: Option<usize>, mut stamp: F, mut limit: L) -> Result<(NewtonResult, lu::LuFactorization), String>
where
    F: FnMut(&[f64], &mut [f64], &mut [f64]),
    L: FnMut(&mut [f64], Option<&[f64]>) -> bool,
{
    debug_assert!(n <= size);
    debug_assert_eq!(x_init.len(), size);
    let (forced_unconverged, polish) = test_overrides(linear, polish);
    #[cfg(test)]
    if !linear {
        hooks::record_initial_guess(x_init);
    }
    let max_iterations = if forced_unconverged { FORCED_UNCONVERGED_ITERATIONS } else { newton_cap() };
    let mut x = x_init.to_vec();
    if !linear {
        limit(&mut x, None);
    }
    let mut iterations = 0u32;
    loop {
        iterations += 1;
        let (mut solved, factors) = iterate(size, &x, hub, &mut stamp)?;
        let limited = !linear && limit(&mut solved, Some(&x));
        let mut converged = !forced_unconverged && !limited;
        for k in 0..n {
            let (new, old) = (solved[k], x[k]);
            if (new - old).abs() > NEWTON_ABS + NEWTON_REL * new.abs().max(old.abs()) {
                converged = false;
            }
        }
        let old = std::mem::replace(&mut x, solved);
        if linear {
            recycle_parts(Vec::new(), Vec::new(), old);
            return Ok((NewtonResult { x, iterations, converged: true }, factors));
        }
        if converged {
            if polish {
                iterations += 1;
                recycle(factors, old);
                let (mut polished, polish_factors) = iterate(size, &x, hub, &mut stamp)?;
                limit(&mut polished, Some(&x));
                recycle_parts(Vec::new(), Vec::new(), x);
                return Ok((NewtonResult { x: polished, iterations, converged: true }, polish_factors));
            }
            recycle_parts(Vec::new(), Vec::new(), old);
            return Ok((NewtonResult { x, iterations, converged: true }, factors));
        }
        if iterations >= max_iterations {
            recycle_parts(Vec::new(), Vec::new(), old);
            return Ok((NewtonResult { x, iterations, converged: false }, factors));
        }
        recycle(factors, old);
    }
}

/// Classic's per-node step test on `solved` against `x` (`NEWTON_ABS +
/// NEWTON_REL * |v|` on each of the first `n`), and whether every step is
/// within `NEWTON_ABS` alone (W3-T2e's unchecked pass), in one pass (W3T10):
/// a step within `NEWTON_ABS` passes the relative test too, so it is not
/// computed there, and the first failing step ends the pass (`small` is read
/// only when the test passes). The verdicts are the separate loops', NaN
/// included (a NaN step fails neither test and is not small).
#[inline(always)]
fn step_passes(solved: &[f64], x: &[f64], n: usize) -> (bool, bool) {
    let mut small = true;
    for (&new, &old) in solved[..n].iter().zip(&x[..n]) {
        let d = (new - old).abs();
        if d <= NEWTON_ABS {
            continue;
        }
        small = false;
        if d > NEWTON_ABS + NEWTON_REL * new.abs().max(old.abs()) {
            return (false, false);
        }
    }
    (true, small)
}

/// One dense solve of a stamped `a x = b`, with the factors it solved
/// through ([`iterate`] after its stamp).
fn factor_solve(size: usize, mut a: Vec<f64>, mut b: Vec<f64>, hub: Option<usize>) -> Result<(Vec<f64>, lu::LuFactorization), String> {
    let fail = |_| "singular or non-finite pivot in a Newton iteration".to_string();
    let factors = match hub.and_then(|h| lu::lu_factor_hub(&a, size, h)) {
        Some(f) => f,
        None => lu::lu_factor(std::mem::take(&mut a), size).map_err(fail)?,
    };
    factors.solve(&mut b).map_err(fail)?;
    if b.iter().any(|v| !v.is_finite()) {
        return Err("non-finite entry in a Newton iterate".to_string());
    }
    Ok((b, factors))
}

/// The KCL residuals of the system `a`/`b` stamped about `x` on the checked
/// `rows`, taken before it is factored (W3-T6, `kcl_within` before it):
/// `res[k]` is row `rows[k]`'s `(a x - b, |b| + sum |a x|)`. A companion
/// stamped about `x` carries the law's own current at `x`, so row `i` of
/// `a x - b` is the node's true current residual there.
fn kcl_residuals(size: usize, a: &[f64], b: &[f64], x: &[f64], rows: &[u32], res: &mut [(f64, f64)]) {
    for (&i, out) in rows.iter().zip(res.iter_mut()) {
        let i = i as usize;
        *out = kcl_residual_row(&a[i * size..(i + 1) * size], b[i], x);
    }
}

/// One row's `(a_i x - b_i, |b_i| + sum |a_ij x_j|)` for [`kcl_residuals`].
#[inline(always)]
fn kcl_residual_row(a_row: &[f64], b_i: f64, x: &[f64]) -> (f64, f64) {
    let (mut r, mut gross) = (-b_i, b_i.abs());
    for (aij, xj) in a_row.iter().zip(x) {
        let t = aij * xj;
        r += t;
        gross += t.abs();
    }
    (r, gross)
}

/// Whether `x` satisfies KCL on every checked row, from the residuals
/// [`kcl_residuals`] took. `currents(x, scale)` raises `scale[i]` (cleared to
/// -1, "not checked") to the largest nonlinear device current into row `i`;
/// a row it leaves negative holds no nonlinear device, satisfies KCL to the
/// previous solve's rounding, and is not tested.
///
/// W3-T2f: only `rows` are cleared and tested, the rows a junction or kernel
/// terminal touches (the caller's list, built at load), so `currents` must
/// write no row outside them.
fn kcl_judged<C>(x: &[f64], rows: &[u32], res: &[(f64, f64)], scale: &mut [f64], currents: &mut C) -> bool
where
    C: FnMut(&[f64], &mut [f64]),
{
    for &i in rows {
        scale[i as usize] = -1.0;
    }
    currents(x, scale);
    for (&i, &(r, gross)) in rows.iter().zip(res) {
        let s = scale[i as usize];
        if s < 0.0 {
            continue;
        }
        if r.abs() > KCL_ABS + KCL_REL * s + KCL_FLOOR_ULPS * f64::EPSILON * gross {
            return false;
        }
    }
    true
}

/// [`solve_limited_on`] whose convergence test also requires KCL (W3-T2d):
/// an iterate passes when its voltage step passes (classic's `NEWTON_ABS +
/// NEWTON_REL * |v|`, unlimited) AND, restamped about it, every row
/// `currents` checks has a current residual within [`KCL_ABS`] + [`KCL_REL`]
/// of its largest device current (see `kcl_judged`). The voltage test alone
/// is relative to the node's potential: at 12 V it passes a 12 mV step,
/// and a saturated junction 12 mV short of its point carries tens of uA too
/// many (fixture 128, 85 uA on 12 mA after the polish).
///
/// The restamp about the passing iterate is the stamp the polish (or the
/// next iteration, when KCL fails) solves, so a solve whose first passing
/// iterate also satisfies KCL runs the same stamps, factors and iterations
/// as [`solve_limited_on`] and returns the same float; without `polish` it
/// adds that one stamp. A passing step within [`NEWTON_ABS`] on every node
/// is not checked (W3-T2e: its residual is second order in that step), so
/// without `polish` it then adds nothing.
///
/// `rows` (W3-T2f): the rows `currents` raises, every one below `n`; no
/// other row is cleared or tested.
///
/// W3-T5: after a failed check the solve about that iterate (the polish the
/// unchecked solve returns) is checked in its turn and, when it passes, is
/// the answer without a second polish; so wherever that polish satisfies KCL
/// the result is [`solve_keeping_factors_on`]'s, bit for bit.
#[allow(clippy::too_many_arguments)]
pub fn solve_checked_on<F, L, C>(size: usize, n: usize, x_init: Vec<f64>, linear: bool, polish: bool, hub: Option<usize>, rows: &[u32], mut stamp: F, mut limit: L, mut currents: C) -> Result<(NewtonResult, lu::LuFactorization), String>
where
    F: FnMut(&[f64], &mut [f64], &mut [f64]),
    L: FnMut(&mut [f64], Option<&[f64]>) -> bool,
    C: FnMut(&[f64], &mut [f64]),
{
    debug_assert!(n <= size);
    debug_assert_eq!(x_init.len(), size);
    let (forced_unconverged, polish) = test_overrides(linear, polish);
    #[cfg(test)]
    if !linear {
        hooks::record_initial_guess(&x_init);
    }
    let max_iterations = if forced_unconverged { FORCED_UNCONVERGED_ITERATIONS } else { newton_cap() };
    let mut x = x_init;
    if !linear {
        limit(&mut x, None);
    }
    debug_assert!(rows.iter().all(|&r| (r as usize) < n));
    // W3-T7: `solve_limited_on`'s loop, and at a passing step within
    // `NEWTON_ABS` its polish; at a passing step past it the restamp, its
    // residual rows and the polish first (W3-T6, below). Only a polish that
    // does not settle goes out of line to judge KCL and iterate on
    // (`checked_from`), so the loop every solve runs holds no state of the
    // check's (W3-T6 kept it in the loop: ~+26 ops an iteration).
    let mut iterations = 0u32;
    loop {
        iterations += 1;
        let (mut solved, factors) = iterate(size, &x, hub, &mut stamp)?;
        let limited = !linear && limit(&mut solved, Some(&x));
        let (passes, small) = step_passes(&solved, &x, n);
        let converged = !forced_unconverged && !limited && passes;
        if linear {
            return Ok((NewtonResult { x: solved, iterations, converged: true }, factors));
        }
        if converged {
            // W3-T2e: a passing step within `NEWTON_ABS` on every node needs
            // no KCL check. The iterate solved the system linearised about the
            // last one, so its residual is that linearisation's error, second
            // order in the step: a junction's 0.5 i (dx / Vt)^2, 7e-10 i at
            // 1 uV, far inside `KCL_REL` i. Only a step the relative term
            // passed (0fe9f31's 10.6 mV at 11.3 V) is checked; the check run
            // on every passing step cost +0.2 % of the SAP-1's instructions.
            x = solved;
            if small {
                if !polish {
                    return Ok((NewtonResult { x, iterations, converged: true }, factors));
                }
                iterations += 1;
                let (mut polished, polish_factors) = iterate(size, &x, hub, &mut stamp)?;
                limit(&mut polished, Some(&x));
                return Ok((NewtonResult { x: polished, iterations, converged: true }, polish_factors));
            }
            // W3-T6: the polish first. Whether `x` meets KCL decides only
            // whether the polish `p` is the answer now (it does) or the next
            // iterate (it does not, W3-T5), and a next iterate that passes
            // within `NEWTON_ABS` of `x`, unlimited, is the answer as it
            // stands: where `p` lands there the check cannot change the
            // answer, its iterations or its factors, and is not judged. On the
            // SAP-1 a quadratic Newton puts nearly every polish there, so the
            // check's device currents (a law evaluation per junction) are
            // rarely read.
            // W3T10: nor are the residuals of `x`, which must be taken from
            // the restamp before the polish's factoring consumes it: a small
            // partition copies its checked rows to the stack and takes them
            // from the copy only where the polish does not settle (the same
            // arithmetic on the same entries, so the same floats); a larger
            // one takes them before factoring, below.
            if polish && iterations < max_iterations && rows.len() * size <= KCL_PACK && rows.len() <= KCL_STACK {
                let mut a = vec![0.0; size * size];
                let mut b = vec![0.0; size];
                stamp(&x, &mut a, &mut b);
                let mut a_rows = [0.0f64; KCL_PACK];
                let mut b_rows = [0.0f64; KCL_STACK];
                for (k, &i) in rows.iter().enumerate() {
                    let i = i as usize;
                    a_rows[k * size..(k + 1) * size].copy_from_slice(&a[i * size..(i + 1) * size]);
                    b_rows[k] = b[i];
                }
                iterations += 1;
                let (mut p, p_factors) = factor_solve(size, a, b, hub)?;
                let p_limited = limit(&mut p, Some(&x));
                let settled = !forced_unconverged && !p_limited && p[..n].iter().zip(&x[..n]).all(|(new, old)| (new - old).abs() <= NEWTON_ABS);
                if settled {
                    return Ok((NewtonResult { x: p, iterations, converged: true }, p_factors));
                }
                let mut res = [(0.0f64, 0.0f64); KCL_STACK];
                for (k, out) in res[..rows.len()].iter_mut().enumerate() {
                    *out = kcl_residual_row(&a_rows[k * size..(k + 1) * size], b_rows[k], &x);
                }
                return checked_from(size, n, x, factors, Pending::Polished(p, p_factors, p_limited), &res[..rows.len()], iterations, polish, forced_unconverged, max_iterations, hub, rows, &mut stamp, &mut limit, &mut currents);
            }
            // The restamp about the passing iterate: the polish's stamp when
            // it satisfies KCL, the next iteration's when it does not.
            let mut a = vec![0.0; size * size];
            let mut b = vec![0.0; size];
            stamp(&x, &mut a, &mut b);
            let mut res_stack = [(0.0f64, 0.0f64); KCL_STACK];
            let mut res_heap: Vec<(f64, f64)> = Vec::new();
            let res: &mut [(f64, f64)] = if rows.len() <= KCL_STACK {
                &mut res_stack[..rows.len()]
            } else {
                res_heap.resize(rows.len(), (0.0, 0.0));
                &mut res_heap
            };
            kcl_residuals(size, &a, &b, &x, rows, res);
            if polish && iterations < max_iterations {
                iterations += 1;
                let (mut p, p_factors) = factor_solve(size, a, b, hub)?;
                let p_limited = limit(&mut p, Some(&x));
                let settled = !forced_unconverged && !p_limited && p[..n].iter().zip(&x[..n]).all(|(new, old)| (new - old).abs() <= NEWTON_ABS);
                if settled {
                    return Ok((NewtonResult { x: p, iterations, converged: true }, p_factors));
                }
                return checked_from(size, n, x, factors, Pending::Polished(p, p_factors, p_limited), res, iterations, polish, forced_unconverged, max_iterations, hub, rows, &mut stamp, &mut limit, &mut currents);
            }
            return checked_from(size, n, x, factors, Pending::Stamped(a, b), res, iterations, polish, forced_unconverged, max_iterations, hub, rows, &mut stamp, &mut limit, &mut currents);
        }
        x = solved;
        if iterations >= max_iterations {
            return Ok((NewtonResult { x, iterations, converged: false }, factors));
        }
    }
}

/// What [`solve_checked_on`] hands [`checked_from`] with a passing iterate
/// to judge: its polish, solved and not settled (and whether `limit` moved
/// it), or, where no polish is taken, the restamp about it.
enum Pending {
    Polished(Vec<f64>, lu::LuFactorization, bool),
    Stamped(Vec<f64>, Vec<f64>),
}

/// [`solve_checked_on`] from a passing iterate `x` (its factors `factors`)
/// past [`NEWTON_ABS`] whose polish did not settle, or that takes no polish:
/// `x` is judged on `res` (`kcl_residuals` of its restamp), and the
/// iterations that follow a failed check run here. Out of line (W3-T7): on
/// the SAP-1 a few solves in a thousand get here.
#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn checked_from<F, L, C>(size: usize, n: usize, mut x: Vec<f64>, factors: lu::LuFactorization, pending: Pending, res: &[(f64, f64)], mut iterations: u32, polish: bool, forced_unconverged: bool, max_iterations: u32, hub: Option<usize>, rows: &[u32], stamp: &mut F, limit: &mut L, currents: &mut C) -> Result<(NewtonResult, lu::LuFactorization), String>
where
    F: FnMut(&[f64], &mut [f64], &mut [f64]),
    L: FnMut(&mut [f64], Option<&[f64]>) -> bool,
    C: FnMut(&[f64], &mut [f64]),
{
    let linear = false;
    // The current scales, on the stack for a small partition (W3-T2f: an
    // allocation per checked solve was a measurable share of the check's
    // cost on the SAP-1's LED partitions); a large one sizes `heap`.
    let mut heap: Vec<f64> = Vec::new();
    let mut stack = [0.0f64; KCL_STACK];
    let met = {
        let scale: &mut [f64] = if n <= KCL_STACK {
            &mut stack[..n]
        } else {
            heap.resize(n, -1.0);
            &mut heap
        };
        kcl_judged(&x, rows, res, scale, currents)
    };
    // W3-T5: a passing iterate has failed the KCL check. The solve about it
    // that follows is the polish the unchecked solve would have returned, so
    // from then on a point that passes is the answer as it stands, not
    // polished again: a polish that satisfies KCL is returned bit for bit as
    // `solve_keeping_factors_on` returns it (the SAP-1's LED partitions at
    // load), and one that does not iterates on (fixture 128).
    // W3-T6: the stamp about `x` that failed the check, which the next
    // iteration factors instead of stamping again, and an iterate already
    // solved (its factors, and whether `limit` moved it): the polish of a
    // passing iterate that failed its check. Every other iteration is
    // `iterate`, the unchecked solve's own.
    let mut restamped: Option<(Vec<f64>, Vec<f64>)> = None;
    let mut next: Option<(Vec<f64>, lu::LuFactorization, bool)> = None;
    match pending {
        Pending::Polished(p, p_factors, p_limited) => {
            if met {
                return Ok((NewtonResult { x: p, iterations, converged: true }, p_factors));
            }
            next = Some((p, p_factors, p_limited));
        }
        Pending::Stamped(a, b) => {
            if met {
                if polish {
                    iterations += 1;
                    let (mut polished, polish_factors) = factor_solve(size, a, b, hub)?;
                    limit(&mut polished, Some(&x));
                    return Ok((NewtonResult { x: polished, iterations, converged: true }, polish_factors));
                }
                return Ok((NewtonResult { x, iterations, converged: true }, factors));
            }
            if iterations >= max_iterations {
                return Ok((NewtonResult { x, iterations, converged: false }, factors));
            }
            restamped = Some((a, b));
        }
    }
    drop(factors);
    // From here a passing iterate is the answer as it stands (W3-T5): a step
    // within `NEWTON_ABS` without a check, one past it when it meets KCL.
    loop {
        let (solved, factors, limited) = match next.take() {
            Some(s) => s,
            None => {
                iterations += 1;
                let (mut solved, factors) = match restamped.take() {
                    Some((a, b)) => factor_solve(size, a, b, hub)?,
                    None => iterate(size, &x, hub, stamp)?,
                };
                let limited = !linear && limit(&mut solved, Some(&x));
                (solved, factors, limited)
            }
        };
        let (passes, small) = step_passes(&solved, &x, n);
        let converged = !forced_unconverged && !limited && passes;
        if converged {
            x = solved;
            if small {
                return Ok((NewtonResult { x, iterations, converged: true }, factors));
            }
            // The restamp about the passing iterate: the next iteration's
            // stamp when it does not meet KCL.
            let mut a = vec![0.0; size * size];
            let mut b = vec![0.0; size];
            stamp(&x, &mut a, &mut b);
            let mut res_stack = [(0.0f64, 0.0f64); KCL_STACK];
            let mut res_heap: Vec<(f64, f64)> = Vec::new();
            let res: &mut [(f64, f64)] = if rows.len() <= KCL_STACK {
                &mut res_stack[..rows.len()]
            } else {
                res_heap.resize(rows.len(), (0.0, 0.0));
                &mut res_heap
            };
            kcl_residuals(size, &a, &b, &x, rows, res);
            let scale: &mut [f64] = if n <= KCL_STACK {
                &mut stack[..n]
            } else {
                heap.resize(n, -1.0);
                &mut heap
            };
            if kcl_judged(&x, rows, res, scale, currents) {
                return Ok((NewtonResult { x, iterations, converged: true }, factors));
            }
            if iterations >= max_iterations {
                return Ok((NewtonResult { x, iterations, converged: false }, factors));
            }
            restamped = Some((a, b));
            continue;
        }
        x = solved;
        if iterations >= max_iterations {
            return Ok((NewtonResult { x, iterations, converged: false }, factors));
        }
    }
}

/// How many iterations a solve forced unconverged by the test hook runs
/// before giving up: enough to be a real iteration, few enough that a test
/// that forces every solve to fail stays fast.
#[cfg(test)]
const FORCED_UNCONVERGED_ITERATIONS: u32 = 3;
#[cfg(not(test))]
const FORCED_UNCONVERGED_ITERATIONS: u32 = NEWTON_MAX;

#[cfg(not(test))]
fn test_overrides(_linear: bool, polish: bool) -> (bool, bool) {
    (false, polish)
}

/// Test-only fault injection and observation, per thread so parallel tests
/// never see each other's. A hook is armed by a guard and disarmed when the
/// guard drops. None of this exists in a non-test build.
#[cfg(test)]
pub(crate) mod hooks {
    use std::cell::{Cell, RefCell};

    thread_local! {
        /// `(solves to let through, solves to force unconverged)`.
        static FORCE_UNCONVERGED: Cell<(u32, u32)> = const { Cell::new((0, 0)) };
        static SKIP_POLISH: Cell<bool> = const { Cell::new(false) };
        static HUB_POLISH_CAP: Cell<Option<u32>> = const { Cell::new(None) };
        static RECORDED_GUESSES: RefCell<Option<Vec<Vec<f64>>>> = const { RefCell::new(None) };
        static POLISH_NORMS: RefCell<Option<Vec<(f64, f64, f64)>>> = const { RefCell::new(None) };
        static REFINED: RefCell<Option<Vec<f64>>> = const { RefCell::new(None) };
        static POLISH_ENTRY: Cell<f64> = const { Cell::new(f64::NAN) };
        /// `(rounding floors formed, solves through their factors)`.
        static FLOOR_SOLVES: Cell<(u64, u64)> = const { Cell::new((0, 0)) };
        /// Solves a stalled polish's rounding floor took
        /// (`static_part::step_rounding`).
        static STALL_SOLVES: Cell<u64> = const { Cell::new(0) };
        /// Iterations `solve_keeping_factors_reusing` took as they stood
        /// (each checked against the full iteration, `super::reused`).
        static REUSED: Cell<u64> = const { Cell::new(0) };
        static REUSE_OFF: Cell<bool> = const { Cell::new(false) };
    }

    /// `solve_keeping_factors_reusing` runs every iteration in full, as
    /// `solve_keeping_factors_on` does.
    pub fn reuse_off() -> Guard {
        REUSE_OFF.with(|c| c.set(true));
        Guard
    }

    pub(super) fn reuse_is_off() -> bool {
        REUSE_OFF.with(|c| c.get())
    }

    pub fn note_reused() {
        REUSED.with(|c| c.set(c.get() + 1));
    }

    /// Iterations reused on this thread so far (read it before and after).
    pub fn reused() -> u64 {
        REUSED.with(|c| c.get())
    }

    /// Disarms every hook on drop.
    pub struct Guard;

    impl Drop for Guard {
        fn drop(&mut self) {
            FORCE_UNCONVERGED.with(|c| c.set((0, 0)));
            SKIP_POLISH.with(|c| c.set(false));
            REUSE_OFF.with(|c| c.set(false));
            HUB_POLISH_CAP.with(|c| c.set(None));
            RECORDED_GUESSES.with(|c| *c.borrow_mut() = None);
            POLISH_NORMS.with(|c| *c.borrow_mut() = None);
            REFINED.with(|c| *c.borrow_mut() = None);
        }
    }

    /// The next `count` nonlinear solves report `converged = false` (after a
    /// few real iterations): a partition that cannot settle. `u32::MAX` never
    /// runs out.
    pub fn force_unconverged(count: u32) -> Guard {
        force_unconverged_after(0, count)
    }

    /// As [`force_unconverged`], after letting the next `skip` nonlinear
    /// solves through untouched: aims the fault at one solve in a sequence.
    pub fn force_unconverged_after(skip: u32, count: u32) -> Guard {
        FORCE_UNCONVERGED.with(|c| c.set((skip, count)));
        Guard
    }

    /// Every polish is skipped: the seeded fault the polish test must catch.
    pub fn skip_polish() -> Guard {
        SKIP_POLISH.with(|c| c.set(true));
        Guard
    }

    /// An iterated hub solve's polish (`static_part::polish_hub`) runs at
    /// most `steps` Newton steps; 0 skips it, the seeded fault its tests
    /// must catch.
    pub fn cap_hub_polish(steps: u32) -> Guard {
        HUB_POLISH_CAP.with(|c| c.set(Some(steps)));
        Guard
    }

    pub(crate) fn hub_polish_cap() -> Option<u32> {
        HUB_POLISH_CAP.with(|c| c.get())
    }

    /// Records, for every hub polish that stalls and arrives from now on,
    /// the size of the entering iterate's residual and of the published
    /// one's
    /// (`static_part::scaled_residual`, volts), and the largest voltage.
    pub fn record_polish_norms() -> Guard {
        POLISH_NORMS.with(|c| *c.borrow_mut() = Some(Vec::new()));
        Guard
    }

    pub(crate) fn polish_norms_armed() -> bool {
        POLISH_NORMS.with(|c| c.borrow().is_some())
    }

    pub(crate) fn note_polish_entry(q: f64) {
        POLISH_ENTRY.with(|c| c.set(q));
    }

    pub(crate) fn note_polish_exit(q: f64, scale: f64) {
        let q_in = POLISH_ENTRY.with(|c| c.get());
        POLISH_NORMS.with(|c| {
            if let Some(v) = c.borrow_mut().as_mut() {
                v.push((q_in, q, scale));
            }
        });
    }

    /// The `(entering, published, scale)` sizes recorded since
    /// [`record_polish_norms`].
    pub fn polish_norms() -> Vec<(f64, f64, f64)> {
        POLISH_NORMS.with(|c| c.borrow().clone().unwrap_or_default())
    }

    pub(crate) fn note_floor_solves(k: u64) {
        FLOOR_SOLVES.with(|c| {
            let (f, s) = c.get();
            c.set((f + 1, s + k));
        });
    }

    pub(crate) fn note_stall_solves(k: u64) {
        STALL_SOLVES.with(|c| c.set(c.get() + k));
    }

    /// Solves stalled polishes' rounding floors took on this thread so far.
    pub fn stall_solves() -> u64 {
        STALL_SOLVES.with(|c| c.get())
    }

    /// `(rounding floors formed, solves through their factors)` on this
    /// thread so far (`curvature::floors`).
    pub fn floor_solves() -> (u64, u64) {
        FLOOR_SOLVES.with(|c| c.get())
    }

    /// Records the rounding floor (against W0) every hub refinement leaves
    /// from now on.
    pub fn record_refinements() -> Guard {
        REFINED.with(|c| *c.borrow_mut() = Some(Vec::new()));
        Guard
    }

    pub(crate) fn note_refined(worst_w0: f64) {
        REFINED.with(|c| {
            if let Some(v) = c.borrow_mut().as_mut() {
                v.push(worst_w0);
            }
        });
    }

    /// The floors recorded since [`record_refinements`].
    pub fn refinements() -> Vec<f64> {
        REFINED.with(|c| c.borrow().clone().unwrap_or_default())
    }

    /// Records the initial guess of every nonlinear solve from now on, so a
    /// test can see which state a solve was warm-started from.
    pub fn record_initial_guesses() -> Guard {
        RECORDED_GUESSES.with(|c| *c.borrow_mut() = Some(Vec::new()));
        Guard
    }

    /// The guesses recorded since [`record_initial_guesses`], in order.
    pub fn recorded_initial_guesses() -> Vec<Vec<f64>> {
        RECORDED_GUESSES.with(|c| c.borrow().clone().unwrap_or_default())
    }

    pub(super) fn record_initial_guess(x_init: &[f64]) {
        RECORDED_GUESSES.with(|c| {
            if let Some(v) = c.borrow_mut().as_mut() {
                v.push(x_init.to_vec());
            }
        });
    }

    pub(super) fn take_forced() -> bool {
        FORCE_UNCONVERGED.with(|c| {
            let (skip, count) = c.get();
            if skip > 0 {
                c.set((skip - 1, count));
                false
            } else if count == 0 {
                false
            } else if count == u32::MAX {
                true
            } else {
                c.set((0, count - 1));
                true
            }
        })
    }

    pub(super) fn polish_skipped() -> bool {
        SKIP_POLISH.with(|c| c.get())
    }
}

#[cfg(test)]
fn test_overrides(linear: bool, polish: bool) -> (bool, bool) {
    if linear {
        return (false, polish);
    }
    (hooks::take_forced(), polish && !hooks::polish_skipped())
}

#[cfg(test)]
mod tests {
    #[test]
    fn a_limit_that_fires_on_every_iterate_ends_unconverged_at_the_cap() {
        // N4 item 1a: a limited iterate never passes, so a limit that never
        // stops firing must end the solve at NEWTON_MAX, not loop.
        let mut calls = 0u32;
        let (r, _) = super::solve_limited_on(1, 1, &[0.0], false, true, None, |_x, a, b| {
            a[0] = 1.0;
            b[0] = 1.0;
        }, |new, old| {
            calls += 1;
            if old.is_some() {
                new[0] += 1e-3;
            }
            old.is_some()
        })
        .expect("finite");
        assert!(!r.converged);
        assert_eq!(r.iterations, super::NEWTON_MAX);
        assert_eq!(calls, super::NEWTON_MAX + 1, "one start, then one per iterate");
    }

    use super::*;

    /// A one-node circuit: a 1 kΩ resistor from a 10 V source to the node,
    /// and a synthetic diode-like nonlinear conductance from the node to
    /// ground (pec3.mjs's own diode companion, `:394-403`, used here purely
    /// as a `#[cfg(test)]` nonlinearity — no diode kind exists in W1b). The
    /// stamp genuinely depends on the current guess `v` (through `gd`/`id`'s
    /// exponential), so this exercises real re-linearizing iteration, unlike
    /// every real W1b kind.
    fn diode_clamped_divider(v_source: f64, r: f64) -> impl FnMut(&[f64], &mut [f64], &mut [f64]) {
        move |x: &[f64], a: &mut [f64], b: &mut [f64]| {
            let v = x[0];
            let g_r = 1.0 / r;
            a[0] += g_r;
            b[0] += g_r * v_source;

            let (is, vt_n, v_sat) = (1e-12, 0.02585, 0.7);
            let vd = v; // diode's cathode is grounded, so vd == the node voltage.
            let clamped = vd.min(v_sat);
            let e = (clamped / vt_n).exp();
            let gd = is * e / vt_n;
            let id = is * (e - 1.0) + gd * (if vd > v_sat { vd - v_sat } else { 0.0 });
            let ieq = id - gd * vd;
            // stamp_two_terminal's (Some(la), None) case with the fixed pin
            // at 0 V: a[la,la] += g; b[la] += g*0 - ieq.
            a[0] += gd;
            b[0] -= ieq;
        }
    }

    #[test]
    fn a_linear_stamp_converges_in_exactly_one_iteration() {
        let stamp = |_x: &[f64], a: &mut [f64], b: &mut [f64]| {
            a[0] = 1.0 / 1000.0;
            b[0] = 10.0 / 1000.0;
        };
        let result = solve(1, 1, &[0.0], true, false, stamp).unwrap();
        assert_eq!(result.iterations, 1);
        assert!(result.converged);
        assert!((result.x[0] - 10.0).abs() < 1e-12);
    }

    /// W3-T2e: a passing step within `NEWTON_ABS` on every node is not KCL
    /// checked (its residual is second order in the step), with or without
    /// the polish; the answer is the one the voltage test alone gives.
    #[test]
    fn t2e_a_step_within_the_absolute_tolerance_runs_no_kcl_check() {
        let stamp = |_x: &[f64], a: &mut [f64], b: &mut [f64]| {
            a[0] = 1.0 / 1000.0;
            b[0] = 10.0 / 1000.0;
        };
        for polish in [false, true] {
            let checks = std::cell::Cell::new(0u32);
            let currents = |_x: &[f64], scale: &mut [f64]| {
                checks.set(checks.get() + 1);
                scale[0] = 0.0;
            };
            // Nonlinear in name: iteration 1 steps 10 V, iteration 2 steps 0.
            let (r, _) = solve_checked_on(1, 1, vec![0.0], false, polish, None, &[0], stamp, |_, _| false, currents).unwrap();
            assert!(r.converged && (r.x[0] - 10.0).abs() < 1e-12);
            assert_eq!(r.iterations, 2 + u32::from(polish));
            assert_eq!(checks.get(), 0, "polish {polish}: a 0 V step was KCL checked");
        }
    }

    /// A diode from the node to a cathode held at `v_k`, fed from `v_s`
    /// through `r` (the SAP-1's display LEDs sit a few volts up, where the
    /// relative voltage test passes a millivolt step), and the diode's
    /// current at `x` as the KCL check's scale.
    fn lifted_diode(v_s: f64, r: f64, v_k: f64) -> (impl FnMut(&[f64], &mut [f64], &mut [f64]) + Copy, impl Fn(f64) -> f64 + Copy) {
        let (is, vt) = (1e-14, 0.02585);
        let id = move |v: f64| is * (((v - v_k) / vt).exp() - 1.0);
        let stamp = move |x: &[f64], a: &mut [f64], b: &mut [f64]| {
            let g_r = 1.0 / r;
            a[0] += g_r;
            b[0] += g_r * v_s;
            let gd = is * ((x[0] - v_k) / vt).exp() / vt;
            a[0] += gd;
            b[0] -= id(x[0]) - gd * x[0];
        };
        (stamp, id)
    }

    /// W3-T5: a passing iterate that fails the KCL check is followed by one
    /// solve about it, which is the polish the unchecked solve returns. When
    /// that point satisfies KCL itself it is the answer, bit for bit the
    /// unchecked solve's (the SAP-1's LED partitions at load moved 1e-8 V
    /// under W3-T2d's extra iteration and polish); every answer satisfies
    /// KCL at its own point.
    #[test]
    fn t5_a_polish_that_satisfies_kcl_is_the_answer_of_the_unchecked_solve() {
        let mut exercised = 0;
        for v_k in [0.0, 1.0, 2.0, 3.0, 5.0, 8.0, 12.0] {
            for r in [100.0, 330.0, 1000.0, 4700.0] {
                let v_s = v_k + 5.0;
                let (mut stamp, id) = lifted_diode(v_s, r, v_k);
                let x0 = [v_k + 0.8];
                let checks = std::cell::Cell::new(0u32);
                let currents = |x: &[f64], scale: &mut [f64]| {
                    checks.set(checks.get() + 1);
                    scale[0] = id(x[0]).abs();
                };
                let (checked, _) = solve_checked_on(1, 1, x0.to_vec(), false, true, None, &[0], stamp, |_, _| false, currents).unwrap();
                let (plain, _) = solve_keeping_factors_on(1, 1, &x0, false, true, None, stamp).unwrap();
                assert!(checked.converged && plain.converged);
                let mut residual = |x: f64| {
                    let (mut a, mut b) = ([0.0], [0.0]);
                    stamp(&[x], &mut a, &mut b);
                    (a[0] * x - b[0]).abs()
                };
                let tol = |x: f64| KCL_ABS + KCL_REL * id(x).abs();
                assert!(residual(checked.x[0]) <= tol(checked.x[0]), "v_k {v_k} r {r}: the answer {} misses KCL", checked.x[0]);
                if checks.get() > 1 && residual(plain.x[0]) <= tol(plain.x[0]) {
                    exercised += 1;
                    assert_eq!(checked.x[0].to_bits(), plain.x[0].to_bits(), "v_k {v_k} r {r}: checked {} unchecked {}", checked.x[0], plain.x[0]);
                    assert_eq!(checked.iterations, plain.iterations, "v_k {v_k} r {r}");
                }
            }
        }
        assert!(exercised > 0, "no case failed the check at the passing iterate with a polish inside KCL");
    }

    #[test]
    fn a_nonlinear_stamp_needs_more_than_one_iteration_and_converges() {
        let result = solve(1, 1, &[0.0], false, false, diode_clamped_divider(10.0, 1000.0)).unwrap();
        assert!(result.converged);
        assert!(result.iterations > 1, "expected genuine Newton iteration, got {} pass(es)", result.iterations);
        // A silicon-diode-like clamp on a 10V/1k source settles in the
        // 0.5-0.7V range, nowhere near the unclamped linear divider's 10V.
        assert!(result.x[0] > 0.3 && result.x[0] < 0.8, "got {}", result.x[0]);

        // The converged point must actually satisfy KCL for THIS x, not just
        // have stopped moving: re-stamping at the answer and re-solving must
        // reproduce it to within Newton's own tolerance (`NEWTON_ABS +
        // NEWTON_REL*|x|` — the same bound `solve`'s own stopping check uses,
        // not an arbitrarily tighter one: the LAST accepted iterate is only
        // ever guaranteed to be within that of a further re-solve).
        let mut stamp = diode_clamped_divider(10.0, 1000.0);
        let mut a = vec![0.0; 1];
        let mut b = vec![0.0; 1];
        stamp(&result.x, &mut a, &mut b);
        let check = lu::solve(a, 1, b).unwrap();
        let tol = NEWTON_ABS + NEWTON_REL * result.x[0].abs();
        assert!((check[0] - result.x[0]).abs() <= tol, "check={} x={} tol={}", check[0], result.x[0], tol);
    }

    #[test]
    fn forcing_linear_on_a_nonlinear_stamp_still_takes_only_one_pass() {
        // `linear = true` on an actually-nonlinear stamp is a caller error in
        // general (W1b never does this — every real kind is linear), but the
        // function must not loop forever or panic; it takes exactly one
        // iteration and reports whatever that single linearization gave.
        let result = solve(1, 1, &[0.0], true, false, diode_clamped_divider(10.0, 1000.0)).unwrap();
        assert_eq!(result.iterations, 1);
        assert!(result.converged);
    }

    #[test]
    fn exhausting_newton_max_still_returns_the_last_iterate_not_an_error() {
        // A stamp that NEVER settles (each iteration reports the opposite of
        // whatever it was handed, an oscillation the tolerance never
        // satisfies) must still terminate at NEWTON_MAX, unconverged, rather
        // than loop forever.
        let stamp = |x: &[f64], a: &mut [f64], b: &mut [f64]| {
            a[0] = 1.0;
            b[0] = if x[0] > 0.5 { 0.0 } else { 1.0 };
        };
        let result = solve(1, 1, &[0.0], false, false, stamp).unwrap();
        assert_eq!(result.iterations, NEWTON_MAX);
        assert!(!result.converged);
    }
    /// The diode divider's fixed point by bisection on its own KCL, so the
    /// reference shares nothing with the iteration under test.
    fn diode_divider_fixed_point() -> f64 {
        let f = |v: f64| (10.0 - v) / 1000.0 - 1e-12 * ((v / 0.02585).exp() - 1.0);
        let (mut lo, mut hi) = (0.0f64, 0.7f64);
        for _ in 0..200 {
            let mid = 0.5 * (lo + hi);
            if f(mid) > 0.0 {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        0.5 * (lo + hi)
    }

    #[test]
    fn polish_runs_exactly_one_more_iteration_and_lands_on_the_fixed_point() {
        let reference = diode_divider_fixed_point();
        let plain = solve(1, 1, &[0.0], false, false, diode_clamped_divider(10.0, 1000.0)).unwrap();
        let polished = solve(1, 1, &[0.0], false, true, diode_clamped_divider(10.0, 1000.0)).unwrap();
        assert!(polished.converged);
        assert_eq!(polished.iterations, plain.iterations + 1, "the polish is one extra, counted iteration");
        let (err_plain, err_polished) = ((plain.x[0] - reference).abs(), (polished.x[0] - reference).abs());
        assert!(err_polished <= err_plain + 1e-15, "polish moved away from the fixed point: {err_polished} vs {err_plain}");
        assert!(err_polished < 1e-9, "polished result {} vs fixed point {reference}", polished.x[0]);
    }

    #[test]
    fn polish_is_ignored_for_a_linear_solve() {
        let stamp = |_x: &[f64], a: &mut [f64], b: &mut [f64]| {
            a[0] = 1.0 / 1000.0;
            b[0] = 10.0 / 1000.0;
        };
        let result = solve(1, 1, &[0.0], true, true, stamp).unwrap();
        assert_eq!(result.iterations, 1);
    }

    #[test]
    fn a_non_finite_iterate_is_an_error_not_a_converged_solve() {
        // A finite, nonzero pivot whose solution overflows: 1e-300 * x = 1e10.
        let stamp = |_x: &[f64], a: &mut [f64], b: &mut [f64]| {
            a[0] = 1e-300;
            b[0] = 1e10;
        };
        let err = solve(1, 1, &[0.0], false, false, stamp).unwrap_err();
        assert!(err.contains("non-finite"), "got {err}");
    }

    #[test]
    fn the_test_hooks_force_unconverged_and_skip_polish_then_disarm() {
        {
            let _guard = hooks::force_unconverged(1);
            let forced = solve(1, 1, &[0.0], false, false, diode_clamped_divider(10.0, 1000.0)).unwrap();
            assert!(!forced.converged);
            assert_eq!(forced.iterations, 3);
            let after = solve(1, 1, &[0.0], false, false, diode_clamped_divider(10.0, 1000.0)).unwrap();
            assert!(after.converged, "the hook was armed for one solve only");
        }
        let _guard = hooks::skip_polish();
        let plain = solve(1, 1, &[0.0], false, false, diode_clamped_divider(10.0, 1000.0)).unwrap();
        let skipped = solve(1, 1, &[0.0], false, true, diode_clamped_divider(10.0, 1000.0)).unwrap();
        assert_eq!(skipped.iterations, plain.iterations);
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for NewtonResult {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.x, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.iterations, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.converged, w); }
        n
    }
}
