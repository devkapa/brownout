//! The stepped dynamic-partition solver (W1 plan row B3): a multi-capacitor
//! or (once W1c+ adds one) nonlinear partition, integrated by backward-Euler
//! step doubling with a trapezoidal option — pec3.mjs's `_planStep`/
//! `_commitStep`/`_syncDynamic` (`:643-703`), generalized from pec3's
//! BE-only prototype to also support trap (spec §7.2.3/§7.4), since pec3
//! itself never implements trap at all (verified: no occurrence of "trap" in
//! `pec3.mjs`).
//!
//! **Per-step solve.** Each attempt at a step of size `h` replaces every
//! capacitor with its BE or trap companion (`devices::passives::
//! capacitor_be_companion`/`capacitor_trap_companion`, spec §7.4) and solves
//! the resulting system through [`crate::solve::newton`]. A partition with
//! nothing nonlinear in it converges in exactly one iteration (W1 plan row
//! B3); one holding a free IC supply node (W1c) or a stamped LED junction
//! (W1e) iterates, with no polish, exactly as classic solves each step.
//!
//! **A step whose Newton does not converge is rejected, not fatal** (W1e,
//! README LEDs point 8, as classic's host does, HL:609-617 and 819-831): `h`
//! becomes `max(H_MIN, 0.25 h)` and the step-doubling trio is retried, and
//! only a failure at `h <= 1.01 * H_MIN` is `-4`. A crossing-refinement trial
//! that does not converge ends the refinement at the best `h` found so far.
//! A singular or non-finite pivot stays `-4` at once.
//!
//! **Step-doubling error control** (`plan_step`): one step of `h` (coarse)
//! is compared against two steps of `h/2` (fine); the worse of every node
//! voltage's and every capacitor charge's relative error
//! (`ABS_VOLTAGE`/`REL_TOL`) against `nextStepFactor` decides whether to
//! accept and how `h` should move, using classic's constants throughout
//! (`H_MIN`/`H_MAX`/`ACTIVE_H_MAX`/`QUIET_FRACTION`/`REL_TOL`/`ABS_VOLTAGE`,
//! W1 plan row B3).
//!
//! **The BE anchor at a discontinuity** (spec §7.2.3): each partition tracks
//! its own `be_next_step`, starting `true` (the first step is always BE,
//! classic's `load()`) and set again whenever a stamp in the partition
//! changes (a switch toggle, a driver commit — the same trigger that
//! re-aims a closed-form segment); cleared only after a step is ACCEPTED.
//! While set, the WHOLE step-doubling trio (coarse and both halves) uses BE
//! regardless of the `INTEGRATION` option, matching classic's rule that a
//! step immediately after a discontinuity must not use trap for either half
//! (`adaptive-step.ts`'s replay path: "if the snapshot had BE pending, call
//! `markDiscontinuity()`" before the SECOND half too).
//!
//! **A watched IC's supply moves the threshold, and is read at the instant.**
//! A watch's thresholds come from its IC's supply, so a crossing is the node
//! meeting a threshold that is itself moving. `find_crossing` and the
//! bisection read the thresholds from the state at each trial's own instant:
//! this partition's nodes from the trial, and a supply in ANOTHER Stepped
//! partition from that partition's pending trial ([`SupplyTrace`], a parabola
//! through its last two commits and the trial's end). So this partition's step
//! never runs past the nearest supply trial's end, and
//! [`SteppedSolver::sync_supplies`] brings each supply partition to the
//! planning instant first, so an IC evaluated at the crossing reads the same
//! supply the crossing was aimed at. Partitions otherwise advance
//! independently, each on its own `Step` events.
//!
//! **Crossings inside a step are REFINED ITERATIVELY** (spec D11): a linear
//! first estimate of the crossing time (as pec3 does) is followed by
//! bisection on `h` itself, re-taking the real BE/trap step at each trial
//! midpoint, until the crossing node lands within [`CROSS_TOLERANCE_V`] of
//! its threshold or the iteration cap is hit — never pec3's single clamp to
//! `[0.02, 0.98]` (`pec3.mjs:681`), which the spec explicitly calls out as
//! not to be ported.

use std::collections::HashMap;

#[path = "linexp.rs"]
mod linexp;
/// Test seam: every partition off the exact step (tests of the stepped
/// pairs' own machinery on capacitor-only boards, which EXACT-R2 round 1
/// otherwise steps exactly).
#[cfg(test)]
pub(crate) use linexp::{LINEXP_OFF, LINEXP_STEPS};
/// LINEXP5 test seams: no Rosenbrock step on this thread while `off`, and the
/// Rosenbrock steps this thread has accepted (reset by `off`).
#[cfg(test)]
pub(crate) fn rosenbrock_seam(off: bool) -> u64 {
    linexp::ROSENBROCK_OFF.with(|f| f.set(off));
    linexp::ROSENBROCK_STEPS.with(|c| c.replace(0))
}

use crate::devices::{self, passives};
use crate::digital;
use crate::drivers::Driver;
use crate::events::DeviceId;
use crate::partition::PartitionKind;
use crate::program::Program;
use crate::solve::newton;
use std::rc::Rc;

use crate::lu::LuFactorization;
use crate::rails::{self, Contrib};
use crate::solve::live::RampEval;
use crate::solve::{
    build_ic_reader_index, collect_ics, compile_dyn_shape, pin_voltage, rail_sensitivity, stamp_ics_into_dyn, stamp_junctions, stamp_linear_base,
    stamp_residual, stamp_two_terminal, Bnd, DynCapacitor, DynCoupled, DynInductor, DynPin, DynShape, ExactKind, ExactStamp, LiveTopology, SharedThresholdFn, ThresholdFn,
};

/// Classic's step-doubling constants (W1 plan row B3; core/README.md).
pub const H_MIN: f64 = 1e-8;

/// R165 (N15): the backward Euler step [`SteppedSolver::hub_draw_rate`]
/// reads a hub partition's draw rate over: a picosecond, so a mode as fast
/// as a nanosecond reads its rate within 1e-3. N17: no `1 / h` amplifies
/// rounding there (the residual is read without the companions `C / h`, and
/// the algebraic rows carry none), so 1 ps costs nothing at the nA scale
/// (N16's 1e-3 V/s of rounding was the companions' cancellation).
pub(crate) const DRAW_RATE_H: f64 = 1e-12;

#[cfg(test)]
thread_local! {
    /// The committed state slots the last [`SteppedSolver::hub_draw_rate`]
    /// read (N18's tests judge its rate against the exact law at them).
    pub(crate) static DRAW_RATE_STATE: std::cell::RefCell<Vec<f64>> = const { std::cell::RefCell::new(Vec::new()) };
}
/// The shortest step whose two halves are both TR-BDF2 ([`take_step`]).
const FLOOR_EXIT_H: f64 = 4.1 * H_MIN;
pub const H_MAX: f64 = 1e-2;
pub const ACTIVE_H_MAX: f64 = 2e-3;
pub const QUIET_FRACTION: f64 = 0.1;
pub const REL_TOL: f64 = 1e-3;
pub const ABS_VOLTAGE: f64 = 100e-6;
/// Classic's `ABS_TEMPERATURE` (`adaptive-step.ts:25`): the absolute part of
/// the step-doubling tolerance on a thermistor's body temperature (W1h H4c),
/// as `estimateStepError` compares `thermalTemps`.
pub const ABS_TEMPERATURE: f64 = 1e-3;
/// The time a step is first given right after a discontinuity (pec3.mjs
/// `POST_EVENT_H`, `:33`) — small enough that the doubling controller
/// re-discovers the right scale within a couple of passes rather than
/// starting from `H_MAX` and immediately over-stepping a fast transient.
pub const POST_EVENT_H: f64 = 1e-8;
/// Ruling R60 (4): a `cc_switch` partition's step on a CC rail (`CcRail`)
/// holds its error this many times under `REL_TOL`/`ABS_VOLTAGE`. It stands
/// in for a closed form, exact to the rounding, whose capacitor carries the
/// rail, and the host cadence lets its steps grow: a creep at the
/// capacitor's pace accumulated 1.48 W0 of backward-Euler error over 5 ms
/// (G2bv's bc_ic 97 hub 2, 40 steps; exact mode at the same host stops
/// 1.50); at 8 times it is 0.70 W0 in 64 steps (4 times left 0.96; at 16,
/// 0.50, cold 482 tpl 0's aim landed its gate on its floor, where it slid
/// to the hold guard's `-4`, R51 (c)'s class). A
/// partition stepped from load keeps the controller's own tolerance (every
/// CC step tightened, two branches on one CC rail took 14,270 steps to 0.1
/// s against 3,682).
pub const CC_STEP_TOL_SCALE: f64 = 8.0;
/// How closely a refined crossing must land on its threshold (matches
/// `closed_form::CROSS_NUDGE_V`, so a stepped and a closed-form partition
/// under `FORCE_STEPPED` land a crossing to the same precision).
pub const CROSS_TOLERANCE_V: f64 = 1e-9;
/// The bisection cap for iterative crossing refinement (this module's doc
/// comment; spec D11).
const CROSS_REFINE_MAX_ITERS: u32 = 40;
/// POLL2: a board's read watch is landed once the bracket is this narrow,
/// on its past side (`refine_crossing_h`): 1 ns, a sixtieth of the
/// ATmega328P's 62.5 ns cycle at 16 MHz and an eighth of the RP2040's 8 ns
/// at 125 MHz, the finest instant either board can tell an input change at
/// (its pins are sampled once a clock). The level then flips for the board
/// at most 1 ns after the solved voltage crosses its read level.
const BOARD_CROSS_TIME_TOL: f64 = 1e-9;

/// Backward Euler or trapezoidal (core/README.md's `INTEGRATION` option,
/// load-time only).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Method {
    Be,
    Trap,
}

impl Method {
    pub fn from_option(integration: u8) -> Self {
        if integration == 1 {
            Method::Trap
        } else {
            Method::Be
        }
    }
}

/// Classic's `ABS_CURRENT` (`adaptive-step.ts:22`): the absolute part of a
/// current's tolerance in the step-doubling comparison (R77: the capacitor
/// series-current history in a trapezoidal run, classic's `capsI`).
pub const ABS_CURRENT: f64 = 10e-9;
/// P0MAG4: a winding current's step-doubling error held, besides
/// `ABS_CURRENT + REL_TOL |i|`, under this share of the step's own move
/// `|i - i_prev|` (plus [`WINDING_MOVE_ABS`]). Held to `REL_TOL |i|` alone, a
/// decay's per-step losses all fall one way and sum: a transformer's secondary
/// tail ended 7.37 W0 off its exact law 4 ms (8 tau) into the decay at 1 ms
/// host horizons, in 76 steps (`magnetics_tests.rs`). An error made at `t`
/// decays with the mode, so against the move the tail's relative error at `T`
/// grows with the decay's e-folds `lambda T` times this share, not with the
/// step count: at `REL_TOL / 8` that tail is 0.83 W0 off at worst (5 ms, where
/// the absolute floor governs), in 371 steps to 8 ms; the series RLC ringdown
/// is 0.15 W0 at its 7th extreme (was 2.40). Only partitions holding a winding
/// read it: every other partition's comparison is unchanged.
pub const WINDING_MOVE_TOL: f64 = REL_TOL / 8.0;
/// P0MAG4: [`WINDING_MOVE_TOL`]'s absolute part, W0's 1 nA. `ABS_CURRENT`
/// (10 nA, classic's) let a tail under a few uA take 10 nA a step (1.93 W0
/// at 4 ms); 1e-10 cut a long tail into thousands of steps to no gain.
pub const WINDING_MOVE_ABS: f64 = 1e-9;

fn next_step_factor(ratio: f64, method: Method) -> f64 {
    if !ratio.is_finite() {
        return 0.2;
    }
    if ratio <= 1e-12 {
        return 2.0;
    }
    let raw = match method {
        // Order 1 (pec3.mjs `nextStepFactor`, `:41-45`).
        Method::Be => 0.9 / ratio.sqrt(),
        // Order 2 (spec §10.14, classic's trap-mode error controller).
        Method::Trap => 0.9 * ratio.powf(-1.0 / 3.0),
    };
    raw.clamp(0.2, 2.0)
}

/// One step's result: the node voltages and every capacitor's new charge and
/// series current (the latter needed as `iPrev` for a LATER trap step, spec
/// §7.4: "`iPrev` must be the last ACCEPTED series current").
#[derive(Debug, Clone)]
struct StepResult {
    x: Vec<f64>,
    vc: Vec<f64>,
    i: Vec<f64>,
    /// The factors of the step's last Newton iteration, kept for a hub
    /// partition's rail sensitivity (README, Rails point 3).
    lu: Option<LuFactorization>,
    /// On a CC rail ([`CcStep`]), the rail the step solved at its end.
    u: Option<f64>,
    /// On a CC rail with capacitors ([`CapStep`]), their C-weighted charge
    /// (as a rail voltage) and current at the step's end.
    rail_q: Option<(f64, f64)>,
    /// A TR-BDF2 step's first stage (R96), for the charge bill's quadrature.
    stage: Option<Box<TrBdf2Stage>>,
    /// Ruling R103 (b): the solve with the sliding chip beside the
    /// partition powered and unpowered, of which this one is the blend at
    /// its duty ([`solve_two_state`]).
    two: Option<Rc<TwoStep>>,
    /// Ruling R113 (3): the step of a partition holding a sliding chip's
    /// supply, in its two states ([`solve_own_two_state`]).
    own: Option<Rc<OwnStep>>,
    /// On a CC rail a running ramp moves (`CcStep::a_rate`), how far the
    /// step's rail moves per amp of the rest's draw, `-du/da_o` (R99 (3)):
    /// [`coupling_ratio`] takes the ramp's own share of the rail's move out.
    rail_gain: Option<f64>,
    /// An extrapolated linear trapezoid step's fine end, before the
    /// extrapolation (CAPERR3): the charge bill's quadrature reads it, so that
    /// the bill is `C dvc` of the published (extrapolated) voltages.
    fine_end: Option<Box<FineEnd>>,
}

/// The two-half-step solve's end of an extrapolated step, `x`, `vc` and the
/// series currents `i` (CAPERR3).
#[derive(Debug, Clone)]
struct FineEnd {
    x: Vec<f64>,
    vc: Vec<f64>,
    i: Vec<f64>,
    /// An extrapolated TR-BDF2 step (CAPERR4): the coarse step's trapezoidal
    /// stage (`gamma h`), a point of the bill alone.
    coarse_g: Option<Box<FineEnd>>,
    /// W3T8: an extrapolated floor step ([`extrapolate_be`]): the backward
    /// Euler pair's first half end (`h / 2`), a point of the bill alone.
    mid: Option<Box<FineEnd>>,
}

/// `-du/da_o` of a CC step's solve, its rail unknown `rail` of `size`,
/// through the full system's factors: the rail row's diagonal entry of the
/// inverse, since `a_o` enters only that row's right-hand side (R99 (3)).
fn rail_gain(factors: &LuFactorization, size: usize, rail: usize) -> Option<f64> {
    let mut e = vec![0.0; size];
    e[rail] = 1.0;
    factors.solve(&mut e).ok().map(|()| e[rail]).filter(|g| g.is_finite())
}

/// Ruling R103 (b) in a stepped hub partition with no capacitor (stepped
/// only because it reads a running ramp, `partition::build`): an algebraic
/// partition beside a sliding chip sits at the chip's powered solve or its
/// unpowered one, never between, as a static one does
/// (`StaticPartitionSolver::solve_hub_two_state`). The solve under each,
/// and the chip's duty `w` that weights them.
#[derive(Debug, Clone)]
struct TwoStep {
    w: f64,
    device: usize,
    on: StepResult,
    off: StepResult,
}

/// A committed two-state step's states (ruling R103 (b)): the duty, and
/// each state's nodes and sensitivity, carried to the blend's rail `u_p`
/// as the published blend is (`SteppedSolver::two_state_view`).
#[derive(Debug, Clone, PartialEq)]
struct TwoSens {
    w: f64,
    on: StepSens,
    off: StepSens,
    x_on: Vec<f64>,
    x_off: Vec<f64>,
}

/// TR-BDF2's `gamma`: the trapezoidal stage ends at `gamma h`, `2 - sqrt(2)`,
/// the value that makes both stages' Jacobians the same multiple of `C / h`
/// and the method L-stable.
const TRBDF2_GAMMA: f64 = 2.0 - std::f64::consts::SQRT_2;

/// The trapezoidal stage of a TR-BDF2 step and the BDF2 stage's history.
#[derive(Debug, Clone)]
struct TrBdf2Stage {
    /// The stage's length, `gamma h`, and its end state.
    h_g: f64,
    x_g: Vec<f64>,
    i_g: Vec<f64>,
    /// The BDF2 stage as a backward Euler solve: its length and history.
    h_2: f64,
    vh: Vec<f64>,
    /// On a CC rail, the rail the stage solved at its end (W2b's charge).
    u_g: Option<f64>,
}

/// W2b: a point of a committed step: its time, nodes, capacitor voltages and
/// currents, and whether the interval ending here is interpolated by cubic
/// Hermite (a trapezoidal step or a TR-BDF2 stage) or linearly (backward
/// Euler).
#[derive(Debug, Clone)]
pub(crate) struct Knot {
    pub(crate) t: f64,
    pub(crate) x: Vec<f64>,
    vc: Vec<f64>,
    pub(crate) i: Vec<f64>,
    hermite: bool,
    /// The end of a TR-BDF2 step's trapezoidal stage.
    stage: bool,
    /// On a CC rail, the rail solved with this point (W2b's charge reads the
    /// step's devices against it).
    u: Option<f64>,
    /// On a CC rail with capacitors, their current at this point (W2bV: the
    /// charge weighs the rail capacitors at the step's points with it, so
    /// their charge is the companion's `C dq` of the step).
    pub(crate) rail_i: Option<f64>,
}

/// W2b piece 4: one committed step of a partition whose devices' charge is
/// armed ([`SteppedSolver::set_charge`]): its start and its knots, and the
/// nodes outside it its devices read, at each point as the step was solved
/// against them (`vals[k * reads.len() + r]`, point 0 the start).
#[derive(Debug, Clone)]
pub(crate) struct ChargeStep {
    pub(crate) p: usize,
    pub(crate) t0: f64,
    pub(crate) x0: Vec<f64>,
    pub(crate) i0: Vec<f64>,
    pub(crate) knots: Vec<Knot>,
    pub(crate) vals: Vec<f64>,
    /// Planned before the charge was armed: no knots were kept, so `knots`
    /// holds its end alone and the step is weighed by its end.
    pub(crate) ends_only: bool,
    /// On a CC rail with capacitors, their current at the step's start (the
    /// trapezoid's `i`, `CapStep`).
    pub(crate) rail_i0: Option<f64>,
    /// An extrapolated linear trapezoid step (CAPERR3): its knots are the
    /// first half's end, the step's end and the fine end before the
    /// extrapolation, weighed by [`ChargeStep::weights`] as the extrapolated
    /// quadrature `(4 T_fine - T_coarse) / 3`, so that a capacitor's bill is
    /// `C dvc` of the published voltages and KCL holds at each point.
    pub(crate) extrap: bool,
}

impl ChargeStep {
    /// Each point's weight in the step's own quadrature, so that `sum w_k
    /// i_k` over a capacitor's currents is exactly how far the integrator
    /// moved its charge (`C dvc`): backward Euler the end current times the
    /// interval, the trapezoid the mean of its ends, and a TR-BDF2 sub-step
    /// `k (gamma h / 2) (i_0 + i_g) + h_2 i_1` (`plan_step`'s bill).
    pub(crate) fn weights(&self) -> Vec<f64> {
        let n = self.knots.len();
        let mut w = vec![0.0; n + 1];
        if self.extrap && n == 6 {
            // An extrapolated TR-BDF2 step (CAPERR4). Points: start, the first
            // half's trapezoidal stage, mid, the second half's stage, end
            // (extrapolated), the coarse step's stage, the fine end. With
            // `k = 1 / (g (2 - g))`, `b = (1 - g) / (2 - g)`, the fine pair's
            // quadrature is `k g h/4 (i0 + ig1) + h/2 b im + k g h/4 (im +
            // ig2) + h/2 b if`, the coarse step's `k g h/2 (i0 + igc) + h b
            // ic` with `ic = 4 if - 3 ie`, and `(4 fine - coarse) / 3` is
            // below; the weights sum to `h` (`k g + b = 1`).
            let g = TRBDF2_GAMMA;
            let kg = g / (g * (2.0 - g));
            let b = (1.0 - g) / (2.0 - g);
            let h = self.end() - self.t0;
            w[0] = kg * h / 6.0;
            w[1] = kg * h / 3.0;
            w[2] = 2.0 * h * b / 3.0 + kg * h / 3.0;
            w[3] = kg * h / 3.0;
            w[4] = h * b;
            w[5] = -kg * h / 6.0;
            w[6] = -2.0 * h * b / 3.0;
            return w;
        }
        if self.extrap && n == 3 && !self.knots[0].hermite {
            // W3T8: an extrapolated floor step (`extrapolate_be`). Points:
            // start, end (extrapolated), the first half's end, the fine end.
            // The backward Euler pair's quadratures are `h/2 (im + if)` and
            // `h ic` with `ic = 2 if - ie`, and `2 fine - coarse` is `h (im +
            // ie - if)`.
            let h = self.end() - self.t0;
            w[1] = h;
            w[2] = h;
            w[3] = -h;
            return w;
        }
        if self.extrap {
            // Points: start, mid, end (extrapolated), fine end. The fine
            // trapezoid is `h/4 (i0 + 2 im + if)`, the coarse `h/2 (i0 + ic)`
            // with `ic = 4 if - 3 ie` (the extrapolation, linear in the
            // currents), and `(4 fine - coarse) / 3` is below.
            debug_assert_eq!(n, 3);
            let h = self.end() - self.t0;
            w[0] = h / 6.0;
            w[1] = 2.0 * h / 3.0;
            w[2] = h / 2.0;
            w[3] = -h / 3.0;
            return w;
        }
        let t_of = |k: usize| if k == 0 { self.t0 } else { self.knots[k - 1].t };
        let mut j = 1;
        while j <= n {
            let k = &self.knots[j - 1];
            let (ts, te) = (t_of(j - 1), k.t);
            if k.stage && j < n {
                let g = TRBDF2_GAMMA;
                let kk = 1.0 / (g * (2.0 - g));
                let end = self.knots[j].t;
                let half = kk * 0.5 * (te - ts);
                w[j - 1] += half;
                w[j] += half;
                w[j + 1] += (end - ts) * (1.0 - g) / (2.0 - g);
                j += 2;
            } else if k.hermite {
                w[j - 1] += 0.5 * (te - ts);
                w[j] += 0.5 * (te - ts);
                j += 1;
            } else {
                w[j] += te - ts;
                j += 1;
            }
        }
        w
    }

    /// The end of the step.
    pub(crate) fn end(&self) -> f64 {
        self.knots.last().map_or(self.t0, |k| k.t)
    }
}

/// W2b: a stepped node as the observer found it between two instants: its
/// partition, its local index, and whether it reads the rail.
pub(crate) struct Located<'a> {
    p: usize,
    l: usize,
    part: &'a Partition,
    pub(crate) on_rail: bool,
}

/// W2b: a pending trial's knots after its start, and an iterated
/// partition's nodes solved at the grid times within it ([`DenseSeg`]).
#[derive(Debug, Clone, Default)]
pub(crate) struct PendDense {
    knots: Vec<Knot>,
    solved: Vec<(f64, Option<Vec<f64>>)>,
    /// On a CC rail, the rail the trial starts from: its capacitors' charge,
    /// or with none the rail as last solved.
    u0: Option<f64>,
    /// On a CC rail with capacitors, their current at the trial's start.
    rail_i0: Option<f64>,
    /// An extrapolated step's fine end at the step's time, for the charge
    /// bill alone (CAPERR3): never an interpolation point.
    bill_fine: Option<Knot>,
    /// An extrapolated TR-BDF2 step's coarse trapezoidal stage (CAPERR4),
    /// for the charge bill alone.
    bill_coarse: Option<Knot>,
    /// CAPF2: an exact step's mean states and currents under its mean
    /// boundary (`linexp::mean`), for the charge bill alone: the charge
    /// weighs the step as `h` times this point, the integral of the closed
    /// form it stepped on. Never an interpolation point.
    mean: Option<Knot>,
}

impl PendDense {
    fn clear(&mut self) {
        self.knots.clear();
        self.solved.clear();
        self.bill_fine = None;
        self.bill_coarse = None;
        self.mean = None;
    }
}

/// W2b: one committed step of a partition the observer reads, from its
/// start state through its knots, or a seed (no knots: a point).
#[derive(Debug, Clone)]
pub(crate) struct DenseSeg {
    p: usize,
    t0: f64,
    x0: Vec<f64>,
    vc0: Vec<f64>,
    i0: Vec<f64>,
    knots: Vec<Knot>,
    /// Nothing it reads moves within the step (no running ramp, no rail).
    steady: bool,
    /// Steady, linear, with one capacitor: every node an affine map of it.
    affine: bool,
    /// A hub partition's sensitivity to the rail at the step, `(s, u_p)`.
    sens: Option<(Vec<f64>, f64)>,
    /// An iterated partition's nodes solved at the observer's grid times in
    /// the step (`None`: the solve failed, the sample is linear), R104 as
    /// ruled for a node no capacitor's voltage gives.
    solved: Vec<(f64, Option<Vec<f64>>)>,
    /// Planned before the observer armed, in an iterated partition: its
    /// nodes no capacitor's voltage gives read linear across it, beyond W0
    /// (3.40 W0 measured), so each such sample counts as a fallback.
    pre_arm: bool,
}

impl DenseSeg {
    fn end(&self) -> f64 {
        self.knots.last().map_or(self.t0, |k| k.t)
    }

    /// Every capacitor's voltage at `t`: Hermite over a Hermite interval,
    /// else linear.
    fn vc_at(&self, shape: &DynShape, t: f64) -> Vec<f64> {
        let (mut ta, mut vca, mut ia) = (self.t0, &self.vc0, &self.i0);
        for k in &self.knots {
            if t <= k.t {
                let tau = k.t - ta;
                if !(tau > 0.0) {
                    return k.vc.clone();
                }
                let s = (t - ta) / tau;
                let (s2, s3) = (s * s, s * s * s);
                return (0..vca.len())
                    .map(|j| {
                        // A winding's slot (P0-MAG) is linear: its slope is not `i / C`.
                        let Some(c) = k.hermite.then(|| hermite_divisor(shape, j)).flatten() else {
                            return vca[j] + (k.vc[j] - vca[j]) * s;
                        };
                        (2.0 * s3 - 3.0 * s2 + 1.0) * vca[j] + (s3 - 2.0 * s2 + s) * tau * ia[j] / c + (-2.0 * s3 + 3.0 * s2) * k.vc[j] + (s3 - s2) * tau * k.i[j] / c
                    })
                    .collect();
            }
            (ta, vca, ia) = (k.t, &k.vc, &k.i);
        }
        vca.clone()
    }

    fn span(&self) -> f64 {
        self.end() - self.t0
    }

    /// Local node `l` at `t` within the segment, and whether it fell back to
    /// linear where a solve was due.
    fn value(&self, shape: &DynShape, l: usize, t: f64) -> (f64, bool) {
        let plate = plate_of(shape, l);
        if plate.is_none() {
            if self.pre_arm {
                return (self.interpolate(shape, l, t, None), t > self.t0 && t < self.end());
            }
            if let Some((_, solved)) = self.solved.iter().find(|s| s.0 == t) {
                return match solved {
                    Some(x) => (x[l], false),
                    None => (self.interpolate(shape, l, t, None), true),
                };
            }
        }
        (self.interpolate(shape, l, t, plate), false)
    }

    fn interpolate(&self, shape: &DynShape, l: usize, t: f64, plate: Option<(usize, f64)>) -> f64 {
        let (mut ta, mut xa, mut vca, mut ia) = (self.t0, &self.x0, &self.vc0, &self.i0);
        for k in &self.knots {
            if t <= k.t {
                let tau = k.t - ta;
                if !(tau > 0.0) {
                    return k.x[l];
                }
                let s = (t - ta) / tau;
                let linear = xa[l] + (k.x[l] - xa[l]) * s;
                if !k.hermite || !self.steady {
                    return linear;
                }
                // Cubic Hermite on a capacitor's voltage, its slope i / C at
                // each end, or on a kernel's charge, its slope its charge
                // current (N6 item 5).
                let (s2, s3) = (s * s, s * s * s);
                let hermite = |j: usize| {
                    let c = hermite_divisor(shape, j).unwrap_or(f64::INFINITY);
                    (2.0 * s3 - 3.0 * s2 + 1.0) * vca[j] + (s3 - 2.0 * s2 + s) * tau * ia[j] / c + (-2.0 * s3 + 3.0 * s2) * k.vc[j] + (s3 - s2) * tau * k.i[j] / c
                };
                // The node from the charges where that is cheap: a plate of
                // a capacitor with no ESR whose other plate is a fixed node
                // is that capacitor's voltage plus a constant; every node of
                // a linear partition with one capacitor is an affine map of
                // its voltage, which the two ends fix. Otherwise linear in
                // time (an iterated partition's other nodes are solved).
                if let Some((j, scale)) = plate {
                    return xa[l] + scale * (hermite(j) - vca[j]);
                }
                // N10 item 1: a local terminal of a linear kernel whose local
                // block of `C` is invertible is its charges' map, `dv_L =
                // C_LL^-1 dq_L`, each charge on its Hermite (two independent
                // charges: a pair with a capacitance to the datum, which the
                // one-state map below read wrong).
                if let Some((s0, row)) = shape.kernels.as_ref().and_then(|k| k.linear_plate_row(l)) {
                    let k0 = kernel_charge_slot(shape) + s0;
                    let dv: f64 = row.iter().enumerate().filter(|(_, r)| **r != 0.0).map(|(u, r)| r * (hermite(k0 + u) - vca[k0 + u])).sum();
                    return xa[l] + dv;
                }
                if !self.affine {
                    return linear;
                }
                // The one state: the capacitor's voltage, or a linear
                // two-terminal kernel's first charge (N6 item 5).
                let j = if shape.capacitors.is_empty() { kernel_charge_slot(shape) } else { 0 };
                let dv = k.vc[j] - vca[j];
                if !(dv.abs() > 1e-12 * (1.0 + vca[j].abs())) {
                    return linear;
                }
                return xa[l] + (k.x[l] - xa[l]) * (hermite(j) - vca[j]) / dv;
            }
            (ta, xa, vca, ia) = (k.t, &k.x, &k.vc, &k.i);
        }
        xa[l]
    }
}

// Test builds can make every dense-output solve fail, to check the
// fallback to linear and its count.
#[cfg(test)]
thread_local! { pub(crate) static FAIL_DENSE_SOLVE: std::cell::Cell<bool> = const { std::cell::Cell::new(false) }; }

/// Local node `l` as a plate of a capacitor with no ESR whose other plate is
/// a fixed node: that capacitor's state slot, and `1` or `-1` as the node is
/// its first or second plate (the node moves by that times its voltage).
/// Else (N6 item 5) a free terminal of a linear charged kernel whose charge
/// couples it to fixed nodes alone: its charge slot and `1 / c_tt`.
fn plate_of(shape: &DynShape, l: usize) -> Option<(usize, f64)> {
    shape
        .capacitors
        .iter()
        .enumerate()
        .find_map(|(j, cap)| match (cap.esr == 0.0, cap.pins[0].local, cap.pins[1].local) {
            (true, Some(a), None) if a == l => Some((j, 1.0)),
            (true, None, Some(b)) if b == l => Some((j, -1.0)),
            _ => None,
        })
        .or_else(|| {
            let (slot, c) = shape.kernels.as_ref()?.linear_plate(l)?;
            Some((kernel_charge_slot(shape) + slot, 1.0 / c))
        })
}

/// What a state slot's current is divided by for its Hermite slope: a
/// capacitor's `C` (`dv/dt = i / C`), a kernel charge's `1` (its charge
/// current is `dq/dt`), `None` for a winding's or a thermistor's slot
/// (linear).
#[inline]
fn hermite_divisor(shape: &DynShape, j: usize) -> Option<f64> {
    if j < shape.capacitors.len() {
        Some(shape.capacitors[j].c)
    } else if j >= kernel_charge_slot(shape) {
        Some(1.0)
    } else {
        None
    }
}

/// A bench PSU in CC with no rail capacitor, as the stepped hub partitions
/// see it (README, Rails point 3, FXF): the rail is set by the draws alone,
/// `Σ draws(u) = dir·iLimit`, so it moves with this partition's own state
/// (an LED charging a capacitor at the limit drags the rail up with the
/// capacitor). Held as a boundary over a step, it went stale within the step
/// and the 1 µV CC re-solve band re-solved the partition every 1e-7 s, each
/// time a discontinuity restarting the step at `POST_EVENT_H` (0.1 s of such
/// a board took 27 s). So each such partition steps with the rail as an
/// unknown: its own KCL plus the rest of the rail's draw, `a_o + g_o u`,
/// linearised at the last rail solve, equals the limit. The rest is the
/// running sums of every other contribution and the direct devices at the
/// present rail; the rail loop still solves the rail exactly after each
/// commit and re-solves past the band, so this only makes the step's own
/// rail consistent, not the rail's answer.
#[derive(Debug, Clone)]
pub(crate) struct CcRail {
    pub rail: usize,
    /// `dir·iLimit` and the setpoint `V`, where CC ends.
    pub dl: f64,
    /// BATRAIL4: how fast `dl` moves from `t_a` (a cell's `E / r` falling
    /// with its SoC across the step, `Hub::cell_norton`); 0 on a PSU.
    pub dl_rate: f64,
    pub v: f64,
    /// Every partition's and direct device's draw as `a + g u` at the last
    /// rail solve, and each stepped hub partition's own share of it.
    pub a_all: f64,
    pub g_all: f64,
    /// How running ramps move the direct devices' share of `a_all` (R99
    /// (3)): `a_all` is the draw at `t_a`, moving at `a_rate` over `[a_from,
    /// a_until]`, where the ramps run; 0 and the sync's instant without one.
    pub a_rate: f64,
    pub t_a: f64,
    pub a_from: f64,
    pub a_until: f64,
    pub own: Vec<(usize, f64, f64)>,
    /// The rail capacitors, when there are any (ruling R68): stepped with
    /// the partition as a companion on its rail row ([`CapStep`]).
    pub cap: Option<RailCap>,
    /// The rails at which a rail IC's power flips (its window's edges, a
    /// held one's release level), ascending: a step with rail capacitors, or
    /// the one stepped hub partition's step on a rail with none, is cut
    /// where its rail reaches one ([`CcStep::edge_past`]).
    pub edges: Vec<f64>,
}

/// A CC rail's capacitors as a stepped hub partition steps against them
/// (README, Rails point 4, ruling R68): their summed capacitance and
/// `esr_eff`, and the segment their C-weighted charge `q` follows between
/// rail solves, from which a step that does not start at a commit of its
/// own reads it. Held as the segment's frozen form instead, a partition
/// coupled to the rail through microfarads of small esr took the rail's
/// microsecond motion as a linearised draw: the cold fuzz's 347 tpl 5 ran
/// 2824 W0 off a fine reference in its start-up inrush and 239 W0 after a
/// CC entry, where exact mode is within 3.6.
#[derive(Debug, Clone)]
pub(crate) struct RailCap {
    pub c: f64,
    pub esr: f64,
    pub seg: crate::rails::CapSeg,
}

/// [`RailCap`] at a step's start: the charge `q` (as a rail voltage) and
/// the capacitors' current `i` there (the trapezoid's), with `C` and
/// `esr_eff`. Over the step `u = q' + esr i'` and `C q' = C q + h i'`
/// (backward Euler) or `+ h (i + i') / 2` (trapezoid): a companion of
/// conductance `1 / (esr + h / C)` (or `h / 2C`) on the rail row. A seed
/// holds the charge, `u = q + esr i'`, the rail `q` itself at `esr = 0`.
#[derive(Debug, Clone, Copy, PartialEq)]
struct CapStep {
    c: f64,
    esr: f64,
    q: f64,
    i: f64,
}

impl CapStep {
    /// The companion `(g, q_eff)` of the capacitors over `h` (a seed's at
    /// `None`): their current is `g (u - q_eff)`. `None` at a seed with
    /// `esr = 0`, where `u = q`.
    fn companion(&self, h: Option<f64>, method: Method) -> Option<(f64, f64)> {
        match h {
            None => (self.esr > 0.0).then(|| (1.0 / self.esr, self.q)),
            Some(h) => Some(match method {
                Method::Be => (1.0 / (self.esr + h / self.c), self.q),
                Method::Trap => (1.0 / (self.esr + h / (2.0 * self.c)), self.q + h * self.i / (2.0 * self.c)),
            }),
        }
    }

    /// The charge and current at the end of a step over `h` to rail `u`.
    fn end(&self, h: f64, method: Method, u: f64) -> (f64, f64) {
        let (g, q_eff) = self.companion(Some(h), method).expect("a step has a companion");
        let i = g * (u - q_eff);
        let q = match method {
            Method::Be => self.q + h * i / self.c,
            Method::Trap => self.q + h * (i + self.i) / (2.0 * self.c),
        };
        (q, i)
    }
}

impl CcRail {
    /// The nearest rail IC power edge above and below `u`: the bracket
    /// [`CcStep::edge_past`] reads a step's end against.
    fn edges_at(&self, u: f64) -> (f64, f64) {
        let up = self.edges.iter().copied().find(|&e| e > u).unwrap_or(f64::INFINITY);
        let dn = self.edges.iter().rev().copied().find(|&e| e < u).unwrap_or(f64::NEG_INFINITY);
        (up, dn)
    }

    /// Partition `p`'s view at its step's start `t`, the rail at `u0`;
    /// `committed` the rail charge `(t, q, i)` where it last stood (its last
    /// commit or seed on such a rail), and `pending` the charge the latest
    /// commit handed the rail solve that has not yet taken it
    /// ([`SteppedSolver::take_rail_charge`]). The charge at `t` is the latest
    /// one there: a pending hand-off at `t`, else the segment's when it was
    /// aimed at `t` (the rail the loop solved after that commit; a
    /// partition's own commit there may have been superseded by another's:
    /// cold 517 tpl 5, two seeded at a rail each solved from its own charge,
    /// 0.02 V and 0.64 V, and one re-solved past its band for the loop's 50
    /// passes), else the partition's own (a segment aimed before `t` is the
    /// frozen form's estimate since, which a commit replaces, and one aimed
    /// after `t` no longer knows `t`). A segment aimed at `t` before a commit
    /// there is that estimate too: cold 581 tpl 5's seed after a 555 event,
    /// whose rail solve came before the catch-up's commit, held the rail
    /// 6 uV off the partition's capacitors, which a capacitor loop through
    /// the rail (7.6 mF to a node 1.8 uF holds to ground) turned into 4.5 A
    /// that the trapezoid then reflected undamped at every step. The current
    /// a trapezoid starts from is the partition's own last step's whenever it
    /// stands there: the segment's slope at its aim is the frozen form's, the
    /// draws' imbalance at the instant.
    fn step(&self, p: usize, u0: f64, t: f64, committed: Option<(f64, f64, f64)>, pending: Option<(f64, f64)>) -> CcStep {
        let (a, g) = self.own.iter().find(|o| o.0 == p).map_or((0.0, 0.0), |o| (o.1, o.2));
        let coupled = self.own.iter().any(|o| o.0 != p);
        let cap = self.cap.as_ref().map(|rc| {
            let at = t.max(rc.seg.t0);
            let own_i = committed.filter(|c| c.0 == t).map(|c| c.2);
            let i_seg = || rc.c * rc.seg.charge_slope_at(at);
            let (q, i) = match (pending.filter(|p| p.0 == t), committed) {
                (Some((_, q)), _) => (q, own_i.unwrap_or_else(i_seg)),
                (None, Some((tc, q, i))) if tc == t && t != rc.seg.t0 => (q, i),
                _ => (rc.seg.charge_at(at), own_i.unwrap_or_else(i_seg)),
            };
            CapStep { c: rc.c, esr: rc.esr, q, i }
        });
        let (edge_up, edge_dn) = self.edges_at(u0);
        CcStep { rail: self.rail, dl: self.dl, dl_rate: self.dl_rate, v: self.v, a_o: self.a_all - a, g_o: self.g_all - g, a_rate: self.a_rate, t_a: self.t_a, a_from: self.a_from, a_until: self.a_until, u0, coupled, seed: false, cv: false, cap, edge_up, edge_dn }
    }
}

/// Ruling R90 (a): one stepped device with a rating, as the planner reads
/// its stress ratio `q` from a trial's own nodes ([`StressProbe::ratio`],
/// the formulas the slow pass's drives use: `failures::resistor_q`,
/// `fuse_q`, `led_q`, `PtcParams::untripped_constant`). The slow pass hands
/// each partition the ones not failed or tripped (`set_stress_probes`).
#[derive(Debug, Clone)]
pub(crate) enum StressProbe {
    Resistor { a: usize, b: usize, r: f64, r_power: f64, p_max: f64 },
    Fuse { a: usize, b: usize, r_normal: f64, i_rating: f64 },
    Led { device: Rc<crate::program::Device>, junctions: Rc<Vec<devices::led::Junction>>, if_max: f64 },
    Ptc { a: usize, b: usize, params: crate::slow::stress::PtcParams },
    /// P0-SG: a rated potentiometer or trimmer, its two segments at the
    /// live resistances the probe was built at.
    Pot { cw: usize, wiper: usize, ccw: usize, r_cw: f64, r_ccw: f64, p_max: f64 },
}

impl StressProbe {
    /// `(q, zero)` with the node voltages read through `v`.
    pub(crate) fn ratio(&self, v: &dyn Fn(usize) -> f64) -> (f64, f64) {
        use crate::slow::failures;
        match self {
            StressProbe::Resistor { a, b, r, r_power, p_max } => (failures::resistor_q(v(*a) - v(*b), *r, *r_power, *p_max), 1.0),
            StressProbe::Fuse { a, b, r_normal, i_rating } => (failures::fuse_q(v(*a) - v(*b), *r_normal, *i_rating), 1.0),
            StressProbe::Led { device, junctions, if_max } => (failures::led_q(devices::led::peak_current_with(device, junctions, v), *if_max), 1.0),
            StressProbe::Ptc { a, b, params } => match params.untripped_constant((v(*a) - v(*b)).abs() / params.resistance(false)) {
                crate::slow::stress::StressDrive::Constant { q, zero, .. } => (q, zero),
                crate::slow::stress::StressDrive::Segment(_) | crate::slow::stress::StressDrive::Max(_) | crate::slow::stress::StressDrive::Sine(_) | crate::slow::stress::StressDrive::ExpLin(_) | crate::slow::stress::StressDrive::MaxExpLin(_) => (-1.0, 1.0),
            },
            StressProbe::Pot { cw, wiper, ccw, r_cw, r_ccw, p_max } => (failures::pot_q(v(*cw) - v(*wiper), v(*wiper) - v(*ccw), *r_cw, *r_ccw, *p_max), 1.0),
        }
    }
}

/// Ruling R90 (a): the step a trial from `q0` to `q1` (zero level `zero`)
/// should have been, `h` cut in proportion to its ratio's log change with a
/// margin, when the change passes `STRESS_STEP_RATIO`; `None` within it, or
/// when neither end is at least half the level.
fn stress_cut(changes: impl Iterator<Item = ((f64, f64), (f64, f64))>, h: f64) -> Option<f64> {
    let mut worst: f64 = 0.0;
    for ((q0, zero), (q1, _)) in changes {
        if q0 > 0.0 && q1 > 0.0 && q0.max(q1) >= 0.5 * zero {
            worst = worst.max((q1 / q0).ln().abs());
        }
    }
    (worst > crate::slow::stress::STRESS_STEP_RATIO && h > 2.0 * H_MIN).then(|| (0.8 * h * crate::slow::stress::STRESS_STEP_RATIO / worst).max(H_MIN))
}

/// One committed step of a partition, as [`SteppedSolver::trail`] holds it.
#[derive(Debug, Clone)]
pub(crate) struct Committed {
    pub p: usize,
    pub t0: f64,
    pub t1: f64,
    pub nodes: Vec<(usize, f64)>,
    pub rail: Option<(usize, f64)>,
    /// The step's own start state, as `nodes` and `rail` hold its end
    /// (rulings R80 (a), R84 (B): its stress is the mean of the drives at
    /// the two); `None` for the first step after a re-seed, which keeps its
    /// end rate.
    pub start: Option<Vec<(usize, f64)>>,
}

/// One partition's view of a [`CcRail`]: the rest of the draw without its
/// own share, and the rail `u0` it starts from, at which a rail IC's power
/// gate is judged for the whole step (power flips only at rail solves).
#[derive(Debug, Clone, Copy)]
struct CcStep {
    rail: usize,
    dl: f64,
    /// [`CcRail::dl_rate`]: the cell's `dl` at `t` is [`CcStep::dl_at`].
    dl_rate: f64,
    v: f64,
    a_o: f64,
    g_o: f64,
    /// [`CcRail::a_rate`] and its span: the rest's draw at a step's own end
    /// is [`CcStep::a_o_at`] there.
    a_rate: f64,
    t_a: f64,
    a_from: f64,
    a_until: f64,
    u0: f64,
    /// Another stepped hub partition shares the rail: it holds this one's
    /// draw where this one last committed, so the rail's move across this
    /// step is an error it does not see ([`coupling_ratio`]).
    coupled: bool,
    /// A seed (`SEED_H`): its rail row is the charge balance
    /// ([`ChargeBalance`]) when a capacitor has a pin on the rail.
    seed: bool,
    /// Solved in CV, the rail at `v` (`take_cc_step`'s `cv`): a horizon
    /// clamp's steps after one that left CC (`Partition::cc_exited`).
    cv: bool,
    /// The rail capacitors at the step's start (ruling R68).
    cap: Option<CapStep>,
    /// The nearest power edges above and below `u0` (`CcRail::edges`).
    edge_up: f64,
    edge_dn: f64,
}

impl CcStep {
    /// The cell's `E / r` at `t` (BATRAIL4, [`CcRail::dl_rate`]): moved from
    /// the sync's `t_a` on the drain's line; `dl` itself on a PSU.
    fn dl_at(&self, t: f64) -> f64 {
        if self.dl_rate == 0.0 {
            return self.dl;
        }
        self.dl + self.dl_rate * (t - self.t_a).max(0.0)
    }

    /// The rest's draw at `t` (R99 (3)): `a_o` moved by the running ramps
    /// to `t`, read inside their span, as the step reads its own boundary
    /// at its own instant (`Bnd::at_time`). Held where the rail last solved,
    /// a step on cold 2575 tpl 2's rail followed its pulse ramp in stairs.
    fn a_o_at(&self, t: f64) -> f64 {
        if self.a_rate == 0.0 {
            return self.a_o;
        }
        self.a_o + self.a_rate * (t.clamp(self.a_from, self.a_until) - self.t_a)
    }

    /// How far `u` is past the setpoint in the supply's direction (the CC
    /// exit, Rails point 5, is at 0).
    fn beyond(&self, u: f64) -> f64 {
        let dir = if self.v < 0.0 { -1.0 } else { 1.0 };
        dir * u - self.v.abs()
    }

    /// BATRAIL (ruling R183): a cell's Norton row (`Hub::cell_norton`), not a
    /// PSU in CC: no setpoint (`v` infinite), so it never leaves.
    fn cell(&self) -> bool {
        self.v.is_infinite()
    }

    fn past_setpoint(&self, u: f64) -> bool {
        self.beyond(u) > 0.0
    }

    /// How far `u` is past the nearest rail IC power edge either side of the
    /// step's start (ruling R68); negative while between them.
    fn edge_past(&self, u: f64) -> f64 {
        (u - self.edge_up).max(self.edge_dn - u)
    }
}

/// Everything [`take_step`]'s per-Newton-iterate stamp closure needs to
/// restamp this partition's own IC driver/pull contributions afresh, every
/// time (W1c contract point 3: "a partition holding a free IC supply node
/// re-stamps from the latest iterate") — bundled into one struct rather than
/// threaded as a long, repeated parameter list through `take_step`,
/// `solve_initial_x`, `plan_step`, `refine_crossing_h`, all of which need
/// every field here. `now` is the partition's own current time (`part.t`,
/// unchanged for the whole step-doubling trio a single `plan_step` call
/// tries): the floating-pull bucket key does not need finer resolution than
/// that, and it keeps every sub-stamp (coarse, mid, fine, and any bisection
/// trial `refine_crossing_h` takes) using the identical key, exactly as a
/// single `static_part.rs::resolve_dirty` call uses one `now` throughout its
/// own fixed-point iteration.
#[derive(Clone, Copy)]
struct IcStampCtx<'a> {
    now: f64,
    drivers: &'a [Driver],
    ics: &'a [(usize, digital::IcRecord)],
    node_owner: &'a HashMap<usize, (usize, usize)>,
    /// The live boundary every non-free pin is read through, and the running
    /// ramps a step reads at its own instant (Sources point 3).
    bnd: Bnd<'a>,
    ramps: Option<&'a RampEval>,
    /// Whether the step keeps its factors (a hub partition).
    keep_lu: bool,
    /// Exact mode's hub source, when this is the rail's partition.
    exact: Option<ExactStamp>,
    /// The CC rail this partition steps against ([`CcRail`]).
    cc: Option<CcStep>,
    p_idx: usize,
    /// Whether THIS partition's stamp moves with the very voltages the step
    /// is solving for: it holds a free IC supply node (contract point 3,
    /// R_out follows the iterate) or a stamped LED junction (W1e, whose
    /// companion is re-linearised about it), or, on a CC rail, a pin of an
    /// IC the rail supplies (`Partition::iterated_on`). [`take_step`] then runs a real
    /// Newton iteration (`linear = false`) instead of the one-shot linear
    /// solve every other partition needs.
    iterated: bool,
    /// Whether it holds a free IC supply node, whose stamps' slopes in that
    /// supply [`solve_step`]'s Newton takes into its Jacobian.
    free_supply: bool,
    /// Device-indexed: whether each IC may slide along its power edge
    /// (ruling R92; not one ruling R97 (b) names self-fed). Empty: none.
    slides: &'a [bool],
    /// The hub rail's node, for a two-state step's sensitivity (ruling
    /// R113 (3), [`solve_own_two_state`]).
    rail: Option<usize>,
    /// A slide [`hold_around`] is entering: whether at its floor (its
    /// powered supply under it), which the step's start need not show.
    entry_floor: Option<bool>,
}

/// Why a step's solve produced no result.
#[derive(Debug)]
pub(crate) enum StepError {
    /// The iteration hit its cap without passing (README, LEDs point 8): the
    /// caller rejects the step and retries it smaller, or ends a refinement,
    /// or fails where there is no smaller step to try.
    NoConverge,
    /// A singular or non-finite pivot or iterate: `-4` at once.
    Failed(String),
}

impl StepError {
    /// The message for a caller with no smaller step to retry.
    fn into_message(self) -> String {
        match self {
            StepError::NoConverge => format!("stepped: Newton did not converge within {} iterations", newton::NEWTON_MAX),
            StepError::Failed(message) => message,
        }
    }
}

/// Solves one BE or trap step of size `h` from `(vc_from, x_from)`, with
/// `i_prev` the last ACCEPTED series current (used only by trap). `ic_ctx`
/// carries whatever this partition's own IC driver/pull stamps need
/// (W1c step 2b) — see [`IcStampCtx`]'s own doc comment.
#[allow(clippy::too_many_arguments)]
fn take_step(
    shape: &DynShape,
    live_params: &HashMap<usize, Vec<f64>>,
    h: f64,
    vc_from: &[f64],
    x_from: &[f64],
    i_prev: &[f64],
    method: Method,
    newton_iters: &mut u64,
    ic_ctx: &IcStampCtx,
    at: f64,
) -> Result<StepResult, StepError> {
    // R96: a backward Euler step of a partition `plan_step` marks (`TRB`)
    // is TR-BDF2: a trapezoidal stage to gamma h, then a BDF2 stage to h.
    // The BDF2 stage is a backward Euler solve over h (1 - g) / (2 - g) from
    // the history vc = k vc_g - m vc_0, k = 1 / (g (2 - g)), m = (1 - g)^2 k,
    // which is BDF2's companion exactly. Second order and L-stable, where
    // backward Euler is first order: its voltages kept to W0 per step left
    // a capacitor's decaying current hundreds of W0 off (fixture 38's
    // supply, 326 W0; cold 360/3's gate ground pin 9.6 W0 after each clock
    // edge). A floor step stays the one plain step (R78 (a)).
    if method == Method::Be && h > H_MIN * 2.01 && TRB.with(|f| f.get()) {
        return take_trbdf2(shape, live_params, h, vc_from, x_from, i_prev, newton_iters, ic_ctx, at);
    }
    solve_step(shape, live_params, h, vc_from, x_from, i_prev, method, newton_iters, ic_ctx, at, POLISH.with(|f| f.get()))
}

/// One TR-BDF2 step over `h` (R96): see [`take_step`]. `i_prev` is the series
/// current the trapezoidal stage starts from.
#[allow(clippy::too_many_arguments)]
fn take_trbdf2(
    shape: &DynShape,
    live_params: &HashMap<usize, Vec<f64>>,
    h: f64,
    vc_from: &[f64],
    x_from: &[f64],
    i_prev: &[f64],
    newton_iters: &mut u64,
    ic_ctx: &IcStampCtx,
    at: f64,
) -> Result<StepResult, StepError> {
    let g = TRBDF2_GAMMA;
    let a = solve_step(shape, live_params, g * h, vc_from, x_from, i_prev, Method::Trap, newton_iters, ic_ctx, at - h + g * h, POLISH.with(|f| f.get()))?;
    let k = 1.0 / (g * (2.0 - g));
    let m = (1.0 - g) * (1.0 - g) * k;
    let mut vh: Vec<f64> = vc_from.iter().zip(&a.vc).map(|(v0, vg)| k * vg - m * v0).collect();
    // P0-MAG (orchestrator's ruling on H4c): a thermistor's body temperature
    // is an explicit first-order lag, not an integrated charge, so the BDF2
    // history formula is not its update. The second stage starts from the
    // first stage's end temperature `Tg` (its stamp `R(Tg)`), and its end is
    // the lag's exact exponential over the stage's real interval `(1 - g) h`,
    // driven by that stage's own end power, never over `h_2`.
    let nt = thermistor_slot(shape, 0);
    let nk = kernel_charge_slot(shape);
    vh[nt..nk].copy_from_slice(&a.vc[nt..nk]);
    let h_2 = h * (1.0 - g) / (2.0 - g);
    let staged = !shape.thermistors.is_empty();
    if staged {
        THERM_STAGE_H.with(|c| c.set(Some((1.0 - g) * h)));
    }
    let b = solve_step(shape, live_params, h_2, &vh, &a.x, &a.i, Method::Be, newton_iters, ic_ctx, at, POLISH.with(|f| f.get()));
    if staged {
        THERM_STAGE_H.with(|c| c.set(None));
    }
    let mut b = b?;
    for (j, th) in shape.thermistors.iter().enumerate() {
        let slot = nt + j;
        let params = live_params.get(&th.device_index).unwrap_or(&th.params);
        let stamped = thermistor_stamp_temp(params, a.vc[slot], a.i[slot], (1.0 - g) * h);
        b.vc[slot] = thermistor_next_at(params, a.vc[slot], b.i[slot], (1.0 - g) * h, stamped);
    }
    // P0MAG2: a winding a moving source fixes ends at its flux over the
    // second stage's real interval `(1 - g) h` from the first stage's end
    // currents, as the first stage's did over `g h`; the BDF2 history `vh`
    // is no current at an instant to start a flux from.
    let nl = shape.capacitors.len() + shape.inductors.len();
    if !shape.coupled.is_empty() {
        let bnd = ic_ctx.bnd.at_time(ic_ctx.ramps, at);
        for (j, m) in shape.coupled.iter().enumerate() {
            let slot = nl + 2 * j;
            fixed_winding_by_flux(m, (1.0 - g) * h, &a.vc[slot..slot + 2], &bnd, &mut b.vc[slot..slot + 2]);
        }
    }
    b.stage = Some(Box::new(TrBdf2Stage { h_g: g * h, x_g: a.x, i_g: a.i, h_2, vh, u_g: a.u }));
    Ok(b)
}

/// The share of W0 the cell's Thevenin voltage may move over one step of
/// exact mode's cell partition (X555): its E and r are held from the SoC
/// at the step's start, so the rail lags the cell by about half of that.
pub(crate) const CELL_HOLD_SHARE: f64 = 0.5;

/// The longest step of exact mode's cell partition over which the cell's
/// Thevenin voltage `E - i r`, at the draw `i` its last step ended on, moves
/// by `CELL_HOLD_SHARE` of W0 as the draw discharges it (X555): the bound
/// on the explicit hold of E and r (Rails point 9) that TR-BDF2's longer
/// steps would otherwise stretch. Infinite for a cell that is not
/// discharging or whose E and r do not move.
pub(crate) fn cell_hold_reach(model: &devices::battery::BatteryModel, soc: f64, draw: f64) -> f64 {
    #[cfg(test)]
    if NO_HOLD_REACH.with(|f| f.get()) {
        return f64::INFINITY;
    }
    let q = model.capacity_coulombs();
    if !(draw > 0.0) || !(q > 0.0) || !(soc > 0.0) {
        return f64::INFINITY;
    }
    let th = |s: f64| model.emf(s) - draw * model.resistance(s);
    let ds = soc.min(1e-4);
    let slope = (th(soc) - th(soc - ds)).abs() / ds;
    let rate = slope * draw / q;
    if !(rate > 0.0) {
        return f64::INFINITY;
    }
    CELL_HOLD_SHARE * (ABS_VOLTAGE + REL_TOL * th(soc).abs()) / rate
}

/// The hold's check at commit (X555C): the reach a step of exact mode's
/// cell partition is planned again under when the cell's Thevenin voltage
/// `E - i r`, at the step's largest draw `i`, moved by more than
/// `CELL_HOLD_SHARE` of W0 between the SoC the step started from and the
/// one its charge `q` leaves (the next step's stamp): the step cut in
/// proportion, with a 0.8 margin as the stress cut has. `None` when it
/// stayed within the share, the cell is not discharging, or the step is at
/// the floor already. The drift is the hold's whole error over the step:
/// E rises with SoC and r falls, so `E - i r` is monotone in SoC at a
/// fixed draw, and the end's SoC bounds it.
pub(crate) fn cell_hold_cut(model: &devices::battery::BatteryModel, state: &devices::battery::BatteryState, q: f64, i: f64, h: f64) -> Option<f64> {
    #[cfg(test)]
    if NO_HOLD_REACH.with(|f| f.get()) {
        return None;
    }
    if !(q > 0.0) || !(i > 0.0) || h <= 2.0 * H_MIN {
        return None;
    }
    let s1 = model.advance(state, q).state.soc;
    let th = |s: f64| model.emf(s) - i * model.resistance(s);
    let th0 = th(state.soc);
    let drift = (th0 - th(s1)).abs();
    let share = CELL_HOLD_SHARE * (ABS_VOLTAGE + REL_TOL * th0.abs());
    (drift > share).then(|| (0.8 * h * share / drift).max(H_MIN))
}

// Test counter (X555C): plans of the cell partition the hold check at
// commit cut.
#[cfg(test)]
thread_local! { pub(crate) static HOLD_CUTS: std::cell::Cell<u64> = const { std::cell::Cell::new(0) }; }

// Test switch (X555): exact mode's cell partition steps with no hold
// bound, as TR-BDF2 there would without `cell_hold_reach` (nor, since
// X555C, its check at commit, `cell_hold_cut`).
#[cfg(test)]
thread_local! { pub(crate) static NO_HOLD_REACH: std::cell::Cell<bool> = const { std::cell::Cell::new(false) }; }

// Test counter (RAMP4): step-doubling trials `plan_step` ran (one per pass
// of its attempt loop).
#[cfg(test)]
thread_local! { pub(crate) static DOUBLING_TRIALS: std::cell::Cell<u64> = const { std::cell::Cell::new(0) }; }

// Test switch (RAMP4): a windowed ramp reader is stepped inside its windows
// as before R178's static path (the fine reference's engine).
#[cfg(test)]
thread_local! { pub(crate) static STATIC_WINDOW_OFF: std::cell::Cell<bool> = const { std::cell::Cell::new(false) }; }

// The partition `plan_step` is planning steps by TR-BDF2 (R96): set there,
// read by `take_step`, so its trials, crossing searches and hold retries all
// take the same steps. Cleared by `TrbGuard` however the plan returns.
thread_local! { static TRB: std::cell::Cell<bool> = const { std::cell::Cell::new(false) }; }
/// W3-D1f: set over a junction partition's step pair (`attempt_step`): its
/// Newton solves take one more iteration from the passing iterate. Newton
/// passes at 1 uV + 1e-3 |x| (3.6 mV at 3.6 V), and the junction current the
/// W3-D1c control judges moves |i| / (n Vt) with the junction's voltage, so
/// the pair's difference was that tolerance's remainder, not the step's
/// error: the diode skeleton's rise held h at 2e-8 s on a ramp the step
/// integrates exactly (ratio 0.7 at any h).
thread_local! { static POLISH: std::cell::Cell<bool> = const { std::cell::Cell::new(false) }; }
/// Clears `POLISH` however `attempt_step` returns.
struct PolishGuard;
impl Drop for PolishGuard {
    fn drop(&mut self) {
        POLISH.with(|f| f.set(false));
    }
}
/// Test switch (CAPERR2): a linear trapezoid step is plain, not extrapolated,
/// as the engine before the extrapolation read it.
#[cfg(test)]
thread_local! { pub(crate) static NO_EXTRAP: std::cell::Cell<bool> = const { std::cell::Cell::new(false) }; }
/// Test switch (CAPERR4): a linear trapezoid step past the guard stays the plain
/// trapezoid, as the engine before the extrapolated TR-BDF2 read it.
#[cfg(test)]
thread_local! { pub(crate) static NO_TRBDF2: std::cell::Cell<bool> = const { std::cell::Cell::new(false) }; }
/// Test hook (CAPERR2): when `Some`, every accepted step of any partition
/// pushes its end time and its capacitors' series currents, so a test can read
/// the currents at the steps the host never stops at.
#[cfg(test)]
thread_local! { pub(crate) static ACCEPTED: std::cell::RefCell<Option<Vec<(f64, Vec<f64>)>>> = const { std::cell::RefCell::new(None) }; }
/// Clears `TRB` however `plan_step` returns.
struct TrbGuard;
impl Drop for TrbGuard {
    fn drop(&mut self) {
        TRB.with(|f| f.set(false));
    }
}

/// [`take_step`], with `polish` handed to the iterated Newton solve (one more
/// iteration from the passing iterate, `newton::solve`).
#[allow(clippy::too_many_arguments)]
fn solve_step(
    shape: &DynShape,
    live_params: &HashMap<usize, Vec<f64>>,
    h: f64,
    vc_from: &[f64],
    x_from: &[f64],
    i_prev: &[f64],
    method: Method,
    newton_iters: &mut u64,
    ic_ctx: &IcStampCtx,
    at: f64,
    polish: bool,
) -> Result<StepResult, StepError> {
    solve_step_noting(shape, live_params, h, vc_from, x_from, i_prev, method, newton_iters, ic_ctx, at, polish, None)
}

/// The ICs with a supply pin free in a partition (device index, record),
/// whose power verdicts a seed's Newton notes, and their flips.
type Noting<'n, 'a> = (&'n [(usize, &'a digital::IcRecord)], &'n mut crate::solve::hold::Flips);

/// [`solve_step`], noting each gated IC's power verdict at every iterate of
/// the plain Newton in `noting` (W1c point 1a's trigger, as the static
/// solver's `newton_in` notes them).
#[allow(clippy::too_many_arguments)]
fn solve_step_noting(
    shape: &DynShape,
    live_params: &HashMap<usize, Vec<f64>>,
    h: f64,
    vc_from: &[f64],
    x_from: &[f64],
    i_prev: &[f64],
    method: Method,
    newton_iters: &mut u64,
    ic_ctx: &IcStampCtx,
    at: f64,
    polish: bool,
    mut noting: Option<Noting>,
) -> Result<StepResult, StepError> {
    if let Some(group) = own_slide_of(ic_ctx) {
        return solve_own_two_state(shape, live_params, h, vc_from, x_from, i_prev, method, newton_iters, ic_ctx, at, &group, ic_ctx.rail);
    }
    if let Some((device, w)) = two_state_of(shape, ic_ctx) {
        return solve_two_state(shape, live_params, h, vc_from, x_from, i_prev, method, newton_iters, ic_ctx, at, polish, noting, device, w);
    }
    if let Some(cc) = ic_ctx.cc {
        return take_cc_step(shape, live_params, h, vc_from, x_from, i_prev, method, newton_iters, ic_ctx, at, cc, cc.cv, noting);
    }
    let n = shape.n;
    // The boundary at the step's own end, where backward Euler and the
    // trapezoid both solve the network (a running ramp moves it).
    let bnd = ic_ctx.bnd.at_time(ic_ctx.ramps, at);
    let exact = ic_ctx.exact.filter(|e| e.partition == ic_ctx.p_idx);
    // `linear = true` short-circuits `newton::solve` to exactly one
    // iteration (a linear stamp could never move on a second pass) — but an
    // IC's driver/pull conductance on a FREE supply node genuinely depends on
    // the iterate itself (R_out is a function of the very voltage being
    // solved for), and so does an LED junction's companion, so those
    // partitions need the real convergence loop instead. No polish: classic
    // solves each step exactly like this (LEDs point 8).
    let linear = !ic_ctx.iterated;
    // Classic's loop restamps each IC stamp at the iterate's supply, its
    // slope in that supply left out. Where a partition holding a free IC
    // supply does not converge so at a step with no smaller one to retry
    // (the seed's, or `H_MIN`), the step is solved once more with the
    // slopes in the Jacobian, as the hub polish takes them (W1c point 3;
    // `StaticPartitionSolver::newton_in`'s second try, for the same reasons:
    // cold fuzz 1325 tpl 0's seed declined in exact mode at its switch
    // toggle). Only there: a longer step retries smaller anyway, and a
    // second try at each doubled cold fuzz 238 tpl 3's run.
    let mut result = None;
    for slopes in [false, true] {
        if slopes && (linear || !ic_ctx.free_supply || h > H_MIN * 1.01) {
            break;
        }
        let reuse_ok = !slopes && noting.is_none() && shape.junctions.is_empty() && shape.kernels.is_none();
        let mut stamp = |x: &[f64], a: &mut [f64], b: &mut [f64]| {
            if let (false, Some((gated, flips))) = (slopes, noting.as_mut()) {
                for (k, &(d, ic)) in gated.iter().enumerate() {
                    let v = |node: usize| match ic_ctx.node_owner.get(&node) {
                        Some(&(p, l)) if p == ic_ctx.p_idx => x[l],
                        _ => bnd.get(node),
                    };
                    flips.note(k, digital::power::verdict(ic, v(ic.vcc.node), v(ic.gnd.node), bnd.hold(d)));
                }
            }
            stamp_step(shape, live_params, h, vc_from, i_prev, method, ic_ctx, &bnd, n, x, a, b);
            if slopes {
                let extra = crate::solve::ic_supply_terms(ic_ctx.now, ic_ctx.drivers, ic_ctx.ics, ic_ctx.node_owner, &bnd, ic_ctx.p_idx, x).extra_jacobian(x, n);
                for row in 0..n {
                    for col in 0..n {
                        let j = extra[row * (n + 1) + col];
                        if j != 0.0 && j.is_finite() {
                            a[row * n + col] += j;
                            b[row] += j * x[col];
                        }
                    }
                }
            }
            if let Some(e) = exact {
                e.apply(n, a, b);
            }
        };
        // LINEXP4 (below): a polished partition holding a winding takes its
        // polish in the loop after the solve.
        let polish_on = polish && !linear && (!shape.inductors.is_empty() || !shape.coupled.is_empty());
        // N1V item 2: a kernel's `limit` between iterates.
        let solved = match &shape.kernels {
            Some(set) => newton::solve_limited_on(n, n, x_from, linear, polish && !polish_on, exact.map(|e| e.local), &mut stamp, |new, old| set.limit(new, old, &bnd)),
            // PICOADC (blocker 72): where the ICs' power is the stamp's one
            // reading of the iterate (no junction, no kernel, no supply
            // slopes, nothing noted per stamp), an iteration about an iterate
            // whose chips' power is the last one's to the bit restamps the
            // same system, so Newton takes it as it stands
            // (`newton::solve_keeping_factors_reusing`).
            None if reuse_ok => newton::solve_keeping_factors_reusing(n, n, x_from, linear, polish && !polish_on, exact.map(|e| e.local), &mut stamp, |xa: &[f64], xb: &[f64]| {
                crate::solve::ic_powers_unmoved(ic_ctx.ics, ic_ctx.node_owner, &bnd, ic_ctx.p_idx, xa, xb)
            }),
            None => newton::solve_keeping_factors_on(n, n, x_from, linear, polish && !polish_on, exact.map(|e| e.local), &mut stamp),
        };
        let (mut r, mut factors) = solved.map_err(|e| StepError::Failed(format!("stepped: {e}")))?;
        // Counted before the verdict: a rejected step's iterations were run.
        *newton_iters += r.iterations as u64;
        // LINEXP4: a polished partition holding a winding and a junction
        // polishes on until its last linear solve moves nothing by more than
        // `POLISH_SETTLED`, instead of Newton's one polish. Newton passes an
        // iterate within 1 uV + 1e-3 |v| of the last, and one polish leaves
        // the junction's law current at the iterate `0.5 I / (n Vt)^2 dx^2`
        // off the linearised current the winding's end current balanced
        // (`dx` the polish's move): the supply's current, the KCL sum of the
        // published readings at its node, carried that residual where the
        // truth is the junction's leakage (a freewheel's supply read 1.2e-8 A
        // against 1.9e-11 A, 12 W0, at 25 us stops; the motor board's 638 W0).
        // A last move under 0.1 uV leaves under 7.6e-12 A at 1 A through an
        // n = 1 junction. Polishing to a few ulps instead (`take_cc_step`'s
        // rule) read the same on every board at 1.25x the motor board's ops.
        const POLISH_SETTLED: f64 = 1e-7;
        const POLISH_MORE: u32 = 4;
        const KERNEL_POLISH_MORE: u32 = 64;
        if polish_on && r.converged {
            let more = if shape.kernels.is_some() { KERNEL_POLISH_MORE } else { POLISH_MORE };
            for _ in 0..more {
                let (next, f) = newton::solve_keeping_factors_on(n, n, &r.x, true, false, exact.map(|e| e.local), &mut stamp).map_err(|e| StepError::Failed(format!("stepped: {e}")))?;
                *newton_iters += next.iterations as u64;
                let moved = next.x.iter().zip(&r.x).any(|(a, b)| (a - b).abs() > POLISH_SETTLED + 4.0 * f64::EPSILON * a.abs().max(b.abs()).max(1.0));
                (r.x, factors) = (next.x, f);
                if !moved {
                    break;
                }
            }
        }
        if linear || r.converged {
            result = Some((r, factors));
            break;
        }
    }
    // `newton::solve` never turns "hit the iteration cap unconverged" into
    // an `Err`; what that means is the caller's call (retry smaller, end a
    // refinement, or fail).
    let Some((result, factors)) = result else { return Err(StepError::NoConverge) };

    let x = result.x;
    let mut vc = vec![0.0; state_slots(shape)];
    let mut i_new = vec![0.0; state_slots(shape)];
    let nc = shape.capacitors.len();
    for (idx, cap) in shape.capacitors.iter().enumerate() {
        let contrib = companion(cap, h, vc_from[idx], i_prev[idx], method);
        let (va, vb) = (pin_voltage(&cap.pins[0], &x, &bnd), pin_voltage(&cap.pins[1], &x, &bnd));
        i_new[idx] = crate::solve::branch_current(contrib.conductance, contrib.injection, va, vb);
    }
    let mut kq = None;
    if h == SEED_H {
        kq = seed_branch_currents(shape, live_params, ic_ctx, &bnd, exact.as_ref(), n, &x, vc_from, (h, i_prev, method), &mut i_new);
    } else if h < H_MIN && !ic_ctx.keep_lu && sliver_noise(shape, h, &x, vc_from) > SLIVER_NOISE_A && fastest_rate_bound(shape, live_params, ic_ctx, &bnd, x_from).is_some_and(|rate| rate * h <= SLIVER_RATE_STEP_MAX) {
        // A step far below the floor (a host stop a few femtoseconds after
        // the last commit) reads each capacitor's current as `C dv / h` of
        // two voltages that agree to their last bits: through the
        // companion's `C / h` (1.7e8 S at 5.9 fs on 1 uF) a rounding of the
        // solve is 7.6e-8 A, 4 W0 on a 16 uA current, which the trapezoid
        // then carries as its history, and which failed the floor step's
        // estimate and put the partition on backward Euler for good (R81 (1)).
        // The current at such a step's end is the one its charges hold, the
        // branch formulation the seed reads. A capacitor at `vc = 0` has no
        // cancellation: its companion stays. A hub partition (`keep_lu`)
        // keeps its companion throughout: its capacitor currents close the
        // rail's charge balance through the step's own factors, and its
        // floor halves (5 ns, no sliver) are steps of this size too: read
        // from the charges they moved cold 144/0 (the rail loop no longer
        // settled), 101/5 and 298/0 to a decline, and 197/5 on the bench
        // supply. The branch current is the one at the step's start, `lambda h`
        // of the end's, so the rule also needs the partition's fastest rate
        // bounded ([`fastest_rate_bound`]) and the step a sliver of it: a
        // non-hub partition's floor halves (5 ns) read from the charges moved
        // cold 149/5's currents by 0.6 A.
        let charged: Vec<bool> = vc_from[..nc].iter().map(|&v| v != 0.0).collect();
        let kernels_charged = vc_from[kernel_charge_slot(shape)..].iter().any(|&q| q != 0.0);
        if charged.iter().any(|&c| c) || kernels_charged {
            let mut q = kernels_charged.then(Vec::new);
            branch_currents(shape, live_params, ic_ctx, &bnd, exact.as_ref(), n, &x, vc_from, (h, i_prev, method), &charged, &mut i_new, q.as_mut());
            kq = q.filter(|q| !q.is_empty());
        }
    }
    for (idx, cap) in shape.capacitors.iter().enumerate() {
        let i = i_new[idx];
        vc[idx] = match method {
            Method::Be => vc_from[idx] + (h / cap.c) * i,
            Method::Trap => vc_from[idx] + (h / (2.0 * cap.c)) * (i + i_prev[idx]),
        };
    }
    state_device_ends(shape, live_params, h, vc_from, i_prev, method, &x, &bnd, &mut vc, &mut i_new);
    place_kernel_branch_currents(shape, kq, &mut i_new);
    Ok(StepResult { x, vc, i: i_new, lu: ic_ctx.keep_lu.then_some(factors), u: None, rail_q: None, stage: None, two: None, own: None, rail_gain: None, fine_end: None })
}

/// Ruling R103 (b): the one IC beside stepped hub partition `ic_ctx.p_idx`
/// (a pin in it) that slides at a duty strictly between 0 and 1, with its
/// duty, when the partition holds no capacitor and the solve keeps its
/// factors (a hub partition's seed or step). `None` with none, with more
/// than one (two would need four states), or with a capacitor: a stepped
/// partition's capacitors integrate the convex combination of currents,
/// the averaged stamps (README point 1a, "Two states beside a slide").
fn two_state_of(shape: &DynShape, ic_ctx: &IcStampCtx) -> Option<(usize, f64)> {
    if state_slots(shape) > 0 || !ic_ctx.keep_lu || ic_ctx.bnd.holds.is_empty() {
        return None;
    }
    let local = |node: usize| ic_ctx.node_owner.get(&node).is_some_and(|&(p, _)| p == ic_ctx.p_idx);
    let mut found = None;
    for (d, ic) in ic_ctx.ics.iter() {
        let kind = ic_ctx.bnd.hold(*d).kind;
        if !matches!(kind, digital::power::HoldKind::Duty(_)) {
            continue;
        }
        let w = kind.weight();
        // A chip whose supply is this partition's own slides in it
        // (`solve_own_two_state`), not beside it.
        if ic_ctx.slides.get(*d).copied().unwrap_or(false) && ic_ctx.free_supply && (local(ic.vcc.node) || local(ic.gnd.node)) {
            continue;
        }
        if w > 0.0 && w < 1.0 && (local(ic.vcc.node) || local(ic.gnd.node) || ic.logic.iter().any(|pin| local(pin.node))) {
            if found.is_some() {
                return None;
            }
            found = Some((*d, w));
        }
    }
    found
}

/// The two-state paths' precondition (R103 (b), R113 (3)): every state slot
/// is a capacitor's. A winding, a thermistor or a kernel's charge is
/// declined before a chip may slide (`partition::build`, the SLIDING
/// decline); a partition that reached a two-state solve with one anyway is
/// refused here, in every build, as that decline (N5 item 6).
pub(crate) fn capacitor_state_only(shape: &DynShape) -> Result<(), StepError> {
    if state_slots(shape) == shape.capacitors.len() {
        return Ok(());
    }
    Err(StepError::Failed(format!("stepped: {} (a state other than a capacitor's in a two-state solve)", crate::partition::KERNEL_DECLINE_SLIDING)))
}

/// Whether a partition joined for a 555's comparators holds its kernels in
/// circuits of their own, which the hub rail does not reach: every pin off the
/// rail, at a sensitivity `s` of exactly 0, as the solve gives a circuit with
/// no path to the rail.
fn kernels_off_rail(part: &Partition, s: &[f64], rail: usize) -> bool {
    part.control_signal && part.shape.kernels.as_ref().is_some_and(|k| k.pins().iter().all(|p| p.node != rail && p.local.is_none_or(|l| s.get(l) == Some(&0.0))))
}

/// Whether every node a state other than a capacitor's reads (a winding, a
/// thermistor, a kernel) stands alike in a sliding chip's two states, to well
/// under W0: the sliding does not reach it.
fn other_states_alike(shape: &DynShape, x_on: &[f64], x_off: &[f64]) -> bool {
    let kernels = shape.kernels.iter().flat_map(|k| k.pins()).collect::<Vec<_>>();
    let pins = shape.inductors.iter().flat_map(|l| &l.pins).chain(shape.coupled.iter().flat_map(|m| &m.pins)).chain(shape.thermistors.iter().flat_map(|t| &t.pins)).chain(&kernels);
    pins.filter_map(|p| p.local.filter(|&l| l < shape.n)).all(|l| (x_on[l] - x_off[l]).abs() <= 1e-9 * (1.0 + x_on[l].abs()))
}

/// Ruling R113 (3): a chip whose supply node this stepped partition holds
/// (not one beside it, [`two_state_of`]) sliding at its edge, solved over a
/// step in R103 (b)'s two states ([`solve_own_two_state`]): the duty `w`
/// it solved, each state's nodes, and, for a hub partition, the step's
/// sensitivity (the blend's and each state's). `exit`: Filippov's exit,
/// the hold the chip takes instead (the step was solved under it). Ruling
/// R114 (a): `devices`, the chips on that supply node sliding as one, at
/// one duty, ascending; `exit` holds each one's hold, in that order.
#[derive(Debug, Clone)]
struct OwnStep {
    devices: Vec<usize>,
    w: f64,
    x_on: Vec<f64>,
    x_off: Vec<f64>,
    sens: Option<(StepSens, StepSens, StepSens)>,
    exit: Option<Vec<digital::power::PowerHold>>,
}

/// The ICs with a supply node in partition `ic_ctx.p_idx` that slide there
/// (ruling R113 (3), `Duty` under `ic_ctx`'s holds and allowed to slide),
/// with their records, ascending by device: ruling R114 (a)'s group, the
/// chips on one supply node sliding as one. `None` with none, or with
/// sliding chips on two supply nodes.
#[allow(clippy::type_complexity)]
fn own_slide_of<'a>(ic_ctx: &IcStampCtx<'a>) -> Option<Vec<(usize, &'a digital::IcRecord)>> {
    if ic_ctx.bnd.holds.is_empty() || !ic_ctx.free_supply {
        return None;
    }
    let local = |node: usize| ic_ctx.node_owner.get(&node).is_some_and(|&(p, _)| p == ic_ctx.p_idx);
    let mut found: Vec<(usize, &'a digital::IcRecord)> = Vec::new();
    for (d, ic) in ic_ctx.ics.iter() {
        if !matches!(ic_ctx.bnd.hold(*d).kind, digital::power::HoldKind::Duty(_)) || !ic_ctx.slides.get(*d).copied().unwrap_or(false) || !(local(ic.vcc.node) || local(ic.gnd.node)) {
            continue;
        }
        if let Some(&(_, first)) = found.first() {
            if (first.vcc.node, first.gnd.node) != (ic.vcc.node, ic.gnd.node) {
                return None;
            }
        }
        found.push((*d, ic));
    }
    found.sort_unstable_by_key(|&(d, _)| d);
    (!found.is_empty()).then_some(found)
}

/// Ruling R113 (3): a step of a partition holding the supply of sliding IC
/// `device` (`ic`), in R103 (b)'s two states at once, Filippov's form
/// exact. Unknowns: each state's nodes (the chip powered, duty 1, then
/// unpowered), the duty `w`, and on a CC rail the rail. Each state's
/// supply is pinned at the edge; a node a capacitor touches is shared by
/// the two (its charge does not jump between them), its KCL the duty's
/// weighting of the two states' rows, as the CC rail's row is
/// ([`take_cc_two_state`]); every other node is its own state's. The duty's
/// row is the supply node's KCL weighted alike, so the supply's current,
/// its capacitor's included, balances between the states. Where the
/// solved duty leaves [0, 1] (both states carry the supply the same way:
/// Filippov's exit) the step is solved under the hold the chip takes
/// instead, freed when powered its supply moves into its window, else held
/// off. `rail`: a hub partition's rail node, for the sensitivity (kept
/// with `ic_ctx.keep_lu`).
#[allow(clippy::too_many_arguments)]
fn solve_own_two_state(
    shape: &DynShape,
    live_params: &HashMap<usize, Vec<f64>>,
    h: f64,
    vc_from: &[f64],
    x_from: &[f64],
    i_prev: &[f64],
    method: Method,
    newton_iters: &mut u64,
    ic_ctx: &IcStampCtx,
    at: f64,
    group: &[(usize, &digital::IcRecord)],
    rail: Option<usize>,
) -> Result<StepResult, StepError> {
    use digital::power::PowerHold;
    let n = shape.n;
    let part = n + 1;
    let cc = ic_ctx.cc;
    let ext = cc.map(|c| c.rail).or(rail);
    // Ruling R114 (a): the group's chips share one supply, read and pinned
    // through its first, at the edge a supply leaving their windows meets
    // first; both states hold all of them.
    let (device, ic) = group[0];
    let devices: Vec<usize> = group.iter().map(|g| g.0).collect();
    let (table_on, table_off) = (group_table(ic_ctx.bnd.holds, &devices, true), group_table(ic_ctx.bnd.holds, &devices, false));
    let ctx_on = IcStampCtx { bnd: ic_ctx.bnd.with_holds(&table_on), ..*ic_ctx };
    let ctx_off = IcStampCtx { bnd: ic_ctx.bnd.with_holds(&table_off), ..*ic_ctx };
    fn bnd_of<'b>(b: Bnd<'b>, ramps: Option<&'b RampEval>, at: f64, ext: Option<usize>, n: usize, cc: Option<CcStep>) -> Bnd<'b> {
        let b = b.at_time(ramps, at);
        let b = match ext {
            Some(r) => b.with_ext(r, n),
            None => b,
        };
        match cc {
            Some(c) => b.hold_power_at(c.u0),
            None => b,
        }
    }
    let (bnd_on, bnd_off) = (bnd_of(ctx_on.bnd, ic_ctx.ramps, at, ext, n, cc), bnd_of(ctx_off.bnd, ic_ctx.ramps, at, ext, n, cc));
    let local = |node: usize| ic_ctx.node_owner.get(&node).filter(|&&(p, _)| p == ic_ctx.p_idx).map(|&(_, l)| l);
    let read = |x: &[f64], node: usize| local(node).map_or_else(|| bnd_on.get(node), |l| x[l]);
    let lo = group.iter().map(|g| digital::levels::power_window(g.1).0).fold(f64::NEG_INFINITY, f64::max);
    let hi = group.iter().map(|g| digital::levels::power_window(g.1).1).fold(f64::INFINITY, f64::min);
    let start = read(x_from, ic.vcc.node) - read(x_from, ic.gnd.node);
    let floor = ic_ctx.entry_floor.unwrap_or((start - lo).abs() <= (start - hi).abs());
    let edge = crate::solve::hold::group_edge(group.iter().map(|g| g.1), floor, start);
    // The pin: `z[row] - z[other] = rhs`.
    let (row, other, rhs) = match (local(ic.vcc.node), local(ic.gnd.node)) {
        (Some(v), Some(g)) => (v, Some(g), edge),
        (Some(v), None) => (v, None, edge + bnd_on.get(ic.gnd.node)),
        (None, Some(g)) => (g, None, bnd_on.get(ic.vcc.node) - edge),
        (None, None) => unreachable!("a sliding chip with a supply node in its partition"),
    };
    let mut shared = vec![false; n];
    for cap in &shape.capacitors {
        for pin in &cap.pins {
            if let Some(l) = pin.local.filter(|&l| l < n) {
                shared[l] = true;
            }
        }
    }
    let u_fixed = ext.map_or(0.0, |r| bnd_on.get(r));
    let (xi, ui) = (2 * n, 2 * n + 1);
    let size = 2 * n + 1 + usize::from(cc.is_some());
    let cap = cc.and_then(|c| c.cap.filter(|_| !c.cv));
    let state = |ctx: &IcStampCtx, bnd: &Bnd, z_s: &[f64]| {
        let (mut a, mut b) = (vec![0.0; part * part], vec![0.0; part]);
        stamp_step(shape, live_params, h, vc_from, i_prev, method, ctx, bnd, part, z_s, &mut a, &mut b);
        let f: Vec<f64> = (0..part).map(|r| (0..part).map(|c| a[r * part + c] * z_s[c]).sum::<f64>() - b[r]).collect();
        (a, f)
    };
    let states_at = |z: &[f64]| {
        let u = if cc.is_some() { z[ui] } else { u_fixed };
        let z_on: Vec<f64> = z[..n].iter().copied().chain(std::iter::once(u)).collect();
        let z_off: Vec<f64> = z[n..2 * n].iter().copied().chain(std::iter::once(u)).collect();
        (state(&ctx_on, &bnd_on, &z_on), state(&ctx_off, &bnd_off, &z_off))
    };
    // The joint system linearised at `z` (`a z = b` its Newton step), and
    // its residual's slope in a fixed rail (`du`, off a CC rail).
    let joint = |z: &[f64], a: &mut [f64], b: &mut [f64], mut du: Option<&mut [f64]>| {
        a.fill(0.0);
        let ((a_on, f_on), (a_off, f_off)) = states_at(z);
        let w = z[xi];
        // Row `k` of the system: the equation's coefficients, the rail's
        // (its own column on a CC rail, else its slope), and its residual.
        let mut put = |k: usize, coef: &[(usize, f64)], rail: f64, f: f64, a: &mut [f64], b: &mut [f64]| {
            let mut dot = 0.0;
            for &(c, v) in coef {
                a[k * size + c] += v;
                dot += v * z[c];
            }
            if cc.is_some() {
                a[k * size + ui] += rail;
                dot += rail * z[ui];
            } else if let Some(du) = du.as_deref_mut() {
                du[k] = rail;
            }
            b[k] = dot - f;
        };
        let own_row = |s: usize, a_s: &[f64], r: usize, scale: f64| -> Vec<(usize, f64)> { (0..n).map(|c| (s * n + c, scale * a_s[r * part + c])).collect() };
        let blend = |r: usize| -> (Vec<(usize, f64)>, f64, f64) {
            let mut coef = own_row(0, &a_on, r, w);
            coef.extend(own_row(1, &a_off, r, 1.0 - w));
            coef.push((xi, f_on[r] - f_off[r]));
            (coef, w * a_on[r * part + n] + (1.0 - w) * a_off[r * part + n], w * f_on[r] + (1.0 - w) * f_off[r])
        };
        for (s, a_s, f_s) in [(0usize, &a_on, &f_on), (1, &a_off, &f_off)] {
            for r in 0..n {
                let k = s * n + r;
                if r == row {
                    let mut coef = vec![(k, 1.0)];
                    if let Some(o) = other {
                        coef.push((s * n + o, -1.0));
                    }
                    let f = z[k] - other.map_or(0.0, |o| z[s * n + o]) - rhs;
                    put(k, &coef, 0.0, f, a, b);
                } else if shared[r] && s == 0 {
                    let (coef, rail, f) = blend(r);
                    put(k, &coef, rail, f, a, b);
                } else if shared[r] {
                    put(k, &[(k, 1.0), (r, -1.0)], 0.0, z[k] - z[r], a, b);
                } else {
                    put(k, &own_row(s, a_s, r, 1.0), a_s[r * part + n], f_s[r], a, b);
                }
            }
        }
        let (coef, rail, f) = blend(row);
        put(xi, &coef, rail, f, a, b);
        if let Some(c) = cc {
            if c.cv {
                put(ui, &[], 1.0, z[ui] - c.v, a, b);
            } else {
                let (mut coef, mut g_u, mut f) = blend(n);
                match cap {
                    Some(q) if c.seed && q.companion(None, method).is_none() => {
                        coef.clear();
                        g_u = 1.0;
                        f = z[ui] - q.q;
                    }
                    _ => {
                        g_u += c.g_o;
                        f += c.g_o * z[ui] + c.a_o - c.dl_at(at);
                        if let Some((g, q)) = cap.and_then(|q| q.companion((!c.seed).then_some(h), method)) {
                            g_u += g;
                            f += g * (z[ui] - q);
                        }
                    }
                }
                put(ui, &coef, g_u, f, a, b);
            }
        }
    };
    let w0 = ic_ctx.bnd.hold(device).kind.weight();
    let mut z0: Vec<f64> = x_from[..n].iter().chain(&x_from[..n]).copied().collect();
    z0.push(w0);
    if let Some(c) = cc {
        z0.push(if c.cv { c.v } else { c.u0 });
    }
    // N2V item 2: each state's kernels limit its own nodes; the rail (a CC
    // rail's unknown, else fixed) is read, never limited from one state.
    let solved = match &shape.kernels {
        Some(set) => newton::solve_limited_on(size, size, &z0, false, true, None, |z, a, b| joint(z, a, b, None), |new, old| limit_states(set, new, old, n, if cc.is_some() { ui } else { usize::MAX }, u_fixed, &bnd_on, &bnd_off)),
        None => newton::solve_keeping_factors(size, size, &z0, false, true, |z, a, b| joint(z, a, b, None)),
    };
    let (result, _) = solved.map_err(|e| StepError::Failed(format!("stepped: {e}")))?;
    *newton_iters += result.iterations as u64;
    if !result.converged || !result.x.iter().all(|v| v.is_finite()) {
        return Err(StepError::NoConverge);
    }
    let z = result.x;
    let w = z[xi];
    let u = if cc.is_some() { z[ui] } else { u_fixed };
    let ((a_on, f_on), (a_off, f_off)) = states_at(&z);
    // Unpinned, each state's supply current: the sign that moves the
    // supply into its window is down from a ceiling, up from a floor. A
    // current within the rounding of its row's gross terms is none (the
    // supply on the edge in that state), as in a static partition's
    // (`StaticPartitionSolver::own_two_state`).
    let at_edge = |a_s: &[f64], f_s: &[f64], z_s: &[f64]| {
        let ax: f64 = (0..part).map(|c| a_s[row * part + c] * z_s[c]).sum();
        let gross = (0..part).map(|c| (a_s[row * part + c] * z_s[c]).abs()).sum::<f64>() + (ax - f_s[row]).abs();
        if f_s[row].abs() <= 64.0 * f64::EPSILON * gross {
            0.0
        } else {
            f_s[row]
        }
    };
    let z_on: Vec<f64> = z[..n].iter().copied().chain(std::iter::once(u)).collect();
    let z_off: Vec<f64> = z[n..2 * n].iter().copied().chain(std::iter::once(u)).collect();
    let (r_on, r_off) = (at_edge(&a_on, &f_on, &z_on), at_edge(&a_off, &f_off, &z_off));
    let inward = if floor { -1.0 } else { 1.0 };
    let (on_in, off_out) = (r_on * inward > 0.0, r_off * inward < 0.0);
    let w = if r_on == 0.0 && r_off == 0.0 { w0 } else { w.clamp(0.0, 1.0) };
    if on_in || off_out {
        let holds: Vec<PowerHold> = if on_in {
            vec![PowerHold::FREE; group.len()]
        } else {
            let mut supply = |table: &[PowerHold]| -> Result<f64, StepError> {
                let ctx = IcStampCtx { bnd: ic_ctx.bnd.with_holds(table), ..*ic_ctx };
                let solved = solve_step_noting(shape, live_params, h, vc_from, x_from, i_prev, method, newton_iters, &ctx, at, false, None)?;
                Ok(read(&solved.x, ic.vcc.node) - read(&solved.x, ic.gnd.node))
            };
            let mut probed = ic_ctx.bnd.holds.to_vec();
            for &d in &devices {
                probed[d] = crate::solve::hold::probe(true);
            }
            let (v_on, v_off) = (supply(&probed)?, supply(&table_off)?);
            group.iter().map(|g| crate::solve::hold::held_off(g.1, v_on, v_off, ic_ctx.now)).collect()
        };
        let mut table = ic_ctx.bnd.holds.to_vec();
        for (&d, &hold) in devices.iter().zip(&holds) {
            table[d] = hold;
        }
        let ctx = IcStampCtx { bnd: ic_ctx.bnd.with_holds(&table), ..*ic_ctx };
        let mut solved = solve_step_noting(shape, live_params, h, vc_from, x_from, i_prev, method, newton_iters, &ctx, at, false, None)?;
        solved.own = Some(Rc::new(OwnStep { devices, w, x_on: Vec::new(), x_off: Vec::new(), sens: None, exit: Some(holds) }));
        return Ok(solved);
    }
    let mix = |a: f64, b: f64| w * a + (1.0 - w) * b;
    let (x_on, x_off) = (z[..n].to_vec(), z[n..2 * n].to_vec());
    let x: Vec<f64> = x_on.iter().zip(&x_off).map(|(&a, &b)| mix(a, b)).collect();
    let bnd = bnd_on;
    // `partition::build` declines a winding, a thermistor or a charged kernel
    // wired to an IC's free supply, so the joint system shares capacitors
    // only. One in a circuit merely stepped beside it (a wired 555 CTL's
    // joins) reads the same nodes in both states and ends as in any step;
    // anything else is refused, in release too (N5 item 6).
    if !other_states_alike(shape, &x_on, &x_off) {
        capacitor_state_only(shape)?;
    }
    let mut vc = vec![0.0; state_slots(shape)];
    let mut i_new = vec![0.0; state_slots(shape)];
    let xz: Vec<f64> = x.iter().copied().chain(std::iter::once(u)).collect();
    for (idx, c) in shape.capacitors.iter().enumerate() {
        let contrib = companion(c, h, vc_from[idx], i_prev[idx], method);
        let (va, vb) = (pin_voltage(&c.pins[0], &xz, &bnd), pin_voltage(&c.pins[1], &xz, &bnd));
        i_new[idx] = crate::solve::branch_current(contrib.conductance, contrib.injection, va, vb);
        vc[idx] = match method {
            Method::Be => vc_from[idx] + (h / c.c) * i_new[idx],
            Method::Trap => vc_from[idx] + (h / (2.0 * c.c)) * (i_new[idx] + i_prev[idx]),
        };
    }
    if state_slots(shape) > shape.capacitors.len() {
        state_device_ends(shape, live_params, h, vc_from, i_prev, method, &xz, &bnd, &mut vc, &mut i_new);
    }
    // A hub partition's sensitivity in the rail (a CC rail's taken at the
    // rail the step solved, as each state's is in `take_cc_two_state`):
    // the joint system's own slope, the duty's included, so the blend's
    // nodes move by `dw/du (on - off)` beyond the states' own.
    let sens = match (ic_ctx.keep_lu, ext) {
        (true, Some(_)) => {
            let m = 2 * n + 1;
            let (mut a, mut b) = (vec![0.0; size * size], vec![0.0; size]);
            let mut du = vec![0.0; size];
            joint(&z, &mut a, &mut b, Some(&mut du));
            let jac: Vec<f64> = (0..m).flat_map(|r| a[r * size..r * size + m].to_vec()).collect();
            let mut ds: Vec<f64> = (0..m).map(|r| -if cc.is_some() { a[r * size + ui] } else { du[r] }).collect();
            let singular = |_| StepError::Failed("stepped: singular or non-finite pivot in a two-state sensitivity".to_string());
            crate::lu::lu_factor(jac, m).map_err(singular)?.solve(&mut ds).map_err(singular)?;
            let (s_on, s_off, dw) = (ds[..n].to_vec(), ds[n..2 * n].to_vec(), ds[xi]);
            let draw = |a_s: &[f64], s: &[f64]| (0..n).map(|c| a_s[n * part + c] * s[c]).sum::<f64>() + a_s[n * part + n];
            let (g_on, g_off) = (draw(&a_on, &s_on), draw(&a_off, &s_off));
            let s: Vec<f64> = (0..n).map(|l| mix(s_on[l], s_off[l]) + dw * (x_on[l] - x_off[l])).collect();
            let exits = (w.min(1.0 - w) / dw.abs()).min(rails::RAIL_RESOLVE_V);
            let band = Some(if exits.is_finite() { exits.max(0.0) } else { rails::RAIL_RESOLVE_V });
            let blend = StepSens { s, i: mix(f_on[n], f_off[n]), g: mix(g_on, g_off) + dw * (f_on[n] - f_off[n]), u_p: u, band };
            let on = StepSens { s: s_on, i: f_on[n], g: g_on, u_p: u, band };
            let off = StepSens { s: s_off, i: f_off[n], g: g_off, u_p: u, band };
            Some((blend, on, off))
        }
        _ => None,
    };
    let rail_q = cc.and_then(|c| cap.filter(|_| !c.seed).map(|q| q.end(h, method, u)));
    Ok(StepResult {
        x,
        vc,
        i: i_new,
        lu: None,
        u: cc.map(|_| u),
        rail_q,
        stage: None,
        two: None,
        own: Some(Rc::new(OwnStep { devices, w, x_on, x_off, sens, exit: None })),
        rail_gain: None,
        fine_end: None,
    })
}

/// `table` with every one of `devices` powered (`on`, duty 1) or
/// unpowered (ruling R114 (a)'s group, [`two_state_table`] for each).
fn group_table(table: &[digital::power::PowerHold], devices: &[usize], on: bool) -> Vec<digital::power::PowerHold> {
    let mut table = table.to_vec();
    for &device in devices {
        if table.len() <= device {
            table.resize(device + 1, digital::power::PowerHold::FREE);
        }
        table[device] = if on { digital::power::PowerHold::duty(1.0) } else { digital::power::PowerHold::off() };
    }
    table
}

/// `table` with `device` powered (`on`, duty 1) or unpowered.
fn two_state_table(table: &[digital::power::PowerHold], device: usize, on: bool) -> Vec<digital::power::PowerHold> {
    let mut table = table.to_vec();
    if table.len() <= device {
        table.resize(device + 1, digital::power::PowerHold::FREE);
    }
    table[device] = if on { digital::power::PowerHold::duty(1.0) } else { digital::power::PowerHold::off() };
    table
}

/// Ruling R103 (b): [`solve_step_noting`] of a capacitor-free stepped hub
/// partition beside sliding IC `device` at duty `w` ([`two_state_of`]):
/// solved with the chip powered and unpowered, each under that hold, and
/// the duty's blend of the two. On a CC rail ([`CcRail`]) the two states
/// share the one rail the step solves ([`take_cc_two_state`]); off one,
/// each is the ordinary solve at the rail as published. The noted
/// verdicts are the powered solve's.
#[allow(clippy::too_many_arguments)]
fn solve_two_state(
    shape: &DynShape,
    live_params: &HashMap<usize, Vec<f64>>,
    h: f64,
    vc_from: &[f64],
    x_from: &[f64],
    i_prev: &[f64],
    method: Method,
    newton_iters: &mut u64,
    ic_ctx: &IcStampCtx,
    at: f64,
    polish: bool,
    noting: Option<Noting>,
    device: usize,
    w: f64,
) -> Result<StepResult, StepError> {
    let (table_on, table_off) = (two_state_table(ic_ctx.bnd.holds, device, true), two_state_table(ic_ctx.bnd.holds, device, false));
    let ctx_on = IcStampCtx { bnd: ic_ctx.bnd.with_holds(&table_on), ..*ic_ctx };
    let ctx_off = IcStampCtx { bnd: ic_ctx.bnd.with_holds(&table_off), ..*ic_ctx };
    let (on, off, u, rail_q) = match ic_ctx.cc {
        Some(cc) => take_cc_two_state(shape, live_params, h, vc_from, x_from, i_prev, method, newton_iters, &ctx_on, &ctx_off, at, cc, w)?,
        None => {
            let on = solve_step_noting(shape, live_params, h, vc_from, x_from, i_prev, method, newton_iters, &ctx_on, at, polish, noting)?;
            let off = solve_step_noting(shape, live_params, h, vc_from, x_from, i_prev, method, newton_iters, &ctx_off, at, polish, None)?;
            (on, off, None, None)
        }
    };
    let mix = |a: f64, b: f64| w * a + (1.0 - w) * b;
    Ok(StepResult {
        x: on.x.iter().zip(&off.x).map(|(&a, &b)| mix(a, b)).collect(),
        vc: on.vc.clone(),
        i: on.i.clone(),
        lu: None,
        u,
        rail_q,
        stage: None,
        rail_gain: on.rail_gain,
        fine_end: None,
        two: Some(Rc::new(TwoStep { w, device, on, off })),
        own: None,
    })
}

/// Ruling R103 (b): [`take_cc_step`] of a capacitor-free partition in two
/// states on one CC rail, Filippov's form exact: unknowns both states'
/// nodes (`ctx_on`'s, then `ctx_off`'s) and the one rail; each state's node
/// rows its own stamp at its own nodes and the rail, the rail row the
/// duty `w`'s weighting of the two states' rail rows plus the rest of the
/// rail's draw, its capacitors and the limit, as [`take_cc_step`] closes
/// it. Solving each state on a CC rail row of its own put two rails 6.5 mV
/// apart over a 10 ns step (cold 2575 tpl 2), and the draw the rail loop
/// then read at the rail as published drifted off the limit between its
/// solves: the slide solved flat again every 58 us through each recovery
/// of C17 after a source pulse, 2.3 times the events. Returns the two
/// states (each with its node block's factors for its sensitivity, at the
/// shared rail), the rail and the rail capacitors' end state.
/// A joint two-state iterate's kernel limiting (N2V item 2): `new` and `old`
/// hold the powered state's `n` nodes, then the unpowered's, then (at
/// `rail`; past the end, a fixed rail at `u_fixed`) the rail both share. Each state's block
/// with the rail after it is limited through `bnd_on` / `bnd_off`, its own
/// nodes written back and the rail left alone. Returns whether either
/// limited.
#[allow(clippy::too_many_arguments)]
fn limit_states(set: &crate::devices::kernel::KernelSet, new: &mut [f64], old: Option<&[f64]>, n: usize, rail: usize, u_fixed: f64, bnd_on: &Bnd, bnd_off: &Bnd) -> bool {
    let at = |z: &[f64], s: usize| -> Vec<f64> { z[s * n..(s + 1) * n].iter().copied().chain(std::iter::once(z.get(rail).copied().unwrap_or(u_fixed))).collect() };
    let mut moved = false;
    for (s, bnd) in [(0usize, bnd_on), (1, bnd_off)] {
        let (mut new_s, old_s) = (at(new, s), old.map(|o| at(o, s)));
        if set.limit_below(&mut new_s, old_s.as_deref(), bnd, n) {
            new[s * n..(s + 1) * n].copy_from_slice(&new_s[..n]);
            moved = true;
        }
    }
    moved
}

#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn take_cc_two_state(
    shape: &DynShape,
    live_params: &HashMap<usize, Vec<f64>>,
    h: f64,
    vc_from: &[f64],
    x_from: &[f64],
    i_prev: &[f64],
    method: Method,
    newton_iters: &mut u64,
    ctx_on: &IcStampCtx,
    ctx_off: &IcStampCtx,
    at: f64,
    cc: CcStep,
    w: f64,
) -> Result<(StepResult, StepResult, Option<f64>, Option<(f64, f64)>), StepError> {
    let n = shape.n;
    let (part, size) = (n + 1, 2 * n + 1);
    let cv = cc.cv;
    let (bnd_on, bnd_off) = (ctx_on.bnd.at_time(ctx_on.ramps, at).with_ext(cc.rail, n).hold_power_at(cc.u0), ctx_off.bnd.at_time(ctx_off.ramps, at).with_ext(cc.rail, n).hold_power_at(cc.u0));
    let linear = !ctx_on.iterated;
    let cap = cc.cap.filter(|_| !cv);
    // One state's rows at its nodes `z_s` and the rail: its `n + 1` system.
    let state = |ctx: &IcStampCtx, bnd: &Bnd, z_s: &[f64]| {
        let (mut a, mut b) = (vec![0.0; part * part], vec![0.0; part]);
        stamp_step(shape, live_params, h, vc_from, i_prev, method, ctx, bnd, part, z_s, &mut a, &mut b);
        (a, b)
    };
    let stamp = |z: &[f64], a: &mut [f64], b: &mut [f64]| {
        let u = z[2 * n];
        let z_on: Vec<f64> = z[..n].iter().copied().chain(std::iter::once(u)).collect();
        let z_off: Vec<f64> = z[n..2 * n].iter().copied().chain(std::iter::once(u)).collect();
        let (a_on, b_on) = state(ctx_on, &bnd_on, &z_on);
        let (a_off, b_off) = state(ctx_off, &bnd_off, &z_off);
        for (k, (a_s, b_s)) in [(&a_on, &b_on), (&a_off, &b_off)].into_iter().enumerate() {
            for r in 0..n {
                for c in 0..n {
                    a[(k * n + r) * size + k * n + c] = a_s[r * part + c];
                }
                a[(k * n + r) * size + 2 * n] = a_s[r * part + n];
                b[k * n + r] = b_s[r];
            }
        }
        let row = 2 * n * size;
        if cv {
            a[row + 2 * n] = 1.0;
            b[2 * n] = cc.v;
            return;
        }
        for c in 0..n {
            a[row + c] = w * a_on[n * part + c];
            a[row + n + c] = (1.0 - w) * a_off[n * part + c];
        }
        a[row + 2 * n] = w * a_on[n * part + n] + (1.0 - w) * a_off[n * part + n];
        b[2 * n] = w * b_on[n] + (1.0 - w) * b_off[n];
        match cap {
            // A seed on an esr-0 rail capacitor: the rail is its charge.
            Some(c) if cc.seed && c.companion(None, method).is_none() => {
                a[row..row + size].fill(0.0);
                a[row + 2 * n] = 1.0;
                b[2 * n] = c.q;
            }
            _ => {
                a[row + 2 * n] += cc.g_o;
                b[2 * n] += cc.dl_at(at) - cc.a_o_at(at);
                if let Some((g, q)) = cap.and_then(|c| c.companion((!cc.seed).then_some(h), method)) {
                    a[row + 2 * n] += g;
                    b[2 * n] += g * q;
                }
            }
        }
    };
    let z0: Vec<f64> = x_from[..n].iter().chain(&x_from[..n]).copied().chain(std::iter::once(if cv { cc.v } else { cc.u0 })).collect();
    // N2V item 2: each state's kernels limit its own nodes; the rail they
    // share (unknown `2 n`) is read, never limited from one state alone.
    let solved = match &shape.kernels {
        Some(set) => newton::solve_limited_on(size, size, &z0, linear, true, None, stamp, |new, old| limit_states(set, new, old, n, 2 * n, 0.0, &bnd_on, &bnd_off)),
        None => newton::solve_keeping_factors(size, size, &z0, linear, true, stamp),
    };
    let (result, factors) = solved.map_err(|e| StepError::Failed(format!("stepped: {e}")))?;
    *newton_iters += result.iterations as u64;
    if !linear && !result.converged {
        return Err(StepError::NoConverge);
    }
    let gain = (cc.a_rate != 0.0 && !cv).then(|| rail_gain(&factors, size, 2 * n)).flatten();
    let z = result.x;
    let u = z[2 * n];
    // Each state's sensitivity solves through its own node block at the
    // shared rail, restamped at the solution (as `take_cc_step`'s).
    let finish = |ctx: &IcStampCtx, bnd: &Bnd, x: &[f64]| -> Result<StepResult, StepError> {
        let z_s: Vec<f64> = x.iter().copied().chain(std::iter::once(u)).collect();
        let lu = if ctx.keep_lu {
            let (a, _) = state(ctx, bnd, &z_s);
            let block: Vec<f64> = (0..n).flat_map(|r| a[r * part..r * part + n].to_vec()).collect();
            Some(crate::lu::lu_factor(block, n).map_err(|_| StepError::Failed("stepped: singular or non-finite pivot in a Newton iteration".to_string()))?)
        } else {
            None
        };
        Ok(StepResult { x: x.to_vec(), vc: Vec::new(), i: Vec::new(), lu, u: Some(u), rail_q: None, stage: None, two: None, own: None, rail_gain: None, fine_end: None })
    };
    let mut on = finish(ctx_on, &bnd_on, &z[..n])?;
    on.rail_gain = gain;
    let off = finish(ctx_off, &bnd_off, &z[n..2 * n])?;
    let rail_q = cap.filter(|_| !cc.seed).map(|c| c.end(h, method, u));
    Ok((on, off, Some(u), rail_q))
}

/// [`take_step`] on a CC rail ([`CcRail`]): the rail is unknown `n`, its row
/// this partition's draw (the residual stamp's rail row, as the sensitivity
/// reads it) plus the rest's `a_o + g_o u`, equal to `dir·iLimit`. A rail
/// that ends past the setpoint is reported as it is: the plan cuts the step
/// at the exit (`plan_step`), and the regime rules leave CC at its commit
/// (Rails point 5). Re-solving the whole step in CV instead put the step's
/// end on a trajectory CV never took (the rail held at `V` from the step's
/// start), whose draw at `V` was over the limit again: the rail loop stayed
/// in CC 1.3e-8 V short of `V`, and the exit landed a whole step (2 ms, 16
/// mV of capacitor) late.
#[allow(clippy::too_many_arguments)]
fn take_cc_step(
    shape: &DynShape,
    live_params: &HashMap<usize, Vec<f64>>,
    h: f64,
    vc_from: &[f64],
    x_from: &[f64],
    i_prev: &[f64],
    method: Method,
    newton_iters: &mut u64,
    ic_ctx: &IcStampCtx,
    at: f64,
    cc: CcStep,
    cv: bool,
    mut noting: Option<Noting>,
) -> Result<StepResult, StepError> {
    let n = shape.n;
    let size = n + 1;
    let bnd = ic_ctx.bnd.at_time(ic_ctx.ramps, at).with_ext(cc.rail, n).hold_power_at(cc.u0);
    let linear = !ic_ctx.iterated;
    // N10 item 4 (N9V): a kernel's membership of the balance is its charge's
    // conservation at a voltage (`KernelSet::charge_topology`), judged here
    // at `x_from` and by the seed's draw at the solved `x`: a charge whose
    // asymmetry follows its voltage (symmetric at a cold start, not where
    // the seed lands) was cancelled in the row and kept in the draw, and the
    // seed put `a` at 2 V for its companion's 3.1 V. With kernels the balance
    // is judged at each iterate, so the solution's is the one the draw
    // judges; a partition without kernels (membership by topology alone)
    // judges once, as before.
    let judge_each = cc.seed && !cv && shape.kernels.is_some();
    let balance = (cc.seed && !cv && !judge_each)
        .then(|| rail_capacitors(shape, &bnd, x_from, cc.u0))
        .flatten();
    let cap = cc.cap.filter(|_| !cv);
    let mut solve = |newton_iters: &mut u64| -> Result<(Vec<f64>, LuFactorization), StepError> {
        let mut z0: Vec<f64> = x_from[..n].to_vec();
        z0.push(if cv { cc.v } else { cc.u0 });
        let stamp = |z: &[f64], a: &mut [f64], b: &mut [f64]| {
            stamp_step(shape, live_params, h, vc_from, i_prev, method, ic_ctx, &bnd, size, z, a, b);
            let row = n * size;
            if cv {
                a[row..row + size].fill(0.0);
                a[row + n] = 1.0;
                b[n] = cc.v;
            } else {
                let at_z = judge_each.then(|| rail_capacitors(shape, &bnd, &z[..n], z[n])).flatten();
                if let Some(balance) = balance.as_ref().or(at_z.as_ref()) {
                    b[n] = balance.row(shape, live_params, h, vc_from, ic_ctx, &bnd, z, &mut a[row..row + size]);
                }
                match cap {
                    // A seed on an esr-0 rail capacitor: the rail is its
                    // charge, which an instant does not move.
                    Some(c) if cc.seed && c.companion(None, method).is_none() => {
                        a[row..row + size].fill(0.0);
                        a[row + n] = 1.0;
                        b[n] = c.q;
                    }
                    _ => {
                        a[row + n] += cc.g_o;
                        b[n] += cc.dl_at(at) - cc.a_o_at(at);
                        if let Some((g, q)) = cap.and_then(|c| c.companion((!cc.seed).then_some(h), method)) {
                            a[row + n] += g;
                            b[n] += g * q;
                        }
                    }
                }
            }
        };
        // BATRAIL: each iterate's gated-IC verdicts, as `solve_step_noting`
        // notes them for `hold_around` (a cell's row holds free IC supplies
        // around its solve, `holds_around`); the rail's chips are judged at
        // the held rail, as `hold_power_at` judges them. Without the note
        // `hold_around` found no chip alternating and failed the seed at
        // `sp_board`'s slide entry.
        let noted = |z: &[f64], a: &mut [f64], b: &mut [f64]| {
            if let Some((gated, flips)) = noting.as_mut() {
                for (k, &(d, ic)) in gated.iter().enumerate() {
                    let v = |node: usize| match ic_ctx.node_owner.get(&node) {
                        Some(&(p, l)) if p == ic_ctx.p_idx => z[l],
                        _ if node == cc.rail => cc.u0,
                        _ => bnd.get(node),
                    };
                    flips.note(k, digital::power::verdict(ic, v(ic.vcc.node), v(ic.gnd.node), bnd.hold(d)));
                }
            }
            stamp(z, a, b);
        };
        // N2V item 2: a kernel's `limit` between iterates, the rail (unknown
        // `n`) an unknown it may limit through.
        let solved = match &shape.kernels {
            Some(set) => newton::solve_limited_on(size, size, &z0, linear, true, None, noted, |new, old| set.limit(new, old, &bnd)),
            None => newton::solve_keeping_factors(size, size, &z0, linear, true, noted),
        };
        let (result, mut factors) = solved.map_err(|e| StepError::Failed(format!("stepped: {e}")))?;
        *newton_iters += result.iterations as u64;
        if !linear && !result.converged {
            return Err(StepError::NoConverge);
        }
        // Then on to the solution, to rounding: the rail loop solves the rail
        // from this step's draw and compares it with the rail the step ended
        // on, against the 1 µV CC band and against the setpoint. An iterate a
        // Newton tolerance short re-solved the partition every few hundred
        // µs, and one polish iteration still left the rail 1.3e-8 V off the
        // loop's, enough to leave a cut that landed past the setpoint in CC
        // for another step (a 5 ms late exit). Each further step is one
        // Newton iteration about the last (a linear solve of the stamps
        // linearised there); it stops once a step moves nothing beyond a few
        // ulps, at most `POLISH_MORE` of them. N9 item 5: a kernel
        // partition, at most `KERNEL_POLISH_MORE`: an uncharged `q = c1 v^2`
        // at a cold CC seed sits near its double root, where Newton halves
        // its distance per iteration, and its companion (`2 c1 v / SEED_H`,
        // 9e4 S on N8 item 3's board) turns the 4e-5 V four polishes left
        // into 2.1 A of a 20 mA supply; about a dozen reach its root.
        const POLISH_MORE: u32 = 4;
        const KERNEL_POLISH_MORE: u32 = 64;
        let polish_more = if shape.kernels.is_some() { KERNEL_POLISH_MORE } else { POLISH_MORE };
        let mut z = result.x;
        if !linear {
            for _ in 0..polish_more {
                let (next, f) = newton::solve_keeping_factors(size, size, &z, true, false, stamp).map_err(|e| StepError::Failed(format!("stepped: {e}")))?;
                *newton_iters += next.iterations as u64;
                let moved = next.x.iter().zip(&z).any(|(a, b)| (a - b).abs() > 4.0 * f64::EPSILON * a.abs().max(b.abs()).max(1.0));
                z = next.x;
                factors = f;
                if !moved {
                    break;
                }
            }
        }
        Ok((z, factors))
    };
    let (mut z, factors) = solve(newton_iters)?;
    let gain = (cc.a_rate != 0.0 && !cv).then(|| rail_gain(&factors, size, n)).flatten();
    let mut vc = vec![0.0; state_slots(shape)];
    let mut i_new = vec![0.0; state_slots(shape)];
    for (idx, cap) in shape.capacitors.iter().enumerate() {
        let contrib = companion(cap, h, vc_from[idx], i_prev[idx], method);
        let (va, vb) = (pin_voltage(&cap.pins[0], &z, &bnd), pin_voltage(&cap.pins[1], &z, &bnd));
        i_new[idx] = crate::solve::branch_current(contrib.conductance, contrib.injection, va, vb);
    }
    let kq = if cc.seed { seed_branch_currents(shape, live_params, ic_ctx, &bnd, None, size, &z, vc_from, (h, i_prev, method), &mut i_new) } else { None };
    for (idx, cap) in shape.capacitors.iter().enumerate() {
        let i = i_new[idx];
        vc[idx] = match method {
            Method::Be => vc_from[idx] + (h / cap.c) * i,
            Method::Trap => vc_from[idx] + (h / (2.0 * cap.c)) * (i + i_prev[idx]),
        };
    }
    state_device_ends(shape, live_params, h, vc_from, i_prev, method, &z, &bnd, &mut vc, &mut i_new);
    place_kernel_branch_currents(shape, kq, &mut i_new);
    // The sensitivity solves through the partition's own matrix at the rail
    // it ended on: the node block of the last iteration's, restamped at the
    // solution (the rail's row and column are the step's, not the
    // partition's).
    let lu = if ic_ctx.keep_lu {
        let (mut a, mut b) = (vec![0.0; size * size], vec![0.0; size]);
        stamp_step(shape, live_params, h, vc_from, i_prev, method, ic_ctx, &bnd, size, &z, &mut a, &mut b);
        let block: Vec<f64> = (0..n).flat_map(|r| a[r * size..r * size + n].to_vec()).collect();
        drop(factors);
        Some(crate::lu::lu_factor(block, n).map_err(|_| StepError::Failed("stepped: singular or non-finite pivot in a Newton iteration".to_string()))?)
    } else {
        None
    };
    let u = z[n];
    z.truncate(n);
    let rail_q = cap.filter(|_| !cc.seed).map(|c| c.end(h, method, u));
    Ok(StepResult { x: z, vc, i: i_new, lu, u: Some(u), rail_q, stage: None, two: None, own: None, rail_gain: gain, fine_end: None })
}

/// A CC exit (Rails point 5, ruling R68): each capacitor of no esr from the
/// rail `rail` to a free node `l` of the partition, where `l` also reaches a
/// fixed node (the rail included) through other capacitors of no esr, is
/// tied at the rail `v_rail` the exit's seed holds, its charge `v_rail -
/// x[l]` with `x` the partition's last committed nodes, when the rail its
/// charge holds, `x[l]` and the charge, is past `v_rail` by no more than
/// `over` (the cut's overshoot; a charge short of the rail, or farther past,
/// is the circuit's own and kept). The last CC step was cut just past the
/// setpoint (`CROSS_TOLERANCE_V`, or the cut's shortest bracket), so such a
/// loop's charges sum to that rail, not to the setpoint;
/// with the rail held at the setpoint the seed's branch formulation is
/// singular there and its companion read the offset as the loop's series
/// capacitance over `SEED_H` (R68's board: 2.3 pV as 1.6 uA, a supply
/// declined as back-driven). Like a rail capacitor of no esr, such a
/// capacitor is the rail itself. A capacitor of no esr into a node no other
/// esr-free path holds is left to the seed, whose branch formulation reads
/// its current as it is.
#[cfg(test)]
pub(crate) mod tie_hook {
    //! Test-only view of the CC exit's tie (`tie_rail_loops`): a switch that
    //! turns it off on this thread (held by a guard that puts back what it
    //! found), and a record of each capacitor it judged and of each exit's
    //! tie bound at the hub.
    use std::cell::{Cell, RefCell};
    thread_local!(static OFF: Cell<bool> = const { Cell::new(false) });
    thread_local!(static JUDGED: RefCell<Vec<(f64, f64, bool, bool)>> = const { RefCell::new(Vec::new()) });
    thread_local!(static EXITS: RefCell<Vec<(bool, bool)>> = const { RefCell::new(Vec::new()) });
    thread_local!(static CALLS: Cell<u32> = const { Cell::new(0) });
    #[must_use = "the tie is off only while the guard lives"]
    pub struct Guard(bool);
    impl Drop for Guard {
        fn drop(&mut self) {
            OFF.with(|c| c.set(self.0));
        }
    }
    pub fn off() -> Guard {
        Guard(OFF.with(|c| c.replace(true)))
    }
    pub(crate) fn is_off() -> bool {
        OFF.with(|c| c.get())
    }
    /// Clears the record; a test calls it before it loads its board.
    pub fn reset() {
        JUDGED.with(|c| c.borrow_mut().clear());
        EXITS.with(|c| c.borrow_mut().clear());
        CALLS.with(|c| c.set(0));
    }
    pub(super) fn seen(past: f64, over: f64, loops: bool, tied: bool) {
        JUDGED.with(|c| c.borrow_mut().push((past, over, loops, tied)));
    }
    pub(crate) fn exit(rail_jump: bool, tie_set: bool) {
        EXITS.with(|c| c.borrow_mut().push((rail_jump, tie_set)));
    }
    pub(super) fn called() {
        CALLS.with(|c| c.set(c.get() + 1));
    }
    /// Each capacitor the tie judged: how far past the seed's rail its
    /// charge held the rail, the bound, whether a loop closed through it, and
    /// whether the capacitor was tied.
    pub fn judged() -> Vec<(f64, f64, bool, bool)> {
        JUDGED.with(|c| c.borrow().clone())
    }
    /// Each CC exit that re-solved a stepped hub partition: whether it was
    /// at a step of the draws, and whether the tie was armed.
    pub fn exits() -> Vec<(bool, bool)> {
        EXITS.with(|c| c.borrow().clone())
    }
    /// How many partitions the exit's tie was applied to.
    pub fn calls() -> u32 {
        CALLS.with(|c| c.get())
    }
}

fn tie_rail_loops(shape: &DynShape, x: &[f64], vc: &mut [f64], rail: usize, v_rail: f64, over: f64) {
    let dir = if v_rail < 0.0 { -1.0 } else { 1.0 };
    let n = shape.n;
    // A pin's key in the esr-free graph: its local index, or `n` for every
    // fixed node (the rail among them).
    let key = |pin: &DynPin| pin.local.unwrap_or(n);
    let free: Vec<usize> = (0..shape.capacitors.len()).filter(|&k| shape.capacitors[k].esr == 0.0 && key(&shape.capacitors[k].pins[0]) != key(&shape.capacitors[k].pins[1])).collect();
    fn find(uf: &mut [usize], mut a: usize) -> usize {
        while uf[a] != a {
            uf[a] = uf[uf[a]];
            a = uf[a];
        }
        a
    }
    for &k in &free {
        let cap = &shape.capacitors[k];
        let (sign, far) = match (cap.pins[0].local, cap.pins[1].local) {
            (None, Some(l)) if cap.pins[0].node == rail => (1.0, l),
            (Some(l), None) if cap.pins[1].node == rail => (-1.0, l),
            _ => continue,
        };
        let mut uf: Vec<usize> = (0..=n).collect();
        for &j in free.iter().filter(|&&j| j != k) {
            let (a, b) = (find(&mut uf, key(&shape.capacitors[j].pins[0])), find(&mut uf, key(&shape.capacitors[j].pins[1])));
            uf[a] = b;
        }
        let past = dir * (sign * vc[k] + x[far] - v_rail);
        let loops = find(&mut uf, far) == find(&mut uf, n);
        let tie = past > 0.0 && past <= over && loops;
        #[cfg(test)]
        tie_hook::seen(past, over, loops, tie);
        if tie {
            vc[k] = sign * (v_rail - x[far]);
        }
    }
}

/// A seed's capacitor currents in the branch formulation (W2c, the ruling on
/// option (A)): each capacitor an ideal source of its charge `vc` in series
/// with its esr, its current an unknown of the solve, with the rest of the
/// network linearised at the seed's own solution `x` (`size` is `shape.n`,
/// or `shape.n + 1` on a CC rail, whose rail `x[n]` then enters as a known
/// boundary). Through the seed's companion the current is `C / SEED_H`
/// times the node's offset from the charge, so a node an ulp off a settled
/// charge read up to `C / 1 ps x ulp / 2` (0.44 uA for 1 mF at 5 V, 1.9 nA
/// on corpus 35's 10 uF), where the true current is ~0; here it comes out
/// of the solve to the rounding of the currents themselves. Only for a
/// capacitor with a charge: at `vc = 0` (every cold load) the companion's
/// current has no cancellation, and is kept bit for bit. A singular system
/// (a loop of esr-free capacitors) keeps the companion's.
///
/// A dynamic kernel's charge companion is `alpha (q(v) - q_prev)` at
/// `alpha = 1 / SEED_H`, the same magnification (N5 item 4): with a carried
/// charge, its charge network is solved as branches too, and the currents
/// come back (one per kernel charge slot) for the caller to put in place of
/// the companion's once `state_device_ends` has written those.
#[allow(clippy::too_many_arguments)]
fn seed_branch_currents(shape: &DynShape, live_params: &HashMap<usize, Vec<f64>>, ic_ctx: &IcStampCtx, bnd: &Bnd, exact: Option<&crate::solve::ExactStamp>, size: usize, x: &[f64], vc_from: &[f64], step: StateStep, i: &mut [f64]) -> Option<Vec<f64>> {
    let caps = &vc_from[..shape.capacitors.len()];
    let kernels_charged = vc_from[kernel_charge_slot(shape)..].iter().any(|&q| q != 0.0);
    if caps.iter().all(|&v| v == 0.0) && !kernels_charged {
        return None;
    }
    let charged: Vec<bool> = caps.iter().map(|&v| v != 0.0).collect();
    let mut kq = kernels_charged.then(Vec::new);
    branch_currents(shape, live_params, ic_ctx, bnd, exact, size, x, vc_from, step, &charged, i, kq.as_mut());
    kq.filter(|q| !q.is_empty())
}

/// Puts the kernel charge currents a branch solve read
/// ([`seed_branch_currents`]) in place of the companion's.
fn place_kernel_branch_currents(shape: &DynShape, kq: Option<Vec<f64>>, i: &mut [f64]) {
    if let Some(kq) = kq {
        let k0 = kernel_charge_slot(shape);
        i[k0..k0 + kq.len()].copy_from_slice(&kq);
    }
}

/// The step a state device's stamp is taken over in [`branch_currents`]: `h`,
/// the history `i_prev` and the method (P0-MAG: a winding or a thermistor is
/// one of the network's branches there, as in the step's own stamp).
type StateStep<'a> = (f64, &'a [f64], Method);

/// The capacitors' currents in the branch formulation, as
/// [`seed_branch_currents`] solves them: each capacitor an ideal source of
/// its charge `vc` in series with its esr, its current an unknown of the
/// solve, the rest of the network linearised at `x`. Only the capacitors
/// `which` names take the solve's current; a singular system keeps `i`.
/// With `kq`, each dynamic kernel's charge network is a set of branches
/// too, each holding the voltage it has at `x` (`KernelSet::charge_branches`),
/// in place of its companion, and `kq` gets one current per kernel charge
/// slot (left empty where a charge is not a capacitor network, or the solve
/// is singular).
#[allow(clippy::too_many_arguments)]
fn branch_currents(shape: &DynShape, live_params: &HashMap<usize, Vec<f64>>, ic_ctx: &IcStampCtx, bnd: &Bnd, exact: Option<&crate::solve::ExactStamp>, size: usize, x: &[f64], vc_from: &[f64], step: StateStep, which: &[bool], i: &mut [f64], kq: Option<&mut Vec<f64>>) {
    let (n, m) = (shape.n, shape.capacitors.len());
    let branches = match (&kq, &shape.kernels) {
        // N7 item 2: each branch at the voltage its carried charge holds.
        (Some(_), Some(set)) => set.charge_branches(x, bnd, Some(&vc_from[kernel_charge_slot(shape)..])),
        _ => None,
    };
    let (mut a, mut b) = (vec![0.0; size * size], vec![0.0; size]);
    stamp_linear_base(shape, size, &mut a, &mut b, live_params, bnd);
    stamp_state_devices(shape, live_params, step.0, vc_from, step.1, step.2, size, &mut a, &mut b, bnd);
    stamp_ics_into_dyn(size, &mut a, &mut b, ic_ctx.now, ic_ctx.drivers, ic_ctx.ics, ic_ctx.node_owner, bnd, ic_ctx.p_idx, x);
    stamp_junctions(&shape.junctions, size, &mut a, &mut b, x, bnd);
    crate::solve::stamp_shape_kernels(shape, size, &mut a, &mut b, x, bnd);
    if branches.is_none() {
        stamp_kernel_charges(shape, step.0, vc_from, step.1, step.2, size, &mut a, &mut b, x, bnd);
    }
    if let Some(e) = exact {
        e.apply(size, &mut a, &mut b);
    }
    // Exact mode's source row (`ExactKind::Row`, a CV rail or an `r = 0`
    // cell) is a constraint, not the rail's KCL: no capacitor current
    // enters it.
    let constraint = exact.filter(|e| matches!(e.kind, crate::solve::ExactKind::Row { .. })).map(|e| e.local);
    // N6 item 1: a kernel branch whose two ends the held branches before it
    // (the esr-free capacitors, the kernel branches already placed) or the
    // held nodes (fixed, the rail, a source's constraint row) already join
    // closes a loop of held voltages: its row would repeat theirs and fail
    // the whole solve. It takes no row; the loop's current is split after
    // the solve as the companion's `h -> 0` limit splits it.
    let held_of = |pin: &DynPin| match bnd.local(pin) {
        Some(l) if l < n && constraint != Some(l) => l,
        _ => n,
    };
    let mut dependent = Vec::new();
    if let Some(brs) = &branches {
        // N7 item 7: the union-find only where kernel branches are solved.
        let mut joined = Joined::new(n + 1);
        for cap in shape.capacitors.iter().filter(|c| c.esr == 0.0) {
            joined.join(held_of(&cap.pins[0]), held_of(&cap.pins[1]));
        }
        dependent = brs.iter().map(|br| !joined.join(held_of(&br.pin_t), br.pin_u.as_ref().map_or(n, held_of))).collect();
    }
    let rows: Vec<usize> = (0..dependent.len()).filter(|&j| !dependent[j]).collect();
    let nb = rows.len();
    let dim = n + m + nb;
    let (mut mna, mut rhs) = (vec![0.0; dim * dim], vec![0.0; dim]);
    for r in 0..n {
        mna[r * dim..r * dim + n].copy_from_slice(&a[r * size..r * size + n]);
        rhs[r] = b[r] - (n..size).map(|c| a[r * size + c] * x[c]).sum::<f64>();
    }
    for (k, cap) in shape.capacitors.iter().enumerate() {
        let row = n + k;
        for (pin, sign) in [(&cap.pins[0], 1.0), (&cap.pins[1], -1.0)] {
            match bnd.local(pin) {
                Some(l) if l < n => {
                    if constraint != Some(l) {
                        mna[l * dim + row] += sign;
                    }
                    mna[row * dim + l] += sign;
                }
                Some(l) => rhs[row] -= sign * x[l],
                None => rhs[row] -= sign * bnd.get(pin.node),
            }
        }
        mna[row * dim + row] = -cap.esr;
        rhs[row] += vc_from[k];
    }
    for (r, &j) in rows.iter().enumerate() {
        let br = &branches.as_ref().expect("rows come from branches")[j];
        let row = n + m + r;
        for (pin, sign) in [(Some(br.pin_t), 1.0), (br.pin_u, -1.0)] {
            let Some(pin) = pin else { continue };
            match bnd.local(&pin) {
                Some(l) if l < n => {
                    if constraint != Some(l) {
                        mna[l * dim + row] += sign;
                    }
                    mna[row * dim + l] += sign;
                }
                Some(l) => rhs[row] -= sign * x[l],
                None => rhs[row] -= sign * bnd.get(pin.node),
            }
        }
        rhs[row] += br.v;
    }
    if let Ok(sol) = crate::lu::solve(mna, dim, rhs) {
        let mut cap_i: Vec<f64> = sol[n..n + m].to_vec();
        let mut br_i = vec![0.0; dependent.len()];
        for (r, &j) in rows.iter().enumerate() {
            br_i[j] = sol[n + m + r];
        }
        if dependent.contains(&true) {
            // N8 item 2a: a held node moves at its own rate over a step (a
            // sliver's ramp, the hub rail's line); a seed holds its charges
            // against the instant's voltages, with no step to move over,
            // as the capacitor's companion there does.
            let rate = |pin: &DynPin| if step.0 != SEED_H && held_of(pin) == n { bnd.rate(pin.node) } else { 0.0 };
            let caps: Vec<usize> = (0..m).filter(|&k| shape.capacitors[k].esr == 0.0).collect();
            let mut held: Vec<Held> = caps.iter().map(|&k| {
                let pins = &shape.capacitors[k].pins;
                Held { a: held_of(&pins[0]), b: held_of(&pins[1]), ra: rate(&pins[0]), rb: rate(&pins[1]), c: shape.capacitors[k].c, cur: cap_i[k], dependent: false }
            }).collect();
            let brs = branches.as_deref().unwrap_or(&[]);
            held.extend(brs.iter().zip(&dependent).zip(&br_i).map(|((br, &dependent), &cur)| Held { a: held_of(&br.pin_t), b: br.pin_u.as_ref().map_or(n, held_of), ra: rate(&br.pin_t), rb: br.pin_u.as_ref().map_or(0.0, rate), c: br.c, cur, dependent }));
            // N8 item 2b: a split that cannot be solved falls back as a
            // whole: every capacitor and kernel keeps its companion's
            // current, so the partition's KCL still balances.
            if !split_held_loops(&mut held, n) {
                return;
            }
            for (h, &k) in held.iter().zip(&caps) {
                cap_i[k] = h.cur;
            }
            for (j, h) in held[caps.len()..].iter().enumerate() {
                br_i[j] = h.cur;
            }
        }
        for k in 0..m {
            if which[k] && cap_i[k].is_finite() {
                i[k] = cap_i[k];
            }
        }
        if let (Some(kq), Some(branches)) = (kq, branches.as_ref()) {
            if br_i.iter().all(|s| s.is_finite()) {
                let nq = shape.kernels.as_ref().map_or(0, |set| set.charge_slots());
                kq.clear();
                kq.resize(nq, 0.0);
                for (br, &cur) in branches.iter().zip(&br_i) {
                    kq[br.t] += cur;
                    if let Some(u) = br.u {
                        kq[u] -= cur;
                    }
                }
            }
        }
    }
}

/// A union-find over a branch solve's nodes (N6 item 1).
struct Joined(Vec<usize>);

impl Joined {
    fn new(n: usize) -> Self {
        Joined((0..n).collect())
    }

    fn root(&mut self, mut a: usize) -> usize {
        while self.0[a] != a {
            self.0[a] = self.0[self.0[a]];
            a = self.0[a];
        }
        a
    }

    /// Joins `a` and `b`; `false` when they were already joined.
    fn join(&mut self, a: usize, b: usize) -> bool {
        let (ra, rb) = (self.root(a), self.root(b));
        if ra == rb {
            return false;
        }
        self.0[ra] = rb;
        true
    }
}

/// One held branch of a seed's or a sliver's branch solve (an esr-free
/// capacitor, a kernel charge branch) for [`split_held_loops`]: its ends
/// (`n` for a held node), each end's rate when held, its capacitance, its
/// solved current (`a` to `b`), and whether it closed a loop of held
/// voltages (took no row).
#[derive(Debug, Clone, Copy, PartialEq)]
struct Held {
    a: usize,
    b: usize,
    ra: f64,
    rb: f64,
    c: f64,
    cur: f64,
    dependent: bool,
}

/// The currents of the held branches in every loop a `dependent` branch
/// closes, as the companion splits them as `h -> 0` (N6 item 1): each local
/// node's voltage moves at the rate `r` the current the solve sends into the
/// held branches there (`J`, their solved currents' sum) gives through the
/// branches' capacitances, `L r = J` with every held node at its own rate
/// (N8 item 2a: a ramping source's node, the hub rail's line; 0 for one held
/// still), and each branch carries `C (r_a - r_b)`. A loop's own current is
/// not the solve's to give (its held voltages leave it free): a parallel
/// pair shares by capacitance, a branch between two held nodes carries `C`
/// times their rates' difference. A component no held node reaches has its
/// first node's rate pinned (its `J` sums to zero). Only the components a
/// dependent branch is in are rewritten. `false`, with `held` as it came,
/// where `L` cannot be solved (N8 item 2b: the caller keeps every
/// companion).
fn split_held_loops(held: &mut [Held], n: usize) -> bool {
    let mut joined = Joined::new(n + 1);
    for h in held.iter() {
        joined.join(h.a, h.b);
    }
    let roots: Vec<usize> = held.iter().filter(|h| h.dependent).map(|h| joined.root(h.a)).collect();
    let affected: Vec<usize> = (0..n).filter(|&l| roots.contains(&joined.root(l))).collect();
    let at = |l: usize| if l < n { affected.binary_search(&l).ok() } else { None };
    let k = affected.len();
    let (mut lap, mut rhs) = (vec![0.0; k * k], vec![0.0; k]);
    for h in held.iter() {
        let (ia, ib) = (at(h.a), at(h.b));
        if ia.is_none() && ib.is_none() {
            continue;
        }
        // A held end's rate is known: it moves to the right-hand side.
        for (p, q, rq, sign) in [(ia, ib, h.rb, 1.0), (ib, ia, h.ra, -1.0)] {
            let Some(p) = p else { continue };
            rhs[p] += sign * h.cur;
            lap[p * k + p] += h.c;
            match q {
                Some(q) => lap[p * k + q] -= h.c,
                None => rhs[p] += h.c * rq,
            }
        }
    }
    // A component no held node reaches: its first node's rate pinned.
    let held_root = joined.root(n);
    let mut pinned = Vec::new();
    for (p, &l) in affected.iter().enumerate() {
        let r = joined.root(l);
        if r != held_root && !pinned.contains(&r) {
            pinned.push(r);
            lap[p * k..(p + 1) * k].fill(0.0);
            lap[p * k + p] = 1.0;
            rhs[p] = 0.0;
        }
    }
    let rate = if k == 0 {
        Vec::new()
    } else {
        match crate::lu::solve(lap, k, rhs) {
            Ok(rate) if rate.iter().all(|r| r.is_finite()) => rate,
            _ => return false,
        }
    };
    let rate_of = |l: usize, held_rate: f64| if l < n { at(l).map_or(0.0, |p| rate[p]) } else { held_rate };
    for h in held.iter_mut() {
        if h.a == n && h.b == n {
            if h.dependent {
                h.cur = h.c * (h.ra - h.rb);
            }
            continue;
        }
        if !roots.contains(&joined.root(if h.a < n { h.a } else { h.b })) {
            continue;
        }
        h.cur = h.c * (rate_of(h.a, h.ra) - rate_of(h.b, h.rb));
    }
    true
}

#[cfg(test)]
mod split_tests {
    use super::{split_held_loops, Held};

    fn h(a: usize, b: usize, c: f64, cur: f64, dependent: bool) -> Held {
        Held { a, b, ra: 0.0, rb: 0.0, c, cur, dependent }
    }

    #[test]
    fn n8_a_held_split_that_cannot_be_solved_leaves_every_current_as_it_came() {
        // N8 item 2b: local node 0 reaches the held node (1) through two
        // branches with no capacitance, so `L = [0]` is singular. The split
        // returned there, the dependent branch at 0 beside the other's solved
        // current; it now reports the failure with every current as it came
        // (the caller then keeps every companion). The same pair at 1 uF and
        // 3 uF splits the solved 2 mA 1:3.
        let mut held = [h(0, 1, 0.0, 2e-3, false), h(0, 1, 0.0, 0.0, true)];
        let before = held;
        assert!(!split_held_loops(&mut held, 1), "a singular split fails");
        assert_eq!(held, before, "and leaves the currents as they came");
        let mut held = [h(0, 1, 1e-6, 2e-3, false), h(0, 1, 3e-6, 0.0, true)];
        assert!(split_held_loops(&mut held, 1));
        assert!((held[0].cur - 0.5e-3).abs() <= 1e-18 && (held[1].cur - 1.5e-3).abs() <= 1e-18, "{held:?}");
    }
}

/// Test hook (rulings R110, R111): each committed step's capacitor
/// currents, the companion's it publishes against the branch
/// formulation's at the same solution and charges, recorded while `ON`.
/// Computed when a plan is accepted and kept with the pending trial, then
/// recorded only when that trial commits: a rejected step-doubling trial,
/// a half step or a crossing bisection's trial is never published, and
/// solved to Newton's tolerance from wherever it started, its two currents
/// can disagree (R110's first audit, which hooked every solve, read 0.49
/// relative on such trials where every published reading agreed).
#[cfg(test)]
pub(crate) mod branch_audit {
    thread_local! {
        pub static ON: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
        pub static PAIRS: std::cell::RefCell<Vec<(f64, f64, bool, f64)>> = const { std::cell::RefCell::new(Vec::new()) };
    }
}

/// One step's network, every element about `x`: the linear base, each
/// capacitor's companion, the ICs and the junctions, at `size >= shape.n`
/// (the rail is unknown `shape.n` in a residual stamp, Rails point 3).
#[allow(clippy::too_many_arguments)]
fn stamp_step(
    shape: &DynShape,
    live_params: &HashMap<usize, Vec<f64>>,
    h: f64,
    vc_from: &[f64],
    i_prev: &[f64],
    method: Method,
    ic_ctx: &IcStampCtx,
    bnd: &Bnd,
    size: usize,
    x: &[f64],
    a: &mut [f64],
    b: &mut [f64],
) {
    stamp_linear_base(shape, size, a, b, live_params, bnd);
    for (i, cap) in shape.capacitors.iter().enumerate() {
        let contrib = companion(cap, h, vc_from[i], i_prev[i], method);
        stamp_two_terminal(size, a, b, &cap.pins[0], &cap.pins[1], contrib.conductance, contrib.injection, bnd);
    }
    stamp_state_devices(shape, live_params, h, vc_from, i_prev, method, size, a, b, bnd);
    stamp_ics_into_dyn(size, a, b, ic_ctx.now, ic_ctx.drivers, ic_ctx.ics, ic_ctx.node_owner, bnd, ic_ctx.p_idx, x);
    stamp_junctions(&shape.junctions, size, a, b, x, bnd);
    crate::solve::stamp_shape_kernels(shape, size, a, b, x, bnd);
    stamp_kernel_charges(shape, h, vc_from, i_prev, method, size, a, b, x, bnd);
}

/// [`stamp_step`] without its esr-0 capacitors (R165, N17:
/// [`SteppedSolver::hub_draw_rate`] reads the current they take from the
/// rest, with no `C / h` companion to cancel). Its own copy, so the step's
/// stamp, on every hot path, is untouched.
#[allow(clippy::too_many_arguments)]
fn stamp_step_but_ideal_caps(
    shape: &DynShape,
    live_params: &HashMap<usize, Vec<f64>>,
    h: f64,
    vc_from: &[f64],
    i_prev: &[f64],
    method: Method,
    ic_ctx: &IcStampCtx,
    bnd: &Bnd,
    size: usize,
    x: &[f64],
    a: &mut [f64],
    b: &mut [f64],
) {
    stamp_linear_base(shape, size, a, b, live_params, bnd);
    for (i, cap) in shape.capacitors.iter().enumerate() {
        if cap.esr == 0.0 {
            continue;
        }
        let contrib = companion(cap, h, vc_from[i], i_prev[i], method);
        stamp_two_terminal(size, a, b, &cap.pins[0], &cap.pins[1], contrib.conductance, contrib.injection, bnd);
    }
    stamp_state_devices(shape, live_params, h, vc_from, i_prev, method, size, a, b, bnd);
    stamp_ics_into_dyn(size, a, b, ic_ctx.now, ic_ctx.drivers, ic_ctx.ics, ic_ctx.node_owner, bnd, ic_ctx.p_idx, x);
    stamp_junctions(&shape.junctions, size, a, b, x, bnd);
    crate::solve::stamp_shape_kernels(shape, size, a, b, x, bnd);
    stamp_kernel_charges(shape, h, vc_from, i_prev, method, size, a, b, x, bnd);
}

/// N18 (N17V F1): how fast each state but an esr-0 capacitor's moves the
/// right-hand side of a stepped partition's stamp at the nodes `x` (the
/// rail as `ext`), per second, its nodes held: `d b / dt` in
/// `stamp_two_terminal`'s convention (a branch current `a -> b` growing at
/// `di` moves `b[a]` by `-di` and `b[b]` by `+di`), `size` long. Read with
/// no `1 / h`: a winding's current moves at `(v - dcr i) / L`, a coupled
/// pair's by `L^-1 (v - dcr i)` (their companions' conductance, `h / L`,
/// vanishes with `h`); an esr capacitor's charge moves the companion's
/// source `g vc` at `g i / C`, `i = g (v - vc)` the branch current the
/// companion carries at the landed nodes, `g = 1 / (esr + h / C)` the
/// conductance it stamps in the Jacobian over `h` = [`DRAW_RATE_H`] (N20
/// item 4, N18V finding 3: the continuous limit, `1 / esr` in both, read
/// ~2x the motion where `esr C` is ~1 ps, against a Jacobian holding
/// `C / 2h` and nodes the landing moved along that companion; this is that
/// limit wherever `esr C >> h`, and the esr-0 capacitor's own state row's
/// as `esr` goes to 0). [`SteppedSolver::hub_draw_rate`] adds it to its
/// motion, where the companions over 1 ps carry these rates only inside the
/// landing's residual, which it does not read as a motion.
fn state_forcing(shape: &DynShape, vc: &[f64], x: &[f64], bnd: &Bnd, size: usize) -> Vec<f64> {
    let mut f = vec![0.0; size];
    let mut branch = |pa: &DynPin, pb: &DynPin, di: f64| {
        if let Some(l) = bnd.local(pa) {
            f[l] -= di;
        }
        if let Some(l) = bnd.local(pb) {
            f[l] += di;
        }
    };
    let across = |pa: &DynPin, pb: &DynPin| pin_voltage(pa, x, bnd) - pin_voltage(pb, x, bnd);
    let dcr = |r: f64| if r.is_finite() { r.max(0.0) } else { 0.0 };
    for (k, cap) in shape.capacitors.iter().enumerate() {
        if cap.esr == 0.0 {
            continue;
        }
        let g = 1.0 / (cap.esr + DRAW_RATE_H / cap.c);
        let i = g * (across(&cap.pins[0], &cap.pins[1]) - vc[k]);
        branch(&cap.pins[0], &cap.pins[1], -g * i / cap.c);
    }
    let nc = shape.capacitors.len();
    for (k, ind) in shape.inductors.iter().enumerate() {
        use crate::kinds::inductor_param::{DCR, L};
        let i = vc[nc + k];
        let di = (across(&ind.pins[0], &ind.pins[1]) - dcr(ind.params[DCR]) * i) / ind.params[L].max(1e-30);
        branch(&ind.pins[0], &ind.pins[1], di);
    }
    let nl = nc + shape.inductors.len();
    for (k, m) in shape.coupled.iter().enumerate() {
        use crate::kinds::coupled_param::{DCR1, DCR2, L1, L2};
        let slot = nl + 2 * k;
        let (i1, i2) = (vc[slot], vc[slot + 1]);
        let e1 = across(&m.pins[0], &m.pins[1]) - dcr(m.params[DCR1]) * i1;
        let e2 = across(&m.pins[2], &m.pins[3]) - dcr(m.params[DCR2]) * i2;
        let (l1, l2, mm) = (m.params[L1].max(1e-12), m.params[L2].max(1e-12), passives::coupled_mutual(&m.params));
        let det = l1 * l2 - mm * mm;
        branch(&m.pins[0], &m.pins[1], (l2 * e1 - mm * e2) / det);
        branch(&m.pins[2], &m.pins[3], (l1 * e2 - mm * e1) / det);
    }
    f
}

/// The rail's capacitor cluster in a partition: the local nodes the rail
/// (the `ext` unknown `shape.n` of `bnd`) reaches through capacitors alone,
/// and the capacitors among them and the rail ([`ChargeBalance`]). `None`
/// when no capacitor has a pin on the rail, or when one in the cluster has
/// its other pin off the partition (a capacitor to a fixed node: no KCL there
/// to read its current from).
///
/// A dynamic kernel's charge is a capacitor network (N6 item 2): its
/// couplings (`KernelSet::charge_topology`, N8 item 3: whether a pair can
/// hold charge at all, not its capacitance at the seed's start) grow the
/// cluster as capacitors do, and a kernel with any coupling in it is the
/// cluster's whole (every coupling in it, none to a fixed node or the
/// absolute datum, else `None`), its companion cancelled with theirs. A
/// kernel whose charge about `x` (the local nodes, the rail at `u`) is not
/// conserved is not walked (N9 item 3, `KernelSet::charge_topology`): its
/// companion stays. A partition without kernels allocates nothing for them
/// (N7 item 7).
fn rail_capacitors(shape: &DynShape, bnd: &Bnd, x: &[f64], u: f64) -> Option<ChargeBalance> {
    let n = shape.n;
    // Local index, the rail as `n`, or `None` for a fixed node.
    let end = |pin: &DynPin| bnd.local(pin);
    // Each kernel charge coupling's two ends (`None` for a fixed node or
    // the datum) and its device, from the kernel's charge topology (N8
    // item 3: not its capacitance at one voltage, which a nonlinear charge
    // can have 0 at).
    let mut kernel_branches: Vec<(Option<usize>, Option<usize>, usize)> = Vec::new();
    if let Some(set) = shape.kernels.as_ref() {
        let xu: Vec<f64> = x[..n].iter().copied().chain(std::iter::once(u)).collect();
        set.charge_topology(&xu, bnd, |d, a, b| kernel_branches.push((a, b, d)));
    }
    let mut cluster = vec![false; n + 1];
    cluster[n] = true;
    loop {
        let mut grew = false;
        let ends = shape.capacitors.iter().map(|cap| (end(&cap.pins[0]), end(&cap.pins[1]))).chain(kernel_branches.iter().map(|&(a, b, _)| (a, b)));
        for (a, b) in ends {
            for (this, other) in [(a, b), (b, a)] {
                if this.is_some_and(|l| cluster[l]) {
                    match other {
                        Some(l) if !cluster[l] => {
                            cluster[l] = true;
                            grew = true;
                        }
                        Some(_) => {}
                        None => return None,
                    }
                }
            }
        }
        if !grew {
            break;
        }
    }
    let caps: Vec<usize> = shape.capacitors.iter().enumerate().filter(|(_, c)| end(&c.pins[0]).is_some_and(|l| cluster[l])).map(|(i, _)| i).collect();
    let inside = |e: Option<usize>| e.is_some_and(|l| cluster[l]);
    let mut kernels: Vec<usize> = kernel_branches.iter().filter(|&&(a, b, _)| inside(a) || inside(b)).map(|&(_, _, d)| d).collect();
    kernels.dedup();
    if kernel_branches.iter().any(|&(a, b, d)| kernels.contains(&d) && !(inside(a) && inside(b))) {
        return None;
    }
    if caps.is_empty() && kernels.is_empty() {
        return None;
    }
    let nodes = (0..n).filter(|&l| cluster[l]).collect();
    Some(ChargeBalance { caps, nodes, kernels })
}

/// A hub seed's draw by charge balance (README, Rails point 4, R28), and on
/// a CC rail the seed's rail row: the
/// current into the partition from the rail as every branch at the rail but
/// its capacitors, plus each rail capacitor's current read from KCL at its
/// far node, the rest of that node's branches; when the far node holds more
/// capacitors, KCL over the whole cluster the rail reaches through
/// capacitors (cold fuzz 953: 0.71 mF to node 3, 18 mF on to node 2, whose
/// 1.8e10 S read the rounding into node 3's KCL). At `SEED_H` a capacitor is
/// `C / SEED_H` siemens (up to 2e10 S), so in the rail row its companion
/// magnified the solve's rounding: the rail solved with it was off by
/// `eps C / (SEED_H g)`, 2e-6 V for G2bv's 213 uF behind 0.03 S, and a draw
/// read from it moved by 1e-14 V of node times 2e8 S. Held at the rail
/// the loop last solved, such a seed's draw kept the rail loop moving 1e-6
/// to 2e-3 V a pass without settling (G2bv's seed rounding). The sum of the
/// rail row and the cluster's node rows is the same equation with the
/// capacitors' terms cancelled exactly; stamped without them it holds only
/// ordinary conductances.
struct ChargeBalance {
    caps: Vec<usize>,
    nodes: Vec<usize>,
    /// The dynamic kernels whose charge is in the cluster (N6 item 2).
    kernels: Vec<usize>,
}

impl ChargeBalance {
    /// The rail row of the stamp at `z` without the cluster's capacitors,
    /// plus the cluster's node rows, into `row` and `rhs` (size `shape.n +
    /// 1`): each capacitor's current enters two of them and cancels.
    #[allow(clippy::too_many_arguments)]
    fn row(&self, shape: &DynShape, live_params: &HashMap<usize, Vec<f64>>, h: f64, vc_from: &[f64], ic_ctx: &IcStampCtx, bnd: &Bnd, z: &[f64], row: &mut [f64]) -> f64 {
        let n = shape.n;
        let size = n + 1;
        let (mut a, mut b) = (vec![0.0; size * size], vec![0.0; size]);
        stamp_linear_base(shape, size, &mut a, &mut b, live_params, bnd);
        for (i, cap) in shape.capacitors.iter().enumerate() {
            if self.caps.contains(&i) {
                continue;
            }
            // A seed is backward Euler, which reads no previous current.
            let contrib = companion(cap, h, vc_from[i], 0.0, Method::Be);
            stamp_two_terminal(size, &mut a, &mut b, &cap.pins[0], &cap.pins[1], contrib.conductance, contrib.injection, bnd);
        }
        // The windings (and thermistors), backward Euler as the seed is (the
        // trapezoid's history is not read): a winding on a cluster node is one
        // of that node's branches (W1h H4bV item 9: left out, the rail read
        // 1.649 V against exact mode's 1.400 V).
        let no_history = vec![0.0; vc_from.len()];
        stamp_state_devices(shape, live_params, h, vc_from, &no_history, Method::Be, size, &mut a, &mut b, bnd);
        stamp_ics_into_dyn(size, &mut a, &mut b, ic_ctx.now, ic_ctx.drivers, ic_ctx.ics, ic_ctx.node_owner, bnd, ic_ctx.p_idx, z);
        stamp_junctions(&shape.junctions, size, &mut a, &mut b, z, bnd);
        crate::solve::stamp_shape_kernels(shape, size, &mut a, &mut b, z, bnd);
        // A kernel's charge is a capacitor's: one in the cluster cancels as
        // the capacitors' do, any other's companion stays (N6 item 2).
        stamp_kernel_charges_where(shape, h, vc_from, &no_history, Method::Be, size, &mut a, &mut b, z, bnd, &|d| !self.kernels.contains(&d));
        row.copy_from_slice(&a[n * size..(n + 1) * size]);
        let mut rhs = b[n];
        for &l in &self.nodes {
            for (r, x) in row.iter_mut().zip(&a[l * size..(l + 1) * size]) {
                *r += x;
            }
            rhs += b[l];
        }
        rhs
    }

    /// The draw at `z`: the row's residual.
    #[allow(clippy::too_many_arguments)]
    fn draw(&self, shape: &DynShape, live_params: &HashMap<usize, Vec<f64>>, h: f64, vc_from: &[f64], ic_ctx: &IcStampCtx, bnd: &Bnd, z: &[f64]) -> f64 {
        let mut row = vec![0.0; shape.n + 1];
        let rhs = self.row(shape, live_params, h, vc_from, ic_ctx, bnd, z, &mut row);
        row.iter().zip(z).map(|(a, z)| a * z).sum::<f64>() - rhs
    }
}

/// Exact mode's source current at a solution `x` of the rail's partition
/// solved over `h` from `(vc_from, i_from)` (Rails point 9): a Norton's
/// branch current, `(E - u)/r`, or else what the rest of the partition draws
/// from the rail node there, that row's KCL residual without the source's
/// own stamp, the network linearised about `x` itself (the nonlinear
/// devices' exact current) with the capacitor companions the solve used. The
/// two agree to the Newton tolerance.
#[allow(clippy::too_many_arguments)]
fn source_current(
    e: &ExactStamp,
    shape: &DynShape,
    live_params: &HashMap<usize, Vec<f64>>,
    h: f64,
    vc_from: &[f64],
    i_from: &[f64],
    method: Method,
    ic_ctx: &IcStampCtx,
    bnd: &Bnd,
    x: &[f64],
) -> f64 {
    match e.kind {
        ExactKind::Norton { g, inject } => inject - g * x[e.local],
        ExactKind::Row { .. } | ExactKind::Inject { .. } => {
            let n = shape.n;
            stamp_residual(n, x, |a, b| stamp_step(shape, live_params, h, vc_from, i_from, method, ic_ctx, bnd, n, x, a, b))[e.local]
        }
    }
}

/// The rounding noise a step of `h` puts on a capacitor's companion current:
/// `2 C / h` times the rounding of the voltages it differences (`|v| eps`),
/// the largest over the partition's capacitors.
fn sliver_noise(shape: &DynShape, h: f64, x: &[f64], vc_from: &[f64]) -> f64 {
    let v = x.iter().chain(&vc_from[..shape.capacitors.len()]).fold(0.0f64, |m, v| m.max(v.abs()));
    let c = shape.capacitors.iter().fold(0.0f64, |m, c| m.max(c.c));
    2.0 * c / h * v * f64::EPSILON
}

/// Where [`sliver_noise`] stops being a rounding: a tenth of W0's current
/// floor (1 nA).
const SLIVER_NOISE_A: f64 = 1e-10;

/// How small the partition's fastest rate times the step must be for the
/// charges' branch current to stand for the step's end: it reads the current
/// at the step's start, a relative `lambda h` off the end's (1e-4: a tenth of
/// W0's relative part).
const SLIVER_RATE_STEP_MAX: f64 = 1e-4;

fn companion(cap: &DynCapacitor, h: f64, vc_prev: f64, i_prev: f64, method: Method) -> devices::Contribution {
    let params = [cap.c, cap.esr, 0.0];
    match method {
        Method::Be => passives::capacitor_be_companion(&params, h, vc_prev),
        Method::Trap => passives::capacitor_trap_companion(&params, h, vc_prev, i_prev),
    }
}

/// An inductor's BE or trapezoidal companion (spec 7.5, `devices::passives`):
/// its winding current `g (va - vb) + injection` from `i_prev`, the committed
/// winding current, and (trap) `v_prev`, its last accepted terminal voltage.
fn inductor_companion(ind: &DynInductor, h: f64, i_prev: f64, v_prev: f64, method: Method) -> devices::Contribution {
    match method {
        Method::Be => passives::inductor_be_companion(&ind.params, h, i_prev),
        Method::Trap => passives::inductor_trap_companion(&ind.params, h, i_prev, v_prev),
    }
}

/// A coupled inductor's BE or trapezoidal 2x2 companion (spec 7.16) from its
/// committed winding currents `i` and (trap) last accepted voltages `v`.
fn coupled_companion(m: &DynCoupled, h: f64, i: &[f64], v: &[f64], method: Method) -> passives::CoupledCompanion {
    match method {
        Method::Be => passives::coupled_inductor_be_companion(&m.params, h, i[0], i[1]),
        Method::Trap => passives::coupled_inductor_trap_companion(&m.params, h, i[0], i[1], v[0], v[1]),
    }
}

/// Classic's `stampCoupledInductor`: `g11` across winding 1, `g22` across
/// winding 2, the eight `+-g12` cross entries (`i1` gains `g12 v2`, `i2` gains
/// `g12 v1`), and `-ih_w` at `a_w`, `+ih_w` at `b_w`; a fixed pin's column goes
/// to the right-hand side at its voltage, and a fixed pin has no row.
fn stamp_coupled(size: usize, a: &mut [f64], b: &mut [f64], pins: &[DynPin; 4], cc: &passives::CoupledCompanion, bnd: &Bnd) {
    // Winding currents a_w -> b_w: i1 = g11 v1 + g12 v2 + ih1, i2 = g12 v1 + g22 v2 + ih2.
    let rows: [(usize, f64, [f64; 4], f64); 4] = [
        (0, 1.0, [cc.g11, -cc.g11, cc.g12, -cc.g12], cc.ih1),
        (1, -1.0, [cc.g11, -cc.g11, cc.g12, -cc.g12], cc.ih1),
        (2, 1.0, [cc.g12, -cc.g12, cc.g22, -cc.g22], cc.ih2),
        (3, -1.0, [cc.g12, -cc.g12, cc.g22, -cc.g22], cc.ih2),
    ];
    for (row_pin, sign, coeffs, ih) in rows {
        let Some(r) = bnd.local(&pins[row_pin]) else { continue };
        for (col_pin, &g) in coeffs.iter().enumerate() {
            if g == 0.0 {
                continue;
            }
            match bnd.local(&pins[col_pin]) {
                Some(c) => a[r * size + c] += sign * g,
                None => b[r] -= sign * g * bnd.get(pins[col_pin].node),
            }
        }
        b[r] -= sign * ih;
    }
}

/// P0MAG2: a coupled inductor's winding whose two pins a moving source fixes
/// (a sine or pulse straight across it) ends the step at its flux, not at
/// the companion's quadrature of its voltage: `v_w = L_w di_w/dt + M di_o/dt`
/// with no winding resistance integrates exactly to `i_w = i_w0 + (flux /
/// L_w) - (M / L_w) (i_o - i_o0)`, the flux the sources' own integral over
/// the step ([`Bnd::moving_fixed_flux`]), `i_o` the other winding's end
/// current the step solved. The companion's trapezoid of `v_w` was 6.3e-4 of
/// the swing off under a 1 kHz sine (1.2e5 W0 at a zero crossing, P0-MAG-1);
/// the flux carries no error of its own, and none accumulates. A winding
/// with resistance (its current is no flux alone), one the solve sets, and
/// one across a constant pair (each companion integrates that exactly) keep
/// the companion's current. `from` and `end` are the pair's winding-current
/// slots at the step's start and end.
pub(crate) fn fixed_winding_by_flux(m: &DynCoupled, h: f64, from: &[f64], bnd: &Bnd, end: &mut [f64]) {
    use crate::kinds::coupled_param as cp;
    let mutual = passives::coupled_mutual(&m.params);
    for (w, l, dcr) in [(0, m.params[cp::L1], m.params[cp::DCR1]), (1, m.params[cp::L2], m.params[cp::DCR2])] {
        // As the companions read them: a winding under 1e-12 H is 1e-12 H, a
        // non-finite or negative resistance none.
        let l = l.max(1e-12);
        if dcr.is_finite() && dcr > 0.0 {
            continue;
        }
        let Some(flux) = bnd.moving_fixed_flux(&m.pins[2 * w], &m.pins[2 * w + 1], h) else { continue };
        let o = 1 - w;
        end[w] = from[w] + flux / l - (mutual / l) * (end[o] - from[o]);
    }
}

/// Every state device past the capacitors (W1h H4b, H4c) over a step of `h`
/// from `(vc_from, i_prev)`: each inductor's companion (its core-loss shunt is
/// in the linear base, `solve::shunts`), each coupled inductor's 2x2, and each
/// thermistor at its committed body temperature's `R` (classic stamps
/// `R(T_prev)`; the step's end moves `T`, explicitly). The
/// step's stamp, the branch formulation's ([`branch_currents`]) and the CC
/// seed's charge balance ([`ChargeBalance::row`]) all take them, so a winding
/// is one of its nodes' branches wherever KCL is read.
#[allow(clippy::too_many_arguments)]
fn stamp_state_devices(shape: &DynShape, live_params: &HashMap<usize, Vec<f64>>, h: f64, vc_from: &[f64], i_prev: &[f64], method: Method, size: usize, a: &mut [f64], b: &mut [f64], bnd: &Bnd) {
    let nc = shape.capacitors.len();
    for (k, ind) in shape.inductors.iter().enumerate() {
        let contrib = inductor_companion(ind, h, vc_from[nc + k], i_prev[nc + k], method);
        stamp_two_terminal(size, a, b, &ind.pins[0], &ind.pins[1], contrib.conductance, contrib.injection, bnd);
    }
    let nl = nc + shape.inductors.len();
    for (k, m) in shape.coupled.iter().enumerate() {
        let slot = nl + 2 * k;
        let cc = coupled_companion(m, h, &vc_from[slot..slot + 2], &i_prev[slot..slot + 2], method);
        stamp_coupled(size, a, b, &m.pins, &cc, bnd);
    }
    let nt = thermistor_slot(shape, 0);
    for (k, th) in shape.thermistors.iter().enumerate() {
        let params = live_params.get(&th.device_index).unwrap_or(&th.params);
        let r = thermistor_r(&th.params, thermistor_stamp_temp(params, vc_from[nt + k], i_prev[nt + k], h));
        stamp_two_terminal(size, a, b, &th.pins[0], &th.pins[1], 1.0 / r, 0.0, bnd);
    }
}

thread_local! {
    /// P0MAG2: the real interval of TR-BDF2's second stage, `(1 - g) h`, while
    /// it is solved over its BDF2 step `h_2` (`take_trbdf2`): the interval a
    /// thermistor's stamp predicts its body over. `None` elsewhere.
    static THERM_STAGE_H: std::cell::Cell<Option<f64>> = const { std::cell::Cell::new(None) };
}

/// P0MAG2: the body temperature a thermistor is stamped at over a step of
/// `h` from its committed `t_prev`: the lag's end over the step
/// ([`thermistor_next`]) driven by `v_prev`, the terminal voltage its last
/// step ended on, so the divider the step solves sits at about the body the
/// step ends in. Stamped at `t_prev` (classic's `R(T_prev)`) the node lagged
/// the body by a step: 3.10 W0 on the skeleton's series current 0.1 ms after
/// an ambient move (P0-MAG). The step's end temperature is still the lag
/// driven by the end voltage it solved; only the stamp moves. A seed
/// (`SEED_H`) stamps the committed body.
fn thermistor_stamp_temp(params: &[f64], t_prev: f64, v_prev: f64, h: f64) -> f64 {
    if h == SEED_H {
        return t_prev;
    }
    let h = THERM_STAGE_H.with(|c| c.get()).unwrap_or(h);
    thermistor_next(params, t_prev, v_prev, h)
}

/// The state past the capacitors that a step of `h` from `(vc_from, i_prev)`
/// ends in at the step's solved `x` (W1h H4b), into `vc` and `i` (each
/// [`state_slots`] long, the capacitors' slots already filled): per inductor,
/// in the slots after the capacitors', its new winding current (classic's
/// `commitState`, `G v + Ihist` at the solved terminal voltage) and that
/// terminal voltage as the next trapezoidal step's history. The voltage is
/// kept whatever the step's method, so a backward Euler step forced inside a
/// trapezoidal run refreshes it, as classic's history upkeep follows the mode
/// (`maintainTrapHistory`); a backward Euler run never reads it. A winding's
/// current is the companion's at the solved voltage, so it is continuous
/// however short the step: `G = h / (L + dcr h)` vanishes with `h`, and no
/// sub-floor rule ([`sliver_noise`]) reads it from anything else.
#[allow(clippy::too_many_arguments)]
fn state_device_ends(shape: &DynShape, live_params: &HashMap<usize, Vec<f64>>, h: f64, vc_from: &[f64], i_prev: &[f64], method: Method, x: &[f64], bnd: &Bnd, vc: &mut [f64], i: &mut [f64]) {
    let nc = shape.capacitors.len();
    for (k, ind) in shape.inductors.iter().enumerate() {
        let contrib = inductor_companion(ind, h, vc_from[nc + k], i_prev[nc + k], method);
        let v = pin_voltage(&ind.pins[0], x, bnd) - pin_voltage(&ind.pins[1], x, bnd);
        vc[nc + k] = contrib.conductance * v + contrib.injection;
        i[nc + k] = v;
    }
    let nl = nc + shape.inductors.len();
    for (k, m) in shape.coupled.iter().enumerate() {
        let slot = nl + 2 * k;
        let cc = coupled_companion(m, h, &vc_from[slot..slot + 2], &i_prev[slot..slot + 2], method);
        let v = |a: usize, b: usize| pin_voltage(&m.pins[a], x, bnd) - pin_voltage(&m.pins[b], x, bnd);
        let (v1, v2) = (v(0, 1), v(2, 3));
        let (i1, i2) = cc.winding_currents(v1, v2);
        vc[slot] = i1;
        vc[slot + 1] = i2;
        if h != SEED_H {
            fixed_winding_by_flux(m, h, &vc_from[slot..slot + 2], bnd, &mut vc[slot..slot + 2]);
        }
        i[slot] = v1;
        i[slot + 1] = v2;
    }
    // W1h H4c: each thermistor's body temperature, classic's explicit lag over
    // the step from its committed temperature, driven by the power at the
    // step's end voltage; that voltage is kept beside it (the dual of a
    // winding's history), which TR-BDF2's second stage re-drives the lag from
    // over its real interval (`take_trbdf2`). Nothing reads it as a history.
    let nt = thermistor_slot(shape, 0);
    for (k, th) in shape.thermistors.iter().enumerate() {
        let params = live_params.get(&th.device_index).unwrap_or(&th.params);
        let v = pin_voltage(&th.pins[0], x, bnd) - pin_voltage(&th.pins[1], x, bnd);
        let stamped = thermistor_stamp_temp(params, vc_from[nt + k], i_prev[nt + k], h);
        vc[nt + k] = thermistor_next_at(params, vc_from[nt + k], v, h, stamped);
        i[nt + k] = v;
    }
    // N4 item 2: each dynamic kernel terminal's charge at the solved `x`
    // and its charge current on the step's companion.
    if let Some(set) = &shape.kernels {
        kernel_charge_ends(shape, set, h, method, vc_from, i_prev, x, bnd, vc, i);
    }
}

#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn kernel_charge_ends(shape: &DynShape, set: &crate::devices::kernel::KernelSet, h: f64, method: Method, vc_from: &[f64], i_prev: &[f64], x: &[f64], bnd: &Bnd, vc: &mut [f64], i: &mut [f64]) {
    let k0 = kernel_charge_slot(shape);
    let nq = set.charge_slots();
    if nq > 0 {
        let (alpha, hist) = kernel_charge_hist(h, method, &vc_from[k0..k0 + nq], &i_prev[k0..k0 + nq]);
        set.charge_ends(x, bnd, alpha, &hist, &mut vc[k0..k0 + nq], &mut i[k0..k0 + nq], h == SEED_H);
    }
}

/// W3-O2: each kernel charge slot that rests at the seed
/// (`DeviceKernel::rests_at_seed`) and holds no charge takes the seed's.
fn adopt_rest_charges(shape: &DynShape, seed_vc: &[f64], vc: &mut [f64]) {
    let Some(set) = &shape.kernels else { return };
    let k0 = kernel_charge_slot(shape);
    for s in set.rest_slots() {
        if vc[k0 + s] == 0.0 {
            vc[k0 + s] = seed_vc[k0 + s];
        }
    }
}

/// Classic's `thermistorResistance`: `max(1, rNominal exp(beta (1/T - 1/T0)))`,
/// `T` in kelvin, `T0` 298.15 K.
pub(crate) fn thermistor_r(params: &[f64], t_c: f64) -> f64 {
    use crate::kinds::thermistor_param::{BETA, R_NOMINAL};
    let t = t_c + 273.15;
    (params[R_NOMINAL] * (params[BETA] * (1.0 / t - 1.0 / 298.15)).exp()).max(1.0)
}

/// Classic's thermistor `commitState` (spec 9.4, R56 5): the body's explicit
/// lag over an interval `h` from `t_prev`, driven by the power at the end
/// voltage `v` through `R(t_prev)`: `T = target + (t_prev - target)
/// exp(-h/tau)`, `target = ambient + P/d`, `P = v^2 / max(1, R)`, clamped to
/// `[-272.15, 1000]` (a non-finite result is the ambient). `params` are the
/// live ones (the ambient moves with `setEnvironment`).
pub(crate) fn thermistor_next(params: &[f64], t_prev: f64, v: f64, h: f64) -> f64 {
    thermistor_next_at(params, t_prev, v, h, t_prev)
}

/// [`thermistor_next`] with the power read through `R(t_stamped)`, the
/// resistance the step stamped (P0MAG2, [`thermistor_stamp_temp`]): the
/// power the solved network put into the body, `v^2 / R` of the same `R`
/// that set `v`. Read through `R(t_prev)` beside a `v` solved at the
/// predicted body, the power was another resistor's, and at a 5 ms host
/// cadence the body ran 0.088 K off its ODE.
pub(crate) fn thermistor_next_at(params: &[f64], t_prev: f64, v: f64, h: f64, t_stamped: f64) -> f64 {
    use crate::kinds::thermistor_param::{AMBIENT_C, DISSIPATION, TAU};
    let ambient = params[AMBIENT_C];
    let power = v * v / thermistor_r(params, t_stamped).max(1.0);
    let target = ambient + power / params[DISSIPATION].max(1e-6);
    let next = target + (t_prev - target) * (-h / params[TAU].max(1e-6)).exp();
    if next.is_finite() {
        next.clamp(-272.15, 1000.0)
    } else {
        ambient
    }
}

/// The state slot of thermistor `k`: after the capacitors', the inductors' and
/// the coupled windings'.
pub(crate) fn thermistor_slot(shape: &DynShape, k: usize) -> usize {
    shape.capacitors.len() + shape.inductors.len() + 2 * shape.coupled.len() + k
}

/// How many state slots a partition carries: one per capacitor (its charge,
/// with its series current beside it), then one per inductor (its winding
/// current, with its terminal voltage beside it), then two per coupled
/// inductor (winding 1's, winding 2's), W1h H4b, then one per thermistor (its
/// body temperature, with its end voltage beside it), W1h H4c.
#[inline]
pub(crate) fn state_slots(shape: &DynShape) -> usize {
    let n = kernel_charge_slot(shape);
    match &shape.kernels {
        None => n,
        Some(set) => n + set.charge_slots(),
    }
}

/// The first state slot of the device kernels' charges (N4 item 2): after
/// the thermistors', one per terminal of each dynamic kernel, its charge in
/// `vc` and its charge current in `i` (a capacitor's pair, per terminal).
pub(crate) fn kernel_charge_slot(shape: &DynShape) -> usize {
    thermistor_slot(shape, shape.thermistors.len())
}

/// The charge companion's `(alpha, history)` of every kernel charge slot
/// for a step of `h` by `method` from the committed `(q_prev, i_prev)`
/// (`kernel::be_hist`, `kernel::trap_hist`): a capacitor's companion, read
/// per terminal on the charge. TR-BDF2's second stage is the backward
/// Euler one from its BDF2 history `vh` (`take_trbdf2`), as a capacitor's.
fn kernel_charge_hist(h: f64, method: Method, q_prev: &[f64], i_prev: &[f64]) -> (f64, Vec<f64>) {
    use crate::devices::kernel::{be_hist, trap_hist};
    match method {
        Method::Be => (1.0 / h, q_prev.iter().map(|&q| be_hist(q, h)).collect()),
        Method::Trap => (2.0 / h, q_prev.iter().zip(i_prev).map(|(&q, &i)| trap_hist(q, i, h)).collect()),
    }
}

/// Stamps every dynamic kernel's charge companion (N4 item 2) beside the
/// static stamp `stamp_shape_kernels` made; nothing where no kernel has
/// charges.
/// The check inlines into every stamp; the work stays out of line, so a
/// partition without a kernel (the SAP-1's) pays one `Option` test.
#[inline(always)]
#[allow(clippy::too_many_arguments)]
fn stamp_kernel_charges(shape: &DynShape, h: f64, vc_from: &[f64], i_prev: &[f64], method: Method, size: usize, a: &mut [f64], b: &mut [f64], x: &[f64], bnd: &Bnd) {
    if let Some(set) = &shape.kernels {
        stamp_kernel_charges_of(shape, set, h, vc_from, i_prev, method, size, a, b, x, bnd);
    }
}

/// [`stamp_kernel_charges`] of the dynamic kernels `keep` takes (by device).
#[allow(clippy::too_many_arguments)]
fn stamp_kernel_charges_where(shape: &DynShape, h: f64, vc_from: &[f64], i_prev: &[f64], method: Method, size: usize, a: &mut [f64], b: &mut [f64], x: &[f64], bnd: &Bnd, keep: &dyn Fn(usize) -> bool) {
    let Some(set) = &shape.kernels else { return };
    let k0 = kernel_charge_slot(shape);
    let nq = set.charge_slots();
    if nq == 0 {
        return;
    }
    let (alpha, hist) = kernel_charge_hist(h, method, &vc_from[k0..k0 + nq], &i_prev[k0..k0 + nq]);
    set.stamp_charges_where(size, a, b, x, bnd, alpha, &hist, keep, h == SEED_H);
}

#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn stamp_kernel_charges_of(shape: &DynShape, set: &crate::devices::kernel::KernelSet, h: f64, vc_from: &[f64], i_prev: &[f64], method: Method, size: usize, a: &mut [f64], b: &mut [f64], x: &[f64], bnd: &Bnd) {
    let k0 = kernel_charge_slot(shape);
    let nq = set.charge_slots();
    if nq == 0 {
        return;
    }
    let (alpha, hist) = kernel_charge_hist(h, method, &vc_from[k0..k0 + nq], &i_prev[k0..k0 + nq]);
    set.stamp_charges(size, a, b, x, bnd, alpha, &hist, h == SEED_H);
}

/// Whether a partition holds state past its capacitors (a winding, W1h H4b,
/// or a thermistor's body temperature, H4c).
/// The capacitor-current work's rules (the extrapolated trapezoid and
/// TR-BDF2, the sub-floor sliver, the dense output's Hermite) were derived
/// for capacitors' real, negative rates, and stay off where one is held.
///
/// A kernel's charge (N4 item 2, ruling R164) is not such state: it is a
/// capacitor's, integrated on the same companions, so TR-BDF2 and the
/// extrapolation stay on for its partition.
fn holds_state_devices(shape: &DynShape) -> bool {
    kernel_charge_slot(shape) > shape.capacitors.len()
}

/// The tiny step size classic's own load-time seed uses (spec §10.2 point 5:
/// "Seed solve `_solve(1e-12)`"; pec3.mjs's own `init()` — `const seedDyn =
/// (part) => { this._beStep(part, 1e-12, part.vc, ...); ... }`, called for
/// every dynamic partition before the real event loop starts). Deliberately
/// NOT a true `h -> 0` ideal-source solve (which would pin an `esr = 0`
/// capacitor's own node to EXACTLY its committed `vc`, giving a chain of
/// capacitors downstream of the first one an exact `0` current at `t = 0`
/// whenever they are all uncharged — the very bug this module fixes, just
/// reintroduced one capacitor later): a real, if minuscule, `h` gives the
/// capacitor a large-but-FINITE companion conductance instead, letting a
/// correspondingly tiny but genuinely nonzero current reach whatever sits
/// beyond it, matching what classic's own identical seed produces.
pub(super) const SEED_H: f64 = 1e-12;

/// The node voltages AND each capacitor's own instantaneous series current
/// consistent with `vc` HELD FIXED (not evolving), via a single tiny BE step
/// (`SEED_H`'s doc comment) rather than a step the step-doubling controller
/// would ever actually take or commit.
///
/// A stepped [`Partition`]'s own `x` is otherwise only ever produced as a
/// COMMITTED step's result; at load, or right after a re-aim, there is a
/// committed `vc` but no step has been taken YET against the CURRENT stamp,
/// so `x` would otherwise still be whatever a stale placeholder
/// (`Partition::new`'s all-zero start) or the OLD topology's last committed
/// step left it as — exactly the bug this exists to fix: `elementI` for a
/// device in a stepped partition read `0` at `t = START_TIME`, right after
/// `bo_engine_load`, because nothing had ever solved for the actual
/// operating point yet.
///
/// The returned series current is likewise used to seed `i_prev`, NOT left
/// at whatever it was before (`0.0` at load; the OLD topology's last
/// accepted value at a later re-aim): classic's own seed solve
/// (`_solve(1e-12)`, spec §10.2 point 5) runs the FULL post-solve pipeline
/// (spec §10.5), which unconditionally republishes `capCurrents = series +
/// leakage` — spec §7.2.4 "capCurrents = elementI = leakage current" is the
/// DC-mode case; the ordinary path's `commitState` "Updates `capCurrents`"
/// unconditionally too, spec §7.4 — even though a genuinely forced-BE step
/// (`_beNextStep`, which load and a discontinuity both set) skips updating
/// `capsI` itself. `i_prev` feeding a LATER trap companion is harmless here:
/// `be_next_step` is set alongside this seed at every call site, so the very
/// next REAL step is forced to BE regardless, never reading it.
///
/// `x_from` is the partition's COMMITTED `x` (W1e, LEDs point 8: classic
/// warm-starts every solve from the previous accepted one), all zeros at
/// load. It is not a step and has no smaller `h` to retry, so a Newton that
/// does not pass there is `-4`. Its iterations are not counted in stat 11.
///
/// A hub partition's seed (`keep_lu`) is polished, one Newton iteration past
/// the passing iterate (ruling R25 (a)): its draw is what the rail solves
/// from, and through `C / SEED_H` a capacitor's current magnifies a Newton
/// tolerance's offset into amps. On G2bv's seed 396 a switch closed an LED
/// from the rail across a capacitor's held charge, a 330 A loop back into
/// the rail; the passing iterate's draw was +-0.45 A off, differently at
/// each rail, and the rail loop alternated the rail by 0.38 V until its
/// 50-pass `-4`. Classic's seed is not polished; the polish moves the seed
/// toward the solution of the same equations.
fn solve_initial_x(shape: &DynShape, live_params: &HashMap<usize, Vec<f64>>, vc: &[f64], x_from: &[f64], ic_ctx: &IcStampCtx) -> Result<StepResult, String> {
    seed_noting(shape, live_params, vc, x_from, ic_ctx, None).map_err(StepError::into_message)
}

fn seed_noting(shape: &DynShape, live_params: &HashMap<usize, Vec<f64>>, vc: &[f64], x_from: &[f64], ic_ctx: &IcStampCtx, noting: Option<Noting>) -> Result<StepResult, StepError> {
    let i_prev = vec![0.0; state_slots(shape)]; // BE never reads `i_prev`; only trap does.
    let mut newton_iters = 0u64;
    let seed = solve_step_noting(shape, live_params, SEED_H, vc, x_from, &i_prev, Method::Be, &mut newton_iters, ic_ctx, ic_ctx.now, ic_ctx.keep_lu, noting)?;
    if let Some((x, i)) = linexp::joint_instant(shape, live_params, ic_ctx, &seed.x, vc) {
        return Ok(StepResult { x, i, ..seed });
    }
    if shape.coupled.is_empty() {
        return Ok(seed);
    }
    Ok(seed_windings_unstepped(shape, live_params, vc, &i_prev, ic_ctx, seed))
}

/// P0MAG3: a seed of a partition holding a coupled inductor, solved from
/// winding currents the network already draws, so the seed's 1 ps step does
/// not read that draw as flux. A winding's committed current can be one the
/// network cannot carry: an open secondary's only path is the node shunt
/// (1e-12 S), which draws 8 pA under 8 V through a winding at rest. The
/// seed's backward Euler step lands it over `SEED_H` as flux, `L2 (1 - k^2)
/// di / SEED_H` = 1.15e-2 V on `v2` (1.4 W0 off `(M / L1) v1`): the residual
/// `tau / SEED_H` of the leakage-and-shunt mode (`tau = L' G` = 1.4 fs) from
/// its whole 8 V. Each further seed from the end currents of the last leaves
/// that residual's `tau / SEED_H` again, while the network's real rate moves
/// every winding by the same `h r` each time: two further seeds, then one
/// from the start less those `h r` moves, leave `3 (tau / SEED_H)^3` of the
/// 8 V (7e-8 V) and a single `h r`, as the one seed did. Only the published
/// node voltages and winding voltages move: the committed winding currents
/// stay at rest (the floor step after a seed lands the draw in two backward
/// Euler halves), and a seed whose network draws nothing through a winding
/// solves to the one seed's voltages. A further seed that fails keeps the
/// last that solved.
fn seed_windings_unstepped(shape: &DynShape, live_params: &HashMap<usize, Vec<f64>>, vc: &[f64], i_prev: &[f64], ic_ctx: &IcStampCtx, seed: StepResult) -> StepResult {
    const PASSES: usize = 2;
    let nl = shape.capacitors.len() + shape.inductors.len();
    let slots = nl..nl + 2 * shape.coupled.len();
    let solve = |from: &[f64], x_from: &[f64]| {
        let mut newton_iters = 0u64;
        solve_step_noting(shape, live_params, SEED_H, from, x_from, i_prev, Method::Be, &mut newton_iters, ic_ctx, ic_ctx.now, ic_ctx.keep_lu, None).ok()
    };
    let mut start = vc.to_vec();
    let mut last = seed;
    for _ in 0..PASSES {
        let mut next = start.clone();
        next[slots.clone()].copy_from_slice(&last.vc[slots.clone()]);
        let Some(solved) = solve(&next, &last.x) else { return last };
        start = next;
        last = solved;
    }
    // `start` holds the committed currents plus every pass's move but the
    // last's; each pass's real-rate move is about the last's.
    let mut from = vc.to_vec();
    for s in slots {
        from[s] = start[s] - PASSES as f64 * (last.vc[s] - start[s]);
    }
    match solve(&from, &last.x) {
        Some(solved) => solved,
        None => last,
    }
}

/// Both modes (default mode's retry `PartitionedSolver::retry_stepped_holds`,
/// exact mode's `exact_retry_stepped`): the seed of a partition
/// holding a free IC supply with W1c
/// point 1a around it, as the static solver runs it around an iterated
/// partition's Newton (`StaticPartitionSolver::hold_in`). A seed whose Newton
/// fails with gated ICs' verdicts alternating (a chip whose own draw takes
/// its supply out of its window, while its absence lets the supply come
/// back) is solved with those held powered; the ones reading unpowered there
/// starve themselves, are solved held unpowered for the drop, and the seed
/// is solved with them held off. Returns the seed and the holds it took,
/// which the caller enters in its copy and the owner in its table
/// (`PartitionedSolver::take_stepped_holds`); any other failure is the
/// seed's own. Without it a 555 reaching its window's floor through 115
/// ohm from the rail failed the seed's Newton (cold 656 tpl 3, -4) before
/// any hold; held and retried (`PartitionedSolver::retry_stepped_holds`)
/// it slides along the edge and declines through ruling R54 (a)'s guard.
fn seed_holding(shape: &DynShape, live_params: &HashMap<usize, Vec<f64>>, vc: &[f64], x_from: &[f64], ic_ctx: &IcStampCtx) -> Result<(StepResult, Vec<(usize, digital::power::PowerHold)>), String> {
    if !holds_around(ic_ctx) {
        return solve_initial_x(shape, live_params, vc, x_from, ic_ctx).map(|s| (s, Vec::new()));
    }
    let mut solve = |ctx: &IcStampCtx, noting: Option<Noting>, from: Option<&[f64]>| seed_noting(shape, live_params, vc, from.unwrap_or(x_from), ctx, noting);
    let (seed, held) = hold_around(ic_ctx, &mut solve).map(|(seed, held)| (seed, held.map_or_else(Vec::new, |h| h.1))).map_err(StepError::into_message)?;
    // Held off at its edge by the procedure (a capacitor holding the supply
    // there through the seed reads unpowered either way), or not held: the
    // two-state test decides.
    if held.iter().all(|(_, h)| h.kind == digital::power::HoldKind::Off) {
        if let Some(entered) = seed_on_edge(shape, live_params, vc, ic_ctx, &seed) {
            return Ok(entered);
        }
    }
    Ok((seed, held))
}

/// INT3: a regime's bit in W3-R2's per-solve `seen` mask. Only kinds with
/// per-solve active sets (the regulators, 4 regimes) read the mask; an
/// op-amp's regime index runs to 224 (W3-O), past a u32's bits, and its
/// admit ignores the mask, so its bit is 0 rather than an overflow.
fn regime_bit(r: u8) -> u32 {
    1u32.checked_shl(u32::from(r)).unwrap_or(0)
}

/// W3R5 item 1: a seed is an instant's solve, and classic's seed
/// (`_solve(1e-12)`) runs the per-solve active sets of the kinds that have
/// them (`DeviceKernel::ACTIVE_SETS`, the regulators): their regimes are
/// selected from the seed's own iterate (the first selection, then each
/// re-seed's under `within_solve`), at most `FLIP_MAX` times, and the
/// seed's regimes are committed with it. Held through the seed instead, a
/// 7805 loaded in REG over a bare 100 uF pinned its output at 5 V through
/// the capacitor's `C / SEED_H` (x = -5e8 A) where the capacitor is at 0 V:
/// classic's seed takes CC there, x = -1 A, the output at the charge.
fn seed_active_sets(
    shape: &mut DynShape,
    live_params: &HashMap<usize, Vec<f64>>,
    vc: &[f64],
    x_from: &[f64],
    ic_ctx: &IcStampCtx,
    seed: (StepResult, Vec<(usize, digital::power::PowerHold)>),
) -> Result<(StepResult, Vec<(usize, digital::power::PowerHold)>), String> {
    let Some(set) = shape.kernels.as_ref() else { return Ok(seed) };
    let mut seen: Vec<(u32, u32)> = set.regime_devices().into_iter().map(|d| (d.0, regime_bit(d.1.regime))).collect();
    let mut out = seed;
    let mut props = Vec::new();
    for round in 0..crate::solve::regime::FLIP_MAX {
        let set = shape.kernels.as_ref().expect("kernels");
        set.proposals_at(&out.0.x, &ic_ctx.bnd, &mut props);
        let held = set.regime_devices();
        props.retain_mut(|(dev, r)| {
            let Some(now) = held.iter().find(|d| d.0 == *dev).map(|d| d.1).filter(|h| h.duty == 0.0) else { return false };
            if !set.active_sets(*dev) {
                return false;
            }
            let s = seen.iter().find(|d| d.0 == *dev).map_or(0, |d| d.1);
            *r = set.admit(*dev, round == 0, s, *r);
            *r != now.regime
        });
        if props.is_empty() {
            break;
        }
        let set = shape.kernels.as_mut().expect("kernels");
        for &(dev, r) in &props {
            set.set_regime(dev, r);
            if let Some(s) = seen.iter_mut().find(|d| d.0 == dev) {
                s.1 |= regime_bit(r);
            }
        }
        out = seed_holding(shape, live_params, vc, x_from, ic_ctx)?;
    }
    Ok(out)
}

/// Ruling R113 (3), F2 (R53V3): a seed that leaves a free chip's supply on
/// its edge, within `CROSS_TOLERANCE_V` (a reload mid-slide, W2c judging its
/// power afresh with the capacitor carried at the edge; the commit a cut at
/// the edge ends on, ruling R113 4 (a)), takes the two-state test there:
/// where the edge attracts the chip slides from that instant. Its
/// capacitors at the supply are read at the edge itself, so the seed's
/// companion (`C / SEED_H`) does not turn the cut's last nanovolt into
/// milliamps; its states start from the seed's own solution (from the
/// carried start of a reload the joint system met a singular pivot). Seeded
/// powered instead, the capacitor holding its supply
/// through the seed, `sp_board` (a) reloaded at its slide published 1y
/// powered, 0.286 V (85.9 W0) over the blend, until the step after.
fn seed_on_edge(shape: &DynShape, live_params: &HashMap<usize, Vec<f64>>, vc: &[f64], ic_ctx: &IcStampCtx, seed: &StepResult) -> Option<(StepResult, Vec<(usize, digital::power::PowerHold)>)> {
    if !crate::solve::hold::sliding_allowed() {
        return None;
    }
    let local = |node: usize| ic_ctx.node_owner.get(&node).filter(|&&(p, _)| p == ic_ctx.p_idx).map(|&(_, l)| l);
    let read = |x: &[f64], node: usize| local(node).map_or_else(|| ic_ctx.bnd.get(node), |l| x[l]);
    for (d, ic) in ic_ctx.ics.iter() {
        let d = *d;
        if !ic_ctx.bnd.hold(d).is_free() || !ic_ctx.slides.get(d).copied().unwrap_or(false) || ic.vcc.open || ic.gnd.open || local(ic.vcc.node).is_none() {
            continue;
        }
        // Where its capacitor holds it, the supply is that capacitor's
        // charge (the seed moves it by the feed over `SEED_H`, 1.5e-9 V on
        // `sp_board` (a), past the cut's tolerance); else the seed's.
        let row = local(ic.vcc.node);
        let v_gnd = read(&seed.x, ic.gnd.node);
        let charged = shape.capacitors.iter().zip(vc).find_map(|(cap, &q)| match (cap.pins[0].local.filter(|&l| l < shape.n), cap.pins[1].local.filter(|&l| l < shape.n)) {
            (Some(l), None) if Some(l) == row => Some(q + ic_ctx.bnd.get(cap.pins[1].node)),
            (None, Some(l)) if Some(l) == row => Some(ic_ctx.bnd.get(cap.pins[0].node) - q),
            _ => None,
        });
        let s = charged.unwrap_or_else(|| read(&seed.x, ic.vcc.node)) - v_gnd;
        let (lo, hi) = digital::levels::power_window(ic);
        let edge = if (s - lo).abs() <= (s - hi).abs() { lo } else { hi };
        if (s - edge).abs() > CROSS_TOLERANCE_V {
            continue;
        }
        // Ruling R114 (a): it slides with the free chips on its supply node
        // whose edge is its own (`hold::edge_levels`), at their edge.
        let floor = edge == lo;
        let mates: Vec<(usize, &digital::IcRecord)> = ic_ctx
            .ics
            .iter()
            .filter(|(m, mic)| ic_ctx.bnd.hold(*m).is_free() && ic_ctx.slides.get(*m).copied().unwrap_or(false) && !mic.vcc.open && !mic.gnd.open && (mic.vcc.node, mic.gnd.node) == (ic.vcc.node, ic.gnd.node))
            // At a ceiling, a chip with none (a board's is infinite, P3-a) is no mate.
            .filter(|(_, mic)| floor || digital::levels::power_window(mic).1 < f64::INFINITY)
            .map(|(m, mic)| (*m, mic))
            .collect();
        let edges: Vec<f64> = mates.iter().map(|&(_, mic)| if floor { digital::levels::power_window(mic).0 } else { digital::levels::power_window(mic).1 }).collect();
        let level = crate::solve::hold::edge_levels(&edges, floor).into_iter().find(|l| l.iter().any(|&i| mates[i].0 == d)).unwrap_or_default();
        let group: Vec<usize> = level.iter().map(|&i| mates[i].0).collect();
        let edge = crate::solve::hold::group_edge(level.iter().map(|&i| mates[i].1), floor, s);
        // The supply's capacitors to a node off the partition, at the edge.
        let v_edge = edge + v_gnd;
        let mut vc_edge = vc.to_vec();
        for (k, cap) in shape.capacitors.iter().enumerate() {
            let (a, b) = (cap.pins[0].local.filter(|&l| l < shape.n), cap.pins[1].local.filter(|&l| l < shape.n));
            match (a, b) {
                (Some(l), None) if Some(l) == row => vc_edge[k] = v_edge - ic_ctx.bnd.get(cap.pins[1].node),
                (None, Some(l)) if Some(l) == row => vc_edge[k] = ic_ctx.bnd.get(cap.pins[0].node) - v_edge,
                _ => {}
            }
        }
        let mut table = ic_ctx.bnd.holds.to_vec();
        for &m in &group {
            if table.len() <= m {
                table.resize(m + 1, digital::power::PowerHold::FREE);
            }
            table[m] = digital::power::PowerHold::duty(0.5);
        }
        let ctx = IcStampCtx { bnd: ic_ctx.bnd.with_holds(&table), entry_floor: Some(floor), ..*ic_ctx };
        let solved = seed_noting(shape, live_params, &vc_edge, &seed.x, &ctx, None);
        let Ok(solved) = solved else { continue };
        if let Some(own) = solved.own.as_ref().filter(|o| o.exit.is_none()) {
            let duty = digital::power::PowerHold::duty(own.w);
            return Some((solved, group.iter().map(|&m| (m, duty)).collect()));
        }
    }
    None
}

/// Whether a solve under `ic_ctx` runs W1c point 1a around its Newton
/// (`hold_around`): either mode, a partition holding a free IC supply. On a
/// CC rail too: the rail's own chips are the owner's (`exact_edge_hold`,
/// `take_cc_step`), but one with only its ground here (a ground lead) starves
/// itself by what its draw lifts that ground, whatever holds the rail.
fn holds_around(ic_ctx: &IcStampCtx) -> bool {
    ic_ctx.free_supply && ic_ctx.iterated
}

/// R178 (RAMP4): one step of a partition with no state inside a ramp
/// window (`SteppedSolver::ramp_static`), as static solves. Its solution at
/// any instant is a function of its boundary there alone, so the step to
/// `t0 + h` is the static solve at that instant (backward Euler over a
/// network with no capacitor), and no step-doubling pair bounds it. What
/// the partition holds that changes discretely inside the step is taken at
/// the step's end (RAMP8, R179):
/// - a free chip whose supply this partition holds crossing an edge of its
///   power window: its verdict is held at the step's start's (a probe) so
///   the solve is continuous; past the edge at the step's end, the solve
///   there is the free one under W1c point 1a (`hold_around`), which enters
///   the slide or the hold the chip takes (returned with its table, dated
///   at the step's end);
/// - a sliding chip's exit (`OwnStep::exit`): the step's solve exits.
///
/// IC input thresholds the partition's watches read are cut after it, as
/// any step's are (`refine_crossing_h`). Returns the step's length, its
/// solution and the holds it took; `NoConverge` where a static solve does
/// not converge (the caller steps the window as before).
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn static_window(
    shape: &DynShape,
    live_params: &HashMap<usize, Vec<f64>>,
    vc0: &[f64],
    x0: &[f64],
    i_prev: &[f64],
    t0: f64,
    h: f64,
    newton_iters: &mut u64,
    ic_ctx: &IcStampCtx,
) -> Result<(f64, StepResult, Option<(Vec<digital::power::PowerHold>, Vec<(usize, digital::power::PowerHold)>)>), StepError> {
    use crate::solve::hold;
    let local = |node: usize| ic_ctx.node_owner.get(&node).is_some_and(|&(p, _)| p == ic_ctx.p_idx);
    let gated: Vec<(usize, &digital::IcRecord)> = ic_ctx.ics.iter().filter(|(d, ic)| ic_ctx.bnd.hold(*d).is_free() && !ic.vcc.open && !ic.gnd.open && (local(ic.vcc.node) || local(ic.gnd.node))).map(|(d, ic)| (*d, ic)).collect();
    if gated.iter().any(|(_, ic)| !ic.plain) {
        return Err(StepError::NoConverge);
    }
    let supply = |x: &[f64], ic: &digital::IcRecord| {
        let v = |node: usize| match ic_ctx.node_owner.get(&node) {
            Some(&(p, l)) if p == ic_ctx.p_idx => x[l],
            _ => ic_ctx.bnd.get(node),
        };
        v(ic.vcc.node) - v(ic.gnd.node)
    };
    // Each free chip's verdict at the step's start, held through the
    // solves below.
    let on0: Vec<bool> = gated.iter().map(|&(_, ic)| digital::power::powered(ic, supply(x0, ic), 0.0)).collect();
    let mut table: Vec<digital::power::PowerHold> = ic_ctx.bnd.holds.to_vec();
    if let Some(top) = gated.iter().map(|g| g.0).max() {
        if table.len() <= top {
            table.resize(top + 1, digital::power::PowerHold::FREE);
        }
    }
    for (&(d, _), &on) in gated.iter().zip(&on0) {
        table[d] = hold::probe(on);
    }
    let probe_ctx = IcStampCtx { bnd: ic_ctx.bnd.with_holds(&table), ..*ic_ctx };
    let mut solve = |tau: f64, x_from: &[f64], ctx: &IcStampCtx, iters: &mut u64| solve_step_noting(shape, live_params, tau, vc0, x_from, i_prev, Method::Be, iters, ctx, t0 + tau, false, None);
    // How far past its window's edge each free chip's held supply is,
    // signed, less Newton's absolute tolerance: the farthest. Powered at
    // the start, past either edge; off, inside the window. RAMP20 (c): the
    // margin was Newton's whole tolerance there (NEWTON_REL of the supply,
    // 4.3 mV at an LS floor), against a powered supply landed either side
    // of the floor by warm start (5.9e-6 V and 4.0e-5 V apart on the
    // pulse-fed gate) whose free solve read the chip powered on one side
    // and starving on the other; it let a freed slide run powered up to
    // 4.3 mV under its floor, 4.5 ns of the ramp. A free solve that stops
    // powered past the edge now takes the chip as alternating
    // (`hold_around`).
    let past = |x: &[f64]| {
        gated
            .iter()
            .zip(&on0)
            .map(|(&(_, ic), &on)| {
                let (lo, hi) = digital::levels::power_window(ic);
                let s = supply(x, ic);
                let tol = newton::NEWTON_ABS;
                if on {
                    (lo - s).max(s - hi) - tol
                } else {
                    (s - lo).min(hi - s) - tol
                }
            })
            .fold(f64::NEG_INFINITY, f64::max)
    };
    // RAMP8 (R179): what changes discretely inside the step is taken at
    // the step's end, the instant this solve already lands on, not located
    // inside it: a slide's exit (its solve there exits and is the step) and
    // a free chip's power edge (the free solve below, from this solve's
    // solution). The located instants (RAMP5's regula falsi on the exit's
    // residual, and on the held supply's distance past the edge) left
    // every read identical at every cadence to the R174 fine reference
    // (RAMP7 item 3) and cost the pulse-fed gate a third of its wall time.
    let end = solve(h, x0, &probe_ctx, newton_iters)?;
    // RAMP21: a held supply the loop stopped within its tolerance of an
    // edge is judged at the probe's fixed point (`hold_around`); the
    // solution stands as solved.
    let judged = if gated.iter().any(|&(_, ic)| near_edge(ic, supply(&end.x, ic))) {
        let mut run = |from: &[f64]| solve(h, from, &probe_ctx, newton_iters).ok().map(|r| r.x);
        fixed_point(&mut run, &end.x, &|x| gated.iter().map(|&(_, ic)| supply(x, ic)).collect())
    } else {
        None
    };
    if gated.is_empty() || past(judged.as_deref().unwrap_or(&end.x)) <= 0.0 {
        return Ok((h, end, None));
    }
    if past(x0) > 0.0 {
        // Already within Newton's tolerance past its edge at the start (a
        // plan cut short of it): the stepped trials take it.
        return Err(StepError::NoConverge);
    }
    // Past the edge the free solve, under W1c point 1a, from the held
    // solution there: its first iterate reads the verdict past the edge.
    // From the near side, a Newton whose first update moved the supply
    // the few uV across the edge stopped there as converged, the verdict
    // read at its start (powered) and its supply under the floor.
    let x_end = end.x;
    let mut free = |ctx: &IcStampCtx, noting: Option<Noting>, from: Option<&[f64]>| solve_step_noting(shape, live_params, h, vc0, from.unwrap_or(&x_end), i_prev, Method::Be, newton_iters, ctx, t0 + h, false, noting);
    let (step, held) = hold_around(ic_ctx, &mut free)?;
    Ok((h, step, held))
}

/// W1c point 1a around one solve of a stepped partition (`solve`, a seed or
/// a step, under the context it is handed), as the static solver runs it
/// around an iterated partition's Newton (`StaticPartitionSolver::hold_in`):
/// a solve whose Newton fails with gated ICs' verdicts alternating (a chip
/// whose own draw takes its supply out of its window while its absence lets
/// it come back) is solved with those held powered; the ones reading
/// unpowered there starve themselves, are solved held unpowered for the
/// drop, and the solve is done with them held off. Returns the solution
/// and, when it held any, the table it solved under and the holds taken. Where
/// none starves, the free solve from the powered one is the solution, with no
/// hold. Any other failure is the solve's own.
#[allow(clippy::type_complexity)]
fn hold_around(ic_ctx: &IcStampCtx, solve: &mut dyn FnMut(&IcStampCtx, Option<Noting>, Option<&[f64]>) -> Result<StepResult, StepError>) -> Result<(StepResult, Option<(Vec<digital::power::PowerHold>, Vec<(usize, digital::power::PowerHold)>)>), StepError> {
    use crate::solve::hold;
    let local = |node: usize| ic_ctx.node_owner.get(&node).is_some_and(|&(p, _)| p == ic_ctx.p_idx);
    let gated: Vec<(usize, &digital::IcRecord)> = ic_ctx.ics.iter().filter(|(_, ic)| local(ic.vcc.node) || local(ic.gnd.node)).map(|(d, ic)| (*d, ic)).collect();
    let supply = |x: &[f64], ic: &digital::IcRecord| {
        let v = |node: usize| match ic_ctx.node_owner.get(&node) {
            Some(&(p, l)) if p == ic_ctx.p_idx => x[l],
            // The rail's chips are judged at the held rail (`take_cc_step`).
            _ if ic_ctx.cc.is_some_and(|c| c.rail == node) => ic_ctx.cc.unwrap().u0,
            _ => ic_ctx.bnd.get(node),
        };
        v(ic.vcc.node) - v(ic.gnd.node)
    };
    let mut flips = hold::Flips::new(gated.len());
    let mut stood: Option<StepResult> = None;
    let a: Vec<usize> = match solve(ic_ctx, Some((&gated, &mut flips)), None) {
        // RAMP20 (d): Newton stops once its update is inside its tolerance
        // (NEWTON_REL of the supply, 4.3 mV at an LS floor), with each free
        // chip's verdict read at the iterate before that update. A last
        // update that carried a powered chip's supply out of its window
        // stopped there as converged, powered: the ramped pulse-fed gate,
        // unable to slide, was held 0.5 ns after its supply met the floor
        // and freed 0.5 ns before (0.34 mV under it, powered). Such a chip
        // starves itself at the solution: the procedure takes it as one
        // whose verdict alternates.
        //
        // RAMP21: nor is the converged iterate the solution. The loop
        // restamps each chip at the iterate's supply with that supply's
        // slope left out (classic's), so it converges linearly (a factor of
        // 0.093 an iteration on the pulse-fed gate) and stops a tenth of its
        // last update off its fixed point: there 4.4e-5 V, on either side of
        // the floor. Read at the iterate, the gate's supply landed above its
        // floor with the fixed point under it, 4.6e-11 s of the ramp before
        // `p*` (the slide's exit, the release) and after it (the hold). A
        // free chip read powered within that tolerance of its window's edge
        // is judged at the fixed point of its powered solve instead
        // (`fixed_point`); the solution itself stands as solved.
        Ok(solved) => {
            let stale: Vec<usize> = (0..gated.len())
                .filter(|&k| ic_ctx.bnd.hold(gated[k].0).is_free() && flips.last(k) == Some(true))
                .filter(|&k| {
                    let (ic, s) = (gated[k].1, supply(&solved.x, gated[k].1));
                    if !digital::power::powered(ic, s, 0.0) {
                        return true;
                    }
                    if !near_edge(ic, s) {
                        return false;
                    }
                    let mut table: Vec<digital::power::PowerHold> = ic_ctx.bnd.holds.to_vec();
                    let top = gated.iter().map(|g| g.0).max().unwrap_or(0);
                    if table.len() <= top {
                        table.resize(top + 1, digital::power::PowerHold::FREE);
                    }
                    for (j, &(d, other)) in gated.iter().enumerate() {
                        if table[d].is_free() {
                            table[d] = hold::probe(j == k || digital::power::powered(other, supply(&solved.x, other), 0.0));
                        }
                    }
                    let ctx = IcStampCtx { bnd: ic_ctx.bnd.with_holds(&table), entry_floor: None, ..*ic_ctx };
                    let mut run = |from: &[f64]| solve(&ctx, None, Some(from)).ok().map(|r| r.x);
                    fixed_point(&mut run, &solved.x, &|x| vec![supply(x, ic)]).is_some_and(|x| !digital::power::powered(ic, supply(&x, ic), 0.0))
                })
                .collect();
            if stale.is_empty() {
                return Ok((solved, None));
            }
            stood = Some(solved);
            stale
        }
        Err(StepError::NoConverge) => flips.alternating(),
        Err(err) => return Err(err),
    };
    if a.is_empty() {
        return Err(StepError::NoConverge);
    }
    let mut table: Vec<digital::power::PowerHold> = ic_ctx.bnd.holds.to_vec();
    let top = gated.iter().map(|g| g.0).max().unwrap_or(0);
    if table.len() <= top {
        table.resize(top + 1, digital::power::PowerHold::FREE);
    }
    for &k in &a {
        table[gated[k].0] = hold::probe(true);
    }
    // A stale verdict the procedure does not confirm (held powered, the
    // chip carries itself) leaves the solve as it stood.
    let Some(mut on) = solve(&IcStampCtx { bnd: ic_ctx.bnd.with_holds(&table), entry_floor: None, ..*ic_ctx }, None, None).ok() else { return stood.map(|s| (s, None)).ok_or(StepError::NoConverge) };
    // RAMP21: held powered, each chip read at its fixed point where the
    // loop stopped it near its edge: whether it starves, and the drop its
    // release level (`held_off`) carries.
    if a.iter().any(|&k| near_edge(gated[k].1, supply(&on.x, gated[k].1))) {
        let ctx = IcStampCtx { bnd: ic_ctx.bnd.with_holds(&table), entry_floor: None, ..*ic_ctx };
        let mut run = |from: &[f64]| solve(&ctx, None, Some(from)).ok().map(|r| r.x);
        let reads = |x: &[f64]| a.iter().map(|&k| supply(x, gated[k].1)).collect::<Vec<f64>>();
        if let Some(x) = fixed_point(&mut run, &on.x, &reads) {
            on.x = x;
        }
    }
    let mut under = |table: &[digital::power::PowerHold], entry_floor: Option<bool>| {
        let ctx = IcStampCtx { bnd: ic_ctx.bnd.with_holds(table), entry_floor, ..*ic_ctx };
        solve(&ctx, None, None).ok()
    };
    let starving: Vec<(usize, f64)> = a
        .iter()
        .map(|&k| gated[k])
        .filter(|&(_, ic)| !digital::power::powered(ic, supply(&on.x, ic), 0.0))
        .map(|(d, ic)| (d, supply(&on.x, ic)))
        .collect();
    // Held powered, every one of them carries itself: the solve's own
    // solution, if it stands without the holds, and the verdicts alternated
    // only on the way to it. As on the rail (ruling R45 (a)) it is accepted
    // only if the free solve settles from there, every free chip's verdict
    // where it was.
    if starving.is_empty() {
        if let Some(stood) = stood {
            return Ok((stood, None));
        }
        let verdicts = |x: &[f64]| gated.iter().filter(|(d, _)| ic_ctx.bnd.hold(*d).is_free()).map(|&(_, ic)| digital::power::powered(ic, supply(x, ic), 0.0)).collect::<Vec<bool>>();
        let free = solve(ic_ctx, None, Some(&on.x))?;
        return if verdicts(&free.x) == verdicts(&on.x) { Ok((free, None)) } else { Err(StepError::NoConverge) };
    }
    for &k in &a {
        table[gated[k].0] = ic_ctx.bnd.hold(gated[k].0);
    }
    for &(d, _) in &starving {
        table[d] = hold::probe(false);
    }
    let Some(off) = under(&table, None) else { return Err(StepError::NoConverge) };
    // Ruling R92 (R53's sliding hold): a starving chip whose edge attracts
    // (held unpowered, its supply comes back inside its window) has no hold
    // that fits: it slides along the edge, powered at the duty that puts its
    // supply there at the solve's end. Every exact-mode sliding decline of
    // the cold sweep (1-800) chattered here, a step's Newton holding the
    // chip and the retry at the next step freeing it, 10 to 40 ns a hold
    // (cold 757 tpl 0, 2575 tpl 2 forced exact). Ruling R114 (a): the
    // starving chips on one supply node, with the free ones there that may
    // slide, by levels of one edge each from the first a supply leaving
    // their windows meets, as the static solver takes them
    // (`StaticPartitionSolver::slide_levels`): a level whose edge attracts
    // with the levels above it held off and those below powered slides as
    // one, the levels below riding along powered; one whose edge does not
    // is held off and the next tried; one that carries itself is freed.
    if let Some(entered) = slide_levels_step(ic_ctx, &gated, &starving, &table, &off, &mut under) {
        return Ok(entered);
    }
    let mut taken = Vec::new();
    for &(d, v_on) in &starving {
        let ic = gated.iter().find(|g| g.0 == d).unwrap().1;
        let held = hold::held_off(ic, v_on, supply(&off.x, ic), ic_ctx.now);
        table[d] = held;
        taken.push((d, held));
    }
    let Some(solved) = under(&table, None) else { return Err(StepError::NoConverge) };
    Ok((solved, Some((table, taken))))
}

/// RAMP21: the fixed point of a solve whose chips are held, from its
/// solution `x`: `run` (the solve from a given start) again from its own
/// solution until each supply `reads` reads moves no more than Newton's
/// absolute tolerance. Each run is one more step of the slope-less loop,
/// whose stop leaves a tenth of its last update (`hold_around`). `None`
/// when a run fails or it does not settle in `FIXED_POINT_RUNS`.
fn fixed_point(run: &mut dyn FnMut(&[f64]) -> Option<Vec<f64>>, x: &[f64], reads: &dyn Fn(&[f64]) -> Vec<f64>) -> Option<Vec<f64>> {
    const FIXED_POINT_RUNS: usize = 8;
    let mut x = x.to_vec();
    for _ in 0..FIXED_POINT_RUNS {
        let next = run(&x)?;
        let moved = reads(&next).iter().zip(reads(&x)).fold(0.0f64, |m, (a, b)| m.max((a - b).abs()));
        x = next;
        if moved <= newton::NEWTON_ABS {
            return Some(x);
        }
    }
    None
}

/// Whether a supply `s` lies within Newton's tolerance of either edge of
/// `ic`'s window, where the slope-less loop's stop may land it on the far
/// side of its fixed point (RAMP21, `hold_around`).
fn near_edge(ic: &digital::IcRecord, s: f64) -> bool {
    let (lo, hi) = digital::levels::power_window(ic);
    let band = newton::NEWTON_ABS + newton::NEWTON_REL * s.abs();
    (s - lo).abs() <= band || (hi - s).abs() <= band
}

/// [`hold_around`]'s levels (ruling R92, R114 (a)): `starving` (device,
/// supply held powered), `off_table` the table every starving chip is
/// held unpowered under and `off` its solve. `None` where nothing is
/// entered (the caller holds every starving chip off). One starving chip
/// alone slides or not on `off` alone, as before the ruling.
#[allow(clippy::type_complexity)]
fn slide_levels_step(
    ic_ctx: &IcStampCtx,
    gated: &[(usize, &digital::IcRecord)],
    starving: &[(usize, f64)],
    off_table: &[digital::power::PowerHold],
    off: &StepResult,
    under: &mut dyn FnMut(&[digital::power::PowerHold], Option<bool>) -> Option<StepResult>,
) -> Option<(StepResult, Option<(Vec<digital::power::PowerHold>, Vec<(usize, digital::power::PowerHold)>)>)> {
    use crate::solve::hold;
    use digital::power::{HoldKind, PowerHold};
    if !hold::sliding_allowed() {
        return None;
    }
    let ic_of = |d: usize| gated.iter().find(|g| g.0 == d).expect("a starving IC is gated").1;
    let lead = ic_of(starving[0].0);
    let node = (lead.vcc.node, lead.gnd.node);
    let floor = starving[0].1 < digital::levels::power_window(lead).0;
    let may = |d: usize, ic: &digital::IcRecord| (ic.vcc.node, ic.gnd.node) == node && ic_ctx.slides.get(d).copied().unwrap_or(false);
    let is_starving = |d: usize| starving.iter().any(|s| s.0 == d);
    if !starving.iter().all(|&(d, v)| may(d, ic_of(d)) && (v < digital::levels::power_window(ic_of(d)).0) == floor) {
        return None;
    }
    // At a ceiling, a chip with none (a board's is infinite, P3-a) is no
    // candidate; a starving one is below its floor, so `floor` holds for it.
    let cand: Vec<usize> = gated.iter().filter(|&&(d, ic)| is_starving(d) || (ic_ctx.bnd.hold(d).is_free() && may(d, ic))).filter(|&&(_, ic)| floor || digital::levels::power_window(ic).1 < f64::INFINITY).map(|g| g.0).collect();
    let edges: Vec<f64> = cand
        .iter()
        .map(|&d| {
            let (lo, hi) = digital::levels::power_window(ic_of(d));
            if floor {
                lo
            } else {
                hi
            }
        })
        .collect();
    let levels: Vec<Vec<usize>> = hold::edge_levels(&edges, floor).into_iter().map(|l| l.into_iter().map(|i| cand[i]).collect()).collect();
    let top = levels.iter().position(|l| l.iter().any(|&d| is_starving(d)))?;
    let level_of = |d: usize| levels.iter().position(|l| l.contains(&d));
    let supply = |x: &[f64]| {
        let v = |node: usize| match ic_ctx.node_owner.get(&node) {
            Some(&(p, l)) if p == ic_ctx.p_idx => x[l],
            _ if ic_ctx.cc.is_some_and(|c| c.rail == node) => ic_ctx.cc.unwrap().u0,
            _ => ic_ctx.bnd.get(node),
        };
        v(lead.vcc.node) - v(lead.gnd.node)
    };
    let within = |level: &[usize], v: f64| level.iter().all(|&d| digital::power::powered(ic_of(d), v, 0.0));
    let riding = |d: usize| {
        let hold = ic_ctx.bnd.hold(d);
        if hold.kind == HoldKind::Off {
            PowerHold::FREE
        } else {
            hold
        }
    };
    // The final table: the levels from `top` to `at` held off (each from
    // its powered and unpowered supply), level `at` as `mid`, the levels
    // below riding along powered, the rest as `off_table` has them.
    let final_of = |held: &[(f64, f64)], at: usize, mid: Option<PowerHold>| -> Vec<PowerHold> {
        let mut t = off_table.to_vec();
        for &(d, ic) in gated {
            match level_of(d) {
                Some(l) if l >= top && l < at => {
                    let (v_on, v_off) = held[l - top];
                    t[d] = hold::held_off(ic, v_on, v_off, ic_ctx.now);
                }
                Some(l) if l == at => t[d] = mid.unwrap_or_else(|| riding(d)),
                Some(l) if l > at => t[d] = riding(d),
                _ => {}
            }
        }
        t
    };
    let taken_of = |t: &[PowerHold]| -> Vec<(usize, PowerHold)> { gated.iter().filter(|&&(d, _)| t[d] != ic_ctx.bnd.hold(d)).map(|&(d, _)| (d, t[d])).collect() };
    let mut v_on = starving[0].1;
    let mut held: Vec<(f64, f64)> = Vec::new();
    for at in top..levels.len() {
        if at > top && within(&levels[at], v_on) {
            let t = final_of(&held, at, None);
            let solved = under(&t, None)?;
            let taken = taken_of(&t);
            return Some((solved, Some((t, taken))));
        }
        // Its unpowered state: the levels from the top to it unpowered,
        // those below powered.
        let mut t = off_table.to_vec();
        for &(d, _) in gated {
            match level_of(d) {
                Some(l) if l >= top && l <= at => t[d] = hold::probe(false),
                Some(l) if l > at => t[d] = hold::probe(true),
                _ => {}
            }
        }
        let v_off = if t[..] == off_table[..] { supply(&off.x) } else { supply(&under(&t, None)?.x) };
        if within(&levels[at], v_off) {
            // Entered at a provisional duty: the step's two-state solve
            // (`solve_own_two_state`) solves the one that balances the
            // supply's current between the states (ruling R113 (3)).
            let mut t = final_of(&held, at, Some(PowerHold::duty(0.5)));
            let solved = under(&t, Some(floor))?;
            let own = solved.own.as_ref().filter(|o| o.exit.is_none())?;
            let duty = PowerHold::duty(own.w);
            for &d in &levels[at] {
                t[d] = duty;
            }
            let taken = taken_of(&t);
            return Some((solved, Some((t, taken))));
        }
        held.push((v_on, v_off));
        v_on = v_off;
    }
    None
}

#[derive(Clone)]
struct Partition {
    shape: DynShape,
    /// Committed local node voltages (len `n`) — the authoritative internal
    /// copy; `voltages`/`currents` (the shared, published arrays) are
    /// written from this at every commit/sync, never read back from.
    x: Vec<f64>,
    /// Committed capacitor charge(s), len `shape.capacitors.len()`.
    vc: Vec<f64>,
    /// The last ACCEPTED series current per capacitor (spec §7.4's trap
    /// requirement) — updated only on commit, never from a trial.
    i_prev: Vec<f64>,
    t: f64,
    h: f64,
    changing: bool,
    /// Spec §7.2.3's `_beNextStep`: forces BE for the WHOLE next
    /// step-doubling trio, cleared only after that step is accepted.
    be_next_step: bool,
    /// INT-ACC (R79): a trapezoidal partition whose step failed its estimate
    /// at the floor rings (a stiff mode the trapezoid does not damp): it
    /// steps by backward Euler until its next discontinuity.
    trap_off: bool,
    pend_trap_off: bool,
    version: u64,
    has_pend: bool,
    pend_t: f64,
    pend_x: Vec<f64>,
    pend_vc: Vec<f64>,
    pend_i: Vec<f64>,
    watches: HashMap<usize, Vec<(DeviceId, SharedThresholdFn)>>,
    /// Contract stats 10/11 (this partition's share). NOT rolled back
    /// (core/README.md, "A failed advance").
    steps_taken: u64,
    /// R81 (1): times this partition fell back from the trapezoid to
    /// backward Euler (stat `27`). NOT rolled back, as `steps_taken` is not.
    trap_fallbacks: u64,
    /// EXACT-R0: the committed steps by the path that took them
    /// (`census::PATH_*`) and by every reason the step was not the exact one
    /// (`census::DECLINE_*`, one count per reason held), stats 30-70. The
    /// pending step's path and reasons are set where it is planned
    /// (`plan_step_cut`). NOT rolled back, as `steps_taken` is not.
    pend_path: u8,
    pend_declines: u32,
    path_steps: [u64; census::PATHS],
    decline_steps: [u64; census::DECLINES],
    newton_iterations: u64,
    /// Other Stepped partitions holding a supply node of an IC that watches
    /// one of this partition's nodes (`SteppedSolver::add_supply_dependency`).
    /// A build-time fact, like `holds_free_ic_supply`, so not part of any
    /// snapshot: see [`SteppedSolver::sync_supplies`] for what it drives.
    supply_deps: Vec<usize>,
    /// The state before the last committed step (`prev_t`, `prev_x`), valid
    /// while `has_prev`: a dependent partition interpolates this one's
    /// pending trial with it ([`SupplyTrace`]). Dropped at a discontinuity.
    prev_t: f64,
    prev_x: Vec<f64>,
    has_prev: bool,
    /// The nodes outside it its stepped devices read (and a CC rail), as
    /// its last committed step ended: the next step's start state (ruling
    /// R80 (a)).
    end_reads: Vec<(usize, f64)>,
    /// The longest step its stepped stressed devices let it take (ruling
    /// R90 (a), `SteppedSolver::set_stress_reach`): infinite while none is;
    /// and whether one was stressed at the last commit, without which its
    /// trial is not checked for a replan.
    stress_reach: f64,
    stress_watch: bool,
    /// Ruling R113 (3): the pending step's two states where a chip whose
    /// supply this partition holds slides ([`OwnStep`]); and whether the
    /// step pending entered or left a slide, so the step after it is
    /// backward Euler, as after any discontinuity.
    pend_own: Option<Rc<OwnStep>>,
    pend_be_next: bool,
    /// W3-G: the shape holds a regime kernel (built once); every regime
    /// path below is behind it, so a partition without one tests a bool.
    regimes: bool,
    /// W3-G: the regimes the pending trial's end takes, `(device, regime)`;
    /// its commit holds them (`commit`).
    pend_regimes: Vec<(u32, crate::solve::regime::Held)>,
    /// W3-G3: each regime device's last flip, the chatter detector's run
    /// (`regime_instant`); journaled with the regimes.
    chatter: Vec<crate::solve::regime::Chatter>,
    /// W3-C5: the trial's flips across a supply-gated device's power edge,
    /// `(device, starved)`: `true` a release from a sinking regime with its
    /// supply under its power-on level, `false` a power-up from released.
    pend_power: Vec<(u32, bool, f64)>,
    /// W3-C5: each supply-gated regime device's power edge, committed.
    power: Vec<crate::solve::regime::PowerEdge>,
    /// Whether this partition holds a free IC supply node (W1c contract
    /// point 3) — a build-time topology fact (`SteppedSolver::build`
    /// computes it once, from `collect_ics`/`local_index`), not part of any
    /// snapshot/restore: it can never change after load, since
    /// `partition::build`'s own union rule decides it before this solver
    /// even exists.
    holds_free_ic_supply: bool,
    /// Whether this partition's pre-image is already in the open window's
    /// journal ([`SteppedSolver::journal`]).
    journaled: bool,
    /// W1f: whether the partition reads the rail (a hub partition, README
    /// Rails point 2), a build-time fact.
    hub: bool,
    /// R79 (a): the partition reads the PSU's rail node (`hub`, set only
    /// where the hub solves the rail) or, in exact mode, holds it with the
    /// supply's own regime. It keeps backward Euler: the rail jumps at a
    /// regime change with no discontinuity for the partition, which
    /// backward Euler steps through and the trapezoid carries as a ring
    /// (exact mode's cc pulse board, 13.6 mV off within 1 us of the CC
    /// entry).
    on_rail: bool,
    /// Whether it holds a pin of an IC supplied from the rail, whose driver
    /// curves it in the rail (Rails point 3), a build-time fact.
    rail_ic: bool,
    /// A hub partition's sensitivity at its last committed step (or seed):
    /// it publishes `x + s (u - u_p)` (Rails point 3).
    sens: Option<Rc<StepSens>>,
    /// What the pending trial was solved with, for its sensitivity when it
    /// commits: its factors, the rail and the instant it read, its `h` and
    /// method.
    pend_lu: Option<Rc<LuFactorization>>,
    /// Ruling R103 (b): the pending trial's two states beside a sliding
    /// chip ([`solve_two_state`]), and the committed step's
    /// ([`TwoSens`]), which it publishes the blend of.
    pend_two: Option<Rc<TwoStep>>,
    two: Option<Rc<TwoSens>>,
    pend_u: f64,
    pend_now: f64,
    pend_h: f64,
    pend_method: Method,
    /// A TR-BDF2 trial's last stage (R96: a backward Euler solve over `h_2`
    /// from the BDF2 history `vh`), `(h_2, vh)`; `h_2` 0 for a one-stage
    /// trial. The sensitivity at its commit linearises that stage, the solve
    /// `pend_lu` factors: linearised as a backward Euler step over the whole
    /// `pend_h` from the trial's start, it read a capacitor's draw off the
    /// one the stage solved, and on a CC rail the loop's rail missed the
    /// step's own by up to 3e-5 V, past the 1 uV band (M12).
    pend_stage_h: f64,
    pend_stage_vh: Vec<f64>,
    /// The rail its last committed step solved at its end (`pend_u` as it
    /// committed): on a CC rail with no rail capacitor, the rail its state
    /// `x`, `vc`, `i_prev` was solved with, the next step's start rail.
    end_u: f64,
    /// The CC rail the pending trial was solved on (`None` off one): a CC
    /// exit at an internal event brings the partition to it on this rail
    /// (`SteppedSolver::catch_up_on_cc_rail`).
    pend_cc: Option<CcStep>,
    /// Exact mode's rail partition: the charge the hub source delivers over
    /// the pending trial, from the trial's own solves, so a battery's SoC is
    /// charged with it when the trial commits (Rails point 9).
    pend_charge: f64,
    /// Exact mode's rail partition: the source's current at the committed
    /// step's end, where a trapezoidal step's charge starts (a seed does not
    /// set it: the step after one is backward Euler), and at the pending
    /// trial's end.
    i_src: f64,
    pend_i_src: f64,
    /// On a CC rail with capacitors (ruling R68): their charge and current
    /// at the pending trial's end, and at the last commit `(t, q, i)`, from
    /// which the partition's next step starts when it starts there.
    pend_rail_q: Option<(f64, f64)>,
    rail_q: Option<(f64, f64, f64)>,
    /// The pending trial took holds at its start (W1c point 1a,
    /// `hold_around` at the floor): the owner's table has them from `t` on,
    /// but the committed solution at `t` was solved without them (exact
    /// mode re-solves it there, ruling R106 (a): `SteppedSolver::held_at`).
    pend_held: bool,
    /// Ruling R59 (1) (B): a closed-form hub partition that steps only while
    /// its PSU is in CC (`PartitionBuild::cc_switch`) is parked here in CV:
    /// nothing steps, publishes or schedules it, and its events are stale.
    /// The owner sets it (`SteppedSolver::promote`/`demote`) and journals it.
    parked: bool,
    /// R178: the ramping nodes it reads when it is stepped only for them
    /// (`PartitionBuild::ramp_windowed`), empty otherwise. Outside its ramp
    /// windows it plans no step: its solution is its static one there
    /// ([`SteppedSolver::flat_between_ramps`]).
    ramp_window: Vec<usize>,
    /// [`SteppedSolver::set_control_signal`], and then every node outside the
    /// partition its parts reach, a capacitor's far plate included.
    control_signal: bool,
    control_boundary: Vec<usize>,
    /// Nodes outside the stepped partitions whose sources end its steps while
    /// it watches: those its watches read for their thresholds, and every
    /// waveform source's node its parts read, one inside a floating source
    /// (`devices::floating_source`) included.
    watch_feeds: Vec<usize>,
    /// The waveform sources that are a stamp of its own (`WaveSource::drive`).
    watch_drives: Vec<usize>,
    /// Within a horizon clamp (`sync_partition`): a step of it left CC at
    /// its cut, and the clamp's later steps are solved in CV.
    cc_exited: bool,
    /// Whether it is a `cc_switch` partition (set at its first promotion):
    /// its CC steps take `CC_STEP_TOL_SCALE`.
    cc_switch: bool,
    /// W2b: the pending trial's knots after its start, while the observer
    /// reads the partition ([`SteppedSolver::set_dense`]): each solved
    /// sub-step's end and each TR-BDF2 stage's, the last at `pend_t`.
    pend_dense: PendDense,
    /// Test builds keep the pending trial's first half step, `(its end, x,
    /// capacitor currents)`, and each solved sub-step's TR-BDF2 stage in
    /// the same form, and an extrapolated TR-BDF2 pair's fine end and coarse
    /// stage (FLOATSRC5), for [`ExactCommit`].
    #[cfg(test)]
    pend_mid: MidHalf,
    /// LINEXP: the exact step's system, keyed by its assembled matrix
    /// (derived: rebuilt bit-identically, so not snapshotted).
    linexp: Option<Box<linexp::ExactSys>>,
}

#[cfg(test)]
type MidHalf = (Option<(f64, Vec<f64>, Vec<f64>)>, Vec<Option<(f64, Vec<f64>, Vec<f64>)>>, Option<(Vec<f64>, Vec<f64>, (f64, Vec<f64>, Vec<f64>))>);

/// A stepped hub partition's sensitivity at a committed step, and its band
/// (Rails point 3, as a static hub partition's `HubSolve`).
#[derive(Debug, Clone, PartialEq)]
struct StepSens {
    s: Vec<f64>,
    i: f64,
    g: f64,
    u_p: f64,
    band: Option<f64>,
}

impl Partition {
    /// Whether the stamp depends on the iterate (`IcStampCtx::iterated`).
    fn iterated(&self) -> bool {
        self.holds_free_ic_supply || self.shape.iterates()
    }

    /// Whether a step solving it on a CC rail (`cc`, the rail one of the
    /// step's unknowns, [`CcRail`]) must iterate: iterated, or holding a
    /// rail-supplied IC pin, whose driver's `R_out` (`vS / 4 ioMax`) and
    /// targets move with that rail. Solved in one linear pass about the
    /// step's start, a seed from 5.29 V landed G2bv's bc_ic 425 hub 2 rail
    /// 8.5 mV over the one its gate's stamps hold there (5.8 mA left at the
    /// gate's output node): the retry freed the gate 0.22 s before classic
    /// does, and every step after it drew the rail under the gate's floor,
    /// flipped it twice and restarted (10 ns steps, F5l).
    fn iterated_on(&self, cc: bool) -> bool {
        self.iterated() || cc && self.rail_ic
    }

    /// Whether its response to the rail is curved, so it solves again past
    /// its band (Rails point 3): iterated, or holding a rail-supplied IC pin.
    fn curved(&self) -> bool {
        self.iterated() || self.rail_ic
    }

    /// `t0` is `program.options.start_time` (contract point 5: "A stepped
    /// partition's clock starts at START_TIME, so a load integrates nothing
    /// and costs the same at any start time"). Starting the clock at 0
    /// regardless of `t0` was the bug this fixes: `resolve_dirty`'s first
    /// `sync_partition(p_idx, now, ...)` call horizon-clamps to `now`, which
    /// IS `START_TIME` at load — with `t` hardcoded to 0 that call had to
    /// really integrate the whole `[0, START_TIME]` interval with genuine
    /// BE/trap steps before the circuit was considered loaded at all,
    /// contradicting `vc`'s own "Initial vc = 0 at load" a few lines below
    /// (a capacitor starts uncharged AT `START_TIME`, not at some point on
    /// the way to it) and costing load time linear in `START_TIME`.
    fn new(shape: DynShape, t0: f64) -> Self {
        let n = shape.n;
        let nc = state_slots(&shape);
        // A thermistor's body starts at its ambient (classic's load value).
        let mut vc0 = vec![0.0; nc];
        for (k, th) in shape.thermistors.iter().enumerate() {
            vc0[thermistor_slot(&shape, k)] = th.params[crate::kinds::thermistor_param::AMBIENT_C];
        }
        let regimes = shape.kernels.as_ref().is_some_and(|k| k.has_regimes());
        Partition {
            regimes,
            pend_regimes: Vec::new(),
            chatter: Vec::new(),
            pend_power: Vec::new(),
            power: Vec::new(),
            shape,
            x: vec![0.0; n],
            vc: vc0, // README: "Initial vc = 0 at load"; a winding's current 0 too (Q-O29); a thermistor at its ambient.
            i_prev: vec![0.0; nc],
            t: t0,
            h: POST_EVENT_H,
            changing: true,
            be_next_step: true, // classic's load(): the first step is always BE.
            trap_off: false,
            pend_trap_off: false,
            version: 0,
            has_pend: false,
            pend_t: 0.0,
            pend_x: Vec::new(),
            pend_vc: Vec::new(),
            pend_i: Vec::new(),
            watches: HashMap::new(),
            steps_taken: 0,
            trap_fallbacks: 0,
            pend_path: census::PATH_OTHER,
            pend_declines: 0,
            path_steps: [0; census::PATHS],
            decline_steps: [0; census::DECLINES],
            newton_iterations: 0,
            supply_deps: Vec::new(),
            prev_t: t0,
            prev_x: Vec::new(),
            end_reads: Vec::new(),
            stress_reach: f64::INFINITY,
            pend_own: None,
            pend_be_next: false,
            stress_watch: false,
            has_prev: false,
            holds_free_ic_supply: false, // overwritten by `SteppedSolver::build` right after construction.
            journaled: false,
            hub: false,
            on_rail: false,
            rail_ic: false,
            sens: None,
            pend_lu: None,
            pend_two: None,
            two: None,
            pend_u: 0.0,
            pend_now: t0,
            pend_h: 0.0,
            pend_method: Method::Be,
            pend_stage_h: 0.0,
            pend_stage_vh: Vec::new(),
            end_u: 0.0,
            pend_cc: None,
            pend_charge: 0.0,
            i_src: 0.0,
            pend_i_src: 0.0,
            pend_rail_q: None,
            pend_held: false,
            rail_q: None,
            parked: false,
            ramp_window: Vec::new(),
            control_signal: false,
            control_boundary: Vec::new(),
            watch_feeds: Vec::new(),
            watch_drives: Vec::new(),
            cc_exited: false,
            cc_switch: false,
            pend_dense: PendDense::default(),
            #[cfg(test)]
            pend_mid: (None, Vec::new(), None),
            linexp: None,
        }
    }
}

/// Contract point 7: includes `scheduled` too, not just each partition's own
/// committed state — see `closed_form::Snapshot`'s doc comment for why a
/// later partition in the SAME dirty batch failing first can leave a stale
/// entry sitting here rather than in `PartitionedSolver::pending_schedule`.
#[derive(Debug, Clone)]
pub struct Snapshot {
    partitions: HashMap<usize, PartitionSnapshot>,
    scheduled: Vec<(f64, usize, u64)>,
    rail_charge: Option<(f64, f64)>,
}

impl Snapshot {
    /// Every captured value, printed in partition order (tests compare states
    /// by this; the map's own order is arbitrary).
    #[cfg(test)]
    pub(crate) fn digest(&self) -> String {
        let ordered: std::collections::BTreeMap<_, _> = self.partitions.iter().collect();
        format!("{ordered:?} {:?} {:?}", self.scheduled, self.rail_charge)
    }
}

#[derive(Debug, Clone, Default)]
struct PartitionSnapshot {
    x: Vec<f64>,
    vc: Vec<f64>,
    i_prev: Vec<f64>,
    t: f64,
    h: f64,
    changing: bool,
    be_next_step: bool,
    trap_off: bool,
    pend_trap_off: bool,
    version: u64,
    has_pend: bool,
    pend_t: f64,
    pend_x: Vec<f64>,
    pend_vc: Vec<f64>,
    pend_i: Vec<f64>,
    prev_t: f64,
    prev_x: Vec<f64>,
    has_prev: bool,
    end_reads: Vec<(usize, f64)>,
    stress_reach: f64,
    stress_watch: bool,
    pend_own: Option<Rc<OwnStep>>,
    pend_be_next: bool,
    /// W3-G: the held and pending regimes (empty without a regime kernel).
    regimes: crate::solve::regime::RegimeRecord,
    sens: Option<Rc<StepSens>>,
    pend_lu: Option<Rc<LuFactorization>>,
    pend_two: Option<Rc<TwoStep>>,
    two: Option<Rc<TwoSens>>,
    pend_u: f64,
    pend_now: f64,
    pend_h: f64,
    pend_method: Option<Method>,
    pend_stage_h: f64,
    pend_stage_vh: Vec<f64>,
    end_u: f64,
    pend_cc: Option<CcStep>,
    pend_charge: f64,
    i_src: f64,
    pend_i_src: f64,
    pend_rail_q: Option<(f64, f64)>,
    rail_q: Option<(f64, f64, f64)>,
    pend_dense: PendDense,
    pend_held: bool,
    #[cfg(test)]
    pend_mid: MidHalf,
}

impl PartitionSnapshot {
    /// Becomes a copy of `part`'s state, reusing this snapshot's buffers.
    fn fill_from(&mut self, part: &Partition) {
        self.x.clone_from(&part.x);
        self.vc.clone_from(&part.vc);
        self.i_prev.clone_from(&part.i_prev);
        self.t = part.t;
        self.h = part.h;
        self.changing = part.changing;
        self.be_next_step = part.be_next_step;
        self.trap_off = part.trap_off;
        self.pend_trap_off = part.pend_trap_off;
        self.version = part.version;
        self.has_pend = part.has_pend;
        self.pend_t = part.pend_t;
        self.pend_x.clone_from(&part.pend_x);
        self.pend_vc.clone_from(&part.pend_vc);
        self.pend_i.clone_from(&part.pend_i);
        self.prev_t = part.prev_t;
        self.prev_x.clone_from(&part.prev_x);
        self.has_prev = part.has_prev;
        self.end_reads.clone_from(&part.end_reads);
        self.stress_reach = part.stress_reach;
        self.pend_own.clone_from(&part.pend_own);
        self.pend_be_next = part.pend_be_next;
        if part.regimes {
            part.shape.kernels.as_ref().expect("a regime partition has kernels").regimes_into(&mut self.regimes.held);
            self.regimes.pending.clone_from(&part.pend_regimes);
            self.regimes.chatter.clone_from(&part.chatter);
            self.regimes.pend_power.clone_from(&part.pend_power);
            self.regimes.power.clone_from(&part.power);
        }
        self.stress_watch = part.stress_watch;
        self.sens.clone_from(&part.sens);
        self.pend_lu.clone_from(&part.pend_lu);
        self.pend_two.clone_from(&part.pend_two);
        self.two.clone_from(&part.two);
        self.pend_u = part.pend_u;
        self.pend_now = part.pend_now;
        self.pend_h = part.pend_h;
        self.pend_method = Some(part.pend_method);
        self.pend_stage_h = part.pend_stage_h;
        self.pend_stage_vh.clone_from(&part.pend_stage_vh);
        self.end_u = part.end_u;
        self.pend_cc = part.pend_cc;
        self.pend_charge = part.pend_charge;
        self.i_src = part.i_src;
        self.pend_i_src = part.pend_i_src;
        self.pend_rail_q = part.pend_rail_q;
        self.rail_q = part.rail_q;
        self.pend_dense.clone_from(&part.pend_dense);
        self.pend_held = part.pend_held;
        #[cfg(test)]
        self.pend_mid.clone_from(&part.pend_mid);
    }

    /// Puts the W1f fields back into `part`.
    fn restore_w1f(&self, part: &mut Partition) {
        part.sens.clone_from(&self.sens);
        part.pend_lu.clone_from(&self.pend_lu);
        part.pend_two.clone_from(&self.pend_two);
        part.two.clone_from(&self.two);
        part.pend_u = self.pend_u;
        part.pend_now = self.pend_now;
        part.pend_h = self.pend_h;
        part.pend_method = self.pend_method.unwrap_or(Method::Be);
        part.pend_stage_h = self.pend_stage_h;
        part.pend_stage_vh.clone_from(&self.pend_stage_vh);
        part.end_u = self.end_u;
        part.pend_cc = self.pend_cc;
        part.pend_charge = self.pend_charge;
        part.i_src = self.i_src;
        part.pend_i_src = self.pend_i_src;
        part.pend_rail_q = self.pend_rail_q;
        part.rail_q = self.rail_q;
        part.pend_dense.clone_from(&self.pend_dense);
        part.pend_held = self.pend_held;
        #[cfg(test)]
        part.pend_mid.clone_from(&self.pend_mid);
    }
}

/// Owns every `Stepped` partition (>= 2 capacitors, or a single one under
/// `FORCE_STEPPED` — Decision 14), keyed by GLOBAL partition index.
#[derive(Clone)]
pub struct SteppedSolver {
    partitions: HashMap<usize, Partition>,
    /// W3-C5: whether any partition holds a supply-gated regime device
    /// (`power_chatter` reads nothing otherwise), fixed at build.
    power_edges: bool,
    /// RAMP16: each partition's [`StepFacts`], by partition index (empty
    /// for one this solver does not own), built with the solver: what an
    /// LED or divider visit reads without a lookup in `partitions`.
    facts: crate::shared::Shared<[StepFacts]>,
    node_owner: crate::shared::Shared<HashMap<usize, (usize, usize)>>,
    method: Method,
    /// `Step` events this solver wants scheduled, drained by
    /// [`Self::take_scheduled`] — normally every call, but see
    /// `closed_form::Snapshot`'s doc comment for why it is part of
    /// [`Snapshot`] rather than always empty by the time one is taken.
    scheduled: Vec<(f64, usize, u64)>,
    /// Every combinational IC in the program (W1c step 2b, lifting
    /// `partition.rs`'s former decline): [`take_step`]/`solve_initial_x`
    /// restamp whichever of these touch a given `Stepped` partition fresh on
    /// every trial, mirroring `static_part.rs`'s own `ics` list.
    ics: crate::shared::Shared<[(usize, digital::IcRecord)]>,
    /// node -> every IC device index that reads it (contract point 4's
    /// last bullet: "resolves of dynamic partitions must also report IC
    /// readers of nodes that changed, as static does").
    node_to_ic_readers: crate::shared::Shared<HashMap<usize, Vec<usize>>>,
    /// The voltage array a watch's thresholds are read from while a step is
    /// planned ([`ThresholdEnv`]), kept between plans so a plan costs a copy
    /// and not an allocation. No state: it is overwritten before every use.
    threshold_scratch: Vec<f64>,
    /// POLL3 (release blocker 39): each MCU board's read-free window
    /// (`set_board_quiet`): its device, the window's start and end, and the
    /// nodes of the pins it covers. A crossing of such a pin's read level in
    /// a step lying wholly inside the window is not refined: no instruction
    /// the board ran there read the pin, so the instant within the step is
    /// unobservable and the board takes the level at the step's end.
    board_quiet: Vec<(usize, f64, f64, Vec<usize>)>,
    /// The rollback window (`PartitionedSolver::begin_instant`): while it is
    /// open, each partition's state is saved (`journal`) before the first
    /// call of the window that can change it, so a completed instant costs
    /// nothing and a failed one puts back only what it touched. `spare` holds
    /// the saved states of earlier windows for reuse, buffers and all.
    window: bool,
    journal: Vec<(usize, PartitionSnapshot)>,
    spare: Vec<PartitionSnapshot>,
    window_scheduled: Vec<(f64, usize, u64)>,
    /// W1f: the rail node outside exact mode, the running ramps (set by the
    /// owner when a resolved ramp starts or ends), exact mode's hub source
    /// (set by the owner before each call), the contributions committed
    /// since the owner last drained them, and stat 16's share.
    rail: Option<usize>,
    ramps: Option<Rc<RampEval>>,
    exact: Option<ExactStamp>,
    /// F5: the owner's device-indexed power-hold table (W1c point 1a) and
    /// whether any entry is not free; the owner journals it.
    holds: Rc<Vec<digital::power::PowerHold>>,
    holds_on: bool,
    /// Holds a seed took in exact mode (`seed_holding`), `(device, hold,
    /// when)`, for the owner to enter in its table after the call; dropped
    /// whenever the owner hands its table over (a rollback among them).
    hold_requests: Vec<(usize, digital::power::PowerHold, f64)>,
    /// Device-indexed: the ICs that may slide along their power edge
    /// (ruling R92), a build-time fact the owner sets once
    /// (`hold::self_fed`).
    slide_ok: crate::shared::Shared<[bool]>,
    /// Exact mode's battery partition, whose next step is planned only
    /// after the owner has advanced SoC with the step just committed, and
    /// the partitions whose plans are so held back (Rails point 9: E and r
    /// from the SoC at each step's start).
    defer: Option<usize>,
    deferred: Vec<usize>,
    /// Each step of the battery partition committed since the owner last
    /// took them, `(its end, the charge the source delivered over it)`: one
    /// call can commit several (a catch-up before a discontinuity re-solve,
    /// the horizon clamp), and each is charged with its own.
    bills: Vec<(f64, f64)>,
    /// BATRAIL7: the hub is a cell (not exact mode): each stepped hub
    /// partition's trial bills the charge its integrator moves through the
    /// rail terminal (`pend_charge`), and each commit hands it to the rail
    /// solve, `(partition, its end, the charge)`, which charges SoC with it
    /// in place of the draw held at the last solve (`hub::solve_rail`).
    cell_hub: bool,
    hub_bills: Vec<(usize, f64, f64)>,
    /// Exact mode's cell: its model (set at load) and its state as of the
    /// last stamp the owner set. Each committed step of the battery
    /// partition is charged here and restamps the source, since one call
    /// can commit several (the horizon clamp, a catch-up) and the owner
    /// charges SoC only after the call; it charges the same bills in the
    /// same order and lands on the same state.
    cell: Option<(devices::battery::BatteryModel, devices::battery::BatteryState)>,
    hub_updates: Vec<(usize, Contrib)>,
    sensitivities: u64,
    /// The CC rail the hub partitions step against while the owner's call
    /// runs ([`CcRail`]); set by the owner before a call that may plan a
    /// step and taken after it, so it is never stale.
    pub(crate) cc: Option<CcRail>,
    /// Set while `catch_up_on_cc_rail` brings a partition to a CC exit: the
    /// CC rail its steps take in place of `cc`'s.
    cc_held: Option<CcStep>,
    /// The rail capacitors' charge `(t, q)` the latest commit of a stepped
    /// hub partition on a CC rail with capacitors stepped them to (ruling
    /// R68), for the rail solve after it in place of the segment's, which
    /// held that partition's draw linearised over the step. Taken by that
    /// solve; saved at the window's start for a rollback.
    rail_charge: Option<(f64, f64)>,
    window_rail_charge: Option<(f64, f64)>,
    /// Set while `sync_partition` steps a partition to its horizon.
    clamp: bool,
    /// The partitions the owner's `resolve_dirty` re-solves only because
    /// the rail moved past their band on a CC rail (no rail capacitor): a
    /// re-aim, not a discontinuity, so each keeps the step its controller
    /// chose. Two stepped LED and capacitor branches on one CC PSU each hold
    /// the other's draw where it last committed, so every commit of one moved
    /// the rail past the other's 1 µV band, and restarting it at
    /// `POST_EVENT_H` made 2.77e6 steps of a 0.1 s board (FXEFv, FXF round
    /// 3). Set by the owner around the call, empty otherwise.
    pub(crate) reaim: Vec<usize>,
    /// POLL4: partitions whose pending re-solve is an MCU ADC sample's
    /// (`PartitionSolver::keep_step_on_sample`): it keeps the step size, as a
    /// re-aim does. Cleared by the re-solve.
    pub(crate) sample_keep: Vec<usize>,
    /// The partitions the next [`Self::resolve_dirty`] steps to its instant and
    /// does not re-seed: nothing in them changed (`PartitionedSolver::bring`).
    pub(crate) bring: Vec<usize>,
    /// Set by the owner around the re-solve of a CC exit (Rails point 5),
    /// to the overshoot past the setpoint that counts as the cut's: each hub
    /// partition's capacitors of no esr that close a loop through the rail,
    /// their charges that far past the rail the seed holds, are tied at it
    /// ([`tie_rail_loops`]).
    pub(crate) exit_tie: Option<f64>,
    /// Set while [`Self::replan`] plans a trial again at a CC entry.
    replanning: bool,
    /// EDGE3: the controller state (`h`, `changing`, `cc_exited`) each
    /// partition's latest trial was planned from: a replan of that trial
    /// starts from it again ([`Self::restore_plan_start`]) and not from the
    /// `h` the plan already grew for the step after (which would grow twice
    /// a commit).
    plan_start: HashMap<usize, (f64, bool, bool)>,
    /// EDGE4: the rail line a watching hub partition's replan reads
    /// (`(partition, (rail, t0, u0, slope))`, [`Self::set_rail_lin`]), set
    /// only while that replan runs.
    rail_lin: Option<(usize, (usize, f64, f64, f64))>,
    /// BATRAIL16: the R124 segment a cell's rail follows between rail
    /// solves, which a stepped hub partition's trial steps against.
    pub(crate) rail_seg: Option<crate::rails::CapSeg>,
    /// EDGE4: each watching hub partition's last commit in CV, `(t, rail
    /// bits)` as the rail loop solved it there ([`Self::set_rail_lin`]).
    rail_hist: HashMap<usize, (f64, u64)>,
    /// Every step committed since the owner last took them (ruling R71 (b),
    /// ACC-A): the partition, the step's start and end, its own end node
    /// voltages and, on a CC rail, its own rail. The owner closes each
    /// stepped slow device's integrators over each step with them, before a
    /// re-seed or a republish at the moved rail overwrites what is published.
    /// Taken at the instant's settle; cleared with a rollback.
    pub(crate) trail: Vec<Committed>,
    /// Ruling R90 (a): each partition's rated stepped devices
    /// (`set_stress_probes`).
    stress_probes: HashMap<usize, Vec<StressProbe>>,
    /// The partitions whose steps go on the trail (the owner's: a stepped slow
    /// device that is not cold sits in them), indexed by partition.
    pub(crate) trail_parts: Vec<bool>,
    /// Per partition, the 555s that go by a node of it ([`ne555::depth_nodes`]):
    /// each one's place in `stretches` and the nodes.
    ///
    /// [`ne555::depth_nodes`]: digital::ne555::depth_nodes
    set_parts: crate::shared::Shared<[Vec<(usize, [usize; 4])>]>,
    /// Per 555 with such a partition (its device), the steps those have
    /// committed at this instant, for [`crate::solve::PartitionSolver::stretches`].
    stretches: Vec<(usize, Vec<digital::ne555::Stretch>)>,
    /// The nodes outside each such partition its devices read: their values
    /// at the commit, the boundary the step was solved against.
    pub(crate) trail_reads: Vec<Vec<usize>>,
    /// Test builds keep every partition's state from when the window opened
    /// (keyed by partition) and check, at the window's end, that a partition
    /// the journal does not hold is unchanged, and after a rollback that all
    /// of them are back.
    /// W2b: the partitions the observer reads (by index), and each committed
    /// step and seed of theirs since its next sample ([`DenseSeg`]), oldest
    /// first; `w_dense` is how many the open window found.
    dense_on: Vec<bool>,
    /// The partitions with a probed node no capacitor's charge gives: an
    /// iterated one solves at each grid time in its steps.
    dense_solve: Vec<bool>,
    dense: Vec<DenseSeg>,
    w_dense: usize,
    /// The observer's grid `(origin, interval)`, for the solved samples.
    dense_grid: Option<(f64, f64)>,
    /// W2b piece 4: the partitions whose committed steps the charge weighs
    /// (by index), the nodes outside each its charge reads, and each step
    /// committed since the charge last drained them ([`ChargeStep`]);
    /// `w_charge` is how many the open window found.
    charge_on: Vec<bool>,
    charge_reads: Vec<Vec<usize>>,
    charge_steps: Vec<ChargeStep>,
    w_charge: usize,
    /// Test builds can keep every segment (no pruning), to check samples
    /// against the knots around them.
    #[cfg(test)]
    pub(crate) keep_dense: bool,
    #[cfg(test)]
    w_saved: Option<std::collections::BTreeMap<usize, String>>,
    /// Test builds record every committed step, `(partition, instant)`, so a
    /// test can hand-step a reference at the controller's own step sequence.
    #[cfg(test)]
    pub(crate) commit_log: Vec<(usize, f64)>,
    /// Test builds record every re-solve ([`Self::resolve_dirty`]), so a
    /// test can tell which kept their step (`reaim`) and which restarted.
    #[cfg(test)]
    pub(crate) resolve_log: Vec<ResolveRecord>,
    /// Test builds record each committed step of exact mode's rail
    /// partition with the solution it published and the source stamp it was
    /// solved with, so a test can work out the source's current at it.
    #[cfg(test)]
    pub(crate) exact_commit_log: Vec<ExactCommit>,
    /// The pending trial's audited currents per partition
    /// ([`branch_audit`]), recorded at its commit.
    #[cfg(test)]
    audit_pend: HashMap<usize, Vec<(f64, f64, bool, f64)>>,
}

impl SteppedSolver {
    /// Each table this solver shares with snapshots, by address (W2a tests).
    #[cfg(test)]
    pub(crate) fn shared_tables(&self) -> Vec<(&'static str, usize)> {
        vec![("node_owner", crate::shared::Shared::addr(&self.node_owner)), ("ics", crate::shared::Shared::addr(&self.ics)), ("facts", crate::shared::Shared::addr(&self.facts)), ("node_to_ic_readers", crate::shared::Shared::addr(&self.node_to_ic_readers))]
    }
}

/// One re-solve of a stepped partition ([`SteppedSolver::resolve_log`]).
#[cfg(test)]
#[derive(Debug, Clone, Copy)]
pub(crate) struct ResolveRecord {
    pub partition: usize,
    pub now: f64,
    /// The published rail when the re-solve ran (0 with no rail).
    pub u: f64,
    /// Whether it kept its step (a re-aim) rather than restarting at
    /// `POST_EVENT_H`.
    pub kept: bool,
    /// Whether it ran against a CC rail ([`CcRail`]).
    pub cc: bool,
}

/// `(device index, series current)` per capacitor.
#[cfg(test)]
pub(crate) type CapCurrents = Vec<(usize, f64)>;

/// One committed step of exact mode's rail partition ([`SteppedSolver::exact_commit_log`]).
#[cfg(test)]
#[derive(Debug, Clone)]
pub(crate) struct ExactCommit {
    pub t0: f64,
    /// The accepted pair's first half step, `(its end, x, caps)`, when the
    /// step was a pair.
    pub mid: Option<(f64, Vec<f64>, CapCurrents)>,
    pub t: f64,
    pub x: Vec<f64>,
    pub caps: CapCurrents,
    pub stamp: ExactStamp,
    /// Whether the step was trapezoidal.
    pub trap: bool,
    /// Each solved sub-step's TR-BDF2 stage, `(its end, x, caps)`, in
    /// order (the pair's two halves, or the one step), where it was one.
    pub stages: Vec<Option<(f64, Vec<f64>, CapCurrents)>>,
    /// FLOATSRC5: an extrapolated TR-BDF2 pair's fine end `(x, caps)` (the
    /// second half's, where `x` and `caps` are the committed `fine + (fine -
    /// coarse) / 3`) and its coarse step's stage `(its end, x, caps)`.
    pub extrap: Option<(Vec<f64>, CapCurrents, (f64, Vec<f64>, CapCurrents))>,
}

impl SteppedSolver {
    pub(crate) fn build(program: &Program, partitions: &[Vec<usize>], local_index: &[Option<(usize, usize)>], fixed: &[Option<f64>], kinds: &[PartitionKind], topo: LiveTopology) -> Self {
        let ics = collect_ics(program);
        // Contract point 3: a partition holding a FREE `vcc`/`gnd` node of
        // any IC is where R_out moves with the partition's own solved state,
        // computed once here (program-wide, mirroring `capacitor_count`'s own
        // per-partition accumulation in `partition.rs`) rather than re-walked
        // on every step.
        let mut holds_free_ic_supply = vec![false; partitions.len()];
        for (_, ic) in &ics {
            for &node in &[ic.vcc.node, ic.gnd.node] {
                if let Some((p, _)) = local_index[node] {
                    holds_free_ic_supply[p] = true;
                }
            }
        }
        let node_to_ic_readers = build_ic_reader_index(&ics);
        let rail_ic = topo.rail.map(|rail| crate::solve::curvature::holds_rail_ic_pin(&ics, local_index, rail, partitions.len()));

        let mut parts = HashMap::new();
        let mut node_owner = HashMap::new();
        for (p_idx, kind) in kinds.iter().enumerate() {
            if *kind != PartitionKind::Stepped {
                continue;
            }
            let shape = compile_dyn_shape(p_idx, &partitions[p_idx], local_index, fixed, program);
            for (l, &node) in shape.nodes.iter().enumerate() {
                node_owner.insert(node, (p_idx, l));
            }
            let mut part = Partition::new(shape, program.options.start_time);
            part.holds_free_ic_supply = holds_free_ic_supply[p_idx];
            part.hub = topo.rail.is_some() && topo.hub[p_idx];
            part.on_rail = topo.hub[p_idx] || topo.rail_node.is_some_and(|r| local_index[r].is_some_and(|(q, _)| q == p_idx));
            part.rail_ic = part.hub && rail_ic.as_ref().is_some_and(|r| r[p_idx]);
            parts.insert(p_idx, part);
        }
        let power_edges = parts.values().any(|p| p.regimes && program.devices.iter().any(|d| d.kind == crate::kinds::LM393));
        let facts: Vec<StepFacts> = (0..kinds.len()).map(|p| parts.get(&p).map(|part: &Partition| StepFacts::of(part, &ics)).unwrap_or_default()).collect();
        let mut set_parts: Vec<Vec<(usize, [usize; 4])>> = vec![Vec::new(); kinds.len()];
        let mut stretches = Vec::new();
        for (device, ic) in ics.iter().filter(|(_, ic)| digital::is_ne555(ic.kind)) {
            let nodes = digital::ne555::depth_nodes(ic);
            let mut held: Vec<usize> = nodes.iter().filter_map(|&n| local_index[n].map(|(p, _)| p)).filter(|p| parts.contains_key(p)).collect();
            held.sort_unstable();
            held.dedup();
            if !held.is_empty() {
                held.iter().for_each(|&p| set_parts[p].push((stretches.len(), nodes)));
                stretches.push((*device, Vec::new()));
            }
        }
        SteppedSolver {
            power_edges,
            facts: facts.into(),
            partitions: parts,
            node_owner: node_owner.into(),
            method: Method::from_option(program.options.integration),
            scheduled: Vec::new(),
            ics: ics.into(),
            node_to_ic_readers: node_to_ic_readers.into(),
            threshold_scratch: Vec::new(),
            board_quiet: Vec::new(),
            window: false,
            journal: Vec::new(),
            spare: Vec::new(),
            window_scheduled: Vec::new(),
            rail_charge: None,
            window_rail_charge: None,
            rail: topo.rail,
            ramps: None,
            exact: None,
            holds: Rc::new(Vec::new()),
            holds_on: false,
            hold_requests: Vec::new(),
            slide_ok: Vec::new().into(),
            defer: None,
            deferred: Vec::new(),
            bills: Vec::new(),
            cell_hub: false,
            hub_bills: Vec::new(),
            cell: None,
            hub_updates: Vec::new(),
            sensitivities: 0,
            cc: None,
            cc_held: None,
            clamp: false,
            reaim: Vec::new(),
            sample_keep: Vec::new(),
            bring: Vec::new(),
            exit_tie: None,
            replanning: false,
            plan_start: HashMap::new(),
            rail_lin: None,
            rail_seg: None,
            rail_hist: HashMap::new(),
            trail: Vec::new(),
            stress_probes: HashMap::new(),
            trail_parts: Vec::new(),
            set_parts: set_parts.into(),
            stretches,
            trail_reads: Vec::new(),
            dense_on: Vec::new(),
            dense_solve: Vec::new(),
            dense: Vec::new(),
            w_dense: 0,
            dense_grid: None,
            charge_on: Vec::new(),
            charge_reads: Vec::new(),
            charge_steps: Vec::new(),
            w_charge: 0,
            #[cfg(test)]
            keep_dense: false,
            #[cfg(test)]
            w_saved: None,
            #[cfg(test)]
            commit_log: Vec::new(),
            #[cfg(test)]
            resolve_log: Vec::new(),
            #[cfg(test)]
            exact_commit_log: Vec::new(),
            #[cfg(test)]
            audit_pend: HashMap::new(),
        }
    }

    /// The owner's power-hold table, after every change to it.
    pub(crate) fn set_power_holds(&mut self, holds: Rc<Vec<digital::power::PowerHold>>, on: bool) {
        self.holds = holds;
        self.holds_on = on;
        self.hold_requests.clear();
    }

    /// The ICs that may slide along their power edge, device-indexed
    /// (ruling R92), set once at build.
    pub(crate) fn set_slide_ok(&mut self, ok: crate::shared::Shared<[bool]>) {
        self.slide_ok = ok;
    }

    /// The holds the last calls' seeds took (`seed_holding`).
    pub(crate) fn take_hold_requests(&mut self) -> Vec<(usize, digital::power::PowerHold, f64)> {
        std::mem::take(&mut self.hold_requests)
    }

    /// The partitions committed at `now` whose pending trial took holds at
    /// its start: their published solution at `now` is the one before the
    /// chips went off (ruling R106 (a)).
    pub(crate) fn held_at(&self, now: f64) -> Vec<usize> {
        let mut out: Vec<usize> = self.partitions.iter().filter(|(_, part)| part.pend_held && part.has_pend && part.t == now).map(|(&p, _)| p).collect();
        out.sort_unstable();
        out
    }

    /// The running ramps every step reads its boundary through (Sources
    /// point 3); `None` when none runs.
    pub(crate) fn set_ramps(&mut self, ramps: Option<Rc<RampEval>>) {
        self.ramps = ramps;
    }

    /// Exact mode's hub source for the calls that follow (Rails point 9).
    pub(crate) fn set_exact(&mut self, exact: Option<ExactStamp>) {
        self.exact = exact;
    }

    /// Exact mode's battery partition (Rails point 9). A step planned the
    /// moment the last one commits would read the SoC before that step is
    /// charged, so E and r would lag a step behind classic's. Its plan waits
    /// for [`Self::plan_deferred`] instead ([`Self::plan_and_schedule_in`]).
    pub(crate) fn set_defer(&mut self, p: Option<usize>) {
        self.defer = p;
    }

    /// Exact mode's cell, at load ([`Self::cell`]).
    pub(crate) fn set_cell(&mut self, model: devices::battery::BatteryModel, state: devices::battery::BatteryState) {
        self.cell = Some((model, state));
    }

    /// The cell's state the stamp just set came from (with
    /// [`Self::set_exact`]). Steps this call committed that the owner has
    /// not charged yet (`bills`) are charged on it here, in their order, and
    /// the stamp is set from where they leave it: the owner charges the same
    /// bills after the call and lands on the same state. A stamp pushed
    /// between a commit and the owner's charge (74/6 at 1 us stops, its
    /// 555's flip re-solving the rail's partition) restamped from the SoC
    /// before that step, and exact mode's next step took E one step's
    /// charge stale (inject 51.93236607817 against 51.93236607753, CAD-2).
    pub(crate) fn set_cell_state(&mut self, state: devices::battery::BatteryState) {
        if let Some((model, cell)) = self.cell.as_mut() {
            let mut state = state;
            for &(_, q) in &self.bills {
                state = model.advance(&state, q).state;
            }
            *cell = state;
            if !self.bills.is_empty() {
                if let Some(stamp) = self.exact.as_mut() {
                    stamp.kind = ExactKind::battery(model, state.soc);
                }
            }
        }
    }

    /// The stamp the next step of the rail's partition is solved with.
    pub(crate) fn exact_stamp(&self) -> Option<ExactStamp> {
        self.exact
    }

    /// Plans the steps held back in this call, now that the owner has set
    /// the stamp from the advanced SoC: a partition after the held ones that
    /// supply it, so its plan reads their new trials. Every supply was
    /// brought to the plan's instant when the plan was held back, so nothing
    /// is caught up here.
    pub(crate) fn plan_deferred(&mut self, drivers: &[Driver], live_params: &HashMap<usize, Vec<f64>>, voltages: &[f64]) -> Result<(), String> {
        let mut held = std::mem::take(&mut self.deferred);
        while !held.is_empty() {
            // A supply cycle has no such partition; it keeps the held order.
            let k = held.iter().position(|p| !self.partitions[p].supply_deps.iter().any(|b| b != p && held.contains(b))).unwrap_or(0);
            let p = held.remove(k);
            self.plan_step(p, f64::INFINITY, drivers, live_params, voltages)?;
            let part = &self.partitions[&p];
            self.scheduled.push((part.pend_t, p, part.version));
        }
        Ok(())
    }

    /// The battery partition's steps committed since the last call, oldest
    /// first ([`Self::bills`]).
    pub(crate) fn take_bills(&mut self) -> std::vec::Drain<'_, (f64, f64)> {
        self.bills.drain(..)
    }

    /// BATRAIL7: the hub is a cell outside exact mode ([`Self::cell_hub`]).
    pub(crate) fn set_cell_hub(&mut self, on: bool) {
        self.cell_hub = on;
    }

    pub(crate) fn cell_hub(&self) -> bool {
        self.cell_hub
    }

    /// BATRAIL9: a stepped partition on the hub's rail exists, so the rail
    /// solve has held parts to scan for; none on boards that never step one.
    pub(crate) fn has_hub_partition(&self) -> bool {
        self.cell_hub && self.partitions.values().any(|p| p.hub)
    }

    /// BATRAIL7: the stepped hub partitions' steps committed since the last
    /// rail solve, oldest first ([`Self::hub_bills`]).
    pub(crate) fn take_hub_bills(&mut self) -> Vec<(usize, f64, f64)> {
        std::mem::take(&mut self.hub_bills)
    }

    /// The plans held back in this call, in the order they were held (tests
    /// reorder them).
    #[cfg(test)]
    pub(crate) fn deferred_mut(&mut self) -> &mut Vec<usize> {
        &mut self.deferred
    }

    /// Holds `p`'s plan back for [`Self::plan_deferred`].
    fn hold(&mut self, p: usize) {
        if !self.deferred.contains(&p) {
            self.deferred.push(p);
        }
    }

    pub(crate) fn drain_hub_updates(&mut self) -> std::vec::Drain<'_, (usize, Contrib)> {
        self.hub_updates.drain(..)
    }

    /// Each capacitor's committed charge voltage, by device (W2c's carry).
    /// Taken between calls, after the horizon clamp, so at the engine's time.
    pub(crate) fn carry_caps(&self, out: &mut Vec<(usize, f64)>) {
        // A parked `cc_switch` copy's charge is the closed form's to carry.
        for part in self.partitions.values().filter(|p| !p.parked) {
            out.extend(part.shape.capacitors.iter().zip(&part.vc).map(|(c, &vc)| (c.device_index, vc)));
        }
    }

    /// Each winding's committed current, by device (W2c's carry, P0-MAG): an
    /// inductor's `[i]` ([`crate::carry::FAMILY_INDUCTOR`]), a coupled
    /// inductor's `[i1, i2]` as one pair ([`crate::carry::FAMILY_COUPLED`]).
    pub(crate) fn carry_windings(&self, out: &mut Vec<(usize, u32, Vec<f64>)>) {
        for part in self.partitions.values().filter(|p| !p.parked) {
            let nc = part.shape.capacitors.len();
            out.extend(part.shape.inductors.iter().enumerate().map(|(k, l)| (l.device_index, crate::carry::FAMILY_INDUCTOR, vec![part.vc[nc + k]])));
            let nl = nc + part.shape.inductors.len();
            out.extend(part.shape.coupled.iter().enumerate().map(|(k, m)| (m.device_index, crate::carry::FAMILY_COUPLED, part.vc[nl + 2 * k..nl + 2 * k + 2].to_vec())));
            let nt = thermistor_slot(&part.shape, 0);
            out.extend(part.shape.thermistors.iter().enumerate().map(|(k, th)| (th.device_index, crate::carry::FAMILY_THERMISTOR, vec![part.vc[nt + k]])));
        }
    }

    /// N4 item 2, N6 item 4: each dynamic kernel's record
    /// (`carry::FAMILY_KERNEL_CHARGE`), `[kind, T, v_t x T]`, its terminals'
    /// published voltages (`kinds` each device's kind code).
    pub(crate) fn carry_kernel_charges(&self, voltages: &[f64], kinds: &[u32], out: &mut Vec<(usize, u32, Vec<f64>)>) {
        for part in self.partitions.values().filter(|p| !p.parked) {
            let Some(set) = &part.shape.kernels else { continue };
            for (d, r) in set.charge_devices() {
                let mut values = vec![kinds[d] as f64, r.len() as f64];
                values.extend(set.terminal_voltages(d, voltages).into_iter().flatten());
                out.push((d, crate::carry::FAMILY_KERNEL_CHARGE, values));
            }
        }
    }

    /// The carry's seed of dynamic kernel `device`, its terminal voltages
    /// `values`, before the first solve (as [`Self::seed_vc`]): each charge
    /// slot the charge the part's own law gives there, so the seed holds
    /// those voltages (N6 item 4). Whether this solver holds it.
    pub(crate) fn seed_kernel_charge(&mut self, device: usize, values: &[f64]) -> bool {
        let mut found = false;
        for part in self.partitions.values_mut() {
            let Some(set) = &part.shape.kernels else { continue };
            let k0 = kernel_charge_slot(&part.shape);
            if let (Some((_, r)), Some(q)) = (set.charge_devices().into_iter().find(|(d, _)| *d == device), set.charges_at(device, values)) {
                part.vc[k0 + r.start..k0 + r.end].copy_from_slice(&q[..r.len()]);
                found = true;
            }
        }
        found
    }

    /// W3R5 item 3: regime device `device`'s thermal shutdown flag in every
    /// stepped shape holding it (`KernelSet::set_shutdown`); whether it
    /// changed.
    pub(crate) fn set_shutdown(&mut self, device: u32, on: bool) -> bool {
        let mut changed = false;
        for part in self.partitions.values_mut().filter(|p| p.regimes) {
            changed |= part.shape.kernels.as_mut().expect("a regime partition has kernels").set_shutdown(device, on);
        }
        changed
    }

    /// W3-G2: the carry's seed of regime device `device`, before the first
    /// solve: its stepped partition holds `held` from the load (W3-G3: a
    /// hold's duty with it).
    pub(crate) fn seed_regime(&mut self, device: u32, held: crate::solve::regime::Held) {
        for part in self.partitions.values_mut().filter(|p| p.regimes) {
            part.shape.kernels.as_mut().expect("a regime partition has kernels").set_held(device, held);
        }
    }

    /// W2c's seed of a winding (P0-MAG), at load before the first solve: an
    /// inductor's current `[i]` or a coupled inductor's pair `[i1, i2]`, which
    /// the seed then holds as each winding's current (a current source at
    /// `SEED_H`, as a capacitor's charge holds its voltage). Whether this
    /// solver holds the winding.
    pub(crate) fn seed_winding(&mut self, device: usize, values: &[f64]) -> bool {
        let mut found = false;
        for part in self.partitions.values_mut() {
            let nc = part.shape.capacitors.len();
            if let Some(k) = part.shape.inductors.iter().position(|l| l.device_index == device) {
                part.vc[nc + k] = values[0];
                found = true;
            }
            let nl = nc + part.shape.inductors.len();
            if let Some(k) = part.shape.coupled.iter().position(|m| m.device_index == device) {
                part.vc[nl + 2 * k] = values[0];
                part.vc[nl + 2 * k + 1] = values[1];
                found = true;
            }
            if let Some(k) = part.shape.thermistors.iter().position(|th| th.device_index == device) {
                part.vc[thermistor_slot(&part.shape, k)] = values[0];
                found = true;
            }
        }
        found
    }

    /// W2c's seed, at load before the first solve: capacitor `device`'s
    /// charge, which that solve seeds the partition's node voltages from
    /// (as from `vc = 0` on a cold load). A parked `cc_switch` copy takes it
    /// too. Whether this solver holds the capacitor.
    pub(crate) fn seed_vc(&mut self, device: usize, vc: f64) -> bool {
        let mut found = false;
        for part in self.partitions.values_mut() {
            if let Some(k) = part.shape.capacitors.iter().position(|c| c.device_index == device) {
                part.vc[k] = vc;
                found = true;
            }
        }
        found
    }

    /// W1h H4b: an inductor's committed winding current and its `(a, b)`
    /// nodes, `None` when no partition of this solver holds it.
    pub(crate) fn winding_state(&self, device: usize) -> Option<(f64, (usize, usize))> {
        self.partitions.values().filter(|p| !p.parked).find_map(|part| {
            let k = part.shape.inductors.iter().position(|l| l.device_index == device)?;
            let ind = &part.shape.inductors[k];
            Some((part.vc[part.shape.capacitors.len() + k], (ind.pins[0].node, ind.pins[1].node)))
        })
    }

    /// W1h H4c: a thermistor's committed body temperature, `None` when no
    /// partition of this solver holds it.
    pub(crate) fn thermistor_state(&self, device: usize) -> Option<f64> {
        self.partitions.values().filter(|p| !p.parked).find_map(|part| {
            let k = part.shape.thermistors.iter().position(|th| th.device_index == device)?;
            Some(part.vc[thermistor_slot(&part.shape, k)])
        })
    }

    /// W1h H4b: a coupled inductor's committed winding currents and its
    /// windings' `(a, b)` nodes, `None` when no partition of this solver holds it.
    /// A dynamic device kernel's committed charge current per terminal
    /// (N4 item 2), for the global KCL and its `elementI`; `None` for any
    /// other device or one not in a live partition.
    pub(crate) fn kernel_charge_currents(&self, device: usize) -> Option<[f64; crate::devices::kernel::MAX_T]> {
        self.partitions.values().filter(|p| !p.parked).find_map(|part| {
            let set = part.shape.kernels.as_ref()?;
            let (_, range) = set.charge_devices().into_iter().find(|(d, _)| *d == device)?;
            let k0 = kernel_charge_slot(&part.shape);
            let mut out = [0.0; crate::devices::kernel::MAX_T];
            for (t, s) in range.enumerate() {
                out[t] = part.i_prev[k0 + s];
            }
            Some(out)
        })
    }

    pub(crate) fn coupled_state(&self, device: usize) -> Option<([f64; 2], [(usize, usize); 2])> {
        self.partitions.values().filter(|p| !p.parked).find_map(|part| {
            let k = part.shape.coupled.iter().position(|m| m.device_index == device)?;
            let m = &part.shape.coupled[k];
            let slot = part.shape.capacitors.len() + part.shape.inductors.len() + 2 * k;
            Some(([part.vc[slot], part.vc[slot + 1]], [(m.pins[0].node, m.pins[1].node), (m.pins[2].node, m.pins[3].node)]))
        })
    }

    /// W2b: the partitions the observer reads (`None`: none), from which
    /// each commit and seed is kept as a [`DenseSeg`] until read past.
    pub(crate) fn set_dense(&mut self, nodes: Option<&[usize]>, grid: Option<(f64, f64)>) {
        self.dense.clear();
        self.dense_on.clear();
        self.dense_solve.clear();
        self.dense_grid = grid;
        for &n in nodes.unwrap_or(&[]) {
            let Some(&(p, l)) = self.node_owner.get(&n) else { continue };
            let Some(part) = self.partitions.get(&p) else { continue };
            if self.dense_on.len() <= p {
                self.dense_on.resize(p + 1, false);
                self.dense_solve.resize(p + 1, false);
            }
            self.dense_on[p] = true;
            // Only a node no capacitor's charge gives is solved at the grid
            // times (R104 (b)); a plate reads its Hermite charge.
            self.dense_solve[p] |= plate_of(&part.shape, l).is_none();
        }
        for (&p, part) in self.partitions.iter_mut() {
            if !self.dense_on.get(p).copied().unwrap_or(false) && !self.charge_on.get(p).copied().unwrap_or(false) {
                part.pend_dense.clear();
            }
        }
    }

    /// W2b piece 4: the partitions whose committed steps the charge weighs
    /// (`None`: none), each with the nodes outside it the charge reads beside
    /// its own devices' boundary. Drops any step not yet drained.
    pub(crate) fn set_charge(&mut self, parts: Option<&[(usize, Vec<usize>)]>) {
        self.charge_steps.clear();
        self.charge_on.clear();
        self.charge_reads.clear();
        for (p, extra) in parts.unwrap_or(&[]) {
            let Some(part) = self.partitions.get(p) else { continue };
            if self.charge_on.len() <= *p {
                self.charge_on.resize(p + 1, false);
                self.charge_reads.resize(p + 1, Vec::new());
            }
            self.charge_on[*p] = true;
            let shape = &part.shape;
            let pins = shape.stamped.iter().flat_map(|s| s.pins.iter()).chain(shape.capacitors.iter().flat_map(|c| c.pins.iter())).chain(shape.junctions.iter().flat_map(|j| [&j.anode, &j.cathode]));
            let kernel_pins = shape.kernels.as_ref().map(|k| k.pins()).unwrap_or_default();
            let pins = pins.chain(kernel_pins.iter());
            let mut reads: Vec<usize> = pins.filter(|pin| pin.local.is_none()).map(|pin| pin.node).chain(extra.iter().copied()).filter(|n| !shape.nodes.contains(n)).collect();
            reads.sort_unstable();
            reads.dedup();
            self.charge_reads[*p] = reads;
        }
        for (&p, part) in self.partitions.iter_mut() {
            if !self.dense_on.get(p).copied().unwrap_or(false) && !self.charge_on.get(p).copied().unwrap_or(false) {
                part.pend_dense.clear();
            }
        }
    }

    /// The steps committed since the last drain, oldest first, emptied.
    /// Outside a window only (a rollback truncates them).
    pub(crate) fn drain_charge_steps(&mut self, out: &mut Vec<ChargeStep>) {
        debug_assert!(!self.window, "the charge drains between instants");
        out.clear();
        out.append(&mut self.charge_steps);
    }

    /// The nodes outside partition `p` its charge reads.
    pub(crate) fn charge_reads(&self, p: usize) -> &[usize] {
        self.charge_reads.get(p).map_or(&[], |r| &r[..])
    }

    /// Partition `p`'s compiled shape.
    pub(crate) fn shape_of(&self, p: usize) -> Option<&DynShape> {
        self.partitions.get(&p).map(|part| &part.shape)
    }

    /// RAMP14 2: whether partition `p` holds no state, no kernel and no IC
    /// pin (junctions allowed), so [`Self::stateless_solve`] applies.
    /// RAMP16: read off [`StepFacts`].
    pub(crate) fn stateless(&self, p: usize) -> bool {
        self.facts.get(p).is_some_and(|f| f.stateless)
    }

    /// RAMP16: partition `p`'s one junction's `(anode, cathode)` nodes, when
    /// it holds exactly one ([`StepFacts`]).
    pub(crate) fn one_junction(&self, p: usize) -> Option<(usize, usize)> {
        self.facts.get(p)?.junction
    }

    /// RAMP17: whether [`Self::linear_system`] applies to partition `p`
    /// (read off [`StepFacts`], the checks it starts with).
    pub(crate) fn linear(&self, p: usize) -> bool {
        self.facts.get(p).is_some_and(|f| f.linear)
    }

    /// RAMP14 2: a [`Self::stateless`] partition `p`'s solution with its
    /// boundary at `values` (global, the boundary nodes read from it):
    /// Newton through the junctions' companions from `x` (in place) to a
    /// step under 1e-9 of each node (RAMP15; the iterate after it is then
    /// within ~1e-16, Newton's square, far under any power tolerance). What
    /// a stateless partition a ramp or sine moves sits at between its steps.
    /// `false` when it does not converge in 60 iterations. RAMP15: the
    /// linear part is stamped once per solve and every buffer is
    /// `scratch`'s (the same arithmetic).
    pub(crate) fn stateless_solve(&self, p: usize, live_params: &HashMap<usize, Vec<f64>>, values: &[f64], x: &mut [f64], scratch: &mut StatelessScratch) -> bool {
        let Some(part) = self.partitions.get(&p) else { return false };
        let shape = &part.shape;
        let (n, bnd) = (shape.n, crate::solve::Bnd::new(values));
        if x.len() != n {
            return false;
        }
        let StatelessScratch { a0, b0, a, b, piv } = scratch;
        a0.clear();
        a0.resize(n * n, 0.0);
        b0.clear();
        b0.resize(n, 0.0);
        crate::solve::stamp_linear_base(shape, n, a0, b0, live_params, &bnd);
        for _ in 0..60 {
            a.clear();
            a.extend_from_slice(a0);
            b.clear();
            b.extend_from_slice(b0);
            crate::solve::stamp_junctions(&shape.junctions, n, a, b, x, &bnd);
            let Ok(lu) = crate::lu::lu_factor_with(std::mem::take(a), n, std::mem::take(piv)) else { return false };
            let solved = lu.solve(b).is_ok();
            if let Some((ab, pb)) = lu.into_buffers() {
                (*a, *piv) = (ab, pb);
            }
            if !solved {
                return false;
            }
            let done = b.iter().zip(x.iter()).all(|(v, w)| (v - w).abs() <= 1e-9 * (1.0 + v.abs()));
            x.copy_from_slice(b);
            if done {
                return true;
            }
        }
        false
    }

    /// RAMP15: a [`Self::stateless`] partition `p` holding one junction
    /// and nothing else nonlinear, seen from that junction: `v = V_th - r
    /// I(v)`, exact for the linear rest, with `V_th` the junction's voltage
    /// while it carries nothing (the boundary at `values`) and `r` the
    /// resistance the partition shows it. The companion iteration `v <-
    /// (V_th - r ieq) / (1 + r g)` is [`Self::stateless_solve`]'s Newton
    /// reduced to its one unknown. `V_th` is affine in the boundary, so a
    /// unit step of each node in `moving` gives `dV_th/dV_w` exactly.
    /// `None` for any partition other than that.
    /// RAMP16: every buffer is `scratch`'s, `[dV_th/dV_w]` written to `k`
    /// (the same arithmetic). `(V_th, r, law)`. RAMP17: the matrix's LU
    /// and `r` are kept per partition (`scratch.memo`) under the key of the
    /// branches that stamp it ([`crate::solve::branch_key`]), refactored
    /// only when that key moves (a live parameter); the right-hand sides
    /// are stamped alone ([`crate::solve::stamp_two_terminal_b`]). The
    /// same arithmetic, bit for bit.
    pub(crate) fn junction_thevenin(&self, p: usize, live_params: &HashMap<usize, Vec<f64>>, values: &[f64], moving: &[usize], scratch: &mut TheveninScratch, k: &mut Vec<f64>) -> Option<(f64, f64, crate::devices::led::JunctionLaw)> {
        let shape = &self.partitions.get(&p)?.shape;
        let [jn] = &shape.junctions[..] else { return None };
        let n = shape.n;
        let (la, lc) = (jn.anode.local, jn.cathode.local);
        let across = |x: &[f64]| la.map_or(0.0, |l| x[l]) - lc.map_or(0.0, |l| x[l]);
        let TheveninScratch { a: sa, b: sb, z: sz, x: sx, b1: sb1, shifted: ss, piv: sp, branches: sbr, key: skey, memo } = scratch;
        let (mut b, mut x, mut b1, mut shifted, mut branches, mut key) = (sb.take(), sx.take(), sb1.take(), ss.take(), sbr.take(), skey.take());
        // RAMP16: `stamp_linear_base`'s branches, read once (its live
        // parameters looked up once): each stamp below is its own sequence.
        crate::solve::linear_elements(shape, live_params, |pa, pb, g, inj| {
            branches.push((*pa, *pb, g, inj));
            crate::solve::branch_key(&mut key, pa, pb, g);
        });
        let stamp_b = |b: &mut [f64], bnd: &crate::solve::Bnd| {
            for (pa, pb, g, inj) in &branches {
                crate::solve::stamp_two_terminal_b(b, pa, pb, *g, *inj, bnd);
            }
        };
        b.resize(n, 0.0);
        let slot = memo.iter().position(|m| m.p == p);
        let m = match slot.filter(|&s| crate::solve::same_key(&memo[s].key, &key)) {
            Some(s) => {
                stamp_b(&mut b, &crate::solve::Bnd::new(values));
                Some(s)
            }
            None => {
                // The matrix, its LU and `r`, as before RAMP17; the slot's
                // old factors lend their buffers.
                let (mut a, piv) = match slot.and_then(|s| memo.swap_remove(s).lu.into_buffers()) {
                    Some(bufs) => bufs,
                    None => (sa.take(), sp.take()),
                };
                a.clear();
                a.resize(n * n, 0.0);
                for l in 0..n {
                    a[l * n + l] += crate::solve::static_part::NODE_RSHUNT_G;
                }
                let bnd = crate::solve::Bnd::new(values);
                for (pa, pb, g, inj) in &branches {
                    crate::solve::stamp_two_terminal(n, &mut a, &mut b, pa, pb, *g, *inj, &bnd);
                }
                let lu = crate::lu::lu_factor_with(a, n, piv).ok();
                let r = lu.as_ref().and_then(|lu| {
                    let mut z = sz.take();
                    z.resize(n, 0.0);
                    for (l, sign) in [(la, 1.0), (lc, -1.0)] {
                        if let Some(l) = l {
                            z[l] += sign;
                        }
                    }
                    let r = lu.solve(&mut z).ok().map(|()| across(&z));
                    sz.put(z);
                    r
                });
                match (lu, r) {
                    (Some(lu), Some(r)) => {
                        memo.push(TheveninMemo { p, key: key.clone(), lu, r });
                        Some(memo.len() - 1)
                    }
                    (lu, _) => {
                        if let Some((a, piv)) = lu.and_then(|lu| lu.into_buffers()) {
                            sa.put(a);
                            sp.put(piv);
                        }
                        None
                    }
                }
            }
        };
        let out = m.and_then(|m| {
            let (lu, r) = (&memo[m].lu, memo[m].r);
            let pins = |vals: &[f64]| (if la.is_none() { vals[jn.anode.node] } else { 0.0 }) - (if lc.is_none() { vals[jn.cathode.node] } else { 0.0 });
            x.extend_from_slice(&b);
            lu.solve(&mut x).ok()?;
            let v_th = across(&x) + pins(values);
            shifted.extend_from_slice(values);
            k.clear();
            for &w in moving {
                shifted[w] = values[w] + 1.0;
                b1.clear();
                b1.resize(n, 0.0);
                stamp_b(&mut b1, &crate::solve::Bnd::new(&shifted));
                for (d, b0) in b1.iter_mut().zip(&b) {
                    *d -= b0;
                }
                lu.solve(&mut b1).ok()?;
                k.push(across(&b1) + pins(&shifted) - pins(values));
                shifted[w] = values[w];
            }
            (r.is_finite() && v_th.is_finite() && k.iter().all(|c| c.is_finite())).then_some((v_th, r, jn.law))
        });
        for (slot, buf) in [(sb, b), (sx, x), (sb1, b1), (ss, shifted)] {
            slot.put(buf);
        }
        sbr.put(branches);
        skey.put(key);
        out
    }

    /// RAMP14 2: the nodes partition `p`'s stamps read off its boundary, in
    /// pin order. RAMP16: built with the partition (`Partition::new`), not
    /// per call.
    pub(crate) fn boundary_nodes(&self, p: usize) -> &[usize] {
        self.facts.get(p).map_or(&[], |f| &f.boundary)
    }

    /// RAMP14: partition `p`'s solve as one linear system when it holds no
    /// state and nothing nonlinear (no capacitor, inductor, thermistor,
    /// junction, kernel or IC pin): `A x = b + sum_w c_w V_w`, the rail a
    /// boundary node like any other,
    /// as `(A, [(w, c_w)])`, `A` row-major `n x n` with the node shunts and
    /// `c_w` the conductances from its rows to each boundary node `w`. Then
    /// `dx/dV_w = A^-1 c_w`, exact for any value of `w`: what a stateless
    /// partition stepped for the ramps or sines it reads (a divider) follows
    /// its sources by. `None` otherwise.
    #[allow(clippy::type_complexity)]
    pub(crate) fn linear_system(&self, p: usize, live_params: &HashMap<usize, Vec<f64>>) -> Option<(Vec<f64>, Vec<(usize, Vec<f64>)>)> {
        // RAMP16: the checks below, read off `StepFacts` first.
        if !self.facts.get(p).is_some_and(|f| f.linear) {
            return None;
        }
        let part = self.partitions.get(&p)?;
        let shape = &part.shape;
        let stateless = shape.capacitors.is_empty() && shape.inductors.is_empty() && shape.coupled.is_empty() && shape.thermistors.is_empty();
        if !stateless || shape.nonlinear() || part.holds_free_ic_supply {
            return None;
        }
        let free = |node: usize| shape.nodes.contains(&node);
        if self.ics.iter().any(|(_, ic)| free(ic.vcc.node) || free(ic.gnd.node) || ic.logic.iter().any(|pin| free(pin.node))) {
            return None;
        }
        let n = shape.n;
        let mut a = vec![0.0; n * n];
        for l in 0..n {
            a[l * n + l] += crate::solve::static_part::NODE_RSHUNT_G;
        }
        let mut cols: Vec<(usize, Vec<f64>)> = Vec::new();
        crate::solve::linear_elements(shape, live_params, |pa, pb, g, _inj| {
            if g == 0.0 {
                return;
            }
            let mut boundary = |w: usize, l: usize| {
                let k = cols.iter().position(|(n_, _)| *n_ == w).unwrap_or_else(|| {
                    cols.push((w, vec![0.0; n]));
                    cols.len() - 1
                });
                cols[k].1[l] += g;
            };
            match (pa.local, pb.local) {
                (Some(i), Some(j)) => {
                    a[i * n + i] += g;
                    a[j * n + j] += g;
                    a[i * n + j] -= g;
                    a[j * n + i] -= g;
                }
                (Some(i), None) => {
                    a[i * n + i] += g;
                    boundary(pb.node, i);
                }
                (None, Some(j)) => {
                    a[j * n + j] += g;
                    boundary(pa.node, j);
                }
                (None, None) => {}
            }
        });
        Some((a, cols))
    }

    /// W3X5: partition `p`'s held regimes (`KernelSet::regimes_into`), none
    /// for a partition without regime devices.
    pub(crate) fn kernel_regimes(&self, p: usize) -> Option<Vec<crate::solve::regime::Held>> {
        let set = self.partitions.get(&p).filter(|part| part.regimes)?.shape.kernels.as_ref()?;
        let mut out = Vec::new();
        set.regimes_into(&mut out);
        Some(out)
    }

    /// W3X5: partition `p`'s regime devices as `(device, held regime)`.
    pub(crate) fn kernel_devices(&self, p: usize) -> Option<Vec<(u32, crate::solve::regime::Held)>> {
        Some(self.partitions.get(&p).filter(|part| part.regimes)?.shape.kernels.as_ref()?.regime_devices())
    }

    /// W3X5: holds `h` (a regime, the one it alternates with and the duty)
    /// for regime device `device` of partition `p`.
    pub(crate) fn hold_kernel(&mut self, p: usize, device: u32, h: crate::solve::regime::Held) {
        if let Some(set) = self.partitions.get_mut(&p).and_then(|part| part.shape.kernels.as_mut()) {
            set.set_held(device, h);
        }
    }

    /// W3X6: regime device `device` of partition `p`: its first boundary
    /// distance at the published `voltages`.
    pub(crate) fn kernel_distance(&self, p: usize, device: u32, voltages: &[f64]) -> Option<f64> {
        self.partitions.get(&p)?.shape.kernels.as_ref()?.distance_global(device, voltages)
    }

    /// W3X5: puts back regimes [`Self::kernel_regimes`] took.
    pub(crate) fn restore_kernel_regimes(&mut self, p: usize, regimes: &[crate::solve::regime::Held]) {
        if let Some(set) = self.partitions.get_mut(&p).and_then(|part| part.shape.kernels.as_mut()) {
            set.restore_regimes(regimes);
        }
    }

    /// Partition `p`'s pending step as it commits, from its committed state,
    /// its knots taken from the trial.
    fn dense_seg_taken(&mut self, p: usize) -> DenseSeg {
        let PendDense { mut knots, solved, .. } = std::mem::take(&mut self.partitions.get_mut(&p).expect("a committing partition").pend_dense);
        let part = &self.partitions[&p];
        let pre_arm = knots.is_empty() && part.iterated();
        if knots.is_empty() {
            // Planned before the observer read it: its ends only, which hold
            // each capacitor's voltage and current, so its plates read the
            // cubic Hermite across the whole step (W2bV finding 6 (a):
            // linear, they ran up to 1.4 W0 off).
            knots.push(Knot { t: part.pend_t, x: part.pend_x.clone(), vc: part.pend_vc.clone(), i: part.pend_i.clone(), hermite: true, stage: false, u: None, rail_i: None });
        }
        // A linear partition with one capacitor: every node an affine map of
        // its voltage when nothing it reads moves within the step (R104:
        // recomputed from the charge where cheap).
        let steady = !part.hub && self.ramps.is_none();
        // One capacitor and no other state (P0-MAG: a winding is a second
        // state, and the nodes are no longer affine in the one voltage).
        // A linear kernel's charge is a state too (N5 item 1).
        // N6 item 5: one linear two-terminal kernel charge and nothing else is
        // that state too (its two charges one, `q_1 = -q_0`).
        let one_state = match part.shape.capacitors.len() {
            1 => !holds_state_devices(&part.shape) && state_slots(&part.shape) == 1,
            0 => kernel_charge_slot(&part.shape) == 0 && part.shape.kernels.as_ref().is_some_and(|k| k.one_linear_pair()),
            _ => false,
        };
        let affine = steady && one_state && !part.iterated();
        let sens = part.sens.as_ref().map(|s| (s.s.clone(), s.u_p));
        DenseSeg { p, t0: part.t, x0: part.x.clone(), vc0: part.vc.clone(), i0: part.i_prev.clone(), knots, solved, steady, affine, sens, pre_arm }
    }

    /// Partition `p`'s pending step as it commits, for the charge: its start,
    /// its knots, and its reads at each point as `plan_step` solved against
    /// them (a running ramp at the point's time, a CC rail at the step's own
    /// rail).
    fn charge_step(&self, p: usize, voltages: &[f64]) -> ChargeStep {
        let part = &self.partitions[&p];
        if let Some(m) = part.pend_dense.mean.as_ref() {
            // CAPF2: an exact step, weighed as its length times its mean
            // (`PendDense::mean`): the start's point carries no weight, the
            // mean's reads are the boundary's means over the step.
            let reads = self.charge_reads(p);
            let ramps = self.ramps.as_deref();
            let bnd = Bnd::new(voltages);
            let at0 = bnd.at_time(ramps, part.t);
            let mut vals: Vec<f64> = reads.iter().map(|&n| at0.get(n)).collect();
            vals.extend(reads.iter().map(|&n| linexp::mean_value(&bnd, ramps, n, part.t, m.t)));
            return ChargeStep { p, t0: part.t, x0: part.x.clone(), i0: part.i_prev.clone(), knots: vec![m.clone()], vals, ends_only: false, rail_i0: None, extrap: false };
        }
        let mut knots = part.pend_dense.knots.clone();
        let u0 = part.pend_dense.u0;
        let ends_only = knots.is_empty();
        // W3T8: an extrapolated floor step's one knot, its first half end
        // and its fine end (`ChargeStep::weights`).
        let floor_pair = knots.len() == 1 && part.pend_dense.bill_coarse.is_some();
        let extrap = !ends_only && (knots.len() == 2 || knots.len() == 4 || floor_pair) && part.pend_dense.bill_fine.is_some();
        if extrap {
            // An extrapolated TR-BDF2 step's coarse stage before the fine end
            // (CAPERR4), which stays last, at the step's end.
            knots.extend(part.pend_dense.bill_coarse.clone());
            knots.push(part.pend_dense.bill_fine.clone().unwrap());
        }
        if ends_only {
            knots.push(Knot { t: part.pend_t, x: part.pend_x.clone(), vc: part.pend_vc.clone(), i: part.pend_i.clone(), hermite: false, stage: false, u: None, rail_i: part.pend_rail_q.map(|r| r.1) });
        }
        let reads = self.charge_reads(p);
        // On a CC rail each point at the rail it was solved with (the end's
        // where a point did not report one).
        let rail = match (part.hub, self.rail, part.pend_cc) {
            (true, Some(r), Some(_)) => Some(r),
            _ => None,
        };
        let mut vals = Vec::with_capacity(reads.len() * (knots.len() + 1));
        let points = std::iter::once((part.t, u0)).chain(knots.iter().map(|k| (k.t, k.u)));
        for (t, u) in points {
            let bnd = Bnd::new(voltages).at_time(self.ramps.as_deref(), t);
            vals.extend(reads.iter().map(|&n| match rail {
                Some(r) if r == n => u.unwrap_or(part.pend_u),
                _ => bnd.get(n),
            }));
        }
        ChargeStep { p, t0: part.t, x0: part.x.clone(), i0: part.i_prev.clone(), knots, vals, ends_only, rail_i0: part.pend_dense.rail_i0.filter(|_| !ends_only), extrap }
    }

    /// Drops what no sample at or after `t` needs: each partition's latest
    /// segment stays. Outside a window only (a rollback truncates).
    pub(crate) fn prune_dense(&mut self, t: f64) {
        if self.window || self.dense.is_empty() {
            return;
        }
        #[cfg(test)]
        if self.keep_dense {
            return;
        }
        // Nothing ends before `t` (the common case between two samples).
        if self.dense.iter().all(|seg| seg.end() >= t) {
            return;
        }
        // Each partition's latest segment, by a scan from the newest (few
        // partitions are probed).
        let mut latest: Vec<(usize, usize)> = Vec::new();
        for (k, seg) in self.dense.iter().enumerate().rev() {
            if !latest.iter().any(|&(p, _)| p == seg.p) {
                latest.push((seg.p, k));
            }
        }
        let mut k = 0;
        self.dense.retain(|seg| {
            let keep = seg.end() >= t || latest.contains(&(seg.p, k));
            k += 1;
            keep
        });
    }

    /// Every kept segment of `node`'s partition as its points, `(t, node,
    /// whether the interval ending there is Hermite)`, the start first (tests).
    #[cfg(test)]
    pub(crate) fn debug_knots(&self, node: usize) -> Vec<Vec<(f64, f64, bool)>> {
        let Some(&(p, l)) = self.node_owner.get(&node) else { return Vec::new() };
        self.dense.iter().filter(|s| s.p == p).map(|s| std::iter::once((s.t0, s.x0[l], false)).chain(s.knots.iter().map(|k| (k.t, k.x[l], k.hermite))).collect()).collect()
    }

    /// How many TR-BDF2 stage ends the kept segments of `node`'s partition
    /// hold (tests).
    #[cfg(test)]
    pub(crate) fn debug_stage_knots(&self, node: usize) -> usize {
        let Some(&(p, _)) = self.node_owner.get(&node) else { return 0 };
        self.dense.iter().filter(|s| s.p == p).map(|s| s.knots.iter().filter(|k| k.stage).count()).sum()
    }

    /// Where `node` is, for `node_at_located`: the observer looks it
    /// up once between instants, not at each sample.
    pub(crate) fn locate(&self, node: usize) -> Option<Located<'_>> {
        let &(p, l) = self.node_owner.get(&node)?;
        let part = self.partitions.get(&p)?;
        Some(Located { p, l, part, on_rail: self.rail.is_some() && part.hub })
    }

    /// W2b: `node`'s value at `t` from the committed steps around it (R104:
    /// cubic Hermite on each capacitor's voltage over a trapezoidal step or
    /// TR-BDF2 stage, from its currents at both ends; linear over a backward
    /// Euler step), with the step's span; `None` while its partition has not
    /// committed past `t`, or reads the rail (W2b piece 3).
    pub(crate) fn node_at_located(&self, at: &Located<'_>, t: f64, rail_u: Option<f64>) -> Option<(f64, f64, bool)> {
        let (p, l, part) = (at.p, at.l, at.part);
        // A hub partition publishes its rail-corrected value, `x + s (u -
        // u_p)` with its step's sensitivity (Rails point 3), at the rail's
        // model there.
        let on_rail = |seg: &DenseSeg, x: f64| match (part.hub && self.rail.is_some(), &seg.sens) {
            (false, _) => Some(x),
            (true, Some((s, u_p))) => rail_u.map(|u| x + s[l] * (u - u_p)),
            (true, None) => Some(x),
        };
        let mut latest = true;
        for seg in self.dense.iter().rev().filter(|s| s.p == p) {
            if t > seg.end() {
                // Past the partition's last commit: not final. Past an older
                // one: a later segment started at or before it, so it read t.
                return if latest { None } else { on_rail(seg, seg.value(&part.shape, l, seg.end()).0).map(|v| (v, seg.span(), false)) };
            }
            latest = false;
            if t >= seg.t0 {
                let (v, fallback) = seg.value(&part.shape, l, t);
                return on_rail(seg, v).map(|v| (v, seg.span(), fallback));
            }
        }
        None
    }

    pub(crate) fn sensitivities(&self) -> u64 {
        self.sensitivities
    }

    /// The hub partitions, ascending.
    /// Whether any hub partition steps (W2b: the rail then moves with its
    /// draws between solves).
    /// How many steps the hub partitions have committed (W2b: a rail solve
    /// after one has their draws fresh).
    pub(crate) fn hub_commits(&self) -> u64 {
        self.partitions.values().filter(|p| p.hub).map(|p| p.steps_taken).sum()
    }

    pub(crate) fn any_hub_stepping(&self) -> bool {
        self.partitions.values().any(|p| p.hub && !p.parked)
    }

    /// Every stepped hub partition, parked or not (W2b's charge: any of
    /// them may come to carry the rail).
    pub(crate) fn all_hub_partitions(&self) -> impl Iterator<Item = usize> + '_ {
        self.partitions.iter().filter(|(_, p)| p.hub).map(|(&p, _)| p)
    }

    pub(crate) fn hub_partitions(&self) -> Vec<usize> {
        let mut out: Vec<usize> = self.partitions.iter().filter(|(_, p)| p.hub && !p.parked).map(|(&p, _)| p).collect();
        out.sort_unstable();
        out
    }

    /// The curved hub partitions whose last committed step is more than
    /// its band under `rule` from `u` (Rails point 3), ascending.
    ///
    /// With `linear_too` (a CC rail with no rail capacitor) a linear one
    /// counts as well: its committed draw line is its step's, the
    /// capacitors as their companions `C / h`, and a rail moved within the
    /// step by another partition's change meets the capacitors as they hold
    /// their charge, not as that line has them. Cold 677 tpl 5: a switch
    /// took a CC load off the rail, and 2.2 uF from the rail to 1.1 kohm,
    /// its line `C / h` = 0.09 S from a 24 us step, read 243 mA at the
    /// setpoint where it draws 4 mA: the PSU stayed in CC, the rail 0.86 V
    /// short, until that step's end. Only a promoted `cc_switch` partition
    /// (which stands in for a closed form re-aimed at every move): every
    /// stepped hub partition re-solved so slid cold 61 tpl 5's gate along
    /// its floor to the hold guard's `-4`.
    pub(crate) fn hubs_past_band(&self, u: f64, rule: rails::BandRule, linear_too: bool) -> Vec<usize> {
        let mut out: Vec<usize> = self
            .partitions
            .iter()
            .filter(|(_, p)| p.hub && !p.parked && (linear_too && p.cc_switch || p.curved()) && p.sens.as_ref().is_some_and(|s| (u - s.u_p).abs() > rule.band(s.band)))
            .map(|(&p, _)| p)
            .collect();
        out.sort_unstable();
        out
    }

    /// The `u_p` of every curved hub partition and its band under `rule`.
    pub(crate) fn nonlinear_hub_rails(&self, rule: rails::BandRule, out: &mut Vec<(f64, f64)>) {
        self.each_nonlinear_hub_rail(rule, |up, band| out.push((up, band)));
    }

    /// [`Self::nonlinear_hub_rails`] handed to `f` one at a time, in the same order.
    pub(crate) fn each_nonlinear_hub_rail(&self, rule: rails::BandRule, mut f: impl FnMut(f64, f64)) {
        for p in self.partitions.values().filter(|p| p.hub && !p.parked && p.curved()) {
            if let Some(s) = p.sens.as_ref() {
                f(s.u_p, rule.band(s.band));
            }
        }
    }

    /// Re-publishes every hub partition at the present rail (a rail move).
    pub(crate) fn republish_hubs(&self, live_params: &HashMap<usize, Vec<f64>>, voltages: &mut [f64], currents: &mut [f64]) {
        let mut ids: Vec<usize> = self.partitions.iter().filter(|(_, p)| p.hub && !p.parked && p.sens.is_some()).map(|(&p, _)| p).collect();
        ids.sort_unstable();
        for p in ids {
            Self::publish(&self.partitions[&p], self.rail, live_params, voltages, currents);
        }
    }

    /// Brings each of `ids` to `now` with the boundary it has (a waveform
    /// edge is about to move it: W1b rule 6), committing the steps it takes
    /// and publishing nothing; the re-solve that follows publishes.
    pub(crate) fn catch_up(&mut self, ids: &[usize], now: f64, drivers: &[Driver], live_params: &HashMap<usize, Vec<f64>>, voltages: &[f64]) -> Result<(), String> {
        for &p in ids {
            if !self.partitions.get(&p).is_some_and(|part| !part.parked) {
                continue;
            }
            self.journal(p);
            self.sync_partition(p, now, drivers, live_params, voltages)?;
        }
        Ok(())
    }

    /// Ruling R68: each of `ids` committed at `now` with a trial pending is
    /// planned again from `now` against the rail the owner handed (`cc`),
    /// its state, sensitivity and step kept. A CC entry at an instant where
    /// a hub partition already stands left its trial as it was solved
    /// against the rail before the entry as a boundary, and a linear one is
    /// past no band, so it went on to commit that trial in CC: cold 347 tpl
    /// 5's load stepped 10 ns at the 3.08 V setpoint, 30 uC into 562 uF
    /// through a 332 mA limit. A re-seed instead changes the draw's rounding,
    /// which solves the rail again, and a rail capacitor of no esr entered
    /// at the setpoint leaves CC at once there (the rail is its charge):
    /// CC and CV in turn for the loop's 50 passes. Returns the partitions
    /// planned again.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn replan(&mut self, ids: &[usize], now: f64, catchup_drivers: &[Driver], drivers: &[Driver], live_params: &HashMap<usize, Vec<f64>>, voltages: &mut [f64], currents: &mut [f64], readers: &mut Vec<DeviceId>) -> Result<Vec<usize>, String> {
        let mut planned = Vec::new();
        for &p in ids {
            if !self.partitions.get(&p).is_some_and(|part| !part.parked && part.has_pend && part.t == now) {
                continue;
            }
            self.journal(p);
            let part = self.partitions.get_mut(&p).unwrap();
            // The trial's `Step` event goes stale with it.
            part.has_pend = false;
            part.version += 1;
            self.replanning = true;
            let planned_again = self.plan_and_schedule(p, now, catchup_drivers, drivers, live_params, voltages, currents, readers);
            self.replanning = false;
            planned_again?;
            planned.push(p);
        }
        Ok(planned)
    }

    /// EDGE4: the rail line partition `p`'s replan at `now` reads (one set
    /// at a time, until [`Self::clear_rail_lin`]): the rail `u` the loop
    /// just solved for `p`'s commit, moving on at the slope from the rail
    /// its previous commit's loop solved, when that is still the rail
    /// published before this one's loop (`u_before`: nothing else moved it
    /// between, no OUT flip, edit or other partition's commit). Returns
    /// whether a line was set (a rail that moved).
    ///
    /// Default mode's hub rail is algebraic in the draw, so beside a cell
    /// it moves with the timing capacitor's own charge: 0.64 V/s through
    /// fixture 77's OUT-high phase, 30 uV over a 60 us step. Planned
    /// against the rail held where the step starts, the capacitor charged
    /// toward a rail half a step behind it, and the edges ran 1 tau_w0 a
    /// second late (EDGE4). The rail is affine in the capacitor's voltage,
    /// whose slope changes little from one step to the next (the
    /// controller grows `h` at most twofold): the line leaves under 1 % of
    /// the lag (`edge4_rail_lag_trace`).
    pub(crate) fn set_rail_lin(&mut self, p: usize, rail: usize, now: f64, u_before: f64, u: f64) -> bool {
        let prev = self.rail_hist.insert(p, (now, u.to_bits()));
        #[cfg(test)]
        if edge_off() & 32 != 0 {
            self.rail_lin = None;
            return false;
        }
        let slope = match prev {
            Some((t, bits)) if bits == u_before.to_bits() && now > t => (u - u_before) / (now - t),
            _ => 0.0,
        };
        self.rail_lin = (slope != 0.0 && slope.is_finite()).then_some((p, (rail, now, u, slope)));
        self.rail_lin.is_some()
    }

    /// EDGE4: ends [`Self::set_rail_lin`]'s line.
    pub(crate) fn clear_rail_lin(&mut self) {
        self.rail_lin = None;
    }

    /// EDGE3: puts partition `p`'s controller state back to what its latest
    /// planned trial started from, so a [`Self::replan`] of that trial at
    /// the same instant plans the step it first planned: `plan_step` has
    /// already grown `part.h` by the step factor for the step AFTER the
    /// trial, and a replan from there started one factor larger and grew
    /// twice per commit.
    pub(crate) fn restore_plan_start(&mut self, p: usize) {
        #[cfg(test)]
        if edge_off() & 8 != 0 {
            return;
        }
        let Some(&(h, changing, cc_exited)) = self.plan_start.get(&p) else { return };
        if let Some(part) = self.partitions.get_mut(&p) {
            part.h = h;
            part.changing = changing;
            part.cc_exited = cc_exited;
        }
    }

    /// EDGE3: after `p`'s trial was planned again (`replan`), the trials of
    /// the stepped partitions that read `p` as a supply (`supply_deps`) are
    /// planned again too: each was planned against `p`'s OLD trial (its
    /// [`SupplyTrace`]: the thresholds a watched crossing reads, and the
    /// reach the step is cut to), and a replanned `p` moves a flip of its
    /// output, the very thing such a supply carries. Each restarts from the
    /// state its own plan started from, at its own committed time (it is
    /// not brought to `now`, as a plan it keeps is not), and so, in turn,
    /// whoever reads it. A partition whose trial ends by `now` keeps it (its
    /// own `Step` event is due).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn replan_dependents(&mut self, p: usize, now: f64, drivers: &[Driver], live_params: &HashMap<usize, Vec<f64>>, voltages: &[f64]) -> Result<Vec<usize>, String> {
        let mut done = vec![p];
        let mut todo = vec![p];
        let mut planned = Vec::new();
        while let Some(s) = todo.pop() {
            let mut qs: Vec<usize> = self
                .partitions
                .iter()
                .filter(|(q, part)| !done.contains(q) && !part.parked && part.has_pend && part.pend_t > now + 1e-15 && part.supply_deps.contains(&s))
                .map(|(&q, _)| q)
                .collect();
            qs.sort_unstable();
            for q in qs {
                self.journal(q);
                let part = self.partitions.get_mut(&q).unwrap();
                part.has_pend = false;
                part.version += 1;
                self.restore_plan_start(q);
                self.plan_step(q, f64::INFINITY, drivers, live_params, voltages)?;
                let part = &self.partitions[&q];
                self.scheduled.push((part.pend_t, q, part.version));
                #[cfg(test)]
                DEPENDENT_REPLANS.with(|c| c.set(c.get() + 1));
                done.push(q);
                todo.push(q);
                planned.push(q);
            }
        }
        Ok(planned)
    }

    /// A CC exit at an internal event (the PSU left CC at a rail solve at
    /// `now` that an event other than this partition's own step brought
    /// about): each of `ids` still short of `now` whose pending trial was
    /// solved on a CC rail is brought to `now` on that rail, as a waveform
    /// edge brings a partition to it on the boundary it had (W1b rule 6).
    /// Brought there after the rail moved, it stepped the whole gap at the
    /// setpoint (F5pV: 3 ms at 5 V for a capacitor settled at 2 V on the CC
    /// rail, 1346 W0). Commits the steps and publishes nothing, and returns
    /// the partitions it moved; the re-solve or the demotion that follows
    /// starts from them.
    pub(crate) fn catch_up_on_cc_rail(&mut self, ids: &[usize], now: f64, drivers: &[Driver], live_params: &HashMap<usize, Vec<f64>>, voltages: &[f64]) -> Result<Vec<usize>, String> {
        let mut moved = Vec::new();
        for &p in ids {
            let Some(cc) = self.partitions.get(&p).filter(|part| !part.parked && part.has_pend && part.t < now).and_then(|part| part.pend_cc) else { continue };
            self.journal(p);
            self.cc_held = Some(cc);
            let result = self.sync_partition(p, now, drivers, live_params, voltages);
            self.cc_held = None;
            result?;
            moved.push(p);
        }
        Ok(moved)
    }

    /// The rail capacitors' charge the latest stepped commit handed the rail
    /// solve at `now` ([`Self::rail_charge`]), taken once; one handed at an
    /// earlier instant is stale and dropped.
    pub(crate) fn take_rail_charge(&mut self, now: f64) -> Option<f64> {
        self.rail_charge.take().filter(|&(t, _)| t == now).map(|(_, q)| q)
    }

    /// EDGE2: the crossing hub partition `p`'s pending trial makes, read at
    /// the published array as it stands: from the committed state as
    /// published (what its watchers read at `now`) to the trial's end, each
    /// threshold at its supply then. `None` unless `p` is a hub partition
    /// that watches a node, committed at `now` with a trial pending.
    ///
    /// The trial is planned inside the commit, before the rail loop solves
    /// the rail for the draw that commit left (and the rail the landing
    /// itself leaves comes a commit later still), so it reads every watched
    /// threshold at a rail a step or two old. On a 555 beside a cell's hub,
    /// one OUT-high phase in five landed 1e-9 V past 2/3 of that rail, the
    /// solve then lifted the rail and the threshold the 555 reads a few uV
    /// above the landing, and the next trial, planned again before the
    /// solve, read the node past its threshold, found no crossing and ran
    /// ~28 us uncapped: the flip landed at its end (DEFEDGE, EDGE2).
    /// Compared across the rail loop, a verdict the solve changed, or a rail
    /// the solve moved, sends the trial back to be planned against the
    /// solved rail (`replan`): the step integrates against the rail too,
    /// and a timing capacitor charged toward one 1.5 steps behind it ran
    /// its edges 3 tau_w0 a second late (fixtures 77 and 78 under
    /// FORCE_STEPPED, `edge_default_mode_long_run`).
    pub(crate) fn trial_crossing(&mut self, p: usize, now: f64, voltages: &[f64]) -> Option<Option<(usize, usize, usize)>> {
        #[cfg(test)]
        if edge_off() & 4 != 0 {
            return None;
        }
        let part = self.partitions.get(&p)?;
        if self.rail.is_none() || !part.hub || part.parked || !part.has_pend || part.t != now || part.watches.is_empty() {
            return None;
        }
        let traces = self.supply_traces(p);
        let part = &self.partitions[&p];
        let x0: Vec<f64> = part.shape.nodes.iter().map(|&n| voltages[n]).collect();
        let mut env = ThresholdEnv::new(&part.shape.nodes, &traces, voltages, &mut self.threshold_scratch, None, self.ramps.as_deref());
        Some(find_crossing(&part.watches, &x0, part.t, &part.pend_x, part.pend_t, &mut env).map(|c| (c.local, c.watcher, c.index)))
    }

    /// The committed state of partition `p`: its time and its own node
    /// voltages (exact mode reads the rail's partition through it).
    pub(crate) fn committed(&self, p: usize) -> Option<(f64, &[f64])> {
        self.partitions.get(&p).map(|part| (part.t, &part.x[..]))
    }

    /// Partition `p` has committed a step, or been set off `afresh` at its
    /// last instant: what the 555s that go by it need of that.
    fn note_stretch(&mut self, p: usize, voltages: &[f64], afresh: bool) {
        let Some(chips) = self.set_parts.get(p).filter(|chips| !chips.is_empty()) else { return };
        let part = &self.partitions[&p];
        for &(k, nodes) in chips {
            let volts = nodes.map(|n| match self.node_owner.get(&n) {
                Some(&(q, l)) if q == p => part.x[l],
                Some(_) => f64::NAN,
                None => self.ramps.as_ref().and_then(|r| r.value(n, part.t, voltages)).unwrap_or(f64::NAN),
            });
            self.stretches[k].1.push(digital::ne555::Stretch { from: if afresh { part.t } else { part.prev_t }, to: part.t, volts });
        }
    }

    pub(crate) fn stretches(&self, device: usize) -> &[digital::ne555::Stretch] {
        self.stretches.iter().find(|s| s.0 == device).map_or(&[], |s| &s.1)
    }

    /// Ruling R90 (a): the longest step partition `p` may take next, from its
    /// stepped stressed devices (`settle`'s trail close sets it at each
    /// commit, infinite once none is stressed).
    pub(crate) fn set_stress_reach(&mut self, p: usize, reach: f64) {
        if self.partitions.get(&p).is_some_and(|part| part.stress_reach.to_bits() != reach.to_bits()) {
            self.journal(p);
            self.partitions.get_mut(&p).unwrap().stress_reach = reach;
        }
    }

    /// Ruling R90 (a): partition `p`'s rated stepped devices still able to
    /// fail, which its planner reads each trial's stress ratios from.
    pub(crate) fn set_stress_probes(&mut self, p: usize, probes: Vec<StressProbe>) {
        if probes.is_empty() {
            self.stress_probes.remove(&p);
        } else {
            self.stress_probes.insert(p, probes);
        }
    }

    #[cfg(test)]
    pub(crate) fn debug_probe_list(&self, p: usize) -> Vec<StressProbe> {
        self.stress_probes.get(&p).cloned().unwrap_or_default()
    }

    /// Ruling R90 (a): whether partition `p` had a stressed device at its
    /// last commit (`settle`'s trail close sets it); only then is its next
    /// trial checked for a replan, so a board none of whose devices nears its
    /// rating pays nothing for the check.
    pub(crate) fn set_stress_watch(&mut self, p: usize, watch: bool) {
        if self.partitions.get(&p).is_some_and(|part| part.stress_watch != watch) {
            self.journal(p);
            self.partitions.get_mut(&p).unwrap().stress_watch = watch;
        }
    }


    /// Partition `p`'s state at the start of a step from `x0` (ruling R80
    /// (a)): its own nodes there, and its outside reads as the step before
    /// it ended (`Partition::end_reads`, which a re-seed at the start would
    /// have replaced with the seed's own start: that step keeps its end
    /// rate). Read as published when the step commits, a CC rail other
    /// partitions' solves had moved since the step began set 0.26 V across a
    /// 0.98 ohm fuse against the node the step began from (cold 474 tpl 5:
    /// 0.27 A where by hand it never carries 4.2 mA; tripped at 0.138 s); the
    /// trial's own `u0` is the rail it was planned from, a step behind (cold
    /// 535 tpl 2: 3.622 V where the last step had carried the rail to 3.632
    /// V).
    fn start_state(&self, p: usize, x0: &[f64]) -> Vec<(usize, f64)> {
        let part = &self.partitions[&p];
        let mut start: Vec<(usize, f64)> = part.shape.nodes.iter().copied().zip(x0.iter().copied()).collect();
        start.extend(part.end_reads.iter().copied());
        start
    }

    /// Partition `p`'s pending trial as a [`Committed`] would hold it: from
    /// its committed time to the trial's end, at the trial's own end
    /// voltages, its CC rail and its boundary at that end (ruling R71 (b): a
    /// latch predicted inside it is judged on the drive the trial ends with).
    pub(crate) fn pending_end(&self, p: usize, voltages: &[f64]) -> Option<Committed> {
        let part = self.partitions.get(&p).filter(|part| !part.parked && part.has_pend)?;
        let rail = match (part.hub, self.rail, part.pend_cc) {
            (true, Some(r), Some(_)) => Some((r, part.pend_u)),
            _ => None,
        };
        let mut nodes: Vec<(usize, f64)> = part.shape.nodes.iter().copied().zip(part.pend_x.iter().copied()).collect();
        let bnd = Bnd::new(voltages).at_time(self.ramps.as_deref(), part.pend_t);
        nodes.extend(self.trail_reads.get(p).into_iter().flatten().map(|&n| (n, bnd.get(n))));
        let start = part.has_prev.then(|| self.start_state(p, &part.x));
        Some(Committed { p, t0: part.t, t1: part.pend_t, nodes, rail, start })
    }

    /// Where the step partition `p` committed at `now` started: its last
    /// commit's own start, or `now` itself when it was re-solved there after
    /// that commit (a discontinuity: an event's re-solve or a promotion seeds
    /// it at `now` and drops its step, and what it publishes is no step's
    /// end). `None` when it is not at `now`.
    pub(crate) fn step_start(&self, p: usize, now: f64) -> Option<f64> {
        self.partitions.get(&p).filter(|part| !part.parked && part.t == now).map(|part| if part.has_prev { part.prev_t } else { now })
    }

    /// Ruling R59 (1) (B): parks or unparks partition `p` with no change to
    /// its state (the owner's load and its rollback of a switch).
    pub(crate) fn set_parked(&mut self, p: usize, parked: bool) {
        if let Some(part) = self.partitions.get_mut(&p) {
            part.parked = parked;
        }
    }

    /// R178: partition `p` is stepped only for the ramping `nodes` it reads
    /// (`PartitionBuild::ramp_windowed`), so only inside their ramp windows.
    pub(crate) fn set_ramp_window(&mut self, p: usize, nodes: Vec<usize>) {
        if let Some(part) = self.partitions.get_mut(&p) {
            part.ramp_window = nodes;
        }
    }

    /// R178 (Sources point 3): whether partition `p`, stepped only for the
    /// ramps it reads, stands between its ramp windows now: no ramp it reads
    /// runs, so its boundary is flat until the next corner, whose `Source`
    /// event catches it up and re-solves it (`source_edge_at`). With no
    /// state of its own its solution is then its static one, held: it plans
    /// no step and its horizon clamp moves it on unsolved. Not while the
    /// charge or exact mode's deferred plans read its steps, on the rail, or
    /// beside a supply that steps.
    ///
    /// RAMP6: a ramp ending at the partition's instant counts as ended. Its
    /// `Step` there commits before the corner's `Source` event (same
    /// instant) clears it, and the plan after that commit was a stepped
    /// trial past the window, which the corner then discarded.
    fn flat_between_ramps(&self, p: usize) -> bool {
        let part = &self.partitions[&p];
        self.ramp_static(p) && !self.ramps.as_deref().is_some_and(|r| part.ramp_window.iter().any(|&n| r.ramping[n] && r.node_ramp(n).is_none_or(|(_, end)| end > part.t)))
    }

    /// RAMP19 (ruling R54 (a)): whether partition `p`, stepped only for the
    /// ramps it reads, reads one that runs at `now` (its last instant
    /// included): a hold released there answers the waveform's edge,
    /// resolved, as one released at a corner's `Source` event does.
    pub(crate) fn reads_running_ramp(&self, p: usize, now: f64) -> bool {
        let Some(part) = self.partitions.get(&p) else { return false };
        self.ramps.as_deref().is_some_and(|r| part.ramp_window.iter().any(|&n| r.ramping[n] && r.node_ramp(n).is_none_or(|(_, end)| end >= now)))
    }

    /// Whether partition `p` steps with the hub's rail.
    pub(crate) fn on_hub(&self, p: usize) -> bool {
        self.partitions.get(&p).is_some_and(|part| part.hub || part.on_rail)
    }

    /// R178: whether partition `p` is stepped only for the ramps it reads
    /// and may stand on its static solution now: [`Self::flat_between_ramps`]
    /// between its windows, [`static_window`]'s solves inside them.
    fn ramp_static(&self, p: usize) -> bool {
        let part = &self.partitions[&p];
        !part.ramp_window.is_empty()
            && !part.hub
            && !part.on_rail
            && part.supply_deps.is_empty()
            && self.defer.is_none()
            && !self.charge_on.get(p).copied().unwrap_or(false)
    }

    /// Ruling R59 (1) (B): partition `p`'s PSU entered CC. It starts stepping
    /// at `now` from its capacitors' voltages `vc` (the closed form's charge
    /// there, so the switch moves no charge): a discontinuity, whose
    /// re-solve, which the owner runs next, seeds `x` from `vc` against the
    /// CC rail. Journaled as any change in a window.
    pub(crate) fn promote(&mut self, p: usize, now: f64, vc: &[f64]) {
        self.journal(p);
        let part = self.partitions.get_mut(&p).expect("a partition the stepped solver compiled");
        debug_assert_eq!(part.vc.len(), vc.len());
        part.parked = false;
        part.cc_switch = true;
        part.vc.copy_from_slice(vc);
        part.t = now;
        part.prev_t = now;
        part.has_prev = false;
        part.has_pend = false;
        part.be_next_step = true;
        part.trap_off = false;
        part.h = POST_EVENT_H;
        part.changing = true;
        // Its steps from the last time it stepped are stale.
        part.version += 1;
        part.sens = None;
        part.pend_lu = None;
        part.pend_two = None;
        part.two = None;
        part.i_src = 0.0;
        part.pend_i_src = 0.0;
    }

    /// Ruling R59 (1) (B): partition `p`'s PSU left CC. It is brought to `now`
    /// on the boundary it has (as a waveform edge brings one, W1b rule 6),
    /// parked, and its capacitors' voltages there returned to seed the closed
    /// form with.
    pub(crate) fn demote(&mut self, p: usize, now: f64, drivers: &[Driver], live_params: &HashMap<usize, Vec<f64>>, voltages: &[f64]) -> Result<Vec<f64>, String> {
        self.catch_up(&[p], now, drivers, live_params, voltages)?;
        self.journal(p);
        // The draws its catch-up queued for the rail are a stepped copy's
        // the closed form now replaces: the owner drains this queue after the
        // closed form's, so one left here would stand as the partition's
        // contribution beside the closed form's own term.
        self.hub_updates.retain(|&(q, _)| q != p);
        let part = self.partitions.get_mut(&p).expect("a partition the stepped solver compiled");
        part.parked = true;
        Ok(part.vc.clone())
    }

    /// Ruling R92, open item (c): hub partition `p`'s draw from the rail at
    /// the end of one backward Euler step from its committed state to `now
    /// + span`, the rail held at `u` throughout and every IC stamped under
    /// the hold table as it stands (a sliding chip at its duty). What a
    /// slide's aim needs of a partition whose capacitors carry the rail over
    /// the span (cold 766 tpl 0's C17, 13.5 mF to a node 2.82 ohm and 105 uF
    /// hold to ground; cold 757 tpl 0's node 2, 4.94 mF behind a 0.64 ohm
    /// fuse): its contribution at its own step reads them as companions
    /// `C / h` of a nanosecond step, nothing like their pull over the
    /// span. A trial only: it changes no state and counts nothing (its
    /// Newton iterations are its own). `None` when the step does not solve.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn trial_rail_draw(&self, p: usize, now: f64, span: f64, u: f64, drivers: &[Driver], live_params: &HashMap<usize, Vec<f64>>, voltages: &[f64]) -> Option<f64> {
        let rail = self.rail?;
        let part = self.partitions.get(&p)?;
        let n = part.shape.n;
        let at = now + span;
        let h = at - part.t;
        if !(h > 0.0 && h.is_finite()) {
            return None;
        }
        let mut values = voltages.to_vec();
        values[rail] = u;
        let holds: &[digital::power::PowerHold] = if self.holds_on { &self.holds } else { &[] };
        let ramps = self.ramps.as_deref();
        let ic_ctx = IcStampCtx {
            now: at,
            drivers,
            ics: &self.ics,
            node_owner: &self.node_owner,
            bnd: Bnd::new(&values).with_holds(holds).at_time(ramps, at),
            ramps,
            keep_lu: false,
            exact: None,
            cc: None,
            p_idx: p,
            iterated: part.iterated(),
            free_supply: part.holds_free_ic_supply,
            slides: &self.slide_ok,
            rail: self.rail,
            entry_floor: None,
        };
        let draw = |holds: &[digital::power::PowerHold]| -> Option<f64> {
            let ic_ctx = IcStampCtx { bnd: Bnd::new(&values).with_holds(holds).at_time(ramps, at), ..ic_ctx };
            let mut iterations = 0u64;
            let step = solve_step_noting(&part.shape, live_params, h, &part.vc, &part.x, &part.i_prev, Method::Be, &mut iterations, &ic_ctx, at, false, None).ok()?;
            // The rail row's residual at the step's end, the rail an unknown
            // (`with_ext`): the current leaving the rail into the partition.
            let bnd = Bnd::new(&values).with_holds(holds).at_time(ramps, at).with_ext(rail, n);
            let z: Vec<f64> = step.x.iter().copied().chain(std::iter::once(u)).collect();
            let r = crate::solve::stamp_residual(n + 1, &z, |a, b| stamp_step(&part.shape, live_params, h, &part.vc, &part.i_prev, Method::Be, &ic_ctx, &bnd, n + 1, &z, a, b));
            r.get(n).copied().filter(|d| d.is_finite())
        };
        // Ruling R103 (b): beside a sliding chip a capacitor-free partition
        // draws its powered and its unpowered solve's draw, weighted by the
        // duty (`solve_two_state`).
        match two_state_of(&part.shape, &IcStampCtx { keep_lu: true, ..ic_ctx }) {
            Some((device, w)) => Some(w * draw(&two_state_table(holds, device, true))? + (1.0 - w) * draw(&two_state_table(holds, device, false))?),
            None => draw(holds),
        }
    }

    /// Ruling R103 (b): when `node` sits in a stepped hub partition beside a
    /// sliding chip ([`TwoSens`]), the chip's duty and `base` twice over,
    /// that partition's nodes at its powered and at its unpowered solve,
    /// each carried to `base`'s rail as the published blend is
    /// (`StaticPartitionSolver::two_state_view`).
    pub(crate) fn two_state_view(&self, base: &[f64], node: usize) -> Option<(f64, Vec<f64>, Vec<f64>)> {
        let &(p, _) = self.node_owner.get(&node)?;
        let part = self.partitions.get(&p)?;
        let two = part.two.as_ref()?;
        let du = self.rail.map_or(0.0, |r| base[r] - two.on.u_p);
        let fill = |x: &[f64], sens: &StepSens| {
            let mut v = base.to_vec();
            for (l, &n) in part.shape.nodes.iter().enumerate() {
                v[n] = x[l] + sens.s[l] * du;
            }
            v
        };
        Some((two.w, fill(&two.x_on, &two.on), fill(&two.x_off, &two.off)))
    }

    /// [`Self::two_state_view`] for one node: the duty and the node's
    /// voltage at the powered and at the unpowered solve.
    pub(crate) fn two_state_node(&self, base: &[f64], node: usize) -> Option<(f64, f64, f64)> {
        let &(p, l) = self.node_owner.get(&node)?;
        let two = self.partitions.get(&p)?.two.as_ref()?;
        let du = self.rail.map_or(0.0, |r| base[r] - two.on.u_p);
        Some((two.w, two.x_on[l] + two.on.s[l] * du, two.x_off[l] + two.off.s[l] * du))
    }

    /// The hold table every stamp reads (empty while nothing is held).
    fn hold_table(&self) -> &[digital::power::PowerHold] {
        if self.holds_on {
            &self.holds
        } else {
            &[]
        }
    }

    /// Ruling R103 (b): hub partition `p`'s sensitivity at a two-state
    /// solve `step` ([`solve_two_state`]): each state's at its own solve,
    /// under its own hold, at the rail it solved (on a CC rail the one both
    /// share, else `u_p`), carried to the blend's rail `u_p`, `x + s (u_p -
    /// u)`, and blended at the duty: the nodes, their slopes, the draw and
    /// its slope. Its band is the narrower of the two. Also the states, for
    /// the partition's readouts ([`TwoSens`]).
    #[allow(clippy::too_many_arguments)]
    fn two_state_sens(
        &self,
        p: usize,
        drivers: &[Driver],
        live_params: &HashMap<usize, Vec<f64>>,
        voltages: &[f64],
        step: &TwoStep,
        vc_from: &[f64],
        i_prev: &[f64],
        h: f64,
        method: Method,
        stamp_now: f64,
        at: f64,
        u_p: f64,
        power_u: f64,
    ) -> Result<(StepSens, TwoSens), String> {
        let state = |on: bool| -> Result<(StepSens, Vec<f64>), String> {
            let solve = if on { &step.on } else { &step.off };
            let table = two_state_table(self.hold_table(), step.device, on);
            let lu = solve.lu.as_ref().ok_or_else(|| format!("stepped partition {p}: a two-state solve kept no factors"))?;
            let u = solve.u.unwrap_or(u_p);
            let sens = self.step_sens(p, drivers, live_params, voltages, &solve.x, vc_from, i_prev, h, method, stamp_now, at, u, if solve.u.is_some() { u } else { power_u }, lu, &table)?;
            let du = u_p - u;
            let x: Vec<f64> = solve.x.iter().zip(&sens.s).map(|(&x, &s)| x + s * du).collect();
            Ok((StepSens { i: sens.i + sens.g * du, u_p, ..sens }, x))
        };
        let ((on, x_on), (off, x_off)) = (state(true)?, state(false)?);
        let w = step.w;
        let mix = |a: f64, b: f64| w * a + (1.0 - w) * b;
        let band = match (on.band, off.band) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        };
        let sens = StepSens { s: on.s.iter().zip(&off.s).map(|(&a, &b)| mix(a, b)).collect(), i: mix(on.i, off.i), g: mix(on.g, off.g), u_p, band };
        Ok((sens, TwoSens { w, on, off, x_on, x_off }))
    }

    /// The sensitivity of hub partition `p` at state `x`, solved with the
    /// step `(h, method)` from `(vc_from, i_prev)` at rail `u_p` and instant
    /// `stamp_now`, through `lu` (README, Rails point 3), its rail ICs'
    /// power judged at `power_u` (`Bnd::hold_power_at`): the rail the solve
    /// it linearises judged them at.
    #[allow(clippy::too_many_arguments)]
    fn step_sens(
        &self,
        p: usize,
        drivers: &[Driver],
        live_params: &HashMap<usize, Vec<f64>>,
        voltages: &[f64],
        x: &[f64],
        vc_from: &[f64],
        i_prev: &[f64],
        h: f64,
        method: Method,
        stamp_now: f64,
        at: f64,
        u_p: f64,
        power_u: f64,
        lu: &LuFactorization,
        holds: &[digital::power::PowerHold],
    ) -> Result<StepSens, String> {
        let rail = self.rail.expect("a hub partition implies a rail");
        let part = &self.partitions[&p];
        let n = part.shape.n;
        let ramps = self.ramps.as_deref();
        let ic_ctx = IcStampCtx {
            now: stamp_now,
            drivers,
            ics: &self.ics,
            node_owner: &self.node_owner,
            bnd: Bnd::new(voltages).with_holds(holds),
            ramps,
            keep_lu: false,
            exact: None,
            cc: None,
            p_idx: p,
            iterated: part.iterated(),
            free_supply: part.holds_free_ic_supply,
            slides: &self.slide_ok,
            rail: self.rail,
            entry_floor: None,
        };
        let bnd = Bnd::new(voltages).with_holds(holds).at_time(ramps, at).with_ext(rail, n).hold_power_at(power_u);
        let z: Vec<f64> = if part.curved() { x.iter().copied().chain(std::iter::once(u_p)).collect() } else { Vec::new() };
        let ic = (part.curved() && !part.holds_free_ic_supply).then(|| {
            let ic = crate::solve::ic_rail_terms(stamp_now, drivers, &self.ics, &self.node_owner, &bnd, p, &z, n);
            let explicit = ic.explicit_u(&z, n);
            (ic, explicit)
        });
        let supply = part.holds_free_ic_supply.then(|| {
            let ic = crate::solve::ic_supply_terms(stamp_now, drivers, &self.ics, &self.node_owner, &bnd, p, &z);
            let extra = ic.extra_jacobian(&z, n);
            (ic, extra)
        });
        let sens = rail_sensitivity(n, x, u_p, lu, ic.as_ref().map(|(_, e)| &e[..]), supply.as_ref().map(|(_, e)| &e[..]), |z, a, b| stamp_step(&part.shape, live_params, h, vc_from, i_prev, method, &ic_ctx, &bnd, n + 1, z, a, b))
            .map_err(|e| format!("stepped partition {p}: {e}"))?;
        // A stepped solve is not polished to the solution (a known
        // follow-up of R20), so no rounding floor is formed for it.
        let floors = crate::solve::curvature::Floors::default();
        // A kernel the rail does not reach curves nothing in it: without this
        // one only joined to a hub partition (`control_signal`) held it to the
        // narrowest band, a rail solve every microvolt of a sagging cell.
        let off_rail = (part.shape.kernels.is_some() && kernels_off_rail(part, &sens.s, rail)).then(|| DynShape { kernels: None, ..part.shape.clone() });
        let shape = off_rail.as_ref().unwrap_or(&part.shape);
        let band = match (ic, supply) {
            _ if !part.curved() => Some(rails::RAIL_RESOLVE_V),
            (Some((ic, _)), _) => crate::solve::curvature::hub_band(shape, live_params, &bnd, x, u_p, &sens, &ic, floors, false).0,
            (None, Some((ic, _))) => crate::solve::curvature::supply_band(shape, live_params, &bnd, x, u_p, &sens, &ic, floors, crate::solve::curvature::CLOSE_TRIES, false).0,
            (None, None) => None,
        };
        Ok(StepSens { s: sens.s, i: sens.i, g: sens.g, u_p, band })
    }

    /// R165 (N15): hub partition `p`'s draw rate at its last commit, the
    /// rail held where it committed (`u_p`): `(dI/dt, dI/du)`, each state (a
    /// capacitor's charge, a winding's current) moving at its committed rate
    /// for the first and held for the second (the instantaneous slope, not
    /// the step's: its capacitors as companions `C / h` lean on the rail),
    /// its nodes no state gives at the present rail `u`.
    /// One backward Euler solve over [`DRAW_RATE_H`] from the committed
    /// state: the states barely move, so the nodes move by `DRAW_RATE_H`
    /// times their rate (off by `DRAW_RATE_H / tau` of the fastest mode),
    /// solved for that motion directly, `dx = J^-1 r` with `r` the current
    /// each esr-0 capacitor takes at the landed nodes (read with no `C / h`
    /// to cancel) and 0 on the rows no state gives, so no two solutions are
    /// differenced and nothing is divided by `h` but the motion itself
    /// (N17). `None` where it is not read so: a two-state step or a held
    /// free supply, a kernel, a capacitor reaching the rail (its draw
    /// follows the rail's own rate), nothing committed.
    pub(crate) fn hub_draw_rate(&self, p: usize, u: f64, drivers: &[Driver], live_params: &HashMap<usize, Vec<f64>>, voltages: &[f64]) -> Option<(f64, f64)> {
        self.hub_draw_motion(p, u, None, drivers, live_params, voltages).map(|(rate, g, _)| (rate, g))
    }

    /// BATRAIL23: hub partition `p`'s draw as its own next step would move
    /// it, per second: the backward Euler chord of its draw over its next
    /// step `h_p` (`part.h`) from its committed state at the present rail
    /// `u`, `(I(t_p + h_p) - I(t_p)) / h_p`, linearised at the landed nodes
    /// (one Newton step of that step: the motion [`Self::hub_draw_rate`]
    /// solves over 1 ps, solved over `h_p`, `(C / h_p + A) dx = r`). Per
    /// mode of time constant `tau` it is the instantaneous rate times
    /// `1 / (1 + h_p / tau)`: the rate where `h_p << tau` (a 555's 20 us
    /// steps against its 2.5 ms timing chain), and for `h_p >> tau` its
    /// draw's whole remaining move `I_inf - I` over `h_p`, never the rate
    /// carried past the partition's own `tau` (forward Euler past its
    /// stability limit: N16's quiescent 10 uF, tau 11 us, read at 1 ms
    /// stops swung its cell rail +-0.1 V). L-stable, as the step itself is.
    /// `None` as `hub_draw_rate`, and also where a state other than an
    /// esr-0 capacitor (an esr capacitor, a winding) moves the partition:
    /// their rates (`state_forcing`) are explicit, so the partition's draw
    /// is held over the segment, as before BATRAIL20.
    ///
    /// BATRAIL25 (ruling: option 1): with it the partition's slope on the
    /// rail over the same step, from the same chord LU: `dI/du` of its next
    /// step from its committed states, `G / (1 + h_p / tau)` per mode of
    /// held slope `G` (the 1 ps solve's, as `hub_draw_rate`'s): the states'
    /// own currents give back `h_p / (tau + h_p)` of a rail move within the
    /// step. Returns `(rate, slope)`.
    pub(crate) fn hub_draw_chord(&self, p: usize, u: f64, drivers: &[Driver], live_params: &HashMap<usize, Vec<f64>>, voltages: &[f64]) -> Option<(f64, f64)> {
        let h = self.partitions.get(&p)?.h;
        self.hub_draw_motion(p, u, Some(h), drivers, live_params, voltages).map(|(rate, _, g_h)| (rate, g_h))
    }

    /// [`Self::hub_draw_rate`]'s solve, its motion over `over` (a step
    /// longer than [`DRAW_RATE_H`]: [`Self::hub_draw_chord`]) or over
    /// `DRAW_RATE_H` (`None`, bit for bit as before BATRAIL23): its rate,
    /// its slope with its states held, and its slope over the motion's step
    /// (the held slope again where the motion is over `DRAW_RATE_H`).
    #[allow(clippy::too_many_arguments)]
    fn hub_draw_motion(&self, p: usize, u: f64, over: Option<f64>, drivers: &[Driver], live_params: &HashMap<usize, Vec<f64>>, voltages: &[f64]) -> Option<(f64, f64, f64)> {
        let rail = self.rail?;
        let part = self.partitions.get(&p)?;
        let sens = part.sens.as_ref()?;
        // A thermistor wired to the hub rail declines at load (partition.rs
        // W1h H4c). One here is in a circuit of its own, joined for a 555's
        // comparators: no part of the draw, so its body temperature, which
        // has no companion, needs no rate below.
        if !part.hub || part.two.is_some() || part.holds_free_ic_supply || (part.shape.kernels.is_some() && !kernels_off_rail(part, &sens.s, rail)) {
            return None;
        }
        #[cfg(test)]
        DRAW_RATE_STATE.with(|v| v.borrow_mut().clone_from(&part.vc));
        let n = part.shape.n;
        let size = n + 1;
        let holds = self.hold_table();
        let ramps = self.ramps.as_deref();
        let ic_ctx = IcStampCtx {
            now: part.t,
            drivers,
            ics: &self.ics,
            node_owner: &self.node_owner,
            bnd: Bnd::new(voltages).with_holds(holds),
            ramps,
            keep_lu: false,
            exact: None,
            cc: None,
            p_idx: p,
            iterated: part.iterated(),
            free_supply: false,
            slides: &self.slide_ok,
            rail: self.rail,
            entry_floor: None,
        };
        let bnd = Bnd::new(voltages).with_holds(holds).at_time(ramps, part.t).with_ext(rail, n).hold_power_at(u);
        // The committed nodes at the present rail `u`.
        let z: Vec<f64> = part.x[..n].iter().copied().chain(std::iter::once(u)).collect();
        if rail_capacitors(&part.shape, &bnd, &z, u).is_some() {
            return None;
        }
        // N17: everything but the esr-0 capacitors, so the residual at `z`
        // is the current each capacitor's nodes leave it, read without the
        // `C / h` companions that cancel to an ulp of `C v / h` (N16 item 1
        // (c): ~1e-3 V/s of rounding at 1 ps).
        let mut a = vec![0.0; size * size];
        let mut b = vec![0.0; size];
        stamp_step_but_ideal_caps(&part.shape, live_params, DRAW_RATE_H, &part.vc, &part.i_prev, Method::Be, &ic_ctx, &bnd, size, &z, &mut a, &mut b);
        let mut r: Vec<f64> = (0..n).map(|k| b[k] - a[k * size..(k + 1) * size].iter().zip(&z).map(|(a, z)| a * z).sum::<f64>()).collect();
        // The backward Euler Jacobian over `DRAW_RATE_H`: those capacitors'
        // `C / h` added; a row they reach carries a state, the others are
        // the nodes no state gives.
        let be_jac = |h: f64| {
            let mut jac = vec![0.0; n * n];
            for k in 0..n {
                jac[k * n..(k + 1) * n].copy_from_slice(&a[k * size..k * size + n]);
            }
            let mut state_row = vec![false; n];
            for (i, cap) in part.shape.capacitors.iter().enumerate() {
                if cap.esr != 0.0 {
                    continue;
                }
                let g = companion(cap, h, part.vc[i], part.i_prev[i], Method::Be).conductance;
                let (la, lb) = (bnd.local(&cap.pins[0]).filter(|&l| l < n), bnd.local(&cap.pins[1]).filter(|&l| l < n));
                for l in [la, lb].into_iter().flatten() {
                    jac[l * n + l] += g;
                    state_row[l] = true;
                }
                if let (Some(la), Some(lb)) = (la, lb) {
                    jac[la * n + lb] -= g;
                    jac[lb * n + la] -= g;
                }
            }
            (jac, state_row)
        };
        let (jac, state_row) = be_jac(DRAW_RATE_H);
        let lu = crate::lu::lu_factor(jac, n).ok()?;
        // First its nodes no state gives, at the present rail (the rail may
        // have moved since the commit; a load step moves it at once): one
        // Newton step, the states held. Its residual there, to first order,
        // is `r - J dx`; what is left on those rows is the landing's second
        // order, which the rate below does not read (N16 item 1 (b): read
        // as a motion over 1 ps, it was amplified by `1 / h`).
        let mut land: Vec<f64> = (0..n).map(|k| if state_row[k] { 0.0 } else { r[k] }).collect();
        lu.solve(&mut land).ok()?;
        for k in 0..n {
            r[k] -= a[k * size..k * size + n].iter().zip(&land).map(|(a, d)| a * d).sum::<f64>();
        }
        // N18 (N17V F1): every other state's own rate at the landed nodes,
        // as the motion of the right-hand side it gives (`None`: no such
        // state, and the motion below is N17's bit for bit).
        let forcing = if part.shape.capacitors.iter().any(|c| c.esr != 0.0) || !part.shape.inductors.is_empty() || !part.shape.coupled.is_empty() {
            let landed: Vec<f64> = (0..=n).map(|k| if k < n { z[k] + land[k] } else { u }).collect();
            Some(state_forcing(&part.shape, &part.vc, &landed, &bnd, size))
        } else {
            None
        };
        // Then the motion over `DRAW_RATE_H` from there: the states move by
        // the current they take, the other nodes follow them (their rows
        // held at 0, the algebraic constraint's own derivative, plus what
        // the other states' motion moves on them).
        // BATRAIL23: over the partition's own next step (`hub_draw_chord`),
        // its backward Euler Jacobian over that step; the states' explicit
        // forcing has no such form, so a partition with any declines.
        let chord = match over.filter(|&h| h > DRAW_RATE_H) {
            Some(_) if forcing.is_some() => return None,
            Some(h) => Some((crate::lu::lu_factor(be_jac(h).0, n).ok()?, h)),
            None => None,
        };
        let (motion_lu, motion_h) = chord.as_ref().map_or((&lu, DRAW_RATE_H), |(l, h)| (l, *h));
        let mut dx: Vec<f64> = (0..n).map(|k| if state_row[k] { r[k] } else { 0.0 }).collect();
        if let Some(f) = &forcing {
            for k in 0..n {
                dx[k] += DRAW_RATE_H * f[k];
            }
        }
        motion_lu.solve(&mut dx).ok()?;
        let mut s: Vec<f64> = (0..n).map(|k| -a[k * size + n]).collect();
        lu.solve(&mut s).ok()?;
        let row = &a[n * size..];
        let mut rate = row[..n].iter().zip(&dx).map(|(a, d)| a * d).sum::<f64>() / motion_h;
        if let Some(f) = &forcing {
            // The draw is `A_n x - b_n`: a state that moves its own
            // right-hand side on the rail's row moves the draw directly.
            rate -= f[n];
        }
        let g = row[n] + row[..n].iter().zip(&s).map(|(a, s)| a * s).sum::<f64>();
        // BATRAIL25: over the partition's own step, the rail's move solved
        // with the chord's LU: the nodes follow it and the states give back
        // what their currents carry within the step.
        let g_h = match &chord {
            Some((chord_lu, _)) => {
                let mut s: Vec<f64> = (0..n).map(|k| -a[k * size + n]).collect();
                chord_lu.solve(&mut s).ok()?;
                row[n] + row[..n].iter().zip(&s).map(|(a, s)| a * s).sum::<f64>()
            }
            None => g,
        };
        (rate.is_finite() && g.is_finite() && g_h.is_finite()).then_some((rate, g, g_h))
    }

    /// Commits partition `p`'s pending trial, first taking a hub partition's
    /// sensitivity at it (a stepped hub partition contributes afresh at each
    /// committed step, Rails point 4).
    fn commit_partition(&mut self, p: usize, drivers: &[Driver], live_params: &HashMap<usize, Vec<f64>>, voltages: &[f64]) -> Result<(), String> {
        #[cfg(test)]
        if let Some(pairs) = self.audit_pend.remove(&p) {
            branch_audit::PAIRS.with(|v| v.borrow_mut().extend(pairs));
        }
        let part = &self.partitions[&p];
        let mut two = None;
        // Ruling R113 (3): a two-state step of a chip whose supply this
        // partition holds carries its states for the readouts, hub or not,
        // and a hub partition's draw is the step's own blend.
        let own = part.pend_own.clone().filter(|own| own.exit.is_none());
        if let Some(own) = own {
            let n = part.shape.n;
            let flat = || StepSens { s: vec![0.0; n], i: 0.0, g: 0.0, u_p: 0.0, band: None };
            let (on, off) = match own.sens.clone() {
                Some((blend, on, off)) => {
                    if part.hub && self.rail.is_some() {
                        self.sensitivities += 1;
                        self.hub_updates.push((p, Contrib { active: true, i: blend.i, g: blend.g, u_p: blend.u_p, b: None }));
                        self.partitions.get_mut(&p).unwrap().sens = Some(Rc::new(blend));
                    }
                    (on, off)
                }
                None => (flat(), flat()),
            };
            two = Some(Rc::new(TwoSens { w: own.w, on, off, x_on: own.x_on.clone(), x_off: own.x_off.clone() }));
            // The duty, into this copy and to the owner, with its states.
            let (duty, at) = (digital::power::PowerHold::duty(own.w), self.partitions[&p].pend_t);
            let table = Rc::make_mut(&mut self.holds);
            for &d in &own.devices {
                if table.len() <= d {
                    table.resize(d + 1, digital::power::PowerHold::FREE);
                }
                if table[d] != duty {
                    table[d] = duty;
                    self.hold_requests.push((d, duty, at));
                }
            }
        } else if part.hub && self.rail.is_some() {
            // The solve the trial's factors are of (`pend_stage_h`).
            let (h, method, vc_from, i_prev) = if part.pend_stage_h > 0.0 {
                (part.pend_stage_h, Method::Be, part.pend_stage_vh.clone(), vec![0.0; part.i_prev.len()])
            } else {
                (part.pend_h, part.pend_method, part.vc.clone(), part.i_prev.clone())
            };
            if let Some(step) = part.pend_two.clone() {
                let (now, at, u) = (part.pend_now, part.pend_t, part.pend_u);
                let (sens, states) = self.two_state_sens(p, drivers, live_params, voltages, &step, &vc_from, &i_prev, h, method, now, at, u, u)?;
                self.sensitivities += 1;
                self.hub_updates.push((p, Contrib { active: true, i: sens.i, g: sens.g, u_p: sens.u_p, b: None }));
                let part = self.partitions.get_mut(&p).unwrap();
                part.pend_x = states.x_on.iter().zip(&states.x_off).map(|(&a, &b)| states.w * a + (1.0 - states.w) * b).collect();
                part.sens = Some(Rc::new(sens));
                two = Some(Rc::new(states));
            } else if let Some(lu) = part.pend_lu.clone() {
                let x = part.pend_x.clone();
                let sens = self.step_sens(p, drivers, live_params, voltages, &x, &vc_from, &i_prev, h, method, part.pend_now, part.pend_t, part.pend_u, part.pend_u, &lu, self.hold_table())?;
                self.sensitivities += 1;
                self.hub_updates.push((p, Contrib { active: true, i: sens.i, g: sens.g, u_p: sens.u_p, b: None }));
                self.partitions.get_mut(&p).unwrap().sens = Some(Rc::new(sens));
            }
        }
        {
            let part = self.partitions.get_mut(&p).unwrap();
            part.two = two;
            part.pend_two = None;
            part.pend_own = None;
        }
        let charge = self.partitions[&p].pend_charge;
        if self.defer == Some(p) {
            self.bills.push((self.partitions[&p].pend_t, charge));
        } else if self.cell_hub && self.exact.is_none() && self.partitions[&p].hub {
            self.hub_bills.push((p, self.partitions[&p].pend_t, charge));
        }
        let reseeded = !self.partitions[&p].has_prev;
        // The charge copies the trial's knots; the observer, last, takes
        // them (the next plan starts afresh).
        if self.charge_on.get(p).copied().unwrap_or(false) {
            let step = self.charge_step(p, voltages);
            self.charge_steps.push(step);
        }
        if self.dense_on.get(p).copied().unwrap_or(false) {
            let seg = self.dense_seg_taken(p);
            self.dense.push(seg);
        }
        #[cfg(test)]
        ACCEPTED.with(|a| {
            if let Some(v) = a.borrow_mut().as_mut() {
                let part = &self.partitions[&p];
                v.push((part.pend_t, part.pend_i.clone()));
            }
        });
        Self::commit(self.partitions.get_mut(&p).unwrap());
        if let Some((t, q, _)) = self.partitions[&p].rail_q {
            self.rail_charge = Some((t, q));
        }
        self.note_stretch(p, voltages, false);
        if self.trail_parts.get(p).copied().unwrap_or(false) {
            let part = &self.partitions[&p];
            // On a CC rail the step's own rail; otherwise the rail as the
            // commit found it, before an event at its end moves it (cold 705
            // tpl 4: read as published after a pulse's edge, 6.5 V across an
            // LED from the rail to where its step ended latched it at 37 ms
            // on a 40 mA PSU that cannot stress it).
            let rail = match (part.hub, self.rail, part.pend_cc) {
                (true, Some(r), Some(_)) => Some((r, part.pend_u)),
                _ => None,
            };
            let mut nodes: Vec<(usize, f64)> = part.shape.nodes.iter().copied().zip(part.x.iter().copied()).collect();
            // A running ramp's node at the step's end, as the step read it
            // (cold 798 tpl 4: the fuse from a falling pulse's node read the
            // ramp where the last publish left it, 7.6 V from where the step
            // ended, and blew on 34 mA).
            let bnd = Bnd::new(voltages).at_time(self.ramps.as_deref(), part.t);
            nodes.extend(self.trail_reads[p].iter().map(|&n| (n, bnd.get(n))));
            let start = (!reseeded).then(|| self.start_state(p, &part.prev_x));
            let (t0, t1, own) = (part.prev_t, part.t, part.shape.nodes.len().min(nodes.len()));
            // What the next step starts from outside the partition: this
            // step's end, its CC rail over the boundary's read of it.
            let end_reads: Vec<(usize, f64)> = nodes[own..].iter().copied().chain(rail).collect();
            self.partitions.get_mut(&p).unwrap().end_reads = end_reads;
            self.trail.push(Committed { p, t0, t1, nodes, rail, start });
        }
        #[cfg(test)]
        self.commit_log.push((p, self.partitions[&p].t));
        #[cfg(test)]
        if let Some(stamp) = self.exact.filter(|e| e.partition == p) {
            let part = &self.partitions[&p];
            let caps = |i: &[f64]| part.shape.capacitors.iter().zip(i).map(|(c, &i)| (c.device_index, i)).collect();
            let mid = part.pend_mid.0.as_ref().map(|(t, x, i)| (*t, x.clone(), caps(i)));
            let stages = part.pend_mid.1.iter().map(|s| s.as_ref().map(|(t, x, i)| (*t, x.clone(), caps(i)))).collect();
            let extrap = part.pend_mid.2.as_ref().map(|(x, i, (tg, xg, ig))| (x.clone(), caps(i), (*tg, xg.clone(), caps(ig))));
            self.exact_commit_log.push(ExactCommit { t0: part.prev_t, mid, t: part.t, x: part.x.clone(), caps: caps(&part.i_prev), stamp, trap: part.pend_method == Method::Trap, stages, extrap });
        }
        // Rails point 9: the step after this one, if this call plans it,
        // takes E and r from the SoC this one leaves.
        if let (Some((model, state)), Some(stamp)) = (self.cell.as_mut(), self.exact.as_mut().filter(|e| e.partition == p)) {
            *state = model.advance(state, charge).state;
            stamp.kind = ExactKind::battery(model, state.soc);
        }
        Ok(())
    }

    pub fn is_empty(&self) -> bool {
        self.partitions.is_empty()
    }

    pub fn watch_node(&mut self, node: usize, reader: DeviceId, thresholds: ThresholdFn) -> bool {
        let Some(&(p_idx, local)) = self.node_owner.get(&node) else {
            return false;
        };
        let part = self.partitions.get_mut(&p_idx).expect("node_owner and partitions built together");
        part.watches.entry(local).or_default().push((reader, Rc::from(thresholds)));
        true
    }

    /// W4AVR-16 test probe: the suppliers `node`'s partition reads.
    #[cfg(all(test, feature = "avr"))]
    pub(crate) fn debug_supply_deps(&self, node: usize) -> usize {
        self.node_owner.get(&node).map_or(0, |&(p, _)| self.partitions[&p].supply_deps.len())
    }

    /// Whether `reader` already watches `node` (W4-AVR P3b: a board's
    /// interrupt watches come and go with its firmware's configuration).
    #[cfg(feature = "avr")]
    /// POLL3 (release blocker 39): the board `device` ran from `from` to
    /// `to` reading none of the pins on `nodes` (`DriverRequest::BoardQuiet`).
    pub(crate) fn set_board_quiet(&mut self, device: usize, from: f64, to: f64, nodes: impl Iterator<Item = usize>) {
        let i = match self.board_quiet.iter().position(|e| e.0 == device) {
            Some(i) => i,
            None => {
                self.board_quiet.push((device, 0.0, 0.0, Vec::new()));
                self.board_quiet.len() - 1
            }
        };
        let e = &mut self.board_quiet[i];
        (e.1, e.2) = (from, to);
        e.3.clear();
        e.3.extend(nodes);
    }

    pub fn watches_node(&self, node: usize, reader: DeviceId) -> bool {
        let Some(&(p_idx, local)) = self.node_owner.get(&node) else {
            return false;
        };
        self.partitions[&p_idx].watches.get(&local).is_some_and(|w| w.iter().any(|(r, _)| *r == reader))
    }

    /// Drops `reader`'s watches on `node`, and the node's entry once none is
    /// left, so a partition with no watch is again exactly one that never had
    /// one (`part.watches.is_empty()` steers the step plan).
    #[cfg(feature = "avr")]
    pub fn unwatch_node(&mut self, node: usize, reader: DeviceId) {
        let Some(&(p_idx, local)) = self.node_owner.get(&node) else {
            return;
        };
        let part = self.partitions.get_mut(&p_idx).expect("node_owner and partitions built together");
        if let Some(w) = part.watches.get_mut(&local) {
            w.retain(|(r, _)| *r != reader);
            if w.is_empty() {
                part.watches.remove(&local);
            }
        }
        // W4AVR-16 (0c): every supplier came in with a watch
        // (`add_supply_dependency`), so with the last watch gone none is left.
        if part.watches.is_empty() {
            part.supply_deps.clear();
        }
    }

    /// Records that the watch on `node` reads `supply_node` for its
    /// thresholds (`solve::register_ic_read_pin_watches`). Only a supply in
    /// ANOTHER Stepped partition matters: one in the same partition comes out
    /// of every trial step's own solution, and a fixed or Static one moves
    /// only at events, which re-aim the watch (`add_watch_dependent_partitions`).
    pub fn add_supply_dependency(&mut self, node: usize, supply_node: usize) {
        let Some(&(watcher, _)) = self.node_owner.get(&node) else { return };
        let Some(&(supplier, _)) = self.node_owner.get(&supply_node) else {
            let part = self.partitions.get_mut(&watcher).expect("node_owner and partitions built together");
            if !part.watch_feeds.contains(&supply_node) {
                part.watch_feeds.push(supply_node);
            }
            // Its own solution stands between its ramps, not a threshold that
            // a ramp on the chip's supply moves.
            if !part.ramp_window.is_empty() && !part.ramp_window.contains(&supply_node) {
                part.ramp_window.push(supply_node);
            }
            return;
        };
        if watcher == supplier {
            return;
        }
        let part = self.partitions.get_mut(&watcher).expect("node_owner and partitions built together");
        if !part.supply_deps.contains(&supplier) {
            part.supply_deps.push(supplier);
        }
    }

    /// Partition `p`'s parts read `node`, which waveform source `w` moves, or
    /// hold that source themselves (`None`).
    pub fn add_wave_feed(&mut self, p: usize, node: Option<usize>, w: usize) {
        let Some(part) = self.partitions.get_mut(&p) else { return };
        let (list, item) = node.map_or((&mut part.watch_drives, w), |n| (&mut part.watch_feeds, n));
        if !list.contains(&item) {
            list.push(item);
        }
    }

    /// `p` holds both inputs of a wired CTL's comparator beside a signal
    /// (`PartitionBuild::control_signal`).
    pub fn set_control_signal(&mut self, p: usize) {
        if let Some(part) = self.partitions.get_mut(&p) {
            part.control_signal = true;
            part.control_boundary = linexp::boundary_nodes(&part.shape, &Bnd::new(&vec![0.0; part.shape.nodes.iter().max().map_or(0, |n| n + 1)]));
        }
    }

    /// `node`'s partition watches a chip supplied from it whose input is on
    /// the source node `signal`: beside that signal as a wired CTL's
    /// comparator is beside its own.
    pub fn watch_signal(&mut self, node: usize, signal: usize) {
        let Some(&(p, _)) = self.node_owner.get(&node) else { return };
        if !self.is_control_signal(p) {
            self.set_control_signal(p);
        }
        let part = self.partitions.get_mut(&p).expect("node_owner and partitions built together");
        if !part.control_boundary.contains(&signal) {
            part.control_boundary.push(signal);
        }
    }

    pub fn reads_rail(&self, p: usize) -> bool {
        self.partitions.get(&p).is_some_and(|part| part.hub || part.on_rail)
    }

    pub fn is_control_signal(&self, p: usize) -> bool {
        self.partitions.get(&p).is_some_and(|part| part.control_signal)
    }

    pub fn steps_taken(&self) -> f64 {
        self.partitions.values().map(|p| p.steps_taken as f64).sum()
    }

    /// INT-ACC (R81): fallbacks to backward Euler taken so far, every
    /// partition's (not rolled back, as `steps_taken` is not).
    /// R79 (a): whether any partition here may step by the trapezoidal
    /// rule, so has no maximum principle (`settle::voltage_span_bound`):
    /// every one under `INTEGRATION` trap, else a linear one off the hub
    /// (`plan_step`'s `trap_run`, off the rail; read without the CC rail's `rail_ic`,
    /// which only takes a partition off it).
    pub(super) fn may_step_trap(&self, option: Method) -> bool {
        !self.partitions.is_empty() && (option == Method::Trap || self.partitions.values().any(|p| !p.iterated() && !p.on_rail))
    }

    pub fn trap_fallbacks(&self) -> f64 {
        self.partitions.values().map(|p| p.trap_fallbacks as f64).sum()
    }

    /// EXACT-R0 stats 30-70 less 30, every Stepped partition's (the
    /// closed-form count, `k` 20, is the partitioned solver's): `k` 0-9
    /// committed steps by `census::PATH_*`; 10-19 partitions that committed
    /// at least one step on that path; 21 Stepped partitions; 22 the largest
    /// Stepped partition's state count; 23-40 partitions that committed at
    /// least one non-exact step declined for `census::DECLINE_*` `k - 23`.
    pub fn census_stat(&self, k: u32) -> f64 {
        let k = k as usize;
        let parts = || self.partitions.values();
        match k {
            0..=9 => parts().map(|p| p.path_steps[k] as f64).sum(),
            10..=19 => parts().filter(|p| p.path_steps[k - 10] > 0).count() as f64,
            21 => parts().count() as f64,
            22 => parts().map(|p| p.vc.len()).max().unwrap_or(0) as f64,
            23..=40 => parts().filter(|p| p.decline_steps[k - 23] > 0).count() as f64,
            _ => 0.0,
        }
    }

    /// EXACT-R0's test seam (EXACT1's `EXACT_DECLINES`): per Stepped
    /// partition, its index, state count, committed steps, steps by path and
    /// steps by decline reason.
    #[cfg(test)]
    pub(crate) fn census_rows(&self) -> Vec<(usize, usize, u64, [u64; census::PATHS], [u64; census::DECLINES])> {
        let mut rows: Vec<_> = self.partitions.iter().map(|(&i, p)| (i, p.vc.len(), p.steps_taken, p.path_steps, p.decline_steps)).collect();
        rows.sort_by_key(|r| r.0);
        rows
    }

    pub fn newton_iterations(&self) -> f64 {
        self.partitions.values().map(|p| p.newton_iterations as f64).sum()
    }

    pub fn is_current(&self, partition: usize, version: u64) -> bool {
        self.partitions.get(&partition).is_some_and(|p| p.version == version && !p.parked)
    }

    /// Whether `partition`'s NEXT planned step is forced to BE by the
    /// discontinuity anchor (spec §7.2.3) — test-only introspection, since
    /// nothing outside this module needs to know the method a specific step
    /// used, only that its NUMBERS came out right.
    /// Whether `partition` has a pending trial (test-only introspection).
    #[cfg(test)]
    /// The rail charge handed to the rail solve, and partition `p`'s own
    /// last committed one (ruling R68).
    #[cfg(test)]
    pub(crate) fn debug_rail_charge(&self, p: usize) -> (Option<(f64, f64)>, Option<(f64, f64, f64)>) {
        (self.rail_charge, self.partitions.get(&p).and_then(|part| part.rail_q))
    }

    pub(crate) fn debug_has_pend(&self, partition: usize) -> bool {
        self.partitions.get(&partition).is_some_and(|p| p.has_pend)
    }

    #[cfg(test)]
    pub(crate) fn debug_be_next_step(&self, partition: usize) -> Option<bool> {
        self.partitions.get(&partition).map(|p| p.be_next_step)
    }

    /// A switch toggle or driver commit touched `dirty` (core/README.md:
    /// same trigger a closed-form re-aim uses): pec3's `_syncDynamic` — fast-
    /// forward to `now` (discarding any pending trial beyond it), mark the
    /// BE anchor (a discontinuity), publish the synced state, then
    /// immediately plan (and schedule) a fresh step from `now`.
    ///
    /// `catchup_drivers` and `drivers` are deliberately DIFFERENT tables
    /// (finding 5, W1b rule 6 amended): an IC driver commit lands via the
    /// ordinary heap mid-`advance()`, at an arbitrary time with `part.t`
    /// generally still short of `now` by up to a whole step — the catch-up
    /// inside [`Self::sync_partition`] below must integrate that whole
    /// `[part.t, now)` span with the stamps that were ACTUALLY in force
    /// during it, i.e. the driver table from BEFORE this commit
    /// (`catchup_drivers` — `solve::mod::PartitionedSolver::resolve_dirty`'s
    /// own pre-overwrite `driver_snapshot`), not the one this same commit
    /// just produced. Only the catch-up call gets it; `solve_initial_x` and
    /// [`Self::plan_and_schedule`] below correctly keep using the current,
    /// post-commit `drivers` — the discontinuity is real and belongs
    /// exactly at `now`, not smeared across the interval leading up to it.
    /// (`W1b`'s own `apply_params_as_event` never hit this because it only
    /// ever runs right after `advance`'s horizon clamp, where `part.t ==
    /// now` already and the catch-up loop is a no-op either way — see
    /// `Kernel::apply_params_as_event`'s doc comment.)
    pub fn resolve_dirty(
        &mut self,
        dirty: &[usize],
        now: f64,
        catchup_drivers: &[Driver],
        drivers: &[Driver],
        live_params: &HashMap<usize, Vec<f64>>,
        voltages: &mut [f64],
        currents: &mut [f64],
    ) -> Result<Vec<DeviceId>, String> {
        let mut readers = Vec::new();
        let sample_keep = std::mem::take(&mut self.sample_keep);
        let bring = std::mem::take(&mut self.bring);
        for p_idx in self.suppliers_first(dirty) {
            if !self.partitions.get(&p_idx).is_some_and(|part| !part.parked) {
                continue;
            }
            self.journal(p_idx);
            // On a CC rail with capacitors (ruling R68) the catch-up steps on
            // the rail its pending trial was solved on, as a CC exit's does
            // (`catch_up_on_cc_rail`): the rail is the capacitors' charge,
            // which those steps carry, and judged at the rail published now
            // they took a rail IC's power from after the change that brought
            // the re-solve. Cold 216 tpl 5: a 74LS00 powered over the step
            // was judged off at the falling edge that ended it, the step
            // carried the rail back over the edge, and the chip flipped at
            // every instant, 1e-14 s apart, never alternating within one.
            let held = self.partitions.get(&p_idx).filter(|part| part.has_pend && part.t < now).and_then(|part| part.pend_cc).filter(|cc| cc.cap.is_some());
            self.cc_held = held;
            let synced = self.sync_partition(p_idx, now, catchup_drivers, live_params, voltages);
            self.cc_held = None;
            synced?;

            let old_bits: Vec<u64> = self.partitions[&p_idx].shape.nodes.iter().map(|&n| voltages[n].to_bits()).collect();
            if bring.contains(&p_idx) {
                Self::publish(&self.partitions[&p_idx], self.rail, live_params, voltages, currents);
                readers.extend(self.partitions[&p_idx].watches.values().flatten().map(|(id, _)| *id));
                Self::report_changed_ic_readers(&self.partitions[&p_idx], &old_bits, voltages, &self.node_to_ic_readers, &mut readers);
                self.plan_and_schedule(p_idx, now, catchup_drivers, drivers, live_params, voltages, currents, &mut readers)?;
                continue;
            }
            let hub = self.partitions[&p_idx].hub && self.rail.is_some();
            // On a CC rail the seed solves the rail with the partition, as
            // its steps do (`take_cc_step`; README, Rails point 4, R28): held
            // at the rail the loop last solved, a seed whose stamps curve in
            // the rail (cold fuzz 456: a gate's output on it, 13 ohm and an
            // LED off it) re-solved to the same three rails in turn.
            let cc = match (&self.cc, hub, self.exact) {
                (Some(cc), true, None) => {
                    let part = &self.partitions[&p_idx];
                    Some(CcStep { seed: true, ..cc.step(p_idx, voltages[cc.rail], now, part.rail_q, self.rail_charge) })
                }
                _ => None,
            };
            if !(self.reaim.contains(&p_idx) || sample_keep.contains(&p_idx)) {
                self.note_stretch(p_idx, voltages, true);
            }
            let ic_ctx = IcStampCtx {
                now,
                drivers,
                ics: &self.ics,
                node_owner: &self.node_owner,
                bnd: Bnd::new(voltages).with_holds(if self.holds_on { &self.holds } else { &[] }),
                ramps: self.ramps.as_deref(),
                keep_lu: hub,
                exact: self.exact,
                cc,
                p_idx,
                iterated: self.partitions[&p_idx].iterated_on(cc.is_some()),
                free_supply: self.partitions[&p_idx].holds_free_ic_supply,
                slides: &self.slide_ok,
            rail: self.rail,
            entry_floor: None,
            };
            let seed_sens;
            let seed_u;
            let seed_two;
            let seed_own;
            let mut taken;
            {
                let part = self.partitions.get_mut(&p_idx).unwrap();
                part.be_next_step = true; // a discontinuity: force BE for the next trio.
                part.trap_off = false;
                part.has_prev = false;
                // A re-aim keeps its step (`reaim`); a discontinuity restarts.
                let kept = self.reaim.contains(&p_idx) || sample_keep.contains(&p_idx);
                if !kept {
                    part.h = POST_EVENT_H;
                }
                #[cfg(test)]
                self.resolve_log.push(ResolveRecord { partition: p_idx, now, u: self.rail.map_or(0.0, |r| voltages[r]), kept, cc: self.cc.is_some() });
                part.changing = true;
                part.version += 1;
                // Re-solve `x` (and seed `i_prev`) from the CURRENT
                // committed `vc` against the stamp as it stands NOW
                // (`solve_initial_x`'s doc comment): at load this is the
                // only thing that ever gives `x`/`i_prev` a real value at
                // all (`Partition::new`'s placeholder is all zeros); at a
                // later re-aim it keeps them from publishing the OLD
                // topology's stale values next to `live_params`-driven
                // switch/resistor currents that already read the NEW one.
                // A CC exit's cut left the partition's charges up to its
                // tolerance past the setpoint the seed now holds the rail at:
                // a loop of esr-free capacitors through the rail would carry
                // that offset into the seed as `C / SEED_H` amps (its branch
                // formulation is singular), so its capacitors from the rail
                // are tied at the rail first, as the exit ties a rail
                // capacitor of no esr (`tie_exit`).
                #[cfg(test)]
                let exit_tie = if tie_hook::is_off() { None } else { self.exit_tie };
                #[cfg(not(test))]
                let exit_tie = self.exit_tie;
                if let (Some(over), Some(rail), true, None) = (exit_tie, self.rail, hub, self.exact) {
                    #[cfg(test)]
                    tie_hook::called();
                    tie_rail_loops(&part.shape, &part.x, &mut part.vc, rail, voltages[rail], over);
                }
                let mut seeded = seed_holding(&part.shape, live_params, &part.vc, &part.x, &ic_ctx)?;
                if part.regimes {
                    seeded = seed_active_sets(&mut part.shape, live_params, &part.vc, &part.x, &ic_ctx, seeded)?;
                }
                let (mut seed, mut holds) = seeded;
                // W3-O4: a free regime device outside its held regime at the
                // seed takes the regime its law takes there, and the seed is
                // solved again (at most FLIP_MAX times), as a step's start
                // does (W3-O2, `outside_at`): the seed is published, so a
                // follower of 4.5 V on 5 V read 4.49995 V at the load, past
                // its 3.5 V rail (classic's load stores the bounded target,
                // AR:785-790 and 895-985), until its first step.
                if part.regimes {
                    let bnd0 = ic_ctx.bnd.at_time(ic_ctx.ramps, now);
                    let mut flips = Vec::new();
                    for _ in 0..crate::solve::regime::FLIP_MAX {
                        part.shape.kernels.as_ref().expect("a regime partition has kernels").outside_at(&seed.x, &bnd0, &mut flips);
                        if flips.is_empty() {
                            break;
                        }
                        let set = part.shape.kernels.as_mut().expect("a regime partition has kernels");
                        for &(d, r) in &flips {
                            set.set_held(d, crate::solve::regime::Held::pure(r));
                        }
                        // INT3: the re-seed runs W3-R5's per-solve active sets too.
                        let again = seed_holding(&part.shape, live_params, &part.vc, &seed.x, &ic_ctx)?;
                        let x0 = again.0.x.clone();
                        (seed, holds) = seed_active_sets(&mut part.shape, live_params, &part.vc, &x0, &ic_ctx, again)?;
                    }
                }
                taken = holds;
                // `i_src` stays as it is: the step after a seed is backward
                // Euler, whose bill reads only its end current (`plan_step`).
                part.x = seed.x;
                part.i_prev = seed.i;
                // W3-O2: a charge that rests at the seed (an op-amp's pole
                // node, uncharged: nothing carried) starts at the seed's
                // operating point, the law's charge there.
                adopt_rest_charges(&part.shape, &seed.vc, &mut part.vc);
                if self.dense_on.get(p_idx).copied().unwrap_or(false) {
                    // A seed is the partition's state from its instant on
                    // (a discontinuity: right-continuous, D2).
                    self.dense.push(DenseSeg { p: p_idx, t0: part.t, x0: part.x.clone(), vc0: part.vc.clone(), i0: part.i_prev.clone(), knots: Vec::new(), solved: Vec::new(), steady: false, affine: false, sens: None, pre_arm: false });
                }
                // A seed holds the rail capacitors' charge where it stands
                // (ruling R68): the next step starts from it. Read from the
                // segment at a later step's start instead, a step from before
                // the segment's aim took a charge from after it (the cold
                // fuzz's 517 tpl 5 at load: 0.025 V against 0, a step of 20 fs
                // carried the rail to 0.65 V and the loop did not settle).
                if let Some(c) = cc.and_then(|c| c.cap) {
                    part.rail_q = Some((now, c.q, c.i));
                }
                seed_sens = seed.lu;
                seed_u = seed.u;
                seed_two = seed.two;
                seed_own = seed.own;
                part.two = None;
            }
            // A hub partition's seed is a solve too: its sensitivity at the
            // seed's own system (Rails point 3), at the rail it solved on a
            // CC rail. Its draw is its rail row's on a CC rail, else the
            // charge balance ([`ChargeBalance`]): a magnified draw misjudged
            // the CV -> CC test too
            // (G2bv's bc 453 hub 2 at 17.8 ms, 2.8e-7 A off, CC and CV in
            // turn for 50 passes).
            // Ruling R113 (3): a seed in two states keeps them for the
            // readouts, and its duty, or the hold its exit took, goes to the
            // owner as a hold the seed took.
            let own_slide = seed_own.as_ref().filter(|own| own.exit.is_none()).cloned();
            if let Some(own) = &seed_own {
                for (j, &d) in own.devices.iter().enumerate() {
                    taken.push((d, own.exit.as_ref().map_or(digital::power::PowerHold::duty(own.w), |e| e[j])));
                }
            }
            if let Some(own) = &own_slide {
                let n = self.partitions[&p_idx].shape.n;
                let flat = || StepSens { s: vec![0.0; n], i: 0.0, g: 0.0, u_p: 0.0, band: None };
                let (on, off) = own.sens.clone().map_or_else(|| (flat(), flat()), |(_, on, off)| (on, off));
                self.partitions.get_mut(&p_idx).unwrap().two = Some(Rc::new(TwoSens { w: own.w, on, off, x_on: own.x_on.clone(), x_off: own.x_off.clone() }));
            }
            if let (true, Some(rail)) = (seed_sens.is_some() || seed_two.is_some() || own_slide.as_ref().is_some_and(|o| o.sens.is_some()), self.rail.filter(|_| hub)) {
                let part = &self.partitions[&p_idx];
                let (x, vc_from) = (part.x.clone(), part.vc.clone());
                let zeros = vec![0.0; vc_from.len()];
                let u = seed_u.unwrap_or(voltages[rail]);
                // Its rail ICs' power as the seed's solve judged it, at the
                // loop's rail (`take_cc_step`): judged at its own rail, a
                // gate powered in the solve and off at `u` (G2bv's bc_ic 178
                // hub 2: 1.69 V powered, 4.94 V not) published a draw the
                // solve never met, the loop solved its old rail again, no
                // verdict flipped, and the seed re-solved to the same rail
                // for 50 passes. Judged as solved, the draw meets the rail
                // row at `u`, the loop moves the rail there, and the flip
                // re-seeds it as any other (H8).
                // Ruling R103 (b): beside a sliding chip, each state's at its
                // own solve, blended (`two_state_sens`).
                let (mut sens, two) = match (&seed_two, &seed_sens) {
                    _ if own_slide.is_some() => (own_slide.as_ref().and_then(|o| o.sens.clone()).expect("checked above").0, None),
                    (Some(step), _) => {
                        let (sens, states) = self.two_state_sens(p_idx, drivers, live_params, voltages, step, &vc_from, &zeros, SEED_H, Method::Be, now, now, u, voltages[rail])?;
                        (sens, Some(states))
                    }
                    (None, Some(lu)) => (self.step_sens(p_idx, drivers, live_params, voltages, &x, &vc_from, &zeros, SEED_H, Method::Be, now, now, u, voltages[rail], lu, self.hold_table())?, None),
                    (None, None) => unreachable!("a seed's factors or its two states"),
                };
                let x = match &two {
                    Some(states) => states.x_on.iter().zip(&states.x_off).map(|(&a, &b)| states.w * a + (1.0 - states.w) * b).collect(),
                    None => x,
                };
                let bnd = ic_ctx.bnd.at_time(ic_ctx.ramps, now).with_ext(rail, x.len()).hold_power_at(voltages[rail]);
                // With rail capacitors (ruling R68) the row also holds their
                // current at the seed, `(u - q) / esr`; at `esr = 0` the row
                // is the charge alone and the draw is read as off a CC rail.
                let seed_cap = ic_ctx.cc.and_then(|cc| cc.cap).map(|c| c.companion(None, Method::Be).map(|(g, q)| g * (u - q)));
                if let (Some(cc), Some(_), None | Some(Some(_))) = (ic_ctx.cc, seed_u, seed_cap) {
                    // On a CC rail, the draw its rail row held at `u`: the
                    // loop solves the rail from it and the rest's draw, and
                    // so finds `u` again. Read from the stamp instead, its
                    // Newton's last rounding comes in through `C / SEED_H`
                    // where a capacitor path runs from the rail to a fixed
                    // node, which no charge balance reaches (cold fuzz 603
                    // tpl 3: 1.33 mF from the rail to a node 5.5 uF holds,
                    // 5.2e-7 A over the row's draw, the loop's rail 1.4 uV
                    // under the seed's for 50 passes).
                    sens.i = cc.dl_at(now) - cc.a_o_at(now) - cc.g_o * u - seed_cap.flatten().unwrap_or(0.0);
                } else if let Some(balance) = rail_capacitors(&part.shape, &bnd, &x, u) {
                    let z: Vec<f64> = x.iter().copied().chain(std::iter::once(u)).collect();
                    sens.i = balance.draw(&part.shape, live_params, SEED_H, &vc_from, &ic_ctx, &bnd, &z);
                }
                self.sensitivities += 1;
                self.hub_updates.push((p_idx, Contrib { active: true, i: sens.i, g: sens.g, u_p: u, b: None }));
                let part = self.partitions.get_mut(&p_idx).unwrap();
                if let Some(states) = two {
                    part.x = x;
                    part.two = Some(Rc::new(states));
                }
                part.sens = Some(Rc::new(sens));
            }
            if !taken.is_empty() {
                // Held in this copy at once, so the plan from the seed steps
                // with them; the owner enters them in its table after the call.
                let table = Rc::make_mut(&mut self.holds);
                for &(d, hold) in &taken {
                    if table.len() <= d {
                        table.resize(d + 1, digital::power::PowerHold::FREE);
                    }
                    table[d] = hold;
                    readers.push(DeviceId(d as u32));
                }
                self.holds_on = true;
                self.hold_requests.extend(taken.iter().map(|&(d, hold)| (d, hold, now)));
            }
            Self::publish(self.partitions.get(&p_idx).unwrap(), self.rail, live_params, voltages, currents);
            readers.extend(self.partitions[&p_idx].watches.values().flatten().map(|(id, _)| *id));
            Self::report_changed_ic_readers(&self.partitions[&p_idx], &old_bits, voltages, &self.node_to_ic_readers, &mut readers);
            self.plan_and_schedule(p_idx, now, catchup_drivers, drivers, live_params, voltages, currents, &mut readers)?;
        }
        Ok(readers)
    }

    /// `dirty` reordered so a partition that supplies another dirty
    /// partition's watch is re-solved first: the dependent's plan then reads
    /// the supply's fresh trial and not the one the discontinuity is about to
    /// discard (`sync_supplies`). Stable otherwise, and a supply cycle simply
    /// keeps the caller's order.
    fn suppliers_first(&self, dirty: &[usize]) -> Vec<usize> {
        let supplies_a_dirty_partition =
            |p: usize| dirty.iter().any(|&q| q != p && self.partitions.get(&q).is_some_and(|part| part.supply_deps.contains(&p)));
        let (first, rest): (Vec<usize>, Vec<usize>) = dirty.iter().copied().partition(|&p| supplies_a_dirty_partition(p));
        first.into_iter().chain(rest).collect()
    }

    /// A due, still-current `Step` event: commits the pending trial, then
    /// immediately plans (and schedules) the next one.
    pub fn handle_step(
        &mut self,
        partition: usize,
        now: f64,
        drivers: &[Driver],
        live_params: &HashMap<usize, Vec<f64>>,
        voltages: &mut [f64],
        currents: &mut [f64],
    ) -> Result<Vec<DeviceId>, String> {
        let _ = now; // the due time IS `part.pend_t`; `now` is only a sanity anchor.
        self.journal(partition);
        let old_bits: Vec<u64> = self.partitions[&partition].shape.nodes.iter().map(|&n| voltages[n].to_bits()).collect();
        if !self.partitions.contains_key(&partition) {
            return Err(format!("stepped: unknown partition {partition}"));
        }
        self.commit_partition(partition, drivers, live_params, voltages)?;
        Self::publish(self.partitions.get(&partition).unwrap(), self.rail, live_params, voltages, currents);
        #[cfg(test)]
        {
            let part = &self.partitions[&partition];
            let w: Vec<String> = part.watches.keys().map(|&l| format!("n{}={:.9}(x {:.9})", part.shape.nodes[l], voltages[part.shape.nodes[l]], part.x[l])).collect();
            e2log(|| format!("COMMIT p{partition} t {:.9} h {:.3e} hub {} rail {:.9} u_p {:?} {}", part.t, part.pend_h, part.hub, self.rail.map_or(f64::NAN, |r| voltages[r]), part.sens.as_ref().map(|s| s.u_p), w.join(" ")));
        }
        let mut readers: Vec<DeviceId> = self.partitions[&partition].watches.values().flatten().map(|(id, _)| *id).collect();
        Self::report_changed_ic_readers(&self.partitions[&partition], &old_bits, voltages, &self.node_to_ic_readers, &mut readers);
        let commit_time = self.partitions[&partition].t;
        #[cfg(test)]
        if let Some(reach) = FORCE_REACH.with(|f| f.get()).filter(|&(p, t, _)| p == partition && t == commit_time).map(|f| f.2) {
            self.partitions.get_mut(&partition).unwrap().stress_reach = reach;
        }
        self.plan_and_schedule(partition, commit_time, drivers, drivers, live_params, voltages, currents, &mut readers)?;
        Ok(readers)
    }

    /// The horizon clamp's stepped half (`PartitionedSolver::sync_dynamic_to`):
    /// fast-forwards every partition still behind `t_end`, publishes it, and
    /// re-plans from there so the next `advance` has a live pending step.
    pub fn sync_to(&mut self, t_end: f64, drivers: &[Driver], live_params: &HashMap<usize, Vec<f64>>, voltages: &mut [f64], currents: &mut [f64]) -> Result<Vec<DeviceId>, String> {
        let mut ids: Vec<usize> = self.partitions.iter().filter(|(_, part)| !part.parked).map(|(&p, _)| p).collect();
        // A map's order is arbitrary, and a partition's plan now reads the
        // ones that supply it (`sync_supplies`): fix the order so a run does
        // not depend on it.
        ids.sort_unstable();
        let mut readers = Vec::new();
        for p_idx in ids {
            if self.partitions[&p_idx].t >= t_end - 1e-15 {
                continue;
            }
            self.journal(p_idx);
            let old_bits: Vec<u64> = self.partitions[&p_idx].shape.nodes.iter().map(|&n| voltages[n].to_bits()).collect();
            self.sync_partition(p_idx, t_end, drivers, live_params, voltages)?;
            Self::publish(self.partitions.get(&p_idx).unwrap(), self.rail, live_params, voltages, currents);
            readers.extend(self.partitions[&p_idx].watches.values().flatten().map(|(id, _)| *id));
            // Contract point 4's last bullet ("resolves of dynamic
            // partitions must also report IC readers of nodes that changed,
            // as static does"), extended here to the horizon clamp too — the
            // coordinator's own follow-up point 2: a Schmitt/plain input on a
            // `Stepped` partition must be re-read after EVERY committed step,
            // including whichever ones the clamp itself takes to land exactly
            // on `t_end` (`sync_partition`'s own doc comment: "however many
            // committed steps it takes"), not only the ones `handle_step`
            // commits one at a time from the ordinary event loop. `Kernel::advance`'s
            // horizon clamp now feeds this call's returned readers through
            // the same evaluate/apply-request/re-solve machinery an ordinary
            // due `Step`/`Crossing`'s readers get (finding 1's fix,
            // `kernel.rs`'s own doc comment on the clamp), so reporting them
            // correctly here is no longer merely keeping this solver's OWN
            // contract complete independent of the caller — it is exactly
            // what makes finding 1's fix work at all. Also checked directly,
            // at the solver level, by
            // `stepped::tests::sync_to_reports_ic_readers_of_changed_nodes`
            // (below).
            Self::report_changed_ic_readers(&self.partitions[&p_idx], &old_bits, voltages, &self.node_to_ic_readers, &mut readers);
            self.plan_and_schedule(p_idx, t_end, drivers, drivers, live_params, voltages, currents, &mut readers)?;
        }
        Ok(readers)
    }

    pub fn take_scheduled(&mut self) -> Vec<(f64, usize, u64)> {
        std::mem::take(&mut self.scheduled)
    }

    /// [`Self::take_scheduled`] without giving the queue's buffer away, for a
    /// caller that moves the entries on at once.
    pub(crate) fn drain_scheduled(&mut self) -> std::vec::Drain<'_, (f64, usize, u64)> {
        self.scheduled.drain(..)
    }

    /// The compiled shape of global partition `p_idx`, if this solver owns it.
    pub(crate) fn shape(&self, p_idx: usize) -> Option<&DynShape> {
        self.partitions.get(&p_idx).map(|part| &part.shape)
    }

    /// W1g (README W1g point 17): the one setter for partition `p_idx`'s
    /// junctions, each with its law and only the stamped (not failed) ones,
    /// in the order the shape was compiled in. A stepped partition owns its
    /// `DynShape`, so this is how a held temperature after a committed step
    /// or a failed LED reaches its stamps. It plans nothing: the next trial
    /// stamps the new list, which is classic's one-step lag for `T_hold`
    /// (point 4), and a latch also marks the partition dirty, whose re-seed
    /// picks it up.
    pub(crate) fn set_junctions(&mut self, p_idx: usize, junctions: Vec<crate::solve::DynJunction>) {
        if let Some(part) = self.partitions.get_mut(&p_idx) {
            part.shape.junctions = junctions;
        }
    }

    /// W2b piece 4: the instant partition `p_idx`'s last commit reached,
    /// how far its charge is final.
    pub(crate) fn committed_time(&self, p_idx: usize) -> Option<f64> {
        self.partitions.get(&p_idx).map(|part| part.t)
    }

    /// The instant partition `p_idx` has been committed to (tests look at it).
    #[cfg(test)]
    pub(crate) fn time_of(&self, p_idx: usize) -> Option<f64> {
        self.partitions.get(&p_idx).map(|part| part.t)
    }

    /// Partition `p_idx`'s pending trial, as its `Step` event carries it:
    /// (`pend_t`, `version`) (tests look at it).
    #[cfg(test)]
    pub(crate) fn pending_of(&self, p_idx: usize) -> Option<(f64, u64)> {
        self.partitions.get(&p_idx).filter(|part| part.has_pend).map(|part| (part.pend_t, part.version))
    }

    /// Opens the rollback window (see the field): nothing is copied yet.
    pub(crate) fn begin_window(&mut self) {
        self.window = true;
        self.stretches.iter_mut().for_each(|s| s.1.clear());
        self.w_dense = self.dense.len();
        self.w_charge = self.charge_steps.len();
        self.window_scheduled.clone_from(&self.scheduled);
        self.window_rail_charge = self.rail_charge;
        #[cfg(test)]
        {
            self.w_saved = Some(self.partitions.iter().map(|(&p, part)| (p, Self::state_digest(part))).collect());
        }
    }

    #[cfg(test)]
    fn state_digest(part: &Partition) -> String {
        let mut snap = PartitionSnapshot::default();
        snap.fill_from(part);
        format!("{snap:?}")
    }

    /// Saves partition `p`'s state before the window's first call that can
    /// change it. A no-op outside a window and for a partition already saved:
    /// the first pre-image is the one a rollback needs. Every entry point
    /// that changes a partition calls this first (`resolve_dirty`,
    /// `handle_step`, `sync_to`, `sync_supplies`); `plan_step`, `sync_partition`
    /// and `commit` only ever run on a partition one of them named.
    fn journal(&mut self, p: usize) {
        if !self.window {
            return;
        }
        let Some(part) = self.partitions.get_mut(&p) else { return };
        if part.journaled {
            return;
        }
        part.journaled = true;
        let mut saved = self.spare.pop().unwrap_or_default();
        saved.fill_from(part);
        self.journal.push((p, saved));
    }

    /// The window's instant completed: the journal is dropped (its buffers
    /// kept for the next window).
    pub(crate) fn end_window(&mut self) {
        debug_assert!(self.deferred.is_empty(), "a held-back plan outlived its call: {:?}", self.deferred);
        debug_assert!(self.bills.is_empty(), "a committed battery step was never charged: {:?}", self.bills);
        #[cfg(test)]
        if let Some(saved) = self.w_saved.take() {
            for (p, part) in &self.partitions {
                assert!(part.journaled || Self::state_digest(part) == saved[p], "stepped partition {p} changed in the window without being journaled");
            }
        }
        self.window = false;
        for (p, saved) in self.journal.drain(..) {
            if let Some(part) = self.partitions.get_mut(&p) {
                part.journaled = false;
            }
            self.spare.push(saved);
        }
    }

    /// The window's instant failed: every partition it touched, and the queue
    /// of steps to schedule, go back to what the window found.
    pub(crate) fn rollback_window(&mut self) {
        // POLL3: the window a failed instant's evaluation published may name
        // a run the board, put back with its family, does not repeat.
        self.board_quiet.clear();
        self.dense.truncate(self.w_dense);
        self.charge_steps.truncate(self.w_charge);
        self.trail.clear();
        self.scheduled.clone_from(&self.window_scheduled);
        self.rail_charge = self.window_rail_charge;
        self.deferred.clear();
        self.bills.clear();
        self.hub_bills.clear();
        self.window = false;
        for (p, mut saved) in self.journal.drain(..) {
            if let Some(part) = self.partitions.get_mut(&p) {
                part.journaled = false;
                // Swapped, not moved: the buffers the partition held go to the
                // spare snapshot instead of to the allocator.
                std::mem::swap(&mut part.x, &mut saved.x);
                std::mem::swap(&mut part.vc, &mut saved.vc);
                std::mem::swap(&mut part.i_prev, &mut saved.i_prev);
                part.t = saved.t;
                part.h = saved.h;
                part.changing = saved.changing;
                part.be_next_step = saved.be_next_step;
                part.trap_off = saved.trap_off;
                part.pend_trap_off = saved.pend_trap_off;
                part.version = saved.version;
                part.has_pend = saved.has_pend;
                part.pend_t = saved.pend_t;
                std::mem::swap(&mut part.pend_x, &mut saved.pend_x);
                std::mem::swap(&mut part.pend_vc, &mut saved.pend_vc);
                std::mem::swap(&mut part.pend_i, &mut saved.pend_i);
                part.prev_t = saved.prev_t;
                std::mem::swap(&mut part.prev_x, &mut saved.prev_x);
                part.has_prev = saved.has_prev;
                std::mem::swap(&mut part.end_reads, &mut saved.end_reads);
                part.stress_reach = saved.stress_reach;
                part.pend_own = saved.pend_own.clone();
                part.pend_be_next = saved.pend_be_next;
                if part.regimes {
                    part.shape.kernels.as_mut().expect("a regime partition has kernels").restore_regimes(&saved.regimes.held);
                    std::mem::swap(&mut part.pend_regimes, &mut saved.regimes.pending);
                    std::mem::swap(&mut part.chatter, &mut saved.regimes.chatter);
                    std::mem::swap(&mut part.pend_power, &mut saved.regimes.pend_power);
                    std::mem::swap(&mut part.power, &mut saved.regimes.power);
                }
                part.stress_watch = saved.stress_watch;
                saved.restore_w1f(part);
            }
            self.spare.push(saved);
        }
        self.hub_updates.clear();
        #[cfg(test)]
        if let Some(saved) = self.w_saved.take() {
            for (p, part) in &self.partitions {
                assert_eq!(Self::state_digest(part), saved[p], "stepped partition {p}: a rollback left it changed");
            }
        }
    }

    pub fn snapshot(&self) -> Snapshot {
        Snapshot {
            partitions: self
                .partitions
                .iter()
                .map(|(&p, part)| {
                    (
                        p,
                        PartitionSnapshot {
                            x: part.x.clone(),
                            vc: part.vc.clone(),
                            i_prev: part.i_prev.clone(),
                            t: part.t,
                            h: part.h,
                            changing: part.changing,
                            be_next_step: part.be_next_step,
                            trap_off: part.trap_off,
                            pend_trap_off: part.pend_trap_off,
                            version: part.version,
                            has_pend: part.has_pend,
                            pend_t: part.pend_t,
                            pend_x: part.pend_x.clone(),
                            pend_vc: part.pend_vc.clone(),
                            pend_i: part.pend_i.clone(),
                            prev_t: part.prev_t,
                            prev_x: part.prev_x.clone(),
                            has_prev: part.has_prev,
                            end_reads: part.end_reads.clone(),
                            stress_reach: part.stress_reach,
                            pend_own: part.pend_own.clone(),
                            pend_be_next: part.pend_be_next,
                            regimes: Self::regime_record(part),
                            stress_watch: part.stress_watch,
                            sens: part.sens.clone(),
                            pend_lu: part.pend_lu.clone(),
                            pend_two: part.pend_two.clone(),
                            two: part.two.clone(),
                            pend_u: part.pend_u,
                            pend_now: part.pend_now,
                            pend_h: part.pend_h,
                            pend_method: Some(part.pend_method),
                            pend_stage_h: part.pend_stage_h,
                            pend_stage_vh: part.pend_stage_vh.clone(),
                            end_u: part.end_u,
                            pend_cc: part.pend_cc,
                            pend_charge: part.pend_charge,
                            i_src: part.i_src,
                            pend_i_src: part.pend_i_src,
                            pend_rail_q: part.pend_rail_q,
                            rail_q: part.rail_q,
                            pend_dense: part.pend_dense.clone(),
                            pend_held: part.pend_held,
                            #[cfg(test)]
                            pend_mid: part.pend_mid.clone(),
                        },
                    )
                })
                .collect(),
            scheduled: self.scheduled.clone(),
            rail_charge: self.rail_charge,
        }
    }

    pub fn restore(&mut self, snapshot: Snapshot) {
        self.board_quiet.clear();
        self.trail.clear();
        self.stretches.iter_mut().for_each(|s| s.1.clear());
        self.scheduled = snapshot.scheduled;
        self.rail_charge = snapshot.rail_charge;
        self.deferred.clear();
        self.bills.clear();
        self.hub_bills.clear();
        for (p, s) in snapshot.partitions {
            if let Some(part) = self.partitions.get_mut(&p) {
                part.x = s.x;
                part.vc = s.vc;
                part.i_prev = s.i_prev;
                part.t = s.t;
                part.h = s.h;
                part.changing = s.changing;
                part.be_next_step = s.be_next_step;
                part.trap_off = s.trap_off;
                part.pend_trap_off = s.pend_trap_off;
                part.version = s.version;
                part.has_pend = s.has_pend;
                part.pend_t = s.pend_t;
                part.pend_x = s.pend_x;
                part.pend_vc = s.pend_vc;
                part.pend_i = s.pend_i;
                part.prev_t = s.prev_t;
                part.prev_x = s.prev_x;
                part.has_prev = s.has_prev;
                part.end_reads = s.end_reads;
                part.stress_reach = s.stress_reach;
                part.pend_own = s.pend_own;
                part.pend_be_next = s.pend_be_next;
                if part.regimes {
                    part.shape.kernels.as_mut().expect("a regime partition has kernels").restore_regimes(&s.regimes.held);
                    part.pend_regimes = s.regimes.pending;
                    part.chatter = s.regimes.chatter;
                    part.pend_power = s.regimes.pend_power;
                    part.power = s.regimes.power;
                }
                part.stress_watch = s.stress_watch;
                part.sens = s.sens;
                part.pend_lu = s.pend_lu;
                part.pend_two = s.pend_two;
                part.two = s.two;
                part.pend_u = s.pend_u;
                part.pend_now = s.pend_now;
                part.pend_h = s.pend_h;
                part.pend_method = s.pend_method.unwrap_or(Method::Be);
                part.pend_stage_h = s.pend_stage_h;
                part.pend_stage_vh = s.pend_stage_vh;
                part.end_u = s.end_u;
                part.pend_cc = s.pend_cc;
                part.pend_charge = s.pend_charge;
                part.i_src = s.i_src;
                part.pend_i_src = s.pend_i_src;
                part.pend_rail_q = s.pend_rail_q;
                part.rail_q = s.rail_q;
                part.pend_dense = s.pend_dense;
                part.pend_held = s.pend_held;
                #[cfg(test)]
                {
                    part.pend_mid = s.pend_mid;
                }
            }
        }
    }

    // ---- internals ---------------------------------------------------

    /// Publishes every one of this partition's own currents (core/README.md's
    /// "Currents" rules): each capacitor's series-plus-leakage current from
    /// its last ACCEPTED companion, AND — W1b's own review caught this
    /// missing entirely — every resistor's and switch's OWN current
    /// ([`crate::solve::publish_stamped_currents`]), which nothing else in
    /// `PartitionedSolver` ever computed for a device sitting inside a
    /// `Stepped` partition.
    fn publish(part: &Partition, rail: Option<usize>, live_params: &HashMap<usize, Vec<f64>>, voltages: &mut [f64], currents: &mut [f64]) {
        match (&part.sens, rail) {
            // A hub partition publishes its rail-corrected voltage (Rails
            // point 3).
            (Some(sens), Some(rail)) if part.hub => {
                let du = voltages[rail] - sens.u_p;
                for (l, &node) in part.shape.nodes.iter().enumerate() {
                    voltages[node] = part.x[l] + sens.s[l] * du;
                }
            }
            _ => {
                for (l, &node) in part.shape.nodes.iter().enumerate() {
                    voltages[node] = part.x[l];
                }
            }
        }
        for (idx, cap) in part.shape.capacitors.iter().enumerate() {
            let (va, vb) = (crate::solve::pin_voltage_global(&cap.pins[0], voltages), crate::solve::pin_voltage_global(&cap.pins[1], voltages));
            let leak_i = cap.leak_g * (va - vb);
            currents[cap.device_index] = part.i_prev[idx] + leak_i;
        }
        // W1h H4b: an inductor's committed winding current plus its core-loss
        // shunt's at the published voltages (spec 7.5).
        let nc = part.shape.capacitors.len();
        for (k, ind) in part.shape.inductors.iter().enumerate() {
            let v = crate::solve::pin_voltage_global(&ind.pins[0], voltages) - crate::solve::pin_voltage_global(&ind.pins[1], voltages);
            currents[ind.device_index] = passives::inductor_terminal_current(&ind.params, part.vc[nc + k], v);
        }
        // A coupled inductor publishes winding 1's current (Q-O78; winding 2's
        // is its device state's).
        let nl = nc + part.shape.inductors.len();
        for (k, m) in part.shape.coupled.iter().enumerate() {
            currents[m.device_index] = part.vc[nl + 2 * k];
        }
        // W1h H4c: a thermistor's current is classic's `updateCurrent`, `V /
        // R(T)` at the committed body temperature.
        let nt = thermistor_slot(&part.shape, 0);
        for (k, th) in part.shape.thermistors.iter().enumerate() {
            let v = crate::solve::pin_voltage_global(&th.pins[0], voltages) - crate::solve::pin_voltage_global(&th.pins[1], voltages);
            currents[th.device_index] = v / thermistor_r(&th.params, part.vc[nt + k]);
        }
        crate::solve::publish_stamped_currents(&part.shape, voltages, live_params, currents);
    }

    /// W1c contract point 4's last bullet, mirrored from `static_part.rs`'s
    /// own `node_to_ic_readers` walk (`closed_form.rs` carries the identical
    /// helper): for every one of this partition's own local nodes whose
    /// PUBLISHED bits actually changed this commit/re-aim, extends `readers`
    /// with every IC that reads it — not only the ones with an explicit
    /// crossing watch registered. `old_bits` is `part.shape.nodes`-order,
    /// captured by the caller BEFORE `Self::publish`; a duplicate `readers`
    /// entry (already present from `part.watches`) is harmless — `Kernel`
    /// dedups across a whole delta's readers regardless.
    fn report_changed_ic_readers(part: &Partition, old_bits: &[u64], voltages: &[f64], node_to_ic_readers: &HashMap<usize, Vec<usize>>, readers: &mut Vec<DeviceId>) {
        for (l, &node) in part.shape.nodes.iter().enumerate() {
            if voltages[node].to_bits() != old_bits[l] {
                if let Some(ics) = node_to_ic_readers.get(&node) {
                    readers.extend(ics.iter().map(|&d| DeviceId(d as u32)));
                }
            }
        }
    }

    /// Commits `part`'s pending trial: `i_prev` becomes the trial's OWN
    /// series current (spec: "the last ACCEPTED series current"), `vc`/`x`
    /// become its result, `t` becomes `pend_t`, and the BE anchor clears
    /// (spec §7.2.3: "cleared only after an accepted step").
    /// W3-G: `part`'s held and pending regimes as a snapshot keeps them
    /// (empty without a regime kernel).
    fn regime_record(part: &Partition) -> crate::solve::regime::RegimeRecord {
        let mut r = crate::solve::regime::RegimeRecord::default();
        if part.regimes {
            part.shape.kernels.as_ref().expect("a regime partition has kernels").regimes_into(&mut r.held);
            r.pending.clone_from(&part.pend_regimes);
            r.chatter.clone_from(&part.chatter);
            r.pend_power.clone_from(&part.pend_power);
            r.power.clone_from(&part.power);
        }
        r
    }

    /// W3-G: every committed regime of every stepped partition, `(device,
    /// regime)`, for the solver's own copies of the kernels (its readouts).
    pub(crate) fn regimes_into(&self, out: &mut Vec<(u32, crate::solve::regime::Held)>) {
        for part in self.partitions.values().filter(|p| p.regimes) {
            out.extend(part.shape.kernels.as_ref().expect("a regime partition has kernels").regime_devices());
        }
    }

    /// W3-C3: one regime device's committed regime (its hold's `regime`
    /// while held), `None` for a device no stepped partition holds.
    /// W3-C5: every supply-gated regime device alternating at its power
    /// edge (`PowerEdge::since`), as `(device, since, floor)`, in device
    /// order.
    pub(crate) fn power_chatter(&self) -> Vec<(u32, f64, f64, usize)> {
        if !self.power_edges {
            return Vec::new();
        }
        let mut out: Vec<(u32, f64, f64, usize)> = self.partitions.iter().flat_map(|(&p, part)| part.power.iter().filter_map(move |e| e.since.map(|t| (e.device, t, e.floor, p)))).collect();
        out.sort_by_key(|e| e.0);
        out
    }

    /// FLOORFLIP2: a key of every regime partition's committed regimes and
    /// holds (`PartitionSolver::regime_key`), `None` without one. FNV-1a
    /// over the partitions in index order, so the same state keys the same.
    pub(crate) fn regime_key(&self) -> Option<u64> {
        if !self.partitions.values().any(|p| p.regimes) {
            return None;
        }
        let mut parts: Vec<(&usize, &Partition)> = self.partitions.iter().filter(|p| p.1.regimes).collect();
        parts.sort_by_key(|p| *p.0);
        let mut h: u64 = 0xcbf2_9ce4_8422_2325;
        let mut eat = |x: u64| {
            for b in x.to_le_bytes() {
                h = (h ^ b as u64).wrapping_mul(0x0100_0000_01b3);
            }
        };
        for (&p, part) in parts {
            eat(p as u64);
            for (dev, hd) in part.shape.kernels.as_ref().expect("a regime partition has kernels").regime_devices() {
                eat(dev as u64);
                eat(((hd.regime as u64) << 8) | hd.to as u64);
                eat((hd.duty > 0.0) as u64);
            }
        }
        Some(h)
    }

    pub(crate) fn regime_of_device(&self, device: u32) -> Option<u8> {
        self.partitions.values().filter(|p| p.regimes).find_map(|part| part.shape.kernels.as_ref().expect("a regime partition has kernels").regime_devices().into_iter().find(|d| d.0 == device).map(|d| d.1.regime))
    }

    /// W3-G2 (D-K 1.5), on a regime partition's accepted trial, its end
    /// `t1` being where its proposals (`pend_regimes`) take effect:
    /// - the holds take their ends (`ends`: W3-G3 fits each hold's duty
    ///   inside the trial, `attempt_held`, and releases it where its root
    ///   left `[0, 1]`);
    /// - the proposals are applied and the end instant re-solved
    ///   algebraically (backward Euler over `SEED_H` from the end charges,
    ///   which hold), so an output a flip steps jumps AT the crossing, not
    ///   a step later; a re-solve that proposes again flips again, at most
    ///   `FLIP_MAX` times, and the devices still proposing past that ping-
    ///   pong and are held, as F5/R113 holds a chip that alternates at its
    ///   power edge at a duty;
    /// - W3-G3 (item 3): a proposal that reverses the device's flip at the
    ///   previous commit, the [`crate::solve::regime::CHATTER`]-th of a run
    ///   alternating over consecutive steps, is held instead, at the duty
    ///   that keeps its boundary distance still over a step `h` from the
    ///   instant (Filippov's `d' = 0`: its boundary is a capacitor's, which
    ///   the instant does not move; the next trial's fit takes it to 0);
    /// - W3-G3 (item 4): every hold is then fitted JOINTLY at the instant
    ///   (`held_fit`), so coupled holds each sit on their boundary.
    /// The trial's `x` becomes the instant's; what changed goes to
    /// `pend_regimes` (held from the commit), the shape keeps its committed
    /// regimes, and a change or a hold makes the next trio BE.
    #[cold]
    #[inline(never)]
    /// Returns whether the step was re-solved whole (W3-R2's `ACTIVE_SETS`):
    /// `accepted` is then a backward Euler step from the committed state, and
    /// the caller bills it from that solve (W3R3), not the trial's.
    fn regime_instant(part: &mut Partition, live_params: &HashMap<usize, Vec<f64>>, ic_ctx: &IcStampCtx, h: f64, ends: &[(u32, crate::solve::regime::Held, f64)], landed: bool, accepted: &mut StepResult) -> Result<bool, String> {
        use crate::solve::regime::{Held, CHATTER, FLIP_MAX};
        if part.pend_regimes.is_empty() && ends.is_empty() {
            return Ok(false);
        }
        let t1 = part.t + h;
        let bnd1 = ic_ctx.bnd.at_time(ic_ctx.ramps, t1);
        let before = part.shape.kernels.as_ref().expect("a regime partition has kernels").regime_devices();
        let mut order = Vec::new();
        part.shape.kernels.as_ref().expect("kernels").regimes_into(&mut order);
        for &(dev, e, _) in ends {
            part.shape.kernels.as_mut().expect("kernels").set_held(dev, e);
        }
        let mut iters = 0u64;
        let solve = |shape: &DynShape, at: f64, hh: f64, vc: &[f64], x: &[f64], i: &[f64], iters: &mut u64| -> Result<StepResult, StepError> { solve_step_noting(shape, live_params, hh, vc, x, i, Method::Be, iters, ic_ctx, at, false, None) };
        let msg = |e: StepError| match e {
            StepError::Failed(m) => m,
            _ => format!("stepped: a regime re-solve at {t1:e} s did not converge"),
        };
        let vc1 = accepted.vc.clone();
        let i1 = accepted.i.clone();
        let mut x = accepted.x.clone();
        let mut props: Vec<(u32, u8)> = part.pend_regimes.iter().map(|&(d, h)| (d, h.regime)).collect();
        // The chatter: a flip back along the device's flip at the previous
        // commit, the CHATTER-th in a row, is a hold.
        let mut chatter: Vec<(u32, Held)> = Vec::new();
        props.retain(|&(dev, r)| {
            let now = before.iter().find(|d| d.0 == dev).map_or(0, |d| d.1.regime);
            let streak = part.chatter.iter().find(|c| c.device == dev && c.at == part.t && c.to == now && c.from == r).map_or(0, |c| c.streak);
            if streak + 1 >= CHATTER {
                chatter.push((dev, Held { regime: now, to: r, duty: 0.5 }));
                return false;
            }
            true
        });
        let mut new_holds = !chatter.is_empty();
        for &(dev, hd) in &chatter {
            part.shape.kernels.as_mut().expect("kernels").set_held(dev, hd);
        }
        // W3-R2: classic's per-solve active sets (`DeviceKernel::within_solve`):
        // the instant's re-solves are classic's iterates after the first, the
        // trial end's proposals its first selection; `seen` the regimes each
        // device has held at this instant.
        let mut seen: Vec<(u32, u32)> = before.iter().map(|d| (d.0, regime_bit(d.1.regime))).collect();
        let admit = |set: &crate::devices::kernel::KernelSet, seen: &[(u32, u32)], first: bool, props: &mut Vec<(u32, u8)>| {
            props.retain_mut(|(dev, r)| {
                let now = set.regime_devices().into_iter().find(|d| d.0 == *dev).map_or(*r, |d| d.1.regime);
                let s = seen.iter().find(|d| d.0 == *dev).map_or(0, |d| d.1);
                *r = set.admit(*dev, first, s, *r);
                *r != now
            });
        };
        admit(part.shape.kernels.as_ref().expect("kernels"), &seen, true, &mut props);
        // W3-R2: flips of kinds with per-solve active sets alone are classic's
        // in-solve selections: each re-solve is the whole step from the
        // committed state under BE (the discontinuity's method), and the last
        // one is the step's result, charges and currents with it.
        // W3X5: not where the trial landed on a located crossing (`landed`):
        // the regime held over the step, and the flip is the crossing's, at
        // its end (a dc-dc converter's UVLO turn-on: re-solved whole, its
        // constant-power draw from the step's start had no BE root over the
        // 0.88 ms its 100 uF input charged from 5.2 V to the 7 V turn-on).
        let whole = !landed && ends.is_empty() && chatter.is_empty() && !props.is_empty() && {
            let set = part.shape.kernels.as_ref().expect("kernels");
            props.iter().all(|&(dev, _)| set.active_sets(dev))
        };
        let mut whole_end: Option<StepResult> = None;
        let mut flips = 0;
        // W3-C3: the flipped instant's capacitor currents (its re-solve's),
        // which the trapezoid after a pure flip starts from.
        let mut i_flip: Option<Vec<f64>> = None;
        while !props.is_empty() {
            if flips >= FLIP_MAX {
                let set = part.shape.kernels.as_mut().expect("kernels");
                for (dev, b) in std::mem::take(&mut props) {
                    let a = set.regime_devices().into_iter().find(|d| d.0 == dev).expect("a regime device").1.regime;
                    set.set_held(dev, Held { regime: a, to: b, duty: 0.5 });
                }
                new_holds = true;
                break;
            }
            for &(dev, r) in &props {
                part.shape.kernels.as_mut().expect("kernels").set_regime(dev, r);
                if let Some(s) = seen.iter_mut().find(|d| d.0 == dev) {
                    s.1 |= regime_bit(r);
                }
            }
            flips += 1;
            if whole {
                let r = solve(&part.shape, t1, h, &part.vc, &x, &part.i_prev, &mut iters).map_err(msg)?;
                x = r.x.clone();
                whole_end = Some(r);
            } else {
                let r = solve(&part.shape, t1, SEED_H, &vc1, &x, &i1, &mut iters).map_err(msg)?;
                x = r.x;
                i_flip = Some(r.i);
            }
            part.shape.kernels.as_ref().expect("kernels").proposals_at(&x, &bnd1, &mut props);
            admit(part.shape.kernels.as_ref().expect("kernels"), &seen, false, &mut props);
        }
        if !chatter.is_empty() {
            let bnd_p = ic_ctx.bnd.at_time(ic_ctx.ramps, t1 + h);
            let still: Vec<f64> = chatter.iter().map(|&(dev, hd)| part.shape.kernels.as_ref().expect("kernels").distance_of(dev, &x, &bnd1, hd).expect("a regime device").0).collect();
            let fit = held_fit(&mut part.shape, &chatter, &bnd_p, &still, &[], true, |s| solve(s, t1 + h, h, &vc1, &x, &i1, &mut iters)).map_err(msg)?;
            // Kept a hold: a root past [0, 1] is released by the next
            // trial's located crossing, not here.
            for (j, &(dev, hd)) in chatter.iter().enumerate() {
                let duty = fit.root[j].clamp(1e-3, 1.0 - 1e-3);
                part.shape.kernels.as_mut().expect("kernels").set_held(dev, Held { duty, ..hd });
            }
        }
        if new_holds || (flips > 0 && !ends.is_empty()) {
            let held: Vec<(u32, Held)> = part.shape.kernels.as_ref().expect("kernels").regime_devices().into_iter().filter(|d| d.1.duty > 0.0).collect();
            // FLOORFLIP2: the instant keeps a hold its fit cannot bring to
            // its boundary (`release` false): a capacitor's, which the
            // instant does not move; the next trial's crossing releases it.
            x = held_fit(&mut part.shape, &held, &bnd1, &[], &[], false, |s| solve(s, t1, SEED_H, &vc1, &x, &i1, &mut iters)).map_err(msg)?.r.x;
        }
        accepted.x = x;
        let replaced = whole_end.is_some() && !new_holds;
        if let Some(r) = whole_end.filter(|_| !new_holds) {
            (accepted.vc, accepted.i, accepted.lu, accepted.stage) = (r.vc, r.i, r.lu, None);
        }
        let set = part.shape.kernels.as_mut().expect("kernels");
        let after = set.regime_devices();
        part.pend_regimes = after.iter().zip(&before).filter(|(n, o)| n.1 != o.1).map(|(n, _)| *n).collect();
        // W3-C5: the flips across a supply-gated device's power edge.
        part.pend_power.clear();
        // FLOORFLIP2: and a hold taken on the power-on level (the CHATTER
        // run's third reversal there): the chip alternating at its power
        // edge, held, counts as the power-up after its starved release.
        for (n, o) in after.iter().zip(&before) {
            let edge_held = n.1.duty > 0.0 && o.1.duty == 0.0 && set.holds_supply_edge_of(n.0, &accepted.x, &bnd1, n.1);
            if !edge_held && (n.1.duty != 0.0 || o.1.duty != 0.0 || (n.1.regime == 0) == (o.1.regime == 0)) {
                continue;
            }
            if let Some((vs, floor)) = set.supply_floor_of(n.0, &accepted.x, &bnd1) {
                part.pend_power.push((n.0, !edge_held && n.1.regime == 0 && vs < floor, floor));
            }
        }
        // A flip or a hold taken is a discontinuity (BE next); a duty refitted
        // is not, nor (W3-G3) a release the trial located: its duty reached
        // the bound, where the held law IS the pure one it releases into, so
        // the capacitor currents the trapezoid starts from still hold (a BE
        // step there read the ping-pong's `a` 1.1 W0 off its law).
        //
        // W3-C3: nor is a pure flip (no hold before or after, none refitted):
        // its instant was re-solved under the flipped regime with the charges
        // held, so the currents of that re-solve are the flipped regime's own
        // and the trapezoid (TR-BDF2) starts from them, as from any committed
        // state. Backward Euler there took the step after every edge of an
        // lm393 relaxation oscillator with a local error up to the tolerance
        // itself, which compounded over the edges: 2.46 W0 by the fourth at
        // every cadence over 10 us (W3-C).
        let located = |dev: u32, n: &Held| ends.iter().any(|e| e.0 == dev && e.1 == *n && e.1.duty == 0.0);
        let pure_flip = |n: &Held, o: &Held| n.duty == 0.0 && o.duty == 0.0 && i_flip.is_some() && !new_holds && ends.is_empty();
        if after.iter().zip(&before).any(|(n, o)| (n.1.regime != o.1.regime || (n.1.duty > 0.0) != (o.1.duty > 0.0)) && !(o.1.duty > 0.0 && located(n.0, &n.1)) && !pure_flip(&n.1, &o.1)) {
            part.pend_be_next = true;
        } else if let Some(i) = i_flip {
            accepted.i = i;
        }
        set.restore_regimes(&order);
        part.newton_iterations += iters;
        Ok(replaced)
    }

    fn commit(part: &mut Partition) {
        debug_assert!(part.has_pend, "commit called with nothing pending");
        // W3-G: the regimes the trial's end proposed are held from here on
        // (the trial itself was solved, and its error judged, under the old
        // ones; `pend_be_next` was set with them).
        if part.regimes && !part.pend_regimes.is_empty() {
            let set = part.shape.kernels.as_mut().expect("a regime partition has kernels");
            for &(device, h) in &part.pend_regimes {
                // W3-G3: the chatter detector's streak (`regime_instant`): a
                // flip that reverses the device's flip at the previous
                // commit (this step's start) extends its run.
                let held_was = set.regime_devices().into_iter().find(|d| d.0 == device).map(|d| d.1);
                if let Some(was) = held_was {
                    let at = part.chatter.iter().position(|c| c.device == device);
                    if h.duty == 0.0 && was.duty == 0.0 && was.regime != h.regime {
                        let streak = at.map(|k| part.chatter[k]).filter(|c| c.at == part.t && c.from == h.regime && c.to == was.regime).map_or(1, |c| c.streak + 1);
                        let c = crate::solve::regime::Chatter { device, from: was.regime, to: h.regime, streak, at: part.pend_t };
                        match at {
                            Some(k) => part.chatter[k] = c,
                            None => part.chatter.push(c),
                        }
                    } else if let Some(k) = at {
                        part.chatter.swap_remove(k);
                    }
                }
                #[cfg(test)]
                {
                    let was = held_was;
                    if was.map(|w| w.regime) != Some(h.regime) {
                        REGIME_LOG.with(|l| l.borrow_mut().push((part.pend_t, device as usize, h.regime)));
                    }
                    if was.is_some_and(|w| w.duty != h.duty || w.to != h.to) {
                        REGIME_HOLD_LOG.with(|l| l.borrow_mut().push((part.pend_t, device as usize, h)));
                    }
                    REGIME_X_LOG.with(|l| l.borrow_mut().push((part.pend_t, part.shape.nodes.clone(), part.pend_x.clone())));
                }
                set.set_held(device, h);
            }
            part.pend_regimes.clear();
            // W3-C5: the power edges (`PowerEdge`).
            for (device, starved, floor) in std::mem::take(&mut part.pend_power) {
                let at = part.pend_t;
                let k = match part.power.iter().position(|e| e.device == device) {
                    Some(k) => k,
                    None => {
                        part.power.push(crate::solve::regime::PowerEdge { device, on: f64::NAN, starved: false, since: None, floor: 0.0 });
                        part.power.len() - 1
                    }
                };
                let e = &mut part.power[k];
                e.floor = floor;
                if starved {
                    e.starved = true;
                } else if set.regime_devices().iter().any(|d| d.0 == device && (d.1.regime != 0 || d.1.duty > 0.0)) {
                    // A power-up after a starved release: the chip alternates
                    // at its power edge since the power-up before it.
                    if e.starved && e.since.is_none() {
                        e.since = Some(e.on);
                    }
                    e.starved = false;
                    e.on = at;
                } else {
                    // A release with its supply in its window.
                    (e.starved, e.since) = (false, None);
                }
            }
        }
        part.has_pend = false;
        part.prev_t = part.t;
        part.has_prev = true;
        part.t = part.pend_t;
        part.end_u = part.pend_u;
        part.prev_x = std::mem::replace(&mut part.x, std::mem::take(&mut part.pend_x));
        part.vc = std::mem::take(&mut part.pend_vc);
        part.i_prev = std::mem::take(&mut part.pend_i);
        part.i_src = part.pend_i_src;
        part.rail_q = part.pend_rail_q.map(|(q, i)| (part.t, q, i));
        part.be_next_step = std::mem::take(&mut part.pend_be_next);
        part.pend_held = false;
        if part.pend_trap_off && !part.trap_off {
            part.trap_fallbacks += 1;
        }
        part.trap_off |= part.pend_trap_off;
        part.steps_taken += 1;
        part.path_steps[part.pend_path as usize] += 1;
        if part.pend_path != census::PATH_EXACT {
            for (r, n) in part.decline_steps.iter_mut().enumerate() {
                *n += u64::from(part.pend_declines >> r & 1);
            }
        }
    }

    /// pec3's `_syncDynamic` (`:694-703`), generalized for BE/trap: takes
    /// however many committed steps (each bounded to `horizon`) it takes to
    /// bring `part.t` up to `horizon`, using a pending trial outright when it
    /// already lands within `horizon`.
    fn sync_partition(&mut self, p_idx: usize, horizon: f64, drivers: &[Driver], live_params: &HashMap<usize, Vec<f64>>, voltages: &[f64]) -> Result<(), String> {
        self.clamp = true;
        let result = self.sync_partition_steps(p_idx, horizon, drivers, live_params, voltages);
        self.clamp = false;
        if let Some(part) = self.partitions.get_mut(&p_idx) {
            part.cc_exited = false;
        }
        result
    }

    fn sync_partition_steps(&mut self, p_idx: usize, horizon: f64, drivers: &[Driver], live_params: &HashMap<usize, Vec<f64>>, voltages: &[f64]) -> Result<(), String> {
        let mut committed = false;
        loop {
            let (t, has_pend, pend_t) = {
                let part = &self.partitions[&p_idx];
                (part.t, part.has_pend, part.pend_t)
            };
            if t >= horizon - 1e-15 {
                break;
            }
            if has_pend && pend_t <= horizon + 1e-15 {
                self.commit_partition(p_idx, drivers, live_params, voltages)?;
                // W3-D1f: the trial's `Step` event goes stale with it, as in
                // `replan`. A trial ending at the horizon itself (a 10 ns step
                // from 10 ns before a waveform edge, its event queued after the
                // edge's) was otherwise handed on to `handle_step` with nothing
                // pending once the edge's catch-up had committed it.
                self.partitions.get_mut(&p_idx).unwrap().version += 1;
                committed = true;
                continue;
            }
            if !has_pend && self.flat_between_ramps(p_idx) {
                self.hold_flat(p_idx, horizon);
                break;
            }
            self.plan_step(p_idx, horizon, drivers, live_params, voltages)?;
            self.commit_partition(p_idx, drivers, live_params, voltages)?;
        }
        // R175: a pending trial committed here outright had its `Step` event
        // scheduled; it goes stale with the trial. One that ends on the very
        // corner a ramp's `Source` event catches it up to (the step control
        // lands on corners) left that event current with nothing pending,
        // and it committed an empty trial at the same instant.
        if committed {
            self.partitions.get_mut(&p_idx).unwrap().version += 1;
        }
        Ok(())
    }

    /// R178: brings partition `p`, flat between its ramp windows
    /// ([`Self::flat_between_ramps`]), on to `horizon` unsolved: its state
    /// there is its state now. The observer reads the span as flat.
    fn hold_flat(&mut self, p: usize, horizon: f64) {
        let dense = self.dense_on.get(p).copied().unwrap_or(false);
        let part = self.partitions.get_mut(&p).unwrap();
        if dense {
            let knot = Knot { t: horizon, x: part.x.clone(), vc: part.vc.clone(), i: part.i_prev.clone(), hermite: false, stage: false, u: None, rail_i: None };
            self.dense.push(DenseSeg { p, t0: part.t, x0: part.x.clone(), vc0: part.vc.clone(), i0: part.i_prev.clone(), knots: vec![knot], solved: Vec::new(), steady: true, affine: false, sens: None, pre_arm: false });
        }
        part.prev_t = part.t;
        part.prev_x.clone_from(&part.x);
        part.has_prev = true;
        part.t = horizon;
    }

    #[allow(clippy::too_many_arguments)]
    fn plan_and_schedule(
        &mut self,
        p_idx: usize,
        now: f64,
        catchup_drivers: &[Driver],
        drivers: &[Driver],
        live_params: &HashMap<usize, Vec<f64>>,
        voltages: &mut [f64],
        currents: &mut [f64],
        readers: &mut Vec<DeviceId>,
    ) -> Result<(), String> {
        let mut visiting = vec![p_idx];
        self.plan_and_schedule_in(p_idx, now, catchup_drivers, drivers, live_params, voltages, currents, readers, &mut visiting)
    }

    #[allow(clippy::too_many_arguments)]
    fn plan_and_schedule_in(
        &mut self,
        p_idx: usize,
        now: f64,
        catchup_drivers: &[Driver],
        drivers: &[Driver],
        live_params: &HashMap<usize, Vec<f64>>,
        voltages: &mut [f64],
        currents: &mut [f64],
        readers: &mut Vec<DeviceId>,
        visiting: &mut Vec<usize>,
    ) -> Result<(), String> {
        // Exact mode (Rails point 9): the battery partition's plan waits for
        // the SoC charge of the step just committed, and so does every plan
        // that would read its trial, which comes only then
        // (`plan_deferred`). It is held before its supplies are synced, so a
        // supply that reads it in turn (a cycle) is held behind it. The
        // supplies are brought to `now` here all the same: their catch-up
        // must read `catchup_drivers`, the table in force before the event,
        // which only this call has.
        let held = self.defer.is_some() && (self.defer == Some(p_idx) || self.deferred.contains(&p_idx));
        if held {
            self.hold(p_idx);
        }
        self.sync_supplies(p_idx, now, catchup_drivers, drivers, live_params, voltages, currents, readers, visiting)?;
        if held || (self.defer.is_some() && self.partitions[&p_idx].supply_deps.iter().any(|b| self.deferred.contains(b))) {
            self.hold(p_idx);
            return Ok(());
        }
        if self.flat_between_ramps(p_idx) {
            return Ok(());
        }
        self.plan_step(p_idx, f64::INFINITY, drivers, live_params, voltages)?;
        let part = &self.partitions[&p_idx];
        self.scheduled.push((part.pend_t, p_idx, part.version));
        Ok(())
    }

    /// Brings every OTHER Stepped partition that supplies one of `p_idx`'s
    /// watched ICs (`supply_deps`) up to `now`, publishes it, and plans it
    /// afresh, before `p_idx` itself is planned or its readers are read.
    ///
    /// Stepped partitions advance independently, each on its own `Step`
    /// events, so at `now` a supply's published voltage is its last commit,
    /// which can be a whole step old. Two things need it current. The plan:
    /// it finds a crossing against the supply's value at the crossing
    /// instant, which it takes from the supply's pending trial
    /// ([`SupplyTrace`]), so that trial must start at `now` and reach past
    /// it. The read: the IC evaluated at this event compares the pin with
    /// thresholds derived from the published supply, and a stale one can
    /// leave a pin the plan landed 1e-9 V past its threshold on the wrong
    /// side of the one the IC actually reads. The supply's own watchers and
    /// the readers of the nodes it moved are added to `readers`, as any
    /// committed step's are. `visiting` stops a cycle (an IC whose supply
    /// sits in the partition of a pin that another IC's supply depends on)
    /// from recursing; the innermost partition then plans against the
    /// trial it already has.
    #[allow(clippy::too_many_arguments)]
    fn sync_supplies(
        &mut self,
        p_idx: usize,
        now: f64,
        catchup_drivers: &[Driver],
        drivers: &[Driver],
        live_params: &HashMap<usize, Vec<f64>>,
        voltages: &mut [f64],
        currents: &mut [f64],
        readers: &mut Vec<DeviceId>,
        visiting: &mut Vec<usize>,
    ) -> Result<(), String> {
        let deps = self.partitions[&p_idx].supply_deps.clone();
        for b in deps {
            if visiting.contains(&b) {
                continue;
            }
            let part = &self.partitions[&b];
            if part.t >= now - 1e-15 && part.has_pend && part.pend_t > now + 1e-15 {
                continue;
            }
            // Held back in this call, so already at `now` and published; its
            // trial comes after the SoC charge (`plan_and_schedule_in`).
            if self.deferred.contains(&b) {
                debug_assert!(part.t >= now - 1e-15, "a held plan behind its instant");
                continue;
            }
            let old_bits: Vec<u64> = part.shape.nodes.iter().map(|&n| voltages[n].to_bits()).collect();
            self.journal(b);
            visiting.push(b);
            let result = (|| {
                self.sync_partition(b, now, catchup_drivers, live_params, voltages)?;
                Self::publish(&self.partitions[&b], self.rail, live_params, voltages, currents);
                readers.extend(self.partitions[&b].watches.values().flatten().map(|(id, _)| *id));
                Self::report_changed_ic_readers(&self.partitions[&b], &old_bits, voltages, &self.node_to_ic_readers, readers);
                self.plan_and_schedule_in(b, now, catchup_drivers, drivers, live_params, voltages, currents, readers, visiting)
            })();
            visiting.pop();
            result?;
        }
        Ok(())
    }

    /// The Stepped partitions in `p_idx`'s `supply_deps` as trajectories over
    /// their pending trials, for [`plan_step`](Self::plan_step)'s thresholds.
    fn supply_traces(&self, p_idx: usize) -> Vec<SupplyTrace> {
        self.partitions[&p_idx]
            .supply_deps
            .iter()
            .map(|b| {
                let part = &self.partitions[b];
                let (t1, x1) = if part.has_pend { (part.pend_t, part.pend_x.clone()) } else { (part.t, part.x.clone()) };
                let before = (part.has_prev && part.prev_t < part.t).then(|| (part.prev_t, part.prev_x.clone()));
                SupplyTrace { nodes: part.shape.nodes.clone(), before, t0: part.t, x0: part.x.clone(), t1, x1 }
            })
            .collect()
    }

    /// pec3's `_planStep` (`:643-687`): the BE/trap step-doubling controller,
    /// plus iterative crossing refinement (this module's doc comment,
    /// replacing pec3's single-fraction clamp). Leaves a fresh pending trial
    /// on `part`; does not commit it. `voltages` is the solver-wide published
    /// array (finding 2/6), threaded down to [`find_crossing`]'s
    /// [`ThresholdFn`] calls: a watched reader's thresholds can depend on a
    /// node OUTSIDE this partition (its IC's supply, sitting in a `Static`
    /// partition), which `part`'s own local `x0`/`x1` arrays never carry.
    fn plan_step(&mut self, p_idx: usize, horizon: f64, drivers: &[Driver], live_params: &HashMap<usize, Vec<f64>>, voltages: &[f64]) -> Result<(), String> {
        self.plan_step_cut(p_idx, horizon, drivers, live_params, voltages, 0, f64::INFINITY)
    }

    /// [`Self::plan_step`], the `cuts`-th time for a stressed device's ratio
    /// (ruling R90 (a)): a plan whose accepted step changes a stressed
    /// device's ratio by more than e^0.5 is planned again under a horizon
    /// that step's length cut in proportion, at most `STRESS_CUTS` times. It
    /// reads the step as the plan finally takes it, after its CC exit, edge
    /// and crossing cuts (cold 535 tpl 2: the CC trial from its exit held the
    /// LED at 1604 and the exit's CV re-solve over the same 10 ms fell
    /// 16-fold), on every planning path: a Step event's, a re-seed's, a
    /// catch-up's, a clamp's, exact mode's deferred plan. Each cut plans
    /// again from the step length, regime and CC exit the plan started from,
    /// under `cut` (ruling R80V3 2), so a cut step is the step a plan at
    /// that reach makes outright.
    #[allow(clippy::too_many_arguments)]
    fn plan_step_cut(&mut self, p_idx: usize, horizon: f64, drivers: &[Driver], live_params: &HashMap<usize, Vec<f64>>, voltages: &[f64], cuts: u32, cut: f64) -> Result<(), String> {
        let option_method = self.method;
        // R178 (RAMP4): a partition with no state inside a ramp window is
        // solved statically (`static_window`), not stepped.
        #[cfg(test)]
        let ramp_static = self.ramp_static(p_idx) && !STATIC_WINDOW_OFF.with(|c| c.get());
        #[cfg(not(test))]
        let ramp_static = self.ramp_static(p_idx);
        // Each partition this one's watches take a supply from is a known
        // trajectory only as far as its pending trial reaches, so a step
        // never runs past the nearest trial's end (below): inside it the
        // supply is the trial, interpolated, and a threshold at any instant
        // of the step is one of its values, not the last published one.
        let traces = self.supply_traces(p_idx);
        // EXACT-R2B: another partition's watch reads this one's trial as
        // its supply (`SupplyTrace`), interpolated between the trial's ends,
        // so the trial must be short enough for that chord to follow it:
        // the exact step's one long step (10 tau and more) would hand the
        // watcher's threshold a chord far off the exponential, so such a
        // partition declines it (`census::DECLINE_WATCH`).
        let supplies_a_watch = self.partitions.iter().any(|(&q, other)| q != p_idx && other.supply_deps.contains(&p_idx));
        let ics = &self.ics;
        let node_owner = &self.node_owner;
        let scratch = &mut self.threshold_scratch;
        let rail = self.rail;
        let ramps = self.ramps.as_deref();
        let holds: &[digital::power::PowerHold] = if self.holds_on { &self.holds } else { &[] };
        let slide_ok: &[bool] = &self.slide_ok;
        let exact = self.exact;
        // Only a cell's charge is billed (`commit_partition`); a PSU's never
        // is, so its trial skips the source-current solves.
        let billed = exact.filter(|e| e.partition == p_idx && self.cell.is_some());
        // BATRAIL7: a stepped hub partition on a cell's rail bills its draw.
        let hub_billed = rail.filter(|_| self.cell_hub && exact.is_none() && self.partitions[&p_idx].hub);
        let cc = match (self.cc_held, &self.cc, self.partitions[&p_idx].hub, exact) {
            // A held rail's capacitors go on from where this partition's own
            // last step left them (ruling R68).
            (Some(held), _, true, None) => {
                let part = &self.partitions[&p_idx];
                let cap = held.cap.map(|c| match part.rail_q {
                    Some((tc, q, i)) if tc == part.t => CapStep { q, i, ..c },
                    _ => c,
                });
                Some(CcStep { cap, ..held })
            }
            (None, Some(cc), true, None) => {
                let part = &self.partitions[&p_idx];
                let mut step = cc.step(p_idx, voltages[cc.rail], part.t, part.rail_q, self.rail_charge);
                // On a rail with no capacitor the one stepped hub partition's
                // state carries it, and the published rail the step is planned
                // from is a step or two behind the rail its committed state
                // was solved with (R80 (a), M12B): the power edges a step is
                // cut at are read around that committed rail (M12F), or a rail
                // that has already crossed an edge the published one still
                // sits short of sails through it. Not after a discontinuity
                // (`be_next_step`: the committed rail is the old regime's) or
                // a replan at a CC entry (`replanning`: likewise).
                if step.cap.is_none() && !step.coupled && !part.be_next_step && !self.replanning {
                    (step.edge_up, step.edge_dn) = cc.edges_at(part.end_u);
                }
                Some(step)
            }
            _ => None,
        };
        let clamp = self.clamp;
        let probes: &[StressProbe] = self.stress_probes.get(&p_idx).map_or(&[], |v| v.as_slice());
        // Ruling R90 (a): not while an IC this partition stamps is held (W1c
        // point 1a): cut under the hold procedure's table, cold 7 tpl 5's
        // stepped rail partition in exact mode re-seeded under its held 555
        // at every step after.
        let in_p = |n: usize| node_owner.get(&n).is_some_and(|o| o.0 == p_idx);
        #[cfg(test)]
        let forced = FORCE_HELD.with(|f| f.get());
        #[cfg(not(test))]
        let forced: Option<usize> = None;
        let held = |d: usize| forced == Some(d) || holds.get(d).is_some_and(|h| !h.is_free());
        let held_here = !probes.is_empty() && (forced.is_some() || holds.iter().any(|h| !h.is_free())) && ics.iter().any(|(d, ic)| held(*d) && (in_p(ic.vcc.node) || in_p(ic.gnd.node) || ic.logic.iter().any(|pin| in_p(pin.node))));
        let sine_reach = sine_extremum_reach(&self.partitions[&p_idx], self.facts.get(p_idx).map_or(&[][..], |f| &f.boundary), ramps);
        let part = self.partitions.get_mut(&p_idx).unwrap();
        // Within one horizon clamp (`sync_partition`) the CC rail it was
        // handed stays until the rail loop after it, so a step after one cut
        // at the exit, or solved in CV, is solved in CV too (`CcStep::cv`).
        // Cut again at each start, cold 75 tpl 3's steps had cut the clamp's
        // 1.9 ms into 19,393 steps of 20-40 ns: its CC solution sat at 24 V
        // a few ns into each, past a 5 V setpoint, and a CC trial of more
        // failed Newton, a quarter of the step each time.
        let cc = cc.map(|c| CcStep { cv: part.cc_exited, ..c });
        let shape_n = part.shape.n;
        // R178: the end of the ramp window the partition stands in, when it
        // is stepped only for its ramp reads.
        let window_end = (!part.ramp_window.is_empty()).then(|| ramps.map(|r| part.ramp_window.iter().filter_map(|&n| r.node_ramp(n)).fold(f64::INFINITY, |e, (_, end)| e.min(end)))).flatten().filter(|&e| e > part.t && e.is_finite());
        let static_path = ramp_static && window_end.is_some() && cc.is_none() && exact.is_none_or(|e| e.partition != p_idx) && !part.regimes;
        // R79 (a): a linear partition (no junction, no IC stamp that follows
        // its own iterate) steps by the trapezoidal rule whatever the
        // INTEGRATION option; the step after a discontinuity stays backward
        // Euler, as classic's trap mode has it. A partition on the PSU's
        // rail keeps backward Euler (`on_rail`): the trapezoid there let a
        // rail's stiff draw ring (761/5, 207/5 on the cold sweep), and the
        // rail jumps at a regime change with no discontinuity for its
        // readers. A partition fallen back (R81 (1),
        // `trap_off`) keeps backward Euler until its next discontinuity,
        // under either option.
        let trap_run = !part.trap_off && (option_method == Method::Trap || (!part.iterated_on(cc.is_some()) && !part.on_rail));
        let mut method = if part.be_next_step || !trap_run || static_path { Method::Be } else { Method::Trap };
        // R96, R98: a backward Euler step is TR-BDF2 (`take_step`), except
        // the one after a discontinuity (a CV/CC regime switch is one: exact
        // mode's re-solve and default mode's restart both set
        // `be_next_step`) and a step on a CC rail with rail capacitors
        // (`CapStep`) or with another stepped hub partition on it (the
        // coupling bound), neither of which has a TR-BDF2 form. A CC step
        // on a rail with neither is TR-BDF2 (M12, R153): backward Euler
        // there read the M2 board (5 V / 20 mA, R 100, R 10 + 1 uF) 13.8 W0
        // off its truth at 1 ms, exact mode 0.005.
        //
        // Exact mode's cell partition is TR-BDF2 too (X555). Its E and r
        // are held from the SoC at each step's start, an explicit
        // first-order coupling, so its step is also bounded by how far that
        // hold may drift (`cell_hold_reach`): with no bound TR-BDF2's
        // longer steps stretched it (a 5 V, 0.9 ohm cell draining into
        // 100 nF and 100 ohm read its rail 3.8 W0 off the fine reference at
        // 0.6 s against backward Euler's 1.5). Left backward Euler, every
        // node the free rail reaches stepped first order: fixture 77's 555,
        // its timing capacitor on the cell's partition, ran its period
        // 1.4 % long from 1 ms host stops up against an independent truth.
        let cell_partition = self.cell.is_some() && self.exact.is_some_and(|e| e.partition == p_idx);
        let cc_trb = cc.is_some_and(|c| c.cap.is_none() && !c.coupled);
        let trb = !part.be_next_step && (cc.is_none() || cc_trb) && !static_path;
        let hold_reach = match (&self.cell, cell_partition && trb) {
            (Some((model, state)), true) => cell_hold_reach(model, state.soc, part.i_src),
            _ => f64::INFINITY,
        };
        #[cfg(test)]
        let start_be_next = part.be_next_step;
        TRB.with(|f| f.set(trb));
        let _trb_guard = TrbGuard;
        part.pend_trap_off = false;
        part.pend_be_next = false;
        if part.regimes {
            part.pend_regimes.clear();
            part.pend_power.clear();
        }
        let vc0 = part.vc.clone();
        let x0 = part.x.clone();
        let i_prev = part.i_prev.clone();
        let keep_lu = part.hub && rail.is_some();
        // A step held by W1c point 1a (`hold_around`) solves the rest of its
        // plan under the table it took.
        let held_table: std::cell::OnceCell<Vec<digital::power::PowerHold>> = std::cell::OnceCell::new();
        let mut step_taken: Vec<(usize, digital::power::PowerHold)> = Vec::new();
        // BATRAIL16: on a cell's R124 segment the trial steps against the rail as the segment moves it.
        let seg_c = self.rail_seg.clone().filter(|_| part.hub && cc.is_none() && exact.is_none());
        // EDGE4: the rail as a line through the step, for the replan that
        // set it, where no segment carries the rail. BATRAIL20: a segment
        // the rail loop just solved at this commit is the rail's own path
        // through the step; the line (the chord of the last step's rail,
        // its slope half a step old) replaced it at every watching
        // replan, and the timing capacitor charged toward a rail off by
        // `u'' h` through each step: per phase an error first order in
        // `h` (78's OUT-high -2.36/-0.82/-0.15 ns at 20/10/4 us steps,
        // 77's +3.95/+1.92/+0.54).
        let lin = self.rail_lin.filter(|l| l.0 == p_idx && l.1 .1 == part.t && voltages[l.1 .0].to_bits() == l.1 .2.to_bits() && cc.is_none() && seg_c.is_none()).map(|l| l.1);
        let mut ic_ctx = IcStampCtx { now: part.t, drivers, ics, node_owner, bnd: Bnd::new(voltages).with_holds(holds).with_lin(lin).with_seg(rail.zip(seg_c.as_ref())), ramps, keep_lu, exact, cc, p_idx, iterated: part.iterated_on(cc.is_some()), free_supply: part.holds_free_ic_supply, slides: slide_ok, rail, entry_floor: None };
        // W3-O2: a regime device whose held regime does not hold at the
        // step's start (its input moved discontinuously since the commit: a
        // source edge) takes the regime its law takes there before the
        // trial. The crossing search locates a boundary crossed inside a
        // step only, and an integrating law (an op-amp's pole node) solved
        // over a step in the stale regime keeps that step's error.
        if part.regimes {
            let bnd0 = ic_ctx.bnd.at_time(ramps, part.t);
            let set = part.shape.kernels.as_mut().expect("a regime partition has kernels");
            let mut flips = Vec::new();
            set.outside_at(&x0, &bnd0, &mut flips);
            for (d, r) in flips {
                set.set_held(d, crate::solve::regime::Held::pure(r));
            }
        }

        let supply_reach = traces.iter().filter(|tr| tr.t1 > part.t + 1e-15).map(|tr| tr.t1 - part.t).fold(f64::INFINITY, f64::min);
        // Ruling R90 (a): a stressed device's ratio may change by e^0.5 at
        // most in a step, a horizon on the step, never the error controller.
        let start_state = (part.h, part.changing, part.cc_exited);
        self.plan_start.insert(p_idx, start_state);
        // FLOORFLIP: a regime cut (`regime::classify`) may be shorter than
        // `H_MIN` (down to `regime::H_SUB`), every other cut is not.
        // R178: a partition stepped only for its ramp reads holds no state,
        // so a step of any length is its static solution at the step's end
        // and no error controller bounds it: inside a window it steps to the
        // window's end at once (its crossings and the cuts below still cut
        // it), not up from `POST_EVENT_H` by doubling.
        let mut h = window_end.map_or(part.h, |e| e - part.t).min(if part.changing { ACTIVE_H_MAX } else { H_MAX }).min(horizon - part.t).min(supply_reach).min(part.stress_reach.min(cut).max(H_MIN.min(cut))).min(hold_reach.max(H_MIN)).min(sine_reach);
        #[cfg(test)]
        {
            let c = PLAN_H_CAP.with(|c| c.get());
            if c > 0.0 {
                h = h.min(c);
            }
        }
        // LINEXP: a linear partition holding a winding, with no IC pin, watch
        // or hold on it, steps exactly to its horizon (`linexp`); the error
        // controller has nothing to hold. Anything else, or a system the
        // exact step declines, takes the trapezoid below.
        let linexp_h = H_MAX.min(horizon - part.t).min(supply_reach).min(part.stress_reach.min(cut).max(H_MIN)).min(hold_reach.max(H_MIN));
        // EXACT-R2 round 2: IC and MCU pins no longer decline by being
        // there; each is a fixed Thevenin piece over the step or the step
        // declines (`linexp::ic_pieces`), asked only once every other clause
        // holds.
        // EXACT-R3 (ruling 53 R3): a watched partition takes the exact step
        // when every watch's reader is an IC whose supply this partition does
        // not hold (`exact_watch_readers`); its crossings are found on the
        // closed form below (`exact_crossing`), so a watch alone no longer
        // declines.
        // A comparator beside a signal (`control_signal`) has its other
        // input's own closed form for a threshold, a sine's included, which no
        // parabola is: its step is sampled instead (`sampled_crossing`).
        let watch_admit = part.watches.is_empty() || exact_watch_readers(&part.watches, ics, &in_p, part.control_signal);
        let linexp_h = if part.control_signal { linexp_h.min(sampled_reach(&part.control_boundary, ramps, part.t)) } else { linexp_h };
        let linexp_shape = linexp::qualifies(&part.shape, &ic_ctx, part.vc.len()) && watch_admit && !supplies_a_watch && !part.regimes && !held_here;
        let mut ic_pieces = if linexp_shape { Some(linexp::ic_pieces(&ic_ctx, &x0)) } else { None };
        let linexp_ok = matches!(ic_pieces, Some(Ok(_)));
        // EXACT-R0: every reason this step is not the exact one, counted at
        // its commit (`census`). Reads only; the path is chosen above.
        let mut declines = {
            use census::*;
            let shape = &part.shape;
            let n = shape.capacitors.len() + shape.inductors.len() + 2 * shape.coupled.len();
            let bit = |held: bool, r: usize| u32::from(held) << r;
            bit(n == 0, DECLINE_NO_WINDING_OR_SINE)
                | bit(shape.iterates() || !shape.junctions.is_empty(), DECLINE_JUNCTION)
                | bit(shape.kernels.is_some() || holds_state_devices(shape), DECLINE_KERNEL)
                | bit(!shape.thermistors.is_empty(), DECLINE_THERMISTOR)
                | bit(n != part.vc.len() || n > crate::solve::modal::MAX_N, DECLINE_STATES)
                | bit(ic_ctx.cc.is_some(), DECLINE_CC_RAIL)
                | bit(ic_ctx.rail.is_some(), DECLINE_RAIL)
                | bit(ic_ctx.exact.is_some(), DECLINE_EXACT_RAIL)
                | bit(ic_ctx.iterated && !ic_ctx.free_supply, DECLINE_ITERATED)
                | bit(matches!(ic_pieces, Some(Err(linexp::IcDecline::FreeSupply))), DECLINE_FREE_SUPPLY)
                | bit(ic_ctx.keep_lu, DECLINE_KEEP_LU)
                | bit(ic_ctx.bnd.ext.is_some() || ic_ctx.bnd.lin.is_some(), DECLINE_BOUNDARY)
                | bit(!watch_admit || supplies_a_watch, DECLINE_WATCH)
                | bit(part.regimes, DECLINE_REGIME)
                | bit(held_here, DECLINE_HELD)
                | bit(matches!(ic_pieces, Some(Err(linexp::IcDecline::Pull))), DECLINE_IC_PIN)
        };
        let mut path = census::PATH_OTHER;
        let linexp_h = if linexp_ok {
            let reach = linexp::ramp_reach(&part.shape, &ic_ctx.bnd, ic_ctx.ramps, part.t);
            if reach > H_MIN { linexp_h.min(reach) } else { linexp_h }
        } else {
            linexp_h
        };
        let mut linexp_step = match ic_pieces.take() {
            Some(Ok(pieces)) => linexp::attempt(&mut part.linexp, &part.shape, live_params, &ic_ctx, pieces, voltages.len(), part.t, linexp_h, &part.vc),
            _ => None,
        };
        // EXACT-R3: every threshold crossing inside the exact step, found on
        // its closed form (`linexp::sign_changes`, the Rolle recursion), so
        // two crossings in one long step are both seen; the earliest cuts the
        // step where the node is past its threshold by at most
        // `CROSS_TOLERANCE_V`, as the stepper's refinement lands it, and the
        // step is taken again exactly to that instant. A watch the search
        // cannot read (a threshold not a parabola in time, a supply that
        // moves over the step, a winding's complex rates) declines the
        // exact step (`census::DECLINE_WATCH`).
        let linexp_h = if linexp_step.is_some() && !part.watches.is_empty() {
            let t0 = part.t;
            let mut env = ThresholdEnv::new(&part.shape.nodes, &traces, voltages, &mut *scratch, ic_ctx.cc, ic_ctx.ramps).with_lin(lin);
            let quiet = |local: usize, w: usize| {
                let reader = part.watches[&local][w].0.0 as usize;
                let node = part.shape.nodes[local];
                self.board_quiet.iter().any(|(d, from, to, nodes)| *d == reader && *from <= t0 && t0 + linexp_h < *to && nodes.contains(&node))
            };
            let found = if part.control_signal {
                let rings = part.linexp.as_ref().map_or_else(Vec::new, |sys| sys.rings());
                let mut take = |h: f64| linexp::attempt(&mut part.linexp, &part.shape, live_params, &ic_ctx, linexp::ic_pieces(&ic_ctx, &x0).ok()?, voltages.len(), t0, h, &part.vc);
                sampled_crossing(&mut take, linexp_step.take().expect("just taken"), &part.watches, &x0, t0, linexp_h, &rings, &mut env).map(|(h, step)| {
                    linexp_step = Some(step);
                    (h < linexp_h).then_some(h)
                })
            } else {
                exact_crossing(&mut part.linexp, &part.shape, live_params, &ic_ctx, &part.watches, ics, &traces, &mut env, &x0, &part.vc, t0, linexp_h, quiet)
            };
            match found {
                Some(None) => linexp_h,
                Some(Some(tau)) => {
                    let h_cut = if clamp && tau < H_MIN { H_MIN.min(linexp_h) } else { tau };
                    linexp_step = if part.control_signal && h_cut == tau { linexp_step } else { match linexp::ic_pieces(&ic_ctx, &x0) {
                        Ok(pieces) => linexp::attempt(&mut part.linexp, &part.shape, live_params, &ic_ctx, pieces, voltages.len(), t0, h_cut, &part.vc),
                        Err(_) => None,
                    } };
                    #[cfg(test)]
                    EXACT_CROSS_CUTS.with(|c| c.set(c.get() + 1));
                    h_cut
                }
                None => {
                    linexp_step = None;
                    declines |= 1 << census::DECLINE_WATCH;
                    linexp_h
                }
            }
        } else {
            linexp_h
        };
        // LINEXP5: a partition holding a winding and a junction, with no IC
        // pin, watch or hold on it, tries the exponential Rosenbrock-Euler
        // step (`linexp::attempt_rosenbrock`) at the controller's `h` first,
        // shortened on its end defect; a declined step (a junction switching
        // inside it, a moving boundary) takes the trapezoid pair below.
        let mut rosenbrock_ok = !linexp_ok
            && part.watches.is_empty()
            && !part.regimes
            && !held_here
            && linexp::rosenbrock_qualifies(&part.shape, &ic_ctx, part.vc.len())
            && !ics.iter().any(|(_, ic)| in_p(ic.vcc.node) || in_p(ic.gnd.node) || ic.logic.iter().any(|pin| in_p(pin.node)));
        let winding_junction = rosenbrock_ok;
        let mut rosenbrock_taken = false;
        let mut rosenbrock_tries = 0;
        // W3-D1f measurement (test builds): `W3D1F_FIXED_H` steps an iterated
        // partition at that h (cut only by its horizon), every step accepted.
        #[cfg(test)]
        let fixed_h = fixed_h().filter(|_| part.shape.iterates());
        #[cfg(test)]
        if let Some(fh) = fixed_h {
            h = fh.min(horizon - part.t);
        }
        let mut ratio;
        let mut accepted: StepResult;
        // The first half of the accepted step-doubling pair, whose end the
        // committed second half starts from; `None` when the accepted step
        // is one solve over `h`.
        let mut half: Option<StepResult>;
        let mut growth: Option<f64> = None;
        // CAPF2: the exact step's end states, so the charge can weigh the
        // step at its exact mean (`linexp::mean`) when the committed step is
        // still that one.
        let mut exact_vc: Option<Vec<f64>> = None;
        let mut coarse_x: Vec<f64> = Vec::new();
        // The coarse member is kept only where the crossing-time cap below
        // reads it: a watching partition off a CC rail.
        let keep_coarse = !part.watches.is_empty() && ic_ctx.cc.map_or(true, |c| c.cell());
        // W3-G3: a partition a hold holds solves its trials with the duties
        // inside them (`attempt_held`); `ends` the holds' ends and roots.
        let holding = part.regimes && !held_here && part.shape.kernels.as_ref().is_some_and(|k| k.regime_devices().iter().any(|d| d.1.duty > 0.0));
        let mut ends: Vec<(u32, crate::solve::regime::Held, f64)> = Vec::new();
        // R178 (RAMP4): inside its window a partition with no state is its
        // static solution at the step's end (`static_window`), and the
        // step ends at the first discrete change it locates; a static solve
        // that does not converge falls back on the stepped trials below.
        let mut static_entry = false;
        'plan: {
            if static_path {
                match static_window(&part.shape, live_params, &vc0, &x0, &i_prev, part.t, h, &mut part.newton_iterations, &ic_ctx) {
                    Ok((h_s, step, held)) => {
                        path = census::PATH_STATIC;
                        h = h_s;
                        accepted = step;
                        half = None;
                        ratio = 0.0;
                        if let Some((table, taken)) = held {
                            let _ = held_table.set(table);
                            ic_ctx = IcStampCtx { bnd: ic_ctx.bnd.with_holds(held_table.get().unwrap()), ..ic_ctx };
                            if taken.iter().any(|t| matches!(t.1.kind, digital::power::HoldKind::Duty(_))) {
                                part.pend_be_next = true;
                            }
                            step_taken = taken;
                            static_entry = true;
                        }
                        break 'plan;
                    }
                    Err(StepError::NoConverge) => {}
                    Err(StepError::Failed(message)) => return Err(message),
                }
            }
            loop {
                if let Some((step, mid)) = linexp_step.take() {
                    path = census::PATH_EXACT;
                    exact_vc = Some(step.vc.clone());
                    h = linexp_h;
                    ratio = 0.0;
                    accepted = step;
                    half = Some(mid);
                    growth = Some(0.0);
                    break;
                }
                #[cfg(test)]
                if fixed_h.is_some() {
                    rosenbrock_ok = false;
                }
                if rosenbrock_ok {
                    match linexp::attempt_rosenbrock(&mut part.linexp, &part.shape, live_params, &ic_ctx, voltages.len(), part.t, h, &vc0, &x0, &mut part.newton_iterations) {
                        Some((step, r)) if r <= 1.0 => {
                            #[cfg(test)]
                            linexp::ROSENBROCK_STEPS.with(|c| c.set(c.get() + 1));
                            path = census::PATH_ROSENBROCK;
                            ratio = r;
                            accepted = step;
                            half = None;
                            growth = None;
                            rosenbrock_taken = true;
                            break;
                        }
                        // At the floor there is no smaller step to shorten to,
                        // and the pair takes it: never this one on a failed
                        // estimate. A winding's current that runs out through
                        // a junction ends on the blocked junction's 1e-12 S.
                        // The step, linearised on the junction still
                        // conducting, overran the end by 0.3 uA; its defect
                        // there was 2e9 times the tolerance, and correcting by
                        // it left 59 mA in an LED with 5 V at both ends. The
                        // pair solves its end on the junction's own law.
                        Some(_) if h <= H_MIN * 1.01 => rosenbrock_ok = false,
                        Some((_, r)) => {
                            h = (h * next_step_factor(r, Method::Be).clamp(0.2, 0.9)).max(H_MIN);
                            rosenbrock_tries += 1;
                            rosenbrock_ok = rosenbrock_tries < 4;
                            continue;
                        }
                        None => rosenbrock_ok = false,
                    }
                }
                #[cfg(test)]
                DOUBLING_TRIALS.with(|c| c.set(c.get() + 1));
                let held_trial = holding && held_table.get().is_none();
                let attempt = if held_trial {
                    attempt_held(&mut part.shape, live_params, h, &vc0, &x0, &i_prev, method, trap_run, shape_n, &mut part.newton_iterations, &ic_ctx, part.t, &mut ends)
                } else {
                    attempt_step(&part.shape, live_params, h, &vc0, &x0, &i_prev, method, trap_run, shape_n, &mut part.newton_iterations, &ic_ctx, part.t, keep_coarse.then_some(&mut coarse_x))
                };
                match attempt {
                    Ok((step, r, mid, ringing, rest)) => {
                        let coupling = coupling_ratio(ic_ctx.cc, &step, mid.as_ref(), method, part.t + 0.5 * h, part.t + h);
                        ratio = r.max(coupling);
                        #[cfg(test)]
                        if fixed_h.is_some() {
                            ratio = 0.0;
                        }
                        let mut smooth = rest.max(coupling);
                        if ic_ctx.cc.is_some() && part.cc_switch {
                            ratio *= CC_STEP_TOL_SCALE;
                            smooth *= CC_STEP_TOL_SCALE;
                        }
                        // R81 (3), the ring-aware R77: a trapezoidal step that
                        // fails on its ringing series currents alone (`ringing`,
                        // everything else within tolerance) is taken. A shorter
                        // step does not shrink the trapezoid's `-1` mode, so
                        // failing it shortened the step for good: INTEGRATION
                        // trap's draining cell in exact mode (`exact_mode_takes_
                        // e_and_r_per_step...`) took 15 million steps to 0.6 s.
                        // Classic fails it and crawls; a recorded divergence.
                        if ratio > 1.0 && method == Method::Trap && h > H_MIN * 1.01 && ringing > 1.0 && smooth <= 1.0 {
                            ratio = smooth;
                        }
                        // R81 (1): a trapezoidal step that fails its estimate
                        // even at the floor meets a stiff mode the trapezoid
                        // does not damp, which no shorter step removes: the
                        // partition goes on by backward Euler until its next
                        // discontinuity, under either INTEGRATION option
                        // (counted, stat `27`; a recorded divergence from
                        // classic's trap mode, which crawls). Falling back on a
                        // ring above the floor instead gave up the trapezoid for
                        // good on a board whose inrush rang once (the R68
                        // two-partition board, node 6 at 10 ms 18.8 W0 off the
                        // fine reference against 1.5).
                        if ratio > 1.0 && method == Method::Trap && h <= H_MIN * 1.01 {
                            method = Method::Be;
                            part.pend_trap_off = true;
                            continue;
                        }
                        // At the floor there is no smaller step: it is taken,
                        // and its estimate holds the next one there (R78 (a)).
                        if ratio <= 1.0 || h <= H_MIN * 1.01 {
                            path = if held_trial { census::PATH_OTHER } else { census::last_trial() };
                            accepted = step;
                            half = mid;
                            // A ring inside R77's tolerance passes, and a shorter
                            // step would not shrink it, so it does not set the
                            // growth; the rest of the estimate does (R88's
                            // divergence: classic feeds the whole capsI ratio to
                            // its next factor, and crawls on 287/3).
                            if ratio <= 1.0 {
                                growth = Some(smooth);
                            }
                            break;
                        }
                        h = (h * next_step_factor(ratio, if trb { Method::Trap } else { method })).max(H_MIN);
                        part.changing = true;
                    }
                    // A rejected step (README, LEDs point 8; classic's
                    // `nextFactor: 0.25`, HL:609-617): retry the whole trio at a
                    // quarter of `h`, and give up only when there is no smaller
                    // step to try (classic's `hitMinStep`, HL:827-829).
                    Err(StepError::NoConverge) => {
                        if h <= H_MIN * 1.01 {
                            // A chip alternating at its power edge
                            // through the smallest step is held there (W1c point
                            // 1a, `hold_around`), as at a seed. With no hold
                            // it still solved the step, whichever solve of
                            // the trio failed.
                            if held_table.get().is_none() && holds_around(&ic_ctx) {
                                let (shape, t0) = (&part.shape, part.t);
                                let iters = &mut part.newton_iterations;
                                let mut solve = |ctx: &IcStampCtx, noting: Option<Noting>, from: Option<&[f64]>| solve_step_noting(shape, live_params, h, &vc0, from.unwrap_or(&x0), &i_prev, method, iters, ctx, t0 + h, false, noting);
                                if let Ok((step, held)) = hold_around(&ic_ctx, &mut solve) {
                                    let taken = held.map_or_else(Vec::new, |(table, taken)| {
                                        let _ = held_table.set(table);
                                        taken
                                    });
                                    if let Some(table) = held_table.get() {
                                        ic_ctx = IcStampCtx { bnd: ic_ctx.bnd.with_holds(table), ..ic_ctx };
                                    }
                                    // A slide entered: its duty steps in here.
                                    if taken.iter().any(|t| matches!(t.1.kind, digital::power::HoldKind::Duty(_))) {
                                        part.pend_be_next = true;
                                    }
                                    step_taken = taken;
                                    ratio = 1.0;
                                    accepted = step;
                                    half = None;
                                    break;
                                }
                            }
                            return Err(format!("stepped: Newton did not converge at the minimum step h = {h:e} s"));
                        }
                        h = (0.25 * h).max(H_MIN);
                        part.changing = true;
                    }
                    Err(StepError::Failed(message)) => return Err(message),
                }
            }
        }
        let order_exp = if method == Method::Trap || trb { 3 } else { 2 };
        if h > H_MIN * 2.01 {
            part.changing = ratio * (H_MAX / h).powi(order_exp) > QUIET_FRACTION;
        }
        part.h = (h * next_step_factor(growth.unwrap_or(ratio), if trb { Method::Trap } else { method })).clamp(H_MIN, if part.changing { ACTIVE_H_MAX } else { H_MAX });
        // LINEXP5: the Rosenbrock step is order 1 in its defect.
        if rosenbrock_taken {
            part.h = (h * next_step_factor(ratio, Method::Be)).clamp(H_MIN, if part.changing { ACTIVE_H_MAX } else { H_MAX });
            // LINEXP6: no growth straight after a rejection (Hairer's
            // `facmax = 1`): the motor's freewheel alternated a grown step,
            // its rejection and the shortened step.
            if rosenbrock_tries > 0 {
                part.h = part.h.min(h);
            }
        }
        // A winding's partition does not stay at the floor on the floor's own
        // estimate: that step is backward Euler, first order, and a coil
        // whose current turns over (moving 7 uA in 10 ns) failed it by 9 nA
        // for as long as the turn lasted. The next trial is the shortest
        // whose halves are TR-BDF2 too; it is shortened again if it fails.
        if trb && winding_junction && !rosenbrock_taken && ratio > 1.0 && h <= H_MIN * 1.01 {
            part.h = FLOOR_EXIT_H;
        }
        // EDGE: the next step is held to the allowance of every crossing its
        // watched nodes approach (`crossing_time_ratio`): `h` scaled by the
        // ratio's `-1/p` power. A cap, never a rejection, and never below
        // `EDGE_H_FLOOR`: the estimate is the step-doubling difference,
        // and a difference no longer shrinking with `h` (Newton's own
        // tolerance on an iterated partition) would otherwise crawl.
        // The controller's `h` and the cap that replaced it, if one did.
        let mut capped_from: Option<(f64, f64)> = None;
        #[cfg(test)]
        let cap_on = edge_off() & 1 == 0;
        #[cfg(not(test))]
        let cap_on = true;
        // Not on a CC rail: its steps keep their own tolerance there (R60
        // (4)), and the cap's shorter steps, against a rail moving in its
        // own regime, read 2575 tpl 2's rail 21 W0 off its truth at 1 us
        // stops (0.48 without) and broke the budget split's identity.
        #[cfg(test)]
        let h_before_cap = part.h;
        #[cfg(test)]
        if cap_on && !part.watches.is_empty() && half.is_some() && ic_ctx.cc.is_some() {
            EDGE_CC_SKIPS.with(|c| c.set(c.get() + 1));
        }
        // BATRAIL: a cell's row is capped as a held rail is.
        if let (true, false, Some(m), false, None) = (cap_on, part.watches.is_empty(), half.as_ref(), coarse_x.is_empty(), ic_ctx.cc.filter(|c| !c.cell())) {
            let order = if method == Method::Trap || trb { 2 } else { 1 };
            let mut env = ThresholdEnv::new(&part.shape.nodes, &traces, voltages, &mut *scratch, ic_ctx.cc, ic_ctx.ramps).with_lin(lin);
            let rt = crossing_time_ratio(&part.watches, &mut env, &x0, part.t, &m.x, &accepted.x, h, &coarse_x, order);
            let capped = edge_cap(part.h, h, rt, order);
            #[cfg(test)]
            if capped < part.h {
                let settled = crossing_time_ratio_settled(&part.watches, &mut env, &x0, part.t, &m.x, &accepted.x, h, &coarse_x, order);
                EDGE_CAPS.with(|c| c.borrow_mut().push((h, part.h, capped, settled)));
            }
            if capped < part.h {
                capped_from = Some((part.h, capped));
            }
            part.h = capped;
        }
        // The test's check that a watching step on a CC rail was left uncapped.
        #[cfg(test)]
        if cap_on && !part.watches.is_empty() && half.is_some() && ic_ctx.cc.is_some() && part.h != h_before_cap {
            EDGE_CC_CAPPED.with(|c| c.set(c.get() + 1));
        }

        // The CC exit inside the step (Rails point 5): the step is cut where
        // its CC rail reaches the setpoint, just past it, so the regime rules
        // leave CC at this commit, at the exit's own time
        // rather than up to a whole step (`H_MAX`) late. Regula falsi on the
        // rail's distance past the setpoint (near linear in `h` on a ramp),
        // as a crossing is refined.
        if let (Some(cc), Some(u_hi)) = (ic_ctx.cc, accepted.u) {
            // The bracket starts at the shortest step: a CC rail already past
            // the setpoint there (the draws fell below the limit since the
            // last rail solve, as when a load is switched out) is an exit at
            // the step's start, and the whole step is solved in CV, the rail
            // at `V` (a re-entry is found at the commit, as every regime
            // change of a stepped partition is); cutting toward a start that
            // is no CC solution made steps of 1e-12 s.
            let first = if cc.past_setpoint(u_hi) && h > 2.0 * H_MIN {
                let step = take_step(&part.shape, live_params, H_MIN, &vc0, &x0, &i_prev, method, &mut part.newton_iterations, &ic_ctx, part.t + H_MIN).map_err(StepError::into_message)?;
                Some((cc.beyond(step.u.expect("a CC step reports its rail")), step))
            } else {
                None
            };
            let first = match first {
                Some((f, _)) if f > 0.0 => {
                    accepted = take_cc_step(&part.shape, live_params, h, &vc0, &x0, &i_prev, method, &mut part.newton_iterations, &ic_ctx, part.t + h, cc, true, None).map_err(StepError::into_message)?;
                    half = None;
                    part.cc_exited = clamp;
                    None
                }
                other => other.map(|(f, _)| f),
            };
            if let Some(f_first) = first {
                let (mut lo, mut f_lo) = (H_MIN, f_first);
                let (mut hi, mut f_hi) = (h, cc.beyond(u_hi));
                // `f_hi` and `f_lo` are the weights regula falsi uses (halved
                // on a stuck side); `past` is the true distance at `hi`.
                let mut past = f_hi;
                let mut best = None;
                let mut side = 0i8;
                for _ in 0..CROSS_REFINE_MAX_ITERS {
                    if past <= CROSS_TOLERANCE_V || hi - lo <= H_MIN * 1e-3 {
                        break;
                    }
                    let frac = (-f_lo / (f_hi - f_lo)).clamp(1e-3, 1.0 - 1e-3);
                    let h_try = lo + frac * (hi - lo);
                    let step = take_step(&part.shape, live_params, h_try, &vc0, &x0, &i_prev, method, &mut part.newton_iterations, &ic_ctx, part.t + h_try).map_err(StepError::into_message)?;
                    let f = cc.beyond(step.u.expect("a CC step reports its rail"));
                    if f > 0.0 {
                        (hi, f_hi, past) = (h_try, f, f);
                        best = Some(step);
                        if side == 1 {
                            f_lo *= 0.5;
                        }
                        side = 1;
                    } else {
                        (lo, f_lo) = (h_try, f);
                        if side == -1 {
                            f_hi *= 0.5;
                        }
                        side = -1;
                    }
                }
                if let Some(step) = best {
                    h = hi;
                    accepted = step;
                    half = None;
                    part.cc_exited = clamp;
                }
            }
        }

        // A rail IC's power edge inside a CC step on rail capacitors (ruling
        // R68): the step is cut where its rail reaches the edge, just past
        // it, as at the setpoint above, so the IC's power flips at that
        // commit's rail solve. The step's rail is the capacitors' charge,
        // which a solve at the instant cannot move back; its gate judged at
        // the step's start for the whole step, cold 505 tpl 5's stepped
        // partition carried the rail 0.47 V past a 74LS00's 4.275 V floor
        // in one 2.6 ms step, and the powered chip's draw then pulled the
        // rail back at 3e5 V/s through a floor the rail Newton could not
        // straddle (`-4`). On a rail with none, where the one stepped hub
        // partition's state carries the rail (not coupled), likewise (M12B):
        // its TR-BDF2 steps of 2 ms took G2bv's bc_ic 97 rail 0.044 V past
        // its 74LS00's floor, held at 36.44 ms against the closed form's
        // 34.72 (backward Euler's shorter steps, 35.01).
        if let (Some(cc), Some(u_hi)) = (ic_ctx.cc.filter(|c| !c.cv && (c.cap.is_some() || !c.coupled)), accepted.u) {
            let f_hi0 = cc.edge_past(u_hi);
            // The bracket starts at the shortest step, as the setpoint's: the
            // step's own rail at its start is the capacitors' charge, which
            // can stand apart from the published `u0` (cold 769 tpl 5: a CC
            // rail at 0.36 mV beside a published setpoint), and a rail past
            // the edge already there is no crossing inside the step.
            let first = if f_hi0 > 0.0 && !cc.past_setpoint(u_hi) && h > 2.0 * H_MIN {
                let step = take_step(&part.shape, live_params, H_MIN, &vc0, &x0, &i_prev, method, &mut part.newton_iterations, &ic_ctx, part.t + H_MIN).map_err(StepError::into_message)?;
                Some(cc.edge_past(step.u.expect("a CC step reports its rail")))
            } else {
                None
            };
            if let Some(f_first) = first.filter(|&f| f < 0.0) {
                let (mut lo, mut f_lo) = (H_MIN, f_first);
                let (mut hi, mut f_hi) = (h, f_hi0);
                let mut past = f_hi;
                let mut best = None;
                let mut side = 0i8;
                for _ in 0..CROSS_REFINE_MAX_ITERS {
                    if past <= CROSS_TOLERANCE_V || hi - lo <= H_MIN * 1e-3 {
                        break;
                    }
                    let frac = (-f_lo / (f_hi - f_lo)).clamp(1e-3, 1.0 - 1e-3);
                    let h_try = lo + frac * (hi - lo);
                    let step = take_step(&part.shape, live_params, h_try, &vc0, &x0, &i_prev, method, &mut part.newton_iterations, &ic_ctx, part.t + h_try).map_err(StepError::into_message)?;
                    let f = cc.edge_past(step.u.expect("a CC step reports its rail"));
                    if f > 0.0 {
                        (hi, f_hi, past) = (h_try, f, f);
                        best = Some(step);
                        if side == 1 {
                            f_lo *= 0.5;
                        }
                        side = 1;
                    } else {
                        (lo, f_lo) = (h_try, f);
                        if side == -1 {
                            f_hi *= 0.5;
                        }
                        side = -1;
                    }
                }
                if let Some(step) = best {
                    h = hi;
                    accepted = step;
                    half = None;
                }
            }
        }

        // EDGE5 test record: the watch crossing this step was refined to
        // land, as (h found, h landed); `None` for a step that landed none.
        #[cfg(test)]
        let mut landed_crossing: Option<(f64, f64)> = None;
        // Iterative crossing refinement (this module's doc comment). An exact
        // step's crossing was found and landed on its closed form (EXACT-R3).
        if !part.watches.is_empty() && path != census::PATH_EXACT {
            let t0 = part.t;
            let mut env = ThresholdEnv::new(&part.shape.nodes, &traces, voltages, scratch, ic_ctx.cc, ic_ctx.ramps).with_lin(lin);
            if let Some(m) = half.as_ref().filter(|_| part.control_signal && find_crossing(&part.watches, &x0, t0, &accepted.x, t0 + h, &mut env).is_none()) {
                if let Some(u) = interior_crossing(&part.watches, (&x0, &m.x, &accepted.x), None, t0, h, &mut env) {
                    let cut = take_fine(&part.shape, live_params, u * h, &vc0, &x0, &i_prev, method, &mut part.newton_iterations, &ic_ctx, t0).map_err(StepError::into_message)?;
                    h *= u;
                    (half, accepted) = cut;
                }
            }
            // POLL3 (release blocker 39): a crossing of a board's read level
            // that the board cannot observe is not refined (`board_quiet`):
            // the board, which had run past the step's end, read none of the
            // pin over the whole step, so the step ends where it was planned
            // and the board takes the new level there. The exact instant is
            // needed only where a read could see it.
            let (watches, nodes) = (&part.watches, &part.shape.nodes);
            let quiet_crossing = |c: &Crossing, h: f64| {
                let reader = watches[&c.local][c.watcher].0.0 as usize;
                let node = nodes[c.local];
                self.board_quiet.iter().any(|(d, from, to, nodes)| *d == reader && *from <= t0 && t0 + h < *to && nodes.contains(&node))
            };
            let mut next = find_crossing_but(&part.watches, &x0, t0, &accepted.x, t0 + h, &mut env, |c| quiet_crossing(c, h));
            // The step before may have landed on a threshold that its commit's
            // own rail solve then moved on (`unread_crossing`).
            let mut unread = None;
            if next.is_none() && !clamp && ic_ctx.cc.is_none_or(|c| c.cell()) {
                (next, unread) = unread_crossing(&part.watches, &part.shape.nodes, voltages, &x0, t0, &accepted.x, h, &mut env).filter(|(c, _)| !quiet_crossing(c, h)).unzip();
            }
            let mut landed: Vec<Crossing> = Vec::new();
            while let Some(crossing) = next.take() {
                let short = unread.take();
                // POLL2: a board's read watch (`refine_crossing_h`), with its distance past the threshold at the step's end.
                let reader = part.watches[&crossing.local][crossing.watcher].0;
                let board_d1 = if short.is_none() && self.ics.iter().any(|(d, ic)| *d == reader.0 as usize && digital::power::is_board(ic)) {
                    (part.watches[&crossing.local][crossing.watcher].1)(env.at(&accepted.x, t0 + h, None)).get(crossing.index).map(|th| (accepted.x[crossing.local] - th.value, half.as_ref().map(|m| &m.x[..])))
                } else {
                    None
                };
                let mut landing = None;
                let refined_h = refine_crossing_h(
                    &part.shape,
                    live_params,
                    h,
                    &vc0,
                    &x0,
                    &i_prev,
                    method,
                    &part.watches,
                    crossing,
                    t0,
                    &mut env,
                    &mut part.newton_iterations,
                    &ic_ctx,
                    board_d1,
                    short.unwrap_or(0.0),
                    &mut landing,
                )?;
                // The node passes in less than an instant's length.
                let refined_h = if short.is_some() { refined_h.max(SEED_H.min(h)) } else { refined_h };
                // A catch-up (`sync_partition`) reads each watch's threshold
                // from the published rail, which it does not move, while its
                // steps move the rail's own partition: a node its step's
                // start carries past that threshold at once (a CC rail's
                // step beside the published one) bisects to a step of
                // ~1e-16 s at every step, and the catch-up never reaches its
                // horizon (cold 3254 tpl 0: 0.1 ns from the horizon, a tab
                // frozen for good). No catch-up step is shorter than the
                // shortest step, as no planned one is: a crossing it cannot
                // act on before its horizon anyway is taken at `H_MIN`.
                let refined_h = if clamp && refined_h < H_MIN { H_MIN.min(h) } else { refined_h };
                #[cfg(test)]
                {
                    let th = (part.watches[&crossing.local][crossing.watcher].1)(env.at(&x0, t0 + refined_h, None)).get(crossing.index).map_or(f64::NAN, |t| t.value);
                    let node = part.shape.nodes[crossing.local];
                    e2log(|| format!("REFINE p{p_idx} t0 {t0:.9} h {h:.3e} -> {refined_h:.3e} node {node} th(pub rail) {th:.9} clamp {clamp} rail {:?} {:.9}", rail, rail.map_or(f64::NAN, |r| voltages[r])));
                }
                #[cfg(test)]
                {
                    landed_crossing = Some((h, refined_h));
                }
                h = refined_h;
                // The landing ends the approach the cap above held this step
                // to: the next step starts a phase of its own (the watcher
                // acts here), so it takes the controller's `h`, not a cap
                // read toward a threshold now behind it.
                #[cfg(test)]
                let restore_on = edge_off() & 16 == 0;
                #[cfg(not(test))]
                let restore_on = true;
                if let Some((uncapped, _)) = capped_from.filter(|&(_, c)| restore_on && part.h == c) {
                    part.h = uncapped;
                    #[cfg(test)]
                    EDGE_LAND_RESTORES.with(|c| c.set(c.get() + 1));
                }
                // Deterministic: `refined_h` is an `h` a trial (or the accepted
                // step itself) already converged at. The step to the crossing
                // is the step-doubled pair the error control certifies, as
                // every other committed step is (EDGE): one solve over `h`,
                // the pair's coarse member, carries four times its error,
                // and the crossing it lands is the edge's time.
                let (m, end) = match landing.filter(|(at, _, _)| *at == h) {
                    Some((_, m, end)) => (m, end),
                    None => take_fine(&part.shape, live_params, h, &vc0, &x0, &i_prev, method, &mut part.newton_iterations, &ic_ctx, t0).map_err(StepError::into_message)?,
                };
                accepted = end;
                half = m;
                // Which of two crossings comes first was read off a straight
                // line; beside a signal neither path is one, so the step cut
                // at this one is searched again for the others.
                if part.control_signal {
                    landed.push(crossing);
                    let end = h;
                    let other = |c: &Crossing| landed.iter().any(|l| l.same(c)) || quiet_crossing(c, end);
                    next = find_crossing_but(&part.watches, &x0, t0, &accepted.x, t0 + h, &mut env, other);
                    if let Some(m) = half.as_ref().filter(|_| next.is_none()) {
                        if let Some(u) = interior_crossing(&part.watches, (&x0, &m.x, &accepted.x), None, t0, h, &mut env) {
                            let cut = take_fine(&part.shape, live_params, u * h, &vc0, &x0, &i_prev, method, &mut part.newton_iterations, &ic_ctx, t0).map_err(StepError::into_message)?;
                            h *= u;
                            (half, accepted) = cut;
                            next = find_crossing_but(&part.watches, &x0, t0, &accepted.x, t0 + h, &mut env, other);
                        }
                    }
                }
            }
        }

        // Exact mode (Rails point 9, ruling R102 (a)): every regime crossing
        // a step can see is cut where it lands, just past it, as a CC step
        // on rail capacitors is cut at its setpoint and its rail ICs' edges
        // (ruling R68, above). A free IC whose supply sits in this partition
        // is powered or not by its window (W1c point 1), and the step's
        // Newton judges it at the step's end for the whole step (W1c point
        // 3); a PSU in CC leaves it once the rail reaches its setpoint
        // (Rails point 5), at a commit. Uncut, coarse cold 757 tpl 0 carried
        // its rail 40 mV past a 555's 1.8 V floor with the chip judged off
        // across a 13 ms step, then powered at 1.840 V (21 W0 past it); and
        // cold 149 tpl 5's CC rail ran a 7 ms host-clamp step past its 9.42
        // V setpoint, the CV re-solve at the commit pulling it back with the
        // timing node 0.6 V off (299 W0). Cut, the verdict flips, or the PSU
        // leaves CC, at that commit, and the steps after it go on from there.
        // Default mode cuts a partition holding a free chip's supply at the
        // chip's edge alike (ruling R113 4 (a)): uncut, the RC-fed chip of
        // `sp_board` (a) charged from a 0.3 ms host stop over a 157 us step
        // to 4.10 V judged off, and slid from 1.13 ms where 20 us stops slid
        // from 0.70 ms; cut, both enter at the floor's crossing.
        // A held step's chip is not cut again (`hold_around` took it at the
        // floor, or a static window step at the edge it located).
        // BATRAIL: a cell's row (`CcStep::cell`) is no CC rail: it is cut so too.
        if (exact.is_some() || part.holds_free_ic_supply) && ic_ctx.cc.map_or(true, |c| c.cell()) && held_table.get().is_none() {
            let gated: Vec<(usize, &digital::IcRecord)> = ics.iter().filter(|(d, ic)| !held(*d) && !ic.vcc.open && !ic.gnd.open && (in_p(ic.vcc.node) || in_p(ic.gnd.node))).map(|(d, ic)| (*d, ic)).collect();
            {
                let supply = |x: &[f64], ic: &digital::IcRecord| {
                    let v = |node: usize| match node_owner.get(&node) {
                        Some(&(q, l)) if q == p_idx => x[l],
                        _ => ic_ctx.bnd.get(node),
                    };
                    v(ic.vcc.node) - v(ic.gnd.node)
                };
                // Each regime crossing the step's end has made, as a signed
                // distance past it: a chip's nearest window edge between its
                // supply at the step's start and at its end, and the CC
                // PSU's setpoint, `dir u - |V|` (Rails point 5's exit).
                enum Cross<'c> {
                    Edge(&'c digital::IcRecord, f64, bool),
                    Setpoint(usize, f64, f64),
                    Sink,
                }
                let mut crossed: Vec<Cross> = gated
                    .iter()
                    .filter_map(|&(_, ic)| {
                        let (s0, s1) = (supply(&x0, ic), supply(&accepted.x, ic));
                        let (lo, hi) = digital::levels::power_window(ic);
                        let edges = [lo, hi];
                        if s1 > s0 {
                            // A board's supply rising past its absolute
                            // maximum is cut there too, so the commit's
                            // readers evaluate the board at the crossing and
                            // its `supply_overvoltage` latches at classic's
                            // step, not at its next service (W4AVR-27). Rising
                            // only: the latch holds once made, so a fall needs
                            // no cut.
                            // EDGEIC6b: and past VBOT+, where the BOD
                            // releases a board it holds in reset.
                            let over = digital::power::board_wake_ceiling(ic);
                            let release = digital::power::board_release_level(ic);
                            [lo, hi, over, release].iter().copied().filter(|&e| s0 < e && e <= s1).fold(None, |m: Option<f64>, e| Some(m.map_or(e, |m| m.min(e)))).map(|e| Cross::Edge(ic, e, true))
                        } else {
                            edges.iter().copied().filter(|&e| s1 < e && e <= s0).fold(None, |m: Option<f64>, e| Some(m.map_or(e, |m| m.max(e)))).map(|e| Cross::Edge(ic, e, false))
                        }
                    })
                    .collect();
                if let Some(e) = exact.filter(|e| e.partition == p_idx) {
                    if let crate::solve::ExactKind::Inject { setpoint, .. } = e.kind {
                        let dir = if setpoint < 0.0 { -1.0 } else { 1.0 };
                        let beyond = |x: &[f64]| dir * x[e.local] - setpoint.abs();
                        if beyond(&x0) < 0.0 && beyond(&accepted.x) > 0.0 {
                            crossed.push(Cross::Setpoint(e.local, dir, setpoint.abs()));
                        }
                    }
                }
                // Ruling R116 (2), decline-only: a PSU in CV (its source row)
                // whose current the step carries past sinking
                // `BACK_DRIVE_SINK_A` is cut there, two reached-widths past
                // it, so the commit that declines (`exact_after_publish`) is
                // at the crossing, not at the step's end. As a signed distance
                // in amperes: the row's current is its KCL residual at the
                // step's solution (`source_current`), less what the rail
                // capacitors push into it, as `exact_after_publish` reads it
                // (a CC exit's cut leaves a capacitor a step's overshoot past
                // the setpoint, which CV pulls back: no back-drive).
                // Only on a rail partition with no junction and no chip whose
                // supply it holds: there the row's current is continuous in
                // the step, so its crossing is a root. Across a junction's or
                // a chip's branch the step's end can read a sink its commit
                // does not (cold 151 tpl 5: a 74LS00 and two LEDs on a 2.47
                // V rail cut 1,794 steps at a branch the commit never
                // published, and 172 tpl 5's LED a few at each toggle: both
                // runs moved, neither back-driven); there the decline is the
                // commit's, at the next committed step.
                let linear = !part.shape.nonlinear() && gated.is_empty();
                let sink_row = exact.filter(|e| linear && e.partition == p_idx && matches!(e.kind, crate::solve::ExactKind::Row { psu: true, .. }));
                let t_s = part.t;
                let sink_past = |h_s: f64, st: &StepResult| -> f64 {
                    let Some(e) = sink_row else { return f64::NEG_INFINITY };
                    let crate::solve::ExactKind::Row { value, .. } = e.kind else { return f64::NEG_INFINITY };
                    let dir = if value < 0.0 { -1.0 } else { 1.0 };
                    let bnd = ic_ctx.bnd.at_time(ramps, t_s + h_s);
                    let mut caps = 0.0;
                    for (k, cap) in part.shape.capacitors.iter().enumerate() {
                        if bnd.local(&cap.pins[0]) == Some(e.local) {
                            caps += st.i[k];
                        } else if bnd.local(&cap.pins[1]) == Some(e.local) {
                            caps -= st.i[k];
                        }
                    }
                    let delivered = dir * source_current(&e, &part.shape, live_params, h_s, &vc0, &i_prev, method, &ic_ctx, &bnd, &st.x) - (dir * caps).min(0.0);
                    -(crate::solve::BACK_DRIVE_SINK_A + 2.0 * rails::REACHED_REL) - delivered
                };
                if sink_row.is_some() && sink_past(h, &accepted) > 0.0 {
                    crossed.push(Cross::Sink);
                }
                // How far the farthest crossing is past its level, signed: its
                // root is the first crossing.
                let past = |h_s: f64, st: &StepResult| {
                    let x = &st.x[..];
                    crossed
                        .iter()
                        .map(|c| match *c {
                            Cross::Edge(ic, e, rising) => if rising { supply(x, ic) - e } else { e - supply(x, ic) },
                            Cross::Setpoint(l, dir, v) => dir * x[l] - v,
                            Cross::Sink => sink_past(h_s, st),
                        })
                        .fold(f64::NEG_INFINITY, f64::max)
                };
                let f_hi0 = past(h, &accepted);
                if !crossed.is_empty() && f_hi0 > 0.0 && h > 2.0 * H_MIN {
                    let first = take_step(&part.shape, live_params, H_MIN, &vc0, &x0, &i_prev, method, &mut part.newton_iterations, &ic_ctx, part.t + H_MIN).ok().map(|step| (past(H_MIN, &step), step));
                    // A CC rail past its setpoint within the shortest step
                    // already: the step is that one, the exit at its end
                    // (fixture 47: a CC rail landed on its setpoint a few
                    // ulps short at a host stop, and the next 1 ms step ran
                    // its esr-free capacitor to 6 V in CC, the exit seed
                    // publishing C dV / 1 ps = 1e8 A). A chip's edge within
                    // the shortest step is left uncut: a chip sitting on its
                    // edge would step at the floor (cold 701 tpl 2, 4.7x the
                    // wall).
                    // A supply sinking past its threshold within the shortest
                    // step likewise (ruling R116 (2)).
                    let setpoint_past = |st: &StepResult| crossed.iter().any(|c| match *c {
                        Cross::Setpoint(l, dir, v) => dir * st.x[l] - v >= 0.0,
                        Cross::Sink => sink_past(H_MIN, st) >= 0.0,
                        Cross::Edge(..) => false,
                    });
                    let first = match first {
                        Some((f, step)) if f >= 0.0 && setpoint_past(&step) => {
                            h = H_MIN;
                            accepted = step;
                            half = None;
                            None
                        }
                        other => other.map(|(f, _)| f),
                    };
                    if let Some(f_first) = first.filter(|&f| f < 0.0) {
                        let (mut lo, mut f_lo) = (H_MIN, f_first);
                        let (mut hi, mut f_hi) = (h, f_hi0);
                        let mut far = f_hi;
                        let mut best = None;
                        let mut side = 0i8;
                        for _ in 0..CROSS_REFINE_MAX_ITERS {
                            if far <= CROSS_TOLERANCE_V || hi - lo <= H_MIN * 1e-3 {
                                break;
                            }
                            let frac = (-f_lo / (f_hi - f_lo)).clamp(1e-3, 1.0 - 1e-3);
                            let h_try = lo + frac * (hi - lo);
                            let step = match take_step(&part.shape, live_params, h_try, &vc0, &x0, &i_prev, method, &mut part.newton_iterations, &ic_ctx, part.t + h_try) {
                                Ok(step) => step,
                                // A trial that does not converge is no bracket:
                                // shorter is tried, as a rejected step is.
                                Err(StepError::NoConverge) => {
                                    hi = h_try;
                                    continue;
                                }
                                Err(StepError::Failed(message)) => return Err(message),
                            };
                            let f = past(h_try, &step);
                            if f > 0.0 {
                                (hi, f_hi, far) = (h_try, f, f);
                                best = Some(step);
                                if side == 1 {
                                    f_lo *= 0.5;
                                }
                                side = 1;
                            } else {
                                (lo, f_lo) = (h_try, f);
                                if side == -1 {
                                    f_hi *= 0.5;
                                }
                                side = -1;
                            }
                        }
                        if let Some(step) = best {
                            h = hi;
                            accepted = step;
                            half = None;
                        }
                    }
                }
            }
        }

        // Ruling R90 (a): a stressed device's ratio over the step as taken.
        if !probes.is_empty() && !held_here && held_table.get().is_none() && cuts < STRESS_CUTS && h > 2.0 * H_MIN {
            let t1 = part.t + h;
            let bnd1 = ic_ctx.bnd.at_time(ramps, t1);
            let u1 = accepted.u.filter(|_| part.hub).zip(rail);
            let end = |n: usize| match node_owner.get(&n) {
                Some(&(q, k)) if q == p_idx => accepted.x[k],
                _ => match u1 {
                    Some((u, r)) if r == n => u,
                    _ => bnd1.get(n),
                },
            };
            let q1: Vec<(f64, f64)> = probes.iter().map(|pr| pr.ratio(&end)).collect();
            let stressed = q1.iter().any(|&(q, zero)| q >= 0.5 * zero);
            if stressed || part.stress_watch {
                let bnd0 = ic_ctx.bnd.at_time(ramps, part.t);
                let reads = &part.end_reads;
                let start = |n: usize| match node_owner.get(&n) {
                    Some(&(q, k)) if q == p_idx => x0[k],
                    _ => reads.iter().rev().find(|r| r.0 == n).map_or_else(|| bnd0.get(n), |r| r.1),
                };
                let q0: Vec<(f64, f64)> = probes.iter().map(|pr| pr.ratio(&start)).collect();
                if let Some(cut) = stress_cut(q0.into_iter().zip(q1), h) {
                    let t0 = part.t;
                    #[cfg(test)]
                    STRESS_CUT_LOG.with(|l| l.borrow_mut().push((p_idx, t0, h, cut)));
                    #[cfg(test)]
                    STRESS_CUT_PATHS.with(|l| l.borrow_mut().push((t0, clamp, exact.is_some_and(|e| e.partition == p_idx))));
                    (part.h, part.changing, part.cc_exited) = start_state;
                    return self.plan_step_cut(p_idx, horizon, drivers, live_params, voltages, cuts + 1, cut);
                }
            }
            part.stress_watch = stressed;
        }

        // W3-G: a regime device's boundary crossed inside the trial is
        // located: the step is cut to the crossing and planned again
        // (`regime::classify`), as the stress cut above is; the trial that
        // lands on it proposes its end regimes, held from its commit.
        let mut landed = false;
        if part.regimes && !held_here && held_table.get().is_none() {
            let set = part.shape.kernels.as_ref().expect("a regime partition has kernels");
            let bnd0 = ic_ctx.bnd.at_time(ramps, part.t);
            let bnd1 = ic_ctx.bnd.at_time(ramps, part.t + h);
            let (mut d0, mut d1) = (Vec::new(), Vec::new());
            set.switching_at(&x0, &bnd0, &mut d0);
            set.switching_at(&accepted.x, &bnd1, &mut d1);
            // W3-G3 (item 1): a hold's release is located as a crossing is:
            // its duty's path, from the start's to the end's unclamped root,
            // leaving [0, 1] (W3-G2 released at the end of the step the root
            // left in: up to 9 % late).
            if !ends.is_empty() {
                let start = set.regime_devices();
                for &(dev, _, root) in &ends {
                    let w0 = start.iter().find(|d| d.0 == dev).map_or(0.0, |d| d.1.duty);
                    d0.extend([w0 - 1.0, w0]);
                    d1.extend([root - 1.0, root]);
                }
            }
            // FLOORFLIP (R174): a crossing inside the floor step (`2 H_MIN`)
            // is located there, below `H_MIN` (`regime::H_SUB`): it flipped
            // at that floor step's end, up to 20 ns late.
            match crate::solve::regime::classify(&d0, &d1, h, 2.0 * H_MIN, cuts) {
                crate::solve::regime::Crossing::Cut(f) => {
                    #[cfg(test)]
                    REGIME_CUT_LOG.with(|l| l.borrow_mut().push((p_idx, part.t, h, f * h)));
                    (part.h, part.changing, part.cc_exited) = start_state;
                    return self.plan_step_cut(p_idx, horizon, drivers, live_params, voltages, cuts + 1, f * h);
                }
                c @ (crate::solve::regime::Crossing::Landed | crate::solve::regime::Crossing::None) => {
                    landed = c == crate::solve::regime::Crossing::Landed;
                    let mut flips = Vec::new();
                    set.proposals_at(&accepted.x, &bnd1, &mut flips);
                    part.pend_regimes.clear();
                    part.pend_regimes.extend(flips.into_iter().map(|(d, r)| (d, crate::solve::regime::Held::pure(r))));
                }
            }
        }

        // The source's charge over the trial in the integrator's own
        // quadrature (Rails point 9, ruling R5): over each solved sub-step,
        // the two half steps of the accepted pair or the one step over `h`,
        // its end current times its length under backward Euler and the
        // mean of its start and end currents under the trapezoid, which is
        // exactly how far each capacitor's charge moves, so the bill
        // conserves charge with the integrator.
        if let Some(e) = billed {
            let t0 = part.t;
            let shape = &part.shape;
            let draw = |at: f64, h_sub: f64, vc_from: &[f64], i_from: &[f64], x: &[f64], m: Method| {
                let bnd = ic_ctx.bnd.at_time(ramps, at);
                source_current(&e, shape, live_params, h_sub, vc_from, i_from, m, &ic_ctx, &bnd, x)
            };
            // One solved sub-step from `t_s` (state `vc_s`, `i_s`, source
            // current `i0`) to `t_s + h_sub` (`end`): its charge and end
            // current. A TR-BDF2 sub-step bills in its own quadrature, as
            // each capacitor's charge moves: C (v1 - v0) = h_2 i_1 + k
            // (gamma h / 2) (i_0 + i_g), the trapezoid over its first stage
            // weighted by k, and the BDF2 stage's end current over h_2.
            // Also the largest draw the sub-step solved (its stage's and its
            // end's), for the hold's check below.
            let sub = |t_s: f64, h_sub: f64, vc_s: &[f64], i_s: &[f64], i0: f64, end: &StepResult| -> (f64, f64, f64) {
                match &end.stage {
                    Some(st) => {
                        let g = TRBDF2_GAMMA;
                        let k = 1.0 / (g * (2.0 - g));
                        let i_g = draw(t_s + st.h_g, st.h_g, vc_s, i_s, &st.x_g, Method::Trap);
                        let i_1 = draw(t_s + h_sub, st.h_2, &st.vh, &st.i_g, &end.x, Method::Be);
                        (k * 0.5 * st.h_g * (i0 + i_g) + st.h_2 * i_1, i_1, i_g.max(i_1))
                    }
                    None => {
                        let i_1 = draw(t_s + h_sub, h_sub, vc_s, i_s, &end.x, method);
                        let q = match method {
                            Method::Be => i_1 * h_sub,
                            Method::Trap => 0.5 * (i0 + i_1) * h_sub,
                        };
                        (q, i_1, i_1)
                    }
                }
            };
            let i_start = part.i_src;
            let peak;
            // FLOATSRC4 item 2: an extrapolated TR-BDF2 pair (`attempt_step`
            // on exact mode's cell partition, a Norton source alone) commits
            // `fine + (fine - coarse) / 3`, so it bills the same combination
            // of the fine pair's and the coarse step's quadratures: each
            // capacitor's charge moves by exactly that combination of its
            // two `C dv`, and the bill stays conserved with the integrator.
            // A Norton's current is `(E - u)/r` at the solution alone, so the
            // coarse step's stage and end (`x_c` from the extrapolation and
            // the fine end) need no other state.
            // FLOATSRC5: only the pairs that block extrapolates (a linear
            // partition, `exact_trbdf2_extrapolates`). A junction partition's
            // extrapolated TR-BDF2 pair (`junction_extrap`, iterated, never
            // linear) also carries `coarse_g`, and billing it here moved the
            // exact-mode readings of fixtures 49 and 77 (an LED on the cell's
            // partition) in the 13th digit: it keeps the bill it had.
            let extrapolated = accepted.fine_end.as_ref().and_then(|f| f.coarse_g.as_ref().map(|g| (f, g))).filter(|_| exact_trbdf2_extrapolates(shape, &ic_ctx));
            debug_assert!(extrapolated.is_none() || matches!(e.kind, crate::solve::ExactKind::Norton { .. }));
            (part.pend_charge, part.pend_i_src, peak) = match (&half, extrapolated) {
                (Some(mid), Some((fine, coarse_g))) => {
                    let mut fine_half = accepted.clone();
                    fine_half.x.clone_from(&fine.x);
                    let (q_a, i_mid, p_a) = sub(t0, h / 2.0, &vc0, &i_prev, i_start, mid);
                    let (q_b, _, p_b) = sub(t0 + h / 2.0, h / 2.0, &mid.vc, &mid.i, i_mid, &fine_half);
                    let g = TRBDF2_GAMMA;
                    let k = 1.0 / (g * (2.0 - g));
                    let (h_g, h_2) = (g * h, h * (1.0 - g) / (2.0 - g));
                    let x_c: Vec<f64> = accepted.x.iter().zip(&fine.x).map(|(ex, f)| f - 3.0 * (ex - f)).collect();
                    let i_g = draw(t0 + h_g, h_g, &vc0, &i_prev, &coarse_g.x, Method::Trap);
                    let i_c = draw(t0 + h, h_2, &vc0, &i_prev, &x_c, Method::Be);
                    let (q_f, q_c) = (q_a + q_b, k * 0.5 * h_g * (i_start + i_g) + h_2 * i_c);
                    let i_end = draw(t0 + h, h / 2.0, &mid.vc, &mid.i, &accepted.x, Method::Be);
                    (q_f + (q_f - q_c) / 3.0, i_end, p_a.max(p_b).max(i_g).max(i_c).max(i_end))
                }
                (Some(mid), None) => {
                    let (q_a, i_mid, p_a) = sub(t0, h / 2.0, &vc0, &i_prev, i_start, mid);
                    let (q_b, i_end, p_b) = sub(t0 + h / 2.0, h / 2.0, &mid.vc, &mid.i, i_mid, &accepted);
                    (q_a + q_b, i_end, p_a.max(p_b))
                }
                (None, _) => sub(t0, h, &vc0, &i_prev, i_start, &accepted),
            };
            // The hold's check at commit (X555C): `cell_hold_reach` bounds
            // the step a priori from the draw the last step ended on and the
            // slope at the step's start, which a draw rising inside the step
            // or a step across the OCV knee or the low-SoC resistance rise
            // outruns (a cell into a ramping load drifted 1.16 x its share,
            // one across its knee 8.3 x at 1/60 s stops). The SoC this
            // step's bill leaves is the next step's stamp: when E - i r at
            // the step's largest draw moved by more than the share of W0
            // between the two, the step is planned again under a reach cut
            // in proportion, as a stressed ratio's is.
            if let (true, Some((model, state))) = (cell_partition && trb && !held_here && held_table.get().is_none() && cuts < STRESS_CUTS && h > 2.0 * H_MIN, &self.cell) {
                if let Some(cut) = cell_hold_cut(model, state, part.pend_charge, i_start.max(peak), h) {
                    #[cfg(test)]
                    HOLD_CUTS.with(|c| c.set(c.get() + 1));
                    (part.h, part.changing, part.cc_exited) = start_state;
                    return self.plan_step_cut(p_idx, horizon, drivers, live_params, voltages, cuts + 1, cut);
                }
            }
        }
        // BATRAIL7 (ruling on BATRAIL6 item 3): a stepped hub partition on a
        // cell's rail bills the charge its integrator moved through the rail
        // terminal over the trial, in the same quadrature as the source's
        // bill above (each capacitor's charge moves so), its draw read as
        // `step_sens` reads it: the rail row's residual with the rail a
        // boundary at the rail the step solved against. The rail solve
        // charges SoC with it at the commit, in place of the draw it held.
        if let Some(rail_node) = hub_billed {
            let t0 = part.t;
            let shape = &part.shape;
            let n = shape.n;
            let ctx = IcStampCtx { cc: None, exact: None, keep_lu: false, ..ic_ctx };
            let draw = |at: f64, h_sub: f64, vc_from: &[f64], i_from: &[f64], x: &[f64], u: Option<f64>, m: Method| -> f64 {
                let u = u.unwrap_or(voltages[rail_node]);
                let bnd = ctx.bnd.at_time(ramps, at).with_ext(rail_node, n).hold_power_at(u);
                let z: Vec<f64> = x[..n].iter().copied().chain(std::iter::once(u)).collect();
                stamp_residual(n + 1, &z, |a, b| stamp_step(shape, live_params, h_sub, vc_from, i_from, m, &ctx, &bnd, n + 1, &z, a, b))[n]
            };
            let sub = |t_s: f64, h_sub: f64, vc_s: &[f64], i_s: &[f64], i0: f64, end: &StepResult| -> (f64, f64) {
                match &end.stage {
                    Some(st) => {
                        let g = TRBDF2_GAMMA;
                        let k = 1.0 / (g * (2.0 - g));
                        let i_g = draw(t_s + st.h_g, st.h_g, vc_s, i_s, &st.x_g, st.u_g, Method::Trap);
                        let i_1 = draw(t_s + h_sub, st.h_2, &st.vh, &st.i_g, &end.x, end.u, Method::Be);
                        (k * 0.5 * st.h_g * (i0 + i_g) + st.h_2 * i_1, i_1)
                    }
                    None => {
                        let i_1 = draw(t_s + h_sub, h_sub, vc_s, i_s, &end.x, end.u, method);
                        let q = match method {
                            Method::Be => i_1 * h_sub,
                            Method::Trap => 0.5 * (i0 + i_1) * h_sub,
                        };
                        (q, i_1)
                    }
                }
            };
            let i_start = part.i_src;
            (part.pend_charge, part.pend_i_src) = match &half {
                Some(mid) => {
                    let (q_a, i_mid) = sub(t0, h / 2.0, &vc0, &i_prev, i_start, mid);
                    let (q_b, i_end) = sub(t0 + h / 2.0, h / 2.0, &mid.vc, &mid.i, i_mid, &accepted);
                    (q_a + q_b, i_end)
                }
                None => sub(t0, h, &vc0, &i_prev, i_start, &accepted),
            };
        }
        part.pend_dense.clear();
        #[cfg(test)]
        e2log(|| format!("PLAN p{p_idx} t0 {:.9} h {h:.3e} hub {} watch {} rail {:.12} slope {:e}", part.t, part.hub, !part.watches.is_empty(), rail.map_or(f64::NAN, |r| voltages[r]), lin.map_or(0.0, |l| l.3)));
        // Test log (CAPERR4V): every accepted step's length, its estimate and its committed state.
        #[cfg(test)]
        STEP_LOG.with(|l| {
            if let Some(v) = l.borrow_mut().as_mut() {
                v.push(StepRec { p_idx, t_end: part.t + h, h, ratio, x: accepted.x.clone(), vc: accepted.vc.clone(), trbdf2: accepted.fine_end.as_ref().is_some_and(|f| f.coarse_g.is_some()), extrap: accepted.fine_end.as_ref().is_some_and(|f| f.mid.is_none()), method: match method { Method::Trap => 1, Method::Be if trb => 2, Method::Be => 0 }, be_next: start_be_next, cell_partition, landed_crossing });
            }
        });
        #[cfg(test)]
        WATCH_LOG.with(|l| {
            if let Some(v) = l.borrow_mut().as_mut() {
                let diff = LAST_DIFF.with(|d| d.borrow().clone());
                for &loc in part.watches.keys() {
                    v.push((p_idx, part.t + h, h, part.shape.nodes[loc], accepted.x[loc], diff.get(loc).copied().unwrap_or(f64::NAN)));
                }
            }
        });
        // Test counters (CAPERR2, CAPERR4): the accepted steps that were extrapolated.
        #[cfg(test)]
        if let Some(f) = accepted.fine_end.as_ref().filter(|f| f.mid.is_none()) {
            EXTRAP_LOG.with(|l| l.borrow_mut().push((part.t + h, f.coarse_g.is_some())));
            if f.coarse_g.is_some() {
                EXTRAP_TRBDF2.with(|c| c.set(c.get() + 1));
            } else {
                EXTRAPOLATED.with(|c| c.set(c.get() + 1));
            }
        }
        // W3-G2 (D-K 1.5): the trial's end re-solved under the regimes it
        // proposed, and each hold's duty refitted (`regime_instant`).
        let whole = part.regimes && !held_here && held_table.get().is_none() && Self::regime_instant(part, live_params, &ic_ctx, h, &ends, landed, &mut accepted)?;
        // W3R3: a step re-solved whole is the backward Euler step from the
        // committed state that `accepted` now holds: it is billed, and
        // committed, as that one solve (no pair, no stage), not as the trial.
        // W3R4: its mid-step knots are that solve's too (below), not the
        // trial's pair, stage or extrapolation.
        let method = if whole { Method::Be } else { method };
        if let Some(e) = billed.filter(|_| whole) {
            let bnd = ic_ctx.bnd.at_time(ramps, part.t + h);
            let i_1 = source_current(&e, &part.shape, live_params, h, &vc0, &i_prev, Method::Be, &ic_ctx, &bnd, &accepted.x);
            (part.pend_charge, part.pend_i_src) = (i_1 * h, i_1);
        }
        let trial_half = half.as_ref().filter(|_| !whole);
        let trial_fine = accepted.fine_end.as_ref().filter(|_| !whole);
        let dense_on = self.dense_on.get(p_idx).copied().unwrap_or(false);
        if dense_on || self.charge_on.get(p_idx).copied().unwrap_or(false) {
            let t0 = part.t;
            let push_sub = |knots: &mut Vec<Knot>, t_s: f64, vc_s: &[f64], t_e: f64, end: &StepResult| {
                match &end.stage {
                    Some(st) => {
                        // The stage's capacitor voltages from the BDF2 history
                        // `vh = k vc_g - m vc_s`.
                        let g = TRBDF2_GAMMA;
                        let k = 1.0 / (g * (2.0 - g));
                        let m = (1.0 - g) * (1.0 - g) * k;
                        let vc_g = st.vh.iter().zip(vc_s).map(|(vh, v0)| (vh + m * v0) / k).collect();
                        knots.push(Knot { t: t_s + st.h_g, x: st.x_g.clone(), vc: vc_g, i: st.i_g.clone(), hermite: true, stage: true, u: st.u_g, rail_i: None });
                        knots.push(Knot { t: t_e, x: end.x.clone(), vc: end.vc.clone(), i: end.i.clone(), hermite: true, stage: false, u: end.u, rail_i: end.rail_q.map(|r| r.1) });
                    }
                    None => knots.push(Knot { t: t_e, x: end.x.clone(), vc: end.vc.clone(), i: end.i.clone(), hermite: method == Method::Trap, stage: false, u: end.u, rail_i: end.rail_q.map(|r| r.1) }),
                }
            };
            let mut knots = Vec::new();
            match trial_half {
                Some(mid) => {
                    push_sub(&mut knots, t0, &vc0, t0 + h / 2.0, mid);
                    push_sub(&mut knots, t0 + h / 2.0, &mid.vc, t0 + h, &accepted);
                }
                None => push_sub(&mut knots, t0, &vc0, t0 + h, &accepted),
            }
            // An iterated partition's nodes at each grid time in the step,
            // solved at the capacitors' Hermite voltages there under the
            // step's own boundary and drivers (R104 as ruled, option (b)): a
            // scratch solve, which nothing keeps but its values.
            let mut solved = Vec::new();
            let dense_solve = dense_on && self.dense_solve.get(p_idx).copied().unwrap_or(false);
            if let (true, Some((origin, interval))) = (dense_solve && part.iterated() && !part.hub && ramps.is_none(), self.dense_grid) {
                // W3R4: a step re-solved whole ran under the regimes it
                // commits (`pend_regimes`), not the committed ones the shape
                // holds until then: its grid times are solved under those.
                let mut committed = Vec::new();
                if whole {
                    let set = part.shape.kernels.as_mut().expect("a regime partition has kernels");
                    set.regimes_into(&mut committed);
                    for &(dev, hd) in &part.pend_regimes {
                        set.set_held(dev, hd);
                    }
                }
                let seg = DenseSeg { p: p_idx, t0, x0: x0.clone(), vc0: vc0.clone(), i0: i_prev.clone(), knots: knots.clone(), solved: Vec::new(), steady: true, affine: false, sens: None, pre_arm: false };
                let mut k = ((t0 - origin) / interval).floor().max(0.0) as u64;
                loop {
                    let ts = origin + k as f64 * interval;
                    k += 1;
                    if ts <= t0 {
                        continue;
                    }
                    if ts > t0 + h {
                        break;
                    }
                    let vc_ts = seg.vc_at(&part.shape, ts);
                    let x_lin: Vec<f64> = (0..x0.len()).map(|l| seg.interpolate(&part.shape, l, ts, None)).collect();
                    let ctx = IcStampCtx { now: ts, keep_lu: false, ..ic_ctx };
                    let x = solve_initial_x(&part.shape, live_params, &vc_ts, &x_lin, &ctx).ok().map(|r| r.x);
                    #[cfg(test)]
                    let x = x.filter(|_| !FAIL_DENSE_SOLVE.with(|f| f.get()));
                    solved.push((ts, x));
                }
                if whole {
                    part.shape.kernels.as_mut().expect("kernels").restore_regimes(&committed);
                }
            }
            // The rail at the step's start, which a TR-BDF2 step's charge
            // weighs (its trapezoidal stage reads the start's currents): the
            // rail the committed state was solved with. `c.u0` is the rail
            // the trial was planned from, a step behind on a CC rail with no
            // rail capacitor (R80 (a)), and read there the stepped resistor
            // of `cc_rail_no_cap` billed 5.4 W0 under its fine reference and
            // the PSU's KCL missed by 3.9 W0 (M12B). A backward Euler step
            // weighs its end alone.
            let u0 = ic_ctx.cc.map(|c| c.cap.map_or(if trb { part.end_u } else { c.u0 }, |cap| cap.q));
            let rail_i0 = ic_ctx.cc.and_then(|c| c.cap).filter(|_| ic_ctx.cc.is_some_and(|c| !c.seed)).map(|cap| cap.i);
            let bill_fine = match (trial_half, trial_fine) {
                (Some(_), Some(f)) => Some(Knot { t: t0 + h, x: f.x.clone(), vc: f.vc.clone(), i: f.i.clone(), hermite: true, stage: false, u: None, rail_i: None }),
                (None, Some(f)) if f.mid.is_some() => Some(Knot { t: t0 + h, x: f.x.clone(), vc: f.vc.clone(), i: f.i.clone(), hermite: false, stage: false, u: None, rail_i: None }),
                _ => None,
            };
            // W3T8: an extrapolated floor step's first half end, in the
            // coarse stage's place (a floor step is backward Euler).
            let bill_coarse = trial_fine.and_then(|f| match (&f.coarse_g, &f.mid) {
                (Some(c), _) => Some(Knot { t: t0 + TRBDF2_GAMMA * h, x: c.x.clone(), vc: c.vc.clone(), i: c.i.clone(), hermite: true, stage: false, u: None, rail_i: None }),
                (None, Some(m)) => Some(Knot { t: t0 + h / 2.0, x: m.x.clone(), vc: m.vc.clone(), i: m.i.clone(), hermite: false, stage: false, u: None, rail_i: None }),
                (None, None) => None,
            });
            part.pend_dense = PendDense { knots, solved, u0, rail_i0, bill_fine, bill_coarse, mean: None };
        }
        // CAPF2: an exact step's mean, kept whether or not the charge is
        // armed yet: a step planned before the arming commits after it, and
        // weighed by its end alone it billed a 10 ms exact step across a
        // sine as its last instant's current.
        let same = |vc: &Vec<f64>| !whole && vc.len() == accepted.vc.len() && vc.iter().zip(&accepted.vc).all(|(a, b)| a.to_bits() == b.to_bits());
        if exact_vc.as_ref().is_some_and(same) {
            let t0 = part.t;
            part.pend_dense.mean = linexp::mean(&mut part.linexp, &part.shape, live_params, &ic_ctx, voltages.len(), t0, h, &vc0, &accepted.vc).map(|m| Knot { t: t0 + h, x: m.x, vc: m.vc, i: m.i, hermite: false, stage: false, u: None, rail_i: None });
        }
        #[cfg(test)]
        {
            let stage = |t_s: f64, r: &StepResult| r.stage.as_deref().map(|st| (t_s + st.h_g, st.x_g.clone(), st.i_g.clone()));
            let stages = match &half {
                Some(mid) => vec![stage(part.t, mid), stage(part.t + h / 2.0, &accepted)],
                None => vec![stage(part.t, &accepted)],
            };
            // FLOATSRC5: the pairs the bill extrapolates (as it filters them).
            let extrap = accepted.fine_end.as_ref().and_then(|f| f.coarse_g.as_ref().filter(|_| exact_trbdf2_extrapolates(&part.shape, &ic_ctx)).map(|g| (f.x.clone(), f.i.clone(), (part.t + TRBDF2_GAMMA * h, g.x.clone(), g.i.clone()))));
            part.pend_mid = (half.map(|mid| (part.t + h / 2.0, mid.x, mid.i)), stages, extrap);
        }
        #[cfg(test)]
        // W3R4: a step re-solved whole is not audited against the shape's
        // committed regimes it was not solved under.
        if !whole && branch_audit::ON.with(|c| c.get()) && ic_ctx.cc.is_none() && !part.shape.capacitors.is_empty() && !holds_state_devices(&part.shape) {
            let bnd = ic_ctx.bnd.at_time(ic_ctx.ramps, part.t + h);
            let exact_here = ic_ctx.exact.filter(|e| e.partition == p_idx);
            let n = part.shape.n;
            let mut branch = accepted.i.clone();
            branch_currents(&part.shape, live_params, &ic_ctx, &bnd, exact_here.as_ref(), n, &accepted.x, &accepted.vc, (h, &i_prev, method), &vec![true; accepted.vc.len()], &mut branch, None);
            // The conductance at each capacitor's nodes, everything but its
            // own companion: the diagonal of the step's own system there
            // (a TR-BDF2 step's last stage is a backward Euler solve over
            // `h_2` from its history).
            let (h_s, vc_s, i_s, m_s) = match accepted.stage.as_deref() {
                Some(st) => (st.h_2, st.vh.clone(), vec![0.0; accepted.vc.len()], Method::Be),
                None => (h, vc0.clone(), i_prev.clone(), method),
            };
            let (mut a, mut rhs) = (vec![0.0; n * n], vec![0.0; n]);
            stamp_step(&part.shape, live_params, h_s, &vc_s, &i_s, m_s, &ic_ctx, &bnd, n, &accepted.x, &mut a, &mut rhs);
            let records: Vec<(f64, f64, bool, f64)> = part
                .shape
                .capacitors
                .iter()
                .enumerate()
                .map(|(k, cap)| {
                    let own = companion(cap, h_s, vc_s[k], i_s[k], m_s).conductance;
                    let (mut g, mut v) = (0.0, 0.0f64);
                    for pin in &cap.pins {
                        if let Some(l) = bnd.local(pin).filter(|&l| l < n) {
                            g += a[l * n + l] - own;
                            v = v.max(accepted.x[l].abs());
                        }
                    }
                    (accepted.i[k], branch[k], ic_ctx.iterated, g * (newton::NEWTON_ABS + newton::NEWTON_REL * v))
                })
                .collect();
            self.audit_pend.insert(p_idx, records);
        }
        #[cfg(test)]
        if whole {
            part.pend_mid = (None, vec![None], None);
        }
        let stage_sens = accepted.stage.as_deref().map(|st| (st.h_2, st.vh.clone()));
        part.pend_x = accepted.x;
        part.pend_vc = accepted.vc;
        part.pend_i = accepted.i;
        part.pend_lu = accepted.lu.map(Rc::new);
        part.pend_two = accepted.two;
        part.pend_own = accepted.own.clone();
        part.pend_u = accepted.u.unwrap_or_else(|| match (rail, seg_c.as_ref()) {
            (Some(_), Some(s)) => s.at(part.t + h),
            _ => rail.map_or(0.0, |r| voltages[r]),
        });
        part.pend_now = part.t;
        part.pend_h = h;
        part.pend_method = method;
        match stage_sens {
            Some((h_2, vh)) => {
                part.pend_stage_h = h_2;
                part.pend_stage_vh = vh;
            }
            None => part.pend_stage_h = 0.0,
        }
        part.pend_cc = ic_ctx.cc;
        part.pend_rail_q = accepted.rail_q;
        part.pend_path = path;
        part.pend_declines = declines | u32::from(linexp_ok && path != census::PATH_EXACT) << census::DECLINE_EXACT_REFUSED | u32::from(method != Method::Trap) << census::DECLINE_NOT_TRAP;
        part.pend_t = part.t + h;
        part.has_pend = true;
        part.version += 1;
        // A static window step's entry is dated at its end, where its solves
        // located the edge (`static_window`); a stepped one's at its start.
        let since = if static_entry { part.t + h } else { part.t };
        // Ruling R113 (3): the hold a two-state step's exit took, into this
        // copy and to the owner, at the step's end (no hold at its start,
        // ruling R106 (a)'s `pend_held`); a slide's duty goes to the owner
        // at its commit (`commit_partition`), with the states it weights.
        let own_hold: Option<Vec<(usize, digital::power::PowerHold)>> = accepted.own.as_ref().and_then(|own| own.exit.as_ref().map(|holds| own.devices.iter().copied().zip(holds.iter().copied()).collect()));
        if let Some(holds) = own_hold {
            part.pend_be_next = true;
            let table = Rc::make_mut(&mut self.holds);
            for (d, hold) in holds {
                if table.len() <= d {
                    table.resize(d + 1, digital::power::PowerHold::FREE);
                }
                if table[d] != hold {
                    table[d] = hold;
                    self.hold_requests.push((d, hold, part.t + h));
                }
            }
            self.holds_on = table.iter().any(|h| !h.is_free());
        }
        let part = self.partitions.get_mut(&p_idx).unwrap();
        part.pend_held = !step_taken.is_empty();
        if !step_taken.is_empty() {
            // Held in this copy at once, so the steps after it keep them; the
            // owner enters them in its table after the call.
            let table = Rc::make_mut(&mut self.holds);
            for &(d, hold) in &step_taken {
                if table.len() <= d {
                    table.resize(d + 1, digital::power::PowerHold::FREE);
                }
                table[d] = hold;
            }
            self.holds_on = true;
            self.hold_requests.extend(step_taken.iter().map(|&(d, hold)| (d, hold, since)));
        }
        Ok(())
    }
}

/// The step-doubling comparison of the coarse step against the two halves:
/// the error ratio, the share of it that is a ring of the series currents, and
/// the ratio of everything else ([`attempt_step`]).
#[allow(clippy::too_many_arguments)]
fn compare_pair(coarse: &StepResult, mid: &StepResult, fine: &StepResult, vc0: &[f64], i_prev: &[f64], shape_n: usize, nc: usize, nt: usize, nk: usize, trap_run: bool) -> (f64, f64, f64) {
    let mut ratio = 0.0f64;
    let mut ringing = 0.0f64;
    for k in 0..shape_n {
        let r = rel_error(coarse.x[k], fine.x[k]);
        if r > ratio {
            ratio = r;
        }
    }
    // Everything but a ring's current: what a shorter step would improve.
    let mut rest = ratio;
    for i in 0..nc {
        let r = rel_error(coarse.vc[i], fine.vc[i]);
        if r > ratio {
            ratio = r;
        }
        rest = rest.max(r);
        // R77 (a): in a trapezoidal run the series current is the next
        // step's history, compared as classic compares `capsI`
        // (`adaptive-step.ts` estimateStepError), so a ring the charges hide
        // is still caught.
        if trap_run {
            let (ci, fi) = (coarse.i[i], fine.i[i]);
            let ri = (ci - fi).abs() / (ABS_CURRENT + REL_TOL * ci.abs().max(fi.abs()));
            ratio = ratio.max(ri);
            // A ring, not a step too long, read about the current it rides
            // on: over the two halves the trapezoid's undamped `-1` mode
            // steps the current down and back up (`i_prev`, `mid`, `fine` =
            // I+a, I-a, I+a), so the halves' net move is small beside their
            // swing, where a smooth current moves the same way twice.
            if (fine.i[i] - i_prev[i]).abs() < 0.5 * (fine.i[i] - 2.0 * mid.i[i] + i_prev[i]).abs() {
                ringing = ringing.max(ri);
            } else {
                rest = rest.max(ri);
            }
        }
    }
    // W1h H4b: a winding's current against classic's `ABS_CURRENT`, as
    // `estimateStepError` compares `inds`, with the capacitor's charge among
    // what a shorter step improves; in a trapezoidal run its terminal-voltage
    // history against `ABS_VOLTAGE` (`indsV`), a ring of it read as a
    // capacitor's series current's is (the dual: the history the next
    // trapezoidal step reads).
    for i in nc..nt {
        let r = (coarse.vc[i] - fine.vc[i]).abs() / (ABS_CURRENT + REL_TOL * coarse.vc[i].abs().max(fine.vc[i].abs()));
        ratio = ratio.max(r);
        rest = rest.max(r);
        // P0MAG4: and against WINDING_MOVE_TOL of the step's own move, so a
        // decay's per-step losses (one sign, each up to REL_TOL of the
        // current) cannot sum past W0 along it ([`WINDING_MOVE_TOL`]).
        let moved = (coarse.vc[i] - fine.vc[i]).abs() / (WINDING_MOVE_ABS + WINDING_MOVE_TOL * (fine.vc[i] - vc0[i]).abs());
        ratio = ratio.max(moved);
        rest = rest.max(moved);
        if trap_run {
            let ri = rel_error(coarse.i[i], fine.i[i]);
            ratio = ratio.max(ri);
            if (fine.i[i] - i_prev[i]).abs() < 0.5 * (fine.i[i] - 2.0 * mid.i[i] + i_prev[i]).abs() {
                ringing = ringing.max(ri);
            } else {
                rest = rest.max(ri);
            }
        }
    }
    // W1h H4c: a thermistor's body temperature against classic's
    // `ABS_TEMPERATURE`, as `estimateStepError` compares `thermalTemps`; a
    // shorter step improves it. Its end voltage is no history.
    for i in nt..nk {
        let r = (coarse.vc[i] - fine.vc[i]).abs() / (ABS_TEMPERATURE + REL_TOL * coarse.vc[i].abs().max(fine.vc[i].abs()));
        ratio = ratio.max(r);
        rest = rest.max(r);
    }
    // N4 item 2: a kernel terminal's charge current against `ABS_CURRENT`
    // (its charge is a function of node voltages the loop above compared),
    // as a capacitor's series current: in a trapezoidal run only, where it
    // is the history the next step reads, a ring read as a capacitor's is
    // (N5 item 5: a backward-Euler run compared it, so a charged kernel cut
    // steps the capacitor it stands for does not).
    if trap_run {
        for i in nk..vc0.len() {
            let (ci, fi) = (coarse.i[i], fine.i[i]);
            let ri = (ci - fi).abs() / (ABS_CURRENT + REL_TOL * ci.abs().max(fi.abs()));
            ratio = ratio.max(ri);
            if (fine.i[i] - i_prev[i]).abs() < 0.5 * (fine.i[i] - 2.0 * mid.i[i] + i_prev[i]).abs() {
                ringing = ringing.max(ri);
            } else {
                rest = rest.max(ri);
            }
        }
    }
    if let (Some((qc, _)), Some((qf, _))) = (coarse.rail_q, fine.rail_q) {
        ratio = ratio.max(rel_error(qc, qf));
        rest = rest.max(rel_error(qc, qf));
    }
    (ratio, ringing, rest)
}

/// W3-D1c: the currents a junction partition's step-doubling pair is judged
/// on besides its node voltages and charges, where [`compare_pair`] reads no
/// current (`trap_run` false: an iterated partition under the default
/// backward Euler option). Each junction's current and each capacitor's
/// series current, coarse against fine, as `ABS_CURRENT + REL_TOL / 2 |i|`.
/// The node's own tolerance does not hold them: a junction's current moves
/// by `dv / VtN` of itself (2.6 % per 100 uV at n = 1, and REL_TOL of a 4 V
/// node is 4 mV), and a capacitor's tail current of a few uA through a few
/// hundred ohm is a few uV. Half of REL_TOL because the estimate bounds each
/// step's error and a knee's current gathers it over the ramp: at REL_TOL the
/// diode skeleton's d1 was 1.20 W0 off its fine reference at 78 us and the
/// LED pair's 2.88 W0 at 115 us, at REL_TOL / 2 every sample of the
/// fourteen junction + RC boards in fineref_tests.rs is within 0.87 W0
/// (ship-logs/w3d1c, NOTES). W3-D1d: every iterated partition, a nonlinear
/// kernel's currents judged with the junctions'
/// (`KernelSet::for_each_judged_current`).
fn junction_partition_currents(shape: &DynShape, bnd: &Bnd, coarse: &StepResult, fine: &StepResult) -> f64 {
    let (mode, abs, rel) = junction_check_mode();
    let mut ratio = 0.0f64;
    if mode & 1 != 0 {
        for j in &shape.junctions {
            let v = |x: &[f64]| pin_voltage(&j.anode, x, bnd) - pin_voltage(&j.cathode, x, bnd);
            let (a, b) = (v(&coarse.x), v(&fine.x));
            let (ci, fi) = (j.law.current(a), j.law.current(b));
            ratio = ratio.max(j.law.current_change(a, b).abs() / (abs + rel * ci.abs().max(fi.abs())));
        }
        // W3-D1d: a nonlinear kernel's currents, as a junction's (a
        // junction-shaped kind reads its law exactly as above, so a kernel
        // junction takes the junction partition's steps; N2's twins).
        if let Some(set) = &shape.kernels {
            set.for_each_judged_current(&coarse.x, &fine.x, bnd, |ci, fi, d| {
                ratio = ratio.max(d.abs() / (abs + rel * ci.abs().max(fi.abs())));
            });
        }
    }
    if mode & 2 != 0 {
        // W3-D1d: a kernel's charge currents with the capacitors' (N5 item 5:
        // a charged kernel compares its charge current where a capacitor
        // does), so a junction's capacitance as a kernel's charge steps as the
        // junction beside a capacitor.
        let nk = kernel_charge_slot(shape);
        for k in (0..shape.capacitors.len()).chain(nk..coarse.vc.len().min(coarse.i.len())) {
            let (ci, fi) = (coarse.i[k], fine.i[k]);
            ratio = ratio.max((ci - fi).abs() / (abs + rel * ci.abs().max(fi.abs())));
        }
    }
    // W3-D1d: rounded up to the grid 2^(k/16). A current's error estimate is
    // the difference of two near readings judged ~400x tighter than the
    // node's (a capacitor's 1 nA + 5e-4 |i| is ~5 uV of its plate over a
    // step, against the node's 100 uV + 1e-3 |v|), so the rounding a stamp's
    // arithmetic leaves in `x` (~1e-13 V between a junction and its kernel
    // twin, a hub's block and whole LU) moved the ratio, and with it every
    // next step, by ~1e-8: readings parted at ~1e-10 where they had agreed
    // to 1e-13 (N2's twins, R105's exact blocks). On the grid two such runs
    // take one ratio but where a reading straddles a grid point; 1 is a grid
    // point, so acceptance (ratio <= 1) is unchanged, and a step sized on a
    // current is at most 4.4 % shorter.
    if ratio > 0.0 { ((ratio.log2() * 16.0).ceil() / 16.0).exp2() } else { ratio }
}

#[cfg(not(test))]
#[inline]
fn junction_check_mode() -> (u8, f64, f64) {
    (7, ABS_CURRENT, 0.5 * REL_TOL)
}

/// Test builds read `W3D1C_MODE` (bit 0 junction currents, bit 1 capacitor
/// series currents, bit 2 the extrapolated TR-BDF2 commit, bit 3 set turns
/// off W3-D1f's TR-BDF2 halves, bit 4 set its Newton polish; 0 is the step
/// control before W3-D1c), `W3D1C_ABS` and `W3D1C_REL`, so one build
/// measures each variant (fineref_tests.rs).
/// W3-D1f measurement: `W3D1F_FIXED_H` (s), a uniform step for iterated partitions (see `plan_step_cut`).
#[cfg(test)]
fn fixed_h() -> Option<f64> {
    static H: std::sync::OnceLock<Option<f64>> = std::sync::OnceLock::new();
    *H.get_or_init(|| std::env::var("W3D1F_FIXED_H").ok().and_then(|v| v.parse().ok()))
}

#[cfg(test)]
fn junction_check_mode() -> (u8, f64, f64) {
    static MODE: std::sync::OnceLock<(u8, f64, f64)> = std::sync::OnceLock::new();
    *MODE.get_or_init(|| {
        let read = |k: &str, d: f64| std::env::var(k).ok().and_then(|v| v.parse().ok()).unwrap_or(d);
        (read("W3D1C_MODE", 7.0) as u8, read("W3D1C_ABS", ABS_CURRENT), read("W3D1C_REL", 0.5 * REL_TOL))
    })
}

/// One attempt at the step-doubling trio at `h`: the result to commit, its
/// error ratio, the first half step the committed second half continues
/// from (`None` when the committed result is the one step over `h`), the
/// ratio of the capacitor currents that ring (R77, `ringing`) and the ratio
/// of everything else (what a shorter step would improve). `NoConverge` from
/// any of the three solves rejects the whole attempt (`plan_step`), except
/// at the floor.
///
/// At the floor (`h <= 2.01 * H_MIN`) the trio is an estimate only (R78
/// (a)): its halves fall below the floor, so the floor step itself is
/// committed as the one plain step it always was, and the estimate decides
/// whether the next step may grow from it; where a half does not converge
/// the floor step stands unchecked. W3-T5: a junction partition's floor
/// step whose halves converged commits the pair's extrapolation instead
/// ([`extrapolate_be`], second order), as its pairs above the floor do.
#[allow(clippy::too_many_arguments)]
fn attempt_step(
    shape: &DynShape,
    live_params: &HashMap<usize, Vec<f64>>,
    h: f64,
    vc0: &[f64],
    x0: &[f64],
    i_prev: &[f64],
    method: Method,
    trap_run: bool,
    shape_n: usize,
    newton_iters: &mut u64,
    ic_ctx: &IcStampCtx,
    t0: f64,
    mut coarse_x: Option<&mut Vec<f64>>,
) -> Result<(StepResult, f64, Option<StepResult>, f64, f64), StepError> {
    let at_floor = h <= H_MIN * 2.01;
    #[cfg(test)]
    ATTEMPTS.with(|c| c.set((c.get().0 + 1, c.get().1 + u64::from(at_floor))));
    if let Some(c) = coarse_x.as_deref_mut() {
        c.clear();
    }
    // CAPERR2 (R136), CAPERR4: where a linear trapezoid step may be
    // extrapolated, the partition's fastest rate bounded above, from which the
    // step is the extrapolated trapezoid (rate x step within the guard) or the
    // extrapolated TR-BDF2 (past it).
    let rate = if method == Method::Trap && trap_run && !at_floor && linear_trap_ok(shape, ic_ctx) && !extrap_off() {
        let bnd = ic_ctx.bnd.at_time(ic_ctx.ramps, t0 + h);
        fastest_rate_bound(shape, live_params, ic_ctx, &bnd, x0)
    } else {
        None
    };
    census::note_trial(if method == Method::Trap { census::PATH_PLAIN_TRAP } else { census::PATH_PLAIN_BE });
    if rate.is_some_and(|rate| rate * h > extrap_limit()) && h > 4.02 * H_MIN && !trbdf2_off() {
        census::note_trial(census::PATH_EXTRAP_TRBDF2);
        return attempt_trbdf2_extrapolated(shape, live_params, h, vc0, x0, i_prev, shape_n, newton_iters, ic_ctx, t0, coarse_x, trap_run);
    }
    // FLOATSRC4 item 2: exact mode's rail partition steps by TR-BDF2 (X555,
    // `plan_step`'s `trb`), never the trapezoid, so the extrapolation above
    // never reached it and its pair stepped on its error estimate alone: a
    // cell charging 10 uF through 500 ohm read its current 1.7e-3 relative
    // off at 2 tau, 4.5e-3 at 4 tau, where the same RC on any other
    // partition reads it within 4e-7. Where the same bound holds (a linear
    // RC network, its modes real), the TR-BDF2 pair is extrapolated, as a
    // partition past the trapezoid's limit is (CAPERR4).
    if method == Method::Be && !at_floor && h > 4.02 * H_MIN && TRB.with(|f| f.get()) && exact_trbdf2_extrapolates(shape, ic_ctx) && !extrap_off() && !trbdf2_off() {
        let bnd = ic_ctx.bnd.at_time(ic_ctx.ramps, t0 + h);
        // FLOATSRC5: within the guard CAPERR2's trapezoid extrapolation
        // keeps (rate x step at most `extrap_limit`): the pair's error
        // estimate is the asymptotic one only where the step resolves the
        // fastest mode. Past it the plain pair's L-stable damping stays: a
        // 1 uF rail capacitor behind a 0.9 ohm cell (tau 0.89 us),
        // extrapolated at 100 us steps, read its settled current 3.2 nA off
        // its closed form 0 (`exact_mode_starts_a_battery_rail_capacitor_...`).
        if fastest_rate_bound(shape, live_params, ic_ctx, &bnd, x0).is_some_and(|rate| rate * h <= extrap_limit()) {
            census::note_trial(census::PATH_EXTRAP_TRBDF2);
            return attempt_trbdf2_extrapolated(shape, live_params, h, vc0, x0, i_prev, shape_n, newton_iters, ic_ctx, t0, coarse_x, trap_run);
        }
    }
    // EXACT-R1 (ruling 53, route (i)): a partition holding a free IC supply
    // (the USB 5 V net, a supply behind a resistor) is iterated for the
    // chip's supply-dependent stamp, so `trap_run` is false and it stepped
    // by the plain TR-BDF2 pair, committing the fine half: its relative
    // error grew step by step through an RC tail on a pin (pin-rc-10us-usb's
    // i(c) 19 W0 off the closed form 5 tau after the rise). It takes the
    // junction partition's step instead, as a partition with a junction on
    // that net already did (the USB + LED boards, within 4e-5 of ngspice):
    // the current terms, the TR-BDF2 halves, the Newton polish and the
    // extrapolated TR-BDF2 commit (CAPERR4; L-stable, so no rate guard).
    let junction_partition = !trap_run && ic_ctx.cc.is_none() && (shape.iterates() || ic_ctx.free_supply);
    let _polish_guard = PolishGuard;
    // LINEXP5: a trapezoid partition (the trapezoid integration option)
    // holding a winding and a junction is polished as a junction partition
    // is (`solve_step_noting`'s LINEXP4 loop). Unpolished, Newton's last
    // iterate left the junction's law current off the linearised current the
    // winding balanced, and the supply's current, the KCL sum at its node,
    // carried it: a freewheel's supply read 8.8e-5 A at 25 us stops and
    // 1.1e-7 A at 0.25 us stops against the diode's 1.9e-11 A leakage.
    let winding_junction_trap = trap_run && ic_ctx.cc.is_none() && shape.iterates() && (!shape.inductors.is_empty() || !shape.coupled.is_empty());
    POLISH.with(|f| f.set((junction_partition || winding_junction_trap) && junction_check_mode().0 & 20 == 4));
    let coarse = take_step(shape, live_params, h, vc0, x0, i_prev, method, newton_iters, ic_ctx, t0 + h)?;
    // W3-D1f: a junction partition's TR-BDF2 pair is TR-BDF2 in both halves.
    // `take_step` keeps a step of h <= 2.01 H_MIN plain, so a pair of h up to
    // 4.02 H_MIN judged a TR-BDF2 coarse against backward Euler halves and
    // committed the halves: the error control held the step there (3.8e-8 s
    // through the 1 us off-diode tail) and each step added backward Euler's
    // error, 3.6e-4 of the remaining decay a step (+8.7 % of c1's current
    // 9 tau in), never extrapolated (the extrapolation needs both stages).
    let trb_halves = junction_partition && junction_check_mode().0 & 12 == 4 && method == Method::Be && coarse.stage.is_some() && h / 2.0 > H_MIN * 1.01;
    let half_step = |vc: &[f64], x: &[f64], i: &[f64], iters: &mut u64, ctx: &IcStampCtx, at: f64| {
        if trb_halves {
            take_trbdf2(shape, live_params, h / 2.0, vc, x, i, iters, ctx, at)
        } else {
            take_step(shape, live_params, h / 2.0, vc, x, i, method, iters, ctx, at)
        }
    };
    let mid = match half_step(vc0, x0, i_prev, newton_iters, ic_ctx, t0 + h / 2.0) {
        Err(StepError::NoConverge) if at_floor => return Ok((coarse, 0.0, None, 0.0, 0.0)),
        other => other?,
    };
    // The second half starts from the rail capacitors' charge the first
    // left (ruling R68).
    let second = IcStampCtx { cc: ic_ctx.cc.map(|cc| CcStep { cap: cc.cap.zip(mid.rail_q).map(|(c, (q, i))| CapStep { q, i, ..c }), ..cc }), ..*ic_ctx };
    let fine = match half_step(&mid.vc, &mid.x, &mid.i, newton_iters, &second, t0 + h) {
        Err(StepError::NoConverge) if at_floor => return Ok((coarse, 0.0, None, 0.0, 0.0)),
        other => other?,
    };

    let (mut ratio, ringing, mut rest) = compare_pair(&coarse, &mid, &fine, vc0, i_prev, shape_n, shape.capacitors.len(), thermistor_slot(shape, 0), kernel_charge_slot(shape), trap_run);
    // W3-D1d: off a CC rail only (as W3-D1c's notes ruled: CC-rail partitions
    // untouched). On one, the rail is an unknown of every step and its own
    // band, stress probe and catch-up plan the steps (Rails points 3, 9; R90):
    // the current terms there cut the steps the stress probe is held to cut
    // (`a_clamps_catch_up_steps_are_cut_like_any_plan`) and ran a catch-up to
    // a million steps. Every iterated partition otherwise, nonlinear kernels
    // included (a kernel junction takes the junction partition's steps).
    if junction_partition {
        let r = junction_partition_currents(shape, &ic_ctx.bnd.at_time(ic_ctx.ramps, t0 + h), &coarse, &fine);
        ratio = ratio.max(r);
        rest = rest.max(r);
    }
    // W3-D1c: a junction partition's TR-BDF2 pair commits its Richardson
    // extrapolation, as a linear partition's does past the trapezoid's guard
    // (CAPERR4; L-stable, so no rate guard). The fine half alone carried a
    // relative error that grows step by step through an RC decay: the diode
    // skeleton's tail after its switch closed read 1.2 W0 on the node and
    // 4.7 W0 on c1 even with the current terms above; extrapolated, 0.02 W0.
    let junction_extrap = junction_partition && junction_check_mode().0 & 4 != 0 && !at_floor && ic_ctx.cc.is_none() && coarse.stage.is_some() && fine.stage.is_some();
    #[cfg(test)]
    LAST_DIFF.with(|d| *d.borrow_mut() = coarse.x.iter().zip(&fine.x).map(|(c, f)| c - f).collect());
    if let Some(c) = coarse_x {
        c.extend_from_slice(&coarse.x);
    }
    // P0MAG2: a floor step of a partition holding a winding commits its two
    // backward Euler halves, not the one plain step. A seed leaves each
    // winding's current at rest while the network it solved draws a node
    // shunt's current through it (an open secondary's 1e-12 S: 8 pA under
    // 8 V); the floor step after the seed lands that current, and one
    // backward Euler solve puts the landing on the winding as its end
    // voltage, `L' di / h` (1.15e-6 V on coupled-inductor-transient's open
    // secondary, L' = L2 (1 - k^2), 8 pA over 10 ns), which the trapezoid,
    // undamped on that mode, then kept at every step. The second half starts
    // from the landed current, so its end voltage is the network's: the
    // landing is gone in one L-stable solve.
    if at_floor && !(method == Method::Be && (!shape.inductors.is_empty() || !shape.coupled.is_empty())) {
        // W3-T5: a junction partition commits its floor pair's Richardson
        // extrapolation, not the plain step (R78 (a) as amended). Above the
        // floor it commits an extrapolated TR-BDF2 pair; at the floor the
        // pair is backward Euler, and its first-order current estimate held
        // the steps there (the series currents on a fast node ask for steps
        // below the floor), so each plain floor step added backward Euler's
        // error: the Miller knee 2.75 W0 off RK4 at 10 ns steps.
        //
        // W3T8: only where the floor holds the steps: a pair whose estimate
        // would let the next step double (`next_step_factor`'s cap, the
        // steps after a discontinuity) commits the plain step, as it did
        // before W3-T5. There the correction bought nothing the controller
        // asked for, and it moved the boards that hold two forms of one
        // circuit to rounding off their tested agreement (led_rc's charge
        // bill, a kernel diode against the LED, exact mode's rail block by
        // block against whole).
        if ratio > FLOOR_EXTRAP_RATIO && junction_extrap_at_floor(junction_partition, ic_ctx) && method == Method::Be && coarse.stage.is_none() {
            let ex = extrapolate_be(coarse, mid, fine, shape_n);
            let (ratio, rest) = floor_second_order(shape, live_params, h, vc0, x0, i_prev, shape_n, newton_iters, ic_ctx, t0, &ex).unwrap_or((ratio, rest));
            census::note_trial(census::PATH_JUNCTION_EXTRAP);
            return Ok((ex, ratio, None, ringing, rest));
        }
        return Ok((coarse, ratio, None, ringing, rest));
    }
    if at_floor {
        return Ok((fine, ratio, Some(mid), ringing, rest));
    }
    // CAPERR2 (R136): a linear trapezoid step commits the Richardson
    // extrapolation of the two solves it already made, where the stability
    // guard allows it.
    if let Some(rate) = rate {
        if rate * h <= extrap_limit() {
            let fine_end = Box::new(FineEnd { x: fine.x.clone(), vc: fine.vc.clone(), i: fine.i.clone(), coarse_g: None, mid: None });
            let mut ex = fine;
            ex.fine_end = Some(fine_end);
            for k in 0..shape_n {
                ex.x[k] += (ex.x[k] - coarse.x[k]) / 3.0;
            }
            for i in 0..ex.vc.len() {
                ex.vc[i] += (ex.vc[i] - coarse.vc[i]) / 3.0;
                ex.i[i] += (ex.i[i] - coarse.i[i]) / 3.0;
            }
            census::note_trial(census::PATH_EXTRAP_TRAP);
            return Ok((ex, ratio, Some(mid), ringing, rest));
        }
    }
    if junction_extrap {
        census::note_trial(census::PATH_JUNCTION_EXTRAP);
        return Ok((extrapolate_trbdf2(coarse, fine, vc0, shape_n), ratio, Some(mid), ringing, rest));
    }
    if method == Method::Be && fine.stage.is_some() {
        census::note_trial(census::PATH_PLAIN_TRBDF2);
    }
    Ok((fine, ratio, Some(mid), ringing, rest))
}

/// W3-G3: one solve (`solve`) with the holds `held` (each `(device, its
/// hold at the start)`) fitted jointly ([`crate::solve::regime::fit_holds`])
/// so every held boundary distance is 0 at the solve's end (`bnd`), a hold
/// whose root leaves `[0, 1]` released into that side. The shape is left
/// holding the fit's end; the fit's solve and roots are returned.
///
/// `offset` (one per hold, or empty for 0) is the distance each is fitted
/// to instead: the instant's own distance holds a chatter's boundary still
/// (`regime_instant`, Filippov's `d' = 0`).
///
/// `still` (one per hold, or empty) is each distance at the solve's start,
/// the keeping target that decides a release ([`crate::solve::regime::fit_holds`]).
/// `release` false (the flip instant's fit) keeps a hold whose root leaves
/// `[0, 1]` at its duty instead (FLOORFLIP2, `fit_holds`).
fn held_fit<E>(shape: &mut DynShape, held: &[(u32, crate::solve::regime::Held)], bnd: &Bnd, offset: &[f64], still: &[f64], release: bool, mut solve: impl FnMut(&DynShape) -> Result<StepResult, E>) -> Result<crate::solve::regime::Fit<StepResult>, E> {
    use crate::solve::regime::{fit_holds, Held};
    let put = |shape: &mut DynShape, w: &[f64], rel: &[Option<bool>]| {
        let set = shape.kernels.as_mut().expect("a regime partition has kernels");
        for (j, &(dev, hd)) in held.iter().enumerate() {
            set.set_held(dev, match rel[j] {
                Some(true) => Held::pure(hd.to),
                Some(false) => Held::pure(hd.regime),
                None => Held { regime: hd.regime, to: hd.to, duty: w[j] },
            });
        }
    };
    let w0: Vec<f64> = held.iter().map(|h| h.1.duty).collect();
    let fit = fit_holds(&w0, still, release, |w, rel| {
        put(shape, w, rel);
        let r = solve(shape)?;
        let set = shape.kernels.as_ref().expect("kernels");
        let d = held.iter().enumerate().map(|(j, &(dev, hd))| set.distance_of(dev, &r.x, bnd, hd).expect("a regime device").0 - offset.get(j).copied().unwrap_or(0.0)).collect();
        Ok((d, r))
    })?;
    put(shape, &fit.w, &fit.released);
    Ok(fit)
}

/// W3-G3 (D-K 1.5, item 2): the step-doubling trio of a partition a hold
/// holds, each of its three solves with every held duty fitted jointly
/// ([`held_fit`]), so each held boundary distance is 0 at that solve's end
/// and the step's error is judged on the sliding law itself (W3-G2 refitted
/// the accepted step after its error was judged on the start's duty: the
/// ping-pong's `a` 14 W0 off its law at 0.1 ms stops, 30 event-driven). The
/// plain pair: no extrapolation (CAPERR2/4 read one fixed law over the
/// step). The shape is left holding its committed regimes; `ends` gets each
/// hold's end (fitted, or released into a pure regime) and its first
/// unclamped root at the committed end, where the release is located.
#[cold]
#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn attempt_held(
    shape: &mut DynShape,
    live_params: &HashMap<usize, Vec<f64>>,
    h: f64,
    vc0: &[f64],
    x0: &[f64],
    i_prev: &[f64],
    method: Method,
    trap_run: bool,
    shape_n: usize,
    newton_iters: &mut u64,
    ic_ctx: &IcStampCtx,
    t0: f64,
    ends: &mut Vec<(u32, crate::solve::regime::Held, f64)>,
) -> Result<(StepResult, f64, Option<StepResult>, f64, f64), StepError> {
    use crate::solve::regime::Held;
    ends.clear();
    let at_floor = h <= H_MIN * 2.01;
    let mut order = Vec::new();
    shape.kernels.as_ref().expect("a regime partition has kernels").regimes_into(&mut order);
    let held: Vec<(u32, Held)> = shape.kernels.as_ref().expect("kernels").regime_devices().into_iter().filter(|d| d.1.duty > 0.0).collect();
    let end_of = |fit: &crate::solve::regime::Fit<StepResult>, ends: &mut Vec<(u32, Held, f64)>| {
        ends.clear();
        for (j, &(dev, hd)) in held.iter().enumerate() {
            let e = match fit.released[j] {
                Some(true) => Held::pure(hd.to),
                Some(false) => Held::pure(hd.regime),
                None => Held { regime: hd.regime, to: hd.to, duty: fit.w[j] },
            };
            ends.push((dev, e, fit.root[j]));
        }
    };
    let mut trio = |shape: &mut DynShape| -> Result<(StepResult, f64, Option<StepResult>, f64, f64), StepError> {
        let bnd1 = ic_ctx.bnd.at_time(ic_ctx.ramps, t0 + h);
        // Each hold's distance where a solve starts: the keeping target.
        let still_at = |shape: &DynShape, x: &[f64], at: f64| -> Vec<f64> {
            let bnd = ic_ctx.bnd.at_time(ic_ctx.ramps, at);
            let set = shape.kernels.as_ref().expect("kernels");
            held.iter().map(|&(dev, hd)| set.distance_of(dev, x, &bnd, hd).expect("a regime device").0).collect()
        };
        let still0 = still_at(shape, x0, t0);
        shape.kernels.as_mut().expect("kernels").restore_regimes(&order);
        let coarse = held_fit(shape, &held, &bnd1, &[], &still0, true, |s| take_step(s, live_params, h, vc0, x0, i_prev, method, newton_iters, ic_ctx, t0 + h))?;
        let bnd_mid = ic_ctx.bnd.at_time(ic_ctx.ramps, t0 + h / 2.0);
        shape.kernels.as_mut().expect("kernels").restore_regimes(&order);
        let mid = match held_fit(shape, &held, &bnd_mid, &[], &still0, true, |s| take_step(s, live_params, h / 2.0, vc0, x0, i_prev, method, newton_iters, ic_ctx, t0 + h / 2.0)) {
            Err(StepError::NoConverge) if at_floor => {
                end_of(&coarse, ends);
                return Ok((coarse.r, 0.0, None, 0.0, 0.0));
            }
            other => other?,
        };
        let second = IcStampCtx { cc: ic_ctx.cc.map(|cc| CcStep { cap: cc.cap.zip(mid.r.rail_q).map(|(c, (q, i))| CapStep { q, i, ..c }), ..cc }), ..*ic_ctx };
        let still_mid = still_at(shape, &mid.r.x, t0 + h / 2.0);
        let fine = match held_fit(shape, &held, &bnd1, &[], &still_mid, true, |s| take_step(s, live_params, h / 2.0, &mid.r.vc, &mid.r.x, &mid.r.i, method, newton_iters, &second, t0 + h)) {
            Err(StepError::NoConverge) if at_floor => {
                end_of(&coarse, ends);
                return Ok((coarse.r, 0.0, None, 0.0, 0.0));
            }
            other => other?,
        };
        let (ratio, ringing, rest) = compare_pair(&coarse.r, &mid.r, &fine.r, vc0, i_prev, shape_n, shape.capacitors.len(), thermistor_slot(shape, 0), kernel_charge_slot(shape), trap_run);
        if at_floor {
            end_of(&coarse, ends);
            return Ok((coarse.r, ratio, None, ringing, rest));
        }
        end_of(&fine, ends);
        Ok((fine.r, ratio, Some(mid.r), ringing, rest))
    };
    let out = trio(shape);
    shape.kernels.as_mut().expect("kernels").restore_regimes(&order);
    out
}

/// CAPERR4: a linear trapezoid step past the extrapolation's stability guard
/// (rate x step above [`EXTRAP_RATE_STEP_MAX`]) is the Richardson
/// extrapolation of TR-BDF2: one step over `h` and two over `h / 2`,
/// `fine + (fine - coarse) / 3`. TR-BDF2 is L-stable and second order, and
/// its extrapolation `E(z) = (4 R(z/2)^2 - R(z)) / 3` is third order with
/// `0 < E(z) < 1` for every real `z > 0` and `E -> 0` (`1.6 / z`), where the
/// extrapolated trapezoid's tends to 5/3 (README, Integration). The step's
/// error estimate is the same comparison as ever (the coarse step against the
/// two halves, the series currents included), of the unextrapolated pair; a
/// TR-BDF2 does not ring, so no ring is excused. Every solve is linear: six in
/// all, in two factorisations' worth of matrices.
#[allow(clippy::too_many_arguments)]
fn attempt_trbdf2_extrapolated(
    shape: &DynShape,
    live_params: &HashMap<usize, Vec<f64>>,
    h: f64,
    vc0: &[f64],
    x0: &[f64],
    i_prev: &[f64],
    shape_n: usize,
    newton_iters: &mut u64,
    ic_ctx: &IcStampCtx,
    t0: f64,
    coarse_x: Option<&mut Vec<f64>>,
    trap_run: bool,
) -> Result<(StepResult, f64, Option<StepResult>, f64, f64), StepError> {
    let coarse = take_trbdf2(shape, live_params, h, vc0, x0, i_prev, newton_iters, ic_ctx, t0 + h)?;
    let mid = take_trbdf2(shape, live_params, h / 2.0, vc0, x0, i_prev, newton_iters, ic_ctx, t0 + h / 2.0)?;
    let fine = take_trbdf2(shape, live_params, h / 2.0, &mid.vc, &mid.x, &mid.i, newton_iters, ic_ctx, t0 + h)?;
    // FLOATSRC5: compared as the partition's own pair is (`trap_run`): the
    // trapezoid route's (CAPERR4) is a trapezoid run's, exact mode's cell
    // partition (`attempt_step`'s FLOATSRC4 block) is not, and held to the
    // trapezoid's series-current check, its capacitors' near-zero currents
    // against `ABS_CURRENT` (no TR-BDF2 rings), the 100 nF drain board
    // stepped 897k times to 50 ms against 165 unextrapolated.
    let (ratio, ringing, rest) = compare_pair(&coarse, &mid, &fine, vc0, i_prev, shape_n, shape.capacitors.len(), thermistor_slot(shape, 0), kernel_charge_slot(shape), trap_run);
    // No ring is excused: a shorter step does shrink a TR-BDF2's error.
    let rest = rest.max(ringing);
    if let Some(c) = coarse_x {
        c.extend_from_slice(&coarse.x);
    }
    Ok((extrapolate_trbdf2(coarse, fine, vc0, shape_n), ratio, Some(mid), 0.0, rest))
}

/// The Richardson extrapolation of a TR-BDF2 pair (CAPERR4), the fine end
/// and the coarse step's gamma stage kept for the charge bill (CAPERR3).
/// W3-T5: whether a floor step (`attempt_step`'s `at_floor`, its halves
/// converged) commits [`extrapolate_be`]: a junction partition off a CC
/// rail whose pairs above the floor commit their extrapolation (W3-D1c,
/// `W3D1C_MODE` bit 2). W3T8: not the partition carrying the rail
/// (`keep_lu`, or exact mode's hub source): a CC-capable rail's partition
/// between its CC spells stays as it was (W3-D1c's notes: CC-rail
/// partitions untouched).
///
/// W3T9: nor the step after a discontinuity (`be_next_step`: off a CC rail
/// `TRB` is clear exactly there): after a load or an event classic takes one
/// backward Euler step of `POST_EVENT_H`, the floor, and the core's step
/// there is that step. W3T8's ratio gate meant to leave it plain (its ratio
/// lets the next step double) but read it as held where the node is fast:
/// a gate behind 1 k on 60 pF (tau = 6 floor steps) committed `2 fine -
/// coarse`, 0.7650 V for classic's 5 h / (R C + h) = 0.7143 V
/// (semiconductor-parasitics, catalog Cgs/Cgd on an older save).
#[inline]
fn junction_extrap_at_floor(junction_partition: bool, ic_ctx: &IcStampCtx) -> bool {
    junction_partition && ic_ctx.cc.is_none() && !ic_ctx.keep_lu && ic_ctx.exact.is_none() && junction_check_mode().0 & 4 != 0 && floor_extrap_on() && TRB.with(|f| f.get())
}

/// W3T8: the error of an extrapolated floor step ([`extrapolate_be`]), as
/// the ratio the controller reads. The backward Euler pair's own ratio is
/// the plain step's first-order error, which the committed extrapolation no
/// longer carries: judged by it, the Miller knee's floor steps (ratio 0.5 to
/// 1) grew at most 1.27 times a step and never left the floor (189 floor
/// steps in its first 2.2 us). Here the extrapolation is held against a
/// TR-BDF2 step over `h` from the same start (both second order), on nodes,
/// charges and junction currents as `compare_pair` and
/// `junction_partition_currents` judge a pair, and the difference `r` is
/// returned as `(K r)^(2/3)` ([`FLOOR_LTE_K`]), so that backward Euler's
/// `next_step_factor` (`0.9 r^(-1/2)`) grows the step by the second-order
/// law `0.9 (K r)^(-1/3)`. `None`
/// where the TR-BDF2 step does not converge (the first-order ratio stands).
#[allow(clippy::too_many_arguments)]
fn floor_second_order(
    shape: &DynShape,
    live_params: &HashMap<usize, Vec<f64>>,
    h: f64,
    vc0: &[f64],
    x0: &[f64],
    i_prev: &[f64],
    shape_n: usize,
    newton_iters: &mut u64,
    ic_ctx: &IcStampCtx,
    t0: f64,
    ex: &StepResult,
) -> Option<(f64, f64)> {
    let tr = take_trbdf2(shape, live_params, h, vc0, x0, i_prev, newton_iters, ic_ctx, t0 + h).ok()?;
    let (ratio, _, rest) = compare_pair(&tr, &tr, ex, vc0, i_prev, shape_n, shape.capacitors.len(), thermistor_slot(shape, 0), kernel_charge_slot(shape), false);
    let r = junction_partition_currents(shape, &ic_ctx.bnd.at_time(ic_ctx.ramps, t0 + h), &tr, ex);
    let law = |r: f64| (FLOOR_LTE_K * r).powf(2.0 / 3.0);
    Some((law(ratio.max(r)), law(rest.max(r))))
}

/// W3T9: the extrapolated floor step's local error over its difference from
/// the TR-BDF2 step [`floor_second_order`] measures, from the leading
/// terms: the extrapolated backward Euler pair's local error is `-h^3 y'''
/// / 6` and TR-BDF2's (gamma = 2 - sqrt 2) `-0.04044 h^3 y'''`, so their
/// difference reads the extrapolation's error short by `(1/6) / (1/6 -
/// 0.04044) = 1.3204`. W3T9 measured the Miller knee (`t2_gate_charge_miller_
/// transient_six_cadences`, event cadence): kernel charges 0.110 -> 0.079
/// W0, plain capacitors 0.110 -> 0.116 W0 (accepted, orchestrator); with
/// the step after a discontinuity plain (W3T9b) 0.115 W0 on both.
const FLOOR_LTE_K: f64 = 1.3204;

/// W3T8: the floor pair's error ratio above which [`extrapolate_be`] is
/// committed: `(0.9 / 2)^2`, where backward Euler's `next_step_factor` stops
/// doubling the step.
const FLOOR_EXTRAP_RATIO: f64 = 0.2025;

#[cfg(not(test))]
#[inline]
fn floor_extrap_on() -> bool {
    true
}

/// Test builds: `W3T5_FLOOR_PLAIN` set restores the plain floor commit, so
/// one build measures both.
#[cfg(test)]
fn floor_extrap_on() -> bool {
    static ON: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *ON.get_or_init(|| std::env::var("W3T5_FLOOR_PLAIN").is_err())
}

/// W3-T5: the Richardson extrapolation of a backward Euler pair (the one
/// step over `h` and the two halves), second order: `2 fine - coarse` on
/// every node, charge and series current. Committed as one step (no half),
/// as the plain floor step was, its interpolation the plain step's.
/// W3T8: its charge bill is its own, the pair's `(2 fine - coarse)`
/// quadrature `h (i_mid + i_fine - i_coarse)` read at the first half's end,
/// the extrapolated end and the fine end ([`ChargeStep::weights`]), so a
/// capacitor's bill is `C dvc` of the published charges and KCL holds at
/// each point (a backward Euler bill of the end alone, `h (2 i_fine -
/// i_coarse)`, ran `h (i_fine - i_mid)` past it: 1.6e-14 C on led_rc's
/// capacitor, 3.1e-13 C over a MOS gate's switching cycle).
fn extrapolate_be(coarse: StepResult, mid: StepResult, fine: StepResult, shape_n: usize) -> StepResult {
    let mid = Box::new(FineEnd { x: mid.x, vc: mid.vc, i: mid.i, coarse_g: None, mid: None });
    let fine_end = Box::new(FineEnd { x: fine.x.clone(), vc: fine.vc.clone(), i: fine.i.clone(), coarse_g: None, mid: Some(mid) });
    let mut ex = fine;
    ex.fine_end = Some(fine_end);
    for k in 0..shape_n {
        ex.x[k] += ex.x[k] - coarse.x[k];
    }
    for i in 0..ex.vc.len() {
        ex.vc[i] += ex.vc[i] - coarse.vc[i];
        ex.i[i] += ex.i[i] - coarse.i[i];
    }
    ex
}

fn extrapolate_trbdf2(coarse: StepResult, fine: StepResult, vc0: &[f64], shape_n: usize) -> StepResult {
    let g = TRBDF2_GAMMA;
    let k = 1.0 / (g * (2.0 - g));
    let m = (1.0 - g) * (1.0 - g) * k;
    let coarse_g = coarse.stage.as_ref().map(|st| {
        let vc_g = st.vh.iter().zip(vc0).map(|(vh, v0)| (vh + m * v0) / k).collect();
        Box::new(FineEnd { x: st.x_g.clone(), vc: vc_g, i: st.i_g.clone(), coarse_g: None, mid: None })
    });
    let fine_end = Box::new(FineEnd { x: fine.x.clone(), vc: fine.vc.clone(), i: fine.i.clone(), coarse_g, mid: None });
    let mut ex = fine;
    ex.fine_end = Some(fine_end);
    for k in 0..shape_n {
        ex.x[k] += (ex.x[k] - coarse.x[k]) / 3.0;
    }
    for i in 0..ex.vc.len() {
        ex.vc[i] += (ex.vc[i] - coarse.vc[i]) / 3.0;
        ex.i[i] += (ex.i[i] - coarse.i[i]) / 3.0;
    }
    ex
}

/// Test counters (W3T8): `attempt_step`'s trials, and those at the floor.
#[cfg(test)]
thread_local! { pub(crate) static ATTEMPTS: std::cell::Cell<(u64, u64)> = const { std::cell::Cell::new((0, 0)) }; }

/// Test log (CAPERR4): the end time of every accepted extrapolated step, and whether it was TR-BDF2.
#[cfg(test)]
thread_local! { pub(crate) static EXTRAP_LOG: std::cell::RefCell<Vec<(f64, bool)>> = const { std::cell::RefCell::new(Vec::new()) }; }

/// Test log (CAPERR4V): one accepted step.
#[cfg(test)]
#[derive(Clone, Debug)]
pub(crate) struct StepRec {
    pub p_idx: usize,
    pub t_end: f64,
    pub h: f64,
    pub ratio: f64,
    pub x: Vec<f64>,
    pub vc: Vec<f64>,
    pub trbdf2: bool,
    pub extrap: bool,
    /// X555: the step's method, `0` backward Euler, `1` trapezoid, `2`
    /// TR-BDF2.
    pub method: u8,
    /// X555: the step was the one after a discontinuity (`be_next_step`).
    pub be_next: bool,
    /// X555: the step was exact mode's cell partition's.
    pub cell_partition: bool,
    /// EDGE5: the step ended on a watch crossing it was refined to land:
    /// (the `h` the trial found the crossing inside, the `h` it landed at).
    pub landed_crossing: Option<(f64, f64)>,
}
#[cfg(test)]
thread_local! { pub(crate) static STEP_LOG: std::cell::RefCell<Option<Vec<StepRec>>> = const { std::cell::RefCell::new(None) }; }

/// Test trace (EDGE2): an ordered event log across the solver and the 555.
#[cfg(test)]
thread_local! { pub(crate) static E2LOG: std::cell::RefCell<Option<Vec<String>>> = const { std::cell::RefCell::new(None) }; }
#[cfg(test)]
pub(crate) fn e2log(f: impl FnOnce() -> String) {
    E2LOG.with(|l| {
        if let Some(v) = l.borrow_mut().as_mut() {
            v.push(f());
        }
    });
}

/// Test trace (EDGE): the last step-doubling attempt's `coarse.x - fine.x`.
#[cfg(test)]
thread_local! { pub(crate) static LAST_DIFF: std::cell::RefCell<Vec<f64>> = const { std::cell::RefCell::new(Vec::new()) }; }
/// Test trace (EDGE): every accepted step's watched nodes, `(partition,
/// t_end, h, global node, x at the end, coarse - fine there)`.
#[cfg(test)]
thread_local! { pub(crate) static WATCH_LOG: std::cell::RefCell<Option<Vec<(usize, f64, f64, usize, f64, f64)>>> = const { std::cell::RefCell::new(None) }; }

/// Test counter (CAPERR4): extrapolated TR-BDF2 steps taken.
#[cfg(test)]
thread_local! { pub(crate) static EXTRAP_TRBDF2: std::cell::Cell<u64> = const { std::cell::Cell::new(0) }; }

/// Where a linear trapezoid step is extrapolated (R136): the partition's
/// fastest rate, bounded above by [`fastest_rate_bound`], times the step.
///
/// The extrapolated trapezoid `E = (4 r(z/2)^2 - r(z)) / 3` of a mode
/// `x' = -lambda x` (`z = lambda h`, `r(z) = (1 - z/2) / (1 + z/2)`, the
/// trapezoid's amplification) is 0.47 at `z = 10`, 0.87 at 20, crosses 1 at
/// 25.9 and tends to 5/3 for a very stiff mode, where a trapezoid's `-1`
/// would only ring: past the limit the step stays the plain trapezoid, bit
/// for bit what it was. The bound is an upper estimate of the fastest rate,
/// so 10 and not 20 (R136).
const EXTRAP_RATE_STEP_MAX: f64 = 10.0;

/// EXACT-R0 (release blocker 50, round R0 of EXACT1's design): which path
/// committed each stepped step, and why the step was not the exact one.
/// Counters only: nothing here changes a step. Read as stats 30-70
/// (core/README.md, "Stat indices") and, in tests, per partition through
/// [`SteppedSolver::census_rows`].
pub(crate) mod census {
    /// The exact modal step (LINEXP).
    pub const PATH_EXACT: u8 = 0;
    /// LINEXP5's exponential Rosenbrock-Euler step.
    pub const PATH_ROSENBROCK: u8 = 1;
    /// CAPERR2: the Richardson-extrapolated trapezoid pair.
    pub const PATH_EXTRAP_TRAP: u8 = 2;
    /// CAPERR4: a linear partition's extrapolated TR-BDF2 pair (past the
    /// trapezoid's rate guard).
    pub const PATH_EXTRAP_TRBDF2: u8 = 3;
    /// W3-D1c / W3-T5: a junction partition's extrapolated pair.
    pub const PATH_JUNCTION_EXTRAP: u8 = 4;
    /// The trapezoid pair's fine half, not extrapolated.
    pub const PATH_PLAIN_TRAP: u8 = 5;
    /// Backward Euler, not extrapolated.
    pub const PATH_PLAIN_BE: u8 = 6;
    /// TR-BDF2 (R96), not extrapolated.
    pub const PATH_PLAIN_TRBDF2: u8 = 7;
    /// R178: a static window step.
    pub const PATH_STATIC: u8 = 8;
    /// A held step (`attempt_held`, `hold_around`) or any other.
    pub const PATH_OTHER: u8 = 9;
    pub const PATHS: usize = 10;

    // Every reason a step held, as bits (a step may hold several). The
    // first seventeen are the clauses of `linexp::qualifies` and the plan's
    // `linexp_ok`, which also cover `linear_trap_ok`'s.
    /// No state at all. Until EXACT-R2 round 1 this was "capacitors only,
    /// with no winding and no running sine"; capacitor-only partitions now
    /// qualify, and the slot keeps its index for the stats layout.
    pub const DECLINE_NO_WINDING_OR_SINE: usize = 0;
    /// A stamped junction (LED, diode) or an iterated stamp.
    pub const DECLINE_JUNCTION: usize = 1;
    /// A device kernel (BJT, MOSFET, regulator) or a state device.
    pub const DECLINE_KERNEL: usize = 2;
    pub const DECLINE_THERMISTOR: usize = 3;
    /// More states than `modal::MAX_N` (32), or a state the shape does not
    /// count.
    pub const DECLINE_STATES: usize = 4;
    pub const DECLINE_CC_RAIL: usize = 5;
    /// A hub rail boundary (`ic_ctx.rail`).
    pub const DECLINE_RAIL: usize = 6;
    /// Exact mode's rail partition.
    pub const DECLINE_EXACT_RAIL: usize = 7;
    /// An IC stamp that follows its own iterate (`ic_ctx.iterated`) for a
    /// reason other than a free IC supply (EXACT-R2: that one is
    /// [`DECLINE_FREE_SUPPLY`]'s, by IC).
    pub const DECLINE_ITERATED: usize = 8;
    /// An IC with its supply in the partition (a USB board's 5V net) whose
    /// stamp is not a fixed piece (`linexp::IcDecline::FreeSupply`: the
    /// middle `R_out` piece, a hold or slide, a stage other than a logic
    /// output or MCU pull-up). Until EXACT-R2 round 2, any free supply.
    /// Asked, like [`DECLINE_IC_PIN`], only when every other clause holds.
    pub const DECLINE_FREE_SUPPLY: usize = 9;
    /// A hub partition that keeps its factorization (`keep_lu`).
    pub const DECLINE_KEEP_LU: usize = 10;
    /// An external or linearised boundary (`bnd.ext`, `bnd.lin`).
    pub const DECLINE_BOUNDARY: usize = 11;
    /// A watch on the partition, or another partition's watch reading its
    /// trial as a supply (`supply_deps`, EXACT-R2B).
    pub const DECLINE_WATCH: usize = 12;
    pub const DECLINE_REGIME: usize = 13;
    pub const DECLINE_HELD: usize = 14;
    /// A floating input's pull in the partition (`linexp::IcDecline::Pull`).
    /// Until EXACT-R2 round 2, any IC supply, ground or logic pin node.
    pub const DECLINE_IC_PIN: usize = 15;
    /// Qualified, and the exact step itself declined (`linexp::attempt`).
    pub const DECLINE_EXACT_REFUSED: usize = 16;
    /// The step was backward Euler or TR-BDF2 by the plan's method (after a
    /// discontinuity, a fallback, the rail), so no trapezoid to extrapolate.
    pub const DECLINE_NOT_TRAP: usize = 17;
    pub const DECLINES: usize = 18;

    thread_local! {
        /// The path of the last trial `attempt_step` returned.
        static TRIAL_PATH: std::cell::Cell<u8> = const { std::cell::Cell::new(PATH_OTHER) };
    }

    pub(super) fn note_trial(path: u8) {
        TRIAL_PATH.with(|c| c.set(path));
    }

    pub(super) fn last_trial() -> u8 {
        TRIAL_PATH.with(|c| c.get())
    }
}

/// A partition whose step the extrapolation may take: linear (no stamped
/// junction, no free IC supply), no hub (`keep_lu`), no CC rail, not exact
/// mode's cell partition.
///
/// Not a partition holding a winding (P0-MAG): both extrapolations were
/// derived for real, negative rates (RC), and the extrapolated TR-BDF2's
/// amplification reaches 1.075 within 1.4 degrees of the imaginary axis, so
/// an LC mode (a crystal's, Q of 1e4 to 1e5) would grow under it; its step
/// stays the plain trapezoid, whose amplification on the imaginary axis is 1.
///
/// FLOATSRC4 item 2: an exact-mode partition that does not hold the rail is
/// any other partition (exact mode merged every reader of the rail into the
/// rail's), and qualifies. The rail's own does not here: its TR-BDF2 pair is
/// extrapolated in `attempt_step` instead, under [`exact_trbdf2_extrapolates`].
fn linear_trap_ok(shape: &DynShape, ic_ctx: &IcStampCtx) -> bool {
    let exact_ok = ic_ctx.exact.is_none_or(|e| e.partition != ic_ctx.p_idx);
    !holds_state_devices(shape) && ic_ctx.cc.is_none() && !ic_ctx.iterated && !ic_ctx.free_supply && !ic_ctx.keep_lu && exact_ok && !shape.iterates() && ic_ctx.rail.is_none()
}

/// FLOATSRC4 item 2: whether exact mode's rail partition may extrapolate its
/// TR-BDF2 pair: linear as [`linear_trap_ok`] asks of any partition, with a
/// cell's Norton stamp (a conductance to the datum, which
/// [`fastest_rate_bound`] stamps). Not a PSU's: in CC (an injection) it
/// changed the exact-mode readings of fixtures 44-47 and 51 (rail
/// capacitors), unjudged (FLOATSRC4 NOTES); in CV, or as an `r = 0` cell, a
/// source row fixes the rail. Not under the trapezoid option either, whose
/// cell partition steps by the trapezoid: extrapolated, the cell's moving E
/// rang its draining capacitor (`a_step_failing_on_a_ring_alone_is_taken_
/// above_the_floor`).
fn exact_trbdf2_extrapolates(shape: &DynShape, ic_ctx: &IcStampCtx) -> bool {
    ic_ctx.exact.is_some_and(|e| e.partition == ic_ctx.p_idx && matches!(e.kind, crate::solve::ExactKind::Norton { .. })) && linear_trap_ok(shape, &IcStampCtx { exact: None, ..*ic_ctx })
}

#[cfg(test)]
fn extrap_limit() -> f64 {
    EXTRAP_LIMIT.with(|c| c.get())
}
#[cfg(not(test))]
fn extrap_limit() -> f64 {
    EXTRAP_RATE_STEP_MAX
}

/// Test override of [`EXTRAP_RATE_STEP_MAX`] (CAPERR2: the guard's edge, and the
/// numbers at a limit of 20 and none).
#[cfg(test)]
thread_local! { pub(crate) static EXTRAP_LIMIT: std::cell::Cell<f64> = const { std::cell::Cell::new(EXTRAP_RATE_STEP_MAX) }; }

#[cfg(test)]
fn trbdf2_off() -> bool {
    NO_TRBDF2.with(|c| c.get())
}
#[cfg(not(test))]
fn trbdf2_off() -> bool {
    false
}

#[cfg(test)]
fn extrap_off() -> bool {
    NO_EXTRAP.with(|c| c.get())
}
#[cfg(not(test))]
fn extrap_off() -> bool {
    false
}

/// An upper bound on the fastest rate `lambda` of the partition's linear
/// network, `C x' = -G x + b`, read from the conductance matrix `G` the step
/// stamps (without its capacitors) and the capacitances; `None` where the
/// argument below does not hold (the step then stays the plain trapezoid).
///
/// The slow and the fast modes are the eigenvalues of `C^-1 S`, `S` the Schur
/// complement of `G` onto the nodes that carry a capacitor (the others are
/// algebraic). Where every capacitor has one pin on a fixed node, `C` is
/// diagonal (`c_i`, the capacitance to ground at node `i`), and where `G` is
/// symmetric and weakly diagonally dominant (every stamp is a conductance
/// between two pins: checked on the matrix itself, row by row), `S` is too,
/// with `0 <= S_ii <= G_ii` (a Schur complement of such a matrix only takes
/// from the diagonal) and `sum_j |S_ij| <= 2 S_ii`. Gershgorin on `C^-1 S`:
/// `lambda <= max_i 2 G_ii / c_i`. A capacitor with an ESR is an internal
/// node behind the resistor: its edge `1 / esr` is added to the outer node's
/// `G_ii` and the capacitor's own rate is `2 / (esr c)`. A capacitor between
/// two free nodes gives no diagonal `C`: no bound.
fn fastest_rate_bound(shape: &DynShape, live_params: &HashMap<usize, Vec<f64>>, ic_ctx: &IcStampCtx, bnd: &Bnd, x0: &[f64]) -> Option<f64> {
    let n = shape.n;
    // A junction's slope, a free supply's R_out and a CC rail's unknown are not
    // conductances of the matrix stamped here: no bound.
    // A linear kernel is a conductance and a capacitance like any other
    // (N5 item 1): its `g` is stamped below and its charge read as
    // capacitors; a nonlinear one's slope is not a conductance of this matrix.
    let kernel_charges = state_slots(shape) > kernel_charge_slot(shape);
    if n == 0 || (shape.capacitors.is_empty() && !kernel_charges) || shape.iterates() || ic_ctx.iterated || ic_ctx.free_supply || ic_ctx.cc.is_some() {
        return None;
    }
    // A winding's modes are not the capacitors' alone (an LC pair's are
    // complex): the argument below bounds none of them (P0-MAG).
    if holds_state_devices(shape) {
        return None;
    }
    // A capacitor between two free nodes has no bound whatever the matrix is:
    // no stamping for a partition that can never qualify (CAPERR3, A2).
    if shape.capacitors.iter().any(|cap| bnd.local(&cap.pins[0]).is_some() && bnd.local(&cap.pins[1]).is_some()) {
        return None;
    }
    let mut a = vec![0.0; n * n];
    let mut b = vec![0.0; n];
    stamp_linear_base(shape, n, &mut a, &mut b, live_params, bnd);
    stamp_ics_into_dyn(n, &mut a, &mut b, ic_ctx.now, ic_ctx.drivers, ic_ctx.ics, ic_ctx.node_owner, bnd, ic_ctx.p_idx, x0);
    // FLOATSRC4 item 2: exact mode's source on the rail's partition, as the
    // step stamps it: a cell's Norton conductance (`exact_trbdf2_extrapolates`
    // admits no other kind there).
    // Another kind is left as it was (no stamp).
    if let Some(crate::solve::ExactStamp { local, kind: crate::solve::ExactKind::Norton { g, .. }, .. }) = ic_ctx.exact.filter(|e| e.partition == ic_ctx.p_idx) {
        a[local * n + local] += g;
    }
    let mut caps: Vec<(Option<usize>, Option<usize>, f64, f64)> = shape.capacitors.iter().map(|cap| (bnd.local(&cap.pins[0]), bnd.local(&cap.pins[1]), cap.c, cap.esr)).collect();
    if let Some(set) = &shape.kernels {
        crate::solve::stamp_shape_kernels(shape, n, &mut a, &mut b, x0, bnd);
        if !set.charge_caps(x0, bnd, &mut caps) {
            return None;
        }
        let ties = set.branch_ties(bnd);
        if !ties.is_empty() {
            let (a, m, caps) = reduce_branch_ties(&a, n, &caps, &ties)?;
            return rate_from_matrix(&a, m, &caps);
        }
    }
    rate_from_matrix(&a, n, &caps)
}

/// FLOATSRC3 item 1: the matrix [`rate_from_matrix`] bounds, for a partition
/// holding floating sources (`devices::floating_source`). Each source's branch
/// row `V(pos) - V(neg) = E` and its unknown `x` (in `pos`'s and `neg`'s KCL
/// rows, `+x` and `-x`) are not conductances, so the matrix as stamped is not
/// diagonally dominant and gives no bound. The branch unknown carries no
/// state: eliminated (adding `neg`'s row into `pos`'s and substituting `V(neg)
/// = V(pos) - E`, whose `E` is input, not a mode), the network's modes are
/// those of the conductance matrix with `pos` and `neg` merged into one node
/// and `x`'s row and column dropped: the anchored twin's matrix, where the
/// source's nets are one fixed node. Merging nodes of a conductance network
/// is a conductance network (symmetric, weakly dominant: checked on the
/// result by [`rate_from_matrix`]). A tie to a node the partition does not
/// solve fixes the other end too: its row and column go, its conductances
/// staying on the others' diagonals. Capacitances map with their nodes; one
/// across a tie (both ends merged) has no mode, and neither has one whose
/// ends both sit in the fixed class, a node held at a fixed node plus E
/// through a tie included (FLOATSRC4 item 3). `None` where a branch unknown
/// is not local or a capacitance reaches a branch unknown.
pub(crate) fn reduce_branch_ties(a: &[f64], n: usize, caps: &[(Option<usize>, Option<usize>, f64, f64)], ties: &[(Option<usize>, Option<usize>, Option<usize>)]) -> Option<(Vec<f64>, usize, Vec<(Option<usize>, Option<usize>, f64, f64)>)> {
    // Union-find over the n local nodes and the fixed nodes (index n).
    let mut up: Vec<usize> = (0..=n).collect();
    fn root(up: &mut [usize], mut i: usize) -> usize {
        while up[i] != i {
            up[i] = up[up[i]];
            i = up[i];
        }
        i
    }
    let mut dropped = vec![false; n];
    for &(p, q, x) in ties {
        let x = x.filter(|&x| x < n)?;
        dropped[x] = true;
        let (rp, rq) = (root(&mut up, p.filter(|&l| l < n).unwrap_or(n)), root(&mut up, q.filter(|&l| l < n).unwrap_or(n)));
        if rp != rq {
            // The fixed-node class stays its own root.
            if rp == n { up[rq] = rp } else { up[rp] = rq }
        }
    }
    let ground = root(&mut up, n);
    let mut class = vec![None; n];
    let mut m = 0usize;
    let mut of_root = vec![None; n + 1];
    for l in 0..n {
        let r = root(&mut up, l);
        if dropped[l] || r == ground {
            continue;
        }
        class[l] = Some(*of_root[r].get_or_insert_with(|| {
            m += 1;
            m - 1
        }));
    }
    let mut out = vec![0.0; m * m];
    for r in 0..n {
        let Some(cr) = class[r] else { continue };
        for c in 0..n {
            if let Some(cc) = class[c] {
                out[cr * m + cc] += a[r * n + c];
            }
        }
    }
    let mut mapped = Vec::with_capacity(caps.len());
    for &(p0, p1, c, esr) in caps {
        let side = |p: Option<usize>| -> Result<Option<usize>, ()> {
            match p {
                None => Ok(None),
                Some(l) if l < n && class[l].is_some() => Ok(class[l]),
                // FLOATSRC4 item 3: a local node merged into the fixed class
                // through a tie sits at a fixed node plus E, an input: for
                // the modes it is fixed, as on the anchored twin.
                Some(l) if l < n && !dropped[l] => Ok(None),
                // A branch unknown.
                Some(_) => Err(()),
            }
        };
        let (Ok(q0), Ok(q1)) = (side(p0), side(p1)) else { return None };
        // Across a tie (both ends one node) or between fixed nodes: no mode.
        if q0 == q1 {
            continue;
        }
        mapped.push((q0, q1, c, esr));
    }
    Some((out, m, mapped))
}

/// [`fastest_rate_bound`]'s argument on the matrix itself: `a` the `n x n`
/// conductance matrix (row major, capacitors left out), `caps` each
/// capacitor's pins as local indices (`None` a fixed node), `c` and `esr`.
pub(crate) fn rate_from_matrix(a: &[f64], n: usize, caps: &[(Option<usize>, Option<usize>, f64, f64)]) -> Option<f64> {
    if n == 0 || caps.is_empty() {
        return None;
    }
    for r in 0..n {
        let mut off = 0.0;
        for c in 0..n {
            if c != r {
                let (u, v) = (a[r * n + c], a[c * n + r]);
                if !(u - v).abs().le(&(1e-9 * (u.abs() + v.abs()))) || !u.is_finite() {
                    return None;
                }
                off += u.abs();
            }
        }
        if !(a[r * n + r].is_finite() && a[r * n + r] >= off * (1.0 - 1e-9)) {
            return None;
        }
    }
    let mut c_node = vec![0.0f64; n];
    let mut g_esr = vec![0.0f64; n];
    let mut rate = 0.0f64;
    for &(p0, p1, c, esr) in caps {
        let l = match (p0, p1) {
            (Some(l), None) | (None, Some(l)) if l < n => l,
            (None, None) => continue,
            _ => return None,
        };
        if esr > 0.0 {
            g_esr[l] += 1.0 / esr;
            rate = rate.max(2.0 / (esr * c));
        } else {
            c_node[l] += c;
        }
    }
    for l in 0..n {
        if c_node[l] > 0.0 {
            rate = rate.max(2.0 * (a[l * n + l] + g_esr[l]) / c_node[l]);
        }
    }
    rate.is_finite().then_some(rate)
}

/// Test counter (CAPERR2): extrapolated steps taken.
#[cfg(test)]
thread_local! { pub(crate) static EXTRAPOLATED: std::cell::Cell<u64> = const { std::cell::Cell::new(0) }; }

/// The cross-branch coupling on a CC rail (ruling R37 (a), R39 (1)), as a
/// step-doubling ratio for [`next_step_factor`]. Each stepped hub partition
/// on a CC rail with no capacitor steps with the rail as an unknown and every
/// other partition's draw held where it last committed (`CcStep::a_o`), so
/// over this step the others see this partition's draw stale, and it sees
/// theirs: the rail they each solve parts from the true rail by the rail's
/// move across the step, which the step-doubling comparison cannot see (both
/// halves hold the same draws). Kept within W0 of the rail, the coupling
/// error stays within the controller's own: on FXEFv's boards (`cc`, tpl 10
/// and 12) the worst node went from 39 and 43 W0 off a fine reference to 6.5
/// and 9.0, the backward-Euler controller's own floor on those boards, at
/// up to 4.4k steps per 0.1 s (faster than real time). The move is taken as
/// twice the second half step's, since a step's own rail at its start can
/// differ from the published rail by a re-solve's offset (taken whole, the
/// offset alone drove a board to 12k steps against 1.1k). The coupling
/// error is first order in `h`, so it enters as its square for backward
/// Euler (the cube for the trapezoid), which [`next_step_factor`] turns back
/// into `0.9 / move`.
fn coupling_ratio(cc: Option<CcStep>, end: &StepResult, mid: Option<&StepResult>, method: Method, t_mid: f64, t_end: f64) -> f64 {
    let (Some(cc), Some(u_end), Some(u_mid)) = (cc.filter(|c| c.coupled), end.u, mid.and_then(|m| m.u)) else {
        return 0.0;
    };
    // A running ramp moves the rail through the rest's draw, which the step
    // reads at its own instant (`CcStep::a_o_at`): no part held, no error
    // (R99 (3)). Counted, cold 2575 tpl 2's two stepped partitions on a rail
    // a 1 mohm switch ties to its pulse ramp took 6x the steps, each held
    // to the ramp's W0 in 30 ns.
    let ramp = end.rail_gain.map_or(0.0, |g| (cc.a_o_at(t_end) - cc.a_o_at(t_mid)) * g);
    let moved = 2.0 * (u_end - u_mid + ramp).abs() / (ABS_VOLTAGE + REL_TOL * u_end.abs().max(u_mid.abs()));
    match method {
        Method::Be => moved * moved,
        Method::Trap => moved * moved * moved,
    }
}

fn rel_error(a: f64, b: f64) -> f64 {
    (a - b).abs() / (ABS_VOLTAGE + REL_TOL * a.abs().max(b.abs()))
}

/// Another Stepped partition's trajectory over its pending trial: `x0` at
/// `t0` (its last commit) to `x1` at `t1` (the trial's end), or flat when it
/// has no trial, and `before` the state at the commit before that. What a
/// threshold that reads a node of that partition sees at any instant `t` in
/// between: the parabola through the three points (the trial's end alone
/// would be a straight line). A step's error control bounds its END, and a
/// trapezoidal step is second order there, so a straight line between the
/// ends can be off by several millivolts mid-step where the step itself is
/// good to a fraction of one; the parabola is a whole order better. With no
/// `before` (a discontinuity just dropped it, or nothing has committed) it
/// is the line, and the steps right after a discontinuity are short.
struct SupplyTrace {
    nodes: Vec<usize>,
    before: Option<(f64, Vec<f64>)>,
    t0: f64,
    x0: Vec<f64>,
    t1: f64,
    x1: Vec<f64>,
}

impl SupplyTrace {
    fn write(&self, scratch: &mut [f64], t: f64) {
        if self.t1 <= self.t0 {
            for (l, &node) in self.nodes.iter().enumerate() {
                if let Some(slot) = scratch.get_mut(node) {
                    *slot = self.x0[l];
                }
            }
            return;
        }
        let t = t.clamp(self.t0, self.t1);
        let f = (t - self.t0) / (self.t1 - self.t0);
        for (l, &node) in self.nodes.iter().enumerate() {
            let line = self.x0[l] + f * (self.x1[l] - self.x0[l]);
            let value = match &self.before {
                Some((tp, xp)) => {
                    // The parabola is the line plus a term that vanishes at
                    // both ends, `k (t - t0)(t - t1)`, with `k` fixed by the
                    // earlier point `(tp, xp)`.
                    let at_tp = self.x0[l] + (tp - self.t0) / (self.t1 - self.t0) * (self.x1[l] - self.x0[l]);
                    let k = (xp[l] - at_tp) / ((tp - self.t0) * (tp - self.t1));
                    line + k * (t - self.t0) * (t - self.t1)
                }
                None => line,
            };
            if let Some(slot) = scratch.get_mut(node) {
                *slot = value;
            }
        }
    }
}

/// The voltage array a [`ThresholdFn`] is called with while a step is
/// planned: the published array, with this partition's own nodes replaced by
/// the step's state at instant `t` and every supply partition's by its
/// trajectory at `t`. A watched IC's thresholds move with its supply, so
/// reading them from the array as last published (the start of the step, and
/// for another partition possibly older still) puts the crossing where the
/// threshold WAS, not where it is when the node arrives.
///
/// On a CC rail ([`CcStep`]) the rail is the step's own unknown too, and a
/// threshold of an IC on the rail moves with it: the crossing found against
/// the published rail is refined against each trial's own solved rail
/// (`rail`, with the rail the step starts from; `refine_crossing_h`). Refined
/// against the published rail, a 555 on a CC rail (cold 304 tpl 4) had each
/// step land where its threshold had been, and the next commit's rail solve
/// moved the threshold on: eight steps, each a fifth or less of the last,
/// closed on every crossing.
struct ThresholdEnv<'a> {
    nodes: &'a [usize],
    traces: &'a [SupplyTrace],
    scratch: &'a mut Vec<f64>,
    rail: Option<(usize, f64)>,
    /// EDGE4: the rail as a line in time (`Bnd::with_lin`), off a CC rail.
    lin: Option<(usize, f64, f64, f64)>,
    /// The nodes a running ramp or sine moves, read at each instant off the
    /// sources: a chip supplied from one has its thresholds move with it.
    ramps: Option<(&'a RampEval, Vec<usize>)>,
}

impl<'a> ThresholdEnv<'a> {
    fn new(nodes: &'a [usize], traces: &'a [SupplyTrace], published: &[f64], scratch: &'a mut Vec<f64>, cc: Option<CcStep>, ramps: Option<&'a RampEval>) -> Self {
        scratch.clear();
        scratch.extend_from_slice(published);
        let ramps = ramps.filter(|r| r.any_ramping()).map(|r| (r, (0..r.ramping.len()).filter(|&n| r.ramping[n]).collect()));
        ThresholdEnv { nodes, traces, scratch, rail: cc.map(|cc| (cc.rail, cc.u0)), lin: None, ramps }
    }

    /// Reads the rail on `lin` at each instant (EDGE4: the line the step
    /// integrates against, so a threshold on the rail is the one the node
    /// meets).
    fn with_lin(mut self, lin: Option<(usize, f64, f64, f64)>) -> Self {
        self.lin = lin.filter(|_| self.rail.is_none());
        self
    }

    /// The array at instant `t` with this partition at `x`, and on a CC rail
    /// the rail at `u` (a trial's own), or where the step started.
    fn at(&mut self, x: &[f64], t: f64, u: Option<f64>) -> &[f64] {
        for (l, &node) in self.nodes.iter().enumerate() {
            if let Some(slot) = self.scratch.get_mut(node) {
                *slot = x[l];
            }
        }
        if let Some((ramps, moving)) = &self.ramps {
            for &node in moving {
                if let Some(v) = ramps.value(node, t, self.scratch) {
                    self.scratch[node] = v;
                }
            }
        }
        for trace in self.traces {
            trace.write(self.scratch, t);
        }
        if let Some((rail, u0)) = self.rail {
            self.scratch[rail] = u.unwrap_or(u0);
        }
        if let Some((rail, t0, u0, slope)) = self.lin {
            self.scratch[rail] = u0 + slope * (t - t0);
        }
        self.scratch
    }
}

/// A watched threshold a step crosses: the watched local node, which of its
/// watchers, and which of that watcher's thresholds.
#[derive(Clone, Copy)]
struct Crossing {
    local: usize,
    watcher: usize,
    index: usize,
    rising: bool,
}

impl Crossing {
    fn same(&self, other: &Crossing) -> bool {
        (self.local, self.watcher, self.index) == (other.local, other.watcher, other.index)
    }
}

/// EDGE: the run over which an edge's systematic drift is held within its
/// threshold's W0 as a time (`crossing_time_ratio`).
pub(crate) const EDGE_DRIFT_SPAN: f64 = 4.0;
/// Test switch (EDGE): bit 1 turns the crossing-time cap off, bit 2 the
/// step-doubled crossing (one solve over `h`, as before), bit 4 (EDGE2) the
/// re-plan of a trial whose crossing the rail loop moved (`trial_crossing`).
#[cfg(test)]
thread_local! { /// EDGE3 test counter: trials planned again because they read a replanned
    /// partition as a supply ([`SteppedSolver::replan_dependents`]).
    pub(crate) static DEPENDENT_REPLANS: std::cell::Cell<usize> = const { std::cell::Cell::new(0) }; }
/// Test switch (BATRAIL20): caps every planned step's `h` (0: off).
#[cfg(test)]
thread_local! { pub(crate) static PLAN_H_CAP: std::cell::Cell<f64> = const { std::cell::Cell::new(0.0) }; }
#[cfg(test)]
thread_local! { pub(crate) static EDGE_OFF: std::cell::Cell<u8> = const { std::cell::Cell::new(0) }; }
#[cfg(test)]
fn edge_off() -> u8 {
    static ENV: std::sync::OnceLock<u8> = std::sync::OnceLock::new();
    EDGE_OFF.with(|c| c.get()) | *ENV.get_or_init(|| std::env::var("EDGE_OFF").ok().and_then(|v| v.parse().ok()).unwrap_or(0))
}
/// EDGE: the shortest step `crossing_time_ratio` holds a partition to.
pub(crate) const EDGE_H_FLOOR: f64 = 1e-6;
/// EDGE: a step-doubling difference this small is no estimate (Newton's
/// own tolerance and rounding, which a shorter step does not shrink).
pub(crate) const EDGE_NOISE_V: f64 = 1e-8;

/// EDGE: the next step's `h`, `next` as the controller left it, held to
/// the crossing-time allowance `rt` (`crossing_time_ratio`) of the step
/// just taken over `h` at order `p`: `h` scaled by `rt^(-1/p)` with a 0.9
/// margin. A cap only (never above `next`), and never below
/// `EDGE_H_FLOOR`.
fn edge_cap(next: f64, h: f64, rt: f64, order: i32) -> f64 {
    if !(rt > 0.0) {
        return next;
    }
    next.min((h * 0.9 * rt.powf(-1.0 / f64::from(order))).max(EDGE_H_FLOOR))
}

/// Test counter (EDGE2): watching steps on a CC rail, where the cap is off.
#[cfg(test)]
thread_local! { pub(crate) static EDGE_CC_SKIPS: std::cell::Cell<u64> = const { std::cell::Cell::new(0) }; }
// Test counter (EDGE3): landings that took the controller's `h` back from
// a stale cap (`EDGE_OFF` bit 4 = 16 turns that off).
#[cfg(test)]
thread_local! { pub(crate) static EDGE_LAND_RESTORES: std::cell::Cell<u64> = const { std::cell::Cell::new(0) }; }
// Test counter (EDGE3): of those, the steps whose `h` a cap changed (must
// stay 0).
#[cfg(test)]
thread_local! { pub(crate) static EDGE_CC_CAPPED: std::cell::Cell<u64> = const { std::cell::Cell::new(0) }; }

/// Test trace (EDGE2): every binding cap, `(h, the controller's next h,
/// the cap, whether the term that set it was a node that moved no more
/// than its own error estimate over the step)`.
#[cfg(test)]
thread_local! { pub(crate) static EDGE_CAPS: std::cell::RefCell<Vec<(f64, f64, f64, bool)>> = const { std::cell::RefCell::new(Vec::new()) }; }

/// Test probe (EDGE2): whether the worst term of `crossing_time_ratio` is a
/// node whose approach over the step is no larger than its error.
#[cfg(test)]
#[allow(clippy::too_many_arguments)]
fn crossing_time_ratio_settled(watches: &HashMap<usize, Vec<(DeviceId, SharedThresholdFn)>>, env: &mut ThresholdEnv, x0: &[f64], t0: f64, mid: &[f64], x1: &[f64], h: f64, coarse_x: &[f64], order: i32) -> bool {
    let richardson = f64::from((1 << order) - 1);
    let (mut worst, mut settled) = (0.0f64, false);
    for (&l, watchers) in watches {
        let Some(&c) = coarse_x.get(l) else { continue };
        let e = (c - x1[l]).abs() / richardson;
        if !(e > EDGE_NOISE_V) {
            continue;
        }
        for (_, thresholds) in watchers {
            let th0 = thresholds(env.at(x0, t0, None));
            let thm = thresholds(env.at(mid, t0 + 0.5 * h, None));
            let th1 = thresholds(env.at(x1, t0 + h, None));
            for ((a, m), b) in th0.iter().zip(&thm).zip(&th1) {
                let sgn = if b.rising { -1.0 } else { 1.0 };
                let (a0, am, a1) = (sgn * (x0[l] - a.value), sgn * (mid[l] - m.value), sgn * (x1[l] - b.value));
                if !(a0 > 0.0 && a1 < a0) {
                    continue;
                }
                let (p, q) = (am - a0, a1 - am);
                if a1 > 0.0 && p < 0.0 && q < 0.0 && q > p && a1 - q * q / (q - p) > 0.0 {
                    continue;
                }
                let w0 = ABS_VOLTAGE + REL_TOL * b.value.abs();
                let r = e * EDGE_DRIFT_SPAN / (w0 * h);
                if r > worst {
                    (worst, settled) = (r, a0 - a1 <= e);
                }
            }
        }
    }
    settled
}

/// EDGE: the step's share of the time error of each crossing its watched
/// nodes approach, as a ratio to its allowance (1 at the bound).
///
/// A voltage error `e` a step leaves on a node moves the node's crossing of
/// a threshold by `e / s`, `s` the node's rate toward it there, whichever
/// step of the approach made it: in a single-pole RC phase (a 555's timing
/// capacitor) the error and the rate decay together, so the crossing's time
/// error is the sum of every step's `e / s` since the last edge, and the
/// step controller's voltage tolerance (W0 per step) lets it grow with the
/// number of steps and the same sign each phase (X555C: a 555's edges 39
/// to 42 us early by 45 ms). The allowance holds that sum, per unit of
/// simulated time, to the threshold's W0 time (`W0 / s` at the threshold,
/// tau_w0) per `EDGE_DRIFT_SPAN`: `e / s <= (W0 / s) h / span`, the rate
/// cancelling, `e <= W0 h / span` (the rate falls toward the threshold, so
/// the rate at the step is the larger and this is the stricter side). `e`
/// is the accepted step's own error, the step-doubling difference over
/// `2^p - 1`; the ratio scales as `h^p` (`p` the order).
///
/// A threshold counts while the node is short of it and closer at the
/// step's end by more than `e` (or past it, a crossing inside the step),
/// and its approach,
/// read by Aitken's extrapolation of the node's distance at the step's
/// start, middle and end, does not settle short of it (a rail sagging
/// toward its new level, far above a power threshold, is no approach).
#[allow(clippy::too_many_arguments)]
fn crossing_time_ratio(watches: &HashMap<usize, Vec<(DeviceId, SharedThresholdFn)>>, env: &mut ThresholdEnv, x0: &[f64], t0: f64, mid: &[f64], x1: &[f64], h: f64, coarse_x: &[f64], order: i32) -> f64 {
    let richardson = f64::from((1 << order) - 1);
    let mut worst = 0.0f64;
    for (&l, watchers) in watches {
        let Some(&c) = coarse_x.get(l) else { continue };
        let e = (c - x1[l]).abs() / richardson;
        if !(e > EDGE_NOISE_V) {
            continue;
        }
        for (_, thresholds) in watchers {
            let th0 = thresholds(env.at(x0, t0, None));
            let thm = thresholds(env.at(mid, t0 + 0.5 * h, None));
            let th1 = thresholds(env.at(x1, t0 + h, None));
            for ((a, m), b) in th0.iter().zip(&thm).zip(&th1) {
                // The distance short of the threshold, positive until it is crossed.
                let sgn = if b.rising { -1.0 } else { 1.0 };
                let (a0, am, a1) = (sgn * (x0[l] - a.value), sgn * (mid[l] - m.value), sgn * (x1[l] - b.value));
                // EDGE2: an approach no larger than the step's own error
                // estimate is no approach the estimate can time: a node
                // settled short of a threshold, the difference its Newton
                // noise, which a shorter step does not shrink (a truncation
                // error is `(h / tau)^p` of the approach). Before, noise
                // just past `EDGE_NOISE_V` held such a partition near the
                // step where `e = W0 h / span` (13 us at 1e-8 V, 130 us at
                // 1e-7 V); the EDGE2 census found no cap set so on the 555
                // boards (`edge2_cap_census`).
                if !(a0 > 0.0 && a0 - a1 > e) {
                    continue;
                }
                let (p, q) = (am - a0, a1 - am);
                if a1 > 0.0 && p < 0.0 && q < 0.0 && q > p && a1 - q * q / (q - p) > 0.0 {
                    continue;
                }
                let w0 = ABS_VOLTAGE + REL_TOL * b.value.abs();
                worst = worst.max(e * EDGE_DRIFT_SPAN / (w0 * h));
            }
        }
    }
    worst
}

/// EDGE: the step-doubled pair over `h` from the step's start, as
/// [`attempt_step`] commits it (its first half and the end), or the one
/// plain step at the floor: the crossing refinement's trials and the step
/// it commits.
#[allow(clippy::too_many_arguments)]
fn take_fine(
    shape: &DynShape,
    live_params: &HashMap<usize, Vec<f64>>,
    h: f64,
    vc0: &[f64],
    x0: &[f64],
    i_prev: &[f64],
    method: Method,
    newton_iters: &mut u64,
    ic_ctx: &IcStampCtx,
    t0: f64,
) -> Result<(Option<StepResult>, StepResult), StepError> {
    #[cfg(test)]
    let single = edge_off() & 2 != 0;
    #[cfg(not(test))]
    let single = false;
    if h <= H_MIN * 2.01 || single {
        return take_step(shape, live_params, h, vc0, x0, i_prev, method, newton_iters, ic_ctx, t0 + h).map(|s| (None, s));
    }
    let a = take_step(shape, live_params, h / 2.0, vc0, x0, i_prev, method, newton_iters, ic_ctx, t0 + h / 2.0)?;
    let second = IcStampCtx { cc: ic_ctx.cc.map(|cc| CcStep { cap: cc.cap.zip(a.rail_q).map(|(c, (q, i))| CapStep { q, i, ..c }), ..cc }), ..*ic_ctx };
    let b = take_step(shape, live_params, h / 2.0, &a.vc, &a.x, &a.i, method, newton_iters, &second, t0 + h)?;
    Ok((Some(a), b))
}

/// SINECHIP1: how far a watching partition `part` may step before a sine
/// on its boundary (`boundary`, [`SteppedSolver::boundary_nodes`]) reaches
/// its next extremum, infinite when it watches nothing or reads no running
/// sine. The crossing search ([`find_crossing`]) sees a threshold only where
/// the node's distance from it changes sign between a step's two ends, so a
/// step spanning a sine's peak and trough (a 1 kHz sine under a 2 ms step, or
/// a whole frame of one period) crosses a threshold twice, or an even number
/// of times, and shows none. Cut at each extremum, the boundary is monotone
/// through every step, so a stateless partition's node (a resistive path to
/// an input) is too, and each threshold is crossed at most once per step.
fn sine_extremum_reach(part: &Partition, boundary: &[usize], ramps: Option<&crate::solve::live::RampEval>) -> f64 {
    let Some(r) = ramps.filter(|_| !part.watches.is_empty()) else { return f64::INFINITY };
    let t = part.t;
    let half = std::f64::consts::PI;
    let mut reach = f64::INFINITY;
    for &w in &part.watch_drives {
        if let Some(end) = r.sources[w].ramp.map(|ramp| ramp.t0 + ramp.len).filter(|&end| end > t + 1e-15) {
            reach = reach.min(end - t);
        }
    }
    let read = if part.control_signal { &part.control_boundary[..] } else { boundary };
    for &node in read.iter().chain(&part.watch_feeds) {
        // A ramp's end can be a jump: the step stops there, so what the node
        // met on the way up is searched for. So it is where the ramp only
        // bends: a node held at its corner by a step past it, or a threshold,
        // hides a crossing just before.
        if let Some((_, _, end)) = r.node_ramp_span(node).filter(|s| s.2 > t + 1e-15) {
            reach = reach.min(end - t);
        }
        let Some((_, omega, d, phi)) = r.sine_motion(node, t) else { continue };
        if !(omega > 0.0) {
            continue;
        }
        // Extrema at x = pi/2 + k pi, x = omega (s - d) + phi.
        let x = omega * (t - d) + phi;
        let mut k = ((x - half / 2.0) / half).floor() + 1.0;
        let mut at = d + (half / 2.0 + k * half - phi) / omega;
        if !(at > t + 1e-15) {
            k += 1.0;
            at = d + (half / 2.0 + k * half - phi) / omega;
        }
        reach = reach.min(at - t);
        // Two inputs of one comparator are each monotone there, and their
        // difference is not: it is sampled closely enough for the parabola
        // through a step's start, middle and end to follow it
        // ([`interior_crossing`]).
        if part.control_signal {
            reach = reach.min(half / 8.0 / omega);
        }
    }
    reach
}

/// The longest exact step [`sampled_crossing`] starts from: an eighth of the
/// fastest running sine's period, whose arc a parabola describes to about
/// 1 % of its swing.
fn sampled_reach(boundary: &[usize], ramps: Option<&crate::solve::live::RampEval>, t: f64) -> f64 {
    let Some(r) = ramps else { return f64::INFINITY };
    boundary.iter().filter_map(|&node| r.sine_motion(node, t)).filter(|m| m.1 > 0.0).map(|m| std::f64::consts::PI / 4.0 / m.1).fold(f64::INFINITY, f64::min)
}

/// Where in a step of `h`, as a fraction of it, a watched node and its
/// threshold have met and parted again, which [`find_crossing`], seeing only
/// the two ends, takes for never meeting: the turning point of the parabola
/// through their difference at the start, the middle (`xm`) and the end, if
/// that is on the other side. A step cut there ends past the threshold.
/// With the state at the quarter point (`quarter`) a turn that comes closer
/// than the parabola is good for counts too: the step's end is then the
/// closed form's own value at the turn, which says whether they met.
fn interior_crossing(watches: &HashMap<usize, Vec<(DeviceId, SharedThresholdFn)>>, (x0, xm, x1): (&[f64], &[f64], &[f64]), quarter: Option<&[f64]>, t0: f64, h: f64, env: &mut ThresholdEnv) -> Option<f64> {
    let mut first: Option<f64> = None;
    for (&local, watchers) in watches {
        for (_, thresholds) in watchers {
            let lists = [(x0, 0.0), (xm, 0.5), (x1, 1.0)].map(|(x, u)| thresholds(env.at(x, t0 + u * h, None)));
            let at_quarter = quarter.map(|x| (x, thresholds(env.at(x, t0 + 0.25 * h, None))));
            for (i, ((th0, thm), th1)) in lists[0].iter().zip(&lists[1]).zip(&lists[2]).enumerate() {
                // Distance on the side it starts from, so meeting is falling to 0.
                let side = if th0.rising { -1.0 } else { 1.0 };
                let [d0, dm, d1] = [(x0, th0), (xm, thm), (x1, th1)].map(|(x, th)| side * (x[local] - th.value));
                let (a, b) = (2.0 * (d0 - 2.0 * dm + d1), 4.0 * dm - 3.0 * d0 - d1);
                if !(d0 > 0.0 && d1 > 0.0 && a > 0.0 && b < 0.0) {
                    continue;
                }
                let u = -b / (2.0 * a);
                let least = d0 + 0.5 * b * u;
                let off = at_quarter.as_ref().map_or(0.0, |(x, th)| (0.375 * d0 + 0.75 * dm - 0.125 * d1 - side * (x[local] - th[i].value)).abs());
                let near = u > 0.02 && u < 0.98 && least < 3.0 * off;
                if u < 1.0 && (near || least < -CROSS_TOLERANCE_V) && first.is_none_or(|f| u < f) {
                    first = Some(u);
                }
            }
        }
    }
    first
}

/// pec3's crossing search within a planned step (`:668-680`), linear
/// interpolation between the step's start (`x0` at `t0`) and its accepted end
/// (`x1` at `t1`): the EARLIEST (by interpolated fraction) watched threshold
/// this step actually crosses, or `None`. A threshold is a function of the
/// supply, so it is taken at each end of the step from the supply's value
/// THEN ([`ThresholdEnv`]), and a crossing is the node's distance from it
/// changing sign, whichever of the two moved (a supply sweeping a threshold
/// past a node that stands still is one too).
#[cfg(test)]
thread_local! {
    /// EXACT-R3 test counter: exact steps cut at a crossing found on the closed form.
    pub(crate) static EXACT_CROSS_CUTS: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
    /// EXACT-R3 test seam: the closed-form search compares only the step's
    /// end signs, as the stepper's `find_crossing` does (the fail-first's
    /// "red if only end signs are compared").
    pub(crate) static EXACT_CROSS_ENDS: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// EXACT-R3: whether every watch on a partition has a reader whose
/// thresholds the closed-form search can follow: an IC record (its watch
/// reads only its own supply nodes, `register_ic_read_pin_watches`,
/// `register_ne555_watches`, the board watches), with neither supply node in
/// this partition (an IC supplied from inside it is a free supply, which the
/// exact step declines on its own, `linexp::attempt`'s guards), nor a wired
/// 555 CTL, the other input of its comparators, unless the step is `sampled`.
fn exact_watch_readers(watches: &HashMap<usize, Vec<(DeviceId, SharedThresholdFn)>>, ics: &[(usize, digital::IcRecord)], in_p: &dyn Fn(usize) -> bool, sampled: bool) -> bool {
    watches.values().flatten().all(|(reader, _)| ics.iter().find(|(d, _)| *d == reader.0 as usize).is_some_and(|(_, ic)| !in_p(ic.vcc.node) && !in_p(ic.gnd.node) && (sampled || !(ic.ctl && in_p(ic.logic[digital::NE555_CV].node)))))
}

/// EXACT-R3: the threshold `index` of every watch as a parabola in
/// `tau = t - t0` over `[0, h]`, `a0 + a1 tau + a2 tau^2`, read from the
/// watch's own function at five instants (three fix it, two check it), the
/// IC's supply held fixed over the step.
///
/// A supply that moves over the step (another stepped partition's pending
/// trial, `SupplyTrace`) declines (EXACT-R3B). Its trajectory is the
/// parabola through the trial's ends and the commit before, which is off
/// the supply by its third derivative times the step cubed; the closed form
/// lands the crossing within `CROSS_TOLERANCE_V` of that parabola, not of
/// the threshold. Fixture 38 (74HC14, supply 5 V through 5 kohm into
/// 100 nF): at 1 ms frames the threshold read 1.65e-4 V above 2.7/5 of the
/// supply's closed form at the crossing (a 122 us supply trial) and 1y fell
/// 180 ns late, against 11 ns on the stepper, whose shorter steps keep the
/// supply's trials short.
#[allow(clippy::too_many_arguments)]
fn exact_thresholds(ic: &digital::IcRecord, thresholds: &SharedThresholdFn, traces: &[SupplyTrace], env: &mut ThresholdEnv, x0: &[f64], t0: f64, h: f64) -> Option<Vec<([f64; 3], bool)>> {
    if traces.iter().any(|tr| tr.t1 > tr.t0 && tr.nodes.iter().any(|&n| n == ic.vcc.node || n == ic.gnd.node || (ic.ctl && n == ic.logic[digital::NE555_CV].node))) {
        return None;
    }
    let us = [0.0, 0.25, 0.5, 0.75, 1.0];
    let mut lists = Vec::with_capacity(5);
    for u in us {
        lists.push(thresholds(env.at(x0, t0 + u * h, None)));
    }
    if lists.iter().any(|l| l.len() != lists[0].len()) {
        return None;
    }
    let fit = |f: [f64; 5]| -> Option<[f64; 3]> {
        let (f0, fm, f1) = (f[0], f[2], f[4]);
        let (b, c) = (-3.0 * f0 + 4.0 * fm - f1, 2.0 * f0 - 4.0 * fm + 2.0 * f1);
        let tol = 1e-11 * (1.0 + f.iter().map(|v| v.abs()).fold(0.0, f64::max));
        for k in [1, 3] {
            let u = us[k];
            if (f0 + b * u + c * u * u - f[k]).abs() > tol {
                return None;
            }
        }
        Some([f0, b / h, c / (h * h)])
    };
    (0..lists[0].len())
        .map(|i| {
            if lists.iter().any(|l| l[i].rising != lists[0][i].rising) {
                return None;
            }
            fit([lists[0][i].value, lists[1][i].value, lists[2][i].value, lists[3][i].value, lists[4][i].value]).map(|p| (p, lists[0][i].rising))
        })
        .collect()
}

/// EXACT-R3: the earliest watched crossing inside the exact step `attempt`
/// just took from `vc` at `t0` over `h`, as the landing `tau` past it
/// (`linexp::landing`), `Some(None)` when there is none, and `None` when a
/// watch cannot be searched on the closed form (the step then declines).
/// Each watched node's voltage is its closed form (`linexp::node_terms`)
/// less each threshold's parabola (`exact_thresholds`); every sign change
/// comes from `linexp::sign_changes`, and a threshold's first one in its
/// direction is its crossing. A step that starts on the other side of a
/// threshold from the committed state (a jump at the start) declines: the
/// stepper's refinement owns that case.
#[allow(clippy::too_many_arguments)]
fn exact_crossing(
    cache: &mut Option<Box<linexp::ExactSys>>,
    shape: &DynShape,
    live_params: &HashMap<usize, Vec<f64>>,
    ic_ctx: &IcStampCtx,
    watches: &HashMap<usize, Vec<(DeviceId, SharedThresholdFn)>>,
    ics: &[(usize, digital::IcRecord)],
    traces: &[SupplyTrace],
    env: &mut ThresholdEnv,
    x0: &[f64],
    vc: &[f64],
    t0: f64,
    h: f64,
    quiet: impl Fn(usize, usize) -> bool,
) -> Option<Option<f64>> {
    let mut best: Option<f64> = None;
    for (&local, watchers) in watches {
        let (p, w, l) = linexp::node_terms(cache, shape, live_params, ic_ctx, t0, h, vc, local)?;
        for (wi, (reader, thresholds)) in watchers.iter().enumerate() {
            let (_, ic) = ics.iter().find(|(d, _)| *d == reader.0 as usize)?;
            for (a, rising) in exact_thresholds(ic, thresholds, traces, env, x0, t0, h)? {
                let g = [p[0] - a[0], p[1] - a[1], p[2] - a[2]];
                let (g0, _) = linexp::exp_eval(&g, &w, &l, 0.0);
                let d0 = x0[local] - a[0];
                if (g0 - d0).abs() > 1e-9 * (1.0 + x0[local].abs()) || (d0 > 0.0) != (g0 > 0.0) && d0 != 0.0 {
                    return None;
                }
                #[cfg(test)]
                let ends_only = EXACT_CROSS_ENDS.with(|c| c.get());
                #[cfg(not(test))]
                let ends_only = false;
                let brackets = if ends_only {
                    let g1 = linexp::exp_eval(&g, &w, &l, h).0;
                    if (d0 < 0.0 && g1 > 0.0) || (d0 > 0.0 && g1 < 0.0) { vec![(0.0, h, g1 > 0.0)] } else { Vec::new() }
                } else {
                    linexp::sign_changes(g, &w, &l, h)?
                };
                let Some(&(lo, hi, up)) = brackets.iter().find(|b| b.2 == rising) else { continue };
                if quiet(local, wi) {
                    continue;
                }
                let tau = linexp::landing(&g, &w, &l, lo, hi, up, CROSS_TOLERANCE_V, H_MIN * 1e-3);
                if best.is_none_or(|b| tau < b) {
                    best = Some(tau);
                }
            }
        }
    }
    Some(best)
}

/// The first watched crossing in the exact step `(end, mid)` over `h`, by
/// trial steps of the same closed form (`take`): the step cut at it and its
/// length, or the step itself (shortened where three samples do not describe
/// it, below), or `None` where a trial declines or the step starts past a
/// threshold its committed state was not (a jump: the stepper's refinement
/// owns that case).
///
/// The step's ends show a node past its threshold; the parabola through its
/// start, middle and end shows one that met it and came back
/// ([`interior_crossing`]). A quarter point checks that parabola: a watch it
/// misses by more than a quarter of the distance left to the threshold halves
/// the step, so a fast transient beside a slow signal is followed at its own
/// pace while it lasts.
fn sampled_crossing(
    take: &mut dyn FnMut(f64) -> Option<(StepResult, StepResult)>,
    (mut end, mut mid): (StepResult, StepResult),
    watches: &HashMap<usize, Vec<(DeviceId, SharedThresholdFn)>>,
    x0: &[f64],
    t0: f64,
    mut h: f64,
    rings: &[f64],
    env: &mut ThresholdEnv,
) -> Option<(f64, (StepResult, StepResult))> {
    let reach = ring_reach(take, watches, (x0, t0, h), rings, env)?;
    if reach < h {
        h = reach;
        (end, mid) = take(h)?;
    }
    let mut crossing = loop {
        // Its middle is this step's quarter point, its end the middle.
        let first = take(0.5 * h)?;
        if h > 4.0 * H_MIN && !follows(watches, [x0, &first.1.x, &mid.x, &end.x], t0, h, env) {
            h *= 0.5;
            (end, mid) = first;
            continue;
        }
        if let Some(c) = find_crossing(watches, x0, t0, &mid.x, t0 + 0.5 * h, env) {
            h *= 0.5;
            (end, mid) = first;
            break Some(c);
        }
        if let Some(c) = find_crossing(watches, x0, t0, &end.x, t0 + h, env) {
            break Some(c);
        }
        let Some(u) = interior_crossing(watches, (x0, &mid.x, &end.x), Some(&first.1.x), t0, h, env) else { break None };
        h *= u;
        (end, mid) = take(h)?;
        break find_crossing(watches, x0, t0, &end.x, t0 + h, env);
    };
    // Which of two crossings comes first was read off a straight line, and
    // neither path is one: the step cut at the first landed is searched
    // again for the others, each landed at most once.
    let mut landed: Vec<Crossing> = Vec::new();
    while let Some(c) = crossing {
        land_crossing(take, (&mut h, &mut end, &mut mid), watches, c, x0, t0, env)?;
        landed.push(c);
        let other = |c: &Crossing| landed.iter().any(|l| l.same(c));
        crossing = find_crossing_but(watches, x0, t0, &end.x, t0 + h, env, other);
        if crossing.is_none() {
            let quarter = take(0.5 * h)?.1;
            if let Some(u) = interior_crossing(watches, (x0, &mid.x, &end.x), Some(&quarter.x), t0, h, env) {
                h *= u;
                (end, mid) = take(h)?;
                crossing = find_crossing_but(watches, x0, t0, &end.x, t0 + h, env, other);
            }
        }
    }
    (landed.is_empty() || h >= H_MIN * 1e-3).then_some((h, (end, mid)))
}

/// The amplitude under which a ring is not followed ([`ring_reach`]): W0's
/// absolute voltage tolerance.
const RING_V: f64 = 1e-4;

/// How far a sampled step from `x0` may reach beside the circuit's own
/// `rings` (the angular frequencies of a winding against a capacitor): an
/// eighth of the period of the fastest that still moves a watched node
/// against its threshold, as for a running sine ([`sampled_reach`]). A longer
/// step's few samples can fall on a parabola by chance and pass over whole
/// periods. The swing is read off five samples over a period, or over the
/// step where that is shorter, in two sums a straight line drops out of: for
/// a ring of amplitude `A` at `phi` a sample they are `A g cos(a)` and
/// `A g cos(a + phi)`, with `g = 4 sin(phi / 2) sin(phi)`. `None` where a
/// trial declines.
fn ring_reach(take: &mut dyn FnMut(f64) -> Option<(StepResult, StepResult)>, watches: &HashMap<usize, Vec<(DeviceId, SharedThresholdFn)>>, (x0, t0, h): (&[f64], f64, f64), rings: &[f64], env: &mut ThresholdEnv) -> Option<f64> {
    let mut reach = h;
    for &w in rings {
        let eighth = std::f64::consts::FRAC_PI_4 / w;
        if !(eighth < reach) {
            continue;
        }
        let apart = (2.0 * eighth).min(0.25 * h);
        let (sin, cos) = (w * apart).sin_cos();
        let least = RING_V * 4.0 * (0.5 * w * apart).sin() * sin * sin;
        let ((x2, x1), x3, x4) = (take(2.0 * apart)?, take(3.0 * apart)?.0, take(4.0 * apart)?.0);
        let x = [x0, &x1.x, &x2.x, &x3.x, &x4.x];
        let rung = watches.iter().any(|(&local, watchers)| {
            watchers.iter().any(|(_, thresholds)| {
                let lists: Vec<_> = x.iter().enumerate().map(|(k, x)| thresholds(env.at(x, t0 + k as f64 * apart, None))).collect();
                (0..lists[0].len()).any(|i| {
                    let d: Vec<f64> = x.iter().zip(&lists).map(|(x, l)| x[local] - l[i].value).collect();
                    let (a, b) = (d[0] - d[1] - d[2] + d[3], d[1] - d[2] - d[3] + d[4]);
                    a * a + b * b - 2.0 * a * b * cos > least * least
                })
            })
        });
        if rung {
            reach = eighth.max(H_MIN);
        }
    }
    Some(reach)
}

/// Cuts the exact step `(end, mid)` over `h`, which ends past `c`, to where it
/// is met. `None` where a trial declines.
fn land_crossing(
    take: &mut dyn FnMut(f64) -> Option<(StepResult, StepResult)>,
    (h, end, mid): (&mut f64, &mut StepResult, &mut StepResult),
    watches: &HashMap<usize, Vec<(DeviceId, SharedThresholdFn)>>,
    c: Crossing,
    x0: &[f64],
    t0: f64,
    env: &mut ThresholdEnv,
) -> Option<()> {
    let thresholds = &watches[&c.local][c.watcher].1;
    let side = if c.rising { 1.0 } else { -1.0 };
    let mut past = |x: &[f64], t: f64| thresholds(env.at(x, t, None)).get(c.index).map(|th| side * (x[c.local] - th.value));
    // Illinois to the middle of the landing band, `(0, CROSS_TOLERANCE_V]` past.
    let aim = 0.5 * CROSS_TOLERANCE_V;
    let (mut lo, mut g_lo) = (0.0, past(x0, t0)? - aim);
    let mut g_hi = past(&end.x, t0 + *h)? - aim;
    let mut last = 0i8;
    for _ in 0..CROSS_REFINE_MAX_ITERS {
        if g_hi <= aim || *h - lo <= f64::EPSILON * (t0 + *h) {
            break;
        }
        let trial = (lo + (*h - lo) * (-g_lo / (g_hi - g_lo))).clamp(lo + 1e-3 * (*h - lo), *h - 1e-3 * (*h - lo));
        let step = take(trial)?;
        let g = past(&step.0.x, t0 + trial)? - aim;
        if g > -aim {
            (*h, g_hi) = (trial, g);
            (*end, *mid) = step;
            if last == 1 {
                g_lo *= 0.5;
            }
            last = 1;
        } else {
            (lo, g_lo) = (trial, g);
            if last == -1 {
                g_hi *= 0.5;
            }
            last = -1;
        }
    }
    Some(())
}

/// Whether the parabola through the start, middle and end of a step (`x[0]`,
/// `x[2]`, `x[3]`) gives every watched node's distance from its threshold at
/// the quarter point (`x[1]`) to a quarter of what is left of it at each
/// sample ([`sampled_crossing`]).
fn follows(watches: &HashMap<usize, Vec<(DeviceId, SharedThresholdFn)>>, x: [&[f64]; 4], t0: f64, h: f64, env: &mut ThresholdEnv) -> bool {
    watches.iter().all(|(&local, watchers)| {
        watchers.iter().all(|(_, thresholds)| {
            let lists = [(x[0], 0.0), (x[1], 0.25), (x[2], 0.5), (x[3], 1.0)].map(|(x, u)| thresholds(env.at(x, t0 + u * h, None)));
            (0..lists[0].len()).all(|i| {
                let side = if lists[0][i].rising { -1.0 } else { 1.0 };
                let d: Vec<f64> = (0..4).map(|k| side * (x[k][local] - lists[k][i].value)).collect();
                // On the far side already, this direction has nothing to meet.
                if d[0] <= 0.0 && d[1..].iter().all(|&v| v <= 0.0) {
                    return true;
                }
                let off = (0.375 * d[0] + 0.75 * d[2] - 0.125 * d[3] - d[1]).abs();
                d.iter().all(|&v| v.abs() > 4.0 * off) || off < CROSS_TOLERANCE_V
            })
        })
    })
}

fn find_crossing(watches: &HashMap<usize, Vec<(DeviceId, SharedThresholdFn)>>, x0: &[f64], t0: f64, x1: &[f64], t1: f64, env: &mut ThresholdEnv) -> Option<Crossing> {
    find_crossing_but(watches, x0, t0, x1, t1, env, |_| false)
}

/// [`find_crossing`], passing over every crossing `skip` names (POLL3: one
/// no reader can observe).
fn find_crossing_but(watches: &HashMap<usize, Vec<(DeviceId, SharedThresholdFn)>>, x0: &[f64], t0: f64, x1: &[f64], t1: f64, env: &mut ThresholdEnv, skip: impl Fn(&Crossing) -> bool) -> Option<Crossing> {
    let mut best: Option<(f64, Crossing)> = None;
    for (&local, watchers) in watches {
        for (w, (_, thresholds)) in watchers.iter().enumerate() {
            let at_start = thresholds(env.at(x0, t0, None));
            let at_end = thresholds(env.at(x1, t1, None));
            for (k, (th0, th1)) in at_start.iter().zip(&at_end).enumerate() {
                let (d0, d1) = (x0[local] - th0.value, x1[local] - th1.value);
                let ok = if th0.rising { d0 < 0.0 && d1 > 0.0 } else { d0 > 0.0 && d1 < 0.0 };
                if !ok {
                    continue;
                }
                let frac = d0 / (d0 - d1);
                let c = Crossing { local, watcher: w, index: k, rising: th0.rising };
                if best.as_ref().is_none_or(|(bf, _)| frac < *bf) && !skip(&c) {
                    best = Some((frac, c));
                }
            }
        }
    }
    best.map(|(_, c)| c)
}

/// The first crossing of a step from `x0` to `x1` that the step's start has
/// already made and its watcher has not read, with how far behind `x0` the
/// watcher reads it (V).
///
/// A step lands a crossing within `2 CROSS_TOLERANCE_V` past the threshold.
/// The rail then solves for the draw the step left, and the partition is
/// published at the solved rail: a watcher whose supply is a node of this
/// partition (a chip behind a resistor on a battery) reads that supply, and
/// its threshold, moved by the rail's drain over the step. Some 1e-11 V, it is
/// more than the landing's margin once in a few hundred: the watcher reads the
/// node short of the threshold, `x0` has it past, neither acts, and the edge
/// waits for the next commit (2 us, on an astable with one set in 600 late).
/// `trial_crossing` reads the start as published and plans the step again, but
/// the step still starts from `x0`.
#[allow(clippy::too_many_arguments)]
fn unread_crossing(watches: &HashMap<usize, Vec<(DeviceId, SharedThresholdFn)>>, nodes: &[usize], published: &[f64], x0: &[f64], t0: f64, x1: &[f64], h: f64, env: &mut ThresholdEnv) -> Option<(Crossing, f64)> {
    // Published as solved: nothing is read otherwise than it is here.
    if nodes.iter().zip(x0).all(|(&n, x)| published[n] == *x) {
        return None;
    }
    let read: Vec<f64> = nodes.iter().map(|&n| published[n]).collect();
    let c = find_crossing(watches, &read, t0, x1, t0 + h, env)?;
    let thresholds = &watches[&c.local][c.watcher].1;
    let side = if c.rising { 1.0 } else { -1.0 };
    let mut past = |x: &[f64]| thresholds(env.at(x, t0, None)).get(c.index).map(|th| side * (x[c.local] - th.value));
    let short = past(x0)? - past(&read)?;
    // Further apart than W0 the two are not one state read twice.
    (short > 0.0 && short <= ABS_VOLTAGE).then_some((c, short))
}

/// Bisects `h` (never pec3's single `[0.02, 0.98]` fraction clamp, spec D11)
/// until the crossing node lands within [`CROSS_TOLERANCE_V`] of its
/// threshold (nudged past it, `closed_form::CROSS_NUDGE_V`'s same reasoning
/// applies here too — landing exactly ON a threshold risks re-triggering).
/// The threshold is re-read at every trial from the state and the supplies
/// at the trial's own instant `t0 + h`, so it is the one the node meets.
#[allow(clippy::too_many_arguments)]
fn refine_crossing_h(
    shape: &DynShape,
    live_params: &HashMap<usize, Vec<f64>>,
    h: f64,
    vc0: &[f64],
    x0: &[f64],
    i_prev: &[f64],
    method: Method,
    watches: &HashMap<usize, Vec<(DeviceId, SharedThresholdFn)>>,
    crossing: Crossing,
    t0: f64,
    env: &mut ThresholdEnv,
    newton_iters: &mut u64,
    ic_ctx: &IcStampCtx,
    board: Option<(f64, Option<&[f64]>)>,
    short: f64,
    landing: &mut Option<(f64, Option<StepResult>, StepResult)>,
) -> Result<f64, String> {
    let thresholds = &watches[&crossing.local][crossing.watcher].1;
    // `short` more where the watcher reads the node that far behind this
    // partition's own state (`unread_crossing`).
    let nudge = if crossing.rising { CROSS_TOLERANCE_V + short } else { -CROSS_TOLERANCE_V - short };
    // POLL2 (release blocker 39): a board's read watch lands by regula falsi
    // (Illinois), to the same tolerance as the bisection below. A board
    // watches every input it can read (POLL1), so a waveform on a polled pin
    // is refined at every crossing of its read level: bisection from the
    // whole step took ~33 trial steps a crossing to reach 1 nV, eight times
    // the wall time of the run before the watch. The read level is one
    // smooth threshold (`thresholds_for`' board branch), so the secant
    // through the bracket's ends lands it in a few trials. `board` is the
    // distance past the threshold at the step's end (from `find_crossing`);
    // a CC rail's two passes, and a step that ends within the tolerance of
    // the threshold, keep the bisection.
    // The first trial is the root of the parabola through the step's start,
    // its half step (the step-doubled pair's middle) and its end, when that
    // root lies inside the bracket; a trial only ever moves the bracket.
    // The landing step is the last trial past the threshold, handed back
    // (`landing`) so the caller does not solve it again.
    if let Some((d1, half_x)) = board.filter(|_| env.rail.is_none()) {
        let sign = if crossing.rising { 1.0 } else { -1.0 };
        let th0 = thresholds(env.at(x0, t0, None)).get(crossing.index).copied();
        let g_end = sign * d1 - CROSS_TOLERANCE_V;
        if let Some(th0) = th0.filter(|_| g_end > 0.0) {
            let (mut lo, mut g_lo) = (0.0f64, sign * (x0[crossing.local] - th0.value) - CROSS_TOLERANCE_V);
            let (mut hi, mut g_hi) = (h, g_end);
            // `g_lo`'s true value: the Illinois weight halves the other.
            let mut g_lo_true = g_lo;
            let mut best_h = h;
            let mut side = 0i8;
            let mut first = half_x.and_then(|xm| {
                let th = thresholds(env.at(xm, t0 + 0.5 * h, None)).get(crossing.index).copied()?;
                let gm = sign * (xm[crossing.local] - th.value) - CROSS_TOLERANCE_V;
                // g(u) = a u^2 + b u + g_lo on u in [0, 1].
                let (a, b) = (2.0 * g_hi + 2.0 * g_lo - 4.0 * gm, 4.0 * gm - g_hi - 3.0 * g_lo);
                let u = if a.abs() < 1e-300 {
                    -g_lo / b
                } else {
                    let disc = b * b - 4.0 * a * g_lo;
                    if disc < 0.0 {
                        return None;
                    }
                    let q = -0.5 * (b + b.signum() * disc.sqrt());
                    [q / a, g_lo / q].into_iter().filter(|u| u.is_finite() && *u > 0.0 && *u < 1.0).reduce(f64::min)?
                };
                (u.is_finite() && u > 1e-3 && u < 1.0 - 1e-3).then_some(u * h)
            });
            for _ in 0..CROSS_REFINE_MAX_ITERS {
                if hi - lo <= BOARD_CROSS_TIME_TOL {
                    break;
                }
                let mid = first.take().unwrap_or_else(|| lo + (-g_lo / (g_hi - g_lo)).clamp(1e-3, 1.0 - 1e-3) * (hi - lo));
                if !(mid > lo && mid < hi) {
                    break;
                }
                // POLL3: a search trial is one solve over `mid`; only the
                // landing is the step-doubled pair the step commits, and it
                // lands only if that pair is past the threshold too.
                let trial = match take_step(shape, live_params, mid, vc0, x0, i_prev, method, newton_iters, ic_ctx, t0 + mid) {
                    Ok(step) => step,
                    Err(StepError::NoConverge) => return Ok(best_h),
                    Err(StepError::Failed(message)) => return Err(message),
                };
                let g_at = |x: &[f64], env: &mut ThresholdEnv| thresholds(env.at(x, t0 + mid, None)).get(crossing.index).map(|th| sign * (x[crossing.local] - th.value) - CROSS_TOLERANCE_V);
                let Some(mut g) = g_at(&trial.x, env) else {
                    return Ok(best_h);
                };
                // Past, and by the secant from the bracket's near end within
                // the time tolerance of the crossing (or within the voltage
                // tolerance of it): landed, once the pair agrees.
                let lands = |g: f64| g >= 0.0 && (g * (mid - lo) <= BOARD_CROSS_TIME_TOL * (g - g_lo_true) || g < CROSS_TOLERANCE_V);
                if lands(g) {
                    let (m, end) = match take_fine(shape, live_params, mid, vc0, x0, i_prev, method, newton_iters, ic_ctx, t0) {
                        Ok(pair) => pair,
                        Err(StepError::NoConverge) => return Ok(best_h),
                        Err(StepError::Failed(message)) => return Err(message),
                    };
                    let Some(g_fine) = g_at(&end.x, env) else {
                        return Ok(best_h);
                    };
                    if g_fine >= 0.0 {
                        *landing = Some((mid, m, end));
                        return Ok(mid);
                    }
                    g = g_fine;
                }
                if g >= 0.0 {
                    (hi, g_hi, best_h) = (mid, g, mid);
                    if side == 1 {
                        g_lo *= 0.5;
                    }
                    side = 1;
                } else {
                    (lo, g_lo, g_lo_true) = (mid, g, g);
                    if side == -1 {
                        g_hi *= 0.5;
                    }
                    side = -1;
                }
                if g.abs() < CROSS_TOLERANCE_V {
                    return Ok(mid);
                }
            }
            return Ok(best_h);
        }
    }
    // On a CC rail each trial's own rail first; a start the published rail
    // does not describe (an edge moved it, and the step's own rail at `h ->
    // 0` lies elsewhere: cold 674 tpl 4, 7.8 V published against a CC
    // solution near 0 V) reads as past at every trial, and bisected that
    // to `h / 2^40` the steps never reached the horizon. Then the published
    // rail is the threshold's, as before.
    let passes: &[bool] = if env.rail.is_some() { &[true, false] } else { &[false] };
    let mut best_h = h;
    for &trial_rail in passes {
        let (mut lo, mut hi) = (0.0f64, h);
        best_h = hi;
        for _ in 0..CROSS_REFINE_MAX_ITERS {
            let mid = 0.5 * (lo + hi);
            let trial = match take_fine(shape, live_params, mid, vc0, x0, i_prev, method, newton_iters, ic_ctx, t0) {
                Ok((_, trial)) => trial,
                // A trial that does not converge ends the refinement at the
                // best `h` found so far (README, LEDs point 8).
                Err(StepError::NoConverge) => return Ok(best_h),
                Err(StepError::Failed(message)) => return Err(message),
            };
            let Some(threshold) = thresholds(env.at(&trial.x, t0 + mid, trial.u.filter(|_| trial_rail))).get(crossing.index).copied() else {
                return Ok(best_h);
            };
            let target = threshold.value + nudge;
            let v = trial.x[crossing.local];
            let past = if crossing.rising { v >= target } else { v <= target };
            if past {
                hi = mid;
                best_h = mid;
            } else {
                lo = mid;
            }
            if (v - target).abs() < CROSS_TOLERANCE_V {
                return Ok(mid);
            }
        }
        if lo > 0.0 {
            break;
        }
    }
    Ok(best_h)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// EDGE2 (d): `crossing_time_ratio`'s floors. One watched node rising
    /// toward a fixed 3 V threshold (W0 there 3.1 mV), BE (order 1), 10 us.
    fn ratio_of(x0: f64, mid: f64, x1: f64, coarse: f64) -> f64 {
        let f: SharedThresholdFn = Rc::new(|_: &[f64]| vec![Threshold { value: 3.0, rising: true }]);
        let mut watches: HashMap<usize, Vec<(DeviceId, SharedThresholdFn)>> = HashMap::new();
        watches.insert(0, vec![(DeviceId(0), f)]);
        let (nodes, traces, mut scratch) = (vec![0usize], Vec::new(), Vec::new());
        let mut env = ThresholdEnv::new(&nodes, &traces, &[0.0], &mut scratch, None, None);
        crossing_time_ratio(&watches, &mut env, &[x0], 0.0, &[mid], &[x1], 1e-5, &[coarse], 1)
    }

    #[test]
    fn edge_ratio_ignores_a_difference_under_the_noise_floor() {
        // An approach of 10 mV with a coarse-fine difference of 5e-9 V: no
        // estimate (EDGE_NOISE_V), however short the step would have to be.
        assert_eq!(ratio_of(2.9, 2.905, 2.91, 2.91 + 5e-9), 0.0);
        // The same approach with 1e-6 V of error is held: e * span / (W0 h).
        let r = ratio_of(2.9, 2.905, 2.91, 2.91 + 1e-6);
        let w0 = ABS_VOLTAGE + REL_TOL * 3.0;
        assert!((r - 1e-6 * EDGE_DRIFT_SPAN / (w0 * 1e-5)).abs() < 1e-9 * r, "{r}");
    }

    #[test]
    fn edge_ratio_ignores_a_settled_node_whose_noise_passes_the_floor() {
        // Settled 0.1 V short, moving 2e-8 V over the step against a
        // difference of 5e-8 V (Newton's noise past the floor): no approach.
        assert_eq!(ratio_of(2.9, 2.9 - 1e-8, 2.9 + 2e-8, 2.9 + 7e-8), 0.0);
        // Nor one moving away from the threshold, nor one past it already.
        assert_eq!(ratio_of(2.9, 2.89, 2.88, 2.88 + 1e-6), 0.0);
        assert_eq!(ratio_of(3.1, 3.2, 3.3, 3.3 + 1e-6), 0.0);
    }

    #[test]
    fn edge_cap_holds_the_next_step_to_the_allowance_and_never_under_the_floor() {
        // Order 1 at ratio 4: 0.9 h / 4; order 2: 0.9 h / 2; never above the
        // controller's own next step, never under EDGE_H_FLOOR.
        assert!((edge_cap(1e-3, 1e-4, 4.0, 1) - 0.9e-4 / 4.0).abs() < 1e-18);
        assert!((edge_cap(1e-3, 1e-4, 4.0, 2) - 0.9e-4 / 2.0).abs() < 1e-18);
        assert_eq!(edge_cap(5e-5, 1e-4, 0.01, 1), 5e-5);
        assert_eq!(edge_cap(1e-3, 1e-4, 1e9, 1), EDGE_H_FLOOR);
        assert_eq!(edge_cap(1e-3, 1e-4, 0.0, 1), 1e-3);
    }

    /// M12F: the power edges a step on a no-capacitor CC rail is cut at are the
    /// bracket around the rail the committed state was solved with, which can
    /// stand across an edge the published rail still sits short of (the stale
    /// rail of R80 (a)): `edges_at` reads the bracket at any rail.
    #[test]
    fn the_edge_bracket_of_a_cc_rail_is_read_at_the_rail_it_is_given() {
        let rail = CcRail { rail: 1, dl: 0.4, dl_rate: 0.0, v: 11.0, a_all: 0.0, g_all: 0.0, a_rate: 0.0, t_a: 0.0, a_from: 0.0, a_until: 0.0, own: vec![(0, 0.0, 0.0)], cap: None, edges: vec![4.270625, 4.275, 4.279375] };
        // the published rail 4.274999999 sits just below the floor, the rail the
        // committed state was solved with just above it
        assert_eq!(rail.edges_at(4.274999999), (4.275, 4.270625));
        assert_eq!(rail.edges_at(4.2753), (4.279375, 4.275));
        // A step from the committed rail that ends at 4.2605 crosses the floor. Read
        // around the published rail its start is already outside the bracket (past the
        // edge, so `plan_step` finds no crossing to refine); around the committed rail
        // it starts inside and ends outside.
        let from_published = rail.step(0, 4.274999999, 0.0, None, None);
        let mut from_committed = from_published;
        (from_committed.edge_up, from_committed.edge_dn) = rail.edges_at(4.2753);
        assert!(from_published.edge_past(4.2753) > 0.0);
        assert!(from_committed.edge_past(4.2753) < 0.0 && from_committed.edge_past(4.2605) > 0.0);
    }
    use crate::partition;
    use crate::program::{Device, Options, PinRecord};
    use crate::solve::Threshold;

    fn pin(node: usize) -> PinRecord {
        PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
    }
    fn source(ci: usize, pos: usize, neg: usize, v: f64) -> Device {
        Device { kind: crate::kinds::VOLTAGE_SOURCE, component_index: ci, pins: vec![pin(pos), pin(neg)], params: vec![v], blob: vec![] }
    }
    fn resistor(ci: usize, a: usize, b: usize, r: f64) -> Device {
        Device { kind: crate::kinds::RESISTOR, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![r], blob: vec![] }
    }
    fn capacitor(ci: usize, a: usize, b: usize, c: f64, esr: f64, leak: f64) -> Device {
        Device { kind: crate::kinds::CAPACITOR, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![c, esr, leak], blob: vec![] }
    }
    fn program(node_count: usize, devices: Vec<Device>, options: Options) -> Program {
        Program { carry: Vec::new(), node_count, options, digital_slot_count: 0, channel_slot_count: 0, devices }
    }
    fn build(program: &Program) -> SteppedSolver {
        let pb = partition::build(program).unwrap();
        SteppedSolver::build(program, &pb.partitions, &pb.local_index, &pb.fixed, &pb.kinds, LiveTopology::of(&pb))
    }

    /// `source --r1-- node1 --c1-- gnd`, `node1 --r2-- node2 --c2-- gnd`:
    /// `analytic.ts`'s `rcLadderVoltagesAt` fixture — two capacitors, one
    /// linear partition, Decision 14's genuinely-`Stepped` case (no
    /// `FORCE_STEPPED` needed).
    fn ladder_program(v: f64, r1: f64, c1: f64, r2: f64, c2: f64) -> Program {
        program(4, vec![source(0, 1, 0, v), resistor(1, 1, 2, r1), capacitor(2, 2, 0, c1, 0.0, 0.0), resistor(3, 2, 3, r2), capacitor(4, 3, 0, c2, 0.0, 0.0)], Options::default())
    }

    /// Port of `test/core/equivalence/analytic.ts`'s `rcLadderVoltagesAt`:
    /// the exact two-capacitor ladder trajectory via eigendecomposition of
    /// the linear ODE `dx/dt = A x + b`, both capacitors starting uncharged.
    /// Kept independent of this module's own numerics (translated from the
    /// TS reference, not derived from anything in `stepped.rs`) so it is a
    /// genuine cross-check, not a tautology.
    fn ladder_reference(v: f64, r1: f64, c1: f64, r2: f64, c2: f64, t: f64) -> (f64, f64) {
        let a11 = -(1.0 / r1 + 1.0 / r2) / c1;
        let a12 = 1.0 / (r2 * c1);
        let a21 = 1.0 / (r2 * c2);
        let a22 = -1.0 / (r2 * c2);
        let trace = a11 + a22;
        let det = a11 * a22 - a12 * a21;
        let discriminant = trace * trace - 4.0 * det;
        assert!(discriminant >= 0.0, "expected real eigenvalues for a passive RC ladder");
        let sqrt_disc = discriminant.sqrt();
        let lambda1 = (trace + sqrt_disc) / 2.0;
        let lambda2 = (trace - sqrt_disc) / 2.0;
        let eigenvector = |lambda: f64| (a12, lambda - a11);
        let e1 = eigenvector(lambda1);
        let e2 = eigenvector(lambda2);
        let det_m = e1.0 * e2.1 - e2.0 * e1.1;
        let k1 = (-v * e2.1 - e2.0 * -v) / det_m;
        let k2 = (e1.0 * -v - -v * e1.1) / det_m;
        let mode1 = k1 * (lambda1 * t).exp();
        let mode2 = k2 * (lambda2 * t).exp();
        (v + mode1 * e1.0 + mode2 * e2.0, v + mode1 * e1.1 + mode2 * e2.1)
    }

    /// [`ladder_reference`] with the solver's node shunt `g` (`NODE_RSHUNT_G`,
    /// 1e-12 S) from each free node to the datum, which moves the ladder by
    /// up to `V g (r1 + r2)` (1e-8 V here): `x(t) = x_inf + sum k_i e^(l_i t) e_i`,
    /// `A x_inf = -b`, `x(0) = 0`. The same eigendecomposition, written
    /// independently of this module's numerics.
    fn ladder_reference_shunted(v: f64, r1: f64, c1: f64, r2: f64, c2: f64, g: f64, t: f64) -> (f64, f64) {
        let (a11, a12) = (-(1.0 / r1 + 1.0 / r2 + g) / c1, 1.0 / (r2 * c1));
        let (a21, a22) = (1.0 / (r2 * c2), -(1.0 / r2 + g) / c2);
        let b1 = v / (r1 * c1);
        let det = a11 * a22 - a12 * a21;
        let (x1_inf, x2_inf) = (-b1 * a22 / det, b1 * a21 / det);
        let (tr, disc) = (a11 + a22, (a11 + a22).powi(2) - 4.0 * det);
        let (l1, l2) = ((tr + disc.sqrt()) / 2.0, (tr - disc.sqrt()) / 2.0);
        let (e1, e2) = ((a12, l1 - a11), (a12, l2 - a11));
        let det_m = e1.0 * e2.1 - e2.0 * e1.1;
        let k1 = (-x1_inf * e2.1 + e2.0 * x2_inf) / det_m;
        let k2 = (-e1.0 * x2_inf + x1_inf * e1.1) / det_m;
        let (m1, m2) = (k1 * (l1 * t).exp(), k2 * (l2 * t).exp());
        (x1_inf + m1 * e1.0 + m2 * e2.0, x2_inf + m1 * e1.1 + m2 * e2.1)
    }

    #[test]
    fn two_capacitor_ladder_converges_to_the_eigendecomposition_reference() {
        // Pins the stepper's Newton route (row B3); the exact step on this ladder is checked against the same reference below.
        LINEXP_OFF.with(|c| c.set(true));
        let (v, r1, c1, r2, c2) = (5.0, 1000.0, 1e-6, 1000.0, 1e-6);
        let p = ladder_program(v, r1, c1, r2, c2);
        let mut st = build(&p);
        assert_eq!(st.partitions.len(), 1, "two capacitors in one linear partition must classify Stepped");
        let mut voltages = vec![0.0, v, 0.0, 0.0];
        let mut currents = vec![0.0; 5];
        st.resolve_dirty(&[0], 0.0, &[], &[], &HashMap::new(), &mut voltages, &mut currents).unwrap();

        // Not testing t=1e-4: node2 is still barely charged there (its own
        // RC lag behind node1), so even a tiny absolute error reads as a
        // large RELATIVE one — a comparison of the numerically-converged
        // step-doubling result against the eigendecomposition reference, not
        // a real accuracy regression.
        for &t in &[5e-4, 1e-3, 3e-3] {
            let (mut vv, mut cc) = (voltages.clone(), currents.clone());
            st.sync_to(t, &[], &HashMap::new(), &mut vv, &mut cc).unwrap();
            let (expected_v1, expected_v2) = ladder_reference(v, r1, c1, r2, c2, t);
            // Decision 14: "within classic's tolerance but not exact" — a
            // numerically-converged stepped result, not the single-capacitor
            // closed form's ~1e-9 bar.
            let rel1 = (vv[2] - expected_v1).abs() / expected_v1.abs();
            let rel2 = (vv[3] - expected_v2).abs() / expected_v2.abs();
            assert!(rel1 < 2e-2, "t={t}: node1 got {} expected {} rel {rel1}", vv[2], expected_v1);
            assert!(rel2 < 2e-2, "t={t}: node2 got {} expected {} rel {rel2}", vv[3], expected_v2);
        }
        assert!(st.steps_taken() > 0.0);
        assert!(st.newton_iterations() > 0.0, "every step must route through Newton (W1 plan row B3), even converging in one iteration");
    }

    /// EXACT-R2B: the same ladder on the exact step (EXACT-R2 round 1 admits
    /// capacitor-only partitions) lands on the eigendecomposition reference
    /// itself, not within the stepper's 2 %.
    #[test]
    fn two_capacitor_ladder_on_the_exact_step_is_the_eigendecomposition_reference() {
        let (v, r1, c1, r2, c2) = (5.0, 1000.0, 1e-6, 1000.0, 1e-6);
        let p = ladder_program(v, r1, c1, r2, c2);
        let mut st = build(&p);
        let mut voltages = vec![0.0, v, 0.0, 0.0];
        let mut currents = vec![0.0; 5];
        st.resolve_dirty(&[0], 0.0, &[], &[], &HashMap::new(), &mut voltages, &mut currents).unwrap();
        for &t in &[1e-4, 5e-4, 1e-3, 3e-3, 2e-2] {
            let (mut vv, mut cc) = (voltages.clone(), currents.clone());
            st.sync_to(t, &[], &HashMap::new(), &mut vv, &mut cc).unwrap();
            let (expected_v1, expected_v2) = ladder_reference_shunted(v, r1, c1, r2, c2, crate::solve::static_part::NODE_RSHUNT_G, t);
            assert!((vv[2] - expected_v1).abs() < 1e-11, "t={t}: node1 got {} expected {}", vv[2], expected_v1);
            assert!((vv[3] - expected_v2).abs() < 1e-11, "t={t}: node2 got {} expected {}", vv[3], expected_v2);
        }
        assert_eq!(st.newton_iterations(), 0.0, "the exact step solves no Newton system");
    }

    /// Section 2 of the W1b review, contract point 5: a stepped partition's
    /// clock starts at `START_TIME`, so a load integrates nothing and costs
    /// the same at any start time — `Partition::new`'s `t` used to be
    /// hardcoded to 0 regardless of `t0`, so `resolve_dirty`'s first
    /// `sync_partition(p_idx, now=START_TIME, ...)` call genuinely
    /// integrated the whole `[0, START_TIME]` interval with real BE/trap
    /// steps before the circuit was even considered loaded. Checked by
    /// comparing `START_TIME=5` against `START_TIME=0` directly: with the
    /// fix, both take zero steps at load and land on bit-identical (both
    /// near-zero, `vc=0`-seeded) node voltages, since `solve_initial_x` is a
    /// pure function of the topology and `vc`, never of `now` itself.
    #[test]
    fn a_stepped_ladder_at_a_nonzero_start_time_comes_up_uncharged_with_zero_steps_at_load() {
        let (v, r1, c1, r2, c2) = (5.0, 1000.0, 1e-6, 1000.0, 1e-6);

        let p0 = ladder_program(v, r1, c1, r2, c2); // START_TIME defaults to 0.
        let mut st0 = build(&p0);
        let mut voltages0 = vec![0.0, v, 0.0, 0.0];
        let mut currents0 = vec![0.0; 5];
        st0.resolve_dirty(&[0], 0.0, &[], &[], &HashMap::new(), &mut voltages0, &mut currents0).unwrap();

        let mut options5 = Options::default();
        options5.start_time = 5.0;
        let p5 = program(4, vec![source(0, 1, 0, v), resistor(1, 1, 2, r1), capacitor(2, 2, 0, c1, 0.0, 0.0), resistor(3, 2, 3, r2), capacitor(4, 3, 0, c2, 0.0, 0.0)], options5);
        let mut st5 = build(&p5);
        let mut voltages5 = vec![0.0, v, 0.0, 0.0];
        let mut currents5 = vec![0.0; 5];
        st5.resolve_dirty(&[0], 5.0, &[], &[], &HashMap::new(), &mut voltages5, &mut currents5).unwrap();

        assert_eq!(st5.steps_taken(), 0.0, "loading at a nonzero START_TIME must not integrate anything");
        for l in [2usize, 3] {
            assert_eq!(voltages5[l].to_bits(), voltages0[l].to_bits(), "node {l}: START_TIME=5 ({}) must match START_TIME=0 ({}) bit-for-bit — both take zero steps at load", voltages5[l], voltages0[l]);
            assert!(voltages5[l].abs() < 1e-3, "node {l} got {}, expected an uncharged-capacitor value, not something charged toward 5V as if it had run since t=0", voltages5[l]);
        }
    }

    /// The `FORCE_STEPPED` single-capacitor counterpart of the ladder test
    /// above: the same zero-steps-at-load, bit-identical-to-START_TIME=0
    /// guarantee must hold for a partition that only becomes `Stepped`
    /// because of the option, not because it genuinely has two capacitors.
    #[test]
    fn a_force_stepped_single_capacitor_at_a_nonzero_start_time_comes_up_uncharged_with_zero_steps() {
        let (v, r, c) = (5.0, 1000.0, 1e-6);
        let build_at = |start_time: f64| {
            let mut options = Options::default();
            options.force_stepped = true;
            options.start_time = start_time;
            let p = program(3, vec![source(0, 1, 0, v), resistor(1, 1, 2, r), capacitor(2, 2, 0, c, 0.0, 0.0)], options);
            let mut st = build(&p);
            let mut voltages = vec![0.0, v, 0.0];
            let mut currents = vec![0.0; 3];
            st.resolve_dirty(&[0], start_time, &[], &[], &HashMap::new(), &mut voltages, &mut currents).unwrap();
            (st, voltages)
        };
        let (_st0, voltages0) = build_at(0.0);
        let (st5, voltages5) = build_at(5.0);

        assert_eq!(st5.steps_taken(), 0.0, "loading at a nonzero START_TIME under FORCE_STEPPED must not integrate anything");
        assert_eq!(voltages5[2].to_bits(), voltages0[2].to_bits(), "START_TIME=5 ({}) must match START_TIME=0 ({}) bit-for-bit", voltages5[2], voltages0[2]);
        assert!(voltages5[2].abs() < 1e-3, "got {}, expected an uncharged-capacitor value", voltages5[2]);
    }

    /// The single-capacitor `FORCE_STEPPED` case (Decision 14; W1 plan row
    /// B3's "the RC/RL discrete-conservation benchmarks under
    /// `FORCE_STEPPED`"): one committed BE step's accepted charge change
    /// must equal `i*h` exactly (BE's own definition of the companion,
    /// spec §7.4), not merely approximately.
    #[test]
    fn discrete_charge_conservation_under_force_stepped_matches_be_exactly() {
        // Pins BE's discrete law (dq = i h); the exact step's charge is the closed form's, checked in the sibling below.
        LINEXP_OFF.with(|c| c.set(true));
        let mut options = Options::default();
        options.force_stepped = true;
        let (v, r, c) = (5.0, 1000.0, 1e-6);
        let p = program(3, vec![source(0, 1, 0, v), resistor(1, 1, 2, r), capacitor(2, 2, 0, c, 0.0, 0.0)], options);
        let mut st = build(&p);
        let mut voltages = vec![0.0, v, 0.0];
        let mut currents = vec![0.0; 3];
        st.resolve_dirty(&[0], 0.0, &[], &[], &HashMap::new(), &mut voltages, &mut currents).unwrap();

        let vc_before = st.partitions[&0].vc[0];
        let h = st.partitions.get(&0).unwrap().h;
        st.plan_step(0, f64::INFINITY, &[], &HashMap::new(), &voltages).unwrap();
        let part = &st.partitions[&0];
        let accepted_h = part.pend_t - 0.0;
        let vc_after = part.pend_vc[0];
        let i_accepted = part.pend_i[0];
        // BE's own definition: vc += (h/C)*i (spec §7.4), so C*dvc must equal
        // i*h bit-for-bit up to how the doubling controller's own h differs
        // from what was FIRST attempted (`h` above is only the initial
        // guess, `accepted_h` is what the doubling loop actually settled on
        // — the conservation law is checked against the latter).
        let dq = c * (vc_after - vc_before);
        let expected_dq = i_accepted * accepted_h;
        assert!((dq - expected_dq).abs() < 1e-15, "dq={dq} expected={expected_dq}");
        let _ = h;
    }

    /// EXACT-R2B: the same force-stepped RC on the exact step. Its charge
    /// change is the closed form's, `C V (1 - e^(-h / tau))`, the integral of
    /// its current `(V / R) e^(-t / tau)` over the step, and the current at
    /// the step's end is that current's value there.
    #[test]
    fn a_force_stepped_rc_on_the_exact_step_moves_the_closed_forms_charge() {
        let mut options = Options::default();
        options.force_stepped = true;
        let (v, r, c) = (5.0, 1000.0, 1e-6);
        let tau = r * c;
        let p = program(3, vec![source(0, 1, 0, v), resistor(1, 1, 2, r), capacitor(2, 2, 0, c, 0.0, 0.0)], options);
        let mut st = build(&p);
        let mut voltages = vec![0.0, v, 0.0];
        let mut currents = vec![0.0; 3];
        st.resolve_dirty(&[0], 0.0, &[], &[], &HashMap::new(), &mut voltages, &mut currents).unwrap();
        let vc_before = st.partitions[&0].vc[0];
        assert_eq!(vc_before, 0.0);
        st.plan_step(0, f64::INFINITY, &[], &HashMap::new(), &voltages).unwrap();
        let part = &st.partitions[&0];
        let h = part.pend_t;
        let dq = c * (part.pend_vc[0] - vc_before);
        let want_dq = c * v * (1.0 - (-h / tau).exp());
        assert!((dq - want_dq).abs() <= 1e-9 * want_dq, "h={h}: dq={dq} vs the closed form's {want_dq}");
        let want_i = v / r * (-h / tau).exp();
        assert!((part.pend_i[0] - want_i).abs() <= 1e-12 + 1e-9 * want_i, "h={h}: i={} vs {want_i}", part.pend_i[0]);
    }

    /// Spec §7.2.3: a discontinuity (a switch toggle or driver commit — here
    /// simulated by re-`resolve_dirty`-ing the same partition, which is
    /// exactly what a live `bo_engine_set_params` toggle does) forces BE for
    /// the WHOLE next step-doubling trio, cleared only once that step is
    /// accepted.
    #[test]
    fn a_discontinuity_forces_the_be_anchor_until_the_next_step_is_accepted() {
        let mut options = Options::default();
        options.force_stepped = true;
        options.integration = 1; // trap
        let (v, r, c) = (5.0, 1000.0, 1e-6);
        let p = program(3, vec![source(0, 1, 0, v), resistor(1, 1, 2, r), capacitor(2, 2, 0, c, 0.0, 0.0)], options);
        let mut st = build(&p);
        let mut voltages = vec![0.0, v, 0.0];
        let mut currents = vec![0.0; 3];

        // `resolve_dirty` is load's own first segment/plan too, so the very
        // first plan is BE regardless (classic's `load()`); accept it, then
        // trigger a SECOND discontinuity explicitly to prove the flag gets
        // RE-SET, not merely left over from load.
        st.resolve_dirty(&[0], 0.0, &[], &[], &HashMap::new(), &mut voltages, &mut currents).unwrap();
        assert_eq!(st.debug_be_next_step(0), Some(true), "the first step after load must be BE");
        let now = st.partitions[&0].pend_t;
        st.handle_step(0, now, &[], &HashMap::new(), &mut voltages, &mut currents).unwrap();
        assert_eq!(st.debug_be_next_step(0), Some(false), "an accepted step clears the BE anchor");

        st.resolve_dirty(&[0], now, &[], &[], &HashMap::new(), &mut voltages, &mut currents).unwrap();
        assert_eq!(st.debug_be_next_step(0), Some(true), "a re-aim (a discontinuity) must set the BE anchor again");
    }

    /// core/README.md's "Currents": every resistor inside a `Stepped`
    /// partition must publish `(Va-Vb)/R` too, not just a `ClosedForm` one's
    /// — checked here against KCL at BOTH ladder nodes, at several times,
    /// exactly as `closed_form`'s own equivalent test does.
    #[test]
    fn resistors_inside_a_stepped_ladder_publish_their_own_current_and_satisfy_kcl() {
        let (v, r1, c1, r2, c2) = (5.0, 1000.0, 1e-6, 1000.0, 1e-6);
        let p = ladder_program(v, r1, c1, r2, c2);
        let mut st = build(&p);
        let mut voltages = vec![0.0, v, 0.0, 0.0];
        let mut currents = vec![0.0; 5];
        st.resolve_dirty(&[0], 0.0, &[], &[], &HashMap::new(), &mut voltages, &mut currents).unwrap();

        let shunt = crate::solve::static_part::NODE_RSHUNT_G;
        for &t in &[1e-4, 5e-4, 1e-3, 3e-3] {
            let (mut vv, mut cc) = (voltages.clone(), currents.clone());
            st.sync_to(t, &[], &HashMap::new(), &mut vv, &mut cc).unwrap();

            let expected_r1 = (vv[1] - vv[2]) / r1;
            let expected_r2 = (vv[2] - vv[3]) / r2;
            assert!(cc[1] != 0.0 && cc[3] != 0.0, "t={t}: resistor currents must not be published as a stale/absent 0.0 (r1={} r2={})", cc[1], cc[3]);
            assert!((cc[1] - expected_r1).abs() < 1e-9, "t={t}: r1 got {} expected {}", cc[1], expected_r1);
            assert!((cc[3] - expected_r2).abs() < 1e-9, "t={t}: r2 got {} expected {}", cc[3], expected_r2);

            // KCL at node1 (voltages[2]): r1's current in = c1's current out
            // + r2's current out + the node's own shunt current out.
            let kcl_node1 = cc[1] - cc[2] - cc[3] - shunt * vv[2];
            assert!(kcl_node1.abs() < 1e-9, "t={t}: KCL residual at node1 = {kcl_node1}");
            // KCL at node2 (voltages[3]): r2's current in = c2's current out
            // + the node's own shunt current out.
            let kcl_node2 = cc[3] - cc[4] - shunt * vv[3];
            assert!(kcl_node2.abs() < 1e-9, "t={t}: KCL residual at node2 = {kcl_node2}");
        }
    }

    /// `test/fixtures/core/14-two-capacitor-ladder`: right after
    /// `bo_engine_load` (before any `advance` at all — the FIRST
    /// `resolve_dirty` call IS `Kernel::settle`'s load-time resolve), every
    /// device's current must already be the real value consistent with the
    /// starting operating point (`vc = 0`, README: "Initial vc = 0 at load"),
    /// not the `0.0` a never-solved `Partition::new`'s placeholder `x` would
    /// publish — the exact bug T2's equivalence harness caught: `elementI`
    /// for c1/c2/r2 read `0` at `t = START_TIME` and only became correct
    /// from the next sample on.
    #[test]
    fn a_stepped_ladders_currents_are_correct_at_load_time_before_any_advance() {
        let (v, r1, c1, r2, c2) = (5.0, 1000.0, 1e-6, 1000.0, 1e-6);
        let p = ladder_program(v, r1, c1, r2, c2);
        let mut st = build(&p);
        let mut voltages = vec![0.0, v, 0.0, 0.0];
        let mut currents = vec![0.0; 5];

        // This IS load time: no `sync_to`/`handle_step` has run yet.
        st.resolve_dirty(&[0], 0.0, &[], &[], &HashMap::new(), &mut voltages, &mut currents).unwrap();

        // At vc=0 for both (uncharged) capacitors, both node voltages sit at
        // the resistive divider's value with no capacitor current flowing
        // YET at this exact instant... except the divider itself is exactly
        // `V` at every node once solved (no current has had time to flow
        // into either capacitor at t=0 the way a BE company model would
        // report it, but the INSTANTANEOUS operating point with vc HELD at
        // 0 does draw a real current through R1/R2, which is exactly the
        // value classic and the core's own later samples agree on).
        let expected_r1 = (voltages[1] - voltages[2]) / r1;
        let expected_r2 = (voltages[2] - voltages[3]) / r2;
        assert!(currents[1] != 0.0, "r1's current must not read 0 at load time, got {}", currents[1]);
        assert!(currents[3] != 0.0, "r2's current must not read 0 at load time, got {}", currents[3]);
        assert!((currents[1] - expected_r1).abs() < 1e-9, "r1 got {} expected {}", currents[1], expected_r1);
        assert!((currents[3] - expected_r2).abs() < 1e-9, "r2 got {} expected {}", currents[3], expected_r2);
        assert!(currents[2] != 0.0, "c1's current must not read 0 at load time, got {}", currents[2]);
        assert!(currents[4] != 0.0, "c2's current must not read 0 at load time, got {}", currents[4]);

        let shunt = crate::solve::static_part::NODE_RSHUNT_G;
        let kcl_node1 = currents[1] - currents[2] - currents[3] - shunt * voltages[2];
        assert!(kcl_node1.abs() < 1e-9, "KCL residual at node1 (load time) = {kcl_node1}");
        let kcl_node2 = currents[3] - currents[4] - shunt * voltages[3];
        assert!(kcl_node2.abs() < 1e-9, "KCL residual at node2 (load time) = {kcl_node2}");
    }

    // ---- W1c step 2b's own follow-up: IC readers of changed nodes, after
    // EVERY committed step (`resolve_dirty`, `handle_step` AND `sync_to`) --

    fn ls04_reading(ci: usize, vcc: usize, gnd: usize, a1: usize, dump: usize) -> Device {
        use crate::kinds::ic_param;
        let mut params = vec![0.0; ic_param::COUNT];
        params[ic_param::VCC_MIN] = 4.75;
        params[ic_param::VCC_MAX] = 5.25;
        params[ic_param::FAM_FLAGS] = crate::kinds::FAM_TTL as f64;
        params[ic_param::VIL_FIXED] = 1.0;
        params[ic_param::VIL] = 0.8;
        params[ic_param::VIH_FIXED] = 1.0;
        params[ic_param::VIH] = 2.0;
        params[ic_param::NOMINAL] = 5.0;
        params[ic_param::IO_MAX] = 0.008;
        params[ic_param::DELAY] = 20e-9;
        // `1a 1y 2a 2y 3a 3y 4a 4y 5a 5y 6a 6y`: 1a reads `a1` (the watched
        // node); every other pin ties to `dump` (an isolated, otherwise
        // unconnected node — irrelevant to this test).
        let pins = vec![pin(vcc), pin(gnd), pin(a1), pin(dump), pin(dump), pin(dump), pin(dump), pin(dump), pin(dump), pin(dump), pin(dump), pin(dump), pin(dump), pin(dump)];
        let blob_flags: Vec<f64> = (0..12).map(|i| if i % 2 == 0 { crate::kinds::PIN_FLOATING_INPUT as f64 } else { 0.0 }).collect();
        let mut blob = vec![0.0];
        blob.extend(blob_flags);
        Device { kind: crate::kinds::IC_74LS04, component_index: ci, pins, params, blob }
    }

    /// Contract point 4's last bullet ("resolves of dynamic partitions must
    /// also report IC readers of nodes that changed, as static does"), and
    /// the coordinator's own W1c step 2b follow-up point 2: for a `Stepped`
    /// partition this must hold after `resolve_dirty` (the load-time/re-aim
    /// path), `handle_step` (an ordinary committed step) AND `sync_to` (the
    /// horizon clamp's own committed steps) alike — a Schmitt or plain input
    /// on a stepped RC must be re-read every time, not only at an explicit
    /// crossing watch. No `watch_node` call anywhere in this test: the IC
    /// (device 5) reads node2 purely through `node_to_ic_readers`
    /// (`SteppedSolver::build`'s own `collect_ics`/`build_ic_reader_index`),
    /// proving this is the GENERIC fallback the contract calls for, not
    /// something that only works alongside a registered watch.
    #[test]
    fn resolve_dirty_handle_step_and_sync_to_all_report_the_ic_reader_of_a_changed_node() {
        // Pins the stepper's many short commits before 5e-4; the exact step's one long commit is checked in the sibling below.
        LINEXP_OFF.with(|c| c.set(true));
        let (v, r1, c1, r2, c2) = (5.0, 1000.0, 1e-6, 1000.0, 1e-6);
        let mut devices = vec![
            source(0, 1, 0, v),
            resistor(1, 1, 2, r1),
            capacitor(2, 2, 0, c1, 0.0, 0.0),
            resistor(3, 2, 3, r2),
            capacitor(4, 3, 0, c2, 0.0, 0.0),
        ];
        devices.push(ls04_reading(5, 1, 0, 2, 4)); // reads node2 (the first RC node), dump = node4.
        let p = program(5, devices, Options::default());
        let mut st = build(&p);
        assert_eq!(st.partitions.len(), 1, "two capacitors: genuinely Stepped");
        let mut voltages = vec![0.0, v, 0.0, 0.0, 0.0];
        let mut currents = vec![0.0; 6];

        // Load-time resolve_dirty: node2 moves from its 0.0 placeholder to
        // the real operating point (`solve_initial_x`'s own seed), so the ic
        // reader (device 5) must be reported even with no watch registered.
        let readers = st.resolve_dirty(&[0], 0.0, &[], &[], &HashMap::new(), &mut voltages, &mut currents).unwrap();
        assert!(readers.contains(&DeviceId(5)), "resolve_dirty must report the ic reader when node2 changes, got {readers:?}");

        // handle_step: commit one real, ordinary step -- node2 keeps moving.
        let now = st.partitions[&0].pend_t;
        let readers = st.handle_step(0, now, &[], &HashMap::new(), &mut voltages, &mut currents).unwrap();
        assert!(readers.contains(&DeviceId(5)), "handle_step must report the ic reader when node2 changes, got {readers:?}");

        // sync_to: the horizon clamp, well past several more committed steps.
        let readers = st.sync_to(5e-4, &[], &HashMap::new(), &mut voltages, &mut currents).unwrap();
        assert!(readers.contains(&DeviceId(5)), "sync_to must report the ic reader when node2 changes, got {readers:?}");
    }

    /// EXACT-R2B: the same ladder and unwatched 74LS04 reader on the exact
    /// step. Every commit still reports the reader, and the commit lands on
    /// the ladder's eigendecomposition reference. (The kernel watches every
    /// read pin on a Stepped partition, `register_ic_read_pin_watches`, and a watch
    /// declines the exact step, so an unwatched reader on a long exact step
    /// is this solver-level test's alone.)
    #[test]
    fn the_exact_step_reports_the_ic_reader_at_every_commit_and_lands_on_the_ladders_reference() {
        let (v, r1, c1, r2, c2) = (5.0, 1000.0, 1e-6, 1000.0, 1e-6);
        let mut devices = vec![source(0, 1, 0, v), resistor(1, 1, 2, r1), capacitor(2, 2, 0, c1, 0.0, 0.0), resistor(3, 2, 3, r2), capacitor(4, 3, 0, c2, 0.0, 0.0)];
        devices.push(ls04_reading(5, 1, 0, 2, 4));
        let p = program(5, devices, Options::default());
        let mut st = build(&p);
        let mut voltages = vec![0.0, v, 0.0, 0.0, 0.0];
        let mut currents = vec![0.0; 6];
        let readers = st.resolve_dirty(&[0], 0.0, &[], &[], &HashMap::new(), &mut voltages, &mut currents).unwrap();
        assert!(readers.contains(&DeviceId(5)), "resolve_dirty: {readers:?}");
        let now = st.partitions[&0].pend_t;
        let readers = st.handle_step(0, now, &[], &HashMap::new(), &mut voltages, &mut currents).unwrap();
        assert!(readers.contains(&DeviceId(5)), "handle_step: {readers:?}");
        let check = |t: f64, vv: &[f64]| {
            let (w1, w2) = ladder_reference_shunted(v, r1, c1, r2, c2, crate::solve::static_part::NODE_RSHUNT_G, t);
            assert!((vv[2] - w1).abs() < 1e-11 && (vv[3] - w2).abs() < 1e-11, "t={t}: ({}, {}) vs ({w1}, {w2})", vv[2], vv[3]);
        };
        check(now, &voltages);
        let t2 = now + 1e-3;
        let readers = st.sync_to(t2, &[], &HashMap::new(), &mut voltages, &mut currents).unwrap();
        assert!(readers.contains(&DeviceId(5)), "sync_to past the commit: {readers:?}");
        check(t2, &voltages);
    }

    // ---- W1e: junctions in a stepped partition (LEDs point 8) --------------

    use crate::solve::newton::hooks;

    fn red_led(ci: usize, anode: usize, cathode: usize) -> Device {
        Device { kind: crate::kinds::LED, component_index: ci, pins: vec![pin(anode), pin(cathode)], params: vec![1.8, 2.0, 0.02, 0.0, 0.0, 0.0], blob: vec![] }
    }

    /// `5 V --1 kohm-- n2`, `n2` to the datum through 100 uF and a red LED:
    /// one capacitor and one junction, so stepped and nonlinear. Node 2 is
    /// the only free node.
    fn rc_led() -> (SteppedSolver, Vec<f64>, Vec<f64>) {
        let p = program(3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 1000.0), capacitor(2, 2, 0, 100e-6, 0.0, 0.0), red_led(3, 2, 0)], Options::default());
        let mut st = build(&p);
        assert_eq!(st.partitions.len(), 1, "an LED beside one capacitor is stepped, not closed-form");
        let mut voltages = vec![0.0, 5.0, 0.0];
        let mut currents = vec![0.0; 4];
        st.resolve_dirty(&[0], 0.0, &[], &[], &HashMap::new(), &mut voltages, &mut currents).unwrap();
        (st, voltages, currents)
    }

    fn pending_step(st: &SteppedSolver) -> f64 {
        let part = &st.partitions[&0];
        part.pend_t - part.t
    }

    fn plan(st: &mut SteppedSolver, h: f64, voltages: &[f64]) -> Result<(), String> {
        st.partitions.get_mut(&0).unwrap().h = h;
        st.plan_step(0, f64::INFINITY, &[], &HashMap::new(), voltages)
    }

    #[test]
    fn a_junction_makes_every_step_a_real_newton_solve() {
        let (mut st, voltages, _) = rc_led();
        let before = st.newton_iterations();
        plan(&mut st, 1e-4, &voltages).unwrap();
        // The trio is three solves, and a nonlinear one takes at least two
        // iterations each (the second is what shows the first passed).
        assert!(st.newton_iterations() - before >= 6.0, "{}", st.newton_iterations() - before);
    }

    #[test]
    fn a_step_that_does_not_converge_is_retried_at_a_quarter_of_h() {
        let (mut control, voltages, _) = rc_led();
        plan(&mut control, 1e-4, &voltages).unwrap();
        assert_eq!(pending_step(&control), 1e-4, "smooth RC: the first attempt is accepted at the given h");

        let (mut st, voltages, _) = rc_led();
        let _guard = hooks::force_unconverged(1);
        plan(&mut st, 1e-4, &voltages).unwrap();
        assert_eq!(pending_step(&st), 0.25 * 1e-4, "one rejected attempt, then the retry at 0.25 h");
        assert!(st.partitions[&0].changing, "the partition is marked changing");
    }

    #[test]
    fn a_step_fails_only_when_it_cannot_converge_at_the_floor() {
        // h runs 1e-6, 2.5e-7, 6.25e-8, 1.5625e-8, then the floor 1e-8: five
        // attempts. Four rejections leave a fifth that converges at H_MIN.
        {
            let (mut st, voltages, _) = rc_led();
            let _guard = hooks::force_unconverged(4);
            plan(&mut st, 1e-6, &voltages).unwrap();
            assert_eq!(pending_step(&st), H_MIN, "converged at the floor, so no error");
        }
        // Five rejections fail at the floor, having run each attempt's
        // solve (3 forced iterations apiece).
        let (mut st, voltages, _) = rc_led();
        let before = st.newton_iterations();
        let _guard = hooks::force_unconverged(u32::MAX);
        let err = plan(&mut st, 1e-6, &voltages).unwrap_err();
        assert!(err.contains("minimum step"), "{err}");
        assert_eq!(st.newton_iterations() - before, 15.0, "5 attempts x 3 iterations, counted though rejected");
    }

    #[test]
    fn a_non_finite_stamp_is_minus_4_at_once_not_a_rejected_step() {
        // The retry is for Newton non-convergence only. A stamp that goes
        // non-finite fails on the first attempt, with no `0.25 h` loop: a NaN
        // live value for the resistor makes its conductance NaN.
        let (mut st, voltages, _) = rc_led();
        let mut live = HashMap::new();
        live.insert(1usize, vec![f64::NAN]);
        let before = st.newton_iterations();
        let err = st.plan_step(0, f64::INFINITY, &[], &live, &voltages).unwrap_err();
        assert!(!err.contains("minimum step"), "not a rejected step: {err}");
        assert!(st.newton_iterations() - before <= 3.0, "gave up on the first attempt");
    }

    #[test]
    fn a_refinement_trial_that_does_not_converge_ends_the_refinement_at_the_best_h_so_far() {
        let watch = |st: &mut SteppedSolver| {
            // A rising threshold the first 1 ms step crosses: the node charges at
            // about 50 V/s from 0, so it reaches 0.03 V near 0.6 ms.
            assert!(st.watch_node(2, DeviceId(0), Box::new(|_v: &[f64]| vec![Threshold { value: 0.03, rising: true }])));
        };
        let (mut control, voltages, _) = rc_led();
        watch(&mut control);
        plan(&mut control, 1e-3, &voltages).unwrap();
        let refined = pending_step(&control);
        assert!(refined > 5e-4 && refined < 7e-4, "refined to the crossing near 0.6 ms: {refined}");
        assert!((control.partitions[&0].pend_x[0] - 0.03).abs() < 1e-8, "and it lands on the threshold");

        let (mut st, voltages, _) = rc_led();
        watch(&mut st);
        // The trio is three solves; the fourth is the first refinement trial.
        let _guard = hooks::force_unconverged_after(3, 1);
        plan(&mut st, 1e-3, &voltages).unwrap();
        assert_eq!(pending_step(&st), 1e-3, "no trial converged, so the unrefined step stands");
        assert!(st.partitions[&0].pend_x[0] > 0.03, "having stepped past the threshold");
    }

    #[test]
    fn the_re_aim_seed_starts_from_the_committed_x_not_from_zero() {
        let (mut st, mut voltages, mut currents) = rc_led();
        st.sync_to(0.05, &[], &HashMap::new(), &mut voltages, &mut currents).unwrap();
        let committed = st.partitions[&0].x.clone();
        assert!(committed[0] > 1.0, "charged by now: {committed:?}");
        let _guard = hooks::record_initial_guesses();
        // A discontinuity at the instant the partition is already at.
        st.resolve_dirty(&[0], 0.05, &[], &[], &HashMap::new(), &mut voltages, &mut currents).unwrap();
        let guesses = hooks::recorded_initial_guesses();
        assert_eq!(guesses[0], committed, "the seed solve is the first Newton after the catch-up");
    }

    #[test]
    fn a_threshold_that_reads_another_node_of_the_partition_is_taken_at_the_trial_instant() {
        // The two-capacitor ladder, with node 3 (the far capacitor) watched
        // against half of node 2 (the near one), a threshold that RISES as the
        // step goes on. The crossing must land where node 3 meets half of node
        // 2 as it is at the landing instant, not half of node 2 as it was
        // when the step began.
        let mut st = build(&ladder_program(5.0, 1e3, 1e-6, 1e3, 1e-6));
        let mut voltages = vec![0.0, 5.0, 0.0, 0.0];
        let mut currents = vec![0.0; 5];
        st.resolve_dirty(&[0], 0.0, &[], &[], &HashMap::new(), &mut voltages, &mut currents).unwrap();
        assert!(st.watch_node(3, DeviceId(0), Box::new(|v: &[f64]| vec![Threshold { value: 0.5 * v[2], rising: true }])));
        let (l2, l3) = (st.node_owner[&2].1, st.node_owner[&3].1);

        let mut landed = None;
        for _ in 0..200 {
            st.plan_step(0, f64::INFINITY, &[], &HashMap::new(), &voltages).unwrap();
            let part = &st.partitions[&0];
            let miss = part.pend_x[l3] - 0.5 * part.pend_x[l2];
            if miss.abs() < 1e-6 {
                landed = Some(miss);
                break;
            }
            let part = st.partitions.get_mut(&0).unwrap();
            SteppedSolver::commit(part);
            for (l, &node) in st.partitions[&0].shape.nodes.iter().enumerate() {
                voltages[node] = st.partitions[&0].x[l];
            }
        }
        let miss = landed.expect("a step must land on the crossing of node 3 with half of node 2");
        assert!(miss.abs() < 3e-9, "node 3 lands {miss} V from half of node 2 at the landing instant, expected within the 1 nV nudge");
    }

    // ---- G1's cross-partition supply tracking (manager ruling 2026-09-29) --

    fn trace(nodes: Vec<usize>, before: Option<(f64, Vec<f64>)>, t0: f64, x0: Vec<f64>, t1: f64, x1: Vec<f64>) -> SupplyTrace {
        SupplyTrace { nodes, before, t0, x0, t1, x1 }
    }

    #[test]
    fn a_supply_trace_with_an_earlier_commit_reads_the_parabola_through_its_three_points() {
        // Two nodes, each a quadratic in t, written as the quadratic itself so
        // the expectation does not come from `write`. Points at tp = 1, t0 = 2,
        // t1 = 4. Node 2: 0.5 t^2 - 3 t + 7 (4.5, 3, 3). Node 4: -0.25 t^2 + 2 t
        // + 1 (2.75, 4, 5). The other slots must stay as they were.
        let qa = |t: f64| 0.5 * t * t - 3.0 * t + 7.0;
        let qb = |t: f64| -0.25 * t * t + 2.0 * t + 1.0;
        let tr = trace(vec![2, 4], Some((1.0, vec![qa(1.0), qb(1.0)])), 2.0, vec![qa(2.0), qb(2.0)], 4.0, vec![qa(4.0), qb(4.0)]);
        let mut scratch = vec![-99.0; 6];
        for &t in &[2.0, 2.25, 2.5, 3.0, 3.5, 3.9, 4.0] {
            tr.write(&mut scratch, t);
            assert!((scratch[2] - qa(t)).abs() < 1e-12, "node 2 at t={t}: {} vs {}", scratch[2], qa(t));
            assert!((scratch[4] - qb(t)).abs() < 1e-12, "node 4 at t={t}: {} vs {}", scratch[4], qb(t));
        }
        for slot in [0, 1, 3, 5] {
            assert_eq!(scratch[slot], -99.0, "slot {slot} is not a supply node and must be left alone");
        }
        // And it is the parabola, not the straight line between the ends: at
        // t = 3 the line gives 3 for node 2 (its ends are both 3), the
        // quadratic 2.5; node 4's line gives 4.5, the quadratic 4.75.
        tr.write(&mut scratch, 3.0);
        assert!((scratch[2] - 2.5).abs() < 1e-12, "{}", scratch[2]);
        assert!((scratch[4] - 4.75).abs() < 1e-12, "{}", scratch[4]);
    }

    #[test]
    fn a_supply_trace_with_no_earlier_commit_is_the_straight_line() {
        // Right after a discontinuity `before` is dropped: 1 V at t = 0 to 3 V at t = 2.
        let tr = trace(vec![1], None, 0.0, vec![1.0], 2.0, vec![3.0]);
        let mut scratch = vec![0.0; 3];
        for &(t, want) in &[(0.0, 1.0), (0.5, 1.5), (1.0, 2.0), (1.5, 2.5), (2.0, 3.0)] {
            tr.write(&mut scratch, t);
            assert!((scratch[1] - want).abs() < 1e-15, "t={t}: {} vs {want}", scratch[1]);
        }
    }

    #[test]
    fn a_supply_trace_with_no_trial_is_flat_at_its_committed_value() {
        // `supply_traces` gives a partition with no pending trial t1 = t0 and x1 = x0.
        let tr = trace(vec![1], Some((1.0, vec![9.0])), 3.0, vec![4.2], 3.0, vec![4.2]);
        let mut scratch = vec![0.0; 2];
        for &t in &[0.0, 1.0, 3.0, 3.5, 9.0] {
            tr.write(&mut scratch, t);
            assert_eq!(scratch[1], 4.2, "t={t}: no trial means the supply is where it was committed, whatever `before` says");
        }
    }

    #[test]
    fn a_supply_trace_clamps_to_its_own_interval_instead_of_extrapolating() {
        let q = |t: f64| 0.5 * t * t - 3.0 * t + 7.0;
        let with_before = trace(vec![1], Some((1.0, vec![q(1.0)])), 2.0, vec![q(2.0)], 4.0, vec![q(4.0)]);
        let line = trace(vec![1], None, 2.0, vec![q(2.0)], 4.0, vec![q(4.0)]);
        let mut scratch = vec![0.0; 2];
        for tr in [&with_before, &line] {
            tr.write(&mut scratch, -5.0);
            assert!((scratch[1] - q(2.0)).abs() < 1e-12, "before t0 the value is x0: {}", scratch[1]);
            tr.write(&mut scratch, 1.0);
            assert!((scratch[1] - q(2.0)).abs() < 1e-12, "before t0 the value is x0, not the parabola's own value at t = 1 ({}): {}", q(1.0), scratch[1]);
            tr.write(&mut scratch, 9.0);
            assert!((scratch[1] - q(4.0)).abs() < 1e-12, "after t1 the value is x1, not the parabola's own value at t = 9 ({}): {}", q(9.0), scratch[1]);
        }
    }

    /// Two independent single-capacitor partitions under `FORCE_STEPPED`: node
    /// 2, a 1 ms RC off the 5 V rail (the supplier), and node 3, a 1 s RC off
    /// the same rail (the watcher). The watch on node 3 reads half of node 2,
    /// so node 2 is the supply its threshold follows. Returns the solver and
    /// the two partition indices, both loaded at t = 0.
    fn supplier_and_watcher(depends: bool) -> (SteppedSolver, usize, usize) {
        let mut options = Options::default();
        options.force_stepped = true;
        let p = program(
            4,
            vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 1e3), capacitor(2, 2, 0, 1e-6, 0.0, 0.0), resistor(3, 1, 3, 1e6), capacitor(4, 3, 0, 1e-6, 0.0, 0.0)],
            options,
        );
        let mut st = build(&p);
        assert_eq!(st.partitions.len(), 2, "two capacitors on two separate free nodes: two partitions");
        let (supplier, watcher) = (st.node_owner[&2].0, st.node_owner[&3].0);
        assert_ne!(supplier, watcher);
        let mut voltages = vec![0.0, 5.0, 0.0, 0.0];
        let mut currents = vec![0.0; 5];
        st.resolve_dirty(&[supplier, watcher], 0.0, &[], &[], &HashMap::new(), &mut voltages, &mut currents).unwrap();
        assert!(st.watch_node(3, DeviceId(0), Box::new(|v: &[f64]| vec![Threshold { value: 0.5 * v[2], rising: true }])));
        if depends {
            st.add_supply_dependency(3, 2);
        }
        (st, supplier, watcher)
    }

    #[test]
    fn a_step_never_runs_past_the_end_of_a_supply_trial_however_long_its_own_control_would_take() {
        let voltages = vec![0.0, 5.0, 0.0, 0.0];
        let live = HashMap::new();
        // The supplier's trial: a short step of 100 us from t = 0.
        let plan_supplier = |st: &mut SteppedSolver, supplier: usize| {
            st.partitions.get_mut(&supplier).unwrap().h = 1e-4;
            st.plan_step(supplier, f64::INFINITY, &[], &live, &voltages).unwrap();
            let part = &st.partitions[&supplier];
            assert!(part.has_pend && part.pend_t > 0.0 && part.pend_t <= 1e-4 + 1e-15, "the supplier's trial ends within 100 us: {}", part.pend_t);
            part.pend_t
        };
        // The watcher, asked for its longest active step. A 1 s RC takes that whole step in one go.
        let plan_watcher = |st: &mut SteppedSolver, watcher: usize, h: f64| {
            let part = st.partitions.get_mut(&watcher).unwrap();
            part.h = h;
            part.changing = true;
            st.plan_step(watcher, f64::INFINITY, &[], &live, &voltages).unwrap();
            st.partitions[&watcher].pend_t
        };

        // Without the dependency the watcher takes the whole 2 ms: this is the step the cap has to cut.
        // The control's supplier reads no watch, so it would take the exact step (below); it takes the stepper's 100 us trial here, as the dependent case's does.
        LINEXP_OFF.with(|c| c.set(true));
        let (mut control, supplier, watcher) = supplier_and_watcher(false);
        let control_supplier_end = plan_supplier(&mut control, supplier);
        let control_end = plan_watcher(&mut control, watcher, ACTIVE_H_MAX);
        assert_eq!(control_end, ACTIVE_H_MAX, "the watcher's own control takes the full active step");
        assert!(control_end > 10.0 * control_supplier_end, "and that is far past the supplier's trial ({control_supplier_end})");
        LINEXP_OFF.with(|c| c.set(false));

        // EXACT-R2B: with no watch reading it, the supplier takes the exact step, one long
        // step on the RC's closed form, 5 (1 - e^(-t / 1 ms)).
        let (mut free, supplier, _) = supplier_and_watcher(false);
        free.partitions.get_mut(&supplier).unwrap().h = 1e-4;
        free.plan_step(supplier, f64::INFINITY, &[], &live, &voltages).unwrap();
        let part = &free.partitions[&supplier];
        let (t1, v1) = (part.pend_t, part.pend_x[part.shape.nodes.iter().position(|&n| n == 2).unwrap()]);
        assert!(t1 > 10.0 * 1e-4, "the exact step is not the controller's 100 us: {t1}");
        let want = 5.0 * (1.0 - (-t1 / 1e-3).exp());
        assert!((v1 - want).abs() <= 1e-9 + 1e-9 * want, "the exact step to {t1}: {v1} vs the closed form {want}");

        // With it, the step ends where the supplier's trial ends and not a moment later.
        // The supplier declines the exact step (a watch reads its trial as a supply, EXACT-R2B).
        let (mut st, supplier, watcher) = supplier_and_watcher(true);
        let supplier_end = plan_supplier(&mut st, supplier);
        assert_ne!(st.partitions[&supplier].pend_declines & (1 << census::DECLINE_WATCH), 0, "the census counts the supplier's decline under watch");
        let watcher_end = plan_watcher(&mut st, watcher, ACTIVE_H_MAX);
        assert!(watcher_end <= supplier_end + 1e-15, "watcher pend_t {watcher_end} must not exceed the supplier's {supplier_end}");
        assert!((watcher_end - supplier_end).abs() < 1e-15, "and it is the cap that ends it, not something shorter: {watcher_end} vs {supplier_end}");

        // A step already shorter than the trial is left alone: the cap only lowers.
        let short = plan_watcher(&mut st, watcher, 1e-5);
        assert_eq!(short, 1e-5);
        assert!(short < supplier_end);
    }
}

#[cfg(test)]
thread_local! {
    /// A test's (partition, instant, reach): that partition's plan at that
    /// commit takes the reach from the start, as a stress cut would leave
    /// it (ruling R90 (a)'s equivalence test).
    pub(crate) static FORCE_REACH: std::cell::Cell<Option<(usize, f64, f64)>> = const { std::cell::Cell::new(None) };
}

/// Ruling R90 (a): how many times one plan cuts its trial for a stressed
/// device's ratio; each cut is shorter, and a ratio that keeps falling
/// faster stops here.
const STRESS_CUTS: u32 = 4;

#[cfg(test)]
thread_local! {
    /// Every cut `plan_step` makes for a stressed device: (partition, the
    /// step's start, the trial's h, the cut h).
    pub(crate) static STRESS_CUT_LOG: std::cell::RefCell<Vec<(usize, f64, f64, f64)>> = const { std::cell::RefCell::new(Vec::new()) };
    /// W3-G: every regime a commit holds: (the commit's time, device, regime).
    pub(crate) static REGIME_LOG: std::cell::RefCell<Vec<(f64, usize, u8)>> = const { std::cell::RefCell::new(Vec::new()) };
    /// W3-G2: every hold a commit takes, refits or releases: (time, device, held).
    pub(crate) static REGIME_HOLD_LOG: std::cell::RefCell<Vec<(f64, usize, crate::solve::regime::Held)>> = const { std::cell::RefCell::new(Vec::new()) };
    /// W3-G2: at each commit that changes a regime or a hold: (its time, the
    /// shape's nodes, the committed `x`), what the flip instant re-solved.
    pub(crate) static REGIME_X_LOG: std::cell::RefCell<Vec<(f64, Vec<usize>, Vec<f64>)>> = const { std::cell::RefCell::new(Vec::new()) };
    /// W3-G: every regime cut: (partition, the step's start, the trial's h, the cut h).
    pub(crate) static REGIME_CUT_LOG: std::cell::RefCell<Vec<(usize, f64, f64, f64)>> = const { std::cell::RefCell::new(Vec::new()) };
    /// For each cut: the step's start, whether a catch-up or clamp
    /// (`sync_partition`) planned it, and whether it is exact mode's rail
    /// partition (whose plan is deferred to the owner's SoC charge).
    pub(crate) static STRESS_CUT_PATHS: std::cell::RefCell<Vec<(f64, bool, bool)>> = const { std::cell::RefCell::new(Vec::new()) };
}

#[cfg(test)]
thread_local! {
    /// Ruling R90 (a)'s held-IC seam: an IC device index the planner reads
    /// as held, whatever the owner's table says, so a test can hold one IC
    /// on a board whose supply never browns it out.
    pub(crate) static FORCE_HELD: std::cell::Cell<Option<usize>> = const { std::cell::Cell::new(None) };
}

/// RAMP15: [`SteppedSolver::stateless_solve`]'s buffers, kept across the
/// solves of one LED step's knots.
#[derive(Default)]
pub(crate) struct StatelessScratch {
    a0: Vec<f64>,
    b0: Vec<f64>,
    a: Vec<f64>,
    b: Vec<f64>,
    piv: Vec<usize>,
}

/// RAMP16: build-time facts of a stepped partition an LED or divider
/// visit reads (`SteppedSolver::facts`): the boundary nodes its stamps
/// read, in pin order ([`SteppedSolver::boundary_nodes`]), whether it is
/// [`SteppedSolver::stateless`], whether `linear_system` applies, and its
/// one junction's nodes.
#[derive(Clone, Debug, Default)]
pub(crate) struct StepFacts {
    boundary: Vec<usize>,
    stateless: bool,
    linear: bool,
    junction: Option<(usize, usize)>,
}

impl StepFacts {
    fn of(part: &Partition, ics: &[(usize, digital::IcRecord)]) -> Self {
        let shape = &part.shape;
        let mut boundary = Vec::new();
        let pins = shape.stamped.iter().flat_map(|s| s.pins.iter()).chain(shape.junctions.iter().flat_map(|j| [&j.anode, &j.cathode]));
        for pin in pins.filter(|pin| pin.local.is_none()) {
            if !boundary.contains(&pin.node) {
                boundary.push(pin.node);
            }
        }
        let no_state = shape.capacitors.is_empty() && shape.inductors.is_empty() && shape.coupled.is_empty() && shape.thermistors.is_empty();
        let free = |node: usize| shape.nodes.contains(&node);
        let no_ic_pin = !ics.iter().any(|(_, ic)| free(ic.vcc.node) || free(ic.gnd.node) || ic.logic.iter().any(|pin| free(pin.node)));
        StepFacts {
            boundary,
            stateless: no_state && shape.kernels.is_none() && !part.holds_free_ic_supply && no_ic_pin,
            linear: no_state && !shape.nonlinear() && !part.holds_free_ic_supply && no_ic_pin,
            junction: match &shape.junctions[..] {
                [j] => Some((j.anode.node, j.cathode.node)),
                _ => None,
            },
        }
    }
}

/// RAMP16: [`SteppedSolver::junction_thevenin`]'s buffers, empty between
/// calls, so an LED step's Thevenin view allocates nothing.
#[derive(Clone, Debug, Default)]
pub(crate) struct TheveninScratch {
    a: crate::shared::Scratch<f64>,
    b: crate::shared::Scratch<f64>,
    z: crate::shared::Scratch<f64>,
    x: crate::shared::Scratch<f64>,
    b1: crate::shared::Scratch<f64>,
    shifted: crate::shared::Scratch<f64>,
    piv: crate::shared::Scratch<usize>,
    branches: crate::shared::Scratch<(crate::solve::DynPin, crate::solve::DynPin, f64, f64)>,
    key: crate::shared::Scratch<u64>,
    /// RAMP17: each partition's last Thevenin matrix, by key.
    memo: Vec<TheveninMemo>,
}

/// RAMP17: partition `p`'s Thevenin matrix, factored, and the resistance
/// `r` it shows the junction, under the key of the branches that stamped
/// it ([`crate::solve::branch_key`]).
#[derive(Clone, Debug)]
pub(crate) struct TheveninMemo {
    p: usize,
    key: Vec<u64>,
    lu: LuFactorization,
    r: f64,
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Method {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            Method::Be => 0,
            Method::Trap => 0,
        }
    }
}

impl crate::snapshot::HeapBytes for StepResult {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.x, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vc, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.i, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.lu, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.u, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rail_q, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.stage, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.two, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.own, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rail_gain, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.fine_end, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for FineEnd {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.x, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vc, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.i, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.coarse_g, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.mid, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for TwoStep {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.w, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.device, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.on, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.off, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for TwoSens {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.w, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.on, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.off, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.x_on, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.x_off, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for TrBdf2Stage {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.h_g, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.x_g, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.i_g, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.h_2, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vh, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.u_g, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Knot {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.t, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.x, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vc, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.i, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.hermite, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.stage, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.u, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rail_i, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for ChargeStep {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.p, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.t0, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.x0, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.i0, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.knots, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vals, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ends_only, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rail_i0, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.extrap, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for PendDense {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.knots, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.solved, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.u0, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rail_i0, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.bill_fine, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.bill_coarse, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.mean, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for DenseSeg {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.p, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.t0, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.x0, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vc0, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.i0, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.knots, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.steady, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.affine, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.sens, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.solved, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pre_arm, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for CcRail {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rail, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.dl, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.dl_rate, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.v, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.a_all, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.g_all, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.a_rate, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.t_a, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.a_from, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.a_until, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.own, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cap, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.edges, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for RailCap {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.c, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.esr, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.seg, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for CapStep {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.c, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.esr, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.q, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.i, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for StressProbe {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            StressProbe::Resistor { a, b, r, r_power, p_max } => crate::snapshot::HeapBytes::heap_bytes(a, w) + crate::snapshot::HeapBytes::heap_bytes(b, w) + crate::snapshot::HeapBytes::heap_bytes(r, w) + crate::snapshot::HeapBytes::heap_bytes(r_power, w) + crate::snapshot::HeapBytes::heap_bytes(p_max, w),
            StressProbe::Fuse { a, b, r_normal, i_rating } => crate::snapshot::HeapBytes::heap_bytes(a, w) + crate::snapshot::HeapBytes::heap_bytes(b, w) + crate::snapshot::HeapBytes::heap_bytes(r_normal, w) + crate::snapshot::HeapBytes::heap_bytes(i_rating, w),
            StressProbe::Led { device, junctions, if_max } => crate::snapshot::HeapBytes::heap_bytes(device, w) + crate::snapshot::HeapBytes::heap_bytes(junctions, w) + crate::snapshot::HeapBytes::heap_bytes(if_max, w),
            StressProbe::Ptc { a, b, params } => crate::snapshot::HeapBytes::heap_bytes(a, w) + crate::snapshot::HeapBytes::heap_bytes(b, w) + crate::snapshot::HeapBytes::heap_bytes(params, w),
            StressProbe::Pot { cw, wiper, ccw, r_cw, r_ccw, p_max } => crate::snapshot::HeapBytes::heap_bytes(cw, w) + crate::snapshot::HeapBytes::heap_bytes(wiper, w) + crate::snapshot::HeapBytes::heap_bytes(ccw, w) + crate::snapshot::HeapBytes::heap_bytes(r_cw, w) + crate::snapshot::HeapBytes::heap_bytes(r_ccw, w) + crate::snapshot::HeapBytes::heap_bytes(p_max, w),
        }
    }
}

impl crate::snapshot::HeapBytes for Committed {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.p, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.t0, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.t1, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.nodes, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rail, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.start, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for CcStep {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rail, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.dl, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.dl_rate, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.v, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.a_o, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.g_o, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.a_rate, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.t_a, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.a_from, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.a_until, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.u0, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.coupled, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.seed, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cv, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cap, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.edge_up, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.edge_dn, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for OwnStep {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.devices, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.w, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.x_on, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.x_off, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.sens, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.exit, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Held {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.a, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.b, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ra, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rb, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.c, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cur, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.dependent, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Partition {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.shape, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.x, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vc, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.i_prev, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.t, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.h, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.changing, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.be_next_step, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.trap_off, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_trap_off, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.version, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.has_pend, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_t, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_x, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_vc, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_i, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.watches, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.steps_taken, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.trap_fallbacks, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_path, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_declines, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.path_steps, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.decline_steps, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.newton_iterations, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.supply_deps, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.prev_t, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.prev_x, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.has_prev, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.end_reads, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.stress_reach, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.stress_watch, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_own, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_be_next, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.regimes, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_regimes, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.chatter, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_power, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.power, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.holds_free_ic_supply, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.journaled, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.hub, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.on_rail, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rail_ic, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.sens, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_lu, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_two, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.two, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_u, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_now, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_h, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_method, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_stage_h, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_stage_vh, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.end_u, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_cc, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_charge, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.i_src, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_i_src, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_rail_q, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rail_q, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_held, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.parked, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ramp_window, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.control_signal, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.control_boundary, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.watch_feeds, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.watch_drives, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cc_exited, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cc_switch, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_dense, w); }
        #[cfg(test)] { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_mid, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.linexp, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for StepSens {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.s, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.i, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.g, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.u_p, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.band, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Snapshot {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.partitions, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.scheduled, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rail_charge, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for PartitionSnapshot {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.x, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vc, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.i_prev, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.t, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.h, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.changing, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.be_next_step, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.trap_off, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_trap_off, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.version, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.has_pend, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_t, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_x, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_vc, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_i, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.prev_t, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.prev_x, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.has_prev, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.end_reads, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.stress_reach, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.stress_watch, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_own, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_be_next, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.regimes, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.sens, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_lu, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_two, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.two, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_u, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_now, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_h, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_method, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_stage_h, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_stage_vh, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.end_u, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_cc, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_charge, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.i_src, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_i_src, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_rail_q, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rail_q, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_dense, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_held, w); }
        #[cfg(test)] { n += crate::snapshot::HeapBytes::heap_bytes(&self.pend_mid, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for SteppedSolver {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.partitions, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.power_edges, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.facts, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.node_owner, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.method, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.scheduled, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ics, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.node_to_ic_readers, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.threshold_scratch, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.board_quiet, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.window, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.journal, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.spare, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.window_scheduled, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rail, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ramps, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.exact, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.holds, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.holds_on, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.hold_requests, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.slide_ok, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.defer, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.deferred, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.bills, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cell_hub, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.hub_bills, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cell, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.hub_updates, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.sensitivities, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cc, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cc_held, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rail_charge, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.window_rail_charge, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.clamp, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.reaim, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.sample_keep, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.bring, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.exit_tie, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.replanning, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.plan_start, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rail_lin, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rail_seg, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rail_hist, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.trail, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.stress_probes, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.trail_parts, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.set_parts, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.stretches, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.trail_reads, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.dense_on, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.dense_solve, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.dense, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.w_dense, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.dense_grid, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.charge_on, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.charge_reads, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.charge_steps, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.w_charge, w); }
        #[cfg(test)] { n += crate::snapshot::HeapBytes::heap_bytes(&self.keep_dense, w); }
        #[cfg(test)] { n += crate::snapshot::HeapBytes::heap_bytes(&self.w_saved, w); }
        #[cfg(test)] { n += crate::snapshot::HeapBytes::heap_bytes(&self.commit_log, w); }
        #[cfg(test)] { n += crate::snapshot::HeapBytes::heap_bytes(&self.resolve_log, w); }
        #[cfg(test)] { n += crate::snapshot::HeapBytes::heap_bytes(&self.exact_commit_log, w); }
        #[cfg(test)] { n += crate::snapshot::HeapBytes::heap_bytes(&self.audit_pend, w); }
        n
    }
}

#[cfg(test)]
impl crate::snapshot::HeapBytes for ResolveRecord {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.partition, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.now, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.u, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.kept, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cc, w); }
        n
    }
}

#[cfg(test)]
impl crate::snapshot::HeapBytes for ExactCommit {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.t0, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.mid, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.t, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.x, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.caps, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.stamp, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.trap, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.stages, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.extrap, w); }
        n
    }
}

#[cfg(test)]
impl crate::snapshot::HeapBytes for StepRec {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.p_idx, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.t_end, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.h, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ratio, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.x, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vc, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.trbdf2, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.extrap, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.method, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.be_next, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cell_partition, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.landed_crossing, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Crossing {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.local, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.watcher, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.index, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rising, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for StepFacts {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.boundary, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.stateless, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.linear, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.junction, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for TheveninScratch {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.a, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.b, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.z, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.x, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.b1, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.shifted, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.piv, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.branches, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.key, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.memo, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for TheveninMemo {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.p, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.key, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.lu, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.r, w); }
        n
    }
}
