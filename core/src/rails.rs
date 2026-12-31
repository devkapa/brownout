//! Hub rails (F1): core/README.md, "Kernel semantics: rails and sources
//! (W1f)", Rails points 2-6. The positive terminal of the one hub source (a
//! `battery_pack`, or a `bench_psu` with `iLimit > 0`) is torn out of every
//! partition and solved here from the partitions' linearised draws, pec3's
//! numerics (P3:437-506) extended with rail events, battery chemistry and the
//! bench PSU's regimes.
//!
//! This module holds the rail's own state and its scalar mathematics: the
//! rail equation with the direct devices iterated inside it, the regime
//! rules, the SoC integral over an event interval and the time of the next
//! `Rail` event. It knows nothing of partitions beyond the contributions they
//! hand it; `solve::PartitionedSolver` owns the wiring.

use std::rc::Rc;

use crate::devices::battery::{exp_term_charge, BatteryModel, BatteryState};
use crate::devices::sources::{compliance_keeps_cv, direction, regime_step, regime_step_rail_cap, Regime};

/// The finite-difference step of the sensitivity (Rails point 3).
pub const RAIL_DELTA: f64 = 1e-6;
/// The cap of a curvature band (an affine closed-form segment's band is not
/// capped), and the band of a curved hub partition without one outside CC
/// (Rails point 3).
pub const RAIL_RESOLVE_V: f64 = 0.025;
/// BATRAIL15 (ruling R124 cost): on a cell's rail-capacitor segment, how far
/// a static hub partition's band may widen past `RAIL_RESOLVE_V`, doubling
/// while its curvature bound still holds (`BandRule::Wide`): the segment's
/// power-up sweeps the rail by volts, and a partition its bound shows
/// straight there re-solved every 25 mV of it.
pub const RAIL_WIDE_V: f64 = 1.6;
/// The rail band in the static cache key.
pub const RAIL_BUCKET_V: f64 = 0.05;
/// Re-queue the readers of hub partitions once the rail has moved this far
/// since the last scan.
pub const RAIL_SCAN_V: f64 = 0.02;
/// Move coalescing (Rails point 3, "Rail moves"): a move's actions wait while
/// the settled rail is within this of the rail they last ran on. The rail
/// loop itself always settles on the exact rail. The budget coalescing
/// runs at; a load sets it ([`RAIL_ACT_EPS_DEFAULT`]), and a negative budget
/// (`Engine::debug_set_rail_act_eps`) switches coalescing off.
pub const RAIL_ACT_EPS: f64 = 1e-7;
/// The budget `Engine::load` sets once its settle is done: on, [`RAIL_ACT_EPS`]
/// (the load instant itself acts on every move; `Engine::debug_set_rail_act_eps(-1.0)`
/// right after a load is the build without coalescing, bit for bit).
pub const RAIL_ACT_EPS_DEFAULT: f64 = RAIL_ACT_EPS;

#[cfg(test)]
thread_local! {
    /// Test scaffolding: a budget `Engine::load` uses in place of
    /// [`RAIL_ACT_EPS_DEFAULT`] on this thread (COALV2, C4).
    pub static TEST_ACT_EPS: std::cell::Cell<Option<f64>> = const { std::cell::Cell::new(None) };
}

/// What `Engine::load` sets: [`RAIL_ACT_EPS_DEFAULT`]; in tests the thread's
/// override, else the `BROWNOUT_TEST_ACT_EPS` environment variable.
pub fn rail_act_eps_default() -> f64 {
    #[cfg(test)]
    {
        if let Some(e) = TEST_ACT_EPS.with(|c| c.get()) {
            return e;
        }
        if let Some(e) = std::env::var("BROWNOUT_TEST_ACT_EPS").ok().and_then(|x| x.parse::<f64>().ok()) {
            return e;
        }
    }
    RAIL_ACT_EPS_DEFAULT
}

/// A draining cell's rail on its coupled path re-solves before any reading
/// it moves could leave its slack ([`CELL_READING_SLACK`]), at most this far
/// from its last solve (R121).
pub const CELL_DRIFT_MAX_V: f64 = 0.05;
/// The share of a reading's W0 its drift past the 10 uV band may take: a
/// reading `r` moved `|dr/du| d` by a rail `d` from where it was solved, and
/// the 10 uV band already let that be `|dr/du| RAIL_DRIFT_V` (R121, the R105
/// gate's 0.2 W0 of today's error; 0.1 W0 kept 40-43 % of the battery
/// SAP-1's instructions where 0.2 kept 51-58 %).
pub const CELL_READING_SLACK: f64 = 0.2;
/// The drift cap a direct junction on the rail allows: its current's second
/// order term `i d^2 / (2 (n vt)^2)` stays under `CELL_READING_SLACK` of its
/// W0 (1e-3 of `i`) for `d <= 0.02 n vt`, about 0.5 mV.
pub const CELL_JUNCTION_DRIFT_V: f64 = 5e-4;

#[cfg(test)]
thread_local! {
    static FIXED_BAND: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// Test seam: a cell's rail on its coupled path re-solves every
/// `RAIL_DRIFT_V` of its motion again, as before R121, for comparisons.
#[cfg(test)]
pub(crate) fn force_fixed_cell_band(on: bool) {
    FIXED_BAND.with(|c| c.set(on));
}

/// Whether a cell's coupled path takes R121's reading-aware cadence.
#[inline]
pub(crate) fn cell_cadence() -> bool {
    #[cfg(test)]
    {
        !FIXED_BAND.with(|c| c.get())
    }
    #[cfg(not(test))]
    {
        true
    }
}
/// A smaller change of `u` is not a move (P3:468).
pub const RAIL_MOVE_EPS: f64 = 1e-12;
/// The implied rail motion that schedules a rail event (Rails point 4).
pub const RAIL_DRIFT_V: f64 = 1e-5;
/// The re-solve band while a PSU is in CC with no rail capacitor.
pub const RAIL_CC_RESOLVE_V: f64 = 1e-6;
/// The re-solve band while a PSU ramps a rail capacitor in CC (Rails point
/// 3; F1v23 finding 3, ruled 2026-10-15), now only for a curved partition
/// without a band of its own, which none is since every curved kind,
/// a free IC supply included (ruling R7 (a)), sizes one.
pub const RAIL_CC_CAP_RESOLVE_V: f64 = 1e-3;

/// How far the rail may move from a nonlinear hub partition's solve before
/// it solves again (Rails point 3).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum BandRule {
    /// Every nonlinear hub partition alike.
    Flat(f64),
    /// Each partition's own curvature band (`solve::curvature`), or
    /// `fallback` for one that has none.
    Curvature { fallback: f64 },
    /// As `Curvature`, a static hub partition taking the widest band its
    /// curvature bound holds, up to `RAIL_WIDE_V` (a cell's rail-capacitor
    /// segment, BATRAIL15).
    Wide { fallback: f64 },
}

impl BandRule {
    /// The band of a partition whose solve gave `curvature`.
    pub fn band(self, curvature: Option<f64>) -> f64 {
        match self {
            BandRule::Flat(b) => b,
            BandRule::Curvature { fallback } | BandRule::Wide { fallback } => curvature.unwrap_or(fallback),
        }
    }
}

/// The scalar Newton over the direct devices (Rails point 2).
pub const RAIL_NEWTON_TOL: f64 = 1e-12;
pub const RAIL_NEWTON_MAX: u32 = 50;
/// The rail loop's pass cap (Rails point 3).
pub const RAIL_LOOP_MAX: u32 = 50;

/// The error of a rail loop that did not settle within `RAIL_LOOP_MAX`
/// passes (and could not hold a starving IC off, W1c point 1a), and of the
/// no-progress guard's crawl across instants.
pub fn loop_unsettled() -> String {
    format!("rail: the rail loop did not settle within {RAIL_LOOP_MAX} passes")
}
/// The running sums are recomputed from scratch this often (P3:465).
pub const RECOMPUTE_EVERY: u64 = 4096;
/// A settle pass whose rail moved more than this changed the fixed point
/// (Sources point 4, P3:746).
pub const SETTLE_MOVE_V: f64 = 1e-9;
/// The reached-width `eta = REACHED_REL * max(1, |threshold|)` (Rails point
/// 4): a watch aims a threshold two widths past it, on the far side, and
/// counts it reached within one width of that aim, so at `eta` or more past
/// the threshold. A PSU's capacitor demand re-enters CC only past `iLimit +
/// REACHED_REL * max(1, iLimit)` (Rails point 5).
pub const REACHED_REL: f64 = 1e-12;
/// The CC rail with a rail capacitor is a straight line while `G (t - t0) /
/// C_rail` is below this (Rails point 4).
pub const RAIL_CAP_LINEAR: f64 = 1e-9;

/// The hub source.
#[derive(Debug, Clone)]
pub enum HubKind {
    Battery(BatteryModel),
    Psu { v: f64, i_limit: f64 },
}

/// One rail capacitor: a capacitor with one pin on the rail and the other on
/// a fixed node (Rails point 7).
#[derive(Debug, Clone, Copy)]
pub struct RailCap {
    pub device: usize,
    pub c: f64,
}

/// What a hub partition hands the rail after a solve (Rails point 2): its
/// draw `i` from the rail at `u_p`, the slope `g`, and for a closed-form
/// partition the coefficient `b` of its capacitor voltage, so its draw at any
/// instant is `i + b vc(t) + g (u - u_p)`.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Contrib {
    pub active: bool,
    pub i: f64,
    pub g: f64,
    pub u_p: f64,
    /// `Some(b)` for a closed-form partition.
    pub b: Option<f64>,
}

/// A closed-form hub partition's draw over an interval, at its start `t0`:
/// `a + b vc(t)` with `vc(t) = inf + (vc0 - inf) e^(f (t - t0)) + w J(f, 0,
/// t - t0)`, and the `g (u - u_p)` term folded into `a` at the rail of `t0`.
/// `w` is its capacitor's share of a draining cell's line (`CellDrive`), 0
/// for any other.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CfTerm {
    pub a: f64,
    pub b: f64,
    pub vc0: f64,
    pub inf: f64,
    pub f: f64,
    pub w: f64,
}

impl CfTerm {
    pub fn vc_after(&self, dt: f64) -> f64 {
        let vc = if self.f == 0.0 { self.vc0 } else { self.inf + (self.vc0 - self.inf) * (self.f * dt).exp() };
        if self.w != 0.0 {
            vc + self.w * ramp_response(self.f, 0.0, dt)
        } else {
            vc
        }
    }

    pub fn current_after(&self, dt: f64) -> f64 {
        self.a + self.b * self.vc_after(dt)
    }

    /// The exact charge over `dt` (Rails point 6).
    pub fn charge(&self, dt: f64) -> f64 {
        let q = exp_term_charge(self.a, self.b, self.inf, self.vc0, self.f, dt);
        if self.w != 0.0 {
            q + self.b * self.w * ramp_charge(self.f, 0.0, dt)
        } else {
            q
        }
    }
}

/// A draining cell's rail as a closed-form hub partition follows it between
/// solves (Rails point 4, ruling R15 (a)): `u = u_c(t) + kappa sum b vc` with
/// `kappa = -r / (1 + r G)`, the cell's resistance `r` against the draws'
/// slope `G`, and `u_c` moving at `rho`, the drain's line (the SoC term of the
/// implied trajectory). With every coupling of one sign and stable, the
/// partitions follow the cell's coupled path built from it (`cell_modes`,
/// ruling R16 (B)); otherwise, the fallback, a partition takes its own
/// `kappa b vc` into its rate exactly and the line as a drive, and the
/// others' terms stay first order. `t0` is the solve's instant: a solve at
/// another one is another drive, and the partitions aim again under it, the
/// line's horizon with them.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CellDrive {
    pub t0: f64,
    pub kappa: f64,
    pub rho: f64,
}

/// The CC rail with a rail capacitor (Rails point 4): `u(t) = u_inf + (u0 -
/// u_inf) e^(-k (t - t0))`, and the straight line `u0 + slope (t - t0)` while
/// `k (t - t0) < RAIL_CAP_LINEAR`.
///
/// The state is the capacitors' C-weighted charge `q`, `C_rail dq/dt =
/// I_cap`, and the rail sits `esr_eff I_cap` above it, `I_cap = dir iLimit -
/// (A0 + G u)`. Both are linear in `u`, so `u = alpha q + beta` with `alpha
/// = 1 / (1 + G esr_eff)` and `beta = alpha esr_eff (dir iLimit - A0)`, and
/// `u` is the same exponential as `q`: `k = alpha G / C_rail`. At `esr_eff =
/// 0`, `alpha = 1` and `beta = 0` exactly, so `q` is `u` bit for bit.
///
/// A running ramp that moves the direct devices' draws (a pulse source's
/// edge through a switch onto the rail) moves `A0` at `adot` and the
/// asymptote with it, at `ramp = -adot / G` (R99 (3)). Then `q(τ) = q0 +
/// (slope / alpha - ramp) φ_k(τ) + ramp τ` and `u = alpha q + beta + (1 -
/// alpha) ramp τ`, so `u(τ) = u0 + (slope - alpha ramp) φ_k(τ) + ramp τ`:
/// the exponential settles onto a line the rail follows, not a level it
/// lags. Held frozen instead, cold 2575 tpl 2's rail lagged its 12 kV/s
/// ramp by up to 19 mV between rail solves, as far as a host stop happened
/// to land from the last one.
///
/// With closed-form hub partitions on the rail the segment is their coupled
/// path instead (`modes`, ruling R15 (a)): the rail and their capacitors
/// advance together, so nothing is frozen and nothing is owed at the next
/// solve. The single exponential and the frozen draws remain for a rail with
/// none, and for a coupling the modal form cannot take (`coupled_modes`).
#[derive(Debug, Clone, PartialEq)]
pub struct CapSeg {
    pub t0: f64,
    pub u0: f64,
    pub u_inf: f64,
    pub k: f64,
    /// `alpha (dir iLimit - A0 - G u0) / C_rail`.
    pub slope: f64,
    pub alpha: f64,
    pub beta: f64,
    /// The asymptote's rate under a running ramp, `-adot / G` (V/s); 0
    /// without one. Not with `modes`.
    pub ramp: f64,
    /// `sum b vc` of the closed-form hub partitions at `t0`: the part of
    /// their draws the segment holds where it stood, while their capacitors
    /// move on, so the next solve charges the difference. 0 with `modes`.
    pub cf_frozen: f64,
    /// How many partitions `cf_frozen` sums.
    pub cf_count: u32,
    /// The coupled path, when the segment is one.
    pub modes: Option<Rc<RailModes>>,
}

impl CapSeg {
    /// The capacitors' C-weighted charge, as a rail voltage: continuous where
    /// `u` steps with the draws through the esr offset.
    pub fn charge_at(&self, t: f64) -> f64 {
        match &self.modes {
            Some(m) => m.charge(self.u0, t - self.t0),
            None if self.ramp != 0.0 => (self.at(t) - self.beta - (1.0 - self.alpha) * self.ramp * (t - self.t0)) / self.alpha,
            None => (self.at(t) - self.beta) / self.alpha,
        }
    }

    /// `dq/dt`, so that `C_k dq/dt` is capacitor `k`'s share of `I_cap`.
    pub fn charge_slope_at(&self, t: f64) -> f64 {
        match &self.modes {
            Some(m) => m.charge_slope(t - self.t0),
            None if self.ramp != 0.0 => (self.slope_at(t) - (1.0 - self.alpha) * self.ramp) / self.alpha,
            None => self.slope_at(t) / self.alpha,
        }
    }

    /// The exponential is taken as its increment from `u0`, `slope ∫0^dt
    /// e^(-k s) ds`: `u_inf + (u0 - u_inf) e^(-k dt)` rounds at the scale of
    /// `u_inf`, which on a lightly loaded rail is millions of volts (`iLimit
    /// / G`), so its last bit there is nanovolts of rail.
    pub fn at(&self, t: f64) -> f64 {
        let dt = t - self.t0;
        if let Some(m) = &self.modes {
            return self.u0 + m.du(dt);
        }
        if self.ramp != 0.0 {
            let phi = if self.k * dt < RAIL_CAP_LINEAR { dt } else { exp_integral(-self.k, dt) };
            return self.u0 + (self.slope - self.alpha * self.ramp) * phi + self.ramp * dt;
        }
        if self.k * dt < RAIL_CAP_LINEAR {
            self.u0 + self.slope * dt
        } else {
            self.u0 + self.slope * exp_integral(-self.k, dt)
        }
    }

    /// W2b piece 4: the rail's mean over `[a, b]`, `∫ at / (b - a)`: each
    /// exponential's integral `χ_k`, or the line's midpoint where
    /// [`Self::at`] takes the line.
    pub fn mean(&self, a: f64, b: f64) -> f64 {
        let (ta, tb) = (a - self.t0, b - self.t0);
        let dt = b - a;
        if let Some(m) = &self.modes {
            return self.u0 + m.modes.iter().map(|&(k, s)| s * (phi_integral(k, tb) - phi_integral(k, ta))).sum::<f64>() / dt;
        }
        if self.ramp != 0.0 {
            let phi = if self.k * tb < RAIL_CAP_LINEAR { 0.5 * (ta + tb) } else { (phi_integral(self.k, tb) - phi_integral(self.k, ta)) / dt };
            return self.u0 + (self.slope - self.alpha * self.ramp) * phi + self.ramp * 0.5 * (ta + tb);
        }
        if self.k * tb < RAIL_CAP_LINEAR {
            self.u0 + self.slope * 0.5 * (ta + tb)
        } else {
            self.u0 + self.slope * (phi_integral(self.k, tb) - phi_integral(self.k, ta)) / dt
        }
    }

    pub fn slope_at(&self, t: f64) -> f64 {
        let dt = t - self.t0;
        if let Some(m) = &self.modes {
            return m.slope(dt);
        }
        if self.ramp != 0.0 {
            let e = if self.k * dt < RAIL_CAP_LINEAR { 1.0 } else { (-self.k * dt).exp() };
            return (self.slope - self.alpha * self.ramp) * e + self.ramp;
        }
        if self.k * dt < RAIL_CAP_LINEAR {
            self.slope
        } else {
            self.slope * (-self.k * dt).exp()
        }
    }

    /// The rail's motion at `t`, as the modes a partition aimed then is
    /// driven by: `(k, s)` with `u(t + τ) = u(t) + sum s φ_k(τ)`.
    pub fn modes_at(&self, t: f64) -> Vec<(f64, f64)> {
        match &self.modes {
            Some(m) => {
                let dt = t - self.t0;
                m.modes.iter().map(|&(k, s)| (k, s * (-k * dt).exp())).collect()
            }
            None if self.ramp != 0.0 => vec![(self.k, self.slope_at(t) - self.ramp), (0.0, self.ramp)],
            None => vec![(self.k, self.slope_at(t))],
        }
    }

    /// The segment's own motion as a path a watch takes its passages from,
    /// when a ramp moves it (R99 (3)): an exponential onto a line, which
    /// turns where the two oppose, so [`Motion::Seg`]'s one-way log does not
    /// hold for it.
    pub fn ramp_path(&self) -> Option<RailModes> {
        (self.modes.is_none() && self.ramp != 0.0).then(|| RailModes::new(vec![(self.k, self.slope - self.alpha * self.ramp), (0.0, self.ramp)], self.charge_at(self.t0), None))
    }
}

// ---- the CC rail capacitor coupled to its partitions (ruling R15 (a)) ------

/// A closed-form hub partition as the CC rail capacitor's coupled path takes
/// it, linearised at the aim it is about to take (Rails point 4): its
/// capacitor's rate `f = di / C`, how the rail drives it, `gamma = (di0/du +
/// di1du vc) / C`, how its capacitor moves its draw, `b` (with `g1 (u -
/// u_seg)`), and its capacitor's rate of change there, `r0`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Coupled {
    pub f: f64,
    pub gamma: f64,
    pub b: f64,
    pub r0: f64,
}

/// The CC rail capacitor's segment coupled to its closed-form hub
/// partitions (ruling R15 (a)): `u(t0 + τ) = u0 + sum s φ_k(τ)` over the
/// coupled system's modes, and the capacitors' charge, which with `esr_eff >
/// 0` lags the rail through the esr pole: `q(t0 + τ) = q0 + r0_q φ_ke(τ) +
/// ce sum s J(-ke, k, τ)`, `(ke, r0_q, ce)` in `esr`. At esr 0 `q` is `u`.
#[derive(Debug, Clone)]
pub struct RailModes {
    pub modes: Vec<(f64, f64)>,
    pub q0: f64,
    pub esr: Option<(f64, f64, f64)>,
    /// The last [`Self::passages`] asked of this path, `(a, b)` by their
    /// bits and its answer: a draining cell's rail solve asks for the drift
    /// cap each way, and the event it schedules on the same path asks again
    /// (BAT-PERF). A function of the fields above, so no part of equality.
    passages_memo: std::cell::Cell<Option<PassagesMemo>>,
}

type PassagesMemo = (Option<u64>, Option<u64>, f64, f64);

impl PartialEq for RailModes {
    fn eq(&self, other: &Self) -> bool {
        self.modes == other.modes && self.q0 == other.q0 && self.esr == other.esr
    }
}

impl RailModes {
    pub fn new(modes: Vec<(f64, f64)>, q0: f64, esr: Option<(f64, f64, f64)>) -> Self {
        RailModes { modes, q0, esr, passages_memo: std::cell::Cell::new(None) }
    }

    /// `u(t0 + τ) - u0`.
    pub fn du(&self, tau: f64) -> f64 {
        let mut it = self.modes.iter();
        let &(k, s) = it.next().expect("a path has a mode");
        let mut d = s * exp_integral(-k, tau);
        for &(k, s) in it {
            d += s * exp_integral(-k, tau);
        }
        d
    }

    pub fn slope(&self, tau: f64) -> f64 {
        self.modes.iter().map(|&(k, s)| s * (-k * tau).exp()).sum()
    }

    pub fn charge(&self, u0: f64, tau: f64) -> f64 {
        match self.esr {
            Some((ke, r0q, ce)) => self.q0 + r0q * exp_integral(-ke, tau) + ce * self.modes.iter().map(|&(k, s)| s * ramp_response(-ke, k, tau)).sum::<f64>(),
            None => u0 + self.du(tau),
        }
    }

    pub fn charge_slope(&self, tau: f64) -> f64 {
        match self.esr {
            Some((ke, r0q, ce)) => r0q * (-ke * tau).exp() + ce * self.modes.iter().map(|&(k, s)| s * ramp_rate(-ke, k, tau)).sum::<f64>(),
            None => self.slope(tau),
        }
    }

    /// The first `τ > 0` at which the rail has moved by `d` (either sign),
    /// or infinity.
    pub fn passage(&self, d: f64) -> f64 {
        self.passages(Some(d), None).0
    }

    /// [`Self::passage`] of `a` and of `b` (infinity for `None`), as two
    /// calls give: the sums differ only in `c0`, so their turning points are
    /// found once. Every caller wants a move each way, at each rail event.
    pub fn passages(&self, a: Option<f64>, b: Option<f64>) -> (f64, f64) {
        let key = (a.map(f64::to_bits), b.map(f64::to_bits));
        if let Some((ka, kb, up, down)) = self.passages_memo.get() {
            if (ka, kb) == key {
                return (up, down);
            }
        }
        let found = self.passages_fresh(a, b);
        self.passages_memo.set(Some((key.0, key.1, found.0, found.1)));
        found
    }

    /// The first `τ > 0` at which the rail has moved by `d` either way,
    /// searched without touching [`Self::passages`]' memo (whose one entry
    /// the path watch reads back at the same solve).
    pub fn passage_either_unmemoised(&self, d: f64) -> f64 {
        let (up, down) = self.passages_fresh(Some(d), Some(-d));
        up.min(down)
    }

    fn passages_fresh(&self, a: Option<f64>, b: Option<f64>) -> (f64, f64) {
        let terms: Vec<(f64, Basis)> = self.modes.iter().map(|&(k, s)| (s, Basis::Phi(k))).collect();
        let mut zeros = None;
        let mut one = |d: Option<f64>| match d {
            None => f64::INFINITY,
            Some(d) if d == 0.0 => 0.0,
            Some(d) => ExpSum { c0: -d, terms: &terms }.first_crossing_sharing(d > 0.0, &mut zeros).unwrap_or(f64::INFINITY),
        };
        let pa = one(a);
        (pa, one(b))
    }
}

/// The secular function of the coupled CC rail (`coupled_modes`): `F(λ) =
/// sum w / (λ - f) - m(λ)`, evaluated at `λ = origin + delta` with each
/// difference taken from the origin, so a root near a pole keeps its
/// distance from it to the last bit.
struct Secular<'a> {
    /// `(f, w, b r0)` per distinct rate.
    poles: &'a [(f64, f64, f64)],
    esr: f64,
    c_rail: f64,
    alpha: f64,
    k_q: f64,
    lam_e: f64,
}

impl Secular<'_> {
    fn at(&self, origin: f64, delta: f64) -> f64 {
        let mut w = 0.0;
        for &(f, wt, _) in self.poles {
            if wt > 0.0 {
                w += wt / ((origin - f) + delta);
            }
        }
        w - self.m(origin, delta)
    }

    /// `m(λ) = (λ + k_q) / (alpha Q(λ))`, `Q` the esr factor below.
    fn m(&self, origin: f64, delta: f64) -> f64 {
        let lk = (origin + self.k_q) + delta;
        if self.esr > 0.0 {
            lk / (self.alpha * self.esr * ((origin - self.lam_e) + delta))
        } else {
            self.c_rail * lk / (self.alpha * self.alpha)
        }
    }

    /// `Q(λ) = (alpha + esr C_rail (λ + k_q)) / C_rail`.
    fn q(&self, origin: f64, delta: f64) -> f64 {
        if self.esr > 0.0 {
            self.esr * ((origin - self.lam_e) + delta)
        } else {
            self.alpha / self.c_rail
        }
    }

    /// The root of the decreasing `F` between `left` (where it is positive,
    /// or a pole) and `right` (negative, or a pole), as `(origin, delta)`
    /// from the nearer end.
    fn root(&self, left: f64, right: f64) -> Option<(f64, f64)> {
        let half = 0.5 * (right - left);
        if !(half > 0.0) {
            return None;
        }
        let (origin, mut lo, mut hi) = if self.at(left, half) > 0.0 { (right, -half, 0.0) } else { (left, 0.0, half) };
        for _ in 0..2200 {
            let mid = if lo == 0.0 {
                0.5 * hi
            } else if hi == 0.0 {
                0.5 * lo
            } else if lo > 0.0 && hi > 4.0 * lo {
                (lo * hi).sqrt()
            } else if hi < 0.0 && lo < 4.0 * hi {
                -(lo * hi).sqrt()
            } else {
                lo + 0.5 * (hi - lo)
            };
            if !(mid > lo && mid < hi) {
                break;
            }
            if self.at(origin, mid) > 0.0 {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        let delta = if lo == 0.0 { hi } else if hi == 0.0 { lo } else { lo + 0.5 * (hi - lo) };
        Some((origin, delta))
    }
}

/// The modes of the CC rail capacitor coupled to the closed-form hub
/// partitions `parts` (ruling R15 (a), Rails point 4), as `(k, s)`: `u(t0 +
/// τ) - u0 = sum s φ_k(τ)`, the exact solution of the linear system the rail
/// and their capacitors form at the solve, or `None` where that system is
/// not one the modal form takes (a partition with `w = -b gamma < 0`, a
/// capacitor that does not decay, an unstable or degenerate mode).
///
/// The system: `C_rail q' = I_cap = dir iLimit - A0 - G u - sum b (vc -
/// vc_a)`, `u = alpha (q + esr_eff (dir iLimit - A0 - sum b vc))`, and each
/// `vc' = f (vc - vc_a) + gamma (u - u0) + r0`; `k_q = alpha G / C_rail`,
/// `r0_q = q'(t0)`. Eliminating the partitions, the rail's transform is
/// `U(s) = R(s) / s`, `R = (r0_q - B Q) / ((s + k_q) / alpha - W Q)`, with `W(s)
/// = sum w / (s - f)`, `B(s) = sum b r0 / (s - f)` and `Q(s) = (alpha +
/// esr_eff C_rail (s + k_q)) / C_rail`. The modes are the zeros of `F = W -
/// m`, `m = (s + k_q) / (alpha Q)`: `W` falls between its poles and `m`
/// rises (with a pole of its own at `lam_e = -k_q - alpha / (esr_eff
/// C_rail)`), so exactly one root lies between each two consecutive poles,
/// one above the last (below 0 while the rail is stable, `F(0) < 0`), and at
/// esr 0 one below the first: as many as the system has states. Each mode's
/// share is the residue `s = (B - r0_q / Q) / F'`. A partition that moves its
/// draw but follows no rail (`w = 0`, `b r0 != 0`) is a forcing at its own
/// rate, its share `b r0 / F(f)`. The shares sum to the rail's slope,
/// `alpha (r0_q - esr_eff sum b r0)`, which is checked.
///
/// The partitions follow the rail by their own closed forms (each its
/// exponential and `gamma s J(f, k, τ)` per mode), which is the coupled
/// solution's partition part: a linear partition is exact to rounding, and
/// what is left is second order, a curved partition's bilinear `di1du (u -
/// u_a) (vc - vc_a)` (bounded by `couple_band`) and the linearisation of the
/// direct devices and static partitions at the solve, as before.
pub fn coupled_modes(c_rail: f64, esr: f64, alpha: f64, k_q: f64, r0_q: f64, parts: &[Coupled]) -> Option<Vec<(f64, f64)>> {
    coupled_modes_on_line(c_rail, esr, alpha, k_q, r0_q, parts, 0.0)
}

/// [`coupled_modes`] under a source that moves on a line, `dir iLimit` (or a
/// cell's `E / r`) rising at `line` A/s (BATSEG1: a draining cell's EMF,
/// `dE/dt / r`). The system is linear, so the line's part of the rail adds
/// to the path: `U(s) = -line / (s^2 F(s))` (the esr's feed-through
/// included, `alpha + esr_eff C_rail k_q = 1`), whose partial fractions are
/// a line `-line / F(0)` (a `(0, s)` mode, `φ_0(τ) = τ`) and, at each mode
/// `λ`, `-line / (λ F'(λ))` more of its share: the asymptote moves with the
/// source and the rail follows it at the modes' lag, not stepping at each
/// solve. A forcing pole (`w = 0`) takes nothing of it. `line = 0` adds
/// nothing: the path is [`coupled_modes`]' to the bit.
pub fn coupled_modes_on_line(c_rail: f64, esr: f64, alpha: f64, k_q: f64, r0_q: f64, parts: &[Coupled], line: f64) -> Option<Vec<(f64, f64)>> {
    if !(c_rail > 0.0 && alpha > 0.0 && esr >= 0.0 && k_q >= 0.0 && k_q.is_finite() && r0_q.is_finite() && line.is_finite()) {
        return None;
    }
    let mut poles: Vec<(f64, f64, f64)> = Vec::with_capacity(parts.len());
    let mut br_total = 0.0;
    for p in parts {
        let w = -p.b * p.gamma;
        let br = p.b * p.r0;
        if !(p.f < 0.0 && p.f.is_finite() && w >= 0.0 && w.is_finite() && br.is_finite()) {
            return None;
        }
        br_total += br;
        match poles.iter_mut().find(|e| e.0 == p.f) {
            Some(e) => {
                e.1 += w;
                e.2 += br;
            }
            None => poles.push((p.f, w, br)),
        }
    }
    poles.sort_by(|a, b| a.0.total_cmp(&b.0));
    let lam_e = if esr > 0.0 { -k_q - alpha / (esr * c_rail) } else { f64::NEG_INFINITY };
    let sec = Secular { poles: &poles, esr, c_rail, alpha, k_q, lam_e };
    let mut cuts: Vec<f64> = poles.iter().filter(|e| e.1 > 0.0).map(|e| e.0).collect();
    if esr > 0.0 {
        if !lam_e.is_finite() || cuts.contains(&lam_e) {
            return None;
        }
        cuts.push(lam_e);
        cuts.sort_by(f64::total_cmp);
    }
    if !(sec.at(0.0, 0.0) < 0.0) {
        return None;
    }
    let mut roots: Vec<(f64, f64)> = Vec::with_capacity(cuts.len() + 1);
    if cuts.is_empty() {
        roots.push((-k_q, 0.0));
    } else {
        if esr == 0.0 {
            let p = cuts[0];
            let mut d = -p.abs().max(1.0);
            let mut n = 0;
            while !(sec.at(p, d) > 0.0) {
                d *= 2.0;
                n += 1;
                if n > 2100 || !d.is_finite() {
                    return None;
                }
            }
            roots.push(sec.root(p + d, p)?);
        }
        for w in cuts.windows(2) {
            roots.push(sec.root(w[0], w[1])?);
        }
        roots.push(sec.root(*cuts.last().unwrap(), 0.0)?);
    }
    let mut out = Vec::with_capacity(roots.len() + poles.len() + 1);
    let mut lined: Vec<f64> = Vec::new();
    for &(origin, delta) in &roots {
        let (mut db, mut dw) = (0.0, 0.0);
        for &(f, w, br) in &poles {
            let dif = (origin - f) + delta;
            db += br / dif;
            if w > 0.0 {
                dw += w / (dif * dif);
            }
        }
        let q = sec.q(origin, delta);
        let fp = -dw - 1.0 / (c_rail * q * q);
        let s = (db - r0_q / q) / fp;
        out.push((-(origin + delta), s));
        if line != 0.0 {
            lined.push(-line / ((origin + delta) * fp));
        }
    }
    for &(f, w, br) in &poles {
        if w == 0.0 && br != 0.0 {
            let ff = sec.at(f, 0.0);
            if !(ff != 0.0 && ff.is_finite()) {
                return None;
            }
            out.push((-f, br / ff));
        }
    }
    let slope = alpha * (r0_q - esr * br_total);
    let (sum, size) = out.iter().fold((0.0, slope.abs()), |(a, m), &(_, s)| (a + s, m + s.abs()));
    if !out.iter().all(|&(k, s)| k > 0.0 && k.is_finite() && s.is_finite()) || !((sum - slope).abs() <= 1e-9 * size) {
        return None;
    }
    if line != 0.0 {
        // The line's shares, on the modes `roots` gave, and its own rate;
        // they sum to the rail's added slope at the solve, the esr's
        // feed-through `alpha esr_eff line` (0 at esr 0).
        let f0 = sec.at(0.0, 0.0);
        let rate = -line / f0;
        let (mut sum, mut size) = (rate, rate.abs());
        for (mode, &a) in out.iter_mut().zip(&lined) {
            mode.1 += a;
            sum += a;
            size += a.abs();
        }
        let lift = alpha * esr * line;
        if !(rate.is_finite() && lined.iter().all(|a| a.is_finite()) && (sum - lift).abs() <= 1e-9 * (size + lift.abs())) {
            return None;
        }
        out.push((0.0, rate));
    }
    Some(out)
}

/// The draining cell's rail coupled to its closed-form hub partitions `parts`
/// (ruling R16 (B), Rails point 4), as modes `(k, s)` of its path from the
/// solve: `u(t0 + τ) - u0 = sum s φ_k(τ)`, or `None` where the coupling is
/// not one the modal form takes.
///
/// The cell's rail is algebraic: `u = u0 + rho τ + kappa sum b e`, `e = vc -
/// vc(t0)`, `kappa = -r / (1 + r G)` and `rho` the drain's line
/// (`CellDrive`), and each partition, linearised at the aim it takes at the
/// solve ([`Coupled`]), `e' = f e + gamma (u - u0) + r0`. So the partitions
/// are a diagonal system with a rank-one coupling, `M = F + kappa gamma
/// b^T`, and the rail's slope transforms to `(rho / s + kappa B(s)) / D(s)`,
/// `D = 1 - sum c / (s - f)`, `c = kappa b gamma`, `B = sum b r0 / (s - f)`.
/// With every `c` of one sign `sum c / (s - f)` is monotone between its
/// poles, so `D` has one zero between each two consecutive poles and one
/// beyond them (above the last for `c > 0`, which is stable only while
/// `D(0) > 0`; below the first for `c < 0`): as many as the partitions
/// coupled, each found from its nearer pole so a weakly coupled partition's
/// mode keeps its distance from its own rate to the last bit. Each mode's
/// share is its residue, `s = (rho / λ + kappa B(λ)) / D'(λ)`; the drain
/// adds the line `rho / D(0)`, and a partition that moves its draw but
/// follows no rail (`c = 0`) its own rate, `kappa b r0 / D(f)`. The shares
/// sum to the rail's slope, `rho + kappa sum b r0`, which is checked.
///
/// The partitions follow the path by their own closed forms (the coupled
/// solution's partition part, as under a CC rail capacitor's path), each at
/// its own rate `f` with its own pull on the cell in the path.
pub fn cell_modes(kappa: f64, rho: f64, parts: &[Coupled]) -> Option<Vec<(f64, f64)>> {
    if !(kappa <= 0.0 && kappa.is_finite() && rho.is_finite()) {
        return None;
    }
    // `(f, c, b r0)` per distinct rate.
    let mut poles: Vec<(f64, f64, f64)> = Vec::with_capacity(parts.len());
    let mut br_total = 0.0;
    for p in parts {
        let (c, br) = (kappa * p.b * p.gamma, p.b * p.r0);
        if !(p.f < 0.0 && p.f.is_finite() && c.is_finite() && br.is_finite()) {
            return None;
        }
        br_total += br;
        match poles.iter_mut().find(|e| e.0 == p.f) {
            Some(e) => {
                e.1 += c;
                e.2 += br;
            }
            None => poles.push((p.f, c, br)),
        }
    }
    poles.sort_by(|a, b| a.0.total_cmp(&b.0));
    let sign = poles.iter().map(|e| e.1).find(|&c| c != 0.0).map_or(1.0, f64::signum);
    if poles.iter().any(|e| e.1 * sign < 0.0) {
        return None;
    }
    // `D` at `origin + delta`, each difference from the origin.
    let d_at = |origin: f64, delta: f64| 1.0 - poles.iter().filter(|e| e.1 != 0.0).map(|&(f, c, _)| c / ((origin - f) + delta)).sum::<f64>();
    let dd_at = |origin: f64, delta: f64| {
        poles.iter().filter(|e| e.1 != 0.0).map(|&(f, c, _)| {
            let x = (origin - f) + delta;
            c / (x * x)
        }).sum::<f64>()
    };
    let cuts: Vec<f64> = poles.iter().filter(|e| e.1 != 0.0).map(|e| e.0).collect();
    let mut roots: Vec<(f64, f64)> = Vec::with_capacity(cuts.len());
    if !cuts.is_empty() {
        if sign > 0.0 {
            if !(d_at(0.0, 0.0) > 0.0) {
                return None;
            }
            for w in cuts.windows(2) {
                roots.push(cell_root(&d_at, &dd_at, w[0], w[1], true)?);
            }
            // Above the last pole `D` rises from minus infinity to `D(0) > 0`.
            roots.push(cell_root(&d_at, &dd_at, *cuts.last().unwrap(), 0.0, true)?);
        } else {
            // Below the first pole `D` falls from 1 to minus infinity.
            let p = cuts[0];
            let mut d = -p.abs().max(1.0);
            let mut n = 0;
            while !(d_at(p, d) > 0.0) {
                d *= 2.0;
                n += 1;
                if n > 2100 || !d.is_finite() {
                    return None;
                }
            }
            roots.push(cell_root(&d_at, &dd_at, p + d, p, false)?);
            for w in cuts.windows(2) {
                roots.push(cell_root(&d_at, &dd_at, w[0], w[1], false)?);
            }
        }
    }
    let mut out = Vec::with_capacity(roots.len() + 2);
    for &(origin, delta) in &roots {
        let lam = origin + delta;
        let b: f64 = poles.iter().map(|&(f, _, br)| br / ((origin - f) + delta)).sum();
        let s = (rho / lam + kappa * b) / dd_at(origin, delta);
        out.push((-lam, s));
    }
    if rho != 0.0 {
        let d0 = d_at(0.0, 0.0);
        if !(d0 != 0.0 && d0.is_finite()) {
            return None;
        }
        out.push((0.0, rho / d0));
    }
    for &(f, c, br) in &poles {
        if c == 0.0 && br != 0.0 {
            let df = d_at(f, 0.0);
            if !(df != 0.0 && df.is_finite()) {
                return None;
            }
            out.push((-f, kappa * br / df));
        }
    }
    let slope = rho + kappa * br_total;
    let (sum, size) = out.iter().fold((0.0, slope.abs()), |(a, m), &(_, s)| (a + s, m + s.abs()));
    if out.is_empty() || !out.iter().all(|&(k, s)| k >= 0.0 && k.is_finite() && s.is_finite()) || !((sum - slope).abs() <= 1e-9 * size) {
        return None;
    }
    Some(out)
}

/// The zero of `D` ([`cell_modes`]) between `left` and `right` (poles, a
/// finite point below the first pole, or `right = 0` past the last), on
/// which `D` rises (`inc`) or falls monotonically, as `(origin, delta)` from
/// the nearer end: Newton on `delta` kept inside the bracket, halving
/// (geometrically across scales) where it steps out, so a root a pole's
/// width from its pole costs a few steps rather than a bisection to the last
/// bit.
fn cell_root(d_at: &dyn Fn(f64, f64) -> f64, dd_at: &dyn Fn(f64, f64) -> f64, left: f64, right: f64, inc: bool) -> Option<(f64, f64)> {
    let half = 0.5 * (right - left);
    if !(half > 0.0) {
        return None;
    }
    // Left of the root `D` is below 0 where it rises, above where it falls.
    let before = |v: f64| if inc { v < 0.0 } else { v > 0.0 };
    let (origin, mut lo, mut hi) = if before(d_at(left, half)) { (right, -half, 0.0) } else { (left, 0.0, half) };
    let mut t = if lo == 0.0 { 0.5 * hi } else { 0.5 * lo };
    for _ in 0..400 {
        if !(t > lo && t < hi) {
            t = if lo == 0.0 {
                0.5 * hi
            } else if hi == 0.0 {
                0.5 * lo
            } else if lo > 0.0 && hi > 4.0 * lo {
                (lo * hi).sqrt()
            } else if hi < 0.0 && lo < 4.0 * hi {
                -(lo * hi).sqrt()
            } else {
                lo + 0.5 * (hi - lo)
            };
            if !(t > lo && t < hi) {
                break;
            }
        }
        let v = d_at(origin, t);
        if v == 0.0 {
            return Some((origin, t));
        }
        if before(v) {
            lo = t;
        } else {
            hi = t;
        }
        let dv = dd_at(origin, t);
        let next = if dv != 0.0 { t - v / dv } else { f64::NAN };
        if (next - t).abs() <= 4.0 * f64::EPSILON * t.abs() {
            return Some((origin, t));
        }
        t = next;
    }
    let delta = if lo == 0.0 { hi } else if hi == 0.0 { lo } else { lo + 0.5 * (hi - lo) };
    Some((origin, delta))
}

// ---- first crossings of sums of monotone terms ----------------------------

/// A basis function of `τ >= 0`, each monotone there.
///
/// A rate `k < 0` is a growing mode, and real: a CC rail capacitor's
/// segment moves at `k = alpha G / C_rail`, and a load whose draw falls as
/// the rail rises has `G < 0` (cold 530 tpl 5: a 555 whose output, held HIGH,
/// is wired to a -3.9 V source, the HIGH stage weakening as its supply rises,
/// `G = -6 mS` on 1.2 mF, `k = -5.2 /s`). The rail then runs away from its
/// asymptote until the supply leaves CC, and the partitions it drives follow
/// it ([`ExpSum::growth_horizon`]).
#[derive(Debug, Clone, Copy)]
pub enum Basis {
    /// `e^(f τ)`, `f < 0`: falls from 1 to 0.
    Exp(f64),
    /// `φ_k(τ) = ∫0^τ e^(-k r) dr`: rises, to `1 / k` for `k > 0`, without
    /// bound for `k <= 0`.
    Phi(f64),
    /// `J(f, k, τ)` ([`ramp_response`]), `f < 0`: rises.
    J(f64, f64),
}

impl Basis {
    fn at(self, tau: f64) -> f64 {
        match self {
            Basis::Exp(f) => (f * tau).exp(),
            Basis::Phi(k) => exp_integral(-k, tau),
            Basis::J(f, k) => ramp_response(f, k, tau),
        }
    }

    fn rate(self, tau: f64) -> f64 {
        match self {
            Basis::Exp(f) => f * (f * tau).exp(),
            Basis::Phi(k) => (-k * tau).exp(),
            Basis::J(f, k) => ramp_rate(f, k, tau),
        }
    }

    /// Its value as `τ` grows without bound.
    fn at_inf(self) -> f64 {
        match self {
            Basis::Exp(_) => 0.0,
            Basis::Phi(k) => {
                if k > 0.0 {
                    1.0 / k
                } else {
                    f64::INFINITY
                }
            }
            Basis::J(f, k) => {
                if k > 0.0 {
                    1.0 / (k * -f)
                } else {
                    f64::INFINITY
                }
            }
        }
    }

    /// Bounds on its rate over `[a, b]`: `e^(f τ)` and `e^(-k τ)` are
    /// monotone, and `J' = ∫0^τ e^(f (τ - s)) e^(-k s) ds` lies between
    /// `e^(-k b) (1 - e^(f a)) / -f` and the least of `(1 - e^(f b)) / -f`
    /// and `φ_k(b)`; for a growing mode (`k < 0`, `e^(-k s)` rising from 1)
    /// between `(1 - e^(f a)) / -f` and the least of `e^(-k b) (1 - e^(f b))
    /// / -f` and `φ_k(b)`.
    fn rate_bounds(self, a: f64, b: f64) -> (f64, f64) {
        match self {
            Basis::Exp(f) => (f * (f * a).exp(), f * (f * b).exp()),
            Basis::Phi(k) if k < 0.0 => ((-k * a).exp(), (-k * b).exp()),
            Basis::Phi(k) => ((-k * b).exp(), (-k * a).exp()),
            Basis::J(f, k) if k < 0.0 => {
                let lo = -(f * a).exp_m1() / -f;
                let hi = ((-k * b).exp() * -(f * b).exp_m1() / -f).min(exp_integral(-k, b));
                (lo.max(0.0), hi)
            }
            Basis::J(f, k) => {
                let lo = (-k * b).exp() * -(f * a).exp_m1() / -f;
                let hi = (-(f * b).exp_m1() / -f).min(exp_integral(-k, b));
                (lo.max(0.0), hi)
            }
        }
    }

    /// Its rates: what sets the time scales of a search, the fastest and the
    /// slowest to settle (a growing mode never settles: it counts as 0).
    fn rates(self) -> (f64, f64) {
        match self {
            Basis::Exp(f) => (-f, -f),
            Basis::Phi(k) => (k.abs(), k.max(0.0)),
            Basis::J(f, k) => ((-f).max(k.abs()), (-f).min(k.max(0.0))),
        }
    }

    /// Its growth rate: `-k` for a growing mode, else 0.
    fn growth(self) -> f64 {
        match self {
            Basis::Exp(_) => 0.0,
            Basis::Phi(k) | Basis::J(_, k) => (-k).max(0.0),
        }
    }
}

/// `c0 + sum a B(τ)` over monotone [`Basis`] terms: a closed-form node less a
/// threshold under a rail of several modes, or the rail's own motion less a
/// level. Each term's range over an interval is its values at the ends, so
/// the sum's range there is bounded, and a search can skip what cannot hold a
/// crossing and solve by Newton where the sum is monotone.
pub struct ExpSum<'a> {
    pub c0: f64,
    pub terms: &'a [(f64, Basis)],
}

/// The work one crossing search may spend, evaluations of its sum and nodes
/// of its bisection ([`ExpSum::first_crossing_until`], and each sum of
/// [`RailModes::passages`]): a hundred times the most any search took over
/// the repository's tests, the fixtures and the cold sweeps (FIXHANG). A
/// search is otherwise bounded only by its own reasoning, and an instant
/// cannot end inside one: on cold 530 tpl 5 a sum whose terms overflowed to
/// NaN branched its bisection to depth 200 inside one rail event, and the
/// simulation froze where no guard of the kernel's could see it.
pub const SEARCH_WORK_LIMIT: u64 = 100 * SEARCH_WORK_MEASURED;
/// The most work one search took (FIXHANG, measured at 0.7.0): 1304 over
/// the Rust tests (a five-term merged search), 1294 over the fixtures under
/// every load option and the SAP-1 boards, 1295 over the cold sweeps (seeds
/// 1 to 600, every template, bench supply, battery and battery with thermal
/// records).
const SEARCH_WORK_MEASURED: u64 = 1304;

/// How a search that ran out of work fails the advance (`-4`, through
/// [`take_search_runaway`]).
pub const SEARCH_RUNAWAY: &str = "a crossing search ran out of work";

thread_local! {
    /// The work left to the search in flight, whether it asked for more,
    /// and whether one is in flight (an evaluation outside one is free).
    static SEARCH_LEFT: std::cell::Cell<(u64, bool, bool)> = const { std::cell::Cell::new((SEARCH_WORK_LIMIT, false, false)) };
    /// What a call starts with: [`SEARCH_WORK_LIMIT`] but in tests.
    static SEARCH_BUDGET: std::cell::Cell<u64> = const { std::cell::Cell::new(SEARCH_WORK_LIMIT) };
    /// A search that ran out since the kernel last looked.
    static SEARCH_OUT: std::cell::RefCell<Option<String>> = const { std::cell::RefCell::new(None) };
}

/// Test seam: the work a search may spend (`None`: the limit).
#[cfg(test)]
pub(crate) fn set_search_budget(n: Option<u64>) {
    SEARCH_BUDGET.with(|b| b.set(n.unwrap_or(SEARCH_WORK_LIMIT)));
}

/// A search that ran out of work since the last call, as the message the
/// advance fails with: the kernel takes it at the end of every delta cycle
/// and fails the advance as a failed solve, so a search that cannot finish
/// is never a silent "no crossing".
pub fn take_search_runaway() -> Option<String> {
    SEARCH_OUT.with(|o| o.borrow_mut().take())
}

/// CORE1R: fails the current call as a search runaway does (the kernel's
/// delta cycle, or the engine call outside one, takes it at its end), for a
/// device evaluation that cannot return an error. Its one caller, the Pico's
/// watchdog-reset decline, went with PICO2C-F (the RP2040 now resets). The
/// first failure raised in a call is kept.
pub fn raise_cycle_failure(message: String) {
    SEARCH_OUT.with(|o| {
        let mut o = o.borrow_mut();
        if o.is_none() {
            *o = Some(message);
        }
    });
}

/// Starts a search's count.
fn begin_search() {
    SEARCH_LEFT.with(|l| l.set((SEARCH_BUDGET.with(|b| b.get()), false, true)));
}

/// Ends it: whether it ran out.
fn end_search() -> bool {
    SEARCH_LEFT.with(|l| {
        let (left, out, _) = l.get();
        l.set((left, out, false));
        out
    })
}

/// Whether the search in flight has run out.
fn search_out() -> bool {
    SEARCH_LEFT.with(|l| l.get().1)
}

/// One unit of the search in flight's work (an evaluation of its sum, or a
/// node of its bisection), or `false` once it has run out: the first time,
/// with what it was searching, for the advance's failure.
fn spend(what: &ExpSum) -> bool {
    let (left, out, on) = SEARCH_LEFT.with(|l| l.get());
    if !on {
        return true;
    }
    if left > 0 {
        SEARCH_LEFT.with(|l| l.set((left - 1, false, true)));
        return true;
    }
    if !out {
        SEARCH_LEFT.with(|l| l.set((0, true, true)));
        let msg = format!("{SEARCH_RUNAWAY}: {} units of work on c0 = {:e}, terms {:?}", SEARCH_BUDGET.with(|b| b.get()), what.c0, what.terms);
        SEARCH_OUT.with(|o| *o.borrow_mut() = Some(msg));
    }
    false
}

/// The work the last search spent (tests).
#[cfg(test)]
pub(crate) fn search_work_used() -> u64 {
    SEARCH_BUDGET.with(|b| b.get()) - SEARCH_LEFT.with(|l| l.get().0)
}

impl ExpSum<'_> {
    /// The sum at `τ`, one unit of the search's work; NaN once the search
    /// has run out, which ends every branch of it.
    fn at(&self, tau: f64) -> f64 {
        if !spend(self) {
            return f64::NAN;
        }
        self.terms.iter().fold(self.c0, |acc, &(a, b)| acc + a * b.at(tau))
    }

    /// How far a sum with a growing mode can be followed: past `600 / g`
    /// for the fastest growth `g` its terms reach `e^600` (1e260), where
    /// they overflow, or cancel to NaN, long before a search could finish;
    /// infinity without one. No drive is followed so far: a growing CC rail
    /// leaves CC at its setpoint, a rail event that aims every partition
    /// again, long before (530/5: 8 ms at `k = -5.2 /s` against 115 s).
    pub fn growth_horizon(&self) -> f64 {
        let g = self.terms.iter().map(|&(_, b)| b.growth()).fold(0.0f64, f64::max);
        if g > 0.0 {
            600.0 / g
        } else {
            f64::INFINITY
        }
    }

    fn rate(&self, tau: f64) -> f64 {
        self.terms.iter().map(|&(a, b)| a * b.rate(tau)).sum()
    }

    /// The range of `dir` times the sum over `[a, b]` (`b` may be infinite).
    fn range(&self, dir: f64, a: f64, b: f64) -> (f64, f64) {
        let (mut lo, mut hi) = (dir * self.c0, dir * self.c0);
        for &(c, basis) in self.terms {
            let ya = dir * c * basis.at(a);
            let yb = dir * c * if b.is_finite() { basis.at(b) } else { basis.at_inf() };
            lo += ya.min(yb);
            hi += ya.max(yb);
        }
        (lo, hi)
    }

    /// The least rate of `dir` times the sum over `[a, b]`.
    fn least_rate(&self, dir: f64, a: f64, b: f64) -> f64 {
        self.terms.iter().map(|&(c, basis)| {
            let (lo, hi) = basis.rate_bounds(a, b);
            let c = dir * c;
            if c >= 0.0 { c * lo } else { c * hi }
        }).sum()
    }

    /// The first `τ > 0` at which the sum crosses 0 upward (`rising`) or
    /// downward: from strictly below to at or past 0, or the reverse. A sum
    /// already past 0 at `τ = 0` must first come back.
    ///
    /// Bounded term by term over a window, a node and a threshold that ride
    /// the same rail cancel only in the sum: a mode's line and the
    /// capacitor's response to it reach millions of volts each where their
    /// difference is millivolts, so no window but the narrowest excluded a
    /// root (F1r14: corpus 07 switch-on 3x its bar, 80 range bounds a
    /// search; on a coupled cell's path the windows' bisection branched
    /// without end, F1r15). Taken by rate ([`Merged`]), the sum's turning
    /// points are the zeros of an exponential polynomial, few and found in
    /// order, and the sum is monotone between them: each piece is one
    /// evaluation at its end and, where it holds the crossing, the same
    /// Newton to the last bit. A sum of more than [`MERGED_MAX`] rates is
    /// searched by windows.
    ///
    /// A sum with a growing mode is searched only to its
    /// [`Self::growth_horizon`], and a value that is not finite ends the
    /// branch that met it as no root established there: NaN compares false
    /// both ways, and a bisection that read it as "maybe" split both halves
    /// to depth 200 (cold 530 tpl 5, FIXHANG). A search that spends
    /// [`SEARCH_WORK_LIMIT`] units of work ends with `None` and fails the
    /// advance ([`take_search_runaway`]).
    pub fn first_crossing(&self, rising: bool) -> Option<f64> {
        self.first_crossing_until(rising, f64::INFINITY)
    }

    /// [`Self::first_crossing`] at or before `until`, or `None`: a drive
    /// that is aimed again by then (a draining cell's path, solved again
    /// within `RAIL_DRIFT_V` of its own motion) has no use for a later one,
    /// and its bounds over `[0, until]` dismiss most thresholds at once.
    pub fn first_crossing_until(&self, rising: bool, until: f64) -> Option<f64> {
        if self.stays_clear(until) {
            return None;
        }
        self.search_until(rising, until)
    }

    /// [`Self::first_crossing_until`] without asking first whether it can be
    /// ruled out: for a caller that asked [`Self::reach`] once for several
    /// sums of the same terms.
    pub fn search_until(&self, rising: bool, until: f64) -> Option<f64> {
        begin_search();
        // The windowed search runs to the growth horizon alone (infinity
        // without a growing mode) and its root is filtered by `until`
        // after, as before: its windows and their bounds, so its roots, are
        // then the release's to the bit.
        let horizon = self.growth_horizon();
        let found = match self.merged() {
            Some(m) => self.first_crossing_merged(&m, rising, until.min(horizon)),
            None => self.first_crossing_scan(rising, horizon).filter(|&t| t <= until),
        };
        let out = end_search();
        found.filter(|_| !out)
    }

    /// Whether the sum provably keeps its sign over `[0, until]`.
    fn stays_clear(&self, until: f64) -> bool {
        self.reach(until).is_some_and(|r| r.clears(self.c0))
    }

    /// What the terms are at 0 and can move by at most over `[0, until]`,
    /// from what each can there, with no exponential taken: `|e^(fτ) - 1| <=
    /// min(1, |f|τ)`, `φ_k(τ) <= min(τ, 1/k)`, and `J` is `φ_k` decayed at
    /// `f`, so at most `φ_k(τ) min(τ, 1/|f|)`. `None` for a growing mode or a
    /// value that is not finite, which prove nothing. Most searches on a
    /// supply that is solved again long before the crossing end at
    /// [`Reach::clears`].
    pub fn reach(&self, until: f64) -> Option<Reach> {
        let mut r = Reach { at0: 0.0, down: 0.0, up: 0.0, scale: 0.0 };
        for &(a, b) in self.terms {
            let within = |rate: f64| until.min(1.0 / rate);
            let moved = match b {
                Basis::Exp(f) if f < 0.0 => {
                    r.at0 += a;
                    r.scale += a.abs();
                    -a * (-f * until).min(1.0)
                }
                Basis::Phi(k) if k >= 0.0 => a * within(k),
                Basis::J(f, k) if f < 0.0 && k >= 0.0 => a * within(k) * within(-f),
                _ => return None,
            };
            if moved < 0.0 {
                r.down -= moved;
            } else {
                r.up += moved;
            }
            if moved.is_nan() {
                return None;
            }
        }
        Some(r)
    }

    /// The sum by rate: `c0 + sum d φ_λ(τ) + sum q ψ_λ(τ)`, `e^(fτ) = 1 + f
    /// φ_(-f)(τ)` and `J(f, k, τ) = (φ_(-f)(τ) - φ_k(τ)) / (f + k)`; a
    /// capacitor within `1e-6` of resonance with a mode (a weakly coupled
    /// partition's own mode of a coupled path sits on its own rate) takes
    /// the confluent form `ψ_λ(τ) = ∫0^τ s e^(-λs) ds` at their mean rate,
    /// whose difference from `J` is second order in their gap (below `1e-12`
    /// of the term), where the split form's coefficients would cancel past
    /// any precision.
    fn merged(&self) -> Option<Merged> {
        let mut m = Merged { c0: self.c0, n: 0, lam: [0.0; MERGED_MAX], d: [0.0; MERGED_MAX], q: [0.0; MERGED_MAX], conf: 0.0 };
        for &(a, b) in self.terms {
            match b {
                Basis::Exp(f) => {
                    if !(f < 0.0) {
                        return None;
                    }
                    m.c0 += a;
                    m.add(-f, a * f, 0.0)?;
                }
                // A growing mode is a rate `λ = k < 0`: the sign rule and the
                // turning points read it as any other (`exp_zeros` takes the
                // slowest factor out first), and the sum's limit is its fastest
                // growing term's (`Merged::limit`). Never resonant with a
                // capacitor (`f < 0 < -k`), its `J` always splits.
                Basis::Phi(k) => {
                    if !k.is_finite() {
                        return None;
                    }
                    m.add(k, a, 0.0)?;
                }
                Basis::J(f, k) => {
                    let s = f + k;
                    if !(f < 0.0 && k.is_finite()) {
                        return None;
                    }
                    if s.abs() > 1e-6 * (-f).max(k) {
                        let c = a / s;
                        m.add(-f, c, 0.0)?;
                        m.add(k, -c, 0.0)?;
                    } else {
                        let lam = 0.5 * (-f + k);
                        m.add(lam, 0.0, a)?;
                        m.conf += 1e-9 * (a / (lam * lam)).abs();
                    }
                }
            }
        }
        // Ascending rates, as the sign rule reads them.
        for i in 1..m.n {
            let mut j = i;
            while j > 0 && m.lam[j - 1] > m.lam[j] {
                m.lam.swap(j - 1, j);
                m.d.swap(j - 1, j);
                m.q.swap(j - 1, j);
                j -= 1;
            }
        }
        (m.c0.is_finite() && m.d[..m.n].iter().chain(&m.q[..m.n]).all(|d| d.is_finite())).then_some(m)
    }

    /// [`Self::first_crossing`] on the merged form `m`.
    fn first_crossing_merged(&self, m: &Merged, rising: bool, until: f64) -> Option<f64> {
        self.first_crossing_merged_sharing(m, rising, until, None)
    }

    /// [`Self::first_crossing`], sharing with other sums of the same terms
    /// (`c0` aside) the turning points `zeros` holds, or computing them into
    /// it: they depend on the terms' rates and weights alone.
    fn first_crossing_sharing(&self, rising: bool, zeros: &mut Option<Vec<f64>>) -> Option<f64> {
        begin_search();
        let horizon = self.growth_horizon();
        let found = match self.merged() {
            Some(m) => self.first_crossing_merged_sharing(&m, rising, horizon, Some(zeros)),
            None => self.first_crossing_scan(rising, horizon),
        };
        let out = end_search();
        found.filter(|_| !out)
    }

    /// `zeros` is `None` where no other sum shares them: they are then
    /// found for this one alone, with no copy kept.
    fn first_crossing_merged_sharing(&self, m: &Merged, rising: bool, until: f64, zeros: Option<&mut Option<Vec<f64>>>) -> Option<f64> {
        let dir = if rising { 1.0 } else { -1.0 };
        let (lo, hi, margin) = m.bounds(until);
        // Each term at `τ = 0` once, for the sum and its scale alike.
        let (mut at0, mut scale_terms) = (self.c0, 0.0);
        for &(a, b) in self.terms {
            let y = a * b.at(0.0);
            at0 += y;
            scale_terms += y.abs();
        }
        let g0 = dir * at0;
        let scale = self.c0.abs() + scale_terms;
        let eps = 64.0 * f64::EPSILON * scale;
        let (least, most) = if dir > 0.0 { (lo, hi) } else { (-hi, -lo) };
        // Never reaching 0, or (already past it) never coming back.
        if (g0 < 0.0 && most < -margin) || (g0 >= 0.0 && least > -eps + margin) {
            return None;
        }
        let mut turns = match zeros {
            Some(Some(z)) => z.clone(),
            Some(shared) => {
                let mut z = Vec::new();
                exp_zeros(&m.lam[..m.n], &m.d[..m.n], &m.q[..m.n], &mut z);
                *shared = Some(z.clone());
                z
            }
            None => {
                let mut z = Vec::new();
                exp_zeros(&m.lam[..m.n], &m.d[..m.n], &m.q[..m.n], &mut z);
                z
            }
        };
        let slow = m.lam[..m.n].iter().copied().filter(|&l| l > 0.0).fold(f64::INFINITY, f64::min);
        // Past every rate's decay below the smallest double the sum is its
        // line: a turn there is the merged form's own rounding. A turn past
        // `until` stays: it says the sum is still monotone at `until`, and
        // not yet on its way to its limit (`reach_pieces`). With a growing
        // mode the sum past the decays is no line, and every turn stays.
        let growing = m.lam[..m.n].iter().any(|&l| l < 0.0);
        turns.retain(|&t| growing || t * slow < 745.0);
        let fast = m.lam[..m.n].iter().map(|l| l.abs()).fold(0.0f64, f64::max);
        let start = if g0 < 0.0 {
            0.0
        } else {
            // As the windowed search: the first point the reversed sum is
            // past 0 by more than the sum rounds there.
            let shifted = ExpSum { c0: self.c0 + dir * eps, terms: self.terms };
            let t = shifted.reach_pieces(-dir * (m.limit() + dir * eps), &turns, -dir, 0.0, -(g0 + eps), slow, fast, until)?;
            if !(dir * self.at(t) < 0.0) {
                let t1 = t.next_up();
                if !(dir * self.at(t1) < 0.0) {
                    return None;
                }
                t1
            } else {
                t
            }
        };
        let gs = dir * self.at(start);
        self.reach_pieces(dir * m.limit(), &turns, dir, start, gs, slow, fast, until)
    }

    /// The first `τ >= a` at which `dir` times the sum is at or past 0, given
    /// it is `ga < 0` at `a`, on a sum monotone between its turning points
    /// `turns` (ascending) and tending to `dir * lim` (`lim` here already
    /// times `dir`). Past the last turn it is monotone to its limit: windows
    /// doubling from the fastest rate's time find a finite end, and past
    /// every rate's settling (`64 / slow`) the sum is its limit. Nothing
    /// past `until` is searched: a turn past it leaves the sum monotone on
    /// `[a, until]`, whose end alone says whether it reaches 0 there. (Its
    /// limit does not: the sum may rise to the turn and fall away after it,
    /// as a 555's capacitor charging to its threshold on a draining cell's
    /// coupled path, whose falling line turns it back long after, CLK.)
    #[allow(clippy::too_many_arguments)]
    fn reach_pieces(&self, lim: f64, turns: &[f64], dir: f64, a: f64, ga: f64, slow: f64, fast: f64, until: f64) -> Option<f64> {
        // Where the sum is certainly short of 0 (`falls_short`) it is not
        // evaluated: `ga` is then `None`, and taken only once the piece from
        // `a` is found to hold the crossing.
        let (mut a, mut ga) = (a, Some(ga));
        let within = |a: f64, ga: Option<f64>, b: f64, gb: f64| self.newton(dir, a, b, ga.unwrap_or_else(|| dir * self.at(a)), gb);
        // A value that is not finite establishes no root, and nothing past
        // it can be evaluated either.
        for &c in turns {
            if !(c > a) {
                continue;
            }
            if c >= until {
                let gu = dir * self.at(until);
                return (gu >= 0.0 && gu.is_finite()).then(|| within(a, ga, until, gu));
            }
            if self.falls_short(dir, c) {
                (a, ga) = (c, None);
                continue;
            }
            let gc = dir * self.at(c);
            if !gc.is_finite() {
                return None;
            }
            if gc >= 0.0 {
                return Some(within(a, ga, c, gc));
            }
            (a, ga) = (c, Some(gc));
        }
        if !(lim > 0.0) {
            return None;
        }
        let horizon = if slow.is_finite() { a + 128.0 / slow } else { f64::INFINITY };
        let mut w = if fast > 0.0 { 1.0 / fast } else { 1e-9 }.max(a * 1e-3);
        let clear = self.clear_until(dir);
        for _ in 0..2200 {
            let b = (a + w).min(until);
            if !(b > a && b.is_finite()) || (a > horizon && lim.is_finite()) {
                return None;
            }
            let gb = if b < clear || self.falls_short(dir, b) {
                None
            } else {
                let gb = dir * self.at(b);
                if !gb.is_finite() {
                    return None;
                }
                if gb >= 0.0 {
                    return Some(within(a, ga, b, gb));
                }
                Some(gb)
            };
            if b == until {
                return None;
            }
            (a, ga) = (b, gb);
            w *= 2.0;
        }
        None
    }

    /// How long `dir` times a sum of `φ_k` alone (a rail's path) is certainly
    /// below 0: what it is short of it now, over every rate that takes it
    /// there, none of which grows. 0 where that says nothing.
    fn clear_until(&self, dir: f64) -> f64 {
        let mut rate = 0.0;
        for &(a, b) in self.terms {
            match b {
                Basis::Phi(k) if k >= 0.0 => rate += (dir * a).max(0.0),
                _ => return 0.0,
            }
        }
        -dir * self.c0 / rate * (1.0 - 1e-9)
    }

    /// Whether `dir` times the sum at `tau` is certainly below 0, by more than
    /// it rounds there, from bounds that take no exponential: `x = kτ >= 0`
    /// has `1 / (1 + x) <= φ_k(τ) / τ <= min(1 / (1 + x / 2), 1 / x)`, `e^(-x)`
    /// lies between `max(1 - x, 0)` and `1 / (1 + x)`, and `J(f, k, τ)` between
    /// 0 and `φ_k(τ) min(τ, 1 / |f|)`. A growing mode proves nothing.
    fn falls_short(&self, dir: f64, tau: f64) -> bool {
        let (mut most, mut scale) = (dir * self.c0, self.c0.abs());
        for &(a, b) in self.terms {
            let phi = |k: f64| (tau / (1.0 + 0.5 * k * tau)).min(1.0 / k);
            let (lo, hi) = match b {
                Basis::Phi(k) if k >= 0.0 => (tau / (1.0 + k * tau), phi(k)),
                Basis::Exp(f) if f < 0.0 => ((1.0 + f * tau).max(0.0), 1.0 / (1.0 - f * tau)),
                Basis::J(f, k) if f < 0.0 && k >= 0.0 => (0.0, phi(k) * tau.min(-1.0 / f)),
                _ => return false,
            };
            let c = dir * a;
            most += if c >= 0.0 { c * hi } else { c * lo };
            scale += a.abs() * hi;
        }
        let short = most < -1e-12 * scale;
        debug_assert!(!short || dir * self.terms.iter().fold(self.c0, |acc, &(a, b)| acc + a * b.at(tau)) < 0.0, "{} {:?} reaches 0 by {tau:e}", self.c0, self.terms);
        short
    }

    /// The windowed search: windows doubling from a thousandth of the
    /// fastest rate's time, each skipped where its range stays below 0, a
    /// window that may hold a root bisected until its range excludes one or
    /// the sum is monotone there; nothing past `until` (a growing mode's
    /// [`Self::growth_horizon`]) is searched.
    fn first_crossing_scan(&self, rising: bool, until: f64) -> Option<f64> {
        let dir = if rising { 1.0 } else { -1.0 };
        let (mut fast, mut slow) = (0.0f64, f64::INFINITY);
        for &(_, b) in self.terms {
            let (hi, lo) = b.rates();
            fast = fast.max(hi);
            slow = slow.min(lo);
        }
        let h0 = if fast > 0.0 { 1e-3 / fast } else { 1e-9 };
        let g0 = dir * self.at(0.0);
        if g0.is_nan() {
            return None;
        }
        let start = if g0 < 0.0 {
            0.0
        } else {
            // Below first: the first point the reversed sum is clearly past 0,
            // by more than the sum rounds there, so the root it has just come
            // through is no crossing back of its own last bits.
            let scale = self.c0.abs() + self.terms.iter().map(|&(a, b)| (a * b.at(0.0)).abs()).sum::<f64>();
            let eps = 64.0 * f64::EPSILON * scale;
            let shifted = ExpSum { c0: self.c0 + dir * eps, terms: self.terms };
            let t = shifted.reach_windows(-dir, 0.0, -(g0 + eps), h0, slow, until)?;
            if !(dir * self.at(t) < 0.0) {
                let t1 = t.next_up();
                if !(dir * self.at(t1) < 0.0) {
                    return None;
                }
                t1
            } else {
                t
            }
        };
        let gs = dir * self.at(start);
        self.reach_windows(dir, start, gs, h0, slow, until)
    }

    /// The first `τ >= a` at which `dir` times the sum is at or past 0, given
    /// it is `ga < 0` at `a`: windows doubling from `h0`, each skipped where
    /// its range stays below 0, until the sum's range from there on can
    /// never reach it, or up to `until`. A range that is not finite says
    /// nothing either way, and a value that is not finite ends the search:
    /// the sum can be followed no further.
    fn reach_windows(&self, dir: f64, a: f64, ga: f64, h0: f64, slow: f64, until: f64) -> Option<f64> {
        let (mut a, mut ga, mut w) = (a, ga, h0.max(a * 1e-3));
        for _ in 0..4000 {
            if !ga.is_finite() || !(a < until) || search_out() {
                return None;
            }
            if self.range(dir, a, until).1 < 0.0 {
                return None;
            }
            let b = (a + w).min(until);
            if !(b > a && b.is_finite()) {
                return None;
            }
            if self.range(dir, a, b).1 >= 0.0 {
                if let Some(t) = self.first_in(dir, a, b, ga, 0) {
                    return Some(t);
                }
            }
            ga = dir * self.at(b);
            a = b;
            w *= 2.0;
            // Past every mode's settling the window may jump to infinity's
            // own bound, which the next pass reads.
            if slow > 0.0 && a > 64.0 / slow && w < a {
                w = a;
            }
        }
        None
    }

    /// The first point of `[a, b]` at which `dir` times the sum is at or past
    /// 0, given it is `ga < 0` at `a`, or `None`. A range or a midpoint that
    /// is not finite establishes no root in its half: NaN read as "maybe" in
    /// both halves split every window to depth 200 (cold 530 tpl 5), and a
    /// value that cannot be evaluated at the midpoint cannot be past it
    /// either, so only the half before it is searched.
    fn first_in(&self, dir: f64, a: f64, b: f64, ga: f64, depth: u32) -> Option<f64> {
        if !spend(self) {
            return None;
        }
        let hi = self.range(dir, a, b).1;
        if !(hi >= 0.0) {
            return None;
        }
        let mid = a + 0.5 * (b - a);
        if !(mid > a && mid < b) || depth > 200 {
            return (dir * self.at(b) >= 0.0).then_some(b);
        }
        if self.least_rate(dir, a, b) > 0.0 {
            let gb = dir * self.at(b);
            return (gb >= 0.0 && gb.is_finite()).then(|| self.newton(dir, a, b, ga, gb));
        }
        let gm = dir * self.at(mid);
        if !gm.is_finite() {
            return self.first_in(dir, a, mid, ga, depth + 1);
        }
        if gm >= 0.0 {
            return Some(self.first_in(dir, a, mid, ga, depth + 1).unwrap_or(mid));
        }
        self.first_in(dir, a, mid, ga, depth + 1).or_else(|| self.first_in(dir, mid, b, gm, depth + 1))
    }

    /// The root of `dir` times the sum, increasing on `[a, b]` from `ga < 0`
    /// to `gb >= 0`: Newton kept inside the bracket, to the last bit. Its 200
    /// passes may run out with the bracket still open: Newton meets the root
    /// from below, where the sum reads a hair under 0 over hundreds of
    /// doubles (a dead transient's last `1e-122`, under terms that cancel to
    /// exactly 0), and walks them one at a time while `hi` is still the first
    /// guess, far off (SHIPV-D A1: a root at 0.608 ms answered as 18.03 ms).
    /// [`Self::close`] then finishes it. Met from above, the walk's `hi` is
    /// already inside the sum's own rounding of the root and is kept.
    fn newton(&self, dir: f64, a: f64, b: f64, ga: f64, gb: f64) -> f64 {
        let (mut lo, mut hi) = (a, b);
        let mut t = if gb > ga { a + (b - a) * (-ga / (gb - ga)) } else { a + 0.5 * (b - a) };
        // Whether the passes ran out, and the last one's side and state.
        let (mut open, mut below, mut walking) = (true, false, false);
        for _ in 0..200 {
            if !(t > lo && t < hi) {
                t = lo + 0.5 * (hi - lo);
                if !(t > lo && t < hi) {
                    open = false;
                    break;
                }
            }
            let g = dir * self.at(t);
            if g >= 0.0 {
                hi = t;
            } else {
                lo = t;
            }
            below = !(g >= 0.0);
            let d = dir * self.rate(t);
            let next = if d > 0.0 { t - g / d } else { f64::NAN };
            // A rate at or below 0 (at a turn, where the rate rounds either
            // way, or past it) gives no step: NaN, which is no meeting with
            // the root, and the bracket is bisected. Read as met, it walked
            // the bracket's top down one bit at a time and answered the turn
            // (FIXHANG's property, a sum with a slow growing mode).
            let met = (next - t).abs() <= 4.0 * f64::EPSILON * t.abs();
            walking = met;
            t = if next > lo && next < hi && next != t {
                next
            } else if !met {
                // Thrown out of a wide bracket (a flat stretch near a turn of
                // the merged search's pieces): bisect.
                lo + 0.5 * (hi - lo)
            } else if g >= 0.0 {
                // Newton has met the root: walk the bracket's last bits.
                t.next_down()
            } else {
                t.next_up()
            };
        }
        if open && !(walking && !below) {
            return self.close(dir, lo, hi);
        }
        hi
    }

    /// The first double of `(lo, hi]` at which `dir` times the sum is at or
    /// past 0, given it is below 0 at `lo` and at or past it at `hi`, for a
    /// root expected near `lo`: steps doubling from `lo`'s own last bit
    /// bracket it, and halving closes the bracket.
    fn close(&self, dir: f64, lo: f64, hi: f64) -> f64 {
        let (mut lo, mut hi) = (lo, hi);
        let mut step = lo.next_up() - lo;
        for _ in 0..2200 {
            let p = lo + step;
            if !(p > lo && p < hi) {
                break;
            }
            if dir * self.at(p) >= 0.0 {
                hi = p;
                break;
            }
            lo = p;
            step *= 2.0;
        }
        for _ in 0..2200 {
            let mid = lo + 0.5 * (hi - lo);
            if !(mid > lo && mid < hi) {
                break;
            }
            if dir * self.at(mid) >= 0.0 {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        hi
    }
}

/// [`ExpSum::reach`]: the terms at 0, how far down and up they can move, and
/// their scale.
#[derive(Debug, Clone, Copy)]
pub struct Reach {
    at0: f64,
    down: f64,
    up: f64,
    scale: f64,
}

impl Reach {
    /// Whether `c0` and the terms together provably keep their sign, clear by
    /// far more than the search's own rounding.
    pub fn clears(&self, c0: f64) -> bool {
        let at0 = c0 + self.at0;
        let room = if at0 < 0.0 { self.up } else { self.down };
        at0.abs() > room * (1.0 + 1e-8) + 1e-12 * (c0.abs() + self.scale)
    }
}

/// How many distinct rates [`Merged`] holds.
const MERGED_MAX: usize = 16;

/// An [`ExpSum`] by rate: `c0 + sum d φ_λ(τ) + sum q ψ_λ(τ)` over distinct
/// `λ >= 0`, ascending. Its rate `g' = sum (d + q τ) e^(-λτ)` is an
/// exponential polynomial, and the sum is monotone between its zeros
/// ([`exp_zeros`]). The form serves for that structure and for bounds; the
/// sum itself is always evaluated term by term, as [`ExpSum::at`] does.
struct Merged {
    c0: f64,
    n: usize,
    lam: [f64; MERGED_MAX],
    d: [f64; MERGED_MAX],
    q: [f64; MERGED_MAX],
    /// What the confluent forms leave of `J`, at most.
    conf: f64,
}

impl Merged {
    /// Adds `d φ_lam + q ψ_lam`. A rate within `1e-6` of one already held is
    /// taken as that one to first order, `φ_(λ+δ) = φ_λ - δ ψ_λ`: rates a
    /// hair apart (a partition's own mode beside its own rate) would
    /// otherwise turn the sum where every term has long decayed, `1 / δ` on.
    fn add(&mut self, lam: f64, d: f64, q: f64) -> Option<()> {
        if let Some(i) = self.lam[..self.n].iter().position(|&l| l == lam) {
            self.d[i] += d;
            self.q[i] += q;
            return Some(());
        }
        if let Some(i) = self.lam[..self.n].iter().position(|&l| (l - lam).abs() <= 1e-6 * l.max(lam)) {
            let delta = lam - self.lam[i];
            self.d[i] += d;
            self.q[i] += q - d * delta;
            let l = self.lam[i];
            self.conf += 1e-11 * (d / l).abs() + 1e-5 * (q / (l * l)).abs();
            return Some(());
        }
        if self.n == MERGED_MAX {
            return None;
        }
        self.lam[self.n] = lam;
        self.d[self.n] = d;
        self.q[self.n] = q;
        self.n += 1;
        Some(())
    }

    /// Each rate's share at `τ` without bound: `d / λ + q / λ²`, or an
    /// infinity of its sign at `λ = 0`.
    fn end(&self, i: usize) -> f64 {
        let (l, d, q) = (self.lam[i], self.d[i], self.q[i]);
        if l > 0.0 {
            d / l + q / (l * l)
        } else if q != 0.0 {
            q * f64::INFINITY
        } else if d != 0.0 {
            d * f64::INFINITY
        } else {
            0.0
        }
    }

    /// The sum's limit as `τ` grows without bound: with a rate at or below
    /// 0 its slowest (ascending, the first) that is held, which outgrows
    /// every other, else the sum of the shares.
    fn limit(&self) -> f64 {
        if let Some(i) = (0..self.n).find(|&i| self.lam[i] <= 0.0 && (self.d[i] != 0.0 || self.q[i] != 0.0)) {
            return self.end(i);
        }
        (0..self.n).fold(self.c0, |s, i| s + self.end(i))
    }

    /// The sum's range over `[0, until]`, each `φ_λ` in `[0, φ_λ(until)]` and
    /// `ψ_λ` in `[0, ψ_λ(until)]` (`1 / λ` and `1 / λ²` without end), and
    /// how far that rounds: what a resonant pair's large coefficients cancel
    /// to, at 64 ulps of their scale, and what the confluent forms leave out.
    fn bounds(&self, until: f64) -> (f64, f64, f64) {
        let (mut lo, mut hi, mut mag) = (self.c0, self.c0, self.c0.abs());
        for i in 0..self.n {
            let (l, d, q) = (self.lam[i], self.d[i], self.q[i]);
            let (dd, qq) = if until.is_finite() {
                (d * exp_integral(-l, until), q * ramp_response(-l, l, until))
            } else if l > 0.0 {
                (d / l, q / (l * l))
            } else {
                (d * f64::INFINITY, q * f64::INFINITY)
            };
            for part in [dd, qq] {
                if part.is_nan() {
                    continue;
                }
                lo += part.min(0.0);
                hi += part.max(0.0);
                if l > 0.0 {
                    mag += part.abs();
                }
            }
        }
        (lo, hi, 64.0 * f64::EPSILON * mag + self.conf)
    }
}

/// The zeros in `(0, ∞)` of `p(τ) = sum (a + b τ) e^(-μτ)` over distinct
/// ascending `mu`, ascending, appended to `out`. `e^(μ0 τ) p` is monotone
/// between the zeros of its own derivative, which has one degree fewer in
/// all (Rolle), found first; a derivative whose coefficients share a sign
/// has none, and an exponential sum with one sign change among its
/// coefficients has one zero at most (Descartes), so neither recurses.
fn exp_zeros(mu: &[f64], a: &[f64], b: &[f64], out: &mut Vec<f64>) {
    let (mut m, mut ka, mut kb, mut n) = ([0.0; MERGED_MAX], [0.0; MERGED_MAX], [0.0; MERGED_MAX], 0);
    for i in 0..mu.len() {
        if a[i] != 0.0 || b[i] != 0.0 {
            m[n] = mu[i];
            ka[n] = a[i];
            kb[n] = b[i];
            n += 1;
        }
    }
    if n == 0 {
        return;
    }
    if n == 1 {
        if kb[0] != 0.0 {
            let t = -ka[0] / kb[0];
            if t > 0.0 && t.is_finite() {
                out.push(t);
            }
        }
        return;
    }
    let all = |pos: bool| (0..n).all(|i| if pos { ka[i] >= 0.0 && kb[i] >= 0.0 } else { ka[i] <= 0.0 && kb[i] <= 0.0 });
    if all(true) || all(false) {
        return;
    }
    let plain = kb[..n].iter().all(|&x| x == 0.0);
    let changes = (1..n).filter(|&i| (ka[i] > 0.0) != (ka[i - 1] > 0.0)).count();
    // `p e^(μ0 τ) = sum (a + b τ) e^(-ν τ)`, `ν = μ - μ0`, and its derivative.
    let (mut nu, mut da, mut db) = ([0.0; MERGED_MAX], [0.0; MERGED_MAX], [0.0; MERGED_MAX]);
    for i in 0..n {
        nu[i] = m[i] - m[0];
        da[i] = kb[i] - nu[i] * ka[i];
        db[i] = -nu[i] * kb[i];
    }
    // `ν` of the first is 0, its exponential 1. Most of a search is these.
    let p = |t: f64| (1..n).fold(0.0 + (ka[0] + kb[0] * t), |acc, i| acc + (ka[i] + kb[i] * t) * (-nu[i] * t).exp());
    let both = |t: f64| {
        (1..n).fold((0.0 + (ka[0] + kb[0] * t), 0.0 + (da[0] + db[0] * t)), |(v, d), i| {
            let e = (-nu[i] * t).exp();
            (v + (ka[i] + kb[i] * t) * e, d + (da[i] + db[i] * t) * e)
        })
    };
    let mut turns = Vec::new();
    if !(plain && changes <= 1) {
        exp_zeros(&nu[..n], &da[..n], &db[..n], &mut turns);
    }
    let p_inf = if kb[0] != 0.0 { kb[0] * f64::INFINITY } else { ka[0] };
    let (mut lo, mut pa) = (0.0, ka[..n].iter().fold(0.0, |acc, a| acc + a));
    for i in 0..=turns.len() {
        let (b, pb) = if i < turns.len() { (turns[i], p(turns[i])) } else { (f64::INFINITY, p_inf) };
        if (pa < 0.0 && pb > 0.0) || (pa > 0.0 && pb < 0.0) {
            // A finite end on the last piece: windows doubling from the
            // fastest decay's time.
            let (mut b, mut pb) = (b, pb);
            if !b.is_finite() {
                let mut w = if nu[n - 1] > 0.0 { 1.0 / nu[n - 1] } else { 1.0 };
                for _ in 0..2200 {
                    b = lo + w;
                    pb = p(b);
                    if !b.is_finite() || pb == 0.0 || (pb > 0.0) != (pa > 0.0) {
                        break;
                    }
                    w *= 2.0;
                }
            }
            if b.is_finite() && (pb == 0.0 || (pb > 0.0) != (pa > 0.0)) {
                out.push(bracketed_root(&both, lo, b, pa));
            }
        }
        if !b.is_finite() {
            break;
        }
        lo = b;
        pa = pb;
    }
}

/// The turning points in `(0, ∞)` of a rail path `sum s φ_k(τ)` over its
/// modes `(k, s)`, ascending: the zeros of its slope `sum s e^(-kτ)`. `None`
/// for a path of more rates than [`exp_zeros`] takes.
pub(crate) fn path_turns(modes: impl Iterator<Item = (f64, f64)>) -> Option<Vec<f64>> {
    let mut m = Merged { c0: 0.0, n: 0, lam: [0.0; MERGED_MAX], d: [0.0; MERGED_MAX], q: [0.0; MERGED_MAX], conf: 0.0 };
    for (k, s) in modes {
        if !(k >= 0.0 && k.is_finite() && s.is_finite()) {
            return None;
        }
        m.add(k, s, 0.0)?;
    }
    for i in 1..m.n {
        let mut j = i;
        while j > 0 && m.lam[j - 1] > m.lam[j] {
            m.lam.swap(j - 1, j);
            m.d.swap(j - 1, j);
            j -= 1;
        }
    }
    let mut out = Vec::new();
    exp_zeros(&m.lam[..m.n], &m.d[..m.n], &m.q[..m.n], &mut out);
    Some(out)
}

/// The root of `p` in `[a, b]`, `p(a) = pa` and `p(b)` of the other sign (or
/// 0): Newton kept inside the bracket, to a few ulps. `both` gives `p` and its
/// derivative.
fn bracketed_root(both: &dyn Fn(f64) -> (f64, f64), a: f64, b: f64, pa: f64) -> f64 {
    let up = pa < 0.0;
    let (mut lo, mut hi) = (a, b);
    let mut t = a + 0.5 * (b - a);
    for _ in 0..200 {
        if !(t > lo && t < hi) {
            t = lo + 0.5 * (hi - lo);
            if !(t > lo && t < hi) {
                break;
            }
        }
        let (v, d) = both(t);
        if (v >= 0.0) == up {
            hi = t;
        } else {
            lo = t;
        }
        let next = if d != 0.0 { t - v / d } else { f64::NAN };
        if (next - t).abs() <= 4.0 * f64::EPSILON * t.abs() {
            return t;
        }
        t = next;
    }
    lo + 0.5 * (hi - lo)
}

/// `J'(f, k, τ) = ∫0^τ e^(f (τ - s)) e^(-k s) ds`, the rate of
/// [`ramp_response`], with no growing factor.
pub fn ramp_rate(f: f64, k: f64, tau: f64) -> f64 {
    let d = f + k;
    if d > 0.0 {
        (f * tau).exp() * exp_integral(-d, tau)
    } else {
        (-k * tau).exp() * exp_integral(d, tau)
    }
}

/// The first `τ` in `(0, horizon]` at which `g(τ) = c0 + ce e^(f τ) + cl τ +
/// cj J(f, 0, τ)` crosses 0 upward (`rising`) or downward, for `f < 0`: a
/// node of a partition on a draining cell, its capacitor following the
/// drain's line (`CellDrive`), which holds until the rail's next event,
/// within `horizon`. Each term is monotone, so the sum's range over the
/// horizon is its ends' and most thresholds are dismissed on two values. `g'
/// = (ce f + cj / f) e^(f τ) + (cl - cj / f)` is affine in `e^(f τ)`, so `g`
/// has at most one extremum, found in closed form; each monotone piece with
/// a sign change is solved by Newton kept inside it, from the root the
/// line-free sum would have, until its step is a few ulps.
pub fn line_crossing(c0: f64, ce: f64, cl: f64, cj: f64, f: f64, rising: bool, horizon: f64) -> Option<f64> {
    if !(f < 0.0 && horizon > 0.0 && horizon.is_finite()) {
        return None;
    }
    let dir = if rising { 1.0 } else { -1.0 };
    let g = |t: f64| dir * (c0 + ce * (f * t).exp() + cl * t + cj * ramp_response(f, 0.0, t));
    let dg = |t: f64| dir * ((ce * f + cj / f) * (f * t).exp() + (cl - cj / f));
    let (e_h, j_h) = ((f * horizon).exp(), ramp_response(f, 0.0, horizon));
    let (g_0, g_h) = (dir * (c0 + ce), dir * (c0 + ce * e_h + cl * horizon + cj * j_h));
    let most = dir * c0 + (dir * ce).max(dir * ce * e_h) + (dir * cl * horizon).max(0.0) + (dir * cj * j_h).max(0.0);
    let least = dir * c0 + (dir * ce).min(dir * ce * e_h) + (dir * cl * horizon).min(0.0) + (dir * cj * j_h).min(0.0);
    if most < 0.0 || least >= 0.0 {
        return None;
    }
    let (p, l) = (ce * f + cj / f, cl - cj / f);
    // The extremum, where `e^(f τ) = -l / p` lies in (0, 1), inside the
    // horizon.
    let ext = if p != 0.0 {
        let e = -l / p;
        (e > e_h && e < 1.0).then(|| e.ln() / f)
    } else {
        None
    };
    // A guess at the root: the line-free exponential's.
    let guess = {
        let r = -c0 / ce;
        (ce != 0.0 && r > 0.0 && r < 1.0).then(|| r.ln() / f)
    };
    let mut pieces = [(0.0, g_0, horizon, g_h), (horizon, g_h, horizon, g_h)];
    if let Some(x) = ext {
        let gx = g(x);
        pieces = [(0.0, g_0, x, gx), (x, gx, horizon, g_h)];
    }
    for &(a, ga, b, gb) in &pieces {
        if !(ga < 0.0 && gb >= 0.0) {
            continue;
        }
        // Increasing here: Newton from the guess, kept inside the bracket.
        let (mut lo, mut hi) = (a, b);
        let mut t = guess.filter(|&t| t > a && t < b).unwrap_or(a + (b - a) * (-ga / (gb - ga)));
        for _ in 0..200 {
            if !(t > lo && t < hi) {
                t = lo + 0.5 * (hi - lo);
                if !(t > lo && t < hi) {
                    break;
                }
            }
            let v = g(t);
            if v >= 0.0 {
                hi = t;
            } else {
                lo = t;
            }
            let d = dg(t);
            let next = if d > 0.0 { t - v / d } else { f64::NAN };
            if (next - t).abs() <= 4.0 * f64::EPSILON * t {
                return Some(if v >= 0.0 { t } else { next.max(t.next_up()).min(hi) });
            }
            t = if next > lo && next < hi { next } else { lo + 0.5 * (hi - lo) };
        }
        return Some(hi);
    }
    None
}

/// The rail's instant state, small enough to save whole at the start of
/// every rollback window (Rails point 8).
#[derive(Debug, Clone, PartialEq)]
pub struct RailState {
    pub u: f64,
    pub u_scan: f64,
    /// The rail a move's actions last ran on (Rails point 3, "Rail moves"):
    /// what the hub nodes, the closed forms' aims and the rail capacitors
    /// were published or aimed at. Equal to `u` with coalescing off.
    pub u_act: f64,
    /// The `Rail` event scheduled when the actions last ran: the closed
    /// forms aimed then searched their crossings only that far (a draining
    /// cell's `cell_until`, a coupling band's expiry), so while the actions
    /// are held the rail solves again by then.
    pub act_until: f64,
    /// The cell's coupled path and drive the closed forms were last aimed on
    /// together (at an action, or a re-aim of what the path drives): a held
    /// move must leave the path within the budget of this one, not only the
    /// rail's value (`path_gap`).
    pub act_path: Option<CapSeg>,
    pub act_cell: Option<CellDrive>,
    pub reg: Regime,
    pub battery: BatteryState,
    /// The instant SoC was last advanced to.
    pub t_last: f64,
    /// The draw of the static, stepped and direct terms, held from the last
    /// rail solve (the SoC integral, Rails point 6).
    pub held_i: f64,
    /// The closed-form terms at the last rail solve.
    pub held_cf: Vec<CfTerm>,
    /// BATRAIL7: on a cell's rail, each stepped hub partition's part of
    /// `held_i`, `(partition, draw at the solved rail, dI/du)`: the SoC
    /// integral charges it until the partition's step commits, and then its
    /// own integrator's charge over the step in its place (`owed`).
    pub held_parts: Vec<(usize, f64, f64)>,
    /// BATRAIL7: the charge each stepped hub partition's held part put on the
    /// SoC integral since its step started, `(partition, charge)`: a commit's
    /// bill (`SteppedSolver::take_hub_bills`) replaces it.
    pub owed: Vec<(usize, f64)>,
    /// The pending `Rail` event's version (Rails point 4).
    pub version: u64,
    pub event_t: Option<f64>,
    /// While a PSU with a rail capacitor is in CC.
    pub cap_seg: Option<CapSeg>,
    /// While the hub is a draining cell: how its closed-form hub partitions
    /// follow its rail until the next solve.
    pub cell: Option<CellDrive>,
    /// While the hub is a draining cell whose closed-form hub partitions
    /// advance on their coupled path (`cell_modes`, ruling R16 (B)): the
    /// rail's path from the last solve, which they follow as they follow a CC
    /// rail capacitor's segment.
    pub cell_path: Option<CapSeg>,
    /// The latest instant the rail solves again on that path: its first
    /// passage of `RAIL_DRIFT_V` either way, which its watch caps.
    pub cell_until: f64,
    /// The drift cap the last solve set on the coupled path (R121).
    pub cad_d: f64,
    /// The drain line `(t0, rho)` at the solve before the last, whose change
    /// bounds how long the line may be held straight (R121, R105 C2).
    pub cad_rho_prev: Option<(f64, f64)>,
    /// The latest instant the held line allows (absolute; infinite without
    /// a line history).
    pub cad_t: f64,
    /// BANDQ1 (release blocker 51, ruling (b)): a battery rail that nothing
    /// models between its solves (no rail capacitor segment, no coupled cell
    /// path, no stepped hub partition) is read on its straight line from the
    /// last solve, `(t0, u0, rate)`: `u0` the rail as solved at `t0`, `rate`
    /// the drain's `du/dsoc dsoc/dt` at the draws held there. Readings only:
    /// the 10 uV band still schedules the solves.
    pub line: Option<(f64, f64, f64)>,
    /// The latest instant that line stays within its bound of the true rail
    /// (`rails::line_bound_until`); infinite when the band comes first.
    pub line_until: f64,
    /// Running sums over the static and stepped contributions: `sum (i - g
    /// u_p)` and `sum g`, and how many updates since the last recompute.
    pub a_run: f64,
    pub g_run: f64,
    pub updates: u64,
    /// A settle pass reads and clears this (Sources point 4).
    pub settle_changed: bool,
    /// The power-gate ping-pong across instants (HG1): how many `Rail`
    /// events in a row flipped the rail ICs' power gates, each back to the
    /// gates the one before it flipped from (at the second, W1c point 1a's
    /// hold procedure runs), and the gates before the last of them.
    pub gate_flips: u32,
    pub gates_before: Vec<bool>,
    /// The gates the last of those flips left, and how many of a stepped
    /// hub partition's own steps on a rail capacitor's segment have flipped
    /// nothing since (ruling R82 (B'): they leave the run standing,
    /// `CHASE_REGROWTH` at most).
    pub gates_after: Vec<bool>,
    pub quiet_steps: u32,
    /// The rail ICs (device indices) held off on a CC rail capacitor's
    /// segment, each with the draw its being powered adds, `dir` signed, from
    /// the hold's probes (ruling R44 (a)): such a chip is released only where,
    /// powered at its edge, it would still let the segment rise.
    pub held_draw: Vec<(usize, f64)>,
    /// Ruling R116 (2), decline-only: set at a PSU's CC to CV return that
    /// the CC phase overshot, until the supply sources again: the instant
    /// and the sink its supply read at the last publish judged since
    /// (infinite before the first). Default mode cuts no step at a CC exit, so one can be found
    /// where the CC phase has already carried a capacitor past the setpoint
    /// (cold 400 tpl 2: an 80 ns step carried 806 nF, behind a 1 mohm switch,
    /// 0.78 mV past it, pushed back at 0.78 A at the return, 57 mA and 3 mA
    /// at the next two 10 ns steps, then sourcing), which CV pulls back as a
    /// decaying sink: not a back-drive while it decays, between host stops
    /// (`PartitionedSolver::check_back_drive`).
    pub exit_sink: Option<(f64, f64)>,
    /// The rail's anchor for a charged direct kernel on a cell (N13 item
    /// 1), `(t0, u, (t_prev, u_prev))`: the rail as last moved at `t0`, and
    /// where it stood at the last earlier instant it moved, which the
    /// kernel's charge current reads its rate over where nothing models the
    /// rail between solves, as a rail capacitor's `(t0, dV, prev)` does
    /// (`PartitionedSolver::kernel_rail_rate`).
    pub rail_anchor: (f64, f64, (f64, f64)),
    /// R165 (N15): the rail's slope at the end of the stepped hub
    /// partitions' last commits, as the last rail loop left it owed where
    /// nothing models the rail between its solves on a cell with a rail
    /// capacitor or a charged direct kernel
    /// (`PartitionedSolver::rail_end_slope`); [`RailSlope::Unread`] where it
    /// is not read (the rail's last move's rate stands in). N18: computed
    /// at its first read, not at every rail loop ([`RailSlope`]).
    pub rail_slope: RailSlope,
}

/// R165's rail slope as a rail loop leaves it (N18 item 2). The slope is a
/// pure function of state the rail loop leaves and nothing changes without
/// another rail loop, or a rollback that restores it together with this
/// mark (the readout's own contract, `PartitionSolver::prepare_readout`),
/// so it is computed where it is first read (`PartitionedSolver::rail_slope`;
/// N17 counted 10190 computes and 13 reads past the lazy publish decision
/// in 0.2 s of a forced-stepped 555 board) and kept in `cache`.
#[derive(Debug, Clone, Default)]
pub enum RailSlope {
    /// Not read: the rail's last move's rate stands in.
    #[default]
    Unread,
    /// Owed: `rail_end_slope` at `at`, the rail loop's instant; `cache` is
    /// `Some` once a reader computed it (its value, `None` for the chord).
    /// `check`: in a debug build, the value computed at the rail loop
    /// itself, which the first read must reproduce bit for bit.
    Owed { at: f64, cache: std::cell::Cell<Option<Option<f64>>>, check: Option<Option<f64>> },
}

/// The cache is a function of the state it is read from, so two marks are
/// equal when they owe the same instant's slope.
impl PartialEq for RailSlope {
    fn eq(&self, other: &Self) -> bool {
        match (self, other) {
            (RailSlope::Unread, RailSlope::Unread) => true,
            (RailSlope::Owed { at: a, .. }, RailSlope::Owed { at: b, .. }) => a.to_bits() == b.to_bits(),
            _ => false,
        }
    }
}

/// The rail's counters (stats 14, 16-18, 20). Never rolled back.
#[derive(Debug, Clone, Copy, Default)]
pub struct RailStats {
    pub moves: u64,
    /// Moves whose actions ran (stat 29).
    pub acts: u64,
    pub sensitivities: u64,
    pub scans: u64,
    pub events: u64,
    pub flips: u64,
}

/// The direct devices, as one function of the rail voltage: their summed
/// draw and slope at `u` (Rails point 2).
pub trait Direct {
    fn at(&self, u: f64) -> (f64, f64);
}

impl<F: Fn(f64) -> (f64, f64)> Direct for F {
    fn at(&self, u: f64) -> (f64, f64) {
        self(u)
    }
}

/// `A0` and `G` at `u` with the direct devices linearised there.
fn totals(a_p: f64, g_p: f64, direct: &dyn Direct, u: f64) -> (f64, f64) {
    let (i_d, g_d) = direct.at(u);
    (a_p + (i_d - g_d * u), g_p + g_d)
}

/// A scalar Newton on `u` with the direct devices re-linearised each pass:
/// `next(A0, G)` is the rail equation solved for `u` with `A0`, `G` held.
fn newton(u0: f64, a_p: f64, g_p: f64, direct: &dyn Direct, next: impl Fn(f64, f64) -> f64) -> Result<f64, String> {
    let mut u = u0;
    for _ in 0..RAIL_NEWTON_MAX {
        let (a0, g) = totals(a_p, g_p, direct, u);
        let un = next(a0, g);
        if !un.is_finite() {
            return Err(format!("rail: the rail equation gave a non-finite voltage ({un}) from u = {u}"));
        }
        if (un - u).abs() <= RAIL_NEWTON_TOL {
            return Ok(un);
        }
        u = un;
    }
    Err(format!("rail: the rail Newton did not converge within {RAIL_NEWTON_MAX} iterations"))
}

/// The battery rail, `u = (E - r A0) / (1 + r G)`; `r = 0` gives `E`.
pub fn solve_battery(e: f64, r: f64, a_p: f64, g_p: f64, direct: &dyn Direct, u0: f64) -> Result<f64, String> {
    if r == 0.0 {
        return Ok(e);
    }
    newton(u0, a_p, g_p, direct, |a0, g| (e - r * a0) / (1.0 + r * g))
}

/// The settled CC rail of a PSU of setpoint `v`, `u = (dir iLimit - A0) /
/// G`.
///
/// A Newton that cannot settle past the setpoint, with the draw at the
/// setpoint within the limit, gives the setpoint: the CC solution lies at or
/// past it, where the supply's compliance holds the rail, and the regime
/// rules leave CC (or keep CV) there. A load that opens in CC sends the
/// iterates to iLimit over whatever conductance is left, the node shunt's
/// 2e-12 S, where one ulp is millions of times `RAIL_NEWTON_TOL` and a draw
/// that rounds differently at each iterate never settles (F5f: cold fuzz
/// seed 22 tpl 4, a fuse tripping in CC, 3.1e10 V; FXH's bug A is the same
/// CC solve past the setpoint, there converged and left by the exit's
/// compliance test). A Newton that settles is returned as it is, wherever it
/// lands, and one that fails short of the setpoint fails as before, without
/// a look at the setpoint: the direct devices' last iterates are what the
/// power-gate hold's trigger reads (W1c point 1a).
pub fn solve_cc(v: f64, dir_limit: f64, a_p: f64, g_p: f64, direct: &dyn Direct, u0: f64) -> Result<f64, String> {
    let last = std::cell::Cell::new(u0);
    newton(u0, a_p, g_p, direct, |a0, g| {
        last.set((dir_limit - a0) / g);
        last.get()
    })
    .or_else(|err| if compliance_keeps_cv(last.get(), v) && direction(v) * draw_at(a_p, g_p, direct, v) <= dir_limit.abs() { Ok(v) } else { Err(err) })
}

/// How [`cc_entry_rail`]'s error for a landing on a power edge begins.
pub const EDGE_LANDING: &str = "rail: the CC operating point lands on a power edge";

/// The rail of a landing on a power edge, from [`cc_entry_rail`]'s error;
/// `None` for any other error.
pub fn landing_edge(err: &str) -> Option<f64> {
    err.strip_prefix(EDGE_LANDING)?.strip_prefix(" at ")?.parse().ok()
}

/// The CC operating point the CV -> CC clamp reads (Rails point 5, ruling
/// G): the highest rail at or below the setpoint, in the PSU's direction,
/// where the draw meets the limit, the first one reached coming down from
/// the setpoint. `i_at_v` is the draw at the setpoint and `edges` the rails
/// at which a free rail IC's power window flips (`power_edges`).
///
/// The draw is monotone between edges (each direct device's current rises
/// with the rail) but not across one: a chip powered only inside its window
/// draws there and not past it, so the CC Newton from the setpoint can
/// settle past the setpoint on the chip-off draw, where the clamp would keep
/// CV however far the draw at the setpoint is past the limit (defect G: a
/// 74LS00 sinking 32 mA from a 5 V, 50 mA rail held CV at 72 mA, its CC
/// Newton at the chip-off 6.25 V), or step over the segment holding the
/// highest root to a lower one. So the Newton's root stands only when no
/// edge lies between it and the setpoint; otherwise the segments are walked
/// down from the setpoint, each read just inside its lower edge: the first
/// whose draw there is within the limit holds the root, solved there, and an
/// edge whose draw falls within the limit only across it is no operating
/// point at all: the rail lands on that chip's power edge, which is the
/// power hold's case (W1c point 1a). That is an error whose last direct
/// evaluations straddle the edge, so the hold's trigger
/// (`newton_alternating`) reads the chip there flipping at each.
///
/// A draw at the setpoint within the limit in the PSU's direction (a rail
/// back-fed past the limit) has its CC solution past the setpoint, as
/// before: the Newton's, which the clamp keeps CV on.
pub fn cc_entry_rail(v: f64, dir_limit: f64, a_p: f64, g_p: f64, direct: &dyn Direct, i_at_v: f64, edges: &[f64]) -> Result<f64, String> {
    let dir = direction(v);
    let (top, limit) = (v.abs(), dir_limit.abs());
    let first = solve_cc(v, dir_limit, a_p, g_p, direct, v);
    if !(dir * i_at_v > limit) {
        return first;
    }
    // Rails in the PSU's direction (`w = dir u`), where "down" is lower.
    let floor = match first {
        Ok(u) if dir * u <= top => dir * u,
        _ => f64::NEG_INFINITY,
    };
    // An edge at the setpoint itself counts: just below it the draw can
    // already be another power state's (a chip whose window's floor is the
    // setpoint), and dropped, the walk found a CC rail an ulp-scale step
    // under the setpoint.
    let mut below: Vec<f64> = edges.iter().map(|&e| dir * e).filter(|&w| w <= top && w > floor).collect();
    if below.is_empty() && floor > f64::NEG_INFINITY {
        return first;
    }
    below.sort_unstable_by(|a, b| b.total_cmp(a));
    below.dedup();
    let excess = |w: f64| dir * draw_at(a_p, g_p, direct, dir * w) - limit;
    let mut hi = top;
    for e in below {
        // Two reached widths either side, as a rail event lands past a power
        // edge (Rails point 4).
        let d = 2.0 * REACHED_REL * e.abs().max(1.0);
        let (up, dn) = (e + d, e - d);
        if up < hi && excess(up) <= 0.0 {
            return cc_in_segment(dir, dir_limit, a_p, g_p, direct, dir * up, dir * hi);
        }
        // The Newton's root within the edge's own band, under it: the draw
        // falls within the limit at `dn` because of that root, not across a
        // jump, and nothing above it is a root.
        if dn <= floor {
            return first;
        }
        if excess(dn) <= 0.0 {
            // The last three evaluations straddle the edge whether or not
            // `up` was read above (it is not when the band reaches `hi`).
            excess(up);
            excess(dn);
            excess(up);
            return Err(format!("{EDGE_LANDING} at {}", dir * e));
        }
        hi = dn;
    }
    // Below every edge: the Newton's root when it lies there, else the root
    // of the lowest segment, solved from its top. A draw that does not
    // reach the limit there either is one this scalar curve cannot place: a
    // chip whose drivers sit in a hub partition is linearised in `A0` and
    // `G` at its present power, so its edge moves nothing here, and a HIGH
    // stage into a node below ground draws less as the rail rises (cold 461
    // tpl 2). The Newton from the setpoint then stands as before, re-solved
    // so that a failure leaves its own iterates for the hold's trigger, and
    // the rail loop's passes judge the partitions' chips at the rail it
    // moves to.
    // A Newton that cannot reach the lowest segment's root from its top
    // (a HIGH stage into a node below ground draws more as the rail falls,
    // down to its R_out floor: cold 247 tpl 2's chip held powered by the
    // hold's probe has its one root at -2.68 V) has the root bracketed by
    // steps doubling down from the top, and solved in the bracket.
    match first {
        Ok(u) if dir * u <= hi => Ok(u),
        _ => match newton(dir * hi, a_p, g_p, direct, |a0, g| (dir_limit - a0) / g) {
            Ok(u) if dir * u <= hi => Ok(u),
            _ => {
                let (mut above, mut step) = (hi, 1e-3 * hi.abs().max(1.0));
                while step < 1e6 {
                    let w = hi - step;
                    if excess(w) <= 0.0 {
                        return cc_in_segment(dir, dir_limit, a_p, g_p, direct, dir * w, dir * above);
                    }
                    above = w;
                    step *= 2.0;
                }
                solve_cc(v, dir_limit, a_p, g_p, direct, v)
            }
        },
    }
}

/// The root of the draw at the limit between `u_in`, where the draw (in the
/// PSU's direction `dir`) is within it, and `u_out`, where it is past it,
/// with no power edge between (`cc_entry_rail`): the rail Newton from
/// `u_out`, a bisection wherever an iterate leaves the bracket.
fn cc_in_segment(dir: f64, dir_limit: f64, a_p: f64, g_p: f64, direct: &dyn Direct, u_in: f64, u_out: f64) -> Result<f64, String> {
    let (mut u_in, mut u_out) = (u_in, u_out);
    let mut u = u_out;
    // A bisection halves a bracket of volts to the tolerance in about 45
    // steps; the Newton's own cap on top.
    for _ in 0..(RAIL_NEWTON_MAX + 64) {
        let (a0, g) = totals(a_p, g_p, direct, u);
        if dir * (a0 + g * u) <= dir_limit.abs() {
            u_in = u;
        } else {
            u_out = u;
        }
        let mut un = (dir_limit - a0) / g;
        let (lo, hi) = (u_in.min(u_out), u_in.max(u_out));
        if !(un > lo && un < hi) {
            un = 0.5 * (u_in + u_out);
        }
        if (un - u).abs() <= RAIL_NEWTON_TOL || (u_in - u_out).abs() <= RAIL_NEWTON_TOL {
            return Ok(un);
        }
        u = un;
    }
    Err(format!("rail: the CC operating point did not converge between {u_in} and {u_out}"))
}

/// The CC rail over rail capacitors of charge `q` (Rails point 4): `u = q +
/// esr_eff (dir iLimit - draw(u))`, the direct devices exact at `u`.
pub fn solve_cc_cap(q: f64, esr_eff: f64, dir_limit: f64, a_p: f64, g_p: f64, direct: &dyn Direct) -> Result<f64, String> {
    newton(q, a_p, g_p, direct, |a0, g| (q + esr_eff * (dir_limit - a0)) / (1.0 + g * esr_eff))
}

/// The draw at `u`, `A0(u) + G(u) u`, the direct devices evaluated exactly.
pub fn draw_at(a_p: f64, g_p: f64, direct: &dyn Direct, u: f64) -> f64 {
    let (i_d, _) = direct.at(u);
    a_p + g_p * u + i_d
}

/// What the rail capacitors add to the CV -> CC test (Rails point 5, "A rail
/// capacitor below the setpoint is demand"). A rail capacitor is no term of
/// `A0` or `G`, but one whose charge holds the rail short of `V` would draw
/// at the setpoint: `d / esr` for its deficit `d > 0`, without bound at `esr
/// = 0`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CapDemand {
    /// The summed draw at `V`, in the PSU's direction: 0 when no capacitor
    /// is below the setpoint, infinite when one at `esr = 0` is.
    pub draw: f64,
    /// The rail the capacitors hold, the charge CC with a rail capacitor
    /// starts from (Rails point 4): their charge shared at the rail, `V - dir
    /// sum(C d) / C_rail` over the capacitors with a deficit, a capacitor at
    /// or above the setpoint counted at `V`. Exactly `V` when none is below
    /// it. The rail itself starts `esr_eff I_cap` above it.
    pub held: f64,
}

impl CapDemand {
    /// No capacitor below the setpoint `v`.
    pub fn none(v: f64) -> CapDemand {
        CapDemand { draw: 0.0, held: v }
    }

    /// The demand of capacitors given as `(C, esr, d)`, `d` each one's
    /// deficit `dir (V - V_f - vc)` with `vc` its charge measured from its
    /// fixed pin `V_f` to the rail, `c_rail` their summed capacitance.
    pub fn of(v: f64, c_rail: f64, caps: impl IntoIterator<Item = (f64, f64, f64)>) -> CapDemand {
        let (mut draw, mut short) = (0.0, 0.0);
        for (c, esr, d) in caps {
            if d > 0.0 {
                draw += if esr > 0.0 { d / esr } else { f64::INFINITY };
                // Weighted by its share of `C_rail`, exactly 1 for a lone
                // capacitor, so it holds the rail at exactly its own charge.
                short += (c / c_rail) * d;
            }
        }
        if short > 0.0 {
            CapDemand { draw, held: v - direction(v) * short }
        } else {
            CapDemand::none(v)
        }
    }
}

/// One regime transition, at most, for a PSU (Rails point 5). `u_rail` is the
/// present rail; `demand` is the rail capacitors' (`CapDemand::none` in CC,
/// where it is not read); `edges` gives the rails where a free rail IC's
/// power flips (`cc_entry_rail`), asked only by the CV -> CC clamp and the
/// CC exit with no rail capacitor. Returns the regime and the CC candidate
/// the clamp read (`u_rail` where none was solved): entering CC with no rail
/// capacitor, that is the CC rail.
#[allow(clippy::too_many_arguments)]
pub fn next_regime(reg: Regime, v: f64, i_limit: f64, rail_cap: bool, a_p: f64, g_p: f64, direct: &dyn Direct, u_rail: f64, demand: CapDemand, edges: &dyn Fn() -> Vec<f64>) -> Result<(Regime, f64), String> {
    let i_at_v = draw_at(a_p, g_p, direct, v);
    // The CC exit with no rail capacitor reads the draw at the setpoint as
    // the CC solution reaching it, which holds only while the draw rises
    // with the rail between the two. Across a free rail IC's power edge it
    // does not: the draw at the setpoint is another power state's (defect
    // C, cold 364 tpl 2: a 74LS00 off on a 3.43 V CC rail, back-feeding its
    // rail through a clock-high output once powered at the 4.881 V setpoint,
    // where its draw is within the limit; the CC solution, chip off, stays
    // below its window). There the rail itself is the test, the clamp the
    // entry reads, as in exact mode.
    if reg == Regime::Cc && !rail_cap && i_limit > 0.0 {
        let dir = direction(v);
        // A CC solution past the setpoint with the draw at the setpoint past
        // the limit is the twin case: the continuation passed the setpoint
        // on another power state's draw (a chip off past its window), and
        // CV there would deliver past the limit. The operating point is the
        // entry's, coming down from the setpoint (ruling G): CC moves
        // there, or CV only when that too reaches the setpoint. Left in CV,
        // a loop pass that re-solved no partition settled there (cold 267
        // tpl 2: 114.8 mA from a 62.7 mA PSU).
        // A search that fails other than by landing on an edge (the hold's
        // case) leaves the exit as it was: a HIGH stage into a node below
        // ground draws less as the rail rises, and the rail Newton from the
        // setpoint can fail on it (cold 536 tpl 2).
        if compliance_keeps_cv(u_rail, v) && dir * i_at_v > i_limit {
            return match cc_entry_rail(v, dir * i_limit, a_p, g_p, direct, i_at_v, &edges()) {
                Ok(u) if !compliance_keeps_cv(u, v) => Ok((Regime::Cc, u)),
                Err(err) if err.starts_with(EDGE_LANDING) => Err(err),
                _ => Ok((Regime::Cv, u_rail)),
            };
        }
        if edges().iter().any(|&e| dir * e > dir * u_rail && dir * e < v.abs()) {
            return Ok((if compliance_keeps_cv(u_rail, v) { Regime::Cv } else { Regime::Cc }, u_rail));
        }
    }
    let (i_at_v, u_cc) = if demand.draw > 0.0 {
        let i = i_at_v + direction(v) * demand.draw;
        // A PSU that left CC holds its capacitors' demand at exactly the
        // limit (the exit's tie, Rails point 5), so only a draw past it by
        // more than the reached-width the exit itself lands within re-enters:
        // never the rounding of a re-solve at the same draws.
        // A total past the limit against the PSU's direction is a source
        // back-driving the rail, which the CV supply sinks (ruling R40): the
        // CC solution at the instant, the capacitors' charge plus their
        // current's drop across their esr, is past the setpoint there, so
        // the clamp keeps CV (FXI, bug D: a pulse's edge through 2.2 ohm
        // back-drove the rail by 16.6 A net of a capacitor's 3.2 A demand,
        // and the clamp, reading the charge alone, entered CC at 6.2 V).
        if reg == Regime::Cv && direction(v) * i <= i_limit + REACHED_REL * i_limit.max(1.0) {
            return Ok((Regime::Cv, u_rail));
        }
        // A capacitor below the setpoint holds the CC solution short of it at
        // the instant, so the compliance clamp, which keeps CV only for a CC
        // solution at the setpoint, reads the rail it holds: the capacitor's
        // draw is the whole reason to enter, and it is no removed load.
        (i, demand.held)
    } else {
        // The CC candidate's settled rail is only read by the CV -> CC clamp.
        // With a rail capacitor the rail lands nowhere at the instant (CC
        // starts from the capacitors' charge and ramps), so ruling G's
        // operating point, an edge landing above all, has no meaning there
        // yet: the Newton's candidate, as before (an open item: entered at a
        // landing, a 555 slid along its floor to the hold-episode guard on
        // cold 175 tpl 2 and 696 tpl 2; held at the instant, the hold's
        // powered probe found the capacitors holding the rail at the
        // setpoint and declined on cold 627 tpl 4).
        let u_cc = if reg != Regime::Cv || !(i_at_v.abs() > i_limit) {
            u_rail
        } else if rail_cap {
            // With a rail capacitor the rail lands nowhere at the instant: CC
            // starts from the capacitors' charge and moves with the draws, so
            // a draw past the limit at the setpoint enters CC wherever the
            // operating point lies, a landing on a power edge included (the
            // capacitors carry the rail down to that edge, where the power
            // hold meets it as on any CC ramp). The Newton's candidate alone
            // could settle past the setpoint on another power state's draw
            // and keep CV past the limit (ruling R68 after G: a 74LS00
            // powered only inside its window on 10 uF held CV at 72 mA from
            // a 50 mA supply).
            match cc_entry_rail(v, direction(v) * i_limit, a_p, g_p, direct, i_at_v, &edges()) {
                Ok(u) => u,
                Err(err) => landing_edge(&err).ok_or(err)?,
            }
        } else {
            cc_entry_rail(v, direction(v) * i_limit, a_p, g_p, direct, i_at_v, &edges())?
        };
        (i_at_v, u_cc)
    };
    let next = if rail_cap { regime_step_rail_cap(reg, i_at_v, u_cc, u_rail, v, i_limit) } else { regime_step(reg, i_at_v, u_cc, u_rail, v, i_limit) };
    Ok((next, u_cc))
}

/// Advances the battery from `t_last` to `t` with the charge the implied rail
/// current delivers over the interval (Rails point 6). Returns the new state.
pub fn advance_soc(model: &BatteryModel, state: &BatteryState, held_i: f64, held_cf: &[CfTerm], dt: f64) -> BatteryState {
    if !(dt > 0.0) {
        return *state;
    }
    model.advance(state, held_charge(held_i, held_cf, dt)).state
}

/// [`advance_soc`]'s charge over `dt`.
pub fn held_charge(held_i: f64, held_cf: &[CfTerm], dt: f64) -> f64 {
    let mut q = held_i * dt;
    for term in held_cf {
        q += term.charge(dt);
    }
    q
}

/// BANDQ1 (release blocker 51, ruling (b)): the slope of a draining cell's
/// rail at a solve, `du/dt = du/dsoc dsoc/dt`, at the solved rail `u` with
/// the draws linear in it, `I = a0 + g u` (the same line `rail_watches`
/// gives the 10 uV band, without the follow bound it adds there). The rail
/// is read on `u + rate (t - t0)` until the next solve. 0 when nothing
/// drains the cell.
pub fn battery_line_rate(model: &BatteryModel, soc: f64, a0: f64, g: f64, u: f64) -> f64 {
    let draw = a0 + g * u;
    if !(draw > 0.0 && soc > 0.0) {
        return 0.0;
    }
    let r = model.resistance(soc);
    let (de, dr) = soc_slopes(model, soc);
    (de - dr * draw) / (1.0 + r * g) * (-draw / model.capacity_coulombs())
}

/// The true rail's second derivative in time at SoC `s` on the same model
/// the line comes from. Between two solves the draws are linear in the rail,
/// `I = a0 + g u`, and the rail is the cell's own solution,
/// `u = U(s) = (E(s) - R(s) a0) / (1 + R(s) g)`, with `ds/dt = -I / Q`. So
/// `u' = U_s s'` and `u'' = U_ss s'^2 + U_s s''`, `s'' = -g u' / Q`. Inside
/// one OCV-table segment `E` is linear (`de`, its slope there); `R` is
/// smooth (`R_base (1 + depA (1 - s)^depP / (s + depK))`), its derivatives
/// taken by central differences on the scale `s + depK` it bends on.
fn battery_rail_curvature(model: &BatteryModel, s: f64, a0: f64, g: f64, de: f64) -> f64 {
    if !(s > 0.0) {
        return 0.0;
    }
    let h = (1e-3 * (s + model.dep_k.max(0.0))).min(0.5 * s).min(0.5 * (1.0 - s).max(0.0)).max(1e-12);
    let (rm, r, rp) = (model.resistance(s - h), model.resistance(s), model.resistance(s + h));
    let (r_s, r_ss) = ((rp - rm) / (2.0 * h), (rp - 2.0 * r + rm) / (h * h));
    let q = model.capacity_coulombs();
    let m = 1.0 + r * g;
    let u = (model.emf(s) - r * a0) / m;
    let u_s = (de - r_s * a0 - u * r_s * g) / m;
    let u_ss = (-r_ss * a0 - 2.0 * u_s * r_s * g - u * r_ss * g) / m;
    let s_dot = -(a0 + g * u) / q;
    let s_ddot = -g * u_s * s_dot / q;
    u_ss * s_dot * s_dot + u_s * s_ddot
}

/// BANDQ1 item 2: the latest instant the rail's straight line
/// ([`battery_line_rate`]) stays within its bound of the true rail. The
/// line is the true rail's tangent at the solve, so `tau` after it they part
/// by at most `max |u''| tau^2 / 2` over the interval
/// ([`battery_rail_curvature`]). Without this the rail solves again when the
/// band's line has moved `RAIL_DRIFT_V` (`tau_b = RAIL_DRIFT_V / |rate|`) or
/// the SoC reaches the knot below (`tau_k`), whichever first; a rail whose
/// slope is near zero at the solve while `R(soc)` bends (a cell near full,
/// `(1 - soc)^depP`) holds a near-flat line while the rail falls away from
/// it. `|u''|` is taken at both ends of the interval (`R` and the draw's
/// feedback bend monotonically inside one OCV segment, so the larger end
/// bounds it), and the interval shrunk to `sqrt(2 budget / max |u''|)`
/// until that holds over it. The budget is `CELL_READING_SLACK` of the
/// rail's W0 (100 uV + 1e-3 |u|), the slack every other held reading of the
/// rail keeps. Infinite when the band or the knot comes first (every board
/// whose cell does not bend that hard), else `now + tau`.
pub fn line_bound_until(model: &BatteryModel, soc: f64, a0: f64, g: f64, u: f64, rate: f64, now: f64) -> f64 {
    let draw = a0 + g * u;
    if !(rate != 0.0 && rate.is_finite() && draw > 0.0 && soc > 0.0) {
        return f64::INFINITY;
    }
    let q = model.capacity_coulombs();
    let below = model.next_knot_below(soc).unwrap_or(0.0);
    let (de, _) = soc_slopes(model, soc);
    let s_dot = draw / q;
    let end = (RAIL_DRIFT_V / rate.abs()).min((soc - below) / s_dot);
    let budget = CELL_READING_SLACK * (100e-6 + 1e-3 * u.abs());
    let c0 = battery_rail_curvature(model, soc, a0, g, de).abs();
    let mut tau = end;
    for _ in 0..8 {
        let c = c0.max(battery_rail_curvature(model, (soc - s_dot * tau).max(below), a0, g, de).abs());
        if !(0.5 * c * tau * tau > budget) {
            break;
        }
        tau = (2.0 * budget / c).sqrt();
    }
    if tau < end {
        now + tau
    } else {
        f64::INFINITY
    }
}

/// The slope of `OCV(soc) * ocvScale` and of `R(soc)` just below `soc`, where
/// a draining cell is heading: within one OCV-table segment `E` is linear in
/// `soc`, so a step that stays inside it gives the exact slope.
pub fn soc_slopes(model: &BatteryModel, soc: f64) -> (f64, f64) {
    let below = model.next_knot_below(soc).unwrap_or(0.0);
    let span = soc - below;
    if !(span > 0.0) {
        return (0.0, 0.0);
    }
    let h = (0.5 * span).min(1e-6);
    let s1 = soc - h;
    ((model.emf(soc) - model.emf(s1)) / h, (model.resistance(soc) - model.resistance(s1)) / h)
}

// ---- the CC rail capacitor as a known drive (Rails point 4) ---------------

/// A term of a series this far under its sum, and every smaller one after it,
/// leaves the sum as it stands: under half of the least step between doubles
/// there, `2^-54` of them, so ending there changes no bit.
const SERIES_END: f64 = 1e-17;

/// `(e^z - 1) / z`, 1 at 0.
fn phi1(z: f64) -> f64 {
    if z == 0.0 {
        1.0
    } else {
        z.exp_m1() / z
    }
}

/// `∫0^1 θ^n e^(zθ) dθ`, the n-th derivative of [`phi1`], for `z <= 0`.
fn phi1_deriv(n: u32, z: f64) -> f64 {
    if z.abs() < 1.0 {
        // `Σ z^j / (j! (n + j + 1))`: no cancellation below |z| = 1.
        let (mut term, mut sum) = (1.0, 0.0);
        for j in 0..30u32 {
            if f64::abs(term) < SERIES_END * sum {
                break;
            }
            sum += term / f64::from(n + j + 1);
            term *= z / f64::from(j + 1);
        }
        sum
    } else {
        // Up from `φ1` by parts, `I_m = (e^z - m I_(m-1)) / z`: each step
        // shrinks the error once |z| >= 1 and m is small.
        let ez = z.exp();
        let mut i = phi1(z);
        for m in 1..=n {
            i = (ez - f64::from(m) * i) / z;
        }
        i
    }
}

/// `(φ1(x) - φ1(y)) / (x - y)`, `φ1'(x)` at `x = y`, for `x, y <= 0`. Apart,
/// the difference loses at most `1e4` ulps; close, the midpoint series is
/// exact to `O(h^4)` relative.
fn phi1_divided(x: f64, y: f64) -> f64 {
    let scale = x.abs().max(y.abs()).max(1.0);
    if (x - y).abs() > 1e-4 * scale {
        (phi1(x) - phi1(y)) / (x - y)
    } else {
        let (m, h) = (0.5 * (x + y), 0.5 * (x - y));
        phi1_deriv(1, m) + phi1_deriv(3, m) * h * h / 6.0
    }
}

/// `(e^z - 1 - z) / z^2 = ∫0^1 (1 - θ) e^(zθ) dθ`, 1/2 at 0, for `z <= 0`.
fn phi2(z: f64) -> f64 {
    if z.abs() < 1.0 {
        // `Σ z^j / (j + 2)!`.
        let (mut term, mut sum) = (0.5, 0.0);
        for j in 0..30u32 {
            if f64::abs(term) < SERIES_END * sum {
                break;
            }
            sum += term;
            term *= z / f64::from(j + 3);
        }
        sum
    } else {
        (z.exp_m1() - z) / (z * z)
    }
}

/// `(φ2(x) - φ2(y)) / (x - y)`, as [`phi1_divided`]: `φ2^(n) = I_n - I_(n+1)`.
fn phi2_divided(x: f64, y: f64) -> f64 {
    let scale = x.abs().max(y.abs()).max(1.0);
    if (x - y).abs() > 1e-4 * scale {
        (phi2(x) - phi2(y)) / (x - y)
    } else {
        let (m, h) = (0.5 * (x + y), 0.5 * (x - y));
        let d = |n: u32| phi1_deriv(n, m) - phi1_deriv(n + 1, m);
        d(1) + d(3) * h * h / 6.0
    }
}

/// `χ_k(t) = ∫0^t φ_k(s) ds`, for `k >= 0`: `t² φ2(-k t)`, `t² / 2` at `k =
/// 0`.
pub fn phi_integral(k: f64, t: f64) -> f64 {
    t * t * phi2(-k * t)
}

/// `∫0^t e^(a s) ds`, without cancellation at small `a t`.
pub fn exp_integral(a: f64, t: f64) -> f64 {
    t * phi1(a * t)
}

/// Move coalescing: a bound on how far apart two rail paths run over
/// `[now, until]`, `sup |a(t) - b(t)|`. Each path from `now` is `u(now) +
/// sum s φ_k(τ)`; their gap is `|a(now) - b(now)|` plus the integral of the
/// difference of their slopes, `sum s e^(-k τ)`. Each mode of `a` is paired
/// with the nearest one of `b` by rate: `sa e^(-ka τ) - sb e^(-kb τ) = (sa -
/// sb) e^(-ka τ) + sb (e^(-ka τ) - e^(-kb τ))`, and the second difference
/// keeps one sign, so its integral is `|φ_ka(T) - φ_kb(T)|` exactly; a mode
/// left unpaired counts whole, `|s| φ_k(T)`. Two solves of one coupled
/// system pair rate for rate, and the bound is then the motion the paths
/// actually differ by. A NaN anywhere (a value, a rate, a slope) is no
/// bound: the gap is then infinite, so a test `gap > eps` owes.
pub fn path_gap(a: &CapSeg, b: &CapSeg, now: f64, until: f64) -> f64 {
    let gap = path_gap_raw(a, b, now, until);
    if gap.is_nan() { f64::INFINITY } else { gap }
}

fn path_gap_raw(a: &CapSeg, b: &CapSeg, now: f64, until: f64) -> f64 {
    let at = (a.at(now) - b.at(now)).abs();
    let horizon = until - now;
    if !(horizon > 0.0) {
        return at;
    }
    let phi = |k: f64| if horizon.is_finite() { exp_integral(-k, horizon) } else if k > 0.0 { 1.0 / k } else { f64::INFINITY };
    let (ma, mut mb) = (a.modes_at(now), b.modes_at(now));
    let mut gap = at;
    for (ka, sa) in ma {
        let near = mb.iter().enumerate().min_by(|x, y| (x.1 .0 - ka).abs().total_cmp(&(y.1 .0 - ka).abs())).map(|(i, _)| i);
        match near {
            Some(i) => {
                let (kb, sb) = mb.swap_remove(i);
                gap += (sa - sb).abs() * phi(ka) + if sb == 0.0 { 0.0 } else { sb.abs() * (phi(ka) - phi(kb)).abs() };
            }
            None => gap += sa.abs() * phi(ka),
        }
    }
    for (kb, sb) in mb {
        gap += sb.abs() * phi(kb);
    }
    gap
}

/// `∫0^t J(f, k, s) ds` (see [`ramp_response`]), for `f <= 0 <= k`.
pub fn ramp_charge(f: f64, k: f64, t: f64) -> f64 {
    if t == 0.0 {
        return 0.0;
    }
    t * t * t * phi2_divided(f * t, -k * t)
}

/// `J(f, k, t) = ∫0^t e^(f (t - s)) φ_k(s) ds` with `φ_k(s) = ∫0^s e^(-k r)
/// dr`, for `f <= 0 <= k`: how far a capacitor of rate `f` has followed a
/// rail moving as `φ_k` from a standing start. It is the divided difference
/// of `exp_integral` in its rate, so `f = -k` (the capacitor and the rail at
/// the same rate) needs no case of its own.
pub fn ramp_response(f: f64, k: f64, t: f64) -> f64 {
    if t == 0.0 {
        return 0.0;
    }
    t * t * phi1_divided(f * t, -k * t)
}

/// The first point of `(lo, hi]` where `g`, monotone there, has passed 0
/// from below (`up`) or from above, to the last bit.
fn bisect(g: impl Fn(f64) -> f64, mut lo: f64, mut hi: f64, up: bool) -> f64 {
    for _ in 0..2200 {
        let mid = lo + 0.5 * (hi - lo);
        if !(mid > lo && mid < hi) {
            break;
        }
        let v = g(mid);
        if (up && v >= 0.0) || (!up && v <= 0.0) {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    hi
}

/// The first `t > 0` at which `g(t) = c0 + ce e^(f t) + cphi φ_k(t) + cj
/// J(f, k, t)` crosses 0 upward (`rising`) or downward, for `f < 0 < k`:
/// a driven capacitor's node less a threshold that moves with the rail.
/// `e^(k t) g'(t) = ce f e^(d t) + cphi + cj ∫0^t e^(d s) ds`, `d = f + k`,
/// is monotone, so `g` has at most one extremum and each of the (at most
/// two) monotone pieces is bisected. Past `64 / min(-f, k)` both modes have
/// decayed to `e^-64`, so `g` there is its asymptote.
pub fn driven_crossing(c0: f64, ce: f64, cphi: f64, cj: f64, f: f64, k: f64, rising: bool) -> Option<f64> {
    if !(f < 0.0 && k > 0.0) {
        return None;
    }
    let g = |t: f64| c0 + ce * (f * t).exp() + cphi * exp_integral(-k, t) + cj * ramp_response(f, k, t);
    // `g'` itself, its sign that of the monotone `e^(k t) g'`, with `J' =
    // ∫0^t e^(f (t - s)) e^(-k s) ds` written so that no factor grows.
    let d = f + k;
    let dg = |t: f64| {
        let dj = if d > 0.0 { (f * t).exp() * exp_integral(-d, t) } else { (-k * t).exp() * exp_integral(d, t) };
        ce * f * (f * t).exp() + cphi * (-k * t).exp() + cj * dj
    };
    let horizon = 64.0 / (-f).min(k);
    let (p0, p1) = (dg(0.0), dg(horizon));
    let mut cuts = vec![0.0];
    if (p0 < 0.0 && p1 > 0.0) || (p0 > 0.0 && p1 < 0.0) {
        cuts.push(bisect(&dg, 0.0, horizon, p0 < 0.0));
    }
    cuts.push(horizon);
    for w in cuts.windows(2) {
        let (g0, g1) = (g(w[0]), g(w[1]));
        if (rising && g0 < 0.0 && g1 > 0.0) || (!rising && g0 > 0.0 && g1 < 0.0) {
            return Some(bisect(&g, w[0], w[1], rising));
        }
    }
    None
}

/// [`driven_crossing`] for a boundary that moves in a straight line, a
/// resolved pulse ramp (Sources point 3, R3 (b)): the first `t` in `(0,
/// t_max]` at which `g(t) = c0 + ce e^(f t) + cl t + cj J(f, 0, t)` crosses
/// 0 upward (`rising`) or downward, for `f < 0`. It is `driven_crossing`'s
/// function at `k = 0`, where `φ_0(t) = t`, and it holds only until the
/// ramp's next corner `t_max`, where the partition aims again. `g'(t) = ce f
/// e^(f t) + cl + cj ∫0^t e^(f s) ds` is affine in `e^(f t)`, so monotone,
/// and `g` again has at most one extremum.
pub fn ramp_crossing(c0: f64, ce: f64, cl: f64, cj: f64, f: f64, rising: bool, t_max: f64) -> Option<f64> {
    if !(f < 0.0 && t_max > 0.0 && t_max.is_finite()) {
        return None;
    }
    let g = |t: f64| c0 + ce * (f * t).exp() + cl * t + cj * ramp_response(f, 0.0, t);
    let dg = |t: f64| ce * f * (f * t).exp() + cl + cj * exp_integral(f, t);
    let (p0, p1) = (dg(0.0), dg(t_max));
    let mut cuts = vec![0.0];
    if (p0 < 0.0 && p1 > 0.0) || (p0 > 0.0 && p1 < 0.0) {
        cuts.push(bisect(&dg, 0.0, t_max, p0 < 0.0));
    }
    cuts.push(t_max);
    for w in cuts.windows(2) {
        let (g0, g1) = (g(w[0]), g(w[1]));
        if (rising && g0 < 0.0 && g1 >= 0.0) || (!rising && g0 > 0.0 && g1 <= 0.0) {
            return Some(bisect(&g, w[0], w[1], rising));
        }
    }
    None
}

/// How far the CC rail with a rail capacitor can drift from its segment while
/// the closed-form draws, which the segment holds at their value when it
/// was aimed, move (Rails point 4). After `t` those draws have moved by at
/// most `min(c_sat, c1 t) + c2 t^2` amps (a capacitor's own exponential at
/// its initial rate, saturating, and the rail's pull on it), and an amp
/// moves the rail by at most `alpha (esr_eff + t / C_rail)`: through the
/// capacitors' charge and their esr.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DriftBound {
    pub c_sat: f64,
    pub c1: f64,
    pub c2: f64,
    pub esr_eff: f64,
    pub inv_c_rail: f64,
    pub alpha: f64,
}

impl DriftBound {
    fn at(&self, t: f64) -> f64 {
        self.alpha * (self.c_sat.min(self.c1 * t) + self.c2 * t * t) * (self.esr_eff + t * self.inv_c_rail)
    }

    fn time_to(&self, d: f64) -> f64 {
        if !(self.c1 > 0.0 || self.c2 > 0.0) {
            return f64::INFINITY;
        }
        let mut hi = 1e-18;
        while self.at(hi) < d {
            hi *= 2.0;
            if !hi.is_finite() {
                return f64::INFINITY;
            }
        }
        bisect(|t| self.at(t) - d, 0.0, hi, true)
    }
}

// ---- the next rail event (Rails point 4) ----------------------------------

/// How one moving term moves one threshold function.
#[derive(Debug, Clone)]
pub enum Motion {
    /// `coef * (vc(t) - vc0)` with `vc` an exponential segment.
    Exp { coef: f64, vc0: f64, inf: f64, f: f64 },
    /// A straight line, `rate * (t - t0)`.
    Line { rate: f64 },
    /// The CC rail capacitor's own segment.
    Seg(CapSeg),
    /// The CC rail capacitor's drift from its segment, a bound.
    Drift(DriftBound),
    /// The CC rail capacitor's segment coupled to its partitions: alone in
    /// its watch, which it moves by its own path, rising or falling (ruling
    /// R15 (a)).
    Path(Rc<RailModes>),
}

impl Motion {
    /// The sign of the motion: `+1` up, `-1` down, `0` still.
    fn direction(&self) -> f64 {
        let s = match self {
            &Motion::Exp { coef, vc0, inf, f } => {
                if f == 0.0 || coef == 0.0 {
                    0.0
                } else if f < 0.0 {
                    coef * (inf - vc0)
                } else {
                    coef * (vc0 - inf)
                }
            }
            &Motion::Line { rate } => rate,
            Motion::Seg(seg) => seg.slope,
            Motion::Drift(b) => {
                if b.c1 > 0.0 || b.c2 > 0.0 {
                    1.0
                } else {
                    0.0
                }
            }
            Motion::Path(m) => m.slope(0.0),
        };
        if s > 0.0 {
            1.0
        } else if s < 0.0 {
            -1.0
        } else {
            0.0
        }
    }

    /// The time after `t0` at which the term alone has moved its function by
    /// `d`, or infinity when it never does.
    fn time_to(&self, d: f64) -> f64 {
        match self {
            &Motion::Exp { coef, vc0, inf, f } => {
                let span = (vc0 - inf).abs();
                if coef == 0.0 || f == 0.0 || span == 0.0 {
                    return f64::INFINITY;
                }
                let dv = d / coef.abs();
                if f < 0.0 {
                    if dv >= span {
                        f64::INFINITY
                    } else {
                        (-dv / span).ln_1p() / f
                    }
                } else {
                    (dv / span).ln_1p() / f
                }
            }
            &Motion::Line { rate } => {
                if rate == 0.0 {
                    f64::INFINITY
                } else {
                    d / rate.abs()
                }
            }
            Motion::Seg(seg) => {
                debug_assert!(seg.ramp == 0.0, "a ramping segment is watched as its path");
                if seg.slope == 0.0 {
                    return f64::INFINITY;
                }
                let line = d / seg.slope.abs();
                if seg.k * line < RAIL_CAP_LINEAR {
                    return line;
                }
                let span = (seg.u0 - seg.u_inf).abs();
                if d >= span {
                    f64::INFINITY
                } else {
                    -(-d / span).ln_1p() / seg.k
                }
            }
            Motion::Drift(b) => b.time_to(d),
            Motion::Path(m) => {
                let (up, down) = m.passages(Some(d), Some(-d));
                up.min(down)
            }
        }
    }
}

/// One scalar function of time whose thresholds schedule the rail event.
#[derive(Debug, Clone, Default)]
pub struct Watch {
    pub value: f64,
    pub thresholds: Vec<f64>,
    /// The drift cap (`RAIL_DRIFT_V` for `u*`).
    pub cap: Option<f64>,
    pub terms: Vec<Motion>,
}

/// The target a threshold is aimed past from `value`: two reached-widths
/// beyond it, on the far side from `value`, so a landing on it is past it
/// however the last bit rounds (a gate tested with `>=` or a strict `>`
/// alike).
fn aim_past(value: f64, threshold: f64) -> Option<(f64, f64)> {
    let eta = REACHED_REL * threshold.abs().max(1.0);
    let up = value < threshold;
    let target = if up { threshold + 2.0 * eta } else { threshold - 2.0 * eta };
    let side = if up { 1.0 } else { -1.0 };
    // Within a reached-width of the target, or already beyond it: reached.
    if side * (target - value) <= eta {
        return None;
    }
    Some((target, side))
}

/// The two thresholds a path's [`Watch`] reads (BATRT): of every threshold
/// pushed, the one whose target lies nearest above `value` and the one
/// nearest below, as [`Watch::next`] finds them over the whole list. A path
/// watch with these two alone schedules its event at the same instant to
/// the bit (each one's distance is computed the same way from the same
/// threshold), without a list of every curved partition's band edges,
/// which a battery SAP-1 rebuilt at each of its 21,000 rail events a
/// simulated second (about 420 entries each).
#[derive(Debug, Clone, Copy)]
pub struct Nearest {
    value: f64,
    above: Option<(f64, f64)>,
    below: Option<(f64, f64)>,
}

impl Nearest {
    pub fn new(value: f64) -> Self {
        Nearest { value, above: None, below: None }
    }

    /// A threshold reached or NaN changes nothing, as in [`Watch::next`]. A
    /// tie keeps the first: either gives the same distance.
    pub fn push(&mut self, threshold: f64) {
        if let Some((target, side)) = aim_past(self.value, threshold) {
            let d = target - self.value;
            // `f64::min`/`max` in `Watch::next` pass over a NaN.
            if d.is_nan() {
                return;
            }
            if side > 0.0 {
                if self.above.is_none_or(|(best, _)| d < best) {
                    self.above = Some((d, threshold));
                }
            } else if self.below.is_none_or(|(best, _)| d > best) {
                self.below = Some((d, threshold));
            }
        }
    }

    /// The thresholds kept, for the watch.
    pub fn thresholds(&self) -> Vec<f64> {
        self.above.iter().chain(&self.below).map(|&(_, th)| th).collect()
    }
}

impl Watch {
    fn target(&self, threshold: f64) -> Option<(f64, f64)> {
        aim_past(self.value, threshold)
    }

    /// The earliest time after `t0` (as an offset) at which a term uses its
    /// share of the distance to the nearest threshold in a direction some
    /// term moves.
    pub fn next(&self) -> f64 {
        // A coupled CC rail moves by a path that may turn: the first threshold
        // it reaches is the nearest above or the nearest below, whichever its
        // path reaches first.
        if let [Motion::Path(m)] = &self.terms[..] {
            let (mut above, mut below) = (f64::INFINITY, f64::NEG_INFINITY);
            for &th in &self.thresholds {
                if let Some((target, side)) = self.target(th) {
                    let d = target - self.value;
                    if side > 0.0 {
                        above = above.min(d);
                    } else {
                        below = below.max(d);
                    }
                }
            }
            if let Some(cap) = self.cap {
                above = above.min(cap);
                below = below.max(-cap);
            }
            let (up, down) = m.passages(above.is_finite().then_some(above), below.is_finite().then_some(below));
            return up.min(down);
        }
        let moving: Vec<(&Motion, f64)> = self.terms.iter().map(|m| (m, m.direction())).filter(|(_, d)| *d != 0.0).collect();
        if moving.is_empty() {
            return f64::INFINITY;
        }
        let ups = moving.iter().any(|(_, d)| *d > 0.0);
        let downs = moving.iter().any(|(_, d)| *d < 0.0);
        let mut distance = self.cap.unwrap_or(f64::INFINITY);
        for &th in &self.thresholds {
            if let Some((target, side)) = self.target(th) {
                if (side > 0.0 && ups) || (side < 0.0 && downs) {
                    distance = distance.min((target - self.value).abs());
                }
            }
        }
        if !distance.is_finite() {
            return f64::INFINITY;
        }
        let share = distance / moving.len() as f64;
        moving.iter().map(|(m, _)| m.time_to(share)).fold(f64::INFINITY, f64::min)
    }
}

/// W3-H stage 1 (D-K 2.2 (b)): one rail's source in the joint rail solve.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum RailSource {
    /// A cell of EMF `e` and internal resistance `r`: `u = e - r i`.
    Battery { e: f64, r: f64 },
    /// A bench supply of setpoint `v` and limit `i_limit`: `u = v` in CV,
    /// `i = dir i_limit` in CC.
    Psu { v: f64, i_limit: f64 },
}

/// The draws of `k` rails at `u`, `i = a + G u + direct_j(u_j)`, and their
/// Jacobian `G + diag(g_d)`. `g` is `k x k`, row-major: row `j` is rail
/// `j`'s draw, the static partitions' bordered slopes summed with the
/// linear direct devices spanning two rails.
fn joint_draws(a: &[f64], g: &[f64], direct: &[&dyn Direct], u: &[f64]) -> (Vec<f64>, Vec<f64>) {
    let k = u.len();
    let mut jac = g.to_vec();
    let draws = (0..k)
        .map(|j| {
            let (i_d, g_d) = direct[j].at(u[j]);
            jac[j * k + j] += g_d;
            a[j] + (0..k).map(|m| g[j * k + m] * u[m]).sum::<f64>() + i_d
        })
        .collect();
    (draws, jac)
}

/// The joint rail Newton (D-K 2.2 (b)): `k` rails of one component, each
/// with its source in its regime, solved together. Residual per rail: a
/// battery `u - e + r i`, a CV supply `u - v`, a CC supply `i - dir
/// i_limit`. `k = 1` is the scalar path, called unchanged
/// ([`solve_battery`], [`solve_cc`], a CV rail at its setpoint), so a
/// one-rail component's results are bit-identical to before.
pub fn solve_rails(src: &[RailSource], reg: &[Regime], a: &[f64], g: &[f64], direct: &[&dyn Direct], u0: &[f64]) -> Result<Vec<f64>, String> {
    let k = src.len();
    if k == 1 {
        return match (src[0], reg[0]) {
            (RailSource::Battery { e, r }, _) => solve_battery(e, r, a[0], g[0], direct[0], u0[0]),
            (RailSource::Psu { v, .. }, Regime::Cv) => Ok(v),
            (RailSource::Psu { v, i_limit }, Regime::Cc) => solve_cc(v, direction(v) * i_limit, a[0], g[0], direct[0], u0[0]),
        }
        .map(|u| vec![u]);
    }
    let mut u = u0.to_vec();
    for _ in 0..RAIL_NEWTON_MAX {
        let (draws, dj) = joint_draws(a, g, direct, &u);
        let mut jac = vec![0.0; k * k];
        let mut f = vec![0.0; k];
        for j in 0..k {
            let row = &mut jac[j * k..(j + 1) * k];
            match (src[j], reg[j]) {
                (RailSource::Battery { e, r }, _) => {
                    f[j] = u[j] - e + r * draws[j];
                    for m in 0..k {
                        row[m] = r * dj[j * k + m];
                    }
                    row[j] += 1.0;
                }
                (RailSource::Psu { v, .. }, Regime::Cv) => {
                    f[j] = u[j] - v;
                    row[j] = 1.0;
                }
                (RailSource::Psu { v, i_limit }, Regime::Cc) => {
                    f[j] = draws[j] - direction(v) * i_limit;
                    row.copy_from_slice(&dj[j * k..(j + 1) * k]);
                }
            }
        }
        let du = crate::lu::solve(jac, k, f).map_err(|()| format!("rail: the joint rail Jacobian is singular at u = {u:?}"))?;
        let mut step = 0.0f64;
        for (uj, d) in u.iter_mut().zip(&du) {
            *uj -= d;
            step = step.max(d.abs());
        }
        if u.iter().any(|v| !v.is_finite()) {
            return Err(format!("rail: the joint rail equations gave a non-finite voltage ({u:?})"));
        }
        if step <= RAIL_NEWTON_TOL {
            return Ok(u);
        }
    }
    Err(format!("rail: the joint rail Newton did not converge within {RAIL_NEWTON_MAX} iterations"))
}

/// The joint rails with each supply's regime settled (D-K 2.2 (b), the
/// regime rules per rail). From `reg`, solves; then, in dependency order
/// (`order`, the rail graph's), the first supply whose regime does not hold
/// flips and the rails solve again: a CV supply drawing past its limit
/// enters CC, a CC supply whose rail passes its setpoint exits to CV.
/// `RAIL_LOOP_MAX` flips at most.
pub fn settle_rails(src: &[RailSource], reg: &mut [Regime], order: &[usize], a: &[f64], g: &[f64], direct: &[&dyn Direct], u0: &[f64]) -> Result<Vec<f64>, String> {
    let mut u = u0.to_vec();
    for _ in 0..RAIL_LOOP_MAX {
        u = solve_rails(src, reg, a, g, direct, &u)?;
        let (draws, _) = joint_draws(a, g, direct, &u);
        let flip = order.iter().copied().find(|&j| match (src[j], reg[j]) {
            (RailSource::Psu { v, i_limit }, Regime::Cv) => direction(v) * draws[j] > i_limit,
            (RailSource::Psu { v, .. }, Regime::Cc) => direction(v) * u[j] > v.abs(),
            _ => false,
        });
        match flip {
            None => return Ok(u),
            Some(j) => {
                reg[j] = if reg[j] == Regime::Cv { Regime::Cc } else { Regime::Cv };
                if let RailSource::Psu { v, .. } = src[j] {
                    u[j] = v;
                }
            }
        }
    }
    Err(loop_unsettled())
}

/// The earliest of every watch's next time, as an absolute instant, or
/// `None` when nothing moves toward a threshold. The event is due at the
/// earliest `t > t0 + 1e-15` (Rails point 4): a threshold some term would
/// reach sooner, as successive events closing on it geometrically do, is
/// still ahead, so its event is the first instant the kernel accepts rather
/// than none, which would leave the rail with no event at all.
pub fn next_event(t0: f64, watches: &[Watch]) -> Option<f64> {
    let dt = watches.iter().map(Watch::next).fold(f64::INFINITY, f64::min);
    if !dt.is_finite() {
        return None;
    }
    let floor = t0 + 1e-15;
    let t = t0 + dt;
    Some(if t > floor { t } else { floor.next_up() })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn none(_u: f64) -> (f64, f64) {
        (0.0, 0.0)
    }

    #[test]
    fn a_linear_battery_rail_is_the_closed_form_in_one_pass() {
        // E = 5, r = 1, loads 100 and 50 ohm as two contributions at u_p = 5:
        // I = u_p/R, g = 1/R, so A0 = 0 and G = 0.03.
        let (a_p, g_p) = (5.0 / 100.0 - 5.0 / 100.0 + 5.0 / 50.0 - 5.0 / 50.0, 1.0 / 100.0 + 1.0 / 50.0);
        let u = solve_battery(5.0, 1.0, a_p, g_p, &none, 5.0).unwrap();
        let want = 5.0 * (100.0 * 50.0 / 150.0) / (100.0 * 50.0 / 150.0 + 1.0);
        assert!((u - want).abs() < 1e-12, "{u} vs {want}");
    }

    #[test]
    fn an_ideal_battery_rail_is_the_emf() {
        assert_eq!(solve_battery(4.2, 0.0, 3.0, 1.0, &none, 0.0).unwrap(), 4.2);
    }

    #[test]
    fn a_direct_device_is_iterated_to_the_newton_tolerance() {
        // A 10 ohm direct resistor to ground on a 1 ohm battery.
        let direct = |u: f64| (u / 10.0, 0.1);
        let u = solve_battery(5.0, 1.0, 0.0, 0.0, &direct, 0.0).unwrap();
        assert!((u - 5.0 * 10.0 / 11.0).abs() < 1e-12);
    }

    #[test]
    fn the_cc_rail_solves_the_draw_to_the_limit() {
        // 0.1 A into 10 ohm: 1 V.
        let u = solve_cc(5.0, 0.1, 0.0, 0.1, &none, 5.0).unwrap();
        assert!((u - 1.0).abs() < 1e-15);
    }

    #[test]
    fn a_cc_rail_newton_past_the_setpoint_that_cannot_settle_gives_the_setpoint() {
        // 63 mA into the node shunt alone, a reverse LED's 3e-16 A rounding
        // one way or the other with the iterate's last bit: the iterates sit
        // one ulp apart at 3.1e10 V (F5f). With the draw at the setpoint
        // within the limit, the setpoint.
        let leak = |u: f64| (if u.to_bits() & 1 == 0 { 3.330669e-16 } else { 3.191891e-16 }, 0.0);
        assert_eq!(solve_cc(6.32, 0.063, 0.0, 2e-12, &leak, 0.12), Ok(6.32));
        // A draw past the limit at the setpoint keeps the Newton's failure.
        let past = |u: f64| if u == 6.32 { (1.0, 0.0) } else { leak(u) };
        assert!(solve_cc(6.32, 0.063, 0.0, 2e-12, &past, 0.12).is_err());
    }

    #[test]
    fn the_cc_entry_takes_the_highest_root_at_or_below_the_setpoint_and_lands_on_a_power_edge_as_an_error() {
        // Ruling G on the scalar draw, mirrored for a negative setpoint. A
        // chip inside [4.275, 5.775] V sinking 32 mA beside 125 ohm, on a 5 V
        // 50 mA PSU: 72 mA at the setpoint, at least 66.2 mA through the
        // window, at most 34.2 mA under it: no root at or below the
        // setpoint, the draw crossing the limit at the window's floor. The
        // Newton from the setpoint settles past it (6.25 V, unpowered).
        for dir in [1.0, -1.0] {
            let window = |u: f64| (4.275..=5.775).contains(&(dir * u));
            let edges = [dir * 4.275, dir * 5.775];
            let sink = move |u: f64| (u / 125.0 + if window(u) { dir * 0.032 } else { 0.0 }, 1.0 / 125.0);
            let i_at_v = sink(dir * 5.0).0;
            assert!((solve_cc(dir * 5.0, dir * 0.05, 0.0, 0.0, &sink, dir * 5.0).unwrap() - dir * 6.25).abs() < 1e-12, "the Newton's root past the setpoint");
            let landed = cc_entry_rail(dir * 5.0, dir * 0.05, 0.0, 0.0, &sink, i_at_v, &edges);
            assert!(landed.as_ref().is_err_and(|e| e.starts_with(EDGE_LANDING)), "dir {dir}: {landed:?}");
            // The last three evaluations straddle the edge: the hold's trigger
            // reads the chip flipping at each.
            let trace = std::cell::RefCell::new(Vec::new());
            let traced = |u: f64| {
                trace.borrow_mut().push(u);
                sink(u)
            };
            let _ = cc_entry_rail(dir * 5.0, dir * 0.05, 0.0, 0.0, &traced, i_at_v, &edges);
            let t = trace.borrow();
            let on: Vec<bool> = t[t.len() - 3..].iter().map(|&u| window(u)).collect();
            assert_eq!(on, [true, false, true], "dir {dir}");
            // Two roots: 50 ohm and a chip feeding 0.1634 / u - 0.032 inside the
            // window, on 5.7 V 80 mA. Powered, u^2 - 2.4 u - 8.17 = 0 at 4.3 V;
            // unpowered, 4 V. The concave powered draw sends the Newton from
            // the setpoint under the window, to the lower root.
            let feed = move |u: f64| {
                let w = dir * u;
                let (i, g) = if window(u) { (w / 50.0 + 0.032 - 0.1634 / w, 1.0 / 50.0 + 0.1634 / (w * w)) } else { (w / 50.0, 1.0 / 50.0) };
                (dir * i, g)
            };
            let i_at_v = feed(dir * 5.7).0;
            assert!((solve_cc(dir * 5.7, dir * 0.08, 0.0, 0.0, &feed, dir * 5.7).unwrap() - dir * 4.0).abs() < 1e-12, "the Newton's lower root");
            let u = cc_entry_rail(dir * 5.7, dir * 0.08, 0.0, 0.0, &feed, i_at_v, &edges).unwrap();
            assert!((u - dir * 4.3).abs() < 1e-12, "dir {dir}: the highest root, got {u}");
            // With no edge between its root and the setpoint, the Newton's root
            // itself, to the bit.
            let linear = |u: f64| (u / 50.0, 1.0 / 50.0);
            let newton_root = solve_cc(dir * 5.7, dir * 0.08, 0.0, 0.0, &linear, dir * 5.7).unwrap();
            assert_eq!(cc_entry_rail(dir * 5.7, dir * 0.08, 0.0, 0.0, &linear, linear(dir * 5.7).0, &[dir * 3.0, dir * 6.0]).unwrap().to_bits(), newton_root.to_bits());
        }
    }

    #[test]
    fn an_edge_at_the_setpoint_lands_a_flat_edge_by_the_root_does_not_and_a_landing_straddles_its_edge() {
        for dir in [1.0, -1.0] {
            // An edge at the setpoint itself: a chip powered from 4.275 V up
            // sinking 32 mA beside 125 ohm, on a 4.275 V, 50 mA PSU: 66.2 mA
            // at the setpoint, 34.2 mA just under it: a landing there.
            let floor = 4.75 * 0.9;
            let window = move |u: f64| (dir * u) >= floor;
            let sink = move |u: f64| (u / 125.0 + if window(u) { dir * 0.032 } else { 0.0 }, 1.0 / 125.0);
            let trace = std::cell::RefCell::new(Vec::new());
            let traced = |u: f64| {
                trace.borrow_mut().push(u);
                sink(u)
            };
            let landed = cc_entry_rail(dir * floor, dir * 0.05, 0.0, 0.0, &traced, sink(dir * floor).0, &[dir * floor]);
            assert!(landed.as_ref().is_err_and(|e| e.starts_with(EDGE_LANDING)), "dir {dir}: an edge at the setpoint is a landing: {landed:?}");
            // Its band reaches the setpoint, so `up` is read only after `dn`:
            // the last three evaluations still straddle it.
            let t = trace.borrow();
            let on: Vec<bool> = t[t.len() - 3..].iter().map(|&u| window(u)).collect();
            assert_eq!(on, [true, false, true], "dir {dir}");
            // A flat edge (nothing jumps there) 1e-13 V above the Newton's
            // root: the root stands, to the bit.
            let linear = |u: f64| (u / 50.0, 1.0 / 50.0);
            let root = solve_cc(dir * 5.7, dir * 0.08, 0.0, 0.0, &linear, dir * 5.7).unwrap();
            let got = cc_entry_rail(dir * 5.7, dir * 0.08, 0.0, 0.0, &linear, linear(dir * 5.7).0, &[root + dir * 1e-13]);
            assert_eq!(got.map(f64::to_bits), Ok(root.to_bits()), "dir {dir}");
        }
    }

    #[test]
    fn a_path_watch_on_the_nearest_two_thresholds_schedules_as_on_the_whole_list() {
        // BATRT: `rails::Nearest` keeps of every threshold pushed only the
        // nearest each way, which is all `Watch::next` reads of a path's
        // list. On lists of every kind the rail meets (the value's own
        // neighbourhood, ties, one reached-width off, behind the value,
        // NaN, infinities, empty sides) and with and without a drift cap,
        // the two give the same instant to the bit.
        let path = Rc::new(RailModes::new(vec![(3.0e3, -0.4), (0.0, -2.0e-3)], 0.0, None));
        let mut seed = 0x9e3779b97f4a7c15_u64;
        let mut rnd = move || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let u = 4.73;
        for case in 0..400 {
            let n = case % 23;
            let mut list: Vec<f64> = (0..n).map(|_| u + (rnd() - 0.5) * 10f64.powf(-6.0 * rnd())).collect();
            match case % 7 {
                0 => list.push(u),
                1 => list.push(u + 2.5 * REACHED_REL * u),
                2 => list.extend([f64::NAN, f64::INFINITY, f64::NEG_INFINITY]),
                3 => list.extend(list.clone()),
                _ => {}
            }
            let mut near = Nearest::new(u);
            list.iter().for_each(|&th| near.push(th));
            for cap in [None, Some(1e-5), Some(3e-3)] {
                let terms = vec![Motion::Path(Rc::clone(&path))];
                let full = Watch { value: u, thresholds: list.clone(), cap, terms: terms.clone() };
                let kept = Watch { value: u, thresholds: near.thresholds(), cap, terms };
                assert!(kept.thresholds.len() <= 2);
                assert_eq!(full.next().to_bits(), kept.next().to_bits(), "case {case} cap {cap:?}: {list:?}");
            }
        }
    }

    #[test]
    fn a_single_exponential_term_lands_on_its_threshold() {
        // vc from 0 toward 5 at rate -1000/s, f = 2 vc: the threshold 4 is
        // reached at vc = 2, t = ln(5/3)/1000.
        let w = Watch { value: 0.0, thresholds: vec![4.0], cap: None, terms: vec![Motion::Exp { coef: 2.0, vc0: 0.0, inf: 5.0, f: -1000.0 }] };
        let t = w.next();
        let vc = 5.0 - 5.0 * (-1000.0 * t).exp();
        assert!((2.0 * vc - (4.0 + 2.0 * REACHED_REL * 4.0)).abs() < 1e-14, "lands past the threshold by two reached-widths");
    }

    #[test]
    fn a_threshold_behind_every_moving_term_is_ignored() {
        let w = Watch { value: 3.0, thresholds: vec![2.9999999], cap: Some(1e-5), terms: vec![Motion::Line { rate: 1.0 }] };
        assert!((w.next() - 1e-5).abs() < 1e-18, "only the drift cap applies going up");
    }

    #[test]
    fn two_terms_take_half_the_distance_each() {
        let w = Watch { value: 0.0, thresholds: vec![], cap: Some(1e-5), terms: vec![Motion::Line { rate: 1.0 }, Motion::Line { rate: 2.0 }] };
        assert!((w.next() - 0.25e-5).abs() < 1e-18);
    }

    #[test]
    fn a_capacitors_demand_against_a_back_feed_keeps_cv() {
        // FXI, bug D: {5 V, 0.1 A}, a 1 mF capacitor (esr 5 ohm) at 0.11 V,
        // so 0.978 A of demand at the setpoint, and a 2.2 ohm path to an 8 V
        // source, -1.36 A at the setpoint. The total, -0.38 A, is past the
        // limit against the PSU's direction: the CC solution at the instant,
        // `u = 0.11 + 5 (0.1 - (u - 8) / 2.2)`, is 5.74 V, past the
        // setpoint, so the clamp keeps CV. The same
        // capacitor with the source at 0 V (2.27 A + 0.978 A) enters CC. A
        // negative setpoint mirrors both.
        let d = CapDemand::of(5.0, 1e-3, [(1e-3, 5.0, 5.0 - 0.11)]);
        let fed = |u: f64| ((u - 8.0) / 2.2, 1.0 / 2.2);
        assert_eq!(next_regime(Regime::Cv, 5.0, 0.1, true, 0.0, 0.0, &fed, 5.0, d, &Vec::new).unwrap().0, Regime::Cv);
        let grounded = |u: f64| (u / 2.2, 1.0 / 2.2);
        assert_eq!(next_regime(Regime::Cv, 5.0, 0.1, true, 0.0, 0.0, &grounded, 5.0, d, &Vec::new).unwrap().0, Regime::Cc);
        let d = CapDemand::of(-5.0, 1e-3, [(1e-3, 5.0, 5.0 - 0.11)]);
        let fed = |u: f64| ((u + 8.0) / 2.2, 1.0 / 2.2);
        assert_eq!(next_regime(Regime::Cv, -5.0, 0.1, true, 0.0, 0.0, &fed, -5.0, d, &Vec::new).unwrap().0, Regime::Cv);
        let grounded = |u: f64| (u / 2.2, 1.0 / 2.2);
        assert_eq!(next_regime(Regime::Cv, -5.0, 0.1, true, 0.0, 0.0, &grounded, -5.0, d, &Vec::new).unwrap().0, Regime::Cc);
    }

    #[test]
    fn a_rail_capacitor_below_the_setpoint_is_demand_and_one_at_it_adds_nothing() {
        // {5 V, 0.1 A} with only the rail node's shunt: 5e-12 A at V.
        let shunt = |u: f64| (1e-12 * u, 1e-12);
        let step = |demand: CapDemand| next_regime(Regime::Cv, 5.0, 0.1, true, 0.0, 0.0, &shunt, 5.0, demand, &Vec::new).unwrap().0;
        // Discharged, esr 0: unbounded, and the rail it holds is 0 V. The CC
        // candidate without it is 1e11 V, which the clamp alone would keep CV.
        let d = CapDemand::of(5.0, 1e-4, [(1e-4, 0.0, 5.0)]);
        assert_eq!(d, CapDemand { draw: f64::INFINITY, held: 0.0 });
        assert_eq!(step(d), Regime::Cc);
        // Charged to the setpoint, or above it: nothing.
        for deficit in [0.0, -1.0] {
            let d = CapDemand::of(5.0, 1e-4, [(1e-4, 0.0, deficit)]);
            assert_eq!(d, CapDemand::none(5.0), "deficit {deficit}");
            assert_eq!(step(d), Regime::Cv);
        }
        // esr 0.05: 100 A at the setpoint.
        let d = CapDemand::of(5.0, 1e-4, [(1e-4, 0.05, 5.0)]);
        assert!((d.draw - 100.0).abs() < 1e-12);
        assert_eq!(step(d), Regime::Cc);
        // esr 100: 50 mA, inside the limit with no load...
        let d = CapDemand::of(5.0, 1e-4, [(1e-4, 100.0, 5.0)]);
        assert_eq!(step(d), Regime::Cv);
        // ...and over it with 60 ohm (83.3 mA) beside it, although the load
        // alone is inside it.
        let load = |u: f64| (u / 60.0, 1.0 / 60.0);
        assert_eq!(next_regime(Regime::Cv, 5.0, 0.1, true, 0.0, 0.0, &load, 5.0, CapDemand::none(5.0), &Vec::new).unwrap().0, Regime::Cv);
        assert_eq!(next_regime(Regime::Cv, 5.0, 0.1, true, 0.0, 0.0, &load, 5.0, d, &Vec::new).unwrap().0, Regime::Cc);
        // Two capacitors share their charge at the rail; one above the setpoint
        // counts at V: 1 uF short by 4 V and 3 uF at it hold 5 - 1 = 4 V.
        let d = CapDemand::of(5.0, 4e-6, [(1e-6, 0.0, 4.0), (3e-6, 0.0, -2.0)]);
        assert_eq!(d.held, 4.0);
        // A negative setpoint: the deficit is in its direction, and so is the
        // rail it holds.
        let d = CapDemand::of(-5.0, 1e-4, [(1e-4, 0.0, 5.0)]);
        assert_eq!(d.held, 0.0);
        assert_eq!(next_regime(Regime::Cv, -5.0, 0.1, true, 0.0, 0.0, &shunt, -5.0, d, &Vec::new).unwrap().0, Regime::Cc);
    }

    #[test]
    fn a_threshold_closer_than_the_time_floor_still_has_an_event() {
        // Two terms close on 0.02 V geometrically; at 1e7 V/s the rail term's
        // share of a 1e-8 V distance is 5e-16 s away, under the kernel's floor
        // at t0 = 2e-9. The threshold is still ahead, so the event is the
        // first instant the kernel accepts.
        let t0 = 2e-9;
        let w = Watch { value: 0.02 - 1e-8, thresholds: vec![0.02], cap: None, terms: vec![Motion::Line { rate: 1e7 }, Motion::Line { rate: 1.0 }] };
        assert!(w.next() < 1e-15);
        let t = next_event(t0, &[w]).expect("an event");
        assert!(t > t0 + 1e-15 && t == (t0 + 1e-15).next_up(), "{t:e}");
        // Nothing moving toward any threshold: no event.
        let still = Watch { value: 0.0, thresholds: vec![1.0], cap: Some(1e-5), terms: vec![Motion::Line { rate: 0.0 }] };
        assert_eq!(next_event(t0, &[still]), None);
    }

    /// `∫0^t e^(f (t - s)) φ_k(s) ds` by composite Simpson, the reference for
    /// [`ramp_response`].
    fn ramp_response_by_quadrature(f: f64, k: f64, t: f64) -> f64 {
        let n = 20_000;
        let h = t / f64::from(n);
        let g = |s: f64| (f * (t - s)).exp() * exp_integral(-k, s);
        let mut sum = g(0.0) + g(t);
        for i in 1..n {
            sum += g(f64::from(i) * h) * if i % 2 == 1 { 4.0 } else { 2.0 };
        }
        sum * h / 3.0
    }

    #[test]
    fn the_ramp_response_is_its_integral_at_every_rate_and_through_resonance() {
        // Apart, at resonance, a hair off it either side, a nearly still rail,
        // a slow capacitor, a long and a nanosecond horizon.
        let cases = [
            (-1e3, 2e3, 1e-3),
            (-1e3, 1e3, 1e-3),
            (-1e3, 1e3 * (1.0 + 1e-9), 1e-3),
            (-1e3, 1e3 * (1.0 - 1e-6), 2e-3),
            (-1e3, 1e-8, 1e-3),
            (-1e-3, 5.0, 2.0),
            (-50.0, 0.0, 0.1),
            (-2e4, 2e3, 1e-9),
            (-0.9, 2e3, 5e-7),
            (-3e4, 2e3, 5e-7),
        ];
        for (f, k, t) in cases {
            let (got, want) = (ramp_response(f, k, t), ramp_response_by_quadrature(f, k, t));
            assert!((got - want).abs() <= 1e-10 * want.abs(), "J({f}, {k}, {t}) = {got:e}, quadrature {want:e}");
        }
        // The confluent ends in closed form: at resonance `∫0^t s e^(f s) ds`,
        // and on a still rail `(∫0^t e^(f s) ds - t) / f`.
        let (f, t): (f64, f64) = (-1e3, 1.5e-3);
        let resonance = (t * (f * t).exp() - exp_integral(f, t)) / f;
        assert!((ramp_response(f, -f, t) - resonance).abs() <= 1e-13 * resonance.abs());
        let still = (exp_integral(f, t) - t) / f;
        assert!((ramp_response(f, 0.0, t) - still).abs() <= 1e-12 * still.abs());
        // From a standing start it is t^2 / 2.
        assert!((ramp_response(-1.0, 1.0, 1e-9) - 0.5e-18).abs() <= 1e-27);
    }

    #[test]
    fn a_series_ended_early_has_the_bits_of_the_whole_one() {
        let whole = |first: f64, next: &dyn Fn(u32) -> f64, share: &dyn Fn(u32) -> f64| {
            let (mut term, mut sum) = (first, 0.0);
            for j in 0..30u32 {
                sum += term / share(j);
                term *= next(j);
            }
            sum
        };
        let mut z = -1.0f64;
        for i in 0..200_000u32 {
            z = if i % 2 == 0 { -f64::from(i) / 200_000.0 } else { z * 1e-3 };
            assert_eq!(phi2(z).to_bits(), whole(0.5, &|j| z / f64::from(j + 3), &|_| 1.0).to_bits(), "phi2({z:e})");
            for n in [1, 2, 3, 4] {
                assert_eq!(phi1_deriv(n, z).to_bits(), whole(1.0, &|j| z / f64::from(j + 1), &|j| f64::from(n + j + 1)).to_bits(), "phi1_deriv({n}, {z:e})");
            }
        }
    }

    #[test]
    fn the_ramp_charge_is_the_integral_of_the_ramp_response() {
        for (f, k, t) in [(-1e3, 2e3, 1e-3), (-1e3, 1e3, 1e-3), (-1e3, 1e3 * (1.0 + 1e-9), 1e-3), (-1e3, 1e-8, 1e-3), (-50.0, 0.0, 0.1), (-0.9, 2e3, 5e-7)] {
            let n = 20_000;
            let h = t / f64::from(n);
            let mut sum = ramp_response(f, k, 0.0) + ramp_response(f, k, t);
            for i in 1..n {
                sum += ramp_response(f, k, f64::from(i) * h) * if i % 2 == 1 { 4.0 } else { 2.0 };
            }
            let (got, want) = (ramp_charge(f, k, t), sum * h / 3.0);
            assert!((got - want).abs() <= 1e-10 * want.abs(), "K({f}, {k}, {t}) = {got:e}, quadrature {want:e}");
        }
        // From a standing start it is t^3 / 6.
        let small = ramp_charge(-1.0, 1.0, 1e-6);
        assert!((small - 1e-18 / 6.0).abs() <= 1e-6 * 1e-18 / 6.0, "{small:e}");
    }

    #[test]
    fn a_driven_crossing_is_the_first_root_on_either_monotone_piece() {
        // A 1 ms RC following a rail ramping from 0 at 1000 V/s (k = 10), against
        // a threshold at 0.34 u: the threshold outruns the node at first, then
        // the node's lag settles under 0.66 u and it crosses upward. A scan at
        // 1 ns finds the same root.
        let (f, k, s_a) = (-1e3, 10.0, 1e3);
        let (cphi, cj) = (-0.34 * s_a, -f * s_a);
        let g = |t: f64| cphi * exp_integral(-k, t) + cj * ramp_response(f, k, t);
        let t = driven_crossing(0.0, 0.0, cphi, cj, f, k, true).expect("a rising crossing");
        assert!(g(t) >= 0.0 && g(t.next_down()) < 0.0, "the first bit past the root: {t:e}");
        // g < 0 from 0 until the root, near 0.9 ms.
        let scan = (500_000..10_000_000u32).map(|i| f64::from(i) * 1e-9).find(|&s| g(s) >= 0.0).unwrap();
        assert!((t - scan).abs() <= 1e-9, "{t:e} against the scan's {scan:e}");
        assert_eq!(driven_crossing(0.0, 0.0, cphi, cj, f, k, false), None, "starting on the threshold and falling away is no crossing");
        // Below a fixed point that a rising threshold later overtakes: up on
        // the first piece, down on the second.
        let (c0, ce, cphi) = (0.4, -0.5, -50.0);
        let g = |t: f64| c0 + ce * (f * t).exp() + cphi * exp_integral(-k, t);
        let up = driven_crossing(c0, ce, cphi, 0.0, f, k, true).unwrap();
        let down = driven_crossing(c0, ce, cphi, 0.0, f, k, false).unwrap();
        assert!(g(up) >= 0.0 && g(up.next_down()) < 0.0 && up < 1e-3, "{up:e}");
        assert!(g(down) <= 0.0 && g(down.next_down()) > 0.0 && down > 1e-3, "{down:e}");
    }

    #[test]
    fn the_drift_bound_reaches_its_budget_at_its_time() {
        let b = DriftBound { c_sat: 1e-3, c1: 1.0, c2: 500.0, esr_eff: 0.05, inv_c_rail: 1e4, alpha: 0.999 };
        let t = b.time_to(RAIL_DRIFT_V);
        assert!((b.at(t) - RAIL_DRIFT_V).abs() <= 1e-12 * RAIL_DRIFT_V && b.at(0.5 * t) < RAIL_DRIFT_V, "{t:e}");
        let still = DriftBound { c_sat: 0.0, c1: 0.0, c2: 0.0, ..b };
        assert_eq!(still.time_to(RAIL_DRIFT_V), f64::INFINITY);
    }

    #[test]
    fn the_cap_segment_is_a_line_then_an_exponential() {
        let seg = CapSeg { t0: 0.0, u0: 0.0, u_inf: 1e11, k: 1e-8, slope: 1000.0, alpha: 1.0, beta: 0.0, ramp: 0.0, cf_frozen: 0.0, cf_count: 0, modes: None };
        assert_eq!(seg.at(1e-3), 1.0);
        let w = Watch { value: 0.0, thresholds: vec![5.0], cap: None, terms: vec![Motion::Seg(seg.clone())] };
        let t = w.next();
        assert!((seg.at(t) - 5.0 - 2.0 * REACHED_REL * 5.0).abs() < 1e-12);
    }

    #[test]
    fn the_cap_segment_rounds_at_the_rail_not_at_its_asymptote() {
        // A 74LS00 on a 100 uF rail at 0.1 A: u_inf near 1.4e7 V, whose last
        // bit is 1.9e-9 V. 20 us on, k dt = 1.4e-9 is past the line, and the
        // rail is the series `slope (dt - k dt^2 / 2 + k^2 dt^3 / 6)` (the
        // next term is 1e-27 of it) to an ulp of 5 V.
        let (u0, slope, k) = (4.98, 1000.0, 7.0e-5);
        let seg = CapSeg { t0: 0.0, u0, u_inf: u0 + slope / k, k, slope, alpha: 1.0, beta: 0.0, ramp: 0.0, cf_frozen: 0.0, cf_count: 0, modes: None };
        let dt = 2e-5;
        assert!(k * dt >= RAIL_CAP_LINEAR);
        let want = u0 + slope * (dt - k * dt * dt / 2.0 + k * k * dt * dt * dt / 6.0);
        assert!((seg.at(dt) - want).abs() <= 2e-15, "{:e} off", seg.at(dt) - want);
        assert!((seg.slope_at(dt) - slope * (1.0 - k * dt)).abs() <= 1e-12, "{:e}", seg.slope_at(dt));
    }

    /// The coupled CC rail's own linear system (`coupled_modes`' doc
    /// comment), integrated by RK4 in steps of at most `h` from rest, read at
    /// each of `times` (ascending): the rail `u = alpha q - alpha esr sum b
    /// vc` and the charge `q`, as increments.
    #[allow(clippy::too_many_arguments)]
    fn coupled_rk4(c_rail: f64, esr: f64, alpha: f64, k_q: f64, r0_q: f64, parts: &[Coupled], times: &[f64], h: f64) -> Vec<(f64, f64)> {
        let n = parts.len();
        let rail = |z: &[f64]| alpha * z[0] - alpha * esr * parts.iter().enumerate().map(|(i, p)| p.b * z[i + 1]).sum::<f64>();
        let rhs = |z: &[f64]| -> Vec<f64> {
            let u = rail(z);
            let mut d = vec![r0_q - k_q * z[0] - (alpha / c_rail) * parts.iter().enumerate().map(|(i, p)| p.b * z[i + 1]).sum::<f64>()];
            d.extend(parts.iter().enumerate().map(|(i, p)| p.f * z[i + 1] + p.gamma * u + p.r0));
            d
        };
        let add = |z: &[f64], k: &[f64], s: f64| z.iter().zip(k).map(|(a, b)| a + s * b).collect::<Vec<f64>>();
        let (mut z, mut t0, mut out) = (vec![0.0; n + 1], 0.0, Vec::new());
        for &t in times {
            let steps = ((t - t0) / h).ceil().max(1.0) as usize;
            let dt = (t - t0) / steps as f64;
            for _ in 0..steps {
                let k1 = rhs(&z);
                let k2 = rhs(&add(&z, &k1, 0.5 * dt));
                let k3 = rhs(&add(&z, &k2, 0.5 * dt));
                let k4 = rhs(&add(&z, &k3, dt));
                for j in 0..=n {
                    z[j] += dt * (k1[j] + 2.0 * k2[j] + 2.0 * k3[j] + k4[j]) / 6.0;
                }
            }
            t0 = t;
            out.push((rail(&z), z[0]));
        }
        out
    }

    #[test]
    fn the_coupled_cc_rail_is_its_systems_exact_solution() {
        // A 10 uF rail at 1 mS ramping from a 1 mA limit, against: 1 uF behind
        // 50 ohm (2e4/s, comparable to the rail), 10 nF behind 1 kohm (1e5/s)
        // still settling, and a partition whose draw moves but which follows
        // no rail (a forcing at its own rate); at esr 0 and at 0.05 ohm.
        let gs = 1e-12;
        let rc = |r: f64, c: f64, lag: f64| Coupled { f: -(1.0 / r + gs) / c, gamma: 1.0 / (r * c), b: -1.0 / r, r0: lag / (r * c) };
        let mut parts = vec![rc(50.0, 1e-6, 0.1), rc(1e3, 1e-8, 0.5)];
        parts.push(Coupled { f: -3e3, gamma: 0.0, b: -2e-3, r0: 40.0 });
        let times = [1e-7, 3e-6, 4e-5, 7e-4, 2e-2];
        for esr in [0.0, 0.05] {
            let (c_rail, g) = (1e-5, 1e-3 + 1.0 / 50.0 + 1.0 / 1e3);
            let alpha = 1.0 / (1.0 + g * esr);
            let (k_q, r0_q) = (alpha * g / c_rail, 100.0);
            let modes = coupled_modes(c_rail, esr, alpha, k_q, r0_q, &parts).expect("modes");
            // The rail and two followers are three states; the forcing adds one.
            assert_eq!(modes.len(), 4);
            let m = RailModes::new(modes, 0.0, (esr > 0.0).then(|| (k_q + alpha / (esr * c_rail), r0_q, 1.0 / (esr * c_rail))));
            for (&t, &(u, q)) in times.iter().zip(&coupled_rk4(c_rail, esr, alpha, k_q, r0_q, &parts, &times, 2e-8)) {
                let (gu, gq) = (m.du(t), m.charge(0.0, t));
                assert!((gu - u).abs() <= 1e-8 * u.abs().max(1e-6), "esr {esr} t {t:e}: rail {gu:e} against {u:e}");
                assert!((gq - q).abs() <= 1e-8 * q.abs().max(1e-6), "esr {esr} t {t:e}: charge {gq:e} against {q:e}");
            }
        }
        // A partition whose coupling is not passive is not a modal path.
        assert_eq!(coupled_modes(1e-5, 0.0, 1.0, 100.0, 100.0, &[Coupled { f: -1e3, gamma: 1e3, b: 1e-3, r0: 0.0 }]), None);
    }

    #[test]
    fn the_coupled_cell_rail_is_its_systems_exact_solution() {
        // A 0.5 ohm cell (kappa about -0.49) draining at -2 mV/s, against: a
        // 1 uF behind 50 ohm (2e4/s) and a 10 nF behind 1 kohm (1e5/s), each
        // charging from the rail (b < 0, gamma > 0: c > 0, the rail rising
        // as they fill), a partition weakly coupled to within 1e-6 of its own
        // rate, and one that moves its draw but follows no rail. Against the
        // same system by RK4: `e' = f e + gamma du + r0`, `du = rho τ + kappa
        // sum b e`.
        let gs = 1e-12;
        let rc = |r: f64, c: f64, lag: f64| Coupled { f: -(1.0 / r + gs) / c, gamma: 1.0 / (r * c), b: -1.0 / r, r0: lag / (r * c) };
        let mut parts = vec![rc(50.0, 1e-6, 0.1), rc(1e3, 1e-8, 0.5), Coupled { f: -3e3, gamma: 1e-3, b: -1e-6, r0: 2.0 }];
        parts.push(Coupled { f: -7e2, gamma: 0.0, b: -2e-3, r0: 40.0 });
        let (kappa, rho) = (-0.5 / (1.0 + 0.5 * (1.0 / 50.0 + 1e-3 + 1e-2)), -2e-3);
        let modes = cell_modes(kappa, rho, &parts).expect("modes");
        // Three followers, the line, and the forcing.
        assert_eq!(modes.len(), 5);
        let du = |e: &[f64], t: f64| rho * t + kappa * parts.iter().zip(e).map(|(p, x)| p.b * x).sum::<f64>();
        let times = [1e-7, 3e-6, 4e-5, 7e-4, 2e-2];
        let (mut e, mut t0) = (vec![0.0; parts.len()], 0.0f64);
        let h: f64 = 2e-8;
        for &t in &times {
            let steps = ((t - t0) / h).ceil().max(1.0) as usize;
            let dt = (t - t0) / steps as f64;
            for i in 0..steps {
                let ts = t0 + i as f64 * dt;
                let rhs = |e: &[f64], tt: f64| -> Vec<f64> {
                    let u = du(e, tt);
                    parts.iter().zip(e).map(|(p, x)| p.f * x + p.gamma * u + p.r0).collect()
                };
                let add = |a: &[f64], k: &[f64], s: f64| a.iter().zip(k).map(|(x, y)| x + s * y).collect::<Vec<f64>>();
                let k1 = rhs(&e, ts);
                let k2 = rhs(&add(&e, &k1, 0.5 * dt), ts + 0.5 * dt);
                let k3 = rhs(&add(&e, &k2, 0.5 * dt), ts + 0.5 * dt);
                let k4 = rhs(&add(&e, &k3, dt), ts + dt);
                for j in 0..e.len() {
                    e[j] += dt * (k1[j] + 2.0 * k2[j] + 2.0 * k3[j] + k4[j]) / 6.0;
                }
            }
            t0 = t;
            let want = du(&e, t);
            let got: f64 = modes.iter().map(|&(k, s)| s * exp_integral(-k, t)).sum();
            assert!((got - want).abs() <= 1e-8 * want.abs().max(1e-9), "t {t:e}: path {got:e} against {want:e}");
        }
        // Couplings of both signs are no modal path; neither is an unstable one.
        let mixed = [Coupled { f: -1e3, gamma: 1e3, b: -1e-3, r0: 0.0 }, Coupled { f: -2e3, gamma: 1e3, b: 1e-3, r0: 0.0 }];
        assert_eq!(cell_modes(-0.5, 0.0, &mixed), None);
        assert_eq!(cell_modes(-1e3, 0.0, &[Coupled { f: -1.0, gamma: 1e3, b: -1e-3, r0: 0.0 }]), None);
    }

    #[test]
    fn a_sum_of_monotone_terms_crosses_where_a_scan_finds_it() {
        // Two rail modes that turn the sum back: up fast, down slow, through a
        // level twice; and a capacitor that follows them past a threshold.
        let terms = [(2.0, Basis::Phi(1e4)), (-1.0, Basis::Phi(10.0))];
        let s = ExpSum { c0: -2e-5, terms: &terms };
        let t = s.first_crossing(true).expect("up");
        let scan = (1..2_000_000u32).map(|i| f64::from(i) * 1e-9).find(|&x| s.at(x) >= 0.0).unwrap();
        assert!((t - scan).abs() <= 1e-9 && s.at(t) >= 0.0, "{t:e} against {scan:e}");
        let t2 = s.first_crossing(false).expect("back down");
        assert!(t2 > t && s.at(t2) <= 0.0 && s.at(0.5 * (t + t2)) > 0.0, "{t2:e}");
        // An exponential, a mode and a capacitor's response to it: the
        // crossing near 2.2e-4 s, where 1500 φ_5e3 reaches about 0.2.
        let terms = [(-0.7, Basis::Exp(-2e5)), (1500.0, Basis::Phi(5e3)), (2e5, Basis::J(-2e5, 5e3))];
        let s = ExpSum { c0: -0.2, terms: &terms };
        let t = s.first_crossing(true).expect("a crossing");
        let scan = (1..500_000u32).map(|i| f64::from(i) * 1e-9).find(|&x| s.at(x) >= 0.0).unwrap();
        assert!((t - scan).abs() <= 1e-9, "{t:e} against {scan:e}");
        // A level the sum never reaches.
        let terms = [(1.0, Basis::Phi(1e3))];
        assert_eq!(ExpSum { c0: -2e-3, terms: &terms }.first_crossing(true), None);
    }

    #[test]
    fn the_merged_search_finds_the_first_crossing_a_dense_scan_finds() {
        // Sums shaped as a driven node less a threshold riding the same rail
        // (each mode's line and the capacitor's response to it nearly
        // cancelling, as in corpus 07's switch-on), resonant pairs within a
        // few parts per thousand and within 1e-8 (a weakly coupled
        // partition's own mode), a line mode, and levels on either side.
        // The windowed search is no reference here: on such sums its window
        // bounds cancel so badly that its bisection branches without end.
        let mut seed = 0x2545_f491_4f6c_dd1du64;
        let mut rnd = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let (mut found, mut checked) = (0, 0);
        for case in 0..1500 {
            let f = -(10f64).powf(-1.0 + 6.0 * rnd());
            let modes = 1 + (rnd() * 4.0) as usize;
            let mut terms = Vec::new();
            if rnd() < 0.8 {
                terms.push(((rnd() - 0.5) * 2.0, Basis::Exp(f)));
            }
            let (sx, dth, dx) = (rnd(), rnd(), rnd() - 0.2);
            let mut slow = -f;
            for j in 0..modes {
                let k = match (case + j) % 5 {
                    0 => -f * (1.0 + (rnd() - 0.5) * if case % 2 == 0 { 0.01 } else { 1e-8 }),
                    1 => 0.0,
                    _ => (10f64).powf(-2.0 + 7.0 * rnd()),
                };
                if k > 0.0 {
                    slow = slow.min(k);
                }
                let s = (rnd() - 0.4) * (10f64).powf(6.0 * rnd());
                let w = (sx + 0.3 * rnd()) * s * -f;
                terms.push(((sx - dth) * s, Basis::Phi(k)));
                terms.push((dx * w, Basis::J(f, k)));
            }
            let c0 = (rnd() - 0.5) * (10f64).powf(-3.0 + 3.0 * rnd());
            let sum = ExpSum { c0, terms: &terms };
            let scale = |t: f64| c0.abs() + terms.iter().map(|&(c, b)| (c * b.at(t)).abs()).sum::<f64>();
            for rising in [true, false] {
                let dir = if rising { 1.0 } else { -1.0 };
                let g = |t: f64| dir * sum.at(t);
                let got = sum.first_crossing(rising);
                checked += 1;
                // A dense scan up to the crossing (or past every rate's
                // settling): the first sample at or past 0 after one below.
                let end = got.unwrap_or(200.0 / slow).min(1e6);
                let mut armed = g(0.0) < 0.0;
                let mut first = None;
                for i in 1..=40_000 {
                    let x = i as f64 / 40_000.0;
                    let t = end * if i < 20_000 { (10f64).powf(-12.0 * (1.0 - 2.0 * x)) * 0.5 } else { x };
                    let v = g(t);
                    let tol = 1e-9 * scale(t);
                    if !armed {
                        armed = v < -tol;
                    } else if v > tol && t < end * (1.0 - 1e-9) {
                        first = Some(t);
                        break;
                    }
                }
                match got {
                    Some(t) => {
                        found += 1;
                        assert!(g(t) >= 0.0 && g(t.next_down()) < 0.0 || g(t).abs() <= 1e-12 * scale(t), "case {case} rising {rising}: {t:e} is no root {terms:?} c0 {c0:e}");
                        assert!(first.is_none(), "case {case} rising {rising}: crossed at {:e} before {t:e} {terms:?} c0 {c0:e}", first.unwrap());
                    }
                    None => assert!(first.is_none(), "case {case} rising {rising}: missed a crossing at {:e} {terms:?} c0 {c0:e}", first.unwrap()),
                }
            }
        }
        assert!(found > checked / 10, "{found} crossings of {checked}");
    }

    #[test]
    fn a_crossing_on_a_draining_cells_line_is_the_first_root() {
        // A 1 ms RC charging from 0 toward 0.6 against a threshold at 0.5,
        // with lines that: do nothing (one crossing up at ln 6 ms); pull it
        // down past its peak (up near 2 ms, back down near 4.5 ms); pull it
        // down too steeply to reach it (none); and push it up sooner.
        let f = -1e3;
        for (cl, cj) in [(0.0, 0.0), (-20.0, 5.0), (-400.0, 0.0), (30.0, -2e3)] {
            let g = |t: f64| 0.1 - 0.6 * (f * t).exp() + cl * t + cj * ramp_response(f, 0.0, t);
            for rising in [true, false] {
                let got = line_crossing(0.1, -0.6, cl, cj, f, rising, 1e-2);
                let mut prev = g(0.0);
                let mut scan = None;
                for i in 1..1_000_000u32 {
                    let t = f64::from(i) * 1e-8;
                    let v = g(t);
                    if (rising && prev < 0.0 && v >= 0.0) || (!rising && prev > 0.0 && v <= 0.0) {
                        scan = Some(t);
                        break;
                    }
                    prev = v;
                }
                match (got, scan) {
                    (Some(a), Some(b)) => assert!((a - b).abs() <= 1e-8, "cl {cl} cj {cj} rising {rising}: {a:e} against {b:e}"),
                    (a, b) => assert_eq!(a.is_some(), b.is_some(), "cl {cl} cj {cj} rising {rising}: {a:?} against {b:?}"),
                }
            }
        }
    }

    #[test]
    fn a_bounded_crossing_search_finds_the_root_before_a_turn_past_its_end() {
        // CLK: g(t) = 1 - 2 e^(-1000 t) - 0.01 t, a capacitor charging to its
        // threshold while a draining cell's line pulls it down. It rises
        // through 0 near ln 2 / 1000 and turns where its slope 2000 e^(-1000 t)
        // meets 0.01, at ln(2e5) / 1000 = 12.2 ms, then falls to -inf. Searched
        // until 1 ms, the turn lies past the end: the search dropped it, read
        // the limit (-inf) as where the sum goes from 0, and found no root.
        // By hand: t0 = ln 2 / 1000 = 693.147 us, g(t0) = -0.01 t0 =
        // -6.931e-6, g'(t0) = 1000 - 0.01, so the root is t0 + 6.931e-6 /
        // 999.99 = 693.154 us (the next Newton term, g'' d^2 / (2 g'), is
        // 2.4e-14 s).
        let terms = [(-2.0, Basis::Exp(-1000.0)), (-0.01, Basis::Phi(0.0))];
        let s = ExpSum { c0: 1.0, terms: &terms };
        let t0 = std::f64::consts::LN_2 / 1000.0;
        let want = t0 + 0.01 * t0 / (1000.0 - 0.01);
        for until in [1e-3, 0.0122, f64::INFINITY] {
            let got = s.first_crossing_until(true, until).unwrap_or_else(|| panic!("no root until {until:e}"));
            assert!((got - want).abs() <= 1e-13, "until {until:e}: {got:e} against {want:e}");
        }
        // A root past the end stays unsearched: none until 0.6 ms.
        assert_eq!(s.first_crossing_until(true, 6e-4), None);
        // The falling side: from the turn's far side down to 0 again, -g's
        // first crossing; ~ (1 - 2e^(-1000 t)) / 0.01, near 100 s. Until 1 ms
        // it is not there, and the turn past the end does not invent it.
        assert_eq!(s.first_crossing_until(false, 1e-3), None);
    }

    #[test]
    fn a_root_far_from_both_ends_of_a_wide_bracket_is_found_to_the_last_bit() {
        // SHIPV-D A1 (property seed 2299, its numbers): two fast transients
        // (3 us and 2.2 us) die within 0.1 ms, after which the sum is
        // g(t) = c0 - 3.8614e-4 t - 0.0707566 e^(-3.70366 t), rising through
        // 0 where e^(-3.70366 t) = (c0 - 3.8614e-4 t) / 0.0707566.
        // By hand: c0 / 0.0707566 = 0.9977534, so 3.70366 t = -ln 0.9977534 +
        // 3.8614e-4 t / c0 = 2.24907e-3 + 5.4696e-3 t, t = 2.24907e-3 /
        // (3.70366 - 0.00547) = 608.15 us. The turn of the sum lies past the
        // bracket's end (18.09 ms), so the piece is [0, 18.09 ms]: its first
        // guess, on the chord, is 18.03 ms, and the root is 30 times earlier.
        // Newton reaches it from below in five passes, where the sum reads
        // -2.5e-122 (0.14 e^(-457166 t), under slow terms that cancel to 0)
        // for some 450 doubles: 0.07 rounds at 1.4e-17, a slope of 0.26 makes
        // that 5e-17 s, and a double at 0.6 ms is 1.1e-19 s. It walked 195 of
        // them, ran out, and answered with its first guess.
        let terms = [
            (-0.00038614143477201434, Basis::Phi(0.0)),
            (-1.3470040406649275, Basis::Exp(-334002.0737719126)),
            (-0.07075663341507692, Basis::Exp(-3.703661661423753)),
            (-0.13993789442364182, Basis::Exp(-457166.4024448495)),
        ];
        let s = ExpSum { c0: 7.05976754213347e-2, terms: &terms };
        let until = 1.808767890726123e-2;
        let got = s.first_crossing_until(true, until).expect("a root");
        assert!((got - 608.15e-6).abs() <= 5e-9, "{got:e}");
        // To the last bit: at or past 0 there, and below it just before
        // (within the sum's own rounding, 64 ulps of its 0.07 terms).
        assert!(s.at(got) >= 0.0, "g {:e}", s.at(got));
        assert!(s.at(got - 1e-15) < 0.0);
    }

    /// `f()` on a thread of its own, or a failure after `secs`: a search
    /// that never ends fails its test instead of hanging the suite.
    fn returns_within<T: Send + 'static>(secs: u64, f: impl FnOnce() -> T + Send + 'static) -> T {
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let _ = tx.send(f());
        });
        match rx.recv_timeout(std::time::Duration::from_secs(secs)) {
            Ok(v) => v,
            Err(std::sync::mpsc::RecvTimeoutError::Timeout) => panic!("did not return within {secs} s"),
            Err(std::sync::mpsc::RecvTimeoutError::Disconnected) => panic!("failed (above)"),
        }
    }

    /// The sum term by term, outside any search's count.
    fn sum_at(c0: f64, terms: &[(f64, Basis)], t: f64) -> f64 {
        terms.iter().fold(c0, |acc, &(a, b)| acc + a * b.at(t))
    }

    /// The first crossing a dense scan of `[0, end]` finds (log-spaced near
    /// 0, then even), bisected to the last bit: a sample clearly below 0
    /// (by `tol` of the terms' scale) arms it and the next clearly at or
    /// past 0 brackets it. `None` without one.
    fn dense_first(c0: f64, terms: &[(f64, Basis)], rising: bool, end: f64) -> Option<f64> {
        let dir = if rising { 1.0 } else { -1.0 };
        let g = |t: f64| dir * sum_at(c0, terms, t);
        let scale = |t: f64| c0.abs() + terms.iter().map(|&(c, b)| (c * b.at(t)).abs()).sum::<f64>();
        let (mut armed, mut last) = (g(0.0) < -1e-9 * scale(0.0), 0.0f64);
        for i in 1..=40_000 {
            let x = f64::from(i) / 40_000.0;
            let t = end * if i < 20_000 { (10f64).powf(-12.0 * (1.0 - 2.0 * x)) * 0.5 } else { x };
            let v = g(t);
            if !armed {
                armed = v < -1e-9 * scale(t);
            } else if v >= 0.0 {
                let (mut lo, mut hi) = (last, t);
                while lo.next_up() < hi {
                    let mid = lo + 0.5 * (hi - lo);
                    if !(mid > lo && mid < hi) {
                        break;
                    }
                    if g(mid) >= 0.0 {
                        hi = mid;
                    } else {
                        lo = mid;
                    }
                }
                return Some(hi);
            }
            if v < 0.0 {
                last = t;
            }
        }
        None
    }

    /// Cold 530 tpl 5's four sums at its first growing aim (t = 12.75 ms): the
    /// 555's trigger and threshold nodes less their thresholds, each riding a
    /// CC rail capacitor's segment at `k = -5.2 /s` (FIXHANG). Each falls
    /// from below 0 without bound: no crossing either way.
    fn cold_530_sums() -> Vec<(f64, Vec<(f64, Basis)>)> {
        let (f1, f2, k) = (-12386.780081450699, -12735.842555828598, -5.205397082477625);
        vec![
            (-4.33988543596721, vec![(-0.0006867668192516163, Basis::Exp(f1)), (-143.48496745073487, Basis::Phi(k)), (107116.30941569278, Basis::J(f1, k))]),
            (-4.939333754183126, vec![(-0.0006867668192516163, Basis::Exp(f1)), (-286.96993490146974, Basis::Phi(k)), (107116.30941569278, Basis::J(f1, k))]),
            (-4.272436649379425, vec![(-0.06813555340703648, Basis::Exp(f2)), (-143.48496745073487, Basis::Phi(k)), (210.4074004024467, Basis::J(f2, k))]),
            (-4.871884967595341, vec![(-0.06813555340703648, Basis::Exp(f2)), (-286.96993490146974, Basis::Phi(k)), (210.4074004024467, Basis::J(f2, k))]),
        ]
    }

    #[test]
    fn a_growing_drive_mode_is_searched_on_its_merged_form_to_its_growth_horizon() {
        // FIXHANG (1): a CC rail capacitor's segment under a load whose draw
        // falls as the rail rises grows (`k = alpha G / C_rail < 0`), and a
        // partition it drives is a sum with `Phi(k)` and `J(f, k)`, `k < 0`.
        // The merged form took no such rate, and the windowed search ran its
        // windows out to 679 s, where the terms overflowed and cancelled to
        // NaN and its bisection split both halves to depth 200 (cold 530 tpl
        // 5 froze inside one rail event). Taken by rate, the growing mode is
        // one more rate of the exponential polynomial: 530/5's sums, which
        // fall without bound from below 0, have no crossing, at once.
        let sums = cold_530_sums();
        let used = returns_within(10, move || {
            let mut most = 0;
            for (c0, terms) in &sums {
                for rising in [true, false] {
                    assert_eq!(ExpSum { c0: *c0, terms }.first_crossing(rising), None, "c0 {c0:e} rising {rising}");
                    most = most.max(search_work_used());
                }
            }
            most
        });
        assert!(used <= 64, "{used} units of work for a sum its bounds dismiss");
        // Growing sums with a crossing, each against a dense scan of its
        // horizon: a rail running away through a threshold (and the
        // capacitor following it), and a decaying rise that a slow growing
        // pull turns back (up near 0.07 s, down again near 2.6 s).
        let cases: Vec<(f64, Vec<(f64, Basis)>)> = vec![
            (-1.0, vec![(0.5, Basis::Phi(-5.0)), (-0.2, Basis::Exp(-1000.0)), (3.0, Basis::J(-1000.0, -5.0))]),
            (-0.5, vec![(2.0, Basis::Phi(3.0)), (-1e-4, Basis::Phi(-2.0)), (0.01, Basis::J(-50.0, -2.0))]),
            (-0.5, vec![(2.0, Basis::Phi(3.0)), (-1e-4, Basis::Phi(-2.0)), (0.3, Basis::Phi(0.0))]),
        ];
        let mut found = 0;
        for (c0, terms) in &cases {
            let s = ExpSum { c0: *c0, terms };
            let h = s.growth_horizon();
            assert!(h.is_finite());
            for rising in [true, false] {
                let got = s.first_crossing(rising);
                let want = dense_first(*c0, terms, rising, 20.0);
                match (got, want) {
                    (Some(a), Some(b)) => {
                        found += 1;
                        assert!((a - b).abs() <= 4.0 * f64::EPSILON * b, "c0 {c0:e} rising {rising}: {a:e} against {b:e}");
                    }
                    (a, b) => assert_eq!(a, b, "c0 {c0:e} rising {rising} {terms:?}"),
                }
            }
        }
        assert_eq!(found, 4, "the rising crossings, and the turned-back sums' falling ones");
    }

    #[test]
    fn a_value_that_is_not_finite_ends_its_branch_of_the_windowed_search() {
        // FIXHANG (2): 530/5's sums on the windowed search itself, with no
        // horizon: the windows double out to where `e^(5.2 τ)` overflows and
        // `Phi` and `J` cancel to NaN. A range or a midpoint that is not
        // finite read as "maybe" split both halves of every window to depth
        // 200; now it establishes no root, and the scan stops where the sum
        // can be evaluated no further.
        let sums = cold_530_sums();
        let used = returns_within(10, move || {
            let mut most = 0;
            for (c0, terms) in &sums {
                for rising in [true, false] {
                    let s = ExpSum { c0: *c0, terms };
                    begin_search();
                    let got = s.first_crossing_scan(rising, f64::INFINITY);
                    assert!(!end_search(), "c0 {c0:e} rising {rising}: ran out");
                    assert_eq!(got, None, "c0 {c0:e} rising {rising}");
                    most = most.max(search_work_used());
                }
            }
            most
        });
        assert!(used <= 20_000, "{used} units of work");
    }

    #[test]
    fn a_sum_said_to_stay_clear_does_and_the_common_ones_are_said_to() {
        // The bound against the sum itself, sampled: three rates like a pin
        // and CTL on a rail that moves as one mode, at values from far off
        // zero down to near it. A bound that proved nothing would pass the
        // first half, so how often it does is asserted as well.
        let mut seed = 0x9e37_79b9_7f4a_7c15u64;
        let mut unit = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let (mut said, mut kept) = (0, 0);
        for _ in 0..20_000 {
            let [f, f2, k] = [0; 3].map(|_| 10f64.powf(6.0 * unit()));
            let mut a = |scale: f64| scale * (2.0 * unit() - 1.0) * 10f64.powf(-3.0 * unit());
            let terms = [(a(5.0), Basis::Exp(-f)), (a(5.0), Basis::Exp(-f2)), (a(1.0) * k, Basis::Phi(k)), (a(1.0) * k * f, Basis::J(-f, k)), (a(1.0) * k * f2, Basis::J(-f2, k))];
            let s = ExpSum { c0: a(5.0), terms: &terms };
            let until = 10f64.powf(-7.0 * unit());
            let up = s.at(0.0) > 0.0;
            let keeps = (0..=200).all(|i| (s.at(until * f64::from(i) / 200.0) > 0.0) == up);
            kept += i32::from(keeps);
            if s.stays_clear(until) {
                said += 1;
                assert!(keeps, "{} {terms:?} over {until:e}", s.c0);
                assert_eq!((s.first_crossing_scan(true, until), s.first_crossing_scan(false, until)), (None, None), "{} {terms:?} over {until:e}", s.c0);
            }
        }
        assert!(said * 3 > kept * 2, "said of {said} of the {kept} that keep their sign");
        assert!(!ExpSum { c0: 1.0, terms: &[(1e-3, Basis::Phi(-5.0))] }.stays_clear(1e-6), "a growing mode proves nothing");
        assert!(!ExpSum { c0: 1.0, terms: &[(0.0, Basis::Phi(0.0))] }.stays_clear(f64::INFINITY), "nor does a value that is not finite");
    }

    #[test]
    fn a_sum_said_to_fall_short_does_and_most_that_do_are_said_to() {
        // A rail's path to a level, and a pin on it to a threshold, at an
        // instant from a nanosecond to a second on. As above, how often the
        // bound decides is asserted too.
        let mut seed = 0x2545_f491_4f6c_dd1du64;
        let mut unit = || {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed >> 11) as f64 / (1u64 << 53) as f64
        };
        let (mut said, mut short, mut early) = (0, 0, 0);
        for i in 0..20_000 {
            let rates = [0; 4].map(|_| 10f64.powf(6.0 * unit()));
            let mut a = |scale: f64| scale * (2.0 * unit() - 1.0) * 10f64.powf(-3.0 * unit());
            let mut terms: Vec<(f64, Basis)> = rates.iter().map(|&k| (a(1.0) * k, Basis::Phi(k))).collect();
            if i % 2 == 1 {
                terms.extend([(a(5.0), Basis::Exp(-rates[0])), (a(1.0) * rates[1] * rates[0], Basis::J(-rates[0], rates[1]))]);
            }
            let s = ExpSum { c0: a(2.0), terms: &terms };
            let tau = 10f64.powf(-9.0 * unit());
            let dir = if unit() < 0.5 { 1.0 } else { -1.0 };
            let below = dir * s.at(tau) < 0.0;
            short += i32::from(below);
            if s.falls_short(dir, tau) {
                said += 1;
                assert!(below, "{} {terms:?} at {tau:e}", s.c0);
            }
            let clear = s.clear_until(dir).min(1.0);
            if clear > 0.0 {
                early += 1;
                assert!((0..200).all(|j| dir * s.at(clear * f64::from(j) / 200.0) < 0.0), "{} {terms:?} before {clear:e}", s.c0);
            }
        }
        assert!(said * 10 > short * 8, "said of {said} of the {short} that fall short");
        assert!(early > 4_000, "{early}");
        let growing = ExpSum { c0: -1.0, terms: &[(1e-3, Basis::Phi(-5.0))] };
        assert!(!growing.falls_short(1.0, 1e-6) && growing.clear_until(1.0) == 0.0, "a growing mode proves nothing");
    }

    #[test]
    fn any_sum_the_type_admits_is_searched_within_the_work_bound() {
        // FIXHANG (2), the property: random sums over the whole space the
        // type admits, decaying, line and growing modes, rates from 1e-9 to
        // 1e9 and coefficients from 1e-12 to 1e12, with NaN and infinite
        // coefficients and rates injected, more distinct rates than the
        // merged form takes (the windowed search), levels either side, a
        // horizon or none. Every search returns, spends at most
        // `SEARCH_WORK_LIMIT` (most use a few hundred), and never runs out;
        // every answer of a sum that evaluates finitely is the first crossing
        // a dense scan finds.
        let most = returns_within(600, || {
            let mut seed = 0x9e37_79b9_7f4a_7c15u64;
            let mut rnd = move || {
                seed ^= seed << 13;
                seed ^= seed >> 7;
                seed ^= seed << 17;
                (seed >> 11) as f64 / (1u64 << 53) as f64
            };
            let (mut most, mut found, mut checked) = (0u64, 0, 0);
            for case in 0..3000 {
                let n = 1 + (rnd() * if case % 7 == 0 { 24.0 } else { 6.0 }) as usize;
                let mut terms = Vec::new();
                let mut odd = false;
                for _ in 0..n {
                    let rate = (10f64).powf(-9.0 + 18.0 * rnd());
                    let k = match (rnd() * 6.0) as u32 {
                        0 => 0.0,
                        1 | 2 => -rate * if rnd() < 0.5 { 1e-6 } else { 1.0 },
                        _ => rate,
                    };
                    let mut c = (rnd() - 0.5) * (10f64).powf(-12.0 + 24.0 * rnd());
                    let mut f = -(10f64).powf(-9.0 + 18.0 * rnd());
                    if rnd() < 0.02 {
                        odd = true;
                        c = [f64::NAN, f64::INFINITY, f64::NEG_INFINITY][(rnd() * 3.0) as usize % 3];
                    }
                    if rnd() < 0.01 {
                        odd = true;
                        f = f64::NAN;
                    }
                    terms.push((c, match (rnd() * 3.0) as u32 {
                        0 => Basis::Exp(f),
                        1 => Basis::Phi(k),
                        _ => Basis::J(f, k),
                    }));
                }
                let c0 = (rnd() - 0.5) * (10f64).powf(-6.0 + 9.0 * rnd());
                let until = if rnd() < 0.5 { f64::INFINITY } else { (10f64).powf(-9.0 + 12.0 * rnd()) };
                let s = ExpSum { c0, terms: &terms };
                for rising in [true, false] {
                    let got = s.first_crossing_until(rising, until);
                    let used = search_work_used();
                    assert!(take_search_runaway().is_none(), "case {case} ran out after {used}: c0 {c0:e} {terms:?}");
                    assert!(used <= SEARCH_WORK_LIMIT, "case {case}: {used}");
                    most = most.max(used);
                    if let Some(t) = got {
                        assert!(t > 0.0 && t <= until && t.is_finite(), "case {case}: {t:e} until {until:e}");
                    }
                    // The oracle, on sums it can judge: finite everywhere it
                    // looks, armed below 0 at the start, and a window short
                    // enough for its samples.
                    let end = until.min(s.growth_horizon()).min(1e3);
                    if odd || !(end > 0.0) || terms.iter().any(|&(c, b)| !(c * b.at(end)).is_finite()) {
                        continue;
                    }
                    let fastest = terms.iter().map(|&(_, b)| b.rates().0).fold(0.0f64, f64::max);
                    if fastest * end > 1e6 || terms.len() > 6 {
                        continue;
                    }
                    let dir = if rising { 1.0 } else { -1.0 };
                    if !(dir * c0 + terms.iter().map(|&(c, b)| dir * c * b.at(0.0)).sum::<f64>() < 0.0) {
                        continue;
                    }
                    checked += 1;
                    let want = dense_first(c0, &terms, rising, end);
                    match (got, want) {
                        (Some(a), Some(b)) => {
                            found += 1;
                            assert!(a <= b * (1.0 + 1e-9) + 1e-300, "case {case} rising {rising}: {a:e} after the scan's {b:e}: c0 {c0:e} {terms:?}");
                            let g = |t: f64| dir * sum_at(c0, &terms, t);
                            let scale = c0.abs() + terms.iter().map(|&(c, b)| (c * b.at(a)).abs()).sum::<f64>();
                            assert!(g(a) >= -1e-9 * scale, "case {case} rising {rising}: {a:e} is no root: c0 {c0:e} {terms:?}");
                        }
                        (None, Some(b)) => panic!("case {case} rising {rising}: missed the scan's {b:e} until {until:e}: c0 {c0:e} {terms:?}"),
                        _ => {}
                    }
                }
            }
            eprintln!("{checked} judged, {found} crossings, most work {most}");
            assert!(found > 50, "{found} crossings of {checked} judged");
            most
        });
        assert!(most <= SEARCH_WORK_LIMIT);
    }

    #[test]
    fn a_search_that_runs_out_of_work_ends_with_no_crossing_and_says_so() {
        // FIXHANG (3): with the work its count allows spent, a search ends
        // at once, answers `None` and leaves the message the advance fails
        // with; with the limit, the same sum (20 rates: the windowed search)
        // finds its crossing.
        let terms: Vec<(f64, Basis)> = (0..20).map(|i| (0.1 + 0.01 * f64::from(i), Basis::Phi(1.0 + f64::from(i)))).collect();
        let s = ExpSum { c0: -0.5, terms: &terms };
        assert!(s.merged().is_none(), "the windowed search");
        let want = dense_first(-0.5, &terms, true, 10.0).expect("a crossing");
        let got = s.first_crossing(true).expect("a crossing within the limit");
        assert!((got - want).abs() <= 4.0 * f64::EPSILON * want, "{got:e} against {want:e}");
        assert!(take_search_runaway().is_none());
        let needs = search_work_used();
        set_search_budget(Some(needs / 2));
        assert_eq!(s.first_crossing(true), None);
        set_search_budget(None);
        let msg = take_search_runaway().expect("the failure");
        assert!(msg.starts_with(SEARCH_RUNAWAY), "{msg}");
        assert!(take_search_runaway().is_none(), "taken once");
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for BandRule {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            BandRule::Flat(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
            BandRule::Curvature { fallback } => crate::snapshot::HeapBytes::heap_bytes(fallback, w),
            BandRule::Wide { fallback } => crate::snapshot::HeapBytes::heap_bytes(fallback, w),
        }
    }
}

impl crate::snapshot::HeapBytes for HubKind {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            HubKind::Battery(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
            HubKind::Psu { v, i_limit } => crate::snapshot::HeapBytes::heap_bytes(v, w) + crate::snapshot::HeapBytes::heap_bytes(i_limit, w),
        }
    }
}

impl crate::snapshot::HeapBytes for RailCap {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.device, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.c, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Contrib {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.active, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.i, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.g, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.u_p, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.b, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for CfTerm {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.a, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.b, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vc0, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.inf, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.f, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.w, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for CellDrive {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.t0, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.kappa, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rho, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for CapSeg {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.t0, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.u0, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.u_inf, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.k, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.slope, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.alpha, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.beta, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ramp, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cf_frozen, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cf_count, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.modes, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Coupled {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.f, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.gamma, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.b, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.r0, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for RailModes {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.modes, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.q0, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.esr, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.passages_memo, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Basis {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            Basis::Exp(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
            Basis::Phi(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
            Basis::J(f0, f1) => crate::snapshot::HeapBytes::heap_bytes(f0, w) + crate::snapshot::HeapBytes::heap_bytes(f1, w),
        }
    }
}

impl crate::snapshot::HeapBytes for Reach {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.at0, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.down, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.up, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.scale, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for RailState {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.u, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.u_scan, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.u_act, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.act_until, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.act_path, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.act_cell, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.reg, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.battery, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.t_last, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.held_i, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.held_cf, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.held_parts, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.owed, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.version, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.event_t, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cap_seg, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cell, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cell_path, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cell_until, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cad_d, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cad_rho_prev, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cad_t, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.line, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.line_until, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.a_run, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.g_run, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.updates, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.settle_changed, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.gate_flips, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.gates_before, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.gates_after, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.quiet_steps, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.held_draw, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.exit_sink, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rail_anchor, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rail_slope, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for RailSlope {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            RailSlope::Unread => 0,
            RailSlope::Owed { at, cache, check } => crate::snapshot::HeapBytes::heap_bytes(at, w) + crate::snapshot::HeapBytes::heap_bytes(cache, w) + crate::snapshot::HeapBytes::heap_bytes(check, w),
        }
    }
}

impl crate::snapshot::HeapBytes for RailStats {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.moves, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.acts, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.sensitivities, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.scans, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.events, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.flips, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for CapDemand {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.draw, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.held, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for DriftBound {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.c_sat, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.c1, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.c2, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.esr_eff, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.inv_c_rail, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.alpha, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Motion {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            Motion::Exp { coef, vc0, inf, f } => crate::snapshot::HeapBytes::heap_bytes(coef, w) + crate::snapshot::HeapBytes::heap_bytes(vc0, w) + crate::snapshot::HeapBytes::heap_bytes(inf, w) + crate::snapshot::HeapBytes::heap_bytes(f, w),
            Motion::Line { rate } => crate::snapshot::HeapBytes::heap_bytes(rate, w),
            Motion::Seg(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
            Motion::Drift(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
            Motion::Path(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
        }
    }
}

impl crate::snapshot::HeapBytes for Watch {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.value, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.thresholds, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cap, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.terms, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Nearest {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.value, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.above, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.below, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for RailSource {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            RailSource::Battery { e, r } => crate::snapshot::HeapBytes::heap_bytes(e, w) + crate::snapshot::HeapBytes::heap_bytes(r, w),
            RailSource::Psu { v, i_limit } => crate::snapshot::HeapBytes::heap_bytes(v, w) + crate::snapshot::HeapBytes::heap_bytes(i_limit, w),
        }
    }
}
