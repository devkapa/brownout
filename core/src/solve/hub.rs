//! The hub rail and the live boundary, wired into [`PartitionedSolver`]
//! (core/README.md, "Kernel semantics: rails and sources (W1f)"). The scalar
//! mathematics lives in `crate::rails`; this module gathers its inputs from
//! the three partition solvers, runs the rail loop of Rails point 3, keeps
//! the rail's events, and applies waveform source edges to the boundary
//! (Sources points 2-5).

use std::rc::Rc;

use super::*;
use crate::devices::battery::BatteryModel;
use crate::devices::sources::{compliance_keeps_cv, direction, Clock, Pulse, Regime};
use crate::rails::{self, CapDemand, CapSeg, CellDrive, CfTerm, Contrib, Direct, DriftBound, HubKind, Motion, RailModes, RailState, RailStats, Watch};

/// Ruling R116 (2): how far past its setpoint, relative, a CC rail at a CC
/// exit counts as the CC phase's overshoot (`RailState::exit_sink`) rather
/// than its rounding: an exit the closed form locates lands within 1e-11 V
/// of a 5 V setpoint (W1gV4's bug B), a stepped step's crossing tens of mV
/// past it (cold 400 tpl 2: 93 mV of CC rail, 365 tpl 5: 42 mV).
const EXIT_OVER_REL: f64 = 1e-9;
use crate::solve::closed_form::HubTerm;
use crate::solve::stepped::SEED_H;
use crate::solve::live::{RampEval, Schedule, WaveSource};

/// How many last-bit steps the CC exit's tie may take to bring the rail
/// capacitors' demand to the limit (`tie_exit`): a step moves each one's
/// charge by one bit, and one or two suffice.
const TIE_STEPS: u32 = 8;

/// How many of a stepped hub partition's own steps that flip nothing a
/// power-gate chase spans (ruling R82 (B'), `count_gate_flip`): after a flip
/// the partition restarts at `H_MIN` (10 ns) and doubles, about ten steps to
/// regrow to 10 us, and cold 757 tpl 0's chase re-crosses in 11 to 13.
const CHASE_REGROWTH: u32 = 16;

/// PSUNL (N21 item 2.1): how far a nonlinear rail charge's `dq/dv` may move
/// from the value its CC segment was aimed at, as a share of it, before the
/// rail solves and aims the segment again (`rail_charge_band`). The segment
/// holds `C` at its aim: the charge current errs by about half this share
/// of itself, and the rail's charge by half of it over its travel (the
/// segment integrates `C(u0) du` where the charge moved `C(u0) du + C'
/// du^2 / 2`), 0.05 of W0's 1e-3 each.
const RAIL_CHARGE_C_SHARE: f64 = 1e-4;

/// Whether a draining cell's closed-form hub partitions advance on their
/// coupled path (`rails::cell_modes`, ruling R16 (B)) rather than each on
/// its own pull and the drain's line, the others' first order.
const CELL_COUPLED: bool = true;

/// The hub rail outside exact mode (Rails points 1-8).
#[derive(Clone)]
pub(super) struct Hub {
    pub node: usize,
    pub device: usize,
    pub kind: HubKind,
    /// The rail capacitors, as indices into `fixed_pair_capacitors` with the
    /// sign of the rail at their `pins[0]`, and their summed capacitance.
    pub caps: Vec<(u32, f64)>,
    pub c_rail: f64,
    /// `sum(esr_k C_k^2) / C_rail^2`: how far the CC rail sits above the
    /// capacitors' charge per amp they take (Rails point 4).
    pub esr_eff: f64,
    pub state: RailState,
    pub w_state: Option<RailState>,
    /// partition -> its contribution (journaled at first touch in a window).
    pub contrib: Vec<Contrib>,
    journal: Vec<(u32, Contrib)>,
    journaled: Vec<bool>,
    pub stats: RailStats,
    pub cf_hubs: Vec<usize>,
    /// BATRAIL15: a stepped partition is on the rail (`BandRule::Wide` and
    /// the segment's logic crossings are for a rail without one).
    pub stepped_hubs: bool,
    /// Closed-form partitions holding a watched pin of an IC on the rail
    /// that do not read the rail themselves: re-aimed on a move.
    pub reaim_cf: Vec<usize>,
    /// ICs (positions in `ics`) with `vcc` or `gnd` on the rail, and for each
    /// the partitions its drivers and pulls stamp into: re-solved when the
    /// rail crosses its power window, which changes those stamps.
    pub rail_ics: Vec<u32>,
    pub ic_parts: Vec<Vec<usize>>,
    /// Every reader a rail scan queues (Rails point 3).
    pub scan_readers: Vec<DeviceId>,
    /// What [`PartitionedSolver::each_logic_crossing`] solves, each once.
    logic_groups: Rc<[LogicGroup]>,
    /// The direct devices (Rails point 2): resistor and switch contacts
    /// (`kcl_devices` position, contact index), junctions (index in
    /// `junctions`), rail capacitor leakages `(g, other node)`.
    pub direct_contacts: Vec<(u32, u32)>,
    /// The devices owning a direct contact, ascending: a param change there
    /// moves the rail with no partition to say so.
    pub direct_devices: Vec<usize>,
    /// node -> whether the rail equation reads it outside any partition: the
    /// far end of a direct device, or a pin of an IC on the rail (its power
    /// window and its drivers between fixed nodes). A source edge there must
    /// solve the rail again.
    pub direct_nodes: Vec<bool>,
    pub direct_junctions: Vec<u32>,
    pub direct_leaks: Vec<(f64, usize)>,
    /// Memoryless device kernels with every pin fixed and one on the rail
    /// (N11 item 1), by device index, ascending: direct devices whose draw
    /// and slope are `eval`'s at the rail (`KernelSet::rail_draw`).
    pub direct_kernels: Vec<u32>,
    /// Whether the rail must solve at the next opportunity.
    pub dirty: bool,
    w_dirty: bool,
    /// A scan's readers and their reads before the move, compared once the
    /// move is published (stat 20).
    scan_pre: Vec<(DeviceId, Vec<bool>)>,
    /// The last three distinct iterates of the latest rail Newton, oldest
    /// first: when it fails, the rail ICs whose verdict alternated across
    /// them trigger the power hold (W1c point 1a). Scratch, reset by every
    /// rail solve.
    newton_trace: std::cell::Cell<[f64; 3]>,
    /// Set by an event other than `Rail` (`end_gate_chase`): HG1's count ends
    /// only if the rail then actually solves again in that call, so a commit
    /// that changes nothing the rail sees (a zero-delay reader of a rail
    /// gate's output on a supply of its own) does not hide the ping-pong.
    chase_end: bool,
    /// Move coalescing: the next rail loop's moves act whatever the budget.
    /// Set by a `Rail` event, whose thresholds (a logic crossing of a hub
    /// node, a power window, a reader's level) were found on the exact rail,
    /// so the readers it wakes must read it. Taken by the loop.
    force_act: bool,
}

impl Hub {
    fn set_contrib(&mut self, p: usize, c: Contrib, window: bool) {
        let old = self.contrib[p];
        if old == c {
            return;
        }
        if window && !self.journaled[p] {
            self.journaled[p] = true;
            self.journal.push((p as u32, old));
        }
        self.contrib[p] = c;
        // A `cc_switch` partition's contribution changes form at a kind
        // switch (R59 (1) (B)): a stepped one's leaves the sums as the closed
        // form's replaces it, and the other way round.
        if c.b.is_none() || (old.active && old.b.is_none()) {
            let term = |c: &Contrib| if c.active && c.b.is_none() { (c.i - c.g * c.u_p, c.g) } else { (0.0, 0.0) };
            let (a_old, g_old) = term(&old);
            let (a_new, g_new) = term(&c);
            self.state.a_run += a_new - a_old;
            self.state.g_run += g_new - g_old;
            self.state.updates += 1;
            if self.state.updates % rails::RECOMPUTE_EVERY == 0 {
                self.recompute_sums();
            }
        }
        self.dirty = true;
    }

    /// The running sums from scratch (P3:450-460).
    fn recompute_sums(&mut self) {
        let (mut a, mut g) = (0.0, 0.0);
        for c in self.contrib.iter().filter(|c| c.active && c.b.is_none()) {
            a += c.i - c.g * c.u_p;
            g += c.g;
        }
        self.state.a_run = a;
        self.state.g_run = g;
    }

    /// How far the rail may move from a curved hub partition's solve before
    /// it solves again (Rails point 3): in CC with no rail capacitor the
    /// draws set `u` alone, so every one solves within `RAIL_CC_RESOLVE_V`;
    /// otherwise each within its own curvature band, and one without a band
    /// within the flat band of its regime (F1v23 finding 3: 25 mV of
    /// linearisation at a junction's knee is a percent of an LED's current).
    /// Every curved kind sizes a band since ruling R7 (a), a free IC supply
    /// included.
    pub(super) fn resolve_band(&self) -> rails::BandRule {
        match (self.psu(), self.state.reg) {
            (Some(_), Regime::Cc) if self.c_rail > 0.0 => rails::BandRule::Curvature { fallback: rails::RAIL_CC_CAP_RESOLVE_V },
            (Some(_), Regime::Cc) => rails::BandRule::Flat(rails::RAIL_CC_RESOLVE_V),
            // BATRAIL15: a cell's rail-capacitor segment (ruling R124) sweeps
            // the rail by volts as it charges: its static partitions take
            // the widest band their curvature bound holds. Not beside
            // stepped hub partitions (forceStepped 77/78 read up to 1.3x
            // further off with it, every reading still inside W0).
            (None, _) if self.state.cap_seg.is_some() && !self.stepped_hubs => rails::BandRule::Wide { fallback: rails::RAIL_RESOLVE_V },
            _ => rails::BandRule::Curvature { fallback: rails::RAIL_RESOLVE_V },
        }
    }

    pub(super) fn psu(&self) -> Option<(f64, f64)> {
        match self.kind {
            HubKind::Psu { v, i_limit } => Some((v, i_limit)),
            HubKind::Battery(_) => None,
        }
    }

    /// A bench PSU's `(v, iLimit)`, `None` on a cell.
    pub(super) fn psu_setpoint(&self) -> Option<(f64, f64)> {
        self.psu()
    }

    /// BATRAIL (ruling R183): the cell's Norton `(E / r, 1 / r)` its stepped
    /// hub partitions step against (`sync_stepped_cc`): a cell of `r > 0`
    /// with no rail capacitor and no closed-form hub partition on the rail
    /// (whose coupled path, `RailState::cell`, the rail follows instead).
    /// `dyn_direct`: a charged kernel is a direct device of the rail, which
    /// follows the rail's published slope as a rail capacitor does (N13):
    /// such a rail is not stepped as the row either.
    ///
    /// BATRAIL4: and how fast `E / r` falls across the step, `E` on the
    /// drain's line from the sync (`cell_soc_after`'s `e_dot`): the cell
    /// drawn at the current the next solve charges SoC with (`held_i`),
    /// so `E` within the step is `E` at the SoC that charge leaves, exact
    /// within one OCV-table segment at that current. Held at the sync's SoC,
    /// a 1 mAh cell's rail (49-battery-led-rc) stepped 0.04 W0 off exact.
    pub(super) fn cell_norton(&self, dyn_direct: bool) -> Option<(f64, f64, f64)> {
        let m = self.battery().filter(|_| !dyn_direct && self.c_rail == 0.0 && self.caps.is_empty() && self.state.cap_seg.is_none() && !self.cf_hubs.iter().any(|&p| self.contrib[p].active))?;
        let soc = self.state.battery.soc;
        let (e, r) = (m.emf(soc), m.resistance(soc));
        let capacity = m.capacity_coulombs();
        let e_dot = if capacity > 0.0 { -rails::soc_slopes(m, soc).0 * self.state.held_i.max(0.0) / capacity } else { 0.0 };
        (r > 0.0).then_some((e / r, 1.0 / r, e_dot / r))
    }

    pub(super) fn battery(&self) -> Option<&BatteryModel> {
        match &self.kind {
            HubKind::Battery(m) => Some(m),
            HubKind::Psu { .. } => None,
        }
    }

    pub(super) fn begin_window(&mut self) {
        self.w_state = Some(self.state.clone());
        self.w_dirty = self.dirty;
        self.journal.clear();
    }

    pub(super) fn end_window(&mut self) {
        self.w_state = None;
        for (p, _) in self.journal.drain(..) {
            self.journaled[p as usize] = false;
        }
    }

    pub(super) fn rollback_window(&mut self) {
        for (p, c) in self.journal.drain(..).rev() {
            self.contrib[p as usize] = c;
            self.journaled[p as usize] = false;
        }
        if let Some(s) = self.w_state.take() {
            self.state = s;
        }
        self.dirty = self.w_dirty;
        self.scan_pre.clear();
    }
}

/// Exact mode's hub (Rails point 9): the rail is a free node of one
/// partition, and the source is a stamp there.
#[derive(Clone)]
pub(super) struct ExactHub {
    pub node: usize,
    pub device: usize,
    pub kind: HubKind,
    pub partition: usize,
    pub local: usize,
    pub reg: Regime,
    pub battery: crate::devices::battery::BatteryState,
    /// When SoC was last advanced, and the current out of `pos` then.
    pub t_last: f64,
    pub held: f64,
    pub w_saved: Option<(Regime, crate::devices::battery::BatteryState, f64, f64)>,
    /// FLOORFLIP3: the supply-gated regime devices (the lm393) whose VCC pin
    /// is the rail node itself, ascending: the ones a bench supply in CC
    /// names its limit for (classic's `_latchPowerChatter` reads the chip's
    /// vcc net); one fed through a series part is not here.
    pub vcc_fed: Vec<u32>,
}

impl ExactHub {
    /// The source's stamp from its state at the step's start.
    pub(super) fn stamp(&self) -> ExactStamp {
        let kind = match (&self.kind, self.reg) {
            (HubKind::Battery(m), _) => ExactKind::battery(m, self.battery.soc),
            (HubKind::Psu { v, .. }, Regime::Cv) => ExactKind::Row { value: *v, psu: true },
            (HubKind::Psu { v, i_limit }, Regime::Cc) => ExactKind::Inject { current: direction(*v) * i_limit, setpoint: *v },
        };
        ExactStamp { partition: self.partition, local: self.local, kind }
    }
}

/// Ruling R60 (3): how many `Rail` events within one time constant of a
/// `cc_switch` partition mark the CC drift crawl, from which it steps.
pub(super) const CC_CRAWL_EVENTS: u32 = 16;

/// Tests of the switch's own mechanics (its seeds, its journal) set the
/// trigger to 0: the partitions then step from the CC entry itself. The
/// setting is the thread's, held by the guard `set` returns, which puts
/// back what it found when it drops (a panic too): a test that set it left
/// it set for the next test on its thread under `--test-threads=1`.
#[cfg(test)]
pub(super) mod crawl_hook {
    thread_local!(static EVENTS: std::cell::Cell<Option<u32>> = const { std::cell::Cell::new(None) });
    #[must_use = "the setting lasts only while the guard lives"]
    pub struct Guard(Option<u32>);
    impl Drop for Guard {
        fn drop(&mut self) {
            EVENTS.with(|c| c.set(self.0));
        }
    }
    pub fn set(k: Option<u32>) -> Guard {
        Guard(EVENTS.with(|c| c.replace(k)))
    }
    pub fn events() -> u32 {
        EVENTS.with(|c| c.get()).unwrap_or(super::CC_CRAWL_EVENTS)
    }
}

/// A test that must reach the rail loop's early return for an alternating
/// rail IC right after a CC entry's catch-up, a path the cold fuzz takes but
/// never with a stepped hub partition short of `now`, arms it once.
#[cfg(test)]
pub(super) mod alternation_hook {
    thread_local!(static ARMED: std::cell::Cell<bool> = const { std::cell::Cell::new(false) });
    pub fn arm() {
        ARMED.with(|c| c.set(true));
    }
    thread_local!(static SEEN: std::cell::RefCell<Option<Vec<bool>>> = const { std::cell::RefCell::new(None) });
    pub fn take() -> bool {
        ARMED.with(|c| c.replace(false))
    }
    /// Whether each partition the catch-up brought to `now` has a trial
    /// planned when the early return leaves the rail loop.
    pub fn record(planned: Vec<bool>) {
        SEEN.with(|c| *c.borrow_mut() = Some(planned));
    }
    pub fn seen() -> Option<Vec<bool>> {
        SEEN.with(|c| c.borrow_mut().take())
    }
}

fn crawl_events() -> u32 {
    #[cfg(test)]
    return crawl_hook::events();
    #[cfg(not(test))]
    CC_CRAWL_EVENTS
}

/// The `cc_switch` partitions' switch state (rulings R59 (1) (B), R60 (3),
/// R63 (2)): when they were last promoted (NaN before the first); the `Rail`
/// events of the present CC stint, counted from `since` while they come
/// within one time constant of it; when the rail last moved in this stint;
/// and `crawling` once they promote.
/// Journaled with the window and in the snapshot.
/// How running ramps move the direct devices' draw ([`PartitionedSolver::
/// direct_ramp`], R99 (3)).
#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct DirectRamp {
    /// Its rate, A/s.
    pub adot: f64,
    /// The span over which every ramp it follows runs.
    pub from: f64,
    pub until: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(super) struct CcCrawl {
    pub promoted_at: f64,
    pub since: f64,
    pub events: u32,
    pub moved_t: f64,
    pub crawling: bool,
}

impl Default for CcCrawl {
    fn default() -> Self {
        CcCrawl { promoted_at: f64::NAN, since: f64::NEG_INFINITY, events: 0, moved_t: f64::NAN, crawling: false }
    }
}

/// Everything of W1f a whole snapshot carries (Rails point 8).
pub(super) struct W1fSnapshot {
    hub: Option<(RailState, Vec<Contrib>, bool)>,
    exact: Option<(Regime, crate::devices::battery::BatteryState, f64, f64)>,
    wave: Rc<RampEval>,
    caps: Vec<super::CapAnchor>,
    static_hubs: Vec<Option<static_part::HubSolveSnapshot>>,
    /// R59 (1) (B): each `cc_switch` partition's kind, and the switch's
    /// state.
    kinds: Vec<PartitionKind>,
    crawl: CcCrawl,
}

impl W1fSnapshot {
    /// Every captured value, printed in a fixed order (tests compare states by
    /// this).
    #[cfg(test)]
    pub(super) fn digest(&self) -> String {
        let sources: Vec<String> = self.wave.sources.iter().map(|w| format!("{:?}", (w.value.to_bits(), w.slot_value.to_bits(), w.level_index, w.ramp, w.next, w.version))).collect();
        format!("{:?} {:?} {sources:?} {:?} {:?} {:?} {:?}", self.hub, self.exact, self.caps, self.static_hubs, self.kinds, self.crawl)
    }
}

impl PartitionedSolver {
    pub(super) fn w1f_snapshot(&self) -> W1fSnapshot {
        W1fSnapshot {
            hub: self.hub.as_ref().map(|h| (h.state.clone(), h.contrib.clone(), h.dirty)),
            exact: self.exact.as_ref().map(|e| (e.reg, e.battery, e.t_last, e.held)),
            wave: Rc::clone(&self.wave),
            caps: self.fixed_pair_capacitors.iter().map(FixedPairCapacitor::anchor).collect(),
            static_hubs: self.static_solver.hub_snapshot(),
            kinds: self.cc_switch.iter().map(|&p| self.partition_kinds[p]).collect(),
            crawl: self.cc_crawl,
        }
    }

    pub(super) fn w1f_restore(&mut self, snap: W1fSnapshot) {
        if let (Some(hub), Some((state, contrib, dirty))) = (self.hub.as_mut(), snap.hub) {
            hub.state = state;
            hub.contrib = contrib;
            hub.dirty = dirty;
            // A whole restore recomputes the running sums (Rails point 2).
            hub.recompute_sums();
        }
        if let (Some(e), Some((reg, battery, t_last, held))) = (self.exact.as_mut(), snap.exact) {
            (e.reg, e.battery, e.t_last, e.held) = (reg, battery, t_last, held);
        }
        if self.exact.is_some() {
            self.push_exact_stamp();
        }
        self.wave = snap.wave;
        self.sync_ramps();
        self.sync_wave_state();
        for (cap, a) in self.fixed_pair_capacitors.iter_mut().zip(snap.caps) {
            cap.set_anchor(a);
        }
        self.static_solver.hub_restore(snap.static_hubs);
        for (k, kind) in snap.kinds.into_iter().enumerate() {
            self.set_kind(self.cc_switch[k], kind);
        }
        self.cc_crawl = snap.crawl;
    }

    /// Which copy of `cc_switch` partition `p` runs (R59 (1) (B)), with no
    /// change to either copy's state: a rollback's and a restore's half of a
    /// switch.
    pub(super) fn set_kind(&mut self, p: usize, kind: PartitionKind) {
        self.partition_kinds[p] = kind;
        self.closed_form.set_parked(p, kind != PartitionKind::ClosedForm);
        self.stepped.set_parked(p, kind != PartitionKind::Stepped);
    }

    /// Ruling R60 (3): a `Rail` event in CC with the `cc_switch` partitions
    /// closed-form. The CC drift crawl re-aims them every `RAIL_DRIFT_V` of
    /// the rail's motion, which a closed-form capacitor carrying the rail
    /// makes at its own pace: `CC_CRAWL_EVENTS` of them within one of their
    /// time constants (the slowest, `-1 / F`) mark it, and the next rail
    /// solve promotes them.
    fn note_cc_rail_event(&mut self, now: f64) {
        let Some(&first) = self.cc_switch.first() else { return };
        if self.partition_kinds[first] != PartitionKind::ClosedForm || self.cc_crawl.crawling {
            return;
        }
        if !self.hub.as_ref().is_some_and(|h| h.state.reg == Regime::Cc && h.c_rail == 0.0 && h.psu().is_some()) {
            return;
        }
        let tau = self.cc_switch.iter().filter_map(|&p| self.closed_form.rate(p)).map(|f| if f < 0.0 { -1.0 / f } else { f64::INFINITY }).fold(0.0, f64::max);
        let c = &mut self.cc_crawl;
        if !(now - c.since <= tau) {
            c.since = now;
            c.events = 0;
        }
        c.events += 1;
        if c.events >= crawl_events() {
            c.crawling = true;
        }
    }

    /// Ruling R63 (2): the rail moved from `old_u` to `u` at a rail solve in
    /// CC with the `cc_switch` partitions closed-form. A closed form holds
    /// the rail it was aimed at until the next move; one whose rail moves by
    /// more than W0 within one of its time constants (the slowest) lags it by
    /// more than that, and the next rail solve promotes them. A move within
    /// one instant (a load switched) is a step of the rail, not its pace.
    fn note_cc_rail_move(&mut self, now: f64, old_u: f64, u: f64) {
        let Some(&first) = self.cc_switch.first() else { return };
        if self.partition_kinds[first] != PartitionKind::ClosedForm || self.cc_crawl.crawling {
            return;
        }
        if !self.hub.as_ref().is_some_and(|h| h.state.reg == Regime::Cc && h.c_rail == 0.0 && h.psu().is_some()) {
            return;
        }
        let tau = self.cc_switch.iter().filter_map(|&p| self.closed_form.rate(p)).map(|f| if f < 0.0 { -1.0 / f } else { f64::INFINITY }).fold(0.0, f64::max);
        // The rail held `old_u` since its last move, the closed forms aimed at
        // it, while the draws carried it to `u`: its pace over the interval.
        let c = &mut self.cc_crawl;
        if c.moved_t < now {
            let rate = (u - old_u).abs() / (now - c.moved_t);
            if rate * tau > 1e-4 + 1e-3 * u.abs() {
                c.crawling = true;
            }
        }
        c.moved_t = now;
    }

    /// Ruling R59 (1) (B): the `cc_switch` partitions step, with the rail as
    /// an unknown (`stepped::CcRail`), while the PSU is in CC with no rail
    /// capacitor, and are closed forms otherwise. After each rail solve the
    /// kind follows the regime; each switch hands the charge across at `now`
    /// (the stepped copy starts from the closed form's `vc(now)`, the closed
    /// form resumes from the stepped copy's), and is journaled. Returns the
    /// partitions promoted and demoted, for the caller to re-solve.
    fn sync_cc_kinds(&mut self, now: f64, drivers: &[Driver]) -> Result<(Vec<usize>, Vec<usize>), String> {
        let (mut promoted, mut demoted) = (Vec::new(), Vec::new());
        let Some(&first) = self.cc_switch.first() else { return Ok((promoted, demoted)) };
        let in_cc = self.hub.as_ref().is_some_and(|h| h.state.reg == Regime::Cc && h.c_rail == 0.0 && h.psu().is_some());
        if !in_cc && self.partition_kinds[first] == PartitionKind::ClosedForm {
            // Out of CC the crawl count starts again.
            let promoted_at = self.cc_crawl.promoted_at;
            self.cc_crawl = CcCrawl { promoted_at, ..CcCrawl::default() };
        }
        // Ruling R60 (3): in CC a closed form stays one until its rail crawls
        // (`note_cc_rail_event`); a rail it barely moves costs a few events,
        // where stepping cost cold 75 tpl 3 a hundred times its wall.
        let cc = in_cc && (self.cc_crawl.crawling || crawl_events() == 0 || self.partition_kinds[first] == PartitionKind::Stepped);
        if (self.partition_kinds[first] == PartitionKind::Stepped) == cc {
            return Ok((promoted, demoted));
        }
        // Hysteresis: a partition promoted at this instant stays stepped
        // through it. Its CC steps cut at the setpoint themselves (the exit
        // cut in `plan_step`); a CC exit within the promoting instant is the
        // stepped copy's charge-balance draw against the closed form's
        // linearised one, and handing the rail back and forth between them
        // re-entered CC at once (cold 794 tpl 3: 51 switches at 13.04 us,
        // the rail loop's `-4`). A later rail solve still in CV demotes it.
        if !cc && self.cc_crawl.promoted_at.to_bits() == now.to_bits() {
            return Ok((promoted, demoted));
        }
        for k in 0..self.cc_switch.len() {
            let p = self.cc_switch[k];
            let was = self.partition_kinds[p];
            if self.window {
                self.kind_log.push((p as u32, was));
            }
            if cc {
                self.cc_crawl.promoted_at = now;
                let vc = self.closed_form.vc_now(p, now).expect("a cc_switch partition is closed-form compiled");
                self.closed_form.set_parked(p, true);
                self.stepped.promote(p, now, &[vc]);
                self.partition_kinds[p] = PartitionKind::Stepped;
                promoted.push(p);
            } else {
                let vc = self.stepped.demote(p, now, drivers, &self.live_params, &self.voltages)?;
                self.closed_form.resume(p, now, vc[0]);
                self.partition_kinds[p] = PartitionKind::ClosedForm;
                demoted.push(p);
            }
        }
        if !demoted.is_empty() {
            let promoted_at = self.cc_crawl.promoted_at;
            self.cc_crawl = CcCrawl { promoted_at, ..CcCrawl::default() };
        }
        Ok((promoted, demoted))
    }

    /// Wires W1f at build: the waveform sources and the live boundary, and the
    /// hub rail (or exact mode's hub).
    pub(super) fn wire_w1f(&mut self, program: &Program, rail: Option<partition::RailTopology>, live: &[bool], reads: &[Vec<usize>], hub_parts: &[bool], partitions: &[Vec<usize>]) {
        let node_count = program.node_count;
        let device_count = program.devices.len();
        let start = program.options.start_time;

        // The forest without the hub's own entry, and the waveform sources.
        let forest: Vec<partition::ResolvedSource> = self.resolved.iter().filter(|r| rail.is_none_or(|t| t.device != r.device_index)).cloned().collect();
        let mut wave = RampEval::new(forest, node_count, device_count);
        for r in &wave.resolved {
            let device = &program.devices[r.device_index];
            if !partition::is_waveform(device.kind) && device.kind != kinds::SECTION_ANCHOR {
                wave.constant[r.device_index] = device.params[0];
            }
        }
        // Numbered as the static solver numbers them (`partition::wave_devices`).
        for d in partition::wave_devices(program, &wave.resolved) {
            let device = &program.devices[d];
            let mut sine = false;
            let (schedule, value, level_index, slot, slot_value, ramp, next) = match device.kind {
                kinds::SIGNAL_GEN => {
                    let record = Rc::new(live::SignalGenRecord { params: device.params.clone(), blob: device.blob.clone() });
                    let (level, next) = record.schedule().load_state(start);
                    // A sine whose `Start` is at or before `START_TIME` runs from load.
                    sine = record.schedule().class() == crate::waveform::ShapeClass::Sine && next.is_none();
                    (Schedule::SignalGen(record), level.value, level.value.to_bits(), None, f64::NAN, level.run, next)
                }
                kinds::CLOCK | kinds::CLOCK_GEN => {
                    let clock = Clock::from_params(&device.params);
                    let (level, next) = clock.load_state(start);
                    let index = u64::from(level.value == device.params[2]);
                    (Schedule::Clock(clock), level.value, index, Some(device.blob[0] as usize), level.slot, level.ramp, next)
                }
                _ => {
                    let pulse = Pulse::from_params(&device.params);
                    let (level, next) = pulse.load_state(start);
                    let index = u64::from(level.value == device.params[1]);
                    (Schedule::Pulse(pulse), level.value, index, Some(device.blob[0] as usize), level.slot, level.ramp, next)
                }
            };
            wave.wave_of[d] = wave.sources.len() as u32;
            wave.sources.push(WaveSource {
                device: d,
                schedule,
                slot,
                value,
                level_index,
                drive: partition::is_norton_drive(device),
                slot_value,
                ramp,
                ended: None,
                ended_at: f64::NEG_INFINITY,
                next,
                version: 0,
                watch_gen: 0,
                sine,
                watch_until: start,
                watch_held: Vec::new(),
            });
        }
        wave.refresh_ramping();
        // The first edge of every source is scheduled at load and reaches the
        // heap at the settle's first drain; none is due at `START_TIME`, so
        // none fires before the settle ends (Sources point 4).
        for src in &wave.sources {
            if let Some(e) = src.next.and_then(|k| src.edge(k)) {
                self.pending_schedule.push((e.time, EventKind::Source { device: DeviceId(src.device as u32), version: 0 }));
            }
        }

        // Which partitions, ICs, watches and rule-2a capacitors each live
        // node feeds.
        self.fixed_reads = reads.iter().map(|nodes| nodes.iter().map(|&n| n as u32).collect()).collect::<Vec<Vec<u32>>>().into();
        self.node_parts = (vec![Vec::new(); node_count]).into();
        for (p, nodes) in reads.iter().enumerate() {
            for &n in nodes {
                if live[n] {
                    self.node_parts[n].push(p as u32);
                }
            }
        }
        self.node_ic_readers = (vec![Vec::new(); node_count]).into();
        for (node, readers) in build_ic_reader_index(&self.ics) {
            if live[node] {
                self.node_ic_readers[node] = readers.into_iter().map(|d| d as u32).collect();
            }
        }
        self.node_watch_parts = (vec![Vec::new(); node_count]).into();
        for (_, ic) in &self.ics {
            for (i, pin) in ic.logic.iter().enumerate() {
                if !partition::is_watched_read_pin(ic, i) {
                    continue;
                }
                let from_supply = self.watched_from_supply(ic, i);
                let watched = from_supply.unwrap_or(pin.node);
                for supply in digital::ne555::threshold_nodes(ic, i).chain(from_supply.map(|_| pin.node)) {
                    if !live[supply] {
                        continue;
                    }
                    if let Some((p, _)) = self.local_index[watched] {
                        if matches!(self.partition_kinds[p], PartitionKind::ClosedForm | PartitionKind::Stepped) && !self.node_watch_parts[supply].contains(&(p as u32)) {
                            self.node_watch_parts[supply].push(p as u32);
                        }
                    }
                }
            }
        }
        self.node_caps = (vec![Vec::new(); node_count]).into();
        for (k, cap) in self.fixed_pair_capacitors.iter().enumerate() {
            for node in [cap.nodes.0, cap.nodes.1] {
                if live[node] {
                    self.node_caps[node].push(k as u32);
                    self.live_caps = true;
                }
            }
        }
        self.wave_entries = (vec![Vec::new(); wave.sources.len()]).into();
        self.wave_parts = (vec![Vec::new(); wave.sources.len()]).into();
        for (w, src) in wave.sources.iter().enumerate() {
            let mut in_tree = vec![false; node_count];
            for (k, r) in wave.resolved.iter().enumerate() {
                if r.device_index == src.device || in_tree[r.parent_node] {
                    in_tree[r.child_node] = true;
                    self.wave_entries[w].push(k as u32);
                }
            }
            let mut parts: Vec<usize> = (0..node_count).filter(|&n| in_tree[n]).flat_map(|n| self.node_parts[n].iter().map(|&p| p as usize)).collect();
            for n in (0..node_count).filter(|&n| in_tree[n]) {
                self.node_parts[n].iter().for_each(|&p| self.stepped.add_wave_feed(p as usize, Some(n), w));
            }
            // A Norton drive moves no node: it is a stamp of the partition
            // that holds its free pins.
            if src.drive {
                parts.extend(program.devices[src.device].pins.iter().filter_map(|pin| self.local_index[pin.node].map(|(p, _)| p)));
                parts.iter().for_each(|&p| self.stepped.add_wave_feed(p, None, w));
            }
            parts.sort_unstable();
            parts.dedup();
            self.wave_parts[w] = parts;
        }
        self.wave = Rc::new(wave);
        self.sync_wave_state();
        self.sync_ramps();
        // RAMP6 (R178): a rule-2a capacitor across a ramp running at load
        // follows its line from `START_TIME` (its anchor's instant).
        for k in 0..self.fixed_pair_capacitors.len() {
            let (a, b) = self.fixed_pair_capacitors[k].nodes;
            let slope = self.pair_slope(a, b);
            if slope != 0.0 {
                self.fixed_pair_capacitors[k].slope = slope;
            }
        }
        // A source that loads inside a resolved ramp watches its readers'
        // thresholds from `START_TIME` on (Sources points 3 and 4).
        for w in 0..self.wave.sources.len() {
            if self.wave.sources[w].moving() {
                self.schedule_ramp_watches(w, start);
            }
        }

        let Some(t) = rail else { return };
        let device = &program.devices[t.device];
        let kind = match device.kind {
            kinds::BATTERY_PACK => HubKind::Battery(BatteryModel::from_record(&device.params, &device.blob)),
            _ => HubKind::Psu { v: device.params[0], i_limit: device.params[1] },
        };
        if t.exact {
            let (partition, local) = self.local_index[t.rail].expect("exact mode makes the rail free");
            let battery = match &kind {
                HubKind::Battery(m) => crate::devices::battery::BatteryState::initial(m),
                HubKind::Psu { .. } => crate::devices::battery::BatteryState { soc: 1.0, discharged: 0.0, rejected: 0.0 },
            };
            let vcc_fed = (0..program.devices.len()).filter(|&d| crate::devices::comparator::supply_node(&program.devices[d]) == Some(t.rail)).map(|d| d as u32).collect();
            self.exact = Some(Box::new(ExactHub { node: t.rail, device: t.device, kind, partition, local, reg: Regime::Cv, battery, t_last: start, held: 0.0, w_saved: None, vcc_fed }));
            self.push_exact_stamp();
            return;
        }

        let caps: Vec<(u32, f64)> = self
            .fixed_pair_capacitors
            .iter()
            .enumerate()
            .filter(|(_, c)| c.nodes.0 == t.rail || c.nodes.1 == t.rail)
            .map(|(k, c)| (k as u32, c.c))
            .collect();
        let c_rail: f64 = caps.iter().map(|(_, c)| c).sum();
        // In CC each capacitor takes its share `C_k / C_rail` of the current,
        // so its esr drop is `esr_k C_k I_cap / C_rail`, and their C-weighted
        // mean is the rail's offset above their charge.
        let esr_eff = if c_rail > 0.0 { caps.iter().map(|&(k, c)| self.fixed_pair_capacitors[k as usize].esr * c * c).sum::<f64>() / (c_rail * c_rail) } else { 0.0 };
        let rail_ics: Vec<u32> = self.ics.iter().enumerate().filter(|(_, (_, ic))| ic.vcc.node == t.rail || ic.gnd.node == t.rail).map(|(i, _)| i as u32).collect();
        let ic_parts: Vec<Vec<usize>> = rail_ics
            .iter()
            .map(|&i| {
                let ic = &self.ics[i as usize].1;
                let mut parts: Vec<usize> = digital::output_capable(ic.kind)
                    .iter()
                    .map(|&k| ic.logic[k].node)
                    .chain(ic.logic.iter().filter(|pin| pin.open && pin.floating_input && !pin.open_high).map(|pin| pin.node))
                    .chain(digital::pullup_pins(ic).map(|k| ic.logic[k].node))
                    .chain([ic.vcc.node, ic.gnd.node])
                    .filter_map(|n| self.local_index[n].map(|(p, _)| p))
                    .collect();
                parts.sort_unstable();
                parts.dedup();
                parts
            })
            .collect();
        let cf_hubs: Vec<usize> = (0..self.partition_kinds.len()).filter(|&p| hub_parts[p] && self.partition_kinds[p] == PartitionKind::ClosedForm).collect();
        let stepped_hubs = (0..self.partition_kinds.len()).any(|p| hub_parts[p] && self.partition_kinds[p] == PartitionKind::Stepped);
        let mut reaim_cf = Vec::new();
        // An IC on a static hub partition's node is read against a supply
        // that moves with the rail on that node's published line, as one on
        // the rail itself is (F1v23 finding 4).
        let on_static_hub = |node: usize| self.local_index[node].is_some_and(|(p, _)| hub_parts[p] && self.partition_kinds[p] == PartitionKind::Static);
        let watched_ics: Vec<u32> = (0..self.ics.len() as u32).filter(|&i| rail_ics.contains(&i) || { let ic = &self.ics[i as usize].1; on_static_hub(ic.vcc.node) || on_static_hub(ic.gnd.node) || (ic.ctl && [digital::NE555_CV, digital::NE555_TRIG, digital::NE555_THR].iter().any(|&i| on_static_hub(ic.logic[i].node))) }).collect();
        for &i in &watched_ics {
            let ic = &self.ics[i as usize].1;
            for (li, pin) in ic.logic.iter().enumerate() {
                if !partition::is_watched_read_pin(ic, li) {
                    continue;
                }
                if let Some((p, _)) = self.local_index[pin.node] {
                    if self.partition_kinds[p] == PartitionKind::ClosedForm && !hub_parts[p] && !reaim_cf.contains(&p) {
                        reaim_cf.push(p);
                    }
                }
            }
        }
        reaim_cf.sort_unstable();
        self.closed_form.set_rail_watched(&reaim_cf);
        // A scan re-reads every IC reading a node of a static hub partition,
        // and every IC on the rail (a 555 included).
        let mut scan: Vec<usize> = rail_ics.iter().map(|&i| self.ics[i as usize].0).collect();
        let readers_of = build_ic_reader_index(&self.ics);
        for (p, nodes) in partitions.iter().enumerate() {
            if !(hub_parts[p] && self.partition_kinds[p] == PartitionKind::Static) {
                continue;
            }
            for n in nodes {
                if let Some(r) = readers_of.get(n) {
                    scan.extend(r);
                }
            }
        }
        scan.sort_unstable();
        scan.dedup();
        let is_rail_end = |a: usize, b: usize| (a == t.rail && b != t.rail && self.fixed_node[b]) || (b == t.rail && a != t.rail && self.fixed_node[a]);
        let mut direct_contacts = Vec::new();
        for (k, kd) in self.kcl_devices.iter().enumerate() {
            for (c, &(u, w, _, _)) in kd.contributions.iter().enumerate() {
                if is_rail_end(u, w) {
                    direct_contacts.push((k as u32, c as u32));
                }
            }
        }
        let mut direct_devices: Vec<usize> = direct_contacts.iter().map(|&(k, _)| self.kcl_devices[k as usize].device_index).collect();
        direct_devices.sort_unstable();
        direct_devices.dedup();
        let direct_junctions: Vec<u32> = self.junctions.iter().enumerate().filter(|(_, j)| is_rail_end(j.anode, j.cathode)).map(|(k, _)| k as u32).collect();
        let direct_leaks: Vec<(f64, usize)> = caps
            .iter()
            .map(|&(k, _)| &self.fixed_pair_capacitors[k as usize])
            .filter(|c| c.leak_g > 0.0)
            .map(|c| (c.leak_g, if c.nodes.0 == t.rail { c.nodes.1 } else { c.nodes.0 }))
            .collect();
        let mut direct_nodes = vec![false; node_count];
        for &(k, c) in &direct_contacts {
            let (a, b, _, _) = self.kcl_devices[k as usize].contributions[c as usize];
            direct_nodes[a] = true;
            direct_nodes[b] = true;
        }
        for &k in &direct_junctions {
            let j = &self.junctions[k as usize];
            direct_nodes[j.anode] = true;
            direct_nodes[j.cathode] = true;
        }
        for &(_, other) in &direct_leaks {
            direct_nodes[other] = true;
        }
        let mut direct_kernels = Vec::new();
        for (d, nodes) in self.kernels.device_terminals() {
            if nodes.contains(&t.rail) && nodes.iter().all(|&n| n == t.rail || self.fixed_node[n]) {
                direct_kernels.push(d);
                nodes.iter().for_each(|&n| direct_nodes[n] = true);
            }
        }
        direct_kernels.sort_unstable();
        // BATRAIL21 (ruling 1): a charged direct kernel on a cell's rail is
        // one of its rail capacitors (`rail_capacitor_kernel`); any other
        // charge there makes that rail a free node of its stepped partition
        // (`partition::classify_hub`), so no cell's hub holds one.
        debug_assert!(
            !matches!(kind, HubKind::Battery(_))
                || direct_kernels.iter().all(|&d| !crate::devices::kernel::is_dynamic_kind(self.device_kinds[d as usize]) || caps.iter().any(|&(k, _)| self.fixed_pair_capacitors[k as usize].device_index == d as usize)),
            "a nonlinear charge on a cell's rail outside exact topology"
        );
        for &i in &rail_ics {
            let ic = &self.ics[i as usize].1;
            for pin in [&ic.vcc, &ic.gnd].into_iter().chain(&ic.logic) {
                direct_nodes[pin.node] = true;
            }
        }
        direct_nodes[t.rail] = false;
        let battery = match &kind {
            HubKind::Battery(m) => crate::devices::battery::BatteryState::initial(m),
            HubKind::Psu { .. } => crate::devices::battery::BatteryState { soc: 1.0, discharged: 0.0, rejected: 0.0 },
        };
        let state = RailState {
            u: t.u0,
            u_scan: t.u0,
            u_act: t.u0,
            act_until: f64::INFINITY,
            act_path: None,
            act_cell: None,
            reg: Regime::Cv,
            battery,
            t_last: start,
            held_i: 0.0,
            held_cf: Vec::new(),
            held_parts: Vec::new(),
            owed: Vec::new(),
            version: 0,
            event_t: None,
            cap_seg: None,
            cell_path: None,
            cell_until: f64::INFINITY,
            cad_d: rails::RAIL_DRIFT_V,
            cad_rho_prev: None,
            cad_t: f64::INFINITY,
            line: None,
            line_until: f64::INFINITY,
            cell: None,
            a_run: 0.0,
            g_run: 0.0,
            updates: 0,
            settle_changed: false,
            gate_flips: 0,
            gates_before: Vec::new(),
            gates_after: Vec::new(),
            quiet_steps: 0,
            held_draw: Vec::new(),
            exit_sink: None,
            rail_anchor: (start, t.u0, (start, 0.0)),
            rail_slope: rails::RailSlope::Unread,
        };
        let parts = self.partition_kinds.len();
        self.hub = Some(Box::new(Hub {
            node: t.rail,
            device: t.device,
            kind,
            caps,
            c_rail,
            esr_eff,
            state,
            w_state: None,
            contrib: vec![Contrib::default(); parts],
            journal: Vec::new(),
            journaled: vec![false; parts],
            stats: RailStats::default(),
            cf_hubs,
            stepped_hubs,
            reaim_cf,
            rail_ics,
            ic_parts,
            logic_groups: logic_groups(&self.ics, &self.ic_position, &scan),
            scan_readers: scan.into_iter().map(|d| DeviceId(d as u32)).collect(),
            direct_contacts,
            direct_devices,
            direct_nodes,
            direct_junctions,
            direct_leaks,
            direct_kernels,
            dirty: true,
            w_dirty: true,
            scan_pre: Vec::new(),
            newton_trace: std::cell::Cell::new([f64::NAN; 3]),
            chase_end: false,
            force_act: false,
        }));
    }

    /// Hands the stepped and closed-form solvers the running ramps, or none.
    /// Hands the static solver every source's level index and writes every
    /// Norton drive into the stamp paths, from `self.wave` (after a load, a
    /// rollback or a restore: the drive is a function of the wave state, so
    /// nothing else needs saving).
    pub(super) fn sync_wave_state(&mut self) {
        for w in 0..self.wave.sources.len() {
            let src = &self.wave.sources[w];
            let (level, drive, device, value) = (src.level_index, src.drive, src.device, src.value);
            self.static_solver.set_wave_level(w, level);
            if drive {
                self.set_drive(device, value);
            }
        }
    }

    /// A Norton `signal_gen`'s drive `Vt` (W1h H3b), written wherever its
    /// stamp is read: `live_params` (closed-form and stepped partitions), the
    /// static solver's switch list and the KCL contributions.
    pub(super) fn set_drive(&mut self, device: usize, vt: f64) {
        if let Some(params) = self.live_params.get_mut(&device) {
            params[crate::devices::sources::SIGNAL_GEN_DRIVE] = vt;
        }
        self.static_solver.set_drive(device, vt);
        self.refresh_kcl_contributions(&[(device, crate::devices::sources::SIGNAL_GEN_DRIVE, vt)]);
    }

    pub(super) fn sync_ramps(&mut self) {
        let ramps = self.wave.any_ramping().then(|| Rc::clone(&self.wave));
        self.closed_form.set_ramps(ramps.clone());
        self.stepped.set_ramps(ramps);
    }

    /// Hands the closed-form solver the rail while it is a known closed form
    /// (a PSU in CC with a rail capacitor, Rails point 4), or none. Called
    /// before every call that can aim a closed-form partition, so it follows
    /// the hub's state through a rollback with nothing to restore.
    pub(super) fn sync_rail_drive(&mut self) {
        let path = self.hub.as_ref().and_then(|h| h.state.cell_path.clone());
        let held = path.is_some();
        let until = self.hub.as_ref().map_or(f64::INFINITY, |h| h.state.cell_until);
        let seg = self.hub.as_ref().and_then(|h| h.state.cap_seg.clone()).or(path);
        // A partition on the cell's coupled path follows it, not the drain's
        // line alone.
        let cell = self.hub.as_ref().and_then(|h| h.state.cell).filter(|_| !held);
        self.closed_form.set_cell(cell);
        self.closed_form.set_rail_held(held, until);
        // A threshold's motion with the rail is measured inside the power
        // window it is read in (`schedule_driven_crossing`).
        let (edges, follow) = if seg.is_some() {
            let mut edges = self.rail_power_edges();
            edges.extend(self.rail_kinks());
            let edges = sort_dedup_memo(SORT_EDGES, edges);
            (edges, self.rail_followers())
        } else {
            (Vec::new(), Vec::new())
        };
        self.closed_form.set_rail_seg(seg, edges, follow);
    }

    /// An IC supply node as a line in the rail, `(a, s)` for `a + s u`: the
    /// rail itself, a fixed node, or a static hub node's published line
    /// (Rails point 3). `None` for a node a dynamic partition moves.
    fn supply_line(&self, node: usize) -> Option<(f64, f64)> {
        let rail = self.hub.as_ref()?.node;
        if node == rail {
            Some((0.0, 1.0))
        } else if self.fixed_node[node] {
            Some((self.voltages[node], 0.0))
        } else {
            self.static_solver.hub_node_line(node)
        }
    }

    /// The rail voltages at which an IC's generic thresholds reach a kink
    /// (`digital::power::threshold_kinks`), for every IC whose supply
    /// difference moves with the rail along a line, ascending. A crossing
    /// under the CC rail capacitor's segment solves each threshold as affine
    /// in the rail, so these split its step and are rail events, as the
    /// power windows' edges are (Rails point 4, F1v23 finding 4).
    fn rail_kinks(&self) -> Vec<f64> {
        let mut out = Vec::new();
        for (_, ic) in &self.ics {
            let (kinks, n) = digital::power::threshold_kinks(ic);
            let kinks = &kinks[..n];
            if kinks.is_empty() {
                continue;
            }
            let (Some((av, sv)), Some((ag, sg))) = (self.supply_line(ic.vcc.node), self.supply_line(ic.gnd.node)) else { continue };
            let (a, b) = (av - ag, sv - sg);
            if b != 0.0 {
                out.extend(kinks.iter().map(|k| (k - a) / b).filter(|u| u.is_finite()));
            }
        }
        sort_dedup_memo(SORT_KINKS, out)
    }

    /// The IC supply nodes on static hub partitions, as `(node, a, s)`: a
    /// threshold read against one moves with the rail along its line. A wired
    /// 555 CTL, and the pins it is compared with, are such nodes too.
    fn rail_followers(&self) -> Vec<(usize, f64, f64)> {
        let rail = self.hub.as_ref().unwrap().node;
        let mut out: Vec<(usize, f64, f64)> = Vec::new();
        for (_, ic) in &self.ics {
            let node_of = |i: usize| ic.logic[i].node;
            let nodes = if ic.ctl {
                &[ic.vcc.node, ic.gnd.node, node_of(digital::NE555_CV), node_of(digital::NE555_TRIG), node_of(digital::NE555_THR)][..]
            } else {
                &[ic.vcc.node, ic.gnd.node]
            };
            for &node in nodes {
                if node == rail || self.fixed_node[node] || out.iter().any(|f| f.0 == node) {
                    continue;
                }
                if let Some((a, s)) = self.static_solver.hub_node_line(node).filter(|l| l.1 != 0.0) {
                    out.push((node, a, s));
                }
            }
        }
        out
    }

    /// The direct devices' summed draw from the rail and its slope at `u`
    /// (Rails point 2), each evaluated exactly at the published voltages of
    /// its other end.
    pub(super) fn direct_at(&self, u: f64) -> (f64, f64) {
        self.direct_at_among(u, None)
    }

    /// The drift a draining cell's rail may take on its coupled path before
    /// it solves again (R121): the least over what reads it between solves
    /// of `RAIL_DRIFT_V + CELL_READING_SLACK W0(r) / |dr/du|`, so each reading
    /// is off by at most that share of its W0 more than the 10 uV band let it
    /// be: every static hub node (`x + s (u - u_p)`), every static hub
    /// partition's draw `(i, g)`, the direct draw and the rail itself, with a
    /// direct junction's curvature capped at `CELL_JUNCTION_DRIFT_V`. A
    /// stepped hub partition reads the rail as a boundary at its plan (W1b
    /// rule 6) and keeps the 10 uV band until stale-rail work lands (R121
    /// (3)). Linear closed-form hub partitions ride the path itself; a
    /// curved one only within its coupling bound (`couple_band`), whose
    /// error each aim leaves to the next: an aim as long as the readings
    /// allow left one near its tolerance, which then failed every aim at the
    /// bound's 1 ns floor until the segment's decay freed some (cold 212/4:
    /// a 74LS00's output node on 202 uF, a 1 nA current's tolerance spent,
    /// decay 12 ms; rail events 18k -> 59k). Such a board keeps the 10 uV
    /// band too (CAD-2).
    fn cell_drift_cap(&self, u: f64, i_d: f64, g_d: f64) -> f64 {
        let base = rails::RAIL_DRIFT_V;
        if !self.stepped.hub_partitions().is_empty() || self.closed_form.curved_on_cell_path() {
            return base;
        }
        let w0v = |v: f64| 1e-4 + 1e-3 * v.abs();
        let w0i = |i: f64| 1e-9 + 1e-3 * i.abs();
        let slack = rails::CELL_READING_SLACK;
        let mut d = rails::CELL_DRIFT_MAX_V.min(base + slack * w0v(u));
        self.static_solver.for_each_hub_line(|x, s, u_p| {
            if s != 0.0 {
                d = d.min(base + slack * w0v(x + s * (u - u_p)) / s.abs());
            }
        });
        let hub = self.hub.as_ref().unwrap();
        for (p, c) in hub.contrib.iter().enumerate() {
            if c.active && c.b.is_none() && self.partition_kinds[p] == PartitionKind::Static && c.g != 0.0 {
                d = d.min(base + slack * w0i(c.i + c.g * (u - c.u_p)) / c.g.abs());
            }
        }
        // The rail node's own shunt is no reading.
        let g_dir = g_d - static_part::NODE_RSHUNT_G;
        if g_dir != 0.0 {
            d = d.min(base + slack * w0i(i_d) / g_dir.abs());
        }
        if !hub.direct_junctions.is_empty() {
            d = d.min(rails::CELL_JUNCTION_DRIFT_V);
        }
        // A direct kernel has no curvature bound here yet (D-K 1.6): the
        // band is the floor, `RAIL_DRIFT_V` (N12 item 3b, N11V: the
        // narrowest band, `RAIL_MOVE_EPS`, lies under it, so a `min` with it
        // was undone by the `max` below).
        const _: () = assert!(super::curvature::NARROWEST_BAND < rails::RAIL_DRIFT_V);
        if !hub.direct_kernels.is_empty() {
            return base;
        }
        d.max(base)
    }

    /// The rail values near `u` at which a logic input of an IC the scan
    /// reads meets one of its levels (R121): the input on a node that moves
    /// with the rail on a line (`supply_line`), the levels from the IC's
    /// power at its supplies' lines, each affine in the rail between the
    /// kinks (`rail_kinks`, also watched), so one difference over 1 mV finds
    /// the root. Between solves the published input does not move with the
    /// rail, so without these a flip waited for the next solve or the 20 mV
    /// scan.
    #[cfg(test)]
    pub(super) fn logic_crossings(&self, u: f64) -> Vec<f64> {
        let mut out = Vec::new();
        self.each_logic_crossing(u, |us| out.push(us));
        out
    }

    /// [`Self::logic_crossings`] handed to `out` one at a time, in the same
    /// order (BATRT: the path watch keeps only the nearest two).
    pub(super) fn each_logic_crossing(&self, u: f64, mut out: impl FnMut(f64)) {
        let Some(hub) = self.hub.as_ref() else { return };
        let du = 1e-3;
        for group in hub.logic_groups.iter() {
            let ic = &self.ics[group.ic as usize].1;
            let (Some((av, sv)), Some((ag, sg))) = (self.supply_line(ic.vcc.node), self.supply_line(ic.gnd.node)) else { continue };
            let p0 = digital::power::ic_power(ic, av + sv * u, ag + sg * u);
            let p1 = digital::power::ic_power(ic, av + sv * (u + du), ag + sg * (u + du));
            if !p0.powered || !p1.powered {
                continue;
            }
            // The levels at `u` and `u + du`, pairwise (no list per group:
            // the battery SAP-1 asks this of its scan readers at each of its
            // 21,000 rail events a simulated second).
            let mut th0 = [p0.vil, p0.vih, 0.0, 0.0];
            let mut th1 = [p1.vil, p1.vih, 0.0, 0.0];
            let mut levels = 2;
            if let (Some(a), Some(b)) = (p0.schmitt, p1.schmitt) {
                th0[2..].copy_from_slice(&[a.0, a.1]);
                th1[2..].copy_from_slice(&[b.0, b.1]);
                levels = 4;
            }
            let (th0, th1) = (&th0[..levels], &th1[..levels]);
            // The most a level moves per volt of rail.
            let dt_max = th0.iter().zip(th1).map(|(t0, t1)| (t1 - t0).abs()).fold(0.0, f64::max) / du;
            for &node in &group.nodes {
                let (a, s) = match self.supply_line(node) {
                    Some(l) => l,
                    None => (self.voltages[node], 0.0),
                };
                // BATRT: a bound on `|slope|` below (the pin's and its
                // ground's lines' difference, the levels' motion, and the
                // differences' rounding, 1e-12 against their 8 ulp of the
                // magnitudes they are taken from): a level whose `|f0|`
                // puts its root `|f0 / slope|` past `CELL_DRIFT_MAX_V` even
                // at that slope keeps nothing, as the search below would
                // not, so it is not searched. Exact: every root kept is
                // computed as before.
                let mag = a.abs() + ag.abs() + (s.abs() + sg.abs()) * (u.abs() + du) + th0.iter().chain(th1).fold(0.0, |m: f64, t| m.max(t.abs())) * 2.0;
                let slope_max = (s - sg).abs() + dt_max + 1e-12 * (1.0 + mag) / du;
                let far = rails::CELL_DRIFT_MAX_V * slope_max * (1.0 + 1e-6);
                for (t0, t1) in th0.iter().zip(th1) {
                    // A level is read against the pin less its ground.
                    let f0 = (a + s * u) - (ag + sg * u) - t0;
                    if f0.abs() >= far {
                        continue;
                    }
                    let f1 = (a + s * (u + du)) - (ag + sg * (u + du)) - t1;
                    let slope = (f1 - f0) / du;
                    if slope != 0.0 {
                        let us = u - f0 / slope;
                        if us.is_finite() && (us - u).abs() < rails::CELL_DRIFT_MAX_V {
                            out(us);
                        }
                    }
                }
            }
        }
    }

    /// The rail ICs (positions in `ics`, in `rail_ics` order) with a driver
    /// [`Self::direct_at`] may count: what it filters on every call, which no
    /// rail value changes, taken once for the iterates of one rail solve.
    fn rail_drawing_ics(&self) -> Vec<u32> {
        let Some(hub) = self.hub.as_ref() else { return Vec::new() };
        let rail = hub.node;
        let free = |n: usize| n != rail && !self.fixed_node[n];
        hub.rail_ics.iter().copied().filter(|&pos| {
            let ic = &self.ics[pos as usize].1;
            self.ic_driver_ids[pos as usize].iter().any(|&id| self.driver_snapshot.get(id as usize).is_some_and(|driver| may_draw_from_rail(driver, ic, rail, &free)))
        }).collect()
    }

    /// The direct kernels' draw at rail `u` and its slope (N11 item 1),
    /// out of the hot walk: no SAP-1 has one.
    #[cold]
    #[inline(never)]
    fn direct_kernels_draw(&self, u: f64) -> (f64, f64) {
        let hub = self.hub.as_ref().unwrap();
        self.kernels.rail_draw(&hub.direct_kernels, &self.voltages, hub.node, u, |_, _| {})
    }

    /// [`Self::direct_at`], walking only `drawing` ([`Self::rail_drawing_ics`]
    /// at the same drivers) when given: the ICs it passes over are
    /// the ones the walk would skip, so every sum is the walk's to the bit.
    fn direct_at_among(&self, u: f64, drawing: Option<&[u32]>) -> (f64, f64) {
        let Some(hub) = self.hub.as_ref() else { return (0.0, 0.0) };
        let rail = hub.node;
        let v = &self.voltages;
        // The rail node's own shunt.
        let (mut i, mut g) = (static_part::NODE_RSHUNT_G * u, static_part::NODE_RSHUNT_G);
        for &(k, c) in &hub.direct_contacts {
            let (a, b, gc, inj) = self.kcl_devices[k as usize].contributions[c as usize];
            let other = if a == rail { v[b] } else { v[a] };
            i += gc * (u - other);
            // A current source's injection is its branch current `a -> b`
            // at zero volts: out of the rail when the rail is `a`, into it
            // when it is `b`. Its slope is the shunt's alone.
            if inj != 0.0 {
                i += if a == rail { inj } else { -inj };
            }
            g += gc;
        }
        for &(gl, other) in &hub.direct_leaks {
            i += gl * (u - v[other]);
            g += gl;
        }
        for &k in &hub.direct_junctions {
            let j = &self.junctions[k as usize];
            // A failed LED stamps no junction at all, GMIN included (W1g
            // point 12).
            if self.slow.may_have_failed() && self.slow.is_failed(j.device) {
                continue;
            }
            if j.anode == rail {
                let vd = u - v[j.cathode];
                i += j.law.current(vd) + led::GMIN_D * vd;
                g += j.law.companion(vd).0;
            } else {
                let vd = v[j.anode] - u;
                i -= j.law.current(vd) + led::GMIN_D * vd;
                g += j.law.companion(vd).0;
            }
        }
        if !hub.direct_kernels.is_empty() {
            let (di, dg) = self.direct_kernels_draw(u);
            i += di;
            g += dg;
        }
        // An IC driver between the rail and another non-free node: its
        // conductance follows the IC's supply, so its slope is taken by a
        // difference. Its power is judged at `u` on both sides (Rails point
        // 4: power flips only at a rail event), or a rail within
        // `RAIL_DELTA` under a power floor would difference an unpowered
        // driver against a powered one: `vs / (R_out RAIL_DELTA)`, kS of
        // false slope.
        // One walk takes both sides of the difference, each summed in the
        // walk's order, so a draw is exactly what two walks gave. A driver
        // branch counts only between the rail and another non-free node; an
        // IC none of whose drivers can have one is passed over before its
        // power is computed, which is most of the rail's ICs (their outputs
        // drive free partition nodes) and most of this function's cost on a
        // battery SAP-1, where it runs about four times a rail solve.
        if !hub.rail_ics.is_empty() {
            let up = u + rails::RAIL_DELTA;
            let free = |n: usize| n != rail && !self.fixed_node[n];
            let (mut d0, mut d1) = (0.0, 0.0);
            for &pos in drawing.unwrap_or(&hub.rail_ics) {
                let (d, ic) = &self.ics[pos as usize];
                let ids = &self.ic_driver_ids[pos as usize];
                if drawing.is_none() && !ids.iter().any(|&id| self.driver_snapshot.get(id as usize).is_some_and(|driver| may_draw_from_rail(driver, ic, rail, &free))) {
                    continue;
                }
                let held = |node: usize| if node == rail { u } else { v[node] };
                if !digital::power::verdict(ic, held(ic.vcc.node), held(ic.gnd.node), self.power_hold(*d)) {
                    continue;
                }
                for (uu, total) in [(u, &mut d0), (up, &mut d1)] {
                    let at = |node: usize| if node == rail { uu } else { v[node] };
                    let mut power = digital::power::ic_power(ic, at(ic.vcc.node), at(ic.gnd.node));
                    digital::power::hold_onto(&mut power, ic, held(ic.vcc.node), held(ic.gnd.node), self.power_hold(*d));
                    for &id in ids {
                        let Some(driver) = self.driver_snapshot.get(id as usize) else { continue };
                        for (target, gd) in ic_driver_branches(&power, driver, ic).into_iter().flatten() {
                            let (a, b) = (driver.node, target);
                            if free(a) || free(b) || a == b {
                                continue;
                            }
                            if a == rail {
                                *total += gd * (uu - v[b]);
                            } else if b == rail {
                                *total += gd * (uu - v[a]);
                            }
                        }
                    }
                }
            }
            if d0 != 0.0 || d1 != 0.0 {
                i += d0;
                g += (d1 - d0) / rails::RAIL_DELTA;
            }
        }
        (i, g)
    }

    /// How running ramps move the direct devices' draw at rail `u` (R99
    /// (3)): each direct device to a node a ramp moves draws `g (u - v)` to
    /// first order, `g` its slope in that node as [`Self::direct_at`] takes
    /// it, so the draw moves at `adot = -sum g dv/dt` from the published
    /// nodes (every instant that solves the rail publishes the ramps there
    /// first, a `Rail` event included). Returns the rate and the span every
    /// one of those ramps runs over. `None` when no direct device reaches a
    /// running ramp.
    pub(super) fn direct_ramp(&self, u: f64) -> Option<DirectRamp> {
        if !self.wave.any_ramping() {
            return None;
        }
        let hub = self.hub.as_ref()?;
        // Most rails reach no running ramp: `direct_nodes` holds every node
        // the rail equation reads outside a partition.
        let ramping = &self.wave.ramping;
        if !hub.direct_nodes.iter().zip(ramping).any(|(&d, &r)| d && r) {
            return None;
        }
        let rail = hub.node;
        let v = &self.voltages;
        let mut out = DirectRamp { adot: 0.0, from: f64::NEG_INFINITY, until: f64::INFINITY };
        let mut any = false;
        let mut term = |g: f64, node: usize| {
            let Some((slope, from, until)) = self.wave.node_ramp_span(node) else { return };
            any = true;
            out.adot -= g * slope;
            out.from = out.from.max(from);
            out.until = out.until.min(until);
        };
        for &(k, c) in &hub.direct_contacts {
            // A current source's injection is constant: it moves no draw.
            let (a, b, gc, _) = self.kcl_devices[k as usize].contributions[c as usize];
            term(gc, if a == rail { b } else { a });
        }
        for &(gl, other) in &hub.direct_leaks {
            term(gl, other);
        }
        for &k in &hub.direct_junctions {
            let j = &self.junctions[k as usize];
            if self.slow.may_have_failed() && self.slow.is_failed(j.device) {
                continue;
            }
            let (vd, far) = if j.anode == rail { (u - v[j.cathode], j.cathode) } else { (v[j.anode] - u, j.anode) };
            if ramping[far] {
                term(j.law.companion(vd).0, far);
            }
        }
        if !hub.direct_kernels.is_empty() {
            // The draw's slope in a far node is minus a conductance's.
            self.kernels.rail_draw(&hub.direct_kernels, v, rail, u, |node, g| {
                if ramping[node] {
                    term(-g, node);
                }
            });
        }
        // An IC driver between the rail and a node a ramp moves (a powered
        // chip's output into a source): its conductance at `u`. Only a chip
        // with a pin on such a node can have one.
        let free = |n: usize| n != rail && !self.fixed_node[n];
        for &pos in &hub.rail_ics {
            let (d, ic) = &self.ics[pos as usize];
            if ![&ic.vcc, &ic.gnd].into_iter().chain(&ic.logic).any(|pin| ramping[pin.node]) {
                continue;
            }
            let held = |node: usize| if node == rail { u } else { v[node] };
            if !digital::power::verdict(ic, held(ic.vcc.node), held(ic.gnd.node), self.power_hold(*d)) {
                continue;
            }
            let mut power = digital::power::ic_power(ic, held(ic.vcc.node), held(ic.gnd.node));
            digital::power::hold_onto(&mut power, ic, held(ic.vcc.node), held(ic.gnd.node), self.power_hold(*d));
            for &id in &self.ic_driver_ids[pos as usize] {
                let Some(driver) = self.driver_snapshot.get(id as usize) else { continue };
                for (target, gd) in ic_driver_branches(&power, driver, ic).into_iter().flatten() {
                    let (a, b) = (driver.node, target);
                    if free(a) || free(b) || a == b {
                        continue;
                    }
                    if a == rail {
                        term(gd, b);
                    } else if b == rail {
                        term(gd, a);
                    }
                }
            }
        }
        (any && out.adot != 0.0).then_some(out)
    }

    /// Each rail capacitor's `(position in fixed_pair_capacitors, sign, far
    /// node)`: `sign` is `+1` when its `pins[0]` is on the rail, so `sign *
    /// vc` is its charge measured from the far node to the rail.
    /// W2c's carry: in CC the rail's segment carries the rail capacitors
    /// (Rails point 4), so a fixed pair's own anchor is not their charge.
    /// Their charge is the segment's at `now`, less what the closed-form
    /// draws took since it was aimed (as the next rail solve reads it), each
    /// capacitor with an esr at that charge and one without at the rail
    /// (as a CC exit hands them on, `tie_exit`), by fixed-pair index. Empty
    /// unless a PSU hub is in CC with a segment.
    pub(super) fn cc_rail_cap_charges(&self, now: f64) -> Vec<(usize, f64)> {
        let Some(seg) = self.hub.as_ref().filter(|h| h.state.reg == Regime::Cc || h.battery().is_some()).and_then(|h| h.state.cap_seg.as_ref()) else { return Vec::new() };
        let (_, _, _, cf_parts) = self.partition_totals(now);
        let (u, q) = (seg.at(now), seg.charge_at(now) - self.cf_drift_charge(now, &cf_parts));
        self.rail_cap_ends()
            .map(|(k, sign, far)| {
                let held = if self.fixed_pair_capacitors[k].esr > 0.0 { q } else { u };
                (k, sign * (held - self.voltages[far]))
            })
            .collect()
    }

    /// Ruling R124: the rail capacitors' charge at load, as a rail voltage
    /// (C-weighted, as the segment carries it): each one's anchor, the
    /// charge it was loaded with (0 V unless carried), from its far node.
    fn rail_cap_load_charge(&self) -> f64 {
        let hub = self.hub.as_ref().expect("a hub");
        let q: f64 = self.rail_cap_ends().map(|(k, sign, far)| {
            let cap = &self.fixed_pair_capacitors[k];
            cap.c * (sign * cap.vc0 + self.voltages[far])
        }).sum();
        q / hub.c_rail
    }

    /// PSUNL (N21 item 2.1): each nonlinear charge-only pair on the rail
    /// (`rail_charge_pairs`) takes a capacitance from its charge as it
    /// stands at `now` (in CC the segment's rail, esr 0; otherwise its
    /// anchor), and the rail's `C_rail` and `esr_eff` follow, before the rail
    /// solve aims its segment. Every catalog build has none.
    ///
    /// PSUNL2: the band `x ± dv` of the rail `x` where its `dq/dv` stays
    /// within `RAIL_CHARGE_C_SHARE` of its value at `x` is kept
    /// (`rail_charge_band` watches its ends), and in CC the capacitance is
    /// the secant `(q(x + s dv) - q(x)) / (s dv)` across the half the rail
    /// was travelling into (`s`, the ending segment's direction): a segment
    /// that runs to the band's end moves exactly `q`'s charge for a
    /// quadratic `q` (the tangent at `x` moved `c1 dv^2` less each band, the
    /// same sign every band). With no segment ending here (a CC entry, CV)
    /// it is the tangent.
    /// The band and the secant are in the rail's own voltage: the pair's
    /// rail row `dq_r/dv_r` (`KernelSet::rail_charge`), so a kernel of
    /// three or more terminals reads the same way (item 2.3).
    /// PSUNL6 (item 2.4): with its other pins where they stand, that is the
    /// pair's own voltage; a far pin a ramp moves turns the secant's
    /// direction to the pair's (`travel`) and its band to a watch of its own
    /// (`rail_charge_band`).
    fn refresh_rail_charge_pairs(&mut self, now: f64) -> Result<(), String> {
        if self.rail_charge_pairs.is_empty() {
            return Ok(());
        }
        let Some(hub) = self.hub.as_ref() else { return Ok(()) };
        let seg = hub.state.cap_seg.as_ref().filter(|_| hub.state.reg == Regime::Cc);
        let seg_u = seg.map(|s| s.at(now));
        let rate = seg.map(|s| s.charge_slope_at(now));
        let node = hub.node;
        for j in 0..self.rail_charge_pairs.len() {
            let (k, d, _) = self.rail_charge_pairs[j];
            let cap = &self.fixed_pair_capacitors[k as usize];
            // PSUNL6 (N21 item 2.4): the direction the pair's own voltage
            // travelled, the rail's less its far pin's (a ramp's slope over
            // the step ending here; 0 on a still node).
            let travel = rate.map_or(0.0, |r| {
                let far = if cap.nodes.0 == node { cap.nodes.1 } else { cap.nodes.0 };
                let r = r - self.wave.node_rate_ending(far, now);
                if r > 0.0 { 1.0 } else if r < 0.0 { -1.0 } else { 0.0 }
            });
            // The rail where the pair's charge stands (PSUNL2 item 2.3: its
            // rail terminal's; every other terminal is still).
            let x = seg_u.unwrap_or_else(|| {
                let vc = cap.charge(now);
                if cap.nodes.0 == node { self.voltages[cap.nodes.1] + vc } else { self.voltages[cap.nodes.0] - vc }
            });
            let at = |x: f64| self.kernels.rail_charge(d as usize, &self.voltages, node, x);
            let tangent = at(x).map_or(f64::NAN, |a| a.1);
            if !(tangent > 0.0 && tangent.is_finite()) {
                return Err(format!("a nonlinear charge on the bench supply's rail (device {d}) has dq/dv {tangent:e} at {x} V: no rail capacitor"));
            }
            let held = |x: f64| at(x).is_some_and(|a| (a.1 - tangent).abs() <= RAIL_CHARGE_C_SHARE * tangent);
            let mut dv = x.abs().max(1.0);
            for _ in 0..64 {
                if held(x - dv) && held(x + dv) {
                    break;
                }
                dv *= 0.5;
            }
            let q = |x: f64| at(x).map_or(f64::NAN, |a| a.0);
            let secant = (q(x + travel * dv) - q(x)) / (travel * dv);
            let c = if travel != 0.0 && secant > 0.0 && secant.is_finite() { secant } else { tangent };
            self.fixed_pair_capacitors[k as usize].c = c;
            self.rail_charge_pairs[j].2 = dv;
        }
        let caps: Vec<(u32, f64)> = self.hub.as_ref().unwrap().caps.iter().map(|&(k, _)| (k, self.fixed_pair_capacitors[k as usize].c)).collect();
        let c_rail: f64 = caps.iter().map(|(_, c)| c).sum();
        let esr_eff = if c_rail > 0.0 { caps.iter().map(|&(k, c)| self.fixed_pair_capacitors[k as usize].esr * c * c).sum::<f64>() / (c_rail * c_rail) } else { 0.0 };
        let hub = self.hub.as_mut().unwrap();
        (hub.caps, hub.c_rail, hub.esr_eff) = (caps, c_rail, esr_eff);
        Ok(())
    }

    /// PSUNL2 (N21 item 2.3): a kernel rail capacitor's two nodes as its
    /// own terminals `(ta, tb)` (its carry record's order): `(0, 1)` but for
    /// a kernel of three or more terminals placed from a later rail one.
    pub(super) fn rail_pair_terminals(&self, cap: &FixedPairCapacitor) -> (usize, usize) {
        if !self.rail_charge_pairs.iter().any(|&(_, d, _)| d as usize == cap.device_index) {
            return (0, 1);
        }
        let terminals = self.kernels.device_terminals();
        let Some((_, nodes)) = terminals.iter().find(|(d, _)| *d as usize == cap.device_index) else { return (0, 1) };
        match (nodes.iter().position(|&n| n == cap.nodes.0), nodes.iter().position(|&n| n == cap.nodes.1)) {
            (Some(a), Some(b)) if a != b => (a, b),
            _ => (0, 1),
        }
    }

    /// PSUNL (N21 item 2.1): the rails `u ± dv` past which a nonlinear
    /// charge-only pair's `dq/dv` has moved `RAIL_CHARGE_C_SHARE` of its
    /// value where its CC segment was aimed (`refresh_rail_charge_pairs`
    /// keeps `dv`; PSUNL2: the secant's band ends there): a threshold of
    /// the segment's watch, where the rail solves again.
    ///
    /// PSUNL6 (N21 item 2.4): the band is in the pair's own voltage `vd = u
    /// - vf` (`dv` was found with its far pin where it stands). A pair whose
    /// far pin a resolved ramp moves (`m`, [`Self::rail_cap_far_slope`])
    /// has `vd` the segment's motion less `m τ`, an exponential onto a line:
    /// its band is a watch of its own on that path (`band`), not rail
    /// thresholds.
    fn rail_charge_band(&self, now: f64, seg: &CapSeg, u: f64, th: &mut Vec<f64>, band: &mut Vec<Watch>) {
        for &(k, _, dv) in &self.rail_charge_pairs {
            if dv > 0.0 {
                let m = self.rail_cap_far_slope(k as usize, now);
                if m == 0.0 {
                    th.push(u + dv);
                    th.push(u - dv);
                } else {
                    let mut modes = seg.modes_at(now);
                    modes.push((0.0, -m));
                    band.push(Watch { value: 0.0, thresholds: vec![dv, -dv], cap: None, terms: vec![Motion::Path(Rc::new(RailModes::new(modes, 0.0, None)))] });
                }
            }
        }
    }

    /// PSUNL6 (N21 item 2.4): the slope a resolved ramp moves rail
    /// capacitor `k`'s far pin at from `now` (`from <= now < until`), 0 on a
    /// still node. Only a kernel pair reaches a moving far pin
    /// (`partition::rail_capacitor_kernel`), and the ramp's corners
    /// solve the rail again (`direct_nodes`).
    fn rail_cap_far_slope(&self, k: usize, now: f64) -> f64 {
        let Some(hub) = self.hub.as_ref() else { return 0.0 };
        let cap = &self.fixed_pair_capacitors[k];
        let far = if cap.nodes.0 == hub.node { cap.nodes.1 } else { cap.nodes.0 };
        match self.wave.node_ramp_span(far) {
            Some((slope, from, until)) if from <= now && now < until => slope,
            _ => 0.0,
        }
    }

    /// PSUNL6 (N21 item 2.4): `sum C_k m_k` over the PSU rail's capacitors
    /// whose far pin a ramp moves: each carries `C_k (du/dt - m_k)`, so the
    /// rail's drive gains the constant `C_k m_k` until the next corner, and
    /// the rail is an exponential onto a shifted level there (in CV, the
    /// supply delivers `-C_k m_k` more). 0 without a running ramp, and for
    /// every catalog build (no rail capacitor reaches a moving node).
    fn rail_cap_ramp_drive(&self, now: f64) -> f64 {
        let Some(hub) = self.hub.as_ref().filter(|h| h.psu().is_some()) else { return 0.0 };
        if hub.caps.is_empty() || !self.wave.any_ramping() {
            return 0.0;
        }
        hub.caps.iter().map(|&(k, _)| self.fixed_pair_capacitors[k as usize].c * self.rail_cap_far_slope(k as usize, now)).sum()
    }

    fn rail_cap_ends(&self) -> impl Iterator<Item = (usize, f64, usize)> + '_ {
        let hub = self.hub.as_ref().expect("a hub");
        hub.caps.iter().map(move |&(k, _)| {
            let cap = &self.fixed_pair_capacitors[k as usize];
            if cap.nodes.0 == hub.node {
                (k as usize, 1.0, cap.nodes.1)
            } else {
                (k as usize, -1.0, cap.nodes.0)
            }
        })
    }

    /// Ruling R116 (2), decline-only: the hub's bench supply while it is in
    /// CV, the one regime where it can be driven to sink (in CC it delivers
    /// its limit), for `check_back_drive` to judge from its KCL.
    pub(super) fn hub_psu_cv(&self) -> Option<usize> {
        let hub = self.hub.as_ref()?;
        (matches!(hub.kind, HubKind::Psu { .. }) && hub.state.reg == Regime::Cv).then_some(hub.device)
    }

    /// Ruling R116 (2), decline-only: whether the hub supply's `sink`, after
    /// a CC to CV return the CC phase overshot, is that overshoot pulled
    /// back (`RailState::exit_sink`): less at every publish than at the one
    /// before, and never at a host stop, where a published sample would
    /// read it (a drive that set in at the exit is declined there at the
    /// latest). Sourcing again ends the watch over the exit.
    pub(super) fn exit_relaxing(&mut self, now: f64, sink: f64, synced: bool) -> bool {
        let Some(hub) = self.hub.as_mut() else { return false };
        let Some((t, last)) = hub.state.exit_sink else { return false };
        if !(sink > super::BACK_DRIVE_SINK_A) {
            hub.state.exit_sink = None;
            return false;
        }
        // A second publish at the same instant reads the same sink to its
        // rounding (cold 135 tpl 5: 2e-10 A apart on 1.48 A): the pull-back
        // is judged across instants.
        if now == t {
            return !synced;
        }
        hub.state.exit_sink = Some((now, sink));
        !synced && sink < last
    }

    /// What the rail capacitors would draw at the setpoint `v` while they
    /// hold the rail short of it, and the rail they hold (Rails point 5):
    /// each one's deficit is `dir (V - V_f - vc)`, read from its charge at
    /// `now`.
    fn rail_cap_demand(&self, now: f64, v: f64) -> CapDemand {
        let hub = self.hub.as_ref().expect("a hub");
        let dir = direction(v);
        CapDemand::of(
            v,
            hub.c_rail,
            self.rail_cap_ends().map(|(k, sign, far)| {
                let cap = &self.fixed_pair_capacitors[k];
                (cap.c, cap.esr, dir * ((v - self.voltages[far]) - sign * cap.charge(now)))
            }),
        )
    }

    /// Drains every contribution the partition solvers produced into the
    /// rail.
    fn drain_contributions(&mut self) {
        let Some(hub) = self.hub.as_mut() else {
            self.static_solver.drain_hub_updates().for_each(drop);
            self.closed_form.drain_hub_updates().for_each(drop);
            self.stepped.drain_hub_updates().for_each(drop);
            return;
        };
        let window = self.window;
        for (p, c) in self.static_solver.drain_hub_updates() {
            hub.set_contrib(p, c, window);
        }
        for (p, c) in self.closed_form.drain_hub_updates() {
            hub.set_contrib(p, c, window);
            // A closed-form contribution's trajectory moves whenever it is
            // re-anchored, even when its terms are unchanged.
            hub.dirty = true;
        }
        for (p, c) in self.stepped.drain_hub_updates() {
            hub.set_contrib(p, c, window);
            hub.dirty = true;
        }
    }

    /// Ruling R74's landing (`rail_loop`): as the rail sags from the setpoint
    /// the chip with the highest power edge browns out first, so the edges
    /// are walked down from the highest, each one's chips put off in turn,
    /// until the draw at the setpoint falls within the limit: the CC point
    /// lies at that edge, and only its chips are held (`hold_on_rail`); the
    /// ones whose edges sit above it are powered again where the rail lands
    /// (REFV's probe T1e: a 74LS00 drawing nothing with a 4.5 V floor above
    /// 471 tpl 2's culprit at 4.275 V; held first and kept, default mode
    /// declined at load). The walk is a trial, put back bit for bit.
    fn r74_landing(&mut self, now: f64, drivers: &[Driver]) -> Result<Option<(f64, Vec<usize>)>, String> {
        let Some(first) = self.cv_past_limit_landing(now) else { return Ok(None) };
        let checkpoint = (self.snapshot(), self.dynamic_snapshot(), self.hub.as_ref().map(|h| (h.state.a_run, h.state.g_run)), self.hold_counts);
        let mut landing = first;
        let mut readers = Vec::new();
        for _ in 0..self.ics.len() {
            let mut seed = Vec::new();
            for &d in &landing.1 {
                seed.extend(self.write_power_hold(d, hold::probe(false)).into_iter().map(|p| p.0 as usize));
            }
            seed.sort_unstable();
            seed.dedup();
            match self.hold_passes(now, drivers, &mut readers, seed) {
                Ok(hold::Passes::Settled(_)) => {}
                _ => break,
            }
            match self.cv_past_limit_landing(now) {
                Some(next) => landing = next,
                None => break,
            }
        }
        let ((published, dynamic), sums, counts) = ((checkpoint.0, checkpoint.1), checkpoint.2, checkpoint.3);
        self.restore(published);
        self.dynamic_restore(dynamic);
        if let (Some(hub), Some((a, g))) = (self.hub.as_mut(), sums) {
            (hub.state.a_run, hub.state.g_run) = (a, g);
        }
        self.hold_counts = counts;
        Ok(Some(landing))
    }

    /// Ruling R74's trigger (`rail_loop`): a PSU with no rail capacitor
    /// settled in CV past its limit in its own direction, and under its
    /// setpoint a free rail IC's power edge; the highest such edge and the
    /// ICs whose edge it is.
    fn cv_past_limit_landing(&self, now: f64) -> Option<(f64, Vec<usize>)> {
        let hub = self.hub.as_ref()?;
        let (v, i_limit) = hub.psu_setpoint()?;
        // With a rail capacitor the entry keeps the Newton's candidate and an
        // edge landing is ruled under R68/R69, not here (cold 559 tpl 0 and
        // 175 tpl 2: landed here, a 555 behind 380 uF slid to the episode
        // guard where exact mode holds nothing).
        if hub.c_rail > 0.0 {
            return None;
        }
        if hub.state.reg != Regime::Cv || !(direction(v) * self.rail_draw_at(now, hub.state.u) > i_limit + rails::REACHED_REL * i_limit.max(1.0)) {
            return None;
        }
        let dir = direction(v);
        let mut best: Option<(f64, Vec<usize>)> = None;
        for &pos in &hub.rail_ics {
            let (d, ic) = &self.ics[pos as usize];
            if ic.vcc.open || ic.gnd.open || !self.power_hold(*d).is_free() {
                continue;
            }
            let (lo, hi) = (ic.vcc_min * 0.9, ic.vcc_max * 1.1);
            let edges = match (ic.vcc.node == hub.node, ic.gnd.node == hub.node) {
                (true, false) => [self.voltages[ic.gnd.node] + lo, self.voltages[ic.gnd.node] + hi],
                (false, true) => [self.voltages[ic.vcc.node] - hi, self.voltages[ic.vcc.node] - lo],
                _ => continue,
            };
            // A board's ceiling is infinite (P3-a): no edge there.
            for e in edges.into_iter().filter(|&e| dir * e < v.abs() && e.is_finite()) {
                match best.as_mut() {
                    Some((b, list)) if (dir * e - dir * *b).abs() <= rails::REACHED_REL * e.abs().max(1.0) => list.push(*d),
                    Some((b, _)) if dir * e < dir * *b => {}
                    _ => best = Some((e, vec![*d])),
                }
            }
        }
        best
    }

    /// The rails at which a free rail IC's power window flips (`rails::
    /// cc_entry_rail`): each window edge of a rail IC with one supply pin on
    /// the rail, the other read where it stands, as `direct_at` judges it. A
    /// held IC's verdict does not move with the rail, and one with both
    /// supply pins on it is never powered.
    pub(super) fn power_edges(&self) -> Vec<f64> {
        let Some(hub) = self.hub.as_ref() else { return Vec::new() };
        let rail = hub.node;
        let mut out = Vec::new();
        for &pos in &hub.rail_ics {
            let (d, ic) = &self.ics[pos as usize];
            if ic.vcc.open || ic.gnd.open || !self.power_hold(*d).is_free() {
                continue;
            }
            let (lo, hi) = (ic.vcc_min * 0.9, ic.vcc_max * 1.1);
            match (ic.vcc.node == rail, ic.gnd.node == rail) {
                (true, false) => {
                    // A board's ceiling is infinite (P3-a): no edge there.
                    let g = self.voltages[ic.gnd.node];
                    out.push(g + lo);
                    if hi < f64::INFINITY {
                        out.push(g + hi);
                    }
                }
                (false, true) => {
                    let c = self.voltages[ic.vcc.node];
                    if hi < f64::INFINITY {
                        out.push(c - hi);
                    }
                    out.push(c - lo);
                }
                _ => {}
            }
        }
        out
    }

    /// The rail's whole draw at `now` were the rail at `u`: the partitions'
    /// linearised terms and the direct devices exact there.
    /// The rail's own conductance on the scale of a slide's aim (ruling
    /// R92, `hold::segment_aim`): the direct devices' slope at `u` and the
    /// static partitions' conductance to it. A stepped or closed-form
    /// partition's conductance is its capacitors' companions at its step, a
    /// capacitance on the aim's scale, not a conductance: counted, cold 766
    /// tpl 0's read 4e6 S, and the duty swung between its ends at each W0
    /// crossing to its follow cap.
    pub(super) fn rail_draw_slope(&self, u: f64) -> f64 {
        let hub = self.hub.as_ref().expect("a hub");
        let statics: f64 = hub.contrib.iter().enumerate().filter(|&(p, c)| c.active && c.b.is_none() && self.partition_kinds[p] == PartitionKind::Static).map(|(_, c)| c.g).sum();
        statics + self.direct_at(u).1
    }

    pub(super) fn rail_draw_at(&self, now: f64, u: f64) -> f64 {
        let (a_p, g_p, _, _) = self.partition_totals(now);
        a_p + g_p * u + self.direct_at(u).0
    }

    /// `(A0, G)` of the partitions at `t`: the running sums of the static and
    /// stepped terms, and every closed-form term at its `vc(t)`, with the
    /// closed-form partitions those terms are, in the same order.
    fn partition_totals(&self, t: f64) -> (f64, f64, Vec<HubTerm>, Vec<usize>) {
        let hub = self.hub.as_ref().expect("a hub");
        let (mut a, mut g) = (hub.state.a_run, hub.state.g_run);
        let (mut terms, mut parts) = (Vec::new(), Vec::new());
        for &p in &hub.cf_hubs {
            if !hub.contrib[p].active {
                continue;
            }
            if let Some(term) = self.closed_form.hub_term(p, t) {
                // A curved segment's slope at its present `vc` (R8 (a)).
                let tg = if term.g1 != 0.0 { term.g + term.g1 * term.vc } else { term.g };
                a += term.a + term.b * term.vc - tg * term.u_seg;
                g += tg;
                terms.push(term);
                parts.push(p);
            }
        }
        (a, g, terms, parts)
    }

    /// One rail solve at `now` (Rails points 2, 5 and 6): advances SoC, solves
    /// the rail in the present regime, runs the regime rules (at most one
    /// transition) and holds the draws for the next interval. Returns the
    /// rail before it, whether the regime changed, and at a CC exit with a
    /// rail capacitor whose rail had not reached the setpoint, the charge
    /// the capacitors keep (`tie_exit`).
    fn solve_rail(&mut self, now: f64) -> Result<(f64, bool, Option<f64>), String> {
        // SoC first, from the draws held at the last solve; a stepped hub
        // partition's part of them only until its step commits, then the
        // charge its own integrator moved (BATRAIL7, `settle_hub_bills`).
        {
            let bills = self.stepped.take_hub_bills();
            let hub = self.hub.as_mut().expect("a hub");
            if let HubKind::Battery(m) = &hub.kind {
                let dt = now - hub.state.t_last;
                // CAPF2: on the rail capacitors' segment the cell's own
                // current is its charge, the capacitors' with the draws'.
                let on_seg = bills.is_empty() && hub.state.held_parts.is_empty() && cell_path_charge(m, &hub.state, dt).is_none() && cell_cap_charge(m, &hub.state, dt).is_some();
                hub.state.battery = if bills.is_empty() && hub.state.held_parts.is_empty() {
                    cell_soc_after(m, &hub.state, dt)
                } else {
                    let (q, du) = cell_path_charge(m, &hub.state, dt).unwrap_or_else(|| (if dt > 0.0 { rails::held_charge(hub.state.held_i, &hub.state.held_cf, dt) } else { 0.0 }, 0.0));
                    let held = if dt > 0.0 { m.advance(&hub.state.battery, q).state } else { hub.state.battery };
                    rebill_soc(m, &held, settle_hub_bills(&mut hub.state, &bills, dt, du, now))
                };
                // Ruling R124: the rail capacitors' charge came from the cell
                // too, beside the draws it held.
                if let Some(seg) = hub.state.cap_seg.as_ref().filter(|_| dt > 0.0 && !on_seg) {
                    let q = hub.c_rail * (seg.charge_at(now) - seg.charge_at(hub.state.t_last));
                    hub.state.battery = m.advance(&hub.state.battery, q).state;
                }
            }
            hub.state.t_last = now;
        }
        self.refresh_rail_charge_pairs(now)?;
        // A stepped hub partition that stepped the rail capacitors with it
        // (ruling R68, `sync_stepped_cc`) and committed now hands over their
        // charge; the segment held its draw linearised over the step.
        let handed = self.stepped.take_rail_charge(now);
        let (a_p, g_p, terms, cf_parts) = self.partition_totals(now);
        // PSUNL6 (N21 item 2.4): a rail capacitor to a ramping node adds
        // `C m` to the drive, in CC and in the regime rules alike.
        let ramp_drive = self.rail_cap_ramp_drive(now);
        let a_p = if ramp_drive != 0.0 { a_p - ramp_drive } else { a_p };
        // A CC rail capacitor's segment held the closed-form draws where they
        // stood when it was aimed; the charge their motion took since is
        // known in closed form, and comes off the capacitors' charge here.
        // The part of the draws the next segment holds, and the charge, are
        // over the one list of partitions the totals read.
        let cf_drift = self.cf_drift_charge(now, &cf_parts);
        let cf_frozen: f64 = terms.iter().map(|t| t.b_at(self.hub.as_ref().unwrap().state.u) * t.vc).sum();
        let hub = self.hub.as_ref().expect("a hub");
        // Each call is at the rail Newton's next iterate (or again at its
        // last): the last three are kept for the hold's trigger.
        hub.newton_trace.set([f64::NAN; 3]);
        let drawing = self.rail_drawing_ics();
        let direct = |u: f64| {
            let mut t = hub.newton_trace.get();
            if t[2].to_bits() != u.to_bits() {
                t = [t[1], t[2], u];
                hub.newton_trace.set(t);
            }
            self.direct_at_among(u, Some(&drawing))
        };
        let old_u = hub.state.u;
        let mut reg = hub.state.reg;
        let mut cap_seg = hub.state.cap_seg.clone();
        let has_cap = hub.c_rail > 0.0;
        // The CC segment's rail and charge as this solve finds them, before
        // it re-aims the segment: what a CC exit compares and keeps.
        let seg_found = cap_seg.as_ref().map(|s| (s.at(now), handed.unwrap_or_else(|| s.charge_at(now) - cf_drift)));
        // A running ramp moving a PSU's direct draws (R99 (3)): a CC rail
        // capacitor's segment follows it from `now`.
        let ramp = if hub.psu().is_some() { self.direct_ramp(old_u) } else { None };
        // The rail capacitors' segment (Rails point 4) from the charge `q`,
        // under a source `dl` with its own conductance `g_x` beside the
        // draws: a PSU's limit in CC (`g_x = 0`), or a cell's Norton, `E / r`
        // and `1 / r` (ruling R124: the cell's rail capacitance is a state of
        // the rail, `C du/dt = (E - u) / r - I_draw`, on the segment the CC
        // rail capacitors already take, with its watches and its stepped
        // hand-over, R68).
        //
        // BATSEG1: and `dl` moves on a line, `drain` per ampere the cell
        // delivers at the segment's asymptote, `(E - u_inf) / r`, the current
        // the line itself settles to (at the solve's rail the load seed's
        // draws are ~0 and a charging rail's are its inrush): a cell's `E / r`
        // falls as its SoC drains, `dE/dt / r = -(dE/dsoc) I / (Q_cell r)`
        // (`cell_norton`'s `e_dot`). Held at
        // the solve's SoC, each solve stepped the asymptote by the drift and
        // the segment's start read `C k (u_inf - u0) = dE / r`, 57 A0
        // on board 79's quiet rail; on the line the asymptote moves with `E`
        // and the rail follows it at its lag, `-s / k`.
        let cap_in = |dl: f64, g_x: f64, drain: f64, q: f64, cap_seg: &mut Option<CapSeg>| -> Result<f64, String> {
                        let g_p = g_p + g_x;
                        let e = hub.esr_eff;
                        let u = if e > 0.0 { rails::solve_cc_cap(q, e, dl, a_p, g_p, &direct)? } else { q };
                        let (a0, g) = {
                            let (i_d, g_d) = direct.at(u);
                            (a_p + (i_d - g_d * u), g_p + g_d)
                        };
                        let alpha = 1.0 / (1.0 + g * e);
                        // BATSEG1: and the charge the cell still delivers as
                        // the rail settles, `C_rail (u_inf - u) / (1 + r G)`,
                        // lowers `E` by the time it has: the segment aims at
                        // the asymptote that charge leaves (a step's inrush,
                        // billed at the next solve, stepped it there by
                        // `(dE/dQ) C_rail du`, 1.9 A0 at board 79's first 1 ms
                        // stop). The rail at `t0` is the one solved above.
                        // CAPF2: on the coupled path a draining cell's EMF
                        // is one more coupled state, `x = dl - dl_0` with
                        // `x' = -drain (dl - g_x u)`, a source the system's
                        // modes carry (`b = -1`): the cell drains at the
                        // current the path draws at each instant. As a line
                        // at the current the asymptote drew at the solve it
                        // held board 79's timing capacitor's draw where it
                        // stood at 0.16 ms (50 uA, falling to 18 uA by 0.1
                        // s), and its rail ran 2.5 nV under the cell's EMF by
                        // the next solve, the 22 uF reading 1.4 nA (1.4 W0)
                        // there. The adjustment below for the charge the
                        // settle still draws is in the pole too. Where the
                        // path declines the pole, the line as before.
                        let coupled_parts: Option<Vec<rails::Coupled>> = if cf_parts.is_empty() { None } else { cf_parts.iter().map(|&p| self.closed_form.coupling(p, now, u)).collect() };
                        let pole_modes = coupled_parts.clone().filter(|_| drain > 0.0 && g_x > 0.0).and_then(|mut c| {
                            c.push(rails::Coupled { f: -drain, gamma: drain * g_x, b: -1.0, r0: -drain * (dl - g_x * u) });
                            rails::coupled_modes_on_line(hub.c_rail, e, alpha, alpha * g / hub.c_rail, (dl - a0 - g * u) / hub.c_rail, &c, 0.0)
                        });
                        let on_pole = pole_modes.is_some();
                        let dl = if drain != 0.0 && !on_pole { dl - drain * hub.c_rail * ((dl - a0) / g - u) * g_x / g } else { dl };
                        let u_inf = (dl - a0) / g;
                        let dl_dot = if drain != 0.0 && !on_pole { -drain * (dl - g_x * u_inf).max(0.0) } else { 0.0 };
                        let (k, slope) = (alpha * g / hub.c_rail, alpha * (dl - a0 - g * u) / hub.c_rail);
                        // With closed-form hub partitions on it the rail and they
                        // advance together on the coupled system's own modes
                        // (ruling R15 (a)): each is aimed at `u` next, from its
                        // capacitor's voltage now, as `coupling` reads it.
                        let modes = pole_modes.or_else(|| coupled_parts.and_then(|c| rails::coupled_modes_on_line(hub.c_rail, e, alpha, k, slope / alpha, &c, dl_dot))).map(|modes| {
                            let esr = (e > 0.0).then(|| (k + alpha / (e * hub.c_rail), slope / alpha, 1.0 / (e * hub.c_rail)));
                            Rc::new(RailModes::new(modes, q, esr))
                        });
                        let coupled = modes.is_some();
                        // The coupled path takes no ramp yet: the README's R99
                        // item.
                        // Nor while a chip slides on the rail (ruling R92): its
                        // duty holds the rail at its edge, aimed on the segment
                        // as solved, and is solved again where the ramp's draw
                        // has carried it a band off. Followed in the segment
                        // too, the slide's centring answered the drift itself:
                        // R113 (2)'s board slid 4.7e-3 off its flat duty at 6
                        // ms (allowed 3.4e-3).
                        let sliding = hub.rail_ics.iter().any(|&pos| matches!(self.power_hold(self.ics[pos as usize].0).kind, digital::power::HoldKind::Duty(_)));
                        // Nor where stepped hub partitions step the rail
                        // capacitors (ruling R68): each step follows the ramp
                        // itself (`CcStep::a_o_at`) and hands the charge over
                        // at its commit, and the segment's ramp only moved the
                        // rail across its thresholds between commits: on cold
                        // 2575 tpl 2, 19,000 more rail events than without it
                        // to 1.2 s (+16 % wall), every reading the same.
                        let carried = self.stepped.any_hub_stepping();
                        let ramp = if coupled || sliding || carried { 0.0 } else { ramp.map_or(0.0, |r| -r.adot / g) };
                        // BATRAIL20: on a cell (`g_x > 0`) a stepped hub
                        // partition's draw moves on between rail solves while
                        // the segment held it where the last solve read it:
                        // through 78's OUT-high the timing chain's current
                        // falls ~0.27 A/s, and the rail ran `r dI/dt` times
                        // the solve's age low (-4.0 uV, the edges -1.66 us/s).
                        // The asymptote follows the stepped partitions' summed
                        // draw rate (`hub_draw_rate`: their states moving at
                        // their committed rates), as a PSU's follows a ramp
                        // (R99 (3)). Not on the coupled path, nor while a chip
                        // slides on the rail (above). BATRAIL23: each rate is
                        // the partition's backward Euler chord over its own
                        // next step (`hub_draw_chord`), not its instantaneous
                        // rate: carried over a segment far longer than the
                        // partition's own tau that rate is forward Euler past
                        // its stability limit (N16's 10 uF, tau 11 us, at 1 ms
                        // stops swung the rail +-0.1 V); the chord is the rate
                        // where the steps are short against tau and the
                        // draw's whole remaining move where they are long.
                        // BATRAIL25 (ruling: option 1): and the segment reads
                        // each such partition's slope over that same step,
                        // `G / (1 + h_p / tau)` from the same chord LU, in its
                        // `k` and `u_inf` (the draw at `u` as solved): what
                        // the partition's next step answers the rail's move
                        // with. Its held slope `G` is stiff over a step far
                        // longer than its tau: N16's rail rose 120 nV over a 1
                        // ms stop, `G` (0.101 S) bought 12 nA more draw for it
                        // and the step delivered ~1 nA, so the rail sat 0.63
                        // nV under its asymptote (8.5 nA in the 470 uF).
                        let (ramp, u_inf, k) = if g_x > 0.0 && hub.stepped_hubs && !coupled && !sliding {
                            let (mut adot, mut dg) = (0.0, 0.0);
                            for p in self.stepped.hub_partitions() {
                                if hub.contrib[p].active {
                                    if let Some((di, g_step)) = self.stepped.hub_draw_chord(p, u, &self.driver_snapshot, &self.live_params, &self.voltages) {
                                        adot += di;
                                        // The segment's sums hold its
                                        // published slope (`set_contrib`).
                                        if hub.contrib[p].b.is_none() {
                                            dg += g_step - hub.contrib[p].g;
                                        }
                                    }
                                }
                            }
                            if dg != 0.0 && g + dg > 0.0 {
                                let g_s = g + dg;
                                (ramp - adot / g_s, (dl - a0 - g * u) / g_s + u, alpha * g_s / hub.c_rail)
                            } else {
                                (ramp - adot / g, u_inf, k)
                            }
                        } else {
                            (ramp, u_inf, k)
                        };
                        // BATSEG1: the source's line moves the asymptote at
                        // `dl_dot` over the segment's own conductance, `k
                        // C_rail / alpha` (the stepped partitions' slope
                        // included); not while a chip slides on the rail
                        // (above), and on the coupled path as its `(0, s)` mode.
                        let ramp = if dl_dot != 0.0 && !coupled && !sliding { ramp + dl_dot * alpha / (k * hub.c_rail) } else { ramp };
                        *cap_seg = Some(CapSeg {
                            t0: now,
                            u0: u,
                            u_inf,
                            k,
                            slope,
                            alpha,
                            beta: alpha * e * (dl - a0),
                            ramp,
                            cf_frozen: if coupled { 0.0 } else { cf_frozen },
                            cf_count: if coupled { 0 } else { cf_parts.len() as u32 },
                            modes,
                        });
                        Ok(u)
        };
        let solve_in = |reg: Regime, cap_seg: &mut Option<CapSeg>, u_from: f64| -> Result<f64, String> {
            match (&hub.kind, reg) {
                (HubKind::Battery(m), _) => {
                    let soc = hub.state.battery.soc;
                    let (e, r) = (m.emf(soc), m.resistance(soc));
                    if has_cap && r > 0.0 {
                        // Ruling R124. At load the capacitors hold the charge
                        // they were loaded with (0 V unless carried), and the
                        // rail is that charge after the 1 ps backward-Euler
                        // seed every stepped partition takes at load
                        // (`stepped::SEED_H`), as exact mode's rail reads.
                        let q = match cap_seg.as_ref() {
                            Some(s) => handed.unwrap_or_else(|| s.charge_at(now) - cf_drift),
                            None => {
                                let q0 = self.rail_cap_load_charge();
                                let h_c = SEED_H / hub.c_rail;
                                let u = rails::solve_cc_cap(q0, hub.esr_eff + h_c, e / r, a_p, g_p + 1.0 / r, &direct)?;
                                q0 + (u - q0) * h_c / (hub.esr_eff + h_c)
                            }
                        };
                        let capacity = m.capacity_coulombs();
                        let drain = if capacity > 0.0 && soc > 0.0 { rails::soc_slopes(m, soc).0 / (capacity * r) } else { 0.0 };
                        return cap_in(e / r, 1.0 / r, drain, q, cap_seg);
                    }
                    rails::solve_battery(e, r, a_p, g_p, &direct, u_from)
                }
                (HubKind::Psu { v, .. }, Regime::Cv) => {
                    *cap_seg = None;
                    Ok(*v)
                }
                (HubKind::Psu { v, i_limit }, Regime::Cc) => {
                    let dl = direction(*v) * i_limit;
                    if has_cap {
                        // The rail is the capacitors' closed form, re-aimed at
                        // the new draws: their charge is continuous from where
                        // it stands (`u_from` when the segment starts), and the
                        // rail sits `esr_eff I_cap` above it, which steps with
                        // the draws.
                        let q = cap_seg.as_ref().map_or(u_from, |s| handed.unwrap_or_else(|| s.charge_at(now) - cf_drift));
                        cap_in(dl, 0.0, 0.0, q, cap_seg)
                    } else {
                        // A continuation that fails takes the entry's operating
                        // point, coming down from the setpoint (ruling G), as
                        // an exit and a re-entry would: a HIGH stage into a
                        // node below ground draws less as the rail rises, and
                        // a pass whose partitions moved can leave the Newton
                        // from the last rail nowhere to settle (cold 536 tpl
                        // 2). Failing that too other than by an edge landing,
                        // the continuation's own failure stands, solved again
                        // so its iterates are the hold's trigger's.
                        rails::solve_cc(*v, dl, a_p, g_p, &direct, u_from).or_else(|_| {
                            let i_at_v = rails::draw_at(a_p, g_p, &direct, *v);
                            match rails::cc_entry_rail(*v, dl, a_p, g_p, &direct, i_at_v, &self.power_edges()) {
                                Ok(u) => Ok(u),
                                Err(err) if err.starts_with(rails::EDGE_LANDING) => Err(err),
                                Err(_) => rails::solve_cc(*v, dl, a_p, g_p, &direct, u_from),
                            }
                        })
                    }
                }
            }
        };
        let mut u = solve_in(reg, &mut cap_seg, old_u)?;
        let mut changed = false;
        let mut keep = None;
        let mut exit_over = false;
        if let Some((v, i_limit)) = hub.psu() {
            let demand = if reg == Regime::Cv && has_cap { self.rail_cap_demand(now, v) } else { CapDemand::none(v) };
            let (next, u_cc) = rails::next_regime(reg, v, i_limit, has_cap, a_p, g_p, &direct, u, demand, &|| self.power_edges())?;
            if next != reg {
                reg = next;
                changed = true;
                // CC with a rail capacitor starts from the charge the
                // capacitors hold: the CV rail it leaves when none is below
                // the setpoint (continuous, Rails point 4), else their own.
                let from = if reg == Regime::Cc && has_cap {
                    cap_seg = None;
                    demand.held
                } else {
                    u
                };
                // A CC exit whose segment had not brought the rail to the
                // setpoint was carried past it by a step of the draws at this
                // instant (a source edge back-driving the rail through the
                // capacitors' esr): the supply current steps there, as in
                // classic, and the capacitors keep their charge (FXI, bug D).
                if reg == Regime::Cv {
                    keep = seg_found.filter(|&(u_seg, _)| direction(v) * u_seg < v.abs()).map(|(_, q)| q);
                }
                // Entering CC with no rail capacitor, the CC rail is the
                // operating point the clamp found (ruling G): the highest at
                // or below the setpoint, which a Newton from the setpoint
                // need not find again.
                // Ruling R116 (2): a CC exit this instant's CC rail has
                // overshot past rounding (`RailState::exit_sink`), its draws
                // not stepped here (`rail_jump`: an edge's sink is a drive).
                exit_over = reg == Regime::Cv && !self.rail_jump && direction(v) * u - v.abs() > EXIT_OVER_REL * v.abs().max(1.0);
                u = if reg == Regime::Cc && !has_cap { u_cc } else { solve_in(reg, &mut cap_seg, from)? };
            } else if reg == Regime::Cc && !has_cap && u_cc.to_bits() != u.to_bits() {
                // CC kept at the operating point below the setpoint, its
                // continuation having passed it (`rails::next_regime`).
                u = u_cc;
            }
        }
        // The draws held over the next interval (Rails point 6).
        let (i_d, g_d) = direct.at(u);
        let held_i = hub.state.a_run + hub.state.g_run * u + i_d;
        // BATRAIL7: each stepped hub partition's part of it, on a cell.
        let held_parts: Vec<(usize, f64, f64)> = if self.stepped.has_hub_partition() {
            hub.contrib.iter().enumerate().filter(|&(p, c)| c.active && c.b.is_none() && self.partition_kinds[p] == PartitionKind::Stepped).map(|(p, c)| (p, c.i + c.g * (u - c.u_p), c.g)).collect()
        } else {
            Vec::new()
        };
        let held_cf: Vec<CfTerm> = terms.iter().map(|t| CfTerm { a: t.a + t.g * (u - t.u_seg), b: t.b_at(u), vc0: t.vc, inf: t.inf, f: t.f, w: t.w }).collect();
        // A draining cell's closed-form hub partitions follow its rail until
        // the next solve (ruling R15 (a), `rails::CellDrive`): `kappa` from the
        // rail equation of point 2, and the drain's line as the implied
        // trajectory's SoC term (`rail_watches`).
        let cell = match &hub.kind {
            HubKind::Battery(m) if !cf_parts.is_empty() && cap_seg.is_none() => {
                let soc = hub.state.battery.soc;
                let r = m.resistance(soc);
                let (a0, g) = (a_p + (i_d - g_d * u), g_p + g_d);
                let draw = a0 + g * u;
                let kappa = if r == 0.0 { 0.0 } else { -r / (1.0 + r * g) };
                let rho = if draw > 0.0 && soc > 0.0 {
                    let (de, dr) = rails::soc_slopes(m, soc);
                    let dsoc_dt = -draw / m.capacity_coulombs();
                    (de - dr * draw) / (1.0 + r * g) * dsoc_dt
                } else {
                    0.0
                };
                Some(CellDrive { t0: now, kappa, rho })
            }
            _ => None,
        };
        // BANDQ1 (ruling (b)): a cell rail nothing else models between its
        // solves is read on its tangent from this one, `u + rate (t - now)`,
        // re-solved where that line would part from the rail by more than its
        // bound (`rails::line_bound_until`).
        let line = match &hub.kind {
            HubKind::Battery(m) if cell.is_none() && cap_seg.is_none() => {
                let soc = hub.state.battery.soc;
                let (a0, g) = (a_p + (i_d - g_d * u), g_p + g_d);
                let rate = rails::battery_line_rate(m, soc, a0, g, u);
                Some(((now, u, rate), rails::line_bound_until(m, soc, a0, g, u, rate, now)))
            }
            _ => None,
        };
        // With the partitions coupled through the cell (ruling R16 (B)), the
        // rail and they advance together on their system's own modes, as on a
        // CC rail capacitor's path: each follows the others' motion too, not
        // only its own and the drain's.
        let cell_path = match cell {
            Some(cd) if CELL_COUPLED => {
                let coupled: Option<Vec<rails::Coupled>> = cf_parts.iter().map(|&p| self.closed_form.coupling(p, now, u)).collect();
                coupled.and_then(|c| rails::cell_modes(cd.kappa, cd.rho, &c)).map(|modes| {
                    let slope = modes.iter().map(|m| m.1).sum();
                    CapSeg { t0: now, u0: u, u_inf: u, k: 0.0, slope, alpha: 1.0, beta: 0.0, ramp: 0.0, cf_frozen: 0.0, cf_count: 0, modes: Some(Rc::new(RailModes::new(modes, u, None))) }
                })
            }
            _ => None,
        };
        let cad_d = if rails::cell_cadence() && cell_path.is_some() { self.cell_drift_cap(u, i_d, g_d) } else { rails::RAIL_DRIFT_V };
        let moved = (u - old_u).abs() > rails::RAIL_MOVE_EPS;
        let settle = (u - old_u).abs() > rails::SETTLE_MOVE_V || changed;

        let hub = self.hub.as_mut().expect("a hub");
        if reg != hub.state.reg && matches!(hub.kind, HubKind::Psu { .. }) {
            hub.state.exit_sink = exit_over.then_some((f64::NEG_INFINITY, f64::INFINITY));
        }
        hub.state.reg = reg;
        hub.state.cap_seg = cap_seg;
        self.stepped.rail_seg = hub.state.cap_seg.clone().filter(|s| hub.battery().is_some() && s.modes.is_none());
        let cell_before = hub.state.cell;
        hub.state.cell = cell;
        let cad_on = rails::cell_cadence() && cell_path.is_some();
        if let (Some(old), Some(new)) = (cell_before, cell) {
            if new.t0 > old.t0 {
                hub.state.cad_rho_prev = Some((old.t0, old.rho));
            }
        }
        // R121 (R105 C2's time watch): the path holds the drain's line
        // straight, so the rail solves again before the line's own change
        // could put it `RAIL_DRIFT_V` off, `|rho_dot| tau^2 / 2`, `rho_dot`
        // from the line's change since the solve before. With no such history
        // yet, the 10 uV band.
        let (cad_d, cad_t) = if !cad_on {
            (cad_d, f64::INFINITY)
        } else {
            match (cell, hub.state.cad_rho_prev) {
                (Some(cd), Some((t1, rho1))) if cd.t0 > t1 => {
                    let rho_dot = ((cd.rho - rho1) / (cd.t0 - t1)).abs();
                    // A closed-form hub partition's current follows the
                    // rail's slope, `C du/dt`: the held line's slope errs by
                    // `rho_dot tau`, so its current by `C rho_dot tau`, held
                    // to the reading slack of that current's W0 (R13's 1 nF
                    // read 3.7 W0 at 1 us without it).
                    let slope = cell_path.as_ref().and_then(|p| p.modes.as_ref()).map_or(0.0, |m| m.slope(0.0).abs());
                    let tau_cf = self.closed_form.hub_caps().iter().map(|&c| rails::CELL_READING_SLACK * (1e-9 + 1e-3 * c * slope) / (c * rho_dot)).fold(f64::INFINITY, f64::min);
                    let tau = (2.0 * rails::RAIL_DRIFT_V / rho_dot).sqrt().min(tau_cf);
                    (cad_d, if rho_dot > 0.0 { now + tau } else { f64::INFINITY })
                }
                _ => (rails::RAIL_DRIFT_V, f64::INFINITY),
            }
        };
        hub.state.cad_d = cad_d;
        hub.state.cad_t = cad_t;
        // The held line's bound never comes before the 10 uV band's own
        // passage: the band held the same line straight that long, so within
        // it the readings err no more than they did on the band, and the rule
        // asks only for its slack beyond that. Without the floor a small
        // cell's line, turning with every charge of what it feeds, set
        // `C rho_dot tau` (a 219 nF timing capacitor at the 1 nA floor of its
        // current's W0) at 0.6 us, where the band solved every 9 us: SHIPV-G's
        // M272 (a 3 uAh cell, a 776 Hz monostable) took 35.6k rail events to
        // the band's 14.0k at 1 ms hosts, 17.2k to 2.0k at 1 us (CAD-4). The
        // band's passage is searched only where the path has not moved 10 uV
        // by the line's bound, and outside the memo the path watch reads back
        // (searched every time, and through the memo, it cost the battery
        // SAP-1 3 % of its instructions).
        hub.state.cell_until = cell_path.as_ref().and_then(|p| p.modes.as_ref()).map_or(f64::INFINITY, |m| {
            let passage = |d: f64| {
                let (up, down) = m.passages(Some(d), Some(-d));
                now + up.min(down)
            };
            let drift = passage(cad_d);
            // Where the path has moved 10 uV by the line's bound, the band
            // had solved by then too.
            if !(cad_t < drift && cad_d > rails::RAIL_DRIFT_V && m.du(cad_t - now).abs() < rails::RAIL_DRIFT_V) {
                return drift.min(cad_t);
            }
            let band = now + m.passage_either_unmemoised(rails::RAIL_DRIFT_V);
            drift.min(cad_t.max(band))
        });
        hub.state.cell_path = cell_path;
        hub.state.line = line.map(|l| l.0);
        hub.state.line_until = line.map_or(f64::INFINITY, |l| l.1);
        hub.state.held_i = held_i;
        hub.state.held_parts = held_parts;
        hub.state.held_cf = held_cf;
        if moved {
            hub.state.u = u;
            hub.stats.moves += 1;
        }
        if settle {
            hub.state.settle_changed = true;
        }
        Ok((old_u, changed, keep))
    }

    /// What a rail move does at each pass of the rail loop (Rails point 3):
    /// wake the ICs whose power flipped (each counted in `flips`, by position
    /// in `rail_ics`: W1c point 1a's trigger) and hand the static solver the
    /// rail its re-solves stand on. With coalescing off the move also acts
    /// at once (`act_on_rail_at`); with it on the actions wait for the loop
    /// to settle (`act_owed`). Returns the partitions the flipped ICs stamp
    /// into.
    fn on_rail_move(&mut self, now: f64, old_u: f64, readers: &mut Vec<DeviceId>, flips: &mut hold::Flips, owed: &mut bool) -> Vec<usize> {
        let (rail, u) = {
            let hub = self.hub.as_ref().expect("a hub");
            (hub.node, hub.state.u)
        };
        // The ICs whose power gate the move flipped: they read again, and the
        // partitions they stamp into re-solve (their drivers and pulls stamp
        // only while powered).
        let mut flipped_parts = Vec::new();
        {
            let hub = self.hub.as_ref().unwrap();
            for (k, &pos) in hub.rail_ics.iter().enumerate() {
                let (d, ic) = &self.ics[pos as usize];
                let at = |uu: f64, node: usize| if node == rail { uu } else { self.voltages[node] };
                let before = digital::power::verdict(ic, at(old_u, ic.vcc.node), at(old_u, ic.gnd.node), self.power_hold(*d));
                let after = digital::power::verdict(ic, at(u, ic.vcc.node), at(u, ic.gnd.node), self.power_hold(*d));
                flips.note(k, before);
                if flips.note(k, after) {
                    readers.push(DeviceId(*d as u32));
                    flipped_parts.extend(&hub.ic_parts[k]);
                }
            }
        }
        let scan = self.rail_scan(now);
        if !self.coalescing() {
            self.act_on_rail_at(now, readers);
            let hub = self.hub.as_mut().unwrap();
            hub.state.u_act = u;
            hub.stats.acts += 1;
        } else {
            // A move past the budget, a path that left the aims' one by
            // more than it (`path_off`), or a power flip (a window edge reads
            // the rail exactly), makes the loop's moves owe their actions.
            // Written so that a NaN (a rail, a path) owes.
            if !flipped_parts.is_empty() || !((u - self.hub.as_ref().unwrap().state.u_act).abs() <= self.act_budget()) || self.path_off(now) {
                *owed = true;
            }
            if *owed {
                self.stand_on_rail();
            }
        }
        if scan {
            readers.extend(self.hub.as_ref().unwrap().scan_readers.iter().copied());
        }
        flipped_parts.sort_unstable();
        flipped_parts.dedup();
        flipped_parts
    }

    /// A rail scan (Rails point 3): once the rail has moved more than
    /// `RAIL_SCAN_V` from where the last scan read, the scan readers' reads
    /// are taken at the published values (before this pass's move is
    /// written), `u_scan` re-anchors on this pass's rail, and the caller
    /// hands the scan readers on. A per-pass decision in both modes, held
    /// passes included: its anchor is the rail of the first pass past the
    /// band, so a coalesced loop that scanned only at its settle anchored
    /// elsewhere and its next scan (for a reader nothing else wakes, the only
    /// read it gets) came at another time (cold 998 tpl 1: anchored on the
    /// settled rail 18 mV under the first pass's, a 74LS00 read 36 ms late
    /// and a resistor latched that never latches). Returns whether it scanned.
    fn rail_scan(&mut self, now: f64) -> bool {
        let scan = {
            let hub = self.hub.as_ref().expect("a hub");
            (hub.state.u - hub.state.u_scan).abs() > rails::RAIL_SCAN_V
        };
        if scan {
            // The load's own solve moves the rail off its open-circuit guess,
            // which was never published: reads there are no state a flip
            // could leave, so a scan at the load's instant takes none (R108).
            let first = !(now > self.start_time);
            let pre: Vec<(DeviceId, Vec<bool>)> = if first { Vec::new() } else { self.hub.as_ref().unwrap().scan_readers.iter().map(|&d| (d, self.reads_of(d.0 as usize))).collect() };
            let hub = self.hub.as_mut().unwrap();
            hub.state.u_scan = hub.state.u;
            hub.stats.scans += 1;
            hub.scan_pre = pre;
        }
        scan
    }

    /// A move's actions, from the rail they last ran on to the present
    /// `u` (Rails point 3): publish `u`, re-publish the static hub
    /// partitions (in the next static pass, queued here), re-aim the closed
    /// forms that read it, re-publish the stepped hub partitions and move the
    /// rail capacitors. The scan past `RAIL_SCAN_V` is the pass's own
    /// (`rail_scan`).
    fn act_on_rail_at(&mut self, now: f64, readers: &mut Vec<DeviceId>) {
        let (rail, u) = {
            let hub = self.hub.as_ref().expect("a hub");
            (hub.node, hub.state.u)
        };
        self.write_boundary(rail, u);
        self.static_solver.set_boundary(rail, u);
        self.static_solver.request_hub_republish();
        self.reaim_fixed_pair_caps(rail, now);
        if !self.kernels.is_empty() {
            self.reaim_rail_anchor(now);
        }
        let (cf, plain, stepped): (Vec<usize>, Vec<usize>, Vec<usize>) = {
            let hub = self.hub.as_ref().unwrap();
            (hub.cf_hubs.clone(), hub.reaim_cf.clone(), self.stepped.hub_partitions())
        };
        let mut cf: Vec<usize> = cf.into_iter().chain(plain).collect();
        self.closed_form.add_control_peers(&mut cf);
        let mut list: Vec<usize> = cf.iter().chain(&stepped).copied().collect();
        list.sort_unstable();
        self.begin_dynamic_writes_list(&list);
        self.closed_form.reaim_all(&cf, now, &self.live_params, &mut self.voltages, &mut self.currents, readers);
        self.stepped.republish_hubs(&self.live_params, &mut self.voltages, &mut self.currents);
        self.end_dynamic_writes();
    }

    /// Move coalescing: the next rail loop's moves act whatever the budget
    /// (an event that reads the rail exactly).
    pub(super) fn force_rail_act(&mut self) {
        if self.coalescing() {
            if let Some(hub) = self.hub.as_mut() {
                hub.force_act = true;
            }
        }
    }

    /// Whether this hub coalesces its moves (Rails point 3): a cell with no
    /// rail capacitor and no stepped partition, with `rail_act_eps` set. A
    /// bench supply's CC regime (its slides and holds at a power edge) and a
    /// rail capacitor (its current is `C du/dt` of the published rail) read
    /// every move. A stepped hub partition reads the rail as the boundary of
    /// its steps: a held rail changes its step sequence, and the flips of an
    /// oscillator in it land where the steps put them (the sweeps' 153/5:
    /// 78 flips became 75; 174/2: a reading after a flip 1.1 W0 off), an
    /// error the stepped controller's, not the budget's, and not bounded by
    /// it. Any stepped hub partition counts, parked or not (a `cc_switch`
    /// copy may come to carry the rail), so the answer is fixed per load.
    pub(super) fn coalescing(&self) -> bool {
        self.rail_act_eps >= 0.0
            && self.hub.as_ref().is_some_and(|h| h.psu().is_none() && h.c_rail == 0.0)
            && self.stepped.all_hub_partitions().next().is_none()
    }

    /// Move coalescing's budget.
    fn act_budget(&self) -> f64 {
        self.rail_act_eps
    }

    /// Move coalescing: whether the rail's path has left the one the closed
    /// forms were last aimed on together by more than the budget before the
    /// rail next acts (`act_until`, the clamp on its `Rail` event). A solve
    /// can turn the path with no move of its value: a 555 fired, its timing
    /// capacitor starts drawing and the cell's coupled path turns, the rail
    /// moving picovolts; held, the capacitor charged from the old path to
    /// the next action (R127's board 25: its pulse 7.3e-8 s late at any
    /// budget). A drain line followed without a coupled path (`CellDrive`)
    /// is the solve's own: another one always acts.
    fn path_off(&self, now: f64) -> bool {
        let state = &self.hub.as_ref().unwrap().state;
        match (&state.cell_path, &state.act_path) {
            (None, None) => state.cell != state.act_cell,
            (Some(a), Some(b)) => !(rails::path_gap(a, b, now, state.act_until) <= self.act_budget()),
            _ => true,
        }
    }

    /// Move coalescing: the loop's reads from here on stand on the exact
    /// rail (the rail node itself, the static re-solves' boundary, the
    /// closed forms and stepped partitions that read it); its actions follow
    /// once it settles (`act_owed`).
    fn stand_on_rail(&mut self) {
        let hub = self.hub.as_ref().unwrap();
        let (rail, u) = (hub.node, hub.state.u);
        self.write_boundary(rail, u);
        self.static_solver.set_boundary(rail, u);
    }

    /// Move coalescing (Rails point 3, "Rail moves"). While every move of a
    /// rail loop stays within the budget of the rail `u_act` the actions last
    /// ran on, with no power flip, regime change, `Rail` event or re-solve,
    /// nothing is written: every reader, re-solve and aim keeps standing on
    /// `u_act`, one rail within the budget of the settled one. Once the
    /// loop owes its actions (`owed`), its reads stand on the exact rail
    /// (`stand_on_rail`) and, when it settles, the actions run once, on the
    /// settled rail, followed at once by the static pass that re-publishes
    /// the hub partitions. With coalescing off every move acted.
    fn act_owed(&mut self, now: f64, drivers: &[Driver], readers: &mut Vec<DeviceId>, owed: bool) -> Result<(), String> {
        let coalescing = self.coalescing();
        let Some(hub) = self.hub.as_ref().filter(|_| coalescing) else { return Ok(()) };
        let (u, u_act) = (hub.state.u, hub.state.u_act);
        if u.to_bits() == u_act.to_bits() {
            return Ok(());
        }
        if !owed {
            debug_assert!((u - u_act).abs() <= self.act_budget(), "coalescing held a rail {u} more than its budget from the published {u_act}");
            return Ok(());
        }
        {
            let hub = self.hub.as_mut().unwrap();
            hub.state.u_act = u;
            hub.stats.acts += 1;
            hub.state.act_path = hub.state.cell_path.clone();
            hub.state.act_cell = hub.state.cell;
        }
        self.act_on_rail_at(now, readers);
        self.static_solver.set_inputs_bounded(false);
        self.static_solver.resolve_dirty_into(&[], now, drivers, readers)?;
        self.copy_in_static()
    }

    /// The rail's closed form changed with no move (a CC rail capacitor's
    /// segment re-aimed at new draws within one instant, or ended): the
    /// closed forms it drove are re-aimed under the new one, or under none,
    /// as on a move (Rails point 4).
    fn reaim_driven(&mut self, now: f64, readers: &mut Vec<DeviceId>) {
        let mut list: Vec<usize> = {
            let hub = self.hub.as_ref().unwrap();
            hub.cf_hubs.iter().chain(&hub.reaim_cf).copied().collect()
        };
        self.closed_form.add_control_peers(&mut list);
        list.sort_unstable();
        list.dedup();
        self.begin_dynamic_writes_list(&list);
        self.closed_form.reaim_all(&list, now, &self.live_params, &mut self.voltages, &mut self.currents, readers);
        self.end_dynamic_writes();
    }

    /// Before a crossing of a partition the CC rail capacitor's segment drives
    /// lands (Rails point 4): the segment holds the closed-form draws where
    /// they stood, so the rail it drives with trails the one a solve gives by
    /// the charge they have drifted since, up to `RAIL_DRIFT_V`. Landing
    /// first, the node is put `CROSS_NUDGE_V` past a threshold that rides the
    /// stale rail, and the solve the crossing then causes steps the threshold
    /// back across it: the same crossing again a moment later, and on a
    /// plain input a glitch. So when the owed step could move a threshold
    /// against its node by the nudge, the rail solves first and re-aims what
    /// it drives, rescheduling this crossing under the solved rail. Every
    /// threshold the compiler emits moves with the supply by a factor in
    /// [0, 1] (the affine forms `schedule_driven_crossing` lists), as does a
    /// hub node, so a smaller step keeps the landed node past it. Returns
    /// whether the crossing was rescheduled.
    pub(super) fn solve_rail_before_crossing(&mut self, p: usize, now: f64, readers: &mut Vec<DeviceId>) -> Result<bool, String> {
        if self.exact.is_some() || !self.closed_form.is_driven(p) {
            return Ok(false);
        }
        let Some((owed, _, _)) = self.owed_rail_step(now) else { return Ok(false) };
        if owed.abs() < closed_form::CROSS_NUDGE_V {
            return Ok(false);
        }
        let before = self.closed_form.version_of(p);
        let due = self.closed_form.due_crossing(p, now);
        self.hub.as_mut().unwrap().dirty = true;
        let drivers = Rc::clone(&self.driver_snapshot);
        self.rail_loop(now, &drivers, readers)?;
        if self.closed_form.version_of(p) == before {
            return Ok(false);
        }
        // The node reached its threshold at this instant on the old aim, and
        // the solve moved it by no more than the rail step's share: unless
        // that put it back short of the threshold, the root is `now`, which
        // the new aim's schedule cannot accept, and it lands here instead.
        let u = self.hub.as_ref().unwrap().state.u;
        let landed = due.is_some_and(|due| self.closed_form.keep_due_crossing(p, due, u, now));
        Ok(!landed)
    }

    /// The step a rail solve at `now` owes the CC rail capacitor's segment
    /// (Rails point 4), and its two parts: the solve takes the drifted charge
    /// off the capacitors, and the rail's esr offset `beta` moves with `A0`,
    /// which then holds the draws' `b vc` where they stand rather than
    /// frozen. `None` outside a segment, and for a coupled one (ruling R15
    /// (a)), which holds nothing frozen and so owes no step.
    pub(super) fn owed_rail_step(&self, now: f64) -> Option<(f64, f64, f64)> {
        let hub = self.hub.as_ref()?;
        let seg = hub.state.cap_seg.as_ref().filter(|s| s.modes.is_none())?;
        let (_, _, terms, parts) = self.partition_totals(now);
        let b_dvc: f64 = terms.iter().map(|t| t.b_at(hub.state.u) * t.vc).sum::<f64>() - seg.cf_frozen;
        let (drift, esr) = (seg.alpha * self.cf_drift_charge(now, &parts), seg.alpha * hub.esr_eff * b_dvc);
        Some((drift + esr, drift, esr))
    }

    /// Completes a scan once the move is published: each queued reader whose
    /// reads changed counts once in stat 20.
    fn finish_scan(&mut self) {
        let Some(hub) = self.hub.as_mut() else { return };
        if hub.scan_pre.is_empty() {
            return;
        }
        let pre = std::mem::take(&mut hub.scan_pre);
        let mut flips = 0;
        for (d, before) in pre {
            let after = self.reads_of(d.0 as usize);
            if !before.is_empty() && !after.is_empty() && before != after {
                flips += 1;
            }
        }
        self.hub.as_mut().unwrap().stats.flips += flips;
    }

    /// IC `device`'s logic-pin reads at the published voltages, empty while
    /// unpowered. A Schmitt pin reads its definite side, or 0 in its band.
    fn reads_of(&self, device: usize) -> Vec<bool> {
        let Some(&pos) = self.ic_position.get(device).filter(|&&p| p != u32::MAX) else { return Vec::new() };
        let ic = &self.ics[pos as usize].1;
        let v = &self.voltages;
        let power = digital::power::ic_power_held(ic, v[ic.vcc.node], v[ic.gnd.node], self.power_hold(device));
        if !power.powered || digital::is_ne555(ic.kind) {
            return Vec::new();
        }
        let mut out = Vec::with_capacity(ic.logic.len());
        match power.schmitt {
            None => digital::levels::read_plain_into(ic, &power, v, self.derived_now, &mut out),
            Some(_) => {
                // A counter's pair belongs to its clock alone (CD4017C): its other pins read plainly.
                let plain = digital::power::IcPower { schmitt: None, ..power };
                for pin in &ic.logic {
                    let mut state = false;
                    let p = if digital::levels::reads_through_schmitt(ic, pin) { &power } else { &plain };
                    out.push(digital::levels::read(ic, p, pin, v[pin.node], self.derived_now, &mut state));
                }
            }
        }
        out
    }

    /// Writes a boundary node's value into the published array, logged.
    pub(super) fn write_boundary(&mut self, node: usize, value: f64) {
        if self.voltages[node].to_bits() != value.to_bits() {
            if self.window {
                self.v_log.push((node as u32, self.voltages[node].to_bits()));
            }
            self.voltages[node] = value;
            // W2b: the held devices reading it refold.
            if let Some(st) = self.charge.as_mut() {
                st.note_node(node);
            }
        }
        fold_bound(&mut self.v_hint, value);
    }

    /// N13 item 1: the rail's anchor for a charged direct kernel follows
    /// the rail as a rail capacitor's `dV` does
    /// ([`FixedPairCapacitor::reaim`]'s rule: several moves inside one
    /// instant are one, from the last earlier instant).
    #[inline(never)]
    fn reaim_rail_anchor(&mut self, now: f64) {
        let Some(hub) = self.hub.as_mut() else { return };
        let (t0, u, prev) = hub.state.rail_anchor;
        let to = hub.state.u;
        if to.to_bits() == u.to_bits() {
            return;
        }
        hub.state.rail_anchor = (now, to, if now > t0 { (t0, u) } else { prev });
    }

    /// N13 item 1: the rate the rail moves at `now` for a charged direct
    /// kernel on a cell, as [`Self::cell_cap_rate`] reads it for a rail
    /// capacitor: the coupled path's slope, where the rail moves between
    /// solves unmodelled its end-of-step slope (R165, N15) or, where that is
    /// not read, the last move's rate, else 0. N14 item 1: on a bench
    /// supply's rail in CC (a capacitor kernel there is a rail capacitor),
    /// the rail capacitors' charge rate in the segment, `dq/dt`, which
    /// `publish_fixed_pair_capacitors` gives its twin (`C dq/dt`, esr 0);
    /// in CV the rail holds between solves, 0.
    #[cold]
    #[inline(never)]
    pub(super) fn kernel_rail_rate(&self, now: f64) -> f64 {
        if let Some(seg) = self.hub.as_ref().and_then(|h| h.state.cap_seg.as_ref()) {
            return seg.charge_slope_at(now);
        }
        let Some(hub) = self.hub.as_ref().filter(|h| matches!(h.kind, HubKind::Battery(_))) else { return 0.0 };
        if let Some(path) = hub.state.cell_path.as_ref() {
            return path.slope_at(now);
        }
        if !self.rail_unmodelled() {
            return 0.0;
        }
        // R165 (N15): the rail's end-of-step slope, as a rail capacitor's.
        if let Some(slope) = self.rail_slope() {
            return slope;
        }
        let (t0, u, prev) = hub.state.rail_anchor;
        if t0 == now && t0 > prev.0 {
            return (u - prev.1) / (t0 - prev.0);
        }
        0.0
    }

    /// Re-aims every rule-2a capacitor with a pin on `node` at `now` (Rails
    /// point 7): `vc` continuous, the new `dV` its target.
    fn reaim_fixed_pair_caps(&mut self, node: usize, now: f64) {
        for k in 0..self.node_caps.get(node).map_or(0, |v| v.len()) {
            let idx = self.node_caps[node][k] as usize;
            let (a, b) = self.fixed_pair_capacitors[idx].nodes;
            let d_v = self.voltages[a] - self.voltages[b];
            let slope = self.pair_slope(a, b);
            self.fixed_pair_capacitors[idx].reaim(now, d_v, slope);
        }
    }

    /// RAMP6 (R178): the rate `V(a) - V(b)` moves at under the running
    /// resolved ramps, 0 where none moves either (a sine never reaches a
    /// rule-2a capacitor: `partition::build` declines it).
    fn pair_slope(&self, a: usize, b: usize) -> f64 {
        if !self.wave.any_ramping() {
            return 0.0;
        }
        let rate = |n: usize| self.wave.node_ramp_span(n).map_or(0.0, |(s, _, _)| s);
        rate(a) - rate(b)
    }

    /// The rail loop (Rails point 3), at the end of every publishing call:
    /// drain the contributions, solve the rail, publish a move, re-solve
    /// every nonlinear hub partition past its band, and again, until none is,
    /// at most `RAIL_LOOP_MAX` passes. Schedules the next rail event after a
    /// solve.
    pub(super) fn rail_loop(&mut self, now: f64, drivers: &[Driver], readers: &mut Vec<DeviceId>) -> Result<(), String> {
        // A host's edit is this instant's only (ruling R89 (a)).
        let result = self.rail_loop_passes(now, drivers, readers);
        self.host_edit = false;
        if result.is_ok() {
            self.latch_slide_warnings(now);
            if self.hub.as_ref().is_some_and(|h| !h.caps.is_empty() || !h.direct_kernels.is_empty()) {
                self.note_rail_slope(now, drivers);
            }
        }
        result
    }

    /// R165 (N15): on a cell whose rail nothing models between its solves,
    /// with a rail capacitor or a charged direct kernel reading its rate,
    /// the rail's end-of-step slope at the solve just made
    /// ([`Self::rail_end_slope`]), held until the next. N18 item 2: owed
    /// here, computed at its first read ([`Self::rail_slope`]).
    /// Whether a charged (dynamic) kernel is a direct device of `hub`'s rail.
    fn dyn_direct_kernels(&self, hub: &Hub) -> bool {
        hub.direct_kernels.iter().any(|&d| crate::devices::kernel::is_dynamic_kind(self.device_kinds[d as usize]))
    }

    #[cold]
    #[inline(never)]
    fn note_rail_slope(&mut self, now: f64, drivers: &[Driver]) {
        let reads = {
            let hub = self.hub.as_ref().unwrap();
            matches!(hub.kind, HubKind::Battery(_)) && (!hub.caps.is_empty() || hub.direct_kernels.iter().any(|&d| crate::devices::kernel::is_dynamic_kind(self.device_kinds[d as usize])))
        };
        let slope = if reads && self.rail_unmodelled() {
            // A debug build computes it here too, from the rail loop's own
            // driver table, and the first read must agree bit for bit: the
            // proof, on every test board, that nothing the slope reads moved
            // in between.
            // The census (`RAIL_SLOPE_READS`) counts the reads, not this.
            let check = if cfg!(debug_assertions) {
                #[cfg(test)]
                let census = RAIL_SLOPE_READS.with(|c| c.get());
                let check = self.rail_end_slope(now, drivers);
                #[cfg(test)]
                RAIL_SLOPE_READS.with(|c| c.set(census));
                Some(check)
            } else {
                None
            };
            let cache = std::cell::Cell::new(None);
            // N20 item 2: a test's eager twin (`RAIL_SLOPE_EAGER`) fills the
            // cache here, as N17 computed it, for a lazy run to match.
            #[cfg(test)]
            if RAIL_SLOPE_EAGER.with(|c| c.get()) {
                let census = RAIL_SLOPE_READS.with(|c| c.get());
                cache.set(Some(self.rail_end_slope(now, drivers)));
                RAIL_SLOPE_READS.with(|c| c.set(census));
            }
            rails::RailSlope::Owed { at: now, cache, check }
        } else {
            rails::RailSlope::Unread
        };
        self.hub.as_mut().unwrap().state.rail_slope = slope;
    }

    /// The rail slope the last rail loop left ([`Self::note_rail_slope`]):
    /// `None` where it is not read or falls back to the chord. Computed at
    /// the first read after that rail loop, from the state it left (the
    /// driver table is `driver_snapshot`, the table the readout reads) at
    /// its instant, then kept with the mark.
    pub(super) fn rail_slope(&self) -> Option<f64> {
        let hub = self.hub.as_ref()?;
        let rails::RailSlope::Owed { at, cache, check } = &hub.state.rail_slope else { return None };
        if let Some(slope) = cache.get() {
            return slope;
        }
        let slope = self.rail_end_slope(*at, &self.driver_snapshot);
        if let Some(check) = check {
            let same = check.map(f64::to_bits) == slope.map(f64::to_bits);
            // N20 item 2: a test with the seals off counts the stale reads
            // instead (`RAIL_SLOPE_NO_SEAL`).
            #[cfg(test)]
            let same = same || {
                RAIL_SLOPE_STALE.with(|c| c.set(c.get() + 1));
                RAIL_SLOPE_NO_SEAL.with(|c| c.get())
            };
            debug_assert!(
                same,
                "the rail slope read at {at} ({slope:?}) is not the one its rail loop left ({check:?}): something it reads moved in between"
            );
        }
        #[cfg(test)]
        if slope.is_some() {
            rail_slope_count(0);
        }
        cache.set(Some(slope));
        slope
    }

    /// N20 item 2 (N18V finding 2): computes the slope the last rail loop
    /// left owed, if no reader has, before a write to what it reads that
    /// runs after that rail loop and before the publish reads it (EDGE2's
    /// replan of a watching hub partition's trial, a gate chase's hold on
    /// the rail's ICs): the slope is then the one the rail loop left, as N17
    /// computed it there, not one read off the state those writes leave.
    /// Each runs at a crossing or a chase, not at every rail loop.
    #[cold]
    #[inline(never)]
    pub(super) fn seal_rail_slope(&self) {
        #[cfg(test)]
        if RAIL_SLOPE_NO_SEAL.with(|c| c.get()) {
            return;
        }
        #[cfg(test)]
        let census = RAIL_SLOPE_READS.with(|c| c.get());
        let _ = self.rail_slope();
        #[cfg(test)]
        RAIL_SLOPE_READS.with(|c| c.set(census));
    }

    /// R165 (N15): the cell's rail slope `du/dt` at the end of the stepped
    /// hub partitions' last commits, where nothing models the rail between
    /// its solves. The rail is algebraic (Rails point 2), `u = (E - r A0) /
    /// (1 + r G)`: with each partition's draw moving at `dI/dt` at a held
    /// rail and its instantaneous slope `dI/du` (its capacitors' charges
    /// held, not their step's companions: `SteppedSolver::hub_draw_rate`),
    /// `du/dt = (dE/dt - r sum dI/dt) / (1 + r G)`, the drain's line as a
    /// cell's coupled path takes it (`rails::CellDrive`). Not the chord of
    /// the rail's last move: that is the mean over the hub's last step, late
    /// by about half of it on a curving rail and the whole of a load step's
    /// jump over that step at the step (N13V). `None` where the slope is not
    /// read so (a closed-form hub partition on the rail, a partition
    /// `hub_draw_rate` does not read): the last move's rate stands in.
    fn rail_end_slope(&self, now: f64, drivers: &[Driver]) -> Option<f64> {
        let hub = self.hub.as_ref()?;
        let HubKind::Battery(m) = &hub.kind else { return None };
        if hub.state.cell.is_some() {
            #[cfg(test)]
            rail_slope_count(1);
            return None;
        }
        let (a_p, g_p, terms, _) = self.partition_totals(now);
        if !terms.is_empty() {
            #[cfg(test)]
            rail_slope_count(2);
            return None;
        }
        let u = hub.state.u;
        let soc = hub.state.battery.soc;
        let r = m.resistance(soc);
        let (i_d, g_d) = self.direct_at(u);
        let (mut rate, mut g) = (0.0, g_p + g_d);
        for p in self.stepped.hub_partitions() {
            let c = &hub.contrib[p];
            if !c.active {
                continue;
            }
            let Some((di, gi)) = self.stepped.hub_draw_rate(p, u, drivers, &self.live_params, &self.voltages) else {
                #[cfg(test)]
                rail_slope_count(3);
                return None;
            };
            rate += di;
            g += gi - c.g;
        }
        let draw = a_p + g_p * u + i_d;
        let de_dt = if draw > 0.0 && soc > 0.0 {
            let (de, dr) = rails::soc_slopes(m, soc);
            (de - dr * draw) * (-draw / m.capacity_coulombs())
        } else {
            0.0
        };
        let slope = (de_dt - r * rate) / (1.0 + r * g);
        // Every slope is kept: a non-finite one reaches a rail capacitor's
        // published current and fails the call (`check_finite`).
        #[cfg(test)]
        let slope = RAIL_SLOPE_POISON.with(|c| c.get()).unwrap_or(slope);
        Some(slope)
    }

    fn rail_loop_passes(&mut self, now: f64, drivers: &[Driver], readers: &mut Vec<DeviceId>) -> Result<(), String> {
        if self.exact.is_some() {
            return self.exact_after_publish(now, drivers, readers);
        }
        if self.hub.is_none() {
            self.drain_contributions();
            return Ok(());
        }
        let passes = self.rail_passes(now, drivers, readers, Vec::new());
        self.hub.as_mut().unwrap().chase_end = false;
        let passes = passes?;
        // Ruling R74: passes that settle a PSU in CV past its limit with a
        // free rail IC's power edge under the setpoint are no operating point
        // (no current-limited supply holds one): the rail's curve keeps a
        // chip whose drivers sit in a hub partition linearised at powered
        // under its own window, so the entry's walk found no root at or
        // below the setpoint there (cold 471 tpl 2 and 673 tpl 0: a 74LS00
        // sourcing into a node below ground, CV at 190 and 76 mA on 55 and
        // 23.5 mA PSUs). The CC point lies under the highest such edge,
        // where those chips are off: a landing there, which the hold
        // procedure takes (`hold_on_rail`'s landing rule). Only such a
        // settled state triggers it; a pass that leaves CV past the limit on
        // the way to a settled one does not. A general fix of the linearised
        // curve (the hub partitions re-solved under trial rails, as exact
        // mode's search does) is a later item.
        if let hold::Passes::Settled(_) = passes {
            if let Some((edge, ics)) = self.r74_landing(now, drivers)? {
                self.landing_hold = true;
                return self.hold_on_rail(now, drivers, readers, &ics, format!("{} at {edge}", rails::EDGE_LANDING));
            }
        }
        match passes {
            // Ruling R51 (b): a held chip is retried once per host step, as
            // classic's H8 retries it at its next, at the first event
            // re-solve (a pass that solved) or else at the horizon clamp; at
            // any other re-solve only one whose supply passed its release
            // level.
            hold::Passes::Settled(solved) if solved || self.at_clamp => {
                self.keep_sliding(now, drivers, readers)?;
                self.retry_on_rail(now, drivers, readers)
            }
            hold::Passes::Settled(_) => Ok(()),
            // W1c point 1a: rail ICs whose own draw flips their power each
            // pass (or each rail Newton iterate) are probed, and held off if
            // they starve themselves.
            hold::Passes::Alternating(a, err) => self.hold_on_rail(now, drivers, readers, &a, err),
        }
    }

    /// The rail loop's passes, with the partitions `seed` re-solved on the
    /// first (a power hold changed their stamps). Counts each rail IC's
    /// verdict flips and ends with the ones that alternated when the passes
    /// cannot settle: at the pass cap, at the 2-cycle test below with a flip
    /// on both passes, or at a rail Newton whose iterates flip them.
    pub(super) fn rail_passes(&mut self, now: f64, drivers: &[Driver], readers: &mut Vec<DeviceId>, seed: Vec<usize>) -> Result<hold::Passes, String> {
        let mut flips = hold::Flips::new(self.hub.as_ref().unwrap().rail_ics.len());
        // Whether this pass flipped a rail IC's verdict (and, below, the one
        // before it).
        let mut flipped_now = false;
        let mut seed = Some(seed).filter(|s| !s.is_empty());
        if seed.is_some() {
            self.hub.as_mut().unwrap().dirty = true;
        }
        let mut solved = false;
        // Set by a CC exit with a rail capacitor: the passes after it tie the
        // capacitors again at the draws the exit's re-solves settle to.
        let mut tie = false;
        // The rail after each pass's solve, and whether the re-solves have
        // stopped taking the static cache (below).
        let mut seen: Vec<f64> = Vec::new();
        let mut fresh = false;
        // Move coalescing: a power flip or a regime change in this call reads
        // the rail exactly, so its moves act whatever the budget.
        let mut owed = std::mem::take(&mut self.hub.as_mut().unwrap().force_act);
        for _pass in 0..rails::RAIL_LOOP_MAX {
            self.drain_contributions();
            if !self.hub.as_ref().unwrap().dirty {
                if solved {
                    self.act_owed(now, drivers, readers, owed)?;
                    self.finish_scan();
                    self.schedule_rail_event(now);
                }
                return Ok(hold::Passes::Settled(solved));
            }
            {
                // An event other than `Rail` changed what the rail sees.
                let hub = self.hub.as_mut().unwrap();
                hub.dirty = false;
                if std::mem::take(&mut hub.chase_end) {
                    hub.state.gate_flips = 0;
                }
            }
            if tie && self.hub.as_ref().unwrap().state.reg == Regime::Cv {
                self.tie_exit(now, None);
            }
            let (seg_before, cell_before) = {
                let state = &self.hub.as_ref().unwrap().state;
                (state.cap_seg.clone().or_else(|| state.cell_path.clone()), state.cell)
            };
            let (old_u, regime_changed, keep) = match self.solve_rail(now) {
                Ok(solved) => solved,
                Err(err) => {
                    let a = self.newton_alternating();
                    if a.is_empty() {
                        return Err(err);
                    }
                    self.act_owed(now, drivers, readers, true)?;
                    return Ok(hold::Passes::Alternating(a, err));
                }
            };
            // A regime change: a stepped hub partition short of `now` is
            // brought to it on the rail it was on, before the re-solves below
            // (and a demotion) would bring it there on the rail the solve just
            // moved to. Leaving CC, that is the CC rail its pending step was
            // solved on; entering CC (ruling R66 (1)), the rail before the
            // solve, which the published rail still holds until the move is
            // published (`on_rail_move`), as a boundary (W1b rule 6).
            // Each partition the entry's catch-up brought to `now` restarts
            // there below, as the exit's all do: its pending trial is spent
            // (a `Step` event for it would commit nothing) and the rail it
            // steps against has jumped.
            let mut entered: Vec<usize> = Vec::new();
            // Every partition either catch-up brought to `now`: an early
            // return below restarts them first.
            let mut caught: Vec<usize> = Vec::new();
            let mut replan: Vec<usize> = Vec::new();
            if regime_changed {
                let ids = self.stepped.hub_partitions();
                if !ids.is_empty() {
                    let pre = Rc::clone(&self.driver_snapshot);
                    if self.hub.as_ref().unwrap().state.reg == Regime::Cv {
                        caught = self.stepped.catch_up_on_cc_rail(&ids, now, &pre, &self.live_params, &self.voltages)?;
                    } else {
                        debug_assert_eq!(self.voltages[self.hub.as_ref().unwrap().node].to_bits(), old_u.to_bits(), "the entry's catch-up reads the rail before the solve");
                        // A partition already at `now` plans its trial again
                        // on the CC rail below (`SteppedSolver::replan`, ruling
                        // R68), with a rail capacitor or without (MAGCC): its
                        // trial was planned on the setpoint, and a linear one,
                        // past no band, committed it in CC (two 1 uF in series
                        // off the rail took 2.5 V each over a cold load's
                        // first step, the rail 4.97 V against 0.004 V).
                        replan = ids.iter().copied().filter(|&p| self.stepped.committed(p).is_some_and(|(t, _)| t == now)).collect();
                        entered = ids.into_iter().filter(|&p| self.stepped.committed(p).is_some_and(|(t, _)| t < now)).collect();
                        self.stepped.catch_up(&entered, now, &pre, &self.live_params, &self.voltages)?;
                        caught.clone_from(&entered);
                    }
                }
            }
            // The rail moved at an event that changed what it sees (a source
            // edge, a commit of drivers), with no regime change: a stepped
            // hub partition short of `now` is brought to it on the CC rail
            // its pending trial was planned on, as at an exit, and restarts
            // there below. Stepped across its gap on the moved
            // rail by the re-solve that follows, or by the horizon clamp
            // that cuts its trial, it met this instant's draws all through
            // the gap. Defect D: a second load put on as another left, a 10
            // uF settled at 3.5 V on the CC rail stepped its 3 ms gap at the
            // passes' 1.05 V between the two edges (1.17 V, 647 W0); one
            // load put on, in both modes, its 1.9 ms gap at the new
            // rail at the host's next stop (1.46 V, 566 W0). A partition's
            // own step, a `Rail` event and the clamp move the rail as the
            // draws drift, which each step's coupling bound covers
            // (`stepped::coupling_ratio`), and each re-aimed partition keeps
            // its step (FXEFv); this move is a step of the rail.
            let mut jumped: Vec<usize> = Vec::new();
            if !regime_changed && self.rail_jump && self.hub.as_ref().unwrap().state.reg == Regime::Cc && self.hub.as_ref().unwrap().state.u.to_bits() != old_u.to_bits() {
                let ids = self.stepped.hub_partitions();
                if !ids.is_empty() {
                    let pre = Rc::clone(&self.driver_snapshot);
                    jumped = self.stepped.catch_up_on_cc_rail(&ids, now, &pre, &self.live_params, &self.voltages)?;
                    caught.extend_from_slice(&jumped);
                }
            }
            // On rail capacitors a host's edit does not step the rail: it moves
            // its segment (the draws it charges at changed), and a hub
            // partition already at `now` plans its trial again on the new one,
            // as at an entry (`SteppedSolver::replan`, ruling R68). Ruling R89
            // (a), cold 2575 tpl 2: a switch opened at a host stop freed a CC
            // rail from a source at -2.776 V, and the trials planned there
            // before the edit, on the rail the source held, survived it; the
            // host's next stop clamped the rail 0.22 ms up the capacitor with
            // its 555's power judged at the old rail, never on, to 749.6 V.
            // So does a pass whose rail switched an IC: the trials it planned
            // read the draws from before the switch.
            let switched = flipped_now && !regime_changed;
            if !regime_changed && (self.host_edit || switched) && self.hub.as_ref().is_some_and(|h| h.state.reg == Regime::Cc && h.c_rail > 0.0 && h.state.cap_seg != seg_before) {
                replan.extend(self.stepped.hub_partitions().into_iter().filter(|&p| !jumped.contains(&p) && self.stepped.committed(p).is_some_and(|(t, _)| t == now)));
            }
            self.sync_hub_cache_band();
            self.sync_rail_drive();
            self.reset_cf_drift(now);
            solved = true;
            let u = self.hub.as_ref().unwrap().state.u;
            let moved = u.to_bits() != old_u.to_bits();
            #[cfg(test)]
            super::stepped::e2log(|| format!("RAIL now {now:.9} {old_u:.9} -> {u:.9}"));
            // A rail back where an earlier pass than the last put it is a
            // cycle of cache replays: two entries on either side of a band
            // edge (a driver's R_out kink, `curvature::Bound::eval`), each
            // first-order correction placing the rail just inside the
            // other's band, alternate without end (INV2, SAP-1 on a battery
            // at 4.8 V). From then on a static hub partition past its band
            // takes only a solve at this very rail, as at a CC exit, and the
            // loop settles as a Newton iteration does. A closed-form segment
            // past its band already builds at the very rail (its key holds
            // the rail's bits), and a stepped partition solves afresh.
            if !fresh && seen.len() >= 2 && seen[..seen.len() - 1].iter().any(|&v| (v - u).abs() <= rails::RAIL_MOVE_EPS) {
                fresh = true;
            }
            let two_back = seen.len() >= 2 && seen[seen.len() - 2].to_bits() == u.to_bits();
            seen.push(u);
            let flipped_before = std::mem::replace(&mut flipped_now, false);
            if moved {
                self.note_cc_rail_move(now, old_u, u);
            }
            let mut flipped = if moved {
                let before = flips.total();
                let flipped = self.on_rail_move(now, old_u, readers, &mut flips, &mut owed);
                flipped_now = flips.total() > before;
                flipped
            } else {
                // The segment changed with no move of `u`: re-aimed at new
                // draws within one instant, or ended by a CC exit within
                // RAIL_MOVE_EPS of the setpoint. What it drives is aimed again
                // under the new one, or under none, as a move would; so is a
                // cell's drive that changed (its slopes, its drain).
                let state = &self.hub.as_ref().unwrap().state;
                if state.cap_seg.clone().or_else(|| state.cell_path.clone()) != seg_before || state.cell != cell_before {
                    self.reaim_driven(now, readers);
                    // What the path drives now stands on it.
                    if self.coalescing() {
                        let state = &mut self.hub.as_mut().unwrap().state;
                        state.act_path = state.cell_path.clone();
                        state.act_cell = state.cell;
                    }
                }
                Vec::new()
            };
            if let Some(seed) = seed.take() {
                flipped.extend(seed);
            }
            // A rail IC whose own power flip steps the rail back across its
            // window's edge has no consistent state at this instant: the
            // passes alternate, the rail back where it was two passes before
            // with a flip on each (W1c point 1a; F1r14's slow inrush, its
            // supply current through the rail capacitors' esr, 17 nV against
            // an edge landed two reached-widths past, is one).
            #[cfg(test)]
            let forced = !entered.is_empty() && alternation_hook::take();
            #[cfg(not(test))]
            let forced = false;
            if (moved && two_back && flipped_now && flipped_before) || forced {
                let ks: Vec<usize> = if forced { (0..self.hub.as_ref().unwrap().rail_ics.len()).collect() } else { flips.alternating() };
                let a = self.rail_ic_devices(&ks);
                if !a.is_empty() {
                    // Not past the re-solves below: a partition left at `now`
                    // with its spent trial's `Step` event still current
                    // would commit an empty trial there.
                    if !caught.is_empty() {
                        self.restart_stepped(now, drivers, readers, &caught)?;
                    }
                    #[cfg(test)]
                    if forced {
                        alternation_hook::record(entered.iter().map(|&p| self.stepped.debug_has_pend(p)).collect());
                    }
                    self.act_owed(now, drivers, readers, true)?;
                    return Ok(hold::Passes::Alternating(a, rails::loop_unsettled()));
                }
            }
            let cc_exit = regime_changed && self.hub.as_ref().unwrap().state.reg == Regime::Cv;
            // A regime change reads the rail exactly.
            if regime_changed && !owed && self.coalescing() {
                owed = true;
                self.stand_on_rail();
            }
            if regime_changed {
                self.on_regime_change(now, keep);
                // An exit that kept the charge has nothing to tie again.
                if cc_exit {
                    tie = keep.is_none();
                }
            }
            let (promoted, demoted) = self.sync_cc_kinds(now, drivers)?;
            let rule = self.hub.as_ref().unwrap().resolve_band();
            let mut past_static = Vec::new();
            self.static_solver.hubs_past_band(u, rule, &mut past_static);
            let cc_bare = self.hub.as_ref().is_some_and(|h| h.state.reg == Regime::Cc && h.c_rail == 0.0);
            let mut past_stepped = self.stepped.hubs_past_band(u, rule, cc_bare);
            // On a CC rail with no capacitor (the 1 uV band) a stepped hub
            // partition past its band only because the rail moved is re-aimed,
            // not restarted: it keeps the step its controller chose
            // (`SteppedSolver::reaim`). The CC exit's re-solve and a power
            // flip's are discontinuities and restart.
            // BATRAIL: so is one on a cell it steps against (`cell_norton`):
            // its step integrates the rail's move, which is no event for it.
            let on_cell = self.hub.as_ref().is_some_and(|h| h.cell_norton(self.dyn_direct_kernels(h)).is_some());
            let reaim: Vec<usize> = if !cc_exit && (on_cell || matches!(rule, rails::BandRule::Flat(_))) { past_stepped.clone() } else { Vec::new() };
            let mut flipped_cf = Vec::new();
            self.closed_form.hubs_past_band(u, rule, &mut flipped_cf);
            if cc_exit {
                // Leaving CC, every hub partition solves again at the setpoint
                // rather than carry a first-order correction from wherever it
                // last solved, maybe volts away on the CC rail (Rails point 5,
                // F1 finding D). A static hub partition's cache answers only
                // with a solve at the setpoint itself: a hit within the band
                // is that first-order correction again, and since the
                // ramp's narrow bands store entries close below the
                // setpoint, cache on and cache off would part by its error.
                self.static_solver.set_hub_cache_rule(rails::BandRule::Flat(0.0));
                self.static_solver.hub_partitions(&mut past_static);
                past_stepped.extend(self.stepped.hub_partitions());
                flipped_cf.extend(self.hub.as_ref().unwrap().cf_hubs.iter().copied());
            }
            // A switched partition starts afresh in its new kind.
            past_stepped.extend(&promoted);
            past_stepped.extend(&entered);
            // The rail stepped at `now`: what was brought to it restarts
            // there, as at an entry.
            past_stepped.extend(&jumped);
            flipped_cf.extend(&demoted);
            let flipped_p: Vec<usize> = flipped.iter().chain(&promoted).chain(&entered).chain(&jumped).copied().collect();
            for p in flipped {
                match self.partition_kinds[p] {
                    PartitionKind::Static => past_static.push(PartitionId(p as u32)),
                    PartitionKind::Stepped => past_stepped.push(p),
                    PartitionKind::ClosedForm => flipped_cf.push(p),
                }
            }
            past_static.sort_unstable();
            past_static.dedup();
            past_stepped.sort_unstable();
            past_stepped.dedup();
            flipped_cf.sort_unstable();
            flipped_cf.dedup();
            let own = flipped_cf.len();
            self.closed_form.add_control_peers(&mut flipped_cf);
            // Move coalescing: a re-solve stands on the exact rail (one at
            // the held rail could stay past a band narrower than the budget,
            // and the loop would not settle), so the loop now owes its
            // actions.
            if !owed && self.coalescing() && !(past_static.is_empty() && past_stepped.is_empty() && flipped_cf.is_empty() && replan.is_empty()) {
                owed = true;
                self.stand_on_rail();
            }
            if !flipped_cf.is_empty() {
                self.begin_dynamic_writes_list(&flipped_cf);
                self.closed_form.resolve_dirty_into(&flipped_cf, own, now, drivers, &self.live_params, &mut self.voltages, &mut self.currents, readers)?;
                self.end_dynamic_writes();
            }
            if fresh {
                self.static_solver.set_hub_cache_rule(rails::BandRule::Flat(0.0));
            }
            if moved || !past_static.is_empty() {
                self.static_solver.set_inputs_bounded(false);
                self.static_solver.resolve_dirty_into(&past_static, now, drivers, readers)?;
                self.copy_in_static()?;
            }
            if cc_exit || fresh {
                self.sync_hub_cache_band();
            }
            if !past_stepped.is_empty() {
                self.begin_dynamic_writes_list(&past_stepped);
                let pre = Rc::clone(&self.driver_snapshot);
                self.sync_stepped_cc(now);
                self.stepped.reaim = reaim.into_iter().filter(|p| !flipped_p.contains(p)).collect();
                // A CC exit's overshoot within the CC phase's rounding
                // (`EXIT_OVER_REL`, ruling R116 (2)) is the cut's: the loops
                // of esr-free capacitors through the rail are tied at the
                // setpoint. Past it the overshoot is the CC phase's own, which
                // CV pulls back (`exit_relaxing`), and at a step of the draws
                // (`rail_jump`) the charges are the circuit's.
                self.stepped.exit_tie = match self.hub.as_ref().unwrap().psu() {
                    Some((v, _)) if cc_exit && !self.rail_jump => Some(EXIT_OVER_REL * v.abs().max(1.0)),
                    _ => None,
                };
                #[cfg(test)]
                if cc_exit {
                    super::stepped::tie_hook::exit(self.rail_jump, self.stepped.exit_tie.is_some());
                }
                let stepped = self.stepped.resolve_dirty(&past_stepped, now, &pre, drivers, &self.live_params, &mut self.voltages, &mut self.currents);
                self.stepped.exit_tie = None;
                self.stepped.cc = None;
                self.stepped.reaim.clear();
                readers.extend(stepped?);
                self.end_dynamic_writes();
                // Left with the stepped solver, a chip it held off here was
                // still free in the owner's table, whose release watch never
                // saw it.
                self.take_stepped_holds()?;
            }
            replan.retain(|p| !past_stepped.contains(p));
            if !replan.is_empty() {
                self.begin_dynamic_writes_list(&replan);
                let pre = Rc::clone(&self.driver_snapshot);
                if switched {
                    replan.iter().for_each(|&p| self.stepped.restore_plan_start(p));
                }
                self.sync_stepped_cc(now);
                let planned = self.stepped.replan(&replan, now, &pre, drivers, &self.live_params, &mut self.voltages, &mut self.currents, readers);
                self.stepped.cc = None;
                planned?;
                self.end_dynamic_writes();
                self.take_stepped_holds()?;
            }
            if past_static.is_empty() && past_stepped.is_empty() && flipped_cf.is_empty() {
                self.drain_contributions();
                // A move alone changes no contribution: the rail is solved.
                self.hub.as_mut().unwrap().dirty = false;
                self.act_owed(now, drivers, readers, owed)?;
                self.finish_scan();
                self.schedule_rail_event(now);
                return Ok(hold::Passes::Settled(true));
            }
        }
        let a = self.rail_ic_devices(&flips.alternating());
        if a.is_empty() {
            Err(rails::loop_unsettled())
        } else {
            self.act_owed(now, drivers, readers, true)?;
            Ok(hold::Passes::Alternating(a, rails::loop_unsettled()))
        }
    }

    /// Re-solves stepped partitions `ids` at `now` as discontinuities, each
    /// restarting there, on the CC rail when the PSU is in CC with no rail
    /// capacitor.
    fn restart_stepped(&mut self, now: f64, drivers: &[Driver], readers: &mut Vec<DeviceId>, ids: &[usize]) -> Result<(), String> {
        self.begin_dynamic_writes_list(ids);
        let pre = Rc::clone(&self.driver_snapshot);
        self.sync_stepped_cc(now);
        let stepped = self.stepped.resolve_dirty(ids, now, &pre, drivers, &self.live_params, &mut self.voltages, &mut self.currents);
        self.stepped.cc = None;
        readers.extend(stepped?);
        self.end_dynamic_writes();
        self.take_stepped_holds()
    }

    /// The device indices of the rail ICs at positions `ks` in `rail_ics`.
    fn rail_ic_devices(&self, ks: &[usize]) -> Vec<usize> {
        let hub = self.hub.as_ref().unwrap();
        ks.iter().map(|&k| self.ics[hub.rail_ics[k] as usize].0).collect()
    }

    /// The rail ICs (device indices) whose verdict flipped at both of the
    /// last two steps of the latest rail Newton (W1c point 1a's trigger in
    /// the rail Newton: `direct_at` judges a direct IC at each iterate).
    fn newton_alternating(&self) -> Vec<usize> {
        let hub = self.hub.as_ref().unwrap();
        let t = hub.newton_trace.get();
        if t.iter().any(|u| u.is_nan()) {
            return Vec::new();
        }
        let rail = hub.node;
        hub.rail_ics
            .iter()
            .filter_map(|&pos| {
                let (d, ic) = &self.ics[pos as usize];
                let hold = self.power_hold(*d);
                let on = |u: f64| {
                    let at = |node: usize| if node == rail { u } else { self.voltages[node] };
                    digital::power::verdict(ic, at(ic.vcc.node), at(ic.gnd.node), hold)
                };
                let (a, b, c) = (on(t[0]), on(t[1]), on(t[2]));
                (a != b && b != c).then_some(*d)
            })
            .collect()
    }

    /// Hands the stepped solver the CC rail its hub partitions step against
    /// (`stepped::CcRail`): a bench PSU in CC, the draws at the present rail
    /// and each stepped hub partition's own share of them, and the rail
    /// capacitors' segment when there are any (ruling R68). Every other
    /// regime sets none, and so does a rail capacitor with a closed-form hub
    /// partition on the rail: the segment is then their coupled path (Rails
    /// point 4), whose charge a step holding them frozen would not keep. The
    /// caller takes it back after the call it is for.
    pub(super) fn sync_stepped_cc(&mut self, now: f64) {
        let cc = self.hub.as_ref().and_then(|hub| {
            // BATRAIL (ruling R183): a cell of `r > 0` with no rail capacitor
            // and no closed-form hub partition on its rail is the CC row with
            // the cell's Norton, as exact mode stamps it (`ExactKind::battery`):
            // `Σ draws(u) + u / r = E / r`, so `dl = E / r` and `g_all + 1 / r`.
            // Held as solved before the commit that planned it, the rail a step
            // integrated against was a step or two old, which the step-doubling
            // estimate could not see (both members read the same held rail):
            // R53-P11's (a) charged its supply 5.48 W0 off from host 1e-4 on.
            // It has no setpoint, so no CC exit (`v` infinite: never beyond).
            let (v, i_limit, g_cell, dl_rate) = match (hub.psu(), hub.cell_norton(self.dyn_direct_kernels(hub))) {
                (Some((v, i_limit)), _) if hub.state.reg == Regime::Cc => (v, i_limit, 0.0, 0.0),
                (None, Some((inject, g, rate))) => (f64::INFINITY, inject, g, rate),
                _ => return None,
            };
            let cap = if hub.c_rail > 0.0 {
                if hub.cf_hubs.iter().any(|&p| hub.contrib[p].active) {
                    return None;
                }
                Some(stepped::RailCap { c: hub.c_rail, esr: hub.esr_eff, seg: hub.state.cap_seg.clone()? })
            } else {
                None
            };
            let own: Vec<(usize, f64, f64)> = hub
                .contrib
                .iter()
                .enumerate()
                .filter(|&(p, c)| c.active && c.b.is_none() && self.partition_kinds[p] == PartitionKind::Stepped)
                .map(|(p, c)| (p, c.i - c.g * c.u_p, c.g))
                .collect();
            // With rail capacitors the terms are summed afresh, not read
            // from the running sums: a step cut inside an inrush (F5c's
            // prototype on the cold fuzz's 1429 tpl 5: 9e-21 s) hands the
            // rail a draw of 5e15 S, whose removal left 0.4 A of rounding
            // in them, a draw the step then held its rail against.
            let (a_p, g_p) = if cap.is_some() {
                hub.contrib.iter().filter(|c| c.active && c.b.is_none()).fold((0.0, 0.0), |(a, g), c| (a + c.i - c.g * c.u_p, g + c.g))
            } else {
                let (a_p, g_p, _, _) = self.partition_totals(now);
                (a_p, g_p)
            };
            let u = hub.state.u;
            let (i_d, g_d) = self.direct_at(u);
            let edges = self.rail_power_edges();
            // The direct draws at `now` and how running ramps move them, as
            // the rail solve reads them (R99 (3)).
            let ramp = self.direct_ramp(u);
            let a_all = a_p + i_d - g_d * u;
            let (a_rate, a_from, a_until) = ramp.map_or((0.0, now, now), |r| (r.adot, r.from, r.until));
            let dl = if g_cell > 0.0 { i_limit } else { direction(v) * i_limit };
            Some(stepped::CcRail { rail: hub.node, dl, dl_rate, v, a_all, g_all: g_p + g_d + g_cell, a_rate, t_a: now, a_from, a_until, own, cap, edges })
        });
        self.stepped.cc = cc;
    }

    /// Keeps the static solver's hub cache band with the regime (after a
    /// rail solve and a rollback).
    pub(super) fn sync_hub_cache_band(&mut self) {
        if let Some(hub) = self.hub.as_ref() {
            // A cache hit answers only within the band the rail loop
            // re-solves at, in every regime: a wider one hands it back the
            // entry it found past its band (CC with no rail capacitor too).
            let rule = hub.resolve_band();
            self.static_solver.set_hub_cache_rule(rule);
        }
    }

    /// After a regime change: the rail capacitors follow the new regime
    /// (Rails points 4 and 7). In CC nothing reads them: the rail's segment
    /// carries each capacitor's current.
    fn on_regime_change(&mut self, now: f64, keep: Option<f64>) {
        let hub = self.hub.as_ref().unwrap();
        if hub.state.reg == Regime::Cv && hub.c_rail > 0.0 {
            self.tie_exit(now, keep);
        }
    }

    /// A PSU with a rail capacitor left CC at the setpoint (Rails point 5):
    /// the supply current is continuous across the exit, so the capacitors
    /// take in CV what the limit leaves of the CV solve's own draw at the
    /// setpoint, each its share `C_k / C_rail` as it took its share of the
    /// segment's current, one esr drop below the rail, from where it relaxes
    /// to `dV` as rule 2a's exponential (at esr 0 the charge is the rail, the
    /// setpoint, and the current 0, rule 2a's divergence). The CV -> CC test reads that
    /// charge back, so it sees the limit itself rather than the segment's
    /// current at a rail that landed a reached-width past the setpoint, or
    /// the draws before the exit's re-solves (the rail loop ties again after
    /// each); and since a charge rounds at the rail's scale, which `1 / esr`
    /// magnifies, it is stepped toward the rail until the test reads no more
    /// than the limit. Only a real change of the draws re-enters.
    ///
    /// That continuity holds only where the segment brought the rail to the
    /// setpoint. With `keep`, the segment's charge (as a rail voltage) at an
    /// exit the draws' step at the instant carried past the setpoint, each
    /// capacitor with an esr keeps that charge instead: the tie would place
    /// it the whole step's current times its esr below the rail (FXI, bug D:
    /// a pulse's rising edge through 2.2 ohm back-drove a 5 V rail by 20 A,
    /// and its 1.44 ohm capacitor, charged to 0.57 V, was held at -23.7 V,
    /// from where the next CC entry published a rail of -22 V).
    fn tie_exit(&mut self, now: f64, keep: Option<f64>) {
        let (a_p, g_p, _, _) = self.partition_totals(now);
        let hub = self.hub.as_ref().unwrap();
        let Some((v, i_limit)) = hub.psu() else { return };
        let (dir, c_rail) = (direction(v), hub.c_rail);
        let draw = rails::draw_at(a_p, g_p, &|u: f64| self.direct_at(u), v);
        let i_cap = dir * i_limit - draw;
        let ends: Vec<(usize, f64, usize)> = self.rail_cap_ends().collect();
        for &(k, sign, far) in &ends {
            let (a, b) = self.fixed_pair_capacitors[k].nodes;
            let d_v = self.voltages[a] - self.voltages[b];
            let v_far = self.voltages[far];
            let cap = &mut self.fixed_pair_capacitors[k];
            // A capacitor with no esr is the rail itself, so it is tied at
            // the setpoint: the rail node can still hold the CC rail when the
            // exit landed within RAIL_MOVE_EPS of it (never published), and a
            // charge that far below the setpoint reads to the CV -> CC test
            // as unbounded demand (cold 654 tpl 5's one-ulp crawl).
            let vc = match keep {
                _ if !(cap.esr > 0.0) => sign * (v - v_far),
                Some(q) => sign * (q - v_far),
                None => sign * ((v - v_far) - cap.esr * (cap.c / c_rail) * i_cap),
            };
            cap.hold_at(now, d_v, vc);
        }
        if keep.is_some() {
            return;
        }
        for _ in 0..TIE_STEPS {
            let demand = self.rail_cap_demand(now, v);
            if !(demand.draw > 0.0 && (draw + dir * demand.draw).abs() > i_limit) {
                break;
            }
            for &(k, sign, _) in &ends {
                let cap = &mut self.fixed_pair_capacitors[k];
                if cap.esr > 0.0 {
                    let held = sign * cap.vc0;
                    let toward = if dir > 0.0 { held.next_up() } else { held.next_down() };
                    cap.vc0 = sign * toward;
                }
            }
        }
    }

    /// Schedules the next `Rail` event from the implied trajectory at `now`
    /// (Rails point 4), superseding the pending one.
    pub(super) fn schedule_rail_event(&mut self, now: f64) {
        let watches = self.rail_watches(now);
        let mut t = rails::next_event(now, &watches);
        // A driven partition on a rail of several modes holds its coupling
        // band for a time as well as a width (`couple_band`): the rail solves
        // and aims it again by then.
        let expiry = self.closed_form.couple_expiry();
        if expiry.is_finite() {
            let at = if expiry > now + 1e-15 { expiry } else { (now + 1e-15).next_up() };
            t = Some(t.map_or(at, |t| t.min(at)));
        }
        // A draining cell's coupled path: its closed forms' crossings were
        // searched only to `cell_until` (`schedule_driven_crossing`), so the
        // rail solves and aims them again by then, however near (R121's time
        // watch on the drain line's change is one of its bounds). As a
        // watch, `cad_t` within a reached-width of the solve read as reached
        // and scheduled nothing: on SHIPV-E's astable a 555 flip moved the
        // line's slope 0.95 to 0.14 V/s across a solve 1.9e-17 s before it,
        // `rho_dot` 4e16 V/s^2 put `cad_t` at the solve, the trigger 0.33 ms
        // on was searched to there, and the rail next solved at its drift
        // cap's passage, 6.7 ms on (the trigger 11,645 tau_w0 late, CAD-3).
        if let Some(until) = self.hub.as_ref().filter(|h| h.state.cell_path.is_some()).map(|h| h.state.cell_until).filter(|u| u.is_finite()) {
            let at = if until > now + 1e-15 { until } else { (now + 1e-15).next_up() };
            t = Some(t.map_or(at, |t| t.min(at)));
        }
        // BANDQ1 item 2: the rail's straight line keeps its bound only so
        // long (`rails::line_bound_until`); the rail solves again by then.
        if let Some(until) = self.rail_on_line().then(|| self.hub.as_ref().map_or(f64::INFINITY, |h| h.state.line_until)).filter(|u| u.is_finite()) {
            let at = if until > now + 1e-15 { until } else { (now + 1e-15).next_up() };
            t = Some(t.map_or(at, |t| t.min(at)));
        }
        let coalescing = self.coalescing();
        let hub = self.hub.as_mut().unwrap();
        // Move coalescing: aims held from the last action searched their
        // crossings only to the event scheduled then.
        if coalescing {
            if hub.state.u.to_bits() != hub.state.u_act.to_bits() {
                if hub.state.act_until.is_finite() {
                    t = Some(t.map_or(hub.state.act_until, |t| t.min(hub.state.act_until)));
                }
            } else {
                hub.state.act_until = t.unwrap_or(f64::INFINITY);
            }
        }
        hub.state.version += 1;
        hub.state.event_t = t;
        if let Some(t) = t {
            let version = hub.state.version;
            self.pending_schedule.push((t, EventKind::Rail { version }));
        }
    }

    /// The rail voltages at which an IC whose vcc is the rail and gnd fixed
    /// turns on or off (its power window, W1c point 1), ascending. An IC
    /// held off watches its release level instead (W1c points 1a and 4).
    fn rail_power_edges(&self) -> Vec<f64> {
        let hub = self.hub.as_ref().unwrap();
        let mut windows = Vec::with_capacity(2 * hub.rail_ics.len());
        for &pos in &hub.rail_ics {
            let (d, ic) = &self.ics[pos as usize];
            if ic.vcc.node == hub.node && self.fixed_node[ic.gnd.node] && ic.gnd.node != hub.node {
                let vg = self.voltages[ic.gnd.node];
                let hold = self.power_hold(*d);
                // A sliding IC watches the two levels its supply may drift to
                // before its duty is solved again (ruling R92).
                if let digital::power::HoldKind::Duty(_) = hold.kind {
                    let edge = self.slide_edge(*d);
                    let band = hold::slide_drift(edge);
                    let episode = self.episode(*d);
                    if episode.chatter {
                        // A chatter slide (ruling R95 (b)) is corrected only
                        // past the band (its crossing back over the edge read
                        // at any re-solve), or a further W0 out from where its
                        // last correction left it.
                        windows.extend([vg + edge - band, vg + edge + band]);
                        let off0 = episode.drift_from.1 - edge;
                        if !episode.inside {
                            windows.push(vg + episode.drift_from.1 + off0.signum() * band);
                        }
                    } else {
                        // The level its aim brings it to (`centred_aim`), solved flat there.
                        windows.extend([vg + edge - band, vg + edge + episode.aim_off, vg + edge + band]);
                        // Off a capacitor's segment, also where an end of its
                        // duty's bracket stops bracketing (Filippov's exit,
                        // `slide_exits`), which the re-solve there decides.
                        windows.extend([episode.exits.0, episode.exits.1].into_iter().filter(|l| l.is_finite()).map(|l| vg + l));
                    }
                    continue;
                }
                if !hold.is_free() {
                    windows.extend(hold.release.map(|r| vg + r.level));
                    continue;
                }
                let (lo, hi) = digital::levels::power_window(ic);
                windows.push(vg + lo);
                windows.push(vg + hi);
            }
        }
        // A board's ceiling is infinite (P3-a): sorted last, it is dropped
        // here rather than tested per IC in the loop, which every battery
        // rail step runs (W4AVR-14: the per-IC test cost the SAP-1 0.1 %).
        let mut windows = sort_dedup_memo(SORT_WINDOWS, windows);
        if windows.last() == Some(&f64::INFINITY) {
            windows.pop();
        }
        windows
    }

    /// [`Self::rail_power_edges`]' levels for the rail ICs whose gnd a
    /// partition holds, at the gnd it has now, which moves by the chip's own
    /// draw alone until its power changes. With no watch on them a 555 with its
    /// pin 1 on a lead, on a supply in current limit, powered on at whatever
    /// event came next: up to 0.3 us late, or at the host's next stop. Several
    /// chips whose levels fall together are let go together (README, "Not
    /// solved").
    fn lead_power_edges(&self, windows: &mut Vec<f64>) {
        let hub = self.hub.as_ref().unwrap();
        for &pos in &hub.rail_ics {
            let (d, ic) = &self.ics[pos as usize];
            let gnd = ic.gnd.node;
            if ic.vcc.node != hub.node || gnd == hub.node || self.fixed_node[gnd] {
                continue;
            }
            let (vg, hold) = (self.voltages[gnd], self.power_hold(*d));
            if hold.is_free() {
                let (lo, hi) = digital::levels::power_window(ic);
                windows.extend([vg + lo, vg + hi].into_iter().filter(|w| w.is_finite()));
            } else if hold.kind == digital::power::HoldKind::Off {
                windows.extend(hold.release.map(|r| vg + r.level));
            }
        }
    }

    /// The threshold functions of the implied trajectory at `now`.
    fn rail_watches(&self, now: f64) -> Vec<Watch> {
        let hub = self.hub.as_ref().unwrap();
        let u = hub.state.u;
        let (a_p, g_p, terms, _) = self.partition_totals(now);
        let ramp_drive = self.rail_cap_ramp_drive(now);
        let a_p = if ramp_drive != 0.0 { a_p - ramp_drive } else { a_p };
        let (i_d, g_d) = self.direct_at(u);
        let (a0, g) = (a_p + (i_d - g_d * u), g_p + g_d);
        let draw = a0 + g * u;
        // The trajectory starts from the equation's own value at `now`, not
        // the published `u`: a closed form re-aimed after the last solve hands
        // back the same line rounded differently (its slope is a finite
        // difference), and a watch counted from `u` would land that rounding
        // away from its threshold.
        // Power windows of the ICs whose vcc is the rail and gnd fixed, and on
        // a PSU's rail capacitor of those whose gnd is not (a ground lead's few
        // ohm).
        let mut windows = self.rail_power_edges();
        if hub.state.cap_seg.is_some() && matches!(hub.kind, HubKind::Psu { .. }) {
            self.lead_power_edges(&mut windows);
        }
        let cf_motion = |coef: f64| -> Vec<Motion> {
            terms.iter().map(|t| Motion::Exp { coef: coef * t.b_at(u), vc0: t.vc, inf: t.inf, f: t.f }).collect()
        };
        let mut watches = Vec::new();
        match (&hub.kind, hub.state.reg) {
            (HubKind::Battery(m), _) => {
                let soc = hub.state.battery.soc;
                if let Some(seg) = hub.state.cap_seg.as_ref() {
                    // Ruling R124: the cell's rail capacitors' segment, watched
                    // as a CC one's (Rails point 4): the power windows, the
                    // kinks, the scan band and the hub partitions' bands on
                    // the segment's own motion, the closed forms' drift, and
                    // the cell's EMF, which the segment holds where it was
                    // solved, moving the rail by `(dE/dt / r) / G_all`.
                    let mut th = windows;
                    th.extend(self.rail_kinks());
                    // BATRAIL15: no 20 mV scan band on the segment, whose
                    // power-up sweeps the rail by volts: the scan readers'
                    // reads flip only where a logic input meets one of its
                    // levels, which R121's crossings put on the segment's own
                    // motion (a scan still runs at each pass past the band,
                    // `rail_scan`). Not with stepped hub partitions on the
                    // rail: their nodes move on their own steps, on no line
                    // of the rail the crossings can solve, and a level that
                    // follows the rail met them only at the scans (without
                    // it forceStepped 77/78 read 1.5x to 2x further off).
                    if !hub.stepped_hubs {
                        self.each_logic_crossing(u, |us| th.push(us));
                    } else {
                        th.push(hub.state.u_scan + rails::RAIL_SCAN_V);
                        th.push(hub.state.u_scan - rails::RAIL_SCAN_V);
                    }
                    let mut rails_p = Vec::new();
                    let rule = hub.resolve_band();
                    self.static_solver.nonlinear_hub_rails(rule, &mut rails_p);
                    self.stepped.nonlinear_hub_rails(rule, &mut rails_p);
                    self.closed_form.nonlinear_hub_rails(rule, &mut rails_p);
                    for (up, band) in rails_p {
                        th.push(up + band);
                        th.push(up - band);
                    }
                    // BATRAIL20: a segment on its stepped partitions' draw
                    // ramp is watched on its ramped path, as a PSU's is.
                    let motion = match (&seg.modes, seg.ramp_path()) {
                        (Some(modes), _) => Motion::Path(Rc::clone(modes)),
                        (None, Some(path)) => Motion::Path(Rc::new(path)),
                        (None, None) => Motion::Seg(seg.clone()),
                    };
                    watches.push(Watch { value: u, thresholds: th, cap: None, terms: vec![motion] });
                    if seg.modes.is_none() {
                        if let Some(bound) = self.cf_drift_bound(now, seg) {
                            watches.push(Watch { value: 0.0, thresholds: Vec::new(), cap: Some(rails::RAIL_DRIFT_V), terms: vec![Motion::Drift(bound)] });
                        }
                    }
                    let r = m.resistance(soc);
                    if draw > 0.0 && soc > 0.0 && r > 0.0 {
                        let dsoc_dt = -draw / m.capacity_coulombs();
                        let (de, _) = rails::soc_slopes(m, soc);
                        let knot = m.next_knot_below(soc).unwrap_or(0.0);
                        watches.push(Watch { value: soc, thresholds: vec![knot], cap: None, terms: vec![Motion::Line { rate: dsoc_dt }] });
                        watches.push(Watch { value: 0.0, thresholds: Vec::new(), cap: Some(rails::RAIL_DRIFT_V), terms: vec![Motion::Line { rate: de * dsoc_dt / (1.0 + r * g) }] });
                    }
                    return watches;
                }
                if let Some(path) = hub.state.cell_path.as_ref().and_then(|p| p.modes.clone()) {
                    // The coupled path (ruling R16 (B)): its own first
                    // passages, as a CC rail capacitor's, of the power
                    // windows and the kinks a driven crossing's threshold
                    // motion is affine between, and of the drift cap the
                    // static and direct draws' linearisation holds to.
                    // A path's watch reads only the nearest threshold each
                    // way (`Watch::next`), so they are kept as they come
                    // (`rails::Nearest`) rather than listed (BATRT).
                    let mut th = rails::Nearest::new(u);
                    windows.iter().for_each(|&w| th.push(w));
                    self.rail_kinks().iter().for_each(|&k| th.push(k));
                    // A curved partition's coupling band, as on a CC path
                    // (Rails point 3): the drift cap bounds the rail's motion
                    // but not how long a transient's bilinear term runs.
                    let mut rails_p = Vec::new();
                    self.closed_form.nonlinear_hub_rails(hub.resolve_band(), &mut rails_p);
                    for (up, band) in rails_p {
                        th.push(up + band);
                        th.push(up - band);
                    }
                    let cap = if rails::cell_cadence() {
                        // R121: every curved hub partition's band (the
                        // static and stepped ones solve again only past it),
                        // the scan band and the logic inputs' levels are
                        // thresholds; the drift cap is the readings' own.
                        let mut edges = |up: f64, band: f64| {
                            th.push(up + band);
                            th.push(up - band);
                        };
                        self.static_solver.each_nonlinear_hub_rail(hub.resolve_band(), &mut edges);
                        self.stepped.each_nonlinear_hub_rail(hub.resolve_band(), &mut edges);
                        th.push(hub.state.u_scan + rails::RAIL_SCAN_V);
                        th.push(hub.state.u_scan - rails::RAIL_SCAN_V);
                        self.each_logic_crossing(u, |us| th.push(us));
                        hub.state.cad_d
                    } else {
                        rails::RAIL_DRIFT_V
                    };
                    watches.push(Watch { value: u, thresholds: th.thresholds(), cap: Some(cap), terms: vec![Motion::Path(path)] });
                    if draw > 0.0 && soc > 0.0 {
                        let knot = m.next_knot_below(soc).unwrap_or(0.0);
                        watches.push(Watch { value: soc, thresholds: vec![knot], cap: None, terms: vec![Motion::Line { rate: -draw / m.capacity_coulombs() }] });
                    }
                    return watches;
                }
                let r = m.resistance(soc);
                let u_star = if r == 0.0 { u } else { (m.emf(soc) - r * a0) / (1.0 + r * g) };
                let mut terms_u = cf_motion(-r / (1.0 + r * g));
                let held = draw;
                if held > 0.0 && soc > 0.0 {
                    let (de, dr) = rails::soc_slopes(m, soc);
                    let dsoc_dt = -held / m.capacity_coulombs();
                    let du_dsoc = (de - dr * draw) / (1.0 + r * g);
                    // Each partition following the drain's line moves the rail
                    // by `kappa b w J(f, 0, τ)` more, and `J <= τ / -f`: the
                    // line's rate takes that as its bound (ruling R15 (a)).
                    let rate = du_dsoc * dsoc_dt;
                    let follow: f64 = terms.iter().filter(|t| t.w != 0.0 && t.f < 0.0).map(|t| (r / (1.0 + r * g) * t.b_at(u) * t.w / -t.f).abs()).sum();
                    terms_u.push(Motion::Line { rate: if follow > 0.0 { rate + rate.signum() * follow } else { rate } });
                    let knot = m.next_knot_below(soc).unwrap_or(0.0);
                    watches.push(Watch { value: soc, thresholds: vec![knot], cap: None, terms: vec![Motion::Line { rate: dsoc_dt }] });
                }
                watches.push(Watch { value: u_star, thresholds: windows, cap: Some(rails::RAIL_DRIFT_V), terms: terms_u });
            }
            (HubKind::Psu { v, i_limit }, Regime::Cv) => {
                let dir = direction(*v);
                let mut f = dir * (a0 + g * v);
                let mut motions = cf_motion(dir);
                // A running ramp moving the direct draws moves the supply's
                // current with it, and so the CC entry (R99 (3)): watched
                // only through the other terms, cold 2575 tpl 2's falling
                // ramp entered CC at whatever stop came next, its rail 0.1 V
                // above the truth there.
                if let Some(r) = self.direct_ramp(*v) {
                    motions.push(Motion::Line { rate: dir * r.adot });
                }
                // The draw the CV -> CC test reads includes what a rail
                // capacitor short of the setpoint takes there (Rails point
                // 5); at esr > 0 that decays with esr C, a moving term of its
                // own. At esr = 0 a capacitor short of the setpoint has
                // already entered CC.
                // The decline (ruling R116 (2), decline-only): the supply's
                // current at the setpoint, every rail capacitor's pull there
                // with it (one past the setpoint pushes), sinking past
                // `BACK_DRIVE_SINK_A`. A watch of its own, so the publish
                // that fails (`check_back_drive`) is at the crossing, not at
                // the next host stop: the CC entry's draw counts only a
                // capacitor's demand.
                let (mut f0, mut motions0) = (f, motions.clone());
                for (k, sign, far) in self.rail_cap_ends() {
                    let cap = &self.fixed_pair_capacitors[k];
                    if !(cap.esr > 0.0) {
                        continue;
                    }
                    let vc = cap.vc_at(now);
                    let d = dir * ((v - self.voltages[far]) - sign * vc);
                    let motion = Motion::Exp { coef: -dir * sign / cap.esr, vc0: vc, inf: cap.d_v, f: -1.0 / (cap.esr * cap.c) };
                    if d > 0.0 {
                        f += d / cap.esr;
                        motions.push(motion.clone());
                    }
                    if d != 0.0 {
                        f0 += d / cap.esr;
                        motions0.push(motion);
                    }
                }
                watches.push(Watch { value: f, thresholds: vec![*i_limit, -*i_limit], cap: None, terms: motions });
                // Only where its terms can carry it there: the least each can
                // move it, summed (an exponential its whole excursion, a line
                // falling without bound). A draw that cannot reach the
                // threshold schedules nothing, as before the decline existed.
                let floor: f64 = f0
                    + motions0
                        .iter()
                        .map(|m| match *m {
                            Motion::Exp { coef, vc0, inf, f } if f < 0.0 => (coef * (inf - vc0)).min(0.0),
                            Motion::Exp { coef, vc0, inf, f } if f > 0.0 && coef * (vc0 - inf) < 0.0 => f64::NEG_INFINITY,
                            Motion::Line { rate } if rate < 0.0 => f64::NEG_INFINITY,
                            _ => 0.0,
                        })
                        .sum::<f64>();
                if !(floor > -super::BACK_DRIVE_SINK_A) {
                    watches.push(Watch { value: f0, thresholds: vec![-super::BACK_DRIVE_SINK_A], cap: None, terms: motions0 });
                }
            }
            (HubKind::Psu { v, i_limit }, Regime::Cc) => {
                let dir = direction(*v);
                match &hub.state.cap_seg {
                    Some(seg) => {
                        // A chip held off here waits for the draw threshold
                        // too (ruling R44 (a)).
                        watches.extend(self.held_draw_watches(now, *v, *i_limit, &cf_motion));
                        // A chip sliding here, where an end of its duty's
                        // bracket stops bracketing (Filippov's exit).
                        watches.extend(self.slide_draw_watches(now, *v, &cf_motion));
                        let mut th = windows;
                        th.extend(self.rail_kinks());
                        th.push(*v);
                        th.push(hub.state.u_scan + rails::RAIL_SCAN_V);
                        th.push(hub.state.u_scan - rails::RAIL_SCAN_V);
                        self.rail_charge_band(now, seg, u, &mut th, &mut watches);
                        let mut rails_p = Vec::new();
                        let rule = hub.resolve_band();
                        self.static_solver.nonlinear_hub_rails(rule, &mut rails_p);
                        self.stepped.nonlinear_hub_rails(rule, &mut rails_p);
                        self.closed_form.nonlinear_hub_rails(rule, &mut rails_p);
                        for (up, band) in rails_p {
                            th.push(up + band);
                            th.push(up - band);
                        }
                        if let Some(modes) = &seg.modes {
                            // Coupled to its partitions (ruling R15 (a)), the
                            // rail's path is theirs too: nothing is held
                            // frozen, so nothing drifts, and the thresholds are
                            // all that end it, each the first passage of the
                            // path, which may turn.
                            watches.push(Watch { value: u, thresholds: th, cap: None, terms: vec![Motion::Path(Rc::clone(modes))] });
                            return watches;
                        }
                        // Each threshold is a log or a line on the rail's own
                        // segment (Rails point 4): the closed-form draws move
                        // the rail only through the capacitor's integral, which
                        // the next solve re-aims. Sharing the distance with
                        // them made every event close on a threshold
                        // geometrically, and a fast inrush ran out of time
                        // resolution short of it.
                        // A segment a ramp moves is an exponential onto a line,
                        // which may turn: its passages are its path's (R99
                        // (3)).
                        let motion = match seg.ramp_path() {
                            Some(path) => Motion::Path(Rc::new(path)),
                            None => Motion::Seg(seg.clone()),
                        };
                        watches.push(Watch { value: u, thresholds: th, cap: None, terms: vec![motion] });
                        // The closed forms follow the segment exactly, and the
                        // segment holds their draws where they stood: a bound
                        // on what their motion does to the rail solves it
                        // again before that reaches RAIL_DRIFT_V (F1r3 finding
                        // B, option (i); re-aiming them at RAIL_RESOLVE_V,
                        // option (ii), was measured too and not kept). A rail
                        // the coupled path cannot take keeps this form.
                        if let Some(bound) = self.cf_drift_bound(now, seg) {
                            watches.push(Watch { value: 0.0, thresholds: Vec::new(), cap: Some(rails::RAIL_DRIFT_V), terms: vec![Motion::Drift(bound)] });
                        }
                    }
                    None => {
                        // A running ramp moves both with the direct draws
                        // (R99 (3), as in CV).
                        let ramp = self.direct_ramp(u);
                        let u_star = (dir * i_limit - a0) / g;
                        let mut terms_f = cf_motion(dir);
                        if let Some(r) = ramp {
                            terms_f.push(Motion::Line { rate: dir * r.adot });
                            // Its own watch, with no drift cap: the rail is the
                            // draws' algebraic point, which the ramp moves along
                            // a line any solve finds again. Under the cap a rail
                            // following a 6 kV/s ramp solved every 10 uV (cold
                            // 27 tpl 3: 1.2 million events in 50 ms).
                            watches.push(Watch { value: u_star, thresholds: windows.clone(), cap: None, terms: vec![Motion::Line { rate: -r.adot / g }] });
                        }
                        watches.push(Watch { value: u_star, thresholds: windows, cap: Some(rails::RAIL_DRIFT_V), terms: cf_motion(-1.0 / g) });
                        let f = dir * (a0 + g * v);
                        watches.push(Watch { value: f, thresholds: vec![*i_limit], cap: None, terms: terms_f });
                    }
                }
            }
        }
        watches
    }

    /// The charge, as volts on the rail capacitors, that the closed-form hub
    /// partitions `parts` drew at `now` beyond what the CC segment held for
    /// them since it was aimed (Rails point 4): their capacitors moved on
    /// along trajectories known in closed form. 0 outside a driven segment.
    /// `parts` are the partitions whose terms the totals read, the ones whose
    /// `b vc` the segment holds as `cf_frozen`.
    fn cf_drift_charge(&self, now: f64, parts: &[usize]) -> f64 {
        let hub = self.hub.as_ref().expect("a hub");
        // A coupled segment holds nothing frozen (ruling R15 (a)).
        let Some(seg) = hub.state.cap_seg.as_ref().filter(|s| s.modes.is_none()) else { return 0.0 };
        let charges: Vec<f64> = parts.iter().filter_map(|&p| self.closed_form.drift_charge(p, now)).collect();
        // A term the totals read has a segment with rail terms, and so a
        // charge. The segment froze the terms the totals read at its own aim;
        // after load that set only ever grows (a partition contributes from
        // its first segment on), so the same count is the same set.
        debug_assert_eq!(charges.len(), parts.len(), "a closed-form term without its charge");
        debug_assert_eq!(parts.len() as u32, seg.cf_count, "the drift charged over other partitions than the segment froze");
        let drawn: f64 = charges.iter().sum();
        (drawn - seg.cf_frozen * (now - seg.t0)) / hub.c_rail
    }

    /// After a solve that aimed a CC rail capacitor's segment at `now`, the
    /// closed-form draws it holds start their charge afresh there.
    fn reset_cf_drift(&mut self, now: f64) {
        let hub = self.hub.as_ref().expect("a hub");
        if hub.state.cap_seg.is_some() {
            let parts = hub.cf_hubs.clone();
            self.closed_form.reset_drift(&parts, now);
        }
    }

    /// How far the closed-form hub partitions driven by the CC rail
    /// capacitor's segment `seg` can move the rail off it after `now` (Rails
    /// point 4), or none when none of their draws moves.
    fn cf_drift_bound(&self, now: f64, seg: &CapSeg) -> Option<DriftBound> {
        let hub = self.hub.as_ref().unwrap();
        let (mut c_sat, mut c1, mut c2) = (0.0, 0.0, 0.0);
        for &p in &hub.cf_hubs {
            if !hub.contrib[p].active {
                continue;
            }
            let Some((b, dvc, f, w1)) = self.closed_form.hub_drift(p, now, seg) else { continue };
            c_sat += (b * dvc).abs();
            c1 += (b * dvc * f).abs();
            c2 += 0.5 * (b * w1).abs();
        }
        (c1 > 0.0 || c2 > 0.0).then_some(DriftBound { c_sat, c1, c2, esr_eff: hub.esr_eff, inv_c_rail: 1.0 / hub.c_rail, alpha: seg.alpha })
    }

    /// The horizon clamp's share of the rail: the stepped hub partitions it
    /// committed contribute, and a CC rail capacitor's closed form, published
    /// live (Rails point 4), is brought to `t_end`. So is a draining cell whose
    /// closed-form partitions follow its path (ruling R15 (a)): they publish
    /// against the rail they followed, which the rail node holds only from
    /// its last solve.
    ///
    /// Its flips of the rail ICs' power count in the gate chase as a `Rail`
    /// event's do (REF's ruling (d), cold 2575 tpl 2 stepped event by event):
    /// a host stopping on a `Rail` event clamps at its very time, and the
    /// clamp's rail loop can flip back what the event just flipped, so the
    /// chase runs event, clamp, event 1 fs on, clamp, with each event alone
    /// flipping the same way. Counted at both, the second flip back is the
    /// chase, and the rail ICs that flipped are probed as at a `Rail` event.
    /// A clamp that flips nothing is no part of the count.
    pub(super) fn rail_at_clamp(&mut self, t_end: f64, drivers: &[Driver], readers: &mut Vec<DeviceId>) -> Result<(), String> {
        let Some(hub) = self.hub.as_mut() else {
            return self.rail_loop(t_end, drivers, readers);
        };
        if hub.state.cap_seg.is_some() || hub.state.cell.is_some() {
            hub.dirty = true;
        }
        let gates = self.rail_gates();
        self.rail_loop(t_end, drivers, readers)?;
        // A clamp that flips nothing leaves the chase as it stands: a host
        // stepping event by event clamps after each event, and the run is
        // the events' (`count_gate_flip`'s own doc comment).
        if self.rail_gates() == gates {
            return Ok(());
        }
        if let Some(a) = self.count_gate_flip(gates, false) {
            self.hold_on_rail(t_end, drivers, readers, &a, rails::loop_unsettled())?;
            self.end_answered_chase(&a);
        }
        Ok(())
    }

    /// A due `Rail` event (Rails point 4, stat 18).
    pub(super) fn rail_event_at(&mut self, now: f64) -> Result<(Vec<PartitionId>, Vec<DeviceId>), String> {
        self.written.clear();
        let mut readers = Vec::new();
        {
            let hub = self.hub.as_mut().expect("a Rail event implies a hub");
            hub.stats.events += 1;
            hub.dirty = true;
        }
        self.force_rail_act();
        self.note_cc_rail_event(now);
        let drivers = Rc::clone(&self.driver_snapshot);
        // R99 (3): a running ramp's nodes at this instant, before the rail
        // reads them, and what they feed (as at a horizon clamp): published
        // at another instant, cold 2575 tpl 2's CV rail read its draw 18 A
        // short of the CC entry its watch had found.
        if self.refresh_ramps(now) {
            for node in 0..self.wave.ramping.len() {
                if self.wave.ramping[node] {
                    readers.extend(self.node_ic_readers[node].iter().map(|&d| DeviceId(d)));
                }
            }
            self.static_solver.set_inputs_bounded(false);
            let result = self.static_solver.resolve_dirty_into(&[], now, &drivers, &mut readers);
            self.on_error(result)?;
            let held = self.copy_in_static();
            self.on_error(held)?;
        }
        let gates = self.rail_gates();
        let result = self.rail_loop(now, &drivers, &mut readers);
        self.on_error(result)?;
        if let Some(a) = self.count_gate_flip(gates, false) {
            // W1c point 1a across instants: the gates flipped back at the
            // second event in a row, so the rail ICs that flipped are probed
            // at this one.
            let result = self.hold_on_rail(now, &drivers, &mut readers, &a, rails::loop_unsettled());
            self.on_error(result)?;
            self.end_answered_chase(&a);
        }
        let published = self.finish_publish(now);
        self.on_error(published)?;
        Ok((Vec::new(), readers))
    }

    /// Whether each IC on the rail is powered, at the rail's `u`.
    pub(super) fn rail_gates(&self) -> Vec<bool> {
        let hub = self.hub.as_ref().unwrap();
        let at = |node: usize| if node == hub.node { hub.state.u } else { self.voltages[node] };
        hub.rail_ics.iter().map(|&pos| {
            let (d, ic) = &self.ics[pos as usize];
            digital::power::verdict(ic, at(ic.vcc.node), at(ic.gnd.node), self.power_hold(*d))
        }).collect()
    }

    /// The power-gate ping-pong across instants (HG1; W1c point 1a). With a
    /// rail capacitor the rail is continuous: a flip turns the segment back,
    /// and the next power-window event lands the rail two reached widths
    /// past the same edge the other way femtoseconds later, so every instant
    /// settles and time crawls on. Counted here as passes of that loop:
    /// `Rail` events in a row that each flipped the gates back where the one
    /// before flipped them from; at the second, the rail ICs (device
    /// indices) that flipped are returned for the hold procedure. A `Rail`
    /// event that flips nothing ends the run, and so does any other event
    /// (see [`Self::end_gate_chase`]); the horizon clamp does not, since a
    /// caller stepping event by event clamps after each one.
    ///
    /// Ruling R82 (B'): on a CC rail capacitor's segment, a stepped hub
    /// partition's own step (`restart`) that flips nothing leaves the run
    /// standing for up to [`CHASE_REGROWTH`] such steps, when it starts from
    /// the gates the last flip left. The capacitor holds the rail through a
    /// flip, which restarts the partition at `H_MIN`, and the steps that
    /// regrow from there carry the rail back across the same edge: the chase
    /// is the same, spread over those steps (cold 757 tpl 0: a 555 in reset
    /// sinking 82.8 mA through a 71.8 mA supply at its 1.8 V floor, 11 to 13
    /// steps between flips, about 170 us a cycle, no hold, 6,805 steps in a
    /// 45 ms host step). Off a segment a flip moves the rail at the instant,
    /// and a step that starts from other gates found them set by something
    /// else: either ends the run as before (cold 108 tpl 5: a 74LS00 on a
    /// rail with no capacitor, whose flips at its floor throw the rail to 7.1
    /// V and back, which exact mode runs through).
    pub(super) fn count_gate_flip(&mut self, before: Vec<bool>, restart: bool) -> Option<Vec<usize>> {
        let after = self.rail_gates();
        let state = &mut self.hub.as_mut().unwrap().state;
        if after == before {
            if restart && state.cap_seg.is_some() && state.gate_flips > 0 && before == state.gates_after && state.quiet_steps < CHASE_REGROWTH {
                state.quiet_steps += 1;
            } else {
                state.gate_flips = 0;
            }
            return None;
        }
        state.gate_flips = if state.gate_flips > 0 && after == state.gates_before { state.gate_flips + 1 } else { 1 };
        let flipped: Vec<usize> = before.iter().zip(&after).enumerate().filter(|(_, (b, a))| b != a).map(|(k, _)| k).collect();
        state.gates_before = before;
        state.gates_after = after;
        state.quiet_steps = 0;
        (state.gate_flips >= 2).then(|| self.rail_ic_devices(&flipped))
    }

    /// After the hold procedure ran on the chase's rail ICs `a`: the count
    /// starts again once it held or slid one of them. One that it left
    /// free answered nothing (the passes settled with each free, as at the
    /// power-up flip of cold 757 tpl 0's 555 before its OUT commits), and
    /// the chase it was called for goes on: counted afresh, the next flip
    /// was a first again and the one after it the second, a whole cycle
    /// (about 170 us there) before the procedure ran again.
    pub(super) fn end_answered_chase(&mut self, a: &[usize]) {
        if a.iter().any(|&d| !self.power_hold(d).is_free()) {
            self.hub.as_mut().unwrap().state.gate_flips = 0;
        }
    }

    /// An event other than `Rail` changed what the rail sees: a rail that
    /// crosses a power edge again after it is answering that, not chasing its
    /// own gate, as a clock swinging a load across an IC's floor does every
    /// half period. Counting those flips too declined such a rail after 50
    /// of them. The count ends at this call's first rail solve (`chase_end`):
    /// an event that never reaches the rail changed nothing it sees.
    pub(super) fn end_gate_chase(&mut self) {
        if let Some(hub) = self.hub.as_mut() {
            hub.chase_end = true;
        }
    }

    /// A due waveform source edge (Sources points 2, 3 and 5, stat 19).
    pub(super) fn source_edge_at(&mut self, device: usize, now: f64) -> Result<(Vec<PartitionId>, Vec<DeviceId>), String> {
        self.written.clear();
        let w = self.wave.wave_of[device] as usize;
        let k = self.wave.sources[w].next.expect("a current Source event has an edge to apply");
        let edge = self.wave.sources[w].edge(k).expect("the scheduled edge exists");
        let drivers = Rc::clone(&self.driver_snapshot);
        // The stepped partitions this source feeds catch up to the edge with
        // the boundary they had (W1b rule 6). One whose pending trial was
        // planned on a CC rail catches up on that rail, as at a CC exit
        // (`catch_up_on_cc_rail`): the rail is an unknown of its steps, not
        // a boundary. Caught up with the rail frozen at its last commit,
        // cold 766 tpl 0's partition stepped 9.53 ms to a clock edge at
        // 0.9275 V while the CC rail climbed to 1.0212 V, and C17 (13.5 mF
        // to the rail) carried the 93 mV step into node 6 (ERRCTL P1).
        if edge.moves_boundary {
            let stepped: Vec<usize> = self.wave_parts[w].iter().copied().filter(|&p| self.partition_kinds[p] == PartitionKind::Stepped).collect();
            if !stepped.is_empty() {
                let on_cc = self.stepped.catch_up_on_cc_rail(&stepped, now, &drivers, &self.live_params, &self.voltages);
                self.on_error(on_cc)?;
                let result = self.stepped.catch_up(&stepped, now, &drivers, &self.live_params, &self.voltages);
                self.on_error(result)?;
                let held = self.take_stepped_holds();
                self.on_error(held)?;
            }
        }
        let was_ramping = self.wave.sources[w].moving();
        // A new line, not only a ramp starting or ending: a `signal_gen`
        // triangle goes from one line straight onto the next at a corner, and
        // its readers' crossings are the new line's (W1h H3b). A pulse
        // ramp's midpoint keeps its line.
        let ramp_changed = self.wave.sources[w].ramp != edge.ramp || self.wave.sources[w].sine != edge.sine;
        {
            let wave = Rc::make_mut(&mut self.wave);
            let src = &mut wave.sources[w];
            src.value = edge.value;
            src.slot_value = edge.slot;
            src.level_index = edge.level_index;
            src.replace_ramp(edge.ramp, now);
            src.sine = edge.sine;
            src.version += 1;
            if ramp_changed {
                src.watch_gen += 1;
            }
            src.next = src.edge(k + 1).map(|_| k + 1);
            let version = src.version;
            if let Some(next) = src.next.and_then(|n| src.edge(n)) {
                self.pending_schedule.push((next.time, EventKind::Source { device: DeviceId(device as u32), version }));
            }
            if ramp_changed {
                wave.refresh_ramping();
            }
        }
        self.sync_ramps();
        self.static_solver.set_wave_level(w, edge.level_index);
        if ramp_changed && (edge.ramp.is_some() || edge.sine) {
            self.schedule_ramp_watches(w, now);
        }

        // The boundary under the source, re-derived as the load propagated it.
        let mut dirty: Vec<PartitionId> = Vec::new();
        let mut readers: Vec<DeviceId> = Vec::new();
        // A Norton drive moves no node: its partition re-solves with the new
        // drive in its stamp (W1h H3b), after the stepped ones caught up
        // above with the old one.
        if self.wave.sources[w].drive {
            self.set_drive(device, edge.value);
            dirty.extend(self.wave_parts[w].iter().map(|&p| PartitionId(p as u32)));
        }
        let entries = self.wave_entries[w].clone();
        for k in entries {
            let r = self.wave.resolved[k as usize].clone();
            let v = self.wave.source_value(r.device_index, now);
            let parent = self.voltages[r.parent_node];
            let value = if r.parent_is_pos { parent - v } else { parent + v };
            let node = r.child_node;
            if value.to_bits() != self.voltages[node].to_bits() {
                self.write_boundary(node, value);
                self.static_solver.set_boundary(node, value);
                readers.extend(self.node_ic_readers[node].iter().map(|&d| DeviceId(d)));
                // A ramp's midpoint only flips the slot: the value follows
                // the ramp continuously, which every step already reads.
                if edge.moves_boundary {
                    self.reaim_fixed_pair_caps(node, now);
                    dirty.extend(self.node_parts[node].iter().map(|&p| PartitionId(p)));
                    dirty.extend(self.node_watch_parts[node].iter().map(|&p| PartitionId(p)));
                    // A partition reading the node reaches the rail through
                    // its new contribution; the rail equation's own terms on
                    // it do not.
                    if let Some(hub) = self.hub.as_mut().filter(|h| h.direct_nodes[node]) {
                        hub.dirty = true;
                    }
                }
            } else if edge.moves_boundary && ramp_changed {
                // A step planned before the corner had the thresholds it moves
                // standing still, or on the line before.
                dirty.extend(self.node_watch_parts[node].iter().map(|&p| PartitionId(p)));
                // RAMP6 (R178): a corner where only the slope changes (a
                // ramp's start, or an end the reads already published)
                // re-aims a rule-2a capacitor on the node all the same.
                self.reaim_fixed_pair_caps(node, now);
                // RAMP10 (B): and re-drives the slow devices on it.
                self.note_ramp_corner(node, now);
            }
        }
        // Another source that moves is read where it is now, by a chip on both,
        // and was watched against this one's nodes as they stood, or along the
        // line that ends here.
        if self.wave.sources.iter().enumerate().any(|(u, s)| u != w && s.moving()) {
            self.refresh_ramps(now);
            if edge.moves_boundary {
                let mut moved = vec![false; self.voltages.len()];
                for &k in &self.wave_entries[w] {
                    moved[self.wave.resolved[k as usize].child_node] = true;
                }
                self.rewatch_ramps(&moved, Some(w), now);
            }
        }
        // A ramp corner changes the slope the stepped partitions follow: they
        // restart there as after any discontinuity (Sources point 3).
        if edge.moves_boundary && (was_ramping || edge.ramp.is_some() || edge.sine) {
            // RAMP6: a static reader solves at instants, so a corner that
            // leaves every value where it was (a ramp's start) gives it
            // nothing to solve; one whose node moved is dirty above.
            let kinds = &self.partition_kinds;
            dirty.extend(self.wave_parts[w].iter().filter(|&&p| kinds[p as usize] != PartitionKind::Static).map(|&p| PartitionId(p as u32)));
            // A PSU's rail follows a ramp on a direct device's far node
            // (`direct_ramp`, R99 (3)), so it solves again where the slope
            // changes, the value there unchanged or not.
            let entries = &self.wave_entries[w];
            let corner = entries.iter().any(|&k| self.hub.as_ref().is_some_and(|h| h.psu().is_some() && h.direct_nodes[self.wave.resolved[k as usize].child_node]));
            if corner {
                self.hub.as_mut().unwrap().dirty = true;
            }
        }
        dirty.sort_unstable();
        dirty.dedup();
        self.source_edges += 1;
        // The static solver publishes the moved boundary and the currents it
        // feeds now: the kernel re-solves `dirty` next, but a boundary that
        // feeds no partition has no other publish.
        self.static_solver.set_inputs_bounded(false);
        let result = self.static_solver.resolve_dirty_into(&[], now, &drivers, &mut readers);
        self.on_error(result)?;
        let held = self.copy_in_static();
        self.on_error(held)?;
        let result = self.rail_loop(now, &drivers, &mut readers);
        self.on_error(result)?;
        let published = self.finish_publish(now);
        self.on_error(published)?;
        Ok((dirty, readers))
    }

    /// W2b: the hub rail at `t` between its events (Rails point 4) and
    /// whether that is its model: the CC rail capacitor's segment, a draining
    /// cell's coupled path, or the rail as solved where nothing moves it
    /// between solves (a PSU's CV setpoint, no hub partition stepping). Where
    /// stepped draws move it between solves (a cell, or CC with no rail
    /// capacitor) or a cell runs off its path (R16's fallback), ruling (a):
    /// linear between its solves with fresh draws (`rail_log`), a sample
    /// past the last waiting for the next, as a stepped partition's sample
    /// waits for its next commit. `None` with no hub, or while waiting.
    pub(super) fn rail_at(&self, t: f64) -> Option<(f64, bool)> {
        let hub = self.hub.as_ref()?;
        let st = &hub.state;
        if let Some(seg) = st.cap_seg.as_ref() {
            return Some((seg.at(t), true));
        }
        if let Some(path) = st.cell_path.as_ref() {
            return Some((path.at(t), true));
        }
        if let Some(u) = self.rail_line_at(t) {
            return Some((u, true));
        }
        if self.rail_fixed_between_solves() {
            return Some((st.u, true));
        }
        // Ruling (a): linear between its solves (`rail_log`), a sample past
        // the last one waiting for the next, as a stepped partition's for its
        // next commit. One before the log (not yet reachable) holds, counted.
        let log = &self.rail_log;
        let Some(&(t_last, u_last)) = log.last() else { return Some((st.u, false)) };
        if t > t_last {
            return None;
        }
        if t == t_last {
            return Some((u_last, true));
        }
        let k = log.partition_point(|&(tk, _)| tk <= t);
        if k == 0 {
            return Some((log[0].1, false));
        }
        let ((ta, ua), (tb, ub)) = (log[k - 1], log[k]);
        Some((ua + (ub - ua) * (t - ta) / (tb - ta), true))
    }

    /// W2b piece 4: the rail's mean over `[a, b]` between instants on its
    /// model: the CC segment's or the cell path's integral, else the rail as
    /// last solved (a CV setpoint; held where nothing models it between its
    /// solves, which the observer reads linear once the next solve comes).
    pub(super) fn rail_mean(&self, a: f64, b: f64) -> Option<f64> {
        let hub = self.hub.as_ref()?;
        let st = &hub.state;
        match (st.cap_seg.as_ref(), st.cell_path.as_ref()) {
            (Some(seg), _) | (None, Some(seg)) => Some(seg.mean(a, b)),
            _ => Some(self.rail_line_at(0.5 * (a + b)).unwrap_or(st.u)),
        }
    }

    /// BANDQ1 (release blocker 51, ruling (b)): whether the rail is read on
    /// its straight line from the last solve (`RailState::line`): a cell
    /// rail with no rail capacitor segment, no coupled path or drive, and no
    /// stepped hub partition stepping (whose rail is ruling (a)'s log).
    pub(super) fn rail_on_line(&self) -> bool {
        self.hub.as_ref().is_some_and(|h| {
            let st = &h.state;
            st.line.is_some() && st.cap_seg.is_none() && st.cell_path.is_none() && st.cell.is_none() && h.battery().is_some()
        }) && !self.stepped.any_hub_stepping()
    }

    /// The rail on that line at `t`, `u0 + rate (t - t0)`: what every
    /// reading of the rail reads (meters, pins, currents, scope samples,
    /// charge). `None` off the line.
    pub(super) fn rail_line_at(&self, t: f64) -> Option<f64> {
        if !self.rail_on_line() {
            return None;
        }
        let (t0, u0, rate) = self.hub.as_ref()?.state.line?;
        Some(if rate == 0.0 { u0 } else { u0 + rate * (t - t0) })
    }

    /// W2b piece 4: whether the rail moves between its solves with nothing
    /// to model it (ruling (a)).
    pub(super) fn rail_unmodelled(&self) -> bool {
        self.hub.as_ref().is_some_and(|h| h.state.cap_seg.is_none() && h.state.cell_path.is_none()) && !self.rail_fixed_between_solves() && !self.rail_on_line()
    }

    /// Whether the rail holds between its solves when no segment or path
    /// models it: a PSU's CV setpoint, or no hub partition stepping (and no
    /// cell drive).
    fn rail_fixed_between_solves(&self) -> bool {
        let Some(hub) = self.hub.as_ref() else { return true };
        let st = &hub.state;
        st.cell.is_none() && (matches!(hub.kind, HubKind::Psu { .. }) && st.reg == Regime::Cv || !self.stepped.any_hub_stepping())
    }

    /// W2b, ruling (a): notes the rail at `now` where nothing models it
    /// between solves, when it moved since the last note, and at the clamp
    /// (`always`), whose solve ends the host step.
    pub(super) fn log_rail(&mut self, now: f64, always: bool) {
        let Some(hub) = self.hub.as_ref() else { return };
        if hub.state.cap_seg.is_some() || hub.state.cell_path.is_some() || self.rail_fixed_between_solves() || self.rail_on_line() {
            self.rail_log.clear();
            return;
        }
        // The rail as solved (`state.u`): the published array can lag it
        // within a host step (the readout is brought up to date at its end).
        let u = hub.state.u;
        // A solve with the stepped draws fresh: a hub partition committed
        // since the last note. Between such solves the rail's own events
        // re-solve it on the draws held from the last commit, which drift
        // off where the partitions are (a cell's rail slid 10 uV an event
        // down while its charging loads' draws fell and the rail rose).
        let commits = self.stepped.hub_commits();
        let fresh = commits != self.rail_log_commits;
        self.rail_log_commits = commits;
        match self.rail_log.last_mut() {
            Some(last) if last.0 == now => last.1 = u,
            Some(_) if !(always || fresh) => {}
            _ => self.rail_log.push((now, u)),
        }
    }

    /// Drops the notes no sample at or after `t` reads: all but the last at
    /// or before it, and those after.
    pub(super) fn prune_rail_log(&mut self, t: f64) {
        let k = self.rail_log.partition_point(|&(tk, _)| tk <= t);
        if k > 1 {
            self.rail_log.drain(..k - 1);
        }
    }

    /// W2b: whether the hub rail can move between its events.
    pub(super) fn rail_moving(&self) -> bool {
        self.hub.as_ref().is_some_and(|h| h.state.cap_seg.is_some() || h.state.cell_path.is_some()) || !self.rail_fixed_between_solves() || self.rail_on_line()
    }

    /// [`PartitionSolver::catch_up_to_edit`]: the stepped partitions an edit
    /// of `triples` is about to change, brought to `now` on the switches and
    /// voltages they had (W1b rule 6, as [`Self::source_edge_at`] brings the
    /// ones a waveform edge moves). Between two whole advances every one of
    /// them stands at `now` already. Re-solved without this, a step in
    /// flight ran from its start on the edited circuit: 5 V through 1k had
    /// charged 1 uF to 1.6 V, and setting the source to 0 V there left 0 V.
    pub(super) fn catch_up_to_edit_at(&mut self, triples: &[(usize, usize, f64)], now: f64) -> Result<Vec<PartitionId>, String> {
        let mut moves = vec![false; self.voltages.len()];
        let mut ids = BTreeSet::new();
        for &(d, _, _) in triples {
            if let Some(Owner::Stepped(p)) = self.switches.get(&d).map(|s| &s.owner) {
                ids.insert(*p);
            }
        }
        for r in &self.wave.resolved {
            if moves[r.parent_node] || (self.device_kinds[r.device_index] == kinds::VOLTAGE_SOURCE && triples.iter().any(|&(d, _, _)| d == r.device_index)) {
                moves[r.child_node] = true;
            }
        }
        if moves.contains(&true) {
            ids.extend((0..self.fixed_reads.len()).filter(|&p| self.fixed_reads[p].iter().any(|&n| moves[n as usize])));
            ids.extend(self.watchers_of(&moves));
        }
        let ids: Vec<usize> = ids.into_iter().filter(|&p| self.partition_kinds[p] == PartitionKind::Stepped && self.stepped.committed(p).is_some_and(|(t, _)| t < now)).collect();
        if !ids.is_empty() {
            let drivers = Rc::clone(&self.driver_snapshot);
            let on_cc = self.stepped.catch_up_on_cc_rail(&ids, now, &drivers, &self.live_params, &self.voltages);
            self.on_error(on_cc)?;
            let result = self.stepped.catch_up(&ids, now, &drivers, &self.live_params, &self.voltages);
            self.on_error(result)?;
            let held = self.take_stepped_holds();
            self.on_error(held)?;
        }
        Ok(ids.into_iter().map(|p| PartitionId(p as u32)).collect())
    }

    /// The partitions watching a chip's read pin against a threshold that
    /// follows one of the nodes `moved` marks.
    fn watchers_of(&self, moved: &[bool]) -> Vec<usize> {
        let mut out = Vec::new();
        for (_, ic) in self.ics.iter() {
            for (i, pin) in ic.logic.iter().enumerate() {
                if let (true, Some((p, _))) = (partition::is_watched_read_pin(ic, i) && digital::ne555::threshold_nodes(ic, i).any(|n| moved[n]), self.local_index[pin.node]) {
                    out.push(p);
                }
            }
        }
        out
    }

    /// Schedules the readers' crossings again on every running ramp or sine
    /// but source `but`'s whose node, or another pin of whose reader, is among
    /// those `moved` marks: the crossings scheduled so far are for the
    /// voltages before.
    fn rewatch_ramps(&mut self, moved: &[bool], but: Option<usize>, now: f64) {
        for w in 0..self.wave.sources.len() {
            if !self.wave.sources[w].moving() || but == Some(w) {
                continue;
            }
            let stale = self.wave_entries[w].iter().any(|&k| {
                let node = self.wave.resolved[k as usize].child_node;
                self.node_ic_readers[node].iter().any(|&d| {
                    moved[node] || self.ic_position.get(d as usize).filter(|&&p| p != u32::MAX).is_some_and(|&p| {
                        let ic = &self.ics[p as usize].1;
                        moved[ic.vcc.node] || moved[ic.gnd.node] || ic.logic.iter().any(|pin| moved[pin.node])
                    })
                })
            });
            if stale {
                Rc::make_mut(&mut self.wave).sources[w].watch_gen += 1;
                self.schedule_ramp_watches(w, now);
            }
        }
    }

    /// W2c, live V (ruling R57 D12 (a)): a `voltage_source`'s new `V` as a
    /// source edge at `now`. Every node the source fixes, and every node a
    /// source stacked on it fixes, takes its new value in the published array
    /// and the static solver's; what reads one re-solves as at any edge: the
    /// partitions whose stamps read it, the ICs reading it (and, for a
    /// supply, the partitions watching their read pins), the rule-2a
    /// capacitors on it (re-aimed), the rail when it is a direct node. Every
    /// slow device is visited again at the settle, as at load, and the
    /// cold-device span is re-derived (`rederive_cold`). The window rolls all
    /// of it back with the instant (the forest's values with `w_wave`).
    pub(super) fn source_params_at(&mut self, triples: &[(usize, usize, f64)], now: f64) -> Result<(Vec<PartitionId>, Vec<DeviceId>), String> {
        let edited: Vec<(usize, f64)> = triples.iter().filter(|&&(d, p, _)| p == 0 && self.device_kinds.get(d) == Some(&kinds::VOLTAGE_SOURCE)).map(|&(d, _, v)| (d, v)).collect();
        if edited.is_empty() {
            return Ok((Vec::new(), Vec::new()));
        }
        self.host_edit = true;
        {
            let wave = Rc::make_mut(&mut self.wave);
            for &(d, v) in &edited {
                wave.constant[d] = v;
            }
        }
        // The solvers read a node a generator moves off their own handle on
        // the sources: without this they kept the old `V` in series with it
        // until its next corner.
        self.sync_ramps();
        let node_count = self.voltages.len();
        let mut moved = vec![false; node_count];
        let mut changed: Vec<usize> = Vec::new();
        let resolved = self.wave.resolved.clone();
        for r in &resolved {
            if !(edited.iter().any(|&(d, _)| d == r.device_index) || moved[r.parent_node]) {
                continue;
            }
            let v = self.wave.source_value(r.device_index, now);
            let parent = self.voltages[r.parent_node];
            let value = if r.parent_is_pos { parent - v } else { parent + v };
            let node = r.child_node;
            if value.to_bits() != self.voltages[node].to_bits() {
                self.write_boundary(node, value);
                self.static_solver.set_boundary(node, value);
                moved[node] = true;
                changed.push(node);
            }
        }
        let mut dirty: Vec<PartitionId> = Vec::new();
        let mut readers: Vec<DeviceId> = Vec::new();
        self.sync_static_fixed();
        if !changed.is_empty() {
            self.rejudge_const_power();
            // The caches hold every constant fixed node as it was at load.
            self.closed_form.bump_boundary_epoch();
            // Rule-2a capacitors: a window that did not journal them (no live
            // node at load) does now, so the instant rolls them back.
            if !self.live_caps && self.window {
                self.w_caps.clear();
                self.w_caps.extend(self.fixed_pair_capacitors.iter().map(FixedPairCapacitor::anchor));
            }
            self.live_caps = true;
            for k in 0..self.fixed_pair_capacitors.len() {
                let (a, b) = self.fixed_pair_capacitors[k].nodes;
                if moved[a] || moved[b] {
                    let d_v = self.voltages[a] - self.voltages[b];
                    let slope = self.pair_slope(a, b);
                    self.fixed_pair_capacitors[k].reaim(now, d_v, slope);
                }
            }
            for (p, nodes) in self.fixed_reads.iter().enumerate() {
                if nodes.iter().any(|&n| moved[n as usize]) {
                    dirty.push(PartitionId(p as u32));
                    // An IC supply it holds moves: its power is decided
                    // again, as a reload decides it. (A stepped partition's
                    // seed already does: the live-V test's stepped case runs
                    // on as the reload with no change.)
                    if self.partition_kinds[p] == PartitionKind::Static {
                        self.static_solver.cold_start(p);
                    }
                }
            }
            for (node, ics) in build_ic_reader_index(&self.ics) {
                if moved[node] {
                    readers.extend(ics.into_iter().map(|d| DeviceId(d as u32)));
                }
            }
            let watchers = self.watchers_of(&moved);
            dirty.extend(watchers.into_iter().filter(|&p| matches!(self.partition_kinds[p], PartitionKind::ClosedForm | PartitionKind::Stepped)).map(|p| PartitionId(p as u32)));
            self.rewatch_ramps(&moved, None, now);
            if let Some(hub) = self.hub.as_mut() {
                if changed.iter().any(|&n| hub.direct_nodes[n]) {
                    hub.dirty = true;
                }
            }
        }
        dirty.sort_unstable();
        dirty.dedup();
        for p in &dirty {
            self.closed_form.edited(p.0 as usize);
        }
        readers.sort_unstable();
        readers.dedup();
        // Every slow device is driven afresh at the settle, as at load.
        self.slow_scratch.loaded = false;
        self.rederive_cold(now);
        let drivers = Rc::clone(&self.driver_snapshot);
        self.static_solver.set_inputs_bounded(false);
        let result = self.static_solver.resolve_dirty_into(&[], now, &drivers, &mut readers);
        self.on_error(result)?;
        let held = self.copy_in_static();
        self.on_error(held)?;
        let result = self.rail_loop(now, &drivers, &mut readers);
        self.on_error(result)?;
        let published = self.finish_publish(now);
        self.on_error(published)?;
        Ok((dirty, readers))
    }

    /// The static solver's constant fixed nodes as the forest publishes them
    /// (`StaticPartitionSolver::set_fixed_values`): after a live V set, and
    /// after its rollback, which puts the published values back.
    pub(super) fn sync_static_fixed(&mut self) {
        let values: Vec<(usize, f64)> = self.wave.resolved.iter().map(|r| (r.child_node, self.voltages[r.child_node])).collect();
        if self.static_solver.set_fixed_values(&values) {
            self.source_set = true;
        }
    }

    /// Brings every node a running ramp moves to its value at `now` in the
    /// published array and the static solver's (Rails point 7: the boundary
    /// is read at the instant of each stamp and read). Returns whether one
    /// moved.
    pub(super) fn refresh_ramps(&mut self, now: f64) -> bool {
        if !self.wave.any_ramping() {
            return false;
        }
        let mut moved = false;
        for node in 0..self.wave.ramping.len() {
            if !self.wave.ramping[node] {
                continue;
            }
            let value = self.wave.value(node, now, &self.voltages).expect("a ramping node has a value");
            if value.to_bits() != self.voltages[node].to_bits() {
                self.write_boundary(node, value);
                self.static_solver.set_boundary(node, value);
                moved = true;
            }
        }
        moved
    }

    /// Schedules, for a ramp of source `w` that starts at or runs through
    /// `now`, the instant each reader pin, power gate or 555 comparator on a
    /// node it moves crosses its threshold (Sources point 3: linear in `t`,
    /// exact, accepted only past `now + 1e-15`), 1e-9 V past it as every
    /// crossing lands. A running sine's are [`Self::schedule_sine_watches`].
    fn schedule_ramp_watches(&mut self, w: usize, now: f64) {
        if self.wave.sources[w].sine {
            self.schedule_sine_watches(w, now);
            return;
        }
        let src = &self.wave.sources[w];
        let Some(ramp) = src.ramp else { return };
        let (device, version) = (src.device, live::WATCH_BIT | src.watch_gen);
        let (t0, t1) = (ramp.t0, ramp.t0 + ramp.len);
        let (mut times, held) = self.moving_reference_watches(w, now, t1);
        for k in &self.wave_entries[w] {
            let node = self.wave.resolved[*k as usize].child_node;
            if !self.wave.ramping[node] {
                continue;
            }
            let (va, vb) = (self.wave.value(node, t0, &self.voltages).unwrap(), self.wave.value(node, t1, &self.voltages).unwrap());
            if va == vb {
                continue;
            }
            let rising = vb > va;
            for th in self.reader_thresholds(node) {
                let target = th + if rising { closed_form::CROSS_NUDGE_V } else { -closed_form::CROSS_NUDGE_V };
                let f = (target - va) / (vb - va);
                if !(f > 0.0 && f < 1.0) {
                    continue;
                }
                let t = t0 + f * (t1 - t0);
                if crate::kernel::accepts_crossing(t, now) && t < t1 {
                    times.push(t);
                }
            }
        }
        times.sort_by(f64::total_cmp);
        times.dedup();
        self.hold_watch_nodes(w, held);
        for t in times {
            self.pending_schedule.push((t, EventKind::Source { device: DeviceId(device as u32), version }));
        }
    }

    /// The crossings, from `now` to at most `until`, of a chip's inputs
    /// against thresholds that source `w` moves: a supply ramp takes a
    /// comparator's reference past an input that stands still, and past one
    /// that moves as well. Each is a root of the two's difference, landed
    /// 1e-9 V past it. An input in a stepped partition is that partition's own
    /// to watch (`ThresholdEnv`), as is a closed form's.
    ///
    /// Also returns the nodes no source moves that the roots took as standing
    /// where they are now, with their voltages.
    ///
    /// Worked out no further than where a ramp on any of them ends: that is an
    /// edge, and an edge has the other sources' crossings worked out again. A
    /// chip that a sine moves as well as a ramp is left to the sine, whose
    /// watches come a period at a time.
    fn moving_reference_watches(&self, w: usize, now: f64, until: f64) -> (Vec<f64>, Vec<(usize, f64)>) {
        let (mut times, mut held) = (Vec::new(), Vec::new());
        let moves = |n: usize| self.wave.ramping[n];
        let by_sine = |n: usize| self.wave.sine_term(n).is_some();
        // Not a clock's readers, whose thresholds stand still: there is nearly
        // always nothing here, and it is asked at every edge.
        let follows = |d: &u32| {
            self.ic_position.get(*d as usize).filter(|&&p| p != u32::MAX).is_some_and(|&p| {
                let ic = &self.ics[p as usize].1;
                digital::is_ne555(ic.kind) || moves(ic.vcc.node) || moves(ic.gnd.node)
            })
        };
        let moving = self.wave_entries[w].iter().map(|&k| self.wave.resolved[k as usize].child_node).filter(|&n| moves(n));
        let mut chips: Vec<u32> = moving.flat_map(|n| self.node_ic_readers[n].iter().copied()).filter(follows).collect();
        chips.sort_unstable();
        chips.dedup();
        let mut volts: Vec<f64> = Vec::new();
        for d in chips {
            let ic = &self.ics[self.ic_position[d as usize] as usize].1;
            let (vcc, gnd) = (ic.vcc.node, ic.gnd.node);
            let ne555 = digital::is_ne555(ic.kind);
            // Each difference to follow: the nodes it reads, and the values
            // of its thresholds at an array.
            type Levels<'a> = Box<dyn Fn(&[f64]) -> Vec<f64> + 'a>;
            let mut follow: Vec<(Vec<usize>, Levels)> = Vec::new();
            if moves(vcc) && moves(gnd) {
                let hold = self.power_hold(d as usize);
                let (lo, hi) = digital::levels::power_window(ic);
                let edges: Vec<f64> = if hold.is_free() { vec![lo, hi] } else { hold.release.map(|r| r.level).into_iter().collect() };
                follow.push((vec![vcc, gnd], Box::new(move |v| edges.iter().filter(|e| e.is_finite()).map(|e| v[vcc] - v[gnd] - e).collect())));
            }
            for (li, pin) in ic.logic.iter().enumerate() {
                let node = pin.node;
                if !partition::is_watched_read_pin(ic, li) || (ne555 && (li == digital::NE555_CV || !digital::ne555::threshold_nodes(ic, li).any(moves))) {
                    continue;
                }
                let mut nodes: Vec<usize> = if ne555 { digital::ne555::threshold_nodes(ic, li).collect() } else { vec![vcc, gnd] };
                nodes.push(node);
                let dynamic = |n: usize| self.local_index[n].is_some_and(|(p, _)| self.partition_kinds[p] != PartitionKind::Static);
                if nodes.iter().any(|&n| dynamic(n)) {
                    continue;
                }
                let levels: Levels = if ne555 {
                    Box::new(move |v| digital::ne555::pin_thresholds(ic, li, v, false, 0.0).iter().map(|t| v[node] - t.value).collect())
                } else {
                    Box::new(move |v| digital::levels::watch_thresholds(ic, &digital::power::ic_power(ic, v[vcc], v[gnd]), pin).iter().map(|t| v[node] - t).collect())
                };
                follow.push((nodes, levels));
            }
            for (nodes, levels) in follow {
                if !self.wave.sources[w].sine && nodes.iter().any(|&n| by_sine(n)) {
                    continue;
                }
                if volts.is_empty() {
                    volts.clone_from(&self.voltages);
                }
                let mut end = until;
                let mut bend = 0.0;
                for &n in &nodes {
                    if let Some((b, omega, ..)) = self.wave.sine_motion(n, now) {
                        bend += (b * omega * omega).abs();
                    } else if let Some((_, ends)) = self.wave.node_ramp(n) {
                        end = end.min(ends);
                    } else if !moves(n) && self.moves_unseen(n) {
                        held.push((n, self.voltages[n]));
                    }
                }
                let mut at = |t: f64| {
                    for &n in &nodes {
                        if let Some(v) = self.wave.value(n, t, &self.voltages) {
                            volts[n] = v;
                        }
                    }
                    levels(&volts)
                };
                let count = at(now).len();
                for k in 0..count {
                    let mut gap = |t: f64| at(t).get(k).copied().unwrap_or(f64::NAN);
                    for side in [1.0, -1.0] {
                        live::crossings(&mut |t| side * gap(t) - closed_form::CROSS_NUDGE_V, now, end, bend, &mut times);
                    }
                }
                for &n in &nodes {
                    volts[n] = self.voltages[n];
                }
            }
        }
        times.retain(|&t| crate::kernel::accepts_crossing(t, now));
        held.sort_unstable_by_key(|h| h.0);
        held.dedup_by_key(|h| h.0);
        (times, held)
    }

    /// Whether `node` can stand elsewhere later with no edge of a source on
    /// it: any node but the datum and the forest's.
    fn moves_unseen(&self, node: usize) -> bool {
        node != 0 && self.wave.fixer.get(node).is_none_or(|&k| k == u32::MAX)
    }

    /// Notes what source `w`'s crossing watches took as standing still
    /// ([`Self::rewatch_held`]).
    fn hold_watch_nodes(&mut self, w: usize, held: Vec<(usize, f64)>) {
        if self.wave.sources[w].watch_held != held {
            Rc::make_mut(&mut self.wave).sources[w].watch_held = held;
        }
    }

    /// Works a moving source's crossing watches out again where a node they
    /// took as standing still no longer does: an input on a divider that a
    /// switch or a driver has moved since.
    pub(super) fn rewatch_held(&mut self, now: f64) {
        for w in 0..self.wave.sources.len() {
            let src = &self.wave.sources[w];
            if src.moving() && src.watch_held.iter().any(|&(n, v)| self.voltages[n].to_bits() != v.to_bits()) {
                Rc::make_mut(&mut self.wave).sources[w].watch_gen += 1;
                self.schedule_ramp_watches(w, now);
            }
        }
    }

    /// Every threshold a reader of `node` crosses at (Sources point 3): the
    /// power window edges of an IC supplied from it (its release level while
    /// held), a 555's comparators, and each watched read pin's thresholds,
    /// at the present supplies.
    fn reader_thresholds(&self, node: usize) -> Vec<f64> {
        let mut thresholds = Vec::new();
        for &d in &self.node_ic_readers[node] {
            let Some(&pos) = self.ic_position.get(d as usize).filter(|&&p| p != u32::MAX) else { continue };
            let ic = &self.ics[pos as usize].1;
            let (vv, vg) = (self.voltages[ic.vcc.node], self.voltages[ic.gnd.node]);
            // An IC held off watches its release level instead of its
            // power window (W1c points 1a and 4).
            let hold = self.power_hold(d as usize);
            let (lo, hi) = digital::levels::power_window(ic);
            // A board's ceiling is infinite (P3-a): no threshold there.
            let edges: Vec<f64> = if !hold.is_free() {
                hold.release.map(|r| r.level).into_iter().collect()
            } else if hi < f64::INFINITY {
                vec![lo, hi]
            } else {
                vec![lo]
            };
            if ic.vcc.node == node && !self.wave.ramping[ic.gnd.node] {
                thresholds.extend(edges.iter().map(|e| vg + e));
            }
            if ic.gnd.node == node && !self.wave.ramping[ic.vcc.node] {
                thresholds.extend(edges.iter().map(|e| vv - e));
            }
            // A pin whose threshold moves too is `moving_reference_watches`'.
            if self.wave.ramping[ic.vcc.node] || self.wave.ramping[ic.gnd.node] {
                continue;
            }
            if digital::is_ne555(ic.kind) {
                for li in [digital::NE555_TRIG, digital::NE555_RST, digital::NE555_THR] {
                    if ic.logic[li].node == node && self.watched_from_supply(ic, li).is_none() {
                        thresholds.extend(digital::ne555::watch_thresholds(li, vv, vg).iter().map(|t| t.value));
                    }
                }
            } else {
                let power = digital::power::ic_power(ic, vv, vg);
                for (li, pin) in ic.logic.iter().enumerate() {
                    if pin.node == node && partition::is_watched_read_pin(ic, li) && self.watched_from_supply(ic, li).is_none() {
                        thresholds.extend(digital::levels::watch_thresholds(ic, &power, pin));
                    }
                }
            }
        }
        thresholds
    }

    /// W1h H3b: the crossing watches of a running sine `w` over the next
    /// period from `now`, and a watch at that span's end that schedules the
    /// next one ([`Self::ramp_crossing_at`]).
    ///
    /// Why no crossing is missed. A node the sine moves is `c + sign v(t)`,
    /// `v = offset + A sin(x)`, `x = 2 pi f (t - delay) + phase` (the solver
    /// declines any other waveform source on the sine's path, so `c` holds
    /// between events). It reaches a crossing target `T` (a threshold 1e-9 V
    /// past, in the direction of motion) exactly where `sin(x) = s`, `s = ((T
    /// - c)/sign - offset)/A`: for `|s| <= 1` every solution is `asin(s) + 2
    /// pi k` (where `sin` rises) or `pi - asin(s) + 2 pi k` (where it falls),
    /// and none otherwise. [`crate::waveform::sine_crossings`] lists every
    /// `k` whose root falls in the span `(now, until]`, from the span's own
    /// phase range, so how many crossings lie in one step, or how close two
    /// are, plays no part: each is its own event.
    ///
    /// The spans tile the run: each starts at the instant the last one ended
    /// (its re-arm watch fires at exactly `until`, and the next span is
    /// `(until, until + 1/f]`), so every root time lies in exactly one span
    /// and is listed once. Each root is then moved forward, an ulp at a time
    /// doubling, until classic's own value there is past the threshold
    /// itself, so the reader the event wakes sees the crossing whatever the
    /// rounding of `asin` and of the time (a root at 1000 s carries ulps of
    /// 1e-13 s, which at 2 pi f A is far more than the 1e-9 V margin). The
    /// move stays inside the root's monotone stretch (up to the sine's next
    /// extremum), where the value only goes further past; it is not bounded
    /// by the span, so a root a few ulps before `until` whose crossing classic
    /// reads only after it keeps its event past `until`, which the next span
    /// (listing roots after `until` only) would never list. A root whose
    /// stretch ends before the value gets past (a tangent touch of the target,
    /// `|s| = 1`, or a hump that clears it by less than the rounding) is a
    /// crossing no instant of classic's own value shows, and is dropped. The
    /// event is always after `now` (the root is, and the move only goes
    /// forward), so the kernel takes it as an ordinary later instant.
    fn schedule_sine_watches(&mut self, w: usize, now: f64) {
        let src = &self.wave.sources[w];
        let Schedule::SignalGen(g) = &src.schedule else { return };
        let g = Rc::clone(g);
        let (device, version) = (src.device, live::WATCH_BIT | src.watch_gen);
        // A sine no IC reads needs no watch, nor a span to re-arm (a stepped
        // reader reads it at each step's instant).
        let read = self.wave_entries[w].iter().any(|k| !self.node_ic_readers[self.wave.resolved[*k as usize].child_node].is_empty());
        if !read {
            return;
        }
        let until = now + 1.0 / g.params[crate::kinds::signal_gen_param::FREQUENCY];
        let (mut times, held) = self.moving_reference_watches(w, now, until);
        times.push(until);
        for k in &self.wave_entries[w] {
            let node = self.wave.resolved[*k as usize].child_node;
            let Some((sw, sign)) = self.wave.sine_term(node).filter(|&(sw, _)| sw == w) else { continue };
            let wave = Rc::clone(&self.wave);
            let value = |t: f64| wave.value(node, t, &self.voltages).expect("a sine moves the node");
            let c = value(now) - sign * wave.sources[sw].value_at(now);
            for th in self.reader_thresholds(node) {
                for node_rising in [true, false] {
                    let target = th + if node_rising { closed_form::CROSS_NUDGE_V } else { -closed_form::CROSS_NUDGE_V };
                    let rising_v = node_rising == (sign > 0.0);
                    for (t, stretch_end) in crate::waveform::sine_crossings(&g.params, now, until, (target - c) / sign, rising_v) {
                        let past = |t: f64| if node_rising { value(t) > th } else { value(t) < th };
                        let mut at = t;
                        let mut step = at.abs().max(f64::MIN_POSITIVE) * f64::EPSILON;
                        let mut found = past(at);
                        while !found && at < stretch_end {
                            at = (at + step).min(stretch_end);
                            step *= 2.0;
                            found = past(at);
                        }
                        if found {
                            times.push(at);
                        }
                    }
                }
            }
        }
        times.sort_by(f64::total_cmp);
        times.dedup();
        Rc::make_mut(&mut self.wave).sources[w].watch_until = until;
        self.hold_watch_nodes(w, held);
        for t in times {
            self.pending_schedule.push((t, EventKind::Source { device: DeviceId(device as u32), version }));
        }
    }

    /// A reader's threshold crossing on a running ramp: the ramp's nodes are
    /// published at `now` and every IC reading them is evaluated.
    pub(super) fn ramp_crossing_at(&mut self, device: usize, now: f64) -> Result<(Vec<PartitionId>, Vec<DeviceId>), String> {
        self.written.clear();
        let w = self.wave.wave_of[device] as usize;
        let mut readers = Vec::new();
        // A running sine's span ends here: its next one is scheduled.
        if self.wave.sources[w].sine && now >= self.wave.sources[w].watch_until {
            self.schedule_sine_watches(w, now);
        }
        let drivers = Rc::clone(&self.driver_snapshot);
        // A chip the ramp powers up or down starts or stops driving here with
        // no driver committed: each partition it drives catches up to here as
        // the chip stood, as to an edge, and re-solves from here.
        let turned = self.partitions_ramp_power_turns(now);
        if !turned.is_empty() {
            let on_cc = self.stepped.catch_up_on_cc_rail(&turned, now, &drivers, &self.live_params, &self.voltages);
            self.on_error(on_cc)?;
            let result = self.stepped.catch_up(&turned, now, &drivers, &self.live_params, &self.voltages);
            self.on_error(result)?;
            let held = self.take_stepped_holds();
            self.on_error(held)?;
        }
        self.refresh_ramps(now);
        for k in self.wave_entries[w].clone() {
            let node = self.wave.resolved[k as usize].child_node;
            readers.extend(self.node_ic_readers[node].iter().map(|&d| DeviceId(d)));
        }
        self.static_solver.set_inputs_bounded(false);
        let result = self.static_solver.resolve_dirty_into(&[], now, &drivers, &mut readers);
        self.on_error(result)?;
        let held = self.copy_in_static();
        self.on_error(held)?;
        let published = self.finish_publish(now);
        self.on_error(published)?;
        Ok((turned.into_iter().map(|p| PartitionId(p as u32)).collect(), readers))
    }

    /// The stepped partitions driven by a chip whose supply a running ramp
    /// takes across an edge of its power window between the published
    /// instant and `now`.
    fn partitions_ramp_power_turns(&self, now: f64) -> Vec<usize> {
        let mut turned = Vec::new();
        for (_, ic) in &self.ics {
            let supply = [ic.vcc.node, ic.gnd.node];
            if !supply.iter().any(|&n| self.wave.ramping[n]) {
                continue;
            }
            let was = supply.map(|n| self.voltages[n]);
            let is = supply.map(|n| self.wave.value(n, now, &self.voltages).unwrap_or(self.voltages[n]));
            if digital::power::powered(ic, was[0], was[1]) != digital::power::powered(ic, is[0], is[1]) {
                let parts = ic.logic.iter().filter_map(|pin| self.local_index[pin.node]).map(|(p, _)| p);
                turned.extend(parts.filter(|&p| self.partition_kinds[p] == PartitionKind::Stepped));
            }
        }
        turned.sort_unstable();
        turned.dedup();
        turned
    }

    /// Every waveform source's digital slot (Readouts: never `NaN`).
    pub(super) fn wave_slots(&self, out: &mut Vec<(usize, f64)>) {
        for src in &self.wave.sources {
            if let Some(slot) = src.slot {
                out.push((slot, src.slot_value));
            }
        }
    }

    /// One device's state (C ABI, `bo_engine_device_state`), projected to
    /// `now` without committing anything.
    pub(super) fn hub_device_state(&self, device: usize, now: f64, out: &mut Vec<f64>) -> Option<usize> {
        out.clear();
        let program_kind = self.device_kinds.get(device).copied()?;
        if program_kind == kinds::BENCH_PSU {
            if let Some(hub) = self.hub.as_ref().filter(|h| h.device == device) {
                out.push(hub.state.reg.code());
            } else if let Some(ex) = self.exact.as_ref().filter(|h| h.device == device) {
                out.push(ex.reg.code());
            }
            return Some(out.len());
        }
        if program_kind != kinds::BATTERY_PACK {
            return None;
        }
        let (model, state) = if let Some(hub) = self.hub.as_ref().filter(|h| h.device == device) {
            let m = hub.battery()?;
            (m, cell_soc_after(m, &hub.state, now - hub.state.t_last))
        } else if let Some(ex) = self.exact.as_ref().filter(|h| h.device == device) {
            let HubKind::Battery(m) = &ex.kind else { return None };
            (m, m.advance(&ex.battery, ex.held * (now - ex.t_last).max(0.0)).state)
        } else {
            return None;
        };
        let soc = state.soc;
        out.extend([soc, model.emf(soc), model.resistance(soc), model.capacity_coulombs() * soc, state.discharged, state.rejected]);
        Some(out.len())
    }

    // ---- exact mode (Rails point 9) -------------------------------------

    /// Hands the partition solvers exact mode's source stamp from the hub's
    /// present state.
    pub(super) fn push_exact_stamp(&mut self) {
        let stamp = self.exact.as_ref().map(|e| e.stamp());
        self.static_solver.set_exact(stamp);
        self.stepped.set_exact(stamp);
        if let Some(e) = self.exact.as_ref() {
            self.stepped.set_cell_state(e.battery);
        }
    }

    /// After a publish in exact mode: SoC advances with the committed current
    /// and the regime rules run on the solved rail and draw; a transition
    /// re-solves the rail's partition at once.
    fn exact_after_publish(&mut self, now: f64, drivers: &[Driver], readers: &mut Vec<DeviceId>) -> Result<(), String> {
        self.drain_contributions();
        self.exact_resolve_held(now, drivers, readers)?;
        let (node, p) = {
            let e = self.exact.as_ref().unwrap();
            (e.node, e.partition)
        };
        // Only a call that solved or committed the rail's partition is a
        // committed step; it is at the partition's own instant. A stepped
        // partition's seed counts even where no step has landed since the
        // last: at load it is the only solve, and a discharged rail
        // capacitor's draw there is the demand that puts a PSU in CC (Rails
        // point 5), which the first step would otherwise meet in CV, charging
        // the capacitor to the setpoint at once.
        let solved = std::mem::take(&mut self.exact_solved);
        let at = match self.partition_kinds[p] {
            PartitionKind::Static => solved.then_some(now),
            _ => self.stepped.committed(p).map(|(t, _)| t).filter(|&t| solved || t > self.exact.as_ref().unwrap().t_last),
        };
        let Some(at) = at else { return self.plan_deferred(drivers) };
        if at == now {
            self.exact_retry_stepped(p, now, drivers, readers)?;
        }
        let u = self.voltages[node];
        let draw = -self.exact_hub_current();
        let caps_leaving = match self.exact.as_ref().map(|e| (&e.kind, e.reg)) {
            Some((HubKind::Psu { .. }, Regime::Cv)) => self.exact_rail_cap_current(),
            _ => 0.0,
        };
        let e = self.exact.as_mut().unwrap();
        if let HubKind::Battery(m) = &e.kind {
            // Each committed step with its own charge: a call that caught the
            // partition up to an event and then re-solved it there publishes
            // the re-solve's current, which is the draw only from the event
            // on, and the next step charges that.
            #[cfg(test)]
            let mut call = Vec::new();
            for (t, q) in self.stepped.take_bills() {
                debug_assert!(t > e.t_last, "a battery step charged twice: {t} after {}", e.t_last);
                e.battery = m.advance(&e.battery, q).state;
                e.t_last = t;
                #[cfg(test)]
                call.push((t, q));
            }
            #[cfg(test)]
            self.bill_log.push(call);
            debug_assert_eq!(e.t_last, at, "every committed battery step is charged");
            debug_assert_eq!(self.stepped.exact_stamp(), Some(e.stamp()), "the call restamped each step from the SoC charged here");
        }
        e.t_last = at;
        e.held = draw;
        // Ruling R116 (2), decline-only: a supply in CV whose current at a
        // committed step sinks past `BACK_DRIVE_SINK_A` fails the instant,
        // judged where the CC entry is (the step's own draw), less what the
        // rail capacitors push into it: a CC exit's cut leaves a capacitor
        // a step's overshoot past the setpoint (corpus 47: 10 uV on 100 uF,
        // 0.1 A for the next 10 ns step), which CV pulls back, no back-drive.
        if let (&HubKind::Psu { v, .. }, Regime::Cv) = (&e.kind, e.reg) {
            let dir = direction(v);
            let delivered = dir * draw - (dir * caps_leaving).min(0.0);
            if delivered < -(super::BACK_DRIVE_SINK_A + rails::REACHED_REL) {
                return Err(super::back_drive_message(e.device, -delivered, now));
            }
        }
        let mut transition = false;
        let mut entered = None;
        if let HubKind::Psu { v, i_limit } = e.kind {
            let dir = direction(v);
            // The entry is point 5's: over the limit, unless the CC solution
            // reaches the setpoint (the compliance clamp). The partition
            // holds no CC candidate, so the entry is tried: while the draw
            // rises with the rail, the CC solution is past the setpoint
            // exactly when the draw at it is within the limit in the PSU's
            // own direction, so a draw past the limit against it (a source
            // back-feeding the rail) keeps CV without a solve, as in classic
            // and default mode (FXH, W1gV4's bug B: entering on `|draw|` held
            // a 5 V PSU at the 9.9 V CC solution, and with a rail capacitor
            // alternated CC and CV each step). A draw over the limit is
            // re-solved in CC below, and kept only if that solution is short
            // of the setpoint.
            let next = match e.reg {
                Regime::Cv if dir * draw > i_limit => Regime::Cc,
                Regime::Cc if dir * u >= v.abs() => Regime::Cv,
                r => r,
            };
            if next != e.reg {
                if next == Regime::Cc {
                    entered = Some((v, i_limit));
                }
                e.reg = next;
                transition = true;
            }
        }
        self.push_exact_stamp();
        if transition {
            // A stepped rail partition's CC solve runs no hold procedure, so
            // where a chip's draw takes the rail across its power edge its
            // Newton can fail outright (the chip on above the edge, off
            // below): the entry's search then reads the draw curve from the
            // CV state by its trials, whose rail is held, and places the
            // operating point or the landing itself.
            let mut searched = false;
            match (entered, self.partition_kinds[p]) {
                (Some((v, i_limit)), kind) if kind != PartitionKind::Static => {
                    let before = (self.snapshot(), self.dynamic_snapshot());
                    let mut cc_readers = Vec::new();
                    match self.exact_resolve(p, now, drivers, &mut cc_readers) {
                        Ok(()) => readers.extend(cc_readers),
                        Err(err) => {
                            self.exact_restore(before)?;
                            self.exact_cc_entry(p, now, drivers, readers, v, i_limit, Some(err))?;
                            searched = true;
                        }
                    }
                }
                _ => self.exact_resolve(p, now, drivers, readers)?,
            }
            // A CC exit whose CV draw is past the limit was no exit: the CC
            // solution passed the setpoint only on another power state's
            // draw (a chip powered only inside its window draws nothing past
            // it), and CV there delivers past the limit. It re-enters at once
            // (ruling G's operating point), as default mode's rail loop does
            // at its next pass; left in CV, nothing re-solved the rail's
            // partition (cold 267 tpl 2: a 74LS00 sinking 114.8 mA from a
            // 62.7 mA PSU through every clock-low phase).
            // A static rail partition only, as the search: a stepped one's
            // CV draw just after its exit is its rail capacitors' current at
            // the step (the EX1 fixtures re-entered CC for a step on it).
            let entered = entered.or_else(|| {
                let e = self.exact.as_ref().unwrap();
                match (&e.kind, e.reg) {
                    (&HubKind::Psu { v, i_limit }, Regime::Cv) if self.partition_kinds[p] == PartitionKind::Static && direction(v) * -self.exact_hub_current() > i_limit => Some((v, i_limit)),
                    _ => None,
                }
            });
            if let Some((v, i_limit)) = entered.filter(|_| !searched) {
                let e = self.exact.as_mut().unwrap();
                if e.reg == Regime::Cv {
                    e.reg = Regime::Cc;
                    self.push_exact_stamp();
                    self.exact_resolve(p, now, drivers, readers)?;
                }
                self.exact_cc_entry(p, now, drivers, readers, v, i_limit, None)?;
            }
            // The clamp, for a draw that does not rise with the rail: an IC
            // powers off past its window and draws nothing there, so the CC
            // solution can be the node shunt's, far past the setpoint
            // (W1gV4's cold seed 839: a 555 on `{6.85 V, 23 mA}`, 2.3e10 V
            // every other step). That is no current limit: CV again, at once.
            let e = self.exact.as_mut().unwrap();
            if let (&HubKind::Psu { v, .. }, Regime::Cc) = (&e.kind, e.reg) {
                if compliance_keeps_cv(self.voltages[node], v) {
                    e.reg = Regime::Cv;
                    self.push_exact_stamp();
                    self.exact_resolve(p, now, drivers, readers)?;
                }
            }
            // A landing holds every chip at its edge; where several were held
            // at this instant, each that carries itself with the rest held
            // is freed at once (REFV's probe T1b: an innocent 74LS00 beside
            // 471 tpl 2's culprit; a static partition frees and lands them
            // all together at each of its retries, so a later retry never
            // sees it held from before).
            if let (&HubKind::Psu { v, i_limit }, true) = (&self.exact.as_ref().unwrap().kind, self.holds_active > 1) {
                let fresh: Vec<(usize, digital::power::PowerHold, f64)> = self
                    .ics
                    .iter()
                    .filter_map(|(d, ic)| {
                        let hold = self.power_hold(*d);
                        (hold.kind == digital::power::HoldKind::Off && hold.release.is_some_and(|r| r.since == now)).then(|| (*d, hold, hold::supply(ic, &self.voltages)))
                    })
                    .collect();
                if fresh.len() > 1 {
                    self.exact_retry_each(p, now, drivers, readers, &fresh, v, i_limit)?;
                }
            }
            let e = self.exact.as_mut().unwrap();
            e.held = 0.0;
            let draw = -self.exact_hub_current();
            self.exact.as_mut().unwrap().held = draw;
        }
        self.plan_deferred(drivers)
    }

    /// Ruling R106 (a): a stepped partition whose step from `now` held a
    /// chip off at its start (W1c point 1a, `stepped::hold_around` at the
    /// floor) leaves its trial pending with the hold already in the table,
    /// while the solution it published at `now` is the one before: the
    /// chip unpowered, its outputs at their powered solution, KCL broken at
    /// every sample until the step commits (the CC ramp's `1y` at 3.599 V
    /// and its LED lit with the chip held off). Each such partition is
    /// re-solved at `now` under the table, as at any power change, so its
    /// outputs (on its own nodes: `partition::build` joins an IC's
    /// output-capable pins with its free supply) take the unpowered
    /// solution there. Its next plan meets the chip held and takes no hold
    /// for it, so the loop ends; it is bounded all the same.
    fn exact_resolve_held(&mut self, now: f64, drivers: &[Driver], readers: &mut Vec<DeviceId>) -> Result<(), String> {
        for _ in 0..4 {
            let held = self.stepped.held_at(now);
            if held.is_empty() {
                break;
            }
            for q in held {
                self.exact_resolve(q, now, drivers, readers)?;
            }
        }
        Ok(())
    }

    /// Re-solves the exact hub's partition `p` at `now` after its source's
    /// stamp changed (a regime transition).
    fn exact_resolve(&mut self, p: usize, now: f64, drivers: &[Driver], readers: &mut Vec<DeviceId>) -> Result<(), String> {
        let id = [PartitionId(p as u32)];
        match self.partition_kinds[p] {
            PartitionKind::Static => {
                self.static_solver.set_inputs_bounded(false);
                self.static_solver.resolve_dirty_into(&id, now, drivers, readers)?;
                self.copy_in_static()?;
            }
            _ => {
                self.begin_dynamic_writes_list(&[p]);
                let pre = Rc::clone(&self.driver_snapshot);
                readers.extend(self.stepped.resolve_dirty(&[p], now, &pre, drivers, &self.live_params, &mut self.voltages, &mut self.currents)?);
                self.end_dynamic_writes();
                self.take_stepped_holds()?;
            }
        }
        Ok(())
    }

    /// Exact mode's CC entry (Rails point 5, ruling G), right after the
    /// entry's CC solve: the operating point is the highest at or below the
    /// setpoint, in the PSU's direction, where the draw meets the limit, as
    /// `rails::cc_entry_rail` finds it on the rail's scalar draw. The CC
    /// Newton from the CV solution can settle past the setpoint on a chip's
    /// unpowered draw, or below a higher root across a power edge (defect
    /// G: exact mode, the fine reference, held CV at 72 mA against a 50 mA
    /// limit too). So its solution stands only when no free rail IC's power
    /// edge lies between it and the setpoint; otherwise the draw curve is
    /// read by trial solves of the rail's partition with the rail held at a
    /// trial voltage (the CV stamp there), walked down from the setpoint one
    /// segment between edges at a time as `cc_entry_rail` walks it: the
    /// segment holding the root is solved there, the CC solve then seeded
    /// from the trial at it; an edge where the draw falls within the limit
    /// only across it puts its ICs to the hold procedure (W1c point 1a) in
    /// the CC solve. A search that keeps the Newton's root puts every piece
    /// of state back as it was, bit for bit. A stepped rail partition is
    /// searched the same way, each trial a re-solve at the instant (its
    /// step restarts there, as at any regime transition), and a landing on
    /// it runs the hold procedure on the owner's table
    /// (`Self::exact_edge_hold`), which a stepped partition has no copy of:
    /// left unsearched, a 74LS00 sourcing into a clock's low phase held CV
    /// at 147 mA on a 107 mA PSU (cold 789 tpl 3) where the landing holds it
    /// off at 27 mA. `newton` is the entry's CC solve's failure when it had
    /// none (a stepped partition's, the state the CV one): every rail at or
    /// below the setpoint is searched, and a search that places nothing
    /// fails with it.
    /// W3X3: an `exact_cc_entry` search point that is no chip's power edge.
    const NO_CHIP: usize = usize::MAX;

    #[allow(clippy::too_many_arguments)]
    fn exact_cc_entry(&mut self, p: usize, now: f64, drivers: &[Driver], readers: &mut Vec<DeviceId>, v: f64, i_limit: f64, newton: Option<String>) -> Result<(), String> {
        let stepped = self.partition_kinds[p] != PartitionKind::Static;
        let (node, local) = {
            let e = self.exact.as_ref().unwrap();
            (e.node, e.local)
        };
        let dir = direction(v);
        let top = v.abs();
        let w_cc = dir * self.voltages[node];
        let floor = if w_cc <= top && newton.is_none() { w_cc } else { f64::NEG_INFINITY };
        // Each free IC with one supply pin on the rail: its window's edges as
        // rails, the other pin read where it stands.
        let mut edges: Vec<(f64, usize)> = Vec::new();
        for (d, ic) in &self.ics {
            if ic.vcc.open || ic.gnd.open || !self.power_hold(*d).is_free() {
                continue;
            }
            let (lo, hi) = (ic.vcc_min * 0.9, ic.vcc_max * 1.1);
            let rails = match (ic.vcc.node == node, ic.gnd.node == node) {
                (true, false) => [self.voltages[ic.gnd.node] + lo, self.voltages[ic.gnd.node] + hi],
                (false, true) => [self.voltages[ic.vcc.node] - hi, self.voltages[ic.vcc.node] - lo],
                _ => continue,
            };
            // A board's ceiling is infinite (P3-a): no rail there.
            edges.extend(rails.iter().filter(|u| u.is_finite()).map(|&u| (dir * u, *d)).filter(|&(w, _)| w <= top && w > floor));
        }
        // W3X3: a dc-dc converter's input edges (`Dcdc::input_edges`) as
        // rails, its return read where it stands and any series drop to it
        // left out: points for the search to bracket the CC root across, not
        // landings (`NO_CHIP`). Its constant-power draw falls as the rail
        // rises, so the Newton from the setpoint reaches the unstable root
        // above it, and the operating point sits under one of these.
        if stepped {
            if let Some(set) = self.stepped.shape_of(p).and_then(|s| s.kernels.as_deref()) {
                for (ip, ret, w) in set.dcdc_input_edges() {
                    if ip == ret || ret == node {
                        continue;
                    }
                    let u = dir * (self.voltages[ret] + w);
                    if u.is_finite() && u <= top && u > floor {
                        edges.push((u, Self::NO_CHIP));
                    }
                }
            }
        }
        if edges.is_empty() && floor > f64::NEG_INFINITY {
            return Ok(());
        }
        edges.sort_unstable_by(|a, b| b.0.total_cmp(&a.0));
        let checkpoint = (self.snapshot(), self.dynamic_snapshot());
        // The draw's excess over the limit, in the PSU's direction, with the
        // rail held at `dir w`; `None` when the trial fails to solve. Each
        // trial publishes, so the devices reading what any trial moved are
        // collected: a search that keeps a trial's solution as its seed
        // hands them all on, the final solve moving them only from there.
        // W3X5: each trial reads the draw from the entry's regimes. A trial
        // is a seed at the instant, which selects the regimes of the kinds
        // with per-solve active sets (`seed_active_sets`) and commits them,
        // so a regime one trial took would hold for the next: the converter
        // a trial under its series drop turned OFF (UVLO, whose turn-on
        // `vinMin` the core's hysteresis puts over the rail's whole
        // dropout band) read no draw at every later trial, the search's
        // root was the CV state's, and the PSU held CV past its limit.
        let regimes = if stepped { self.stepped.kernel_regimes(p) } else { None };
        let mut moved = Vec::new();
        let excess = |this: &mut Self, w: f64, moved: &mut Vec<DeviceId>| -> Option<f64> {
            let stamp = Some(ExactStamp { partition: p, local, kind: ExactKind::Row { value: dir * w, psu: false } });
            if let Some(r) = &regimes {
                this.stepped.restore_kernel_regimes(p, r);
            }
            if stepped {
                this.stepped.set_exact(stamp);
            } else {
                this.static_solver.set_exact(stamp);
            }
            this.static_solver.trial = true;
            let solved = this.exact_resolve(p, now, drivers, moved);
            this.static_solver.trial = false;
            solved.ok().map(|()| dir * this.exact_rail_draw() - i_limit)
        };
        enum Found {
            Root(f64, f64),
            Edge(Vec<usize>, f64),
            Below(f64),
        }
        let mut hi = top;
        let mut found = None;
        let mut failed = false;
        let mut k = 0;
        while k < edges.len() {
            let e = edges[k].0;
            let mut devices = Vec::new();
            while k < edges.len() && edges[k].0 == e {
                devices.push(edges[k].1);
                k += 1;
            }
            let d = 2.0 * rails::REACHED_REL * e.abs().max(1.0);
            let (up, dn) = (e + d, e - d);
            if up < hi {
                match excess(self, up, &mut moved) {
                    Some(x) if x <= 0.0 => {
                        found = Some(Found::Root(up, hi));
                        break;
                    }
                    Some(_) => {}
                    None => {
                        failed = true;
                        break;
                    }
                }
            }
            // The CC solution within the edge's own band, under it: its
            // root is what `dn` reads, and nothing above it is one.
            if dn <= floor {
                break;
            }
            match excess(self, dn, &mut moved) {
                // A converter's edge holds no chip: the root is between.
                Some(x) if x <= 0.0 && devices.iter().all(|&d| d == Self::NO_CHIP) => {
                    found = Some(Found::Root(dn, hi));
                    break;
                }
                Some(x) if x <= 0.0 => {
                    found = Some(Found::Edge(devices, dn));
                    break;
                }
                Some(_) => hi = dn,
                None => {
                    failed = true;
                    break;
                }
            }
        }
        if failed {
            return self.exact_unplaced(checkpoint, newton);
        }
        if found.is_none() && floor == f64::NEG_INFINITY {
            found = Some(Found::Below(hi));
        }
        match found {
            Some(Found::Root(w_in, w_out)) => {
                // The segment's root by the Illinois method on the trials'
                // excess; the CC solve from the last trial polishes it.
                let (mut a, mut b) = (w_in, w_out);
                let (Some(mut fa), Some(mut fb)) = (excess(self, a, &mut moved), excess(self, b, &mut moved)) else { return self.exact_unplaced(checkpoint, newton) };
                let mut side = 0;
                for _ in 0..100 {
                    if (b - a).abs() <= rails::RAIL_NEWTON_TOL * a.abs().max(1.0) || fa == 0.0 {
                        break;
                    }
                    let c = if fb != fa { b - fb * (b - a) / (fb - fa) } else { 0.5 * (a + b) };
                    let c = if c > a.min(b) && c < a.max(b) { c } else { 0.5 * (a + b) };
                    let Some(fc) = excess(self, c, &mut moved) else { return self.exact_unplaced(checkpoint, newton) };
                    if fc <= 0.0 {
                        (a, fa) = (c, fc);
                        if side == -1 {
                            fb *= 0.5;
                        }
                        side = -1;
                    } else {
                        (b, fb) = (c, fc);
                        if side == 1 {
                            fa *= 0.5;
                        }
                        side = 1;
                    }
                }
                // W3X5: a walk that closed on a jump, not a root: the draw
                // leaps across one regime device's boundary (a converter's
                // UVLO turn-off, the legacy part drawing constant power
                // down to it and nothing under it), so no rail carries the
                // limit in either regime. Behind no capacitance that is a
                // cycle with no time scale (on at the setpoint, CC
                // collapses the rail, off at the turn-off, CV again at
                // once); its Filippov average is the two-state slide (R113,
                // W3-G2's hold): the device held on its boundary between
                // the regime above it and the one below, the duty weighting
                // them where the draw is the limit (each solve after fits
                // it so the boundary distance is 0).
                if stepped && (b - a).abs() <= rails::RAIL_NEWTON_TOL * a.abs().max(1.0) && fa < 0.0 && fb > 0.0 && fb - fa > 1e-9 + 1e-3 * i_limit {
                    // The walk's own ends carry its halved excesses: both are
                    // read afresh. At the edge both regimes can solve (a
                    // series drop to the part puts its input on either side
                    // of the threshold by its own draw), so the side each
                    // trial took is read from its excess, not its rail.
                    let ends = [a, b].map(|w| excess(self, w, &mut moved).and_then(|x| Some((x, self.stepped.kernel_devices(p)?))));
                    if let [Some(e0), Some(e1)] = ends {
                        let ((f_on, on), (f_off, off)) = if e0.0 > e1.0 { (e0, e1) } else { (e1, e0) };
                        let flips: Vec<(u32, u8, u8)> = on.iter().zip(&off).filter(|(u, d)| u.0 == d.0 && u.1.regime != d.1.regime).map(|(u, d)| (u.0, u.1.regime, d.1.regime)).collect();
                        // The slide's solve starts from the part running, clear
                        // of the edge: from it OFF, the law's draw and slope at
                        // the iterate are 0, and the CC Newton took the node
                        // shunt's root at 1e11 V.
                        let w_on = a.max(b) + 0.05 * a.abs().max(1.0);
                        if let ([(device, regime, to)], true) = (&flips[..], f_on > 0.0 && f_off < 0.0) {
                            let (device, regime, to) = (*device, *regime, *to);
                            let seeded = excess(self, w_on, &mut moved).is_some() && self.stepped.kernel_devices(p).is_some_and(|k| k.iter().any(|d| d.0 == device && d.1.regime == regime));
                            if seeded {
                                // W3X6: the slide's duty fitted in its own CC
                                // solve, so the device sits on its boundary
                                // (the input on the turn-off): a secant on the
                                // distance, affine in the duty behind the limit
                                // (the averaged draw is the share on's). The
                                // excesses' guess is the share at the trial
                                // rail, not at the boundary.
                                let held = |duty: f64| crate::solve::regime::Held { regime, to, duty: duty.clamp(1e-3, 1.0 - 1e-3) };
                                readers.extend(moved);
                                self.push_exact_stamp();
                                let mut dist = |this: &mut Self, duty: f64, readers: &mut Vec<DeviceId>| -> Result<f64, String> {
                                    this.stepped.hold_kernel(p, device, held(duty));
                                    this.exact_resolve(p, now, drivers, readers)?;
                                    this.stepped.kernel_distance(p, device, &this.voltages).ok_or_else(|| "exact: the slide's device left its partition".to_string())
                                };
                                let mut d0 = held(f_on / (f_on - f_off)).duty;
                                let mut g0 = dist(self, d0, readers)?;
                                let mut d1 = held(if d0 < 0.5 { d0 + 0.05 } else { d0 - 0.05 }).duty;
                                for _ in 0..20 {
                                    if g0.abs() <= 1e-9 * self.voltages[node].abs().max(1.0) {
                                        break;
                                    }
                                    let g1 = dist(self, d1, readers)?;
                                    if g1 == g0 {
                                        break;
                                    }
                                    let d2 = held(d1 - g1 * (d1 - d0) / (g1 - g0)).duty;
                                    (d0, g0, d1) = (d1, g1, d2);
                                }
                                if d0 != self.stepped.kernel_devices(p).and_then(|k| k.iter().find(|d| d.0 == device).map(|d| d.1.duty)).unwrap_or(d0) {
                                    dist(self, d0, readers)?;
                                }
                                return Ok(());
                            }
                        }
                    }
                }
                excess(self, a, &mut moved);
                readers.extend(moved);
                self.push_exact_stamp();
                self.exact_resolve(p, now, drivers, readers)
            }
            Some(Found::Edge(devices, dn)) => {
                // The hold procedure from the CC solution as the search found
                // it: a static partition's own (`edge_hold`) first, and where
                // that cannot take the landing, or for a stepped partition,
                // the owner's (`Self::exact_edge_hold`). Only one that cannot
                // take it either leaves the CC solution, and with it the
                // clamp's CV (cold 794 tpl 4 did at every clock-low phase:
                // a 555 held powered by the probe has no CC solution its
                // Newton reaches, and the PSU delivered 1.28 A in CV
                // against a 455 mA limit).
                self.exact_restore(checkpoint)?;
                if !stepped {
                    let before = (self.snapshot(), self.dynamic_snapshot());
                    let mut held_readers = Vec::new();
                    self.static_solver.edge_hold = devices.clone();
                    let held = self.exact_resolve(p, now, drivers, &mut held_readers);
                    self.static_solver.edge_hold.clear();
                    if held.is_ok() {
                        readers.extend(held_readers);
                        return Ok(());
                    }
                    self.exact_restore(before)?;
                }
                match self.exact_edge_hold(p, now, drivers, readers, &devices, dir * dn)? {
                    true => Ok(()),
                    false => self.exact_unplaced((self.snapshot(), self.dynamic_snapshot()), newton),
                }
            }
            Some(Found::Below(w)) => {
                // Below every edge with the Newton's root past the setpoint:
                // the lowest segment's root, the CC solve seeded just under
                // its top (where the last trial already holds the rail).
                let _ = w;
                readers.extend(moved);
                self.push_exact_stamp();
                self.exact_resolve(p, now, drivers, readers)
            }
            None => self.exact_unplaced(checkpoint, newton),
        }
    }

    /// A search that placed nothing: the state before it, and the entry's
    /// own CC failure when there was one.
    fn exact_unplaced(&mut self, checkpoint: ((Vec<f64>, Vec<f64>), Box<dyn std::any::Any>), newton: Option<String>) -> Result<(), String> {
        self.exact_restore(checkpoint)?;
        newton.map_or(Ok(()), Err)
    }

    /// Puts the solver back at `checkpoint` and the exact stamp at the hub's.
    fn exact_restore(&mut self, checkpoint: ((Vec<f64>, Vec<f64>), Box<dyn std::any::Any>)) -> Result<(), String> {
        self.restore(checkpoint.0);
        self.dynamic_restore(checkpoint.1);
        self.push_exact_stamp();
        Ok(())
    }

    /// Re-solves partitions `parts` of exact mode at `now`, the rail's `p`
    /// last, so it solves against the rest as they now stand.
    fn exact_resolve_set(&mut self, p: usize, mut parts: Vec<usize>, now: f64, drivers: &[Driver], readers: &mut Vec<DeviceId>) -> Result<(), String> {
        parts.sort_unstable();
        parts.dedup();
        for q in parts.into_iter().filter(|&q| q != p) {
            self.exact_resolve(q, now, drivers, readers)?;
        }
        self.exact_resolve(p, now, drivers, readers)
    }

    /// W1c point 1a on a stepped exact rail partition `p` whose CC operating
    /// point landed on the power edge of rail ICs `devices` (ruling G), the
    /// CC stamp in place: the static solver runs it inside its own Newton
    /// (`edge_hold`), a stepped partition on the owner's table. Probed held
    /// powered, the ones reading unpowered there starve themselves; probed
    /// held unpowered for the drop; then solved with them held off and the
    /// rest as they were. The landing is itself the evidence that they
    /// starve: the search read the draw past the limit just above the edge
    /// and within it at `u_dn` just below. So a powered probe that fails to
    /// solve (a chip held powered whose draw no CC Newton reaches) takes
    /// them all as starving there, their supply read at `u_dn`. A procedure
    /// that cannot take the landing (another probe that fails, or none
    /// starving) leaves the CC solution as the search found it, every piece
    /// of state back bit for bit, and returns false.
    fn exact_edge_hold(&mut self, p: usize, now: f64, drivers: &[Driver], readers: &mut Vec<DeviceId>, devices: &[usize], u_dn: f64) -> Result<bool, String> {
        let checkpoint = (self.snapshot(), self.dynamic_snapshot());
        let counts = self.hold_counts;
        let mut moved = Vec::new();
        match self.exact_edge_hold_steps(p, now, drivers, &mut moved, devices, u_dn) {
            Ok(Some(starving)) => {
                // Each held IC's episode counts, as on the rail; past the
                // guard the instant declines.
                for d in starving {
                    let episode = self.episode(d).held(now);
                    self.set_episode(d, episode)?;
                }
                readers.extend(moved);
                Ok(true)
            }
            _ => {
                self.hold_counts = counts;
                self.exact_restore(checkpoint).map(|()| false)
            }
        }
    }

    /// The steps of [`Self::exact_edge_hold`]: the ICs it held off, or `None`
    /// when none starved.
    fn exact_edge_hold_steps(&mut self, p: usize, now: f64, drivers: &[Driver], moved: &mut Vec<DeviceId>, devices: &[usize], u_dn: f64) -> Result<Option<Vec<usize>>, String> {
        let before: Vec<digital::power::PowerHold> = devices.iter().map(|&d| self.power_hold(d)).collect();
        let supply_of = |this: &Self, d: usize| hold::supply(&this.ics[this.ic_position[d] as usize].1, &this.voltages);
        let start = (self.snapshot(), self.dynamic_snapshot());
        let mut parts = Vec::new();
        for &d in devices {
            parts.extend(self.set_power_hold(d, hold::probe(true)).into_iter().map(|q| q.0 as usize));
        }
        let mut probe_moved = Vec::new();
        let starving: Vec<(usize, f64)> = if self.exact_resolve_set(p, parts, now, drivers, &mut probe_moved).is_ok() {
            moved.extend(probe_moved);
            devices
                .iter()
                .filter(|&&d| {
                    let ic = &self.ics[self.ic_position[d] as usize].1;
                    !digital::power::powered(ic, self.voltages[ic.vcc.node], self.voltages[ic.gnd.node])
                })
                .map(|&d| (d, supply_of(self, d)))
                .collect()
        } else {
            self.exact_restore(start)?;
            let node = self.exact.as_ref().unwrap().node;
            devices
                .iter()
                .map(|&d| {
                    let ic = &self.ics[self.ic_position[d] as usize].1;
                    let s = if ic.vcc.node == node { u_dn - self.voltages[ic.gnd.node] } else { self.voltages[ic.vcc.node] - u_dn };
                    (d, s)
                })
                .collect()
        };
        if starving.is_empty() {
            return Ok(None);
        }
        let mut parts = Vec::new();
        for &(d, _) in &starving {
            parts.extend(self.set_power_hold(d, hold::probe(false)).into_iter().map(|q| q.0 as usize));
        }
        self.exact_resolve_set(p, parts, now, drivers, moved)?;
        let mut parts = Vec::new();
        for (k, &d) in devices.iter().enumerate() {
            let held = match starving.iter().find(|e| e.0 == d) {
                Some(&(_, v_on)) => {
                    moved.push(DeviceId(d as u32));
                    hold::held_off(&self.ics[self.ic_position[d] as usize].1, v_on, supply_of(self, d), now)
                }
                None => before[k],
            };
            parts.extend(self.set_power_hold(d, held).into_iter().map(|q| q.0 as usize));
        }
        self.exact_resolve_set(p, parts, now, drivers, moved)?;
        Ok(Some(starving.into_iter().map(|e| e.0).collect()))
    }

    /// Ruling R51 (b) for the ICs held off on a stepped exact rail partition
    /// `p` (`Self::exact_edge_hold`, or a seed's hold, `stepped::seed_holding`;
    /// a static partition retries its own, in its solve): once per host step, or at any committed step once its
    /// supply passes its release level, a held IC is probed free with the
    /// regime rules run on the probe, the CC entry's search included. One
    /// that carries itself there (free and powered, or reading unpowered
    /// both held and free) is free again; the rest stay held, the solver
    /// back as it was bit for bit when nothing is freed (as `retry_on_rail`,
    /// a probe that asked: a stepped partition restarts its step at each
    /// re-solve), one still starving past its level held at a further one
    /// (`hold::refreshed`). Left unretried, a chip held at a clock's low
    /// phase stayed off through every later high one.
    fn exact_retry_stepped(&mut self, p: usize, now: f64, drivers: &[Driver], readers: &mut Vec<DeviceId>) -> Result<(), String> {
        use digital::power::{HoldKind, PowerHold};
        if self.holds_active == 0 {
            return Ok(());
        }
        let stat = self.partition_kinds[p] == PartitionKind::Static;
        let (node, v, i_limit) = match self.exact.as_ref() {
            Some(e) => match e.kind {
                HubKind::Psu { v, i_limit } => (e.node, v, i_limit),
                _ => return Ok(()),
            },
            None => return Ok(()),
        };
        let held: Vec<(usize, PowerHold, f64)> = self
            .ics
            .iter()
            .filter(|(_, ic)| {
                let here = |n: usize| self.partition_of_node(n).is_some_and(|q| q.0 as usize == p);
                ((ic.vcc.node == node) != (ic.gnd.node == node)) || here(ic.vcc.node) || here(ic.gnd.node)
            })
            .filter_map(|(d, ic)| {
                let was = self.power_hold(*d);
                let later = was.release.is_some_and(|r| r.since < now);
                let s_off = hold::supply(ic, &self.voltages);
                let due = self.retry_armed || was.release.is_some_and(|r| hold::passed(r, s_off));
                (was.kind == HoldKind::Off && later && due).then_some((*d, was, s_off))
            })
            .collect();
        // A static partition retries its chips itself, all together, in its
        // own solve; here only one at a time, where several are held.
        if held.is_empty() || stat && held.len() < 2 {
            return Ok(());
        }
        self.take_retry();
        if stat {
            return self.exact_retry_each(p, now, drivers, readers, &held, v, i_limit);
        }
        let checkpoint = (self.snapshot(), self.dynamic_snapshot());
        let counts = self.hold_counts;
        let mut moved = Vec::new();
        let probed = self.exact_retry_probe(p, now, drivers, &mut moved, &held, v, i_limit);
        let verdicts: Vec<(bool, PowerHold)> = held
            .iter()
            .map(|&(d, was, s_off)| {
                let ic = &self.ics[self.ic_position[d] as usize].1;
                let low = |s: f64| !digital::power::powered(ic, s, 0.0);
                match &probed {
                    Ok(Some(s_on)) => {
                        let s_on = s_on.iter().find(|e| e.0 == d).map_or(f64::NAN, |e| e.1);
                        let carried = self.power_hold(d).is_free() && !low(hold::supply(ic, &self.voltages));
                        let free = carried || low(s_off) && low(s_on);
                        let after = match was.release {
                            Some(release) if !free && hold::passed(release, s_off) && s_on.is_finite() => hold::refreshed(ic, release, s_on, s_off, now),
                            _ => was,
                        };
                        (free, after)
                    }
                    _ => (false, was),
                }
            })
            .collect();
        if verdicts.iter().all(|v| v.0) {
            for &(d, _, _) in &held {
                self.release_episode(d, now)?;
                moved.push(DeviceId(d as u32));
            }
            readers.extend(moved);
            return Ok(());
        }
        self.hold_counts = counts;
        self.exact_restore(checkpoint)?;
        if verdicts.iter().all(|v| !v.0) && held.len() > 1 {
            return self.exact_retry_each(p, now, drivers, readers, &held, v, i_limit);
        }
        let mut parts = Vec::new();
        let mut freed = false;
        for (&(d, was, _), &(free, after)) in held.iter().zip(&verdicts) {
            if free {
                self.release_episode(d, now)?;
                readers.push(DeviceId(d as u32));
                parts.extend(self.set_power_hold(d, PowerHold::FREE).into_iter().map(|q| q.0 as usize));
                freed = true;
            } else if after != was {
                // Off to Off at a further level: the same stamps, uncounted.
                self.write_power_hold(d, after);
            }
        }
        if freed {
            self.exact_resolve_set(p, parts, now, drivers, readers)?;
        }
        Ok(())
    }

    /// [`Self::exact_retry_stepped`]'s probe, one held chip at a time, the
    /// rest held (REFV's probe T1b: probed together, one chip's overload
    /// failed the probe for an innocent one held at the same edge, off for
    /// good): one free and powered after the regime rules is free again,
    /// any other probe is put back bit for bit.
    #[allow(clippy::too_many_arguments)]
    fn exact_retry_each(&mut self, p: usize, now: f64, drivers: &[Driver], readers: &mut Vec<DeviceId>, held: &[(usize, digital::power::PowerHold, f64)], v: f64, i_limit: f64) -> Result<(), String> {
        for &one in held {
            let checkpoint = (self.snapshot(), self.dynamic_snapshot());
            let counts = self.hold_counts;
            let mut moved = Vec::new();
            let probed = self.exact_retry_probe(p, now, drivers, &mut moved, &[one], v, i_limit);
            let d = one.0;
            let ic = &self.ics[self.ic_position[d] as usize].1;
            let free = matches!(probed, Ok(Some(_))) && self.power_hold(d).is_free() && digital::power::powered(ic, self.voltages[ic.vcc.node], self.voltages[ic.gnd.node]);
            if free {
                if one.1.release.is_some_and(|r| r.since == now) {
                    let episode = self.episode(d).withdrawn();
                    self.set_episode(d, episode)?;
                } else {
                    self.release_episode(d, now)?;
                }
                readers.extend(moved);
                readers.push(DeviceId(d as u32));
            } else {
                self.hold_counts = counts;
                self.exact_restore(checkpoint)?;
            }
        }
        Ok(())
    }

    /// The probe of [`Self::exact_retry_stepped`]: `held` freed, the rail's
    /// partition re-solved, and the regime rules run on it as
    /// `exact_after_publish` runs them. Each one's supply right after the
    /// free solve, before the rules moved the rail; `None` when a solve
    /// failed.
    #[allow(clippy::too_many_arguments)]
    fn exact_retry_probe(&mut self, p: usize, now: f64, drivers: &[Driver], moved: &mut Vec<DeviceId>, held: &[(usize, digital::power::PowerHold, f64)], v: f64, i_limit: f64) -> Result<Option<Vec<(usize, f64)>>, String> {
        let mut parts = Vec::new();
        for &(d, _, _) in held {
            parts.extend(self.set_power_hold(d, digital::power::PowerHold::FREE).into_iter().map(|q| q.0 as usize));
        }
        if self.exact_resolve_set(p, parts, now, drivers, moved).is_err() {
            return Ok(None);
        }
        let s_on: Vec<(usize, f64)> = held.iter().map(|&(d, _, _)| (d, hold::supply(&self.ics[self.ic_position[d] as usize].1, &self.voltages))).collect();
        let dir = direction(v);
        let node = self.exact.as_ref().unwrap().node;
        let reg = self.exact.as_ref().unwrap().reg;
        let solved = match reg {
            Regime::Cv if dir * self.exact_rail_draw() > i_limit => {
                self.exact.as_mut().unwrap().reg = Regime::Cc;
                self.push_exact_stamp();
                let mut cc = Vec::new();
                let before = (self.snapshot(), self.dynamic_snapshot());
                match self.exact_resolve(p, now, drivers, &mut cc) {
                    Ok(()) => {
                        moved.extend(cc);
                        self.exact_cc_entry(p, now, drivers, moved, v, i_limit, None)
                    }
                    Err(err) => self.exact_restore(before).and_then(|()| self.exact_cc_entry(p, now, drivers, moved, v, i_limit, Some(err))),
                }
            }
            Regime::Cc if dir * self.voltages[node] >= v.abs() => Ok(()),
            _ => Ok(()),
        };
        if solved.is_err() {
            return Ok(None);
        }
        // The compliance clamp, as after any entry or exit.
        let e = self.exact.as_ref().unwrap();
        if (e.reg == Regime::Cc && compliance_keeps_cv(self.voltages[node], v)) || (reg == Regime::Cc && dir * self.voltages[node] >= v.abs()) {
            self.exact.as_mut().unwrap().reg = Regime::Cv;
            self.push_exact_stamp();
            if self.exact_resolve(p, now, drivers, moved).is_err() {
                return Ok(None);
            }
        }
        Ok(Some(s_on))
    }

    /// Plans the battery partition's next step from the stamp just set
    /// (`SteppedSolver::set_defer`).
    fn plan_deferred(&mut self, drivers: &[Driver]) -> Result<(), String> {
        self.stepped.plan_deferred(drivers, &self.live_params, &self.voltages)
    }

    /// The exact hub's current into its `pos` from the circuit: the rail's
    /// KCL over every other element, at the published voltages.
    fn exact_hub_current(&self) -> f64 {
        let e = self.exact.as_ref().unwrap();
        match (&e.kind, e.reg) {
            (HubKind::Psu { v: vs, i_limit }, Regime::Cc) => -direction(*vs) * i_limit,
            _ => -self.exact_rail_draw(),
        }
    }

    /// The current leaving the exact rail into every other element at the
    /// published voltages: the draw, whatever the source's stamp.
    /// The rail capacitors' summed current out of the exact rail, as
    /// [`Self::exact_rail_draw`] counts it.
    fn exact_rail_cap_current(&self) -> f64 {
        let node = self.exact.as_ref().unwrap().node;
        let mut out = 0.0;
        for &(d, a, b) in &self.cap_devices {
            if a == node {
                out += self.currents[d];
            } else if b == node {
                out -= self.currents[d];
            }
        }
        out
    }

    fn exact_rail_draw(&self) -> f64 {
        let e = self.exact.as_ref().unwrap();
        let node = e.node;
        let v = &self.voltages;
        let mut leaving = static_part::NODE_RSHUNT_G * v[node];
        for kd in &self.kcl_devices {
            for &(a, b, g, inj) in &kd.contributions {
                if a == node {
                    leaving += super::contribution_current(g, inj, v[a], v[b]);
                } else if b == node {
                    leaving -= super::contribution_current(g, inj, v[a], v[b]);
                }
            }
        }
        for &(d, a, b) in &self.cap_devices {
            if a == node {
                leaving += self.currents[d];
            } else if b == node {
                leaving -= self.currents[d];
            }
        }
        for j in &self.junctions {
            if self.slow.may_have_failed() && self.slow.is_failed(j.device) {
                continue;
            }
            let i = junction_branch_current(j, v);
            if j.anode == node {
                leaving += i;
            } else if j.cathode == node {
                leaving -= i;
            }
        }
        for (pos, (d, ic)) in self.ics.iter().enumerate() {
            let power = digital::power::ic_power_held(ic, v[ic.vcc.node], v[ic.gnd.node], self.power_hold(*d));
            if !power.powered {
                continue;
            }
            for &id in &self.ic_driver_ids[pos] {
                let Some(driver) = self.driver_snapshot.get(id as usize) else { continue };
                for (target, g) in ic_driver_branches(&power, driver, ic).into_iter().flatten() {
                    let i = g * (v[driver.node] - v[target]);
                    if driver.node == node {
                        leaving += i;
                    } else if target == node {
                        leaving -= i;
                    }
                }
            }
        }
        // FLOATSRC3 item 2: a floating source on the rail (it set the hub
        // exact, `partition::classify_hub`) carries its branch current, the
        // kernel's unknown, through the rail.
        // Only where one is placed: `+ 0.0` would turn a -0.0 draw to +0.0.
        if !self.kernels.floating_sources.is_empty() {
            leaving += self.kernels.floating_current_from(node, v);
        }
        leaving
    }
}

const SORT_WINDOWS: usize = 0;
const SORT_KINKS: usize = 1;
const SORT_EDGES: usize = 2;


thread_local! {
    /// Per call site, the last list [`sort_dedup_memo`] sorted, by its bits,
    /// and what it sorted to.
    static SORTED: std::cell::RefCell<[(Vec<u64>, Vec<f64>); 3]> = const { std::cell::RefCell::new([(Vec::new(), Vec::new()), (Vec::new(), Vec::new()), (Vec::new(), Vec::new())]) };
}

/// Scan readers that read a node alike: on one supply, with the same power
/// window and levels. A board's buses put one node on many of them, and it
/// meets each level at one rail for all: `ic` is the first of them in `ics`,
/// `nodes` every logic pin's among them, once.
#[derive(Clone)]
pub(super) struct LogicGroup {
    pub(super) ic: u32,
    pub(super) nodes: Vec<usize>,
}

pub(super) fn logic_groups(ics: &[(usize, digital::IcRecord)], position: &[u32], scan: &[usize]) -> Rc<[LogicGroup]> {
    // All that `digital::power::ic_power` takes a verdict or a level from. A
    // board has a rule of its own, and its window may be its host's.
    let alike = |a: &digital::IcRecord, b: &digital::IcRecord| {
        !digital::is_mcu_board(a.kind)
            && !digital::is_mcu_board(b.kind)
            && (a.vcc.node, a.gnd.node, a.plain, a.cmos_ratio) == (b.vcc.node, b.gnd.node, b.plain, b.cmos_ratio)
            && (a.vcc_min, a.vcc_max, a.nominal) == (b.vcc_min, b.vcc_max, b.nominal)
            && (a.vil, a.vih, a.schmitt) == (b.vil, b.vih, b.schmitt)
    };
    let mut groups: Vec<LogicGroup> = Vec::new();
    for &d in scan {
        let Some(&pos) = position.get(d).filter(|&&p| p != u32::MAX) else { continue };
        let ic = &ics[pos as usize].1;
        let at = groups.iter().position(|g| alike(&ics[g.ic as usize].1, ic)).unwrap_or_else(|| {
            groups.push(LogicGroup { ic: pos, nodes: Vec::new() });
            groups.len() - 1
        });
        let nodes = &mut groups[at].nodes;
        nodes.extend(ic.logic.iter().map(|pin| pin.node));
        nodes.sort_unstable();
        nodes.dedup();
    }
    groups.into()
}

/// `v` sorted by `f64::total_cmp` and deduplicated. The rail's power edges
/// and threshold kinks are listed again at every rail pass and rail event,
/// and are nearly always the list the call before found (BAT-PERF: sorting
/// them was 2 % of a battery SAP-1): a list bit-equal to the last one at the
/// same `site` takes the last answer, which sorting it again gives to the
/// bit.
fn sort_dedup_memo(site: usize, mut v: Vec<f64>) -> Vec<f64> {
    SORTED.with(|cache| {
        let mut cache = cache.borrow_mut();
        let (key, out) = &mut cache[site];
        if key.len() == v.len() && key.iter().zip(&v).all(|(&k, x)| k == x.to_bits()) {
            v.clear();
            v.extend_from_slice(out);
            return v;
        }
        key.clear();
        key.extend(v.iter().map(|x| x.to_bits()));
        v.sort_by(f64::total_cmp);
        v.dedup();
        out.clear();
        out.extend_from_slice(&v);
        v
    })
}

/// A cell's state `dt` after its last solve (R121, R105 C2). On its coupled
/// path the rail between solves is known, `u0 + sum s phi_k`, and so is the
/// cell's own current, `(E - u) / r`, with `E` on the drain's line: the
/// charge is its integral. The draws held at the solve erred by their slope
/// times the rail's motion, which R121's cadence lets reach a millivolt (a
/// 0.1 mAh cell into 200 ohm read 0.06 W0 off the exact ODE's state of
/// charge after 1 s, 0.003 on the 10 uV band). Off the path, or with no
/// internal resistance or with an esr pole, the held draws as before.
fn cell_soc_after(m: &BatteryModel, state: &rails::RailState, dt: f64) -> crate::devices::battery::BatteryState {
    if let Some((q, _)) = cell_path_charge(m, state, dt) {
        return m.advance(&state.battery, q).state;
    }
    if let Some(q) = cell_cap_charge(m, state, dt) {
        return m.advance(&state.battery, q).state;
    }
    rails::advance_soc(m, &state.battery, state.held_i, &state.held_cf, dt)
}

/// CAPF2: a cell's charge over `dt` on its rail capacitors' segment (ruling
/// R124), the integral of its own current `(E - u) / r` with `u` on the
/// segment and `E` on the drain's line, as [`cell_path_charge`] takes it on
/// the cell's path: the capacitors' charge and every draw together, by KCL
/// at the rail. The draws held at the solve, and the capacitors' `C dq`
/// beside them, missed the draws' slope times the rail's motion along the
/// segment: board 79's last solve came while the rail still rose from the
/// 555's turn-on, the held draws stood 131 uA under where the rail took
/// them, and over its 0.1 s segment SoC kept 13 uC too much (E 18 nV high,
/// the 22 uF read 10.4 nA, 8 W0, at the next solve). `None` with no
/// segment, no internal resistance, or no time.
fn cell_cap_charge(m: &BatteryModel, state: &rails::RailState, dt: f64) -> Option<f64> {
    let seg = state.cap_seg.as_ref()?;
    let soc = state.battery.soc;
    let r = m.resistance(soc);
    if !(r > 0.0 && dt > 0.0) {
        return None;
    }
    let (t0, t1) = (state.t_last, state.t_last + dt);
    let u0 = seg.at(t0);
    let i0 = (m.emf(soc) - u0) / r;
    let du = (seg.mean(t0, t1) - u0) * dt;
    // `E` falls at the current's mean over `dt`: at its start the current
    // still carries the segment's settle (board 79's 65 mA into the 22 uF
    // at 0.16 ms), and on that line SoC kept 0.23 uC too little by 0.1 s.
    let (de, _) = rails::soc_slopes(m, soc);
    let e_dot = -de * (i0 - du / (r * dt)).max(0.0) / m.capacity_coulombs();
    let q = i0 * dt + (0.5 * e_dot * dt * dt - du) / r;
    q.is_finite().then_some(q)
}

/// [`cell_soc_after`]'s charge on the cell's coupled path, and the rail's
/// integral off where it was solved, `integral (u - u0) dt`; `None` off the
/// path (the held draws).
fn cell_path_charge(m: &BatteryModel, state: &rails::RailState, dt: f64) -> Option<(f64, f64)> {
    let soc = state.battery.soc;
    let r = m.resistance(soc);
    if let (Some((u0, modes)), true) = (state.cell_path.as_ref().and_then(|p| p.modes.as_deref().map(|modes| (p.u0, modes))), r > 0.0 && dt > 0.0) {
        if modes.esr.is_none() {
            let i0 = (m.emf(soc) - u0) / r;
            let (de, _) = rails::soc_slopes(m, soc);
            let e_dot = -de * i0.max(0.0) / m.capacity_coulombs();
            let du: f64 = modes.modes.iter().map(|&(k, s)| s * rails::phi_integral(k, dt)).sum();
            return Some((i0 * dt + (0.5 * e_dot * dt * dt - du) / r, du));
        }
    }
    None
}

/// BATRAIL7 (ruling on BATRAIL6 item 3): the stepped hub partitions' bills
/// against what their held parts put on the SoC integral. Each held part's
/// charge over the interval (`dt`, the rail `du` off where it was solved)
/// is owed to its partition's step; a step's commit bills the charge its
/// own integrator moved through the rail terminal (`SteppedSolver::
/// hub_bills`), which replaces what its held part put on SoC since the step
/// started. Returns that correction. A commit before `now` leaves the held
/// part past its end owed to the next step. Held, the cell drained what the
/// draw at the last solve drew across the whole step (a left rectangle):
/// an RC's decaying draw on a 1e-5 Ah cell drained 6.5e-6 of SoC more than
/// the cell delivered by 30 ms.
fn settle_hub_bills(state: &mut rails::RailState, bills: &[(usize, f64, f64)], dt: f64, du: f64, now: f64) -> f64 {
    let share = |d: f64, g: f64| if dt > 0.0 { d * dt + g * du } else { 0.0 };
    for &(p, d, g) in &state.held_parts {
        let q = share(d, g);
        match state.owed.iter_mut().find(|o| o.0 == p) {
            Some(o) => o.1 += q,
            None => state.owed.push((p, q)),
        }
    }
    let mut q = 0.0;
    for &(p, t1, charge) in bills {
        let past = match state.held_parts.iter().find(|h| h.0 == p) {
            Some(&(_, d, g)) if t1 < now && dt > 0.0 => share(d, g) * (now - t1.max(state.t_last)) / dt,
            _ => 0.0,
        };
        let owed = state.owed.iter().position(|o| o.0 == p).map_or(0.0, |k| state.owed.swap_remove(k).1);
        q += charge - (owed - past);
        if past != 0.0 {
            state.owed.push((p, past));
        }
    }
    q
}

/// BATRAIL8: a cell's state after [`settle_hub_bills`]'s correction `fix`. A
/// positive one drains as any draw does; a negative one hands back charge the
/// held parts drained beyond what their steps moved (a decaying draw held at
/// its start over a long step), which is no reverse current: through
/// [`BatteryModel::advance`] a primary cell would refuse it (`rejected`), and
/// a 1e-5 Ah cell under an RC stepped to 2.5 ms stops kept 6.5e-5 of SoC too
/// little by 30 ms. Never more than the cell has discharged.
fn rebill_soc(m: &BatteryModel, state: &crate::devices::battery::BatteryState, fix: f64) -> crate::devices::battery::BatteryState {
    if fix > 0.0 {
        return m.advance(state, fix).state;
    }
    let back = (-fix).min(state.discharged);
    let capacity = m.capacity_coulombs();
    if !(back > 0.0) || !(capacity > 0.0) {
        return *state;
    }
    crate::devices::battery::BatteryState { soc: (state.soc + back / capacity).min(1.0), discharged: state.discharged - back, rejected: state.rejected }
}

/// Whether `driver` of `ic` can have a branch [`PartitionedSolver::direct_at`]
/// counts, between the rail and another non-free node, whatever the IC's
/// power: a logic output's branch runs to its supply pin while high and its
/// ground pin while low ([`ic_driver_branches`]); a 555 stage, and an MCU
/// board's pull-up, is always walked. The walk itself keeps only a branch
/// between the rail and a non-free node, so walking a board whose pull-ups
/// draw nothing adds nothing: a pull-up is not tested here, which keeps the
/// logic outputs' test the one `Logic` compare it was before boards (W4AVR-7).
fn may_draw_from_rail(driver: &Driver, ic: &digital::IcRecord, rail: usize, free: &impl Fn(usize) -> bool) -> bool {
    if driver.node == 0 {
        return false;
    }
    let target = match driver.stage {
        DriverStage::Logic => match driver.committed() {
            Some(Mode::High) if !driver.open_collector => ic.vcc.node,
            Some(Mode::Low) => ic.gnd.node,
            _ => return false,
        },
        DriverStage::Ne555Out | DriverStage::Pullup | DriverStage::Ne555Dis => return true,
    };
    let a = driver.node;
    !(free(a) || free(target) || a == target) && (a == rail || target == rail)
}

/// N16 item 1 (d), a test counter of R165's reads on a stepped cell rail at
/// each first read of a rail loop's slope (N18 item 2: `rail_slope`; until
/// then at each `note_rail_slope`): `[the slope read, then each fallback to the
/// chord: the cell's segment, a closed-form hub term, a hub partition
/// `hub_draw_rate` does not read, unused here (`crossing_tests` counts its
/// fresh first reads there)]`.
#[cfg(test)]
thread_local! {
    /// N20 item 2: compute each rail slope at its rail loop (N17's eager
    /// slope), the twin a lazy run is compared with bit for bit.
    pub(crate) static RAIL_SLOPE_EAGER: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    /// N20 item 2: [`PartitionedSolver::seal_rail_slope`] off, to show what
    /// a read past those writes found (`RAIL_SLOPE_STALE` counts the reads
    /// whose slope was not the one their rail loop left).
    pub(crate) static RAIL_SLOPE_NO_SEAL: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    pub(crate) static RAIL_SLOPE_STALE: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
    /// N21 item 1 (a): how many times `fresh_supply_currents` found the slope
    /// owed and not yet read (its seal, or with the seals off its copy, the
    /// first read).
    pub(crate) static RAIL_SLOPE_FRESH_FIRST: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
    /// The slope [`PartitionedSolver::rail_end_slope`] returns in place of
    /// its own, to drive a non-finite one through the publish.
    pub(crate) static RAIL_SLOPE_POISON: std::cell::Cell<Option<f64>> = const { std::cell::Cell::new(None) };
    pub(crate) static RAIL_SLOPE_READS: std::cell::Cell<[u64; 5]> = const { std::cell::Cell::new([0; 5]) };
}

#[cfg(test)]
fn rail_slope_count(k: usize) {
    RAIL_SLOPE_READS.with(|c| {
        let mut v = c.get();
        v[k] += 1;
        c.set(v);
    });
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Hub {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.node, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.device, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.kind, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.caps, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.c_rail, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.esr_eff, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.state, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.w_state, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.contrib, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.journal, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.journaled, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.stats, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cf_hubs, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.stepped_hubs, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.reaim_cf, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rail_ics, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ic_parts, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.scan_readers, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.logic_groups, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.direct_contacts, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.direct_devices, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.direct_nodes, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.direct_junctions, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.direct_leaks, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.direct_kernels, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.dirty, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.w_dirty, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.scan_pre, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.newton_trace, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.chase_end, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.force_act, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for ExactHub {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.node, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.device, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.kind, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.partition, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.local, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.reg, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.battery, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.t_last, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.held, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.w_saved, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vcc_fed, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for DirectRamp {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.adot, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.from, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.until, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for CcCrawl {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.promoted_at, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.since, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.events, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.moved_t, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.crawling, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for LogicGroup {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ic, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.nodes, w); }
        n
    }
}
