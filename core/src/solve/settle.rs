//! W1g's half of [`PartitionedSolver`]: the settle, the slow events, the
//! reset, the records and the device state (core/README.md, "Kernel
//! semantics: thermal, failures and warnings (W1g)", points 2-17).
//!
//! `slow/*` holds the integrators and their journal and `digital::sag` the
//! `output_sag` window; this module decides when each runs, from what the
//! partitions published, and is the one place a slow change reaches a stamp
//! ([`PartitionedSolver::stamp_changed`]). Slow physics computes its own
//! currents from node voltages (point 1): nothing here reads `currents`,
//! `channels` or the source KCL.

use std::collections::HashMap;
use std::rc::Rc;

use super::stepped;
use super::static_part::{self, StampState};
use super::closed_form::DevicePin;
use super::{place_junction, DynJunction, KclDevice, PartitionedSolver};
use crate::devices::{self, led};
use crate::digital::sag::{self, Publish, SagCell, SagState};
use crate::digital::{self, power::IcPower};
use crate::drivers::Driver;
use crate::events::{DeviceId, EventKind, Mode, PartitionId};
use crate::kinds;
use crate::partition::{self, PartitionKind};
use crate::program::Program;
use crate::slow::failures::{self, FailureKind};
use crate::slow::stress::{ExpLinRate, PtcDrive, PtcParams, SegmentRate, SineRate, StepMean, StressDrive};
use crate::slow::thermal::{PowerDrive, Shutdown, ThermalConfig};
use crate::slow::{is_due, warnings, ExpLinVoltage, ExpVoltage, LatchKey, LatchRecord, SineVoltage, SlowEventKind};

/// Where a slow device's drive comes from between two publishes (point 2).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Class {
    /// A static partition: the pre-publish drive, held over the interval.
    Static,
    /// Every pin on a fixed node (no partition): as static, and published at
    /// load and when a live node moves.
    FixedPair,
    /// A closed-form partition (resistors, fuses and PTCs only): the
    /// segment's own exponential.
    ClosedForm,
    /// A stepped partition: the step's end drive, held over the step
    /// (classic's backward rule), checked at each committed step.
    Stepped,
}

/// One slow device (point 1), as loaded.
#[derive(Debug, Clone)]
pub(super) struct SlowDevice {
    /// Its slow key: the index of its integrators, flags and pending event in
    /// `SlowState`. The device index, except for a `resistor_array` channel
    /// (`super::array_channel_key`).
    pub device: usize,
    /// The program device it belongs to (the device index for every kind but
    /// an array channel, whose array this is).
    pub program_device: usize,
    /// The `resistor_array` channel this is, 0-based; `None` for any other
    /// device. A channel is an ordinary rated resistor to the settle: `kind`
    /// RESISTOR, `record` `[R]`, its two pins, `p_max` and `r_power` the
    /// per-channel rating and `R` (W1h H1c).
    pub channel: Option<usize>,
    pub kind: u32,
    /// The record's params, without any slow flag.
    pub record: Vec<f64>,
    /// Its pins' nodes, in pin order.
    pub nodes: Vec<usize>,
    pub class: Class,
    /// Every partition it touches, ascending.
    pub parts: Vec<usize>,
    /// A resistor's Rating record (`pMax`, `rPower`); `(0, 0)` without one.
    pub p_max: f64,
    pub r_power: f64,
    /// Its index in `led_devices`, for an LED-family device.
    pub led: Option<usize>,
    /// Whether it has a code 91 record.
    pub thermal: bool,
    /// Its position in `kcl_devices` (a resistor, fuse or PTC).
    pub kcl: Option<usize>,
    /// Whether a closed-form or stepped partition stamps it, through
    /// `live_params`, rather than the static solver.
    pub dynamic_owner: bool,
    /// Ruling R38 (a): its stress can never grow at any voltage the circuit
    /// can put across it ([`voltage_span_bound`], [`never_stressed`],
    /// [`led_never_stressed`]), and it has no thermal identity. Such a device is never visited: its
    /// integrator stays at 0 under the idle drive, which every visit would
    /// leave as it is, so no publish notes it and it schedules nothing.
    pub cold: bool,
    /// Whether the static solver stamps any of it or folds it into its KCL (a
    /// static partition, or two fixed nodes): a stepped LED's `T_hold` lag
    /// then leaves that solver alone.
    pub static_stamps: bool,
}

/// One IC's `output_sag` cells (point 9): cell `first + c` is its
/// output-capable logic pin `outputs[c]`, driven by its `c`-th driver.
#[derive(Debug, Clone)]
pub(super) struct SagIc {
    pub device: usize,
    /// Its position in `PartitionedSolver::ics`.
    pub pos: usize,
    pub first: usize,
    pub outputs: Vec<usize>,
    /// Its power when both supplies are constant fixed nodes (neither free
    /// nor live): the same at every scan, so computed once at load.
    pub const_power: Option<IcPower>,
    /// W3-C3: a kernel device's cells (an lm393's two open-collector
    /// outputs; `pos` is `usize::MAX`, `outputs` its pin records, no
    /// drivers): its `(vcc, gnd)` nodes and `[vcc_min, vcc_max]` (`vcc_min`
    /// `+inf` for an unwired supply pin or, W3-C4, no supply return:
    /// `comparator::supply_open`), from which
    /// [`PartitionedSolver::sag_power`] judges it as classic's
    /// `_icPowerInfo` does.
    pub kernel: Option<(usize, usize, f64, f64)>,
}

/// One `output_sag` cell's facts: its IC (index in `sag_ics`), its pin's
/// node, whether that node is in a closed-form partition (read on its
/// trajectory inside an instant), its driver's id (`u32::MAX` until the
/// driver table exists, [`PartitionedSolver::ensure_driver_cells`]), and its
/// IC's power when both supplies are constant: `power` is [`POWER_LIVE`]
/// when they are not, else whether it is powered, with its `v_gnd`, `vih`
/// and `vil` (NaN when not constant). One record, since a scan reads all of
/// it.
#[derive(Debug, Clone, Copy)]
pub(super) struct CellInfo {
    pub k: u32,
    pub node: u32,
    pub driver: u32,
    pub cf: bool,
    pub power: u8,
    pub v_gnd: f64,
    pub vih: f64,
    pub vil: f64,
}

const POWER_LIVE: u8 = 0;
const POWER_ON: u8 = 1;
const POWER_OFF: u8 = 2;

/// `sag::read(dir, v_pin, power).is_some()` for a powered IC, from a cell's
/// constant power: the same subtraction and comparison.
#[inline]
fn sags(info: &CellInfo, dir: sag::Dir, v_pin: f64) -> bool {
    let actual = v_pin - info.v_gnd;
    match dir {
        sag::Dir::High => actual < info.vih,
        sag::Dir::Low => actual > info.vil,
    }
}

/// What a cell's last observation left it as, for a settle that finds it
/// noted by static publishes alone ([`PartitionedSolver::observe_noted`]):
/// `GATE_ANY` observes it; `GATE_QUIET` (`Ok`, a driver that commands no
/// level) passes over it, since no voltage or power makes a pin that is no
/// target sag; `GATE_HIGH` and `GATE_LOW` (`Ok`, a powered target in that
/// direction on a constant supply, off a closed-form node) observe it only
/// when its pin now reads as sagging, by `sag::read`'s own comparison. Its
/// driver cannot have changed since without forcing the observation
/// ([`PartitionedSolver::note_driver_change`]), and a rollback or a reset
/// sends every cell back to `GATE_ANY`.
const GATE_ANY: u8 = 0;
const GATE_QUIET: u8 = 1;
const GATE_HIGH: u8 = 2;
const GATE_LOW: u8 = 3;

#[cfg(test)]
thread_local! {
    /// The `output_sag` cells observed.
    pub(crate) static SAG_OBSERVED: std::cell::Cell<u64> = const { std::cell::Cell::new(0) };
}

/// What a static publish of one node concerns (point 2).
///
/// `cells..cells_end` of `note_cells`: the cells whose output pin is on it,
/// then every cell of each IC with a supply on it. A static publish notes
/// exactly the cells whose own inputs moved: a cell's observation reads only
/// its pin, its driver and its IC's supplies, so one none of whose inputs
/// moved observes the same.
///
/// `leds..leds_end` of `led_on_node`: the static LEDs with safe voltages
/// (`led_safe`) a junction of which ends on it. Such an LED is noted node by
/// node, not with its partition: its visit reads nothing but its junction
/// voltages and its own state, so one none of whose nodes moved changes
/// nothing (and a quiet one, [`led_quiet`], returns at once).
///
/// `part`: its partition when `part_noted` holds for it, else `u32::MAX`.
#[derive(Debug, Clone, Copy, Default)]
pub(super) struct NodeNote {
    pub cells: u32,
    pub cells_end: u32,
    pub leds: u32,
    pub leds_end: u32,
    pub part: u32,
}

/// A slow LED's range of `safe_junctions` (empty for any other device),
/// with its device index.
#[derive(Debug, Clone, Copy, Default)]
pub(super) struct SafeLed {
    pub device: u32,
    pub start: u32,
    pub end: u32,
}

impl SafeLed {
    pub fn is_empty(&self) -> bool {
        self.start == self.end
    }
}

/// One junction of a safe LED, in `led_devices` order: its nodes and the
/// largest voltage across them at which it carries at most `ifMax`.
#[derive(Debug, Clone, Copy)]
pub(super) struct SafeJunction {
    pub anode: u32,
    pub cathode: u32,
    pub v_safe: f64,
}

/// The load-time tables the settle reads.
#[derive(Clone, Debug, Default)]
pub(super) struct SlowModel {
    /// W2c, live V: the widened `(span, |v|)` the cold decisions were taken
    /// under, and each resolved source's range then (`source_ranges`).
    pub cold_span: Option<(f64, f64)>,
    pub span_ranges: Vec<Option<(f64, f64)>>,
    pub devs: Vec<SlowDevice>,
    /// device index -> its index in `devs`, `u32::MAX` for none.
    pub of_device: Vec<u32>,
    /// partition -> the slow devices touching it, except the static LEDs
    /// noted node by node ([`NodeNote`]).
    pub part_devs: Vec<Vec<u32>>,
    /// The fixed-pair and static devices with a pin or junction on a live
    /// node, visited at every settle (a rail move re-drives them whether or
    /// not a node of their partition moved).
    pub live_devs: Vec<u32>,
    pub sag_ics: Vec<SagIc>,
    /// device index -> its index in `sag_ics`, `u32::MAX` for none.
    pub sag_of_device: Vec<u32>,
    /// Every `output_sag` cell (the index `SlowState`'s sag table uses).
    pub cells: Vec<CellInfo>,
    /// partition -> every cell whose output pin is free in it, and the ICs
    /// whose supply is free in it (all of whose cells a publish there moves).
    pub part_cells: Vec<Vec<u32>>,
    pub part_sag: Vec<Vec<u32>>,
    /// Per node, what a static publish moving it concerns ([`NodeNote`]),
    /// as ranges of `note_cells` and `led_on_node`: a node publishes tens of
    /// thousands of times a second, so one record holds all of it.
    pub node_note: Vec<NodeNote>,
    pub note_cells: Vec<u32>,
    pub led_on_node: Vec<u32>,
    /// partition -> whether a publish of it concerns the settle through its
    /// partition (slow devices touching it; for a dynamic partition, its
    /// cells and supplies too, which no changed-node list reports).
    pub part_noted: Vec<bool>,
    /// The ICs with a supply or output on a live fixed node, scanned at every
    /// settle at which one of [`Self::live_sag_inputs`] reads otherwise (a
    /// rail move publishes no partition of theirs).
    pub live_sag: Vec<u32>,
    /// The nodes of those ICs' supplies and outputs that no partition owns,
    /// each once: everything their cells read that no note reports.
    pub live_sag_inputs: Vec<u32>,
    /// Those of them scanned at every settle all the same: a supply or an
    /// output on a closed-form node, which moves between publishes, or a
    /// kernel's regime (an lm393), which no note reports.
    pub live_sag_always: Vec<u32>,
    /// Each stepped partition's junctions as placed at load, with their
    /// devices: the list its shape is rebuilt from (`SteppedSolver::set_junctions`).
    pub stepped_junctions: Vec<(usize, Vec<(usize, DynJunction)>)>,
    /// Per `PartitionedSolver::junctions` entry, its law as loaded.
    pub load_laws: Vec<led::JunctionLaw>,
    /// Per slow device (`devs` index), the `PartitionedSolver::junctions`
    /// entries it owns, ascending. INT2PERF2: `apply_stamp` scanned every
    /// junction of the circuit for the device's own on each restamp (115 on
    /// the SAP-1, thousands of times a simulated second); the owner set is
    /// fixed at load, so the scan is done once here.
    pub junctions_of: Vec<Vec<u32>>,
    /// Per slow LED device without a thermal identity, the largest junction
    /// voltage at which each of its junctions (in `led_devices` order) carries
    /// at most `ifMax`: at or below them `peakI <= ifMax`, so the damage rate
    /// is exactly 0 and the visit needs no exponential (the SAP-1's 83 LEDs
    /// sit far below their limit). An empty range for every other device.
    /// Flat, with the junctions' nodes, since a visit reads them first.
    pub led_safe: Vec<SafeLed>,
    pub safe_junctions: Vec<SafeJunction>,
    /// Whether there is anything to settle at all.
    pub any: bool,
}

/// What happened since the last settle, and the settle's own working lists.
#[derive(Clone, Debug, Default)]
pub(super) struct SlowScratch {
    /// Ruling R71 (b): the stepped devices the trail closed at this instant,
    /// by slow index; their visit keeps the drive the trail left.
    pub trailed: Vec<u32>,
    /// The partitions published since the last settle (point 2).
    pub pub_flag: Vec<bool>,
    pub pub_list: Vec<u32>,
    /// Drivers the kernel changed (a commit can flip a commanded direction
    /// without moving a node).
    pub driver_changes: Vec<u32>,
    /// driver id -> its `output_sag` cell (`u32::MAX` for none); derived
    /// once the driver table exists.
    pub driver_cell: Vec<u32>,
    /// The cells to observe at the next settle, one bit each, and whether
    /// any is set: a set is cheaper to note into and to drain than a list,
    /// and it drains in cell order, each cell once. `cell_bits` holds the
    /// static publishes' notes, which a cell's gate may pass over;
    /// `cell_force` the rest (a driver change, a dynamic publish, a window,
    /// a live node, a load or a reset), which always observe.
    pub cell_bits: Vec<u64>,
    pub cell_force: Vec<u64>,
    pub cells_any: bool,
    /// Each cell's gate ([`GATE_ANY`] and the rest).
    pub cell_gate: Vec<u8>,
    /// The voltages of [`SlowModel::live_sag_inputs`] at the last scan of the
    /// ICs on live nodes, and whether they stand for it: not once an instant
    /// was undone, nor after a scan under a power hold, whose verdicts are
    /// not these voltages'.
    pub live_seen: Vec<f64>,
    pub live_seen_ok: bool,
    /// The slow devices to visit at the next settle, and which of them to
    /// force, as bits: drained in device order, each once.
    pub dev_bits: Vec<u64>,
    pub force_bits: Vec<u64>,
    pub devs_any: bool,
    /// The slow journal is opened at an instant's first slow write, not at
    /// every instant (0 closed, 1 window open but journal not begun, 2 begun):
    /// most instants of a digital board write no slow state at all.
    pub journal: u8,
    /// ICs whose window event fired (point 9: the event only marks it due).
    pub sag_due: Vec<u32>,
    /// Slow devices to re-drive and reschedule whatever their drive.
    pub revisit: Vec<u32>,
    /// Scan every IC at the next settle (load, reset).
    pub sag_all: bool,
    /// Whether the first settle (load) has run.
    pub loaded: bool,
    /// Partitions a slow change dirtied, for the caller.
    pub dirty: Vec<PartitionId>,
    /// A device with no partition changed its stamp: its current, the
    /// source KCL and the rail's loop are owed a re-solve at that instant
    /// (point 12), which the kernel runs in its delta cycle
    /// (`PartitionSolver::take_fixed_republish`), so that its readers are
    /// evaluated there, as a dirty partition's are.
    pub republish: bool,
    /// Devices whose stamps were set in the open window, put back after a
    /// rollback.
    pub touched: Vec<usize>,
    /// Each PTC's trip time (channel 2's `since`), with the window's undo log.
    pub ptc_since: Vec<f64>,
    pub ptc_log: Vec<(u32, f64)>,
    /// The CC rail capacitor's segment as the last settle saw it (R30): a
    /// new one re-drives every static and fixed-pair device the rail reaches,
    /// whose drives follow it. `None` (not yet seen) at load and after a
    /// rollback, which re-drives them once more.
    pub rail_seg: Option<Option<crate::rails::CapSeg>>,
    /// RAMP14: each stateless linear stepped partition's sensitivity to its
    /// boundary nodes (`step_terms`), with the bits of the matrix and columns
    /// it was solved from: solved once per plan, again only when they move.
    pub step_sens: Vec<(u32, Vec<u64>, Vec<(u32, Vec<f64>)>)>,
    /// RAMP17: `step_terms`' key and the terms it writes, empty between
    /// steps.
    pub step_key: crate::shared::Scratch<u64>,
    /// RAMP17: whether slow device `i`'s visit can close along a step
    /// (`close_step_power`): a thermal resistor with a partition
    /// `linear_system` applies to, or a thermal LED with a stateless one
    /// (any of its partitions: their kinds move, their facts do not).
    /// Built at load; `close_step_power` returns `false` for the rest.
    pub step_may: Vec<bool>,
    pub step_terms: crate::shared::Scratch<(usize, f64)>,
    /// RAMP16: an LED step's buffers (`led_step_knots`), empty between
    /// steps, so a step on the Thevenin view allocates nothing.
    pub thevenin: crate::solve::stepped::TheveninScratch,
    pub led_motion: crate::shared::Scratch<(usize, f64, Option<(f64, f64, f64, f64)>)>,
    pub led_moving: crate::shared::Scratch<usize>,
    pub led_k: crate::shared::Scratch<f64>,
    pub led_knots: crate::shared::Scratch<(f64, f64)>,
    pub led_stack: crate::shared::Scratch<(f64, f64, f64, f64, f64, f64, u32)>,
    /// RAMP16: by slow index, `(t, v)`: an LED junction's committed voltage
    /// at its last visit, the seed of the start re-solve of a step that
    /// starts there (`led_step_knots`).
    pub led_last: Vec<(f64, f64)>,
}

/// One device's drives at an instant.
#[derive(Default)]
struct Drives {
    stress: Option<StressDrive>,
    power: Option<PowerDrive>,
    ptc: Option<PtcDrive>,
    /// When a rail-driven segment's anchor must be renewed (ruling R21);
    /// infinity (or the default 0, never read) otherwise.
    redrive_by: f64,
}

/// A rail-driven segment's drive is re-anchored before the rail terms it
/// drops can move a pin by more than this plus [`DRIVE_TOL_REL`] of its
/// voltage: a tenth of W0's volts tolerance (100 uV plus 1e-3), shared by the
/// two pins.
const DRIVE_TOL_V: f64 = 1e-5;
const DRIVE_TOL_REL: f64 = 1e-4;

/// A device's own voltage is re-anchored (R29) before what the anchor drops
/// can move it by more than this plus [`DEVICE_TOL_REL`] of it: the
/// relative part is a tenth of W0's, and the absolute part is small enough
/// for a device whose whole voltage is a millivolt-scale lag behind a
/// moving rail.
const DEVICE_TOL_V: f64 = 1e-8;
const DEVICE_TOL_REL: f64 = 1e-4;

/// The least spacing of a device's re-anchors: twice the no-progress window,
/// so a device's own re-anchors never make a run of instants by themselves.
const REDRIVE_MIN_DT: f64 = 2.0 * crate::kernel::NO_PROGRESS_DT;

/// RAMP12: a pin ramp's line, as `ExpVoltage`'s ramp form, has a time constant
/// this many times the time left on the ramp, so over that time it bends from
/// the line by at most `1/(2 x 1e12)` of the motion (`expm1`'s series), and its
/// asymptote lies far past anything the ramp reaches before its end.
const RAMP_PIN_TAU_SPANS: f64 = 1e12;

/// A node voltage as a closed form: a fixed value, or a segment's
/// exponential.
enum NodeV {
    Fixed(f64),
    Exp(ExpVoltage),
}

/// Whether two PTC drives integrate the same from `now` on: a constant cool
/// drive that has held since before `now` is not restarted by a publish that
/// finds it still cool.
fn ptc_same(old: PtcDrive, new: PtcDrive, now: f64) -> bool {
    match (old, new) {
        (PtcDrive::Stress(a), PtcDrive::Stress(b)) => a == b,
        (PtcDrive::Cool { from: f1, until: u1 }, PtcDrive::Cool { from: f2, until: u2 }) => {
            (u1 == f64::INFINITY && u2 == f64::INFINITY && f1 <= now && f2 <= now) || (f1.to_bits() == f2.to_bits() && u1.to_bits() == u2.to_bits())
        }
        _ => false,
    }
}

/// The largest junction voltage at which `law` carries at most `limit`
/// (bisection on the monotone law, keeping the side that does), or infinity
/// when no voltage the law can carry exceeds it (`limit <= 0` means no
/// limit, as the damage rate reads it). A reverse current is at most `Is` in
/// magnitude, so a junction under this voltage has `|I| <= limit` whenever
/// `Is <= limit`; otherwise nothing is safe and the visit always evaluates.
pub(super) fn safe_voltage(law: &led::JunctionLaw, limit: f64) -> f64 {
    if limit.is_nan() || limit <= 0.0 {
        return f64::INFINITY;
    }
    if law.is.is_nan() || law.is > limit {
        return f64::NEG_INFINITY;
    }
    let (mut lo, mut hi) = (0.0, law.vsat.max(1.0));
    while law.current(hi) <= limit {
        hi *= 2.0;
        if !hi.is_finite() {
            return f64::INFINITY;
        }
    }
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if mid <= lo || mid >= hi {
            break;
        }
        if law.current(mid) <= limit {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    lo
}

/// Ruling R38 (a): a cold device's rate is tested at the span bound widened
/// by this much, which covers how far a solver's published voltage can stray
/// past the exact one the bound holds for (W0's 100 uV plus 1e-3, the
/// backward-Euler controller's step error). It is a tolerance on a sound
/// bound, not a cover for an unsound one: an overshoot that grows with the
/// circuit (a trapezoidal ring, a wrong rail solve) has no bound at all.
pub(super) const COLD_MARGIN_REL: f64 = 1e-2;
pub(super) const COLD_MARGIN_V: f64 = 1e-2;

/// Test-only switch that loads every slow device hot, so a test can run a
/// circuit's visited twin and compare (R38 (a): a cold device's record must
/// be its visited twin's, empty). Per thread, armed by a guard, as
/// `newton::hooks`.
#[cfg(test)]
pub(super) mod cold_hooks {
    use std::cell::Cell;

    thread_local! {
        static OFF: Cell<bool> = const { Cell::new(false) };
    }

    /// Re-enables cold devices on drop.
    pub struct Guard;

    impl Drop for Guard {
        fn drop(&mut self) {
            OFF.with(|c| c.set(false));
        }
    }

    /// Every load from now until the guard drops makes no device cold.
    pub fn no_cold() -> Guard {
        OFF.with(|c| c.set(true));
        Guard
    }

    pub(crate) fn disabled() -> bool {
        OFF.with(|c| c.get())
    }
}

#[cfg(not(test))]
mod cold_hooks {
    #[inline(always)]
    pub(super) fn disabled() -> bool {
        false
    }
}

/// Ruling R38 (a): an upper bound on the voltage across any two nodes of one
/// section at any time, `hi - lo` over the potentials every fixed node and
/// the rail can take, with `max(|lo|, |hi|)`, the most any node's own
/// potential can be; `None` when the program holds something the bound does
/// not cover. It is constant from the load on: no source has a live param,
/// so nothing after the load can raise it.
///
/// - **Fixed nodes and the rail.** Walking the propagation forest
///   (`resolved`) from node 0, each child's range is its parent's plus its
///   source's: a `voltage_source` or an ideal `bench_psu` its value, a clock
///   or pulse its two levels, a section anchor 0, a battery `[0, max E]`
///   over its OCV table (`E(soc)` never leaves the table's knots, and a load
///   only pulls the terminal below `E`).
/// - **No current-limited `bench_psu`.** Its rail is a solved node, not a
///   held one, and nothing short of a correct rail solve keeps it in `[0,
///   V]`: a supply that cannot sink lets another source lift it past `V`,
///   and a wrong solve has published it far outside (W1gV4: 209.5 V on an
///   11.29 V supply after a shorting switch opens, 9.901 V on a 5 V one
///   back-driven through 10 ohm). A bound read off the rail's own solve is
///   only as sound as that solve, so there is none.
/// - **No trapezoidal stepping** (`may_trap`). `INTEGRATION` 1 steps every
///   stepped partition by the trapezoidal rule, and R79 (a) a linear one off
///   the hub under either option; it has no maximum principle: past
///   a stiff edge it rings, and a capacitor charged through an LED lands
///   volts past its supply and stays there while it discharges (W1gV4: 3.63
///   V over a 12.31 V supply for 0.3 s). Backward Euler, the closed forms
///   and the static solves keep every free node inside; a trapezoidal
///   partition does not, and a node it overshoots can be an IC's supply
///   that another partition's outputs follow, so no partition gets a bound.
/// - **Free nodes** stay within `[lo, hi]` (the maximum principle). Every
///   element a free node sees is downhill: a resistance (resistor, fuse, PTC,
///   switch contact, an IC output's `R_out` to its own `vcc` or `gnd` node, a
///   555's output and discharge, the shunts to node 0), a junction (its
///   current has the sign of its voltage), or a floating pull to a target that
///   is its IC's `vcc` or `gnd` potential. At the highest free node every
///   such element carries current out, so it cannot rise above every fixed
///   potential by itself: a node without a capacitor would break KCL, and a
///   capacitor whose other pin is on a constant fixed node discharges.
///   Hence two conditions, or no bound:
///   - every kind is one of the above (a later kind is not covered until it
///     is added here);
///   - every capacitor with a free pin has its other pin on a fixed node that
///     never moves: a capacitor between two free nodes, or from a free node to
///     a moving one, can pump a node past every source (a charge pump).
pub(super) fn voltage_span_bound(program: &Program, resolved: &[partition::ResolvedSource], fixed: &[Option<f64>], live: &[bool], may_trap: bool) -> Option<(f64, f64)> {
    if may_trap {
        return None;
    }
    for d in &program.devices {
        let known = digital::is_ic(d.kind)
            || matches!(
                d.kind,
                kinds::RESISTOR
                    | kinds::VOLTAGE_SOURCE
                    | kinds::CAPACITOR
                    | kinds::SWITCH
                    | kinds::PUSH_BUTTON
                    | kinds::SPDT_SWITCH
                    | kinds::DIP_SWITCH
                    | kinds::FUSE
                    | kinds::PTC_FUSE
                    | kinds::BATTERY_PACK
                    | kinds::BENCH_PSU
                    | kinds::CLOCK
                    | kinds::CLOCK_GEN
                    | kinds::PULSE_SOURCE
                    | kinds::PULSE_GEN
                    | kinds::SECTION_ANCHOR
                    | kinds::LED
                    | kinds::RGB_LED
                    | kinds::BICOLOR_LED
                    | kinds::SEG7_CC
                    | kinds::SEG7_CA
                    // W3-D1: a junction, like the LEDs above.
                    | kinds::DIODE
                    | kinds::SCHOTTKY_DIODE
                    // W3-D2: a breakdown junction, passive like the diode.
                    | kinds::ZENER_DIODE
                    | kinds::TVS_DIODE
                    | kinds::RATING
                    | kinds::THERMAL
                    // W1h: passive conductances, a contact or a resistor each.
                    // Not the current source: it pushes its node wherever its
                    // current needs, past every source.
                    | kinds::POTENTIOMETER
                    | kinds::TRIMMER
                    | kinds::RESISTOR_ARRAY
                    | kinds::LDR
                    | kinds::PUSH_DPDT
                    // W4-A: a buzzer's or speaker's coil, a fixed resistance.
                    | kinds::BUZZER
                    | kinds::SPEAKER
                    // W1h H4c: a resistor at its body temperature's R.
                    | kinds::THERMISTOR
            );
        if !known {
            return None;
        }
        if d.kind == kinds::CAPACITOR {
            let (u, w) = (d.pins[0].node, d.pins[1].node);
            let constant = |n: usize| fixed[n].is_some() && !live[n];
            let pumps = match (fixed[u].is_none(), fixed[w].is_none()) {
                (true, true) => u != w,
                (true, false) => !constant(w),
                (false, true) => !constant(u),
                (false, false) => false,
            };
            if pumps {
                return None;
            }
        }
    }
    let ranges = source_ranges(program, resolved);
    let fixed_nodes: Vec<bool> = fixed.iter().map(|f| f.is_some()).collect();
    let (span, v_abs) = span_of_ranges(resolved, &ranges, &fixed_nodes)?;
    // Ruling R57 D10 (a): a carried charge holds its free node off the fixed
    // one by up to its `|vc|` (`crate::carry::abs_vc_sum`).
    let carried = crate::carry::abs_vc_sum(&program.carry);
    Some((span + carried, v_abs + carried))
}

/// Each resolved source's range of values (`voltage_span_bound`), `None` for
/// a kind with no bound (a current-limited PSU's rail, any other).
pub(super) fn source_ranges(program: &Program, resolved: &[partition::ResolvedSource]) -> Vec<Option<(f64, f64)>> {
    resolved
        .iter()
        .map(|r| {
            let d = &program.devices[r.device_index];
            let p = &d.params;
            let span_of = |a: f64, b: f64| if a <= b { (a, b) } else { (b, a) };
            Some(match d.kind {
                kinds::SECTION_ANCHOR => (0.0, 0.0),
                kinds::VOLTAGE_SOURCE => (p[0], p[0]),
                kinds::BENCH_PSU if !(p[1] > 0.0) => (p[0], p[0]),
                // A current-limited one's rail falls through to `None` (above).
                kinds::CLOCK | kinds::CLOCK_GEN => span_of(p[2], p[3]),
                kinds::PULSE_SOURCE | kinds::PULSE_GEN => span_of(p[0], p[1]),
                kinds::BATTERY_PACK => {
                    let (a, b) = devices::battery::BatteryModel::from_record(p, &d.blob).emf_range()?;
                    (a.min(0.0), b.max(0.0))
                }
                _ => return None,
            })
        })
        .collect()
}

/// The forest's `(hi - lo, max |v|)` from its sources' ranges, `None` when a
/// fixed node has no range or one is not finite.
pub(super) fn span_of_ranges(resolved: &[partition::ResolvedSource], ranges: &[Option<(f64, f64)>], fixed: &[bool]) -> Option<(f64, f64)> {
    let mut range: Vec<Option<(f64, f64)>> = vec![None; fixed.len()];
    range[0] = Some((0.0, 0.0));
    for (r, src) in resolved.iter().zip(ranges) {
        let (lo, hi) = (*src)?;
        let (plo, phi) = range[r.parent_node]?;
        range[r.child_node] = Some(if r.parent_is_pos { (plo - hi, phi - lo) } else { (plo + lo, phi + hi) });
    }
    let (mut lo, mut hi) = (0.0f64, 0.0f64);
    for (n, &f) in fixed.iter().enumerate() {
        if f && range[n].is_none() {
            return None;
        }
    }
    for &(a, b) in range.iter().flatten() {
        if !(a.is_finite() && b.is_finite()) {
            return None;
        }
        lo = lo.min(a);
        hi = hi.max(b);
    }
    Some((hi - lo, lo.abs().max(hi.abs())))
}

/// A two-terminal resistance's least resistance, `None` for any other kind:
/// a resistor's stamped `R`, a fuse's or PTC's `rNormal` (a latch opens a
/// fuse, a trip multiplies a PTC's by 200, and either only lowers the
/// current through it).
fn least_resistance(device: &crate::program::Device) -> Option<f64> {
    let r = match device.kind {
        kinds::RESISTOR => device.params[0],
        kinds::FUSE => device.params[kinds::fuse_param::R_NORMAL],
        kinds::PTC_FUSE => device.params[kinds::ptc_param::R_NORMAL],
        _ => return None,
    };
    (r > 0.0 && r.is_finite()).then_some(r)
}

/// Ruling R38 (a): the most voltage two-terminal resistance `d` can carry,
/// given [`voltage_span_bound`]'s `(span, v_abs)` already widened.
///
/// Across the device it is at most the span. When the device is in series
/// with other resistances through free nodes that nothing else touches (each
/// such node has exactly two pins on it, of two two-terminal resistances),
/// KCL makes the chain one current, less what each node's shunt to node 0
/// leaks (`NODE_RSHUNT_G * v_abs` at most). The chain's two ends are nodes,
/// so at most the span lies across all of it, and `|I| <= span/R_total + m
/// G v_abs` over its `m` inner nodes: the device's share is `R_d` times that.
/// A 555's 1 mOhm timing resistor in series with 1 kOhm then carries
/// microvolts, not the supply. Any member's least resistance stands in for
/// it (a latch or a trip only raises a resistance), and the walk may stop at
/// any node: a shorter chain bounds less tightly, never wrongly.
pub(super) fn resistance_volts_bound(program: &Program, d: usize, pins_on: &[u32], devs_on: &[Vec<u32>], fixed: &[Option<f64>], span: f64, v_abs: f64) -> f64 {
    let Some(r_d) = least_resistance(&program.devices[d]) else { return span };
    let (r_others, inner) = series_chain(program, d, pins_on, devs_on, fixed);
    let bound = r_d * (span / (r_d + r_others) + inner as f64 * static_part::NODE_RSHUNT_G * v_abs);
    if bound < span {
        bound
    } else {
        span
    }
}

/// The resistances in series with two-terminal device `d` through free
/// nodes nothing else touches ([`resistance_volts_bound`]): their least
/// resistances summed, and how many such nodes the walk crossed.
fn series_chain(program: &Program, d: usize, pins_on: &[u32], devs_on: &[Vec<u32>], fixed: &[Option<f64>]) -> (f64, usize) {
    let device = &program.devices[d];
    let (mut r_total, mut inner) = (0.0, 0usize);
    if device.pins.len() != 2 {
        return (r_total, inner);
    }
    for start in 0..2 {
        let (mut node, mut from) = (device.pins[start].node, d);
        let mut steps = 0;
        while fixed[node].is_none() && pins_on[node] == 2 && steps < program.devices.len() {
            let Some(&next) = devs_on[node].iter().find(|&&e| e as usize != from) else { break };
            let next = next as usize;
            let e = &program.devices[next];
            let Some(r_e) = least_resistance(e) else { break };
            if next == d || e.pins.len() != 2 || e.pins[0].node == e.pins[1].node {
                break;
            }
            r_total += r_e;
            inner += 1;
            node = if e.pins[0].node == node { e.pins[1].node } else { e.pins[0].node };
            from = next;
            steps += 1;
        }
    }
    (r_total, inner)
}

/// Ruling R38 (a): whether a plain `led` (one junction, no thermal identity)
/// can never carry more than `if_max` forward, so that its damage rate
/// `max(0, (peakI/ifMax)^2 - 1)` is 0 for good. Over `if_max` its junction is
/// past `v_safe` (the law is monotone) and the resistances in series with it
/// ([`series_chain`]) each carry at least `if_max` less the node shunts'
/// leak, so the chain would hold more than `v_safe + r_others (if_max - m G
/// v_abs)`, which cannot exceed the span (`span`, `v_abs` already widened).
/// A reverse current is at most `Is`, which `safe_voltage` holds to `if_max`;
/// with no limit (`if_max <= 0`) the rate is 0 at any current.
pub(super) fn led_never_stressed(v_safe: f64, if_max: f64, r_others: f64, inner: usize, span: f64, v_abs: f64) -> bool {
    if v_safe == f64::INFINITY {
        return true;
    }
    v_safe.is_finite() && if_max > 0.0 && v_safe + r_others * (if_max - inner as f64 * static_part::NODE_RSHUNT_G * v_abs) > span
}

/// Ruling R38 (a): whether a slow device's stress can never grow while no
/// voltage across it exceeds `v` (already widened), tested with the visit's
/// own rate in both forms (the constant drive's and the closed-form
/// segment's `k V^2 - c`), each monotone in `|V|`. A device with a
/// thermal identity is never cold: its readout reports the interval's power,
/// held to `1e-9` W, which only a visit keeps. PTCs (trip and recovery) and
/// LEDs (their visits are already cheap below their safe voltages) stay as
/// they are.
/// W3-T2c: whether `kind` is a transistor with an overcurrent warning.
fn is_transistor(kind: u32) -> bool {
    matches!(kind, kinds::BJT_NPN | kinds::BJT_PNP | kinds::NMOS | kinds::PMOS)
}

/// A transistor record's `i_c_max` (A; 0: no rating, no warning), 0 for any
/// other kind. Both records carry it at slot 6.
fn transistor_i_c_max(kind: u32, record: &[f64]) -> f64 {
    match kind {
        kinds::BJT_NPN | kinds::BJT_PNP => record[kinds::bjt_param::I_C_MAX],
        kinds::NMOS | kinds::PMOS => record[kinds::mos_param::I_C_MAX],
        _ => 0.0,
    }
}

/// The `transistor_overcurrent` key of program device `d` (classic's
/// `warningKey(code, id)`, pin empty).
fn overcurrent_key(d: usize) -> LatchKey {
    LatchKey { device: d as u32, code: warnings::WarningKind::TransistorOvercurrent as u32, pin: -1 }
}

pub(super) fn never_stressed(kind: u32, record: &[f64], p_max: f64, r_power: f64, thermal: bool, v: f64) -> bool {
    if thermal {
        return false;
    }
    match kind {
        kinds::RESISTOR => {
            let r = record[0];
            let k = if r_power > 0.0 { r_power / (r * r * p_max) } else { 0.0 };
            p_max > 0.0 && failures::resistor_overload(v, r, r_power, p_max).rate <= 0.0 && k * v * v - 1.0 <= 0.0
        }
        kinds::FUSE => {
            use kinds::fuse_param::*;
            let (r_normal, i_rating) = (record[R_NORMAL], record[I_RATING]);
            let k = if i_rating > 0.0 { 1.0 / ((r_normal * i_rating) * (r_normal * i_rating)) } else { 0.0 };
            failures::fuse_tripped(v, r_normal, i_rating).rate <= 0.0 && k * v * v - 1.0 <= 0.0
        }
        _ => false,
    }
}

/// Whether a visit of device `i` would change nothing, decided without the
/// exponential: an LED-family device without a thermal identity that has
/// failed (it integrates nothing more), or that holds no stress under a drive
/// that cannot accumulate and sits at or under its safe voltages, where the
/// full evaluation gives the same idle drive, writes nothing and has no event
/// (`led_safe`).
fn led_quiet(m: &SlowModel, slow: &crate::slow::SlowState, voltages: &[f64], i: usize) -> bool {
    let safe = m.led_safe[i];
    if safe.is_empty() {
        return false;
    }
    let dev = safe.device as usize;
    if slow.is_failed(dev) {
        return true;
    }
    led_below_safe(m, voltages, i) && slow.stress(dev).is_none_or(|s| s.s0 == 0.0 && !s.drive.accumulates())
}

/// Every junction of LED device `i` at or under its safe voltage.
fn led_below_safe(m: &SlowModel, voltages: &[f64], i: usize) -> bool {
    let safe = m.led_safe[i];
    !safe.is_empty() && m.safe_junctions[safe.start as usize..safe.end as usize].iter().all(|j| voltages[j.anode as usize] - voltages[j.cathode as usize] <= j.v_safe)
}

/// What a static publish of `node` concerns (point 2): the cells on it,
/// every cell of an IC supplied from it, and its partition when slow
/// devices touch it. Called for each node whose published bits moved.
pub(super) fn note_static_node(s: &mut SlowScratch, m: &SlowModel, node: usize) {
    let n = m.node_note[node];
    let (a, b) = (n.cells as usize, n.cells_end as usize);
    if a < b {
        for &cell in &m.note_cells[a..b] {
            s.cell_bits[(cell >> 6) as usize] |= 1 << (cell & 63);
        }
        s.cells_any = true;
    }
    let (a, b) = (n.leds as usize, n.leds_end as usize);
    if a < b {
        for &i in &m.led_on_node[a..b] {
            s.dev_bits[(i >> 6) as usize] |= 1 << (i & 63);
        }
        s.devs_any = true;
    }
    let p = n.part;
    if p != u32::MAX && !s.pub_flag[p as usize] {
        s.pub_flag[p as usize] = true;
        s.pub_list.push(p);
    }
}


/// One slow device to register at load (`wire_w1g`): a whole device, or one
/// `resistor_array` channel under its own slow key.
struct SlowUnit {
    key: usize,
    channel: Option<usize>,
    kind: u32,
    record: Vec<f64>,
    nodes: Vec<usize>,
    p_max: f64,
    r_power: f64,
    thermal: Option<ThermalConfig>,
}

impl PartitionedSolver {
    // ---- load ----------------------------------------------------------

    /// Builds the slow model from the program (points 1, 3-10): the slow
    /// devices with their integrators, the `output_sag` cells, and what the
    /// stamp refresh needs. A load starts every slow device fresh (point 15).
    pub(super) fn wire_w1g(&mut self, program: &Program, live: &[bool], fixed: &[Option<f64>]) {
        let device_count = program.devices.len();
        let part_count = self.partition_kinds.len();
        let start = program.options.start_time;
        let ambient = program.options.ambient_c;
        let mut model = SlowModel { of_device: vec![u32::MAX; super::slow_key_count(program)], sag_of_device: vec![u32::MAX; device_count], part_devs: vec![Vec::new(); part_count], part_sag: vec![Vec::new(); part_count], part_cells: vec![Vec::new(); part_count], ..SlowModel::default() };
        let mut node_cells: Vec<Vec<u32>> = vec![Vec::new(); program.node_count];
        let mut node_supply: Vec<Vec<u32>> = vec![Vec::new(); program.node_count];

        let mut rating: Vec<Option<(f64, f64)>> = vec![None; device_count];
        let mut thermal: Vec<Option<ThermalConfig>> = vec![None; device_count];
        for d in &program.devices {
            match d.kind {
                kinds::RATING => {
                    use kinds::rating_param::*;
                    rating[d.params[DEVICE] as usize] = Some((d.params[P_MAX], d.params[R_POWER]));
                }
                kinds::THERMAL => {
                    use kinds::thermal_param::*;
                    let shutdown = (d.params[HAS_SHUTDOWN] != 0.0).then(|| Shutdown { trip_c: d.params[TRIP_C], restart_c: d.params[RESTART_C] });
                    thermal[d.params[DEVICE] as usize] = Some(ThermalConfig { ambient_c: ambient, r_theta: d.params[R_THETA], tau_s: d.params[TAU_S], shutdown, holds_junction: false });
                }
                _ => {}
            }
        }

        // R38 (a): the bound every cold test reads, widened, with what the
        // series walk needs (the pins on each node and their devices).
        let may_trap = self.stepped.may_step_trap(stepped::Method::from_option(program.options.integration));
        let span = voltage_span_bound(program, &self.resolved, fixed, live, may_trap).filter(|_| !cold_hooks::disabled()).map(|(span, v_abs)| (span * (1.0 + COLD_MARGIN_REL) + COLD_MARGIN_V, v_abs * (1.0 + COLD_MARGIN_REL) + COLD_MARGIN_V));
        // W2c, live V: what a set re-derives the span from (`rederive_cold`).
        model.cold_span = span;
        if span.is_some() {
            model.span_ranges = source_ranges(program, &self.resolved);
        }
        let mut pins_on = vec![0u32; program.node_count];
        let mut devs_on: Vec<Vec<u32>> = vec![Vec::new(); program.node_count];
        if span.is_some() {
            for (e, device) in program.devices.iter().enumerate() {
                for p in &device.pins {
                    pins_on[p.node] += 1;
                    if devs_on[p.node].last() != Some(&(e as u32)) {
                        devs_on[p.node].push(e as u32);
                    }
                }
            }
        }
        let led_of: HashMap<usize, usize> = self.led_devices.iter().enumerate().map(|(e, l)| (l.device_index, e)).collect();
        let part_of = |node: usize| self.local_index[node].map(|(p, _)| p);
        for (d, device) in program.devices.iter().enumerate() {
            let (p_max, r_power) = rating[d].unwrap_or((0.0, 0.0));
            let whole = |p_max: f64, r_power: f64| SlowUnit { key: d, channel: None, kind: device.kind, record: device.params.clone(), nodes: device.pins.iter().map(|p| p.node).collect(), p_max, r_power, thermal: thermal[d] };
            // W1h H1c: a rated pot is one slow device (one latch for the whole
            // part); a rated array is four, one per channel, each the
            // ordinary rated resistor it is (`[R]`, `rPower = R`).
            let units: Vec<SlowUnit> = match device.kind {
                kinds::RESISTOR if p_max > 0.0 || thermal[d].is_some() => vec![whole(p_max, r_power)],
                kinds::FUSE | kinds::PTC_FUSE | kinds::LED | kinds::RGB_LED | kinds::BICOLOR_LED => vec![whole(p_max, r_power)],
                // W3-T2c: a rated transistor integrates its overcurrent
                // warning's dwell (and heats, with a thermal identity).
                k if transistor_i_c_max(k, &device.params) > 0.0 => vec![whole(p_max, r_power)],
                // N11 item 2: a device kernel with a thermal identity heats.
                k if devices::kernel::is_kernel_kind(k) && thermal[d].is_some() => vec![whole(p_max, r_power)],
                kinds::POTENTIOMETER | kinds::TRIMMER if device.params[kinds::pot_param::P_MAX] > 0.0 => vec![whole(device.params[kinds::pot_param::P_MAX], 0.0)],
                kinds::RESISTOR_ARRAY if device.params[kinds::array_param::P_MAX] > 0.0 => (0..devices::ARRAY_CHANNEL_PINS.len())
                    .map(|c| {
                        let (nodes, record) = super::array_channel(device, c, |n| n);
                        let r = record[0];
                        SlowUnit { key: super::array_channel_key(program, d, c), channel: Some(c), kind: kinds::RESISTOR, record, nodes: nodes.to_vec(), p_max: device.params[kinds::array_param::P_MAX], r_power: r, thermal: None }
                    })
                    .collect(),
                _ => Vec::new(),
            };
            for unit in units {
                let SlowUnit { key, channel, kind, record, nodes, p_max, r_power, thermal: unit_thermal } = unit;
                let mut parts: Vec<usize> = match kind {
                    kinds::LED | kinds::RGB_LED | kinds::BICOLOR_LED => {
                        led::junctions(d, device, ambient).iter().filter_map(|j| super::junction_partition(j, &self.local_index)).collect()
                    }
                    _ => nodes.iter().filter_map(|&n| part_of(n)).collect(),
                };
                parts.sort_unstable();
                parts.dedup();
                let kinds_of: Vec<PartitionKind> = parts.iter().map(|&p| self.partition_kinds[p]).collect();
                let class = if kinds_of.contains(&PartitionKind::Stepped) {
                    Class::Stepped
                } else if kinds_of.contains(&PartitionKind::ClosedForm) {
                    Class::ClosedForm
                } else if kinds_of.is_empty() {
                    Class::FixedPair
                } else {
                    Class::Static
                };
                let static_stamps = match kind {
                    kinds::LED | kinds::RGB_LED | kinds::BICOLOR_LED => led::junctions(d, device, ambient)
                        .iter()
                        .filter(|j| j.stamped())
                        .any(|j| super::junction_partition(j, &self.local_index).is_none_or(|p| self.partition_kinds[p] == PartitionKind::Static)),
                    _ => !matches!(class, Class::ClosedForm | Class::Stepped),
                };
                let i = model.devs.len() as u32;
                let threshold = match kind {
                    kinds::RESISTOR | kinds::POTENTIOMETER | kinds::TRIMMER => (p_max > 0.0).then_some(failures::RESISTOR_DAMAGE_THRESHOLD),
                    kinds::FUSE => Some(failures::FUSE_I2T_THRESHOLD),
                    kinds::LED | kinds::RGB_LED | kinds::BICOLOR_LED => Some(failures::LED_DAMAGE_THRESHOLD),
                    k if transistor_i_c_max(k, &record) > 0.0 => Some(warnings::TRANSISTOR_OVERCURRENT_DWELL),
                    _ => None,
                };
                if let Some(threshold) = threshold {
                    self.slow.init_stress(key, threshold, start);
                }
                if kind == kinds::PTC_FUSE {
                    use kinds::ptc_param::*;
                    self.slow.init_ptc(d, PtcParams { r_normal: device.params[R_NORMAL], i_hold: device.params[I_HOLD] }, start);
                }
                if let Some(mut cfg) = unit_thermal {
                    // A plain `led` follows its held temperature; in a stepped
                    // partition by the lag rule, elsewhere at a band boundary
                    // (point 4).
                    cfg.holds_junction = kind == kinds::LED && class != Class::Stepped;
                    self.slow.init_thermal(d, cfg, start);
                }
                let cold = span.is_some_and(|(span, v_abs)| match kind {
                    kinds::LED => {
                        let junctions = led::junctions(d, device, ambient);
                        match junctions.as_slice() {
                            [j] if thermal[d].is_none() && j.stamped() => {
                                let if_max = led::if_max(device).unwrap_or(0.0);
                                let (r_others, inner) = series_chain(program, d, &pins_on, &devs_on, fixed);
                                led_never_stressed(safe_voltage(&j.law, if_max), if_max, r_others, inner, span, v_abs)
                            }
                            _ => false,
                        }
                    }
                    // W3-T2c: no bound on a transistor's current from the
                    // span alone; a rated one is never cold.
                    k if transistor_i_c_max(k, &record) > 0.0 => false,
                    _ => {
                        let v = resistance_volts_bound(program, d, &pins_on, &devs_on, fixed, span, v_abs);
                        never_stressed(kind, &record, p_max, r_power, unit_thermal.is_some(), v)
                    }
                });
                if !cold {
                    for &p in &parts {
                        model.part_devs[p].push(i);
                    }
                    if class == Class::FixedPair && nodes.iter().any(|&n| live[n]) {
                        model.live_devs.push(i);
                    }
                }
                model.of_device[key] = i;
                model.devs.push(SlowDevice {
                    device: key,
                    program_device: d,
                    channel,
                    kind,
                    record,
                    nodes,
                    class,
                    parts,
                    p_max,
                    r_power,
                    led: led_of.get(&d).copied(),
                    thermal: unit_thermal.is_some(),
                    kcl: self.kcl_position.get(&d).copied(),
                    dynamic_owner: matches!(class, Class::ClosedForm | Class::Stepped),
                    static_stamps,
                    cold,
                });
            }
        }

        for sd in &model.devs {
            let start = model.safe_junctions.len() as u32;
            if let (Some(e), false) = (sd.led, sd.thermal) {
                let e = &self.led_devices[e];
                let limit = led::if_max(&e.device).unwrap_or(0.0);
                model.safe_junctions.extend(e.junctions.iter().map(|j| SafeJunction { anode: j.anode as u32, cathode: j.cathode as u32, v_safe: safe_voltage(&j.law, limit) }));
            }
            model.led_safe.push(SafeLed { device: sd.device as u32, start, end: model.safe_junctions.len() as u32 });
        }

        // The `output_sag` cells: every output-capable pin of every IC.
        let mut cells = Vec::new();
        for (pos, (d, ic)) in self.ics.iter().enumerate() {
            let outputs: Vec<usize> = digital::output_capable(ic.kind).to_vec();
            let k = model.sag_ics.len() as u32;
            let first = cells.len();
            cells.extend(outputs.iter().map(|&li| SagCell { device: *d, pin: li + 2, state: SagState::Ok }));
            let touched = [ic.vcc.node, ic.gnd.node].into_iter().chain(outputs.iter().map(|&li| ic.logic[li].node));
            if touched.into_iter().any(|n| self.local_index[n].is_none() && live[n]) {
                model.live_sag.push(k);
            }
            let mut supply_parts: Vec<usize> = [ic.vcc.node, ic.gnd.node].into_iter().filter_map(part_of).collect();
            supply_parts.sort_unstable();
            supply_parts.dedup();
            for p in supply_parts {
                model.part_sag[p].push(k);
            }
            for n in [ic.vcc.node, ic.gnd.node] {
                if !node_supply[n].contains(&k) {
                    node_supply[n].push(k);
                }
            }
            let constant = |n: usize| self.local_index[n].is_none() && !live[n];
            // The constant power below is the free verdict: tables are built
            // at load, before any hold exists.
            debug_assert_eq!(self.holds_active, 0, "no power hold exists at load");
            let const_power = (constant(ic.vcc.node) && constant(ic.gnd.node)).then(|| digital::power::ic_power(ic, self.voltages[ic.vcc.node], self.voltages[ic.gnd.node]));
            let (power, v_gnd, vih, vil) = match const_power {
                Some(p) => (if p.powered { POWER_ON } else { POWER_OFF }, p.v_gnd, p.vih, p.vil),
                None => (POWER_LIVE, f64::NAN, f64::NAN, f64::NAN),
            };
            for &li in &outputs {
                let node = ic.logic[li].node;
                let cell = model.cells.len() as u32;
                let cf = part_of(node).is_some_and(|p| self.partition_kinds[p] == PartitionKind::ClosedForm);
                model.cells.push(CellInfo { k, node: node as u32, driver: u32::MAX, cf, power, v_gnd, vih, vil });
                node_cells[node].push(cell);
                if let Some(p) = part_of(node) {
                    model.part_cells[p].push(cell);
                }
            }
            model.sag_of_device[*d] = k;
            model.sag_ics.push(SagIc { device: *d, pos, first, outputs, const_power, kernel: None });
        }
        // W3-C3: each lm393's two open-collector outputs (pin records `1`
        // and `7`), a target while its unit sinks (classic's
        // `_drivenOutputTargets`, `case "lm393"`), on its own power
        // (`sag_power`): always read live.
        for (d, dev) in program.devices.iter().enumerate().filter(|(_, dv)| dv.kind == crate::kinds::LM393) {
            use crate::devices::comparator::{GND, OUT1, OUT2, VCC};
            let (vcc, gnd) = (dev.pins[VCC].node, dev.pins[GND].node);
            let outputs = vec![OUT1, OUT2];
            let k = model.sag_ics.len() as u32;
            let first = cells.len();
            cells.extend(outputs.iter().map(|&li| SagCell { device: d, pin: li, state: SagState::Ok }));
            if [vcc, gnd].into_iter().chain(outputs.iter().map(|&li| dev.pins[li].node)).any(|n| self.local_index[n].is_none() && live[n]) {
                model.live_sag.push(k);
            }
            let mut supply_parts: Vec<usize> = [vcc, gnd].into_iter().filter_map(part_of).collect();
            supply_parts.sort_unstable();
            supply_parts.dedup();
            for p in supply_parts {
                model.part_sag[p].push(k);
            }
            for n in [vcc, gnd] {
                if !node_supply[n].contains(&k) {
                    node_supply[n].push(k);
                }
            }
            for &li in &outputs {
                let node = dev.pins[li].node;
                let cell = model.cells.len() as u32;
                let cf = part_of(node).is_some_and(|p| self.partition_kinds[p] == PartitionKind::ClosedForm);
                model.cells.push(CellInfo { k, node: node as u32, driver: u32::MAX, cf, power: POWER_LIVE, v_gnd: f64::NAN, vih: f64::NAN, vil: f64::NAN });
                node_cells[node].push(cell);
                if let Some(p) = part_of(node) {
                    model.part_cells[p].push(cell);
                }
            }
            model.sag_of_device[d] = k;
            model.sag_ics.push(SagIc { device: d, pos: usize::MAX, first, outputs, const_power: None, kernel: Some((vcc, gnd, if crate::devices::comparator::supply_open(dev) { f64::INFINITY } else { dev.params[0] }, dev.params[1])) });
        }
        self.slow.init_sag(cells);

        for &p in &self.stepped_parts {
            let placed: Vec<(usize, DynJunction)> = partition::program_junctions(program)
                .iter()
                .filter_map(|j| place_junction(j, p, &self.local_index, fixed).map(|dj| (j.device, dj)))
                .collect();
            if !placed.is_empty() {
                model.stepped_junctions.push((p, placed));
            }
        }
        // A static device with a pin or junction on a live fixed node is
        // visited at every settle, as a fixed pair on one is: a rail move
        // re-drives it whether or not a node of its partition moved bits. A
        // static LED with safe voltages and no live node is noted node by
        // node instead of with its partitions (`led_on_node`).
        let mut led_nodes: Vec<Vec<u32>> = vec![Vec::new(); program.node_count];
        for i in 0..model.devs.len() {
            let sd = &model.devs[i];
            if sd.class != Class::Static || sd.cold {
                continue;
            }
            let mut nodes = sd.nodes.clone();
            if let Some(e) = sd.led {
                for j in &self.led_devices[e].junctions {
                    nodes.extend([j.anode, j.cathode]);
                }
            }
            if nodes.iter().any(|&n| live[n]) {
                model.live_devs.push(i as u32);
                continue;
            }
            if model.led_safe[i].is_empty() {
                continue;
            }
            nodes.sort_unstable();
            nodes.dedup();
            for &n in &nodes {
                led_nodes[n].push(i as u32);
            }
            for &p in &sd.parts {
                model.part_devs[p].retain(|&d| d != i as u32);
            }
        }
        model.live_devs.sort_unstable();
        model.part_noted = (0..part_count)
            .map(|p| !model.part_devs[p].is_empty() || (self.partition_kinds[p] != PartitionKind::Static && (!model.part_cells[p].is_empty() || !model.part_sag[p].is_empty())))
            .collect();
        for n in 0..program.node_count {
            let cells = model.note_cells.len() as u32;
            model.note_cells.extend_from_slice(&node_cells[n]);
            for &k in &node_supply[n] {
                let e = &model.sag_ics[k as usize];
                model.note_cells.extend(e.first as u32..(e.first + e.outputs.len()) as u32);
            }
            let leds = model.led_on_node.len() as u32;
            model.led_on_node.extend_from_slice(&led_nodes[n]);
            let part = self.local_index[n].map(|(p, _)| p).filter(|&p| model.part_noted[p]);
            model.node_note.push(NodeNote { cells, cells_end: model.note_cells.len() as u32, leds, leds_end: model.led_on_node.len() as u32, part: part.map_or(u32::MAX, |p| p as u32) });
        }
        model.load_laws = self.junctions.iter().map(|j| j.law).collect();
        model.junctions_of = model.devs.iter().map(|sd| (0..self.junctions.len()).filter(|&k| self.junctions[k].device == sd.device).map(|k| k as u32).collect()).collect();
        model.any = !model.devs.is_empty() || !model.sag_ics.is_empty();
        for &k in &model.live_sag {
            let e = &model.sag_ics[k as usize];
            let supplies = e.kernel.map_or_else(|| [self.ics[e.pos].1.vcc.node, self.ics[e.pos].1.gnd.node], |(vcc, gnd, _, _)| [vcc, gnd]);
            let nodes = supplies.into_iter().chain(model.cells[e.first..e.first + e.outputs.len()].iter().map(|c| c.node as usize));
            // A partition that can be a closed form, whatever it is now.
            let moving = |n: usize| self.closed_form.owner_of(n).is_some();
            if e.kernel.is_some() || nodes.clone().any(moving) {
                model.live_sag_always.push(k);
            } else {
                model.live_sag_inputs.extend(nodes.filter(|&n| part_of(n).is_none()).map(|n| n as u32));
            }
        }
        model.live_sag_inputs.sort_unstable();
        model.live_sag_inputs.dedup();
        self.slow_model = (model).into();
        let mut trail_parts = vec![false; part_count];
        let mut trail_reads: Vec<Vec<usize>> = vec![Vec::new(); part_count];
        for sd in self.slow_model.devs.iter().filter(|sd| sd.class == Class::Stepped && !sd.cold && (self.slow.stress(sd.device).is_some() || self.slow.ptc(sd.device).is_some())) {
            let mut nodes = sd.nodes.clone();
            if let Some(e) = sd.led {
                nodes.extend(self.led_devices[e].junctions.iter().flat_map(|j| [j.anode, j.cathode]));
            }
            for &p in sd.parts.iter().filter(|&&p| self.partition_kinds[p] == PartitionKind::Stepped) {
                trail_parts[p] = true;
                trail_reads[p].extend(nodes.iter().copied().filter(|&n| self.local_index[n].is_none_or(|(q, _)| q != p)));
            }
        }
        for r in &mut trail_reads {
            r.sort_unstable();
            r.dedup();
        }
        self.stepped.trail_parts = trail_parts;
        self.stepped.trail_reads = trail_reads;
        let words = |n: usize| vec![0u64; n.div_ceil(64)];
        self.slow_scratch = SlowScratch {
            pub_flag: vec![false; part_count],
            ptc_since: vec![0.0; device_count],
            cell_bits: words(self.slow_model.cells.len()),
            cell_force: words(self.slow_model.cells.len()),
            cell_gate: vec![GATE_ANY; self.slow_model.cells.len()],
            dev_bits: words(self.slow_model.devs.len()),
            force_bits: words(self.slow_model.devs.len()),
            step_may: self.slow_model.devs.iter().map(|sd| sd.thermal && sd.parts.iter().any(|&p| (sd.kind == kinds::RESISTOR && self.stepped.linear(p)) || (sd.led.is_some() && self.stepped.stateless(p)))).collect(),
            ..SlowScratch::default()
        };
    }

    // ---- the instant ---------------------------------------------------

    pub(super) fn slow_begin_instant(&mut self) {
        self.slow_scratch.journal = 1;
        self.slow_scratch.touched.clear();
        self.slow_scratch.ptc_log.clear();
    }

    pub(super) fn slow_end_instant(&mut self) {
        if self.slow_scratch.journal == 2 {
            self.slow.end_instant();
        }
        self.slow_scratch.journal = 0;
        self.slow_scratch.touched.clear();
        self.slow_scratch.ptc_log.clear();
    }

    /// The slow state for a write: the instant's journal is begun first if a
    /// window is open and it has not been (point 15's first-touch journal,
    /// begun at the first touch). Every write goes through here.
    pub(super) fn sw(&mut self) -> &mut crate::slow::SlowState {
        if self.slow_scratch.journal == 1 {
            self.slow.begin_instant();
            self.slow_scratch.journal = 2;
        }
        &mut self.slow
    }

    /// The instant failed (point 15): the slow state goes back bit for bit,
    /// and every stamp it set this instant is set again from the state it
    /// went back to, which also clears those partitions' caches again (an
    /// entry the failed instant stored under its stamps must not be served).
    /// A window that bumped any `law_gen` clears the junction memo, since a
    /// generation number can recur for another law. The notes since the last
    /// settle are dropped with the instant that made them.
    pub(super) fn slow_rollback_instant(&mut self) {
        // The rolled-back instant may have failed, tripped or recovered a
        // device the probes were rebuilt for.
        if self.slow_scratch.journal == 2 {
            self.probe_version += 1;
        }
        let law_gen_bumped = self.slow_scratch.journal == 2 && self.slow.rollback_instant();
        self.slow_scratch.journal = 0;
        for &(dev, t) in self.slow_scratch.ptc_log.iter().rev() {
            self.slow_scratch.ptc_since[dev as usize] = t;
        }
        self.slow_scratch.ptc_log.clear();
        let touched = std::mem::take(&mut self.slow_scratch.touched);
        for &dev in &touched {
            if let Some(i) = self.slow_index(dev) {
                self.apply_stamp(i, false);
            }
        }
        if law_gen_bumped {
            self.static_solver.clear_junction_memo();
        }
        self.slow_scratch.rail_seg = None;
        // A gate may stand on a driver or a state the instant changed.
        self.slow_scratch.cell_gate.iter_mut().for_each(|g| *g = GATE_ANY);
        self.clear_slow_notes();
    }

    fn clear_slow_notes(&mut self) {
        let s = &mut self.slow_scratch;
        s.live_seen_ok = false;
        for &p in &s.pub_list {
            s.pub_flag[p as usize] = false;
        }
        s.pub_list.clear();
        if std::mem::take(&mut s.cells_any) {
            s.cell_bits.iter_mut().for_each(|w| *w = 0);
            s.cell_force.iter_mut().for_each(|w| *w = 0);
        }
        if std::mem::take(&mut s.devs_any) {
            s.dev_bits.iter_mut().for_each(|w| *w = 0);
            s.force_bits.iter_mut().for_each(|w| *w = 0);
        }
        s.driver_changes.clear();
        s.sag_due.clear();
        s.revisit.clear();
        s.dirty.clear();
        s.republish = false;
    }

    /// Notes the dynamic partitions `written[from..]` names as published
    /// (point 2): a closed-form segment start or re-aim, a stepped commit.
    /// The settle tells a stepped partition that committed at the instant
    /// from one that was only named.
    #[inline]
    pub(super) fn note_written_published(&mut self, from: usize) {
        for k in from..self.written.len() {
            let p = self.written[k] as usize;
            if self.slow_model.part_noted[p] && !self.slow_scratch.pub_flag[p] {
                self.slow_scratch.pub_flag[p] = true;
                self.slow_scratch.pub_list.push(p as u32);
            }
        }
    }

    /// A driver whose committed level the kernel just changed (a commit can
    /// flip a commanded direction without moving a node): its cell is noted
    /// at once, to be observed whatever its gate. A driver
    /// newer than the cell table waits in `driver_changes` for the settle to
    /// extend the table; a driver's cell never changes once it has one.
    #[inline]
    pub(super) fn note_driver_change(&mut self, idx: usize) {
        let s = &mut self.slow_scratch;
        match s.driver_cell.get(idx) {
            Some(&cell) => {
                if cell != u32::MAX {
                    s.cell_force[(cell >> 6) as usize] |= 1 << (cell & 63);
                    s.cells_any = true;
                }
            }
            None => s.driver_changes.push(idx as u32),
        }
    }

    /// W1h H1c: a knob move (`apply_params`) on a rated pot moves its
    /// segments' shares and powers whether or not a node moves (all three of
    /// its pins can be fixed), so it is re-driven at the settle the write ends
    /// with.
    pub(super) fn note_param_write(&mut self, device: usize) {
        if let Some(i) = self.slow_index(device).filter(|&i| matches!(self.slow_model.devs[i].kind, kinds::POTENTIOMETER | kinds::TRIMMER)) {
            self.slow_scratch.revisit.push(i as u32);
            // R90 (a)'s probe reads the segments it was built at.
            self.probe_version += 1;
        }
    }

    fn slow_index(&self, dev: usize) -> Option<usize> {
        self.slow_model.of_device.get(dev).filter(|&&i| i != u32::MAX).map(|&i| i as usize)
    }

    // ---- the settle (point 2) ---------------------------------------------

    /// Point 2's settle and point 14's step 2: re-drives the slow devices of
    /// every partition published since the last settle (all of them at load),
    /// runs the `output_sag` scan and the due windows, and returns the
    /// partitions a latch due at once dirtied.
    ///
    /// An event that falls due at once inside a pass (a PTC recovering, a
    /// latch) asks for its device to be re-driven after its stamp change.
    /// When the pass dirtied a partition or owes a device on fixed nodes its
    /// re-solve, the kernel's next delta cycle re-solves it, evaluates the
    /// readers, and settles again at this instant (RPFIX: the re-solve was
    /// run here, its readers dropped); when it changed no stamp, the re-drive
    /// runs here, in another pass. Each pass re-drives only devices whose event fired in
    /// the pass before, and a re-drive schedules a device's next event from
    /// the state its event just left, a positive time away for every kind;
    /// the passes are capped at one per slow device besides, and a request
    /// left past the cap waits for the next settle, as before.
    pub(super) fn settle_slow(&mut self, now: f64, drivers: &[Driver]) -> Result<Option<Vec<PartitionId>>, String> {
        self.note_rail_segment();
        if self.slow_model.any {
            self.refresh_stress_probes();
        }
        let scheduled = self.pending_schedule.len();
        let mut out = self.settle_pass(now, drivers)?;
        let mut passes = 0;
        while out.as_ref().is_none_or(|d| d.is_empty()) && !self.slow_scratch.republish && !self.slow_scratch.revisit.is_empty() && passes < self.slow_model.devs.len() {
            passes += 1;
            out = self.settle_pass(now, drivers)?;
        }
        if out.as_ref().is_none_or(|d| d.is_empty()) && !self.slow_scratch.republish {
            return Ok((self.pending_schedule.len() != scheduled).then(Vec::new));
        }
        Ok(out)
    }

    /// One pass of [`Self::settle_slow`].
    fn settle_pass(&mut self, now: f64, drivers: &[Driver]) -> Result<Option<Vec<PartitionId>>, String> {
        if !self.slow_model.any {
            self.clear_slow_notes();
            return Ok(None);
        }
        // Most instants of a digital board bring only node and driver notes
        // (the SAP-1 settles 14,000 times a simulated second): those visit
        // and observe what was noted and return, without the general path's
        // lists. Nothing noted at all returns at once.
        let sc = &self.slow_scratch;
        if sc.loaded
            && sc.pub_list.is_empty()
            && sc.revisit.is_empty()
            && sc.driver_changes.is_empty()
            && sc.sag_due.is_empty()
            && !sc.sag_all
            && !sc.republish
            && sc.dirty.is_empty()
            && self.slow_model.live_devs.is_empty()
            && self.slow_model.live_sag.is_empty()
        {
            if !sc.cells_any && !sc.devs_any {
                return Ok(None);
            }
            let scheduled = self.pending_schedule.len();
            self.close_stepped_trail(now);
            self.visit_noted(now);
            self.observe_noted(now, drivers);
            let sc = &self.slow_scratch;
            if sc.dirty.is_empty() && !sc.republish && self.pending_schedule.len() == scheduled {
                return Ok(None);
            }
            return self.finish_slow(now).map(Some);
        }
        let first = !self.slow_scratch.loaded;
        self.slow_scratch.loaded = true;
        let scheduled = self.pending_schedule.len();
        // The lists are taken for the call and handed back emptied, so their
        // buffers outlive it: a settle per instant allocates nothing.
        let mut published = std::mem::take(&mut self.slow_scratch.pub_list);
        let mut revisit = std::mem::take(&mut self.slow_scratch.revisit);
        {
            let s = &mut self.slow_scratch;
            let m = &self.slow_model;
            let mark = |s: &mut SlowScratch, i: u32, force: bool| {
                let (w, bit) = ((i >> 6) as usize, 1u64 << (i & 63));
                s.dev_bits[w] |= bit;
                if force {
                    s.force_bits[w] |= bit;
                }
                s.devs_any = true;
            };
            for &p in &published {
                s.pub_flag[p as usize] = false;
            }
            if first {
                for i in 0..m.devs.len() as u32 {
                    mark(s, i, true);
                }
            } else {
                for &p in &published {
                    let p = p as usize;
                    // A stepped partition named by a call but not committed
                    // at this instant took no step: nothing to close over.
                    if self.partition_kinds[p] == PartitionKind::Stepped && self.stepped.committed(p).is_none_or(|(t, _)| t != now) {
                        continue;
                    }
                    for &i in &m.part_devs[p] {
                        mark(s, i, false);
                    }
                }
                for &i in &m.live_devs {
                    mark(s, i, false);
                }
                for &i in &revisit {
                    mark(s, i, true);
                }
            }
        }
        self.close_stepped_trail(now);
        self.visit_noted(now);
        // A visit may have asked for another (a latch re-drives its device
        // after the re-solve it dirtied): those join the list handed back.
        revisit.clear();
        revisit.append(&mut self.slow_scratch.revisit);
        self.slow_scratch.revisit = revisit;

        // The `output_sag` scan, then the windows that ran out (point 9). A
        // cell is observed when one of its own inputs moved: its pin's node
        // or a supply's node published (noted as it did, node by node, for a
        // static partition; every cell a dynamic one holds or supplies), or
        // its driver changed (noted as it did); every cell of an IC whose
        // window ran out or that sits on a live node. Each at most once a
        // settle, in cell order: cells are independent of each other.
        let mut due = std::mem::take(&mut self.slow_scratch.sag_due);
        self.ensure_driver_cells(drivers);
        let mut still = false;
        if first || std::mem::take(&mut self.slow_scratch.sag_all) {
            for cell in 0..self.slow_model.cells.len() as u32 {
                self.note_cell(cell);
            }
        } else {
            for n in 0..published.len() {
                let p = published[n] as usize;
                if self.partition_kinds[p] == PartitionKind::Static {
                    continue;
                }
                for m in 0..self.slow_model.part_cells[p].len() {
                    let cell = self.slow_model.part_cells[p][m];
                    self.note_cell(cell);
                }
                for m in 0..self.slow_model.part_sag[p].len() {
                    let k = self.slow_model.part_sag[p][m] as usize;
                    self.note_ic(k);
                }
            }
            for n in 0..self.slow_scratch.driver_changes.len() {
                let idx = self.slow_scratch.driver_changes[n] as usize;
                if let Some(&cell) = self.slow_scratch.driver_cell.get(idx).filter(|&&c| c != u32::MAX) {
                    self.note_cell(cell);
                }
            }
            // An observation repeated on the same driver, voltages and power
            // changes nothing (`SagState::observe`), and what moves in a
            // partition or a driver is noted above, so with every other input
            // where the last scan read it there is nothing to scan: most
            // instants of a digital board whose supply holds its setpoint.
            still = self.live_sag_still();
            #[cfg(debug_assertions)]
            if still {
                self.check_live_sag_still(now, drivers);
            }
            for n in 0..if still { self.slow_model.live_sag_always.len() } else { self.slow_model.live_sag.len() } {
                let k = if still { self.slow_model.live_sag_always[n] } else { self.slow_model.live_sag[n] };
                self.note_ic(k as usize);
            }
            for &k in &due {
                self.note_ic(k as usize);
            }
        }
        if !still {
            self.see_live_sag();
        }
        self.slow_scratch.driver_changes.clear();
        self.observe_noted(now, drivers);
        if !due.is_empty() {
            due.sort_unstable();
            due.dedup();
            for &k in &due {
                self.sag_windows(k as usize, now, drivers);
            }
            due.clear();
        }
        due.append(&mut self.slow_scratch.sag_due);
        self.slow_scratch.sag_due = due;
        published.clear();
        published.append(&mut self.slow_scratch.pub_list);
        self.slow_scratch.pub_list = published;
        let dirty = self.finish_slow(now)?;
        // Nothing scheduled, nothing dirtied and no re-solve owed: the kernel
        // has nothing to take from this settle, as when there was nothing to
        // settle.
        if dirty.is_empty() && !self.slow_scratch.republish && self.pending_schedule.len() == scheduled {
            return Ok(None);
        }
        Ok(Some(dirty))
    }

    /// Whether the last scan of the ICs on live nodes read every input of
    /// theirs that no note reports as it stands.
    fn live_sag_still(&self) -> bool {
        self.slow_scratch.live_seen_ok
            && self.holds_active == 0
            && self.slow_model.live_sag_inputs.iter().zip(&self.slow_scratch.live_seen).all(|(&n, v)| self.voltages[n as usize].to_bits() == v.to_bits())
    }

    /// Keeps what this settle's scan reads, for [`Self::live_sag_still`].
    fn see_live_sag(&mut self) {
        let s = &mut self.slow_scratch;
        s.live_seen.clear();
        s.live_seen.extend(self.slow_model.live_sag_inputs.iter().map(|&n| self.voltages[n as usize]));
        s.live_seen_ok = self.holds_active == 0;
    }

    /// The claim a passed-over scan rests on: every cell it would observe,
    /// and no note names, is left as it is.
    #[cfg(debug_assertions)]
    fn check_live_sag_still(&self, now: f64, drivers: &[Driver]) {
        for &k in self.slow_model.live_sag.iter().filter(|k| !self.slow_model.live_sag_always.contains(k)) {
            let e = &self.slow_model.sag_ics[k as usize];
            let power = self.sag_power(k as usize, now);
            for cell in e.first..e.first + e.outputs.len() {
                let noted = (self.slow_scratch.cell_bits[cell >> 6] | self.slow_scratch.cell_force[cell >> 6]) >> (cell & 63) & 1 == 1;
                if noted {
                    continue;
                }
                let (target, v) = self.sag_read(cell, &power, now, drivers);
                let before = self.slow.sag_cell(cell).state;
                let mut after = before;
                after.observe(now, sag::observed(target, v, &power));
                debug_assert_eq!(after, before, "cell {cell} of the IC (device {}) at {now} s: a scan passed over would have moved it", e.device);
            }
        }
    }

    /// Visits each noted device once, ascending, forced if any note forced it.
    #[inline]
    fn visit_noted(&mut self, now: f64) {
        // The trail's devices not otherwise noted still schedule their latch
        // from the drive it left.
        for k in 0..self.slow_scratch.trailed.len() {
            let i = self.slow_scratch.trailed[k];
            let (w, bit) = ((i >> 6) as usize, 1u64 << (i & 63));
            self.slow_scratch.dev_bits[w] |= bit;
            self.slow_scratch.devs_any = true;
        }
        if std::mem::take(&mut self.slow_scratch.devs_any) {
            for w in 0..self.slow_scratch.dev_bits.len() {
                let mut bits = std::mem::take(&mut self.slow_scratch.dev_bits[w]);
                let force = std::mem::take(&mut self.slow_scratch.force_bits[w]);
                while bits != 0 {
                    let b = bits.trailing_zeros();
                    bits &= bits - 1;
                    self.visit(w * 64 + b as usize, now, force >> b & 1 == 1);
                }
            }
        }
        self.slow_scratch.trailed.clear();
    }

    /// Observes each noted cell once, ascending, but for one noted by static
    /// publishes alone that its gate passes over ([`GATE_ANY`]).
    #[inline]
    fn observe_noted(&mut self, now: f64, drivers: &[Driver]) {
        if std::mem::take(&mut self.slow_scratch.cells_any) {
            self.ensure_driver_cells(drivers);
            // An IC's power at `now`, once for its run of cells: `sag_power`
            // reads only the supplies and the hold, which no observation
            // changes, and an IC's cells are consecutive.
            let mut power: Option<(usize, IcPower)> = None;
            for w in 0..self.slow_scratch.cell_bits.len() {
                let force = std::mem::take(&mut self.slow_scratch.cell_force[w]);
                let mut bits = std::mem::take(&mut self.slow_scratch.cell_bits[w]) | force;
                while bits != 0 {
                    let b = bits.trailing_zeros();
                    bits &= bits - 1;
                    let cell = w * 64 + b as usize;
                    if force >> b & 1 == 0 && self.gate_passes(cell) {
                        continue;
                    }
                    self.sag_observe(cell, now, drivers, &mut power);
                }
            }
        }
    }

    /// Whether cell `cell`'s gate passes over a static publish of its nodes.
    #[inline]
    fn gate_passes(&self, cell: usize) -> bool {
        let dir = match self.slow_scratch.cell_gate[cell] {
            GATE_QUIET => return true,
            GATE_HIGH => sag::Dir::High,
            GATE_LOW => sag::Dir::Low,
            _ => return false,
        };
        let info = &self.slow_model.cells[cell];
        !sags(info, dir, self.voltages[info.node as usize])
    }

    /// The common tail of the settle, a slow event and a reset: the dirtied
    /// partitions, ascending. A fixed device's re-solve stays owed in
    /// `republish`, for the kernel's delta cycle.
    fn finish_slow(&mut self, now: f64) -> Result<Vec<PartitionId>, String> {
        let _ = now;
        if self.slow_scratch.dirty.is_empty() {
            return Ok(Vec::new());
        }
        let mut dirty = std::mem::take(&mut self.slow_scratch.dirty);
        dirty.sort_unstable();
        dirty.dedup();
        Ok(dirty)
    }

    /// Ruling R71 (b) (ACC-A's 507/4 and 55/2): every step a stepped
    /// partition committed since the last settle closes its slow devices'
    /// stress and PTC integrators over that step, at the step's own end
    /// voltages and its own CC rail. The published values are not them: a
    /// re-seed at an event replaces them, a clamp or catch-up commits several
    /// steps before one publish, and a hub node is republished at the rail
    /// the loop moved to (55/2's PTC read 1 mV under its step's own end and
    /// tripped at the host's step). A latch the step's end drive reaches
    /// inside the step fires now, recorded where the integral crossed.
    /// Ruling R90 (a): every partition's rated stepped devices still able to
    /// fail (not failed, a PTC not tripped), handed to the stepped planner,
    /// which reads each trial's stress ratios from them
    /// (`SteppedSolver::set_stress_probes`). Rebuilt when one fails or a PTC
    /// trips or recovers (`probe_version`), so a plan never cuts for a device
    /// gone open or misses one come back.
    pub(super) fn refresh_stress_probes(&mut self) {
        if self.probes_at.is_some_and(|v| v == u64::MAX || v == self.probe_version) {
            return;
        }
        self.probes_at = Some(self.probe_version);
        let mut any = false;
        for p in 0..self.slow_model.part_devs.len() {
            let mut probes = Vec::new();
            for &i in &self.slow_model.part_devs[p] {
                let sd = &self.slow_model.devs[i as usize];
                if sd.class != Class::Stepped || sd.cold || self.slow.is_failed(sd.device) || sd.nodes.len() < 2 && sd.led.is_none() {
                    continue;
                }
                let (a, b) = (sd.nodes.first().copied().unwrap_or(0), sd.nodes.get(1).copied().unwrap_or(0));
                match sd.kind {
                    kinds::RESISTOR if sd.p_max > 0.0 => probes.push(stepped::StressProbe::Resistor { a, b, r: sd.record[0], r_power: sd.r_power, p_max: sd.p_max }),
                    kinds::FUSE => {
                        use kinds::fuse_param::*;
                        if sd.record[I_RATING] > 0.0 {
                            probes.push(stepped::StressProbe::Fuse { a, b, r_normal: sd.record[R_NORMAL], i_rating: sd.record[I_RATING] });
                        }
                    }
                    kinds::PTC_FUSE => {
                        if let Some(e) = self.slow.ptc(sd.device).filter(|e| !e.tripped) {
                            probes.push(stepped::StressProbe::Ptc { a, b, params: e.params });
                        }
                    }
                    kinds::RESISTOR => {}
                    // P0-SG: a rated pot is a rated stepped device too, read at
                    // its live segments (a knob write bumps `probe_version`).
                    kinds::POTENTIOMETER | kinds::TRIMMER => {
                        use kinds::pot_param::*;
                        let params = self.live_params.get(&sd.program_device).map_or(sd.record.as_slice(), |p| p.as_slice());
                        probes.push(stepped::StressProbe::Pot { cw: sd.nodes[0], wiper: sd.nodes[1], ccw: sd.nodes[2], r_cw: params[R_CW], r_ccw: params[R_CCW], p_max: sd.record[P_MAX] });
                    }
                    _ => {
                        if let Some(e) = sd.led.map(|e| &self.led_devices[e]) {
                            if let Some(m) = led::if_max(&e.device).filter(|&m| m > 0.0) {
                                probes.push(stepped::StressProbe::Led { device: std::rc::Rc::new(e.device.clone()), junctions: std::rc::Rc::new(e.junctions.clone()), if_max: m });
                            }
                        }
                    }
                }
            }
            any |= !probes.is_empty();
            self.stepped.set_stress_probes(p, probes);
        }
        if !any && !self.slow_model.devs.iter().any(|sd| sd.class == Class::Stepped && !sd.cold && (self.slow.is_failed(sd.device) || self.slow.ptc(sd.device).is_some_and(|p| p.tripped))) {
            self.probes_at = Some(u64::MAX);
        }
    }

    /// A PTC trip or recovery fired at `now` through the settle's own path
    /// (`fire_since`), for a test that needs two in one settle.
    #[cfg(test)]
    pub(super) fn debug_ptc_event(&mut self, dev: usize, trip: bool, now: f64) {
        let i = self.slow_index(dev).expect("a slow device");
        self.fire_since(i, if trip { SlowEventKind::PtcTrip } else { SlowEventKind::PtcRecover }, now, now);
    }

    /// Ruling R90 (a)'s agreement check: for each rated stepped device, the
    /// ratio its drives carry and the one the stepped planner's probe reads,
    /// both at the published voltages.
    #[cfg(test)]
    pub(super) fn probe_agreement(&self, now: f64) -> Vec<(u32, f64, f64)> {
        let mut out = Vec::new();
        for p in 0..self.slow_model.part_devs.len() {
            let probes = self.stepped.debug_probe_list(p);
            let mut k = 0;
            for &i in &self.slow_model.part_devs[p] {
                let sd = &self.slow_model.devs[i as usize];
                if sd.class != Class::Stepped || sd.cold || self.slow.is_failed(sd.device) || k >= probes.len() {
                    continue;
                }
                let d = self.drives(i as usize, now);
                let q = match (d.stress, d.ptc) {
                    (Some(StressDrive::Constant { q, .. }), _) => q,
                    (_, Some(PtcDrive::Stress(StressDrive::Constant { q, .. }))) => q,
                    _ => continue,
                };
                if q < 0.0 {
                    continue;
                }
                let (pq, _) = probes[k].ratio(&|n| self.voltages[n]);
                out.push((sd.kind, q, pq));
                k += 1;
            }
        }
        out
    }

    /// Device `i`'s drives at committed step `c`'s start state (at `c.t0`)
    /// and at its end state (at `c.t1`), each read with the step's own
    /// voltages over the published ones.
    fn step_drives(&mut self, i: usize, c: &stepped::Committed) -> (Option<Drives>, Drives) {
        let start = c.start.as_ref().map(|s| self.drives_over(i, s, c.t0));
        let end: Vec<(usize, f64)> = c.nodes.iter().chain(c.rail.iter()).copied().collect();
        (start, self.drives_over(i, &end, c.t1))
    }

    fn drives_over(&mut self, i: usize, over: &[(usize, f64)], at: f64) -> Drives {
        let saved: Vec<(usize, f64)> = over.iter().map(|&(n, _)| (n, self.voltages[n])).collect();
        for &(n, v) in over {
            self.voltages[n] = v;
        }
        let drives = self.drives(i, at);
        for (n, v) in saved.into_iter().rev() {
            self.voltages[n] = v;
        }
        drives
    }

    fn close_stepped_trail(&mut self, now: f64) {
        if self.stepped.trail.is_empty() {
            return;
        }
        let trail = std::mem::take(&mut self.stepped.trail);
        for c in &trail {
            // Ruling R90 (a): the next step's reach from this step's devices,
            // and whether any of them is stressed.
            let mut reach = f64::INFINITY;
            let mut watch = false;
            for k in 0..self.slow_model.part_devs[c.p].len() {
                let i = self.slow_model.part_devs[c.p][k] as usize;
                let sd = &self.slow_model.devs[i];
                let dev = sd.device;
                if sd.class != Class::Stepped || sd.cold || self.slow.is_failed(dev) {
                    continue;
                }
                let (start, drives) = self.step_drives(i, c);
                watch |= drives.stress.is_some_and(|d| d.stressed()) || matches!(drives.ptc, Some(PtcDrive::Stress(d)) if d.stressed());
                if let Some(s0) = start.as_ref() {
                    let h = c.t1 - c.t0;
                    if let (Some(a), Some(b)) = (s0.stress, drives.stress) {
                        reach = reach.min(StressDrive::stress_reach(a, b, h));
                    }
                    if let (Some(PtcDrive::Stress(a)), Some(PtcDrive::Stress(b))) = (s0.ptc, drives.ptc) {
                        reach = reach.min(StressDrive::stress_reach(a, b, h));
                    }
                }
                let mut due = None;
                if let (Some(new), true) = (drives.stress, self.slow.stress(dev).is_some()) {
                    // Rulings R80 (a), R84 (B): the step holds its mean's
                    // pieces in order, and the end drive from its end.
                    let mean = start.as_ref().and_then(|d| d.stress).map_or(StepMean::whole(new), |s0| StressDrive::over_step(s0, new));
                    let s = self.sw().stress_mut(dev).expect("checked above");
                    match s.run_step(&mean, c.t0, c.t1) {
                        Some(t) => due = Some((t, SlowEventKind::StressLatch)),
                        None => s.drive = new,
                    }
                }
                if let Some(PtcDrive::Stress(new)) = drives.ptc.filter(|_| self.slow.ptc(dev).is_some_and(|p| !p.tripped)) {
                    let mean = match start.as_ref().and_then(|d| d.ptc) {
                        Some(PtcDrive::Stress(s0)) => StressDrive::over_step(s0, new),
                        _ => StepMean::whole(new),
                    };
                    let e = self.sw().ptc_mut(dev).expect("checked above");
                    match e.run_step(&mean, c.t0, c.t1) {
                        Some(t) if due.is_none_or(|(d, _)| t < d) => due = Some((t, SlowEventKind::PtcTrip)),
                        Some(_) => {}
                        None => e.set_drive(PtcDrive::Stress(new)),
                    }
                }
                self.slow_scratch.trailed.push(i as u32);
                if let Some((t, kind)) = due {
                    self.fire_since(i, kind, now, t);
                }
            }
            self.stepped.set_stress_reach(c.p, reach);
            self.stepped.set_stress_watch(c.p, watch);
        }
        let mut trail = trail;
        trail.clear();
        self.stepped.trail = trail;
    }

    /// W3R6 item 2: the earliest event stepped device `i` schedules: its
    /// latch (ruling R71 (b), `next_latch`), and for a regime kernel its
    /// thermal shutdown or restart, a stamp (its forced regime) that takes
    /// effect at its crossing inside the host step, not at the step's end.
    fn stepped_next(&self, i: usize) -> Option<(f64, SlowEventKind)> {
        let dev = self.slow_model.devs[i].device;
        let latch = self.slow.next_latch(dev);
        let shut = self.slow.thermal(dev).filter(|_| devices::kernel::is_regime_kind(self.slow_model.devs[i].kind)).and_then(|th| {
            let kind = if th.shutdown { SlowEventKind::ShutdownRestart } else { SlowEventKind::ShutdownTrip };
            th.shutdown_time().map(|t| (t, kind))
        });
        match (latch, shut) {
            (Some(a), Some(b)) => Some(if b.0 < a.0 { b } else { a }),
            (a, b) => a.or(b),
        }
    }

    /// When stepped device `i`'s integral crosses its latch (or, for a regime
    /// kernel, its temperature its shutdown or restart: `stepped_next`) on
    /// the drive its pending trial ends with (the first of its stepped
    /// partitions with one), from where it stands, with what crosses there,
    /// and that trial's end; `None` without a pending trial. Writes nothing.
    fn pending_latch(&mut self, i: usize, now: f64) -> Option<(f64, Option<SlowEventKind>, f64)> {
        let _ = now;
        let dev = self.slow_model.devs[i].device;
        let c = self.slow_model.devs[i].parts.iter().filter(|&&p| self.partition_kinds[p] == PartitionKind::Stepped).find_map(|&p| self.stepped.pending_end(p, &self.voltages))?;
        // The trial's step is judged as its commit will close it (ruling R80
        // (a), R84 (B)): on the mean of its start and end drives.
        let (start, drives) = self.step_drives(i, &c);
        let stress = match (drives.stress, self.slow.stress(dev)) {
            (Some(drive), Some(s)) if !self.slow.is_failed(dev) => {
                let mean = start.as_ref().and_then(|d| d.stress).map_or(StepMean::whole(drive), |s0| StressDrive::over_step(s0, drive));
                let mut s = *s;
                s.run_step(&mean, c.t0, c.t1)
            }
            _ => None,
        };
        let trip = match (drives.ptc, self.slow.ptc(dev)) {
            (Some(PtcDrive::Stress(drive)), Some(e)) if !e.tripped => {
                let mean = match start.as_ref().and_then(|d| d.ptc) {
                    Some(PtcDrive::Stress(s0)) => StressDrive::over_step(s0, drive),
                    _ => StepMean::whole(drive),
                };
                let mut e = *e;
                e.run_step(&mean, c.t0, c.t1)
            }
            _ => None,
        };
        // W3R6: the backward rule holds the step's end power over it.
        let shut = match (drives.power, self.slow.thermal(dev)) {
            (Some(power), Some(th)) if devices::kernel::is_regime_kind(self.slow_model.devs[i].kind) => {
                let mut th = *th;
                th.close(c.t0);
                th.drive = power;
                let kind = if th.shutdown { SlowEventKind::ShutdownRestart } else { SlowEventKind::ShutdownTrip };
                th.shutdown_time().map(|t| (t, kind))
            }
            _ => None,
        };
        let mut best: Option<(f64, SlowEventKind)> = None;
        for cand in [stress.map(|t| (t, SlowEventKind::StressLatch)), trip.map(|t| (t, SlowEventKind::PtcTrip)), shut].into_iter().flatten() {
            if best.is_none_or(|(b, _)| cand.0 < b) {
                best = Some(cand);
            }
        }
        Some((best.map_or(f64::INFINITY, |b| b.0), best.map(|b| b.1), c.t1))
    }

    /// The start of the step a stepped device's visit at `now` closes over
    /// (the latest of its stepped partitions committed at `now`), or `None`
    /// when none was: then the window runs from its last visit, as before.
    ///
    /// Defect B (cold 668/1): a visit that wrote nothing (an idle device, R38
    /// (a)) leaves the integrator's `t0` where it was, so the backward rule
    /// held what the next visit read over every quiet step since. A clock
    /// edge pulled a CC rail from 9.8 V to -1.4 V; rated R1-7 (84.7 ohm, 31
    /// mW), idle on an 8.6 uF settled at the old rail since 9.3 ms, read
    /// 47/s and was charged it back to then: S = 7 and burnt at the edge,
    /// where the discharge the edge starts gives S = 0.016. What a partition
    /// publishes after a re-solve at `now` is no step's end and starts at
    /// `now` (`SteppedSolver::step_start`).
    fn step_start(&self, i: usize, now: f64) -> Option<f64> {
        let sd = &self.slow_model.devs[i];
        sd.parts.iter().filter(|&&p| self.partition_kinds[p] == PartitionKind::Stepped).filter_map(|&p| self.stepped.step_start(p, now)).reduce(f64::max)
    }

    /// One device's visit (point 2): close each integrator over what drove
    /// it, set the new drive, handle what is due at once, and schedule the
    /// next event. A device whose drives are unchanged is left alone, so a
    /// quiet device is never written; `force` re-drives and reschedules it
    /// anyway (its pending event was consumed, or a reset made it stale).
    fn visit(&mut self, i: usize, now: f64, force: bool) {
        // R38 (a): a cold device's drive is idle at every voltage the circuit
        // can reach, so a visit, forced or not, would write nothing.
        if self.slow_model.devs[i].cold || (!force && led_quiet(&self.slow_model, &self.slow, &self.voltages, i)) {
            return;
        }
        // R132: a thermal device whose voltage stayed within its gate since
        // its last visit keeps its drive (`thermal_gate_skips`).
        if !force && self.thermal_gate_skips(i, now) {
            return;
        }
        let (dev, class) = (self.slow_model.devs[i].device, self.slow_model.devs[i].class);
        let backward = class == Class::Stepped;
        // The backward rule holds what this visit reads over the step just
        // committed, and over no more: up to the step's start each
        // integrator runs on the drive it had.
        let from = if backward { self.step_start(i, now) } else { None };
        // The trail closed it over the step it just committed, at the step's
        // own voltages, and left that drive: a re-seed at `now` starts the
        // published one instead.
        let kept = backward && from.is_some_and(|t| t < now) && self.slow_scratch.trailed.contains(&(i as u32));
        let failed = self.slow.is_failed(dev);
        let drives = self.drives(i, now);
        let mut wrote = false;
        if let (Some(new), Some(old)) = (drives.stress, self.slow.stress(dev).copied()) {
            // R38 (a): a closed-form segment that stays under the rate's zero
            // level is idle too, unless it is a rail-driven anchor, whose
            // exponential holds only until its re-anchor.
            let new_quiet = !new.accumulates() || (drives.redrive_by == f64::INFINITY && !new.accumulates_after(now));
            let idle = old.s0 == 0.0 && !old.drive.accumulates_after(old.t0) && new_quiet;
            if kept {
                wrote = true;
            } else if !failed && !idle && (backward || old.drive != new) {
                let s = self.sw().stress_mut(dev).expect("checked above");
                if backward {
                    if let Some(t) = from {
                        s.close(t);
                    }
                    s.drive = new;
                    s.close(now);
                } else {
                    s.close(now);
                    s.drive = new;
                }
                wrote = true;
            }
        }
        if let (Some(new), Some(old)) = (drives.power, self.slow.thermal(dev).copied()) {
            let zero = PowerDrive::Constant(0.0);
            let idle = old.temp0 == old.cfg.ambient_c && old.drive == zero && new == zero;
            if !idle && (backward || old.drive != new) {
                // RAMP14: the stretch since the integrator's last close, a
                // divider node's or an LED's motion along the step.
                let stepped = backward && old.t0 < now && self.slow_scratch.step_may.get(i).copied().unwrap_or(true) && self.close_step_power(i, dev, old.t0, from, now);
                let th = self.sw().thermal_mut(dev).expect("checked above");
                if backward {
                    if !stepped {
                        if let Some(t) = from {
                            th.close(t);
                        }
                    }
                    th.drive = new;
                    th.close(now);
                } else {
                    th.close(now);
                    th.drive = new;
                }
                wrote = true;
            }
            // R132: the gate this visit leaves (none where it does not apply).
            if self.thermal_gate {
                let (v, g) = match new {
                    PowerDrive::Constant(p) => self.thermal_gate_width(i, p, now),
                    PowerDrive::Squared { .. } | PowerDrive::Sine { .. } | PowerDrive::Line { .. } | PowerDrive::ExpLin { .. } => (0.0, 0.0),
                };
                let th = self.slow.thermal(dev).expect("checked above");
                if th.gate_v.to_bits() != v.to_bits() || th.gate_g.to_bits() != g.to_bits() {
                    let th = self.sw().thermal_mut(dev).expect("checked above");
                    th.gate_v = v;
                    th.gate_g = g;
                }
            }
            // Point 4, stepped partitions: `T_hold := T` after every committed
            // step, classic's one-step lag, with no event and no re-seed.
            let th = *self.slow.thermal(dev).expect("checked above");
            if backward && self.slow_model.devs[i].kind == kinds::LED && !failed && th.t_hold.to_bits() != th.temp0.to_bits() {
                self.sw().thermal_mut(dev).expect("checked above").t_hold = th.temp0;
                self.slow_counts[3] += 1;
                self.stamp_changed(i, now, false);
            }
        }
        if let (Some(new), Some(old)) = (drives.ptc, self.slow.ptc(dev).copied()) {
            let idle = !old.tripped && old.stress == 0.0 && matches!((old.drive, new), (PtcDrive::Stress(a), PtcDrive::Stress(b)) if !a.accumulates() && !b.accumulates());
            if kept && !old.tripped {
                wrote = true;
            } else if !idle && (backward || !ptc_same(old.drive, new, now)) {
                let e = self.sw().ptc_mut(dev).expect("checked above");
                if backward {
                    if let Some(t) = from {
                        e.close(t);
                    }
                    e.set_drive(new);
                    e.close(now);
                } else {
                    e.close(now);
                    e.set_drive(new);
                }
                wrote = true;
            }
        }
        // What is due at once happens inside this instant (point 5): a latch,
        // a boundary, a trip or a recovery. A device changes state at each, so
        // this ends; the bound only guards a broken invariant.
        for _ in 0..8 {
            match self.slow.next_event(dev) {
                Some((t, kind)) if is_due(t, now) => {
                    self.fire(i, kind, now);
                    wrote = true;
                }
                _ => break,
            }
        }
        if wrote {
            self.slow_counts[0] += 1;
        }
        // Ruling R71 (b): a stepped device's latch is scheduled from the drive
        // its step ended with, so it fires where its stress crosses inside the
        // step that follows; at the end of a step it crossed in, it latches at
        // that commit. It schedules nothing else between steps, but a regime
        // kernel's thermal shutdown or restart (`stepped_next`).
        if backward && (wrote || force) {
            let token = self.sw().bump_token(dev);
            if let Some((t, _)) = self.stepped_next(i) {
                self.pending_schedule.push((t, EventKind::Slow { device: DeviceId(dev as u32), token: token & !crate::events::SLOW_ANCHOR }));
            }
        }
        // RAMP10: a drive held over a pin's known motion (a ramp segment, a
        // running ramp's pin) is re-driven by its deadline even when this
        // visit wrote nothing: under its stress limit, or at zero power, it
        // is quiet now and not at the deadline (`moving_drive_by`).
        let anchor = wrote || (!backward && drives.redrive_by.is_finite() && self.on_known_motion(i, now));
        if !backward && (wrote || force || anchor) {
            let next = self.sw().reschedule(dev);
            if let Some((t, _, token)) = next {
                // The token's top bit marks a re-anchor, so a device's own
                // event never carries it (a token wraps in 2^31 reschedules).
                self.pending_schedule.push((t, EventKind::Slow { device: DeviceId(dev as u32), token: token & !crate::events::SLOW_ANCHOR }));
            }
            // R21: the re-anchor, under the same token, so any later visit
            // that reschedules retires it. Only one before the device's own
            // event, which re-drives it anyway, and only for a drive this
            // visit wrote: a quiet device is not re-anchored.
            let by = drives.redrive_by.max(now + REDRIVE_MIN_DT);
            if anchor && drives.redrive_by.is_finite() && next.is_none_or(|(t, _, _)| by < t) {
                let token = self.slow.token(dev) | crate::events::SLOW_ANCHOR;
                self.pending_schedule.push((by, EventKind::Slow { device: DeviceId(dev as u32), token }));
            }
        }
    }

    /// The voltage R132's gate reads for device `i`, if the gate may cover
    /// it: a thermal resistor or single-junction `led` whose power is held
    /// constant over its interval (a static or fixed-pair device, off a CC
    /// rail capacitor's segment), outside any power hold (an LED beside a
    /// sliding chip blends two solves, ruling R103 (b)).
    #[inline]
    fn thermal_gate_volts(&self, i: usize) -> Option<f64> {
        let sd = &self.slow_model.devs[i];
        if !sd.thermal || !matches!(sd.class, Class::Static | Class::FixedPair) || self.hub.as_ref().is_some_and(|h| h.state.cap_seg.is_some()) {
            return None;
        }
        match sd.kind {
            kinds::RESISTOR => Some(self.voltages[sd.nodes[0]] - self.voltages[sd.nodes[1]]),
            kinds::LED if self.holds_active == 0 => {
                let e = &self.led_devices[sd.led?];
                match &e.junctions[..] {
                    [j] if !e.absent() => Some(self.voltages[j.anode] - self.voltages[j.cathode]),
                    _ => None,
                }
            }
            _ => None,
        }
    }

    /// R132: whether a non-forced visit of device `i` would only re-close its
    /// thermal interval at a power within R130's tolerance of the one it
    /// holds, so it may keep it: its voltage within `gate_g` of where its
    /// last visit left it (`thermal_gate_width` derives the width), nothing
    /// failed, its stress idle (the width keeps it idle), and no slow event
    /// of its own due. Its published power and temperature between visits
    /// are then within the bound the width was derived for.
    fn thermal_gate_skips(&self, i: usize, now: f64) -> bool {
        if !self.thermal_gate {
            return false;
        }
        let dev = self.slow_model.devs[i].device;
        let Some(th) = self.slow.thermal(dev) else { return false };
        if !(th.gate_g > 0.0) {
            return false;
        }
        let Some(v) = self.thermal_gate_volts(i) else { return false };
        if !((v - th.gate_v).abs() <= th.gate_g) || self.slow.is_failed(dev) || self.slow.ptc(dev).is_some() {
            return false;
        }
        if self.slow.stress(dev).is_some_and(|s| s.s0 != 0.0 || s.drive.accumulates()) {
            return false;
        }
        !self.slow.next_event(dev).is_some_and(|(t, _)| is_due(t, now))
    }

    /// R132's gate for device `i` after a visit that left it the constant
    /// power `p`, as `(v, g)`: its voltage `v` and the width `g` it may move
    /// by before its next visit, or `g = 0` where the gate does not apply.
    ///
    /// The bound (core/README.md, Readouts, "The thermal voltage gate"): a
    /// skipped visit holds `p = P(v)` where the device dissipates `P(v')`,
    /// `|v' - v| <= g`. `P` is convex on the window (`v^2 / R`; `v I(v)` of
    /// the junction law, an exponential continued by its tangent, for `v >
    /// 0`), so its largest change there is at an end: `dP = max(P(v + g) -
    /// P(v), P(v - g) - P(v))` in magnitude. R130 asks of the power `|dP| <=
    /// 1e-3 P' + 1e-9 W` of the true `P'`, which holds when `dP <= (1e-3 p +
    /// 1e-9) / 1.001`; of the temperature, a one-pole of the power (a
    /// contraction: its error never exceeds `R_theta` times the power's),
    /// `R_theta dP <= 1e-3 C + 1e-3 rise`, the rise taken at its least over
    /// the interval (`min` of the rise now and the held power's own, `R_theta
    /// (p (1 - 1e-3) - 1e-9)`, toward which it moves); an LED's junction,
    /// which feeds its law, within a tenth of `THERMAL_BAND_C` (1e-3 C, as R130's tests hold it; R132 allows 0.01 C) as well. Half of the smaller budget
    /// is spent, for margin. The width also keeps the stress drive idle at
    /// every voltage in it (a resistor's overload rate, an LED's current
    /// against `ifMax`), so no latch can start unseen.
    fn thermal_gate_width(&self, i: usize, p: f64, now: f64) -> (f64, f64) {
        let none = (0.0, 0.0);
        let Some(v) = self.thermal_gate_volts(i) else { return none };
        let sd = &self.slow_model.devs[i];
        let dev = sd.device;
        let Some(th) = self.slow.thermal(dev) else { return none };
        let (r_theta, ambient) = (th.cfg.r_theta, th.cfg.ambient_c);
        if !(r_theta > 0.0) || th.cfg.shutdown.is_some() || th.shutdown || self.slow.is_failed(dev) || !(p >= 0.0) || !v.is_finite() {
            return none;
        }
        let rise = (th.temperature_at(now) - ambient).min(r_theta * (p * (1.0 - 1e-3) - 1e-9)).max(0.0);
        let mut tol_t = 1e-3 + 1e-3 * rise;
        if sd.kind == kinds::LED {
            tol_t = tol_t.min(crate::slow::thermal::THERMAL_BAND_C / 10.0);
        }
        let budget = 0.5 * (tol_t / r_theta).min((1e-3 * p + 1e-9) / 1.001);
        if !(budget > 0.0) {
            return none;
        }
        let g = match sd.kind {
            kinds::RESISTOR => {
                let r = sd.record[0];
                if !(r > 0.0) {
                    return none;
                }
                // (2 |v| g + g^2) / R = budget, in its cancellation-free form.
                let g = r * budget / (v.abs() + (v * v + r * budget).sqrt());
                if sd.p_max > 0.0 {
                    let w = v.abs() + g;
                    let k = if sd.r_power > 0.0 { sd.r_power / (r * r * sd.p_max) } else { 0.0 };
                    if !(failures::resistor_overload(w, r, sd.r_power, sd.p_max).rate <= 0.0 && k * w * w - 1.0 <= 0.0) {
                        return none;
                    }
                }
                g
            }
            _ => {
                let e = &self.led_devices[sd.led.expect("an LED")];
                let j = e.junctions[0];
                if !(v > 0.0) {
                    return none;
                }
                let power = |x: f64| (x * j.law.current(x)).max(0.0);
                let p0 = power(v);
                // A first guess from the slope at the window's top, checked at
                // both ends and halved until it holds.
                let h = 1e-6 * v.max(1e-3);
                let slope = ((power(v + h) - p0) / h).abs();
                let mut g = if slope > 0.0 { budget / slope } else { 1e-3 };
                g = g.min(0.5 * v).min(0.05);
                let mut ok = false;
                for _ in 0..8 {
                    if (power(v + g) - p0).abs() <= budget && (p0 - power(v - g)).abs() <= budget {
                        ok = true;
                        break;
                    }
                    g *= 0.5;
                }
                if !ok {
                    return none;
                }
                // The stress stays idle: the peak current at the window's top
                // under `ifMax`.
                let if_max = led::if_max(&e.device).unwrap_or(0.0);
                let top = led::peak_current_with(&e.device, &e.junctions, |n| if n == j.anode { self.voltages[n] + g } else { self.voltages[n] });
                if !(if_max > 0.0 && failures::led_failed(top, if_max).rate <= 0.0) {
                    return none;
                }
                g
            }
        };
        if g > 0.0 && g.is_finite() {
            (v, g)
        } else {
            none
        }
    }

    /// A due event of device `i` at `now` (points 3-10): the event is the
    /// transition, so nothing is re-tested against its threshold.
    fn fire(&mut self, i: usize, kind: SlowEventKind, now: f64) {
        self.fire_since(i, kind, now, now);
    }

    /// [`Self::fire`], its latch or trip recorded at `since` (at or before
    /// `now`): where a stepped device's integral crossed inside a step
    /// committed earlier in the instant (ruling R71 (b)).
    fn fire_since(&mut self, i: usize, kind: SlowEventKind, now: f64, since: f64) {
        let dev = self.slow_model.devs[i].device;
        match kind {
            SlowEventKind::StressLatch => {
                if let Some(s) = self.sw().stress_mut(dev) {
                    s.close(now);
                }
                // W3-T2c: a transistor's latch is an advisory warning
                // (channel 1): no failed flag, no stamp change, no re-solve;
                // the revisit idles its drive. `since` where the integral
                // crossed, `value` the current at `now` (classic: the
                // committed step's, SC:726-728).
                if is_transistor(self.slow_model.devs[i].kind) {
                    // Classic drops the integrator at the latch
                    // (`failureStress.delete`) and skips the warned part.
                    if let Some(s) = self.sw().stress_mut(dev) {
                        s.reset(now);
                        s.drive = StressDrive::IDLE;
                    }
                    let sd = &self.slow_model.devs[i];
                    let (d, limit) = (sd.program_device, transistor_i_c_max(sd.kind, &sd.record));
                    let value = self.kernel_element_current(d, now).abs();
                    let key = overcurrent_key(d);
                    self.sw().latch_warning(LatchRecord { device: key.device, code: key.code, pin: key.pin, since, value, limit, aux: 0.0 });
                    self.slow_scratch.revisit.push(i as u32);
                    return;
                }
                let (code, value, limit) = self.latch_values(i, now);
                // An array channel's record names its array, with the channel
                // in `pin` (0-based: classic's `pinId` is `ch<pin + 1>`); its
                // key alone opens.
                let sd = &self.slow_model.devs[i];
                let (device, pin) = (sd.program_device as u32, sd.channel.map_or(-1, |c| c as i32));
                self.sw().latch_key(LatchRecord { device, code: code as u32, pin, since, value, limit, aux: 0.0 }, Some(dev));
                self.probe_version += 1;
                self.slow_counts[2] += 1;
                self.stamp_changed(i, now, true);
            }
            SlowEventKind::ThermalBoundary => {
                self.sw().thermal_mut(dev).expect("a boundary needs a thermal entry").rearm(now);
                self.slow_counts[3] += 1;
                self.stamp_changed(i, now, true);
            }
            SlowEventKind::ShutdownTrip | SlowEventKind::ShutdownRestart => {
                self.sw().thermal_mut(dev).expect("a shutdown needs a thermal entry").fire_shutdown(now);
                // W3R5 item 3: a regime kernel's shutdown is a stamp (its
                // forced regime), its partitions re-seeded at the trip.
                if devices::kernel::is_regime_kind(self.slow_model.devs[i].kind) {
                    self.stamp_changed(i, now, true);
                } else {
                    self.slow_scratch.revisit.push(i as u32);
                }
            }
            SlowEventKind::PtcTrip => {
                let e = self.sw().ptc_mut(dev).expect("a trip needs a PTC");
                e.close(now);
                e.trip(now);
                self.probe_version += 1;
                let old = self.slow_scratch.ptc_since[dev];
                if self.window {
                    self.slow_scratch.ptc_log.push((dev as u32, old));
                }
                self.slow_scratch.ptc_since[dev] = since;
                self.slow_counts[2] += 1;
                self.stamp_changed(i, now, true);
            }
            SlowEventKind::PtcRecover => {
                let e = self.sw().ptc_mut(dev).expect("a recovery needs a PTC");
                e.close(now);
                e.recover(now);
                self.probe_version += 1;
                self.slow_counts[2] += 1;
                self.stamp_changed(i, now, true);
            }
        }
    }

    /// The one entry point for a slow change that alters a stamp (point 12,
    /// `mark_device_changed`): bumps the junction's `law_gen`, sets the
    /// device's stamp everywhere it is read ([`Self::apply_stamp`]), and with
    /// `dirty` marks every partition it touches dirty (their caches are
    /// cleared by the static solver), or, with none, republishes its current
    /// and the source KCL at this instant. A stepped `T_hold` lag passes
    /// `dirty = false`: it forces no re-seed (point 4).
    fn stamp_changed(&mut self, i: usize, now: f64, dirty: bool) {
        let _ = now;
        let dev = self.slow_model.devs[i].device;
        self.sw().bump_law_gen(dev);
        self.apply_stamp(i, true);
        if self.window && !self.slow_scratch.touched.contains(&dev) {
            self.slow_scratch.touched.push(dev);
        }
        if !dirty {
            return;
        }
        let parts = &self.slow_model.devs[i].parts;
        if parts.is_empty() {
            self.slow_scratch.republish = true;
        }
        self.slow_scratch.dirty.extend(parts.iter().map(|&p| PartitionId(p as u32)));
        // A device straight from the rail to a fixed node is a direct device
        // of the hub, which no partition re-solve reports (Rails point 2), as
        // a switch toggle there is.
        if let Some(hub) = self.hub.as_mut() {
            let d = self.slow_model.devs[i].program_device;
            let direct = hub.direct_devices.binary_search(&d).is_ok() || hub.direct_junctions.iter().any(|&k| self.junctions[k as usize].device == d) || hub.direct_kernels.binary_search(&(d as u32)).is_ok();
            if direct {
                hub.dirty = true;
            }
        }
        self.slow_scratch.revisit.push(i as u32);
    }

    /// Device `i`'s stamp, set from the slow state wherever it is read: a
    /// resistor's, fuse's or PTC's params with the slow flag
    /// (`devices::slow_flag`: the static base, `live_params` for a dynamic
    /// partition, the KCL contributions), an LED device's junctions (failed
    /// ones dropped, a held law applied) in the static solver, the stepped
    /// shapes, the source KCL list and the readout. A pure function of the
    /// slow state, so a rollback sets it again from the restored state, with
    /// `clear_caches` off: the static solver's window has put its caches back.
    fn apply_stamp(&mut self, i: usize, clear_caches: bool) {
        let sd = &self.slow_model.devs[i];
        let (dev, kind) = (sd.device, sd.kind);
        let failed = self.slow.is_failed(dev);
        let tripped = self.slow.ptc(dev).is_some_and(|p| p.tripped);
        let law_gen = self.slow.law_gen(dev);
        if let Some(c) = sd.channel {
            self.apply_channel_stamp(i, c, clear_caches);
            return;
        }
        // W3R5 item 3: a regime kernel's thermal shutdown is a forced regime
        // (classic's `thermalShutdown ? 3`), in the program-wide copy (KCL,
        // readouts, the thermal drive) and every stepped shape holding it.
        if devices::kernel::is_regime_kind(kind) {
            let on = self.slow.thermal(dev).is_some_and(|t| t.shutdown);
            self.kernels.set_shutdown(dev as u32, on);
            self.stepped.set_shutdown(dev as u32, on);
            return;
        }
        match kind {
            kinds::POTENTIOMETER | kinds::TRIMMER => {
                // The flag rides on the live params (`devices::slow_flag`),
                // which every path reads: `live_params` for a dynamic owner,
                // the KCL list and a knob move's checks; the static solver's
                // own copy through its stamp state.
                let (dynamic_owner, kcl) = (sd.dynamic_owner, sd.kcl);
                let current = self.live_params.get(&dev).cloned().unwrap_or_else(|| sd.record.clone());
                let params = devices::with_slow_flag(kind, &current, failed);
                self.live_params.insert(dev, params.clone());
                if !dynamic_owner {
                    self.set_static_stamp(dev, StampState { failed, tripped: false, law: None, law_gen }, clear_caches);
                }
                if let Some(pos) = kcl {
                    let kd = &mut self.kcl_devices[pos];
                    kd.contributions = KclDevice::resolve_contributions(kd.kind, &kd.nodes, &params);
                }
            }
            kinds::RESISTOR | kinds::FUSE | kinds::PTC_FUSE => {
                let flag = failed || tripped;
                let params = devices::with_slow_flag(kind, &sd.record, flag);
                let (dynamic_owner, kcl) = (sd.dynamic_owner, sd.kcl);
                if dynamic_owner {
                    if flag {
                        self.live_params.insert(dev, params.clone());
                    } else {
                        self.live_params.remove(&dev);
                    }
                } else {
                    self.set_static_stamp(dev, StampState { failed, tripped, law: None, law_gen }, clear_caches);
                }
                if let Some(pos) = kcl {
                    let kd = &mut self.kcl_devices[pos];
                    kd.contributions = KclDevice::resolve_contributions(kd.kind, &kd.nodes, &params);
                }
            }
            _ => {
                let law = self.held_law(i);
                if self.slow_model.devs[i].static_stamps {
                    self.set_static_stamp(dev, StampState { failed, tripped: false, law, law_gen }, clear_caches);
                }
                for &k in &self.slow_model.junctions_of[i] {
                    let k = k as usize;
                    let base = law.unwrap_or(self.slow_model.load_laws[k]);
                    // A failed junction is skipped by every KCL walk this solver
                    // runs; the zero law keeps the hub's direct-device sums from
                    // carrying its old current (W1f's `direct_at`).
                    self.junctions[k].law = if failed { led::JunctionLaw { is: 0.0, ..base } } else { base };
                }
                if let (Some(law), Some(e)) = (law, self.slow_model.devs[i].led) {
                    for j in &mut self.led_devices[e].junctions {
                        j.law = law;
                    }
                    if !super::junction_current_bounded(&law) {
                        self.lazy_static_ok = false;
                    }
                }
                let lists: Vec<(usize, Vec<DynJunction>)> = self
                    .slow_model
                    .stepped_junctions
                    .iter()
                    .filter(|(_, full)| full.iter().any(|(d, _)| *d == dev))
                    .map(|(p, full)| {
                        let list = full
                            .iter()
                            .filter(|(d, _)| !self.slow.is_failed(*d))
                            .map(|(d, j)| {
                                let mut j = *j;
                                if let Some(law) = self.slow_index(*d).and_then(|k| self.held_law(k)) {
                                    j.law = law;
                                }
                                j
                            })
                            .collect();
                        (*p, list)
                    })
                    .collect();
                for (p, list) in lists {
                    self.stepped.set_junctions(p, list);
                }
            }
        }
    }

    /// W1h H1c: array channel `c`'s stamp (slow device `i`, a plain resistor
    /// record under its own key): open while its key is failed. The channel
    /// as every solver stamps it (the static base and the hub shape through
    /// `set_channel_open`, a dynamic partition through `live_params` under
    /// the key), and the array as a whole, whose KCL contributions, channel
    /// currents and `elementI` read the open-channel mask of all four keys.
    fn apply_channel_stamp(&mut self, i: usize, c: usize, clear_caches: bool) {
        let sd = &self.slow_model.devs[i];
        let (key, d, kcl, dynamic_owner) = (sd.device, sd.program_device, sd.kcl, sd.dynamic_owner);
        let open = self.slow.is_failed(key);
        if dynamic_owner {
            if open {
                self.live_params.insert(key, devices::with_slow_flag(kinds::RESISTOR, &sd.record, true));
            } else {
                self.live_params.remove(&key);
            }
        } else {
            // The partitions it touches are the channel's own (`parts`), which
            // `stamp_changed` marks dirty.
            self.static_solver.set_channel_open(key, open, clear_caches);
        }
        let base = key - c;
        let mask = (0..devices::ARRAY_CHANNEL_PINS.len()).filter(|&k| self.slow.is_failed(base + k)).fold(0u32, |m, k| m | 1 << k);
        let Some(e) = self.array_devices.iter_mut().find(|e| e.device_index == d) else { return };
        e.params = devices::with_array_open_mask(&e.params, mask);
        let params = e.params.clone();
        if let Some(pos) = kcl {
            let kd = &mut self.kcl_devices[pos];
            kd.contributions = KclDevice::resolve_contributions(kd.kind, &kd.nodes, &params);
        }
    }

    /// The static solver's half of a stamp change: `mark_device_changed`
    /// (point 12), or, putting a rolled-back state back, the same stamps with
    /// the caches its window already restored.
    fn set_static_stamp(&mut self, dev: usize, state: StampState, clear_caches: bool) {
        if clear_caches {
            self.static_solver.mark_device_changed(dev, state);
        } else {
            self.static_solver.set_device_stamp(dev, state, false);
        }
    }

    /// A plain `led` with a thermal identity: its law at `T_hold` (point 4).
    fn held_law(&self, i: usize) -> Option<led::JunctionLaw> {
        let sd = &self.slow_model.devs[i];
        if sd.kind != kinds::LED || !sd.thermal {
            return None;
        }
        let t_hold = self.slow.thermal(sd.device)?.t_hold;
        led::led_law_at(&self.led_devices[sd.led?].device, t_hold)
    }

    // ---- drives ------------------------------------------------------------

    /// A node's voltage as a closed form for a closed-form device: `None`
    /// when its segment is not one exponential (the caller holds the
    /// published value instead).
    ///
    /// On a segment a known rail drives (ruling R21) it is the segment's own
    /// exponential re-anchored at `now` through the node's exact value, with
    /// the instant by which it must be anchored again
    /// ([`super::closed_form::ClosedFormSolver::driven_anchor`]), each pin's
    /// share of the tolerance being half of [`DRIVE_TOL_V`] plus
    /// [`DRIVE_TOL_REL`]; infinity for any other node.
    fn node_v(&self, node: usize, now: f64) -> Option<(NodeV, f64)> {
        if self.local_index[node].is_some_and(|(p, _)| self.partition_kinds[p] == PartitionKind::ClosedForm) {
            if let Some((v_inf, v0, t0, tau)) = self.closed_form.node_trajectory(node) {
                return Some((NodeV::Exp(ExpVoltage::from_trajectory(v_inf, v0, t0, tau)), f64::INFINITY));
            }
            let (v_inf, v_now, tau, by) = self.closed_form.driven_anchor(node, now, 0.5 * DRIVE_TOL_V, 0.5 * DRIVE_TOL_REL)?;
            Some((NodeV::Exp(ExpVoltage::from_trajectory(v_inf, v_now, now, tau)), now + by))
        } else {
            Some((NodeV::Fixed(self.voltages[node]), f64::INFINITY))
        }
    }

    /// `V(pins[0]) - V(pins[1])` over a closed-form segment (points 3 and 5),
    /// anchored at `now`, with the instant it must be anchored again by.
    fn segment_volts(&self, i: usize, now: f64) -> Option<(ExpVoltage, f64)> {
        let sd = &self.slow_model.devs[i];
        self.pair_volts(i, sd.nodes[0], sd.nodes[1], now)
    }

    /// [`Self::segment_volts`] for the pin pair `(n0, n1)` of device `i`: a
    /// pot's segment (W1h H1c) as a two-terminal device's whole voltage.
    fn pair_volts(&self, i: usize, n0: usize, n1: usize, now: f64) -> Option<(ExpVoltage, f64)> {
        let sd = &self.slow_model.devs[i];
        if matches!(sd.class, Class::Static | Class::FixedPair) {
            return self.rail_volts(i, n0, n1, now).or_else(|| self.ramp_pin_volts(i, n0, n1, now));
        }
        if sd.class != Class::ClosedForm {
            return None;
        }
        // R29: on a linear segment a rail drives, the device's own voltage,
        // anchored with the lag in its asymptote (`driven_device`).
        let rail = self.hub.as_ref().map(|h| h.node);
        let driven = sd.parts.iter().copied().find(|&p| self.partition_kinds[p] == PartitionKind::ClosedForm && self.closed_form.is_driven(p));
        if let Some(p) = driven {
            let pin = |node: usize| {
                if self.local_index[node].is_some_and(|(q, _)| q == p) {
                    DevicePin::Node(node)
                } else if Some(node) == rail {
                    DevicePin::Rail
                } else {
                    DevicePin::Fixed(self.voltages[node])
                }
            };
            let pins = [(pin(n0), 1.0), (pin(n1), -1.0)];
            if let Some((v_inf, v_at, tau, by)) = self.closed_form.driven_device(p, &pins, now, DEVICE_TOL_V, DEVICE_TOL_REL) {
                return Some((ExpVoltage::from_trajectory(v_inf, v_at, now, tau), now + by));
            }
        }
        let ((mut a, mut by_a), (mut b, mut by_b)) = (self.node_v(n0, now)?, self.node_v(n1, now)?);
        // A pin on the rail of a partition the rail drives (R21): the rail's
        // exact value now, anchored like the other pin, not the last one the
        // hub published.
        if let Some(rail) = rail {
            if let Some(p) = driven.filter(|_| n0 == rail || n1 == rail) {
                if let Some((u, by)) = self.closed_form.driven_rail(p, now, 0.5 * DRIVE_TOL_V, 0.5 * DRIVE_TOL_REL) {
                    if n0 == rail {
                        (a, by_a) = (NodeV::Fixed(u), now + by);
                    } else {
                        (b, by_b) = (NodeV::Fixed(u), now + by);
                    }
                }
            }
        }
        let v = match (a, b) {
            (NodeV::Exp(a), NodeV::Exp(b)) => a.minus(b),
            (NodeV::Exp(a), NodeV::Fixed(vb)) => a.offset(vb),
            (NodeV::Fixed(va), NodeV::Exp(b)) => b.from_fixed(va),
            (NodeV::Fixed(_), NodeV::Fixed(_)) => return None,
        };
        Some((v, by_a.min(by_b)))
    }

    /// RAMP10 (B): a ramp's corner that leaves `node` where it was (a ramp's
    /// start, or an end the reads already published) publishes nothing, but
    /// it changes how the node moves: the static and fixed-pair devices on it
    /// are re-driven, so a drive held over the ramp (`ramp_pin_volts`)
    /// starts, or ends, at the corner and not at the next host stop.
    pub(super) fn note_ramp_corner(&mut self, node: usize, now: f64) {
        if !self.slow_model.any {
            return;
        }
        for i in 0..self.slow_model.devs.len() {
            let sd = &self.slow_model.devs[i];
            if !sd.cold && matches!(sd.class, Class::Static | Class::FixedPair) && sd.nodes.contains(&node) {
                // A corner may solve nothing (RAMP6), so no settle would
                // visit it: its re-anchor, one floor step after the corner
                // (an event at the corner's own instant split a budgeted
                // run from an unsplit one, R86 (a)).
                let dev = sd.device;
                let token = self.slow.token(dev) | crate::events::SLOW_ANCHOR;
                self.pending_schedule.push((now + REDRIVE_MIN_DT, EventKind::Slow { device: DeviceId(dev as u32), token }));
            }
        }
    }

    /// R30: notes every static or fixed-pair device the rail reaches when the
    /// CC rail capacitor's segment is not the one the last settle saw.
    fn note_rail_segment(&mut self) {
        let Some(hub) = self.hub.as_ref() else { return };
        if self.slow_scratch.rail_seg.as_ref().is_some_and(|s| *s == hub.state.cap_seg) {
            return;
        }
        self.slow_scratch.rail_seg = Some(hub.state.cap_seg.clone());
        let rail = hub.node;
        for i in 0..self.slow_model.devs.len() {
            let sd = &self.slow_model.devs[i];
            if !sd.cold && matches!(sd.class, Class::Static | Class::FixedPair) && sd.nodes.iter().any(|&n| n == rail || self.static_solver.hub_node_line(n).is_some()) {
                self.slow_scratch.dev_bits[i >> 6] |= 1 << (i & 63);
                self.slow_scratch.devs_any = true;
            }
        }
    }

    /// Ruling R30: a static or fixed-pair device's voltage while the CC rail
    /// capacitor's segment moves the rail, `V = c + σ u` over its pins (the
    /// rail, a static hub node's line `a + s u`, a fixed value). On a segment
    /// that is one exponential (no coupled modes) and lines that are exact (a
    /// linear hub partition), `V` is that exponential: exact, with nothing to
    /// re-anchor. Otherwise it is held at its value now, `c + σ u(now)`, for
    /// `tol / (|σ| S)`, `S = Σ|s_k|` bounding the rail's slope from now on.
    /// `None` without a segment (the rail moves only at its events, which
    /// publish) or for a device the rail does not reach (`σ = 0`).
    fn rail_volts(&self, i: usize, n0: usize, n1: usize, now: f64) -> Option<(ExpVoltage, f64)> {
        let hub = self.hub.as_ref()?;
        let seg = hub.state.cap_seg.as_ref()?;
        let rail = hub.node;
        // `c_rate`: how the pins held at their published value move on (a
        // running ramp's node), for a ramp segment's deadline only.
        let (mut c, mut sigma, mut exact, mut c_rate) = (0.0, 0.0, true, 0.0);
        for (node, sign) in [(n0, 1.0), (n1, -1.0)] {
            if node == rail {
                sigma += sign;
            } else if let Some((a, s)) = self.static_solver.hub_node_line(node) {
                exact &= self.static_solver.hub_node_line_exact(node).is_some();
                c += sign * a;
                sigma += sign * s;
            } else if seg.ramp != 0.0 {
                // RAMP9: a pin a running ramp moves is read where the ramp
                // has it now (a re-drive is no publish), and moves on at its
                // slope while the ramp runs.
                c += sign * self.wave.value(node, now, &self.voltages).unwrap_or(self.voltages[node]);
                if let Some((slope, from, until)) = self.wave.node_ramp_span(node) {
                    if from <= now && now < until {
                        c_rate += sign * slope;
                    }
                }
            } else {
                c += sign * self.voltages[node];
            }
        }
        if sigma == 0.0 {
            return None;
        }
        if exact && seg.modes.is_none() && seg.k > 0.0 && seg.ramp == 0.0 {
            // `u = u0 + slope φ_k(t - t0)`, as a ramp from `c + σ u0`: its
            // asymptote `u0 + slope/k` can lie far past where CV ends the
            // segment, and `a + b e^(-s/tau)` would cancel (W1gV3).
            let v = ExpVoltage::ramp(c + sigma * seg.u0, -sigma * seg.slope / seg.k, 1.0 / seg.k, seg.t0);
            return Some((v, f64::INFINITY));
        }
        let v_at = c + sigma * seg.at(now);
        if seg.ramp != 0.0 {
            return Some((ExpVoltage::new(v_at, 0.0, 1.0, now), self.ramp_redrive_by(i, n0, n1, v_at, sigma, c_rate, seg, now)));
        }
        let slope: f64 = seg.modes_at(now).iter().map(|&(_, s)| s.abs()).sum();
        let tol = DEVICE_TOL_V + DEVICE_TOL_REL * v_at.abs();
        let by = if slope > 0.0 { now + tol / (sigma.abs() * slope) } else { f64::INFINITY };
        Some((ExpVoltage::new(v_at, 0.0, 1.0, now), by))
    }

    /// RAMP22: device `i`'s voltage between pins `(n0, n1)` on a CC rail
    /// segment a running ramp moves (`seg.ramp != 0`, one exponential, every
    /// pin on the rail, on an exact hub line or held), as its exact path:
    /// `c + σ u(t)` plus the held pins' own ramps, `u = u0 + A φ_k(s) + ramp
    /// s` (`A = slope - α ramp`), an exponential onto a line. Re-driven by
    /// the end of the first pin ramp that ends (the segment itself ends at a
    /// regime change or its ramp's end, where `note_rail_segment`
    /// re-drives). `None` wherever [`Self::rail_volts`] has no ramp segment
    /// or holds the drive for another reason (coupled modes, an inexact
    /// line), so the held drive and its re-anchors stand there.
    fn ramp_seg_volts(&self, i: usize, n0: usize, n1: usize, now: f64) -> Option<(ExpLinVoltage, f64)> {
        self.ramp_seg_pair(i, n0, n1, now).filter(|p| p.2).map(|(v, by, _)| (v, by))
    }

    /// RAMP23: [`Self::ramp_seg_volts`] for a pin pair that may be off the
    /// rail altogether (`false`: its two pins' held values and their own
    /// ramps, a line in the segment's frame), as a pot's other segment is.
    fn ramp_seg_pair(&self, i: usize, n0: usize, n1: usize, now: f64) -> Option<(ExpLinVoltage, f64, bool)> {
        let hub = self.hub.as_ref()?;
        let seg = hub.state.cap_seg.as_ref().filter(|g| g.ramp != 0.0 && g.modes.is_none() && g.k > 0.0)?;
        if !matches!(self.slow_model.devs[i].class, Class::Static | Class::FixedPair) {
            return None;
        }
        let rail = hub.node;
        let (mut c, mut sigma, mut m, mut by) = (0.0, 0.0, 0.0, f64::INFINITY);
        for (node, sign) in [(n0, 1.0), (n1, -1.0)] {
            if node == rail {
                sigma += sign;
            } else if let Some((a, s)) = self.static_solver.hub_node_line(node) {
                self.static_solver.hub_node_line_exact(node)?;
                c += sign * a;
                sigma += sign * s;
            } else {
                // As `rail_volts`: where the ramp has the pin now, moving on
                // at its slope until it ends.
                let v = self.wave.value(node, now, &self.voltages).unwrap_or(self.voltages[node]);
                match self.wave.node_ramp_span(node) {
                    Some((slope, from, until)) if from <= now && now < until => {
                        c += sign * (v - slope * (now - seg.t0));
                        m += sign * slope;
                        by = by.min(until);
                    }
                    _ => c += sign * v,
                }
            }
        }
        let a = seg.slope - seg.alpha * seg.ramp;
        let e = ExpVoltage::ramp(c + sigma * seg.u0, -sigma * a / seg.k, 1.0 / seg.k, seg.t0);
        Some((ExpLinVoltage { e, m: m + sigma * seg.ramp }, by, sigma != 0.0))
    }

    /// RAMP9 (R179): when device `i`'s drive between pins `(n0, n1)`, held
    /// at `v` on a CC rail segment a running ramp moves (`seg.ramp != 0`, no
    /// exact form), must be re-driven ([`Self::moving_drive_by`]). The
    /// segment's motion from `now` is known: `u(now + τ) = u(now) + u' τ - a
    /// (τ - φ_k(τ))`, `a = u' - ramp`, and the held pins move at `c_rate` (a
    /// running ramp's node), so the device's voltage moves by at most `B τ +
    /// A τ^2 / 2`, `B = |σ u' + c_rate|`, `A = |σ a| k` (`0 <= τ - φ_k(τ) <= k
    /// τ^2 / 2`). Not the slope bound `Σ|s_k|` of a segment without a ramp:
    /// the exponential and the ramp's line oppose at a segment's start (the
    /// rail is still at the load), and summed they re-anchored every 2 ns
    /// (250-500 per 1 us window on 50-psu). The segment itself ends at the
    /// ramp's window end and a regime change, where `note_rail_segment`
    /// re-drives.
    #[allow(clippy::too_many_arguments)]
    fn ramp_redrive_by(&self, i: usize, n0: usize, n1: usize, v: f64, sigma: f64, c_rate: f64, seg: &crate::rails::CapSeg, now: f64) -> f64 {
        let du = seg.slope_at(now);
        let b = (sigma * du + c_rate).abs();
        let a = (sigma * (du - seg.ramp)).abs() * seg.k;
        self.moving_drive_by(i, n0, n1, v, b, a, now)
    }

    /// RAMP9/RAMP10: the instant device `i`'s drive between pins `(n0, n1)`,
    /// held at `v` while its voltage moves by at most `b τ + a τ^2 / 2` in
    /// `τ` from `now`, must be re-driven: that bound's root at the width `w`
    /// the drive may move by. A thermal device's `w` is its share of the
    /// slow model's tolerance ([`Self::ramp_drive_width`]). A stress drive
    /// is a threshold, not an integral, under its limit (the integrator only
    /// bleeds there): its `w` is the distance from `|v|` to the limit
    /// ([`Self::stress_level`]), so the deadline is where the bound first
    /// reaches the limit, from either side. A drive with neither is held
    /// (infinity), as is one the bound never moves. Bounded below by
    /// [`REDRIVE_MIN_DT`] where it is scheduled.
    #[allow(clippy::too_many_arguments)]
    fn moving_drive_by(&self, i: usize, n0: usize, n1: usize, v: f64, b: f64, a: f64, now: f64) -> f64 {
        let mut w = if self.slow_model.devs[i].thermal { self.ramp_drive_width(i, v, now) } else { f64::INFINITY };
        if let Some(level) = self.stress_level(i, n0, n1) {
            w = w.min((v.abs() - level).abs());
            // RAMP11 (0a): above it the stress integral is the time to
            // failure, so the rate is held to R29's tolerance there.
            if v.abs() > level {
                w = w.min(DEVICE_TOL_V + DEVICE_TOL_REL * v.abs());
            }
        }
        if !(w < f64::INFINITY) {
            return f64::INFINITY;
        }
        let den = b + (b * b + 2.0 * a * w).sqrt();
        if den > 0.0 { now + 2.0 * w / den } else { f64::INFINITY }
    }

    /// RAMP10: whether static or fixed-pair device `i`'s drive is held over
    /// a known motion with a deadline of [`Self::moving_drive_by`]: a CC rail
    /// segment a running ramp moves, or a pin a ramp moves now.
    fn on_known_motion(&self, i: usize, now: f64) -> bool {
        let sd = &self.slow_model.devs[i];
        matches!(sd.class, Class::Static | Class::FixedPair)
            && (self.hub.as_ref().and_then(|h| h.state.cap_seg.as_ref()).is_some_and(|s| s.ramp != 0.0)
                || sd.nodes.iter().any(|&n| self.wave.node_ramp_span(n).is_some_and(|(_, from, until)| from <= now && now < until)))
    }

    /// RAMP10: the voltage across pins `(n0, n1)` of device `i` at which its
    /// stress rate turns positive (`k V^2 = c`, as [`Self::drives`] builds
    /// it): a resistor's `1/sqrt(k)`, a fuse's `rNormal iRating`, a pot
    /// segment's `sqrt(r limit)`, a PTC's hold voltage (`iHold rNormal`)
    /// untripped or its cool level tripped. Infinity for a rate that can
    /// never turn positive; `None` for a kind with no such level.
    fn stress_level(&self, i: usize, n0: usize, n1: usize) -> Option<f64> {
        let sd = &self.slow_model.devs[i];
        let positive = |x: f64| if x > 0.0 { x } else { f64::INFINITY };
        match sd.kind {
            kinds::RESISTOR if sd.p_max > 0.0 => {
                let r = sd.record[0];
                let k = if sd.r_power > 0.0 { sd.r_power / (r * r * sd.p_max) } else { 0.0 };
                Some(if k > 0.0 { (1.0 / k).sqrt() } else { f64::INFINITY })
            }
            kinds::FUSE => {
                use kinds::fuse_param::*;
                Some(positive((sd.record[R_NORMAL] * sd.record[I_RATING]).abs()))
            }
            kinds::POTENTIOMETER | kinds::TRIMMER => {
                use kinds::pot_param::*;
                let params = self.live_params.get(&sd.program_device).map_or(sd.record.as_slice(), |p| p.as_slice());
                let (r_cw, r_ccw, p_max) = (params[R_CW], params[R_CCW], sd.record[P_MAX]);
                let r = if n0 == sd.nodes[0] && n1 == sd.nodes[1] { r_cw } else { r_ccw };
                Some(positive((r * failures::pot_segment_limit(r, r_cw, r_ccw, p_max)).sqrt()))
            }
            kinds::PTC_FUSE => {
                let e = self.slow.ptc(sd.device)?;
                let p = e.params;
                Some(positive(if e.tripped { p.cool_current_limit() * p.resistance(true) } else { p.i_hold * p.r_normal }))
            }
            _ => None,
        }
    }

    /// RAMP10 (B): a static or fixed-pair device with a pin a running ramp
    /// moves, off any CC rail segment (a CV rail, or none): nothing publishes
    /// between host stops and the ramp's corners, so its drive was held at
    /// the last publish. Its voltage is read where the ramp has it now (a
    /// re-drive is no publish). Only for kinds whose drive reads this voltage
    /// (a resistor, fuse, pot or PTC); `None` when no pin is on a running ramp.
    ///
    /// RAMP12: the motion is exactly linear until the first moving pin's ramp
    /// ends, so the drive is that line, as `ExpVoltage`'s ramp form with a
    /// time constant [`RAMP_PIN_TAU_SPANS`] times the span (its curvature is
    /// `s/(2 tau)` of the motion, under 1e-12), which the stress and thermal
    /// integrators take exactly (rating crossings solved in closed form), and
    /// it is re-anchored once, one floor step past the ramp's end. a1baf5b
    /// held it constant and re-anchored it at R29's width above a rating:
    /// ~25,000 re-anchors on each 1.1 ms edge of 2575 tpl 2 (resistor 19,
    /// rated 1.2 V, on the pulse), so the budget-split run tripped R86 (c)'s
    /// progress floor (RAMP12 0b).
    fn ramp_pin_volts(&self, i: usize, n0: usize, n1: usize, now: f64) -> Option<(ExpVoltage, f64)> {
        let sd = &self.slow_model.devs[i];
        if !matches!(sd.kind, kinds::RESISTOR | kinds::FUSE | kinds::POTENTIOMETER | kinds::TRIMMER | kinds::PTC_FUSE) {
            return None;
        }
        let (mut v, mut rate, mut moving, mut end) = (0.0, 0.0, false, f64::INFINITY);
        for (node, sign) in [(n0, 1.0), (n1, -1.0)] {
            match self.wave.node_ramp_span(node) {
                Some((slope, from, until)) if from <= now && now < until => {
                    moving = true;
                    v += sign * self.wave.value(node, now, &self.voltages).unwrap_or(self.voltages[node]);
                    rate += sign * slope;
                    end = end.min(until);
                }
                _ => v += sign * self.voltages[node],
            }
        }
        if !moving {
            return None;
        }
        if rate == 0.0 || !end.is_finite() {
            return Some((ExpVoltage::new(v, 0.0, 1.0, now), self.moving_drive_by(i, n0, n1, v, rate.abs(), 0.0, now)));
        }
        // Past the end the line runs on for the floor step only: a re-anchor
        // at the corner's own instant would split a budgeted run from an
        // unsplit one (R86 (a), as `note_ramp_corner`).
        let tau = RAMP_PIN_TAU_SPANS * (end - now).max(REDRIVE_MIN_DT);
        Some((ExpVoltage::ramp(v, -rate * tau, tau, now), end + REDRIVE_MIN_DT))
    }

    /// RAMP14: how stepped partition `p`'s pins `(n0, n1)` follow its
    /// boundary nodes, `V(n0) - V(n1)` moving by `sum c_w dV_w`, as `(w,
    /// c_w)`: a pin free in `p` through `dx/dV_w = A^-1 c_w`
    /// (`SteppedSolver::linear_system`), a pin on the boundary node itself by
    /// 1. The columns are solved once per plan: kept with the bits of the
    /// system they came from, and solved again only when those move (a knob,
    /// a switch, a failure). `None` for a partition with state or anything
    /// nonlinear. RAMP17: kept under the key of the branches that stamp the
    /// system ([`crate::solve::branch_key`]), so a step whose key holds
    /// builds no matrix; the terms are written to `terms`.
    fn step_terms(&mut self, p: usize, n0: usize, n1: usize, terms: &mut Vec<(usize, f64)>) -> Option<()> {
        if !self.stepped.linear(p) {
            return None;
        }
        let mut key = self.slow_scratch.step_key.take();
        crate::solve::linear_elements(self.stepped.shape_of(p)?, &self.live_params, |pa, pb, g, _| crate::solve::branch_key(&mut key, pa, pb, g));
        let found = self.slow_scratch.step_sens.iter().position(|e| e.0 as usize == p);
        let k = match found {
            Some(k) if crate::solve::same_key(&self.slow_scratch.step_sens[k].1, &key) => {
                self.slow_scratch.step_key.put(key);
                k
            }
            found => {
                let Some((a, cols)) = self.stepped.linear_system(p, &self.live_params) else {
                    self.slow_scratch.step_key.put(key);
                    return None;
                };
                let n = (a.len() as f64).sqrt() as usize;
                let lu = crate::lu::lu_factor(a, n).ok()?;
                let mut solved = Vec::with_capacity(cols.len());
                for (w, mut c) in cols {
                    lu.solve(&mut c).ok()?;
                    if !c.iter().all(|v| v.is_finite()) {
                        return None;
                    }
                    solved.push((w as u32, c));
                }
                let entry = (p as u32, key, solved);
                match found {
                    Some(k) => {
                        self.slow_scratch.step_sens[k] = entry;
                        k
                    }
                    None => {
                        self.slow_scratch.step_sens.push(entry);
                        self.slow_scratch.step_sens.len() - 1
                    }
                }
            }
        };
        for (node, sign) in [(n0, 1.0), (n1, -1.0)] {
            let mut add = |w: usize, c: f64| match terms.iter_mut().find(|t| t.0 == w) {
                Some(t) => t.1 += c,
                None => terms.push((w, c)),
            };
            match self.local_index[node] {
                Some((q, l)) if q == p => {
                    for (w, col) in &self.slow_scratch.step_sens[k].2 {
                        add(*w as usize, sign * col[l]);
                    }
                }
                Some(_) => {}
                None => add(node, sign),
            }
        }
        terms.retain(|t| t.1 != 0.0);
        Some(())
    }

    /// RAMP14: thermal resistor `i`'s power from `t0` (where its integrator
    /// stands) to `now` on a stateless linear stepped partition (a divider
    /// node) the ramps or a sine on its boundary move, with the instant it
    /// holds from: the device's voltage is its value at `now` plus `sum c_w
    /// (V_w(t) - V_w(now))` ([`Self::step_terms`]), a line back to where the
    /// ramps' slope began (or `t0`), the sine's own closed form, or with no
    /// wave moving, a CC rail's exponential segment over the committed step
    /// `[step, now]` (as `rail_volts`), which the integrator takes exactly. The backward rule held the step's end
    /// value over it, first order in the step (3.35 C off the fine reference
    /// at one step per 0.1 s, RAMP12 0d). `None` for anything else, or when
    /// nothing moves the pins.
    fn step_power(&mut self, i: usize, t0: f64, step: f64, now: f64) -> Option<(PowerDrive, f64)> {
        let sd = &self.slow_model.devs[i];
        if sd.kind != kinds::RESISTOR || !sd.thermal || self.slow.is_failed(sd.device) || !(sd.record[0] > 0.0) {
            return None;
        }
        let (r, n0, n1) = (sd.record[0], sd.nodes[0], sd.nodes[1]);
        let p = sd.parts.iter().copied().find(|&p| self.partition_kinds[p] == PartitionKind::Stepped)?;
        let mut terms = self.slow_scratch.step_terms.take();
        let out = self.step_terms(p, n0, n1, &mut terms).and_then(|()| self.step_power_terms(&terms, t0, step, now, r, n0, n1));
        self.slow_scratch.step_terms.put(terms);
        out
    }

    /// RAMP17: [`Self::step_power`] past its partition's terms.
    #[allow(clippy::too_many_arguments)]
    fn step_power_terms(&self, terms: &[(usize, f64)], t0: f64, step: f64, now: f64, r: f64, n0: usize, n1: usize) -> Option<(PowerDrive, f64)> {
        let (mut rate, mut b, mut form, mut ok, mut start) = (0.0, 0.0, None::<(f64, f64, f64)>, true, t0);
        for &(w, c) in terms {
            if self.wave.sine_term(w).is_some() {
                // RAMP16: one `sine_term` walk (`sine_motion` is `None`
                // without one).
                if let Some((amp, omega, d, phi)) = self.wave.sine_motion(w, t0) {
                    ok &= form.is_none_or(|f| f == (omega, d, phi));
                    form = Some((omega, d, phi));
                    b += c * amp;
                } else {
                    ok = false;
                }
            } else {
                let (slope, since) = self.wave.node_rate_since(w, now);
                if slope != 0.0 {
                    rate += c * slope;
                    start = start.max(since);
                }
            }
        }
        let v_now = self.voltages[n0] - self.voltages[n1];
        // The CC rail through the partition's rail column, where its
        // segment is one exponential (as `rail_volts`' exact branch).
        let rail = self.hub.as_ref().and_then(|h| {
            let c = terms.iter().find(|t| t.0 == h.node)?.1;
            let seg = h.state.cap_seg.as_ref().filter(|g| g.modes.is_none() && g.k > 0.0 && g.ramp == 0.0 && g.slope != 0.0)?;
            let base = v_now - c * seg.at(now);
            Some(ExpVoltage::ramp(base + c * seg.u0, -c * seg.slope / seg.k, 1.0 / seg.k, seg.t0))
        });
        // RAMP22: the same rail on a segment a running ramp moves, `u0 + A
        // φ_k + ramp s`, with the partition's own pin ramps (`rate`, from
        // `start`) as one exponential onto a line; from where both hold.
        let ramp_rail = self.hub.as_ref().and_then(|h| {
            let c = terms.iter().find(|t| t.0 == h.node)?.1;
            let seg = h.state.cap_seg.as_ref().filter(|g| g.modes.is_none() && g.k > 0.0 && (g.ramp != 0.0 || rate != 0.0))?;
            let from = if rate != 0.0 { start } else { t0.max(step) };
            if !(from >= seg.t0 && from < now) {
                return None;
            }
            let base = v_now - c * seg.at(now) - rate * (now - seg.t0);
            let e = ExpVoltage::ramp(base + c * seg.u0, -c * (seg.slope - seg.alpha * seg.ramp) / seg.k, 1.0 / seg.k, seg.t0);
            Some((ExpLinVoltage { e, m: c * seg.ramp + rate }, from))
        });
        match form {
            _ if !ok => None,
            None if ramp_rail.is_some() && (rate != 0.0 || rail.is_none()) => ramp_rail.map(|(v, from)| (PowerDrive::ExpLin { gain: 1.0 / r, v }, from)),
            // The segment is re-anchored at each step: over the committed
            // step `[step, now]` only, which lies in one.
            None if rate == 0.0 => rail.filter(|_| t0.max(step) < now).map(|v| (PowerDrive::Squared { gain: 1.0 / r, v }, t0.max(step))),
            Some((omega, d, phi)) if rate == 0.0 && b != 0.0 => {
                let mut v = SineVoltage { k: 0.0, b, omega, d, phi };
                v.k = v_now - b * v.theta(now).sin();
                Some((PowerDrive::Sine { gain: 1.0 / r, v }, t0))
            }
            None if rate != 0.0 && start < now => {
                let tau = RAMP_PIN_TAU_SPANS * (now - start).max(REDRIVE_MIN_DT);
                Some((PowerDrive::Squared { gain: 1.0 / r, v: ExpVoltage::ramp(v_now - rate * (now - start), -rate * tau, tau, start) }, start))
            }
            _ => None,
        }
    }

    /// RAMP14: thermal device `i`'s (`dev`'s) integrator closed from `t0`
    /// (where it stands) to `now` along the step's motion, a divider node's
    /// exact one ([`Self::step_power`]) or an LED's re-solved knots
    /// ([`Self::led_step_knots`]); `false`, touching nothing, where neither
    /// applies. RAMP15: out of `visit_noted`'s line, which every device's
    /// visit runs (the SAP-1's did not grow).
    #[inline(never)]
    fn close_step_power(&mut self, i: usize, dev: usize, t0: f64, from: Option<f64>, now: f64) -> bool {
        // Up to `now`, a divider node's exact motion, from where the
        // integrator stands (a re-solve that is no step's end, a ramp's end,
        // closes the stretch since the last step).
        if let Some((d, start)) = self.step_power(i, t0, from.unwrap_or(now), now) {
            let th = self.sw().thermal_mut(dev).expect("checked by the caller");
            th.close(start);
            th.drive = d;
            th.close(now);
            return true;
        }
        // RAMP14 2: an LED's, re-solved through its junction law.
        let Some(knots) = self.led_step_knots(i, t0, now) else { return false };
        let th = self.sw().thermal_mut(dev).expect("checked by the caller");
        th.close(knots[0].0);
        for w in knots.windows(2) {
            th.drive = PowerDrive::Line { p: w[0].1, slope: (w[1].1 - w[0].1) / (w[1].0 - w[0].0), t: w[0].0 };
            th.close(w[1].0);
        }
        self.slow_scratch.led_knots.put(knots);
        true
    }

    /// RAMP14 2: LED `i`'s power from `t0` (where its integrator stands) to
    /// `now` on a stateless stepped partition (its junction, no capacitor)
    /// the ramps or a sine on its boundary move, as `(t, P)` knots from where
    /// that motion holds: the partition re-solved through the junction law
    /// (`SteppedSolver::stateless_solve`) with its boundary where the sources
    /// have it, at instants bisected until the power at each piece's middle
    /// is within half of R130's tolerance (`1e-3 C + 1e-3` of the rise,
    /// through `R_theta`) of the piece's line; the integrator takes each
    /// piece's line exactly (`PowerDrive::Line`). The backward rule held the
    /// step's end power over it (0.354 C off the fine reference at 0.1 s
    /// stops, RAMP12 0d). At most 2^12 pieces; `None` for anything else.
    fn led_step_knots(&mut self, i: usize, t0: f64, now: f64) -> Option<Vec<(f64, f64)>> {
        let sd = &self.slow_model.devs[i];
        if !sd.thermal || self.slow.is_failed(sd.device) {
            return None;
        }
        let e = &self.led_devices[sd.led?];
        if e.absent() || self.led_two_state(e).is_some() {
            return None;
        }
        let j = *e.junctions.first()?;
        // RAMP16: where the junction stands now, kept for the next step.
        let v = self.voltages[j.anode] - self.voltages[j.cathode];
        if self.slow_scratch.led_last.len() <= i {
            self.slow_scratch.led_last.resize(i + 1, (f64::NAN, 0.0));
        }
        let last = std::mem::replace(&mut self.slow_scratch.led_last[i], (now, v));
        let p = sd.parts.iter().copied().find(|&p| self.partition_kinds[p] == PartitionKind::Stepped)?;
        let th = *self.slow.thermal(sd.device)?;
        if !(th.cfg.r_theta > 0.0) {
            return None;
        }
        let mut motion = self.slow_scratch.led_motion.take();
        let mut start = t0;
        // RAMP16: one `sine_term` walk per node (`sine_motion` is `None`
        // without one), the common case of a visit nothing moves.
        for &w in self.stepped.boundary_nodes(p) {
            if self.wave.sine_term(w).is_some() {
                motion.push((w, 0.0, Some(self.wave.sine_motion(w, t0)?)));
            } else {
                let (slope, since) = self.wave.node_rate_since(w, now);
                if slope != 0.0 {
                    motion.push((w, slope, None));
                    start = start.max(since);
                }
            }
        }
        if motion.is_empty() || !(start < now) || !self.stepped.stateless(p) {
            self.slow_scratch.led_motion.put(motion);
            return None;
        }
        let rise = (th.temperature_at(now) - th.cfg.ambient_c).abs();
        let tol_p = 0.5 * (1e-3 + 1e-3 * rise) / th.cfg.r_theta;
        // How far each moving node is from where it stands at `now`.
        let moved = |t: f64, &(_, slope, sine): &(usize, f64, Option<(f64, f64, f64, f64)>)| match sine {
            Some((b, omega, d, phi)) => b * ((omega * (t - d) + phi).sin() - (omega * (now - d) + phi).sin()),
            None => slope * (t - now),
        };
        // RAMP15: the end is the committed solution itself (the power the
        // integrator holds from `now`, `led_power`'s), not a re-solve.
        let pe = (v * j.law.current(v)).max(0.0);
        // RAMP15: one junction in a linear rest is one unknown, its own
        // voltage against the partition's Thevenin view of it, which the
        // boundary moves along a line in `dV_th/dV_w`.
        let (mut moving, mut k) = (self.slow_scratch.led_moving.take(), self.slow_scratch.led_k.take());
        moving.extend(motion.iter().map(|m| m.0));
        let thevenin = self.stepped.junction_thevenin(p, &self.live_params, &self.voltages, &moving, &mut self.slow_scratch.thevenin, &mut k);
        self.slow_scratch.led_moving.put(moving);
        if let Some((v_th, r, law)) = thevenin.filter(|_| self.stepped.one_junction(p) == Some((j.anode, j.cathode))) {
            let power = |t: f64, v: &mut f64| -> Option<f64> {
                let u = v_th + motion.iter().zip(&k).map(|(m, c)| c * moved(t, m)).sum::<f64>();
                for _ in 0..60 {
                    let (g, ieq) = law.companion_one_exp(*v);
                    let next = (u - r * ieq) / (1.0 + r * g);
                    let done = (next - *v).abs() <= 1e-9 * (1.0 + next.abs());
                    *v = next;
                    if done {
                        return v.is_finite().then(|| crate::devices::led::max0(*v * j.law.current(*v)));
                    }
                }
                None
            };
            // RAMP16: a step starting where this LED's last visit stood
            // seeds the start's re-solve with that committed solution: its
            // first Newton step is then under the stop (1e-9), and the
            // knot is that step's iterate, one companion and no more.
            let seed = (last.0 == start && last.1.is_finite()).then_some(last.1);
            let (mut knots, mut stack) = (self.slow_scratch.led_knots.take(), self.slow_scratch.led_stack.take());
            let knots = led_knots(start, now, v, pe, tol_p, seed, |a, b| 0.5 * (a + b), power, &mut knots, &mut stack).map(|()| knots);
            self.slow_scratch.led_stack.put(stack);
            // Tests hold the reduction to the whole partition's Newton.
            #[cfg(test)]
            if let Some(knots) = &knots {
                let nodes = self.stepped.shape_of(p)?.nodes.clone();
                let (mut scratch, mut values) = (crate::solve::stepped::StatelessScratch::default(), self.voltages.clone());
                for &(t, pk) in &knots[..knots.len() - 1] {
                    for m in &motion {
                        values[m.0] = self.voltages[m.0] + moved(t, m);
                    }
                    let mut x: Vec<f64> = nodes.iter().map(|&n| self.voltages[n]).collect();
                    assert!(self.stepped.stateless_solve(p, &self.live_params, &values, &mut x, &mut scratch));
                    for (l, &n) in nodes.iter().enumerate() {
                        values[n] = x[l];
                    }
                    let v = values[j.anode] - values[j.cathode];
                    let full = (v * j.law.current(v)).max(0.0);
                    assert!((full - pk).abs() <= 1e-9 * full.abs() + 1e-15, "LED knot at {t}: Thevenin {pk} vs Newton {full}");
                }
            }
            self.slow_scratch.led_k.put(k);
            self.slow_scratch.led_motion.put(motion);
            return knots;
        }
        self.slow_scratch.led_k.put(k);
        let nodes = self.stepped.shape_of(p)?.nodes.clone();
        let mut scratch = crate::solve::stepped::StatelessScratch::default();
        let mut values = self.voltages.clone();
        // Solves at `t` from `x` (the seed, in place).
        let power = |t: f64, x: &mut Vec<f64>| -> Option<f64> {
            for m in &motion {
                values[m.0] = self.voltages[m.0] + moved(t, m);
            }
            if !self.stepped.stateless_solve(p, &self.live_params, &values, x, &mut scratch) {
                return None;
            }
            for (l, &n) in nodes.iter().enumerate() {
                values[n] = x[l];
            }
            let v = values[j.anode] - values[j.cathode];
            Some((v * j.law.current(v)).max(0.0))
        };
        let x_now: Vec<f64> = nodes.iter().map(|&n| self.voltages[n]).collect();
        let (mut knots, mut stack) = (Vec::new(), Vec::new());
        let knots = led_knots(start, now, x_now, pe, tol_p, None, |a: &Vec<f64>, b: &Vec<f64>| a.iter().zip(b).map(|(u, w)| 0.5 * (u + w)).collect(), power, &mut knots, &mut stack).map(|()| knots);
        self.slow_scratch.led_motion.put(motion);
        knots
    }

    /// RAMP13: a static or fixed-pair device with a pin a running sine
    /// moves (past its delay) and no other pin moving: nothing publishes
    /// between host stops, so its drive was held at the last publish (65.6 C
    /// off a fine reference at one advance per 0.1 s, RAMP12 0d). The
    /// voltage across `(n0, n1)` is the sine's own closed form from where it
    /// has the pins now; the next edge of the sine's source (a disable, a
    /// record change) re-drives. `None` for two pins on different sines, or
    /// a pin a ramp moves.
    fn sine_pin_volts(&self, i: usize, n0: usize, n1: usize, now: f64) -> Option<SineVoltage> {
        if !matches!(self.slow_model.devs[i].class, Class::Static | Class::FixedPair) {
            return None;
        }
        let (mut v, mut b, mut form) = (0.0, 0.0, None::<(f64, f64, f64)>);
        for (node, sign) in [(n0, 1.0), (n1, -1.0)] {
            if let Some((amp, omega, d, phi)) = self.wave.sine_motion(node, now) {
                if form.is_some_and(|f| f != (omega, d, phi)) {
                    return None;
                }
                form = Some((omega, d, phi));
                b += sign * amp;
            } else if self.wave.node_ramp_span(node).is_some_and(|(_, from, until)| from <= now && now < until) {
                return None;
            }
            v += sign * self.wave.value(node, now, &self.voltages).unwrap_or(self.voltages[node]);
        }
        let (omega, d, phi) = form?;
        let mut sv = SineVoltage { k: 0.0, b, omega, d, phi };
        sv.k = v - b * sv.theta(now).sin();
        Some(sv)
    }

    /// The voltage width device `i`'s drive may move by from `v` inside a
    /// ramp segment ([`Self::ramp_redrive_by`]). A thermal resistor's power
    /// `v^2/R` within half of R130's tolerance (`1e-3 P + 1e-9 W`, and the
    /// temperature's `1e-3 C + 1e-3 rise` through `R_theta`), as R132's
    /// gate takes it ([`Self::thermal_gate_width`]); any other drive (a
    /// stress rate, a rated resistor's included, a junction's power) within
    /// R29's device tolerance ([`DEVICE_TOL_V`] plus [`DEVICE_TOL_REL`]), as
    /// off a ramp.
    fn ramp_drive_width(&self, i: usize, v: f64, now: f64) -> f64 {
        let sd = &self.slow_model.devs[i];
        let device_tol = DEVICE_TOL_V + DEVICE_TOL_REL * v.abs();
        let r = sd.record.first().copied().unwrap_or(0.0);
        if sd.kind != kinds::RESISTOR || !sd.thermal || !(r > 0.0) {
            return device_tol;
        }
        let Some(th) = self.slow.thermal(sd.device) else { return device_tol };
        let p = v * v / r;
        let mut budget = (1e-3 * p + 1e-9) / 1.001;
        if th.cfg.r_theta > 0.0 {
            let rise = (th.temperature_at(now) - th.cfg.ambient_c).min(th.cfg.r_theta * (p * (1.0 - 1e-3) - 1e-9)).max(0.0);
            budget = budget.min((1e-3 + 1e-3 * rise) / th.cfg.r_theta);
        }
        let budget = 0.5 * budget;
        // (2 |v| w + w^2) / R = budget, in its cancellation-free form; a
        // rated one's stress rate keeps R29's tolerance too.
        let w = r * budget / (v.abs() + (v * v + r * budget).sqrt());
        if sd.p_max > 0.0 { w.min(device_tol) } else { w }
    }

    /// A node's voltage at `t` inside the instant: a closed-form partition's
    /// trajectory, or the published value.
    pub(super) fn slow_voltage(&self, node: usize, t: f64) -> f64 {
        match self.node_v(node, t) {
            Some((NodeV::Exp(v), _)) => v.at(t),
            _ => self.voltages[node],
        }
    }

    /// The two-terminal voltage of device `i` at `t`.
    fn device_volts(&self, i: usize, t: f64) -> f64 {
        let sd = &self.slow_model.devs[i];
        match self.segment_volts(i, t) {
            Some((v, _)) => v.at(t),
            None => self.voltages[sd.nodes[0]] - self.voltages[sd.nodes[1]],
        }
    }

    /// Kernel `device`'s thermal drive ([`KernelSet::device_power`]).
    ///
    /// [`KernelSet::device_power`]: crate::devices::kernel::KernelSet::device_power
    #[cold]
    #[inline(never)]
    fn kernel_power(&self, device: usize, now: f64) -> f64 {
        self.with_kernel_charge(now, |charge| self.kernels.device_power(device, &self.voltages, charge)).unwrap_or(0.0)
    }

    /// Kernel `device`'s `elementI` at the published voltages, its committed
    /// charge current included, as the readout publishes it
    /// ([`KernelSet::device_element_current`]); 0 when absent.
    ///
    /// [`KernelSet::device_element_current`]: crate::devices::kernel::KernelSet::device_element_current
    /// A transistor's drives in [`Self::drives`] (W3-T2c), out of line and off
    /// the LEDs' path (W3-T6): as an arm of `drives`' match, inlined, it
    /// stopped LLVM inlining the LED arm's `if_max` and peak-current closures
    /// and lengthened the match, +0.06 % of the battery SAP-1's ops on a
    /// board that holds no transistor.
    #[cold]
    #[inline(never)]
    fn transistor_drives(&self, i: usize, now: f64, failed: bool, out: &mut Drives) {
        let sd = &self.slow_model.devs[i];
        let limit = transistor_i_c_max(sd.kind, &sd.record);
        if limit > 0.0 {
            out.stress = Some(if self.slow.warnings().iter().any(|r| r.key() == overcurrent_key(sd.program_device)) {
                StressDrive::IDLE
            } else {
                let over = self.kernel_element_current(sd.program_device, now).abs() > limit;
                StressDrive::Constant { rate: if over { 1.0 } else { 0.0 }, recovery: warnings::TRANSISTOR_OVERCURRENT_RECOVERY, zero: 1.0, q: -1.0 }
            });
        }
        if sd.thermal {
            out.power = Some(PowerDrive::Constant(if failed { 0.0 } else { self.kernel_power(sd.program_device, now) }));
        }
    }

    #[cold]
    #[inline(never)]
    fn kernel_element_current(&self, device: usize, now: f64) -> f64 {
        self.with_kernel_charge(now, |charge| self.kernels.device_element_current(device, &self.voltages, charge)).unwrap_or(0.0)
    }

    /// Device `i`'s drives from what was just published (points 3 and 5-10),
    /// each in classic's operation order.
    fn drives(&self, i: usize, now: f64) -> Drives {
        let sd = &self.slow_model.devs[i];
        let dev = sd.device;
        let failed = self.slow.is_failed(dev);
        let (seg, redrive_by) = match self.segment_volts(i, now) {
            Some((v, by)) => (Some(v), by),
            None => (None, f64::INFINITY),
        };
        let mut out = Drives { redrive_by, ..Drives::default() };
        // `device_volts` at `now`, from the segment just computed: the anchor
        // search is the visit's dearest part (the battery SAP-1's closed-form
        // resistors spent half their time on it twice), and a second search
        // returns the same value.
        let dv_now = match seg {
            Some(v) => v.at(now),
            None => self.voltages[sd.nodes[0]] - self.voltages[sd.nodes[1]],
        };
        // RAMP22: a resistor or fuse on a ramping CC rail segment takes the
        // segment's exact path in place of the held drive and its re-anchors.
        if seg.is_some() && matches!(sd.kind, kinds::RESISTOR | kinds::FUSE | kinds::PTC_FUSE) {
            if let Some((v, by)) = self.ramp_seg_volts(i, sd.nodes[0], sd.nodes[1], now) {
                out.redrive_by = by;
                if sd.kind == kinds::RESISTOR {
                    let r = sd.record[0];
                    if sd.p_max > 0.0 {
                        let k = if sd.r_power > 0.0 { sd.r_power / (r * r * sd.p_max) } else { 0.0 };
                        out.stress = Some(StressDrive::ExpLin(ExpLinRate { k, c: 1.0, recovery: failures::RESISTOR_RECOVERY, v }));
                    }
                    if sd.thermal {
                        out.power = Some(if failed { PowerDrive::Constant(0.0) } else { PowerDrive::ExpLin { gain: 1.0 / r, v } });
                    }
                } else if sd.kind == kinds::FUSE {
                    use kinds::fuse_param::*;
                    let (r_normal, i_rating) = (sd.record[R_NORMAL], sd.record[I_RATING]);
                    let k = if i_rating > 0.0 { 1.0 / ((r_normal * i_rating) * (r_normal * i_rating)) } else { 0.0 };
                    out.stress = Some(StressDrive::ExpLin(ExpLinRate { k, c: 1.0, recovery: failures::FUSE_RECOVERY, v }));
                } else if let Some(entry) = self.slow.ptc(dev) {
                    // RAMP23: a PTC's stamp is `rNormal` or `200 rNormal`, changed
                    // only by its own trip or recovery (a stamp change, which ends
                    // the segment), so its current is `|V|/R` exactly along it.
                    out.ptc = Some(if entry.tripped {
                        let (drive, until) = entry.params.tripped_explin(v, now);
                        out.redrive_by = out.redrive_by.min(until);
                        drive
                    } else {
                        PtcDrive::Stress(entry.params.untripped_explin(v))
                    });
                }
                return out;
            }
        }
        match sd.kind {
            kinds::RESISTOR => {
                let r = sd.record[0];
                let dv = dv_now;
                if sd.p_max > 0.0 {
                    out.stress = Some(match seg {
                        // rate = k V^2 - 1 with k = rPower/(R^2 pMax) (point 5).
                        Some(v) => StressDrive::Segment(SegmentRate { k: if sd.r_power > 0.0 { sd.r_power / (r * r * sd.p_max) } else { 0.0 }, c: 1.0, recovery: failures::RESISTOR_RECOVERY, v }),
                        None => match self.sine_pin_volts(i, sd.nodes[0], sd.nodes[1], now).filter(|_| sd.r_power > 0.0) {
                            // RAMP13: a running sine's exact motion.
                            Some(v) => StressDrive::Sine(SineRate { k: sd.r_power / (r * r * sd.p_max), c: 1.0, recovery: failures::RESISTOR_RECOVERY, v }),
                            None => {
                                let d = failures::resistor_overload(dv, r, sd.r_power, sd.p_max);
                                StressDrive::Constant { rate: d.rate, recovery: d.recovery, zero: 1.0, q: failures::resistor_q(dv, r, sd.r_power, sd.p_max) }
                            }
                        },
                    });
                }
                if sd.thermal {
                    // `V^2/R` with the stamped R, and 0 once open (point 3).
                    out.power = Some(match (failed, seg) {
                        (true, _) => PowerDrive::Constant(0.0),
                        (false, Some(v)) => PowerDrive::Squared { gain: 1.0 / r, v },
                        (false, None) => match self.sine_pin_volts(i, sd.nodes[0], sd.nodes[1], now) {
                            Some(v) => PowerDrive::Sine { gain: 1.0 / r, v },
                            None => PowerDrive::Constant(dv * dv / r),
                        },
                    });
                }
            }
            kinds::FUSE => {
                use kinds::fuse_param::*;
                let (r_normal, i_rating) = (sd.record[R_NORMAL], sd.record[I_RATING]);
                out.stress = Some(match seg {
                    Some(v) => {
                        let k = if i_rating > 0.0 { 1.0 / ((r_normal * i_rating) * (r_normal * i_rating)) } else { 0.0 };
                        StressDrive::Segment(SegmentRate { k, c: 1.0, recovery: failures::FUSE_RECOVERY, v })
                    }
                    None if i_rating > 0.0 && self.sine_pin_volts(i, sd.nodes[0], sd.nodes[1], now).is_some() => {
                        // RAMP13: a running sine's exact motion.
                        let v = self.sine_pin_volts(i, sd.nodes[0], sd.nodes[1], now).expect("checked in the guard");
                        StressDrive::Sine(SineRate { k: 1.0 / ((r_normal * i_rating) * (r_normal * i_rating)), c: 1.0, recovery: failures::FUSE_RECOVERY, v })
                    }
                    None => {
                        let dv = dv_now;
                        let d = failures::fuse_tripped(dv, r_normal, i_rating);
                        StressDrive::Constant { rate: d.rate, recovery: d.recovery, zero: 1.0, q: failures::fuse_q(dv, r_normal, i_rating) }
                    }
                });
            }
            kinds::POTENTIOMETER | kinds::TRIMMER => {
                // R56 2 (a): the larger of the two segments' ratios, each
                // segment's power over its share of the rating at the live
                // knob (`live_params`, where a knob move writes).
                use kinds::pot_param::*;
                let params = self.live_params.get(&sd.program_device).map_or(sd.record.as_slice(), |p| p.as_slice());
                let (r_cw, r_ccw, p_max) = (params[R_CW], params[R_CCW], sd.record[P_MAX]);
                let [cw, wiper, ccw] = [sd.nodes[0], sd.nodes[1], sd.nodes[2]];
                // RAMP23: on a CC rail segment a running ramp moves, both
                // segments' exact paths (one on the rail at least), the larger
                // ratio taken exactly between its crossovers.
                if let (Some((a, by_a, on_a)), Some((b, by_b, on_b))) = (self.ramp_seg_pair(i, cw, wiper, now), self.ramp_seg_pair(i, wiper, ccw, now)) {
                    let k = |r: f64| 1.0 / (r * failures::pot_segment_limit(r, r_cw, r_ccw, p_max));
                    if let Some(d) = (on_a || on_b).then(|| crate::slow::stress::MaxExpLinRate::drive([k(r_cw), k(r_ccw)], 1.0, failures::RESISTOR_RECOVERY, [a, b])).flatten() {
                        out.redrive_by = by_a.min(by_b);
                        out.stress = Some(d);
                        return out;
                    }
                }
                let segs = [self.pair_volts(i, cw, wiper, now), self.pair_volts(i, wiper, ccw, now)];
                out.redrive_by = segs.iter().flatten().map(|&(_, by)| by).fold(f64::INFINITY, f64::min);
                let held = |a: usize, b: usize| self.voltages[a] - self.voltages[b];
                let constant = || {
                    let (dcw, dccw) = (held(cw, wiper), held(wiper, ccw));
                    let d = failures::pot_overload(dcw, dccw, r_cw, r_ccw, p_max);
                    StressDrive::Constant { rate: d.rate, recovery: d.recovery, zero: 1.0, q: failures::pot_q(dcw, dccw, r_cw, r_ccw, p_max) }
                };
                out.stress = Some(match segs {
                    [None, None] => constant(),
                    [a, b] => {
                        // A segment with no exponential of its own holds its
                        // published voltage over the other's segment.
                        let v = |seg: Option<(ExpVoltage, f64)>, n0: usize, n1: usize| seg.map_or(ExpVoltage::new(held(n0, n1), 0.0, 1.0, now), |(v, _)| v);
                        let k = |r: f64| 1.0 / (r * failures::pot_segment_limit(r, r_cw, r_ccw, p_max));
                        crate::slow::stress::MaxRate::drive([k(r_cw), k(r_ccw)], 1.0, failures::RESISTOR_RECOVERY, [v(a, cw, wiper), v(b, wiper, ccw)]).unwrap_or_else(constant)
                    }
                });
            }
            kinds::PTC_FUSE => {
                let Some(entry) = self.slow.ptc(dev) else { return out };
                let params = entry.params;
                out.ptc = Some(match seg {
                    Some(v) if entry.tripped => params.tripped_segment(v, now),
                    Some(v) => PtcDrive::Stress(params.untripped_segment(v)),
                    None => {
                        let current = dv_now.abs() / params.resistance(entry.tripped);
                        if entry.tripped {
                            // The backward rule's cool window starts where the
                            // step does, so the step's cool time counts.
                            let from = if sd.class == Class::Stepped { self.step_start(i, now).map_or(entry.t0, |t| t.max(entry.t0)) } else { now };
                            params.tripped_constant(current, from)
                        } else {
                            PtcDrive::Stress(params.untripped_constant(current))
                        }
                    }
                });
            }
            _ => {
                let Some(e) = sd.led.map(|e| &self.led_devices[e]) else {
                    // W3-T2c, classic's `commitTransistorOvercurrentWarning`
                    // (SC:706-731): `|elementI| > i_c_max` accrues at 1, else
                    // it bleeds at 0.25; once warned, nothing (`hasWarning`).
                    // `q` is the sentinel: the rate is a step in the ratio,
                    // not `q - zero`, so neither a stepped step's mean nor the
                    // planner's cut (R90 (a)) reads it, and a warning never
                    // moves a step. W3-T6: tested here, off the LEDs' path,
                    // not as an arm of its own.
                    if is_transistor(sd.kind) {
                        self.transistor_drives(i, now, failed, &mut out);
                        return out;
                    }
                    // N11 item 2 (D-K 1.3): a kernel's `sum v_k i_k` over
                    // its terminals, its committed charge current included,
                    // 0 once failed. Off the LEDs' path (the SAP-1's).
                    if sd.thermal && devices::kernel::is_kernel_kind(sd.kind) {
                        out.power = Some(PowerDrive::Constant(if failed { 0.0 } else { self.kernel_power(sd.program_device, now) }));
                    }
                    return out;
                };
                // Ruling R103 (b): beside a sliding chip its peak current
                // and power are its two solves' at the chip's duty, each read
                // at its own voltages, not at the blend's.
                let two = self.led_two_state(e);
                let peak_now = |v: &[f64]| led::peak_current(&e.device, &e.junctions, v);
                let peak = |me: &Self| match &two {
                    Some((w, on, off)) => w * peak_now(on) + (1.0 - w) * peak_now(off),
                    None => peak_now(&me.voltages),
                };
                if !failed {
                    let below = match &two {
                        Some((_, on, _)) => led_below_safe(&self.slow_model, on, i),
                        None => led_below_safe(&self.slow_model, &self.voltages, i),
                    };
                    out.stress = Some(if below {
                        // Every junction at or under the voltage where it
                        // carries `ifMax`: `peakI <= ifMax`, so the rate is
                        // `max(0, r^2 - 1)` with `r <= 1`, exactly 0. A
                        // stepped LED's step mean needs `r^2` itself where its
                        // current crosses `ifMax` inside a step (read at the
                        // level, a step from 3 ifMax^2 to 0.5 gained 0.82 for
                        // 0.12), so it alone pays for the peak current here.
                        let q = match led::if_max(&e.device) {
                            Some(m) if m > 0.0 && sd.class == Class::Stepped => failures::led_q(peak(self), m),
                            _ => -1.0,
                        };
                        StressDrive::Constant { rate: 0.0, recovery: failures::LED_RECOVERY, zero: 1.0, q }
                    } else {
                        let peak = peak(self);
                        let if_max = led::if_max(&e.device).unwrap_or(0.0);
                        let d = failures::led_failed(peak, if_max);
                        StressDrive::Constant { rate: d.rate, recovery: d.recovery, zero: 1.0, q: failures::led_q(peak, if_max) }
                    });
                }
                if sd.thermal {
                    // `max(0, V I(V))` at the held law, 0 once failed or while
                    // burnt (point 3); a burnt `led` has no junction.
                    let power_at = |volts: &[f64], j: &led::Junction| {
                        let v = volts[j.anode] - volts[j.cathode];
                        (v * j.law.current(v)).max(0.0)
                    };
                    let p = match e.junctions.first() {
                        Some(j) if !failed && !e.absent() => match &two {
                            Some((w, on, off)) => w * power_at(on, j) + (1.0 - w) * power_at(off, j),
                            None => power_at(&self.voltages, j),
                        },
                        _ => 0.0,
                    };
                    out.power = Some(PowerDrive::Constant(p));
                }
            }
        }
        out
    }

    /// A latch's record values at `now`: the drive's value (the power, the
    /// current, `peakI`) and its limit (points 6-8).
    fn latch_values(&self, i: usize, now: f64) -> (FailureKind, f64, f64) {
        let sd = &self.slow_model.devs[i];
        match sd.kind {
            kinds::RESISTOR => {
                let d = failures::resistor_overload(self.device_volts(i, now), sd.record[0], sd.r_power, sd.p_max);
                (FailureKind::ResistorOverload, d.value, d.limit)
            }
            kinds::FUSE => {
                use kinds::fuse_param::*;
                let d = failures::fuse_tripped(self.device_volts(i, now), sd.record[R_NORMAL], sd.record[I_RATING]);
                (FailureKind::FuseTripped, d.value, d.limit)
            }
            kinds::POTENTIOMETER | kinds::TRIMMER => {
                use kinds::pot_param::*;
                let params = self.live_params.get(&sd.program_device).map_or(sd.record.as_slice(), |p| p.as_slice());
                let pair = |a: usize, b: usize| self.pair_volts(i, a, b, now).map_or(self.voltages[a] - self.voltages[b], |(v, _)| v.at(now));
                let d = failures::pot_overload(pair(sd.nodes[0], sd.nodes[1]), pair(sd.nodes[1], sd.nodes[2]), params[R_CW], params[R_CCW], sd.record[P_MAX]);
                (FailureKind::ResistorOverload, d.value, d.limit)
            }
            _ => {
                let e = &self.led_devices[sd.led.expect("an LED-family slow device")];
                let peak = match self.led_two_state(e) {
                    Some((w, on, off)) => w * led::peak_current(&e.device, &e.junctions, &on) + (1.0 - w) * led::peak_current(&e.device, &e.junctions, &off),
                    None => led::peak_current(&e.device, &e.junctions, &self.voltages),
                };
                (FailureKind::LedFailed, peak, led::if_max(&e.device).unwrap_or(0.0))
            }
        }
    }

    // ---- output_sag (point 9) ------------------------------------------

    /// IC `k`'s power at `now` (W1c point 1): its constant one when both
    /// supplies are constant.
    fn sag_power(&self, k: usize, now: f64) -> IcPower {
        let e = &self.slow_model.sag_ics[k];
        if let Some((vcc, gnd, lo, hi)) = e.kernel {
            return self.kernel_sag_power(vcc, gnd, lo, hi, now);
        }
        let (device, ic) = &self.ics[e.pos];
        // A hold overrides even a constant supply's power (W1c point 1a): the
        // hold procedure never holds such an IC, but a hold is a verdict, not
        // a supply reading.
        let hold = self.power_hold(*device);
        if let Some(p) = e.const_power {
            return if hold.is_free() { p } else { IcPower { powered: digital::power::verdict(ic, f64::NAN, f64::NAN, hold), weight: hold.kind.weight(), ..p } };
        }
        // Out of line, as LLVM left it before `ic_power` took `#[inline]`
        // (W4AVR-6: inlined here, the battery SAP-1 ran ~0.03 % more).
        let (v_vcc, v_gnd) = (self.slow_voltage(ic.vcc.node, now), self.slow_voltage(ic.gnd.node, now));
        let mut power = digital::power::ic_power_out_of_line(ic, v_vcc, v_gnd);
        if !hold.is_free() {
            digital::power::hold_onto(&mut power, ic, v_vcc, v_gnd, hold);
        }
        power
    }

    /// W3-C3: an lm393's power as classic's `_icPowerInfo` judges it
    /// (SE:6960-7016): powered in `[0.9 vcc_min, 1.1 vcc_max]`, the
    /// thresholds `thresholdsFor` gives a part with no logic family and no
    /// `v_input` (`vil = max(0.8, 0.3 vS)`, `vih = max(2, 0.6 vS)`), its
    /// `R_out` the comparator kernel's (`devices::comparator`).
    #[cold]
    #[inline(never)]
    fn kernel_sag_power(&self, vcc: usize, gnd: usize, lo: f64, hi: f64, now: f64) -> IcPower {
        let (v_vcc, v_gnd) = (self.slow_voltage(vcc, now), self.slow_voltage(gnd, now));
        let raw = v_vcc - v_gnd;
        let vs = raw.max(0.0);
        IcPower { powered: raw >= lo * 0.9 && raw <= hi * 1.1, v_gnd, vs, r_out: f64::NAN, vil: (0.3 * vs).max(0.8), vih: (0.6 * vs).max(2.0), schmitt: None, weight: 1.0 }
    }

    /// W3-C3: a kernel cell's commanded direction: LOW while its unit sinks
    /// on a powered chip (the comparator's regime bit `c` for its `c`-th
    /// output), else none (an open collector released is no target).
    fn kernel_sag_target(&self, cell: usize, power: &IcPower) -> Option<sag::Dir> {
        let e = &self.slow_model.sag_ics[self.slow_model.cells[cell].k as usize];
        e.kernel?;
        let unit = cell - e.first;
        let regime = self.stepped.regime_of_device(e.device as u32)?;
        (power.powered && regime >> unit & 1 == 1).then_some(sag::Dir::Low)
    }

    /// Cell `cell`'s commanded direction, if a target, and its pin's voltage
    /// at `now`.
    fn sag_read(&self, cell: usize, power: &IcPower, now: f64, drivers: &[Driver]) -> (Option<sag::Dir>, f64) {
        let info = self.slow_model.cells[cell];
        let target = match drivers.get(info.driver as usize) {
            Some(d) => sag::driver_target(d, power.powered),
            None => self.kernel_sag_target(cell, power),
        };
        let v = if info.cf { self.slow_voltage(info.node as usize, now) } else { self.voltages[info.node as usize] };
        (target, v)
    }

    /// Which cell each driver drives, and which driver each cell is: cell `c`
    /// of an IC is its `c`-th driver (`ics::register` adds them in output
    /// order).
    #[inline]
    fn ensure_driver_cells(&mut self, drivers: &[Driver]) {
        if self.slow_scratch.driver_cell.len() != drivers.len() && !self.slow_model.cells.is_empty() {
            self.derive_driver_cells(drivers);
        }
    }

    #[inline(never)]
    fn derive_driver_cells(&mut self, drivers: &[Driver]) {
        let driver_count = drivers.len();
        if self.ic_driver_ids_len != driver_count {
            self.ensure_ic_driver_ids(drivers);
        }
        let mut by_driver = vec![u32::MAX; driver_count];
        let m = &mut *self.slow_model;
        m.cells.iter_mut().for_each(|c| c.driver = u32::MAX);
        for e in m.sag_ics.iter().filter(|e| e.kernel.is_none()) {
            for (c, &id) in self.ic_driver_ids[e.pos].iter().enumerate().take(e.outputs.len()) {
                if let Some(slot) = by_driver.get_mut(id as usize) {
                    *slot = (e.first + c) as u32;
                    m.cells[e.first + c].driver = id;
                }
            }
        }
        self.slow_scratch.driver_cell = by_driver;
    }

    /// Notes a cell for the next settle's scan, once.
    fn note_cell(&mut self, cell: u32) {
        let s = &mut self.slow_scratch;
        s.cell_force[(cell >> 6) as usize] |= 1 << (cell & 63);
        s.cells_any = true;
    }

    /// Notes every cell of IC `k`.
    fn note_ic(&mut self, k: usize) {
        let e = &self.slow_model.sag_ics[k];
        let (first, n) = (e.first as u32, e.outputs.len() as u32);
        for cell in first..first + n {
            self.note_cell(cell);
        }
    }

    /// One scan observation of cell `cell` (point 9, "At each scan"), once a
    /// settle: its state moves only when the observation changes it, and a
    /// fresh `Pending` schedules its window's end.
    fn sag_observe(&mut self, cell: usize, now: f64, drivers: &[Driver], memo: &mut Option<(usize, IcPower)>) {
        #[cfg(test)]
        SAG_OBSERVED.with(|c| c.set(c.get() + 1));
        let info = self.slow_model.cells[cell];
        let driver = drivers.get(info.driver as usize);
        let k = info.k as usize;
        if driver.is_none() && self.slow_model.sag_ics[k].kernel.is_some() {
            return self.kernel_sag_observe(cell, now, memo);
        }
        // Most observations leave an `Ok` cell `Ok` (30,000 a second on the
        // SAP-1): a driver that commands no level is no target whatever the
        // voltage or the power (`sag::target`), and a commanded pin that does
        // not sag observes nothing. Both are decided here as `target` and
        // `observed` decide them, reading a constant power in place.
        // Each also leaves the cell's gate for the next static publish. A
        // gate other than `GATE_ANY` stands only on an `Ok` cell.
        if self.slow_scratch.cell_gate[cell] != GATE_ANY || matches!(self.slow.sag_cell(cell).state, SagState::Ok) {
            debug_assert!(matches!(self.slow.sag_cell(cell).state, SagState::Ok));
            let dir = match driver {
                Some(d) if !matches!(d.stage, crate::drivers::DriverStage::Ne555Dis | crate::drivers::DriverStage::Pullup) => match d.committed() {
                    Some(Mode::Low) => sag::Dir::Low,
                    Some(Mode::High) if !d.open_collector => sag::Dir::High,
                    _ => {
                        self.slow_scratch.cell_gate[cell] = GATE_QUIET;
                        return;
                    }
                },
                _ => {
                    self.slow_scratch.cell_gate[cell] = GATE_QUIET;
                    return;
                }
            };
            // A held IC's constant power is not its verdict: the slow path
            // below judges it (`sag_power`).
            if !info.cf && info.power != POWER_LIVE && self.holds_active == 0 {
                let v = self.voltages[info.node as usize];
                debug_assert_eq!(info.power == POWER_ON && sags(&info, dir, v), self.slow_model.sag_ics[k].const_power.is_some_and(|p| sag::read(dir, v, &p).is_some()));
                if info.power == POWER_OFF {
                    self.slow_scratch.cell_gate[cell] = GATE_QUIET;
                    return;
                }
                if !sags(&info, dir, v) {
                    self.slow_scratch.cell_gate[cell] = match dir {
                        sag::Dir::High => GATE_HIGH,
                        sag::Dir::Low => GATE_LOW,
                    };
                    return;
                }
            }
        }
        let power = match *memo {
            Some((at, p)) if at == k => p,
            _ => {
                let p = self.sag_power(k, now);
                *memo = Some((k, p));
                p
            }
        };
        let target = driver.and_then(|d| sag::driver_target(d, power.powered));
        let v = if info.cf { self.slow_voltage(info.node as usize, now) } else { self.voltages[info.node as usize] };
        let observed = sag::observed(target, v, &power);
        let before = self.slow.sag_cell(cell).state;
        let mut after = before;
        let tr = after.observe(now, observed);
        // Quiet only for a driver that commands no level at any power: a
        // supply that moves can power a target up.
        let commands = driver.and_then(|d| sag::driver_target(d, true)).is_some();
        self.slow_scratch.cell_gate[cell] = if after == SagState::Ok && !commands { GATE_QUIET } else { GATE_ANY };
        if after == before {
            return;
        }
        let device = self.slow_model.sag_ics[k].device;
        *self.sw().sag_state_mut(cell) = after;
        if tr.publish == Publish::Unlatched {
            let pin = self.slow.sag_cell(cell).pin as i32;
            self.sw().clear_latch(LatchKey { device: device as u32, code: FailureKind::OutputSag as u32, pin });
        }
        if let Some(t) = tr.schedule {
            // An IC's token never moves: every window it schedules stays
            // live, and the event checks which of its cells are due.
            let token = self.slow.token(device);
            self.pending_schedule.push((t, EventKind::Slow { device: DeviceId(device as u32), token: token & !crate::events::SLOW_ANCHOR }));
        }
    }

    /// W3-C3: [`Self::sag_observe`] for a kernel device's cell (no driver):
    /// its target from the committed regime (`kernel_sag_target`), the same
    /// window transitions.
    #[cold]
    #[inline(never)]
    fn kernel_sag_observe(&mut self, cell: usize, now: f64, memo: &mut Option<(usize, IcPower)>) {
        let info = self.slow_model.cells[cell];
        let k = info.k as usize;
        let power = match *memo {
            Some((at, p)) if at == k => p,
            _ => {
                let p = self.sag_power(k, now);
                *memo = Some((k, p));
                p
            }
        };
        let target = self.kernel_sag_target(cell, &power);
        let v = if info.cf { self.slow_voltage(info.node as usize, now) } else { self.voltages[info.node as usize] };
        let observed = sag::observed(target, v, &power);
        self.slow_scratch.cell_gate[cell] = GATE_ANY;
        let before = self.slow.sag_cell(cell).state;
        let mut after = before;
        let tr = after.observe(now, observed);
        if after == before {
            return;
        }
        let device = self.slow_model.sag_ics[k].device;
        *self.sw().sag_state_mut(cell) = after;
        if tr.publish == Publish::Unlatched {
            let pin = self.slow.sag_cell(cell).pin as i32;
            self.sw().clear_latch(LatchKey { device: device as u32, code: FailureKind::OutputSag as u32, pin });
        }
        if let Some(t) = tr.schedule {
            let token = self.slow.token(device);
            self.pending_schedule.push((t, EventKind::Slow { device: DeviceId(device as u32), token: token & !crate::events::SLOW_ANCHOR }));
        }
    }

    /// The windows of IC `k` that ran out at `now` (point 9): decided here,
    /// after the instant's delta cycle and the scan, against the state then.
    /// A pin still a target commanded in the pending direction, still
    /// sagging, latches; a flip at this instant has already restarted it.
    fn sag_windows(&mut self, k: usize, now: f64, drivers: &[Driver]) {
        let power = self.sag_power(k, now);
        let (device, first, n) = {
            let e = &self.slow_model.sag_ics[k];
            (e.device, e.first, e.outputs.len())
        };
        for cell in first..first + n {
            let before = self.slow.sag_cell(cell).state;
            let SagState::Pending { dir, .. } = before else { continue };
            let (target, v) = self.sag_read(cell, &power, now, drivers);
            let reading = if target == Some(dir) { sag::read(dir, v, &power) } else { None };
            let mut after = before;
            let tr = after.on_window(now, reading.is_some());
            if after == before {
                continue;
            }
            *self.sw().sag_state_mut(cell) = after;
            if tr.publish == Publish::Latched {
                let reading = reading.expect("a latch holds");
                let pin = self.slow.sag_cell(cell).pin;
                let rec = reading.record(device, pin, now);
                self.sw().latch(LatchRecord { device: device as u32, code: FailureKind::OutputSag as u32, pin: pin as i32, since: now, value: rec.value, limit: rec.limit, aux: rec.aux }, false);
                self.slow_counts[2] += 1;
            }
        }
    }

    // ---- events, reset, records, state -------------------------------------

    /// A current re-anchor (ruling R21): the device is re-driven at the
    /// settle, from its rail-driven segments' exact values now, and fires
    /// nothing.
    pub(super) fn slow_anchor(&mut self, dev: usize, now: f64) -> Result<Vec<PartitionId>, String> {
        self.slow_counts[1] += 1;
        if let Some(i) = self.slow_index(dev) {
            self.slow_scratch.revisit.push(i as u32);
        }
        self.finish_slow(now)
    }

    /// A due, current `Slow` event (point 14).
    pub(super) fn slow_event(&mut self, dev: usize, now: f64) -> Result<Vec<PartitionId>, String> {
        self.slow_counts[1] += 1;
        if let Some(&k) = self.slow_model.sag_of_device.get(dev).filter(|&&k| k != u32::MAX) {
            self.slow_scratch.sag_due.push(k);
            return Ok(Vec::new());
        }
        let Some(i) = self.slow_index(dev) else { return Ok(Vec::new()) };
        let stepped = self.slow_model.devs[i].class == Class::Stepped;
        let mut next = if stepped { self.stepped_next(i) } else { self.slow.next_event(dev) };
        if let (true, Some(_)) = (stepped, next) {
            // The latch was predicted from the drive the last committed step
            // ended with, held forward. The step now running decides: its
            // trial's own end drive, over it, crosses before `now` or it does
            // not cross here (ruling R71 (b): the crossing inside its step).
            // Held forward, a falling rate latched what it never reaches
            // (cold 535 tpl 2: an LED charging 2.3 mF at the CC limit, 1603/s
            // held past the CC exit, latched at 15.0 ms where by hand its
            // damage tops out at 22.8 of 24).
            match self.pending_latch(i, now) {
                // W3R6: what fires is what the step now running crosses.
                Some((t, kind, _)) if is_due(t, now) => next = kind.map(|k| (t, k)).or(next),
                Some((t, _, end)) if t <= end => {
                    let token = self.sw().bump_token(dev);
                    self.pending_schedule.push((t, EventKind::Slow { device: DeviceId(dev as u32), token: token & !crate::events::SLOW_ANCHOR }));
                    return self.finish_slow(now);
                }
                Some(_) => {
                    let _ = self.sw().bump_token(dev);
                    return self.finish_slow(now);
                }
                None => {}
            }
        }
        if let Some((_, kind)) = next {
            // W3-T2c: a transistor's latch changes no stamp, so its
            // partitions are not brought to it (that would cut their step).
            if stepped && !is_transistor(self.slow_model.devs[i].kind) {
                // A latch inside a step: the device's stepped partitions come
                // to it with the stamps they had, as a waveform edge brings
                // the partitions it feeds (W1b rule 6), on the CC rail their
                // trials were planned on; the re-solve the latch dirties then
                // starts them there.
                let parts: Vec<usize> = self.slow_model.devs[i].parts.iter().copied().filter(|&p| self.partition_kinds[p] == PartitionKind::Stepped).collect();
                let drivers = Rc::clone(&self.driver_snapshot);
                self.stepped.catch_up_on_cc_rail(&parts, now, &drivers, &self.live_params, &self.voltages)?;
                self.stepped.catch_up(&parts, now, &drivers, &self.live_params, &self.voltages)?;
            }
            self.fire(i, kind, now);
        }
        // Re-driven and rescheduled at the settle, once the partitions the
        // event dirtied have re-solved.
        self.slow_scratch.revisit.push(i as u32);
        self.finish_slow(now)
    }

    /// `resetFailures` (point 13): every latch, stress integrator, PTC and
    /// `output_sag` window cleared, `T` and `T_hold` kept, the latch log kept;
    /// each device whose stamp returns goes through the one entry point, and
    /// every IC is scanned afresh from this instant.
    pub(super) fn reset_slow(&mut self, now: f64) -> Result<Vec<PartitionId>, String> {
        // W3-T2c: a warned transistor's integrator sits idle at 0, which the
        // reset leaves alone; its warning goes, so it is driven again.
        let warned: Vec<usize> = self.slow.warnings().iter().filter(|r| r.code == warnings::WarningKind::TransistorOvercurrent as u32).map(|r| r.device as usize).collect();
        for dev in warned {
            if let Some(i) = self.slow_index(dev) {
                self.slow_scratch.revisit.push(i as u32);
            }
        }
        let effects = self.sw().reset_failures(now);
        self.probe_version += 1;
        for c in 0..self.slow.sag_len() {
            if self.slow.sag_cell(c).state != SagState::Ok {
                *self.sw().sag_state_mut(c) = SagState::Ok;
            }
        }
        for dev in effects.restamped {
            if let Some(i) = self.slow_index(dev) {
                self.stamp_changed(i, now, true);
            }
        }
        for dev in effects.rescheduled {
            if let Some(i) = self.slow_index(dev) {
                self.slow_scratch.revisit.push(i as u32);
            }
        }
        self.slow_scratch.sag_all = true;
        self.slow_scratch.cell_gate.iter_mut().for_each(|g| *g = GATE_ANY);
        self.finish_slow(now)
    }

    /// `bo_engine_records` (C ABI): channel 0 the failures in latch order,
    /// an `output_sag` projected to `now` (point 9, "Record"); 1 the Rust
    /// warnings in latch order; 2 the tripped PTCs; 3 the latch log, taken; 4 the
    /// resistor overload stress (W3R7).
    pub(super) fn slow_records(&mut self, channel: u32, now: f64, out: &mut Vec<f64>) -> bool {
        out.clear();
        let push = |out: &mut Vec<f64>, r: &LatchRecord| out.extend([r.device as f64, r.code as f64, r.pin as f64, r.since, r.value, r.limit, r.aux]);
        match channel {
            0 => {
                let latched: Vec<LatchRecord> = self.slow.latched().to_vec();
                for r in &latched {
                    if r.code != FailureKind::OutputSag as u32 {
                        push(out, r);
                        continue;
                    }
                    if let Some(rec) = self.sag_projection(r, now) {
                        push(out, &rec);
                    }
                }
                true
            }
            1 => {
                warnings::collect(self.slow.warnings(), out);
                true
            }
            2 => {
                for sd in &self.slow_model.devs {
                    if self.slow.ptc(sd.device).is_some_and(|p| p.tripped) {
                        out.extend([sd.device as f64, 1.0, -1.0, self.slow_scratch.ptc_since[sd.device], 0.0, 0.0, 0.0]);
                    }
                }
                true
            }
            3 => {
                for r in self.slow.take_latch_log() {
                    push(out, &r);
                }
                true
            }
            4 => {
                // W3R7: classic's `failureStress` for `resistor_overload` (a
                // rated resistor, potentiometer, trimmer or array channel):
                // the integrator at `now`, in the threshold's units, only
                // while above 0 and only for a key that has not latched
                // (classic deletes the entry at the latch). Read-only.
                let code = FailureKind::ResistorOverload as u32;
                for sd in &self.slow_model.devs {
                    if !matches!(sd.kind, kinds::RESISTOR | kinds::POTENTIOMETER | kinds::TRIMMER) {
                        continue;
                    }
                    let Some(s) = self.slow.stress(sd.device) else { continue };
                    let (device, pin) = (sd.program_device as u32, sd.channel.map_or(-1, |c| c as i32));
                    if self.slow.latched().iter().any(|r| r.device == device && r.code == code && r.pin == pin) {
                        continue;
                    }
                    let value = s.value_at(now);
                    if value > 0.0 {
                        out.extend([f64::from(device), f64::from(code), f64::from(pin), now, value, s.threshold, 0.0]);
                    }
                }
                true
            }
            _ => false,
        }
    }

    /// A latched `output_sag` as read at `now`: `since = now` and the value
    /// and limit at `now`, or `None` when its predicate no longer holds (a
    /// closed-form segment crossed back since the last publish).
    fn sag_projection(&self, r: &LatchRecord, now: f64) -> Option<LatchRecord> {
        let k = *self.slow_model.sag_of_device.get(r.device as usize).filter(|&&k| k != u32::MAX)? as usize;
        let e = &self.slow_model.sag_ics[k];
        // W3-C3: a kernel cell's pin is its pin record (an IC's logic pin
        // `li` is record `li + 2`).
        let off = if e.kernel.is_some() { 0 } else { 2 };
        let c = e.outputs.iter().position(|&li| li + off == r.pin as usize)?;
        let SagState::Latched { dir } = self.slow.sag_cell(e.first + c).state else { return None };
        let power = self.sag_power(k, now);
        let node = self.slow_model.cells[e.first + c].node as usize;
        let reading = sag::read(dir, self.slow_voltage(node, now), &power)?;
        Some(LatchRecord { since: now, value: reading.actual, limit: reading.limit, aux: dir.aux(), ..*r })
    }

    /// `bo_engine_device_state`'s W1g rows (C ABI), projected to `now`
    /// without committing anything (point 16): a resistor's or `led`'s
    /// thermal state `[T, P, shutdown]` (none without a code 91 record), and
    /// a PTC's `[tripped, tripStress, recoveryTime]`.
    /// W2c's carry records for the state this solver owns (`crate::carry`):
    /// every capacitor's charge voltage, a battery or limited PSU's state as
    /// `device_state` reads it, and each device's slow physics and latches,
    /// all at `now`, in device order within each family.
    pub(super) fn carry_records(&self, now: f64, out: &mut Vec<f64>) {
        let mut caps: Vec<(usize, f64)> = Vec::new();
        self.stepped.carry_caps(&mut caps);
        self.closed_form.carry_caps(now, &mut caps);
        let in_cc = self.cc_rail_cap_charges(now);
        // A capacitor kernel placed as a rail capacitor (N14 item 1) carries
        // its kernel record (`carry_direct_charges`), not a capacitor's.
        caps.extend(self.fixed_pair_capacitors.iter().enumerate().filter(|(_, c)| !devices::kernel::is_kernel_kind(self.device_kinds[c.device_index])).map(|(k, c)| (c.device_index, in_cc.iter().find(|&&(j, _)| j == k).map_or_else(|| c.vc_at(now), |&(_, vc)| vc))));
        caps.sort_by_key(|c| c.0);
        for (d, vc) in caps {
            crate::carry::push(out, d, crate::carry::FAMILY_CAPACITOR, &[vc]);
        }
        // P0-MAG: each winding's current (a coupled pair as one record), a
        // fixed-pair inductor's from its closed form at `now`; each
        // thermistor's body temperature (W1h H4c).
        let mut windings: Vec<(usize, u32, Vec<f64>)> = Vec::new();
        self.stepped.carry_windings(&mut windings);
        self.stepped.carry_kernel_charges(&self.voltages, &self.device_kinds, &mut windings);
        // W3-G2: each regime device's held regime, `[kind, regime]`; W3-G3:
        // a held one's hold too, `[kind, regime, to, duty]`.
        if self.kernel_regimes {
            let mut held = Vec::new();
            self.stepped.regimes_into(&mut held);
            windings.extend(held.into_iter().map(|(d, r)| {
                let mut v = vec![self.device_kinds[d as usize] as f64, r.regime as f64];
                if r.duty > 0.0 {
                    v.extend([r.to as f64, r.duty]);
                }
                (d as usize, crate::carry::FAMILY_KERNEL_REGIME, v)
            }));
        }
        if !self.kernels.is_empty() {
            let rail = self.hub.as_ref().map(|h| h.node);
            self.kernels.carry_direct_charges(&self.voltages, &self.device_kinds, &|n| self.fixed_node[n] || Some(n) == rail, &mut windings);
            // N16 item 2 (a) (N14V): a capacitor kernel placed as a rail
            // capacitor carries the charge its twin's record does (in CC the
            // segment's at `now`, `cc_rail_cap_charges`), not the rail as
            // last published: its rail terminal is its far one's plus it.
            for (k, c) in self.fixed_pair_capacitors.iter().enumerate().filter(|(_, c)| devices::kernel::is_kernel_kind(self.device_kinds[c.device_index])) {
                let vc = in_cc.iter().find(|&&(j, _)| j == k).map_or_else(|| c.vc_at(now), |&(_, vc)| vc);
                if let Some((_, _, v)) = windings.iter_mut().find(|w| w.0 == c.device_index && w.1 == crate::carry::FAMILY_KERNEL_CHARGE) {
                    // PSUNL2 (item 2.3): the pair's two terminals, which
                    // are not the first two where the rail is a later one.
                    let (ta, tb) = self.rail_pair_terminals(c);
                    if Some(c.nodes.0) == rail {
                        v[2 + ta] = v[2 + tb] + vc;
                    } else {
                        v[2 + tb] = v[2 + ta] - vc;
                    }
                }
            }
        }
        windings.extend(self.fixed_pair_inductors.iter().map(|l| (l.device_index, crate::carry::FAMILY_INDUCTOR, vec![l.winding_at(now)])));
        windings.extend(self.fixed_pair_thermistors.iter().map(|th| (th.device_index, crate::carry::FAMILY_THERMISTOR, vec![th.sync(now, &self.voltages, self.live_params.get(&th.device_index))])));
        windings.sort_by_key(|w| w.0);
        for (d, family, values) in windings {
            crate::carry::push(out, d, family, &values);
        }
        let mut state = Vec::new();
        for (d, &kind) in self.device_kinds.iter().enumerate() {
            let family = match kind {
                kinds::BATTERY_PACK => crate::carry::FAMILY_BATTERY,
                kinds::BENCH_PSU => crate::carry::FAMILY_PSU,
                _ => continue,
            };
            if self.hub_device_state(d, now, &mut state).is_some_and(|n| n > 0) {
                crate::carry::push(out, d, family, &state);
            }
        }
        let nan = f64::NAN;
        // One slow key's layout, `None` when it holds nothing.
        let slow_of = |d: usize| -> Option<[f64; crate::carry::slow::LEN]> {
            let failed = self.slow.is_failed(d);
            let stress = self.slow.stress(d).map(|s| s.value_at(now));
            let thermal = self.slow.thermal(d).map(|th| (th.temperature_at(now), f64::from(u8::from(th.shutdown)), th.t_hold));
            let ptc = self.slow.ptc(d).map(|p| p.projected(now));
            if !failed && stress.is_none() && thermal.is_none() && ptc.is_none() {
                return None;
            }
            let (temperature, shutdown, t_hold) = thermal.unwrap_or((nan, nan, nan));
            let (tripped, ptc_stress, rt) = ptc.map_or((nan, nan, nan), |(t, s, r)| (f64::from(u8::from(t)), s, r));
            Some([f64::from(u8::from(failed)), stress.unwrap_or(nan), temperature, shutdown, tripped, ptc_stress, rt, t_hold])
        };
        // P0-SG: an array's channels are slow keys past the devices
        // (`array_channel_key`); its record is their four layouts.
        let mut arrays_before = 0;
        for (d, &kind) in self.device_kinds.iter().enumerate() {
            if kind == kinds::RESISTOR_ARRAY {
                let base = self.device_kinds.len() + devices::ARRAY_CHANNEL_PINS.len() * arrays_before;
                arrays_before += 1;
                if base >= self.slow.device_count() {
                    continue;
                }
                let chunks: Vec<Option<[f64; crate::carry::slow::LEN]>> = (0..devices::ARRAY_CHANNEL_PINS.len()).map(|c| slow_of(base + c)).collect();
                if chunks.iter().any(Option::is_some) {
                    let fresh = [0.0, nan, nan, nan, nan, nan, nan, nan];
                    let values: Vec<f64> = chunks.iter().flat_map(|c| c.unwrap_or(fresh)).collect();
                    crate::carry::push(out, d, crate::carry::FAMILY_SLOW, &values);
                }
                continue;
            }
            if let Some(values) = slow_of(d) {
                crate::carry::push(out, d, crate::carry::FAMILY_SLOW, &values);
            }
        }
        let mut latched: Vec<LatchRecord> = self.slow.latched().to_vec();
        latched.sort_by_key(|r| r.device);
        for r in latched {
            crate::carry::push(out, r.device as usize, crate::carry::FAMILY_LATCH, &[r.code as f64, r.pin as f64, r.since, r.value, r.limit, r.aux]);
        }
        let mut sag = Vec::new();
        for ic in &self.slow_model.sag_ics {
            let cells = ic.first..ic.first + ic.outputs.len();
            if cells.clone().all(|c| self.slow.sag_cell(c).state == SagState::Ok) {
                continue;
            }
            sag.clear();
            sag.push(ic.outputs.len() as f64);
            for c in cells {
                sag.extend(match self.slow.sag_cell(c).state {
                    SagState::Ok => [0.0, nan, nan],
                    SagState::Pending { dir, t_s } => [1.0, dir.aux(), t_s],
                    SagState::Latched { dir } => [2.0, dir.aux(), nan],
                });
            }
            crate::carry::push(out, ic.device, crate::carry::FAMILY_SAG, &sag);
        }
    }

    /// W2c's seed (program v4's `CARRY` block, already validated), at load
    /// before the settle, at `START_TIME`: capacitor charges into whichever
    /// solver holds each, a battery's discharge counts (its SoC came in as
    /// the record's `soc0`, `crate::carry::with_carried_soc`), and the slow
    /// physics (failed flags, latches, stress, temperature, PTC trip state),
    /// whose stamps are then set from it so the settle's first solve sees an
    /// open fuse or a tripped PTC. A value the device has no integrator for
    /// (a stress onto a resistor no longer rated) is dropped, and `NaN`
    /// reads as none. A PSU's regime is not seeded: the settle decides it
    /// from the carried charges, as classic's first step does from its
    /// carried `reg` and the same charges (a rail capacitor short of the
    /// setpoint draws past the limit).
    pub(crate) fn seed_carry(&mut self, block: &[f64]) -> Result<(), String> {
        use crate::carry::{self, slow::*};
        let t = self.start_time;
        let mut touched: Vec<usize> = Vec::new();
        for r in carry::records(block).expect("a validated block") {
            if !carry::known(&r) {
                continue;
            }
            let (d, v) = (r.device, r.values);
            match r.family {
                carry::FAMILY_CAPACITOR => {
                    let stepped = self.stepped.seed_vc(d, v[0]);
                    let closed = self.closed_form.seed_vc(d, v[0]);
                    if !stepped && !closed {
                        if let Some(c) = self.fixed_pair_capacitors.iter_mut().find(|c| c.device_index == d) {
                            c.vc0 = v[0];
                        }
                    }
                }
                carry::FAMILY_KERNEL_CHARGE => {
                    if let Some(v) = carry::kernel_record_voltages(self.device_kinds[d], v) {
                        // N14 item 1: a capacitor kernel on a bench supply's
                        // rail is a rail capacitor; its record's terminal
                        // voltages are its charge, as its twin's `vc` (the
                        // settle decides the regime from them).
                        if let Some(k) = self.fixed_pair_capacitors.iter().position(|c| c.device_index == d) {
                            let (ta, tb) = self.rail_pair_terminals(&self.fixed_pair_capacitors[k]);
                            self.fixed_pair_capacitors[k].vc0 = v[ta] - v[tb];
                        } else {
                            self.stepped.seed_kernel_charge(d, v);
                        }
                    }
                }
                // W3-G2: the regime held from the load, in the stepped shape
                // and the solver's own copy (its readouts).
                carry::FAMILY_KERNEL_REGIME => {
                    if let Some(r) = carry::kernel_record_regime(self.device_kinds[d], v) {
                        self.stepped.seed_regime(d as u32, r);
                        self.kernels.set_held(d as u32, r);
                    }
                }
                carry::FAMILY_INDUCTOR | carry::FAMILY_COUPLED | carry::FAMILY_THERMISTOR => {
                    if !self.stepped.seed_winding(d, v) {
                        if let Some(l) = self.fixed_pair_inductors.iter_mut().find(|l| l.device_index == d) {
                            l.i0 = v[0];
                        } else if let Some(th) = self.fixed_pair_thermistors.iter().find(|th| th.device_index == d) {
                            th.seed(v[0]);
                        }
                    }
                }
                carry::FAMILY_BATTERY => {
                    let (discharged, rejected) = (v[4], v[5]);
                    if let Some(hub) = self.hub.as_mut().filter(|h| h.device == d) {
                        hub.state.battery.discharged = discharged;
                        hub.state.battery.rejected = rejected;
                    }
                    if let Some(e) = self.exact.as_mut().filter(|e| e.device == d) {
                        e.battery.discharged = discharged;
                        e.battery.rejected = rejected;
                        let state = e.battery;
                        self.stepped.set_cell_state(state);
                    }
                }
                carry::FAMILY_SLOW => {
                    // An array's record is its channels' (`carry::slow`).
                    let keys: Vec<usize> = if self.device_kinds.get(d) == Some(&kinds::RESISTOR_ARRAY) {
                        let before = self.device_kinds[..d].iter().filter(|&&k| k == kinds::RESISTOR_ARRAY).count();
                        let base = self.device_kinds.len() + devices::ARRAY_CHANNEL_PINS.len() * before;
                        (base..base + devices::ARRAY_CHANNEL_PINS.len()).collect()
                    } else {
                        vec![d]
                    };
                    for (c, d) in keys.into_iter().enumerate() {
                        let v = &v[c * LEN..(c + 1) * LEN];
                        if d >= self.slow.device_count() {
                            continue;
                        }
                    if v[FAILED] == 1.0 {
                        self.slow.seed_failed(d);
                    }
                    if let (false, Some(s)) = (v[STRESS].is_nan(), self.slow.stress_mut(d)) {
                        s.s0 = v[STRESS];
                        s.t0 = t;
                    }
                    if let (false, Some(th)) = (v[TEMPERATURE].is_nan(), self.slow.thermal_mut(d)) {
                        th.temp0 = v[TEMPERATURE];
                        th.t0 = t;
                        th.shutdown = v[SHUTDOWN] == 1.0;
                        th.t_hold = if v[T_HOLD].is_nan() { v[TEMPERATURE] } else { v[T_HOLD] };
                    }
                    if let (false, Some(p)) = (v[PTC_TRIPPED].is_nan(), self.slow.ptc_mut(d)) {
                        if v[PTC_TRIPPED] == 1.0 {
                            p.trip(t);
                        }
                        p.stress = if v[PTC_STRESS].is_nan() { 0.0 } else { v[PTC_STRESS] };
                        p.rt = if v[PTC_RT].is_nan() { 0.0 } else { v[PTC_RT] };
                    }
                    touched.push(d);
                    }
                }
                carry::FAMILY_LATCH => {
                    self.slow.seed_latch(LatchRecord { device: d as u32, code: v[0] as u32, pin: v[1] as i32, since: v[2], value: v[3], limit: v[4], aux: v[5] });
                }
                carry::FAMILY_SAG => {
                    let Some(&k) = self.slow_model.sag_of_device.get(d).filter(|&&k| k != u32::MAX) else { continue };
                    let (first, n) = (self.slow_model.sag_ics[k as usize].first, self.slow_model.sag_ics[k as usize].outputs.len());
                    if v[0] != n as f64 {
                        return Err(format!("carry: IC device {d}'s {} output_sag windows for {n} outputs", v[0]));
                    }
                    let token = self.slow.token(d);
                    for (i, c) in v[1..1 + 3 * n].chunks_exact(3).enumerate() {
                        let dir = if c[1] == 1.0 { sag::Dir::High } else { sag::Dir::Low };
                        let state = match c[0] {
                            1.0 => {
                                // Its window ends where it would have.
                                self.pending_schedule.push((sag::window_end(c[2]), EventKind::Slow { device: DeviceId(d as u32), token: token & !crate::events::SLOW_ANCHOR }));
                                SagState::Pending { dir, t_s: c[2] }
                            }
                            2.0 => SagState::Latched { dir },
                            _ => SagState::Ok,
                        };
                        *self.sw().sag_state_mut(first + i) = state;
                    }
                }
                _ => {}
            }
        }
        for d in touched {
            if let Some(i) = self.slow_index(d) {
                self.apply_stamp(i, true);
            }
        }
        Ok(())
    }

    /// W2c, live V: the cold decisions (R38 (a)) were taken under the span
    /// at load. After a set the forest's span is taken again, from the
    /// sources' values now and widened by the charges the capacitors hold
    /// (as a carried load's, D10 (a)); while it is within the load's, every
    /// cold device stays provably cold. Past it, every cold device turns hot,
    /// a superset of those the new span makes stressable, and is driven from
    /// the settle that follows (every device is visited there). A rollback
    /// leaves them hot: a hot device that cannot be stressed only costs its
    /// visits.
    /// W2c, live V: the `output_sag` power of every IC on constant supplies,
    /// judged again at their present values (the free verdict, as at load;
    /// a hold still overrides it in [`Self::sag_power`]). A set moves a
    /// constant supply; so does its rollback, back. Without it an IC a set
    /// took out of its window kept the power it had at load, and its outputs
    /// latched `output_sag` where a reload onto that voltage latches none
    /// (W2cV, corpus 02).
    pub(super) fn rejudge_const_power(&mut self) {
        let mut changed: Vec<(usize, digital::power::IcPower)> = Vec::new();
        for (k, e) in self.slow_model.sag_ics.iter().enumerate() {
            let Some(old) = e.const_power else { continue };
            let ic = &self.ics[e.pos].1;
            let p = digital::power::ic_power(ic, self.voltages[ic.vcc.node], self.voltages[ic.gnd.node]);
            if p != old {
                changed.push((k, p));
            }
        }
        if changed.is_empty() {
            return;
        }
        let model = &mut *self.slow_model;
        for (k, p) in changed {
            let e = &mut model.sag_ics[k];
            e.const_power = Some(p);
            let (first, n) = (e.first, e.outputs.len());
            for cell in &mut model.cells[first..first + n] {
                (cell.power, cell.v_gnd, cell.vih, cell.vil) = (if p.powered { POWER_ON } else { POWER_OFF }, p.v_gnd, p.vih, p.vil);
            }
        }
    }

    pub(super) fn rederive_cold(&mut self, now: f64) {
        if !self.slow_model.devs.iter().any(|sd| sd.cold) {
            return;
        }
        let still = self.slow_model.cold_span.is_some_and(|(span0, v_abs0)| {
            let mut ranges = self.slow_model.span_ranges.clone();
            for (k, r) in self.resolved.iter().enumerate() {
                if self.device_kinds[r.device_index] == kinds::VOLTAGE_SOURCE {
                    let v = self.wave.constant[r.device_index];
                    ranges[k] = Some((v, v));
                }
            }
            let Some((span, v_abs)) = span_of_ranges(&self.resolved, &ranges, &self.fixed_node) else { return false };
            let mut caps: Vec<(usize, f64)> = Vec::new();
            self.stepped.carry_caps(&mut caps);
            self.closed_form.carry_caps(now, &mut caps);
            let held: f64 = caps.iter().map(|c| c.1.abs()).sum::<f64>() + self.fixed_pair_capacitors.iter().map(|c| c.vc_at(now).abs()).sum::<f64>();
            let widen = |x: f64| (x + held) * (1.0 + COLD_MARGIN_REL) + COLD_MARGIN_V;
            widen(span) <= span0 && widen(v_abs) <= v_abs0
        });
        if still {
            return;
        }
        let model = &mut *self.slow_model;
        for i in 0..model.devs.len() {
            if !model.devs[i].cold {
                continue;
            }
            model.devs[i].cold = false;
            for k in 0..model.devs[i].parts.len() {
                let p = model.devs[i].parts[k];
                model.part_devs[p].push(i as u32);
            }
        }
    }

    pub(super) fn slow_state_of(&self, device: usize, now: f64, out: &mut Vec<f64>) -> Option<usize> {
        out.clear();
        match *self.device_kinds.get(device)? {
            kinds::RESISTOR | kinds::LED => {
                if let Some(th) = self.slow.thermal(device) {
                    out.extend([th.temperature_at(now), th.power_at(now), f64::from(u8::from(th.shutdown))]);
                }
                Some(out.len())
            }
            kinds::PTC_FUSE => {
                let (tripped, stress, rt) = self.slow.ptc(device)?.projected(now);
                out.extend([f64::from(u8::from(tripped)), stress, rt]);
                Some(out.len())
            }
            _ => None,
        }
    }
}

/// RAMP14 2 / RAMP15: an LED step's `(t, P)` knots over `[start, now]`,
/// bisected until the power at each piece's middle is within `tol_p` of
/// the piece's line, at most 2^12 pieces; the piece keeps its middle as a
/// knot. RAMP17: back from RAMP15's 2 `tol_p` (6.26e-4 C on the 0d led, 1
/// `tol_p` 3.12e-4): accuracy is not traded for ops. `power(t, x)` solves
/// at `t` from the seed `x` (in place); the start is seeded from the end's solution `x_now`, each middle from its
/// ends' `mid` (a line's error, second order in the piece). RAMP16: the
/// knots are written to `knots`, the pieces kept on `stack` (the caller's
/// buffers; `None` leaves them to be cleared). `seed`, the start's seed
/// when the caller has a better one than `x_now` (where it last stood).
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
fn led_knots<S: Clone>(start: f64, now: f64, x_now: S, pe: f64, tol_p: f64, seed: Option<S>, mid: impl Fn(&S, &S) -> S, mut power: impl FnMut(f64, &mut S) -> Option<f64>, knots: &mut Vec<(f64, f64)>, stack: &mut Vec<(f64, f64, S, f64, f64, S, u32)>) -> Option<()> {
    let mut x_start = seed.unwrap_or_else(|| x_now.clone());
    let ps = power(start, &mut x_start)?;
    knots.clear();
    knots.push((start, ps));
    stack.clear();
    stack.push((start, ps, x_start, now, pe, x_now, 0u32));
    while let Some((a, pa, xa, b, pb, xb, depth)) = stack.pop() {
        let m = 0.5 * (a + b);
        let mut xm = mid(&xa, &xb);
        let pm = power(m, &mut xm)?;
        if (pm - 0.5 * (pa + pb)).abs() <= tol_p || depth >= 12 {
            knots.push((m, pm));
            knots.push((b, pb));
        } else {
            stack.push((m, pm, xm.clone(), b, pb, xb, depth + 1));
            stack.push((a, pa, xa, m, pm, xm, depth + 1));
        }
    }
    Some(())
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Class {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            Class::Static => 0,
            Class::FixedPair => 0,
            Class::ClosedForm => 0,
            Class::Stepped => 0,
        }
    }
}

impl crate::snapshot::HeapBytes for SlowDevice {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.device, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.program_device, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.channel, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.kind, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.record, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.nodes, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.class, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.parts, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.p_max, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.r_power, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.led, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.thermal, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.kcl, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.dynamic_owner, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cold, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.static_stamps, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for SagIc {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.device, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pos, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.first, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.outputs, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.const_power, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.kernel, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for CellInfo {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.k, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.node, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.driver, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cf, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.power, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.v_gnd, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vih, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vil, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for NodeNote {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cells, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cells_end, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.leds, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.leds_end, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.part, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for SafeLed {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.device, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.start, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.end, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for SafeJunction {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.anode, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cathode, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.v_safe, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for SlowModel {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cold_span, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.span_ranges, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.devs, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.of_device, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.part_devs, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.live_devs, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.sag_ics, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.sag_of_device, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cells, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.part_cells, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.part_sag, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.node_note, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.note_cells, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.led_on_node, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.part_noted, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.live_sag, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.live_sag_inputs, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.live_sag_always, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.stepped_junctions, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.load_laws, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.junctions_of, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.led_safe, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.safe_junctions, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.any, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for SlowScratch {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.trailed, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pub_flag, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pub_list, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.driver_changes, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.driver_cell, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cell_bits, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cell_force, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cells_any, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cell_gate, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.live_seen, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.live_seen_ok, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.dev_bits, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.force_bits, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.devs_any, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.journal, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.sag_due, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.revisit, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.sag_all, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.loaded, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.dirty, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.republish, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.touched, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ptc_since, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ptc_log, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rail_seg, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.step_sens, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.step_key, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.step_may, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.step_terms, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.thevenin, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.led_motion, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.led_moving, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.led_k, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.led_knots, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.led_stack, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.led_last, w); }
        n
    }
}
