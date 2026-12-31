//! The production IC [`DeviceEvaluator`] (core/README.md, "Kernel semantics:
//! the digital core (W1c)" / "...: sequential ICs (W1d)" / "...: memories
//! (W1d)") and its registration against a live [`Kernel`]. W1c combinational
//! dispatch owned by worker I1; the W1d family dispatch (this file's own
//! `Family` enum, the sequential/memory branches of `evaluate`/`on_settled`/
//! `snapshot`/`restore`/`seed_memory`/`take_eeprom_updates`, and widening
//! `register` to every IC kind) is W1d worker K1's kernel-infrastructure
//! wiring — the real per-kind register/memory logic behind
//! `digital::sequential`/`digital::memory` is D1/D2's.
//!
//! This file adds no digital logic of its own for the combinational path:
//! every combinational IC is read and evaluated straight through the step-1
//! functions this crate already carries — `digital::power::ic_power`,
//! `digital::levels::read`, `digital::combinational::evaluate`,
//! `digital::delay::driver_requests` — exactly the way `solve::ic_tests`'s
//! test-only `IcHarness` (step 2a) already proved out end to end against a
//! real `Kernel`/`PartitionedSolver` pair. For a sequential or memory IC, the
//! read/power steps are identical but the truth table is replaced by a call
//! into that IC's own family evaluator (`digital::sequential::evaluate` /
//! `digital::memory::evaluate`), which returns a [`digital::FamilyOutput`]
//! this file maps onto `DriverRequest`s and digital-slot writes instead of
//! `digital::delay::driver_requests`'s job for the combinational family.
//!
//! IC output stages are not behind `devices::stamp`/`devices::current` at
//! all (`devices/mod.rs`'s own module doc) — a `Driver`'s stamp is the
//! partition solver's job (`solve::static_part`, R6b's file), not this
//! module's; this file only creates the `Driver`s and answers what they
//! should request each delta.

use crate::digital::ne555::{Seen, Set, SetWait, Told};
use crate::digital::power::{IcPower, PowerHold};
use crate::digital::{self, IcRecord};
use crate::drivers::{DelaySet, Driver, DriverStage};
use crate::events::{DeviceId, DriverId, Mode};
use crate::kernel::{DeviceEvaluator, DriverRequest, Kernel};
use crate::kinds;
use crate::program::{Device, Program};
use crate::solve::PartitionSolver;

/// Which family of evaluator an IC's own state belongs to (core/README.md's
/// W1d dispatcher): combinational keeps its per-LOGIC-pin Schmitt state
/// (unchanged from W1c); sequential and memory each carry one state struct
/// per device, built once at registration from the device's own record (a
/// memory's also from its ROM words, when it has any).
#[derive(Debug)]
enum Family {
    Combinational { schmitt_state: Vec<bool> },
    Sequential(digital::sequential::SeqState),
    Memory(digital::memory::MemState),
    /// NE555 point 1: its own family, one latch bit per device. Dispatched
    /// specially in `evaluate`/`on_settled` (this file's own doc comment) --
    /// it shares `IcEntry::family_slots`' single-slot publish path with
    /// Sequential/Memory, but reads no logic level and writes no
    /// `last_reads` at all.
    Ne555(digital::ne555::Ne555State),
    /// W4-AVR P2: an MCU board, its run-ahead program and the timer it has
    /// asked for. Dispatched specially in `evaluate`, as the 555 is.
    #[cfg(feature = "avr")]
    Avr(Box<AvrState>),
    /// W4AVR-30: a board part's electrical side (the DHT): its one driver is
    /// the supply load, requested LOW once and gated by the part's own power
    /// window in `solve::ic_driver_branches`; the sensor itself lives on the
    /// board (`AvrState::parts`). Dispatched with the board, cold.
    #[cfg(feature = "avr")]
    Part,
    /// W7-R7 P2: the Pico, its run-ahead RP2040 in simulated time.
    /// Dispatched with the AVR boards, cold.
    #[cfg(all(feature = "avr", feature = "rp2040"))]
    Pico(Box<PicoState>),
}

/// The Pico's family state (`Family::Pico`), as [`AvrState`] without the
/// board parts (P5+).
#[cfg(all(feature = "avr", feature = "rp2040"))]
#[derive(Clone, Debug)]
struct PicoState {
    host: crate::mcu::rp2040::host::PicoHost,
    armed: Option<f64>,
    tag: u64,
    /// The logic pins last asked to be watched: those whose GPIO has an
    /// IO_BANK0 interrupt enabled (`PicoHost::interrupt_inputs`).
    watched: u32,
    over: bool,
}

/// An MCU board's family state (`Family::Avr`): the board in simulated time
/// and the device timer last requested, so an evaluation that finds the same
/// next stop does not queue a second one.
#[cfg(feature = "avr")]
#[derive(Clone, Debug)]
struct AvrState {
    host: crate::mcu::avr::host::BoardHost,
    armed: Option<f64>,
    tag: u64,
    /// W4-AVR P3b: the board pins last asked to be watched
    /// (`DriverRequest::BoardWatches`).
    watched: u32,
    /// W4AVR-25: whether the last evaluation saw the supply past its
    /// absolute maximum (`DriverRequest::SupplyOvervoltage`).
    over: bool,
    /// POLL4 (release blocker 39): the ADC channels whose pin is on a
    /// dynamic partition (`PartitionSolver::board_sampled_node`), and the
    /// instant the last sample on one asked for its re-solve.
    adc_pins: u8,
    sampled: f64,
    /// AVCC1 (release blocker 61): whether the board's 5 V or GND node is on
    /// a dynamic partition: its AVCC, the ADC's reference, is then re-solved
    /// at a sample's instant as a dynamic channel pin is.
    vref_sampled: bool,
    /// W4AVR-30: the DHTs on this board's pins (`kinds::DHT` records naming
    /// it), in program order.
    parts: Vec<PartLink>,
    /// W4AVR-33: the BMP280s on this board's I2C bus (`kinds::BMP280`
    /// records naming it), in program order: `cpu.p.parts.i2c[k]` is
    /// `buses[k]`'s sensor.
    buses: Vec<BusLink>,
    /// W4AVR-40: the servos whose SIG is on this board's pins (`kinds::SERVO`
    /// records naming it), in program order: `host.servos[k]` is
    /// `servos[k]`'s shaft.
    servos: Vec<ServoLink>,
    /// W4AVR-38: the HD44780s whose bus is on this board's pins
    /// (`kinds::HD44780` records naming it), in program order:
    /// `host.lcds[k]` is `lcds[k]`'s controller.
    lcds: Vec<LcdLink>,
    /// W4AVR-39: the MAX7219s whose lines are on this board's pins
    /// (`kinds::MAX7219` records naming it), in program order:
    /// `host.mxs[k]` is `mxs[k]`'s registers.
    mxs: Vec<MxLink>,
    /// SLEEP3: the first of the chip-load drivers (`sleep::CHIP_LOADS_A`,
    /// `chip_load_drivers`), `None` for a board without them, and the load
    /// they show (`u16::MAX` before the first evaluation).
    chip_at: Option<usize>,
    chip: u16,
    /// RESETAREF: the drivers of AREF's RREF and RESET's pull-up, when wired
    /// (`register`, after the chip loads).
    aref_at: Option<usize>,
    reset_at: Option<usize>,
}

#[cfg(feature = "avr")]
impl AvrState {
    /// POLL3 (release blocker 39): the pre-image `IcEvaluator::save` takes
    /// at each evaluation, refilled in place (`BoardHost::copy_from`).
    fn copy_from(&mut self, source: &Self) {
        let AvrState { host, armed, tag, watched, over, adc_pins, sampled, vref_sampled, parts, buses, servos, lcds, mxs, chip_at, chip, aref_at, reset_at } = source;
        self.aref_at = *aref_at;
        self.reset_at = *reset_at;
        self.chip_at = *chip_at;
        self.chip = *chip;
        self.host.copy_from(host);
        self.armed = *armed;
        self.tag = *tag;
        self.watched = *watched;
        self.over = *over;
        self.adc_pins = *adc_pins;
        self.sampled = *sampled;
        self.vref_sampled = *vref_sampled;
        self.parts.clone_from(parts);
        self.buses.clone_from(buses);
        self.servos.clone_from(servos);
        self.lcds.clone_from(lcds);
        self.mxs.clone_from(mxs);
    }
}

/// A MAX7219 record's link to its board (W4AVR-39): its own IC record (the
/// lines' nodes, its supply and power window), each line's board pin, its
/// device, and whether the board's last evaluation found it powered.
#[cfg(feature = "avr")]
#[derive(Clone, Debug)]
struct MxLink {
    ic: digital::IcRecord,
    pins: [u8; crate::mcu::avr::max7219::ROLES],
    device: usize,
    powered: bool,
}

/// An HD44780 record's link to its board (W4AVR-38): its own IC record (the
/// bus lines' nodes, its supply and power window), each line's board pin
/// (`hd44780::NO_PIN`: open, `RAIL_PIN`: on a rail), its device, its
/// reload key (W4AVR-42), and whether the board's last evaluation found it
/// powered.
#[cfg(feature = "avr")]
#[derive(Clone, Debug)]
struct LcdLink {
    ic: digital::IcRecord,
    pins: [u8; crate::mcu::avr::hd44780::ROLES],
    device: usize,
    /// W4AVR-42: `LcdSlot::key`.
    key: u32,
    powered: bool,
}

/// A servo record's link to its board (W4AVR-40): its own IC record (SIG,
/// `vplus` and `gnd` nodes), the board pin on SIG, its params, its device,
/// the drivers of its idle and moving loads (`register`'s pass after every
/// driver exists), and the load this board last switched it to.
#[cfg(feature = "avr")]
#[derive(Clone, Debug)]
struct ServoLink {
    ic: digital::IcRecord,
    pin: u8,
    params: crate::mcu::avr::servo::ServoParams,
    device: usize,
    /// W4AVR-42: the idle load's driver, which this board owns too: it is
    /// off while the moving one is on, so the servo stamps exactly classic's
    /// one resistor in either state.
    idle_driver: Option<DriverId>,
    move_driver: Option<DriverId>,
    loaded: Option<bool>,
}

/// A BMP280 record's link to its board's bus (W4AVR-33): its own IC record
/// (supply nodes and power window), its address and the ambient its params
/// set.
#[cfg(feature = "avr")]
#[derive(Clone, Debug)]
struct BusLink {
    ic: digital::IcRecord,
    /// W4AVR-34: `kinds::BMP280` or `kinds::SSD1306`.
    kind: u32,
    address: u8,
    celsius: f64,
    pascals: f64,
    /// W4AVR-34, an SSD1306's: its panel height and supply wiring (classic
    /// builds a new module when either changes).
    height: u8,
    external_vcc: bool,
    /// W4AVR-34, an SSD1306's: its device and the driver of its lit load
    /// (`register`'s pass after every driver exists), and the lit state and
    /// byte count this board's copy last had: a change there switches the
    /// load (the board that changed its copy last, as the one panel classic
    /// shares has the last write).
    device: usize,
    lit_driver: Option<DriverId>,
    shown: Option<(bool, u32)>,
}

/// A DHT record's link to its board (W4AVR-30): its own IC record (supply
/// nodes and power window, classic `icPowerInfo`), the board pin its DATA
/// shares a net with, and the ambient its params set.
#[cfg(feature = "avr")]
#[derive(Clone, Debug)]
struct PartLink {
    ic: digital::IcRecord,
    port: u8,
    bit: u8,
    variant: u8,
    humidity: f64,
    celsius: f64,
}

impl Clone for Family {
    fn clone(&self) -> Self {
        match self {
            Family::Combinational { schmitt_state } => Family::Combinational { schmitt_state: schmitt_state.clone() },
            Family::Sequential(state) => Family::Sequential(*state),
            Family::Memory(state) => Family::Memory(state.clone()),
            Family::Ne555(state) => Family::Ne555(state.clone()),
            #[cfg(feature = "avr")]
            Family::Avr(state) => Family::Avr(state.clone()),
            #[cfg(feature = "avr")]
            Family::Part => Family::Part,
            #[cfg(all(feature = "avr", feature = "rp2040"))]
            Family::Pico(state) => Family::Pico(state.clone()),
        }
    }

    /// The rollback journal refills a pre-image of the same variant every
    /// time (an IC's family never changes). The Schmitt vector's storage is
    /// reused, and a register's or 555's state is a plain copy. A memory's is
    /// overwritten whole by its derived `clone` (a 189's 16 nibbles are
    /// copied; an EEPROM's image is an `Rc`, so the pre-image shares it
    /// copy-on-write, as the old pool did), not refilled in place.
    fn clone_from(&mut self, source: &Self) {
        match (&mut *self, source) {
            (Family::Combinational { schmitt_state: to }, Family::Combinational { schmitt_state: from }) => to.clone_from(from),
            (Family::Sequential(to), Family::Sequential(from)) => *to = *from,
            (Family::Ne555(to), Family::Ne555(from)) => *to = *from,
            (Family::Memory(to), Family::Memory(from)) => to.clone_from(from),
            #[cfg(feature = "avr")]
            (Family::Avr(to), Family::Avr(from)) => to.copy_from(from),
            #[cfg(all(feature = "avr", feature = "rp2040"))]
            (Family::Pico(to), Family::Pico(from)) => to.clone_from(from),
            _ => *self = source.clone(),
        }
    }
}

/// One registered IC: its typed record, the driver ids for its
/// `digital::output_capable` pins (in that same order — also this IC's
/// digital-slot order for the COMBINATIONAL family only, `IcRecord::slot_base
/// + i` for output-capable pin `i`, core/README.md's "A digital slot belongs
/// to each output-capable pin in pin order"; a sequential/memory IC's slots
/// use a DIFFERENT indexing — see `family_slots`' own doc comment), and its
/// family state.
#[derive(Debug, Clone)]
struct IcEntry {
    device_index: usize,
    record: crate::shared::Shared<IcRecord>,
    output_drivers: crate::shared::Shared<[DriverId]>,
    family: Family,
    /// This IC's logic-pin reads at its own previous POWERED evaluation
    /// (W1d contract, delays point 3 / sequential point 4 / memory point 7):
    /// `None` before the first one. Kept for every family, not only
    /// sequential/memory: the combinational delay tail (the 74ls157's
    /// `strobe`, the 74ls245's `oeEnable`/`oeDisable`) uses the identical
    /// cause-detection rule, read from here by `evaluate`'s combinational
    /// arm and passed into `digital::delay::driver_requests`.
    last_reads: Option<Vec<bool>>,
    /// Sequential/memory only: this device's digital-slot readout from its
    /// LAST evaluation (`digital::FamilyOutput::slots`), published by
    /// `on_settled` verbatim (sequential contract point 8 / memories point
    /// 6: "a slot holds the evaluator's view at its latest evaluation, not
    /// the committed pin level"). Sized to the kind's own digital-slot count
    /// at registration (`kinds::shape(kind).digital_slots`) — a DIFFERENT
    /// count, and a different meaning per index, from `output_drivers.len()`
    /// (a 161 has 5 output-capable pins — `qa..qd rco` — but 5 slots keyed
    /// `<id> qa qb qc qd`: the bare count has no driver of its own, and
    /// `rco` has no slot at all). For a combinational entry it is sized the
    /// same way (the kind's slot count, one per output-capable pin) but is
    /// all NaN and never written or read: its slots instead come from driver
    /// levels, exactly as W1c already did.
    family_slots: Vec<f64>,
    /// EDGELOAD1: a sequential or memory IC's next powered evaluations, up to
    /// and including the first with edges live, take its clocked inputs as
    /// levels (`SeqState::take_levels`, `digital::memory::take_levels`). Set
    /// at registration and by every live evaluation that finds the chip
    /// unpowered; a carried IC keeps its carried edge history unless its
    /// carried readout was unpowered. Always false for the other families.
    takes_levels: bool,
    /// Whether the open rollback window's journal already holds this IC's
    /// pre-image (`saved`).
    journaled: bool,
    /// The pre-image, valid while `journaled`.
    saved: Saved,
    /// Whether an evaluation can write anything of this IC but its
    /// `last_reads`, so whether the pre-image must carry `family` and
    /// `family_slots` too. Not the case for a combinational IC without
    /// hysteresis: it keeps no per-pin state (`Family::Combinational`'s
    /// `schmitt_state` is written only by a Schmitt part's reads) and writes
    /// no slot readout (its `family_slots` stay the NaN vector `register`
    /// made, unread), so those two never change.
    saves_state: bool,
    /// The bits of every digital slot this IC owns (`record.slot_base + i`)
    /// as `on_settled` last handed them to the kernel; see
    /// [`IcEvaluator::on_settled`].
    published: Vec<u64>,
    /// Whether this IC was powered at the last `on_settled` call, kept exact
    /// (`IcEvaluator::on_settled`'s supply scan moves it whenever a supply
    /// node's voltage does), so a powered check costs no arithmetic there.
    powered: bool,
    /// Whether this IC is on `IcEvaluator::dirty`, the list of ICs whose
    /// published slots the next `on_settled` must re-derive.
    dirty: bool,
    /// The supply voltages' bits `power` was derived from, and the result:
    /// `digital::power::ic_power` is a pure function of them, so an
    /// evaluation whose supply has not moved (almost all of them) reuses it.
    power_key: Option<(u64, u64)>,
    power: IcPower,
}

/// One node some IC takes its supply from (`vcc` or `gnd`), with the ICs that
/// do and the bits of the voltage `on_settled` last saw on it. A supply
/// almost never moves, so watching these few nodes replaces asking every IC
/// whether it is still powered.
#[derive(Clone, Debug)]
struct SupplyNode {
    node: usize,
    bits: u64,
    ics: Vec<u32>,
}

impl IcEntry {
    /// Appends this IC's changed slots to `out` and records them as
    /// published; `all` publishes every one regardless (the first call).
    fn publish(&mut self, drivers: &[Driver], all: bool, out: &mut Vec<(usize, f64)>) {
        slot_writes(&self.family, &self.output_drivers, &self.family_slots, self.record.slot_base, &mut self.published, self.powered, drivers, all, out);
    }
}

/// The slots of one IC whose value differs from the bits in `published` (or
/// every one, when `all`), in slot order, with `published` updated to match.
///
/// Contract point 10 ("Readouts") for the combinational family: a digital
/// slot holds the pin's committed level while driven (1.0 HIGH, 0.0 LOW — an
/// `OPEN_COLLECTOR` pin released HIGH reads exactly like a push-pull HIGH
/// here, since its `Driver::committed()` is `Some(High)` regardless of
/// whether the solver's own stamp then releases it or drives it — point 8's
/// electrical distinction, not a readout one) and `NaN` while the IC is
/// unpowered or the driver is uncommitted/reset (`None`) or mid-HIZ
/// (`Some(Hiz)`, unreachable in practice — `digital::delay::driver_requests`
/// never requests it — but handled rather than assumed impossible).
///
/// W1d sequential point 8 / memories point 6 for the other families: a slot
/// holds the evaluator's OWN view from its latest evaluation (`family_slots`,
/// already NaN while unpowered — see `IcEvaluator::evaluate`'s own doc
/// comment), not a driver's committed level at all — `powered` is still
/// applied here too, defensively, for parity with the combinational branch's
/// identical belt-and-suspenders read of live power state rather than
/// trusting a value computed earlier in the same instant.
#[allow(clippy::too_many_arguments)]
fn slot_writes(
    family: &Family,
    output_drivers: &[DriverId],
    family_slots: &[f64],
    slot_base: usize,
    published: &mut [u64],
    powered: bool,
    drivers: &[Driver],
    all: bool,
    out: &mut Vec<(usize, f64)>,
) {
    match family {
        Family::Combinational { .. } => {
            for (i, &driver_id) in output_drivers.iter().enumerate() {
                let value = if !powered {
                    f64::NAN
                } else {
                    match drivers[driver_id.0 as usize].committed() {
                        Some(Mode::High) => 1.0,
                        Some(Mode::Low) => 0.0,
                        Some(Mode::Hiz) | None => f64::NAN,
                    }
                };
                if all || value.to_bits() != published[i] {
                    published[i] = value.to_bits();
                    out.push((slot_base + i, value));
                }
            }
        }
        #[cfg(feature = "avr")]
        Family::Avr(_) | Family::Part => {}
        #[cfg(all(feature = "avr", feature = "rp2040"))]
        Family::Pico(_) => {}
        Family::Sequential(_) | Family::Memory(_) | Family::Ne555(_) => {
            for (i, &value) in family_slots.iter().enumerate() {
                let value = if powered { value } else { f64::NAN };
                if all || value.to_bits() != published[i] {
                    published[i] = value.to_bits();
                    out.push((slot_base + i, value));
                }
            }
        }
    }
}

/// One IC's pre-image, taken before the first thing an instant wrote to it:
/// exactly the state `snapshot` used to clone for every IC at every instant.
/// It lives inside the IC's own entry (`IcEntry::saved`) and is only
/// meaningful while `IcEntry::journaled` is set, so taking one refills
/// storage that is already there instead of moving a record in and out of a
/// pool.
#[derive(Debug, Clone)]
struct Saved {
    family: Family,
    last_reads: Option<Vec<bool>>,
    family_slots: Vec<f64>,
    takes_levels: bool,
}

/// The production IC evaluator. One instance covers every IC in a loaded
/// program — `register` below builds it in one pass, alongside creating
/// each IC's output drivers, which is why the two are wired together rather
/// than split across two calls (`solve::ic_tests`'s own `register_ics`/
/// `IcHarness::new` split exists only because that test-only harness is
/// built AFTER the drivers it needs ids from already exist; this module's
/// `register` does the same thing in one function since nothing else here
/// needs the intermediate list).
#[derive(Debug, Clone)]
pub struct IcEvaluator {
    ics: Vec<IcEntry>,
    /// [`crate::program::Options::at_a_point`].
    at_a_point: bool,
    /// The 555s' places in `ics`.
    ne555s: Vec<u32>,
    /// Stat 12 (IC evaluations, core/README.md's "Stat indices"). Bumped at
    /// the top of every [`DeviceEvaluator::evaluate`] call, powered or not —
    /// "evaluation" here is the kernel's own vocabulary (a reader actually
    /// being asked to evaluate this delta), not classic's cache-miss-only
    /// `digitalEvaluationCount`, which the contract explicitly says this
    /// need not match (point 7: "need not equal classic's
    /// digitalEvaluationCount (D27)") — this crate has no combinational
    /// signature cache to miss against. Deliberately NOT part of
    /// [`DeviceEvaluator::snapshot`]/[`restore`]: a rolled-back instant's
    /// evaluations still happened and still count, exactly like
    /// `kernel::KernelStats` itself sits outside `Kernel::advance`'s own
    /// snapshot/restore envelope.
    evaluations: u64,
    /// `device_index -> position in `ics``, `u32::MAX` for a device that is
    /// not a registered IC: `evaluate` used to find its entry by scanning
    /// every IC on every call.
    position_of_device: crate::shared::Shared<[u32]>,
    /// Whether a rollback window is open (`begin_instant`..`end_instant`/
    /// `rollback_instant`): only then does a write to an IC save its
    /// pre-image first.
    journaling: bool,
    /// The positions in `ics` of the ICs written in the open window, one
    /// each, whose pre-images are in `IcEntry::saved` (`IcEntry::journaled`).
    journal: Vec<u32>,
    /// The 555s whose latch flipped once in the open window (since its last
    /// latch baseline, [`DeviceEvaluator::new_latch_baseline`]), by position
    /// in `ics`, each with whether another device's driver has changed since
    /// that flip. A second flip with none between returns the latch to the
    /// state that flipped it, its own output the only cause: the zero-delay
    /// loop of NE555 point 11 ([`DeviceEvaluator::zero_delay_loop`]). A
    /// second flip after another device changed answers that change (a
    /// delta-cycle hazard into TRIG or RST) and counts as a first flip
    /// again. Empty outside a window: load settling keeps the pass cap
    /// alone.
    latch_flips: Vec<(u32, bool)>,
    /// What each 555 with a wired CTL that changed its mind in this instant
    /// last drove ([`digital::ne555::undecided`]).
    ctl_drives: Vec<(u32, bool)>,
    /// Whether a 555 in the open window flipped back.
    latch_loop: bool,
    /// Scratch for one evaluation's pin reads.
    levels: Vec<bool>,
    /// Scratch for a combinational evaluation's truth-table result.
    results: Vec<Option<bool>>,
    /// Scratch for a sequential or memory evaluation's result.
    family_out: digital::FamilyOutput,
    /// Whether `on_settled` has published yet: its first call hands the
    /// kernel every slot, later ones only what changed.
    published_once: bool,
    /// Positions in `ics` whose published slots `on_settled` must re-derive:
    /// an IC joins when a driver of its own commits or resets
    /// ([`DeviceEvaluator::driver_changed`]), when one that keeps its readout
    /// in `family_slots` is evaluated, and when its supply crosses its power
    /// window. `IcEntry::dirty` marks membership.
    dirty: Vec<u32>,
    /// `DriverId -> position in `ics``, `u32::MAX` for a driver no IC owns.
    driver_owner: crate::shared::Shared<[u32]>,
    /// Every distinct supply node of every IC; see [`SupplyNode`].
    supplies: crate::shared::Shared<[SupplyNode]>,
    /// The solver's power-hold table as the last `on_settled` saw it (empty
    /// while nothing was held): an IC whose hold changed is re-checked, as
    /// one whose supply moved is.
    seen_holds: Vec<PowerHold>,
    /// How many ICs `on_settled_into`'s incremental path has looked at, for
    /// the tests that pin its cost to what changed.
    #[cfg(test)]
    visited: u64,
}


impl IcEvaluator {
    fn new(ics: Vec<IcEntry>) -> Self {
        let device_count = ics.iter().map(|e| e.device_index + 1).max().unwrap_or(0);
        let ne555s = (0u32..).zip(&ics).filter(|(_, e)| matches!(e.family, Family::Ne555(_))).map(|(at, _)| at).collect();
        let mut position_of_device = vec![u32::MAX; device_count];
        for (at, entry) in ics.iter().enumerate() {
            position_of_device[entry.device_index] = at as u32;
        }
        let driver_count = ics.iter().flat_map(|e| e.output_drivers.iter()).map(|d| d.0 as usize + 1).max().unwrap_or(0);
        let mut driver_owner = vec![u32::MAX; driver_count];
        let mut supply_uses: Vec<(usize, u32)> = Vec::new();
        for (at, entry) in ics.iter().enumerate() {
            for driver in &entry.output_drivers {
                driver_owner[driver.0 as usize] = at as u32;
            }
            supply_uses.push((entry.record.vcc.node, at as u32));
            supply_uses.push((entry.record.gnd.node, at as u32));
        }
        supply_uses.sort_unstable();
        supply_uses.dedup();
        let mut supplies: Vec<SupplyNode> = Vec::new();
        for (node, at) in supply_uses {
            match supplies.last_mut() {
                Some(last) if last.node == node => last.ics.push(at),
                _ => supplies.push(SupplyNode { node, bits: 0, ics: vec![at] }),
            }
        }
        IcEvaluator {
            ics,
            at_a_point: false,
            ne555s,
            evaluations: 0,
            position_of_device: position_of_device.into(),
            journaling: false,
            journal: Vec::new(),
            latch_flips: Vec::new(),
            ctl_drives: Vec::new(),
            latch_loop: false,
            levels: Vec::new(),
            results: Vec::new(),
            family_out: digital::FamilyOutput::default(),
            published_once: false,
            dirty: Vec::new(),
            driver_owner: driver_owner.into(),
            supplies: supplies.into(),
            seen_holds: Vec::new(),
            #[cfg(test)]
            visited: 0,
        }
    }

    /// Adds IC `at` to the list `on_settled` re-derives, once.
    fn mark_dirty(&mut self, at: usize) {
        let entry = &mut self.ics[at];
        if !entry.dirty {
            entry.dirty = true;
            self.dirty.push(at as u32);
        }
    }

    /// The position in `ics` of the IC at program device `device`.
    fn position(&self, device: usize) -> Option<usize> {
        match self.position_of_device.get(device) {
            Some(&p) if p != u32::MAX => Some(p as usize),
            _ => None,
        }
    }

    /// Saves IC `at`'s pre-image into the open window's journal, once per
    /// window and before the first write. Callers check `self.journaling`.
    fn save(&mut self, at: usize) {
        let entry = &mut self.ics[at];
        if entry.journaled {
            return;
        }
        entry.journaled = true;
        entry.saved.last_reads.clone_from(&entry.last_reads);
        entry.saved.takes_levels = entry.takes_levels;
        if entry.saves_state {
            entry.saved.family.clone_from(&entry.family);
            entry.saved.family_slots.clone_from(&entry.family_slots);
        }
        self.journal.push(at as u32);
    }

    /// Closes the window, keeping every write: the pre-images are simply no
    /// longer valid.
    fn end_window(&mut self) {
        for &at in &self.journal {
            self.ics[at as usize].journaled = false;
        }
        self.journal.clear();
        self.journaling = false;
        self.latch_flips.clear();
        self.ctl_drives.clear();
        self.latch_loop = false;
    }

    /// [`DeviceEvaluator::evaluate`]'s body. `live`, when given, is the
    /// kernel's driver table: a request `Driver::request_is_noop` calls inert
    /// is left out of `out` instead of built, and (kernel-side) never
    /// journaled, applied or counted. Without it every request is kept, which
    /// is what load settling's `evaluate` wants.
    ///
    /// `holds` is the solver's power-hold table: a held-off IC reads and
    /// requests nothing (W1c point 1a), exactly as an unpowered one.
    fn evaluate_impl(&mut self, reader: DeviceId, now: f64, acting_on_edges: bool, voltages: &[f64], holds: &[PowerHold], live: Option<&[Driver]>, out: &mut Vec<DriverRequest>) {
        self.evaluations += 1;
        let at = self.position(reader.0 as usize).unwrap_or_else(|| panic!("IcEvaluator: no IC registered for reader {reader:?}"));
        if self.journaling {
            self.save(at);
        }
        let entry = &mut self.ics[at];
        let ic = &entry.record;
        // Read only when some IC is held: this runs at every evaluation.
        let hold = if holds.is_empty() { PowerHold::FREE } else { digital::power::hold_of(holds, entry.device_index) };
        // A combinational IC's readout comes from its drivers' committed
        // levels and its power (`on_settled`), neither of which an evaluation
        // writes; the other families keep theirs in `family_slots`. Whether an
        // evaluation changed one is tracked as it writes them, and puts the IC
        // on the list `on_settled` re-derives.
        let mut slots_changed = false;

        // NE555 point 1: dispatched before any `levels::read`/power-gate/
        // `last_reads` bookkeeping the other three families share below --
        // it has no logic-pin read concept of its own ("no logic level...
        // it publishes its latch instead"). `digital::ne555::evaluate`
        // already re-derives power itself (`None` while unpowered), so this
        // branch does its own power gate rather than sharing the one below.
        if let Family::Ne555(state) = &mut entry.family {
            let stored = state.out_high;
            let mut result = digital::ne555::evaluate(ic, state, voltages, acting_on_edges, hold);
            if let (true, Some(drive)) = (ic.ctl, &mut result) {
                // A reset too near a CTL that has yet to charge waits, here
                // and in a load's frozen passes alike.
                if stored && !*drive && digital::ne555::reset_waits(ic, voltages) {
                    *drive = true;
                    if acting_on_edges {
                        state.out_high = true;
                    }
                }
                let last = self.ctl_drives.iter_mut().find(|d| d.0 == at as u32);
                let hold = match &last {
                    // Power-on, before CTL's capacitor has any charge.
                    _ if *drive != stored && digital::ne555::unreferenced(ic, voltages) => Some(stored),
                    // One change of mind per instant on so little.
                    Some(last) => (*drive != last.1).then_some(last.1),
                    None => None,
                };
                if let Some(held) = hold.filter(|_| digital::ne555::undecided(ic, *drive, voltages)) {
                    *drive = held;
                    if acting_on_edges {
                        state.out_high = held;
                    }
                } else if let Some(last) = last {
                    last.1 = *drive;
                } else if self.journaling && *drive != stored {
                    self.ctl_drives.push((at as u32, *drive));
                }
            }
            #[cfg(test)]
            crate::solve::stepped::e2log(|| {
                let g = voltages[ic.gnd.node];
                format!("555 eval act {acting_on_edges} vs {:.9} thr {:.9} trig {:.9} 2/3vs {:.9} out {stored} -> {result:?}", voltages[ic.vcc.node] - g, voltages[ic.logic[digital::NE555_THR].node] - g, voltages[ic.logic[digital::NE555_TRIG].node] - g, 2.0 / 3.0 * (voltages[ic.vcc.node] - g))
            });
            // NE555 point 11: a latch written back to the value it already
            // left in this window has no consistent state here.
            if self.journaling && state.out_high != stored {
                match self.latch_flips.iter_mut().find(|f| f.0 == at as u32) {
                    Some((_, false)) => self.latch_loop = true,
                    Some(entry) => entry.1 = false,
                    None => self.latch_flips.push((at as u32, false)),
                }
            }
            match result {
                None => {
                    // A set under way is off: with its supply back the chip
                    // starts on it again. One whose HIGH has just come, and
                    // dragged the supply down, is done.
                    let low = live.is_none_or(|d| d[entry.output_drivers[0].0 as usize].committed() == Some(Mode::Low));
                    if state.wait.take().is_some() && low {
                        push_level(out, live, entry.output_drivers[0], Mode::Low, DelaySet::uniform(0.0));
                        push_level(out, live, entry.output_drivers[1], Mode::Low, DelaySet::uniform(0.0));
                    }
                    // Point 10: unpowered -- the slot goes NaN and nothing is
                    // requested (drivers keep their frozen committed level
                    // through the kernel's own power-loss hold). MEMLOSS1:
                    // below its forget level the flip-flop powers up again
                    // with OUT HIGH (classic 8f120b00 `_forgetState`).
                    if acting_on_edges && digital::power::forgets(ic.kind, voltages[ic.vcc.node], voltages[ic.gnd.node]) {
                        state.out_high = true;
                    }
                    for s in entry.family_slots.iter_mut() {
                        slots_changed |= set_slot(s, f64::NAN);
                    }
                }
                Some(out_high) => {
                    // Point 12: the slot holds `outHigh` at every completed
                    // instant while powered.
                    slots_changed |= set_slot(&mut entry.family_slots[0], if out_high { 1.0 } else { 0.0 });
                    // Point 4: OUT HIGH/LOW as the result, DIS LOW when the
                    // result is 0 or HIGH (released) when it is 1 -- the SAME
                    // `Mode` for both drivers -- after the datasheet's delays.
                    let mut lh = 0.0;
                    let mut stands = false;
                    if !out_high {
                        state.wait = None;
                    } else if self.at_a_point {
                        // It has no time to take.
                    } else if !acting_on_edges {
                        // A frozen pass leaves a set carried across an edit
                        // where it is. One the edit itself makes gets its
                        // time in the edge pass, on the settled voltages.
                        stands = state.wait.is_some_and(|w| !w.is_new());
                        if !stands {
                            state.begin(now);
                            lh = digital::ne555::set_delay(&[(0.0, digital::ne555::trigger_depth(ic, digital::ne555::depth_nodes(ic).map(|n| voltages[n])))]);
                        }
                    } else {
                        // The edge pass has no table: the answer goes by it.
                        let out_now = live.map(|d| &d[entry.output_drivers[0].0 as usize]);
                        if out_now.is_some_and(|d| d.committed() != Some(Mode::Low)) {
                            state.wait = None;
                        } else if state.set(now, out_now.is_some_and(|d| d.pending().is_some())) == Set::Ask {
                            out.push(DriverRequest::Ahead { device: DeviceId(entry.device_index as u32), nodes: digital::ne555::depth_nodes(ic).map(|n| n as u32) });
                            stands = true;
                        }
                    }
                    if stands {
                        // OUT and DIS stand as they are, or on their way.
                        if slots_changed && !entry.dirty {
                            entry.dirty = true;
                            self.dirty.push(at as u32);
                        }
                        return;
                    }
                    let level = if out_high { Mode::High } else { Mode::Low };
                    let delays = if self.at_a_point { DelaySet::uniform(0.0) } else { digital::ne555::delays(lh) };
                    push_level(out, live, entry.output_drivers[0], level, delays);
                    push_level(out, live, entry.output_drivers[1], level, delays);
                }
            }
            if slots_changed && !entry.dirty {
                entry.dirty = true;
                self.dirty.push(at as u32);
            }
            return;
        }

        // An MCU board: one cold call, before the power cache the logic ICs
        // share below (W4AVR-10: inlined after it, the board's arm cost the
        // SAP-1 under TurboFan though no board is on it). PERF7: the Pico is
        // in the same test (the last three variants, one compare) and is
        // told apart inside the cold call; its own test here cost the SAP-1
        // +0.16 %.
        #[cfg(feature = "avr")]
        if is_board_family(&entry.family) {
            avr_dispatch(entry, hold, now, acting_on_edges, voltages, live, out);
            return;
        }

        let (v_vcc, v_gnd) = (voltages[ic.vcc.node], voltages[ic.gnd.node]);
        let key = (v_vcc.to_bits(), v_gnd.to_bits());
        if entry.power_key != Some(key) {
            entry.power = digital::power::ic_power(ic, v_vcc, v_gnd);
            entry.power_key = Some(key);
        }
        // The cache holds the free verdict; a hold overrides it (W1c point
        // 1a).
        let mut power = entry.power;
        if !hold.is_free() {
            digital::power::hold_onto(&mut power, ic, v_vcc, v_gnd, hold);
        }
        if !power.powered {
            // W1c contract point 9 / W1d sequential point 3 ("an unpowered
            // device reads, writes and requests nothing, so its state and
            // lastClk freeze") / memories points 3-4: a sequential/memory
            // slot goes NaN while unpowered. The combinational path already
            // returned nothing here before W1d and still does — its slots
            // come from driver levels at `on_settled` time, not from a
            // stored readout, so there is nothing of its own to blank here.
            if !matches!(entry.family, Family::Combinational { .. }) {
                // Memories point 2a: a RAM with a preload holds it again
                // from its power loss. The loss is taken with edges live
                // only, as a write is: the load settle's frozen passes
                // evaluate every IC before any supply is solved, and a chip
                // that reads unpowered there has lost nothing (a carried
                // 189 must keep its carried words). The journal above saved
                // the pre-image, so a failed instant puts the words back.
                // MEMLOSS1: only below the chip's forget level (classic
                // 8f120b00); a latch, counter or register powers up afresh
                // there too.
                if acting_on_edges {
                    take_power_loss(&mut entry.family, ic.kind, v_vcc, v_gnd);
                    // EDGELOAD1: its inputs are levels again when power returns.
                    entry.takes_levels = matches!(entry.family, Family::Sequential(_) | Family::Memory(_));
                }
                for s in entry.family_slots.iter_mut() {
                    slots_changed |= set_slot(s, f64::NAN);
                }
                if slots_changed && !entry.dirty {
                    entry.dirty = true;
                    self.dirty.push(at as u32);
                }
            }
            return;
        }

        // Every logic pin's read, in pin order (W1c contract point 4).
        // Schmitt hysteresis state only exists for the combinational
        // family and the counters' clocks (the cd4060's `clk_in`, the
        // cd4017's `clk`; `kinds::seq_check` rejects `schmitt = 1` on every
        // other sequential/memory kind), so those read through a throwaway
        // per-pin scratch slot instead of a stored one.
        let levels = &mut self.levels;
        levels.clear();
        if power.schmitt.is_none() {
            // No hysteresis state to consult or write: one loop for every pin.
            digital::levels::read_plain_into(ic, &power, voltages, now, levels);
        } else if let Family::Combinational { schmitt_state } = &mut entry.family {
            levels.extend(ic.logic.iter().zip(schmitt_state.iter_mut()).map(|(p, st)| digital::levels::read(ic, &power, p, voltages[p.node], now, st)));
        } else if let Family::Sequential(digital::sequential::SeqState::Cd4060(state)) = &mut entry.family {
            // The cd4060's `schmitt` params belong to `clk_in` alone (W1h H2b): it reads
            // against the hysteresis state that lives in the family state, so a rollback
            // restores it, and every other pin reads plainly.
            let plain = IcPower { schmitt: None, ..power };
            digital::levels::read_plain_into(ic, &plain, voltages, now, levels);
            let at = digital::counters::CD4060_SCHMITT_PIN;
            let clk_in = &ic.logic[at];
            levels[at] = digital::levels::read(ic, &power, clk_in, voltages[clk_in.node], now, &mut state.schmitt);
        } else if let Family::Sequential(digital::sequential::SeqState::Cd4017(state)) = &mut entry.family {
            // CD4017C: the cd4017's `schmitt` params belong to `clk` alone (TI SCHS027:
            // Schmitt action on CLOCK only), as in classic (c27bac28). The level it holds
            // between the thresholds is the counter's own `last_clk`, which
            // `evaluate_cd4017` moves at every live evaluation, so the read works on a
            // copy: no second state, and the carry and snapshot layouts stay as they are.
            let plain = IcPower { schmitt: None, ..power };
            digital::levels::read_plain_into(ic, &plain, voltages, now, levels);
            let at = digital::counters::CD4017_SCHMITT_PIN;
            let clk = &ic.logic[at];
            let mut held = state.last_clk;
            levels[at] = digital::levels::read(ic, &power, clk, voltages[clk.node], now, &mut held);
        } else {
            levels.extend(ic.logic.iter().map(|p| {
                let mut scratch = false;
                digital::levels::read(ic, &power, p, voltages[p.node], now, &mut scratch)
            }));
        }

        // "lastReads is written at every powered evaluation, frozen-settle
        // passes included" (W1d delays point 3) — for every family, not
        // only sequential/memory (this entry's own doc comment on the
        // field). The previous reads are taken out for the evaluation (which
        // only ever sees them as its `last_reads` argument) and their storage
        // is refilled with this evaluation's reads afterwards.
        let previous = entry.last_reads.take();

        match &mut entry.family {
            Family::Combinational { .. } => {
                digital::combinational::evaluate_into(ic.kind, levels, &mut self.results);
                digital::delay::driver_requests_into(ic, &entry.output_drivers, &self.results, levels, previous.as_deref(), live, out);
            }
            Family::Sequential(state) => {
                if entry.takes_levels {
                    entry.takes_levels = take_sequential_levels(state, ic, levels, acting_on_edges);
                }
                digital::sequential::evaluate_into(ic, state, levels, previous.as_deref(), acting_on_edges, now, &mut self.family_out);
                slots_changed = store_slots(&mut entry.family_slots, &self.family_out.slots);
                family_requests_into(entry.device_index, &entry.output_drivers, &self.family_out, live, out);
            }
            Family::Memory(state) => {
                if entry.takes_levels {
                    entry.takes_levels = take_memory_levels(state, ic, levels, acting_on_edges);
                }
                digital::memory::evaluate_into(ic, state, levels, previous.as_deref(), acting_on_edges, now, &mut self.family_out);
                slots_changed = store_slots(&mut entry.family_slots, &self.family_out.slots);
                family_requests_into(entry.device_index, &entry.output_drivers, &self.family_out, live, out);
            }
            // Returned above, before any read or `last_reads` write.
            Family::Ne555(_) => unreachable!("a 555 is dispatched at the top of `evaluate`"),
            #[cfg(feature = "avr")]
            Family::Avr(_) | Family::Part => unreachable!("a board or board part is dispatched before the IC power gate"),
            #[cfg(all(feature = "avr", feature = "rp2040"))]
            Family::Pico(_) => unreachable!("a Pico is dispatched before the IC power gate"),
        }
        if slots_changed && !entry.dirty {
            entry.dirty = true;
            self.dirty.push(at as u32);
        }

        let mut reads = previous.unwrap_or_default();
        reads.clear();
        reads.extend_from_slice(levels);
        entry.last_reads = Some(reads);
    }

    /// What [`DeviceEvaluator::on_settled_into`] would append if it looked at
    /// every IC: the reference its incremental form is asserted against.
    #[cfg(test)]
    fn full_scan(&self, drivers: &[Driver], voltages: &[f64], holds: &[PowerHold]) -> Vec<(usize, f64)> {
        let mut out = Vec::new();
        for entry in &self.ics {
            let powered = entry_verdict(entry, voltages, holds);
            let mut published = entry.published.clone();
            slot_writes(&entry.family, &entry.output_drivers, &entry.family_slots, entry.record.slot_base, &mut published, powered, drivers, false, &mut out);
        }
        out
    }

    /// The device ids `Kernel::settle`'s `all_readers` needs — every
    /// registered IC, in registration (= program device) order. `engine.rs`
    /// calls this once, right after [`register`], to build the reader list
    /// load settling requires (W1c contract point 2: "settle with every IC
    /// as a reader").
    /// W2c's seed (program v4's `CARRY` block), at load before the settle:
    /// each carried IC's family state, its last reads (so the settle's edge
    /// pass sees an edge the reload made, against the level it had), its
    /// slot readout, and its output drivers, returned for the kernel to seed
    /// (`(driver, committed, pending (target, due))`), with the timers the
    /// state needs (an EEPROM write in flight). An EEPROM carried from
    /// another image starts afresh, drivers included, as classic's does. A
    /// record whose counts do not fit the IC is `Err`. EDGELOAD2: also the
    /// ICs seeded, which the load's first settle pass leaves out
    /// (`Kernel::settle_carried`).
    #[allow(clippy::type_complexity)]
    pub fn carry_seed(&mut self, block: &[f64]) -> Result<(Vec<(DriverId, Option<Mode>, Option<(Mode, f64)>)>, Vec<(DeviceId, f64, u64)>, Vec<DeviceId>), String> {
        use crate::carry;
        let (mut drivers, mut timers, mut seeded) = (Vec::new(), Vec::new(), Vec::new());
        for r in carry::records(block)? {
            // A board carried onto the same program comes back whole (the
            // host maps it onto the same id, kind and hex); onto other
            // flash, or with its token no longer held, it starts cold. An
            // empty hex keeps the old program, as classic's reload does.
            #[cfg(feature = "avr")]
            if carry::known(&r) && r.family == carry::FAMILY_BOARD {
                if let Some(Family::Avr(state)) = self.ics.iter_mut().find(|e| e.device_index == r.device).map(|e| &mut e.family) {
                    if let Some(host) = crate::mcu::avr::host::claim_carried(r.values[0] as u32) {
                        let fresh = &state.host.board.cpu.prog;
                        if fresh.is_empty() || **fresh == *host.board.cpu.prog {
                            // W4AVR-43: this program's event pins, not the
                            // old one's.
                            let pins = state.host.event_pins();
                            state.host = host;
                            state.host.set_event_pins(pins);
                            // The carried board's parts are the old
                            // program's; this one's go on (W4AVR-30).
                            attach_parts(state);
                        }
                    }
                }
                // W7-R7c: a Pico carried onto the same boot ROM and flash
                // image comes back whole; onto another image, cold.
                #[cfg(feature = "rp2040")]
                if let Some(Family::Pico(state)) = self.ics.iter_mut().find(|e| e.device_index == r.device).map(|e| &mut e.family) {
                    if let Some(host) = crate::mcu::avr::host::claim_carried_pico(r.values[0] as u32) {
                        if state.host.board.same_image(&host.board) {
                            state.host = host;
                        }
                    }
                }
                continue;
            }
            if !carry::known(&r) || r.family != carry::FAMILY_IC {
                continue;
            }
            let Some(entry) = self.ics.iter_mut().find(|e| e.device_index == r.device) else { continue };
            let seed = carry::ic::decode(entry.record.kind, r.values)?;
            let what = format!("carry: IC device {}", r.device);
            if seed.reads.as_ref().is_some_and(|reads| reads.len() != entry.record.logic.len()) {
                return Err(format!("{what}: {} reads for {} logic pins", seed.reads.as_ref().unwrap().len(), entry.record.logic.len()));
            }
            if seed.slots.len() != entry.family_slots.len() || seed.drivers.len() != entry.output_drivers.len() {
                return Err(format!("{what}: {} slots and {} drivers for {} and {}", seed.slots.len(), seed.drivers.len(), entry.family_slots.len(), entry.output_drivers.len()));
            }
            match &mut entry.family {
                Family::Combinational { schmitt_state } => {
                    if seed.family[0] != schmitt_state.len() as f64 {
                        return Err(format!("{what}: {} Schmitt levels for {} pins", seed.family[0], schmitt_state.len()));
                    }
                    for (b, &v) in schmitt_state.iter_mut().zip(&seed.family[1..]) {
                        *b = carry::ic::bit_of(v)?;
                    }
                }
                Family::Sequential(state) => state.carry_seed(seed.family)?,
                Family::Memory(state) => {
                    if !digital::memory::carry_seed(state, seed.family)? {
                        continue;
                    }
                    if let Some((at, tag)) = digital::memory::carried_timer(state) {
                        timers.push((DeviceId(entry.device_index as u32), at, tag));
                    }
                }
                Family::Ne555(state) => {
                    state.out_high = carry::ic::bit_of(seed.family[0])?;
                    if let Some(w) = SetWait::from_values(&seed.family[1..]).filter(|_| !self.at_a_point) {
                        timers.extend(w.look().map(|at| (DeviceId(entry.device_index as u32), at, 0)));
                        state.wait = Some(w);
                    }
                }
                // A board's record is `FAMILY_BOARD` (above), never an IC's;
                // a board part carries nothing (its sensor rides the board).
                #[cfg(feature = "avr")]
                Family::Avr(_) | Family::Part => continue,
                // A Pico's record is `FAMILY_BOARD` (above), never an IC's.
                #[cfg(all(feature = "avr", feature = "rp2040"))]
                Family::Pico(_) => continue,
            }
            entry.last_reads = seed.reads;
            entry.family_slots.copy_from_slice(seed.slots);
            seeded.push(DeviceId(entry.device_index as u32));
            // EDGELOAD1: a carried chip keeps its carried edge history, so an
            // edge the reload makes against it is real. (One carried while
            // unpowered takes its levels again at the reload's first live
            // evaluation that finds it unpowered.)
            entry.takes_levels = false;
            // A preloaded RAM carried while its supply was out has taken its
            // power loss (the words are the preload again) but its outputs
            // still hold the level of the word it lost. Seeded, they would
            // reach the preload by the chip's real delay once it is powered;
            // classic shows the preload at the load itself. Leaving them
            // unseeded makes the powered load's first request a first
            // observation, which lands at once.
            if matches!(&entry.family, Family::Memory(state) if digital::memory::holds_preload(state)) && entry.family_slots.iter().all(|s| s.is_nan()) {
                continue;
            }
            // At a point nothing waits: a 555's switch under way has happened.
            let at_once = self.at_a_point && matches!(entry.family, Family::Ne555(_));
            drivers.extend(entry.output_drivers.iter().zip(seed.drivers).map(|(&id, (committed, pending))| match pending {
                Some((target, _)) if at_once => (id, Some(target), None),
                _ => (id, committed, pending),
            }));
        }
        Ok((drivers, timers, seeded))
    }

    pub fn reader_ids(&self) -> Vec<DeviceId> {
        self.ics.iter().map(|e| DeviceId(e.device_index as u32)).collect()
    }
}

/// Maps one family evaluator's [`digital::FamilyOutput`] onto the
/// `DriverRequest`s the kernel applies: one `Level` per output-capable pin
/// driver (in the same order `out.requests` carries — the interface's own
/// contract) and one `Timer` per pending deadline the evaluation scheduled
/// (a memory's pending-write completion). The W1d counterpart of
/// `digital::delay::driver_requests` for the combinational family — like
/// that function since W1d point 4 ("no IC requests a reset any more"),
/// there is no `None`/`Reset` arm here at all: every entry in `out.requests`
/// is already a concrete `Mode` (`Hiz` included). A `Level` the driver would
/// ignore (`live`, see [`push_level`]) is left out; a `Timer` never is.
fn family_requests_into(device_index: usize, output_drivers: &[DriverId], out: &digital::FamilyOutput, live: Option<&[Driver]>, reqs: &mut Vec<DriverRequest>) {
    debug_assert_eq!(output_drivers.len(), out.requests.len(), "one driver per output-capable pin, in the same order");
    for (&driver, &(level, delays)) in output_drivers.iter().zip(out.requests.iter()) {
        push_level(reqs, live, driver, level, delays);
    }
    reqs.extend(out.timers.iter().map(|&(at, tag)| DriverRequest::Timer { device: DeviceId(device_index as u32), at, tag }));
}

/// Whether `family` is dispatched by [`avr_dispatch`]: an AVR board, a board
/// part or (with `rp2040`) the Pico. The board variants are the enum's last,
/// so this is one compare on the discriminant, as `Avr | Part` was before
/// the Pico (PERF7).
#[cfg(feature = "avr")]
#[inline(always)]
fn is_board_family(family: &Family) -> bool {
    #[cfg(feature = "rp2040")]
    return matches!(family, Family::Avr(_) | Family::Part | Family::Pico(_));
    #[cfg(not(feature = "rp2040"))]
    return matches!(family, Family::Avr(_) | Family::Part);
}

/// EDGELOAD1: a powered evaluation of a sequential IC that takes its clocked
/// inputs as levels (`IcEntry::takes_levels`); returns whether the next one
/// still does (until the first with edges live has). Cold and out of line:
/// it runs only from the load or a power loss.
#[cold]
#[inline(never)]
fn take_sequential_levels(state: &mut digital::sequential::SeqState, ic: &IcRecord, reads: &[bool], acting_on_edges: bool) -> bool {
    state.take_levels(ic, reads);
    !acting_on_edges
}

/// [`take_sequential_levels`] for a memory IC.
#[cold]
#[inline(never)]
fn take_memory_levels(state: &mut digital::memory::MemState, ic: &IcRecord, reads: &[bool], acting_on_edges: bool) -> bool {
    digital::memory::take_levels(ic, state, reads);
    !acting_on_edges
}

/// An unpowered sequential or memory IC evaluated with edges live
/// (`IcEvaluator::evaluate_impl`): MEMLOSS1, below its forget level
/// (`digital::power::forget_level`) its state powers up afresh; an EEPROM
/// keeps its contents and takes its VCC sense (EDGEIC5: below 3.8 V its
/// write edges do not survive the outage). Cold and out of line, off the
/// powered logic ICs' path.
#[cold]
#[inline(never)]
fn take_power_loss(family: &mut Family, kind: u32, v_vcc: f64, v_gnd: f64) {
    let forgets = digital::power::forgets(kind, v_vcc, v_gnd);
    match family {
        Family::Memory(state) => {
            if forgets {
                digital::memory::power_lost(state);
            }
            digital::memory::eeprom_vcc_sense(state, v_vcc - v_gnd);
        }
        Family::Sequential(state) if forgets => state.power_lost(),
        _ => {}
    }
}

/// [`IcEvaluator::evaluate_impl`] for an MCU board (PERF7: and the Pico,
/// told apart here, off the logic ICs' path): the shared power cache,
/// the hold, then [`avr_evaluate`].
#[cfg(feature = "avr")]
#[cold]
#[inline(never)]
fn avr_dispatch(entry: &mut IcEntry, hold: PowerHold, now: f64, acting_on_edges: bool, voltages: &[f64], live: Option<&[Driver]>, out: &mut Vec<DriverRequest>) {
    #[cfg(feature = "rp2040")]
    if matches!(entry.family, Family::Pico(_)) {
        pico_dispatch(entry, hold, now, voltages, live, out);
        return;
    }
    if matches!(entry.family, Family::Part) {
        // W4AVR-42: a servo's two loads are its board's to switch
        // (`update_servos`).
        if entry.record.kind == kinds::SERVO {
            return;
        }
        // A board part's supply load: LOW is its `vcc` to `gnd` load, which
        // `ic_driver_branches`' power gate stamps only while it is powered.
        push_level(out, live, entry.output_drivers[0], Mode::Low, DelaySet::uniform(0.0));
        // EDGEIC6c: an HD44780's line pull-ups, gated the same way.
        if entry.record.kind == kinds::HD44780 {
            for (i, &driver) in digital::pullup_pins(&entry.record).zip(entry.output_drivers[1..].iter()) {
                push_level(out, live, driver, if lcd_datum_pullup(&entry.record, i) { Mode::Low } else { Mode::High }, DelaySet::uniform(0.0));
            }
        }
        return;
    }
    let ic = &entry.record;
    let (v_vcc, v_gnd) = (voltages[ic.vcc.node], voltages[ic.gnd.node]);
    let key = (v_vcc.to_bits(), v_gnd.to_bits());
    if entry.power_key != Some(key) {
        entry.power = digital::power::ic_power(ic, v_vcc, v_gnd);
        entry.power_key = Some(key);
    }
    let mut power = entry.power;
    if !hold.is_free() {
        digital::power::hold_onto(&mut power, ic, v_vcc, v_gnd, hold);
    }
    let Family::Avr(state) = &mut entry.family else { unreachable!("avr_dispatch is called for a board") };
    avr_evaluate(state, ic, &entry.output_drivers, entry.device_index, &power, now, acting_on_edges, voltages, live, out);
}

/// An MCU board's evaluation (W4-AVR P2): brings the board to `now` with
/// the pin levels and ADC volts of this delta's voltages, then asks every
/// pin's output and pull-up driver for the drive state the circuit now sees,
/// and arms the device timer at the board's next stop.
///
/// Classic `_sampleArduinoInputs`: a pin reads HIGH when its ABSOLUTE volts
/// are at least `0.6 * (v(5v) - v(gnd))`; an ADC channel gets its pin's
/// volts clamped to `[0, v(5v) - v(gnd)]` (`setAnalogVolts`), and the Uno's
/// `a6`/`a7` are not bonded out (never set). Classic `stamp`: a powered
/// board drives `out-high`/`out-low` through 50 ohm to `5v`/`gnd`, pulls an
/// `input-pullup` pin to `5v` through 35 kohm, and leaves an input alone;
/// an unpowered one stamps nothing (`ic_driver_branches`' power gate), so
/// its requests are not refreshed while it is off.
///
/// Cold and out of line (W4AVR-6): inlined, it grew `evaluate_impl`, which
/// every logic IC runs, by ~3.4 KB of wasm, and V8 compiled the larger
/// function into more machine instructions on the logic-IC path.
#[cfg(feature = "avr")]
#[allow(clippy::too_many_arguments)]
#[cold]
#[inline(never)]
fn avr_evaluate(state: &mut AvrState, ic: &IcRecord, drivers: &[DriverId], device_index: usize, power: &IcPower, now: f64, acting_on_edges: bool, voltages: &[f64], live: Option<&[Driver]>, out: &mut Vec<DriverRequest>) {
    use crate::mcu::avr::board::BOARD_PINS;
    use crate::mcu::avr::gpio::PinState;
    let vs = power.vs;
    let vth = 0.6 * vs;
    let logic = &ic.logic;
    // FLOATSRC4 item 1: levels and ADC volts against the board's own GND
    // (classic `_visitBoardPins`): a board stacked on a battery, with a
    // resistor in its ground wire or on a supply nothing joins to the
    // reference reads what its pins carry above its GND.
    let v_gnd = power.v_gnd;
    let level = |pin: usize| voltages[logic[pin].node] - v_gnd >= vth;
    // RESETAREF: the ADC channels are I/O pins 14.. (AREF and RESET follow the I/O pins).
    let io = &logic[..kinds::board_io_pins(ic.kind).min(logic.len())];
    let adc = |ch: usize| match io.get(14 + ch) {
        Some(p) => Some((voltages[p.node] - v_gnd).clamp(0.0, vs)),
        None => None,
    };
    // POLL4 (release blocker 39): the board stands at an ADC sample-and-hold
    // instant on a pin whose partition published its last step, not this
    // instant: re-solve it here and serve the sample at the evaluation that
    // follows (its Timer at `now`), with the volts solved at `now`. A pin on
    // a static partition (its voltage moves only at events) asks nothing.
    // AVCC1 (release blocker 61): the reference, AVCC, is the board's own
    // 5 V above its GND at the same instant (a supply on a dynamic partition
    // re-solved there with the pin), whatever the input (the 1.1 V bandgap
    // read against AVCC too).
    if (state.adc_pins != 0 || state.vref_sampled) && state.sampled != now && power.powered {
        if let Some(input) = state.host.adc_input_due(now) {
            let pin = match input {
                crate::mcu::avr::adc::MuxInput::SingleEnded(ch) if state.adc_pins & (1 << ch) != 0 => io.get(14 + ch),
                _ => None,
            };
            if pin.is_some() || state.vref_sampled {
                state.sampled = now;
                if let Some(p) = pin {
                    out.push(DriverRequest::BoardSample { node: p.node as u32 });
                }
                if state.vref_sampled {
                    out.push(DriverRequest::BoardSample { node: ic.vcc.node as u32 });
                    out.push(DriverRequest::BoardSample { node: ic.gnd.node as u32 });
                    if let Some(p) = board_chip_pin(ic, 0) {
                        out.push(DriverRequest::BoardSample { node: p.node as u32 });
                    }
                }
                out.push(DriverRequest::Timer { device: DeviceId(device_index as u32), at: now, tag: state.tag });
                return;
            }
        }
    }
    if !state.parts.is_empty() || !state.buses.is_empty() {
        update_parts(state, now, voltages);
    }
    // EDGEIC6b: the BOD's hysteresis; `powered` is the supply above VBOT-.
    let released = power.powered && digital::power::board_released(vs);
    // AVCC1 (release blocker 61): AVCC ties to the board's 5 V rail (Uno R3
    // and Nano: the `5v` pin, the record's supply), read here as the
    // channels are (`vs`, its volts above GND). RESETAREF (blocker 66): AREF
    // wired is its net's volts above GND (with REFS 00 the ADC converts
    // against it, Atmel-42735B 28.5.2 p.311, Table 28-3 p.317); unwired, its
    // capacitor's charge (`adc.rs`).
    let aref = board_chip_pin(ic, 0).map(|p| (voltages[p.node] - v_gnd).clamp(0.0, vs));
    state.host.set_adc_reference(vs, aref);
    // RESETAREF3 item 3 (blocker 71): RESET read through its own input's
    // typical thresholds with their hysteresis (`reset_thresholds`): a low
    // RESET reads high again only above VIH, a high one low only below VIL;
    // unwired, its pull-up holds it high.
    if let Some(p) = board_chip_pin(ic, 1) {
        let (vil, vih) = crate::digital::levels::reset_thresholds(vs);
        let v = voltages[p.node] - v_gnd;
        state.host.set_external_reset(if state.host.external_reset() { v < vih } else { v < vil });
    }
    state.host.service_bod(now, power.powered, released, level, adc);
    let part_next = if state.buses.is_empty() { None } else { switch_part_loads(state, now, live, out) };
    let chip_next = switch_chip_load(state, drivers, now, live, out);
    // W4AVR-38: the edges shown on a servo's or an LCD's pins since the
    // last evaluation, its buffer handed back for the next.
    let mut heard = std::mem::take(&mut state.host.heard);
    let servo_next = if state.servos.is_empty() { None } else { update_servos(state, &heard, power.powered, acting_on_edges, now, voltages, live, out) };
    if !state.lcds.is_empty() {
        update_lcds(state, &heard, power.powered, acting_on_edges, voltages);
    }
    if !state.mxs.is_empty() {
        update_mxs(state, &heard, power.powered, acting_on_edges, voltages);
    }
    heard.clear();
    state.host.heard = heard;
    // Classic `_checkMcuSupplyOvervoltage` (W4AVR-25): the supply past the
    // ATmega328P's absolute maximum latches `supply_overvoltage`, stamping
    // nothing. Asked at every evaluation while it holds, and once more on
    // the evaluation that sees it back under: the solver keeps an earlier
    // instant's latch, settles one made this instant on the latest
    // voltages, and `resetFailures` clearing it lets the next one in.
    let v_supply = voltages[ic.vcc.node] - voltages[ic.gnd.node];
    let over = v_supply > BOARD_SUPPLY_ABS_MAX;
    if over || state.over {
        out.push(DriverRequest::SupplyOvervoltage { device: DeviceId(device_index as u32), value: v_supply, limit: BOARD_SUPPLY_ABS_MAX });
    }
    state.over = over;
    // POLL1 (release blocker 39): every input the program can read is
    // watched, not only those an interrupt sees: the kernel then evaluates
    // the board at each crossing of its read level (only a Stepped
    // partition's pin is watched; any other moves only at events), so the
    // level a read takes is the one the solved voltage has at its instant.
    let watch = state.host.board.interrupt_inputs() | state.host.board.input_mask();
    if watch != state.watched {
        state.watched = watch;
        out.push(DriverRequest::BoardWatches { device: DeviceId(device_index as u32), pins: watch });
    }
    // POLL3 (release blocker 39): where the board has run without reading
    // its pins, so the solver need not land a crossing there exactly.
    if let Some((from, to, pins)) = state.host.read_free_window() {
        out.push(DriverRequest::BoardQuiet { device: DeviceId(device_index as u32), from, to, pins });
    }
    if !power.powered {
        // W4AVR-40: a servo supplied apart from its unpowered board still
        // reaches its target.
        if servo_next.is_some() && servo_next != state.armed {
            state.tag += 1;
            out.push(DriverRequest::Timer { device: DeviceId(device_index as u32), at: servo_next.unwrap(), tag: state.tag });
        }
        state.armed = servo_next;
        return;
    }
    let delays = DelaySet::uniform(0.0);
    for pin in 0..BOARD_PINS {
        let (drive, pull) = match state.host.shown(pin) {
            PinState::High => (Mode::High, Mode::Hiz),
            PinState::Low => (Mode::Low, Mode::Hiz),
            PinState::InputPullUp => (Mode::Hiz, Mode::High),
            PinState::Input => (Mode::Hiz, Mode::Hiz),
        };
        // A datum pull-up's driver sits on `5v` (`datum_pullup`): its LOW
        // is the 35 kohm from `5v` to the board's `gnd`, which is the datum.
        let pull = if matches!(pull, Mode::High) && datum_pullup(ic, pin) { Mode::Low } else { pull };
        push_level(out, live, drivers[pin], drive, delays);
        push_level(out, live, drivers[BOARD_PINS + pin], pull, delays);
    }
    // RESETAREF: AREF's RREF to GND while powered (Table 32-11 p.374).
    if let Some(at) = state.aref_at {
        push_level(out, live, drivers[at], Mode::Low, delays);
    }
    // RESETAREF: RESET's pull-up from VCC while powered (a datum RESET's
    // registers on `5v` and commits LOW, as `datum_pullup`).
    if let Some(at) = state.reset_at {
        let datum = board_chip_pin(ic, 1).is_some_and(|p| p.node == 0 && ic.gnd.node == 0);
        push_level(out, live, drivers[at], if datum { Mode::Low } else { Mode::High }, delays);
    }
    let next = [state.host.next_time(), servo_next, part_next, chip_next].into_iter().flatten().reduce(f64::min);
    if next.is_some() && next != state.armed {
        state.tag += 1;
        out.push(DriverRequest::Timer { device: DeviceId(device_index as u32), at: next.unwrap(), tag: state.tag });
    }
    state.armed = next;
}

#[cfg(feature = "avr")]
use crate::digital::power::BOARD_SUPPLY_ABS_MAX;

/// Classic `RP2040_PULL_R` (sim-engine.ts): a Pico pad's pull-up or
/// pull-down, ohms (W7-R7 P2).
#[cfg_attr(not(all(feature = "avr", feature = "rp2040")), allow(dead_code))]
const PICO_PULL_R: f64 = 65_000.0;

/// W7-R7 P2: the Pico's dispatch (`avr_dispatch`'s board branch).
#[cfg(all(feature = "avr", feature = "rp2040"))]
#[cold]
#[inline(never)]
fn pico_dispatch(entry: &mut IcEntry, hold: PowerHold, now: f64, voltages: &[f64], live: Option<&[Driver]>, out: &mut Vec<DriverRequest>) {
    let ic = &entry.record;
    let (v_vcc, v_gnd) = (voltages[ic.vcc.node], voltages[ic.gnd.node]);
    let key = (v_vcc.to_bits(), v_gnd.to_bits());
    if entry.power_key != Some(key) {
        entry.power = digital::power::ic_power(ic, v_vcc, v_gnd);
        entry.power_key = Some(key);
    }
    let mut power = entry.power;
    if !hold.is_free() {
        digital::power::hold_onto(&mut power, ic, v_vcc, v_gnd, hold);
    }
    let Family::Pico(state) = &mut entry.family else { unreachable!("pico_dispatch is called for a Pico") };
    pico_evaluate(state, ic, &entry.output_drivers, entry.device_index, power.powered, now, voltages, live, out);
}

/// The Pico's evaluation (W7-R7 P2), classic `_sampleArduinoInputs` and
/// `stamp` (case "raspberry_pi_pico"):
/// - its supply `vcc` is `max(0, v(3v3) - v(gnd))`, or the `vcc` param when
///   that is 0; a GPIO not driving reads HIGH at absolute volts of at least
///   `0.6 * vcc`; a GPIO driving is not given a level (classic skips it);
/// - ADC0-2 (GP26-28) convert `round(clamp(v / vcc, 0, 1) * 4095)` counts
///   (classic `setAnalogVolts`, ADC_VREF taken as the 3V3 rail); ADC3 (GP29,
///   not on the header) is never set and ADC4 keeps its 876-count seed
///   (`PicoBoard::new`);
/// - powered (USB on, `power::powered`), a pad driving HIGH/LOW drives
///   through classic's 50 ohm to `3v3`/`gnd`, a pull-up or pull-down is
///   65 kohm to `3v3`/`gnd`, an input is left alone; unpowered, nothing;
/// - its `3v3` past the RP2040's IOVDD maximum latches `supply_overvoltage`.
#[cfg(all(feature = "avr", feature = "rp2040"))]
#[allow(clippy::too_many_arguments)]
#[cold]
#[inline(never)]
fn pico_evaluate(state: &mut PicoState, ic: &IcRecord, drivers: &[DriverId], device_index: usize, powered: bool, now: f64, voltages: &[f64], live: Option<&[Driver]>, out: &mut Vec<DriverRequest>) {
    use crate::digital::power::PICO_SUPPLY_ABS_MAX;
    use crate::mcu::rp2040::sio::{PIN_HIGH, PIN_INPUT_PULLDOWN, PIN_INPUT_PULLUP, PIN_LOW};
    use kinds::{pico_gpio, PICO_LOGIC_PINS};
    let device = DeviceId(device_index as u32);
    let v_supply = voltages[ic.vcc.node] - voltages[ic.gnd.node];
    let vcc = match v_supply.max(0.0) {
        v if v > 0.0 => v,
        _ => ic.extra[kinds::board_param::VCC],
    };
    let vth = 0.6 * vcc;
    let mut logic_of = [usize::MAX; crate::mcu::rp2040::board::GPIO_PINS];
    for (i, slot) in (0..PICO_LOGIC_PINS.min(ic.logic.len())).map(|i| (i, pico_gpio(i))) {
        logic_of[slot] = i;
    }
    // FLOATSRC4 item 1: against the board's own GND, as the AVR boards.
    let v_gnd = voltages[ic.gnd.node];
    let level = |gpio: usize| match logic_of.get(gpio) {
        Some(&i) if i != usize::MAX => Some(voltages[ic.logic[i].node] - v_gnd >= vth),
        _ => None,
    };
    let adc = |ch: usize| match ch {
        0..=2 if 24 + ch < ic.logic.len() => Some((((voltages[ic.logic[24 + ch].node] - v_gnd) / vcc).clamp(0.0, 1.0) * 4095.0).round()),
        _ => None,
    };
    // PICO2C-I (R-E): RUN read at the FT pads' guaranteed levels with the
    // hysteresis between them (`run_thresholds`): low holds the chip in
    // reset, high again releases it, each at the instant it is read.
    if powered {
        if let Some(p) = pico_run_pin(ic) {
            let (vil, vih) = crate::digital::levels::run_thresholds(vcc);
            let v = voltages[p.node] - v_gnd;
            let held = if state.host.run_held() { v < vih } else { v < vil };
            state.host.hold(now, held);
        }
    }
    state.host.service(now, powered, level, adc);
    let over = v_supply > PICO_SUPPLY_ABS_MAX;
    if over || state.over {
        out.push(DriverRequest::SupplyOvervoltage { device, value: v_supply, limit: PICO_SUPPLY_ABS_MAX });
    }
    state.over = over;
    let irq = state.host.interrupt_inputs();
    let watch = (0..PICO_LOGIC_PINS).filter(|&i| irq & (1 << pico_gpio(i)) != 0).fold(0u32, |m, i| m | 1 << i);
    if watch != state.watched {
        state.watched = watch;
        out.push(DriverRequest::BoardWatches { device, pins: watch });
    }
    if !powered {
        state.armed = None;
        return;
    }
    let delays = DelaySet::uniform(0.0);
    let n = PICO_LOGIC_PINS.min(ic.logic.len());
    for pin in 0..n {
        let (drive, pull) = match state.host.shown(pico_gpio(pin)) {
            PIN_HIGH => (Mode::High, Mode::Hiz),
            PIN_LOW => (Mode::Low, Mode::Hiz),
            PIN_INPUT_PULLUP => (Mode::Hiz, Mode::High),
            PIN_INPUT_PULLDOWN => (Mode::Hiz, Mode::Low),
            _ => (Mode::Hiz, Mode::Hiz),
        };
        // A pull on the datum registers from `3v3` (`datum_pullup`): its
        // pull-up is LOW from there, its pull-down has both ends on the datum.
        let pull = match (pull, datum_pullup(ic, pin)) {
            (Mode::High, true) => Mode::Low,
            (Mode::Low, true) => Mode::Hiz,
            (p, _) => p,
        };
        push_level(out, live, drivers[pin], drive, delays);
        push_level(out, live, drivers[n + pin], pull, delays);
    }
    // PICO2C-I: RUN's pull-up while powered, after the pads' pulls (a datum
    // RUN's registers on `3v3` and commits LOW, as `datum_pullup`).
    if pico_run_pullup(ic).is_some() {
        let datum = ic.logic[kinds::PICO_RUN].node == 0;
        push_level(out, live, drivers[2 * n], if datum { Mode::Low } else { Mode::High }, delays);
    }
    let next = state.host.next_time();
    if next.is_some() && next != state.armed {
        state.tag += 1;
        out.push(DriverRequest::Timer { device, at: next.unwrap(), tag: state.tag });
    }
    state.armed = next;
}

/// Classic dht.ts `updateDigital`, at the board's evaluation (W4AVR-30):
/// each DHT's power from its own window on this delta's voltages (reset on
/// power-up, `poweredFor` from then), and its ambient. Classic runs it at
/// every accepted step; a board comes back to the kernel at least every
/// `HORIZON_CYCLES` (1 ms), so the 1 s power-up gate is late by at most that.
#[cfg(feature = "avr")]
#[cold]
#[inline(never)]
fn update_parts(state: &mut AvrState, now: f64, voltages: &[f64]) {
    use crate::mcu::avr::dht::DhtGiven;
    for link in &state.parts {
        let pins = &state.host.board.cpu.p.parts.pins;
        let Some(slot) = pins.iter().position(|s| s.port == link.port && s.bit == link.bit) else { continue };
        let dht = &pins[slot].dht;
        // Classic `icPowerInfo`'s window on the step's voltages. A loss
        // and return within one instant (a delta's unsettled voltages, as
        // at a reload) is no outage, as the board's own `service` takes it.
        let powered = digital::power::verdict(&link.ic, voltages[link.ic.vcc.node], voltages[link.ic.gnd.node], PowerHold::FREE);
        let (mut reset, mut since, mut off_at) = (false, dht.since, dht.off_at);
        if powered && !dht.powered {
            if off_at != Some(now) {
                reset = true;
                since = now;
            }
            off_at = None;
        } else if !powered && dht.powered {
            off_at = Some(now);
        }
        // A rewound clock starts over, as classic's `Math.min`.
        since = since.min(now);
        let powered_for = if powered { now - since } else { 0.0 };
        let given = DhtGiven { slot: slot as u8, reset, powered, since, off_at, powered_for, humidity: link.humidity, celsius: link.celsius };
        // W4AVR-32: through the host, which logs it for a replay.
        state.host.give_dht(&given);
    }
    // W4AVR-33: classic bmp280.ts `updateDigital`: power back is a power-on
    // reset (but not within the instant it went, as the DHT's), then the
    // ambient. Through the host's replay log, as the DHT's.
    // W4AVR-34: an SSD1306 likewise (classic oled.ts `updateDigital`).
    for (k, link) in state.buses.iter().enumerate() {
        use crate::mcu::avr::{bmp280::Bmp280Given, parts::I2cPart, ssd1306::Ssd1306Given};
        let (was, off_at) = match state.host.board.cpu.p.parts.i2c.get(k) {
            Some(I2cPart::Bmp280(b)) => (b.powered, b.off_at),
            Some(I2cPart::Ssd1306(d)) => (d.powered, d.off_at),
            None => continue,
        };
        let powered = digital::power::verdict(&link.ic, voltages[link.ic.vcc.node], voltages[link.ic.gnd.node], PowerHold::FREE);
        let (mut reset, mut off_at) = (false, off_at);
        if powered && !was {
            reset = off_at != Some(now);
            off_at = None;
        } else if !powered && was {
            off_at = Some(now);
        }
        if link.kind == kinds::SSD1306 {
            state.host.give_ssd1306(&Ssd1306Given { index: k as u8, reset, powered, off_at });
        } else {
            state.host.give_bmp280(&Bmp280Given { index: k as u8, reset, powered, off_at, celsius: link.celsius, pascals: link.pascals });
        }
    }
}

/// W4AVR-34: an SSD1306's lit load (classic oled.ts `loadOhms`: 250 ohm lit,
/// 500 kohm asleep) follows the board's copy of the controller where the
/// board stands, switched when that copy changes (lit, or written to): with
/// two boards on its bus, the one that changed its copy last decides, as
/// classic's one shared panel has the last write. AVRCYC4: lit as of `now`
/// (`BoardHost::ssd1306_lit`), a byte that turns it over switching it at
/// the byte's own instant; returns the next such instant still ahead, a time
/// the board must come back at (as `update_servos`' next arrival).
#[cfg(feature = "avr")]
fn switch_part_loads(state: &mut AvrState, now: f64, live: Option<&[Driver]>, out: &mut Vec<DriverRequest>) -> Option<f64> {
    let mut next: Option<f64> = None;
    for (k, link) in state.buses.iter_mut().enumerate() {
        let Some(driver) = link.lit_driver else { continue };
        let Some((lit, writes, due)) = state.host.ssd1306_lit(k, now) else { continue };
        if let Some(t) = due {
            next = Some(next.map_or(t, |n| n.min(t)));
        }
        if link.shown == Some((lit, writes)) {
            continue;
        }
        link.shown = Some((lit, writes));
        push_level(out, live, driver, if lit { Mode::Low } else { Mode::Hiz }, DelaySet::uniform(0.0));
    }
    next
}

/// SLEEP3: the chip's supply current per sleep mode (`sleep::CHIP_LOADS_A`),
/// one driver each on the board's `5v` (`chip_load_drivers`), LOW while the
/// chip draws it: switched at each sleep's and wake's own instant, as the
/// SSD1306's lit load; returns the next such instant still ahead.
#[cfg(feature = "avr")]
fn switch_chip_load(state: &mut AvrState, drivers: &[DriverId], now: f64, live: Option<&[Driver]>, out: &mut Vec<DriverRequest>) -> Option<f64> {
    use crate::mcu::avr::sleep::CHIP_LOADS_A;
    let (load, next) = state.host.chip_load(now);
    let chip = drivers.get(state.chip_at? ..state.chip_at? + CHIP_LOADS_A.len())?;
    if let Some(load) = load.filter(|&l| l != state.chip) {
        state.chip = load;
        for (k, &d) in chip.iter().enumerate() {
            push_level(out, live, d, if load & (1 << k) != 0 { Mode::Low } else { Mode::Hiz }, DelaySet::uniform(0.0));
        }
    }
    next
}

/// SLEEP3: the conductance of each chip load for an Uno or Nano whose flash
/// holds a SLEEP (`sleep::SLEEP_OPCODE`): `CHIP_LOADS_A[k]` at the record's
/// `vcc`, scaled down when the board's idle current is under the awake
/// chip's (`ICC_ACTIVE_A`). compile/boards.ts takes the same awake share out
/// of the board's idle resistor, so awake the two together are classic's.
#[cfg(feature = "avr")]
fn chip_load_conductances(device: &Device, record: &IcRecord) -> Option<[f64; 10]> {
    let logic_len = record.logic.len();
    use crate::mcu::avr::sleep::{CHIP_LOADS_A, ICC_ACTIVE_A, SLEEP_OPCODE};
    use kinds::board_param::{IDLE_CURRENT, VCC};
    if device.kind != kinds::ARDUINO_UNO && device.kind != kinds::ARDUINO_NANO {
        return None;
    }
    let (vcc, idle) = (device.params[VCC], device.params[IDLE_CURRENT]);
    // RESETAREF: a wired RESET switches the chip load too (held in reset).
    // RESETAREF2: the sketch's words only, not a registered bootloader's in
    // the boot section (compile/boards.ts scans the hex before laying the
    // image in).
    let words = device.blob.get(1 + logic_len..)?;
    let boot = crate::mcu::avr::boot::boot_start_of(device.kind) as usize;
    let sketch = if boot != 0 && words.get(boot..).is_some_and(|b| b.iter().any(|&w| w != 0.0)) { &words[..boot] } else { words };
    if !(idle > 0.0) || !(board_chip_pin(record, 1).is_some() || sketch.iter().any(|&w| w == f64::from(SLEEP_OPCODE))) {
        return None;
    }
    let scale = ICC_ACTIVE_A.min(idle) / ICC_ACTIVE_A;
    Some(CHIP_LOADS_A.map(|a| scale * a / vcc))
}

/// W4AVR-40: classic servoModel's `commitState`, on the board's cold path:
/// each servo's shaft brought to every edge the board showed on its pin
/// (at the edge's own time, at the speed this evaluation's supply gives),
/// the edge decoded, then the shaft brought to `now`. A level the pin holds
/// that no edge gave (a reload, a reset, an output turned input) is taken
/// at `now`, as classic's `finalDrive` reconcile; an undriven pin, or one
/// on an unpowered board, reads SIG against 2 V. The moving load switches
/// when the shaft starts or stops moving powered. Returns the next
/// arrival, a time the board must come back at. MEMLOSS3: only an
/// evaluation acting on edges can stop the servo's logic (a freeze pass's
/// solve is provisional: at a reload, 0 V everywhere).
#[cfg(feature = "avr")]
#[cold]
#[inline(never)]
#[allow(clippy::too_many_arguments)]
fn update_servos(state: &mut AvrState, heard: &[(f64, u8, crate::mcu::avr::gpio::PinState)], board_powered: bool, acting_on_edges: bool, now: f64, voltages: &[f64], live: Option<&[Driver]>, out: &mut Vec<DriverRequest>) -> Option<f64> {
    use crate::mcu::avr::{gpio::PinState, servo::SIG_THRESHOLD_V};
    let mut next: Option<f64> = None;
    for (k, link) in state.servos.iter_mut().enumerate() {
        let shown = state.host.shown(link.pin as usize);
        let Some(slot) = state.host.servos.get_mut(k) else { continue };
        let p = link.params;
        let v = |n: usize| voltages[n];
        let supply = (v(link.ic.vcc.node) - v(link.ic.gnd.node)).max(0.0);
        for &(t, _, ps) in heard.iter().filter(|e| e.1 == link.pin) {
            let level = match ps {
                PinState::High => true,
                PinState::Low => false,
                _ => continue,
            };
            slot.st.advance_in(&p, t, supply, acting_on_edges);
            slot.st.edge(&p, level, t);
        }
        slot.st.advance_in(&p, now, supply, acting_on_edges);
        let last = match shown {
            PinState::High if board_powered => true,
            PinState::Low if board_powered => false,
            _ => v(link.ic.logic[0].node) - v(link.ic.gnd.node) >= SIG_THRESHOLD_V,
        };
        if last != slot.st.last_sig {
            slot.st.edge(&p, last, now);
        }
        slot.st.settle(&p);
        let loaded = slot.st.loaded();
        if link.loaded != Some(loaded) {
            link.loaded = Some(loaded);
            // W4AVR-42: classic `servoLoadResistance` stamps one resistor,
            // the moving one replacing the idle one: the idle load off
            // while the moving one is on.
            if let Some(driver) = link.idle_driver {
                push_level(out, live, driver, if loaded { Mode::Hiz } else { Mode::Low }, DelaySet::uniform(0.0));
            }
            if let Some(driver) = link.move_driver {
                push_level(out, live, driver, if loaded { Mode::Low } else { Mode::Hiz }, DelaySet::uniform(0.0));
            }
        }
        if let Some(t) = slot.st.arrival(&p) {
            next = Some(next.map_or(t, |n: f64| n.min(t)));
        }
    }
    next
}

/// W4AVR-38: classic hd44780Model's `updateDigital`, on the board's cold
/// path. An LCD its power window finds unpowered hears nothing and keeps
/// its state. A powered one replays each edge the board showed on its bus
/// pins, in order (classic's event path); an evaluation that brought it no
/// edge takes the levels instead (classic's sampled fallback): the shown
/// HIGH/LOW of a powered board's pin, else the line's volts against the
/// LCD's VIH. EDGEIC6c: an open line reads HIGH on either path, its pull-up
/// MOS's level (HD44780U ADE-207-272(Z) p.48/51/54; it floated as classic's
/// `_floatingLogicHigh` from EDGEIC5e, and kept its last level before).
#[cfg(feature = "avr")]
#[cold]
#[inline(never)]
fn update_lcds(state: &mut AvrState, heard: &[(f64, u8, crate::mcu::avr::gpio::PinState)], board_powered: bool, acting_on_edges: bool, voltages: &[f64]) {
    use crate::mcu::avr::{gpio::PinState, hd44780::{NO_PIN, RAIL_PIN, ROLES}};
    for (k, link) in state.lcds.iter_mut().enumerate() {
        let power = digital::power::ic_power(&link.ic, voltages[link.ic.vcc.node], voltages[link.ic.gnd.node]);
        link.powered = power.powered;
        // MEMLOSS1: below its forget level (1.5 V, classic 8f120b00) the
        // controller powers up afresh: DDRAM blank, display off, E's last
        // level kept (classic `_forgetState`).
        if !power.powered && acting_on_edges && k < state.host.lcds.len() && digital::power::forgets(kinds::HD44780, voltages[link.ic.vcc.node], voltages[link.ic.gnd.node]) {
            let st = &mut state.host.lcds[k].st;
            *st = crate::mcu::avr::hd44780::Hd44780State { last_e: st.last_e, ..Default::default() };
        }
        if !power.powered || k >= state.host.lcds.len() {
            continue;
        }
        let slot = &mut state.host.lcds[k];
        // EDGEIC6c: an open line is pulled up: HIGH on either path.
        for role in 0..ROLES {
            if slot.pins[role] == NO_PIN && role != crate::mcu::avr::hd44780::E {
                slot.st.apply(role, true);
            }
        }
        let mut any = false;
        for &(_, pin, ps) in heard {
            if let Some(role) = slot.role_of(pin) {
                slot.st.apply(role, ps == PinState::High);
                any = true;
            }
        }
        if any {
            continue;
        }
        let pins = slot.pins;
        let mut levels = [None; ROLES];
        for (role, &pin) in pins.iter().enumerate() {
            let volts = voltages[link.ic.logic[role].node] - power.v_gnd >= power.vih;
            levels[role] = if pin < NO_PIN {
                Some(match state.host.shown(pin as usize) {
                    PinState::High if board_powered => true,
                    PinState::Low if board_powered => false,
                    // W4AVR-42: a pin the board does not drive (INPUT, or
                    // INPUT_PULLUP's pull-up) reads its volts, as classic's
                    // sampled `logicHigh` does: not LOW.
                    _ => volts,
                })
            } else if pin == RAIL_PIN {
                Some(volts)
            } else if link.ic.logic[role].open {
                // EDGEIC6c: its pull-up holds an open line HIGH (it floated
                // as classic's `_floatingLogicHigh` before).
                Some(true)
            } else {
                None
            };
        }
        state.host.lcds[k].st.sample(&levels);
    }
}

/// W4AVR-39: classic max7219Model's `updateDigital`, on the board's cold
/// path, as `update_lcds`: unpowered (its own window) it hears nothing and
/// keeps its registers; powered, it replays each edge the board showed on
/// its lines in order, or takes the levels when an evaluation brought none
/// (the shown HIGH/LOW of a powered board's pin, else the line's volts
/// against its VIH).
#[cfg(feature = "avr")]
#[cold]
#[inline(never)]
fn update_mxs(state: &mut AvrState, heard: &[(f64, u8, crate::mcu::avr::gpio::PinState)], board_powered: bool, acting_on_edges: bool, voltages: &[f64]) {
    use crate::mcu::avr::{gpio::PinState, max7219::ROLES};
    for (k, link) in state.mxs.iter_mut().enumerate() {
        let power = digital::power::ic_power(&link.ic, voltages[link.ic.vcc.node], voltages[link.ic.gnd.node]);
        link.powered = power.powered;
        // MEMLOSS1: below its forget level (2.0 V, classic 8f120b00) every
        // register powers up at 0, the lines' last levels kept (classic
        // `icStateAfterPowerLoss`).
        if !power.powered && acting_on_edges && k < state.host.mxs.len() && digital::power::forgets(kinds::MAX7219, voltages[link.ic.vcc.node], voltages[link.ic.gnd.node]) {
            let st = &mut state.host.mxs[k].st;
            *st = crate::mcu::avr::max7219::Max7219State { last_din: st.last_din, last_clk: st.last_clk, last_cs: st.last_cs, ..Default::default() };
        }
        if !power.powered || k >= state.host.mxs.len() {
            continue;
        }
        let slot = &mut state.host.mxs[k];
        let mut any = false;
        for &(_, pin, ps) in heard {
            if let Some(role) = slot.role_of(pin) {
                slot.st.apply(role, ps == PinState::High);
                any = true;
            }
        }
        if any {
            continue;
        }
        let pins = slot.pins;
        let mut levels = [false; ROLES];
        for (role, &pin) in pins.iter().enumerate() {
            levels[role] = if board_powered { state.host.shown(pin as usize) == PinState::High } else { voltages[link.ic.logic[role].node] - power.v_gnd >= power.vih };
        }
        state.host.mxs[k].st.sample(&levels);
    }
}

/// The board's MAX7219s from the program (W4AVR-39): every
/// `kinds::MAX7219` record whose blob names `board_component`.
#[cfg(feature = "avr")]
fn board_mxs(program: &Program, board_component: usize) -> Vec<MxLink> {
    use crate::mcu::avr::max7219::ROLES;
    program
        .devices
        .iter()
        .enumerate()
        .filter(|(_, d)| d.kind == kinds::MAX7219 && d.blob[1 + ROLES] as usize == board_component + 1)
        .map(|(device, d)| {
            let mut pins = [0u8; ROLES];
            for (r, p) in pins.iter_mut().enumerate() {
                *p = d.blob[2 + ROLES + r] as u8;
            }
            MxLink { ic: digital::IcRecord::from_device(d), pins, device, powered: false }
        })
        .collect()
}

/// The board's HD44780s from the program (W4AVR-38): every
/// `kinds::HD44780` record whose blob names `board_component`.
#[cfg(feature = "avr")]
fn board_lcds(program: &Program, board_component: usize) -> Vec<LcdLink> {
    use crate::mcu::avr::hd44780::ROLES;
    program
        .devices
        .iter()
        .enumerate()
        // EDGEIC6c: the board link follows the pin flags of every logic pin
        // (R/W's too): `blob[pins - 1]`, then a pin per bus role.
        .filter(|(_, d)| d.kind == kinds::HD44780 && d.blob[d.pins.len() - 1] as usize == board_component + 1)
        .map(|(device, d)| {
            let mut pins = [0u8; ROLES];
            for (r, p) in pins.iter_mut().enumerate() {
                *p = d.blob[d.pins.len() + r] as u8;
            }
            LcdLink { ic: digital::IcRecord::from_device(d), pins, device, key: d.pins[0].open_hash, powered: false }
        })
        .collect()
}

/// The board's servos from the program (W4AVR-40): every `kinds::SERVO`
/// record whose blob names `board_component`.
#[cfg(feature = "avr")]
fn board_servos(program: &Program, board_component: usize) -> Vec<ServoLink> {
    use kinds::servo_param::*;
    program
        .devices
        .iter()
        .enumerate()
        .filter(|(_, d)| d.kind == kinds::SERVO && d.blob[2] as usize == board_component + 1)
        .map(|(device, d)| {
            let q = &d.params;
            let params = crate::mcu::avr::servo::ServoParams {
                idle_r: q[IDLE_R],
                moving_r: q[MOVING_R],
                nominal_v: q[NOMINAL_V],
                min_op_v: q[MIN_OP_V],
                min_pulse_ms: q[MIN_PULSE_MS],
                max_pulse_ms: q[MAX_PULSE_MS],
                min_angle: q[MIN_ANGLE],
                max_angle: q[MAX_ANGLE],
                max_speed: q[MAX_SPEED],
                step_s: q[STEP_S],
            };
            ServoLink { ic: digital::IcRecord::from_device(d), pin: d.blob[3] as u8, params, device, idle_driver: None, move_driver: None, loaded: None }
        })
        .collect()
}

/// The board's I2C parts from the program (W4AVR-33 the BMP280s, W4AVR-34
/// the SSD1306s): every such record whose blob names `board_component`
/// (W4AVR-34: among its boards, classic puts it on every one).
#[cfg(feature = "avr")]
fn board_buses(program: &Program, board_component: usize) -> Vec<BusLink> {
    let on = |d: &Device| d.blob[1..].iter().any(|&b| b as usize == board_component + 1);
    program
        .devices
        .iter()
        .enumerate()
        .filter(|(_, d)| (d.kind == kinds::BMP280 || d.kind == kinds::SSD1306) && on(d))
        .map(|(device, d)| {
            let oled = d.kind == kinds::SSD1306;
            BusLink {
                ic: digital::IcRecord::from_device(d),
                kind: d.kind,
                address: d.params[kinds::bmp280_param::ADDRESS] as u8,
                celsius: if oled { 0.0 } else { d.params[kinds::bmp280_param::CELSIUS] },
                pascals: if oled { 0.0 } else { d.params[kinds::bmp280_param::PASCALS] },
                height: if oled { d.params[kinds::ssd1306_param::HEIGHT] as u8 } else { 0 },
                external_vcc: oled && d.params[kinds::ssd1306_param::EXTERNAL_VCC] == 1.0,
                device,
                lit_driver: None,
                shown: None,
            }
        })
        .collect()
}

/// The board's DHTs from the program (W4AVR-30): every `kinds::DHT` record
/// whose blob names `board_component`.
#[cfg(feature = "avr")]
fn board_parts(program: &Program, board_component: usize) -> Vec<PartLink> {
    use kinds::dht_param::*;
    program
        .devices
        .iter()
        .filter(|d| d.kind == kinds::DHT)
        .filter_map(|d| {
            // W4AVR-34: `[board + 1, pin]` per board with a pin on DATA.
            let pair = d.blob[2..].chunks(2).find(|p| p[0] as usize == board_component + 1)?;
            let (port, bit) = crate::mcu::avr::parts::pin_port_bit(pair[1] as usize);
            Some(PartLink { ic: digital::IcRecord::from_device(d), port, bit, variant: d.params[VARIANT] as u8, humidity: d.params[HUMIDITY], celsius: d.params[CELSIUS] })
        })
        .collect()
}

/// Puts the board's DHTs on its pins (classic `setPinTargets`, run at every
/// load): a sensor already on the same pin with the same variant keeps its
/// state (classic keeps it by the part's id across an edit), any other
/// starts new and unpowered.
#[cfg(feature = "avr")]
fn attach_parts(state: &mut AvrState) {
    use crate::mcu::avr::{bmp280::Bmp280, dht::DhtSensor, parts::{I2cPart, PinSlot}, ssd1306::Ssd1306};
    // W4AVR-40: the servos, a shaft on a pin one was already on keeping
    // its state (classic keeps `state.servos` by component id).
    if !state.servos.is_empty() || !state.host.servos.is_empty() {
        use crate::mcu::avr::servo::ServoSlot;
        let mut old = std::mem::take(&mut state.host.servos);
        state.host.servos = state
            .servos
            .iter()
            .map(|l| {
                let kept = old.iter().position(|s| s.pin == l.pin).map(|i| old.swap_remove(i).st);
                ServoSlot { pin: l.pin, params: l.params, st: kept.unwrap_or_default() }
            })
            .collect();
        state.host.heard.clear();
    }
    // W4AVR-38: the LCDs, each keeping its controller (classic keeps
    // `state.lcds` by component id; W4AVR-42: by its key, not its E pin).
    if !state.lcds.is_empty() || !state.host.lcds.is_empty() {
        use crate::mcu::avr::hd44780::LcdSlot;
        let mut old = std::mem::take(&mut state.host.lcds);
        state.host.lcds = state
            .lcds
            .iter()
            .map(|l| {
                let kept = old.iter().position(|s| s.key == l.key).map(|i| old.swap_remove(i).st);
                LcdSlot { pins: l.pins, key: l.key, st: kept.unwrap_or_default() }
            })
            .collect();
        state.host.heard.clear();
    }
    // W4AVR-39: the MAX7219s, one whose CS is on a pin one's CS was
    // already on keeping its registers (classic keeps icState by id).
    if !state.mxs.is_empty() || !state.host.mxs.is_empty() {
        use crate::mcu::avr::max7219::{MxSlot, CS};
        let mut old = std::mem::take(&mut state.host.mxs);
        state.host.mxs = state
            .mxs
            .iter()
            .map(|l| {
                let kept = old.iter().position(|s| s.pins[CS] == l.pins[CS]).map(|i| old.swap_remove(i).st);
                MxSlot { pins: l.pins, st: kept.unwrap_or_default() }
            })
            .collect();
        state.host.heard.clear();
    }
    state.host.heard_mask = state.host.servos.iter().fold(0, |m, s| m | (1 << s.pin)) | state.host.lcds.iter().fold(0, |m, l| m | l.mask()) | state.host.mxs.iter().fold(0, |m, x| m | x.mask());
    let cpu = &mut state.host.board.cpu;
    // W4AVR-33: the bus (classic `setI2cBus`): a BMP280 at an address one
    // was already at keeps its state (classic keeps it by the part's id),
    // the k-th at an address taking the old k-th there; any other starts
    // new and unpowered.
    if !(state.buses.is_empty() && cpu.p.parts.i2c.is_empty()) {
        let mut old: Vec<Option<I2cPart>> = std::mem::take(&mut cpu.p.parts.i2c).into_iter().map(Some).collect();
        cpu.p.parts.i2c = state
            .buses
            .iter()
            .map(|l| {
                // W4AVR-34: an SSD1306 of another height or supply wiring is
                // another module (classic sim-engine.ts builds it anew).
                let kept = old
                    .iter_mut()
                    .find(|o| match o {
                        Some(I2cPart::Bmp280(b)) => l.kind == kinds::BMP280 && b.address == l.address,
                        Some(I2cPart::Ssd1306(d)) => l.kind == kinds::SSD1306 && d.address == l.address && d.height == l.height as usize && d.external_vcc == l.external_vcc,
                        None => false,
                    })
                    .and_then(Option::take);
                kept.unwrap_or_else(|| {
                    if l.kind == kinds::SSD1306 {
                        let mut d = Ssd1306::new(l.address, l.height as usize);
                        d.external_vcc = l.external_vcc;
                        I2cPart::Ssd1306(d)
                    } else {
                        I2cPart::Bmp280(Bmp280::new(l.address))
                    }
                })
            })
            .collect();
    }
    if state.parts.is_empty() && cpu.p.parts.pins.is_empty() {
        return;
    }
    let slots = state
        .parts
        .iter()
        .map(|l| {
            let kept = cpu.p.parts.pins.iter().find(|s| s.port == l.port && s.bit == l.bit && s.dht.variant == l.variant).map(|s| s.dht.clone());
            PinSlot { port: l.port, bit: l.bit, dht: kept.unwrap_or_else(|| DhtSensor::new(l.variant)) }
        })
        .collect();
    cpu.set_pin_targets(slots);
}

/// A board's family state from its record: the flash words after the pin
/// flags, the board powered from `start`, its clock started the ATmega328P's
/// start-up from reset later (`AVR_START_UP_CYCLES`, EDGEIC5), or at `start`
/// itself under the `AVR_RUNNING` test seed (option key 8, AVRLEAD).
#[cfg(feature = "avr")]
fn board_family(program: &Program, device: &Device, logic_len: usize, start: f64) -> Family {
    #[cfg(feature = "rp2040")]
    if device.kind == kinds::RASPBERRY_PI_PICO {
        return pico_family(device, logic_len, start);
    }
    let words: Vec<u16> = device.blob[1 + logic_len..].iter().map(|&w| w as u16).collect();
    // SLEEP2 / RESETAREF2: the reset vector from the flash (mcu/avr/boot.rs
    // `reset_vector_of`): the registered bootloader's boot reset address, or 0.
    let boot = crate::mcu::avr::boot::reset_vector_of(device.kind, &words);
    let host = if program.options.avr_running { crate::mcu::avr::host::BoardHost::new(words, start).with_boot(boot, false) } else { crate::mcu::avr::host::BoardHost::booting(words, start).with_boot(boot, true) };
    let mut state = AvrState { host, armed: None, tag: 0, watched: 0, over: false, adc_pins: 0, sampled: f64::NAN, vref_sampled: false, parts: board_parts(program, device.component_index), buses: board_buses(program, device.component_index), servos: board_servos(program, device.component_index), lcds: board_lcds(program, device.component_index), mxs: board_mxs(program, device.component_index), chip_at: None, chip: u16::MAX, aref_at: None, reset_at: None };
    attach_parts(&mut state);
    Family::Avr(Box::new(state))
}

/// W7-R7 P2: a Pico from its record's blob
/// `[slotBase, pinFlags x L, n, bootrom x n, m, flash x m, script...]`
/// (W7-R7d: the script classic's `runScript` feeds, at the record's step).
#[cfg(all(feature = "avr", feature = "rp2040"))]
fn pico_family(device: &Device, logic_len: usize, start: f64) -> Family {
    let words = |b: &[f64]| b.iter().map(|&w| w as u32).collect::<Vec<u32>>();
    let (bootrom, flash, script) = kinds::pico_blob_parts(&device.blob, logic_len);
    let mut board = crate::mcu::rp2040::board::PicoBoard::from_images(&words(bootrom), &words(flash));
    if !script.is_empty() {
        let source: Vec<u8> = script.iter().map(|&b| b as u8).collect();
        board.set_script(&source, device.params[kinds::pico_param::STEP_S] * 1e9);
    }
    let host = crate::mcu::rp2040::host::PicoHost::new(board, start);
    Family::Pico(Box::new(PicoState { host, armed: None, tag: 0, watched: 0, over: false }))
}

/// A board part's behavioural supply load: classic dht.ts `SUPPLY_OHMS`,
/// bmp280.ts `MODULE_OHMS` (W4AVR-33).
/// W4AVR-40: a servo's, its idle resistor (classic `idleR`, always stamped).
/// W4AVR-38: an HD44780's, classic's 200 ohm (gated by its power window).
/// W4AVR-39: a MAX7219's, classic's 150 ohm (gated the same way).
fn part_supply_ohms(kind: u32, params: &[f64]) -> f64 {
    match kind {
        kinds::BMP280 => 15_000.0,
        kinds::SSD1306 => SSD1306_ASLEEP_OHMS,
        kinds::SERVO => params[kinds::servo_param::IDLE_R],
        // W4AVR-38: classic hd44780Model's 200 ohm while powered.
        kinds::HD44780 => 200.0,
        // W4AVR-39: classic max7219Model's 150 ohm while powered.
        kinds::MAX7219 => 150.0,
        _ => 10_000.0,
    }
}

/// Classic devices/oled.ts `LIT_OHMS` and `ASLEEP_OHMS` (W4AVR-34).
const SSD1306_LIT_OHMS: f64 = 250.0;
const SSD1306_ASLEEP_OHMS: f64 = 500_000.0;

/// W4AVR-43: the board pins whose node moves only at a kernel event that
/// evaluates the board (`PartitionSolver::board_event_node`), whose reads
/// the board batches while every input is one of them.
/// POLL1 (release blocker 39): and the pins on a Stepped partition
/// (`PartitionSolver::board_watchable_node`). The board watches every input
/// it has (`avr_evaluate`), so the kernel evaluates it at each crossing of
/// such a pin's read level, where the level is given at its instant
/// (`BoardHost::take_inputs`, which rewinds a board that read past it): a
/// polled read sees the level the solved voltage has at the read's instant
/// without a stop, or a solve, at each read.
#[cfg(feature = "avr")]
fn set_board_event_pins(family: &mut Family, record: &IcRecord, event_node: impl Fn(usize) -> bool, watchable_node: impl Fn(usize) -> bool, sampled_node: impl Fn(usize) -> bool) {
    let Family::Avr(state) = family else { return };
    // POLL4: the ADC channels (A0-A7, logic pins 14-21) a sample must re-solve.
    let io = &record.logic[..kinds::board_io_pins(record.kind).min(record.logic.len())];
    state.adc_pins = (0..8usize).filter(|&ch| io.get(14 + ch).is_some_and(|p| sampled_node(p.node))).fold(0u8, |m, ch| m | 1 << ch);
    // AVCC1: and the supply AVCC is read from.
    state.vref_sampled = sampled_node(record.vcc.node) || sampled_node(record.gnd.node) || board_chip_pin(record, 0).is_some_and(|p| sampled_node(p.node));
    // W4AVR-45: a pin reads HIGH at 0.6 of the board's own supply
    // (`avr_evaluate`), so a supply that moves between events moves every
    // pin's level with it, a fixed one's too: such a board stops at each read.
    let supply = event_node(record.vcc.node) && event_node(record.gnd.node);
    let pins = if supply { (0..crate::mcu::avr::board::BOARD_PINS.min(record.logic.len())).filter(|&pin| event_node(record.logic[pin].node) || watchable_node(record.logic[pin].node)).fold(0u32, |m, pin| m | 1 << pin) } else { 0 };
    #[cfg(test)]
    let pins = {
        TEST_LAST_MASK.with(|m| m.set(pins));
        if TEST_STOP_PER_READ.with(|s| s.get()) {
            0
        } else {
            pins
        }
    };
    state.host.set_event_pins(pins);
}

// W4AVR-45 (tests): `TEST_STOP_PER_READ` makes every board registered on
// this thread stop at each read (mask 0), the path a batched run must match;
// `TEST_LAST_MASK` is the mask the last registration worked out.
#[cfg(all(test, feature = "avr"))]
thread_local! {
    pub(crate) static TEST_STOP_PER_READ: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
    pub(crate) static TEST_LAST_MASK: std::cell::Cell<u32> = const { std::cell::Cell::new(0) };
}

#[cfg(not(feature = "avr"))]
fn set_board_event_pins(_: &mut Family, _: &IcRecord, _: impl Fn(usize) -> bool, _: impl Fn(usize) -> bool, _: impl Fn(usize) -> bool) {}

#[cfg(feature = "avr")]
fn part_family() -> Family {
    Family::Part
}

#[cfg(not(feature = "avr"))]
fn part_family() -> Family {
    unreachable!("no board part kind has a shape without the avr feature")
}

#[cfg(not(feature = "avr"))]
fn board_family(_: &Program, _: &Device, _: usize, _: f64) -> Family {
    unreachable!("no MCU board kind has a shape without the avr feature")
}

/// Appends a `Level` request for `driver`, unless `live` (the kernel's driver
/// table) shows the driver would ignore it (`Driver::request_is_noop`).
/// Whether MCU board pin `pin`'s pull-up sits on the datum with the board's
/// `gnd` there too (W4AVR-22/23). Classic stamps an `input-pullup` pin's 35
/// kohm to `5v` whatever the pin's node, but `solve::ic_driver_branches`
/// stamps nothing for a driver on node 0, and a test there cost the SAP-1's
/// hot path. So this pull-up's driver registers on the board's `5v` node
/// instead, and commits LOW (to `ic.gnd.node`, the datum) where it would
/// commit HIGH: the same resistor, `5v` to the datum, seen from its other
/// end, with nothing on the common driver path. A pin on the datum with the
/// board's `gnd` elsewhere has no such end and stamps nothing, as before
/// W4AVR-22.
/// RESETAREF (blockers 66, 71): an Uno's or Nano's chip pin `k` (0 AREF,
/// 1 RESET) when its record carries it (`kinds::BOARD_CHIP_PINS`) and it is
/// wired (an open one stands on GND's node and stamps nothing).
#[cfg(feature = "avr")]
fn board_chip_pin(ic: &IcRecord, k: usize) -> Option<&crate::digital::IcPin> {
    if !matches!(ic.kind, kinds::ARDUINO_UNO | kinds::ARDUINO_NANO) {
        return None;
    }
    let io = kinds::board_io_pins(ic.kind);
    (ic.logic.len() == io + kinds::BOARD_CHIP_PINS).then(|| &ic.logic[io + k]).filter(|p| !p.open)
}

/// PICO2C-I (R-E): a Pico's RUN when its record carries it
/// (`kinds::PICO_RUN`) and it is wired (an open one stands on GND's node).
#[cfg(all(feature = "avr", feature = "rp2040"))]
fn pico_run_pin(ic: &IcRecord) -> Option<&crate::digital::IcPin> {
    (ic.kind == kinds::RASPBERRY_PI_PICO && ic.logic.len() == kinds::PICO_RUN + 1).then(|| &ic.logic[kinds::PICO_RUN]).filter(|p| !p.open)
}

/// PICO2C-I: the node RUN's pull-up registers on: RUN's own, or `3v3` for a
/// RUN on the datum with the board's `gnd` there too (`datum_pullup`'s
/// rule); none for RUN on `3v3` itself or on the datum with `gnd` elsewhere.
#[cfg(all(feature = "avr", feature = "rp2040"))]
fn pico_run_pullup(ic: &IcRecord) -> Option<usize> {
    let p = pico_run_pin(ic)?;
    (p.node != ic.vcc.node && (p.node != 0 || (ic.gnd.node == 0 && ic.vcc.node != 0))).then(|| if p.node == 0 { ic.vcc.node } else { p.node })
}

/// PICO2C-I: RUN's pull-up, "Pull-Up" its reset state (RP2040 datasheet
/// Table 640 p.590), RPU 50-80 kohm (Table 646 p.592, no typical given):
/// the middle, as a pad's pull (`PICO_PULL_R`).
#[cfg(all(feature = "avr", feature = "rp2040"))]
const PICO_RUN_PULLUP_OHMS: f64 = 65e3;

/// PICO2C-J: RUN's pull-up driver, out of `register`'s body. Inline there
/// (c8926f60) it grew the frame of the call that creates the first
/// `HashMap`, and on wasm32-unknown-unknown std seeds every `RandomState`
/// from that stack address (no entropy source): every map's hashing moved,
/// so node_owner's probe lengths and walk order did, and adc-pot's counted
/// work rose 0.6 % with identical results and call counts.
#[cfg(all(feature = "avr", feature = "rp2040"))]
#[inline(never)]
fn add_pico_run_pullup<S: PartitionSolver, E: DeviceEvaluator>(kernel: &mut Kernel<S, E>, record: &IcRecord, node: usize, device_index: usize) -> DriverId {
    let partition = kernel.solver().partition_of_node(node).or_else(|| kernel.solver().partition_of_node(record.vcc.node));
    let mut driver = Driver::new_ic_output(node, record.vcc.node, record.gnd.node, device_index, false);
    driver.stage = DriverStage::Pullup;
    driver.conductance = 1.0 / PICO_RUN_PULLUP_OHMS;
    kernel.add_driver(driver, partition)
}

/// RESETAREF: AREF's reference input resistance, RREF 50 kohm typical
/// (Atmel-42735B Table 32-11 p.374; the 7810D-AVR-01/15 datasheet's Table
/// 28-8 gives 22.4 / 32 / 41.6 kohm). The ADC's reference ladder from AREF
/// to GND (28.5.2: "the external AREF pin is directly connected to the ADC").
#[cfg(feature = "avr")]
const AREF_RREF_OHMS: f64 = 50e3;

/// RESETAREF: RESET's pull-up as a resistor to VCC: 5 V over 108 uA, the
/// middle of Figure 34-20's 104-112 uA at VRESET = 0 V, VCC = 5 V (p.414,
/// read off in SLEEP4 NOTES): 46.3 kohm, inside the DC table's RRST 30-60
/// kohm (Table 32-2 p.366, "Reset Pull-up Resistor").
#[cfg(feature = "avr")]
const RESET_PULLUP_OHMS: f64 = 5.0 / 108e-6;

fn datum_pullup(ic: &IcRecord, pin: usize) -> bool {
    ic.logic[pin].node == 0 && ic.gnd.node == 0 && ic.vcc.node != 0
}

/// EDGEIC6d: whether an HD44780 line sits on the datum, wherever its VSS is:
/// classic stamps the pull-up from `vdd` to the datum whatever the supply's
/// own pins (a [`datum_pullup`] with the `gnd` condition dropped). The driver
/// registers on `vdd` with its LOW end (`lo_node`) on the datum.
fn lcd_datum_pullup(ic: &IcRecord, pin: usize) -> bool {
    ic.logic[pin].node == 0 && ic.vcc.node != 0
}

fn push_level(out: &mut Vec<DriverRequest>, live: Option<&[Driver]>, driver: DriverId, level: Mode, delays: DelaySet) {
    if live.is_some_and(|live| live[driver.0 as usize].request_is_noop(level)) {
        return;
    }
    out.push(DriverRequest::Level { driver, level, delays });
}

/// Writes `value` into a family slot, reporting whether its bits changed
/// (a NaN over a NaN of the same payload is no change).
fn set_slot(slot: &mut f64, value: f64) -> bool {
    let changed = slot.to_bits() != value.to_bits();
    *slot = value;
    changed
}

/// Stores an evaluation's slot readout into `family_slots` (a slot the
/// evaluation left out reads as NaN), reporting whether any changed.
fn store_slots(family_slots: &mut [f64], readout: &[f64]) -> bool {
    let mut changed = false;
    for (i, v) in family_slots.iter_mut().enumerate() {
        changed |= set_slot(v, readout.get(i).copied().unwrap_or(f64::NAN));
    }
    changed
}

/// A memory device's blob tail, decoded: an EEPROM's ROM image
/// (core/README.md, "ROM image") or a 74ls189's preload nibbles
/// ("RAM preload"), which the record carries whole or not at all. Empty
/// for a 189 with no preload.
fn rom_words(device: &Device, kind: u32, logic_len: usize) -> Vec<u32> {
    let words_from = 1 + logic_len;
    let words_count = if kind == kinds::IC_74LS189 { device.blob.len().saturating_sub(words_from).min(kinds::ram_preload_words(kind)) } else { kinds::eeprom_words(kind) };
    device.blob[words_from..words_from + words_count].iter().map(|&w| w as u32).collect()
}

/// IC `entry`'s power verdict at `voltages` under `holds` (W1c points 1
/// and 1a).
#[inline]
fn entry_verdict(entry: &IcEntry, voltages: &[f64], holds: &[PowerHold]) -> bool {
    let ic = &entry.record;
    digital::power::verdict(ic, voltages[ic.vcc.node], voltages[ic.gnd.node], digital::power::hold_of(holds, entry.device_index))
}

impl DeviceEvaluator for IcEvaluator {
    /// Contract point 4 ("An unpowered IC reads nothing") and point 7
    /// (evaluate the truth table, map the result onto driver requests) for
    /// the combinational family; W1d sequential point 3 / memories points
    /// 3-4 for the other two. Every branch below is a direct call into
    /// `digital::power`/`digital::levels` plus, per family,
    /// `digital::combinational`+`digital::delay` or
    /// `digital::sequential`/`digital::memory` — no digital logic lives in
    /// this function itself.
    fn evaluate(&mut self, reader: DeviceId, now: f64, acting_on_edges: bool, voltages: &[f64]) -> Vec<DriverRequest> {
        self.evaluate_held(reader, now, acting_on_edges, voltages, &[])
    }

    /// [`Self::evaluate`] under the solver's hold table (load settling).
    fn evaluate_held(&mut self, reader: DeviceId, now: f64, acting_on_edges: bool, voltages: &[f64], holds: &[PowerHold]) -> Vec<DriverRequest> {
        let mut out = Vec::new();
        self.evaluate_impl(reader, now, acting_on_edges, voltages, holds, None, &mut out);
        out
    }

    /// The body of [`Self::evaluate`], appending to the kernel's reusable
    /// request buffer and leaving out the requests `drivers` (the kernel's
    /// driver table) would ignore. Everything it needs per call (the pin
    /// reads, the previous reads' storage, the truth-table and family
    /// results) is reused rather than allocated: this runs tens of thousands
    /// of times per simulated second.
    fn evaluate_into(&mut self, reader: DeviceId, now: f64, acting_on_edges: bool, voltages: &[f64], holds: &[PowerHold], drivers: &[Driver], out: &mut Vec<DriverRequest>) -> bool {
        self.evaluate_impl(reader, now, acting_on_edges, voltages, holds, Some(drivers), out);
        self.latch_loop
    }

    fn fall_ahead(&mut self, device: DeviceId, now: f64, voltages: &[f64], seen: Seen<'_>, drivers: &[Driver], out: &mut Vec<DriverRequest>) {
        let Some(at) = self.position(device.0 as usize) else { return };
        if self.journaling {
            self.save(at);
        }
        let entry = &mut self.ics[at];
        let ic = &entry.record;
        let Family::Ne555(state) = &mut entry.family else { return };
        if drivers[entry.output_drivers[0].0 as usize].committed() != Some(Mode::Low) {
            state.wait = None;
            return;
        }
        let nodes = digital::ne555::depth_nodes(ic);
        let told = match seen {
            Seen::Ahead(volts) => state.told(now, volts.map(|v| digital::ne555::trigger_depth(ic, v))),
            Seen::Stepped { steps, come, held, turned } => state.read(ic, now, nodes.map(|n| voltages[n]), (steps, come, held, turned)),
        };
        // LOW takes back what they were told before.
        let ask = |level, delays| entry.output_drivers[..2].iter().map(move |&driver| DriverRequest::Level { driver, level, delays });
        if let Told::In(_) | Told::ReadAt(_) = told {
            out.extend(ask(Mode::Low, DelaySet::uniform(0.0)));
        }
        match told {
            Told::Same => {}
            Told::In(left) => out.extend(ask(Mode::High, digital::ne555::delays(left))),
            Told::ReadAt(at) => out.push(DriverRequest::Timer { device, at, tag: 0 }),
            Told::Sample => {
                if let Seen::Stepped { come, .. } = seen {
                    out.extend(nodes.into_iter().zip(come).filter(|(_, come)| come.is_some_and(|t| t < now)).map(|(node, _)| DriverRequest::BoardSample { node: node as u32 }));
                }
                out.push(DriverRequest::Timer { device, at: now, tag: 0 });
            }
        }
    }

    fn on_the_way(&self, out: &mut Vec<DriverRequest>) {
        for &at in &self.ne555s {
            let entry = &self.ics[at as usize];
            if matches!(&entry.family, Family::Ne555(state) if state.wait.is_some()) {
                out.push(DriverRequest::Ahead { device: DeviceId(entry.device_index as u32), nodes: digital::ne555::depth_nodes(&entry.record).map(|n| n as u32) });
            }
        }
    }

    /// Every piece of per-device mutable state `evaluate` (or `seed_memory`)
    /// may have written this instant — the family state, `last_reads` and
    /// `family_slots`, one tuple per registered IC in `self.ics` order
    /// (core/README.md's "A failed advance": rolled back along with
    /// everything else the attempt touched). `evaluations` is deliberately
    /// NOT here — see its own doc comment. The kernel no longer calls this
    /// per instant (it uses [`Self::begin_instant`]'s journal, which saves
    /// only the ICs an instant wrote); it stays as the whole-state form of
    /// the same rollback.
    fn snapshot(&self) -> Box<dyn std::any::Any> {
        Box::new(self.ics.iter().map(|e| (e.family.clone(), e.last_reads.clone(), e.family_slots.clone(), e.takes_levels)).collect::<Vec<(Family, Option<Vec<bool>>, Vec<f64>, bool)>>())
    }

    fn restore(&mut self, snapshot: Box<dyn std::any::Any>) {
        let states = *snapshot
            .downcast::<Vec<(Family, Option<Vec<bool>>, Vec<f64>, bool)>>()
            .expect("IcEvaluator::restore: snapshot was not produced by IcEvaluator::snapshot");
        debug_assert_eq!(states.len(), self.ics.len(), "one state tuple per registered IC");
        for (entry, (family, last_reads, family_slots, takes_levels)) in self.ics.iter_mut().zip(states) {
            entry.family = family;
            entry.last_reads = last_reads;
            entry.family_slots = family_slots;
            entry.takes_levels = takes_levels;
            // W4AVR-16 (0a): the solver's board watches are not in this
            // snapshot, so the board sends its set again at its next
            // evaluation (no set is all ones: a board has 20 pins).
            #[cfg(feature = "avr")]
            if let Family::Avr(state) = &mut entry.family {
                state.watched = u32::MAX;
            }
            #[cfg(all(feature = "avr", feature = "rp2040"))]
            if let Family::Pico(state) = &mut entry.family {
                state.watched = u32::MAX;
            }
        }
        // Whatever the snapshot held may differ from what was last published.
        for at in 0..self.ics.len() {
            self.mark_dirty(at);
        }
    }

    /// Opens the journal: from here every write to an IC saves that IC's
    /// pre-image first (once), so a completed instant, the common case,
    /// costs a copy of what it touched rather than of every IC.
    fn begin_instant(&mut self) -> Box<dyn std::any::Any> {
        assert!(!self.journaling && self.journal.is_empty(), "rollback windows do not nest");
        self.journaling = true;
        self.ctl_drives.clear();
        Box::new(())
    }

    fn end_instant(&mut self, _checkpoint: Box<dyn std::any::Any>) {
        self.end_window();
    }

    /// Puts every journaled IC back to its pre-image. The ICs the instant
    /// never wrote are untouched, which is what makes this equal to
    /// restoring a whole-state snapshot.
    fn rollback_instant(&mut self, _checkpoint: Box<dyn std::any::Any>) {
        for &at in &self.journal {
            let entry = &mut self.ics[at as usize];
            std::mem::swap(&mut entry.last_reads, &mut entry.saved.last_reads);
            entry.takes_levels = entry.saved.takes_levels;
            if entry.saves_state {
                std::mem::swap(&mut entry.family, &mut entry.saved.family);
                std::mem::swap(&mut entry.family_slots, &mut entry.saved.family_slots);
            }
            entry.journaled = false;
        }
        self.journal.clear();
        self.journaling = false;
        self.latch_flips.clear();
        self.ctl_drives.clear();
        self.latch_loop = false;
    }

    fn zero_delay_loop(&self) -> bool {
        self.latch_loop
    }

    fn new_latch_baseline(&mut self) {
        self.latch_flips.clear();
        self.ctl_drives.clear();
    }

    /// W6A2e: a 555 (its flip-flop) or a part with Schmitt inputs (their
    /// hysteresis) keeps state of its own; a plain gate does not.
    fn holds_latch(&self, reader: DeviceId) -> bool {
        self.position(reader.0 as usize).is_some_and(|at| matches!(self.ics[at].family, Family::Ne555(_)) || self.ics[at].record.schmitt.is_some())
    }

    /// Contract point 10 ("Readouts") for the combinational family: a
    /// digital slot holds the pin's committed level while driven (1.0 HIGH,
    /// 0.0 LOW — an `OPEN_COLLECTOR` pin released HIGH reads exactly like a
    /// push-pull HIGH here, since its `Driver::committed()` is `Some(High)`
    /// regardless of whether the solver's own stamp then releases it or
    /// drives it — point 8's electrical distinction, not a readout one) and
    /// `NaN` while the IC is unpowered or the driver is uncommitted/reset
    /// (`None`) or mid-HIZ (`Some(Hiz)`, unreachable in practice —
    /// `digital::delay::driver_requests` never requests it — but handled
    /// rather than assumed impossible).
    ///
    /// W1d sequential point 8 / memories point 6 for the other two
    /// families: a slot holds the evaluator's OWN view from its latest
    /// evaluation (`family_slots`, already NaN while unpowered — see
    /// `Self::evaluate`'s own doc comment), not a driver's committed level
    /// at all — `powered` is still re-checked here too, defensively, for
    /// parity with the combinational branch's identical belt-and-suspenders
    /// read of live power state rather than trusting a value computed
    /// earlier in the same instant.
    ///
    /// Only what changed is returned: the first call hands the kernel every
    /// slot, every later one just the slots whose bits differ from what this
    /// method last returned for them. The engine that drains these writes
    /// (`Engine::apply_digital_writes`) starts from an all-NaN slot array
    /// that only these writes ever change, so a slot re-written to the value
    /// (or NaN payload) it already holds is a no-op there, for the slot array
    /// and for the trace alike; leaving those out saves building, queueing
    /// and replaying every IC's every slot at every completed instant.
    fn on_settled(&mut self, now: f64, drivers: &[Driver], solver: &dyn PartitionSolver) -> Vec<(usize, f64)> {
        let mut out = Vec::new();
        self.on_settled_into(now, drivers, solver, solver.power_holds(), &mut out);
        out
    }

    /// [`Self::on_settled`]'s body, appending to the kernel's reusable buffer.
    ///
    /// A slot's value is a function of three things: for a combinational IC
    /// its drivers' committed levels and its power, for the others their
    /// `family_slots` and their power. So only an IC one of those touched
    /// since the last call needs looking at, which is what keeps this
    /// proportional to what changed and not to the number of ICs: `dirty`
    /// collects the ICs whose driver committed or reset
    /// ([`DeviceEvaluator::driver_changed`]) and the family ICs that were
    /// evaluated, and the supply scan below adds the ICs whose power verdict
    /// flipped. The writes come out in IC order, as a scan over every IC
    /// produced them. Under `cfg(test)` every call also runs the scan over
    /// every IC and asserts the two agree, so a missed mark fails whichever
    /// test hits it.
    fn on_settled_into(&mut self, _now: f64, drivers: &[Driver], solver: &dyn PartitionSolver, holds: &[PowerHold], out: &mut Vec<(usize, f64)>) {
        let voltages = solver.voltages();
        if !self.published_once {
            self.published_once = true;
            for supply in &mut self.supplies {
                supply.bits = voltages[supply.node].to_bits();
            }
            self.seen_holds.clear();
            self.seen_holds.extend_from_slice(holds);
            self.dirty.clear();
            for entry in &mut self.ics {
                entry.dirty = false;
                entry.powered = entry_verdict(entry, voltages, holds);
                entry.publish(drivers, true, out);
            }
            return;
        }

        #[cfg(test)]
        let (first_write, expected) = (out.len(), self.full_scan(drivers, voltages, holds));

        // A hold changes the verdict with no supply moving (W1c point 1a):
        // the ICs whose hold changed since the last call are re-checked. Both
        // tables are empty whenever nothing is or was held.
        if holds != self.seen_holds.as_slice() {
            for (at, entry) in self.ics.iter_mut().enumerate() {
                let d = entry.device_index;
                if digital::power::hold_of(holds, d) == digital::power::hold_of(&self.seen_holds, d) {
                    continue;
                }
                let powered = entry_verdict(entry, voltages, holds);
                if powered != entry.powered {
                    entry.powered = powered;
                    if !entry.dirty {
                        entry.dirty = true;
                        self.dirty.push(at as u32);
                    }
                }
            }
            self.seen_holds.clear();
            self.seen_holds.extend_from_slice(holds);
        }

        // The power verdict only depends on the two supply voltages, so an IC
        // is re-checked only when one of its supply nodes moved, and joins
        // `dirty` only when the verdict itself flipped.
        for supply in &mut self.supplies {
            let bits = voltages[supply.node].to_bits();
            if bits == supply.bits {
                continue;
            }
            supply.bits = bits;
            for &at in &supply.ics {
                let entry = &mut self.ics[at as usize];
                let powered = entry_verdict(entry, voltages, holds);
                if powered != entry.powered {
                    entry.powered = powered;
                    if !entry.dirty {
                        entry.dirty = true;
                        self.dirty.push(at);
                    }
                }
            }
        }

        if !self.dirty.is_empty() {
            self.dirty.sort_unstable();
            for &at in &self.dirty {
                let entry = &mut self.ics[at as usize];
                entry.dirty = false;
                entry.publish(drivers, false, out);
                #[cfg(test)]
                {
                    self.visited += 1;
                }
            }
            self.dirty.clear();
        }

        #[cfg(test)]
        {
            let bits = |writes: &[(usize, f64)]| writes.iter().map(|&(slot, v)| (slot, v.to_bits())).collect::<Vec<_>>();
            assert_eq!(bits(&out[first_write..]), bits(&expected), "on_settled's incremental writes differ from a scan over every IC: a change was not marked");
        }
    }

    /// A driver's committed level moved: the IC that owns it has a slot to
    /// re-derive (`on_settled_into`). A driver no IC owns is ignored.
    fn driver_changed(&mut self, driver: DriverId) {
        let owner = self.driver_owner.get(driver.0 as usize).copied().unwrap_or(u32::MAX);
        if owner != u32::MAX {
            self.mark_dirty(owner as usize);
        }
        // Another device's change between a 555's two flips is a cause of
        // its own (NE555 point 11); the 555's OUT and DIS are not.
        for flip in self.latch_flips.iter_mut().filter(|f| f.0 != owner) {
            flip.1 = true;
        }
    }

    fn ic_evaluations(&self) -> f64 {
        self.evaluations as f64
    }

    /// `bo_engine_seed_memory`: routes to `digital::memory::seed` for a
    /// registered 74ls189, declines every other kind (a wrong device index
    /// is `Err` too — `Engine::seed_memory` already checks the index is in
    /// range before this is ever called, so a miss here only means the
    /// device at that index is not one `register` gave a `Family::Memory`
    /// state at all, which cannot happen for a valid 74ls189 but is handled
    /// rather than assumed).
    fn seed_memory(&mut self, device: usize, words: &[f64]) -> Result<(), String> {
        let at = match self.position(device) {
            Some(at) => at,
            None => return Err(format!("seed_memory: no IC registered for device {device}")),
        };
        if self.journaling {
            self.save(at);
        }
        let entry = &mut self.ics[at];
        if entry.record.kind != kinds::IC_74LS189 {
            return Err("seed_memory: not a memory".to_string());
        }
        let record = entry.record.clone();
        match &mut entry.family {
            Family::Memory(state) => digital::memory::seed(&record, state, words),
            _ => Err("seed_memory: not a memory".to_string()),
        }
    }

    /// W4AVR-24: an MCU board's host call (`BoardHost::call`). Journaled as
    /// any change inside a kernel window is, so a rolled-back instant takes
    /// the call back too.
    #[cfg(feature = "avr")]
    fn board_call(&mut self, device: usize, now: f64, op: u32, args: &[f64], out: &mut Vec<f64>) -> Result<bool, String> {
        let Some(at) = self.position(device) else { return Err(format!("board call: no IC registered for device {device}")) };
        // W7-R7e: a Pico answers the serial drain (op 1): its USB CDC text
        // (classic's `cdc.onSerialData`). W7-R7f: and op 16, a read of the
        // pads the circuit sees (`PicoHost::shown`, one GPIOPinState code a
        // header pin in record order), which the Pico corpus uses to split
        // the board's current per pin; it changes nothing.
        #[cfg(feature = "rp2040")]
        if matches!(self.ics[at].family, Family::Pico(_)) {
            if op == 16 {
                let Family::Pico(state) = &self.ics[at].family else { unreachable!("checked just above") };
                let n = kinds::PICO_LOGIC_PINS.min(self.ics[at].record.logic.len());
                out.extend((0..n).map(|pin| f64::from(state.host.shown(kinds::pico_gpio(pin)))));
                return Ok(false);
            }
            // PICO2C-G: op 11, the host's reset (R-E): a RUN pulse, or with
            // the cause 2 (upload) the boot ROM's reboot after a UF2 write;
            // cause 1 (button) is the RUN pulse too (the Pico has no reset
            // button: RUN to ground is the usual one). The board is then
            // evaluated again at `now`.
            if op == 11 {
                if self.journaling {
                    self.save(at);
                }
                let Family::Pico(state) = &mut self.ics[at].family else { unreachable!("checked just above") };
                state.host.reset(now, args.first() == Some(&2.0));
                state.armed = None;
                return Ok(true);
            }
            if op != 1 {
                return Err(format!("board call: op {op} is not a Pico's"));
            }
            if self.journaling {
                self.save(at);
            }
            let Family::Pico(state) = &mut self.ics[at].family else { unreachable!("checked just above") };
            out.extend(state.host.serial_take(now).into_iter().map(f64::from));
            return Ok(false);
        }
        if !matches!(self.ics[at].family, Family::Avr(_)) {
            return Err("board call: not a board".to_string());
        }
        if self.journaling {
            self.save(at);
        }
        let Family::Avr(state) = &mut self.ics[at].family else { unreachable!("checked just above") };
        // W4AVR-34, 12: the SSD1306s on its bus as they stood at `now`
        // (classic `getDisplayState`'s source), per panel: its device, the
        // bytes this board wrote it, on (and supplied), contrast, height, then the image's
        // bytes (16 a row).
        // W4AVR-40, 13: the servos on its pins at `now` (classic
        // `getServoState`), per servo 11 values: its device, lastSig, riseT,
        // pulseMs, targetAngle, angle, velocity, moving, powered,
        // supplyVoltage, loadResistance. The shaft is brought to `now` at
        // its last solved supply (the board's last evaluation may be up to
        // a millisecond behind).
        // W4AVR-38, 14: the HD44780s on its pins (classic `getDisplayState`'s
        // hd44780 entries), per LCD 35 values: its device, powered, display
        // on, then the two lines' 16 character codes each. `args` holds
        // (device, v(vdd), v(vss)) triples, the engine's present volts, for
        // the power verdict; an LCD missing there takes the board's last
        // evaluation's.
        // W4AVR-39, 15: the MAX7219s on its pins (classic `getDisplayState`'s
        // max7219 entries), per chip 12 values: its device, powered, on,
        // intensity, then the 8 rows as classic shows them (unpowered: the
        // raw digit registers). `args` as op 14's.
        if op == 15 {
            for (link, slot) in state.mxs.iter().zip(&state.host.mxs) {
                let powered = match args.chunks(3).find(|t| t.len() == 3 && t[0] == link.device as f64) {
                    Some(t) => digital::power::ic_power(&link.ic, t[1], t[2]).powered,
                    None => link.powered,
                };
                let (rows, intensity, on) = slot.st.display(powered);
                let b = |x: bool| if x { 1.0 } else { 0.0 };
                out.extend_from_slice(&[link.device as f64, b(powered), b(on), intensity as f64]);
                out.extend(rows.iter().map(|&r| r as f64));
            }
            return Ok(false);
        }
        if op == 14 {
            for (link, slot) in state.lcds.iter().zip(&state.host.lcds) {
                let powered = match args.chunks(3).find(|t| t.len() == 3 && t[0] == link.device as f64) {
                    Some(t) => digital::power::ic_power(&link.ic, t[1], t[2]).powered,
                    None => link.powered,
                };
                let b = |x: bool| if x { 1.0 } else { 0.0 };
                out.extend_from_slice(&[link.device as f64, b(powered), b(slot.st.display_on)]);
                out.extend(slot.st.lines().iter().map(|&c| c as f64));
            }
            return Ok(false);
        }
        if op == 13 {
            for (link, slot) in state.servos.iter().zip(&state.host.servos) {
                let mut st = slot.st;
                if now > st.at {
                    st.advance(&link.params, now, st.supply);
                    if (st.target - st.angle).abs() <= 1e-9 {
                        st.moving = false;
                        st.velocity = 0.0;
                    }
                }
                let load = if link.loaded == Some(true) { link.params.moving_r } else { link.params.idle_r };
                let b = |x: bool| if x { 1.0 } else { 0.0 };
                out.extend_from_slice(&[link.device as f64, b(st.last_sig), st.rise_t, st.pulse_ms, st.target, st.angle, st.velocity, b(st.moving), b(st.powered), st.supply, load]);
            }
            return Ok(false);
        }
        if op == 12 {
            for (k, writes, powered, image) in state.host.ssd1306_images(now) {
                let Some(link) = state.buses.get(k) else { continue };
                // Classic oled.ts: `on` while supplied too; the pixels as the
                // controller scans them either way.
                out.extend_from_slice(&[link.device as f64, f64::from(writes), if powered && image.on { 1.0 } else { 0.0 }, f64::from(image.contrast), image.height as f64]);
                out.extend(image.pixels.iter().map(|&b| f64::from(b)));
            }
            return Ok(false);
        }
        state.host.call(now, op, args, out)
    }

    /// `bo_engine_take_eeprom_updates`: collects and clears every dirty
    /// 28c16/28c256 image (`digital::memory::take_update`), packed
    /// `deviceIndex, W, word x W` per dirty EEPROM, in device (registration)
    /// order. A 74ls189 is a `Family::Memory` too but is never a source
    /// here — `digital::memory::take_update`'s own state never marks one
    /// dirty (only a completed EEPROM write does, memories section point 5),
    /// so calling it uniformly for every memory entry costs nothing and
    /// needs no kind check of its own.
    /// RAMUPD `bo_engine_take_ram_updates`: every 74ls189 whose words
    /// changed since the last take or load (`digital::memory::
    /// take_ram_update`), packed `deviceIndex, 16, word x 16` in device
    /// (registration) order. Called by the host between advances only.
    fn take_ram_updates(&mut self) -> Vec<f64> {
        let mut out = Vec::new();
        for entry in &mut self.ics {
            if let Family::Memory(state) = &mut entry.family {
                if let Some(words) = digital::memory::take_ram_update(state) {
                    out.push(entry.device_index as f64);
                    out.push(16.0);
                    out.extend(words.iter().map(|&w| f64::from(w)));
                }
            }
        }
        out
    }

    fn ram_baselines(&self) -> Vec<[u8; 16]> {
        self.ics
            .iter()
            .filter_map(|entry| match &entry.family {
                Family::Memory(state) => digital::memory::ram_baseline(state),
                _ => None,
            })
            .collect()
    }

    fn set_ram_baselines(&mut self, baselines: &[[u8; 16]]) {
        let mut next = baselines.iter();
        for entry in &mut self.ics {
            if let Family::Memory(state) = &mut entry.family {
                if digital::memory::ram_baseline(state).is_some() {
                    if let Some(b) = next.next() {
                        digital::memory::set_ram_baseline(state, *b);
                    }
                }
            }
        }
    }

    fn take_eeprom_updates(&mut self) -> Vec<f64> {
        let mut out = Vec::new();
        for entry in &mut self.ics {
            if let Family::Memory(state) = &mut entry.family {
                if let Some(words) = digital::memory::take_update(state) {
                    out.push(entry.device_index as f64);
                    out.push(words.len() as f64);
                    out.extend(words.iter().map(|&w| w as f64));
                }
            }
        }
        out
    }

    fn clone_box(&self) -> Box<dyn DeviceEvaluator> {
        Box::new(self.clone())
    }

    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        crate::snapshot::HeapBytes::heap_bytes(self, w)
    }

    /// One IC record per entry (`crate::carry`'s IC layout): `[kind, tag,
    /// family values..., reads, read x reads, slots, slot x slots, drivers,
    /// (committed, pending target, pending due) x drivers]`, `reads` being
    /// `-1` before the IC's first powered evaluation.
    fn ic_state(&self, device: usize, out: &mut Vec<f64>) -> bool {
        match self.position(device).map(|at| &self.ics[at].family) {
            Some(Family::Sequential(state)) => state.ic_state(out),
            // RAMUPD: a 74ls189's mem0..mem15.
            Some(Family::Memory(state)) => digital::memory::ic_state(state, out),
            _ => false,
        }
    }

    fn carry_take(&self, drivers: &[crate::drivers::Driver], out: &mut Vec<f64>) {
        use crate::carry::ic;
        let mut entries: Vec<&IcEntry> = self.ics.iter().collect();
        entries.sort_by_key(|e| e.device_index);
        let mut v = Vec::new();
        for entry in entries {
            // A board's record is a token for the whole board, stashed in
            // the module (`carry::FAMILY_BOARD`): no IC layout.
            #[cfg(feature = "avr")]
            if let Family::Avr(state) = &entry.family {
                let token = crate::mcu::avr::host::stash_carried(state.host.clone());
                crate::carry::push(out, entry.device_index, crate::carry::FAMILY_BOARD, &[f64::from(token)]);
                continue;
            }
            // W7-R7c: a Pico is a board record too (its host, by token).
            #[cfg(all(feature = "avr", feature = "rp2040"))]
            if let Family::Pico(state) = &entry.family {
                let token = crate::mcu::avr::host::stash_carried_pico(state.host.clone());
                crate::carry::push(out, entry.device_index, crate::carry::FAMILY_BOARD, &[f64::from(token)]);
                continue;
            }
            #[cfg(feature = "avr")]
            if matches!(entry.family, Family::Part) {
                continue;
            }
            v.clear();
            v.push(f64::from(entry.record.kind));
            let tag_at = v.len();
            v.push(0.0);
            v[tag_at] = match &entry.family {
                Family::Combinational { schmitt_state } => {
                    v.push(schmitt_state.len() as f64);
                    v.extend(schmitt_state.iter().map(|&b| ic::bit(b)));
                    ic::COMBINATIONAL
                }
                Family::Sequential(state) => {
                    state.carry_values(&mut v);
                    ic::SEQUENTIAL
                }
                Family::Memory(state) => digital::memory::carry_values(state, &mut v),
                Family::Ne555(state) => {
                    v.push(ic::bit(state.out_high));
                    match &state.wait {
                        Some(w) => v.extend(w.values()),
                        None => v.extend([f64::NAN; ic::NE555_LEN - 1]),
                    }
                    ic::NE555
                }
                #[cfg(feature = "avr")]
                Family::Avr(_) | Family::Part => unreachable!("skipped above"),
                #[cfg(all(feature = "avr", feature = "rp2040"))]
                Family::Pico(_) => unreachable!("skipped above"),
            };
            match &entry.last_reads {
                Some(reads) => {
                    v.push(reads.len() as f64);
                    v.extend(reads.iter().map(|&b| ic::bit(b)));
                }
                None => v.push(-1.0),
            }
            v.push(entry.family_slots.len() as f64);
            v.extend_from_slice(&entry.family_slots);
            v.push(entry.output_drivers.len() as f64);
            for id in entry.output_drivers.iter() {
                let d = &drivers[id.0 as usize];
                let (target, due) = d.pending().map_or((-1.0, f64::NAN), |p| (ic::mode(Some(p.target)), p.due));
                v.extend([ic::mode(d.committed()), target, due]);
            }
            crate::carry::push(out, entry.device_index, crate::carry::FAMILY_IC, &v);
        }
    }

    #[cfg(test)]
    fn debug_output_drivers(&self, device: usize) -> Vec<DriverId> {
        self.ics.iter().find(|e| e.device_index == device).map(|e| e.output_drivers.to_vec()).unwrap_or_default()
    }
}

/// Registers every IC device in `program` against `kernel` — combinational,
/// sequential and memory alike (W1d widened this from combinational-only):
/// one [`Driver`] per `digital::output_capable` pin (contract point 2
/// wiring), created in pin order and handed `kernel.solver().partition_of_node`
/// so a driver whose own node happens to be fixed correctly gets `None`
/// (contract point 4). Returns the [`IcEvaluator`] ready to install with
/// [`Kernel::set_evaluator`] — called AFTER `Kernel::new` (a driver needs a
/// live kernel to assign an id) but BEFORE the evaluator itself is installed,
/// mirroring `solve::ic_tests::register_ics`'s identical ordering constraint
/// for the exact same reason: `DriverId`s are stable once assigned
/// (`Kernel::add_driver` never renumbers), so building the real evaluator
/// only after every driver exists is simpler than threading ids back in
/// afterward.
///
/// Generic over `S`/`E` (not the concrete `PartitionedSolver`/`IcEvaluator`
/// pair) so `engine.rs` can call this against its own boxed
/// `Kernel<Box<dyn PartitionSolver>, Box<dyn DeviceEvaluator>>` — the only
/// two things this function needs from `kernel` (`Kernel::solver`,
/// `Kernel::add_driver`) are on the trait, not the concrete type.
pub fn register<S: PartitionSolver, E: DeviceEvaluator>(kernel: &mut Kernel<S, E>, program: &Program) -> IcEvaluator {
    let mut ics = Vec::new();
    for (device_index, device) in program.devices.iter().enumerate() {
        if !digital::is_ic(device.kind) {
            continue;
        }
        let record = IcRecord::from_device(device);
        let outputs = digital::output_capable(record.kind);
        let mut output_drivers = Vec::with_capacity(outputs.len());
        let mut partitions = Vec::with_capacity(outputs.len());
        for &i in outputs {
            let p = &record.logic[i];
            // A driver on a fixed non-datum node has no partition of its own,
            // yet its stamp lands in the partition of whichever supply node is
            // free (W1c point 8), so its commit must dirty that one: without
            // it the free supply keeps the old stamp until something else
            // re-solves it. `partition::build` unions the two supplies when
            // both are free and such a pin exists, so `vcc` first and `gnd`
            // second name one partition either way. A pin on the datum stamps
            // nothing and, with both supplies fixed, nothing is left to dirty.
            let partition = kernel.solver().partition_of_node(p.node).or_else(|| {
                if p.node == 0 {
                    return None;
                }
                kernel.solver().partition_of_node(record.vcc.node).or_else(|| kernel.solver().partition_of_node(record.gnd.node))
            });
            let mut driver = Driver::new_ic_output(p.node, record.vcc.node, record.gnd.node, device_index, p.open_collector);
            // W1a point 2 (amended): a 555's OUT/DIS pin carries its own
            // stage instead of the default `Logic` one, so
            // `solve::ic_driver_branches` dispatches to
            // `digital::ne555::branches` for it (NE555 point 7). `outputs`
            // is `digital::NE555_OUT, digital::NE555_DIS` in that order for
            // this kind (`output_capable`'s own table), so `i` names exactly
            // which stage applies.
            if digital::is_ne555(record.kind) {
                driver.stage = if i == digital::NE555_OUT { DriverStage::Ne555Out } else { DriverStage::Ne555Dis };
            }
            partitions.push(partition);
            output_drivers.push(kernel.add_driver(driver, partition));
        }
        // A board part's supply load (W4AVR-30, classic dht.ts SUPPLY_OHMS;
        // W4AVR-33, bmp280.ts MODULE_OHMS):
        // a `Pullup` driver on its `vcc` carrying its own conductance, which
        // commits LOW (to its `gnd`) while its power window holds.
        if digital::is_board_part(record.kind) {
            let partition = kernel.solver().partition_of_node(record.vcc.node).or_else(|| kernel.solver().partition_of_node(record.gnd.node));
            let mut driver = Driver::new_ic_output(record.vcc.node, record.vcc.node, record.gnd.node, device_index, false);
            driver.stage = DriverStage::Pullup;
            driver.conductance = 1.0 / part_supply_ohms(record.kind, &device.params);
            output_drivers.push(kernel.add_driver(driver, partition));
            // W4AVR-40: a servo's moving load, LOW while its board's copy of
            // the shaft moves powered (`update_servos`). W4AVR-42: the whole
            // moving resistor, the idle one off meanwhile (classic stamps
            // one or the other): never a negative conductance, which a
            // `movingCurrent` under idle's made of the difference.
            if record.kind == kinds::SERVO {
                use kinds::servo_param::MOVING_R;
                let mut moving = Driver::new_ic_output(record.vcc.node, record.vcc.node, record.gnd.node, device_index, false);
                moving.stage = DriverStage::Pullup;
                moving.conductance = 1.0 / device.params[MOVING_R];
                output_drivers.push(kernel.add_driver(moving, partition));
            }
            // W4AVR-34: an SSD1306's lit load is the asleep one and, in
            // parallel, this rest of 250 ohm, LOW while its board's copy of
            // the controller is lit (`switch_part_loads`).
            if record.kind == kinds::SSD1306 {
                let mut lit = Driver::new_ic_output(record.vcc.node, record.vcc.node, record.gnd.node, device_index, false);
                lit.stage = DriverStage::Pullup;
                lit.conductance = 1.0 / SSD1306_LIT_OHMS - 1.0 / SSD1306_ASLEEP_OHMS;
                output_drivers.push(kernel.add_driver(lit, partition));
            }
            // EDGEIC6c: an HD44780's line pull-ups, one per connected line
            // of `digital::pullup_pins` after its supply load, each from its
            // `vdd` to the line (HIGH), a datum line's from `vdd` across the
            // supply (LOW, as a board's datum pull-up), its conductance the
            // LCD's supply curve (`drivers::HD44780_PULLUP`).
            if record.kind == kinds::HD44780 {
                for i in digital::pullup_pins(&record) {
                    let datum = lcd_datum_pullup(&record, i);
                    let (node, partition) = if datum {
                        (record.vcc.node, partition)
                    } else {
                        let node = record.logic[i].node;
                        (node, kernel.solver().partition_of_node(node).or(partition))
                    };
                    // A datum line's LOW end is the datum itself (node 0),
                    // whether or not the LCD's `vss` is there (EDGEIC6d).
                    let mut pull = Driver::new_ic_output(node, record.vcc.node, if datum { 0 } else { record.gnd.node }, device_index, false);
                    pull.stage = DriverStage::Pullup;
                    pull.conductance = crate::drivers::HD44780_PULLUP;
                    output_drivers.push(kernel.add_driver(pull, partition));
                }
            }
        }
        // An MCU board's pull-ups (`DriverStage::Pullup`): one more driver per
        // output-capable pin, after the outputs, in the same pin order.
        if digital::is_mcu_board(record.kind) {
            for (k, &i) in outputs.iter().enumerate() {
                let p = &record.logic[i];
                // A pull-up on the datum (W4AVR-22/23) registers from the
                // board's `5v` end, so its commit dirties that partition.
                let (node, partition) = if datum_pullup(&record, i) { (record.vcc.node, kernel.solver().partition_of_node(record.vcc.node)) } else { (p.node, partitions[k]) };
                let mut driver = Driver::new_ic_output(node, record.vcc.node, record.gnd.node, device_index, false);
                driver.stage = DriverStage::Pullup;
                // W7-R7 P2: a Pico pad's pull (up or down) is classic's
                // RP2040_PULL_R, carried as the driver's own conductance.
                if digital::is_pico_board(record.kind) {
                    driver.conductance = 1.0 / PICO_PULL_R;
                }
                output_drivers.push(kernel.add_driver(driver, partition));
            }
        }
        // SLEEP3: a sleeping Uno's or Nano's chip load, after its pull-ups.
        #[cfg(feature = "avr")]
        let chip_at = chip_load_conductances(device, &record).map(|loads| {
            let at = output_drivers.len();
            let partition = kernel.solver().partition_of_node(record.vcc.node).or_else(|| kernel.solver().partition_of_node(record.gnd.node));
            for g in loads {
                let mut driver = Driver::new_ic_output(record.vcc.node, record.vcc.node, record.gnd.node, device_index, false);
                driver.stage = DriverStage::Pullup;
                driver.conductance = g;
                output_drivers.push(kernel.add_driver(driver, partition));
            }
            at
        });

        // RESETAREF: AREF's reference input resistance to GND (RREF), after
        // the chip loads; nothing when AREF is on GND's node itself.
        #[cfg(feature = "avr")]
        let aref_at = board_chip_pin(&record, 0).filter(|p| p.node != record.gnd.node).map(|p| {
            let at = output_drivers.len();
            let partition = kernel.solver().partition_of_node(p.node).or_else(|| kernel.solver().partition_of_node(record.gnd.node));
            let mut driver = Driver::new_ic_output(p.node, record.vcc.node, record.gnd.node, device_index, false);
            driver.stage = DriverStage::Pullup;
            driver.conductance = 1.0 / AREF_RREF_OHMS;
            output_drivers.push(kernel.add_driver(driver, partition));
            at
        });
        // RESETAREF: RESET's pull-up (Figure 34-20 p.414), from `vcc` to the
        // pin; on the datum with the board's `gnd` there too, from `vcc` to
        // `gnd` (`datum_pullup`'s rule). Nothing for RESET on `vcc` itself.
        #[cfg(feature = "avr")]
        let reset_at = board_chip_pin(&record, 1).filter(|p| p.node != record.vcc.node && (p.node != 0 || (record.gnd.node == 0 && record.vcc.node != 0))).map(|p| {
            let at = output_drivers.len();
            let node = if p.node == 0 { record.vcc.node } else { p.node };
            let partition = kernel.solver().partition_of_node(node).or_else(|| kernel.solver().partition_of_node(record.vcc.node));
            let mut driver = Driver::new_ic_output(node, record.vcc.node, record.gnd.node, device_index, false);
            driver.stage = DriverStage::Pullup;
            driver.conductance = 1.0 / RESET_PULLUP_OHMS;
            output_drivers.push(kernel.add_driver(driver, partition));
            at
        });

        // PICO2C-I: a Pico's RUN pull-up (`pico_run_pullup`), after its
        // pads' pulls: `pico_evaluate` finds it at twice the logic pins.
        #[cfg(all(feature = "avr", feature = "rp2040"))]
        if let Some(node) = pico_run_pullup(&record) {
            output_drivers.push(add_pico_run_pullup(kernel, &record, node, device_index));
        }

        let slot_count = kinds::shape(record.kind).map_or(0, |s| (s.digital_slots)(record.logic.len() + 2));
        let family = if digital::is_sequential_ic(record.kind) {
            Family::Sequential(digital::sequential::SeqState::power_on(&record))
        } else if digital::is_memory_ic(record.kind) {
            let rom = rom_words(device, record.kind, record.logic.len());
            Family::Memory(digital::memory::MemState::power_on(&record, &rom))
        } else if digital::is_ne555(record.kind) {
            Family::Ne555(digital::ne555::Ne555State::power_on())
        } else if digital::is_mcu_board(record.kind) {
            // The kernel clock is still 0 here (it settles at start_time
            // after registration); a board loaded by a reload powers up then.
            let mut family = board_family(program, device, record.logic.len(), program.options.start_time);
            #[cfg(feature = "avr")]
            if let Family::Avr(state) = &mut family {
                state.aref_at = aref_at;
                state.reset_at = reset_at;
                state.chip_at = chip_at;
            }
            set_board_event_pins(&mut family, &record, |node| kernel.solver().board_event_node(node), |node| kernel.solver().board_watchable_node(node), |node| kernel.solver().board_sampled_node(node));
            family
        } else if digital::is_board_part(record.kind) {
            part_family()
        } else {
            Family::Combinational { schmitt_state: vec![false; record.logic.len()] }
        };
        let family_slots = vec![f64::NAN; slot_count];

        // The digital slots this IC hands `on_settled`, in slot order: one per
        // output-capable pin for a combinational IC, `family_slots`' own count
        // for the others.
        let published_len = if matches!(family, Family::Combinational { .. }) { output_drivers.len() } else { family_slots.len() };
        let takes_levels = matches!(family, Family::Sequential(_) | Family::Memory(_));
        let saved = Saved { family: family.clone(), last_reads: None, family_slots: family_slots.clone(), takes_levels };
        let saves_state = !matches!(family, Family::Combinational { .. }) || record.schmitt.is_some();
        ics.push(IcEntry {
            device_index,
            record: record.into(),
            output_drivers: output_drivers.into(),
            family,
            last_reads: None,
            family_slots,
            takes_levels,
            journaled: false,
            saved,
            saves_state,
            published: vec![0; published_len],
            powered: false,
            dirty: false,
            power_key: None,
            power: IcPower { powered: false, v_gnd: 0.0, vs: 0.0, r_out: 0.0, vil: 0.0, vih: 0.0, schmitt: None, weight: 1.0 },
        });
    }
    link_lit_loads(&mut ics);
    let mut evaluator = IcEvaluator::new(ics);
    evaluator.at_a_point = program.options.at_a_point;
    evaluator
}

/// W4AVR-34: each board's SSD1306 links learn their panel's lit-load driver,
/// which exists only once every record is registered.
#[cfg(feature = "avr")]
fn link_lit_loads(ics: &mut [IcEntry]) {
    // W4AVR-40: a servo's moving load likewise.
    let lit: Vec<(usize, DriverId)> = ics.iter().filter(|e| e.record.kind == kinds::SSD1306 || e.record.kind == kinds::SERVO).filter_map(|e| Some((e.device_index, *e.output_drivers.get(1)?))).collect();
    // W4AVR-42: and its idle load, which the board switches off under it.
    let idle: Vec<(usize, DriverId)> = ics.iter().filter(|e| e.record.kind == kinds::SERVO).filter_map(|e| Some((e.device_index, *e.output_drivers.first()?))).collect();
    if lit.is_empty() {
        return;
    }
    for entry in ics.iter_mut() {
        if let Family::Avr(state) = &mut entry.family {
            for link in state.buses.iter_mut() {
                link.lit_driver = lit.iter().find(|(d, _)| *d == link.device).map(|&(_, id)| id);
            }
            for link in state.servos.iter_mut() {
                link.move_driver = lit.iter().find(|(d, _)| *d == link.device).map(|&(_, id)| id);
                link.idle_driver = idle.iter().find(|(d, _)| *d == link.device).map(|&(_, id)| id);
            }
            // The kept-state snapshot a rollback restores carries them too.
            if let Family::Avr(saved) = &mut entry.saved.family {
                saved.buses.clone_from(&state.buses);
                saved.servos.clone_from(&state.servos);
            }
        }
    }
}

#[cfg(not(feature = "avr"))]
fn link_lit_loads(_: &mut [IcEntry]) {}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::events::PartitionId;
    use crate::kinds::{self, ic_param};
    use crate::program::{Device, Options, PinRecord, PIN_FLAG_OPEN};
    use crate::solve::PartitionedSolver;

    // ---- tiny program-building helpers, matching solve::ic_tests's own
    // conventions (this file owns no shared test-helper module) ------------

    fn pin(node: usize) -> PinRecord {
        PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
    }

    fn open_pin(node: usize) -> PinRecord {
        PinRecord { node, flags: PIN_FLAG_OPEN, open_hash: 0, dead_hash: 0 }
    }

    fn source(ci: usize, pos: usize, neg: usize, v: f64) -> Device {
        Device { kind: kinds::VOLTAGE_SOURCE, component_index: ci, pins: vec![pin(pos), pin(neg)], params: vec![v], blob: vec![] }
    }

    fn resistor(ci: usize, a: usize, b: usize, r: f64) -> Device {
        Device { kind: kinds::RESISTOR, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![r], blob: vec![] }
    }

    fn spdt(ci: usize, com: usize, b: usize, c: usize, sel: f64) -> Device {
        Device { kind: kinds::SPDT_SWITCH, component_index: ci, pins: vec![pin(com), pin(b), pin(c)], params: vec![sel], blob: vec![] }
    }

    fn ls_ttl_params(io_max: f64, delay: f64) -> Vec<f64> {
        let mut p = vec![0.0; ic_param::COUNT];
        p[ic_param::VCC_MIN] = 4.75;
        p[ic_param::VCC_MAX] = 5.25;
        p[ic_param::FAM_FLAGS] = kinds::FAM_TTL as f64;
        p[ic_param::VIL_FIXED] = 1.0;
        p[ic_param::VIL] = 0.8;
        p[ic_param::VIH_FIXED] = 1.0;
        p[ic_param::VIH] = 2.0;
        p[ic_param::NOMINAL] = 5.0;
        p[ic_param::IO_MAX] = io_max;
        p[ic_param::DELAY] = delay;
        p
    }

    /// A `74ls04` device: `pins[i]` names logic pin `i` (`1a 1y 2a 2y ...`).
    /// `open[i]` marks it `PIN_FLAG_OPEN`.
    fn ls04(ci: usize, vcc: usize, gnd: usize, pins: [usize; 12], open: [bool; 12], io_max: f64, delay: f64) -> Device {
        let mut device_pins = vec![pin(vcc), pin(gnd)];
        for i in 0..12 {
            device_pins.push(if open[i] { open_pin(pins[i]) } else { pin(pins[i]) });
        }
        let blob_flags: Vec<f64> = (0..12).map(|i| if i % 2 == 0 { kinds::PIN_FLOATING_INPUT as f64 } else { 0.0 }).collect();
        let mut blob = vec![0.0];
        blob.extend(blob_flags);
        Device { kind: kinds::IC_74LS04, component_index: ci, pins: device_pins, params: ls_ttl_params(io_max, delay), blob }
    }

    /// A W1d sequential/memory device with every logic pin tied to `gnd`
    /// (node 0) and no ROM contents (a 74ls161/173/74hc74/189) or an
    /// all-0xFF image (an EEPROM, `atob("")`'s own fallback) — this
    /// module's own dispatcher-wiring tests need nothing more specific than
    /// "loads, is powered, and every family evaluator is reachable".
    /// `logic_len` is the kind's own `L` (README's sequential/memory pin
    /// table); `params` is the kind's full param vector (13 IC params, the
    /// delay tail, and, for an EEPROM, `tWC`/`sdp`).
    fn w1d_ic(kind: u32, ci: usize, vcc: usize, gnd: usize, logic_len: usize, params: Vec<f64>, rom_words: usize) -> Device {
        let device_pins = std::iter::once(pin(vcc)).chain(std::iter::once(pin(gnd))).chain((0..logic_len).map(|_| pin(gnd))).collect();
        let mut blob = vec![0.0]; // slotBase
        blob.extend(std::iter::repeat(0.0).take(logic_len)); // pin flags, all clear
        blob.extend(std::iter::repeat(0.0).take(rom_words)); // ROM words (0xFFFFFFFF-free stub image)
        Device { kind, component_index: ci, pins: device_pins, params, blob }
    }

    fn w1d_params(delay_pairs: usize, extra: &[f64]) -> Vec<f64> {
        let mut p = vec![0.0; ic_param::COUNT];
        p[ic_param::VCC_MIN] = 4.5;
        p[ic_param::VCC_MAX] = 5.5;
        p[ic_param::FAM_FLAGS] = kinds::FAM_TTL as f64;
        p[ic_param::VIL_FIXED] = 1.0;
        p[ic_param::VIL] = 0.8;
        p[ic_param::VIH_FIXED] = 1.0;
        p[ic_param::VIH] = 2.0;
        p[ic_param::NOMINAL] = 5.0;
        p.extend(std::iter::repeat(20e-9).take(2 * delay_pairs));
        p.extend_from_slice(extra);
        p
    }

    fn program(node_count: usize, digital_slot_count: usize, devices: Vec<Device>) -> Program {
        Program { carry: Vec::new(), node_count, options: Options::default(), digital_slot_count, channel_slot_count: 0, devices }
    }

    fn build(program: &Program) -> (Kernel<PartitionedSolver, IcEvaluator>, Vec<PartitionId>, Vec<DeviceId>) {
        let solver = PartitionedSolver::build(program).expect("program must load");
        let mut kernel = Kernel::new(solver, IcEvaluator::new(Vec::new()));
        let evaluator = register(&mut kernel, program);
        let all_readers = evaluator.reader_ids();
        let all_partitions: Vec<PartitionId> = (0..kernel.solver().partition_count() as u32).map(PartitionId).collect();
        kernel.set_evaluator(evaluator);
        (kernel, all_partitions, all_readers)
    }

    #[test]
    fn settle_publishes_every_output_capable_pins_slot_with_the_committed_level() {
        // 0=gnd, 1=vcc (5V fixed), 2=1a (through 1k to gnd -> LOW -> 1y HIGH),
        // 3=1y (slot 1, isolated).
        let p = program(9, 6, vec![
            source(0, 1, 0, 5.0),
            resistor(1, 2, 0, 1_000.0),
            ls04(2, 1, 0, [2, 3, 0, 4, 0, 5, 0, 6, 0, 7, 0, 8], [false; 12], 0.008, 20e-9),
        ]);
        let (mut kernel, all_partitions, all_readers) = build(&p);
        kernel.settle(0.0, &all_partitions, &all_readers).unwrap();

        let writes = kernel.take_digital_writes();
        // slot_base is 0 (the only IC in this program); slot 1 = "1y" (the
        // second output-capable pin position, index 1 of OUT_HEX2).
        let slot1 = writes.iter().rev().find(|&&(_, slot, _)| slot == 1).expect("slot 1 (1y) must have been published");
        assert_eq!(slot1.2, 1.0, "1a pulled LOW -> 1y committed HIGH -> slot reads 1.0");
        // `Kernel::settle`'s own three-step process (frozen fixed point,
        // then exactly one edge pass) evaluates every reader at least once,
        // possibly several times across the fixed-point's own passes — the
        // load-bearing claim here is just "at least one", not an exact count
        // this test has no business pinning to `settle`'s internals.
        assert!(kernel.evaluator().ic_evaluations() >= 1.0, "settle must have evaluated the one reader at least once");
    }

    #[test]
    fn an_unpowered_ic_publishes_nan_on_every_slot() {
        // 0=gnd, 1=1y (isolated) — vcc (node 2) left floating/unpowered: no
        // source ties it to anything, so `ic_power` reads it as OPEN.
        let p = program(9, 6, vec![ls04(0, 2, 0, [3, 1, 0, 4, 0, 5, 0, 6, 0, 7, 0, 8], [false; 12], 0.008, 20e-9)]);
        let (mut kernel, all_partitions, all_readers) = build(&p);
        kernel.settle(0.0, &all_partitions, &all_readers).unwrap();

        let writes = kernel.take_digital_writes();
        let slot1 = writes.iter().rev().find(|&&(_, slot, _)| slot == 1).expect("slot 1 (1y) must have been published");
        assert!(slot1.2.is_nan(), "unpowered IC must publish NaN, got {}", slot1.2);
    }

    #[test]
    fn a_livelocked_instant_still_counts_its_evaluations_but_queues_no_digital_writes() {
        // A 3-gate ring, zero propagation delay, armed by its own spdt: with
        // sel=0 the loop is broken (com reads a deterministic LOW through
        // `b`), so the ring settles quietly like any other gate; flipping
        // sel to 1 selects `c` (fed back from the ring's own last output),
        // closing an odd inversion loop that can never reach a quiet fixed
        // point — the same shape solve::ic_tests's g1/g2 use to force
        // `apply_params_as_event` to fail on demand.
        // 0=gnd, 1=vcc (5V fixed), 2=ring com/1a, 3=y1(=2a), 4=y2(=3a),
        // 5=y3, 6=dump for the other 3 gates.
        let p = program(9, 6, vec![
            source(0, 1, 0, 5.0),
            spdt(1, 2, 0, 5, 0.0), // sel=0 selects b=gnd: loop broken at load.
            ls04(2, 1, 0, [2, 3, 3, 4, 4, 5, 0, 6, 0, 6, 0, 6], [false; 12], 0.008, 0.0),
        ]);
        let (mut kernel, all_partitions, all_readers) = build(&p);
        kernel.settle(0.0, &all_partitions, &all_readers).unwrap();
        kernel.take_digital_writes(); // drain the load-time settle's own writes.
        let evaluations_before = kernel.evaluator().ic_evaluations();
        assert!(evaluations_before >= 1.0, "load settling must have evaluated the ring at least once");

        kernel.solver().validate_params(&[(1, 0, 1.0)]).unwrap();
        let err = kernel.apply_params_as_event(&[(1, 0, 1.0)]).unwrap_err();
        assert!(matches!(err, crate::kernel::KernelError::Livelock { .. }), "the closed ring must never settle: {err:?}");

        // "Stats keep failed-attempt counts" (core/README.md, "A failed
        // advance"): the livelocked attempt's own evaluate() calls still
        // ran and still count, even though the whole instant rolled back.
        assert!(kernel.evaluator().ic_evaluations() > evaluations_before, "a livelocked instant's evaluations must not be rolled back");
        // But `publish_settled` only ever runs after an instant that
        // reached a quiet fixed point (kernel.rs's own doc comment on
        // `pending_digital_writes`) — this one never did, so nothing was
        // ever queued for it.
        assert!(kernel.take_digital_writes().is_empty(), "a livelocked instant must publish no digital-slot writes at all");
    }

    /// The whole per-IC evaluator state, as text: what `snapshot` captures
    /// (family state, `last_reads`, `family_slots`, `takes_levels`, in registration order).
    fn state_dump(kernel: &Kernel<PartitionedSolver, IcEvaluator>) -> String {
        let boxed = kernel.evaluator().snapshot();
        let states = boxed.downcast::<Vec<(Family, Option<Vec<bool>>, Vec<f64>, bool)>>().expect("IcEvaluator::snapshot's own shape");
        format!("{states:?}")
    }

    #[test]
    fn an_instant_that_fails_after_touching_several_ics_rolls_every_one_back_and_leaves_no_journal() {
        // The evaluator no longer snapshots every IC before every instant: it
        // journals each IC's pre-image the first time the instant writes it.
        // A ring of three inverters closed by a live param oscillates at zero
        // delay and never settles (the shape `a_livelocked_instant_still_
        // counts_its_evaluations_but_queues_no_digital_writes` uses), and a
        // 74hc74 and a 74ls161 clocked off two of its nodes see hundreds of
        // edges inside that one doomed instant, so their registers, edge
        // history and readouts all move before it fails. After the failure
        // every IC must be exactly what it was, and a run that then goes on
        // must match a control that never made the attempt.
        //
        // 0=gnd, 1=vcc (5 V), 2=ring com/1a, 3=y1(=2a), 4=y2(=3a), 5=y3.
        let wire = |mut d: Device, logic: &[(usize, usize)]| {
            for &(i, node) in logic {
                d.pins[2 + i] = pin(node);
            }
            d
        };
        let devices = || {
            vec![
                source(0, 1, 0, 5.0),
                spdt(1, 2, 0, 5, 0.0), // sel = 0 selects b = gnd: loop broken.
                ls04(2, 1, 0, [2, 3, 3, 4, 4, 5, 0, 6, 0, 6, 0, 6], [false; 12], 0.008, 0.0),
                // 74hc74: /clr1, /pre1, /pre2, /clr2 on vcc (never asserted),
                // unit 1 clocked by the ring's y3, unit 2 by y1.
                at_slot(wire(w1d_ic(kinds::IC_74HC74, 3, 1, 0, 12, w1d_params(2, &[]), 0), &[(0, 1), (3, 1), (8, 1), (11, 1), (2, 5), (9, 3)]), 6),
                // 74ls161: /clr, /load, enp, ent on vcc, clocked by y2.
                at_slot(wire(w1d_ic(kinds::IC_74LS161, 4, 1, 0, 14, w1d_params(4, &[]), 0), &[(0, 1), (2, 1), (3, 1), (4, 1), (1, 4)]), 10),
            ]
        };
        let p = program(7, 15, devices());
        let (mut doomed, all_partitions, all_readers) = build(&p);
        let (mut control, ..) = build(&p);
        for k in [&mut doomed, &mut control] {
            k.settle(0.0, &all_partitions, &all_readers).unwrap();
            k.take_digital_writes();
        }

        let before = state_dump(&doomed);
        assert_eq!(before, state_dump(&control));
        let evaluations_before = doomed.evaluator().ic_evaluations();
        kernel_validate(&doomed);
        let err = doomed.apply_params_as_event(&[(1, 0, 1.0)]).unwrap_err();
        assert!(matches!(err, crate::kernel::KernelError::Livelock { .. }), "the closed ring must never settle: {err:?}");
        assert!(doomed.evaluator().ic_evaluations() - evaluations_before > 500.0, "the doomed instant must have evaluated the clocked ICs hundreds of times");

        assert_eq!(before, state_dump(&doomed), "every IC is back to its pre-image");
        assert!(doomed.take_digital_writes().is_empty(), "a failed instant publishes nothing");
        assert!(!doomed.evaluator().journaling && doomed.evaluator().journal.is_empty(), "the journal is closed and empty");
        assert!(doomed.evaluator().ics.iter().all(|e| !e.journaled), "no IC is left marked as journaled");

        // Going on from here must match a control that never attempted it: the
        // same evaluator state, and the same slot writes.
        for k in [&mut doomed, &mut control] {
            k.advance(1e-6).unwrap();
        }
        assert_eq!(state_dump(&control), state_dump(&doomed));
        assert_eq!(control.take_digital_writes(), doomed.take_digital_writes());
    }

    #[test]
    fn an_advance_that_fails_mid_run_rolls_the_ics_back_and_fails_the_same_way_again() {
        // Same rollback, reached through `Kernel::advance` instead of a param
        // event, with the doomed instant born from a queued delayed commit:
        // an enable inverter (20 ns) releases a NAND that closes a zero-delay
        // ring, so the instant at t = 20 ns oscillates forever while a 74hc74
        // and a 74ls161 clocked off the ring count edges. The failure must
        // leave every IC as it was, and (proving the pending commit and the
        // driver tokens came back too) trying again must fail the same way at
        // the same instant, with the same state left behind.
        //
        // 0=gnd, 1=vcc (5 V), 2=sel (spdt com), 3=enable, 4=NAND y, 5=inv y,
        // 6=inv y (fed back to the NAND), 7=dump for every unused output.
        let ls00 = |ci: usize, pins: [usize; 12]| {
            let mut device_pins = vec![pin(1), pin(0)];
            device_pins.extend(pins.iter().map(|&n| pin(n)));
            let mut blob = vec![0.0];
            blob.extend(std::iter::repeat(0.0).take(12));
            Device { kind: kinds::IC_74LS00, component_index: ci, pins: device_pins, params: ls_ttl_params(0.008, 0.0), blob }
        };
        let wire = |mut d: Device, logic: &[(usize, usize)]| {
            for &(i, node) in logic {
                d.pins[2 + i] = pin(node);
            }
            d
        };
        let p = program(8, 25, vec![
            source(0, 1, 0, 5.0),
            spdt(1, 2, 0, 1, 1.0), // sel = 1 selects c = vcc: enable LOW at load.
            at_slot(ls04(2, 1, 0, [2, 3, 0, 7, 0, 7, 0, 7, 0, 7, 0, 7], [false; 12], 0.008, 20e-9), 0),
            at_slot(ls00(3, [3, 6, 4, 0, 0, 7, 0, 0, 7, 0, 0, 7]), 6),
            at_slot(ls04(4, 1, 0, [4, 5, 5, 6, 0, 7, 0, 7, 0, 7, 0, 7], [false; 12], 0.008, 0.0), 10),
            at_slot(wire(w1d_ic(kinds::IC_74HC74, 5, 1, 0, 12, w1d_params(2, &[]), 0), &[(0, 1), (3, 1), (8, 1), (11, 1), (2, 6)]), 16),
            at_slot(wire(w1d_ic(kinds::IC_74LS161, 6, 1, 0, 14, w1d_params(4, &[]), 0), &[(0, 1), (2, 1), (3, 1), (4, 1), (1, 5)]), 20),
        ]);
        let (mut kernel, all_partitions, all_readers) = build(&p);
        kernel.settle(0.0, &all_partitions, &all_readers).unwrap();
        kernel.take_digital_writes();

        // sel -> 0 makes the enable inverter's output rise, 20 ns from now:
        // this event itself settles (nothing is due yet), and queues the commit.
        kernel.solver().validate_params(&[(1, 0, 0.0)]).unwrap();
        kernel.apply_params_as_event(&[(1, 0, 0.0)]).unwrap();
        kernel.take_digital_writes();
        // W1g: the outputs tied together on node 7 sag from load, and their
        // `output_sag` windows run out at 1e-8 s, an instant of their own
        // before the ring closes. Complete it first, so the doomed instant is
        // the next one.
        kernel.advance(19e-9).unwrap();
        kernel.take_digital_writes();
        let time_before = kernel.time();
        let state_before = state_dump(&kernel);

        let evaluations_before = kernel.evaluator().ic_evaluations();
        let first = kernel.advance(1e-6).unwrap_err();
        let crate::kernel::KernelError::Livelock { at } = first else { panic!("expected a livelock, got {first:?}") };
        assert!((at - 20e-9).abs() < 1e-12, "the ring closes when the enable commits, at 20 ns: {at}");
        assert!(kernel.evaluator().ic_evaluations() - evaluations_before > 500.0, "the doomed instant must have evaluated the ring and the clocked ICs hundreds of times");
        assert_eq!(kernel.time(), time_before, "the clock stays at the last completed instant");
        assert_eq!(state_before, state_dump(&kernel), "every IC is back to its pre-image");
        assert!(kernel.take_digital_writes().is_empty(), "a failed instant publishes nothing");
        assert!(!kernel.evaluator().journaling && kernel.evaluator().journal.is_empty() && kernel.evaluator().ics.iter().all(|e| !e.journaled), "the journal is closed and empty");

        // The commit that was due is still queued, so it fails again, identically.
        let second = kernel.advance(1e-6).unwrap_err();
        assert_eq!(second, first);
        assert_eq!(state_before, state_dump(&kernel));
        assert!(kernel.take_digital_writes().is_empty());
    }

    #[test]
    fn a_failed_instant_between_two_completed_ones_leaves_the_engines_slots_and_trace_as_a_run_that_never_tried_it() {
        // Through the real `Engine`, so this covers what `on_settled` and the
        // engine's slot array do together. `on_settled` hands the kernel only
        // the slots that changed since it last returned them, which is exact
        // because the shadow it compares against (`IcEntry::published`) sits
        // OUTSIDE the rollback window: it moves only when an instant
        // completes, exactly like the engine's slot array. Were it inside, a
        // failed instant would leave the shadow and the array disagreeing and
        // the next completed instant would drop a real change.
        //
        // Completed instants change a slot (an inverter with a 20 ns delay
        // follows a switch). Then a zero-delay ring is closed by another
        // switch, with a 74hc74 counting its edges: that instant livelocks and
        // is rolled back. Then another instant completes and changes the same
        // slot again. The control run never closes the ring.
        //
        // 0=gnd, 1=vcc, 2=switch X com, 3=inverter X out, 4=ring com/1a,
        // 5=y1, 6=y2, 7=y3, 8=dump for every unused output.
        let wire = |mut d: Device, logic: &[(usize, usize)]| {
            for &(i, node) in logic {
                d.pins[2 + i] = pin(node);
            }
            d
        };
        let p = program(9, 16, vec![
            source(0, 1, 0, 5.0),
            spdt(1, 2, 0, 1, 0.0), // switch X: sel 0 selects gnd, sel 1 selects vcc.
            at_slot(ls04(2, 1, 0, [2, 3, 0, 8, 0, 8, 0, 8, 0, 8, 0, 8], [false; 12], 0.008, 20e-9), 0),
            spdt(3, 4, 0, 7, 0.0), // switch R: sel 1 closes the ring.
            at_slot(ls04(4, 1, 0, [4, 5, 5, 6, 6, 7, 0, 8, 0, 8, 0, 8], [false; 12], 0.008, 0.0), 6),
            at_slot(wire(w1d_ic(kinds::IC_74HC74, 5, 1, 0, 12, w1d_params(2, &[]), 0), &[(0, 1), (3, 1), (8, 1), (11, 1), (2, 6)]), 12),
        ]);
        let bits = |v: &[f64]| v.iter().map(|x| x.to_bits()).collect::<Vec<u64>>();
        let readout = |e: &Engine| (bits(e.digital_slots()), bits(e.trace()), bits(e.voltages()), e.time().to_bits());

        let run = |attempt_the_failing_instant: bool| {
            let mut e = Engine::load(&p).unwrap();
            e.trace_enable(true);
            // Completed instants: X selects vcc and the inverter's output
            // falls 20 ns later, then X selects gnd and it rises again. The
            // slot is HIGH going into the failing instant, so a shadow that
            // wrongly lost track of it would treat the next fall as no change.
            e.set_params(&[(1, 0, 1.0)]).unwrap();
            e.advance(e.time() + 1e-6).unwrap();
            assert_eq!(e.digital_slots()[0], 0.0, "the inverter's output fell: a slot changed in a completed instant");
            e.set_params(&[(1, 0, 0.0)]).unwrap();
            e.advance(e.time() + 1e-6).unwrap();
            assert_eq!(e.digital_slots()[0], 1.0, "and rose again");
            // X selects vcc again: the fall is queued for 20 ns from now, and
            // nothing has published it yet.
            e.set_params(&[(1, 0, 1.0)]).unwrap();
            if attempt_the_failing_instant {
                let before = readout(&e);
                let err = e.set_params(&[(3, 0, 1.0)]).unwrap_err();
                assert_eq!(err.code, crate::error::ERR_DELTA_LIVELOCK, "the closed ring never settles: {}", err.message);
                assert_eq!(before, readout(&e), "the failed instant left the slot array, trace, voltages and clock as they were");
            }
            // The first instant to complete after the failure is the one that
            // lands the fall. The engine's slot array must show it and the
            // trace record it: a shadow that had lost track of the HIGH the
            // slot holds would call this fall no change and drop it.
            e.advance(e.time() + 1e-6).unwrap();
            assert_eq!(e.digital_slots()[0], 0.0, "the slot fell in the first instant to complete after the failure");
            readout(&e)
        };
        let control = run(false);
        let with_failure = run(true);
        assert_eq!(control, with_failure, "slots, trace, voltages and time are bit-identical to a run that never attempted the failed instant");
        assert!(!control.1.is_empty(), "the trace recorded the two changes, so the comparison is not vacuous");
    }

    #[test]
    fn a_rejected_seed_memory_leaves_the_ic_state_and_the_journal_as_they_were() {
        // `Kernel::seed_memory` opens a rollback window, and the evaluator's
        // `seed_memory` saves the IC's pre-image before it decides whether to
        // accept. A rejection ends the window through `abandon_window`, which
        // rolls the evaluator back and clears the journal marks; nothing else
        // may be left changed or marked.
        let p = program(2, 20, vec![
            source(0, 1, 0, 5.0),
            w1d_ic(kinds::IC_74HC74, 1, 1, 0, 12, w1d_params(2, &[]), 0),
            at_slot(w1d_ic(kinds::IC_74LS189, 2, 1, 0, 14, w1d_params(5, &[]), 0), 4),
        ]);
        let (mut kernel, all_partitions, all_readers) = build(&p);
        kernel.settle(0.0, &all_partitions, &all_readers).unwrap();
        kernel.take_digital_writes();
        let before = state_dump(&kernel);
        let evaluations = kernel.evaluator().ic_evaluations();
        let clean = |k: &Kernel<PartitionedSolver, IcEvaluator>| {
            assert!(!k.evaluator().journaling && k.evaluator().journal.is_empty(), "the journal is closed and empty");
            assert!(k.evaluator().ics.iter().all(|e| !e.journaled), "no IC is left marked as journaled");
        };

        // A 74hc74 is not a memory: `save` has run for it by the time it is refused.
        match kernel.seed_memory(DeviceId(1), &[0.0; 16]) {
            Err(crate::kernel::SeedMemoryError::Rejected(msg)) => assert!(msg.contains("not a memory"), "{msg}"),
            other => panic!("expected a rejection, got {other:?}"),
        }
        assert_eq!(before, state_dump(&kernel));
        clean(&kernel);

        // A real 74ls189 given a nibble outside [0, 15]: also refused.
        assert!(matches!(kernel.seed_memory(DeviceId(2), &[16.0; 16]), Err(crate::kernel::SeedMemoryError::Rejected(_))));
        assert_eq!(before, state_dump(&kernel));
        clean(&kernel);
        assert!(kernel.take_digital_writes().is_empty(), "a rejected seed publishes nothing");
        assert_eq!(kernel.evaluator().ic_evaluations(), evaluations, "a rejection runs no delta cycle");

        // The next, valid seed still works, and this time the state changes and the journal closes again.
        kernel.seed_memory(DeviceId(2), &[3.0; 16]).unwrap();
        assert_ne!(before, state_dump(&kernel), "an accepted seed changes the memory");
        clean(&kernel);
    }

    fn kernel_validate(kernel: &Kernel<PartitionedSolver, IcEvaluator>) {
        kernel.solver().validate_params(&[(1, 0, 1.0)]).unwrap();
    }

    // ---- W1d: the dispatcher end to end, one of each new kind ---------------

    /// `device` with its digital slots starting at `base` (blob[0]).
    fn at_slot(mut device: Device, base: usize) -> Device {
        device.blob[0] = base as f64;
        device
    }

    #[test]
    fn a_program_holding_one_of_each_w1d_kind_publishes_each_familys_power_on_readout() {
        // Every logic pin ties to gnd and every device is powered from one
        // 5 V source, so every family evaluator is reached (not the
        // unpowered NaN branch). With every pin LOW: the 161's /clr clears
        // (count 0), the 173 holds its power-on 0, the 74hc74's /PRE and /CLR
        // are both asserted (Q = Q-bar = 1 on both flip-flops), the 189 is
        // selected in write mode showing mem[0] = 0xF inverted (all 0), and
        // the 28c16 is in read mode showing byte 0 of an all-zero image.
        let p = program(2, 25, vec![
            source(0, 1, 0, 5.0),
            at_slot(w1d_ic(kinds::IC_74LS161, 1, 1, 0, 14, w1d_params(4, &[]), 0), 0),
            at_slot(w1d_ic(kinds::IC_74LS173, 2, 1, 0, 14, w1d_params(4, &[]), 0), 5),
            at_slot(w1d_ic(kinds::IC_74HC74, 3, 1, 0, 12, w1d_params(2, &[]), 0), 9),
            at_slot(w1d_ic(kinds::IC_74LS189, 4, 1, 0, 14, w1d_params(5, &[]), 0), 13),
            at_slot(w1d_ic(kinds::IC_28C16, 5, 1, 0, 22, w1d_params(5, &[10e-3, 0.0]), 2048 / 4), 17),
        ]);
        let (mut kernel, all_partitions, all_readers) = build(&p);
        assert_eq!(all_readers.len(), 5, "every W1d kind must register as a reader, exactly like a W1c IC");
        kernel.settle(0.0, &all_partitions, &all_readers).unwrap();

        let mut slots = vec![f64::NAN; 25];
        for (_, slot, value) in kernel.take_digital_writes() {
            slots[slot] = value;
        }
        let expected = [
            0.0, 0.0, 0.0, 0.0, 0.0, // 161: count, qa..qd
            0.0, 0.0, 0.0, 0.0, // 173: q1..q4
            1.0, 1.0, 1.0, 1.0, // 74hc74: q1 q1_n q2 q2_n
            0.0, 0.0, 0.0, 0.0, // 189: /o1../o4
            0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, // 28c16: io0..io7
        ];
        assert_eq!(slots, expected);
        assert!(kernel.evaluator().ic_evaluations() >= 5.0, "settle must have evaluated every one of the 5 new readers at least once");
    }

    #[test]
    fn seed_memory_declines_a_non_189_kind_and_seeds_a_real_189() {
        let p = program(2, 20, vec![
            source(0, 1, 0, 5.0),
            w1d_ic(kinds::IC_74HC74, 1, 1, 0, 12, w1d_params(2, &[]), 0),
            at_slot(w1d_ic(kinds::IC_74LS189, 2, 1, 0, 14, w1d_params(5, &[]), 0), 4),
        ]);
        let (mut kernel, all_partitions, all_readers) = build(&p);
        kernel.settle(0.0, &all_partitions, &all_readers).unwrap();

        let wrong_kind = kernel.evaluator_mut().seed_memory(1, &[0.0; 16]).unwrap_err();
        assert!(wrong_kind.contains("not a memory"), "a 74hc74 must never reach digital::memory::seed: {wrong_kind}");
        assert!(kernel.evaluator_mut().seed_memory(2, &[16.0; 16]).is_err(), "a nibble outside [0, 15] must be refused");
        kernel.evaluator_mut().seed_memory(2, &[0.0; 16]).expect("a real 74ls189 must accept a valid seed");
    }

    #[test]
    fn take_eeprom_updates_returns_empty_with_no_dirty_eeprom() {
        let p = program(2, 20, vec![
            source(0, 1, 0, 5.0),
            w1d_ic(kinds::IC_28C16, 1, 1, 0, 22, w1d_params(5, &[10e-3, 0.0]), 2048 / 4),
        ]);
        let (mut kernel, all_partitions, all_readers) = build(&p);
        kernel.settle(0.0, &all_partitions, &all_readers).unwrap();

        let updates = kernel.evaluator_mut().take_eeprom_updates();
        assert!(updates.is_empty(), "no write has completed, so no EEPROM is dirty");
    }

    // ---- W1e follow-up, gap 2: a driver on a fixed node, its supply free ----
    //
    // The driver's own node is fixed, so `partition_of_node` gives it no
    // partition, yet its `1/R_out` stamp lands in whichever supply partition
    // is free. Every case loads through the real `Engine` and moves the
    // driver with a switch, so the only thing that can re-solve the supply at
    // the commit is the commit's own dirty mark. `io_max = 0` gives a constant
    // 50 ohm R_out, so every expected voltage is a linear hand solution.

    use crate::engine::Engine;

    const R_OUT: f64 = 50.0;

    /// Runs `engine`'s only pending change: `set_params` at the current
    /// instant, then to just before and to the commit, `delay` later, and
    /// returns the voltages of `nodes` at each.
    fn across_the_commit(engine: &mut Engine, triples: &[(u32, u32, f64)], delay: f64, nodes: &[usize]) -> (Vec<f64>, Vec<f64>) {
        let t0 = engine.time();
        engine.set_params(triples).unwrap();
        engine.advance(t0 + 0.5 * delay).unwrap();
        let before: Vec<f64> = nodes.iter().map(|&n| engine.voltages()[n]).collect();
        engine.advance(t0 + delay).unwrap();
        let at: Vec<f64> = nodes.iter().map(|&n| engine.voltages()[n]).collect();
        (before, at)
    }

    #[test]
    fn gap2_an_ic_output_on_a_fixed_node_moves_a_free_vcc_at_the_commit() {
        // 0=gnd, 1=5 V rail, 2=4.5 V source (1y wired to it), 3=vcc (1k from
        // the rail), 4=1a (spdt: sel 0 to gnd, 1 to the rail).
        let p = program(5, 6, vec![
            source(0, 1, 0, 5.0),
            source(1, 2, 0, 4.5),
            resistor(2, 1, 3, 1000.0),
            spdt(3, 4, 0, 1, 0.0),
            ls04(4, 3, 0, [4, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], [false; 12], 0.0, 20e-9),
        ]);
        let (s, rv, f) = (5.0, 1000.0, 4.5);
        // 1a LOW -> 1y HIGH: R_out from the 4.5 V source into vcc, in parallel
        // with the feed. 1a HIGH -> 1y LOW: R_out goes to gnd, vcc sees only the feed.
        let high = (s / rv + f / R_OUT) / (1.0 / rv + 1.0 / R_OUT);
        let mut engine = Engine::load(&p).unwrap();
        assert!((engine.voltages()[3] - high).abs() < 1e-6, "at load vcc = {}, hand solution {high}", engine.voltages()[3]);
        assert!((engine.currents()[1] - (high - f) / R_OUT).abs() < 1e-6, "the 4.5 V source absorbs what vcc sends back");

        let (before, at) = across_the_commit(&mut engine, &[(3, 0, 1.0)], 20e-9, &[3]);
        assert!((before[0] - high).abs() < 1e-6, "vcc must not move before the commit, got {}", before[0]);
        assert!((at[0] - s).abs() < 1e-6, "vcc = {} at the commit, hand solution {s}: the stamp left with 1y's HIGH", at[0]);
        assert!((engine.currents()[1] - (-f / R_OUT)).abs() < 1e-6, "the 4.5 V source now feeds 1y LOW into gnd: {}", engine.currents()[1]);

        let (_, back) = across_the_commit(&mut engine, &[(3, 0, 0.0)], 20e-9, &[3]);
        assert!((back[0] - high).abs() < 1e-6, "back to HIGH, vcc = {}, hand solution {high}", back[0]);
    }

    #[test]
    fn gap2_an_ic_output_on_a_fixed_node_moves_a_free_gnd_at_the_commit() {
        // vcc on the rail, gnd free (10 ohm to the datum): only 1y LOW stamps
        // into gnd's partition. 0=datum, 1=5 V rail, 2=1.5 V source, 3=IC
        // gnd, 4=1a.
        let p = program(5, 6, vec![
            source(0, 1, 0, 5.0),
            source(1, 2, 0, 1.5),
            resistor(2, 3, 0, 10.0),
            spdt(3, 4, 0, 1, 0.0),
            ls04(4, 1, 3, [4, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], [false; 12], 0.0, 20e-9),
        ]);
        let low_gnd = (1.5 / R_OUT) / (1.0 / 10.0 + 1.0 / R_OUT);
        let mut engine = Engine::load(&p).unwrap();
        assert!(engine.voltages()[3].abs() < 1e-6, "1y HIGH stamps into the rail, gnd sits at the datum");
        let (before, at) = across_the_commit(&mut engine, &[(3, 0, 1.0)], 20e-9, &[3]);
        assert!(before[0].abs() < 1e-6);
        assert!((at[0] - low_gnd).abs() < 1e-6, "gnd = {} at the commit, hand solution {low_gnd}", at[0]);
    }

    #[test]
    fn gap2_with_both_supplies_free_one_commit_re_solves_both_sides() {
        // vcc 10 ohm from the rail, gnd 10 ohm to the datum, 1y on the 1.5 V
        // source. HIGH loads vcc (4.4167 V, gnd 0); LOW loads gnd (5 V, 0.25 V).
        // The stamp leaves one supply and lands in the other in one commit.
        let p = program(6, 6, vec![
            source(0, 1, 0, 5.0),
            source(1, 2, 0, 1.5),
            resistor(2, 1, 3, 10.0),
            resistor(3, 4, 0, 10.0),
            spdt(4, 5, 0, 1, 0.0),
            ls04(5, 3, 4, [5, 2, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0], [false; 12], 0.0, 20e-9),
        ]);
        let pb = crate::partition::build(&p).unwrap();
        assert_eq!(pb.local_index[3].unwrap().0, pb.local_index[4].unwrap().0, "vcc and gnd share the partition the driver dirties");
        let high_vcc = (5.0 / 10.0 + 1.5 / R_OUT) / (1.0 / 10.0 + 1.0 / R_OUT);
        let low_gnd = (1.5 / R_OUT) / (1.0 / 10.0 + 1.0 / R_OUT);
        let mut engine = Engine::load(&p).unwrap();
        assert!((engine.voltages()[3] - high_vcc).abs() < 1e-6 && engine.voltages()[4].abs() < 1e-6);
        let (_, at) = across_the_commit(&mut engine, &[(4, 0, 1.0)], 20e-9, &[3, 4]);
        assert!((at[0] - 5.0).abs() < 1e-6, "vcc = {} at the commit, hand solution 5", at[0]);
        assert!((at[1] - low_gnd).abs() < 1e-6, "gnd = {} at the commit, hand solution {low_gnd}", at[1]);
    }

    /// An `ne555` with no catalog window (2-18 V), pins in the record's
    /// order, `logic` in TRIG/OUT/RST/CV/THR/DIS order, digital slot base 0.
    fn ne555_dev(ci: usize, vcc: usize, gnd: usize, logic: [usize; 6]) -> Device {
        let mut params = vec![0.0; ic_param::COUNT];
        params[ic_param::VCC_MIN] = 2.0;
        params[ic_param::VCC_MAX] = 18.0;
        params[ic_param::NOMINAL] = 5.0;
        let mut pins = vec![pin(vcc), pin(gnd)];
        pins.extend(logic.map(pin));
        Device { kind: kinds::NE555, component_index: ci, pins, params, blob: vec![0.0; 7] }
    }

    #[test]
    fn a_555_latch_that_flips_back_within_one_window_is_a_zero_delay_loop() {
        // NE555 point 11's evidence (ruling R49 (d)): reset, then set, inside
        // one rollback window. Not across windows, not after a latch due at
        // once (`new_latch_baseline`), and not outside a window (load
        // settling keeps the delta cap alone). 0=gnd, 1=vcc (5 V), 2=TRIG,
        // 3=THR, 4=OUT, 5=DIS.
        let p = program(6, 1, vec![source(0, 1, 0, 5.0), ne555_dev(1, 1, 0, [2, 4, 1, 0, 3, 5])]);
        let solver = PartitionedSolver::build(&p).expect("program must load");
        let mut kernel = Kernel::new(solver, IcEvaluator::new(Vec::new()));
        let mut ev = register(&mut kernel, &p);
        let reader = DeviceId(1);
        // THR past 2/3 resets; TRIG under 1/3 sets (TRIG beats THR).
        let reset = [0.0, 5.0, 2.0, 4.0, 0.0, 0.0];
        let set = [0.0, 5.0, 1.0, 4.0, 0.0, 0.0];
        let flip_back = |ev: &mut IcEvaluator, baseline: bool| {
            let w = ev.begin_instant();
            ev.evaluate(reader, 0.0, true, &reset);
            if baseline {
                ev.new_latch_baseline();
            }
            ev.evaluate(reader, 0.0, true, &set);
            let found = ev.zero_delay_loop();
            ev.end_instant(w);
            assert!(!ev.zero_delay_loop(), "the evidence ends with its window");
            found
        };
        assert!(flip_back(&mut ev, false), "reset then set in one window");
        assert!(!flip_back(&mut ev, true), "a latch due at once between them starts the evidence afresh");
        // One flip per window, back and forth: an astable's two thresholds.
        for v in [&reset, &set, &reset] {
            let w = ev.begin_instant();
            ev.evaluate(reader, 0.0, true, v);
            assert!(!ev.zero_delay_loop());
            ev.end_instant(w);
        }
        // A frozen pass writes no latch; outside a window nothing is kept.
        let w = ev.begin_instant();
        ev.evaluate(reader, 0.0, false, &set);
        ev.evaluate(reader, 0.0, true, &set);
        assert!(!ev.zero_delay_loop(), "a frozen pass is no flip");
        ev.rollback_instant(w);
        ev.evaluate(reader, 0.0, true, &set);
        ev.evaluate(reader, 0.0, true, &reset);
        assert!(!ev.zero_delay_loop(), "no window, no evidence");
    }

    #[test]
    fn a_zero_delay_hazard_into_a_555_settles_its_instant_rather_than_declining() {
        // A delta-cycle hazard, not a loop: one edge reaches a zero-delay
        // NAND by two paths of unequal depth (directly, and through a NAND
        // wired as an inverter), so its output glitches low for one delta.
        // The glitch is the 555's TRIG: the latch sets on it, and once the
        // glitch ends THR (on the supply) takes it back. The latch flips and
        // flips back within one instant, but another device (the NAND)
        // changed between the two flips, so its own output did not cause
        // them: the instant settles with the latch low, as classic's does.
        // 0=gnd, 1=vcc (5 V), 2=A (spdt: sel 0 gnd, 1 vcc), 3=inverted A,
        // 4=NAND(A, !A) = TRIG, 5=OUT, 6=DIS, 7 and 8 dump unused outputs.
        let mut gates = ls00(2, 1, 0, [2, 2, 3, 2, 3, 4, 0, 0, 7, 0, 0, 8], 0.0);
        gates.blob[0] = 1.0;
        let p = program(9, 5, vec![
            source(0, 1, 0, 5.0),
            spdt(1, 2, 0, 1, 0.0),
            gates,
            ne555_dev(3, 1, 0, [4, 5, 1, 0, 1, 6]),
        ]);
        let mut engine = Engine::load(&p).unwrap();
        assert_eq!(engine.digital_slots()[0], 0.0, "THR on the supply resets the latch at load, TRIG high");
        engine.set_params(&[(1, 0, 1.0)]).unwrap_or_else(|e| panic!("the hazard's instant declined: {} {}", e.code, e.message));
        assert_eq!(engine.digital_slots()[0], 0.0, "the glitch's set is taken back by THR at the same instant");
        assert!(engine.voltages()[4] > 5.0 / 3.0, "the NAND's output is high again: {}", engine.voltages()[4]);
    }

    #[test]
    fn gap2_a_555_out_on_a_fixed_node_moves_a_free_vcc_at_the_commit() {
        // 0=gnd, 1=5 V rail, 2=4.5 V source (OUT wired to it), 3=vcc (1k from
        // the rail), 4=TRIG and THR (spdt: sel 0 to gnd sets, 1 to the rail
        // resets), RST on the rail, CV and DIS on gnd. DIS on a free node
        // would join vcc's partition, and its own commit (LOW with the reset)
        // would re-solve vcc and hide a missing dirty mark on OUT's.
        // OUT stamps f/20 S to vcc and (1-f)/20 S to gnd with
        // f = 1 - min(0.5, 0.1/vS) HIGH and min(0.5, 0.1/vS) LOW (NE555 point
        // 7), and vS is vcc itself, so each vcc is the fixed point of
        // vcc = (S/Rv + g F) / (1/Rv + g + 1e-12), g = f/20.
        let p = program(5, 1, vec![
            source(0, 1, 0, 5.0),
            source(1, 2, 0, 4.5),
            resistor(2, 1, 3, 1000.0),
            spdt(3, 4, 0, 1, 0.0),
            ne555_dev(4, 3, 0, [4, 2, 1, 0, 4, 0]),
        ]);
        let vcc_with_out = |high: bool| {
            let mut n = 4.5f64;
            for _ in 0..200 {
                let f = if high { 1.0 - (0.1 / n).min(0.5) } else { (0.1 / n).min(0.5) };
                let g = f / 20.0;
                n = (5.0 / 1000.0 + g * 4.5) / (1.0 / 1000.0 + g + 1e-12);
            }
            n
        };
        let (high, low) = (vcc_with_out(true), vcc_with_out(false));
        assert!((high - low).abs() > 0.1, "the two states must differ for this to test anything: {high} vs {low}");

        let mut engine = Engine::load(&p).unwrap();
        assert_eq!(engine.digital_slots()[0], 1.0, "TRIG on gnd sets OUT HIGH at load");
        assert!((engine.voltages()[3] - high).abs() < 1e-4, "at load vcc = {}, hand solution {high}", engine.voltages()[3]);

        // THR above 2/3 vS resets the latch at once, and OUT follows it 500 ns
        // later: vcc moves there.
        let t0 = engine.time();
        engine.set_params(&[(3, 0, 1.0)]).unwrap();
        engine.advance(t0 + 499e-9).unwrap();
        assert_eq!(engine.digital_slots()[0], 0.0, "THR on the rail resets OUT LOW");
        assert!((engine.voltages()[3] - high).abs() < 1e-4, "vcc = {} before the commit, hand solution {high}", engine.voltages()[3]);
        engine.advance(t0 + 501e-9).unwrap();
        assert!((engine.voltages()[3] - low).abs() < 1e-4, "vcc = {} at the commit, hand solution {low}", engine.voltages()[3]);
    }
    // ---- on_settled visits only the ICs that changed -----------------------

    /// A 74ls04 with only `1a` and `1y` wired (`1a` on `a`, `1y` on `y`); every
    /// other input on gnd and every other output on `dump`.
    fn inverter(ci: usize, vcc: usize, a: usize, y: usize, dump: usize, delay: f64, slot_base: usize) -> Device {
        at_slot(ls04(ci, vcc, 0, [a, y, 0, dump, 0, dump, 0, dump, 0, dump, 0, dump], [false; 12], 0.008, delay), slot_base)
    }

    #[test]
    fn a_supply_that_leaves_its_power_window_blanks_a_combinational_ic_with_nothing_else_moving() {
        // Nothing evaluates a combinational IC into a slot change, and no
        // driver of it commits, when its supply collapses: the power verdict
        // flipping is the only thing that moves its slot, so it is the only
        // thing that can put the IC on the list `on_settled` re-derives.
        //
        // 0=gnd, 1=rail (5 V), 2=vcc (spdt: sel 0 to the rail, 1 to gnd),
        // 3=1a (gnd through a resistor), 4=1y, 5=dump.
        let p = program(6, 6, vec![
            source(0, 1, 0, 5.0),
            spdt(1, 2, 1, 0, 0.0),
            resistor(2, 3, 0, 1_000.0),
            inverter(3, 2, 3, 4, 5, 20e-9, 0),
        ]);
        let mut engine = Engine::load(&p).unwrap();
        assert_eq!(engine.digital_slots()[0], 1.0, "1a LOW, powered: 1y HIGH");

        engine.set_params(&[(1, 0, 1.0)]).unwrap();
        engine.advance(engine.time() + 1e-6).unwrap();
        assert!(engine.voltages()[2].abs() < 0.1, "vcc collapsed to {}", engine.voltages()[2]);
        assert!(engine.digital_slots()[0].is_nan(), "unpowered: the slot goes NaN, though no driver committed anything");

        engine.set_params(&[(1, 0, 0.0)]).unwrap();
        engine.advance(engine.time() + 1e-6).unwrap();
        assert_eq!(engine.digital_slots()[0], 1.0, "powered again: the committed level shows again");
    }

    // ---- the 74ls189's preload (coordinator ruling 2026-11-13) --------------
    //
    // One bench for every case. 0=gnd, 1=rail (5 V), 2=the chip's vcc (spdt 1:
    // sel 0 the rail, sel 1 gnd), 3=/we (spdt 2: sel 0 the rail, sel 1 gnd),
    // 4..7=/o1../o4, each with 10k to the rail. /cs is on gnd. The address
    // pins spell 5 and the data pins 9, so a /we pulse writes 9 at address 5.
    // The preload's word at address a is (7a + 3) mod 16, so address 5 holds
    // 6, the complement of 9.

    const RAM_ADDR: usize = 5;
    const RAM_WRITE: u8 = 9;

    fn ram_preload() -> [u8; 16] {
        std::array::from_fn(|a| ((7 * a + 3) & 0xF) as u8)
    }

    /// The bench, the 189 at device 3 with `preload` (when given) after its
    /// pin flags.
    fn ram_bench(preload: Option<[u8; 16]>) -> Program {
        let level = |high: bool| if high { 1 } else { 0 };
        let bit = |word: usize, k: usize| level((word >> k) & 1 == 1);
        // a0..a3 d1..d4 /cs /we | /o1../o4
        let logic = [bit(RAM_ADDR, 0), bit(RAM_ADDR, 1), bit(RAM_ADDR, 2), bit(RAM_ADDR, 3), bit(RAM_WRITE as usize, 0), bit(RAM_WRITE as usize, 1), bit(RAM_WRITE as usize, 2), bit(RAM_WRITE as usize, 3), 0, 3, 4, 5, 6, 7];
        let mut ram = w1d_ic(kinds::IC_74LS189, 3, 2, 0, 14, w1d_params(5, &[]), 0);
        for (i, &node) in logic.iter().enumerate() {
            ram.pins[2 + i] = pin(node);
        }
        if let Some(words) = preload {
            ram.blob.extend(words.iter().map(|&w| f64::from(w)));
        }
        let mut devices = vec![source(0, 1, 0, 5.0), spdt(1, 2, 1, 0, 0.0), spdt(2, 3, 1, 0, 0.0), ram];
        for k in 0..4 {
            devices.push(resistor(4 + k, 4 + k, 1, 10_000.0));
        }
        program(8, 4, devices)
    }

    /// The word the 189's four slots show, un-inverted (slot k is 1 when
    /// bit k of the word is 0), or `None` while they are NaN.
    fn ram_word(engine: &Engine) -> Option<u8> {
        let slots = &engine.digital_slots()[..4];
        if slots.iter().any(|s| s.is_nan()) {
            return None;
        }
        Some(slots.iter().enumerate().fold(0u8, |w, (k, &s)| if s == 0.0 { w | 1 << k } else { w }))
    }

    /// The word on the four /O nets (nodes 4..7, each a 10k pull-up the chip
    /// pulls down for a 1), read from the solved voltages rather than the
    /// slots: what a circuit connected to the chip sees.
    fn ram_net_word(engine: &Engine) -> Option<u8> {
        let v = &engine.voltages()[4..8];
        if v.iter().any(|x| x.is_nan() || (*x > 1.0 && *x < 3.0)) {
            return None;
        }
        Some(v.iter().enumerate().fold(0u8, |w, (k, &x)| if x < 1.0 { w | 1 << k } else { w }))
    }

    /// Sets param 0 of `device` (a switch's `sel`) and runs 1 us on.
    fn flip(engine: &mut Engine, device: u32, sel: f64) {
        engine.set_params(&[(device, 0, sel)]).unwrap();
        engine.advance(engine.time() + 1e-6).unwrap();
    }

    /// One /we pulse: LOW, then HIGH, whose trailing edge writes.
    fn write_pulse(engine: &mut Engine) {
        flip(engine, 2, 1.0);
        flip(engine, 2, 0.0);
    }

    #[test]
    fn a_189_with_a_preload_shows_it_from_load() {
        // Address 5 of the preload is 6: read at load, with no seed call.
        let engine = Engine::load(&ram_bench(Some(ram_preload()))).unwrap();
        assert_eq!(ram_word(&engine), Some(ram_preload()[RAM_ADDR]));
        assert_eq!(ram_preload()[RAM_ADDR], 6, "the bench's own arithmetic: (7 * 5 + 3) mod 16");
    }

    #[test]
    fn a_189_with_no_preload_shows_the_blank_word_from_load() {
        // Memories point 2: mem[0..15] = 0xF, as before the field existed.
        let engine = Engine::load(&ram_bench(None)).unwrap();
        assert_eq!(ram_word(&engine), Some(0xF));
    }

    #[test]
    fn a_write_replaces_a_189s_preloaded_word() {
        let mut engine = Engine::load(&ram_bench(Some(ram_preload()))).unwrap();
        write_pulse(&mut engine);
        // D = 9 at address 5 on /we's rise: the live word is 9, not the 6 it loaded with.
        assert_eq!(ram_word(&engine), Some(RAM_WRITE));
    }

    #[test]
    fn a_189_with_a_preload_holds_it_again_after_an_outage_and_the_write_is_gone() {
        let mut engine = Engine::load(&ram_bench(Some(ram_preload()))).unwrap();
        write_pulse(&mut engine);
        assert_eq!(ram_word(&engine), Some(RAM_WRITE));
        flip(&mut engine, 1, 1.0);
        assert!(engine.voltages()[2].abs() < 0.1, "vcc collapsed to {}", engine.voltages()[2]);
        assert_eq!(ram_word(&engine), None, "unpowered: every slot NaN");
        flip(&mut engine, 1, 0.0);
        // /we stayed HIGH through the outage, so nothing was written again:
        // the word is the preloaded 6, and the 9 is gone.
        assert_eq!(ram_word(&engine), Some(ram_preload()[RAM_ADDR]));
    }

    const ROM_ADDR: usize = 0x2A5;
    const ROM_DATA: usize = 0x5A;

    /// EDGEIC5: a 28C16 (device 3, tWC 0.5 ms) on node 2, whose supply an
    /// spdt switches (device 1: sel 0 to the 5 V rail, 1 to ground), its /WE
    /// on node 3 from another (device 2: sel 0 HIGH, 1 LOW), /CE LOW, /OE
    /// HIGH, the address and data tied to the rail or ground.
    fn rom_bench() -> Program {
        let level = |word: usize, k: usize| if (word >> k) & 1 == 1 { 1 } else { 0 };
        let mut logic: Vec<usize> = (0..11).map(|k| level(ROM_ADDR, k)).collect();
        logic.extend([1, 0, 3]); // /oe /ce /we
        logic.extend((0..8).map(|k| level(ROM_DATA, k)));
        let mut rom = w1d_ic(kinds::IC_28C16, 3, 2, 0, 22, w1d_params(5, &[0.5e-3, 0.0]), 2048 / 4);
        for (i, &node) in logic.iter().enumerate() {
            rom.pins[2 + i] = pin(node);
        }
        program(4, 8, vec![source(0, 1, 0, 5.0), spdt(1, 2, 1, 0, 0.0), spdt(2, 3, 1, 0, 0.0), rom])
    }

    /// The byte at `ROM_ADDR` of the first published image, if a write completed.
    fn rom_written(engine: &mut Engine) -> Option<u8> {
        let out = engine.take_eeprom_updates();
        if out.is_empty() {
            return None;
        }
        let word = out[2 + ROM_ADDR / 4] as u32;
        Some((word >> (8 * (ROM_ADDR % 4))) as u8)
    }

    #[test]
    fn an_eeprom_write_pulse_ends_a_write_with_the_supply_up() {
        // The control for the next test: the same pulse with no outage writes.
        let mut engine = Engine::load(&rom_bench()).unwrap();
        engine.advance(6e-3).unwrap();
        flip(&mut engine, 2, 1.0);
        flip(&mut engine, 2, 0.0);
        engine.advance(engine.time() + 1e-3).unwrap();
        assert_eq!(rom_written(&mut engine), Some(ROM_DATA as u8));
    }

    #[test]
    fn an_eeprom_ignores_a_we_that_rose_while_its_supply_was_below_3v8() {
        // AT28C16 doc 0540B p.2 / AT28C256 doc 0006M sec 4.6.1: below 3.8 V
        // (typ) the write function is inhibited. /WE falls with the supply
        // up, the supply drops to 0 V, /WE rises, the supply comes back with
        // /WE HIGH: no write, where a frozen edge history saw one at the
        // power-up.
        let mut engine = Engine::load(&rom_bench()).unwrap();
        engine.advance(6e-3).unwrap();
        flip(&mut engine, 2, 1.0);
        flip(&mut engine, 1, 1.0);
        assert!(engine.voltages()[2].abs() < 0.1, "vcc collapsed to {}", engine.voltages()[2]);
        flip(&mut engine, 2, 0.0);
        flip(&mut engine, 1, 0.0);
        engine.advance(engine.time() + 1e-3).unwrap();
        assert_eq!(rom_written(&mut engine), None, "the /WE edge came with VCC below 3.8 V");
    }

    #[test]
    fn an_eeprom_accepts_no_write_in_the_5_ms_after_power_on() {
        // AT28C16 doc 0540B p.2 (b) / AT28C256 doc 0006M sec 4.6.1 (b): once
        // VCC has reached 3.8 V the device times out 5 ms (typ) before
        // allowing a write (EDGEIC5). A pulse at 4.9 ms is ignored.
        let mut engine = Engine::load(&rom_bench()).unwrap();
        engine.advance(4.9e-3).unwrap();
        flip(&mut engine, 2, 1.0);
        flip(&mut engine, 2, 0.0);
        engine.advance(engine.time() + 1e-3).unwrap();
        assert_eq!(rom_written(&mut engine), None, "a write 4.9 ms after power-on");
    }

    #[test]
    fn an_eeprom_s_power_on_delay_runs_again_when_its_supply_comes_back() {
        // Down to 0 V at 6 ms, back up: a pulse 1 ms later is ignored, one
        // 6 ms later writes.
        let mut engine = Engine::load(&rom_bench()).unwrap();
        engine.advance(6e-3).unwrap();
        flip(&mut engine, 1, 1.0);
        flip(&mut engine, 1, 0.0);
        engine.advance(engine.time() + 1e-3).unwrap();
        flip(&mut engine, 2, 1.0);
        flip(&mut engine, 2, 0.0);
        engine.advance(engine.time() + 1e-3).unwrap();
        assert_eq!(rom_written(&mut engine), None, "a write 1 ms after the supply came back");
        engine.advance(engine.time() + 5e-3).unwrap();
        flip(&mut engine, 2, 1.0);
        flip(&mut engine, 2, 0.0);
        engine.advance(engine.time() + 1e-3).unwrap();
        assert_eq!(rom_written(&mut engine), Some(ROM_DATA as u8));
    }

    #[test]
    fn a_189_with_no_preload_forgets_a_written_word_through_an_outage() {
        // MEMLOSS1 (classic 8f120b00): an outage below the 189's forget
        // level (2.5 V) powers it up afresh; with no preload every word is
        // 0xF again, so the written word is lost.
        let mut engine = Engine::load(&ram_bench(None)).unwrap();
        write_pulse(&mut engine);
        assert_eq!(ram_word(&engine), Some(RAM_WRITE));
        flip(&mut engine, 1, 1.0);
        assert_eq!(ram_word(&engine), None);
        flip(&mut engine, 1, 0.0);
        assert_eq!(ram_word(&engine), Some(0xF));
    }

    #[test]
    fn a_seed_replaces_the_live_words_and_an_outage_brings_the_preload_back() {
        // bo_engine_seed_memory writes the live nibbles only: it is a write,
        // not a new preload.
        let mut engine = Engine::load(&ram_bench(Some(ram_preload()))).unwrap();
        engine.seed_memory(3, &[1.0; 16]).unwrap();
        assert_eq!(ram_word(&engine), Some(1));
        flip(&mut engine, 1, 1.0);
        flip(&mut engine, 1, 0.0);
        assert_eq!(ram_word(&engine), Some(ram_preload()[RAM_ADDR]));
    }

    #[test]
    fn a_carried_189_keeps_its_live_word_and_a_cold_one_starts_from_the_preload() {
        // A reload that keeps the chip: the carry seeds the written 9 before
        // the settle, whose first pass evaluates every IC before any supply
        // is solved (each reads unpowered there). That pass is frozen (no
        // edges), so it must not count as a power loss.
        let p = ram_bench(Some(ram_preload()));
        let mut engine = Engine::load(&p).unwrap();
        write_pulse(&mut engine);
        let t = engine.time();
        let carry = engine.carry_take().unwrap().to_vec();
        let reload = |carry: &[f64]| {
            let mut q = p.clone();
            q.options.start_time = t;
            q.carry = carry.to_vec();
            Engine::load(&q).unwrap()
        };
        assert_eq!(ram_word(&reload(&carry)), Some(RAM_WRITE), "carried: the live word");
        assert_eq!(ram_word(&reload(&[])), Some(ram_preload()[RAM_ADDR]), "cold: the preload");
    }

    #[test]
    fn a_reload_that_cuts_the_supply_takes_the_power_loss_at_the_load() {
        // Classic takes it at the load that leaves the chip unpowered, so a
        // reload that powers it again, with no live pass between, reads the
        // preload at once. The 9 was written, the first reload cuts vcc (the
        // chip's own spdt on gnd), the second restores it.
        let p = ram_bench(Some(ram_preload()));
        let mut engine = Engine::load(&p).unwrap();
        write_pulse(&mut engine);
        assert_eq!(ram_word(&engine), Some(RAM_WRITE));
        let reload = |engine: &mut Engine, vcc_sel: f64| {
            let t = engine.time();
            let carry = engine.carry_take().unwrap().to_vec();
            let mut q = p.clone();
            q.devices[1].params[0] = vcc_sel;
            q.options.start_time = t;
            q.carry = carry;
            *engine = Engine::load(&q).unwrap();
        };
        reload(&mut engine, 1.0);
        assert_eq!(ram_word(&engine), None, "unpowered at the first reload: every slot NaN");
        reload(&mut engine, 0.0);
        assert_eq!(ram_word(&engine), Some(ram_preload()[RAM_ADDR]), "powered again: the preload, not the 9");
        assert_eq!(ram_net_word(&engine), Some(ram_preload()[RAM_ADDR]), "and on the nets at the load, as classic reads it");
        engine.advance(engine.time() + 1e-6).unwrap();
        assert_eq!(ram_net_word(&engine), Some(ram_preload()[RAM_ADDR]), "and still after a live pass");
    }

    #[test]
    fn a_reload_that_keeps_the_supply_keeps_the_written_word() {
        let p = ram_bench(Some(ram_preload()));
        let mut engine = Engine::load(&p).unwrap();
        write_pulse(&mut engine);
        let t = engine.time();
        let mut q = p.clone();
        q.options.start_time = t;
        q.carry = engine.carry_take().unwrap().to_vec();
        assert_eq!(ram_word(&Engine::load(&q).unwrap()), Some(RAM_WRITE));
    }

    #[test]
    fn a_snapshot_from_before_an_outage_brings_back_the_written_word_and_still_knows_the_preload() {
        // The preload sits in the 189's state beside the live words, so a
        // snapshot holds both: restoring one taken before an outage brings
        // the written word back, and the next outage clears it again.
        let mut engine = Engine::load(&ram_bench(Some(ram_preload()))).unwrap();
        write_pulse(&mut engine);
        let before = engine.snapshot();
        flip(&mut engine, 1, 1.0);
        flip(&mut engine, 1, 0.0);
        assert_eq!(ram_word(&engine), Some(ram_preload()[RAM_ADDR]));
        engine.restore(&before);
        assert_eq!(ram_word(&engine), Some(RAM_WRITE), "the snapshot holds the live word");
        flip(&mut engine, 1, 1.0);
        flip(&mut engine, 1, 0.0);
        assert_eq!(ram_word(&engine), Some(ram_preload()[RAM_ADDR]), "and still knows the preload");
    }

    #[test]
    fn a_counters_readout_follows_its_clock_edges_after_load() {
        // A family IC's slots change only by evaluation, so an evaluation is
        // what puts it on the list `on_settled` re-derives. A 161 counting
        // edges from a switch, its enables and clear/load released on the rail.
        //
        // 0=gnd, 1=rail, 2=clock (spdt: sel 0 to gnd, 1 to the rail).
        let wire = |mut d: Device, logic: &[(usize, usize)]| {
            for &(i, node) in logic {
                d.pins[2 + i] = pin(node);
            }
            d
        };
        let p = program(3, 5, vec![
            source(0, 1, 0, 5.0),
            spdt(1, 2, 0, 1, 0.0),
            wire(w1d_ic(kinds::IC_74LS161, 2, 1, 0, 14, w1d_params(4, &[]), 0), &[(0, 1), (1, 2), (2, 1), (3, 1), (4, 1)]),
        ]);
        let mut engine = Engine::load(&p).unwrap();
        assert_eq!(engine.digital_slots()[0], 0.0);
        for expected in 1..=3 {
            engine.set_params(&[(1, 0, 1.0)]).unwrap();
            engine.advance(engine.time() + 1e-6).unwrap();
            assert_eq!(engine.digital_slots()[0], expected as f64, "the rising edge counted");
            engine.set_params(&[(1, 0, 0.0)]).unwrap();
            engine.advance(engine.time() + 1e-6).unwrap();
            assert_eq!(engine.digital_slots()[0], expected as f64, "the falling edge holds it");
        }
    }

    /// CD4017C: a powered cd4017 on a 5 V rail, every logic pin on its own node
    /// (`2 + i`: `clk` node 2, `clkinh` node 3, `reset` node 4), with the
    /// catalog's CMOS thresholds and Schmitt pair (2.9 and 1.9, the CD40106B
    /// stand-in).
    fn cd4017_program() -> Program {
        let mut params = w1d_params(3, &[]);
        params[ic_param::VCC_MIN] = 3.0;
        params[ic_param::VCC_MAX] = 15.0;
        params[ic_param::FAM_FLAGS] = kinds::FAM_CMOS_RATIO as f64;
        params[ic_param::VIL_FIXED] = 0.0;
        params[ic_param::VIH_FIXED] = 0.0;
        params[ic_param::SCHMITT] = 1.0;
        params[ic_param::VT_PLUS] = 2.9;
        params[ic_param::VT_MINUS] = 1.9;
        let mut device = w1d_ic(kinds::IC_CD4017, 1, 1, 0, 14, params, 0);
        for i in 0..14 {
            device.pins[2 + i] = pin(2 + i);
        }
        // `clkinh` and `reset` in their plain dead band are coin flips keyed by their dead
        // hashes: pick keys that read LOW, so the tests see the read rule and not the coin.
        let low = (0u32..).find(|&h| !digital::floating::floating_high(h, 1e-6, false)).unwrap();
        device.pins[3].dead_hash = low;
        device.pins[4].dead_hash = low;
        program(16, 12, vec![source(0, 1, 0, 5.0), device])
    }

    fn cd4017_state(evaluator: &IcEvaluator) -> digital::counters::Cd4017State {
        match &evaluator.ics[0].family {
            Family::Sequential(digital::sequential::SeqState::Cd4017(st)) => *st,
            other => panic!("not a cd4017: {other:?}"),
        }
    }

    #[test]
    fn the_cd4017_reads_clk_through_its_schmitt_holding_last_clk_and_every_other_pin_plainly() {
        let (mut kernel, ..) = build(&cd4017_program());
        let evaluator = kernel.evaluator_mut();
        let reader = evaluator.reader_ids()[0];
        let mut volts = vec![0.0; 16];
        volts[1] = 5.0;
        let mut now = 0.0;
        let mut requests = Vec::new();
        let mut eval = |evaluator: &mut IcEvaluator, volts: &[f64]| {
            now += 1e-6;
            requests.clear();
            evaluator.evaluate_impl(reader, now, true, volts, &[], None, &mut requests);
            cd4017_state(evaluator)
        };
        let st = eval(evaluator, &volts);
        assert!(!st.last_clk && st.count == 0);
        // 2.7 V and 3.0 V are both inside the plain dead band (1.5 .. 3.5 V); only the
        // second is past v_t_plus.
        volts[2] = 2.7;
        assert!(!eval(evaluator, &volts).last_clk, "low into the band: still low");
        volts[2] = 3.0;
        let st = eval(evaluator, &volts);
        assert!(st.last_clk && st.count == 1, "past v_t_plus: high, and the rise counted");
        // Back into the band from above holds high, so a second climb counts nothing.
        volts[2] = 2.0;
        assert!(eval(evaluator, &volts).last_clk, "high into the band: still high");
        volts[2] = 3.0;
        assert_eq!(eval(evaluator, &volts).count, 1, "no fall below v_t_minus, so no second rise");
        volts[2] = 1.8;
        assert!(!eval(evaluator, &volts).last_clk, "below v_t_minus: low");
        volts[2] = 3.0;
        assert_eq!(eval(evaluator, &volts).count, 2, "a second rise");
        // `clkinh` and `reset` are no Schmitt inputs: 3 V is past the pair but inside their plain band.
        volts[2] = 0.0;
        eval(evaluator, &volts);
        volts[3] = 3.0;
        volts[2] = 3.0;
        assert_eq!(eval(evaluator, &volts).count, 3, "3 V on clkinh does not inhibit");
        volts[4] = 3.0;
        assert_eq!(eval(evaluator, &volts).count, 3, "3 V on reset is not a reset");
        volts[4] = 4.0;
        assert_eq!(eval(evaluator, &volts).count, 0, "4 V is");
    }

    /// A powered cd4060 on a 5 V rail, every logic pin on its own node
    /// (`2 + i`: `clk_in` is node 2, `reset` node 3), with the catalog's CMOS
    /// thresholds (0.3 and 0.7 of the supply) and Schmitt pair (2.75 and 2.25).
    fn cd4060_program() -> Program {
        let mut params = w1d_params(3, &[]);
        params[ic_param::VCC_MIN] = 3.0;
        params[ic_param::VCC_MAX] = 15.0;
        params[ic_param::FAM_FLAGS] = kinds::FAM_CMOS_RATIO as f64;
        params[ic_param::VIL_FIXED] = 0.0;
        params[ic_param::VIH_FIXED] = 0.0;
        params[ic_param::SCHMITT] = 1.0;
        params[ic_param::VT_PLUS] = 2.75;
        params[ic_param::VT_MINUS] = 2.25;
        let mut device = w1d_ic(kinds::IC_CD4060, 1, 1, 0, 14, params, 0);
        for i in 0..14 {
            device.pins[2 + i] = pin(2 + i);
        }
        // `reset` in its plain dead band is a coin flip keyed by its dead hash: pick a key
        // that reads LOW, so what the tests see is the read rule and not the coin.
        device.pins[3].dead_hash = (0u32..).find(|&h| !digital::floating::floating_high(h, 1e-6, false)).unwrap();
        program(16, 13, vec![source(0, 1, 0, 5.0), device])
    }

    fn cd4060_state(evaluator: &IcEvaluator) -> digital::counters::Cd4060State {
        match &evaluator.ics[0].family {
            Family::Sequential(digital::sequential::SeqState::Cd4060(st)) => *st,
            other => panic!("not a cd4060: {other:?}"),
        }
    }

    #[test]
    fn the_cd4060_reads_clk_in_through_a_hysteresis_state_and_every_other_pin_plainly() {
        let (mut kernel, ..) = build(&cd4060_program());
        let evaluator = kernel.evaluator_mut();
        let reader = evaluator.reader_ids()[0];
        let mut volts = vec![0.0; 16];
        volts[1] = 5.0;
        let mut now = 0.0;
        let mut requests = Vec::new();
        let mut eval = |evaluator: &mut IcEvaluator, volts: &[f64]| {
            now += 1e-6;
            requests.clear();
            evaluator.evaluate_impl(reader, now, true, volts, &[], None, &mut requests);
            cd4060_state(evaluator)
        };
        let st = eval(evaluator, &volts);
        assert!(!st.schmitt && st.count == 0);
        // Inside the band (2.25 .. 2.75 V) the level holds whichever side it came from.
        volts[2] = 2.5;
        assert!(!eval(evaluator, &volts).schmitt, "low into the band: still low");
        volts[2] = 3.0;
        let st = eval(evaluator, &volts);
        assert!(st.schmitt && st.last_clk, "past v_t_plus: high");
        volts[2] = 2.5;
        let st = eval(evaluator, &volts);
        assert!(st.schmitt && st.last_clk && st.count == 0, "high into the band: still high, and no falling edge yet");
        volts[2] = 2.0;
        let st = eval(evaluator, &volts);
        assert!(!st.schmitt && !st.last_clk && st.count == 1, "below v_t_minus: low, and the falling edge counted");
        // `reset` is no Schmitt input: 3 V is above the Schmitt pair but inside the plain dead band (1.5 .. 3.5 V).
        volts[3] = 3.0;
        assert_eq!(eval(evaluator, &volts).count, 1, "3 V on reset is not a reset");
        volts[3] = 4.0;
        assert_eq!(eval(evaluator, &volts).count, 0, "4 V is");
    }

    #[test]
    fn the_cd4060s_hysteresis_state_rolls_back_with_its_window() {
        let (mut kernel, ..) = build(&cd4060_program());
        let evaluator = kernel.evaluator_mut();
        let reader = evaluator.reader_ids()[0];
        let mut volts = vec![0.0; 16];
        volts[1] = 5.0;
        let mut requests = Vec::new();
        evaluator.evaluate_impl(reader, 1e-6, true, &volts, &[], None, &mut requests);
        assert!(!cd4060_state(evaluator).schmitt);
        let before = ic_state(evaluator, 0);

        evaluator.begin_instant();
        volts[2] = 3.0;
        evaluator.evaluate_impl(reader, 2e-6, true, &volts, &[], None, &mut requests);
        assert!(cd4060_state(evaluator).schmitt, "the window moved it");
        // 2.5 V is in the band, so a rolled-back state that kept the level would read high here.
        evaluator.rollback_instant(Box::new(()));
        assert!(!cd4060_state(evaluator).schmitt, "the pre-image is back");
        assert_eq!(before, ic_state(evaluator, 0));
        volts[2] = 2.5;
        evaluator.evaluate_impl(reader, 3e-6, true, &volts, &[], None, &mut requests);
        assert!(!cd4060_state(evaluator).schmitt, "and a read in the band holds the restored LOW");
    }

    #[test]
    fn the_writes_of_one_instant_come_out_in_ic_order_whatever_order_the_commits_landed() {
        // Two inverters fall at the same instant, the second one's request
        // queued first (a longer delay, started earlier), so the commits apply
        // second-IC-first. `on_settled` must still return the writes the way a
        // scan over the ICs in order does: the first IC's slot, then the
        // second's.
        //
        // 0=gnd, 1=rail, 2=A's input (spdt), 3=A's output, 4=B's input (spdt),
        // 5=B's output, 6=dump. A falls 10 ns after its input rises, B 20 ns.
        let p = program(7, 12, vec![
            source(0, 1, 0, 5.0),
            spdt(1, 2, 0, 1, 0.0),
            spdt(2, 4, 0, 1, 0.0),
            inverter(3, 1, 2, 3, 6, 10e-9, 0),
            inverter(4, 1, 4, 5, 6, 20e-9, 6),
        ]);
        let (mut kernel, all_partitions, all_readers) = build(&p);
        kernel.settle(0.0, &all_partitions, &all_readers).unwrap();
        kernel.take_digital_writes();

        kernel.solver().validate_params(&[(2, 0, 1.0)]).unwrap();
        kernel.apply_params_as_event(&[(2, 0, 1.0)]).unwrap();
        kernel.advance(10e-9).unwrap();
        kernel.solver().validate_params(&[(1, 0, 1.0)]).unwrap();
        kernel.apply_params_as_event(&[(1, 0, 1.0)]).unwrap();
        kernel.take_digital_writes();
        kernel.advance(20e-9).unwrap();
        let writes = kernel.take_digital_writes();
        let at_20ns: Vec<(usize, f64)> = writes.iter().filter(|w| w.0 == 20e-9).map(|w| (w.1, w.2)).collect();
        assert_eq!(at_20ns, vec![(0, 0.0), (6, 0.0)], "A's 1y (slot 0) then B's 1y (slot 6), both fallen: {writes:?}");
    }

    #[test]
    fn a_quiet_instant_looks_at_no_ic_and_a_commit_looks_at_only_the_ic_it_moved() {
        // Three independent inverters, one switch on the first. Nothing
        // commits at the instant the switch moves (the output is 20 ns away)
        // and the settled instant 20 ns later commits one output, so one IC
        // is looked at over the whole run and the others never.
        //
        // 0=gnd, 1=rail, 2=switch, 3=first 1y, 4=second 1a, 5=second 1y,
        // 6=third 1a, 7=third 1y, 8=dump.
        let p = program(9, 18, vec![
            source(0, 1, 0, 5.0),
            spdt(1, 2, 0, 1, 0.0),
            inverter(2, 1, 2, 3, 8, 20e-9, 0),
            inverter(3, 1, 4, 5, 8, 20e-9, 6),
            inverter(4, 1, 6, 7, 8, 20e-9, 12),
        ]);
        let (mut kernel, all_partitions, all_readers) = build(&p);
        kernel.settle(0.0, &all_partitions, &all_readers).unwrap();
        kernel.take_digital_writes();
        assert_eq!(kernel.evaluator().visited, 0, "the first publish is the one that looks at everything, and is not counted");

        kernel.solver().validate_params(&[(1, 0, 1.0)]).unwrap();
        kernel.apply_params_as_event(&[(1, 0, 1.0)]).unwrap();
        assert_eq!(kernel.evaluator().visited, 0, "the switch moved, nothing committed");
        assert!(kernel.take_digital_writes().is_empty());

        kernel.advance(40e-9).unwrap();
        assert_eq!(kernel.evaluator().visited, 1, "one commit, one IC looked at");
        let writes = kernel.take_digital_writes();
        assert_eq!(writes.iter().map(|w| (w.1, w.2)).collect::<Vec<_>>(), vec![(0, 0.0)], "only the first inverter's 1y changed");
        assert!(kernel.evaluator().dirty.is_empty() && kernel.evaluator().ics.iter().all(|e| !e.dirty), "the list is consumed");

        kernel.advance(80e-9).unwrap();
        assert_eq!(kernel.evaluator().visited, 1, "a quiet stretch looks at nothing");
    }
    // ---- the journal's pre-image, one IC of every family --------------------

    /// Program with one IC of every kind that has its own evaluator state — a
    /// Schmitt inverter, a plain inverter, the three registers, the RAM, an
    /// EEPROM and a 555 — each logic pin on a node of its own so a test can
    /// set every read by hand, all supplied from node 1 (5 V) and node 0.
    fn one_of_every_family() -> (Program, usize) {
        // Returns the program and the node of the 555's first logic pin (TRIG;
        // RST and THR follow at +2 and +4).
        let mut next_node = 2;
        let mut fresh = |count: usize| -> Vec<usize> {
            let nodes: Vec<usize> = (next_node..next_node + count).collect();
            next_node += count;
            nodes
        };
        let mut next_slot = 0;
        let mut slots = |count: usize| {
            let base = next_slot;
            next_slot += count;
            base
        };
        let own_pins = |mut d: Device, nodes: Vec<usize>| {
            for (i, node) in nodes.into_iter().enumerate() {
                d.pins[2 + i] = pin(node);
            }
            d
        };
        let mut devices = vec![source(0, 1, 0, 5.0)];
        let ls04_nodes = fresh(12);
        devices.push(at_slot(ls04(1, 1, 0, ls04_nodes.try_into().unwrap(), [false; 12], 0.008, 20e-9), slots(6)));
        let hc14_nodes = fresh(12);
        let mut hc14 = ls04(2, 1, 0, hc14_nodes.try_into().unwrap(), [false; 12], 0.02, 15e-9);
        hc14.kind = kinds::IC_74HC14;
        hc14.params[ic_param::SCHMITT] = 1.0;
        hc14.params[ic_param::VT_PLUS] = 2.7;
        hc14.params[ic_param::VT_MINUS] = 1.6;
        devices.push(at_slot(hc14, slots(6)));
        devices.push(at_slot(own_pins(w1d_ic(kinds::IC_74LS161, 3, 1, 0, 14, w1d_params(4, &[]), 0), fresh(14)), slots(5)));
        devices.push(at_slot(own_pins(w1d_ic(kinds::IC_74LS173, 4, 1, 0, 14, w1d_params(4, &[]), 0), fresh(14)), slots(4)));
        devices.push(at_slot(own_pins(w1d_ic(kinds::IC_74HC74, 5, 1, 0, 12, w1d_params(2, &[]), 0), fresh(12)), slots(4)));
        devices.push(at_slot(own_pins(w1d_ic(kinds::IC_74LS189, 6, 1, 0, 14, w1d_params(5, &[]), 0), fresh(14)), slots(4)));
        devices.push(at_slot(own_pins(w1d_ic(kinds::IC_28C16, 7, 1, 0, 22, w1d_params(5, &[10e-3, 0.0]), 2048 / 4), fresh(22)), slots(8)));
        let ne555_nodes = fresh(6);
        let first_555_node = ne555_nodes[0];
        let mut ne555 = ne555_dev(8, 1, 0, ne555_nodes.try_into().unwrap());
        ne555.blob[0] = slots(1) as f64;
        devices.push(ne555);
        (program(next_node, next_slot, devices), first_555_node)
    }

    /// The evaluator state one IC's rollback has to restore.
    fn ic_state(evaluator: &IcEvaluator, at: usize) -> String {
        let e = &evaluator.ics[at];
        format!("{:?}", (&e.family, &e.last_reads, &e.family_slots))
    }

    /// P0-IC: each W1h register's state rolls back with the instant that wrote it. For every kind, a live evaluation brings
    /// the chip to a state worth keeping, a window opens, a second evaluation moves the state (a clock edge with data high,
    /// a clear, a latch), and the rollback must give the family state, the last reads and the slots back as they were.
    #[test]
    fn every_w1h_registers_state_rolls_back_with_its_window() {
        // (kind, delay pairs, the sequence of logic-pin sets (indices HIGH) that bring the chip to a state worth keeping, then
        // the set the window evaluates). Each window moves a state that is NOT its power-on one, so a rollback that restores
        // a zeroed state is told from the real pre-image.
        let cases: [(u32, usize, &[&[usize]], &[usize]); 5] = [
            (kinds::IC_74HC595, 5, &[&[], &[4, 1, 0], &[4]], &[4, 1]),         // shift 1 and latch 1; SRCLK rises again: shift 3
            (kinds::IC_74HC165, 3, &[&[], &[0, 3], &[0, 3, 1], &[0, 3]], &[0, 3, 1]), // ds shifted in once; again
            (kinds::IC_CD4017, 3, &[&[], &[0], &[]], &[0]),                     // count 1, then 2
            (kinds::IC_CD4060, 3, &[&[0], &[], &[0]], &[]),                     // count 1 and the Schmitt level high; falls: count 2
            (kinds::IC_CD4511, 3, &[&[], &[3, 4], &[3, 4, 2]], &[]),            // latched 3 under LE; LE falls: transparent, code 0
        ];
        for (kind, pairs, pre, window) in cases {
            let mut params = w1d_params(pairs, &[]);
            if kind == kinds::IC_CD4060 {
                params[ic_param::SCHMITT] = 1.0;
                params[ic_param::VT_PLUS] = 2.75;
                params[ic_param::VT_MINUS] = 2.25;
            }
            let mut device = w1d_ic(kind, 1, 1, 0, 14, params, 0);
            for i in 0..14 {
                device.pins[2 + i] = pin(2 + i);
            }
            let (mut kernel, ..) = build(&program(16, 13, vec![source(0, 1, 0, 5.0), device]));
            let evaluator = kernel.evaluator_mut();
            let reader = evaluator.reader_ids()[0];
            let volts = |high: &[usize]| {
                let mut v = vec![0.0; 16];
                v[1] = 5.0;
                for &i in high {
                    v[2 + i] = 5.0;
                }
                v
            };
            let mut requests = Vec::new();
            for (i, high) in pre.iter().enumerate() {
                evaluator.evaluate_impl(reader, (i + 1) as f64 * 1e-6, true, &volts(high), &[], None, &mut requests);
            }
            let before = ic_state(evaluator, 0);

            evaluator.begin_instant();
            evaluator.evaluate_impl(reader, 1e-3, true, &volts(window), &[], None, &mut requests);
            assert_ne!(before, ic_state(evaluator, 0), "kind {kind}: the window moved the chip");
            evaluator.rollback_instant(Box::new(()));
            assert_eq!(before, ic_state(evaluator, 0), "kind {kind}: the pre-image is back");
        }
    }

    #[test]
    fn every_familys_pre_image_comes_back_from_a_rolled_back_window_and_a_completed_window_keeps_its_writes() {
        let (p, first_555_node) = one_of_every_family();
        let node_count = p.node_count;
        let (mut kernel, ..) = build(&p);
        let evaluator = kernel.evaluator_mut();
        let readers: Vec<DeviceId> = evaluator.reader_ids();
        assert_eq!(readers.len(), 8);

        // Every logic pin's node set to a random rail, the supplies as wired.
        let mut seed = 0x9e37_79b9u32;
        let mut scramble = |volts: &mut Vec<f64>| {
            for v in volts.iter_mut().skip(2) {
                seed ^= seed << 13;
                seed ^= seed >> 17;
                seed ^= seed << 5;
                *v = if seed & 0x100 != 0 { 5.0 } else { 0.0 };
            }
        };
        let mut volts = vec![0.0; node_count];
        volts[1] = 5.0;
        let mut now = 0.0;
        let mut requests = Vec::new();
        let mut run = |evaluator: &mut IcEvaluator, volts: &mut Vec<f64>, now: &mut f64, passes: usize, script: &mut dyn FnMut(&mut Vec<f64>)| {
            for _ in 0..passes {
                script(volts);
                *now += 1e-6;
                for &reader in &readers {
                    requests.clear();
                    evaluator.evaluate_impl(reader, *now, true, volts, &[], None, &mut requests);
                }
            }
        };

        // Away from power-on first, with no window open, so the state a
        // window saves is not the one the entries were registered with. The
        // last pass resets the 555's latch (TRIG, THR and RST all HIGH), which
        // the window's own last pass sets again, so the latch is known to
        // differ across the window whatever the random passes between did.
        run(evaluator, &mut volts, &mut now, 40, &mut scramble);
        run(evaluator, &mut volts, &mut now, 1, &mut |volts: &mut Vec<f64>| {
            for offset in [0, 2, 4] {
                volts[first_555_node + offset] = 5.0;
            }
        });
        let before: Vec<String> = (0..readers.len()).map(|at| ic_state(evaluator, at)).collect();

        // The same scripted passes, once rolled back and once kept. The
        // script is a copy of the generator's state, so both see one sequence.
        let script_seed = seed;
        let scripted = |seed: u32| {
            let mut seed = seed;
            let mut pass = 0;
            move |volts: &mut Vec<f64>| {
                for v in volts.iter_mut().skip(2) {
                    seed ^= seed << 13;
                    seed ^= seed >> 17;
                    seed ^= seed << 5;
                    *v = if seed & 0x100 != 0 { 5.0 } else { 0.0 };
                }
                pass += 1;
                if pass == 30 {
                    // TRIG and THR LOW, RST HIGH: the latch sets.
                    volts[first_555_node] = 0.0;
                    volts[first_555_node + 2] = 5.0;
                    volts[first_555_node + 4] = 0.0;
                }
            }
        };

        let mut volts_a = volts.clone();
        let mut now_a = now;
        evaluator.begin_instant();
        run(evaluator, &mut volts_a, &mut now_a, 30, &mut scripted(script_seed));
        let written: Vec<String> = (0..readers.len()).map(|at| ic_state(evaluator, at)).collect();
        for at in 0..readers.len() {
            assert_ne!(before[at], written[at], "IC {at}: the window's evaluations must have changed its state, or the rollback below proves nothing");
        }
        // Each family's own state (not only its reads and slots) moved in at
        // least one IC of that family.
        evaluator.rollback_instant(Box::new(()));
        for at in 0..readers.len() {
            assert_eq!(before[at], ic_state(evaluator, at), "IC {at} is back to its pre-image");
        }
        assert!(!evaluator.journaling && evaluator.journal.is_empty() && evaluator.ics.iter().all(|e| !e.journaled));

        // The same passes again, this time completed: the writes stay, and
        // they are what the rolled-back run had written.
        let mut volts_b = volts.clone();
        let mut now_b = now;
        evaluator.begin_instant();
        run(evaluator, &mut volts_b, &mut now_b, 30, &mut scripted(script_seed));
        evaluator.end_instant(Box::new(()));
        for at in 0..readers.len() {
            assert_eq!(written[at], ic_state(evaluator, at), "IC {at}: a completed window keeps what it wrote, and replaying from the restored pre-image reproduces it");
        }
        assert!(!evaluator.journaling && evaluator.journal.is_empty() && evaluator.ics.iter().all(|e| !e.journaled));
    }
    #[test]
    fn evaluate_into_leaves_out_exactly_the_requests_the_driver_would_ignore() {
        // At a settled state every level an IC asks for is one its driver
        // already holds, so `evaluate_into` (given the driver table) returns
        // no `Level`; `evaluate` (without one) returns them all. Put one
        // driver's opposite level in flight and its request, and only its
        // request, is one the driver no longer ignores.
        let (p, _) = one_of_every_family();
        let (mut kernel, all_partitions, all_readers) = build(&p);
        kernel.settle(0.0, &all_partitions, &all_readers).unwrap();
        let volts = kernel.solver().voltages().to_vec();
        let driver_count: u32 = kernel.evaluator().ics.iter().map(|e| e.output_drivers.len() as u32).sum();
        let drivers: Vec<Driver> = (0..driver_count).map(|i| *kernel.driver(DriverId(i))).collect();
        let levels_of = |requests: &[DriverRequest]| -> Vec<(DriverId, Mode)> {
            requests
                .iter()
                .filter_map(|r| match r {
                    DriverRequest::Level { driver, level, .. } => Some((*driver, *level)),
                    _ => None,
                })
                .collect()
        };

        let mut levels_checked = 0;
        for reader in all_readers {
            let now = 1e-6;
            let asked = levels_of(&kernel.evaluator_mut().evaluate(reader, now, true, &volts));
            let mut filtered = Vec::new();
            kernel.evaluator_mut().evaluate_into(reader, now, true, &volts, &[], &drivers, &mut filtered);
            assert!(levels_of(&filtered).is_empty(), "{reader:?}: at a settled state nothing is worth asking, got {filtered:?}");

            for &(driver, level) in &asked {
                let mut perturbed = drivers.clone();
                let opposite = if level == Mode::High { Mode::Low } else { Mode::High };
                perturbed[driver.0 as usize].request(opposite, now, &DelaySet::uniform(1e-9));
                filtered.clear();
                kernel.evaluator_mut().evaluate_into(reader, now, true, &volts, &[], &perturbed, &mut filtered);
                assert_eq!(levels_of(&filtered), vec![(driver, level)], "{reader:?}: only the disturbed driver's request survives");
                levels_checked += 1;
            }
        }
        assert_eq!(levels_checked, driver_count as usize, "every driver of every family was checked");
    }

    #[test]
    fn the_cached_power_state_follows_each_supply_pin_and_never_goes_stale() {
        // `evaluate_impl` reuses an IC's `ic_power` while neither supply
        // voltage's bits moved. Every pair below is checked against a fresh
        // `ic_power`, and the sequence moves each supply on its own (the key
        // must hold both), repeats a pair (a hit), goes unpowered and comes
        // back. The Schmitt part's thresholds and every part's output
        // resistance scale with the supply, so a stale entry is visible.
        let (p, _) = one_of_every_family();
        let node_count = p.node_count;
        let (mut kernel, ..) = build(&p);
        let evaluator = kernel.evaluator_mut();
        let readers = evaluator.reader_ids();
        let mut volts = vec![0.0; node_count];
        let mut out = Vec::new();
        let mut distinct = std::collections::HashSet::new();
        let mut unpowered = 0;
        let supplies = [(5.0, 0.0), (5.0, 0.0), (5.0, 0.4), (4.6, 0.4), (4.6, 0.4), (0.0, 0.0), (5.0, 0.0), (5.5, 0.5), (3.0, 0.0), (5.0, 0.0), (5.0, 0.0)];
        let mut now = 0.0;
        for &(v_vcc, v_gnd) in &supplies {
            volts[1] = v_vcc;
            volts[0] = v_gnd;
            now += 1e-6;
            for &reader in &readers {
                out.clear();
                evaluator.evaluate_impl(reader, now, true, &volts, &[], None, &mut out);
                let at = evaluator.position(reader.0 as usize).unwrap();
                let entry = &evaluator.ics[at];
                if matches!(entry.family, Family::Ne555(_)) {
                    continue; // dispatched before any power derivation
                }
                let fresh = digital::power::ic_power(&entry.record, v_vcc, v_gnd);
                assert_eq!(format!("{:?}", entry.power), format!("{fresh:?}"), "IC {at} with vcc {v_vcc}, gnd {v_gnd}");
                distinct.insert(format!("{:?}", entry.power));
                unpowered += usize::from(!entry.power.powered);
            }
        }
        assert!(unpowered > 0, "an unpowered verdict was cached and checked");
        assert!(distinct.len() > 8, "the supplies changed what was derived: {} distinct states", distinct.len());
    }

    // ---- F5a: the power hold (W1c point 1a) -----------------------------

    /// A `74ls00`: `pins[i]` names logic pin `i` (`1a 1b 1y 2a 2b 2y ...`).
    fn ls00(ci: usize, vcc: usize, gnd: usize, pins: [usize; 12], delay: f64) -> Device {
        let mut device_pins = vec![pin(vcc), pin(gnd)];
        device_pins.extend(pins.iter().map(|&n| pin(n)));
        let mut blob = vec![0.0];
        blob.extend((0..12).map(|i| if i % 3 != 2 { kinds::PIN_FLOATING_INPUT as f64 } else { 0.0 }));
        Device { kind: kinds::IC_74LS00, component_index: ci, pins: device_pins, params: ls_ttl_params(0.008, delay), blob }
    }

    #[test]
    fn a_held_off_ic_on_an_ideal_supply_stamps_reads_and_commits_nothing_and_its_hold_rolls_back() {
        use crate::digital::power::PowerHold;
        // A hold makes an IC unpowered whatever its supply reads (W1c point
        // 1a), here on an ideal 5 V supply the procedure itself never holds
        // (its draw cannot move it), so only the hold can be what changes.
        //
        // 0=gnd, 1=vcc, 2=1a=1b (spdt: sel 0 to gnd, 1 to vcc), 3=1y between
        // two 10k (2.5 V with nothing stamped), 4=dump.
        let ic = 4usize;
        let p = program(5, 4, vec![
            source(0, 1, 0, 5.0),
            spdt(1, 2, 0, 1, 0.0),
            resistor(2, 1, 3, 10_000.0),
            resistor(3, 3, 0, 10_000.0),
            ls00(4, 1, 0, [2, 2, 3, 0, 0, 4, 0, 0, 4, 0, 0, 4], 20e-9),
        ]);
        let (mut kernel, all_partitions, all_readers) = build(&p);
        kernel.settle(0.0, &all_partitions, &all_readers).unwrap();
        let mut slots = [f64::NAN; 4];
        let drain = |kernel: &mut Kernel<PartitionedSolver, IcEvaluator>, slots: &mut [f64; 4]| {
            for (_, slot, v) in kernel.take_digital_writes() {
                slots[slot] = v;
            }
        };
        drain(&mut kernel, &mut slots);
        assert!(kernel.solver().voltages()[3] > 4.5, "1a LOW: 1y driven HIGH, {}", kernel.solver().voltages()[3]);
        assert_eq!(slots[0], 1.0);

        // Inputs HIGH: 1y LOW is requested, due 20 ns on.
        kernel.apply_params_as_event(&[(1, 0, 1.0)]).unwrap();
        drain(&mut kernel, &mut slots);
        let y = kernel.evaluator().ics[0].output_drivers[0];
        assert_eq!(kernel.driver(y).committed(), Some(Mode::High), "the LOW is still in flight");
        let reads = ic_state(kernel.evaluator(), 0);

        // Held off at this instant: no stamp (the divider alone, which a
        // cached powered solution would not give), no read, NaN slots.
        let hits = kernel.solver().cache_hits();
        kernel.hold_power_as_event(ic, PowerHold::off()).unwrap();
        drain(&mut kernel, &mut slots);
        assert!(!kernel.solver().ic_powered(ic));
        // The divider and the node shunt alone: 2.5 V less 12.5 nV.
        let divider = kernel.solver().voltages()[3];
        assert!((divider - 2.5).abs() < 1e-7, "a held IC stamps nothing: {divider}");
        assert_eq!(kernel.solver().cache_hits(), hits, "the powered solution must not answer for a held IC");
        assert!(slots.iter().all(|s| s.is_nan()), "every slot of a held IC is NaN: {slots:?}");

        // The LOW falls due while held: held, not applied (point 9).
        kernel.advance(1e-6).unwrap();
        drain(&mut kernel, &mut slots);
        assert_eq!(kernel.driver(y).committed(), Some(Mode::High), "a held IC's commit is held");
        assert_eq!(kernel.solver().voltages()[3], divider);
        assert_eq!(ic_state(kernel.evaluator(), 0), reads, "a held IC reads nothing");
        assert!(slots.iter().all(|s| s.is_nan()));

        // The table rolls back with a failed instant and with a snapshot.
        let solver = kernel.solver_mut();
        let window = solver.begin_instant();
        solver.set_power_hold(ic, PowerHold::FREE);
        assert_eq!(solver.power_hold(ic), PowerHold::FREE);
        solver.rollback_instant(window);
        assert_eq!(solver.power_hold(ic), PowerHold::off(), "rollback restores the hold");
        let snap = solver.dynamic_snapshot();
        solver.set_power_hold(ic, PowerHold::FREE);
        solver.dynamic_restore(snap);
        assert_eq!(solver.power_hold(ic), PowerHold::off(), "a restored snapshot carries the hold");
        assert!(!solver.ic_powered(ic));

        // `resetFailures` drops every hold: the IC reads at once and the held
        // LOW applies.
        kernel.reset_failures_as_event().unwrap();
        drain(&mut kernel, &mut slots);
        assert_eq!(kernel.solver().power_hold(ic), PowerHold::FREE);
        assert!(kernel.solver().ic_powered(ic));
        kernel.advance(2e-6).unwrap();
        drain(&mut kernel, &mut slots);
        assert_eq!(kernel.driver(y).committed(), Some(Mode::Low), "the held commit applied once released");
        assert!(kernel.solver().voltages()[3] < 0.3, "1y driven LOW, {}", kernel.solver().voltages()[3]);
        assert_eq!(slots[0], 0.0);
        // One hold taken; the two releases are the rolled-back ones above
        // (stats keep a failed attempt's counts); the drop is not a release.
        assert_eq!(kernel.solver().hold_stats(), [1.0, 2.0]);
    }

    #[test]
    fn a_sliding_ic_drives_at_its_duty_reads_and_commits_and_its_duty_rolls_back() {
        // Ruling R92 (Q4): a chip sliding along its power edge (Duty(x)) stays
        // powered, its logic running, and drives its outputs at x times its
        // powered conductance (Filippov's average with the unpowered stamp,
        // which is nothing). On an ideal 5 V supply only the hold can change
        // anything.
        //
        // 0=gnd, 1=vcc, 2=1a=1b (spdt: sel 0 to gnd), 3=1y between two 10k,
        // 4=dump. 1a LOW: 1y HIGH through R_out = 156.25 ohm (io_max 8 mA at
        // 5 V) to vcc.
        use crate::digital::power::PowerHold;
        let ic = 4usize;
        let p = program(5, 4, vec![
            source(0, 1, 0, 5.0),
            spdt(1, 2, 0, 1, 0.0),
            resistor(2, 1, 3, 10_000.0),
            resistor(3, 3, 0, 10_000.0),
            ls00(4, 1, 0, [2, 2, 3, 0, 0, 4, 0, 0, 4, 0, 0, 4], 20e-9),
        ]);
        let (mut kernel, all_partitions, all_readers) = build(&p);
        kernel.settle(0.0, &all_partitions, &all_readers).unwrap();
        let mut slots = [f64::NAN; 4];
        let drain = |kernel: &mut Kernel<PartitionedSolver, IcEvaluator>, slots: &mut [f64; 4]| {
            for (_, slot, v) in kernel.take_digital_writes() {
                slots[slot] = v;
            }
        };
        drain(&mut kernel, &mut slots);
        let free = kernel.solver().voltages()[3];
        // By hand: the node sees 5 V through 10k and through 156.25 / x ohm,
        // and 0 V through 10k (the node shunt's nanovolts aside).
        let by_hand = |x: f64| {
            let (g, g_out) = (1e-4, x / 156.25);
            5.0 * (g + g_out) / (2.0 * g + g_out)
        };
        assert!((free - by_hand(1.0)).abs() < 1e-6, "free: {free} against {}", by_hand(1.0));

        let x = 0.25;
        kernel.hold_power_as_event(ic, PowerHold::duty(x)).unwrap();
        drain(&mut kernel, &mut slots);
        assert!(kernel.solver().ic_powered(ic), "a sliding chip is powered");
        let sliding = kernel.solver().voltages()[3];
        assert!((sliding - by_hand(x)).abs() < 1e-6, "drive at its duty: {sliding} against {}", by_hand(x));
        assert_eq!(slots[0], 1.0, "its logic reads and publishes");
        // Each duty is its own stamp: a solution cached at one never answers
        // for another.
        for x2 in [0.5, 0.25, 1.0 / 3.0] {
            kernel.hold_power_as_event(ic, PowerHold::duty(x2)).unwrap();
            let v = kernel.solver().voltages()[3];
            assert!((v - by_hand(x2)).abs() < 1e-6, "duty {x2}: {v} against {}", by_hand(x2));
        }
        kernel.hold_power_as_event(ic, PowerHold::duty(x)).unwrap();

        // Its logic runs: inputs HIGH, the LOW commits 20 ns on, driven at x
        // (a `set_params` drops every hold, so the duty is set again before
        // the LOW falls due).
        kernel.apply_params_as_event(&[(1, 0, 1.0)]).unwrap();
        kernel.hold_power_as_event(ic, PowerHold::duty(x)).unwrap();
        kernel.advance(1e-6).unwrap();
        drain(&mut kernel, &mut slots);
        let y = kernel.evaluator().ics[0].output_drivers[0];
        assert_eq!(kernel.driver(y).committed(), Some(Mode::Low), "a sliding chip commits");
        let low = kernel.solver().voltages()[3];
        let low_by_hand = 5.0 * 1e-4 / (2.0 * 1e-4 + x / 156.25);
        assert!((low - low_by_hand).abs() < 1e-6, "LOW at its duty: {low} against {low_by_hand}");
        assert_eq!(slots[0], 0.0);

        // The duty rolls back with a failed instant and with a snapshot.
        let solver = kernel.solver_mut();
        let window = solver.begin_instant();
        solver.set_power_hold(ic, PowerHold::duty(0.5));
        solver.rollback_instant(window);
        assert_eq!(solver.power_hold(ic), PowerHold::duty(x), "rollback restores the duty");
        let snap = solver.dynamic_snapshot();
        solver.set_power_hold(ic, PowerHold::FREE);
        solver.dynamic_restore(snap);
        assert_eq!(solver.power_hold(ic), PowerHold::duty(x), "a restored snapshot carries the duty");
    }

    #[test]
    fn the_kernels_hold_flag_reads_the_table_through_every_change_rollback_and_restore() {
        // F5q: the kernel skips the hold table on this flag, so a stale
        // `false` would evaluate a held IC as a free one.
        use crate::digital::power::PowerHold;
        use crate::solve::PartitionSolver;
        let ic = 4usize;
        let p = program(5, 4, vec![
            source(0, 1, 0, 5.0),
            spdt(1, 2, 0, 1, 0.0),
            resistor(2, 1, 3, 10_000.0),
            resistor(3, 3, 0, 10_000.0),
            ls00(4, 1, 0, [2, 2, 3, 0, 0, 4, 0, 0, 4, 0, 0, 4], 20e-9),
        ]);
        let (mut kernel, all_partitions, all_readers) = build(&p);
        kernel.settle(0.0, &all_partitions, &all_readers).unwrap();
        let flag = kernel.solver().holds_flag().expect("the partitioned solver shares its flag");
        let agrees = |solver: &PartitionedSolver| flag.get() == !solver.power_holds().is_empty();
        assert!(!flag.get() && agrees(kernel.solver()));
        kernel.hold_power_as_event(ic, PowerHold::off()).unwrap();
        assert!(flag.get() && agrees(kernel.solver()), "a hold sets it");
        let solver = kernel.solver_mut();
        let window = solver.begin_instant();
        solver.set_power_hold(ic, PowerHold::FREE);
        assert!(!flag.get() && agrees(solver), "a release clears it");
        solver.rollback_instant(window);
        assert!(flag.get() && agrees(solver), "a rollback sets it back");
        let snap = solver.dynamic_snapshot();
        solver.set_power_hold(ic, PowerHold::FREE);
        assert!(!flag.get());
        solver.dynamic_restore(snap);
        assert!(flag.get() && agrees(solver), "a restored snapshot sets it back");
        kernel.reset_failures_as_event().unwrap();
        assert!(!flag.get() && agrees(kernel.solver()), "dropping every hold clears it");
    }

    #[test]
    fn a_cloned_kernel_gets_its_own_holds_flag_linked_into_its_own_solver() {
        // W2a: `derive(Clone)` would alias the `Rc<Cell<bool>>` the kernel
        // and the solver share, so a hold taken in a snapshot would flip the
        // live kernel's flag (and the reverse).
        use crate::digital::power::PowerHold;
        use crate::solve::PartitionSolver;
        let ic = 4usize;
        let p = program(5, 4, vec![
            source(0, 1, 0, 5.0),
            spdt(1, 2, 0, 1, 0.0),
            resistor(2, 1, 3, 10_000.0),
            resistor(3, 3, 0, 10_000.0),
            ls00(4, 1, 0, [2, 2, 3, 0, 0, 4, 0, 0, 4, 0, 0, 4], 20e-9),
        ]);
        let (mut kernel, all_partitions, all_readers) = build(&p);
        kernel.settle(0.0, &all_partitions, &all_readers).unwrap();
        let mut copy = kernel.clone();
        let flag = kernel.solver().holds_flag().unwrap();
        let copy_flag = copy.solver().holds_flag().unwrap();
        assert!(!std::rc::Rc::ptr_eq(&flag, &copy_flag), "the clone must get a cell of its own");
        assert!(std::rc::Rc::ptr_eq(copy.holds_flag_cell().unwrap(), &copy_flag), "the clone's kernel must read its own solver's cell");
        copy.hold_power_as_event(ic, PowerHold::off()).unwrap();
        assert!(copy_flag.get() && !flag.get(), "a hold in the clone leaves the original's flag alone");
        kernel.hold_power_as_event(ic, PowerHold::off()).unwrap();
        copy.reset_failures_as_event().unwrap();
        assert!(flag.get() && !copy_flag.get(), "and the reverse");
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Family {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            Family::Combinational { schmitt_state } => crate::snapshot::HeapBytes::heap_bytes(schmitt_state, w),
            Family::Sequential(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
            Family::Memory(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
            Family::Ne555(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
            #[cfg(feature = "avr")] Family::Avr(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
            #[cfg(feature = "avr")] Family::Part => 0,
            #[cfg(all(feature = "avr", feature = "rp2040"))] Family::Pico(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
        }
    }
}

#[cfg(all(feature = "avr", feature = "rp2040"))]
impl crate::snapshot::HeapBytes for PicoState {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.host, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.armed, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.tag, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.watched, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.over, w); }
        n
    }
}

#[cfg(feature = "avr")]
impl crate::snapshot::HeapBytes for AvrState {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.host, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.armed, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.tag, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.watched, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.over, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.adc_pins, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.sampled, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vref_sampled, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.parts, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.buses, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.servos, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.lcds, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.mxs, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.chip_at, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.chip, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.aref_at, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.reset_at, w); }
        n
    }
}

#[cfg(feature = "avr")]
impl crate::snapshot::HeapBytes for MxLink {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ic, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pins, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.device, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.powered, w); }
        n
    }
}

#[cfg(feature = "avr")]
impl crate::snapshot::HeapBytes for LcdLink {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ic, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pins, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.device, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.key, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.powered, w); }
        n
    }
}

#[cfg(feature = "avr")]
impl crate::snapshot::HeapBytes for ServoLink {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ic, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pin, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.params, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.device, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.idle_driver, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.move_driver, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.loaded, w); }
        n
    }
}

#[cfg(feature = "avr")]
impl crate::snapshot::HeapBytes for BusLink {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ic, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.kind, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.address, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.celsius, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pascals, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.height, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.external_vcc, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.device, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.lit_driver, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.shown, w); }
        n
    }
}

#[cfg(feature = "avr")]
impl crate::snapshot::HeapBytes for PartLink {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ic, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.port, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.bit, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.variant, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.humidity, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.celsius, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for IcEntry {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.device_index, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.record, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.output_drivers, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.family, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.last_reads, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.family_slots, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.takes_levels, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.journaled, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.saved, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.saves_state, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.published, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.powered, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.dirty, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.power_key, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.power, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for SupplyNode {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.node, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.bits, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ics, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Saved {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.family, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.last_reads, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.family_slots, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.takes_levels, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for IcEvaluator {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ics, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.at_a_point, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ne555s, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.evaluations, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.position_of_device, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.journaling, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.journal, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.latch_flips, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ctl_drives, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.latch_loop, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.levels, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.results, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.family_out, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.published_once, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.dirty, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.driver_owner, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.supplies, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.seen_holds, w); }
        #[cfg(test)] { n += crate::snapshot::HeapBytes::heap_bytes(&self.visited, w); }
        n
    }
}
