//! Partitioning and classification (core/README.md, "W0 kernel semantics"
//! points 1-3; W1 plan section 3.2, rows B1/B2/B3). Fixed-node derivation,
//! the iterative union-find over free nodes, and classifying each resulting
//! partition as static, closed-form or stepped (Decision 14): `solve::mod`'s
//! `PartitionedSolver` (W1b step 2) uses [`PartitionBuild::kinds`] to decide,
//! per partition, whether `solve/static_part.rs`, `solve/closed_form.rs` or
//! `solve/stepped.rs` owns it. `FORCE_STEPPED` (core/README.md's Options
//! table, key 4 — tests only) is applied here, once, by [`build`]: every
//! `ClosedForm` partition becomes `Stepped` instead, so every downstream
//! consumer of `PartitionBuild::kinds` sees the final classification
//! directly and never has to re-check the option itself.
//!
//! Moved here from `engine.rs`'s former `StaticPartitionSolver::build`
//! (W0/W1a): fixed-node propagation from node 0 and the iterative,
//! union-by-size union-find over free nodes are unchanged. What is new:
//! capacitors and switch-family contacts also join the union (so a
//! capacitor-only link between two nodes still lands them in one partition
//! to classify), and every switch-family contact is unioned
//! UNCONDITIONALLY, regardless of whether it is open or closed right now.
//!
//! That last rule is deliberate, not an oversight: unlike a resistor's `R`,
//! a switch's `closed`/`sel`/`sw_i` can change after load
//! (`bo_engine_set_params`, owner decision 1), and nothing ever
//! re-partitions after load — partition membership is decided once, here,
//! at `bo_engine_load` time. If an open switch's pins were only unioned
//! while closed, toggling it could move a node from one partition to
//! another (or split/merge whole partitions) behind the kernel's back,
//! which nothing downstream (`Kernel::add_driver`'s fixed partition
//! assignment, the solution cache's per-partition keying) is built to
//! handle. Unioning unconditionally means a live toggle only ever changes
//! what gets STAMPED into an already-fixed partition
//! (`solve/static_part.rs`), exactly like a driver's commit already does —
//! never which partition a node belongs to. The cost is that an open
//! switch's two nodes still share a (possibly larger) dense partition with
//! whatever else the switch would connect if closed; correctness is
//! unaffected, since a zero-conductance contact contributes nothing to that
//! shared system either way.
//!
//! **A switch-family device's free pins are unioned as a WHOLE, not contact
//! by contact.** A single contact's own two ends (README point 1's second
//! bullet) is not enough: an `spdt_switch`'s `com` can sit on a fixed pin (a
//! source) while `b` and `c` are both free, so neither the `com`-`b` nor the
//! `com`-`c` contact ever has two free ends to union — yet `b` and `c` are
//! still the same device's two alternatives for the SAME current path, and
//! `solve::mod`'s single-owner dispatch (`owner_of`, `owned_by_static`,
//! `PartitionSolver::apply_params`'s dirtying) and `compile_dyn_shape`'s
//! per-partition `resolve` both depend on a device's free pins landing in
//! exactly one partition, no matter which pin happens to be fixed. So `build`
//! below unions every free pin of a switch-family device with every other
//! free pin of that SAME device directly — not only pairwise by contact —
//! whenever the device has two or more free pins at all. This subsumes the
//! plain "both ends of one contact, when both are free" rule as a special
//! case (a contact's two pins are just two of the device's own pins), and it
//! is what makes it safe for `compile_dyn_shape::resolve` to treat any other
//! partition's free node as unreachable, rather than a case it has to
//! silently paper over.
//!
//! **LED junctions (W1e, README "Kernel semantics: LEDs and displays" points
//! 4 and 5) are unioned junction by junction, not device by device.** A
//! stamped junction (its anode and cathode nodes differ) joins its two nodes
//! when both are free, exactly as a resistor does, and a device's other pins
//! join nothing through it: a `bicolor_led`, `rgb_led` or `seg7` whose common
//! pin is fixed puts each channel in the partition of its own drive. So an
//! LED-family device can touch several partitions, and nothing downstream may
//! assume one owner for it: `compile_dyn_shape` and `static_part` place
//! junctions by node. A partition holding a stamped junction is nonlinear
//! ([`PartitionBuild::holds_junction`]): static when it holds no counted
//! capacitor, stepped otherwise, never closed-form. A junction across two
//! fixed nodes belongs to no partition, and a `burnt` device has none.
//!
//! **Two W1e follow-up rules keep an IC's supply and its pins in step.** A
//! `ClosedForm` partition holding a watched read pin of an IC whose supply is
//! free in a `Stepped` partition is promoted to `Stepped`
//! ([`is_watched_read_pin`]): a closed-form crossing is solved once for one
//! threshold, and that supply moves it continuously. And an IC with both
//! supplies free whose output-capable pin sits on a fixed, non-datum node has
//! its two supplies unioned ([`drives_a_fixed_node`]): that driver has no
//! partition of its own, `devices::ics::register` dirties its free supply's,
//! and a driver dirties exactly one.

use crate::devices;
use crate::devices::battery::{clamp_soc, BatteryModel};
use crate::devices::led::{self, Junction};
use crate::devices::sources::{Clock, Pulse, RampMode};
use crate::digital;
use crate::error::BoError;
use crate::kinds;
use crate::program::{Device, Program};
use crate::waveform::{self, SgForm};

/// One entry per source that fixed a node during propagation, in the order
/// it was resolved. `parent_node` was already fixed at the moment `source`
/// (a device index) fixed `child_node`; `parent_is_pos` says whether
/// `parent_node` is that source's `pins[0]` (+) or `pins[1]` (-). Recorded so
/// the current pass can walk the propagation forest children-before-parents
/// (contract, point 5) by simply reversing this list.
#[derive(Debug, Clone)]
pub struct ResolvedSource {
    pub device_index: usize,
    pub parent_node: usize,
    pub child_node: usize,
    pub parent_is_pos: bool,
}

/// How a partition's own devices classify it (Decision 14, W1 plan row B1;
/// the `FORCE_STEPPED` override, row B2/B3, is applied by [`build`] before
/// this ever reaches a caller). Kept as a real three-way enum — not a bool —
/// so `solve::mod`'s `PartitionedSolver` can match on it directly instead of
/// re-deriving the classification from a capacitor count a second time.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PartitionKind {
    /// No capacitor at all: a pure conductance network, solved by
    /// `solve/static_part.rs` every time it is dirtied.
    Static,
    /// Exactly one capacitor: eligible for the analytic segment/crossing
    /// solver (Decision 14, `solve/closed_form.rs`) — unless `FORCE_STEPPED`
    /// is set, in which case [`build`] reclassifies it as `Stepped` instead
    /// (tests only, core/README.md's Options table key 4).
    ClosedForm,
    /// More than one capacitor, or any capacitor beside a nonlinear element
    /// (a free IC supply node, a 74LS245 `a`/`b` pin, a stamped LED
    /// junction), or any `ClosedForm` partition under `FORCE_STEPPED`: the
    /// general stepped BE/trap path (`solve/stepped.rs`).
    Stepped,
}

fn classify(capacitor_count: usize) -> PartitionKind {
    match capacitor_count {
        0 => PartitionKind::Static,
        1 => PartitionKind::ClosedForm,
        _ => PartitionKind::Stepped,
    }
}

/// The result of partitioning: everything a solver needs to build its own
/// per-partition state, without redoing fixed-node derivation or
/// union-find. `kinds` is parallel to `partitions`, with `FORCE_STEPPED`
/// already folded in — a caller that only ever handles
/// [`PartitionKind::Static`] (there is none such left in this crate after
/// W1b step 2, but a future standalone tool might) can still ignore the
/// field entirely if it prefers.
pub struct PartitionBuild {
    /// Node ids per partition, in first-seen order (deterministic; contract
    /// point 3 of "W0 kernel semantics").
    pub partitions: Vec<Vec<usize>>,
    /// node -> (partition index, local index), `None` for a fixed node.
    pub local_index: Vec<Option<(usize, usize)>>,
    /// node -> fixed voltage, `None` for a free node. Node 0 is always
    /// `Some(0.0)`.
    pub fixed: Vec<Option<f64>>,
    /// Every source that fixed a node, in resolution order.
    pub resolved: Vec<ResolvedSource>,
    pub kinds: Vec<PartitionKind>,
    /// How many partitions have >= 2 capacitors — real multi-capacitor
    /// linear partitions, counted from the ORIGINAL capacitor count before
    /// `FORCE_STEPPED` could reclassify a single-capacitor `ClosedForm`
    /// partition into `Stepped` too (so this count does not move under that
    /// option). W1b's report to the orchestrator: this is a candidate for a
    /// new `bo_engine_stat` index 15, not yet in the ABI contract table
    /// (core/README.md's "Stat indices") — `engine.rs` already exposes it at
    /// that index, pending the orchestrator adding the row.
    pub multi_capacitor_partitions: usize,
    /// Per partition: whether it holds a stamped LED junction (README, LEDs
    /// point 5), so it is nonlinear. Such a partition is never `ClosedForm`;
    /// with no counted capacitor it is `Static` and iterated.
    pub holds_junction: Vec<bool>,
    /// Per partition: whether it holds a device kernel (D-K 1.3), so it is
    /// nonlinear: `Static` and iterated with no counted capacitor, stepped
    /// beside one.
    pub holds_kernel: Vec<bool>,
    /// The hub rail, when the program has one (README, Rails point 1).
    pub rail: Option<RailTopology>,
    /// N14 item 1: the plain capacitor kernels `solve` places as rail
    /// capacitors on a bench supply's hub rail, in device order
    /// ([`rail_capacitor_kernel`], N16 item 2 (d)).
    pub rail_capacitor_kernels: Vec<usize>,
    /// node -> whether its boundary value can change after load: the rail
    /// (outside exact mode), and every node a waveform source fixes, directly
    /// or through a source stacked on it (Rails point 7).
    pub live: Vec<bool>,
    /// node -> whether a waveform source with a resolved ramp moves it
    /// (Sources point 3).
    pub ramp_node: Vec<bool>,
    /// Per partition: the ramping nodes it reads when it is stepped only
    /// because it reads them (R178, Sources point 3): a partition that is
    /// `Static` but for its ramp reads, with no junction or kernel (no state
    /// a step advances), off the hub rail, reading no sine, and whose ICs
    /// take their supplies from fixed nodes or from the partition itself.
    /// It is stepped only inside its ramp windows; empty for every other
    /// partition.
    pub ramp_windowed: Vec<Vec<usize>>,
    /// Per partition: whether it holds both inputs of a comparator of a 555
    /// with a wired CTL and reads a ramp or a sine.
    pub control_signal: Vec<bool>,
    /// Per partition: the non-free nodes its stamps read, ascending.
    pub reads: Vec<Vec<usize>>,
    /// Per partition: whether it reads the rail node (a hub partition, Rails
    /// point 2). Always false in exact mode, where the rail is free.
    pub hub: Vec<bool>,
    /// Per partition: whether it is a closed-form hub partition on a bench
    /// PSU's rail with no rail capacitor, which steps with the rail as an
    /// unknown while the PSU is in CC and is a closed form again in CV
    /// (ruling R59 (1) (B), `solve::PartitionedSolver::sync_cc_kinds`). Its
    /// `kinds` entry is `ClosedForm`, the kind it loads in.
    pub cc_switch: Vec<bool>,
}

/// The hub rail's topology (README, Rails point 1).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RailTopology {
    /// The hub source's device index.
    pub device: usize,
    /// Its `pos` node, the rail.
    pub rail: usize,
    /// Its `neg` node, the return: node 0 or an anchor node.
    pub ret: usize,
    /// `NO_RAIL_SHORTCUT`: the rail is a free node (Rails point 9).
    pub exact: bool,
    /// The rail's published value before its first solve: the open-circuit
    /// voltage `E(soc0)` of a battery, `V` of a PSU.
    pub u0: f64,
}

/// Whether a device is an ideal source in the fixed-node propagation: a
/// `voltage_source`, a `bench_psu` with no current limit (`iLimit = 0` is
/// code 2's path, README "Bench PSU record"), and the waveform sources.
pub(crate) fn is_ideal_source(device: &Device) -> bool {
    match device.kind {
        kinds::VOLTAGE_SOURCE | kinds::CLOCK | kinds::CLOCK_GEN | kinds::PULSE_SOURCE | kinds::PULSE_GEN => true,
        kinds::BENCH_PSU => !(device.params[1] > 0.0),
        kinds::SIGNAL_GEN => waveform::signal_gen_form(&device.params) == SgForm::Ideal,
        _ => false,
    }
}

/// Whether `device` is a Norton `signal_gen` (W1h H3b): a conductance and a
/// drive in the partition that holds its pins, a waveform source with no
/// fixed node.
pub(crate) fn is_norton_drive(device: &Device) -> bool {
    device.kind == kinds::SIGNAL_GEN && waveform::signal_gen_form(&device.params) == SgForm::Norton
}

/// Whether `device`'s [`devices::union_rule`] applies: always, but for a
/// `signal_gen` that is not Norton, which stamps nothing between its pins.
fn joins(device: &Device) -> bool {
    device.kind != kinds::SIGNAL_GEN || is_norton_drive(device)
}

/// The waveform sources in the order every solver numbers them (the static
/// cache key's level slots, the hub's `RampEval::sources`): those in the
/// propagation forest in its resolution order, then the Norton drives in
/// device order. One list, so a level set by the hub's index is the one the
/// static key reads for that source.
pub(crate) fn wave_devices(program: &Program, resolved: &[ResolvedSource]) -> Vec<usize> {
    let forest = resolved.iter().map(|r| r.device_index).filter(|&d| is_waveform(program.devices[d].kind));
    let drives = program.devices.iter().enumerate().filter(|(_, d)| is_norton_drive(d)).map(|(i, _)| i);
    forest.chain(drives).collect()
}

/// Whether a device is a hub candidate: a battery, or a current-limited
/// bench PSU (Rails point 1).
pub(crate) fn is_hub_candidate(device: &Device) -> bool {
    match device.kind {
        kinds::BATTERY_PACK => true,
        kinds::BENCH_PSU => device.params[1] > 0.0,
        _ => false,
    }
}

/// Whether a source kind's value moves after load. A `signal_gen` counts
/// whatever its form: callers ask of a device in the propagation forest (an
/// ideal one) or iterate [`wave_devices`].
pub(crate) fn is_waveform(kind: u32) -> bool {
    matches!(kind, kinds::CLOCK | kinds::CLOCK_GEN | kinds::PULSE_SOURCE | kinds::PULSE_GEN | kinds::SIGNAL_GEN)
}

/// An ideal source's value at load: the param of a constant source, the
/// level at `START_TIME` of a waveform source (Sources point 4).
pub(crate) fn source_value_at_load(device: &Device, start_time: f64) -> f64 {
    match device.kind {
        kinds::CLOCK | kinds::CLOCK_GEN => Clock::from_params(&device.params).load_state(start_time).0.value,
        kinds::PULSE_SOURCE | kinds::PULSE_GEN => Pulse::from_params(&device.params).load_state(start_time).0.value,
        kinds::SIGNAL_GEN => waveform::Schedule::new(&device.params, &device.blob).load_state(start_time).0.value,
        _ => device.params[0],
    }
}

/// Whether `device` is an ideal `signal_gen` sine (W1h H3b): a fixed node
/// whose value is classic's nonlinear time function.
fn is_sine(device: &Device) -> bool {
    device.kind == kinds::SIGNAL_GEN
        && waveform::signal_gen_form(&device.params) == SgForm::Ideal
        && waveform::Schedule::new(&device.params, &device.blob).class() == waveform::ShapeClass::Sine
}

/// Whether a waveform source has a resolved ramp (Sources point 3): a pulse
/// with one, and since W1h H3b an ideal `signal_gen` whose shape is linear
/// between its events (triangle, ramp, a PWL of two points or more, a pulse
/// with a resolved ramp).
/// PSUNL5: a pulse source whose rise and fall are both resolved ramps,
/// so its node never steps (a step-mode edge, or a pulse between equal
/// levels, reads as a step).
fn continuous_ramps(device: &Device) -> bool {
    matches!(device.kind, kinds::PULSE_SOURCE | kinds::PULSE_GEN) && {
        let p = Pulse::from_params(&device.params);
        p.rise_mode() == RampMode::Resolved && p.fall_mode() == RampMode::Resolved
    }
}

fn has_resolved_ramp(device: &Device) -> bool {
    match device.kind {
        kinds::PULSE_SOURCE | kinds::PULSE_GEN => Pulse::from_params(&device.params).has_resolved_ramp(),
        kinds::SIGNAL_GEN => waveform::Schedule::new(&device.params, &device.blob).class() == waveform::ShapeClass::Linear,
        _ => false,
    }
}

/// Every LED-family junction of the program, in device order and, within a
/// device, in channel order (`devices::led::junctions`, at the program's
/// ambient temperature). Self-shorted junctions are listed (their channel
/// slot stays fixed) and report `stamped() == false`.
pub fn program_junctions(program: &Program) -> Vec<Junction> {
    program.devices.iter().enumerate().flat_map(|(d, device)| led::junctions(d, device, program.options.ambient_c)).collect()
}

/// The `(a, b)` nodes of each inductive winding of `device` (W1h H4b): the
/// inductor's one, the coupled inductor's two (`a1 b1`, `a2 b2`), none for any
/// other kind.
pub(crate) fn inductive_windings(device: &Device) -> impl Iterator<Item = (usize, usize)> + '_ {
    let windings: &[(usize, usize)] = match device.kind {
        kinds::INDUCTOR => &[(0, 1)],
        kinds::COUPLED_INDUCTOR => &[(0, 1), (2, 3)],
        _ => &[],
    };
    windings.iter().map(move |&(a, b)| (device.pins[a].node, device.pins[b].node))
}

/// Builds the static topology: fixed-node propagation from node 0
/// ([`derive_fixed_nodes`]), then union-find over free nodes joined by every
/// resistor or capacitor whose two ends are both free, and by every free pin
/// of a switch-family device with every other free pin of that same device
/// (this module's doc comment explains why the whole device, not contact by
/// contact — a switch-family contact can run through a fixed pin), then
/// classifies each resulting partition (Decision 14, `FORCE_STEPPED` applied
/// here). A stamped LED junction with both nodes free also joins them (W1e,
/// this module's doc comment), and a partition holding one is nonlinear:
/// static with no counted capacitor, stepped otherwise, never closed-form. A
/// capacitor with BOTH terminals fixed belongs to no partition
/// either — not a resistive network `solve/static_part.rs` can solve, and
/// not a free-node dynamical system `solve/closed_form.rs`/`solve/stepped.rs`
/// integrate — but, unlike a loop of ideal sources, this is NOT
/// `ERR_UNSUPPORTED_TOPOLOGY` (-3): core/README.md's rule 2a (a decoupling
/// capacitor straight across an ideal supply) gives it an exact closed form
/// of its own, `solve::mod`'s `PartitionedSolver` owns it directly (see that
/// module's `FixedPairCapacitor`), and this function simply excludes it from
/// every partition's `capacitor_count` below, the same way a self-shorted
/// capacitor (both pins the SAME node, free or fixed — contract point 2) is
/// excluded.
/// The three device-kernel placements N2 still declines, as the decline's
/// message names them (`build`).
pub(crate) const KERNEL_DECLINE_SLIDING: &str = "a kernel beside a chip whose supply moves (it may slide) has no two-state view yet";
/// W3-G: regimes are held, located and committed by the stepped solver
/// only; a regime kind elsewhere would keep the regime it loaded with.
pub(crate) const KERNEL_DECLINE_REGIME: &str = "a regime kernel outside a stepped partition (static, or every pin fixed) holds no regime yet";
pub(crate) const KERNEL_DECLINE_DIRECT: &str = "a charged kernel with every pin fixed and one on a bench supply's hub rail, other than a charge pair whose other pins are on nodes nothing moves, loads the rail's Newton, not yet built";

/// N14 item 1, N16 item 2 (d): whether kernel `device` is a plain
/// capacitor kernel (`capacitor_kernel`: two terminals, linear, no
/// current) from a hub rail, outside exact mode (whose rail is a
/// partition's node), to a node nothing moves, no pin of it in a
/// partition: one of the rail capacitors, as its catalog twin. BATRAIL18
/// (N13 ruling): a cell's rail too, now that R124 gives a cell's rail
/// capacitors a segment (its `C` in `c_rail`, its current its share of the
/// segment's capacitor current, its charge carried with the rail's). PSUNL
/// (N21 item 2.1), on a bench supply's rail only: or a nonlinear
/// charge-only pair there (`charge_pair`: `q(v)` across its pins), one of
/// the rail capacitors at its `dq/dv`, which the hub re-reads as the rail
/// moves; PSUNL2: with a current beside it (item 2.2, the rail Newton's
/// direct draw), or of three or more terminals, every other one on a still
/// node (item 2.3, its rail row). The one decision the DIRECT guard
/// (`build`) and the placement (`PartitionedSolver::build`, from
/// [`PartitionBuild::rail_capacitor_kernels`]) both read.
///
/// PSUNL5 (N21 item 2.4), on a bench supply's rail only: a two-terminal
/// pair's far pin may be on a node resolved ramps alone move (`smooth`):
/// the hub adds its `C m` to the CC segment's drive between the ramps'
/// corners, where the rail solves again.
fn rail_capacitor_kernel(program: &Program, device: &Device, rail: Option<RailTopology>, local_index: &[Option<(usize, usize)>], moving: &dyn Fn(usize) -> bool, smooth: &dyn Fn(usize) -> bool) -> bool {
    let Some(t) = rail.filter(|t| !t.exact) else { return false };
    let psu = program.devices[t.device].kind != kinds::BATTERY_PACK;
    (devices::kernel::capacitor_kernel(device).is_some() && device.pins.len() == 2 || psu && devices::kernel::charge_pair(device))
        && device.pins.iter().all(|pin| local_index[pin.node].is_none())
        && device.pins.iter().filter(|pin| pin.node == t.rail).count() == 1
        && device.pins.iter().all(|pin| pin.node == t.rail || !moving(pin.node) || (psu && device.pins.len() == 2 && smooth(pin.node)))
}

pub fn build(program: &Program) -> Result<PartitionBuild, BoError> {
    build_joined(program, &mut Vec::new())
}

/// [`build`], with each pair of nodes in `tied` in one partition: comparator
/// inputs of a wired CTL found, once every partition's kind was known, in
/// stepped ones of their own.
fn build_joined(program: &Program, tied: &mut Vec<(usize, usize)>) -> Result<PartitionBuild, BoError> {
    let n = program.node_count;
    let (mut fixed, mut resolved, anchor_nodes) = derive_fixed_nodes(program, n)?;
    let rail = classify_hub(program, &fixed, &resolved, &anchor_nodes)?;
    check_signal_gens(program)?;
    if let Some(r) = rail {
        // The rail is neither fixed nor free (Rails point 1): outside exact
        // mode the union-find skips it as it skips a fixed node, so every
        // `fixed[node].is_none()` test below reads it as not free, and a
        // stamp reads it through the live boundary. In exact mode it is free.
        if !r.exact {
            fixed[r.rail] = Some(r.u0);
        }
        // The hub joins the propagation forest as the source of its rail, so
        // the source-current walk computes its current by KCL at the rail
        // (Rails point 5: `-I` in CV, and the battery's branch current).
        resolved.push(ResolvedSource { device_index: r.device, parent_node: r.ret, child_node: r.rail, parent_is_pos: false });
    }

    // Every free IC supply (`vcc`/`gnd`) node — used below to promote a
    // ClosedForm partition that holds one to Stepped (contract point 3).
    // Collected in the SAME pass that unions an IC's driver/pull pins with
    // it, so this pass never has to re-decode an IC's pin flags a second
    // time. `fixed` is all this pass needs (not `local_index`, built after
    // every union below), matching the switch-family union loop's own
    // "topology only needs `fixed`" shape.
    let mut ic_free_supply_nodes: Vec<usize> = Vec::new();

    let mut uf = UnionFind::new(n);
    // LEDs point 4: junction by junction, as a resistor's two ends are
    // joined. Kept for the classification below.
    let junctions = program_junctions(program);
    for j in &junctions {
        if j.stamped() && fixed[j.anode].is_none() && fixed[j.cathode].is_none() {
            uf.union(j.anode, j.cathode);
        }
    }
    for device in &program.devices {
        // The pairs a resistor-like device can ever carry a conductance
        // between, for topology only (the stamp reads its current params,
        // `devices::stamp`). W1g: a latched fuse stamps nothing, but
        // membership is fixed at load (W1g point 12), so its two ends stay
        // joined; a current source always joins its two pins (R56 9), its
        // stamp needing both ends in one partition.
        let pair = |uf: &mut UnionFind, pa: usize, pb: usize| {
            let (u, w) = (device.pins[pa].node, device.pins[pb].node);
            if fixed[u].is_none() && fixed[w].is_none() {
                uf.union(u, w);
            }
        };
        match devices::union_rule(device.kind).filter(|_| joins(device)) {
            Some(devices::Union::Pair(pa, pb)) => {
                pair(&mut uf, pa, pb);
                continue;
            }
            Some(devices::Union::Channels) => {
                // Four isolated resistors: each channel on its own, never one
                // channel with another (W1h H1a).
                for (pa, pb) in devices::ARRAY_CHANNEL_PINS {
                    pair(&mut uf, pa, pb);
                }
                continue;
            }
            Some(devices::Union::Whole) => {
                // Every free pin of this device joins the SAME partition,
                // however many contacts separate them and regardless of which
                // of the device's other pins are fixed (this module's doc
                // comment) — union the first free pin found with every other
                // one, which is enough to merge them all under union-by-size.
                let mut free_pins = device.pins.iter().map(|p| p.node).filter(|&node| fixed[node].is_none());
                if let Some(first) = free_pins.next() {
                    for node in free_pins {
                        uf.union(first, node);
                    }
                }
                continue;
            }
            None => {}
        }
        if !digital::is_ic(device.kind) {
            continue;
        }
        // W1c contract point 2: "the union-find also joins each free
        // output-capable pin, and each free OPEN FLOATING_INPUT pin, with
        // every free supply pin of the same IC." `IcRecord::from_device` is
        // safe to call unconditionally here: `program.rs`'s reader has
        // already validated this device against `kinds::shape`'s IC shape
        // (pin/param/blob counts, flag codes) before `partition::build` ever
        // runs (`digital::mod`'s own doc comment on `from_device`). W1d
        // widened this from combinational-only to every IC kind
        // (`digital::is_ic`): a sequential/memory IC's own output-capable
        // and floating-input pins join its supply exactly the same way.
        let ic = digital::IcRecord::from_device(device);
        let free_supply: Vec<usize> =
            [ic.vcc.node, ic.gnd.node].into_iter().filter(|&node| fixed[node].is_none()).collect();
        ic_free_supply_nodes.extend(&free_supply);

        let output_capable = digital::output_capable(ic.kind);
        let free_driver_pull_nodes = output_capable
            .iter()
            .map(|&i| ic.logic[i].node)
            // Point 6's pull never applies to an OPEN_HIGH pin ("IC_OPEN_HIGH_PINS
            // gets no pull at all"), so such a pin never stamps anything and
            // has no business joining this union either — matching
            // `digital::floating::pull`'s own eligibility test exactly (minus
            // its `powered` check, which is a runtime fact, not a topology
            // one: partition membership is fixed at load regardless of
            // whether the IC happens to be powered at that instant).
            .chain(ic.logic.iter().filter(|p| p.open && p.floating_input && !p.open_high).map(|p| p.node))
            // EDGEIC6c: an HD44780's line pull-ups stamp from its `vdd`.
            .chain(digital::pullup_pins(&ic).map(|i| ic.logic[i].node))
            .filter(|&node| fixed[node].is_none());
        for node in free_driver_pull_nodes {
            for &supply in &free_supply {
                uf.union(supply, node);
            }
        }
        // W1e follow-up, gap 2: an output-capable pin on a fixed, non-datum
        // node is not in any partition, so nothing above joined it to the
        // supply, yet its driver stamps `1/R_out` from that fixed node into
        // whichever supply is free (HIGH into `vcc`, LOW into `gnd`, and a
        // 555's OUT into both). `devices::ics::register` hands such a driver
        // the partition of its free supply, and a driver dirties exactly one
        // partition, so with both supplies free they must share it or a
        // commit that moves the stamp from `vcc` to `gnd` would re-solve
        // only one side. A pin on the datum stamps nothing (finding 9), so
        // it never needs this.
        if free_supply.len() == 2 && output_capable.iter().any(|&i| drives_a_fixed_node(&ic, i, &fixed)) {
            uf.union(free_supply[0], free_supply[1]);
        }
    }

    // A signal on one input of a 555 whose CTL is wired ([`control_pairs`]):
    // the two inputs, and pin 1 where it has a tap, then share a partition, so
    // one trial step carries them all and their difference is searched at one
    // instant ([`fed_by_ramp`]).
    // Repeated, since a join can carry the signal to another 555's input.
    let control = control_pairs(program);
    // What is wired together, before the joins: a partition of several of
    // these is solved at one instant, but no current passes between them. A
    // decline for what a device is wired to asks this, not the partition.
    let circuits = (!control.is_empty()).then(|| group(&mut uf, &fixed));
    tied.iter().for_each(|&(a, b)| uf.union(a, b));
    let ramps = if control.is_empty() { Vec::new() } else { ramp_moved(program, &resolved) };
    let (partitions, local_index) = loop {
        let (partitions, local_index) = group(&mut uf, &fixed);
        if !ramps.contains(&true) {
            break (partitions, local_index);
        }
        if let Some(node) = control.iter().flat_map(|c| [c.0, c.1, c.2]).find(|&node| ramps[node]) {
            return Err(BoError::unsupported_topology(format!("ne555: node {node} is moved by a waveform source beside a wired CTL and has no tap (`expand_control_taps`)")));
        }
        let reads = partition_reads(program, &partitions, &local_index, &fixed, &junctions);
        let mut joined = false;
        for &(cv, pin, reference) in &control {
            let part = |node: usize| local_index[node].map(|(p, _)| p);
            let parts = [cv, pin, reference].map(part);
            if !parts.iter().flatten().any(|&p| fed_by_ramp(&reads[p], &ramps)) {
                continue;
            }
            for node in [pin, reference] {
                if part(cv).is_some() && part(node).is_some() && part(cv) != part(node) {
                    uf.union(cv, node);
                    joined = true;
                }
            }
        }
        if !joined {
            break (partitions, local_index);
        }
    };

    let circuits = circuits.filter(|(c, _)| c.len() != partitions.len());
    let (circuits, circuit_of) = circuits.as_ref().map_or((&partitions, &local_index), |(c, l)| (c, l));

    let mut capacitor_count = vec![0usize; partitions.len()];
    for device in &program.devices {
        if device.kind != kinds::CAPACITOR {
            continue;
        }
        let (u, w) = (device.pins[0].node, device.pins[1].node);
        if u == w {
            // Self-shorted (contract point 2): both terminals land on the
            // SAME node, free or fixed (gnd included) — its companion stamps
            // cancel exactly like classic's `stampConductance` with `i==j`,
            // so it stamps nothing, publishes 0 and must not count toward
            // this node's partition classification (an otherwise-Static
            // node must not be pulled into ClosedForm/Stepped by a capacitor
            // that never actually contributes to the matrix), nor can it
            // ever be the DISTINCT-fixed-nodes case just below — that one is
            // for a capacitor with no free terminal AT ALL, not one whose
            // single shared terminal happens to be fixed.
            continue;
        }
        match (local_index[u], local_index[w]) {
            (Some((p, _)), _) | (_, Some((p, _))) => capacitor_count[p] += 1,
            // Rule 2a: both terminals are FIXED, DISTINCT nodes (a
            // decoupling capacitor straight across an ideal supply — not
            // rule 2's self-shorted case, already handled above). It
            // belongs to no partition and is not `ERR_UNSUPPORTED_TOPOLOGY`:
            // its terminal voltage `dV` never moves (no fixed-node voltage
            // is live in W1b), so it evolves on its own, exactly.
            // `solve::mod::PartitionedSolver` is the only place that ever
            // looks at this device again.
            (None, None) => {}
        }
    }

    // Decision 14 (W1 plan row B2/B3): classify by capacitor count, then fold
    // in `FORCE_STEPPED` — a test-only override, core/README.md's Options
    // table key 4 — which sends every single-capacitor `ClosedForm`
    // partition down the general stepped path instead, so the same fixture
    // can be run both ways to compare the exact closed form against the
    // BE/trap step-doubling controller (W1 plan row B3's verify step: "the
    // RC/RL discrete-conservation benchmarks under `FORCE_STEPPED`").
    // `Stepped` (already >= 2 capacitors, or nonlinear once W1c+ adds a
    // nonlinear kind) is left alone: forcing an already-stepped partition to
    // itself is a no-op.
    let multi_capacitor_partitions = capacitor_count.iter().filter(|&&c| c >= 2).count();

    // W1c contract point 3: "A dynamic partition holding a free IC supply
    // node is stepped" — R_out then moves with that partition's own solved
    // state, which only the general BE/trap path (never the exact
    // closed-form one) can re-stamp from. Computed from `ic_free_supply_nodes`
    // (collected in the union pass above) against the now-final `local_index`,
    // same shape as `capacitor_count`'s own per-partition accumulation.
    // A dynamic partition that must be stepped rather than closed-form
    // (W1c point 3): it holds a free IC supply node, whose R_out moves with
    // the partition's state, or a 74LS245 a/b pin (below), or (W1e, LEDs
    // point 5) a stamped junction: the exact exponential needs a linear
    // network, so an LED beside one capacitor is stepped.
    let mut must_step = vec![false; partitions.len()];
    let mut holds_junction = vec![false; partitions.len()];
    for j in junctions.iter().filter(|j| j.stamped()) {
        // A junction across two fixed nodes matches neither arm: it belongs
        // to no partition. With one free end the junction sits in that end's
        // partition, and with two the union above made them the same one.
        for node in [j.anode, j.cathode] {
            if let Some((p, _)) = local_index[node] {
                holds_junction[p] = true;
                must_step[p] = true;
            }
        }
    }
    for &node in &ic_free_supply_nodes {
        if let Some((p, _)) = local_index[node] {
            must_step[p] = true;
        }
    }
    // A 74LS245's a/b pins (and, W1d, an EEPROM's io0..io7) are read AND
    // driven, so the closed-form crossing watch cannot cover them: watching
    // a pin its own IC drives makes the crossing solve divide by a
    // near-zero coupling (solve/mod.rs, `register_ic_read_pin_watches`). A
    // stepped partition re-reads its ICs after every step instead, so a
    // partition holding one is stepped (core/README.md, W1c point 3 /
    // W1d memories point 1: "the EEPROM's io pins ... follow the 74ls245
    // rule").
    for device in &program.devices {
        if !digital::is_read_and_driven(device.kind) {
            continue;
        }
        let ic = digital::IcRecord::from_device(device);
        for &i in digital::output_capable(ic.kind) {
            if let Some((p, _)) = local_index[ic.logic[i].node] {
                must_step[p] = true;
            }
        }
    }

    // W1h H4b, H4c (R56 5, 6): an inductive state (an inductor's or a
    // coupled inductor's winding current) and a thermistor's body temperature
    // are integrated by the stepped solver only, so a partition holding one
    // is stepped whatever its capacitor count, a Static one (resistors and an
    // inductor, no capacitor) included. A self-shorted two-pin one stamps
    // nothing and counts nothing (the capacitor's rule 2); an inductor across
    // two fixed nodes belongs to no partition (rule 2a's analogue,
    // `solve::FixedPairInductor`).
    let mut state_device = vec![false; partitions.len()];
    let mut state_circuit = vec![false; circuits.len()];
    for device in &program.devices {
        match device.kind {
            kinds::INDUCTOR => {
                // P0MAG2: a self-shorted one on a free node is its
                // partition's stepped state too (no voltage, its body relaxes
                // to the ambient).
                let (u, w) = (device.pins[0].node, device.pins[1].node);
                if let Some((p, _)) = local_index[u].or(local_index[w]) {
                    state_device[p] = true;
                    state_circuit[circuit_of[u].or(circuit_of[w]).expect("free in one, free in both").0] = true;
                }
            }
            // Both windings carry state whatever either's pins are (`M`
            // couples them), and every free pin is in one partition (`Whole`).
            kinds::COUPLED_INDUCTOR => {
                if let Some(node) = device.pins.iter().map(|pin| pin.node).find(|&node| local_index[node].is_some()) {
                    state_device[local_index[node].expect("just found").0] = true;
                    state_circuit[circuit_of[node].expect("free in one, free in both").0] = true;
                }
            }
            // W1h H4c (R56 5): the thermistor's body temperature is a
            // stepped state too; where it has no partition it declines below.
            kinds::THERMISTOR => {
                // P0MAG2: a self-shorted one on a free node is its
                // partition's stepped state too (no voltage, its body relaxes
                // to the ambient).
                let (u, w) = (device.pins[0].node, device.pins[1].node);
                if let Some((p, _)) = local_index[u].or(local_index[w]) {
                    state_device[p] = true;
                    state_circuit[circuit_of[u].or(circuit_of[w]).expect("free in one, free in both").0] = true;
                }
            }
            _ => {}
        }
    }

    // D-K 1.3: a device kernel classifies as a junction does (nonlinear: a
    // capacitor-free partition is Static and iterated, one beside a single
    // capacitor is stepped), and a kernel with charges as a capacitor does,
    // so its partition steps whatever its capacitor count.
    // A charged one (N4 item 2) steps as a capacitor's partition does, not
    // as a winding's (`state_device`, whose two-state decline is not its:
    // the SLIDING decline below keeps it out of the two-state paths).
    let mut holds_kernel = vec![false; partitions.len()];
    let mut charged_kernel = vec![false; partitions.len()];
    for device in program.devices.iter().filter(|d| devices::kernel::is_kernel_kind(d.kind)) {
        if let Some((p, _)) = device.pins.iter().find_map(|pin| local_index[pin.node]) {
            holds_kernel[p] = true;
            must_step[p] = true;
            // W3-C: a regime kernel steps too, whatever its capacitor count:
            // its latch is state the stepped regime machinery (W3-G..G3)
            // locates, commits, journals and carries; a capacitor-free
            // partition would otherwise be Static, where no regime is held
            // (the static placement W3-G left open).
            charged_kernel[p] |= devices::kernel::is_dynamic_kind(device.kind) || devices::kernel::is_regime_kind(device.kind);
        }
    }

    let force_stepped = program.options.force_stepped;
    let mut kinds_by_partition: Vec<PartitionKind> = capacitor_count
        .into_iter()
        .map(classify)
        .enumerate()
        .map(|(p, kind)| {
            if state_device[p] || charged_kernel[p] || (kind == PartitionKind::ClosedForm && (force_stepped || must_step[p])) {
                PartitionKind::Stepped
            } else {
                kind
            }
        })
        .collect();

    // W1f: which non-free nodes can move after load (Rails point 7), and
    // which a resolved ramp moves (Sources point 3), walking the forest in
    // resolution order so a source stacked on a moving node moves too.
    let mut live = vec![false; n];
    let mut ramp_node = vec![false; n];
    // W1h H3b: the nodes a `signal_gen` sine moves, and how many waveform
    // sources move each node (the sine's crossing search needs it alone).
    let mut sine_node = vec![false; n];
    let mut waves_above = vec![0u32; n];
    // PSUNL5 (N21 item 2.4): the nodes every waveform source above moves
    // continuously, by resolved ramps alone (a pulse whose rise and fall are
    // both resolved): piecewise linear, so a rail charge pair's far pin
    // there adds a constant `C m` to the rail's CC drive between corners.
    let mut smooth_node = vec![true; n];
    for r in &resolved {
        let device = &program.devices[r.device_index];
        if rail.is_some_and(|t| t.device == r.device_index) {
            continue;
        }
        smooth_node[r.child_node] = smooth_node[r.parent_node] && (!is_waveform(device.kind) || continuous_ramps(device));
        live[r.child_node] = live[r.parent_node] || is_waveform(device.kind);
        ramp_node[r.child_node] = ramp_node[r.parent_node] || has_resolved_ramp(device);
        sine_node[r.child_node] = sine_node[r.parent_node] || is_sine(device);
        waves_above[r.child_node] = waves_above[r.parent_node] + u32::from(is_waveform(device.kind));
        if sine_node[r.child_node] && waves_above[r.child_node] > 1 {
            return Err(BoError::unsupported_topology(format!(
                "signal_gen sine (component {}) stacked with another waveform source: its crossing search is for one sine alone",
                device.component_index
            )));
        }
    }
    // A sine is no line: a reader of it is stepped whatever its kind
    // (below), and a stamp across it and another fixed node, or an IC whose
    // supply it moves (thresholds that follow the supply between events),
    // has no port.
    for device in &program.devices {
        if digital::is_ic(device.kind) {
            let ic = digital::IcRecord::from_device(device);
            if sine_node[ic.vcc.node] || sine_node[ic.gnd.node] {
                return Err(BoError::unsupported_topology(format!(
                    "{} (component {}) supplied from a signal_gen sine: not ported",
                    kinds::shape(device.kind).map_or("IC", |s| s.name),
                    device.component_index
                )));
            }
        }
    }
    let ramp_node: Vec<bool> = ramp_node.iter().zip(&sine_node).map(|(&r, &s)| r || s).collect();
    if let Some(t) = rail {
        if !t.exact {
            live[t.rail] = true;
        }
    }
    // A capacitor or LED junction across a sine's node and another non-free
    // node would follow the sine in a closed form nobody ported (Sources
    // point 3). Across a resolved ramp both are ported (RAMP6, R178): the
    // capacitor follows the ramp's line in closed form (the solver's
    // `FixedPairCapacitor`), the junction is read at the ramp's value.
    for device in &program.devices {
        if device.kind != kinds::CAPACITOR {
            continue;
        }
        let (u, w) = (device.pins[0].node, device.pins[1].node);
        if u != w && fixed[u].is_some() && fixed[w].is_some() && (sine_node[u] || sine_node[w]) {
            return Err(BoError::unsupported_topology(format!(
                "capacitor (component {}) across a signal_gen sine: its response is not ported",
                device.component_index
            )));
        }
    }
    for j in junctions.iter().filter(|j| j.stamped()) {
        if fixed[j.anode].is_some() && fixed[j.cathode].is_some() && (sine_node[j.anode] || sine_node[j.cathode]) {
            return Err(BoError::unsupported_topology(format!(
                "LED junction (component {}) across a signal_gen sine: its response is not ported",
                program.devices[j.device].component_index
            )));
        }
    }
    let reads = partition_reads(program, &partitions, &local_index, &fixed, &junctions);
    let reads_apart = (circuits.len() != partitions.len()).then(|| partition_reads(program, circuits, circuit_of, &fixed, &junctions));
    let circuit_reads = |c: usize| &reads_apart.as_ref().unwrap_or(&reads)[c];
    let hub: Vec<bool> = match rail {
        Some(t) if !t.exact => reads.iter().map(|nodes| nodes.binary_search(&t.rail).is_ok()).collect(),
        _ => vec![false; partitions.len()],
    };
    // W1h H4b (R56 6): a winding on the hub rail is not ported (the rail's
    // segment and CC step carry no inductive state), nor an inductor across a
    // fixed pair whose voltage moves after load (a ramp, a waveform, the
    // rail): it belongs to no partition, and its closed form
    // (`solve::FixedPairInductor`) holds only for a constant `V`. A coupled
    // inductor with no free pin has nowhere to keep its two currents. All fall
    // back to classic. A coupled inductor with a free pin is stepped state of
    // that pin's partition whatever moves its other winding (P0-MAG): the
    // partition reads every fixed pin of it (`partition_reads`), so it is
    // stepped and each step reads that winding's voltage at its own instant.
    for device in &program.devices {
        if device.kind == kinds::COUPLED_INDUCTOR && device.pins.iter().all(|p| fixed[p.node].is_some()) {
            return Err(BoError::unsupported_topology(format!("coupled_inductor (component {}) with every pin on a fixed node: not ported", device.component_index)));
        }
        for (u, w) in inductive_windings(device) {
            if u == w {
                continue;
            }
            let name = kinds::shape(device.kind).map_or("inductor", |s| s.name);
            if rail.is_some_and(|t| u == t.rail || w == t.rail) {
                return Err(BoError::unsupported_topology(format!("{name} (component {}) with a pin on the hub rail: not ported (R56 6)", device.component_index)));
            }
            if device.kind == kinds::INDUCTOR && fixed[u].is_some() && fixed[w].is_some() && (live[u] || live[w] || ramp_node[u] || ramp_node[w]) {
                return Err(BoError::unsupported_topology(format!("{name} (component {}) across a fixed pair that moves: its response is not ported (R56 6)", device.component_index)));
            }
        }
    }
    // W1h H4c: a thermistor's body temperature is stepped state with no
    // closed form (`P = V^2 / R(T)`). One with no partition across two
    // fixed, distinct nodes integrates it on its own for a constant `V`
    // (P0-MAG, `solve::FixedPairThermistor`), so it declines only where that
    // pair moves after load (a ramp, a waveform, the rail). A self-shorted one
    // (one node) has no voltage whatever moves its node, so its body relaxes
    // to the ambient as a fixed pair's with `V = 0` on a fixed node, or as
    // its partition's stepped state on a free one (P0MAG2). One in a
    // partition on the hub rail, in
    // either rail mode, whose band bounds (`solve::curvature`) read no
    // partition state. All fall back to classic.
    for device in program.devices.iter().filter(|d| d.kind == kinds::THERMISTOR) {
        let (u, w) = (device.pins[0].node, device.pins[1].node);
        let part = circuit_of[u].or(circuit_of[w]).map(|(p, _)| p);
        let on_rail = |p: usize| rail.is_some_and(|t| circuits[p].contains(&t.rail) || circuit_reads(p).binary_search(&t.rail).is_ok());
        match part {
            None if u == w => {}
            None if live[u] || live[w] || ramp_node[u] || ramp_node[w] => {
                return Err(BoError::unsupported_topology(format!("thermistor (component {}) across a fixed pair that moves: its body temperature is integrated for a constant voltage only (R56 5)", device.component_index)))
            }
            None => {}
            Some(p) if on_rail(p) => return Err(BoError::unsupported_topology(format!("thermistor (component {}) on the hub rail's partition: not ported", device.component_index))),
            Some(_) => {}
        }
    }
    // P0-MAG (not on the W1h branch): a partition holding a free IC supply
    // steps a sliding chip's two states as one joint system (rulings R103
    // (b), R113 (3)), which shares a capacitor's node between the states but
    // has no inductive or thermal state; until that is ruled, a winding or a
    // thermistor in such a partition falls back to classic. One only joined
    // to it (`circuits`) reads the same in both states, and steps as ever.
    for &node in &ic_free_supply_nodes {
        if let Some((c, _)) = circuit_of[node] {
            if state_circuit[c] {
                return Err(BoError::unsupported_topology(format!("an inductor or thermistor in the partition of an IC's free supply (node {node}): the sliding chip's two-state step carries no inductive or thermal state, not ported")));
            }
        }
    }
    // A partition that reads a ramping node is stepped, so each step reads
    // the boundary at its own instant, unless it is a linear closed-form
    // reader: its segment is then driven exactly by the ramp's straight line
    // (Sources point 3, R3 (b)). Membership and classification stay fixed at
    // load.
    let ramp_bound = ramp_nonlinear_readers(program, &local_index, &ramp_node, &hub, rail.filter(|t| !t.exact).map(|t| t.rail));
    // Both inputs of a wired CTL's comparator beside a signal, or joined for
    // being stepped (below): stepped, so that every trial is searched for the
    // two meeting (`stepped`'s `sine_extremum_reach` and `interior_crossing`).
    let mut control_signal = vec![false; partitions.len()];
    for &(cv, pin, _) in &control {
        if let (Some((p, _)), Some((q, _))) = (local_index[cv], local_index[pin]) {
            control_signal[p] |= p == q && (fed_by_ramp(&reads[p], &ramp_node) || tied.iter().any(|j| local_index[j.0].is_some_and(|(j, _)| j == p)));
        }
    }
    // R178: a Static partition stepped only for its ramp reads is stepped
    // only inside its ramp windows (`ramp_windowed`): outside them the ramp
    // is flat, and a partition with no state is then its static solution.
    let ic_supplies_local = ic_supplies_local(program, &local_index, partitions.len(), rail.map(|t| t.rail));
    let mut ramp_windowed = vec![Vec::new(); partitions.len()];
    for (p, nodes) in reads.iter().enumerate() {
        let line_only = !nodes.iter().any(|&node| sine_node[node]);
        if nodes.iter().any(|&node| ramp_node[node]) && !(line_only && kinds_by_partition[p] == PartitionKind::ClosedForm && !hub[p] && !ramp_bound[p] && !control_signal[p]) {
            if line_only && kinds_by_partition[p] == PartitionKind::Static && !control_signal[p] && !hub[p] && !holds_junction[p] && !holds_kernel[p] && ic_supplies_local[p] {
                ramp_windowed[p] = nodes.iter().copied().filter(|&node| ramp_node[node]).collect();
            }
            kinds_by_partition[p] = PartitionKind::Stepped;
        }
    }
    // Exact mode: the rail's own partition carries the hub source, whose
    // SoC and regime advance per committed step (Rails point 9), so it has
    // steps whenever it holds a capacitor: a closed form has none. A
    // battery's SoC is state on its own (the owner's rule, 2026-10-15): E
    // and r move with it, so a static partition, solved only at events,
    // would hold the rail and the draw at their load values and charge SoC
    // at that frozen current. Its partition is stepped whatever else it
    // holds, with `r = 0` too, where `u = E(soc)` moves the same way.
    if let Some(t) = rail {
        if t.exact {
            if let Some((p, _)) = local_index[t.rail] {
                let battery = program.devices[t.device].kind == kinds::BATTERY_PACK;
                if kinds_by_partition[p] == PartitionKind::ClosedForm || battery {
                    kinds_by_partition[p] = PartitionKind::Stepped;
                }
            }
        }
    }

    // W1e follow-up, gap 1 (W1c point 4): a closed-form node cannot be
    // watched against a supply that moves between events, because the
    // closed-form crossing is solved once for a fixed threshold. A free
    // supply in a Stepped partition is exactly that (a Static one only moves
    // at events, and the watch is re-aimed then), and so is one a source
    // ramps. So a ClosedForm partition holding a watched read pin of an IC
    // with such a supply is promoted to Stepped, where the watch follows the
    // supply (`solve::stepped`).
    // One pass is enough: a promoted partition holds no free IC supply
    // (that would already have made it Stepped above), so the promotion
    // never creates a new Stepped supply for a later IC, and it never turns
    // a Static partition dynamic.
    for device in &program.devices {
        if !digital::is_ic(device.kind) {
            continue;
        }
        let ic = digital::IcRecord::from_device(device);
        let supply_moves =
            [ic.vcc.node, ic.gnd.node].iter().any(|&node| ramp_node[node] || matches!(local_index[node], Some((p, _)) if kinds_by_partition[p] == PartitionKind::Stepped));
        if !supply_moves {
            continue;
        }
        for i in 0..ic.logic.len() {
            if !is_watched_read_pin(&ic, i) {
                continue;
            }
            if let Some((p, _)) = local_index[ic.logic[i].node] {
                if kinds_by_partition[p] == PartitionKind::ClosedForm {
                    kinds_by_partition[p] = PartitionKind::Stepped;
                }
            }
        }
    }

    // A wired 555 CTL and TRIG or THR both on a capacitor: the reference moves
    // while the pin does. Where both are closed forms on the same footing
    // (both on the rail or neither, no ramp, pin 1 still) their difference is
    // a sum of known exponentials, whose crossing is solved exactly
    // (`closed_form::ClosedFormSolver::watch_control`). Anywhere else, and
    // beside a stepped one, they are stepped in one partition: a step of
    // either would have the chip read the other at another instant, and two
    // chips on one CTL each other's. The kinds are only known here, so the
    // partitions are built again with the two joined, until none is left.
    // Repeated until nothing changes: a partition stepped for one 555 can hold
    // a pin of another whose pair was exact until then.
    let joined = tied.len();
    loop {
        tied.truncate(joined);
        let mut changed = false;
        for &(a, b, gnd) in &control {
            let dynamic = |node: usize| local_index[node].map(|(p, _)| p).filter(|&p| kinds_by_partition[p] != PartitionKind::Static);
            let (Some(p), Some(q)) = (dynamic(a), dynamic(b)) else { continue };
            let pin1_still = match local_index[gnd] {
                None => !ramp_node[gnd] && rail.is_none_or(|t| t.rail != gnd),
                Some((g, _)) => kinds_by_partition[g] == PartitionKind::Static && !hub[g],
            };
            let exact = hub[p] == hub[q] && pin1_still && [p, q].iter().all(|&r| kinds_by_partition[r] == PartitionKind::ClosedForm && !reads[r].iter().any(|&n| ramp_node[n]));
            if exact {
                continue;
            }
            if p != q {
                tied.push((a, b));
            }
            if dynamic(gnd).is_some_and(|g| g != p) {
                tied.push((a, gnd));
            }
            for r in [p, q] {
                changed |= kinds_by_partition[r] != PartitionKind::Stepped;
                kinds_by_partition[r] = PartitionKind::Stepped;
            }
        }
        if !changed {
            break;
        }
    }
    if tied.len() > joined {
        return build_joined(program, tied);
    }

    // Ruling R59 (1) (B): with no rail capacitor a bench PSU in CC sets its
    // rail from the draws alone, so a closed-form hub partition's capacitor
    // carries the rail with it, and its segment, aimed at a rail it holds
    // fixed, goes stale as soon as the rail follows the capacitor: re-aimed
    // every `RAIL_DRIFT_V` of the rail's own motion, a 5.8 uF capacitor 0.45
    // ohm from a 1.3 A rail took 2.2M rail events for 6.3 ms (cold 742 tpl
    // 3). Such a partition is stepped with the rail as an unknown
    // (`stepped::CcRail`) while the PSU is in CC, and a closed form in CV,
    // where the rail is its fixed boundary (stepped at load in CV too, 35 CV
    // boards ran ~10x slower). A rail capacitor makes the rail a segment of
    // its own (Rails point 4), and a battery has no CC.
    let cc_switch: Vec<bool> = match rail {
        Some(t) if !t.exact && program.devices[t.device].kind == kinds::BENCH_PSU => {
            let rail_capacitor = program.devices.iter().filter(|d| d.kind == kinds::CAPACITOR).any(|d| {
                let (a, b) = (d.pins[0].node, d.pins[1].node);
                a != b && (a == t.rail || b == t.rail) && fixed[a].is_some() && fixed[b].is_some()
            });
            (0..partitions.len()).map(|p| !rail_capacitor && hub[p] && kinds_by_partition[p] == PartitionKind::ClosedForm).collect()
        }
        _ => vec![false; partitions.len()],
    };

    // N2 (D-K section 4) stamps a memoryless device kernel in every
    // partition a junction can sit in: Static, Stepped (beside capacitors),
    // on the hub rail's column and in exact mode's rail partition. Three
    // placements still decline, each with its own tag (`kernel_tests`):
    // a kernel with charges (`DYNAMIC`: no charge history is integrated or
    // journalled yet); a kernel in a partition holding a free IC supply
    // node, whose sliding chip's two solves blend junction currents at its
    // duty but not a kernel's (N1V item 1); and a kernel with every pin
    // fixed and one of them moving (the rail, a live or ramped source): a
    // direct device of the rail's scalar Newton, not yet built.
    //
    // N2V item 5: a chip slides wherever its supply moves (a free node, the
    // rail, a live or ramped source), and a partition it touches only
    // through a logic pin is solved in its two states too (R103 (b),
    // `two_state_view`), its junction currents blended at the duty. The
    // sliding decline covers every partition holding any pin of such a
    // chip, its supply's own included.
    let on_rail = |node: usize| rail.is_some_and(|t| t.rail == node);
    let moving = |node: usize| live[node] || ramp_node[node] || on_rail(node);
    let smooth = |node: usize| !on_rail(node) && smooth_node[node];
    let mut beside_sliding = vec![false; circuits.len()];
    if program.devices.iter().any(|d| devices::kernel::is_kernel_kind(d.kind)) {
        for device in program.devices.iter().filter(|d| digital::is_ic(d.kind)) {
            let ic = digital::IcRecord::from_device(device);
            if [ic.vcc.node, ic.gnd.node].into_iter().any(|node| fixed[node].is_none() || moving(node)) {
                for pin in &device.pins {
                    if let Some((q, _)) = circuit_of[pin.node] {
                        beside_sliding[q] = true;
                    }
                }
            }
        }
    }
    let mut rail_capacitor_kernels: Vec<usize> = Vec::new();
    for (d, device) in program.devices.iter().enumerate().filter(|(_, d)| devices::kernel::is_kernel_kind(d.kind)) {
        let part = device.pins.iter().find_map(|pin| local_index[pin.node]).map(|(p, _)| p);
        // N4 item 2: a kernel with charges steps as a capacitor does; the
        // two-state paths (which assume capacitor-only state) stay behind
        // the SLIDING decline below.
        let declined = {
            match part {
                Some(p) => {
                    debug_assert_ne!(kinds_by_partition[p], PartitionKind::ClosedForm, "a kernel's partition steps or iterates");
                    // FLOATSRC2: a linear, stateless, regime-free and
                    // charge-free kind stamps the same in either power state
                    // of a chip beside it, so both two-state paths hold it
                    // (`static_part`'s per-state `solve_once` with the placed
                    // kernels; the stepped `capacitor_state_only`).
                    let circuit = device.pins.iter().find_map(|pin| circuit_of[pin.node]).expect("free in one, free in both").0;
                    (beside_sliding[circuit] && !devices::kernel::is_sliding_exempt_kind(device.kind)).then_some(KERNEL_DECLINE_SLIDING)
                }
                // N11 item 1: a memoryless kernel with every pin fixed and
                // one on a live or ramped source is read at the published
                // voltages as a resistor there is (the static walk,
                // `kcl_kernels`), and on the hub rail is a direct device of
                // its scalar Newton (`Hub::direct_kernels`). N12 item 1: one
                // with charges on live and ramped sources too, its charge
                // following the ideal sources (`C(v) dv/dt`,
                // `ChargeAt`). N13 item 1: on a cell's hub rail too, its
                // charge following the algebraic rail as the twin rail
                // capacitor's does (`kernel_rail_rate`). N14 item 1: on a
                // bench supply's rail a plain capacitor kernel to a node
                // nothing moves is one of the rail capacitors, as its twin
                // (`capacitor_kernel`; `solve` places it beside them, and
                // `classify_hub` refuses the twin to a waveform's node).
                // PSUNL (N21 item 2.1): a nonlinear charge-only pair there
                // too, at its `dq/dv` (`charge_pair`); PSUNL2: with a
                // current beside it (2.2) or three or more terminals (2.3).
                // Still to build: a far pin that moves (2.4), a charge that
                // is not conserved pairs (skew, a datum's).
                None => {
                    // N17 item 4: no pin of a kernel here is in a partition,
                    // and in exact mode the rail always is (`classify_hub`
                    // refuses a fixed rail, only `!exact` fixes it above, and
                    // every free node from 1 up gets a `local_index`), so a
                    // kernel reaching this branch with a rail pin is outside
                    // exact mode: `rail_capacitor_kernel`'s `!t.exact`
                    // never declines a kernel the guard before N16 accepted.
                    debug_assert!(rail.is_none_or(|t| !t.exact || device.pins.iter().all(|pin| pin.node != t.rail)), "an exact-mode rail pin outside every partition");
                    let psu_rail = rail.is_some_and(|t| program.devices[t.device].kind != kinds::BATTERY_PACK);
                    if rail_capacitor_kernel(program, device, rail, &local_index, &moving, &smooth) {
                        rail_capacitor_kernels.push(d);
                    }
                    (devices::kernel::is_dynamic_kind(device.kind) && device.pins.iter().any(|pin| on_rail(pin.node)) && psu_rail && !rail_capacitor_kernels.contains(&d)).then_some(KERNEL_DECLINE_DIRECT)
                }
            }
        };
        // W3-G: a regime kind steps or declines (HUBREG: on a hub rail too).
        let declined = declined.or_else(|| {
            let stepped = part.is_some_and(|p| kinds_by_partition[p] == PartitionKind::Stepped);
            // HUBREG: a regime kernel on the rail made the hub exact
            // (`classify_hub`), so the rail is free and in its partition.
            debug_assert!(!devices::kernel::is_regime_kind(device.kind) || rail.is_none_or(|t| t.exact || device.pins.iter().all(|pin| pin.node != t.rail)), "a regime kernel on a rail the shortcut solves");
            (devices::kernel::is_regime_kind(device.kind) && !stepped).then_some(KERNEL_DECLINE_REGIME)
        });
        if let Some(tag) = declined {
            return Err(BoError::unsupported_topology(format!("device kernel (component {}): {tag}", device.component_index)));
        }
    }

    // W1c step 2b (this worker's own scope, README's "Kernel semantics: the
    // digital core (W1c)" contract point 2's stamping half): an IC driver or
    // floating pull landing in a non-`Static` partition used to be declined
    // outright ("ic stamp in a dynamic partition (W1c step 2b)"), because
    // `solve::closed_form`/`solve::stepped` did not yet know how to stamp an
    // IC. They do now (`solve::stamp_ics_into_dyn`, called from both
    // modules' own segment/step builders), so nothing here needs to reject
    // this topology any more — every partition kind accepts every IC
    // footprint the union rule above can produce.
    Ok(PartitionBuild {
        partitions,
        local_index,
        fixed,
        resolved,
        kinds: kinds_by_partition,
        multi_capacitor_partitions,
        holds_junction,
        holds_kernel,
        rail,
        rail_capacitor_kernels,
        live,
        ramp_node,
        ramp_windowed,
        control_signal,
        reads,
        hub,
        cc_switch,
    })
}

/// Per partition, whether every IC with a pin in it takes its supplies
/// (`vcc`, `gnd`) from fixed nodes other than the hub rail or from the
/// partition itself (R178's `ramp_windowed`): its stamps then move only
/// with the partition's own solution, its fixed reads and the events that
/// dirty it, never with another partition's steps.
fn ic_supplies_local(program: &Program, local_index: &[Option<(usize, usize)>], count: usize, rail: Option<usize>) -> Vec<bool> {
    let mut ok = vec![true; count];
    for device in program.devices.iter().filter(|d| digital::is_ic(d.kind)) {
        let ic = digital::IcRecord::from_device(device);
        let supplies = [ic.vcc.node, ic.gnd.node];
        let pins = supplies.iter().copied().chain(ic.logic.iter().map(|pin| pin.node));
        for p in pins.filter_map(|node| local_index[node].map(|(p, _)| p)) {
            let local = supplies.iter().all(|&s| match local_index[s] {
                None => Some(s) != rail,
                Some((q, _)) => q == p,
            });
            ok[p] &= local;
        }
    }
    ok
}

/// Per partition, whether an IC makes its response to a resolved ramp
/// something other than a linear drive of its segment (Sources point 3, D3
/// (b)), so that a closed-form reader of the ramp is stepped after all: an IC
/// supplied from a ramping node stamps into it (its `R_out` and power gate
/// follow the supply), or one of its watched read pins sits in it with a
/// threshold that moves between events, against a ramping supply, the rail,
/// or a hub partition's node (the rail's own drive, Rails point 4, which the
/// closed form does not compose with a ramp's).
fn ramp_nonlinear_readers(program: &Program, local_index: &[Option<(usize, usize)>], ramp_node: &[bool], hub: &[bool], rail: Option<usize>) -> Vec<bool> {
    let mut out = vec![false; hub.len()];
    let part = |node: usize| local_index[node].map(|(p, _)| p);
    for device in &program.devices {
        if !digital::is_ic(device.kind) {
            continue;
        }
        let ic = digital::IcRecord::from_device(device);
        let supplies = [ic.vcc.node, ic.gnd.node];
        let ramp_supply = supplies.iter().any(|&s| ramp_node[s]);
        let control = ic.ctl.then(|| ic.logic[digital::NE555_CV].node);
        let moving_supply = ramp_supply || supplies.iter().chain(&control).any(|&s| Some(s) == rail || part(s).is_some_and(|p| hub[p]));
        if ramp_supply {
            let stamped = digital::output_capable(ic.kind).iter().map(|&i| ic.logic[i].node).chain(ic.logic.iter().filter(|pin| pin.open && pin.floating_input && !pin.open_high).map(|pin| pin.node)).chain(digital::pullup_pins(&ic).map(|i| ic.logic[i].node)).chain(supplies);
            for p in stamped.filter_map(part) {
                out[p] = true;
            }
        }
        if moving_supply {
            for (i, pin) in ic.logic.iter().enumerate() {
                if let Some(p) = part(pin.node).filter(|_| is_watched_read_pin(&ic, i)) {
                    out[p] = true;
                }
            }
        }
    }
    out
}

/// Per partition, the non-free nodes its stamps read (W1f, Rails points 2
/// and 7): the fixed end of a resistor, capacitor, switch contact or LED
/// junction with a free end in it; for an IC, both supplies wherever one of
/// its drivers, pulls or supplies is free (they set the driver's `R_out` and
/// the power gate), and an output on a non-free, non-datum node in the
/// partition of its free supply. Ascending, without repeats. A superset is
/// harmless: it only dirties or re-keys a partition that did not need it.
fn partition_reads(program: &Program, partitions: &[Vec<usize>], local_index: &[Option<(usize, usize)>], fixed: &[Option<f64>], junctions: &[Junction]) -> Vec<Vec<usize>> {
    let mut reads: Vec<Vec<usize>> = vec![Vec::new(); partitions.len()];
    let part = |node: usize| local_index[node].map(|(p, _)| p);
    let non_free = |node: usize| fixed[node].is_some();
    for device in &program.devices {
        match device.kind {
            // An array's channels can sit in different partitions: each reads
            // the fixed end of its own channel only.
            kinds::RESISTOR_ARRAY => {
                for (pa, pb) in devices::ARRAY_CHANNEL_PINS {
                    let ends = [device.pins[pa].node, device.pins[pb].node];
                    if let Some(p) = ends.iter().find_map(|&node| part(node)) {
                        reads[p].extend(ends.into_iter().filter(|&node| non_free(node)));
                    }
                }
            }
            kind if devices::union_rule(kind).is_some() && joins(device) => {
                if let Some(p) = device.pins.iter().find_map(|pin| part(pin.node)) {
                    reads[p].extend(device.pins.iter().map(|pin| pin.node).filter(|&node| non_free(node)));
                }
            }
            kind if digital::is_ic(kind) => {
                let ic = digital::IcRecord::from_device(device);
                let supplies: Vec<usize> = [ic.vcc.node, ic.gnd.node].into_iter().filter(|&node| non_free(node)).collect();
                let output_capable = digital::output_capable(ic.kind);
                let mut touched: Vec<usize> = Vec::new();
                touched.extend(output_capable.iter().filter_map(|&i| part(ic.logic[i].node)));
                touched.extend(ic.logic.iter().filter(|pin| pin.open && pin.floating_input && !pin.open_high).filter_map(|pin| part(pin.node)));
                // EDGEIC6c: an HD44780's pulled-up lines read its `vdd`.
                touched.extend(digital::pullup_pins(&ic).filter_map(|i| part(ic.logic[i].node)));
                let supply_parts: Vec<usize> = [ic.vcc.node, ic.gnd.node].into_iter().filter_map(part).collect();
                touched.extend(&supply_parts);
                for &p in &touched {
                    reads[p].extend(&supplies);
                }
                for &p in &supply_parts {
                    reads[p].extend(output_capable.iter().map(|&i| ic.logic[i].node).chain(digital::pullup_pins(&ic).map(|i| ic.logic[i].node)).filter(|&node| node != 0 && non_free(node)));
                }
            }
            _ => {}
        }
    }
    for j in junctions.iter().filter(|j| j.stamped()) {
        match (part(j.anode), part(j.cathode)) {
            (Some(p), None) => reads[p].push(j.cathode),
            (None, Some(p)) => reads[p].push(j.anode),
            _ => {}
        }
    }
    for nodes in &mut reads {
        nodes.sort_unstable();
        nodes.dedup();
    }
    reads
}

/// Groups the free nodes into partitions by union-find representative,
/// preserving first-seen order for determinism (node id order, not
/// representative id order: the latter depends on union direction), with each
/// node's `(partition, local index)`.
fn group(uf: &mut UnionFind, fixed: &[Option<f64>]) -> (Vec<Vec<usize>>, Vec<Option<(usize, usize)>>) {
    let n = fixed.len();
    let mut partition_of: Vec<Option<usize>> = vec![None; n];
    let mut partitions: Vec<Vec<usize>> = Vec::new();
    let mut local_index: Vec<Option<(usize, usize)>> = vec![None; n];
    for node in 1..n {
        if fixed[node].is_some() {
            continue;
        }
        let root = uf.find(node);
        let idx = *partition_of[root].get_or_insert_with(|| {
            partitions.push(Vec::new());
            partitions.len() - 1
        });
        local_index[node] = Some((idx, partitions[idx].len()));
        partitions[idx].push(node);
    }
    (partitions, local_index)
}

/// node -> whether a waveform source moves it between events, by a resolved
/// ramp or a sine ([`PartitionBuild::ramp_node`]).
fn ramp_moved(program: &Program, resolved: &[ResolvedSource]) -> Vec<bool> {
    let mut moved = vec![false; program.node_count];
    for r in resolved {
        let device = &program.devices[r.device_index];
        moved[r.child_node] = moved[r.parent_node] || has_resolved_ramp(device) || is_sine(device);
    }
    moved
}

fn fed_by_ramp(reads: &[usize], ramps: &[bool]) -> bool {
    reads.iter().any(|&node| ramps[node])
}

/// A 555 with a wired CTL compares voltages with one another. One of them
/// whose node a source fixes is in no partition, so nothing solves it at the
/// instant of the others, and a comparator between two that are not of one
/// instant flips where they never met. So in a program with a waveform source
/// each of TRIG, THR and CTL on a fixed node, and pin 1 where a waveform moves
/// it, gets a node of its own behind [`CONTROL_TAP_OHM`], appended after the
/// program's, and the comparators read that (pin 1's as the record's ninth
/// pin, `IcRecord::sense`: its current still flows in the pin). They draw
/// nothing, so a tap stands at the source's voltage whatever the resistance;
/// the divider stays on CTL's own net. A tap no signal reaches is a static
/// partition of one node. `None` when no 555 needs one, which every program
/// without both a wired CTL and a waveform source is.
pub(crate) fn expand_control_taps(program: &Program) -> Result<Option<Program>, BoError> {
    if !program.devices.iter().any(|d| is_waveform(d.kind)) || control_pairs(program).is_empty() {
        return Ok(None);
    }
    let (fixed, resolved, _, _) = derive_fixed_nodes_report(program, program.node_count)?;
    let mut waved = vec![false; program.node_count];
    for r in &resolved {
        waved[r.child_node] = waved[r.parent_node] || is_waveform(program.devices[r.device_index].kind);
    }
    let mut devices = program.devices.clone();
    let mut node_count = program.node_count;
    let mut taps = Vec::new();
    for device in devices.iter_mut().filter(|d| digital::is_ne555(d.kind)) {
        if !digital::IcRecord::from_device(device).ctl {
            continue;
        }
        let end = |node: usize| crate::program::PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 };
        let component_index = device.component_index;
        let mut own: Vec<(usize, usize)> = Vec::new();
        let mut tap = |node: usize| {
            own.iter().find(|t| t.0 == node).map(|t| t.1).unwrap_or_else(|| {
                own.push((node, node_count));
                taps.push(Device { kind: kinds::RESISTOR, component_index, pins: vec![end(node), end(node_count)], params: vec![CONTROL_TAP_OHM], blob: Vec::new() });
                node_count += 1;
                node_count - 1
            })
        };
        let gnd = device.pins[1].node;
        for i in [digital::NE555_TRIG, digital::NE555_CV, digital::NE555_THR] {
            // The record's pins are the two supplies, then the logic pins.
            let pin = &mut device.pins[2 + i];
            if fixed[pin.node].is_some() {
                pin.node = tap(pin.node);
            }
        }
        if waved[gnd] {
            device.pins.push(end(tap(gnd)));
        }
    }
    if taps.is_empty() {
        return Ok(None);
    }
    devices.extend(taps);
    Ok(Some(Program { node_count, options: program.options, digital_slot_count: program.digital_slot_count, channel_slot_count: program.channel_slot_count, devices, carry: program.carry.clone() }))
}

/// See [`expand_control_taps`]: no current flows in it.
const CONTROL_TAP_OHM: f64 = 1.0;

/// Every comparator of a 555 with a wired CTL, as `(CTL's node, the node of
/// TRIG or THR, pin 1's)`: two voltages either of which can move past the
/// other (`digital::ne555::references`).
pub(crate) fn control_pairs(program: &Program) -> Vec<(usize, usize, usize)> {
    let mut out = Vec::new();
    for device in program.devices.iter().filter(|d| digital::is_ne555(d.kind)) {
        let ic = digital::IcRecord::from_device(device);
        if ic.ctl {
            out.extend([digital::NE555_TRIG, digital::NE555_THR].map(|i| (ic.logic[digital::NE555_CV].node, ic.logic[i].node, ic.reference())));
        }
    }
    out
}

/// Whether logic pin `logic_index` of `ic` is one whose node voltage a
/// crossing watch follows (W1c point 4, NE555 point 5): a non-open pin that
/// is not output-capable, and for a 555 exactly TRIG, RST and THR, and CV when
/// something is wired to it (`IcRecord::ctl`: a bare CV is never read).
/// Shared by `build`'s promotion and `solve`'s watch registration so the two
/// can never disagree about which pins a supply can strand.
pub(crate) fn is_watched_read_pin(ic: &digital::IcRecord, logic_index: usize) -> bool {
    if digital::is_ne555(ic.kind) {
        return matches!(logic_index, digital::NE555_TRIG | digital::NE555_RST | digital::NE555_THR) || (ic.ctl && logic_index == digital::NE555_CV);
    }
    !ic.logic[logic_index].open && !digital::output_capable(ic.kind).contains(&logic_index)
}

/// Whether output-capable pin `logic_index` sits on a fixed node other than
/// the datum, so its driver stamps into a free supply's partition and not
/// its own (`build`'s gap 2 union, `devices::ics::register`).
pub(crate) fn drives_a_fixed_node(ic: &digital::IcRecord, logic_index: usize, fixed: &[Option<f64>]) -> bool {
    let node = ic.logic[logic_index].node;
    node != 0 && fixed[node].is_some()
}

/// Fixed-point propagation from node 0 (contract, point 1). Returns each
/// node's fixed voltage (`None` for free nodes), the list of sources that did
/// the fixing, in resolution order, and the anchor nodes. `ERR_UNSUPPORTED_TOPOLOGY`
/// (-3) for a loop of ideal sources or a floating one.
///
/// From W1f every `section_anchor` node is fixed at 0 V first, as a 0 V
/// source from the datum (Rails point 1), and the ideal sources are code 2, a
/// `bench_psu` with no limit and the four waveform kinds, each at its value
/// at `START_TIME` (Sources point 4). A hub candidate is not an ideal source.
fn derive_fixed_nodes(program: &Program, n: usize) -> Result<(Vec<Option<f64>>, Vec<ResolvedSource>, Vec<usize>), BoError> {
    let (fixed, resolved, anchor_nodes, floating) = derive_fixed_nodes_report(program, n)?;
    if let Some(&device_index) = floating.first() {
        let device = &program.devices[device_index];
        let name = kinds::shape(device.kind).map_or("source", |s| s.name);
        return Err(BoError::unsupported_topology(format!("{name} (component {}): floating — neither terminal is reachable from the datum", device.component_index)));
    }
    Ok((fixed, resolved, anchor_nodes))
}

/// FLOATSRC2: [`derive_fixed_nodes`]'s propagation, with the floating sources
/// reported rather than raised: every ideal source left unresolved with both
/// terminals free (constant or waveform), in device order. Still `-3` for a
/// source with both terminals fixed (a loop through the datum) and for any
/// cycle among the floating sources themselves, `pos == neg` included (a
/// union-find over their terminal pairs): MNA is singular on either.
pub(crate) fn derive_fixed_nodes_report(program: &Program, n: usize) -> Result<(Vec<Option<f64>>, Vec<ResolvedSource>, Vec<usize>, Vec<usize>), BoError> {
    let mut fixed: Vec<Option<f64>> = vec![None; n];
    fixed[0] = Some(0.0);
    let mut resolved = Vec::new();

    let mut anchor_nodes = Vec::new();
    for (device_index, device) in program.devices.iter().enumerate() {
        if device.kind != kinds::SECTION_ANCHOR {
            continue;
        }
        let node = device.pins[0].node;
        if fixed[node].is_some() {
            return Err(BoError::unsupported_topology(format!(
                "section_anchor (component {}): its node is already fixed",
                device.component_index
            )));
        }
        fixed[node] = Some(0.0);
        anchor_nodes.push(node);
        resolved.push(ResolvedSource { device_index, parent_node: 0, child_node: node, parent_is_pos: false });
    }

    let source_indices: Vec<usize> = program
        .devices
        .iter()
        .enumerate()
        .filter(|(_, d)| is_ideal_source(d))
        .map(|(i, _)| i)
        .collect();
    let values: Vec<f64> = source_indices.iter().map(|&i| source_value_at_load(&program.devices[i], program.options.start_time)).collect();
    let mut is_resolved = vec![false; source_indices.len()];

    // Each pass can resolve at least one source or the loop is done; a chain
    // of k sources needs at most k passes in the worst ordering.
    for _pass in 0..=source_indices.len() {
        let mut progress = false;
        for (si, &device_index) in source_indices.iter().enumerate() {
            if is_resolved[si] {
                continue;
            }
            let device = &program.devices[device_index];
            let (pos, neg) = (device.pins[0].node, device.pins[1].node);
            let v = values[si];
            match (fixed[pos], fixed[neg]) {
                (Some(vp), None) => {
                    fixed[neg] = Some(vp - v);
                    is_resolved[si] = true;
                    resolved.push(ResolvedSource { device_index, parent_node: pos, child_node: neg, parent_is_pos: true });
                    progress = true;
                }
                (None, Some(vn)) => {
                    fixed[pos] = Some(vn + v);
                    is_resolved[si] = true;
                    resolved.push(ResolvedSource { device_index, parent_node: neg, child_node: pos, parent_is_pos: false });
                    progress = true;
                }
                // Both fixed or both free: nothing to do this pass. Both-free
                // may still resolve later; both-fixed never will (see the
                // final classification below) — it is left alone here so
                // topology errors are reported once, after propagation truly
                // stalls, not from an order-dependent snapshot.
                _ => {}
            }
        }
        if !progress {
            break;
        }
    }

    let mut floating = Vec::new();
    for (si, &device_index) in source_indices.iter().enumerate() {
        if is_resolved[si] {
            continue;
        }
        let device = &program.devices[device_index];
        let (pos, neg) = (device.pins[0].node, device.pins[1].node);
        if fixed[pos].is_some() && fixed[neg].is_some() {
            let name = kinds::shape(device.kind).map_or("source", |s| s.name);
            return Err(BoError::unsupported_topology(format!("{name} (component {}): both terminals already fixed — a loop of ideal sources", device.component_index)));
        }
        floating.push(device_index);
    }
    // A cycle among the floating sources (two in parallel, a ring, or one
    // whose terminals share a node) fixes no branch current: MNA is singular.
    let mut parent: Vec<usize> = (0..n).collect();
    fn root(parent: &mut [usize], mut x: usize) -> usize {
        while parent[x] != x {
            parent[x] = parent[parent[x]];
            x = parent[x];
        }
        x
    }
    for &device_index in &floating {
        let device = &program.devices[device_index];
        let (a, b) = (root(&mut parent, device.pins[0].node), root(&mut parent, device.pins[1].node));
        if a == b {
            let name = kinds::shape(device.kind).map_or("source", |s| s.name);
            return Err(BoError::unsupported_topology(format!("{name} (component {}): floating, and it closes a loop of ideal sources", device.component_index)));
        }
        parent[a] = b;
    }

    Ok((fixed, resolved, anchor_nodes, floating))
}

/// A Norton `signal_gen` whose drive moves between its events, rewritten to
/// its Thevenin equivalent (W1h H3b step 2), and the pair that publishes its
/// `elementI`.
pub(crate) struct Thevenin {
    /// The record as given: its `elementI` is the series resistor's current.
    pub device: usize,
    /// The added resistor, from the internal node to the free terminal.
    pub resistor: usize,
    /// `+1` when the resistor runs from the internal node to `pos`, whose
    /// current is the generator's sourced current; `-1` when it runs to `neg`.
    pub sign: f64,
}

/// The program the solver runs (W1h H3b step 2), `None` when it is `program`
/// itself. A Norton `signal_gen` whose shape moves between its events (a
/// triangle, ramp, PWL line, resolved pulse ramp or sine) is `Vt` behind
/// `rSource` with no internal node (spec 8.12.2), which is exactly an ideal
/// generator on a node of its own behind a resistor: so it runs as one, on the
/// fixed-node paths its ideal form takes (the resolved ramp, the sine), and
/// every partition kind follows it as it follows an ideal generator. The ideal
/// generator hangs from whichever terminal is fixed: from `neg`, the internal
/// node is `V(neg) + Vt` and the resistor runs to `pos`; from `pos` (with `neg`
/// free), it is `V(pos) - Vt` and the resistor runs to `neg`. Both are the
/// record's own current law, `(Vt - (V(pos) - V(neg))) / rSource`. The record
/// itself stays in the program disabled, so it stamps nothing and keeps its
/// index; the internal node and the two parts are appended after everything
/// the reader built, so no other index moves. A generator with both terminals
/// free has no fixed node to hang from and declines `-3`.
pub(crate) fn expand_moving_drives(program: &Program) -> Result<Option<(Program, Vec<Thevenin>)>, BoError> {
    let moving = |d: &Device| is_norton_drive(d) && waveform::Schedule::new(&d.params, &d.blob).class() != waveform::ShapeClass::Constant;
    if !program.devices.iter().any(moving) {
        return Ok(None);
    }
    // A Norton generator is no ideal source, so the fixed nodes are the
    // same with it rewritten.
    let (fixed, _, _) = derive_fixed_nodes(program, program.node_count)?;
    let mut devices = program.devices.clone();
    let mut node_count = program.node_count;
    let mut pairs = Vec::new();
    for (d, device) in program.devices.iter().enumerate().filter(|(_, d)| moving(d)) {
        let (pos, neg) = (device.pins[0], device.pins[1]);
        let internal = crate::program::PinRecord { node: node_count, ..pos };
        node_count += 1;
        let (source_pins, resistor_pins, sign) = if fixed[neg.node].is_some() {
            (vec![internal, neg], vec![internal, pos], 1.0)
        } else if fixed[pos.node].is_some() {
            (vec![pos, internal], vec![internal, neg], -1.0)
        } else {
            return Err(BoError::unsupported_topology(format!(
                "signal_gen (component {}): a Norton generator whose shape moves needs a fixed terminal, and neither is",
                device.component_index
            )));
        };
        let mut ideal = device.clone();
        ideal.params[kinds::signal_gen_param::R_SOURCE] = 0.0;
        ideal.pins = source_pins;
        let resistor = Device { kind: kinds::RESISTOR, component_index: device.component_index, pins: resistor_pins, params: vec![device.params[kinds::signal_gen_param::R_SOURCE]], blob: Vec::new() };
        devices[d].params[kinds::signal_gen_param::ENABLED] = 0.0;
        devices.push(ideal);
        pairs.push(Thevenin { device: d, resistor: devices.len(), sign });
        devices.push(resistor);
    }
    let expanded = Program { node_count, options: program.options, digital_slot_count: program.digital_slot_count, channel_slot_count: program.channel_slot_count, devices, carry: program.carry.clone() };
    Ok(Some((expanded, pairs)))
}

/// W3-O2: each kernel device with internal unknowns (`DeviceKernel::INTERNAL`,
/// an op-amp's pole node) gets that many nodes of its own, appended after
/// the program's and after its pins in its record, so every solver resolves,
/// stamps, solves and integrates them as nodes. No device index moves and no
/// other record changes; the engine publishes the program's own nodes alone
/// (`Engine::voltages`), as it does a Thevenin drive's internal node. `None`
/// when no device has one.
pub(crate) fn expand_kernel_internals(program: &Program) -> Option<Program> {
    let extra = |d: &Device| if devices::kernel::is_kernel_kind(d.kind) { devices::kernel::internal_count(d.kind) } else { 0 };
    if !program.devices.iter().any(|d| extra(d) > 0) {
        return None;
    }
    let mut devices = program.devices.clone();
    let mut node_count = program.node_count;
    for device in devices.iter_mut() {
        for _ in 0..extra(device) {
            device.pins.push(crate::program::PinRecord { node: node_count, flags: 0, open_hash: 0, dead_hash: 0 });
            node_count += 1;
        }
    }
    Some(Program { node_count, options: program.options, digital_slot_count: program.digital_slot_count, channel_slot_count: program.channel_slot_count, devices, carry: program.carry.clone() })
}

/// FLOATSRC2: the program the solver runs when an ideal source floats (both
/// terminals free after the propagation, [`derive_fixed_nodes_report`]),
/// `None` otherwise, so every program that loaded before runs as it did, bit
/// for bit. Each floating record becomes a `floating_source` kernel
/// (`devices::floating_source`) in place, keeping its index, component and
/// terminals `[pos, neg]`, with a third pin on a node of its own, `w`; a copy
/// of the record as given (kind, params, blob and so its digital slot) is
/// appended after every device, from `w` to the datum, so the propagation
/// fixes `w` at the source's value, `E(t)` of a waveform included, through
/// every path an anchored source takes (events, resolved ramps, the sine).
/// The kernel's branch unknown (its internal node, which
/// [`expand_kernel_internals`] appends) holds `V(pos) - V(neg) = V(w)`. No
/// reader names `w` or the copy: the engine publishes the program's own nodes
/// and devices alone. Returns the (record, copy) pairs, which route a live
/// edit of the record to its copy.
pub(crate) fn expand_floating_sources(program: &Program) -> Result<Option<(Program, Vec<(usize, usize)>)>, BoError> {
    if !program.devices.iter().any(is_ideal_source) {
        return Ok(None);
    }
    let (_, _, _, floating) = derive_fixed_nodes_report(program, program.node_count)?;
    if floating.is_empty() {
        return Ok(None);
    }
    let mut devices = program.devices.clone();
    let mut node_count = program.node_count;
    let mut pairs = Vec::with_capacity(floating.len());
    for &d in &floating {
        let original = &program.devices[d];
        let w = crate::program::PinRecord { node: node_count, ..original.pins[0] };
        node_count += 1;
        let mut carrier = original.clone();
        carrier.pins = vec![w, crate::program::PinRecord { node: 0, ..original.pins[1] }];
        let record = &mut devices[d];
        record.kind = kinds::FLOATING_SOURCE;
        record.pins = vec![original.pins[0], original.pins[1], w];
        record.params = Vec::new();
        record.blob = Vec::new();
        pairs.push((d, devices.len()));
        devices.push(carrier);
    }
    let expanded = Program { node_count, options: program.options, digital_slot_count: program.digital_slot_count, channel_slot_count: program.channel_slot_count, devices, carry: program.carry.clone() };
    Ok(Some((expanded, pairs)))
}

/// A Norton `signal_gen` whose drive moves between its events runs as its
/// Thevenin equivalent ([`expand_moving_drives`], which `solve::PartitionedSolver::build`
/// applies first); the drive channel holds a level between events only, so
/// one that reaches the partition build unexpanded is refused rather than held.
fn check_signal_gens(program: &Program) -> Result<(), BoError> {
    for device in program.devices.iter().filter(|d| is_norton_drive(d)) {
        if waveform::Schedule::new(&device.params, &device.blob).class() != waveform::ShapeClass::Constant {
            return Err(BoError::unsupported_topology(format!("signal_gen (component {}): a moving Norton drive must be expanded first", device.component_index)));
        }
    }
    Ok(())
}

/// Hub classification (README, Rails point 1), after the propagation: at
/// most one candidate, its return fixed at 0 V (node 0 or an anchor), its
/// rail free, no ideal source on the rail, no rail capacitor to a node a
/// waveform source moves, and a battery's `R(soc0) C_rail` finite (ruling
/// R124: its rail capacitors are a state of the rail). Every failure is `-3`.
/// The rail is free (`exact`) in exact mode and on a cell whose rail holds
/// a nonlinear charge (BATRAIL21).
fn classify_hub(program: &Program, fixed: &[Option<f64>], resolved: &[ResolvedSource], anchor_nodes: &[usize]) -> Result<Option<RailTopology>, BoError> {
    let mut candidates = program.devices.iter().enumerate().filter(|(_, d)| is_hub_candidate(d));
    let Some((device_index, device)) = candidates.next() else { return Ok(None) };
    if candidates.next().is_some() {
        return Err(BoError::unsupported_topology("more than one hub rail (W1 limit)".to_string()));
    }
    let name = kinds::shape(device.kind).map_or("hub", |s| s.name);
    let ci = device.component_index;
    let (rail, ret) = (device.pins[0].node, device.pins[1].node);
    if !(ret == 0 || anchor_nodes.contains(&ret)) {
        return Err(BoError::unsupported_topology(format!("{name} (component {ci}): hub rail return is not fixed at 0 V (node 0 or a section anchor)")));
    }
    if rail == 0 || rail == ret {
        return Err(BoError::unsupported_topology(format!("{name} (component {ci}): hub rail on the datum or on its own return")));
    }
    if fixed[rail].is_some() {
        return Err(BoError::unsupported_topology(format!("{name} (component {ci}): hub rail is fixed by an ideal source")));
    }
    if let Some(other) = program.devices.iter().find(|d| is_ideal_source(d) && d.pins.iter().any(|p| p.node == rail)) {
        return Err(BoError::unsupported_topology(format!(
            "{name} (component {ci}): an ideal source (component {}) has a pin on the hub rail",
            other.component_index
        )));
    }
    // W1h H3b: a `signal_gen` on the rail node, whatever its form, joins the
    // source codes of Rails point 1 (core/spec 8.12.8). A Norton one would be
    // a time-varying drive in the rail equation, which no rail rule reads.
    if let Some(gen) = program.devices.iter().find(|d| d.kind == kinds::SIGNAL_GEN && d.pins.iter().any(|p| p.node == rail)) {
        return Err(BoError::unsupported_topology(format!("{name} (component {ci}): a signal_gen (component {}) has a pin on the hub rail", gen.component_index)));
    }
    // A rail capacitor whose far pin a waveform source moves, directly or
    // through a source stacked on it: an edge there does not solve the rail,
    // and the CC segment ignores the far node moving (Rails point 7). The
    // forest is in resolution order, so a parent is marked before its child.
    let mut by_wave = vec![false; fixed.len()];
    for r in resolved {
        by_wave[r.child_node] = by_wave[r.parent_node] || is_waveform(program.devices[r.device_index].kind);
    }
    // The kind test comes first: a section anchor has one pin.
    let across_wave = |d: &&Device| {
        if d.kind != kinds::CAPACITOR {
            return false;
        }
        let (a, b) = (d.pins[0].node, d.pins[1].node);
        a != b && ((a == rail && by_wave[b]) || (b == rail && by_wave[a]))
    };
    if let Some(cap) = program.devices.iter().find(across_wave) {
        return Err(BoError::unsupported_topology(format!(
            "{name} (component {ci}): capacitor (component {}) from the hub rail to a waveform source's node is not handled",
            cap.component_index
        )));
    }
    // BATRAIL21 (ruling 1): a charge on a cell's rail that is not one of
    // its rail capacitors (a charged kernel with no internal node, every pin
    // on the rail or a fixed node, other than a plain capacitor kernel to a
    // node no waveform moves, `rail_capacitor_kernel`) holds a `dq/du` that
    // moves with the rail, which the segment's constant `C_rail` does not
    // integrate. That cell's rail is a free node of its stepped partition
    // (exact mode's form, BATRAIL11), for that rail only; every other cell
    // keeps the segment (ruling R124).
    let nonlinear_charge = device.kind == kinds::BATTERY_PACK
        && program.devices.iter().any(|d| {
            let on_rail = d.pins.iter().filter(|p| p.node == rail).count();
            let plain_cap = devices::kernel::capacitor_kernel(d).is_some() && d.pins.len() == 2 && on_rail == 1 && d.pins.iter().all(|p| p.node == rail || !by_wave[p.node]);
            devices::kernel::is_dynamic_kind(d.kind)
                && devices::kernel::terminal_count(d.kind) == Some(d.pins.len())
                && on_rail > 0
                && d.pins.iter().all(|p| p.node == rail || fixed[p.node].is_some())
                && !plain_cap
        });
    let u0 = match device.kind {
        kinds::BATTERY_PACK => {
            let model = BatteryModel::from_record(&device.params, &device.blob);
            let soc0 = clamp_soc(model.soc0);
            // The rail capacitors: one pin on the rail, the other on a fixed
            // node (Rails point 7).
            let c_rail: f64 = program
                .devices
                .iter()
                .filter(|d| d.kind == kinds::CAPACITOR)
                .filter(|d| {
                    let (a, b) = (d.pins[0].node, d.pins[1].node);
                    a != b && ((a == rail && fixed[b].is_some()) || (b == rail && fixed[a].is_some()))
                })
                .map(|d| d.params[0])
                .sum();
            // Ruling R124: the rail capacitors are a state of the hub rail
            // (`C du/dt = (E - u) / r - I_draw`, the hub's rail segment), so
            // any finite time constant loads; `RAIL_TAU_MAX` is retired.
            let tau = model.resistance(soc0) * c_rail;
            if !tau.is_finite() {
                return Err(BoError::unsupported_topology(format!("{name} (component {ci}): battery rail time constant r*C_rail = {tau:e} s is not finite")));
            }
            model.emf(soc0)
        }
        _ => device.params[0],
    };
    // HUBREG (ruling R182 (2)): a regime kernel with a pin on the rail puts
    // the hub in exact mode (Rails point 9): the rail joins the stepped
    // partition, whose regime code (decide, locate, flip re-solve, hold,
    // journal, carry) then holds the kernel's regime. The rail loop has no
    // regime code of its own and gets none.
    let regime_on_rail = program.devices.iter().any(|d| crate::devices::kernel::is_regime_kind(d.kind) && d.pins.iter().any(|p| p.node == rail));
    // W3X3: a bench PSU feeding a dc-dc converter runs in exact mode (Rails
    // point 9). The converter's constant-power input draws less as its rail
    // rises, so the rail loop's linearised draw has its CC root above the
    // setpoint, and the loop held CV past the limit (w3x_tests); exact mode's
    // entry searches the draw curve itself (`Dcdc::input_edges`). Boards
    // without the kind keep the shortcut. W3X4: per hub, never per board: only
    // a converter whose input this rail carries (`carries_dcdc_input`) counts.
    let feeds_dcdc = device.kind == kinds::BENCH_PSU && carries_dcdc_input(program, fixed, rail, ret);
    // FLOATSRC2 (coordinator, blocker 57): a floating source with a terminal
    // on the rail (`expand_floating_sources`) puts the hub in exact mode, as
    // a regime kernel there does, so the rail is an unknown of the source's
    // partition and its branch row holds against it.
    let floating_on_rail = program.devices.iter().any(|d| d.kind == kinds::FLOATING_SOURCE && d.pins[..2].iter().any(|p| p.node == rail));
    Ok(Some(RailTopology { device: device_index, rail, ret, exact: program.options.no_rail_shortcut || regime_on_rail || nonlinear_charge || feeds_dcdc || floating_on_rail, u0 }))
}

/// W3-H: two hub candidates on one rail node (`hub_sections`): two supplies
/// on one net, which no joint rail solve of D-K 2.2 (b) separates (each rail
/// is one unknown of its own), not built.
pub(crate) const MULTI_HUB_DECLINE: &str = "more than one hub rail on one rail node (two supplies on one net, W3-H stage 2): not built";

/// W3-H3 stage 1b: a joint rail component that needs what stage 1b does not
/// build (a closed-form or stepped partition, a rail capacitor, an IC, a
/// stacked return): the message names the reason.
pub(crate) fn joint_decline(reason: &str) -> BoError {
    BoError::unsupported_topology(format!("a joint rail component with {reason} (W3-H stage 2): not built"))
}

/// W3X4: whether a `dcdc_converter`'s input (`in+`, pin 0) is on hub rail
/// `rail` or reached from it through devices, never crossing the datum, the
/// rail's return or a node an ideal source fixes (those feed what lies
/// behind them, not the rail). A converter on another hub's section is an
/// inert placeholder in this one's sub-program (`solve::multi_hub`); one on
/// an island an ideal source feeds is cut off here.
fn carries_dcdc_input(program: &Program, fixed: &[Option<f64>], rail: usize, ret: usize) -> bool {
    if !program.devices.iter().any(|d| d.kind == kinds::DCDC_CONVERTER) {
        return false;
    }
    let cut = |node: usize| node == 0 || node == ret || fixed[node].is_some();
    let mut uf = UnionFind::new(program.node_count);
    for device in &program.devices {
        let mut pins = device.pins.iter().map(|p| p.node).filter(|&node| !cut(node));
        if let Some(first) = pins.next() {
            for node in pins {
                uf.union(first, node);
            }
        }
    }
    let root = uf.find(rail);
    program.devices.iter().filter(|d| d.kind == kinds::DCDC_CONVERTER).any(|d| {
        let input = d.pins[0].node;
        !cut(input) && uf.find(input) == root
    })
}

/// W3-H H1 (D-K 2.2 (b)): a program whose hub rails sit in separate
/// components, split into one section per hub. A component joins every pin of
/// every device but node 0, the datum, which is fixed at 0 V and carries no
/// coupling (a section anchor's node does join: it is its own section's
/// datum). Hubless components and devices with every pin on node 0 ride with
/// section 0. `None` for a program with at most one hub candidate, which loads
/// exactly as before.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct HubSections {
    pub count: usize,
    /// W3-H3 stage 1b: section -> whether it holds two or more hubs (a
    /// joint rail section, `solve::multi_hub::JointRails`).
    pub joint: Vec<bool>,
    /// device -> its section.
    pub device_section: Vec<u32>,
    /// node -> its section, `u32::MAX` for node 0 and nodes no device touches.
    pub node_section: Vec<u32>,
}

pub(crate) fn hub_sections(program: &Program) -> Result<Option<HubSections>, BoError> {
    if program.devices.iter().filter(|d| is_hub_candidate(d)).count() < 2 {
        return Ok(None);
    }
    let n = program.node_count;
    let mut uf = UnionFind::new(n);
    for device in &program.devices {
        let mut pins = device.pins.iter().map(|p| p.node).filter(|&node| node != 0);
        if let Some(first) = pins.next() {
            for node in pins {
                uf.union(first, node);
            }
        }
    }
    // A component's section: its hub's, in device order.
    // W3-H3 stage 1b: a component with two or more hubs is one joint
    // section; two hubs on one rail node still decline.
    let mut root_section = vec![u32::MAX; n];
    let mut count = 0usize;
    let mut joint = Vec::new();
    let mut rails = Vec::new();
    for device in program.devices.iter().filter(|d| is_hub_candidate(d)) {
        let rail = device.pins[0].node;
        if rail == 0 {
            // `classify_hub` names this one in the section's own build.
            continue;
        }
        if rails.contains(&rail) {
            return Err(BoError::unsupported_topology(MULTI_HUB_DECLINE.to_string()));
        }
        rails.push(rail);
        let root = uf.find(rail);
        if root_section[root] != u32::MAX {
            joint[root_section[root] as usize] = true;
            continue;
        }
        root_section[root] = count as u32;
        joint.push(false);
        count += 1;
    }
    let mut node_section = vec![u32::MAX; n];
    let mut device_section = Vec::with_capacity(program.devices.len());
    for device in &program.devices {
        let s = match device.pins.iter().map(|p| p.node).find(|&node| node != 0) {
            Some(node) => {
                let root = uf.find(node);
                if root_section[root] == u32::MAX { 0 } else { root_section[root] }
            }
            None => 0,
        };
        for pin in device.pins.iter().filter(|p| p.node != 0) {
            node_section[pin.node] = s;
        }
        device_section.push(s);
    }
    // W3-H2: a pinless record naming a device (its rating, its thermal
    // model) rides with that device's section, which alone reads it.
    for (i, device) in program.devices.iter().enumerate() {
        if matches!(device.kind, kinds::RATING | kinds::THERMAL) {
            if let Some(&s) = device.params.first().and_then(|&d| device_section.get(d as usize)) {
                device_section[i] = s;
            }
        }
    }
    Ok(Some(HubSections { count, joint, device_section, node_section }))
}

pub(crate) struct UnionFind {
    parent: Vec<usize>,
    /// Size of the tree rooted at `i`, meaningful only when `parent[i] == i`.
    /// Drives union-by-size below, so a chain of unions in any order — not
    /// just an already-favorable one — keeps every tree at O(log n) depth.
    size: Vec<usize>,
}

impl UnionFind {
    pub(crate) fn new(n: usize) -> Self {
        UnionFind { parent: (0..n).collect(), size: vec![1; n] }
    }

    /// Iterative with path halving: every other node on the walk up is
    /// re-parented straight to its grandparent, which flattens the tree over
    /// repeated calls. No recursion means no input — however long a chain of
    /// unions it builds — can make this walk consume call-stack frames the
    /// way a recursive find would (contract, "W0 kernel semantics", point 3).
    pub(crate) fn find(&mut self, mut x: usize) -> usize {
        while self.parent[x] != x {
            self.parent[x] = self.parent[self.parent[x]];
            x = self.parent[x];
        }
        x
    }

    /// Union by size: the smaller tree is grafted under the larger tree's
    /// root, so depth grows as O(log n) regardless of the order unions
    /// arrive in.
    pub(crate) fn union(&mut self, a: usize, b: usize) {
        let mut ra = self.find(a);
        let mut rb = self.find(b);
        if ra == rb {
            return;
        }
        if self.size[ra] < self.size[rb] {
            std::mem::swap(&mut ra, &mut rb);
        }
        self.parent[rb] = ra;
        self.size[ra] += self.size[rb];
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::kinds::ic_param;
    use crate::program::{Device, Options, PinRecord};

    fn pin(node: usize) -> PinRecord {
        PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
    }

    fn source(ci: usize, pos: usize, neg: usize, v: f64) -> Device {
        Device { kind: kinds::VOLTAGE_SOURCE, component_index: ci, pins: vec![pin(pos), pin(neg)], params: vec![v], blob: vec![] }
    }

    fn resistor(ci: usize, a: usize, b: usize, r: f64) -> Device {
        Device { kind: kinds::RESISTOR, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![r], blob: vec![] }
    }

    fn capacitor(ci: usize, a: usize, b: usize) -> Device {
        Device { kind: kinds::CAPACITOR, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![1e-6, 0.0, 0.0], blob: vec![] }
    }

    /// A minimal `74ls04` device: `pins[i]` is logic pin `i`'s node
    /// (`icPinMap` order `1a 1y 2a 2y ... 6a 6y`), every pin driven (never
    /// `PIN_FLAG_OPEN`). Standard LS-TTL params, matching
    /// `solve::ic_tests`'s own builder of the same shape.
    fn ls04(ci: usize, vcc: usize, gnd: usize, pins: [usize; 12]) -> Device {
        let mut device_pins = vec![pin(vcc), pin(gnd)];
        device_pins.extend(pins.iter().map(|&n| pin(n)));
        let mut params = vec![0.0; ic_param::COUNT];
        params[ic_param::VCC_MIN] = 4.75;
        params[ic_param::VCC_MAX] = 5.25;
        params[ic_param::FAM_FLAGS] = kinds::FAM_TTL as f64;
        params[ic_param::VIL_FIXED] = 1.0;
        params[ic_param::VIL] = 0.8;
        params[ic_param::VIH_FIXED] = 1.0;
        params[ic_param::VIH] = 2.0;
        params[ic_param::NOMINAL] = 5.0;
        params[ic_param::IO_MAX] = 0.008;
        params[ic_param::DELAY] = 20e-9;
        let mut blob = vec![0.0];
        blob.extend((0..12).map(|i| if i % 2 == 0 { kinds::PIN_FLOATING_INPUT as f64 } else { 0.0 }));
        Device { kind: kinds::IC_74LS04, component_index: ci, pins: device_pins, params, blob }
    }

    fn program(node_count: usize, devices: Vec<Device>) -> Program {
        Program { carry: Vec::new(), node_count, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
    }

    /// A 555 with something wired to CTL, `logic` in `icPinMap` order.
    fn ne555_wired(ci: usize, vcc: usize, gnd: usize, logic: [usize; 6]) -> Device {
        let mut params = vec![0.0; ic_param::COUNT];
        params[ic_param::VCC_MIN] = 2.0;
        params[ic_param::VCC_MAX] = 18.0;
        params[ic_param::NOMINAL] = 5.0;
        let mut blob = vec![0.0; 7];
        blob[1 + digital::NE555_CV] = kinds::PIN_CONTROL_WIRED as f64;
        Device { kind: kinds::NE555, component_index: ci, pins: [vcc, gnd].into_iter().chain(logic).map(pin).collect(), params, blob }
    }

    /// Two 555s on one CTL (node 5). `t` is an astable (TRIG and THR on node
    /// 3) whose pair is exact by itself. `u`'s pin 1 is on a divider of the
    /// hub rail with no capacitor (node 8), which has its own pair stepped,
    /// CTL with it. Without the divider the compiler adds from pin 8 to pin
    /// 1, CTL is stepped for nothing else: `t`'s pair shows whether the
    /// joining search went round again.
    #[test]
    fn a_wired_555s_partitions_do_not_depend_on_the_order_of_the_chips() {
        let kinds_of = |t_first: bool| {
            let mut chips = [ne555_wired(3, 2, 0, [3, 4, 2, 5, 3, 6]), ne555_wired(4, 9, 8, [7, 10, 9, 5, 7, 11])];
            if !t_first {
                chips.reverse();
            }
            let psu = Device { kind: kinds::BENCH_PSU, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![5.0, 1.0], blob: vec![] };
            let mut devices = vec![psu, source(1, 2, 0, 5.0), source(2, 9, 0, 12.0)];
            devices.extend(chips);
            devices.extend([resistor(5, 2, 6, 1e3), resistor(6, 6, 3, 1e4), capacitor(7, 3, 0), capacitor(8, 5, 0), resistor(9, 5, 0, 2.2e3), resistor(10, 5, 7, 1e3), resistor(11, 1, 8, 1e3), resistor(12, 8, 0, 1e3)]);
            let mut p = program(12, devices);
            p.digital_slot_count = 2;
            let build = build(&p).expect("loads");
            [3, 5, 7, 8].map(|node| build.local_index[node].map(|(q, _)| (q, build.kinds[q])))
        };
        let (t_first, u_first) = (kinds_of(true), kinds_of(false));
        assert_eq!(t_first, u_first);
        // TRIG and THR of both chips and CTL are one stepped partition.
        assert!(t_first[..3].iter().all(|&at| at == t_first[0] && at.is_some_and(|(_, kind)| kind == PartitionKind::Stepped)), "{t_first:?}");
    }

    // ---- step 2b: the former dynamic-partition decline is lifted ---------
    //
    // These two fixtures are exactly the ones that used to prove the `-3`
    // decline (a git-log curiosity now); step 2b's own job is to prove the
    // opposite — the load now succeeds, with the IC's driver/pull footprint
    // classified into whatever dynamic partition it actually lands in. The
    // electrical correctness of what gets stamped there is `solve::ic_tests`'
    // job (a full kernel/solver round trip), not this module's: `partition.rs`
    // only ever decides topology and classification.

    #[test]
    fn an_ic_output_landing_in_a_closed_form_partition_now_loads_and_classifies_closed_form() {
        // vcc/gnd fixed (5V/0V, an ideal supply — contract point 2's "no IC
        // pin joins anything" case), so 1y's own partition is decided purely
        // by what else connects to it: a capacitor to gnd, making it
        // ClosedForm on its own, with no help from the IC's union rule at
        // all. That partition is exactly where 1y's driver needs to stamp —
        // not `Static` — which no longer fails the load.
        let p = program(4, vec![
            source(0, 1, 0, 5.0),
            capacitor(1, 2, 0),
            ls04(2, 1, 0, [0, 2, 0, 3, 0, 3, 0, 3, 0, 3, 0, 3]),
        ]);
        let pb = build(&p).expect("an IC driver landing in a ClosedForm partition must load now that step 2b stamps it");
        let (p_1y, _) = pb.local_index[2].expect("1y is a free node");
        assert_eq!(pb.kinds[p_1y], PartitionKind::ClosedForm);
    }

    #[test]
    fn an_open_floating_input_pin_landing_in_a_stepped_partition_now_loads_and_classifies_stepped() {
        // Two capacitors on the SAME node as an open, FLOATING_INPUT pin (2a
        // here): Stepped (>= 2 capacitors), not ClosedForm — the load must
        // succeed regardless of which dynamic kind the pull lands in.
        let p = program(5, vec![
            source(0, 1, 0, 5.0),
            capacitor(1, 2, 0),
            capacitor(2, 2, 0),
            {
                let mut d = ls04(3, 1, 0, [0, 3, 2, 4, 0, 3, 0, 3, 0, 3, 0, 3]);
                d.pins[4].flags = crate::program::PIN_FLAG_OPEN; // 2a (pins[0..2]=vcc,gnd, then 1a,1y,2a,...): index 4 = 2a.
                d
            },
        ]);
        let pb = build(&p).expect("an open floating-input pull landing in a Stepped partition must load now that step 2b stamps it");
        let (p_2a, _) = pb.local_index[2].expect("2a is a free node");
        assert_eq!(pb.kinds[p_2a], PartitionKind::Stepped);
    }

    // ---- point 3: a dynamic partition holding a free IC supply node is
    // classified Stepped ------------------------------------------------

    #[test]
    fn a_closed_form_partition_holding_a_free_ic_supply_node_is_classified_stepped() {
        // vcc FREE (through a resistor from the 5V source), gnd fixed. Every
        // logic pin is tied straight to a FIXED node (never free), so no IC
        // driver/pull ever lands in vcc's partition at all -- only a plain
        // decoupling capacitor from vcc to gnd does (one free end, so NOT
        // rule 2a's fixed-pair case), isolating the promotion rule from the
        // `-3` decline: this partition holds a free IC supply node and one
        // capacitor, so it must be classified Stepped, not ClosedForm, and
        // `build` must still succeed (nothing here ever needs step 2b).
        let p = program(3, vec![
            source(0, 1, 0, 5.0),
            resistor(1, 2, 1, 10.0),
            capacitor(2, 2, 0),
            ls04(3, 2, 0, [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]),
        ]);
        let pb = build(&p).unwrap();
        let (p_vcc, _) = pb.local_index[2].expect("vcc is free");
        assert_eq!(pb.kinds[p_vcc], PartitionKind::Stepped, "a free IC supply node forces Stepped, never ClosedForm");
    }

    #[test]
    fn a_closed_form_partition_holding_a_74ls245_a_or_b_pin_is_classified_stepped() {
        // Fixed 5 V rails. a1 (logic pin 2) sits on an RC node: one counted
        // capacitor, so ClosedForm by count, but the pin is read AND driven,
        // so the partition must be Stepped. Every other logic pin is tied to
        // gnd.
        let mut pins = vec![pin(1), pin(0)];
        pins.extend((0..18).map(|i| pin(if i == 2 { 2 } else { 0 })));
        let mut params = vec![0.0; ic_param::COUNT];
        params[ic_param::VCC_MIN] = 4.75;
        params[ic_param::VCC_MAX] = 5.25;
        params[ic_param::FAM_FLAGS] = kinds::FAM_TTL as f64;
        params[ic_param::NOMINAL] = 5.0;
        params[ic_param::IO_MAX] = 0.024;
        params[ic_param::DELAY] = 20e-9;
        // 245's delay tail (W1d retrofit): oeEnable, oeDisable -- this test
        // never exercises timing, only partition classification, but
        // `IcRecord::from_device` indexes `params[13..17]` unconditionally
        // now that `kinds::delay_pairs(IC_74LS245)` is 2, so the vector must
        // carry them to avoid an out-of-bounds panic.
        params.extend([25e-9, 27e-9, 15e-9, 15e-9]);
        let ls245 = Device { kind: kinds::IC_74LS245, component_index: 3, pins, params, blob: vec![0.0; 19] };
        let p = program(3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 10_000.0), capacitor(2, 2, 0), ls245]);
        let pb = build(&p).unwrap();
        let (p_a1, _) = pb.local_index[2].expect("a1's node is free");
        assert_eq!(pb.kinds[p_a1], PartitionKind::Stepped);
    }

    #[test]
    fn union_find_handles_a_million_node_chain_without_recursing() {
        // The historical bug (W0): a recursive `find` spends one call-stack
        // frame per link in the parent chain, and a plain "always point a at
        // b" union with no size heuristic turns a chain of unions listed in
        // ascending order into a parent chain as long as the input. At
        // 1,000,000 nodes — the program format's own ceiling
        // (`program::MAX_NODES_OR_DEVICES`) — that recursion overflows the
        // stack. This exercises `UnionFind` directly (no dense solve, so no
        // memory ceiling) at exactly that size: iterative `find` must handle
        // it regardless of how deep any particular union order would have
        // made a naive tree.
        let n = 1_000_000;
        let mut uf = UnionFind::new(n);
        for i in 0..n - 1 {
            uf.union(i, i + 1);
        }
        let root = uf.find(0);
        for i in (0..n).step_by(9973) {
            assert_eq!(uf.find(i), root, "node {i} did not join the single chain's tree");
        }
        assert_eq!(uf.find(n - 1), root);
    }
    // ---- W1e: LED junctions (README, LEDs points 4 and 5) -----------------

    use crate::program::PIN_FLAG_OPEN;

    fn led(ci: usize, anode: usize, cathode: usize, burnt: f64) -> Device {
        Device { kind: kinds::LED, component_index: ci, pins: vec![pin(anode), pin(cathode)], params: vec![1.8, 2.0, 0.02, 0.0, 0.0, burnt], blob: vec![] }
    }

    fn bicolor(ci: usize, a1: usize, a2: usize, k: usize) -> Device {
        Device { kind: kinds::BICOLOR_LED, component_index: ci, pins: vec![pin(a1), pin(a2), pin(k)], params: vec![1.8, 2.0, 0.02, 0.02, 0.0], blob: vec![0.0] }
    }

    fn seg7_cc(ci: usize, pins: Vec<PinRecord>) -> Device {
        Device { kind: kinds::SEG7_CC, component_index: ci, pins, params: vec![2.0, 0.02], blob: vec![0.0] }
    }

    fn open_pin() -> PinRecord {
        PinRecord { node: 0, flags: PIN_FLAG_OPEN, open_hash: 0, dead_hash: 0 }
    }

    fn kind_of(pb: &PartitionBuild, node: usize) -> PartitionKind {
        pb.kinds[pb.local_index[node].expect("a free node").0]
    }

    #[test]
    fn a_led_beside_a_resistor_is_static_and_holds_a_junction() {
        let p = program(3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 220.0), led(2, 2, 0, 0.0)]);
        let pb = build(&p).unwrap();
        assert_eq!(pb.partitions.len(), 1);
        assert_eq!(pb.kinds, vec![PartitionKind::Static]);
        assert_eq!(pb.holds_junction, vec![true]);
    }

    #[test]
    fn a_led_beside_one_capacitor_is_stepped_never_closed_form() {
        let p = program(3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 1000.0), capacitor(2, 2, 0), led(3, 2, 0, 0.0)]);
        let pb = build(&p).unwrap();
        assert_eq!(kind_of(&pb, 2), PartitionKind::Stepped, "the exact exponential needs a linear network");
        // The same circuit without the LED is the ordinary closed-form case.
        let plain = build(&program(3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 1000.0), capacitor(2, 2, 0)])).unwrap();
        assert_eq!(kind_of(&plain, 2), PartitionKind::ClosedForm);
        // Stat 15 counts capacitors, not junctions.
        assert_eq!(pb.multi_capacitor_partitions, 0);
    }

    #[test]
    fn a_self_shorted_led_leaves_its_partition_linear() {
        // Both pins on node 2: the companion cancels, nothing is stamped, and
        // nothing is classified nonlinear.
        let p = program(3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 220.0), led(2, 2, 2, 0.0)]);
        let pb = build(&p).unwrap();
        assert_eq!(pb.holds_junction, vec![false]);
        assert_eq!(pb.kinds, vec![PartitionKind::Static]);
        // Beside one capacitor it stays closed-form.
        let p = program(3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 220.0), capacitor(2, 2, 0), led(3, 2, 2, 0.0)]);
        let pb = build(&p).unwrap();
        assert_eq!(kind_of(&pb, 2), PartitionKind::ClosedForm);
    }

    #[test]
    fn a_led_straight_across_an_ideal_source_belongs_to_no_partition_and_is_not_a_topology_error() {
        let p = program(2, vec![source(0, 1, 0, 5.0), led(1, 1, 0, 0.0)]);
        let pb = build(&p).expect("not -3: it is a constant load on the source");
        assert!(pb.partitions.is_empty());
        assert!(pb.holds_junction.is_empty());
    }

    #[test]
    fn a_burnt_led_joins_nothing_and_leaves_a_linear_partition() {
        // 5 V --R-- n2 --LED-- n3 --R-- gnd. Live: one partition holding the
        // junction. Burnt: no junction, so n2 and n3 are two partitions.
        let devices = |burnt: f64| vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 220.0), led(2, 2, 3, burnt), resistor(3, 3, 0, 220.0)];
        let live = build(&program(4, devices(0.0))).unwrap();
        assert_eq!(live.partitions.len(), 1);
        assert_eq!(live.holds_junction, vec![true]);
        let burnt = build(&program(4, devices(1.0))).unwrap();
        assert_eq!(burnt.partitions.len(), 2, "a burnt device joins nothing");
        assert_eq!(burnt.holds_junction, vec![false, false]);
        assert!(burnt.kinds.iter().all(|k| *k == PartitionKind::Static));
    }

    #[test]
    fn a_led_with_one_fixed_end_sits_in_the_partition_of_its_free_end() {
        // Anode on the 5 V rail, cathode free: a junction in the cathode's partition.
        let p = program(3, vec![source(0, 1, 0, 5.0), led(1, 1, 2, 0.0), resistor(2, 2, 0, 330.0)]);
        let pb = build(&p).unwrap();
        assert_eq!(pb.partitions.len(), 1);
        assert_eq!(pb.holds_junction, vec![true]);
    }

    #[test]
    fn a_bicolor_led_with_its_cathode_on_the_datum_puts_a1_and_a2_in_two_partitions() {
        let p = program(4, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 150.0), resistor(2, 1, 3, 330.0), bicolor(3, 2, 3, 0)]);
        let pb = build(&p).unwrap();
        assert_eq!(pb.partitions.len(), 2);
        assert_ne!(pb.local_index[2].unwrap().0, pb.local_index[3].unwrap().0);
        assert_eq!(pb.holds_junction, vec![true, true]);
        // With `k` free they share it.
        let p = program(5, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 150.0), resistor(2, 1, 3, 330.0), bicolor(3, 2, 3, 4), resistor(4, 4, 0, 47.0)]);
        let pb = build(&p).unwrap();
        assert_eq!(pb.partitions.len(), 1);
    }

    #[test]
    fn a_seg7_joins_its_segments_through_a_free_common_and_not_at_all_through_a_fixed_one() {
        let mut pins: Vec<PinRecord> = (2..10).map(pin).collect();
        pins.push(pin(10)); // com
        pins.push(open_pin());
        let mut devices = vec![source(0, 1, 0, 5.0)];
        for i in 0..8 {
            devices.push(resistor(1 + i, 1, 2 + i, 330.0));
        }
        devices.push(resistor(9, 10, 0, 10.0));
        devices.push(seg7_cc(10, pins.clone()));
        let free_common = build(&program(11, devices.clone())).unwrap();
        assert_eq!(free_common.partitions.len(), 1, "eight segments and the common are one partition");
        assert_eq!(free_common.partitions[0].len(), 9);

        // Common straight on the datum: each segment is its own partition.
        pins[8] = pin(0);
        let mut devices = devices;
        devices.pop();
        devices.pop(); // the common resistor and the display
        devices.push(seg7_cc(10, pins));
        let fixed_common = build(&program(10, devices)).unwrap();
        assert_eq!(fixed_common.partitions.len(), 8);
        assert!(fixed_common.partitions.iter().all(|p| p.len() == 1));
        assert!(fixed_common.holds_junction.iter().all(|&h| h));
    }

    #[test]
    fn force_stepped_and_a_junction_together_stay_stepped() {
        let mut p = program(3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 1000.0), capacitor(2, 2, 0), led(3, 2, 0, 0.0)]);
        p.options.force_stepped = true;
        assert_eq!(kind_of(&build(&p).unwrap(), 2), PartitionKind::Stepped);
    }

    // ---- W1e follow-up, gap 1: a watched read pin whose supply is free in a
    // Stepped partition promotes its closed-form partition ------------------

    #[derive(Clone, Copy)]
    enum Supply {
        Fixed,
        Static,
        Stepped,
    }

    /// 0=gnd, 1=5 V rail, 2=the IC's vcc (the rail itself for `Fixed`; 10
    /// ohm from it for `Static`; with a 1 uF decoupling capacitor as well for
    /// `Stepped`), 3=1a (10k from the rail and 1 uF to gnd: one capacitor,
    /// closed-form by count), 4=1y. Every other logic pin is on the datum.
    fn read_pin_program(supply: Supply) -> Program {
        let mut devices = vec![source(0, 1, 0, 5.0), resistor(1, 1, 3, 10_000.0), capacitor(2, 3, 0)];
        let vcc = match supply {
            Supply::Fixed => 1,
            Supply::Static => {
                devices.push(resistor(3, 1, 2, 10.0));
                2
            }
            Supply::Stepped => {
                devices.push(resistor(3, 1, 2, 10.0));
                devices.push(capacitor(4, 2, 0));
                2
            }
        };
        devices.push(ls04(5, vcc, 0, [3, 4, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]));
        program(5, devices)
    }

    #[test]
    fn a_closed_form_read_pin_partition_is_promoted_when_the_ic_supply_is_free_in_a_stepped_partition() {
        let pb = build(&read_pin_program(Supply::Stepped)).unwrap();
        let (p_vcc, _) = pb.local_index[2].unwrap();
        let (p_a, _) = pb.local_index[3].unwrap();
        assert_eq!(pb.kinds[p_vcc], PartitionKind::Stepped, "the supply's own partition (a free IC supply beside a capacitor)");
        assert_ne!(p_a, p_vcc, "a read pin is never unioned with its IC's supply");
        assert_eq!(pb.kinds[p_a], PartitionKind::Stepped, "one capacitor makes it closed-form by count; the moving supply promotes it");
    }

    #[test]
    fn a_closed_form_read_pin_partition_stays_closed_form_with_a_fixed_or_static_supply() {
        for supply in [Supply::Fixed, Supply::Static] {
            let pb = build(&read_pin_program(supply)).unwrap();
            let (p_a, _) = pb.local_index[3].unwrap();
            assert_eq!(pb.kinds[p_a], PartitionKind::ClosedForm, "a supply that moves only at events is re-aimed, not stepped");
        }
    }

    #[test]
    fn only_a_555s_trig_rst_and_thr_promote_a_partition_and_its_cv_does_not() {
        // 0=gnd, 1=5 V rail, 2=vcc (10 ohm from the rail + 1 uF: Stepped),
        // 3=TRIG and 5=CV, each on its own 10k/1 uF from the rail
        // (closed-form by count), 4=OUT, 6=DIS. RST on the rail, THR on gnd.
        let p = program(7, vec![
            source(0, 1, 0, 5.0),
            resistor(1, 1, 2, 10.0),
            capacitor(2, 2, 0),
            resistor(3, 1, 3, 10_000.0),
            capacitor(4, 3, 0),
            resistor(5, 1, 5, 10_000.0),
            capacitor(6, 5, 0),
            ne555_dev(7, 2, 0, [3, 4, 1, 5, 0, 6]),
        ]);
        let pb = build(&p).unwrap();
        assert_eq!(pb.kinds[pb.local_index[2].unwrap().0], PartitionKind::Stepped);
        assert_eq!(pb.kinds[pb.local_index[3].unwrap().0], PartitionKind::Stepped, "TRIG is watched");
        assert_eq!(pb.kinds[pb.local_index[5].unwrap().0], PartitionKind::ClosedForm, "CV is never read, so its bypass capacitor stays closed-form");
    }

    /// An `ne555` with no catalog window, pins in the record's order, `logic`
    /// in TRIG/OUT/RST/CV/THR/DIS order.
    fn ne555_dev(ci: usize, vcc: usize, gnd: usize, logic: [usize; 6]) -> Device {
        let mut params = vec![0.0; ic_param::COUNT];
        params[ic_param::VCC_MIN] = 2.0;
        params[ic_param::VCC_MAX] = 18.0;
        params[ic_param::NOMINAL] = 5.0;
        let mut pins = vec![pin(vcc), pin(gnd)];
        pins.extend(logic.map(pin));
        Device { kind: kinds::NE555, component_index: ci, pins, params, blob: vec![0.0; 7] }
    }

    // ---- gap 2: a driver on a fixed node joins both of its free supplies --

    /// 0=datum, 1=5 V rail, 2=1.5 V source, 3=vcc (10 ohm from the rail),
    /// 4=gnd (10 ohm to the datum), 1y on `y_node`. Every other output is on
    /// the datum and every input too, so 1y is the only pin that could join
    /// the supplies.
    fn both_supplies_free(y_node: usize) -> Program {
        program(5, vec![
            source(0, 1, 0, 5.0),
            source(1, 2, 0, 1.5),
            resistor(2, 1, 3, 10.0),
            resistor(3, 4, 0, 10.0),
            ls04(4, 3, 4, [0, y_node, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]),
        ])
    }

    #[test]
    fn an_output_on_a_fixed_node_joins_the_two_free_supplies_of_its_ic() {
        let pb = build(&both_supplies_free(2)).unwrap();
        assert_eq!(pb.local_index[3].unwrap().0, pb.local_index[4].unwrap().0, "one driver dirties one partition, and its stamp is HIGH into vcc, LOW into gnd");
    }

    #[test]
    fn an_output_on_the_datum_leaves_the_two_free_supplies_apart() {
        // A pin on the datum stamps nothing, so there is nothing to keep in
        // one partition and the supplies stay as their own resistors make them.
        let pb = build(&both_supplies_free(0)).unwrap();
        assert_ne!(pb.local_index[3].unwrap().0, pb.local_index[4].unwrap().0);
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for ResolvedSource {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.device_index, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.parent_node, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.child_node, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.parent_is_pos, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for PartitionKind {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            PartitionKind::Static => 0,
            PartitionKind::ClosedForm => 0,
            PartitionKind::Stepped => 0,
        }
    }
}

impl crate::snapshot::HeapBytes for RailTopology {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.device, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rail, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ret, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.exact, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.u0, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for HubSections {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.count, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.joint, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.device_section, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.node_section, w); }
        n
    }
}
