//! W6-A2: the DC operating point (plan 1.0.0 row W6-A2; design note in the
//! W6A2 section of ship-logs/w6a1/NOTES.md). The reference is classic's
//! `SimEngine.dcOperatingPoint` (sim-engine.ts), agreed within W0 (R172).
//!
//! True-OP stamping is a transform of the program, not a stamp mode:
//! [`dc_program`] opens every capacitor (keeping its declared leakage) and
//! shorts every inductor through its winding resistance, so the transformed
//! program has no capacitor left, `partition::build` classifies every
//! partition `Static`, and the core's own static solve is the DC solve. The
//! nodes of what were stepped and closed-form partitions become ordinary
//! static unknowns there, which is how they join the full path.
//!
//! [`operating_point`] runs rung a of classic's ladder (the direct solve,
//! [`Method::Direct`]) and reads the commit values classic's
//! `_commitDcOperatingPointState` writes: each capacitor's terminal voltage
//! and each inductor's DC winding current. Rungs b to d (gmin stepping,
//! source stepping, pseudo-transient), the stability screen, the regime
//! outer loop and the facade's commit into a live engine are not here yet:
//! a direct solve that fails is reported as not converged.
//!
//! Test-only for now (`full-test` feature and `cargo test`), as the rest of
//! the full path until the facade lands.
use crate::engine::Engine;
use crate::kinds::{self, inductor_param};
use crate::program::{Device, Options, Program};

/// Classic's gmin ladder (stage b): every rung must converge before moving
/// down; the terminal 0 removes the overlay.
pub const GMIN_LADDER: [f64; 12] = [
    1e-2, 1e-3, 1e-4, 1e-5, 1e-6, 1e-7, 1e-8, 1e-9, 1e-10, 1e-11, 1e-12, 0.0,
];

/// Classic's `DC_OP_SOURCE_STEP_GMIN_G`: the gmin load held while source
/// stepping (stage c) ramps the sources.
pub const SOURCE_STEP_GMIN: f64 = 1e-9;

/// Classic's default `maxOuterRegimeIters`.
pub const DEFAULT_OUTER_REGIME_ITERS: usize = 8;

/// The least winding resistance an inductor is shorted through at the
/// operating point (classic: `terminalVoltage / Math.max(dcr, 1e-6)`).
pub const MIN_WINDING_OHMS: f64 = 1e-6;

/// The resistance an opened capacitor with no declared leakage is left as.
/// A device of the DC program stands in for every device of the program, so
/// indices (and with them currents and commit records) line up; 1 Tohm
/// carries at most 1 pA per volt, below W0's 1 nA at any rail the core
/// models, and keeps a node held only by capacitors from floating.
pub const OPEN_OHMS: f64 = 1e12;

/// The ladder stage that produced the accepted point (classic's `method`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Method {
    Direct,
    Gmin,
    Source,
    PseudoTransient,
}

/// One operating point, as classic's `DcOperatingPointResult` plus the
/// values its commit writes.
#[derive(Clone, Debug)]
pub struct OperatingPoint {
    pub converged: bool,
    /// The stage that produced the point (the last stage tried on failure).
    pub method: Method,
    /// Newton iterations over every solve of the ladder.
    pub iterations: u32,
    /// Regime re-solves performed.
    pub regime_iterations: u32,
    /// One voltage per node of the program (node 0 = 0).
    pub voltages: Vec<f64>,
    /// One current per device of the program, classic's `elementI` at the
    /// point: a capacitor's leakage current, an inductor's winding current
    /// plus its core-loss current.
    pub currents: Vec<f64>,
    /// `(device, vc)` for every capacitor: its terminal voltage.
    pub capacitors: Vec<(usize, f64)>,
    /// `(device, i)` for every inductor: its DC winding current.
    pub inductors: Vec<(usize, f64)>,
    /// SILENT1: `(device, i1, i2)` for every coupled inductor: its DC
    /// winding currents (classic's `tx:1`, `tx:2`).
    pub coupled: Vec<(usize, f64, f64)>,
    /// The point's own carry: its scratch engine's (the DC program's for
    /// rungs a to c, the program's for the pseudo-transient). `None` on
    /// failure. [`commit_carry`] takes the records of a kernel whose charges
    /// rest at the seed from it (ITEM1B).
    pub carry: Option<Vec<f64>>,
    /// W6A2d: the direct rung's regime still cycles at the instant (the DC
    /// program's load is a delta livelock), so there is no DC point; the
    /// ladder stops there (classic's regime settle caps out at stage a) and
    /// [`dc_operating_point`] takes the transient's own state at `t`.
    pub cycling: bool,
}

/// The sanitised outer-iteration budget (classic: a non-finite request
/// falls back to the default, a finite one is `max(1, round(n))`).
pub fn outer_regime_iters(requested: Option<f64>) -> usize {
    match requested {
        Some(n) if n.is_finite() => n.round().max(1.0) as usize,
        _ => DEFAULT_OUTER_REGIME_ITERS,
    }
}

/// `program` with true-OP stamping: every capacitor a resistor of its
/// leakage (or [`OPEN_OHMS`] when it declares none), every inductor a
/// resistor of `max(dcr, MIN_WINDING_OHMS)` with its core loss, if any,
/// appended as a resistor across the same pins, and every independent
/// source's magnitude multiplied by `scale` (source stepping). Device `i`
/// of the result stands for device `i` of `program`; an op-amp has no slew
/// limit there. A kind whose DC meaning is not ported yet is an error.
pub fn dc_program(program: &Program, scale: f64) -> Result<Program, String> {
    let mut devices = Vec::with_capacity(program.devices.len());
    let mut appended = Vec::new();
    for device in &program.devices {
        match device.kind {
            kinds::CAPACITOR => {
                let leakage = device.params[2];
                devices.push(as_resistor(
                    device,
                    if leakage > 0.0 { leakage } else { OPEN_OHMS },
                ));
            }
            kinds::INDUCTOR => {
                let dcr = device.params[inductor_param::DCR];
                devices.push(as_resistor(device, dcr.max(MIN_WINDING_OHMS)));
                let core_loss = device.params[inductor_param::CORE_LOSS];
                if core_loss > 0.0 {
                    appended.push(as_resistor(device, core_loss));
                }
            }
            kinds::COUPLED_INDUCTOR => {
                // SILENT1: classic's dcSolveMode stamp (coupledInductorModel):
                // each winding a short through `max(dcr_k, 1e-6)`; the mutual
                // term is d/dt coupling and stamps nothing. Winding 1 stands
                // in place (pins a1, b1), winding 2 is appended (a2, b2).
                let (r1, r2) = coupled_winding_ohms(device);
                devices.push(as_resistor(device, r1));
                appended.push(Device { pins: device.pins[2..4].to_vec(), ..as_resistor(device, r2) });
            }
            kinds::LM358 | kinds::MCP6002 | kinds::LM386 => {
                // ITEM1B: no slew limit at a point (nothing moves; classic's
                // operating point is its slew-off load, AR:785-790), so the
                // regime settle never enters a slew side.
                let mut still = device.clone();
                still.params[crate::devices::opamp::param::SLEW] = 0.0;
                devices.push(still);
            }
            kinds::VOLTAGE_SOURCE | kinds::CURRENT_SOURCE => {
                let mut scaled = device.clone();
                scaled.params[0] *= scale;
                devices.push(scaled);
            }
            _ => devices.push(device.clone()),
        }
    }
    devices.extend(appended);
    Ok(Program {
        node_count: program.node_count,
        options: Options { at_a_point: true, ..program.options },
        digital_slot_count: program.digital_slot_count,
        channel_slot_count: program.channel_slot_count,
        devices,
        carry: program.carry.clone(),
    })
}

/// A coupled inductor's two DC winding resistances, `max(dcr_k,
/// MIN_WINDING_OHMS)` (record params `[l1, l2, k, dcr1, dcr2]`).
fn coupled_winding_ohms(device: &Device) -> (f64, f64) {
    (device.params[3].max(MIN_WINDING_OHMS), device.params[4].max(MIN_WINDING_OHMS))
}

fn as_resistor(device: &Device, ohms: f64) -> Device {
    Device {
        kind: kinds::RESISTOR,
        component_index: device.component_index,
        pins: device.pins[..2].to_vec(),
        params: vec![ohms],
        blob: Vec::new(),
    }
}

/// Classic's `DC_OP_NEWTON_MAX_ITER` (SPICE's ITL1): every ladder solve's
/// Newton budget in place of the transient's 50.
pub const NEWTON_MAX_ITER: u32 = 1000;
/// Classic's pseudo-transient constants (stage d).
pub const PTA_H_MIN_S: f64 = 1e-9;
pub const PTA_H_MAX_S: f64 = 1e-3;
pub const PTA_STEPS_PER_H: u32 = 5;
pub const PTA_STEP_BUDGET: u32 = 500;
pub const PTA_SETTLE_V: f64 = 1e-6;
/// Classic's `DC_OP_STABILITY_MAX_SIZE` and `DC_OP_ESCAPE_KICK_SCALES`.
pub const STABILITY_MAX_SIZE: usize = 320;
pub const ESCAPE_KICK_SCALES: [f64; 2] = [0.25, 1.0];

/// The operating point of `program` with classic's default outer budget.
pub fn operating_point(program: &Program) -> OperatingPoint {
    operating_point_with(program, DEFAULT_OUTER_REGIME_ITERS)
}

/// Classic's ladder over `program` (its carry and start time as given):
/// a direct, b gmin stepping, c source stepping (each a static solve of the
/// DC program, a gmin overlay of one `ldr` per node to ground moved by
/// parameter events so every rung starts warm from the last), then d
/// pseudo-transient on the program itself. Every acceptance runs the regime
/// settle and the stability screen (escape kicks on a saddle).
pub fn operating_point_with(program: &Program, max_outer: usize) -> OperatingPoint {
    crate::solve::newton::with_newton_cap(NEWTON_MAX_ITER, || ladder(program, max_outer, Method::Direct))
}

/// The ladder from stage `from` on (earlier stages skipped: tests run each
/// stage alone).
fn ladder(program: &Program, max_outer: usize, from: Method) -> OperatingPoint {
    let mut c = Counters::default();
    let rank = |m: Method| m as u8;
    // a. direct
    let mut state = None;
    if rank(from) <= rank(Method::Direct) && Rung::attempt(&mut state, program, 0.0, 1.0, &mut c) {
        let r = state.as_mut().expect("a rung that converged");
        if r.settle(max_outer, &mut c) && r.accept_stable_or_escape(max_outer, &mut c) {
            return r.finish(program, Method::Direct, &c);
        }
    }
    // A regime that still cycles at the instant (an astable's latch with its
    // capacitor open) has no DC point on any rung: classic's regime settle
    // caps out at stage a and accepts there (W6A2d).
    if c.cycling {
        // Classic's capped settle: `max_outer` regime solves, each counting
        // at least one iteration.
        c.regime_iterations += max_outer as u32;
        c.iterations += max_outer as u32;
        return OperatingPoint {
            converged: false,
            method: Method::Direct,
            iterations: c.iterations,
            regime_iterations: c.regime_iterations,
            voltages: Vec::new(),
            currents: Vec::new(),
            capacitors: Vec::new(),
            inductors: Vec::new(),
            coupled: Vec::new(),
            carry: None,
            cycling: true,
        };
    }
    // b. gmin stepping (classic `_homotopyGminLadder`)
    let mut state = None;
    let mut ok = rank(from) <= rank(Method::Gmin);
    let mut last_success = 1e-1;
    for &g in GMIN_LADDER.iter().take(if ok { GMIN_LADDER.len() } else { 0 }) {
        if !Rung::attempt(&mut state, program, g, 1.0, &mut c) {
            let bisect = (last_success * if g > 0.0 { g } else { last_success * 0.1 }).sqrt();
            if !Rung::attempt(&mut state, program, bisect, 1.0, &mut c) || !Rung::attempt(&mut state, program, g, 1.0, &mut c) {
                ok = false;
                break;
            }
        }
        if g > 0.0 {
            last_success = g;
        }
    }
    if ok && rank(from) <= rank(Method::Gmin) {
        let r = state.as_mut().expect("a ladder that converged");
        if r.settle(max_outer, &mut c) && r.accept_stable_or_escape(max_outer, &mut c) {
            return r.finish(program, Method::Gmin, &c);
        }
    }
    // c. source stepping (classic `_homotopySourceLadder`)
    let mut state = None;
    let mut ok = rank(from) <= rank(Method::Source) && Rung::attempt(&mut state, program, SOURCE_STEP_GMIN, 0.0, &mut c);
    if ok {
        let (mut scale, mut increment) = (0.0f64, 0.1f64);
        while scale < 1.0 {
            let candidate = (scale + increment).min(1.0);
            if Rung::attempt(&mut state, program, SOURCE_STEP_GMIN, candidate, &mut c) {
                scale = candidate;
                increment *= 2.0;
            } else {
                increment /= 2.0;
                if increment < 1.0 / 1024.0 {
                    ok = false;
                    break;
                }
            }
        }
        ok = ok && Rung::attempt(&mut state, program, 0.0, 1.0, &mut c);
    }
    if ok {
        let r = state.as_mut().expect("a ladder that converged");
        if r.settle(max_outer, &mut c) && r.accept_stable_or_escape(max_outer, &mut c) {
            return r.finish(program, Method::Source, &c);
        }
    }
    // d. pseudo-transient on the program's own companions
    if let Ok(mut r) = Rung::load_with(program, false, 0.0, 1.0) {
        if pseudo_transient(&mut r.engine, &mut c) && r.accept_stable_or_escape(max_outer, &mut c) {
            return finish_pta(&mut r.engine, program, &c);
        }
    }
    OperatingPoint {
        converged: false,
        method: Method::PseudoTransient,
        iterations: c.iterations,
        regime_iterations: c.regime_iterations,
        voltages: Vec::new(),
        currents: Vec::new(),
        capacitors: Vec::new(),
        inductors: Vec::new(),
        coupled: Vec::new(),
        carry: None,
        cycling: false,
    }
}

#[derive(Default)]
struct Counters {
    iterations: u32,
    regime_iterations: u32,
    /// A direct-rung load declined as a delta livelock that is a latch's
    /// own cycle (W6A2d, narrowed by W6A2e).
    cycling: bool,
}

/// The carry a scratch load may take: a board record is dropped (a load
/// claims the live board it names, `carry::release_loaded_boards`).
/// For the DC program (`dc`), an integrator's record goes too: its device is
/// a resistor there, which carries none. So does the charge record of a
/// kernel whose charges rest at the seed (ITEM1B, `charges_rest_at_op`): an
/// op-amp's pole node has no memory of its own, so the point solves it
/// (classic's state `u` at the operating point, AR:785-790) instead of
/// holding the output from before an edit. Its regime record stays: a held
/// rail is kept while it is still a solution (positive feedback's memory)
/// and the regime settle leaves it when it is not; the start regime is the
/// one the instant's voltages push it into (`regime_at_rest`).
fn scratch_carry(program: &Program, carry: &[f64], dc: bool) -> Vec<f64> {
    let integrator = |device: usize| {
        program.devices.get(device).is_some_and(|d| matches!(d.kind, kinds::CAPACITOR | kinds::INDUCTOR | kinds::COUPLED_INDUCTOR))
    };
    let rests = |device: usize| program.devices.get(device).is_some_and(|d| crate::devices::kernel::charges_rest_at_op(d.kind));
    let mut out = Vec::with_capacity(carry.len());
    if let Ok(records) = crate::carry::records(carry) {
        for r in &records {
            let at_rest = r.family == crate::carry::FAMILY_KERNEL_CHARGE && rests(r.device);
            let device = program.devices.get(r.device);
            if dc && r.family == crate::carry::FAMILY_KERNEL_REGIME && rests(r.device) && r.values.len() >= 2 && device.map(|d| d.kind as f64) == Some(r.values[0]) {
                // The regime the point starts from, at the instant's
                // terminal voltages (its own kind's charge record); a hold
                // (chatter) is a state no point holds either.
                let device = device.expect("checked above");
                let v = records.iter().find(|q| q.device == r.device && q.family == crate::carry::FAMILY_KERNEL_CHARGE && q.values.len() >= 2 && q.values[0] == r.values[0] && q.values.len() >= 2 + q.values[1] as usize).map(|q| &q.values[2..2 + q.values[1] as usize]);
                let regime = crate::devices::kernel::regime_at_rest(device, r.values[1] as u8, v);
                crate::carry::push(&mut out, r.device, r.family, &[r.values[0], regime as f64]);
                continue;
            }
            if r.family != crate::carry::FAMILY_BOARD && !(dc && (integrator(r.device) || at_rest)) {
                out.extend([r.device as f64, r.family as f64, r.version as f64, r.values.len() as f64]);
                out.extend_from_slice(r.values);
            }
        }
    }
    out
}

/// `program` with every waveform source held at its level at the
/// program's start time (stage d: an operating point is at one instant, so
/// pseudo-time, which runs on the scratch clock, must not move a source;
/// classic pins its sources at `simTime` for `_dcPseudoTransient`). An
/// ideal clock or pulse becomes a `voltage_source` of that level on the
/// same pins; a `signal_gen` keeps its form (enabled, `rSource`) with its
/// shape set to `dc` at that level. Device `i` still stands for device `i`.
fn pinned_program(program: &Program) -> Program {
    use kinds::signal_gen_param as sg;
    let t = program.options.start_time;
    let mut out = program.clone();
    for device in &mut out.devices {
        match device.kind {
            kinds::CLOCK | kinds::CLOCK_GEN | kinds::PULSE_SOURCE | kinds::PULSE_GEN => {
                let level = crate::partition::source_value_at_load(device, t);
                device.kind = kinds::VOLTAGE_SOURCE;
                device.params = vec![level];
                device.blob = Vec::new();
            }
            kinds::SIGNAL_GEN => {
                let level = crate::waveform::signal_gen_voltage(&device.params, &device.blob, t);
                device.params[sg::WAVEFORM] = sg::SHAPE_DC as f64;
                device.params[sg::OFFSET] = level;
                device.blob = vec![0.0];
            }
            _ => {}
        }
    }
    out
}

fn overlay_ohms(g: f64) -> f64 {
    if g > 0.0 {
        1.0 / g
    } else {
        OPEN_OHMS
    }
}

/// One DC engine of the ladder: the DC program plus the gmin overlay, at a
/// gmin and source scale that parameter events move.
struct Rung {
    engine: Engine,
    /// The first overlay device (one per node `1..node_count`).
    overlay: usize,
    /// `(device, param, full value)` of every independent source.
    sources: Vec<(u32, u32, f64)>,
    g: f64,
    scale: f64,
    /// Stage d's scratch: the program itself (its own companions), which
    /// re-settles a kick by stepping on rather than by a regime settle.
    pta: bool,
}

impl Rung {
    fn load(program: &Program, g: f64, scale: f64) -> Result<Rung, i32> {
        Rung::load_with(program, true, g, scale)
    }

    /// `dc`: the DC program at `scale`; else the program itself (stage d),
    /// with the overlay at its open value so a kick can be re-solved by a
    /// parameter event.
    /// `Err` holds the load's error code (`-1` for a DC program that does
    /// not build).
    fn load_with(program: &Program, dc: bool, g: f64, scale: f64) -> Result<Rung, i32> {
        let pta = !dc;
        let mut dc = if dc { dc_program(program, scale).map_err(|_| -1)? } else { pinned_program(program) };
        dc.options.no_solution_cache = true;
        dc.carry = scratch_carry(program, &program.carry, !pta);
        let overlay = dc.devices.len();
        for node in 1..dc.node_count {
            dc.devices.push(Device {
                kind: kinds::LDR,
                component_index: 0,
                pins: vec![
                    crate::program::PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 },
                    crate::program::PinRecord { node: 0, flags: 0, open_hash: 0, dead_hash: 0 },
                ],
                params: vec![overlay_ohms(g)],
                blob: Vec::new(),
            });
        }
        let sources = program
            .devices
            .iter()
            .enumerate()
            .filter(|(_, d)| d.kind == kinds::VOLTAGE_SOURCE || d.kind == kinds::CURRENT_SOURCE)
            .map(|(i, d)| (i as u32, 0u32, d.params[0]))
            .collect();
        let engine = Engine::load(&dc).map_err(|e| e.code)?;
        Ok(Rung { engine, overlay, sources, g, scale, pta })
    }

    fn newton(&self) -> u32 {
        self.engine.stat(11) as u32
    }

    /// One converged solve at `(g, scale)`: a load when there is no engine
    /// yet, else a parameter event from the present iterate. A failed event
    /// leaves the engine as it was (`set_params`' all or nothing).
    fn attempt(state: &mut Option<Rung>, program: &Program, g: f64, scale: f64, c: &mut Counters) -> bool {
        match state {
            None => match Rung::load(program, g, scale) {
                Ok(r) => {
                    c.iterations += r.newton().max(1);
                    *state = Some(r);
                    true
                }
                Err(code) => {
                    // W6A2e: only a latch's own cycle (the load's livelock
                    // ran through a part with latched or hysteretic state,
                    // `kernel::take_latched_livelock`) is a regime still
                    // cycling; any other livelock is a failed rung.
                    let latched = crate::kernel::take_latched_livelock();
                    c.cycling |= code == crate::error::ERR_DELTA_LIVELOCK && latched && g == 0.0 && scale == 1.0;
                    false
                }
            },
            Some(r) => r.set(g, scale, c),
        }
    }

    fn set(&mut self, g: f64, scale: f64, c: &mut Counters) -> bool {
        let before = self.newton();
        let nodes = self.engine.node_count() as usize;
        let mut triples: Vec<(u32, u32, f64)> = (1..nodes).map(|k| ((self.overlay + k - 1) as u32, 0, overlay_ohms(g))).collect();
        triples.extend(self.sources.iter().map(|&(d, p, v)| (d, p, v * scale)));
        let ok = self.engine.set_params(&triples).is_ok();
        // Every solve is at least one iteration (classic counts a linear
        // system's one LU application as one); the core's static solve of a
        // linear partition counts none.
        c.iterations += self.newton().saturating_sub(before).max(1);
        if ok {
            self.g = g;
            self.scale = scale;
        }
        ok
    }

    /// The committed regime picture (classic `_dcCommittedRegimeSignature`):
    /// digital slots and every carried record but node-voltage ones,
    /// quantised to 1e-9; and the bench supplies' regimes alone.
    fn signatures(&mut self) -> (Vec<i128>, Vec<i128>) {
        let q = |v: f64| if v.is_finite() { (v * 1e9).round() as i128 } else { i128::MIN + v.is_nan() as i128 };
        let mut all: Vec<i128> = self.engine.digital_slots().iter().map(|&v| q(v)).collect();
        let mut psu = Vec::new();
        if let Ok(buf) = self.engine.carry_take() {
            if let Ok(records) = crate::carry::records(buf) {
                for r in records {
                    if r.family == crate::carry::FAMILY_KERNEL_CHARGE {
                        continue;
                    }
                    all.push(r.device as i128);
                    all.push(r.family as i128);
                    all.extend(r.values.iter().map(|&v| q(v)));
                    if r.family == crate::carry::FAMILY_PSU {
                        psu.extend(r.values.iter().map(|&v| q(v)));
                    }
                }
            }
        }
        (all, psu)
    }

    /// Classic `_dcRegimeSettle`: at gmin 0 and scale 1, re-solve until the
    /// committed regime picture stops moving, at most `max_outer` solves; at
    /// the cap a bench supply still switching declines.
    fn settle(&mut self, max_outer: usize, c: &mut Counters) -> bool {
        let mut psu_settled = true;
        for _ in 0..max_outer {
            let (before, psu_before) = self.signatures();
            c.regime_iterations += 1;
            if !self.set(0.0, 1.0, c) {
                return false;
            }
            let (after, psu_after) = self.signatures();
            if after == before {
                return true;
            }
            psu_settled = psu_after == psu_before;
        }
        psu_settled
    }

    /// Classic `_dcAcceptStableOrEscape`.
    fn accept_stable_or_escape(&mut self, max_outer: usize, c: &mut Counters) -> bool {
        let (verdict, jac) = screen(&self.engine);
        if verdict != Verdict::Unstable {
            return true;
        }
        let Some((nodes, matrix, g_big)) = jac else { return false };
        let Some(direction) = unstable_direction(&matrix, nodes.len(), g_big) else { return false };
        let saddle = self.engine.voltages().to_vec();
        let span = saddle.iter().filter(|v| v.is_finite()).fold(1.0f64, |m, v| m.max(v.abs()));
        for scale in ESCAPE_KICK_SCALES {
            for orientation in [1.0, -1.0] {
                let attempt = self.engine.snapshot();
                let mut kicked = saddle.clone();
                for (k, &node) in nodes.iter().enumerate() {
                    if node < kicked.len() {
                        kicked[node] = saddle[node] + orientation * scale * span * direction[k];
                    }
                }
                let resettled = if self.pta {
                    self.engine.dc_seed(&kicked).is_ok() && self.set(0.0, 1.0, c) && pseudo_transient(&mut self.engine, c)
                } else {
                    self.engine.dc_seed(&kicked).is_ok() && self.settle(max_outer, c)
                };
                if resettled && screen(&self.engine).0 != Verdict::Unstable {
                    return true;
                }
                self.engine.restore(&attempt);
            }
        }
        false
    }

    fn finish(&mut self, program: &Program, method: Method, c: &Counters) -> OperatingPoint {
        let carry = self.engine.carry_take().map(|b| b.to_vec()).ok();
        let voltages = self.engine.voltages().to_vec();
        let all = self.engine.currents().to_vec();
        let mut currents = all[..program.devices.len()].to_vec();
        let mut capacitors = Vec::new();
        let mut inductors = Vec::new();
        let mut coupled = Vec::new();
        let mut appended = program.devices.len();
        for (index, device) in program.devices.iter().enumerate() {
            let terminal = || voltages[device.pins[0].node] - voltages[device.pins[1].node];
            match device.kind {
                kinds::CAPACITOR => {
                    let leakage = device.params[2];
                    let vc = terminal();
                    currents[index] = if leakage > 0.0 { vc / leakage } else { 0.0 };
                    capacitors.push((index, vc));
                }
                kinds::INDUCTOR => {
                    let winding = terminal() / device.params[inductor_param::DCR].max(MIN_WINDING_OHMS);
                    currents[index] = winding;
                    if device.params[inductor_param::CORE_LOSS] > 0.0 {
                        currents[index] += all[appended];
                        appended += 1;
                    }
                    inductors.push((index, winding));
                }
                kinds::COUPLED_INDUCTOR => {
                    let (r1, r2) = coupled_winding_ohms(device);
                    let across = |k: usize| voltages[device.pins[k].node] - voltages[device.pins[k + 1].node];
                    let (i1, i2) = (across(0) / r1, across(2) / r2);
                    // Winding 1 is the element current (classic's updateCurrent).
                    currents[index] = i1;
                    appended += 1;
                    coupled.push((index, i1, i2));
                }
                _ => {}
            }
        }
        OperatingPoint {
            converged: true,
            method,
            iterations: c.iterations,
            regime_iterations: c.regime_iterations,
            voltages,
            currents,
            capacitors,
            inductors,
            coupled,
            carry,
            cycling: false,
        }
    }
}

/// Classic `_dcPseudoTransient` on a scratch engine of the program itself
/// (its own companions; the live engine never steps). Pseudo-time runs on
/// the scratch clock, whose program has every waveform source pinned at the
/// present instant ([`pinned_program`]), as classic's.
fn pseudo_transient(engine: &mut Engine, c: &mut Counters) -> bool {
    let mut h = PTA_H_MIN_S;
    let mut steps_at_h = 0;
    let mut previous = engine.voltages().to_vec();
    for _ in 0..PTA_STEP_BUDGET {
        let before = engine.stat(11) as u32;
        let attempt = engine.snapshot();
        if engine.advance(engine.time() + h).is_err() {
            engine.restore(&attempt);
            h = (h / 10.0).max(1e-12);
            steps_at_h = 0;
            continue;
        }
        c.iterations += (engine.stat(11) as u32).saturating_sub(before);
        let movement = engine.voltages().iter().zip(&previous).fold(0.0f64, |m, (v, p)| m.max((v - p).abs()));
        previous = engine.voltages().to_vec();
        if h >= PTA_H_MAX_S && movement < PTA_SETTLE_V {
            return true;
        }
        steps_at_h += 1;
        if h < PTA_H_MAX_S && steps_at_h >= PTA_STEPS_PER_H {
            h = (h * 10.0).min(PTA_H_MAX_S);
            steps_at_h = 0;
        }
    }
    false
}

/// The pseudo-transient's point: the settled engine's own state (classic
/// keeps its settled inductor currents), taken as its carry.
fn finish_pta(engine: &mut Engine, program: &Program, c: &Counters) -> OperatingPoint {
    let voltages = engine.voltages().to_vec();
    let currents = engine.currents()[..program.devices.len()].to_vec();
    let carry = engine.carry_take().map(|b| b.to_vec()).unwrap_or_default();
    let mut capacitors = Vec::new();
    let mut inductors = Vec::new();
    if let Ok(records) = crate::carry::records(&carry) {
        for r in records {
            match r.family {
                crate::carry::FAMILY_CAPACITOR if !r.values.is_empty() => capacitors.push((r.device, r.values[0])),
                crate::carry::FAMILY_INDUCTOR if !r.values.is_empty() => inductors.push((r.device, r.values[0])),
                _ => {}
            }
        }
    }
    OperatingPoint {
        converged: true,
        method: Method::PseudoTransient,
        iterations: c.iterations,
        regime_iterations: c.regime_iterations,
        voltages,
        currents,
        capacitors,
        inductors,
        coupled: Vec::new(),
        carry: Some(carry),
        cycling: false,
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Verdict {
    Stable,
    Unstable,
    Unknown,
}

/// Classic `_dcCandidateStability` on the static partitions' Jacobian at
/// the engine's point: the sign of det(J + gP) at g = 0 and past the largest
/// real root (P the identity: every unknown is a node).
fn screen(engine: &Engine) -> (Verdict, Option<(Vec<usize>, Vec<f64>, f64)>) {
    let Ok((nodes, matrix)) = engine.dc_jacobian() else { return (Verdict::Unknown, None) };
    let n = nodes.len();
    if n == 0 || n > STABILITY_MAX_SIZE {
        return (Verdict::Unknown, None);
    }
    let max_abs = matrix.iter().fold(0.0f64, |m, v| m.max(v.abs()));
    if !(max_abs > 0.0) || !max_abs.is_finite() {
        return (Verdict::Unknown, None);
    }
    let g_big = 1e6 * n as f64 * max_abs;
    let (s0, sinf) = (shifted_det_sign(&matrix, n, 0.0), shifted_det_sign(&matrix, n, g_big));
    if s0 == 0 || sinf == 0 {
        return (Verdict::Unknown, Some((nodes, matrix, g_big)));
    }
    let verdict = if s0 == sinf { Verdict::Stable } else { Verdict::Unstable };
    (verdict, Some((nodes, matrix, g_big)))
}

/// Classic `_dcShiftedDetSign`: row-equilibrated partial-pivot LU sign.
pub(crate) fn shifted_det_sign(matrix: &[f64], n: usize, shift: f64) -> i32 {
    let mut lu = matrix.to_vec();
    if shift != 0.0 {
        for r in 0..n {
            lu[r * n + r] += shift;
        }
    }
    for r in 0..n {
        let max = lu[r * n..(r + 1) * n].iter().fold(0.0f64, |m, v| m.max(v.abs()));
        if !(max > 0.0) || !max.is_finite() {
            return 0;
        }
        for v in &mut lu[r * n..(r + 1) * n] {
            *v *= 1.0 / max;
        }
    }
    let mut sign = 1;
    for col in 0..n {
        let mut pivot_row = col;
        let mut max_val = lu[col * n + col].abs();
        for r in col + 1..n {
            if lu[r * n + col].abs() > max_val {
                max_val = lu[r * n + col].abs();
                pivot_row = r;
            }
        }
        if !(max_val > 1e-12) || !max_val.is_finite() {
            return 0;
        }
        if pivot_row != col {
            sign = -sign;
            for k in col..n {
                lu.swap(col * n + k, pivot_row * n + k);
            }
        }
        let pivot = lu[col * n + col];
        if pivot < 0.0 {
            sign = -sign;
        }
        for r in col + 1..n {
            let m = lu[r * n + col] / pivot;
            if m == 0.0 {
                continue;
            }
            for k in col + 1..n {
                lu[r * n + k] -= m * lu[col * n + k];
            }
        }
    }
    sign
}

/// Classic `_dcDenseSolveFactory` and `_dcUnstableDirection`: bisect the
/// shift to the largest real root, then eight steps of inverse iteration
/// there; the direction is normalised (max 1) with its largest entry
/// positive.
fn unstable_direction(matrix: &[f64], n: usize, g_big: f64) -> Option<Vec<f64>> {
    let s0 = shifted_det_sign(matrix, n, 0.0);
    if s0 == 0 {
        return None;
    }
    let (mut low, mut high) = (0.0f64, g_big);
    for _ in 0..60 {
        let mid = 0.5 * (low + high);
        if !(mid > low) || !(mid < high) {
            break;
        }
        let s = shifted_det_sign(matrix, n, mid);
        if s == 0 || s != s0 {
            high = mid;
        } else {
            low = mid;
        }
    }
    let shift = 0.5 * (low + high);
    let mut lu = matrix.to_vec();
    for r in 0..n {
        lu[r * n + r] += shift;
    }
    let mut row_scale = vec![0.0; n];
    for r in 0..n {
        let max = lu[r * n..(r + 1) * n].iter().fold(0.0f64, |m, v| m.max(v.abs()));
        if !(max > 0.0) || !max.is_finite() {
            return None;
        }
        row_scale[r] = 1.0 / max;
        for v in &mut lu[r * n..(r + 1) * n] {
            *v *= 1.0 / max;
        }
    }
    let mut pivots = vec![0usize; n];
    for col in 0..n {
        let mut pivot_row = col;
        let mut max_val = lu[col * n + col].abs();
        for r in col + 1..n {
            if lu[r * n + col].abs() > max_val {
                max_val = lu[r * n + col].abs();
                pivot_row = r;
            }
        }
        if max_val == 0.0 || !max_val.is_finite() {
            return None;
        }
        pivots[col] = pivot_row;
        if pivot_row != col {
            for k in 0..n {
                lu.swap(col * n + k, pivot_row * n + k);
            }
        }
        let pivot = lu[col * n + col];
        for r in col + 1..n {
            let m = lu[r * n + col] / pivot;
            lu[r * n + col] = m;
            if m == 0.0 {
                continue;
            }
            for k in col + 1..n {
                lu[r * n + k] -= m * lu[col * n + k];
            }
        }
    }
    let solve = |rhs: &[f64]| -> Option<Vec<f64>> {
        let mut w: Vec<f64> = (0..n).map(|r| rhs[r] * row_scale[r]).collect();
        for col in 0..n {
            if pivots[col] != col {
                w.swap(col, pivots[col]);
            }
        }
        for r in 0..n {
            let s: f64 = (0..r).map(|k| lu[r * n + k] * w[k]).sum();
            w[r] -= s;
        }
        for r in (0..n).rev() {
            let s: f64 = (r + 1..n).map(|k| lu[r * n + k] * w[k]).sum();
            w[r] = (w[r] - s) / lu[r * n + r];
            if !w[r].is_finite() {
                return None;
            }
        }
        Some(w)
    };
    let mut direction = vec![1.0; n];
    for _ in 0..8 {
        let next = solve(&direction)?;
        let max = next.iter().fold(0.0f64, |m, v| m.max(v.abs()));
        if !(max > 0.0) || !max.is_finite() {
            return None;
        }
        direction = next.iter().map(|v| v / max).collect();
    }
    let anchor = (0..n).max_by(|&a, &b| direction[a].abs().total_cmp(&direction[b].abs()))?;
    if direction[anchor] < 0.0 {
        for v in &mut direction {
            *v = -*v;
        }
    }
    Some(direction)
}

/// Classic `_commitDcOperatingPointState` as a carry block: `live` (the
/// live engine's own carry) with every capacitor's `[vc]`, every inductor's
/// `[i]`, every coupled inductor's `[i1, i2]` (SILENT1) and every charge kernel's terminal voltages replaced by the point's
/// values (a record the live carry lacks is added); everything else (IC
/// registers, latches, SoC, boards) stays the live engine's. A
/// pseudo-transient point commits its scratch engine's own records for the
/// capacitor and inductor families. ITEM1B: a kernel whose charges rest at
/// the seed (`charges_rest_at_op`, an op-amp) takes its charge and regime
/// records from the point's own carry: its pole node is internal, not a
/// node of the program, so the point's voltages cannot write it, and the
/// regime the point settled in goes with it.
pub fn commit_carry(program: &Program, live: &[f64], op: &OperatingPoint) -> Result<Vec<f64>, String> {
    use crate::carry::{FAMILY_CAPACITOR, FAMILY_COUPLED, FAMILY_INDUCTOR, FAMILY_KERNEL_CHARGE, FAMILY_KERNEL_REGIME};
    let records = crate::carry::records(live)?;
    let mut out = Vec::with_capacity(live.len());
    let mut caps: Vec<(usize, f64)> = op.capacitors.clone();
    let mut inds: Vec<(usize, f64)> = op.inductors.clone();
    let mut pairs: Vec<(usize, f64, f64)> = op.coupled.clone();
    let rests = |device: usize| program.devices.get(device).is_some_and(|d| crate::devices::kernel::charges_rest_at_op(d.kind));
    let mut at_rest: Vec<(usize, u32, u32, Vec<f64>)> = Vec::new();
    if let Some(own) = &op.carry {
        for r in crate::carry::records(own)? {
            if (r.family == FAMILY_KERNEL_CHARGE || r.family == FAMILY_KERNEL_REGIME) && rests(r.device) {
                at_rest.push((r.device, r.family, r.version, r.values.to_vec()));
            }
        }
    }
    for r in records {
        let mut values = r.values.to_vec();
        if let Some(at) = at_rest.iter().position(|q| q.0 == r.device && q.1 == r.family) {
            values = at_rest.remove(at).3;
            out.extend([r.device as f64, r.family as f64, r.version as f64, values.len() as f64]);
            out.extend_from_slice(&values);
            continue;
        }
        match r.family {
            FAMILY_CAPACITOR => {
                if let Some(at) = caps.iter().position(|&(d, _)| d == r.device) {
                    values[0] = caps.remove(at).1;
                }
            }
            FAMILY_INDUCTOR => {
                if let Some(at) = inds.iter().position(|&(d, _)| d == r.device) {
                    values[0] = inds.remove(at).1;
                }
            }
            FAMILY_COUPLED if values.len() >= 2 => {
                if let Some(at) = pairs.iter().position(|&(d, _, _)| d == r.device) {
                    let (_, i1, i2) = pairs.remove(at);
                    values[0] = i1;
                    values[1] = i2;
                }
            }
            FAMILY_KERNEL_CHARGE => {
                if let Some(device) = program.devices.get(r.device) {
                    let t = values.get(1).copied().unwrap_or(0.0) as usize;
                    if t == device.pins.len() && values.len() >= 2 + t {
                        for (k, pin) in device.pins.iter().enumerate() {
                            if let Some(&v) = op.voltages.get(pin.node) {
                                values[2 + k] = v;
                            }
                        }
                    }
                }
            }
            _ => {}
        }
        out.extend([r.device as f64, r.family as f64, r.version as f64, values.len() as f64]);
        out.extend_from_slice(&values);
    }
    for (d, vc) in caps {
        crate::carry::push(&mut out, d, FAMILY_CAPACITOR, &[vc]);
    }
    for (d, i) in inds {
        crate::carry::push(&mut out, d, FAMILY_INDUCTOR, &[i]);
    }
    for (d, i1, i2) in pairs {
        crate::carry::push(&mut out, d, FAMILY_COUPLED, &[i1, i2]);
    }
    for (d, family, version, values) in at_rest {
        out.extend([d as f64, family as f64, version as f64, values.len() as f64]);
        out.extend_from_slice(&values);
    }
    Ok(out)
}

/// The facade's `dcOperatingPoint` on a live engine loaded from `program`:
/// the ladder runs on scratch engines built from `program` with the live
/// engine's carry at its time; on success the live engine is reloaded with
/// the committed carry, its clock kept. On failure (or a reload that fails)
/// the live engine is untouched and `voltages` are its own. The ladder and
/// the reload read the engine's live params (`set_params` since the load),
/// not `program`'s; the live engine adopts the reload (its identity, stats
/// and snapshots kept) and publishes the point's currents.
pub fn dc_operating_point(live: &mut Engine, program: &Program, max_outer: Option<f64>) -> OperatingPoint {
    let outer = outer_regime_iters(max_outer);
    let carry = match live.carry_take() {
        Ok(b) => b.to_vec(),
        Err(_) => Vec::new(),
    };
    let mut p = live.with_live_params(program);
    p.carry = carry.clone();
    p.options.start_time = live.time();
    let mut op = operating_point_with(&p, outer);
    let unchanged = |op: &mut OperatingPoint, live: &Engine| {
        op.converged = false;
        op.voltages = live.voltages().to_vec();
    };
    if op.cycling {
        // No DC point (W6A2d): the OP is the transient's own state at `t`,
        // which the live engine already holds (SPICE's UIC start), so it
        // stays as it is and nothing is committed.
        op.converged = true;
        op.voltages = live.voltages().to_vec();
        op.currents = live.currents()[..p.devices.len().min(live.currents().len())].to_vec();
        return op;
    }
    if !op.converged {
        unchanged(&mut op, live);
        return op;
    }
    let committed = match commit_carry(&p, &carry, &op) {
        Ok(c) => c,
        Err(_) => {
            unchanged(&mut op, live);
            return op;
        }
    };
    p.carry = committed;
    match Engine::load(&p) {
        Ok(engine) => {
            live.adopt(engine);
            // The reload re-solves cold: hold the point (a latch's Newton
            // would walk back to the saddle the ladder escaped).
            let _ = live.dc_resolve(&op.voltages);
            // The live solve lands within its Newton tolerance of the point,
            // its device currents a step behind its voltages (a zener's
            // ~0.5 uA at the knee); classic publishes the point itself, KCL
            // closed: the point's voltages and currents are the readout
            // (an open cap's current its leakage), the state the re-solve's.
            let _ = live.dc_seed(&op.voltages);
            live.publish_currents(&op.currents);
            op.voltages = live.voltages().to_vec();
        }
        Err(_) => unchanged(&mut op, live),
    }
    op
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::program::{Options, PinRecord};

    fn dev(kind: u32, pins: &[usize], params: Vec<f64>) -> Device {
        Device {
            kind,
            component_index: 0,
            pins: pins
                .iter()
                .map(|&node| PinRecord {
                    node,
                    flags: 0,
                    open_hash: 0,
                    dead_hash: 0,
                })
                .collect(),
            params,
            blob: vec![],
        }
    }

    fn program(node_count: usize, devices: Vec<Device>) -> Program {
        Program {
            node_count,
            options: Options::default(),
            digital_slot_count: 0,
            channel_slot_count: 0,
            devices,
            carry: Vec::new(),
        }
    }

    #[track_caller]
    fn w0_v(what: &str, got: f64, want: f64) {
        assert!(
            (got - want).abs() <= 100e-6 + 1e-3 * want.abs(),
            "{what}: got {got:e}, want {want:e}"
        );
    }

    #[track_caller]
    fn w0_i(what: &str, got: f64, want: f64) {
        assert!(
            (got - want).abs() <= 1e-9 + 1e-3 * want.abs(),
            "{what}: got {got:e}, want {want:e}"
        );
    }

    /// dc-operating-point "puts the full source voltage on a series cap with
    /// no divider current": 5 V, 1 kohm, 1 uF.
    #[test]
    fn series_cap_takes_the_full_rail() {
        let p = program(
            3,
            vec![
                dev(kinds::VOLTAGE_SOURCE, &[1, 0], vec![5.0]),
                dev(kinds::RESISTOR, &[1, 2], vec![1e3]),
                dev(kinds::CAPACITOR, &[2, 0], vec![1e-6, 0.0, 0.0]),
            ],
        );
        let op = operating_point(&p);
        assert!(op.converged);
        assert_eq!(op.method, Method::Direct);
        w0_v("cap", op.capacitors[0].1, 5.0);
        w0_i("resistor", op.currents[1], 0.0);
        assert_eq!(op.currents[2], 0.0);
    }

    /// "settles a cap across the bottom of a divider at the divider voltage".
    #[test]
    fn divider_cap_takes_the_divider_voltage() {
        let p = program(
            3,
            vec![
                dev(kinds::VOLTAGE_SOURCE, &[1, 0], vec![5.0]),
                dev(kinds::RESISTOR, &[1, 2], vec![1e3]),
                dev(kinds::RESISTOR, &[2, 0], vec![3e3]),
                dev(kinds::CAPACITOR, &[2, 0], vec![1e-6, 0.0, 0.0]),
            ],
        );
        let op = operating_point(&p);
        assert!(op.converged);
        w0_v("cap", op.capacitors[0].1, 3.75);
    }

    /// "treats an inductor as a short bounded by its winding resistance":
    /// 5 V, 10 ohm, inductor dcr 2 ohm -> 5/12 A; ideal (dcr 0) -> 0.5 A.
    #[test]
    fn inductor_is_a_winding_resistance_short() {
        for (dcr, want) in [(2.0, 5.0 / 12.0), (0.0, 0.5)] {
            let p = program(
                3,
                vec![
                    dev(kinds::VOLTAGE_SOURCE, &[1, 0], vec![5.0]),
                    dev(kinds::RESISTOR, &[1, 2], vec![10.0]),
                    dev(kinds::INDUCTOR, &[2, 0], vec![1e-3, dcr, 0.0]),
                ],
            );
            let op = operating_point(&p);
            assert!(op.converged);
            w0_i(&format!("inductor (dcr {dcr})"), op.inductors[0].1, want);
            w0_i(&format!("elementI (dcr {dcr})"), op.currents[2], want);
        }
    }

    /// SILENT1 (d): classic's coupled inductor at DC (model-families.ts
    /// coupledInductorModel, dcSolveMode): each winding a short through
    /// `max(dcr_k, 1e-6)`, the mutual term nothing, each winding's current
    /// `v_k / max(dcr_k, 1e-6)`. 5 V through 1 kohm into each winding: 5 mA
    /// each, both a1 and a2 at the short's 5 nV; with dcr1 1 kohm winding 1
    /// takes 2.5 mA at 2.5 V. Before, the DC program refused the kind and the
    /// pseudo-transient's pinned windings read 5 V across each.
    #[test]
    fn coupled_inductor_windings_are_winding_resistance_shorts() {
        for (dcr1, want1, va1) in [(0.0, 5e-3, 5e-9), (1e3, 2.5e-3, 2.5)] {
            let p = program(
                4,
                vec![
                    dev(kinds::VOLTAGE_SOURCE, &[1, 0], vec![5.0]),
                    dev(kinds::RESISTOR, &[1, 2], vec![1e3]),
                    dev(kinds::RESISTOR, &[1, 3], vec![1e3]),
                    dev(kinds::COUPLED_INDUCTOR, &[2, 0, 3, 0], vec![1e-3, 4e-3, 0.9, dcr1, 0.0]),
                ],
            );
            let op = operating_point(&p);
            assert!(op.converged);
            assert_eq!(op.method, Method::Direct, "dcr1 {dcr1}: the direct rung, not the pseudo-transient");
            w0_v(&format!("a1 (dcr1 {dcr1})"), op.voltages[2], va1);
            w0_v(&format!("a2 (dcr1 {dcr1})"), op.voltages[3], 5e-9);
            w0_i(&format!("elementI, winding 1 (dcr1 {dcr1})"), op.currents[3], want1);
            assert_eq!(op.coupled.len(), 1);
            assert_eq!(op.coupled[0].0, 3);
            w0_i(&format!("winding 1 (dcr1 {dcr1})"), op.coupled[0].1, want1);
            w0_i(&format!("winding 2 (dcr1 {dcr1})"), op.coupled[0].2, 5e-3);
        }
    }

    /// "keeps a declared capacitor leakage path conducting at the point":
    /// 5 V, 1 Mohm into a cap leaking through 1 Mohm -> 2.5 V, 2.5 uA.
    #[test]
    fn leakage_conducts_at_the_point() {
        let p = program(
            3,
            vec![
                dev(kinds::VOLTAGE_SOURCE, &[1, 0], vec![5.0]),
                dev(kinds::RESISTOR, &[1, 2], vec![1e6]),
                dev(kinds::CAPACITOR, &[2, 0], vec![1e-6, 0.0, 1e6]),
            ],
        );
        let op = operating_point(&p);
        assert!(op.converged);
        w0_v("cap", op.capacitors[0].1, 2.5);
        w0_i("leakage", op.currents[2], 2.5e-6);
    }

    fn bjt(c: usize, b: usize, e: usize) -> Device {
        dev(kinds::BJT_NPN, &[c, b, e], vec![1e-14, 100.0, 1.0, 1.0, 1.0, 75.0, 0.0])
    }

    /// dc-homotopy-pathological "bistable BJT latch": 5 V, rc 1k / 1.01k,
    /// rb 10k cross-coupled. Nodes: 1 vcc, 2 c1, 3 c2, 4 b1, 5 b2.
    fn bjt_latch() -> Program {
        program(
            6,
            vec![
                dev(kinds::VOLTAGE_SOURCE, &[1, 0], vec![5.0]),
                dev(kinds::RESISTOR, &[1, 2], vec![1e3]),
                dev(kinds::RESISTOR, &[1, 3], vec![1010.0]),
                dev(kinds::RESISTOR, &[3, 4], vec![1e4]),
                dev(kinds::RESISTOR, &[2, 5], vec![1e4]),
                bjt(2, 4, 0),
                bjt(3, 5, 0),
            ],
        )
    }

    #[track_caller]
    fn assert_latched(op: &OperatingPoint) {
        assert!(op.converged, "latch OP failed at {:?}", op.method);
        let (v1, v2) = (op.voltages[2], op.voltages[3]);
        assert!(v1.min(v2) < 0.4 && v1.max(v2) > 4.0, "{:?}: Vc1 {v1}, Vc2 {v2}: not a stable state", op.method);
    }

    /// "the accepted point is one of the two stable states, not the saddle":
    /// the direct solve walks to the saddle; the screen escapes it.
    #[test]
    fn the_latch_lands_on_a_stable_state_not_the_saddle() {
        let op = operating_point(&bjt_latch());
        assert_latched(&op);
        assert_eq!(op.method, Method::Direct);
        let again = operating_point(&bjt_latch());
        assert_eq!(op.voltages, again.voltages, "repeated cold runs land on the identical point");
    }

    /// Each homotopy stage alone (b gmin, c source, d pseudo-transient)
    /// reaches a stable state of the latch: every rung warm from the last,
    /// each acceptance screened.
    #[test]
    fn every_stage_alone_lands_the_latch() {
        for from in [Method::Gmin, Method::Source, Method::PseudoTransient] {
            let op = crate::solve::newton::with_newton_cap(NEWTON_MAX_ITER, || ladder(&bjt_latch(), 8, from));
            assert_eq!(op.method, from);
            assert_latched(&op);
        }
    }

    /// The screen's determinant pencil (classic `_dcShiftedDetSign`): a
    /// saddle (one growing mode) flips sign between g = 0 and g large; a
    /// stable point does not.
    #[test]
    fn the_pencil_sign_separates_a_saddle_from_a_stable_point() {
        let stable = [2.0, -1.0, -1.0, 2.0];
        let saddle = [1.0, -2.0, -2.0, 1.0];
        assert_eq!(shifted_det_sign(&stable, 2, 0.0), shifted_det_sign(&stable, 2, 1e9));
        assert_ne!(shifted_det_sign(&saddle, 2, 0.0), shifted_det_sign(&saddle, 2, 1e9));
        let d = unstable_direction(&saddle, 2, 1e9).expect("a growing mode");
        assert!((d[0] - 1.0).abs() < 1e-9 && (d[1] - 1.0).abs() < 1e-9, "{d:?}");
    }

    /// "impossible parallel sources fail cleanly through the whole ladder".
    #[test]
    fn impossible_parallel_sources_fail_cleanly() {
        let p = program(
            2,
            vec![
                dev(kinds::VOLTAGE_SOURCE, &[1, 0], vec![5.0]),
                dev(kinds::VOLTAGE_SOURCE, &[1, 0], vec![3.0]),
                dev(kinds::RESISTOR, &[1, 0], vec![1e3]),
            ],
        );
        let op = operating_point(&p);
        assert!(!op.converged);
        assert_eq!(op.method, Method::PseudoTransient);
    }

    /// The commit into a live engine (classic `_commitDcOperatingPointState`):
    /// a series RC run part way, then the OP: the cap holds the full rail,
    /// the clock is unchanged, and the next step starts from the point.
    #[test]
    fn the_commit_reloads_the_live_engine_at_the_point_with_its_clock() {
        let p = program(
            3,
            vec![
                dev(kinds::VOLTAGE_SOURCE, &[1, 0], vec![5.0]),
                dev(kinds::RESISTOR, &[1, 2], vec![1e3]),
                dev(kinds::CAPACITOR, &[2, 0], vec![1e-6, 0.0, 0.0]),
            ],
        );
        let mut live = Engine::load(&p).expect("load");
        live.advance(2e-4).expect("advance");
        let t = live.time();
        assert!(live.voltages()[2] < 4.0, "mid-charge before the OP");
        let op = dc_operating_point(&mut live, &p, None);
        assert!(op.converged);
        assert_eq!(op.method, Method::Direct, "the live carry's capacitor record must not sink the DC program's load");
        assert_eq!(live.time().to_bits(), t.to_bits(), "the clock is kept");
        w0_v("cap node after commit", live.voltages()[2], 5.0);
        live.advance(t + 1e-3).expect("advance after the OP");
        w0_v("cap node a step later", live.voltages()[2], 5.0);
    }

    /// W6A2d: an astable (NE555) has no DC point: with its capacitor open
    /// its latch chases itself at the instant (the DC program's load is a
    /// delta livelock, -7), where classic's regime settle caps out and
    /// accepts at stage a. The OP of a regime still cycling at `t` is the
    /// transient's own state at `t` (SPICE's UIC start): accepted at stage
    /// a, the live engine kept as it is, its clock and its voltages.
    #[test]
    fn a_still_cycling_regime_takes_the_present_state_at_t() {
        let p = crate::solve::observe_tests::astable();
        // And with a switch under way: 100 ns after the reset at `reset` and
        // after the set that follows it (before and after the chip has looked at
        // TRIG's pace), OUT and DIS have yet to answer.
        let (up, down) = (11_000.0 * 10e-9, (10_000.0 + 10_000.0 / 1010.0) * 10e-9);
        let (reset, to) = (up * 3f64.ln(), 5.0 * 10.0 / 1010.0);
        let from = 5.0 - 5.0 / 3.0 * (-500e-9 / up).exp();
        let set = reset + 500e-9 + down * ((from - to) / (5.0 / 3.0 - to)).ln();
        for at in [0.0, 3.3e-5, reset + 100e-9, set + 100e-9, set + 300e-9] {
            let mut live = Engine::load(&p).expect("load");
            if at > 0.0 {
                live.advance(at).expect("advance");
            }
            let (t, v) = (live.time(), live.voltages().to_vec());
            let op = dc_operating_point(&mut live, &p, None);
            assert!(op.converged, "at {at}: the astable's OP is accepted");
            assert_eq!(op.method, Method::Direct, "at {at}: at stage a, as classic's capped regime settle");
            assert_eq!(op.regime_iterations, DEFAULT_OUTER_REGIME_ITERS as u32, "at {at}: the settle's cap, as classic counts it");
            assert!(op.iterations >= op.regime_iterations, "at {at}: every capped solve counts");
            assert_eq!(live.time().to_bits(), t.to_bits(), "at {at}: the clock is kept");
            assert_eq!(op.voltages, v, "at {at}: the point is the state at t");
            assert_eq!(live.voltages(), &v[..], "at {at}: the live engine is as it was");
            let again = dc_operating_point(&mut live, &p, None);
            assert_eq!(again.voltages, v, "at {at}: a second OP lands on the same point");
        }
    }

    /// W6A2e: only a latch's own cycle is a regime still cycling. A
    /// livelock no part with latched or hysteretic state owns (a plain
    /// 74LS04 chasing itself through R, a three-gate ring, and the ring on a
    /// board whose 555 holds its state outside it) is a failed direct rung,
    /// and the ladder goes on (to gmin here) as before W6A2d. The OP of the
    /// program alone (its own carry, none): through `dc_operating_point` the
    /// live carry seeds each gate's level and the direct rung settles.
    #[test]
    fn a_livelock_no_latch_owns_walks_the_ladder() {
        use crate::solve::ic_tests::{ls04_oscillator_program, ls04_ring_program};
        for (name, p) in [("74ls04 RC", ls04_oscillator_program()), ("ring", ls04_ring_program(false)), ("ring + idle 555", ls04_ring_program(true))] {
            let dc = dc_program(&p, 1.0).expect("dc program");
            assert_eq!(Engine::load(&dc).err().map(|e| e.code), Some(crate::error::ERR_DELTA_LIVELOCK), "{name}: the direct rung livelocks");
            let op = operating_point(&p);
            assert!(!op.cycling, "{name}: no latch owns the cycle");
            assert!(op.converged, "{name}: the ladder goes on");
            assert_eq!(op.method, Method::Gmin, "{name}: past stage a");
        }
    }

    /// W6A2e: a Schmitt oscillator's cycle (a 74HC14 through R, C open) is
    /// its hysteresis's own, as the 555's is its flip-flop's: no DC point,
    /// so the ladder stops at stage a with the settle's cap.
    #[test]
    fn a_schmitt_oscillators_livelock_is_a_latchs_own_cycle() {
        let mut p = crate::solve::ic_tests::hc14_oscillator_program(true).0;
        p.digital_slot_count = 6;
        let op = operating_point(&p);
        assert!(op.cycling, "the Schmitt input owns the cycle");
        assert_eq!(op.method, Method::Direct);
        assert_eq!(op.regime_iterations, DEFAULT_OUTER_REGIME_ITERS as u32);
        let op = operating_point(&crate::solve::observe_tests::astable());
        assert!(op.cycling, "the 555's flip-flop owns the cycle");
    }

    /// W6A2c ruling 2: the point is of the circuit as it stands, with every
    /// live param `set_params` moved since the load (the host passes the
    /// load-time program). 5 V set to 3 V before the OP: the cap takes 3 V,
    /// and the reload keeps 3 V for the steps after it.
    #[test]
    fn the_op_reads_the_engines_current_params() {
        let p = program(
            3,
            vec![
                dev(kinds::VOLTAGE_SOURCE, &[1, 0], vec![5.0]),
                dev(kinds::RESISTOR, &[1, 2], vec![1e3]),
                dev(kinds::CAPACITOR, &[2, 0], vec![1e-6, 0.0, 0.0]),
            ],
        );
        let mut live = Engine::load(&p).expect("load");
        live.set_params(&[(0, 0, 3.0)]).expect("set_params");
        let op = dc_operating_point(&mut live, &p, None);
        assert!(op.converged);
        w0_v("cap at the point", op.capacitors[0].1, 3.0);
        w0_v("source node after commit", live.voltages()[1], 3.0);
        live.advance(1e-3).expect("advance after the OP");
        w0_v("cap node a step later", live.voltages()[2], 3.0);
    }

    /// W6A2c ruling 3: after the commit the published currents are the
    /// point's (classic's elementI: an open cap carries its leakage, 0 here,
    /// not the reload's own picoamps), the engine keeps its identity (its
    /// counters run on, as across a restore) and a snapshot taken before
    /// the OP still restores on it.
    #[test]
    fn the_commit_publishes_the_points_currents_on_the_same_engine() {
        let p = program(
            3,
            vec![
                dev(kinds::VOLTAGE_SOURCE, &[1, 0], vec![5.0]),
                dev(kinds::RESISTOR, &[1, 2], vec![1e3]),
                dev(kinds::CAPACITOR, &[2, 0], vec![1e-6, 0.0, 0.0]),
                dev(kinds::DIODE, &[2, 0], vec![0.7, 1.0, 0.1, 0.0, 0.0, 0.0]),
            ],
        );
        let mut live = Engine::load(&p).expect("load");
        for k in 1..=5 {
            live.advance(k as f64 * 2e-5).expect("advance");
        }
        let before = live.snapshot();
        let (t, v_before) = (live.time().to_bits(), live.voltages().to_vec());
        let steps = live.stat(10) + live.stat(11);
        assert!(steps > 0.0, "the advances stepped and iterated");
        let op = dc_operating_point(&mut live, &p, None);
        assert!(op.converged);
        assert_eq!(live.currents()[2], 0.0, "an open cap carries no current at the point");
        assert_eq!(live.currents()[1].to_bits(), op.currents[1].to_bits());
        assert!((live.stat(10) + live.stat(11)) >= steps, "counters run on across the commit: {} < {steps}", (live.stat(10) + live.stat(11)));
        live.restore(&before);
        assert_eq!((live.time().to_bits(), live.voltages().to_vec()), (t, v_before));
    }

    /// "reports failure and leaves the engine exactly as it was".
    #[test]
    fn a_failed_op_leaves_the_live_engine_untouched() {
        let good = program(2, vec![dev(kinds::VOLTAGE_SOURCE, &[1, 0], vec![5.0]), dev(kinds::RESISTOR, &[1, 0], vec![1e3])]);
        let mut live = Engine::load(&good).expect("load");
        live.advance(1e-3).expect("advance");
        let before = (live.time().to_bits(), live.voltages().to_vec());
        let mut bad = good.clone();
        bad.devices.push(dev(kinds::VOLTAGE_SOURCE, &[1, 0], vec![3.0]));
        let op = dc_operating_point(&mut live, &bad, None);
        assert!(!op.converged);
        assert_eq!((live.time().to_bits(), live.voltages().to_vec()), before);
        assert_eq!(op.voltages, before.1);
    }

    /// W6A2c ruling 1: an operating point is at time t, so stage d holds
    /// every source at the present instant (classic `_dcPseudoTransient`
    /// steps pseudo-time with the sources pinned). A 50 Hz sine through
    /// 1 kohm into 1 uF, at 2.5 ms (a quarter of its phase on from the
    /// 90-degree start): the cap takes cos(pi/4) V and stays there.
    #[test]
    fn stage_d_holds_a_moving_source_at_the_present_instant() {
        use kinds::signal_gen_param as sg;
        let mut params = vec![0.0; sg::COUNT];
        params[sg::WAVEFORM] = kinds::signal_gen_param::SHAPE_SINE as f64;
        params[sg::AMPLITUDE] = 1.0;
        params[sg::FREQUENCY] = 50.0;
        params[sg::PHASE_DEG] = 90.0;
        params[sg::DUTY] = 0.5;
        params[sg::TR] = 1e-9;
        params[sg::TF] = 1e-9;
        params[sg::PW] = 1e-3;
        params[sg::ENABLED] = 1.0;
        let mut p = program(
            3,
            vec![
                dev(kinds::SIGNAL_GEN, &[1, 0], params),
                dev(kinds::RESISTOR, &[1, 2], vec![1e3]),
                dev(kinds::CAPACITOR, &[2, 0], vec![1e-6, 0.0, 0.0]),
            ],
        );
        p.devices[0].blob = vec![0.0];
        p.options.start_time = 2.5e-3;
        let op = crate::solve::newton::with_newton_cap(NEWTON_MAX_ITER, || ladder(&p, 8, Method::PseudoTransient));
        assert!(op.converged, "a pinned source settles");
        assert_eq!(op.method, Method::PseudoTransient);
        let want = std::f64::consts::FRAC_1_SQRT_2;
        w0_v("source node", op.voltages[1], want);
        w0_v("cap", op.capacitors[0].1, want);
    }

    /// dc-operating-point "solves an easy linear circuit directly with
    /// sensible counters": every solve of the ladder counts at least one
    /// Newton iteration (classic's solve is one iteration for a linear
    /// system), and a linear circuit settles in one or two regime solves.
    #[test]
    fn a_linear_direct_solve_counts_its_solves() {
        let p = program(
            3,
            vec![
                dev(kinds::VOLTAGE_SOURCE, &[1, 0], vec![5.0]),
                dev(kinds::RESISTOR, &[1, 2], vec![1e3]),
                dev(kinds::RESISTOR, &[2, 0], vec![3e3]),
                dev(kinds::CAPACITOR, &[2, 0], vec![1e-6, 0.0, 0.0]),
            ],
        );
        let op = operating_point(&p);
        assert!(op.converged);
        assert_eq!(op.method, Method::Direct);
        assert!((1..=2).contains(&op.regime_iterations), "regime solves {}", op.regime_iterations);
        assert!(op.iterations >= 1, "iterations {}", op.iterations);
    }

    /// dc-homotopy-pathological "the accepted point is one of the two
    /// stable states" through the facade: the commit must hold the point on
    /// the live engine. A reload of a circuit with no capacitor re-solves
    /// cold, and its Newton walks back to the saddle the ladder escaped.
    #[test]
    fn the_commit_holds_the_latched_state_on_the_live_engine() {
        let p = bjt_latch();
        let mut live = Engine::load(&p).expect("load");
        let op = dc_operating_point(&mut live, &p, None);
        assert_latched(&op);
        let (vc1, vc2) = (live.voltages()[2], live.voltages()[3]);
        assert!(vc1.min(vc2) < 0.4 && vc1.max(vc2) > 4.0, "live engine after commit: vc1 {vc1}, vc2 {vc2}");
        w0_v("live vc1 is the point's", vc1, op.voltages[2]);
    }

    /// dc-homotopy-pathological "lands cleanly on the knee with a
    /// self-consistent branch current": 9 V, 330 ohm, a 5.1 V zener at its
    /// knee. The published frame after the commit closes Ohm's law and KCL
    /// within 1 nA (the live solve's own zener current is ~0.5 uA behind
    /// its voltages, within its Newton tolerance).
    #[test]
    fn the_commit_publishes_a_self_consistent_frame_at_the_zener_knee() {
        let p = program(
            3,
            vec![
                dev(kinds::VOLTAGE_SOURCE, &[1, 0], vec![9.0]),
                dev(kinds::RESISTOR, &[1, 2], vec![330.0]),
                dev(kinds::ZENER_DIODE, &[0, 2], vec![0.7, 1.0, 0.1, 5.1, 0.005, 0.0, 0.0]),
            ],
        );
        let mut live = Engine::load(&p).expect("load");
        let op = dc_operating_point(&mut live, &p, None);
        assert!(op.converged);
        let (v, i) = (live.voltages().to_vec(), live.currents().to_vec());
        assert!(v[2] > 5.0 && v[2] < 5.3, "cathode {}", v[2]);
        assert!((i[1] - (v[1] - v[2]) / 330.0).abs() <= 1e-9, "Ohm: {:e}", i[1] - (v[1] - v[2]) / 330.0);
        assert!(i[2] < -0.005, "the zener conducts in reverse: {}", i[2]);
        assert!((i[1] + i[2]).abs() <= 1e-9, "KCL: {:e}", i[1] + i[2]);
    }

    #[test]
    fn outer_budget_is_sanitised_as_classic() {
        assert_eq!(outer_regime_iters(None), 8);
        assert_eq!(outer_regime_iters(Some(f64::NAN)), 8);
        assert_eq!(outer_regime_iters(Some(f64::INFINITY)), 8);
        assert_eq!(outer_regime_iters(Some(0.2)), 1);
        assert_eq!(outer_regime_iters(Some(3.6)), 4);
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Method {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            Method::Direct => 0,
            Method::Gmin => 0,
            Method::Source => 0,
            Method::PseudoTransient => 0,
        }
    }
}

impl crate::snapshot::HeapBytes for OperatingPoint {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.converged, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.method, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.iterations, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.regime_iterations, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.voltages, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.currents, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.capacitors, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.inductors, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.coupled, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.carry, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cycling, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Verdict {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            Verdict::Stable => 0,
            Verdict::Unstable => 0,
            Verdict::Unknown => 0,
        }
    }
}
