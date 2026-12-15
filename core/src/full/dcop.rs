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
use crate::program::{Device, Program};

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
/// of the result stands for device `i` of `program`. A kind whose DC
/// meaning is not ported yet is an error.
pub fn dc_program(program: &Program, scale: f64) -> Result<Program, String> {
    let mut devices = Vec::with_capacity(program.devices.len());
    let mut appended = Vec::new();
    for (index, device) in program.devices.iter().enumerate() {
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
                return Err(format!(
                    "dcop: device {index}: coupled_inductor has no DC program yet"
                ));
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
        options: program.options,
        digital_slot_count: program.digital_slot_count,
        channel_slot_count: program.channel_slot_count,
        devices,
        carry: program.carry.clone(),
    })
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

/// The operating point of `program` (rung a: the direct solve of the DC
/// program, which the core's load settles as one static solve), with the
/// values classic's commit writes.
pub fn operating_point(program: &Program) -> OperatingPoint {
    let failed = || OperatingPoint {
        converged: false,
        method: Method::Direct,
        regime_iterations: 0,
        voltages: Vec::new(),
        currents: Vec::new(),
        capacitors: Vec::new(),
        inductors: Vec::new(),
    };
    let Ok(dc) = dc_program(program, 1.0) else {
        return failed();
    };
    let Ok(engine) = Engine::load(&dc) else {
        return failed();
    };
    let voltages = engine.voltages().to_vec();
    let mut currents = engine.currents()[..program.devices.len()].to_vec();
    let mut capacitors = Vec::new();
    let mut inductors = Vec::new();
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
                    currents[index] += engine.currents()[appended];
                    appended += 1;
                }
                inductors.push((index, winding));
            }
            _ => {}
        }
    }
    OperatingPoint {
        converged: true,
        method: Method::Direct,
        regime_iterations: 1,
        voltages,
        currents,
        capacitors,
        inductors,
    }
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
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.regime_iterations, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.voltages, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.currents, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.capacitors, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.inductors, w); }
        n
    }
}
