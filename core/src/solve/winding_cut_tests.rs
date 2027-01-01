//! Boards with a node that only windings lead to, where the exact step's own
//! rates (`linexp`) stand beside the 1e-12 S node shunt's: 1e16 per second.
//!
//! [`BOARDS`]' currents were computed apart from the engine: the board's
//! equations, node shunts included, solved by eigenvalues in 60-digit
//! arithmetic. The rest are closed forms worked by hand.

use crate::engine::Engine;
use crate::kinds::{self, signal_gen_param as sg};
use crate::program::{Device, Options, PinRecord, Program};
use crate::solve::stepped::LINEXP_STEPS;

fn dev(kind: u32, ci: usize, pins: &[usize], params: Vec<f64>) -> Device {
    Device { kind, component_index: ci, pins: pins.iter().map(|&node| PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }).collect(), params, blob: vec![] }
}

fn load(nodes: usize, devices: Vec<Device>) -> Engine {
    Engine::load(&Program { node_count: nodes, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices, carry: vec![] }).unwrap()
}

/// A resistor between two nodes, a capacitor `[C, esr]`, a coil `[L, dcr]`, a
/// pair `[L1, L2, k, dcr1, dcr2]`.
enum Part {
    C(usize, usize, [f64; 2]),
    R(usize, usize, f64),
    L(usize, usize, [f64; 2]),
    T(usize, usize, usize, usize, [f64; 5]),
}
use Part::{C, L, R, T};

struct Board {
    what: &'static str,
    nodes: usize,
    /// Beside a 5 V source on node 1, node 0 ground.
    parts: &'static [Part],
    /// Each coil's and each pair's first winding's current, in order, at [`TIMES`].
    want: [&'static [f64]; 4],
}

const TIMES: [f64; 4] = [1e-5, 1e-4, 1e-3, 1e-2];

const BOARDS: [Board; 7] = [
    Board {
        what: "the reported board",
        nodes: 6,
        parts: &[R(2, 3, 254.0), R(3, 4, 20.8), R(4, 2, 2220.0), R(5, 2, 77.6), L(5, 2, [0.0246, 6.96]), L(5, 0, [0.00603, 3.52]), T(4, 3, 1, 2, [0.00295, 0.000524, 0.99, 1.0, 1.0])],
        want: [&[-1.23196688e-04, 7.72176165e-03, -3.10393954e-03], &[-7.82234476e-03, 4.71258260e-02, -1.30004686e-02], &[-1.22274791e-01, 1.67898797e-01, -6.39175551e-03], &[-4.09649712e-01, 4.47673108e-01, -2.35792655e-04]],
    },
    Board {
        what: "a transformer at the catalogue's values in series with a coil, loaded back to the joint",
        nodes: 4,
        parts: &[R(0, 1, 5400.0), R(3, 2, 5340.0), R(2, 3, 57.6), L(2, 0, [6.77e-05, 0.431]), T(2, 3, 2, 1, [0.001, 0.001, 0.98, 5.0, 5.0])],
        want: [&[1.03717881e-01, 6.61068625e-02], &[3.87204593e-01, 4.32311395e-02], &[9.13115038e-01, 6.09905796e-04], &[9.20640766e-01, 3.64788904e-13]],
    },
    Board {
        what: "two plain coils in series, 440 to 1 in size",
        nodes: 6,
        parts: &[R(4, 1, 489.0), R(3, 5, 11.0), R(4, 5, 3110.0), R(3, 1, 603.0), L(0, 2, [0.0193, 0.751]), L(5, 4, [0.000164, 0.15]), L(2, 1, [4.42e-05, 0.766])],
        want: [&[-2.58374085e-03, -3.29948281e-12, -2.58374086e-03], &[-2.57464552e-02, -3.29948281e-12, -2.57464552e-02], &[-2.48600222e-01, -3.29948281e-12, -2.48600222e-01], &[-1.79143647e+00, -3.29948281e-12, -1.79143647e+00]],
    },
    Board {
        what: "two transformers at the catalogue's values and two coils",
        nodes: 5,
        parts: &[R(4, 1, 61.4), R(1, 4, 14.8), R(2, 1, 3960.0), L(1, 2, [0.0088, 0.706]), L(3, 0, [4.95e-05, 1.32]), T(3, 2, 2, 4, [0.001, 0.001, 0.98, 5.0, 5.0]), T(1, 2, 4, 2, [0.001, 0.001, 0.98, 5.0, 5.0])],
        want: [&[2.70979893e-03, 2.54732461e-02, -2.54732461e-02, 1.64022079e-02], &[2.49221344e-02, 2.04368268e-01, -2.04368268e-01, 1.38510166e-01], &[1.77534102e-01, 5.61706007e-01, -5.61706007e-01, 2.88923018e-01], &[5.85575973e-01, 7.15204101e-01, -7.15204101e-01, 9.63417392e-02]],
    },
    Board {
        what: "coupled at 0.3, two joints of windings alone",
        nodes: 4,
        parts: &[R(0, 1, 9340.0), R(0, 3, 6260.0), R(1, 0, 96.8), L(3, 2, [2.14e-05, 1.39]), L(1, 0, [0.00296, 0.511]), T(0, 3, 2, 1, [0.042, 0.00302, 0.3, 9.97, 0.729])],
        want: [&[-1.57681216e-03, 1.68773196e-02, -8.77377088e-04], &[-1.01521409e-02, 1.67469206e-01, -9.45355594e-03], &[-8.66887553e-02, 1.55142297e+00, -8.59977577e-02], &[-3.74061242e-01, 8.04371389e+00, -3.73398733e-01]],
    },
    Board {
        what: "coupled at 0.9999, the closest the engine takes",
        nodes: 6,
        parts: &[R(4, 3, 12.2), R(5, 4, 996.0), R(3, 1, 358.0), R(0, 4, 761.0), L(1, 2, [1.39e-05, 4.94]), L(1, 3, [0.0232, 0.227]), T(5, 3, 3, 2, [0.000569, 0.00325, 0.9999, 0.153, 0.177])],
        want: [&[3.24660517e-03, 4.48985335e-04, 2.05411508e-04], &[5.48241084e-03, 8.83108140e-04, -7.91042534e-05], &[4.62989912e-03, 1.75272035e-03, -7.90963207e-05], &[1.00155674e-03, 5.44729744e-03, -7.83765671e-05]],
    },
    Board {
        what: "windings without resistance, coupled at 0.999",
        nodes: 5,
        parts: &[R(3, 1, 800.0), L(4, 1, [1e-4, 0.0]), L(4, 3, [1e-2, 0.0]), T(0, 3, 2, 1, [6e-3, 2e-4, 0.999, 0.0, 0.0]), C(3, 2, [1e-7, 0.1]), C(4, 3, [5e-8, 0.9])],
        want: [&[9.54532054e-03, 6.79782804e-04, -4.90719265e-03], &[-3.68610972e-02, 3.13559463e-02, -3.23635024e-02], &[-3.09183208e-01, 3.09236281e-01, -3.12819582e-01], &[-3.10412889e+00, 3.10412889e+00, -3.10804970e+00]],
    },
];

/// The largest error of `board`'s winding currents, in units of `share` of
/// the current and 1 nA, with the host's frames cut `frames` to a stretch.
fn worst(board: &Board, frames: usize, share: f64) -> f64 {
    let mut devices = vec![dev(kinds::VOLTAGE_SOURCE, 0, &[1, 0], vec![5.0])];
    let mut coils = Vec::new();
    for (i, part) in board.parts.iter().enumerate() {
        let ci = i + 1;
        devices.push(match *part {
            R(a, b, r) => dev(kinds::RESISTOR, ci, &[a, b], vec![r]),
            C(a, b, [c, esr]) => dev(kinds::CAPACITOR, ci, &[a, b], vec![c, esr, 0.0]),
            L(a, b, [l, dcr]) => dev(kinds::INDUCTOR, ci, &[a, b], vec![l, dcr, 0.0]),
            T(a1, b1, a2, b2, p) => dev(kinds::COUPLED_INDUCTOR, ci, &[a1, b1, a2, b2], p.to_vec()),
        });
        if matches!(part, L(..) | T(..)) {
            coils.push(ci);
        }
    }
    let mut e = load(board.nodes, devices);
    let (mut worst, mut from) = (0.0f64, 0.0);
    for (t, want) in TIMES.iter().zip(&board.want) {
        (1..=frames).for_each(|f| e.advance(from + (t - from) * f as f64 / frames as f64).unwrap());
        from = *t;
        for (&ci, w) in coils.iter().zip(*want) {
            worst = worst.max((e.currents()[ci] - w).abs() / (1e-9 + share * w.abs()));
        }
    }
    worst
}

/// The reported board read 3.9 A where 67 mA is right, growing at 2.7e4 per
/// second with nothing on it to drive that, and the second board faster. The
/// other four stayed finite and were off by 1 % (the plain coils) to 48 %,
/// their modes decaying at wrong rates.
#[test]
fn a_node_only_windings_lead_to_keeps_its_currents_within_w0_in_any_frame() {
    for board in &BOARDS {
        for frames in [1, 7] {
            let off = worst(board, frames, 1e-3);
            assert!(off <= 1.0, "{}, {frames} frames a stretch: {off:e} W0", board.what);
        }
    }
}

/// The joints' laws are taken out of the system before its modes are found,
/// so these boards take the exact step, and to far more digits than W0's.
#[test]
fn a_node_only_windings_lead_to_takes_the_exact_step() {
    for board in &BOARDS {
        LINEXP_STEPS.with(|c| c.set(0));
        let off = worst(board, 1, 1e-6);
        assert!(off <= 1.0, "{}: {off:e} of 1e-6", board.what);
        let steps = LINEXP_STEPS.with(|c| c.get());
        assert!((4..=40).contains(&steps), "{}: {steps} exact steps over four stretches", board.what);
    }
}

/// 5 V of `shape` at `hz` from node 1 to ground, as [`dev`]'s first.
fn generator(shape: u32, hz: f64) -> Device {
    let mut p = vec![0.0; sg::COUNT];
    p[sg::WAVEFORM] = shape as f64;
    (p[sg::AMPLITUDE], p[sg::FREQUENCY], p[sg::DUTY], p[sg::ENABLED]) = (5.0, hz, 0.5, 1.0);
    (p[sg::TR], p[sg::TF], p[sg::PW], p[sg::SEED]) = (1e-6, 1e-6, 5e-4, 1.0);
    Device { blob: vec![0.0], ..dev(kinds::SIGNAL_GEN, 0, &[1, 0], p) }
}

#[track_caller]
fn near(what: &str, got: f64, want: f64, share: f64) {
    assert!((got - want).abs() <= 1e-9 + share * want.abs(), "{what}: got {got:e}, want {want:e}");
}

/// 5 V, R1 100 ohm, L1 10 mH, the joint (node 3), L2 30 mH, R2 100 ohm,
/// ground, and a closed switch from the joint to ground. L1 carries `I = 5 /
/// 100` and L2 nothing when the switch opens at 20 ms (past all of them).
/// The joint's law then holds the two equal, and the flux round the loop is
/// what it was: `i(0) = L1 I / (L1 + L2)`. From there one RL, `tau = (L1 +
/// L2) / (R1 + R2)`, to `5 / 200`; the joint's voltage is `(R2 i + L2 i')`.
#[test]
fn a_switch_opening_at_the_joint_shares_the_flux_between_the_windings() {
    let devices = vec![
        dev(kinds::VOLTAGE_SOURCE, 0, &[1, 0], vec![5.0]),
        dev(kinds::RESISTOR, 1, &[1, 2], vec![100.0]),
        dev(kinds::INDUCTOR, 2, &[2, 3], vec![10e-3, 0.0, 0.0]),
        dev(kinds::INDUCTOR, 3, &[3, 4], vec![30e-3, 0.0, 0.0]),
        dev(kinds::RESISTOR, 4, &[4, 0], vec![100.0]),
        dev(kinds::SWITCH, 5, &[3, 0], vec![1.0]),
    ];
    let mut e = load(5, devices);
    e.advance(20e-3).unwrap();
    near("L1 before", e.currents()[2], 0.05, 1e-4);
    e.set_params(&[(5, 0, 0.0)]).unwrap();
    let (tau, i0, i1) = (40e-3 / 200.0, 0.05 * 10.0 / 40.0, 5.0 / 200.0);
    for dt in [1e-6, 0.3 * tau, 2.0 * tau, 20.0 * tau] {
        e.advance(20e-3 + dt).unwrap();
        let (i, di) = (i1 + (i0 - i1) * (-dt / tau).exp(), (i1 - i0) / tau * (-dt / tau).exp());
        near(&format!("L1 {dt:e} after"), e.currents()[2], i, 1e-4);
        near(&format!("L2 {dt:e} after"), e.currents()[3], i, 1e-4);
        near(&format!("the joint {dt:e} after"), e.voltages()[3], 100.0 * i + 30e-3 * di, 1e-4);
    }
}

/// 20 mA into a joint (node 1) of two windings, each through its resistor to
/// ground: 10 mH with 100 ohm and 10 mH with 300 ohm. The windings carry
/// the source's whole current from the start, shared as their inductances let
/// it, `i1(0) = I L2 / (L1 + L2)`, and then move to the resistors' share,
/// `I R2 / (R1 + R2)`, with `tau = (L1 + L2) / (R1 + R2)`.
#[test]
fn a_current_source_at_the_joint_is_carried_by_the_windings() {
    let (r1, r2, l1, l2, i) = (100.0, 300.0, 10e-3, 10e-3, 0.02);
    for frames in [1, 5] {
        let devices = vec![
            dev(kinds::CURRENT_SOURCE, 0, &[1, 0], vec![i, 0.0]),
            dev(kinds::INDUCTOR, 1, &[1, 2], vec![l1, 0.0, 0.0]),
            dev(kinds::RESISTOR, 2, &[2, 0], vec![r1]),
            dev(kinds::INDUCTOR, 3, &[1, 3], vec![l2, 0.0, 0.0]),
            dev(kinds::RESISTOR, 4, &[3, 0], vec![r2]),
        ];
        let mut e = load(4, devices);
        let (tau, start, end) = ((l1 + l2) / (r1 + r2), i * l2 / (l1 + l2), i * r2 / (r1 + r2));
        let mut from = 0.0;
        for t in [1e-6, 0.5 * tau, 2.0 * tau, 30.0 * tau] {
            (1..=frames).for_each(|f| e.advance(from + (t - from) * f as f64 / frames as f64).unwrap());
            from = t;
            let (i1, di1) = (end + (start - end) * (-t / tau).exp(), (end - start) / tau * (-t / tau).exp());
            near(&format!("L1 at {t:e}"), e.currents()[1], i1, 1e-6);
            near(&format!("L2 at {t:e}"), e.currents()[3], i - i1, 1e-6);
            near(&format!("the joint at {t:e}"), e.voltages()[1], r1 * i1 + l1 * di1, 1e-6);
        }
    }
}

/// A source, 100 ohm, 10 mH, the joint, 30 mH to ground: one RL of 40 mH. On
/// 5 V its charge is `I (t - tau (1 - e^(-t / tau)))`; on `5 sin(w t)` its
/// current is `5 / |Z| (sin(w t - phi) + sin(phi) e^(-t / tau))`.
#[test]
fn a_joint_reads_right_under_a_sine_and_in_the_charge() {
    let rest = || {
        [
            dev(kinds::RESISTOR, 1, &[1, 2], vec![100.0]),
            dev(kinds::INDUCTOR, 2, &[2, 3], vec![10e-3, 0.0, 0.0]),
            dev(kinds::INDUCTOR, 3, &[3, 0], vec![30e-3, 0.0, 0.0]),
        ]
    };
    let tau: f64 = 40e-3 / 100.0;
    let mut e = load(4, [dev(kinds::VOLTAGE_SOURCE, 0, &[1, 0], vec![5.0])].into_iter().chain(rest()).collect());
    e.charge_arm(&[1]).unwrap();
    for (from, to) in [(0.0, 0.3e-3), (0.3e-3, 5e-3)] {
        e.advance(to).unwrap();
        let q = |t: f64| 0.05 * (t - tau * (1.0 - (-t / tau).exp()));
        near(&format!("the charge to {to:e}"), 1e3 * e.take_charge()[2], 1e3 * (q(to) - q(from)), 1e-6);
    }

    let mut e = load(4, [generator(sg::SHAPE_SINE, 1000.0)].into_iter().chain(rest()).collect());
    let w = 2.0 * std::f64::consts::PI * 1000.0;
    let (z, phi) = ((100.0f64).hypot(w * 40e-3), (w * 40e-3 / 100.0).atan());
    for t in [0.13e-3, 1.1e-3, 7.7e-3] {
        e.advance(t).unwrap();
        near(&format!("under the sine at {t:e}"), e.currents()[2], 5.0 / z * ((w * t - phi).sin() + phi.sin() * (-t / tau).exp()), 1e-6);
    }
}

/// A coil and a transformer with nothing on its secondary, behind 12 ohm on
/// 1 kHz. No current can flow in the secondary, and what rounding left of its
/// equations read as a forcing that is no sine: the exact step declined, and
/// the trapezoid, over the whole periods of these frames, saw a source of 0 V
/// and read no current at all. Values in 60 digits, as [`BOARDS`]'.
#[test]
fn a_winding_with_a_free_end_keeps_the_exact_step_under_a_sine() {
    let devices = vec![
        generator(sg::SHAPE_SINE, 1000.0),
        dev(kinds::RESISTOR, 1, &[1, 2], vec![12.0]),
        dev(kinds::INDUCTOR, 2, &[2, 0], vec![1e-3, 1.0, 0.0]),
        dev(kinds::COUPLED_INDUCTOR, 3, &[2, 0, 3, 4], vec![0.086, 1.2e-4, 0.9, 4.6, 0.2]),
    ];
    let mut e = load(5, devices);
    LINEXP_STEPS.with(|c| c.set(0));
    for (t, coil, primary) in [(1e-3, -0.1483623687763879, -0.001641529569787432), (2e-3, -0.1483271026011751, -0.0016798686008228697)] {
        e.advance(t).unwrap();
        near(&format!("the coil at {t:e}"), e.currents()[2], coil, 1e-6);
        near(&format!("the primary at {t:e}"), e.currents()[3], primary, 1e-6);
    }
    let steps = LINEXP_STEPS.with(|c| c.get());
    assert!((2..=8).contains(&steps), "{steps} exact steps over two frames");
}

/// 100 ohm, 1 H and 10 ohm, the joint, 3 H and 10 ohm to ground, on a 10 Hz
/// triangle from -5 V: one RL of 120 ohm and 4 H on ramps of 200 V/s. The
/// joint at the very corners, where the engine reads the instant's own solve.
#[test]
fn a_joint_reads_right_at_a_triangles_corners() {
    let devices = vec![
        generator(sg::SHAPE_TRIANGLE, 10.0),
        dev(kinds::RESISTOR, 1, &[1, 2], vec![100.0]),
        dev(kinds::INDUCTOR, 2, &[2, 3], vec![1.0, 10.0, 0.0]),
        dev(kinds::INDUCTOR, 3, &[3, 0], vec![3.0, 10.0, 0.0]),
    ];
    let mut e = load(4, devices);
    let (res, tau, mut i) = (120.0, 4.0 / 120.0, 0.0);
    for (t, from, slope) in [(0.05, -5.0, 200.0), (0.1, 5.0, -200.0), (0.15, -5.0, 200.0)] {
        // `i` after a ramp of 50 ms, and the joint's `R i + L di/dt` there.
        let ramp = |dt: f64| (from + slope * (dt - tau)) / res;
        i = ramp(0.05) + (i - ramp(0.0)) * (-0.05f64 / tau).exp();
        e.advance(t).unwrap();
        near(&format!("the coils at {t}"), e.currents()[2], i, 1e-6);
        near(&format!("the joint at {t}"), e.voltages()[3], 10.0 * i + 3.0 * (from + slope * 0.05 - res * i) / 4.0, 1e-6);
    }
}

/// Three coils in a row from ground to a free end, two of them also beside
/// windings that carry 0.2 A: the joints' laws say none of the three
/// carries any current, and the modes alone left nanoamps in the first.
#[test]
fn coils_in_a_row_to_a_free_end_carry_nothing() {
    let pair = |ci: usize, pins: [usize; 4], p: [f64; 5]| dev(kinds::COUPLED_INDUCTOR, ci, &pins, p.to_vec());
    let coil = |ci: usize, pins: [usize; 2], l: f64, dcr: f64| dev(kinds::INDUCTOR, ci, &pins, vec![l, dcr, 0.0]);
    let devices = vec![
        dev(kinds::VOLTAGE_SOURCE, 0, &[1, 0], vec![5.0]),
        dev(kinds::RESISTOR, 1, &[1, 2], vec![125.0]),
        dev(kinds::RESISTOR, 2, &[0, 5], vec![171.0]),
        dev(kinds::RESISTOR, 3, &[2, 5], vec![4060.0]),
        coil(4, [0, 4], 3.23e-5, 0.88),
        coil(5, [5, 2], 1.55e-4, 3.01),
        coil(6, [4, 3], 4.21e-3, 0.4),
        pair(7, [6, 0, 2, 5], [3.05e-4, 4.2e-4, 0.99, 1.26, 0.805]),
        pair(8, [5, 6, 7, 3], [2.62e-4, 3.78e-4, 0.3, 0.224, 1.29]),
        pair(9, [5, 1, 5, 2], [2.68e-2, 4.04e-4, 0.3, 3.16, 0.669]),
    ];
    let mut e = load(8, devices);
    for t in TIMES {
        e.advance(t).unwrap();
        for ci in [4, 6] {
            assert!(e.currents()[ci].abs() < 1e-11, "coil {ci} at {t:e}: {:e}", e.currents()[ci]);
        }
    }
}

/// A dead pair winding (node 4 is free) whose partner carries 25 A, in the
/// same system as 1 H and 10 kilohm: `5 / (r + r R / (r + R))` once settled.
/// Making the dead winding's rounding zero and leaving its partner's, which
/// it cancels, read 24.90 A.
#[test]
fn a_dead_winding_leaves_its_partners_current_alone() {
    let devices = vec![
        dev(kinds::VOLTAGE_SOURCE, 0, &[1, 0], vec![5.0]),
        dev(kinds::RESISTOR, 1, &[1, 2], vec![1e4]),
        dev(kinds::INDUCTOR, 2, &[1, 3], vec![1.0, 0.1, 0.0]),
        dev(kinds::INDUCTOR, 3, &[2, 0], vec![1e-3, 0.1, 0.0]),
        dev(kinds::COUPLED_INDUCTOR, 4, &[3, 4, 2, 1], vec![1e-3, 1e-3, 0.999, 0.1, 0.1]),
    ];
    let mut e = load(5, devices);
    e.advance(0.3).unwrap();
    near("the partner's coil", e.currents()[3], 5.0 / (0.1 + 0.1 * 1e4 / (0.1 + 1e4)), 1e-5);
}

/// Three capacitors without resistance in a loop, at rest at load: no
/// instant says how a current divides among them, and its solve read 1e16 A.
/// The seed's own voltages stand: a node beyond 1 ohm holds the source's 5 V
/// while the joint's coils carry nothing.
#[test]
fn a_joint_beside_a_loop_of_ideal_capacitors_keeps_the_seed() {
    let cap = |ci: usize, pins: [usize; 2], c: f64| dev(kinds::CAPACITOR, ci, &pins, vec![c, 0.0, 0.0]);
    let devices = vec![
        dev(kinds::VOLTAGE_SOURCE, 0, &[1, 0], vec![5.0]),
        dev(kinds::RESISTOR, 1, &[1, 2], vec![1.0]),
        dev(kinds::RESISTOR, 2, &[2, 3], vec![2.0]),
        dev(kinds::RESISTOR, 3, &[2, 4], vec![5.0]),
        cap(4, [2, 3], 1e-6),
        cap(5, [3, 4], 1e-7),
        cap(6, [4, 2], 1e-8),
        dev(kinds::INDUCTOR, 7, &[2, 5], vec![1e-3, 1.0, 0.0]),
        dev(kinds::INDUCTOR, 8, &[5, 0], vec![3e-3, 1.0, 0.0]),
    ];
    let e = load(6, devices);
    for node in [2, 3, 4] {
        near(&format!("node {node} at load"), e.voltages()[node], 5.0, 1e-4);
    }
}

/// Transformers coupled at 0.98 and 0.9999 side by side, and a row of coils
/// that carries nothing: on the currents the two share their modes' digits,
/// and the exact step declined, or in another order of the nodes read 5 % off.
/// The modes are found in units of energy. Values as [`BOARDS`]'.
#[test]
fn transformers_side_by_side_keep_their_modes_apart() {
    let board = Board {
        what: "0.98 beside 0.9999",
        nodes: 8,
        parts: &[R(1, 2, 257.0), R(4, 1, 3940.0), R(5, 1, 186.0), L(1, 0, [2.35e-05, 4.65]), L(4, 0, [0.000267, 1.45]), L(5, 0, [1.31e-05, 0.46]), L(6, 3, [2.05e-05, 1.94]), T(7, 3, 2, 4, [0.000905, 0.0447, 0.3, 2.14, 0.168]), T(4, 0, 5, 7, [0.0208, 0.0187, 0.98, 2.12, 2.19]), T(4, 0, 5, 7, [0.00499, 0.00378, 0.9999, 0.972, 0.506])],
        want: [&[9.26617625e-01, 2.18224371e-03, 2.68154028e-02, 0.00000000e+00, 0.00000000e+00, 7.20604352e-05, 8.13062874e-05], &[1.07526881e+00, 8.92267083e-03, 2.68154028e-02, 0.00000000e+00, 0.00000000e+00, 3.25612819e-04, 4.66874217e-04], &[1.07526882e+00, 1.49523868e-02, 2.68154028e-02, 0.00000000e+00, 0.00000000e+00, 1.56852298e-03, 4.03958035e-03], &[1.07526882e+00, 6.71580540e-03, 2.68154028e-02, 0.00000000e+00, 0.00000000e+00, 3.84635820e-03, 1.01090847e-02]],
    };
    LINEXP_STEPS.with(|c| c.set(0));
    let off = worst(&board, 1, 1e-3);
    assert!(off <= 0.5, "{off:e} W0");
    assert!(LINEXP_STEPS.with(|c| c.get()) >= 4);
}
