//! Boards with a node that only windings lead to, where the exact step's own
//! rates (`linexp`) stand beside the 1e-12 S node shunt's: 1e16 per second.
//!
//! [`BOARDS`]' currents were computed apart from the engine: the board's
//! equations, node shunts included, solved by eigenvalues in 60-digit
//! arithmetic. The rest are closed forms worked by hand.

use crate::engine::Engine;
use crate::kinds;
use crate::program::{Device, Options, PinRecord, Program};

fn dev(kind: u32, ci: usize, pins: &[usize], params: Vec<f64>) -> Device {
    Device { kind, component_index: ci, pins: pins.iter().map(|&node| PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }).collect(), params, blob: vec![] }
}

fn load(nodes: usize, devices: Vec<Device>) -> Engine {
    Engine::load(&Program { node_count: nodes, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices, carry: vec![] }).unwrap()
}

/// A resistor between two nodes, a coil `[L, dcr]`, a pair `[L1, L2, k, dcr1, dcr2]`.
enum Part {
    R(usize, usize, f64),
    L(usize, usize, [f64; 2]),
    T(usize, usize, usize, usize, [f64; 5]),
}
use Part::{L, R, T};

struct Board {
    what: &'static str,
    nodes: usize,
    /// Beside a 5 V source on node 1, node 0 ground.
    parts: &'static [Part],
    /// Each coil's and each pair's first winding's current, in order, at [`TIMES`].
    want: [&'static [f64]; 4],
}

const TIMES: [f64; 4] = [1e-5, 1e-4, 1e-3, 1e-2];

const BOARDS: [Board; 6] = [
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
            L(a, b, [l, dcr]) => dev(kinds::INDUCTOR, ci, &[a, b], vec![l, dcr, 0.0]),
            T(a1, b1, a2, b2, p) => dev(kinds::COUPLED_INDUCTOR, ci, &[a1, b1, a2, b2], p.to_vec()),
        });
        if !matches!(part, R(..)) {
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
