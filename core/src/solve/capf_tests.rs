//! CAPF1 (release blocker 32): a capacitor's current at an instant must not
//! depend on where the host's frames cut the run.
use crate::engine::Engine;
use crate::kinds::{self, signal_gen_param as sg};
use crate::program::{Device, Options, PinRecord, Program};

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

fn dev(kind: u32, ci: usize, pins: &[usize], params: Vec<f64>, blob: Vec<f64>) -> Device {
    Device { kind, component_index: ci, pins: pins.iter().map(|&n| pin(n)).collect(), params, blob }
}

fn sine(ci: usize, pos: usize, neg: usize, amplitude: f64, offset: f64, frequency: f64, r_source: f64) -> Device {
    let mut params = vec![0.0; sg::COUNT];
    params[sg::WAVEFORM] = sg::SHAPE_SINE as f64;
    params[sg::AMPLITUDE] = amplitude;
    params[sg::OFFSET] = offset;
    params[sg::FREQUENCY] = frequency;
    params[sg::DUTY] = 0.5;
    params[sg::TR] = 1e-6;
    params[sg::TF] = 1e-6;
    params[sg::PW] = 5e-4;
    params[sg::SEED] = 1.0;
    params[sg::ENABLED] = 1.0;
    params[sg::R_SOURCE] = r_source;
    dev(kinds::SIGNAL_GEN, ci, &[pos, neg], params, vec![0.0])
}

/// Synthetic boards 93 (ideal) and 94 (Norton): 2 V at 1 kHz about 2.5 V into 47 kohm and 1 uF; the Norton form
/// is the generator's 47 kohm source resistance standing for the resistor. Returns the program and the capacitor's
/// device index and node.
fn board93(norton: bool) -> (Program, usize, usize) {
    let (devices, cap, node) = if norton {
        (vec![sine(0, 1, 0, 2.0, 2.5, 1000.0, 47e3), dev(kinds::CAPACITOR, 1, &[1, 0], vec![1e-6, 0.0, 0.0], vec![])], 1, 1)
    } else {
        (vec![sine(0, 1, 0, 2.0, 2.5, 1000.0, 0.0), dev(kinds::RESISTOR, 1, &[1, 2], vec![47e3], vec![]), dev(kinds::CAPACITOR, 2, &[2, 0], vec![1e-6, 0.0, 0.0], vec![])], 2, 2)
    };
    (Program { node_count: 3, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices, carry: Vec::new() }, cap, node)
}

#[test]
fn a_sine_driven_rcs_capacitor_current_is_its_closed_form_at_every_frame_size() {
    // F1 (FRAME1, release blocker 32). The reference is the RC's closed form from rest (`rc93`), tau = 47 ms, the
    // sine's period 1 ms. The current is (v_s - v_c) / R, so W0 on it (1 nA + 1e-3 |i|, about 1.2 nA here) asks
    // v_c to about 58 uV: the trapezoid at four steps a period erred by 0.8 mV at 1 ms frames (17 nA, 14 W0),
    // every frame ending on the same phase, and by 1.6-5.8 nA at other frame sizes.
    for norton in [false, true] {
        for t in [0.3, 0.3105, 0.4] {
            let (vc, ic) = rc93(t);
            for f in [None, Some(0.1e-3), Some(0.5e-3), Some(1e-3), Some(2e-3), Some(5e-3), Some(10e-3), Some(20e-3)] {
                let (p, cap, node) = board93(norton);
                let e = run_frames(&p, t, f);
                let what = format!("norton {norton} t {t} frame {f:?}");
                assert!((e.voltages()[node] - vc).abs() <= 100e-6 + 1e-3 * vc.abs(), "{what}: v_c {:e}, want {vc:e}", e.voltages()[node]);
                assert!((e.currents()[cap] - ic).abs() <= 1e-9 + 1e-3 * ic.abs(), "{what}: i_c {:e}, want {ic:e}", e.currents()[cap]);
            }
        }
    }
}

/// The RC's closed form from rest: (v_cap, i_cap).
fn rc93(t: f64) -> (f64, f64) {
    let (o, a, w, tau) = (2.5, 2.0, 2.0 * std::f64::consts::PI * 1000.0, 47e3 * 1e-6);
    let (k, e) = (w * tau, (-t / tau).exp());
    let vc = o * (1.0 - e) + a / (1.0 + k * k) * ((w * t).sin() - k * (w * t).cos() + k * e);
    (vc, (o + a * (w * t).sin() - vc) / 47e3)
}

fn run_frames(p: &Program, t: f64, frame: Option<f64>) -> Engine {
    let mut e = Engine::load(p).unwrap();
    match frame {
        None => e.advance(t).unwrap(),
        Some(f) => {
            let n = (t / f - 1e-9).ceil() as usize;
            for k in 1..=n {
                e.advance(if k == n { t } else { k as f64 * f }).unwrap();
            }
        }
    }
    e
}
