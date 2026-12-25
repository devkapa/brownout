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

/// Synthetic board 93's sine (2 V at 1 kHz about 2.5 V, ideal) into 100 ohm and 0.1 H in series (tau 1 ms): a
/// winding partition, which the exact step took before CAPF1. Returns the program and the resistor's device index.
fn rl_board() -> (Program, usize) {
    let devices = vec![sine(0, 1, 0, 2.0, 2.5, 1000.0, 0.0), dev(kinds::RESISTOR, 1, &[1, 2], vec![100.0], vec![]), dev(kinds::INDUCTOR, 2, &[2, 0], vec![0.1, 0.0, 0.0], vec![])];
    (Program { node_count: 3, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices, carry: Vec::new() }, 1)
}

/// The RL's charge through it from rest to `t`, the integral of its closed-form current.
fn rl_charge(t: f64) -> f64 {
    let (o, a, w, r, tau) = (2.5, 2.0, 2.0 * std::f64::consts::PI * 1000.0, 100.0, 0.1 / 100.0);
    let (k, e) = (w * tau, (-t / tau).exp());
    o / r * (t - tau * (1.0 - e)) + a / (r * (1.0 + k * k)) * ((1.0 - (w * t).cos()) / w - k * (w * t).sin() / w + k * tau * (1.0 - e))
}

#[test]
fn a_sine_driven_partitions_charge_is_its_closed_form_at_every_frame_size() {
    // CAPF2 F1. The exact step's charge was weighed by the trapezoid over its mid point and end, which is not
    // the integral of the closed form it stepped on: references are the closed forms' own integrals (the RC's
    // C v_c(t), the RL's integral of its current), held to W0 integrated over the span.
    let bound = |q: f64, t: f64| 1e-9 * t + 1e-3 * q.abs();
    for t in [0.0022, 0.0105, 0.3] {
        for f in [None, Some(0.1e-3), Some(1e-3), Some(2e-3), Some(5e-3)] {
            for norton in [false, true] {
                let (p, cap, _) = board93(norton);
                let mut e = Engine::load(&p).unwrap();
                let armed: Vec<u32> = (0..p.devices.len() as u32).collect();
                e.charge_arm(&armed).unwrap();
                let e = run_frames_on(e, t, f);
                let q = e.1;
                let want = 1e-6 * rc93(t).0;
                let what = format!("RC norton {norton} t {t} frame {f:?}");
                assert!((q[2 + cap] - want).abs() <= bound(want, t), "{what}: capacitor {:e}, want {want:e}", q[2 + cap]);
                if !norton {
                    assert!((q[3] - want).abs() <= bound(want, t), "{what}: resistor {:e}, want {want:e}", q[3]);
                }
            }
            let (p, r) = rl_board();
            let mut e = Engine::load(&p).unwrap();
            e.charge_arm(&[0, 1, 2]).unwrap();
            let (_, q) = run_frames_on(e, t, f);
            let want = rl_charge(t);
            assert!((q[2 + r] - want).abs() <= bound(want, t), "RL t {t} frame {f:?}: resistor {:e}, want {want:e}", q[2 + r]);
        }
    }
}

/// [`run_frames`] on an armed engine, summing every frame's take: the engine and `[t0, t1, charges...]`.
fn run_frames_on(mut e: Engine, t: f64, frame: Option<f64>) -> (Engine, Vec<f64>) {
    let mut sum: Vec<f64> = Vec::new();
    let mut take = |e: &mut Engine| {
        let q = e.take_charge().to_vec();
        if sum.is_empty() {
            sum = q;
        } else {
            sum[1] = q[1];
            sum.iter_mut().zip(&q).skip(2).for_each(|(s, v)| *s += v);
        }
    };
    match frame {
        None => {
            e.advance(t).unwrap();
            take(&mut e);
        }
        Some(f) => {
            let n = (t / f - 1e-9).ceil() as usize;
            for k in 1..=n {
                e.advance(if k == n { t } else { k as f64 * f }).unwrap();
                take(&mut e);
            }
        }
    }
    (e, sum)
}

/// Synthetic board 79 (test/fixtures/core/79-battery-555-monostable-button.sim.json, before its button): a 5 V 1 Ah
/// pack of 2 ohm with 22 uF across it, a 555 monostable whose 1 uF timing capacitor charges through 100 kohm, and
/// its output into 1 kohm, with the resistors' ratings. Returns the program and the 22 uF's device index.
fn board79(exact: bool) -> (Program, usize) {
    let mut ne555 = vec![0.0; 13];
    ne555[0] = 4.5;
    ne555[1] = 16.0;
    ne555[10] = 5.0;
    // Component indices as the board compiles them (a rating names its resistor's); the pack's OCV table runs
    // linearly from 0 V empty to 5 V full.
    let devices = vec![
        dev(kinds::BATTERY_PACK, 1, &[1, 0], vec![1.0, 2.0, 1.0, 0.5, 2.0, 0.05, 1.0, 1.0, 0.0], vec![2.0, 0.0, 0.0, 1.0, 5.0]),
        dev(kinds::CAPACITOR, 2, &[1, 0], vec![22e-6, 0.0, 0.0], vec![]),
        dev(kinds::NE555, 3, &[1, 0, 4, 5, 1, 2, 3, 3], ne555, vec![0.0; 7]),
        dev(kinds::CAPACITOR, 4, &[2, 0], vec![1e-8, 0.0, 0.0], vec![]),
        dev(kinds::RESISTOR, 5, &[1, 3], vec![100e3], vec![]),
        dev(kinds::CAPACITOR, 6, &[3, 0], vec![1e-6, 0.0, 0.0], vec![]),
        dev(kinds::RESISTOR, 7, &[1, 4], vec![1000.0], vec![]),
        dev(kinds::PUSH_BUTTON, 8, &[4, 0], vec![0.0], vec![]),
        dev(kinds::RESISTOR, 9, &[5, 0], vec![1000.0], vec![]),
        dev(kinds::RATING, 5, &[], vec![4.0, 0.25, 100e3], vec![]),
        dev(kinds::RATING, 7, &[], vec![6.0, 0.25, 1000.0], vec![]),
        dev(kinds::RATING, 9, &[], vec![8.0, 0.25, 1000.0], vec![]),
    ];
    let options = Options { no_solution_cache: exact, no_rail_shortcut: exact, ..Options::default() };
    (Program { node_count: 6, options, digital_slot_count: 1, channel_slot_count: 0, devices, carry: Vec::new() }, 1)
}

#[test]
fn a_draining_cells_rail_capacitor_current_and_charge_do_not_depend_on_the_frame_size() {
    // F2 (FRAME1, release blocker 32). The reference is exact mode (no solution cache, no rail shortcut) on a 10 us
    // host grid: the 22 uF's current at 0.1 s is C du/dt of the rail the timing capacitor's falling draw lifts
    // through the cell's 2 ohm (about r C_t dI/dt, 7.8 nA), and the cell's discharged charge. The whole run's last
    // rail solve came at 0.16 ms while the rail still rose from the 555's turn-on: SoC was charged with the draws
    // held where that solve read them (131 uA under), 13 uC short by 0.1 s, so the cell's EMF stood 18 nV high and
    // the 22 uF read 10.4 nA too much there (8 W0); with SoC charged right the path's EMF line still held the timing
    // capacitor's draw at its 0.16 ms value, 2.5 nV of rail and 1.4 nA (1.4 W0).
    let t = 0.1;
    let (p, cap) = board79(true);
    let mut reference = run_frames(&p, t, Some(1e-5));
    let i_ref = reference.currents()[cap];
    let q_ref = reference.device_state(0).unwrap()[4];
    for f in [None, Some(1e-3), Some(20e-3)] {
        let (p, cap) = board79(false);
        let mut e = run_frames(&p, t, f);
        let (i, q) = (e.currents()[cap], e.device_state(0).unwrap()[4]);
        assert!((i - i_ref).abs() <= 1e-9 + 1e-3 * i_ref.abs(), "frame {f:?}: the 22 uF's current {i:e}, want {i_ref:e}");
        assert!((q - q_ref).abs() <= 1e-9 * t + 1e-3 * q_ref.abs(), "frame {f:?}: discharged {q:e} C, want {q_ref:e}");
    }
}
