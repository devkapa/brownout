//! W3-G: the regime framework against a closed form (`TestClamp`).
//!
//! `5 V --1k-- a`, `1 uF` from `a` to ground and a clamp from `a` to ground
//! at `vc = 3 V` (`r_on` 10 ohm, leak `g_off`). Open, `a` charges toward
//! the leak's Thevenin `vth` with `tau1 = C rth`; at `t*` it reaches `vc`,
//! the clamp closes and `a` relaxes from `vc` to `v_inf` with `tau2`. The
//! crossing is located (the step cut there), the regime committed at the
//! step's end, journaled and carried by a snapshot.

use crate::devices::kernel::TEST_CLAMP_KIND;
use crate::engine::Engine;
use crate::partition::KERNEL_DECLINE_REGIME;
use crate::kinds;
use crate::program::{Device, Options, PinRecord, Program};
use crate::solve::stepped::REGIME_LOG;

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

const VS: f64 = 5.0;
const R: f64 = 1e3;
const C: f64 = 1e-6;
const VC: f64 = 3.0;
const R_ON: f64 = 10.0;
const G_OFF: f64 = 1e-9;
const HOST_CADENCES: [f64; 6] = [1e-5, 1e-4, 1e-3, 1.0 / 60.0, 0.1, 0.0];

fn board() -> Program {
    let devices = vec![
        Device { kind: kinds::VOLTAGE_SOURCE, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![VS], blob: vec![] },
        Device { kind: kinds::RESISTOR, component_index: 1, pins: vec![pin(1), pin(2)], params: vec![R], blob: vec![] },
        Device { kind: kinds::CAPACITOR, component_index: 2, pins: vec![pin(2), pin(0)], params: vec![C, 0.0, 0.0], blob: vec![] },
        Device { kind: TEST_CLAMP_KIND, component_index: 3, pins: vec![pin(2), pin(0)], params: vec![VC, R_ON, G_OFF], blob: vec![] },
    ];
    Program { carry: Vec::new(), node_count: 3, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
}

/// The closed form at `a`, and `t*`.
fn truth(t: f64) -> (f64, f64) {
    let g1 = 1.0 / R + G_OFF;
    let (vth, tau1) = (VS / R / g1, C / g1);
    let t_star = -tau1 * (1.0 - VC / vth).ln();
    if t <= t_star {
        return (vth * (1.0 - (-t / tau1).exp()), t_star);
    }
    let g2 = g1 + 1.0 / R_ON;
    let (v_inf, tau2) = ((VS / R + VC / R_ON) / g2, C / g2);
    (v_inf + (VC - v_inf) * (-(t - t_star) / tau2).exp(), t_star)
}

fn run(host: f64, t_end: f64, e: &mut Engine, out: &mut Vec<(f64, f64)>) {
    let mut t = e.time();
    while t < t_end {
        t = if host > 0.0 { (t + host).min(t_end) } else { e.next_event_time().min(t_end).max(t + 1e-12) };
        e.advance(t).expect("the board advances");
        out.push((t, e.voltages()[2]));
    }
}

#[test]
fn g_a_synthetic_clamp_follows_its_closed_form_at_six_cadences_and_its_crossing_is_located() {
    let t_end = 3e-3;
    let mut worst: f64 = 0.0;
    for host in HOST_CADENCES {
        REGIME_LOG.with(|l| l.borrow_mut().clear());
        crate::solve::stepped::REGIME_CUT_LOG.with(|l| l.borrow_mut().clear());
        let mut e = Engine::load(&board()).expect("the board loads");
        let mut trace = Vec::new();
        run(host, t_end, &mut e, &mut trace);
        assert!(!trace.is_empty());
        for &(t, v) in &trace {
            let (want, _) = truth(t);
            let share = (v - want).abs() / (1e-4 + 1e-3 * want.abs());
            worst = worst.max(share);
            assert!(share <= 1.0, "host {host}: at t {t:e} a is {v} V, the closed form {want} V ({share} of W0)");
        }
        let flips = REGIME_LOG.with(|l| l.borrow().clone());
        let (_, t_star) = truth(0.0);
        assert_eq!(flips.len(), 1, "host {host}: the clamp closes once, at its crossing: {flips:?}");
        let (t_flip, device, regime) = flips[0];
        assert_eq!((device, regime), (3, 1));
        assert!((t_flip - t_star).abs() <= 1e-3 * t_star, "host {host}: the clamp closed at {t_flip:e}, its crossing is {t_star:e}");
        let cuts = crate::solve::stepped::REGIME_CUT_LOG.with(|l| l.borrow().len());
        println!("host {host}: closed at {t_flip:e} (closed form {t_star:e}, {:+e} of it), {cuts} regime cuts", (t_flip - t_star) / t_star);
    }
    println!("W3-G clamp vs closed form, worst share of W0 over six cadences: {worst:e}");
}

#[test]
fn g_a_snapshot_taken_before_the_crossing_replays_it_and_one_taken_after_holds_the_closed_clamp() {
    let mut e = Engine::load(&board()).expect("the board loads");
    let mut a = Vec::new();
    run(1e-4, 5e-4, &mut e, &mut a);
    let before = e.snapshot();
    run(1e-4, 2e-3, &mut e, &mut a);
    let after = e.snapshot();
    let at_2ms = e.voltages()[2];
    run(1e-4, 3e-3, &mut e, &mut a);
    let at_3ms = e.voltages()[2];
    e.restore(&before);
    run(1e-4, 2e-3, &mut e, &mut Vec::new());
    assert_eq!(e.voltages()[2].to_bits(), at_2ms.to_bits(), "a replay from before the crossing closes the clamp again, bit for bit");
    e.restore(&after);
    run(1e-4, 3e-3, &mut e, &mut Vec::new());
    assert_eq!(e.voltages()[2].to_bits(), at_3ms.to_bits(), "a restore after the crossing holds the clamp closed");
    assert!((at_3ms - truth(3e-3).0).abs() < 1e-3, "clamped near v_inf, not charging to 5 V: {at_3ms}");
    // The clamp's published current is its closed law's: the readouts hold
    // the committed regime too. Settled, it carries the resistor's current.
    let i_clamp = e.currents()[3];
    let want = G_OFF * at_3ms + (at_3ms - VC) / R_ON;
    assert!((i_clamp - want).abs() <= 1e-9 + 1e-6 * want.abs(), "the clamp's elementI {i_clamp} A, its closed law {want} A");
    assert!((i_clamp - (VS - at_3ms) / R).abs() <= 1e-6, "KCL at a: {i_clamp} A against {} A through the resistor", (VS - at_3ms) / R);
}

#[test]
fn g_a_regime_kernel_that_would_not_step_declines() {
    // No capacitor: the clamp's partition is static, where nothing holds
    // or locates a regime yet.
    let mut p = board();
    p.devices.remove(2);
    let err = Engine::load(&p).err().expect("a static regime kernel declines");
    assert!(format!("{err:?}").contains(KERNEL_DECLINE_REGIME), "{err:?}");
    // Every pin fixed: the clamp straight across the source.
    let mut p = board();
    p.devices[3].pins = vec![pin(1), pin(0)];
    let err = Engine::load(&p).err().expect("a fixed regime kernel declines");
    assert!(format!("{err:?}").contains(KERNEL_DECLINE_REGIME), "{err:?}");
    // The stepped board loads.
    Engine::load(&board()).expect("the stepped board loads");
}

/// W3-G2 item 1: the family 13 record (`[kind, regime]`); until it was
/// carried a reload started every regime at 0.
use crate::carry::FAMILY_KERNEL_REGIME;

#[test]
fn g2_a_clamp_clamped_before_a_reload_is_clamped_after_it_by_its_regime_record() {
    let p = board();
    let mut e = Engine::load(&p).expect("the board loads");
    run(1e-4, 2e-3, &mut e, &mut Vec::new());
    let v_a = e.voltages()[2];
    assert!(v_a > VC, "clamped before the reload: a {v_a} V");
    let carry = e.carry_take().expect("a carry").to_vec();
    let recs = crate::carry::records(&carry).expect("a whole block");
    let r = recs.iter().find(|r| r.family == FAMILY_KERNEL_REGIME).expect("the clamp's regime record (family 13)");
    assert_eq!((r.device, r.version, &r.values[..]), (3, crate::carry::VERSION, &[TEST_CLAMP_KIND as f64, 1.0][..]), "the record");
    let mut warm = p.clone();
    warm.carry = carry.clone();
    REGIME_LOG.with(|l| l.borrow_mut().clear());
    let mut w = Engine::load(&warm).expect("the carried program loads");
    // Held closed from the load: the published clamp current is the closed
    // law's before any step, and no flip is needed after it.
    let v0 = w.voltages()[2];
    assert!((v0 - v_a).abs() <= 1e-4 + 1e-3 * v_a, "the carried charge: {v0} V against {v_a} V");
    let want = G_OFF * v0 + (v0 - VC) / R_ON;
    let i0 = w.currents()[3];
    assert!((i0 - want).abs() <= 1e-9 + 1e-3 * want.abs(), "clamped at the load: elementI {i0} A, the closed law {want} A");
    let t0 = w.time();
    let mut trace = Vec::new();
    run(1e-4, t0 + 1e-3, &mut w, &mut trace);
    let flips = REGIME_LOG.with(|l| l.borrow().clone());
    assert!(flips.is_empty(), "the clamp is held closed from the load, never reopened and closed again: {flips:?}");
    let v_inf = truth(1.0).0;
    for &(t, v) in &trace {
        assert!((v - v_inf).abs() <= 1e-4 + 1e-3 * v_inf, "still clamped after the reload: at {t:e} a is {v} V, clamped {v_inf} V");
    }
    // A record of another kind loads the clamp in regime 0; a regime its own
    // kind has not is malformed.
    for (values, ok) in [(vec![0xFFFF_0C43u32 as f64, 1.0], true), (vec![TEST_CLAMP_KIND as f64, 2.0], false), (vec![TEST_CLAMP_KIND as f64, 0.5], false)] {
        let mut q = p.clone();
        crate::carry::push(&mut q.carry, 3, FAMILY_KERNEL_REGIME, &values);
        assert_eq!(Engine::load(&q).is_ok(), ok, "{values:?}");
    }
}

// ---- W3-G2 items 2 and 3: the flip instant's re-solve and the ping-pong hold ----

use crate::devices::kernel::TEST_COMPARATOR_KIND;
use crate::solve::stepped::{REGIME_HOLD_LOG, REGIME_X_LOG};

fn w0(v: f64) -> f64 {
    1e-4 + 1e-3 * v.abs()
}

fn clear_logs() {
    REGIME_LOG.with(|l| l.borrow_mut().clear());
    REGIME_HOLD_LOG.with(|l| l.borrow_mut().clear());
    REGIME_X_LOG.with(|l| l.borrow_mut().clear());
    crate::solve::stepped::REGIME_CUT_LOG.with(|l| l.borrow_mut().clear());
}

/// Every published node voltage at each host time.
fn run_all(host: f64, t_end: f64, e: &mut Engine, out: &mut Vec<(f64, Vec<f64>)>) {
    let mut t = e.time();
    while t < t_end {
        t = if host > 0.0 { (t + host).min(t_end) } else { e.next_event_time().min(t_end).max(t + 1e-12) };
        e.advance(t).expect("the board advances");
        out.push((t, e.voltages().to_vec()));
    }
}

/// `5 V --1k-- a`, `1 uF` a-gnd; a comparator (in `a`, out `o`) at 3 V,
/// `r_out` 10 ohm, into a 1k load: `o` steps from 0 to `5 * 1k / 1010` V at
/// `t* = -RC ln(1 - 3/5)`.
fn comparator_board() -> Program {
    let devices = vec![
        Device { kind: kinds::VOLTAGE_SOURCE, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![VS], blob: vec![] },
        Device { kind: kinds::RESISTOR, component_index: 1, pins: vec![pin(1), pin(2)], params: vec![R], blob: vec![] },
        Device { kind: kinds::CAPACITOR, component_index: 2, pins: vec![pin(2), pin(0)], params: vec![C, 0.0, 0.0], blob: vec![] },
        Device { kind: TEST_COMPARATOR_KIND, component_index: 3, pins: vec![pin(2), pin(3), pin(0)], params: vec![3.0, VS, 10.0, 0.0], blob: vec![] },
        Device { kind: kinds::RESISTOR, component_index: 4, pins: vec![pin(3), pin(0)], params: vec![1e3], blob: vec![] },
    ];
    Program { carry: Vec::new(), node_count: 4, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
}

#[test]
fn g2_a_comparator_output_steps_at_its_crossing_not_a_step_later_at_six_cadences() {
    let tau = R * C;
    let t_star = -tau * (1.0 - 3.0 / VS).ln();
    let high = VS * 1e3 / 1010.0;
    let mut worst_edge: f64 = 0.0;
    for host in HOST_CADENCES {
        clear_logs();
        let mut e = Engine::load(&comparator_board()).expect("the board loads");
        let mut trace = Vec::new();
        run_all(host, 2e-3, &mut e, &mut trace);
        let flips = REGIME_LOG.with(|l| l.borrow().clone());
        assert_eq!(flips.len(), 1, "host {host}: the comparator flips once: {flips:?}");
        let (t_flip, device, regime) = flips[0];
        assert_eq!((device, regime), (3, 1));
        let edge = (t_flip - t_star) / t_star;
        worst_edge = worst_edge.max(edge.abs());
        assert!(edge.abs() <= 1e-3, "host {host}: the crossing at {t_flip:e}, the closed form's {t_star:e}");
        // The flip's commit holds the re-solved instant: the output is
        // already high there (before W3-G2 it was the old regime's 0 V until
        // the next step).
        let at_flip = REGIME_X_LOG.with(|l| l.borrow().iter().find(|r| r.0 == t_flip).map(|r| r.2[r.1.iter().position(|&n| n == 3).expect("o in the shape")]));
        let o = at_flip.expect("the flip's committed x");
        assert!((o - high).abs() <= w0(high), "host {host}: at the flip ({t_flip:e}) o is {o} V, high {high} V");
        for (t, v) in &trace {
            let a_want = VS * (1.0 - (-t / tau).exp());
            assert!((v[2] - a_want).abs() <= w0(a_want), "host {host}: at {t:e} a is {} V, the closed form {a_want} V", v[2]);
            let o_want = if *t >= t_flip { high } else { 0.0 };
            assert!((v[3] - o_want).abs() <= w0(o_want), "host {host}: at {t:e} o is {} V, the step at the crossing says {o_want} V", v[3]);
        }
        println!("host {host}: o steps at {t_flip:e} ({edge:+e} of t*), {} regime cuts", crate::solve::stepped::REGIME_CUT_LOG.with(|l| l.borrow().len()));
    }
    println!("W3-G2 comparator: worst edge offset {worst_edge:e} of t* over six cadences");
}

/// The ping-pong: `5 V --1k-- a`, `1 uF` a-gnd, `a --10k-- in --10k-- o`, an
/// INVERTING comparator (in `in`, out `o`) at 2 V, `r_out` 100 ohm. Open, `o`
/// is high and pulls `in` past 2 V; closed, `o` is low and `in` falls under
/// it: no pure regime is consistent while `a < 3.98 V`, so the flip loop
/// ping-pongs at the first step and the hold takes it at the duty that
/// holds `in` at 2 V (Filippov's sliding mode). Held, `a` charges as
/// `C a' = (5 - a)/1k - (a - 2)/10k`; at `a = 2 / (10.1k / 20.1k)` the closed
/// regime holds `in` past 2 V on its own and the hold releases into it.
fn pingpong_board() -> Program {
    let devices = vec![
        Device { kind: kinds::VOLTAGE_SOURCE, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![VS], blob: vec![] },
        Device { kind: kinds::RESISTOR, component_index: 1, pins: vec![pin(1), pin(2)], params: vec![R], blob: vec![] },
        Device { kind: kinds::CAPACITOR, component_index: 2, pins: vec![pin(2), pin(0)], params: vec![C, 0.0, 0.0], blob: vec![] },
        Device { kind: kinds::RESISTOR, component_index: 3, pins: vec![pin(2), pin(3)], params: vec![1e4], blob: vec![] },
        Device { kind: kinds::RESISTOR, component_index: 4, pins: vec![pin(3), pin(4)], params: vec![1e4], blob: vec![] },
        Device { kind: TEST_COMPARATOR_KIND, component_index: 5, pins: vec![pin(3), pin(4), pin(0)], params: vec![2.0, VS, 100.0, 1.0], blob: vec![] },
    ];
    Program { carry: Vec::new(), node_count: 5, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
}

#[test]
fn g2_a_regime_ping_pong_is_held_at_its_duty_stable_and_released_where_one_regime_holds() {
    let g = 1.0 / R + 1.0 / 1e4;
    let (a_inf, tau) = ((VS / R + 2.0 / 1e4) / g, C / g);
    let a_rel = 2.0 / (10_100.0 / 20_100.0);
    let t_rel = -tau * (1.0 - a_rel / a_inf).ln();
    for host in HOST_CADENCES {
        clear_logs();
        let mut e = Engine::load(&pingpong_board()).expect("the board loads");
        let mut trace = Vec::new();
        run_all(host, 3e-3, &mut e, &mut trace);
        let holds = REGIME_HOLD_LOG.with(|l| l.borrow().clone());
        let flips = REGIME_LOG.with(|l| l.borrow().clone());
        // Held at the first step, refitted while held, released once.
        let first = holds.first().expect("a hold");
        assert!(first.0 <= 1e-4 && first.2.duty > 0.0 && first.2.duty < 1.0, "host {host}: the hold taken at the start: {first:?}");
        assert_eq!(flips.len(), 1, "host {host}: one regime change, the release into the closed regime: {flips:?}");
        let (t_released, device, regime) = flips[0];
        assert_eq!((device, regime), (5, 1));
        // Not early (W3-G3 locates it: `g3_a_ping_pong_hold_follows_...`).
        assert!(t_released >= t_rel * (1.0 - 1e-3), "host {host}: released at {t_released:e}, before the closed form's {t_rel:e}");
        // The sliding mode's law from the first sample the hold holds (the
        // step before it was solved open, `in` near 2.5 V).
        let mut a_worst: f64 = 0.0;
        let (t0, a0) = trace.iter().find(|(t, _)| *t >= first.0).map(|(t, v)| (*t, v[2])).expect("a sample in the hold");
        for (t, v) in &trace {
            if *t < t_released {
                // Held: `in` on the threshold, `a` on the sliding mode's law.
                assert!((v[3] - 2.0).abs() <= w0(2.0), "host {host}: held at {t:e}, in is {} V", v[3]);
                let a_want = a_inf + (a0 - a_inf) * (-(t - t0).max(0.0) / tau).exp();
                // Recorded here; W3-G3 asserts it (the duty inside the
                // trial): `g3_a_ping_pong_hold_follows_the_sliding_law_...`.
                a_worst = a_worst.max((v[2] - a_want).abs() / w0(a_want));
            } else {
                // Released: closed, `in` past the threshold on its own, `o` low.
                assert!(v[3] > 2.0 - w0(2.0) && v[4] < 0.05, "host {host}: released at {t:e}: in {} V, o {} V", v[3], v[4]);
            }
        }
        println!("host {host}: held from {:e} (a {a0:.5} V at {t0:e}, duty {:.4}), {} refits, released at {t_released:e} (closed form {t_rel:e}), a off the sliding law {a_worst:.2} W0", first.0, first.2.duty, holds.len());
    }
    // The hold is journaled: a snapshot taken while held replays bit for bit.
    let mut e = Engine::load(&pingpong_board()).expect("the board loads");
    run(1e-4, 5e-4, &mut e, &mut Vec::new());
    let held = e.snapshot();
    run(1e-4, 2e-3, &mut e, &mut Vec::new());
    let at_2ms = e.voltages().to_vec();
    e.restore(&held);
    run(1e-4, 2e-3, &mut e, &mut Vec::new());
    assert_eq!(e.voltages().iter().map(|v| v.to_bits()).collect::<Vec<_>>(), at_2ms.iter().map(|v| v.to_bits()).collect::<Vec<_>>(), "a replay from inside the hold");
}

// ---- W3-G3: the hold's accuracy (release located, duty inside the trial,
// cross-step chatter, joint holds, the duty carried) ----

/// The ping-pong's closed forms: `(a_inf, tau)` held (in at 2 V), `a_rel`,
/// `t_rel`, and `(a_inf, tau)` released (closed: `a --20.1k-- gnd`).
fn pingpong_truth() -> ((f64, f64), f64, f64, (f64, f64)) {
    let g = 1.0 / R + 1.0 / 1e4;
    let held = ((VS / R + 2.0 / 1e4) / g, C / g);
    let a_rel = 2.0 / (10_100.0 / 20_100.0);
    let t_rel = -held.1 * (1.0 - a_rel / held.0).ln();
    let g3 = 1.0 / R + 1.0 / 20_100.0;
    (held, a_rel, t_rel, (VS / R / g3, C / g3))
}

/// A first-order law `a(t) = a_inf + (a0 - a_inf) e^(-(t - t0)/tau)`.
fn law(t: f64, t0: f64, a0: f64, (a_inf, tau): (f64, f64)) -> f64 {
    a_inf + (a0 - a_inf) * (-(t - t0) / tau).exp()
}

#[test]
fn g3_a_ping_pong_hold_follows_the_sliding_law_and_releases_at_its_closed_form_at_six_cadences() {
    let (held, a_rel, t_rel, closed) = pingpong_truth();
    // The release within W0 of `a` at its rate there, in time.
    let slope = (held.0 - a_rel) / held.1;
    let t_tol = w0(a_rel) / slope;
    let mut worst: (f64, f64) = (0.0, 0.0);
    for host in HOST_CADENCES {
        clear_logs();
        let mut e = Engine::load(&pingpong_board()).expect("the board loads");
        let mut trace = Vec::new();
        run_all(host, 3e-3, &mut e, &mut trace);
        let flips = REGIME_LOG.with(|l| l.borrow().clone());
        assert_eq!(flips.len(), 1, "host {host}: one regime change, the release: {flips:?}");
        let (t_released, device, regime) = flips[0];
        assert_eq!((device, regime), (5, 1));
        worst.0 = worst.0.max((t_released - t_rel).abs() / t_rel);
        // Item 1: the release is located, as a regime crossing is.
        assert!((t_released - t_rel).abs() <= t_tol, "host {host}: released at {t_released:e}, the closed form's {t_rel:e} (+-{t_tol:e})");
        // Item 2: `a` on the sliding law while held (from 0 V: the hold is
        // taken at the first step) and on the closed law after it.
        for (t, v) in &trace {
            let a_want = if *t < t_rel { law(*t, 0.0, 0.0, held) } else { law(*t, t_rel, a_rel, closed) };
            let off = (v[2] - a_want).abs() / w0(a_want);
            worst.1 = worst.1.max(off);
            assert!(off <= 1.0, "host {host}: at {t:e} a is {} V, the closed form {a_want} V ({off:.2} W0)", v[2]);
            if *t < t_released {
                assert!((v[3] - 2.0).abs() <= w0(2.0), "host {host}: held at {t:e}, in is {} V", v[3]);
            }
        }
        println!("host {host}: released at {t_released:e} (closed form {t_rel:e}), {} refits", REGIME_HOLD_LOG.with(|l| l.borrow().len()));
    }
    println!("W3-G3 ping-pong: release worst {:e} of t_rel, a worst {:.3} W0 over six cadences", worst.0, worst.1);
}

/// Cross-step chatter: an INVERTING comparator (in `i`, out `o`) at 2 V,
/// `r_out` 100 ohm, `o --10k-- i`, `0.1 uF` i-gnd. `i` charges toward 5 V
/// through 10.1k; at 2 V the output falls, `i` turns back at once, and no
/// flip at any instant is inconsistent (the capacitor holds `i`): it
/// alternates step after step. The hold holds `i` at 2 V (duty 0.6), `o`
/// at 2 V (no current in the 10k).
fn chatter_board() -> Program {
    let devices = vec![
        Device { kind: TEST_COMPARATOR_KIND, component_index: 0, pins: vec![pin(1), pin(2), pin(0)], params: vec![2.0, VS, 100.0, 1.0], blob: vec![] },
        Device { kind: kinds::RESISTOR, component_index: 1, pins: vec![pin(2), pin(1)], params: vec![1e4], blob: vec![] },
        Device { kind: kinds::CAPACITOR, component_index: 2, pins: vec![pin(1), pin(0)], params: vec![1e-7, 0.0, 0.0], blob: vec![] },
    ];
    Program { carry: Vec::new(), node_count: 3, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
}

#[test]
fn g3_a_cross_step_chatter_is_held_at_its_duty_within_w0_at_six_cadences() {
    let tau = 10_100.0 * 1e-7;
    let t_star = -tau * (1.0 - 2.0 / VS).ln();
    for host in HOST_CADENCES {
        clear_logs();
        let mut e = Engine::load(&chatter_board()).expect("the board loads");
        let mut trace = Vec::new();
        let mut t = 0.0;
        // Bounded: a chatter that is never held crawls at the floor step.
        while t < 1.5e-3 {
            t = if host > 0.0 { (t + host).min(1.5e-3) } else { e.next_event_time().min(1.5e-3).max(t + 1e-12) };
            e.advance(t).expect("the board advances");
            trace.push((t, e.voltages().to_vec()));
            let n = REGIME_LOG.with(|l| l.borrow().len());
            assert!(n <= 4, "host {host}: {n} flips by {t:e}: the chatter is not held");
        }
        let holds = REGIME_HOLD_LOG.with(|l| l.borrow().clone());
        let first = holds.first().unwrap_or_else(|| panic!("host {host}: no hold"));
        assert!(first.0 >= t_star * (1.0 - 1e-3) && first.0 <= t_star + 1e-4, "host {host}: held at {:e}, t* {t_star:e}", first.0);
        // The hold reaches its boundary first (the located crossing left `i`
        // a few uV past it: the duty saturated, `o` near a rail, Filippov's
        // approach), within a microsecond; from there `o` is the sliding 2 V.
        let settled = t_star + 1e-6;

        for (t, v) in &trace {
            let (i_want, o_want) = if *t < t_star {
                let i = VS * (1.0 - (-t / tau).exp());
                (i, i + (VS - i) * 1e4 / 10_100.0)
            } else {
                (2.0, 2.0)
            };
            assert!((v[1] - i_want).abs() <= w0(i_want), "host {host}: at {t:e} i is {} V, the closed form {i_want} V", v[1]);
            if *t >= settled || *t < t_star * (1.0 - 1e-3) {
                assert!((v[2] - o_want).abs() <= w0(o_want), "host {host}: at {t:e} o is {} V, the closed form {o_want} V", v[2]);
            }
        }
        println!("host {host}: {} flips, held from {:e} (t* {t_star:e}) at duty {:.4}, {} refits", REGIME_LOG.with(|l| l.borrow().len()), first.0, first.2.duty, holds.len());
    }
}

/// Two holds coupled algebraically: `5 V --1k-- a`, `1 uF` a-gnd; for each
/// of A (2 V) and B (2.2 V) an inverting comparator (`r_out` 100 ohm) with
/// `a --10k-- in --10k-- o`, and `inA --10k-- inB`. Both ping-pong from the
/// start and are held, `inA` at 2 V and `inB` at 2.2 V, while `a` charges
/// as `C a' = (5 - a)/1k - (a - 2)/10k - (a - 2.2)/10k`; A releases at
/// `a = 1.8 + 2 (10 / 10.1)` (its output low on its own), then `inA` is a
/// node of `a` and `inB` and B stays held past 2.5 ms.
fn two_comparator_board() -> Program {
    let devices = vec![
        Device { kind: kinds::VOLTAGE_SOURCE, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![VS], blob: vec![] },
        Device { kind: kinds::RESISTOR, component_index: 1, pins: vec![pin(1), pin(2)], params: vec![R], blob: vec![] },
        Device { kind: kinds::CAPACITOR, component_index: 2, pins: vec![pin(2), pin(0)], params: vec![C, 0.0, 0.0], blob: vec![] },
        Device { kind: kinds::RESISTOR, component_index: 3, pins: vec![pin(2), pin(3)], params: vec![1e4], blob: vec![] },
        Device { kind: kinds::RESISTOR, component_index: 4, pins: vec![pin(3), pin(4)], params: vec![1e4], blob: vec![] },
        Device { kind: TEST_COMPARATOR_KIND, component_index: 5, pins: vec![pin(3), pin(4), pin(0)], params: vec![2.0, VS, 100.0, 1.0], blob: vec![] },
        Device { kind: kinds::RESISTOR, component_index: 6, pins: vec![pin(2), pin(5)], params: vec![1e4], blob: vec![] },
        Device { kind: kinds::RESISTOR, component_index: 7, pins: vec![pin(5), pin(6)], params: vec![1e4], blob: vec![] },
        Device { kind: TEST_COMPARATOR_KIND, component_index: 8, pins: vec![pin(5), pin(6), pin(0)], params: vec![2.2, VS, 100.0, 1.0], blob: vec![] },
        Device { kind: kinds::RESISTOR, component_index: 9, pins: vec![pin(3), pin(5)], params: vec![1e4], blob: vec![] },
    ];
    Program { carry: Vec::new(), node_count: 7, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
}

#[test]
fn g3_a_two_coupled_holds_are_fitted_jointly_and_the_first_release_is_located_at_six_cadences() {
    let g = 1.0 / R + 2.0 / 1e4;
    let held = ((VS / R + 4.2 / 1e4) / g, C / g);
    let a_rel = 1.8 + 2.0 * 1e4 / 10_100.0;
    let t_rel = -held.1 * (1.0 - a_rel / held.0).ln();
    // Released A: inA = p a + q (a, inB at 2.2 V, and 10.1k to ground).
    let den = 2.0 / 1e4 + 1.0 / 10_100.0;
    let (p, q) = (1e-4 / den, 2.2e-4 / den);
    let g2 = 1.0 / R + (1.0 - p) / 1e4 + 1.0 / 1e4;
    let after = ((VS / R + q / 1e4 + 2.2 / 1e4) / g2, C / g2);
    let t_tol = w0(a_rel) / ((held.0 - a_rel) / held.1);
    for host in HOST_CADENCES {
        clear_logs();
        let mut e = Engine::load(&two_comparator_board()).expect("the board loads");
        let mut trace = Vec::new();
        run_all(host, 2.5e-3, &mut e, &mut trace);
        let flips = REGIME_LOG.with(|l| l.borrow().clone());
        assert_eq!(flips.iter().map(|f| (f.1, f.2)).collect::<Vec<_>>(), vec![(5, 1)], "host {host}: one change, A's release: {flips:?}");
        let t_released = flips[0].0;
        // Held jointly: each input on its threshold while both are held.
        for (t, v) in trace.iter().filter(|(t, _)| *t < t_released.min(t_rel)) {
            assert!((v[3] - 2.0).abs() <= w0(2.0) && (v[5] - 2.2).abs() <= w0(2.2), "host {host}: both held at {t:e}: inA {} V (2 V), inB {} V (2.2 V)", v[3], v[5]);
        }
        assert!((t_released - t_rel).abs() <= t_tol, "host {host}: A released at {t_released:e}, the closed form's {t_rel:e} (+-{t_tol:e})");
        let mut worst: f64 = 0.0;
        for (t, v) in &trace {
            let a_want = if *t < t_rel { law(*t, 0.0, 0.0, held) } else { law(*t, t_rel, a_rel, after) };
            let off = (v[2] - a_want).abs() / w0(a_want);
            worst = worst.max(off);
            assert!(off <= 1.0, "host {host}: at {t:e} a is {} V, the closed form {a_want} V ({off:.2} W0)", v[2]);
            assert!((v[5] - 2.2).abs() <= w0(2.2), "host {host}: at {t:e} inB is {} V, held at 2.2 V", v[5]);
            let ina = if *t < t_released { 2.0 } else { p * v[2] + q };
            assert!((v[3] - ina).abs() <= w0(ina), "host {host}: at {t:e} inA is {} V, want {ina} V", v[3]);
        }
        println!("host {host}: A released at {t_released:e} (closed form {t_rel:e}), a worst {worst:.3} W0");
    }
}

#[test]
fn g3_a_hold_taken_before_a_reload_is_held_after_it_at_its_duty() {
    let p = pingpong_board();
    let (held, ..) = pingpong_truth();
    let mut e = Engine::load(&p).expect("the board loads");
    run(1e-4, 5e-4, &mut e, &mut Vec::new());
    let carry = e.carry_take().expect("a carry").to_vec();
    let recs = crate::carry::records(&carry).expect("a whole block");
    let r = recs.iter().find(|r| r.family == FAMILY_KERNEL_REGIME).expect("the comparator's record (family 13)");
    assert_eq!(r.device, 5);
    assert!(r.values.len() == 4 && r.values[..3] == [TEST_COMPARATOR_KIND as f64, 0.0, 1.0] && r.values[3] > 0.0 && r.values[3] < 1.0, "[kind, regime, to, duty]: {:?}", r.values);
    let mut warm = p.clone();
    warm.carry = carry.clone();
    clear_logs();
    let mut w = Engine::load(&warm).expect("the carried program loads");
    // Held from the load: `in` at 2 V before any step, `a` on the sliding
    // law after it, no flip.
    let v = w.voltages().to_vec();
    assert!((v[3] - 2.0).abs() <= w0(2.0), "held at the load: in {} V", v[3]);
    let (t0, a0) = (w.time(), v[2]);
    let mut trace = Vec::new();
    run_all(1e-4, t0 + 5e-4, &mut w, &mut trace);
    assert!(REGIME_LOG.with(|l| l.borrow().is_empty()), "no flip after the reload");
    for (t, v) in &trace {
        let a_want = law(*t, t0, a0, held);
        assert!((v[2] - a_want).abs() <= w0(a_want), "after the reload at {t:e}: a {} V, the sliding law {a_want} V", v[2]);
        assert!((v[3] - 2.0).abs() <= w0(2.0), "after the reload at {t:e}: in {} V", v[3]);
    }
    // A duty outside (0, 1) or a `to` past the kind's regimes is malformed.
    for (values, ok) in [(vec![TEST_COMPARATOR_KIND as f64, 0.0, 1.0, 0.5], true), (vec![TEST_COMPARATOR_KIND as f64, 0.0, 1.0, 1.5], false), (vec![TEST_COMPARATOR_KIND as f64, 0.0, 2.0, 0.5], false)] {
        let mut q = p.clone();
        crate::carry::push(&mut q.carry, 5, FAMILY_KERNEL_REGIME, &values);
        assert_eq!(Engine::load(&q).is_ok(), ok, "{values:?}");
    }
}

