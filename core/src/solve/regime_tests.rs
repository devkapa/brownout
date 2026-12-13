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
