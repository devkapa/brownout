//! W3-H H1: hub rails in separate sections (D-K 2.2 (b)). Each expected value
//! is the same section loaded alone, as a one-hub program, which the gates
//! already hold within W0 of classic (R172); a two-section board is two
//! independent circuits, so it must agree with its halves.

use crate::engine::Engine;
use crate::error::ERR_UNSUPPORTED_TOPOLOGY;
use crate::kinds::{self, battery_param};
use crate::program::{Device, Options, PinRecord, Program};

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

fn resistor(ci: usize, a: usize, b: usize, r: f64) -> Device {
    Device { kind: kinds::RESISTOR, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![r], blob: vec![] }
}

fn capacitor(ci: usize, a: usize, b: usize, c: f64) -> Device {
    Device { kind: kinds::CAPACITOR, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![c, 0.0, 0.0], blob: vec![] }
}

fn led(ci: usize, anode: usize, cathode: usize) -> Device {
    Device { kind: kinds::LED, component_index: ci, pins: vec![pin(anode), pin(cathode)], params: vec![2.0, 2.0, 0.02, 0.0, 0.0, 0.0], blob: vec![] }
}

fn anchor(ci: usize, node: usize) -> Device {
    Device { kind: kinds::SECTION_ANCHOR, component_index: ci, pins: vec![pin(node)], params: vec![], blob: vec![] }
}

fn psu(ci: usize, pos: usize, neg: usize, v: f64, i_limit: f64) -> Device {
    Device { kind: kinds::BENCH_PSU, component_index: ci, pins: vec![pin(pos), pin(neg)], params: vec![v, i_limit], blob: vec![] }
}

/// A battery with the generic shape (depletion 0.5, knee 0.05), the table
/// `[(0, 0), (1, e)]`, so its OCV moves as it drains.
fn battery(ci: usize, pos: usize, neg: usize, e: f64, r: f64, capacity_ah: f64) -> Device {
    let mut params = vec![0.0; battery_param::COUNT];
    params[battery_param::OCV_SCALE] = 1.0;
    params[battery_param::R_BASE] = r;
    params[battery_param::TEMP_FACTOR] = 1.0;
    params[battery_param::DEP_A] = 0.5;
    params[battery_param::DEP_P] = 2.0;
    params[battery_param::DEP_K] = 0.05;
    params[battery_param::CAPACITY_AH] = capacity_ah;
    params[battery_param::SOC0] = 1.0;
    Device { kind: kinds::BATTERY_PACK, component_index: ci, pins: vec![pin(pos), pin(neg)], params, blob: vec![2.0, 0.0, 0.0, 1.0, e] }
}

fn program(node_count: usize, devices: Vec<Device>) -> Program {
    Program { carry: Vec::new(), node_count, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
}

/// Section A on node 0: a 9 V cell into an RC and an LED branch.
fn section_a(base: usize, ci: usize, ret: usize) -> Vec<Device> {
    let (rail, mid, led_a) = (base, base + 1, base + 2);
    vec![
        battery(ci, rail, ret, 9.0, 0.5, 1e-4),
        resistor(ci + 1, rail, mid, 1e3),
        capacitor(ci + 2, mid, ret, 10e-6),
        resistor(ci + 3, rail, led_a, 330.0),
        led(ci + 4, led_a, ret),
    ]
}

/// Section B: a 5 V cell with a heavier load and a slower RC.
fn section_b(base: usize, ci: usize, ret: usize) -> Vec<Device> {
    let (rail, mid) = (base, base + 1);
    vec![battery(ci, rail, ret, 5.0, 0.2, 5e-5), resistor(ci + 1, rail, mid, 470.0), capacitor(ci + 2, mid, ret, 22e-6), resistor(ci + 3, rail, ret, 100.0)]
}

/// The two-section board: A on nodes 1-3 returning to node 0; B on nodes
/// 5-6 returning to an anchor at node 4 (its own section, as the compiler
/// writes a section with no ground).
fn two_sections() -> Program {
    let mut d = section_a(1, 0, 0);
    d.push(anchor(5, 4));
    d.extend(section_b(5, 6, 4));
    program(7, d)
}

const CADENCES: [f64; 6] = [1e-3, 2.5e-4, 1e-4, 3e-5, 1e-5, 7e-6];
const T_END: f64 = 6e-3;

fn agree(got: f64, want: f64, what: &str) {
    // Far inside W0: the halves are the same arithmetic.
    assert!((got - want).abs() <= 1e-9 + 1e-9 * want.abs(), "{what}: {got} vs {want}");
}

#[test]
fn two_batteries_in_separate_sections_load_instead_of_declining() {
    let e = Engine::load(&two_sections());
    assert!(e.is_ok(), "{:?}", e.err());
}

#[test]
fn two_bench_supplies_in_separate_sections_load_instead_of_declining() {
    let mut d = vec![psu(0, 1, 0, 5.0, 0.01), resistor(1, 1, 2, 100.0), capacitor(2, 2, 0, 100e-6)];
    d.extend([anchor(3, 3), psu(4, 4, 3, 12.0, 0.02), resistor(5, 4, 5, 220.0), capacitor(6, 5, 3, 47e-6)]);
    assert!(Engine::load(&program(6, d)).is_ok());
}

/// W3-H3 stage 1b: two cells on one net through a resistor, every partition
/// static, load as joint rails (they declined "W3-H H2" before) and sit at
/// the nodal answer: `u1 = 9 - 0.5 i1`, `u2 = 5 - 0.2 i2`, `i1 = (u1 - u2) /
/// 10`, `i2 = u2 / 100 - i1`.
#[test]
fn two_hubs_in_one_static_component_load_as_joint_rails() {
    let d = vec![battery(0, 1, 0, 9.0, 0.5, 1e-3), resistor(1, 1, 2, 10.0), battery(2, 2, 0, 5.0, 0.2, 1e-3), resistor(3, 2, 0, 100.0)];
    let e = Engine::load(&program(3, d)).expect("loads as joint rails");
    // [1 + 0.05, -0.05; -0.02, 1 + 0.002 + 0.02] [u1; u2] = [9; 5].
    let (a, b, c, dd) = (1.05, -0.05, -0.02, 1.022);
    let det = a * dd - b * c;
    let (u1, u2) = ((9.0 * dd - b * 5.0) / det, (a * 5.0 - c * 9.0) / det);
    let v = e.voltages();
    assert!((v[1] - u1).abs() < 1e-9 && (v[2] - u2).abs() < 1e-9, "{v:?} vs {u1} {u2}");
    let i = e.currents();
    agree(i[1], (u1 - u2) / 10.0, "the tie resistor");
    agree(i[0].abs(), ((9.0 - u1) / 0.5).abs(), "cell 1's current");
}

/// The joint rails follow the cells' charge with no host step to wake them:
/// one advance of 0.2 s runs on the joint section's own rail events. Cell 1
/// (1 mAh) sources about 0.38 A, so it gives up about 2 % of its charge and
/// its rail falls; the tie still carries `(u1 - u2) / 10`.
#[test]
fn joint_rails_follow_draining_cells_on_their_own_rail_events() {
    let d = vec![battery(0, 1, 0, 9.0, 0.5, 1e-3), resistor(1, 1, 2, 10.0), battery(2, 2, 0, 5.0, 0.2, 1e-3), resistor(3, 2, 0, 100.0)];
    let mut e = Engine::load(&program(3, d)).expect("loads as joint rails");
    let u0 = e.voltages()[1];
    e.advance(0.2).unwrap();
    let v = e.voltages().to_vec();
    assert!(v[1] < u0 - 1e-3, "the rail fell: {u0} -> {}", v[1]);
    agree(e.currents()[1], (v[1] - v[2]) / 10.0, "the tie resistor");
}

/// W3-H3 stage 1b: a joint component needing a closed-form partition (a
/// capacitor on the tie) declines, naming stage 2.
#[test]
fn two_hubs_beside_a_capacitor_decline_naming_stage_2() {
    let d = vec![battery(0, 1, 0, 9.0, 0.5, 1e-3), resistor(1, 1, 3, 10.0), battery(2, 2, 0, 5.0, 0.2, 1e-3), resistor(3, 3, 2, 10.0), capacitor(4, 3, 0, 1e-6)];
    let e = Engine::load(&program(4, d)).err().expect("declines");
    assert_eq!(e.code, ERR_UNSUPPORTED_TOPOLOGY);
    assert!(e.message.contains("W3-H stage 2"), "{}", e.message);
}

/// Two supplies on one rail node still decline (no joint solve splits one
/// rail between two sources).
#[test]
fn two_hubs_on_one_rail_node_still_decline() {
    let d = vec![psu(0, 1, 0, 5.0, 0.01), psu(1, 1, 0, 5.0, 0.02), resistor(2, 1, 0, 100.0)];
    let e = Engine::load(&program(2, d)).err().expect("declines");
    assert_eq!(e.code, ERR_UNSUPPORTED_TOPOLOGY);
    assert!(e.message.contains("more than one hub rail") && e.message.contains("W3-H stage 2"), "{}", e.message);
}

/// Every node and device of the two-section board against each half loaded
/// alone, at six host cadences: each section is solved by its own one-hub
/// solver, so the halves' values come back.
#[test]
fn each_section_agrees_with_itself_loaded_alone_at_six_cadences() {
    for h in CADENCES {
        let mut both = Engine::load(&two_sections()).unwrap();
        let mut a = Engine::load(&program(4, section_a(1, 0, 0))).unwrap();
        // B alone returns to node 0: nodes 4, 5, 6 become 0, 1, 2.
        let mut b = Engine::load(&program(3, section_b(1, 0, 0))).unwrap();
        let steps = (T_END / h).round() as usize;
        for k in 1..=steps {
            let t = k as f64 * h;
            both.advance(t).unwrap();
            a.advance(t).unwrap();
            b.advance(t).unwrap();
        }
        let (v, i) = (both.voltages(), both.currents());
        for n in 1..4 {
            agree(v[n], a.voltages()[n], &format!("h {h}: section A node {n}"));
        }
        for n in 5..7 {
            agree(v[n], b.voltages()[n - 4], &format!("h {h}: section B node {n}"));
        }
        assert_eq!(v[4], 0.0, "the anchor node");
        for d in 0..5 {
            agree(i[d], a.currents()[d], &format!("h {h}: section A device {d}"));
        }
        for d in 6..10 {
            agree(i[d], b.currents()[d - 6], &format!("h {h}: section B device {d}"));
        }
        // The halves moved: the cells drained and the RCs charged.
        assert!(v[2] > 1.0 && v[6] > 1.0, "h {h}: {v:?}");
    }
}

/// Two current-limited bench supplies, each charging an RC through CC into
/// CV, against each loaded alone at six cadences (the CC exit is a rail event
/// of its own section, so this runs the tagged rail versions).
#[test]
fn two_bench_supplies_through_cc_exit_agree_with_each_alone_at_six_cadences() {
    let a = |base: usize, ret: usize| vec![psu(0, base, ret, 5.0, 0.01), resistor(1, base, base + 1, 100.0), capacitor(2, base + 1, ret, 100e-6)];
    let b = |base: usize, ret: usize, ci: usize| vec![psu(ci, base, ret, 12.0, 0.02), resistor(ci + 1, base, base + 1, 220.0), capacitor(ci + 2, base + 1, ret, 47e-6)];
    for h in CADENCES {
        let mut d = a(1, 0);
        d.push(anchor(3, 3));
        d.extend(b(4, 3, 4));
        let mut both = Engine::load(&program(6, d)).unwrap();
        let mut ea = Engine::load(&program(3, a(1, 0))).unwrap();
        let mut eb = Engine::load(&program(3, b(1, 0, 0))).unwrap();
        let steps = (60e-3 / h).round() as usize;
        for k in 1..=steps {
            let t = k as f64 * h;
            both.advance(t).unwrap();
            ea.advance(t).unwrap();
            eb.advance(t).unwrap();
        }
        let v = both.voltages();
        for n in 1..3 {
            agree(v[n], ea.voltages()[n], &format!("h {h}: supply A node {n}"));
            agree(v[n + 3], eb.voltages()[n], &format!("h {h}: supply B node {}", n + 3));
        }
        for d in 0..3 {
            agree(both.currents()[d], ea.currents()[d], &format!("h {h}: supply A device {d}"));
            agree(both.currents()[d + 4], eb.currents()[d], &format!("h {h}: supply B device {}", d + 4));
        }
        // Both left CC: 5 V and 12 V on their capacitors within a few RC.
        assert!(v[2] > 4.0 && v[5] - v[3] > 9.0, "h {h}: {v:?}");
    }
}

// ---- W3-H2: the H1 composite gaps ------------------------------------------

/// Contract stat 3 counts every fixed node once: node 0 and B's anchor
/// (node 4). The rails (1, 5) are hub rails, the rest free.
#[test]
fn the_fixed_node_stat_counts_node_0_once_on_a_two_section_board() {
    let e = Engine::load(&two_sections()).unwrap();
    assert_eq!(e.stat(crate::engine::STAT_FIXED_NODES), 2.0);
}

/// W2c's carry on a two-section board loads (it declined -3 in H1) and the
/// carried run continues where the first left off: each node within W0 of an
/// engine that never stopped.
#[test]
fn a_carry_on_a_two_section_board_loads_and_continues_the_run() {
    let mut run = Engine::load(&two_sections()).unwrap();
    run.advance(3e-3).unwrap();
    let carry = run.carry_take().unwrap().to_vec();
    assert!(!carry.is_empty());
    let mut p = two_sections();
    p.carry = carry;
    let mut resumed = Engine::load(&p).expect("a carried two-section board loads");
    let (t0, t1) = (resumed.time(), 6e-3);
    for (n, (&got, &want)) in resumed.voltages().iter().zip(run.voltages()).enumerate() {
        assert!((got - want).abs() <= 1e-4 + 1e-3 * want.abs(), "at the carry, node {n}: {got} vs {want}");
    }
    run.advance(t1).unwrap();
    resumed.advance(t0 + (t1 - 3e-3)).unwrap();
    for (n, (&got, &want)) in resumed.voltages().iter().zip(run.voltages()).enumerate() {
        assert!((got - want).abs() <= 1e-4 + 1e-3 * want.abs(), "3 ms on, node {n}: {got} vs {want}");
    }
    // Both cells' SoC came across: neither section restarted full.
    assert!(resumed.voltages()[1] < 9.0 && resumed.voltages()[5] - resumed.voltages()[4] < 5.0);
}

/// A charge armed on devices of both sections: each device's charge, its
/// final time and its flag, in the armed order, against each half alone.
#[test]
fn a_charge_spanning_sections_is_served_by_each_devices_own_section() {
    let mut both = Engine::load(&two_sections()).unwrap();
    let mut a = Engine::load(&program(4, section_a(1, 0, 0))).unwrap();
    let mut b = Engine::load(&program(3, section_b(1, 0, 0))).unwrap();
    // B's load resistor (device 9, B-alone 3), A's LED (4, with its channel),
    // A's RC resistor (1).
    both.charge_arm(&[9, 4, 1]).unwrap();
    a.charge_arm(&[4, 1]).unwrap();
    b.charge_arm(&[3]).unwrap();
    for e in [&mut both, &mut a, &mut b] {
        e.advance(2e-3).unwrap();
    }
    let (qa, qb) = (a.take_charge().to_vec(), b.take_charge().to_vec());
    let q = both.take_charge().to_vec();
    // a: [t0, t1, q4, ch.., q1, fin4, fin1, f4, f1]; b: [t0, t1, q3, fin3, f3].
    let wa = qa.len() - 2 - 4;
    let mut want = vec![qa[0], qa[1], qb[2]];
    want.extend_from_slice(&qa[2..2 + wa]);
    want.extend([qb[3], qa[2 + wa], qa[3 + wa], qb[4], qa[4 + wa], qa[5 + wa]]);
    assert_eq!(q.len(), want.len(), "{q:?} vs {want:?}");
    for (k, (&got, &w)) in q.iter().zip(&want).enumerate() {
        agree(got, w, &format!("charge word {k}"));
    }
    assert!(q[2].abs() > 0.0 && q[3].abs() > 0.0);
}

/// Two identical sections whose shunts overload at the same instant: the
/// records come back in device order (device 2 is section 1's, device 3
/// section 0's), as one solver latches them, not section by section.
#[test]
fn records_from_two_sections_come_back_in_device_order() {
    // Each shunt's 0.25 W rating rides with its resistor's section (a
    // pinless record joined section 0 in H1, so B's shunt had none).
    let rating = |device: usize| Device { kind: kinds::RATING, component_index: device, pins: vec![], params: vec![device as f64, 0.25, 10.0], blob: vec![] };
    let d = vec![battery(0, 1, 0, 9.0, 0.5, 1e-3), battery(1, 3, 2, 9.0, 0.5, 1e-3), resistor(2, 3, 2, 10.0), resistor(3, 1, 0, 10.0), anchor(4, 2), rating(2), rating(3)];
    let mut e = Engine::load(&program(4, d)).unwrap();
    e.advance(2.0).unwrap();
    for channel in [0, 3] {
        let r = e.records(channel).unwrap().to_vec();
        let devices: Vec<f64> = r.chunks(7).map(|c| c[0]).collect();
        assert_eq!(devices, vec![2.0, 3.0], "channel {channel}: {r:?}");
    }
}

/// W3-H3 stage 1b: a 12 V supply limited to 10 mA beside a 9 V cell on one
/// tee: in CV it would source about 42 mA, so it settles in CC, its current
/// at the limit; at a 50 mA limit it stays in CV at 12 V.
#[test]
fn a_cell_and_a_limited_supply_on_one_tee_settle_in_cc_and_out() {
    let tee = |limit: f64| {
        vec![
            psu(0, 1, 0, 12.0, limit),
            battery(1, 2, 0, 9.0, 0.3, 1.0),
            resistor(2, 1, 3, 100.0),
            resistor(3, 2, 3, 10.0),
            resistor(4, 3, 0, 330.0),
            resistor(5, 1, 0, 1000.0),
            resistor(6, 2, 0, 2200.0),
        ]
    };
    let cc = Engine::load(&program(4, tee(0.01))).expect("loads in CC");
    let v = cc.voltages();
    let i_psu = v[1] / 1000.0 + (v[1] - v[3]) / 100.0;
    agree(i_psu, 0.01, "the supply at its limit");
    assert!(v[1] < 12.0, "{v:?}");
    let cv = Engine::load(&program(4, tee(0.05))).expect("loads in CV");
    let v = cv.voltages();
    agree(v[1], 12.0, "the supply at its setpoint");
}

/// The two-cell tee of the joint tests, with 1 mAh cells that drain visibly.
fn joint_tee() -> Program {
    program(3, vec![battery(0, 1, 0, 9.0, 0.5, 1e-3), resistor(1, 1, 2, 10.0), battery(2, 2, 0, 5.0, 0.2, 1e-3), resistor(3, 2, 0, 100.0)])
}

/// W3-H4: a joint cell reports its state (classic's `getBatteryState`, the
/// README's battery layout `[soc, OCV, R, remaining C, discharged,
/// rejected]`): full at load, and after 0.2 s of about 0.38 A out of 3.6 C
/// a lower charge whose OCV and R put its rail where the solve has it,
/// `u1 = OCV - R i1`, within the `RAIL_DRIFT_V` the rail is held between its
/// events. Reading it changes nothing.
#[test]
fn a_joint_cell_reports_its_state_of_charge() {
    let mut e = Engine::load(&joint_tee()).expect("loads as joint rails");
    assert_eq!(e.device_state(0).expect("a joint cell has state"), &[1.0, 9.0, 0.5, 3.6, 0.0, 0.0]);
    e.advance(0.2).unwrap();
    let s = e.device_state(0).expect("a joint cell has state").to_vec();
    assert!(s[0] < 0.99 && s[0] > 0.9, "{s:?}");
    agree(s[1], 9.0 * s[0], "OCV on the linear table");
    agree(s[3], 3.6 * s[0], "remaining charge");
    agree(s[4], 3.6 * (1.0 - s[0]), "discharged");
    let v = e.voltages().to_vec();
    let i1 = (v[1] - v[2]) / 10.0;
    let i_cell = -e.currents()[0];
    agree(i_cell.abs(), i1.abs(), "the cell's current is the tie's");
    let drop = s[1] - s[2] * i1;
    assert!((v[1] - drop).abs() <= crate::rails::RAIL_DRIFT_V, "the rail is the cell's OCV less its drop: {} vs {drop}", v[1]);
    assert_eq!(e.device_state(0).unwrap().to_vec(), s, "polling twice reads the same");
    // Cell 2 is driven backwards through the tie: it rejects the recharge
    // (about 0.32 A for 0.2 s) and stays full.
    let s2 = e.device_state(2).expect("the other joint cell has state").to_vec();
    assert!(s2.len() == 6 && s2[0] == 1.0 && s2[5] > 0.05, "{s2:?}");
}

/// W3-H4: a joint cell's charge is carried: the take holds a battery record
/// for each joint cell, and a reload from it at the run's time (as a host
/// reloads, `startTimeS`) starts at the run's charge (not full), agrees at
/// the carry, and continues the run.
#[test]
fn a_joint_cells_charge_is_carried() {
    let mut run = Engine::load(&joint_tee()).expect("loads as joint rails");
    run.advance(0.1).unwrap();
    let carry = run.carry_take().unwrap().to_vec();
    let cells: Vec<usize> = crate::carry::records(&carry).unwrap().iter().filter(|r| r.family == crate::carry::FAMILY_BATTERY).map(|r| r.device).collect();
    assert_eq!(cells, vec![0, 2], "a battery record per joint cell");
    let (s0, s2) = (run.device_state(0).unwrap().to_vec(), run.device_state(2).unwrap().to_vec());
    let mut p = joint_tee();
    p.carry = carry;
    p.options.start_time = run.time();
    let mut resumed = Engine::load(&p).expect("a carried joint board loads");
    let (r0, r2) = (resumed.device_state(0).unwrap().to_vec(), resumed.device_state(2).unwrap().to_vec());
    for (n, (got, want)) in r0.iter().zip(&s0).chain(r2.iter().zip(&s2)).enumerate() {
        assert!((got - want).abs() <= 1e-12 * (1.0 + want.abs()), "state word {n}: {got} vs {want}");
    }
    for (n, (&got, &want)) in resumed.voltages().iter().zip(run.voltages()).enumerate() {
        assert!((got - want).abs() <= 1e-4 + 1e-3 * want.abs(), "at the carry, node {n}: {got} vs {want}");
    }
    assert_eq!(resumed.time(), run.time());
    run.advance(0.2).unwrap();
    resumed.advance(0.2).unwrap();
    for (n, (&got, &want)) in resumed.voltages().iter().zip(run.voltages()).enumerate() {
        assert!((got - want).abs() <= 1e-4 + 1e-3 * want.abs(), "0.1 s on, node {n}: {got} vs {want}");
    }
    let (a, b) = (resumed.device_state(0).unwrap()[0], run.device_state(0).unwrap()[0]);
    assert!((a - b).abs() <= 1e-6, "soc 0.1 s on: {a} vs {b}");
}
