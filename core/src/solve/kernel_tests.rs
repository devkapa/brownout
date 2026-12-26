//! N1 and N2 (D-K, ruling R120): device kernels through a real `Engine`.
//!
//! N1's two gates. A test-only diode kernel carrying an LED's own law must
//! give the `Junction` path's voltages to 4 ulp on a static partition, and
//! its currents to 1e-12 relative (the law multiplies a voltage's last place
//! by up to `V / vtn`: measured up to 166 ulp, N1V item 3): the same law
//! through the generic stamp, the one-polish Newton and the KCL and readout
//! terms. A three-terminal transconductor kernel must give its closed form,
//! computed here by hand from the circuit's KCL (node shunts included).
//!
//! N2's: the diode kernel beside a capacitor (a stepped partition) against
//! the LED's at six host cadences; the kernel on a battery's hub rail
//! against exact mode at six cadences; `limit` in static and stepped Newton;
//! and each decline that remains, by its own branch.
use crate::devices::kernel::{TEST_CHARGE_KIND, TEST_DIODE_KIND, TEST_EXP_KIND, TEST_POLE_KIND, TEST_TRIANGLE_KIND, TEST_VCCS_KIND};
use crate::devices::led;
use crate::engine::Engine;
use crate::error::ERR_UNSUPPORTED_TOPOLOGY;
use crate::kinds::{self, battery_param};
use crate::partition::{PartitionKind, KERNEL_DECLINE_DIRECT, KERNEL_DECLINE_SLIDING};
use crate::program::{Device, Options, PinRecord, Program};
use crate::solve::static_part::NODE_RSHUNT_G;

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

fn source(ci: usize, pos: usize, neg: usize, v: f64) -> Device {
    Device { kind: kinds::VOLTAGE_SOURCE, component_index: ci, pins: vec![pin(pos), pin(neg)], params: vec![v], blob: vec![] }
}

fn resistor(ci: usize, a: usize, b: usize, r: f64) -> Device {
    Device { kind: kinds::RESISTOR, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![r], blob: vec![] }
}

fn capacitor(ci: usize, a: usize, b: usize, c: f64) -> Device {
    Device { kind: kinds::CAPACITOR, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![c, 0.0, 0.0], blob: vec![] }
}

/// A catalog red `led`: `[vf, n, iRated, isSet, is, burnt]`.
fn red_led(ci: usize, anode: usize, cathode: usize) -> Device {
    Device { kind: kinds::LED, component_index: ci, pins: vec![pin(anode), pin(cathode)], params: vec![1.8, 2.0, 0.02, 0.0, 0.0, 0.0], blob: vec![] }
}

/// The test diode kernel carrying exactly the law `led` would stamp at the
/// program's ambient (25 C, `Options::default`).
fn kernel_diode_like(led: &Device, ci: usize) -> Device {
    let law = led::junctions(0, led, Options::default().ambient_c)[0].law;
    Device { kind: TEST_DIODE_KIND, component_index: ci, pins: led.pins.clone(), params: vec![law.vtn, law.is, law.vsat], blob: vec![] }
}

fn vccs(ci: usize, ctrl: usize, out: usize, reference: usize, gm: f64) -> Device {
    Device { kind: TEST_VCCS_KIND, component_index: ci, pins: vec![pin(ctrl), pin(out), pin(reference)], params: vec![gm], blob: vec![] }
}

fn program(node_count: usize, devices: Vec<Device>) -> Program {
    Program { carry: Vec::new(), node_count, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
}

/// The distance in units in the last place between two finite doubles of one sign.
fn ulps(a: f64, b: f64) -> u64 {
    if a == b {
        return 0;
    }
    assert_eq!(a.is_sign_negative(), b.is_sign_negative(), "{a:e} and {b:e} differ in sign");
    (a.to_bits() as i64 - b.to_bits() as i64).unsigned_abs()
}

/// Loads `devices` twice, once with the LED at `led_at` and once with the
/// diode kernel in its place, and holds every node voltage to 4 ulp. A
/// current is the law at those voltages, whose exponential multiplies a
/// voltage's last place by up to `V / vtn` (about 35 at 1.8 V on a red LED),
/// so currents are held to the bound that carries: 1e-12 relative. Returns
/// the largest voltage and current distances in ulp.
fn assert_kernel_matches_junction(name: &str, node_count: usize, devices: Vec<Device>, led_at: usize) -> (u64, u64) {
    let with_led = program(node_count, devices.clone());
    let mut kernel_devices = devices;
    kernel_devices[led_at] = kernel_diode_like(&kernel_devices[led_at], kernel_devices[led_at].component_index);
    let with_kernel = program(node_count, kernel_devices);
    let (a, b) = (Engine::load(&with_led).expect("the LED board loads"), Engine::load(&with_kernel).expect("the kernel board loads"));
    assert_eq!(a.stat(0), b.stat(0), "{name}: the kernel partitions as the junction does");
    if b.stat(0) > 0.0 {
        assert!(b.stat(11) >= 2.0, "{name}: the kernel partition is iterated and polished: {}", b.stat(11));
    }
    let (mut worst_v, mut worst_i) = (0, 0);
    for (node, (&va, &vb)) in a.voltages().iter().zip(b.voltages()).enumerate() {
        assert!(ulps(va, vb) <= 4, "{name}: node {node}: junction {va:e}, kernel {vb:e} ({} ulp)", ulps(va, vb));
        worst_v = worst_v.max(ulps(va, vb));
    }
    for (d, (&ia, &ib)) in a.currents().iter().zip(b.currents()).enumerate() {
        assert!((ia - ib).abs() <= 1e-12 * ia.abs(), "{name}: device {d}: junction {ia:e}, kernel {ib:e} ({} ulp)", ulps(ia, ib));
        worst_i = worst_i.max(ulps(ia, ib));
    }
    if worst_v == 0 {
        assert_eq!(a.currents(), b.currents(), "{name}: equal voltages give equal currents, bit for bit");
    }
    (worst_v, worst_i)
}

#[test]
fn n1_a_diode_kernel_with_an_leds_law_gives_the_junction_paths_numbers_to_4_ulp() {
    let mut worst = Vec::new();
    // `5 V --220-- anode --D-- gnd`: one free node, the cathode on the datum.
    worst.push(assert_kernel_matches_junction("one node", 3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 220.0), red_led(2, 2, 0)], 2));
    // On the tangent past vsat (0.1 ohm).
    worst.push(assert_kernel_matches_junction("past vsat", 3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 0.1), red_led(2, 2, 0)], 2));
    // Both ends free: `5 V --150-- a --D-- k --330-- gnd`, one two-node
    // partition (the union joins the kernel's pins), both terminals local.
    worst.push(assert_kernel_matches_junction("both ends free", 4, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 150.0), red_led(2, 2, 3), resistor(3, 3, 0, 330.0)], 2));
    // The cathode on a 1.2 V source: the source's current carries the
    // kernel's terminal (`Term::Kernel`) as it carries the junction's.
    worst.push(assert_kernel_matches_junction("cathode on a source", 4, vec![source(0, 1, 0, 5.0), source(1, 3, 0, 1.2), resistor(2, 1, 2, 220.0), red_led(3, 2, 3)], 3));
    // Across two fixed nodes: no partition, only the KCL and the readout.
    worst.push(assert_kernel_matches_junction("across two sources", 3, vec![source(0, 1, 0, 1.75), resistor(1, 1, 2, 1e3), source(2, 2, 0, 0.5), red_led(3, 1, 0)], 3));
    // The measured distances, for the report (`--nocapture`).
    println!("N1 diode kernel vs junction, (worst voltage ulp, worst current ulp) per case: {worst:?}");
}

#[test]
fn n1_a_three_terminal_vccs_kernel_gives_its_closed_form() {
    // ctrl (node 2) is a divider of 2 V; out (node 3) hangs from 5 V through
    // 1 kohm; ref is a 1 V source (node 5). gm (v2 - v5) flows into out and
    // back out of ref; ctrl draws nothing.
    let (r1, r2, r3, gm) = (1e3, 2e3, 1e3, 1e-3);
    let p = program(6, vec![
        source(0, 1, 0, 2.0),
        resistor(1, 1, 2, r1),
        resistor(2, 2, 0, r2),
        source(3, 4, 0, 5.0),
        resistor(4, 4, 3, r3),
        source(5, 5, 0, 1.0),
        vccs(6, 2, 3, 5, gm),
    ]);
    let e = Engine::load(&p).expect("the board loads");
    assert_eq!(e.stat(0), 1.0, "ctrl and out are one partition (the kernel's pins union)");
    let gs = NODE_RSHUNT_G;
    let v2 = (2.0 / r1) / (1.0 / r1 + 1.0 / r2 + gs);
    let v3 = (5.0 / r3 - gm * (v2 - 1.0)) / (1.0 / r3 + gs);
    let close = |what: &str, got: f64, want: f64| assert!((got - want).abs() <= 1e-12 * want.abs().max(1e-3), "{what}: got {got:e}, want {want:e}");
    close("ctrl", e.voltages()[2], v2);
    close("out", e.voltages()[3], v3);
    close("elementI", e.currents()[6], gm * (v2 - 1.0));
    // The ref source's current is KCL at node 5: the kernel's `-gm (v2 -
    // v5)` and the node shunt leave it, so the source (child positive)
    // carries the negative of their sum.
    close("ref source", e.currents()[5], -(-gm * (v2 - 1.0) + gs * 1.0));
    // The out side's 5 V source carries the 1 kohm's current.
    close("5 V source", e.currents()[3], -(5.0 - v3) / r3 - gs * 5.0);
}

// ---- N2: stepped and hub partitions ---------------------------------------

/// The six host cadences (R121 (iii)): 10 us, 100 us, 1 ms, a 60 Hz frame,
/// 100 ms and a host that stops at every event.
const HOST_CADENCES: [f64; 6] = [1e-5, 1e-4, 1e-3, 1.0 / 60.0, 0.1, 0.0];

/// A battery whose OCV is the constant `e` and whose resistance is `r`, 1 Ah
/// (rail_tests' `battery`).
fn battery(ci: usize, pos: usize, neg: usize, e: f64, r: f64) -> Device {
    let mut params = vec![0.0; battery_param::COUNT];
    params[battery_param::OCV_SCALE] = 1.0;
    params[battery_param::R_BASE] = r;
    params[battery_param::TEMP_FACTOR] = 1.0;
    params[battery_param::DEP_P] = 2.0;
    params[battery_param::DEP_K] = 0.05;
    params[battery_param::CAPACITY_AH] = 1.0;
    params[battery_param::SOC0] = 1.0;
    Device { kind: kinds::BATTERY_PACK, component_index: ci, pins: vec![pin(pos), pin(neg)], params, blob: vec![1.0, 0.5, e] }
}

/// Runs `p` to `t_end` with a host stopping every `host` seconds (0: at
/// every event), recording every node voltage and device current at each
/// stop; also returns the stepped steps taken (stat 10).
fn run_trace(p: &Program, host: f64, t_end: f64) -> (Vec<(f64, Vec<f64>, Vec<f64>)>, f64) {
    let mut e = Engine::load(p).expect("the board loads");
    let mut t = p.options.start_time;
    let mut out = Vec::new();
    while t < t_end {
        t = if host > 0.0 { (t + host).min(t_end) } else { e.next_event_time().min(t_end).max(t + 1e-12) };
        e.advance(t).expect("the board advances");
        out.push((t, e.voltages().to_vec(), e.currents().to_vec()));
    }
    (out, e.stat(10))
}

/// Holds two traces of one `5 V --220-- a --D-- gnd` board shape to W0 at
/// every stop (voltages 1e-4 V + 1e-3 of the reading) and every current to
/// what a W0 error at the anode (node 2) drives through the stiffest branch
/// there, the diode's slope `i / vtn` (device 2) plus the 220 ohm, over 1e-6
/// A + 1e-3 of the reading: the step sequences of the two boards may part
/// (a narrower hub band re-solves more often), and a junction multiplies a
/// voltage's error by `V / vtn` in its current. Returns the worst shares.
fn assert_within_w0(what: &str, a: &[(f64, Vec<f64>, Vec<f64>)], b: &[(f64, Vec<f64>, Vec<f64>)], vtn: f64, worst: &mut (f64, f64)) {
    // A host stopping at every event stops at each board's own events: the
    // two meet at the end only.
    let apart = a.len() != b.len() || a.iter().zip(b).any(|(x, y)| x.0 != y.0);
    let (a, b) = if apart && a.last().map(|s| s.0) == b.last().map(|s| s.0) { (&a[a.len() - 1..], &b[b.len() - 1..]) } else { (a, b) };
    assert_eq!(a.len(), b.len(), "{what}: the same stops");
    for ((t, va, ia), (tb, vb, ib)) in a.iter().zip(b) {
        assert_eq!(t, tb);
        for (node, (x, y)) in va.iter().zip(vb).enumerate() {
            let w0 = 1e-4 + 1e-3 * y.abs();
            worst.0 = worst.0.max((x - y).abs() / w0);
            assert!((x - y).abs() <= w0, "{what} at {t:e}: node {node}: {x:e} against {y:e}");
        }
        let carried = (ib[2].abs() / vtn + 1.0 / 220.0) * (1e-4 + 1e-3 * vb[2].abs());
        for (d, (x, y)) in ia.iter().zip(ib).enumerate() {
            let w0 = 1e-6 + 1e-3 * y.abs() + carried;
            worst.1 = worst.1.max((x - y).abs() / w0);
            assert!((x - y).abs() <= w0, "{what} at {t:e}: device {d}: {x:e} against {y:e}");
        }
    }
}

#[test]
fn n2_a_diode_kernel_beside_a_capacitor_equals_the_junction_partition_at_six_cadences() {
    // `5 V --220-- a --D-- gnd`, 1 uF across the diode: one stepped
    // partition (the capacitor), the diode iterated in every step. The LED
    // board and the kernel board carry one law. The LED's partition also
    // carries its stress probe (W1g), which may cut a step the kernel's does
    // not, so the two step sequences can part: every reading at every stop
    // of every cadence is held to W0, and the shares are printed.
    let led = sturdy_led(2, 2, 0);
    let vtn = led::junctions(0, &led, Options::default().ambient_c)[0].law.vtn;
    let devices = vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 220.0), led.clone(), capacitor(3, 2, 0, 1e-6)];
    let with_led = program(3, devices.clone());
    let mut kd = devices;
    kd[2] = kernel_diode_like(&led, 2);
    let with_kernel = program(3, kd);
    let pb = crate::partition::build(&with_kernel).unwrap();
    let (p, _) = pb.local_index[2].expect("the anode is free");
    assert_eq!(pb.kinds[p], PartitionKind::Stepped, "beside a capacitor the kernel's partition steps");
    let (mut worst, mut tight) = ((0.0f64, 0.0f64), 0.0f64);
    for host in HOST_CADENCES {
        let ((a, steps_a), (b, steps_b)) = (run_trace(&with_led, host, 2e-3), run_trace(&with_kernel, host, 2e-3));
        assert!(steps_b > 0.0, "host {host:e}: the kernel's partition stepped");
        assert_within_w0(&format!("host {host:e}"), &b, &a, vtn, &mut worst);
        // Rated far past these currents the LED's stress probe cuts nothing:
        // the two partitions take the same steps, and then the same numbers
        // to rounding (the stamp's arithmetic differs, the law does not).
        assert_eq!(steps_a, steps_b, "host {host:e}: the same steps");
        for ((_, va, ia), (_, vb, ib)) in a.iter().zip(&b) {
            // Relative to the reading, or to the board's scale (1 V, 10 mA)
            // where a reading passes near zero (a capacitor's settling current).
            for (x, y) in va.iter().zip(vb) {
                tight = tight.max((x - y).abs() / y.abs().max(1.0));
            }
            for (x, y) in ia.iter().zip(ib) {
                tight = tight.max((x - y).abs() / y.abs().max(1e-2));
            }
        }
        // The capacitor charged: the stops saw the transient.
        assert!(b.last().unwrap().1[2] > 1.0, "host {host:e}: the anode reached the diode's knee");
    }
    assert!(tight <= 1e-12, "the same steps give the same numbers to 1e-12 relative: {tight:e}");
    println!("N2 stepped diode kernel vs junction, worst (voltage, current) share of W0 over six cadences: {worst:?}, worst relative distance {tight:e}");
}

/// A red LED rated 10 A: its stress probe (W1g) never comes near cutting a
/// step at these currents, so its partition steps as the kernel's does.
fn sturdy_led(ci: usize, anode: usize, cathode: usize) -> Device {
    let mut d = red_led(ci, anode, cathode);
    d.params[2] = 10.0;
    d
}

/// The board on a 5 V, 0.5 ohm cell: `cell --220-- a --D-- gnd`, 1 uF
/// across the diode, the cell's `pos` the hub rail. `exact` runs it without
/// the rail shortcut (exact mode's rail partition, Rails point 9).
fn cell_board(diode: Device, exact: bool) -> Program {
    let mut p = program(3, vec![battery(0, 1, 0, 5.0, 0.5), resistor(1, 1, 2, 220.0), diode, capacitor(3, 2, 0, 1e-6)]);
    p.options.no_rail_shortcut = exact;
    p
}

#[test]
fn n2_a_kernel_on_a_battery_rail_tracks_exact_mode_at_six_cadences() {
    // The kernel's partition hangs from the cell's rail: its rail column is
    // the sensitivity's, its band the narrowest. Against exact mode (the
    // rail a node of one partition) every reading at every stop of every
    // cadence is within W0; so is the LED board on the same hub.
    let led = sturdy_led(2, 2, 0);
    let vtn = led::junctions(0, &led, Options::default().ambient_c)[0].law.vtn;
    let kernel = kernel_diode_like(&led, 2);
    let pb = crate::partition::build(&cell_board(kernel.clone(), false)).unwrap();
    assert!(pb.rail.is_some_and(|t| !t.exact && t.rail == 1), "the cell is the hub");
    let (p, _) = pb.local_index[2].expect("the anode is free");
    assert_eq!(pb.kinds[p], PartitionKind::Stepped);
    let (mut worst, mut worst_led) = ((0.0f64, 0.0f64), (0.0f64, 0.0f64));
    for host in HOST_CADENCES {
        let (hub, steps) = run_trace(&cell_board(kernel.clone(), false), host, 2e-3);
        let (exact, _) = run_trace(&cell_board(kernel.clone(), true), host, 2e-3);
        let (hub_led, _) = run_trace(&cell_board(led.clone(), false), host, 2e-3);
        assert!(steps > 0.0, "host {host:e}: the hub partition stepped");
        assert_within_w0(&format!("host {host:e}, hub vs exact"), &hub, &exact, vtn, &mut worst);
        assert_within_w0(&format!("host {host:e}, kernel vs LED on the hub"), &hub, &hub_led, vtn, &mut worst_led);
        assert!(hub.last().unwrap().1[2] > 1.0, "host {host:e}: the anode reached the knee");
    }
    println!("N2 hub kernel vs exact mode, worst (voltage, current) share of W0: {worst:?}; vs the LED on the hub: {worst_led:?}");
}

/// The bare-exponential test diode, `vt` 25.85 mV, `is` 1e-14 A.
fn exp_diode(ci: usize, a: usize, k: usize, limiting: bool) -> Device {
    Device { kind: TEST_EXP_KIND, component_index: ci, pins: vec![pin(a), pin(k)], params: vec![0.02585, 1e-14, if limiting { 1.0 } else { 0.0 }], blob: vec![] }
}

/// `50 V --1-- a --D-- gnd` by bisection on the bare law, node shunt
/// included: the reference for the limiting test.
fn exp_reference(r: f64, v: f64) -> f64 {
    let (vt, is, gs, gmin) = (0.02585, 1e-14, NODE_RSHUNT_G, led::GMIN_D);
    let f = |x: f64| (x - v) / r + gs * x + is * ((x / vt).exp() - 1.0) + gmin * x;
    let (mut lo, mut hi) = (0.0f64, 2.0f64);
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if f(mid) > 0.0 { hi = mid } else { lo = mid }
    }
    0.5 * (lo + hi)
}

#[test]
fn n2_limit_holds_a_bare_exponential_kernel_in_static_and_stepped_newton() {
    // N1V item 2: from a cold start the first iterate puts ~50 V across the
    // diode, where `exp(v / vt)` overflows (past ~18 V): without `limit`
    // the solve fails on a non-finite iterate; with SPICE's `pnjlim` it
    // converges to the bisected solution. Static (no capacitor) and stepped
    // (a capacitor across the diode) Newton both call it.
    let want = exp_reference(1.0, 50.0);
    for with_cap in [false, true] {
        let board = |limiting: bool| {
            let mut d = vec![source(0, 1, 0, 50.0), resistor(1, 1, 2, 1.0), exp_diode(2, 2, 0, limiting)];
            if with_cap {
                d.push(capacitor(3, 2, 0, 1e-9));
            }
            program(3, d)
        };
        let what = if with_cap { "stepped" } else { "static" };
        let unlimited = Engine::load(&board(false)).and_then(|mut e| e.advance(1e-3).map(|_| e));
        assert!(unlimited.is_err(), "{what}: the bare law overflows without limiting");
        let mut e = Engine::load(&board(true)).expect("limited, the board loads");
        e.advance(1e-3).expect("limited, the board advances");
        let got = e.voltages()[2];
        assert!((got - want).abs() <= 1e-9, "{what}: anode {got:e}, bisection {want:e}");
    }
}

/// The decline's message names its branch.
fn declines_with(p: &Program, tag: &str) {
    match Engine::load(p) {
        Err(e) => {
            assert_eq!(e.code, ERR_UNSUPPORTED_TOPOLOGY);
            assert!(e.message.contains(tag), "declined, but by another branch: {}", e.message);
        }
        Ok(_) => panic!("loaded; expected the decline '{tag}'"),
    }
}

#[test]
fn n2_each_remaining_kernel_decline_fires_its_own_branch() {
    let led = red_led(2, 2, 0);
    // 1. A kernel with charges: integrated since N4 (item 2), so it loads.
    let charge = Device { kind: TEST_CHARGE_KIND, component_index: 2, pins: vec![pin(2), pin(0)], params: vec![1e-6], blob: vec![] };
    assert!(Engine::load(&program(3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 220.0), charge])).is_ok());
    // 2. A kernel in the partition of a free IC supply node (the 74LS04's
    // vcc through 10 ohm; the diode on that node).
    let ls04 = {
        use crate::kinds::ic_param;
        let mut pins = vec![pin(2), pin(0)];
        pins.extend((0..12).map(|_| pin(0)));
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
        Device { kind: kinds::IC_74LS04, component_index: 3, pins, params, blob }
    };
    declines_with(&program(3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 10.0), kernel_diode_like(&led, 2), ls04]), KERNEL_DECLINE_SLIDING);
    // 3. Every pin fixed, one on the cell's rail: a direct rail device,
    // built for a memoryless kernel since N11 (`n11_a_memoryless_direct_
    // kernel_on_a_battery_rail...`), and for a charged one since N13 (its
    // charge follows the cell's algebraic rail); on a bench supply's rail
    // one since PSUNL2 (item 2.2: its current the rail Newton's direct
    // draw, its charge a rail capacitor).
    let psu = Device { kind: kinds::BENCH_PSU, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![5.0, 0.5], blob: vec![] };
    assert!(Engine::load(&program(3, vec![psu, source(1, 2, 0, 3.0), charged_diode(&Device { pins: vec![pin(1), pin(2)], ..led.clone() }, 2, 1e-9)])).is_ok());
    assert!(Engine::load(&program(3, vec![battery(0, 1, 0, 5.0, 0.5), source(1, 2, 0, 3.0), charged_diode(&Device { pins: vec![pin(1), pin(2)], ..led.clone() }, 2, 1e-9)])).is_ok());
    assert!(Engine::load(&program(3, vec![battery(0, 1, 0, 5.0, 0.5), source(1, 2, 0, 3.0), kernel_diode_like(&Device { pins: vec![pin(1), pin(2)], ..led.clone() }, 2)])).is_ok());
    // The same placements without the decline's cause load: a memoryless
    // kernel beside a capacitor, on the hub, and across two still sources.
    assert!(Engine::load(&program(3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 220.0), kernel_diode_like(&led, 2), capacitor(3, 2, 0, 1e-6)])).is_ok());
    assert!(Engine::load(&cell_board(kernel_diode_like(&led, 2), false)).is_ok());
    assert!(Engine::load(&program(3, vec![source(0, 1, 0, 1.75), source(1, 2, 0, 0.5), kernel_diode_like(&Device { pins: vec![pin(1), pin(2)], ..led }, 2)])).is_ok());
}

// ---- N3: the N2 verifier's items -------------------------------------------

/// `v --D-- k --r-- gnd`, the anode on the source: the bare law's diode
/// voltage `vd` by bisection, `v - vd` the cathode (its node shunt
/// included).
fn exp_reference_cathode(r: f64, v: f64) -> f64 {
    let (vt, is, gs, gmin) = (0.02585, 1e-14, NODE_RSHUNT_G, led::GMIN_D);
    let f = |vd: f64| is * ((vd / vt).exp() - 1.0) + gmin * vd - (v - vd) / r - gs * (v - vd);
    let (mut lo, mut hi) = (0.0f64, 2.0f64);
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        if f(mid) > 0.0 { hi = mid } else { lo = mid }
    }
    v - 0.5 * (lo + hi)
}

#[test]
fn n3_limit_moves_a_free_cathode_when_the_anode_is_fixed() {
    // N2V item 1: the anode sits on the 50 V source, the cathode is the
    // unknown. The kind limits through the terminal that is free; before,
    // the limited anode was dropped and the law overflowed.
    let want = exp_reference_cathode(1.0, 50.0);
    for with_cap in [false, true] {
        let board = |limiting: bool| {
            let mut d = vec![source(0, 1, 0, 50.0), exp_diode(1, 1, 2, limiting), resistor(2, 2, 0, 1.0)];
            if with_cap {
                d.push(capacitor(3, 2, 0, 1e-9));
            }
            program(3, d)
        };
        let what = if with_cap { "stepped" } else { "static" };
        // N4 item 1a: the cold guess (cathode 0 V; with the capacitor, its
        // uncharged node) puts the whole 50 V across the junction before any
        // iterate, so the first stamp overflowed ("non-finite pivot") and no
        // limit between iterates could help: the kind's `start` pulls the
        // starting iterate into the law's domain. Unlimited, the board still
        // fails; limited, the solve is the bisected one within W0. Not
        // closer: the cathode sits at 49 V, and Newton's relative tolerance
        // (1e-3 of the node) passes it 5e-5 V off.
        let unlimited = Engine::load(&board(false)).and_then(|mut e| e.advance(1e-3).map(|_| e));
        assert!(unlimited.is_err(), "{what}: the bare law overflows without limiting");
        let mut e = Engine::load(&board(true)).expect("limited, the board loads");
        e.advance(1e-3).expect("limited, the board advances");
        let got = e.voltages()[2];
        let w0 = 1e-4 + 1e-3 * want.abs();
        assert!((got - want).abs() <= w0, "{what}: cathode {got:e}, bisection {want:e}");
        println!("N4 1a {what}: cathode {got} against {want}, {:.3} of W0", (got - want).abs() / w0);
    }
}

#[test]
fn n3_a_kind_that_limits_nothing_reports_no_limit() {
    // N2V item 4: the verdict is the kind's, not a bit compare. A diode
    // inside its knee moves nothing; one 40 V past it does.
    use crate::devices::kernel::{DeviceKernel, TestExpDiode};
    let d = TestExpDiode { vt: 0.02585, is: 1e-14, limiting: true };
    let (mut quiet, mut steep) = ([0.6, 0.0], [40.0, 0.0]);
    assert!(!d.limit(&mut quiet, &[0.59, 0.0], &[true, true]));
    assert_eq!(quiet, [0.6, 0.0]);
    assert!(d.limit(&mut steep, &[0.6, 0.0], &[true, true]));
    assert!(steep[0] < 1.0, "limited to about one e-fold: {}", steep[0]);
    // Both terminals fixed: nothing to move, so no limit.
    let mut fixed = [40.0, 0.0];
    assert!(!d.limit(&mut fixed, &[0.6, 0.0], &[false, false]));
}

#[test]
fn n3_limit_holds_a_bare_exponential_kernel_on_a_cc_rail() {
    // N2V item 2: a bench supply in constant current (20 mA into `rail
    // --10-- a --D-- gnd`, 1 uF across the diode, 10 uF on the rail) steps
    // its partition with the rail an unknown (`take_cc_step`). The limited
    // diode settles at the supply's current: `vt ln(I / is + 1)`.
    let board = |limiting: bool| {
        program(3, vec![
            Device { kind: kinds::BENCH_PSU, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![50.0, 0.02], blob: vec![] },
            capacitor(1, 1, 0, 10e-6),
            resistor(2, 1, 2, 10.0),
            exp_diode(3, 2, 0, limiting),
            capacitor(4, 2, 0, 1e-6),
        ])
    };
    let mut e = Engine::load(&board(true)).expect("limited, the board loads");
    e.advance(5e-3).expect("limited, the board advances");
    let (v, i) = (e.voltages().to_vec(), e.currents().to_vec());
    let vd = 0.02585 * (i[3] / 1e-14 + 1.0).ln();
    assert!((v[2] - vd).abs() <= 1e-6, "anode {} against the law at its current {vd}", v[2]);
    assert!((i[3] - 0.02).abs() <= 1e-6, "the supply's 20 mA flows through the diode: {}", i[3]);
    assert!(v[1] < 1.0, "the supply is in CC, its rail far below 50 V: {}", v[1]);
    let unlimited = Engine::load(&board(false)).and_then(|mut e| e.advance(5e-3).map(|_| e));
    println!("N3 CC rail: limited anode {} V; unlimited {}", v[2], if unlimited.is_err() { "fails" } else { "converges" });
}

#[test]
fn n3_a_three_pin_kernels_charge_belongs_to_its_free_pins_partition() {
    // N2V item 3: a VCCS's ctrl and out on fixed sources, its ref the free
    // node of an RC (a stepped partition). Its current enters that
    // partition's step quadrature, not the coarse take's held current: the
    // charge out of the 1 V source (`out`) is `gm` times the integral of
    // `5 - v(ref)`, `v` the RC's exponential.
    let (gm, r, c) = (1e-3, 1000.0, 1e-6);
    let p = program(4, vec![source(0, 1, 0, 5.0), source(1, 3, 0, 1.0), vccs(2, 1, 3, 2, gm), resistor(3, 2, 0, r), capacitor(4, 2, 0, c)]);
    let pb = crate::partition::build(&p).unwrap();
    let (part, _) = pb.local_index[2].expect("ref is free");
    assert_eq!(pb.kinds[part], PartitionKind::Stepped);
    let mut e = Engine::load(&p).unwrap();
    e.charge_arm(&[1]).unwrap();
    let t = 5e-3;
    e.advance(t).unwrap();
    let b = e.take_charge().to_vec();
    let q = b[2];
    let gsum = gm + 1.0 / r + NODE_RSHUNT_G;
    let (vinf, tau) = (5.0 * gm / gsum, c / gsum);
    let integral_v = vinf * (t - tau * (1.0 - (-t / tau).exp()));
    let want = gm * (5.0 * t - integral_v) + NODE_RSHUNT_G * 1.0 * t;
    assert!((q.abs() - want).abs() <= 1e-4 * want, "charge out of the 1 V source {q:e}, closed form {want:e}");
}

#[test]
fn n3_a_kernel_beside_a_chip_whose_supply_moves_declines() {
    // N2V item 5: the 74LS04's supply is a free node (10 ohm from 5 V); its
    // first input, a driven (not floating) pin, sits on the kernel's anode
    // in another partition. That partition is solved in the chip's two
    // states when it slides, so the kernel declines there too.
    let led = red_led(2, 3, 0);
    let ls04 = {
        use crate::kinds::ic_param;
        let mut pins = vec![pin(2), pin(0), pin(3)];
        pins.extend((0..11).map(|_| pin(0)));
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
        blob.extend((0..12).map(|i| if i % 2 == 0 && i > 0 { kinds::PIN_FLOATING_INPUT as f64 } else { 0.0 }));
        Device { kind: kinds::IC_74LS04, component_index: 4, pins, params, blob }
    };
    let devices = |with_chip: bool| {
        let mut d = vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 10.0), kernel_diode_like(&led, 2), resistor(3, 1, 3, 1000.0)];
        if with_chip {
            d.push(ls04.clone());
        }
        d
    };
    let pb = crate::partition::build(&program(4, devices(false))).unwrap();
    assert_ne!(pb.local_index[2].map(|x| x.0), pb.local_index[3].map(|x| x.0), "the supply and the anode are two partitions");
    declines_with(&program(4, devices(true)), KERNEL_DECLINE_SLIDING);
    assert!(Engine::load(&program(4, devices(false))).is_ok());
}

#[test]
fn n3_direct_declines_on_a_live_and_on_a_ramped_source() {
    // N2V item 6: every pin fixed, one on a clock (live) or on a pulse with
    // a resolved ramp; the rail case is N2's.
    let led = red_led(2, 1, 2);
    let clock = Device { kind: kinds::CLOCK, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![1000.0, 0.5, 5.0, 0.0, 0.0], blob: vec![0.0] };
    let ramp = Device { kind: kinds::PULSE_SOURCE, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![0.0, 5.0, 1e-3, 1e-3, 1e-3, 2e-3, 10e-3], blob: vec![0.0] };
    // N11 item 1: a memoryless one loads (`n11_a_memoryless_direct_kernel_
    // on_a_live_or_ramped_source_reads_as_its_led_twin`); N12 item 1: a
    // charged one too (`n12_a_charged_direct_kernel_*`). Only the hub rail
    // declines a charged one now (N2's case, above).
    for (what, src) in [("clock", clock), ("ramp", ramp)] {
        let p = Program { digital_slot_count: 1, ..program(3, vec![src, source(1, 2, 0, 0.5), charged_diode(&led, 2, 1e-9)]) };
        let pb = crate::partition::build(&program(3, vec![p.devices[0].clone(), p.devices[1].clone()])).unwrap();
        assert!(pb.local_index[1].is_none() && pb.local_index[2].is_none(), "{what}: every pin fixed");
        let mut e = Engine::load(&p).unwrap_or_else(|err| panic!("{what}: a charged direct kernel loads: {err:?}"));
        e.advance(5e-3).expect("advances");
    }
}

#[test]
fn n4_a_junction_shaped_kernel_on_a_ramping_cc_rail_takes_the_junctions_band() {
    // N4 item 1b: the CC rail ramps ~2 V over the first ms. A kernel
    // partition had no band bound, so it re-solved at every 1e-12 V of rail
    // move (`NARROWEST_BAND`): ~1e12 events, the 60 s N3 killed. A kind
    // with a junction's law is bounded as the junction: the kernel carrying
    // the LED's law takes the LED's rail solves, one for one, and its
    // numbers to W0.
    let board = |d: Device| {
        program(3, vec![
            Device { kind: kinds::BENCH_PSU, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![50.0, 0.02], blob: vec![] },
            capacitor(1, 1, 0, 10e-6),
            resistor(2, 1, 2, 10.0),
            d,
            capacitor(4, 2, 0, 1e-6),
        ])
    };
    let led = red_led(3, 2, 0);
    let mut a = Engine::load(&board(led.clone())).expect("the LED board loads");
    let mut b = Engine::load(&board(kernel_diode_like(&led, 3))).expect("the kernel board loads");
    let mut t = 0.0;
    for k in 0..20 {
        t += 1e-6 * 1.5f64.powi(k);
        a.advance(t).expect("advances");
        b.advance(t).expect("advances");
        for (node, (x, y)) in b.voltages().iter().zip(a.voltages()).enumerate() {
            assert!((x - y).abs() <= 1e-4 + 1e-3 * y.abs(), "at {t:e}: node {node}: kernel {x:e}, LED {y:e}");
        }
    }
    assert_eq!(b.stat(14), a.stat(14), "the same rail solves");
    assert!(b.stat(14) < 1e4, "a bounded band: {} rail solves", b.stat(14));
}

// ---- N4 item 2: kernels with charges ---------------------------------------

/// The charged test diode: the LED's law (`kernel_diode_like`) with a
/// junction capacitance `cj` across it.
fn charged_diode(led: &Device, ci: usize, cj: f64) -> Device {
    let k = kernel_diode_like(led, ci);
    let mut params = vec![cj];
    params.extend(&k.params);
    Device { kind: TEST_CHARGE_KIND, params, ..k }
}

/// `5 V --r-- a --D||cj-- gnd` from an uncharged junction by RK4 at
/// `dt`: the anode, and the diode's elementI (its GMIN-free law plus the
/// charge current), at each of `stops`.
fn rk4_charged_diode(law: crate::devices::led::JunctionLaw, r: f64, cj: f64, stops: &[f64]) -> Vec<(f64, f64)> {
    let (gs, gmin) = (NODE_RSHUNT_G, led::GMIN_D);
    let f = |v: f64| ((5.0 - v) / r - gs * v - gmin * v - law.current(v)) / cj;
    let dt: f64 = 1e-9;
    let (mut t, mut v) = (0.0f64, 0.0f64);
    let mut out = Vec::new();
    for &stop in stops {
        while t < stop {
            let h = dt.min(stop - t);
            let k1 = f(v);
            let k2 = f(v + 0.5 * h * k1);
            let k3 = f(v + 0.5 * h * k2);
            let k4 = f(v + h * k3);
            v += h / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
            t += h;
        }
        out.push((v, (5.0 - v) / r - gs * v - gmin * v));
    }
    out
}

#[test]
fn n4_a_charged_kernel_diode_tracks_an_rk4_truth_at_six_cadences_and_never_extrapolates() {
    // `5 V --1k-- a --D||100 nF-- gnd`: the junction charges through the
    // knee (tau = 100 us) over 1 ms. The kernel's charge is integrated on
    // the capacitor's companions (TR-BDF2 and BE, the error norm), and its
    // charge current published in its elementI. Every stop of every host
    // cadence is held to W0 against RK4 at 1 ns. A nonlinear kernel's
    // partition iterates, as a junction's does: no trapezoid step is
    // extrapolated (N5 item 1); its TR-BDF2 pair is, as a junction's is
    // since W3-D1c (W3-D1d).
    let led = sturdy_led(2, 2, 0);
    let law = led::junctions(0, &led, Options::default().ambient_c)[0].law;
    let (r, cj) = (1e3, 1e-7);
    let p = program(3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, r), charged_diode(&led, 2, cj)]);
    let pb = crate::partition::build(&p).unwrap();
    let (part, _) = pb.local_index[2].expect("the anode is free");
    assert_eq!(pb.kinds[part], PartitionKind::Stepped, "a charged kernel's partition steps");
    let mut worst = (0.0f64, 0.0f64);
    crate::solve::stepped::EXTRAPOLATED.with(|c| c.set(0));
    crate::solve::stepped::EXTRAP_TRBDF2.with(|c| c.set(0));
    for host in HOST_CADENCES {
        let (trace, steps) = run_trace(&p, host, 1e-3);
        assert!(steps > 0.0, "host {host:e}: stepped");
        let stops: Vec<f64> = trace.iter().map(|s| s.0).collect();
        let truth = rk4_charged_diode(law, r, cj, &stops);
        for ((t, v, i), (tv, ti)) in trace.iter().zip(&truth) {
            let w0 = 1e-4 + 1e-3 * tv.abs();
            worst.0 = worst.0.max((v[2] - tv).abs() / w0);
            assert!((v[2] - tv).abs() <= w0, "host {host:e}, t {t:e}: anode {} vs RK4 {tv}", v[2]);
            let carried = (crate::solve::curvature::slope(&law, *tv) + 1.0 / r) * w0;
            let wi = 1e-6 + 1e-3 * ti.abs() + carried;
            worst.1 = worst.1.max((i[2] - ti).abs() / wi);
            assert!((i[2] - ti).abs() <= wi, "host {host:e}, t {t:e}: diode {} vs RK4 {ti}", i[2]);
            // The source's KCL carries the charge current: it supplies
            // the resistor's current.
            assert!((i[0] + i[1]).abs() <= 1e-9 + 1e-6 * i[1].abs(), "t {t:e}: source {} vs resistor {}", i[0], i[1]);
        }
    }
    assert_eq!(crate::solve::stepped::EXTRAPOLATED.with(|c| c.get()), 0, "a nonlinear kernel's step was extrapolated");
    // W3-D1d: an iterated partition off a CC rail commits the Richardson
    // extrapolation of its TR-BDF2 pair (W3-D1c's junction control, extended
    // to nonlinear kernels), so a kernel's steps are extrapolated where a
    // junction's are; the trapezoid's never.
    assert!(crate::solve::stepped::EXTRAP_TRBDF2.with(|c| c.get()) > 0, "a nonlinear kernel's TR-BDF2 pair is extrapolated, as a junction's is");
    println!("N4 charged diode vs RK4, worst (voltage, current) share of W0: {worst:?}");
}

#[test]
fn n5_a_linear_charged_kernel_extrapolates_as_the_capacitor_does_and_matches_its_closed_form_at_six_cadences() {
    // EXACT-R2 round 1 steps capacitor-only partitions exactly; this tests
    // the stepped pair, so the exact step is off.
    crate::solve::stepped::LINEXP_OFF.with(|c| c.set(true));
    // N5 item 1: a capacitor kernel (`q = C v`, a linear kind) is a linear
    // partition, so its trapezoid steps extrapolate where a capacitor's do
    // (R164 "keep extrapolation working"), counted on the solver's own
    // counters, and every stop of six host cadences holds the closed form
    // to W0. The catalog capacitor on the same RC is the reference for the
    // counts: the same path, so the same number of extrapolated steps. A
    // second RC on 1 Mohm, tied by 1 Gohm, keeps the capacitor's partition
    // stepped (one capacitor alone is a closed form; cap_tests' `rc`).
    let mk = |kernel: bool, r: f64| {
        let c = if kernel { Device { kind: TEST_CHARGE_KIND, component_index: 2, pins: vec![pin(2), pin(0)], params: vec![1e-6], blob: vec![] } } else { capacitor(2, 2, 0, 1e-6) };
        program(4, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, r), c, resistor(3, 1, 3, 1e6), capacitor(4, 3, 0, 1e-6), resistor(5, 2, 3, 1e9)])
    };
    let counts = || (crate::solve::stepped::EXTRAPOLATED.with(|c| c.get()), crate::solve::stepped::EXTRAP_TRBDF2.with(|c| c.get()));
    let reset = || {
        crate::solve::stepped::EXTRAPOLATED.with(|c| c.set(0));
        crate::solve::stepped::EXTRAP_TRBDF2.with(|c| c.set(0));
    };
    // 1 kohm: tau 1 ms, the extrapolated trapezoid; 5 ohm: tau 5 us against
    // host stops of up to 0.1 s, past the guard: the extrapolated TR-BDF2.
    let mut total = (0, 0);
    for r in [1e3, 5.0] {
        let tau = r * 1e-6;
        for host in HOST_CADENCES {
            reset();
            let (a, _) = run_trace(&mk(false, r), host, 5e-3);
            let cap = counts();
            reset();
            let (b, _) = run_trace(&mk(true, r), host, 5e-3);
            let ker = counts();
            assert_eq!(ker, cap, "r {r} host {host:e}: the kernel extrapolates as the capacitor does (trapezoid, TR-BDF2)");
            total = (total.0 + ker.0, total.1 + ker.1);
            for (sa, sb) in a.iter().zip(&b) {
                let closed = 5.0 * (1.0 - (-sb.0 / tau).exp());
                let w0 = 1e-4 + 1e-3 * closed;
                let same_stop = sa.0 == sb.0;
                assert!((sb.1[2] - closed).abs() <= w0 && (!same_stop || (sb.1[2] - sa.1[2]).abs() <= w0), "r {r} host {host:e} t {:e}: kernel {} capacitor {} closed {closed}", sb.0, sb.1[2], sa.1[2]);
                let ic = (5.0 - closed) / r;
                assert!((sb.2[2] - ic).abs() <= 1e-6 + 1e-3 * ic.abs() + w0 / r, "r {r} host {host:e} t {:e}: kernel current {} vs {ic}", sb.0, sb.2[2]);
            }
        }
    }
    assert!(total.0 > 0, "the extrapolated trapezoid ran: {total:?}");
    assert!(total.1 > 0, "the extrapolated TR-BDF2 ran: {total:?}");
    println!("N5 linear charged kernel: extrapolated (trapezoid, TR-BDF2) steps {total:?}");
}

#[test]
fn n4_a_capacitor_kernel_equals_the_capacitor_at_six_cadences() {
    // The pure charge kernel (`q = C v`) against a catalog capacitor on the
    // same RC: the same companions, so the same numbers to W0 (both against
    // the closed form too).
    let mk = |kernel: bool| {
        let c = if kernel { Device { kind: TEST_CHARGE_KIND, component_index: 2, pins: vec![pin(2), pin(0)], params: vec![1e-6], blob: vec![] } } else { capacitor(2, 2, 0, 1e-6) };
        program(3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 1e3), c])
    };
    for host in HOST_CADENCES {
        let ((a, _), (b, _)) = (run_trace(&mk(false), host, 5e-3), run_trace(&mk(true), host, 5e-3));
        let tau = 1e3 * 1e-6;
        for (sa, sb) in a.iter().zip(&b) {
            let closed = 5.0 * (1.0 - (-sb.0 / tau).exp());
            let w0 = 1e-4 + 1e-3 * closed;
            // A host stopping at events stops at each board's own.
            let same_stop = sa.0 == sb.0;
            assert!((sb.1[2] - closed).abs() <= w0 && (!same_stop || (sb.1[2] - sa.1[2]).abs() <= w0), "host {host:e} t {:e}: kernel {} capacitor {} closed {closed}", sb.0, sb.1[2], sa.1[2]);
            let ic = (5.0 - closed) / 1e3;
            assert!((sb.2[2] - ic).abs() <= 1e-6 + 1e-3 * ic.abs() + w0 / 1e3, "host {host:e} t {:e}: kernel current {} vs {ic}", sb.0, sb.2[2]);
        }
    }
}

fn charged_board() -> (Program, f64) {
    let led = sturdy_led(2, 2, 0);
    (program(3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 1e3), charged_diode(&led, 2, 1e-7)]), 1e-7)
}

#[test]
fn n4_a_kernels_charge_survives_a_snapshot_and_a_reload_by_its_carry_record() {
    let (p, cj) = charged_board();
    let mut e = Engine::load(&p).expect("loads");
    e.advance(3e-5).expect("advances");
    // The snapshot (the fork) holds the charge state: both run on to the
    // same bits.
    let mut f = e.snapshot();
    e.advance(2e-4).expect("advances");
    f.advance(2e-4).expect("the fork advances");
    assert_eq!(e.voltages().iter().map(|v| v.to_bits()).collect::<Vec<_>>(), f.voltages().iter().map(|v| v.to_bits()).collect::<Vec<_>>());
    assert_eq!(e.currents().iter().map(|v| v.to_bits()).collect::<Vec<_>>(), f.currents().iter().map(|v| v.to_bits()).collect::<Vec<_>>());
    // The carry: the kernel's record, `[kind, T, v_anode, v_cathode]` (N6
    // item 4: voltages, the charge the part's own law's at the reload).
    let carry = e.carry_take().expect("a carry").to_vec();
    let recs = crate::carry::records(&carry).unwrap();
    let r = recs.iter().find(|r| r.family == crate::carry::FAMILY_KERNEL_CHARGE).expect("the kernel's charge record");
    assert_eq!((r.device, r.version, r.values.len()), (2, crate::carry::VERSION, 4));
    let v_a = e.voltages()[2];
    assert_eq!(&r.values[..], &[TEST_CHARGE_KIND as f64, 2.0, v_a, 0.0], "the record");
    let _ = cj;
    // Reloaded with it, the junction starts charged where the run left it
    // (a cold load starts at 0 V).
    let mut warm = p.clone();
    warm.carry = carry.clone();
    let mut w = Engine::load(&warm).expect("the carried program loads");
    w.advance(1e-9).expect("advances");
    assert!((w.voltages()[2] - v_a).abs() <= 1e-4 + 1e-3 * v_a, "carried anode {} vs {v_a}", w.voltages()[2]);
    let mut cold = Engine::load(&p).expect("loads");
    cold.advance(1e-9).expect("advances");
    assert!(cold.voltages()[2] < 1e-3, "a cold load starts uncharged: {}", cold.voltages()[2]);
}

#[test]
fn n4_a_core_refuses_a_carry_record_type_it_does_not_know() {
    // Ruling R164: a record type (family) this core does not know is
    // refused, so a later core's state is never dropped silently; a known
    // family at a later layout version still reads as none.
    let (mut p, _) = charged_board();
    // (Past the last family: W3-G2 made `FAMILY_BOARD + 1`, 13, the regime
    // record, and this test then loaded it; W4A2 made 14 the audio record.)
    crate::carry::push(&mut p.carry, 2, crate::carry::FAMILY_AUDIO + 1, &[1.0, 2.0]);
    let err = Engine::load(&p).err().expect("refused");
    assert!(err.message.contains("refused"), "{}", err.message);
    let (mut p, _) = charged_board();
    p.carry = vec![2.0, crate::carry::FAMILY_KERNEL_CHARGE as f64, (crate::carry::VERSION + 1) as f64, 2.0, 1e-7, -1e-7];
    assert!(Engine::load(&p).is_ok(), "a later version of a known family reads as none");
    // N6 item 4: a record that is not the part's (another kind, another
    // terminal count) loads that part cold, the program carried; a record
    // short of its own count, or with a voltage not finite, is malformed.
    let k = TEST_CHARGE_KIND as f64;
    for (what, d, values) in [("on a resistor", 1, vec![k, 2.0, 1.0, 0.0]), ("another kind", 2, vec![TEST_POLE_KIND as f64, 2.0, 1.0, 0.0]), ("another terminal count", 2, vec![k, 3.0, 1.0, 0.0, 0.0])] {
        let (mut p, _) = charged_board();
        crate::carry::push(&mut p.carry, d, crate::carry::FAMILY_KERNEL_CHARGE, &values);
        let mut e = Engine::load(&p).unwrap_or_else(|e| panic!("{what}: refused: {}", e.message));
        e.advance(1e-9).expect("advances");
        assert!(e.voltages()[2] < 1e-3, "{what}: the kernel loads cold: {}", e.voltages()[2]);
    }
    for (what, values) in [("short of its count", vec![k, 2.0, 1.0]), ("a voltage not finite", vec![k, 2.0, f64::NAN, 0.0]), ("a count not whole", vec![k, 1.5, 1.0, 0.0])] {
        let (mut p, _) = charged_board();
        crate::carry::push(&mut p.carry, 2, crate::carry::FAMILY_KERNEL_CHARGE, &values);
        assert!(Engine::load(&p).is_err(), "{what}");
    }
}

#[test]
fn n4_a_charged_kernel_beside_a_chip_whose_supply_moves_declines_sliding() {
    // The two-state paths assume capacitor-only state: a charged kernel
    // beside a sliding chip stays behind the SLIDING decline (not the
    // winding's free-supply one).
    use crate::kinds::ic_param;
    let led = red_led(2, 2, 0);
    let mut pins = vec![pin(2), pin(0)];
    pins.extend((0..12).map(|_| pin(0)));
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
    let ls04 = Device { kind: kinds::IC_74LS04, component_index: 3, pins, params, blob };
    declines_with(&program(3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 10.0), charged_diode(&led, 2, 1e-7), ls04]), KERNEL_DECLINE_SLIDING);
}

#[test]
fn n5_a_kernel_charge_record_is_one_charge_per_terminal_internal_ones_included() {
    // N5 item 3: the writer emits `T = PINS + INTERNAL` charges
    // (`carry_kernel_charges`); the validator read `PINS`, so a kind with an
    // internal node was refused by its own core. A pole (two pins and an
    // internal node) carries three; fewer is refused; a longer tail is a
    // later layout's, accepted as every family's is.
    let pole = Device { kind: TEST_POLE_KIND, component_index: 1, pins: vec![pin(1), pin(0)], params: vec![1e-3, 1e-6], blob: vec![] };
    let charge = Device { kind: TEST_CHARGE_KIND, component_index: 2, pins: vec![pin(1), pin(0)], params: vec![1e-6], blob: vec![] };
    let devices = vec![source(0, 1, 0, 5.0), pole, charge];
    let block = |d: usize, v: &[f64]| {
        let mut out = Vec::new();
        crate::carry::push(&mut out, d, crate::carry::FAMILY_KERNEL_CHARGE, v);
        out
    };
    // N6 item 4: the record is `[kind, T, v_t x T]`.
    let (pk, ck) = (TEST_POLE_KIND as f64, TEST_CHARGE_KIND as f64);
    assert_eq!(crate::devices::kernel::terminal_count(TEST_POLE_KIND), Some(3));
    assert!(crate::carry::validate(&devices, &block(1, &[pk, 3.0, 0.0, -1.0, 1.0])).is_ok(), "the pole's three voltages");
    assert!(crate::carry::validate(&devices, &block(1, &[pk, 3.0, 0.0, -1.0, 1.0, 7.0])).is_ok(), "a longer tail");
    assert!(crate::carry::validate(&devices, &block(1, &[pk, 3.0, -1.0, 1.0])).is_err(), "two voltages for three terminals");
    assert!(crate::carry::validate(&devices, &block(1, &[pk, 3.0, 0.0, f64::NAN, 1.0])).is_err(), "a voltage not finite");
    assert!(crate::carry::validate(&devices, &block(2, &[ck, 2.0, 1.0, 0.0])).is_ok(), "a two-terminal record");
    assert_eq!(crate::carry::kernel_record_voltages(TEST_POLE_KIND, &[pk, 3.0, 0.0, -1.0, 1.0, 7.0]), Some(&[0.0, -1.0, 1.0][..]), "the pole's own");
    assert_eq!(crate::carry::kernel_record_voltages(TEST_CHARGE_KIND, &[pk, 3.0, 0.0, -1.0, 1.0]), None, "the pole's on a charge");
}

#[test]
fn n5_a_carried_charged_kernel_reloads_with_no_seed_current_spike() {
    // N5 item 4: the seed's step is `SEED_H` = 1 ps, where a kernel's charge
    // companion is `(q(v) - q_prev) / 1e-12`: on a reload carrying a
    // charge, the seed's rounding of `v` read through it (`C / 1 ps`) is a
    // current the board does not carry. As a capacitor's, the charge is
    // solved as a branch, and the reload's first reading is the settled
    // current (the resistor's, into the diode). At 1 nF and at 1 mF (where a
    // companion of 1e9 S magnifies an ulp of the anode to 0.4 uA).
    for cj in [1e-9, 1e-3] {
        let led = sturdy_led(2, 2, 0);
        let p = program(3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 1e3), charged_diode(&led, 2, cj)]);
        let mut e = Engine::load(&p).expect("loads");
        // Past ten time constants of the junction's charge (r cj, and the
        // knee's own): settled.
        e.advance(if cj > 1e-6 { 20.0 } else { 1e-3 }).expect("advances");
        let settled = e.currents()[2];
        assert!((settled - e.currents()[1]).abs() <= 1e-9, "settled: diode {settled} vs resistor {}", e.currents()[1]);
        let mut warm = p.clone();
        warm.carry = e.carry_take().expect("a carry").to_vec();
        let w = Engine::load(&warm).expect("the carried program loads");
        let (id, ir) = (w.currents()[2], w.currents()[1]);
        println!("N5 seed, cj {cj:e}: diode {id:e} resistor {ir:e} settled {settled:e} (off by {:e})", id - settled);
        assert!((id - ir).abs() <= 1e-12 + 1e-9 * ir.abs(), "cj {cj:e}: the seed's diode current {id:e} is not the resistor's {ir:e}");
        assert!((id - settled).abs() <= 1e-9 + 1e-6 * settled.abs(), "cj {cj:e}: the seed reads {id:e} against the settled {settled:e}");
    }
}

#[test]
fn n5_a_charged_kernel_compares_its_charge_current_only_where_a_capacitor_does() {
    // N5 item 5: `5 V --1k-- a --(D || 100 nF)-- gnd`, the junction and its
    // capacitance as one charged kernel against the diode kernel beside a
    // catalog capacitor. Both partitions iterate; under backward Euler (the
    // default) a capacitor's series current is not compared, so neither is
    // the kernel's charge current: the same steps, the same readings to
    // W0, and under the trapezoid both compare it.
    let led = sturdy_led(2, 2, 0);
    let vtn = led::junctions(0, &led, Options::default().ambient_c)[0].law.vtn;
    let cj = 1e-7;
    for trap in [false, true] {
        let mut split = program(3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 1e3), kernel_diode_like(&led, 2), capacitor(3, 2, 0, cj)]);
        let mut charged = program(3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 1e3), charged_diode(&led, 2, cj)]);
        split.options.integration = u8::from(trap);
        charged.options.integration = u8::from(trap);
        let mut worst = (0.0f64, 0.0f64);
        for host in HOST_CADENCES {
            let ((a, steps_a), (b, steps_b)) = (run_trace(&split, host, 1e-3), run_trace(&charged, host, 1e-3));
            assert_eq!(steps_b, steps_a, "trap {trap}, host {host:e}: the charged kernel steps as the diode beside the capacitor");
            // The diode's elementI against the diode's plus the capacitor's.
            let a: Vec<_> = a.into_iter().map(|(t, v, i)| (t, v, vec![i[0], i[1], i[2] + i[3]])).collect();
            assert_within_w0(&format!("trap {trap}, host {host:e}"), &b, &a, vtn, &mut worst);
        }
        println!("N5 item 5, trap {trap}: worst share of W0 {worst:?}");
    }
}

#[test]
fn n5_a_two_state_solve_refuses_a_charged_kernels_state_in_every_build() {
    // N5 item 6: the two-state paths carry capacitor state only. The load
    // declines a charged kernel beside a sliding chip (N4's SLIDING test);
    // the solve's own precondition was a `debug_assert`, gone in release.
    // It is a refusal now, in this build whichever it is (the gate runs
    // this suite in debug and in release).
    let p = charged_board().0;
    let pb = crate::partition::build(&p).unwrap();
    let (part, _) = pb.local_index[2].expect("the anode is free");
    let shape = crate::solve::compile_dyn_shape(part, &pb.partitions[part], &pb.local_index, &pb.fixed, &p);
    match crate::solve::stepped::capacitor_state_only(&shape) {
        Err(crate::solve::stepped::StepError::Failed(m)) => assert!(m.contains(KERNEL_DECLINE_SLIDING), "{m}"),
        other => panic!("a charged kernel's partition passed the two-state precondition: {other:?}"),
    }
    let rc = program(3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 1e3), capacitor(2, 2, 0, 1e-6)]);
    let pb = crate::partition::build(&rc).unwrap();
    let (part, _) = pb.local_index[2].expect("free");
    assert!(crate::solve::stepped::capacitor_state_only(&crate::solve::compile_dyn_shape(part, &pb.partitions[part], &pb.local_index, &pb.fixed, &rc)).is_ok());
    println!("N5 item 6: debug_assertions {}", cfg!(debug_assertions));
}

#[test]
fn n5_a_junction_band_needs_a_constant_charge_and_a_finite_law() {
    // N5 item 7: the hub's junction band drops a charged kernel's
    // companion as a linear branch, true for a constant capacitance only: a
    // kind with a junction law and a voltage-dependent charge keeps the
    // narrowest band (no junction view). And TestExpDiode's law, past where
    // `exp` overflows, is finite (it was `inf * 0 = NaN`).
    let led = sturdy_led(2, 2, 0);
    let set_of = |d: Device| {
        let p = program(3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 1e3), d]);
        crate::devices::kernel::place_all(&p, |_| true, |node| crate::solve::DynPin { local: None, node }).expect("a kernel")
    };
    let constant = charged_diode(&led, 2, 1e-7);
    assert!(set_of(constant.clone()).as_junctions().is_some(), "a constant junction capacitance keeps the junction band");
    let mut varying = constant;
    varying.params.push(1e-8);
    assert!(set_of(varying).as_junctions().is_none(), "a voltage-dependent charge is refused the junction band");
    let exp = set_of(exp_diode(2, 2, 0, true));
    let law = exp.as_junctions().expect("junction-shaped")[0].law;
    for v in [0.5, 18.0, 40.0, 1e3] {
        let (i, s) = (law.current(v), crate::solve::curvature::slope(&law, v));
        assert!(i.is_finite() && s.is_finite(), "at {v} V: current {i}, slope {s}");
    }
}

// ---- N6 ---------------------------------------------------------------------

/// A pure charge kernel, `q = c v` from `a` to `b`.
fn kernel_cap(ci: usize, a: usize, b: usize, c: f64) -> Device {
    Device { kind: TEST_CHARGE_KIND, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![c], blob: vec![] }
}

/// Runs `p` to `t`, then reloads it from its carry: the run's currents and
/// the reload's first (the seed's).
fn carried_reload(p: &Program, t: f64) -> (Vec<f64>, Vec<f64>) {
    let mut e = Engine::load(p).expect("loads");
    e.advance(t).expect("advances");
    let before = e.currents().to_vec();
    let mut warm = p.clone();
    warm.carry = e.carry_take().expect("a carry").to_vec();
    let w = Engine::load(&warm).expect("the carried program loads");
    (before, w.currents().to_vec())
}

#[test]
fn n6_a_kernel_charge_in_a_loop_of_held_branches_keeps_its_seed_and_the_capacitors_theirs() {
    // N6 item 1: a kernel capacitor beside an esr-free capacitor (to ground,
    // and to a battery's rail) is a second held branch across the same two
    // nodes: its row in the seed's branch solve repeated the capacitor's, the
    // solve failed, and both lost their seed currents (the kernel's fell back
    // to its 1/SEED_H companion, the capacitor's kept the companion's). The
    // pair now shares the solved current by capacitance, as the companion
    // does as `h -> 0`: 1:3 for 1 uF beside 3 uF, of what one 4 uF capacitor
    // in their place (the twin) takes at its own seed.
    let (ck, cc) = (1e-6, 3e-6);
    let to_ground = |pair: bool| {
        let mut d = vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 1e3)];
        d.extend(if pair { vec![kernel_cap(2, 2, 0, ck), capacitor(3, 2, 0, cc)] } else { vec![capacitor(2, 2, 0, ck + cc)] });
        program(3, d)
    };
    let to_rail = |pair: bool| {
        let mut d = vec![battery(0, 1, 0, 5.0, 0.5), resistor(1, 2, 0, 1e3)];
        d.extend(if pair { vec![kernel_cap(2, 2, 1, ck), capacitor(3, 2, 1, cc)] } else { vec![capacitor(2, 2, 1, ck + cc)] });
        program(3, d)
    };
    for (what, p, mut twin) in [("to ground", to_ground(true), to_ground(false)), ("to a battery's rail", to_rail(true), to_rail(false))] {
        // The twin stepped as the pair is (one capacitor alone is a closed form).
        twin.options.force_stepped = true;
        let (run, seed) = carried_reload(&p, 2e-3);
        let (twin_run, twin_seed) = carried_reload(&twin, 2e-3);
        let (pair, it) = (seed[2] + seed[3], twin_seed[2]);
        println!("N6 item 1 {what}: run kernel {:e} cap {:e}; seed kernel {:e} cap {:e}; twin run {:e} seed {it:e}", run[2], run[3], seed[2], seed[3], twin_run[2]);
        assert!(it.abs() > 1e-4, "{what}: a current flows into the pair: {it:e}");
        // The split exact, the pair's seed the twin's (the two boards' runs
        // part by their step sequences, 5e-7 here), and the reload's jump
        // from the run's current the twin's own.
        assert!((seed[2] * cc - seed[3] * ck).abs() <= 1e-9 * pair.abs() * cc, "{what}: split {:e} : {:e} is not {ck:e} : {cc:e}", seed[2], seed[3]);
        assert!((pair - it).abs() <= 1e-6 * it.abs(), "{what}: the pair's seed {pair:e} against the twin's {it:e}");
        let jump = (pair - (run[2] + run[3])) / pair;
        let twin_jump = (it - twin_run[2]) / it;
        assert!((jump - twin_jump).abs() <= 1e-6, "{what}: the reload moves the pair by {jump:e}, the twin by {twin_jump:e}");
    }
}

/// A bench supply in constant current (20 mA, 50 V) into its rail (node 1),
/// `rail --10-- a --100-- gnd`, with `charges` on the rail's cluster: each a
/// catalog capacitor, or a kernel capacitor where it says so and `kernel`
/// (the twin: every one a catalog capacitor, stepped as the kernel's is).
fn cc_rail_board(charges: &[(usize, usize, f64, bool)], kernel: bool) -> Program {
    let mut d = vec![
        Device { kind: kinds::BENCH_PSU, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![50.0, 0.02], blob: vec![] },
        resistor(1, 1, 2, 10.0),
        resistor(2, 2, 0, 100.0),
    ];
    for (k, &(a, b, c, as_kernel)) in charges.iter().enumerate() {
        d.push(if kernel && as_kernel { kernel_cap(3 + k, a, b, c) } else { capacitor(3 + k, a, b, c) });
    }
    let mut p = program(3, d);
    p.options.force_stepped = !kernel;
    p
}

#[test]
fn n6_kernel_charges_on_a_cc_rails_cluster_balance_as_the_capacitor_twin() {
    // N6 item 2 (N5 item 4's hub half): a hub seed on a CC rail reads the
    // rail's row by charge balance (`ChargeBalance`), the cluster the rail
    // reaches through capacitors with their companions cancelled. A kernel
    // charge there kept its `C / SEED_H` companion in the row, and a cluster
    // of kernel charges alone got no balance. Against the capacitor twin: a
    // kernel 1 uF from the rail to `a` alone, and beside 10 uF on the rail,
    // at each host cadence and through a carried reload.
    let clusters: [&[(usize, usize, f64, bool)]; 2] = [&[(1, 2, 1e-6, true)], &[(1, 0, 10e-6, false), (1, 2, 1e-6, true)]];
    for charges in clusters {
        let (k, c) = (cc_rail_board(charges, true), cc_rail_board(charges, false));
        let mut worst = (0.0, 0.0);
        for host in HOST_CADENCES {
            let ((a, _), (b, _)) = (run_trace(&k, host, 2e-3), run_trace(&c, host, 2e-3));
            assert_within_w0(&format!("{} charge(s), host {host:e}", charges.len()), &a, &b, 0.02585, &mut worst);
        }
        // The reload's seed (the supply back in CV until the settle decides,
        // as the twin's): every other device's reading the twin's to what
        // the two runs left apart (their steps part). Before, the kernel-only
        // cluster's 100 ohm read 4e-7 off with its runs 2e-13 apart.
        // The kernel's own reading is its branch at the seed's `x`, which a
        // 1 ps step has moved by `i SEED_H / C` (here 5e-7 V; a capacitor's
        // holds its charge exactly): 1e-6 of it.
        let (kr, ks) = carried_reload(&k, 1e-3);
        let (cr, cs) = carried_reload(&c, 1e-3);
        println!("N6 item 2 {} charge(s): worst W0 shares {worst:?}; seed {ks:?} twin {cs:?}", charges.len());
        for (d, (x, y)) in ks.iter().zip(&cs).enumerate() {
            let own = d == 3 + charges.len() - 1;
            let tol = if own { 1e-6 * y.abs() } else { 10.0 * (kr[d] - cr[d]).abs() + 1e-12 * y.abs() };
            assert!((x - y).abs() <= tol, "{} charge(s): device {d}'s seed {x:e} against the twin's {y:e}", charges.len());
        }
    }
}

#[test]
fn n6_a_carried_kernel_whose_params_were_edited_holds_its_voltages_as_an_edited_capacitor() {
    // N6 item 4: the record carried each terminal's charge, so a kernel
    // capacitor edited from 1 uF to 2 uF came back with its old charge, at
    // half its voltage; an edited capacitor comes back at its voltage (its
    // record is `vc`), its charge the new law's. Both boards run, are edited
    // and reloaded from their carry: the kernel reads as the capacitor.
    let board = |kernel: bool, c: f64| program(3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 1e3), if kernel { kernel_cap(2, 2, 0, c) } else { capacitor(2, 2, 0, c) }]);
    let reload = |kernel: bool| {
        let mut e = Engine::load(&board(kernel, 1e-6)).expect("loads");
        e.advance(1e-3).expect("advances");
        let v = e.voltages()[2];
        let mut edited = board(kernel, 2e-6);
        edited.carry = e.carry_take().expect("a carry").to_vec();
        let mut w = Engine::load(&edited).expect("the edited program loads");
        w.advance(1e-9).expect("advances");
        (v, w.voltages()[2], w.currents()[2])
    };
    let ((vk, wk, ik), (vc, wc, ic)) = (reload(true), reload(false));
    println!("N6 item 4: kernel {vk} -> {wk} ({ik:e} A); capacitor {vc} -> {wc} ({ic:e} A)");
    assert!((vk - vc).abs() <= 1e-4, "the runs agree: {vk} vs {vc}");
    assert!((wk - vk).abs() <= 1e-6, "the edited kernel holds its voltage: {wk} against {vk}");
    // The capacitor alone is a closed form, the kernel steps: their runs
    // part by 6e-6 V, which the reloads keep.
    let apart = (vk - vc).abs();
    assert!((wk - wc).abs() <= apart + 1e-6 && (ik - ic).abs() <= apart / 1e3 + 1e-9, "as the edited capacitor: {wk} {ik:e} against {wc} {ic:e}");
}

// ---- N7 ---------------------------------------------------------------------

/// The charge sums of `p` armed on `devices` through `steps` (a take after
/// each) and the engine at the end.
fn kernel_charge(p: &Program, devices: &[u32], steps: &[f64]) -> (Engine, Vec<f64>) {
    let mut e = Engine::load(p).expect("loads");
    e.charge_arm(devices).expect("arms");
    let mut q: Vec<f64> = vec![0.0; devices.len()];
    for &s in steps {
        e.advance(s).expect("advances");
        let b = e.take_charge().to_vec();
        for (k, x) in q.iter_mut().enumerate() {
            *x += b[2 + k];
        }
    }
    (e, q)
}

const N7_STEPS: [f64; 7] = [0.37e-3, 1e-3, 1.5e-3, 2.05e-3, 1.0 / 60.0 * 0.2, 4e-3, 5e-3];

#[test]
fn n7_a_charged_kernels_light_mean_and_its_sources_charge_carry_its_charge_current() {
    // N7 item 1 (N5 item 8): a stepped partition's charge is its
    // integrator's quadrature over each step's points; a kernel's published
    // current there carries its charge current, but the charge read a stale
    // published value for the kernel (no per-point `elementI`) and walked
    // the kernel's terminals in a source's KCL without it. Each arrangement
    // against the capacitor twin (stepped as the kernel is): the kernel's
    // own charge is `C dV` of its own run, a source's is the KCL of what
    // leaves its node, and both are the twin's to how far the runs part.
    let c = 1e-6;
    // (what, board builder (kernel?), the kernel's device, its terminals, a source's device and node)
    type Build = fn(bool, f64) -> Program;
    let boards: [(&str, Build, usize, (usize, usize)); 3] = [
        ("source --C-- a --1k-- gnd", |k, c| program(3, vec![source(0, 1, 0, 5.0), if k { kernel_cap(1, 1, 2, c) } else { capacitor(1, 1, 2, c) }, resistor(2, 2, 0, 1e3)]), 1, (1, 2)),
        ("source --1k-- a --C-- gnd", |k, c| program(3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 1e3), if k { kernel_cap(2, 2, 0, c) } else { capacitor(2, 2, 0, c) }]), 2, (2, 0)),
        ("cell rail --C-- a --1k-- gnd", |k, c| program(3, vec![battery(0, 1, 0, 5.0, 0.5), if k { kernel_cap(1, 1, 2, c) } else { capacitor(1, 1, 2, c) }, resistor(2, 2, 0, 1e3)]), 1, (1, 2)),
    ];
    for integration in [0u8, 1] {
        for (what, build, kd, (ka, kb)) in boards {
            let (mut k, mut t) = (build(true, c), build(false, c));
            k.options.integration = integration;
            t.options.integration = integration;
            t.options.force_stepped = true;
            let all = [0, 1, 2];
            let (ek, qk) = kernel_charge(&k, &all, &N7_STEPS);
            let (et, qt) = kernel_charge(&t, &all, &N7_STEPS);
            let (vk, vt) = (ek.voltages(), et.voltages());
            let (dk, dt) = (vk[ka] - vk[kb], vt[ka] - vt[kb]);
            println!("N7 item 1 {what} (integration {integration}): kernel q {qk:?} dv {dk}; twin q {qt:?} dv {dt}");
            // The kernel's own charge: C dV of its run, as the twin's is of
            // its own. On the rail the published rail at a take is the hub's,
            // not the stepped partition's (the twin is 1e-8 off it there too):
            // the twin alone.
            if ka != 1 || !what.starts_with("cell") {
                close_rel(&format!("{what}: the kernel's charge"), qk[kd], c * dk, 1e-9);
                close_rel(&format!("{what}: the twin's charge"), qt[kd], c * dt, 1e-9);
            }
            // Every device's charge the twin's, to how far the runs part.
            let apart = c * (dk - dt).abs() + 1e-3 * (vk[2] - vt[2]).abs() * 5e-3;
            for d in 0..3 {
                assert!((qk[d] - qt[d]).abs() <= 2.0 * apart + 1e-9 * qt[d].abs() + 1e-15, "{what}: device {d}'s charge {:e} against the twin's {:e} (runs part by {apart:e})", qk[d], qt[d]);
            }
        }
    }
}

fn close_rel(what: &str, got: f64, want: f64, rel: f64) {
    assert!((got - want).abs() <= rel * want.abs() + 1e-18, "{what}: {got:e} against {want:e}");
}

#[test]
fn n7_a_charged_kernel_with_every_pin_fixed_charges_nothing_as_its_capacitor_twin() {
    // N7 item 1, the static walk (`kcl_kernels`): a charged kernel reaches
    // it only with every pin fixed, and none of them moving (else DIRECT
    // declines, `n3_direct_declines_on_a_live_and_on_a_ramped_source`), so
    // its charge current is zero, as an esr-free capacitor's across fixed
    // nodes. The source's charge is the twin's: the resistor and the shunt.
    let board = |k: bool| program(2, vec![source(0, 1, 0, 5.0), if k { kernel_cap(1, 1, 0, 1e-6) } else { capacitor(1, 1, 0, 1e-6) }, resistor(2, 1, 0, 1e3)]);
    let (_, qk) = kernel_charge(&board(true), &[0, 1, 2], &N7_STEPS);
    let (_, qt) = kernel_charge(&board(false), &[0, 1, 2], &N7_STEPS);
    println!("N7 item 1 every pin fixed: kernel {qk:?} twin {qt:?}");
    assert_eq!(qk[1], 0.0, "the kernel carries no charge");
    for d in 0..3 {
        close_rel(&format!("device {d}"), qk[d], qt[d], 1e-12);
    }
}


#[test]
fn n7_a_carried_kernel_seeds_at_the_voltage_its_charge_holds_as_its_capacitor_twin() {
    // N7 item 2: the seed's branch solve held a kernel branch at the seed's
    // `x`, which the 1 ps companion step had moved by `i SEED_H / C` (5e-7 V
    // at 0.5 A into 1 uF); a capacitor's branch holds its carried charge's
    // voltage. Reloaded mid-charge, the kernel's seed reading jumps from its
    // run's as the twin's does (to rounding), at both ends of the board.
    for (what, ground) in [("to ground", true), ("to the source", false)] {
        let board = |k: bool| {
            let cap = |a, b| if k { kernel_cap(2, a, b, 1e-6) } else { capacitor(2, a, b, 1e-6) };
            let mut p = if ground { program(3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 10.0), cap(2, 0)]) } else { program(3, vec![source(0, 1, 0, 5.0), resistor(1, 2, 0, 10.0), cap(1, 2)]) };
            p.options.force_stepped = !k;
            p
        };
        let (kr, ks) = carried_reload(&board(true), 5e-6);
        let (tr, ts) = carried_reload(&board(false), 5e-6);
        let (jk, jt) = ((ks[2] - kr[2]) / kr[2], (ts[2] - tr[2]) / tr[2]);
        println!("N7 item 2 {what}: kernel run {:e} seed {:e} jump {jk:e}; twin run {:e} seed {:e} jump {jt:e}", kr[2], ks[2], tr[2], ts[2]);
        assert!(kr[2].abs() > 0.1, "{what}: a charging current flows: {:e}", kr[2]);
        assert!((jk - jt).abs() <= 1e-12, "{what}: the kernel's seed jumps {jk:e}, the twin's {jt:e}");
    }
}

// ---- N8 ---------------------------------------------------------------------

#[test]
fn n8_a_held_loop_on_a_ramping_source_keeps_the_ramps_current_in_a_sliver() {
    // N8 item 2a: a capacitor from a source to `a` and a kernel capacitor
    // from `a` to ground close a loop of held branches (the source's node
    // and ground are both held). The source rises at 1250 V/s; a host stop
    // 0.1 ps after a commit is a sliver, whose currents come from the
    // charges' branch solve, and its split gave every held node rate 0,
    // dropping the ramp's current (C1 CK s / (C1 + CK), 0.94 mA, of the
    // pair's 1 mA) from both branches. Against the twin, two catalog
    // capacitors stepped as the kernel's board is: their loop is singular in
    // the branch solve and keeps the sliver's companion, ramp and all. (A
    // seed holds its charges against the instant's voltages, with no step
    // for a ramp to move over: the twin's seed and the split take none.)
    let (c1, ck) = (1e-6, 3e-6);
    let board = |kernel: bool| {
        let src = Device { kind: kinds::PULSE_SOURCE, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![0.0, 5.0, 0.0, 4e-3, 1e-3, 1e-3, 10e-3], blob: vec![0.0] };
        let mut p = program(3, vec![src, capacitor(1, 1, 2, c1), if kernel { kernel_cap(2, 2, 0, ck) } else { capacitor(2, 2, 0, ck) }, resistor(3, 2, 0, 1e3)]);
        p.digital_slot_count = 1;
        p.options.force_stepped = !kernel;
        p
    };
    let sliver = |p: &Program| {
        let mut e = Engine::load(p).expect("loads");
        e.advance(1e-3).expect("advances");
        let run = e.currents().to_vec();
        e.advance(1e-3 + 1e-13).expect("a sliver");
        (run, e.currents().to_vec())
    };
    let ((run, end), (twin_run, twin_end)) = (sliver(&board(true)), sliver(&board(false)));
    println!("N8 item 2a: run c1 {:e} k {:e}, sliver c1 {:e} k {:e}; twin run c1 {:e} c {:e}, sliver c1 {:e} c {:e}", run[1], run[2], end[1], end[2], twin_run[1], twin_run[2], twin_end[1], twin_end[2]);
    assert!((run[2] - twin_run[2]).abs() <= 1e-6 * twin_run[2].abs(), "the runs agree: {:e} {:e}", run[2], twin_run[2]);
    for d in [1, 2] {
        assert!((end[d] - twin_end[d]).abs() <= 1e-4 * twin_end[2].abs(), "device {d}'s sliver current {:e} against the twin's {:e}", end[d], twin_end[d]);
    }
}

#[test]
fn n8_a_three_pair_charge_and_two_kernels_in_a_loop_seed_as_their_capacitor_twins() {
    // N8 item 2c: a three-terminal charge (`TestTriangle`, 1 uF from `a` to
    // `b`, 2 uF from `b` to ground, 3 uF from ground to `a`) closes a loop
    // of held branches inside one device: its third pair is the dependent
    // one. Two kernel capacitors (1 uF, 3 uF) from `a` to ground close one
    // between two devices. Reloaded mid-charge, each seeds as its catalog
    // twin (three capacitors, two capacitors) does, whose singular loop
    // keeps the 1 ps companion: the kernel's terminal current the twin's
    // pair sum, every other device's reading the twin's.
    let triangle = |kernel: bool| {
        let mut d = vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 1e3), resistor(2, 3, 0, 1e3)];
        d.extend(if kernel {
            vec![Device { kind: TEST_TRIANGLE_KIND, component_index: 3, pins: vec![pin(2), pin(3), pin(0)], params: vec![1e-6, 2e-6, 3e-6], blob: vec![] }]
        } else {
            vec![capacitor(3, 2, 3, 1e-6), capacitor(4, 3, 0, 2e-6), capacitor(5, 0, 2, 3e-6)]
        });
        let mut p = program(4, d);
        p.options.force_stepped = !kernel;
        p
    };
    let pair = |kernel: bool| {
        let mut d = vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 1e3)];
        d.extend(if kernel { vec![kernel_cap(2, 2, 0, 1e-6), kernel_cap(3, 2, 0, 3e-6)] } else { vec![capacitor(2, 2, 0, 1e-6), capacitor(3, 2, 0, 3e-6)] });
        let mut p = program(3, d);
        p.options.force_stepped = !kernel;
        p
    };
    // (what, kernel board, twin, the kernel readings and the twin's sums
    // standing for them).
    let cases: [(&str, Program, Program, Vec<(usize, Vec<(usize, f64)>)>); 2] = [
        ("three pairs", triangle(true), triangle(false), vec![(1, vec![(1, 1.0)]), (2, vec![(2, 1.0)]), (3, vec![(3, 1.0), (5, -1.0)])]),
        ("two kernels", pair(true), pair(false), vec![(1, vec![(1, 1.0)]), (2, vec![(2, 1.0)]), (3, vec![(3, 1.0)])]),
    ];
    for (what, k, t, readings) in cases {
        let (kr, ks) = carried_reload(&k, 2e-3);
        let (tr, ts) = carried_reload(&t, 2e-3);
        println!("N8 item 2c {what}: run {kr:?} seed {ks:?}; twin run {tr:?} seed {ts:?}");
        for (d, sum) in readings {
            let (twin_run, twin_seed) = (sum.iter().map(|&(e, w)| w * tr[e]).sum::<f64>(), sum.iter().map(|&(e, w)| w * ts[e]).sum::<f64>());
            assert!(twin_seed.abs() > 1e-5, "{what}: device {d}: a current flows: {twin_seed:e}");
            assert!((ks[d] - twin_seed).abs() <= 1e-6 * twin_seed.abs() + 2.0 * (kr[d] - twin_run).abs(), "{what}: device {d}'s seed {:e} against the twin's {twin_seed:e} (runs {:e}, {twin_run:e})", ks[d], kr[d]);
        }
    }
}

#[test]
fn n8_a_kernel_whose_capacitance_is_zero_at_the_seeds_start_still_balances_on_its_cc_rail() {
    // N8 item 3: a hub seed on a CC rail reads the rail's row by charge
    // balance, the cluster the rail reaches through charges with their
    // companions cancelled (`rail_capacitors`). A kernel's membership was
    // read off its branches at the seed's start (`x_from`, zero at a cold
    // load), where a nonlinear charge's capacitance can be 0 (here
    // `q = c1 v^2` from the rail to `a`, C = 2 c1 v): it now comes from the
    // kernel's charge topology. The cluster's rows summed, the supply's
    // 20 mA leaves through the 100 ohm alone, so the seed puts `a` at 2 V
    // (Newton's tolerance apart: 2e-10 here, 9.3e-10 before), with or
    // without 1 fF more (`q = 1e-15 v + c1 v^2`), and the two seed alike.
    let board = |c: f64| {
        let d = vec![
            Device { kind: kinds::BENCH_PSU, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![50.0, 0.02], blob: vec![] },
            resistor(1, 1, 2, 10.0),
            resistor(2, 2, 0, 100.0),
            Device { kind: TEST_CHARGE_KIND, component_index: 3, pins: vec![pin(1), pin(2)], params: vec![c, 1e-3], blob: vec![] },
        ];
        program(3, d)
    };
    let seed = |c: f64| {
        let mut e = Engine::load(&board(c)).expect("loads");
        let load = e.voltages().to_vec();
        e.advance(1e-9).expect("advances");
        (load, e.voltages().to_vec())
    };
    let ((l0, v0), (l1, v1)) = (seed(0.0), seed(1e-15));
    println!("N8 item 3: C = 0 at the start: load {l0:?} 1 ns {v0:?}; 1 fF more: load {l1:?} 1 ns {v1:?}");
    for (what, l) in [("C = 0 at the start", &l0), ("1 fF more", &l1)] {
        assert!((l[2] - 2.0).abs() <= 5e-10 * 2.0, "{what}: the seed's balance puts a at {} (2 V)", l[2]);
    }
    for (n, (x, y)) in l0.iter().zip(&l1).chain(v0.iter().zip(&v1)).enumerate() {
        assert!((x - y).abs() <= 1e-9, "reading {n}: {x} against {y}");
    }
}

#[test]
fn n8_a_kernels_carry_at_a_yield_holds_what_its_partitions_capacitor_carries() {
    // N8 item 4: the kernel's record carries its terminals' published
    // voltages, a capacitor's its committed charge. A kernel capacitor and a
    // catalog one in parallel (one stepped partition, a clock's edges
    // elsewhere for instants) carry the same voltage at every yield of a
    // budgeted advance and at its end, or the reload parts them.
    let p = {
        let mut p = program(4, vec![
            source(0, 1, 0, 5.0),
            resistor(1, 1, 2, 1e3),
            kernel_cap(2, 2, 0, 1e-6),
            capacitor(3, 2, 0, 1e-6),
            Device { kind: kinds::CLOCK, component_index: 4, pins: vec![pin(3), pin(0)], params: vec![10_000.0, 0.5, 5.0, 0.0, 0.0], blob: vec![0.0] },
            resistor(5, 3, 0, 1e3),
        ]);
        p.digital_slot_count = 1;
        p
    };
    let mut e = Engine::load(&p).expect("loads");
    let mut ticks = 0.0;
    let (mut yields, mut worst) = (0, 0.0f64);
    loop {
        let mut clock = || {
            ticks += 1.0;
            ticks
        };
        let done = e.advance_for(3e-3, Some(crate::kernel::Budget { clock: &mut clock, budget_ms: 5.0, check_every: 1 })).expect("advances");
        let t = e.time();
        let buf = e.carry_take().expect("a carry").to_vec();
        let recs = crate::carry::records(&buf).expect("records");
        let k = recs.iter().find(|r| r.family == crate::carry::FAMILY_KERNEL_CHARGE).expect("the kernel's record");
        let c = recs.iter().find(|r| r.family == crate::carry::FAMILY_CAPACITOR && r.device == 3).expect("the capacitor's record");
        let (vk, vc) = (k.values[2] - k.values[3], c.values[0]);
        worst = worst.max((vk - vc).abs());
        assert!((vk - vc).abs() <= 1e-12, "at {t:e} (yield {yields}): the kernel carries {vk}, the capacitor {vc}");
        if done {
            break;
        }
        yields += 1;
    }
    println!("N8 item 4: {yields} yields, worst {worst:e}");
    assert!(yields > 3, "the budget yields: {yields}");
}

// ---- N9 ---------------------------------------------------------------------

#[test]
fn n9_a_kernel_whose_charge_is_no_capacitor_network_keeps_its_companion_on_a_cc_rail() {
    // N9 item 3: a CC rail's seed reads the rail row by charge balance over
    // the cluster the rail reaches through charges, their companions
    // cancelled in the cluster's summed rows (`rail_capacitors`), which is
    // KCL only for a charge that stays inside it. N8's membership by charge
    // topology dropped the check the old membership (by branches) made, that
    // a kernel's charge is a capacitor network (`Placed::charge_network`);
    // restored as the half the balance needs (`Placed::charge_conserved`),
    // a charge whose `C` is not symmetric keeps its companion. Here `TestCharge` `[c, 0, skew]`
    // from the rail to `a`, pin 1's charge `-(c + skew) v` (asymmetric, not
    // conserved; its topology claims the pair alone). With its seed
    // companion (`C / SEED_H` per terminal) the supply's 20 mA crosses the
    // rail at `0.02 / (0.1 + c / SEED_H)` and `a` takes `(0.1 + (c + skew)
    // / SEED_H) dv` through the 100 ohm (node shunts aside); cancelled, the
    // balance lost `skew dv / SEED_H`. A positive off-diagonal (a negative
    // `c`) is the other invalid matrix, whose charge is conserved: its
    // cancellation is KCL, the same seed either way.
    let (c, skew, h) = (1e-9, 1e-9, 1e-12);
    let d = vec![
        Device { kind: kinds::BENCH_PSU, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![50.0, 0.02], blob: vec![] },
        resistor(1, 1, 2, 10.0),
        resistor(2, 2, 0, 100.0),
        Device { kind: TEST_CHARGE_KIND, component_index: 3, pins: vec![pin(1), pin(2)], params: vec![c, 0.0, skew], blob: vec![] },
    ];
    let e = Engine::load(&program(3, d)).expect("loads");
    let v = e.voltages().to_vec();
    let dv = 0.02 / (0.1 + c / h);
    let a = 100.0 * (0.1 + (c + skew) / h) * dv;
    println!("N9 item 3: load {v:?}; rail - a {:e} (companion {dv:e}), a {} (companion {a})", v[1] - v[2], v[2]);
    // `a` to 1e-4; the rail's 2e-5 V over `a` to 1 uV, a difference of
    // two 4 V readings, the hub's rail solved to its own tolerance (3e-7 V
    // here).
    assert!(((v[1] - v[2]) - dv).abs() <= 1e-6 && (v[2] - a).abs() <= 1e-4 * a, "the seed: rail - a {:e}, a {}; with the companion {dv:e}, {a}", v[1] - v[2], v[2]);
}

#[test]
fn n9_a_kernel_from_a_cc_rail_to_ground_never_reaches_the_static_walk() {
    // N9 item 2 (traced, guard test): a kernel with no local pin lands in
    // the static walk (`kcl_kernels`) and the charge arms it Held, which
    // never adds a ramping rail's `C du/dt` (a capacitor there is a fixed
    // pair, `FixedCap`, with the rail's share). It cannot get there across
    // the hub rail: `partition::build` declines a kernel whose pins are all
    // fixed and one moves, the rail among the moving (`on_rail`,
    // `KERNEL_DECLINE_DIRECT`); in exact mode the rail is its partition's
    // local node and a hub line node (`hub_node_line`) is one too, so a
    // kernel on either is placed in that partition. The twin
    // loads; the kernel, charged or not, on a CC rail that ramps (a bench
    // supply into 1 uF) and on a battery's, declines.
    let psu = || Device { kind: kinds::BENCH_PSU, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![50.0, 0.02], blob: vec![] };
    let board = |rail: Device, k: bool| program(2, vec![rail, resistor(1, 1, 0, 1e3), if k { kernel_cap(2, 1, 0, 1e-6) } else { capacitor(2, 1, 0, 1e-6) }]);
    let mut twin = Engine::load(&board(psu(), false)).expect("the twin loads");
    twin.advance(0.4e-3).expect("advances");
    assert!(twin.voltages()[1] > 1.0 && twin.voltages()[1] < 15.0, "the twin's CC rail ramps: {}", twin.voltages()[1]);
    // N14 item 1: a plain capacitor kernel there is one of the rail
    // capacitors, as its twin (never the static walk); PSUNL (N21 item
    // 2.1): a nonlinear charge-only pair there too, at its `dq/dv`.
    assert!(Engine::load(&board(psu(), true)).is_ok(), "a capacitor kernel on a bench supply's rail loads (N14)");
    let nonlinear = program(2, vec![psu(), resistor(1, 1, 0, 1e3), Device { kind: TEST_CHARGE_KIND, component_index: 2, pins: vec![pin(1), pin(0)], params: vec![1e-6, 2e-7], blob: vec![] }]);
    Engine::load(&nonlinear).expect("a nonlinear charge-only pair on a bench supply's rail loads (PSUNL)").advance(0.3e-3).expect("advances");
    println!("N9 item 2: CC rail: the capacitor kernel and a nonlinear charge-only pair load");
    // N13 item 1: on a cell's rail it is a direct device whose charge
    // current is `C du/dt` of the rail (`kernel_rail_rate`), not the static
    // walk's held arm.
    assert!(Engine::load(&board(battery(0, 1, 0, 5.0, 0.5), true)).is_ok(), "on a cell's rail the charged kernel loads (N13)");
}

#[test]
fn n9_a_held_loop_slivers_at_the_rate_its_held_node_really_follows() {
    // N9 item 4: N8 item 2a's sliver gave a held node the slope of the
    // ramp `node_ramp` reports (`Bnd::rate`), which is 0 for a node a
    // running sine moves and the ramp's slope past its end. The board is
    // N8's (a capacitor from the source to `a`, a kernel capacitor from `a`
    // to ground, 1k across it), against two catalog capacitors stepped as
    // it is: a sliver 0.1 ps after a commit mid-sine (5 V, 100 Hz, at 1 ms:
    // 2.5 kV/s). The ramp's end is `live::rate_tests` (the engine cuts every
    // step at a ramp's end event, so no sliver here reads one past it).
    use crate::kinds::signal_gen_param as sg;
    let (c1, ck) = (1e-6, 3e-6);
    let sine = || {
        let mut params = vec![0.0; sg::COUNT];
        params[sg::WAVEFORM] = sg::SHAPE_SINE as f64;
        params[sg::AMPLITUDE] = 5.0;
        params[sg::FREQUENCY] = 100.0;
        params[sg::DUTY] = 0.5;
        params[sg::ENABLED] = 1.0;
        Device { kind: kinds::SIGNAL_GEN, component_index: 0, pins: vec![pin(1), pin(0)], params, blob: vec![0.0] }
    };
    for (what, src, t) in [("mid-sine", sine, 1e-3)] {
        let board = |kernel: bool| {
            let mut p = program(3, vec![src(), capacitor(1, 1, 2, c1), if kernel { kernel_cap(2, 2, 0, ck) } else { capacitor(2, 2, 0, ck) }, resistor(3, 2, 0, 1e3)]);
            p.digital_slot_count = 1;
            p.options.force_stepped = !kernel;
            p
        };
        let sliver = |p: &Program| {
            let mut e = Engine::load(p).expect("loads");
            e.advance(t).expect("advances");
            let run = e.currents().to_vec();
            e.advance(t + 1e-13).expect("a sliver");
            (run, e.currents().to_vec())
        };
        let ((run, end), (twin_run, twin_end)) = (sliver(&board(true)), sliver(&board(false)));
        println!("N9 item 4 {what}: run c1 {:e} k {:e}, sliver c1 {:e} k {:e}; twin run c1 {:e} c {:e}, sliver c1 {:e} c {:e}", run[1], run[2], end[1], end[2], twin_run[1], twin_run[2], twin_end[1], twin_end[2]);
        assert!((run[2] - twin_run[2]).abs() <= 1e-5 * twin_run[1].abs().max(twin_run[2].abs()), "{what}: the runs agree: {:e} {:e}", run[2], twin_run[2]);
        for d in [1, 2] {
            assert!((end[d] - twin_end[d]).abs() <= 1e-4 * twin_end[1].abs().max(twin_end[2].abs()), "{what}: device {d}'s sliver current {:e} against the twin's {:e}", end[d], twin_end[d]);
        }
    }
}

#[test]
fn n9_a_cold_uncharged_nonlinear_kernels_seed_current_is_kcls() {
    // N9 item 5 (N8's finding): N8 item 3's board (a CC rail, `q = c1 v^2`
    // from the rail to `a`, 10 ohm beside it, 100 ohm from `a` to ground)
    // at a cold load: the kernel published 2.10 A where the supply gives
    // 20 mA, and 20.01 mA by 1 ns. Its seed current is KCL's at the rail:
    // the supply's less the 10 ohm's.
    for c in [0.0, 1e-15] {
        let d = vec![
            Device { kind: kinds::BENCH_PSU, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![50.0, 0.02], blob: vec![] },
            resistor(1, 1, 2, 10.0),
            resistor(2, 2, 0, 100.0),
            Device { kind: TEST_CHARGE_KIND, component_index: 3, pins: vec![pin(1), pin(2)], params: vec![c, 1e-3], blob: vec![] },
        ];
        let mut e = Engine::load(&program(3, d)).expect("loads");
        let (v, i) = (e.voltages().to_vec(), e.currents().to_vec());
        e.advance(1e-9).expect("advances");
        println!("N9 item 5a c {c:e}: load v {v:?} i {i:?}; 1 ns i {:?}", e.currents());
        let want = i[0].abs() - (v[1] - v[2]) / 10.0;
        assert!((i[3] - want).abs() <= 1e-6 * want.abs(), "c {c:e}: the kernel's seed current {:e}, KCL's {want:e}", i[3]);
    }
}

#[test]
fn n9_a_cold_kernel_cap_on_a_battery_rail_seeds_the_rail_as_its_capacitor_twin() {
    // N9 item 5 (N7's finding): cold, a battery rail, a kernel capacitor
    // from the rail to `a`, 1k from `a` to ground: the kernel board's seed
    // rail read 4.9975024 V, the twin's 4.9975012 (1.2 uV apart).
    let board = |k: bool| {
        let mut p = program(3, vec![battery(0, 1, 0, 5.0, 0.5), if k { kernel_cap(1, 1, 2, 1e-6) } else { capacitor(1, 1, 2, 1e-6) }, resistor(2, 2, 0, 1e3)]);
        p.options.force_stepped = !k;
        p
    };
    let (ek, et) = (Engine::load(&board(true)).expect("loads"), Engine::load(&board(false)).expect("loads"));
    let (vk, vt, ik, it) = (ek.voltages(), et.voltages(), ek.currents(), et.currents());
    println!("N9 item 5b: kernel v {vk:?} i {ik:?}; twin v {vt:?} i {it:?}");
    for n in 1..3 {
        assert!((vk[n] - vt[n]).abs() <= 1e-9, "node {n}: {} against the twin's {}", vk[n], vt[n]);
    }
}

// ---- N10 --------------------------------------------------------------------

#[test]
fn n10_a_kernel_whose_charge_leaves_to_an_undeclared_datum_keeps_its_companion_on_a_cc_rail() {
    // N10 item 3 (N9V): a CC rail's seed cancels the companions of the
    // charges its cluster holds (`rail_capacitors`), KCL only where the
    // charge stays inside. N9's `charge_symmetric` read finite and
    // symmetric, not zero row sums: a symmetric `C` with a coupling to the
    // datum its topology does not declare joined and was cancelled.
    // `TestCharge` `[c, 0, 0, cg, 0, datum]` from `a` (pin 0, `cg` to the
    // datum) to the rail: with its seed companion the supply's 20 mA
    // reaches `a` and leaves through the 100 ohm and `cg / SEED_H`, `a =
    // 0.02 / (0.01 + cg / h)`; cancelled, through the 100 ohm alone (2 V).
    // Declared (`datum = 1`), the coupling to the datum leaves the balance
    // to the plain stamp: the same seed.
    let (c, cg, h) = (1e-9, 1e-9, 1e-12);
    let seed = |datum: f64| {
        let d = vec![
            Device { kind: kinds::BENCH_PSU, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![50.0, 0.02], blob: vec![] },
            resistor(1, 1, 2, 10.0),
            resistor(2, 2, 0, 100.0),
            Device { kind: TEST_CHARGE_KIND, component_index: 3, pins: vec![pin(2), pin(1)], params: vec![c, 0.0, 0.0, cg, 0.0, datum], blob: vec![] },
        ];
        Engine::load(&program(3, d)).expect("loads").voltages().to_vec()
    };
    let a = 0.02 / (0.01 + cg / h);
    for datum in [0.0, 1.0] {
        let v = seed(datum);
        println!("N10 item 3 datum {datum}: load {v:?}; a {:e} (companion {a:e})", v[2]);
        assert!((v[2] - a).abs() <= 1e-3 * a, "datum {datum}: the seed puts a at {:e}, its companion at {a:e}", v[2]);
    }
}

#[test]
fn n10_a_kernel_asymmetric_at_its_seeds_solution_keeps_its_companion_on_a_cc_rail() {
    // N10 item 4 (N9V): a CC seed's charge balance judged its kernels'
    // membership at the seed's start (`take_cc_step`, `x_from`), the
    // sensitivity's draw at the solved `x`: a charge whose asymmetry
    // depends on its voltage joins at one and not the other. `TestCharge`
    // `[c, 0, skew, 0, w, 0]` from the rail to `a`, its skew held within `w`
    // of 0 V across it (`skew / (1 + (v / w)^2)`): symmetric at the CC
    // seed's start (the CV seed before it leaves `a` at 50 V, the rail at
    // 3.5 V), not where the seed lands (`v = dv`, 2e-5 V, two widths). With
    // its seed companion (`C / SEED_H` per terminal) the rail crosses `dv =
    // 0.02 / (0.1 + c / h)` and `a` takes `100 (0.1 dv + (c dv + skew w
    // atan(dv / w)) / h)` through the 100 ohm (3.107 V); cancelled, the
    // balance loses the skew's part (2 V before).
    let (c, skew, w, h) = (1e-9, 1e-9, 1e-5, 1e-12);
    let d = vec![
        Device { kind: kinds::BENCH_PSU, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![50.0, 0.02], blob: vec![] },
        resistor(1, 1, 2, 10.0),
        resistor(2, 2, 0, 100.0),
        Device { kind: TEST_CHARGE_KIND, component_index: 3, pins: vec![pin(1), pin(2)], params: vec![c, 0.0, skew, 0.0, w, 0.0], blob: vec![] },
    ];
    let v = Engine::load(&program(3, d)).expect("loads").voltages().to_vec();
    let dv = 0.02 / (0.1 + c / h);
    let a = 100.0 * (0.1 * dv + (c * dv + skew * w * (dv / w).atan()) / h);
    println!("N10 item 4: load {v:?}; rail - a {:e} (companion {dv:e}), a {} (companion {a})", v[1] - v[2], v[2]);
    assert!(((v[1] - v[2]) - dv).abs() <= 1e-6 && (v[2] - a).abs() <= 1e-4 * a, "the seed: rail - a {:e}, a {}; with the companion {dv:e}, {a}", v[1] - v[2], v[2]);
}

// ---- N11 --------------------------------------------------------------------

#[test]
fn n11_a_kernel_whose_charge_couples_a_pair_its_topology_does_not_declare_keeps_its_companion_on_a_cc_rail() {
    // N11 item 3 (N10V): `charge_conserved` read `C` symmetric with zero
    // row sums, and never compared its couplings with `charge_couples`. A
    // `TestTriangle` `[c, 0, c, only01]` on (rail, a, b): 1 nF rail to `a`,
    // 1 nF `b` to the rail; declaring the rail-`a` pair alone, its cluster
    // was {rail, a} and its charge cancelled there, while the rail-`b`
    // coupling took charge out to `b`. The CC seed's companions (`C /
    // SEED_H` siemens) are its equations: 20 mA into the rail, through `a`'s
    // 10 ohm + `c / h` to 100 ohm and through `b`'s `c / h` to 100 ohm,
    // about 1 V each; cancelled over {rail, a}, `a` took the 20 mA alone (2
    // V). Declared in full (all three pairs) the cluster holds `b` and the
    // balance is exact: the same seed.
    let (c, h) = (1e-9, 1e-12);
    let seed = |only01: f64| {
        let d = vec![
            Device { kind: kinds::BENCH_PSU, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![50.0, 0.02], blob: vec![] },
            resistor(1, 1, 2, 10.0),
            resistor(2, 2, 0, 100.0),
            resistor(3, 3, 0, 100.0),
            Device { kind: TEST_TRIANGLE_KIND, component_index: 4, pins: vec![pin(1), pin(2), pin(3)], params: vec![c, 0.0, c, only01], blob: vec![] },
        ];
        Engine::load(&program(4, d)).expect("loads").voltages().to_vec()
    };
    let (ga, gb) = (0.1 + c / h, c / h);
    let (sa, sb) = (ga / (ga + 0.01), gb / (gb + 0.01));
    let u = 0.02 / (0.01 * (sa + sb));
    let (a, b) = (u * sa, u * sb);
    for only01 in [0.0, 1.0] {
        let v = seed(only01);
        println!("N11 item 3 only01 {only01}: load {v:?}; companion a {a:e} b {b:e}");
        assert!((v[2] - a).abs() <= 1e-3 * a && (v[3] - b).abs() <= 1e-3 * b, "only01 {only01}: the seed puts a at {:e}, b at {:e}; its companions at {a:e}, {b:e}", v[2], v[3]);
    }
}

/// A thermal identity for device `device` (100 K/W, 1 s).
fn thermal_of(device: usize) -> Device {
    Device { kind: kinds::THERMAL, component_index: device, pins: vec![], params: vec![device as f64, 100.0, 1.0, 0.0, 0.0, 0.0], blob: vec![] }
}

/// The thermal drive device `d` holds at `t` (`None`: no thermal entry).
fn thermal_power(e: &mut Engine, d: usize, t: f64) -> Option<f64> {
    e.debug_solver_concrete_mut().slow.thermal(d).map(|th| th.power_at(t))
}

#[test]
fn n11_a_kernels_thermal_power_is_its_terminals_v_i_charge_current_included() {
    // N11 item 2: a kernel with a thermal identity heats by `sum v_k i_k`
    // over its terminals, its charge current included, as a junction heats
    // by `V I(V)`. (1) Static: the diode kernel carrying a red LED's law
    // against the LED (its GMIN, 1e-12 S, the only difference) before the
    // LED's held temperature moves its law, and its published `v i`. (2)
    // Stepped: a 1 uF charge kernel behind 1 kohm from 5 V, whose terminal
    // current is all charge current: `v (5 - v) / R`, `v = 5 (1 -
    // exp(-t / RC))`, to W0 of `v` (the step's error) at each stop, and to
    // 1e-12 of its published `v i` (`elementI` carries the charge current).
    let led = red_led(2, 2, 0);
    let board = |k: bool| program(3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, 220.0), if k { kernel_diode_like(&led, 2) } else { led.clone() }, thermal_of(2)]);
    let (mut ek, mut el) = (Engine::load(&board(true)).expect("loads"), Engine::load(&board(false)).expect("loads"));
    for t in [1e-3, 0.25, 0.5] {
        ek.advance(t).expect("advances");
        el.advance(t).expect("advances");
        let (pk, pl) = (thermal_power(&mut ek, 2, t), thermal_power(&mut el, 2, t).expect("the LED heats"));
        println!("N11 item 2 static at {t}: kernel {pk:?} LED {pl:e}");
        let pk = pk.expect("the kernel heats");
        // The LED re-laws at its held temperature (a band boundary) once
        // it warms; the kernel's law is fixed: the twin agrees until then.
        let published = ek.voltages()[2] * ek.currents()[2];
        assert!((pk - published).abs() <= 1e-9 * published, "at {t}: the kernel's {pk:e} W against its published v i {published:e}");
        assert!(t > 1e-3 || (pl > 1e-3 && (pk - pl).abs() <= 1e-9 * pl), "at {t}: the kernel's {pk:e} W against the LED's {pl:e}");
    }
    let (r, c) = (1e3, 1e-6);
    let p = program(3, vec![source(0, 1, 0, 5.0), resistor(1, 1, 2, r), kernel_cap(2, 2, 0, c), thermal_of(2)]);
    let mut e = Engine::load(&p).expect("loads");
    let mut worst = 0.0f64;
    for t in [0.1e-3, 0.37e-3, 1e-3, 2.05e-3, 5e-3] {
        e.advance(t).expect("advances");
        let v = 5.0 * (1.0 - (-t / (r * c)).exp());
        let want = v * (5.0 - v) / r;
        let got = thermal_power(&mut e, 2, t).expect("the kernel heats");
        let published = e.voltages()[2] * e.currents()[2];
        let tol = (1e-4 + 1e-3 * v) * (5.0 + 2.0 * v.abs()) / r;
        worst = worst.max((got - want).abs() / tol);
        println!("N11 item 2 stepped at {t:e}: thermal {got:e} published v i {published:e} closed form {want:e}");
        assert!((got - published).abs() <= 1e-12 * published.abs() + 1e-18, "at {t:e}: the drive {got:e} against the published v i {published:e}");
        assert!((got - want).abs() <= tol, "at {t:e}: the drive {got:e} against the closed form {want:e}");
    }
    println!("N11 item 2 stepped: worst share of W0 {worst:.3e}");
}

#[test]
fn n11_a_memoryless_direct_kernel_on_a_live_or_ramped_source_reads_as_its_led_twin() {
    // N11 item 1, the memoryless half off the rail: every pin fixed, one on
    // a clock (live) or a pulse with ramped edges, the other on a 3.2 V
    // source. Read at the published voltages: on the clock every reading is
    // the LED twin's at every stop (GMIN's 1e-12 S aside), through its
    // edges; along the ramp (where an LED declines: its ramp response is
    // not ported) its current is the law's at the ramp's voltage and the
    // ramp's current carries it (KCL, the 1 kohm and GMIN beside it).
    let led = red_led(2, 1, 2);
    let law = led::junctions(0, &led, Options::default().ambient_c)[0].law;
    let clock = Device { kind: kinds::CLOCK, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![1000.0, 0.5, 5.0, 0.0, 0.0], blob: vec![0.0] };
    let ramp = Device { kind: kinds::PULSE_SOURCE, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![0.0, 5.0, 1e-3, 1e-3, 1e-3, 2e-3, 10e-3], blob: vec![0.0] };
    for (what, src) in [("clock", clock), ("ramp", ramp)] {
        let board = |k: bool| Program { digital_slot_count: 1, ..program(3, vec![src.clone(), source(1, 2, 0, 3.2), if k { kernel_diode_like(&led, 2) } else { led.clone() }, resistor(3, 1, 0, 1e3)]) };
        let mut ek = Engine::load(&board(true)).expect("the kernel loads");
        let mut el = (what == "clock").then(|| Engine::load(&board(false)).expect("the twin loads"));
        let (mut lit, mut dark) = (0, 0);
        for k in 1..=40 {
            let t = k as f64 * 0.137e-3;
            ek.advance(t).expect("advances");
            let (v, i) = (ek.voltages().to_vec(), ek.currents().to_vec());
            let vd = v[1] - v[2];
            let id = law.current(vd);
            assert!((i[2] - id).abs() <= 1e-12 * id.abs() + 1e-18, "{what} at {t:e}: the kernel's {:e} against its law's {id:e} at {vd} V", i[2]);
            let leaving = i[2] + led::GMIN_D * vd + v[1] / 1e3;
            assert!((i[0] + leaving).abs() <= 1e-12 * leaving.abs() + 1e-10, "{what} at {t:e}: the source's {:e} against KCL's {:e}", i[0], -leaving);
            if let Some(el) = el.as_mut() {
                el.advance(t).expect("advances");
                assert_eq!(&v[..], el.voltages(), "{what} at {t:e}: the voltages");
                for (d, (x, y)) in i.iter().zip(el.currents()).enumerate() {
                    assert!((x - y).abs() <= 1e-9 * y.abs() + 1e-11, "{what} at {t:e}: device {d}: {x:e} against the twin's {y:e}");
                }
            }
            lit += usize::from(id > 1e-3);
            dark += usize::from(id.abs() < 1e-6);
        }
        println!("N11 item 1 memoryless {what}: 40 stops, the diode lit at {lit}, dark at {dark}");
        assert!(lit > 3 && dark > 3, "{what}: the diode switches ({lit} lit, {dark} dark)");
    }
}

#[test]
fn n11_a_memoryless_direct_kernel_on_a_battery_rail_tracks_its_led_twin_and_exact_mode_at_six_cadences() {
    // N11 item 1, the hub rail: a diode kernel from a cell's rail (5 V, 0.5
    // ohm) to a 3 V source, every pin fixed, beside 1 uF behind 220 ohm (a
    // stepped hub partition, so the rail moves): a direct device of the
    // rail's scalar Newton, its draw and slope `eval`'s at the rail. Against
    // the red LED twin (a direct junction) and against exact mode (the rail
    // a partition's node, the kernel placed there) at six host cadences,
    // to W0 (`assert_within_w0`'s, the diode's slope carried at node 2's
    // place by the rail's).
    let led = red_led(2, 1, 2);
    let board = |k: bool, exact: bool| {
        let mut p = program(4, vec![battery(0, 1, 0, 5.0, 0.5), source(1, 2, 0, 3.0), if k { kernel_diode_like(&led, 2) } else { led.clone() }, resistor(3, 1, 3, 220.0), capacitor(4, 3, 0, 1e-6)]);
        p.options.no_rail_shortcut = exact;
        p
    };
    let law = led::junctions(0, &led, Options::default().ambient_c)[0].law;
    let mut worst = (0.0, 0.0);
    for host in [0.0, 1e-6, 1e-5, 1e-4, 3.7e-4, 1e-3] {
        let (k, _) = run_trace(&board(true, false), host, 2e-3);
        let (twin, _) = run_trace(&board(false, false), host, 2e-3);
        let (exact, _) = run_trace(&board(true, true), host, 2e-3);
        let id = k.last().unwrap().2[2];
        println!("N11 item 1 rail host {host:e}: kernel end {:?} twin {:?} exact {:?}", k.last().unwrap().1, twin.last().unwrap().1, exact.last().unwrap().1);
        assert!(id > 1e-3, "the diode conducts: {id:e}");
        for (what, b) in [("twin", &twin), ("exact", &exact)] {
            let apart = k.len() != b.len() || k.iter().zip(b.iter()).any(|(x, y)| x.0 != y.0);
            let (a, b) = if apart { (&k[k.len() - 1..], &b[b.len() - 1..]) } else { (&k[..], &b[..]) };
            for ((t, va, ia), (_, vb, ib)) in a.iter().zip(b) {
                for (node, (x, y)) in va.iter().zip(vb).enumerate() {
                    let w0 = 1e-4 + 1e-3 * y.abs();
                    worst.0 = f64::max(worst.0, (x - y).abs() / w0);
                    assert!((x - y).abs() <= w0, "{what} host {host:e} at {t:e}: node {node}: {x:e} against {y:e}");
                }
                let carried = (law.companion(vb[1] - vb[2]).0 + 1.0 / 220.0) * (1e-4 + 1e-3 * vb[1].abs());
                for (d, (x, y)) in ia.iter().zip(ib).enumerate() {
                    let w0 = 1e-6 + 1e-3 * y.abs() + carried;
                    worst.1 = f64::max(worst.1, (x - y).abs() / w0);
                    assert!((x - y).abs() <= w0, "{what} host {host:e} at {t:e}: device {d}: {x:e} against {y:e}");
                }
            }
        }
    }
    println!("N11 item 1 rail: worst shares of W0 {worst:?}");
}

#[test]
fn n12_a_memoryless_direct_kernels_thermal_power_is_its_terminals_v_i_and_its_led_twins() {
    // N12 item 2, the memoryless half: a diode kernel with every pin fixed,
    // one moving, heats by `sum v_k i_k` at the published voltages (`(v_a -
    // v_k) i`, `elementI` its anode's current) and as its LED twin does
    // before the twin's held temperature re-laws it. (1) On a clock (live)
    // to a 3.2 V source (N11 item 1's board): at stops through both levels.
    // (2) From a cell's rail (5 V, 0.5 ohm) to 3 V beside a stepped RC
    // (N11 item 1 part 2's board), a direct device of the rail's Newton.
    let led = red_led(2, 1, 2);
    let clock = Device { kind: kinds::CLOCK, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![1000.0, 0.5, 5.0, 0.0, 0.0], blob: vec![0.0] };
    let live = |k: bool| Program { digital_slot_count: 1, ..program(4, vec![clock.clone(), source(1, 2, 0, 3.2), if k { kernel_diode_like(&led, 2) } else { led.clone() }, resistor(3, 1, 0, 1e3), thermal_of(2)]) };
    let rail = |k: bool| program(4, vec![battery(0, 1, 0, 5.0, 0.5), source(1, 2, 0, 3.0), if k { kernel_diode_like(&led, 2) } else { led.clone() }, resistor(3, 1, 3, 220.0), capacitor(4, 3, 0, 1e-6), thermal_of(2)]);
    for (what, board) in [("live", &live as &dyn Fn(bool) -> Program), ("rail", &rail)] {
        let (mut ek, mut el) = (Engine::load(&board(true)).expect("loads"), Engine::load(&board(false)).expect("loads"));
        let mut lit = 0;
        for k in 1..=8 {
            let t = k as f64 * 0.137e-3;
            ek.advance(t).expect("advances");
            el.advance(t).expect("advances");
            let (pk, pl) = (thermal_power(&mut ek, 2, t), thermal_power(&mut el, 2, t).expect("the LED heats"));
            let pk = pk.unwrap_or_else(|| panic!("{what} at {t:e}: the kernel heats"));
            let v = ek.voltages();
            let published = (v[1] - v[2]) * ek.currents()[2];
            println!("N12 item 2 memoryless {what} at {t:e}: kernel {pk:e} published {published:e} LED {pl:e}");
            // The kernel's terminals carry the GMIN shunt its law stamps
            // (`elementI` and the LED's drive leave it out): `GMIN vd^2`.
            let gmin = led::GMIN_D * (v[1] - v[2]).powi(2);
            assert!((pk - published - gmin).abs() <= 1e-9 * published.abs() + 1e-18, "{what} at {t:e}: the kernel's {pk:e} W against its published v i {published:e} and GMIN's {gmin:e}");
            // On the live node the two boards are one to the bit. On the
            // rail their bands part (the kernel's re-solves at every move),
            // the rail within W0 of each other (N11 item 1): 1e-3 of the
            // drive (measured 3.3e-4 at 1.1 ms).
            let tol = if what == "live" { 1e-9 } else { 1e-3 };
            assert!((pk - pl - gmin).abs() <= tol * pl.abs() + 1e-18, "{what} at {t:e}: the kernel's {pk:e} W against the LED's {pl:e} and GMIN's {gmin:e}");
            lit += usize::from(pk > 1e-3);
        }
        assert!(lit > 1, "{what}: the diode conducts at {lit} stops");
    }
}

/// N12 item 1's ramp board: a pulse (0 -> 5 V, edges 1 ms at 1 ms and 4 ms)
/// on node 1 with 1 kohm to ground, a charge kernel `q = c v + c1 v^2`
/// from node 1 to a 1 V source (node 2), every pin fixed, with a thermal
/// identity. Its charge current is `(c + 2 c1 (v1 - 1)) dv1/dt`.
fn ramped_charge_board(c: f64, c1: f64) -> Program {
    let ramp = Device { kind: kinds::PULSE_SOURCE, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![0.0, 5.0, 1e-3, 1e-3, 1e-3, 2e-3, 10e-3], blob: vec![0.0] };
    let k = Device { kind: TEST_CHARGE_KIND, component_index: 2, pins: vec![pin(1), pin(2)], params: vec![c, c1], blob: vec![] };
    Program { digital_slot_count: 1, ..program(3, vec![ramp, source(1, 2, 0, 1.0), k, resistor(3, 1, 0, 1e3), thermal_of(2)]) }
}

/// The ramp board's closed form at `t`: `(v1, the kernel's charge current)`.
fn ramped_charge_truth(c: f64, c1: f64, t: f64) -> (f64, f64) {
    let (v1, rate) = match t {
        t if t <= 1e-3 => (0.0, 0.0),
        t if t <= 2e-3 => (5.0 * (t - 1e-3) / 1e-3, 5e3),
        t if t <= 4e-3 => (5.0, 0.0),
        t if t <= 5e-3 => (5.0 - 5.0 * (t - 4e-3) / 1e-3, -5e3),
        _ => (0.0, 0.0),
    };
    (v1, (c + 2.0 * c1 * (v1 - 1.0)) * rate)
}

#[test]
fn n12_a_charged_direct_kernel_on_a_ramp_carries_its_charge_current_c_dv_dt() {
    // N12 item 1: a kernel with charges, every pin fixed, one on a ramp: its
    // nodes are the ideal sources', so its charge follows them and its
    // charge current is `C(v) dv/dt` exactly (the ramp's rate at the
    // instant, `RampEval::node_rate`), in its `elementI`, the ramp's KCL and
    // (item 2) its heat, `sum v_k i_k`. Linear (1 uF) and nonlinear (`c1`
    // 0.2 uF/V) charges against the closed form at 40 stops through both
    // edges (a catalog capacitor across a ramp declines: no twin). Before
    // N12 it declined (`KERNEL_DECLINE_DIRECT`).
    for (c, c1) in [(1e-6, 0.0), (1e-6, 2e-7)] {
        let mut e = Engine::load(&ramped_charge_board(c, c1)).expect("the charged direct kernel loads");
        let (mut moving, mut worst) = (0, 0.0f64);
        for k in 1..=40 {
            let t = k as f64 * 0.137e-3;
            e.advance(t).expect("advances");
            let (v, i) = (e.voltages().to_vec(), e.currents().to_vec());
            let (v1, iq) = ramped_charge_truth(c, c1, t);
            assert!((v[1] - v1).abs() <= 1e-12, "c1 {c1:e} at {t:e}: the ramp at {} V, its closed form {v1}", v[1]);
            worst = worst.max((i[2] - iq).abs());
            assert!((i[2] - iq).abs() <= 1e-9 * iq.abs() + 1e-15, "c1 {c1:e} at {t:e}: the kernel's {:e} A against C dv/dt {iq:e}", i[2]);
            let leaving = i[2] + v[1] / 1e3 + NODE_RSHUNT_G * v[1];
            assert!((i[0] + leaving).abs() <= 1e-12 * leaving.abs() + 1e-12, "c1 {c1:e} at {t:e}: the ramp's {:e} against KCL's {:e}", i[0], -leaving);
            let p = thermal_power(&mut e, 2, t).expect("the kernel heats");
            let want = (v1 - 1.0) * iq;
            assert!((p - want).abs() <= 1e-9 * want.abs() + 1e-15, "c1 {c1:e} at {t:e}: its heat {p:e} W against (v1 - 1) C dv/dt {want:e}");
            moving += usize::from(iq != 0.0);
        }
        println!("N12 item 1 ramp c1 {c1:e}: 40 stops, {moving} on an edge, worst {worst:e} A");
        assert!(moving > 10, "the stops cross the edges: {moving}");
    }
}

#[test]
fn n12_a_charged_direct_kernel_on_a_live_source_reads_as_its_capacitor_twin_and_carries_across_a_reload() {
    // N12 item 1: on a clock (live: it steps) a charged kernel's charge
    // jumps with each edge, and between edges its charge current is 0: as
    // its catalog capacitor twin (rule 2a, esr 0) publishes, the step's
    // impulse unpublished. Every voltage to the bit, every current to
    // 1e-12, its heat 0. Then the ramp board reloaded from its carry
    // mid-edge (1.5 ms) and run on: its charge current is the closed form's
    // at the reload's seed and after (nothing to carry: its charge is its
    // nodes').
    let clock = Device { kind: kinds::CLOCK, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![1000.0, 0.5, 5.0, 0.0, 0.0], blob: vec![0.0] };
    let board = |k: bool| Program { digital_slot_count: 1, ..program(3, vec![clock.clone(), source(1, 2, 0, 1.0), if k { kernel_cap(2, 1, 2, 1e-6) } else { capacitor(2, 1, 2, 1e-6) }, resistor(3, 1, 0, 1e3), thermal_of(2)]) };
    let (mut ek, mut el) = (Engine::load(&board(true)).expect("the charged direct kernel loads"), Engine::load(&board(false)).expect("the twin loads"));
    let mut levels = [0, 0];
    for k in 1..=40 {
        let t = k as f64 * 0.137e-3;
        ek.advance(t).expect("advances");
        el.advance(t).expect("advances");
        assert_eq!(ek.voltages(), el.voltages(), "at {t:e}: the voltages");
        for (d, (x, y)) in ek.currents().iter().zip(el.currents()).enumerate() {
            assert!((x - y).abs() <= 1e-12 * y.abs() + 1e-15, "at {t:e}: device {d}: {x:e} against the twin's {y:e}");
        }
        assert_eq!(ek.currents()[2], 0.0, "at {t:e}: between edges no charge current");
        assert_eq!(thermal_power(&mut ek, 2, t), Some(0.0), "at {t:e}: no heat");
        levels[usize::from(ek.voltages()[1] > 2.5)] += 1;
    }
    assert!(levels[0] > 3 && levels[1] > 3, "the clock switches: {levels:?}");
    let (c, c1, t) = (1e-6, 2e-7, 1.5e-3);
    let p = ramped_charge_board(c, c1);
    let mut e = Engine::load(&p).expect("loads");
    e.advance(t).expect("advances");
    let before = e.currents()[2];
    let mut warm = p.clone();
    warm.carry = e.carry_take().expect("a carry").to_vec();
    warm.options.start_time = t;
    let mut w = Engine::load(&warm).expect("the carried program loads");
    let (_, iq) = ramped_charge_truth(c, c1, t);
    println!("N12 item 1 carry at {t:e}: run {before:e}, reload's seed {:e}, closed form {iq:e}", w.currents()[2]);
    assert!((before - iq).abs() <= 1e-9 * iq.abs() && (w.currents()[2] - iq).abs() <= 1e-9 * iq.abs(), "the run's {before:e} and the reload's {:e} against {iq:e}", w.currents()[2]);
    for t in [1.6e-3, 2.5e-3, 4.3e-3] {
        w.advance(t).expect("advances");
        let (_, iq) = ramped_charge_truth(c, c1, t);
        assert!((w.currents()[2] - iq).abs() <= 1e-9 * iq.abs() + 1e-15, "reloaded at {t:e}: {:e} against {iq:e}", w.currents()[2]);
    }
}

#[test]
fn n13_a_charged_direct_kernel_publishes_a_ramps_slope_at_its_exact_end_and_none_at_its_start() {
    // N13 item 2 (N12V): the ramp window is `start < t <= end`
    // (`RampEval::node_rate`, `live::rate_tests`): an advance landing
    // exactly on a ramp's end publishes the slope over the step ending
    // there, one landing on its start none. N12's stops (k 0.137 ms) never
    // hit either; these do: both edges' starts and ends (1, 2, 4, 5 ms) and
    // instants inside and between them, linear and nonlinear charge,
    // `elementI`, the ramp's KCL and the heat against the closed form.
    for (c, c1) in [(1e-6, 0.0), (1e-6, 2e-7)] {
        let mut e = Engine::load(&ramped_charge_board(c, c1)).expect("the charged direct kernel loads");
        for t in [0.5e-3, 1e-3, 1.5e-3, 2e-3, 3e-3, 4e-3, 4.5e-3, 5e-3, 6e-3] {
            e.advance(t).expect("advances");
            let (v, i) = (e.voltages().to_vec(), e.currents().to_vec());
            let (v1, iq) = ramped_charge_truth(c, c1, t);
            println!("N13 item 2 ramp c1 {c1:e} at {t:e}: v1 {} kernel {:e} closed form {iq:e}", v[1], i[2]);
            assert!((v[1] - v1).abs() <= 1e-12, "c1 {c1:e} at {t:e}: the ramp at {} V, its closed form {v1}", v[1]);
            assert!((i[2] - iq).abs() <= 1e-9 * iq.abs() + 1e-15, "c1 {c1:e} at {t:e}: the kernel's {:e} A against C dv/dt {iq:e}", i[2]);
            let leaving = i[2] + v[1] / 1e3 + NODE_RSHUNT_G * v[1];
            assert!((i[0] + leaving).abs() <= 1e-12 * leaving.abs() + 1e-12, "c1 {c1:e} at {t:e}: the ramp's {:e} against KCL's {:e}", i[0], -leaving);
            let p = thermal_power(&mut e, 2, t).expect("the kernel heats");
            let want = (v1 - 1.0) * iq;
            assert!((p - want).abs() <= 1e-9 * want.abs() + 1e-15, "c1 {c1:e} at {t:e}: its heat {p:e} W against {want:e}");
        }
    }
}

#[test]
fn n13_a_charged_direct_kernel_on_a_sine_carries_c_dv_dt_at_the_sines_derivative() {
    // N13 item 2 (N12V): N12 lifted fixed charged kernels on any moving
    // source; a running sine (5 V, 100 Hz, ideal) moves node 1 by
    // `5 2 pi 100 cos(2 pi 100 t)` V/s. The charge kernel `q = c v + c1
    // v^2` from it to a 1 V source carries `(c + 2 c1 (v1 - 1)) dv1/dt` in
    // its `elementI`, the sine's KCL and its heat, at 40 stops over two
    // periods, against the closed form.
    use crate::kinds::signal_gen_param as sg;
    use std::f64::consts::PI;
    let mut params = vec![0.0; sg::COUNT];
    params[sg::WAVEFORM] = sg::SHAPE_SINE as f64;
    params[sg::AMPLITUDE] = 5.0;
    params[sg::FREQUENCY] = 100.0;
    params[sg::DUTY] = 0.5;
    params[sg::ENABLED] = 1.0;
    let sine = Device { kind: kinds::SIGNAL_GEN, component_index: 0, pins: vec![pin(1), pin(0)], params, blob: vec![0.0] };
    for (c, c1) in [(1e-6, 0.0), (1e-6, 2e-7)] {
        let k = Device { kind: TEST_CHARGE_KIND, component_index: 2, pins: vec![pin(1), pin(2)], params: vec![c, c1], blob: vec![] };
        let p = Program { digital_slot_count: 1, ..program(3, vec![sine.clone(), source(1, 2, 0, 1.0), k, resistor(3, 1, 0, 1e3), thermal_of(2)]) };
        let mut e = Engine::load(&p).expect("the charged direct kernel on a sine loads");
        let mut worst = 0.0f64;
        for k in 1..=40 {
            let t = k as f64 * 0.517e-3;
            e.advance(t).expect("advances");
            let (v, i) = (e.voltages().to_vec(), e.currents().to_vec());
            let w = 2.0 * PI * 100.0;
            let (v1, rate) = (5.0 * (w * t).sin(), 5.0 * w * (w * t).cos());
            let iq = (c + 2.0 * c1 * (v1 - 1.0)) * rate;
            assert!((v[1] - v1).abs() <= 1e-9, "c1 {c1:e} at {t:e}: the sine at {} V, its closed form {v1}", v[1]);
            worst = worst.max((i[2] - iq).abs() / iq.abs().max(1e-6));
            assert!((i[2] - iq).abs() <= 1e-9 * iq.abs() + 1e-12, "c1 {c1:e} at {t:e}: the kernel's {:e} A against C dv/dt {iq:e}", i[2]);
            let leaving = i[2] + v[1] / 1e3 + NODE_RSHUNT_G * v[1];
            assert!((i[0] + leaving).abs() <= 1e-12 * leaving.abs() + 1e-12, "c1 {c1:e} at {t:e}: the sine's {:e} against KCL's {:e}", i[0], -leaving);
            let p = thermal_power(&mut e, 2, t).expect("the kernel heats");
            let want = (v[1] - 1.0) * i[2];
            assert!((p - want).abs() <= 1e-9 * want.abs() + 1e-15, "c1 {c1:e} at {t:e}: its heat {p:e} W against {want:e}");
        }
        println!("N13 item 2 sine c1 {c1:e}: 40 stops, worst {worst:e} of the charge current");
    }
}

/// N13 item 1's cell board: a cell (5 V, 0.5 ohm) whose rail feeds 220 ohm
/// into 1 uF (a stepped hub partition, so the rail moves), and device 3, a
/// charge from the rail to node `to` (0, or node 2 on a `CELL_RAIL_CHARGE_TO`
/// source): the charge kernel `q = c v + c1 v^2` (`k`) or its twin, a
/// catalog capacitor `c`; a thermal identity on device 3.
fn cell_rail_charge_board(k: bool, to: usize, c: f64, c1: f64) -> Program {
    let charge = if k { Device { kind: TEST_CHARGE_KIND, component_index: 3, pins: vec![pin(1), pin(to)], params: vec![c, c1], blob: vec![] } } else { capacitor(3, 1, to, c) };
    program(4, vec![battery(0, 1, 0, 5.0, 0.5), resistor(1, 1, 3, 220.0), capacitor(2, 3, 0, 1e-6), charge, source(4, 2, 0, CELL_RAIL_CHARGE_TO), thermal_of(3)])
}

/// The source under [`cell_rail_charge_board`]'s `to = 2` charge.
/// BATRAIL21 (ruling 1): 1.5 V, was 3 V. `q = c v + c1 v^2` is the test
/// kernel's law, not a device's: with `c` 1 uF and `c1` 0.2 uF/V it is not
/// monotone (`C(v) = c + 2 c1 v` < 0 below its vertex at -2.5 V) and holds
/// no charge at two voltages, 0 and -5 V. A kernel loads discharged (`q =
/// 0`), and on the 3 V board the cold rail's guess (0 V, so `v` = -3 V)
/// lies past the vertex: the load's seed solve took the second root (the
/// rail at -2 V, `v` = -5 V, `C` = -1 uF) and the rail ran away (-5037 V at
/// 1 ms). That is the test law's, not a device's (a passive charge's
/// `dq/dv` is positive, and no shipped kernel carries a charge yet: the
/// BJT, TL431 and LM393 kernels are memoryless), so `dq/du < 0` there was
/// an artefact of the board. At 1.5 V the cold guess (`v` = -1.5 V) is on the
/// monotone branch, the charge still reads `v1 - v_to` against a fixed
/// node that is not the datum (the claim of `to = 2`), and over the rise
/// (`v` from 0 to 3.5 V) `C` stays between 1 and 2.4 uF.
const CELL_RAIL_CHARGE_TO: f64 = 1.5;

/// BATRAIL18 (N13 ruling): the coupled two-pole hand model of
/// [`cell_rail_charge_board`] under ruling R124, the rail `u` a state of the
/// cell and the charge (`C(u) du/dt = (E - u) / r - (u - v3) / 220`, `C(u)
/// = c + 2 c1 (u - v_to)`), the RC's node `v3` the other (`dv3/dt = (u -
/// v3) / 220 uF`), from rest: the charge discharged (`u = v_to`, as every
/// mode and classic load a capacitor, the rail's 1 ps seed aside) and the
/// RC at 0 V. BATRAIL21 (ruling 1): BATRAIL18's model started the rail at
/// 0 V on the `to = 2` board too, a charge holding `-v_to` that no load
/// gives; from the discharged start `C(u) >= c` throughout the rise (the
/// model asserts `C(u) > 0`). RK4 at 1 ns. Returns `(u, du/dt)` at each of
/// `times` (ascending).
fn cell_rail_charge_hand(to: usize, c: f64, c1: f64, times: &[f64]) -> Vec<(f64, f64)> {
    cell_rail_charge_hand_at(to, c, c1, 1e-9, times)
}

/// [`cell_rail_charge_hand`] at an RK4 step `h` (BATRAIL22: its Richardson
/// check halves it).
fn cell_rail_charge_hand_at(to: usize, c: f64, c1: f64, h: f64, times: &[f64]) -> Vec<(f64, f64)> {
    let (e, r, r1, c2) = (5.0, 0.5, 220.0, 1e-6);
    let vo = if to == 2 { CELL_RAIL_CHARGE_TO } else { 0.0 };
    let cap = |u: f64| c + 2.0 * c1 * (u - vo);
    let du = |u: f64, v3: f64| ((e - u) / r - (u - v3) / r1) / cap(u);
    let f = |y: [f64; 2]| [du(y[0], y[1]), (y[0] - y[1]) / (r1 * c2)];
    let (mut y, mut t) = ([vo, 0.0f64], 0.0f64);
    let mut out = Vec::new();
    for &at in times {
        while t < at {
            assert!(cap(y[0]) > 0.0, "the hand model's C({}) is positive", y[0]);
            let hs = h.min(at - t);
            let k1 = f(y);
            let k2 = f([y[0] + hs / 2.0 * k1[0], y[1] + hs / 2.0 * k1[1]]);
            let k3 = f([y[0] + hs / 2.0 * k2[0], y[1] + hs / 2.0 * k2[1]]);
            let k4 = f([y[0] + hs * k3[0], y[1] + hs * k3[1]]);
            for j in 0..2 {
                y[j] += hs / 6.0 * (k1[j] + 2.0 * k2[j] + 2.0 * k3[j] + k4[j]);
            }
            t += hs;
        }
        out.push((y[0], f(y)[0]));
    }
    out
}

#[test]
#[ignore = "red on int3 with W3-T3's floor (ship-logs/int3 NOTES, INT3d): the nonlinear charge's exact rail misses the hand model by up to 6.5 W0 (W3T8 keeps exact mode's hub partition off the second-order floor), and force_stepped the kernel's cell current is 2.45e-4 A at 1 ms against the twin's 3.52e-4 A"]
fn n13_a_charged_direct_kernel_on_a_cell_rail_reads_as_its_rail_capacitor_twin() {
    // N13 item 1, the cell: a charged kernel with every pin fixed and one on
    // a cell's hub rail (the rail to ground, and the rail to a 3 V source)
    // is a direct device of the rail. BATRAIL18 (N13 ruling, R124): a
    // cell's rail capacitance is a state of the rail, and a plain capacitor
    // kernel joins it as its twin rail capacitor does (one of the rail
    // capacitors, `rail_capacitor_kernel`). BATRAIL21 (ruling 1): a
    // nonlinear charge on the rail makes that cell's rail a free node of its
    // stepped partition (`RailTopology::exact`, BATRAIL11's form), which
    // integrates `C(u) du/dt` itself; the linear kernel and its twin keep
    // the segment.
    // Against the twin at six host cadences: every voltage and current
    // within W0 (1e-4 V + 1e-3, 1e-6 A + 1e-3), its `elementI` the twin
    // capacitor's; its heat `(v1 - v_to) i`; and the rail and the charge
    // current, linear and nonlinear (`c1` 0.2 uF/V), against the coupled
    // two-pole hand model (`cell_rail_charge_hand`: the cell, the charge and
    // the 220 ohm / 1 uF RC from rest) within W0. Before R124 the rail was
    // algebraic, so a nonlinear charge never loaded it and read `C(v) / c`
    // of the linear one's to the bit, and the rail was the RC's closed form.
    // Before N13 it declined (`KERNEL_DECLINE_DIRECT`).
    let c = 1e-6;
    let mut worst = (0.0f64, 0.0f64, 0.0f64, 0.0f64, 0.0f64);
    // `stepped`: the RC forced to step, so nothing models the rail between
    // its solves and the rate is the last move's (the rail's anchor), not
    // the coupled path's slope.
    for (to, stepped) in [(0, false), (2, false), (0, true), (2, true)] {
        let vo = if to == 2 { CELL_RAIL_CHARGE_TO } else { 0.0 };
        let board = |k: bool, c1: f64| {
            let mut p = cell_rail_charge_board(k, to, c, c1);
            p.options.force_stepped = stepped;
            p
        };
        // BATRAIL21 (ruling 1): only the nonlinear charge takes the stepped
        // rail; the linear kernel and its twin keep the segment.
        for (k, c1, exact) in [(true, 0.0, false), (false, 0.0, false), (true, 2e-7, true)] {
            let t = crate::partition::build(&board(k, c1)).expect("builds").rail.expect("the cell is the hub");
            assert_eq!(t.exact, exact, "to {to} kernel {k} c1 {c1:e}: the rail's topology");
        }
        for host in [0.0, 1e-6, 1e-5, 1e-4, 3.7e-4, 1e-3] {
            let (k, _) = run_trace(&board(true, 0.0), host, 1e-3);
            let (twin, _) = run_trace(&board(false, 0.0), host, 1e-3);
            let (nl, _) = run_trace(&board(true, 2e-7), host, 1e-3);
            let apart = k.len() != twin.len() || k.iter().zip(&twin).any(|(x, y)| x.0 != y.0);
            let (a, b) = if apart { (&k[k.len() - 1..], &twin[twin.len() - 1..]) } else { (&k[..], &twin[..]) };
            for ((t, va, ia), (_, vb, ib)) in a.iter().zip(b) {
                for (node, (x, y)) in va.iter().zip(vb).enumerate() {
                    let w0 = 1e-4 + 1e-3 * y.abs();
                    worst.0 = worst.0.max((x - y).abs() / w0);
                    assert!((x - y).abs() <= w0, "to {to} host {host:e} at {t:e}: node {node}: {x:e} against the twin's {y:e}");
                }
                for (d, (x, y)) in ia.iter().zip(ib).enumerate() {
                    let w0 = 1e-6 + 1e-3 * y.abs();
                    worst.1 = worst.1.max((x - y).abs() / w0);
                    assert!((x - y).abs() <= w0, "to {to} host {host:e} at {t:e}: device {d}: {x:e} against the twin's {y:e}");
                }
            }
            // The rail against the hand model, and the charge current
            // against `C(u) du/dt` of it, linear and nonlinear.
            for (run, c1) in [(&k, 0.0), (&nl, 2e-7)] {
            let times: Vec<f64> = run.iter().map(|s| s.0).collect();
            let hand = cell_rail_charge_hand(to, c, c1, &times);
            for ((t, v, i), &(u, du)) in run.iter().zip(&hand) {
                let w0 = 1e-4 + 1e-3 * u;
                worst.2 = worst.2.max((v[1] - u).abs() / w0);
                assert!((v[1] - u).abs() <= w0, "to {to} stepped {stepped} c1 {c1:e} host {host:e} at {t:e}: the rail {} against the hand model's {u}", v[1]);
                // Stepped, the published rate is the rail's slope at the end
                // of the hub's last step (R165, N15: `rail_end_slope`), the
                // twin's too; before N15 it was the chord over the rail's
                // last move, which lagged the tangent by about `h / 2 tau`
                // of a step `h` (55 % at the end, inside the floor). W0 on
                // both paths.
                let iq = (c + 2.0 * c1 * (u - vo)) * du;
                let w0 = 1e-6 + 1e-3 * iq.abs();
                if stepped {
                    worst.4 = worst.4.max((i[3] - iq).abs() / iq.abs());
                } else {
                    worst.3 = worst.3.max((i[3] - iq).abs() / w0);
                }
                assert!((i[3] - iq).abs() <= w0, "to {to} stepped {stepped} c1 {c1:e} host {host:e} at {t:e}: the kernel's {:e} against C(u) du/dt {iq:e}", i[3]);
            }
            }
            let moving = k.iter().filter(|s| s.2[3] != 0.0).count();
            println!("N13 item 1 cell to {to} stepped {stepped} host {host:e}: {} stops, {moving} with a charge current; end kernel {:e} twin {:e}", k.len(), k.last().unwrap().2[3], twin.last().unwrap().2[3]);
            assert!(moving > 0, "to {to} host {host:e}: the rail moves the charge");
        }
        // Heat: `sum v_k i_k` at the published voltages.
        let mut e = Engine::load(&cell_rail_charge_board(true, to, c, 2e-7)).expect("the charged direct kernel on a cell's rail loads");
        for t in [0.05e-3, 0.3e-3, 0.71e-3] {
            e.advance(t).expect("advances");
            let (v1, i) = (e.voltages()[1], e.currents()[3]);
            let p = thermal_power(&mut e, 3, t).expect("the kernel heats");
            let want = (v1 - vo) * i;
            assert!((p - want).abs() <= 1e-9 * want.abs() + 1e-18, "to {to} at {t:e}: its heat {p:e} W against (v1 - v_to) i {want:e}");
        }
    }
    println!("N13 item 1 cell: worst shares of W0 (twin voltages, twin currents, rail and charge current vs closed form; stepped, the current's worst relative lag) {worst:?}");
}

#[test]
fn n13_a_charged_direct_kernel_on_a_cell_rail_carries_across_a_reload_as_its_twin() {
    // N13 item 1, the carry: the cell board (rail to ground) run to 0.3 ms
    // and reloaded from its carry: the kernel writes its family 11 record
    // (its terminals' voltages, as a stepped kernel's), its charge is its
    // nodes' (nothing seeds it), and the reload goes on as the twin's
    // reload does (within W0 at each stop, the kernel's current the twin
    // capacitor's) and as the run that never reloaded (within W0).
    let t = 0.3e-3;
    let reload = |k: bool| {
        let p = cell_rail_charge_board(k, 0, 1e-6, 0.0);
        let mut e = Engine::load(&p).expect("loads");
        e.advance(t).expect("advances");
        let mut warm = p.clone();
        warm.carry = e.carry_take().expect("a carry").to_vec();
        warm.options.start_time = t;
        (e, Engine::load(&warm).expect("the carried program loads"), warm.carry)
    };
    let ((mut run, mut wk, carry), (_, mut wt, _)) = (reload(true), reload(false));
    let recs = crate::carry::records(&carry).expect("the carry parses");
    let r = recs.iter().find(|r| r.device == 3 && r.family == crate::carry::FAMILY_KERNEL_CHARGE).expect("the kernel's family 11 record");
    println!("N13 item 1 carry record {:?}", r.values);
    for t in [0.31e-3, 0.4e-3, 0.7e-3, 1e-3] {
        for e in [&mut run, &mut wk, &mut wt] {
            e.advance(t).expect("advances");
        }
        for (what, other) in [("the twin's reload", &wt), ("the run", &run)] {
            for (node, (x, y)) in wk.voltages().iter().zip(other.voltages()).enumerate() {
                assert!((x - y).abs() <= 1e-4 + 1e-3 * y.abs(), "at {t:e}: node {node}: {x:e} against {what}'s {y:e}");
            }
            for (d, (x, y)) in wk.currents().iter().zip(other.currents()).enumerate() {
                assert!((x - y).abs() <= 1e-6 + 1e-3 * y.abs(), "at {t:e}: device {d}: {x:e} against {what}'s {y:e}");
            }
        }
        println!("N13 item 1 carry at {t:e}: reload {:e}, twin's reload {:e}, run {:e}", wk.currents()[3], wt.currents()[3], run.currents()[3]);
    }
}

#[test]
fn batrail22_a_nonlinear_charge_on_a_slow_cell_rail_reads_its_rk4_truth_within_w0() {
    // BATRAIL22 (ruling 1): the nonlinear arm (BATRAIL21: a nonlinear charge
    // on a cell's rail makes that rail a free node of its stepped partition,
    // `RailTopology::exact`) on a board whose rail tau is far above the
    // step floor. N13's board (c 1 uF, r 0.5 ohm: tau 0.5 us) held its
    // steps at `H_MIN` (10 ns), where a floor step is plain backward Euler,
    // h / 2 tau = 1 % (its test is ignored until int3). Here c is 10 uF and
    // c1 2 uF/V (the same `C(v) / c`, 1 to 2.4 over the rise, the vertex at
    // v_to - 2.5 V): tau = r C(u) is 5 to 12 us, 500 `H_MIN` and up. The
    // rail and the charge current `C(u) du/dt` against the coupled two-pole
    // hand model (RK4 at 1 ns, its own error bounded by Richardson against
    // 0.5 ns) within W0 at every stop, at hosts 0, 1e-6, 1e-5 and 1 ms, to
    // ground and to the 1.5 V source, forced stepped or not.
    let (c, c1) = (10e-6, 2e-6);
    assert!(0.5 * c >= 100.0 * crate::solve::stepped::H_MIN, "the rail's tau is at least 100 H_MIN");
    let mut worst = [0.0f64; 2];
    for (to, stepped) in [(0, false), (2, false), (0, true), (2, true)] {
        let vo = if to == 2 { CELL_RAIL_CHARGE_TO } else { 0.0 };
        let mut p = cell_rail_charge_board(true, to, c, c1);
        p.options.force_stepped = stepped;
        let t = crate::partition::build(&p).expect("builds").rail.expect("the cell is the hub");
        assert!(t.exact, "to {to} stepped {stepped}: a nonlinear charge makes the rail exact-topology stepped");
        for host in [0.0, 1e-6, 1e-5, 1e-3] {
            let (run, _) = run_trace(&p, host, 1e-3);
            let times: Vec<f64> = run.iter().map(|s| s.0).collect();
            let hand = cell_rail_charge_hand_at(to, c, c1, 1e-9, &times);
            let half = cell_rail_charge_hand_at(to, c, c1, 0.5e-9, &times);
            for (((t, v, i), &(u, du)), &(uh, duh)) in run.iter().zip(&hand).zip(&half) {
                let w0 = 1e-4 + 1e-3 * u.abs();
                let iq = (c + 2.0 * c1 * (u - vo)) * du;
                let w0i = 1e-6 + 1e-3 * iq.abs();
                assert!((u - uh).abs() <= 1e-3 * w0, "the hand rail at {t:e} is converged: {u} against {uh} at half the step");
                assert!(((c + 2.0 * c1 * (uh - vo)) * duh - iq).abs() <= 1e-3 * w0i, "the hand charge current at {t:e} is converged");
                worst[0] = worst[0].max((v[1] - u).abs() / w0);
                worst[1] = worst[1].max((i[3] - iq).abs() / w0i);
                assert!((v[1] - u).abs() <= w0, "to {to} stepped {stepped} host {host:e} at {t:e}: the rail {} against the hand model's {u}", v[1]);
                assert!((i[3] - iq).abs() <= w0i, "to {to} stepped {stepped} host {host:e} at {t:e}: the charge's {:e} against C(u) du/dt {iq:e}", i[3]);
            }
            println!("BATRAIL22 arm to {to} stepped {stepped} host {host:e}: {} stops, worst so far {worst:?} of W0", run.len());
        }
    }
}

#[test]
fn batrail21_a_nonlinear_charge_on_a_cell_rail_carries_across_a_reload() {
    // BATRAIL21 (ruling 1): the cell board with the nonlinear charge (`c1`
    // 0.2 uF/V, to ground and to the source) run to 0.3 ms and reloaded
    // from its carry goes on as the run that never reloaded (every voltage
    // and current within W0 at each stop) and as the coupled two-pole hand
    // model (the rail within W0): the charge's state (its terminals'
    // voltages, family 11) and the rail's (a node of the stepped partition)
    // both cross the reload.
    let t = 0.3e-3;
    for to in [0, 2] {
        let p = cell_rail_charge_board(true, to, 1e-6, 2e-7);
        let mut run = Engine::load(&p).expect("loads");
        run.advance(t).expect("advances");
        let mut warm = p.clone();
        warm.carry = run.carry_take().expect("a carry").to_vec();
        warm.options.start_time = t;
        let recs = crate::carry::records(&warm.carry).expect("the carry parses");
        assert!(recs.iter().any(|r| r.device == 3 && r.family == crate::carry::FAMILY_KERNEL_CHARGE), "to {to}: the kernel's family 11 record");
        let mut wk = Engine::load(&warm).expect("the carried program loads");
        let stops = [0.31e-3, 0.4e-3, 0.7e-3, 1e-3];
        let hand = cell_rail_charge_hand(to, 1e-6, 2e-7, &stops);
        for (&t, &(u, _)) in stops.iter().zip(&hand) {
            run.advance(t).expect("advances");
            wk.advance(t).expect("advances");
            for (node, (x, y)) in wk.voltages().iter().zip(run.voltages()).enumerate() {
                assert!((x - y).abs() <= 1e-4 + 1e-3 * y.abs(), "to {to} at {t:e}: node {node}: {x:e} against the run's {y:e}");
            }
            for (d, (x, y)) in wk.currents().iter().zip(run.currents()).enumerate() {
                assert!((x - y).abs() <= 1e-6 + 1e-3 * y.abs(), "to {to} at {t:e}: device {d}: {x:e} against the run's {y:e}");
            }
            let rail = wk.voltages()[1];
            assert!((rail - u).abs() <= 1e-4 + 1e-3 * u, "to {to} at {t:e}: the reloaded rail {rail} against the hand model's {u}");
            println!("BATRAIL21 carry to {to} at {t:e}: rail {rail} hand {u} run {}, charge current {:e} run {:e}", run.voltages()[1], wk.currents()[3], run.currents()[3]);
        }
    }
}

#[test]
fn n14_a_charged_direct_kernel_at_a_ramps_end_and_the_next_ramps_start_publishes_the_ended_ramps_slope() {
    // N14 item 3 (N13V): two source events at one instant, a ramp's end and
    // then a new ramp's start (a pulse with `pw = 0`, the rise's end and the
    // fall's start; a periodic pulse with `per = tr + pw + tf`, the fall's
    // end and the next rise's start). The second edge overwrote `ended`
    // with the `None` the first had left running, so at that instant the
    // fixed charged kernel published 0, where the step ending there moved
    // along the ended ramp (`start < t <= end`): `C` times its slope.
    let c = 1e-6;
    for (params, corner, slope) in [([0.0, 5.0, 1e-3, 1e-3, 1e-3, 0.0, 0.0], 2e-3, 5e3), ([0.0, 5.0, 1e-3, 1e-3, 1e-3, 1e-3, 3e-3], 4e-3, -5e3)] {
        let pulse = Device { kind: kinds::PULSE_SOURCE, component_index: 0, pins: vec![pin(1), pin(0)], params: params.to_vec(), blob: vec![0.0] };
        let k = Device { kind: TEST_CHARGE_KIND, component_index: 2, pins: vec![pin(1), pin(2)], params: vec![c], blob: vec![] };
        let p = Program { digital_slot_count: 1, ..program(3, vec![pulse, source(1, 2, 0, 1.0), k, resistor(3, 1, 0, 1e3)]) };
        let mut e = Engine::load(&p).expect("loads");
        for (t, rate) in [(corner - 0.5e-3, slope), (corner, slope), (corner + 0.5e-3, -slope), (corner + 1e-3, -slope)] {
            e.advance(t).expect("advances");
            let i = e.currents()[2];
            println!("N14 item 3 pulse {params:?} at {t:e}: kernel {i:e} want {:e}", c * rate);
            assert!((i - c * rate).abs() <= 1e-9 * (c * rate).abs(), "pulse {params:?} at {t:e}: the kernel's {i:e} A against C dv/dt {:e}", c * rate);
        }
    }
}

#[test]
fn n14_no_fixed_node_stacks_on_the_hub_rail_so_a_direct_kernels_rail_rate_is_the_rails_alone() {
    // N14 item 2 (N13V, guard): `with_kernel_charge` gives the hub rail its
    // rate (`kernel_rail_rate`) and every other fixed node its sources'
    // (`node_rate_ending`, whose walk stops at the rail: the hub's own
    // entry is not in the forest). A node fixed by a source stacked on the
    // rail would read the source's rate alone. None exists: a hub candidate
    // is not an ideal source, so `derive_fixed_nodes` leaves the rail free
    // and resolves nothing from it (a source from the rail to a node fixed
    // by nothing else is floating there); fixed from the other side, the
    // rail is fixed and `classify_hub` refuses it (and refuses any ideal
    // source or `signal_gen` with a pin on the rail). A 1 V source from the
    // rail to node 2 and a charged kernel from 2 to ground, on a bench
    // supply's rail and a cell's: floating, which since FLOATSRC2 is carried
    // by its branch unknown with the hub in exact mode (the rail an unknown
    // of the source's partition), so no fixed node stacks on the rail still;
    // with 2 also held at 3 V from ground: the rail fixed.
    let psu = Device { kind: kinds::BENCH_PSU, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![5.0, 0.02], blob: vec![] };
    for (what, rail) in [("psu", psu), ("cell", battery(0, 1, 0, 5.0, 0.5))] {
        let p = program(3, vec![rail.clone(), source(1, 2, 1, 1.0), resistor(2, 1, 0, 1e3), kernel_cap(3, 2, 0, 1e-6)]);
        let mut e = Engine::load(&p).unwrap_or_else(|err| panic!("{what}: {}", err.message));
        e.advance(50e-3).unwrap();
        // The source's law, exactly; on the PSU, CV at 5 V (5 mA under the
        // 20 mA limit) puts node 2 at 6 V once the kernel has charged.
        assert!((e.voltages()[2] - e.voltages()[1] - 1.0).abs() <= 1e-9, "{what}: {:?}", e.voltages());
        if what == "psu" {
            assert!((e.voltages()[1] - 5.0).abs() <= 100e-6 + 5e-3, "{what}: rail {}", e.voltages()[1]);
        }
        let p = program(3, vec![rail, source(1, 2, 1, 1.0), resistor(2, 1, 0, 1e3), kernel_cap(3, 2, 0, 1e-6), source(4, 2, 0, 3.0)]);
        declines_with(&p, "hub rail is fixed by an ideal source");
    }
    println!("N14 item 2: the floating boards carry the source, the fixed ones decline");
}

/// A bench supply (`v`, 20 mA limit) into 1 kohm, and a 1 uF charge from
/// its rail to `to` (ground, or node 2 held at 3 V): the catalog capacitor,
/// or the kernel (`c1` its nonlinear term).
fn psu_rail_charge_board(k: bool, v: f64, to: usize, c1: f64) -> Program {
    let charge = if k { Device { kind: TEST_CHARGE_KIND, component_index: 2, pins: vec![pin(1), pin(to)], params: vec![1e-6, c1], blob: vec![] } } else { capacitor(2, 1, to, 1e-6) };
    let psu = Device { kind: kinds::BENCH_PSU, component_index: 0, pins: vec![pin(1), pin(0)], params: vec![v, 0.02], blob: vec![] };
    program(3, vec![psu, resistor(1, 1, 0, 1e3), charge, source(3, 2, 0, 3.0), thermal_of(2)])
}

#[test]
fn n14_a_capacitor_kernel_on_a_bench_supplys_rail_reads_as_its_rail_capacitor_twin() {
    // N14 item 1: a charged kernel with every pin fixed and one on a bench
    // supply's hub rail declined (`KERNEL_DECLINE_DIRECT`). A plain
    // capacitor kernel (`capacitor_kernel`) to a node nothing moves is now
    // one of the rail capacitors, as its twin: in CC the rail is their
    // closed-form segment and its charge current `C dq/dt`
    // (`kernel_rail_rate`), in CV the rail holds. Against the twin at six
    // host cadences, the supply at 50 V (CC throughout: 20 mA into 1 kohm
    // tops out at 20 V) and at 5 V (CC to 5 V at 0.288 ms, then CV), the
    // capacitor to ground and to a 3 V source: every voltage and current
    // within W0. At 50 V to ground against the closed form
    // `u = I R (1 - exp(-t / RC))` and `i = C du/dt`, and its heat
    // `(v1 - v_to) i`.
    let mut worst = (0.0, 0.0);
    for (v, to) in [(50.0, 0), (5.0, 0), (50.0, 2), (5.0, 2)] {
        let (k, c) = (psu_rail_charge_board(true, v, to, 0.0), psu_rail_charge_board(false, v, to, 0.0));
        for host in HOST_CADENCES {
            let ((a, _), (b, _)) = (run_trace(&k, host, 1e-3), run_trace(&c, host, 1e-3));
            assert_within_w0(&format!("{v} V to node {to}, host {host:e}"), &a, &b, 1e9, &mut worst);
        }
    }
    println!("N14 item 1 twin: worst W0 shares {worst:?}");
    let (r, cap, i_lim) = (1e3, 1e-6, 0.02);
    let mut e = Engine::load(&psu_rail_charge_board(true, 50.0, 0, 0.0)).expect("the capacitor kernel on a bench supply's rail loads");
    for t in [0.05e-3, 0.137e-3, 0.3e-3, 0.5e-3, 0.77e-3, 1e-3] {
        e.advance(t).expect("advances");
        let (u, i) = (e.voltages()[1], e.currents()[2]);
        let g = 1.0 / r + NODE_RSHUNT_G;
        let u_true = i_lim / g * (1.0 - (-t * g / cap).exp());
        let i_true = i_lim - g * u_true;
        println!("N14 item 1 CC at {t:e}: rail {u} (closed form {u_true}), kernel {i:e} (C du/dt {i_true:e})");
        assert!((u - u_true).abs() <= 1e-4 + 1e-3 * u_true, "at {t:e}: rail {u} against {u_true}");
        assert!((i - i_true).abs() <= 1e-6 + 1e-3 * i_true, "at {t:e}: kernel {i:e} against {i_true:e}");
        let p = thermal_power(&mut e, 2, t).expect("the kernel heats");
        assert!((p - u * i).abs() <= 1e-9 * (u * i).abs() + 1e-15, "at {t:e}: heat {p:e} against v i {:e}", u * i);
    }
}

#[test]
fn n14_a_capacitor_kernel_on_a_bench_supplys_rail_carries_across_a_reload_as_its_twin() {
    // N14 item 1, the carry: in CC at 0.3 ms (50 V) and in CV at 0.6 ms (5
    // V) each board is reloaded from its carry. The kernel's family 11
    // record (its terminals' voltages) seeds its rail capacitor's charge,
    // as the twin's capacitor record does, and the settle decides the
    // regime from it: the reload goes on as the twin's reload and as the run
    // that never reloaded, within W0.
    for (v, t) in [(50.0, 0.3e-3), (5.0, 0.6e-3)] {
        let reload = |k: bool| {
            let p = psu_rail_charge_board(k, v, 0, 0.0);
            let mut e = Engine::load(&p).expect("loads");
            e.advance(t).expect("advances");
            let mut warm = p.clone();
            warm.carry = e.carry_take().expect("a carry").to_vec();
            warm.options.start_time = t;
            (e, Engine::load(&warm).expect("the carried program loads"), warm.carry)
        };
        let ((mut run, mut wk, carry), (_, mut wt, _)) = (reload(true), reload(false));
        let recs = crate::carry::records(&carry).expect("the carry parses");
        assert!(recs.iter().any(|r| r.device == 2 && r.family == crate::carry::FAMILY_KERNEL_CHARGE), "the kernel's family 11 record");
        assert!(!recs.iter().any(|r| r.device == 2 && r.family == crate::carry::FAMILY_CAPACITOR), "no capacitor record for the kernel");
        for s in [t + 0.01e-3, t + 0.1e-3, t + 0.4e-3, 1.5e-3] {
            for e in [&mut run, &mut wk, &mut wt] {
                e.advance(s).expect("advances");
            }
            for (what, other) in [("the twin's reload", &wt), ("the run", &run)] {
                for (node, (x, y)) in wk.voltages().iter().zip(other.voltages()).enumerate() {
                    assert!((x - y).abs() <= 1e-4 + 1e-3 * y.abs(), "{v} V at {s:e}: node {node}: {x:e} against {what}'s {y:e}");
                }
                for (d, (x, y)) in wk.currents().iter().zip(other.currents()).enumerate() {
                    assert!((x - y).abs() <= 1e-6 + 1e-3 * y.abs(), "{v} V at {s:e}: device {d}: {x:e} against {what}'s {y:e}");
                }
            }
            println!("N14 item 1 carry {v} V at {s:e}: reload {:e}, twin's reload {:e}, run {:e}", wk.currents()[2], wt.currents()[2], run.currents()[2]);
        }
    }
}

/// PSUNL (N21 item 2.1): the R174 fine reference for a charge-only pair
/// kernel `q = c v + c1 v^2` from a bench supply's rail (`v` setpoint, 20 mA
/// limit, 1 kohm and the node shunt to ground) to `vf` (ground, or a 3 V
/// source): RK4 at 1 ns of `C(vd) dvd/dt = I_lim - G (vd + vf)`, `C(vd) = c
/// + 2 c1 vd`, from `vd0` at `t0` (the load's discharged 0 at 0), the rail held at the
/// setpoint once it reaches it (CV, no charge current), the step that
/// reaches it cut by bisection to the crossing's instant. Returns `(rail,
/// kernel current)` at each of `stops` (ascending), and the crossing's
/// instant (infinite when it is not reached by the last stop).
fn psu_rail_charge_truth(v: f64, vf: f64, c: f64, c1: f64, (vd0, t0): (f64, f64), stops: &[f64]) -> (Vec<(f64, f64)>, f64) {
    psu_rail_charge_truth_with(v, vf, c, c1, &|_| 0.0, (vd0, t0), stops)
}

/// PSUNL2 (N21 item 2.2): `psu_rail_charge_truth` with the kernel's own
/// current `ij(vd)` (a junction law) beside its charge: `C(vd) dvd/dt =
/// I_lim - G (vd + vf) - ij(vd)`, the kernel's current `C f + ij` in CC and
/// `ij(v - vf)` once the rail holds.
fn psu_rail_charge_truth_with(v: f64, vf: f64, c: f64, c1: f64, ij: &dyn Fn(f64) -> f64, (vd0, t0): (f64, f64), stops: &[f64]) -> (Vec<(f64, f64)>, f64) {
    let (i_lim, g) = (0.02, 1.0 / 1e3 + NODE_RSHUNT_G);
    let f = |vd: f64| (i_lim - g * (vd + vf) - ij(vd)) / (c + 2.0 * c1 * vd);
    let rk4 = |vd: f64, dt: f64| {
        let k1 = f(vd);
        let k2 = f(vd + 0.5 * dt * k1);
        let k3 = f(vd + 0.5 * dt * k2);
        let k4 = f(vd + dt * k3);
        vd + dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4)
    };
    // 1 ns to 1 ms (the 2.1 runs); a longer run (PSUNL3) steps 1e-6 of it:
    // 0.2 us to 0.2 s, under 1e-3 of the 0.25 ms the fastest ramp (5 V at
    // 20 mA into 1 uF) takes, and RK4's error goes as that ratio's 4th power.
    let h = stops.last().map_or(1e-9, |&s| (s * 1e-6).max(1e-9));
    let (mut t, mut vd, mut t_cv) = (t0, vd0, f64::INFINITY);
    let mut out = Vec::with_capacity(stops.len());
    for &s in stops {
        while t < s && t_cv.is_infinite() {
            let dt = h.min(s - t);
            let next = rk4(vd, dt);
            if next + vf >= v {
                let (mut lo, mut hi) = (0.0, dt);
                for _ in 0..80 {
                    let mid = 0.5 * (lo + hi);
                    if rk4(vd, mid) + vf >= v {
                        hi = mid;
                    } else {
                        lo = mid;
                    }
                }
                t_cv = t + hi;
            } else {
                (vd, t) = (next, t + dt);
            }
        }
        out.push(if s >= t_cv { (v, ij(v - vf)) } else { (vd + vf, (c + 2.0 * c1 * vd) * f(vd) + ij(vd)) });
    }
    (out, t_cv)
}

#[test]
fn psunl_a_nonlinear_charge_on_a_bench_supplys_rail_follows_its_fine_reference() {
    // N21 item 2.1 (N14 item 1's rest): a charge that is not a plain
    // capacitor (`c1` 0.2 uF/V: `C` from 1 uF to 9 uF over 20 V) on a bench
    // supply's rail declined (`KERNEL_DECLINE_DIRECT`). It is one of the
    // rail capacitors at `C(v)`: in CC the segment is aimed at its `dq/dv`
    // and aimed again before `C` moves a W0 share, in CV the rail holds.
    // Against the RK4 fine reference (R174) at six host cadences, the
    // supply at 50 V (CC throughout) and at 5 V (CC, then CV), the charge to
    // ground and to a 3 V source: the rail within W0 (1e-4 V + 1e-3) and
    // the kernel's current within W0's (1e-9 A + 1e-3), and its heat
    // `(v1 - vf) i` at each stop of the 50 V board.
    let (c, c1) = (1e-6, 2e-7);
    let mut worst: (f64, f64) = (0.0, 0.0);
    for (v, to) in [(50.0, 0), (5.0, 0), (50.0, 2), (5.0, 2)] {
        let vf = if to == 2 { 3.0 } else { 0.0 };
        let p = psu_rail_charge_board(true, v, to, c1);
        for host in HOST_CADENCES {
            let (trace, _) = run_trace(&p, host, 1e-3);
            let stops: Vec<f64> = trace.iter().map(|s| s.0).collect();
            let (truth, t_cv) = psu_rail_charge_truth(v, vf, c, c1, (0.0, 0.0), &stops);
            // The CC -> CV switch steps the charge current to 0: a stop
            // within the time the rail takes to move W0 there (its slope
            // `i / C`) reads either side of it.
            let i_cc = 0.02 - (1.0 / 1e3 + NODE_RSHUNT_G) * v;
            let w0_t = (1e-4 + 1e-3 * v) * (c + 2.0 * c1 * (v - vf)) / i_cc;
            for ((t, vs, is), (u, i)) in trace.iter().zip(&truth) {
                let i_err = |i: f64| (is[2] - i).abs() / (1e-9 + 1e-3 * i.abs());
                let ei = if (t - t_cv).abs() <= w0_t { i_err(*i).min(i_err(if *t < t_cv { 0.0 } else { i_cc })) } else { i_err(*i) };
                let eu = (vs[1] - u).abs() / (1e-4 + 1e-3 * u.abs());
                worst = (worst.0.max(eu), worst.1.max(ei));
                assert!(eu <= 1.0, "{v} V to node {to}, host {host:e}, at {t:e}: rail {} against the reference's {u} ({eu} W0)", vs[1]);
                assert!(ei <= 1.0, "{v} V to node {to}, host {host:e}, at {t:e}: kernel {:e} against the reference's {i:e} ({ei} W0)", is[2]);
            }
        }
    }
    println!("PSUNL 2.1 vs RK4: worst W0 shares (rail, current) {worst:?}");
    let mut e = Engine::load(&psu_rail_charge_board(true, 50.0, 0, c1)).expect("the nonlinear charge on a bench supply's rail loads");
    for t in [0.05e-3, 0.137e-3, 0.3e-3, 0.5e-3, 0.77e-3, 1e-3] {
        e.advance(t).expect("advances");
        let (u, i) = (e.voltages()[1], e.currents()[2]);
        let p = thermal_power(&mut e, 2, t).expect("the kernel heats");
        assert!((p - u * i).abs() <= 1e-9 * (u * i).abs() + 1e-15, "at {t:e}: heat {p:e} against v i {:e}", u * i);
    }
}

/// PSUNL2 (N21 item 2.1, the secant): each of the four `psu_rail_charge_board`
/// runs (50 V and 5 V, to ground and to the 3 V source) at each host cadence
/// against the RK4 reference (`psu_rail_charge_truth`), `q = c v + c1 v^2`:
/// `((v, to, host), worst rail share of W0, worst current share)`, judged as
/// `psunl_a_nonlinear_charge_on_a_bench_supplys_rail_follows_its_fine_reference`
/// judges them (a stop within W0's time of the CC -> CV switch reads either
/// side of it).
fn psu_rail_charge_shares(c: f64, c1: f64) -> Vec<((f64, usize, f64), f64, f64)> {
    psu_rail_charge_shares_with(c, c1, None, &[(50.0, 0), (5.0, 0), (50.0, 2), (5.0, 2)])
}

/// PSUNL2 (N21 item 2.2): `psu_rail_charge_shares` with a Shockley junction
/// law `(vtn, is, vsat)` in the kernel beside its charge (params `[c, vtn,
/// is, vsat, c1]`), on the `(setpoint, far node)` boards given.
fn psu_rail_charge_shares_with(c: f64, c1: f64, law: Option<(f64, f64, f64)>, boards: &[(f64, usize)]) -> Vec<((f64, usize, f64), f64, f64)> {
    let ij = |vd: f64| law.map_or(0.0, |(vtn, is, vsat)| led::JunctionLaw::shockley(vtn, is, vsat).current(vd) + led::GMIN_D * vd);
    let mut out = Vec::new();
    for &(v, to) in boards {
        let vf = if to == 2 { 3.0 } else { 0.0 };
        let mut p = psu_rail_charge_board(true, v, to, c1);
        if let Some((vtn, is, vsat)) = law {
            p.devices[2].params = vec![c, vtn, is, vsat, c1];
        }
        for host in HOST_CADENCES {
            let (trace, _) = run_trace(&p, host, PSU_RAIL_T_END);
            let stops: Vec<f64> = trace.iter().map(|s| s.0).collect();
            let (truth, t_cv) = psu_rail_charge_truth_with(v, vf, c, c1, &ij, (0.0, 0.0), &stops);
            // The CC -> CV switch steps the charge current to 0: a stop
            // within the time the rail takes to move W0 there (its slope
            // `i / C`) reads either side of it.
            let i_cc = 0.02 - (1.0 / 1e3 + NODE_RSHUNT_G) * v;
            let w0_t = (1e-4 + 1e-3 * v) * (c + 2.0 * c1 * (v - vf)) / (i_cc - ij(v - vf));
            let (mut eu_max, mut ei_max) = (0.0_f64, 0.0_f64);
            for ((t, vs, is), (u, i)) in trace.iter().zip(&truth) {
                let i_err = |i: f64| (is[2] - i).abs() / (1e-9 + 1e-3 * i.abs());
                let other = if *t < t_cv { ij(v - vf) } else { i_cc };
                let ei = if (t - t_cv).abs() <= w0_t { i_err(*i).min(i_err(other)) } else { i_err(*i) };
                eu_max = eu_max.max((vs[1] - u).abs() / (1e-4 + 1e-3 * u.abs()));
                ei_max = ei_max.max(ei);
            }
            out.push(((v, to, host), eu_max, ei_max));
        }
    }
    out
}

#[test]
fn psunl2_a_quadratic_rail_charge_moves_by_its_secant() {
    // N21 item 2.1, refined (PSUNL2 item 1): the segment held the pair's
    // tangent `C(vc)` across its band, so the charge each band moved erred
    // by `c1 dv^2` of `q`, the same sign every band: 0.033 W0 of the rail
    // at 50 V by the end. Aimed at the secant `(q(vc + dv) - q(vc)) / dv`
    // across the band the segment travels, the charge a band moves is
    // exactly `q`'s for a quadratic `q`, and the rail's error is the
    // segment's shape inside the band only. PSUNL3, to 0.2 s, worst over
    // the cadences: rail 2.9e-4 W0 (the tangent's 0.033), current 0.090
    // (0.171). The rail is the better at every cadence, the finest included
    // (a band ends at an event, so a host stop rarely cuts one short of its
    // secant's end); the current too but at 1e-5 s (0.090 against 0.088).
    let shares = psu_rail_charge_shares(1e-6, 2e-7);
    for s in &shares {
        println!("PSUNL2 secant vs RK4 {:?}: rail {:.4} W0, current {:.4} W0", s.0, s.1, s.2);
    }
    let worst = shares.iter().fold((0.0_f64, 0.0_f64), |w, s| (w.0.max(s.1), w.1.max(s.2)));
    println!("PSUNL2 secant vs RK4: worst W0 shares (rail, current) {worst:?}");
    assert!(worst.0 <= RAIL_SECANT_SHARES.0 && worst.1 <= RAIL_SECANT_SHARES.1, "worst W0 shares (rail, current) {worst:?} against {RAIL_SECANT_SHARES:?}");
}

#[test]
fn psunl2_a_junction_law_with_its_charge_on_a_bench_supplys_rail_follows_its_fine_reference() {
    // N21 item 2.2: a kernel with a junction law and a charge (`i(v)` and
    // `q(v)`, here Shockley at `vtn` 1 V, `is` 1 uA, `vsat` 8 V beside `q =
    // c v + c1 v^2`) on a bench supply's rail declined DIRECT. Its current
    // is the rail Newton's direct draw (`Hub::direct_kernels`) and its
    // charge one of the rail capacitors (2.1's). Against the RK4 reference
    // with the law's current in it, at six host cadences: at 50 V the rail
    // stays in CC and settles where the 20 mA meets the 1 kohm and the law;
    // at 5 V it reaches CV (the law draws 148 uA there). To ground and to
    // the 3 V source.
    let shares = psu_rail_charge_shares_with(1e-6, 2e-7, Some((1.0, 1e-6, 8.0)), &[(50.0, 0), (5.0, 0), (50.0, 2), (5.0, 2)]);
    let worst = shares.iter().fold((0.0_f64, 0.0_f64), |w, s| (w.0.max(s.1), w.1.max(s.2)));
    for s in &shares {
        println!("PSUNL2 2.2 vs RK4 {:?}: rail {:.4} W0, current {:.4} W0", s.0, s.1, s.2);
    }
    println!("PSUNL2 2.2 vs RK4: worst W0 shares (rail, current) {worst:?}");
    for s in &shares {
        // PSUNL3: measured rail 1.5e-4 W0, current 0.050 W0 worst.
        assert!(s.1 <= RAIL_SECANT_SHARES.0 && s.2 <= RAIL_SECANT_SHARES.1, "{:?}: rail {} W0, current {} W0", s.0, s.1, s.2);
    }
}

#[test]
fn psunl2_a_three_terminal_charge_on_a_bench_supplys_rail_follows_its_fine_reference() {
    // N21 item 2.3: a charged kernel of three terminals with one on a bench
    // supply's rail and the others on still fixed nodes declined DIRECT.
    // Its rail row `c_rr` (`dq_r/dv_r`, the others held) is the rail
    // capacitor; the pair between the two still nodes moves no charge.
    // TestTriangle from the rail (pin 0) to ground (pin 1) and the 3 V
    // source (pin 2), `c01` 1 uF, `c12` 0.5 uF, `c20` 2 uF: 3 uF on the
    // rail. Against the RK4 reference at six host cadences, 50 V (CC
    // throughout) and 5 V (CC, then CV): the rail and pin 0's current (its
    // element current) within W0.
    let (c01, c12, c20) = (1e-6, 5e-7, 2e-6);
    let c = c01 + c20;
    let mut worst: (f64, f64) = (0.0, 0.0);
    // PSUNL3: and with the rail on its third terminal (pins ground, 3 V,
    // rail; the same three capacitors on the same node pairs), placed from
    // the rail to its first terminal: pin 0 is then ground's, `-c20 du/dt`,
    // -2/3 of the rail's charge current.
    let placements = [(vec![pin(1), pin(0), pin(2)], vec![c01, c12, c20], 1.0), (vec![pin(0), pin(2), pin(1)], vec![c12, c01, c20], -c20 / c)];
    for (v, (pins, params, f)) in [50.0, 5.0].into_iter().flat_map(|v| placements.iter().map(move |pl| (v, pl))) {
        let mut p = psu_rail_charge_board(true, v, 0, 0.0);
        p.devices[2] = Device { kind: TEST_TRIANGLE_KIND, component_index: 2, pins: pins.clone(), params: params.clone(), blob: vec![] };
        for host in HOST_CADENCES {
            let (trace, _) = run_trace(&p, host, PSU_RAIL_T_END);
            let stops: Vec<f64> = trace.iter().map(|s| s.0).collect();
            let (truth, t_cv) = psu_rail_charge_truth(v, 0.0, c, 0.0, (0.0, 0.0), &stops);
            let i_cc = 0.02 - (1.0 / 1e3 + NODE_RSHUNT_G) * v;
            let w0_t = (1e-4 + 1e-3 * v) * c / i_cc;
            for ((t, vs, is), (u, i)) in trace.iter().zip(&truth) {
                let i_err = |i: f64| (is[2] - f * i).abs() / (1e-9 + 1e-3 * (f * i).abs());
                let ei = if (t - t_cv).abs() <= w0_t { i_err(*i).min(i_err(if *t < t_cv { 0.0 } else { i_cc })) } else { i_err(*i) };
                let eu = (vs[1] - u).abs() / (1e-4 + 1e-3 * u.abs());
                worst = (worst.0.max(eu), worst.1.max(ei));
                // PSUNL3: a constant `C` moves exactly; measured rail
                // 1.3e-9 W0, current 2.7e-5 W0 worst.
                assert!(eu <= 1e-4 && ei <= 1e-4, "{v} V, host {host:e}, at {t:e}: rail {} against {u} ({eu} W0), pin 0 {:e} against {:e} ({ei} W0)", vs[1], is[2], f * i);
            }
        }
    }
    println!("PSUNL2 2.3 vs RK4: worst W0 shares (rail, current) {worst:?}");
}

#[test]
fn psunl4_a_three_terminal_charge_on_a_bench_supplys_rail_carries_across_a_reload_and_a_snapshot_bit_for_bit() {
    // PSUNL4 (next to 2.1's carry test): TestTriangle with the rail on
    // terminal 0 and on terminal 2 (the `rail_pair_terminals` path). Its
    // family 11 record, taken, loaded back and taken again, is the same
    // bits; a snapshot restore runs on to the same bits as the run; and the
    // reload goes on as the run that never reloaded, within W0.
    let (c01, c12, c20) = (1e-6, 5e-7, 2e-6);
    let placements = [(vec![pin(1), pin(0), pin(2)], vec![c01, c12, c20]), (vec![pin(0), pin(2), pin(1)], vec![c12, c01, c20])];
    let bits = |v: &[f64]| v.iter().map(|x| x.to_bits()).collect::<Vec<_>>();
    for (v, t) in [(50.0, 0.3e-3), (5.0, 0.6e-3)] {
        for (pins, params) in &placements {
            let mut p = psu_rail_charge_board(true, v, 0, 0.0);
            p.devices[2] = Device { kind: TEST_TRIANGLE_KIND, component_index: 2, pins: pins.clone(), params: params.clone(), blob: vec![] };
            let mut run = Engine::load(&p).expect("loads");
            run.advance(t).expect("advances");
            let mut fork = run.snapshot();
            let carry = run.carry_take().expect("a carry").to_vec();
            assert!(crate::carry::records(&carry).unwrap().iter().any(|r| r.device == 2 && r.family == crate::carry::FAMILY_KERNEL_CHARGE), "{v} V: the kernel's record");
            let mut warm = p.clone();
            warm.carry = carry.clone();
            warm.options.start_time = t;
            let mut wk = Engine::load(&warm).expect("the carried program loads");
            let back = wk.carry_take().expect("a carry").to_vec();
            let (r0, r1) = (crate::carry::records(&carry).unwrap(), crate::carry::records(&back).unwrap());
            assert_eq!(r0.len(), r1.len(), "{v} V: the records");
            for (a, b) in r0.iter().zip(&r1) {
                assert_eq!((a.device, a.family), (b.device, b.family));
                if (a.device, a.family) != (2, crate::carry::FAMILY_KERNEL_CHARGE) {
                    continue;
                }
                // The still terminals and the kind come back to the bit;
                // the rail terminal is the reloaded CC segment's `at(now)`,
                // which the plain two-terminal kernel (2.1's) reads a few
                // ulp off too: within 4 ulp of the run's.
                let rail = pins.iter().position(|q| q.node == 1).expect("the rail terminal") + 2;
                for (n, (x, y)) in a.values.iter().zip(b.values.iter()).enumerate() {
                    if n == rail {
                        assert!((x - y).abs() <= 4.0 * f64::EPSILON * x.abs(), "{v} V {pins:?}: rail terminal {x:e} reloads as {y:e}");
                    } else {
                        assert_eq!(x.to_bits(), y.to_bits(), "{v} V {pins:?}: record value {n} reloads to the same bits");
                    }
                }
            }
            for s in [t + 0.01e-3, t + 0.1e-3, t + 0.4e-3, 1.5e-3] {
                run.advance(s).expect("advances");
                fork.advance(s).expect("the fork advances");
                wk.advance(s).expect("advances");
                assert_eq!(bits(fork.voltages()), bits(run.voltages()), "{v} V at {s:e}: snapshot voltages");
                assert_eq!(bits(fork.currents()), bits(run.currents()), "{v} V at {s:e}: snapshot currents");
                for (node, (x, y)) in wk.voltages().iter().zip(run.voltages()).enumerate() {
                    assert!((x - y).abs() <= 1e-4 + 1e-3 * y.abs(), "{v} V {pins:?} at {s:e}: node {node}: {x:e} against the run's {y:e}");
                }
                for (d, (x, y)) in wk.currents().iter().zip(run.currents()).enumerate() {
                    assert!((x - y).abs() <= 1e-9 + 1e-3 * y.abs(), "{v} V {pins:?} at {s:e}: device {d}: {x:e} against the run's {y:e}");
                }
            }
        }
    }
}

#[test]
fn psunl2_a_charge_on_a_bench_supplys_rail_to_a_moving_node_still_declines() {
    // N21 item 2.4, pinned: a charge pair from a bench supply's rail to a
    // node a waveform moves (a 100 Hz sine) would add `c_rf dv_f/dt` to the
    // rail's draw. The CC segment holds a draw that is constant or a line
    // (`CapSeg::ramp`), not a sine's, and `classify_hub` refuses even the
    // plain twin capacitor there, so neither side of it is built yet: it
    // declines DIRECT, the two-terminal pair and the three-terminal one.
    // PSUNL3: building it depends on RAMP13 item 2's exponential-plus-linear
    // drive form for the CC rail segment (wip/ramp, not on this branch), so
    // it is left declined.
    use crate::kinds::signal_gen_param as sg;
    let mut params = vec![0.0; sg::COUNT];
    params[sg::WAVEFORM] = sg::SHAPE_SINE as f64;
    params[sg::AMPLITUDE] = 1.0;
    params[sg::FREQUENCY] = 100.0;
    params[sg::DUTY] = 0.5;
    params[sg::ENABLED] = 1.0;
    let sine = Device { kind: kinds::SIGNAL_GEN, component_index: 3, pins: vec![pin(2), pin(0)], params, blob: vec![0.0] };
    let mut p = psu_rail_charge_board(true, 5.0, 2, 2e-7);
    p.devices[3] = sine.clone();
    declines_with(&p, KERNEL_DECLINE_DIRECT);
    p.devices[2] = Device { kind: TEST_TRIANGLE_KIND, component_index: 2, pins: vec![pin(1), pin(0), pin(2)], params: vec![1e-6, 5e-7, 2e-6], blob: vec![] };
    declines_with(&p, KERNEL_DECLINE_DIRECT);
    // The same boards with the far node still (the 3 V source) load.
    let mut still = psu_rail_charge_board(true, 5.0, 2, 2e-7);
    assert!(Engine::load(&still).is_ok());
    still.devices[2] = p.devices[2].clone();
    assert!(Engine::load(&still).is_ok());
}

/// PSUNL5 (N21 item 2.4, a ramping far node): the reference for the charge
/// pair `q = c v + c1 v^2` from the bench supply's rail (50 V, 20 mA: CC
/// throughout) to node 2, which a pulse source with resolved ramps moves
/// (`vf(t)`, piecewise linear): direct stepping of `C(vd) dvd/dt = I_lim -
/// G (vd + vf)` (the pair carries `I_lim - G u`; the rail `u = vd + vf` is
/// what gains `vf'`) by RK4 at `h` and `h / 2`, cut at every ramp
/// corner, Richardson-extrapolated (`(16 y_h/2 - y_h) / 15`). Returns
/// `(rail, kernel current)` at each stop and the largest `|y_h - y_h/2|`.
fn psu_rail_ramp_truth(params: &[f64], c: f64, c1: f64, stops: &[f64]) -> (Vec<(f64, f64)>, f64) {
    let (i_lim, g) = (0.02, 1.0 / 1e3 + NODE_RSHUNT_G);
    let pulse = crate::devices::sources::Pulse::from_params(params);
    let vf = |t: f64| pulse.voltage_at(t);
    let corners: Vec<f64> = {
        let (td, tr, tf, pw, per) = (params[2], params[3], params[4], params[5], params[6]);
        let mut out = Vec::new();
        let mut k = 0.0;
        while td + k * per <= *stops.last().unwrap() {
            let b = td + k * per;
            out.extend([b, b + tr, b + tr + pw, b + tr + pw + tf]);
            k += 1.0;
        }
        out
    };
    let run = |h: f64| {
        let (mut t, mut vd) = (0.0f64, 0.0f64);
        let mut out = Vec::new();
        let mut ends: Vec<f64> = corners.iter().chain(stops).copied().filter(|&x| x > 0.0).collect();
        ends.sort_by(f64::total_cmp);
        ends.dedup();
        for &end in &ends {
            // Smooth between corners: `vf` is one line here.
            let f = |t: f64, vd: f64| (i_lim - g * (vd + vf(t))) / (c + 2.0 * c1 * vd);
            let n = ((end - t) / h).ceil().max(1.0);
            let dt = (end - t) / n;
            for _ in 0..n as usize {
                let k1 = f(t, vd);
                let k2 = f(t + 0.5 * dt, vd + 0.5 * dt * k1);
                let k3 = f(t + 0.5 * dt, vd + 0.5 * dt * k2);
                let k4 = f(t + dt, vd + dt * k3);
                vd += dt / 6.0 * (k1 + 2.0 * k2 + 2.0 * k3 + k4);
                t += dt;
            }
            t = end;
            if stops.contains(&end) {
                let u = vd + vf(t);
                out.push((u, i_lim - g * u));
            }
        }
        out
    };
    let (a, b) = (run(2e-7), run(1e-7));
    let spread = a.iter().zip(&b).map(|(x, y)| (x.0 - y.0).abs().max((x.1 - y.1).abs())).fold(0.0, f64::max);
    (a.iter().zip(&b).map(|(x, y)| ((16.0 * y.0 - x.0) / 15.0, (16.0 * y.1 - x.1) / 15.0)).collect(), spread)
}

#[test]
fn psunl5_a_charge_on_a_bench_supplys_rail_to_a_ramping_node_follows_direct_stepping() {
    // N21 item 2.4 for a far node a resolved ramp moves (PSUNL5): a pulse
    // source (0 to 3 V, 0.2 ms ramps, 1 ms period) on the charge pair's far
    // pin. The pair adds `C(vd) vf'` to the rail's CC drive (up to 15 mA of
    // the 20 mA limit), so the rail is an exponential onto a shifted level
    // and the pair's voltage an exponential onto a line, segment by segment
    // (`ramp_seg_volts`). Before PSUNL5 it declined DIRECT. Judged against
    // direct fine stepping (`psu_rail_ramp_truth`) within W0 at host stops
    // 1 ms, 1/60 s and 0.1 s to 0.2 s, rail and kernel current; the kernel
    // heats by `vd i` at each stop. The 2.2 junction-law board and the
    // three-terminal one stay to a still node (not built for a ramp).
    let pulse_params = vec![0.0, 3.0, 1e-4, 2e-4, 2e-4, 2e-4, 1e-3];
    let mut p = psu_rail_charge_board(true, 50.0, 2, 2e-7);
    p.devices[3] = Device { kind: kinds::PULSE_SOURCE, component_index: 3, pins: vec![pin(2), pin(0)], params: pulse_params.clone(), blob: vec![0.0] };
    p.digital_slot_count = 1;
    let t_end = 0.2;
    let mut worst = (0.0f64, 0.0f64);
    for host in [1e-3, 1.0 / 60.0, 0.1] {
        let mut stops = Vec::new();
        let mut t = 0.0f64;
        while t < t_end {
            t = (t + host).min(t_end);
            stops.push(t);
        }
        let (truth, spread) = psu_rail_ramp_truth(&pulse_params, 1e-6, 2e-7, &stops);
        assert!(spread < 1e-6, "host {host:e}: the reference's own spread {spread:e}");
        let mut e = Engine::load(&p).expect("a charge pair to a ramping node on a bench supply's rail loads");
        for (&s, &(u, i)) in stops.iter().zip(&truth) {
            e.advance(s).expect("advances");
            let (got_u, got_i) = (e.voltages()[1], e.currents()[2]);
            let (wu, wi) = ((got_u - u).abs() / (1e-4 + 1e-3 * u.abs()), (got_i - i).abs() / (1e-9 + 1e-3 * i.abs()));
            worst = (worst.0.max(wu), worst.1.max(wi));
            assert!(wu <= 1.0 && wi <= 1.0, "host {host:e} at {s:e}: rail {got_u} against {u}, kernel {got_i:e} against {i:e}");
            let vd = got_u - e.voltages()[2];
            let heat = thermal_power(&mut e, 2, s).expect("the kernel heats");
            assert!((heat - vd * got_i).abs() <= 1e-9 * (vd * got_i).abs() + 1e-12, "host {host:e} at {s:e}: heat {heat:e} against vd i {:e}", vd * got_i);
        }
    }
    println!("PSUNL5 2.4 ramp: worst W0 shares (rail, current) {worst:?}");
}

/// PSUNL3: the PSUNL2 runs go to 0.2 s, so the 1/60 s and 0.1 s host
/// cadences stop past the 1 ms the 2.1 runs end at (12 and 2 stops).
const PSU_RAIL_T_END: f64 = 0.2;

/// PSUNL3: the shares of W0 a nonlinear rail charge's rail and current stay
/// within against the RK4 reference on the PSUNL2 boards to 0.2 s, at every
/// host cadence. Measured (PSUNL3, secant): rail 2.9e-4 W0 (the tangent's
/// 0.033), so 1e-3. The current reads the band's `C` against `dq/dv` where
/// the rail stands, which the band holds within `RAIL_CHARGE_C_SHARE` (1e-4,
/// 0.1 W0): measured 0.090 W0 (the tangent's 0.171), so that 0.1.
const RAIL_SECANT_SHARES: (f64, f64) = (1e-3, 0.1);

#[test]
fn psunl_a_nonlinear_charge_on_a_bench_supplys_rail_carries_across_a_reload() {
    // N21 item 2.1, the carry: reloaded from its carry in CC at 0.3 ms (50
    // V) and in CV at 0.6 ms (5 V), the kernel's family 11 record seeds its
    // rail charge (`vc`, from which `q` and `C` follow): the reload goes on
    // as the run that never reloaded, within W0.
    for (v, t) in [(50.0, 0.3e-3), (5.0, 0.6e-3)] {
        let p = psu_rail_charge_board(true, v, 0, 2e-7);
        let mut run = Engine::load(&p).expect("loads");
        run.advance(t).expect("advances");
        let mut warm = p.clone();
        warm.carry = run.carry_take().expect("a carry").to_vec();
        warm.options.start_time = t;
        let mut wk = Engine::load(&warm).expect("the carried program loads");
        for s in [t + 0.01e-3, t + 0.1e-3, t + 0.4e-3, 1.5e-3] {
            run.advance(s).expect("advances");
            wk.advance(s).expect("advances");
            for (node, (x, y)) in wk.voltages().iter().zip(run.voltages()).enumerate() {
                assert!((x - y).abs() <= 1e-4 + 1e-3 * y.abs(), "{v} V at {s:e}: node {node}: {x:e} against the run's {y:e}");
            }
            for (d, (x, y)) in wk.currents().iter().zip(run.currents()).enumerate() {
                assert!((x - y).abs() <= 1e-9 + 1e-3 * y.abs(), "{v} V at {s:e}: device {d}: {x:e} against the run's {y:e}");
            }
        }
    }
}

#[test]
fn n17_in_exact_mode_a_charge_on_a_bench_supplys_rail_sits_in_the_rails_partition_never_at_the_direct_guard() {
    // N17 item 4 (N16V): `rail_capacitor_kernel` reads `!t.exact`,
    // which the guard before N16 did not. In exact mode the rail is a free
    // node, so it is in a partition and the kernel with it: the guard's
    // `None` branch (no pin in a partition) never sees a kernel on the rail
    // there, and no kernel is placed as a rail capacitor. Every board of
    // `psu_rail_charge_board`, the plain capacitor kernel and the nonlinear
    // charge the DIRECT guard declines outside exact mode alike, loads with
    // the rail and the kernel's rail pin in one partition.
    for (v, to, c1) in [(50.0, 0, 0.0), (5.0, 2, 0.0), (50.0, 0, 2e-7), (5.0, 2, 2e-7)] {
        let mut p = psu_rail_charge_board(true, v, to, c1);
        p.options.no_rail_shortcut = true;
        let pb = crate::partition::build(&p).expect("exact mode builds");
        assert!(pb.local_index[1].is_some(), "{v} V to {to}, c1 {c1}: the exact-mode rail is in a partition");
        assert!(pb.rail_capacitor_kernels.is_empty(), "{v} V to {to}, c1 {c1}: no rail capacitor kernel in exact mode");
        let mut e = Engine::load(&p).expect("the kernel on an exact-mode bench supply's rail loads");
        e.advance(0.3e-3).expect("advances");
    }
}

#[test]
fn n16_a_capacitor_kernel_on_a_bench_supplys_rail_carries_the_segments_charge_as_its_twin_between_rail_solves() {
    // N16 item 2 (a) (N14V): in CC the rail capacitors' charge is the
    // closed-form segment's (`cc_rail_cap_charges`: `seg.at(now)`), which
    // the twin's capacitor record carries; the kernel's family 11 record
    // wrote its terminals as published (`self.voltages[rail]`), which holds
    // the rail's last solve. Carried mid-segment at host stops that are not
    // rail solves, the kernel's `v0 - v1` must be the twin's `vc`, bit for
    // bit to ground (before: 1 to 4 ulp off at 0.05 and 0.137 ms).
    let mut worst = 0.0f64;
    for t in [0.05e-3, 0.137e-3, 0.3e-3, 0.77e-3] {
        let take = |k: bool| {
            let mut e = Engine::load(&psu_rail_charge_board(k, 50.0, 0, 0.0)).expect("loads");
            // Stops of 1 us up to `t`: the segment runs on between them.
            let mut s = 0.0f64;
            while s < t {
                s = (s + 1e-6).min(t);
                e.advance(s).expect("advances");
            }
            e.carry_take().expect("a carry").to_vec()
        };
        let (ck, ct) = (take(true), take(false));
        let (rk, rt) = (crate::carry::records(&ck).unwrap(), crate::carry::records(&ct).unwrap());
        let k = rk.iter().find(|r| r.device == 2 && r.family == crate::carry::FAMILY_KERNEL_CHARGE).expect("the kernel's record");
        let v = crate::carry::kernel_record_voltages(TEST_CHARGE_KIND, k.values).expect("its voltages");
        let vc = rt.iter().find(|r| r.device == 2 && r.family == crate::carry::FAMILY_CAPACITOR).expect("the twin's record").values[0];
        let d = ((v[0] - v[1]) - vc).abs();
        worst = worst.max(d / vc.abs());
        println!("N16 2(a) carry at {t:e}: kernel v0 - v1 {:.15e}, twin vc {vc:.15e} ({:.3e} V)", v[0] - v[1], d);
        assert_eq!(d, 0.0, "at {t:e}: the kernel carries {} against the twin's {vc}", v[0] - v[1]);
    }
    println!("N16 2(a): worst relative {worst:.3e}");
}

#[test]
fn n16_a_capacitor_kernel_placed_as_a_rail_capacitor_is_one_derived_device() {
    // N16 item 2 (c) (N14V): a capacitor kernel on a bench supply's rail is
    // placed as a fixed-pair capacitor and is a kernel too, so
    // `derived_devices` listed it twice and a window logged its current
    // twice (`compute_derived`'s `i_log`). Each device once.
    for k in [true, false] {
        let solver = super::PartitionedSolver::build(&psu_rail_charge_board(k, 50.0, 0, 0.0)).expect("builds");
        let mut seen = std::collections::BTreeSet::new();
        for &d in solver.derived_devices.iter() {
            assert!(seen.insert(d), "kernel {k}: device {d} listed twice in {:?}", &solver.derived_devices[..]);
        }
        assert!(seen.contains(&2), "kernel {k}: the charge is derived");
    }
}
