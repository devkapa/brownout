//! W3-H stage 1 (D-K 2.2 (b)): the rail graph, the bordered block solve over
//! `k` rails and the joint rail Newton. Each fixture's reference is the
//! whole circuit's nodal equations, solved by one dense LU with every source
//! stamped as classic stamps it (a cell as EMF behind its resistance, a CV
//! supply as a fixed node, a CC supply as its limit injected): the joint
//! path must reach the same rails through a different route, the partition
//! eliminated onto its rails and the rails solved together.

use crate::devices::sources::Regime;
use crate::kinds::{self, battery_param};
use crate::lu::{lu_factor, lu_factor_rails, solve};
use crate::program::{Device, Options, PinRecord, Program};
use crate::rail_graph::rail_graphs;
use crate::rails::{settle_rails, solve_battery, solve_cc, solve_rails, Direct, RailSource};

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

fn resistor(ci: usize, a: usize, b: usize, r: f64) -> Device {
    Device { kind: kinds::RESISTOR, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![r], blob: vec![] }
}

fn psu(ci: usize, pos: usize, neg: usize, v: f64, i_limit: f64) -> Device {
    Device { kind: kinds::BENCH_PSU, component_index: ci, pins: vec![pin(pos), pin(neg)], params: vec![v, i_limit], blob: vec![] }
}

fn battery(ci: usize, pos: usize, neg: usize, e: f64, r: f64) -> Device {
    let mut params = vec![0.0; battery_param::COUNT];
    params[battery_param::OCV_SCALE] = 1.0;
    params[battery_param::R_BASE] = r;
    params[battery_param::TEMP_FACTOR] = 1.0;
    params[battery_param::DEP_A] = 0.5;
    params[battery_param::DEP_P] = 2.0;
    params[battery_param::DEP_K] = 0.05;
    params[battery_param::CAPACITY_AH] = 1.0;
    params[battery_param::SOC0] = 1.0;
    Device { kind: kinds::BATTERY_PACK, component_index: ci, pins: vec![pin(pos), pin(neg)], params, blob: vec![2.0, 0.0, 0.0, 1.0, e] }
}

fn program(node_count: usize, devices: Vec<Device>) -> Program {
    Program { carry: Vec::new(), node_count, options: Options::default(), digital_slot_count: 0, channel_slot_count: 0, devices }
}

/// A two-port tee: rail 1 -R1- m -R2- rail 2, m -R3- datum. The partition
/// is `m`; its matrix, unknowns `[m, u1, u2]`, has the KCL row at `m` and
/// each rail's row its draw into the partition, so the complement on the
/// rails is the partition's slope matrix `G` and `a = -reduced(b)`.
fn tee(r1: f64, r2: f64, r3: f64) -> Vec<f64> {
    let (g1, g2, g3) = (1.0 / r1, 1.0 / r2, 1.0 / r3);
    vec![g1 + g2 + g3, -g1, -g2, -g1, g1, 0.0, -g2, 0.0, g2]
}

/// The tee's `(a, G)` by the bordered block solve.
fn tee_contrib(r1: f64, r2: f64, r3: f64) -> (Vec<f64>, Vec<f64>) {
    let rb = lu_factor_rails(&tee(r1, r2, r3), 3, &[1, 2]).expect("two rails factor");
    let a = rb.reduced(&[0.0, 0.0, 0.0]).unwrap().iter().map(|v| -v).collect();
    (a, rb.schur().to_vec())
}

/// A rail's resistive load to the datum, as a direct device.
fn load(r: f64) -> impl Fn(f64) -> (f64, f64) {
    move |u: f64| (u / r, 1.0 / r)
}

fn close(got: f64, want: f64, tol: f64, what: &str) {
    assert!((got - want).abs() <= tol * (1.0 + want.abs()), "{what}: got {got}, want {want}");
}

#[test]
fn rail_blocks_match_the_whole_lu_and_the_schur_complement_by_hand() {
    // Two blocks ({0, 1} and {4}) bordered by rails 2 and 3.
    let n = 5;
    #[rustfmt::skip]
    let a = vec![
        4.0, -1.0, -1.0, 0.0, 0.0,
        -1.0, 3.0, 0.0, -1.0, 0.0,
        -1.0, 0.0, 5.0, -0.5, -2.0,
        0.0, -1.0, -0.5, 6.0, -1.5,
        0.0, 0.0, -2.0, -1.5, 7.0,
    ];
    let b = vec![1.0, -2.0, 0.5, 3.0, -1.0];
    let whole = solve(a.clone(), n, b.clone()).unwrap();
    let rb = lu_factor_rails(&a, n, &[2, 3]).expect("factors");
    let mut x = b.clone();
    rb.solve(&mut x).unwrap();
    for i in 0..n {
        close(x[i], whole[i], 1e-13, "bordered vs whole");
    }
    // S = A_RR - A_Rk A_kk^-1 A_kR, by the blocks' inverses written out.
    let k01 = [4.0, -1.0, -1.0, 3.0];
    let det = k01[0] * k01[3] - k01[1] * k01[2];
    let inv = [k01[3] / det, -k01[1] / det, -k01[2] / det, k01[0] / det];
    let (d, z) = ([[-1.0, 0.0], [0.0, -1.0]], [[-1.0, 0.0], [0.0, -1.0]]);
    let mut s = [[5.0, -0.5], [-0.5, 6.0]];
    for r in 0..2 {
        for c in 0..2 {
            for p in 0..2 {
                for q in 0..2 {
                    s[r][c] -= d[r][p] * inv[p * 2 + q] * z[q][c];
                }
            }
            s[r][c] -= [-2.0, -1.5][r] * [-2.0, -1.5][c] / 7.0;
        }
    }
    for r in 0..2 {
        for c in 0..2 {
            close(rb.schur()[r * 2 + c], s[r][c], 1e-14, "schur");
        }
    }
    // One rail is lu_factor_hub's: the k-rail factor declines it.
    assert!(lu_factor_rails(&a, n, &[2]).is_none());
    assert!(lu_factor(a, n).is_ok());
}

#[test]
fn one_rail_dispatches_to_the_scalar_solvers_bit_for_bit() {
    let d = load(470.0);
    let direct: [&dyn Direct; 1] = [&d];
    let (a, g) = (0.013, 1.0 / 220.0);
    let bat = solve_rails(&[RailSource::Battery { e: 9.0, r: 0.5 }], &[Regime::Cv], &[a], &[g], &direct, &[8.0]).unwrap();
    assert_eq!(bat[0].to_bits(), solve_battery(9.0, 0.5, a, g, &d, 8.0).unwrap().to_bits());
    let cc = solve_rails(&[RailSource::Psu { v: 5.0, i_limit: 0.01 }], &[Regime::Cc], &[a], &[g], &direct, &[5.0]).unwrap();
    assert_eq!(cc[0].to_bits(), solve_cc(5.0, 0.01, a, g, &d, 5.0).unwrap().to_bits());
    let cv = solve_rails(&[RailSource::Psu { v: 5.0, i_limit: 0.01 }], &[Regime::Cv], &[a], &[g], &direct, &[0.0]).unwrap();
    assert_eq!(cv[0].to_bits(), 5.0f64.to_bits());
}

/// The whole circuit by one LU: unknowns `[u1, u2, m]`; rail `j` is a cell
/// (`e`, `r`), a fixed node (`Fix`) or an injection (`Inject`), with its
/// load to the datum.
#[derive(Clone, Copy)]
enum Ref {
    Cell(f64, f64),
    Fix(f64),
    Inject(f64),
}

fn reference(src: [Ref; 2], loads: [f64; 2], r1: f64, r2: f64, r3: f64) -> [f64; 3] {
    let (g1, g2, g3) = (1.0 / r1, 1.0 / r2, 1.0 / r3);
    let mut a = vec![g1 + 1.0 / loads[0], 0.0, -g1, 0.0, g2 + 1.0 / loads[1], -g2, -g1, -g2, g1 + g2 + g3];
    let mut b = vec![0.0; 3];
    for j in 0..2 {
        match src[j] {
            Ref::Cell(e, r) => {
                a[j * 3 + j] += 1.0 / r;
                b[j] += e / r;
            }
            Ref::Fix(v) => {
                for c in 0..3 {
                    a[j * 3 + c] = if c == j { 1.0 } else { 0.0 };
                }
                b[j] = v;
            }
            Ref::Inject(i) => b[j] += i,
        }
    }
    let x = solve(a, 3, b).unwrap();
    [x[0], x[1], x[2]]
}

/// The joint path: the tee bordered onto its rails, then the rails' Newton
/// with each load a direct device; `m` back-substituted.
fn joint(src: [RailSource; 2], reg: &mut [Regime; 2], order: &[usize], loads: [f64; 2], r1: f64, r2: f64, r3: f64) -> [f64; 3] {
    let (a, g) = tee_contrib(r1, r2, r3);
    let (l1, l2) = (load(loads[0]), load(loads[1]));
    let direct: [&dyn Direct; 2] = [&l1, &l2];
    let u = settle_rails(&src, reg, order, &a, &g, &direct, &[0.0, 0.0]).unwrap();
    let rb = lu_factor_rails(&tee(r1, r2, r3), 3, &[1, 2]).unwrap();
    let mut x = vec![0.0; 3];
    rb.back(&mut x, &u).unwrap();
    [u[0], u[1], x[0]]
}

#[test]
fn two_batteries_on_one_resistor_network_solve_jointly() {
    let src = [RailSource::Battery { e: 9.0, r: 0.5 }, RailSource::Battery { e: 5.0, r: 0.2 }];
    let got = joint(src, &mut [Regime::Cv; 2], &[0, 1], [1000.0, 220.0], 100.0, 47.0, 330.0);
    let want = reference([Ref::Cell(9.0, 0.5), Ref::Cell(5.0, 0.2)], [1000.0, 220.0], 100.0, 47.0, 330.0);
    for i in 0..3 {
        close(got[i], want[i], 1e-12, "two batteries");
    }
    // Both rails sag below their EMFs, and the 9 V rail feeds the tee.
    assert!(got[0] < 9.0 && got[1] < 5.0 && got[0] > got[2], "{got:?}");
}

#[test]
fn a_battery_and_a_limited_psu_share_a_network_through_cc_and_its_exit() {
    let (r1, r2, r3) = (100.0, 100.0, 1000.0);
    // 12 V at 10 mA beside a 5 V cell: CV would source 39 mA, so CC.
    let src = [RailSource::Battery { e: 5.0, r: 0.5 }, RailSource::Psu { v: 12.0, i_limit: 0.01 }];
    let mut reg = [Regime::Cv; 2];
    let got = joint(src, &mut reg, &[1, 0], [1e9, 1e9], r1, r2, r3);
    assert_eq!(reg[1], Regime::Cc);
    let want = reference([Ref::Cell(5.0, 0.5), Ref::Inject(0.01)], [1e9, 1e9], r1, r2, r3);
    for i in 0..3 {
        close(got[i], want[i], 1e-12, "CC");
    }
    assert!(got[1] < 12.0);
    // The CC exit: with a 50 mA limit, the CC rail would pass the setpoint,
    // so the supply leaves CC and holds 12 V.
    let src = [RailSource::Battery { e: 5.0, r: 0.5 }, RailSource::Psu { v: 12.0, i_limit: 0.05 }];
    let mut reg = [Regime::Cv, Regime::Cc];
    let got = joint(src, &mut reg, &[1, 0], [1e9, 1e9], r1, r2, r3);
    assert_eq!(reg[1], Regime::Cv);
    let want = reference([Ref::Cell(5.0, 0.5), Ref::Fix(12.0)], [1e9, 1e9], r1, r2, r3);
    for i in 0..3 {
        close(got[i], want[i], 1e-12, "CC exit");
    }
}

#[test]
fn a_cascade_where_one_hub_feeds_the_network_that_loads_another() {
    // A 12 V supply (1 A) feeds a tee whose far end is a 9 V cell's rail,
    // itself loaded by 100 ohm.
    let src = [RailSource::Psu { v: 12.0, i_limit: 1.0 }, RailSource::Battery { e: 9.0, r: 0.5 }];
    let mut reg = [Regime::Cv; 2];
    let got = joint(src, &mut reg, &[0, 1], [1e9, 100.0], 10.0, 22.0, 470.0);
    assert_eq!(reg[0], Regime::Cv);
    let want = reference([Ref::Fix(12.0), Ref::Cell(9.0, 0.5)], [1e9, 100.0], 10.0, 22.0, 470.0);
    for i in 0..3 {
        close(got[i], want[i], 1e-12, "cascade");
    }
    // The graph orders the feeder first.
    let p = program(4, vec![psu(0, 1, 0, 12.0, 1.0), resistor(1, 1, 3, 10.0), resistor(2, 3, 2, 22.0), resistor(3, 3, 0, 470.0), battery(4, 2, 0, 9.0, 0.5), resistor(5, 2, 0, 100.0)]);
    let graphs = rail_graphs(&p);
    assert_eq!(graphs.len(), 1);
    let g = &graphs[0];
    assert_eq!(g.k(), 2);
    assert_eq!(g.hubs.iter().map(|h| (h.device, h.rail)).collect::<Vec<_>>(), vec![(0, 1), (4, 2)]);
    assert!(g.coupled(0, 1) && g.coupled(1, 0));
    assert_eq!(g.bordered, vec![(3, vec![0, 1])]);
    assert_eq!(g.order, vec![0, 1]);
    assert!(!g.cycle && !g.stacked);
}

#[test]
fn the_rail_graph_orders_by_voltage_couples_direct_spans_and_finds_stacked_cycles() {
    // Two cells, the lower first in device order, joined by one resistor
    // straight across their rails (a direct device, no partition).
    let p = program(3, vec![battery(0, 1, 0, 5.0, 0.2), battery(1, 2, 0, 9.0, 0.5), resistor(2, 1, 2, 47.0)]);
    let g = &rail_graphs(&p)[0];
    assert!(g.coupled(0, 1));
    assert!(g.bordered.is_empty());
    assert_eq!(g.order, vec![1, 0]);
    // Two hubs, each in its own component: H1's sections, no graph.
    let p = program(5, vec![battery(0, 1, 0, 5.0, 0.2), resistor(1, 1, 2, 10.0), battery(2, 3, 0, 9.0, 0.5), resistor(3, 3, 4, 10.0)]);
    assert!(rail_graphs(&p).is_empty());
    // Each supply's return on the other's rail: stacked, a cycle.
    let p = program(3, vec![psu(0, 1, 2, 5.0, 0.1), psu(1, 2, 1, 5.0, 0.1), resistor(2, 1, 0, 100.0)]);
    let g = &rail_graphs(&p)[0];
    assert!(g.stacked && g.cycle);
    assert!(g.order.is_empty());
    // A one-hub program is never graphed.
    assert!(rail_graphs(&program(2, vec![battery(0, 1, 0, 9.0, 0.5), resistor(1, 1, 0, 100.0)])).is_empty());
}
