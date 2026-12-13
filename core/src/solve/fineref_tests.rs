//! W3-D1c: every device current (and node voltage) of junction + RC boards
//! against an independent fine reference.
//!
//! The reference is a small nodal integrator written here, never the
//! engine's: the trapezoid rule on each capacitor's charge with Newton on the
//! node voltages at a fixed 5 ns step that lands on every source corner,
//! switch time and sample (checked against 10 ns: within 0.1 W0 or the
//! board refuses itself). Device laws: w3-classic-semantics.md 2.1's guarded
//! Shockley law at the ambient (vSat, the 1e-12 junction GMIN), 1e-12 node
//! shunts, a capacitor as C behind its ESR with its leakage across its
//! terminals (its reported current is the terminal current), a closed switch
//! 1 mohm. W0: 100 uV + 1e-3 |v|; 1 nA + 1e-3 |i|.
use crate::engine::Engine;
use crate::kinds;
use crate::program::{Device, Options, PinRecord, Program};

fn pin(node: usize) -> PinRecord {
    PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
}

#[derive(Clone, Copy)]
struct Law {
    is: f64,
    vtn: f64,
    vsat: f64,
}

impl Law {
    fn new(vf: f64, n: f64, i_rated: f64) -> Law {
        let vtn = n * 8.617333262145e-5 * 298.15;
        Law { is: i_rated * (-vf / vtn).exp(), vtn, vsat: (40.0 * vtn).max(vf + 5.0 * vtn).min(80.0 * vtn) }
    }
    fn i(&self, v: f64) -> f64 {
        let e = (v.min(self.vsat) / self.vtn).exp();
        self.is * (e - 1.0) + self.is * e / self.vtn * (v - self.vsat).max(0.0) + 1e-12 * v
    }
    fn g(&self, v: f64) -> f64 {
        self.is * (v.min(self.vsat) / self.vtn).exp() / self.vtn + 1e-12
    }
}

#[derive(Clone)]
enum Src {
    /// v1, v2, td, tr, tf, pw, per
    Pulse([f64; 7]),
    /// (time, level) steps from 0 V, applied with `set_params` at each time.
    Steps(Vec<(f64, f64)>),
}

impl Src {
    fn v(&self, t: f64) -> f64 {
        match self {
            Src::Pulse([v1, v2, td, tr, tf, pw, per]) => {
                if t < *td {
                    return *v1;
                }
                let tc = (t - td) % per;
                if tc < *tr {
                    v1 + (v2 - v1) * tc / tr
                } else if tc < tr + pw {
                    *v2
                } else if tc < tr + pw + tf {
                    v2 - (v2 - v1) * (tc - tr - pw) / tf
                } else {
                    *v1
                }
            }
            Src::Steps(s) => s.iter().filter(|(ts, _)| *ts <= t + 1e-15).last().map_or(0.0, |s| s.1),
        }
    }
    fn corners(&self, t_end: f64) -> Vec<f64> {
        match self {
            Src::Pulse([_, _, td, tr, tf, pw, per]) => {
                let mut out = Vec::new();
                let mut c = *td;
                while c < t_end {
                    for d in [0.0, *tr, tr + pw, tr + pw + tf] {
                        out.push(c + d);
                    }
                    c += per;
                }
                out
            }
            Src::Steps(s) => s.iter().map(|s| s.0).collect(),
        }
    }
}

#[derive(Clone)]
enum El {
    Src(usize, Src),
    R(usize, usize, f64),
    /// a, b, C, esr, leakage (0 = none)
    C(usize, usize, f64, f64, f64),
    J(usize, usize, Law, u32, [f64; 3]),
    /// a, b, closed over [from, to)
    Sw(usize, usize, f64, f64),
}

struct Board {
    name: &'static str,
    nodes: usize,
    els: Vec<El>,
    t_end: f64,
    samples: Vec<f64>,
    /// The reference's step (5 ns unless the board's fastest scale allows more); checked against twice it.
    ref_h: f64,
}

impl Board {
    fn esr(&self, d: usize) -> f64 {
        if let El::C(_, _, _, esr, _) = self.els[d] { esr } else { unreachable!() }
    }

    fn program(&self) -> Program {
        let devices = self
            .els
            .iter()
            .enumerate()
            .map(|(ci, e)| match e {
                El::Src(a, Src::Pulse(p)) => Device { kind: kinds::PULSE_SOURCE, component_index: ci, pins: vec![pin(*a), pin(0)], params: p.to_vec(), blob: vec![0.0] },
                El::Src(a, Src::Steps(_)) => Device { kind: kinds::VOLTAGE_SOURCE, component_index: ci, pins: vec![pin(*a), pin(0)], params: vec![0.0], blob: vec![] },
                El::R(a, b, r) => Device { kind: kinds::RESISTOR, component_index: ci, pins: vec![pin(*a), pin(*b)], params: vec![*r], blob: vec![] },
                El::C(a, b, c, esr, leak) => Device { kind: kinds::CAPACITOR, component_index: ci, pins: vec![pin(*a), pin(*b)], params: vec![*c, *esr, *leak], blob: vec![] },
                El::J(a, b, _, kind, p) => Device { kind: *kind, component_index: ci, pins: vec![pin(*a), pin(*b)], params: vec![p[0], p[1], p[2], 0.0, 0.0, 0.0], blob: vec![] },
                El::Sw(a, b, _, _) => Device { kind: kinds::SWITCH, component_index: ci, pins: vec![pin(*a), pin(*b)], params: vec![0.0], blob: vec![] },
            })
            .collect();
        Program { carry: Vec::new(), node_count: self.nodes as u32 as usize, options: Options::default(), digital_slot_count: 1, channel_slot_count: 0, devices }
    }

    /// Host-side actions (set_params triples) due at time t: source steps and switch flips.
    fn actions(&self) -> Vec<(f64, (u32, u32, f64))> {
        let mut out = Vec::new();
        for (d, e) in self.els.iter().enumerate() {
            match e {
                El::Src(_, Src::Steps(s)) => out.extend(s.iter().map(|&(t, v)| (t, (d as u32, 0, v)))),
                El::Sw(_, _, from, to) => {
                    out.push((*from, (d as u32, 0, 1.0)));
                    if to.is_finite() {
                        out.push((*to, (d as u32, 0, 0.0)));
                    }
                }
                _ => {}
            }
        }
        out.sort_by(|a, b| a.0.total_cmp(&b.0));
        out
    }

    /// Breakpoints the reference lands on.
    fn breaks(&self) -> Vec<f64> {
        let mut b: Vec<f64> = self.samples.clone();
        for e in &self.els {
            match e {
                El::Src(_, s) => b.extend(s.corners(self.t_end)),
                El::Sw(_, _, from, to) => {
                    b.push(*from);
                    b.push(*to);
                }
                _ => {}
            }
        }
        b.retain(|t| *t > 0.0 && *t <= self.t_end + 1e-15);
        b.sort_by(f64::total_cmp);
        b.dedup_by(|a, b| (*a - *b).abs() < 1e-15);
        b
    }

    /// The reference at step `h`: per sample, (node voltages, device currents a -> b).
    fn reference(&self, h: f64) -> Vec<(Vec<f64>, Vec<f64>)> {
        // Unknowns: nodes 1..nodes, then one internal plate node per capacitor with ESR.
        let n = self.nodes;
        let mut plate: Vec<usize> = self.els.iter().map(|e| if let El::C(a, ..) = e { *a } else { 0 }).collect();
        let mut m = n;
        for (d, e) in self.els.iter().enumerate() {
            if let El::C(_, _, _, esr, _) = e {
                if *esr > 0.0 {
                    plate[d] = m;
                    m += 1;
                }
            }
        }
        let mut vc = vec![0.0f64; self.els.len()];
        let mut ic = vec![0.0f64; self.els.len()];
        let mut x = vec![0.0f64; m];
        // Hold every capacitor at its charge voltage (`None`) or take a trapezoid step of `hh`;
        // `ts` is when the switches and stepped sources are read (the left limit inside a step).
        let solve = |x: &mut Vec<f64>, tn: f64, ts: f64, step: Option<f64>, vc: &[f64], ic: &[f64]| -> Vec<f64> {
            let mut held = vec![false; m];
            for e in &self.els {
                if let El::Src(a, s) = e {
                    x[*a] = match s {
                        Src::Pulse(_) => s.v(tn),
                        Src::Steps(_) => s.v(ts),
                    };
                    held[*a] = true;
                }
            }
            let free: Vec<usize> = (1..m).filter(|&k| !held[k]).collect();
            let mut hold_i = vec![0.0f64; self.els.len()];
            for _ in 0..100 {
                let mut f = vec![0.0f64; m];
                let mut jac = vec![vec![0.0f64; m]; m];
                let mut add = |a: usize, b: usize, i: f64, g: f64| {
                    if a != 0 {
                        f[a] += i;
                        jac[a][a] += g;
                        jac[a][b] -= g;
                    }
                    if b != 0 {
                        f[b] -= i;
                        jac[b][b] += g;
                        jac[b][a] -= g;
                    }
                };
                for k in 1..m {
                    add(k, 0, 1e-12 * x[k], 1e-12);
                }
                for (d, e) in self.els.iter().enumerate() {
                    match e {
                        El::Src(..) => {}
                        El::R(a, b, r) => add(*a, *b, (x[*a] - x[*b]) / r, 1.0 / r),
                        El::Sw(a, b, from, to) => {
                            if ts >= *from && ts < *to {
                                add(*a, *b, (x[*a] - x[*b]) / 1e-3, 1e3);
                            }
                        }
                        El::J(a, b, l, _, _) => {
                            let v = x[*a] - x[*b];
                            add(*a, *b, l.i(v), l.g(v));
                        }
                        El::C(a, b, c, esr, leak) => {
                            if *leak > 0.0 {
                                add(*a, *b, (x[*a] - x[*b]) / leak, 1.0 / leak);
                            }
                            let p = plate[d];
                            if p != *a {
                                add(*a, p, (x[*a] - x[p]) / esr, 1.0 / esr);
                            }
                            match step {
                                None => {
                                    hold_i[d] = 1e9 * (x[p] - x[*b] - vc[d]);
                                    add(p, *b, hold_i[d], 1e9);
                                }
                                Some(hh) => {
                                    let g = 2.0 * c / hh;
                                    add(p, *b, g * (x[p] - x[*b] - vc[d]) - ic[d], g);
                                }
                            }
                        }
                    }
                }
                let q = free.len();
                let mut a: Vec<Vec<f64>> = free.iter().map(|&r| free.iter().map(|&c| jac[r][c]).chain([f[r]]).collect()).collect();
                for col in 0..q {
                    let p = (col..q).max_by(|&i, &j| a[i][col].abs().total_cmp(&a[j][col].abs())).unwrap();
                    a.swap(col, p);
                    for r in 0..q {
                        if r != col {
                            let k = a[r][col] / a[col][col];
                            for c in col..=q {
                                a[r][c] -= k * a[col][c];
                            }
                        }
                    }
                }
                let mut big = 0.0f64;
                for (i, &k) in free.iter().enumerate() {
                    let dx = a[i][q] / a[i][i];
                    x[k] -= dx;
                    big = big.max(dx.abs());
                }
                if big < 1e-14 {
                    break;
                }
            }
            hold_i
        };
        // Each element's current a -> b at the solved `x`; a capacitor's is its capacitive current (no leakage), from
        // its ESR, or with no ESR from the KCL at its plate (no other capacitor shares one on these boards).
        let branch = |x: &[f64], ts: f64| -> Vec<f64> {
            let mut out: Vec<f64> = self
                .els
                .iter()
                .enumerate()
                .map(|(d, e)| match e {
                    El::Src(..) => 0.0,
                    El::R(a, b, r) => (x[*a] - x[*b]) / r,
                    El::Sw(a, b, from, to) => if ts >= *from && ts < *to { (x[*a] - x[*b]) / 1e-3 } else { 0.0 },
                    El::J(a, b, l, _, _) => l.i(x[*a] - x[*b]),
                    El::C(a, _, _, esr, _) => if plate[d] != *a { (x[*a] - x[plate[d]]) / esr } else { f64::NAN },
                })
                .collect();
            for (d, e) in self.els.iter().enumerate() {
                if let El::C(a, b, _, _, leak) = e {
                    if out[d].is_nan() {
                        let mut leaving = 1e-12 * x[*a] + if *leak > 0.0 { (x[*a] - x[*b]) / leak } else { 0.0 };
                        for (k, o) in self.els.iter().enumerate() {
                            let (oa, ob) = match o {
                                El::R(oa, ob, _) | El::Sw(oa, ob, ..) | El::J(oa, ob, ..) => (*oa, *ob),
                                El::C(oa, ob, ..) if k != d => (*oa, if plate[k] != *oa { plate[k] } else { *ob }),
                                _ => continue,
                            };
                            let i = if matches!(o, El::C(..)) && plate[k] != oa { (x[oa] - x[plate[k]]) / self.esr(k) } else { out[k] };
                            if oa == *a {
                                leaving += i;
                            }
                            if ob == *a {
                                leaving -= i;
                            }
                        }
                        out[d] = -leaving;
                    }
                }
            }
            out
        };
        // t = 0: every capacitor discharged, its current what the network sends it.
        solve(&mut x, 0.0, 0.0, None, &vc, &ic);
        ic = branch(&x, 0.0);
        let corners: Vec<f64> = {
            let mut c: Vec<f64> = self.breaks().into_iter().filter(|t| !self.samples.iter().any(|s| (s - t).abs() < 1e-15)).collect();
            c.extend(self.breaks().into_iter().filter(|t| self.els.iter().any(|e| match e {
                El::Src(_, s) => s.corners(self.t_end).iter().any(|c| (c - t).abs() < 1e-15),
                El::Sw(_, _, a, b) => (a - t).abs() < 1e-15 || (b - t).abs() < 1e-15,
                _ => false,
            })));
            c
        };
        let breaks = self.breaks();
        let mut out = Vec::new();
        let mut t = 0.0f64;
        for &tb in &breaks {
            while t < tb - 1e-15 {
                let tn = (t + h).min(tb);
                let hh = tn - t;
                solve(&mut x, tn, tn - 1e-12, Some(hh), &vc, &ic);
                ic = branch(&x, tn - 1e-12);
                for (d, e) in self.els.iter().enumerate() {
                    if let El::C(_, b, c, _, _) = e {
                        let _ = c;
                        vc[d] = x[plate[d]] - x[*b];
                    }
                }
                t = tn;
            }
            t = tb;
            // At a corner, a switch flip or a source step the capacitor currents restart from the network (the
            // trapezoid's history would ring); the charges carry over.
            if corners.iter().any(|c| (c - tb).abs() < 1e-15) {
                solve(&mut x, tb, tb, None, &vc, &ic);
                ic = branch(&x, tb);
            }
            if self.samples.iter().any(|s| (s - tb).abs() < 1e-15) {
                let br = branch(&x, tb);
                let cur = self
                    .els
                    .iter()
                    .enumerate()
                    .map(|(d, e)| match e {
                        El::Src(..) => f64::NAN,
                        El::C(a, b, _, _, leak) => br[d] + if *leak > 0.0 { (x[*a] - x[*b]) / leak } else { 0.0 },
                        _ => br[d],
                    })
                    .collect();
                out.push((x[..n].to_vec(), cur));
            }
        }
        out
    }
}

fn grid(t0: f64, dt: f64, k: usize) -> Vec<f64> {
    (0..k).map(|i| ((t0 + i as f64 * dt) * 1e9).round() / 1e9).collect()
}

fn diode_law(kind: u32) -> (Law, [f64; 3]) {
    let p = if kind == kinds::DIODE { [0.7, 1.0, 1.0] } else { [0.3, 1.0, 1.0] };
    (Law::new(p[0], p[1], p[2]), p)
}

fn led(a: usize, b: usize, vf: f64) -> El {
    let p = [vf, 2.0, 0.05];
    El::J(a, b, Law::new(p[0], p[1], p[2]), kinds::LED, p)
}

fn off_junction(a: usize, b: usize) -> El {
    let p = [100.0, 2.0, 0.05];
    El::J(a, b, Law::new(p[0], p[1], p[2]), kinds::LED, p)
}

fn skeleton(name: &'static str, kind: u32) -> Board {
    let (l, p) = diode_law(kind);
    let mut samples = grid(2e-6, 2e-6, 100);
    samples.extend(grid(2e-4, 2e-4, 120));
    samples.dedup_by(|a, b| (*a - *b).abs() < 1e-15);
    Board {
        name,
        nodes: 4,
        els: vec![
            El::Src(1, Src::Pulse([-5.0, 5.0, 0.0, 1e-4, 1e-4, 2e-3, 4e-3])),
            El::J(1, 2, l, kind, p),
            El::R(2, 0, 1000.0),
            El::C(2, 0, 1e-6, 1.0, 1e7),
            El::Sw(2, 3, 0.01, 0.02),
            El::R(3, 0, 282.05),
        ],
        t_end: 0.024,
        samples,
        ref_h: 5e-9,
    }
}

fn boards() -> Vec<Board> {
    let fine_then_coarse = |a: f64, k: usize, b: f64, j: usize| {
        let mut s = grid(a, a, k);
        s.extend(grid(a * k as f64 + b, b, j));
        s
    };
    vec![
        skeleton("diode skeleton", kinds::DIODE),
        skeleton("schottky skeleton", kinds::SCHOTTKY_DIODE),
        // A ramped pulse through 220 ohm into a red LED with 10 uF across it.
        Board { name: "led ramp rc", nodes: 3, els: vec![El::Src(1, Src::Pulse([0.0, 5.0, 1e-4, 1e-3, 1e-3, 2e-3, 6e-3])), El::R(1, 2, 220.0), led(2, 0, 1.8), El::C(2, 0, 10e-6, 0.0, 0.0)], t_end: 0.012, ref_h: 5e-9, samples: fine_then_coarse(5e-6, 400, 1e-4, 100) },
        // A 5 V step charging 47 uF (ESR 0.1) through 47 ohm, the cap lighting a red LED through 330 ohm; off at 3 ms.
        Board { name: "led cap step", nodes: 4, els: vec![El::Src(1, Src::Steps(vec![(1e-4, 5.0), (3e-3, 0.0)])), El::R(1, 2, 47.0), El::C(2, 0, 47e-6, 0.1, 0.0), El::R(2, 3, 330.0), led(3, 0, 1.8)], t_end: 0.01, ref_h: 5e-9, samples: fine_then_coarse(1e-5, 100, 1e-4, 90) },
        // A square-ish pulse (20 us edges) through 470 ohm into 4.7 uF, driving a green LED through 100 ohm.
        Board { name: "led pwm rc", nodes: 4, els: vec![El::Src(1, Src::Pulse([0.0, 5.0, 0.0, 2e-5, 2e-5, 5e-4, 1e-3])), El::R(1, 2, 470.0), El::C(2, 0, 4.7e-6, 0.0, 0.0), El::R(2, 3, 100.0), led(3, 0, 2.1)], t_end: 0.005, ref_h: 5e-9, samples: fine_then_coarse(5e-6, 200, 5e-5, 80) },
        // A 9 V step into 1 k and 22 uF (ESR 0.5); a switch at 2 ms adds a red LED through 470 ohm.
        Board { name: "led switch rc", nodes: 4, els: vec![El::Src(1, Src::Steps(vec![(5e-5, 9.0)])), El::R(1, 2, 1000.0), El::C(2, 0, 22e-6, 0.5, 0.0), El::Sw(2, 3, 2e-3, 6e-3), led(3, 0, 1.8)], t_end: 0.008, ref_h: 5e-9, samples: fine_then_coarse(1e-5, 100, 1e-4, 70) },
        // Two red LEDs antiparallel with 1 uF, fed a +-4 V trapezoid through 150 ohm.
        Board { name: "led antiparallel rc", nodes: 3, els: vec![El::Src(1, Src::Pulse([-4.0, 4.0, 0.0, 1e-3, 1e-3, 1e-3, 4e-3])), El::R(1, 2, 150.0), led(2, 0, 1.8), led(0, 2, 1.8), El::C(2, 0, 1e-6, 0.0, 0.0)], t_end: 0.008, ref_h: 5e-9, samples: fine_then_coarse(5e-6, 200, 5e-5, 140) },
        // A differentiator: a ramped pulse through 100 ohm and 10 uF in series flashing a red LED.
        Board { name: "led series cap", nodes: 4, els: vec![El::Src(1, Src::Pulse([0.0, 5.0, 1e-4, 2e-4, 2e-4, 3e-3, 6e-3])), El::R(1, 2, 100.0), El::C(2, 3, 10e-6, 0.0, 0.0), led(3, 0, 1.8), El::R(3, 0, 10e3)], t_end: 0.012, ref_h: 5e-9, samples: fine_then_coarse(5e-6, 200, 1e-4, 110) },
        // A half-wave rectifier: a +-5 V trapezoid through a diode into 47 uF (ESR 0.2) and 1 k.
        Board { name: "diode rectifier", nodes: 3, els: vec![El::Src(1, Src::Pulse([-5.0, 5.0, 0.0, 5e-4, 5e-4, 5e-4, 2e-3])), { let (l, p) = diode_law(kinds::DIODE); El::J(1, 2, l, kinds::DIODE, p) }, El::C(2, 0, 47e-6, 0.2, 0.0), El::R(2, 0, 1000.0)], t_end: 0.008, ref_h: 5e-9, samples: fine_then_coarse(5e-6, 200, 5e-5, 140) },
        // Control, no junction: the diode skeleton's tail (1 k, 1 uF with ESR 1 and leakage 10 M, 282.05 ohm switched
        // in) charged from 5 V through a switch that opens at 1 ms.
        Board { name: "skeleton tail (linear)", nodes: 4, els: vec![El::Src(1, Src::Steps(vec![(1e-6, 5.0)])), El::Sw(1, 2, 0.0, 1e-3), El::R(2, 0, 1000.0), El::C(2, 0, 1e-6, 1.0, 1e7), El::Sw(2, 3, 5e-4, f64::INFINITY), El::R(3, 0, 282.05)], t_end: 0.003, ref_h: 5e-9, samples: fine_then_coarse(1e-5, 100, 1e-4, 20) },
        // The same tail with a diode reverse-biased across it (pA): iterated, so stepped by TR-BDF2.
        Board { name: "skeleton tail + off diode", nodes: 4, els: vec![El::Src(1, Src::Steps(vec![(1e-6, 5.0)])), El::Sw(1, 2, 0.0, 1e-3), El::R(2, 0, 1000.0), El::C(2, 0, 1e-6, 1.0, 1e7), El::Sw(2, 3, 5e-4, f64::INFINITY), El::R(3, 0, 282.05), { let (l, p) = diode_law(kinds::DIODE); El::J(0, 2, l, kinds::DIODE, p) }], t_end: 0.003, ref_h: 5e-9, samples: fine_then_coarse(1e-5, 100, 1e-4, 20) },
        // W3-D2's t2 RC control (coordinator, 2026-12-14): a 5 ms ramp to 12 V through 100 ohm onto 10 uF with a
        // junction that never conducts (two LED-law junctions at vf 100 V, antiparallel), on 1 ms stops.
        Board { name: "t2 rc uni (off junction)", nodes: 3, els: vec![El::Src(1, Src::Pulse([0.0, 12.0, 0.0, 5e-3, 5e-3, 1e-2, 5e-2])), El::R(1, 2, 100.0), off_junction(2, 0), off_junction(0, 2), El::C(2, 0, 10e-6, 0.0, 0.0)], t_end: 0.06, ref_h: 1e-7, samples: grid(1e-3, 1e-3, 60) },
        Board { name: "t2 rc bi (off junction)", nodes: 3, els: vec![El::Src(1, Src::Pulse([-12.0, 12.0, 0.0, 5e-3, 5e-3, 1e-2, 5e-2])), El::R(1, 2, 100.0), off_junction(2, 0), off_junction(0, 2), El::C(2, 0, 10e-6, 0.0, 0.0)], t_end: 0.06, ref_h: 1e-7, samples: grid(1e-3, 1e-3, 60) },
        // Control, no junction: a ramped pulse through 1 k into 1 uF.
        Board { name: "rc ramp (linear)", nodes: 3, els: vec![El::Src(1, Src::Pulse([0.0, 5.0, 1e-4, 1e-4, 1e-4, 1e-3, 2e-3])), El::R(1, 2, 1000.0), El::C(2, 0, 1e-6, 0.0, 0.0)], t_end: 0.004, ref_h: 5e-9, samples: fine_then_coarse(5e-6, 100, 5e-5, 70) },
    ]
}

/// Per board: worst node-voltage W0, worst current W0 (device, time, core, reference), samples over 1 W0.
fn judge(b: &Board) -> (f64, (f64, usize, f64, f64, f64), usize, f64) {
    let rf = b.reference(b.ref_h);
    let rc = b.reference(2.0 * b.ref_h);
    let w0v = |a: f64, r: f64| (a - r).abs() / (1e-4 + 1e-3 * r.abs());
    let w0i = |a: f64, r: f64| (a - r).abs() / (1e-9 + 1e-3 * r.abs());
    let mut self_check = 0.0f64;
    for (f, c) in rf.iter().zip(&rc) {
        for k in 1..f.0.len() {
            self_check = self_check.max(w0v(c.0[k], f.0[k]));
        }
        for d in 0..f.1.len() {
            if f.1[d].is_finite() {
                self_check = self_check.max(w0i(c.1[d], f.1[d]));
            }
        }
    }
    assert!(self_check < 0.1, "{}: reference self-check {self_check:.3} W0", b.name);
    let mut e = Engine::load(&b.program()).expect("loads");
    let acts = b.actions();
    let mut ai = 0;
    let (mut wv, mut wi, mut over) = (0.0f64, (0.0f64, 0usize, 0.0, 0.0, 0.0), 0usize);
    for (s, (v, i)) in b.samples.iter().zip(&rf) {
        while ai < acts.len() && acts[ai].0 <= *s + 1e-15 {
            e.advance(acts[ai].0).expect("advances");
            e.set_params(&[acts[ai].1]).expect("sets");
            ai += 1;
        }
        e.advance(*s).expect("advances");
        let mut bad = false;
        let dump = std::env::var("FINEREF_DUMP").is_ok();
        for k in 1..v.len() {
            let w = w0v(e.voltages()[k], v[k]);
            if dump && w > 1.0 {
                println!("  {} t {s:.6e} node {k} core {:.9e} ref {:.9e} {w:.2} W0", b.name, e.voltages()[k], v[k]);
            }
            wv = wv.max(w);
            bad |= w > 1.0;
        }
        for d in 0..i.len() {
            if i[d].is_finite() {
                let w = w0i(e.currents()[d], i[d]);
                if dump && w > 1.0 {
                    println!("  {} t {s:.6e} dev {d} core {:.9e} ref {:.9e} {w:.2} W0", b.name, e.currents()[d], i[d]);
                }
                if w > wi.0 {
                    wi = (w, d, *s, e.currents()[d], i[d]);
                }
                bad |= w > 1.0;
            }
        }
        over += bad as usize;
    }
    (wv, wi, over, e.stat(10))
}

/// W3-D1c: every junction + RC board's node voltages and device currents within W0 of its fine reference at every
/// sample (the diode and Schottky skeletons, six LED boards, a rectifier, W3-D2's t2 RC control), and the linear
/// controls as they were. `W3D1C_MODE=0` runs the step control before W3-D1c (ship-logs/w3d1c/m0-before.log);
/// `W3D1C_MODE=15` the W3-D1c/d control before W3-D1f's TR-BDF2 halves (the off-diode tail 86.5 W0, f/failfirst-tail.log).
#[test]
fn w3d1c_junction_rc_boards_against_their_fine_references() {
    let only = std::env::var("FINEREF_ONLY").ok();
    let mut failures: Vec<String> = Vec::new();
    for b in boards() {
        if only.as_deref().is_some_and(|o| !b.name.contains(o)) {
            continue;
        }
        let (wv, wi, over, steps) = judge(&b);
        println!("FINEREF {:<22} v {:>8.3} W0 | i {:>8.3} W0 dev {} at {:.6e} (core {:.6e} ref {:.6e}) | {}/{} samples over | {} steps", b.name, wv, wi.0, wi.1, wi.2, wi.3, wi.4, over, b.samples.len(), steps);
        // Reported, not held: 9 us after a 5 A step through 1 mohm into 1 ohm ESR, c1's current is e^-9 of its
        // start, and W0 asks 1e-3 of that (130.8 W0 before W3-D1c, 87.6 after; NOTES).
        // W3-D1f: the off-diode tail is held too (86.5 W0 before: TR-BDF2 pairs judged against backward Euler halves).
        failures.extend((wv > 1.0 || wi.0 > 1.0).then(|| format!("{}: v {wv:.3} W0, i {:.3} W0 (device {} at {:e} s)", b.name, wi.0, wi.1, wi.2)));
    }
    assert!(failures.is_empty(), "off the fine reference: {failures:#?}");
}

/// Diagnostic: the stepped steps of one board up to `FINEREF_STEPS_TO` s (not a check).
#[test]
fn w3d1c_step_log() {
    let Ok(name) = std::env::var("FINEREF_STEPS") else { return };
    let to: f64 = std::env::var("FINEREF_STEPS_TO").ok().and_then(|v| v.parse().ok()).unwrap_or(2e-5);
    let b = boards().into_iter().find(|b| b.name.contains(name.as_str())).expect("board");
    crate::solve::stepped::STEP_LOG.with(|l| *l.borrow_mut() = Some(Vec::new()));
    let mut e = Engine::load(&b.program()).expect("loads");
    for (t, a) in b.actions() {
        if t > to {
            break;
        }
        e.advance(t).expect("advances");
        e.set_params(&[a]).expect("sets");
    }
    e.advance(to).expect("advances");
    crate::solve::stepped::STEP_LOG.with(|l| {
        for r in l.borrow().as_ref().unwrap() {
            println!("STEP p{} t {:.6e} h {:.3e} ratio {:.3} method {} trbdf2 {} extrap {} be_next {} vc {:?}", r.p_idx, r.t_end, r.h, r.ratio, r.method, r.trbdf2, r.extrap, r.be_next, r.vc);
        }
    });
}
