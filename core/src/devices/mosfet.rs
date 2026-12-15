//! W3-T2: `nmos` and `pmos` on the device kernel (D-K, R120; `kernel.rs`).
//! Classic's `mosfetModel` (semiconductors.ts) over `stampMOSFET`
//! (elements.ts): a level-1 Shichman-Hodges channel, the intrinsic body
//! diode (bulk tied to source) and constant `Cgs`, `Cgd`
//! (w3-classic-semantics.md section 4).
//!
//! Terminals are the record's pins `[D, G, S]`. The channel is evaluated at
//! the iterate with classic's three regions and its `GMIN_M` floor on `gds`
//! (in the Jacobian only: the companion is anchored at the channel current,
//! so the floor carries no current). The reverse law is classic's, measured
//! from the NAMED source (Q-W3-17: mirrored, a divergence entry for the
//! symmetric law). No limiter, as classic (Q-W3-19): the body diode's
//! exponential continues along its tangent past `40 Vt`, so no iterate
//! overflows it.
//!
//! The body diode is classic's `stampDiodeShockley` with `Is` putting exactly
//! 1 A at `bodyDiodeVf` (de-rated to the ambient by `junctionVf`), `n = 1`,
//! the default `vSat = 40 Vt` (Q-W3-22) and `GMIN_D`.
//!
//! `Cgs` and `Cgd` are the kind's charge (`DYNAMIC`): `q_G = Cgs vGS + Cgd
//! vGD`, `q_S = -Cgs vGS`, `q_D = -Cgd vGD`, integrated by the stepped
//! solver. Classic integrates them by backward Euler about the last accepted
//! `(vGS, vGD)` and zeroes them in a DC solve; the core's DC solve carries no
//! charge current, and its step is the solver's (R172: agreement within W0,
//! not bit-equality).
//!
//! The reported current is classic's: into the drain, the channel plus the
//! body diode (no GMIN) plus the `Cgd` charge current; `Cgs` never reaches
//! the drain (Q-W3-21).

use crate::devices::kernel::{DeviceKernel, Eval, Want};
use crate::devices::led::{junction_forward_voltage, thermal_voltage, JunctionLaw, GMIN_D};
use crate::kinds::{self, mos_param};
use crate::program::Device;

/// Classic's `GMIN_M` (EL:1238): the channel's `gds` floor.
pub(crate) const GMIN_M: f64 = 1e-12;

/// One MOSFET's law at its load's ambient, from its resolved record.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Mos {
    /// +1 NMOS, -1 PMOS.
    pub pol: f64,
    pub vto: f64,
    pub k: f64,
    pub lambda: f64,
    pub cgs: f64,
    pub cgd: f64,
    /// The body diode at the ambient (anode S, cathode D for an NMOS; D, S
    /// for a PMOS).
    pub body: JunctionLaw,
    /// The overcurrent warning's rating (A); 0: none.
    pub i_c_max: f64,
}

/// Classic's channel law at `(vgs, vds)` in the device's own polarity:
/// `(id, gm, gds)`, `gds` floored at [`GMIN_M`] (`stampMOSFET`, EL:1231-1259).
pub(crate) fn channel(vgs: f64, vds: f64, vto: f64, k: f64, lambda: f64) -> (f64, f64, f64) {
    let vov = vgs - vto;
    if vov <= 0.0 {
        return (0.0, 0.0, GMIN_M);
    }
    if vds < vov {
        let r = 2.0 * vov * vds - vds * vds;
        let m = 1.0 + lambda * vds;
        let id = k * r * m;
        let gm = 2.0 * k * vds * m;
        let mut gds = k * (2.0 * vov - 2.0 * vds) * m + k * r * lambda;
        if gds < GMIN_M {
            gds = GMIN_M;
        }
        (id, gm, gds)
    } else {
        let m = 1.0 + lambda * vds;
        let id = k * vov * vov * m;
        let gm = 2.0 * k * vov * m;
        let mut gds = k * vov * vov * lambda;
        if gds < GMIN_M {
            gds = GMIN_M;
        }
        (id, gm, gds)
    }
}

impl Mos {
    /// From an `nmos` / `pmos` record at the load's ambient `t_c`.
    pub(crate) fn from_device(device: &Device, t_c: f64) -> Mos {
        let p = &device.params;
        let vt = thermal_voltage(t_c);
        let vf = junction_forward_voltage(p[mos_param::BODY_VF], t_c);
        // `shockleyIsFromVf(vf, 1, 1, vt)`.
        let is = 1.0 * (-vf / (1.0 * vt)).exp();
        Mos {
            pol: if device.kind == kinds::PMOS { -1.0 } else { 1.0 },
            vto: p[mos_param::VTO],
            k: p[mos_param::K],
            lambda: p[mos_param::LAMBDA],
            cgs: p[mos_param::CGS],
            cgd: p[mos_param::CGD],
            body: JunctionLaw { vtn: vt, is, vsat: 40.0 * vt },
            i_c_max: p[mos_param::I_C_MAX],
        }
    }

    /// The body diode's `(anode, cathode)` terminals.
    fn body_terminals(&self) -> (usize, usize) {
        if self.pol > 0.0 {
            (S, D)
        } else {
            (D, S)
        }
    }
}

/// Terminal order: the record's pins.
const D: usize = 0;
const G: usize = 1;
const S: usize = 2;

impl DeviceKernel for Mos {
    const PINS: usize = 3;
    const INTERNAL: usize = 0;
    const DYNAMIC: bool = true;
    const REGIMES: u8 = 1;
    type State = ();

    fn eval(&self, v: &[f64], _st: &(), _regime: u8, want: Want, out: &mut Eval) {
        let pol = self.pol;
        let (id, gm, gds) = channel(pol * (v[G] - v[S]), pol * (v[D] - v[S]), self.vto, self.k, self.lambda);
        let id_actual = pol * id;
        out.i[D] = id_actual;
        out.i[S] = -id_actual;
        if want.jacobian {
            out.g[D][G] = gm;
            out.g[D][D] = gds;
            out.g[D][S] = -gm - gds;
            out.g[S][G] = -gm;
            out.g[S][D] = -gds;
            out.g[S][S] = gm + gds;
        }
        let (a, c) = self.body_terminals();
        let vbd = v[a] - v[c];
        let ibd = self.body.current(vbd) + GMIN_D * vbd;
        out.i[a] += ibd;
        out.i[c] -= ibd;
        if want.jacobian {
            let (g, _) = self.body.companion(vbd);
            out.g[a][a] += g;
            out.g[c][c] += g;
            out.g[a][c] -= g;
            out.g[c][a] -= g;
        }
        if want.charge {
            let (vgs, vgd) = (v[G] - v[S], v[G] - v[D]);
            out.q[G] = self.cgs * vgs + self.cgd * vgd;
            out.q[S] = -self.cgs * vgs;
            out.q[D] = -self.cgd * vgd;
            out.c[G][G] = self.cgs + self.cgd;
            out.c[G][S] = -self.cgs;
            out.c[G][D] = -self.cgd;
            out.c[S][G] = -self.cgs;
            out.c[S][S] = self.cgs;
            out.c[D][G] = -self.cgd;
            out.c[D][D] = self.cgd;
        }
    }

    fn constant_charge(&self) -> bool {
        true
    }

    /// `Cgs` couples G and S, `Cgd` G and D; nothing reaches the datum.
    fn charge_couples(&self, t: usize, u: Option<usize>) -> bool {
        match u.map(|u| (t.min(u), t.max(u))) {
            Some((G, S)) => self.cgs > 0.0,
            Some((D, G)) => self.cgd > 0.0,
            _ => false,
        }
    }

    /// Classic's reported current (SC:946-975): into the drain, the channel
    /// and the body diode without its GMIN, plus the `Cgd` charge current
    /// the readout folds into `e`.
    fn element_current(&self, v: &[f64], e: &Eval) -> f64 {
        let (a, c) = self.body_terminals();
        e.i[D] + self.pol * GMIN_D * (v[a] - v[c])
    }
}

#[cfg(test)]
#[path = "mosfet_golden.rs"]
mod mosfet_golden;

#[cfg(test)]
mod tests {
    use super::mosfet_golden::GOLDEN_ROWS;
    use super::*;
    use crate::devices::kernel::{apply_charge, be_hist};
    use crate::program::PinRecord;

    fn pin(node: usize) -> PinRecord {
        PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
    }

    fn ulps(a: f64, b: f64) -> u64 {
        if a == b || (a.is_nan() && b.is_nan()) {
            return 0;
        }
        if a.signum() != b.signum() {
            return u64::MAX;
        }
        (a.to_bits() as i64 - b.to_bits() as i64).unsigned_abs()
    }

    /// The stamp from one evaluation at `x`, with classic's backward-Euler
    /// companion of the gate charge about the committed `(vgs, vgd)` when
    /// `h > 0` and not a DC solve: the matrix, the right-hand side `-(i - g
    /// x)` and its rounding scale, and the evaluation with the charge
    /// current folded in.
    fn stamp_of(k: &Mos, x: &[f64; 3], h: f64, gate: [f64; 2], dc: bool) -> ([f64; 9], [f64; 3], [f64; 3], Eval) {
        let mut e = Eval::ZERO;
        let charged = h > 0.0 && !dc;
        k.eval(x, &(), 0, Want { jacobian: true, charge: charged }, &mut e);
        if charged {
            // Any terminal voltages with classic's committed pair: G at 0.
            let mut prev = Eval::ZERO;
            k.eval(&[-gate[1], 0.0, -gate[0]], &(), 0, Want { jacobian: false, charge: true }, &mut prev);
            let hist: Vec<f64> = (0..3).map(|t| be_hist(prev.q[t], h)).collect();
            apply_charge(&mut e, 3, 1.0 / h, &hist);
        }
        let (mut a, mut b, mut scale) = ([0.0; 9], [0.0; 3], [0.0; 3]);
        for r in 0..3 {
            let mut rhs = e.i[r];
            scale[r] = e.i[r].abs();
            for c in 0..3 {
                a[r * 3 + c] = e.g[r][c];
                rhs -= e.g[r][c] * x[c];
                scale[r] += (e.g[r][c] * x[c]).abs();
            }
            b[r] = -rhs;
        }
        (a, b, scale, e)
    }

    /// Classic's `mosfetModel` handler (the stamp, and the reported current
    /// with its pre-commit `vgd`) replayed through the record, `from_device`
    /// and `eval` with the backward-Euler companion of the kernel's charge:
    /// the matrix within 4 ulp (a sum of a channel, a diode and two
    /// capacitor terms: 1e-12 abs where classic's own sum cancels), the
    /// right-hand side within 8 eps of its terms, the element current within
    /// 8 eps of its parts.
    #[test]
    fn t2_classic_mosfet_handler_golden_replays_through_the_kernel() {
        let (mut worst_ulp, mut worst_rhs, mut worst_i) = (0u64, 0.0f64, 0.0f64);
        for (n, &(kind, record, t_c, x, h, gate, dc, a_want, b_want, current)) in GOLDEN_ROWS.iter().enumerate() {
            let device = Device { kind, component_index: 0, pins: vec![pin(1), pin(2), pin(3)], params: record.to_vec(), blob: vec![] };
            assert!(crate::kinds::shape(kind).is_some_and(|s| (s.check)(3, &device.params, &[]).is_ok()), "row {n}: the record is accepted");
            assert_eq!(crate::devices::kernel::family_of(kind), Some(crate::devices::kernel::KernelFamily::Mos), "row {n}: the kind places as the MOS kernel");
            let k = Mos::from_device(&device, t_c);
            let (a, b, scale, e) = stamp_of(&k, &x, h, gate, dc != 0);
            for i in 0..9 {
                let u = ulps(a[i], a_want[i]);
                assert!(u <= 4 || (a[i] - a_want[i]).abs() <= 1e-24, "row {n}: matrix entry {i}: {} vs classic {} ({u} ulp)", a[i], a_want[i]);
                if u != u64::MAX {
                    worst_ulp = worst_ulp.max(u);
                }
            }
            for r in 0..3 {
                let off = (b[r] - b_want[r]).abs() / (f64::EPSILON * scale[r]).max(f64::MIN_POSITIVE);
                assert!(off <= 8.0, "row {n}: rhs {r}: {} vs classic {} ({off:.1} eps of {})", b[r], b_want[r], scale[r]);
                worst_rhs = worst_rhs.max(off);
            }
            let i = k.element_current(&x, &e);
            let iscale = e.i[0].abs() + scale[0] + current.abs();
            let off = (i - current).abs() / (f64::EPSILON * iscale).max(f64::MIN_POSITIVE);
            assert!(off <= 8.0, "row {n}: element current {i} vs classic {current} ({off:.1} eps of {iscale})");
            worst_i = worst_i.max(off);
        }
        println!("mos golden: {} rows, worst {worst_ulp} ulp, rhs worst {worst_rhs:.2} eps, current worst {worst_i:.2} eps", GOLDEN_ROWS.len());
    }

    /// The level-1 regions at a hand-computed point each (section 4.2), the
    /// C1 joint at `vDS = vOV`, and Q-W3-17's asymmetric reverse value.
    #[test]
    fn t2_channel_regions_and_the_reverse_law() {
        assert_eq!(channel(0.5, 3.0, 0.7, 0.02, 0.02), (0.0, 0.0, GMIN_M));
        let (id, gm, _) = channel(5.0, 3.0, 0.7, 0.02, 0.02);
        assert!((id - 0.02 * (2.0 * 4.3 * 3.0 - 9.0) * 1.06).abs() < 1e-15 && (gm - 2.0 * 0.02 * 3.0 * 1.06).abs() < 1e-15);
        let below = channel(5.0, 4.3 - 1e-9, 0.7, 0.02, 0.02);
        let above = channel(5.0, 4.3, 0.7, 0.02, 0.02);
        assert!((below.0 - above.0).abs() < 1e-9 && (below.1 - above.1).abs() < 1e-9 && (below.2 - above.2).abs() < 1e-9);
        assert!((channel(5.0, 3.0, 0.7, 0.02, 0.02).0 - 0.356).abs() < 5e-4);
        assert!((channel(5.0, -3.0, 0.7, 0.02, 0.02).0 + 0.654).abs() < 5e-4);
    }

    /// The body diode passes 1 A at `bodyDiodeVf` (Q-W3-22's anchor) and
    /// its current reaches the drain readout with the drain's sign.
    #[test]
    fn t2_the_body_diode_anchor_and_the_drain_readout() {
        for (kind, pol) in [(kinds::NMOS, 1.0), (kinds::PMOS, -1.0)] {
            let device = Device { kind, component_index: 0, pins: vec![pin(1), pin(2), pin(3)], params: vec![0.7, 0.02, 0.0, 0.0, 0.0, 0.7, 5.0], blob: vec![] };
            let k = Mos::from_device(&device, 25.0);
            assert!((k.body.current(0.7) - 1.0).abs() < 1e-11, "1 A less Is at the anchor");
            // Gate at the source: the channel is off; the drain 0.7 V on the
            // wrong side of the source.
            let x = [-pol * 0.7, 0.0, 0.0];
            let mut e = Eval::ZERO;
            k.eval(&x, &(), 0, Want::STAMP, &mut e);
            assert!((k.element_current(&x, &e) + pol * 1.0).abs() < 1e-11, "{kind}: {}", k.element_current(&x, &e));
        }
    }

    /// W3-T3: a kernel with classic's level-1 parameters and the given gate
    /// capacitances (`[vto 0.7, k 0.02, lambda, cgs, cgd, bodyDiodeVf 0.7,
    /// i_c_max 0]`).
    fn t3_kernel(kind: u32, lambda: f64, cgs: f64, cgd: f64) -> Mos {
        let device = Device { kind, component_index: 0, pins: vec![pin(1), pin(2), pin(3)], params: vec![0.7, 0.02, lambda, cgs, cgd, 0.7, 0.0], blob: vec![] };
        Mos::from_device(&device, 25.0)
    }

    fn t3_eval(k: &Mos, x: &[f64; 3]) -> Eval {
        let mut e = Eval::ZERO;
        k.eval(x, &(), 0, Want { jacobian: true, charge: true }, &mut e);
        e
    }

    /// W3-T3: cut-off, triode and saturation through the kernel (terminals
    /// D, G, S), each against the level-1 law written out by hand
    /// (w3-classic-semantics.md 4.2): cut-off carries nothing at and below
    /// `vto` (the `GMIN_M` floor is the Jacobian's only); the triode's
    /// `k (2 vov vds - vds^2)(1 + lambda vds)`; saturation's
    /// `k vov^2 (1 + lambda vds)`, whose slope in `vds` is exactly
    /// `k vov^2 lambda` (and flat at `lambda = 0`). The Jacobian is held to a
    /// central difference of the currents in every region.
    #[test]
    fn t3_cutoff_triode_and_saturation_with_lambda_by_hand() {
        let k = t3_kernel(kinds::NMOS, 0.02, 0.0, 0.0);
        let id = |vd: f64, vg: f64| {
            let e = t3_eval(&k, &[vd, vg, 0.0]);
            k.element_current(&[vd, vg, 0.0], &e)
        };
        // Cut-off: vGS 0.5 V and exactly vto; the drain 5 V up leaves only
        // the reverse-biased body diode (-Is, 1.6e-12 A).
        for vg in [0.0, 0.5, 0.7] {
            assert!(id(5.0, vg).abs() < 2e-12, "cut-off at vGS {vg}: {}", id(5.0, vg));
            assert_eq!(channel(vg, 5.0, 0.7, 0.02, 0.02), (0.0, 0.0, GMIN_M));
        }
        // Triode: vGS 3, vDS 1: vov 2.3, (4.6 - 1) * 1.02 * 0.02, plus the
        // reverse-biased body diode's Is (1.47e-12 A) into the drain.
        let is = k.body.is;
        let want = 0.02 * (2.0 * 2.3 * 1.0 - 1.0) * (1.0 + 0.02 * 1.0) + is;
        assert!((id(1.0, 3.0) - want).abs() <= 1e-15, "triode {} want {want}", id(1.0, 3.0));
        // Saturation: vGS 3, vDS 4 and 5: 0.02 * 2.3^2 * (1 + 0.02 vDS).
        for vds in [4.0, 5.0] {
            let want = 0.02 * 2.3 * 2.3 * (1.0 + 0.02 * vds) + is;
            assert!((id(vds, 3.0) - want).abs() <= 1e-15, "saturation at vDS {vds}: {} want {want}", id(vds, 3.0));
        }
        let slope = id(5.0, 3.0) - id(4.0, 3.0);
        assert!((slope - 0.02 * 2.3 * 2.3 * 0.02).abs() <= 1e-15, "lambda's slope {slope}");
        let flat = t3_kernel(kinds::NMOS, 0.0, 0.0, 0.0);
        let at = |vd: f64| flat.element_current(&[vd, 3.0, 0.0], &t3_eval(&flat, &[vd, 3.0, 0.0]));
        assert!((at(5.0) - at(4.0)).abs() <= 1e-15, "lambda 0 saturation is flat: {} {}", at(4.0), at(5.0));
        // The Jacobian against a central difference, in each region (the
        // cut-off's GMIN_M floor excepted: it is in the Jacobian only).
        for x in [[1.0, 3.0, 0.0], [4.0, 3.0, 0.0], [2.5, 2.0, 0.3]] {
            let e = t3_eval(&k, &x);
            for (col, _) in x.iter().enumerate() {
                let dh = 1e-6;
                let (mut up, mut dn) = (x, x);
                up[col] += dh;
                dn[col] -= dh;
                let fd = (t3_eval(&k, &up).i[D] - t3_eval(&k, &dn).i[D]) / (2.0 * dh);
                assert!((e.g[D][col] - fd).abs() <= 1e-7 * (1.0 + fd.abs()), "dI_D/dv{col} at {x:?}: {} fd {fd}", e.g[D][col]);
            }
        }
    }

    /// W3-T3: the body diode conducts one way and blocks the other, for both
    /// polarities. NMOS: source 0.7 V above the drain passes 1 A out of the
    /// drain (the anchor), 0.8 V passes `exp(0.1 / vt)` times as much; the
    /// drain 0.5, 5 and 30 V above the source (gate off) leaves the
    /// saturation current `Is` (1.47e-12 A) alone, flowing in at the drain.
    /// PMOS: the same at the opposite polarity.
    #[test]
    fn t3_the_body_diode_conducts_one_way_and_blocks_the_other() {
        let vt = thermal_voltage(25.0);
        for (kind, pol) in [(kinds::NMOS, 1.0), (kinds::PMOS, -1.0)] {
            let k = t3_kernel(kind, 0.02, 0.0, 0.0);
            let drain = |vd: f64| {
                let x = [pol * vd, 0.0, 0.0];
                k.element_current(&x, &t3_eval(&k, &x))
            };
            let is = (-0.7f64 / vt).exp();
            let fwd = |v: f64| is * ((v / vt).exp() - 1.0);
            for v in [0.6, 0.7, 0.8] {
                let got = drain(-v);
                assert!((got + pol * fwd(v)).abs() <= 1e-12 * fwd(v).max(1.0), "{kind} forward {v} V: {got} want {}", -pol * fwd(v));
            }
            for v in [0.5, 5.0, 30.0] {
                let got = drain(v);
                let leak = pol * is * (1.0 - (-v / vt).exp());
                assert!((got - leak).abs() <= 1e-6 * is && got.abs() <= 2e-12, "{kind} reverse {v} V must block: {got} want {leak}");
            }
        }
    }

    /// W3-T3: the PMOS is the NMOS at mirrored terminal voltages, exactly
    /// (equal as floats, a zero's sign aside): `i_P(v) = -i_N(-v)`, the Jacobian equal, the charges negated, at
    /// a grid of points through every region, both body-diode directions and
    /// the reverse law.
    #[test]
    fn t3_pmos_is_the_nmos_mirror_exactly() {
        let n = t3_kernel(kinds::NMOS, 0.02, 1e-9, 2e-10);
        let p = t3_kernel(kinds::PMOS, 0.02, 1e-9, 2e-10);
        let grid = [-5.0, -0.8, -0.3, 0.0, 0.4, 0.7, 1.3, 3.0, 5.0];
        for &vd in &grid {
            for &vg in &grid {
                for vs in [0.0, 0.6, -1.1] {
                    let x = [vd, vg, vs];
                    let m = [-vd, -vg, -vs];
                    let (en, ep) = (t3_eval(&n, &x), t3_eval(&p, &m));
                    for t in 0..3 {
                        assert!(ep.i[t] == -en.i[t], "i[{t}] at {x:?}");
                        assert!(ep.q[t] == -en.q[t], "q[{t}] at {x:?}");
                        for u in 0..3 {
                            assert!(ep.g[t][u] == en.g[t][u], "g[{t}][{u}] at {x:?}");
                            assert!(ep.c[t][u] == en.c[t][u], "c[{t}][{u}] at {x:?}");
                        }
                    }
                    assert!(p.element_current(&m, &ep) == -n.element_current(&x, &en), "drain readout at {x:?}");
                }
            }
        }
    }

    /// W3-T3: the gate charges conserve: at every point the three terminal
    /// charges sum to zero and each capacitance column sums to zero, so a
    /// charge entering the gate leaves through the source and drain; the
    /// charge is a function of the terminal voltages alone (a switching
    /// cycle that returns to its start returns the charge, `q_G = Cgs vGS +
    /// Cgd vGD`).
    #[test]
    fn t3_gate_charges_sum_to_zero_and_return_over_a_cycle() {
        for kind in [kinds::NMOS, kinds::PMOS] {
            let k = t3_kernel(kind, 0.02, 1e-9, 2e-10);
            let cycle = [[5.0, 0.0, 0.0], [5.0, 2.0, 0.0], [0.4, 5.0, 0.0], [0.1, 5.0, 0.0], [4.0, 1.0, 0.0], [5.0, 0.0, 0.0]];
            let mut q0 = Eval::ZERO.q;
            for (step, x) in cycle.iter().enumerate() {
                let e = t3_eval(&k, x);
                let sum = e.q[D] + e.q[G] + e.q[S];
                assert!(sum.abs() <= 1e-24, "{kind} step {step}: charges sum to {sum}");
                for u in 0..3 {
                    let col = e.c[D][u] + e.c[G][u] + e.c[S][u];
                    assert!(col == 0.0, "{kind} step {step}: capacitance column {u} sums to {col}");
                }
                let want_g = 1e-9 * (x[G] - x[S]) + 2e-10 * (x[G] - x[D]);
                assert!((e.q[G] - want_g).abs() <= 1e-24, "{kind} step {step}: q_G {} want {want_g}", e.q[G]);
                if step == 0 {
                    q0 = e.q;
                }
                if step == cycle.len() - 1 {
                    assert_eq!(e.q, q0, "{kind}: the cycle returns the charge");
                }
            }
        }
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Mos {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pol, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vto, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.k, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.lambda, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cgs, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.cgd, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.body, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.i_c_max, w); }
        n
    }
}
