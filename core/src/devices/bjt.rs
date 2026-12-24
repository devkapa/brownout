//! W3-T1: `bjt_npn` and `bjt_pnp`, the first catalog kinds on the device
//! kernel (D-K, R120; `kernel.rs`). Classic's `bjtModel`
//! (semiconductors.ts) over `bjtLinearization` (elements.ts): transport-form
//! Ebers-Moll with a forward Early multiplier, the hard `40 n Vt` clamp on
//! each junction's exponent (Q-W3-12: no tangent), no GMIN, no charge, no
//! state (w3-classic-semantics.md section 3).
//!
//! Terminals are the record's pins `[C, B, E]`. `Is` is scaled to the load's
//! ambient with `nF` for both junctions, and both critical voltages read that
//! scaled `Is` (classic's `_rebuildJunctionCache`, section 3.1). An open base
//! stamps and reads nothing (Q-W3-14): the kernel is absent.
//!
//! Limiting is classic's (section 3.4, Q-W3-16): SPICE's `pnjlim` on `vBE`
//! and `vBC` independently, against the previous iterate's (which, written
//! back, is the previous limited pair), and a limited iterate is never
//! accepted as converged. Classic rebuilds `(vB, vC)` about a fixed `vE`;
//! here the limited pair is written about whichever terminal the solve
//! cannot move. Every Jacobian row sums to zero, so the linear model depends
//! on the junction voltages only and the two placements stamp the same
//! system.

use crate::devices::kernel::{pnjlim, DeviceKernel, Eval, Want};
use crate::devices::led::{saturation_current_at_temperature, thermal_voltage};
use crate::kinds::{self, bjt_param};
use crate::program::Device;

/// One BJT's law at its load's ambient, from its resolved record.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Bjt {
    /// +1 NPN, -1 PNP.
    pub pol: f64,
    /// `Is` at the ambient (scaled with `nF`).
    pub is: f64,
    pub beta_f: f64,
    pub beta_r: f64,
    pub n_f: f64,
    pub n_r: f64,
    /// The Early voltage as the record carries it (`<= 0`: none).
    pub early: f64,
    pub vt: f64,
    pub vcrit_be: f64,
    pub vcrit_bc: f64,
    /// Open base: classic stamps nothing (Q-W3-14).
    pub absent: bool,
}

/// Classic's `vCritFor` (sim-engine.ts).
pub(crate) fn vcrit_for(is: f64, vtn: f64) -> f64 {
    vtn * (vtn / (is.max(1e-30) * std::f64::consts::SQRT_2)).ln()
}

/// The terminal currents and Jacobian of classic's `bjtLinearization`, in
/// its operation order (the golden is bit-tight): `(ib, ic, ie)` and the
/// rows `[[gbB, gbC, gbE], [gcB, gcC, gcE], [geB, geC, geE]]`.
#[allow(clippy::too_many_arguments)]
pub(crate) fn linearization(vb: f64, vc: f64, ve: f64, pol: f64, is: f64, beta_f: f64, beta_r: f64, n_f: f64, n_r: f64, vt: f64, early: f64) -> ([f64; 3], [[f64; 3]; 3]) {
    let vbe = pol * (vb - ve);
    let vbc = pol * (vb - vc);
    let nf_vt = n_f * vt;
    let nr_vt = n_r * vt;
    let vsat_f = 40.0 * nf_vt;
    let vsat_r = 40.0 * nr_vt;
    let vf = if vbe > vsat_f { vsat_f } else { vbe };
    let vr = if vbc > vsat_r { vsat_r } else { vbc };
    let e_f = (vf / nf_vt).exp();
    let e_r = (vr / nr_vt).exp();
    let i_f = is * (e_f - 1.0);
    let i_r = is * (e_r - 1.0);
    let g_f = (is * e_f) / nf_vt;
    let g_r = (is * e_r) / nr_vt;
    let b_rr = 1.0 + 1.0 / beta_r;
    let va = if early.is_finite() && early > 0.0 { early } else { 0.0 };
    let early_raw = if va > 0.0 { 1.0 + (pol * (vc - ve)) / va } else { 1.0 };
    let early_scale = early_raw.max(0.0);
    let early_slope = if va > 0.0 && early_raw > 0.0 { 1.0 / va } else { 0.0 };
    let ic_f = i_f * early_scale - i_r * b_rr;
    let ib_f = i_f / beta_f + i_r / beta_r;
    let ib = pol * ib_f;
    let ic = pol * ic_f;
    let ie = -(ib + ic);
    let gb_b = g_f / beta_f + g_r / beta_r;
    let gb_c = -g_r / beta_r;
    let gb_e = -g_f / beta_f;
    let gc_b = g_f * early_scale - g_r * b_rr;
    let gc_c = g_r * b_rr + i_f * early_slope;
    let gc_e = -g_f * early_scale - i_f * early_slope;
    let ge_b = -(gb_b + gc_b);
    let ge_c = -(gb_c + gc_c);
    let ge_e = -(gb_e + gc_e);
    ([ib, ic, ie], [[gb_b, gb_c, gb_e], [gc_b, gc_c, gc_e], [ge_b, ge_c, ge_e]])
}

impl Bjt {
    /// From a `bjt_npn` / `bjt_pnp` record at the load's ambient `t_c`.
    pub(crate) fn from_device(device: &Device, t_c: f64) -> Bjt {
        let p = &device.params;
        let n_f = p[bjt_param::N_F];
        let n_r = p[bjt_param::N_R];
        let vt = thermal_voltage(t_c);
        let is = saturation_current_at_temperature(p[bjt_param::IS], t_c, n_f);
        Bjt {
            pol: if device.kind == kinds::BJT_PNP { -1.0 } else { 1.0 },
            is,
            beta_f: p[bjt_param::BETA_F],
            beta_r: p[bjt_param::BETA_R],
            n_f,
            n_r,
            early: p[bjt_param::EARLY],
            vt,
            vcrit_be: vcrit_for(is, n_f * vt),
            vcrit_bc: vcrit_for(is, n_r * vt),
            absent: crate::devices::led::is_open(device, 1),
        }
    }
}

/// Writes the junction pair `(vbe, vbc)` into the free terminals of `v`:
/// about the emitter as classic, unless the solve cannot move the base (both
/// junctions share it) or, with the emitter free, the collector; then about
/// that terminal. Returns whether a free terminal moved.
fn place(v: &mut [f64], free: &[bool], pol: f64, vbe: f64, vbc: f64) -> bool {
    let mut want = [v[C], v[B], v[E]];
    if !free[B] {
        want[E] = v[B] - pol * vbe;
        want[C] = v[B] - pol * vbc;
    } else if !free[E] || free[C] {
        want[B] = v[E] + pol * vbe;
        want[C] = want[B] - pol * vbc;
    } else {
        want[B] = v[C] + pol * vbc;
        want[E] = want[B] - pol * vbe;
    }
    let mut moved = false;
    for t in [C, B, E] {
        if free[t] && want[t] != v[t] {
            v[t] = want[t];
            moved = true;
        }
    }
    moved
}

/// Terminal order: the record's pins.
const C: usize = 0;
const B: usize = 1;
const E: usize = 2;

impl DeviceKernel for Bjt {
    const PINS: usize = 3;
    const INTERNAL: usize = 0;
    const DYNAMIC: bool = false;
    const REGIMES: u8 = 1;
    type State = ();

    fn eval(&self, v: &[f64], _st: &(), _regime: u8, want: Want, out: &mut Eval) {
        if self.absent {
            return;
        }
        let ([ib, ic, ie], g) = linearization(v[B], v[C], v[E], self.pol, self.is, self.beta_f, self.beta_r, self.n_f, self.n_r, self.vt, self.early);
        out.i[C] = ic;
        out.i[B] = ib;
        out.i[E] = ie;
        if want.jacobian {
            // Classic's rows B, C, E and columns B, C, E onto terminals.
            for (row, t) in [(1, C), (0, B), (2, E)] {
                out.g[t][B] = g[row][0];
                out.g[t][C] = g[row][1];
                out.g[t][E] = g[row][2];
            }
        }
    }

    fn limit(&self, new: &mut [f64], old: &[f64], free: &[bool]) -> bool {
        if self.absent {
            return false;
        }
        let pol = self.pol;
        let vbe_raw = pol * (new[B] - new[E]);
        let vbc_raw = pol * (new[B] - new[C]);
        let vbe = pnjlim(vbe_raw, pol * (old[B] - old[E]), self.n_f * self.vt, self.vcrit_be);
        let vbc = pnjlim(vbc_raw, pol * (old[B] - old[C]), self.n_r * self.vt, self.vcrit_bc);
        if vbe == vbe_raw && vbc == vbc_raw {
            return false;
        }
        place(new, free, pol, vbe, vbc)
    }

    /// A cold start whose junction sits past the hard clamp (`40 n Vt`, a
    /// current no board carries: 2.35 kA at `Is` 1e-14) is outside the law's
    /// domain, where the Jacobian is constant and Newton crawls back one
    /// linear step at a time (a PNP's emitter on a 5 V rail over a base
    /// that starts at 0 V: 50 iterations did not reach it). Such a junction
    /// starts at its `vCrit`, SPICE's `MODEINITJCT`; a start inside the clamp,
    /// every warm start at a real operating point, is left alone, so classic's
    /// iterates are the core's there.
    fn start(&self, v: &mut [f64], free: &[bool]) -> bool {
        if self.absent {
            return false;
        }
        let pol = self.pol;
        let vbe_raw = pol * (v[B] - v[E]);
        let vbc_raw = pol * (v[B] - v[C]);
        let vbe = if vbe_raw > 40.0 * self.n_f * self.vt { self.vcrit_be } else { vbe_raw };
        let vbc = if vbc_raw > 40.0 * self.n_r * self.vt { self.vcrit_bc } else { vbc_raw };
        if vbe == vbe_raw && vbc == vbc_raw {
            return false;
        }
        place(v, free, pol, vbe, vbc)
    }

    /// Classic's reported current: the collector's, into the collector
    /// terminal (negative for a PNP in forward-active), 0 with an open base.
    fn element_current(&self, _v: &[f64], e: &Eval) -> f64 {
        e.i[C]
    }
}

#[cfg(test)]
#[path = "bjt_golden.rs"]
mod bjt_golden;

#[cfg(test)]
mod tests {
    use super::bjt_golden::GOLDEN_ROWS;
    use super::*;
    use crate::program::PinRecord;

    fn pin(node: usize) -> PinRecord {
        PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
    }

    /// The stamp a solver assembles from one evaluation at `v`: the matrix
    /// and the right-hand side `-(i - g v)`, each with its rounding scale.
    fn stamp_of(k: &Bjt, v: &[f64; 3]) -> ([f64; 9], [f64; 3], [f64; 3], Eval) {
        let mut e = Eval::ZERO;
        k.eval(v, &(), 0, Want { jacobian: true, charge: true }, &mut e);
        let (mut a, mut b, mut scale) = ([0.0; 9], [0.0; 3], [0.0; 3]);
        for r in 0..3 {
            let mut rhs = e.i[r];
            scale[r] = e.i[r].abs();
            for c in 0..3 {
                a[r * 3 + c] = e.g[r][c];
                rhs -= e.g[r][c] * v[c];
                scale[r] += (e.g[r][c] * v[c]).abs();
            }
            b[r] = -rhs;
        }
        (a, b, scale, e)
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

    /// Classic's `bjtModel` handler (stamp and commit, cold and after a
    /// previous iterate) replayed through the record, `from_device`, the
    /// kernel's `limit` and `eval`: currents, Jacobian and element current
    /// within 4 ulp, the right-hand side within 4 eps of its terms (classic
    /// sums them B, C, E; the stamp C, B, E), the same limited verdict, and
    /// no charge.
    #[test]
    fn t1_classic_bjt_handler_golden_replays_through_the_kernel() {
        let (mut worst_ulp, mut worst_rhs) = (0u64, 0.0f64);
        for (n, &(kind, record, t_c, old, x, a_want, b_want, current, limited)) in GOLDEN_ROWS.iter().enumerate() {
            let device = Device { kind, component_index: 0, pins: vec![pin(1), pin(2), pin(3)], params: record.iter().copied().chain([0.0]).collect(), blob: vec![] }; // + i_c_max 0 (W3-T2c): the golden rows predate the slot
            assert!(crate::kinds::shape(kind).is_some_and(|s| (s.check)(3, &device.params, &[]).is_ok()), "row {n}: the record is accepted");
            assert_eq!(crate::devices::kernel::family_of(kind), Some(crate::devices::kernel::KernelFamily::Bjt), "row {n}: the kind places as the BJT kernel");
            let k = Bjt::from_device(&device, t_c);
            let mut v = x;
            let warm = !old[0].is_nan();
            if warm {
                let moved = k.limit(&mut v, &old, &[true; 3]);
                assert_eq!(moved as u8, limited, "row {n}: limited verdict at {x:?} from {old:?}");
            }
            let (a, b, scale, e) = stamp_of(&k, &v);
            for i in 0..9 {
                let u = ulps(a[i], a_want[i]);
                assert!(u <= 4, "row {n}: matrix entry {i}: {} vs classic {} ({u} ulp)", a[i], a_want[i]);
                worst_ulp = worst_ulp.max(u);
            }
            for r in 0..3 {
                let off = (b[r] - b_want[r]).abs() / (f64::EPSILON * scale[r]).max(f64::MIN_POSITIVE);
                assert!(off <= 4.0, "row {n}: rhs {r}: {} vs classic {} ({off:.1} eps of {})", b[r], b_want[r], scale[r]);
                worst_rhs = worst_rhs.max(off);
            }
            if !warm {
                let ic = k.element_current(&v, &e);
                let u = ulps(ic, current);
                assert!(u <= 4, "row {n}: element current {ic} vs classic {current} ({u} ulp)");
                worst_ulp = worst_ulp.max(u);
            }
            assert!(e.q.iter().all(|&q| q == 0.0) && e.c.iter().flatten().all(|&c| c == 0.0), "row {n}: classic's BJT carries no charge");
        }
        println!("bjt golden: {} rows, worst {worst_ulp} ulp, rhs worst {worst_rhs:.2} eps", GOLDEN_ROWS.len());
    }

    /// Q-W3-14: an open base is no device (nothing stamped, 0 A read).
    #[test]
    fn t1_an_open_base_stamps_and_reads_nothing() {
        let mut base = pin(2);
        base.flags = crate::program::PIN_FLAG_OPEN;
        let device = Device { kind: kinds::BJT_NPN, component_index: 0, pins: vec![pin(1), base, pin(3)], params: vec![1e-14, 100.0, 1.0, 1.0, 1.0, 75.0, 0.0], blob: vec![] };
        let k = Bjt::from_device(&device, 25.0);
        let (a, b, _, e) = stamp_of(&k, &[5.0, 0.7, 0.0]);
        assert!(a.iter().chain(&b).all(|&x| x == 0.0) && k.element_current(&[5.0, 0.7, 0.0], &e) == 0.0);
        assert!(!k.limit(&mut [5.0, 3.0, 0.0], &[5.0, 0.0, 0.0], &[true; 3]));
    }

    /// The limited pair is the same whichever terminal anchors it: a base
    /// the solve cannot move puts the emitter and collector about it.
    #[test]
    fn t1_limiting_about_a_fixed_base_gives_classic_s_junction_pair() {
        let device = Device { kind: kinds::BJT_PNP, component_index: 0, pins: vec![pin(1), pin(2), pin(3)], params: vec![1e-14, 100.0, 1.0, 1.0, 1.0, 75.0, 0.0], blob: vec![] };
        let k = Bjt::from_device(&device, 25.0);
        let (old, new) = ([-5.0, -0.6, 0.0], [-5.0, -1.5, 0.0]);
        let mut classic = new;
        assert!(k.limit(&mut classic, &old, &[true; 3]));
        let mut fixed_b = new;
        assert!(k.limit(&mut fixed_b, &old, &[true, false, true]));
        assert_eq!(fixed_b[1], new[1], "the base is not written");
        let pair = |v: [f64; 3]| (-(v[1] - v[2]), -(v[1] - v[0]));
        let (p, q) = (pair(classic), pair(fixed_b));
        assert!((p.0 - q.0).abs() < 1e-15 && (p.1 - q.1).abs() < 1e-15, "{p:?} vs {q:?}");
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Bjt {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pol, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.is, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.beta_f, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.beta_r, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.n_f, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.n_r, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.early, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vt, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vcrit_be, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vcrit_bc, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.absent, w); }
        n
    }
}
