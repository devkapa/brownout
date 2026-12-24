//! W3-F: `njfet` and `pjfet` as a smooth device kernel (no regime, no state,
//! no charge). Classic: `jfetModel` (`src/sim/engine/devices/model-families.ts`
//! 329-432) over `jfetLinearization` / `stampJFET` (`elements.ts` 1839-1918),
//! spec w3-classic-semantics.md section 5.
//!
//! Record (kinds `kinds::NJFET`, `kinds::PJFET`): pins `[d, g, s]` by id;
//! params `[vto, idss, lambda, Is]` as classic's `jfetParams` resolves them
//! (`vto = -max(0.05, |vto|)`, `idss = max(1e-9, .)`, `lambda = max(0, .)`,
//! `Is = max(1e-30, .)`); `beta = idss / vto^2` is formed here, in classic's
//! order. The junction thermal voltage is the load's ambient (`ctx.junctionVt`).
//!
//! Law: the Shichman-Hodges channel (cutoff, triode, saturation; `GMIN_J`
//! floors `gds` in the Jacobian only, as classic's companion does) plus two
//! guarded Shockley gate junctions (`n = 1`, `Is`, `vSat = 40 Vt`, no raised
//! guard): n-JFET anodes at `g`, cathodes `s` and `d`; p-JFET mirrored. No
//! Newton limiting (classic has none). The published current is classic's:
//! the channel current less `pol` times the gate-drain junction's (its GMIN
//! excluded).

use crate::devices::kernel::{DeviceKernel, Eval, Want};
use crate::devices::led::{thermal_voltage, JunctionLaw, GMIN_D};
use crate::kinds;
use crate::program::Device;

/// Classic's `GMIN_J` (`EL:1852`).
pub const GMIN_J: f64 = 1e-12;

/// Terminal order: the record's pins.
pub const D: usize = 0;
pub const G: usize = 1;
pub const S: usize = 2;

/// Param slots.
pub mod param {
    pub const VTO: usize = 0;
    pub const IDSS: usize = 1;
    pub const LAMBDA: usize = 2;
    pub const IS: usize = 3;
    pub const COUNT: usize = 4;
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Jfet {
    /// +1 n-channel, -1 p-channel.
    pub pol: f64,
    pub vto: f64,
    pub beta: f64,
    pub lambda: f64,
    /// Both gate junctions (one `Is`, Q-W3-26).
    pub gate: JunctionLaw,
}

/// Classic's `jfetLinearization` in its operation order: `(id, gm, gds)`,
/// `id` polarity-corrected (positive into the drain).
pub(crate) fn linearization(vd: f64, vg: f64, vs: f64, pol: f64, vto: f64, beta: f64, lambda: f64) -> (f64, f64, f64) {
    let vgs = pol * (vg - vs);
    let vds = pol * (vd - vs);
    let vov = vgs - vto;
    let mut id_formula = 0.0;
    let mut gm = 0.0;
    let gds;
    if vov <= 0.0 {
        gds = GMIN_J;
    } else if vds < vov {
        let r = 2.0 * vov * vds - vds * vds;
        let m = 1.0 + lambda * vds;
        id_formula = beta * r * m;
        gm = 2.0 * beta * vds * m;
        let g = beta * (2.0 * vov - 2.0 * vds) * m + beta * r * lambda;
        gds = if g < GMIN_J { GMIN_J } else { g };
    } else {
        let m = 1.0 + lambda * vds;
        id_formula = beta * vov * vov * m;
        gm = 2.0 * beta * vov * m;
        let g = beta * vov * vov * lambda;
        gds = if g < GMIN_J { GMIN_J } else { g };
    }
    (pol * id_formula, gm, gds)
}

/// One guarded Shockley junction from terminal `a` (anode) to `c`: its
/// current `I(v) + GMIN_D v` and, with `jacobian`, the slope `I'(v) + GMIN_D`.
#[inline]
pub(crate) fn junction(law: &JunctionLaw, v: &[f64], a: usize, c: usize, jacobian: bool, out: &mut Eval) {
    let vd = v[a] - v[c];
    let i = law.current(vd) + GMIN_D * vd;
    out.i[a] += i;
    out.i[c] -= i;
    if jacobian {
        let g = law.slope(vd) + GMIN_D;
        out.g[a][a] += g;
        out.g[a][c] -= g;
        out.g[c][a] -= g;
        out.g[c][c] += g;
    }
}

impl Jfet {
    pub(crate) fn from_params(kind: u32, p: &[f64], t_c: f64) -> Jfet {
        let vt = thermal_voltage(t_c);
        let vto = p[param::VTO];
        Jfet {
            pol: if kind == kinds::PJFET { -1.0 } else { 1.0 },
            vto,
            beta: p[param::IDSS] / (vto * vto),
            lambda: p[param::LAMBDA],
            gate: JunctionLaw::shockley(vt, p[param::IS], 40.0 * vt),
        }
    }

    pub(crate) fn from_device(device: &Device, t_c: f64) -> Jfet {
        Self::from_params(device.kind, &device.params, t_c)
    }

    /// The gate junctions' (anode, cathode) terminals: gate-source, then
    /// gate-drain.
    fn junctions(&self) -> [(usize, usize); 2] {
        if self.pol > 0.0 {
            [(G, S), (G, D)]
        } else {
            [(S, G), (D, G)]
        }
    }
}

impl DeviceKernel for Jfet {
    const PINS: usize = 3;
    const INTERNAL: usize = 0;
    const DYNAMIC: bool = false;
    const REGIMES: u8 = 1;
    type State = ();

    fn eval(&self, v: &[f64], _st: &(), _regime: u8, want: Want, out: &mut Eval) {
        let (id, gm, gds) = linearization(v[D], v[G], v[S], self.pol, self.vto, self.beta, self.lambda);
        out.i[D] += id;
        out.i[S] -= id;
        if want.jacobian {
            out.g[D][G] += gm;
            out.g[D][D] += gds;
            out.g[D][S] += -gm - gds;
            out.g[S][G] += -gm;
            out.g[S][D] += -gds;
            out.g[S][S] += gm + gds;
        }
        for (a, c) in self.junctions() {
            junction(&self.gate, v, a, c, want.jacobian, out);
        }
    }

    /// Classic's reported current (`MF:374-392`): the channel's, less `pol`
    /// times the gate-drain junction's (GMIN excluded).
    fn element_current(&self, v: &[f64], _e: &Eval) -> f64 {
        let (channel, _, _) = linearization(v[D], v[G], v[S], self.pol, self.vto, self.beta, self.lambda);
        let vgd = if self.pol > 0.0 { v[G] - v[D] } else { v[D] - v[G] };
        channel - self.pol * self.gate.current(vgd)
    }
}

/// The reader's check: `vto` negative, `idss` and `Is` positive, `lambda`
/// not negative (the compiler's clamps; a hand-built record past them would
/// build an enhancement device or divide by zero).
pub fn check(_: usize, p: &[f64], _: &[f64]) -> Result<(), String> {
    if !(p[param::VTO] < 0.0) {
        return Err(format!("params[{}]: jfet vto {} is not negative", param::VTO, p[param::VTO]));
    }
    if !(p[param::IDSS] > 0.0) {
        return Err(format!("params[{}]: jfet idss {} is not positive", param::IDSS, p[param::IDSS]));
    }
    if !(p[param::LAMBDA] >= 0.0) {
        return Err(format!("params[{}]: jfet lambda {} is negative", param::LAMBDA, p[param::LAMBDA]));
    }
    if !(p[param::IS] > 0.0) {
        return Err(format!("params[{}]: jfet Is {} is not positive", param::IS, p[param::IS]));
    }
    Ok(())
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Jfet {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pol, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vto, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.beta, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.lambda, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.gate, w); }
        n
    }
}
