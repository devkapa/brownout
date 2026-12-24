//! W3-F: the `scr` and the `triac` as regime kernels (D-K 1.5, W3-G).
//! Classic: `scrModel` and `triacModel` (`src/sim/engine/devices/
//! model-families.ts` 434-686), spec w3-classic-semantics.md sections 6 and 7.
//!
//! Records (kinds `kinds::SCR`, `kinds::TRIAC`): pins `[a, k, g]` (scr) and
//! `[mt1, mt2, g]` (triac) by id; params `[vgt, igt, ih, vtm, ron]` as
//! classic's `thyristorParams` clamps them (`vgt >= 0.3`, `igt >= 1e-6`, `ih
//! >= 1e-6`, `vtm >= 0.1`, `ron >= 1e-3`). The gate junction's `Is` is
//! anchored on the trigger pair (`shockleyIsFromVf(vgt, igt, 1, Vt)`) and its
//! guard raised to `min(max(40 Vt, vgt + 5 Vt), 700 Vt)` at the load's ambient.
//!
//! Regimes: the latch. scr: 0 blocking (the 1 nS leak), 1 conducting
//! (`(vAK - vtm) / ron`). triac: 0 blocking, 1 conducting with `pol = +1`
//! (mt1 -> mt2), 2 conducting with `pol = -1`; `i(mt1 -> mt2) = (v12 - pol
//! vtm) / ron`. `regime_of` is classic's `commitState` read at the iterate
//! (trigger: gate current and voltage at their thresholds and the principal
//! bias past `vtm`, strict; dropout: the principal current under `ih`,
//! strict, unless a maintained gate still drives forward current). The
//! framework locates the crossing and commits there (Q-W3-28: classic flips
//! one accepted step late), and the regime is the carried state (a regime
//! record, kind-gated: an scr's latch never seeds a triac).
//!
//! The published current is the principal one under the held regime, which
//! after a flip is re-solved at its instant, so a series neighbour carries
//! the same current on every step (classic's `capCurrents` reads the entry
//! latch for the same reason).

use crate::devices::jfet::junction;
use crate::devices::kernel::{DeviceKernel, Eval, Want};
use crate::devices::led::{thermal_voltage, JunctionLaw};

/// Classic's `THYRISTOR_BLOCKING_G` (`MF:441`): the off-state leak.
pub const BLOCKING_G: f64 = 1e-9;

/// Param slots.
pub mod param {
    pub const VGT: usize = 0;
    pub const IGT: usize = 1;
    pub const IH: usize = 2;
    pub const VTM: usize = 3;
    pub const RON: usize = 4;
    pub const COUNT: usize = 5;
}

/// Terminal order (scr `[a, k, g]`, triac `[mt1, mt2, g]`).
pub const A: usize = 0;
pub const K: usize = 1;
pub const G: usize = 2;
pub const MT1: usize = 0;
pub const MT2: usize = 1;

/// The resolved trigger set and gate junction shared by both kinds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Trigger {
    pub vgt: f64,
    pub igt: f64,
    pub ih: f64,
    pub vtm: f64,
    pub ron: f64,
    pub gate: JunctionLaw,
    /// The gate junction's slope at `vgt`: a gate current's distance in volts.
    pub g_at_vgt: f64,
}

impl Trigger {
    pub(crate) fn from_params(p: &[f64], t_c: f64) -> Trigger {
        let vt = thermal_voltage(t_c);
        let vgt = p[param::VGT];
        let igt = p[param::IGT];
        // `shockleyIsFromVf(vgt, igt, N_DIODE, vt)` and `raisedJunctionVSat`.
        let is = igt * (-vgt / (1.0 * vt)).exp();
        let vsat = (40.0 * vt).max(vgt + 5.0 * vt).min(700.0 * vt);
        let gate = JunctionLaw::shockley(vt, is, vsat);
        Trigger { vgt, igt, ih: p[param::IH], vtm: p[param::VTM], ron: p[param::RON], gate, g_at_vgt: gate.slope(vgt) }
    }

    /// The conducting branch's conductance as classic stamps it
    /// (`stampResistor(.., ron)`: `1 / ron`).
    fn g_on(&self) -> f64 {
        1.0 / self.ron
    }

    /// The blocking leak as classic stamps it (`stampResistor(.., 1 / 1e-9)`).
    fn g_off() -> f64 {
        1.0 / (1.0 / BLOCKING_G)
    }

    /// A signed distance whose sign is `iGate >= igt && vG >= vgt` (both
    /// classic's conditions), in volts.
    fn gate_distance(&self, vg: f64, ig: f64) -> f64 {
        (vg - self.vgt).min((ig - self.igt) / self.g_at_vgt)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Scr {
    pub t: Trigger,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Triac {
    pub t: Trigger,
}

impl Scr {
    pub(crate) fn from_params(p: &[f64], t_c: f64) -> Scr {
        Scr { t: Trigger::from_params(p, t_c) }
    }

    /// The principal current under `regime` (classic's `iPrincipal`).
    fn principal(&self, v: &[f64], regime: u8) -> f64 {
        let vak = v[A] - v[K];
        if regime == 1 {
            (vak - self.t.vtm) / self.t.ron
        } else {
            vak * BLOCKING_G
        }
    }

    /// `(vGK, iGate, gateDriven)` at `v`.
    fn gate(&self, v: &[f64]) -> (f64, f64, bool) {
        let vgk = v[G] - v[K];
        let ig = self.t.gate.current(vgk);
        (vgk, ig, ig >= self.t.igt && vgk >= self.t.vgt)
    }
}

impl Triac {
    pub(crate) fn from_params(p: &[f64], t_c: f64) -> Triac {
        Triac { t: Trigger::from_params(p, t_c) }
    }

    /// `pol` of a conducting regime: 1 is +1, 2 is -1.
    fn pol(regime: u8) -> f64 {
        if regime == 2 {
            -1.0
        } else {
            1.0
        }
    }

    fn principal(&self, v: &[f64], regime: u8) -> f64 {
        let v12 = v[MT1] - v[MT2];
        if regime == 0 {
            v12 * BLOCKING_G
        } else {
            (v12 - Self::pol(regime) * self.t.vtm) / self.t.ron
        }
    }

    /// `(vGate, iGate, gateDriven)` at `v`: the anti-parallel pair's net
    /// current (classic's `iGate`), either polarity.
    fn gate(&self, v: &[f64]) -> (f64, f64, bool) {
        let vg = v[G] - v[MT1];
        let ig = self.t.gate.current(vg) - self.t.gate.current(-vg);
        (vg, ig, ig.abs() >= self.t.igt && vg.abs() >= self.t.vgt)
    }
}

impl DeviceKernel for Scr {
    const PINS: usize = 3;
    const INTERNAL: usize = 0;
    const DYNAMIC: bool = false;
    const REGIMES: u8 = 2;
    type State = ();

    fn eval(&self, v: &[f64], _st: &(), regime: u8, want: Want, out: &mut Eval) {
        junction(&self.t.gate, v, G, K, want.jacobian, out);
        let (g, src) = if regime == 1 { (self.t.g_on(), self.t.vtm / self.t.ron) } else { (Trigger::g_off(), 0.0) };
        let i = g * (v[A] - v[K]) - src;
        out.i[A] += i;
        out.i[K] -= i;
        if want.jacobian {
            out.g[A][A] += g;
            out.g[A][K] -= g;
            out.g[K][A] -= g;
            out.g[K][K] += g;
        }
    }

    fn regime_of(&self, v: &[f64], _st: &(), now: u8) -> u8 {
        let vak = v[A] - v[K];
        let (_, _, driven) = self.gate(v);
        let on = now == 1;
        let ip = self.principal(v, now);
        let mut next = on;
        if !on {
            if driven && vak > self.t.vtm {
                next = true;
            }
        } else if ip < self.t.ih && !(driven && ip > 0.0) {
            next = false;
        }
        u8::from(next)
    }

    /// Blocking: positive when the gate drives and the principal bias is past
    /// `vtm` (fires). Conducting: positive while it stays on (current over
    /// `ih`, or a maintained gate with forward current); volts throughout.
    fn switching(&self, v: &[f64], _st: &(), regime: u8, out: &mut [f64]) {
        let (vgk, ig, _) = self.gate(v);
        let gate = self.t.gate_distance(vgk, ig);
        out[0] = if regime == 1 {
            let ip = self.principal(v, 1);
            ((ip - self.t.ih) * self.t.ron).max(gate.min(ip * self.t.ron))
        } else {
            gate.min(v[A] - v[K] - self.t.vtm)
        };
    }

    /// Classic's `capCurrents`: the principal current (a -> k) under the
    /// held regime, the anode's terminal current (the gate junction does not
    /// reach the anode).
    fn element_current(&self, _v: &[f64], e: &Eval) -> f64 {
        e.i[A]
    }
}

impl DeviceKernel for Triac {
    const PINS: usize = 3;
    const INTERNAL: usize = 0;
    const DYNAMIC: bool = false;
    const REGIMES: u8 = 3;
    type State = ();

    fn eval(&self, v: &[f64], _st: &(), regime: u8, want: Want, out: &mut Eval) {
        junction(&self.t.gate, v, G, MT1, want.jacobian, out);
        junction(&self.t.gate, v, MT1, G, want.jacobian, out);
        let (g, src) = if regime == 0 { (Trigger::g_off(), 0.0) } else { (self.t.g_on(), Self::pol(regime) * self.t.vtm / self.t.ron) };
        let i = g * (v[MT1] - v[MT2]) - src;
        out.i[MT1] += i;
        out.i[MT2] -= i;
        if want.jacobian {
            out.g[MT1][MT1] += g;
            out.g[MT1][MT2] -= g;
            out.g[MT2][MT1] -= g;
            out.g[MT2][MT2] += g;
        }
    }

    fn regime_of(&self, v: &[f64], _st: &(), now: u8) -> u8 {
        let v12 = v[MT1] - v[MT2];
        let (_, _, driven) = self.gate(v);
        if now == 0 {
            if driven && v12.abs() > self.t.vtm {
                return if v12 >= 0.0 { 1 } else { 2 };
            }
            return 0;
        }
        let pi = Self::pol(now) * self.principal(v, now);
        if pi < self.t.ih && !(driven && pi > 0.0) {
            0
        } else {
            now
        }
    }

    fn switching(&self, v: &[f64], _st: &(), regime: u8, out: &mut [f64]) {
        let (vg, ig, _) = self.gate(v);
        let gate = self.t.gate_distance(vg.abs(), ig.abs());
        out[0] = if regime == 0 {
            gate.min((v[MT1] - v[MT2]).abs() - self.t.vtm)
        } else {
            let pi = Self::pol(regime) * self.principal(v, regime);
            ((pi - self.t.ih) * self.t.ron).max(gate.min(pi * self.t.ron))
        };
    }

    /// Classic's `capCurrents`, mt1 -> mt2 under the held regime: the
    /// current out of mt2's terminal (the gate pair reaches mt1 only).
    fn element_current(&self, _v: &[f64], e: &Eval) -> f64 {
        -e.i[MT2]
    }
}

/// The reader's check: classic's clamps hold (a hand-built record past them
/// would divide by zero or anchor no gate).
pub fn check(_: usize, p: &[f64], _: &[f64]) -> Result<(), String> {
    for (name, i, floor) in [("vgt", param::VGT, 0.3), ("igt", param::IGT, 1e-6), ("ih", param::IH, 1e-6), ("vtm", param::VTM, 0.1), ("ron", param::RON, 1e-3)] {
        if !(p[i] >= floor) {
            return Err(format!("params[{i}]: thyristor {name} {} is under classic's floor {floor}", p[i]));
        }
    }
    Ok(())
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Trigger {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vgt, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.igt, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ih, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vtm, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ron, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.gate, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.g_at_vgt, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Scr {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.t, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Triac {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.t, w); }
        n
    }
}
