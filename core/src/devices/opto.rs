//! W3-F: `opto_npn`, an LED coupled to an NPN phototransistor, as a smooth
//! device kernel. Classic: `optoNpnModel` (`src/sim/engine/devices/
//! model-families.ts` 688-860).
//!
//! Record (kind `kinds::OPTO_NPN`): pins `[led_a, led_k, c, e, b]` by id, `b`
//! the phototransistor's base, an internal node the compiler allocates
//! (classic's `internalNodes`, compile/topology.ts); params `[ctr, betaF, vf,
//! iRated, Is]` as classic's `optoParams` resolves them (`ctr = max(0, .)`,
//! `betaF = max(1, .)`, `vf` and `iRated` the LED's catalog pair, `Is` the
//! transistor's at 25 C).
//!
//! Law: the LED is classic's guarded Shockley junction (`n = N_LED`, `Is`
//! anchored on `(junctionVf(vf), iRated)`, `vSat` raised to `vf + 5 n Vt`
//! within `[40, 700] n Vt`); the output is classic's Ebers-Moll NPN on
//! `(b, c, e)` (`betaR = nF = nR = 1`, no Early effect, `Is(T)` with `n = 1`,
//! `pnjlim` on both junctions); the photocurrent `Ip = (ctr / betaF) max(0,
//! I_led)` flows from `c` into `b` (the collector-base photodiode).
//!
//! Q-W3-F1 (divergence): classic drives `Ip` from the LED current of the
//! previous accepted solve (a one-step lag it documents); the core couples it
//! in the same solve, with the transconductance `(ctr / betaF) I_led'` in the
//! Jacobian. At a held operating point the two agree (classic's lag sits at
//! its fixed point); across an LED edge the core is the instantaneous law.
//! The published current is the LED's (`led_a -> led_k`, GMIN excluded), as
//! classic's `updateCurrent` reads its committed `i1`.

use crate::devices::bjt::{linearization, vcrit_for};
use crate::devices::jfet::junction;
use crate::devices::kernel::{pnjlim, DeviceKernel, Eval, Want};
use crate::devices::led::{junction_forward_voltage, saturation_current_at_temperature, thermal_voltage, JunctionLaw, N_LED};
use crate::program::Device;

/// Terminal order: the record's pins.
pub const LED_A: usize = 0;
pub const LED_K: usize = 1;
pub const C: usize = 2;
pub const E: usize = 3;
pub const B: usize = 4;

/// Param slots.
pub mod param {
    pub const CTR: usize = 0;
    pub const BETA_F: usize = 1;
    pub const VF: usize = 2;
    pub const I_RATED: usize = 3;
    pub const IS: usize = 4;
    pub const COUNT: usize = 5;
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Opto {
    pub led: JunctionLaw,
    /// `ctr / betaF`: the base drive per ampere of LED current.
    pub k: f64,
    pub beta_f: f64,
    /// The transistor's `Is` at the ambient.
    pub is: f64,
    pub vt: f64,
    pub vcrit: f64,
}

impl Opto {
    pub(crate) fn from_params(p: &[f64], t_c: f64) -> Opto {
        let vt = thermal_voltage(t_c);
        let vtn = N_LED * vt;
        let vf = junction_forward_voltage(p[param::VF], t_c);
        // `shockleyIsFromVf(vfLed, iRated, N_LED, vt)`, `raisedJunctionVSat(vfLed, vtN)`.
        let is_led = p[param::I_RATED] * (-vf / vtn).exp();
        let vsat = (40.0 * vtn).max(vf + 5.0 * vtn).min(700.0 * vtn);
        let is = saturation_current_at_temperature(p[param::IS], t_c, 1.0);
        Opto { led: JunctionLaw::shockley(vtn, is_led, vsat), k: p[param::CTR] / p[param::BETA_F], beta_f: p[param::BETA_F], is, vt, vcrit: vcrit_for(is, vt) }
    }

    pub(crate) fn from_device(device: &Device, t_c: f64) -> Opto {
        Self::from_params(&device.params, t_c)
    }

    /// The LED's current (`led_a -> led_k`, GMIN excluded): classic's `i1`.
    pub(crate) fn led_current(&self, v: &[f64]) -> f64 {
        self.led.current(v[LED_A] - v[LED_K])
    }
}

/// Writes `(vbe, vbc)` into the free terminals of `v` about the emitter (the
/// base is internal, so always free in a solve), else about the collector.
fn place(v: &mut [f64], free: &[bool], vbe: f64, vbc: f64) -> bool {
    let mut want = [v[C], v[B], v[E]];
    if !free[E] || free[C] {
        want[1] = v[E] + vbe;
        want[0] = want[1] - vbc;
    } else {
        want[1] = v[C] + vbc;
        want[2] = want[1] - vbe;
    }
    let mut moved = false;
    for (w, t) in want.into_iter().zip([C, B, E]) {
        if free[t] && w != v[t] {
            v[t] = w;
            moved = true;
        }
    }
    moved
}

impl DeviceKernel for Opto {
    const PINS: usize = 5;
    const INTERNAL: usize = 0;
    const DYNAMIC: bool = false;
    const REGIMES: u8 = 1;
    type State = ();

    fn eval(&self, v: &[f64], _st: &(), _regime: u8, want: Want, out: &mut Eval) {
        junction(&self.led, v, LED_A, LED_K, want.jacobian, out);
        let ([ib, ic, ie], g) = linearization(v[B], v[C], v[E], 1.0, self.is, self.beta_f, 1.0, 1.0, 1.0, self.vt, 0.0);
        out.i[C] += ic;
        out.i[B] += ib;
        out.i[E] += ie;
        let vled = v[LED_A] - v[LED_K];
        let iled = self.led.current(vled);
        let ip = self.k * iled.max(0.0);
        out.i[C] += ip;
        out.i[B] -= ip;
        if want.jacobian {
            for (row, t) in [(1, C), (0, B), (2, E)] {
                out.g[t][B] += g[row][0];
                out.g[t][C] += g[row][1];
                out.g[t][E] += g[row][2];
            }
            if iled > 0.0 {
                let gp = self.k * self.led.slope(vled);
                out.g[C][LED_A] += gp;
                out.g[C][LED_K] -= gp;
                out.g[B][LED_A] -= gp;
                out.g[B][LED_K] += gp;
            }
        }
    }

    fn limit(&self, new: &mut [f64], old: &[f64], free: &[bool]) -> bool {
        let vbe_raw = new[B] - new[E];
        let vbc_raw = new[B] - new[C];
        let vbe = pnjlim(vbe_raw, old[B] - old[E], self.vt, self.vcrit);
        let vbc = pnjlim(vbc_raw, old[B] - old[C], self.vt, self.vcrit);
        if vbe == vbe_raw && vbc == vbc_raw {
            return false;
        }
        place(new, free, vbe, vbc)
    }

    /// As the BJT's: a junction past the hard clamp starts at its `vCrit`.
    fn start(&self, v: &mut [f64], free: &[bool]) -> bool {
        let vbe_raw = v[B] - v[E];
        let vbc_raw = v[B] - v[C];
        let vbe = if vbe_raw > 40.0 * self.vt { self.vcrit } else { vbe_raw };
        let vbc = if vbc_raw > 40.0 * self.vt { self.vcrit } else { vbc_raw };
        if vbe == vbe_raw && vbc == vbc_raw {
            return false;
        }
        place(v, free, vbe, vbc)
    }

    fn element_current(&self, v: &[f64], _e: &Eval) -> f64 {
        self.led_current(v)
    }
}

/// The reader's check: classic's clamps hold and the LED anchor is positive.
pub fn check(_: usize, p: &[f64], _: &[f64]) -> Result<(), String> {
    if !(p[param::CTR] >= 0.0) {
        return Err(format!("params[{}]: opto ctr {} is negative", param::CTR, p[param::CTR]));
    }
    if !(p[param::BETA_F] >= 1.0) {
        return Err(format!("params[{}]: opto betaF {} is under 1", param::BETA_F, p[param::BETA_F]));
    }
    for (name, i) in [("vf", param::VF), ("iRated", param::I_RATED), ("Is", param::IS)] {
        if !(p[i] > 0.0 && p[i].is_finite()) {
            return Err(format!("params[{i}]: opto {name} {} is not positive", p[i]));
        }
    }
    Ok(())
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Opto {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.led, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.k, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.beta_f, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.is, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vt, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vcrit, w); }
        n
    }
}
