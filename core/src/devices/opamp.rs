//! W3-O: the catalog op-amps (lm358, mcp6002, lm386) as one smooth device
//! kernel (D-K 1.2). Classic: `dualOpAmpModel` and `lm386Model`
//! (`src/sim/engine/devices/amps-regulators.ts` 759-1174) over `stampOpAmp`
//! (`src/sim/engine/elements.ts` 1495-1555); summary in
//! ship-logs/w3o/NOTES.md.
//!
//! What is ported is classic's law at a converged point with the dominant
//! pole and the slew limit off, the law classic itself solves the operating
//! point with (AR:785-790): per unit
//!
//! ```text
//! target = clamp(A (V+ - V-) + off, GND + head_lo, VCC - head_hi)
//! x      = clamp((V_out - target) / R_out, -I_src, +I_snk)
//! ```
//!
//! `x` is the current INTO the output (classic's branch `x_k`), returned
//! through GND when it is positive (sinking) and through VCC otherwise; a
//! powered package also draws its quiescent current from VCC to GND.
//! Unpowered (classic's `icPowerInfo` window), the output is `R_out` to the
//! GND pin's voltage with no limit. Classic's dominant pole, slew limit and
//! one-step return-rail lag are NOT ported: a kernel has neither the step
//! size nor an internal unknown yet (`Placed::new` asserts `INTERNAL == 0`),
//! see NOTES.md "Blocker".
//!
//! Regimes (W3-G): each unit holds one of five states (linear, at the high
//! rail, at the low rail, source limit, sink limit; the device's regime is
//! `s1 + 5 s2`), so a Newton solve sees a linear law and never the clamps'
//! kinks: Newton on the bare clamps ping-pongs between the rails or the two
//! limits at A = 1e5. Classic's remedy is the same in kind, its per-iterate
//! active sets (AR:183-256) first admit the unconstrained voltage solution,
//! as regime 0 does here. `regime_of` is the state the law takes at the
//! converged point, with no hysteresis: classic's fixed target is a function
//! of the iterate, and its 0.98 recovery band only acts on an iterate exactly
//! at the limit, where its stay and entry tests coincide.
//!
//! Record (kinds `LM358`, `MCP6002`, `LM386`): eight positional pins in
//! catalog order `1..8`. Dual: `OUT1, IN1-, IN1+, GND, IN2+, IN2-, OUT2,
//! VCC`; lm386: `GAIN, IN-, IN+, GND, OUT, VS, BYPASS, GAIN` (1, 7 and 8 stamp
//! nothing). Params [`param`].
use crate::devices::kernel::{DeviceKernel, Eval, Want};

/// Pin offsets shared by every family.
pub const GND: usize = 3;
/// Dual (lm358, mcp6002) pin offsets.
pub mod dual {
    pub const OUT1: usize = 0;
    pub const IN1_M: usize = 1;
    pub const IN1_P: usize = 2;
    pub const IN2_P: usize = 4;
    pub const IN2_M: usize = 5;
    pub const OUT2: usize = 6;
    pub const VCC: usize = 7;
}
/// lm386 pin offsets.
pub mod single {
    pub const IN_M: usize = 1;
    pub const IN_P: usize = 2;
    pub const OUT: usize = 4;
    pub const VS: usize = 5;
}

/// Param slots (compile/opamps.ts).
pub mod param {
    /// Catalog `vcc_range.min` (classic's window is `[min 0.9, max 1.1]`).
    pub const VCC_MIN: usize = 0;
    pub const VCC_MAX: usize = 1;
    /// Open-loop gain (lm386: the closed gain `params.gain`).
    pub const GAIN: usize = 2;
    pub const R_OUT: usize = 3;
    pub const I_SRC: usize = 4;
    pub const I_SNK: usize = 5;
    /// Catalog `quiescent_current_a` (0 = none).
    pub const I_Q: usize = 6;
    pub const COUNT: usize = 7;
}

/// Which catalog family (the kind code decides; the record does not carry it).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Family {
    Lm358,
    Mcp6002,
    Lm386,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct OpAmp {
    pub family: Family,
    pub lo: f64,
    pub hi: f64,
    pub a: f64,
    pub g: f64,
    pub i_src: f64,
    pub i_snk: f64,
    pub i_q: f64,
}

impl OpAmp {
    pub(crate) fn from_params(kind: u32, p: &[f64]) -> Self {
        let family = match kind {
            crate::kinds::MCP6002 => Family::Mcp6002,
            crate::kinds::LM386 => Family::Lm386,
            _ => Family::Lm358,
        };
        OpAmp {
            family,
            lo: p[param::VCC_MIN] * 0.9,
            hi: p[param::VCC_MAX] * 1.1,
            a: p[param::GAIN],
            g: 1.0 / p[param::R_OUT],
            i_src: p[param::I_SRC],
            i_snk: p[param::I_SNK],
            i_q: p[param::I_Q],
        }
    }

    /// Classic's headroom below VCC and above GND (AR:774-779, 1050-1052).
    fn headroom(&self) -> (f64, f64) {
        match self.family {
            Family::Lm358 => (1.5, 0.02),
            Family::Mcp6002 => (0.02, 0.02),
            Family::Lm386 => (0.5, 0.5),
        }
    }

    fn vcc(&self) -> usize {
        if self.family == Family::Lm386 { single::VS } else { dual::VCC }
    }

    fn units(&self) -> &'static [(usize, usize, usize)] {
        const DUAL: [(usize, usize, usize); 2] = [(dual::IN1_P, dual::IN1_M, dual::OUT1), (dual::IN2_P, dual::IN2_M, dual::OUT2)];
        const SINGLE: [(usize, usize, usize); 1] = [(single::IN_P, single::IN_M, single::OUT)];
        if self.family == Family::Lm386 { &SINGLE } else { &DUAL }
    }

    fn powered(&self, vs: f64) -> bool {
        vs >= self.lo && vs <= self.hi
    }

    /// One powered unit: `(x, dx/dv)` over the terminals, `x` into `o`, and
    /// the pin the current returns through.
    /// The unconstrained target and the rail window `(t, vlow, vhigh)`.
    fn target(&self, v: &[f64], (p, m): (usize, usize)) -> (f64, f64, f64) {
        let vcc = self.vcc();
        let (hh, hl) = self.headroom();
        let off = if self.family == Family::Lm386 { 0.5 * (v[vcc] + v[GND]) } else { 0.0 };
        (self.a * (v[p] - v[m]) + off, v[GND] + hl, v[vcc] - hh)
    }

    /// The held state of unit `u`: [`LINEAR`], [`HIGH`], [`LOW`] (the rail
    /// clamp's side) or [`SOURCE`], [`SINK`] (the current limit).
    fn state(regime: u8, u: usize) -> u8 {
        (regime / if u == 0 { 1 } else { 5 }) % 5
    }

    /// Unit `u`'s next state at `v` (powered) from the held state `now`, and
    /// the distance to the nearest boundary of `now`, positive inside it.
    /// Classic (AR:183-256): a voltage branch enters a limit when its own
    /// branch current (the held law's, `xGuess[k]`) reaches it; a limit
    /// holds while the output stays past the compliance voltage of the
    /// clamped target (`bounded + R_out I`); the rail side is the
    /// unconstrained target's.
    fn decide(&self, v: &[f64], (p, m, o): (usize, usize, usize), now: u8) -> (u8, f64) {
        let (t, vlow, vhigh) = self.target(v, (p, m));
        let side = if t > vhigh { HIGH } else if t < vlow { LOW } else { LINEAR };
        let held = match now {
            HIGH => vhigh,
            LOW => vlow,
            LINEAR => t,
            _ => vlow.max(vhigh.min(t)),
        };
        let x = (v[o] - held) * self.g;
        let src = if self.i_src > 0.0 { x + self.i_src } else { f64::INFINITY };
        let snk = if self.i_snk > 0.0 { self.i_snk - x } else { f64::INFINITY };
        let state = if src <= 0.0 { SOURCE } else if snk <= 0.0 { SINK } else { side };
        let d = match now {
            SOURCE => -src,
            SINK => -snk,
            HIGH => (t - vhigh).min(src).min(snk),
            LOW => (vlow - t).min(src).min(snk),
            _ => (vhigh - t).min(t - vlow).min(src).min(snk),
        };
        (state, d)
    }

    fn unit(&self, v: &[f64], (p, m, o): (usize, usize, usize), state: u8, dx: &mut [f64; 8]) -> (f64, usize) {
        let vcc = self.vcc();
        match state {
            SOURCE => return (-self.i_src, vcc),
            SINK => return (self.i_snk, GND),
            _ => {}
        }
        let mid = self.family == Family::Lm386;
        let (t, vlow, vhigh) = self.target(v, (p, m));
        // The held side of classic's `max(vLow, min(vHigh, t))` (AR:168);
        // dt holds d(target)/dv.
        let mut dt = [0.0; 8];
        let tb = if state == HIGH {
            dt[vcc] = 1.0;
            vhigh
        } else if state == LOW {
            dt[GND] = 1.0;
            vlow
        } else {
            dt[p] = self.a;
            dt[m] = -self.a;
            if mid {
                dt[vcc] += 0.5;
                dt[GND] += 0.5;
            }
            t
        };
        let xv = (v[o] - tb) * self.g;
        for k in 0..8 {
            dx[k] = -self.g * dt[k];
        }
        dx[o] += self.g;
        // Classic returns the voltage branch by its committed sign
        // (AR:267-280); here by the iterate's (zero lag, Q-W3-O2).
        (xv, if xv > 0.0 { GND } else { vcc })
    }
}

/// Unit states (one base-5 digit per unit).
pub const LINEAR: u8 = 0;
pub const HIGH: u8 = 1;
pub const LOW: u8 = 2;
pub const SOURCE: u8 = 3;
pub const SINK: u8 = 4;

impl DeviceKernel for OpAmp {
    const PINS: usize = 8;
    const INTERNAL: usize = 0;
    const DYNAMIC: bool = false;
    const REGIMES: u8 = 25;
    type State = ();

    fn eval(&self, v: &[f64], _st: &(), regime: u8, want: Want, out: &mut Eval) {
        let vcc = self.vcc();
        let powered = self.powered(v[vcc] - v[GND]);
        if powered && self.i_q > 0.0 {
            // stampIcQuiescentCurrent: a constant VCC -> GND load (AR:285-296).
            out.i[vcc] += self.i_q;
            out.i[GND] -= self.i_q;
        }
        for (u, &(p, m, o)) in self.units().iter().enumerate() {
            let mut dx = [0.0; 8];
            let (x, rail) = if powered {
                self.unit(v, (p, m, o), Self::state(regime, u), &mut dx)
            } else {
                // Unpowered: R_out to the GND pin's voltage (AR:816-818).
                dx[o] = self.g;
                dx[GND] = -self.g;
                ((v[o] - v[GND]) * self.g, GND)
            };
            out.i[o] += x;
            out.i[rail] -= x;
            if want.jacobian {
                for k in 0..8 {
                    out.g[o][k] += dx[k];
                    out.g[rail][k] -= dx[k];
                }
            }
        }
    }

    fn regime_of(&self, v: &[f64], _st: &(), now: u8) -> u8 {
        if !self.powered(v[self.vcc()] - v[GND]) {
            return 0;
        }
        let mut r = 0;
        for (u, &unit) in self.units().iter().enumerate() {
            r += self.decide(v, unit, Self::state(now, u)).0 * if u == 0 { 1 } else { 5 };
        }
        r
    }

    /// One distance per unit (the nearest of its state's boundaries).
    fn switching(&self, v: &[f64], _st: &(), regime: u8, out: &mut [f64]) {
        out[..2].fill(1.0);
        for (u, &unit) in self.units().iter().enumerate() {
            out[u] = self.decide(v, unit, Self::state(regime, u)).1;
        }
    }

    fn element_current(&self, _v: &[f64], e: &Eval) -> f64 {
        // Unit 1's branch current, into its output (AR:987-997).
        e.i[if self.family == Family::Lm386 { single::OUT } else { dual::OUT1 }]
    }
}

/// The reader's check: finite ordered window, gain >= 1, R_out > 0, finite
/// non-negative limits and quiescent current.
pub fn check(_: usize, p: &[f64], _: &[f64]) -> Result<(), String> {
    if !(p[param::VCC_MIN].is_finite() && p[param::VCC_MAX].is_finite() && p[param::VCC_MIN] > 0.0 && p[param::VCC_MAX] >= p[param::VCC_MIN]) {
        return Err(format!("params[{}..{}]: vcc range {:?} is not a finite positive window", param::VCC_MIN, param::VCC_MAX + 1, &p[..2]));
    }
    if !(p[param::GAIN].is_finite() && p[param::GAIN] >= 1.0) {
        return Err(format!("params[{}]: gain {} is not finite and >= 1", param::GAIN, p[param::GAIN]));
    }
    if !(p[param::R_OUT].is_finite() && p[param::R_OUT] > 0.0) {
        return Err(format!("params[{}]: r_out {} is not finite and positive", param::R_OUT, p[param::R_OUT]));
    }
    for s in [param::I_SRC, param::I_SNK, param::I_Q] {
        if !(p[s].is_finite() && p[s] >= 0.0) {
            return Err(format!("params[{}]: {} is not finite and non-negative", s, p[s]));
        }
    }
    Ok(())
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Family {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            Family::Lm358 => 0,
            Family::Mcp6002 => 0,
            Family::Lm386 => 0,
        }
    }
}

impl crate::snapshot::HeapBytes for OpAmp {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.family, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.lo, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.hi, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.a, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.g, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.i_src, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.i_snk, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.i_q, w); }
        n
    }
}
