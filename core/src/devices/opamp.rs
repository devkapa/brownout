//! W3-O: the catalog op-amps (lm358, mcp6002, lm386) as one smooth device
//! kernel (D-K 1.2). Classic: `dualOpAmpModel` and `lm386Model`
//! (`src/sim/engine/devices/amps-regulators.ts` 759-1174) over `stampOpAmp`
//! (`src/sim/engine/elements.ts` 1495-1555); summary in
//! ship-logs/w3o/NOTES.md.
//!
//! Per unit, classic's law (AR:144-256) with its dominant pole and slew
//! limit as an internal unknown, the pole node `p` (W3-O2, as datasheet
//! macro-models do): the gain stage drives `p` with `G_P (T - p)`, `T = A
//! (V+ - V-) + off` (lm386 `off = (VCC + GND) / 2`), into `C = G_P / w_p`
//! (`w_p = 2 pi GBW / A`) to the datum; the slew limit clamps that charging
//! current to `C SR`; a rail holds `p` at `GND + head_lo` or `VCC -
//! head_hi`. The output follows `p`:
//!
//! ```text
//! C dp/dt = clamp(G_P (T - p), -C SR, +C SR)   (p held inside the rails)
//! x       = clamp((V_out - p) / R_out, -I_src, +I_snk)
//! ```
//!
//! Under backward Euler this is classic's recurrence exactly (`u = (u_prev +
//! lambda T) / (1 + lambda)`, `lambda = w_p h`, slew `|u - u_prev| <= SR h`,
//! EL:1351-1407); the core integrates it as any charge (TR-BDF2), so it is
//! the continuous pole, and classic's coarse-step distance from it is a
//! divergence row (NOTES.md). At the load's seed the pole node rests at its
//! operating point (`rests_at_seed`), classic's GBW-and-slew-off load
//! (AR:785-790).
//!
//! `x` is the current INTO the output (classic's branch `x_k`), returned
//! through GND when it is positive (sinking) and through VCC otherwise; a
//! powered package also draws its quiescent current from VCC to GND.
//! Unpowered (classic's `icPowerInfo` window), the output is `R_out` to the
//! GND pin's voltage with no limit, and the pole relaxes to GND.
//!
//! Regimes (W3-G): each unit holds an inner state (pole, slew up, slew down,
//! high rail, low rail) and an outer one (free, source limit, sink limit),
//! `inner + 5 outer`, the device's regime `s1 + 15 s2`, so a Newton solve
//! sees a linear law and never the clamps' kinks (Newton on the bare
//! clamps ping-pongs between the rails or the two limits at A = 1e5).
//! `regime_of` is the state the law takes at the converged point, with no
//! hysteresis.
//!
//! Record (kinds `LM358`, `MCP6002`, `LM386`): eight positional pins in
//! catalog order `1..8`. Dual: `OUT1, IN1-, IN1+, GND, IN2+, IN2-, OUT2,
//! VCC`; lm386: `GAIN, IN-, IN+, GND, OUT, VS, BYPASS, GAIN` (1, 7 and 8 stamp
//! nothing). Params [`param`].
use crate::devices::kernel::{DeviceKernel, Eval, Want, MAX_T};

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
    /// Gain-bandwidth, Hz (0: no pole, classic's instantaneous VCVS).
    pub const GBW: usize = 7;
    /// Slew rate, V/s (0: no slew limit).
    pub const SLEW: usize = 8;
    pub const COUNT: usize = 9;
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
    pub gbw: f64,
    pub slew: f64,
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
            gbw: p[param::GBW],
            slew: p[param::SLEW],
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

    /// The unconstrained target and the rail window `(t, vlow, vhigh)`.
    fn target(&self, v: &[f64], (p, m): (usize, usize)) -> (f64, f64, f64) {
        let vcc = self.vcc();
        let (hh, hl) = self.headroom();
        let off = if self.family == Family::Lm386 { 0.5 * (v[vcc] + v[GND]) } else { 0.0 };
        (self.a * (v[p] - v[m]) + off, v[GND] + hl, v[vcc] - hh)
    }

    /// ITEM1B: the regime a DC operating point starts from, given the held
    /// `regime` and the terminal voltages `v` at the instant (the carry's):
    /// each powered unit's inner state is the one its pole is pushed into
    /// there with no slew limit (a point holds no slew: nothing moves), the
    /// rail its target `T` lies past, else the pole; its current limit is
    /// kept. A held rail whose target is still past it stays (positive
    /// feedback's memory); after an edit that crosses a threshold, `T` points
    /// at the other rail, the one the loop regenerates to, where the pole's
    /// own equilibrium (past the rail, unstable) would never settle. Under
    /// negative feedback any start settles at the one point (the regime
    /// settle leaves a rail whose `d >= 0` fails). With no voltages, a slew
    /// side is read as the rail it heads for.
    pub(crate) fn regime_at_rest(&self, regime: u8, v: Option<&[f64]>) -> u8 {
        let mut out = 0;
        for u in 0..2 {
            let s = Self::state(regime, u);
            let inner = match v {
                Some(v) if u < self.units().len() && v.len() >= INTERNAL0 + self.units().len() && self.powered(v[self.vcc()] - v[GND]) => {
                    let (p, m, _) = self.units()[u];
                    let (t, vlow, vhigh) = self.target(v, (p, m));
                    if t >= vhigh {
                        HIGH
                    } else if t <= vlow {
                        LOW
                    } else {
                        POLE
                    }
                }
                _ => match s % 5 {
                    UP => HIGH,
                    DOWN => LOW,
                    inner => inner,
                },
            };
            out += (inner + 5 * (s / 5)) * if u == 0 { 1 } else { 15 };
        }
        out
    }

    /// Unit `u`'s held state, `inner + 5 outer` (one base-15 digit per unit).
    fn state(regime: u8, u: usize) -> u8 {
        (regime / if u == 0 { 1 } else { 15 }) % 15
    }

    /// The charge per volt of the pole node: `C = G_P / w_p`, `w_p = 2 pi
    /// GBW / A` (classic's `lambda = 2 pi (GBW / A) h`, EL:1351-1375); 0
    /// with no pole (`gbw <= 0`: classic's instantaneous VCVS).
    fn cap(&self) -> f64 {
        if self.gbw > 0.0 { G_P * self.a / (2.0 * std::f64::consts::PI * self.gbw) } else { 0.0 }
    }

    /// The slew clamp on the pole node's charging current, `C SR`
    /// (EL:1392-1407: `|u - u_prev| <= SR h`); infinite with no slew limit.
    fn clamp_i(&self) -> f64 {
        let c = self.cap();
        if self.slew > 0.0 && c > 0.0 { c * self.slew } else { f64::INFINITY }
    }

    /// The pole node's held law: its inner state and, past it, the output
    /// target the stage follows (`tb`, with `dt = d tb / dv`).
    fn held_target(&self, v: &[f64], unit: usize, inner: u8, dt: &mut [f64; MAX_T]) -> f64 {
        let (_, vlow, vhigh) = self.target(v, (self.units()[unit].0, self.units()[unit].1));
        match inner {
            HIGH => {
                dt[self.vcc()] = 1.0;
                vhigh
            }
            LOW => {
                dt[GND] = 1.0;
                vlow
            }
            _ => {
                dt[INTERNAL0 + unit] = 1.0;
                v[INTERNAL0 + unit]
            }
        }
    }

    /// Unit `unit`'s next state at `v` (powered) from the held state `now`,
    /// and the distance to the nearest boundary of `now`, positive inside it.
    ///
    /// Inner (the pole node `p`, demanded charging current `d = G_P (T - p)`,
    /// clamp `cs = C SR`): a rail holds while the pole pushes past it (`d`
    /// toward the rail) and is entered when `p` reaches it so pushed; a slew
    /// side holds while `|d| >= cs`; else the pole. Classic's fixed point
    /// `u = clamp(slew(pole(vd)))` (AR:144-200), its state `u` never past a
    /// rail (the commit stores the bounded target, AR:895-985).
    ///
    /// Outer (classic AR:183-256): a voltage branch enters a limit when its
    /// own branch current (the held law's, `xGuess[k]`) reaches it; a limit
    /// holds while the output stays past the compliance voltage of the held
    /// target (`tb + R_out I`).
    fn decide(&self, v: &[f64], unit: usize, now: u8) -> (u8, f64) {
        let (p, m, o) = self.units()[unit];
        let (t, vlow, vhigh) = self.target(v, (p, m));
        let vp = v[INTERNAL0 + unit];
        let d = G_P * (t - vp);
        let cs = self.clamp_i();
        let (inner_now, outer_now) = (now % 5, now / 5);
        let inner = if inner_now == HIGH && d >= 0.0 {
            HIGH
        } else if inner_now == LOW && d <= 0.0 {
            LOW
        } else if vp >= vhigh && t >= vhigh {
            // W3-O3: entered when `p` is at or past the rail and the pole's
            // own end point `T` is too (not only while it pushes: `T` in
            // `[vhigh, p]` is a pole equilibrium past the rail, e.g. the
            // all-zero start of a follower of ground). Inside HIGH, `d >= 0`
            // is `T >= vhigh`, so entry and hold agree on the boundary.
            HIGH
        } else if vp <= vlow && t <= vlow {
            LOW
        } else if d >= cs {
            UP
        } else if d <= -cs {
            DOWN
        } else {
            POLE
        };
        let d_inner = match inner_now {
            HIGH => d,
            LOW => -d,
            UP => (vhigh - vp).min(d - cs),
            DOWN => (vp - vlow).min(-d - cs),
            _ => (vhigh - vp).min(vp - vlow).min(cs - d).min(d + cs),
        };
        let mut dt = [0.0; MAX_T];
        let tb = self.held_target(v, unit, inner_now, &mut dt);
        let x = (v[o] - tb) * self.g;
        let src = if self.i_src > 0.0 { x + self.i_src } else { f64::INFINITY };
        let snk = if self.i_snk > 0.0 { self.i_snk - x } else { f64::INFINITY };
        // W3-O4: a limit is left for the voltage branch, never straight for
        // the other limit (classic's `opAmpCurrentConstraint`, AR:203-256:
        // an inadmissible limit returns null, the voltage branch, whose own
        // current then decides). Without the load that held it, a source
        // limit drives the open output past the sink's compliance and back:
        // straight SOURCE <-> SINK flips ping-pong and were held as a duty
        // that drew both limits from VCC (the reload of a limited follower).
        let outer = match outer_now {
            SOURCE if src > 0.0 => FREE,
            SINK if snk > 0.0 => FREE,
            SOURCE | SINK => outer_now,
            _ if src <= 0.0 => SOURCE,
            _ if snk <= 0.0 => SINK,
            _ => FREE,
        };
        let d_outer = match outer_now {
            SOURCE => -src,
            SINK => -snk,
            _ => src.min(snk),
        };
        (inner + 5 * outer, d_inner.min(d_outer))
    }

    /// Unit `unit`'s output branch `(x, dx/dv)`, `x` into its output, and
    /// the pin the current returns through.
    fn unit_out(&self, v: &[f64], unit: usize, state: u8, dx: &mut [f64; MAX_T]) -> (f64, usize) {
        let o = self.units()[unit].2;
        let vcc = self.vcc();
        match state / 5 {
            SOURCE => return (-self.i_src, vcc),
            SINK => return (self.i_snk, GND),
            _ => {}
        }
        let mut dt = [0.0; MAX_T];
        let tb = self.held_target(v, unit, state % 5, &mut dt);
        let xv = (v[o] - tb) * self.g;
        for k in 0..MAX_T {
            dx[k] = -self.g * dt[k];
        }
        dx[o] += self.g;
        // Classic returns the voltage branch by its committed sign
        // (AR:267-280); here by the iterate's (zero lag, Q-W3-O2).
        (xv, if xv > 0.0 { GND } else { vcc })
    }

    /// Unit `unit`'s pole node: the current INTO the device at it (out of
    /// the node; the gain stage's current comes from the datum) and its
    /// derivative.
    fn unit_pole(&self, v: &[f64], unit: usize, inner: u8, powered: bool, di: &mut [f64; MAX_T]) -> f64 {
        let (p, m, _) = self.units()[unit];
        let k = INTERNAL0 + unit;
        let vp = v[k];
        if !powered {
            // Unpowered: the pole relaxes to the GND pin's voltage.
            di[k] = G_P;
            di[GND] = -G_P;
            return G_P * (vp - v[GND]);
        }
        let (t, vlow, vhigh) = self.target(v, (p, m));
        match inner {
            UP => -self.clamp_i(),
            DOWN => self.clamp_i(),
            HIGH => {
                di[k] = G_CLAMP;
                di[self.vcc()] = -G_CLAMP;
                G_CLAMP * (vp - vhigh)
            }
            LOW => {
                di[k] = G_CLAMP;
                di[GND] = -G_CLAMP;
                G_CLAMP * (vp - vlow)
            }
            _ => {
                di[k] = G_P;
                di[p] = -G_P * self.a;
                di[m] = G_P * self.a;
                if self.family == Family::Lm386 {
                    di[self.vcc()] -= 0.5 * G_P;
                    di[GND] -= 0.5 * G_P;
                }
                G_P * (vp - t)
            }
        }
    }
}

/// The first internal terminal (unit `u`'s pole node is `INTERNAL0 + u`).
pub const INTERNAL0: usize = 8;
/// The pole node's conductance to its own target (the gain stage's
/// transconductance per volt of target), S. Its capacitance follows from the
/// pole (`OpAmp::cap`); the value only scales the node's KCL row.
const G_P: f64 = 1e-3;
/// A rail's hold on the pole node (classic's state is the bounded target):
/// `1e6 G_P`, so the node follows a moving rail within `C / G_CLAMP` (16 ns
/// on an lm358).
const G_CLAMP: f64 = 1e6 * G_P;

/// Inner states (the pole node).
pub const POLE: u8 = 0;
pub const UP: u8 = 1;
pub const DOWN: u8 = 2;
pub const HIGH: u8 = 3;
pub const LOW: u8 = 4;
/// Outer states (the output's current limit), times 5.
pub const FREE: u8 = 0;
pub const SOURCE: u8 = 1;
pub const SINK: u8 = 2;

impl DeviceKernel for OpAmp {
    const PINS: usize = 8;
    /// One pole node per unit (lm386's second is tied to the datum).
    const INTERNAL: usize = 2;
    const DYNAMIC: bool = true;
    const REGIMES: u8 = 225;
    type State = ();

    fn eval(&self, v: &[f64], _st: &(), regime: u8, want: Want, out: &mut Eval) {
        let vcc = self.vcc();
        let powered = self.powered(v[vcc] - v[GND]);
        if powered && self.i_q > 0.0 {
            // stampIcQuiescentCurrent: a constant VCC -> GND load (AR:285-296).
            out.i[vcc] += self.i_q;
            out.i[GND] -= self.i_q;
        }
        let c = self.cap();
        for (u, &(_, _, o)) in self.units().iter().enumerate() {
            let state = Self::state(regime, u);
            let mut dx = [0.0; MAX_T];
            let (x, rail) = if powered {
                self.unit_out(v, u, state, &mut dx)
            } else {
                // Unpowered: R_out to the GND pin's voltage (AR:816-818).
                dx[o] = self.g;
                dx[GND] = -self.g;
                ((v[o] - v[GND]) * self.g, GND)
            };
            out.i[o] += x;
            out.i[rail] -= x;
            let mut di = [0.0; MAX_T];
            let k = INTERNAL0 + u;
            out.i[k] += self.unit_pole(v, u, state % 5, powered, &mut di);
            if want.jacobian {
                for l in 0..MAX_T {
                    out.g[o][l] += dx[l];
                    out.g[rail][l] -= dx[l];
                    out.g[k][l] += di[l];
                }
            }
            if want.charge {
                out.q[k] = c * v[k];
                out.c[k][k] = c;
            }
        }
        if self.family == Family::Lm386 {
            // The unused second pole node, held at the datum.
            out.i[INTERNAL0 + 1] = G_P * v[INTERNAL0 + 1];
            if want.jacobian {
                out.g[INTERNAL0 + 1][INTERNAL0 + 1] = G_P;
            }
        }
    }

    fn regime_of(&self, v: &[f64], _st: &(), now: u8) -> u8 {
        if !self.powered(v[self.vcc()] - v[GND]) {
            return 0;
        }
        let mut r = 0;
        for u in 0..self.units().len() {
            r += self.decide(v, u, Self::state(now, u)).0 * if u == 0 { 1 } else { 15 };
        }
        r
    }

    /// One distance per unit (the nearest of its state's boundaries).
    fn switching(&self, v: &[f64], _st: &(), regime: u8, out: &mut [f64]) {
        out[..2].fill(1.0);
        for u in 0..self.units().len() {
            out[u] = self.decide(v, u, Self::state(regime, u)).1;
        }
    }

    fn constant_charge(&self) -> bool {
        true
    }

    /// Each pole node's capacitance, to the datum.
    fn charge_couples(&self, t: usize, u: Option<usize>) -> bool {
        u.is_none() && t >= INTERNAL0 && t < INTERNAL0 + self.units().len()
    }

    /// The pole starts at the operating point (classic's `u` at load, with
    /// GBW and slew off, AR:785-790, 1038-1044).
    fn rests_at_seed(&self, t: usize) -> bool {
        t >= INTERNAL0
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
    for s in [param::I_SRC, param::I_SNK, param::I_Q, param::GBW, param::SLEW] {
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
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.gbw, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.slew, w); }
        n
    }
}
