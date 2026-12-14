//! W3-R: the three-terminal linear regulators `linear_reg` (7805, AMS1117)
//! and `lm317`, one regime kernel (D-K 1.5, W3-G) for both kinds
//! (w3-classic-semantics section 13).
//!
//! Classic gives each part one MNA branch row `x[k]` (the pass current,
//! negative while delivering) whose constraint is picked by a regime:
//! REG `V_out - V_R = Vreg`, DROPOUT `V_out - V_in = -vdropout`, CC
//! `x[k] = -iLimit`, OFF `x[k] = 0` (`R` the reference pin: `gnd` for the
//! fixed part, `adj` for the LM317). W3R3: the core carries the same branch
//! unknown, as a fifth terminal `X` on an internal node compile allocates
//! for the part (after every net and every other internal node; no readout
//! names it): its "voltage" is `x[k]` in amperes, `-x[k]` passes from `in`
//! to `out`, and its row is the regime's constraint, classic's own row:
//! REG `V_out - V_R - Vreg`, DROPOUT `V_out - V_in + vdropout`, CC
//! `x + iLimit`, OFF `x`. The output equals the regime's target exactly (the
//! node shunt every row carries is cancelled on `X`'s row), so a load a
//! millionth over the limit enters CC as classic's does (the 1e9 S servo it
//! replaces read 2e-10 A low at 1 A into 5 ohm, under the entry margin).
//!
//! Regimes are classic's numbers (`0 REG, 1 DROPOUT, 2 CC, 3 OFF`). Classic
//! picks CC and the compliance exit inside each Newton solve (per-solve
//! active sets, section 1.4) and commits `regulatorRegime` after it
//! (section 13.3); here the regime is held through the solve, a crossing of
//! one of [`switching`](DeviceKernel::switching)'s boundaries is located,
//! and `regime_of` is the commit rule, with the entry clamp's threshold
//! (`limit + 1e-12 + 1e-6 limit`, which latches before the commit's
//! `1.001 limit` ever applies) as the CC entry and the compliance clamp's
//! `V_out - V_R >= max(0, min(Vreg, H - vdropout))` as the CC exit.
//!
//! Terminals: `[in, ref, out, gnd, X]`, where `gnd` is the datum (node 0)
//! compile adds for the LM317's 100 kohm adjust pull-down (`R_PULL`, 0 for
//! the fixed part) and `X` the branch unknown's internal node. The quiescent current `Iq` flows from `in` into the
//! reference pin unless the part is OFF (section 13.2).

use crate::devices::kernel::{DeviceKernel, Eval, Want};

pub const IN: usize = 0;
pub const REF: usize = 1;
pub const OUT: usize = 2;
pub const GND: usize = 3;
/// The branch unknown `x[k]` (amperes, negative while delivering).
pub const X: usize = 4;

pub mod param {
    /// The regulated voltage above the reference pin (`vout`, `vref`).
    pub const VREG: usize = 0;
    pub const VDROP: usize = 1;
    pub const ILIMIT: usize = 2;
    /// The quiescent current (`regulatorQuiescentCurrent`, resolved by compile).
    pub const IQ: usize = 3;
    /// The reference pin's pull-down to the datum, ohms; 0 = none.
    pub const R_PULL: usize = 4;
    pub const COUNT: usize = 5;
}

pub const REG: u8 = 0;
pub const DROPOUT: u8 = 1;
pub const CC: u8 = 2;
pub const OFF: u8 = 3;

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Regulator {
    pub vreg: f64,
    pub vdrop: f64,
    pub ilimit: f64,
    pub iq: f64,
    pub g_pull: f64,
}

impl Regulator {
    pub(crate) fn from_params(p: &[f64]) -> Self {
        let r = p[param::R_PULL];
        Regulator { vreg: p[param::VREG], vdrop: p[param::VDROP], ilimit: p[param::ILIMIT], iq: p[param::IQ], g_pull: if r > 0.0 { 1.0 / r } else { 0.0 } }
    }

    /// The constraint row of `regime` at `v` (classic's branch row) and its
    /// slopes `[d/dV_in, d/dV_R, d/dV_out, d/dx]`.
    fn constraint(&self, v: &[f64], regime: u8) -> (f64, [f64; 4]) {
        match regime {
            REG => (v[OUT] - v[REF] - self.vreg, [0.0, -1.0, 1.0, 0.0]),
            DROPOUT => (v[OUT] - v[IN] + self.vdrop, [-1.0, 0.0, 1.0, 0.0]),
            CC => (v[X] + self.ilimit, [0.0, 0.0, 0.0, 1.0]),
            _ => (v[X], [0.0, 0.0, 0.0, 1.0]),
        }
    }

    /// Classic's entry clamp (`useCurrentLimitEntryClamp`, SE:2210-2224):
    /// `|I| > limit + 1e-12 + 1e-6 limit`; a limit that is not positive never latches.
    fn entry(&self) -> Option<f64> {
        (self.ilimit > 0.0).then(|| self.ilimit + 1e-12 + 1e-6 * self.ilimit)
    }

    fn off_at(&self) -> f64 {
        self.vdrop.max(0.0)
    }

    /// REG or DROPOUT by the headroom (classic's exits from OFF and CC).
    fn by_headroom(&self, h: f64) -> u8 {
        if h < self.vreg + self.vdrop {
            DROPOUT
        } else {
            REG
        }
    }

    fn compliance(&self, h: f64) -> f64 {
        self.vreg.min(h - self.vdrop).max(0.0)
    }
}

impl DeviceKernel for Regulator {
    const PINS: usize = 5;
    const INTERNAL: usize = 0;
    const DYNAMIC: bool = false;
    const REGIMES: u8 = 4;
    const ACTIVE_SETS: bool = true;
    /// W3R5 item 3: classic's `regLR = thermalShutdown ? 3 : ...` (amps-regulators.ts).
    const SHUTDOWN: Option<u8> = Some(OFF);
    type State = ();
    fn eval(&self, v: &[f64], _st: &(), regime: u8, want: Want, out: &mut Eval) {
        // `-x` passes from `in` to `out` in every regime; X's row is the
        // regime's constraint, less the node shunt stamp_linear_base puts on
        // every local row (so REG and DROPOUT hold their target exactly).
        let (c, d) = self.constraint(v, regime);
        let shunt = crate::solve::static_part::NODE_RSHUNT_G;
        out.i[IN] -= v[X];
        out.i[OUT] += v[X];
        out.i[X] += c - shunt * v[X];
        if want.jacobian {
            out.g[IN][X] -= 1.0;
            out.g[OUT][X] += 1.0;
            for (l, &t) in [IN, REF, OUT, X].iter().enumerate() {
                out.g[X][t] += d[l];
            }
            out.g[X][X] -= shunt;
        }
        if regime != OFF && self.iq > 0.0 {
            out.i[IN] += self.iq;
            out.i[REF] -= self.iq;
        }
        if self.g_pull > 0.0 {
            let ip = self.g_pull * (v[REF] - v[GND]);
            out.i[REF] += ip;
            out.i[GND] -= ip;
            if want.jacobian {
                out.g[REF][REF] += self.g_pull;
                out.g[REF][GND] -= self.g_pull;
                out.g[GND][REF] -= self.g_pull;
                out.g[GND][GND] += self.g_pull;
            }
        }
    }
    /// Classic's commit (`regulatorRegime`, EL:1723-1781) with the per-solve
    /// clamps' thresholds (see the module text).
    fn regime_of(&self, v: &[f64], _st: &(), now: u8) -> u8 {
        let h = v[IN] - v[REF];
        // The branch unknown is the held regime's own current (classic reads
        // `x[k]`), so the entry clamp tests it under REG or DROPOUT.
        let over = || self.entry().is_some_and(|e| v[X].abs() > e);
        // W3R4: a REG or DROPOUT iterate drawing past the limit sags its
        // input by a current the part cannot pass: that headroom is the
        // iterate's own, not the circuit's, so the limit (CC) is asked for,
        // not OFF. Classic tests the headroom first and so latched a 7805
        // cold-starting into a bare 100 uF from a 0.2 ohm cell at 0 V (the
        // REG iterate's C 5 V / h sagged the cell under the dropout, and its
        // per-solve set never restores capability); a real part charges it
        // at the limit.
        if h <= self.off_at() && !(matches!(now, REG | DROPOUT) && over()) {
            return OFF;
        }
        match now {
            REG if over() => CC,
            REG => self.by_headroom(h),
            DROPOUT if h >= self.vreg + self.vdrop => REG,
            DROPOUT if over() => CC,
            DROPOUT => DROPOUT,
            CC if v[OUT] - v[REF] >= self.compliance(h) => self.by_headroom(h),
            CC => CC,
            _ => self.by_headroom(h),
        }
    }
    /// W3-R2: classic's per-solve active sets inside one instant (sim-engine
    /// `_regulatorHeadroomRegime`, `_useCurrentLimitEntryClamp` and
    /// `_useCurrentLimitComplianceClamp`): after the first selection the
    /// headroom regimes only lose capability, REG -> DROPOUT -> OFF; CC is
    /// entered at any point (the entry clamp) and left by its compliance
    /// (into the headroom regime the law names), after which CC is not
    /// entered again in that solve (the compliance clamp holds).
    fn within_solve(&self, first: bool, seen: u32, now: u8, to: u8) -> u8 {
        let capability = |r: u8| match r {
            REG => 2,
            DROPOUT => 1,
            _ => 0,
        };
        if to == CC {
            return if seen & (1 << CC) != 0 && now != CC { now } else { CC };
        }
        if now == CC || first || capability(to) < capability(now) {
            to
        } else {
            now
        }
    }

    /// W3-R2: no boundary is located. Classic re-selects every regulator
    /// regime inside the solve of the step whose iterate crosses it (the
    /// headroom, entry and compliance active sets), never at a bracketed
    /// crossing, so the core takes each flip over the whole step that
    /// proposed it (`ACTIVE_SETS`, `regime_instant`). Locating the CC entry
    /// cut a 10 ns step at the crossing and integrated it under REG
    /// (regulator-cc-exit's 100 uF cases), and the 0.6.1 cold-start
    /// trajectory read 4.7e-6 A off classic at the CC exit (2.1e-7 A without).
    fn switching(&self, _v: &[f64], _st: &(), _regime: u8, _out: &mut [f64]) {}
    /// W3R5 item 3: classic's dissipation (SE:8213-8223): the pass loss
    /// `max(0, V_in - V_out) |x|` plus the quiescent loss
    /// `max(0, V_in - V_R) Iq`, the latter in every regime, OFF included
    /// (classic drops it from the stamp when OFF, not from the heat); a part
    /// in thermal shutdown heats by 0, which its forced regime gives
    /// ([`crate::devices::kernel::KernelSet::device_power`]). Not `sum v i`:
    /// that would add the LM317's adjust pull-down and `X`'s row.
    fn power(&self, v: &[f64], _st: &(), _regime: u8) -> Option<f64> {
        Some((v[IN] - v[OUT]).max(0.0) * v[X].abs() + (v[IN] - v[REF]).max(0.0) * self.iq)
    }
    /// Classic's `elementI` is the branch unknown `x[k]`.
    fn element_current(&self, v: &[f64], _e: &Eval) -> f64 {
        v[X]
    }
}

pub fn check(_: usize, p: &[f64], _: &[f64]) -> Result<(), String> {
    for (k, name) in [(param::VREG, "regulated voltage"), (param::VDROP, "vdropout"), (param::ILIMIT, "iLimit")] {
        if !p[k].is_finite() {
            return Err(format!("params[{k}]: {name} {} is not finite", p[k]));
        }
    }
    if !(p[param::IQ].is_finite() && p[param::IQ] >= 0.0) {
        return Err(format!("params[{}]: quiescent current {} is not finite and non-negative", param::IQ, p[param::IQ]));
    }
    if !(p[param::R_PULL].is_finite() && p[param::R_PULL] >= 0.0) {
        return Err(format!("params[{}]: pull-down {} is not finite and non-negative", param::R_PULL, p[param::R_PULL]));
    }
    Ok(())
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Regulator {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vreg, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vdrop, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ilimit, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.iq, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.g_pull, w); }
        n
    }
}
