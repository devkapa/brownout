//! W3-X: `dcdc_converter`, a behavioural non-isolated buck module, as one
//! regime kernel (D-K 1.5, W3-G; w3-classic-semantics section 14).
//!
//! Classic (`dcdcConverterModel`, AR:461-757) gives the part one MNA branch
//! row `x[k]` (the output current, negative while delivering) whose
//! constraint a regime picks: REG `V_o = vout`, DROPOUT (the identified buck
//! `dcdc-buck-5v` only) `V_o - V_i = -vdropout`, CC `x[k] = -iLimit`, OFF
//! `x[k] = 0`, with `V_o = V(out+) - V(out-)` and `V_i = V(in+) - V(in-)`.
//! As W3R3's regulators, the core carries `x[k]` as a fifth terminal `X` on an
//! internal node compile allocates; its row is the regime's constraint.
//!
//! The input is a constant-power load `Iin = Pout / (eta V_i)` drawn from
//! `in+` into `in-` while the part is not OFF. Classic couples it to the
//! present solve (`Pout = min(max(0, V_o), compliance) min(|x|, iLimit)`)
//! for the identified buck and in every solve that starts from or enters CC,
//! and otherwise (the "legacy behavioural converter", REG without the uid)
//! holds the committed `iin` of the step before (Q-W3-75: reproduced). The
//! kernel's state carries that committed `iin` and whether the committed
//! regime was CC.
//!
//! UVLO (PLAN decision 8 (a); Q-W3-74): classic tests the window
//! `vinMin <= V_i <= vinMax` on every iterate with no hysteresis, so behind a
//! current-limited supply that cannot carry the converter's power the part
//! has no static operating point (D3). Here OFF is left only inside the
//! window (turn-on at `vinMin`, classic's), but a running part turns OFF
//! only below `vinMin - hysteresis` (or above `vinMax`). The hysteresis is
//! the LM2596 datasheet's figure (TI SNVS124G, section 8.3.2, Figure 8-4:
//! "approximately equal to the value of the output voltage"; on at 13 V, off
//! at 8 V for a 5 V output), so compile defaults it to `vout`. Inside the
//! band the identified buck runs in DROPOUT, whose input draw rises with
//! `V_i`, so a limited supply finds a stable operating point there; a supply
//! that cannot carry the part even there drives `V_i` under the turn-off
//! threshold and the part locks out until `V_i` is back at `vinMin`.
//!
//! Terminals `[in+, in-, out+, out-, X]`.

use crate::devices::kernel::{DeviceKernel, Eval, Want};

pub const IP: usize = 0;
pub const IN: usize = 1;
pub const OP: usize = 2;
pub const ON: usize = 3;
/// The branch unknown `x[k]` (amperes, negative while delivering).
pub const X: usize = 4;

pub mod param {
    pub const VOUT: usize = 0;
    pub const ETA: usize = 1;
    pub const ILIMIT: usize = 2;
    /// Classic's `vinMin`: the turn-on threshold.
    pub const VIN_MIN: usize = 3;
    pub const VIN_MAX: usize = 4;
    /// The identified buck's dropout headroom; negative = the legacy
    /// converter (no DROPOUT regime, the committed input current in REG).
    pub const VDROP: usize = 5;
    /// UVLO hysteresis, volts: a running part turns OFF below `vinMin - this`.
    pub const HYST: usize = 6;
    pub const COUNT: usize = 7;
}

pub const REG: u8 = 0;
pub const DROPOUT: u8 = 1;
pub const CC: u8 = 2;
pub const OFF: u8 = 3;

/// The input voltage the power law divides by inside a Newton solve (a held
/// regime's iterate may pass through 0; every committed point is in range).
const VIN_FLOOR: f64 = 1e-3;

#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct Dcdc {
    pub vout: f64,
    pub eta: f64,
    pub ilimit: f64,
    pub von: f64,
    pub vmax: f64,
    pub voff: f64,
    /// `Some(vdropout)` for the identified buck.
    pub vdrop: Option<f64>,
}

/// Committed: classic's `icState.iin` and whether the committed `reg` was CC.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(crate) struct DcdcState {
    pub iin: f64,
    pub was_cc: bool,
}

impl Dcdc {
    pub(crate) fn from_params(p: &[f64]) -> Self {
        let von = p[param::VIN_MIN];
        Dcdc {
            vout: p[param::VOUT],
            eta: p[param::ETA],
            ilimit: p[param::ILIMIT],
            von,
            vmax: p[param::VIN_MAX],
            voff: (von - p[param::HYST]).max(0.0),
            vdrop: (p[param::VDROP] >= 0.0).then_some(p[param::VDROP]),
        }
    }

    /// W3X3: the input voltages where this part's draw changes form (the
    /// dropout corner `vout + vdropout`, the UVLO turn-off and turn-on, the
    /// input ceiling), for a current-limited supply's CC entry to search
    /// across (`solve::hub` `exact_cc_entry`): the constant-power draw falls
    /// as the input rises, so the CC root a rail Newton from the setpoint
    /// reaches is the unstable one above it, and the stable one sits under
    /// one of these.
    pub(crate) fn input_edges(&self) -> impl Iterator<Item = f64> {
        [self.vdrop.map(|d| self.vout + d), Some(self.voff), Some(self.von), Some(self.vmax)].into_iter().flatten()
    }

    fn vin(v: &[f64]) -> f64 {
        v[IP] - v[IN]
    }

    fn vo(v: &[f64]) -> f64 {
        v[OP] - v[ON]
    }

    /// Classic's entry clamp: `|I| > limit + 1e-12 + 1e-6 limit`.
    fn over(&self, x: f64) -> bool {
        self.ilimit > 0.0 && x.abs() > self.ilimit + 1e-12 + 1e-6 * self.ilimit
    }

    /// REG, or DROPOUT for the identified buck without headroom.
    fn by_headroom(&self, vin: f64) -> u8 {
        match self.vdrop {
            Some(d) if vin < self.vout + d => DROPOUT,
            _ => REG,
        }
    }

    /// The attainable output: the setpoint, or the buck's max-duty ceiling.
    fn compliance(&self, vin: f64) -> f64 {
        match self.vdrop {
            Some(d) => self.vout.min((vin - d).max(0.0)),
            None => self.vout,
        }
    }

    /// The constraint row of `regime` and its slopes `[d/dV_ip, d/dV_in, d/dV_op, d/dV_on, d/dx]`.
    fn constraint(&self, v: &[f64], regime: u8) -> (f64, [f64; 5]) {
        match regime {
            REG => (Self::vo(v) - self.vout, [0.0, 0.0, 1.0, -1.0, 0.0]),
            DROPOUT => (Self::vo(v) - Self::vin(v) + self.vdrop.unwrap_or(0.0), [-1.0, 1.0, 1.0, -1.0, 0.0]),
            CC => (v[X] + self.ilimit, [0.0, 0.0, 0.0, 0.0, 1.0]),
            _ => (v[X], [0.0, 0.0, 0.0, 0.0, 1.0]),
        }
    }

    /// Classic's present-solve input current and its slopes
    /// `[d/dV_ip, d/dV_in, d/dV_op, d/dV_on, d/dx]`.
    fn live_iin(&self, v: &[f64]) -> (f64, [f64; 5]) {
        let vin = Self::vin(v);
        let vin_e = vin.max(VIN_FLOOR);
        let k = 1.0 / (self.eta * vin_e);
        let compl = self.compliance(vin);
        let vo = Self::vo(v);
        let (vo_b, dvo_dvo, dvo_dvin) = if vo <= 0.0 {
            (0.0, 0.0, 0.0)
        } else if vo < compl {
            (vo, 1.0, 0.0)
        } else {
            let buck_ceiling = self.vdrop.is_some_and(|d| vin - d < self.vout && vin - d > 0.0);
            (compl, 0.0, if buck_ceiling { 1.0 } else { 0.0 })
        };
        let ax = v[X].abs();
        let (io_b, dio_dx) = if ax < self.ilimit { (ax, if v[X] < 0.0 { -1.0 } else { 1.0 }) } else { (self.ilimit, 0.0) };
        let iin = vo_b * io_b * k;
        let dvin = io_b * dvo_dvin * k - if vin > VIN_FLOOR { iin / vin_e } else { 0.0 };
        let dvo = io_b * dvo_dvo * k;
        (iin, [dvin, -dvin, dvo, -dvo, vo_b * dio_dx * k])
    }

    /// Classic's legacy converter in REG draws the committed `iin` of the
    /// step before; the core's stepped partition commits no kernel state
    /// (`DeviceKernel::commit` has no call site on this base), so every
    /// regime draws the present-solve `Iin` (NOTES, divergence row: equal at
    /// every steady state, classic's lags one step after a REG load change).
    fn live(&self, _st: &DcdcState, _regime: u8) -> bool {
        true
    }
}

impl DeviceKernel for Dcdc {
    const PINS: usize = 5;
    const INTERNAL: usize = 0;
    const DYNAMIC: bool = false;
    const REGIMES: u8 = 4;
    /// W3X4: classic selects this kind's regime inside each Newton solve
    /// with the regulators' active sets (amps-regulators.ts `dcdcConverterModel`:
    /// `regulatorHeadroomRegime`, `useCurrentLimitEntryClamp`,
    /// `useCurrentLimitComplianceClamp`), so its CC entry, CC exit and
    /// headroom flips are taken over the step that proposes them
    /// ([`within_solve`](DeviceKernel::within_solve)), never located.
    const ACTIVE_SETS: bool = true;
    /// Classic's initial `{reg: 3}` (SE:3321-3326): OFF until a solve proves the input in its window.
    const START: u8 = OFF;
    type State = DcdcState;
    fn eval(&self, v: &[f64], st: &DcdcState, regime: u8, want: Want, out: &mut Eval) {
        // X's row is the regime's constraint, less the node shunt every local
        // row carries (so REG and DROPOUT hold their target exactly).
        let (c, d) = self.constraint(v, regime);
        let shunt = crate::solve::static_part::NODE_RSHUNT_G;
        out.i[OP] += v[X];
        out.i[ON] -= v[X];
        out.i[X] += c - shunt * v[X];
        if want.jacobian {
            out.g[OP][X] += 1.0;
            out.g[ON][X] -= 1.0;
            for (t, &s) in d.iter().enumerate() {
                out.g[X][t] += s;
            }
            out.g[X][X] -= shunt;
        }
        if regime == OFF {
            return;
        }
        let (iin, di) = if self.live(st, regime) { self.live_iin(v) } else { (st.iin, [0.0; 5]) };
        let _ = st;
        out.i[IP] += iin;
        out.i[IN] -= iin;
        if want.jacobian {
            for (t, &s) in di.iter().enumerate() {
                out.g[IP][t] += s;
                out.g[IN][t] -= s;
            }
        }
    }
    /// Classic's commit (AR:632-705) with the entry clamp's threshold, plus
    /// the UVLO hysteresis (module text).
    fn regime_of(&self, v: &[f64], _st: &DcdcState, now: u8) -> u8 {
        let vin = Self::vin(v);
        if !vin.is_finite() || vin > self.vmax {
            return OFF;
        }
        if now == OFF {
            return if vin >= self.von { self.by_headroom(vin) } else { OFF };
        }
        if vin < self.voff {
            return OFF;
        }
        match now {
            CC if Self::vo(v) >= self.compliance(vin) => self.by_headroom(vin),
            CC => CC,
            _ if self.over(v[X]) => CC,
            _ => self.by_headroom(vin),
        }
    }
    /// W3X4: classic's per-solve active sets (the regulator's,
    /// `Regulator::within_solve`): after the first selection the headroom
    /// regimes only lose capability, REG -> DROPOUT -> OFF; CC is entered at
    /// any point (the entry clamp) and left by its compliance, after which
    /// it is not entered again in that solve. OFF is left whenever the
    /// iterate's input is in the window (classic's `inputPowered` maps a
    /// committed OFF to REG on every iterate).
    fn within_solve(&self, first: bool, seen: u32, now: u8, to: u8) -> u8 {
        let capability = |r: u8| match r {
            REG => 2,
            DROPOUT => 1,
            _ => 0,
        };
        if to == CC {
            return if seen & (1 << CC) != 0 && now != CC { now } else { CC };
        }
        if now == CC || now == OFF || first || capability(to) < capability(now) {
            to
        } else {
            now
        }
    }
    /// W3X6: REG held with OFF (the lock-out slide behind a supply that
    /// cannot carry the part, with no capacitance on its input: R113's
    /// two-state average, W3-G2's hold) at REG's share `a`. OFF's output
    /// current is 0, so the averaged `x` is `a x_on`, the input draw
    /// `a vout |x_on| / (eta V_i) = vout |x| / (eta V_i)` (REG holds
    /// `V_o = vout` exactly while on, whatever the load), and the output
    /// `V_o = a vout`, OFF's being 0 (no source drives a converter's output
    /// when off; the averaged output of the load it feeds). The generic
    /// blend `a (V_o - vout) + (1 - a) x` mixes volts with amps: into
    /// 10 ohm its output rose with the share off (13.7 V at a = 0.136) and no
    /// share put the input on the 2 V turn-off. Other pairs blend.
    fn eval_held(&self, v: &[f64], _st: &DcdcState, regime: u8, to: u8, duty: f64, want: Want, out: &mut Eval) -> bool {
        let a = match (regime, to) {
            (REG, OFF) => 1.0 - duty,
            (OFF, REG) => duty,
            _ => return false,
        };
        let shunt = crate::solve::static_part::NODE_RSHUNT_G;
        out.i[OP] += v[X];
        out.i[ON] -= v[X];
        out.i[X] += Self::vo(v) - a * self.vout - shunt * v[X];
        let vin = Self::vin(v);
        let vin_e = vin.max(VIN_FLOOR);
        let k = 1.0 / (self.eta * vin_e);
        let iin = self.vout * v[X].abs() * k;
        out.i[IP] += iin;
        out.i[IN] -= iin;
        if want.jacobian {
            out.g[OP][X] += 1.0;
            out.g[ON][X] -= 1.0;
            out.g[X][OP] += 1.0;
            out.g[X][ON] -= 1.0;
            out.g[X][X] -= shunt;
            let dvin = if vin > VIN_FLOOR { -iin / vin_e } else { 0.0 };
            let dx = self.vout * k * if v[X] < 0.0 { -1.0 } else { 1.0 };
            for (t, s) in [(IP, dvin), (IN, -dvin), (X, dx)] {
                out.g[IP][t] += s;
                out.g[IN][t] -= s;
            }
        }
        true
    }
    /// The boundaries a held regime can cross inside a step, located: the
    /// UVLO thresholds (the running part's turn-off, OFF's turn-on; the
    /// core's hysteresis, decision 8) and the window's top. Positive inside
    /// the held regime. W3X4: the CC entry and exit and the buck's headroom
    /// are classic's per-solve active sets (`ACTIVE_SETS`), not located:
    /// locating the CC exit cut the 0.6.1 cold-start trajectory 4e-6 A off
    /// classic (regulator-cc-exit), as it did the regulators' (W3-R2).
    fn switching(&self, v: &[f64], _st: &DcdcState, regime: u8, out: &mut [f64]) {
        let vin = Self::vin(v);
        out[0] = if regime == OFF { self.von - vin } else { vin - self.voff };
        out[1] = self.vmax - vin;
        out[2] = 1.0;
        out[3] = 1.0;
    }
    /// Classic's committed `iin = vOut iOut / (eta vin)` when powered.
    fn commit(&self, v: &[f64], st: &mut DcdcState, regime: u8) {
        let vin = Self::vin(v);
        st.was_cc = regime == CC;
        st.iin = if regime == OFF || vin <= 0.0 { 0.0 } else { (Self::vo(v).abs() * v[X].abs() / (self.eta * vin)).max(0.0) };
    }
    /// Classic's `elementI` is the branch unknown `x[k]`.
    fn element_current(&self, v: &[f64], _e: &Eval) -> f64 {
        v[X]
    }
}

pub fn check(_: usize, p: &[f64], _: &[f64]) -> Result<(), String> {
    for (k, name) in [(param::VOUT, "vout"), (param::ETA, "eta"), (param::ILIMIT, "iLimit"), (param::VIN_MIN, "vinMin"), (param::VIN_MAX, "vinMax"), (param::VDROP, "vdropout"), (param::HYST, "UVLO hysteresis")] {
        if !p[k].is_finite() {
            return Err(format!("params[{k}]: {name} {} is not finite", p[k]));
        }
    }
    if !(p[param::ETA] > 0.0 && p[param::ETA] <= 1.0) {
        return Err(format!("params[{}]: eta {} is not in (0, 1]", param::ETA, p[param::ETA]));
    }
    if p[param::VOUT] < 0.0 || p[param::ILIMIT] < 0.0 || p[param::VIN_MIN] < 0.0 || p[param::HYST] < 0.0 || p[param::VIN_MAX] < p[param::VIN_MIN] {
        return Err("dcdc_converter: vout, iLimit, vinMin and the hysteresis must be >= 0 and vinMax >= vinMin".into());
    }
    Ok(())
}

#[cfg(test)]
mod w3x6_tests {
    use super::*;

    /// W3X6: REG held with OFF is the two-state average (the slide's law):
    /// at the 12 V / 0.2 A supply's slide (input on the 2 V turn-off, REG's
    /// share 0.136 into 10 ohm) the output row holds `a vout` and the draw
    /// is the limit; either orientation of the hold; the Jacobian against
    /// central differences.
    #[test]
    fn w3x6_reg_held_with_off_is_the_two_state_average() {
        let k = Dcdc::from_params(&[5.0, 0.85, 2.0, 7.0, 35.0, -1.0, 5.0]);
        let st = DcdcState::default();
        let a = 0.136;
        let v = [2.0, 0.0, a * 5.0, 0.0, -a * 0.5];
        let want = Want { jacobian: true, charge: false };
        let at = |v: &[f64], regime: u8, to: u8, duty: f64| {
            let mut e = Eval::ZERO;
            assert!(k.eval_held(v, &st, regime, to, duty, want, &mut e), "REG with OFF has its own average");
            e
        };
        let e = at(&v, REG, OFF, 1.0 - a);
        assert_eq!(e.i, at(&v, OFF, REG, a).i);
        assert!(e.i[X].abs() <= 1e-12, "the output row at a vout: {}", e.i[X]);
        assert!((e.i[IP] - 0.2).abs() <= 1e-12 && e.i[IN] == -e.i[IP], "the draw {} A", e.i[IP]);
        let mut blend = Eval::ZERO;
        assert!(!k.eval_held(&v, &st, CC, OFF, 0.5, want, &mut blend), "other pairs blend");
        for t in 0..5 {
            let h = 1e-7;
            let (mut up, mut dn) = (v, v);
            up[t] += h;
            dn[t] -= h;
            let (eu, ed) = (at(&up, REG, OFF, 1.0 - a), at(&dn, REG, OFF, 1.0 - a));
            for r in 0..5 {
                let fd = (eu.i[r] - ed.i[r]) / (2.0 * h);
                assert!((fd - e.g[r][t]).abs() <= 1e-6 * fd.abs().max(1.0), "d i[{r}] / d v[{t}]: {} against {fd}", e.g[r][t]);
            }
        }
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Dcdc {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vout, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.eta, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ilimit, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.von, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vmax, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.voff, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vdrop, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for DcdcState {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.iin, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.was_cc, w); }
        n
    }
}
