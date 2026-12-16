//! `relay` (W4-E; spec core/spec/w4-classic-semantics.md section 2, classic
//! `relayModel`, `EA:189-342`): an R+L coil and a changeover contact pair
//! whose state is a committed flag with a voltage hysteresis band.
//!
//! The law only: the coil's backward-Euler Norton companion (spec 1.4; the
//! relay never uses the trapezoid), its DC resistor, the contact stamp of the
//! committed regime, the commit (`EA:286-313`), the DC operating point's
//! winding commit (`SE:4361-4373`, spec 1.8: the relay is NOT held during the
//! ladder, its regime may flip there), the signed switching distances the
//! regime framework (D-K 1.5, `solve::regime`) locates a pull-in or drop-out
//! with, and the small-signal admittances (spec 2.6). Placement in a solver is
//! not in this module (see the W4-E notes: a static contact partition is a
//! regime kernel the W3-G framework declines today).
//!
//! Pins by id, in record order: `coil_a`, `coil_b`, `com`, `no`, `nc`.
//! Galvanic groups `[coil_a, coil_b]` and `[com, no, nc]` (`EA:187`).

// No solver places a relay yet; the test build exercises every item.
#![cfg_attr(not(test), allow(dead_code))]

use crate::devices::Contribution;

/// Record params `[coilR, coilL, vPull, vDrop]` (catalog `relay-spdt-5v`
/// `default_params {70, 0.05, 3.5, 1.5}`, the code literals too, spec 2.1).
pub mod param {
    pub const COIL_R: usize = 0;
    pub const COIL_L: usize = 1;
    pub const V_PULL: usize = 2;
    pub const V_DROP: usize = 3;
    pub const COUNT: usize = 4;
}

/// Pin indices into the record's `pins`.
pub mod pin {
    pub const COIL_A: usize = 0;
    pub const COIL_B: usize = 1;
    pub const COM: usize = 2;
    pub const NO: usize = 3;
    pub const NC: usize = 4;
}

/// A closed contact: classic's literal `CONTACT_R = 1e-3` ohm (`EA:263`),
/// not authorable.
pub const CONTACT_G: f64 = 1.0 / 1e-3;

/// The resolved params: `coilR = max(1, .)`, `coilL = max(1e-6, .)`,
/// `vPull`, `vDrop` as authored (neither clamped nor checked against the
/// other, spec 2.1).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Relay {
    pub r: f64,
    pub l: f64,
    pub v_pull: f64,
    pub v_drop: f64,
}

/// The committed record (`RelayEngineState`, `SE:262-266`): the coil
/// current `coil_a -> coil_b` and the contact flag. Default `{0, false}`.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct State {
    pub i_coil: f64,
    pub energized: bool,
}

impl Relay {
    pub fn from_params(p: &[f64]) -> Self {
        Relay { r: p[param::COIL_R].max(1.0), l: p[param::COIL_L].max(1e-6), v_pull: p[param::V_PULL], v_drop: p[param::V_DROP] }
    }

    /// The coil's transient companion: `G = 1/(R + L/h)`, history
    /// `G (L/h) iCoil` (`EA:245-253`). `i_ab = G v_ab + injection`.
    pub fn coil_companion(&self, h: f64, st: &State) -> Contribution {
        let l_over_h = self.l / h.max(1e-30);
        let g = 1.0 / (self.r + l_over_h);
        Contribution { pin_a: pin::COIL_A, pin_b: pin::COIL_B, conductance: g, injection: g * l_over_h * st.i_coil }
    }

    /// The coil in a DC solve: the plain resistor `R` (`EA:235-243`).
    pub fn coil_dc(&self) -> Contribution {
        Contribution::conductance(pin::COIL_A, pin::COIL_B, 1.0 / self.r)
    }

    /// The contact the committed flag closes: `com-no` when energised, else
    /// `com-nc`; the other contact stamps nothing (`EA:262-270`).
    pub fn contact(st: &State) -> Contribution {
        Contribution::conductance(pin::COM, if st.energized { pin::NO } else { pin::NC }, CONTACT_G)
    }

    /// The flag after a solve whose coil voltage is `v_ab` (`EA:303-310`):
    /// pulls in at `|v| >= vPull` from released, drops out at `|v| < vDrop`
    /// from energised, else holds.
    pub fn next_energized(&self, energized: bool, v_ab: f64) -> bool {
        let a = v_ab.abs();
        if !energized {
            a >= self.v_pull
        } else {
            a >= self.v_drop
        }
    }

    /// The accepted-step commit (`EA:286-313`): the companion's own current
    /// (equal to the matrix's, the stamp being linear) and the new flag.
    pub fn commit(&self, h: f64, prev: &State, v_ab: f64) -> State {
        let c = self.coil_companion(h, prev);
        State { i_coil: c.conductance * v_ab + c.injection, energized: self.next_energized(prev.energized, v_ab) }
    }

    /// The DC operating point's commit (spec 1.8, `SE:4361-4373`): the
    /// ladder ran the ordinary flag commit, and the winding current is then
    /// overwritten by `vCoil / coilR`.
    pub fn commit_dc(&self, prev: &State, v_ab: f64) -> State {
        State { i_coil: v_ab / self.r, energized: self.next_energized(prev.energized, v_ab) }
    }

    /// The held regime's signed distance to its one boundary at coil voltage
    /// `v_ab`, positive inside: released `vPull - |v|` (pulls in at `<= 0`),
    /// energised `|v| - vDrop` (drops out at `< 0`). Continuous in `v_ab`, so
    /// the crossing search of `solve::regime` can locate the instant.
    pub fn switching(&self, energized: bool, v_ab: f64) -> f64 {
        if energized {
            v_ab.abs() - self.v_drop
        } else {
            self.v_pull - v_ab.abs()
        }
    }

    /// The coil's small-signal admittance `1/(R + jwL)` as `(g, b)`
    /// (`EA:321-341`); the committed contact is `CONTACT_G` (real) on the
    /// pair [`Self::contact`] names.
    pub fn coil_ac(&self, omega: f64) -> (f64, f64) {
        let xl = omega * self.l;
        let den = self.r * self.r + xl * xl;
        (self.r / den, -xl / den)
    }
}

/// `elementI` for a relay: the committed coil current `a -> b` (`EA:314-320`;
/// telemetry `reference: "coil"`).
pub fn element_current(st: &State) -> f64 {
    st.i_coil
}

/// The fraction of a step at which a distance going from `d0` (inside, > 0)
/// to `d1` (crossed, <= 0) crosses zero, by linear interpolation; `None`
/// when it did not cross.
pub fn crossing_fraction(d0: f64, d1: f64) -> Option<f64> {
    (d0 > 0.0 && d1 <= 0.0).then(|| d0 / (d0 - d1))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn default_relay() -> Relay {
        Relay::from_params(&[70.0, 0.05, 3.5, 1.5])
    }

    /// One series loop: a source `vs(t)` through `rs` into the coil, stepped
    /// by backward Euler as classic does (the coil companion plus `rs`), the
    /// node voltage being the coil voltage. Returns the coil voltage.
    fn be_step(relay: &Relay, rs: f64, vs: f64, h: f64, st: &State) -> f64 {
        let c = relay.coil_companion(h, st);
        // KCL at the coil node: (vs - v)/rs = G v + inj.
        if rs == 0.0 {
            vs
        } else {
            (vs / rs - c.injection) / (1.0 / rs + c.conductance)
        }
    }

    #[test]
    fn params_clamp_as_classic() {
        let r = Relay::from_params(&[0.2, 0.0, 9.0, -1.0]);
        assert_eq!((r.r, r.l, r.v_pull, r.v_drop), (1.0, 1e-6, 9.0, -1.0));
    }

    #[test]
    fn five_volts_energises_at_the_seed_and_settles_to_v_over_r() {
        // Spec 2.5: the 1e-12 s seed solve reads the full source voltage and
        // energises; then 400 steps of 50 us settle at 5/70 A (wave6-relay :261).
        let relay = default_relay();
        let mut st = relay.commit(1e-12, &State::default(), 5.0);
        assert!(st.energized);
        assert!(st.i_coil.abs() < 1e-9);
        for _ in 0..400 {
            st = relay.commit(50e-6, &st, 5.0);
        }
        assert!((st.i_coil - 5.0 / 70.0).abs() < 1e-9, "{}", st.i_coil);
        assert_eq!(Relay::contact(&st), Contribution::conductance(pin::COM, pin::NO, 1000.0));
        assert_eq!(Relay::contact(&State::default()), Contribution::conductance(pin::COM, pin::NC, 1000.0));
    }

    #[test]
    fn hysteresis_band_holds_either_state() {
        let relay = default_relay();
        // wave6-relay :355: a released relay at 2 V stays released.
        assert!(!relay.next_energized(false, 2.0));
        assert!(relay.next_energized(true, 2.0));
        assert!(relay.next_energized(false, -3.5), "pull-in is on |v|");
        assert!(!relay.next_energized(true, 1.4999));
        assert!(relay.next_energized(true, -1.5));
        assert!(!relay.next_energized(true, 0.0), "wave6-relay :315: 0 V releases");
        assert!(relay.switching(false, 3.0) > 0.0 && relay.switching(false, 3.6) < 0.0);
        assert!(relay.switching(true, 1.6) > 0.0 && relay.switching(true, -1.4) < 0.0);
    }

    #[test]
    fn rl_time_constant_matches_the_closed_form() {
        // wave6-relay :388 asks for 50..95 % at one tau; the BE companion at
        // h = tau/1000 is within 0.05 % of 1 - 1/e (closed form, the truth).
        let relay = default_relay();
        let tau = relay.l / relay.r;
        let h = tau / 1000.0;
        let mut st = State::default();
        for _ in 0..1000 {
            st = relay.commit(h, &st, 5.0);
        }
        let truth = (5.0 / 70.0) * (1.0 - (-1.0f64).exp());
        assert!(((st.i_coil - truth) / truth).abs() < 5e-4, "{} vs {truth}", st.i_coil);
    }

    /// The coil voltage of `ramp k t` through `rs` into `R + L` (closed form):
    /// `i = (k/Rt)(t - tau (1 - e^{-t/tau}))`, `tau = L/Rt`, `v = k t - rs i`.
    fn ramp_coil_voltage(relay: &Relay, rs: f64, k: f64, t: f64) -> f64 {
        let rt = relay.r + rs;
        let tau = relay.l / rt;
        k * t - rs * (k / rt) * (t - tau * (1.0 - (-t / tau).exp()))
    }

    #[test]
    fn pull_in_instant_matches_the_closed_form_truth() {
        // A 1 kV/s ramp through 30 ohm: the coil voltage lags the ramp by the
        // RL loop; the truth instant (bisection on the closed form) against
        // the BE stepping at h = 20 ns with the crossing located inside the
        // step by its switching distance. Gate: 10 ns (ABS_TIME, spec 1.6).
        let relay = default_relay();
        let (rs, k) = (30.0, 1000.0);
        let (mut lo, mut hi) = (0.0, 0.1);
        for _ in 0..200 {
            let mid = 0.5 * (lo + hi);
            if ramp_coil_voltage(&relay, rs, k, mid) >= relay.v_pull {
                hi = mid;
            } else {
                lo = mid;
            }
        }
        let truth = hi;
        assert!(truth > relay.v_pull / k, "the series resistor delays the pull-in");
        let h = 2e-8;
        let mut st = State::default();
        let mut t = 0.0;
        let mut v_prev = 0.0;
        let found = loop {
            let v = be_step(&relay, rs, k * (t + h), h, &st);
            if let Some(f) = crossing_fraction(relay.switching(st.energized, v_prev), relay.switching(st.energized, v)) {
                break t + f * h;
            }
            st = relay.commit(h, &st, v);
            v_prev = v;
            t += h;
            assert!(t < 0.1);
        };
        assert!((found - truth).abs() < 10e-9, "located {found} vs truth {truth}");
    }

    #[test]
    fn drop_out_instant_matches_the_closed_form_truth() {
        // An energised coil fed from 12 V through 600 ohm from rest: the coil
        // voltage starts at 12 V and decays to 12*70/670 = 1.254 V < vDrop,
        // so it drops out at t = tau ln(a / (a - (1 - vDrop/V))), a = rs/(R+rs).
        let relay = default_relay();
        let (rs, v) = (600.0, 12.0);
        let rt = relay.r + rs;
        let tau = relay.l / rt;
        let a = rs / rt;
        let truth = tau * (a / (a - (1.0 - relay.v_drop / v))).ln();
        let h = tau / 2000.0;
        let mut st = State { i_coil: 0.0, energized: true };
        let mut t = 0.0;
        let mut v_prev = v;
        let found = loop {
            let vc = be_step(&relay, rs, v, h, &st);
            if let Some(f) = crossing_fraction(relay.switching(st.energized, v_prev), relay.switching(st.energized, vc)) {
                break t + f * h;
            }
            st = relay.commit(h, &st, vc);
            v_prev = vc;
            t += h;
            assert!(t < 1.0);
        };
        assert!(((found - truth) / truth).abs() < 1e-3, "located {found} vs truth {truth}");
    }

    #[test]
    fn dc_commit_flips_inside_the_ladder_and_normalises_the_coil() {
        let relay = default_relay();
        let st = relay.commit_dc(&State { i_coil: 0.3, energized: false }, 5.0);
        assert_eq!(st, State { i_coil: 5.0 / 70.0, energized: true });
        assert_eq!(relay.coil_dc(), Contribution::conductance(0, 1, 1.0 / 70.0));
    }

    #[test]
    fn ac_admittance_is_one_over_r_plus_jwl() {
        let relay = default_relay();
        let w = 2.0 * std::f64::consts::PI * 1000.0;
        let (g, b) = relay.coil_ac(w);
        // (g + jb)(R + jwL) = 1
        let (re, im) = (g * relay.r - b * w * relay.l, g * w * relay.l + b * relay.r);
        assert!((re - 1.0).abs() < 1e-12 && im.abs() < 1e-12);
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Relay {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.r, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.l, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.v_pull, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.v_drop, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for State {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.i_coil, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.energized, w); }
        n
    }
}
