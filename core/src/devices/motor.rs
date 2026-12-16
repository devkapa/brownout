//! `dc_motor` (W4-E; spec core/spec/w4-classic-semantics.md section 3,
//! classic `dcMotorModel`, `EA:344-479`): a series R+L winding with a
//! back-EMF `Ke omega` and a rotor `J domega/dt = Kt i - b omega - TL`.
//!
//! The law only, in two integrations of the same state record:
//! - classic's (the gate reference, R172): the winding's backward-Euler Norton
//!   companion with the back-EMF of the COMMITTED speed (explicit coupling),
//!   then forward Euler on the speed with the NEW current (`EA:426-454`);
//! - the implicit one (Q-W4-6): backward Euler on `(i, omega)` together. The
//!   speed is eliminated, so it is still a two-terminal Norton companion
//!   `i_ab = G v_ab + injection` (no internal unknown), with
//!   `G = 1/(R + L/h + Ke Kt/(J/h + b))`. It has no step limit and no
//!   one-step back-EMF lag (the fine-reference side of R174).
//!
//! Plus the DC companion (spec 1.4: `R` with the held speed's back-EMF as a
//! Norton offset), the DC operating point's winding commit (spec 1.8: the
//! motor IS held in the ladder, `iWinding = (v - Ke omega_held)/R`,
//! `SE:4375-4388`), the small-signal winding admittance (spec 3.6, no
//! motional impedance), and the explicit loop's step limit (spec 3.3).
//!
//! Pins by id: `m1` (+), `m2` (-).

// No solver places a motor yet; the test build exercises every item.
#![cfg_attr(not(test), allow(dead_code))]

use crate::devices::Contribution;

/// Record params `[windingR, windingL, Ke, Kt, inertia, friction,
/// loadTorque]` (catalog `dc-motor` `default_params {5, 0.002, 0.01, 0.01,
/// 1e-5, 1e-5, 0}`, spec 3.1).
pub mod param {
    pub const R: usize = 0;
    pub const L: usize = 1;
    pub const KE: usize = 2;
    pub const KT: usize = 3;
    pub const J: usize = 4;
    pub const B: usize = 5;
    pub const TL: usize = 6;
    pub const COUNT: usize = 7;
}

/// The resolved params with classic's clamps (spec 3.1): `R >= 0.001`,
/// `L >= 1e-9`, `J >= 1e-12`, `b >= 0`; `Ke`, `Kt`, `TL` as authored.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Motor {
    pub r: f64,
    pub l: f64,
    pub ke: f64,
    pub kt: f64,
    pub j: f64,
    pub b: f64,
    pub tl: f64,
}

/// The committed record (`MotorEngineState`, `SE:284-287`): the winding
/// current `m1 -> m2` and the signed rotor speed (rad/s).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct State {
    pub i_winding: f64,
    pub omega: f64,
}

impl Motor {
    pub fn from_params(p: &[f64]) -> Self {
        Motor {
            r: p[param::R].max(0.001),
            l: p[param::L].max(1e-9),
            ke: p[param::KE],
            kt: p[param::KT],
            j: p[param::J].max(1e-12),
            b: p[param::B].max(0.0),
            tl: p[param::TL],
        }
    }

    /// Classic's transient companion (`EA:397-409`): `G = 1/(R + L/h)`,
    /// `I_eq = G ((L/h) i - Ke omega)` with the committed speed.
    pub fn companion(&self, h: f64, st: &State) -> Contribution {
        let l_over_h = self.l / h.max(1e-30);
        let g = 1.0 / (self.r + l_over_h);
        Contribution { pin_a: 0, pin_b: 1, conductance: g, injection: g * (l_over_h * st.i_winding - self.ke * st.omega) }
    }

    /// Classic's commit (`EA:426-454`): the companion's current, then
    /// forward Euler on the speed with the new current and the old speed.
    pub fn commit(&self, h: f64, prev: &State, v_ab: f64) -> State {
        let c = self.companion(h, prev);
        let i = c.conductance * v_ab + c.injection;
        let torque = self.kt * i - self.b * prev.omega - self.tl;
        State { i_winding: i, omega: prev.omega + (h / self.j) * torque }
    }

    /// The implicit (backward Euler on `(i, omega)`) companion: with
    /// `m = J/h + b`, `omega1 = (J omega0/h + Kt i1 - TL)/m`, so
    /// `v = (R + L/h + Ke Kt/m) i1 - (L/h) i0 + Ke (J omega0/h - TL)/m`.
    pub fn companion_implicit(&self, h: f64, st: &State) -> Contribution {
        let h = h.max(1e-30);
        let l_over_h = self.l / h;
        let m = self.j / h + self.b;
        let g = 1.0 / (self.r + l_over_h + self.ke * self.kt / m);
        let offset = self.ke * (self.j * st.omega / h - self.tl) / m;
        Contribution { pin_a: 0, pin_b: 1, conductance: g, injection: g * (l_over_h * st.i_winding - offset) }
    }

    /// The implicit commit: the companion's current and the speed it implies.
    pub fn commit_implicit(&self, h: f64, prev: &State, v_ab: f64) -> State {
        let c = self.companion_implicit(h, prev);
        let i = c.conductance * v_ab + c.injection;
        let m = self.j / h + self.b;
        State { i_winding: i, omega: (self.j * prev.omega / h + self.kt * i - self.tl) / m }
    }

    /// The DC companion (`EA:385-395`): `R` with the held speed's back-EMF
    /// as the Norton offset `-Ke omega / R`.
    pub fn companion_dc(&self, st: &State) -> Contribution {
        Contribution { pin_a: 0, pin_b: 1, conductance: 1.0 / self.r, injection: -self.ke * st.omega / self.r }
    }

    /// The DC operating point's winding commit (spec 1.8, `SE:4375-4388`):
    /// the speed is held, the current is the DC companion's.
    pub fn commit_dc(&self, held: &State, v_ab: f64) -> State {
        State { i_winding: (v_ab - self.ke * held.omega) / self.r, omega: held.omega }
    }

    /// The winding's small-signal admittance `1/(R + jwL)` as `(g, b)`
    /// (`EA:462-478`); the motional impedance is outside classic's model.
    pub fn winding_ac(&self, omega: f64) -> (f64, f64) {
        let xl = omega * self.l;
        let den = self.r * self.r + xl * xl;
        (self.r / den, -xl / den)
    }

    /// The largest step classic's explicit speed update is stable at for the
    /// mechanical pole alone (spec 3.3): `2 J / (b + Kt Ke / R)`.
    pub fn explicit_step_limit(&self) -> f64 {
        let damping = self.b + self.kt * self.ke / self.r;
        if damping > 0.0 {
            2.0 * self.j / damping
        } else {
            f64::INFINITY
        }
    }

    /// The steady state under a constant `v` (the ODE's fixed point):
    /// `omega = (Kt v / R - TL) / (b + Kt Ke / R)`, `i = (v - Ke omega)/R`.
    pub fn steady(&self, v: f64) -> State {
        let omega = (self.kt * v / self.r - self.tl) / (self.b + self.kt * self.ke / self.r);
        State { i_winding: (v - self.ke * omega) / self.r, omega }
    }
}

/// `elementI` for a motor: the committed winding current `m1 -> m2`.
pub fn element_current(st: &State) -> f64 {
    st.i_winding
}

#[cfg(test)]
mod tests {
    use super::*;

    fn default_motor() -> Motor {
        Motor::from_params(&[5.0, 0.002, 0.01, 0.01, 1e-5, 1e-5, 0.0])
    }

    /// The motor ODE `L di/dt = v - R i - Ke w`, `J dw/dt = Kt i - b w - TL`
    /// integrated by classical RK4 at `h` from `st` for `n` steps (the truth).
    fn rk4(m: &Motor, v: f64, st: State, h: f64, n: usize) -> State {
        let f = |i: f64, w: f64| ((v - m.r * i - m.ke * w) / m.l, (m.kt * i - m.b * w - m.tl) / m.j);
        let (mut i, mut w) = (st.i_winding, st.omega);
        for _ in 0..n {
            let (a1, b1) = f(i, w);
            let (a2, b2) = f(i + 0.5 * h * a1, w + 0.5 * h * b1);
            let (a3, b3) = f(i + 0.5 * h * a2, w + 0.5 * h * b2);
            let (a4, b4) = f(i + h * a3, w + h * b3);
            i += h / 6.0 * (a1 + 2.0 * a2 + 2.0 * a3 + a4);
            w += h / 6.0 * (b1 + 2.0 * b2 + 2.0 * b3 + b4);
        }
        State { i_winding: i, omega: w }
    }

    fn run(m: &Motor, v: f64, h: f64, n: usize, implicit: bool) -> State {
        let mut st = State::default();
        for _ in 0..n {
            st = if implicit { m.commit_implicit(h, &st, v) } else { m.commit(h, &st, v) };
        }
        st
    }

    #[test]
    fn params_clamp_as_classic() {
        let m = Motor::from_params(&[0.0, 0.0, -1.0, 2.0, 0.0, -3.0, 0.5]);
        assert_eq!((m.r, m.l, m.ke, m.kt, m.j, m.b, m.tl), (0.001, 1e-9, -1.0, 2.0, 1e-12, 0.0, 0.5));
    }

    #[test]
    fn closed_form_figures_of_the_defaults() {
        // Spec 3.3: no-load 400 rad/s and 0.4 A at 6 V, tau_m 0.333 s, stall 1.2 A.
        let m = default_motor();
        let s = m.steady(6.0);
        assert!((s.omega - 400.0).abs() < 1e-9 && (s.i_winding - 0.4).abs() < 1e-12);
        let tau_m = m.j / (m.b + m.kt * m.ke / m.r);
        assert!((tau_m - 1.0 / 3.0).abs() < 1e-12);
        assert!((m.explicit_step_limit() - 2.0 / 3.0).abs() < 1e-12);
    }

    #[test]
    fn stall_current_with_no_back_emf() {
        // wave7-dcmotor :233: Ke = 0, 6 V, i = 6/5 = 1.2 A.
        let m = Motor::from_params(&[5.0, 0.002, 0.0, 0.01, 1e-5, 1e-5, 0.0]);
        let st = run(&m, 6.0, 50e-6, 400, false);
        assert!((st.i_winding - 1.2).abs() < 1e-6, "{}", st.i_winding);
    }

    #[test]
    fn spin_up_matches_the_rk4_truth() {
        // The spin-up at 6 V to t = 5 tau_m (wave7-dcmotor :268, 400 rad/s,
        // 0.4 A) and at t = tau_m, against RK4 at 1 us (the truth). Classic's
        // explicit loop at the test's 50 us lags by O(h); both integrations
        // are inside 1e-3 relative of the truth on omega and on i at 5 tau.
        let m = default_motor();
        let h = 50e-6;
        for (t, tol) in [(1.0f64 / 3.0, 2e-3), (5.0 / 3.0, 1e-3)] {
            let n = (t / h).round() as usize;
            let truth = rk4(&m, 6.0, State::default(), 1e-6, (t / 1e-6).round() as usize);
            for implicit in [false, true] {
                let st = run(&m, 6.0, h, n, implicit);
                let ew = ((st.omega - truth.omega) / truth.omega).abs();
                let ei = ((st.i_winding - truth.i_winding) / truth.i_winding).abs();
                assert!(ew < tol && ei < tol, "t {t} implicit {implicit}: omega {} vs {}, i {} vs {}", st.omega, truth.omega, st.i_winding, truth.i_winding);
            }
        }
        let end = rk4(&m, 6.0, State::default(), 1e-6, 1_666_667);
        assert!((end.omega - 400.0 * (1.0 - (-5.0f64).exp())).abs() < 0.1, "{}", end.omega);
    }

    #[test]
    fn back_emf_reduces_the_current_monotonically_after_the_electrical_rise() {
        // wave7-dcmotor :318: past the peak (about tau_e ln(tau_m/tau_e), 2.7 ms) the current falls.
        let m = default_motor();
        let mut st = State::default();
        let mut last = f64::INFINITY;
        for k in 0..2000 {
            st = m.commit(50e-6, &st, 6.0);
            if k > 120 {
                assert!(st.i_winding <= last, "step {k}");
            }
            last = st.i_winding;
        }
    }

    #[test]
    fn reverse_polarity_spins_backwards() {
        // wave7-dcmotor :369: no direction clamp.
        let m = default_motor();
        let st = run(&m, -6.0, 50e-6, 2000, false);
        assert!(st.omega < -1.0 && st.i_winding < 0.0);
    }

    #[test]
    fn a_coreless_motor_breaks_classics_explicit_loop_not_the_implicit_one() {
        // Spec 3.3 / Q-W4-6: J = 1e-7, Ke = Kt = 0.05, R = 2 has a step limit
        // near 1.6e-4 s; at h = 5e-4 classic's loop diverges, the implicit
        // companion settles on the steady state (the RK4 truth's end point).
        let m = Motor::from_params(&[2.0, 1e-4, 0.05, 0.05, 1e-7, 0.0, 0.0]);
        assert!((m.explicit_step_limit() - 1.6e-4).abs() < 1e-9);
        let explicit = run(&m, 6.0, 5e-4, 200, false);
        assert!(!(explicit.omega.abs() < 1e3), "classic's loop should have diverged: {}", explicit.omega);
        let implicit = run(&m, 6.0, 5e-4, 200, true);
        let truth = rk4(&m, 6.0, State::default(), 1e-7, 1_000_000);
        assert!((implicit.omega - truth.omega).abs() < 1e-6 * truth.omega.abs(), "{} vs {}", implicit.omega, truth.omega);
        assert!((truth.omega - 120.0).abs() < 1e-6);
    }

    #[test]
    fn unsigned_load_torque_drives_an_unpowered_motor_backwards() {
        // Q-W4-5 as classic has it: TL is subtracted for every omega, so an
        // unpowered motor settles at -TL/b (the winding shorted by 0 V here
        // adds Kt Ke / R damping: omega = -TL/(b + Kt Ke/R)).
        let m = Motor::from_params(&[5.0, 0.002, 0.01, 0.01, 1e-5, 1e-5, 1e-3]);
        let s = m.steady(0.0);
        assert!((s.omega + 1e-3 / (1e-5 + 2e-5)).abs() < 1e-9);
        let st = run(&m, 0.0, 1e-3, 5000, false);
        assert!((st.omega - s.omega).abs() < 1e-3 * s.omega.abs(), "{}", st.omega);
    }

    #[test]
    fn dc_operating_point_holds_the_speed() {
        // Spec 1.8 / Q-W4-8: the OP at stall (omega 0) is 6/5 A; a held speed
        // of 200 rad/s gives (6 - 2)/5 = 0.8 A, the DC companion's own current.
        let m = default_motor();
        assert_eq!(m.commit_dc(&State::default(), 6.0), State { i_winding: 1.2, omega: 0.0 });
        let held = State { i_winding: 0.0, omega: 200.0 };
        let st = m.commit_dc(&held, 6.0);
        let c = m.companion_dc(&held);
        assert!((st.i_winding - 0.8).abs() < 1e-12 && st.omega == 200.0);
        assert!((c.conductance * 6.0 + c.injection - 0.8).abs() < 1e-12);
    }

    #[test]
    fn ac_admittance_is_the_winding_only() {
        let m = default_motor();
        let w = 1e4;
        let (g, b) = m.winding_ac(w);
        let (re, im) = (g * m.r - b * w * m.l, g * w * m.l + b * m.r);
        assert!((re - 1.0).abs() < 1e-12 && im.abs() < 1e-12);
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Motor {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.r, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.l, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ke, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.kt, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.j, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.b, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.tl, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for State {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.i_winding, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.omega, w); }
        n
    }
}
