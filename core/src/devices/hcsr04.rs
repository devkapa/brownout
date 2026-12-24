//! W4-A: the HC-SR04 ultrasonic ranger (w4-classic-semantics.md section 8;
//! classic `hcsr04Model`, `electromech-audio.ts:821-990`).
//!
//! A one-shot event scheduler: a TRIG rise arms it, the next TRIG fall
//! schedules ECHO high at `fall + 250 us` for `58 us/cm * distance`, and ECHO
//! returns low at the end of the width. This file holds the phase machine and
//! the stamp constants, with every time an exact `f64`: the machine is fed TRIG
//! edges (the net's own threshold crossings, or an MCU driver's cycle-exact
//! pin events) and asked when its next instant is
//! ([`Hcsr04::next_instant`]), so the host step cap classic needed
//! (`HCSR04_MAX_STEP_H = 100 us`, spec 8.5) has no counterpart: an instant is
//! an event the kernel lands on.
//!
//! The micro:bit echo bridge (spec 14.9) stays a host event and is not here.

/// TRIG's pull-down to GND, ohms (`TRIG_R`), stamped always.
pub const TRIG_R: f64 = 1e6;
/// ECHO's push-pull stage, ohms (`GATE_R_OUT`), stamped only while powered.
pub const ECHO_R: f64 = 50.0;
/// The module is powered at `VCC - GND >= 3.0` V.
pub const VCC_MIN_V: f64 = 3.0;
/// The constant quiescent draw while powered, amps (`stampCurrentSource`).
pub const QUIESCENT_A: f64 = 0.002;
/// TRIG reads high at `V(trig) - V(gnd) >= 2.0` V on the net path.
pub const TRIG_THRESHOLD_V: f64 = 2.0;
/// TRIG fall to ECHO rise, seconds.
pub const ECHO_DELAY_S: f64 = 250e-6;
/// ECHO width per centimetre, seconds.
pub const ECHO_S_PER_CM: f64 = 58.0e-6;
/// The out-of-range timeout width, seconds (`noEcho`).
pub const NO_ECHO_WIDTH_S: f64 = 38e-3;

/// `distanceCm` as the schedule reads it: `max(2, min(400, .))`, 50 for an
/// absent value (spec 8.1).
pub fn distance_cm(raw: f64) -> f64 {
    if raw.is_nan() { 50.0 } else { raw.clamp(2.0, 400.0) }
}

/// The ECHO pulse width for a distance and the `noEcho` flag, seconds.
pub fn echo_width_s(raw_distance_cm: f64, no_echo: bool) -> f64 {
    if no_echo { NO_ECHO_WIDTH_S } else { ECHO_S_PER_CM * distance_cm(raw_distance_cm) }
}

/// Whether the module stamps its ECHO stage and quiescent draw: the committed
/// supply is at least 3 V and neither supply pin is an open pin (`EA:843`).
pub fn physically_powered(vcc_v: f64, open_vcc: bool, open_gnd: bool) -> bool {
    vcc_v >= VCC_MIN_V && !open_vcc && !open_gnd
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    Idle,
    Armed,
    Pending,
    Active,
}

/// One TRIG edge: the level it goes to and its time, seconds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Edge {
    pub high: bool,
    pub t: f64,
}

/// The committed record (`Hcsr04EngineState`, minus the micro:bit event).
#[derive(Debug, Clone, PartialEq)]
pub struct Hcsr04 {
    trig_high: bool,
    phase: Phase,
    echo_rise_at: f64,
    echo_fall_at: f64,
    echo_out: bool,
    vcc_v: f64,
}

impl Default for Hcsr04 {
    fn default() -> Self {
        Self::new()
    }
}

impl Hcsr04 {
    pub fn new() -> Self {
        Hcsr04 { trig_high: false, phase: Phase::Idle, echo_rise_at: f64::NAN, echo_fall_at: f64::NAN, echo_out: false, vcc_v: 0.0 }
    }

    pub fn phase(&self) -> Phase {
        self.phase
    }

    pub fn echo_high(&self) -> bool {
        self.echo_out
    }

    pub fn trig_high(&self) -> bool {
        self.trig_high
    }

    /// The committed supply the next stamp and the current read.
    pub fn vcc_v(&self) -> f64 {
        self.vcc_v
    }

    /// The ECHO rise time while one is scheduled, seconds.
    pub fn echo_rise_at(&self) -> Option<f64> {
        (!self.echo_rise_at.is_nan()).then_some(self.echo_rise_at)
    }

    /// The ECHO fall time while one is scheduled, seconds.
    pub fn echo_fall_at(&self) -> Option<f64> {
        (!self.echo_fall_at.is_nan()).then_some(self.echo_fall_at)
    }

    /// `updateCurrent`: 2 mA while the committed supply is 3 V or more
    /// (it does not test the open pins the stamp tests: Q-W4-23, reproduced).
    pub fn current(&self) -> f64 {
        if self.vcc_v >= VCC_MIN_V { QUIESCENT_A } else { 0.0 }
    }

    /// The next instant the machine changes ECHO by itself, strictly after
    /// `now`: the kernel lands a step there (an event replaces classic's step
    /// cap and `nextScheduledEventTime`).
    pub fn next_instant(&self, now: f64) -> Option<f64> {
        [self.echo_rise_at, self.echo_fall_at].into_iter().filter(|t| *t > now).fold(None, |m, t| Some(m.map_or(t, |m: f64| m.min(t))))
    }

    /// The commit of one accepted step or one instant (`EA:863-961`):
    /// `vcc_v` is `V(vcc) - V(gnd)`, `edges` the TRIG edges seen since the
    /// last commit in order, `distance_raw` and `no_echo` the live params and
    /// `now` the end of the interval. Retriggers while pending or active are
    /// ignored but tracked, as classic's.
    pub fn commit(&mut self, vcc_v: f64, edges: &[Edge], distance_raw: f64, no_echo: bool, now: f64) {
        if vcc_v < VCC_MIN_V {
            self.trig_high = false;
            self.phase = Phase::Idle;
            self.echo_rise_at = f64::NAN;
            self.echo_fall_at = f64::NAN;
            self.echo_out = false;
            self.vcc_v = vcc_v;
            return;
        }
        for e in edges {
            if self.phase == Phase::Idle && !self.trig_high && e.high {
                self.phase = Phase::Armed;
            } else if self.phase == Phase::Armed && self.trig_high && !e.high {
                self.echo_rise_at = e.t + ECHO_DELAY_S;
                self.echo_fall_at = self.echo_rise_at + echo_width_s(distance_raw, no_echo);
                self.phase = Phase::Pending;
            }
            self.trig_high = e.high;
        }
        if self.phase == Phase::Pending && now >= self.echo_rise_at {
            self.phase = Phase::Active;
            self.echo_out = true;
            self.echo_rise_at = f64::NAN;
        }
        if self.phase == Phase::Active && now >= self.echo_fall_at {
            self.phase = Phase::Idle;
            self.echo_out = false;
            self.echo_fall_at = f64::NAN;
            self.trig_high = false;
        }
        self.vcc_v = vcc_v;
    }

    /// The net path's edge from a level read: one edge at `t` when the
    /// threshold read of `v_trig` (relative to GND) differs from the held
    /// level (`EA:898-903`).
    pub fn net_edge(&self, v_trig: f64, t: f64) -> Option<Edge> {
        let high = v_trig >= TRIG_THRESHOLD_V;
        (high != self.trig_high).then_some(Edge { high, t })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const T_FALL: f64 = 1.0e-3;

    fn trigger(m: &mut Hcsr04, cm: f64, no_echo: bool) {
        m.commit(5.0, &[Edge { high: true, t: T_FALL - 10e-6 }], cm, no_echo, T_FALL - 10e-6);
        assert_eq!(m.phase(), Phase::Armed);
        m.commit(5.0, &[Edge { high: false, t: T_FALL }], cm, no_echo, T_FALL);
    }

    #[test]
    fn the_constants_and_clamps() {
        assert_eq!(distance_cm(f64::NAN), 50.0);
        assert_eq!(distance_cm(0.5), 2.0);
        assert_eq!(distance_cm(900.0), 400.0);
        assert!((echo_width_s(50.0, false) - 2.9e-3).abs() < 1e-15);
        assert!((echo_width_s(400.0, false) - 23.2e-3).abs() < 1e-15);
        assert!((echo_width_s(2.0, false) - 116e-6).abs() < 1e-15);
        assert_eq!(echo_width_s(50.0, true), 38e-3);
    }

    #[test]
    fn a_trig_fall_schedules_echo_at_exactly_fall_plus_250_us_for_58_us_per_cm() {
        let mut m = Hcsr04::new();
        trigger(&mut m, 50.0, false);
        assert_eq!(m.phase(), Phase::Pending);
        assert_eq!(m.echo_rise_at(), Some(T_FALL + 250e-6));
        assert_eq!(m.echo_fall_at(), Some(T_FALL + 250e-6 + 2.9e-3));
        assert_eq!(m.next_instant(T_FALL), Some(T_FALL + 250e-6));
        // ECHO rises on the commit that reaches the instant, not before.
        m.commit(5.0, &[], 50.0, false, T_FALL + 250e-6 - 1e-9);
        assert!(!m.echo_high());
        m.commit(5.0, &[], 50.0, false, T_FALL + 250e-6);
        assert!(m.echo_high());
        assert_eq!(m.phase(), Phase::Active);
        assert_eq!(m.next_instant(T_FALL + 250e-6), Some(T_FALL + 250e-6 + 2.9e-3));
        m.commit(5.0, &[], 50.0, false, T_FALL + 250e-6 + 2.9e-3);
        assert!(!m.echo_high());
        assert_eq!(m.phase(), Phase::Idle);
        assert_eq!(m.next_instant(0.0), None);
    }

    #[test]
    fn no_echo_gives_the_38_ms_timeout() {
        let mut m = Hcsr04::new();
        trigger(&mut m, 50.0, true);
        assert_eq!(m.echo_fall_at(), Some(T_FALL + 250e-6 + 38e-3));
    }

    #[test]
    fn a_retrigger_while_pending_is_ignored_but_tracked() {
        let mut m = Hcsr04::new();
        trigger(&mut m, 50.0, false);
        let rise = m.echo_rise_at();
        let fall = m.echo_fall_at();
        m.commit(5.0, &[Edge { high: true, t: T_FALL + 50e-6 }, Edge { high: false, t: T_FALL + 60e-6 }], 50.0, false, T_FALL + 60e-6);
        assert_eq!(m.echo_rise_at(), rise);
        assert_eq!(m.echo_fall_at(), fall);
        assert_eq!(m.phase(), Phase::Pending);
        assert!(!m.trig_high());
    }

    #[test]
    fn below_three_volts_the_part_is_inert_and_resets() {
        let mut m = Hcsr04::new();
        m.commit(2.9, &[Edge { high: true, t: 0.0 }, Edge { high: false, t: 1e-5 }], 50.0, false, 1e-5);
        assert_eq!(m.phase(), Phase::Idle);
        assert_eq!(m.current(), 0.0);
        trigger(&mut m, 50.0, false);
        m.commit(2.0, &[], 50.0, false, T_FALL + 1e-5);
        assert_eq!(m.phase(), Phase::Idle);
        assert!(!m.echo_high());
        assert_eq!(m.echo_rise_at(), None);
    }

    #[test]
    fn two_milliamps_only_while_powered_and_the_open_pin_rule_is_the_stamps_alone() {
        let mut m = Hcsr04::new();
        m.commit(5.0, &[], 50.0, false, 0.0);
        assert_eq!(m.current(), 0.002);
        assert!(physically_powered(5.0, false, false));
        assert!(!physically_powered(5.0, false, true), "Q-W4-23: the stamp refuses an open gnd");
        assert_eq!(m.current(), 0.002, "while the reported current does not");
    }

    #[test]
    fn an_in_flight_echo_keeps_its_width_when_the_distance_is_edited() {
        let mut m = Hcsr04::new();
        trigger(&mut m, 50.0, false);
        let fall = m.echo_fall_at();
        m.commit(5.0, &[], 300.0, false, T_FALL + 100e-6);
        assert_eq!(m.echo_fall_at(), fall);
    }

    #[test]
    fn the_net_edge_reads_two_volts_against_the_held_level() {
        let m = Hcsr04::new();
        assert_eq!(m.net_edge(1.99, 0.0), None);
        assert_eq!(m.net_edge(2.0, 3.0), Some(Edge { high: true, t: 3.0 }));
    }

    #[test]
    fn a_step_that_spans_both_instants_fires_both() {
        let mut m = Hcsr04::new();
        trigger(&mut m, 2.0, false);
        m.commit(5.0, &[], 2.0, false, T_FALL + 1e-3);
        assert_eq!(m.phase(), Phase::Idle);
        assert!(!m.echo_high());
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Phase {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            Phase::Idle => 0,
            Phase::Armed => 0,
            Phase::Pending => 0,
            Phase::Active => 0,
        }
    }
}

impl crate::snapshot::HeapBytes for Edge {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.high, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.t, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Hcsr04 {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.trig_high, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.phase, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.echo_rise_at, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.echo_fall_at, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.echo_out, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.vcc_v, w); }
        n
    }
}
