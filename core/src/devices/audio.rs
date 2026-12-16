//! W4-A: the buzzer and the speaker (w4-classic-semantics.md sections 6 and
//! 7; classic `buzzerModel`/`speakerModel`, `electromech-audio.ts:1146-1402`).
//!
//! Both are a fixed resistor (a linear stamp) plus a post-solve detector that
//! only reads the part's own voltage `v = V(p1) - V(p2)`. This file holds the
//! two detectors as pure state machines, driven once per accepted step with
//! the step's end voltage (the sampled path, classic's) or, for a logic drive
//! whose edges the kernel locates, once per EXACT edge ([`Buzzer::edge`],
//! Q-W4-18: the event-exact path that replaces the 100 us replay).
//!
//! Nothing here reads a Newton iterate, and no stamp reads a detector.

/// Default and floor of the buzzer's resistance (`max(1, .)`, spec 6.1).
pub const BUZZER_R_DEFAULT: f64 = 32.0;
/// Default of the speaker's resistance (spec 7.1).
pub const SPEAKER_R_DEFAULT: f64 = 8.0;
/// The active buzzer sounds at `|v| >= 1.5` V (a literal in classic, `EA:1274`).
pub const ACTIVE_THRESHOLD_V: f64 = 1.5;
/// Envelope relaxation of the passive detector (`PASSIVE_ENV_TAU`).
pub const PASSIVE_ENV_TAU: f64 = 0.1;
/// Schmitt band as a share of the envelope's swing (`PASSIVE_HYSTERESIS`).
pub const PASSIVE_HYSTERESIS: f64 = 0.1;
/// Least envelope swing a drive must have to be read as a tone, volts.
pub const PASSIVE_MIN_SWING: f64 = 0.05;
pub const AUDIBLE_MIN_HZ: f64 = 20.0;
pub const AUDIBLE_MAX_HZ: f64 = 20000.0;
/// The speaker's committed window, seconds (`SPK_WINDOW`).
pub const SPEAKER_WINDOW_S: f64 = 0.005;
/// The speaker's peak-to-peak threshold, volts (`SPK_THRESHOLD`).
pub const SPEAKER_THRESHOLD_V: f64 = 0.05;

/// A buzzer's resistance as the stamp reads it: `max(1, resistance)`, NaN
/// or absent taking the default (spec 6.1; `Number(params.resistance ?? 32)`).
pub fn buzzer_resistance(raw: f64) -> f64 {
    if raw.is_nan() { BUZZER_R_DEFAULT } else { raw.max(1.0) }
}

/// A speaker's resistance, same rule with default 8 (spec 7.1).
pub fn speaker_resistance(raw: f64) -> f64 {
    if raw.is_nan() { SPEAKER_R_DEFAULT } else { raw.max(1.0) }
}

/// `1` above the band, `-1` below it, `0` inside (`bandSide`, `EA:1157`).
fn band_side(v: f64, mid: f64, band: f64) -> i8 {
    if v > mid + band {
        1
    } else if v < mid - band {
        -1
    } else {
        0
    }
}

/// The buzzer's detector (spec 6.2). `passive` selects the tone detector;
/// anything else is the active threshold.
#[derive(Debug, Clone, PartialEq)]
pub struct Buzzer {
    pub passive: bool,
    last_sign: i8,
    last_cross_t: f64,
    prev_cross_t: f64,
    env_hi: f64,
    env_lo: f64,
    detected_hz: f64,
    sounding: bool,
}

impl Buzzer {
    pub fn new(passive: bool) -> Self {
        Buzzer { passive, last_sign: 0, last_cross_t: f64::NAN, prev_cross_t: f64::NAN, env_hi: f64::NAN, env_lo: f64::NAN, detected_hz: 0.0, sounding: false }
    }

    pub fn sounding(&self) -> bool {
        self.sounding
    }

    /// The passive detector's tone, Hz (0 for none, and always 0 active).
    pub fn tone_hz(&self) -> f64 {
        self.detected_hz
    }

    /// One accepted step (`EA:1205-1285`): `v` the step's end voltage,
    /// `step_start` its start time, `h` its length. The crossing of a step is
    /// timed at its START (classic's rule, kept for the sampled path).
    pub fn step(&mut self, v: f64, step_start: f64, h: f64) {
        if !self.passive {
            self.sounding = v.abs() >= ACTIVE_THRESHOLD_V;
            return;
        }
        let now = step_start + h;
        let prev = (self.env_hi.is_finite() && self.env_lo.is_finite()).then_some((self.env_hi, self.env_lo));
        let (hi, lo) = match prev {
            Some((ph, pl)) => {
                let keep = (-h / PASSIVE_ENV_TAU).exp();
                ((v + (ph - v) * keep).max(v), (v + (pl - v) * keep).min(v))
            }
            None => (v, v),
        };
        self.env_hi = hi;
        self.env_lo = lo;
        let swing = hi - lo;
        if swing >= PASSIVE_MIN_SWING {
            let mid = (hi + lo) / 2.0;
            let band = PASSIVE_HYSTERESIS * swing;
            if let Some((ph, pl)) = prev {
                if ph - pl < PASSIVE_MIN_SWING {
                    let from = band_side((ph + pl) / 2.0, mid, band);
                    if from != 0 {
                        self.last_sign = from;
                    }
                }
            }
            let cur = band_side(v, mid, band);
            if cur != 0 {
                if self.last_sign == -cur {
                    self.cross(step_start);
                }
                self.last_sign = cur;
            }
        }
        self.expire(now);
    }

    /// One crossing at an exact time `t` (Q-W4-18's event-exact path): a
    /// logic drive's edge, seen at its true instant, with the same period
    /// rule as a sampled crossing. The envelope is not involved: a located
    /// edge is already a full swing.
    pub fn edge(&mut self, t: f64) {
        if self.passive {
            self.cross(t);
        }
    }

    /// Time has reached `now` with no edge: a tone not refreshed within two
    /// periods stops (`EA:1265`). The event-exact path calls this at the end
    /// of every interval it covers.
    pub fn idle_until(&mut self, now: f64) {
        if self.passive {
            self.expire(now);
        }
    }

    fn cross(&mut self, t: f64) {
        if self.last_cross_t.is_finite() {
            let period = if self.prev_cross_t.is_finite() { t - self.prev_cross_t } else { 2.0 * (t - self.last_cross_t) };
            let hz = if period > 0.0 { 1.0 / period } else { 0.0 };
            self.detected_hz = if (AUDIBLE_MIN_HZ..=AUDIBLE_MAX_HZ).contains(&hz) { hz } else { 0.0 };
        }
        self.prev_cross_t = self.last_cross_t;
        self.last_cross_t = t;
        self.sounding = self.detected_hz > 0.0;
    }

    fn expire(&mut self, now: f64) {
        if self.detected_hz > 0.0 && now - self.last_cross_t > 2.0 / self.detected_hz {
            self.detected_hz = 0.0;
        }
        self.sounding = self.detected_hz > 0.0;
    }
}

/// The speaker's detector (spec 7.2): the peak to peak of `v` over a 5 ms
/// window, committed when the window closes, and `sounding` while the
/// committed value is at least 50 mV.
///
/// `classic` keeps classic's window exactly: the sample that closes a window
/// starts the next one and is NOT part of the committed one, so a host step of
/// 5 ms or more (every sample closes a window) commits 0 for any signal
/// (Q-W4-21). The default (`classic == false`) is step-independent: the
/// closing sample belongs to the window it closes, so a window always holds at
/// least one sample and the committed value is the true swing of the samples it
/// covers; for a step shorter than the window it differs from classic only by
/// that one sample (divergence row W4A-D2).
#[derive(Debug, Clone, PartialEq)]
pub struct Speaker {
    pub classic: bool,
    v_peak: f64,
    v_trough: f64,
    window_start: f64,
    peak_to_peak: f64,
}

impl Speaker {
    pub fn new(classic: bool) -> Self {
        Speaker { classic, v_peak: f64::NAN, v_trough: f64::NAN, window_start: f64::NAN, peak_to_peak: 0.0 }
    }

    pub fn sounding(&self) -> bool {
        self.peak_to_peak >= SPEAKER_THRESHOLD_V
    }

    /// The committed peak to peak, volts.
    pub fn peak_to_peak(&self) -> f64 {
        self.peak_to_peak
    }

    /// One accepted step: `v` its end voltage, `now` its end time.
    pub fn step(&mut self, v: f64, now: f64) {
        if self.window_start.is_nan() {
            self.window_start = now;
            self.v_peak = v;
            self.v_trough = v;
        } else if now - self.window_start >= SPEAKER_WINDOW_S {
            if !self.classic {
                self.v_peak = self.v_peak.max(v);
                self.v_trough = self.v_trough.min(v);
            }
            self.peak_to_peak = if self.v_peak.is_nan() || self.v_trough.is_nan() { 0.0 } else { self.v_peak - self.v_trough };
            self.window_start = now;
            self.v_peak = v;
            self.v_trough = v;
        } else {
            self.v_peak = if self.v_peak.is_nan() { v } else { self.v_peak.max(v) };
            self.v_trough = if self.v_trough.is_nan() { v } else { self.v_trough.min(v) };
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A square wave of `hz` between 0 and 5 V sampled every `h`, the first
    /// `n` steps; returns the detector.
    fn drive(passive: bool, hz: f64, h: f64, n: usize) -> Buzzer {
        let mut b = Buzzer::new(passive);
        for k in 0..n {
            let t0 = k as f64 * h;
            let t1 = t0 + h;
            let phase = (t1 * hz).fract();
            let v = if phase < 0.5 { 5.0 } else { 0.0 };
            b.step(v, t0, h);
        }
        b
    }

    #[test]
    fn the_resistance_rule_is_max_one_with_the_literal_default() {
        assert_eq!(buzzer_resistance(f64::NAN), 32.0);
        assert_eq!(buzzer_resistance(0.2), 1.0);
        assert_eq!(buzzer_resistance(100.0), 100.0);
        assert_eq!(speaker_resistance(f64::NAN), 8.0);
        assert_eq!(speaker_resistance(-3.0), 1.0);
    }

    #[test]
    fn the_active_buzzer_sounds_at_one_and_a_half_volts_either_polarity() {
        let mut b = Buzzer::new(false);
        b.step(5.0, 0.0, 1e-4);
        assert!(b.sounding());
        b.step(-1.5, 1e-4, 1e-4);
        assert!(b.sounding(), "Q-W4-20: polarity ignored");
        b.step(0.5, 2e-4, 1e-4);
        assert!(!b.sounding());
        assert_eq!(b.tone_hz(), 0.0);
    }

    #[test]
    fn the_passive_buzzer_reads_a_1_khz_square_after_a_few_periods() {
        let b = drive(true, 1000.0, 1e-5, 3000);
        assert!(b.sounding());
        assert!((b.tone_hz() - 1000.0).abs() < 20.0, "got {}", b.tone_hz());
    }

    #[test]
    fn a_passive_buzzer_stops_within_two_periods_of_the_drive_stopping() {
        let mut b = drive(true, 1000.0, 1e-5, 3000);
        let t = 3000.0 * 1e-5;
        for k in 0..400 {
            b.step(0.0, t + k as f64 * 1e-5, 1e-5);
        }
        assert!(!b.sounding(), "4 ms of silence is four periods");
    }

    #[test]
    fn one_press_of_a_button_is_not_a_tone() {
        let mut b = Buzzer::new(true);
        for k in 0..100 {
            b.step(0.0, k as f64 * 1e-3, 1e-3);
        }
        for k in 100..300 {
            b.step(5.0, k as f64 * 1e-3, 1e-3);
        }
        for k in 300..400 {
            b.step(0.0, k as f64 * 1e-3, 1e-3);
        }
        assert_eq!(b.tone_hz(), 0.0, "one rise and one fall are two crossings: the second period is out of band");
    }

    #[test]
    fn a_440_hz_drive_aliases_at_a_100_us_step_and_exact_edges_do_not() {
        // The sampled path (classic): every crossing is timed at a step
        // start, so the period quantises to 100 us. 5 kHz is two steps per
        // period, the Nyquist edge; 6 kHz reads wrong or not at all.
        let sampled = drive(true, 6000.0, 1e-4, 4000);
        let err = (sampled.tone_hz() - 6000.0).abs();
        assert!(err > 100.0 || !sampled.sounding(), "sampled 6 kHz at 100 us must not read right: {}", sampled.tone_hz());
        // Event-exact edges: a crossing every half period, at its true time.
        let mut b = Buzzer::new(true);
        let half = 1.0 / 12000.0;
        for k in 0..200 {
            b.edge(k as f64 * half);
        }
        assert!((b.tone_hz() - 6000.0).abs() < 1e-6, "got {}", b.tone_hz());
        assert!(b.sounding());
        b.idle_until(200.0 * half + 3.0 / 6000.0);
        assert!(!b.sounding(), "silent after three periods");
    }

    fn run_speaker(classic: bool, h: f64, steps: usize) -> Speaker {
        let mut s = Speaker::new(classic);
        for k in 1..=steps {
            let now = k as f64 * h;
            let v = 0.5 * (2.0 * std::f64::consts::PI * 1000.0 * now).sin();
            s.step(v, now);
        }
        s
    }

    #[test]
    fn the_speaker_hears_a_signal_at_a_short_step_in_both_variants() {
        for classic in [true, false] {
            let s = run_speaker(classic, 1e-4, 200);
            assert!(s.sounding(), "classic={classic}: p2p {}", s.peak_to_peak());
            assert!(s.peak_to_peak() > 0.9, "a 1 V peak-to-peak sine");
        }
    }

    #[test]
    fn q_w4_21_classic_is_deaf_at_five_ms_and_the_default_is_not() {
        let classic = run_speaker(true, 5e-3, 40);
        assert!(!classic.sounding(), "classic: every sample closes a window, p2p 0");
        let fixed = run_speaker(false, 5e-3, 40);
        // The 5 ms samples of a 1 kHz sine all land on the same phase, so the
        // samples carry no swing; use an alternating drive instead.
        let mut s = Speaker::new(false);
        let mut c = Speaker::new(true);
        for k in 1..=40 {
            let v = if k % 2 == 0 { 0.5 } else { -0.5 };
            s.step(v, k as f64 * 5e-3);
            c.step(v, k as f64 * 5e-3);
        }
        assert!(s.sounding() && (s.peak_to_peak() - 1.0).abs() < 1e-12);
        assert!(!c.sounding());
        let _ = fixed;
    }

    #[test]
    fn the_speaker_goes_silent_one_window_after_the_signal_stops() {
        let mut s = run_speaker(false, 1e-4, 200);
        assert!(s.sounding());
        for k in 201..=320 {
            s.step(0.0, k as f64 * 1e-4);
        }
        assert!(!s.sounding());
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Buzzer {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.passive, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.last_sign, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.last_cross_t, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.prev_cross_t, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.env_hi, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.env_lo, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.detected_hz, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.sounding, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Speaker {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.classic, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.v_peak, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.v_trough, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.window_start, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.peak_to_peak, w); }
        n
    }
}
