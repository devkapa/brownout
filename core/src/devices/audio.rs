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
        self.sample(v, step_start, step_start + h, h);
    }

    /// One committed instant of the core (W4A2 ruling 1): `v` the part's
    /// voltage as the instant at `now` left it, `prev` the instant before
    /// (`now` itself for the first). The core holds a node between its
    /// instants and lands one on every source edge and MCU pin edge, so a
    /// crossing seen here happened AT `now`: a logic drive's tone is timed at
    /// its exact edges (W4A-D1), an analog one within its accepted step.
    pub fn commit(&mut self, v: f64, prev: f64, now: f64) {
        self.sample(v, now, now, (now - prev).max(0.0));
    }

    fn sample(&mut self, v: f64, cross_t: f64, now: f64, h: f64) {
        if !self.passive {
            self.sounding = v.abs() >= ACTIVE_THRESHOLD_V;
            return;
        }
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
                    self.cross(cross_t);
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

/// One telemetry-only part on the board: its device index, the nodes of its
/// two pins, and its detector.
#[derive(Debug, Clone, PartialEq)]
pub struct Unit {
    pub device: usize,
    pub p1: usize,
    pub p2: usize,
    pub detector: Detector,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Detector {
    Buzzer(Buzzer),
    Speaker(Speaker),
}

/// The words `bo_engine_device_state` gives a buzzer: `sounding` (0 or 1),
/// `detectedHz` (classic `icState`'s two keys).
pub const BUZZER_STATE_LEN: usize = 2;
/// A speaker's: `sounding` (0 or 1), `peakToPeak` (V).
pub const SPEAKER_STATE_LEN: usize = 2;

/// The per-committed-instant observer of a board's buzzers and speakers
/// (W4A2 ruling 1). It reads the solver's committed node voltages once per
/// completed instant and loads nothing: a buzzer or speaker is only its
/// resistance to the solver. A board without such a part has no bank, and
/// pays nothing (`engine::WithTelemetry` is installed only with one).
#[derive(Debug, Clone, PartialEq)]
pub struct Bank {
    units: Vec<Unit>,
    last: f64,
}

impl Bank {
    /// The bank of `program`'s buzzers and speakers, `None` for a board with none.
    pub fn of(program: &crate::program::Program) -> Option<Bank> {
        use crate::kinds;
        let units: Vec<Unit> = program
            .devices
            .iter()
            .enumerate()
            .filter_map(|(device, d)| {
                let detector = match d.kind {
                    kinds::BUZZER => Detector::Buzzer(Buzzer::new(d.params[kinds::buzzer_param::PASSIVE] == 1.0)),
                    kinds::SPEAKER => Detector::Speaker(Speaker::new(false)),
                    _ => return None,
                };
                Some(Unit { device, p1: d.pins[0].node, p2: d.pins[1].node, detector })
            })
            .collect();
        (!units.is_empty()).then_some(Bank { units, last: f64::NAN })
    }

    /// One completed instant at `now`, `voltages` the solver's committed node
    /// voltages. Called once per instant the kernel completes (and once for
    /// its horizon clamp), never for one rolled back.
    pub fn commit(&mut self, now: f64, voltages: &[f64]) {
        let prev = if self.last.is_nan() { now } else { self.last };
        let at = |n: usize| voltages.get(n).copied().unwrap_or(0.0);
        for u in &mut self.units {
            let v = at(u.p1) - at(u.p2);
            match &mut u.detector {
                Detector::Buzzer(b) => b.commit(v, prev, now),
                Detector::Speaker(s) => s.step(v, now),
            }
        }
        self.last = now;
    }

    /// The bank's carry records (`carry::FAMILY_AUDIO`), one per part:
    /// `[kind, last, detector words]`. Without a committed instant there is
    /// nothing to carry.
    pub fn carry_take(&self, out: &mut Vec<f64>) {
        use crate::kinds;
        if self.last.is_nan() {
            return;
        }
        for u in &self.units {
            let mut v = vec![0.0, self.last];
            match &u.detector {
                Detector::Buzzer(b) => {
                    v[0] = kinds::BUZZER as f64;
                    v.extend_from_slice(&[f64::from(b.last_sign), b.last_cross_t, b.prev_cross_t, b.env_hi, b.env_lo, b.detected_hz]);
                }
                Detector::Speaker(s) => {
                    v[0] = kinds::SPEAKER as f64;
                    v.extend_from_slice(&[s.v_peak, s.v_trough, s.window_start, s.peak_to_peak]);
                }
            }
            crate::carry::push(out, u.device, crate::carry::FAMILY_AUDIO, &v);
        }
    }

    /// Seeds the detectors from a load's carry block (validated by
    /// `carry::validate`): each record of its own kind restores the words a
    /// take wrote; the bank's time is the records' (one take, one time).
    pub fn seed(&mut self, block: &[f64]) {
        use crate::kinds;
        let Ok(records) = crate::carry::records(block) else { return };
        for r in records.iter().filter(|r| r.family == crate::carry::FAMILY_AUDIO && r.version == crate::carry::VERSION) {
            let Some(u) = self.units.iter_mut().find(|u| u.device == r.device) else { continue };
            let v = r.values;
            match &mut u.detector {
                Detector::Buzzer(b) if v[0] == kinds::BUZZER as f64 && v.len() >= 8 => {
                    b.last_sign = v[2] as i8;
                    (b.last_cross_t, b.prev_cross_t, b.env_hi, b.env_lo, b.detected_hz) = (v[3], v[4], v[5], v[6], v[7]);
                    b.sounding = b.passive && b.detected_hz > 0.0;
                }
                Detector::Speaker(s) if v[0] == kinds::SPEAKER as f64 && v.len() >= 6 => {
                    (s.v_peak, s.v_trough, s.window_start, s.peak_to_peak) = (v[2], v[3], v[4], v[5]);
                }
                _ => continue,
            }
            self.last = v[1];
        }
    }

    /// `device`'s state words, `false` when it is not in this bank.
    pub fn state(&self, device: usize, out: &mut Vec<f64>) -> bool {
        let Some(u) = self.units.iter().find(|u| u.device == device) else { return false };
        match &u.detector {
            Detector::Buzzer(b) => out.extend_from_slice(&[f64::from(u8::from(b.sounding())), b.tone_hz()]),
            Detector::Speaker(s) => out.extend_from_slice(&[f64::from(u8::from(s.sounding())), s.peak_to_peak()]),
        }
        true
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

/// W4A2: the bank on a loaded engine (the per-committed-instant hook).
#[cfg(test)]
mod engine_tests {
    use crate::engine::Engine;
    use crate::kinds;
    use crate::program::{Device, Options, PinRecord, Program};

    fn pin(node: usize) -> PinRecord {
        PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
    }
    fn program(node_count: usize, slots: usize, devices: Vec<Device>) -> Program {
        Program { carry: Vec::new(), node_count, options: Options::default(), digital_slot_count: slots, channel_slot_count: 0, devices }
    }
    fn source(ci: usize, pos: usize, neg: usize, v: f64) -> Device {
        Device { kind: kinds::VOLTAGE_SOURCE, component_index: ci, pins: vec![pin(pos), pin(neg)], params: vec![v], blob: vec![] }
    }
    fn clock(ci: usize, pos: usize, hz: f64, duty: f64) -> Device {
        Device { kind: kinds::CLOCK_GEN, component_index: ci, pins: vec![pin(pos), pin(0)], params: vec![hz, duty, 5.0, 0.0, 0.0], blob: vec![0.0] }
    }
    fn buzzer(ci: usize, a: usize, b: usize, passive: bool) -> Device {
        Device { kind: kinds::BUZZER, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![32.0, f64::from(u8::from(passive))], blob: vec![] }
    }
    fn speaker(ci: usize, a: usize, b: usize) -> Device {
        Device { kind: kinds::SPEAKER, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![8.0], blob: vec![] }
    }

    #[test]
    fn an_active_buzzer_is_a_32_ohm_load_that_sounds_from_one_and_a_half_volts() {
        for (v, sounding) in [(5.0, 1.0), (0.5, 0.0), (-1.5, 1.0)] {
            let mut e = Engine::load(&program(2, 0, vec![source(0, 1, 0, v), buzzer(1, 1, 0, false)])).unwrap();
            assert!((e.currents()[1] - v / 32.0).abs() < 1e-12, "I = V/R, got {}", e.currents()[1]);
            e.advance(1e-3).unwrap();
            assert_eq!(e.device_state(1).unwrap(), &[sounding, 0.0], "at {v} V");
        }
    }

    #[test]
    fn a_passive_buzzer_reads_a_clock_tone_at_its_exact_edges_whatever_the_host_step() {
        // W4A-D1: a logic drive's edges are instants of the core, so the
        // period is exact (classic's 10 us step held it to 0.44 %).
        for steps in [1usize, 7, 2000] {
            let mut e = Engine::load(&program(2, 1, vec![clock(0, 1, 440.0, 0.25), buzzer(1, 1, 0, true), speaker(2, 1, 0)])).unwrap();
            assert_eq!(e.device_state(1).unwrap(), &[0.0, 0.0], "silent at load");
            for k in 1..=steps {
                e.advance(20e-3 * k as f64 / steps as f64).unwrap();
            }
            let st = e.device_state(1).unwrap().to_vec();
            assert_eq!(st[0], 1.0, "{steps} host steps");
            assert!((st[1] - 440.0).abs() < 1e-6, "{steps} host steps: {}", st[1]);
            let spk = e.device_state(2).unwrap().to_vec();
            assert_eq!(spk, vec![1.0, 5.0], "{steps} host steps: the speaker's 5 ms window");
        }
    }

    #[test]
    fn a_reload_carries_the_detectors_by_their_records() {
        let mut e = Engine::load(&program(2, 1, vec![clock(0, 1, 440.0, 0.5), buzzer(1, 1, 0, true), speaker(2, 1, 0)])).unwrap();
        e.advance(20e-3).unwrap();
        let carry = e.carry_take().unwrap().to_vec();
        let before = (e.device_state(1).unwrap().to_vec(), e.device_state(2).unwrap().to_vec());
        // The drive replaced by a flat 0 V source: a new topology, the
        // detectors' state carried (classic's `icState` by id).
        let mut p = program(2, 0, vec![source(0, 1, 0, 0.0), buzzer(1, 1, 0, true), speaker(2, 1, 0)]);
        p.carry = carry;
        p.options.start_time = 20e-3;
        let mut e = Engine::load(&p).unwrap();
        assert_eq!((e.device_state(1).unwrap().to_vec(), e.device_state(2).unwrap().to_vec()), before, "carried as it was");
        e.advance(20e-3 + 5e-3).unwrap();
        assert_eq!(e.device_state(1).unwrap(), &[0.0, 0.0], "two periods without an edge: silent");
        e.advance(20e-3 + 11e-3).unwrap();
        assert_eq!(e.device_state(2).unwrap(), &[0.0, 0.0], "a flat window");
        // Without the carry the reload starts cold.
        p.carry.clear();
        let mut e = Engine::load(&p).unwrap();
        assert_eq!(e.device_state(1).unwrap(), &[0.0, 0.0]);
    }

    #[test]
    fn a_board_without_an_audio_part_has_no_bank() {
        let r = Device { kind: kinds::RESISTOR, component_index: 1, pins: vec![pin(1), pin(0)], params: vec![32.0], blob: vec![] };
        assert!(super::Bank::of(&program(2, 0, vec![source(0, 1, 0, 5.0), r])).is_none(), "no WithTelemetry, nothing paid");
        assert!(super::Bank::of(&program(2, 0, vec![source(0, 1, 0, 5.0), buzzer(1, 1, 0, false)])).is_some());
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

impl crate::snapshot::HeapBytes for Unit {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.device, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.p1, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.p2, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.detector, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Detector {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            Detector::Buzzer(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
            Detector::Speaker(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
        }
    }
}

impl crate::snapshot::HeapBytes for Bank {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.units, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.last, w); }
        n
    }
}
