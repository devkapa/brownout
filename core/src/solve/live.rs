//! The live boundary (core/README.md, "Kernel semantics: rails and sources
//! (W1f)", Rails point 7 and Sources points 2-5): fixed-node voltages that
//! change after load. A waveform source (codes 22-25) is an ideal source in
//! the fixed-node propagation whose value steps at its edges, or follows a
//! resolved ramp; every node it fixes, and every node fixed by a source
//! stacked on one of those, moves with it.
//!
//! The values are re-derived from the propagation forest in its resolution
//! order with the same arithmetic as `partition::derive_fixed_nodes`
//! (`vp - v` below a source's + terminal, `vn + v` above its − terminal), so
//! a node whose sources have not moved reads exactly the bits it was loaded
//! with.

use std::rc::Rc;

use crate::devices::sources::{Clock, Pulse, PulseEventKind, RampSeg};
use crate::partition::ResolvedSource;
use crate::waveform;

/// A `Source` event whose version carries this bit is a reader's threshold
/// crossing on a resolved ramp (Sources point 3), its low bits the ramp's
/// generation; any other is the source's next edge.
pub(crate) const WATCH_BIT: u64 = 1 << 63;

/// One waveform source's runtime state.
#[derive(Debug, Clone)]
pub(crate) struct WaveSource {
    pub device: usize,
    pub schedule: Schedule,
    /// The digital slot it publishes; `None` for a `signal_gen`, which has
    /// none (spec 8.12.3).
    pub slot: Option<usize>,
    /// Its present value (the start of the running ramp while one runs).
    pub value: f64,
    /// The level index for the static cache key: 1 at `vHigh` (clock) or `v2`
    /// (pulse), 0 otherwise (README, Rails point 7, "Static cache"); a
    /// `signal_gen`'s is its level's bits, so a noise bucket keys apart from
    /// every other and a square's two levels key as a clock's do.
    pub level_index: u64,
    /// Whether it is a Norton `signal_gen`'s drive (W1h H3b): its level is a
    /// stamp parameter of the partition holding its pins, not a fixed node.
    pub drive: bool,
    /// The digital slot value.
    pub slot_value: f64,
    /// The resolved ramp running now, if any.
    pub ramp: Option<RampSeg>,
    /// The running ramp an edge last replaced (N13 item 2): at an instant
    /// landing exactly on its end the end edge has cleared `ramp`, yet the
    /// step ending there moved along it ([`RampEval::node_rate_ending`]).
    pub ended: Option<RampSeg>,
    /// The instant `ended` was replaced, its window's end (`start < t <=
    /// ended_at`, N14 item 3): an edge before the ramp's end bounds it there.
    pub ended_at: f64,
    /// The index of the next edge or event to apply, `None` when there is
    /// none left.
    pub next: Option<u64>,
    /// Bumped at every schedule: a `Source` event carrying an older one is
    /// stale.
    pub version: u64,
    /// Bumped whenever a resolved ramp starts or ends: a crossing watch of an
    /// older ramp is stale.
    pub watch_gen: u64,
    /// Whether a `signal_gen` sine is running (W1h H3b step 2): from its
    /// `Start` on, the value is classic's `signalGenVoltage` at each instant
    /// read, not a level or a line.
    pub sine: bool,
    /// The end of the span a running sine's crossing watches are scheduled
    /// over; a watch there schedules the next span.
    pub watch_until: f64,
    /// The nodes no source moves that its crossing watches took as standing
    /// still, each at the voltage they were worked out for
    /// (`PartitionedSolver::moving_reference_watches`).
    pub watch_held: Vec<(usize, f64)>,
}

#[derive(Debug, Clone)]
pub(crate) enum Schedule {
    Clock(Clock),
    Pulse(Pulse),
    /// A `signal_gen` record (W1h H3b): `waveform::Schedule` reads it by
    /// reference, so the record is kept and the schedule made per call.
    SignalGen(Rc<SignalGenRecord>),
}

/// A `signal_gen`'s params and PWL blob.
#[derive(Debug, Clone)]
pub(crate) struct SignalGenRecord {
    pub params: Vec<f64>,
    pub blob: Vec<f64>,
}

impl SignalGenRecord {
    pub(crate) fn schedule(&self) -> waveform::Schedule<'_> {
        waveform::Schedule::new(&self.params, &self.blob)
    }
}

/// What one edge or event does.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Edge {
    pub time: f64,
    pub value: f64,
    pub slot: f64,
    pub level_index: u64,
    pub ramp: Option<RampSeg>,
    /// Whether the boundary changes at it (a step, or a ramp corner where the
    /// slope changes); a ramp's midpoint only flips the slot.
    pub moves_boundary: bool,
    /// Whether a sine runs from it (a `signal_gen` sine's `Start`).
    pub sine: bool,
}

impl WaveSource {
    /// An edge at `now` sets the running ramp to `ramp` (N14 item 3,
    /// N13V). A running ramp it replaces becomes `ended`, its window bounded
    /// at `now` (`ended_at`): replaced before its end, the rest of its span
    /// never ran, and no later instant reads its slope. An edge replacing no
    /// running ramp keeps `ended`: at one instant a ramp's end and then a
    /// new ramp's start (a pulse with `pw = 0`) leave the step ending there
    /// on the ended ramp, which the `None` between them would have erased.
    pub(crate) fn replace_ramp(&mut self, ramp: Option<RampSeg>, now: f64) {
        if self.ramp != ramp {
            if let Some(running) = self.ramp {
                self.ended = Some(running);
                self.ended_at = now;
            }
        }
        self.ramp = ramp;
    }

    /// The edge with index `k`, if the schedule has one.
    pub(crate) fn edge(&self, k: u64) -> Option<Edge> {
        match &self.schedule {
            Schedule::Clock(c) => c.edge(k).map(|e| Edge {
                time: e.time,
                value: e.level,
                slot: e.slot,
                level_index: u64::from(e.rising),
                ramp: None,
                moves_boundary: true,
                sine: false,
            }),
            Schedule::Pulse(p) => p.event(k).map(|e| {
                let (ramp, moves) = match e.kind {
                    PulseEventKind::Step => (None, true),
                    PulseEventKind::RampStart => (e.ramp, true),
                    PulseEventKind::RampMid => (e.ramp, false),
                    PulseEventKind::RampEnd => (None, true),
                };
                // After a rise the source sits at v2; after a fall at v1. A
                // ramp in flight keeps the index of the level it left.
                let level_index = match e.kind {
                    PulseEventKind::Step | PulseEventKind::RampEnd => u64::from(e.rising),
                    PulseEventKind::RampStart | PulseEventKind::RampMid => u64::from(!e.rising),
                };
                Edge { time: e.time, value: e.level, slot: e.slot, level_index, ramp, moves_boundary: moves, sine: false }
            }),
            // Each event carries the level it sets (Q-O68); a resolved
            // pulse ramp's midpoint changes nothing a node reads.
            Schedule::SignalGen(g) => {
                let schedule = g.schedule();
                let sine = schedule.class() == waveform::ShapeClass::Sine;
                schedule.event(k).map(|e| Edge {
                    time: e.time,
                    value: e.level,
                    slot: f64::NAN,
                    level_index: e.level.to_bits(),
                    ramp: e.run,
                    moves_boundary: e.kind != waveform::EventKind::Mid,
                    sine: sine && e.kind == waveform::EventKind::Start,
                })
            }
        }
    }

    /// The value at `t` while a ramp runs, classic's own sine while one runs,
    /// else the held value.
    pub(crate) fn value_at(&self, t: f64) -> f64 {
        if self.sine {
            if let Schedule::SignalGen(g) = &self.schedule {
                return waveform::signal_gen_voltage(&g.params, &g.blob, t);
            }
        }
        match &self.ramp {
            Some(r) => r.value(t),
            None => self.value,
        }
    }

    /// The rate its running sine moves at `t` (V/s); 0 for anything else.
    pub(crate) fn sine_slope_at(&self, t: f64) -> f64 {
        match &self.schedule {
            Schedule::SignalGen(g) if self.sine => waveform::signal_gen_slope(&g.params, t),
            _ => 0.0,
        }
    }

    /// Whether its value moves between events: a ramp or a sine runs.
    pub(crate) fn moving(&self) -> bool {
        self.ramp.is_some() || self.sine
    }
}

/// The nodes a running ramp moves, and how to evaluate them at any instant.
#[derive(Debug, Clone, Default)]
pub(crate) struct RampEval {
    /// The propagation forest (`partition::PartitionBuild::resolved`).
    pub resolved: Vec<ResolvedSource>,
    /// node -> the index in `resolved` of the entry that fixed it.
    pub fixer: Vec<u32>,
    /// device -> its index in `sources`, `u32::MAX` for a constant source.
    pub wave_of: Vec<u32>,
    /// device -> the constant value of a non-waveform source in the forest.
    pub constant: Vec<f64>,
    /// The waveform sources.
    pub sources: Vec<WaveSource>,
    /// node -> whether a running ramp moves it right now.
    pub ramping: Vec<bool>,
    ramping_count: usize,
}

impl RampEval {
    pub(crate) fn new(resolved: Vec<ResolvedSource>, node_count: usize, device_count: usize) -> Self {
        let mut fixer = vec![u32::MAX; node_count];
        for (k, r) in resolved.iter().enumerate() {
            fixer[r.child_node] = k as u32;
        }
        RampEval {
            resolved,
            fixer,
            wave_of: vec![u32::MAX; device_count],
            constant: vec![0.0; device_count],
            sources: Vec::new(),
            ramping: vec![false; node_count],
            ramping_count: 0,
        }
    }

    pub(crate) fn any_ramping(&self) -> bool {
        self.ramping_count > 0
    }

    /// The value of `node` at `t` when a running ramp moves it, `None`
    /// otherwise (the caller then reads the published value).
    pub(crate) fn value(&self, node: usize, t: f64, published: &[f64]) -> Option<f64> {
        if !self.ramping.get(node).copied().unwrap_or(false) {
            return None;
        }
        Some(self.walk(node, t, published))
    }

    fn walk(&self, node: usize, t: f64, published: &[f64]) -> f64 {
        if !self.ramping[node] {
            return published[node];
        }
        let r = &self.resolved[self.fixer[node] as usize];
        let parent = self.walk(r.parent_node, t, published);
        let v = self.source_value(r.device_index, t);
        if r.parent_is_pos {
            parent - v
        } else {
            parent + v
        }
    }

    /// How a running ramp moves `node`, `None` when none does: its slope in
    /// V/s, the sum along the stack of sources above the datum, and the
    /// earliest end of those ramps, where the slope next changes (Sources
    /// point 3, R3 (b)).
    pub(crate) fn node_ramp(&self, node: usize) -> Option<(f64, f64)> {
        if !self.ramping.get(node).copied().unwrap_or(false) {
            return None;
        }
        let r = &self.resolved[self.fixer[node] as usize];
        let (mut slope, mut end) = self.node_ramp(r.parent_node).unwrap_or((0.0, f64::INFINITY));
        if let Some(ramp) = self.wave_of.get(r.device_index).filter(|&&w| w != u32::MAX).and_then(|&w| self.sources[w as usize].ramp) {
            let s = (ramp.v_to - ramp.v_from) / ramp.len;
            slope += if r.parent_is_pos { -s } else { s };
            end = end.min(ramp.t0 + ramp.len);
        }
        Some((slope, end))
    }

    /// [`Self::node_ramp`] with the span the slope holds over: the latest
    /// start and the earliest end of the ramps along the stack (R99 (3)).
    /// P0-SG: `None` too for a node a running sine moves (W1h H3b shares
    /// `ramping`): it is no line, so R99 (3) publishes no slope for it and a
    /// direct device to it is held between events, as before R99 (3).
    pub(crate) fn node_ramp_span(&self, node: usize) -> Option<(f64, f64, f64)> {
        if !self.ramping.get(node).copied().unwrap_or(false) || self.sine_term(node).is_some() {
            return None;
        }
        let r = &self.resolved[self.fixer[node] as usize];
        let (mut slope, mut start, mut end) = self.node_ramp_span(r.parent_node).unwrap_or((0.0, f64::NEG_INFINITY, f64::INFINITY));
        if let Some(ramp) = self.wave_of.get(r.device_index).filter(|&&w| w != u32::MAX).and_then(|&w| self.sources[w as usize].ramp) {
            let s = (ramp.v_to - ramp.v_from) / ramp.len;
            slope += if r.parent_is_pos { -s } else { s };
            start = start.max(ramp.t0);
            end = end.min(ramp.t0 + ramp.len);
        }
        Some((slope, start, end))
    }

    /// The rate `node` moves at `t`, in V/s (N9 item 4): a running sine's
    /// derivative there; a ramp stack's slope where the step ending at `t`
    /// is inside the span the slope holds ([`Self::node_ramp_span`], `start
    /// < t <= end`: a ramp past its end has stopped); 0 for a node nothing
    /// moves.
    pub(crate) fn node_rate(&self, node: usize, t: f64) -> f64 {
        if let Some((w, sign)) = self.sine_term(node) {
            return sign * self.sources[w].sine_slope_at(t);
        }
        match self.node_ramp_span(node) {
            Some((slope, start, end)) if t > start && t <= end => slope,
            _ => 0.0,
        }
    }

    /// [`Self::node_rate`] read as the slope over the step ending at `t`
    /// whatever edges `t` itself has applied (N13 item 2, N12V): the ramp
    /// window is `start < t <= end`, and an advance landing exactly on a
    /// ramp's end publishes after its end edge cleared it (`ramping` and
    /// `ramp` both), so each source on the node's path adds the slope of
    /// its running or just-ended ramp whose window holds `t`. A running sine
    /// is [`Self::node_rate`]'s.
    pub(crate) fn node_rate_ending(&self, node: usize, t: f64) -> f64 {
        if self.sine_term(node).is_some() {
            return self.node_rate(node, t);
        }
        let Some(&k) = self.fixer.get(node).filter(|&&k| k != u32::MAX) else { return 0.0 };
        let r = &self.resolved[k as usize];
        let mut slope = self.node_rate_ending(r.parent_node, t);
        if let Some(src) = self.wave_of.get(r.device_index).filter(|&&w| w != u32::MAX).map(|&w| &self.sources[w as usize]) {
            let running = src.ramp.filter(|ramp| t > ramp.t0 && t <= ramp.t0 + ramp.len);
            // N16 item 2 (b): the part that ran, to its end or to the edge
            // that replaced it, whichever came first.
            let ended = src.ended.filter(|ramp| t > ramp.t0 && t <= src.ended_at.min(ramp.t0 + ramp.len));
            if let Some(ramp) = running.or(ended) {
                let s = (ramp.v_to - ramp.v_from) / ramp.len;
                slope += if r.parent_is_pos { -s } else { s };
            }
        }
        slope
    }

    /// RAMP14: [`Self::node_rate_ending`] with where that slope began: the
    /// latest start of the ramps it sums, `-inf` when none does. A ramp
    /// stack whose slope changed between (one of its ramps ended) is not
    /// told apart; a corner re-solves the partitions reading the node.
    pub(crate) fn node_rate_since(&self, node: usize, t: f64) -> (f64, f64) {
        let Some(&k) = self.fixer.get(node).filter(|&&k| k != u32::MAX) else { return (0.0, f64::NEG_INFINITY) };
        // RAMP16: `sine_term` is `None` off a `ramping` node, read here
        // before the call (a visit nothing moves walks the path with none).
        if self.ramping.get(node).copied().unwrap_or(false) && self.sine_term(node).is_some() {
            return (self.node_rate(node, t), f64::NEG_INFINITY);
        }
        let r = &self.resolved[k as usize];
        let (mut slope, mut start) = self.node_rate_since(r.parent_node, t);
        if let Some(src) = self.wave_of.get(r.device_index).filter(|&&w| w != u32::MAX).map(|&w| &self.sources[w as usize]) {
            let running = src.ramp.filter(|ramp| t > ramp.t0 && t <= ramp.t0 + ramp.len);
            let ended = src.ended.filter(|ramp| t > ramp.t0 && t <= src.ended_at.min(ramp.t0 + ramp.len));
            if let Some(ramp) = running.or(ended) {
                let s = (ramp.v_to - ramp.v_from) / ramp.len;
                slope += if r.parent_is_pos { -s } else { s };
                start = start.max(ramp.t0);
            }
        }
        (slope, start)
    }

    /// The running sine that moves `node`, as `(source, sign)`: the node is a
    /// constant plus `sign` times that source's value (W1h H3b). The solver
    /// declines a sine with any other waveform source above or below it on
    /// its path (`partition::build`), so the constant does not move between
    /// the sine's own events.
    pub(crate) fn sine_term(&self, node: usize) -> Option<(usize, f64)> {
        if !self.ramping.get(node).copied().unwrap_or(false) {
            return None;
        }
        let r = &self.resolved[self.fixer[node] as usize];
        match self.wave_of.get(r.device_index).copied().filter(|&w| w != u32::MAX) {
            Some(w) if self.sources[w as usize].sine => Some((w as usize, if r.parent_is_pos { -1.0 } else { 1.0 })),
            _ => self.sine_term(r.parent_node),
        }
    }

    /// RAMP13: how a running sine moves `node` from `t` on, as `(b, omega,
    /// d, phi)`: past its delay `d` the node is a constant plus `b sin(omega
    /// (s - d) + phi)` ([`Self::sine_term`]'s sign in `b`), classic's own
    /// phase form. `None` when no sine moves it, or before its delay (it
    /// holds its `t' = 0` value there, and the delay's edge re-drives).
    #[inline]
    pub(crate) fn sine_motion(&self, node: usize, t: f64) -> Option<(f64, f64, f64, f64)> {
        use crate::kinds::signal_gen_param as sg;
        let (w, sign) = self.sine_term(node)?;
        let Schedule::SignalGen(g) = &self.sources[w].schedule else { return None };
        let p = &g.params;
        if p[sg::WAVEFORM] as u32 != sg::SHAPE_SINE || t < p[sg::DELAY] {
            return None;
        }
        let pi = std::f64::consts::PI;
        Some((sign * p[sg::AMPLITUDE], 2.0 * pi * p[sg::FREQUENCY], p[sg::DELAY], (p[sg::PHASE_DEG] * pi) / 180.0))
    }

    /// A forest source's value at `t`.
    pub(crate) fn source_value(&self, device: usize, t: f64) -> f64 {
        match self.wave_of[device] {
            u32::MAX => self.constant[device],
            w => self.sources[w as usize].value_at(t),
        }
    }

    /// Recomputes which nodes a running ramp moves (after a ramp starts or
    /// ends).
    pub(crate) fn refresh_ramping(&mut self) {
        self.ramping.fill(false);
        for r in &self.resolved {
            let moves = self.ramping[r.parent_node]
                || match self.wave_of[r.device_index] {
                    u32::MAX => false,
                    w => self.sources[w as usize].moving(),
                };
            if moves {
                self.ramping[r.child_node] = true;
            }
        }
        self.ramping_count = self.ramping.iter().filter(|&&r| r).count();
    }
}

/// Every instant in `(a, b]` where `g` climbs through 0, each the first that
/// f64 tells past it, for a `g` whose second derivative is at most `bend` in
/// size (0 for a line).
///
/// Between two instants `h` apart `g` is within `bend h^2 / 8` of its chord,
/// and its slope within `bend h / 2` of the chord's: both ends on one side by
/// more than the first, there is no root between; the chord steeper than the
/// second, `g` is monotone and has one. Otherwise the span is halved, down to
/// 1 ps.
pub(crate) fn crossings(g: &mut dyn FnMut(f64) -> f64, a: f64, b: f64, bend: f64, out: &mut Vec<f64>) {
    if !(b > a) {
        return;
    }
    let mut spans = vec![(a, g(a), b, g(b))];
    while let Some((a, ga, b, gb)) = spans.pop() {
        // An end with no such threshold: the chip's power changes between,
        // and its window's edge is an instant of its own.
        if !(ga.is_finite() && gb.is_finite()) {
            continue;
        }
        let h = b - a;
        let apart = bend * h * h * 0.125;
        if (ga < -apart && gb < -apart) || (ga > apart && gb > apart) {
            continue;
        }
        let mid = a + 0.5 * h;
        if (gb - ga).abs() >= bend * h * h * 0.5 || h < 1e-12 || !(mid > a && mid < b) {
            if ga < 0.0 && gb >= 0.0 {
                out.push(land(g, a, b));
            }
            continue;
        }
        let gm = g(mid);
        spans.push((a, ga, mid, gm));
        spans.push((mid, gm, b, gb));
    }
}

/// The first instant f64 tells at which `g`, below 0 at `lo` and not at `hi`,
/// is not: by regula falsi (Illinois), the last ulps by halving.
fn land(g: &mut dyn FnMut(f64) -> f64, mut lo: f64, mut hi: f64) -> f64 {
    let (mut g_lo, mut g_hi) = (g(lo), g(hi));
    let mut last = 0i8;
    for k in 0..200 {
        let half = lo + 0.5 * (hi - lo);
        if !(half > lo && half < hi) {
            break;
        }
        let secant = lo + (hi - lo) * (-g_lo / (g_hi - g_lo));
        let t = if k < 40 && k % 4 != 3 && secant > lo && secant < hi { secant } else { half };
        let v = g(t);
        if v >= 0.0 {
            (hi, g_hi) = (t, v);
            if last == 1 {
                g_lo *= 0.5;
            }
            last = 1;
        } else {
            (lo, g_lo) = (t, v);
            if last == -1 {
                g_hi *= 0.5;
            }
            last = -1;
        }
    }
    hi
}

#[cfg(test)]
mod rate_tests {
    use super::*;

    #[test]
    fn n9_a_ramps_rate_holds_over_its_span_only() {
        // N9 item 4: `Bnd::rate` read `node_ramp`'s slope, which holds the
        // running ramp's slope at any instant, past its end too. A pulse
        // ramping node 1 from 0 to 5 V over [1, 5] ms (1250 V/s): the rate
        // at an instant is the slope over the step ending there, so the
        // ramp's span `(start, end]`.
        let pulse = Pulse::from_params(&[0.0, 5.0, 1e-3, 4e-3, 1e-3, 1e-3, 10e-3]);
        let mut wave = RampEval::new(vec![ResolvedSource { device_index: 0, parent_node: 0, child_node: 1, parent_is_pos: false }], 2, 1);
        wave.wave_of[0] = 0;
        let ramp = RampSeg { t0: 1e-3, len: 4e-3, v_from: 0.0, v_to: 5.0 };
        wave.sources.push(WaveSource { device: 0, schedule: Schedule::Pulse(pulse), slot: Some(0), value: 0.0, level_index: 0, drive: false, slot_value: 0.0, ramp: Some(ramp), ended: None, ended_at: f64::NEG_INFINITY, next: None, version: 0, watch_gen: 0, sine: false, watch_until: 0.0, watch_held: Vec::new() });
        wave.refresh_ramping();
        assert_eq!(wave.node_ramp(1).map(|(s, _)| s), Some(1250.0), "the ramp runs");
        for (t, want) in [(3e-3, 1250.0), (5e-3, 1250.0), (5e-3 + 1e-13, 0.0), (6e-3, 0.0), (1e-3, 0.0)] {
            assert_eq!(wave.node_rate(1, t), want, "the rate at {t:e}");
        }
        assert_eq!(wave.node_rate(0, 3e-3), 0.0, "the datum");
        // N13 item 2: the end edge clears the ramp; read as the step ending
        // there, `node_rate_ending` still has its slope at the end itself.
        wave.sources[0].replace_ramp(None, 5e-3);
        wave.refresh_ramping();
        assert_eq!(wave.node_rate(1, 5e-3), 0.0, "node_rate past the end edge");
        for (t, want) in [(5e-3, 1250.0), (3e-3, 1250.0), (5e-3 + 1e-13, 0.0), (1e-3, 0.0)] {
            assert_eq!(wave.node_rate_ending(1, t), want, "the rate ending at {t:e}");
        }
    }

    #[test]
    fn n14_a_ramp_replaced_before_its_end_rates_nothing_after_the_edge() {
        // N14 item 3 (N13V): `ended` kept the replaced ramp whole, so an
        // edge replacing a ramp before its end (here at 3 ms, the ramp over
        // [1, 5] ms) left its window open to 5 ms: a later instant read its
        // slope from a ramp no longer running. The window it holds is the
        // part that ran, `(start, replaced]`.
        let pulse = Pulse::from_params(&[0.0, 5.0, 1e-3, 4e-3, 1e-3, 1e-3, 10e-3]);
        let mut wave = RampEval::new(vec![ResolvedSource { device_index: 0, parent_node: 0, child_node: 1, parent_is_pos: false }], 2, 1);
        wave.wave_of[0] = 0;
        let ramp = RampSeg { t0: 1e-3, len: 4e-3, v_from: 0.0, v_to: 5.0 };
        wave.sources.push(WaveSource { device: 0, schedule: Schedule::Pulse(pulse), slot: Some(0), value: 0.0, level_index: 0, drive: false, slot_value: 0.0, ramp: Some(ramp), ended: None, ended_at: f64::NEG_INFINITY, next: None, version: 0, watch_gen: 0, sine: false, watch_until: 0.0, watch_held: Vec::new() });
        wave.sources[0].replace_ramp(None, 3e-3);
        wave.refresh_ramping();
        for (t, want) in [(3e-3, 1250.0), (2e-3, 1250.0), (3e-3 + 1e-13, 0.0), (4e-3, 0.0), (5e-3, 0.0)] {
            assert_eq!(wave.node_rate_ending(1, t), want, "replaced at 3 ms: the rate ending at {t:e}");
        }
        // A second edge at the same instant starting a new ramp (a pulse with
        // `pw = 0`: the rise's end, then the fall's start) keeps the ended
        // ramp: the step ending there moved along it, not along the new one.
        let fall = RampSeg { t0: 3e-3, len: 1e-3, v_from: 2.5, v_to: 0.0 };
        wave.sources[0].replace_ramp(Some(fall), 3e-3);
        wave.refresh_ramping();
        for (t, want) in [(3e-3, 1250.0), (3.5e-3, -2500.0), (4e-3, -2500.0), (4.5e-3, 0.0)] {
            assert_eq!(wave.node_rate_ending(1, t), want, "then a fall from 3 ms: the rate ending at {t:e}");
        }
    }

    #[test]
    fn n16_a_ramp_replaced_after_its_end_rates_nothing_past_its_end() {
        // N16 item 2 (b) (N14V): the ended window was `(start, ended_at]`,
        // which a ramp replaced only after its own end (here the ramp over
        // [1, 5] ms, its source's next edge at 7 ms) holds open past the
        // end: an instant in (5, 7] ms read its slope. The window is the
        // part that ran, `(start, min(ended_at, start + len)]`.
        let pulse = Pulse::from_params(&[0.0, 5.0, 1e-3, 4e-3, 1e-3, 1e-3, 10e-3]);
        let mut wave = RampEval::new(vec![ResolvedSource { device_index: 0, parent_node: 0, child_node: 1, parent_is_pos: false }], 2, 1);
        wave.wave_of[0] = 0;
        let ramp = RampSeg { t0: 1e-3, len: 4e-3, v_from: 0.0, v_to: 5.0 };
        wave.sources.push(WaveSource { device: 0, schedule: Schedule::Pulse(pulse), slot: Some(0), value: 0.0, level_index: 0, drive: false, slot_value: 0.0, ramp: Some(ramp), ended: None, ended_at: f64::NEG_INFINITY, next: None, version: 0, watch_gen: 0, sine: false, watch_until: 0.0, watch_held: Vec::new() });
        wave.sources[0].replace_ramp(None, 7e-3);
        wave.refresh_ramping();
        for (t, want) in [(3e-3, 1250.0), (5e-3, 1250.0), (5e-3 + 1e-13, 0.0), (6e-3, 0.0), (7e-3, 0.0)] {
            assert_eq!(wave.node_rate_ending(1, t), want, "replaced at 7 ms: the rate ending at {t:e}");
        }
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for WaveSource {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.device, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.schedule, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.slot, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.value, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.level_index, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.drive, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.slot_value, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ramp, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ended, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ended_at, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.next, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.version, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.watch_gen, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.sine, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.watch_until, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.watch_held, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Schedule {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            Schedule::Clock(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
            Schedule::Pulse(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
            Schedule::SignalGen(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
        }
    }
}

impl crate::snapshot::HeapBytes for SignalGenRecord {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.params, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.blob, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Edge {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.time, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.value, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.slot, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.level_index, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ramp, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.moves_boundary, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.sine, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for RampEval {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.resolved, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.fixer, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.wave_of, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.constant, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.sources, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ramping, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ramping_count, w); }
        n
    }
}
