//! The NE555 (core/README.md, "Kernel semantics: NE555 (W1e)"). Owned by W1e
//! worker E1.
//!
//! The public API below is the orchestrator's lock, declared before dispatch
//! so no worker needs to touch `digital/mod.rs`. The bodies are stubs until
//! E1 lands (the underscores go with them): nothing in the dispatcher or the
//! solver calls them yet.

use super::power::{ic_power_held, IcPower, PowerHold};
use super::IcRecord;
use crate::drivers::{Driver, DriverStage};
use crate::events::Mode;
use crate::solve::closed_form::CROSS_NUDGE_V;
use crate::solve::Threshold;

/// Logic indices into `IcRecord::logic` (core/README.md, "NE555 record").
pub use super::{NE555_CV as CV, NE555_DIS as DIS, NE555_OUT as OUT, NE555_RST as RST, NE555_THR as THR, NE555_TRIG as TRIG};

/// The OUT stage at one level (NE555 point 7): behind `r_ohm`, `drop_share` of
/// the supply plus `drop_v` short of its rail with no load, never past it.
/// That drop over `r_ohm` is what the stage draws with no load.
struct OutputStage {
    r_ohm: f64,
    drop_share: f64,
    drop_v: f64,
}

/// TI NE555, SLFS022I (rev. September 2014), section 7.4, typical, 25 C. The
/// drops give the no-load supply current with CTL's own 15 k divider in it: 3
/// mA at 5 V and 10 mA at 15 V with the output low, 2 mA and 9 mA high, and
/// the straight line between them (figure 5). LOW's resistance is the least
/// squares fit to the low-level output voltage of the rows up to 50 mA (0.1
/// and 0.4 V at 10 and 50 mA on 15 V, 0.1 and 0.15 V at 5 and 8 mA on 5 V).
/// HIGH's 20 ohm puts 100 mA 2.0 to 2.2 V under the supply, TI 1.7 V. Its
/// lighter loads are the model's limit: figure 4 has 1.4 V at 1 mA.
const OUTPUT_LOW: OutputStage = OutputStage { r_ohm: 7.0, drop_share: 4.453e-3, drop_v: -3.528e-3 };
const OUTPUT_HIGH: OutputStage = OutputStage { r_ohm: 20.0, drop_share: 1.2819e-2, drop_v: -3.0534e-2 };

impl OutputStage {
    fn at(high: bool) -> &'static OutputStage {
        #[cfg(test)]
        if FLAT_STAGE.get() {
            return &OutputStage { r_ohm: 20.0, drop_share: 0.0, drop_v: 0.1 };
        }
        if high { &OUTPUT_HIGH } else { &OUTPUT_LOW }
    }
}

#[cfg(test)]
thread_local! {
    static FLAT_STAGE: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// Test seam: OUT 0.1 V short of its rail behind 20 ohm at any supply, which
/// draws 4.9 mA. The power hold's and the slide's boards were found and solved
/// by hand with that stage. What they pin is the hold, not the 555: under the
/// datasheet's draw most of them no longer reach it.
#[cfg(test)]
pub(crate) struct FlatStage;

#[cfg(test)]
impl FlatStage {
    pub(crate) fn arm() -> FlatStage {
        FLAT_STAGE.set(true);
        FlatStage
    }
}

#[cfg(test)]
impl Drop for FlatStage {
    fn drop(&mut self) {
        FLAT_STAGE.set(false);
    }
}
/// The DIS stage's committed-LOW resistance, pin 7 to pin 1 (DI:216-218:
/// `stampResistor(ctx.mna, pDis, pGnd, 10)`).
const DIS_R_OHM: f64 = 10.0;
/// Point 7's "unloaded/loaded" boundary and point 8's element-current guard:
/// classic clamps `outputFraction`/tests `f > 1e-12`/`f < 1 - 1e-12` before
/// stamping either branch (`_stampRailReferencedOutput`, SE:5266-5271).
const STAMP_EPS: f64 = 1e-12;

/// From THR passing its reference to OUT going LOW, seconds: Philips
/// NE/SA/SE555 (31 August 1994), page 349, tOFF, 0.5 us typical and 2 us
/// largest, "measured from a positive going input pulse from 0 to 0.8 x VCC
/// into the threshold to the drop from HIGH to LOW of the output" with TRIG
/// tied to THR (note 5).
///
/// ASSUMED for RST too: neither Philips nor TI SLFS022J gives a figure for it.
const RESET_DELAY_S: f64 = 500e-9;
/// From TRIG passing its reference to OUT going HIGH, seconds, against how far
/// under the reference TRIG goes, as a share of the supply: TI NE555, SLFS022I
/// (rev. September 2014), page 8, figure 8, "Propagation Delay Time vs Lowest
/// Voltage Level of Trigger Pulse", the 25 C curve, typical. Read by eye, to
/// about 10 ns, at its corners: levels of 0.29, 0.25, 0.2, 0.15, 0.1 and 0.05
/// VCC, taken from the third of VCC the reference is there. The chart ends at
/// 1000 ns; the first point carries its last line on to the reference itself,
/// where TI's LM555 (SNAS548D, figure 7) still has a finite delay, 1.0 to 1.1
/// us. Figure 8 plots a pulse that goes to its level and stays;
/// [`set_delay`] is what a trigger still falling gets.
const SET_DELAY_CURVE: [(f64, f64); 7] = [
    (0.0, 1400e-9),
    (1.0 / 3.0 - 0.29, 1000e-9),
    (1.0 / 3.0 - 0.25, 625e-9),
    (1.0 / 3.0 - 0.20, 238e-9),
    (1.0 / 3.0 - 0.15, 152e-9),
    (1.0 / 3.0 - 0.10, 122e-9),
    (1.0 / 3.0 - 0.05, SET_DELAY_MIN_S),
];
/// The curve's flat end, and the shortest a set can take: a trigger pulled to
/// ground.
const SET_DELAY_MIN_S: f64 = 115e-9;

/// OUT's and DIS's delay to LOW, and `lh` to HIGH (NE555 point 4). One
/// flip-flop drives both, and no datasheet gives DIS a figure of its own, so
/// they switch together.
pub fn delays(lh: f64) -> crate::drivers::DelaySet {
    let hl = RESET_DELAY_S;
    crate::drivers::DelaySet { lh, hl, zh: lh, zl: hl, hz: lh, lz: lh }
}

/// The moments ahead, in seconds, a set's TRIG is told at where its partition
/// has it in closed form ([`crate::kernel::DriverRequest::Ahead`]).
pub const LOOKS_S: [f64; 14] = [0.0, 2e-9, 8e-9, 20e-9, 40e-9, 70e-9, SET_DELAY_MIN_S, 160e-9, 220e-9, 300e-9, 400e-9, 530e-9, 700e-9, 1000e-9];
/// The least time between two reads of a TRIG that has to be stepped to, s.
const READ_STEP_S: f64 = 2e-9;
/// How near two instants are one to a set, s.
const LANDED_S: f64 = 1e-12;
/// How far TRIG has to move against its reference at once, as a share of the
/// supply, by what is outside its partition: 1 ns or less of a set.
const STEP_DEPTH: f64 = 1e-4;
/// How far, s, a set told again has to move for its request to be made again:
/// past what the straight lines between [`LOOKS_S`] miss of a curved fall.
const RETOLD_S: f64 = 1e-9;

/// How long a set takes whose trigger stands `path` under its reference: pairs
/// of seconds from passing it and [`trigger_depth`], the first at 0.
///
/// Figure 8 is drawn for a pulse that goes to a level and stays there. A
/// trigger still falling, as an astable's capacitor is, is taken to do
/// `dt / curve(depth)` of the switching in each instant, and the delay is over
/// when those shares add up to 1: a slow one gets the curve's figure at the
/// reference, an edge the figure at its foot, and one in between a delay in
/// between. The depth goes straight from pair to pair and on at the last pace;
/// a trigger that comes back up counts for as far as it went, since the latch
/// has turned.
pub fn set_delay(path: &[(f64, f64)]) -> f64 {
    Under { done: 0.0, depth: 0.0 }.follow(path, f64::INFINITY).expect("a set without end is over some time")
}

/// How far a set has come.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Under {
    /// The share of its switching done.
    done: f64,
    /// The deepest [`trigger_depth`] yet.
    depth: f64,
}

impl Under {
    /// Goes on where it is for `span` seconds: when the set was over, if it
    /// was.
    fn stay(&mut self, span: f64) -> Option<f64> {
        switching(0.0, self.depth, 0.0, span, &mut self.done)
    }

    /// Goes on along `path` (as [`set_delay`]'s) for `end` seconds: when the
    /// set was over, if it was.
    fn follow(&mut self, path: &[(f64, f64)], end: f64) -> Option<f64> {
        self.depth = self.depth.max(path[0].1);
        let (mut t, mut pace) = (0.0, 0.0);
        for (k, &(at, to)) in path.iter().enumerate().skip(1) {
            pace = (to - self.depth).max(0.0) / (at - t);
            let stop = if k + 1 == path.len() { end } else { at.min(end) };
            let over = switching(t, self.depth, pace, stop, &mut self.done);
            self.depth += pace * (stop - t);
            t = stop;
            if over.is_some() || t >= end {
                return over;
            }
        }
        if t >= end {
            return None;
        }
        let over = switching(t, self.depth, pace, end, &mut self.done);
        self.depth += pace * (end - t);
        over
    }
}

/// Adds to `done` the share of a set done from `t` to `end` by a trigger at
/// `depth`, going deeper by `pace` a second; the instant it comes to 1, if it
/// does.
fn switching(mut t: f64, mut depth: f64, pace: f64, end: f64, done: &mut f64) -> Option<f64> {
    for ends in SET_DELAY_CURVE.windows(2) {
        let ((d0, s0), (d1, s1)) = (ends[0], ends[1]);
        if depth >= d1 {
            continue;
        }
        let slope = (s1 - s0) / (d1 - d0);
        let here = s0 + slope * (depth - d0);
        // The share done by `x` seconds on, along one line of the curve, and
        // its inverse. Slow enough, it is the figure here.
        let bend = slope * pace;
        let slow = bend.abs() < 1e-12;
        let share = |x: f64| if slow { x / here } else { (bend * x / here).ln_1p() / bend };
        let left = 1.0 - *done;
        let need = if slow { left * here } else { here * (left * bend).exp_m1() / bend };
        let leg = (end - t).min((d1 - depth) / pace);
        if need <= leg {
            return Some(t + need);
        }
        *done += share(leg);
        t += leg;
        if t >= end {
            return None;
        }
        depth = d1;
    }
    let need = (1.0 - *done) * SET_DELAY_MIN_S;
    if t + need <= end {
        return Some(t + need);
    }
    *done += (end - t) / SET_DELAY_MIN_S;
    None
}

/// The nodes a set's depth is made of: TRIG, CTL (TRIG again where nothing is
/// on it), pin 8 and pin 1.
pub fn depth_nodes(ic: &IcRecord) -> [usize; 4] {
    let trig = ic.logic[TRIG].node;
    [trig, if ic.ctl { ic.logic[CV].node } else { trig }, ic.vcc.node, ic.reference()]
}

/// How far TRIG stands under its reference with [`depth_nodes`] at these
/// voltages, as a share of the supply; 0 when it does not.
pub fn trigger_depth(ic: &IcRecord, [trig, ctl, vcc, gnd]: [f64; 4]) -> f64 {
    let vs = vcc - gnd;
    let lower = if ic.ctl { 0.5 * (ctl - gnd) } else { (1.0 / 3.0) * vs };
    let depth = lower - (trig - gnd);
    if vs > 0.0 {
        (depth / vs).max(0.0)
    } else {
        0.0
    }
}

/// One committed step of a partition that holds one of a 555's
/// [`depth_nodes`]: their voltages at its end, before anything an event there
/// does to them; NaN for one outside the partition that no source is moving.
/// `from == to` where an event started the partition afresh.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Stretch {
    pub from: f64,
    pub to: f64,
    pub volts: [f64; 4],
}

/// [`depth_nodes`] at `t`, after they stood at `was` at `since`, over `steps`:
/// each goes by the steps that tell of it, straight across one, and stands
/// where none does.
fn volts_at(t: f64, since: f64, was: [f64; 4], steps: &[Stretch]) -> [f64; 4] {
    std::array::from_fn(|k| {
        let mut v = was[k];
        for s in steps.iter().filter(|s| s.to > since && s.from < s.to && !s.volts[k].is_nan()) {
            if t < s.to {
                return v + (s.volts[k] - v) * ((t - s.from.max(since)) / (s.to - s.from.max(since))).max(0.0);
            }
            v = s.volts[k];
        }
        v
    })
}

/// The answer to [`crate::kernel::DriverRequest::Ahead`].
#[derive(Debug, Clone, Copy)]
pub enum Seen<'a> {
    /// [`depth_nodes`]' voltages at each of [`LOOKS_S`] from now, if nothing
    /// happens before.
    Ahead(&'a [[f64; 4]; LOOKS_S.len()]),
    /// One of them takes the solver's steps to know: the steps committed at
    /// this instant, how far the partition of each has come (`None` for one
    /// not in any), which of the others stand between events, and whether a
    /// source took a new line at this instant.
    Stepped { steps: &'a [Stretch], come: [Option<f64>; 4], held: [bool; 4], turned: bool },
}

/// A set under way: the latch has turned, OUT and DIS have not followed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SetWait {
    /// How far it had come at `since`.
    under: Under,
    since: f64,
    /// [`depth_nodes`] as last published to it.
    volts: [f64; 4],
    ahead: Ahead,
}

/// How the rest of a set is known.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Ahead {
    /// Not asked for yet; `sampled`: TRIG's partition has been brought to the
    /// instant of the set.
    New { sampled: bool },
    /// TRIG was told ahead: its depth at each of [`LOOKS_S`] from `since`. OUT
    /// and DIS have been told to follow at `due`. Told again at every instant
    /// before that at which something happens, for it may have changed what is
    /// ahead.
    Told { depths: [f64; LOOKS_S.len()], due: f64 },
    /// A partition in small steps has to get there: each step it commits adds
    /// its share of the set, until the end is near. It is brought to `look`
    /// where its own steps are longer (`sampled`: that has been asked for).
    /// `corner`: when an event last set it off afresh. `pace`: how fast TRIG
    /// went over the last step.
    Read { look: f64, sampled: bool, corner: f64, pace: f64 },
}

impl SetWait {
    /// The numbers a carry record keeps, and the wait they stand for.
    pub const LEN: usize = 11 + LOOKS_S.len();

    pub fn values(&self) -> [f64; Self::LEN] {
        let mut v = [f64::NAN; Self::LEN];
        v[..3].copy_from_slice(&[self.since, self.under.done, self.under.depth]);
        v[7..11].copy_from_slice(&self.volts);
        match self.ahead {
            Ahead::New { .. } => v[0] = f64::NAN,
            Ahead::Told { depths, due } => {
                v[3] = due;
                v[11..].copy_from_slice(&depths);
            }
            Ahead::Read { look, corner, pace, .. } => v[4..7].copy_from_slice(&[look, corner, pace]),
        }
        v
    }

    pub fn from_values(v: &[f64]) -> Option<SetWait> {
        let v: &[f64; Self::LEN] = v.try_into().ok()?;
        let ahead = if v[3].is_finite() {
            Ahead::Told { depths: v[11..].try_into().ok()?, due: v[3] }
        } else {
            Ahead::Read { look: v[4], sampled: false, corner: v[5], pace: v[6] }
        };
        v[0].is_finite().then_some(SetWait { under: Under { done: v[1], depth: v[2] }, since: v[0], volts: [v[7], v[8], v[9], v[10]], ahead })
    }

    /// When the chip has to be read again, if it does.
    pub fn look(&self) -> Option<f64> {
        match self.ahead {
            Ahead::Read { look, .. } => Some(look),
            Ahead::New { .. } | Ahead::Told { .. } => None,
        }
    }

    /// Whether it was under way before this instant.
    pub fn is_new(&self) -> bool {
        matches!(self.ahead, Ahead::New { .. })
    }

    /// How far the set has come at `now`, as it was told.
    fn at(&self, now: f64) -> Under {
        let mut under = self.under;
        let over = if let Ahead::Told { depths, .. } = self.ahead { under.follow(&path(&depths), now - self.since) } else { under.stay(now - self.since) };
        // Done, and OUT's request, left where it was, still up to
        // [`RETOLD_S`] off.
        if over.is_some() {
            under.done = 1.0;
        }
        under
    }
}

fn path(depths: &[f64; LOOKS_S.len()]) -> [(f64, f64); LOOKS_S.len()] {
    std::array::from_fn(|k| (LOOKS_S[k], depths[k]))
}

/// What a 555 that wants OUT HIGH does about it now ([`Ne555State::set`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Set {
    /// Ask for HIGH at once: it is due, or OUT is HIGH or on its way there.
    Now,
    /// Ask what is ahead ([`Ne555State::told`]); OUT and DIS stand as they
    /// are, and are left on their way if they are.
    Ask,
}

/// The answer to what is ahead ([`Ne555State::told`]).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Told {
    /// Nothing the last answer did not have.
    Same,
    /// OUT and DIS follow this many seconds on, whatever they were told.
    In(f64),
    /// It cannot be told: whatever they were told is off, and the chip is to
    /// be read again at this instant.
    ReadAt(f64),
    /// The partitions that are behind are to be brought to this instant, and
    /// the chip read again.
    Sample,
}

/// The latch (NE555 point 3), and the set under way before its delay is known.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Ne555State {
    pub out_high: bool,
    pub wait: Option<SetWait>,
}

impl Ne555State {
    /// Classic's `{outHigh: true}` (DI:233).
    pub fn power_on() -> Self {
        Ne555State { out_high: true, wait: None }
    }

    /// A set begins at `now`. How deep TRIG is comes with the first answer:
    /// what is published may be from before.
    pub fn begin(&mut self, now: f64) {
        self.wait = Some(SetWait { under: Under { done: 0.0, depth: 0.0 }, since: now, volts: [f64::NAN; 4], ahead: Ahead::New { sampled: false } });
    }

    /// The latch is HIGH at `now` and OUT is LOW, `rising` if it is on its way
    /// to HIGH.
    pub fn set(&mut self, now: f64, rising: bool) -> Set {
        match &self.wait {
            None if rising => Set::Now,
            None => {
                self.begin(now);
                Set::Ask
            }
            Some(SetWait { ahead: Ahead::Told { due, .. }, .. }) if now >= *due => {
                self.wait = None;
                Set::Now
            }
            Some(_) => Set::Ask,
        }
    }

    /// TRIG stands to be `depths` under its reference at [`LOOKS_S`] from
    /// `now`.
    pub fn told(&mut self, now: f64, depths: [f64; LOOKS_S.len()]) -> Told {
        let Some(w) = &mut self.wait else { return Told::Same };
        if matches!(w.ahead, Ahead::Told { due, .. } if now >= due) {
            return Told::Same;
        }
        let under = w.at(now);
        let mut on = under;
        let left = on.follow(&path(&depths), f64::INFINITY).unwrap_or(0.0);
        // OUT's request stands where it is that near. What the set has done from
        // here goes by this answer all the same: along the last one's lines a
        // peak that fell between two of its moments would be lost.
        let stands = match w.ahead {
            Ahead::Told { due, .. } if (now + left - due).abs() <= RETOLD_S => Some(due),
            _ => None,
        };
        *w = SetWait { under, since: now, volts: w.volts, ahead: Ahead::Told { depths, due: stands.unwrap_or(now + left) } };
        if stands.is_some() { Told::Same } else { Told::In(left) }
    }

    /// TRIG, or what it stands against, is in a partition that is stepped:
    /// the answer is a [`Seen::Stepped`], beside the voltages published now.
    pub fn read(&mut self, ic: &IcRecord, now: f64, volts: [f64; 4], (steps, come, held, turned): (&[Stretch], [Option<f64>; 4], [bool; 4], bool)) -> Told {
        let Some(w) = &mut self.wait else { return Told::Same };
        let at = come.into_iter().flatten().fold(now, f64::min);
        // One a rounding behind is there: brought on again at each of a run of
        // crossings that close, it would never get past them.
        let behind = |t: f64, by: f64| by - t > LANDED_S;
        let here = trigger_depth(ic, volts);
        match &mut w.ahead {
            Ahead::Read { .. } => {}
            Ahead::Told { due, .. } if now >= *due => return Told::Same,
            Ahead::New { sampled } if behind(at, now) && !*sampled => {
                *sampled = true;
                return Told::Sample;
            }
            _ => {
                w.under = w.at(now);
                w.since = now;
                w.volts = volts;
                w.under.depth = w.under.depth.max(here);
                w.ahead = Ahead::Read { look: f64::NAN, sampled: false, corner: now, pace: 0.0 };
            }
        }
        let Ahead::Read { look, sampled, corner, pace } = &mut w.ahead else { unreachable!("made one above") };
        let was = w.volts;
        // Something outside its partitions has moved, or begun to, and they
        // took no step to here for it.
        let outside = std::array::from_fn(|k| if come[k].is_none() && held[k] { volts[k] } else { was[k] });
        let turned = turned || (trigger_depth(ic, outside) - trigger_depth(ic, was)).abs() > STEP_DEPTH;
        if turned {
            (*corner, *pace) = (now, 0.0);
        }
        // Two partitions are followed where both have come to the same point.
        if !*sampled && behind(at, now) && (turned || come.into_iter().flatten().any(|t| behind(at, t))) {
            *sampled = true;
            return Told::Sample;
        }
        for s in steps.iter().filter(|s| s.from == s.to) {
            if s.from > *corner {
                (*corner, *pace) = (s.from, 0.0);
            }
        }
        let start = w.since;
        while let Some(to) = steps.iter().flat_map(|s| [s.from, s.to]).filter(|&t| t > w.since).min_by(f64::total_cmp) {
            let (dt, before) = (to - w.since, w.under.depth);
            let depth = trigger_depth(ic, volts_at(to, start, was, steps));
            if w.under.follow(&[(0.0, before), (dt, depth)], dt).is_some() {
                self.wait = None;
                return Told::In(0.0);
            }
            *pace = if *corner >= to { 0.0 } else { (depth - before).max(0.0) / dt };
            w.since = to;
        }
        // At its time to be read, brought there or as far as it goes.
        let at = if *sampled { now } else { at };
        if at > w.since {
            if w.under.stay(at - w.since).is_some() {
                self.wait = None;
                return Told::In(0.0);
            }
            w.since = at;
        }
        // An event at its last instant can have taken it further at once.
        w.under.depth = w.under.depth.max(here);
        w.volts = volts;
        let mut on = w.under;
        let left = on.follow(&[(0.0, on.depth), (1e-9, on.depth + *pace * 1e-9)], f64::INFINITY).unwrap_or(0.0);
        // At the pace it goes, that is the end. It is read on the way there,
        // for the pace may change: no further on than twice as far as it has
        // come from where that last did, so that a fall that levels off is
        // seen to.
        if left <= READ_STEP_S {
            let due = (w.since + left).max(now);
            w.ahead = Ahead::Told { depths: [w.under.depth; LOOKS_S.len()], due };
            return Told::In(due - now);
        }
        let next = w.since + (0.7 * left).min(w.since - *corner).max(READ_STEP_S);
        if next <= now {
            *sampled = true;
            return Told::Sample;
        }
        if !*sampled && *look > now && *look <= next {
            return Told::Same;
        }
        (*look, *sampled) = (next, false);
        Told::ReadAt(next)
    }
}

/// The comparator references `(vLower, vUpper)` above pin 1 (NE555 point 3).
///
/// TI SLFS022K (rev. March 2026), section 4, page 3: CONT "controls comparator
/// thresholds, outputs 2/3 x VCC", THRES resets above CONT and TRIG sets below
/// half of CONT; section 6.2, page 10, draws the three equal resistors from
/// VCC to GND that make both references. Their value, 5 kohm each, is Philips
/// NE/SA/SE555 (31 August 1994), page 347, equivalent schematic, R7 to R9. The
/// compiler stamps that ladder as two resistor records
/// (`src/core/compile/ne555.ts`: 5 kohm pin 8 to pin 5, 10 kohm pin 5 to pin
/// 1), so with anything else on the pin's net (`ic.ctl`) the references are
/// the pin's own solved voltage and half of it. With nothing on it the pin
/// is the ladder's own tap, which the two thirds are exactly: no node moves
/// them but the supply's, and the timing partition keeps its closed form.
pub fn references(ic: &IcRecord, voltages: &[f64], vs: f64) -> (f64, f64) {
    if ic.ctl {
        let v_upper = voltages[ic.logic[CV].node] - voltages[ic.reference()];
        (0.5 * v_upper, v_upper)
    } else {
        ((1.0 / 3.0) * vs, (2.0 / 3.0) * vs)
    }
}

/// Below this overdrive (volts) a comparator beside a wired CTL is not asked
/// to change its mind twice at one instant. A stepped partition publishes an
/// instant's voltages a [`crate::solve::stepped::SEED_H`] step on, so where a
/// timing capacitor and CTL's stand on one another (a power-on with both
/// empty) the flip-flop's own DIS decides, through that picosecond of charge,
/// which is ahead: it would set and reset for ever on microvolts no capacitor
/// moved by. The flip holds, and the next step reads the capacitors
/// themselves. A real chip's comparator offset is a few times this.
///
/// The same resolution holds for as long as CTL's capacitor holds the pin at
/// 0 V ([`unreferenced`]), beside a timing capacitor as empty: the flip-flop
/// keeps the state it has until the pin is this far past
/// ([`overdrive_reach`]).
pub const CTL_RESOLUTION_V: f64 = 1e-3;

/// While a wired CTL stands under this (volts above pin 1), THR resets the
/// chip only from this far above it. At power-on CTL's capacitor holds the
/// pin at 0 V and the timing capacitor's ESR holds THR some millivolts over
/// it (2.5 mV for 1 ohm behind 2 kohm on 5 V). Taken at its word that is a
/// reset; the chip's own DIS then takes the current away and with it the
/// millivolts, which sets it again, at the same instant for as long as the
/// ESR's drop is over half of CTL. No 555 is fast enough to make that pulse,
/// and a counter behind it would count it. Nor could it compare there: the
/// upper comparator's inputs are NPN Darlingtons (Philips NE/SA/SE555, 31
/// August 1994, page 347, Q1 to Q4), which carry nothing with both this near
/// pin 1. TRIG's are PNP and work down to it: they are not held. The value is
/// chosen, not a data sheet's: well under two base-emitter drops, twice the ESR
/// drop it is to stand (a reset takes that off TRIG, and past this TRIG sets
/// under half of CTL: 100 mV, 10 ohm at 10 mA), and passed by 10 nF on CTL in
/// 2 us.
pub const CTL_POWER_ON_V: f64 = 0.2;

/// How far above a wired CTL THR has to stand to reset the chip. `past` for a
/// search whose landing is solved again and moves by about that: CTL has left
/// only that far past [`CTL_POWER_ON_V`].
fn reset_margin(ic: &IcRecord, voltages: &[f64], past: f64) -> f64 {
    if voltages[ic.logic[CV].node] - voltages[ic.reference()] < CTL_POWER_ON_V + past {
        CTL_POWER_ON_V
    } else {
        0.0
    }
}

/// Whether a reset waits for THR to stand [`CTL_POWER_ON_V`] above a CTL
/// that is itself under that.
pub fn reset_waits(ic: &IcRecord, voltages: &[f64]) -> bool {
    let at = |li: usize| voltages[ic.logic[li].node] - voltages[ic.reference()];
    // A search that lands on the margin is past it.
    ic.ctl && voltages[ic.logic[RST].node] - voltages[ic.gnd.node] >= 0.5 && at(THR) - at(CV) < reset_margin(ic, voltages, 0.0) - CROSS_NUDGE_V
}

/// Whether a wired CTL stands on pin 1, its capacitor yet to charge.
pub fn unreferenced(ic: &IcRecord, voltages: &[f64]) -> bool {
    ic.ctl && voltages[ic.logic[CV].node] - voltages[ic.reference()] < CTL_RESOLUTION_V
}

/// How far past its reference a pin `over` past it (volts, on the side that
/// switches its comparator) has yet to be met: one that stands on it never
/// crosses it, and one a power-on held is met at the resolution. `0`, the
/// reference itself, for every other.
pub fn overdrive_reach(over: f64, unreferenced: bool) -> f64 {
    let reach = if unreferenced { CTL_RESOLUTION_V } else { CROSS_NUDGE_V };
    if over > -0.5 * CROSS_NUDGE_V && over < reach - 0.5 * CROSS_NUDGE_V {
        reach
    } else {
        0.0
    }
}

/// Whether the change to `out_high` rests on less than [`CTL_RESOLUTION_V`].
pub fn undecided(ic: &IcRecord, out_high: bool, voltages: &[f64]) -> bool {
    if !ic.ctl {
        return false;
    }
    let at = |li: usize| voltages[ic.logic[li].node] - voltages[ic.reference()];
    if at(RST) < 0.5 {
        return false;
    }
    let (v_lower, v_upper) = references(ic, voltages, 0.0);
    let over = if out_high { v_lower - at(TRIG) } else { at(THR) - v_upper };
    // A search that lands on the resolution ([`overdrive_reach`]) is decided.
    over < CTL_RESOLUTION_V - CROSS_NUDGE_V
}

/// NE555 point 3: the comparators over inputs already relative to pin 1, all
/// strict, first match wins (DI:235-244): RST beats TRIG beats THR beats the
/// held `stored` value. `v_rst` is compared as an absolute volt above pin 1
/// (0.5 V, not a supply fraction); `v_trig`/`v_thr` against the
/// [`references`] `vLower`/`vUpper`.
pub fn resolve(stored: bool, v_rst: f64, v_trig: f64, v_thr: f64, (v_lower, v_upper): (f64, f64)) -> bool {
    if v_rst < 0.5 {
        false
    } else if v_trig < v_lower {
        true
    } else if v_thr > v_upper {
        false
    } else {
        stored
    }
}

/// One evaluation (NE555 points 2-3 and 9): `None` while unpowered (reads,
/// writes and requests nothing, DI:180-181/:236); otherwise the point-3
/// result, written into `state` only when `acting_on_edges` (point 9.1: a
/// frozen settling pass drives the comparator result without touching the
/// latch, so a transient glitch during settling can never set or reset it).
pub fn evaluate(ic: &IcRecord, state: &mut Ne555State, voltages: &[f64], acting_on_edges: bool, hold: PowerHold) -> Option<bool> {
    let v1 = voltages[ic.gnd.node];
    // A held-off 555 is unpowered whatever its supply reads (W1c point 1a).
    let power = ic_power_held(ic, voltages[ic.vcc.node], v1, hold);
    if !power.powered {
        return None;
    }
    let v_rst = voltages[ic.logic[RST].node] - v1;
    let v_ref = voltages[ic.reference()];
    let v_trig = voltages[ic.logic[TRIG].node] - v_ref;
    let v_thr = voltages[ic.logic[THR].node] - v_ref;
    let result = resolve(state.out_high, v_rst, v_trig, v_thr, references(ic, voltages, power.vs));
    if acting_on_edges {
        state.out_high = result;
    }
    Some(result)
}

/// OUT's fraction toward pin 8 (NE555 point 7; DI:196-206): the committed
/// level's Thevenin split, `0` whenever the supply itself has collapsed to
/// `0` (unpowered is a separate, earlier gate — this only guards the
/// division by `vs`).
pub fn out_fraction(high: bool, vs: f64) -> f64 {
    if vs <= 0.0 {
        return 0.0;
    }
    let stage = OutputStage::at(high);
    let drop = (stage.drop_share + stage.drop_v / vs).max(0.0);
    if high { 1.0 - drop } else { drop }
}

/// OUT's Thevenin resistance at its committed level (NE555 point 7).
pub fn output_r_ohm(high: bool) -> f64 {
    OutputStage::at(high).r_ohm
}

/// The `(target node, conductance)` branches a 555 driver stamps from its
/// pin (NE555 point 7): OUT can stamp up to two (pin 3 to pin 8 at `f/r` S,
/// pin 3 to pin 1 at `(1-f)/r` S, `r` the level's resistance: a Thevenin
/// split, so an unloaded pin still draws the idle cross-current between the
/// rails); DIS stamps at most one (pin 7 to pin 1 at `1/10` S
/// while committed LOW; released, stamping nothing, while committed HIGH).
/// `committed` is `driver.committed()`, threaded through explicitly (the
/// orchestrator's locked signature) rather than read off `driver` here, so
/// this stays a plain function of values, like every other export in this
/// module. `power`/`ic` are already known powered by the only caller
/// (`solve::ic_driver_branches`), which gates on `power.powered` before ever
/// reaching here.
pub fn branches(stage: DriverStage, committed: Option<Mode>, power: &IcPower, _driver: &Driver, ic: &IcRecord) -> [Option<(usize, f64)>; 2] {
    match stage {
        DriverStage::Ne555Out => {
            let high = match committed {
                Some(Mode::High) => true,
                Some(Mode::Low) => false,
                // Uncommitted or mid-HIZ: OUT never actually requests HIZ
                // (point 4 only ever requests HIGH/LOW), but a driver that
                // has never committed at all stamps nothing, same as any
                // other IC output (the generic `Logic` stage's identical
                // `_ => None` fallback).
                _ => return [None, None],
            };
            let (f, r) = (out_fraction(high, power.vs), output_r_ohm(high));
            let mut out = [None, None];
            // A sliding chip drives at its duty (ruling R92); 1 otherwise.
            if f > STAMP_EPS {
                out[0] = Some((ic.vcc.node, f / r * power.weight));
            }
            if f < 1.0 - STAMP_EPS {
                out[1] = Some((ic.gnd.node, (1.0 - f) / r * power.weight));
            }
            out
        }
        DriverStage::Ne555Dis => match committed {
            Some(Mode::Low) => [Some((ic.gnd.node, power.weight / DIS_R_OHM)), None],
            // Committed HIGH: released, stamps nothing (DI:216: `!outHigh &&
            // pDis >= 0`). Uncommitted/HIZ: likewise nothing.
            _ => [None, None],
        },
        // Unreachable through `solve::ic_driver_branches` (it only ever
        // dispatches a 555's own two stages here), but total rather than
        // `unreachable!()`: this module promises pure functions with no
        // panics on a value that type-checks.
        DriverStage::Logic | DriverStage::Pullup => [None, None],
    }
}

/// The conductances [`branches`] stamps, as curves in the supply difference
/// (in the same slots, whether or not `STAMP_EPS` stamps them): OUT's `f / r`
/// to pin 8 and `(1 - f) / r` to pin 1, `f` the split [`out_fraction`] holds on
/// the rail under the supply its drop starts at; DIS's constant `1 / 10`.
pub fn branch_curves(stage: DriverStage, committed: Option<Mode>) -> [Option<super::power::SupplyCurve>; 2] {
    use super::power::SupplyCurve;
    // The branch to the rail OUT is not at, and the one to the rail it is at.
    let split = |high: bool| {
        let OutputStage { r_ohm: r, drop_share: share, drop_v: v } = *OutputStage::at(high);
        let curve = |under: f64, over: (f64, f64)| SupplyCurve { kinks: [-v / share, f64::INFINITY], pieces: [(under, 0.0), over, over] };
        (Some(curve(0.0, (share / r, v / r))), Some(curve(1.0 / r, ((1.0 - share) / r, -v / r))))
    };
    match (stage, committed) {
        (DriverStage::Ne555Out, Some(Mode::High)) => {
            let (off, on) = split(true);
            [on, off]
        }
        (DriverStage::Ne555Out, Some(Mode::Low)) => {
            let (off, on) = split(false);
            [off, on]
        }
        (DriverStage::Ne555Dis, Some(Mode::Low)) => [Some(SupplyCurve::constant(1.0 / DIS_R_OHM)), None],
        _ => [None, None],
    }
}

/// The current delivered out of pin 3 (NE555 point 8; DI:252-273): the same
/// Thevenin split as [`branches`], but reported unconditionally (classic
/// publishes the formula even when nothing was actually stamped, node 0
/// included — E, question 4) rather than gated on the `STAMP_EPS` guard that
/// decides whether a branch is worth stamping at all.
pub fn element_current(high: bool, vs: f64, v_out: f64, v_gnd: f64, v_vcc: f64) -> f64 {
    let f = out_fraction(high, vs);
    let r = output_r_ohm(high);
    let g_hi = f / r;
    let g_lo = (1.0 - f) / r;
    -(g_lo * (v_out - v_gnd) + g_hi * (v_out - v_vcc))
}

/// Whether `ic`'s TRIG and THR need watching only the way that switches it,
/// TRIG falling and THR rising: they share a node, and RST is wired to a
/// supply pin. The node goes back over the reference it switched on once DIS
/// has turned it round. A read that finds it still past that one, as last
/// published, gives the output it already has; only a reset in between could
/// make it another (NE555 point 5, "Echo crossings").
pub fn one_way(ic: &IcRecord) -> bool {
    let rst = ic.logic[RST].node;
    ic.logic[TRIG].node == ic.logic[THR].node && (rst == ic.vcc.node || rst == ic.gnd.node)
}

/// The crossing thresholds for one read pin, both directions (NE555 point
/// 5): pin 2 (TRIG) at `V(1) + vLower`, pin 6 (THR) at `V(1) + vUpper`, pin 4
/// (RST) at `V(1) + 0.5`; empty for any other logic index (OUT/DIS/CV are
/// never watched). `v_vcc`/`v_gnd` are read fresh by the caller from the
/// live, published array at every re-aim (this function does no lookups of
/// its own), so a threshold always follows the live supply, whatever the
/// power state (point 5: "whatever the power state").
pub fn watch_thresholds(logic_index: usize, v_vcc: f64, v_gnd: f64) -> Vec<Threshold> {
    let vs = (v_vcc - v_gnd).max(0.0);
    let value = match logic_index {
        TRIG => v_gnd + (1.0 / 3.0) * vs,
        THR => v_gnd + (2.0 / 3.0) * vs,
        RST => v_gnd + 0.5,
        _ => return Vec::new(),
    };
    both(value)
}

/// [`watch_thresholds`] of `ic` at `voltages`, for a read pin of a 555 whose
/// CTL is wired as well as bare: TRIG and THR then stand against the pin
/// itself. THR has a third, where a reset that waits
/// ([`CTL_POWER_ON_V`]) is due: that far above CTL while CTL is under it, and
/// CTL again once it is not, so CTL's leaving is a crossing too. A bare 555's
/// are the supply's, bit for bit. `held` for a search
/// over a whole closed-form curve, which has to meet a power-on's held pin
/// ([`CTL_RESOLUTION_V`]); a partition in small steps reads its 555 again at
/// every one. `past` as for [`reset_margin`].
pub fn pin_thresholds(ic: &IcRecord, logic_index: usize, voltages: &[f64], held: bool, past: f64) -> Vec<Threshold> {
    let v_gnd = voltages[ic.reference()];
    match control_share(ic, logic_index) {
        Some(share) => {
            let mut at = both(v_gnd + share * (voltages[ic.logic[CV].node] - v_gnd));
            // THR switches past the reference, TRIG below its half.
            let (t, side) = if share == 1.0 { (&mut at[0], 1.0) } else { (&mut at[1], -1.0) };
            let over = side * (voltages[ic.logic[logic_index].node] - t.value);
            let reference = t.value;
            t.value += side * overdrive_reach(over, held && unreferenced(ic, voltages));
            if share == 1.0 {
                let margin = reset_margin(ic, voltages, past);
                at.push(Threshold { value: reference + margin + if margin > 0.0 { past } else { 0.0 }, rising: true });
            }
            at
        }
        None => watch_thresholds(logic_index, voltages[ic.vcc.node], voltages[ic.gnd.node]),
    }
}

/// How much of CTL's voltage above pin 1 a read pin stands against: all of it
/// for THR, half for TRIG; `None` for RST, and on a 555 whose CTL is bare.
pub fn control_share(ic: &IcRecord, logic_index: usize) -> Option<f64> {
    match logic_index {
        THR if ic.ctl => Some(1.0),
        TRIG if ic.ctl => Some(0.5),
        _ => None,
    }
}

/// Where a wired CTL crosses [`CTL_POWER_ON_V`], `past` it on the way up as
/// for [`reset_margin`].
pub fn power_on_thresholds(v_gnd: f64, past: f64) -> Vec<Threshold> {
    let mut at = both(v_gnd + CTL_POWER_ON_V);
    at.iter_mut().filter(|t| t.rising).for_each(|t| t.value += past);
    at
}

/// Where a wired CTL itself crosses the comparator of `against` (TRIG or
/// THR), that pin standing still: the reference climbing past the pin flips
/// the comparator as the pin falling past the reference does. And where
/// it leaves pin 1 or comes there ([`unreferenced`]): RST's release may read
/// the chip at any time after, and reads CTL as it was at its last crossing.
/// For THR also where it crosses [`CTL_POWER_ON_V`], and where it falls to
/// that far under the pin: what a reset waits for.
pub fn control_thresholds(ic: &IcRecord, against: usize, voltages: &[f64]) -> Vec<Threshold> {
    let v_gnd = voltages[ic.reference()];
    control_share(ic, against).map_or(Vec::new(), |share| {
        let pin = voltages[ic.logic[against].node];
        let mut at = both(v_gnd + (pin - v_gnd) / share);
        at.extend(both(v_gnd + CTL_RESOLUTION_V));
        // Where a change held on less than the resolution is decided.
        let side = if share == 1.0 { -1.0 } else { 1.0 };
        at.push(Threshold { value: v_gnd + (pin - v_gnd + side * CTL_RESOLUTION_V) / share, rising: side > 0.0 });
        if share == 1.0 {
            at.extend(power_on_thresholds(v_gnd, 0.0));
            at.push(Threshold { value: pin - CTL_POWER_ON_V, rising: false });
        }
        at
    })
}

fn both(value: f64) -> Vec<Threshold> {
    vec![Threshold { value, rising: true }, Threshold { value, rising: false }]
}

/// The nodes whose voltages set the thresholds of read pin `logic_index`.
/// For a wired CTL ([`crate::partition::is_watched_read_pin`]) they are the
/// pins it is compared with.
pub fn threshold_nodes(ic: &IcRecord, logic_index: usize) -> impl Iterator<Item = usize> {
    let (vcc, gnd, pin) = (ic.vcc.node, ic.gnd.node, |i: usize| Some(ic.logic[i].node));
    let nodes = match logic_index {
        CV if ic.ctl => [Some(ic.reference()), pin(TRIG), pin(THR)],
        TRIG | THR if ic.ctl => [Some(ic.reference()), pin(CV), None],
        _ => [Some(vcc), Some(gnd), None],
    };
    nodes.into_iter().flatten()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The references of a bare 5 V 555.
    const THIRDS: (f64, f64) = ((1.0 / 3.0) * 5.0, (2.0 / 3.0) * 5.0);
    use crate::digital::power::ic_power;
    use crate::digital::IcPin;
    use crate::engine::Engine;
    use crate::kinds::{self, ic_param};
    use crate::partition::{self, PartitionKind};
    use crate::program::{Device, Options, PinRecord, Program, PIN_FLAG_OPEN};

    // ======================================================================
    // Pure-function tests (draft section D, E1 items 1-2). No `Engine`
    // needed: `resolve`/`out_fraction`/`element_current` are plain functions
    // of already-relative voltages.
    // ======================================================================

    // ---- item 1: resolve's truth table -----------------------------------

    #[test]
    fn resolve_rst_wins_over_trig_and_thr() {
        // vTrig well below vLower (would SET) and vThr well above vUpper
        // (would RESET) simultaneously -- RST still wins (point 3, branch 1).
        assert!(!resolve(true, 0.4, 0.0, 10.0, THIRDS));
        assert!(!resolve(false, 0.0, 0.0, 10.0, THIRDS));
    }

    #[test]
    fn resolve_set_beats_reset_when_both_comparators_are_true() {
        // vTrig < vLower (1.667) AND vThr > vUpper (3.333): SET must win
        // (DI:235-244, the monostable-hold tie-break), whatever `stored` is.
        assert!(resolve(false, 5.0, 0.0, 10.0, THIRDS));
        assert!(resolve(true, 5.0, 0.0, 10.0, THIRDS));
    }

    #[test]
    fn resolve_thr_resets_when_trig_alone_does_not_set() {
        assert!(!resolve(true, 5.0, 5.0, 10.0, THIRDS));
        assert!(!resolve(false, 5.0, 5.0, 10.0, THIRDS));
    }

    #[test]
    fn resolve_holds_the_stored_value_between_the_thresholds() {
        assert!(resolve(true, 5.0, 2.5, 2.5, THIRDS));
        assert!(!resolve(false, 5.0, 2.5, 2.5, THIRDS));
    }

    #[test]
    fn resolve_is_strict_a_node_exactly_on_a_threshold_changes_nothing() {
        // Written the way classic writes them, `(1/3) * vs`, so the node lands
        // on the threshold bit for bit (`5.0 / 3.0` differs in the last ulp).
        let v_lower = (1.0 / 3.0) * 5.0;
        let v_upper = (2.0 / 3.0) * 5.0;
        assert!(resolve(true, 5.0, v_lower, v_upper, THIRDS), "exactly AT vLower/vUpper: neither comparator is strictly true, so the stored HIGH holds");
        assert!(!resolve(false, 5.0, v_lower, v_upper, THIRDS), "...and the stored LOW holds too");
        assert!(resolve(true, 0.5, v_lower, 0.0, THIRDS), "vRst exactly 0.5 is NOT < 0.5, so it does not reset");
    }

    #[test]
    fn evaluate_thresholds_follow_pin1_not_an_absolute_ground() {
        // Every comparator input is V(pin) - V(1) (NE555 point 2), never an
        // absolute node voltage: shifting pin 1 (and every other node with
        // it) by a constant must not change the comparator result.
        let ic = test_ic();
        let mut state_a = Ne555State { out_high: false, wait: None };
        // vS = 5, vLower = 1.667 (relative to pin 1 = 0V here). TRIG at 1.5V
        // is below vLower: SET.
        let voltages_a = [0.0, 5.0, 1.5, 0.0, 5.0, 0.0, 0.0, 0.0];
        let out_a = evaluate(&ic, &mut state_a, &voltages_a, true, PowerHold::FREE).unwrap();
        assert!(out_a, "TRIG 1.5V < vLower 1.667V (pin1=0V): SET");

        let mut state_b = Ne555State { out_high: false, wait: None };
        // Pin 1 (gnd) shifted to +1V, and every node with it: every voltage
        // RELATIVE to pin 1 is identical, so the verdict must be identical.
        let voltages_b = [1.0, 6.0, 2.5, 0.0, 6.0, 0.0, 1.0, 0.0];
        let out_b = evaluate(&ic, &mut state_b, &voltages_b, true, PowerHold::FREE).unwrap();
        assert_eq!(out_a, out_b, "shifting pin 1 (and every node with it) by +1V must not change the comparator result");
    }

    #[test]
    fn evaluate_ignores_the_cv_node_of_a_bare_ctl() {
        let ic = test_ic();
        let mut state_a = Ne555State { out_high: true, wait: None };
        let mut state_b = Ne555State { out_high: true, wait: None };
        let mut va = [0.0, 5.0, 5.0, 0.0, 5.0, 0.0, 5.0, 0.0];
        let mut vb = va;
        va[CV] = 0.0;
        vb[CV] = 123.456; // CV (pin 5) at an arbitrary voltage.
        let out_a = evaluate(&ic, &mut state_a, &va, true, PowerHold::FREE);
        let out_b = evaluate(&ic, &mut state_b, &vb, true, PowerHold::FREE);
        assert_eq!(out_a, out_b, "a bare CTL is the ladder's own tap, never read (NE555 point 2)");
    }

    #[test]
    fn evaluate_none_while_unpowered_and_holds_the_latch_untouched() {
        let ic = test_ic();
        let mut state = Ne555State { out_high: true, wait: None };
        // vS well under the 2.0*0.9 = 1.8V floor: unpowered.
        let voltages = [0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0];
        assert_eq!(evaluate(&ic, &mut state, &voltages, true, PowerHold::FREE), None);
        assert!(state.out_high, "an unpowered evaluation reads, writes and requests nothing: the latch is untouched");
    }

    #[test]
    fn evaluate_a_frozen_pass_drives_the_result_without_writing_the_latch() {
        // Point 9.1: TRIG well below vLower would SET, but with
        // acting_on_edges = false the RESULT is still the live comparator
        // verdict (what a frozen settling pass requests OUT/DIS from) -- only
        // the STORED latch must stay untouched.
        let ic = test_ic();
        let mut state = Ne555State { out_high: false, wait: None };
        let voltages = [0.0, 5.0, 0.0, 5.0, 5.0, 0.0, 0.0, 0.0];
        let result = evaluate(&ic, &mut state, &voltages, false, PowerHold::FREE).unwrap();
        assert!(result, "the frozen pass's own requested result reflects the live comparators");
        assert!(!state.out_high, "...but the stored latch must not have been written");
    }

    // ---- item 2: the output stage, loaded and unloaded (the probe's own
    // values) --------------------------------------------------------------

    /// OUT's voltage above pin 1 and what pin 8 takes, the 15 k divider on
    /// CTL included, with `load` amperes drawn out of the pin.
    fn stage_at(high: bool, vs: f64, load: f64) -> (f64, f64) {
        let ic = test_ic();
        let committed = Some(if high { Mode::High } else { Mode::Low });
        let out = branches(DriverStage::Ne555Out, committed, &ic_power(&ic, vs, 0.0), &Driver::new_ic_output(3, 1, 0, 0, false), &ic);
        let (mut g, mut i, mut up) = (0.0, -load, 0.0);
        for (node, c) in out.into_iter().flatten() {
            g += c;
            if node == ic.vcc.node {
                i += c * vs;
                up = c;
            }
        }
        let v = i / g;
        assert!((element_current(high, vs, v, 0.0, vs) - load).abs() < 1e-14, "pin 3 reports its load");
        (v, up * (vs - v) + vs / 15e3)
    }

    /// TI SLFS022I section 7.4, "Supply current", "Output low, No load" and
    /// "Output high, No load", typical; figure 5 is the straight line between.
    #[test]
    fn an_unloaded_555_draws_the_datasheets_supply_current() {
        for (high, vs, ma) in [(false, 5.0, 3.0), (false, 10.0, 6.5), (false, 15.0, 10.0), (true, 5.0, 2.0), (true, 15.0, 9.0)] {
            let i = stage_at(high, vs, 0.0).1 * 1e3;
            assert!((i - ma).abs() < 0.01, "high {high} at {vs} V: {i} mA, TI {ma}");
        }
    }

    /// The same section's "Low-level output voltage" and "High-level output
    /// voltage", typical, and how far the one resistance is from each row.
    #[test]
    fn a_loaded_output_is_near_the_datasheets_voltage() {
        for (high, vs, ma, v, within) in [
            (false, 15.0, 10.0, 0.1, 0.04),
            (false, 15.0, 50.0, 0.4, 0.02),
            (false, 5.0, 5.0, 0.1, 0.05),
            (false, 5.0, 8.0, 0.15, 0.08),
            (true, 15.0, 100.0, 13.3, 0.5),
            (true, 5.0, 100.0, 3.3, 0.35),
        ] {
            let out = stage_at(high, vs, if high { ma } else { -ma } * 1e-3).0;
            assert!((out - v).abs() < within, "high {high} at {vs} V and {ma} mA: {out} V, TI {v}");
        }
    }

    #[test]
    fn the_branch_curves_are_the_conductances_branches_stamps() {
        // The curvature band reads the OUT and DIS conductances' derivatives
        // off these curves: slot for slot they are what `branches` stamps,
        // across the supply its drop starts at.
        let ic = test_ic();
        let drv = Driver::new_ic_output(3, 1, 0, 0, false);
        for stage in [DriverStage::Ne555Out, DriverStage::Ne555Dis] {
            for committed in [Some(Mode::High), Some(Mode::Low), None] {
                let curves = branch_curves(stage, committed);
                for k in 1..=2000 {
                    let vs = 0.01 * k as f64;
                    let power = ic_power(&ic, vs, 0.0);
                    for (slot, (stamped, curve)) in branches(stage, committed, &power, &drv, &ic).into_iter().zip(curves).enumerate() {
                        match (stamped, curve) {
                            (Some((_, g)), Some(c)) => assert!((c.derivs(vs)[0] - g).abs() <= 1e-15, "{stage:?} {committed:?} slot {slot} at {vs}: {} against {g}", c.derivs(vs)[0]),
                            (None, _) => {}
                            (Some(_), None) => panic!("{stage:?} {committed:?} slot {slot} at {vs}: stamped with no curve"),
                        }
                    }
                }
            }
        }
    }

    /// A bare `IcRecord` for the pure `evaluate`/`resolve` tests above: pins
    /// in the NE555 record's own order (`1`=gnd=node 0, `8`=vcc=node 1, then
    /// `2 3 4 5 6 7` = TRIG OUT RST CV THR DIS = nodes 2..7), no catalog
    /// window (2.0-18.0 V).
    fn test_ic() -> IcRecord {
        let p = |node: usize| IcPin { node, open: false, open_high: false, open_hash: 0, dead_hash: 0, floating_input: false, open_collector: false };
        IcRecord {
            kind: kinds::NE555,
            vcc: p(1),
            gnd: p(0),
            logic: vec![p(2), p(3), p(4), p(5), p(6), p(7)],
            vcc_min: 2.0,
            vcc_max: 18.0,
            ttl: false,
            cmos_ratio: false,
            plain: true,
            vil: None,
            vih: None,
            schmitt: None,
            nominal: 5.0,
            io_max: None,
            delay: 0.0,
            slot_base: 0,
            delays: Vec::new(),
            extra: Vec::new(),
            ctl: false,
            sense: None,
        }
    }

    // ======================================================================
    // Engine tests (draft section D, E1 items 3-13): hand-built `Program`s
    // through the real `Engine`, no TS compiler involved.
    // ======================================================================

    fn pin(node: usize) -> PinRecord {
        PinRecord { node, flags: 0, open_hash: 0, dead_hash: 0 }
    }

    fn open_pin(node: usize) -> PinRecord {
        PinRecord { node, flags: PIN_FLAG_OPEN, open_hash: 0, dead_hash: 0 }
    }

    /// The 13 IC params for a hand-built `ne555` device: no catalog window
    /// (2.0-18.0 V, matching the draft's fixtures, "no catalogUid"); params
    /// 7-9/11/12 stay at their zero default (the reader's own rule).
    fn ne555_params() -> Vec<f64> {
        let mut p = vec![0.0; ic_param::COUNT];
        p[ic_param::VCC_MIN] = 2.0;
        p[ic_param::VCC_MAX] = 18.0;
        p[ic_param::NOMINAL] = 5.0;
        p
    }

    /// An `ne555` device: pins in the record's own order (`8 1 2 3 4 5 6 7`),
    /// `logic` already in TRIG/OUT/RST/CV/THR/DIS order.
    fn ne555_dev(ci: usize, vcc: usize, gnd: usize, logic: [PinRecord; 6], slot_base: usize) -> Device {
        let mut pins = vec![pin(vcc), pin(gnd)];
        pins.extend(logic);
        Device { kind: kinds::NE555, component_index: ci, pins, params: ne555_params(), blob: vec![slot_base as f64, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0] }
    }

    fn source(ci: usize, pos: usize, neg: usize, v: f64) -> Device {
        Device { kind: kinds::VOLTAGE_SOURCE, component_index: ci, pins: vec![pin(pos), pin(neg)], params: vec![v], blob: vec![] }
    }

    fn resistor(ci: usize, a: usize, b: usize, r: f64) -> Device {
        Device { kind: kinds::RESISTOR, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![r], blob: vec![] }
    }

    fn capacitor(ci: usize, a: usize, b: usize, c: f64) -> Device {
        Device { kind: kinds::CAPACITOR, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![c, 0.0, 0.0], blob: vec![] }
    }

    fn switch_dev(ci: usize, a: usize, b: usize, closed: f64) -> Device {
        Device { kind: kinds::SWITCH, component_index: ci, pins: vec![pin(a), pin(b)], params: vec![closed], blob: vec![] }
    }

    fn program(node_count: usize, digital_slot_count: usize, devices: Vec<Device>) -> Program {
        Program { carry: Vec::new(), node_count, options: Options::default(), digital_slot_count, channel_slot_count: 0, devices }
    }

    /// Flat `(t, value)` pairs for every recorded change on digital slot 0,
    /// in trace order.
    fn slot0_trace(engine: &Engine) -> Vec<(f64, f64)> {
        engine.trace().chunks_exact(3).filter(|c| c[1] as usize == 0).map(|c| (c[0], c[2])).collect()
    }

    // ---- CTL (NE555 point 14) --------------------------------------------

    /// [`test_ic`] with something on pin 5's net.
    fn wired_ic() -> IcRecord {
        IcRecord { ctl: true, ..test_ic() }
    }

    /// Node voltages in [`test_ic`]'s order: pins `1 8 2 3 4 5 6 7`.
    fn volts(v1: f64, v8: f64, trig: f64, rst: f64, cv: f64, thr: f64) -> [f64; 8] {
        [v1, v8, trig, 0.0, rst, cv, thr, 0.0]
    }

    #[test]
    fn a_wired_ctl_is_the_upper_reference_and_half_of_it_the_lower() {
        let v = volts(1.0, 6.0, 0.0, 6.0, 3.0, 0.0);
        assert_eq!(references(&wired_ic(), &v, 5.0), (1.0, 2.0), "both above pin 1, whatever the supply");
        assert_eq!(references(&test_ic(), &v, 5.0), THIRDS, "a bare CTL reads the supply's thirds");
    }

    #[test]
    fn a_wired_ctl_moves_where_the_latch_sets_and_resets() {
        let ic = wired_ic();
        let at = |stored: bool, trig: f64, thr: f64| {
            let mut s = Ne555State { out_high: stored, wait: None };
            evaluate(&ic, &mut s, &volts(0.0, 5.0, trig, 5.0, 2.0, thr), true, PowerHold::FREE).unwrap()
        };
        assert!(!at(true, 1.5, 2.1), "THR above CTL's 2 V resets, under the bare 3.33 V");
        assert!(at(true, 1.5, 1.9), "THR below it holds");
        assert!(at(false, 0.9, 0.9), "TRIG below 1 V sets");
        assert!(!at(false, 1.1, 1.1), "TRIG at 1.1 V does not, under the bare 1.67 V");
    }

    #[test]
    fn pin_and_control_thresholds_are_the_same_crossing_from_either_side() {
        let ic = wired_ic();
        let v = volts(1.0, 6.0, 1.7, 6.0, 3.4, 2.9);
        for against in [TRIG, THR] {
            // Put CTL where `control_thresholds` says it meets the pin: the
            // pin's own threshold is then where the pin stands.
            let mut met = v;
            met[ic.logic[CV].node] = control_thresholds(&ic, against, &v)[0].value;
            let (lower, upper) = references(&ic, &met, 5.0);
            let want = 1.0 + if against == THR { upper } else { lower };
            assert!((want - v[ic.logic[against].node]).abs() < 1e-15, "pin {against}: {want}");
            assert!((pin_thresholds(&ic, against, &v, false, 0.0)[0].value - (1.0 + if against == THR { 2.4 } else { 1.2 })).abs() < 1e-15);
        }
        assert!(control_thresholds(&ic, RST, &v).is_empty(), "RST has its own 0.5 V reference");
        assert!(control_thresholds(&test_ic(), THR, &v).is_empty());
        for li in [TRIG, THR, RST] {
            let bare = pin_thresholds(&test_ic(), li, &v, true, 0.0);
            let supply = watch_thresholds(li, v[1], v[0]);
            assert!(bare.iter().zip(&supply).all(|(a, b)| a.value.to_bits() == b.value.to_bits() && a.rising == b.rising), "a bare 555 keeps the supply's thresholds");
        }
    }

    #[test]
    fn threshold_nodes_are_what_each_pin_is_compared_with() {
        let nodes = |ic: &IcRecord, li: usize| threshold_nodes(ic, li).collect::<Vec<_>>();
        let (bare, wired) = (test_ic(), wired_ic());
        assert_eq!([nodes(&bare, TRIG), nodes(&bare, THR), nodes(&bare, RST)], [vec![1, 0], vec![1, 0], vec![1, 0]]);
        assert_eq!([nodes(&wired, TRIG), nodes(&wired, THR), nodes(&wired, RST)], [vec![0, 5], vec![0, 5], vec![1, 0]]);
        assert_eq!(nodes(&wired, CV), vec![0, 2, 6]);
    }

    #[test]
    fn a_change_under_the_resolution_is_undecided_and_rst_never_is() {
        let ic = wired_ic();
        // CTL 2 V: the references are 2 V and 1 V.
        assert!(undecided(&ic, false, &volts(0.0, 5.0, 2.0, 5.0, 2.0, 2.0 + 0.5e-3)), "THR half a millivolt past");
        assert!(!undecided(&ic, false, &volts(0.0, 5.0, 2.0, 5.0, 2.0, 2.0 + 2e-3)));
        assert!(undecided(&ic, true, &volts(0.0, 5.0, 1.0 - 0.5e-3, 5.0, 2.0, 0.0)), "TRIG half a millivolt under");
        assert!(!undecided(&ic, true, &volts(0.0, 5.0, 1.0 - 2e-3, 5.0, 2.0, 0.0)));
        assert!(!undecided(&ic, false, &volts(0.0, 5.0, 2.0, 0.2, 2.0, 2.0)), "a reset pulled low is a reset");
        assert!(!undecided(&test_ic(), false, &volts(0.0, 5.0, 2.0, 5.0, 2.0, 2.0)), "a bare CTL never holds a flip");
    }

    #[test]
    fn a_reset_waits_for_the_margin_while_ctl_is_near_pin_1() {
        let ic = wired_ic();
        let waits = |cv: f64, thr: f64| reset_waits(&ic, &volts(1.0, 6.0, 1.0, 6.0, 1.0 + cv, 1.0 + thr));
        assert!(waits(0.0, 2.5e-3) && waits(0.1, 0.25));
        assert!(!waits(0.1, 0.31));
        assert!(!waits(0.0, 0.21));
        assert!(!waits(0.21, 0.211), "CTL has left");
        assert!(!reset_waits(&ic, &volts(1.0, 6.0, 1.0, 1.2, 1.0, 1.0)), "a reset pulled low is a reset");
        assert!(!reset_waits(&test_ic(), &volts(1.0, 6.0, 1.0, 6.0, 1.0, 1.0)), "a bare CTL never waits");
        // Where each pin finds it: THR at the margin, CTL where it leaves and where it falls that far under THR.
        let v = volts(1.0, 6.0, 1.0, 6.0, 1.1, 1.25);
        assert!(pin_thresholds(&ic, THR, &v, true, 0.0).iter().any(|t| t.rising && (t.value - 1.3).abs() < 1e-12));
        let at = control_thresholds(&ic, THR, &v);
        for (value, rising) in [(1.2, true), (1.2, false), (1.05, false), (1.001, true), (1.001, false)] {
            assert!(at.iter().any(|t| t.rising == rising && (t.value - value).abs() < 1e-12), "{value} {rising}");
        }
        assert!(control_thresholds(&ic, TRIG, &v).iter().all(|t| (t.value - 1.2).abs() > 1e-3), "a set does not wait");
    }

    #[test]
    fn a_pin_standing_on_its_reference_is_met_past_it() {
        let n = CROSS_NUDGE_V;
        assert_eq!(overdrive_reach(0.0, false), n);
        assert_eq!(overdrive_reach(n, false), 0.0, "already met");
        assert_eq!(overdrive_reach(-n, false), 0.0, "yet to reach it");
        assert_eq!(overdrive_reach(0.0, true), CTL_RESOLUTION_V, "a power-on's held pin is met at the resolution");
        assert_eq!(overdrive_reach(0.5 * CTL_RESOLUTION_V, true), CTL_RESOLUTION_V);
        assert_eq!(overdrive_reach(CTL_RESOLUTION_V, true), 0.0);
        assert!(unreferenced(&wired_ic(), &volts(1.0, 6.0, 1.0, 6.0, 1.0, 1.0)));
        assert!(!unreferenced(&wired_ic(), &volts(1.0, 6.0, 1.0, 6.0, 1.1, 1.0)));
        assert!(!unreferenced(&test_ic(), &volts(1.0, 6.0, 1.0, 6.0, 1.0, 1.0)));
    }

    /// The textbook astable (RA = RB = 1 kohm, 1 uF, 5 V) with the divider
    /// the compiler stamps on node 5 and `extra` beside it.
    fn wired_astable(extra: Vec<Device>) -> Program {
        let mut p = astable_program(1000.0, 1000.0, 1e-6, false);
        p.node_count = 6;
        let mut u = ne555_dev(5, 1, 0, [pin(3), pin(4), pin(1), pin(5), pin(3), pin(2)], 0);
        u.blob[1 + CV] = kinds::PIN_CONTROL_WIRED as f64;
        p.devices[5] = u;
        p.devices.extend([resistor(6, 1, 5, 5000.0), resistor(7, 5, 0, 10_000.0)]);
        p.devices.extend(extra);
        p
    }

    /// The last whole period's `(high, low)`, and the closed form's with THR
    /// at `up`: the capacitor charges through 2 kohm toward 5 V and falls
    /// through RB and DIS's divider.
    fn halves(p: &Program, up: f64) -> ((f64, f64), (f64, f64)) {
        let mut engine = Engine::load(p).unwrap();
        engine.trace_enable(true);
        engine.advance(0.02).unwrap();
        let t: Vec<(f64, f64)> = slot0_trace(&engine);
        let last = t.iter().rposition(|&(_, v)| v == 1.0).unwrap();
        let (rise, fall, prev) = (t[last].0, t[last - 1].0, t[last - 2].0);
        let to = 5.0 * 10.0 / 1010.0;
        let r_low = 1000.0 + 1000.0 * 10.0 / 1010.0;
        // The slot turns with the latch, at each crossing; OUT and DIS follow
        // a delay later. Until then the capacitor goes on along the last
        // phase's exponential, past the threshold, and from there it turns.
        let set = ne555_set_delay(0.5 * up, to, r_low * 1e-6, 5.0);
        let from_high = 5.0 - (5.0 - up) * (-500e-9 / 2000e-6_f64).exp();
        let from_low = to + (0.5 * up - to) * (-set / (r_low * 1e-6_f64)).exp();
        ((fall - prev, rise - fall), (2000.0 * 1e-6 * ((5.0 - from_low) / (5.0 - up)).ln() + set, r_low * 1e-6 * ((from_high - to) / (0.5 * up - to)).ln() + 500e-9))
    }

    #[test]
    fn a_wired_ctls_astable_runs_on_its_own_references() {
        for (name, extra, up) in [
            ("10 nF to ground", vec![capacitor(8, 5, 0, 10e-9)], 10.0 / 3.0),
            ("10 kohm to ground", vec![resistor(8, 5, 0, 10_000.0)], 2.5),
            ("10 kohm to the supply", vec![resistor(8, 5, 1, 10_000.0)], 3.75),
        ] {
            let ((high, low), (want_high, want_low)) = halves(&wired_astable(extra), up);
            assert!(((high - want_high) / want_high).abs() < 1e-7, "{name}: high {high} against {want_high}");
            assert!(((low - want_low) / want_low).abs() < 1e-7, "{name}: low {low} against {want_low}");
        }
    }

    #[test]
    fn a_bypassed_ctl_keeps_both_capacitors_closed_form() {
        let pb = partition::build(&wired_astable(vec![capacitor(8, 5, 0, 10e-9)])).unwrap();
        let at = |node: usize| pb.local_index[node].expect("a free node").0;
        assert_ne!(at(3), at(5), "the two capacitors stand apart: the comparator draws nothing");
        assert_eq!(pb.kinds[at(3)], PartitionKind::ClosedForm, "the timing capacitor");
        assert_eq!(pb.kinds[at(5)], PartitionKind::ClosedForm, "CTL's");
    }

    /// A 1 kHz `signal_gen` sine of 0.7 V about 3.2 V, ideal.
    fn sine_gen(ci: usize, pos: usize) -> Device {
        use crate::kinds::signal_gen_param as sg;
        let mut params = vec![0.0; kinds::shape(kinds::SIGNAL_GEN).unwrap().params];
        params[sg::ENABLED] = 1.0;
        params[sg::WAVEFORM] = sg::SHAPE_SINE as f64;
        params[sg::AMPLITUDE] = 0.7;
        params[sg::OFFSET] = 3.2;
        params[sg::FREQUENCY] = 1000.0;
        Device { kind: kinds::SIGNAL_GEN, component_index: ci, pins: vec![pin(pos), pin(0)], params, blob: vec![0.0] }
    }

    #[test]
    fn a_source_on_ctl_is_read_through_a_tap_beside_the_timing_capacitor() {
        let p = wired_astable(vec![sine_gen(8, 5)]);
        let tapped = partition::expand_control_taps(&p).unwrap().expect("CTL's net is the generator's");
        assert_eq!((tapped.node_count, tapped.devices.len()), (p.node_count + 1, p.devices.len() + 1), "one node and one resistor, after everything else");
        let tap = p.node_count;
        assert_eq!(tapped.devices[5].pins[2 + CV].node, tap);
        assert_eq!(tapped.devices[6].pins[1].node, 5, "the divider stays on the net itself");
        assert_eq!([tapped.devices[5].pins[2 + THR].node, tapped.devices[5].pins[2 + TRIG].node], [3, 3], "a pin no source fixes keeps its node");
        let pb = partition::build(&tapped).unwrap();
        let part = |node: usize| pb.local_index[node].expect("free").0;
        assert_eq!(part(tap), part(3), "both inputs of the comparator in one partition");
        assert!(pb.control_signal[part(3)]);
        assert_eq!(pb.kinds[part(3)], PartitionKind::Stepped);
        let e = Engine::load(&p).unwrap();
        assert_eq!((e.voltages().len(), e.currents().len()), (p.node_count, p.devices.len()), "the caller sees its own program");
    }

    #[test]
    fn steady_inputs_and_a_moving_pin_1_are_tapped_into_the_same_partition() {
        // TRIG and THR on the 5 V source's node, pin 1 and CTL each on a generator.
        let mut p = wired_astable(vec![sine_gen(8, 5)]);
        p.node_count += 1;
        let ground = p.node_count - 1;
        let mut triangle = sine_gen(9, ground);
        triangle.params[crate::kinds::signal_gen_param::WAVEFORM] = crate::kinds::signal_gen_param::SHAPE_TRIANGLE as f64;
        p.devices.push(triangle);
        let vcc = p.devices[5].pins[0].node;
        p.devices[5].pins[1].node = ground;
        p.devices[5].pins[2 + TRIG].node = vcc;
        p.devices[5].pins[2 + THR].node = vcc;
        let tapped = partition::expand_control_taps(&p).unwrap().expect("a generator beside a wired CTL");
        assert_eq!(tapped.node_count, p.node_count + 3, "one tap for the two on one net, one for CTL, one for pin 1");
        let ic = crate::digital::IcRecord::from_device(&tapped.devices[5]);
        assert_eq!((ic.logic.len(), ic.gnd.node), (6, ground), "pin 1 keeps its own node for its current");
        assert_eq!(ic.logic[TRIG].node, ic.logic[THR].node);
        assert!(ic.sense.is_some_and(|node| node >= p.node_count) && ic.reference() == ic.sense.unwrap());
        assert_eq!(crate::digital::IcRecord::from_device(&p.devices[5]).reference(), ground);
        let pb = partition::build(&tapped).unwrap();
        let part = |node: usize| pb.local_index[node].expect("free").0;
        assert_eq!([part(ic.logic[TRIG].node), part(ic.reference())], [part(ic.logic[CV].node); 2]);
        assert!(pb.control_signal[part(ic.reference())]);
    }

    #[test]
    fn no_other_program_is_tapped_or_joined() {
        // A generator beside a bare CTL, and a wired CTL with no generator.
        let mut bare = astable_program(1000.0, 1000.0, 1e-6, false);
        bare.node_count = 6;
        bare.devices.extend([sine_gen(6, 5), resistor(7, 5, 0, 1000.0)]);
        for p in [bare, wired_astable(vec![capacitor(8, 5, 0, 10e-9)])] {
            assert!(partition::expand_control_taps(&p).unwrap().is_none());
            let pb = partition::build(&p).unwrap();
            assert!(!pb.control_signal.contains(&true));
            assert_eq!(pb.kinds[pb.local_index[3].unwrap().0], PartitionKind::ClosedForm);
        }
    }

    // ---- item 3: KCL on the idle-draw benchmark circuit -------------------

    #[test]
    fn kcl_idle_draw_benchmark_matches_the_physics_reference() {
        // 0=gnd, 1=vcc(5V fixed), 2=out(1k load), 3=dis(isolated).
        // TRIG on GND (SETs), RST on VCC (never resets), THR/CV on GND.
        let p = program(4, 1, vec![
            source(0, 1, 0, 5.0),
            resistor(1, 2, 0, 1000.0),
            ne555_dev(2, 1, 0, [pin(0), pin(2), pin(1), pin(0), pin(0), pin(3)], 0),
        ]);
        let engine = Engine::load(&p).unwrap();
        assert_eq!(engine.digital_slots()[0], 1.0, "TRIG on GND sets OUT HIGH");

        let v_out = engine.voltages()[2];
        let f = out_fraction(true, 5.0);
        let expected_v_out = 5.0 * f * 1000.0 / 1020.0;
        assert!((v_out - expected_v_out).abs() < 1e-9, "V(out)={v_out}");

        let expected_source_i = -(5.0 - expected_v_out) * f / 20.0;
        let source_i = engine.currents()[0];
        assert!((source_i - expected_source_i).abs() < 1e-9, "source I={source_i}, want {expected_source_i}");

        let load_i = v_out / 1000.0;
        let ne555_i = engine.currents()[2];
        // The OUT node also carries its 1e-12 S shunt (W0 point 2), so the
        // element current exceeds the resistor's by V(out) * 1e-12.
        assert!((ne555_i - load_i).abs() < 1e-10, "elementI(timer)={ne555_i} must equal the load current {load_i}");
    }

    // ---- item 4: closed-form astable against the textbook sidecar formula -

    /// RA=RB=1k, C=1uF, ideal 5V supply, OUT into 1k -- a plain textbook
    /// astable (not the corpus's F-A, which carries an extra ~1 mOhm trim pot
    /// this crate's own tests have no business reproducing exactly); every
    /// expected number below is the README point 13.3 sidecar formula,
    /// shunts dropped (negligible at this R/C scale: 1e-12 S against ~1e-3 S
    /// stamped conductances is ~1e-9 relative, the README's own "at most
    /// 3e-8 relative" for this magnitude of fixture).
    fn astable_program(ra: f64, rb: f64, c: f64, force_stepped: bool) -> Program {
        // 0=gnd, 1=vcc, 2=dis, 3=cap(=TRIG=THR), 4=out.
        let mut p = program(5, 1, vec![
            source(0, 1, 0, 5.0),
            resistor(1, 1, 2, ra),
            resistor(2, 2, 3, rb),
            capacitor(3, 3, 0, c),
            resistor(4, 4, 0, 1000.0),
            ne555_dev(5, 1, 0, [pin(3), pin(4), pin(1), pin(0), pin(3), pin(2)], 0),
        ]);
        p.options.force_stepped = force_stepped;
        p
    }

    /// The set's delay for a TRIG that passes `at` volts on its way to `to`
    /// with time constant `tau`.
    fn ne555_set_delay(at: f64, to: f64, tau: f64, vs: f64) -> f64 {
        set_delay(&LOOKS_S.map(|t| (t, (at - to) * -(-t / tau).exp_m1() / vs)))
    }

    #[test]
    fn a_trigger_that_stays_at_its_level_takes_the_datasheets_time() {
        // Figure 8's 25 C curve, level as a share of VCC against ns.
        for (level, ns) in [(1.0 / 3.0, 1400.0), (0.29, 1000.0), (0.27, 812.5), (0.25, 625.0), (0.2, 238.0), (0.15, 152.0), (0.125, 137.0), (0.1, 122.0), (0.05, 115.0), (0.02, 115.0), (0.0, 115.0)] {
            let depth = 1.0 / 3.0 - level;
            assert!((set_delay(&[(0.0, depth)]) * 1e9 - ns).abs() < 1e-9, "level {level}: {} s", set_delay(&[(0.0, depth)]));
        }
        // CTL held high puts the reference, and so the depth, past the chart.
        assert_eq!(set_delay(&[(0.0, 0.45)]), 115e-9);
        // Back up again: what it reached counts.
        assert_eq!(set_delay(&[(0.0, 0.15), (115e-9, 0.0)]), set_delay(&[(0.0, 0.15)]));
        // An edge of 1 ns, read 2 ns on, is within a nanosecond of a step.
        let edge = set_delay(&[(0.0, 0.0), (2e-9, 1.0 / 3.0), (20e-9, 1.0 / 3.0)]);
        assert!((115e-9..117e-9).contains(&edge), "{edge}");
    }

    #[test]
    fn a_trigger_that_keeps_falling_is_answered_when_its_shares_of_the_curve_add_up() {
        for (from, pace) in [(0.0, 40.0), (0.0, 1e3), (0.0, 3e4), (0.0, 1e5), (0.0, 3e5), (0.0, 1e6), (0.0, 1e8), (0.06, 2e5), (0.2, 4e5), (0.14, 1e-3)] {
            // By small steps, on the plain figure of each level.
            let dt = 2e-12;
            for falls_until in [30e-9, f64::INFINITY] {
                let (mut done, mut n) = (0.0_f64, 0.0_f64);
                while done < 1.0 {
                    let depth = from + pace * ((n + 0.5_f64) * dt).min(falls_until);
                    done += dt / set_delay(&[(0.0, depth)]);
                    n += 1.0;
                }
                let at = falls_until.min(115e-9);
                let mut path = vec![(0.0, from), (at, from + pace * at)];
                if falls_until.is_finite() {
                    path.push((200e-9, from + pace * at));
                }
                let got = set_delay(&path);
                assert!((got - n * dt).abs() < 5e-12, "from {from} at {pace} a second until {falls_until}: {got}, by steps {}", n * dt);
                assert!((115e-9 - 1e-20..=set_delay(&[(0.0, from)]) + 1e-20).contains(&got), "{got}");
            }
        }
    }

    /// The astable's two phases by hand, `(t_high, t_low)`: the capacitor's
    /// exponential between the two thresholds, from one crossing (the slot
    /// turns with the latch) to the next. After each crossing it goes on along
    /// the last phase's exponential until OUT and DIS follow, a set's delay to
    /// HIGH and 500 ns to LOW, and turns from past the threshold.
    fn astable_phases(ra: f64, rb: f64, c: f64, vs: f64) -> (f64, f64) {
        let (upper, lower, to) = (2.0 * vs / 3.0, vs / 3.0, vs * DIS_R_OHM / (ra + DIS_R_OHM));
        let (up, down) = ((ra + rb) * c, (rb + ra * DIS_R_OHM / (ra + DIS_R_OHM)) * c);
        let set = ne555_set_delay(lower, to, down, vs);
        let from_low = to + (lower - to) * (-set / down).exp();
        let from_high = vs - (vs - upper) * (-500e-9 / up).exp();
        (up * ((vs - from_low) / (vs - upper)).ln() + set, down * ((from_high - to) / (lower - to)).ln() + 500e-9)
    }

    #[test]
    fn closed_form_astable_period_matches_the_textbook_sidecar_formula() {
        let (ra, rb, c, vs) = (1000.0_f64, 1000.0_f64, 1e-6_f64, 5.0_f64);
        let p = astable_program(ra, rb, c, false);

        let pb = partition::build(&p).unwrap();
        let (timing_partition, _) = pb.local_index[3].expect("the cap node is free");
        assert_eq!(pb.kinds[timing_partition], PartitionKind::ClosedForm, "an ideal-supply astable's timing partition is closed-form (NE555 point 6)");

        let mut engine = Engine::load(&p).unwrap();
        engine.trace_enable(true);
        engine.advance(0.02).unwrap();

        let v_upper = 2.0 * vs / 3.0;
        let rc = ra + rb;
        let first_high = rc * c * (vs / (vs - v_upper)).ln();
        let (t_high, t_low) = astable_phases(ra, rb, c, vs);
        let period = t_high + t_low;

        let trace = slot0_trace(&engine);
        let falls: Vec<f64> = trace.iter().filter(|&&(_, v)| v == 0.0).map(|&(t, _)| t).collect();
        let rises: Vec<f64> = trace.iter().filter(|&&(_, v)| v == 1.0).map(|&(t, _)| t).collect();
        assert!(falls.len() >= 2 && rises.len() >= 2, "falls={falls:?} rises={rises:?}");

        let rel = |a: f64, b: f64| ((a - b) / b).abs();
        assert!(rel(falls[0], first_high) < 1e-8, "first HIGH: got {}, want {first_high}", falls[0]);
        assert!(rel(rises[0] - falls[0], t_low) < 1e-8, "t_low (first discharge, from vUpper): got {}, want {t_low}", rises[0] - falls[0]);
        assert!(rel(falls[1] - rises[0], t_high) < 1e-8, "t_high (second charge, from vLower): got {}, want {t_high}", falls[1] - rises[0]);
        assert!(rel(rises[1] - rises[0], period) < 1e-8, "T = r_2 - r_1: got {}, want {period}", rises[1] - rises[0]);

        // Stat 9: exactly 2 crossings per period, the two that switch the
        // latch. The capacitor coming back over each threshold once OUT has
        // turned it round switches nothing, and TRIG and THR share the node
        // (`one_way`), so those two are not watched for.
        let mut probe = Engine::load(&p).unwrap();
        probe.advance(rises[0] + 1e-7).unwrap();
        let c1 = probe.stat(9);
        probe.advance(rises[1] + 1e-7).unwrap();
        let c2 = probe.stat(9);
        assert_eq!(c2 - c1, 2.0, "stat 9 must grow by exactly 2 across one full period");
    }

    /// NE555FULL1 (release blocker 43): the LIVEPOLL1 sweep's astable (RA =
    /// 1 kohm, RB = 10 kohm, C = 1 / (ln2 (RA + 2 RB) f), ideal 5 V) runs
    /// +1.0917 % slow against TI SLFS022K eq. (3), T = 0.693 (RA + 2 RB) C, at
    /// every f. The reference here is this model's own closed form, not
    /// classic: exact 1/3 and 2/3 thresholds (so t_high = (RA + RB) C ln 2,
    /// were there no delay), the delays of NE555 point 4 (`astable_phases`),
    /// and the discharge through RB into
    /// DIS_R_OHM in parallel with RA, whose Thevenin source V_th = vs k,
    /// k = 10 / (RA + 10), lifts the discharge floor and lengthens t_low by
    /// +2.29 %. The offset is the 10 ohm DIS on-resistance carrying RA's
    /// 5 mA; the delays add about 1 us to every period, 2 % at 20 kHz. Checked closed-form and, at three frequencies
    /// including 20 kHz, on a forced stepped partition.
    #[test]
    fn livepoll_sweep_period_is_the_models_closed_form_at_every_frequency() {
        let (ra, rb) = (1000.0_f64, 10000.0_f64);
        let rel = |a: f64, b: f64| ((a - b) / b).abs();
        // 1e-7 closed-form: the 1e-12 S node shunts (W0 point 2) the closed
        // form drops are ~(RA + RB) 1e-12 = 1.1e-8 relative at this RB (the
        // textbook test above, at 2 kohm, holds 1e-8).
        for &(f, force_stepped, tol) in &[
            (1.0, false, 1e-7), (10.0, false, 1e-7), (50.0, false, 1e-7), (100.0, false, 1e-7), (500.0, false, 1e-7),
            (1000.0, false, 1e-7), (5000.0, false, 1e-7), (10000.0, false, 1e-7), (20000.0, false, 1e-7),
            (50.0, true, 1e-4), (1000.0, true, 1e-4), (20000.0, true, 1e-4),
        ] {
            let c = 1.0 / (2.0_f64.ln() * (ra + 2.0 * rb) * f);
            let (t_high, t_low) = astable_phases(ra, rb, c, 5.0);
            let period = t_high + t_low;
            let mut engine = Engine::load(&astable_program(ra, rb, c, force_stepped)).unwrap();
            engine.trace_enable(true);
            engine.advance(5.0 / f).unwrap();
            let trace = slot0_trace(&engine);
            let rises: Vec<f64> = trace.iter().filter(|&&(_, v)| v == 1.0).map(|&(t, _)| t).collect();
            let falls: Vec<f64> = trace.iter().filter(|&&(_, v)| v == 0.0).map(|&(t, _)| t).collect();
            assert!(rises.len() >= 3 && falls.len() >= 3, "f={f}: rises={rises:?} falls={falls:?}");
            let got = (rises[rises.len() - 1] - rises[0]) / (rises.len() - 1) as f64;
            let got_high = falls[falls.len() - 1] - rises[falls.len() - 2];
            println!(
                "f={f} stepped={force_stepped} period_us={:.6} closed_form_us={:.6} ideal_us={:.6} vs_closed_form={:+.6}% vs_ideal={:+.4}% t_high_us={:.6} closed_high_us={:.6}",
                got * 1e6, period * 1e6, 1e6 / f, (got / period - 1.0) * 100.0, (got * f - 1.0) * 100.0, got_high * 1e6, t_high * 1e6
            );
            assert!(rel(got, period) < tol, "f={f} stepped={force_stepped}: period {got}, closed form {period}");
            assert!(rel(got_high, t_high) < tol, "f={f} stepped={force_stepped}: t_high {got_high}, closed form {t_high}");
        }
    }

    // ---- item 5: the RST watch releases reset at the RC crossing ----------

    #[test]
    fn rst_watch_releases_reset_at_the_rc_crossing_time() {
        // F-A's astable plus RST on 100k to VCC with 1uF to GND (F-G).
        // 0=gnd,1=vcc,2=dis,3=cap,4=out,5=rst node.
        let p = {
            let mut p = program(6, 1, vec![
                source(0, 1, 0, 5.0),
                resistor(1, 1, 2, 1000.0),
                resistor(2, 2, 3, 1000.0),
                capacitor(3, 3, 0, 1e-6),
                resistor(4, 4, 0, 1000.0),
                resistor(5, 1, 5, 100_000.0),
                capacitor(6, 5, 0, 1e-6),
                ne555_dev(7, 1, 0, [pin(3), pin(4), pin(5), pin(0), pin(3), pin(2)], 0),
            ]);
            p.digital_slot_count = 1;
            p
        };
        let mut engine = Engine::load(&p).unwrap();
        assert_eq!(engine.digital_slots()[0], 0.0, "RST at 0V (< 0.5V) resets OUT LOW at load");

        engine.trace_enable(true);
        engine.advance(0.02).unwrap();
        let rises: Vec<f64> = slot0_trace(&engine).into_iter().filter(|&(_, v)| v == 1.0).map(|(t, _)| t).collect();
        assert!(!rises.is_empty(), "RST must eventually release");

        let release = 100_000.0 * 1e-6 * (5.0_f64 / (5.0 - 0.5)).ln();
        assert!(((rises[0] - release) / release).abs() < 1e-8, "release: got {}, want {release}", rises[0]);
    }

    // ---- item 6: the watch invariant (both directions matter) -------------

    #[test]
    fn watch_invariant_thr_falling_prevents_a_stale_reset_after_trig_releases() {
        // 0=gnd,1=vcc,2=trig,3=thr,4=out,5=dis(isolated),6=discharge node.
        // TRIG has its own RC (10k, 1uF) so its release is a closed-form
        // crossing INSIDE one advance, an event unrelated to THR's partition:
        // the 555 is evaluated there and reads THR's PUBLISHED voltage.
        let p = program(7, 1, vec![
            source(0, 1, 0, 5.0),
            resistor(1, 1, 2, 10_000.0), // TRIG charge path from VCC.
            switch_dev(2, 2, 0, 1.0),    // TRIG held LOW (closed).
            resistor(3, 1, 3, 10_000.0), // THR charge path from VCC.
            capacitor(4, 3, 0, 1e-6),    // THR's own capacitor.
            switch_dev(5, 3, 6, 0.0),    // THR discharge switch, initially open.
            resistor(6, 6, 0, 1000.0),   // ...through 1k to GND.
            resistor(7, 4, 0, 1000.0),   // OUT's load (not load-bearing here).
            ne555_dev(8, 1, 0, [pin(2), pin(4), pin(1), pin(0), pin(3), pin(5)], 0),
            capacitor(9, 2, 0, 1e-6),    // TRIG's own capacitor.
        ]);
        let mut engine = Engine::load(&p).unwrap();
        assert_eq!(engine.digital_slots()[0], 1.0, "TRIG held low sets OUT HIGH at load");

        // THR charges well past vUpper (10k*1uF = 10ms) while TRIG stays
        // held low: SET must keep winning over RESET (NE555 point 3).
        engine.advance(0.05).unwrap();
        assert_eq!(engine.digital_slots()[0], 1.0, "SET beats RESET while TRIG is still held low");
        let v_upper = 2.0 * 5.0 / 3.0;
        assert!(engine.voltages()[3] > v_upper, "THR must actually have crossed vUpper by now");

        // One batch: start THR's discharge (1k dominates its 10k charge path;
        // it falls through vUpper after ~0.4 ms) AND release TRIG (it charges
        // through vLower after ~4 ms). The two crossings sit in different
        // partitions with no horizon clamp between them. When TRIG crosses
        // and the 555 evaluates, THR's published voltage is only current if
        // THR's own falling crossing was watched: without it the 555 reads
        // the value published at the batch (above vUpper) and RESETS.
        engine.trace_enable(true);
        engine.set_params(&[(5, 0, 1.0), (2, 0, 0.0)]).unwrap();
        engine.advance(engine.time() + 0.02).unwrap();
        assert!(engine.voltages()[3] < v_upper, "THR must have fallen back below vUpper");
        assert!(engine.voltages()[2] > 5.0 / 3.0, "TRIG must have charged past vLower");
        assert_eq!(engine.digital_slots()[0], 1.0, "OUT must stay HIGH: THR's watch kept its published voltage in sync");
        assert!(slot0_trace(&engine).iter().all(|&(_, v)| v != 0.0), "OUT must never have dipped LOW: {:?}", slot0_trace(&engine));
    }

    // ---- item 7: load settling / the phantom-edge divergence --------------

    fn hc74_params() -> Vec<f64> {
        let mut p = vec![0.0; ic_param::COUNT];
        p[ic_param::VCC_MIN] = 2.0;
        p[ic_param::VCC_MAX] = 6.0;
        p[ic_param::NOMINAL] = 5.0;
        p.extend([20e-9, 20e-9, 20e-9, 20e-9]); // clkQ, preClrQ pairs.
        p
    }

    #[allow(clippy::too_many_arguments)]
    fn hc74_dev(ci: usize, vcc: usize, gnd: usize, clr1_n: usize, d1: usize, clk1: usize, pre1_n: usize, q1: usize, q1_n: usize, q2_n: usize, q2: usize, pre2_n: usize, clk2: usize, d2: usize, clr2_n: usize, slot_base: usize) -> Device {
        let pins = vec![pin(vcc), pin(gnd), pin(clr1_n), pin(d1), pin(clk1), pin(pre1_n), pin(q1), pin(q1_n), pin(q2_n), pin(q2), pin(pre2_n), pin(clk2), pin(d2), pin(clr2_n)];
        let mut blob = vec![slot_base as f64];
        blob.extend([0.0; 12]);
        Device { kind: kinds::IC_74HC74, component_index: ci, pins, params: hc74_params(), blob }
    }

    #[test]
    fn load_settling_takes_out_high_at_load_as_a_level_so_neither_astable_nor_rst_held_low_clocks() {
        // EDGELOAD1 (coordinator ruling, release blocker 37): the 74HC74 gets
        // power with OUT already high, a level and not a positive-going
        // transition (SN74HC74 SCLS094F: Q takes D on CLK's positive edge),
        // so its q1 keeps the power-on 0. Before the ruling the core kept
        // classic's phantom edge here (OUT resolving HIGH in the load settle).
        // 0=gnd,1=vcc,2=out/clk1,3=q1,4=q1_n,5=dis(isolated),6=q2_n(unused),7=q2(unused).
        // Digital slots: 0 = the 555, 1..4 = q1 q1_n q2 q2_n.
        let build = |rst_low: bool| -> Program {
            let (trig, rst, thr) = if rst_low {
                (0, 0, 0) // RST=GND forces reset every evaluation: OUT LOW.
            } else {
                (0, 1, 0) // TRIG=GND sets; RST=VCC never resets: OUT HIGH.
            };
            program(8, 5, vec![
                source(0, 1, 0, 5.0),
                ne555_dev(1, 1, 0, [pin(trig), pin(2), pin(rst), pin(0), pin(thr), pin(5)], 0),
                hc74_dev(2, 1, 0, /*clr1_n*/ 1, /*d1*/ 4, /*clk1*/ 2, /*pre1_n*/ 1, /*q1*/ 3, /*q1_n*/ 4, /*q2_n*/ 6, /*q2*/ 7, /*pre2_n*/ 1, /*clk2*/ 0, /*d2*/ 0, /*clr2_n*/ 1, 1),
            ])
        };

        // A sequential IC's slot is the evaluator's own view, published at
        // the instant of the edge pass (sequential point 8), so the driver's
        // own commit is read off q1's node voltage instead: the 20 ns clkQ.
        let held_low = Engine::load(&build(true)).unwrap();
        assert_eq!(held_low.digital_slots()[0], 0.0, "RST held low: OUT LOW at START_TIME");
        assert_eq!(held_low.digital_slots()[1], 0.0, "q1 keeps its power-on 0: no phantom edge");
        assert!(held_low.voltages()[3] < 1.0, "q1 pin LOW: {}", held_low.voltages()[3]);

        let mut astable = Engine::load(&build(false)).unwrap();
        assert_eq!(astable.digital_slots()[0], 1.0, "OUT HIGH at START_TIME");
        assert!(astable.voltages()[3] < 1.0, "q1 pin still LOW at START_TIME, before clkQ: {}", astable.voltages()[3]);
        astable.advance(10e-9).unwrap();
        assert!(astable.voltages()[3] < 1.0, "q1 pin still LOW at START_TIME + 10 ns");
        astable.advance(30e-9).unwrap();
        assert!(astable.voltages()[3] < 1.0, "OUT high at load is a level: no edge, q1 pin still LOW past clkQ = 20 ns: {}", astable.voltages()[3]);
        assert_eq!(astable.digital_slots()[1], 0.0);

        // The held-low engine never sees an edge, however long it runs.
        let mut held_low = held_low;
        held_low.advance(1e-3).unwrap();
        assert_eq!(held_low.digital_slots()[1], 0.0, "still no phantom edge: OUT never rose");
        assert!(held_low.voltages()[3] < 1.0);
    }

    // ---- item 8: Q-O16, an open RST ----------------------------------------

    #[test]
    fn open_rst_gives_out_low_from_start_time_with_no_crossing() {
        // 0=gnd,1=vcc,2=out(1k load),3=rst(isolated, OPEN),4=dis(isolated).
        let p = program(5, 1, vec![
            source(0, 1, 0, 5.0),
            resistor(1, 2, 0, 1000.0),
            ne555_dev(2, 1, 0, [pin(0), pin(2), open_pin(3), pin(0), pin(0), pin(4)], 0),
        ]);
        let engine = Engine::load(&p).unwrap();
        assert_eq!(engine.digital_slots()[0], 0.0, "an unwired RST reads 0V through the shunt: reset, OUT LOW");
        let v_out = engine.voltages()[2];
        assert!((v_out - 5.0 * out_fraction(false, 5.0) * 1000.0 / 1007.0).abs() < 1e-9, "V(out)={v_out}, the LOW-loaded value -- no one-solve HIGH frame");
        assert_eq!(engine.stat(9), 0.0, "an isolated RST node never crosses anything");
    }

    // ---- item 9: power loss holds the latch, does not recompute it --------

    #[test]
    fn power_loss_freezes_the_latch_and_restores_it_held_not_recomputed() {
        // An astable whose VCC (pin 8) comes through a switch from the 5V
        // source: 0=gnd, 1=source+ (also the timing network's own rail),
        // 2=555 vcc (free, with a 1k bleeder so an opened switch collapses it
        // decisively rather than leaving a marginal supply for the power-gate
        // fixed point to limit-cycle on), 3=dis, 4=cap (=TRIG=THR), 5=out.
        // DIS and OUT are free output pins, so they join the free supply's
        // partition, and RB/C make it dynamic: stepped (NE555 point 6).
        let (ra, rb, c) = (1000.0_f64, 1000.0_f64, 1e-6_f64);
        let p = program(6, 1, vec![
            source(0, 1, 0, 5.0),
            switch_dev(1, 1, 2, 1.0),
            resistor(2, 2, 0, 1000.0),
            resistor(3, 1, 3, ra),
            resistor(4, 3, 4, rb),
            capacitor(5, 4, 0, c),
            resistor(6, 5, 0, 1000.0),
            ne555_dev(7, 2, 0, [pin(4), pin(5), pin(1), pin(0), pin(4), pin(3)], 0),
        ]);
        let pb = partition::build(&p).unwrap();
        let (p_idx, _) = pb.local_index[2].expect("the 555's own vcc pin is a free node");
        assert_eq!(pb.kinds[p_idx], PartitionKind::Stepped, "a dynamic partition holding a free IC supply is stepped (NE555 point 6)");
        assert_eq!(pb.local_index[4].map(|(q, _)| q), Some(p_idx), "the timing network shares that partition");

        let mut engine = Engine::load(&p).unwrap();
        engine.trace_enable(true);
        // Mid the first HIGH (which runs to ~2.2 ms): cut the supply.
        engine.advance(1e-3).unwrap();
        assert_eq!(engine.digital_slots()[0], 1.0, "mid-HIGH");
        engine.set_params(&[(1, 0, 0.0)]).unwrap();
        engine.advance(engine.time() + 0.3e-3).unwrap();
        assert!(engine.digital_slots()[0].is_nan(), "unpowered: the slot goes NaN");
        assert_eq!(engine.currents()[7], 0.0, "unpowered: elementI is 0");
        assert!(engine.voltages()[5].abs() < 1e-6, "OUT stamps nothing while unpowered: its node settles to 0V through its own load alone, got {}", engine.voltages()[5]);

        // Restore. The timing capacitor kept charging from the rail, and
        // still sits between the thresholds, so the comparators hold: the
        // latch is HIGH only if the hold survived the outage.
        let v_held = engine.voltages()[4];
        assert!(v_held > 5.0 / 3.0 && v_held < 10.0 / 3.0, "the capacitor must still sit between vLower and vUpper: {v_held}");
        engine.set_params(&[(1, 0, 1.0)]).unwrap();
        let t_restore = engine.time();
        engine.advance(t_restore + 0.3e-3).unwrap();
        assert_eq!(engine.digital_slots()[0], 1.0, "the latch comes back HIGH: HELD through the outage, not reset to some other default");

        // It falls when the capacitor next reaches vUpper: Rc C ln((vS - v0) /
        // (vS - vUpper)) after the restore, from the voltage v0 read at the
        // restore (NE555 point 13.3's pulse formula; the stepped run carries
        // integration error, so the sequence and rough timing are asserted).
        let vs = 5.0_f64;
        let expected = (ra + rb) * c * ((vs - v_held) / (vs - 2.0 * vs / 3.0)).ln();
        engine.advance(t_restore + 3.0 * expected).unwrap();
        let fall = slot0_trace(&engine).into_iter().rev().find(|&(_, v)| v == 0.0).map(|(t, _)| t).expect("the 555 must switch LOW after the restore");
        let measured = fall - t_restore;
        println!("power-loss restore: fall {measured:e} s after restore, expected {expected:e} s");
        assert!(((measured - expected) / expected).abs() < 0.02, "fall {measured} vs expected {expected}");
    }

    // ---- item 10: stepped reproduces the same digital sequence ------------

    #[test]
    fn stepped_partition_reproduces_the_same_digital_sequence_as_closed_form() {
        let edges = |force_stepped: bool| -> Vec<(f64, f64)> {
            let p = astable_program(1000.0, 1000.0, 1e-6, force_stepped);
            let mut e = Engine::load(&p).unwrap();
            e.trace_enable(true);
            e.advance(0.02).unwrap();
            slot0_trace(&e)
        };

        let cf = edges(false);
        let st = edges(true);
        assert!((cf.len() as i64 - st.len() as i64).abs() <= 1, "closed-form and stepped must take about the same number of transitions in this window: {} vs {}", cf.len(), st.len());
        for (i, (&(_, cf_v), &(_, st_v))) in cf.iter().zip(st.iter()).enumerate() {
            assert_eq!(cf_v, st_v, "transition {i} must alternate the same way (HIGH/LOW) in both");
        }

        // Period error: reported, not gated (the sequence match above is the
        // gate, per the brief).
        let cf_rises: Vec<f64> = cf.iter().filter(|&&(_, v)| v == 1.0).map(|&(t, _)| t).collect();
        let st_rises: Vec<f64> = st.iter().filter(|&&(_, v)| v == 1.0).map(|&(t, _)| t).collect();
        if cf_rises.len() >= 2 && st_rises.len() >= 2 {
            let cf_period = cf_rises[1] - cf_rises[0];
            let st_period = st_rises[1] - st_rises[0];
            let rel_err = ((st_period - cf_period) / cf_period).abs();
            println!("stepped vs closed-form period relative error: {rel_err:e} (closed-form {cf_period}, stepped {st_period})");
            assert!(rel_err < 0.05, "stepped period should be reasonably close to closed-form: {rel_err}");
        }
    }

    // ---- item 11: bucket exclusion -----------------------------------------

    #[test]
    fn bucket_exclusion_schedules_no_floating_bucket_for_a_555_read_pin_in_the_generic_dead_band() {
        // TRIG sits at a static 2.0V -- inside the GENERIC dead band
        // (max(0.8,0.3*5)=1.5, max(2.0,0.6*5)=3.0) that a W1c IC's own
        // FLOATING_INPUT/dead-band bucket watch would fire on every 10ms
        // (contract point 6/C8) -- a 555 must never register for it.
        let p = program(5, 1, vec![
            source(0, 1, 0, 5.0),
            resistor(1, 1, 2, 3000.0),
            resistor(2, 2, 0, 2000.0),
            resistor(3, 3, 0, 1000.0),
            ne555_dev(4, 1, 0, [pin(2), pin(3), pin(1), pin(0), pin(0), pin(4)], 0),
        ]);
        assert!((2.0_f64 - 5.0 * 2000.0 / 5000.0).abs() < 1e-12, "sanity: the divider must land exactly on 2.0V");

        let mut engine = Engine::load(&p).unwrap();
        engine.advance(1.0).unwrap();
        assert_eq!(engine.stat(4), 0.0, "no event (a bucket or otherwise) should ever have been scheduled");
    }

    // ---- item 12: the datum ------------------------------------------------

    #[test]
    fn out_on_the_datum_node_stamps_nothing_but_still_publishes_the_formula() {
        // 0=gnd,1=vcc,2=dis(isolated). OUT is pin 3, tied straight to node 0.
        let p = program(3, 1, vec![
            source(0, 1, 0, 5.0),
            ne555_dev(1, 1, 0, [pin(0), pin(0), pin(1), pin(0), pin(0), pin(2)], 0),
        ]);
        let engine = Engine::load(&p).unwrap();
        assert_eq!(engine.digital_slots()[0], 1.0, "TRIG on GND sets OUT HIGH");

        let expected_i = element_current(true, 5.0, 0.0, 0.0, 5.0);
        assert!((expected_i - 0.25 * out_fraction(true, 5.0)).abs() < 1e-12, "5 V behind 20 ohm, less the drop");
        assert!((engine.currents()[1] - expected_i).abs() < 1e-12, "elementI must still publish the formula even though nothing was stamped");
        assert!(engine.currents()[0].abs() < 1e-9, "the source must draw nothing: OUT-on-datum stamps into no real branch at all");
    }

    // ---- item 13: a loop through the 555 alone ------------------------------

    #[test]
    fn a_loop_through_the_555_oscillates_at_its_delays_and_has_no_state_to_load_in() {
        // 0=gnd,1=vcc,2=x(TRIG=THR, 10k to VCC, no capacitor: OUT LOW,
        // steady),3=out,4=dis(isolated),5=the switch's far pin.
        let mut p = program(6, 1, vec![
            source(0, 1, 0, 5.0),
            resistor(1, 1, 2, 10_000.0),
            switch_dev(2, 3, 5, 0.0), // the loop-closing switch, initially OPEN.
            resistor(3, 5, 2, 1000.0),
            ne555_dev(4, 1, 0, [pin(2), pin(3), pin(1), pin(0), pin(2), pin(4)], 0),
        ]);

        let mut engine = Engine::load(&p).unwrap();
        assert_eq!(engine.digital_slots()[0], 0.0, "THR (=TRIG, floating up to VCC with no current path) resets OUT LOW at load, steady");
        assert!((engine.voltages()[2] - 5.0).abs() < 1e-6, "x floats to VCC (less the 1e-12 S shunt's drop across 10k) with no current path yet");

        // Closing the loop is no error: OUT answers TRIG and THR a delay
        // later (NE555 point 4), so each level lasts one delay. With none it
        // was a delta livelock, `-7`.
        engine.set_params(&[(2, 0, 1.0)]).unwrap();
        let mut last = engine.digital_slots()[0];
        let mut flips = 0;
        for k in 1..=700 {
            engine.advance(k as f64 * 1e-8).unwrap();
            let now = engine.digital_slots()[0];
            flips += (now != last) as u32;
            last = now;
        }
        // 7 us of a set's delay and a reset's, two flips each. OUT LOW holds
        // TRIG at 0.1 V and the 10k's share of the rest, 0.11 of the supply:
        // the curve's line from 122 ns at 0.1 to 152 ns at 0.15.
        let level = (0.1 + 4.9 * 1020.0 / 11_020.0) / 5.0;
        let set = 122e-9 + 30e-9 * (level - 0.10) / 0.05;
        let expected = (2.0 * 7e-6 / (set + RESET_DELAY_S)) as i64;
        assert!((flips as i64 - expected).abs() <= 1, "{flips} flips, expected {expected}");

        // Loaded with the switch already closed it has no resting state, as a
        // ring of inverters has none: load settling takes every delay as 0,
        // and fails with -7.
        p.devices[2].params[0] = 1.0;
        let load_err = Engine::load(&p).unwrap_err();
        assert_eq!(load_err.code, -7, "loading with the loop already closed must also livelock");
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Under {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.done, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.depth, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Stretch {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.from, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.to, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.volts, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for SetWait {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.under, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.since, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.volts, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.ahead, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for Ahead {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            Ahead::New { sampled } => crate::snapshot::HeapBytes::heap_bytes(sampled, w),
            Ahead::Told { depths, due } => crate::snapshot::HeapBytes::heap_bytes(depths, w) + crate::snapshot::HeapBytes::heap_bytes(due, w),
            Ahead::Read { look, sampled, corner, pace } => crate::snapshot::HeapBytes::heap_bytes(look, w) + crate::snapshot::HeapBytes::heap_bytes(sampled, w) + crate::snapshot::HeapBytes::heap_bytes(corner, w) + crate::snapshot::HeapBytes::heap_bytes(pace, w),
        }
    }
}

impl crate::snapshot::HeapBytes for Set {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            Set::Now => 0,
            Set::Ask => 0,
        }
    }
}

impl crate::snapshot::HeapBytes for Told {
    #[allow(unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        match self {
            Told::Same => 0,
            Told::In(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
            Told::ReadAt(f0) => crate::snapshot::HeapBytes::heap_bytes(f0, w),
            Told::Sample => 0,
        }
    }
}

impl crate::snapshot::HeapBytes for Ne555State {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.out_high, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.wait, w); }
        n
    }
}
