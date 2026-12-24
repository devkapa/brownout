//! W4AVR-40: the hobby servo whose SIG a board pin drives (classic
//! electromech-audio.ts `servoModel`, servo-physics.ts `advanceServoMotion`).
//!
//! The decode takes the board's cycle-stamped edges on the pin (a rise
//! records its time, the fall measures the HIGH width, clamped to the pulse
//! range, as the target angle). The shaft moves toward the target at the
//! no-load speed scaled by the solved supply, nothing below the operating
//! minimum. Classic advances it a whole step `h` per commit; the core moves
//! it continuously between the board's evaluations (each edge, at least each
//! millisecond, and the arrival the board schedules). Its supply load is the
//! idle resistor always and the moving one while the shaft moves powered:
//! the board switches the rest of it (`devices::ics`).

/// Classic `SIG_THRESH`: a SIG no board drives is HIGH at 2 V over `gnd`.
pub const SIG_THRESHOLD_V: f64 = 2.0;

/// MEMLOSS2 14b: the supply (V+ to GND) below which the servo's control
/// logic stops, so it loses the target it decoded and waits for the first
/// complete pulse after the return. An ESTIMATE: the catalog's servo is a
/// generic hobby servo with no data sheet for its control IC, so no
/// figure exists. 3 V is classic servo-physics.ts's own floor for a servo
/// given no operating minimum (`minimumOperatingVoltageV ?? 3`), below the
/// 4 V at which the catalog's servo still decodes (its 4.5 V operating
/// minimum is where the motor stops, not the logic).
pub const LOGIC_OFF_V: f64 = 3.0;

/// A servo record's params as the board uses them (`kinds::servo_param`,
/// classic's defaults applied by the compiler).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ServoParams {
    pub idle_r: f64,
    pub moving_r: f64,
    pub nominal_v: f64,
    pub min_op_v: f64,
    pub min_pulse_ms: f64,
    pub max_pulse_ms: f64,
    pub min_angle: f64,
    pub max_angle: f64,
    pub max_speed: f64,
    /// W4AVR-42: the classic step `h` the run mirrors (`servo_param::STEP_S`).
    /// MEMLOSS2 14a: no longer read by the shaft (it snapped moves shorter
    /// than one step; it now runs every move at its rated speed); kept so
    /// the record's params are unchanged.
    pub step_s: f64,
}

/// Classic `ServoEngineState` (`defaultServoState`), plus the time its
/// angle stands at.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ServoState {
    pub last_sig: bool,
    pub rise_t: f64,
    pub pulse_ms: f64,
    pub target: f64,
    pub angle: f64,
    pub velocity: f64,
    pub moving: bool,
    pub powered: bool,
    pub supply: f64,
    /// The time `angle` is at.
    pub at: f64,
    /// MEMLOSS3: the control logic on (supply at or above `LOGIC_OFF_V`)
    /// at the last evaluation that acts on edges. Only such an evaluation
    /// moves it: a freeze pass's solve is provisional (at a load or a
    /// reload it reads every node at 0 V before the first solve), so it
    /// neither stops the logic nor starts it. A new servo starts on: its
    /// state holds nothing to lose, and its first evaluation decides.
    pub logic_on: bool,
}

impl Default for ServoState {
    fn default() -> Self {
        ServoState { last_sig: false, rise_t: f64::NAN, pulse_ms: f64::NAN, target: 90.0, angle: 90.0, velocity: 0.0, moving: false, powered: false, supply: 0.0, at: 0.0, logic_on: true }
    }
}

/// A servo on one of the board's pins, its params and state (kept by the
/// board's host, so a reload's carried board keeps it, as classic keeps
/// `state.servos` by component id).
#[derive(Clone, Debug)]
pub struct ServoSlot {
    pub pin: u8,
    pub params: ServoParams,
    pub st: ServoState,
}

impl ServoParams {
    /// Classic `advanceServoMotion`'s speed: `maxSpeed * clamp(V / nominal,
    /// 0, 1.5)` while `V >= minimumOperatingVoltage`, else none.
    pub fn speed(&self, supply: f64) -> f64 {
        if supply >= self.min_op_v {
            self.max_speed * (supply / self.nominal_v).clamp(0.0, 1.5)
        } else {
            0.0
        }
    }

    /// Classic's pulse-to-angle map, the width clamped to the pulse range.
    pub fn target_of(&self, width_ms: f64) -> (f64, f64) {
        let pulse = width_ms.min(self.max_pulse_ms).max(self.min_pulse_ms);
        let span = (self.max_pulse_ms - self.min_pulse_ms).max(1e-9);
        (pulse, self.min_angle + (pulse - self.min_pulse_ms) / span * (self.max_angle - self.min_angle))
    }
}

impl ServoState {
    /// The shaft from `at` to `t` toward the target, at the speed `supply`
    /// gives (the one solved at the evaluation that brings it there).
    /// MEMLOSS2 14b: a shaft unpowered at `at` holds until `t`, the first
    /// evaluation that finds the supply back (it cannot have moved before
    /// the return); below `LOGIC_OFF_V` the logic stops and the target and
    /// any pulse under way are lost.
    pub fn advance(&mut self, p: &ServoParams, t: f64, supply: f64) {
        self.advance_in(p, t, supply, true);
    }

    /// [`ServoState::advance`] in an evaluation that acts on edges
    /// (`acting`) or in a freeze pass (`Kernel::settle`, `acting` false).
    /// MEMLOSS3: the target and any pulse under way are lost only on a real
    /// fall: an acting evaluation that finds the supply below `LOGIC_OFF_V`
    /// after the logic was on. A freeze pass changes neither (at a reload
    /// its provisional 0 V solve wiped a valid decode).
    pub fn advance_in(&mut self, p: &ServoParams, t: f64, supply: f64, acting: bool) {
        let supply = supply.max(0.0);
        let dt = if self.powered { (t - self.at).max(0.0) } else { 0.0 };
        let reach = p.speed(supply) * dt;
        let travel = (self.target - self.angle).clamp(-reach, reach);
        self.angle = (self.angle + travel).clamp(p.min_angle, p.max_angle.max(p.min_angle));
        self.at = self.at.max(t);
        self.supply = supply;
        self.powered = supply >= p.min_op_v;
        if !acting {
            return;
        }
        let on = supply >= LOGIC_OFF_V;
        if self.logic_on && !on {
            self.rise_t = f64::NAN;
            self.pulse_ms = f64::NAN;
            self.target = self.angle;
        }
        self.logic_on = on;
    }

    /// Classic `applyEdge`: a rise records its time, a fall after it
    /// measures the HIGH width as the target. MEMLOSS3: while the logic is
    /// off nothing is decoded (the level is still followed), so a pulse
    /// whose rise came while off measures nothing.
    pub fn edge(&mut self, p: &ServoParams, level: bool, t: f64) {
        if level == self.last_sig {
            return;
        }
        self.last_sig = level;
        if !self.logic_on {
            return;
        }
        if level {
            self.rise_t = t;
        } else if self.rise_t.is_finite() && t >= self.rise_t {
            let (pulse, target) = p.target_of((t - self.rise_t) * 1000.0);
            self.pulse_ms = pulse;
            self.target = target.clamp(p.min_angle, p.max_angle.max(p.min_angle));
        }
    }

    /// After the edges: whether the shaft is moving. Every move, however
    /// short, runs at the rated speed to its arrival (MEMLOSS2 14a: the
    /// shaft never snaps; classic's whole-step commits are its recorded
    /// limit, not the shaft's physics).
    pub fn settle(&mut self, p: &ServoParams) {
        let err = self.target - self.angle;
        let speed = p.speed(self.supply);
        self.moving = err.abs() > 1e-9 && speed > 0.0;
        self.velocity = if self.moving { speed.copysign(err) } else { 0.0 };
    }

    /// The time the shaft reaches its target at the present speed.
    pub fn arrival(&self, p: &ServoParams) -> Option<f64> {
        let speed = p.speed(self.supply);
        (self.moving && speed > 0.0).then(|| self.at + (self.target - self.angle).abs() / speed)
    }

    /// Classic `servoLoadResistance`'s choice: the moving load while the
    /// shaft moves powered.
    pub fn loaded(&self) -> bool {
        self.moving && self.powered
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Classic's defaults (electromech-audio.ts, the catalog's vcc_range).
    fn classic() -> ServoParams {
        ServoParams { idle_r: 330.0, moving_r: 4.8 / 0.15, nominal_v: 4.8, min_op_v: 4.5, min_pulse_ms: 1.0, max_pulse_ms: 2.0, min_angle: 0.0, max_angle: 180.0, max_speed: 600.0, step_s: 1e-4 }
    }

    // p37-servo-classic.log (corpus servo_precision, h 100 us): supply
    // 4.97486 V idle, 4.91688 V under the 32 ohm moving load.
    const IDLE_V: f64 = 4.97486;
    const MOVING_V: f64 = 4.91688;

    #[test]
    fn first_pulse_decodes_to_classic_target() {
        let p = classic();
        let mut s = ServoState::default();
        s.edge(&p, true, 0.000_100);
        s.edge(&p, false, 0.000_100 + 1.53694e-3);
        assert!((s.pulse_ms - 1.53694).abs() < 1e-9, "{}", s.pulse_ms);
        assert!((s.target - 96.649).abs() < 1e-3, "{}", s.target);
        // A fall with no rise before it measures nothing.
        let mut t = ServoState::default();
        t.last_sig = true;
        t.edge(&p, false, 0.001);
        assert!(t.pulse_ms.is_nan() && t.target == 90.0);
        // Widths past the range clamp (classic Math.max/min).
        assert_eq!(p.target_of(0.3), (1.0, 0.0));
        assert_eq!(p.target_of(2.7), (2.0, 180.0));
    }

    #[test]
    fn travel_speed_follows_the_solved_supply() {
        let p = classic();
        assert!((p.speed(MOVING_V) - 614.61).abs() < 0.01, "{}", p.speed(MOVING_V));
        assert!((p.speed(IDLE_V) - 621.8575).abs() < 1e-3);
        assert_eq!(p.speed(4.49), 0.0);
        assert_eq!(p.speed(9.0), 900.0);
    }

    #[test]
    fn move_switches_the_load_for_classic_span() {
        // Classic: the fall in step 17, moving steps 17-124, idle from 125.
        let p = classic();
        let mut s = ServoState::default();
        s.advance(&p, 0.000_1, IDLE_V);
        s.edge(&p, true, 0.000_1);
        let fall = 0.000_1 + 1.53694e-3;
        s.advance(&p, fall, IDLE_V);
        s.edge(&p, false, fall);
        s.settle(&p);
        assert!(s.moving && s.loaded() && s.powered);
        // The board comes back at least every millisecond, under the load.
        let mut t = fall;
        let mut arrived = None;
        for _ in 0..40 {
            let next = s.arrival(&p).unwrap().min(t + 1e-3);
            s.advance(&p, next, MOVING_V);
            s.settle(&p);
            t = next;
            if !s.moving {
                arrived = Some(t);
                break;
            }
        }
        let arrived = arrived.expect("arrives");
        assert_eq!(s.angle, s.target);
        assert!(!s.loaded());
        // Classic arrives in step 125 (t 0.0125); the core within a step of it.
        assert!((arrived - 0.0125).abs() <= 1.5e-4, "{arrived}");
        let moving_steps = (arrived - fall) / 1e-4;
        assert!((106.0..=109.0).contains(&moving_steps), "{moving_steps}");
    }

    /// MEMLOSS2 14a: a re-measured pulse's jitter is a real (tiny) move, made
    /// at the rated speed, never snapped. Working: 1.53696 - 1.53694 ms is
    /// 2e-5 ms of the 1 ms span, 2e-5 x 180 = 0.0036 deg; at 621.8575 deg/s
    /// (600 x 4.97486 / 4.8) that takes 0.0036 / 621.8575 = 5.79 us, so the
    /// shaft moves, and draws the moving load, for 5.79 us and no longer.
    #[test]
    fn jitter_moves_the_shaft_for_microseconds() {
        let p = classic();
        let held = p.target_of(1.53694).1;
        let mut s = ServoState { target: held, angle: held, supply: IDLE_V, powered: true, at: 0.020, ..ServoState::default() };
        s.edge(&p, true, 0.020);
        let fall = 0.020 + 1.53696e-3;
        s.advance(&p, fall, IDLE_V);
        s.edge(&p, false, fall);
        s.settle(&p);
        assert!(s.moving && s.loaded());
        assert_eq!(s.angle, held);
        let err = s.target - held;
        assert!((err - 0.0036).abs() < 1e-6, "{err}");
        let arrive = s.arrival(&p).unwrap();
        assert!(((arrive - fall) - 5.789e-6).abs() < 1e-9, "{}", arrive - fall);
        s.advance(&p, arrive, IDLE_V);
        s.settle(&p);
        assert!(!s.moving && !s.loaded());
        assert_eq!(s.angle, s.target);
    }

    /// MEMLOSS2 14a: no move snaps, whatever the run's `h` (`step_s`): a move
    /// from rest of 1.5e-4 s at the present speed (0.0933 deg at 621.8575
    /// deg/s) runs for 1.5e-4 s at h 2e-4, 1e-4 and 5e-5 alike, the moving
    /// load on until it arrives. Classic's whole-step commits are its own
    /// recorded limit, not the shaft's physics.
    #[test]
    fn a_short_move_runs_at_rated_speed_at_any_h() {
        for step_s in [2e-4, 1e-4, 5e-5] {
            let p = ServoParams { step_s, ..classic() };
            let err = p.speed(IDLE_V) * 1.5e-4;
            let mut s = ServoState { target: 90.0 + err, supply: IDLE_V, powered: true, ..ServoState::default() };
            s.settle(&p);
            assert!(s.moving && s.loaded(), "h {step_s}");
            assert_eq!(s.angle, 90.0, "h {step_s}");
            assert!((s.arrival(&p).unwrap() - 1.5e-4).abs() < 1e-15, "h {step_s}");
        }
    }

    /// MEMLOSS2 14b (a): a servo whose logic stayed on (4 V: it decodes,
    /// but is below the 4.5 V operating minimum) holds its target, and moves
    /// from the moment the supply allows, not from its last evaluation
    /// before the return. Working: decoded at 4 V, last seen at 0.0998 s;
    /// the supply is 5 V from the evaluation at 0.1 s, so the shaft is still
    /// at 90 deg there and arrives 6.64875 / 625 = 10.638 ms later.
    #[test]
    fn the_move_starts_when_the_supply_returns() {
        let p = classic();
        let mut s = ServoState::default();
        s.edge(&p, true, 0.0);
        s.edge(&p, false, 1.5369375e-3);
        s.advance(&p, 0.0998, 4.0);
        s.settle(&p);
        assert!(!s.moving && s.angle == 90.0 && (s.target - 96.64875).abs() < 1e-9);
        s.advance(&p, 0.1, 5.0);
        s.settle(&p);
        assert_eq!(s.angle, 90.0);
        assert!(s.moving && s.loaded());
        let arrive = s.arrival(&p).unwrap();
        assert!((arrive - (0.1 + (s.target - 90.0) / 625.0)).abs() < 1e-15, "{arrive}");
    }

    /// MEMLOSS2 14b (b): below `LOGIC_OFF_V` the servo's logic stops: the
    /// target is lost (the shaft holds where it is), nothing is decoded,
    /// and after the return the servo waits for the first complete pulse:
    /// a pulse whose rise came before the return measures nothing.
    #[test]
    fn below_the_logic_level_the_target_is_lost() {
        let p = classic();
        let mut s = ServoState::default();
        s.edge(&p, true, 0.0);
        s.edge(&p, false, 1.5369375e-3);
        s.advance(&p, 0.01, 4.0);
        s.settle(&p);
        assert!((s.target - 96.64875).abs() < 1e-9);
        // The supply falls below the logic level: the target goes.
        s.advance(&p, 0.02, LOGIC_OFF_V - 0.5);
        s.settle(&p);
        assert!(s.pulse_ms.is_nan() && s.target == 90.0 && !s.moving);
        // A rise while off, the supply back before its fall: not a pulse.
        s.advance(&p, 0.0300, LOGIC_OFF_V - 0.5);
        s.edge(&p, true, 0.0300);
        s.advance(&p, 0.0301, LOGIC_OFF_V - 0.5);
        s.advance(&p, 0.0310, 5.0);
        s.edge(&p, false, 0.0310);
        s.settle(&p);
        assert!(s.pulse_ms.is_nan() && s.target == 90.0 && !s.moving);
        // The first complete pulse after the return decodes, and moves.
        s.advance(&p, 0.0500, 5.0);
        s.edge(&p, true, 0.0500);
        s.advance(&p, 0.0500 + 1.5369375e-3, 5.0);
        s.edge(&p, false, 0.0500 + 1.5369375e-3);
        s.settle(&p);
        assert!((s.target - 96.64875).abs() < 1e-9 && s.moving && s.angle == 90.0);
    }

    /// MEMLOSS3: a freeze pass (`advance_in` with `acting` false) at a
    /// reload reads the supply at 0 V before the first solve; the decode
    /// survives it, and the next acting evaluation at 5 V keeps it. Only an
    /// acting evaluation below `LOGIC_OFF_V` after the logic was on loses
    /// it. Working: decoded 1.5369375 ms = 96.64875 deg at 5 V, logic on.
    #[test]
    fn a_freeze_pass_at_0_v_keeps_the_decode() {
        let p = classic();
        let mut s = ServoState::default();
        s.edge(&p, true, 0.0);
        s.edge(&p, false, 1.5369375e-3);
        s.advance(&p, 1.6e-3, 5.0);
        s.advance_in(&p, 1.6e-3, 0.0, false);
        s.advance_in(&p, 1.6e-3, 5.0, true);
        s.settle(&p);
        assert!((s.pulse_ms - 1.5369375).abs() < 1e-12 && (s.target - 96.64875).abs() < 1e-9 && s.logic_on);
        s.advance_in(&p, 1.7e-3, 0.0, true);
        assert!(s.pulse_ms.is_nan() && s.target == s.angle && !s.logic_on);
    }

    #[test]
    fn unpowered_shaft_holds() {
        let p = classic();
        let mut s = ServoState::default();
        s.edge(&p, true, 0.0);
        s.edge(&p, false, 2e-3);
        s.advance(&p, 0.01, 3.0);
        s.settle(&p);
        assert_eq!(s.angle, 90.0);
        assert!(!s.moving && !s.powered && !s.loaded());
        assert_eq!(s.target, 180.0);
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for ServoParams {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.idle_r, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.moving_r, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.nominal_v, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.min_op_v, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.min_pulse_ms, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.max_pulse_ms, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.min_angle, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.max_angle, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.max_speed, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.step_s, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for ServoState {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.last_sig, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.rise_t, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pulse_ms, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.target, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.angle, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.velocity, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.moving, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.powered, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.supply, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.at, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.logic_on, w); }
        n
    }
}

impl crate::snapshot::HeapBytes for ServoSlot {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.pin, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.params, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.st, w); }
        n
    }
}
