//! PICO2C (blocker 69): the instruction interleave of a two-core MCU, shared
//! by every dual-core port (the RP2040 now, the ESP32-S3 next).
//!
//! Each core keeps a local time: the instant its next instruction starts.
//! The scheduler runs one instruction at a time on the runnable core whose
//! time is smaller, core 0 first on a tie (which also gives the RP2040's
//! "core 0 wins" spinlock rule, datasheet 2.3.1.3 p.30). The instruction's
//! effects land at that core's time, which is the shared clock's: the clock
//! is ticked to the smaller runnable time after each instruction, so the
//! clock, the peripherals and the pin edges stay monotonic and the two
//! cores are never more than one instruction apart.
//!
//! A sleeping core (WFI/WFE) is not runnable and costs nothing per
//! instruction. One woken by the other core or by a peripheral starts again
//! at the clock as it stands when the scheduler next looks: the end of the
//! instruction (or the clock tick) during which the wake happened.
//!
//! No state lives here: a port keeps the times in its machine, so a cloned
//! machine (a snapshot) replays the same choices bit for bit.

/// A two-core machine the interleave can drive.
pub trait DualCore {
    /// Whether core `k` can run an instruction now (present, out of reset,
    /// not asleep).
    fn runnable(&self, k: usize) -> bool;
    /// Core `k`'s local time in ns, `NaN` once it was seen asleep.
    fn time(&self, k: usize) -> f64;
    fn set_time(&mut self, k: usize, t: f64);
    /// Makes core `k` the one `step_active` runs.
    fn switch_to(&mut self, k: usize);
    /// Runs one instruction on the active core and returns the ns it took;
    /// `None` when a stop cut it short (nothing ran, the clock stays).
    fn step_active(&mut self) -> Option<f64>;
    /// The shared clock in ns.
    fn now(&self) -> f64;
    /// Ticks the shared clock (and every alarm due on the way) to `t`.
    fn tick_to(&mut self, t: f64);
}

/// One scheduling turn. Returns false, running nothing, when neither core
/// is runnable.
pub fn dual_step<D: DualCore>(d: &mut D) -> bool {
    let now = d.now();
    let mut r = [false; 2];
    for (k, rk) in r.iter_mut().enumerate() {
        *rk = d.runnable(k);
        if !*rk {
            d.set_time(k, f64::NAN);
        } else if d.time(k).is_nan() {
            d.set_time(k, now);
        }
    }
    let k = match r {
        [true, true] => usize::from(d.time(1) < d.time(0)),
        [true, false] => 0,
        [false, true] => 1,
        [false, false] => return false,
    };
    // A tick that ended early (an event that woke a sleeping core) leaves
    // the clock short of the next core's time: tick on first, and look
    // again, since what woke may now be the earlier core.
    if d.time(k) > now {
        d.tick_to(d.time(k));
        return true;
    }
    d.switch_to(k);
    let Some(dt) = d.step_active() else { return true };
    let tk = d.time(k) + dt;
    d.set_time(k, tk);
    let o = 1 - k;
    let to = d.time(o);
    let target = if d.runnable(o) && !to.is_nan() { tk.min(to) } else { tk };
    if target > d.now() {
        d.tick_to(target);
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Two cores whose instructions take a fixed number of ns each; records
    /// the order they ran in.
    struct Toy {
        t: [f64; 2],
        cost: [f64; 2],
        active: usize,
        clock: f64,
        log: Vec<(usize, f64)>,
        asleep: [bool; 2],
    }

    impl DualCore for Toy {
        fn runnable(&self, k: usize) -> bool {
            !self.asleep[k]
        }
        fn time(&self, k: usize) -> f64 {
            self.t[k]
        }
        fn set_time(&mut self, k: usize, t: f64) {
            self.t[k] = t;
        }
        fn switch_to(&mut self, k: usize) {
            self.active = k;
        }
        fn step_active(&mut self) -> Option<f64> {
            self.log.push((self.active, self.clock));
            Some(self.cost[self.active])
        }
        fn now(&self) -> f64 {
            self.clock
        }
        fn tick_to(&mut self, t: f64) {
            assert!(t >= self.clock);
            self.clock = t;
        }
    }

    #[test]
    fn the_earlier_core_runs_and_core_0_wins_a_tie() {
        // Core 0 at 8 ns per instruction, core 1 at 16 ns (closed form: core
        // 0 runs at 0, 8, 16, 24; core 1 at 0, 16; ties go to core 0).
        let mut d = Toy { t: [0.0, 0.0], cost: [8.0, 16.0], active: 0, clock: 0.0, log: vec![], asleep: [false; 2] };
        for _ in 0..6 {
            assert!(dual_step(&mut d));
        }
        assert_eq!(d.log, vec![(0, 0.0), (1, 0.0), (0, 8.0), (0, 16.0), (1, 16.0), (0, 24.0)]);
    }

    #[test]
    fn a_sleeping_core_is_skipped_and_wakes_at_the_clock() {
        let mut d = Toy { t: [0.0, 0.0], cost: [8.0, 8.0], active: 0, clock: 0.0, log: vec![], asleep: [false, true] };
        for _ in 0..3 {
            dual_step(&mut d);
        }
        assert_eq!(d.log, vec![(0, 0.0), (0, 8.0), (0, 16.0)]);
        assert!(d.t[1].is_nan());
        d.asleep[1] = false;
        dual_step(&mut d);
        dual_step(&mut d);
        // Core 1 restarts at the clock (24 ns), after core 0 on the tie.
        assert_eq!(&d.log[3..], &[(0, 24.0), (1, 24.0)]);
        d.asleep = [true, true];
        assert!(!dual_step(&mut d));
    }
}
