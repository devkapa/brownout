//! SLEEP1 (release blocker 56): the ATmega328P's sleep modes and its
//! watchdog timer, per Atmel-42735B-ATmega328/P_Datasheet_Complete-11/2016
//! (the sections Microchip DS40002061B carries under the same numbers).
//! avr8js 0.21.0 runs SLEEP as a no-op and has no watchdog in `ArduinoMcu`;
//! a CPU with no peripherals attached (the lock-step harness) keeps that.
//!
//! Sleep (section 14): SLEEP with SMCR.SE set stops the CPU in the mode
//! SMCR.SM[2:0] selects (Table 14-2 p.67). Table 14-1 p.62 says which clock
//! domains keep running and which interrupts wake:
//! - Idle: every clock but clkCPU/clkFLASH; any enabled interrupt wakes.
//! - ADC Noise Reduction: clkADC and clkASY (Timer2 only when asynchronous,
//!   ASSR.AS2); wakes on INT0/INT1 level, pin change, Timer2 (asynchronous),
//!   SPM/EEPROM ready, ADC and the watchdog. Entering it starts a conversion
//!   when the ADC is enabled (14.5 p.63).
//! - Power-down and Standby: no generated clock; wakes on INT0/INT1 level,
//!   pin change and the watchdog.
//! - Power-save and Extended Standby: as Power-down, and Timer2 keeps
//!   counting (14.7 p.64: synchronously or asynchronously) and wakes.
//! "TWI address match" wakes in every mode, but only the TWI master is
//! modelled, so TWI wakes only from Idle. An interrupt wakes only with SREG's
//! I bit set (14.7 p.64 for Timer2; taken for every source): with I clear a
//! sleeping core waits for a reset.
//!
//! While asleep the board runs no instruction: it jumps from one running
//! clock event to the next (`sleep_advance`), and the clock events of the
//! stopped domains are held with their remaining cycles (`Power::frozen`), so
//! a stopped timer resumes where it stood. On a wake the start-up time runs
//! first (Table 13-4 p.52 from Power-down and Power-save: 16K CK on the
//! board's fuses; 14.8/14.9 p.65: six cycles from either Standby; none from
//! Idle or ADC Noise Reduction, whose oscillator runs), the stopped clocks
//! restart at its end, and then (14.2 p.62) "the MCU is then halted for four
//! cycles in addition to the start-up time, executes the interrupt routine,
//! and resumes execution from the instruction following SLEEP".
//!
//! The watchdog (15.8 p.76-81) counts its own 128 kHz oscillator (13.7 p.55,
//! a typical figure): Table 15-2's 2K..1024K oscillator cycles are 125 CPU
//! cycles each at 16 MHz. Table 15-1: WDE alone resets, WDIE alone
//! interrupts, both interrupt first and then reset (the vector clears WDIE).
//! The timed sequence (15.8.2 p.77): WDCE and WDE written together open a
//! four-cycle window in which WDE may be cleared and WDP changed. A watchdog
//! reset sets MCUSR.WDRF (15.9.1 p.79), which holds WDE set (15.9.2 p.81).
//! Modelling choices the datasheet leaves open: the counter stands at zero
//! while the watchdog is stopped and starts when WDE or WDIE turns it on;
//! WDR restarts it; after a watchdog reset it starts at the reset's release;
//! WDCE reads back 0.

use super::cpu::{ClockEvent, Cpu, EV_ADC_READ, EV_EEPROM_READY, EV_TIMER, EV_USART_RX_END, EV_USART_TX, EV_WDT};
use super::host::AVR_SLEEP_START_UP_CYCLES;
use super::interrupt::Interrupt;
use super::periph::CLOCK_HZ;

pub const SMCR: usize = 0x53;
pub const MCUSR: usize = 0x54;
pub const WDTCSR: usize = 0x60;
const ASSR: usize = 0xb6;
const AS2: u8 = 0x20;
const ADCSRA: usize = 0x7a;
const ADEN: u8 = 0x80;
const ADSC: u8 = 0x40;
const PRR: usize = 0x64;
const PRADC: u8 = 0x01;
const SE: u8 = 1;
pub const WDRF: u8 = 0x08;
const WDIF: u8 = 0x80;
const WDIE: u8 = 0x40;
const WDP3: u8 = 0x20;
const WDCE: u8 = 0x10;
pub const WDE: u8 = 0x08;
const WDP_LOW: u8 = 0x07;

/// Table 14-2 p.67 (100 and 101 are reserved: run as Idle, no clock stops).
pub const IDLE: u8 = 0;
pub const ADC_NOISE_REDUCTION: u8 = 1;
pub const POWER_DOWN: u8 = 2;
pub const POWER_SAVE: u8 = 3;
pub const STANDBY: u8 = 6;
pub const EXTENDED_STANDBY: u8 = 7;
/// `Power::mode` while the CPU runs.
pub const AWAKE: u8 = 0xff;

/// 14.2 p.62: the halt after the start-up, before the interrupt.
pub const WAKE_HALT_CYCLES: u64 = 4;
/// 14.8/14.9 p.65: "From Standby mode, the device wakes up in six clock cycles."
const STANDBY_START_UP_CYCLES: u64 = 6;
/// 13.7 p.55 and 15.8.2 p.76: the watchdog oscillator, typical.
pub const WDT_OSC_HZ: u64 = 128_000;
/// CPU cycles per watchdog oscillator cycle (exactly 125 at 16 MHz).
pub const WDT_CK_CYCLES: u64 = CLOCK_HZ as u64 / WDT_OSC_HZ;
/// SLEEP3: the chip's supply current per sleep mode at the board's 5 V /
/// 16 MHz, 25 C typical, read off Atmel-42735B section 34.1's figures
/// (pages 404-411; read-off precision and method in ship-logs/sleep3/NOTES.md).
/// The board draws them from its `5v` as its chip load (`CHIP_LOADS_A`),
/// the rest of the board's idle current (regulator, USB chip, power LED)
/// staying on. Figure 34-2 (active, external clock, 5.0 V at 16 MHz):
/// 9.67 mA +- 0.1. It is the awake chip's share of the board's idle current.
pub const ICC_ACTIVE_A: f64 = 9.67e-3;
/// Figure 34-7 (idle, 5.0 V at 16 MHz): 2.405 mA +- 0.03.
pub const ICC_IDLE_A: f64 = 2.405e-3;
/// Figure 34-11 (power-down, WDT off, 25 C at 5.0 V): 0.136 uA +- 0.01.
pub const ICC_POWER_DOWN_A: f64 = 0.136e-6;
/// Figure 34-13 (power-save, WDT off, 32 kHz TOSC crystal running, 25 C at
/// 5.0 V): 0.651 uA +- 0.01, the only power-save figure. It holds only while
/// ASSR.AS2 runs the Timer/Counter oscillator: 14.6 p.65, "If Timer/Counter2
/// is not using the asynchronous clock, the Timer/Counter Oscillator is
/// stopped during sleep", so power-save with AS2 clear (an Uno's or Nano's
/// usual case: no TOSC crystal) draws power-down's figure (`chip_load`).
pub const ICC_POWER_SAVE_A: f64 = 0.651e-6;
/// Figure 34-14 (standby, WDT off, 5.0 V) gives 1, 2, 4 and 6 MHz only
/// (resonator: 0.0540, 0.0733, 0.101, 0.1275 mA) and the datasheet states no
/// scaling for it: the least-squares line through the four, at 16 MHz,
/// 0.273 mA (an extrapolation: +- 0.02 mA).
pub const ICC_STANDBY_A: f64 = 0.273e-3;
/// 14.9 p.65: Extended Standby is Power-save with the oscillator running,
/// so standby plus what the 32 kHz oscillator adds (34-13 less 34-11) while
/// AS2 runs it, standby's figure with AS2 clear (`chip_load`).
pub const ICC_EXTENDED_STANDBY_A: f64 = ICC_STANDBY_A + (ICC_POWER_SAVE_A - ICC_POWER_DOWN_A);
/// Table 34-2 p.408-409 (the datasheet's stated scaling, "compared to Idle"):
/// an enabled ADC adds 22.1% of the idle current (Figure 34-7), in Idle and
/// in ADC Noise Reduction (clkADC runs, 14.4); ADEN set and PRR.PRADC clear.
pub const ICC_ADC_IDLE_A: f64 = 0.221 * ICC_IDLE_A;
/// Section 34.1 p.403: the watchdog's current is the difference of Figure
/// 34-12 (WDT on, 25 C at 5.0 V: 6.54 uA +- 0.1) and Figure 34-11.
pub const ICC_WDT_A: f64 = 6.54e-6 - ICC_POWER_DOWN_A;
/// ADC Noise Reduction stops clkCPU, clkIO and clkFLASH and keeps the
/// oscillator (Table 14-1): no figure; taken as standby's (oscillator on,
/// every clock off) plus the ADC (`ICC_ADC_IDLE_A`) when it is on.
pub const ICC_ADC_NOISE_REDUCTION_A: f64 = ICC_STANDBY_A;
/// The chip load, one board driver each (`devices::ics`), bit k of
/// `Cpu::chip_load`: a base per mode (awake, idle, ADC NR, power-down,
/// power-save, standby, extended standby), then the ADC and the watchdog.
/// Awake, the board's idle current is classic's (`ICC_ACTIVE_A` of it is
/// the chip's); the per-module currents awake (Table 34-2's active column)
/// are not added: they are inside that measured figure.
pub const CHIP_LOADS_A: [f64; 10] = [ICC_ACTIVE_A, ICC_IDLE_A, ICC_ADC_NOISE_REDUCTION_A, ICC_POWER_DOWN_A, ICC_POWER_SAVE_A, ICC_STANDBY_A, ICC_EXTENDED_STANDBY_A, ICC_ADC_IDLE_A, ICC_WDT_A, ICC_RESET_A];
/// RESETAREF (blocker 71): the reset supply current, 5.0 V at 16 MHz,
/// 2.02 mA +- 0.03 (Atmel-42735B Figure 34-46 p.426, 34.1.13: "excluding
/// current through the reset pull-up"; read off in SLEEP4 NOTES). Drawn
/// held in reset (RESET low, or the BOD between VBOT- and VBOT+ powered)
/// and through a reset's start-up time-out. Below VBOT- the board is
/// unpowered and its chip loads stamp nothing (the IC power gate): at 16 MHz
/// below 4.5 V Figure 34-46 has no curve (the 2.7 V one ends near 12 MHz,
/// outside the speed grade of 32.3), so no figure applies there.
pub const ICC_RESET_A: f64 = 2.02e-3;
/// RESETAREF: the chip-load bit of [`ICC_RESET_A`].
pub const LOAD_RESET: u16 = 1 << 9;
const LOAD_ADC: u16 = 1 << 7;
const LOAD_WDT: u16 = 1 << 8;
/// The SLEEP opcode: a program whose flash holds none never leaves Active
/// mode, so its board keeps classic's one idle resistor (`devices::ics`).
pub const SLEEP_OPCODE: u16 = 0x9588;

/// Table 16-1 p.82: WDT is vector 7, word 0x000C.
pub const WDT_VECTOR: u8 = 0x0c;
const WDT_INTERRUPT: Interrupt = Interrupt { address: WDT_VECTOR, flag_register: WDTCSR as u16, flag_mask: WDIF, enable_register: WDTCSR as u16, enable_mask: WDIE, constant: false, inverse_flag: false };

/// Table 16-1 vector words of the wake sources Table 14-1 sorts.
const V_INT1: u8 = 0x04;
const V_PCINT2: u8 = 0x0a;
const V_TIMER2_OVF: u8 = 0x12;
const V_ADC: u8 = 0x2a;
const V_EE_READY: u8 = 0x2c;
const V_SPM_READY: u8 = 0x32;

#[derive(Clone, Debug)]
pub struct Power {
    /// SMCR.SM of the SLEEP the core sleeps in, `AWAKE` while it runs.
    pub mode: u8,
    /// SLEEP has run; the next `enter_sleep` stops the clocks.
    pub entering: bool,
    /// Where the stopped clocks stopped (`enter_sleep`).
    pub slept_at: u64,
    /// The cycle the wake's start-up ends (`u64::MAX`: no wake yet).
    pub wake_at: u64,
    /// The stopped domains' clock events, `cycles` holding what was left.
    pub frozen: Vec<ClockEvent>,
    /// A watchdog system reset at this cycle waits for the board.
    pub reset_at: Option<u64>,
    /// The watchdog counts (WDE or WDIE set) from `wdt_from`.
    pub wdt_running: bool,
    pub wdt_from: u64,
    /// The WDCE window is open before this cycle.
    pub wdce_until: u64,
    /// SLEEP2: the board's boot reset address in words (its high fuse's
    /// BOOTRST and BOOTSZ), 0 for a bare chip, whose reset runs no
    /// bootloader (boot.rs).
    pub boot_start: u16,
    /// RESETAREF4 item 1: the cycle of this board's first watchdog reset
    /// that ran no bootloader (`boot_start` 0: none registered), carried
    /// across its watchdog resets (`AvrBoard::watchdog_reset`).
    pub boot_skip: Option<u64>,
    /// The cycle the PC first entered erased flash in the application section
    /// (`AvrBoard::note_erased`), `u64::MAX` for a chip with no sketch.
    pub erased_run: Option<u64>,
    /// SLEEP3: the chip load (`Cpu::chip_load`) from each sleep's and each
    /// wake's cycle, until the board takes it (`BoardHost::chip_load`).
    pub load_moves: Vec<(u64, u16)>,
}

impl Default for Power {
    fn default() -> Self {
        Power { mode: AWAKE, entering: false, slept_at: 0, wake_at: u64::MAX, frozen: Vec::new(), reset_at: None, wdt_running: false, wdt_from: 0, wdce_until: 0, boot_start: 0, boot_skip: None, erased_run: None, load_moves: Vec::new() }
    }
}

impl Power {
    pub fn copy_from(&mut self, src: &Self) {
        let Power { mode, entering, slept_at, wake_at, frozen, reset_at, wdt_running, wdt_from, wdce_until, boot_start, boot_skip, erased_run, load_moves } = src;
        self.mode = *mode;
        self.entering = *entering;
        self.slept_at = *slept_at;
        self.wake_at = *wake_at;
        self.frozen.clone_from(frozen);
        self.reset_at = *reset_at;
        self.wdt_running = *wdt_running;
        self.wdt_from = *wdt_from;
        self.wdce_until = *wdce_until;
        self.boot_start = *boot_start;
        self.boot_skip = *boot_skip;
        self.erased_run = *erased_run;
        self.load_moves.clone_from(load_moves);
    }
}

/// Whether a domain keeps clocking in `mode` (Table 14-1): `id` is the
/// clock event's. Only the on-chip peripherals clocked from the system
/// clock stop: the watchdog has its own oscillator, an EEPROM write is
/// self-timed and completes, and the parts on the board's pins (parts.rs
/// `EV_PIN_TARGET`, a sensor's answer) are not the chip's. A USART frame on
/// its way is held, not lost (the receiver is unclocked in hardware).
fn domain_runs(mode: u8, id: u32, assr: u8) -> bool {
    let clocked = (EV_TIMER..EV_TIMER + 3).contains(&id) || id == EV_ADC_READ || ((EV_USART_TX..=EV_USART_RX_END).contains(&id) && id != EV_EEPROM_READY);
    if !clocked {
        return true;
    }
    match mode {
        ADC_NOISE_REDUCTION => id == EV_ADC_READ || (id == EV_TIMER + 2 && assr & AS2 != 0),
        POWER_DOWN | STANDBY => false,
        POWER_SAVE | EXTENDED_STANDBY => id == EV_TIMER + 2,
        _ => true,
    }
}

/// Whether a pending interrupt wakes the core from `mode` (Table 14-1;
/// INT0/INT1 only as a level, note 3).
fn wakes(mode: u8, i: &Interrupt, assr: u8) -> bool {
    let a = i.address;
    let int_level = a <= V_INT1 && i.constant;
    let pin = int_level || (a > V_INT1 && a <= V_PCINT2) || a == WDT_VECTOR;
    let timer2 = a > WDT_VECTOR && a <= V_TIMER2_OVF;
    match mode {
        ADC_NOISE_REDUCTION => pin || (timer2 && assr & AS2 != 0) || a == V_ADC || a == V_EE_READY || a == V_SPM_READY,
        POWER_DOWN | STANDBY => pin,
        POWER_SAVE | EXTENDED_STANDBY => pin || timer2,
        _ => true,
    }
}

fn start_up(mode: u8) -> u64 {
    match mode {
        POWER_DOWN | POWER_SAVE => AVR_SLEEP_START_UP_CYCLES,
        STANDBY | EXTENDED_STANDBY => STANDBY_START_UP_CYCLES,
        _ => 0,
    }
}

/// Table 15-2 p.81: 2K << WDP oscillator cycles (WDP 10-15 reserved: the
/// longest).
fn wdt_period(wdtcsr: u8) -> u64 {
    let wdp = ((wdtcsr & WDP3) >> 2 | (wdtcsr & WDP_LOW)).min(9);
    (2048u64 << wdp) * WDT_CK_CYCLES
}

impl Cpu {
    /// SLEEP (instr.rs): with SMCR.SE set the core stops after this
    /// instruction. `irq_hold` keeps the tick that follows from serving an
    /// interrupt: one pending now wakes the core through the start-up, as any
    /// other.
    /// SLEEP3: which of `CHIP_LOADS_A` the chip draws now (bit k: load k).
    pub fn chip_load(&self) -> u16 {
        let mode = if self.pw.entering { AWAKE } else { self.pw.mode };
        let base = match mode {
            AWAKE => return 1,
            ADC_NOISE_REDUCTION => 2,
            POWER_DOWN => 3,
            // The Timer/Counter oscillator's share only while AS2 runs it (14.6).
            POWER_SAVE if self.data[ASSR] & AS2 != 0 => 4,
            POWER_SAVE => 3,
            STANDBY => 5,
            EXTENDED_STANDBY if self.data[ASSR] & AS2 != 0 => 6,
            EXTENDED_STANDBY => 5,
            _ => 1,
        };
        let adc = self.data[ADCSRA] & ADEN != 0 && self.data[PRR] & PRADC == 0;
        let mut bits = 1 << base;
        if adc && base <= 2 {
            bits |= LOAD_ADC;
        }
        if self.pw.wdt_running {
            bits |= LOAD_WDT;
        }
        bits
    }

    pub fn sleep_instruction(&mut self) {
        let smcr = self.data[SMCR];
        if smcr & SE == 0 || !self.p.attached {
            return;
        }
        self.pw.mode = (smcr >> 1) & 7;
        self.pw.entering = true;
        self.pw.wake_at = u64::MAX;
        self.halted = true;
        self.irq_hold = true;
    }

    /// Stops the mode's clocks: their pending events are held with the
    /// cycles they had left. ADC Noise Reduction starts a conversion.
    pub fn enter_sleep(&mut self) {
        self.pw.entering = false;
        let now = self.cycles;
        self.pw.slept_at = now;
        let (mode, assr) = (self.pw.mode, self.data[ASSR]);
        let mut i = 0;
        while i < self.clock_events.len() {
            let ev = self.clock_events[i];
            if domain_runs(mode, ev.id, assr) {
                i += 1;
            } else {
                self.clock_events.remove(i);
                self.pw.frozen.push(ClockEvent { cycles: ev.cycles.saturating_sub(now), ..ev });
            }
        }
        let load = self.chip_load();
        self.pw.load_moves.push((now, load));
        if mode == ADC_NOISE_REDUCTION && self.p.adc.as_ref().is_some_and(|a| !a.converting) && self.data[ADCSRA] & ADEN != 0 {
            let old = self.data[ADCSRA];
            self.hook_adcsra(old | ADSC, old);
        }
    }

    fn wake_pending(&self) -> bool {
        if !self.interrupts_enabled() || self.next_interrupt < 0 {
            return false;
        }
        let (mode, assr) = (self.pw.mode, self.data[ASSR]);
        (self.next_interrupt as usize..=self.max_interrupt).any(|a| self.pending_interrupts[a].as_ref().is_some_and(|i| wakes(mode, i, assr)))
    }

    /// Asleep, runs the clocks that run up to `stop_at`, a wake or a pin
    /// change, whichever comes first, with no instruction. On a wake it
    /// restarts the stopped clocks, halts four cycles and serves the pending
    /// interrupt (or none, if it went: the instruction after SLEEP runs).
    /// Returns at once while a watchdog reset waits.
    pub fn sleep_advance(&mut self, stop_at: u64) {
        while self.pw.reset_at.is_none() && self.cycles < stop_at {
            if self.pw.wake_at == u64::MAX && self.wake_pending() {
                self.pw.wake_at = self.cycles + start_up(self.pw.mode);
            }
            if self.cycles >= self.pw.wake_at {
                self.wake();
                return;
            }
            let mut next = stop_at.min(self.pw.wake_at);
            if let Some(ev) = self.clock_events.first() {
                next = next.min(ev.cycles.max(self.cycles));
            }
            self.cycles = next;
            while let Some(&ev) = self.clock_events.first() {
                if ev.cycles > self.cycles || self.pw.reset_at.is_some() {
                    break;
                }
                self.clock_events.remove(0);
                self.dispatch_event(ev);
            }
            if !self.p.events.is_empty() {
                return;
            }
        }
    }

    fn wake(&mut self) {
        let now = self.cycles;
        let (mode, assr) = (self.pw.mode, self.data[ASSR]);
        let slept = now - self.pw.slept_at;
        for t in 0..self.p.timers.len() {
            if !domain_runs(mode, EV_TIMER + t as u32, assr) && self.p.timers[t].divider != 0 {
                self.p.timers[t].last_cycle += slept as i64;
            }
        }
        for ev in std::mem::take(&mut self.pw.frozen) {
            let due = now + ev.cycles;
            let at = self.clock_events.iter().position(|e| e.cycles >= due).unwrap_or(self.clock_events.len());
            self.clock_events.insert(at, ClockEvent { cycles: due, ..ev });
        }
        self.pw.mode = AWAKE;
        self.pw.wake_at = u64::MAX;
        self.pw.load_moves.push((now, self.chip_load()));
        self.halted = false;
        self.cycles += WAKE_HALT_CYCLES;
        self.tick();
    }

    /// True while asleep in a mode that stops clkIO (every mode but Idle):
    /// INT0/INT1's edge detection is clocked and sets no flag then.
    pub fn sleep_stops_io(&self) -> bool {
        self.halted && self.pw.mode != AWAKE && self.pw.mode != IDLE && self.pw.mode & 6 != 4
    }

    // ---- the watchdog ------------------------------------------------------

    /// WDTCSR's write hook (attached by `attach_watchdog`).
    pub(crate) fn hook_wdtcsr(&mut self, value: u8) {
        let old = self.data[WDTCSR];
        let now = self.cycles;
        let mut v = old & !WDIE | value & WDIE;
        if value & WDIF != 0 {
            v &= !WDIF;
        }
        if now < self.pw.wdce_until {
            v = v & !(WDE | WDP3 | WDP_LOW) | value & (WDE | WDP3 | WDP_LOW);
            self.pw.wdce_until = 0;
        } else if value & (WDCE | WDE) == WDCE | WDE {
            self.pw.wdce_until = now + 4;
            v |= WDE;
        } else {
            v |= value & WDE;
        }
        if self.data[MCUSR] & WDRF != 0 {
            v |= WDE;
        }
        self.data[WDTCSR] = v;
        if v & WDIF == 0 {
            self.clear_interrupt(WDT_INTERRUPT, false);
        }
        self.update_interrupt_enable(WDT_INTERRUPT, v);
        self.wdt_schedule();
    }

    /// (Re)schedules the timeout from `wdt_from`, starting the count when
    /// the watchdog turns on.
    pub fn wdt_schedule(&mut self) {
        self.clear_clock_event(EV_WDT);
        let v = self.data[WDTCSR];
        let running = self.p.attached && v & (WDE | WDIE) != 0;
        if running && !self.pw.wdt_running {
            self.pw.wdt_from = self.cycles;
        }
        self.pw.wdt_running = running;
        if running {
            let due = self.pw.wdt_from + wdt_period(v);
            self.add_clock_event(EV_WDT, due as i64 - self.cycles as i64);
        }
    }

    /// WDR: the count restarts.
    pub fn wdt_restart(&mut self) {
        if self.pw.wdt_running {
            self.pw.wdt_from = self.cycles;
            self.wdt_schedule();
        }
    }

    /// The timeout, at its due cycle `at` (Table 15-1).
    pub(crate) fn wdt_timeout(&mut self, at: u64) {
        let v = self.data[WDTCSR];
        if v & WDE != 0 && (v & WDIE == 0 || v & WDIF != 0) {
            self.pw.reset_at = Some(at);
            self.halted = true;
            return;
        }
        if v & WDIE != 0 {
            self.set_interrupt_flag(WDT_INTERRUPT);
        }
        self.pw.wdt_from = at;
        self.wdt_schedule();
    }

    /// The WDT vector was taken: in Interrupt and System Reset mode the
    /// hardware clears WDIE (15.9.2 p.80), so the next timeout resets.
    pub(crate) fn wdt_vector_taken(&mut self) {
        if self.data[WDTCSR] & WDE != 0 {
            self.data[WDTCSR] &= !WDIE;
        }
    }
}

// ---- W2a: heap bytes (generated by core/scripts/gen_heap_bytes.py; regenerate, do not edit) ----

impl crate::snapshot::HeapBytes for Power {
    #[allow(unused_mut, unused_variables)]
    fn heap_bytes(&self, w: &mut crate::snapshot::Walk) -> usize {
        let mut n = 0;
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.mode, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.entering, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.slept_at, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.wake_at, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.frozen, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.reset_at, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.wdt_running, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.wdt_from, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.wdce_until, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.boot_start, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.boot_skip, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.erased_run, w); }
        { n += crate::snapshot::HeapBytes::heap_bytes(&self.load_moves, w); }
        n
    }
}
