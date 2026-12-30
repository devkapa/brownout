//! PICO2C-F (blocker 74): the resets that restart a running RP2040.
//!
//! RP2040 Datasheet (build 17/12/2026), "p." the printed page:
//! - 4.7.1 p.520: the watchdog is reset by rst_n_run only, so a reset it
//!   fires keeps the watchdog itself; it feeds the power-on state machine
//!   (PSM) and the reset controller (RESETS), each with its own WDSEL.
//! - 4.7.4 p.521: the eight scratch registers survive every reset but a
//!   rst_n_run (RUN pin, DVDD); the boot ROM reads scratch4-7 on boot.
//! - Table 569 p.523: REASON TIMER (bit 0) or FORCE (bit 1), kept.
//! - 2.13.2 Figure 27 p.165-166: the PSM sequence: ring oscillator, crystal
//!   oscillator, clock generators, reset controller, chip-level reset and
//!   voltage regulator, XIP, ROM / SRAM, bus fabric, processor complex.
//! - 2.13.4 p.166: a block selected in PSM WDSEL resets, "every peripheral
//!   after it in the power-on sequence will also be reset". Table 200
//!   p.168 gives the bits. Within ROM / SRAM and within the processor
//!   complex (SIO, PROC0, PROC1) the figure gives no order; the bit order is
//!   taken. Either way any PSM selection restarts both cores.
//! - 2.13.1 p.165: clk_ref and clk_sys dividers are on rst_n_run and keep
//!   running through a PSM restart; the model's clock block has no divider
//!   state that times anything, so CLOCKS resets as a whole.
//! - 2.14.1 p.169: every RESETS peripheral is held in reset at power-up, so
//!   resetting the RESETS block resets every one of them; Table 204 p.172
//!   (RESETS WDSEL) selects peripherals one by one.
//! - 2.8.1.1 p.131 (watchdog boot) and pico-bootrom-rp2040
//!   `bootrom/bootrom_rt0.S`: core 0 restarts at scratch7 with MSP scratch6
//!   when scratch4 is 0xb007c0d3 and scratch5 is scratch7 ^ -0xb007c0d3
//!   (scratch4 is then zeroed); otherwise the ROM copies the 256-byte boot
//!   stage 2 into SRAM5 at 0x20041f00 and runs the flash from 0x10000000.
//!
//! - 2.4.2.9 p.71: AIRCR.SYSRESETREQ (Table 108 p.89): "The NVIC only
//!   resets the Cortex-M0+ processor core (not the Debug or PMU)"; each
//!   core has its own NVIC (2.3.2 p.64), so the request restarts the core
//!   that wrote it and nothing else: no peripheral, no SIO, no other core,
//!   no watchdog REASON (review R-B). The restarted core boots the ROM as
//!   after any processor reset: core 0 takes the watchdog-boot vector or
//!   boot2 (below), core 1 goes to `wait_for_vector`.
//!
//! - A restarted core's NVIC (pending cleared, Table 95 p.82) sees each
//!   level-sensitive line still high as pending again at once (Arm
//!   Cortex-M0+ Devices Generic User Guide, ARM DUI 0662B, 4.2.6 "Hardware
//!   and software control of interrupts", p.4-6: pending when "The NVIC
//!   detects that the interrupt signal is asserted and the corresponding
//!   interrupt is not active"); `line_levels` gives the lines (Table 81
//!   p.62).
//!
//! - 2.12.5 p.164, 2.13.1 p.165: RUN low holds the whole chip in reset
//!   through rst_n_run, the watchdog and its scratch included (4.7.1 p.520,
//!   4.7.4 p.521); SRAM and flash keep their contents; REASON reads 0
//!   (Table 569 p.523). The host's reset of a Pico is a RUN pulse (R-E);
//!   CHIP_RESET HAD_RUN is not modelled (the model has no VREG_AND_CHIP_RESET
//!   state).
//! - The host's "upload" (R-E): what the boot ROM does after a UF2 has been
//!   written to flash. pico-bootrom-rp2040 (ef22cd8e) `bootrom/virtual_disk.c`
//!   `_write_uf2_page_complete`: once every block is written,
//!   `safe_reboot(0, SRAM_END, 1000)` (`usb_boot_device.c`: it is
//!   `watchdog_reboot`), and `usb_device_tiny/runtime.c` `watchdog_reboot`:
//!   PSM WDSEL every block but ROSC and XOSC, scratch4 = 0 (pc 0: no vector),
//!   LOAD = 1000 * 1000, TICK 12 cycles, CTRL ENABLE. Entering BOOTSEL to
//!   take the upload is itself a RUN pulse (or a power-up), so the upload is
//!   a RUN pulse, those writes, and the counter reaching zero: a watchdog
//!   reset with REASON TIMER that boots the flash through boot2.
//!
//! Model choices, all stated where they apply: the RESETS register holds
//! nothing in reset (the port's, from rp2040js), so a reset peripheral runs
//! again from its reset state at once, where the chip holds it until the
//! program releases it (the TIMER counts from 0 from the reset's instant);
//! the restart takes no time
//! (the chip runs the boot ROM and boot2 first: blocker 75 runs the real
//! code instead); SRAM, flash and the USB DPRAM keep their contents; a
//! block's reset state is its state in a freshly built machine (the same
//! power-on the rest of the port uses), so where that departs from the
//! datasheet (RESETS.RESET reads 0, rp2040js's value, where the chip holds
//! 0x01ffffff) the restart departs the same way.

use super::clock::AlarmId;
use super::periph::Periph;
use super::sio::{Sio, NUM_GPIO, NUM_QSPI, PAD_RESET_GPIO, PAD_RESET_QSPI};
use super::Rp2040;

/// PSM WDSEL bits (Table 200 p.168) in power-on order (Figure 27 p.165).
const PSM_SEQUENCE: [u32; 17] = [0, 1, 2, 3, 13, 12, 5, 6, 7, 8, 9, 10, 11, 4, 14, 15, 16];
const PSM_XOSC: u32 = 1 << 1;
const PSM_CLOCKS: u32 = 1 << 2;
const PSM_RESETS: u32 = 1 << 3;
const PSM_BUSFABRIC: u32 = 1 << 4;
const PSM_XIP: u32 = 1 << 12;
const PSM_SIO: u32 = 1 << 14;
const PSM_PROC0: u32 = 1 << 15;
const PSM_PROC1: u32 = 1 << 16;
/// RESETS bits (Table 202 p.171): 0 ADC .. 24 USBCTRL.
const RESETS_ALL: u32 = 0x01ff_ffff;
/// Every PSM block (Table 200 p.168), and every one but ROSC and XOSC (the
/// boot ROM's `watchdog_reboot`, as pico-sdk's).
const PSM_ALL: u32 = 0x1_ffff;
const PSM_ALL_BUT_OSCILLATORS: u32 = PSM_ALL & !0b11;
/// The watchdog-boot magic (2.8.1.1 p.131).
const WATCHDOG_BOOT_MAGIC: u32 = 0xb007_c0d3;
/// Boot stage 2: the first 256 bytes of flash, copied to the top of SRAM5.
const BOOT2_SRAM: u32 = 0x2004_1f00;
const BOOT2_BYTES: usize = 256;
const XIP_BASE: u32 = 0x1000_0000;
const SRAM_BASE: u32 = 0x2000_0000;

/// The PSM blocks a WDSEL value resets: each selected block and every one
/// after it in the sequence (2.13.4 p.166).
pub(crate) fn psm_cascade(wdsel: u32) -> u32 {
    let mut out = 0;
    let mut on = false;
    for b in PSM_SEQUENCE {
        on |= wdsel & (1 << b) != 0;
        if on {
            out |= 1 << b;
        }
    }
    out
}

impl Rp2040 {
    /// The watchdog fired: resets what the PSM and RESETS WDSEL registers
    /// select (module doc). Returns whether anything reset; with both
    /// zero nothing does (PICOWDG's rule).
    pub(crate) fn watchdog_system_reset(&mut self) -> bool {
        let psm = psm_cascade(self.periph.psm.wdsel);
        let selected = self.periph.resets.wdsel;
        if psm == 0 && selected == 0 {
            return false;
        }
        let resets = if psm & PSM_RESETS != 0 { RESETS_ALL } else { selected };
        self.system_reset(psm, resets);
        true
    }

    /// The level of each peripheral IRQ line (Table 81 p.62) at core `k`'s
    /// NVIC, as the peripherals' `*_check_interrupts` drive them. XIP_IRQ
    /// (6), IO_IRQ_QSPI (14), CLOCKS_IRQ (17) and RTC_IRQ (25) are never
    /// driven by the model.
    pub(crate) fn line_levels(&self, k: usize) -> u32 {
        let p = &self.periph;
        let mut l = p.timer.int_status() & 0xf;
        let mut set = |irq: u32, on: bool| {
            if on {
                l |= 1 << irq;
            }
        };
        set(4, p.pwm.int_status() != 0);
        set(5, p.usb.int_status() != 0);
        for (i, pio) in p.pio.iter().enumerate() {
            set(7 + 2 * i as u32, pio.irq0_int_status() != 0);
            set(8 + 2 * i as u32, pio.irq1_int_status() != 0);
        }
        set(11, p.dma.int_status0() != 0);
        set(12, p.dma.int_status1() != 0);
        set(13, self.io_bank0_level(k));
        set(15, self.fifo_irq[0]);
        set(16, self.fifo_irq[1]);
        for i in 0..2 {
            set(18 + i as u32, p.spi[i].int_status() != 0);
            set(20 + i as u32, p.uart[i].int_status & p.uart[i].int_mask != 0);
            set(23 + i as u32, p.i2c[i].int_status() != 0);
        }
        set(22, p.adc.int_status() != 0);
        l
    }

    /// The running core's NVIC, just reset, latches the lines still high
    /// (module doc). Its NVIC enables nothing and its SCR is 0, so there is
    /// no request to time and no event (`set_interrupt_one`'s other work).
    pub(crate) fn relatch_lines(&mut self) {
        let l = self.line_levels(self.active as usize);
        self.cpu.pending_interrupts = l;
        if l != 0 {
            self.cpu.interrupts_updated = true;
        }
    }

    /// A RUN pulse (module doc): the whole chip, the watchdog, its scratch
    /// and the PSM's own registers with it, resets; SRAM and flash keep.
    /// ZERO TIME: the pulse's length and the chip's restart take none here
    /// (the restart's boot ROM gap is blocker 75's).
    pub fn run_reset(&mut self) {
        self.cancel_alarms(|a| matches!(a, AlarmId::Watchdog | AlarmId::WatchdogForce | AlarmId::CoreReset(_)));
        let fresh = Periph::new();
        self.periph.watchdog = fresh.watchdog.clone();
        self.periph.psm = fresh.psm.clone();
        // RUN releases every PSM block, the processors included (FRCE_OFF
        // reset above), so both cores restart.
        self.system_reset(PSM_ALL, RESETS_ALL);
    }

    /// The host's upload (module doc): a RUN pulse into the boot ROM's USB
    /// boot, the ROM's `watchdog_reboot(0, SRAM_END, 1000)` writes, then
    /// the BOOTSEL span in simulated time: the counter counts down from
    /// LOAD at two a 1 us tick (DS 4.7.3 p.520, RP2040-E1 p.609), so the
    /// watchdog reset (REASON TIMER, the flash boot through boot2) lands
    /// 500 ms after the call, when its alarm fires. Until then core 0 sits
    /// in the ROM (`bootrom_main.c:184-212` `_usb_boot`, IRQ-driven USB
    /// over `async_task_worker`): the program does not run; here core 0
    /// sleeps as a WFI with no interrupt enabled, and the ROM drives no
    /// user GPIO (`bootrom_main.c:254` `_usb_boot(0, 0)`: no activity pin),
    /// so the pins stay as the RUN pulse left them.
    ///
    /// ZERO TIME (no source times them): entering BOOTSEL, the host's USB
    /// enumeration, the UF2 copy and the flash writes all land at the
    /// call's instant; the countdown alone takes simulated time. The ROM's
    /// own SRAM use there (its stack below SRAM_END) is within the 256
    /// bytes boot2 overwrites at the reset; `bootrom_main.c:199` clears the
    /// USB DPRAM, done here.
    pub fn upload_reset(&mut self) {
        self.run_reset();
        self.dpram.fill(0);
        let w = |m: &mut Self, offset: u32, value: u32| m.watchdog_write(offset, value);
        // runtime.c:75-98 (`watchdog_reboot`).
        self.periph.psm.wdsel = PSM_ALL_BUT_OSCILLATORS;
        w(self, 0x1c, 0); // SCRATCH4: no vector (pc 0)
        w(self, 0x04, 1000 * 1000); // LOAD: delay_ms * 1000
        w(self, 0x2c, 12 | (1 << 9)); // TICK: 12 cycles of the 12 MHz clk_ref, enabled
        w(self, 0x00, 1 << 30); // CTRL ENABLE: the alarm at LOAD / 2 us
        self.with_core(0, |m| {
            m.cpu.waiting = true;
            m.cpu.wfe_wait = false;
        });
    }

    /// AIRCR.SYSRESETREQ from core `k` (module doc): only that core's
    /// processor restarts. Returns whether it did (core 1 held in reset by
    /// PSM FRCE_OFF since the write, or absent, does not).
    pub(crate) fn core_reset_request(&mut self, k: usize) -> bool {
        if k == 0 {
            self.core0_restart();
            return true;
        }
        if self.other.is_none() || self.core1_held {
            return false;
        }
        // Core 1 boots its ROM for real, to its WFE wait (R-A).
        self.core1_power_on();
        self.halt(super::Stop::Core1Wake);
        true
    }

    /// Resets the PSM blocks `psm` (already cascaded) and the RESETS
    /// peripherals `resets`, then restarts the cores the PSM set names.
    pub(crate) fn system_reset(&mut self, psm: u32, resets: u32) {
        let fresh = Periph::new();
        for bit in 0..25 {
            if resets & (1 << bit) != 0 {
                self.resets_block_reset(bit, &fresh);
            }
        }
        if psm & PSM_RESETS != 0 {
            self.periph.resets = fresh.resets.clone();
        }
        if psm & PSM_XOSC != 0 {
            self.periph.xosc = fresh.xosc.clone();
        }
        if psm & PSM_CLOCKS != 0 {
            self.periph.clocks = fresh.clocks.clone();
        }
        // ROSC, ROM, SRAM, VREG_AND_CHIP_RESET: no state the model keeps
        // (SRAM keeps its contents). The bus fabric's performance counters
        // are BUSCTRL's, a RESETS peripheral.
        let _ = PSM_BUSFABRIC;
        if psm & PSM_XIP != 0 {
            self.periph.ssi = fresh.ssi.clone();
        }
        if psm & PSM_SIO != 0 {
            self.sio_reset();
        }
        if psm & PSM_PROC0 != 0 {
            self.core0_restart();
        }
        if psm & PSM_PROC1 != 0 && self.other.is_some() && self.periph.psm.frce_off & PSM_PROC1 == 0 {
            // Core 1 boots its ROM for real, to its WFE wait (R-A).
            self.core1_power_on();
            self.halt(super::Stop::Core1Wake);
        }
        for i in 0..NUM_GPIO {
            self.gpio_check_for_updates(i);
        }
    }

    /// Cancels every alarm `pred` names.
    fn cancel_alarms(&mut self, pred: impl Fn(AlarmId) -> bool) {
        self.clock.alarms.retain(|&(a, _)| !pred(a));
    }

    /// Sets the DMA request lines `lines` to their power-on levels.
    fn dreq_reset(&mut self, fresh: &Periph, lines: std::ops::Range<u32>) {
        for c in lines {
            match (self.periph.dma.dreq[c as usize], fresh.dma.dreq[c as usize]) {
                (false, true) => self.dma_set_dreq(c),
                (true, false) => self.dma_clear_dreq(c),
                _ => {}
            }
        }
    }

    /// One RESETS peripheral (Table 202 p.171) back to its power-on state,
    /// its alarms cancelled, its interrupt and DMA request lines re-driven.
    fn resets_block_reset(&mut self, bit: u32, fresh: &Periph) {
        match bit {
            0 => {
                // ADC. The channel inputs are the circuit's, not the block's.
                self.cancel_alarms(|a| matches!(a, AlarmId::AdcSample | AlarmId::AdcMulti));
                let values = self.periph.adc.channel_values;
                self.periph.adc = fresh.adc.clone();
                self.periph.adc.channel_values = values;
                self.dreq_reset(fresh, 36..37);
                self.adc_check_interrupts();
            }
            1 => self.periph.busctrl = fresh.busctrl.clone(),
            2 => {
                self.cancel_alarms(|a| matches!(a, AlarmId::Dma(_)));
                let dreq = self.periph.dma.dreq;
                self.periph.dma = fresh.dma.clone();
                self.periph.dma.dreq = dreq;
                self.dma_reset_channels();
                self.dma_check_interrupts();
            }
            3 | 4 => {
                let i = (bit - 3) as usize;
                self.periph.i2c[i] = fresh.i2c[i].clone();
                self.dreq_reset(fresh, 32 + 2 * i as u32..34 + 2 * i as u32);
                self.i2c_check_interrupts(i);
            }
            5 => {
                // IO_BANK0: function selects and interrupt masks. The INTR
                // edge latches clear; the level bits follow the inputs.
                for p in self.sio.gpio.iter_mut() {
                    p.ctrl = 0x1f;
                    p.irq_enable_mask = 0;
                    p.irq_force_mask = 0;
                    p.irq1_enable_mask = 0;
                    p.irq1_force_mask = 0;
                    p.irq_status &= 0b0011;
                }
                self.io_update_interrupt();
            }
            6 => {
                for p in self.sio.qspi.iter_mut() {
                    p.ctrl = 0x1f;
                    p.irq_enable_mask = 0;
                    p.irq_force_mask = 0;
                    p.irq_status &= 0b0011;
                }
            }
            8 => {
                for p in self.sio.gpio.iter_mut() {
                    p.pad_value = PAD_RESET_GPIO;
                }
                self.periph.io.voltage_select[0] = fresh.io.voltage_select[0];
            }
            9 => {
                for (i, p) in self.sio.qspi.iter_mut().enumerate().take(NUM_QSPI) {
                    p.pad_value = PAD_RESET_QSPI[i];
                }
                self.periph.io.voltage_select[1] = fresh.io.voltage_select[1];
            }
            10 | 11 => {
                let p = (bit - 10) as usize;
                self.periph.pio[p] = fresh.pio[p].clone();
                self.periph.pio_timers.retain(|&t| t as usize != p);
                self.dreq_reset(fresh, 8 * p as u32..8 * p as u32 + 8);
                self.pio_check_interrupts(p);
                self.pio_reschedule();
            }
            14 => {
                self.cancel_alarms(|a| matches!(a, AlarmId::Pwm(_)));
                self.periph.pwm = fresh.pwm.clone();
                self.pwm_reset();
                self.dreq_reset(fresh, 24..32);
                self.pwm_check_interrupts();
            }
            15 => self.periph.rtc = fresh.rtc.clone(),
            16 | 17 => {
                let i = (bit - 16) as usize;
                self.periph.spi[i] = fresh.spi[i].clone();
                self.dreq_reset(fresh, 16 + 2 * i as u32..18 + 2 * i as u32);
                self.spi_check_interrupts(i);
            }
            18 => self.periph.nmi_mask = 0,
            21 => {
                self.cancel_alarms(|a| matches!(a, AlarmId::Timer(_)));
                self.periph.timer = fresh.timer.clone();
                // The counter restarts from 0 at the reset (Table 552 p.516).
                self.periph.timer.epoch_nanos = self.clock.nanos;
                self.timer_check_interrupts();
            }
            22 | 23 => {
                let i = (bit - 22) as usize;
                self.periph.uart[i] = fresh.uart[i].clone();
                self.dreq_reset(fresh, 20 + 2 * i as u32..22 + 2 * i as u32);
                self.uart_check_interrupts(i);
            }
            24 => {
                self.cancel_alarms(|a| matches!(a, AlarmId::UsbRead(_) | AlarmId::UsbWrite(_) | AlarmId::UsbReset | AlarmId::UsbSof));
                // The host's CDC driver sees the device go and enumerates it
                // afresh; what it already received (its terminal log) and
                // the wrapper's read policy are the host's, kept.
                let hold = self.periph.cdc.hold_reads;
                let log = std::mem::take(&mut self.periph.cdc.serial_out);
                self.periph.usb = fresh.usb.clone();
                self.periph.cdc = fresh.cdc.clone();
                self.periph.cdc.hold_reads = hold;
                self.periph.cdc.serial_out = log;
                self.usb_check_interrupts();
            }
            // JTAG, PLL_SYS, PLL_USB, SYSINFO, TBMAN: no state in the model.
            _ => {}
        }
    }

    /// The SIO (PSM bit 14): GPIO outputs and enables, spinlocks, and each
    /// core's divider, interpolators and FIFO. The pins' function, pad and
    /// interrupt state is IO_BANK0's and PADS_BANK0's.
    fn sio_reset(&mut self) {
        let s = Sio::new();
        self.sio.gpio_value = s.gpio_value;
        self.sio.gpio_output_enable = s.gpio_output_enable;
        self.sio.qspi_gpio_value = s.qspi_gpio_value;
        self.sio.qspi_gpio_output_enable = s.qspi_gpio_output_enable;
        self.sio.spin_lock = s.spin_lock;
        for k in 0..2 {
            self.with_core(k, |m| {
                let s = Sio::new();
                m.sio.div_dividend = s.div_dividend;
                m.sio.div_divisor = s.div_divisor;
                m.sio.div_quotient = s.div_quotient;
                m.sio.div_remainder = s.div_remainder;
                m.sio.div_csr = s.div_csr;
                m.sio.interp0 = s.interp0;
                m.sio.interp1 = s.interp1;
                m.sio.fifo_rx = s.fifo_rx;
                m.sio.fifo_rx_len = s.fifo_rx_len;
                m.sio.fifo_sticky = s.fifo_sticky;
            });
        }
        self.fifo_irq_update();
    }

    /// Core 0's processor resets and starts the way the boot ROM boots it
    /// (module doc).
    ///
    /// ZERO-TIME GAP (blocker 75): the chip runs the boot ROM, and on the
    /// flash path boot2, before the program's first instruction; here the
    /// program starts at the reset's instant. Blocker 75 runs the ROM.
    fn core0_restart(&mut self) {
        self.with_core(0, |m| {
            m.clock.cancel(AlarmId::Systick);
            m.cpu = super::core::Cpu::new();
            m.ppb = super::ppb::Ppb::new();
            m.requests.clear();
            m.before_instruction = (false, 0, 0);
            m.ppb_construct();
            m.relatch_lines();
            // SP and PC from the ROM's vector table (VTOR 0), as at power-on.
            m.core_reset();
            let s = m.periph.watchdog.scratch;
            if s[4] == WATCHDOG_BOOT_MAGIC && s[5] == s[7] ^ WATCHDOG_BOOT_MAGIC.wrapping_neg() {
                m.periph.watchdog.scratch[4] = 0;
                m.cpu.set_sp(s[6]);
                m.cpu.r[15] = s[7] & !1;
            } else {
                let boot2: Vec<u8> = m.flash[..BOOT2_BYTES].to_vec();
                let at = (BOOT2_SRAM - SRAM_BASE) as usize;
                m.sram[at..at + BOOT2_BYTES].copy_from_slice(&boot2);
                m.mark_sram_dirty(at, BOOT2_BYTES);
                m.cpu.r[15] = XIP_BASE;
            }
        });
        self.core_t[0] = f64::NAN;
    }
}
