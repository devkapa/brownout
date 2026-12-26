//! SLEEP2 (release blocker 56): the board's bootloader on each reset.
//!
//! The Uno and the Nano have BOOTRST programmed, so every reset starts at
//! the boot section, not at word 0 (Atmel-42735B Table 31-6 p.349:
//! BOOTRST, BOOTSZ; Table 30-7 p.343: the boot reset address per BOOTSZ). arduino:avr 1.8.7's boards.txt gives both records the
//! same image, bootloaders/optiboot/optiboot_atmega328.hex at 0x7E00
//! (word 0x3F00), and the fuses: Uno high 0xDE (BOOTSZ 11: 256 words, the
//! boot reset address 0x3F00, optiboot's first word), Nano high 0xDA
//! (BOOTSZ 01: 1024 words, 0x3C00). A Nano therefore first runs the 768
//! erased words below optiboot. The core's flash reads 0 (NOP) there and
//! real flash 0xFFFF, which the datasheet leaves undocumented (bit 3 set,
//! no opcode); taken as one cycle a word either way (as SBRS r31,7 it is
//! one cycle a word too: skipping the next 0xFFFF takes two for two words).
//! A sketch reaching 0x7800 (past the Nano's 30720-byte upload limit) is
//! not modelled.
//!
//! optiboot.c (4.4) main, lines 287-290, and optiboot_atmega328.lst:
//! ```text
//! 7e00 eor r1,r1        1   asm "clr __zero_reg__"
//! 7e02 in r24,MCUSR     1   ch = MCUSR;
//! 7e04 out MCUSR,r1     1   MCUSR = 0;
//! 7e06 sbrs r24,1       1   if (!(ch & _BV(EXTRF)))
//! 7e08 rcall appStart   3       appStart();
//! 7fea ldi r24,0        1   appStart: watchdogConfig(WATCHDOG_OFF)
//! 7fec rcall 7fbe       3
//! 7fbe ldi r30,0x60     1   watchdogConfig: WDTCSR = _BV(WDCE)|_BV(WDE);
//! 7fc0 ldi r31,0        1
//! 7fc2 ldi r25,0x18     1
//! 7fc4 st Z,r25         2
//! 7fc6 st Z,r24         2   WDTCSR = x;
//! 7fc8 ret              4
//! 7fee eor r30,r30      1
//! 7ff0 eor r31,r31      1
//! 7ff2 ijmp             2   to word 0
//! ```
//! 26 cycles, after which the sketch runs with MCUSR 0 (no reset cause
//! reaches it: this optiboot passes none in r2, as later ones do), the
//! watchdog off, r1 r24 r30 r31 0, r25 0x18, and main's rcall's return word
//! 0x3F05 left on the stack (appStart is naked and never returns). This is
//! the path of every reset but an external one: power-on (PORF), brown-out
//! (BORF) and the watchdog (WDRF). The core has no external reset (no RESET
//! pin or button): with EXTRF set optiboot would start the UART, set the
//! watchdog to 1 s, flash D13 three times on Timer1 and wait for STK500
//! bytes until that watchdog resets it, and then take this path (NOTES).

use super::cpu::Cpu;
use super::sleep::{MCUSR, WDTCSR};

/// Optiboot's first word on the ATmega328P (0x7E00 bytes).
pub const OPTIBOOT_START: u16 = 0x3f00;

/// Cycles from optiboot's first instruction to the sketch's first (the
/// listing above).
pub const OPTIBOOT_APP_START_CYCLES: u64 = 26;

/// Whether a power-on or brown-out reset runs the bootloader's 26 (794)
/// cycles before the sketch, as the hardware does. Off for now (an interim
/// step, logged as a release blocker): those resets keep the bare chip's
/// timeline, the sketch at cycle 0, because 60 board tests (bmp280/boards/
/// boards-debug/boards-serial/hd44780/max7219/servo/ssd1306-classic) time
/// it against classic, which runs no bootloader (SLEEP2 NOTES). MCUSR and
/// the watchdog are as optiboot leaves them either way (0 and off: the core
/// sets no PORF). Watchdog resets always run the bootloader.
pub const POWER_ON_BOOT: bool = false;

/// The return word main's `rcall appStart` pushes (0x7E0A bytes).
const OPTIBOOT_RETURN_WORD: u16 = 0x3f05;

/// The boot reset address of a board kind from its high fuse in
/// boards.txt (Uno 0xDE, Nano 0xDA), 0 for none (a bare chip: BOOTRST
/// unprogrammed, the reset vector at word 0).
pub fn boot_start_of(kind: u32) -> u16 {
    match kind {
        crate::kinds::ARDUINO_UNO => OPTIBOOT_START,
        crate::kinds::ARDUINO_NANO => 0x3c00,
        _ => 0,
    }
}

impl Cpu {
    /// Runs the board's bootloader from a reset's release (cycle `cycles`,
    /// PC at the boot reset address): its time and what it leaves, the
    /// sketch's first instruction at word 0 next. Nothing for a bare chip.
    pub fn run_bootloader(&mut self) {
        let start = self.pw.boot_start;
        if start == 0 {
            return;
        }
        let slide = OPTIBOOT_START.saturating_sub(start) as u64;
        self.data[1] = 0;
        self.data[MCUSR] = 0;
        let sp = self.sp();
        self.data[sp as usize] = OPTIBOOT_RETURN_WORD as u8;
        self.data[sp as usize - 1] = (OPTIBOOT_RETURN_WORD >> 8) as u8;
        self.set_sp(sp - 2);
        self.data[24] = 0;
        self.data[25] = 0x18;
        self.data[30] = 0;
        self.data[31] = 0;
        // WDCE|WDE then 0 within the timed sequence's four cycles, MCUSR
        // already clear (15.9.2): the watchdog stops.
        self.data[WDTCSR] = 0;
        self.wdt_schedule();
        self.pc = 0;
        self.cycles += slide + OPTIBOOT_APP_START_CYCLES;
    }
}
