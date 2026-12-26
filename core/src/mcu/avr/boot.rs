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
//! The image is optiboot 4.4 (GPL v2, not part of this crate; source:
//! https://github.com/arduino/ArduinoCore-avr/tree/1.8.7/bootloaders/optiboot).
//! On entry it reads the reset cause from MCUSR and clears the register.
//! After any reset but an external one it switches the watchdog off and
//! jumps to the sketch at word 0: 26 cycles from its first instruction to
//! the sketch's first, counted instruction by instruction from the listing
//! arduino:avr installs beside the image (OPTIBOOT_APP_START_CYCLES). The
//! sketch then starts with MCUSR 0 (this version hands no reset cause on),
//! the watchdog off, r1, r24, r30 and r31 at 0, r25 at 0x18, and one return
//! address (word 0x3F05) left on the stack, since optiboot reaches the
//! sketch through a call that never returns. That is the path of power-on
//! (PORF), brown-out (BORF) and watchdog (WDRF) resets. The core has no
//! external reset (no RESET pin): after one, optiboot listens on the serial
//! port for an upload for about a second, then resets itself through the
//! watchdog onto the path above (NOTES).

use super::cpu::Cpu;
use super::sleep::{MCUSR, WDTCSR};

/// Optiboot's first word on the ATmega328P (0x7E00 bytes).
pub const OPTIBOOT_START: u16 = 0x3f00;

/// Cycles from optiboot's first instruction to the sketch's first (the
/// module note).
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

/// The return address optiboot's call into the sketch leaves on the stack
/// (0x7E0A bytes).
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
