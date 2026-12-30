//! SLEEP2 / RESETAREF2 (release blockers 56, 71): the board's bootloader on
//! each reset, run from flash.
//!
//! The Uno and the Nano ship with BOOTRST programmed, so a reset starts at
//! the boot section, not at word 0 (Atmel-42735B Table 31-6 p.349: BOOTRST,
//! BOOTSZ; Table 30-7 p.343: the boot reset address per BOOTSZ). arduino:avr
//! 1.8.7's boards.txt gives the Uno high fuse 0xDE (BOOTSZ 11: 256 words,
//! boot reset address 0x3F00) and the Nano 0xDA (BOOTSZ 01: 1024 words,
//! 0x3C00), and both the same bootloader image, which loads at byte 0x7E00
//! (word 0x3F00). A Nano therefore first runs the 768 words below that
//! image. They read 0xFFFF, erased flash. The AVR Instruction Set Manual
//! (DS40002198B) defines no instruction for it (SBRS, 6.101 p.124, is
//! 1111 111r rrrr 0bbb and 0xFFFF has bit 3 set); the core runs it as it
//! runs every opcode it does not decode, PC + 1 in one cycle with no other
//! effect. That is the core's choice, not a datasheet figure. A PC that
//! enters erased flash below the boot reset address (the sketch ran off its
//! end, or jumped into unprogrammed flash) is reported to the host
//! (`AvrBoard::note_erased`: the `avr_erased_flash_executed` warning); the
//! Nano's way through its boot section is not. A sketch reaching the
//! boot section is not modelled.
//!
//! The bootloader is not part of this crate. The host registers an image per
//! board kind at runtime (TypeScript `setMcuBootloader`, as it registers the
//! Pico's MicroPython firmware) and the compiler writes it into the record's
//! flash at its own load address. arduino:avr's image is optiboot 4.4 (GPL
//! v2; https://github.com/arduino/ArduinoCore-avr/tree/1.8.7/bootloaders/optiboot),
//! which this crate neither contains nor imitates: the CPU executes the
//! registered words like any other code, so the bootloader's time, its
//! registers, its serial traffic and what it leaves for the sketch are the
//! instructions' own.
//!
//! With an image in the boot section the reset vector is the boot reset
//! address (`boot_start_of`); with none it is word 0, the sketch's first
//! instruction, as on an ATmega328P with BOOTRST unprogrammed (and the host
//! raises the `bootloader_not_run` warning at the first such watchdog or
//! external reset, RESETAREF4: `BoardHost::boot_skip`). Every reset goes
//! through the vector (BOOTPOR, release blocker 68): power-on and brown-out
//! with MCUSR.PORF or BORF, as watchdog and external resets with theirs. With
//! no image a power-on or brown-out starts the sketch directly with MCUSR 0
//! (as the board's bootloader, which clears it, would hand it over), raising
//! no warning: `BoardHost::power_skip` reports it to the host.

use super::cpu::Cpu;

/// An unprogrammed flash word.
pub const ERASED: u16 = 0xffff;

/// The bootloader image's first word on the ATmega328P (byte 0x7E00), the
/// Uno's boot reset address.
pub const OPTIBOOT_START: u16 = 0x3f00;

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

/// The reset vector a board's flash gives it: its boot reset address when
/// the boot section holds a bootloader (any programmed word, not 0xFFFF, from that address
/// on: the host registered an image and the compiler wrote it there), else
/// word 0 (no bootloader: the sketch starts directly).
pub fn reset_vector_of(kind: u32, prog: &[u16]) -> u16 {
    let start = boot_start_of(kind);
    if start != 0 && prog.get(start as usize..).is_some_and(|boot| boot.iter().any(|&w| w != ERASED)) {
        start
    } else {
        0
    }
}

impl Cpu {
    /// A reset's release: the program counter at the reset vector (the boot
    /// reset address with a bootloader, `reset_vector_of`), from which the
    /// flash's own code runs. Nothing else is set here: MCUSR and the
    /// watchdog are the reset's (15.9.1-15.9.2), the rest the new machine's.
    pub fn boot_reset(&mut self) {
        self.pc = i32::from(self.pw.boot_start);
    }
}

/// MCUSR's Power-on Reset Flag (Atmel-42735B 15.9.1 p.79, bit 0).
pub const PORF: u8 = 1 << 0;

/// MCUSR's Brown-out Reset Flag (Atmel-42735B 15.9.1 p.79, bit 2).
pub const BORF: u8 = 1 << 2;

/// MCUSR's External Reset Flag (Atmel-42735B 15.9.1 p.79, bit 1).
pub const EXTRF: u8 = 1 << 1;

/// RESETAREF2 test support: the bootloader image the tests run, read at
/// test time from the path in `BROWNOUT_AVR_BOOTLOADER_HEX`, or else
/// arduino:avr 1.8.7's as the Arduino IDE installs it on macOS. Never
/// copied into the repository (GPL v2). `Err` names the missing file, for
/// the caller's visible skip.
#[cfg(test)]
pub fn test_bootloader_words() -> Result<Vec<u16>, String> {
    let path = std::env::var("BROWNOUT_AVR_BOOTLOADER_HEX").unwrap_or_else(|_| {
        format!("{}/Library/Arduino15/packages/arduino/hardware/avr/1.8.7/bootloaders/optiboot/optiboot_atmega328.hex", std::env::var("HOME").unwrap_or_default())
    });
    let text = std::fs::read_to_string(&path).map_err(|e| format!("{path}: {e}"))?;
    let mut bytes = vec![0xffu8; 0x8000];
    let mut base = 0usize;
    let mut top = 0usize;
    for line in text.lines().map(str::trim).filter(|l| l.starts_with(':')) {
        let raw: Vec<u8> = (1..line.len()).step_by(2).filter_map(|i| u8::from_str_radix(line.get(i..i + 2)?, 16).ok()).collect();
        let (len, addr, kind) = (raw[0] as usize, (raw[1] as usize) << 8 | raw[2] as usize, raw[3]);
        match kind {
            0 => {
                for (k, &b) in raw[4..4 + len].iter().enumerate() {
                    bytes[base + addr + k] = b;
                }
                top = top.max(base + addr + len);
            }
            2 => base = ((raw[4] as usize) << 8 | raw[5] as usize) << 4,
            4 => base = ((raw[4] as usize) << 8 | raw[5] as usize) << 16,
            _ => {}
        }
    }
    bytes.truncate((top + 1) & !1);
    Ok(bytes.chunks(2).map(|c| u16::from(c[0]) | u16::from(c[1]) << 8).collect())
}

/// RESETAREF2 test support: `sketch` with the test bootloader image laid
/// over it (each image word at its own address, the flash grown with erased words),
/// or the visible-skip message.
#[cfg(test)]
pub fn with_test_bootloader(mut sketch: Vec<u16>) -> Result<Vec<u16>, String> {
    let image = test_bootloader_words()?;
    if sketch.len() < image.len() {
        sketch.resize(image.len(), ERASED);
    }
    for (k, &w) in image.iter().enumerate() {
        if w != ERASED {
            sketch[k] = w;
        }
    }
    Ok(sketch)
}
