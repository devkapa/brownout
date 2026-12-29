/**
 * RESETAREF2 (release blocker 71): the AVR bootloader image the tests register (`setMcuBootloader`), read at test time
 * and never copied into this repository (arduino:avr's optiboot is GPL v2; brownout is MIT). The path is
 * `BROWNOUT_AVR_BOOTLOADER_HEX`, or else arduino:avr 1.8.7's image where the Arduino IDE installs it on macOS
 * (https://github.com/arduino/ArduinoCore-avr/tree/1.8.7/bootloaders/optiboot). Without the file the tests that need it
 * skip visibly: their names carry the missing path and a SKIPPED line goes to stderr (the gate fails on either).
 */
import { readFileSync } from "node:fs";
import { homedir } from "node:os";
import { join } from "node:path";

export const AVR_BOOTLOADER_HEX_PATH =
  process.env.BROWNOUT_AVR_BOOTLOADER_HEX ?? join(homedir(), "Library/Arduino15/packages/arduino/hardware/avr/1.8.7/bootloaders/optiboot/optiboot_atmega328.hex");

function read(): Uint8Array | null {
  try {
    return new Uint8Array(readFileSync(AVR_BOOTLOADER_HEX_PATH));
  } catch {
    console.warn(`SKIPPED (no bootloader image): missing file ${AVR_BOOTLOADER_HEX_PATH}`);
    return null;
  }
}

/** The image's file bytes, or null (the caller skips). */
export const AVR_BOOTLOADER_IMAGE: Uint8Array | null = read();

/** A test name for an image-needing test: the missing file named when it will skip. */
export function needsImage(name: string): string {
  return AVR_BOOTLOADER_IMAGE ? name : `${name} [SKIPPED: missing bootloader image ${AVR_BOOTLOADER_HEX_PATH}]`;
}
