---
"brownout": minor
---

SRAM through Arduino resets, Pico resets reported, and the exact step for watched and singular partitions on the Rust/WASM core.

Arduino Uno and Nano (ATmega328P):

- SRAM keeps its bytes through every reset but a power-on: the RESET pin (`resetArduino(id, "button")`), the watchdog (`"upload"`, or the sketch's own), and a brown-out whose supply stays above VPOT, which stands in for the SRAM retention voltage the datasheet does not give. A sketch's `.noinit` variables survive; the bootloader and the C start-up write only what they always write. A power-on still starts SRAM zero-filled.
- Behaviour change: `resetArduino(id)` with no cause now keeps SRAM too, because it models a RESET pulse. It used to start the sketch with SRAM cleared. MCUSR and the start address are unchanged (MCUSR 0, address 0).

Raspberry Pi Pico (RP2040):

- A program's watchdog reset (`watchdog_reboot`, an enabled watchdog timing out, or a write to CTRL.TRIGGER, with PSM or RESETS WDSEL selecting something) fails the advance with `pico-watchdog-reset` (`mid-run:pico-watchdog-reset` on the host, `CoreUnsupportedError`), where the board used to run on past it. The RP2040's reset is not modelled yet.
- `resetArduino` on a Pico now latches the `pico_reset_unsupported` warning (`getWarnings`, `takeNewWarnings`) where it used to do nothing silently. The board still runs on.

Analog solver:

- A partition with watched inputs on a fixed supply now takes the exact step and lands each threshold crossing on the closed form's instant, to 1 nV over the input's slope. A watch on a moving supply still takes the stepped path.
- An exact step's mean (the charge, energy and power it bills) is the closed form's own integral where the network has a zero or all but zero rate, such as two windings in parallel with no resistance, where it used to fall back to a quadrature of the step's points.
