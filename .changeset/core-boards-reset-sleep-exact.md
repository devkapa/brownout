---
"brownout": minor
---

Arduino reset, bootloader and sleep, Pico interrupt timing and the exact step for capacitor partitions on the Rust/WASM core.

Arduino Uno and Nano (ATmega328P):

- The bootloader (optiboot) is registered by the host with `setMcuBootloader(kind, hexBytes)` from `brownout/mcu` (see the README's "Arduino bootloader" section). brownout does not bundle it: optiboot is GPL v2. With an image registered, power-on, brown-out, a watchdog reset and the release of an external reset run it from the boot reset address after the chip's start-up time, with its own handling of MCUSR and the watchdog. Without one, those resets start the sketch at address 0, as a chip with BOOTRST unprogrammed, and the first watchdog or external reset of a run raises the `bootloader_not_run` warning once. `mcuDebugSnapshot().bootloaderSkippedAt` and `CoreEngine.mcuPowerOnBootloaderSkippedAt()` report the same facts without the warning.
- `resetArduino(componentId, cause?)` takes the reset a real board would see: `"button"` (RESET pulled low and released: MCUSR gains EXTRF, and with an image the bootloader's wait and D13 blink run in simulated time) or `"upload"` (the watchdog reset that ends an upload: MCUSR gains WDRF, and with an image its short watchdog-reset path runs). With no cause the reset behaves as before. The worker's `resetArduino` message carries the cause. Other boards ignore it.
- The RESET and AREF pins are in the board record. RESET is read through its typical thresholds with hysteresis: held low it holds the chip in reset, an RC on it releases the chip at its threshold crossing, and the release runs the reset vector with MCUSR.EXTRF. AREF reaches the ADC, loaded by its input resistance.
- A serial byte the chip had not finished sending when a reset, brown-out hold or power loss cut it never reaches the host, and bus events show no cut frame.
- Sleep modes and the watchdog timer, with the chip's sleep supply current.
- The ADC reads against the board's own AVCC at the sample instant.
- Instruction cycle counts follow the AVR instruction set manual (for example CBI and SBI take 2 cycles).

Raspberry Pi Pico (RP2040):

- An exception (interrupt) takes 15 cycles from the request to the handler's first instruction, per the Cortex-M0+ figures, where it took none. Lockstep comparisons against rp2040js differ by that entry cost by design.
- WFI and WFE sleep until the event or interrupt.
- A program that launches core 1 is reported unsupported instead of running on one core.
- A partition whose chip supply is free no longer re-solves while that supply has not moved, which speeds up ADC-heavy Pico boards.

Analog solver:

- Capacitor partitions take an exact step (the closed form of the linear network over the step), with IC and MCU pins as fixed Thevenin pieces. A partition holding an IC's supply, or one a chip input reads, still takes the stepped path.
- A partition holding a free IC supply takes the extrapolated TR-BDF2 step, and the step counters (stats 30-70) report each path and decline reason.
- A battery cell rail reads on its line between solves, with every reader seeing one value.
- Clocked chip inputs are read as levels at load and when the supply returns, and a reload's carried chips sit out the first settle pass.
