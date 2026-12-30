---
"brownout": minor
---

The Raspberry Pi Pico runs both RP2040 cores and resets as the chip does, on the Rust/WASM core.

- Programs that use core 1 now run. Core 1 boots the real boot ROM to its wait at power-on and on every reset, and a program launches it through the FIFO as on the chip (`_thread.start_new_thread`, `multicore_launch_core1`). The two cores run interleaved instruction by instruction. The `pico-core1-launch` failure is gone.
- A watchdog reset now restarts the Pico: `machine.reset()`, `watchdog_reboot`, an enabled watchdog that is not fed in time, or a write to CTRL.TRIGGER. Only the blocks that PSM WDSEL and RESETS WDSEL select are reset, along with the blocks after them in the power-on sequence. The watchdog's scratch registers and REASON survive, so a reboot that leaves a vector in scratch4-7 boots to it. The `pico-watchdog-reset` failure is gone.
- AIRCR.SYSRESETREQ restarts only the core that wrote it, as the datasheet says. Peripherals and the other core keep running.
- `resetArduino` on a Pico, with no cause or `"button"`, is a RUN pulse. The whole chip resets, including the watchdog and its scratch registers, and both cores boot again. SRAM and flash keep what they held at the call's instant, even when the board had already run ahead past it. `"upload"` is what the boot ROM does once a UF2 is written. The chip stays in BOOTSEL with the program stopped for the 500 ms the ROM's watchdog count takes, then reboots from flash with REASON TIMER. The `pico_reset_unsupported` warning is gone.
- The Pico's RUN pin is a pin of the board and a circuit node when the component declares `run`. Its pull-up to 3V3 is modelled at 65 kΩ, the middle of the datasheet's 50-80 kΩ. It switches at the datasheet's guaranteed input limits, VIL and VIH (0.8 V and 2 V at IOVDD 3.3 V), with hysteresis between them, because the datasheet gives no typical threshold. Pulled low, RUN holds the chip in reset from the instant it falls through VIL. The chip boots again from the instant RUN rises through VIH, so a button with an RC on RUN releases it where the RC's voltage reaches VIH. An unwired RUN stays high.
- An interrupt line that is still high when a core restarts is pending again in that core's NVIC.
- GPIO and QSPI pads reset to the datasheet's values: 0x56 on GPIO, with the input enabled and the pull-down on, and each QSPI pin's own value.

Still zero time: core 0's restart after a reset (the boot ROM and boot stage 2 take no simulated time yet), entering BOOTSEL, and the UF2 copy.
