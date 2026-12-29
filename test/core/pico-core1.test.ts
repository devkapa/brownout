/**
 * CORE1R (ruling 61 (e), release blocker 69): a Pico program that launches
 * core 1 is reported through the core's mid-run decline path, the one a
 * back-driven bench supply uses. Reference: the Rust message
 * `mcu::rp2040::host::CORE1_LAUNCH_REASON` starts with, asserted there by
 * core1_tests.rs `the_engine_advance_fails_with_the_core1_launch_reason`
 * (code -4), and the launch sequence of RP2040 datasheet 2.8.2 p.132-133.
 */
import { describe, expect, it } from "vitest";
import { coreAdvanceFailureReason, CoreUnsupportedError, PICO_CORE1_LAUNCH } from "../../src/core.js";
import { coreFailureReasons } from "../../src/core/select.js";

const MESSAGE = "pico-core1-launch: the Pico's program launched core 1 (entry 0x10000101) at 0.000004 s; the RP2040 model runs core 0 only (release blocker 69)";

describe("CORE1R: a core-1 launch is reported unsupported", () => {
  it("names the reason Rust's message starts with", () => {
    expect(PICO_CORE1_LAUNCH).toBe("pico-core1-launch");
  });

  it("a failed advance reads mid-run:pico-core1-launch, whole", () => {
    expect(coreAdvanceFailureReason({ code: -4, message: MESSAGE })).toBe("mid-run:pico-core1-launch");
  });

  it("a decline at load carries the bare reason", () => {
    expect(coreFailureReasons(new CoreUnsupportedError([PICO_CORE1_LAUNCH]))).toEqual(["pico-core1-launch"]);
  });
});
