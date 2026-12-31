/**
 * `CoreEngine` — the facade over one Rust engine handle. Implements
 * `EngineReadout` (surface.ts) so a host can read it exactly like a classic
 * `SimEngine`; see that file's header for why loading/advancing is NOT part
 * of the shared interface.
 *
 * One handle per instance, for its whole lifetime. `bo_engine_create()` is
 * called EAGERLY in the constructor rather than lazily on first `load()`:
 * handles are cheap (a Rust `Vec` push), and eager creation means there is no
 * "constructed but not yet holding a handle" state to special-case in every
 * method below — a `CoreEngine` either has a handle or it has thrown out of
 * its constructor, never something in between.
 *
 * GENERATIONS. `initCore()` can be called again after the instance it
 * produced is poisoned by a trap (wasm.ts, "Traps"); that produces a NEW
 * instance with its own handle table, where THIS engine's handle number
 * could coincidentally name a real, unrelated engine. Every method here
 * therefore checks its recorded generation against the live one
 * (`coreGeneration()`) and refuses to run at all once they disagree —
 * `CoreStaleInstanceError`, not silent misbehaviour against the wrong
 * instance.
 *
 * "NO PROGRAM LOADED" IS A FACADE-LEVEL STATE, NOT JUST A RUST ONE. A failed
 * `bo_engine_load` leaves the RUST side exactly as it was — the previous
 * program, still loaded, still answering queries (core/README.md's
 * contract; abi.rs's own `a_failed_reload_leaves_the_previous_program_intact`
 * test asserts this). This facade deliberately does NOT expose that: any
 * `load()` call that throws — whether compileCircuit rejected the circuit or
 * `bo_engine_load` returned an error code — clears this engine's own
 * "loaded" state first, so every readout throws `CoreNotLoadedError` until
 * the NEXT successful `load()`. Silently continuing to serve the OLD
 * circuit's readouts after a `load()` call the caller just saw fail would be
 * a far worse surprise than an explicit throw.
 */

import { compileCircuit, LIVE_PARAM_SPECS, type CompiledCircuit, type CompileOptions } from "./compile/index.js";
import { decodeCarry, eepromCarryImages, encodeCarry, mapCarry, type CarryRecord } from "./carry.js";
import { withCarryBlock } from "./format.js";
import { CORE_DEVICE_STATE_LAYOUT, CORE_IMPLEMENTED_KINDS, CORE_KIND_CODES, CORE_RECORD_SHAPES, type CoreKindCodeName } from "./kinds.js";
import { buildDigitalState, buildElementChannelI, buildElementI, buildNetV } from "./readout.js";
import { ldrEnvLux, ldrLiveResistance, thermistorEnvTempC } from "./compile/variable.js";
import {
  coreCall,
  coreGeneration,
  coreReady,
  coreStatus,
  copyF64,
  copyRecords,
  readCoreErrorMessage,
  type CoreExports,
} from "./wasm.js";
import {
  CORE_RECORD_CHANNEL,
  decodeRecords,
  failureListFromRecords,
  failureStressFromRecords,
  failuresFromRecords,
  ptcTrippedFromRecords,
  thermalReadout,
  WarningLedger,
  warningFromRecord,
  bootloaderNotRunWarning,
  erasedFlashExecutedWarning,
  warningKey,
  type CoreSlowRecord,
} from "./failures.js";
import {
  BENCH_PSU_BACK_DRIVEN,
  BENCH_PSU_CC_RAIL_BRANCHES,
  CoreInitError,
  CoreLoadError,
  CoreNotInitializedError,
  CoreNotLoadedError,
  CoreStaleInstanceError,
  CoreUnsupportedError,
} from "./errors.js";
import type { EngineReadout } from "./surface.js";
import type { McuBusEvent, McuDebugSnapshot, McuResetCause, PinDriveState } from "../sim/engine/mcu.js";
import { BOARD_KINDS, MCU_BOARD_KINDS, PICO_LOGIC_PINS } from "./compile/boards.js";
import type {
  BatteryRuntimeReadout,
  DcOperatingPointResult,
  SimCircuit,
  SimFailure,
  ServoEngineState,
  SimWarning,
  ThermalRuntimeReadout,
} from "../sim/engine/sim-engine.js";
import type { Net } from "../sim/engine/graph.js";
import type { DisplayInfo } from "../sim/messages.js";

/** `CoreEngine.load`'s third argument: `CompileOptions` (compile/index.js's options passthrough) plus the facade-clock seed. */
export interface CoreEngineLoadOptions extends CompileOptions {
  simTime?: number;
}

/** One `CoreEngine.setParams` change: every named param in `params` is applied to the device compiled for `componentId`. */
/**
 * What one {@link CoreEngine.advanceFor} call did: `"reached"` the target,
 * `"yielded"` short of it at an instant when its wall budget ran out (call
 * again with the same target), or `"failed"`: a non-convergent advance
 * (-4, -7) handled exactly as {@link CoreEngine.advance} handles one.
 */
export type CoreAdvanceOutcome = "reached" | "yielded" | "failed";

/** The code and the core's message of the last failed advance (-4 solve failed, -7 no progress or livelock). */
export interface CoreAdvanceFailure {
  readonly code: number;
  readonly message: string;
}

export interface CoreParamChange {
  readonly componentId: string;
  readonly params: Readonly<Record<string, number | string>>;
}

/** `bo_engine_stat`'s four counters (core/README.md's index table), named. */
export interface CoreEngineStats {
  partitions: number;
  staticSolves: number;
  largestPartition: number;
  fixedNodes: number;
}

/**
 * Maps a non-zero `bo_engine_load` return code to the TS error the contract
 * assigns it (core/README.md's error-code table). -3 (unsupported topology)
 * and -7 (delta-cycle livelock) are both "route this circuit elsewhere" —
 * -2 (unknown kind code) is NOT a fallback case despite superficially
 * reading like one: compileCircuit only ever emits kind codes from
 * format.ts's CORE_KIND_CODE, which is exactly the set CORE_IMPLEMENTED_KINDS
 * lets through, so the Rust reader rejecting one it doesn't recognise means
 * the TS and Rust halves are out of step with each other, not a fact about
 * the user's circuit. Folding it into `unsupported-kind:<message>` would
 * also corrupt that reason vocabulary: the message here is prose like
 * "device[3]: unknown kind code 7", not a kind name.
 *
 * WHY -7 (AND -4, FINDING 11) FALL BACK HERE TOO (W1c, decision 8).
 * `bo_engine_load` runs its own zero-delay settle pass at load time (decision
 * 8, option C: "settle zero-delay first observations to a fixed point at t=0
 * ... no rescue ladder (a failed t=0 solve returns an error and the circuit
 * falls back to classic)"). A combinational ring whose delta cycle never
 * reaches a fixed point exceeds the per-instant pass cap and gets -7 from
 * THAT settle pass, before any `advance()` call ever runs — core/README.md's
 * own error-code table names -7 "delta-cycle livelock", generically, not only
 * an advance()-time condition. Before this fix, -7 at load fell through to
 * the generic `CoreLoadError` branch below, which `HeadlessRunner._tryLoadCore`
 * does not catch (only `CoreUnsupportedError` triggers its classic
 * fallback — see headless.ts) — so a livelocked load would propagate out of
 * `HeadlessRunner.load()` as an uncaught throw instead of the documented
 * "raises -7, then the circuit falls back to classic" outcome.
 *
 * -4 (solve failed) at LOAD time is exactly the same class of failure: W1c's
 * IC-supply fixed point (README's digital-core point 3) is ALSO part of
 * decision 8's t=0 settle, and re-stamps from the latest iterate "until
 * classic's Newton test passes ... at most 50 iterations; failure is -4" —
 * an ordinary, IC-supply-loading-reachable failure (review finding 11), not a
 * rare pathology. Every call into `mapLoadFailure` is from the LOAD path
 * only, so a -4 it sees is BY CONSTRUCTION a failed t=0 solve, covered by the
 * exact same decision-8 sentence that already routes -7 here. This is
 * distinct from a -4/-7 returned by `advance()` (a MID-RUN non-convergence
 * after a program already loaded successfully): that case is unaffected by
 * this function — see `advance()`'s own -4/-7 handling below, which keeps
 * classic's non-convergence semantics (`lastConverged = false`), not a
 * fallback, because there is no "elsewhere" to route an already-running
 * program to.
 */
/**
 * W2c: a carry take's failure (`bo_engine_carry_take`), as a load's: its
 * clamp's `-4`/`-7` route the reload as a load-time solve failure or
 * livelock does (to classic, whose own load carries), reason prefixed
 * `carry:`.
 */
/**
 * SILENT1: the reason `CoreEngine.dcOperatingPoint` declines a circuit that holds one of
 * `DC_OP_UNSETTLED_REGIME_KINDS`, as `dc-op-unsettled-regime:<kind>`.
 */
export const DC_OP_UNSETTLED_REGIME_REASON = "dc-op-unsettled-regime";

/**
 * SILENT1: the regime kernels whose law the core's DC operating point does not settle (core/src/full/dcop.rs
 * `settle` re-solves until the carried regimes stop moving, but nothing between its solves commits a kernel's
 * `regime_of`: the transient commits it at an accepted step and the load seed only selects the active-set kinds'
 * regimes). On the base each read the regime held from the load: an scr gated at 20 mA 1.2e-8 A (its off leak)
 * for 0.108 A, a triac the same, an analog_switch with ctrl at 5 V 5e-6 V (roff) for 2.381 V. The transient is
 * unaffected (load + advance latches all three).
 *
 * SILENT2 probed every other regime kernel (lm393, the op-amp family lm358/mcp6002/lm386, and the active-set kinds
 * linear_reg/lm317/dcdc_converter, whose regimes the seed selects) after a load and after an edit into another
 * regime. The lm393 has the defect after an edit: sinking at in+ 2 V < in- 2.5 V, edited to 3 V, it read 0.0388 V
 * (the sink through a 10 k pull-up) where classic (fresh and carried) and the closed form give 5 V.
 */
export const DC_OP_UNSETTLED_REGIME_KINDS: ReadonlySet<string> = new Set(["analog_switch", "lm393", "scr", "triac"]);

function carryFailure(code: number, message: string): CoreUnsupportedError | CoreLoadError {
  const mapped = mapLoadFailure(code, message);
  return mapped instanceof CoreUnsupportedError ? new CoreUnsupportedError(mapped.reasons.map((r) => `carry:${r}`)) : new CoreLoadError(`bo_engine_carry_take failed (code ${code}): ${message}`);
}

function mapLoadFailure(code: number, message: string): CoreUnsupportedError | CoreLoadError {
  if (code === -3) {
    return new CoreUnsupportedError([`topology:${message}`]);
  }
  if (code === -7) {
    return new CoreUnsupportedError([`livelock:${message}`]);
  }
  if (code === -4) {
    // Ruling R116 (2): a bench supply the circuit drives to sink.
    if (message.startsWith(BENCH_PSU_BACK_DRIVEN)) return new CoreUnsupportedError([BENCH_PSU_BACK_DRIVEN]);
    // The M3 guard (core/README.md, Rails): a rail capacitor beside stepped and closed-form branches.
    if (message.startsWith(BENCH_PSU_CC_RAIL_BRANCHES)) return new CoreUnsupportedError([BENCH_PSU_CC_RAIL_BRANCHES]);
    return new CoreUnsupportedError([`solve-failed:${message}`]);
  }
  // -1 (malformed), -2 (unknown kind code — a TS/Rust drift bug, see above),
  // -5 (bad handle), and anything this build doesn't otherwise define: none
  // of these mean "route this circuit elsewhere".
  return new CoreLoadError(`bo_engine_load failed (code ${code}): ${message}`);
}

/**
 * `bo_engine_device_state`'s layouts (core/README.md, C ABI): each value's
 * name, in index order, so a reader names values and never indexes offsets.
 * The length is the layout's version. A later wave only appends to a kind's
 * layout, so a returned length other than this one means the wasm and this
 * facade were built from different contracts.
 */
const BATTERY_STATE_LAYOUT = [
  "soc",
  "openCircuitVoltageV",
  "internalResistanceOhm",
  "remainingCapacityCoulombs",
  "dischargedCoulombs",
  "rejectedRechargeCoulombs",
] as const;
/** A `bench_psu` with `iLimit > 0`: its regime, 0 (CV) or 2 (CC). */
const BENCH_PSU_STATE_LAYOUT = ["reg"] as const;
/** A `bench_psu` with `iLimit = 0`, an ideal source: nothing to read, though the collect succeeds. */
const EMPTY_STATE_LAYOUT = [] as const;
/**
 * W4AVR-47: the clocked ICs' registers, classic `getIcState`'s keys for each (its other keys, the clock histories
 * and output delay slots, are not read through it). Bits read 0 or 1, registers as whole numbers.
 */
const IC_STATE_LAYOUT: Readonly<Record<string, DeviceStateLayout>> = {
  // W3-R: a linear regulator's committed regime, classic's `icState.reg` (0 REG, 1 DROPOUT, 2 CC, 3 OFF), held by
  // its regime kernel (core/src/solve/mod.rs `regulator_device_state`).
  linear_reg: ["reg"],
  lm317: ["reg"],
  // W3-X: a dc-dc converter's committed regime, classic's `icState.reg` (0 REG, 1 DROPOUT, 2 CC, 3 OFF)
  // (core/src/solve/mod.rs `dcdc_device_state`).
  dcdc_converter: ["reg"],
  "74hc595": ["shift", "latch"],
  // P0-IC: with classic's clock and load histories, appended (mcu-165-readback's step digest reads the whole record).
  "74hc165": ["shift", "lastClk", "lastLoad"],
  cd4017: ["count"],
  "74ls161": ["count"],
  "74hc74": ["q1", "q1n", "q2"],
  "74ls173": ["q1", "q2", "q3", "q4"],
  // RAMUPD: a RAM's words, true sense (classic's other keys, lastWE and the preload slots, are not read through it).
  "74ls189": Array.from({ length: 16 }, (_, a) => `mem${a}`),
  // W4A2: the audio parts' detectors as the core observed them by the engine's time (core/src/devices/audio.rs
  // `Bank::state`), under classic's keys; its other keys (the envelope, the crossing times, the window) are not read.
  buzzer: ["sounding", "detectedHz"],
  speaker: ["sounding", "peakToPeak"],
};
/** A `resistor` or `led` with a code 91 record (W1g point 3); `thermalShutdown` is 0 or 1. */
const THERMAL_STATE_LAYOUT = ["temperatureC", "dissipatedPowerW", "thermalShutdown"] as const;
/** W3R6: a `linear_reg` or `lm317` with a code 91 record: its regime, then the thermal row. */
const REGULATOR_THERMAL_STATE_LAYOUT = ["reg", ...THERMAL_STATE_LAYOUT] as const;
const REGULATOR_KINDS: ReadonlySet<string> = new Set(["linear_reg", "lm317"]);

/**
 * Kinds whose record bakes the ambient in at load: the LED family's junctions read the program's `AMBIENT_C`, and a
 * `battery_pack`'s temperature factor and initial operating point are computed from it by `compileBatteryPack`
 * (compile/sources.ts). The `tl431` record carries the ambient as its own param (its `Vt`, compile/comparators.ts).
 * A part with a thermal record reads it too (`compiled.thermalDevices`).
 */
const AMBIENT_AT_LOAD_KINDS: ReadonlySet<string> = new Set(["led", "rgb_led", "bicolor_led", "seg7_cc", "seg7_ca", "diode", "schottky_diode", "zener_diode", "tvs_diode", "tl431", "nmos", "pmos", "bjt_npn", "bjt_pnp", "njfet", "pjfet", "opto_npn", "scr", "triac", "battery_pack"]);

/**
 * Whether this is a development build, for diagnostics a production host must
 * never pay for or print. Bundlers (webpack, vite, Next) replace the literal
 * `process.env.NODE_ENV` with a string at build time, so this reads correctly
 * inside a browser worker too; where nothing defines `process` at all (an
 * unbundled browser), the ReferenceError lands in the catch and counts as
 * production, the side that stays silent.
 */
function isDevBuild(): boolean {
  try {
    return process.env.NODE_ENV !== "production";
  } catch {
    return false;
  }
}

type DeviceStateLayout = readonly string[];
/** One collect, each value under its layout name. */
type DeviceState<L extends DeviceStateLayout> = { readonly [K in L[number]]: number };

export class CoreEngine implements EngineReadout {
  private readonly _handle: number;
  private readonly _generation: number;
  private _disposed = false;

  private _compiled: CompiledCircuit | null = null;
  private _netV: Record<string, number> = {};
  private _elementI: Record<string, number> = {};
  private _digitalState: Record<string, number> = {};
  private _elementChannelI: Record<string, number[]> = {};
  private _lastConverged = false;
  /** The loaded circuit, which `resetFailures` re-derives the static warnings from, as classic's `this.circuit`. */
  private _circuit: SimCircuit | null = null;
  /**
   * W2c: the loaded circuit as it was at the load, which the next reload's
   * carry maps from. A copy: a host may edit the circuit object it loaded in
   * place and reload that same object (classic keeps what it needs at load,
   * its EEPROM's contents hash and a battery's authored charge).
   */
  private _loadedAs: SimCircuit | null = null;
  /** The static warnings and the announce queue (W1g point 11). A reload carries a same-kind component's entries, as classic's load (W2c); coldLoad starts afresh. */
  private _warnings = new WarningLedger();
  /**
   * W2c: each EEPROM's image as this facade last knew it (the ROM blob it
   * loaded, then every image `takeEepromUpdates` or a reload drained), by
   * component id: what a reload onto the same authored contents loads as
   * the new ROM blob, so a written byte survives it as in classic.
   */
  private _eepromImages = new Map<string, Uint8Array>();
  /**
   * RAMUPD: RAMs whose change a carrying reload drained before it was handed
   * out, each with the `params.contents` it was loaded from: the next
   * takeRamUpdates reports those the reload carried (same kind, same
   * contents), as classic keeps a carried chip's baseline.
   */
  private _ramPending = new Map<string, unknown>();
  /** Component ids `setParams` has already reported as unknown, so a host retrying the same stale id every frame logs it once (ruling R41). Per engine, kept across loads. */
  private _reportedUnknownParamIds = new Set<string>();
  /** Whether advanceFor has already warned that this core has no `bo_engine_advance_for` (logged once per engine). */
  private _warnedNoAdvanceFor = false;
  private _lastAdvanceFailure: CoreAdvanceFailure | null = null;
  /** Bumped at every load() call, so a snapshot knows whether the program it was taken on is still the one loaded (W2a). */
  private _loadSerial = 0;
  /** W2b: the nets the observer samples, in take order (`null`: disarmed); a load disarms. */
  private _acquired: readonly string[] | null = null;
  /** W2b piece 4: the components whose charge is armed, in take order, with each one's channel count (`null`: disarmed); a load disarms. */
  private _charged: { readonly ids: readonly string[]; readonly channels: readonly number[] } | null = null;
  /** Per component, every knob value `setParams` has been given since the load (a pot's `position`, `rTotal`, `taper`). */
  private _knobs = new Map<string, Record<string, number | string>>();

  // Facade-side clock. Classic SimEngine.load() never resets `this.simTime`
  // — only coldLoad() does (confirmed by reading sim-engine.ts: `load()` has
  // no `this.simTime = 0` anywhere in it) — so a live-edit reload must keep
  // the facade's simTime moving forward exactly like classic does.
  //
  // Unlike W0, this is no longer just a facade-side fiction layered on top of
  // a Rust clock that restarts at 0: load() always passes the carried-over
  // simTime as `START_TIME` (option key 7, core/README.md's Options table),
  // so RUST'S OWN internal clock is seeded at the same absolute instant. That
  // is what lets `advance(tEnd)` hand `tEnd` to `bo_engine_advance` directly
  // — no TS-side offset arithmetic translates it first — and it's the fix for
  // the reload bug this replaced: before START_TIME existed, Rust always
  // restarted at 0 regardless of the facade's clock, so a time-dependent read
  // (a floating-input bucket, a waveform phase) taken right after a non-zero-
  // time reload would key on the wrong instant.
  //
  // `_simTime` is the SOURCE OF TRUTH for the public `simTime` getter. On a
  // successful advance() it is set to exactly `tEnd` — not re-derived from
  // `bo_engine_time()`'s readback — because the contract guarantees
  // `bo_engine_advance` either reaches `t_end` exactly (Rust stores the f64
  // it is given, with no arithmetic done on it in TS first now) or fails
  // outright, so the value the caller asked for IS the value now current. On
  // a NON-CONVERGENT advance() (-4/-7, core/README.md's "A failed advance"),
  // `_simTime` IS read back from `bo_engine_time()` instead: Rust kept the
  // state of the last instant it actually completed, and that instant — not
  // the `tEnd` that was requested — is what the caller must see.
  private _simTime = 0;

  constructor() {
    if (!coreReady()) {
      throw new CoreNotInitializedError(
        "new CoreEngine(): initCore() must be awaited (and must have succeeded) before " +
          "constructing a CoreEngine.",
      );
    }
    this._generation = coreGeneration();
    this._handle = coreCall((exports) => exports.bo_engine_create());
    coreEngineFinalizer.register(this, { handle: this._handle, generation: this._generation }, this);
  }

  /**
   * Every public method's first line: disposed, stale-generation, and
   * poisoned are all refused before anything else runs — INCLUDING a pure
   * cached-value getter like getNetV(). A poisoned instance could in
   * principle leave a cached readout technically still accurate (it was
   * copied out before the trap), but "some methods still work while
   * poisoned and some don't" is a worse contract than "poisoned means
   * refuses everything, uniformly, until initCore() runs again."
   */
  private _checkGeneration(): void {
    if (this._disposed) {
      throw new Error("CoreEngine: this engine has been disposed; construct a new one.");
    }
    if (coreGeneration() !== this._generation) {
      throw new CoreStaleInstanceError(
        "this CoreEngine was created against an earlier brownout core instance. initCore() " +
          "has been called again since (e.g. to recover from a poisoned instance), which " +
          "instantiates a fresh module with its own handle table — this engine's handle no " +
          "longer refers to anything there. Construct a new CoreEngine after re-initialising.",
      );
    }
    // A no-op ABI call, purely to route through coreCall's own poisoned/
    // uninitialized checks (CorePoisonedError / CoreNotInitializedError).
    coreCall((exports) => exports);
  }

  /**
   * True when this engine is still safe to use RIGHT NOW: not disposed, its
   * recorded generation matches the live one, and the live instance is
   * `"ready"` (not poisoned, not uninitialized). Never throws — unlike
   * `_checkGeneration()`, this is a query a caller uses to decide WHETHER to
   * call a method, not a guard inside one. A host adapter holding a
   * long-lived `CoreEngine` (HeadlessRunner) uses this to notice when its
   * cached engine has been superseded by a re-init (e.g. trap recovery) and
   * needs to be dropped and replaced, rather than finding out via a thrown
   * `CoreStaleInstanceError` on the next call.
   */
  isCurrent(): boolean {
    return !this._disposed && coreStatus() === "ready" && coreGeneration() === this._generation;
  }

  /** Every readout's guard: generation-fresh AND a program is currently (successfully) loaded. */
  private _requireLoaded(): CompiledCircuit {
    this._checkGeneration();
    if (!this._compiled) {
      throw new CoreNotLoadedError(
        "CoreEngine: no program is loaded — load() has not been called, or the most recent " +
          "call failed. See load()'s doc comment: a failed load() always clears the previously " +
          "loaded program's readouts too.",
      );
    }
    return this._compiled;
  }

  /**
   * Compile `circuit` and load it onto the core. `implementedKinds` is NOT
   * the "safe to route here" accuracy gate (that's `CORE_SUPPORTED_KINDS` /
   * select.ts, a host-adapter concern) — it is only "which kinds can this
   * compiler even produce a program for," and almost never needs to be
   * narrowed by a caller of `CoreEngine` directly.
   *
   * `options.simTime`, when given, is the facade time the JUST-LOADED
   * program starts at — overriding whatever this engine's own clock already
   * read, rather than carrying it forward as a bare `load(circuit)` does
   * (see the class doc comment on `_simTime`). This is for a host
   * adapter switching a live-edit reload from ANOTHER engine onto this one
   * (HeadlessRunner.load(): "classic to core" passes the classic engine's
   * current simTime here) — a caller loading onto an engine that was already
   * running should not pass it. Must be finite and `>= 0`, or this throws a
   * `RangeError` before anything else (before even a topology/parameter
   * check) — a caller bug, not a circuit problem, so unlike a rejected
   * circuit it does NOT clear this engine's currently loaded program.
   *
   * **Carry** (W2c, classic's `load()`, core/README.md "Carry"). A load
   * onto a loaded program, with no `options.simTime`, carries its state:
   * capacitor charges by id or net-pair fingerprint, IC state and outputs
   * in flight, a battery's charge, the slow physics and latched failures,
   * each kind-gated as classic's, an EEPROM's written image onto the same
   * authored contents, and the warnings of components whose id and kind
   * survive, none announced again. The program goes to the core as v4 with
   * its `CARRY` block. A load given a time (another engine's, or a cold
   * start), a core without the carry exports, and {@link coldLoad} carry
   * nothing. A carry the core fails to take (bringing the old program to its
   * time, `-4`/`-7`) throws `CoreUnsupportedError` with `carry:`-prefixed
   * reasons, the engine left with no program as after any failed load: the
   * host routes it as a load-time failure, or calls {@link coldLoad}.
   *
   * `options`' other fields (`integrationMethod`, and the exactness switches)
   * pass straight through to `compileCircuit` (compile/index.js's
   * `CompileOptions`) — the ambient temperature option is NOT here, since
   * `compileCircuit` always derives it from `circuit.environment` itself.
   * `startTimeS` is the one exception: this method ALWAYS overrides it with
   * `previousSimTime` (below) before calling compileCircuit, regardless of
   * whether the caller's `options` happened to set it — "the facade passes
   * START_TIME on every load" means this engine's own carried-over clock is
   * the only source for it, never a caller-supplied compile option.
   *
   * Throws `CoreUnsupportedError` (with `reasons`) for anything compileCircuit
   * rejects, for a Rust-side topology rejection (`bo_engine_load` code -3,
   * reason prefixed `topology:`), for a load-time delta-cycle livelock
   * (code -7, reason prefixed `livelock:`), or for a load-time solve failure
   * (code -4, reason prefixed `solve-failed:` — finding 11: W1c's IC-supply
   * fixed point not converging is an ordinary way to reach this) — decision
   * 8's load-settle pass covers all three; see `mapLoadFailure`'s doc
   * comment. Throws `CoreLoadError` for -1/-2/-5/-8 (see `mapLoadFailure`'s
   * doc comment for why -2 is grouped there, not with -3/-4/-7). In every
   * OTHER throwing case this engine ends up in the "no program loaded" state
   * (see the class doc comment) regardless of what was loaded before.
   */
  load(
    circuit: SimCircuit,
    implementedKinds: ReadonlySet<string> = CORE_IMPLEMENTED_KINDS,
    options?: CoreEngineLoadOptions,
  ): void {
    this._load(circuit, implementedKinds, options, true);
  }

  /**
   * Classic's `coldLoad` (W2c): load `circuit` at time 0 with nothing carried,
   * every capacitor, register and integrator at its power-on value, as a
   * fresh engine would. Throws as {@link load} does.
   */
  coldLoad(
    circuit: SimCircuit,
    implementedKinds: ReadonlySet<string> = CORE_IMPLEMENTED_KINDS,
    options?: Omit<CoreEngineLoadOptions, "simTime">,
  ): void {
    this._load(circuit, implementedKinds, { ...(options ?? {}), simTime: 0 }, false);
  }

  /**
   * W2c's carry, taken off the loaded program before a reload replaces it:
   * the core's records (`bo_engine_carry_take`), what they were taken from,
   * and every EEPROM's current image (the dirty ones drained here: the
   * records carry their dirty flags, so the new program still reports them
   * to the host). `null` when nothing is loaded, or the core has no carry
   * exports (R100 (a): an older core loads cold). A take that fails (its
   * clamp to the engine's time: `-4`, `-7`) is the error `_load` throws once
   * it has cleared the program, as a load-time failure: a reload that
   * silently went cold would drop the charges, registers and latches the
   * user edited around.
   */
  private _takeCarry(): { records: CarryRecord[]; from: { circuit: SimCircuit; compiled: CompiledCircuit } } | Error | null {
    const compiled = this._compiled;
    const circuit = this._loadedAs;
    if (!compiled || !circuit) return null;
    const raw = coreCall((exports) => {
      if (typeof exports.bo_engine_carry_take !== "function" || typeof exports.bo_engine_carry_ptr !== "function") return null;
      const len = exports.bo_engine_carry_take(this._handle);
      if (len < 0) return carryFailure(len, readCoreErrorMessage(exports));
      return copyF64(exports, exports.bo_engine_carry_ptr(this._handle) >>> 0, len);
    });
    if (raw === null || raw instanceof Error) return raw;
    this._drainEepromImages(compiled);
    return { records: decodeCarry(raw), from: { circuit, compiled } };
  }

  private _load(
    circuit: SimCircuit,
    implementedKinds: ReadonlySet<string>,
    options: CoreEngineLoadOptions | undefined,
    carrying: boolean,
  ): void {
    this._checkGeneration();

    const requestedSimTime = options?.simTime;
    if (requestedSimTime !== undefined && (!Number.isFinite(requestedSimTime) || requestedSimTime < 0)) {
      throw new RangeError(
        `CoreEngine.load: options.simTime must be a finite number >= 0, got ${String(requestedSimTime)}.`,
      );
    }

    // The facade CLOCK (`_simTime`) is independent of `_compiled` on
    // purpose: clearing the loaded PROGRAM's state below must not reset the
    // clock, even when `_compiled` is ALREADY null going in (a previous
    // load() call failed). Reading `this._simTime` here (unless the caller
    // supplied an explicit `options.simTime` to seed it from) — rather than
    // branching on `_compiled` — is what makes a fail-then-succeed sequence
    // resume at the pre-failure time instead of restarting at 0; see
    // engine.test.ts's "does not reset the clock" test for exactly this.
    const previousSimTime = requestedSimTime ?? this._simTime;

    // W2c: a reload carries the loaded program's state, as classic's load()
    // does. Not when the caller seeds the clock (`options.simTime`: another
    // engine's time, or a cold start), since the carry is this engine's own,
    // at its own time.
    // RAMUPD: what the program being replaced has not handed out yet (the core re-baselines every RAM at a load).
    if (carrying && requestedSimTime === undefined && this._compiled) {
      const contentsOf = new Map(this._loadedAs?.components.map((c) => [c.id, c.params.contents]) ?? []);
      for (const id of Object.keys(this._takeRamUpdatesRaw(this._compiled))) this._ramPending.set(id, contentsOf.get(id));
    } else {
      this._ramPending.clear();
    }
    const taken = carrying && requestedSimTime === undefined ? this._takeCarry() : null;
    const previousWarnings = this._warnings;

    // Clear the PROGRAM state now. Every throw from this point on leaves the
    // engine correctly reporting "no program loaded" instead of re-serving
    // the OLD circuit's readouts (see the class doc comment for why this
    // diverges from what the Rust side itself does on a failed reload).
    // Every load, failed ones included, retires the snapshots taken before
    // it: a successful one replaces Rust's table, and after a failed one no
    // program is loaded here to restore onto.
    this._loadSerial++;
    this._compiled = null;
    this._lastAdvanceFailure = null;
    // A load disarms the observer and the charge (core/README.md,
    // "Acquisition", "Charge"): the host arms them again for the new program.
    this._acquired = null;
    this._charged = null;
    this._netV = {};
    this._elementI = {};
    this._digitalState = {};
    this._elementChannelI = {};
    this._lastConverged = false;
    this._circuit = null;
    this._loadedAs = null;
    this._knobs = new Map();
    this._warnings = new WarningLedger();
    if (taken instanceof Error) {
      throw taken;
    }
    const carried = taken;

    // `options`' other fields pass straight through: compileCircuit's
    // `CompileOptions` only reads integrationMethod/noSolutionCache/
    // noRailShortcut/forceStepped/startTimeS, so the extra `simTime` field
    // along for the ride (this method's own, above) is simply never read
    // there. `startTimeS` is forced to `previousSimTime` here — not passed
    // through from the caller — because THIS is "the facade passes
    // START_TIME on every load" (core/README.md, Options key 7): every load,
    // including one with no caller options at all, must seed Rust's clock
    // with wherever this engine's own clock already was.
    const eepromImages = carried ? eepromCarryImages(carried.from.circuit, circuit, this._eepromImages) : undefined;
    const result = compileCircuit(circuit, implementedKinds, { ...(options ?? {}), startTimeS: previousSimTime, ...(eepromImages ? { eepromImages } : {}) });
    if (!result.ok) {
      throw new CoreUnsupportedError(result.reasons);
    }
    const { compiled } = result;
    const records = carried ? mapCarry(carried.records, carried.from, { circuit, compiled }) : [];
    const program = records.length > 0 ? withCarryBlock(compiled.program, encodeCarry(records)) : compiled.program;

    coreCall((exports) => {
      // `>>> 0`: bo_alloc returns a wasm32 pointer, which crosses the ABI as
      // a signed i32 — JS sees a negative number once the address reaches
      // 2^31, which a typed-array view built on it would reject outright.
      const ptr = exports.bo_alloc(program.length) >>> 0;
      try {
        // A fresh view: `bo_alloc` may have grown memory, detaching any view
        // taken before this call (wasm.ts / core/README.md, "Memory").
        new Float64Array(exports.memory.buffer, ptr, program.length).set(program);
        const code = exports.bo_engine_load(this._handle, ptr, program.length);
        if (code !== 0) {
          throw mapLoadFailure(code, readCoreErrorMessage(exports));
        }
      } finally {
        exports.bo_free(ptr, program.length);
      }
    });

    // Success: adopt the new program. `_simTime` itself does not change here
    // (it already equals `previousSimTime`; nothing touched it above) — the
    // program was just loaded with START_TIME = previousSimTime (above), so
    // Rust's own internal clock is already at exactly this same instant, and
    // there is no separate facade-side offset left to record (see the class
    // doc comment).
    this._compiled = compiled;
    this._simTime = previousSimTime;
    this._lastConverged = true;
    if (carried) {
      // Classic carries a component's warnings onto the same id and kind.
      const kindBefore = new Map(carried.from.circuit.components.map((c) => [c.id, c.kind]));
      const kindAfter = new Map(circuit.components.map((c) => [c.id, c.kind]));
      this._warnings = previousWarnings.carryOnto((id) => kindBefore.get(id) !== undefined && kindBefore.get(id) === kindAfter.get(id));
    }
    // The images a load put in the ROM blobs that are not the authored
    // contents (carried ones); an EEPROM absent here holds its authoring.
    this._eepromImages = new Map(eepromImages ?? []);
    this._circuit = circuit;
    this._loadedAs = carrySnapshot(circuit);
    // Since START_TIME, as classic's load evaluates them at its simTime.
    this._warnings.evaluateStatic(circuit, compiled.nets, previousSimTime);
    this._publishReadouts();
  }

  /**
   * Advance to `tEnd` (absolute seconds — Rust's own clock IS the facade's
   * clock now that load() always seeds START_TIME with it; see the class doc
   * comment). `tEnd` earlier than the current simTime by more than float
   * slack throws a `RangeError` (core/README.md error -6): a caller bug, not
   * a circuit problem, so it is never wrapped in `CoreUnsupportedError`/
   * `CoreLoadError`. A non-finite `tEnd` (`NaN`/`Infinity`/`-Infinity`) is
   * rejected the same way, and BEFORE any ABI call: the Rust side's own
   * backwards-time guard (`t_end < self.time - TIME_EPS`) is false for NaN,
   * so a NaN or Infinite `tEnd` would otherwise reach `bo_engine_advance`,
   * succeed, and permanently disable that guard (every later comparison
   * against a NaN/Infinite clock is also false) — see engine.rs's `advance`.
   *
   * A NON-CONVERGENT advance (-4 solve failed, -7 delta-cycle livelock) does
   * NOT throw (core/README.md, "A failed advance": "the host treats this as
   * non-convergence, as classic's `lastConverged = false`... It is not a load
   * error"). Rust keeps the state of the last instant it actually completed,
   * so this sets `lastConverged = false`, reads `simTime` back from
   * `bo_engine_time()` (the instant Rust actually reached, not the `tEnd`
   * that was requested), and leaves the published readouts exactly as the
   * last successful call left them — that IS "the last good instant" the
   * contract promises, so there is nothing to re-publish. Every other
   * non-zero code is still a genuine error and throws `CoreLoadError`, as
   * before.
   */
  advance(tEnd: number): void {
    this._requireLoaded();
    if (!Number.isFinite(tEnd)) {
      throw new RangeError(`CoreEngine.advance: tEnd must be a finite number, got ${String(tEnd)}.`);
    }
    const code = coreCall((exports) => exports.bo_engine_advance(this._handle, tEnd));
    if (code === 0) {
      // Set to exactly `tEnd`, not re-derived from `bo_engine_time()`'s
      // readback: the contract guarantees bo_engine_advance either reaches
      // `t_end` exactly or fails outright, and `tEnd` now reaches Rust with
      // no TS-side arithmetic done on it first, so the value the caller asked
      // for IS the value now current.
      this._simTime = tEnd;
      this._lastConverged = true;
      this._lastAdvanceFailure = null;
      this._publishReadouts();
      return;
    }
    if (code === -6) {
      throw new RangeError(
        `CoreEngine.advance(${tEnd}): time cannot move backwards (current simTime is ${this._simTime}).`,
      );
    }
    if (code === -4 || code === -7) {
      this._failAdvance(code);
      return;
    }
    const message = coreCall((exports) => readCoreErrorMessage(exports));
    throw new CoreLoadError(`bo_engine_advance failed (code ${code}): ${message}`);
  }

  /**
   * The yielding advance (ruling R86, core/README.md "A yielding advance"):
   * {@link advance} toward `tEnd` for about `budgetMs` of wall time on the
   * loader's clock (`env.bo_host_now_ms`, {@link coreImports}).
   *
   * - `"reached"`: as `advance`'s success (`simTime === tEnd`, readouts
   *   published).
   * - `"yielded"`: not an error. The core stopped at an instant short of
   *   `tEnd` when the budget ran out; `simTime` is that instant (read back),
   *   `lastConverged` stays true and the readouts are that instant's. Call
   *   again with the SAME `tEnd` and the core goes on with the same host
   *   step, so the run is the unsplit one bit for bit; a different target or
   *   any input in between (`setParams`, a load, a restore...) starts a new
   *   host step.
   * - `"failed"`: `-4`/`-7` exactly as `advance` makes them (`lastConverged`
   *   false, `simTime` read back, readouts left at the last good call), with
   *   {@link lastAdvanceFailure} saying which and why. Never a yield.
   *
   * A non-finite `tEnd`, a non-finite or negative `budgetMs`, or a `tEnd` in
   * the past throws `RangeError`, as `advance` does. A budget of 0 never
   * yields. A core built without `bo_engine_advance_for` runs `advance`
   * instead (which cannot yield, so a long one blocks the caller) and warns
   * once per engine.
   */
  advanceFor(tEnd: number, budgetMs: number): CoreAdvanceOutcome {
    this._requireLoaded();
    if (!Number.isFinite(tEnd)) {
      throw new RangeError(`CoreEngine.advanceFor: tEnd must be a finite number, got ${String(tEnd)}.`);
    }
    if (!Number.isFinite(budgetMs) || budgetMs < 0) {
      throw new RangeError(`CoreEngine.advanceFor: budgetMs must be a finite number >= 0, got ${String(budgetMs)}.`);
    }
    const code = coreCall((exports) =>
      typeof exports.bo_engine_advance_for === "function" ? exports.bo_engine_advance_for(this._handle, tEnd, budgetMs) : null,
    );
    if (code === null) {
      if (!this._warnedNoAdvanceFor) {
        this._warnedNoAdvanceFor = true;
        console.warn(
          "CoreEngine.advanceFor: this brownout core module has no bo_engine_advance_for (built before R86); " +
            "running a plain advance, which cannot yield and blocks until it reaches the target.",
        );
      }
      this.advance(tEnd);
      return this._lastConverged ? "reached" : "failed";
    }
    if (code === 0) {
      this._simTime = tEnd;
      this._lastConverged = true;
      this._lastAdvanceFailure = null;
      this._publishReadouts();
      return "reached";
    }
    if (code === 1) {
      // The core published the readouts of the instant it stopped at.
      this._simTime = coreCall((exports) => exports.bo_engine_time(this._handle));
      this._lastConverged = true;
      this._lastAdvanceFailure = null;
      this._publishReadouts();
      return "yielded";
    }
    if (code === -6) {
      throw new RangeError(
        `CoreEngine.advanceFor(${tEnd}): time cannot move backwards (current simTime is ${this._simTime}).`,
      );
    }
    if (code === -4 || code === -7) {
      this._failAdvance(code);
      return "failed";
    }
    const message = coreCall((exports) => readCoreErrorMessage(exports));
    throw new CoreLoadError(`bo_engine_advance_for failed (code ${code}): ${message}`);
  }

  /**
   * The last failed advance's code and the core's message, or `null` when
   * the last `advance`/`advanceFor` did not fail. A load clears it.
   */
  get lastAdvanceFailure(): CoreAdvanceFailure | null {
    return this._lastAdvanceFailure;
  }

  /** A non-convergent advance (-4, -7): the state of the last completed instant, its time read back, the readouts left as they were. */
  private _failAdvance(code: number): void {
    const message = coreCall((exports) => readCoreErrorMessage(exports));
    this._simTime = coreCall((exports) => exports.bo_engine_time(this._handle));
    this._lastConverged = false;
    this._lastAdvanceFailure = { code, message };
  }

  /**
   * Applies a live parameter update to already-loaded devices through
   * `bo_engine_set_params` (core/README.md's ABI v2, owner decision 1) rather
   * than a reload — the mechanism `test/core/equivalence/stimuli.ts`'s
   * `replayStimuliOnCore` uses to replay a verify-script phase's toggles
   * without discarding capacitor charge, register contents or pending delays
   * the way a reload would.
   *
   * Each `change.params` entry is resolved through the SAME per-kind value
   * resolver the compiler itself used at load time (`compile/index.js`'s
   * `LIVE_PARAM_SPECS`, built from each kind-family module's own resolver
   * functions — e.g. compile/passives.ts's `resolveSwitchClosed`), so a live
   * toggle and the initial compiled value agree bit for bit ("converting
   * values with the same resolution as the compiler", this worker's brief).
   *
   * Every `(deviceIndex, paramIndex, value)` triple is validated on THIS side
   * before any ABI call — belt and braces, mirroring `ProgramWriter
   * .addDevice`'s own "validate, but the reader is still the real source of
   * truth" stance:
   * - an unknown `componentId` (no device compiled for it) is skipped, and
   *   the call returns `false` (ruling R41, 2026-10-21). A host edits the
   *   circuit while param changes are in flight, so an id the loaded program
   *   no longer holds is routine; classic has no runtime param call at all
   *   and its reload path ignores an override for an absent component the
   *   same way. Outside production the id is logged once per engine
   *   (`isDevBuild`); the rest of the batch is still validated and applied.
   * - an unknown param name for a known device's kind, or a param that
   *   exists but is NOT live (`CORE_RECORD_SHAPES.get(kindCode).liveParams`)
   *   each throw a plain `RangeError` naming exactly what was wrong — a
   *   caller/corpus-data bug, not a circuit fact, so (like `load()`'s
   *   `options.simTime` check) this is refused before anything else runs and
   *   never wrapped in `CoreUnsupportedError`/`CoreLoadError`. This is what
   *   makes a stimulus phase that sets a non-live param fail clearly instead
   *   of being silently skipped.
   * - every change's every triple is collected FIRST; only once all of them
   *   validate are they sent to `bo_engine_set_params` in ONE call ("applied
   *   as ONE event at the current time", the contract's own wording), and
   *   readouts are republished exactly as after `advance()`. An empty
   *   `changes` (or every change's own `params` empty) makes no ABI call at
   *   all and republishes nothing — there is nothing to apply.
   * - a non-zero `bo_engine_set_params` return (code `-8`, invalid argument —
   *   should not happen given the checks above, since the contract's own
   *   validation is the same rules already enforced here, but the ABI
   *   remains the authority) throws `CoreLoadError`, exactly like a
   *   `bo_engine_load`/`bo_engine_advance` failure.
   *
   * Returns `true` when every change named a component the loaded program
   * holds (an empty `changes` included), `false` when at least one was
   * skipped as unknown.
   */
  setParams(changes: readonly CoreParamChange[]): boolean {
    const compiled = this._requireLoaded();

    const deviceIndexByComponentId = new Map<string, number>();
    compiled.devices.forEach((device, index) => deviceIndexByComponentId.set(device.componentId, index));

    const triples: number[] = [];
    // Knob state is kept only once the batch is applied, so a refused batch leaves the next one where it was.
    const pendingKnobs = new Map<string, Record<string, number | string>>();
    let allKnown = true;
    for (const change of changes) {
      const deviceIndex = deviceIndexByComponentId.get(change.componentId);
      if (deviceIndex === undefined) {
        allKnown = false;
        if (isDevBuild() && !this._reportedUnknownParamIds.has(change.componentId)) {
          this._reportedUnknownParamIds.add(change.componentId);
          console.warn(
            `CoreEngine.setParams: no device for component "${change.componentId}" in the loaded program; ` +
              "the change was skipped.",
          );
        }
        continue;
      }
      const kind = compiled.devices[deviceIndex]!.kind;
      const spec = LIVE_PARAM_SPECS.get(kind);
      const kindCode = CORE_KIND_CODES[kind as CoreKindCodeName];
      const shape = CORE_RECORD_SHAPES.get(kindCode);

      // A knob name (a pot's `position`, `rTotal`, `taper`) is not a wire param: every knob value given so far,
      // this call's last, laid over the component's own params, expands to the wire params it moves (W1h H1b).
      const wire: Array<[string, number | string]> = [];
      const knob: Record<string, number | string> = {};
      for (const [paramName, rawValue] of Object.entries(change.params)) {
        if (spec?.knobNames?.includes(paramName)) knob[paramName] = rawValue;
        else wire.push([paramName, rawValue]);
      }
      if (Object.keys(knob).length > 0) {
        const component = this._circuit?.components.find((c) => c.id === change.componentId);
        if (!component || !spec?.expandKnob) {
          throw new RangeError(`CoreEngine.setParams: component "${change.componentId}" has no knob to move.`);
        }
        const merged = { ...(pendingKnobs.get(change.componentId) ?? this._knobs.get(change.componentId) ?? {}), ...knob };
        const expanded = spec.expandKnob(component, merged, this._circuit ?? undefined);
        wire.unshift(...Object.entries(expanded));
        pendingKnobs.set(change.componentId, merged);
      }

      for (const [paramName, rawValue] of wire) {
        if (!spec) {
          throw new RangeError(
            `CoreEngine.setParams: component "${change.componentId}" (kind "${kind}") has no live params at all.`,
          );
        }
        const paramIndex = spec.paramNames.indexOf(paramName);
        if (paramIndex === -1) {
          throw new RangeError(
            `CoreEngine.setParams: kind "${kind}" has no param named "${paramName}" (component "${change.componentId}").`,
          );
        }
        if (!shape || !shape.liveParams.includes(paramIndex)) {
          throw new RangeError(
            `CoreEngine.setParams: kind "${kind}"'s param "${paramName}" (index ${paramIndex}) is not live — ` +
              `it can only be set by loading a new program (component "${change.componentId}").`,
          );
        }
        const value = spec.resolveLiveValue(paramName, rawValue);
        triples.push(deviceIndex, paramIndex, value);
      }
    }

    // Nothing to apply — no ABI call, no republish. (`changes` empty, every
    // change's own `params` empty, or every change skipped as unknown.)
    if (triples.length === 0) return allKnown;

    coreCall((exports) => {
      // `>>> 0`: see load()'s bo_alloc comment — same i32 sign issue for
      // every pointer this ABI returns.
      const ptr = exports.bo_alloc(triples.length) >>> 0;
      try {
        new Float64Array(exports.memory.buffer, ptr, triples.length).set(triples);
        const code = exports.bo_engine_set_params(this._handle, ptr, triples.length);
        if (code !== 0) {
          throw new CoreLoadError(`bo_engine_set_params failed (code ${code}): ${readCoreErrorMessage(exports)}`);
        }
      } finally {
        exports.bo_free(ptr, triples.length);
      }
    });

    for (const [componentId, knob] of pendingKnobs) this._knobs.set(componentId, knob);
    this._publishReadouts();
    return allKnown;
  }

  /**
   * The circuit's environment moved without a reload (R56 4; W1h H1b). Classic reads `circuit.environment` at
   * every stamp, so a host that changes the lux sees every LDR follow at the next step; the core's LDR carries its
   * resolved resistance as live param 0, so this writes `ldrLiveResistance` at the new lux into every LDR in one
   * `setParams` batch (classic's `environment.lux ?? params.lux ?? 100`: a circuit lux overrides each part's own)
   * and keeps the facade's copy of the circuit current, so a reload from it agrees.
   *
   * `temperatureC`: a thermistor reads its ambient live (W1h H4c, classic's `environment.temperatureC ?? params.tempC
   * ?? 25`), so a new one is written into every thermistor in the same batch. Every other kind that reads the
   * ambient bakes it in at load (an LED's junction and a part with a thermal record read the program's `AMBIENT_C`, a
   * battery's record its temperature factor and operating point), so a change on a circuit holding one throws
   * `RangeError` and asks for a reload rather than run on at the old ambient. Passing the ambient already in force
   * is always accepted. A circuit with no environment temperature still takes one: classic's thermistor then reads
   * it over its own `params.tempC`, so setting 25 on such a circuit moves a thermistor authored at 5.
   */
  setEnvironment(environment: { readonly lux?: number; readonly temperatureC?: number }): void {
    const compiled = this._requireLoaded();
    const circuit = this._circuit!;
    const ambient = circuit.environment?.temperatureC ?? 25;
    // What the load-time readers see (the program ambient) and what a thermistor reads (the environment's own key,
    // over its params.tempC) differ when the circuit has no environment temperature.
    const movesAmbient = environment.temperatureC !== undefined && environment.temperatureC !== ambient;
    const setsTemperature = environment.temperatureC !== undefined && environment.temperatureC !== circuit.environment?.temperatureC;
    if (setsTemperature && !Number.isFinite(environment.temperatureC)) {
      throw new RangeError(`CoreEngine.setEnvironment: temperatureC must be finite, got ${String(environment.temperatureC)}.`);
    }
    if (movesAmbient) {
      const fixedReader = compiled.devices.find((d) => AMBIENT_AT_LOAD_KINDS.has(d.kind)) ?? (compiled.thermalDevices.size > 0 ? { kind: "thermal record" } : undefined);
      if (fixedReader) {
        throw new RangeError(
          `CoreEngine.setEnvironment: temperatureC ${environment.temperatureC} differs from the loaded ambient ${ambient}, ` +
            `and a ${fixedReader.kind} reads the ambient fixed at load; reload the circuit with the new environment.`,
        );
      }
    }
    if (environment.lux !== undefined && !Number.isFinite(environment.lux)) {
      throw new RangeError(`CoreEngine.setEnvironment: lux must be finite, got ${String(environment.lux)}.`);
    }
    if (environment.lux === undefined && !setsTemperature) return;
    const next: SimCircuit = {
      ...circuit,
      environment: {
        ...circuit.environment,
        ...(environment.lux !== undefined ? { lux: environment.lux } : {}),
        ...(setsTemperature ? { temperatureC: environment.temperatureC } : {}),
      },
    };
    const changes: CoreParamChange[] = [];
    for (const device of compiled.devices) {
      const component = next.components.find((c) => c.id === device.componentId)!;
      if (device.kind === "ldr" && environment.lux !== undefined) {
        changes.push({ componentId: device.componentId, params: { R: ldrLiveResistance(component, ldrEnvLux(next, component)) } });
      }
      if (device.kind === "thermistor" && setsTemperature) {
        changes.push({ componentId: device.componentId, params: { ambientC: thermistorEnvTempC(next, component) } });
      }
    }
    this.setParams(changes);
    this._circuit = next;
  }

  /**
   * Seeds a 74ls189's 16 stored nibbles through `bo_engine_seed_memory`
   * (core/README.md's ABI v2, W1d, owner decision 2): a write to the live
   * words from outside the circuit. A 189 powers on at 0xF, or holding its
   * `params.contents` when it has them (a power-on preload, README's
   * memories point 2a); a seed replaces what it holds now and never the
   * preload, so a power loss brings the preload back over a seed as it does
   * over a write.
   *
   * `nibbles[i]` is the nibble stored at address `i`, in TRUE sense
   * (classic's `mem{i}`; the `/o` pins show its complement) — an integer in
   * `[0, 15]`.
   *
   * Every check below runs BEFORE any ABI call, exactly `setParams`'s own
   * "validate everything on this side first, but the ABI remains the
   * authority" stance:
   * - an unknown `componentId` (no device compiled for it), or one whose
   *   compiled kind is not `74ls189`, throws a plain `RangeError` — a
   *   caller/corpus-data bug, not a circuit fact, so (like `setParams`'s own
   *   unknown-param checks; ruling R41 made only `setParams`'s unknown
   *   component a skip) this is refused before
   *   anything else runs and never wrapped in `CoreUnsupportedError`/
   *   `CoreLoadError`;
   * - `nibbles.length !== 16`, or any value that is not an integer in
   *   `[0, 15]`, throws `RangeError` naming the offending index (README:
   *   "Any other kind, an index out of range, `len_f64 != 16`, or a bad
   *   value is `-8`, validated in full before anything changes" — the checks
   *   here are the TS-side mirror of that same rule, which should make a
   *   non-zero `bo_engine_seed_memory` return unreachable in practice; it
   *   still throws `CoreLoadError` rather than being assumed impossible).
   *
   * Applies as ONE event at the current time (README): the device is
   * re-evaluated in a delta cycle there, so readouts are republished exactly
   * as after `advance()`/`setParams()`.
   */
  setMemoryContents(componentId: string, nibbles: readonly number[]): void {
    const compiled = this._requireLoaded();

    const deviceIndex = compiled.devices.findIndex((device) => device.componentId === componentId);
    if (deviceIndex === -1) {
      throw new RangeError(
        `CoreEngine.setMemoryContents: no device for component "${componentId}" in the loaded program.`,
      );
    }
    const kind = compiled.devices[deviceIndex]!.kind;
    if (kind !== "74ls189") {
      throw new RangeError(
        `CoreEngine.setMemoryContents: component "${componentId}" (kind "${kind}") does not accept a memory ` +
          "seed — only a 74ls189 does.",
      );
    }
    if (nibbles.length !== 16) {
      throw new RangeError(
        `CoreEngine.setMemoryContents: component "${componentId}" needs exactly 16 nibble values, got ` +
          `${nibbles.length}.`,
      );
    }
    nibbles.forEach((value, i) => {
      if (!Number.isInteger(value) || value < 0 || value > 15) {
        throw new RangeError(
          `CoreEngine.setMemoryContents: component "${componentId}"'s nibble[${i}] must be an integer in ` +
            `[0, 15], got ${value}.`,
        );
      }
    });

    coreCall((exports) => {
      // `>>> 0`: see load()'s bo_alloc comment — same i32 sign issue for
      // every pointer this ABI returns.
      const ptr = exports.bo_alloc(16) >>> 0;
      try {
        new Float64Array(exports.memory.buffer, ptr, 16).set(nibbles);
        const code = exports.bo_engine_seed_memory(this._handle, deviceIndex, ptr, 16);
        if (code !== 0) {
          throw new CoreLoadError(`bo_engine_seed_memory failed (code ${code}): ${readCoreErrorMessage(exports)}`);
        }
      } finally {
        exports.bo_free(ptr, 16);
      }
    });

    this._publishReadouts();
  }

  /**
   * Collects every EEPROM image that changed since the last call
   * (`bo_engine_take_eeprom_updates`/`bo_engine_eeprom_updates_ptr`,
   * core/README.md's ABI v2, W1d) and clears their dirty flags — the runtime
   * counterpart to classic's `SimEngine.takeEepromUpdates()`
   * (sim-engine.ts), whose `Record<string, Uint8Array>` shape (component id
   * to a FRESH `Uint8Array(size)` copy) this method reproduces exactly. `{}`
   * is the common no-op path: nothing has written to any EEPROM since the
   * last call (also what the W1d Rust stubs always return today — see this
   * worker's report).
   *
   * The wire buffer is `deviceIndex, W, word x W` per dirty EEPROM (README).
   * Each word is unpacked back into 4 little-endian bytes with plain shifts
   * — never a `Uint32Array`/host-endian view — the exact inverse of
   * compile/memories.ts's own `romWords` packing.
   */
  takeEepromUpdates(): Record<string, Uint8Array> {
    const compiled = this._requireLoaded();
    const out = this._takeEepromUpdatesRaw(compiled);
    for (const [id, bytes] of Object.entries(out)) this._eepromImages.set(id, bytes.slice());
    return out;
  }

  /**
   * W4AVR-24: classic's MCU host surface on the core (SimEngine.drainSerialOutput, drainMcuBusEvents,
   * writeSerialInput, readMcuEeprom), the board's values from `bo_engine_board_call`. The board runs ahead of the
   * engine; it hands out only what happened by the engine's time, so a caller sees what classic's lock-stepped board
   * gives at the same time.
   */
  drainSerialOutput(): Record<string, string> {
    const out: Record<string, string> = {};
    // W7-R7e: a Pico drains its USB CDC text (the REPL) here too; it answers no other board call.
    for (const [id, device] of this._boardDevices(MCU_BOARD_KINDS)) {
      const bytes = this._boardCall(device, 1);
      if (bytes.length === 0) continue;
      let text = "";
      for (const b of bytes) text += String.fromCharCode(b);
      out[id] = text;
    }
    return out;
  }

  /**
   * W7-R7f, test-only (scripts/perf/pico-corpus.ts splits a Pico's board current per pin with it): each Pico's pads
   * as the circuit sees them at the engine's time, header pin to classic's `pinDriveState` name (rp2040.ts: a bus
   * keeper shows as "input"), from the read-only board call op 16. Classic has no counterpart; nothing ships on it.
   */
  picoPadStates(): Record<string, Record<string, PinDriveState>> {
    const names: readonly PinDriveState[] = ["out-low", "out-high", "input", "input-pullup", "input-pulldown", "input"];
    const out: Record<string, Record<string, PinDriveState>> = {};
    for (const [id, device] of this._boardDevices(new Set(["raspberry_pi_pico"]))) {
      const codes = this._boardCall(device, 16);
      const pads: Record<string, PinDriveState> = {};
      PICO_LOGIC_PINS.forEach((pin, i) => {
        if (i < codes.length) pads[pin] = names[codes[i]!] ?? "input";
      });
      out[id] = pads;
    }
    return out;
  }

  /** Each board's serial, I2C and SPI traffic since the last call, with each event's start `t` (classic's shape). */
  drainMcuBusEvents(): Record<string, Array<McuBusEvent & { t: number }>> {
    const out: Record<string, Array<McuBusEvent & { t: number }>> = {};
    const i2cKinds = ["start", "restart", "stop", "address", "write", "read"] as const;
    for (const [id, device] of this._boardDevices()) {
      const raw = this._boardCall(device, 2);
      const events: Array<McuBusEvent & { t: number }> = [];
      for (let k = 1; k + 8 <= raw.length; k += 8) {
        const [t, cycle, bus, a, b, c, d, cycles] = raw.subarray(k, k + 8) as unknown as number[];
        if (bus === 0) events.push({ bus: "uart", cycle: cycle!, dir: a ? "tx" : "rx", value: b!, cycles: cycles!, t: t! });
        else if (bus === 2) events.push({ bus: "spi", cycle: cycle!, mosi: a!, miso: b!, cycles: cycles!, t: t! });
        else {
          const kind = i2cKinds[a!]!;
          if (kind === "address") events.push({ bus: "i2c", cycle: cycle!, cycles: cycles!, kind, address: b!, read: c === 1, ack: d === 1, t: t! });
          else if (kind === "write" || kind === "read") events.push({ bus: "i2c", cycle: cycle!, cycles: cycles!, kind, value: b!, ack: d === 1, t: t! });
          else events.push({ bus: "i2c", cycle: cycle!, cycles: cycles!, kind, t: t! });
        }
      }
      if (events.length === 0) continue;
      // Classic reports them in the order they happen (its I2C START can be logged ahead of an earlier byte).
      events.sort((x, y) => x.cycle - y.cycle);
      out[id] = events;
    }
    return out;
  }

  /** Types `text` (Latin-1, one byte per char) into a board's serial port at the engine's time. */
  writeSerialInput(componentId: string, text: string): void {
    const device = this._boardDevices().get(componentId);
    if (device === undefined || text.length === 0) return;
    const bytes = new Float64Array(text.length);
    for (let i = 0; i < text.length; i++) bytes[i] = text.charCodeAt(i) & 0xff;
    this._boardCall(device, 3, bytes);
    this._publishReadouts();
  }

  /** A board's 1 KB EEPROM (a copy), or null for a component that is not a board. */
  readMcuEeprom(componentId: string): Uint8Array | null {
    const device = this._boardDevices().get(componentId);
    return device === undefined ? null : Uint8Array.from(this._boardCall(device, 4));
  }

  /**
   * W4AVR-26: classic's source-level debugging (SimEngine.setMcuBreakpoints, stepMcu, resumeMcu, pausedMcus,
   * mcuDebugSnapshot, readMcuData, resetArduino). Breakpoints and step targets are program byte addresses; a board
   * pauses before the instruction there, at the engine time that instruction is due, and runs nothing while paused
   * while the rest of the circuit carries on. Calls that change a board take effect at the engine's time.
   */
  setMcuBreakpoints(componentId: string, addresses: readonly number[]): void {
    this._boardInput(componentId, 5, Float64Array.from(addresses));
  }

  /** Resumes a paused board until it reaches one of `addresses` with its stack pointer at or above `minSp`. */
  stepMcu(componentId: string, addresses: readonly number[], minSp: number): void {
    this._boardInput(componentId, 6, Float64Array.from([minSp, ...addresses]));
  }

  resumeMcu(componentId: string): void {
    this._boardInput(componentId, 7);
  }

  /**
   * Reset (restart) the board: its clock boots at the engine's time. `cause` (`McuResetCause`) makes it the reset of an
   * Uno's or Nano's button or upload, which runs the registered bootloader; without one, or with no image registered,
   * the sketch starts at address 0 with MCUSR 0. On a Raspberry Pi Pico (PICO2C-G, release blocker 74) the reset, with
   * no cause or "button", is a RUN pulse: the whole RP2040 resets, its watchdog and scratch registers with it, SRAM and
   * flash kept, and both cores boot again; "upload" is what the boot ROM does once a UF2 is written to flash: the chip
   * sits in the BOOTSEL ROM, the program not running, for the 500 ms the ROM's watchdog count takes (PICO2C-H), then a
   * watchdog reboot from flash (REASON TIMER). Entering BOOTSEL and the UF2 copy take no simulated time. Other
   * components are not affected by it.
   */
  resetArduino(componentId: string, cause?: McuResetCause): void {
    const code = cause === "button" ? 1 : cause === "upload" ? 2 : undefined;
    const device = this._boardDevices(MCU_BOARD_KINDS).get(componentId);
    if (device === undefined) return;
    this._boardCall(device, 11, code === undefined ? undefined : Float64Array.of(code));
    this._publishReadouts();
  }

  /** Paused boards, keyed by component id, with the address each is paused at; {} while all run. */
  pausedMcus(): Record<string, number> {
    const out: Record<string, number> = {};
    for (const [id, device] of this._boardDevices()) {
      const at = this._boardCall(device, 8);
      if (at.length > 0) out[id] = at[0]!;
    }
    return out;
  }

  /**
   * The board's CPU (PC as a byte address, SP, SREG, a copy of r0-r31, cycles); a running board's as it stands.
   * RESETAREF4: with `bootloaderSkippedAt`, the time of the run's first reset that ran no bootloader because none is
   * registered for the board's kind (`getMcuBootloader`), absent while there is none: the host's machine-readable report,
   * raised or not.
   */
  mcuDebugSnapshot(componentId: string): McuDebugSnapshot | null {
    const device = this._boardDevices().get(componentId);
    if (device === undefined) return null;
    const v = this._boardCall(device, 9);
    const skipped = v[36];
    // Absent while there is none, so the snapshot of a board that never skipped is classic's shape.
    const report = skipped === undefined || Number.isNaN(skipped) ? {} : { bootloaderSkippedAt: skipped };
    return { pc: v[0]!, sp: v[1]!, sreg: v[2]!, cycles: v[3]!, registers: Uint8Array.from(v.subarray(4, 36)), ...report };
  }

  /**
   * BOOTPOR: the engine time of the run's first power-on or brown-out reset that ran no bootloader because none is
   * registered for the board's kind (`getMcuBootloader`), absent while there is none. Raises no warning, and is apart
   * from `mcuDebugSnapshot` so a snapshot keeps classic's shape.
   */
  mcuPowerOnBootloaderSkippedAt(componentId: string): number | undefined {
    const device = this._boardDevices().get(componentId);
    return device === undefined ? undefined : this._boardCall(device, 18)[0];
  }

  /** A copy of `length` bytes of the board's data space from `address`, cut short at RAMEND. */
  readMcuData(componentId: string, address: number, length: number): Uint8Array | null {
    const device = this._boardDevices().get(componentId);
    return device === undefined ? null : Uint8Array.from(this._boardCall(device, 10, Float64Array.from([address, length])));
  }

  private _boardInput(componentId: string, op: number, args?: Float64Array): void {
    const device = this._boardDevices().get(componentId);
    if (device === undefined) return;
    this._boardCall(device, op, args);
    this._publishReadouts();
  }

  /** Board component id -> its board record (the first record compileBoardKind writes). */
  private _boardDevices(kinds: ReadonlySet<string> = BOARD_KINDS): Map<string, number> {
    const out = new Map<string, number>();
    const compiled = this._compiled;
    if (!compiled) return out;
    compiled.devices.forEach((device, i) => {
      if (kinds.has(device.kind) && !out.has(device.componentId)) out.set(device.componentId, i);
    });
    return out;
  }

  private _boardCall(device: number, op: number, args?: Float64Array): Float64Array {
    return coreCall((exports) => {
      // Optional in CoreExports: a core built without the `avr` feature still exports them (every device declines).
      if (!exports.bo_engine_board_call || !exports.bo_engine_board_ptr) throw new CoreLoadError("this core has no board calls");
      const n = args?.length ?? 0;
      const ptr = n > 0 ? exports.bo_alloc(n) >>> 0 : 0;
      try {
        if (n > 0) new Float64Array(exports.memory.buffer, ptr, n).set(args!);
        const len = exports.bo_engine_board_call(this._handle, device, op, ptr, n);
        if (len < 0) throw new CoreLoadError(`bo_engine_board_call failed (code ${len}): ${readCoreErrorMessage(exports)}`);
        return len === 0 ? new Float64Array(0) : copyF64(exports, exports.bo_engine_board_ptr(this._handle) >>> 0, len);
      } finally {
        if (n > 0) exports.bo_free(ptr, n);
      }
    });
  }

  /**
   * RAMUPD: classic's `SimEngine.takeRamUpdates()` on the core
   * (`bo_engine_take_ram_updates`): every 74ls189 whose words changed since
   * the last call or load, component id to a fresh Uint8Array(16) of its
   * words in true sense. `{}` is the common no-op path, and what a core
   * without the export always gives. RAMs a reload drained are reported
   * here with their words as they stand now, read as getIcState reads them.
   */
  takeRamUpdates(): Record<string, Uint8Array> {
    const compiled = this._requireLoaded();
    const out = this._takeRamUpdatesRaw(compiled);
    if (this._ramPending.size > 0) {
      const layout = IC_STATE_LAYOUT["74ls189"]!;
      const contentsOf = new Map(this._loadedAs?.components.map((c) => [c.id, c.params.contents]) ?? []);
      for (const [id, contents] of this._ramPending) {
        if (out[id] !== undefined || compiled.devices.find((device) => device.componentId === id)?.kind !== "74ls189") continue;
        // Onto other contents the chip started afresh: nothing of the old words is left to report.
        if (contentsOf.get(id) !== contents) continue;
        const state = this._readDeviceState(compiled, id, layout) as Record<string, number>;
        out[id] = Uint8Array.from(layout, (key) => state[key]!);
      }
      this._ramPending.clear();
    }
    return out;
  }

  private _takeRamUpdatesRaw(compiled: CompiledCircuit): Record<string, Uint8Array> {
    return coreCall((exports) => {
      if (typeof exports.bo_engine_take_ram_updates !== "function" || typeof exports.bo_engine_ram_updates_ptr !== "function") return {};
      const len = exports.bo_engine_take_ram_updates(this._handle);
      if (len < 0) throw new CoreLoadError(`bo_engine_take_ram_updates failed (code ${len}): ${readCoreErrorMessage(exports)}`);
      if (len === 0) return {};
      const raw = copyF64(exports, exports.bo_engine_ram_updates_ptr(this._handle) >>> 0, len);
      const out: Record<string, Uint8Array> = {};
      for (let offset = 0; offset < raw.length; ) {
        const device = compiled.devices[raw[offset++]!];
        const count = raw[offset++]!;
        // A device index outside the table would be Rust/TS drift: skipped, as _takeEepromUpdatesRaw does.
        if (device) out[device.componentId] = Uint8Array.from(raw.subarray(offset, offset + count));
        offset += count;
      }
      return out;
    });
  }

  /** A reload's drain: every dirty image into `_eepromImages`, none handed out (the carried dirty flags hand them out of the new program). */
  private _drainEepromImages(compiled: CompiledCircuit): void {
    for (const [id, bytes] of Object.entries(this._takeEepromUpdatesRaw(compiled))) this._eepromImages.set(id, bytes);
  }

  private _takeEepromUpdatesRaw(compiled: CompiledCircuit): Record<string, Uint8Array> {
    return coreCall((exports) => {
      const len = exports.bo_engine_take_eeprom_updates(this._handle);
      if (len < 0) {
        throw new CoreLoadError(
          `bo_engine_take_eeprom_updates failed (code ${len}): ${readCoreErrorMessage(exports)}`,
        );
      }
      if (len === 0) return {};

      // `>>> 0`: see load()'s bo_alloc comment.
      const ptr = exports.bo_engine_eeprom_updates_ptr(this._handle) >>> 0;
      const raw = copyF64(exports, ptr, len);

      const out: Record<string, Uint8Array> = {};
      let offset = 0;
      while (offset < raw.length) {
        const deviceIndex = raw[offset++]!;
        const wordCount = raw[offset++]!;
        const device = compiled.devices[deviceIndex];
        const bytes = new Uint8Array(wordCount * 4);
        for (let k = 0; k < wordCount; k++) {
          const word = raw[offset + k]! >>> 0;
          bytes[4 * k] = word & 0xff;
          bytes[4 * k + 1] = (word >>> 8) & 0xff;
          bytes[4 * k + 2] = (word >>> 16) & 0xff;
          bytes[4 * k + 3] = (word >>> 24) & 0xff;
        }
        offset += wordCount;
        // A device index outside this program's own table would be a
        // Rust/TS drift bug, not a fact about the circuit — skipped
        // defensively rather than thrown, the same stance readTrace() takes
        // for a stale slot index (see its own doc comment).
        if (device) out[device.componentId] = bytes;
      }
      return out;
    });
  }

  /**
   * Classic's `SimEngine.getBatteryState` (core/README.md, Readouts, W1f):
   * `undefined` unless `componentId` is a `battery_pack` in the loaded
   * program. The six numbers are Rust's device state, projected to the
   * current time and committed nowhere (Rails point 6), so polling this never
   * changes the run; the profile and the two temperature fields are the
   * compiler's, fixed per load. A fresh object each call, in classic's field
   * order. Not on `EngineReadout`: no host reads it; gate 1 does, through
   * test/core/suites/adapter.ts.
   */
  getBatteryState(componentId: string): BatteryRuntimeReadout | undefined {
    const compiled = this._requireLoaded();
    const info = compiled.batteries.get(componentId);
    if (info === undefined) return undefined;
    const state = this._readDeviceState(compiled, componentId, BATTERY_STATE_LAYOUT);
    return {
      profileId: info.profileId,
      label: info.label,
      soc: state.soc,
      openCircuitVoltageV: state.openCircuitVoltageV,
      internalResistanceOhm: state.internalResistanceOhm,
      remainingCapacityCoulombs: state.remainingCapacityCoulombs,
      dischargedCoulombs: state.dischargedCoulombs,
      rejectedRechargeCoulombs: state.rejectedRechargeCoulombs,
      modelTemperatureC: info.modelTemperatureC,
      temperatureWasClamped: info.temperatureWasClamped,
    };
  }

  /**
   * Classic's `SimEngine.getIcState` for the one kind W1f mirrors
   * (core/README.md, Readouts): a `bench_psu` with `iLimit > 0` reads
   * `{ reg }`, 0 in CV and 2 in CC. The object is fresh each call, where
   * classic hands out its live `icState` entry; mutating either was never
   * supported. A `bench_psu` with `iLimit = 0` has no regime, so `undefined`,
   * as classic creates no entry. W4AVR-47: the clocked ICs of
   * `IC_STATE_LAYOUT` read their registers under classic's keys (a 595's
   * `{ shift, latch }`, ...), without classic's clock histories and delay
   * slots. W3-R: `linear_reg` and `lm317` read `{ reg }`, the regime their
   * kernel holds. Every other kind is `undefined`: the rest of classic's IC
   * `icState` objects are not mirrored (W1f Q11). Not on `EngineReadout`,
   * for the same reason as `getBatteryState`.
   */
  getIcState(componentId: string): Record<string, number> | undefined {
    const compiled = this._requireLoaded();
    // W4AVR-47: a clocked IC's registers, under IC_STATE_LAYOUT's names, as the evaluator committed them by the
    // engine's time. A board's pin write is an edge at its own cycle here, where classic stamps it a step later
    // (R172 (iv)'s one-step lag): the record at core time t is classic's after the step ending at t + h.
    const icLayout = IC_STATE_LAYOUT[compiled.devices.find((device) => device.componentId === componentId)?.kind ?? ""];
    if (icLayout !== undefined) {
      if (this._isHeatedRegulator(compiled, componentId)) {
        return { reg: this._readDeviceState(compiled, componentId, REGULATOR_THERMAL_STATE_LAYOUT).reg };
      }
      return { ...this._readDeviceState(compiled, componentId, icLayout) };
    }
    const iLimit = compiled.benchPsuLimits.get(componentId);
    if (iLimit === undefined) return undefined;
    if (!(iLimit > 0)) {
      // Collected anyway: the empty layout is the contract's for an ideal
      // supply, and a value there would mean the two halves disagree.
      this._readDeviceState(compiled, componentId, EMPTY_STATE_LAYOUT);
      return undefined;
    }
    const { reg } = this._readDeviceState(compiled, componentId, BENCH_PSU_STATE_LAYOUT);
    return { reg };
  }

  /**
   * One device's state through `bo_engine_device_state`, under the names of
   * `layout`: the README's layout for the device's kind, picked by the caller
   * because a `bench_psu`'s depends on its compiled `iLimit`.
   *
   * A length other than the layout's means the two halves were built from
   * different contracts, so it throws `CoreInitError`, as an ABI version
   * mismatch does, rather than hand out values under the wrong names. A
   * negative code cannot come from a loaded program and a kind that has a
   * layout either; it throws `CoreLoadError` with Rust's message, as
   * `takeEepromUpdates` does.
   */
  private _readDeviceState<L extends DeviceStateLayout>(
    compiled: CompiledCircuit,
    componentId: string,
    layout: L,
  ): DeviceState<L> {
    const deviceIndex = compiled.devices.findIndex((device) => device.componentId === componentId);
    const kind = compiled.devices[deviceIndex]?.kind;
    return coreCall((exports) => {
      const len = exports.bo_engine_device_state(this._handle, deviceIndex);
      if (len < 0) {
        throw new CoreLoadError(
          `bo_engine_device_state failed for "${componentId}" (code ${len}): ${readCoreErrorMessage(exports)}`,
        );
      }
      if (len !== layout.length) {
        throw new CoreInitError(
          `brownout/core: bo_engine_device_state returned ${len} value(s) for ${kind} "${componentId}", ` +
            `but this package's TS front end reads that layout as ${layout.length} (core/README.md, ` +
            '"bo_engine_device_state"). The TS and Rust halves ship in one npm package and must be ' +
            "rebuilt together.",
        );
      }
      const state: Record<string, number> = {};
      if (len > 0) {
        // `>>> 0`: see load()'s bo_alloc comment.
        const values = copyF64(exports, exports.bo_engine_device_state_ptr(this._handle) >>> 0, len);
        layout.forEach((name, i) => {
          state[name] = values[i]!;
        });
      }
      return state as unknown as DeviceState<L>;
    });
  }

  /**
   * Re-reads node voltages / device currents / digital slots / channel slots
   * into `_netV`/`_elementI`/`_digitalState`/`_elementChannelI` after a
   * successful load()/advance(), via readout.ts's pure builders. Called only
   * while `_compiled` is set.
   *
   * Slot counts come from `compiled.digitalSlots.length`/
   * `compiled.channelSlots.length` — the exact counts this circuit's program
   * was written with (compile/index.js's `ProgramWriter.finish` call) —
   * rather than an extra `bo_engine_digital_slot_count`/
   * `bo_engine_channel_slot_count` round trip, the same way `nodeCount`/
   * `deviceCount` above already trust the TS-side compiled table instead of
   * calling `bo_engine_node_count`/`bo_engine_device_count`.
   */
  private _publishReadouts(): void {
    const compiled = this._compiled;
    if (!compiled) return;
    const nodeCount = compiled.netIdOfNode.length;
    const deviceCount = compiled.devices.length;
    const digitalSlotCount = compiled.digitalSlots.length;
    const channelSlotCount = compiled.channelSlots.length;

    coreCall((exports) => {
      // `>>> 0` on every pointer: see load()'s bo_alloc comment — same i32
      // sign issue for every pointer this ABI returns.
      const voltagesPtr = exports.bo_engine_node_voltages(this._handle) >>> 0;
      const voltages = copyF64(exports, voltagesPtr, nodeCount);
      this._netV = buildNetV(compiled, voltages);

      if (deviceCount > 0) {
        const currentsPtr = exports.bo_engine_device_currents(this._handle) >>> 0;
        const currents = copyF64(exports, currentsPtr, deviceCount);
        this._elementI = buildElementI(compiled, currents);
      } else {
        this._elementI = {};
      }

      if (digitalSlotCount > 0) {
        const digitalPtr = exports.bo_engine_digital_slots(this._handle) >>> 0;
        const digital = copyF64(exports, digitalPtr, digitalSlotCount);
        this._digitalState = buildDigitalState(compiled, digital);
      } else {
        this._digitalState = {};
      }

      if (channelSlotCount > 0) {
        const channelPtr = exports.bo_engine_channel_slots(this._handle) >>> 0;
        const channel = copyF64(exports, channelPtr, channelSlotCount);
        this._elementChannelI = buildElementChannelI(compiled, channel);
      } else {
        this._elementChannelI = {};
      }
    });
  }

  get simTime(): number {
    this._requireLoaded();
    return this._simTime;
  }

  get nets(): Net[] {
    return this._requireLoaded().nets;
  }

  get lastConverged(): boolean {
    this._requireLoaded();
    return this._lastConverged;
  }

  /** Net id -> volts. LIVE record — see surface.ts's EngineReadout doc comment. */
  getNetV(): Record<string, number> {
    this._requireLoaded();
    return this._netV;
  }

  /** Component id -> amps. LIVE record, same caveat as getNetV(). */
  getElementI(): Record<string, number> {
    this._requireLoaded();
    return this._elementI;
  }

  /**
   * Classic's `SimEngine.getSupplyCurrent`: what a chip draws into its
   * positive supply pin at the last readout, `undefined` for a part whose own
   * draw is not modelled. Asked of the core per call, so a host that shows
   * none pays nothing.
   */
  getSupplyCurrent(componentId: string): number | undefined {
    const compiled = this._requireLoaded();
    const deviceIndex = compiled.devices.findIndex((device) => device.componentId === componentId);
    if (deviceIndex < 0) return undefined;
    // A 555's CTL divider is two resistors of its own beside the chip's record (compile/ne555.ts); the upper one
    // hangs from pin 8, so what it carries is the chip's draw too.
    const ladderIndex = compiled.devices[deviceIndex]!.kind === "ne555"
      ? compiled.devices.findIndex((device) => device.componentId === `ne555_ladder:0:${componentId}`)
      : -1;
    return coreCall((exports) => {
      const drawn = exports.bo_engine_supply_current?.(this._handle, deviceIndex);
      if (drawn === undefined || Number.isNaN(drawn)) return undefined;
      if (ladderIndex < 0) return drawn;
      // `>>> 0`: see load()'s bo_alloc comment.
      const currents = copyF64(exports, exports.bo_engine_device_currents(this._handle) >>> 0, compiled.devices.length);
      return drawn + currents[ladderIndex]!;
    });
  }

  /**
   * W6-A2: classic `SimEngine.dcOperatingPoint` (R172: within W0 of
   * classic). The ladder (direct, gmin, source stepping, pseudo-transient,
   * each acceptance screened for stability) runs Rust-side on scratch
   * engines (`bo_engine_dc_operating_point`); on success this engine is
   * reloaded at the point with its clock kept, its snapshots still valid,
   * and the readouts republished; on failure nothing changes and `netV` is
   * the present frame. A build without the export throws
   * `CoreUnsupportedError`.
   *
   * SILENT1: so does a circuit holding a latch kind of
   * `DC_OP_UNSETTLED_REGIME_KINDS` (`dc-op-unsettled-regime:<kind>`): the
   * core's regime settle never commits such a kernel's law (classic's
   * `commitState` between solves is not ported; only the active-set kinds'
   * seed selection is), so the point keeps the regime held from the load and
   * a fired SCR read its 1 nS leak, a driven switch its roff.
   */
  dcOperatingPoint(options?: { maxOuterRegimeIters?: number }): DcOperatingPointResult {
    const compiled = this._requireLoaded();
    const unsettled = [...new Set(compiled.devices.map((device) => device.kind).filter((kind) => DC_OP_UNSETTLED_REGIME_KINDS.has(kind)))].sort();
    if (unsettled.length > 0) {
      throw new CoreUnsupportedError(unsettled.map((kind) => `${DC_OP_UNSETTLED_REGIME_REASON}:${kind}`));
    }
    const program = compiled.program;
    const raw = coreCall((exports) => {
      if (typeof exports.bo_engine_dc_operating_point !== "function" || typeof exports.bo_engine_dc_op_ptr !== "function") {
        throw new CoreUnsupportedError(["dcOperatingPoint: this core build has no DC operating point"]);
      }
      const ptr = exports.bo_alloc(program.length) >>> 0;
      try {
        new Float64Array(exports.memory.buffer, ptr, program.length).set(program);
        const len = exports.bo_engine_dc_operating_point(this._handle, ptr, program.length, options?.maxOuterRegimeIters ?? Number.NaN);
        if (len < 0) throw new Error(`bo_engine_dc_operating_point failed (code ${String(len)}): ${readCoreErrorMessage(exports)}`);
        return copyF64(exports, exports.bo_engine_dc_op_ptr() >>> 0, len);
      } finally {
        exports.bo_free(ptr, program.length);
      }
    });
    const converged = raw[0] === 1;
    const methods = ["direct", "gmin", "source", "pseudo-transient"] as const;
    if (converged) {
      this._lastConverged = true;
      this._publishReadouts();
    }
    return {
      converged,
      method: methods[raw[1] ?? 3] ?? "pseudo-transient",
      iterations: raw[2] ?? 0,
      regimeIterations: raw[3] ?? 0,
      netV: { ...this._netV },
    };
  }

  /**
   * Rebuilt from the digital slots after every load()/advance()
   * (readout.ts's `buildDigitalState`). W1c's 11 combinational ICs
   * (core/README.md) are the first kind whose compiled program claims a
   * digital slot (compile/ics.ts) — a circuit with none of them still
   * publishes `{}` here, via the same slot-backed machinery, not a
   * hardcoded empty return. The Rust kernel itself does not publish IC
   * slot VALUES until W1c step 2 lands, so every slot currently reads
   * `NaN` (an absent key, per readout.ts's `buildDigitalState`) until then.
   */
  get digitalState(): Record<string, number> {
    this._requireLoaded();
    return this._digitalState;
  }

  /** Component id -> per-channel amps, from the channel slots. LIVE record, same caveat as getNetV(). Matches classic's `getElementChannelI()` shape (spec §10.10). */
  getElementChannelI(): Record<string, number[]> {
    this._requireLoaded();
    return this._elementChannelI;
  }

  /**
   * The facade-time (absolute, like `simTime`/`advance()`) of the earliest
   * pending event, or `+Infinity` when none is scheduled
   * (`bo_engine_next_event_time`, core/README.md's C ABI v2 table). Returned
   * exactly as Rust reports it, with no offset added: Rust's own clock IS the
   * facade's clock now that load() always seeds START_TIME with it (see the
   * class doc comment), so there is nothing left to translate. W1a's kinds
   * are static, so this is always `+Infinity` today — the event kernel's own
   * W1a machinery (drivers, deltas) has nothing to schedule until a later
   * sub-wave's kinds exist.
   */
  nextEventTime(): number {
    this._requireLoaded();
    return coreCall((exports) => exports.bo_engine_next_event_time(this._handle));
  }

  /**
   * The facade-time of the earliest pending DIGITAL DUE TIME only —
   * `bo_engine_next_digital_due_time`, finding 10's narrower counterpart to
   * `nextEventTime()` above. Unlike `nextEventTime()` (which also reports a
   * stepped partition's own internal Step bookkeeping, a closed-form
   * partition's Crossing watch, and a floating-input Bucket boundary), this
   * ignores all three and only ever reports a live driver-commit token —
   * mirroring classic's `nextScheduledEventTime()` (sim-engine.ts), which
   * only ever considers `icState`'s DIGITAL_DUE_PREFIX due times. `+Infinity`
   * when nothing is due. `bo_engine_advance` already processes every
   * intervening Step/Crossing/Bucket event on its own to reach an arbitrary
   * `tEnd`, so a caller (test/core/equivalence/stimuli.ts's
   * `replayStimuliOnCore`) that only wants to clamp a step onto a genuinely
   * due digital transition — never onto the solver's own internal analog
   * bookkeeping — uses this instead of `nextEventTime()`.
   */
  nextDigitalDueTime(): number {
    this._requireLoaded();
    return coreCall((exports) => exports.bo_engine_next_digital_due_time(this._handle));
  }

  /**
   * Classic's `getFailures()` (core/README.md, Readouts, W1g): channel 0 of
   * `bo_engine_records`, projected to the current time, as a fresh object in
   * latch order keyed by classic's `failureKey`, each failure in classic's
   * key order with its message built from classic's template (failures.ts).
   */
  getFailures(): Record<string, SimFailure> {
    const compiled = this._requireLoaded();
    return failuresFromRecords(this._collectRecords(CORE_RECORD_CHANNEL.failures), compiled);
  }

  /**
   * Classic's `getWarnings()`: the facade's static warnings (W1g point 11)
   * and Rust's channel 1 (`rail_ic_power_chatter`, ruling R92), a fresh
   * object in latch order (`_latchRustWarnings`).
   */
  getWarnings(): Record<string, SimWarning> {
    this._latchRustWarnings();
    this._latchBootSkips();
    return this._warnings.all();
  }

  /**
   * Classic's `takeNewWarnings()`: the warnings latched since the previous
   * call, in latch order, then an empty queue. A warning still true is not
   * announced again; one gone before it was drained never is.
   */
  takeNewWarnings(): SimWarning[] {
    this._latchRustWarnings();
    this._latchBootSkips();
    return this._warnings.takeNew();
  }

  /**
   * Classic's `getPtcTripped()` (W1g Q5: on `CoreEngine` only): a fresh set
   * of the tripped `ptc_fuse` ids, channel 2. A trip is never a failure or a
   * warning (Q-O45).
   */
  getPtcTripped(): ReadonlySet<string> {
    const compiled = this._requireLoaded();
    return ptcTrippedFromRecords(this._collectRecords(CORE_RECORD_CHANNEL.ptcTripped), compiled);
  }

  /**
   * Classic's `getThermalState(id)` (W1g Q5: on `CoreEngine` only):
   * `undefined` unless the component has a code 91 record. Otherwise Rust's
   * `[T, P, shutdown]`, projected to now, composed through classic's own
   * `stepThermalDevice` at `dt = 0` (failures.ts `thermalReadout`), so the
   * target, the derating, the warnings and `withinContinuousLimits` are
   * classic's by construction. A fresh object each call.
   */
  getThermalState(componentId: string): ThermalRuntimeReadout | undefined {
    const compiled = this._requireLoaded();
    const thermal = compiled.thermalDevices.get(componentId);
    if (thermal === undefined) return undefined;
    const state = this._thermalRow(compiled, componentId);
    return thermalReadout(
      thermal.profile,
      thermal.catalogUid,
      {
        temperatureC: state.temperatureC,
        dissipatedPowerW: state.dissipatedPowerW,
        thermalShutdown: state.thermalShutdown === 1,
      },
      compiled.ambientC,
    );
  }

  /**
   * Classic's `getPartTemperature(id)` (W1g Q5: on `CoreEngine` only): the
   * package temperature of a part with a code 91 record, else `undefined`.
   * A thermistor's body temperature is W1h's.
   */
  getPartTemperature(componentId: string): number | undefined {
    const compiled = this._requireLoaded();
    // W1h H4c: a thermistor's body temperature, its stepped state (classic's `thermalTemps`).
    if (compiled.devices.some((d) => d.componentId === componentId && d.kind === "thermistor")) {
      return this._readDeviceState(compiled, componentId, CORE_DEVICE_STATE_LAYOUT.thermistor).temperatureC;
    }
    if (!compiled.thermalDevices.has(componentId)) return undefined;
    return this._thermalRow(compiled, componentId).temperatureC;
  }

  /** W3R6: whether `componentId` is a `linear_reg` or `lm317` with a code 91 record (its row leads with `reg`). */
  private _isHeatedRegulator(compiled: CompiledCircuit, componentId: string): boolean {
    const kind = compiled.devices.find((device) => device.componentId === componentId)?.kind;
    return kind !== undefined && REGULATOR_KINDS.has(kind) && compiled.thermalDevices.has(componentId);
  }

  /** A heated device's `[T, P, shutdown]`: a regulator's after its `reg` (README, `bo_engine_device_state`). */
  private _thermalRow(compiled: CompiledCircuit, componentId: string): DeviceState<typeof THERMAL_STATE_LAYOUT> {
    if (this._isHeatedRegulator(compiled, componentId)) {
      const { temperatureC, dissipatedPowerW, thermalShutdown } = this._readDeviceState(compiled, componentId, REGULATOR_THERMAL_STATE_LAYOUT);
      return { temperatureC, dissipatedPowerW, thermalShutdown };
    }
    return this._readDeviceState(compiled, componentId, THERMAL_STATE_LAYOUT);
  }

  /**
   * Classic's `resetFailures()` (W1g point 13; Q5: on `CoreEngine` only),
   * through `bo_engine_reset_failures`: one event at the current time, which
   * clears every latch and stress integrator and resets every PTC, then
   * re-solves at that instant without advancing time.
   *
   * On success the warnings and the announce queue clear and the static
   * warnings are re-derived with `since` = the current time, so one still
   * true is announced again (SE:2407-2448). The re-solve converged, so
   * `lastConverged` is true, as classic's seed solve sets it.
   *
   * On `-4` or `-7` Rust has rolled the whole reset back, so this sets
   * `lastConverged = false` and changes nothing else: the failures, the
   * warnings, the queue and the published readouts stay exactly as they were.
   * Classic instead keeps its maps cleared over a non-converged seed; no
   * circuit is known to fail that re-solve on both engines (W1g Q6; ruling
   * D7 (b)).
   */
  resetFailures(): void {
    const compiled = this._requireLoaded();
    const code = coreCall((exports) => exports.bo_engine_reset_failures(this._handle));
    if (code === 0) {
      this._warnings.clear();
      this._warnings.evaluateStatic(this._circuit!, compiled.nets, this._simTime);
      this._lastConverged = true;
      this._publishReadouts();
      return;
    }
    if (code === -4 || code === -7) {
      this._lastConverged = false;
      return;
    }
    const message = coreCall((exports) => readCoreErrorMessage(exports));
    throw new CoreLoadError(`bo_engine_reset_failures failed (code ${code}): ${message}`);
  }

  /**
   * @internal Harness instrumentation, not public API, as
   * {@link takeLatchedFailures}. W3R7: channel 4 as classic's
   * `saveState().failureStress` map: each rated resistor, potentiometer,
   * trimmer or array channel whose `resistor_overload` integrator is above 0
   * and has not latched, under classic's failure key, in classic's units
   * (the integral of `P / P_max - 1`; it latches at 1). Read at the engine's
   * time; commits nothing. A fresh map per call.
   */
  getFailureStress(): Map<string, number> {
    const compiled = this._requireLoaded();
    return failureStressFromRecords(this._collectRecords(CORE_RECORD_CHANNEL.failureStress), compiled);
  }

  /**
   * @internal Harness instrumentation, not public API (manager ruling): kept
   * out of the 1.0 API surface and of every changeset. Channel 3, the latch
   * log: every failure that latched since the previous call (or the load),
   * once each, in first-latch order, each with that latch's `since`.
   * Collecting empties it. Classic has no counterpart; the equivalence
   * harness reads it at every advance end so it sees every latch over a run
   * rather than a poll of `getFailures()` (Equivalence harness rules, W1g).
   */
  takeLatchedFailures(): SimFailure[] {
    const compiled = this._requireLoaded();
    return failureListFromRecords(this._collectRecords(CORE_RECORD_CHANNEL.latchLog), compiled);
  }

  /**
   * One record channel, collected and decoded. The decode runs outside
   * `coreCall`: a malformed buffer is a contract drift to report, not a trap
   * that should poison the instance.
   */
  private _collectRecords(channel: number): CoreSlowRecord[] {
    const raw = coreCall((exports) => {
      const out = copyRecords(exports, this._handle, channel);
      if (typeof out === "number") {
        throw new CoreLoadError(
          `bo_engine_records failed for channel ${channel} (code ${out}): ${readCoreErrorMessage(exports)}`,
        );
      }
      return out;
    });
    return decodeRecords(raw);
  }

  /**
   * Channel 1 into the ledger, each record through `latch`: a warning Rust
   * still holds keeps its place and its `since` and is announced once, as
   * classic's `_latchWarning` does. Rust clears its latches with
   * `resetFailures` and rolls them back with a failed instant or a restored
   * snapshot, as the ledger does its own. A record of a code with no Rust
   * producer means the TS and Rust halves were built from different
   * contracts (they ship in one npm package and must be rebuilt together).
   */
  private _latchRustWarnings(): void {
    const compiled = this._requireLoaded();
    for (const record of this._collectRecords(CORE_RECORD_CHANNEL.warnings)) {
      let decoded: ReturnType<typeof warningFromRecord>;
      try {
        decoded = warningFromRecord(record, compiled);
      } catch (error) {
        throw new CoreInitError(`brownout/core: bo_engine_records channel 1: ${(error as Error).message} (core/README.md, W1g point 11)`);
      }
      this._warnings.latch(decoded.key, decoded.warning);
    }
  }

  /**
   * RESETAREF4 item 1: `bootloader_not_run`, once per run, for each Uno or Nano whose reset ran no bootloader because
   * none is registered for its kind (`bo_engine_board_call` op 17: the time of the first such reset once the engine
   * has reached it). `latch` keeps the first; nothing is latched for a board that has not reset.
   * The same for `avr_erased_flash_executed` (op 19: the sketch ran into erased flash).
   */
  private _latchBootSkips(): void {
    const compiled = this._requireLoaded();
    for (const [id, device] of this._boardDevices()) {
      const erased = this._boardCall(device, 19);
      if (erased.length > 0) this._warnings.latch(warningKey("avr_erased_flash_executed", id), erasedFlashExecutedWarning(id, erased[0]!));
      const at = this._boardCall(device, 17);
      if (at.length === 0) continue;
      this._warnings.latch(warningKey("bootloader_not_run", id), bootloaderNotRunWarning(id, compiled.devices[device]!.kind, at[0]!));
    }
  }

  /**
   * W4AVR-34: classic's display report for the SSD1306 (devices/oled.ts `setDisplayInfo`, every committed step): each
   * panel as its boards' copies of the controller stood at the engine's time (`bo_engine_board_call` op 12). A panel
   * on two boards' buses shows the copy written most (the board driving it; classic shares one controller between
   * them); a panel on none shows classic's dark, unwritten one. The micro:bit reports nothing yet. A fresh
   * object per call (see digitalState's doc comment).
   */
  getDisplayState(): Record<string, DisplayInfo> {
    const compiled = this._requireLoaded();
    const out: Record<string, DisplayInfo> = {};
    const panels = new Set(compiled.devices.filter((d) => d.kind === "ssd1306").map((d) => d.componentId));
    this._lcdDisplays(compiled, out);
    this._max7219Displays(compiled, out);
    if (panels.size === 0) return out;
    const writes = new Map<string, number>();
    for (const [, board] of this._boardDevices()) {
      const raw = this._boardCall(board, 12);
      for (let k = 0; k + 5 <= raw.length; ) {
        const [device, wrote, on, contrast, height] = raw.subarray(k, k + 5) as unknown as number[];
        const pixels = Uint8Array.from(raw.subarray(k + 5, k + 5 + 16 * height!));
        k += 5 + 16 * height!;
        const id = compiled.devices[device!]?.componentId;
        if (id === undefined || (writes.get(id) ?? -1) >= wrote!) continue;
        writes.set(id, wrote!);
        out[id] = { kind: "ssd1306", width: 128, height: height!, on: on === 1, contrast: contrast!, pixels };
      }
    }
    for (const id of panels) {
      if (out[id]) continue;
      const params = this._circuit?.components.find((c) => c.id === id)?.params ?? {};
      const height = Number(params.height ?? 64) === 32 ? 32 : 64;
      out[id] = { kind: "ssd1306", width: 128, height, on: false, contrast: 0x7f, pixels: new Uint8Array(16 * height) };
    }
    return out;
  }

  /**
   * W4AVR-39: classic max7219Model's display info for each MAX7219 the core runs: the rows, intensity and on its
   * board's copy of the registers gives (`bo_engine_board_call` op 15, 12 values a chip), with the power verdict at the
   * engine's present volts (passed in as (device, v(vcc), v(gnd)) triples); unpowered, classic shows the raw digit
   * registers, dark.
   */
  private _max7219Displays(compiled: CompiledCircuit, out: Record<string, DisplayInfo>): void {
    const mxs: number[] = [];
    compiled.devices.forEach((d, i) => {
      if (d.kind === "max7219") mxs.push(i);
    });
    if (mxs.length === 0) return;
    const v = coreCall((exports) => copyF64(exports, exports.bo_engine_node_voltages(this._handle) >>> 0, compiled.netIdOfNode.length));
    const volts = (id: string, pin: string) => v[compiled.pinNode.get(`${id}\u0000${pin}`) ?? -1] ?? 0;
    const args = Float64Array.from(mxs.flatMap((i) => [i, volts(compiled.devices[i]!.componentId, "vcc"), volts(compiled.devices[i]!.componentId, "gnd")]));
    for (const [, board] of this._boardDevices()) {
      const raw = this._boardCall(board, 15, args);
      for (let k = 0; k + 12 <= raw.length; k += 12) {
        const id = compiled.devices[raw[k]!]?.componentId;
        if (id === undefined) continue;
        out[id] = { kind: "max7219", rows: Array.from(raw.subarray(k + 4, k + 12)), intensity: raw[k + 3]!, on: raw[k + 2] === 1 };
      }
    }
  }

  /**
   * W4AVR-38: classic hd44780Model's display info for each HD44780 the core runs: the lines its board's copy of the
   * controller holds (`bo_engine_board_call` op 14, 35 values an LCD), printable ASCII as itself and any other code
   * a space, dark and blank while the LCD's power window fails at the engine's present volts (passed in as
   * (device, v(vdd), v(vss)) triples).
   */
  private _lcdDisplays(compiled: CompiledCircuit, out: Record<string, DisplayInfo>): void {
    const lcds: number[] = [];
    compiled.devices.forEach((d, i) => {
      if (d.kind === "hd44780") lcds.push(i);
    });
    if (lcds.length === 0) return;
    const v = coreCall((exports) => copyF64(exports, exports.bo_engine_node_voltages(this._handle) >>> 0, compiled.netIdOfNode.length));
    const volts = (id: string, pin: string) => v[compiled.pinNode.get(`${id}\u0000${pin}`) ?? -1] ?? 0;
    const args = Float64Array.from(lcds.flatMap((i) => [i, volts(compiled.devices[i]!.componentId, "vdd"), volts(compiled.devices[i]!.componentId, "vss")]));
    for (const [, board] of this._boardDevices()) {
      const raw = this._boardCall(board, 14, args);
      for (let k = 0; k + 35 <= raw.length; k += 35) {
        const id = compiled.devices[raw[k]!]?.componentId;
        if (id === undefined) continue;
        const powered = raw[k + 1] === 1;
        const line = (from: number) =>
          powered ? String.fromCharCode(...Array.from(raw.subarray(k + 3 + from, k + 19 + from), (c) => (c >= 0x20 && c <= 0x7e ? c : 0x20))) : " ".repeat(16);
        out[id] = { kind: "hd44780", lines: [line(0), line(16)], on: powered && raw[k + 2] === 1, cols: 16, rows: 2 };
      }
    }
  }

  /**
   * W4AVR-40: classic's `getServoState` (sim-engine.ts, the servo's committed `ServoEngineState`): the shaft as the
   * board whose pin drives SIG has it at the engine's time (`bo_engine_board_call` op 13, 11 values a servo). A servo
   * not on the core (declined) or not in the circuit: undefined. A fresh object per call.
   */
  getServoState(componentId: string): ServoEngineState | undefined {
    const compiled = this._requireLoaded();
    if (!compiled.devices.some((d) => d.kind === "servo" && d.componentId === componentId)) return undefined;
    for (const [, board] of this._boardDevices()) {
      const raw = this._boardCall(board, 13);
      for (let k = 0; k + 11 <= raw.length; k += 11) {
        const v = raw.subarray(k, k + 11) as unknown as number[];
        if (compiled.devices[v[0]!]?.componentId !== componentId) continue;
        return {
          lastSig: v[1] === 1 ? 1 : 0,
          riseT: v[2]!,
          pulseMs: v[3]!,
          targetAngle: v[4]!,
          angle: v[5]!,
          velocity: v[6]!,
          moving: v[7] === 1,
          powered: v[8] === 1,
          supplyVoltage: v[9]!,
          loadResistance: v[10]!,
        };
      }
    }
    return undefined;
  }

  getNetIdForPin(componentId: string, pinId: string): string | undefined {
    const compiled = this._requireLoaded();
    const node = compiled.pinNode.get(`${componentId}\u0000${pinId}`);
    if (node === undefined) return undefined;
    return compiled.netIdOfNode[node] ?? undefined;
  }

  stats(): CoreEngineStats {
    this._requireLoaded();
    return coreCall((exports) => ({
      partitions: exports.bo_engine_stat(this._handle, 0),
      staticSolves: exports.bo_engine_stat(this._handle, 1),
      largestPartition: exports.bo_engine_stat(this._handle, 2),
      fixedNodes: exports.bo_engine_stat(this._handle, 3),
    }));
  }

  /**
   * `bo_engine_stat` for indices `0 .. count - 1`, copied in one call: the raw
   * counters `stats()` names four of (core/README.md, "Stat indices"). An
   * index the Rust side does not know reads `NaN`, as the ABI says. Read-only;
   * `src/core/diagnostics.ts` turns two reads into a batch's diagnostics.
   */
  statCounters(count: number): number[] {
    this._requireLoaded();
    return coreCall((exports) => {
      const out: number[] = [];
      for (let i = 0; i < count; i++) out.push(exports.bo_engine_stat(this._handle, i));
      return out;
    });
  }

  /**
   * Turns the digital trace (`bo_engine_trace_enable`, core/README.md's ABI
   * v2 "W1a") on or off. Harness instrumentation only (the doc comment on the
   * ABI row itself: "W2's host traces are separate") — a normal host adapter
   * never calls this. `code !== 0` should not happen given `_requireLoaded()`
   * already guarantees a live handle, but the ABI remains the authority, same
   * as every other method here.
   */
  enableTrace(enabled: boolean): void {
    this._requireLoaded();
    const code = coreCall((exports) => exports.bo_engine_trace_enable(this._handle, enabled ? 1 : 0));
    if (code !== 0) {
      const message = coreCall((exports) => readCoreErrorMessage(exports));
      throw new CoreLoadError(`bo_engine_trace_enable failed (code ${code}): ${message}`);
    }
  }

  /**
   * Decodes the raw `(t, slot, value)` f64 triples `bo_engine_trace_ptr`/
   * `_len` publish into `{t, key, value}` events, using THIS program's own
   * `digitalSlots` table (slot index -> `digitalState` key, readout.ts's own
   * convention) — "Keys are built in TS; Rust publishes numbers"
   * (core/README.md, "Readouts"). Copies eagerly (like every other readout
   * here): the trace buffer is only valid until the next ABI call on this
   * handle. A slot index outside this program's own table is skipped rather
   * than throwing — defensive only; a well-formed trace from THIS program's
   * own handle should never produce one.
   */
  readTrace(): { readonly t: number; readonly key: string; readonly value: number }[] {
    const compiled = this._requireLoaded();
    return coreCall((exports) => {
      const len = exports.bo_engine_trace_len(this._handle);
      if (len === 0) return [];
      const ptr = exports.bo_engine_trace_ptr(this._handle) >>> 0;
      const raw = copyF64(exports, ptr, len);
      const events: { t: number; key: string; value: number }[] = [];
      for (let i = 0; i + 2 < raw.length; i += 3) {
        const slot = raw[i + 1]!;
        const key = compiled.digitalSlots[slot];
        if (key === undefined) continue;
        events.push({ t: raw[i]!, key, value: raw[i + 2]! });
      }
      return events;
    });
  }

  /** Resets the trace buffer (`bo_engine_trace_clear`) — does not touch whether tracing is enabled. */
  clearTrace(): void {
    this._requireLoaded();
    coreCall((exports) => exports.bo_engine_trace_clear(this._handle));
  }

  /**
   * W2b (core/README.md, "Acquisition"): samples the nets `netIds` at
   * `origin + k * interval` seconds (`k` whole) from the engine's time on,
   * each sample the model's value there, read without moving a step. At most
   * `limit` samples are held between takes (`0`: 2^20); past that the newest
   * are dropped and counted. Re-arming drops what was not taken; `interval`
   * 0 disarms. A `load()` disarms. Throws `RangeError` for an unknown or
   * repeated net or a bad grid, `CoreLoadError` on a core built before W2b.
   */
  acquire(netIds: readonly string[], origin: number, interval: number, limit = 0): void {
    const compiled = this._requireLoaded();
    if (!Number.isFinite(origin) || !Number.isFinite(interval) || interval < 0) {
      throw new RangeError(`CoreEngine.acquire: origin ${origin} and interval ${interval} must be finite, the interval not negative.`);
    }
    if (!Number.isInteger(limit) || limit < 0 || limit > 0xffffffff) {
      throw new RangeError(`CoreEngine.acquire: limit must be a whole number of samples, got ${limit}.`);
    }
    const nodes = indicesOf(netIds, (id) => compiled.nodeOfNet.get(id), "acquire", "net");
    coreCall((exports) => {
      if (typeof exports.bo_engine_acquire !== "function") {
        throw new CoreLoadError("CoreEngine.acquire: this brownout core module has no acquisition exports (built before W2b).");
      }
      const code = withF64Buffer(exports, nodes, (ptr) => exports.bo_engine_acquire!(this._handle, ptr, nodes.length, origin, interval, limit));
      if (code !== 0) {
        throw new CoreLoadError(`bo_engine_acquire failed (code ${code}): ${readCoreErrorMessage(exports)}`);
      }
    });
    this._acquired = interval > 0 ? [...netIds] : null;
  }

  /**
   * W2b: every sample final since the last take, in time order, and the
   * queue emptied; `null` while disarmed. `maxSpan` is the widest step a
   * stepped net's samples were interpolated across, `fallbacks` per net the
   * samples read linear where R104's solve failed or was not there to run
   * (inside the step in flight when the observer armed): approximate, past
   * W0.
   */
  takeSamples(): CoreSamples | null {
    this._requireLoaded();
    const nets = this._acquired;
    if (!nets) return null;
    const raw = coreCall((exports) => {
      const len = exports.bo_engine_acquire_take!(this._handle);
      if (len < 0) throw new CoreLoadError(`bo_engine_acquire_take failed (code ${len}): ${readCoreErrorMessage(exports)}`);
      return copyF64(exports, exports.bo_engine_acquire_ptr!(this._handle) >>> 0, len);
    });
    const count = raw[0]!;
    const head = 4 + nets.length;
    const values: Record<string, Float64Array> = {};
    const fallbacks: Record<string, number> = {};
    nets.forEach((id, j) => {
      fallbacks[id] = raw[4 + j]!;
      values[id] = raw.slice(head + count * (1 + j), head + count * (2 + j));
    });
    return { t: raw.slice(head, head + count), values, maxSpan: raw[1]!, overflowed: raw[2] !== 0, dropped: raw[3]!, fallbacks };
  }

  /**
   * W2b piece 4 (core/README.md, "Charge"): integrates each component's
   * published current, and each of its channels' (an LED family part's),
   * from the engine's time on; a light mean is a charge over its span.
   * Re-arming drops what was not taken; an empty list disarms. A `load()`
   * disarms. Throws `RangeError` for an unknown or repeated component,
   * `CoreLoadError` on a core built before W2b piece 4.
   */
  armCharge(componentIds: readonly string[]): void {
    const compiled = this._requireLoaded();
    const deviceOf = new Map<string, number>();
    compiled.devices.forEach((device, i) => deviceOf.set(device.componentId, i));
    const devices = indicesOf(componentIds, (id) => deviceOf.get(id), "armCharge", "component");
    coreCall((exports) => {
      if (typeof exports.bo_engine_charge_arm !== "function") {
        throw new CoreLoadError("CoreEngine.armCharge: this brownout core module has no charge exports (built before W2b piece 4).");
      }
      const code = withF64Buffer(exports, devices, (ptr) => exports.bo_engine_charge_arm!(this._handle, ptr, devices.length));
      if (code !== 0) {
        throw new CoreLoadError(`bo_engine_charge_arm failed (code ${code}): ${readCoreErrorMessage(exports)}`);
      }
    });
    const channelCount = new Map<string, number>();
    for (const [id] of compiled.channelSlots) channelCount.set(id, (channelCount.get(id) ?? 0) + 1);
    this._charged = devices.length > 0 ? { ids: [...componentIds], channels: componentIds.map((id) => channelCount.get(id) ?? 0) } : null;
  }

  /**
   * W2b piece 4: each armed component's charge (coulombs) and its channels'
   * from its previous `finalUpTo` (or the arming) to its `finalUpTo` now,
   * exactly, and nothing past it; `null` while disarmed. `finalUpTo` is `t1`
   * after `advance()`. After a yield of `advanceFor` a part a stepped
   * partition publishes reaches that partition's last step, and a part
   * waiting on a rail's next solve, or a source until every term it sums
   * reaches `t1`, is withheld (charge 0, `finalUpTo` unchanged) and comes
   * whole with a later take. A mean is the charge over the span between the
   * two `finalUpTo`s, none from a zero span.
   */
  takeCharge(): CoreCharge | null {
    this._requireLoaded();
    const armed = this._charged;
    if (!armed) return null;
    const raw = coreCall((exports) => {
      const len = exports.bo_engine_take_charge!(this._handle);
      if (len < 0) throw new CoreLoadError(`bo_engine_take_charge failed (code ${len}): ${readCoreErrorMessage(exports)}`);
      return copyF64(exports, exports.bo_engine_charge_ptr!(this._handle) >>> 0, len);
    });
    const charge: Record<string, number> = {};
    const channelCharge: Record<string, number[]> = {};
    const finalUpTo: Record<string, number> = {};
    const kclApproximate: Record<string, boolean> = {};
    let slot = 2;
    const devices = armed.ids.length;
    const slots = raw.length - 2 - 2 * devices;
    armed.ids.forEach((id, k) => {
      const n = armed.channels[k]!;
      charge[id] = raw[slot]!;
      if (n > 0) channelCharge[id] = Array.from(raw.subarray(slot + 1, slot + 1 + n));
      slot += 1 + n;
      finalUpTo[id] = raw[2 + slots + k]!;
      kclApproximate[id] = raw[2 + slots + devices + k] === 1;
    });
    return { t0: raw[0]!, t1: raw[1]!, charge, channelCharge, finalUpTo, kclApproximate };
  }

  /**
   * A whole-engine snapshot (W2a; core/README.md, "Snapshots"): the Rust
   * engine's state, copied into its handle's table, plus this facade's own
   * clock, convergence flag and warnings ledger with its announce queue.
   * {@link restoreState} puts it back any number of times; a later `load()`
   * retires it. The stats are not part of it (telemetry, monotonic).
   *
   * The core sets no cap on snapshots, and WASM memory never shrinks, so
   * free one with {@link CoreSnapshot.dispose} when done; one that is
   * collected without a `dispose()` is freed by a `FinalizationRegistry`.
   * {@link snapshotBytes} reports what the table holds.
   */
  saveState(): CoreSnapshot {
    this._requireLoaded();
    const id = coreCall((exports) => {
      if (typeof exports.bo_engine_snapshot !== "function") {
        throw new CoreLoadError("CoreEngine.saveState: this brownout core module has no snapshot exports (built before W2a).");
      }
      const out = exports.bo_engine_snapshot(this._handle);
      if (out === 0) {
        throw new CoreLoadError(`bo_engine_snapshot failed: ${readCoreErrorMessage(exports)}`);
      }
      return out >>> 0;
    });
    const snapshot = new CoreSnapshot();
    snapshotState.set(snapshot, {
      engine: this,
      handle: this._handle,
      generation: this._generation,
      loadSerial: this._loadSerial,
      id,
      simTime: this._simTime,
      lastConverged: this._lastConverged,
      warnings: this._warnings.copy(),
      acquired: this._acquired,
      charged: this._charged,
      disposed: false,
    });
    coreSnapshotFinalizer.register(snapshot, { handle: this._handle, generation: this._generation, id }, snapshot);
    return snapshot;
  }

  /**
   * Puts `snapshot` back: every readout, the clock, the convergence flag and
   * the warnings are the snapshot's again, and the run from here is bit for
   * bit the one that followed {@link saveState}. Throws for a snapshot of
   * another engine (a twin's included: that takes {@link restoreTwinState}),
   * a disposed one, or one taken before the last `load()`.
   */
  restoreState(snapshot: CoreSnapshot): void {
    this._requireLoaded();
    const state = snapshotState.get(snapshot);
    if (!state || state.engine !== this) {
      throw new Error("CoreEngine.restoreState: this snapshot was taken on another engine.");
    }
    if (state.disposed) {
      throw new Error("CoreEngine.restoreState: this snapshot has been disposed.");
    }
    if (state.loadSerial !== this._loadSerial) {
      throw new Error("CoreEngine.restoreState: this snapshot was taken before the last load(), which retired it.");
    }
    coreCall((exports) => {
      const code = exports.bo_engine_restore!(this._handle, state.id);
      if (code !== 0) {
        throw new CoreLoadError(`bo_engine_restore failed (code ${code}): ${readCoreErrorMessage(exports)}`);
      }
    });
    this._simTime = state.simTime;
    this._lastConverged = state.lastConverged;
    // The failure's message is not engine state: a restore is a fresh start.
    this._lastAdvanceFailure = null;
    this._warnings = state.warnings.copy();
    // The observer and the charge are engine state: the core's came back
    // with the snapshot, so their arming does too.
    this._acquired = state.acquired;
    this._charged = state.charged;
    this._publishReadouts();
  }

  /**
   * Classic's `restoreState`, whose snapshot is plain data any engine
   * loaded from the same circuit takes (the classic suites' "fresh engine
   * restored to the same state", W6A2c): {@link restoreState} for this
   * engine's own snapshot, else a twin's, taken on another live engine of
   * this core instance whose loaded program is this one's, value for value.
   * The core copies that snapshot across handles (`bo_engine_restore_from`);
   * everything else is as {@link restoreState}. Any other engine's snapshot
   * throws as {@link restoreState} does. Opt-in, so {@link restoreState}
   * keeps refusing every other engine's snapshot (W2a, W6A2d).
   */
  restoreTwinState(snapshot: CoreSnapshot): void {
    this._requireLoaded();
    const state = snapshotState.get(snapshot);
    if (!state || state.engine === this) {
      this.restoreState(snapshot);
      return;
    }
    const other = state.engine;
    const mine = this._compiled?.program;
    const theirs = other._compiled?.program;
    const same =
      mine !== undefined &&
      theirs !== undefined &&
      mine.length === theirs.length &&
      mine.every((v, i) => Object.is(v, theirs[i])) &&
      !state.disposed &&
      state.loadSerial === other._loadSerial &&
      state.generation === this._generation &&
      other.isCurrent();
    if (!same) {
      throw new Error("CoreEngine.restoreState: this snapshot was taken on another engine.");
    }
    coreCall((exports) => {
      if (typeof exports.bo_engine_restore_from !== "function") {
        throw new Error("CoreEngine.restoreState: this snapshot was taken on another engine (this core build restores no twin's).");
      }
      const code = exports.bo_engine_restore_from(this._handle, other._handle, state.id);
      if (code !== 0) {
        throw new CoreLoadError(`bo_engine_restore_from failed (code ${code}): ${readCoreErrorMessage(exports)}`);
      }
    });
    this._simTime = state.simTime;
    this._lastConverged = state.lastConverged;
    this._lastAdvanceFailure = null;
    this._warnings = state.warnings.copy();
    this._acquired = state.acquired;
    this._charged = state.charged;
    this._publishReadouts();
  }

  /** The bytes this engine's snapshots hold in the core (`bo_engine_snapshot_bytes`): each copy, plus each shared memory image once. */
  snapshotBytes(): number {
    this._checkGeneration();
    return coreCall((exports) => (typeof exports.bo_engine_snapshot_bytes === "function" ? exports.bo_engine_snapshot_bytes(this._handle) : 0));
  }

  /** Idempotent. Frees the wasm-side handle — but only if it still belongs to the live instance (see the class doc comment on generations). */
  dispose(): void {
    if (this._disposed) return;
    this._disposed = true;
    coreEngineFinalizer.unregister(this);
    try {
      if (coreGeneration() === this._generation) {
        coreCall((exports) => exports.bo_engine_destroy(this._handle));
      }
    } catch {
      // Best-effort: a poisoned instance can't run bo_engine_destroy either,
      // and there is nothing to free in an instance that's already been
      // replaced by a later initCore() call. dispose() must never throw.
    }
  }
}

interface FinalizationToken {
  handle: number;
  generation: number;
}

/**
 * GC safety net for a `CoreEngine` the host forgot to `dispose()`. Frees the
 * wasm-side handle once JS reclaims the facade object — but ONLY if the
 * generation it belonged to is still the live one; after a re-init the old
 * instance is gone entirely, and the handle NUMBER could otherwise
 * coincidentally name a real, unrelated engine in the new instance.
 */
const coreEngineFinalizer = new FinalizationRegistry<FinalizationToken>((token) => {
  try {
    if (coreGeneration() !== token.generation) return;
    coreCall((exports) => exports.bo_engine_destroy(token.handle));
  } catch {
    // Never throw from a finalizer callback.
  }
});

/**
 * An opaque whole-engine snapshot from {@link CoreEngine.saveState} (W2a).
 * Hand it back to the same engine's {@link CoreEngine.restoreState}, and
 * `dispose()` it when done: the core holds its copy until then.
 */
export class CoreSnapshot {
  /** Whether {@link dispose} has run. */
  get disposed(): boolean {
    return snapshotState.get(this)?.disposed ?? true;
  }

  /**
   * Frees the core's copy. A second call does nothing, and so does one after
   * the engine was disposed or reloaded (which already freed it). Never
   * throws.
   */
  dispose(): void {
    const state = snapshotState.get(this);
    if (!state || state.disposed) return;
    state.disposed = true;
    coreSnapshotFinalizer.unregister(this);
    dropSnapshot(state);
  }
}

interface SnapshotState {
  readonly engine: CoreEngine;
  readonly handle: number;
  readonly generation: number;
  readonly loadSerial: number;
  readonly id: number;
  readonly simTime: number;
  readonly lastConverged: boolean;
  readonly warnings: WarningLedger;
  readonly acquired: readonly string[] | null;
  readonly charged: { readonly ids: readonly string[]; readonly channels: readonly number[] } | null;
  disposed: boolean;
}

/** Each snapshot's state, kept off the object so a snapshot is opaque to its holder. */
const snapshotState = new WeakMap<CoreSnapshot, SnapshotState>();

interface SnapshotToken {
  handle: number;
  generation: number;
  id: number;
}

/**
 * Drops the core's copy, best effort: after a re-init the old instance (and
 * its table) is gone, and after a load or the engine's dispose the id is
 * already gone, which the core reports as `-8` or `-5` and this ignores.
 */
function dropSnapshot(token: SnapshotToken): void {
  try {
    if (coreGeneration() !== token.generation) return;
    coreCall((exports) => exports.bo_engine_snapshot_drop?.(token.handle, token.id));
  } catch {
    // Never throw from dispose() or a finalizer callback.
  }
}

/** Frees a snapshot collected without a `dispose()`: the core sets no cap, and WASM memory never shrinks. */
const coreSnapshotFinalizer = new FinalizationRegistry<SnapshotToken>(dropSnapshot);

/**
 * What a reload's carry reads of the circuit it replaces (`src/core/carry.ts`:
 * each component's id, kind, catalog part, params and pins), copied at the
 * load so a host's in-place edit before the reload does not show through.
 * Not `structuredClone`: the circuit's wires and the strings in its params
 * (a ROM image runs to 44 KB of base64) need no copy, and a whole clone cost
 * 1 ms of an 11 ms SAP-1 load, cold loads included.
 */
function carrySnapshot(circuit: SimCircuit): SimCircuit {
  return {
    ...circuit,
    components: circuit.components.map((c) => ({ ...c, params: { ...c.params }, pins: c.pins.map((p) => ({ ...p })) })),
    wires: [],
  };
}

/** W2b: one {@link CoreEngine.takeSamples}. */
export interface CoreSamples {
  /** The sample times, ascending. */
  readonly t: Float64Array;
  /** Net id -> its value at each of `t`. */
  readonly values: Readonly<Record<string, Float64Array>>;
  /** The widest step a stepped net's samples were interpolated across since the last take (0 when none). */
  readonly maxSpan: number;
  /** Whether the queue filled, and how many samples were dropped (the newest; the oldest are kept). */
  readonly overflowed: boolean;
  readonly dropped: number;
  /** Net id -> its samples read linear where R104's solve failed, or inside the step in flight when the observer armed: approximate. */
  readonly fallbacks: Readonly<Record<string, number>>;
}

/** W2b piece 4: one {@link CoreEngine.takeCharge}. */
export interface CoreCharge {
  readonly t0: number;
  readonly t1: number;
  /** Component id -> coulombs of its published current over the span. */
  readonly charge: Readonly<Record<string, number>>;
  /** Component id -> each channel's charge, in channel order (LED family parts). */
  readonly channelCharge: Readonly<Record<string, number[]>>;
  /** Component id -> the time its charge reaches: it covers the span from the previous take's value to this one (`t1` unless a yield left a step pending or withheld the part). */
  readonly finalUpTo: Readonly<Record<string, number>>;
  /** Component id -> whether its KCL closed only approximately in the span: a source on a CC rail that several stepped hub partitions step (core/README.md, "Charge"; stat 28). */
  readonly kclApproximate: Readonly<Record<string, boolean>>;
}

/** The index of each id, refusing an unknown or repeated one. */
function indicesOf(ids: readonly string[], index: (id: string) => number | undefined, method: string, what: string): number[] {
  const seen = new Set<string>();
  return ids.map((id) => {
    const i = index(id);
    if (i === undefined) throw new RangeError(`CoreEngine.${method}: no ${what} "${id}" in the loaded circuit.`);
    if (seen.has(id)) throw new RangeError(`CoreEngine.${method}: ${what} "${id}" is listed twice.`);
    seen.add(id);
    return i;
  });
}

/** Runs `call` with `values` copied into a core buffer (0 for none), freed after. */
function withF64Buffer(exports: CoreExports, values: readonly number[], call: (ptr: number) => number): number {
  if (values.length === 0) return call(0);
  const ptr = exports.bo_alloc(values.length) >>> 0;
  try {
    new Float64Array(exports.memory.buffer, ptr, values.length).set(values);
    return call(ptr);
  } finally {
    exports.bo_free(ptr, values.length);
  }
}
