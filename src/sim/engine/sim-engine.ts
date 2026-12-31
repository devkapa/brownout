/**
 * SimEngine — continuous Modified Nodal Analysis simulator.
 *
 * Accepts a circuit, builds a net list, and advances state one dt at a time.
 * State (capacitor voltages, inductor currents) persists across steps so
 * the simulation behaves like physical hardware: connect a cap and watch
 * it charge; disconnect power and the charge stays.
 *
 * Topology changes (load()) try to preserve element state by:
 *   1. Component-ID match (primary): same component ID → same state.
 *   2. Net-pair fingerprint match (fallback): if a component's two pins
 *      connect to the same pair of nets as an old component of the same
 *      kind (identified by the full sorted pin-set of those nets), carry
 *      the old state. Handles re-wires that preserve connectivity but
 *      generate new component IDs.
 *   3. Zero-state initialization: truly new capacitors and inductors start
 *      unenergized. Oscillator start-up must come from the oscillator model's
 *      powered state transition, never hidden energy in unrelated passives.
 *
 * R2 — non-linear elements (diode, LED): each step runs Newton-Raphson
 * to convergence. Linear stamps (R, V, C, L, switch) are re-applied
 * each iteration (cheap) alongside the non-linear companion stamps
 * linearised about the last-iter voltage guess.
 *
 * R3 — adaptive step size and state snapshots: saveState()/restoreState()
 * let the worker roll back a rejected step; coldLoad() resets all element
 * state for a hard restart.
 */

import { boardGroundPinId, buildNets, sourceReturnPinId, type Net } from "./graph.js";
import { createLinearSystem, type LinearSystem } from "./linear-system.js";
import { divideFailedStep } from "../fixed-step.js";
import { isAtHostFloor } from "../step-floor.js";
import { findRegenerativeLoops, TRANSISTOR_KINDS } from "./regenerative-loops.js";
import {
  parallelLossCurrent,
  shockleyDiodeCurrent,
  shockleyIsFromVf,
  stampConductance,
  stampCurrentSource,
  stampDiodeShockley,
  stampResistor,
  stampVSource,
  stampVSourceSeriesR,
} from "./elements.js";
import { ledChannelResistance, ledSeriesResistance, seg7SeriesResistance } from "./led-resistance.js";
import { advancePtcTrip, ptcResistance } from "./ptc.js";
import { freeRunningLevel, relaxGateLoops, shortestGateLoops, type GateLoopResult } from "./gate-loops.js";
import { solveNonlinear, type NewtonResult } from "./newton.js";
import { classifyOpenPins } from "./open-pins.js";
import { clockVoltage, evalCD4511, evalCombinationalIC, evalSeg7, IC_OPEN_HIGH_PINS, icPinMap, openInputReadsHigh, pulseVoltage } from "./digital.js";
import { ARDUINO_IO_PINS, AVR_START_UP_CYCLES, AVR_START_UP_S, AVR_VBOT_MINUS, AVR_VBOT_PLUS, type PinEvent } from "./arduino.js";
import {
  type McuBusEvent, type McuDebugSnapshot, type McuResetCause, type MicrocontrollerCore, type PinDriveState, mcuFactory,
} from "./mcu.js";
import { type EdgeWindow, NOTHING_FOLLOWED, type PinIsland, type PinReadings, PinSync, type StepRecord } from "./pin-sync.js";
import { type I2cDevice, Ssd1306 } from "./i2c-devices.js";
import { Bmp280 } from "./bmp280.js";
import { DhtSensor, type PinTarget } from "./dht.js";

/** Each board kind's TWI pins, for routing I2C targets onto its bus. */
const I2C_PINS: Readonly<Record<string, { sda: string; scl: string }>> = {
  arduino_uno: { sda: "a4", scl: "a5" },
  arduino_nano: { sda: "a4", scl: "a5" },
};
import { isArduinoBoardKind, isMcuBoardKind, isUsb3v3BoardKind } from "../../circuit/arduino.js";
import { UpduinoMcu } from "./fpga-mcu.js";
import { ICE40_WEAK_PULLUP_OHMS } from "./fpga.js";
import { resolveCatalogPart } from "../../circuit/catalog-resolver.js";
import { getPartLibraryVersion } from "../../parts/part-library.js";
import {
  batteryOperatingPoint,
  createBatteryState,
  resolveBatteryProfile,
  type BatteryDynamicState,
  type BatteryPhysicsProfile,
} from "../battery-physics.js";
import {
  createThermalState,
  resolveThermalProfile,
  stepThermalDevice,
  type ThermalDeviceProfile,
  type ThermalDeviceState,
} from "../thermal-physics.js";
import type { DisplayInfo, Hcsr04EchoEvent } from "../messages.js";
import type { ComponentKind, ElectricalSpecs, PartDefinition } from "../../circuit/types.js";
import { RAM_CONTENTS_SHAPE, isRamKind, ramPreloadWords, type RamKind } from "../../circuit/types.js";
import {
  getDeviceModel,
  type AcDeviceContext,
  type DeviceContext,
  type DeviceModel,
  type McuInputEdges,
  type McuReplayKey,
  type McuReplaySink,
  type McuReplayWalk,
  type McuStepShadow,
  type McuStepShadowSpec,
} from "./device-registry.js";
// Deterministic device-model registration (Wave A4). This call is the single
// point where registered kinds enter the engine: devices/index registers
// every model in a fixed explicit order before this module's body evaluates,
// so dispatch never depends on incidental import ordering. It is an explicit
// top-level call rather than a bare side-effect import because the package
// declares sideEffects:false, which licenses bundlers to prune import-only
// edges — pruning here would silently unregister every builtin device.
import { registerBuiltinDeviceModels } from "./devices/index.js";
import {
  benchPsuCrossingFraction,
  benchPsuSinkRegimeWanted,
  setBenchPsuSinkRegime,
} from "./devices/sources.js";
registerBuiltinDeviceModels();

export type { Net };

function nowMs(): number {
  return typeof performance !== "undefined" ? performance.now() : Date.now();
}

// Minimum conductance stamped onto every node to prevent singular matrices
// when a node has no explicit DC path to ground (same trick as SPICE rshunt).
// Exported for the small-signal AC driver (Wave A5), which seeds its complex
// system with the identical node shunt so both systems are regular under the
// same topologies.
export const NODE_RSHUNT_G = 1e-12;

// Reference conductance from one node of each electrically isolated section
// (a second battery's loop, an optocoupler's LED side, a transformer's
// secondary) to ground. Such a section has no path to ground by
// construction, so the anchor carries only the section's RSHUNT currents
// (~1e-11 A) and moves nothing physical: it is the section's own voltage
// reference, the coordinate choice buildNets makes for the main section.
// Without it the section's potential rests on RSHUNT alone, which leaves the
// matrix singular to rounding (condition ~1e15 once a closed switch stamps
// 1000 S): LU noise then moves the whole section by tenths of a volt between
// Newton iterates, and the iteration never converges. Exported for the AC
// driver, which seeds the same anchors beside the same shunt.
export const ISOLATED_SECTION_ANCHOR_G = 1;

// Typical internal GPIO pulls. ATmega328P is specified at 20–50 kΩ; RP2040
// at 50–80 kΩ. Mid-band values give realistic button-divider behaviour while
// preserving the intentionally weak nature of the pulls.
const AVR_PULLUP_R = 35_000;
const RP2040_PULL_R = 65_000;
// The iCE40 RGB driver holds its set current while its pad is at least this far above ground (Lattice TN1288: the
// +-10% accuracy holds "when the voltage at the device pin is at least 0.5 V"); below it the sink runs out of
// headroom and passes current in proportion to the pad voltage.
const ICE40_RGB_HEADROOM_V = 0.5;

// Shockley defaults. `n` is the emission coefficient: 1 for ideal Si
// junctions, ~2 for LEDs (non-radiative recombination dominates at low
// current). Junction temperature is resolved from the circuit environment.
const K_B_OVER_Q = 8.617_333_262_145e-5; // Boltzmann/electron charge, V/K
const NOMINAL_TEMP_C = 25;
const DEFAULT_VF_TEMPCO = -0.002; // V/°C, representative silicon/LED value
// Exported for migrated device modules (devices/*.ts); also still consumed
// by the engine's own clamp-diode, seg7, and telemetry paths.
export const N_DIODE = 1.0;
export const N_LED = 2.0;
export const IRATED_LED = 0.02; // 20 mA rated forward current — used to derive Is from Vf

// Exported for migrated device modules (devices/*.ts); values are part of
// the damage-model contract the bitwise oracle suite pins.
export const RESISTOR_DAMAGE_THRESHOLD = 1;
export const FUSE_I2T_THRESHOLD = 0.3;
export const LED_DAMAGE_THRESHOLD = 24;

// Consecutive committed steps an output must stay outside its guaranteed logic
// band before a sag warning is published. A finite-strength output commanded
// LOW sits at the HIGH rail for exactly the one step where the flip-flop
// commits LOW while the deferred output stamp is still driving HIGH (e.g. a 555
// one-shot's trailing edge). That single-step switching transient is normal and
// must not raise a warning; a genuine sustained sag persists past it. Two steps
// filters the artifact while surfacing real sags within an imperceptible delay.
// On a provable RC pole the first step must also pass OUTPUT_SAG_WINDOW below.
const OUTPUT_SAG_DEBOUNCE_STEPS = 2;

// How long a sag must last in one commanded direction before it latches. The
// second observation of an edge is the first solve under the new stamp, where
// backward Euler lags a fast RC edge: a 74LS04 into 30 pF re-enters its LOW
// band 8.6 ns after the edge, yet a 10 ns step still leaves the pin at 1.6 V
// against vil 0.8. Where the pin's net is provably one RC pole (_outputSagPole),
// a sag counts only if an upper bound of its exact length reaches the window.
// Anywhere else the step count stands: a series resistor, a DC load or a second
// pole can make an edge outlast what one solve implies.
const OUTPUT_SAG_WINDOW = 1e-8;

/** A missing, invalid, or negative series loss keeps the historical ideal model. */
export function seriesLossResistance(value: unknown): number {
  const parsed = Number(value);
  return Number.isFinite(parsed) && parsed > 0 ? parsed : 0;
}

/** A missing, invalid, or non-positive parallel loss disables that branch. */
export function parallelLossResistance(value: unknown): number {
  const parsed = Number(value);
  return Number.isFinite(parsed) && parsed > 0
    ? parsed
    : Number.POSITIVE_INFINITY;
}

// SPICE pnjlim critical voltage: V_crit = VtN · ln(VtN / (Is·√2)). The
// guard on Is avoids log(±∞) for pathologically small saturation currents.
// Exported for the SEMICONDUCTORS device cohort's uncached-BJT fallback;
// the per-load cache build below remains the primary consumer.
export function vCritFor(Is: number, VtN: number): number {
  return VtN * Math.log(VtN / (Math.max(1e-30, Is) * Math.SQRT2));
}

/** Physical junction thermal voltage kT/q. */
export function thermalVoltage(tempC: number): number {
  const kelvin = Math.max(1, Number(tempC) + 273.15);
  return K_B_OVER_Q * kelvin;
}

/** Empirical rated-current forward drop around the 25 °C catalog value. */
export function junctionForwardVoltage(
  vfAt25C: number,
  tempC: number,
  tempco = DEFAULT_VF_TEMPCO,
): number {
  return Math.max(0.05, vfAt25C + tempco * (tempC - NOMINAL_TEMP_C));
}

/**
 * SPICE-style silicon saturation-current temperature scaling. This is needed
 * in addition to Vt(T): holding Is constant makes a BJT's Vbe rise with heat,
 * the opposite of real junction behaviour.
 */
export function saturationCurrentAtTemperature(
  isAt25C: number,
  tempC: number,
  emission = 1,
): number {
  const tNom = NOMINAL_TEMP_C + 273.15;
  const t = Math.max(1, tempC + 273.15);
  const n = Math.max(0.1, emission);
  const siliconBandgapEv = 1.11;
  const xti = 3;
  const exponent = Math.max(
    -80,
    Math.min(80, (siliconBandgapEv / (n * K_B_OVER_Q)) * (1 / tNom - 1 / t)),
  );
  return Math.max(
    1e-30,
    Math.min(1, isAt25C * Math.pow(t / tNom, xti / n) * Math.exp(exponent)),
  );
}

export interface SimCircuit {
  id?: string;
  components: Array<{
    id: string;
    kind: string;
    /** Exact catalog/model variant; optional only for legacy/imported circuits. */
    catalogUid?: string;
    position?: { x: number; y: number };
    rotation?: number;
    pins: Array<{ id: string }>;
    params: Record<string, number | string>;
  }>;
  wires: Array<{
    from_component: string;
    from_pin: string;
    to_component: string;
    to_pin: string;
  }>;
  environment?: { temperatureC?: number; lux?: number };
}

type SimComponent = SimCircuit["components"][number];

// Exported as the DeviceStateMaps.ne555s value type; the map itself (and the
// crossing-split machinery that snapshots it around each step) stays here.
// solvedHigh is the level the accepted solve stamped, which outHigh has already
// left in the step that switches; only getSupplyCurrent reads it.
export interface NE555EngineState { outHigh: boolean; solvedHigh?: boolean; }

/**
 * W6.1 — relay persistent state, carried across load() by component ID.
 *
 * iCoil: committed coil current from the previous timestep (A). The RL companion
 *   uses i_prev to inject the history current source that carries inductive memory.
 *   On the first step i_prev=0 (no prior current) — acceptable, the coil charges
 *   up in a few time constants.
 *
 * energized: committed contact state from the previous timestep. Stamped at the
 *   start of each Newton inner loop (committed-state pattern — never re-decided
 *   from xGuess to prevent chattering). Updated post-solve using hysteresis on
 *   the coil voltage |v_ab|.
 */
export interface RelayEngineState {
  iCoil: number;
  energized: boolean;
}

/**
 * W7.1 — DC motor persistent state, carried across load() by component ID.
 *
 * iWinding: committed winding current from the previous timestep (A).
 *   The RL+back-EMF companion uses i_prev to inject the history current source
 *   that carries inductive memory. Zero on first step (motor at rest).
 *
 * omega: committed rotor angular velocity from the previous timestep (rad/s).
 *   Used only as a back-EMF driver (Vbemf = Ke * omega) and as a readout.
 *   Decided/updated POST-SOLVE (committed-state pattern) and held constant
 *   through the Newton inner loop — never re-read from within-iteration xGuess
 *   to prevent back-EMF chattering during convergence.
 *
 * NOTE: omega is a readout and back-EMF driver ONLY — no rotor-position physics,
 * no torque coupling to external mechanical loads, no inertia-to-circuit feedback.
 * The motor is an electrical load with a speed-dependent back-EMF.
 */
export interface MotorEngineState {
  iWinding: number;  // committed winding current (A), i_prev for companion
  omega: number;     // committed rotor speed (rad/s), drives back-EMF next step
}

/**
 * W7.2 — Hobby servo persistent state, carried across load() by component ID.
 *
 * PWM decode: a directly connected Arduino/Pico output uses its ordered,
 * cycle-timestamped PinEvents so pulse width is independent of the outer
 * electrical step. Other drivers retain post-solve threshold sampling at
 * HIGH ≥ 2.0 V relative to the gnd pin:
 *   - Rising edge (0→1): record riseT = edge time.
 *   - Falling edge (1→0): compute pulseMs = (edge time − riseT) × 1000, then
 *       targetAngle = minAngle +
 *         (pulseMs − minPulseMs) / (maxPulseMs − minPulseMs)
 *         × (maxAngle − minAngle).
 *     The target is clamped to [minAngle, maxAngle] via the pulseMs clamp.
 *
 * The shaft then travels toward the last decoded target at a finite no-load
 * speed scaled by the solved supply voltage. The target holds between pulses;
 * loss of signal therefore does not teleport or reset the shaft.
 *
 * lastSig: committed signal level from the previous step (0 or 1).
 * riseT:   simTime of the last observed rising edge (s).
 * pulseMs: last measured HIGH-time in ms (updated on each falling edge).
 * targetAngle: last commanded angle (deg). Holds between complete pulses.
 * angle:   actual rate-limited shaft angle (deg).
 * velocity: last accepted shaft velocity (deg/s).
 * powered/supplyVoltage: committed supply state used by telemetry and load.
 */
export interface ServoEngineState {
  lastSig: number;  // 0 or 1: committed signal level from previous step
  riseT: number;    // simTime (s) of last rising edge; NaN until first rising edge
  pulseMs: number;  // last measured HIGH pulse duration (ms); NaN until first pulse
  targetAngle: number;
  angle: number;
  velocity: number;
  moving: boolean;
  powered: boolean;
  supplyVoltage: number;
  /** Supply resistance that was physically stamped for the accepted step. */
  loadResistance: number;
}

// Exported for devices/electromech-audio.ts (the servo commit handler);
// stays here because load()'s state carry-forward seeds new servos too.
export function defaultServoState(): ServoEngineState {
  return {
    lastSig: 0,
    riseT: Number.NaN,
    pulseMs: Number.NaN,
    targetAngle: 90,
    angle: 90,
    velocity: 0,
    moving: false,
    powered: false,
    supplyVoltage: 0,
    loadResistance: Number.NaN,
  };
}

/**
 * W7.2 — Bipolar stepper motor persistent state, carried across load() by component ID.
 *
 * TWO RL Norton companions (one per coil) use iPrev values to carry inductive memory:
 *   iA: committed current in coil A (a1→a2), A. Used as i_prev in the Norton companion.
 *   iB: committed current in coil B (b1→b2), A. Used as i_prev in the Norton companion.
 *
 * Step detection (committed post-solve):
 *   signA = sign(iA) with ±1 mA deadband → +1 / −1 / 0.
 *   signB = sign(iB) with ±1 mA deadband → +1 / −1 / 0.
 *   Phase lookup (signA, signB) → 0..3 per the full-step Gray-code table:
 *     phase 0: (+1, +1)
 *     phase 1: (−1, +1)
 *     phase 2: (−1, −1)
 *     phase 3: (+1, −1)
 *   Sequential advance +1 (mod 4) → position++; −1 (mod 4) → position--.
 *   No change or jump > 1 → hold (non-sequential drive = half-step or fault; not counted).
 *
 * phase: current (committed) phase index (0-3), or -1 when coils are unenergised / deadband.
 * position: signed step count. angle = position × 360 / stepsPerRev (mod 360).
 */
export interface StepperEngineState {
  iA: number;            // committed coil A current (a1→a2), A; i_prev for companion
  iB: number;            // committed coil B current (b1→b2), A; i_prev for companion
  phase: number;         // committed phase index 0-3; -1 = unenergised / deadband
  lastKnownPhase: number; // last phase that was not -1; used for step counting across deadband
  position: number;      // signed step count (incremented/decremented by the phase detector)
}

/**
 * S18b — HC-SR04 ultrasonic distance sensor persistent state, carried across
 * load() by component ID (mirrors ServoEngineState exactly — see its comment
 * above for the general pattern this follows).
 *
 * TRIG detection is committed-state edge detection, same philosophy as the
 * servo PWM decoder: `trigLevel` is the last-committed TRIG level. Edges are
 * only consulted while `phase === "idle"` — a rising edge (0→1) arms the
 * sensor; the matching falling edge (1→0) schedules the echo. Re-triggering
 * while `phase` is "pending"/"active" is ignored (real module behaviour):
 * `trigLevel` still tracks the net so a genuine post-echo edge is seen
 * cleanly, but phase transitions are gated on `phase === "idle"`.
 *
 * TRIG edge timestamps come from one of two paths (see the hcsr04
 * commitState handler in devices/electromech-audio.ts):
 *   (a) an MCU pin drives the TRIG net directly — cycle-timestamped PinEvents
 *       give the exact edge time regardless of the outer step h (a 10 µs
 *       digitalWrite pulse would otherwise vanish between once-per-step
 *       samples).
 *   (b) otherwise — committed net-voltage threshold sampling (2.0 V), timed
 *       at `this.simTime` (the step-start value, servo precedent): acceptable
 *       because non-MCU TRIG sources hold the level for at least one full step.
 *
 * Schedule (armed on TRIG rise, computed on TRIG fall):
 *   echoRiseAt = tFall + 250 µs
 *   echoFallAt = echoRiseAt + (58.0 µs/cm × distanceCm), or +38 ms if noEcho
 *     (out-of-range timeout).
 * `nextScheduledEventTime()` returns the earliest of these across all
 * hcsr04s so sim.worker.ts can clamp the step size to land exactly on them
 * (event-aligned stepping — see that method's comment).
 *
 * vccV / vccOk: VCC-GND committed from the LAST step (never the live Newton
 * guess — the ECHO push-pull Norton stamp and the whole TRIG/echo state
 * machine read this so the drive decision cannot flicker mid-iteration).
 * Below 3.0 V the part is inert: the stamp skips the ECHO drive entirely
 * (real dropout behaviour — a dead chip cannot actively drive its output)
 * and the commit handler force-resets phase/schedule to idle every step.
 * echoOut: committed ECHO drive level (0/1) — a real HC-SR04 drives ECHO
 * push-pull continuously while powered (0 when idle, not hi-Z).
 *
 * pendingEchoEvent: a queued micro:bit ECHO-bridge event, set the instant an
 * echo bridged to a micro:bit edge pin is scheduled (see messages.ts
 * Hcsr04EchoEvent) and drained by takeHcsr04EchoEvents(). Deliberately part
 * of THIS map entry (not a free-standing queue): it must live inside the
 * saveState()/restoreState() snapshot so a rolled-back Newton step (failed
 * convergence) correctly un-queues a spurious event too.
 */
export interface Hcsr04EngineState {
  trigLevel: 0 | 1;
  phase: "idle" | "armed" | "pending" | "active";
  echoRiseAt: number; // sim-time (s) of scheduled ECHO rise; NaN unless phase === "pending"
  echoFallAt: number; // sim-time (s) of scheduled ECHO fall; NaN unless phase is "pending"/"active"
  echoOut: 0 | 1;
  vccV: number; // committed VCC-GND (V) from the previous step
  pendingEchoEvent: Hcsr04EchoEvent | null;
}

// Exported for devices/electromech-audio.ts (the hcsr04 commit handler);
// stays here because load()'s state carry-forward seeds new sensors too.
export function defaultHcsr04State(): Hcsr04EngineState {
  return {
    trigLevel: 0, phase: "idle", echoRiseAt: NaN, echoFallAt: NaN, echoOut: 0, vccV: 0,
    pendingEchoEvent: null,
  };
}

/**
 * W8.2 — HD44780 16x2 character LCD persistent state, carried across load() by component ID.
 *
 * DDRAM holds the character codes for both lines (length 0x68 = 104 bytes).
 * Address map: 0x00-0x27 = line 1 (40 chars, only first 16 visible), 0x40-0x67 = line 2.
 *
 * 4-bit vs 8-bit mode is detected via the function-set command DL bit (DL=0 → 4-bit).
 * In 4-bit mode a full byte takes two E-strobe pulses (high nibble first via D4-D7).
 *
 * RW pin is sampled but read-back is not supported — tie RW to GND in all real circuits.
 * CGRAM custom character data (codes 0x00-0x07) is not rendered in v1; writes go to the
 * address counter but are discarded. Cursor/display-shift command (0x10-0x1F) is accepted
 * but not rendered in v1.
 */
export interface Hd44780State {
  ddram: number[];       // length 0x68 (104); index = DDRAM address. 0x00-0x27 = line 1, 0x40-0x67 = line 2.
  addr: number;          // address counter (DDRAM address, wraps within 0x00-0x27 / 0x40-0x67)
  fourBit: boolean;      // false = 8-bit mode (power-on default), true = 4-bit mode
  nibblePhase: 0 | 1;    // 4-bit only: 0 = awaiting high nibble, 1 = awaiting low nibble
  hiNib: number;         // captured high nibble (D7-D4) awaiting the low nibble in 4-bit mode
  displayOn: boolean;    // display on/off control D bit from last 0x08-0x0F command
  increment: boolean;    // entry mode I/D bit: true = address increments after each write (default)
  cgram: boolean;        // true when address counter points at CGRAM (data writes ignored in v1)
  twoLine: boolean;      // function-set N bit: true = 2-line mode
  lastE: 0 | 1;          // committed E level at end of previous step (edge detection seed)
  lastRS: 0 | 1;         // committed RS level at end of previous step
  lastData: number[];    // length 8: committed D0-D7 levels at end of previous step
}

// Exported for devices/digital-ics.ts (the hd44780 decode handler); stays
// here because load()'s lcds carry-forward deep-copies through it too.
export function defaultHd44780State(): Hd44780State {
  return {
    // DDRAM initialised to 0x20 (space) per HD44780 power-on spec.
    ddram: new Array(0x68).fill(0x20),
    addr: 0,
    fourBit: false,
    nibblePhase: 0,
    hiNib: 0,
    displayOn: false,
    increment: true,
    cgram: false,
    twoLine: false,
    lastE: 0,
    lastRS: 0,
    lastData: new Array(8).fill(0),
  };
}

// The delay prefix is exported for the small-signal AC driver (Wave A5): a
// committed `delay:<pinId>` icState slot is the canonical record of a driven
// digital output stage, so the driver's generic Thevenin-to-rail AC default
// keys off it instead of duplicating per-kind output tables.
export const DIGITAL_DELAY_PREFIX = "delay:";
const DIGITAL_PENDING_PREFIX = "pending:";
const DIGITAL_DUE_PREFIX = "due:";
// [delay:, pending:, due:] keys per pin id, built once: the delayed-output
// update runs for every output pin of every digital IC on every solve.
const digitalDelayKeyCache = new Map<string, readonly [string, string, string]>();
function digitalDelayKeys(pinId: string): readonly [string, string, string] {
  let keys = digitalDelayKeyCache.get(pinId);
  if (!keys) {
    keys = [`${DIGITAL_DELAY_PREFIX}${pinId}`, `${DIGITAL_PENDING_PREFIX}${pinId}`, `${DIGITAL_DUE_PREFIX}${pinId}`];
    digitalDelayKeyCache.set(pinId, keys);
  }
  return keys;
}

// Exported for the core compiler (core/README.md, "ROM image"), which must
// decode `contents` with this exact code: atob's leniency (whitespace,
// missing padding) and its throws decide which bytes classic loads.
export function eepromImageBytes(size: number, contentsB64: string): Uint8Array {
  const bytes = new Uint8Array(size).fill(0xff);
  if (contentsB64) {
    try {
      const raw = Uint8Array.from(atob(contentsB64), (ch) => ch.charCodeAt(0));
      bytes.set(raw.subarray(0, size));
    } catch { /* invalid base64 -> keep 0xff fill */ }
  }
  return bytes;
}

// Exported as the DeviceStateMaps.eeproms value type; the map, its load()
// initialisation (contents/SDP seeding), and snapshot/rollback stay here.
export interface EepromState {
  bytes: Uint8Array;
  contentsHash: string;
  lastWeHigh: boolean;
  lastCeHigh: boolean;
  writeCompletesAt: number | null;
  pendingAddr: number | null;
  pendingByte: number | null;
  pollReads: number;
  /**
   * The address latched when /WE and /CE were last both brought low (the later
   * of their falling edges), which the write that ends the pulse stores to
   * (AT28C16 doc 0540B p.2, AT28C256 doc 0006M sec 4.2); null outside a pulse
   * (EDGEIC3). Absent in a snapshot from before it existed: the write then
   * takes the address at its rising edge, as it used to.
   */
  latchedAddr?: number | null;
  /** /OE and /CE were both low at the last committed step; a read cycle is the false-to-true edge. */
  prevReadCycle: boolean;
  sdpEnabled: boolean;
  sdpUnlocked: boolean;
  sdpStep: 0 | 1 | 2 | 3;
  /**
   * EDGEIC5, the VCC power-on delay (AT28C16 doc 0540B p.2, AT28C256 doc
   * 0006M sec 4.6.1): no write is accepted before this time. Absent (a new
   * part, or a snapshot from before it existed): EEPROM_POWER_ON_DELAY_S;
   * Infinity while the supply is below the 3.8 V sense.
   */
  writesFrom?: number;
  dirty: boolean;
}

/**
 * PTC fuse session state.
 *
 * The PTC uses a stress accumulator that is NOT part of the latched failure
 * framework: it does not latch permanently. Instead:
 *   tripped:      whether the device is currently in high-R state.
 *   tripStress:   accumulated excess (I² − I_hold²)·h above hold current.
 *   recoveryTime: accumulated sim-seconds at low current while tripped.
 *
 * State persists across load() by component ID, mirroring ne555s.
 * resetFailures() clears trip state so the toolbar "Clear failures" button
 * resets everything the user expects to reset — both the latched failure
 * framework AND the PTC.
 */
export interface PtcState {
  tripped: boolean;
  tripStress: number;
  recoveryTime: number;
}

export interface BatteryRuntimeState extends BatteryDynamicState {
  /** Authored initial SoC used to distinguish a user reset from runtime drain. */
  authoredCharge: number;
  /** Changing exact battery identity resets incompatible chemistry state. */
  catalogUid: string | null;
}

export interface BatteryRuntimeReadout {
  profileId: string;
  label: string;
  soc: number;
  openCircuitVoltageV: number;
  internalResistanceOhm: number;
  remainingCapacityCoulombs: number;
  dischargedCoulombs: number;
  rejectedRechargeCoulombs: number;
  modelTemperatureC: number;
  temperatureWasClamped: boolean;
}

export interface ThermalRuntimeState extends ThermalDeviceState {
  catalogUid: string;
  profileId: string;
  dissipatedPowerW: number;
  targetTemperatureC: number;
  allowedPowerW: number;
  withinContinuousLimits: boolean;
  warnings: string[];
}

export interface ThermalRuntimeReadout extends ThermalRuntimeState {
  label: string;
}

export interface MosfetGateState {
  /** Previous accepted physical gate-to-source voltage. */
  vgs: number;
  /** Previous accepted physical gate-to-drain voltage. */
  vgd: number;
}

interface ElementState {
  caps: Map<string, number>;  // compId → internal ideal-C voltage (pin0 - pin1)
  capCurrents: Map<string, number>; // compId → total terminal current (pin0 → pin1)
  // Trapezoidal history (Wave A2): last ACCEPTED series-branch current per cap
  // and last ACCEPTED winding terminal voltage per inductor. Maintained,
  // snapshotted, and restored only while integrationMethod is "trap" — in BE
  // mode the maps hold inert load-time values, and every path into trap mode
  // (load, setIntegrationMethod, resetFailures) arms the one-step BE anchor
  // that rewrites them before any trap stamp reads them.
  capsI: Map<string, number>; // compId → series-branch current (pin0 → pin1)
  indsV: Map<string, number>; // compId → winding terminal voltage (pin0 - pin1)
  inds: Map<string, number>;  // compId → winding current (pin0 → pin1)
  mosfetGates: Map<string, MosfetGateState>; // compId → Cgs/Cgd history voltages
  batteries: Map<string, BatteryRuntimeState>; // compId → runtime primary-cell SoC
  ne555s: Map<string, NE555EngineState>;
  relays: Map<string, RelayEngineState>; // compId → relay coil current + energized flag
  motors: Map<string, MotorEngineState>; // compId → dc_motor winding current + rotor speed
  servos: Map<string, ServoEngineState>;   // W7.2 compId → servo PWM decode state + angle
  steppers: Map<string, StepperEngineState>; // W7.2 compId → stepper coil currents + position
  lcds: Map<string, Hd44780State>;          // W8.2 compId → HD44780 DDRAM + protocol state
  hcsr04: Map<string, Hcsr04EngineState>;   // S18b compId → HC-SR04 TRIG/ECHO state machine
  failureStress: Map<string, number>; // failure key → accumulated normalized damage/energy
  failures: Map<string, SimFailure>; // failure key → latched runtime failure
  warnings: Map<string, SimWarning>; // warning key → latched advisory (never alters a stamp)
  icState: Map<string, Record<string, number>>; // compId → named state slots for IC timing/sequential storage
  arduinos: Map<string, MicrocontrollerCore>; // compId → running MCU core (any board)
  eeproms: Map<string, EepromState>;
  ptcs: Map<string, PtcState>; // compId → PTC trip state
  thermalTemps: Map<string, number>; // compId → committed body temperature (°C)
  thermalDevices: Map<string, ThermalRuntimeState>; // exact catalog package thermal state
}

export type SimFailureKind =
  | "resistor_overload"
  | "fuse_tripped"
  | "led_failed"
  | "output_sag"
  | "supply_overvoltage";

export interface SimFailure {
  componentId: string;
  kind: SimFailureKind;
  /** Simulation time, in seconds, when this failure latched. */
  since: number;
  message: string;
  pinId?: string;
  value?: number;
  limit?: number;
}

/**
 * Stable engine warning codes. Additive: hosts key labels on these strings,
 * so a code is never renamed once published.
 */
export type SimWarningCode =
  | "transistor_overcurrent"
  | "missing_flyback"
  | "rail_ic_power_chatter"
  | "gate_loop_oscillation"
  | "bootloader_not_run"
  | "avr_erased_flash_executed";

/**
 * A latched, session-only advisory: a condition the engine measured (or saw
 * in the loaded topology) that a host should surface once. Unlike a
 * SimFailure it never alters a stamp, so the solved trajectory is identical
 * with and without it. It latches per (code, component, pin) exactly the way
 * failures do — carried across load() for a same-id, same-kind component,
 * cleared by resetFailures() — which is what lets takeNewWarnings() announce
 * each condition once rather than once per accepted step.
 */
export interface SimWarning {
  componentId: string;
  code: SimWarningCode;
  /** Simulation time, in seconds, when this warning latched. */
  since: number;
  message: string;
  pinId?: string;
  /** Measured quantity behind the warning, when there is one (e.g. amps). */
  value?: number;
  /** The rating the measurement was held against, in the same unit as value. */
  limit?: number;
  /** A short line with the numbers behind the message, for a host's hover or detail view. */
  detail?: string;
}

export interface SolverDiagnosticsSnapshot {
  lastIters: number;
  lastConverged: boolean;
  lastSolveUs: number;
  lastMatrixSize: number;
  lastMatrixSingular: boolean;
  lastMatrixIllConditioned: boolean;
  lastRelativeResidual: number;
}

// ─── DC operating point (Wave A3) ──────────────────────────────────────────

/**
 * Companion interval used by every operating-point and seed-rescue solve.
 * It matches load()'s historical 1 ps seed on purpose: time-dependent
 * sources sample the present instant (no digital event time advances), and
 * companion-based device state outside the dc-stamped set (relay coils,
 * motor windings, op-amp poles) holds instead of integrating physical time.
 */
const DC_OP_COMPANION_H = 1e-12;

/**
 * Gmin homotopy ladder (stage b). Every rung must converge before moving
 * down; the terminal 0 removes the overlay entirely so the accepted point
 * is a genuine solution of the unmodified system, not a gmin-loaded one.
 */
const DC_OP_GMIN_LADDER = [
  1e-2, 1e-3, 1e-4, 1e-5, 1e-6, 1e-7, 1e-8, 1e-9, 1e-10, 1e-11, 1e-12, 0,
] as const;

// Source stepping (stage c) keeps a mild gmin load pinned while the sources
// ramp: 1e-9 S is strong enough to tame exponential devices at partial drive
// yet weak enough that the final full-drive rung is a short hop to gmin 0.
const DC_OP_SOURCE_STEP_GMIN_G = 1e-9;

// Pseudo-transient (stage d) envelope: backward-Euler relaxation steps grow
// from 1 ns to 1 ms (a decade at a time, a few steps per decade), and the
// point is accepted when one full-size step moves no net voltage by more
// than 1 uV. The budget bounds total work on truly stiff failures.
const DC_OP_PTA_H_MIN_S = 1e-9;
const DC_OP_PTA_H_MAX_S = 1e-3;
const DC_OP_PTA_STEPS_PER_H = 5;
const DC_OP_PTA_STEP_BUDGET = 500;
const DC_OP_PTA_SETTLE_V = 1e-6;

// Newton budget for operating-point and seed-rescue solves — the ITL1/ITL4
// split SPICE makes for the same reason. Per-frame transient solves keep the
// historical 50-iteration cap, but a one-shot OP solve may have to walk a
// junction voltage down from a far-off warm start, and the clamped-exponential
// device stamps descend by only ~n*Vt per iteration from deep forward bias
// (e.g. a base pinned volts above the emitter needs (V - vf)/0.026 steps).
// 1000 covers a 24 V rail's worth of walk with margin and stays a bounded
// one-shot cost.
const DC_OP_NEWTON_MAX_ITER = 1000;

/**
 * Stability screen for accepted operating-point candidates. Every root of
 * the DC equations is a fixed point of the ladder, but only points that are
 * stable under parasitic dynamics are physical resting states — a bistable
 * latch also has a metastable saddle no real circuit can sit at. The screen
 * uses the determinant pencil p(g) = det(J + g·P), P the identity on node
 * rows: p is the characteristic polynomial of the linearised circuit loaded
 * with a unit parasitic capacitance on every node, and its real positive
 * roots are exactly the growing real modes. Because sign(p(0)) and the sign
 * past the largest real root are both invariant under any positive diagonal
 * re-weighting of P, a sign difference proves an odd number of growing
 * modes for EVERY node-to-ground parasitic assignment — the screen can flag
 * only genuine saddles and can never reject a stable point. (Even counts of
 * growing modes pass undetected; the screen is a sufficient test, matching
 * its role as a rescue trigger rather than a proof of stability.)
 *
 * The dense O(n^3) determinant evaluations are a bounded one-shot cost at
 * OP time; systems larger than the cap skip the screen and keep today's
 * accept-on-convergence behavior.
 */
const DC_OP_STABILITY_MAX_SIZE = 320;

// Escape kicks off a rejected saddle: displacement magnitudes as fractions
// of the accepted point's own voltage span, tried along both orientations
// of the growing eigenmode. Two decades of magnitude cover both shallow
// unfoldings (weak mismatch) and hard-switching basins.
const DC_OP_ESCAPE_KICK_SCALES = [0.25, 1] as const;

// Component kinds whose state-commit handler integrates PHYSICAL time —
// h-scaled mechanics (motor inertia, servo travel, stepper phase), heat
// (thermistor self-heating), charge (battery depletion), or echo timing
// (hcsr04) — rather than electrical companion state. Operating-point solves
// advance no physical time, so these hold at their entry values for the
// whole ladder: stage d's pseudo-steps (h up to DC_OP_PTA_H_MAX_S, budget
// DC_OP_PTA_STEP_BUDGET) would otherwise integrate up to ~0.5 s of spin-up,
// self-heating, and drain into the committed point while simTime stands
// still. Capacitors/inductors/MOSFET gates stay OUT of this set: their
// companion updates are exactly how pseudo-transient relaxation moves.
const DC_OP_PHYSICAL_TIME_HOLD_KINDS: ReadonlySet<string> = new Set([
  "battery_pack",
  "thermistor",
  "dc_motor",
  "servo",
  "stepper",
  "hcsr04",
]);

/** Aggregate Newton/regime work counters threaded through the OP ladder. */
interface DcOpCounters {
  iterations: number;
  regimeIterations: number;
}

export interface DcOperatingPointResult {
  converged: boolean;
  /** Ladder stage that produced the accepted point (last stage tried on failure). */
  method: "direct" | "gmin" | "source" | "pseudo-transient";
  /** Total Newton iterations consumed across every stage attempted. */
  iterations: number;
  /** Committed-regime re-solves performed (stage a plus post-homotopy settles). */
  regimeIterations: number;
  /** Node voltages at the accepted operating point (pre-call values on failure). */
  netV: Record<string, number>;
}

/** Snapshot for save/restore during adaptive stepping in the worker. */
export interface StateSnapshot {
  caps: Map<string, number>;
  /** Optional for compatibility with snapshots created before capacitor current tracking. */
  capCurrents?: Map<string, number>;
  /** Optional for compatibility with snapshots created before trapezoidal integration. */
  capsI?: Map<string, number>;
  /** Optional for compatibility with snapshots created before trapezoidal integration. */
  indsV?: Map<string, number>;
  /** Pending force-backward-Euler flag; must survive rollback so replayed trials stamp the same method. */
  integrationBeNextStep?: boolean;
  inds: Map<string, number>;
  /** Optional for compatibility with snapshots created before MOS gate charge. */
  mosfetGates?: Map<string, MosfetGateState>;
  /** Optional for compatibility with snapshots created before battery depletion. */
  batteries?: Map<string, BatteryRuntimeState>;
  ne555s: Map<string, NE555EngineState>;
  relays: Map<string, RelayEngineState>;
  motors: Map<string, MotorEngineState>; // W7.1 — dc_motor rotor speed + winding current
  servos: Map<string, ServoEngineState>;     // W7.2 — servo PWM state + angle
  steppers: Map<string, StepperEngineState>; // W7.2 — stepper coil currents + position
  lcds: Map<string, Hd44780State>;           // W8.2 — HD44780 DDRAM + protocol state
  hcsr04: Map<string, Hcsr04EngineState>;    // S18b — HC-SR04 TRIG/ECHO state machine
  failureStress: Map<string, number>;
  failures: Map<string, SimFailure>;
  /** Optional for compatibility with snapshots created before engine warnings. */
  warnings?: Map<string, SimWarning>;
  icState: Map<string, Record<string, number>>;
  eeproms: Map<string, EepromState>;
  ptcs: Map<string, PtcState>;
  thermalTemps: Map<string, number>;
  /** Optional for compatibility with snapshots created before package thermal coupling. */
  thermalDevices?: Map<string, ThermalRuntimeState>;
  netV: Record<string, number>;
  elementI: Record<string, number>;
  digitalState: Record<string, number>;
  /** Full converged MNA vector used to derive multi-channel component currents. */
  lastSolution?: Float64Array | null;
  /** The power lastSolution's chips were held at, for readouts made after a restore; no commit changes it. */
  lastHeldPower?: ReadonlyMap<string, boolean> | null;
  /** Derived display output must roll back with the protocol state that produced it. */
  displayState?: Record<string, DisplayInfo>;
  /** Public solver diagnostics from the trusted state, not a rejected trial. */
  solverDiagnostics?: SolverDiagnosticsSnapshot;
  /** Optional for compatibility with snapshots created before step breakpoints. */
  stepBreakpointCount?: number;
  /**
   * Whether the last MCU step's edges still await the digital pass that
   * replays them into clocked ICs. Optional for compatibility with older
   * snapshots.
   */
  mcuEdgesPending?: boolean;
  /** Whether the transistors rest on a balance point no way off was found. Optional for older snapshots. */
  stuckOnBalance?: boolean;
  /** Present only while gates are switching (see _noteGateFlip). */
  gateFlips?: ReadonlyMap<string, number>;
  /** Present only while a gate loop is free-running. */
  freeRunningGates?: FreeRunningGates;
  /** Floating supply returns held at a voltage, by net row. Optional for compatibility with older snapshots. */
  heldReturns?: ReadonlyMap<number, number>;
  simTime: number;
}

/**
 * A committed state inside a step() interval, recorded when
 * `captureStepBreakpoints` is on. Today the only source is an NE555 switch:
 * one breakpoint at the switch instant, then one a guard sub-step later
 * holding the post-switch solution. A consumer that interpolates between
 * accepted states (a scope) needs both to draw the edge where the switch
 * happened instead of as a ramp across the whole step.
 */
export interface StepBreakpoint {
  time: number;
  netV: Record<string, number>;
}

/** Backward-Euler sub-step taken right after an NE555 switch while breakpoints are captured. */
const NE555_GUARD_STEP_S = 1e-8;

// _settleSwitching's march, as the conductance (S) tying every node to its
// last voltage. It starts well above any small transistor's transconductance,
// where each step is a short hop, and the ties are dropped once they are far
// weaker than the resistors on a board. At the maximum no transistor can move
// a node.
const SWITCHING_TIE_START_G = 100;
const SWITCHING_TIE_END_G = 1e-9;
const SWITCHING_TIE_MAX_G = 1e6;
const SWITCHING_MARCH_BUDGET = 2_000;
// How much the ties loosen after a march step. The side a nearly matched pair
// falls to is decided within a few steps, and coarse ones get it wrong: of 400
// random latches, halving the ties put 74 on another side than steps of 1.02
// did, 1.25 put 21 there, and 1.1 put one.
const SWITCHING_TIE_EASING = 1.1;
// The same once the pair has fallen, with nothing left to decide.
const SWITCHING_TIE_EASING_FALLEN = 4;
// How far (V) the node on the first matrix row is pushed as the march starts,
// to tip an exactly balanced pair: far above rounding, which would otherwise
// choose the side, and far below what any real mismatch does.
const SWITCHING_NUDGE_V = 1e-6;
// A march step that takes longer than this is shortened instead.
const SWITCHING_NEWTON_MAX_ITER = 15;
// Below this forward base-emitter voltage a bipolar transistor passes
// nanoamperes, and no resistor on a board gives it any gain.
const BJT_NO_GAIN_VBE = 0.3;

// Two solutions of a loop's voltages this close (V) are the same one: far
// above what two Newton paths to it differ by, far below a transistor's swing.
const SAME_SIDE_V = 0.01;

/**
 * Once an output has flipped this many times without the gates coming to rest
 * in between (_noteGateFlip), they are checked for a loop in which every gate
 * moves at once (_settleGateLoops).
 */
const GATE_RACE_FLIPS = 4;

/** Flips to sit out after a check that found no such loop, for a gate clocked at its own speed limit. */
const GATE_RACE_BACKOFF = 64;

/** Part of a gate delay within which a loop's capacitors must follow for the gates alone to time it. */
const GATE_LOOP_STORAGE_SHARE = 0.1;

interface GateLoopGuard {
  readonly levels: string;
  readonly volts: readonly number[];
}

/** Matches no circuit, so the loop is judged at the next accepted solve. */
const UNGUARDED: GateLoopGuard = { levels: "", volts: [] };

/**
 * Gate outputs that belong to, or follow, a loop with no stable state. Each
 * is stamped at the average of the levels it switches between. Every digital
 * input they reach reads one unchanging level, so nothing they feed switches
 * or counts. Never edited in place, so a snapshot can share it.
 */
interface FreeRunningGates {
  /** outputKey of each output. */
  readonly outputs: ReadonlySet<string>;
  /** outputKey of each input the outputs drive, and the level it reads meanwhile. */
  readonly inputs: ReadonlyMap<string, boolean>;
  /** Delay round the loop through each output that is on one, where it could be traced. */
  readonly loopDelays: ReadonlyMap<string, number>;
  /**
   * What the loop was judged under: the other inputs of the gates involved,
   * and the voltages at `inputs` with the outputs at their average. When
   * either changes, it is judged again.
   */
  readonly guard: GateLoopGuard;
}

/**
 * How far an input of a free-running loop may drift before the loop is judged
 * again, when it sits at `share` of the supply. Its outputs stand still, so
 * only something else on the net (a transistor that clamps it) can move it.
 * Near a rail a small drift means a large change in what holds it there.
 */
const freeRunningDrift = (share: number): number =>
  Math.max(5e-4, Math.min(0.02, 0.05 * Math.min(share, 1 - share)));

/** What relaxGateLoops found, with the inputs that switch along and the last solution. */
interface RelaxedGateLoops extends GateLoopResult {
  readonly levels: ReadonlyMap<string, boolean>;
  readonly loopDelays: ReadonlyMap<string, number>;
  /** Each input that switches with the free run, and what a gate may read there meanwhile. */
  readonly freeInputs: readonly { comp: SimComponent; pinId: string; level: boolean }[];
  readonly x: Float64Array;
}

const outputKey = (compId: string, pinId: string): string => `${compId}\0${pinId}`;

/**
 * Minimal immutable view used by the worker's coarse/refined error estimate.
 * It intentionally excludes EEPROM bytes, LCD buffers, display/current
 * readouts, the MNA vector, and diagnostics because none participate in the
 * local truncation-error decision.
 */
export type ErrorStateSnapshot = Pick<
  StateSnapshot,
  | "netV"
  | "caps"
  | "capsI"
  | "indsV"
  | "inds"
  | "mosfetGates"
  | "batteries"
  | "ne555s"
  | "relays"
  | "motors"
  | "servos"
  | "steppers"
  | "hcsr04"
  | "failureStress"
  | "failures"
  | "warnings"
  | "icState"
  | "ptcs"
  | "thermalTemps"
  | "thermalDevices"
>;

function cloneDisplayState(
  state: Readonly<Record<string, DisplayInfo>>,
): Record<string, DisplayInfo> {
  return Object.fromEntries(
    Object.entries(state).map(([id, display]) => {
      switch (display.kind) {
        case "max7219":
          return [id, { ...display, rows: [...display.rows] }];
        case "hd44780":
          return [id, { ...display, lines: [...display.lines] }];
        case "microbit":
          return [id, { ...display, pixels: [...display.pixels] }];
        case "ssd1306":
          return [id, { ...display, pixels: display.pixels.slice() }];
      }
    }),
  );
}

// ─── Net-pair fingerprinting for cross-topology state carry ───────────────

/**
 * A net's "fingerprint" is the sorted list of all its (compId, pinId) pairs,
 * excluding the component whose state we're carrying (since that component
 * may have a new ID). Stable as long as the other pins on that net don't change.
 */
function netFingerprint(net: Net, excludeCompId: string): string {
  return net.pins
    .filter(([c]) => c !== excludeCompId)
    .map(([c, p]) => `${c}.${p}`)
    .sort()
    .join(",");
}

/**
 * Canonical key for the net-pair connected to a two-terminal element.
 * Normalised so swapping net0/net1 gives the same key; `flipped` tells
 * the caller whether to negate the stored value (for polarity consistency).
 */
export function netPairKey(
  net0: Net,
  net1: Net,
  excludeCompId: string,
): { key: string; flipped: boolean } {
  const f0 = netFingerprint(net0, excludeCompId);
  const f1 = netFingerprint(net1, excludeCompId);
  if (f0 <= f1) {
    return { key: `${f0}||${f1}`, flipped: false };
  }
  return { key: `${f1}||${f0}`, flipped: true };
}

/**
 * Map clone with shallow-copied object values, written as a loop: the
 * new Map([...m].map(...)) form allocated two throwaway arrays per map, and
 * saveState/captureErrorState/restoreState clone ~20 maps per checked step.
 */
function cloneValueMap<K, V extends object>(source: Map<K, V> | undefined): Map<K, V> {
  const out = new Map<K, V>();
  if (source) for (const [key, value] of source) out.set(key, { ...value });
  return out;
}

/** Each I/O pin's drive as a PinEvent level: 1 or 0 when driven, null when released. */
function mcuPinLevels(mcu: MicrocontrollerCore): Map<string, 0 | 1 | null> {
  const levels = new Map<string, 0 | 1 | null>();
  for (const pin of mcu.ioPins) {
    const drive = mcu.pinDriveState(pin);
    levels.set(pin, drive === "out-high" ? 1 : drive === "out-low" ? 0 : null);
  }
  return levels;
}

/**
 * One registered clocked part a single MCU both writes and reads (H11
 * readback). Collected per load by _buildReadbackCandidates; each MCU step
 * that has candidates gets a fresh shadow of each part
 * (_stepMcuWithReadback).
 */
/** EDGEIC: chains of MCU-replaying parts (SimEngine._buildReplayLinks). */
interface ReplayLinks {
  /** Each replaying part's index in the digital-update list. */
  readonly index: Map<string, number>;
  /** Parts whose outputs another replaying part reads. */
  readonly producers: Set<string>;
  /** A reading part's id -> its input pin -> the part and output pin on that net. */
  readonly upstream: Map<string, Map<string, { compId: string; pin: string }>>;
  /**
   * EDGEIC4: each part in a ring (a strongly connected group of two or more
   * linked parts, every one following one MCU) -> its ring, by part index.
   */
  readonly ringOf: Map<number, ReplayRing>;
}

/** EDGEIC4: a ring of MCU-replaying parts, replayed in lock-step (see _runReplayRing). */
interface ReplayRing {
  /** Members' indices in the digital-update list, in pass order. */
  readonly indices: readonly number[];
  readonly ids: ReadonlySet<string>;
  /** The one MCU whose pins reach the members' inputs. */
  readonly mcuId: string;
  /** A member's id -> its output pins that feed another member's inputs, and where. */
  readonly feeds: Map<string, Array<{ pin: string; to: string; toPin: string }>>;
}

/** EDGEIC: the moves a producer's replay walk made on its outputs this pass, in walk order. */
interface ReplayTimeline {
  /** The MCU whose edges the walk followed (the only one whose cycles its keys count). */
  readonly mcuId: string;
  readonly pins: Map<string, Array<{ cycle: number; depth: number; level: 0 | 1 }>>;
  /** What its outputs drove before the walk's first write and after its last; a pin it did not drive is left out. */
  first: Readonly<Record<string, 0 | 1>>;
  last: Readonly<Record<string, 0 | 1>>;
}

interface ReadbackCandidate {
  readonly comp: SimComponent;
  readonly spec: McuStepShadowSpec;
  /**
   * MCU pin -> the part input pins on its net, the same mapping
   * DeviceContext.mcuInputEdges builds for the part (the engine's collapsed
   * driver map keys the node, so the LAST MCU pin on a net wins there too).
   */
  readonly pinsByMcuPin: ReadonlyMap<string, readonly string[]>;
  /** The part's output pins this MCU can read -> the MCU pin on the net. */
  readonly outputs: ReadonlyArray<{ partPin: string; mcuPin: string }>;
}

// failureKey runs for every stressed device on every step; memoised per
// (kind, component, pin) so the key string is built once.
const failureKeyCache = new Map<string, Map<string, Map<string, string>>>();
function failureKey(kind: SimFailureKind, componentId: string, pinId = ""): string {
  let byComponent = failureKeyCache.get(kind);
  if (!byComponent) {
    byComponent = new Map();
    failureKeyCache.set(kind, byComponent);
  }
  let byPin = byComponent.get(componentId);
  if (!byPin) {
    byPin = new Map();
    byComponent.set(componentId, byPin);
  }
  let key = byPin.get(pinId);
  if (key === undefined) {
    key = `${kind}\x00${componentId}\x00${pinId}`;
    byPin.set(pinId, key);
  }
  return key;
}

function failureKeyComponentId(key: string): string | null {
  return key.split("\x00")[1] ?? null;
}

// Same shape as failureKey on purpose: warning dwell accumulates in
// state.failureStress alongside failure stress (the code and kind sets are
// disjoint, so the keys cannot collide), which gives warnings the identical
// snapshot/rollback, load carry-forward (failureKeyComponentId) and reset
// semantics without a second accumulator.
/**
 * `rail_ic_power_chatter`'s message, the text Dev approved (rulings R89 and
 * R92), in this one place for both engines: the core's facade
 * (src/core/failures.ts) builds its warning from these two functions. The
 * message names the chip; the detail line (a host's hover) carries the
 * numbers.
 */
export function railIcPowerChatterMessage(componentId: string): string {
  return `${componentId} isn't getting enough power to work properly.`;
}

/**
 * `rail_ic_power_chatter`'s detail line: the level the chip's supply is stuck
 * at and, when its rail is a current-limited supply at its limit, that limit;
 * a `limit` that is not finite (a cell, an ideal source) leaves the clause
 * out. Volts and milliamps to three significant figures.
 */
export function railIcPowerChatterDetail(floor: number, limit: number): string {
  const head = `Supply stuck at ${Number(floor.toPrecision(3))} V`;
  if (!Number.isFinite(limit)) return head;
  return `${head} (limit ${Number((limit * 1000).toPrecision(3))} mA)`;
}

/** `gate_loop_oscillation`'s message: which chip, and what the loop's outputs then show. */
export function gateLoopOscillationMessage(componentId: string): string {
  return `${componentId} has gates wired in a loop that never settles. `
    + "It switches too fast to simulate, so its outputs show their average voltage and anything it clocks won't count.";
}

/** `gate_loop_oscillation`'s detail line: the frequency the loop's gate delays give, when it is known. */
export function gateLoopOscillationDetail(frequencyHz: number | null, level: number): string {
  const average = `Average ${Number(level.toPrecision(3))} V`;
  if (frequencyHz === null) return average;
  return `Oscillates at about ${Number((frequencyHz / 1e6).toPrecision(2))} MHz. ${average}`;
}

function warningKey(code: SimWarningCode, componentId: string, pinId = ""): string {
  return `${code}\x00${componentId}\x00${pinId}`;
}

// ─── Engine warnings: static topology check ────────────────────────────────
//
// missing_flyback is evaluated from the loaded graph, not the solve: the
// compact transistor models have no breakdown, so the engine cannot observe
// the damage a real kickback does, but it can see the topology that produces
// one. The check is deliberately narrow — a switching device directly on a
// winding's floating net, with no diode-like part on that net — so an LC
// filter on a rail, a buck/boost inductor with its freewheeling diode on the
// switch node, or a coil clamped across its terminals never trips it. Driver
// ICs with internal clamps (ULN2003/2803, L293D, TB6612) are not switching
// kinds here; a host's own rule engine owns those suppression rules.
const FLYBACK_SWITCH_KINDS = new Set<string>([
  "bjt_npn", "bjt_pnp", "nmos", "pmos",
  "switch", "push_button", "spdt_switch", "push_dpdt", "dip_switch",
]);
const FLYBACK_CLAMP_KINDS = new Set<string>([
  "diode", "schottky_diode", "zener_diode", "tvs_diode", "led",
]);
// A switch pin on a rail net does not interrupt a winding's current; only a
// switch on the winding's floating side can.
const FLYBACK_RAIL_KINDS = new Set<string>([
  "voltage_source", "battery_pack", "bench_psu",
  "arduino_uno", "arduino_nano", "raspberry_pi_pico", "upduino", "microbit",
]);

/** The two terminals of a component's inductive winding, if it has one. */
function inductiveWindingPins(comp: SimComponent): { pins: [string, string]; noun: string } | null {
  const has = (id: string): boolean => comp.pins.some((pin) => pin.id === id);
  switch (comp.kind) {
    case "inductor":
      return comp.pins.length >= 2 ? { pins: [comp.pins[0]!.id, comp.pins[1]!.id], noun: "winding" } : null;
    case "relay":
      return has("coil_a") && has("coil_b") ? { pins: ["coil_a", "coil_b"], noun: "coil" } : null;
    case "dc_motor":
      return has("m1") && has("m2") ? { pins: ["m1", "m2"], noun: "winding" } : null;
    default:
      return null;
  }
}

function formatInductance(henries: number): string {
  if (henries >= 1) return `${henries.toFixed(2)} H`;
  if (henries >= 1e-3) return `${(henries * 1e3).toFixed(1)} mH`;
  return `${(henries * 1e6).toFixed(1)} uH`;
}

/** The loaded graph as `missingFlybackWarning` reads it: pin to net, net to pins, and component kinds. */
export interface FlybackTopology {
  netIdForPin(componentId: string, pinId: string): string | null;
  pinsOnNet(netId: string): readonly Net["pins"][number][];
  kindOf(componentId: string): string;
}

/**
 * The missing_flyback warning `comp` carries on this topology, or null when it
 * carries none. Pure, so that brownout/core's facade derives the same warning
 * from the same graph (core/README.md, W1g point 11) rather than a copy of
 * this rule; `_evaluateStaticWarnings` latches or drops what it returns.
 */
export function missingFlybackWarning(comp: SimComponent, since: number, topology: FlybackTopology): SimWarning | null {
  const winding = inductiveWindingPins(comp);
  if (!winding) return null;
  let switchedBy: string | null = null;
  const netA = topology.netIdForPin(comp.id, winding.pins[0]);
  const netB = topology.netIdForPin(comp.id, winding.pins[1]);
  if (netA && netB && netA !== netB) {
    for (const netId of [netA, netB]) {
      const pins = topology.pinsOnNet(netId);
      if (netId === "gnd" || pins.some(([cid]) => FLYBACK_RAIL_KINDS.has(topology.kindOf(cid)))) continue;
      const sw = pins.find(([cid]) => cid !== comp.id && FLYBACK_SWITCH_KINDS.has(topology.kindOf(cid)));
      if (!sw) continue;
      if (pins.some(([cid]) => FLYBACK_CLAMP_KINDS.has(topology.kindOf(cid)))) continue;
      switchedBy = sw[0];
      break;
    }
  }
  if (!switchedBy) return null;
  const inductance = comp.kind === "inductor"
    ? Math.max(1e-12, Number(comp.params.inductance ?? 1e-3))
    : undefined;
  const label = inductance === undefined ? comp.id : `${comp.id} (${formatInductance(inductance)})`;
  return {
    componentId: comp.id,
    code: "missing_flyback",
    since,
    ...(inductance === undefined ? {} : { value: inductance }),
    message:
      `${label} is switched by ${switchedBy} with no diode across its ${winding.noun}, so turning ${switchedBy} off will drive an inductive voltage spike into it.`,
  };
}

// Gate output resistance: 50 Ω minimum → stiff enough for typical LED/resistor
// loads while avoiding ill-conditioned MNA rows. Wave D raises this per family
// when catalog io_max says the chip cannot source/sink much current.
// Exported for devices/electromech-audio.ts (the hcsr04 ECHO drive); stays
// here because _icPowerInfo, _stampDigitalOutput, and the MCU board stamps
// share it.
export const GATE_R_OUT = 50;

const REGULATOR_QUIESCENT_CURRENT_A: Readonly<Record<string, number>> = {
  "reg-7805": 0.0065,
  "reg-ams1117-33": 0.005,
  "reg-ams1117-50": 0.005,
  // Approximates the LM317 adjustment-pin current omitted by the ideal pass
  // branch; the separate minimum-load requirement remains outside the model.
  lm317: 0.00005,
};

// Exported for devices/amps-regulators.ts (the linear_reg/lm317 stamps);
// stays here because the engine's _thermalDissipationW linear-regulator
// branch computes the same quiescent loss for package heating.
export function regulatorQuiescentCurrent(comp: SimComponent): number {
  const explicit = Number(comp.params.quiescentCurrent);
  if (Number.isFinite(explicit) && explicit >= 0) return explicit;
  if (!comp.catalogUid) return 0;
  const exactPart = partFor(comp);
  if (!exactPart || exactPart.uid !== comp.catalogUid) return 0;
  return REGULATOR_QUIESCENT_CURRENT_A[exactPart.uid] ?? 0;
}

// bench_psu let-go / take-back crossings per transient interval, and the
// latest point in an interval a crossing is placed (see _solveSegment).
const BENCH_PSU_MAX_SPLITS = 4;
const BENCH_PSU_SPLIT_MAX_FRAC = 0.98;

const MCU_BOARD_IDLE_CURRENT_A: Readonly<Record<
  "arduino_uno" | "arduino_nano" | "raspberry_pi_pico" | "upduino" | "microbit",
  number
>> = {
  arduino_uno: 0.045,
  arduino_nano: 0.020,
  raspberry_pi_pico: 0.025,
  // The UPduino's 3V3 rail at idle with a small design configured: its power LED, the two AP2127K regulators'
  // quiescent draw, and the UP5K's static current (under 100 uA, iCE40 UltraPlus datasheet, ICCSTANDBY). The FT232H
  // USB bridge is not counted: the UPduino v3.1 documentation does not say which rail it runs from, and it is taken
  // to draw from USB VBUS through its own regulator, which this board's 3V3 pin does not carry.
  upduino: 0.008,
  microbit: 0.015,
};

// Arduino Uno R3 USB supply path (Arduino UNO R3 reference schematic):
// USB VBUS -> F1 (Bourns MF-MSMF050-2 PTC) -> T1 (onsemi FDN340P P-MOSFET)
// -> +5V. T1's gate is held low by the LMV358 VIN comparator whenever VIN is
// below ~6.6 V; VIN and its regulator are not modelled, so T1 is always on
// and its body diode never conducts on its own. The path is a Thevenin
// branch: host EMF behind host + polyfuse + channel resistance, so an
// external supply on the 5V pin shares or back-feeds through it instead of
// meeting a second ideal source. The host EMF stays the board's `vcc`
// param (default 5 V, USB 2.0 nominal VBUS; the spec allows 4.75-5.25 V).
/** Host port, connectors and a short cable, round trip. USB 2.0 7.2.2
 *  budgets up to ~0.35 V of drop between host and device at 500 mA. */
const UNO_USB_HOST_R = 0.2;
/** MF-MSMF050-2: Ihold 0.50 A, Itrip 1.00 A, Rmin 0.15 ohm, R1max 1.0 ohm. */
const UNO_USB_PTC_I_HOLD = 0.5;
const UNO_USB_PTC_R = 0.15;
/** FDN340P: Rds(on) 0.07 ohm max at Vgs = -4.5 V. */
const UNO_USB_FET_R = 0.07;

function unoUsbPathResistance(ptcTripped: boolean): number {
  return UNO_USB_HOST_R + ptcResistance(UNO_USB_PTC_R, ptcTripped) + UNO_USB_FET_R;
}

// Arduino Nano 3.x USB supply path (Arduino Nano 3.0 reference schematic,
// "+5V AUTO SELECTOR"): USB VBUS -> D1 (onsemi MBR0520LT1 Schottky) -> +5V,
// with no polyfuse. D1 is a junction, so the path gets an internal node
// (VUSB) between the host branch and the diode. Shockley fit to MBR0520LT1
// datasheet Figure 1 (typical, TJ = 25 C): 10 mA at 0.215 V and 100 mA at
// 0.275 V, i.e. 60 mV/decade (n = 1.0) and Is = 2.4 uA; the bend to ~0.41 V
// at 1 A is ~0.07 ohm of bulk resistance, lumped into the host branch. A
// supply on the 5V pin above VUSB reverse-biases D1 (VRRM 20 V), so it
// neither back-feeds the host nor meets a second ideal source.
const NANO_USB_HOST_R = UNO_USB_HOST_R + 0.07;
const NANO_USB_SCHOTTKY_IS = 2.4e-6;
const NANO_USB_SCHOTTKY_N = 1.0;
/** The fit is at 25 C, so D1 uses that temperature's thermal voltage. */
const SCHOTTKY_FIT_VT_25C = 0.025693;

// Raspberry Pi Pico 3V3(OUT) (Pico datasheet, "Powering Pico"): VBUS -> D1
// Schottky -> VSYS -> RT6150B buck-boost -> 3V3. The pin is a regulator
// output: it sources, but a supply holding it above the setpoint stops the
// regulator instead of being sunk (the Pico runs the RT6150B in power-save
// mode by default, GPIO23 low, which does not sink). Modelled as a committed
// two-regime output: regulating = the setpoint behind a small closed-loop
// output resistance; back-fed = branch current pinned to zero. VBUS and VSYS
// stay unpowered pins, as before. The output resistance is not a datasheet
// figure: 10 mohm keeps the pin within 3 mV of the setpoint up to the 300 mA
// the Pico datasheet recommends drawing from 3V3(OUT).
const PICO_REG_R_OUT = 0.01;
/** Sink current above which the regulator is taken to have been back-fed. */
const PICO_REG_BACKFEED_A = 1e-3;

// BBC micro:bit V1 3V pad (V1.3B and V1.5 schematics, "Power Supply" sheet):
// the interface chip's (MKL26Z128) 3.3 V USB regulator, +3.3V_IF, reaches
// +V_TGT, the nRF51822 rail and the edge connector's 3V pad, through D1, an
// Infineon BAT60A Schottky (a second BAT60A, D2, feeds it from the battery
// connector, which is not modelled). D1 needs an internal node between the
// regulator and the diode. Shockley fit to the BAT60A datasheet's typical VF
// at 25 C (0.12 V at 10 mA, 0.2 V at 100 mA, 0.3 V at 1 A): 80 mV/decade,
// n = 1.352, Is = 316 uA (which also matches its 0.3 mA typical reverse
// current at 5 V), plus ~0.02 ohm of bulk resistance taken from the 1 A
// point. The regulator itself is taken as ideal: there is no published
// output-resistance figure for it. A supply on the pad above +3.3V_IF
// reverse-biases D1 (VR 10 V).
const MICROBIT_USB_SCHOTTKY_IS = 3.16e-4;
const MICROBIT_USB_SCHOTTKY_N = 1.352;
const MICROBIT_USB_PATH_R = 0.02;

// Absolute maximum supply voltage of each board's MCU, on the pin that feeds
// it. A supply past it (most often a bench PSU back-feeding a USB-powered
// board) latches a supply_overvoltage failure. The failure changes no stamp:
// the engine does not know how the chip would fail, only that it is outside
// what the datasheet allows.
export const MCU_SUPPLY_ABS_MAX: Readonly<Record<
  "arduino_uno" | "arduino_nano" | "raspberry_pi_pico" | "upduino" | "microbit",
  { pin: string; chip: string; maxV: number; source: string }
>> = {
  // ATmega328P datasheet, Absolute Maximum Ratings: VCC -0.5 V to 6.0 V.
  arduino_uno: { pin: "5v", chip: "ATmega328P", maxV: 6.0, source: "VCC" },
  arduino_nano: { pin: "5v", chip: "ATmega328P", maxV: 6.0, source: "VCC" },
  // RP2040 datasheet 5.5.3.1, Table 622: IOVDD -0.5 V to 3.63 V. The Pico's
  // 3V3 rail is IOVDD.
  raspberry_pi_pico: { pin: "3v3", chip: "RP2040", maxV: 3.63, source: "IOVDD" },
  // iCE40 UltraPlus Family Data Sheet, Absolute Maximum Ratings: VCCIO -0.5 V to 3.60 V. The UPduino's 3.3 V
  // pin feeds the I/O banks.
  upduino: { pin: "3v3", chip: "iCE40UP5K", maxV: 3.6, source: "VCCIO" },
  // nRF51822 Product Specification v2.0, chapter 6, Table 16: VDD -0.3 V to
  // +3.9 V. The micro:bit V1's 3V pad is the nRF51822's VDD rail (+V_TGT).
  microbit: { pin: "3v", chip: "nRF51822", maxV: 3.9, source: "VDD" },
};

/** The supply_overvoltage message, shared with the core's records (core/failures.ts). */
export function mcuSupplyOvervoltageMessage(
  componentId: string,
  rating: { pin: string; chip: string; maxV: number; source: string },
  v: number,
): string {
  return (
    `${componentId}.${rating.pin} reached ${v.toFixed(2)} V, past the ${rating.chip}'s ${rating.maxV.toFixed(rating.maxV % 1 === 0 ? 1 : 2)} V absolute maximum ${rating.source}. ` +
    "A real chip can be damaged at this voltage; the simulator keeps running it and does not model how it would fail."
  );
}

// S18b — see hcsr04MaxStepH()'s doc comment: a hard cap on outer step size,
// comfortably under the fixed 250 µs TRIG-fall-to-ECHO-rise delay, applied
// whenever the circuit contains an hcsr04.
const HCSR04_MAX_STEP_H = 100e-6;

// S18b — micro:bit devolt pin id ("p0".."p16", Feature 3 breakout set) -> the
// fork's own sim pin id ("pin0".."pin16"), scoped down to what the hcsr04
// ECHO bridge needs. Mirrors the eventual MicrobitHost EDGE_PINS map (Feature
// 3, a later agent's scope) but is intentionally its own small table here
// rather than importing/depending on MicrobitHost.tsx (out of this wave's
// scope) — keep in sync if that map's naming ever changes.
const MICROBIT_EDGE_PIN_TO_SIM: Record<string, string> = {
  p0: "pin0", p1: "pin1", p2: "pin2",
  p8: "pin8", p12: "pin12", p13: "pin13", p14: "pin14", p15: "pin15", p16: "pin16",
};

// Combinational IC kinds (their icState carries delay keys, and the 74HC14's
// Schmitt hysteresis levels).
export const COMBINATIONAL_IC_KINDS = new Set<string>([
  "74ls00", "74ls04", "74ls08", "74ls32", "74ls86", "74ls157", "74ls153", "74ls283",
  "74ls245", "74hc14", "74hc138", "74ls47",
  // HC: the 74HC logic family and the 7402 quad NOR.
  "74ls02", "74hc00", "74hc02", "74hc04", "74hc08", "74hc32", "74hc86", "74hc283",
]);

// Combinational kinds deliberately judged NOT provable as a single RC pole
// (_outputSagPole). Empty today: every entry must carry the reason its output
// stage or input stamping breaks the pole proof.
export const RC_OUTPUT_EXCLUDED_COMBINATIONAL = new Set<string>([]);

// Digital ICs whose stamps drive an output only as R_out to a supply pin
// (_stampDigitalOutput) and write an input only while it is open, so a
// connected input of theirs carries no current (_outputSagPole). Written out
// by hand, not spread from COMBINATIONAL_IC_KINDS: membership is a decision
// about a kind's stamps, and output-sag-capacitive-edge.test fails until
// every combinational kind appears here or in
// RC_OUTPUT_EXCLUDED_COMBINATIONAL.
export const RC_OUTPUT_IC_KINDS = new Set<string>([
  "74ls00", "74ls04", "74ls08", "74ls32", "74ls86", "74ls157", "74ls153", "74ls283",
  "74ls245", "74hc14", "74hc138", "74ls47",
  // HC: the 74HC logic family and the 7402 quad NOR.
  "74ls02", "74hc00", "74hc02", "74hc04", "74hc08", "74hc32", "74hc86", "74hc283",
  "74ls161", "74ls173", "74ls189", "74hc595", "74hc165", "74hc74",
  "cd4017", "cd4511", "cd4060", "28c16", "28c256",
]);
const HIGH_Z_INPUT_FUNCTIONS = new Set<string>(["input", "clock", "reset", "enable", "load"]);

const IC_STATE_KINDS = new Set<string>([
  ...COMBINATIONAL_IC_KINDS,
  "74ls161", "74ls173", "74ls189", "74hc595", "74hc165",
  // 74HC14 icState carries per-input Schmitt hysteresis level in addition to delay keys.
  // W2.2 sequential ICs:
  "74hc74",  // dual D flip-flop — edge clock + async pre/clr state per FF
  "cd4017",  // decade counter — count + lastClk
  "cd4511",  // BCD latch/decoder — latchedBcd + lastLE
  "cd4060",  // 14-stage ripple counter with oscillator — count + lastClk (oscillator uses cap companion)
  // W4.1 op-amp ICs: icState stores the dominant-pole voltage, last input
  // differential, signed output current, and committed current-limit regime.
  // Keeping all analogue memory here makes save/restore and load-by-ID exact.
  "lm358",
  "mcp6002",
  "lm386",
  // W4.2 — LM393 comparator: icState stores committed output state per unit.
  // out1/out2: 1 = released (hi-Z), 0 = sinking (low). NaN → released (first step).
  "lm393",
  // W5.1 — linear regulators: icState stores committed regime (0=REG, 1=DROPOUT, 2=CC).
  // NaN on first step → initial regime is derived from headroom in regulatorRegime().
  "linear_reg",
  "lm317",
  // W6.2 — ULN2003/ULN2803 Darlington sink arrays: icState stores the committed
  // logic state for each input channel (in1..in7 for 2003, in1..in8 for 2803).
  // 1 = input HIGH (output sinks), 0 = input LOW (output hi-Z). NaN → LOW first step.
  "uln2003",
  "uln2803",
  // W6.2 — buzzer (active/passive): icState tracks last-sign and crossing-timestamp
  // for the passive frequency estimator. Active buzzer needs only sounding threshold.
  // Speaker tracks peak-to-peak variation over a short window.
  "buzzer",
  "speaker",
  // W6.3 — H-bridge motor drivers: icState stores committed output drive state
  // (1=HIGH, 0=LOW, -1=HIZ) for each output pin and the committed VM voltage.
  // First-step sentinel: all outputs absent from icState → stamp reads -1 (HIZ).
  "l293d",
  "tb6612",
  // W8.1 — MAX7219: icState stores the 16-bit shift register, bit counter,
  // all 8 digit/row registers, decode-mode, intensity, scan-limit, shutdown,
  // display-test, and the last committed CLK/DIN/CS levels for edge detection.
  "max7219",
  // Wave A6 — committed-regime device families (devices/model-families.ts):
  // scr/triac latch their conduction regime, opto_npn carries the committed
  // LED current its lagged photo drive reads, analog_switch latches the
  // committed control level. All are stamp-consulted regime state, so they
  // live in icState for snapshot/rollback and load-by-ID carry.
  "scr",
  "triac",
  "opto_npn",
  "analog_switch",
]);

/**
 * Packages whose every stamp (transient, DC and AC) returns early while
 * _icPowerInfo reads them unpowered, so they conduct between their pins only
 * while powered. Other supplied parts stay out because they can conduct
 * unpowered (an op-amp clamps its output to its V- pin, an H-bridge keeps
 * its freewheel diodes, an MCU board is a source), so they always join the
 * supply-return union (_compileIsolatedSectionAnchors).
 */
const SUPPLY_GATED_KINDS = new Set<string>([
  "ne555",
  ...COMBINATIONAL_IC_KINDS,
  "74ls161", "74ls173", "74ls189", "74hc595", "74hc165", "74hc74",
  "cd4017", "cd4511", "cd4060", "28c16", "28c256",
  "hd44780", "max7219", "lm393", "ssd1306", "bmp280", "dht",
]);

/** A supply-gated part's power reading across one solve's Newton iterates. */
interface PowerReadings {
  /** The reading at the first iterate, the solve's starting state. */
  first: boolean;
  powered: boolean;
  flips: number;
}

/** Component kinds that can mutate accepted analogue/device state post-solve. */
const STATE_UPDATE_KINDS = new Set<string>([
  "battery_pack", "bench_psu", "buzzer", "capacitor", "dc_motor",
  "dcdc_converter", "hcsr04", "inductor", "l293d", "linear_reg", "lm317",
  "lm358", "lm386", "lm393", "mcp6002", "nmos", "pmos", "relay", "servo",
  "speaker", "stepper", "tb6612", "thermistor", "uln2003", "uln2803",
]);

/** Component kinds whose switch cases can publish or mutate digital state. */
const DIGITAL_UPDATE_KINDS = new Set<string>([
  "28c16", "28c256", "74hc138", "74hc14", "74hc165", "74hc595", "74hc74",
  "74ls00", "74ls04", "74ls08", "74ls153", "74ls157", "74ls161", "74ls173", "74ls189",
  "74ls245", "74ls283", "74ls32", "74ls47", "74ls86", "cd4017", "cd4060",
  "cd4511", "clock", "clock_gen", "hd44780", "l293d", "lm393", "max7219",
  "74ls02", "74hc00", "74hc02", "74hc04", "74hc08", "74hc32", "74hc86", "74hc283",
  "ne555", "pulse_gen", "pulse_source", "tb6612", "uln2003", "uln2803",
]);

/** Board pins its own supply holds, whatever its program does. */
const BOARD_SUPPLY_PINS = new Set<string>(["5v", "3v3", "vin", "vbus", "vsys", "io_ref", "aref"]);

/** Parts whose outputs follow what they latched in the solve before. Gates have a delay of their own instead. */
const LATCHING_KINDS = new Set<string>([
  "74ls161", "74ls173", "74ls189", "74hc595", "74hc165", "74hc74", "cd4017", "cd4511", "cd4060",
  "lm393", "uln2003", "uln2803", "l293d", "tb6612", "analog_switch",
]);

/**
 * A chip passes an edge on in one solve, or two if its own output clears it. One that latches in more than this many
 * running is in a loop with itself, as a comparator with feedback is, and shorter solves would not settle it.
 */
const LATCHES_RUNNING = 3;

/** Parts whose model answers a board's own I2C bus, and puts nothing on the wires of it. */
const BUS_TARGET_KINDS = new Set<string>(["ssd1306", "bmp280"]);

/** What a step that no board can take back records. */
const NO_EDGES = new Map<string, EdgeWindow>();
const NO_DRIVES = new Map<string, ReadonlyMap<string, PinDriveState>>();

/** Catalog pin functions of a supply rail, and of what a part drives. */
const SUPPLY_FUNCTIONS = new Set<string>(["vcc", "gnd", "supply_pos", "supply_neg"]);
const DRIVING_FUNCTIONS = new Set<string>(["output", "open_collector", "tri_state", "io", "analog_out"]);
/** Parts whose output is a rail. */
const REGULATOR_KINDS = new Set<string>(["linear_reg", "lm317", "dcdc_converter"]);

/** Components whose output follows a waveform of its own. */
const WAVEFORM_KINDS = new Set<string>(["signal_gen", "clock", "clock_gen", "pulse_gen", "pulse_source"]);

/** Components that participate in the latched failure/damage pass. */
const PASSIVE_FAILURE_UPDATE_KINDS = new Set<string>([
  "28c16", "bicolor_led", "fuse", "led", "potentiometer", "ptc_fuse",
  "resistor", "resistor_array", "resistor_array_sip", "rgb_led", "trimmer", "uln2003",
]);

/**
 * Entire stamps that are invariant between load/failure-topology changes.
 * Source waveforms, companion models, nonlinear devices, thermal resistances,
 * and digitally switched output stages remain dynamic overlays.
 */
const STATIC_IDEAL_SOURCE_KINDS = new Set<string>([
  "voltage_source", "clock", "clock_gen", "pulse_source", "pulse_gen",
]);

const FULL_STATIC_STAMP_KINDS = new Set<string>([
  "resistor", "switch", "push_button", "spdt_switch", "push_dpdt",
  "dip_switch", "potentiometer", "trimmer", "ldr", "resistor_array", "resistor_array_sip",
  "ferrite_bead",
]);

// Explicit identity resolution depends only on (kind, catalogUid), so it is
// safe to share across engines and mutable authored params. Identity-less
// legacy resolution still runs live because its result can depend on params.
// The cache additionally keys on the injected part-library generation:
// setPartLibrary() changes what a (kind, catalogUid) pair resolves to, so a
// stale generation must drop every memoized identity or a host injecting
// after first use would keep resolving against the bundled defaults.
const explicitCatalogPartCache = new Map<string, PartDefinition | undefined>();
let explicitCatalogPartCacheVersion = getPartLibraryVersion();

// Per-component memo of an explicit (catalogUid) resolution, checked against
// the component's kind and uid so an in-place edit still re-resolves. Saves
// the composite key string partFor otherwise builds on every stamp.
const explicitPartByComponent = new WeakMap<SimComponent, {
  version: number;
  kind: string;
  uid: string;
  part: PartDefinition | undefined;
}>();

function partFor(comp: SimComponent): PartDefinition | undefined {
  const libraryVersion = getPartLibraryVersion();
  if (comp.catalogUid) {
    const hit = explicitPartByComponent.get(comp);
    if (hit && hit.version === libraryVersion && hit.kind === comp.kind && hit.uid === comp.catalogUid) {
      return hit.part;
    }
  }
  if (libraryVersion !== explicitCatalogPartCacheVersion) {
    explicitCatalogPartCache.clear();
    explicitCatalogPartCacheVersion = libraryVersion;
  }
  const cacheKey = comp.catalogUid ? `${comp.kind}\0${comp.catalogUid}` : null;
  if (cacheKey && explicitCatalogPartCache.has(cacheKey)) {
    const cached = explicitCatalogPartCache.get(cacheKey);
    explicitPartByComponent.set(comp, { version: libraryVersion, kind: comp.kind, uid: comp.catalogUid!, part: cached });
    return cached;
  }
  const part = resolveCatalogPart({
    kind: comp.kind as ComponentKind,
    params: comp.params,
    catalogUid: comp.catalogUid,
  }) ?? undefined;
  if (cacheKey) explicitCatalogPartCache.set(cacheKey, part);
  return part;
}

/**
 * Apply exact catalog defaults without overwriting authored instance values.
 * This keeps older identified saves on the current declared model when a new
 * optional physics parameter (ESR, DCR, Early voltage, gate capacitance) did
 * not exist in their serialized params yet. Stale/kind-mismatched identities
 * resolve to no part and therefore retain the explicit generic fallback.
 */
function modelParam(
  comp: SimComponent,
  key: string,
  fallback: number | string,
): number | string {
  if (comp.params[key] !== undefined) return comp.params[key]!;
  if (!comp.catalogUid) return fallback;
  const exactPart = partFor(comp);
  if (!exactPart || exactPart.uid !== comp.catalogUid) return fallback;
  return exactPart.default_params?.[key] ?? fallback;
}

// Exported for compile/ics.ts (core/README.md's W1c "IC blob" FLOATING_INPUT
// rule — reused, never re-derived).
export const FLOATING_INPUT_FUNCTIONS = new Set<string>([
  "input", "clock", "reset", "enable", "load", "io", "tri_state",
]);

export interface LogicThresholds {
  vil: number;
  vih: number;
}

// Exported as the DeviceContext.icPowerInfo return type; the helper itself
// stays private because the unmigrated digital IC switch cases share it.
export interface IcPowerInfo {
  powered: boolean;
  vccPin: string | null;
  gndPin: string | null;
  vcc: number;
  gnd: number;
  vSupply: number;
  specs?: ElectricalSpecs;
  thresholds: LogicThresholds;
  outputResistance: number;
  propagationDelay: number;
}

// A RAM's power-on preload (`params.contents`, src/circuit/types.ts RAM_KINDS;
// coordinator ruling 2026-11-13). The decoded words ride in the chip's own
// icState as `preload0..`, written once at load: the model then needs no
// lookup, snapshot and rollback copy them with the live words, and load()
// tells a reload onto the same contents (carry the live words) from one onto
// other contents (start from them) without trusting the old circuit object,
// which a host may have edited in place. A chip with no contents has no such
// slot, so its state is exactly what it was before the field existed.
const RAM_PRELOAD_SLOT = "preload";

/** RAMUPD: a 74ls189's word keys in icState, built once so a take allocates no key strings. */
const RAM_WORD_KEYS = Array.from({ length: 16 }, (_, a) => `mem${a}`);

/** A RAM's state as it powers up: the kind's defaults, with the preload (when it has one) in the live words and in the preload slots. */
function ramPowerOnState(kind: RamKind, preload: readonly number[] | null): Record<string, number> {
  const st = defaultIcState(kind);
  preload?.forEach((word, i) => {
    st[`mem${i}`] = word;
    st[`${RAM_PRELOAD_SLOT}${i}`] = word;
  });
  return st;
}

/** Whether `st` was loaded from `preload` (null: from no contents). */
function ramStateHoldsPreload(st: Readonly<Record<string, number>>, preload: readonly number[] | null): boolean {
  if (!preload) return st[`${RAM_PRELOAD_SLOT}0`] === undefined;
  return preload.every((word, i) => st[`${RAM_PRELOAD_SLOT}${i}`] === word);
}

/**
 * Supply voltage below which a digital chip forgets its state, by the start
 * of its kind. Assumptions: the catalog's data sheets give an operating
 * minimum, not the level at which a latch lets go, which is well below it.
 * From there up to the operating minimum the chip drives nothing but still
 * remembers, so a 5 V rail that a motor pulls to 4 V wipes no registers.
 */
const FORGET_LEVELS_V: readonly (readonly [kindPrefix: string, volts: number])[] = [
  ["74ls", 2.5],
  ["74hc", 1.0],
  ["cd4", 1.5],
  ["ne555", 2.5],
  ["hd44780", 1.5],
  ["max7219", 2.0],
];

/**
 * What a digital chip's state becomes when it loses power: what it powers up
 * with (for a RAM, its preload), or null when it already holds that. The
 * input levels it last saw (`last...`) stay, so a clock that is high when
 * power returns is not taken for a rising edge.
 */
function icStateAfterPowerLoss(kind: string, st: Readonly<Record<string, number>>): Record<string, number> | null {
  const next = defaultIcState(kind);
  for (const [key, value] of Object.entries(st)) {
    if (key.startsWith("last")) next[key] = value;
    if (key.startsWith(RAM_PRELOAD_SLOT)) {
      next[key] = value;
      next[`mem${key.slice(RAM_PRELOAD_SLOT.length)}`] = value;
    }
  }
  const same = Object.keys(st).length === Object.keys(next).length
    && Object.entries(next).every(([key, value]) => Object.is(st[key], value));
  return same ? null : next;
}

// Exported for migrated device modules that fall back to per-kind defaults
// (devices/amps-regulators.ts); the table stays whole here because load()'s
// icState carry-forward and the unmigrated digital IC cases read it too.
export function defaultIcState(kind: string): Record<string, number> {
  switch (kind) {
    case "74ls161": return { count: 0, lastClk: 0 };
    case "74ls173": return { q1: 0, q2: 0, q3: 0, q4: 0, lastClk: 0 };
    case "74ls189": return { ...Object.fromEntries(Array.from({ length: 16 }, (_, i) => [`mem${i}`, 0xf])), lastWE: 1 };
    case "74hc595": return { shift: 0, latch: 0, lastSRCLK: 0, lastRCLK: 0 };
    case "74hc165": return { shift: 0, lastClk: 0, lastLoad: 0 };
    // W2.2 sequential ICs
    case "74hc74":
      // Per flip-flop: q/qn (committed outputs) and lastClk for edge detection.
      // q1n/q2n stored explicitly so the both-PRE-and-CLR-low case (Q=Q_n=HIGH)
      // is represented correctly rather than computed as !q.
      return { q1: 0, q1n: 1, lastClk1: 0, q2: 0, q2n: 1, lastClk2: 0 };
    case "cd4017":
      return { count: 0, lastClk: 0 };
    case "cd4511":
      // latchedBcd: the BCD value held by the latch register.
      // lastLE: previous latch-enable level for edge detection.
      return { latchedBcd: 0, lastLE: 0 };
    case "cd4060":
      // count: 14-bit ripple counter value.
      // lastClk: committed level of CLK/RS (pin 11) — used for falling-edge detection.
      // inv1Out: committed output of inverter stage 1; drives RTC (pin 10) = NOT(RS).
      // inv2Out: committed output of inverter stage 2; drives CTC (pin 9) = in-phase with RS.
      // Internal stages with no external pins: Q1-Q3, Q11.
      return { count: 0, lastClk: 0, inv1Out: 0, inv2Out: 0 };
    // W4.1 op-amps: committed output voltage for each unit, used by the stamp to
    // decide the saturation regime without consulting xGuess (which oscillates).
    // Op-amp saturation regime, committed once per step (see opAmpRegime).
    // uN is the dominant-pole internal voltage, dN the accepted input
    // differential, limitN the output regime (-1 source / 0 voltage / +1 sink),
    // and iN the signed MNA branch current. All live in icState so adaptive-step
    // rollback and load-by-ID state carry include the complete analogue memory.
    case "lm358":
    case "mcp6002":
      return {
        reg1: 0, d1: NaN, u1: NaN, limit1: 0, i1: 0,
        reg2: 0, d2: NaN, u2: NaN, limit2: 0, i2: 0,
        supplyV: 0,
      };
    case "lm386":
      return { reg1: 0, d1: NaN, u1: NaN, limit1: 0, i1: 0, supplyV: 0 };
    // W4.2 — LM393 comparator: committed output state per unit.
    // NaN means "uninitialized"; treated as released (hi-Z) until first commit.
    case "lm393":
      return { out1: NaN, out2: NaN };
    // W5.1 — linear regulators: committed regime 0=REG 1=DROPOUT 2=CC.
    // NaN is the initial sentinel; regulatorRegime() picks the starting regime
    // from input conditions on the first step.
    case "linear_reg":
    case "lm317":
      return { reg: NaN };
    // W6.2 — ULN2003 (7-channel): committed input state per channel.
    // in1..in7: 1 = sinking (input HIGH), 0 = hi-Z (input LOW). NaN → 0 first step.
    // No GND-valid flag in icState; checked live from _isOpenPin(comp.id, "gnd").
    case "uln2003":
      return { in1: NaN, in2: NaN, in3: NaN, in4: NaN, in5: NaN, in6: NaN, in7: NaN };
    // W6.2 — ULN2803 (8-channel): same pattern, one extra channel.
    case "uln2803":
      return { in1: NaN, in2: NaN, in3: NaN, in4: NaN, in5: NaN, in6: NaN, in7: NaN, in8: NaN };
    // W6.2 — buzzer: the passive buzzer's tone detector (see buzzerModel).
    //   lastSign: side of the Schmitt band last seen (1 or -1; NaN = uninitialised).
    //   lastCrossT / prevCrossT: simTime of the last two crossings (a full period).
    //   envHi / envLo: envelope of the terminal voltage (NaN until the first sample).
    //   detectedHz: estimated frequency from last period (0 = DC or silent).
    // Active buzzers use none of these but share the same state slot.
    case "buzzer":
      return { lastSign: NaN, lastCrossT: NaN, prevCrossT: NaN, envHi: NaN, envLo: NaN, detectedHz: 0 };
    // W6.2 — speaker: tracks peak and trough of terminal voltage over a short window.
    //   vPeak: running maximum terminal voltage in the window.
    //   vTrough: running minimum terminal voltage in the window.
    //   windowStart: simTime when the current peak-to-peak window started.
    //   peakToPeak: last committed peak-to-peak amplitude (V).
    case "speaker":
      return { vPeak: NaN, vTrough: NaN, windowStart: NaN, peakToPeak: 0 };
    // W6.3 — L293D: committed drive state per output (1=HIGH, 0=LOW, -1=HIZ).
    // All outputs start as HIZ (safe: no current flows on first step before
    // enable/input pins are resolved). vm is the committed motor rail voltage.
    case "l293d":
      return { out1: -1, out2: -1, out3: -1, out4: -1, vm: 0 };
    // W6.3 — TB6612: same committed-state pattern for 4 outputs (ao1/ao2/bo1/bo2).
    case "tb6612":
      return { ao1: -1, ao2: -1, bo1: -1, bo2: -1, vm: 0 };
    // W8.1 — MAX7219: power-on defaults from datasheet (all registers reset to 0).
    // CS idles HIGH, so lastCS=1. shutdown=0 means display is off at power-on
    // (chip is in shutdown mode until the user sends register 0x0C = 0x01).
    case "max7219":
      return {
        shift: 0, bits: 0,
        dig0: 0, dig1: 0, dig2: 0, dig3: 0, dig4: 0, dig5: 0, dig6: 0, dig7: 0,
        decodeMode: 0, intensity: 0, scanLimit: 0, shutdown: 0, displayTest: 0,
        lastCLK: 0, lastDIN: 0, lastCS: 1,
      };
    // Wave A6 — SCR: committed conduction regime. 0 = blocking (leak only),
    // 1 = conducting (vtm + ron branch). Gate triggering and holding-current
    // dropout are decided post-solve in the device's commitState.
    case "scr":
      return { on: 0 };
    // Wave A6 — triac: same latch plus the committed conduction polarity
    // (pol, +1/-1 in the mt1->mt2 current sense), frozen at trigger time so
    // the stamped on-state branch cannot flip inside a Newton solve.
    case "triac":
      return { on: 0, pol: 1 };
    // Wave A6 — optocoupler: committed LED forward current from the last
    // accepted solve; the output-side photo drive reads it one step lagged.
    // The slot is named i1 deliberately: adaptive-step's icStateTolerance
    // maps i1 to the branch-current tolerance, so coarse/refined trials
    // compare it as the continuous ampere quantity it is instead of the
    // exact-match regime rule (which would reject every checked step).
    case "opto_npn":
      return { i1: 0 };
    // Wave A6 — analog switch (transmission gate): committed control logic
    // level. 1 = on (ron), 0 = off (roff); hysteresis decided post-solve.
    case "analog_switch":
      return { on: 0 };
    default: return {};
  }
}

// Exported for compile/ics.ts (core/README.md's W1c IC params — reused,
// never re-derived).
export function specsForComponent(comp: SimComponent): ElectricalSpecs | undefined {
  return partFor(comp)?.electrical_specs ?? undefined;
}

/** Logic families of the digital ICs whose inputs read through the engine's IC logic paths. */
const UNDRIVEN_INPUT_FAMILIES = new Set(["LS-TTL", "HC-CMOS", "CMOS-4000", "CMOS-EEPROM"]);
/** Catalog pin functions that only ever sense their net (never "io" or "tri_state"). */
const UNDRIVEN_INPUT_FUNCTIONS = new Set(["input", "clock", "reset", "enable", "load"]);

/**
 * The catalog logic family when `pinId` of `comp` is a digital IC's logic
 * input, one that can never drive its net; else null. The predicate
 * open-pins.ts's undriven-net rule runs on, shared with compile/topology.ts.
 */
export function undrivenInputFamily(comp: SimComponent, pinId: string): string | null {
  const family = specsForComponent(comp)?.logic_family;
  if (!family || !UNDRIVEN_INPUT_FAMILIES.has(family)) return null;
  const fn = partFor(comp)?.pin_layout.find((p) => p.id === pinId)?.function;
  if (fn != null) return UNDRIVEN_INPUT_FUNCTIONS.has(fn) ? family : null;
  const role = icPinMap(comp.kind).find((p) => p.id === pinId)?.role;
  return role === "input" || role === "clock" || role === "control" ? family : null;
}

// Exported for devices/amps-regulators.ts (the op-amp stamps); stays here
// because the engine's _thermalDissipationW analog-ic branch reads the same
// catalog quiescent draw for package heating.
export function analogIcQuiescentCurrent(comp: SimComponent): number {
  const value = Number(specsForComponent(comp)?.quiescent_current_a ?? 0);
  return Number.isFinite(value) ? Math.max(0, value) : 0;
}

// Exported for compile/ics.ts (core/README.md's W1c IC pin table — reused,
// never re-derived).
export function supplyPinsForComponent(comp: SimComponent): { vccPin: string | null; gndPin: string | null } {
  const part = partFor(comp);
  const vccPin = part?.pin_layout.find((p) => p.function === "vcc" || p.id === "vcc")?.id
    ?? (comp.kind === "ne555" ? "8" : null);
  const gndPin = part?.pin_layout.find((p) => p.function === "gnd" || p.id === "gnd")?.id
    ?? (comp.kind === "ne555" ? "1" : null);
  return { vccPin, gndPin };
}

// The body of `_thermalProfile` below, without its per-component cache.
// Exported for compile/leds.ts (core/README.md's LEDs point 3: the compiler
// declines a plain `led` whose `catalogUid` this function accepts, until
// W1g ports self-heating) and for W1g, which needs the same uncached lookup
// for its own held-temperature state. A pure function of `comp.catalogUid`
// and `comp.kind` (through `partFor`'s identity check) — `_thermalProfile`
// now only adds the cache around it, so this is a pure refactor with no
// behavior change for classic (the eepromImageBytes precedent).
export function thermalProfileForComponent(comp: SimComponent): ThermalDeviceProfile | undefined {
  if (!comp.catalogUid) return undefined;
  // Thermal identity must pass the same UID/kind validation as electrical
  // identity. A stale or kind-mismatched UID must not lend another package's
  // temperature/shutdown behavior to a custom component.
  if (!partFor(comp)) return undefined;
  const resolved = resolveThermalProfile({ catalogUid: comp.catalogUid });
  return resolved.source === "exact-catalog-uid" ? resolved.profile : undefined;
}

export interface BatteryModelResolution {
  profile: BatteryPhysicsProfile;
  nominalVoltageScale: number;
  referenceInternalResistanceOhm: number | undefined;
}

// The body of `_batteryModel` below, without its per-component cache.
// Exported for compile/sources.ts (core/README.md's Battery record: the
// compiler reads the model classic itself builds, never a re-derived one)
// and called by `_batteryModel`, so a change here changes both. A pure
// function of `comp` (identity through `partFor`, then `comp.params`).
export function batteryModelForComponent(comp: SimComponent): BatteryModelResolution {
  // Only an explicit identity may contribute catalog defaults. Identity-less
  // legacy/custom sources stay generic and preserve their authored ideality.
  const defaults = comp.catalogUid ? partFor(comp)?.default_params : undefined;
  const configuredVoltage = Math.max(
    0,
    Number(comp.params.voltage ?? defaults?.voltage ?? 5),
  );
  const rawResistance = comp.params.rInternal ?? defaults?.rInternal;
  const configuredResistance = rawResistance === undefined
    ? undefined
    : Math.max(0, Number(rawResistance));
  const resolution = resolveBatteryProfile({
    // Missing identity intentionally stays generic; never infer chemistry
    // from kind or catalog ordering for a legacy/custom source.
    catalogUid: comp.catalogUid,
    fallbackNominalVoltageV: configuredVoltage,
    fallbackCapacityAh: Number(comp.params.capacityAh ?? 1),
    fallbackFreshInternalResistanceOhm: configuredResistance ?? 0,
  });
  const capacityAh = Math.max(
    1e-12,
    Number(comp.params.capacityAh ?? resolution.profile.referenceCapacityAh),
  );
  const profile = capacityAh === resolution.profile.referenceCapacityAh
    ? resolution.profile
    : { ...resolution.profile, referenceCapacityAh: capacityAh };
  return {
    profile,
    nominalVoltageScale: profile.nominalVoltageV > 0
      ? configuredVoltage / profile.nominalVoltageV
      : 1,
    referenceInternalResistanceOhm: configuredResistance,
  };
}

// The authored initial charge, before `createBatteryState` clamps it (a NaN
// stays NaN here and becomes 0 there). The first line of
// `_batteryOperatingPoint`, exported for the same compiler.
export function authoredBatteryCharge(comp: SimComponent): number {
  return Math.max(0, Math.min(1, Number(comp.params.charge ?? 1)));
}

// The operating-point call of `_batteryOperatingPoint` below, exported for the
// same compiler (which needs the load's `modelTemperatureC` and
// `temperatureWasClamped`, constant per load).
export function batteryOperatingPointFor(
  model: BatteryModelResolution,
  soc: number,
  ambientTemperatureC: number,
) {
  return batteryOperatingPoint(model.profile, {
    soc,
    ambientTemperatureC,
    referenceInternalResistanceOhm: model.referenceInternalResistanceOhm,
  });
}

export function thresholdsFor(specs: ElectricalSpecs | undefined, vSupply: number): LogicThresholds {
  const family = specs?.logic_family ?? "";
  // HC-CMOS and CMOS-4000 both use 30%/70% supply-ratioed thresholds.
  // CMOS-4000 parts accept Vcc 3-15 V; the same formula applies across the
  // full range because the datasheet specifies thresholds as Vcc fractions.
  if (family.includes("HC-CMOS") || family.includes("CMOS-4000")) {
    return { vil: Math.max(0.2, 0.3 * vSupply), vih: Math.max(0.4, 0.7 * vSupply) };
  }
  if (specs?.v_input) {
    return {
      vil: specs.v_input.v_il_max ?? Math.max(0.8, 0.3 * vSupply),
      vih: specs.v_input.v_ih_min ?? Math.max(2.0, 0.6 * vSupply),
    };
  }
  return { vil: Math.max(0.8, 0.3 * vSupply), vih: Math.max(2.0, 0.6 * vSupply) };
}

// Exported for compile/ics.ts (core/README.md's W1c IC param 12, `delay` —
// reused, never re-derived).
export function propagationDelayForComponent(comp: SimComponent): number {
  // Prefer the catalog-declared value so individual parts can override the
  // family default without touching engine code.  Fall back to prefix map
  // for parts that carry no prop_delay_ns (all legacy parts as of this wave).
  const catalogDelay = partFor(comp)?.electrical_specs?.prop_delay_ns;
  if (catalogDelay != null && catalogDelay > 0) return catalogDelay * 1e-9;
  if (comp.kind.startsWith("74ls")) return 20e-9;
  if (comp.kind.startsWith("74hc")) return 15e-9;
  return 0;
}

function hash32(input: string): number {
  let h = 0x811c9dc5;
  for (let i = 0; i < input.length; i++) {
    h ^= input.charCodeAt(i);
    h = Math.imul(h, 0x01000193) >>> 0;
  }
  return h >>> 0;
}

/**
 * LDR (photoresistor) resistance as a function of ambient light.
 * Pure-extracted (zero behavior change) from the "ldr" stamp/current
 * handlers (now in devices/passives.ts) so apps/sim/lib/inspector/
 * sensor-live.ts can reuse the exact same formula for the Inspector's live
 * resistance readout without duplicating it.
 */
export function ldrResistance(
  rDark: number,
  rLight: number,
  lux: number,
  r10 = 15_000,
  gamma = 0.7,
): number {
  if (lux <= 0) return rDark;
  const resistance = r10 * Math.pow(Math.max(lux, 1e-6) / 10, -Math.max(0.01, gamma));
  return Math.max(rLight, Math.min(rDark, resistance));
}

/**
 * NTC thermistor resistance (beta equation) as a function of ambient
 * temperature. Pure-extracted (zero behavior change) from the "thermistor"
 * stamp/current handlers (now in devices/passives.ts) — see ldrResistance
 * above for why.
 */
export function thermistorResistance(rNominal: number, beta: number, tempC: number): number {
  const T = tempC + 273.15;
  const T0 = 298.15;  // 25 C reference, Kelvin
  return Math.max(1, rNominal * Math.exp(beta * (1 / T - 1 / T0)));
}

export class SimEngine {
  nets: Net[] = [];
  simTime = 0;
  netV: Record<string, number> = {};
  /** Last-step current through each component, keyed by compId (A, pin0→pin1). */
  elementI: Record<string, number> = {};
  /** Digital output level (0 or 1) for clock, gate, DFF, and 555 outputs. */
  digitalState: Record<string, number> = {};
  /** Per-component display state for driven display components (e.g. MAX7219, HD44780). */
  private _displayState: Record<string, DisplayInfo> = {};
  /** Newton diagnostics from the last step — surfaced to the UI for debugging. */
  lastIters = 0;
  lastConverged = true;
  lastSolveUs = 0;
  lastMatrixSize = 0;
  lastMatrixSingular = false;
  lastMatrixIllConditioned = false;
  lastRelativeResidual = 0;
  /** Monotonic diagnostic counter for optimization benchmarks. */
  electricalSolveCount = 0;

  get matrixFactorizationCount(): number {
    return this.mna?.factorizationCount ?? 0;
  }

  get matrixFactorizationReuseCount(): number {
    return this.mna?.factorizationReuseCount ?? 0;
  }

  private nodeIdx!: Map<string, number>; // netId → matrix row (-1 = gnd)
  private vsrcIdx!: Map<string, number>; // compId → extra-var row
  // Wave A6 — `${compId}:${name}` → internal solver-node row. Allocated by
  // _buildMatrix from DeviceModel.internalNodes, inside [0, nodeCount) so
  // node-row machinery (RSHUNT seed, gmin overlay, _vAt, AC seed) covers
  // them, but absent from nodeIdx so no netV/probe path can ever see one.
  private internalNodeIdx: Map<string, number> = new Map();
  private nodeCount = 0;
  // One net row per electrically isolated section, anchored to ground by
  // ISOLATED_SECTION_ANCHOR_G. Recomputed every load; empty for any circuit
  // whose nets all share a path to ground, which keeps those solves
  // bit-identical.
  private _isolatedSectionAnchorRows: readonly number[] = [];
  // Net rows of the supply returns that are neither the circuit's ground nor
  // an anchor: some part joins each to one of those, though perhaps by a path
  // that does not conduct (see _solveHoldingFloatingSupplies). Recomputed
  // every load; empty for a circuit whose supplies share one ground, which
  // keeps those solves bit-identical.
  private _looseReturnRows: readonly number[] = [];
  // The loose returns held through ISOLATED_SECTION_ANCHOR_G, each at the
  // voltage it had when its supply was found floating. Replaced, never
  // mutated, so snapshots share it.
  private _heldReturns: ReadonlyMap<number, number> = new Map();
  // Set by _solveLoadSeed around load()'s seed solves: a loose return found
  // floating there is held even when the solve converges (see _solve).
  private _holdingFloatingAtSeed = false;
  // Supply-gated parts with no supply return (see
  // _compileIsolatedSectionAnchors), read as unpowered. Empty whenever every
  // such part has one, which keeps those solves bit-identical.
  private _noSupplyReturnIds: ReadonlySet<string> = new Set();
  // Each supply-gated part's latest power reading, and how often it changed,
  // over the Newton iterates of a solve that may hold parts unpowered (see
  // _solveHoldingUnholdableOff); null while no solve is watched.
  private _powerReadings: Map<string, PowerReadings> | null = null;
  // Power that _solveHoldingUnholdableOff holds parts at, in place of their readings.
  private _heldPower: ReadonlyMap<string, boolean> | null = null;
  // The _heldPower that _lastX was solved and committed with, for readouts made after it.
  private _lastHeldPower: ReadonlyMap<string, boolean> | null = null;
  // Chips below their FORGET_LEVELS_V in the commit under way (see _losePower).
  private _lostPower: SimComponent[] = [];
  // The iterate the last Newton solve was stamped at.
  private _stampedX: Float64Array | null = null;
  // The supply-gated parts and their supply nodes; compiled by load().
  private _gatedSupplies: { comp: SimComponent; vcc: number; gnd: number }[] = [];
  private _combinationalComponents: SimComponent[] = [];
  // outputKey -> flips of a gate output since the gates were last at rest.
  // Empty most of the time.
  private _gateFlips = new Map<string, number>();
  // Whether any gate output flipped, or waits to, in the last digital pass.
  private _gatesBusy = false;
  private _gateRaceSuspected = false;
  private _freeRunningGates: FreeRunningGates | null = null;
  // Instant the waveform sources are read at, in place of the solve's end.
  private _waveformTimeOverride: number | null = null;
  // While gate loops are judged: the last defined level each input read. An
  // input between its two thresholds keeps it, so one that a capacitor holds
  // at a threshold does not count as switching.
  private _undefinedInputMemory: Map<string, boolean> | null = null;
  // Solves spent on gate loops; diagnostics only.
  private _gateLoopSolves = 0;
  // How each _solveHoldingUnholdableOff call ended; diagnostics only.
  // heldAtFloor counts the accepted ones that held a part whose supply was
  // still low, which only a step at the hosts' floor does.
  private _holdOffCounts = { accepted: 0, probeFailed: 0, partsHold: 0, supplyLow: 0, heldOffFailed: 0, heldAtFloor: 0 };
  // Set for the whole of a step() whose own h is at the hosts' floor
  // (isAtHostFloor), for every solve inside it (a 555's split sub-steps
  // included, whatever their own length), and for a solve that short of an
  // interval taken back for a board (_solvePlacedInterval).
  private _stepAtHostFloor = false;
  // The supply-gated parts whose power reading alternated through a solve at
  // the hosts' floor that the hold procedure could not settle, each with its
  // power-on level (V): a step that ends unconverged latches
  // rail_ic_power_chatter for them (_latchPowerChatter).
  private _powerChatter: Map<string, number> | null = null;
  // While a step() runs: when it started, and each supply-gated part's power
  // reading at that moment (the first iterate of the step's first solve).
  // A 555's split re-solves the step from that moment, then from points
  // inside it, and only the host's step start says whether a part's supply
  // was still low when the step began.
  private _stepStart: { time: number; power: Map<string, boolean> | null } | null = null;
  // Lazily built per _updateDigitalState call; cleared at its entry so every
  // step rebuilds it fresh from the current solved topology.
  private _dispDrivers: Map<number, { compId: string; pin: string }> | null = null;
  private mna!: LinearSystem;
  private _lastX: Float64Array | null = null;
  private _hasTransistors = false;
  // Transistors that can switch each other over; compiled by load().
  private _regenerativeLoops: SimComponent[][] = [];
  // The circuit is on an unstable balance point _settleSwitching found no way
  // off, so later steps do not march again until it has left it.
  private _stuckOnBalance = false;
  // While _settleSwitching or _isUnstableBalance solves: a conductance tying
  // every node (one value per node) to its voltage in x. Null otherwise.
  private _nodeTie: { g: Float64Array; x: Float64Array } | null = null;
  // During a tied step of _settleSwitching: what _combinationalOutputs gives
  // for each powered chip, by component id (see _holdChipsAt). Null otherwise.
  private _heldOutputs: ReadonlyMap<string, Record<string, boolean>> | null = null;
  // During load()'s first solves of a circuit with regenerative loops: the
  // voltage each net's pins had before the load, by net id. Null otherwise.
  private _netVBeforeLoad: Map<string, number> | null = null;
  // The pins' voltages before the last load, if that load found no solution. Null otherwise.
  private _pinVBeforeFailedLoad: Map<string, number> | null = null;
  // What each node is tied to: ground (-1), or its emitter for a base or a
  // collector in a regenerative loop, as a transistor's own capacitances are.
  // Tied to ground, a PNP pair on the positive rail would be driven on, hard,
  // whenever that rail comes up. Compiled by load().
  private _tieReference: Int32Array = new Int32Array(0);
  // ─── Integration method (Wave A2) ────────────────────────────────────────
  // "be" (default) keeps the historical backward-Euler companions and must
  // remain byte-identical to the pre-A2 engine. "trap" opts capacitors and
  // inductors into trapezoidal companions for second-order accuracy.
  private _integrationMethod: "be" | "trap" = "be";
  // Force the NEXT solve(s) to stamp backward Euler even in trap mode.
  // Trapezoidal integration rings across discontinuities because its history
  // carries the pre-jump derivative; one BE step re-anchors the history.
  // Set by load()/coldLoad()/resetFailures(), by the NE555 crossing split
  // (before its post-crossing sub-step), and by markDiscontinuity(). Cleared
  // only after an ACCEPTED step so failed/rejected trials retry with the same
  // method, and snapshotted so worker rollback replays identically.
  private _beNextStep = true;
  /** A board's drives were placed in this step (pin-sync.ts), maybe at its very end: the next starts with backward Euler. */
  private _drivesInStep = false;

  /** Select the transient integration method for capacitors and inductors. */
  setIntegrationMethod(method: "be" | "trap"): void {
    if (method === this._integrationMethod) return;
    this._integrationMethod = method;
    // A method switch changes the difference equation mid-trajectory; treat it
    // as a discontinuity so trap never starts from foreign history.
    this._beNextStep = true;
  }

  /**
   * The caller aligned the previous accepted step onto an event boundary
   * (source waveform edge, scheduled ECHO edge). The next step crosses or
   * departs that discontinuity, so it must integrate with backward Euler.
   */
  markDiscontinuity(): void {
    this._beNextStep = true;
  }

  /** Trap companions apply only in trap mode and away from discontinuities. */
  private _useTrapThisSolve(): boolean {
    return this._integrationMethod === "trap" && !this._beNextStep;
  }

  // ─── DC operating point stamping controls (Wave A3) ─────────────────────
  // All of these are inert at their defaults and are mutated ONLY inside
  // dcOperatingPoint()/_rescueSeedOperatingPoint(), always restored in a
  // finally block. The stamp-side controls are consulted exclusively at
  // stamp time so the static-base capture and the exact-values LU reuse stay
  // coherent: each homotopy rung genuinely changes the stamped matrix/RHS,
  // while the captured base and its signature never see the overlay at all.
  //
  // True-OP stamping: capacitors stamp as opens (declared leakage shunt
  // only; MOSFET gate charge dropped) and inductors as their winding
  // resistance, turning the companion transient solve into a DC solve.
  private _dcSolveMode = false;
  // Gmin homotopy overlay: when > 0, _stampAll adds this conductance from
  // every non-ground node to ground on top of the static RSHUNT base.
  private _homotopyGminG = 0;
  // Source homotopy: when < 1, every INDEPENDENT source magnitude is scaled
  // at stamp time (see _independentSourceMagnitude for the canonical list).
  private _homotopySourceScale = 1;
  // Newton budget for the solve in flight: null means the historical
  // transient cap (50). Raised to DC_OP_NEWTON_MAX_ITER only while the
  // operating-point ladder runs, since `?? 50` is exact at the default.
  private _newtonMaxIterOverride: number | null = null;
  // Set for the seed rescue: see NewtonOpts.stopWhenRepeating.
  private _stopNewtonWhenRepeating = false;
  // Operating-point physical-time hold: OP-owned solves advance no physical
  // time, so while this is set (a) waveform sources sample the OP instant
  // regardless of the solve's companion/pseudo interval (see
  // _waveformSampleTime) and (b) the h-scaled physical integrators — package
  // thermal, failure stress, and the DC_OP_PHYSICAL_TIME_HOLD_KINDS branches
  // of _updateState — hold at their entry values instead of stepping.
  private _dcPhysicalTimeHold = false;
  // Digital hold for homotopy rung solves: rung voltages are physically
  // meaningless waypoints (gmin-loaded nodes, partially driven sources), so
  // _updateDigitalState must not read them — a strong gmin rung sags a HIGH
  // clock line below VIL and the next rung releases it, which would commit a
  // phantom rising edge into counters/latches with simTime frozen. Set only
  // around _homotopyRungConverged's solve; settle and pseudo-transient
  // solves keep digital updates so the accepted point's regime/latch picture
  // reconciles against true-system voltages.
  private _dcDigitalHold = false;
  // Sparse-backend stamp-pattern watermark captured when load() finishes;
  // undefined on backends without pattern state (dense). See load() and
  // dcOperatingPoint for the bit-identity contract it protects.
  private _mnaLoadPatternWatermark: number | undefined;

  private state: ElementState = {
    caps: new Map(),
    capCurrents: new Map(),
    capsI: new Map(),
    indsV: new Map(),
    inds: new Map(),
    mosfetGates: new Map(),
    batteries: new Map(),
    ne555s: new Map(),
    relays: new Map(),
    motors: new Map(),   // W7.1
    servos: new Map(),   // W7.2
    steppers: new Map(), // W7.2
    lcds: new Map(),     // W8.2
    hcsr04: new Map(),   // S18b
    failureStress: new Map(),
    failures: new Map(),
    warnings: new Map(),
    icState: new Map(),
    arduinos: new Map(),
    eeproms: new Map(),
    ptcs: new Map(),
    thermalTemps: new Map(),
    thermalDevices: new Map(),
  };
  private circuit: SimCircuit | null = null;
  /** Immutable for one loaded topology; hot stamping/state paths only read it. */
  private _componentById = new Map<string, SimComponent>();
  private _pinToNetIndex = new Map<string, string>();
  private _pinNodeIndex = new Map<string, number>();
  private _openPinKeys = new Set<string>();
  // _pinNode/_isOpenPin run for every pin of every stamp on every solve;
  // component -> pin maps avoid building a composite string key each time.
  private _pinNodeByComp = new Map<string, Map<string, number>>();
  private _openPinsByComp = new Map<string, Set<string>>();
  /** open-pins.ts: an open pin on a shared floating net -> the pin whose floating key the net reads. */
  private _openFloatKeyByComp = new Map<string, Map<string, readonly [string, string]>>();
  /** open-pins.ts: open CMOS inputs a TTL input on the same undriven net pulls HIGH. */
  private _openPulledHighByComp = new Map<string, Set<string>>();
  private _floatingNoiseCache = new Map<string, Map<string, { bucket: number; n: number }>>();
  private _thermalProfileCache = new Map<string, ThermalDeviceProfile | undefined>();
  private _batteryModelCache = new Map<string, BatteryModelResolution>();
  private _hasNe555 = false;
  private _hasHcsr04 = false;
  private _ne555Components: SimComponent[] = [];
  private _mcuComponents: SimComponent[] = [];
  /** Ideal voltage sources sharing a node pair with another (load-time). */
  private _parallelIdealSourceIds = new Set<string>();
  /** Set when a commit switches a Pico regulator's regime; load() re-solves
   *  its seed so the published operating point is in the committed regime. */
  private _picoRegimeFlipped = false;
  /** bench_psu components, compiled at load (let-go / take-back crossings). */
  private _benchPsuComponents: SimComponent[] = [];
  /** Boards with an MCU supply absolute maximum (MCU_SUPPLY_ABS_MAX). */
  private _supplyRatedComponents: SimComponent[] = [];
  private _stateUpdateComponents: SimComponent[] = [];
  private _digitalUpdateComponents: SimComponent[] = [];
  private _failureUpdateComponents: SimComponent[] = [];
  // Warning keys latched since the host last drained takeNewWarnings(), in
  // latch order. Pruned wherever state.warnings shrinks (rollback, reload,
  // reset) so a host never announces a warning the engine no longer holds.
  private _unannouncedWarnings: string[] = [];
  private _thermalComponents: SimComponent[] = [];
  private _staticIdealSourceIds = new Set<string>();
  private _staticStampComponents: SimComponent[] = [];
  private _dynamicStampComponents: SimComponent[] = [];
  // Wave A4: device-model pointers aligned index-for-index with the bucket
  // (or full component) list each pass iterates. Registration is immutable
  // after devices/index.ts evaluates (duplicates throw) and bucket
  // membership is already frozen per load, so resolving the model per
  // component per pass visit was pure hot-path overhead — the A4 perf
  // review measured the repeated registry lookups on every Newton
  // iteration. Rebuilt in _compileRuntimeMetadata alongside the buckets.
  private _stateUpdateModels: (DeviceModel | undefined)[] = [];
  private _digitalUpdateModels: (DeviceModel | undefined)[] = [];
  private _failureUpdateModels: (DeviceModel | undefined)[] = [];
  private _staticStampModels: (DeviceModel | undefined)[] = [];
  private _dynamicStampModels: (DeviceModel | undefined)[] = [];
  private _elementCurrentModels: (DeviceModel | undefined)[] = [];
  private _staticStampSignature = "";
  // Nodes ideal voltage sources pin to ground (_fixedNodes), rebuilt per load.
  private _fixedNodeSet: Set<number> | null = null;
  // Nodes whose edges the solver finds for the chips on them (_solvedEdgeNodes).
  private _solvedEdgeNodeSet: ReadonlySet<number> | null = null;
  private _combinationalEvalCache = new Map<string, {
    signature: string;
    outputs: Record<string, boolean>;
  }>();
  private _nextDigitalDueTimeCache: number | null = null;
  private _digitalDueCacheDirty = true;
  /**
   * Record StepBreakpoints for takeStepBreakpoints(). Off by default. While
   * on, an NE555 switch also takes an NE555_GUARD_STEP_S backward-Euler
   * sub-step so the state recorded just after the switch is the post-switch
   * solution; that sub-step is the only effect on the numerics, and it does
   * not depend on whether anything reads the breakpoints.
   */
  captureStepBreakpoints = false;
  private _stepBreakpoints: StepBreakpoint[] = [];
  digitalEvaluationCount = 0;
  digitalEvaluationReuseCount = 0;

  // pnjlim limiter state for BJT junctions only. `_vPrevBJT` holds each
  // junction's voltage from the previous Newton iteration — pnjlim's
  // `vOld`. Cleared at the top of every _solve() so iteration 1 falls back
  // to the raw guess (which equals the previous time-step's converged
  // value via xInit), satisfying SPICE's "vOld = previous converged step
  // on iter 1" convention implicitly.
  //
  // Plain diodes/LEDs are intentionally NOT pnjlim-damped: the standalone
  // diode model in this engine is current-driven (typically through a
  // series resistor) and is already well-conditioned. Applying pnjlim to
  // them creates oscillation where Newton would otherwise converge.
  private _vPrevBJT: Map<string, { vBE: number; vBC: number }> = new Map();
  // True when the most recent stamp pass clamped at least one junction via
  // pnjlim. solveNonlinear consults this through limitedThisIteration so a
  // bit-still iterate cannot be accepted while the limiter is still walking
  // a junction's evaluation voltage (the delta-x test alone would report
  // false convergence with, e.g., a base parked volts into forward bias).
  // Reset at the top of every stamp closure in _solve.
  private _junctionLimitedThisIteration = false;
  private _bjtCache: Map<string, { IsT: number; VtNF: number; VtNR: number; vCritBE: number; vCritBC: number }> = new Map();

  // Current-limit regimes are accepted-step state, but limit entry and voltage
  // compliance are algebraic constraints. A switched hard load must not get one
  // accepted ideal-CV overcurrent frame, and a committed CC source whose load
  // is removed must not spend one physical step as an unconstrained ideal
  // current source (I_limit into RSHUNT would be teravolts). During each Newton
  // solve these sets monotonically select CC or its voltage-compliance branch
  // from provisional candidates before any electrical/thermal state is accepted.
  // It is cleared before every solve, so rejected/adaptive trial steps cannot
  // leak active-set choices into a later attempt.
  private _currentLimitComplianceClamps = new Set<string>();
  private _currentLimitCurrentBranchTried = new Set<string>();
  private _currentLimitEntryClamps = new Set<string>();
  private _regulatorHeadroomBranchTried = new Set<string>();
  private _regulatorHeadroomSelections = new Map<string, 0 | 1 | 3>();

  private _regulatorHeadroomRegime(
    key: string,
    acceptedRegime: number,
    headroomGuess: number,
    regulatedVoltage: number,
    dropoutVoltage: number,
  ): 0 | 1 | 3 {
    const accepted: 0 | 1 | 3 = acceptedRegime === 1
      ? 1
      : acceptedRegime === 3
        ? 3
        : 0;
    // Let the accepted branch establish the present topology/rail candidate
    // once before interpreting headroom. This avoids treating the all-zero
    // cold-start vector or a newly-renumbered net as a real brownout.
    if (!this._regulatorHeadroomBranchTried.has(key)) {
      this._regulatorHeadroomBranchTried.add(key);
      return accepted;
    }

    const required: 0 | 1 | 3 = headroomGuess <= Math.max(0, dropoutVoltage)
      ? 3
      : headroomGuess < regulatedVoltage + dropoutVoltage
        ? 1
        : 0;
    const selected = this._regulatorHeadroomSelections.get(key);
    if (selected === undefined) {
      this._regulatorHeadroomSelections.set(key, required);
      return required;
    }

    // After the first present-solve selection, capability can only decrease:
    // REG -> DROPOUT -> OFF. A restoration candidate may initially select REG,
    // then conservatively fall back if loading makes its own input sag.
    const capability = (regime: 0 | 1 | 3): number => regime === 0 ? 2 : regime === 1 ? 1 : 0;
    if (capability(required) < capability(selected)) {
      this._regulatorHeadroomSelections.set(key, required);
      return required;
    }
    return selected;
  }

  private _useCurrentLimitEntryClamp(
    key: string,
    branchCurrentGuess: number,
    currentLimit: number,
  ): boolean {
    if (this._currentLimitEntryClamps.has(key)) return true;
    if (!Number.isFinite(branchCurrentGuess) || !(currentLimit > 0)) return false;
    const tolerance = 1e-12 + 1e-6 * currentLimit;
    if (Math.abs(branchCurrentGuess) > currentLimit + tolerance) {
      this._currentLimitEntryClamps.add(key);
      return true;
    }
    return false;
  }

  private _useCurrentLimitComplianceClamp(
    key: string,
    outputMagnitudeGuess: number,
    complianceMagnitude: number,
    toleranceBelow?: number,
  ): boolean {
    if (this._currentLimitComplianceClamps.has(key)) return true;
    // A newly-entered CC regime inherits the preceding CV solution as xInit.
    // Require one actual current-branch candidate before treating a setpoint
    // voltage as recovery; otherwise every overload would immediately bounce
    // back to CV without ever enforcing its current limit.
    if (!this._currentLimitCurrentBranchTried.has(key)) {
      this._currentLimitCurrentBranchTried.add(key);
      return false;
    }
    if (!Number.isFinite(outputMagnitudeGuess) || !Number.isFinite(complianceMagnitude)) {
      return false;
    }
    const boundedCompliance = Math.max(0, complianceMagnitude);
    const tolerance = toleranceBelow ?? (1e-9 + 1e-6 * Math.max(1, boundedCompliance));
    if (outputMagnitudeGuess >= boundedCompliance - tolerance) {
      this._currentLimitComplianceClamps.add(key);
      return true;
    }
    return false;
  }

  // Resolve ambient lux for an LDR component. The fallback chain is:
  //   circuit.environment (v2+ saves) → comp.params.lux (v1 saves and test
  //   fixtures that feed unmigrated JSON straight into the engine, e.g.
  //   apps/sim/lib/sim/engine/fixture-audit.test.ts) → historical default 100.
  private _envLux(comp: SimComponent): number {
    return Math.max(
      0,
      Number(this.circuit?.environment?.lux ?? comp.params.lux ?? 100),
    );
  }

  // Resolve ambient temperature for a thermistor component. Same fallback
  // chain as _envLux — see comment there.
  private _envTempC(comp: SimComponent): number {
    return Number(this.circuit?.environment?.temperatureC ?? comp.params.tempC ?? 25);
  }

  private _ambientTempC(): number {
    return Number(this.circuit?.environment?.temperatureC ?? NOMINAL_TEMP_C);
  }

  private _junctionVt(): number {
    return thermalVoltage(this._ambientTempC());
  }

  private _junctionVf(vfAt25C: number): number {
    return junctionForwardVoltage(vfAt25C, this._ambientTempC());
  }

  private _thermalProfile(comp: SimComponent): ThermalDeviceProfile | undefined {
    if (this._thermalProfileCache.has(comp.id)) {
      return this._thermalProfileCache.get(comp.id);
    }
    const profile = thermalProfileForComponent(comp);
    this._thermalProfileCache.set(comp.id, profile);
    return profile;
  }

  private _batteryModel(comp: SimComponent): BatteryModelResolution {
    const cached = this._batteryModelCache.get(comp.id);
    if (cached) return cached;
    const model = batteryModelForComponent(comp);
    this._batteryModelCache.set(comp.id, model);
    return model;
  }

  private _batteryOperatingPoint(comp: SimComponent) {
    const authoredCharge = authoredBatteryCharge(comp);
    const state = this.state.batteries.get(comp.id)
      ?? {
        ...createBatteryState(authoredCharge),
        authoredCharge,
        catalogUid: comp.catalogUid ?? null,
      };
    const model = this._batteryModel(comp);
    const point = batteryOperatingPointFor(model, state.soc, this._ambientTempC());
    return { state, ...model, point };
  }

  // ─── Device-model dispatch (Wave A4) ────────────────────────────────────
  // The registry facade handed to migrated device handlers. Every member is
  // a thin alias of the exact private expression the old switch cases used
  // (see device-registry.ts, decision 2), so dispatching through it cannot
  // change a single float. Getter members track load()-time replacement of
  // this.mna and this.state; closures defer all reads to call time, so the
  // field initializer order is irrelevant.
  private _elementIOut: Record<string, number> | null = null;
  // Pass-scoped digitalState/display sinks for _updateDigitalState: device
  // updateDigital handlers publish through ctx.setDigitalState and
  // ctx.setDisplayInfo into the same per-step maps the switch cases write.
  private _digitalStateOut: Record<string, number> | null = null;
  private _displayStateOut: Record<string, DisplayInfo> | null = null;
  // Pass-scoped pre-commit MOSFET gate snapshot for _updateElementI: the
  // step commit captures state.mosfetGates before _updateState overwrites
  // it, and Cgd displacement current must difference against the history
  // the stamp actually used. Devices reach it via ctx.previousMosfetGate.
  private _previousMosfetGates: ReadonlyMap<string, MosfetGateState> | null = null;
  // Pass-scoped lazy MCU pin-driver map for _updateState device handlers
  // (servo PWM decode, hcsr04 TRIG edges), reached via
  // ctx.mcuEventDriverForNode, and for ctx.mcuInputEdges in the digital pass
  // that follows in the same solve: built with includePico=true on first use,
  // reset at _updateState entry. Deliberately SEPARATE from `_dispDrivers`
  // above — that cache is built includePico=false and the display decoders
  // must keep their exact prior uno/nano-only behaviour.
  private _mcuEventDrivers: Map<number, { compId: string; pin: string }> | null = null;
  // ctx.mcuInputEdges bookkeeping; the merged display-event path
  // (_mergedDisplayEvents) and the raw servo/hcsr04 handout
  // (_mcuStepPinEvents) arm these same flags. A PinEvent says where a
  // pin went, not where it started, so each MCU's pin levels are recorded
  // as its step begins, once some device has asked for edges (recording
  // costs every MCU step a pass over its pins). Only MCUs that stepped in
  // the last advance have an entry: a core that did not step owes no
  // replay, and its stale event list is cleared where the skip is decided.
  private _mcuStepStartLevels = new Map<string, ReadonlyMap<string, 0 | 1 | null>>();
  private _mcuInputEdgesWanted = false;
  // Set by an MCU advance, cleared by the next completed digital pass, so
  // each MCU step's edges are replayed once even when one electrical step
  // solves several times (the NE555 split) — by the clocked-IC edge path,
  // the merged display-event path, and the servo/hcsr04 raw handout alike.
  // It rolls back with the snapshot, as the icState/lcds the replays write
  // do.
  private _mcuEdgesPending = false;
  // H11 readback: clocked parts whose inputs one MCU writes and whose
  // outputs the SAME MCU reads (see _buildReadbackCandidates), keyed by the
  // MCU's component id. Null until the first MCU advance after a load();
  // rebuilt per load because nets only change there.
  private _readbackCandidates: Map<string, ReadbackCandidate[]> | null = null;
  // EDGEIC edge-ordered propagation: which MCU-replaying parts read another
  // one's outputs (_buildReplayLinks). Undefined until the first digital
  // pass with owed MCU edges after a load(), null when the circuit has no
  // such chain (the hot path then never touches the fields below).
  private _replayLinks: ReplayLinks | null | undefined = undefined;
  // Pass-scoped, only while a chain's edges are replayed: each chain part's
  // run state in _updateDigitalState (0 owed, 1 running, 2 done, by
  // digital-update index), the output changes each producer's walk
  // reported, the MCU each walked, and the pass's solve and step.
  private _replayRunState: Uint8Array | null = null;
  private readonly _replayTimelines = new Map<string, ReplayTimeline>();
  private readonly _replayMcuOf = new Map<string, string>();
  /**
   * EDGEIC4: the ring being run. While `walks` is set (the first pass) each
   * member hands its walk over; while `timelines` is set (the second) each
   * reads the moves the lock-step walk recorded for the other members.
   */
  /**
   * EDGEIC4: set while a readback chain (_buildReadbackChain) runs one
   * upstream part's update to take its walk: that part's handout is built
   * from the step's start levels with no groups, and its walk lands here.
   */
  private _shadowCapture: {
    readonly compId: string;
    readonly mcuId: string;
    walk: McuReplayWalk | null;
    pinsByMcuPin: Map<string, string[]> | null;
  } | null = null;
  private _ringRun: {
    readonly ring: ReplayRing;
    readonly walks: Map<string, McuReplayWalk> | null;
    readonly timelines: Map<string, ReplayTimeline | null> | null;
  } | null = null;
  private _replayPassX: Float64Array | null = null;
  private _replayPassH = 0;
  // H11 diagnostics: shadows installed since the last load() — zero for
  // every circuit without a part the MCU both writes and reads, which is
  // what the identity tests pin.
  private _readbackShadowInstalls = 0;
  /**
   * RAMUPD: per 74ls189, the words takeRamUpdates last handed out or the
   * chip was loaded with. Kept outside icState, so getIcState, snapshots and
   * rollback are unchanged by the channel.
   */
  private _ramBaseline = new Map<string, Uint8Array>();
  // Reads that follow a drive inside a board's step (pin-sync.ts): one
  // synchroniser per board, made on its first step after a load(), and the
  // drives its solves stamp in place of the boards' present ones, by
  // component id. Null in the solve that begins every step.
  private _pinSyncs = new Map<string, PinSync<StateSnapshot>>();
  private _placedDrives: ReadonlyMap<string, ReadonlyMap<string, PinDriveState>> | null = null;
  // The step edges still to replay, by component id, for a board that has
  // had some of its last step's replayed already; the others' are all owed.
  private _edgeWindows: ReadonlyMap<string, EdgeWindow> = new Map();
  /** The synchronisers of the circuit before the last load(), until its boards' next step. */
  private _pinSyncsBefore = new Map<string, PinSync<StateSnapshot>>();
  /** The LATCHING_KINDS parts on wiring a board has a pin on: what each held when last asked, and in how many solves running it changed. */
  private readonly _latchedParts = new Map<string, { readonly held: number[]; running: number }>();
  // Pass-scoped lazy channel-current readout for _updateFailureStates,
  // reached via ctx.elementChannelCurrents: the old pass computed
  // getElementChannelI() at most once and shared it across every
  // multi-junction LED's stress commit; the box restores that compute-once
  // lifetime. Non-null (armed) only inside the pass — `value` stays null
  // until the first consumer computes it, exactly HEAD's `??=` pass local —
  // so callers outside the pass can never observe a stale readout.
  private _failureChannelCurrents: { value: Record<string, number[]> | null } | null = null;
  // Visit-scoped specs memo for _updateFailureStates: the pass resolves
  // specs for its generic vcc_range scan and the dispatched updateFailures
  // handler re-reads them via ctx.electricalSpecs. Identity-less catalog
  // resolution runs live (it may depend on in-place param mutations), so
  // without the memo every failure-bucket component paid that resolution
  // twice per step where the old inline blocks shared the loop's one local.
  // Valid only for the component currently under failure dispatch; every
  // other ctx.electricalSpecs call resolves fresh, exactly like the old
  // switch bodies did.
  private _failureSpecsComp: SimComponent | null = null;
  private _failureSpecsValue: ElectricalSpecs | undefined = undefined;
  private readonly _deviceCtx: DeviceContext = this._buildDeviceContext();

  private _buildDeviceContext(): DeviceContext {
    const engine = this;
    return {
      pinNode: (compId, pinId) => engine._pinNode(compId, pinId),
      isOpenPin: (compId, pinId) => engine._isOpenPin(compId, pinId),
      vsrcRow: (key) => engine.vsrcIdx.get(key),
      boardPart: (compId) => engine._boardParts.get(compId),
      internalNode: (compId, name) =>
        engine.internalNodeIdx.get(`${compId}:${name}`) ?? -1,
      sharesIdealSourceNodePair: (compId) => engine._parallelIdealSourceIds.has(compId),
      vAt: (x, row) => engine._vAt(x, row),
      get mna() {
        return engine.mna;
      },
      simTime: () => engine.simTime,
      modelParam: (comp, key, fallback) => modelParam(comp, key, fallback),
      electricalSpecs: (comp) =>
        // Reuse the failure pass's per-visit resolution (see the field's
        // comment); outside that visit this is the plain live resolution.
        comp === engine._failureSpecsComp
          ? engine._failureSpecsValue
          : specsForComponent(comp),
      catalogPart: (comp) => partFor(comp),
      envLux: (comp) => engine._envLux(comp),
      envTempC: (comp) => engine._envTempC(comp),
      ambientTempC: () => engine._ambientTempC(),
      junctionVt: () => engine._junctionVt(),
      junctionVf: (vfAt25C) => engine._junctionVf(vfAt25C),
      integrationMethod: () => engine._integrationMethod,
      useTrapThisSolve: () => engine._useTrapThisSolve(),
      dcSolveMode: () => engine._dcSolveMode,
      independentSourceMagnitude: (value) => engine._independentSourceMagnitude(value),
      waveformSampleTime: (h) => engine._waveformSampleTime(h),
      stampIndependentVoltageSource: (comp, branch, voltage) =>
        engine._stampIndependentVoltageSource(comp, branch, voltage),
      batteryOperatingPoint: (comp) => engine._batteryOperatingPoint(comp),
      useCurrentLimitEntryClamp: (key, branchCurrentGuess, currentLimit) =>
        engine._useCurrentLimitEntryClamp(key, branchCurrentGuess, currentLimit),
      useCurrentLimitComplianceClamp: (key, outputMagnitudeGuess, complianceMagnitude, toleranceBelow) =>
        engine._useCurrentLimitComplianceClamp(key, outputMagnitudeGuess, complianceMagnitude, toleranceBelow),
      currentLimitEntryClampActive: (key) => engine._currentLimitEntryClamps.has(key),
      currentLimitComplianceClampActive: (key) => engine._currentLimitComplianceClamps.has(key),
      bjtJunctionCache: (compId) => engine._bjtCache.get(compId),
      bjtPrevJunction: (compId) => engine._vPrevBJT.get(compId),
      setBjtPrevJunction: (compId, prev) => {
        engine._vPrevBJT.set(compId, prev);
      },
      markJunctionLimitedThisIteration: () => {
        engine._junctionLimitedThisIteration = true;
      },
      previousMosfetGate: (compId) => {
        // Pass-scoped on purpose (mirrors setElementCurrent): outside the
        // element-current pass there is no meaningful pre-commit snapshot,
        // so a read there would silently alias the wrong step's history.
        if (!engine._previousMosfetGates) {
          throw new Error("previousMosfetGate is only valid during the element-current pass");
        }
        return engine._previousMosfetGates.get(compId);
      },
      elementChannelCurrents: () => {
        // Compute-once inside the failure pass (see the field's comment);
        // outside it the cache is disarmed and every call computes fresh.
        const cache = engine._failureChannelCurrents;
        if (!cache) return engine.getElementChannelI();
        return cache.value ??= engine.getElementChannelI();
      },
      icPowerInfo: (comp, x) => engine._icPowerInfo(comp, x),
      losePower: (comp, power) => engine._losePower(comp, power),
      stampDigitalOutput: (comp, pinId, high, power) =>
        engine._stampDigitalOutput(comp, pinId, high, power),
      regulatorHeadroomRegime: (key, acceptedRegime, headroomGuess, regulatedVoltage, dropoutVoltage) =>
        engine._regulatorHeadroomRegime(
          key,
          acceptedRegime,
          headroomGuess,
          regulatedVoltage,
          dropoutVoltage,
        ),
      logicHigh: (comp, pinId, x, power) => engine._logicHigh(comp, pinId, x, power),
      logicHighH: (comp, pinId, x, power) => engine._logicHighH(comp, pinId, x, power),
      schmittLogicHigh: (comp, pinId, x, power, commit) =>
        engine._schmittLogicHigh(comp, pinId, x, power, commit),
      stampFloatingDigitalInputs: (comp, x, power) =>
        engine._stampFloatingDigitalInputs(comp, x, power),
      combinationalOutputs: (comp, xGuess, power, commit) =>
        // An omitted commit reaches the engine helper as undefined, which
        // its `commit = false` default resolves exactly like the old
        // three-argument call sites did.
        engine._combinationalOutputs(comp, xGuess, power, commit),
      delayedOutputLevel: (comp, pinId, immediate) =>
        engine._delayedOutputLevel(comp, pinId, immediate),
      updateDelayedOutputs: (comp, immediate, h, power) =>
        engine._updateDelayedOutputs(comp, immediate, h, power),
      stampRailReferencedOutput: (node, lowRail, highRail, fraction, outputResistance) =>
        engine._stampRailReferencedOutput(node, lowRail, highRail, fraction, outputResistance),
      readAddr4: (comp, x, power) => engine._readAddr4(comp, x, power),
      mergedDisplayEvents: (comp, pinNames) => {
        // Same lazy shared driver map the old max7219/hd44780 cases built:
        // the first display visited in the pass builds it (uno/nano only —
        // includePico stays false here), later displays reuse it.
        engine._dispDrivers ??= engine._buildArduinoPinDrivers();
        return engine._mergedDisplayEvents(comp, pinNames, engine._dispDrivers);
      },
      setDigitalState: (key, value) => {
        // Pass-scoped on purpose (mirrors setElementCurrent): digital state
        // is committed once per accepted step in _updateDigitalState.
        if (!engine._digitalStateOut) {
          throw new Error("setDigitalState is only valid during the digital-state pass");
        }
        engine._digitalStateOut[key] = value;
      },
      setDisplayInfo: (compId, info) => {
        if (!engine._displayStateOut) {
          throw new Error("setDisplayInfo is only valid during the digital-state pass");
        }
        engine._displayStateOut[compId] = info;
      },
      componentById: (compId) => engine._componentById.get(compId),
      mcuEventDriverForNode: (node) => {
        // Same lazy shared driver map the old servo/hcsr04 _updateState
        // blocks built once per pass (includePico=true): the first handler
        // consulting it builds it, later ones reuse it; _updateState resets
        // it at entry so every step sees the freshly loaded topology.
        engine._mcuEventDrivers ??= engine._buildArduinoPinDrivers(true);
        return engine._mcuEventDrivers.get(node);
      },
      mcuStepPinEvents: (compId) => engine._mcuStepPinEvents(compId),
      mcuPinDrive: (compId, pin) => engine._placedDrives?.get(compId)?.get(pin),
      mcuPowered: (comp, x) => engine._mcuPowered(comp, x),
      mcuBootSimTime: (compId) => engine._mcuBootSimTime.get(compId),
      hcsr04MicrobitBridge: (comp) => engine._hcsr04MicrobitBridge(comp),
      mcuInputEdges: (comp, pinIds) => engine._mcuInputEdges(comp, pinIds),
      mcuReplaySink: (comp) => engine._mcuReplaySink(comp),
      solvesPinEdges: (comp, pinId) => engine._solvedEdgeNodes().has(engine._pinNode(comp.id, pinId)),
      state: {
        get caps() {
          return engine.state.caps;
        },
        get capCurrents() {
          return engine.state.capCurrents;
        },
        get capsI() {
          return engine.state.capsI;
        },
        get inds() {
          return engine.state.inds;
        },
        get indsV() {
          return engine.state.indsV;
        },
        get ptcs() {
          return engine.state.ptcs;
        },
        get thermalTemps() {
          return engine.state.thermalTemps;
        },
        get batteries() {
          return engine.state.batteries;
        },
        get icState() {
          return engine.state.icState;
        },
        get ne555s() {
          return engine.state.ne555s;
        },
        get eeproms() {
          return engine.state.eeproms;
        },
        get lcds() {
          return engine.state.lcds;
        },
        get mosfetGates() {
          return engine.state.mosfetGates;
        },
        get relays() {
          return engine.state.relays;
        },
        get motors() {
          return engine.state.motors;
        },
        get servos() {
          return engine.state.servos;
        },
        get steppers() {
          return engine.state.steppers;
        },
        get hcsr04() {
          return engine.state.hcsr04;
        },
        get arduinos() {
          return engine.state.arduinos;
        },
        get thermalDevices() {
          return engine.state.thermalDevices;
        },
      },
      hasFailure: (compId, kind, pinId = "") => engine._hasFailure(compId, kind, pinId),
      hasWarning: (compId, code, pinId = "") => engine.state.warnings.has(warningKey(code, compId, pinId)),
      recordAccumulatedWarning: (code, componentId, pinId, stressRate, recoveryRate, h, threshold, makeWarning) =>
        engine._recordAccumulatedWarning(
          warningKey(code, componentId, pinId),
          stressRate,
          recoveryRate,
          h,
          threshold,
          makeWarning,
        ),
      recordAccumulatedStress: (kind, componentId, pinId, stressRate, recoveryRate, h, threshold, makeFailure) =>
        engine._recordAccumulatedStress(
          failureKey(kind, componentId, pinId),
          stressRate,
          recoveryRate,
          h,
          threshold,
          makeFailure,
        ),
      elementCurrent: (compId) => engine.elementI[compId],
      setElementCurrent: (compId, amps) => {
        // Pass-scoped on purpose: element currents are committed once per
        // accepted solve in _updateElementI; a device writing outside that
        // pass would desynchronize elementI from the solution it describes.
        if (!engine._elementIOut) {
          throw new Error("setElementCurrent is only valid during the element-current pass");
        }
        engine._elementIOut[compId] = amps;
      },
    };
  }

  // ─── Snapshot API (used by the worker for adaptive-step rollback) ──────

  saveState(): StateSnapshot {
    const snapshot: StateSnapshot = {
      caps: new Map(this.state.caps),
      capCurrents: new Map(this.state.capCurrents),
      integrationBeNextStep: this._beNextStep,
      inds: new Map(this.state.inds),
      mosfetGates: cloneValueMap(this.state.mosfetGates),
      batteries: cloneValueMap(this.state.batteries),
      ne555s: new Map(this.state.ne555s),
      relays: cloneValueMap(this.state.relays),
      motors: cloneValueMap(this.state.motors),   // W7.1
      servos: cloneValueMap(this.state.servos),   // W7.2
      steppers: cloneValueMap(this.state.steppers), // W7.2
      // W8.2 — deep-copy: ddram and lastData are arrays that must not share references.
      lcds: new Map([...this.state.lcds].map(([k, v]) => [k, { ...v, ddram: [...v.ddram], lastData: [...v.lastData] }])),
      hcsr04: cloneValueMap(this.state.hcsr04), // S18b
      failureStress: new Map(this.state.failureStress),
      failures: cloneValueMap(this.state.failures),
      warnings: cloneValueMap(this.state.warnings),
      icState: cloneValueMap(this.state.icState),
      eeproms: new Map(
        [...this.state.eeproms].map(([k, v]) => [k, {
          ...v,
          bytes: new Uint8Array(v.bytes),
        }]),
      ),
      ptcs: cloneValueMap(this.state.ptcs),
      thermalTemps: new Map(this.state.thermalTemps),
      thermalDevices: new Map(
        [...this.state.thermalDevices].map(([k, v]) => [k, { ...v, warnings: [...v.warnings] }]),
      ),
      netV: { ...this.netV },
      elementI: { ...this.elementI },
      digitalState: { ...this.digitalState },
      lastSolution: this._lastX ? new Float64Array(this._lastX) : null,
      lastHeldPower: this._lastHeldPower,
      displayState: cloneDisplayState(this._displayState),
      solverDiagnostics: {
        lastIters: this.lastIters,
        lastConverged: this.lastConverged,
        lastSolveUs: this.lastSolveUs,
        lastMatrixSize: this.lastMatrixSize,
        lastMatrixSingular: this.lastMatrixSingular,
        lastMatrixIllConditioned: this.lastMatrixIllConditioned,
        lastRelativeResidual: this.lastRelativeResidual,
      },
      stepBreakpointCount: this._stepBreakpoints.length,
      mcuEdgesPending: this._mcuEdgesPending,
      stuckOnBalance: this._stuckOnBalance,
      heldReturns: this._heldReturns,
      simTime: this.simTime,
    };
    if (this._gateFlips.size > 0) snapshot.gateFlips = new Map(this._gateFlips);
    if (this._freeRunningGates !== null) snapshot.freeRunningGates = this._freeRunningGates;
    // Trap-mode-only: the histories are read only by trap stamps, so copying
    // them per snapshot would be pure overhead on the default checked-step
    // path (saveState runs before every coarse/refined replay). A BE-mode
    // rollback leaves the live maps untouched instead — they are write-free in
    // BE mode and a later switch to trap re-anchors via _beNextStep before any
    // stamp reads them.
    if (this._integrationMethod === "trap") {
      snapshot.capsI = new Map(this.state.capsI);
      snapshot.indsV = new Map(this.state.indsV);
    }
    return snapshot;
  }

  /** Capture only state inspected by estimateStepError(). */
  captureErrorState(): ErrorStateSnapshot {
    const snapshot: ErrorStateSnapshot = {
      netV: { ...this.netV },
      caps: new Map(this.state.caps),
      inds: new Map(this.state.inds),
      mosfetGates: cloneValueMap(this.state.mosfetGates),
      batteries: cloneValueMap(this.state.batteries),
      ne555s: cloneValueMap(this.state.ne555s),
      relays: cloneValueMap(this.state.relays),
      motors: cloneValueMap(this.state.motors),
      servos: cloneValueMap(this.state.servos),
      steppers: cloneValueMap(this.state.steppers),
      hcsr04: cloneValueMap(this.state.hcsr04),
      failureStress: new Map(this.state.failureStress),
      failures: cloneValueMap(this.state.failures),
      warnings: cloneValueMap(this.state.warnings),
      icState: cloneValueMap(this.state.icState),
      ptcs: cloneValueMap(this.state.ptcs),
      thermalTemps: new Map(this.state.thermalTemps),
      thermalDevices: new Map(
        [...this.state.thermalDevices].map(([key, value]) => [
          key,
          { ...value, warnings: [...value.warnings] },
        ]),
      ),
    };
    // Trap-mode-only: the trap difference equation reads these histories, so
    // their coarse/refined disagreement is a real local-error term there. In
    // BE mode they are omitted entirely; comparing them would add new
    // rejection/step-factor inputs and break default-mode bit-identity.
    if (this._integrationMethod === "trap") {
      snapshot.capsI = new Map(this.state.capsI);
      snapshot.indsV = new Map(this.state.indsV);
    }
    return snapshot;
  }

  restoreState(snap: StateSnapshot): void {
    this.state.caps = new Map(snap.caps);
    this.state.capCurrents = new Map(snap.capCurrents ?? new Map());
    // Trap-mode snapshots always carry both histories (saveState pairs them
    // with the mode). A snapshot without them is a BE-mode or legacy one:
    // leave the live maps alone — nothing reads them until a mode switch,
    // and that switch re-anchors through _beNextStep first.
    if (snap.capsI) this.state.capsI = new Map(snap.capsI);
    if (snap.indsV) this.state.indsV = new Map(snap.indsV);
    // Restore the pending-BE flag exactly: a rolled-back trial consumed no
    // discontinuity, and the worker's coarse/refined replay must stamp the
    // same integration method in every leg.
    this._beNextStep = snap.integrationBeNextStep ?? this._beNextStep;
    this.state.inds = new Map(snap.inds);
    this.state.mosfetGates = cloneValueMap(snap.mosfetGates);
    this.state.batteries = cloneValueMap(snap.batteries);
    this.state.ne555s = new Map(snap.ne555s);
    this.state.relays = cloneValueMap(snap.relays);
    this.state.motors = cloneValueMap(snap.motors);   // W7.1
    this.state.servos = cloneValueMap(snap.servos);   // W7.2
    this.state.steppers = cloneValueMap(snap.steppers); // W7.2
    // W8.2 — deep-copy: ddram and lastData are arrays that must not share references.
    this.state.lcds = new Map([...(snap.lcds ?? new Map())].map(([k, v]) => [k, { ...v, ddram: [...v.ddram], lastData: [...v.lastData] }]));
    this.state.hcsr04 = cloneValueMap(snap.hcsr04); // S18b
    this.state.failureStress = new Map(snap.failureStress ?? new Map());
    this.state.failures = cloneValueMap(snap.failures);
    this.state.warnings = cloneValueMap(snap.warnings);
    // A warning latched by the trial being rolled back was never a committed
    // observation; it leaves the announce queue with the state.
    this._pruneUnannouncedWarnings();
    this.state.icState = cloneValueMap(snap.icState);
    this.state.eeproms = new Map(
      [...(snap.eeproms ?? new Map())].map(([k, v]) => [k, {
        ...v,
        bytes: new Uint8Array(v.bytes),
      }]),
    );
    this.state.ptcs = cloneValueMap(snap.ptcs);
    this.state.thermalTemps = new Map(snap.thermalTemps ?? new Map());
    this.state.thermalDevices = new Map(
      [...(snap.thermalDevices ?? new Map())].map(([k, v]) => [k, { ...v, warnings: [...v.warnings] }]),
    );
    this.netV = { ...snap.netV };
    this.elementI = { ...snap.elementI };
    this.digitalState = { ...snap.digitalState };
    this._lastX = snap.lastSolution ? new Float64Array(snap.lastSolution) : null;
    this._lastHeldPower = snap.lastHeldPower ?? null;
    this._displayState = cloneDisplayState(snap.displayState ?? {});
    if (snap.solverDiagnostics) {
      this.lastIters = snap.solverDiagnostics.lastIters;
      this.lastConverged = snap.solverDiagnostics.lastConverged;
      this.lastSolveUs = snap.solverDiagnostics.lastSolveUs;
      this.lastMatrixSize = snap.solverDiagnostics.lastMatrixSize;
      this.lastMatrixSingular = snap.solverDiagnostics.lastMatrixSingular;
      this.lastMatrixIllConditioned = snap.solverDiagnostics.lastMatrixIllConditioned;
      this.lastRelativeResidual = snap.solverDiagnostics.lastRelativeResidual;
    }
    this.simTime = snap.simTime;
    this._digitalDueCacheDirty = true;
    // A rolled-back trial's breakpoints never happened.
    if (snap.stepBreakpointCount !== undefined && this._stepBreakpoints.length > snap.stepBreakpointCount) {
      this._stepBreakpoints.length = snap.stepBreakpointCount;
    }
    // The icState just restored predates the replay the trial ran, so the
    // edges are owed again.
    this._mcuEdgesPending = snap.mcuEdgesPending ?? this._mcuEdgesPending;
    this._stuckOnBalance = snap.stuckOnBalance ?? false;
    this._gateFlips = new Map(snap.gateFlips);
    this._gateRaceSuspected = false;
    this._freeRunningGates = snap.freeRunningGates ?? null;
    // Without holds in the snapshot, or with those of another load's circuit
    // (whose rows are numbered differently), none is kept: a live one belongs
    // to the voltages just replaced.
    const heldReturns = snap.heldReturns ?? new Map<number, number>();
    const known = [...heldReturns.keys()].every((row) => this._looseReturnRows.includes(row));
    this._holdReturns(known ? heldReturns : new Map());
  }

  /** The breakpoints committed since the last call, oldest first. See StepBreakpoint. */
  takeStepBreakpoints(): StepBreakpoint[] {
    const taken = this._stepBreakpoints;
    this._stepBreakpoints = [];
    return taken;
  }

  getFailures(): Record<string, SimFailure> {
    return Object.fromEntries([...this.state.failures].map(([k, v]) => [k, { ...v }]));
  }

  /** Every currently latched engine warning, keyed like failures. */
  getWarnings(): Record<string, SimWarning> {
    return Object.fromEntries([...this.state.warnings].map(([k, v]) => [k, { ...v }]));
  }

  /**
   * Warnings latched since the previous call, in latch order, then marks
   * them announced. A host forwards these on its warning channel once; the
   * full latched set stays readable through getWarnings(). A warning that
   * was rolled back or reloaded away before being drained is never returned.
   */
  takeNewWarnings(): SimWarning[] {
    const out: SimWarning[] = [];
    for (const key of this._unannouncedWarnings) {
      const warning = this.state.warnings.get(key);
      if (warning) out.push({ ...warning });
    }
    this._unannouncedWarnings = [];
    return out;
  }

  /** Returns the set of component IDs whose PTC fuse is currently tripped. */
  getPtcTripped(): ReadonlySet<string> {
    const result = new Set<string>();
    for (const [id, st] of this.state.ptcs) {
      if (st.tripped) result.add(id);
    }
    return result;
  }

  /** Latest committed body/junction temperature for a thermally modelled component. */
  getPartTemperature(componentId: string): number | undefined {
    return this.state.thermalDevices.get(componentId)?.temperatureC
      ?? this.state.thermalTemps.get(componentId);
  }

  /** Exact package thermal state for structured telemetry and UI warnings. */
  getThermalState(componentId: string): ThermalRuntimeReadout | undefined {
    const state = this.state.thermalDevices.get(componentId);
    const comp = this._componentById.get(componentId);
    if (!state || !comp) return undefined;
    const profile = this._thermalProfile(comp);
    if (!profile || profile.id !== state.profileId) return undefined;
    return { ...state, warnings: [...state.warnings], label: profile.label };
  }

  resetFailures(): void {
    this.state.failures.clear();
    this.state.failureStress.clear();
    // Warnings clear with failures (one "Clear failures" action in a host).
    // A topology warning whose condition still holds re-latches below and is
    // announced again, mirroring how a still-overloaded part re-fails.
    this.state.warnings.clear();
    this._unannouncedWarnings = [];
    // PTC state is separate from the latched failure framework but still
    // controllable by the user via the "Clear failures" toolbar button —
    // a power-cycle (which the toolbar simulates) unlatches a tripped PTC.
    for (const ptc of this.state.ptcs.values()) {
      ptc.tripped = false;
      ptc.tripStress = 0;
      ptc.recoveryTime = 0;
    }

    // Failure state changes the electrical topology: a latched fuse/resistor
    // can move from effectively open back to its authored resistance, while a
    // reset PTC moves from its high-R trip state back to rNormal. Re-seed the
    // operating point at the current simulation time so public readings never
    // describe the pre-reset topology. This mirrors load()'s 1 ps seed without
    // advancing simTime or the MCU. If the seed is rejected, _solve keeps the
    // last trusted state internally and marks lastConverged=false; worker/UI
    // callers must then withhold those retained electrical values.
    if (this.circuit) {
      this._evaluateStaticWarnings();
      this._rebuildStaticStampBase();
      // A cleared failure re-opens/re-closes branches instantly; that is a
      // discontinuity for the trapezoidal history, so re-anchor with one BE
      // step (and keep this seed solve itself on BE).
      this._beNextStep = true;
      // Judging a free-running gate loop again raises its warning again.
      if (this._freeRunningGates !== null) this._freeRunningGates = { ...this._freeRunningGates, guard: UNGUARDED };
      this._solve(1e-12, true);
      // The rebuild above re-captured the sparse base over the full pattern
      // discovered so far, which raises the backend's truncation floor above
      // the load-time watermark and would silently turn dcOperatingPoint's
      // pattern restore into a no-op. Re-capture at this boundary — mirroring
      // load()'s rebuild+seed+watermark sequence — so OP-ladder pattern
      // growth keeps being truncated relative to the current base.
      this._mnaLoadPatternWatermark = this.mna.patternCheckpoint?.();
    }
  }

  /**
   * Returns EEPROM byte arrays changed since the last call, then clears
   * their dirty flags. Empty object is the common no-op path.
   */
  takeEepromUpdates(): Record<string, Uint8Array> {
    const out: Record<string, Uint8Array> = {};
    for (const [compId, st] of this.state.eeproms) {
      if (st.dirty) {
        out[compId] = new Uint8Array(st.bytes);
        st.dirty = false;
      }
    }
    return out;
  }

  /**
   * RAMUPD: every 74ls189 whose words changed since the last call (or the
   * last load), as a fresh Uint8Array(16) of its words in true sense
   * (icState's mem0..mem15). `{}` is the common no-op path. The words are
   * compared here against those last handed out, so the model, the stamps
   * and a step's rollback never touch this channel; a change undone before
   * the take is not reported. A reload that carries a chip's words keeps
   * its baseline, so a change not yet handed out survives it; a chip the
   * load starts afresh (new, other contents, a cold load) takes its
   * power-on words as its baseline.
   */
  takeRamUpdates(): Record<string, Uint8Array> {
    const out: Record<string, Uint8Array> = {};
    for (const [compId, seen] of this._ramBaseline) {
      const st = this.state.icState.get(compId);
      let changed = false;
      for (let a = 0; !changed && a < 16; a++) changed = (st?.[RAM_WORD_KEYS[a]!] ?? 0xf) !== seen[a];
      if (!changed) continue;
      for (let a = 0; a < 16; a++) seen[a] = st?.[RAM_WORD_KEYS[a]!] ?? 0xf;
      out[compId] = new Uint8Array(seen);
    }
    return out;
  }

  // ─── Circuit loading ───────────────────────────────────────────────────

  /**
   * Load a new circuit. Preserves element state for components whose ID
   * hasn't changed (ID match), then falls back to net-pair fingerprint
   * matching for components that were re-placed/renamed. Truly new
   * capacitors and inductors start with exactly zero stored energy.
   */
  load(circuit: SimCircuit): void {
    // RAMUPD: the RAM baselines this load keeps or starts (see takeRamUpdates).
    const ramBaseline = new Map<string, Uint8Array>();
    // A load boundary is a topology/parameter discontinuity: force the first
    // step (and the 1 ps seed solve below) onto backward Euler so trapezoidal
    // history never straddles an edit. Cleared after the first accepted step.
    this._beNextStep = true;

    // Snapshot the *previous* circuit and nets before overwriting them so
    // we can build the old net-pair → state index below.
    const oldCircuit = this.circuit;
    const oldNets = this.nets;
    // A load that failed left no voltages of its own, so the ones from before it still stand.
    const failedBefore = this._pinVBeforeFailedLoad !== null && Object.keys(this.netV).length <= 1;
    const pinVBefore = failedBefore ? this._pinVBeforeFailedLoad! : this._pinVoltages(oldNets, this.netV);

    this.circuit = circuit;
    this.nets = buildNets(circuit);
    this._buildMatrix();
    this._compileRuntimeMetadata(circuit);
    this._compileTieReferences();
    this._stampedX = null;
    this._lastHeldPower = null;
    this._gatedSupplies = circuit.components.filter((component) => SUPPLY_GATED_KINDS.has(component.kind)).flatMap((comp) => {
      const { vccPin, gndPin } = supplyPinsForComponent(comp);
      return vccPin && gndPin ? [{ comp, vcc: this._pinNode(comp.id, vccPin), gnd: this._pinNode(comp.id, gndPin) }] : [];
    });
    // Ideal voltage-source branches that share one node pair: a singular
    // system unless one of them has a series resistance (see bench_psu).
    this._parallelIdealSourceIds = new Set();
    const byNodePair = new Map<string, string[]>();
    for (const c of circuit.components) {
      if ((c.kind !== "bench_psu" && c.kind !== "voltage_source") || c.pins.length < 2) continue;
      const a = this._pinNode(c.id, c.pins[0]!.id);
      const b = this._pinNode(c.id, c.pins[1]!.id);
      if (a === b) continue;
      const pair = a < b ? `${a}:${b}` : `${b}:${a}`;
      const ids = byNodePair.get(pair);
      if (ids) ids.push(c.id);
      else byNodePair.set(pair, [c.id]);
    }
    for (const ids of byNodePair.values()) {
      if (ids.length > 1) for (const id of ids) this._parallelIdealSourceIds.add(id);
    }
    this._compileIsolatedSectionAnchors(circuit);

    // Drop program-driven micro:bit pin drives for boards deleted from the
    // circuit; surviving boards keep theirs (their embedded sims are still
    // running and won't re-push unchanged pins after a mere topology edit).
    for (const id of [...this.microbitDrives.keys()]) {
      if (!circuit.components.some((c) => c.id === id)) {
        this.microbitDrives.delete(id);
      }
    }
    // S18b — same pruning for the hcsr04 cycle-event MCU boot baseline (see
    // _mcuBootSimTime declaration); harmless to leave stale entries around,
    // but freshly-constructed cores below always overwrite them anyway.
    for (const id of [...this._mcuBootSimTime.keys()]) {
      if (!circuit.components.some((c) => c.id === id)) {
        this._mcuBootSimTime.delete(id);
      }
    }
    for (const id of [...this._mcuClocks.keys()]) {
      if (!circuit.components.some((c) => c.id === id)) this._mcuClocks.delete(id);
    }
    for (const id of [...this._avrHeldInReset]) {
      if (!circuit.components.some((c) => c.id === id)) this._avrHeldInReset.delete(id);
    }

    const prevCaps = this.state.caps;
    const prevCapsI = this.state.capsI;
    const prevIndsV = this.state.indsV;
    const prevInds = this.state.inds;
    const prevMosfetGates = this.state.mosfetGates;
    const prevBatteries = this.state.batteries;
    const prevNe555s = this.state.ne555s;
    const prevRelays = this.state.relays;
    const prevMotors = this.state.motors;   // W7.1
    const prevServos = this.state.servos;   // W7.2
    const prevSteppers = this.state.steppers; // W7.2
    const prevLcds = this.state.lcds;         // W8.2
    const prevHcsr04 = this.state.hcsr04;     // S18b
    const prevFailureStress = this.state.failureStress;
    const prevFailures = this.state.failures;
    const prevWarnings = this.state.warnings;
    const prevIcState = this.state.icState;
    const prevArduinos = this.state.arduinos;
    const prevEeproms = this.state.eeproms;
    const prevPtcs = this.state.ptcs;
    const prevThermalTemps = this.state.thermalTemps;
    const prevThermalDevices = this.state.thermalDevices;
    const oldKindById = new Map((oldCircuit?.components ?? []).map((c) => [c.id, c.kind]));
    this.state = {
      caps: new Map(),
      capCurrents: new Map(),
      capsI: new Map(),
      indsV: new Map(),
      inds: new Map(),
      mosfetGates: new Map(),
      batteries: new Map(),
      ne555s: new Map(),
      relays: new Map(),
      motors: new Map(),   // W7.1
      servos: new Map(),   // W7.2
      steppers: new Map(), // W7.2
      lcds: new Map(),     // W8.2
      hcsr04: new Map(),   // S18b
      failureStress: new Map(),
      failures: new Map(),
      warnings: new Map(),
      icState: new Map(),
      arduinos: new Map(),
      eeproms: new Map(),
      ptcs: new Map(),
      thermalTemps: new Map(),
      thermalDevices: new Map(),
    };

    // Build old net-pair → value indexes for fingerprint-based carry.
    const oldCapByNetPair = new Map<string, number>();
    const oldCapIByNetPair = new Map<string, number>();
    const oldIndByNetPair = new Map<string, number>();
    const oldIndVByNetPair = new Map<string, number>();

    if (oldCircuit) {
      for (const c of oldCircuit.components) {
        if (c.pins.length < 2) continue;
        const n0 = oldNets.find((n) =>
          n.pins.some(([cc, pp]) => cc === c.id && pp === c.pins[0].id),
        );
        const n1 = oldNets.find((n) =>
          n.pins.some(([cc, pp]) => cc === c.id && pp === c.pins[1].id),
        );
        if (!n0 || !n1) continue;

        if (c.kind === "capacitor") {
          const v = prevCaps.get(c.id);
          if (v !== undefined) {
            const { key, flipped } = netPairKey(n0, n1, c.id);
            oldCapByNetPair.set(key, flipped ? -v : v);
            // Trap history current is pin0→pin1, so it flips with orientation
            // exactly like the winding current carried for inductors.
            const iHist = prevCapsI.get(c.id);
            if (iHist !== undefined) {
              oldCapIByNetPair.set(key, flipped ? -iHist : iHist);
            }
          }
        }
        if (c.kind === "inductor") {
          const i = prevInds.get(c.id);
          if (i !== undefined) {
            const { key, flipped } = netPairKey(n0, n1, c.id);
            oldIndByNetPair.set(key, flipped ? -i : i);
            // Trap history voltage is pin0−pin1 and flips the same way.
            const vHist = prevIndsV.get(c.id);
            if (vHist !== undefined) {
              oldIndVByNetPair.set(key, flipped ? -vHist : vHist);
            }
          }
        }
      }
    }

    // State carry: ID match → net-pair match → exact zero state.
    for (const c of circuit.components) {
      if (c.kind === "capacitor" && c.pins.length >= 2) {
        // Recomputed from the first accepted solve. Do not carry this derived
        // value across topology edits because terminal orientation may change.
        this.state.capCurrents.set(c.id, 0);
        if (prevCaps.has(c.id)) {
          this.state.caps.set(c.id, prevCaps.get(c.id)!);
          // Same-ID carry keeps the trap history current alongside the
          // internal voltage (invariant #4: element state survives edits).
          this.state.capsI.set(c.id, prevCapsI.get(c.id) ?? 0);
        } else {
          const n0 = this.nets.find((n) =>
            n.pins.some(([cc, pp]) => cc === c.id && pp === c.pins[0].id),
          );
          const n1 = this.nets.find((n) =>
            n.pins.some(([cc, pp]) => cc === c.id && pp === c.pins[1].id),
          );
          let v = 0;
          let iHist = 0;
          if (n0 && n1) {
            const { key, flipped } = netPairKey(n0, n1, c.id);
            const carried = oldCapByNetPair.get(key);
            if (carried !== undefined) v = flipped ? -carried : carried;
            const carriedI = oldCapIByNetPair.get(key);
            if (carriedI !== undefined) iHist = flipped ? -carriedI : carriedI;
          }
          this.state.caps.set(c.id, v);
          this.state.capsI.set(c.id, iHist);
        }
      }

      if (c.kind === "inductor" && c.pins.length >= 2) {
        if (prevInds.has(c.id)) {
          this.state.inds.set(c.id, prevInds.get(c.id)!);
          // Same-ID carry for the trap history voltage, mirroring capsI.
          this.state.indsV.set(c.id, prevIndsV.get(c.id) ?? 0);
        } else {
          const n0 = this.nets.find((n) =>
            n.pins.some(([cc, pp]) => cc === c.id && pp === c.pins[0].id),
          );
          const n1 = this.nets.find((n) =>
            n.pins.some(([cc, pp]) => cc === c.id && pp === c.pins[1].id),
          );
          let i = 0;
          let vHist = 0;
          if (n0 && n1) {
            const { key, flipped } = netPairKey(n0, n1, c.id);
            const carried = oldIndByNetPair.get(key);
            if (carried !== undefined) i = flipped ? -carried : carried;
            const carriedV = oldIndVByNetPair.get(key);
            if (carriedV !== undefined) vHist = flipped ? -carriedV : carriedV;
          }
          this.state.inds.set(c.id, i);
          this.state.indsV.set(c.id, vHist);
        }
      }

      // Wave A6 — coupled_inductor: two winding currents (and their trap
      // terminal-voltage histories) under composite keys id:1/id:2. Carry is
      // same-ID ONLY: the net-pair fingerprint index above is built for one
      // two-terminal branch keyed on pins[0]/pins[1], while a multi-winding
      // part has two independent branches whose pairing and dot polarity
      // across an id change are ambiguous — carrying a guess would inject
      // phantom flux into the wrong winding, worse than a clean zero start.
      if (c.kind === "coupled_inductor" && c.pins.length >= 4) {
        for (const winding of ["1", "2"]) {
          const key = `${c.id}:${winding}`;
          this.state.inds.set(key, prevInds.get(key) ?? 0);
          this.state.indsV.set(key, prevIndsV.get(key) ?? 0);
        }
      }

      // Wave A6 — crystal: motional Ls/Cs branch state plus the C0 shunt,
      // under composite keys id:ls / id:cs / id:c0. Same-ID-only carry for
      // the same multi-branch reason as coupled_inductor: the fingerprint
      // index cannot describe a branch that ends on an internal solver node.
      if (c.kind === "crystal" && c.pins.length >= 2) {
        for (const capKey of [`${c.id}:cs`, `${c.id}:c0`]) {
          this.state.caps.set(capKey, prevCaps.get(capKey) ?? 0);
          this.state.capsI.set(capKey, prevCapsI.get(capKey) ?? 0);
          this.state.capCurrents.set(capKey, 0);
        }
        const lsKey = `${c.id}:ls`;
        this.state.inds.set(lsKey, prevInds.get(lsKey) ?? 0);
        this.state.indsV.set(lsKey, prevIndsV.get(lsKey) ?? 0);
      }

      if ((c.kind === "nmos" || c.kind === "pmos") && c.pins.length >= 3) {
        const previous = oldKindById.get(c.id) === c.kind
          ? prevMosfetGates.get(c.id)
          : undefined;
        this.state.mosfetGates.set(
          c.id,
          previous ? { ...previous } : { vgs: 0, vgd: 0 },
        );
      }

      if (c.kind === "battery_pack") {
        const authoredCharge = authoredBatteryCharge(c);
        const catalogUid = c.catalogUid ?? null;
        const previous = prevBatteries.get(c.id);
        this.state.batteries.set(
          c.id,
          previous
            && previous.authoredCharge === authoredCharge
            && previous.catalogUid === catalogUid
            ? { ...previous }
            : { ...createBatteryState(authoredCharge), authoredCharge, catalogUid },
        );
      }

      const thermalProfile = this._thermalProfile(c);
      if (thermalProfile && c.catalogUid) {
        const previous = prevThermalDevices.get(c.id);
        if (previous?.catalogUid === c.catalogUid && previous.profileId === thermalProfile.id) {
          this.state.thermalDevices.set(c.id, { ...previous, warnings: [...previous.warnings] });
        } else {
          const ambientC = this._ambientTempC();
          const initial = stepThermalDevice(
            thermalProfile,
            createThermalState(ambientC),
            { ambientTemperatureC: ambientC, dissipatedPowerW: 0, dtSeconds: 0 },
          );
          this.state.thermalDevices.set(c.id, {
            ...initial.state,
            catalogUid: c.catalogUid,
            profileId: thermalProfile.id,
            dissipatedPowerW: 0,
            targetTemperatureC: initial.targetTemperatureC,
            allowedPowerW: initial.derating.allowedPowerW,
            withinContinuousLimits: initial.withinContinuousLimits,
            // The same union every later step publishes; the seed solve may be
            // rejected, and then this is all the readout would ever show.
            warnings: [...new Set([...thermalProfile.warnings, ...initial.warnings])],
          });
        }
      }

      if (c.kind === "ne555") {
        this.state.ne555s.set(
          c.id,
          { outHigh: prevNe555s.get(c.id)?.outHigh ?? true },
        );
      }
      // W6.1 — relay state carries across load() by component ID, mirroring ne555s.
      // A new relay starts de-energised with zero coil current.
      if (c.kind === "relay") {
        this.state.relays.set(
          c.id,
          prevRelays.get(c.id) ?? { iCoil: 0, energized: false },
        );
      }
      // W7.1 — dc_motor state carries across load() by component ID.
      // A new motor starts at rest: zero winding current, zero rotor speed.
      if (c.kind === "dc_motor") {
        this.state.motors.set(
          c.id,
          prevMotors.get(c.id) ?? { iWinding: 0, omega: 0 },
        );
      }
      // W7.2 — servo state carries across load() by component ID.
      // A new servo starts at neutral (90°) with no prior edge; angle persists
      // so the shaft does not snap on circuit edits when sim is running.
      if (c.kind === "servo") {
        const previous = prevServos.get(c.id);
        const fallback = defaultServoState();
        this.state.servos.set(
          c.id,
          previous
            ? {
                ...fallback,
                ...previous,
                targetAngle: Number.isFinite(previous.targetAngle)
                  ? previous.targetAngle
                  : previous.angle,
                velocity: Number.isFinite(previous.velocity) ? previous.velocity : 0,
                moving: previous.moving ?? false,
                powered: previous.powered ?? false,
                supplyVoltage: Number.isFinite(previous.supplyVoltage)
                  ? previous.supplyVoltage
                  : 0,
                loadResistance: Number.isFinite(previous.loadResistance)
                  ? previous.loadResistance
                  : Number.NaN,
              }
            : fallback,
        );
      }
      // W7.2 — stepper state carries across load() by component ID.
      // A new stepper starts at position 0, unenergised (phase -1).
      if (c.kind === "stepper") {
        this.state.steppers.set(
          c.id,
          prevSteppers.get(c.id) ?? { iA: 0, iB: 0, phase: -1, lastKnownPhase: -1, position: 0 },
        );
      }
      // W8.2 — hd44780 state carries across load() by component ID.
      // A new LCD starts with blank DDRAM (0x20) and all registers at power-on defaults.
      // Existing LCDs keep their DDRAM contents so circuit edits don't clear the display.
      if (c.kind === "hd44780") {
        const prev = prevLcds.get(c.id);
        this.state.lcds.set(
          c.id,
          // Deep-copy the previous state to avoid shared array references across load().
          prev ? { ...prev, ddram: [...prev.ddram], lastData: [...prev.lastData] } : defaultHd44780State(),
        );
      }
      // S18b — hcsr04 state carries across load() by component ID, so an
      // in-flight echo survives a live distance-drag reload (params are only
      // consulted when a FRESH echo is scheduled on the next TRIG fall, never
      // retroactively applied to one already pending/active).
      if (c.kind === "hcsr04") {
        this.state.hcsr04.set(c.id, prevHcsr04.get(c.id) ?? defaultHcsr04State());
      }
      // PTC state carries across load() by component ID, same as ne555s.
      // A new PTC starts un-tripped; an existing one keeps whatever state
      // it had (may still be in trip or recovery).
      if (c.kind === "ptc_fuse") {
        this.state.ptcs.set(
          c.id,
          prevPtcs.get(c.id) ?? { tripped: false, tripStress: 0, recoveryTime: 0 },
        );
      }
      // The Uno's USB polyfuse (F1) is keyed by the board's id, so a trip
      // carries across edits and getPtcTripped() names the board.
      if (c.kind === "arduino_uno" && prevPtcs.has(c.id)) {
        this.state.ptcs.set(c.id, prevPtcs.get(c.id)!);
      }
      if (c.kind === "thermistor") {
        this.state.thermalTemps.set(
          c.id,
          prevThermalTemps.get(c.id) ?? this._envTempC(c),
        );
      }
      if (oldKindById.get(c.id) === c.kind) {
        for (const [key, failure] of prevFailures) {
          if (failure.componentId === c.id) this.state.failures.set(key, { ...failure });
        }
        for (const [key, warning] of prevWarnings) {
          if (warning.componentId === c.id) this.state.warnings.set(key, { ...warning });
        }
        for (const [key, stress] of prevFailureStress) {
          if (failureKeyComponentId(key) === c.id) this.state.failureStress.set(key, stress);
        }
      }
      if (IC_STATE_KINDS.has(c.kind)) {
        // Kind-gated like the failures/mosfetGates carries above: a same-ID
        // kind swap must not read another kind's slots as its own (an scr's
        // committed `on` latch would seed a replacement triac's regime); the
        // fresh kind starts from its own defaults instead.
        const carried = oldKindById.get(c.id) === c.kind
          ? prevIcState.get(c.id)
          : undefined;
        if (isRamKind(c.kind)) {
          // A RAM carries its live words only onto the contents it was
          // loaded from, as an EEPROM carries its image only onto the same
          // contentsHash below; onto other contents (or none) it starts from
          // them. With no contents before and after this is the plain carry.
          const preload = ramPreloadWords(c.kind, c.params.contents);
          const keeps = carried !== undefined && ramStateHoldsPreload(carried, preload);
          const st = keeps ? carried : ramPowerOnState(c.kind, preload);
          this.state.icState.set(c.id, st);
          // RAMUPD: a carried chip keeps what was last handed out; a fresh one starts from the words it powers on with.
          ramBaseline.set(c.id, (keeps ? this._ramBaseline.get(c.id) : undefined) ?? Uint8Array.from(RAM_WORD_KEYS, (key) => st[key] ?? 0xf));
        } else {
          this.state.icState.set(c.id, carried ?? defaultIcState(c.kind));
        }
      }
      // W5.1 — bench_psu iLimit: initialise icState only when limiting is active.
      // When iLimit is absent or <= 0 the bench_psu behaves as an ideal voltage
      // source and no icState is needed (preserves byte-identical behaviour for
      // existing saves that never set iLimit).
      if (c.kind === "bench_psu" && Number(c.params.iLimit ?? 0) > 0) {
        this.state.icState.set(c.id, prevIcState.get(c.id) ?? { reg: 0 });
      }
      // W5.2 — dcdc_converter always needs committed regime/current state.
      // Start OFF: the nonlinear solve promotes it to REG only after the input
      // is proven inside the declared operating range.
      if (c.kind === "dcdc_converter") {
        this.state.icState.set(c.id, prevIcState.get(c.id) ?? { reg: 3, iin: 0 });
      }
      if (c.kind === "ssd1306") {
        // The controller keeps its registers and GDDRAM across edits, as a
        // board keeps its running core; a different address or panel height
        // is a different module.
        const address = Number(c.params.address ?? 0x3c) & 0x7f;
        const height = Number(c.params.height ?? 64) === 32 ? 32 : 64;
        // "external": the panel's VCC pin is supplied (SSD1306_EXTERNALVCC wiring); otherwise its charge pump.
        const externalVcc = String(c.params.supply ?? "pump") === "external";
        const kept = this._boardParts.get(c.id);
        if (!(kept instanceof Ssd1306) || kept.address !== address || kept.height !== height || kept.externalVcc !== externalVcc) {
          this._boardParts.set(c.id, new Ssd1306({ address, height, externalVcc }));
        }
      }
      if (c.kind === "bmp280") {
        // Kept across edits like the SSD1306; its device model hands it the
        // ambient values the parameters set, so a parameter edit reaches the
        // next conversion without a reset.
        const address = Number(c.params.address ?? 0x77) & 0x7f;
        const kept = this._boardParts.get(c.id);
        if (!(kept instanceof Bmp280) || kept.address !== address) this._boardParts.set(c.id, new Bmp280({ address }));
      }
      if (c.kind === "dht") {
        const variant = Number(c.params.variant ?? 22) === 11 ? 11 : 22;
        const kept = this._boardParts.get(c.id);
        if (!(kept instanceof DhtSensor) || kept.variant !== variant) this._boardParts.set(c.id, new DhtSensor({ variant }));
      }
      if (isArduinoBoardKind(c.kind)) {
        const hexText = String(c.params.hex ?? "");
        const existing = prevArduinos.get(c.id);
        if (existing) {
          // Keep the running MCU; if the hex changed, reset with new program.
          const prevHex = (oldCircuit?.components.find((oc) => oc.id === c.id)?.params.hex) ?? "";
          if (hexText !== String(prevHex)) {
            // New hex uploaded — cold-reset this MCU (empty hex keeps the old core).
            const rebuilt = hexText ? mcuFactory(c.kind, { hex: hexText }) : existing;
            if (rebuilt) {
              this.state.arduinos.set(c.id, rebuilt);
              // S18b — a genuinely fresh core boots its cycle counter at 0;
              // record the engine simTime this happened at so hcsr04's TRIG
              // cycle-event path can convert an absolute PinEvent.cycle into
              // absolute engine simTime (this.simTime hasn't advanced yet at
              // this point in load() — see _mcuBootSimTime declaration).
              if (hexText) this._avrBooted(c.id);
            }
          } else {
            this.state.arduinos.set(c.id, existing);
          }
        } else if (hexText) {
          const built = mcuFactory(c.kind, { hex: hexText });
          if (built) {
            this.state.arduinos.set(c.id, built);
            this._avrBooted(c.id);
          }
        }
      }
      if (c.kind === "raspberry_pi_pico") {
        // MicroPython boards carry their program in `params.script`. A changed
        // script re-instantiates the core (fresh boot + re-fed program), mirroring
        // the Arduino hex-change path. mcuFactory returns null until the worker has
        // registered the firmware image — the board stays inert until then.
        const script = String(c.params.script ?? "");
        const existing = prevArduinos.get(c.id);
        if (existing) {
          const prevScript = (oldCircuit?.components.find((oc) => oc.id === c.id)?.params.script) ?? "";
          if (script !== String(prevScript)) {
            const rebuiltPico = mcuFactory(c.kind, { script });
            this.state.arduinos.set(c.id, rebuiltPico ?? existing);
            if (rebuiltPico) this._mcuBootSimTime.set(c.id, this.simTime); // S18b — see comment above
          } else {
            this.state.arduinos.set(c.id, existing);
          }
        } else {
          const built = mcuFactory(c.kind, { script });
          if (built) {
            this.state.arduinos.set(c.id, built);
            this._mcuBootSimTime.set(c.id, this.simTime); // S18b — see comment above
          }
        }
      }
      if (c.kind === "upduino") {
        // The FPGA's design is its synthesized netlist (and PCF), configured at power-up; a changed design or a moved
        // OSC jumper reconfigures it, as reprogramming the flash and pressing CRESET would, and so does USB power
        // coming back, since the iCE40's configuration lives in SRAM.
        const program = {
          netlist: String(c.params.netlist ?? ""),
          pcf: String(c.params.pcf ?? ""),
          oscillator: Number(c.params.osc_jumper ?? 1) !== 0,
        };
        const existing = prevArduinos.get(c.id);
        const old = oldCircuit?.components.find((oc) => oc.id === c.id)?.params;
        const same = existing && old && String(old.netlist ?? "") === program.netlist && String(old.pcf ?? "") === program.pcf
          && (Number(old.osc_jumper ?? 1) !== 0) === program.oscillator
          && (Number(old.usb_power ?? 1) !== 0) === (Number(c.params.usb_power ?? 1) !== 0);
        if (same) {
          this.state.arduinos.set(c.id, existing);
        } else {
          const built = mcuFactory(c.kind, program);
          if (built) {
            this.state.arduinos.set(c.id, built);
            this._mcuBootSimTime.set(c.id, this.simTime);
          }
        }
      }
      if (c.kind === "28c16" || c.kind === "28c256") {
        const addrBits = c.kind === "28c16" ? 11 : 15;
        const size = 1 << addrBits;
        const contentsB64 = String(c.params.contents ?? "");
        const hash = `${size}:${contentsB64.length}:${contentsB64}`;
        const prev = prevEeproms.get(c.id);
        const sdpEnabled = c.kind === "28c256" && Number(c.params.sdpBypass ?? 0) === 0;
        if (prev && prev.contentsHash === hash && prev.bytes.length === size) {
          prev.sdpEnabled = sdpEnabled;
          this.state.eeproms.set(c.id, prev);
        } else {
          const bytes = eepromImageBytes(size, contentsB64);
          this.state.eeproms.set(c.id, {
            bytes,
            contentsHash: hash,
            lastWeHigh: true,
            lastCeHigh: true,
            writeCompletesAt: null,
            pendingAddr: null,
            pendingByte: null,
            pollReads: 0,
            latchedAddr: null,
            prevReadCycle: false,
            sdpEnabled,
            sdpUnlocked: false,
            sdpStep: 0,
            dirty: false,
          });
        }
      }
    }

    // A core that was replaced takes the edges it had left to replay with it.
    this._edgeWindows = new Map([...this._edgeWindows].filter(([id]) => prevArduinos.get(id) === this.state.arduinos.get(id)));

    this.digitalState = {};
    this.elementI = {};
    this.netV = { gnd: 0 };
    const hadFreeRunningGates = this._freeRunningGates !== null;
    this._freeRunningGates = null;
    this._gateFlips = new Map();
    this._gateRaceSuspected = false;

    this._rebuildJunctionCache(circuit);
    this._rebuildStaticStampBase();

    // Seed netV with an initial OP using a 1 ps companion interval. This is an
    // algebraic initialization at the current simTime, not elapsed physical
    // time: preserve the exact capacitor/inductor initial conditions that were
    // stamped. Active device state may still resolve from the powered OP (which
    // is how compact oscillators start without energizing unrelated passives).
    // Topology warnings are re-derived from the graph just built: a carried
    // missing_flyback whose diode has since been added drops here, and a
    // newly switched winding latches (and is announced) here.
    this._evaluateStaticWarnings();
    this._netVBeforeLoad = this._regenerativeLoops.length > 0 && oldCircuit ? this._carryNetV(pinVBefore) : null;
    try {
      this._solveLoadSeed(hadFreeRunningGates);
    } finally {
      this._netVBeforeLoad = null;
      this._pinVBeforeFailedLoad = this.lastConverged ? null : pinVBefore;
    }
    // Sparse-backend pattern watermark at the load boundary. Any engine that
    // loads this circuit walks the identical seed/rescue code path and
    // discovers the identical slot sequence, so this watermark is the one
    // pattern state a snapshot-restored twin is guaranteed to share. The
    // dcOperatingPoint ladder truncates back to it (see there for why).
    this._mnaLoadPatternWatermark = this.mna.patternCheckpoint?.();
    this._routeI2cBuses(circuit);
    this._ramBaseline = ramBaseline;
  }

  /** load()'s first solve, with its second tries, leaving the capacitors and inductors as they were authored. */
  private _solveLoadSeed(hadFreeRunningGates: boolean): void {
    const initializedCaps = new Map(this.state.caps);
    const initializedInds = new Map(this.state.inds);
    // The 1 ps seed's post-solve update would replace the carried trap
    // histories with meaningless 1 ps derivative estimates (i = C·dv/1e-12).
    // Preserve them alongside caps/inds; the first real step is forced BE by
    // _beNextStep anyway, and its accepted update refreshes both maps.
    const initializedCapsI = new Map(this.state.capsI);
    const initializedIndsV = new Map(this.state.indsV);
    this._holdingFloatingAtSeed = true;
    try {
      this._solve(1e-12);
    } finally {
      this._holdingFloatingAtSeed = false;
    }
    // A Pico regulator's or a bench supply's let-go regime is decided on a
    // converged solve, so a supply back-feeding it is only seen after the
    // seed solve; solve the seed again from the authored initial conditions
    // in the decided regime. Bounded: each pass switches a regulator or a
    // supply off or on, and a chain of parallel supplies settles in a few.
    for (let pass = 0; pass < 4 && this.lastConverged; pass++) {
      const psuSwitches = this._lastX ? this._benchPsuSwitches(this._lastX) : [];
      if (!this._picoRegimeFlipped && psuSwitches.length === 0) break;
      for (const { comp, want } of psuSwitches) setBenchPsuSinkRegime(this._deviceCtx, comp, want);
      this.state.caps = new Map(initializedCaps);
      this.state.inds = new Map(initializedInds);
      this.state.capsI = new Map(initializedCapsI);
      this.state.indsV = new Map(initializedIndsV);
      this._solve(1e-12);
    }
    // Wave A3 rescue, gated on the single lastConverged check. Limiter-free
    // circuits take a bit-identical path through this seed; the one
    // deliberate exception is the pnjlim acceptance guard inside the Newton
    // loop itself (newton.ts limitedThisIteration), which keeps iterating
    // where the pre-A3 delta-x-only test published a false-converged frame
    // with a junction parked volts into forward bias — a correctness fix
    // locked by dc-homotopy-pathological, and the only ordinary-path
    // numeric change Wave A3 ships. Running the rescue before the map
    // restores below keeps the authored initial conditions exact whether or
    // not the ladder had to touch them.
    if (!this.lastConverged) this._rescueSeedOperatingPoint();
    if (!this.lastConverged) this._retrySeedHoldingUnholdableOff();
    // The edit may have opened a free-running loop, gated it off or changed
    // what it feeds, so a loop carried over is judged afresh from the seed.
    if (hadFreeRunningGates && this.lastConverged && this._lastX) {
      this._settleGateLoops(DC_OP_COMPANION_H, this._lastX, false);
      this.state.caps = new Map(initializedCaps);
      this.state.inds = new Map(initializedInds);
      this.state.capsI = new Map(initializedCapsI);
      this.state.indsV = new Map(initializedIndsV);
      this._solve(DC_OP_COMPANION_H);
    }
    // Not after each solve: the first can read 0 V until the next pass switches a supply on.
    if (this.lastConverged) this._forgetLostPower();
    this.state.caps = initializedCaps;
    this.state.inds = initializedInds;
    this.state.capsI = initializedCapsI;
    this.state.indsV = initializedIndsV;
  }

  /**
   * I2C targets the engine keeps, by component id (ctx.boardPart). Not part of
   * saveState: like an MCU core, a controller a board has talked to cannot be
   * rewound, and the board only talks to it on accepted steps.
   */
  private _boardParts = new Map<string, Ssd1306 | Bmp280 | DhtSensor>();

  /**
   * Hands each board the I2C targets on its bus: those whose SDA and SCL share
   * nets with the board's SDA and SCL pins (A4 and A5 on the Uno and Nano). A
   * target answers only while powered (its device model keeps that current).
   * Then each board's pin targets: a part on one of its I/O pins.
   */
  private _routeI2cBuses(circuit: SimCircuit): void {
    for (const id of [...this._boardParts.keys()]) {
      if (!this._componentById.has(id)) this._boardParts.delete(id);
    }
    const sameNet = (a: [string, string], b: [string, string]) => {
      if (this._isOpenPin(a[0], a[1]) || this._isOpenPin(b[0], b[1])) return false;
      const n = this._pinNode(a[0], a[1]);
      return n >= 0 && n === this._pinNode(b[0], b[1]);
    };
    for (const [boardId, mcu] of this.state.arduinos) {
      if (!mcu.setI2cBus) continue;
      const board = this._componentById.get(boardId);
      const pins = board ? I2C_PINS[board.kind] : undefined;
      const targets: I2cDevice[] = [];
      if (pins) {
        for (const c of circuit.components) {
          const device = this._boardParts.get(c.id);
          if (device && !(device instanceof DhtSensor) && sameNet([boardId, pins.sda], [c.id, "sda"]) && sameNet([boardId, pins.scl], [c.id, "scl"])) {
            targets.push(device);
          }
        }
      }
      mcu.setI2cBus(targets.length === 0 ? null : (address) => targets.find((d) => d.address === address && d.powered));
    }
    // Pin targets (a DHT's DATA line) go on whichever of a board's I/O pins shares their net.
    for (const [boardId, mcu] of this.state.arduinos) {
      if (!mcu.setPinTargets) continue;
      const pinTargets = new Map<string, PinTarget>();
      for (const c of circuit.components) {
        const part = this._boardParts.get(c.id);
        if (!(part instanceof DhtSensor)) continue;
        const pin = ARDUINO_IO_PINS.find((p) => sameNet([boardId, p], [c.id, "data"]));
        if (pin) pinTargets.set(pin, part);
      }
      mcu.setPinTargets(pinTargets.size === 0 ? null : pinTargets);
    }
  }

  /**
   * Pre-compute `vCrit` (and the per-junction `n·Vt`) for every PN-junction
   * element, so pnjlim doesn't take a log per stamp call. Rebuilt on every
   * `load()`/`coldLoad()` since params can change at the load boundary but
   * not within a step.
   */
  private _rebuildJunctionCache(circuit: SimCircuit): void {
    this._bjtCache.clear();
    this._vPrevBJT.clear();
    const tempC = this._ambientTempC();
    const vt = thermalVoltage(tempC);

    for (const c of circuit.components) {
      if (c.kind === "bjt_npn" || c.kind === "bjt_pnp") {
        const IsT = saturationCurrentAtTemperature(
          Number(c.params.Is ?? 1e-16),
          tempC,
          Number(c.params.nF ?? 1),
        );
        const nF = Number(c.params.nF ?? 1);
        const nR = Number(c.params.nR ?? 1);
        const VtNF = nF * vt;
        const VtNR = nR * vt;
        this._bjtCache.set(c.id, {
          IsT, VtNF, VtNR,
          vCritBE: vCritFor(IsT, VtNF),
          vCritBC: vCritFor(IsT, VtNR),
        });
      }
    }
  }

  /**
   * Cold-load: zero all element state then call load().
   * Used by the "Cold reset" button — caps/inductors start from exact zero
   * stored voltage/current before the initial operating-point solve.
   */
  coldLoad(circuit: SimCircuit): void {
    // RAMUPD: every RAM starts afresh, so its power-on words are its baseline.
    this._ramBaseline.clear();
    this.state = {
      caps: new Map(),
      capCurrents: new Map(),
      capsI: new Map(),
      indsV: new Map(),
      inds: new Map(),
      mosfetGates: new Map(),
      batteries: new Map(),
      ne555s: new Map(),
      relays: new Map(),
      motors: new Map(),   // W7.1
      servos: new Map(),   // W7.2
      steppers: new Map(), // W7.2
      lcds: new Map(),     // W8.2
      hcsr04: new Map(),   // S18b
      failureStress: new Map(),
      failures: new Map(),
      warnings: new Map(),
      icState: new Map(),
      arduinos: new Map(),
      eeproms: new Map(),
      ptcs: new Map(),
      thermalTemps: new Map(),
      thermalDevices: new Map(),
    };
    this.simTime = 0;
    this.netV = { gnd: 0 };
    this.elementI = {};
    this.digitalState = {};
    this._freeRunningGates = null;
    // The cores are rebuilt, so the old ones' edges belong to nothing.
    this._mcuStepStartLevels = new Map();
    this._edgeWindows = NO_EDGES;
    this._mcuEdgesPending = false;
    this.load(circuit);
  }

  // ─── DC operating point (Wave A3) ──────────────────────────────────────

  /**
   * Robust DC operating point: true-OP stamping (capacitors open, inductors
   * shorted through their winding resistance) plus a homotopy rescue ladder
   * — direct solve at the committed regimes, gmin stepping, source stepping,
   * then pseudo-transient relaxation. Each stage warm-starts from the
   * previous iterate because a failed _solve is a rejected trial that keeps
   * the last trusted netV.
   *
   * Never advances simTime, MCU firmware, digital event time, or any other
   * physical clock: every dc solve uses the same 1 ps companion interval as
   * load()'s seed (stage d grows its BE pseudo-interval but pins waveform
   * sampling to the same instant — see _waveformSampleTime), _solve never
   * touches MCU cores, and the h-scaled physical integrators (thermal,
   * failure stress, battery charge, mechanics) hold at their entry values
   * for the whole ladder via _dcPhysicalTimeHold.
   *
   * On success the point is committed like an accepted solve, with the
   * dynamic-element state normalised to its DC meaning (see
   * _commitDcOperatingPointState). On total failure the engine is restored
   * to the state it had before the call.
   */
  dcOperatingPoint(options?: { maxOuterRegimeIters?: number }): DcOperatingPointResult {
    const counters: DcOpCounters = { iterations: 0, regimeIterations: 0 };
    if (!this.circuit) {
      return {
        converged: false,
        method: "direct",
        iterations: 0,
        regimeIterations: 0,
        netV: { ...this.netV },
      };
    }
    // Non-finite budgets must not pass the sanitizer: Math.round(NaN) is NaN,
    // `outer < NaN` never runs a settle solve, and the stability screen would
    // then bless the stale pre-call frame as a "converged" operating point;
    // Infinity would let a never-stabilising regime picture hang the settle
    // loop. Anything unusable falls back to the default budget.
    const requestedOuterIters = options?.maxOuterRegimeIters;
    const maxOuterRegimeIters =
      requestedOuterIters !== undefined && Number.isFinite(requestedOuterIters)
        ? Math.max(1, Math.round(requestedOuterIters))
        : 8;
    const entry = this.saveState();
    // Sparse-backend pattern watermark at OP entry. The failure contract is
    // "the caller keeps the exact engine it had", and on the sparse backend
    // that includes the discovered stamp pattern: membership fixes the fill
    // ordering and therefore the exact rounding of every later
    // factorization, so truncating any deeper (or shallower) than this on
    // failure would make the very next step drift by ULPs from a no-OP run.
    const entryPatternCheckpoint = this.mna.patternCheckpoint?.();
    let method: DcOperatingPointResult["method"] | null = null;
    try {
      this._dcSolveMode = true;
      this._newtonMaxIterOverride = DC_OP_NEWTON_MAX_ITER;
      this._dcPhysicalTimeHold = true;
      // Every stage acceptance passes the stability screen: a converged
      // point that is a saddle of the parasitic dynamics is not a physical
      // resting state, so it is either escaped along its growing eigenmode
      // (accepted within the same stage) or handed to the next stage.
      if (this._dcRegimeSettle(maxOuterRegimeIters, counters)
        && this._dcAcceptStableOrEscape(maxOuterRegimeIters, counters)) {
        method = "direct";
      }
      // Each homotopy stage ends at gmin 0 / scale 1, so a stage success is
      // already a true-system solution; the settle pass afterwards only
      // re-solves until the regime/latch picture it committed stops moving.
      if (method === null
        && this._homotopyGminLadder(counters)
        && this._dcRegimeSettle(maxOuterRegimeIters, counters)
        && this._dcAcceptStableOrEscape(maxOuterRegimeIters, counters)) {
        method = "gmin";
      }
      if (method === null
        && this._homotopySourceLadder(counters)
        && this._dcRegimeSettle(maxOuterRegimeIters, counters)
        && this._dcAcceptStableOrEscape(maxOuterRegimeIters, counters)) {
        method = "source";
      }
      if (method === null) {
        // Stage d abandons dc stamping: physical BE companions relax the
        // system along a pseudo-trajectory until it parks at a fixed point.
        this._dcSolveMode = false;
        this._homotopyGminG = 0;
        this._homotopySourceScale = 1;
        if (this._dcPseudoTransient(counters)
          && this._dcAcceptStableOrEscape(maxOuterRegimeIters, counters)) {
          method = "pseudo-transient";
        }
      }
    } catch (error) {
      // A throw mid-ladder (a poisoned stamp, a backend fault) is a total
      // failure that skips the method===null branch below, so it must do the
      // same restore here: without it the caller would keep the engine
      // abandoned at a homotopy anchor (e.g. the source ladder's scale-0
      // commit with every rail at ~0 V). The finally clause still resets the
      // stamping controls after this block.
      this.restoreState(entry);
      if (entryPatternCheckpoint !== undefined) {
        this.mna.restorePatternCheckpoint?.(entryPatternCheckpoint);
      }
      this.mna.invalidateFactorization?.();
      throw error;
    } finally {
      // Reentrant-safe: the stamping controls must never leak into ordinary
      // stepping, even if a stamp or post-solve update throws mid-ladder.
      this._dcSolveMode = false;
      this._homotopyGminG = 0;
      this._homotopySourceScale = 1;
      this._newtonMaxIterOverride = null;
      this._dcPhysicalTimeHold = false;
    }
    if (method === null) {
      // Total failure is diagnostic-only: the caller keeps the exact engine
      // it had, including the pre-call solver diagnostics in the snapshot.
      // (Monotonic work telemetry — electricalSolveCount and the backend
      // factorization counters — intentionally keeps the ladder's work
      // visible; callers read deltas, not absolutes.) The pattern restore
      // uses the ENTRY checkpoint, not the load watermark: the failure
      // contract is bitwise equivalence with an engine that never ran the
      // ladder, and that engine still carries every slot ordinary stepping
      // discovered since load(). The factorization invalidation covers what
      // the checkpoint cannot: when the ladder grew no new slots the
      // truncation no-ops, but the backend's stored pivot order still
      // describes a ladder system — replaying it on the next ordinary step
      // would eliminate in a different order than the no-ladder engine and
      // drift by ULPs (verified on the relay-pulse repro).
      this.restoreState(entry);
      if (entryPatternCheckpoint !== undefined) {
        this.mna.restorePatternCheckpoint?.(entryPatternCheckpoint);
      }
      this.mna.invalidateFactorization?.();
      return {
        converged: false,
        method: "pseudo-transient",
        iterations: counters.iterations,
        regimeIterations: counters.regimeIterations,
        netV: { ...this.netV },
      };
    }
    // Success: truncate the sparse backend's discovered pattern to the
    // load-time watermark. The ladder (and the transient history before it)
    // stamp positions a snapshot-restored twin engine never sees, and
    // pattern membership fixes the fill ordering and therefore the exact
    // rounding of every later factorization. The load watermark — not the
    // OP entry watermark — is the one pattern state a twin reconstructs
    // exactly (identical load code path), so truncating to it keeps post-OP
    // stepping bitwise equal to a fresh engine handed the same state.
    if (this._mnaLoadPatternWatermark !== undefined) {
      this.mna.restorePatternCheckpoint?.(this._mnaLoadPatternWatermark);
    }
    // If a mid-run static-base rebuild raised the backend's truncation floor
    // above the watermark, the call above was a silent no-op; falling back
    // to the entry checkpoint still strips the ladder-only pattern growth
    // (twin equality is unattainable after such a rebuild, but OP calls must
    // never permanently enlarge the pattern either way). After a successful
    // watermark truncation this second call is a no-op by construction.
    if (entryPatternCheckpoint !== undefined) {
      this.mna.restorePatternCheckpoint?.(entryPatternCheckpoint);
    }
    this._commitDcOperatingPointState(method !== "pseudo-transient");
    return {
      converged: true,
      method,
      iterations: counters.iterations,
      regimeIterations: counters.regimeIterations,
      netV: { ...this.netV },
    };
  }

  /**
   * Stage a — direct dc solve at the committed regimes. Regime and latch
   * state machines (op-amp saturation, regulator CC/dropout, bench_psu CC,
   * 555 SR, sequential logic) commit post-solve, so one solve can invalidate
   * the active set it was stamped with; re-solve until the committed picture
   * stops changing. An astable latch has no DC fixed point at all, so
   * hitting the cap still accepts the last converged solve (its regimes are
   * self-consistent for one of the two alternating phases) instead of
   * failing the stage.
   */
  private _dcRegimeSettle(maxOuterRegimeIters: number, counters: DcOpCounters): boolean {
    this._homotopyGminG = 0;
    this._homotopySourceScale = 1;
    let psuSettled = true;
    for (let outer = 0; outer < maxOuterRegimeIters; outer++) {
      const before = this._dcCommittedRegimeSignature();
      const psuBefore = this._benchPsuRegimeSignature();
      this._solve(DC_OP_COMPANION_H);
      counters.iterations += this.lastIters;
      counters.regimeIterations += 1;
      if (!this.lastConverged) return false;
      if (this._dcCommittedRegimeSignature() === before) return true;
      psuSettled = this._benchPsuRegimeSignature() === psuBefore;
    }
    // A bench supply still letting go and taking back at the cap has no
    // operating point at this stage (unlike an astable latch, whose last
    // phase is self-consistent): decline it rather than accept a supply
    // caught mid-switch.
    return psuSettled;
  }

  /** Committed let-go / CC / CV regime of every bench supply. */
  private _benchPsuRegimeSignature(): string {
    let sig = "";
    for (const comp of this._benchPsuComponents) {
      sig += `${comp.id}=${this.state.icState.get(comp.id)?.reg ?? 0};`;
    }
    return sig;
  }

  /**
   * Fingerprint of the committed regime/latch state consulted by _stampAll.
   * Continuous icState slots (branch currents, settled pole voltages) rest
   * across repeated 1 ps solves at a fixed instant; quantising to 1e-9 keeps
   * the fingerprint stable there while any genuine discrete transition
   * (regime enums, latch bits, counters) moves by >= 1. One deliberate
   * exception: a mid-slew op-amp pole moves ~slewRate * 1 ps per solve —
   * hundreds of quanta — so circuits carrying such a pole exhaust
   * maxOuterRegimeIters and take _dcRegimeSettle's accept-last-converged
   * exit. That is the documented DC_OP_COMPANION_H hold semantics (the OP is
   * the resting point GIVEN the carried device state, poles included), paid
   * for as a bounded settle budget rather than a wrong answer.
   */
  private _dcCommittedRegimeSignature(): string {
    const q = (value: number): string =>
      Number.isFinite(value) ? String(Math.round(value * 1e9)) : String(value);
    const parts: string[] = [];
    for (const key of Object.keys(this.digitalState).sort()) {
      parts.push(key, q(this.digitalState[key] ?? 0));
    }
    for (const id of [...this.state.ne555s.keys()].sort()) {
      parts.push(id, this.state.ne555s.get(id)?.outHigh ? "1" : "0");
    }
    for (const id of [...this.state.relays.keys()].sort()) {
      parts.push(id, this.state.relays.get(id)?.energized ? "1" : "0");
    }
    for (const id of [...this.state.icState.keys()].sort()) {
      parts.push(id);
      const slots = this.state.icState.get(id) ?? {};
      for (const slot of Object.keys(slots).sort()) {
        parts.push(slot, q(slots[slot] ?? 0));
      }
    }
    return parts.join("\0");
  }

  /** One homotopy rung: a converged _solve at the given overlay strength. */
  private _homotopyRungConverged(
    gminG: number,
    sourceScale: number,
    counters: DcOpCounters,
  ): boolean {
    this._homotopyGminG = gminG;
    this._homotopySourceScale = sourceScale;
    // Rung voltages are physically meaningless waypoints of the overlaid
    // system, so sequential logic must not observe them: a 1e-2 S gmin rung
    // sags every driven-HIGH line toward ground and the next rung releases
    // it — a phantom clock edge that would advance counters/latch bits with
    // simTime frozen. Digital state holds across every rung (this is the
    // single chokepoint for gmin, source, bisect, and rescue rungs); the
    // settle pass after ladder success — or the seed re-solve in the rescue
    // path — reconciles it against true-system voltages exactly the way a
    // directly converged solve would have.
    const priorDigitalHold = this._dcDigitalHold;
    this._dcDigitalHold = true;
    try {
      this._solve(DC_OP_COMPANION_H);
    } finally {
      this._dcDigitalHold = priorDigitalHold;
    }
    counters.iterations += this.lastIters;
    // A failed rung is a rejected trial: netV keeps the last successful
    // rung, which is exactly the warm start the retreat/bisect path wants.
    return this.lastConverged;
  }

  /**
   * Stage b — gmin stepping. A strong every-node-to-ground conductance makes
   * any circuit nearly linear; walking it down a decade at a time drags the
   * iterate along a continuous solution path to the unloaded system. On a
   * rung failure, retreat to the half-decade point between the last success
   * and the failure (geometric mean), then retry the failed rung once; a
   * second failure fails the stage.
   */
  private _homotopyGminLadder(counters: DcOpCounters): boolean {
    // Virtual predecessor one decade above the first rung so a first-rung
    // failure still has a well-defined half-decade retreat.
    let lastSuccessG = 1e-1;
    for (const g of DC_OP_GMIN_LADDER) {
      if (!this._homotopyRungConverged(g, 1, counters)) {
        // The terminal 0 rung has no geometric midpoint; bisect as if it
        // were the next decade down, preserving the half-decade spacing.
        const bisectG = Math.sqrt(lastSuccessG * (g > 0 ? g : lastSuccessG * 0.1));
        if (!this._homotopyRungConverged(bisectG, 1, counters)) return false;
        if (!this._homotopyRungConverged(g, 1, counters)) return false;
      }
      if (g > 0) lastSuccessG = g;
    }
    return true;
  }

  /**
   * Stage c — source stepping under a pinned mild gmin load. Anchors at
   * scale 0 (every independent source dead — the most docile system there
   * is), then ramps all drives together in adaptive increments: halve on
   * failure, double on success, floored at 1/1024 of full drive.
   */
  private _homotopySourceLadder(counters: DcOpCounters): boolean {
    if (!this._homotopyRungConverged(DC_OP_SOURCE_STEP_GMIN_G, 0, counters)) return false;
    let scale = 0;
    let increment = 0.1;
    while (scale < 1) {
      const candidate = Math.min(1, scale + increment);
      if (this._homotopyRungConverged(DC_OP_SOURCE_STEP_GMIN_G, candidate, counters)) {
        scale = candidate;
        increment *= 2;
      } else {
        increment /= 2;
        // Below 1/1024 of full drive the continuation is stuck on a turning
        // point that source ramping cannot round; hand over to the next stage.
        if (increment < 1 / 1024) return false;
      }
    }
    // The full-drive point still carries the pinned gmin load, so it is not
    // yet a solution of the true system; finish with the overlay removed.
    return this._homotopyRungConverged(0, 1, counters);
  }

  /**
   * Stage d — pseudo-transient continuation with physical companion
   * stamping. Backward Euler is L-stable, so growing pseudo-steps damp
   * oscillatory modes instead of amplifying them and the trajectory parks at
   * an operating point without the trajectory itself needing to be accurate.
   * simTime never advances: pseudo-time is not physical time. That includes
   * the sources — _waveformSampleTime pins clock/pulse/signal-gen sampling
   * to the OP instant while _dcPhysicalTimeHold is set, so a growing h never
   * stamps (or lets _updateDigitalState read) a source phase up to 1 ms past
   * the instant the caller asked about. Digital/regime state otherwise keeps
   * co-settling here: the relaxation needs gate outputs and latches to
   * follow the trajectory to reach a mixed-signal fixed point.
   */
  private _dcPseudoTransient(counters: DcOpCounters): boolean {
    let h = DC_OP_PTA_H_MIN_S;
    let stepsAtThisH = 0;
    let previousNetV: Record<string, number> = { ...this.netV };
    for (let attempts = 0; attempts < DC_OP_PTA_STEP_BUDGET; attempts++) {
      // Every pseudo-step is a discontinuity-grade BE step; trap history
      // must never form across a non-physical trajectory.
      this._beNextStep = true;
      this._solve(h);
      counters.iterations += this.lastIters;
      if (!this.lastConverged) {
        // Rejected trial keeps the trusted state; retry a decade gentler.
        h = Math.max(1e-12, h / 10);
        stepsAtThisH = 0;
        continue;
      }
      let movement = 0;
      for (const [netId, v] of Object.entries(this.netV)) {
        const delta = Math.abs(v - (previousNetV[netId] ?? 0));
        if (delta > movement) movement = delta;
      }
      previousNetV = { ...this.netV };
      // Settlement is only meaningful at full pseudo-step size: far from the
      // point a 1 ns step also moves almost nothing.
      if (h >= DC_OP_PTA_H_MAX_S && movement < DC_OP_PTA_SETTLE_V) return true;
      stepsAtThisH += 1;
      if (h < DC_OP_PTA_H_MAX_S && stepsAtThisH >= DC_OP_PTA_STEPS_PER_H) {
        h = Math.min(DC_OP_PTA_H_MAX_S, h * 10);
        stepsAtThisH = 0;
      }
    }
    return false;
  }

  /**
   * Assemble the dc-mode system matrix (the Newton Jacobian) at iterate x
   * into a plain dense array by replaying the stamp pass through a
   * recording facade. This is deliberately backend-independent: dense and
   * sparse runs replay the identical stamp order into the same flat array,
   * so every stability decision below is bit-identical across backends.
   * dc stamping is forced for the duration so the screen always measures
   * the true DC Jacobian — the pseudo-transient stage's candidate was
   * produced under BE companion stamping, where a capacitor's 1 ps
   * companion conductance would mask any resistive instability.
   */
  private _dcExtractSystemMatrix(x: Float64Array): Float64Array | null {
    const n = this.mna.size;
    const matrix = new Float64Array(n * n);
    const recorder: LinearSystem = {
      size: n,
      lastSolveInfo: {
        singular: false,
        illConditioned: false,
        rank: n,
        minScaledPivot: 0,
        maxResidual: 0,
        relativeResidual: 0,
        nonFinite: false,
      },
      factorizationCount: 0,
      factorizationReuseCount: 0,
      determinantSign: () => 0,
      clear: () => { /* recording only */ },
      add: (row, col, val) => { matrix[row * n + col] += val; },
      addB: () => { /* the screen needs the matrix, not the RHS */ },
      captureBase: () => { /* recording only */ },
      resetToBase: () => { /* recording only */ },
      solve: () => new Float64Array(n),
      solveRhs: () => new Float64Array(n),
    };
    const realMna = this.mna;
    const priorDcMode = this._dcSolveMode;
    const priorGmin = this._homotopyGminG;
    const priorScale = this._homotopySourceScale;
    try {
      this.mna = recorder;
      this._dcSolveMode = true;
      this._homotopyGminG = 0;
      this._homotopySourceScale = 1;
      // Replay of _rebuildStaticStampBase: RSHUNT, the isolated-section
      // anchors, the held returns and ideal-source incidence, then the static components,
      // then the dynamic pass.
      for (let row = 0; row < this.nodeCount; row++) {
        recorder.add(row, row, NODE_RSHUNT_G);
      }
      for (const row of [...this._isolatedSectionAnchorRows, ...this._heldReturns.keys()]) {
        recorder.add(row, row, ISOLATED_SECTION_ANCHOR_G);
      }
      for (const componentId of this._staticIdealSourceIds) {
        const component = this._componentById.get(componentId);
        const branch = this.vsrcIdx.get(componentId);
        if (!component || branch === undefined) continue;
        stampVSource(
          recorder,
          this._pinNode(component.id, component.pins[0]!.id),
          this._pinNode(component.id, component.pins[1]!.id),
          branch,
          0,
        );
      }
      this._stampAll(DC_OP_COMPANION_H, x, this._staticStampComponents);
      this._stampAll(DC_OP_COMPANION_H, x);
      return matrix;
    } catch {
      // A stamp failure here must never poison the accepted solve; the
      // screen simply reports itself inapplicable.
      return null;
    } finally {
      this.mna = realMna;
      this._dcSolveMode = priorDcMode;
      this._homotopyGminG = priorGmin;
      this._homotopySourceScale = priorScale;
    }
  }

  /**
   * Sign of det(A + g·P) with P the identity on node rows, zero on source
   * branch rows. Row equilibration (a positive scaling of det) plus
   * partial-pivot elimination tracking swaps keeps the computation
   * overflow-free while preserving exactly the sign. Returns 0 when the
   * shifted matrix is numerically singular — callers treat that as
   * "screen inconclusive", never as instability.
   */
  private _dcShiftedDetSign(matrix: Float64Array, gShift: number): number {
    const n = this.mna.size;
    const lu = new Float64Array(matrix);
    if (gShift !== 0) {
      for (let row = 0; row < this.nodeCount; row++) {
        lu[row * n + row] += gShift;
      }
    }
    let sign = 1;
    for (let row = 0; row < n; row++) {
      let max = 0;
      for (let col = 0; col < n; col++) {
        max = Math.max(max, Math.abs(lu[row * n + col]));
      }
      if (!(max > 0) || !Number.isFinite(max)) return 0;
      const scale = 1 / max;
      for (let col = 0; col < n; col++) {
        lu[row * n + col] *= scale;
      }
    }
    for (let col = 0; col < n; col++) {
      let pivotRow = col;
      let maxVal = Math.abs(lu[col * n + col]);
      for (let row = col + 1; row < n; row++) {
        const value = Math.abs(lu[row * n + col]);
        if (value > maxVal) {
          maxVal = value;
          pivotRow = row;
        }
      }
      // Relative to the equilibrated (order-1) rows this is far below any
      // healthy pivot; a smaller one means "too close to singular to trust
      // a sign", which the screen maps to inconclusive.
      if (!(maxVal > 1e-12) || !Number.isFinite(maxVal)) return 0;
      if (pivotRow !== col) {
        sign = -sign;
        for (let k = col; k < n; k++) {
          const tmp = lu[col * n + k];
          lu[col * n + k] = lu[pivotRow * n + k];
          lu[pivotRow * n + k] = tmp;
        }
      }
      const pivot = lu[col * n + col];
      if (pivot < 0) sign = -sign;
      for (let row = col + 1; row < n; row++) {
        const multiplier = lu[row * n + col] / pivot;
        if (multiplier === 0) continue;
        for (let k = col + 1; k < n; k++) {
          lu[row * n + k] -= multiplier * lu[col * n + k];
        }
      }
    }
    return sign;
  }

  /**
   * Run the determinant pencil screen (see DC_OP_STABILITY_MAX_SIZE) on the
   * committed iterate. "unknown" means the screen is inapplicable (system
   * too large, no committed iterate, or a numerically singular pencil
   * endpoint) and is treated as acceptance by callers — the screen only
   * ever downgrades a provably unstable point.
   */
  private _dcCandidateStability(): {
    verdict: "stable" | "unstable" | "unknown";
    matrix: Float64Array | null;
    gBig: number;
  } {
    const n = this.mna.size;
    if (n === 0 || n > DC_OP_STABILITY_MAX_SIZE || this.nodeCount === 0) {
      return { verdict: "unknown", matrix: null, gBig: 0 };
    }
    const x = this._lastX;
    if (!x || x.length !== n) return { verdict: "unknown", matrix: null, gBig: 0 };
    const matrix = this._dcExtractSystemMatrix(x);
    if (!matrix) return { verdict: "unknown", matrix: null, gBig: 0 };
    let maxAbs = 0;
    for (const value of matrix) {
      const magnitude = Math.abs(value);
      if (magnitude > maxAbs) maxAbs = magnitude;
    }
    if (!(maxAbs > 0) || !Number.isFinite(maxAbs)) {
      return { verdict: "unknown", matrix: null, gBig: 0 };
    }
    // Beyond every finite pencil eigenvalue (Gershgorin-style bound with a
    // wide safety factor). p(g) has constant sign past its largest real
    // root, so overshooting costs nothing.
    const gBig = 1e6 * n * maxAbs;
    const signAtZero = this._dcShiftedDetSign(matrix, 0);
    const signAtInfinity = this._dcShiftedDetSign(matrix, gBig);
    if (signAtZero === 0 || signAtInfinity === 0) {
      return { verdict: "unknown", matrix, gBig };
    }
    return {
      verdict: signAtZero === signAtInfinity ? "stable" : "unstable",
      matrix,
      gBig,
    };
  }

  /**
   * Dense equilibrated partial-pivot LU over a shifted copy of the screen
   * matrix, packaged as a solve closure for the inverse iteration below.
   * Local on purpose: it must be bit-identical across linear backends, and
   * the pencil shift g·P is not expressible through the stamp interface.
   */
  private _dcDenseSolveFactory(
    matrix: Float64Array,
    gShift: number,
  ): ((rhs: Float64Array) => Float64Array | null) | null {
    const n = this.mna.size;
    const lu = new Float64Array(matrix);
    if (gShift !== 0) {
      for (let row = 0; row < this.nodeCount; row++) {
        lu[row * n + row] += gShift;
      }
    }
    const rowScale = new Float64Array(n);
    for (let row = 0; row < n; row++) {
      let max = 0;
      for (let col = 0; col < n; col++) {
        max = Math.max(max, Math.abs(lu[row * n + col]));
      }
      if (!(max > 0) || !Number.isFinite(max)) return null;
      const scale = 1 / max;
      rowScale[row] = scale;
      for (let col = 0; col < n; col++) {
        lu[row * n + col] *= scale;
      }
    }
    const pivots = new Int32Array(n);
    for (let col = 0; col < n; col++) {
      let pivotRow = col;
      let maxVal = Math.abs(lu[col * n + col]);
      for (let row = col + 1; row < n; row++) {
        const value = Math.abs(lu[row * n + col]);
        if (value > maxVal) {
          maxVal = value;
          pivotRow = row;
        }
      }
      // Unlike the det-sign pass, a tiny (but nonzero) pivot is fine here:
      // inverse iteration WANTS a nearly singular shift — the solve blows
      // up along precisely the eigenvector being sought, and the caller
      // renormalizes. Only exact zero/non-finite pivots are fatal.
      if (maxVal === 0 || !Number.isFinite(maxVal)) return null;
      pivots[col] = pivotRow;
      if (pivotRow !== col) {
        for (let k = 0; k < n; k++) {
          const tmp = lu[col * n + k];
          lu[col * n + k] = lu[pivotRow * n + k];
          lu[pivotRow * n + k] = tmp;
        }
      }
      const pivot = lu[col * n + col];
      for (let row = col + 1; row < n; row++) {
        const multiplier = lu[row * n + col] / pivot;
        lu[row * n + col] = multiplier;
        if (multiplier === 0) continue;
        for (let k = col + 1; k < n; k++) {
          lu[row * n + k] -= multiplier * lu[col * n + k];
        }
      }
    }
    return (rhs: Float64Array): Float64Array | null => {
      const work = new Float64Array(n);
      for (let row = 0; row < n; row++) {
        work[row] = rhs[row] * rowScale[row];
      }
      for (let col = 0; col < n; col++) {
        const pivotRow = pivots[col];
        if (pivotRow !== col) {
          const tmp = work[col];
          work[col] = work[pivotRow];
          work[pivotRow] = tmp;
        }
      }
      for (let row = 0; row < n; row++) {
        let sum = work[row];
        for (let col = 0; col < row; col++) {
          sum -= lu[row * n + col] * work[col];
        }
        work[row] = sum;
      }
      for (let row = n - 1; row >= 0; row--) {
        let sum = work[row];
        for (let col = row + 1; col < n; col++) {
          sum -= lu[row * n + col] * work[col];
        }
        work[row] = sum / lu[row * n + row];
        if (!Number.isFinite(work[row])) return null;
      }
      return work;
    };
  }

  /**
   * Approximate the growing real eigenmode of a rejected saddle. The
   * det-sign change of p(g) on (0, gBig] is bisected down to the unstable
   * pencil eigenvalue, then a few steps of inverse iteration with that
   * shift pull out its eigenvector. Returned max-norm-1 on node rows with
   * a canonical orientation (largest-magnitude entry positive) so escape
   * kicks are bit-reproducible run to run.
   */
  private _dcUnstableDirection(
    matrix: Float64Array,
    gBig: number,
  ): Float64Array | null {
    const n = this.mna.size;
    const signAtZero = this._dcShiftedDetSign(matrix, 0);
    if (signAtZero === 0) return null;
    let low = 0;
    let high = gBig;
    for (let iter = 0; iter < 60; iter++) {
      const mid = 0.5 * (low + high);
      if (!(mid > low) || !(mid < high)) break;
      const signAtMid = this._dcShiftedDetSign(matrix, mid);
      // A singular midpoint IS the eigenvalue; tighten onto it from above.
      if (signAtMid === 0 || signAtMid !== signAtZero) {
        high = mid;
      } else {
        low = mid;
      }
    }
    // The bracket midpoint sits close enough to the eigenvalue for inverse
    // iteration to converge in a handful of steps, while staying far
    // enough from exact singularity for the factorization to complete.
    const shift = 0.5 * (low + high);
    const solve = this._dcDenseSolveFactory(matrix, shift);
    if (!solve) return null;
    let direction = new Float64Array(n);
    for (let row = 0; row < this.nodeCount; row++) direction[row] = 1;
    for (let step = 0; step < 8; step++) {
      const rhs = new Float64Array(n);
      for (let row = 0; row < this.nodeCount; row++) {
        rhs[row] = direction[row];
      }
      const next = solve(rhs);
      if (!next) return null;
      let maxComponent = 0;
      for (let row = 0; row < this.nodeCount; row++) {
        const magnitude = Math.abs(next[row]);
        if (magnitude > maxComponent) maxComponent = magnitude;
      }
      if (!(maxComponent > 0) || !Number.isFinite(maxComponent)) return null;
      const inv = 1 / maxComponent;
      direction = new Float64Array(n);
      for (let row = 0; row < this.nodeCount; row++) {
        direction[row] = next[row] * inv;
      }
    }
    let anchorRow = 0;
    let anchorAbs = 0;
    for (let row = 0; row < this.nodeCount; row++) {
      const magnitude = Math.abs(direction[row]);
      if (magnitude > anchorAbs) {
        anchorAbs = magnitude;
        anchorRow = row;
      }
    }
    if (!(anchorAbs > 0)) return null;
    if (direction[anchorRow] < 0) {
      for (let row = 0; row < this.nodeCount; row++) {
        direction[row] = -direction[row];
      }
    }
    return direction;
  }

  /**
   * Gate applied to every ladder-stage acceptance: pass the stability
   * screen, or escape the saddle by kicking the iterate along its growing
   * eigenmode and re-settling. A successful escape is accepted within the
   * same stage (the re-settled point is a true-system solution found by
   * that stage's iterate). Failure restores the saddle iterate so the next
   * ladder stage starts from the same trusted state it would have today.
   *
   * Known stage-d limitation: this gate runs with whatever stamping mode the
   * stage used, and stage d arrives with _dcSolveMode off, so the kick
   * re-settle solves stamp capacitors as their 1 ps companions (~C/1e-12
   * siemens holds pinned at the saddle voltages) rather than dc opens. A
   * saddle held by a commutating capacitor bridging the switching nodes can
   * therefore absorb every kick and re-converge onto itself, failing the
   * whole OP instead of escaping. That outcome is fail-safe (the saddle is
   * rejected, never committed); re-settling in dc mode here would make the
   * escape effective for those circuits but requires the dc-mode inductor
   * commit as well — a deliberate tradeoff, revisit if a real circuit hits
   * it.
   */
  private _dcAcceptStableOrEscape(
    maxOuterRegimeIters: number,
    counters: DcOpCounters,
  ): boolean {
    const screen = this._dcCandidateStability();
    if (screen.verdict !== "unstable") return true;
    if (!screen.matrix) return false;
    const direction = this._dcUnstableDirection(screen.matrix, screen.gBig);
    if (!direction) return false;
    // Kick magnitudes scale with the point's own voltage span so a 3.3 V
    // logic latch and a 24 V industrial one get proportionate shoves.
    let span = 1;
    for (const value of Object.values(this.netV)) {
      if (Number.isFinite(value)) span = Math.max(span, Math.abs(value));
    }
    const saddleNetV = { ...this.netV };
    for (const scale of DC_OP_ESCAPE_KICK_SCALES) {
      for (const orientation of [1, -1] as const) {
        const attempt = this.saveState();
        const kicked: Record<string, number> = { gnd: 0 };
        for (const [netId, row] of this.nodeIdx) {
          const base = saddleNetV[netId] ?? 0;
          const component =
            row >= 0 && row < this.nodeCount ? direction[row] : 0;
          kicked[netId] = base + orientation * scale * span * component;
        }
        this.netV = kicked;
        if (
          this._dcRegimeSettle(maxOuterRegimeIters, counters)
          && this._dcCandidateStability().verdict !== "unstable"
        ) {
          return true;
        }
        this.restoreState(attempt);
      }
    }
    return false;
  }

  /**
   * Commit an accepted operating point the way an accepted solve would.
   * _solve already committed netV/elementI and the digital/regime state from
   * the final converged rung; what remains is the capacitor/inductor and
   * electromechanical-winding state that dc stamping deliberately did not
   * integrate, plus the histories the A2 trapezoidal method reads.
   */
  private _commitDcOperatingPointState(viaDcStamps: boolean): void {
    if (!this.circuit) return;
    const x = this._lastX;
    for (const comp of this.circuit.components) {
      if (comp.pins.length < 2) continue;
      // Electromechanical windings (relay coil, dc_motor, stepper coils) get
      // the same DC normalisation as plain inductors: their dc-mode stamps
      // were R-only shorts, so the solved terminal voltages map 1:1 onto DC
      // winding currents. Their own commitState paths cannot produce these —
      // dc_motor/stepper are physical-time-held during the ladder and the
      // relay's companion formula holds the entry current at the 1 ps
      // companion interval — and pseudo-transient reached the point through
      // real BE companions, so (exactly like inductors below) the settled
      // currents are already correct there and must not be recomputed.
      if (viaDcStamps && x && comp.kind === "relay") {
        const vCoil = this._vAt(x, this._pinNode(comp.id, "coil_a"))
          - this._vAt(x, this._pinNode(comp.id, "coil_b"));
        const coilR = Math.max(1, Number(comp.params.coilR ?? 70));
        const prev = this.state.relays.get(comp.id) ?? { iCoil: 0, energized: false };
        const iCoil = vCoil / coilR;
        this.state.relays.set(comp.id, { ...prev, iCoil });
        // The element-current pass ran before this normalisation and read
        // the held map entry; republish so the OP readout matches (same
        // treatment as the inductor branch below).
        this.elementI[comp.id] = iCoil;
        continue;
      }
      if (viaDcStamps && x && comp.kind === "dc_motor") {
        const vWinding = this._vAt(x, this._pinNode(comp.id, "m1"))
          - this._vAt(x, this._pinNode(comp.id, "m2"));
        const windingR = Math.max(0.001, Number(comp.params.windingR ?? 5));
        const Ke = Number(comp.params.Ke ?? 0.01);
        const prev = this.state.motors.get(comp.id) ?? { iWinding: 0, omega: 0 };
        // Rotor speed is held physical-time state; only the electrical
        // current is normalised to the DC meaning of the R + back-EMF stamp.
        const iWinding = (vWinding - Ke * prev.omega) / windingR;
        this.state.motors.set(comp.id, { ...prev, iWinding });
        this.elementI[comp.id] = iWinding;
        continue;
      }
      if (viaDcStamps && x && comp.kind === "stepper") {
        const coilR = Math.max(0.001, Number(comp.params.coilR ?? 10));
        const vA = this._vAt(x, this._pinNode(comp.id, "a1"))
          - this._vAt(x, this._pinNode(comp.id, "a2"));
        const vB = this._vAt(x, this._pinNode(comp.id, "b1"))
          - this._vAt(x, this._pinNode(comp.id, "b2"));
        const prev = this.state.steppers.get(comp.id)
          ?? { iA: 0, iB: 0, phase: -1, lastKnownPhase: -1, position: 0 };
        // Phase/position stay held: they are step-counting mechanics, and an
        // OP is a bias solve, not a motion interval.
        const iA = vA / coilR;
        const iB = vB / coilR;
        this.state.steppers.set(comp.id, { ...prev, iA, iB });
        this.elementI[comp.id] = Math.abs(iA) + Math.abs(iB);
        continue;
      }
      if (comp.kind !== "capacitor" && comp.kind !== "inductor") continue;
      const a = this._pinNode(comp.id, comp.pins[0].id);
      const b = this._pinNode(comp.id, comp.pins[1].id);
      const terminalVoltage = x ? this._vAt(x, a) - this._vAt(x, b) : 0;
      if (comp.kind === "capacitor") {
        // Series current is zero at DC, so the ESR drop vanishes and the
        // internal capacitor voltage equals the terminal voltage. Only the
        // declared leakage shunt carries current at the point.
        this.state.caps.set(comp.id, terminalVoltage);
        this.state.capsI.set(comp.id, 0);
        const leakageCurrent = parallelLossCurrent(
          terminalVoltage,
          parallelLossResistance(modelParam(comp, "leakageResistance", 0)),
        );
        this.state.capCurrents.set(comp.id, leakageCurrent);
        this.elementI[comp.id] = leakageCurrent;
      } else {
        if (viaDcStamps) {
          // The dc stamp was exactly R = max(dcr, 1e-6), so the solved
          // terminal voltage maps 1:1 onto the DC winding current.
          const dcr = seriesLossResistance(modelParam(comp, "dcr", 0));
          const windingCurrent = terminalVoltage / Math.max(dcr, 1e-6);
          this.state.inds.set(comp.id, windingCurrent);
          this.elementI[comp.id] = windingCurrent + parallelLossCurrent(
            terminalVoltage,
            parallelLossResistance(modelParam(comp, "coreLossResistance", 0)),
          );
        }
        // Pseudo-transient reached the point through real BE companions, so
        // state.inds already holds the settled winding current there —
        // recomputing it from the ~zero terminal drop of an ideal coil would
        // destroy it. The A2 terminal-voltage history is refreshed either way.
        this.state.indsV.set(comp.id, terminalVoltage);
      }
    }
    // An OP commit is a discontinuity for the trapezoidal history: whatever
    // came before, the next accepted step must re-anchor on backward Euler.
    this._beNextStep = true;
  }

  /**
   * Wave A3 seed rescue: when load()'s 1 ps seed fails, walk the same gmin
   * and source-stepping ladders dcOperatingPoint uses — but at the seed's
   * own companion stamping (NOT dc mode), preserving its hold-the-initial-
   * conditions semantics. Success ends with one plain warm-started re-solve
   * of the unmodified seed system, so a rescued load commits the same single
   * full post-solve update pass (digital state included) a first-try
   * converged seed would have; total failure restores the failed-seed state,
   * i.e. today's quiet give-up. Reached only when this.lastConverged is
   * false, so circuits whose seed converges never enter this path
   * (bit-identity guarantee).
   */
  private _rescueSeedOperatingPoint(): void {
    const entry = this.saveState();
    // Rescue rungs can stamp positions ordinary seeding never discovers
    // (regime flips at partial drive); on give-up the sparse pattern must
    // roll back with the state, or the quiet failure would still leave a
    // permanently enlarged pattern behind (see dcOperatingPoint for why
    // pattern membership is numerics, not bookkeeping).
    const entryPatternCheckpoint = this.mna.patternCheckpoint?.();
    const counters: DcOpCounters = { iterations: 0, regimeIterations: 0 };
    let rescued = false;
    try {
      this._newtonMaxIterOverride = DC_OP_NEWTON_MAX_ITER;
      this._stopNewtonWhenRepeating = true;
      // Rungs hold physical time exactly like dcOperatingPoint's: a rescue
      // is still a solve of the present instant, not a physical interval.
      this._dcPhysicalTimeHold = true;
      rescued = this._homotopyGminLadder(counters);
      if (!rescued) rescued = this._homotopySourceLadder(counters);
    } catch (error) {
      // Mirror dcOperatingPoint's throw contract: never let an exception
      // escape load() with the engine abandoned at a homotopy anchor.
      this.restoreState(entry);
      if (entryPatternCheckpoint !== undefined) {
        this.mna.restorePatternCheckpoint?.(entryPatternCheckpoint);
      }
      this.mna.invalidateFactorization?.();
      throw error;
    } finally {
      this._homotopyGminG = 0;
      this._homotopySourceScale = 1;
      this._newtonMaxIterOverride = null;
      this._stopNewtonWhenRepeating = false;
      this._dcPhysicalTimeHold = false;
    }
    if (rescued) {
      // The rungs held digital and physical-time state, but a genuinely
      // converged seed commits one full post-solve update pass. Re-solving
      // the unmodified seed system from its own solution (controls are back
      // at their defaults, so this IS the plain seed solve, warm-started)
      // performs exactly that pass — without it, a rescued load would carry
      // pre-seed digital levels against post-rescue voltages.
      this._solve(DC_OP_COMPANION_H);
      rescued = this.lastConverged;
    }
    // The snapshot carries the failed-seed diagnostics, so restoring it
    // reproduces the pre-rescue engine exactly, lastConverged=false included
    // (the factorization invalidation drops rung pivot memory the pattern
    // checkpoint cannot express — see dcOperatingPoint's failure path).
    if (!rescued) {
      this.restoreState(entry);
      if (entryPatternCheckpoint !== undefined) {
        this.mna.restorePatternCheckpoint?.(entryPatternCheckpoint);
      }
      this.mna.invalidateFactorization?.();
    }
  }

  // ─── Simulation stepping ───────────────────────────────────────────────

  /**
   * Advance simulation by h seconds.
   *
   * When a NE555 is present: takes a trial full step, checks whether the
   * THR or TRIG node crossed the 1/3·VCC or 2/3·VCC threshold during the
   * step, and if so rolls back and re-solves in two sub-steps split at the
   * estimated crossing time. This keeps the 555 SR-flip output transition
   * aligned with the actual physical crossing rather than lagging by a
   * full step.
   */
  step(h: number): void {
    // Whether this step is at the hosts' floor is a question about the host's
    // h, not about the shorter sub-steps the 555 split solves within it.
    this._stepAtHostFloor = isAtHostFloor(h);
    this._stepStart = { time: this.simTime, power: null };
    this._powerChatter = null;
    try {
      this._stepSolves(h);
      if (!this.lastConverged && this._powerChatter !== null) this._latchPowerChatter(this._powerChatter);
    } finally {
      this._powerChatter = null;
      this._stepAtHostFloor = false;
      this._stepStart = null;
    }
  }

  private _stepSolves(h: number): void {
    if (!this.circuit) return;
    const record = this._beginStepRecord(h);
    this._drivesInStep = false;
    this._solveInterval(h);
    if (!this.lastConverged) return;
    record.latched = record.before !== null && this._latchedPartsMoved();
    this._advanceMcusAfterAcceptedSolve(record);
    // One accepted step re-anchors the trap history; failed solves above
    // return with the flag intact so the retry stamps the same method.
    this._beNextStep = this._drivesInStep;
  }

  /** Solves the next h seconds, split at a 555's crossing, without running the boards. */
  private _solveInterval(h: number): void {
    const has555 = this._hasNe555;

    if (!has555) {
      this._solveSegment(h);
      if (this.lastConverged) this.simTime += h;
      return;
    }

    // Snapshot pre-step voltages and 555 state for crossing detection.
    const preNetV = { ...this.netV };
    const preNe555s = new Map(this.state.ne555s);
    const snap = this.saveState();

    this._solveSegment(h);

    // A failed electrical trial is not a physical interval. In particular, do
    // not sample inputs or advance an external CPU that saveState cannot rewind.
    if (!this.lastConverged) {
      this._restoreFailedSplitTrial(snap);
      return;
    }

    const frac = this._find555CrossingFrac(preNetV, preNe555s);
    if (frac === null) {
      this.simTime = snap.simTime + h;
      return;
    }

    // Roll back, split at the threshold crossing.
    this.restoreState(snap);
    this.simTime = snap.simTime;

    this._solveSegment(h * frac);
    if (!this.lastConverged) {
      this._restoreFailedSplitTrial(snap);
      return;
    }
    this.simTime = snap.simTime + h * frac;

    // The 555 output flips at the sub-step boundary just solved, so the
    // post-crossing sub-step stamps a step discontinuity: integrate it with
    // backward Euler in trap mode. A failed sub-solve restores the pre-step
    // flag via the snapshot inside _restoreFailedSplitTrial.
    this._beNextStep = true;

    let rest = h * (1 - frac);
    if (this.captureStepBreakpoints) {
      const guard = Math.min(NE555_GUARD_STEP_S, rest / 2);
      if (!this._ne555Switched(preNe555s)) {
        // The split is clamped to 98% of the step, so a crossing in the last
        // 2% leaves the first sub-step short of it. Carry on to one guard
        // short of the step end and let the switch land there instead.
        this._solveSegment(rest - guard);
        if (!this.lastConverged) {
          this._restoreFailedSplitTrial(snap);
          return;
        }
        this.simTime += rest - guard;
        rest = guard;
      }
      if (this._ne555Switched(preNe555s)) {
        this._stepBreakpoints.push({ time: this.simTime, netV: { ...this.netV } });
        this._solveSegment(guard);
        if (!this.lastConverged) {
          this._restoreFailedSplitTrial(snap);
          return;
        }
        this.simTime += guard;
        rest -= guard;
        this._stepBreakpoints.push({ time: this.simTime, netV: { ...this.netV } });
      }
    }

    if (rest > 0) this._solveSegment(rest);
    if (!this.lastConverged) {
      this._restoreFailedSplitTrial(snap);
      return;
    }
    this.simTime = snap.simTime + h;
  }

  /** bench_psu let-go / take-back switches a converged solution asks for. */
  private _benchPsuSwitches(x: Float64Array): { comp: SimComponent; want: 0 | 3 }[] {
    const out: { comp: SimComponent; want: 0 | 3 }[] = [];
    for (const comp of this._benchPsuComponents) {
      const want = benchPsuSinkRegimeWanted(this._deviceCtx, comp, x);
      if (want !== null) out.push({ comp, want });
    }
    return out;
  }

  /**
   * One transient interval of length h, solved with every bench supply's
   * let-go regime frozen. When the converged endpoint asks a supply to let go
   * or take back its output, that is a crossing inside the interval, not a
   * switch at its end: roll back, solve up to the earliest crossing in the
   * old regime, switch the supplies crossing there, and solve the rest in
   * the new one (backward Euler across the discontinuity, as the 555 split
   * does). Up to BENCH_PSU_MAX_SPLITS crossings per interval; a further one
   * waits for the next interval. simTime is back at its entry value on
   * return, as after a plain _solve, and nothing outside the electrical
   * state is advanced, so a rolled-back trial stays firmware-neutral.
   */
  private _solveSegment(h: number): void {
    if (this._benchPsuComponents.length === 0) {
      this._solve(h, true);
      return;
    }
    const t0 = this.simTime;
    let remaining = h;
    // The interval's entry state. Once a split has committed its first
    // segment and switched a supply, a later failed solve must roll all of it
    // back, as _restoreFailedSplitTrial does for the 555 split, so a failed
    // trial keeps the last trusted state for direct step() callers too.
    let entry: StateSnapshot | null = null;
    try {
      for (let split = 0; ; split++) {
        const x0 = this._lastX ? new Float64Array(this._lastX) : null;
        const snap = split < BENCH_PSU_MAX_SPLITS ? this.saveState() : null;
        entry ??= snap;
        this._solve(remaining, true);
        if (!this.lastConverged) {
          if (split > 0 && entry) this._restoreFailedSplitTrial(entry);
          return;
        }
        if (!snap) return;
        const x1 = this._lastX!;
        const switches = this._benchPsuSwitches(x1);
        if (switches.length === 0) return;
        let frac = 1;
        const fracs = switches.map(({ comp, want }) =>
          benchPsuCrossingFraction(this._deviceCtx, comp, want, x0, x1));
        for (const f of fracs) frac = Math.min(frac, f);
        // Leave the new regime some of the interval, as the 555 split does.
        frac = Math.min(frac, BENCH_PSU_SPLIT_MAX_FRAC);
        const simTimeBefore = this.simTime;
        this.restoreState(snap);
        this.simTime = simTimeBefore;
        const first = remaining * frac;
        if (first > 0) {
          this._solve(first, true);
          if (!this.lastConverged) {
            this._restoreFailedSplitTrial(entry!);
            return;
          }
          this.simTime += first;
          remaining -= first;
        }
        switches.forEach(({ comp, want }, i) => {
          if (fracs[i]! <= frac + 1e-9) setBenchPsuSinkRegime(this._deviceCtx, comp, want);
        });
        this._beNextStep = true;
      }
    } finally {
      this.simTime = t0;
    }
  }

  /**
   * Commit the external CPU side of one converged electrical interval.
   *
   * The accepted endpoint is sampled first, then each powered core advances
   * exactly once. Its resulting GPIO state and ordered PinEvents are retained
   * for the next electrical interval. This explicit ordering keeps an MCU out
   * of Newton/NE555 trial solves and makes a worker retry firmware-neutral.
   * Once a model has asked for MCU input edges, each core's pin levels are
   * recorded before it steps and its edges wait for the next digital pass.
   */
  private _advanceMcusAfterAcceptedSolve(record: StepRecord<StateSnapshot>): void {
    const { h } = record;
    this._sampleArduinoInputs(record);
    const recordStarts = this._mcuInputEdgesWanted;
    if (recordStarts) this._mcuStepStartLevels = new Map();
    this._edgeWindows = record.left;
    for (const [id, mcu] of this.state.arduinos) {
      const comp = this._componentById.get(id);
      // EDGEIC6b: the BOD's hysteresis. A board held in reset stays held, not stepped, until its supply rises above
      // VBOT+ (a running board between VBOT- and VBOT+ runs on).
      const held = comp !== undefined && this._avrHeldInReset.has(id) && !this._avrReleased(comp);
      if (!comp || !this._mcuPowered(comp) || held) {
        // A core that did not step keeps the events its last powered step
        // produced — step() is the only place a core clears its own list —
        // and the decoders that read getStepPinEvents() would re-replay
        // those stale edges on every later step (a display's bit count grew
        // 32 -> 48 -> 64 after the board lost power). Fence the list at the
        // advance that skips the core: edges from a step that did not
        // happen are owed to nobody.
        mcu.clearStepPinEvents?.();
        const still = mcu.clock?.();
        if (still) this._mcuClockLost(id, mcu, still.cycles, h);
        if (comp && isArduinoBoardKind(comp.kind)) this._avrHeldInReset.add(id);
        continue;
      }
      // R176 (EDGEIC6): an AVR board that was held in reset (at or below AVR_VBOT_MINUS) is reset as the power returns
      // above AVR_VBOT_PLUS.
      // EDGEIC6b: the reset boots at this step's start, the instant a load or a source change brought the power back
      // (the core resets there too), and the board steps this step as a board loaded then does: the step runs down
      // h of its start-up hold, so it runs nothing yet.
      if (this._avrHeldInReset.delete(id)) {
        this.resetArduino(id);
        this._mcuBootSimTime.set(id, this.simTime - h + AVR_START_UP_S);
      }
      // EDGEIC5: an AVR board still in its start-up from reset runs nothing (its pins stay inputs); the core takes
      // the hold's whole cycles off its owed ones (holdStartUp), so the step the hold ends in runs only its rest, and
      // its boot time already stands that much later, so no clock is lost.
      if (recordStarts) this._mcuStepStartLevels.set(id, mcuPinLevels(mcu));
      const before = mcu.clock?.();
      // A registered clocked part this core both writes and reads gets a
      // shadow for the step (H11 readback): the core's own writes run the
      // part's replay walker inside the step and the part's output levels
      // are pushed into the core's input path, so a read between two writes
      // (shiftIn) sees the level the writes produced.
      const readback = this._readbackCandidatesFor(id);
      if (readback) this._stepMcuWithReadback(mcu, id, readback, record);
      else this._stepMcuInSync(mcu, comp, record);
      // A board that is paused now ran only part of this advance, or none of it.
      if (before && mcu.pausedAt?.() != null) {
        const after = mcu.clock!();
        this._mcuClockLost(id, mcu, after.cycles, h - (after.cycles - before.cycles) / after.hz);
      }
    }
    if (recordStarts && this._mcuStepStartLevels.size > 0) this._mcuEdgesPending = true;
    if (record.left.size > 0) this._mcuEdgesPending = true;
  }

  /**
   * What the boards need to take this step's interval back (pin-sync.ts): the
   * circuit as it stands and the edges the next solve owes its chips, copied
   * only when one of them may ask.
   */
  private _beginStepRecord(h: number): StepRecord<StateSnapshot> {
    let wanted = false;
    for (const comp of this._mcuComponents) {
      const mcu = this.state.arduinos.get(comp.id);
      if (mcu?.setStepPinSync === undefined) continue;
      let sync = this._pinSyncs.get(comp.id);
      if (!sync) this._pinSyncs.set(comp.id, (sync = this._buildPinSync(comp, mcu)));
      // Each is asked: it also takes stock of its wiring there.
      wanted = sync.wantsStart() || wanted;
    }
    if (!wanted && this.state.arduinos.size === 1) {
      return { h, before: null, latched: false, spent: 0, owed: NO_EDGES, drives: NO_DRIVES, placed: [], followed: NOTHING_FOLLOWED, left: NO_EDGES };
    }
    const owed = new Map<string, EdgeWindow>();
    if (wanted) {
      for (const [id, mcu] of this.state.arduinos) {
        // None when load() has solved since the last step: its solve replayed them.
        const start = this._mcuEdgesPending ? this._owedStartLevels(id) : undefined;
        owed.set(id, { events: this._mcuEdgesPending ? this._owedPinEvents(id) : [], start: start ?? mcuPinLevels(mcu) });
      }
    }
    // Boards run one after another, so one that solves again must see the
    // others' pins as the interval was solved, not as their own turn left them.
    const drives = new Map<string, ReadonlyMap<string, PinDriveState>>();
    if (this.state.arduinos.size > 1) {
      for (const [id, mcu] of this.state.arduinos) {
        drives.set(id, new Map(mcu.ioPins.map((pin) => [pin, mcu.pinDriveState(pin)])));
      }
    }
    if (wanted) this._noteLatchedParts();
    // The board that solves the interval again need not be the one whose drive is still to be answered.
    const answering = wanted && [...this._pinSyncs.values()].some((sync) => sync.isAnswering(h));
    return { h, before: wanted ? this.saveState() : null, latched: false, spent: 0, owed, drives, placed: [], followed: { ...NOTHING_FOLLOWED, answering }, left: new Map() };
  }

  /** The edges of a board's last step the next solve is to replay, and the levels they begin from. */
  private _owedPinEvents(id: string): readonly PinEvent[] {
    return this._edgeWindows.get(id)?.events ?? this.state.arduinos.get(id)?.getStepPinEvents() ?? SimEngine._NO_STEP_PIN_EVENTS;
  }

  private _owedStartLevels(id: string): ReadonlyMap<string, 0 | 1 | null> | undefined {
    return this._edgeWindows.get(id)?.start ?? this._mcuStepStartLevels.get(id);
  }

  /**
   * One MCU step in which a read that follows a drive change sees the circuit
   * the change leaves (pin-sync.ts). `served` pins are fed by a readback
   * shadow, which `beforeRead` brings up to date.
   */
  private _stepMcuInSync(
    mcu: MicrocontrollerCore,
    comp: SimComponent,
    record: StepRecord<StateSnapshot>,
    served: ReadonlySet<string> | null = null,
    beforeRead: (() => void) | null = null,
  ): void {
    const sync = this._pinSyncs.get(comp.id);
    if (mcu.setStepPinSync === undefined || !sync) {
      mcu.step(record.h);
      return;
    }
    const endsAt = this.simTime;
    sync.begin(record, served, beforeRead);
    mcu.setStepPinSync(sync);
    try {
      mcu.step(record.h);
    } finally {
      mcu.setStepPinSync(null);
      // The solves of an interval placed again add up to its length but for rounding.
      const placed = sync.end();
      if (placed) this.simTime = endsAt;
      this._drivesInStep ||= placed;
      this._edgeWindows = record.left;
    }
  }

  private _buildPinSync(board: SimComponent, mcu: MicrocontrollerCore): PinSync<StateSnapshot> {
    const sync = new PinSync<StateSnapshot>(board.id, mcu, this._compilePinIslands(board, mcu), {
      save: () => this.saveState(),
      restore: (snapshot) => this.restoreState(snapshot),
      now: () => this.simTime,
      solve: (h) => {
        // A drive change is a discontinuity, and the solve after it can be 1 ns long. The trapezoidal rule would take the
        // current that charges a wire in it on into the longer solves, and swing the wire from rail to rail.
        this._beNextStep = true;
        return this._solvePlacedInterval(h);
      },
      untilNextEvent: () => {
        const next = this.nextScheduledEventTime();
        return next === null ? null : next - this.simTime;
      },
      noteChips: () => this._noteLatchedParts(),
      chipsMoved: () => this._latchedPartsMoved(),
      setDrives: (drives) => {
        this._placedDrives = drives;
      },
      setEdges: (windows) => {
        this._edgeWindows = windows;
        this._mcuEdgesPending = true;
      },
      readPins: (digital, analog, snapshot) => {
        if (snapshot === undefined) return this._readBoardPins(board, digital, analog);
        const { netV } = this;
        this.netV = snapshot.netV;
        try {
          return this._readBoardPins(board, digital, analog);
        } finally {
          this.netV = netV;
        }
      },
    });
    const before = this._pinSyncsBefore.get(board.id);
    if (before?.keeps(mcu)) sync.adopt(before);
    this._pinSyncsBefore.delete(board.id);
    return sync;
  }

  /**
   * Solves h seconds of an interval taken back for a board. No host can shorten this solve when it fails, so it is
   * divided here as a host would (fixed-step.ts): the interval has been solved once, and two transistors that switched
   * over in it do so again. False when no division gets through.
   */
  private _solvePlacedInterval(h: number): boolean {
    const atFloor = this._stepAtHostFloor;
    const solve = (length: number): boolean => {
      this._stepAtHostFloor = isAtHostFloor(length);
      this._powerChatter = null;
      this._solveInterval(length);
      return this.lastConverged;
    };
    try {
      if (solve(h)) return true;
      return divideFailedStep(h, (length) => {
        this._beNextStep = true;
        return solve(length);
      }).converged;
    } finally {
      this._stepAtHostFloor = atFloor;
      // Supplies that alternate concern a step that fails, and the interval this one replaces did not.
      this._powerChatter = null;
    }
  }

  /** Whether a chip on a board's wiring latched in the solve since the last call or note (LATCHING_KINDS). */
  private _latchedPartsMoved(): boolean {
    let moved = false;
    for (const [id, part] of this._latchedParts) {
      part.running = this._noteLatched(id, part.held) ? part.running + 1 : 0;
      moved ||= part.running > 0 && part.running <= LATCHES_RUNNING;
    }
    return moved;
  }

  /** Takes what the chips hold now as known: the circuit was put back, or a step begins. */
  private _noteLatchedParts(): void {
    for (const [id, part] of this._latchedParts) this._noteLatched(id, part.held);
  }

  private _noteLatched(id: string, held: number[]): boolean {
    let moved = false;
    let i = 0;
    const slots = this.state.icState.get(id);
    for (const key in slots) {
      // Input levels kept to find the next edge, and a motor driver's rail, move no output.
      if (key.startsWith("last") || key === "vm") continue;
      const value = slots[key]!;
      if (!Object.is(held[i], value)) {
        held[i] = value;
        moved = true;
      }
      i++;
    }
    return moved;
  }

  /**
   * Which of a board's pins a drive on another can reach (see PinIsland): the
   * pins of one part join, but not across ground, a node an ideal source
   * holds, or a board's own supply pins (unless the board has no supply of
   * its own there and an I/O pin is wired straight to it).
   */
  private _compilePinIslands(board: SimComponent, mcu: MicrocontrollerCore): Map<string, PinIsland> {
    const parent = new Map<number, number>();
    const find = (node: number): number => {
      let root = node;
      for (let up = parent.get(root); up !== undefined; up = parent.get(root)) root = up;
      return root;
    };
    const held = this._heldNodes();
    const drifts = new Set<number>();
    const logic = new Set<number>();
    const counts = new Set<number>();
    const drifting = new Set(this._driftingParts());
    const clocked = new Set(this._digitalUpdateComponents);
    const nodesOf = (comp: SimComponent): number[] =>
      [...new Set(comp.pins.map(({ id }) => this._pinNode(comp.id, id)))].filter((node) => !held.has(node));
    // An HC-SR04 times its echo from the board's recorded edges, to the cycle, however the interval is solved: it
    // joins nothing, and wiring it is on is not solved again for it. A bus target is not on its wires at all.
    const parts = this.circuit!.components.filter((comp) =>
      comp.kind !== "breadboard" && comp.kind !== "hcsr04" && !BUS_TARGET_KINDS.has(comp.kind) && !isMcuBoardKind(comp.kind));
    for (const comp of parts) {
      const [first, ...rest] = nodesOf(comp);
      for (const node of rest) if (find(node) !== find(first!)) parent.set(find(node), find(first!));
    }
    for (const comp of parts) {
      const [node] = nodesOf(comp);
      if (node === undefined) continue;
      if (drifting.has(comp)) drifts.add(find(node));
      // A DHT hears and holds the board's pin itself; to the circuit it is its pull-up.
      if (clocked.has(comp) && comp.kind !== "dht") logic.add(find(node));
    }
    const solved = this._solvedEdgeNodes();
    if (solved.size > 0) {
      this._digitalUpdateComponents.forEach((comp, i) => {
        const model = this._digitalUpdateModels[i];
        for (const pin of model?.mcuReplay?.(comp).inputs ?? model?.mcuDisplayPins ?? []) {
          const node = this._pinNode(comp.id, pin);
          if (solved.has(node)) counts.add(find(node));
        }
      });
    }
    for (const comp of this.circuit!.components) {
      if (comp.kind !== "hcsr04") continue;
      for (const pin of ["trig", "echo"]) {
        const root = find(this._pinNode(comp.id, pin));
        if (counts.has(root)) continue;
        drifts.delete(root);
        logic.delete(root);
      }
    }
    const islands = new Map<number, PinIsland & { pins: string[]; analogPins: string[] }>();
    const byPin = new Map<string, PinIsland>();
    for (const pin of new Set([...mcu.ioPins, ...mcu.analogPins])) {
      const node = this._pinNode(board.id, pin);
      if (held.has(node)) continue;
      const root = find(node);
      let island = islands.get(root);
      if (!island) {
        island = { pins: [], analogPins: [], drifts: drifts.has(root), logic: logic.has(root), counts: counts.has(root) };
        islands.set(root, island);
      }
      if (mcu.ioPins.includes(pin)) island.pins.push(pin);
      if (mcu.analogPins.includes(pin)) island.analogPins.push(pin);
      byPin.set(pin, island);
    }
    for (const comp of parts) {
      if (LATCHING_KINDS.has(comp.kind) && nodesOf(comp).some((node) => islands.has(find(node)))) this._latchedParts.set(comp.id, { held: [], running: 0 });
    }
    return byPin;
  }

  /** Nodes no drive moves (see _compilePinIslands). */
  private _heldNodes(): Set<number> {
    const held = new Set(this._fixedNodes());
    const driven = new Set(
      [...this.state.arduinos].flatMap(([id, core]) => core.ioPins.map((pin) => this._pinNode(id, pin))),
    );
    for (const comp of this._mcuComponents) {
      const unpowered = Number(comp.params.usb_power ?? 1) === 0;
      for (const { id } of comp.pins) {
        const node = this._pinNode(comp.id, id);
        if (id.startsWith("gnd") || (BOARD_SUPPLY_PINS.has(id) && !(unpowered && driven.has(node)))) held.add(node);
      }
    }
    return held;
  }

  /** The parts with an analogue state (a capacitor) or a waveform of their own: what is on their wires drifts. */
  private _driftingParts(): SimComponent[] {
    const stateful = new Set(this._stateUpdateComponents);
    return this.circuit!.components.filter((comp) =>
      comp.kind !== "hcsr04" && !isMcuBoardKind(comp.kind) && (stateful.has(comp) || WAVEFORM_KINDS.has(comp.kind)));
  }

  /**
   * The nodes whose edges the solver finds: those with a drifting part on them that a board's pin or a chip's output
   * can move. A supply rail is none, nor is a capacitor that only the supply charges (a power-on reset). A replay gives
   * a chip its edge when the board or the chip before it drives the wire; a wire with a capacitor gets there later, and
   * the solves that show it on its way made the same edge a second one. So no replay touches these nodes, and the
   * board's drives are placed in the interval for every chip on them (PinIsland.counts). None where a board records
   * edges but cannot be stopped to have them placed (the UPduino's oscillator): without the replay they would be lost.
   */
  private _solvedEdgeNodes(): ReadonlySet<number> {
    if (this._solvedEdgeNodeSet !== null) return this._solvedEdgeNodeSet;
    const nodes = new Set<number>();
    this._solvedEdgeNodeSet = nodes;
    if (this._mcuComponents.length === 0) return nodes;
    this._mcuEventDrivers ??= this._buildArduinoPinDrivers(true);
    for (const { compId } of this._mcuEventDrivers.values()) {
      if (this.state.arduinos.get(compId)?.setStepPinSync === undefined) return nodes;
    }
    const still = this._heldNodes();
    const parts = this.circuit!.components.filter((comp) => comp.kind !== "breadboard" && !isMcuBoardKind(comp.kind));
    const pinsOf = (comp: SimComponent, functions: ReadonlySet<string>): number[] =>
      (partFor(comp)?.pin_layout ?? []).filter((pin) => functions.has(pin.function ?? "")).map((pin) => this._pinNode(comp.id, pin.id));
    for (const comp of parts) {
      for (const node of pinsOf(comp, SUPPLY_FUNCTIONS)) still.add(node);
      if (REGULATOR_KINDS.has(comp.kind)) for (const node of pinsOf(comp, DRIVING_FUNCTIONS)) still.add(node);
    }
    // From what drives a wire, through every part that is not a chip: a chip's inputs move only its outputs.
    const moved = new Set<number>();
    const reach = (node: number): void => {
      if (node >= 0 && !still.has(node)) moved.add(node);
    };
    for (const board of this._mcuComponents) for (const { id } of board.pins) reach(this._pinNode(board.id, id));
    const chips = new Set(this._digitalUpdateComponents);
    const between: number[][] = [];
    for (const comp of parts) {
      const outputs = pinsOf(comp, DRIVING_FUNCTIONS);
      if (chips.has(comp) && (outputs.length > 0 || getDeviceModel(comp.kind)?.mcuDisplayPins)) outputs.forEach(reach);
      else if (!WAVEFORM_KINDS.has(comp.kind)) between.push(comp.pins.map(({ id }) => this._pinNode(comp.id, id)).filter((node) => !still.has(node)));
    }
    for (let grew = true; grew;) {
      const { size } = moved;
      for (const part of between) if (part.some((node) => moved.has(node))) part.forEach(reach);
      grew = moved.size > size;
    }
    for (const comp of this._driftingParts()) {
      for (const { id } of comp.pins) {
        const node = this._pinNode(comp.id, id);
        if (moved.has(node)) nodes.add(node);
      }
    }
    return nodes;
  }

  /** This MCU's readback candidates, or null when it has none (H11). */
  private _readbackCandidatesFor(mcuId: string): readonly ReadbackCandidate[] | null {
    this._readbackCandidates ??= this._buildReadbackCandidates();
    const candidates = this._readbackCandidates.get(mcuId);
    return candidates && candidates.length > 0 ? candidates : null;
  }

  /**
   * Scan the loaded topology once per load for registered clocked parts an
   * MCU can read back mid-step (H11). A part qualifies for an MCU only when
   * the SAME single MCU shares a net with one of its shadow inputs (it
   * writes the part) and with one of its shadow outputs (it reads the
   * part): two MCUs on any of those nets means no shadow, matching the
   * null rule the committed replay (mcuInputEdges) applies to two drivers.
   * Every other circuit — including an MCU with no clocked part — collects
   * nothing, and its stepping stays byte-identical. A part on a wire with a
   * capacitor has none either: it does not follow the writes at once, or
   * what is read is not yet what it drives, so the reads wait for a solve
   * (pin-sync.ts).
   */
  private _buildReadbackCandidates(): Map<string, ReadbackCandidate[]> {
    const byMcu = new Map<string, ReadbackCandidate[]>();
    if (!this.circuit || this._mcuComponents.length === 0) return byMcu;
    const solved = this._solvedEdgeNodes();
    // Every MCU I/O pin on each net, uncollapsed: the driver map below in
    // this file collapses two MCUs on one net to the last, which is fine
    // for replay but cannot enforce the readback's one-MCU rule.
    const mcuPinsByNode = new Map<number, Array<{ compId: string; pin: string }>>();
    for (const mcuComp of this._mcuComponents) {
      if (!isMcuBoardKind(mcuComp.kind)) continue;
      const mcu = this.state.arduinos.get(mcuComp.id);
      if (!mcu) continue;
      for (const pinId of mcu.ioPins) {
        const node = this._pinNode(mcuComp.id, pinId);
        if (node < 0) continue;
        const attached = mcuPinsByNode.get(node);
        if (attached) attached.push({ compId: mcuComp.id, pin: pinId });
        else mcuPinsByNode.set(node, [{ compId: mcuComp.id, pin: pinId }]);
      }
    }
    for (const comp of this.circuit.components) {
      const spec = getDeviceModel(comp.kind)?.mcuStepShadow;
      if (!spec || [...spec.inputs, ...spec.outputs].some((pinId) => solved.has(this._pinNode(comp.id, pinId)))) continue;
      let owner: string | null = null;
      const pinsByMcuPin = new Map<string, string[]>();
      let conflicted = false;
      for (const pinId of spec.inputs) {
        const node = this._pinNode(comp.id, pinId);
        const attached = node >= 0 ? mcuPinsByNode.get(node) : undefined;
        if (!attached) continue;
        const compIds = new Set(attached.map((entry) => entry.compId));
        if (compIds.size > 1) { conflicted = true; break; }
        // The engine's driver map keeps the LAST MCU pin on a net; match it
        // so the shadow's pin mapping is the committed replay's.
        const driver = attached[attached.length - 1]!;
        if (owner === null) owner = driver.compId;
        else if (owner !== driver.compId) { conflicted = true; break; }
        const pins = pinsByMcuPin.get(driver.pin);
        if (pins) pins.push(pinId);
        else pinsByMcuPin.set(driver.pin, [pinId]);
      }
      if (conflicted || owner === null || pinsByMcuPin.size === 0) continue;
      const outputs: Array<{ partPin: string; mcuPin: string }> = [];
      for (const pinId of spec.outputs) {
        const node = this._pinNode(comp.id, pinId);
        const attached = node >= 0 ? mcuPinsByNode.get(node) : undefined;
        if (!attached) continue;
        const compIds = new Set(attached.map((entry) => entry.compId));
        if (compIds.size > 1 || attached[0]!.compId !== owner) { conflicted = true; break; }
        outputs.push({ partPin: pinId, mcuPin: attached[0]!.pin });
      }
      if (conflicted || outputs.length === 0) continue;
      const candidates = byMcu.get(owner);
      if (candidates) candidates.push({ comp, spec, pinsByMcuPin, outputs });
      else byMcu.set(owner, [{ comp, spec, pinsByMcuPin, outputs }]);
    }
    return byMcu;
  }

  /**
   * Run one MCU step with its readback shadows installed (H11). Each write
   * the core captures drives every shadow's replay walker — grouped into
   * writes exactly as the committed pass will group them, by cycle — and
   * each shadow's output levels are pushed into the core's input path as
   * they change. At install the current output levels are pushed once too:
   * the solve the core just sampled stamps the part's outputs one replay
   * behind, and a read before any write this step belongs to the register
   * as it stands now. The committed digital pass remains the state of
   * record; the shadows are discarded with the step.
   */
  private _stepMcuWithReadback(
    mcu: MicrocontrollerCore,
    mcuId: string,
    candidates: readonly ReadbackCandidate[],
    record: StepRecord<StateSnapshot>,
  ): void {
    const { h } = record;
    const board = this._componentById.get(mcuId)!;
    // A core that cannot feed its writes (or nothing to shadow): the step
    // runs exactly as it would without the readback machinery — no shadow
    // is built for it and nothing is installed.
    if (candidates.length === 0 || mcu.setStepWriteObserver === undefined) {
      this._stepMcuInSync(mcu, board, record);
      return;
    }
    const installed: Array<{
      candidate: ReadbackCandidate;
      shadow: McuStepShadow;
      outputs: Array<{ partPin: string; mcuPin: string; last: 0 | 1 }>;
    }> = [];
    const x = this._lastX ?? new Float64Array(this.mna?.size ?? 0);
    for (const candidate of candidates) {
      const power = this._icPowerInfo(candidate.comp, x);
      // An unpowered part is skipped by its committed pass; its shadow
      // must not move either.
      if (!power.powered) continue;
      const st = this.state.icState.get(candidate.comp.id)
        ?? defaultIcState(candidate.comp.kind);
      // The start levels the committed replay walks from (McuInputEdges
      // start): what the MCU drove at step start for pins that share its
      // nets, null where it left the net to the circuit. The recorded map
      // is exactly this moment's levels; fall back to reading them direct
      // if no model asked for edges yet.
      const recorded = this._mcuStepStartLevels.get(mcuId);
      const startLevels = recorded ?? mcuPinLevels(mcu);
      const start: Record<string, 0 | 1 | null> = {};
      for (const [mcuPin, pins] of candidate.pinsByMcuPin) {
        const level = startLevels.get(mcuPin) ?? null;
        for (const pin of pins) start[pin] = level;
      }
      const shadow = candidate.spec.build({
        st,
        start,
        solved: (pin) => (this._logicHigh(candidate.comp, pin, x, power) ? 1 : 0),
        pinNode: (pin) => this._pinNode(candidate.comp.id, pin),
      });
      const levels = shadow.outputLevels();
      const outputs = candidate.outputs.map(({ partPin, mcuPin }) => {
        const last = levels[partPin] ?? 0;
        mcu.setInputBit(mcuPin, last);
        return { partPin, mcuPin, last };
      });
      installed.push({ candidate, shadow, outputs });
      this._readbackShadowInstalls++;
    }
    // Buffer the core's write events and cut them into writes on cycle
    // changes, the same cut _mcuInputEdges makes; a group is complete once
    // a later event carries a new cycle.
    let pending: Array<{ pin: string; level: 0 | 1 | null }> = [];
    let pendingCycle = Number.NaN;
    const push = ({ shadow, outputs }: (typeof installed)[number]): void => {
      const out = shadow.outputLevels();
      for (const target of outputs) {
        const level = out[target.partPin];
        if (level !== undefined && level !== target.last) {
          mcu.setInputBit(target.mcuPin, level);
          target.last = level;
        }
      }
    };
    // EDGEIC4: the replaying parts upstream of a shadowed part (595 -> 595 ->
    // 165) walk inside the step too, so a read sees what this step's writes
    // moved through the chain, in the order the committed pass replays it.
    const chain = this._buildReadbackChain(mcuId, installed, x, h);
    if (chain !== null) chain.settle(Number.NEGATIVE_INFINITY, push);
    const flush = (): void => {
      if (pending.length === 0) return;
      chain?.write(pending, pendingCycle);
      for (const entry of installed) {
        const events: Array<{ pin: string; level: 0 | 1 | null }> = [];
        for (const event of pending) {
          const pins = entry.candidate.pinsByMcuPin.get(event.pin);
          if (pins) for (const pin of pins) events.push({ pin, level: event.level });
        }
        if (events.length === 0) continue;
        entry.shadow.applyWrite(events);
        push(entry);
      }
      chain?.settle(pendingCycle, push);
      pending = [];
    };
    mcu.setStepWriteObserver((events) => {
      for (const event of events) {
        if (pending.length > 0 && event.cycle !== pendingCycle) flush();
        pending.push(event);
        pendingCycle = event.cycle;
      }
    });
    const served = new Set(installed.flatMap(({ outputs }) => outputs.map(({ mcuPin }) => mcuPin)));
    // A throw from inside the step (a third-party model's shadow could)
    // must not leave this observer installed with this step's closures.
    try {
      // A read closes the write before it: the level it takes is the one
      // that write produced.
      this._stepMcuInSync(mcu, board, record, served, flush);
      flush();
    } finally {
      mcu.setStepWriteObserver(null);
    }
  }

  /**
   * EDGEIC4: the replaying parts upstream of this step's readback shadows
   * (through the replay links), each walking the MCU's writes inside the
   * step: every one runs its own replay walker, handed over from its model
   * (McuInputEdges.lockStep) with its committed state put back after. A
   * write reaches every walk at depth 0; an output move reaches the parts
   * it feeds one depth deeper, as the committed chain merge orders it. Null
   * when no shadowed part reads a replaying part, so every other circuit
   * steps as before.
   */
  private _buildReadbackChain<E extends { readonly candidate: ReadbackCandidate; readonly shadow: McuStepShadow }>(
    mcuId: string,
    installed: readonly E[],
    x: Float64Array,
    h: number,
  ): {
    write(events: ReadonlyArray<{ pin: string; level: 0 | 1 | null }>, cycle: number): void;
    settle(cycle: number, push: (entry: E) => void): void;
  } | null {
    if (this._replayLinks === undefined) this._replayLinks = this._buildReplayLinks();
    const links = this._replayLinks;
    if (links === null) return null;
    // The upstream parts, nearest first, and who reads each one's outputs.
    const feeds = new Map<string, Array<{ pin: string; to: string; toPin: string }>>();
    const upstreamIds: string[] = [];
    const seen = new Set<string>();
    const queue = installed.map(({ candidate }) => candidate.comp.id);
    for (const id of queue) seen.add(id);
    for (let q = 0; q < queue.length; q++) {
      const reader = queue[q]!;
      for (const [toPin, source] of links.upstream.get(reader) ?? []) {
        const list = feeds.get(source.compId);
        if (list) list.push({ pin: source.pin, to: reader, toPin });
        else feeds.set(source.compId, [{ pin: source.pin, to: reader, toPin }]);
        if (seen.has(source.compId)) continue;
        seen.add(source.compId);
        queue.push(source.compId);
        upstreamIds.push(source.compId);
      }
    }
    if (upstreamIds.length === 0) return null;
    type Walk = { walk: McuReplayWalk; pinsByMcuPin: Map<string, string[]>; out: Readonly<Record<string, 0 | 1>> };
    const walks = new Map<string, Walk>();
    const savedDs = this._digitalStateOut;
    const savedDisp = this._displayStateOut;
    try {
      for (const id of upstreamIds) {
        const index = links.index.get(id)!;
        const comp = this._digitalUpdateComponents[index]!;
        const saved = this.state.icState.get(id);
        const capture: NonNullable<SimEngine["_shadowCapture"]> = { compId: id, mcuId, walk: null, pinsByMcuPin: null };
        this._shadowCapture = capture;
        this._digitalStateOut = {};
        this._displayStateOut = {};
        try {
          this._digitalUpdateModels[index]!.updateDigital!(this._deviceCtx, comp, x, h);
        } finally {
          this._shadowCapture = null;
          if (saved === undefined) this.state.icState.delete(id);
          else this.state.icState.set(id, saved);
        }
        // An unpowered part runs no walk and holds its outputs.
        const walk = capture.walk as McuReplayWalk | null;
        if (walk !== null && capture.pinsByMcuPin !== null) {
          walks.set(id, { walk, pinsByMcuPin: capture.pinsByMcuPin, out: walk.startOutputs });
        }
      }
    } finally {
      this._digitalStateOut = savedDs;
      this._displayStateOut = savedDisp;
    }
    const shadows = new Map(installed.map((entry) => [entry.candidate.comp.id, entry]));
    let queued = new Map<string, Array<{ pin: string; level: 0 | 1 | null }>>();
    const send = (id: string, node: Walk): void => {
      const now = node.walk.outputs();
      if (now === node.out) return;
      for (const feed of feeds.get(id) ?? []) {
        const level = now[feed.pin];
        if (level === undefined || level === node.out[feed.pin]) continue;
        const list = queued.get(feed.to);
        if (list) list.push({ pin: feed.toPin, level });
        else queued.set(feed.to, [{ pin: feed.toPin, level }]);
      }
      node.out = now;
    };
    // Moves the walks made settling their own outputs before the step's first write.
    for (const [id, node] of walks) send(id, node);
    return {
      write: (events, cycle) => {
        for (const [id, node] of walks) {
          const group: Array<{ pin: string; level: 0 | 1 | null }> = [];
          for (const event of events) {
            const pins = node.pinsByMcuPin.get(event.pin);
            if (pins) for (const pin of pins) group.push({ pin, level: event.level });
          }
          if (group.length === 0) continue;
          node.walk.apply(group, { cycle, depth: 0 });
          send(id, node);
        }
      },
      settle: (cycle, push) => {
        // An asynchronous ring could chase itself; stop as _runReplayRing does.
        for (let depth = 1; depth <= 256 && queued.size > 0; depth++) {
          const groups = queued;
          queued = new Map();
          for (const [id, group] of groups) {
            const node = walks.get(id);
            if (node !== undefined) {
              node.walk.apply(group, { cycle, depth });
              send(id, node);
              continue;
            }
            const entry = shadows.get(id);
            if (entry === undefined) continue;
            entry.shadow.applyWrite(group);
            push(entry);
          }
        }
        queued.clear();
      },
    };
  }

  /** EDGEIC4: the handout to a part whose walk a readback chain takes over (_buildReadbackChain). */
  private _shadowCaptureEdges(
    capture: NonNullable<SimEngine["_shadowCapture"]>,
    comp: SimComponent,
    pinIds: readonly string[],
  ): McuInputEdges | null {
    if (comp.id !== capture.compId) return null;
    this._mcuEventDrivers ??= this._buildArduinoPinDrivers(true);
    const mcu = this.state.arduinos.get(capture.mcuId);
    if (!mcu) return null;
    const startLevels = this._mcuStepStartLevels.get(capture.mcuId) ?? mcuPinLevels(mcu);
    const pinsByMcuPin = new Map<string, string[]>();
    const start: Record<string, 0 | 1 | null> = {};
    for (const pinId of pinIds) {
      const node = this._pinNode(comp.id, pinId);
      const driver = node >= 0 ? this._mcuEventDrivers.get(node) : undefined;
      if (!driver) continue;
      // Another core's edges have no order against this one's.
      if (driver.compId !== capture.mcuId) return null;
      const pins = pinsByMcuPin.get(driver.pin);
      if (pins) pins.push(pinId);
      else pinsByMcuPin.set(driver.pin, [pinId]);
      start[pinId] = startLevels.get(driver.pin) ?? null;
    }
    capture.pinsByMcuPin = pinsByMcuPin;
    return { start, groups: [], keys: [], lockStep: (walk) => void (capture.walk = walk) };
  }

  /**
   * The edges one MCU drove onto `pinIds` in its last step (see
   * DeviceContext.mcuInputEdges). Pins map to MCU pins through the same
   * includePico driver map the servo and HC-SR04 decoders use.
   */
  private _mcuInputEdges(comp: SimComponent, pinIds: readonly string[]): McuInputEdges | null {
    if (this._mcuComponents.length === 0) return null;
    if (this._shadowCapture !== null) return this._shadowCaptureEdges(this._shadowCapture, comp, pinIds);
    this._mcuEventDrivers ??= this._buildArduinoPinDrivers(true);
    // EDGEIC: a part in a chain of MCU-replaying parts (a 595 whose SER is
    // the previous 595's QH') also replays the levels the upstream part's
    // walk moved those inputs to, in time order with the MCU's own edges.
    const links = this._replayRunState !== null ? this._replayLinks ?? null : null;
    const upstream = links?.upstream.get(comp.id);
    // EDGEIC4: a ring member's first pass leaves the pins the ring feeds to
    // the lock-step walk, which hands their moves in key order.
    const ringRun = this._ringRun;
    const capture = ringRun !== null && ringRun.walks !== null && ringRun.ring.ids.has(comp.id) ? ringRun : null;
    const solved = this._solvedEdgeNodes();
    let fed: string[] | null = null;
    let mcuId: string | null = null;
    const pinsByMcuPin = new Map<string, string[]>();
    for (const pinId of pinIds) {
      const node = this._pinNode(comp.id, pinId);
      if (node < 0 || solved.has(node)) continue;
      const driver = this._mcuEventDrivers.get(node);
      if (!driver) {
        const source = upstream?.get(pinId);
        if (source !== undefined && (capture === null || !capture.ring.ids.has(source.compId))) (fed ??= []).push(pinId);
        continue;
      }
      // Two cores count cycles from different boots on different clocks, so
      // their edges have no common order to replay in.
      if (mcuId !== null && driver.compId !== mcuId) return null;
      mcuId = driver.compId;
      const pins = pinsByMcuPin.get(driver.pin);
      if (pins) pins.push(pinId);
      else pinsByMcuPin.set(driver.pin, [pinId]);
    }
    if (capture !== null) mcuId ??= capture.ring.mcuId;
    if (mcuId === null && fed === null) return null;
    if (mcuId !== null) this._mcuInputEdgesWanted = true;
    if (!this._mcuEdgesPending) return null;
    const groups: Array<Array<{ pin: string; level: 0 | 1 | null }>> = [];
    const cycles: number[] = [];
    const start: Record<string, 0 | 1 | null> = {};
    if (mcuId !== null) {
      const startLevels = this._owedStartLevels(mcuId);
      if (!startLevels) return null;
      let groupCycle = Number.NaN;
      // A core appends events as its instructions write, so they arrive in
      // time order; one write that moves several pins stamps them one cycle.
      for (const event of this._owedPinEvents(mcuId)) {
        const pins = pinsByMcuPin.get(event.pin);
        if (!pins) continue;
        if (event.cycle !== groupCycle) {
          groups.push([]);
          cycles.push(event.cycle);
          groupCycle = event.cycle;
        }
        const group = groups[groups.length - 1]!;
        for (const pin of pins) group.push({ pin, level: event.level });
      }
      for (const [mcuPin, pins] of pinsByMcuPin) {
        const level = startLevels.get(mcuPin) ?? null;
        for (const pin of pins) start[pin] = level;
      }
    }
    // EDGEIC3: each group's cycle and the clock at the step's end, so a part
    // whose response is timed (an EEPROM's write cycle) times it from the edge.
    const clock = mcuId === null ? undefined : this.state.arduinos.get(mcuId)?.clock?.();
    if (links === null) {
      if (groups.length === 0) return null;
      return { start, groups, keys: cycles.map((cycle) => ({ cycle, depth: 0 })), clock };
    }
    const merged = fed === null ? null : this._upstreamReplayChanges(upstream!, fed, mcuId);
    const lockStep = capture === null ? undefined : (walk: McuReplayWalk): void => void capture.walks!.set(comp.id, walk);
    if (merged === null) {
      if (groups.length === 0 && capture === null) return null;
      if (mcuId !== null && links.producers.has(comp.id)) this._replayMcuOf.set(comp.id, mcuId);
      const keys = cycles.map((cycle) => ({ cycle, depth: 0 }));
      return lockStep === undefined ? { start, groups, keys, clock } : { start, groups, keys, clock, lockStep };
    }
    mcuId ??= merged.mcuId;
    if (links.producers.has(comp.id)) this._replayMcuOf.set(comp.id, mcuId);
    // Merge the MCU's groups (depth 0) with the upstream changes, both in
    // key order; at one cycle the MCU's write comes first, since an
    // upstream output moves a propagation delay after it.
    const outGroups: Array<Array<{ pin: string; level: 0 | 1 | null }>> = [];
    const keys: McuReplayKey[] = [];
    let g = 0;
    let u = 0;
    while (g < groups.length || u < merged.groups.length) {
      const takeMcu = u >= merged.groups.length
        || (g < groups.length && cycles[g]! <= merged.keys[u]!.cycle);
      if (takeMcu) {
        outGroups.push(groups[g]!);
        keys.push({ cycle: cycles[g]!, depth: 0 });
        g++;
      } else {
        outGroups.push(merged.groups[u]!);
        keys.push(merged.keys[u]!);
        u++;
      }
    }
    const outClock = this.state.arduinos.get(mcuId)?.clock?.();
    const fedPins = merged.fedPins.length === 0 ? undefined : merged.fedPins;
    return {
      start, groups: outGroups, keys, clock: outClock,
      ...(lockStep === undefined ? {} : { lockStep }),
      ...(fedPins === undefined ? {} : { fedPins }),
    };
  }

  /**
   * EDGEIC: the level changes the upstream parts of `fed` reported for this
   * pass, as groups in key order (one group per distinct cycle and depth),
   * running each upstream part's digital update first if the pass has not
   * reached it yet. The first group has each
   * changed pin at its level before the first change: the solve can show it
   * later than that, and a clock's last read can be from an earlier solve,
   * so an edge since then is still owed. `fedPins` are the changed pins
   * still driven after the last change (McuInputEdges). Null when none moved, when an upstream part is the one
   * asking (a ring), or when its walk followed a different MCU than `mcuId`.
   */
  private _upstreamReplayChanges(
    upstream: ReadonlyMap<string, { compId: string; pin: string }>,
    fed: readonly string[],
    mcuId: string | null,
  ): {
    mcuId: string;
    groups: Array<Array<{ pin: string; level: 0 | 1 }>>;
    keys: McuReplayKey[];
    fedPins: string[];
  } | null {
    const links = this._replayLinks!;
    const runState = this._replayRunState!;
    const changes: Array<{ cycle: number; depth: number; pin: string; level: 0 | 1 }> = [];
    const first: Array<{ pin: string; level: 0 | 1 }> = [];
    const fedPins: string[] = [];
    let walkedMcu = mcuId;
    const ringTimelines = this._ringRun?.timelines ?? null;
    for (const pin of fed) {
      const link = upstream.get(pin)!;
      const index = links.index.get(link.compId)!;
      // EDGEIC4: a ring member's second pass reads the moves the lock-step walk recorded.
      const fromRing = ringTimelines !== null && ringTimelines.has(link.compId);
      if (!fromRing) {
        if (runState[index] === 0) this._runDigitalUpdateEarly(index);
        else if (runState[index] === 1) continue;
      }
      const timeline = fromRing ? ringTimelines.get(link.compId) ?? undefined : this._replayTimelines.get(link.compId);
      const moves = timeline?.pins.get(link.pin);
      if (!timeline || !moves || moves.length === 0) continue;
      if (walkedMcu !== null && timeline.mcuId !== walkedMcu) continue;
      walkedMcu = timeline.mcuId;
      const from = timeline.first[link.pin];
      if (from !== undefined) first.push({ pin, level: from });
      if (timeline.last[link.pin] !== undefined) fedPins.push(pin);
      for (const move of moves) changes.push({ cycle: move.cycle, depth: move.depth, pin, level: move.level });
    }
    if (changes.length === 0 || walkedMcu === null) return null;
    changes.sort((a, b) => a.cycle - b.cycle || a.depth - b.depth);
    const groups: Array<Array<{ pin: string; level: 0 | 1 }>> = [];
    const keys: McuReplayKey[] = [];
    if (first.length > 0) {
      groups.push(first);
      keys.push({ cycle: Number.NEGATIVE_INFINITY, depth: 0 });
    }
    for (const change of changes) {
      const last = keys[keys.length - 1];
      if (!last || last.cycle !== change.cycle || last.depth !== change.depth) {
        groups.push([]);
        keys.push({ cycle: change.cycle, depth: change.depth });
      }
      groups[groups.length - 1]!.push({ pin: change.pin, level: change.level });
    }
    return { mcuId: walkedMcu, groups, keys, fedPins };
  }

  /** EDGEIC: run the digital update of chain part `index` ahead of its turn in this pass (an upstream part first). */
  private _runDigitalUpdateEarly(index: number): void {
    const ring = this._replayLinks!.ringOf.get(index);
    if (ring !== undefined) {
      this._runReplayRing(ring);
      return;
    }
    const runState = this._replayRunState!;
    runState[index] = 1;
    this._digitalUpdateModels[index]!.updateDigital!(this._deviceCtx, this._digitalUpdateComponents[index]!, this._replayPassX!, this._replayPassH);
    runState[index] = 2;
  }

  /**
   * EDGEIC4: run a ring of MCU-replaying parts (each reads another's
   * outputs, so whichever runs first would read the other's levels from
   * before the step). First every member runs and hands its walk over
   * (McuInputEdges.lockStep); the walks then advance together, one key at
   * a time in (cycle, depth) order, an output move reaching the members it
   * feeds one depth deeper, as the chain merge orders it. That pass's state
   * is put back and every member runs again, replaying the moves the
   * lock-step recorded for the others: the state it commits is the
   * lock-step's own.
   */
  private _runReplayRing(ring: ReplayRing): void {
    const runState = this._replayRunState!;
    const ctx = this._deviceCtx;
    const x = this._replayPassX!;
    const h = this._replayPassH;
    for (const index of ring.indices) runState[index] = 1;
    const comps = ring.indices.map((index) => this._digitalUpdateComponents[index]!);
    const saved = comps.map((comp) => this.state.icState.get(comp.id));
    const walks = new Map<string, McuReplayWalk>();
    this._ringRun = { ring, walks, timelines: null };
    try {
      ring.indices.forEach((index, k) => this._digitalUpdateModels[index]!.updateDigital!(ctx, comps[k]!, x, h));
    } finally {
      this._ringRun = null;
    }
    // A member that ran no walk (unpowered) holds its outputs.
    type Member = { walk: McuReplayWalk; g: number; queue: Array<{ key: McuReplayKey; pin: string; level: 0 | 1 }>; out: Readonly<Record<string, 0 | 1>> };
    const members = new Map<string, Member>();
    for (const [id, walk] of walks) members.set(id, { walk, g: 0, queue: [], out: walk.startOutputs });
    const send = (id: string, member: Member, key: McuReplayKey): void => {
      const now = member.walk.outputs();
      if (now === member.out) return;
      for (const feed of ring.feeds.get(id) ?? []) {
        const level = now[feed.pin];
        if (level === undefined || level === member.out[feed.pin]) continue;
        members.get(feed.to)?.queue.push({ key, pin: feed.toPin, level });
      }
      member.out = now;
    };
    const before = (a: McuReplayKey, b: McuReplayKey): boolean => a.cycle < b.cycle || (a.cycle === b.cycle && a.depth < b.depth);
    // Moves a member's walk made settling its own outputs before its first write.
    for (const [id, member] of members) send(id, member, { cycle: Number.NEGATIVE_INFINITY, depth: 1 });
    // An asynchronous ring (a /CLR fed round the ring) could chase itself
    // without end; the walks stop after this many moves one MCU write sets off.
    const maxDepth = 256;
    for (;;) {
      let key: McuReplayKey | null = null;
      for (const member of members.values()) {
        const own = member.g < member.walk.groups.length ? member.walk.keys[member.g] : undefined;
        if (own !== undefined && (key === null || before(own, key))) key = own;
        const fed = member.queue[0]?.key;
        if (fed !== undefined && (key === null || before(fed, key))) key = fed;
      }
      if (key === null || key.depth > maxDepth) break;
      for (const [id, member] of members) {
        const group: Array<{ pin: string; level: 0 | 1 | null }> = [];
        const own = member.walk.keys[member.g];
        if (member.g < member.walk.groups.length && own !== undefined && own.cycle === key.cycle && own.depth === key.depth) {
          group.push(...member.walk.groups[member.g]!);
          member.g++;
        }
        while (member.queue.length > 0 && member.queue[0]!.key.cycle === key.cycle && member.queue[0]!.key.depth === key.depth) {
          const { pin, level } = member.queue.shift()!;
          group.push({ pin, level });
        }
        if (group.length === 0) continue;
        member.walk.apply(group, key);
        send(id, member, { cycle: key.cycle, depth: key.depth + 1 });
      }
    }
    const timelines = new Map<string, ReplayTimeline | null>();
    comps.forEach((comp, k) => {
      timelines.set(comp.id, walks.has(comp.id) ? this._replayTimelines.get(comp.id) ?? null : null);
      const st = saved[k];
      if (st === undefined) this.state.icState.delete(comp.id);
      else this.state.icState.set(comp.id, st);
    });
    this._ringRun = { ring, walks: null, timelines };
    try {
      ring.indices.forEach((index, k) => this._digitalUpdateModels[index]!.updateDigital!(ctx, comps[k]!, x, h));
    } finally {
      this._ringRun = null;
    }
    for (const index of ring.indices) runState[index] = 2;
  }

  /**
   * EDGEIC: the sink a chain part's replay reports its outputs to (see
   * DeviceContext.mcuReplaySink). Each output's moves are kept with the key
   * of the write that caused them, one depth deeper; moves the walk makes
   * before its first write (its own outputs settling) come before every
   * write.
   */
  private _mcuReplaySink(comp: SimComponent): McuReplaySink | null {
    // A readback chain's walk reports nowhere; it only needs to hand over.
    if (this._shadowCapture !== null) return SimEngine._NO_REPLAY_SINK;
    if (this._replayRunState === null || !this._replayLinks?.producers.has(comp.id)) return null;
    const mcuId = this._replayMcuOf.get(comp.id);
    if (mcuId === undefined) return null;
    const pins = new Map<string, Array<{ cycle: number; depth: number; level: 0 | 1 }>>();
    const timeline: ReplayTimeline = { mcuId, pins, first: {}, last: {} };
    this._replayTimelines.set(comp.id, timeline);
    let last: Record<string, 0 | 1> | null = null;
    return {
      record: (key, levels) => {
        timeline.last = levels;
        if (last === null) {
          timeline.first = levels;
          last = { ...levels };
          return;
        }
        const cycle = key ? key.cycle : Number.NEGATIVE_INFINITY;
        const depth = key ? key.depth + 1 : 1;
        for (const pin in levels) {
          const level = levels[pin]!;
          if (last[pin] === level) continue;
          last[pin] = level;
          const moves = pins.get(pin);
          if (moves) moves.push({ cycle, depth, level });
          else pins.set(pin, [{ cycle, depth, level }]);
        }
      },
    };
  }

  /**
   * EDGEIC: link MCU-replaying parts (DeviceModel.mcuReplay) whose inputs
   * share a net with another such part's outputs. A net an MCU drives, or
   * that two parts' outputs share, is not a link: the MCU's own edges
   * already reach it, and two drivers have no one level to replay. Nor is
   * one whose edges the solver finds (_solvedEdgeNodes). Null
   * when nothing links, so every other circuit's digital pass is unchanged.
   */
  private _buildReplayLinks(): ReplayLinks | null {
    if (this._mcuComponents.length === 0) return null;
    this._mcuEventDrivers ??= this._buildArduinoPinDrivers(true);
    const solved = this._solvedEdgeNodes();
    const parts: Array<{ comp: SimComponent; index: number; inputs: readonly string[] }> = [];
    const outputByNode = new Map<number, { compId: string; pin: string } | null>();
    for (let index = 0; index < this._digitalUpdateComponents.length; index++) {
      const comp = this._digitalUpdateComponents[index]!;
      const spec = this._digitalUpdateModels[index]?.mcuReplay?.(comp);
      if (!spec) continue;
      parts.push({ comp, index, inputs: spec.inputs });
      for (const pin of spec.outputs) {
        const node = this._pinNode(comp.id, pin);
        if (node < 0) continue;
        outputByNode.set(node, outputByNode.has(node) ? null : { compId: comp.id, pin });
      }
    }
    const links: ReplayLinks = { index: new Map(), producers: new Set(), upstream: new Map(), ringOf: new Map() };
    for (const { comp, index, inputs } of parts) {
      links.index.set(comp.id, index);
      for (const pin of inputs) {
        const node = this._pinNode(comp.id, pin);
        if (node < 0 || this._mcuEventDrivers.has(node) || solved.has(node)) continue;
        const source = outputByNode.get(node);
        if (!source || source.compId === comp.id) continue;
        let fed = links.upstream.get(comp.id);
        if (!fed) links.upstream.set(comp.id, (fed = new Map()));
        fed.set(pin, source);
        links.producers.add(source.compId);
      }
    }
    if (links.upstream.size === 0) return null;
    this._findReplayRings(links, parts);
    return links;
  }

  /**
   * EDGEIC4: the rings among linked parts (Tarjan's strongly connected
   * groups of two or more), kept where one MCU reaches every member's
   * inputs; a ring with no MCU, or two, replays as before.
   */
  private _findReplayRings(links: ReplayLinks, parts: ReadonlyArray<{ comp: SimComponent; index: number; inputs: readonly string[] }>): void {
    const readers = new Map<string, string[]>();
    for (const [reader, fed] of links.upstream) {
      for (const { compId } of fed.values()) {
        const list = readers.get(compId);
        if (!list) readers.set(compId, [reader]);
        else if (!list.includes(reader)) list.push(reader);
      }
    }
    const order = new Map<string, number>();
    const low = new Map<string, number>();
    const stack: string[] = [];
    const onStack = new Set<string>();
    const groups: string[][] = [];
    const visit = (id: string): void => {
      order.set(id, order.size);
      low.set(id, order.get(id)!);
      stack.push(id);
      onStack.add(id);
      for (const next of readers.get(id) ?? []) {
        if (!order.has(next)) {
          visit(next);
          low.set(id, Math.min(low.get(id)!, low.get(next)!));
        } else if (onStack.has(next)) {
          low.set(id, Math.min(low.get(id)!, order.get(next)!));
        }
      }
      if (low.get(id) !== order.get(id)) return;
      const group: string[] = [];
      let member: string;
      do {
        member = stack.pop()!;
        onStack.delete(member);
        group.push(member);
      } while (member !== id);
      if (group.length > 1) groups.push(group);
    };
    for (const id of links.producers) if (!order.has(id)) visit(id);
    const inputsOf = new Map(parts.map((p) => [p.comp.id, p.inputs]));
    for (const group of groups) {
      const ids = new Set(group);
      let mcuId: string | null = null;
      let single = true;
      for (const id of group) {
        for (const pin of inputsOf.get(id) ?? []) {
          const driver = this._mcuEventDrivers!.get(this._pinNode(id, pin));
          if (!driver) continue;
          if (mcuId !== null && driver.compId !== mcuId) single = false;
          mcuId = driver.compId;
        }
      }
      if (mcuId === null || !single) continue;
      const feeds = new Map<string, Array<{ pin: string; to: string; toPin: string }>>();
      for (const id of group) {
        for (const [toPin, source] of links.upstream.get(id) ?? []) {
          if (!ids.has(source.compId)) continue;
          const list = feeds.get(source.compId);
          if (list) list.push({ pin: source.pin, to: id, toPin });
          else feeds.set(source.compId, [{ pin: source.pin, to: id, toPin }]);
        }
      }
      const indices = group.map((id) => links.index.get(id)!).sort((a, b) => a - b);
      const ring: ReplayRing = { indices, ids, mcuId, feeds };
      for (const index of indices) links.ringOf.set(index, ring);
    }
  }

  // Shared empty handout for _mcuStepPinEvents' gated-out passes (the servo
  // and hcsr04 decoders only iterate it, and the servo's filter allocates a
  // fresh array regardless, so one frozen constant covers every caller).
  private static readonly _NO_REPLAY_SINK: McuReplaySink = Object.freeze({ record: () => {} });

  private static readonly _NO_STEP_PIN_EVENTS: readonly PinEvent[] = Object.freeze([] as PinEvent[]);

  /**
   * The raw step-event handout behind ctx.mcuStepPinEvents (servo PWM
   * decode, hcsr04 TRIG edges): the same consumed-once lifecycle as
   * _mcuInputEdges and _mergedDisplayEvents. Asking arms the start-level
   * recording (so the next advance arms _mcuEdgesPending), and the events
   * are handed out only while that advance's replay is still owed; the
   * first completed digital pass consumes the flag, so the NE555 split's
   * re-solves — and every later pass — cannot re-feed one MCU step's edges
   * into these decoders twice (at the base the split's second feed of the
   * boot-time [low, high] first-observation pair on TRIG read as a complete
   * pulse and armed a phantom echo 250 us after boot).
   */
  private _mcuStepPinEvents(compId: string): readonly PinEvent[] {
    this._mcuInputEdgesWanted = true;
    if (!this._mcuEdgesPending) return SimEngine._NO_STEP_PIN_EVENTS;
    return this._owedPinEvents(compId);
  }

  /** Restore the trusted pre-trial state while preserving failed-solve diagnostics. */
  private _restoreFailedSplitTrial(snap: StateSnapshot): void {
    const diagnostics: SolverDiagnosticsSnapshot = {
      lastIters: this.lastIters,
      lastConverged: false,
      lastSolveUs: this.lastSolveUs,
      lastMatrixSize: this.lastMatrixSize,
      lastMatrixSingular: this.lastMatrixSingular,
      lastMatrixIllConditioned: this.lastMatrixIllConditioned,
      lastRelativeResidual: this.lastRelativeResidual,
    };
    this.restoreState(snap);
    this.lastIters = diagnostics.lastIters;
    this.lastConverged = diagnostics.lastConverged;
    this.lastSolveUs = diagnostics.lastSolveUs;
    this.lastMatrixSize = diagnostics.lastMatrixSize;
    this.lastMatrixSingular = diagnostics.lastMatrixSingular;
    this.lastMatrixIllConditioned = diagnostics.lastMatrixIllConditioned;
    this.lastRelativeResidual = diagnostics.lastRelativeResidual;
  }

  getNetV(): Record<string, number> {
    return this.netV;
  }

  /** Resolve a component pin to its current deterministic net id. */
  getNetIdForPin(componentId: string, pinId: string): string | undefined {
    return this._pinToNetIndex.get(`${componentId}\0${pinId}`);
  }

  // ─── Small-signal AC exposure (Wave A5) ─────────────────────────────────
  // Read-only seams for the runSmallSignalAc driver (ac-analysis.ts). The
  // driver lives outside the engine, so the loaded topology layout and the
  // held operating-point solution are published here as pure reads — no new
  // mutable surface, and none of these are consulted by any transient pass.

  /** Matrix layout of the loaded topology. `size` includes branch rows;
   *  node rows occupy [0, nodeCount). Zeros before the first load(). */
  matrixDimensions(): { size: number; nodeCount: number } {
    return { size: this.mna?.size ?? 0, nodeCount: this.nodeCount };
  }

  /** MNA row for a net id: -1 for gnd, undefined for an unknown net. */
  netRow(netId: string): number | undefined {
    return this.nodeIdx?.get(netId);
  }

  /** Loaded components in circuit order (empty before the first load()). */
  loadedComponents(): readonly SimComponent[] {
    return this.circuit?.components ?? [];
  }

  /**
   * Build the read-only device facade for one small-signal AC analysis. A
   * fresh object per call — unlike the cached _deviceCtx — because the AC
   * input designation is per-analysis state that must not leak between
   * runs. Every member aliases the exact engine expression the transient
   * stamps read (see AcDeviceContext in device-registry.ts); the solution
   * accessors read the engine's last committed solve, which after a
   * converged dcOperatingPoint() is precisely the held operating point.
   */
  acDeviceContext(designation: { inputId: string | null }): AcDeviceContext {
    const engine = this;
    return {
      pinNode: (compId, pinId) => engine._pinNode(compId, pinId),
      boardPart: (compId) => engine._boardParts.get(compId),
      isOpenPin: (compId, pinId) => engine._isOpenPin(compId, pinId),
      vsrcRow: (key) => engine.vsrcIdx.get(key),
      internalNode: (compId, name) =>
        engine.internalNodeIdx.get(`${compId}:${name}`) ?? -1,
      sharesIdealSourceNodePair: (compId) => engine._parallelIdealSourceIds.has(compId),
      opVoltage: (row) =>
        engine._lastX ? engine._vAt(engine._lastX, row) : 0,
      opPinVoltage: (compId, pinId) =>
        engine._lastX
          ? engine._vAt(engine._lastX, engine._pinNode(compId, pinId))
          : 0,
      modelParam: (comp, key, fallback) => modelParam(comp, key, fallback),
      electricalSpecs: (comp) => specsForComponent(comp),
      catalogPart: (comp) => partFor(comp),
      envLux: (comp) => engine._envLux(comp),
      envTempC: (comp) => engine._envTempC(comp),
      ambientTempC: () => engine._ambientTempC(),
      junctionVt: () => engine._junctionVt(),
      junctionVf: (vfAt25C) => engine._junctionVf(vfAt25C),
      state: {
        get ptcs() {
          return engine.state.ptcs;
        },
        get thermalTemps() {
          return engine.state.thermalTemps;
        },
        get icState() {
          return engine.state.icState;
        },
        get ne555s() {
          return engine.state.ne555s;
        },
        get eeproms() {
          return engine.state.eeproms;
        },
        get relays() {
          return engine.state.relays;
        },
        get servos() {
          return engine.state.servos;
        },
        get hcsr04() {
          return engine.state.hcsr04;
        },
        get thermalDevices() {
          return engine.state.thermalDevices;
        },
      },
      hasFailure: (compId, kind, pinId = "") => engine._hasFailure(compId, kind, pinId),
      batteryOperatingPoint: (comp) => engine._batteryOperatingPoint(comp),
      icPowerInfoAtOp: (comp) =>
        engine._icPowerInfo(
          comp,
          // A missing solution (never solved) degrades to the all-zero
          // vector: every package then reads unpowered, which is the honest
          // small-signal picture of an engine with no committed OP.
          engine._lastX ?? new Float64Array(engine.mna?.size ?? 0),
        ),
      logicHighAtOp: (comp, pinId, power) =>
        engine._logicHigh(comp, pinId, engine._acOpVector(), power),
      logicHighHAtOp: (comp, pinId, power) =>
        engine._logicHighH(comp, pinId, engine._acOpVector(), power),
      readAddr4AtOp: (comp, power) =>
        engine._readAddr4(comp, engine._acOpVector(), power),
      simTime: () => engine.simTime,
      acInputMagnitude: (compId) => (compId === designation.inputId ? 1 : 0),
    };
  }

  /** Held OP solution for the AC facade's logic reads, with the same
   *  all-zero degradation icPowerInfoAtOp uses before any solve. */
  private _acOpVector(): Float64Array {
    return this._lastX ?? new Float64Array(this.mna?.size ?? 0);
  }

  /**
   * Serial output each microcontroller sent since the last call, keyed by component id, as Latin-1 text (one char
   * per byte). Boards that sent nothing are left out, so an idle circuit returns {}.
   */
  drainSerialOutput(): Record<string, string> {
    const out: Record<string, string> = {};
    for (const [id, mcu] of this.state.arduinos) {
      const bytes = mcu.drainSerialOutput?.();
      if (bytes && bytes.length > 0) out[id] = latin1(bytes);
    }
    return out;
  }

  /**
   * Each microcontroller's serial, I2C and SPI traffic since the last call, keyed by component id, with each event's
   * start `t` in seconds of simulation time. Boards with none are left out.
   */
  drainMcuBusEvents(): Record<string, Array<McuBusEvent & { t: number }>> {
    const out: Record<string, Array<McuBusEvent & { t: number }>> = {};
    for (const [id, mcu] of this.state.arduinos) {
      const drain = mcu.drainBusEvents?.();
      if (!drain || drain.events.length === 0) continue;
      const clock = this._mcuClockFor(id, mcu);
      const spans = clock.spans;
      // A board logs a step as it is asked for, so an I2C START held for the bus-free time can be logged ahead of a
      // byte that reaches the wires first; report them in the order they happen.
      const events = drain.events.slice().sort((a, b) => a.cycle - b.cycle);
      out[id] = events.map((e) => {
        // A span starts after the cycle the board stopped at: anything logged at that cycle came before the stop.
        let k = spans.length - 1;
        while (k > 0 && spans[k]!.fromCycle >= e.cycle) k--;
        return { ...e, t: spans[k]!.origin + e.cycle / drain.clockHz };
      });
      // Every later event is at or past the board's cycle count now, so only the newest span can place one.
      clock.spans = [spans[spans.length - 1]!];
    }
    return out;
  }

  /**
   * Each board's clock against the engine's: from `fromCycle` on, cycle c ran at simulation time origin + c / clockHz.
   * A board that runs keeps its origin (its step() runs exactly the cycles its steps add up to); time it does not
   * run, unpowered or paused, moves the origin on by that much, from the cycle it stopped at. Bus events are placed
   * by the span they fall in, so time the board loses after an event never moves it. Rebuilt with each new core,
   * and on resetArduino, from the simulation time the core booted at.
   */
  private _mcuClocks = new Map<string, { mcu: MicrocontrollerCore; spans: Array<{ fromCycle: number; origin: number }> }>();
  /** R176 (EDGEIC6): AVR boards found unpowered (held in reset) at an advance and not yet powered again. */
  private _avrHeldInReset = new Set<string>();

  private _mcuClockFor(id: string, mcu: MicrocontrollerCore) {
    let clock = this._mcuClocks.get(id);
    if (!clock || clock.mcu !== mcu) {
      clock = { mcu, spans: [{ fromCycle: 0, origin: this._mcuBootSimTime.get(id) ?? 0 }] };
      this._mcuClocks.set(id, clock);
    }
    return clock;
  }

  /** A board stood still at `cycle` for `lostSeconds` of simulation time: its later cycles ran that much later. */
  private _mcuClockLost(id: string, mcu: MicrocontrollerCore, cycle: number, lostSeconds: number): void {
    if (!(lostSeconds > 0)) return;
    const clock = this._mcuClockFor(id, mcu);
    const last = clock.spans[clock.spans.length - 1]!;
    const origin = last.origin + lostSeconds;
    if (last.fromCycle === cycle) last.origin = origin;
    else clock.spans.push({ fromCycle: cycle, origin });
  }

  /** Types `text` (Latin-1, one byte per char) into a microcontroller's serial port, as a serial monitor's Send does. */
  writeSerialInput(componentId: string, text: string): void {
    const mcu = this.state.arduinos.get(componentId);
    if (!mcu?.writeSerialInput) return;
    const bytes = new Uint8Array(text.length);
    for (let i = 0; i < text.length; i++) bytes[i] = text.charCodeAt(i) & 0xff;
    mcu.writeSerialInput(bytes);
  }

  /**
   * Source-level debugging of microcontrollers. Breakpoints and step targets are program byte addresses; a board
   * pauses before the instruction there and runs nothing while paused, while the rest of the circuit carries on
   * (a host that wants the whole circuit to stop pauses its own stepping when pausedMcus() is not empty). A board
   * rebuilt by load() starts with none, so a host sets them again after each load.
   */
  setMcuBreakpoints(componentId: string, addresses: readonly number[]): void {
    this.state.arduinos.get(componentId)?.setBreakpoints?.(addresses);
  }

  /** Resumes a paused board until it reaches one of `addresses` with its stack pointer at or above `minSp`. */
  stepMcu(componentId: string, addresses: readonly number[], minSp: number): void {
    this.state.arduinos.get(componentId)?.stepTo?.(addresses, minSp);
  }

  resumeMcu(componentId: string): void {
    this.state.arduinos.get(componentId)?.resume?.();
  }

  /** Paused boards, keyed by component id, with the address each is paused at; {} while all run. */
  pausedMcus(): Record<string, number> {
    const out: Record<string, number> = {};
    for (const [id, mcu] of this.state.arduinos) {
      const pc = mcu.pausedAt?.();
      if (pc != null) out[id] = pc;
    }
    return out;
  }

  mcuDebugSnapshot(componentId: string): McuDebugSnapshot | null {
    return this.state.arduinos.get(componentId)?.debugSnapshot?.() ?? null;
  }

  readMcuData(componentId: string, address: number, length: number): Uint8Array | null {
    return this.state.arduinos.get(componentId)?.readData?.(address, length) ?? null;
  }

  /** A board's EEPROM (a copy), or null for a component that is not a board or has none (W4AVR-24: the core's twin). */
  readMcuEeprom(componentId: string): Uint8Array | null {
    return this.state.arduinos.get(componentId)?.readEeprom?.() ?? null;
  }

  /**
   * Reset (restart) the simulated MCU for the given component id. `_cause` (`McuResetCause`) is accepted and ignored:
   * this engine runs no bootloader, so every reset starts the program at its first instruction.
   */
  resetArduino(componentId: string, _cause?: McuResetCause): void {
    const mcu = this.state.arduinos.get(componentId);
    if (mcu) {
      mcu.reset();
      // S18b — reset() rebuilds the core with its cycle counter back at 0
      // (both ArduinoMcu and RP2040Mcu), so the boot baseline moves too.
      const comp = this._componentById.get(componentId);
      if (comp && isArduinoBoardKind(comp.kind)) this._avrBooted(componentId);
      else this._mcuBootSimTime.set(componentId, this.simTime);
      this._mcuClocks.delete(componentId);
      this._pinSyncs.delete(componentId);
    }
  }

  /**
   * S18b — engine simTime at which each MCU core currently in `state.arduinos`
   * (re)booted (cycle counter 0). PinEvent.cycle (arduino.ts / rp2040.ts) is a
   * cumulative-since-boot counter, NOT step-relative, at each core's native
   * clock (16 MHz AVR / 125 MHz RP2040 — neither exposed on the shared
   * MicrocontrollerCore contract, so cycle-accurate peripheral decoders need
   * this baseline instead of assuming boot coincided with simTime 0: a hex/
   * script can be (re)flashed mid-simulation, and resetArduino() rebuilds the
   * core independently of any circuit reload). Captured wherever `load()`
   * actually constructs a NEW core object, and on resetArduino(); pruned
   * alongside microbitDrives above.
   */
  private _mcuBootSimTime = new Map<string, number>();

  /**
   * A fresh AVR core (load, a new hex, resetArduino): its cycle 0 runs AVR_START_UP_CYCLES of powered time from now,
   * the ATmega328P datasheet's 16K CK + 14 CK + 65 ms on the boards' 0xFF low fuse (EDGEIC5). The core holds the
   * whole cycles itself (holdStartUp), run down by powered steps only; an unpowered step loses its clock as before.
   */
  private _avrBooted(id: string): void {
    this._mcuBootSimTime.set(id, this.simTime + AVR_START_UP_S);
    this.state.arduinos.get(id)?.holdStartUp?.(AVR_START_UP_CYCLES);
  }

  /** Program-driven micro:bit edge-pin states (P0/P1/P2), pushed from the client
   *  embedded sim. Keyed by component id → { pinId → { mode, value } }. Runtime
   *  only; PRUNED to live boards on load() (surviving boards keep their drives —
   *  the embedded sim keeps running across circuit edits and only re-pushes on
   *  change; the host clears a board's entry on flash/reset/power-off). */
  private microbitDrives = new Map<string, Record<string, { mode: "digital" | "analog"; value: number }>>();

  setMicrobitDrive(
    componentId: string,
    drives: Record<string, { mode: "digital" | "analog"; value: number }>,
  ): void {
    this.microbitDrives.set(componentId, drives);
  }

  getElementI(): Record<string, number> {
    return this.elementI;
  }

  /**
   * The current (A) a chip draws into its positive supply pin at the last
   * accepted solve, positive while it draws; undefined for a part whose own
   * draw is not modelled (DeviceModel.supplyCurrent) and before any solve.
   */
  getSupplyCurrent(compId: string): number | undefined {
    const comp = this._componentById.get(compId);
    const x = this._lastX;
    if (!comp || !x || x.length !== this.mna?.size) return undefined;
    const heldPower = this._heldPower;
    this._heldPower = this._lastHeldPower;
    try {
      return getDeviceModel(comp.kind)?.supplyCurrent?.(this._deviceCtx, comp, x);
    } finally {
      this._heldPower = heldPower;
    }
  }

  /** Runtime chemistry/SoC state for battery telemetry and user readouts. */
  getBatteryState(compId: string): BatteryRuntimeReadout | undefined {
    const candidate = this._componentById.get(compId);
    const comp = candidate?.kind === "battery_pack" ? candidate : undefined;
    const state = this.state.batteries.get(compId);
    if (!comp || !state) return undefined;
    const battery = this._batteryOperatingPoint(comp);
    return {
      profileId: battery.profile.id,
      label: battery.profile.label,
      soc: state.soc,
      openCircuitVoltageV: battery.point.openCircuitVoltageV * battery.nominalVoltageScale,
      internalResistanceOhm: battery.point.internalResistanceOhm,
      remainingCapacityCoulombs: battery.point.remainingCapacityCoulombs,
      dischargedCoulombs: state.dischargedCoulombs,
      rejectedRechargeCoulombs: state.rejectedRechargeCoulombs,
      modelTemperatureC: battery.point.modelTemperatureC,
      temperatureWasClamped: battery.point.temperatureWasClamped,
    };
  }

  /**
   * W7.1 — Returns the committed motor state (iWinding + omega) for the given
   * component ID, or undefined if no motor with that ID exists.
   *
   * Used by tests and future UI indicators to read rotor speed (omega, rad/s)
   * and winding current without re-running the companion formula.
   * RPM = omega * 60 / (2π).
   */
  getMotorState(compId: string): MotorEngineState | undefined {
    return this.state.motors.get(compId);
  }

  /**
   * W7.2 — Returns the committed servo state for the given component ID, or
   * undefined if the component is not known.
   *
   * Used by tests and future UI to read the decoded shaft angle and PWM timing.
   */
  getServoState(compId: string): ServoEngineState | undefined {
    return this.state.servos.get(compId);
  }

  /**
   * W7.2 — Returns the committed stepper state for the given component ID, or
   * undefined if the component is not known.
   *
   * Used by tests and future UI to read coil currents, phase, and position.
   */
  getStepperState(compId: string): StepperEngineState | undefined {
    return this.state.steppers.get(compId);
  }

  /**
   * S18b — Returns the committed HC-SR04 state (TRIG/ECHO state machine) for
   * the given component ID, or undefined if the component is not known.
   * Used by tests and future UI to read phase/schedule without violating the
   * private-state encapsulation in production paths.
   */
  getHcsr04State(compId: string): Hcsr04EngineState | undefined {
    return this.state.hcsr04.get(compId);
  }

  /**
   * Earliest pending physical/discrete event across sensors and delayed logic,
   * or null if none are scheduled. sim.worker.ts clamps each step's h so it
   * lands exactly on this instant
   * (guarded to h >= H_MIN) instead of letting an adaptive step grow past a
   * µs-scale edge — the NE555 sub-step crossing split (see `step()` above) is
   * the in-engine precedent for aligning a step boundary to a physical edge
   * rather than sampling it at whatever granularity the adaptive h happens
   * to be at. Unlike the 555 case (always exactly one step ahead), an hcsr04
   * echo can be scheduled tens of milliseconds out, so the clamp lives in the
   * OUTER batch loop rather than inside step() itself.
   */
  nextScheduledEventTime(): number | null {
    let next: number | null = null;
    const consider = (value: number): void => {
      if (Number.isFinite(value) && value > this.simTime && (next === null || value < next)) next = value;
    };
    for (const st of this.state.hcsr04.values()) {
      consider(st.echoRiseAt);
      consider(st.echoFallAt);
    }
    if (this._nextDigitalDueTimeCache !== null && this._nextDigitalDueTimeCache <= this.simTime) {
      this._digitalDueCacheDirty = true;
    }
    if (this._digitalDueCacheDirty) {
      this._nextDigitalDueTimeCache = null;
      for (const state of this.state.icState.values()) {
        for (const [key, value] of Object.entries(state)) {
          if (
            key.startsWith(DIGITAL_DUE_PREFIX)
            && Number.isFinite(value)
            && value > this.simTime
            && (this._nextDigitalDueTimeCache === null || value < this._nextDigitalDueTimeCache)
          ) {
            this._nextDigitalDueTimeCache = value;
          }
        }
      }
      this._digitalDueCacheDirty = false;
    }
    if (this._nextDigitalDueTimeCache !== null) consider(this._nextDigitalDueTimeCache);
    return next;
  }

  /**
   * S18b — hard cap on step size (comfortably under the fixed 250 µs
   * TRIG-fall-to-ECHO-rise delay) whenever the circuit contains any hcsr04,
   * or null otherwise. sim.worker.ts's runBatch applies this ALONGSIDE the
   * nextScheduledEventTime() clamp, and for a different reason: that clamp
   * only protects a step that begins AFTER a schedule is already known. The
   * very step in which a TRIG fall is detected and the schedule is BORN has
   * no such advance warning — nextScheduledEventTime() was null when that
   * step's h was chosen. Without this cap, a step larger than ~250 µs could
   * ALSO already be "due" for the freshly-created echoRiseAt by the time
   * the state pass computes it (this.simTime + h already past tFall + 250 µs),
   * silently skipping the rise straight to "active" a full step late and
   * corrupting the ECHO pulse width as measured by a real pulseIn/
   * time_pulse_us caller. Keeping every step under the 250 µs delay
   * guarantees echoRiseAt (>= stepStart + 250 µs, since tFall >= stepStart)
   * always exceeds this.simTime + h (<= stepStart + h < stepStart + 250 µs),
   * so the schedule is always seen "not yet due" in its birth step and the
   * outer nextScheduledEventTime() clamp gets a fair chance to react on a
   * later, appropriately-shrunk step.
   */
  hcsr04MaxStepH(): number | null {
    if (!this.circuit) return null;
    return this._hasHcsr04 ? HCSR04_MAX_STEP_H : null;
  }

  /**
   * S18b — drains HC-SR04 -> micro:bit ECHO bridge events queued since the
   * last call. See Hcsr04EngineState.pendingEchoEvent for why this lives
   * inside the per-component state map rather than a free-standing queue.
   */
  takeHcsr04EchoEvents(): Hcsr04EchoEvent[] {
    const out: Hcsr04EchoEvent[] = [];
    for (const st of this.state.hcsr04.values()) {
      if (st.pendingEchoEvent) {
        out.push(st.pendingEchoEvent);
        st.pendingEchoEvent = null;
      }
    }
    return out;
  }

  /**
   * Returns the committed IC state record for the given component ID, or
   * undefined if the component has no IC state.  Used by tests to inspect
   * the state of ULN, buzzer, speaker, and sequential IC components, and by
   * physics telemetry for the buzzer/speaker sounding readout, without
   * violating the private-state encapsulation in production paths.
   */
  getIcState(compId: string): Record<string, number> | undefined {
    return this.state.icState.get(compId);
  }

  /**
   * H11 diagnostics: MCU-step readback shadows installed since the last
   * load(). Zero for every circuit without a registered clocked part the MCU
   * both writes and reads — the guard the identity tests pin.
   */
  get readbackShadowInstalls(): number {
    return this._readbackShadowInstalls;
  }

  /** Per-board runtime state for onboard LED/button art. Only boards with an MCU are included. */
  getArduinoState(): Record<string, import("../messages.js").ArduinoState> {
    if (!this.circuit) return {};
    const result: Record<string, import("../messages.js").ArduinoState> = {};
    for (const comp of this._mcuComponents) {
      const mcu = this.state.arduinos.get(comp.id);
      const powered = this._mcuPowered(comp);
      // Onboard LED: Arduino = D13, Pico = GP25 (both surfaced via the d13High flag).
      const ledPin = comp.kind === "raspberry_pi_pico" ? "gp25" : "d13";
      const ledDrive = mcu ? mcu.pinDriveState(ledPin) : "input";
      const rgb = powered && mcu instanceof UpduinoMcu ? mcu.rgb() : undefined;
      const error = mcu instanceof UpduinoMcu ? mcu.error : null;
      const slowed = mcu instanceof UpduinoMcu && mcu.slowed;
      result[comp.id] = {
        ...(rgb ? { rgb } : {}),
        ...(error ? { error } : {}),
        ...(slowed ? { slowed } : {}),
        powered,
        d13High: ledDrive === "out-high",
        resetActive: false,
        txActivity: false,
        rxActivity: false,
      };
    }
    return result;
  }

  /**
   * Per-channel currents (A) for multi-junction LED parts.
   *
   * rgb_led:      [r, g, b]                   — indices 0-2
   * bicolor_led:  [a1, a2]                    — indices 0-1
   * seg7_cc/ca:   [a, b, c, d, e, f, g, dp]   — indices 0-7
   *
   * The renderer uses these to decide lit/brightness state instead of reading
   * raw net voltages, so the display reflects real diode-level current.
   */
  getElementChannelI(): Record<string, number[]> {
    if (!this.circuit) return {};
    const result: Record<string, number[]> = {};
    const x = this._lastX;
    if (!x) return result;
    const vt = this._junctionVt();
    const VtN = N_LED * vt;
    for (const comp of this.circuit.components) {
      if (comp.kind === "rgb_led" && !comp.params.burnt && !this._hasFailure(comp.id, "led_failed")) {
        const comKNode = this._pinNode(comp.id, "com_k");
        const channels: [string, string, number][] = [
          ["r_a", "vf_r", 1.8],
          ["g_a", "vf_g", 2.0],
          ["b_a", "vf_b", 3.0],
        ];
        const currents: number[] = [];
        const iRated = Number(comp.params.iRated ?? IRATED_LED);
        for (const [aPin, vfParam, vfDefault] of channels) {
          const vf25 = Number(comp.params[vfParam] ?? vfDefault);
          const Vf = this._junctionVf(vf25);
          const Rs = ledChannelResistance(comp, vfParam, vf25, iRated);
          const Is = shockleyIsFromVf(Vf, iRated, N_LED, vt, Rs);
          const vSat = Math.min(Math.max(40 * VtN, Vf + 5 * VtN), 80 * VtN);
          const vdCh = this._vAt(x, this._pinNode(comp.id, aPin)) - this._vAt(x, comKNode);
          currents.push(Math.max(0, shockleyDiodeCurrent(vdCh, Is, N_LED, vt, vSat, Rs)));
        }
        result[comp.id] = currents;
      } else if (comp.kind === "bicolor_led" && !comp.params.burnt && !this._hasFailure(comp.id, "led_failed")) {
        const kNode = this._pinNode(comp.id, "k");
        const iRated = Number(comp.params.iRated ?? IRATED_LED);
        const channels: [string, string, number][] = [
          ["a1", "vf1", 1.8],
          ["a2", "vf2", 2.0],
        ];
        const currents: number[] = [];
        for (const [aPin, vfParam, vfDefault] of channels) {
          const vf25 = Number(comp.params[vfParam] ?? vfDefault);
          const Vf = this._junctionVf(vf25);
          const Rs = ledChannelResistance(comp, vfParam, vf25, iRated);
          const Is = shockleyIsFromVf(Vf, iRated, N_LED, vt, Rs);
          const vSat = Math.min(Math.max(40 * VtN, Vf + 5 * VtN), 80 * VtN);
          const vd = this._vAt(x, this._pinNode(comp.id, aPin)) - this._vAt(x, kNode);
          currents.push(Math.max(0, shockleyDiodeCurrent(vd, Is, N_LED, vt, vSat, Rs)));
        }
        result[comp.id] = currents;
      } else if ((comp.kind === "seg7_cc" || comp.kind === "seg7_ca")) {
        // Per-segment diode currents in canonical order [a,b,c,d,e,f,g,dp].
        // The renderer indexes this array positionally to decide lit/brightness.
        const SEG7_CH = ["a", "b", "c", "d", "e", "f", "g", "dp"] as const;
        const commonAnode = comp.kind === "seg7_ca";
        const specs = specsForComponent(comp);
        const vf25 = Number(comp.params.vf ?? specs?.vf ?? 2.0);
        const Vf = this._junctionVf(vf25);
        const iRated = Number(comp.params.iRated ?? specs?.if_max ?? 0.02);
        const Rs = seg7SeriesResistance(comp, specs, vf25, iRated);
        const Is = shockleyIsFromVf(Vf, iRated, N_LED, vt, Rs);
        const vSat = Math.min(Math.max(40 * VtN, Vf + 5 * VtN), 80 * VtN);
        // buildNets bonds COM and COM2 to one package node. Prefer the canonical
        // COM label; the COM2 fallback supports malformed/legacy pin lists.
        let comN: number;
        if (!this._isOpenPin(comp.id, "com")) {
          comN = this._pinNode(comp.id, "com");
        } else if (!this._isOpenPin(comp.id, "com2")) {
          comN = this._pinNode(comp.id, "com2");
        } else {
          comN = -2; // sentinel: neither COM pin is wired — skip all segments
        }
        const currents: number[] = [];
        for (const seg of SEG7_CH) {
          if (comN === -2) {
            currents.push(0);
            continue;
          }
          const segN = this._pinNode(comp.id, seg);
          if (this._isOpenPin(comp.id, seg)) {
            currents.push(0);
            continue;
          }
          const [ai, ci] = commonAnode ? [comN, segN] : [segN, comN];
          const vd = this._vAt(x, ai) - this._vAt(x, ci);
          currents.push(Math.max(0, shockleyDiodeCurrent(vd, Is, N_LED, vt, vSat, Rs)));
        }
        result[comp.id] = currents;
      } else if (comp.kind === "resistor_array" || comp.kind === "resistor_array_sip") {
        // Per-channel currents [ch1, ch2, ch3, ch4] — each channel is ai<->bi.
        // The renderer can use these to display individual channel loads.
        const rArrCh = Math.max(1, Number(comp.params.resistance ?? 10000));
        const chCurrents: number[] = [];
        for (let i = 1; i <= 4; i++) {
          if (this._hasFailure(comp.id, "resistor_overload", `ch${i}`)) {
            chCurrents.push(0);
            continue;
          }
          const va = this._vAt(x, this._pinNode(comp.id, `a${i}`));
          const vb = this._vAt(x, this._pinNode(comp.id, `b${i}`));
          chCurrents.push((va - vb) / rArrCh);
        }
        result[comp.id] = chCurrents;
      }
    }
    return result;
  }

  /** Per-component display state committed at the end of the last step. */
  getDisplayState(): Record<string, DisplayInfo> { return this._displayState; }

  // ─── Internal ─────────────────────────────────────────────────────────

  /** Net ID for the net that contains (compId, pinId), or null. */
  private _netIdForPin(compId: string, pinId: string): string | null {
    return this._pinToNetIndex.get(`${compId}\0${pinId}`) ?? null;
  }

  /**
   * Compare pre-step and post-step 555 states to find the earliest
   * threshold-crossing fraction within (0,1). Returns null if no 555 flipped.
   *
   * Derivation: voltage moves approximately linearly across the step, so
   *   frac = (V_target − V_pre) / (V_post − V_pre)
   * The frac is clamped to [0.02, 0.98] to keep both sub-steps non-trivial.
   */
  /** Whether any NE555's output state differs from `preNe555s`. */
  private _ne555Switched(preNe555s: Map<string, NE555EngineState>): boolean {
    for (const comp of this._ne555Components) {
      const prev = preNe555s.get(comp.id) ?? { outHigh: true };
      const next = this.state.ne555s.get(comp.id) ?? { outHigh: true };
      if (prev.outHigh !== next.outHigh) return true;
    }
    return false;
  }

  private _find555CrossingFrac(
    preNetV: Record<string, number>,
    preNe555s: Map<string, NE555EngineState>,
  ): number | null {
    let minFrac: number | null = null;

    for (const comp of this._ne555Components) {

      const prev = preNe555s.get(comp.id) ?? { outHigh: true };
      const next = this.state.ne555s.get(comp.id) ?? { outHigh: true };
      if (prev.outHigh === next.outHigh) continue;

      // Estimate VCC from pre-step value (assumed stable over one step).
      const vccId = this._netIdForPin(comp.id, "8");
      const vVcc = vccId ? (preNetV[vccId] ?? 5) : 5;

      let frac: number | null = null;

      if (prev.outHigh && !next.outHigh) {
        // RESET: THR (pin 6) crossed above 2/3·VCC.
        const thrId = this._netIdForPin(comp.id, "6");
        if (thrId) {
          const vPre = preNetV[thrId] ?? 0;
          const vPost = this.netV[thrId] ?? 0;
          const target = (2 / 3) * vVcc;
          const dv = vPost - vPre;
          if (Math.abs(dv) > 1e-10) frac = (target - vPre) / dv;
        }
      } else {
        // SET: TRIG (pin 2) crossed below 1/3·VCC.
        const trigId = this._netIdForPin(comp.id, "2");
        if (trigId) {
          const vPre = preNetV[trigId] ?? 0;
          const vPost = this.netV[trigId] ?? 0;
          const target = (1 / 3) * vVcc;
          const dv = vPost - vPre;
          if (Math.abs(dv) > 1e-10) frac = (target - vPre) / dv;
        }
      }

      if (frac !== null) {
        const clamped = Math.max(0.02, Math.min(0.98, frac));
        if (minFrac === null || clamped < minFrac) minFrac = clamped;
      }
    }

    return minFrac;
  }

  /** Net rows anchored as isolated sections' references (see ISOLATED_SECTION_ANCHOR_G). */
  isolatedSectionAnchorRows(): readonly number[] {
    return this._isolatedSectionAnchorRows;
  }

  /**
   * Find the electrically isolated sections of the loaded circuit and pick
   * one anchor row in each. A section is a union of net rows: every pin of a
   * component joins one group unless its model declares galvanicGroups, so
   * sections never depend on a switch's position, a relay contact or a
   * failure state, and a running circuit cannot close a path from an
   * anchored section to ground. Internal nodes stay out: each couples only
   * within its own group, which an anchored or grounded section already
   * fixes.
   *
   * The same union finds the supply-gated parts that have no supply return.
   * Such a part conducts only while powered, so it joins once its VCC and
   * GND rows are joined without it, and a part that joins can complete
   * another's return, hence the repeat. A part still waiting would return its
   * supply current through nothing but itself, so it cannot stay powered: its
   * stamps pull the floating rail onto the other one. A floating ground rail
   * then drops back to the shunts' 0 V and powers it again, and Newton
   * alternated between the two on every iterate, so no step converged (a 555
   * whose ground is on a breadboard rail wired to nothing). _icPowerInfo
   * reads such a part as unpowered for the whole load, and it joins no
   * section: through its own power pins it would merge the island on one
   * side of its missing supply return into the section on the other, while
   * its off stamps leave that island without a reference row. An island left
   * holding charge then rested on the node shunts alone, and no step
   * converged at any size. The island stays what the rest of the wiring
   * makes it, an isolated section with its own anchor.
   */
  private _compileIsolatedSectionAnchors(circuit: SimCircuit): void {
    const netRows = this.nodeCount - this.internalNodeIdx.size;
    const ground = netRows;
    const parent = new Int32Array(netRows + 1);
    for (let i = 0; i <= netRows; i++) parent[i] = i;
    const find = (i: number): number => {
      while (parent[i] !== i) {
        parent[i] = parent[parent[i]!]!;
        i = parent[i]!;
      }
      return i;
    };
    const join = (comp: SimComponent, byPin: ReadonlyMap<string, number>): void => {
      const groups = getDeviceModel(comp.kind)?.galvanicGroups?.(comp)
        ?? [comp.pins.map((pin) => pin.id)];
      for (const group of groups) {
        let root = -1;
        for (const pinId of group) {
          const row = byPin.get(pinId);
          if (row === undefined) continue;
          const r = find(row < 0 ? ground : row);
          if (root < 0) root = r;
          else if (r !== root) parent[r] = root;
        }
      }
    };
    type GatedPart = { comp: SimComponent; byPin: ReadonlyMap<string, number>; vcc: number; gnd: number };
    let waiting: GatedPart[] = [];
    for (const comp of circuit.components) {
      const byPin = this._pinNodeByComp.get(comp.id);
      if (!byPin) continue;
      if (SUPPLY_GATED_KINDS.has(comp.kind)) {
        const { vccPin, gndPin } = supplyPinsForComponent(comp);
        const vcc = vccPin === null ? undefined : byPin.get(vccPin);
        const gnd = gndPin === null ? undefined : byPin.get(gndPin);
        if (vcc !== undefined && gnd !== undefined) {
          waiting.push({ comp, byPin, vcc: vcc < 0 ? ground : vcc, gnd: gnd < 0 ? ground : gnd });
          continue;
        }
      }
      join(comp, byPin);
    }
    for (let joined = true; joined;) {
      joined = false;
      const stillWaiting: GatedPart[] = [];
      for (const part of waiting) {
        if (find(part.vcc) === find(part.gnd)) {
          join(part.comp, part.byPin);
          joined = true;
        } else {
          stillWaiting.push(part);
        }
      }
      waiting = stillWaiting;
    }
    this._noSupplyReturnIds = new Set(waiting.map((part) => part.comp.id));

    // Prefer a source's return terminal, then a board's ground, as buildNets
    // does for the circuit's ground, so a second battery reads 0 V at its own
    // negative terminal and a second board at its GND. The lowest row alone
    // could be an input or an open contact's net, which conducts to nothing:
    // the section's rails then rested on the node shunts, moved by volts as
    // its logic outputs switched, and took its floating inputs across their
    // thresholds with them, so Newton alternated and no step converged.
    const groundRoot = find(ground);
    const anchors = new Map<number, number>();
    for (const referencePin of [sourceReturnPinId, boardGroundPinId]) {
      for (const comp of circuit.components) {
        const pinId = referencePin(comp);
        const row = pinId === undefined ? undefined : this._pinNodeByComp.get(comp.id)?.get(pinId);
        if (row === undefined || row < 0) continue;
        const root = find(row);
        if (root !== groundRoot && !anchors.has(root)) anchors.set(root, row);
      }
    }
    for (let row = 0; row < netRows; row++) {
      const root = find(row);
      if (root !== groundRoot && !anchors.has(root)) anchors.set(root, row);
    }
    this._isolatedSectionAnchorRows = [...anchors.values()].sort((a, b) => a - b);

    const looseReturns = new Set<number>();
    for (const comp of circuit.components) {
      const pinId = sourceReturnPinId(comp) ?? boardGroundPinId(comp);
      const row = pinId === undefined ? undefined : this._pinNodeByComp.get(comp.id)?.get(pinId);
      if (row !== undefined && row >= 0 && !this._isolatedSectionAnchorRows.includes(row)) looseReturns.add(row);
    }
    this._looseReturnRows = [...looseReturns];
    this._heldReturns = new Map();
  }

  private _buildMatrix(): void {
    this.nodeIdx = new Map();
    let idx = 0;
    for (const n of this.nets) {
      this.nodeIdx.set(n.id, n.id === "gnd" ? -1 : idx++);
    }

    // Wave A6: internal solver nodes, allocated after every net node and
    // included in nodeCount so the node-row machinery (RSHUNT seed, gmin
    // overlay, _vAt bounds, the AC system's node loop) covers them without
    // any per-pass special case. They stay out of nodeIdx, so the netV
    // extraction — which iterates nets only — can never publish one.
    // Circuits without internal-node kinds allocate nothing here, keeping
    // every existing row index (and therefore every solve) bit-identical.
    this.internalNodeIdx = new Map();
    for (const c of this.circuit!.components) {
      const model = getDeviceModel(c.kind);
      if (!model?.internalNodes) continue;
      for (const name of model.internalNodes(c)) {
        this.internalNodeIdx.set(`${c.id}:${name}`, idx++);
      }
    }
    // The Nano's VUSB node, between the USB host branch and D1, and the
    // micro:bit's +3.3V_IF, between its USB regulator and D1.
    for (const c of this.circuit!.components) {
      if (c.kind === "arduino_nano" && Number(c.params.usb_power ?? 1) !== 0) {
        this.internalNodeIdx.set(`${c.id}:vusb`, idx++);
      } else if (c.kind === "microbit" && Number(c.params.power ?? 1) !== 0) {
        this.internalNodeIdx.set(`${c.id}:3v3_if`, idx++);
      }
    }
    this.nodeCount = idx;

    this.vsrcIdx = new Map();
    let vsrcCount = 0;
    for (const c of this.circuit!.components) {
      // Wave A4: a registered kind owns its branch-row allocation. Rows are
      // claimed in the model's returned order at this component's position,
      // so allocation order — and therefore every row index — is unchanged
      // for kinds still handled by the chain below.
      const deviceModel = getDeviceModel(c.kind);
      if (deviceModel) {
        if (deviceModel.branchRows) {
          for (const rowKey of deviceModel.branchRows(c, this._deviceCtx)) {
            this.vsrcIdx.set(rowKey, this.nodeCount + vsrcCount++);
          }
        }
        continue;
      }
      if (isMcuBoardKind(c.kind) && Number(c.params.usb_power ?? 1) !== 0) {
        this.vsrcIdx.set(`${c.id}:usb`, this.nodeCount + vsrcCount++);
      } else if (c.kind === "microbit" && Number(c.params.power ?? 1) !== 0) {
        this.vsrcIdx.set(`${c.id}:usb`, this.nodeCount + vsrcCount++);
      }
    }

    this.mna = createLinearSystem(this.nodeCount + vsrcCount);
  }

  /**
   * Compile topology facts that are immutable until the next load(). The old
   * implementation rediscovered these facts by scanning every net (and, for
   * open pins, every wire plus a freshly allocated Set) on each stamp/read.
   * Keeping the exact legacy rules here makes the hot paths O(1) without
   * changing what counts as an externally connected package pin.
   */
  private _compileRuntimeMetadata(circuit: SimCircuit): void {
    this._componentById = new Map(circuit.components.map((component) => [component.id, component]));
    this._pinToNetIndex = new Map();
    this._pinNodeIndex = new Map();
    this._openPinKeys = new Set();
    this._pinNodeByComp = new Map();
    this._openPinsByComp = new Map();
    this._floatingNoiseCache = new Map();
    this._thermalProfileCache.clear();
    this._batteryModelCache.clear();
    this._combinationalEvalCache.clear();
    this._fixedNodeSet = null;
    this._solvedEdgeNodeSet = null;
    this._nextDigitalDueTimeCache = null;
    this._digitalDueCacheDirty = true;
    this._stepBreakpoints = [];
    this._ne555Components = circuit.components.filter((component) => component.kind === "ne555");
    this._hasNe555 = this._ne555Components.length > 0;
    this._combinationalComponents = circuit.components.filter((component) => COMBINATIONAL_IC_KINDS.has(component.kind));
    this._hasHcsr04 = circuit.components.some((component) => component.kind === "hcsr04");
    this._mcuComponents = circuit.components.filter((component) => isMcuBoardKind(component.kind));
    this._benchPsuComponents = circuit.components.filter((component) => component.kind === "bench_psu");
    this._hasTransistors = circuit.components.some((component) => TRANSISTOR_KINDS.has(component.kind));
    this._regenerativeLoops = findRegenerativeLoops(circuit.components, this.nets).map((loop) =>
      loop.map((id) => this._componentById.get(id)!),
    );
    this._stuckOnBalance = false;
    this._supplyRatedComponents = circuit.components.filter((component) => component.kind in MCU_SUPPLY_ABS_MAX);
    // H11 readback: nets only change on load(), so the per-load candidate
    // scan (and its diagnostics counter) restart here.
    this._readbackCandidates = null;
    this._readbackShadowInstalls = 0;
    // Rebuilt for the new wiring at the next step, from what the old ones knew of a board that runs on.
    if (this._pinSyncs.size > 0) this._pinSyncsBefore = this._pinSyncs;
    this._pinSyncs = new Map();
    this._latchedParts.clear();
    // EDGEIC: chains are a property of the nets, which only load() changes.
    this._replayLinks = undefined;
    // Wave A4: bucket membership is (engine const set) OR (registry hook
    // present). Migrated kinds remain listed in the sets, so the union is an
    // exact no-op for them; only a third-party registered kind can extend a
    // bucket. Order is still the circuit's component order in every case.
    this._stateUpdateComponents = circuit.components.filter((component) =>
      STATE_UPDATE_KINDS.has(component.kind)
      || getDeviceModel(component.kind)?.commitState !== undefined,
    );
    this._digitalUpdateComponents = circuit.components.filter((component) =>
      DIGITAL_UPDATE_KINDS.has(component.kind)
      || getDeviceModel(component.kind)?.updateDigital !== undefined,
    );
    this._failureUpdateComponents = circuit.components.filter((component) =>
      PASSIVE_FAILURE_UPDATE_KINDS.has(component.kind)
      || getDeviceModel(component.kind)?.updateFailures !== undefined
      || Boolean(specsForComponent(component)?.vcc_range),
    );
    this._thermalComponents = circuit.components.filter((component) => Boolean(this._thermalProfile(component)));
    this._staticIdealSourceIds = new Set(
      circuit.components
        .filter((component) =>
          STATIC_IDEAL_SOURCE_KINDS.has(component.kind)
          && component.pins.length >= 2
          && this.vsrcIdx.has(component.id),
        )
        .map((component) => component.id),
    );
    // Wave A4: registry staticStamp unions with the engine set the same way
    // (no-op for migrated kinds, extension point for third-party kinds).
    const isFullStaticStampKind = (kind: string): boolean =>
      FULL_STATIC_STAMP_KINDS.has(kind)
      || getDeviceModel(kind)?.staticStamp === true;
    this._staticStampComponents = circuit.components.filter((component) =>
      isFullStaticStampKind(component.kind),
    );
    this._dynamicStampComponents = circuit.components.filter((component) =>
      !isFullStaticStampKind(component.kind),
    );
    // Resolve each bucket's device-model pointers once per load (see the
    // field block's comment). Same registry lookup the passes used to do
    // per visit, so dispatch targets — and therefore float order — are
    // untouched; a kind registered after this load already could not join
    // the hook-derived buckets above, so caching adds no new staleness.
    const modelFor = (component: SimComponent): DeviceModel | undefined =>
      getDeviceModel(component.kind);
    this._stateUpdateModels = this._stateUpdateComponents.map(modelFor);
    this._digitalUpdateModels = this._digitalUpdateComponents.map(modelFor);
    this._failureUpdateModels = this._failureUpdateComponents.map(modelFor);
    this._staticStampModels = this._staticStampComponents.map(modelFor);
    this._dynamicStampModels = this._dynamicStampComponents.map(modelFor);
    this._elementCurrentModels = circuit.components.map(modelFor);

    for (const net of this.nets) {
      const row = this.nodeIdx.get(net.id) ?? -1;
      for (const [componentId, pinId] of net.pins) {
        const key = `${componentId}\0${pinId}`;
        this._pinToNetIndex.set(key, net.id);
        this._pinNodeIndex.set(key, row);
        let byPin = this._pinNodeByComp.get(componentId);
        if (!byPin) {
          byPin = new Map();
          this._pinNodeByComp.set(componentId, byPin);
        }
        byPin.set(pinId, row);
      }
    }

    const openPins = classifyOpenPins(circuit, this.nets, (componentId, pinId) => {
      const component = this._componentById.get(componentId);
      return component ? undrivenInputFamily(component, pinId) : null;
    });
    this._openPinKeys = new Set(openPins.open);
    this._openFloatKeyByComp = new Map();
    for (const [key, shared] of openPins.floatKey) {
      const [componentId, pinId] = key.split("\0") as [string, string];
      let byPin = this._openFloatKeyByComp.get(componentId);
      if (!byPin) this._openFloatKeyByComp.set(componentId, (byPin = new Map()));
      byPin.set(pinId, shared);
    }
    this._openPulledHighByComp = new Map();
    for (const key of openPins.pulledHigh) {
      const [componentId, pinId] = key.split("\0") as [string, string];
      let pins = this._openPulledHighByComp.get(componentId);
      if (!pins) this._openPulledHighByComp.set(componentId, (pins = new Set()));
      pins.add(pinId);
    }
    for (const key of openPins.open) {
      const [componentId, pinId] = key.split("\0") as [string, string];
      let open = this._openPinsByComp.get(componentId);
      if (!open) {
        open = new Set();
        this._openPinsByComp.set(componentId, open);
      }
      open.add(pinId);
    }
  }

  /** Compile RSHUNT plus topology-only ideal-source incidence once per load. */
  private _rebuildStaticStampBase(): void {
    if (!this.circuit || !this.mna) return;
    this.mna.clear();
    for (let row = 0; row < this.nodeCount; row++) {
      this.mna.add(row, row, NODE_RSHUNT_G);
    }
    for (const row of this._isolatedSectionAnchorRows) {
      this.mna.add(row, row, ISOLATED_SECTION_ANCHOR_G);
    }
    for (const [row, volts] of this._heldReturns) {
      this.mna.add(row, row, ISOLATED_SECTION_ANCHOR_G);
      this.mna.addB(row, volts * ISOLATED_SECTION_ANCHOR_G);
    }
    for (const componentId of this._staticIdealSourceIds) {
      const component = this._componentById.get(componentId);
      const branch = this.vsrcIdx.get(componentId);
      if (!component || branch === undefined) continue;
      stampVSource(
        this.mna,
        this._pinNode(component.id, component.pins[0]!.id),
        this._pinNode(component.id, component.pins[1]!.id),
        branch,
        0,
      );
    }
    this._stampAll(
      1e-12,
      new Float64Array(this.mna.size),
      this._staticStampComponents,
    );
    this.mna.captureBase();
    this._staticStampSignature = this._currentStaticStampSignature();
  }

  /**
   * Direct callers may mutate a loaded component's params object before the
   * next step (tests and analysis tools rely on this). Track only values used
   * by compiled full stamps so that path remains exact without re-stamping the
   * common unchanged case.
   */
  private _currentStaticStampSignature(): string {
    const values: string[] = [];
    for (let i = 0; i < this._staticStampComponents.length; i++) {
      const component = this._staticStampComponents[i]!;
      values.push(component.id, component.kind);
      // Wave A4: every static-stamp kind's per-kind signature values live on
      // its registered model (registration enforces staticStamp implies
      // staticSignature, so a static component can only lack values here if
      // it entered the bucket via FULL_STATIC_STAMP_KINDS without a model —
      // impossible once the PASSIVES cohort, which covers that whole set,
      // is registered). The hook pushes straight into the accumulator (out-
      // parameter contract) so this once-per-step scan allocates nothing
      // per component, exactly like the old per-kind switch; value order is
      // still that switch's order.
      const deviceModel = this._staticStampModels[i];
      if (deviceModel?.staticSignature) {
        deviceModel.staticSignature(this._deviceCtx, component, values);
      }
    }
    return values.join("\0");
  }

  private _refreshStaticStampBaseIfNeeded(): void {
    if (this._currentStaticStampSignature() !== this._staticStampSignature) {
      this._rebuildStaticStampBase();
    }
  }

  private _stampIndependentVoltageSource(
    component: SimComponent,
    branch: number,
    voltage: number,
  ): void {
    if (this._staticIdealSourceIds.has(component.id)) {
      this.mna.addB(branch, voltage);
      return;
    }
    stampVSource(
      this.mna,
      this._pinNode(component.id, component.pins[0]!.id),
      this._pinNode(component.id, component.pins[1]!.id),
      branch,
      voltage,
    );
  }

  /**
   * Source-stepping homotopy scale (Wave A3), applied at stamp time to every
   * INDEPENDENT source magnitude. Canonical list of scaled kinds:
   *   - voltage_source / clock / clock_gen / pulse_source / pulse_gen /
   *     signal_gen waveform voltages
   *   - current_source programmed current (Wave A7 — devices/sources.ts
   *     routes both its stamp and its published element current through
   *     this helper so I sources relax on the same ladder as V sources)
   *   - battery_pack open-circuit voltage (internal resistance stays
   *     unscaled — it is an impedance, not a drive)
   *   - bench_psu voltage setpoint (iLimit stays unscaled — it is a
   *     compliance bound enforced by the committed CC regime, not an
   *     independent drive; the regime follows the scaled setpoint naturally)
   *   - MCU/micro:bit USB rail sources (arduino_uno, arduino_nano,
   *     raspberry_pi_pico, microbit vcc branches)
   * Deliberately NOT scaled:
   *   - dependent/behavioral outputs (op-amp, comparator, linear_reg, lm317,
   *     dcdc_converter, TL431, logic and MCU pin Thevenin stages, 555 output)
   *     — they are referenced to their package rails or gated by input
   *     UVLO/power checks, so they collapse with their scaled supplies;
   *   - load-shaped stamps (board idle-draw resistors, IC quiescent current
   *     sinks, companion history sources) — scaling a load or a state memory
   *     would distort the system instead of relaxing its drives.
   */
  private _independentSourceMagnitude(value: number): number {
    // Exact identity (not a multiply by 1) when the homotopy is inert, so the
    // default stamp path stays bit-identical to the pre-A3 engine.
    return this._homotopySourceScale === 1 ? value : value * this._homotopySourceScale;
  }

  /**
   * Waveform sample instant for the solve in flight (Wave A3). Ordinary
   * stepping samples the interval endpoint, simTime + h — the identical
   * float expression as before, so the default path stays bit-exact. While
   * _dcPhysicalTimeHold is set, sampling is pinned to the OP instant
   * (simTime + DC_OP_COMPANION_H) no matter what companion/pseudo interval
   * the solve uses: stage d's backward-Euler pseudo-steps grow h to 1 ms of
   * NON-physical time, and sampling there would stamp — and let
   * _updateDigitalState latch — a source phase up to 1 ms past the instant
   * the operating point is being computed for (e.g. a 500 Hz clock read in
   * its opposite half-cycle). Every clock/pulse/signal-gen evaluation,
   * stamp-side and post-solve, must route through this one helper so the
   * stamped source and its readback never disagree.
   */
  private _waveformSampleTime(h: number): number {
    if (this._waveformTimeOverride !== null) return this._waveformTimeOverride;
    return this.simTime + (this._dcPhysicalTimeHold ? DC_OP_COMPANION_H : h);
  }

  private _pinNode(compId: string, pinId: string): number {
    return this._pinNodeByComp.get(compId)?.get(pinId) ?? -1;
  }

  private _isOpenPin(compId: string, pinId: string): boolean {
    const byPin = this._pinNodeByComp.get(compId);
    if (!byPin || !byPin.has(pinId)) return true;
    return this._openPinsByComp.get(compId)?.has(pinId) ?? false;
  }

  /**
   * S18b — if `comp`'s ECHO pin shares a net with a micro:bit edge pin, return
   * the bridge target (board component id + SIM-form pin id). Used the instant
   * an echo is scheduled (TRIG falls) to queue the micro:bit worker event —
   * see Hcsr04EngineState.pendingEchoEvent.
   */
  private _hcsr04MicrobitBridge(comp: SimComponent): { boardComponentId: string; pinId: string } | null {
    if (!this.circuit) return null;
    const net = this.nets.find((n) => n.pins.some(([c, p]) => c === comp.id && p === "echo"));
    if (!net) return null;
    for (const [c, p] of net.pins) {
      if (c === comp.id) continue;
      const other = this._componentById.get(c);
      if (other?.kind === "microbit" && MICROBIT_EDGE_PIN_TO_SIM[p]) {
        return { boardComponentId: c, pinId: MICROBIT_EDGE_PIN_TO_SIM[p] };
      }
    }
    return null;
  }

  private _arduinoPowered(comp: SimComponent, xGuess?: Float64Array): boolean {
    const vccNode = this._pinNode(comp.id, "5v");
    const gndNode = this._pinNode(comp.id, "gnd");
    const vcc = xGuess ? this._vAt(xGuess, vccNode) : this._netVoltageForPin(comp.id, "5v");
    const gnd = xGuess ? this._vAt(xGuess, gndNode) : this._netVoltageForPin(comp.id, "gnd");
    return vcc - gnd > AVR_VBOT_MINUS;
  }

  /** EDGEIC6b: whether an AVR board's solved supply releases the reset the BOD holds (strictly above VBOT+). */
  private _avrReleased(comp: SimComponent): boolean {
    return this._netVoltageForPin(comp.id, "5v") - this._netVoltageForPin(comp.id, "gnd") > AVR_VBOT_PLUS;
  }

  /** Whether an MCU board is powered enough to run. The Pico is USB(VBUS)-powered
   *  (its 3V3 pin is an output, not a supply input), so use the USB switch. */
  private _mcuPowered(comp: SimComponent, xGuess?: Float64Array): boolean {
    if (isUsb3v3BoardKind(comp.kind)) {
      return Number(comp.params.usb_power ?? 1) !== 0;
    }
    return this._arduinoPowered(comp, xGuess);
  }

  private _icPowerInfo(comp: SimComponent, x: Float64Array): IcPowerInfo {
    const specs = specsForComponent(comp);
    const { vccPin, gndPin } = supplyPinsForComponent(comp);
    const fallbackV = Number(comp.params.vcc ?? specs?.vcc_range?.nominal ?? 5);

    if (!vccPin || !gndPin) {
      return {
        powered: true,
        vccPin,
        gndPin,
        vcc: fallbackV,
        gnd: 0,
        vSupply: fallbackV,
        specs,
        thresholds: thresholdsFor(specs, fallbackV),
        outputResistance: GATE_R_OUT,
        propagationDelay: propagationDelayForComponent(comp),
      };
    }

    const vccNode = this._pinNode(comp.id, vccPin);
    const gndNode = this._pinNode(comp.id, gndPin);
    const vcc = this._vAt(x, vccNode);
    const gnd = this._vAt(x, gndNode);
    const vSupply = vcc - gnd;
    const minV = specs?.vcc_range?.min ?? 2.0;
    const maxV = specs?.vcc_range?.max ?? 18.0;
    const suppliesConnected = !this._isOpenPin(comp.id, vccPin) && !this._isOpenPin(comp.id, gndPin)
      && !this._noSupplyReturnIds.has(comp.id);
    const powered = this._heldPower?.get(comp.id) ?? (
      suppliesConnected &&
      vSupply >= minV * 0.9 &&
      vSupply <= maxV * 1.1);
    if (this._powerReadings !== null && SUPPLY_GATED_KINDS.has(comp.kind)) {
      const reading = this._powerReadings.get(comp.id);
      if (!reading) this._powerReadings.set(comp.id, { first: powered, powered, flips: 0 });
      else if (reading.powered !== powered) {
        reading.powered = powered;
        reading.flips += 1;
      }
    }
    const ioMax = specs?.io_max;
    const outputResistance =
      ioMax && ioMax > 0 && vSupply > 0
        ? Math.max(GATE_R_OUT, Math.min(1000, vSupply / (ioMax * 4)))
        : GATE_R_OUT;

    return {
      powered,
      vccPin,
      gndPin,
      vcc,
      gnd,
      vSupply: Math.max(0, vSupply),
      specs,
      thresholds: thresholdsFor(specs, Math.max(0, vSupply)),
      outputResistance,
      propagationDelay: propagationDelayForComponent(comp),
    };
  }

  /**
   * A committed solve found this digital chip unpowered. If its supply is
   * below its FORGET_LEVELS_V, or has no way back to the chip, _forgetLostPower
   * follows.
   */
  private _losePower(comp: SimComponent, power: IcPowerInfo): void {
    const forgetLevel = FORGET_LEVELS_V.find(([prefix]) => comp.kind.startsWith(prefix))?.[1] ?? 0;
    if (power.vSupply < forgetLevel || this._noSupplyReturnIds.has(comp.id)) this._lostPower.push(comp);
  }

  /**
   * Clear the chips the last solve found without power, unless a Pico's
   * regulator takes over from another supply after it: that one solve can
   * read 0 V on a rail that never really drops.
   */
  private _forgetLostPower(): void {
    if (this._picoRegimeFlipped) return;
    for (const comp of this._lostPower) this._forgetState(comp);
  }

  /** The latches, counters, registers and memory of a chip that lost its power go back to their power-up values. */
  private _forgetState(comp: SimComponent): void {
    if (comp.kind === "ne555") {
      if (this.state.ne555s.get(comp.id)?.outHigh === false) this.state.ne555s.set(comp.id, { outHigh: true });
      return;
    }
    if (comp.kind === "hd44780") {
      const lcd = this.state.lcds.get(comp.id);
      if (lcd) this.state.lcds.set(comp.id, { ...defaultHd44780State(), lastE: lcd.lastE });
      return;
    }
    const held = this.state.icState.get(comp.id);
    const cleared = held ? icStateAfterPowerLoss(comp.kind, held) : null;
    if (cleared === null) return;
    this.state.icState.set(comp.id, cleared);
    this._digitalDueCacheDirty = true;
  }

  private _floatingLogicHigh(comp: SimComponent, pinId: string, power: IcPowerInfo): boolean {
    return this._floatingNoise(comp.id, pinId, this._floatingBucket()) < this._floatingPHigh(power);
  }

  private _floatingBucket(): number {
    return Math.floor((this.simTime + 1e-12) / 0.01);
  }

  private _floatingPHigh(power: IcPowerInfo): number {
    const family = power.specs?.logic_family ?? "";
    return family.includes("TTL") ? 0.7 : 0.5;
  }

  /**
   * How an open (undriven) pin reads: HIGH on a bipolar-TTL part or a pin with
   * an on-chip pull-up (openInputReadsHigh), otherwise the floating model on
   * the pin's open key. Every open-pin read and the floating pull's target go
   * through here, so a pin's voltage and its logic read agree.
   */
  private _openLogicHigh(comp: SimComponent, pinId: string, power: IcPowerInfo): boolean {
    if (openInputReadsHigh(comp.kind, pinId, power.specs?.logic_family)) return true;
    if (this._openPulledHighByComp.get(comp.id)?.has(pinId)) return true;
    // Inputs sharing one floating net read one verdict, from one key.
    const shared = this._openFloatKeyByComp.get(comp.id)?.get(pinId);
    if (shared) return this._floatingNoise(shared[0], shared[1], this._floatingBucket()) < this._floatingPHigh(power);
    return this._floatingLogicHigh(comp, pinId, power);
  }

  /**
   * hash32(`${compId}:${pinId}:${bucket}`) normalised, memoised per pin: it
   * only changes with the 10 ms bucket, and rebuilding the string and hash on
   * every read of every open input was a top cost on logic boards.
   */
  private _floatingNoise(compId: string, pinId: string, bucket: number): number {
    let byPin = this._floatingNoiseCache.get(compId);
    if (!byPin) {
      byPin = new Map();
      this._floatingNoiseCache.set(compId, byPin);
    }
    const hit = byPin.get(pinId);
    if (hit && hit.bucket === bucket) return hit.n;
    const n = hash32(`${compId}:${pinId}:${bucket}`) / 0xffffffff;
    if (hit) {
      hit.bucket = bucket;
      hit.n = n;
    } else {
      byPin.set(pinId, { bucket, n });
    }
    return n;
  }

  private _logicHigh(comp: SimComponent, pinId: string, x: Float64Array, power: IcPowerInfo): boolean {
    const held = this._freeRunningGates?.inputs.get(outputKey(comp.id, pinId));
    if (held !== undefined) return held;
    if (this._isOpenPin(comp.id, pinId)) return this._openLogicHigh(comp, pinId, power);
    const v = this._vAt(x, this._pinNode(comp.id, pinId)) - power.gnd;
    const memory = this._undefinedInputMemory;
    if (v >= power.thresholds.vih || v <= power.thresholds.vil) {
      const high = v >= power.thresholds.vih;
      memory?.set(outputKey(comp.id, pinId), high);
      return high;
    }
    return memory?.get(outputKey(comp.id, pinId)) ?? this._floatingLogicHigh(comp, `${pinId}:undefined`, power);
  }

  /**
   * The same read as _logicHigh, which now reads every open pin by its family
   * and IC_OPEN_HIGH_PINS. Kept as its own entry point for the device models
   * that name it.
   */
  private _logicHighH(comp: SimComponent, pinId: string, x: Float64Array, power: IcPowerInfo): boolean {
    return this._logicHigh(comp, pinId, x, power);
  }

  /**
   * Schmitt-trigger hysteresis for parts whose catalog spec carries v_t_plus /
   * v_t_minus (e.g. 74HC14).  The thresholds are defined at vcc_range.nominal
   * and scale linearly with the actual supply; state (last stable level) is
   * persisted in icState under "schmitt_<pinId>".
   *
   * commit = false (default): read prevHigh for the dead band, compute nextHigh,
   *   but do NOT write back to icState. This is the correct behaviour during
   *   Newton-iteration stamping: intermediate non-physical xGuess values crossing
   *   a threshold must not latch wrong state (worst on the canonical 74HC14 RC
   *   relaxation oscillator).
   * commit = true: persist nextHigh only when it differs from prevHigh. The
   *   post-solve _updateDigitalState path (converged x) is the only caller that
   *   passes commit = true.
   *
   * Only called for pins that belong to a part with Schmitt thresholds —
   * all other parts use the unmodified _logicHigh path.
   */
  private _schmittLogicHigh(
    comp: SimComponent,
    pinId: string,
    x: Float64Array,
    power: IcPowerInfo,
    commit: boolean,
  ): boolean {
    const held = this._freeRunningGates?.inputs.get(outputKey(comp.id, pinId));
    if (held !== undefined) return held;
    if (this._isOpenPin(comp.id, pinId)) return this._openLogicHigh(comp, pinId, power);

    const v = this._vAt(x, this._pinNode(comp.id, pinId)) - power.gnd;
    const vi = power.specs?.v_input;
    const nominal = power.specs?.vcc_range?.nominal ?? 5;

    // Scaling factor: thresholds in catalog are at nominal; scale to actual supply.
    const scale = nominal > 0 ? power.vSupply / nominal : 1;
    const vtPlus  = (vi?.v_t_plus  ?? 2.7) * scale;
    const vtMinus = (vi?.v_t_minus ?? 1.6) * scale;

    const stKey = `schmitt_${pinId}`;
    const st = this.state.icState.get(comp.id) ?? {};
    // Default initial state: low (0).
    const prevHigh = (st[stKey] ?? 0) >= 0.5;

    let nextHigh: boolean;
    if (v >= vtPlus) {
      nextHigh = true;
    } else if (v <= vtMinus) {
      nextHigh = false;
    } else {
      // Dead band: hold previous state (that is the hysteresis).
      nextHigh = prevHigh;
    }

    // Only persist to icState when commit is true (post-solve, converged x).
    // During Newton iterations commit is false — reading prevHigh for the dead
    // band is still correct but we must not latch intermediate xGuess crossings.
    if (commit && nextHigh !== prevHigh) {
      st[stKey] = nextHigh ? 1 : 0;
      this.state.icState.set(comp.id, st);
    }

    return nextHigh;
  }

  private _logicPinMap(
    comp: SimComponent,
    x: Float64Array,
    power: IcPowerInfo,
    commit = false,
  ): Record<string, number> {
    const useSchmitt = power.specs?.v_input?.v_t_plus != null;
    const pinV: Record<string, number> = {};
    for (const p of comp.pins) {
      let high: boolean;
      if (this._isOpenPin(comp.id, p.id)) {
        // An open pin reads by its family (and on-chip pull-ups), before the
        // Schmitt branch, as classic always has for pull-up pins.
        high = this._openLogicHigh(comp, p.id, power);
      } else if (useSchmitt) {
        high = this._schmittLogicHigh(comp, p.id, x, power, commit);
      } else {
        high = this._logicHigh(comp, p.id, x, power);
      }
      pinV[p.id] = high ? 1 : 0;
    }
    return pinV;
  }

  private _shouldTreatOpenPinAsDigitalInput(comp: SimComponent, pinId: string): boolean {
    const fn = partFor(comp)?.pin_layout.find((p) => p.id === pinId)?.function;
    if (fn && FLOATING_INPUT_FUNCTIONS.has(fn)) return true;
    return icPinMap(comp.kind).some((pin) =>
      pin.id === pinId && (pin.role === "input" || pin.role === "clock" || pin.role === "control")
    );
  }

  private _floatingInputResistance(power: IcPowerInfo): number {
    const family = power.specs?.logic_family ?? "";
    // TTL inputs present a low impedance due to input transistor base current;
    // CMOS (HC-CMOS and CMOS-4000) inputs are gate-oxide high-Z.
    return family.includes("TTL") ? 1_000_000 : 10_000_000;
  }

  private _stampFloatingDigitalInputs(
    comp: SimComponent,
    _x: Float64Array,
    power: IcPowerInfo,
  ): void {
    const r = this._floatingInputResistance(power);
    const g = 1 / r;
    const openHighPins = IC_OPEN_HIGH_PINS[comp.kind];
    for (const pin of comp.pins) {
      if (!this._isOpenPin(comp.id, pin.id)) continue;
      if (!this._shouldTreatOpenPinAsDigitalInput(comp, pin.id)) continue;
      // Pins with on-chip pull-ups (e.g. 74LS47 /LT, /RBI, /RBO) resolve HIGH
      // deterministically. Skip the seeded weak-pull stamp — nothing else reads
      // these open nets and seeding them LOW can assert an active-low control.
      if (openHighPins?.has(pin.id)) continue;
      // So do CMOS inputs a TTL input on the same undriven net pulls up: the
      // TTL input's own pull sets the node (the core's OPEN_HIGH, the same).
      if (this._openPulledHighByComp.get(comp.id)?.has(pin.id)) continue;
      const node = this._pinNode(comp.id, pin.id);
      if (node < 0) continue;
      // A TTL input pulls its open pin up; a CMOS one drifts (floating model).
      const high = this._openLogicHigh(comp, pin.id, power);
      const target = power.gnd + (high ? power.vSupply : 0);
      this.mna.add(node, node, g);
      this.mna.addB(node, target * g);
    }
  }

  private _combinationalOutputs(
    comp: SimComponent,
    xGuess: Float64Array,
    power: IcPowerInfo,
    commit = false,
  ): Record<string, boolean> {
    const held = this._heldOutputs?.get(comp.id);
    if (held !== undefined) return held;
    const pinValues = this._logicPinMap(comp, xGuess, power, commit);
    let signature = "";
    for (const pin of comp.pins) signature += pinValues[pin.id] >= 0.5 ? "1" : "0";
    const cached = this._combinationalEvalCache.get(comp.id);
    if (cached?.signature === signature) {
      this.digitalEvaluationReuseCount += 1;
      return cached.outputs;
    }
    // Only the 74LS245's outputs are 3-state. The 74LS157's strobe forces its
    // totem-pole outputs LOW (evalCombinationalIC), it never floats them;
    // the 3-state version of that selector is the 74LS257.
    const outputs =
      comp.kind === "74ls245" && pinValues["/oe"] >= 0.5
        ? {}
        : evalCombinationalIC(comp.kind, pinValues, 0.5);
    this.digitalEvaluationCount += 1;
    this._combinationalEvalCache.set(comp.id, { signature, outputs });
    return outputs;
  }

  private _stampDigitalOutput(
    comp: SimComponent,
    pinId: string,
    high: boolean,
    power: IcPowerInfo,
  ): void {
    const node = this._pinNode(comp.id, pinId);
    if (node < 0) return;
    const outputResistance = power.outputResistance;
    if (this._freeRunningGates?.outputs.has(outputKey(comp.id, pinId))) {
      this._stampFreeRunningOutput(comp, node, power);
      return;
    }
    const railPin = high ? power.vccPin : power.gndPin;
    if (railPin && !this._isOpenPin(comp.id, railPin)) {
      // A physical output transistor connects the pin to its package rail.
      // Stamping a resistor to that rail, rather than a hidden absolute Norton
      // source, makes load current appear on VCC/GND and follows rail sag.
      stampResistor(this.mna, node, this._pinNode(comp.id, railPin), outputResistance);
      return;
    }

    // Supply-less behavioural parts retain a local-reference fallback. ICs
    // with explicit rails never reach this path while powered.
    const target = power.gnd + (high ? power.vSupply : 0);
    const g = 1 / outputResistance;
    this.mna.add(node, node, g);
    this.mna.addB(node, target * g);
  }

  /**
   * An output of a free-running gate loop: its average level behind its usual
   * output resistance. It is on its HIGH stage for part of the time and its
   * LOW stage for the rest, so the two rails share its load current in that
   * proportion, and an unloaded output draws none.
   */
  private _stampFreeRunningOutput(comp: SimComponent, node: number, power: IcPowerInfo): void {
    if (!power.vccPin || !power.gndPin || power.vSupply <= 0) return;
    const vcc = this._pinNode(comp.id, power.vccPin);
    const gnd = this._pinNode(comp.id, power.gndPin);
    const fraction = freeRunningLevel(power.specs?.logic_family, power.vSupply) / power.vSupply;
    const g = 1 / power.outputResistance;
    for (const [row, share] of [[node, 1], [vcc, -fraction], [gnd, fraction - 1]] as const) {
      if (row < 0) continue;
      this.mna.add(row, node, share * g);
      if (vcc >= 0) this.mna.add(row, vcc, -share * g * fraction);
      if (gnd >= 0) this.mna.add(row, gnd, -share * g * (1 - fraction));
    }
  }

  /**
   * Thevenin output referenced to real low/high rails. A fractional target is
   * represented by complementary conductances whose sum is 1/R, conserving
   * current at both rails while producing Vlow + fraction*(Vhigh-Vlow).
   */
  private _stampRailReferencedOutput(
    node: number,
    lowRail: number,
    highRail: number,
    fraction: number,
    outputResistance: number,
  ): void {
    if (node < 0) return;
    const f = Math.max(0, Math.min(1, fraction));
    if (f > 1e-12) stampResistor(this.mna, node, highRail, outputResistance / f);
    if (f < 1 - 1e-12) stampResistor(this.mna, node, lowRail, outputResistance / (1 - f));
  }

  /**
   * Board-level regulator/MCU/indicator load.  A nominal-current resistor keeps
   * the stamp linear and naturally reduces draw during brown-out. Users can
   * override `idleCurrent` for a particular firmware/peripheral configuration.
   */
  /** Trip / recover the Uno's USB polyfuse (F1) on the USB branch current,
   *  whichever way it flows: a supply back-feeding the 5V pin into the host
   *  trips it the same as an overload drawn from USB. With USB unplugged
   *  (usb_power off) nothing drives current through F1, so a tripped fuse
   *  cools and resets on the shared PTC model's recovery time, as unplugging
   *  a real board does. */
  private _updateUnoUsbPolyfuse(comp: SimComponent, x: Float64Array, h: number): void {
    const k = this.vsrcIdx.get(`${comp.id}:usb`);
    let st = this.state.ptcs.get(comp.id);
    if (k === undefined) {
      if (st) advancePtcTrip(st, 0, UNO_USB_PTC_I_HOLD, UNO_USB_PTC_R, h);
      return;
    }
    if (!st) {
      st = { tripped: false, tripStress: 0, recoveryTime: 0 };
      this.state.ptcs.set(comp.id, st);
    }
    advancePtcTrip(st, Math.abs(x[k] ?? 0), UNO_USB_PTC_I_HOLD, UNO_USB_PTC_R, h);
  }

  /** Latch supply_overvoltage when an accepted step puts the MCU's supply
   *  pin past its absolute maximum. It stays latched once the supply comes
   *  back down, as a damage risk does, until resetFailures(). */
  private _checkMcuSupplyOvervoltage(comp: SimComponent, x: Float64Array, h: number): void {
    const rating = MCU_SUPPLY_ABS_MAX[comp.kind as keyof typeof MCU_SUPPLY_ABS_MAX];
    if (!rating) return;
    const key = failureKey("supply_overvoltage", comp.id, rating.pin);
    if (this.state.failures.has(key)) return;
    const v = this._vAt(x, this._pinNode(comp.id, rating.pin)) - this._vAt(x, this._pinNode(comp.id, "gnd"));
    if (!(v > rating.maxV)) return;
    this.state.failures.set(key, {
      componentId: comp.id,
      kind: "supply_overvoltage",
      pinId: rating.pin,
      since: this.simTime + h,
      value: v,
      limit: rating.maxV,
      message: mcuSupplyOvervoltageMessage(comp.id, rating, v),
    });
  }

  private _picoRegulatorBackfed(comp: SimComponent): boolean {
    return this.state.icState.get(`${comp.id}:usb`)?.backfed === 1;
  }

  /** Switch the Pico's 3V3 regulator between regulating and back-fed on the
   *  accepted solution, like bench_psu's committed CV/CC regime: it turns
   *  off once it would sink current, and back on once the pin falls below
   *  its setpoint (the external supply is gone or lower). */
  private _commitPicoRegulatorRegime(comp: SimComponent, x: Float64Array): void {
    const k = this.vsrcIdx.get(`${comp.id}:usb`);
    if (k === undefined) return;
    const key = `${comp.id}:usb`;
    let backfed: boolean;
    if (this._picoRegulatorBackfed(comp)) {
      const vOut = this._vAt(x, this._pinNode(comp.id, "3v3")) - this._vAt(x, this._pinNode(comp.id, "gnd"));
      backfed = vOut >= this._independentSourceMagnitude(Number(comp.params.vcc ?? 3.3));
    } else {
      // Branch current is positive INTO the source, i.e. the regulator sinking.
      backfed = (x[k] ?? 0) > PICO_REG_BACKFEED_A;
    }
    if (backfed !== this._picoRegulatorBackfed(comp)) this._picoRegimeFlipped = true;
    if (backfed) this.state.icState.set(key, { backfed: 1 });
    else this.state.icState.delete(key);
  }

  private _stampBoardIdleLoad(
    comp: SimComponent,
    vccPin: string,
    gndPin: string,
    nominalV: number,
    defaultCurrentA: number,
  ): void {
    const currentA = Math.max(0, Number(comp.params.idleCurrent ?? defaultCurrentA));
    if (currentA <= 0) return;
    const resistance = Math.max(0.01, nominalV / currentA);
    stampResistor(
      this.mna,
      this._pinNode(comp.id, vccPin),
      this._pinNode(comp.id, gndPin),
      resistance,
    );
  }

  private _delayedOutputLevel(comp: SimComponent, pinId: string, immediate: boolean): boolean {
    const st = this.state.icState.get(comp.id);
    const stored = st?.[digitalDelayKeys(pinId)[0]];
    return stored === undefined ? immediate : stored >= 0.5;
  }

  private _updateDelayedOutputs(
    comp: SimComponent,
    immediate: Record<string, boolean>,
    h: number,
    power: IcPowerInfo,
  ): Record<string, boolean> {
    const st = this.state.icState.get(comp.id) ?? {};
    const now = this.simTime + h;
    const visible: Record<string, boolean> = {};
    let dueChanged = false;

    for (const [pinId, immediateLevel] of Object.entries(immediate)) {
      const [valueKey, pendingKey, dueKey] = digitalDelayKeys(pinId);
      if (this._freeRunningGates?.outputs.has(outputKey(comp.id, pinId))) {
        visible[pinId] = (st[valueKey] ?? 0) >= 0.5;
        continue;
      }
      const dueBefore = st[dueKey];

      if (st[valueKey] === undefined) {
        st[valueKey] = immediateLevel ? 1 : 0;
      }

      if (st[dueKey] !== undefined && now >= st[dueKey]) {
        this._noteGateFlip(outputKey(comp.id, pinId));
        st[valueKey] = st[pendingKey] ?? st[valueKey] ?? 0;
        delete st[pendingKey];
        delete st[dueKey];
      }

      const committed = (st[valueKey] ?? 0) >= 0.5;
      if (committed !== immediateLevel) {
        if (power.propagationDelay <= 0) {
          st[valueKey] = immediateLevel ? 1 : 0;
          delete st[pendingKey];
          delete st[dueKey];
        } else if (st[pendingKey] === undefined || (st[pendingKey] >= 0.5) !== immediateLevel) {
          st[pendingKey] = immediateLevel ? 1 : 0;
          st[dueKey] = now + power.propagationDelay;
        }
      } else {
        delete st[pendingKey];
        delete st[dueKey];
      }

      if (st[pendingKey] !== undefined) this._gatesBusy = true;
      visible[pinId] = (st[valueKey] ?? 0) >= 0.5;
      if (!Object.is(dueBefore, st[dueKey])) dueChanged = true;
    }

    // A `delay:` slot is the canonical record of a DRIVEN output stage (the
    // small-signal AC default and the pin readouts key off it), so a pin
    // that left `immediate` — a 74LS245 whose /OE released the bus — must
    // drop its value/pending/due slots rather than advertise a stage that the
    // transient stamp no longer writes. Re-enabling later re-seeds from the
    // immediate level, exactly like the first driven step. The 74LS157 never
    // leaves `immediate` now (Q-O64): its strobe forces Y LOW instead.
    for (const key of Object.keys(st)) {
      let pinId: string | null = null;
      if (key.startsWith(DIGITAL_DELAY_PREFIX)) {
        pinId = key.slice(DIGITAL_DELAY_PREFIX.length);
      } else if (key.startsWith(DIGITAL_PENDING_PREFIX)) {
        pinId = key.slice(DIGITAL_PENDING_PREFIX.length);
      } else if (key.startsWith(DIGITAL_DUE_PREFIX)) {
        pinId = key.slice(DIGITAL_DUE_PREFIX.length);
      }
      if (pinId === null || pinId in immediate) continue;
      if (key.startsWith(DIGITAL_DUE_PREFIX)) dueChanged = true;
      delete st[key];
    }

    this.state.icState.set(comp.id, st);
    if (dueChanged) this._digitalDueCacheDirty = true;
    return visible;
  }

  private _netVoltageForPin(compId: string, pinId: string): number {
    const netId = this._netIdForPin(compId, pinId);
    return netId ? (this.netV[netId] ?? 0) : 0;
  }

  /** Voltage at a matrix row (or 0 for ground / unmapped). */
  private _vAt(x: Float64Array, row: number): number {
    if (row < 0 || row >= this.nodeCount) return 0;
    return x[row] ?? 0;
  }

  private _hasFailure(compId: string, kind: SimFailureKind, pinId = ""): boolean {
    if (this.state.failures.size === 0) return false;
    return this.state.failures.has(failureKey(kind, compId, pinId));
  }

  private _componentFailed(compId: string, kind?: SimFailureKind): boolean {
    for (const failure of this.state.failures.values()) {
      if (failure.componentId === compId && (kind === undefined || failure.kind === kind)) return true;
    }
    return false;
  }

  private _recordAccumulatedStress(
    key: string,
    stressRate: number,
    recoveryRate: number,
    h: number,
    threshold: number,
    makeFailure: () => SimFailure,
  ): void {
    if (this.state.failures.has(key)) return;
    const previous = this.state.failureStress.get(key) ?? 0;
    const stress = Math.max(
      0,
      previous + (stressRate > 0 ? stressRate : -Math.max(0, recoveryRate)) * h,
    );
    if (stress >= threshold) {
      this.state.failures.set(key, makeFailure());
      this.state.failureStress.delete(key);
    } else if (stress > 0) {
      this.state.failureStress.set(key, stress);
    } else {
      this.state.failureStress.delete(key);
    }
  }

  // ─── Engine warnings (advisory; never alter the solve) ──────────────────

  private _latchWarning(key: string, warning: SimWarning): void {
    if (this.state.warnings.has(key)) return;
    this.state.warnings.set(key, warning);
    this._unannouncedWarnings.push(key);
  }

  /**
   * rail_ic_power_chatter: each part of `chatter` (id -> its power-on level)
   * alternated at the hosts' floor with no state that holds. The warning
   * names the part; its detail line gives the level and, when a
   * current-limited bench supply sits on the part's vcc net, that supply's
   * limit: a part starved on such a rail has the supply at its limit, since
   * below the limit the supply would hold the rail at its setpoint.
   */
  private _latchPowerChatter(chatter: ReadonlyMap<string, number>): void {
    for (const [id, level] of chatter) {
      const comp = this._componentById.get(id);
      if (!comp) continue;
      const { vccPin } = supplyPinsForComponent(comp);
      const netId = vccPin ? this._netIdForPin(id, vccPin) : null;
      const pins = netId ? this.nets.find((net) => net.id === netId)?.pins ?? [] : [];
      let limit = Number.NaN;
      for (const [cid] of pins) {
        const other = cid === id ? undefined : this._componentById.get(cid);
        const iLimit = other?.kind === "bench_psu" ? Number(other.params.iLimit ?? 0) : 0;
        if (iLimit > 0 && Number.isFinite(iLimit)) {
          limit = iLimit;
          break;
        }
      }
      this._latchWarning(warningKey("rail_ic_power_chatter", id), {
        componentId: id,
        code: "rail_ic_power_chatter",
        since: this.simTime,
        value: level,
        message: railIcPowerChatterMessage(id),
        detail: railIcPowerChatterDetail(level, limit),
      });
    }
  }

  private _pruneUnannouncedWarnings(): void {
    this._unannouncedWarnings = this._unannouncedWarnings.filter((key) => this.state.warnings.has(key));
  }

  /**
   * _recordAccumulatedStress's twin for warnings: the same dwell integrator
   * (shared accumulator map, see warningKey), latching a SimWarning instead
   * of a SimFailure. A latched warning is inert to the solve.
   */
  private _recordAccumulatedWarning(
    key: string,
    stressRate: number,
    recoveryRate: number,
    h: number,
    threshold: number,
    makeWarning: () => SimWarning,
  ): void {
    if (this.state.warnings.has(key)) return;
    const previous = this.state.failureStress.get(key) ?? 0;
    const stress = Math.max(
      0,
      previous + (stressRate > 0 ? stressRate : -Math.max(0, recoveryRate)) * h,
    );
    if (stress >= threshold) {
      this._latchWarning(key, makeWarning());
      this.state.failureStress.delete(key);
    } else if (stress > 0) {
      this.state.failureStress.set(key, stress);
    } else {
      this.state.failureStress.delete(key);
    }
  }

  /**
   * Re-derive every topology warning from the current graph (see the
   * FLYBACK_* constants). Latches new conditions, drops ones that no longer
   * hold, and leaves an already-latched, still-true condition untouched so it
   * is not announced twice across reloads.
   */
  private _evaluateStaticWarnings(): void {
    const circuit = this.circuit;
    if (!circuit) return;
    const pinsByNet = new Map(this.nets.map((net) => [net.id, net.pins]));
    const topology: FlybackTopology = {
      netIdForPin: (componentId, pinId) => this._netIdForPin(componentId, pinId),
      pinsOnNet: (netId) => pinsByNet.get(netId) ?? [],
      kindOf: (componentId) => this._componentById.get(componentId)?.kind ?? "",
    };
    for (const comp of circuit.components) {
      const key = warningKey("missing_flyback", comp.id);
      const warning = missingFlybackWarning(comp, this.simTime, topology);
      if (warning) {
        this._latchWarning(key, warning);
      } else {
        this.state.warnings.delete(key);
      }
    }
    // Reload can drop a component (or its condition) before its warning was
    // drained; the announce queue follows the map.
    this._pruneUnannouncedWarnings();
  }

  /**
   * One solve of the interval h, committed if it converges. With
   * `lastResorts`, a solve that fails is offered to
   * _solveHoldingUnholdableOff, then to _solveHoldingFloatingSupplies and
   * then to _startGateLoops.
   */
  private _solve(h: number, lastResorts = false): void {
    this._refreshStaticStampBaseIfNeeded();
    this.electricalSolveCount += 1;
    this._lostPower.length = 0;
    this._picoRegimeFlipped = false;
    const started = nowMs();
    if (this.mna.size === 0) {
      this.netV = { gnd: 0 };
      this.elementI = {};
      this.lastIters = 0;
      this.lastConverged = true;
      this.lastSolveUs = 0;
      this.lastMatrixSize = 0;
      this.lastMatrixSingular = false;
      this.lastMatrixIllConditioned = false;
      this.lastRelativeResidual = 0;
      return;
    }
    this.lastMatrixSize = this.mna.size;

    // Initial guess: last-step node voltages (zero vector on first solve).
    const xInit = new Float64Array(this.mna.size);
    for (const [netId, row] of this.nodeIdx) {
      if (row >= 0 && row < this.nodeCount) {
        xInit[row] = this.netV[netId] ?? 0;
      }
    }
    // Wave A6: internal solver rows warm-start from the previous solution
    // the same way net rows warm-start from netV — netV cannot carry them
    // (they are not nets), and a cold zero guess would re-walk the pnjlim
    // ladder every step for models with internal junction nodes (the
    // optocoupler base). _lastX is committed state (snapshot/restore carry
    // it), so rollback replays see the identical guess; the size guard
    // covers the load() boundary, where _lastX may still have the previous
    // topology's dimension. Empty map = existing circuits = no-op.
    if (this.internalNodeIdx.size > 0 && this._lastX && this._lastX.length === this.mna.size) {
      for (const row of this.internalNodeIdx.values()) {
        xInit[row] = this._lastX[row] ?? 0;
      }
    }

    // Only set here if the solve before this one threw.
    this._heldPower = null;
    const entryHeldReturns = this._heldReturns;
    this._powerReadings = lastResorts ? new Map() : null;
    let result: NewtonResult;
    let readings: Map<string, PowerReadings> | null;
    try {
      result = this._runNewton(h, xInit);
      while (this._heldReturns.size > 0) {
        const conducting = result.converged ? this._conductingReturn(result.x) : undefined;
        if (result.converged && conducting === undefined) break;
        // A path has begun to conduct at that return, which goes free while
        // the others stay held. If the holds do not solve at all they all go
        // free, and any that still float are found again below.
        const heldReturns = new Map(result.converged ? this._heldReturns : []);
        if (conducting !== undefined) heldReturns.delete(conducting);
        this._holdReturns(heldReturns);
        this._powerReadings?.clear();
        result = this._runNewton(h, xInit);
      }
    } finally {
      // A throw from inside Newton must not leave the next solve watched.
      readings = this._powerReadings;
      this._powerReadings = null;
    }
    if (readings !== null && this._stepStart !== null && this._stepStart.power === null) {
      this._stepStart.power = new Map([...readings].map(([id, reading]) => [id, reading.first]));
    }

    this.lastIters = result.iters;
    const solveInfo = this.mna.lastSolveInfo;
    this.lastMatrixSingular = solveInfo.singular;
    this.lastMatrixIllConditioned = solveInfo.illConditioned;
    this.lastRelativeResidual = solveInfo.relativeResidual;
    const linearSolveHealthy =
      !solveInfo.singular &&
      !solveInfo.nonFinite &&
      solveInfo.relativeResidual <= 1e-8;
    this.lastConverged = result.converged && linearSolveHealthy;

    let x = result.x;
    // A supply joined to the reference only by paths that do not conduct is
    // held where it was from load() on, whether or not the seed converges
    // without the hold: a converged seed leaves it wherever the node shunts
    // balance, which depends on every unloaded output on its rails (with
    // open TTL inputs read high, two boards that share a signal wire settled
    // the second board's GND at -1.25 V, its inverter's input inside the
    // undefined band, instead of failing over to the hold at 0 V). Holds
    // that carry real current are let go as on a failed solve.
    if (this.lastConverged && this._holdingFloatingAtSeed && this._heldReturns.size === 0 && this._looseReturnRows.length > 0) {
      const held = this._solveHoldingFloatingSupplies(h, xInit);
      if (held) {
        x = held;
        // The balance check below reads the factorization in this.mna.
        if (this._hasTransistors) {
          const again = this._runNewton(h, x);
          if (again.converged) x = again.x;
        }
      }
    }
    let heldOff = false;
    if (!this.lastConverged && readings !== null && [...readings.values()].some((reading) => reading.flips >= 2)) {
      const held = this._solveHoldingUnholdableOff(h, xInit, readings);
      if (held) {
        x = held;
        this.lastConverged = true;
        heldOff = true;
      }
    }
    if (!this.lastConverged && lastResorts && this._looseReturnRows.length > 0) {
      const held = this._solveHoldingFloatingSupplies(h, xInit);
      if (held) {
        x = held;
        this.lastConverged = true;
        // The balance check below reads the factorization in this.mna.
        if (this._hasTransistors) {
          const again = this._runNewton(h, x);
          if (again.converged) x = again.x;
        }
      }
    }
    if (!this.lastConverged && lastResorts) {
      const started = this._startGateLoops(h, xInit);
      if (started) {
        x = started;
        this.lastConverged = true;
        // The balance check below reads the factorization in this.mna.
        if (this._hasTransistors) {
          const again = this._runNewton(h, x);
          if (again.converged) x = again.x;
        }
      }
    }
    if (heldOff && (this._netVBeforeLoad !== null || this._conductingLoops(x).length > 0)) {
      // Solved again in this.mna, whose factorization the balance check reads.
      const again = this._runNewton(h, x);
      const info = this.mna.lastSolveInfo;
      if (again.converged && !info.singular && !info.nonFinite && info.relativeResidual <= 1e-8) {
        x = again.x;
        heldOff = false;
      }
    }
    // Operating-point solves have a stability screen of their own.
    if (this._hasTransistors && !this._dcPhysicalTimeHold && !heldOff) {
      if (this._netVBeforeLoad !== null) {
        x = this._keepTransistorSides(h, x, xInit, this._netVBeforeLoad);
      } else if (this.lastConverged) {
        if (!this._isUnstableBalance(h, x)) this._stuckOnBalance = false;
        else if (!this._stuckOnBalance) {
          const settled = this._settleSwitching(h, xInit);
          if (settled) x = settled;
          else this._stuckOnBalance = true;
        }
      } else if (this._stepAtHostFloor && this._powerChatter === null) {
        // The floating supplies' holds first: without them their rails would
        // jump with the transistors, or leave the march nowhere to stop.
        const settled = (this._looseReturnRows.length > 0 ? this._solveHoldingFloatingSupplies(h, xInit, true) : null)
          ?? this._settleSwitching(h, xInit);
        if (settled) {
          x = settled;
          this.lastConverged = true;
          this._stuckOnBalance = false;
        }
      }
    }
    // Includes the fallback's probes and held-off solve, accepted or not: the
    // host paid for them as part of this attempt.
    this.lastSolveUs = Math.max(0, (nowMs() - started) * 1000);

    // A Newton or linear failure is a rejected trial, not a physical interval.
    // Keep the last trusted electrical, dynamic, thermal, failure, and display
    // state intact for direct callers as well as the worker's retry path.
    if (!this.lastConverged) {
      this._holdReturns(entryHeldReturns);
      return;
    }

    try {
      this._holdLateStarters(x);
      // Extract net voltages from solution
      const netV: Record<string, number> = { gnd: 0 };
      for (const [netId, row] of this.nodeIdx) {
        netV[netId] = row >= 0 && row < this.nodeCount ? (x[row] ?? 0) : 0;
      }
      this.netV = netV;

      const previousMosfetGates = new Map(this.state.mosfetGates);
      this._lastX = x;
      this._updateState(h, x);
      // Homotopy rung solves hold digital state: their voltages are overlay
      // artifacts, and a committed phantom clock edge would survive ladder
      // success (only total failure restores the entry snapshot). See
      // _homotopyRungConverged for the full rationale.
      if (!this._dcDigitalHold) {
        this._updateDigitalState(h, x);
        if (this._gateRaceSuspected || this._freeRunningGatesDisturbed(x)) this._judgeGateLoops(h, x);
      }
      this._updateElementI(h, x, previousMosfetGates);
      // Operating-point solves advance no physical time, so the h-scaled
      // physical integrators hold: without this, stage d's pseudo-steps feed
      // up to ~0.5 s of pseudo-time into package heating and stress
      // accumulators — enough to latch a permanent component failure — while
      // simTime stands still. Held state also keeps the stamped topology
      // fixed across the ladder (a failure latching mid-ladder would change
      // the system under the continuation's feet).
      if (!this._dcPhysicalTimeHold) {
        this._updatePackageThermalState(h, x);
        this._updateFailureStates(h, x);
        for (const comp of this._mcuComponents) {
          if (comp.kind === "arduino_uno") this._updateUnoUsbPolyfuse(comp, x, h);
        }
        for (const comp of this._supplyRatedComponents) this._checkMcuSupplyOvervoltage(comp, x, h);
      }
      for (const comp of this._mcuComponents) {
        if (isUsb3v3BoardKind(comp.kind)) this._commitPicoRegulatorRegime(comp, x);
      }
      // A load decides once its last solve is in (_solveLoadSeed).
      if (this._stepStart !== null) this._forgetLostPower();
    } finally {
      // A part held unpowered stays held through its own step's commit, so
      // its digital state, currents and heat agree with the stamps solved.
      this._lastHeldPower = this._heldPower;
      this._heldPower = null;
    }
  }

  /**
   * A supply that creeps up to a chip's power-on level moves less in a step
   * than Newton's tolerance, so the solution can read the chip powered while
   * its last stamps, a hair below, left its outputs undriven. Its commit would
   * take those outputs, and whatever they feed, for LOW. Such a chip stays
   * unpowered through this commit and starts with the next step.
   */
  private _holdLateStarters(x: Float64Array): void {
    const stamped = this._stampedX;
    if (stamped === null || stamped.length !== x.length) return;
    for (const { comp, vcc, gnd } of this._gatedSupplies) {
      if (this._vAt(x, vcc) - this._vAt(x, gnd) <= this._vAt(stamped, vcc) - this._vAt(stamped, gnd)) continue;
      if (this._icPowerInfo(comp, stamped).powered || !this._icPowerInfo(comp, x).powered) continue;
      this._heldPower = new Map(this._heldPower ?? []).set(comp.id, false);
    }
  }

  /** One Newton solve of a step of length h from xInit, against the system in this.mna. */
  private _runNewton(h: number, xInit: Float64Array): NewtonResult {
    // Reset pnjlim per-junction history so Newton iter 1 sees an empty map
    // → falls back to `vRaw` (the previous time-step's converged value via
    // xInit) → pnjlim is a no-op on iter 1, then damps iter 2+ against the
    // limited iter-1 value. This is the standard SPICE behaviour.
    this._vPrevBJT.clear();
    this._currentLimitComplianceClamps.clear();
    this._currentLimitCurrentBranchTried.clear();
    this._currentLimitEntryClamps.clear();
    this._regulatorHeadroomBranchTried.clear();
    this._regulatorHeadroomSelections.clear();
    return solveNonlinear({
      size: this.mna.size,
      xInit,
      // Cold/low-temperature junctions can require more than the generic
      // 25 pnjlim iterations when starting from an all-zero operating point.
      // Give the physical solve enough runway instead of relying on a rejected
      // iterate to leak through as the next step's warm start. Operating-point
      // ladder solves raise the cap (see DC_OP_NEWTON_MAX_ITER); the null
      // default keeps every transient solve at the historical 50 exactly.
      maxIter: this._newtonMaxIterOverride ?? 50,
      stopWhenRepeating: this._stopNewtonWhenRepeating,
      clear: () => this.mna.resetToBase(),
      stamp: (xGuess) => {
        this._junctionLimitedThisIteration = false;
        this._stampedX = xGuess;
        this._stampAll(h, xGuess);
      },
      solve: () => this.mna.solve(),
      limitedThisIteration: () => this._junctionLimitedThisIteration,
    });
  }

  /**
   * The load seed's last resort, after the rescue ladder has failed too: the
   * seed solved again with _solveHoldingUnholdableOff armed, as a step's
   * solve would be. Waiting for the ladder keeps every seed it rescues
   * exactly as before. If this fails as well, the diagnostics, the sparse
   * pattern and the pivot history go back to how the failed ladder left them.
   */
  private _retrySeedHoldingUnholdableOff(): void {
    const diagnostics = {
      lastIters: this.lastIters,
      lastSolveUs: this.lastSolveUs,
      lastMatrixSingular: this.lastMatrixSingular,
      lastMatrixIllConditioned: this.lastMatrixIllConditioned,
      lastRelativeResidual: this.lastRelativeResidual,
    };
    const pattern = this.mna.patternCheckpoint?.();
    this._solve(DC_OP_COMPANION_H, true);
    if (this.lastConverged) return;
    Object.assign(this, diagnostics);
    if (pattern !== undefined) this.mna.restorePatternCheckpoint?.(pattern);
    this.mna.invalidateFactorization?.();
  }

  /**
   * Last resort for a solve that failed while a supply-gated part's power
   * reading alternated between Newton iterates: read powered, its own draw
   * pulled its supply below the power-on threshold; read unpowered, the
   * supply recovered. A chip fed only through a charged capacitor and
   * resistance (a 555 blinker switched off, or with its ground wire pulled,
   * while its timing capacitor holds more than that threshold) has no
   * consistent state at any step size, so hosts retried down to their floor
   * and the clock stopped.
   *
   * The parts that alternated are held powered for a solve at the load
   * seed's 1 ps interval, where every capacitor keeps its present charge,
   * with every other supply-gated part held at the reading it settled on:
   * the probe asks only whether the alternating parts can hold their supply.
   * (Left free, a second chip at its own threshold could alternate at 1 ps
   * though not at h, and fail the probe for a reason the step does not
   * have.) A part whose supply still reads unpowered there is asked again at
   * the same instant held unpowered. Only one whose supply then reads
   * powered starves itself; one that reads unpowered either way sits on a
   * supply still below its threshold at the step's start, rising through it
   * within the step, and that crossing is the host's to land with a shorter
   * step, as it always has. So is a part that read unpowered when the host's
   * step began, in a 555 split's sub-step that starts inside that step just
   * past the threshold its supply has risen through. Only a step already at
   * the hosts' floor (isAtHostFloor) has no shorter step left, so there
   * those parts are held unpowered too: they turn on at most that one floor
   * step late, where the host would otherwise stop. The step is solved again
   * with these parts held unpowered and the rest free; that solution is the
   * step's. Anything else (a probe that does not converge, parts that do hold
   * their supply, supplies that are still low above the floor, or a held-off
   * solve that fails too) rejects the step exactly as before: the trial
   * solves run on a scratch matrix, so this.mna keeps its pattern and pivot
   * history, and nothing is committed.
   */
  private _solveHoldingUnholdableOff(
    h: number,
    xInit: Float64Array,
    readings: ReadonlyMap<string, PowerReadings>,
  ): Float64Array | null {
    const alternating: SimComponent[] = [];
    for (const [id, reading] of readings) {
      const comp = reading.flips >= 2 ? this._componentById.get(id) : undefined;
      if (comp) alternating.push(comp);
    }
    const probePower = new Map<string, boolean>();
    for (const [id, reading] of readings) probePower.set(id, reading.flips >= 2 || reading.powered);

    const converged = (result: NewtonResult): boolean => {
      const info = this.mna.lastSolveInfo;
      return result.converged && !info.singular && !info.nonFinite && info.relativeResidual <= 1e-8;
    };
    const realMna = this.mna;
    let held: Float64Array | null = null;
    try {
      this.mna = createLinearSystem(realMna.size);
      this._rebuildStaticStampBase();
      this._heldPower = probePower;
      const onProbe = this._runNewton(DC_OP_COMPANION_H, xInit);
      this._heldPower = null;
      if (!converged(onProbe)) {
        this._holdOffCounts.probeFailed += 1;
        return null;
      }
      const starved = alternating.filter((comp) => !this._icPowerInfo(comp, onProbe.x).powered);
      if (starved.length === 0) {
        this._holdOffCounts.partsHold += 1;
        // At the floor there is no shorter step to try: powered at an
        // instant the part holds its supply, but over the shortest step its
        // own draw takes the supply back under its power-on level, and
        // unpowered the supply rises past it again. No state holds, and
        // holding the part either way would be a state the circuit cannot
        // be in, so the step fails as before and the engine says why.
        if (this._stepAtHostFloor) {
          this._powerChatter ??= new Map();
          for (const comp of alternating) {
            this._powerChatter.set(comp.id, 0.9 * (specsForComponent(comp)?.vcc_range?.min ?? 2.0));
          }
        }
        return null;
      }
      const offPower = new Map(probePower);
      for (const comp of starved) offPower.set(comp.id, false);
      this._heldPower = offPower;
      const offProbe = this._runNewton(DC_OP_COMPANION_H, xInit);
      this._heldPower = null;
      if (!converged(offProbe)) {
        this._holdOffCounts.probeFailed += 1;
        return null;
      }
      // A solve that starts inside the host's step (a 555 split's later
      // sub-steps) may begin just past a threshold the step's start was still
      // below: that part's supply was low when the host's step began.
      const start = this._stepStart;
      const lowAtStepStart = (comp: SimComponent): boolean =>
        start !== null && start.power !== null && this.simTime > start.time && start.power.get(comp.id) === false;
      const supplyLow = starved.filter((comp) => !this._icPowerInfo(comp, offProbe.x).powered || lowAtStepStart(comp));
      // A supply still rising through a part's threshold is the host's to
      // land with a shorter step. At its floor there is none to take: the
      // part is held off for this one floor step instead of stopping the clock.
      const unholdable = this._stepAtHostFloor ? starved : starved.filter((comp) => !supplyLow.includes(comp));
      if (unholdable.length === 0) {
        this._holdOffCounts.supplyLow += 1;
        return null;
      }
      this._heldPower = new Map(unholdable.map((comp) => [comp.id, false]));
      const result = this._runNewton(h, xInit);
      if (converged(result)) {
        const info = this.mna.lastSolveInfo;
        this.lastIters = result.iters;
        this.lastMatrixSingular = info.singular;
        this.lastMatrixIllConditioned = info.illConditioned;
        this.lastRelativeResidual = info.relativeResidual;
        held = result.x;
      } else if (this._stepAtHostFloor && this._hasTransistors && !this._dcPhysicalTimeHold) {
        // Transistors may switch each other over in this step, as in _solve.
        held = this._settleSwitching(h, xInit);
      }
      if (held === null) {
        this._holdOffCounts.heldOffFailed += 1;
        return null;
      }
      this._holdOffCounts.accepted += 1;
      if (this._stepAtHostFloor && supplyLow.length > 0) this._holdOffCounts.heldAtFloor += 1;
      return held;
    } finally {
      this.mna = realMna;
      if (held === null) this._heldPower = null;
    }
  }

  /** Hold exactly these returns from the next solve on. */
  private _holdReturns(heldReturns: ReadonlyMap<number, number>): void {
    if (heldReturns === this._heldReturns || (heldReturns.size === 0 && this._heldReturns.size === 0)) return;
    this._heldReturns = heldReturns;
    this._rebuildStaticStampBase();
  }

  /**
   * The last held return, in circuit order, whose supply does not float at x,
   * the solution of the system this.mna last factorized. What a hold carries
   * is its section's node shunts plus whatever a path out of the section
   * conducts; the supply floats while that path carries no more than the
   * shunts draw, so holding it is no larger an error than the shunts are. The
   * section is every row that follows the return when current is pushed into
   * it: the rest of the circuit's shunts must not count, since in a large
   * circuit they would excuse a current that charges a capacitor. The
   * linear solve's own rounding in the section's rows does count: a large
   * capacitor at a short step has currents whose last bits exceed the shunts.
   */
  private _conductingReturn(x: Float64Array): number | undefined {
    const solveInfo = this.mna.lastSolveInfo;
    let conducting: number | undefined;
    for (const [row, volts] of this._heldReturns) {
      const push = new Float64Array(this.mna.size);
      push[row] = 1;
      const response = this.mna.solveRhs(push);
      let carried = (x[row]! - volts) * ISOLATED_SECTION_ANCHOR_G;
      let allowed = 0;
      for (let k = 0; k < this.nodeCount; k++) {
        if (response[k]! < 0.5 * response[row]!) continue;
        carried += NODE_RSHUNT_G * x[k]!;
        allowed += NODE_RSHUNT_G * Math.abs(x[k]!) + 2 * solveInfo.maxResidual;
      }
      if (Math.abs(carried) > allowed) conducting = row;
    }
    this.mna.lastSolveInfo = solveInfo;
    return conducting;
  }

  /**
   * Last resort for a solve that failed while a second supply floats: some
   * part joins its return to the circuit's ground or to an isolated section's
   * anchor, but nothing on that path conducts (two boards that share a signal
   * wire and no ground, a ground wired through an open button). Its
   * rails rest on the node shunts alone, as an isolated section's would
   * without its anchor, and Newton can alternate at every step size: logic
   * outputs switching between the rails move the shunts' balance, and with it
   * the rails, by volts, which takes inputs across their thresholds.
   *
   * Whether a path conducts is a matter of state, so no load-time anchor can
   * be right. The loose returns are held where they were instead, through the
   * same conductance as an anchor, and the step is solved again. One whose
   * hold carries real current is not floating: it is let go and the step
   * solved once more, last in circuit order first, since of two supplies on
   * one floating section only one can be held. A solution whose holds carry
   * nothing but shunt current solves the circuit without them to within that
   * current, so it is the step's, and each hold stays until it carries more
   * (_solve). Otherwise the step is rejected exactly as before: the trials run
   * on a scratch matrix, so this.mna keeps its pattern and pivot history.
   *
   * With `settle`, for a step in which transistors also switch each other
   * over, each trial starts from where _settleSwitching takes them.
   */
  private _solveHoldingFloatingSupplies(h: number, xInit: Float64Array, settle = false): Float64Array | null {
    this._holdReturns(new Map());
    const volts = new Map(this._looseReturnRows.map((row) => [row, xInit[row]!]));
    let x: Float64Array | null = null;
    try {
      x = this._onScratchMatrix(() => {
        while (volts.size > 0) {
          this._holdReturns(new Map(volts));
          const start = settle ? this._settleSwitching(h, xInit) : xInit;
          if (start === null) return null;
          const result = this._runNewton(h, start);
          const info = this.mna.lastSolveInfo;
          if (!result.converged || info.singular || info.nonFinite || info.relativeResidual > 1e-8) return null;
          const conducting = this._conductingReturn(result.x);
          if (conducting === undefined) {
            this.lastIters = result.iters;
            this.lastMatrixSingular = info.singular;
            this.lastMatrixIllConditioned = info.illConditioned;
            this.lastRelativeResidual = info.relativeResidual;
            return result.x;
          }
          volts.delete(conducting);
        }
        return null;
      }, (held) => held !== null);
    } finally {
      if (x === null) this._heldReturns = new Map();
      else this._rebuildStaticStampBase();
    }
    return x;
  }

  /**
   * Whether the converged solution x is a balance point no real circuit can
   * rest at: two cross-coupled transistors conducting equally, where the
   * smallest difference between them grows until one is on and the other off.
   * Newton finds such a point as readily as a stable one, and with identical
   * parts nothing in the equations ever moves it off.
   *
   * The test is the determinant argument dcOperatingPoint() screens with (see
   * DC_OP_STABILITY_MAX_SIZE), on the matrix of the step itself, capacitors
   * included: a pair coupled through capacitors, as in the two-transistor
   * blinker, has no loop at all with them open. Tying every node firmly
   * enough to where it is stops every mode from growing, so a determinant of
   * the other sign without the ties means an odd number of growing modes. A
   * mode that grows slower than 1/h does not flip the sign: the steps are
   * following that one, and it is theirs to follow.
   *
   * Only loops found in the wiring are looked at, and only while every
   * transistor of one conducts, so a blinker or a latch between its flips
   * costs nothing. Two growing modes would hide each other, so when several
   * loops conduct each is looked at with the others tied down. That is one
   * factorization with everything tied, and one per loop if there are several;
   * a lone loop is judged by the factorization the solve already did.
   */
  private _isUnstableBalance(h: number, x: Float64Array): boolean {
    const loops = this._conductingLoops(x);
    if (loops.length === 0) return false;
    const sign = this.mna.determinantSign();
    return this._onScratchMatrix(() => this._hasGrowingMode(h, x, x, 0, sign, loops));
  }

  /** The voltage at every connected pin, by `component\0pin`. */
  private _pinVoltages(nets: readonly Net[], netV: Readonly<Record<string, number>>): Map<string, number> {
    return new Map(nets.flatMap((net) => net.pins.map(([comp, pin]) => [`${comp}\0${pin}`, netV[net.id] ?? 0] as const)));
  }

  /**
   * The voltage each net of the circuit being loaded had before the load: the
   * mean over its pins that were on a net then, so a net two nets were joined
   * into starts between them. Nets of new pins alone are left out. Null when
   * nothing was up around the regenerative loops: they start as on a new board.
   */
  private _carryNetV(pinV: ReadonlyMap<string, number>): Map<string, number> | null {
    const carried = new Map<string, number>();
    for (const net of this.nets) {
      const known = net.pins.flatMap(([comp, pin]) => pinV.get(`${comp}\0${pin}`) ?? []);
      if (known.length > 0) carried.set(net.id, known.reduce((sum, v) => sum + v, 0) / known.length);
    }
    const up = this._regenerativeLoops.flat().some((comp) =>
      comp.pins.some((pin) => Math.abs(pinV.get(`${comp.id}\0${pin.id}`) ?? 0) > SAME_SIDE_V),
    );
    return up ? carried : null;
  }

  /**
   * load()'s first solve x, when the board had transistors in a loop. Every
   * button press is a load, solved from zero volts, and a transistor latch
   * holds its side in nothing but its voltages. So the circuit is also let
   * move from the voltages before the load (_settleSwitching), and where that
   * ends elsewhere, it is where the real one goes. Where it ends at x, x
   * itself is returned, the same to the last bit as on a new board. The gates'
   * own nets start at x: a chip has just come up with its power there, and its
   * gates may have found their levels only in the solve of x.
   */
  private _keepTransistorSides(
    h: number,
    x: Float64Array,
    xInit: Float64Array,
    before: ReadonlyMap<string, number>,
  ): Float64Array {
    const start = xInit.slice();
    for (const [netId, row] of this.nodeIdx) {
      if (row >= 0 && row < this.nodeCount) start[row] = before.get(netId) ?? 0;
    }
    if (this.lastConverged) {
      for (const comp of this._combinationalComponents) {
        for (const pin of comp.pins) {
          const node = this._pinNode(comp.id, pin.id);
          if (node >= 0) start[node] = x[node]!;
        }
      }
    }
    const settled = this._settleSwitching(h, start, (end) =>
      !this.lastConverged || this._regenerativeLoops.flat().some((comp) => comp.pins.some((pin) => {
        const node = this._pinNode(comp.id, pin.id);
        return Math.abs(this._vAt(end, node) - this._vAt(x, node)) > SAME_SIDE_V;
      })));
    if (!settled) return x;
    this.lastConverged = true;
    return settled;
  }

  private _compileTieReferences(): void {
    const reference = new Int32Array(this.nodeCount).fill(-1);
    const claimed = new Set<number>();
    const loops = this._regenerativeLoops.flat();
    // Bases first: a collector that is another transistor's base goes with that one.
    for (const pin of [1, 0]) {
      for (const comp of loops) {
        const node = this._pinNode(comp.id, comp.pins[pin]!.id);
        if (node < 0 || claimed.has(node)) continue;
        claimed.add(node);
        reference[node] = this._pinNode(comp.id, comp.pins[2]!.id);
      }
    }
    // An emitter is itself tied to ground, or nothing would hold the group.
    for (const comp of loops) {
      const emitter = this._pinNode(comp.id, comp.pins[2]!.id);
      if (emitter >= 0) reference[emitter] = -1;
    }
    this._tieReference = reference;
  }

  /** The regenerative loops whose transistors all conduct at x. */
  private _conductingLoops(x: Float64Array): SimComponent[][] {
    if (this._regenerativeLoops.length === 0) return this._regenerativeLoops;
    return this._regenerativeLoops.filter((loop) => loop.every((comp) => {
      const control = this._vAt(x, this._pinNode(comp.id, comp.pins[1]!.id));
      const drive = control - this._vAt(x, this._pinNode(comp.id, comp.pins[2]!.id));
      switch (comp.kind) {
        case "bjt_npn": return drive > BJT_NO_GAIN_VBE;
        case "bjt_pnp": return -drive > BJT_NO_GAIN_VBE;
        case "nmos": return drive > Number(comp.params.vto ?? 0.7);
        default: return -drive > Number(comp.params.vto ?? 0.7);
      }
    }));
  }

  /**
   * Whether a mode grows at x, with every node tied to tieX by g. `sign` is
   * the determinant's there; the rest is read off this.mna, which is
   * overwritten. Each matrix is stamped once at x, with every supply in the
   * regime the solve of x left it in: solved again it could enter or leave its
   * current limit, which flips the determinant by itself.
   */
  private _hasGrowingMode(
    h: number,
    x: Float64Array,
    tieX: Float64Array,
    g: number,
    sign: 1 | 0 | -1,
    loops: readonly SimComponent[][],
  ): boolean {
    const signWith = (ties: Float64Array): 1 | 0 | -1 => {
      this._nodeTie = { g: ties, x: tieX };
      this.mna.resetToBase();
      this._stampAll(h, x);
      this.mna.solve();
      return this.mna.determinantSign();
    };
    const tiedSign = signWith(new Float64Array(this.nodeCount).fill(SWITCHING_TIE_MAX_G));
    if (tiedSign === 0) return false;
    if (loops.length <= 1) return sign !== 0 && sign !== tiedSign;
    const nodesOf = (loop: readonly SimComponent[]): number[] =>
      loop.flatMap((comp) => comp.pins.map((pin) => this._pinNode(comp.id, pin.id))).filter((node) => node >= 0);
    return loops.some((loop) => {
      const ties = new Float64Array(this.nodeCount).fill(g);
      for (const other of loops) for (const node of nodesOf(other)) ties[node] = SWITCHING_TIE_MAX_G;
      for (const node of nodesOf(loop)) ties[node] = g;
      const loopSign = signWith(ties);
      return loopSign !== 0 && loopSign !== tiedSign;
    });
  }

  /**
   * Runs solves on a matrix of their own, so this.mna keeps its pattern and
   * pivot history. What they noted about their stamps is dropped, unless
   * `accept` says the result is the step's: the commit reads them.
   */
  private _onScratchMatrix<T>(run: () => T, accept: (result: T) => boolean = () => false): T {
    const realMna = this.mna;
    const newtonMaxIter = this._newtonMaxIterOverride;
    const heldPower = this._heldPower;
    const complianceClamps = new Set(this._currentLimitComplianceClamps);
    const branchTried = new Set(this._currentLimitCurrentBranchTried);
    const entryClamps = new Set(this._currentLimitEntryClamps);
    const headroomTried = new Set(this._regulatorHeadroomBranchTried);
    const headroom = new Map(this._regulatorHeadroomSelections);
    const stampedX = this._stampedX;
    let accepted = false;
    try {
      this.mna = createLinearSystem(realMna.size);
      this._rebuildStaticStampBase();
      const result = run();
      accepted = accept(result);
      return result;
    } finally {
      this._nodeTie = null;
      this._heldOutputs = null;
      this._heldPower = heldPower;
      this._newtonMaxIterOverride = newtonMaxIter;
      this.mna = realMna;
      if (!accepted) {
        this._currentLimitComplianceClamps = complianceClamps;
        this._currentLimitCurrentBranchTried = branchTried;
        this._currentLimitEntryClamps = entryClamps;
        this._regulatorHeadroomBranchTried = headroomTried;
        this._regulatorHeadroomSelections = headroom;
        this._stampedX = stampedX;
      }
    }
  }

  /**
   * Solves a step in which transistors switch each other over.
   *
   * In a blinker the charge on the timing capacitors moves the transistor
   * that is on, slowly, up to the point where the other begins to conduct.
   * There each speeds the other up, and the pair snaps over in the time its
   * stray capacitance allows. The engine's bipolar transistors have none, so
   * in its equations the snap takes no time: at that instant the solution
   * being followed ends, the next one is volts away, and Newton started from
   * the old one wanders where there is nothing to find, however short the
   * step.
   *
   * This gives every node a small capacitance to ground (a base or collector
   * in such a loop, to its emitter), holds the time and
   * every part's stored charge at the step's, and lets the circuit move from
   * where it was until it stops. Those are the voltages the snap ends at. The
   * march is backward Euler in a time of its own, so each of its steps is an
   * ordinary solve with every node tied to its last voltage and the chips held
   * as they were at its start (_holdChipsAt); the tie loosens
   * after each success, tightens when Newton fails, and is gone for the last
   * solve, which is the plain step. A march step longer than a growing mode's
   * own time would stop it growing, and flips the determinant's sign (see
   * _hasGrowingMode), so it is shortened too. Which way a pair falls is
   * therefore decided by the circuit: the side its parts, however slightly
   * mismatched, take it to.
   *
   * Exactly matched parts have nothing to choose a side with, so the march
   * starts a microvolt off, always the same way round: each node goes up, the
   * more the earlier its matrix row, which is the order the circuit's nets are
   * built in. The growing difference between two halves then falls to the same
   * side on every run and on both matrix backends.
   *
   * Returns null when no stable solution is found, or `wanted` turns it down.
   */
  private _settleSwitching(
    h: number,
    xInit: Float64Array,
    wanted: (x: Float64Array) => boolean = () => true,
  ): Float64Array | null {
    const march = (): Float64Array | null => {
      let x: Float64Array = xInit.map((v, row) => (row < this.nodeCount ? v + SWITCHING_NUDGE_V / (row + 1) : v));
      let g = SWITCHING_TIE_START_G;
      let conducted = false;
      let easing = SWITCHING_TIE_EASING;
      const heldPower = this._heldPower;
      // The first step may start from the all-zero voltages of a load, with the
      // supplies already up, and takes more iterations than the rest.
      this._newtonMaxIterOverride = null;
      for (let i = 0; i < SWITCHING_MARCH_BUDGET; i++) {
        const untied = g < SWITCHING_TIE_END_G;
        this._nodeTie = untied ? null : { g: new Float64Array(this.nodeCount).fill(g), x };
        this._heldPower = heldPower;
        this._heldOutputs = null;
        if (!untied) this._holdChipsAt(x);
        const result = this._runNewton(h, x);
        const info = this.mna.lastSolveInfo;
        const solved = result.converged && !info.singular && !info.nonFinite && info.relativeResidual <= 1e-8;
        const conducting = solved && this._conductingLoops(result.x).length > 0;
        const unexpected = conducting && easing === SWITCHING_TIE_EASING_FALLEN;
        if (unexpected) easing = SWITCHING_TIE_EASING;
        if (!solved || unexpected || this._marchStepTooLong(h, result.x, x, untied ? 0 : g)) {
          g = Math.max(g, SWITCHING_TIE_END_G) * 4;
          if (g > SWITCHING_TIE_MAX_G) return null;
          continue;
        }
        x = result.x;
        if (untied) {
          if (!wanted(x)) return null;
          this.lastIters = result.iters;
          this.lastMatrixSingular = info.singular;
          this.lastMatrixIllConditioned = info.illConditioned;
          this.lastRelativeResidual = info.relativeResidual;
          return x;
        }
        this._newtonMaxIterOverride = SWITCHING_NEWTON_MAX_ITER;
        if (conducting) conducted = true;
        else if (conducted) easing = SWITCHING_TIE_EASING_FALLEN;
        g /= easing;
      }
      return null;
    };
    return this._onScratchMatrix(march, (settled) => settled !== null);
  }

  /**
   * Hold the chips for one step of _settleSwitching's march: which are
   * powered, and what their gates' inputs ask of the outputs, stay as the
   * voltages in x have them. Read from the iterate instead, a chip on a supply
   * of its own can leave a step without any solution. An output that switches
   * charges the tied nodes through the chip's ground, which moves that ground
   * and the thresholds with it; a chip that powers up can pull a weak supply
   * back under its power-on level.
   */
  private _holdChipsAt(x: Float64Array): void {
    const power = new Map<string, boolean>();
    for (const { comp } of this._gatedSupplies) power.set(comp.id, this._icPowerInfo(comp, x).powered);
    const outputs = new Map<string, Record<string, boolean>>();
    for (const comp of this._combinationalComponents) {
      const info = this._icPowerInfo(comp, x);
      if (info.powered) outputs.set(comp.id, this._combinationalOutputs(comp, x, info));
    }
    this._heldPower = power;
    this._heldOutputs = outputs;
  }

  /** Whether a march step from tieX to x, just solved in this.mna, held back a mode that grows there. */
  private _marchStepTooLong(h: number, x: Float64Array, tieX: Float64Array, g: number): boolean {
    const loops = this._conductingLoops(x);
    // A lone transistor's loop, through a transformer or an op-amp, is not in
    // the list, so a board without any is judged by its whole matrix.
    if (loops.length === 0 && this._regenerativeLoops.length > 0) return false;
    return this._hasGrowingMode(h, x, tieX, g, this.mna.determinantSign(), loops);
  }

  /**
   * Count a gate output's flip towards GATE_RACE_FLIPS. The counts start over
   * once a digital pass finds no gate output flipping or waiting to.
   */
  private _noteGateFlip(key: string): void {
    const flips = (this._gateFlips.get(key) ?? 0) + 1;
    this._gateFlips.set(key, flips);
    this._gatesBusy = true;
    if (flips >= GATE_RACE_FLIPS) this._gateRaceSuspected = true;
  }

  /**
   * A solve that failed while some gates had no remembered level yet, because
   * they have never been solved with power: read straight from the iterate,
   * gates in a loop all switch on every iterate. relaxGateLoops gives those
   * gates levels to start from, and the step is solved again with them.
   *
   * Accepted only when the gates really chase each other with every capacitor
   * held at its present charge; otherwise the step fails as before and the
   * host tries a shorter one. At the hosts' floor there is none, so there the
   * loop is judged over the step itself. The trial solves run on a scratch
   * matrix and a rejected attempt leaves no trace.
   */
  private _startGateLoops(h: number, xInit: Float64Array): Float64Array | null {
    const starting = this._combinationalComponents.filter((comp) => {
      const st = this.state.icState.get(comp.id);
      return !st || !Object.keys(st).some((key) => key.startsWith(DIGITAL_DELAY_PREFIX));
    });
    if (starting.length === 0) return null;
    const icStateBefore = new Map(this.state.icState);
    const runningBefore = this._freeRunningGates;
    const x = this._onScratchMatrix(() => {
      const relaxed = this._relaxGateLoops(starting, this._stepAtHostFloor ? h : DC_OP_COMPANION_H, h, xInit, false);
      if (relaxed === null || relaxed.loop.size === 0) return null;
      for (const comp of starting) {
        // Only a pin its chip drives has a level to remember.
        const power = this._icPowerInfo(comp, relaxed.x);
        if (!power.powered) continue;
        const st = { ...this.state.icState.get(comp.id) };
        for (const pinId of Object.keys(this._combinationalOutputs(comp, relaxed.x, power))) {
          st[digitalDelayKeys(pinId)[0]] = relaxed.levels.get(outputKey(comp.id, pinId)) ? 1 : 0;
        }
        this.state.icState.set(comp.id, st);
      }
      const found = this._freeRunningFrom(relaxed, () => false);
      this._freeRunningGates = runningBefore === null || found === null ? found ?? runningBefore : {
        ...found,
        outputs: new Set([...runningBefore.outputs, ...found.outputs]),
        inputs: new Map([...found.inputs, ...runningBefore.inputs]),
      };
      const result = this._runNewton(h, relaxed.x);
      const info = this.mna.lastSolveInfo;
      if (!result.converged || info.singular || info.nonFinite || info.relativeResidual > 1e-8) return null;
      this._guardFreeRunningGates(result.x);
      this.lastIters = result.iters;
      this.lastMatrixSingular = info.singular;
      this.lastMatrixIllConditioned = info.illConditioned;
      this.lastRelativeResidual = info.relativeResidual;
      return result.x;
    }, (started) => started !== null);
    if (x === null) {
      this.state.icState = icStateBefore;
      this._freeRunningGates = runningBefore;
    } else if (runningBefore === null) {
      this._latchGateLoopOscillation(x);
    } else {
      // A loop was already running when these gates got their power: judge them together.
      this._freeRunningGates = { ...this._freeRunningGates!, guard: UNGUARDED };
    }
    return x;
  }

  /**
   * Check the running gates for a loop in which all move at once, after an
   * accepted solve: two gates of a latch released together stay in step and
   * would flip at their delay for ever, and so does a ring. A latch is given
   * the side relaxGateLoops settles on, and a loop with no stable state
   * free-runs (FreeRunningGates) until an input around it changes. The
   * gates around it settle with it, so a change on its way through them
   * arrives at once. With no such loop, all keep their levels and pending
   * changes.
   *
   * Capacitors move over a small part of one gate delay from their present
   * charge, so a loop they slow down by more than that is left to run as it is.
   *
   * With a loop free-running already, and nothing changed around it, only the
   * other gates are judged, with that loop standing still as it does in the
   * steps. False when one of those then has no stable state either: how it
   * and the running loop feed each other takes a judgement of them all.
   */
  private _settleGateLoops(h: number, x: Float64Array, keepRunning: boolean): boolean {
    this._gateRaceSuspected = false;
    for (const key of this._gateFlips.keys()) this._gateFlips.set(key, -GATE_RACE_BACKOFF);
    const running = this._freeRunningGates;
    if (!keepRunning) this._freeRunningGates = null;
    const comps = this._combinationalComponents;
    const delay = Math.max(DC_OP_COMPANION_H, ...comps.map(propagationDelayForComponent));
    const relaxed = this._onScratchMatrix(() => this._relaxGateLoops(comps, delay * GATE_LOOP_STORAGE_SHARE, h, x, true));
    if (relaxed === null) return true;
    if (relaxed.freeRunning.size > 0) {
      if (keepRunning) return false;
      // A clocked part's input keeps the level it last read, so it sees no edge.
      this._freeRunningGates = running;
      this._freeRunningGates = this._freeRunningFrom(relaxed, (comp, pinId) =>
        this._logicHigh(comp, pinId, x, this._icPowerInfo(comp, x)));
      this._latchGateLoopOscillation(x);
    }
    if (relaxed.loop.size === 0 && (keepRunning || running === null)) return true;
    for (const comp of comps) {
      const st = this.state.icState.get(comp.id);
      if (!st || !this._icPowerInfo(comp, x).powered) continue;
      const next = { ...st };
      for (const { id: pinId } of icPinMap(comp.kind)) {
        const key = outputKey(comp.id, pinId);
        const level = relaxed.levels.get(key);
        if (level === undefined) continue;
        const [valueKey, pendingKey, dueKey] = digitalDelayKeys(pinId);
        next[valueKey] = level ? 1 : 0;
        delete next[pendingKey];
        delete next[dueKey];
      }
      this.state.icState.set(comp.id, next);
    }
    this._digitalDueCacheDirty = true;
    if (this._freeRunningGates !== null && !keepRunning) {
      this._guardFreeRunningGates(this._onScratchMatrix(() => {
        this._gateLoopSolves += 1;
        const averaged = this._runNewton(delay, relaxed.x);
        return averaged.converged ? averaged.x : x;
      }));
    }
    return true;
  }

  private _judgeGateLoops(h: number, x: Float64Array): void {
    const keepRunning = this._freeRunningGates !== null && !this._freeRunningGatesDisturbed(x);
    if (!this._settleGateLoops(h, x, keepRunning)) this._settleGateLoops(h, x, false);
  }

  /**
   * relaxGateLoops over the outputs of `comps`, from the levels they remember
   * (LOW for a chip that has none yet). Ties go by the order of the parts in
   * the circuit, then of the pins in the chip's pin map. Each solve lets
   * capacitors move for `probeH` from their present charge and reads the
   * sources at the end of the step of length h. Outputs move at their own
   * delays if `atOwnDelays`, and otherwise in step, as Newton moves outputs
   * that have no level yet. Changes no committed state.
   */
  private _relaxGateLoops(
    comps: readonly SimComponent[],
    probeH: number,
    h: number,
    xInit: Float64Array,
    atOwnDelays: boolean,
  ): RelaxedGateLoops | null {
    let x = xInit;
    const icStateBefore = new Map(this.state.icState);
    const slots = new Map<string, readonly [Record<string, number>, string, SimComponent]>();
    for (const comp of comps) {
      const st = { ...this.state.icState.get(comp.id) };
      const pins = icPinMap(comp.kind).map((pin) => [pin.id, digitalDelayKeys(pin.id)[0]] as const);
      const fresh = pins.every(([, valueKey]) => st[valueKey] === undefined);
      for (const [pinId, valueKey] of pins) {
        if (this._freeRunningGates?.outputs.has(outputKey(comp.id, pinId))) continue;
        if (fresh) st[valueKey] = 0;
        if (st[valueKey] !== undefined) slots.set(outputKey(comp.id, pinId), [st, valueKey, comp]);
      }
      this.state.icState.set(comp.id, st);
    }
    const getLevel = (key: string): boolean => {
      const [st, valueKey] = slots.get(key)!;
      return st[valueKey]! >= 0.5;
    };
    // What each output was at, and each input read, in every solution of the free run.
    const outputTraces = new Map<string, string>();
    const inputTraces = new Map<string, { comp: SimComponent; pinId: string; trace: string }>();
    const upsetTrace: Set<string>[] = [];
    // An input that already sits between its thresholds starts from what it reads there.
    const memory = new Map<string, boolean>();
    for (const comp of comps) {
      const power = this._icPowerInfo(comp, xInit);
      if (!power.powered) continue;
      for (const { id: pinId } of comp.pins) memory.set(outputKey(comp.id, pinId), this._logicHigh(comp, pinId, xInit, power));
    }
    const disagreeing = (): string[] => {
      this._undefinedInputMemory = memory;
      const wrong: string[] = [];
      for (const comp of comps) {
        const power = this._icPowerInfo(comp, x);
        if (!power.powered) continue;
        for (const [pinId, level] of Object.entries(this._combinationalOutputs(comp, x, power))) {
          const key = outputKey(comp.id, pinId);
          if (slots.has(key) && getLevel(key) !== level) wrong.push(key);
        }
      }
      this._undefinedInputMemory = null;
      return wrong;
    };
    try {
      this._waveformTimeOverride = this._waveformSampleTime(h);
      const result = relaxGateLoops({
        outputs: [...slots.keys()],
        delay: (key) => (atOwnDelays ? Math.max(DC_OP_COMPANION_H, propagationDelayForComponent(slots.get(key)![2])) : 1),
        pending: (key) => {
          const [st, valueKey] = slots.get(key)!;
          const due = st[digitalDelayKeys(valueKey.slice(DIGITAL_DELAY_PREFIX.length))[2]];
          return due === undefined ? undefined : due - (this.simTime + h);
        },
        getLevel,
        setLevel: (key, high) => {
          const [st, valueKey] = slots.get(key)!;
          st[valueKey] = high ? 1 : 0;
        },
        solve: () => {
          this._gateLoopSolves += 1;
          const newton = this._runNewton(probeH, x);
          const info = this.mna.lastSolveInfo;
          if (!newton.converged || info.singular || info.nonFinite || info.relativeResidual > 1e-8) return false;
          x = newton.x;
          return true;
        },
        disagreeing,
        observeFreeRun: () => {
          upsetTrace.push(new Set(disagreeing()));
          for (const key of slots.keys()) outputTraces.set(key, (outputTraces.get(key) ?? "") + (getLevel(key) ? "1" : "0"));
          for (const comp of this._digitalUpdateComponents) {
            const power = this._icPowerInfo(comp, x);
            if (!power.powered) continue;
            for (const { id: pinId } of comp.pins) {
              const key = outputKey(comp.id, pinId);
              const input = inputTraces.get(key) ?? { comp, pinId, trace: "" };
              input.trace += this._logicHigh(comp, pinId, x, power) ? "1" : "0";
              inputTraces.set(key, input);
            }
          }
        },
      });
      if (result === null) return null;
      // A gate that stands still through the free run may see its inputs pass
      // through levels that ask it to move, but not for long enough. It holds
      // the inputs of a moment that agrees with it.
      const heldAt = (comp: SimComponent): number => Math.max(0, upsetTrace.findIndex((upset) =>
        ![...upset].some((key) => slots.get(key)![2] === comp && !result.freeRunning.has(key))));
      const freeInputs = [...inputTraces.values()]
        .filter(({ trace }) => trace.includes("0") && trace.includes("1"))
        .map((input) => ({ ...input, level: input.trace[heldAt(input.comp)] === "1" }));
      const levels = new Map([...slots.keys()].map((key) => [key, getLevel(key)]));
      const drives = this._freeRunningDrives(result.freeRunning, freeInputs, outputTraces, x);
      const loopDelays = shortestGateLoops(drives, (key) => propagationDelayForComponent(slots.get(key)![2]));
      return { ...result, levels, loopDelays, freeInputs, x };
    } finally {
      this._waveformTimeOverride = null;
      this._undefinedInputMemory = null;
      this.state.icState = icStateBefore;
    }
  }

  /**
   * The free-running outputs each free-running output drives: through an
   * input on its net, or, for an input that no output is wired to, one that
   * reads the same as the output all through the free run (behind a resistor).
   * A twin that copies that output's signal exactly cannot be told from it.
   */
  private _freeRunningDrives(
    freeRunning: ReadonlySet<string>,
    freeInputs: readonly { comp: SimComponent; pinId: string; trace: string }[],
    outputTraces: ReadonlyMap<string, string>,
    x: Float64Array,
  ): Map<string, string[]> {
    const drives = new Map([...freeRunning].map((key) => [key, [] as string[]]));
    const node = (key: string): number => this._pinNode(...(key.split("\0") as [string, string]));
    for (const comp of this._combinationalComponents) {
      const inputs = freeInputs.filter((input) => input.comp === comp);
      const power = this._icPowerInfo(comp, x);
      if (inputs.length === 0 || !power.powered) continue;
      const pins = this._logicPinMap(comp, x, power);
      const all = (level: number) => ({ ...pins, ...Object.fromEntries(inputs.map(({ pinId }) => [pinId, level])) });
      const cases = [pins, all(0), all(1)];
      for (const { pinId, trace } of inputs) {
        const driven = new Set<string>();
        for (const levels of cases) {
          const before = evalCombinationalIC(comp.kind, levels, 0.5);
          const after = evalCombinationalIC(comp.kind, { ...levels, [pinId]: levels[pinId]! >= 0.5 ? 0 : 1 }, 0.5);
          for (const output of Object.keys(before)) {
            if (before[output] !== after[output] && drives.has(outputKey(comp.id, output))) driven.add(outputKey(comp.id, output));
          }
        }
        const wired = [...freeRunning].filter((key) => node(key) === this._pinNode(comp.id, pinId));
        const drivers = wired.length > 0 ? wired : [...freeRunning].filter((key) => outputTraces.get(key) === trace);
        for (const driver of drivers) drives.get(driver)!.push(...driven);
      }
    }
    return drives;
  }

  /** The free-running outputs `relaxed` found and the inputs they reach, those of clocked parts held at `last`. Not guarded yet. */
  private _freeRunningFrom(
    relaxed: RelaxedGateLoops,
    last: (comp: SimComponent, pinId: string) => boolean,
  ): FreeRunningGates | null {
    if (relaxed.freeRunning.size === 0) return null;
    return {
      outputs: relaxed.freeRunning,
      inputs: new Map(relaxed.freeInputs.map(({ comp, pinId, level }) =>
        [outputKey(comp.id, pinId), COMBINATIONAL_IC_KINDS.has(comp.kind) ? level : last(comp, pinId)])),
      loopDelays: relaxed.loopDelays,
      guard: UNGUARDED,
    };
  }

  /** Remember what the free-running gates stand under, from a solution with them at their average. */
  private _guardFreeRunningGates(x: Float64Array): void {
    const running = this._freeRunningGates;
    if (running !== null) this._freeRunningGates = { ...running, guard: this._gateLoopGuard(running, x) };
  }

  /** Whether something around the free-running gates has changed since they were judged. */
  private _freeRunningGatesDisturbed(x: Float64Array): boolean {
    const running = this._freeRunningGates;
    if (running === null) return false;
    const { levels, volts } = this._gateLoopGuard(running, x);
    return levels !== running.guard.levels
      || volts.some((v, i) => !(Math.abs(v - running.guard.volts[i]!) <= freeRunningDrift(running.guard.volts[i]!)));
  }

  /** The gates a combinational chip is made of, each as its inputs and outputs. */
  private _gatesOf(comp: SimComponent): { inputs: string[]; outputs: string[] }[] {
    const gates = new Map<number, { inputs: string[]; outputs: string[] }>();
    const pins = icPinMap(comp.kind);
    // Shared control pins (a multiplexer's select) tie all the gates together.
    const whole = pins.some((pin) => pin.gate === undefined);
    for (const pin of pins) {
      const index = whole ? 0 : pin.gate!;
      const gate = gates.get(index) ?? { inputs: [], outputs: [] };
      gates.set(index, gate);
      (pin.role === "output" ? gate.outputs : gate.inputs).push(pin.id);
    }
    return [...gates.values()];
  }

  /**
   * Which gate chips have power, the levels of the fixed inputs that share a
   * gate with a free-running pin, and the voltage at each input held for the
   * free run as a fraction of its chip's supply.
   */
  private _gateLoopGuard(running: Pick<FreeRunningGates, "outputs" | "inputs">, x: Float64Array): GateLoopGuard {
    let guard = "";
    for (const comp of this._combinationalComponents) {
      const power = this._icPowerInfo(comp, x);
      guard += power.powered ? "p" : "-";
      if (!power.powered) continue;
      const reached = (pinId: string): boolean => {
        const key = outputKey(comp.id, pinId);
        return running.outputs.has(key) || running.inputs.has(key);
      };
      const gates = this._gatesOf(comp).filter((gate) => gate.inputs.some(reached) || gate.outputs.some(reached));
      if (gates.length === 0) continue;
      const levels = this._logicPinMap(comp, x, power);
      for (const { inputs } of gates) {
        for (const pinId of inputs) if (!running.inputs.has(outputKey(comp.id, pinId))) guard += levels[pinId];
      }
    }
    const volts = [...running.inputs.keys()].map((key) => {
      const [compId, pinId] = key.split("\0") as [string, string];
      const power = this._icPowerInfo(this._componentById.get(compId)!, x);
      return power.powered ? (this._vAt(x, this._pinNode(compId, pinId)) - power.gnd) / power.vSupply : 0;
    });
    return { levels: guard, volts };
  }

  /** gate_loop_oscillation, once for each chip with an output on the free-running loops. */
  private _latchGateLoopOscillation(x: Float64Array): void {
    const running = this._freeRunningGates;
    if (running === null) return;
    // A loop that closes through some other part may not be traceable.
    const members = running.loopDelays.size > 0 ? [...running.loopDelays.keys()] : [...running.outputs].slice(0, 1);
    for (const key of members) {
      const comp = this._componentById.get(key.split("\0")[0]!);
      if (!comp) continue;
      const power = this._icPowerInfo(comp, x);
      const delay = running.loopDelays.get(key) ?? 0;
      const frequency = delay > 0 ? 1 / (2 * delay) : null;
      const level = freeRunningLevel(power.specs?.logic_family, power.vSupply);
      this._latchWarning(warningKey("gate_loop_oscillation", comp.id), {
        componentId: comp.id,
        code: "gate_loop_oscillation",
        since: this.simTime,
        ...(frequency === null ? {} : { value: frequency }),
        message: gateLoopOscillationMessage(comp.id),
        detail: gateLoopOscillationDetail(frequency, level),
      });
    }
  }

  /**
   * Stamp every element into the (already-cleared + RSHUNT-seeded) MNA
   * using `xGuess` as the linearisation point for non-linear elements.
   * Linear elements ignore `xGuess` and stamp the same values every
   * iteration.
   */
  private _stampAll(
    h: number,
    xGuess: Float64Array,
    components: readonly SimComponent[] = this._dynamicStampComponents,
  ): void {
    // Wave A3 gmin homotopy overlay — dynamic pass only. The static-base
    // rebuild routes through this method too (with _staticStampComponents);
    // stamping the overlay there would bake it into the captured base, where
    // it would silently outlive the homotopy ladder. Keying on the dynamic
    // component list keeps the overlay per-solve, mirroring the RSHUNT loop.
    if (this._homotopyGminG > 0 && components === this._dynamicStampComponents) {
      for (let row = 0; row < this.nodeCount; row++) {
        this.mna.add(row, row, this._homotopyGminG);
      }
    }
    if (this._nodeTie !== null && components === this._dynamicStampComponents) {
      const { g, x } = this._nodeTie;
      for (let row = 0; row < this.nodeCount; row++) {
        const emitter = this._tieReference[row]!;
        stampConductance(this.mna, row, emitter, g[row]!);
        const charge = g[row]! * (x[row]! - this._vAt(x, emitter));
        this.mna.addB(row, charge);
        if (emitter >= 0) this.mna.addB(emitter, -charge);
      }
    }
    // Only the two compiled bucket lists are ever passed here; their model
    // pointers were resolved at load. The registry fallback keeps any other
    // (hypothetical) list correct rather than silently misdispatching.
    const models = components === this._dynamicStampComponents
      ? this._dynamicStampModels
      : components === this._staticStampComponents
        ? this._staticStampModels
        : null;
    for (let i = 0; i < components.length; i++) {
      const comp = components[i]!;
      // Wave A4: registered kinds stamp through their device model at this
      // component's exact position in the pass — same list, same order, same
      // floats — and unmigrated kinds fall through to the switch below.
      const deviceModel = models ? models[i] : getDeviceModel(comp.kind);
      if (deviceModel?.stamp) {
        deviceModel.stamp(this._deviceCtx, comp, xGuess, h);
        continue;
      }
      switch (comp.kind) {
        case "arduino_uno":
        case "arduino_nano": {
          const usbK = this.vsrcIdx.get(`${comp.id}:usb`);
          if (usbK !== undefined && Number(comp.params.usb_power ?? 1) !== 0) {
            if (comp.kind === "arduino_uno") {
              stampVSourceSeriesR(
                this.mna,
                this._pinNode(comp.id, "5v"),
                this._pinNode(comp.id, "gnd"),
                usbK,
                this._independentSourceMagnitude(Number(comp.params.vcc ?? 5)),
                unoUsbPathResistance(this.state.ptcs.get(comp.id)?.tripped === true),
              );
            } else {
              const vusb = this.internalNodeIdx.get(`${comp.id}:vusb`) ?? -1;
              const v5 = this._pinNode(comp.id, "5v");
              stampVSourceSeriesR(
                this.mna,
                vusb,
                this._pinNode(comp.id, "gnd"),
                usbK,
                this._independentSourceMagnitude(Number(comp.params.vcc ?? 5)),
                NANO_USB_HOST_R,
              );
              stampDiodeShockley(
                this.mna,
                vusb,
                v5,
                this._vAt(xGuess, vusb) - this._vAt(xGuess, v5),
                NANO_USB_SCHOTTKY_IS,
                NANO_USB_SCHOTTKY_N,
                SCHOTTKY_FIT_VT_25C,
              );
            }
          }
          this._stampBoardIdleLoad(
            comp,
            "5v",
            "gnd",
            Number(comp.params.vcc ?? 5),
            MCU_BOARD_IDLE_CURRENT_A[comp.kind],
          );
          const mcu = this.state.arduinos.get(comp.id);
          if (!mcu) break;
          // EDGEIC6b: a board the BOD holds in reset (between VBOT- and VBOT+ after an outage) has its pins tri-stated.
          if (!this._arduinoPowered(comp, xGuess) || this._avrHeldInReset.has(comp.id)) break;
          const vccNode = this._pinNode(comp.id, "5v");
          const gndNode = this._pinNode(comp.id, "gnd");
          const placed = this._placedDrives?.get(comp.id);
          for (const pinId of mcu.ioPins) {
            const drive = placed?.get(pinId) ?? mcu.pinDriveState(pinId);
            const node = this._pinNode(comp.id, pinId);
            if (drive === "input") continue;
            if (drive === "input-pullup") {
              // Pull to the actual board supply node, not an ideal fixed
              // voltage, so external-supply sag and power-off remain physical.
              stampResistor(this.mna, node, this._pinNode(comp.id, "5v"), AVR_PULLUP_R);
              continue;
            }
            if (drive === "input-pulldown") {
              stampResistor(this.mna, node, this._pinNode(comp.id, "gnd"), AVR_PULLUP_R);
              continue;
            }
            if (node < 0) continue;
            this._stampRailReferencedOutput(
              node,
              gndNode,
              vccNode,
              drive === "out-high" ? 1 : 0,
              GATE_R_OUT,
            );
          }
          break;
        }

        case "raspberry_pi_pico":
        case "upduino": {
          // 3V3(OUT) is the on-board regulator's output when USB-powered (see
          // PICO_REG_R_OUT). (Allocation of this branch row is gated on
          // usb_power too.)
          const v3K = this.vsrcIdx.get(`${comp.id}:usb`);
          if (v3K !== undefined && Number(comp.params.usb_power ?? 1) !== 0) {
            if (this._picoRegulatorBackfed(comp)) {
              // Regulator off: no current through its branch.
              this.mna.add(v3K, v3K, 1);
            } else {
              stampVSourceSeriesR(
                this.mna,
                this._pinNode(comp.id, "3v3"),
                this._pinNode(comp.id, "gnd"),
                v3K,
                this._independentSourceMagnitude(Number(comp.params.vcc ?? 3.3)),
                PICO_REG_R_OUT,
              );
            }
          }
          this._stampBoardIdleLoad(
            comp,
            "3v3",
            "gnd",
            Number(comp.params.vcc ?? 3.3),
            MCU_BOARD_IDLE_CURRENT_A[comp.kind],
          );
          const mcu = this.state.arduinos.get(comp.id);
          if (!mcu) break;
          if (!this._mcuPowered(comp, xGuess)) break;
          const vccNode = this._pinNode(comp.id, "3v3");
          const gndNode = this._pinNode(comp.id, "gnd");
          const placed = this._placedDrives?.get(comp.id);
          for (const pinId of mcu.ioPins) {
            const drive = placed?.get(pinId) ?? mcu.pinDriveState(pinId);
            const node = this._pinNode(comp.id, pinId);
            if (drive === "input") continue;
            const sink = mcu instanceof UpduinoMcu ? mcu.sinkCurrent(pinId) : 0;
            if (sink > 0) {
              // An RGB driver pad is a constant-current sink, not a logic low: piecewise linear and continuous, a
              // resistor of headroom / current below its headroom and the set current above it.
              const v = xGuess ? this._vAt(xGuess, node) - this._vAt(xGuess, gndNode) : 0;
              if (v < ICE40_RGB_HEADROOM_V) stampResistor(this.mna, node, gndNode, ICE40_RGB_HEADROOM_V / sink);
              else stampCurrentSource(this.mna, gndNode, node, sink);
              continue;
            }
            if (drive === "input-pullup") {
              // The iCE40's pull-up is whichever strength the design's PCF selects.
              const pullR = mcu instanceof UpduinoMcu ? (mcu.pullupOhms(pinId) ?? ICE40_WEAK_PULLUP_OHMS) : RP2040_PULL_R;
              stampResistor(this.mna, node, this._pinNode(comp.id, "3v3"), pullR);
              continue;
            }
            if (drive === "input-pulldown") {
              stampResistor(this.mna, node, this._pinNode(comp.id, "gnd"), RP2040_PULL_R);
              continue;
            }
            if (node < 0) continue;
            this._stampRailReferencedOutput(
              node,
              gndNode,
              vccNode,
              drive === "out-high" ? 1 : 0,
              GATE_R_OUT,
            );
          }
          break;
        }

        case "microbit": {
          // The micro:bit runs in the client-side embedded sim, not the worker.
          // The `power` param (default on, toggled by the connector/inspector)
          // gates the whole board: unpowered => 3V pad dead and no pin drives,
          // like a real board with the USB unplugged.
          if (Number(comp.params.power ?? 1) === 0) break;
          const vcc = Number(comp.params.vcc ?? 3.3);
          const node3v = this._pinNode(comp.id, "3v");
          const gndNode = this._pinNode(comp.id, "gnd");
          const usbK = this.vsrcIdx.get(`${comp.id}:usb`);
          if (usbK !== undefined) {
            // The regulator source scales during source stepping; the
            // idle-load resistor below keeps its authored nominal (it is a
            // load). See MICROBIT_USB_SCHOTTKY_IS for the path.
            const vIf = this.internalNodeIdx.get(`${comp.id}:3v3_if`) ?? -1;
            stampVSourceSeriesR(
              this.mna,
              vIf,
              gndNode,
              usbK,
              this._independentSourceMagnitude(vcc),
              MICROBIT_USB_PATH_R,
            );
            stampDiodeShockley(
              this.mna,
              vIf,
              node3v,
              this._vAt(xGuess, vIf) - this._vAt(xGuess, node3v),
              MICROBIT_USB_SCHOTTKY_IS,
              MICROBIT_USB_SCHOTTKY_N,
              SCHOTTKY_FIT_VT_25C,
            );
          }
          this._stampBoardIdleLoad(
            comp,
            "3v",
            "gnd",
            vcc,
            MCU_BOARD_IDLE_CURRENT_A.microbit,
          );
          // Program-driven edge pins pushed in via setMicrobitDrive — P0/P1/P2 on
          // the bare board, plus P8/P12/P13/P14/P15/P16 when the breakout dock is
          // on (S18b Feature 3). No per-pin allowlist needed: _pinNode looks the
          // id up in the component's CURRENT pin set and returns -1 if absent, so
          // a drive for a pin the breakout doesn't currently expose is a no-op —
          // exactly the "stamp only pins present on the component" contract.
          const drives = this.microbitDrives.get(comp.id);
          if (drives) {
            for (const [pinId, d] of Object.entries(drives)) {
              const node = this._pinNode(comp.id, pinId);
              if (node < 0) continue;
              const fraction = d.mode === "digital"
                ? (d.value ? 1 : 0)
                : Math.max(0, Math.min(1023, d.value)) / 1023;
              this._stampRailReferencedOutput(node, gndNode, node3v, fraction, GATE_R_OUT);
            }
          }
          break;
        }

        // breadboard, ic: structural only — unknown kinds silently no-op
      }
    }
  }

  /** Read a 4-bit address from pins a0..a3 of a component. */
  private _readAddr4(comp: SimComponent, xGuess: Float64Array, power?: IcPowerInfo): number {
    const p = power ?? this._icPowerInfo(comp, xGuess);
    let addr = 0;
    for (let i = 0; i < 4; i++) {
      if (this._logicHigh(comp, `a${i}`, xGuess, p)) addr |= (1 << i);
    }
    return addr;
  }

  /** Post-solve: update capacitor voltages, inductor currents, and op-amp committed outputs. */
  private _thermalDissipationW(
    comp: SimComponent,
    x: Float64Array,
    profile: ThermalDeviceProfile,
  ): number {
    let powerW = 0;

    if (profile.deviceClass === "resistor" && comp.pins.length >= 2) {
      if (this._hasFailure(comp.id, "resistor_overload")) return 0;
      const a = this._pinNode(comp.id, comp.pins[0].id);
      const b = this._pinNode(comp.id, comp.pins[1].id);
      const resistance = Math.max(1e-3, Number(comp.params.resistance ?? 1_000));
      const voltage = this._vAt(x, a) - this._vAt(x, b);
      powerW = voltage * voltage / resistance;
    } else if (profile.deviceClass === "led" && comp.kind === "led") {
      if (comp.params.burnt || this._hasFailure(comp.id, "led_failed")) {
        // The electrical model is an open failure. Do not recompute the intact
        // Shockley law across the resulting full supply voltage and turn that
        // numerical open-circuit voltage into fictitious junction heating.
        return 0;
      }
      const anode = this._pinNode(comp.id, comp.pins[0]?.id ?? "a");
      const cathode = this._pinNode(comp.id, comp.pins[1]?.id ?? "k");
      const voltage = this._vAt(x, anode) - this._vAt(x, cathode);
      const specs = specsForComponent(comp);
      const tempC = this.state.thermalDevices.get(comp.id)?.temperatureC
        ?? this._ambientTempC();
      const vt = thermalVoltage(tempC);
      const vf25 = Number(comp.params.vf ?? specs?.vf ?? 1.8);
      const vf = junctionForwardVoltage(vf25, tempC);
      const emission = Number(comp.params.n ?? N_LED);
      const ratedCurrent = Number(comp.params.iRated ?? specs?.if_max ?? IRATED_LED);
      const rs = ledSeriesResistance(comp, specs, vf25, ratedCurrent);
      const saturation = comp.params.Is !== undefined
        ? saturationCurrentAtTemperature(Number(comp.params.Is), tempC, emission)
        : shockleyIsFromVf(vf, ratedCurrent, emission, vt, rs);
      const vtN = emission * vt;
      const vSat = Math.min(Math.max(40 * vtN, vf + 5 * vtN), 80 * vtN);
      const current = shockleyDiodeCurrent(voltage, saturation, emission, vt, vSat, rs);
      powerW = Math.max(0, voltage * current);
    } else if (profile.deviceClass === "linear-regulator") {
      if (this.state.thermalDevices.get(comp.id)?.thermalShutdown) return 0;
      const k = this.vsrcIdx.get(comp.id);
      if (k !== undefined) {
        const inPin = "in";
        const outPin = "out";
        const refPin = comp.kind === "lm317" ? "adj" : "gnd";
        const vin = this._vAt(x, this._pinNode(comp.id, inPin));
        const vout = this._vAt(x, this._pinNode(comp.id, outPin));
        const vref = this._vAt(x, this._pinNode(comp.id, refPin));
        const deliveredCurrent = Math.abs(x[k] ?? 0);
        const passLoss = Math.max(0, vin - vout) * deliveredCurrent;
        const iqLoss = Math.max(0, vin - vref) * regulatorQuiescentCurrent(comp);
        powerW = passLoss + iqLoss;
      }
    } else if (profile.deviceClass === "analog-ic") {
      const power = this._icPowerInfo(comp, x);
      if (power.powered) {
        powerW = Math.max(0, power.vSupply) * analogIcQuiescentCurrent(comp);
        const outputPins = partFor(comp)?.pin_layout.filter((pin) => pin.function === "analog_out") ?? [];
        for (const [unitIndex, outputPin] of outputPins.entries()) {
          const branchId = `${comp.id}:op${unitIndex}`;
          const k = this.vsrcIdx.get(branchId);
          if (k === undefined) continue;
          const current = x[k] ?? 0;
          const vout = this._vAt(x, this._pinNode(comp.id, outputPin.id));
          powerW += current < 0
            ? (-current) * Math.max(0, power.vcc - vout)
            : current * Math.max(0, vout - power.gnd);
        }
      }
    }

    return Number.isFinite(powerW) ? Math.max(0, powerW) : 0;
  }

  /**
   * Advance exact package thermal states after electrical currents have been
   * reconstructed from this solution. Snapshot ownership makes this one update
   * rollback-safe under full-step/half-step trials and rejected adaptive steps.
   */
  private _updatePackageThermalState(h: number, x: Float64Array): void {
    for (const comp of this._thermalComponents) {
      const thermalProfile = this._thermalProfile(comp);
      const previousThermal = this.state.thermalDevices.get(comp.id);
      if (!thermalProfile || !previousThermal || !comp.catalogUid) continue;
      const dissipatedPowerW = this._thermalDissipationW(comp, x, thermalProfile);
      const stepped = stepThermalDevice(
        thermalProfile,
        previousThermal,
        {
          ambientTemperatureC: this._ambientTempC(),
          dissipatedPowerW,
          dtSeconds: h,
        },
      );
      this.state.thermalDevices.set(comp.id, {
        ...stepped.state,
        catalogUid: comp.catalogUid,
        profileId: thermalProfile.id,
        dissipatedPowerW,
        targetTemperatureC: stepped.targetTemperatureC,
        allowedPowerW: stepped.derating.allowedPowerW,
        withinContinuousLimits: stepped.withinContinuousLimits,
        warnings: [...new Set([...thermalProfile.warnings, ...stepped.warnings])],
      });
    }
  }

  private _updateState(h: number, x: Float64Array): void {
    // Reset the lazy MCU event-driver map (see the field's comment) so the
    // servo/hcsr04 commit handlers rebuild it fresh each pass via
    // ctx.mcuEventDriverForNode — pins may have changed between load()
    // calls, mirroring the _dispDrivers reset in _updateDigitalState.
    this._mcuEventDrivers = null;

    for (let i = 0; i < this._stateUpdateComponents.length; i++) {
      const comp = this._stateUpdateComponents[i]!;
      // Operating-point solves advance no physical time: the h-scaled
      // physical integrators (mechanics, heat, charge, echo timing) hold at
      // their entry values while the electrical companions below them keep
      // settling — the post-solve half of the DC_OP_COMPANION_H hold
      // promise. See DC_OP_PHYSICAL_TIME_HOLD_KINDS for the set's rationale.
      if (this._dcPhysicalTimeHold && DC_OP_PHYSICAL_TIME_HOLD_KINDS.has(comp.kind)) {
        continue;
      }
      // Wave A4: registered kinds commit through their device model at this
      // exact position (after the OP physical-time hold). Every kind the
      // engine ever placed in STATE_UPDATE_KINDS is migrated, so there is
      // no legacy if-chain left below the dispatch; a bucket member without
      // a commitState hook is a no-op here, exactly like falling through
      // the old kind-exclusive chain.
      const stateModel = this._stateUpdateModels[i];
      if (stateModel?.commitState) {
        stateModel.commitState(this._deviceCtx, comp, x, h);
        continue;
      }
    }
  }

  // Build a map from MNA node index to the Arduino component + pin that
  // drives that net.  Used by display decoders to look up which Arduino
  // pin corresponds to a given display-component pin.  Last-writer wins when
  // two Arduino pins share a node — acceptable for v1.
  //
  // `includePico` widens this to also cover raspberry_pi_pico for servo and
  // HC-SR04 cycle-event detection. Defaults false so the existing
  // max7219/hd44780 display-decode call sites (which share the `_dispDrivers`
  // cache below and were never audited against Pico sub-step timing) keep
  // their exact prior uno/nano-only behaviour.
  private _buildArduinoPinDrivers(includePico = false): Map<number, { compId: string; pin: string }> {
    const map = new Map<number, { compId: string; pin: string }>();
    if (!this.circuit) return map;
    for (const comp of this._mcuComponents) {
      const isUnoNano = comp.kind === "arduino_uno" || comp.kind === "arduino_nano";
      const isPico = includePico && comp.kind === "raspberry_pi_pico";
      // The UPduino times only its board oscillator's edges on gpio_20 (OSC jumper fitted); its design's pins
      // report end levels, so they stay sampled like any other undriven-by-events net.
      const isUpduinoOsc = includePico && comp.kind === "upduino" && Number(comp.params.osc_jumper ?? 1) !== 0;
      if (!isUnoNano && !isPico && !isUpduinoOsc) continue;
      const mcu = this.state.arduinos.get(comp.id);
      if (!mcu) continue;
      for (const pinId of isUpduinoOsc ? ["gpio_20"] : mcu.ioPins) {
        const node = this._pinNode(comp.id, pinId);
        if (node >= 0) map.set(node, { compId: comp.id, pin: pinId });
      }
    }
    return map;
  }

  // Given a display component and a list of its protocol pin names, collect
  // the ordered sub-step PinEvents contributed by the single Arduino that
  // drives all those pins.  If the pins span multiple Arduinos (multi-master),
  // or no Arduino drives any of them, returns an empty event list so callers
  // can fall back to sampled-level decoding.  The events are consumed once
  // per MCU step: they are handed out only while _mcuEdgesPending says the
  // driving advance's replay is still owed (see the flags' comments above).
  private _mergedDisplayEvents(
    comp: SimComponent,
    pinNames: readonly string[],
    drivers: Map<number, { compId: string; pin: string }>,
  ): { arduinoCompId: string | null; events: Array<{ displayPin: string; level: 0 | 1 | null; cycle: number }> } {
    const solved = this._solvedEdgeNodes();
    if (solved.size > 0 && pinNames.some((pin) => solved.has(this._pinNode(comp.id, pin)))) {
      return { arduinoCompId: null, events: [] };
    }
    const arduinoPinToDisplayPin: Record<string, string> = {};
    const driverCompIds = new Set<string>();

    for (const displayPin of pinNames) {
      const node = this._pinNode(comp.id, displayPin);
      if (node < 0) continue;
      const driver = drivers.get(node);
      if (!driver) continue;
      arduinoPinToDisplayPin[driver.pin] = displayPin;
      driverCompIds.add(driver.compId);
    }

    if (driverCompIds.size !== 1) {
      // Zero drivers (no Arduino connected) or multi-master (unsupported v1).
      return { arduinoCompId: null, events: [] };
    }

    const thatCompId = [...driverCompIds][0];
    const mcu = this.state.arduinos.get(thatCompId);
    if (!mcu) return { arduinoCompId: null, events: [] };

    // A display decoder is a per-step MCU-edge consumer exactly like the
    // clocked-IC path's ctx.mcuInputEdges: asking arms the start-level
    // recording (so the next advance arms _mcuEdgesPending), and the merged
    // events are handed out only while that advance's replay is still owed.
    // The first completed digital pass consumes the flag, so the NE555
    // split's re-solves — and every later pass — cannot re-merge one MCU
    // step's events into the decoder twice.
    this._mcuInputEdgesWanted = true;
    if (!this._mcuEdgesPending) return { arduinoCompId: thatCompId, events: [] };

    const mapped = this._owedPinEvents(thatCompId)
      .filter((e: PinEvent) => e.pin in arduinoPinToDisplayPin)
      .map((e: PinEvent) => ({
        displayPin: arduinoPinToDisplayPin[e.pin],
        level: e.level,
        cycle: e.cycle,
      }))
      .sort((a, b) => a.cycle - b.cycle);

    return { arduinoCompId: thatCompId, events: mapped };
  }

  /**
   * Post-solve: update digital element states (DFF edge detection, 555 SR
   * flip-flop) and compute the public `digitalState` map (0/1 per component).
   */
  private _updateDigitalState(h: number, x: Float64Array): void {
    const ds: Record<string, number> = {};
    const disp: Record<string, DisplayInfo> = {};
    // Reset the lazy Arduino-pin-driver map so it is rebuilt fresh each step
    // from the converged topology (pins may have changed between load() calls).
    this._dispDrivers = null;
    // Wave A4: device updateDigital handlers publish into these pass-scoped
    // sinks through ctx.setDigitalState / ctx.setDisplayInfo — the same
    // per-step maps the remaining switch cases write directly.
    this._digitalStateOut = ds;
    this._displayStateOut = disp;
    this._gatesBusy = false;
    // EDGEIC: while an MCU step's edges are owed to a chain of replaying
    // parts, a part may run its update ahead of its turn (the upstream part
    // a downstream replay reads); the run state keeps each to one run.
    this._replayRunState = null;
    if (this._mcuEdgesPending) {
      if (this._replayLinks === undefined) this._replayLinks = this._buildReplayLinks();
      if (this._replayLinks !== null) {
        this._replayRunState = new Uint8Array(this._digitalUpdateComponents.length);
        this._replayPassX = x;
        this._replayPassH = h;
      }
    }
    const runState = this._replayRunState;

    for (let i = 0; i < this._digitalUpdateComponents.length; i++) {
      const comp = this._digitalUpdateComponents[i]!;
      // Wave A4: registered kinds commit digital state through their device
      // model at this component's exact position in the pass — same list,
      // same order — and unmigrated kinds fall through to the switch below.
      const deviceModel = this._digitalUpdateModels[i];
      if (deviceModel?.updateDigital) {
        if (runState !== null) {
          if (runState[i] !== 0) continue;
          const ring = this._replayLinks!.ringOf.get(i);
          if (ring !== undefined) {
            this._runReplayRing(ring);
            continue;
          }
          runState[i] = 1;
          deviceModel.updateDigital(this._deviceCtx, comp, x, h);
          runState[i] = 2;
          continue;
        }
        deviceModel.updateDigital(this._deviceCtx, comp, x, h);
        continue;
      }

      switch (comp.kind) {
        case "clock_gen":
        case "clock": {
          const freq = Math.max(1e-6, Number(comp.params.frequency ?? 1000));
          const duty = Number(comp.params.duty ?? 0.5);
          const vHi  = Number(comp.params.v_high ?? 5);
          const vLo  = Number(comp.params.v_low  ?? 0);
          const delay = Number(comp.params.delay ?? 0);
          const v = clockVoltage(this._waveformSampleTime(h), 1 / freq, duty, vHi, vLo, delay);
          ds[comp.id] = v > (vHi + vLo) / 2 ? 1 : 0;
          break;
        }

        case "pulse_gen":
        case "pulse_source": {
          const v1  = Number(comp.params.v1  ?? 0);
          const v2  = Number(comp.params.v2  ?? 5);
          const td  = Number(comp.params.td  ?? 0);
          const tr  = Number(comp.params.tr  ?? 1e-6);
          const tf  = Number(comp.params.tf  ?? 1e-6);
          const pw  = Number(comp.params.pw  ?? 5e-4);
          const per = Number(comp.params.per ?? 1e-3);
          const v = pulseVoltage(this._waveformSampleTime(h), v1, v2, td, tr, tf, pw, per);
          ds[comp.id] = v > (v1 + v2) / 2 ? 1 : 0;
          break;
        }
      }
    }

    this._digitalStateOut = null;
    this._displayStateOut = null;
    if (runState !== null) {
      this._replayRunState = null;
      this._replayPassX = null;
      this._replayTimelines.clear();
      this._replayMcuOf.clear();
    }
    this.digitalState = ds;
    this._displayState = disp;
    if (!this._gatesBusy && this._gateFlips.size > 0) this._gateFlips.clear();
    // This pass replayed the last MCU step's edges (ctx.mcuInputEdges,
    // ctx.mergedDisplayEvents, ctx.mcuStepPinEvents); a later pass in the
    // same electrical step must not apply them again.
    this._mcuEdgesPending = false;
  }

  /**
   * Post-solve: compute and cache per-component current (pin0 → pin1).
   * The renderer and Inspector read these for LED brightness / probes.
   */
  private _updateElementI(
    h: number,
    x: Float64Array,
    previousMosfetGates: ReadonlyMap<string, { vgs: number; vgd: number }>,
  ): void {
    const out: Record<string, number> = {};
    // Wave A4: device updateCurrent handlers publish through
    // ctx.setElementCurrent, which writes into this pass-scoped sink, and
    // read the pre-commit gate history through ctx.previousMosfetGate.
    this._elementIOut = out;
    this._previousMosfetGates = previousMosfetGates;
    const components = this.circuit!.components;
    for (let i = 0; i < components.length; i++) {
      const comp = components[i]!;
      if (comp.pins.length < 2) continue;

      // Wave A4: registered kinds publish their element current through the
      // device model at this exact position; dispatched components skip the
      // switch (including its default), exactly like their old cases did.
      // The old shared a/b/va/vb/vd preamble lives in the handlers now (each
      // recomputes the same pure reads), and no remaining switch case below
      // reads it — computing it here too would double the _pinNode work for
      // every dispatched component (A4 perf review).
      const deviceModel = this._elementCurrentModels[i];
      if (deviceModel?.updateCurrent) {
        deviceModel.updateCurrent(this._deviceCtx, comp, x, h);
        continue;
      }

      switch (comp.kind) {
        case "arduino_uno":
        case "arduino_nano":
        case "raspberry_pi_pico":
        case "upduino":
        case "microbit": {
          // USB/on-board regulator branch current now includes rail loading
          // from every GPIO drive instead of reporting an impossible zero.
          const k = this.vsrcIdx.get(`${comp.id}:usb`);
          out[comp.id] = k !== undefined ? (x[k] ?? 0) : 0;
          break;
        }
        default:
          out[comp.id] = 0;
      }
    }
    this._elementIOut = null;
    this._previousMosfetGates = null;
    this.elementI = out;
  }

  private _updateFailureStates(h: number, x: Float64Array): void {
    if (!this.circuit) return;
    // Arm the pass-scoped channel-current cache (see the field's comment).
    this._failureChannelCurrents = { value: null };

    for (let i = 0; i < this._failureUpdateComponents.length; i++) {
      const comp = this._failureUpdateComponents[i]!;
      const specs = specsForComponent(comp);
      // Share this resolution with the dispatched handler's
      // ctx.electricalSpecs read (see _failureSpecsComp).
      this._failureSpecsComp = comp;
      this._failureSpecsValue = specs;

      // Wave A4: registered kinds integrate their damage/trip state through
      // the device model. The old kind-gated blocks here were mutually
      // exclusive, so dispatch replaces exactly one of them per component;
      // the generic supply-range/output-sag scan below is NOT part of the
      // hook and still runs afterward for anything with vcc_range specs.
      const deviceModel = this._failureUpdateModels[i];
      if (deviceModel?.updateFailures) {
        deviceModel.updateFailures(this._deviceCtx, comp, x, h);
      }

      if (specs?.vcc_range) {
        const power = this._icPowerInfo(comp, x);
        if (power.powered) {
          const targets = this._drivenOutputTargets(comp, x, power);
          const targetPins = new Set(targets.map((target) => target.pinId));
          for (const target of targets) {
            const pinNode = this._pinNode(comp.id, target.pinId);
            const actual = this._vAt(x, pinNode) - power.gnd;
            const limit = target.high ? power.thresholds.vih : power.thresholds.vil;
            const sagging = target.high ? actual < power.thresholds.vih : actual > power.thresholds.vil;
            const keySag = failureKey("output_sag", comp.id, target.pinId);
            if (sagging) {
              // Output sag is a reversible load-line observation, not invented
              // permanent silicon damage. Finite output resistance already
              // determines the voltage; never mutate that resistance because a
              // logic threshold was missed. A real damage model would need
              // package current/power/thermal ratings and accumulated stress.
              //
              // Debounce single-step switching transients before publishing:
              // failureStress counts consecutive sagging steps under this key.
              // It is snapshotted, so an adaptive-step rollback + retry at the
              // same edge does not double-count. Only sags that outlast the
              // switching edge (>= OUTPUT_SAG_DEBOUNCE_STEPS) surface as a
              // warning; the count is capped so a sustained sag stays published
              // without growing unbounded.
              //
              // The count carries the commanded direction in its sign (HIGH
              // positive, LOW negative), and a flip restarts it at 1. A
              // one-step glitch reads "commanded LOW, pin still HIGH" and then
              // "commanded HIGH, pin still at the glitch's LOW": two sags in
              // opposite directions, not one that persisted.
              const direction = target.high ? 1 : -1;
              const prior = this.state.failureStress.get(keySag) ?? 0;
              const seen = (Math.sign(prior) === direction ? Math.abs(prior) : 0) + 1;
              // On a provable RC pole a sag starts counting only if it can last
              // OUTPUT_SAG_WINDOW. This is its first observation, and it began
              // within this solve: at its end where a commit after the solve
              // flipped the level, at its start where an output enable, a live
              // input or an edit between steps acted within it. `start` bounds
              // the exact capacitor's distance from the asymptote at either
              // instant, so the bound never shortens a real sag; one it rules
              // out is not a sag yet. Trapezoidal mode keeps the count: its
              // capacitor update is not a backward-Euler step, and its history
              // can carry classic's capacitor past the exact one.
              if (seen === 1 && this._integrationMethod === "be") {
                const pole = this._outputSagPole(comp, target.pinId, target.high, power, x, h);
                const now = pole ? actual - pole.vInf : 0;
                const band = pole ? limit - pole.vInf : 0;
                if (
                  pole &&
                  Math.sign(band) === Math.sign(now) &&
                  pole.tau * Math.log((pole.divider * pole.start) / Math.abs(band)) < OUTPUT_SAG_WINDOW
                ) {
                  this.state.failures.delete(keySag);
                  this.state.failureStress.delete(keySag);
                  continue;
                }
              }
              if (seen >= OUTPUT_SAG_DEBOUNCE_STEPS) {
                this.state.failureStress.set(keySag, direction * OUTPUT_SAG_DEBOUNCE_STEPS);
                this.state.failures.set(keySag, {
                  componentId: comp.id,
                  kind: "output_sag",
                  pinId: target.pinId,
                  since: this.simTime + h,
                  value: actual,
                  limit,
                  message:
                    `${comp.id}.${target.pinId} is commanded ${target.high ? "HIGH" : "LOW"} but sits at ${actual.toFixed(2)} V under the present load. The finite-strength output is outside its own package family's ${target.high ? "HIGH" : "LOW"} input-guarantee band; connected receivers may have different requirements.`,
                });
              } else {
                // Still within the debounce window — record progress but do not
                // surface the warning yet.
                this.state.failureStress.set(keySag, direction * seen);
                this.state.failures.delete(keySag);
              }
            } else {
              this.state.failures.delete(keySag);
              this.state.failureStress.delete(keySag);
            }
          }

          const part = partFor(comp);
          for (const pin of part?.pin_layout ?? []) {
            // An open-collector output is a target only while it sinks, so a
            // released one is absent from targetPins and must be swept too, or
            // the sag it latched while sinking stays on it.
            if (
              pin.function !== "output" && pin.function !== "io" &&
              pin.function !== "tri_state" && pin.function !== "open_collector"
            ) continue;
            if (!targetPins.has(pin.id)) {
              const keySag = failureKey("output_sag", comp.id, pin.id);
              this.state.failures.delete(keySag);
              this.state.failureStress.delete(keySag);
            }
          }
        } else {
          this._clearOutputSagWarnings(comp);
        }
      }
    }

    this._failureSpecsComp = null;
    this._failureSpecsValue = undefined;
    this._failureChannelCurrents = null;
  }

  /**
   * The single RC pole a driven output's net relaxes on, when that is provable,
   * else null. It is provable when the driver is in RC_OUTPUT_IC_KINDS, both
   * its supply pins sit on fixed nodes, and every other pin on the net is a
   * capacitor whose far end sits on a fixed node or a high-impedance input of
   * such an IC. Each capacitor is its ESR and C in series with its leakage
   * across both: one capacitor with any ESR, or several with none, is one pole.
   * A resistor, source, second driver or any other part on the net, a capacitor
   * behind a series resistor, or two capacitors with ESR adds a jump, an
   * asymptote or a pole this cannot see, so the answer is null and the step
   * count stands. Params are read afresh, since direct callers may edit them in
   * place between steps. Voltages are from the IC's ground:
   * - vInf: where the pin settles, from R_out's rail and the leakages' far ends;
   * - tau: (ESR + the Thevenin resistance of R_out and the leakages) * C;
   * - divider: the pin's share of the capacitor's distance from vInf;
   * - start: the farthest from vInf the exact capacitor can be when a sag first
   *   seen in this backward-Euler solve begins, at either end of the solve. The
   *   capacitors' own states, stepped back by their branch currents, give where
   *   classic held it at the solve's start, an edit's jump included. A solve
   *   still under the old level only moved it toward that level's asymptote,
   *   and the exact capacitor sits nearer that asymptote than classic's; both
   *   lie within the rails and far ends, which therefore bound the rest.
   */
  private _outputSagPole(
    comp: SimComponent,
    pinId: string,
    high: boolean,
    power: IcPowerInfo,
    x: Float64Array,
    h: number,
  ): { tau: number; vInf: number; divider: number; start: number } | null {
    if (!RC_OUTPUT_IC_KINDS.has(comp.kind)) return null;
    const fixed = this._fixedNodes();
    const fixedPin = (compId: string, pin: string | null): boolean =>
      pin !== null && !this._isOpenPin(compId, pin) && fixed.has(this._pinNode(compId, pin));
    if (!fixedPin(comp.id, power.vccPin) || !fixedPin(comp.id, power.gndPin)) return null;
    const netId = this.getNetIdForPin(comp.id, pinId);
    const net = netId === undefined ? undefined : this.nets.find((candidate) => candidate.id === netId);
    if (!net || this._pinNode(comp.id, pinId) < 0) return null;
    const rOut = power.outputResistance;
    let conductance = 1 / rOut;
    let current = (high ? power.vSupply : 0) / rOut;
    let capacitance = 0;
    let esr = 0;
    let capacitors = 0;
    // Charge-weighted capacitor position at the solve's start.
    let qStart = 0;
    const ends = [0, power.vSupply];
    for (const [otherId, otherPin] of net.pins) {
      if (otherId === comp.id && otherPin === pinId) continue;
      const other = this._componentById.get(otherId);
      if (other?.kind === "capacitor" && other.pins.length === 2) {
        const near = otherPin === other.pins[0]!.id ? 1 : -1;
        const far = near === 1 ? other.pins[1]!.id : other.pins[0]!.id;
        if (!fixedPin(otherId, far)) return null;
        const farV = this._vAt(x, this._pinNode(otherId, far)) - power.gnd;
        const c = Math.max(1e-15, Number(other.params.capacitance ?? 1e-6));
        const leakage = parallelLossResistance(modelParam(other, "leakageResistance", 0));
        if (Number.isFinite(leakage)) {
          conductance += 1 / leakage;
          current += farV / leakage;
        }
        // The internal voltage runs pin a to pin b; this solve advanced it by
        // h/C times the series current, its terminal current less the leakage's.
        const terminal = near * (this._vAt(x, this._pinNode(comp.id, pinId)) - power.gnd - farV);
        const series = (this.state.capCurrents.get(otherId) ?? 0) - parallelLossCurrent(terminal, leakage);
        const internal = this.state.caps.get(otherId) ?? 0;
        qStart += c * (farV + near * (internal - (h / c) * series));
        capacitance += c;
        esr = Math.max(esr, seriesLossResistance(modelParam(other, "esr", 0)));
        capacitors++;
        ends.push(farV);
        continue;
      }
      const fn = other ? partFor(other)?.pin_layout.find((p) => p.id === otherPin)?.function : undefined;
      if (!other || !RC_OUTPUT_IC_KINDS.has(other.kind) || !fn || !HIGH_Z_INPUT_FUNCTIONS.has(fn)) return null;
    }
    if (capacitors === 0 || (capacitors > 1 && esr > 0)) return null;
    const rTh = 1 / conductance;
    const vInf = current / conductance;
    let start = Math.abs(qStart / capacitance - vInf);
    for (const end of ends) start = Math.max(start, Math.abs(end - vInf));
    return { tau: (esr + rTh) * capacitance, vInf, divider: rTh / (rTh + esr), start };
  }

  /** Ground and every node an ideal voltage source chain pins to it. */
  private _fixedNodes(): Set<number> {
    if (this._fixedNodeSet) return this._fixedNodeSet;
    const fixed = new Set<number>([-1]);
    const sources = (this.circuit?.components ?? []).filter((c) =>
      c.kind === "voltage_source" && c.pins.length === 2 && this.vsrcIdx.has(c.id) &&
      !this._isOpenPin(c.id, c.pins[0]!.id) && !this._isOpenPin(c.id, c.pins[1]!.id),
    );
    for (let grew = true; grew;) {
      grew = false;
      for (const source of sources) {
        const a = this._pinNode(source.id, source.pins[0]!.id);
        const b = this._pinNode(source.id, source.pins[1]!.id);
        if (fixed.has(a) !== fixed.has(b)) {
          fixed.add(fixed.has(a) ? b : a);
          grew = true;
        }
      }
    }
    this._fixedNodeSet = fixed;
    return fixed;
  }

  private _clearOutputSagWarnings(comp: SimComponent): void {
    for (const pin of comp.pins) {
      const key = failureKey("output_sag", comp.id, pin.id);
      this.state.failures.delete(key);
      this.state.failureStress.delete(key);
    }
  }

  private _drivenOutputTargets(
    comp: SimComponent,
    x: Float64Array,
    power: IcPowerInfo,
  ): Array<{ pinId: string; high: boolean }> {
    if (!power.powered) return [];

    switch (comp.kind) {
      case "ne555": {
        const { outHigh } = this.state.ne555s.get(comp.id) ?? { outHigh: true };
        return [{ pinId: "3", high: outHigh }];
      }
      case "74ls00":
      case "74ls04":
      case "74ls08":
      case "74ls32":
      case "74ls86":
      case "74ls157":
      case "74ls153":
      case "74ls283":
      case "74ls245":
      case "74hc14":
      case "74hc138":
      case "74ls02":
      case "74hc00":
      case "74hc02":
      case "74hc04":
      case "74hc08":
      case "74hc32":
      case "74hc86":
      case "74hc283": {
        return Object.entries(this._combinationalOutputs(comp, x, power))
          .filter(([pinId]) => !this._freeRunningGates?.outputs.has(outputKey(comp.id, pinId)))
          .map(([pinId, level]) => ({ pinId, high: this._delayedOutputLevel(comp, pinId, level) }));
      }
      case "74ls47": {
        // Open-collector outputs operate in electrical convention (true=HIGH=released,
        // false=LOW=sinking). Report only the SINKING outputs for output-sag tracking:
        // filter to entries whose delayed level is LOW (false = transistor on).
        return Object.entries(this._combinationalOutputs(comp, x, power))
          .filter(([pinId, level]) => !this._delayedOutputLevel(comp, pinId, level))
          .map(([pinId]) => ({ pinId, high: false }));
      }
      case "lm393": {
        // Open-collector outputs: report only the sinking (LOW) outputs for sag
        // tracking.  A released output is hi-Z — the pull-up determines the voltage,
        // not the LM393 driver, so it cannot sag in the output-driver sense.
        const stLm393 = this.state.icState.get(comp.id) ?? defaultIcState("lm393");
        const targets: Array<{ pinId: string; high: boolean }> = [];
        if (stLm393.out1 === 0) targets.push({ pinId: "1", high: false });
        if (stLm393.out2 === 0) targets.push({ pinId: "7", high: false });
        return targets;
      }
      case "74ls161": {
        const st = this.state.icState.get(comp.id) ?? defaultIcState("74ls161");
        const count = st.count ?? 0;
        const entHigh = this._logicHigh(comp, "ent", x, power);
        return [
          { pinId: "qa", high: (count & 1) !== 0 },
          { pinId: "qb", high: (count & 2) !== 0 },
          { pinId: "qc", high: (count & 4) !== 0 },
          { pinId: "qd", high: (count & 8) !== 0 },
          { pinId: "rco", high: count === 15 && entHigh },
        ];
      }
      case "74ls173": {
        const mHigh = this._logicHigh(comp, "m", x, power);
        const nHigh = this._logicHigh(comp, "n", x, power);
        if (mHigh || nHigh) return [];
        const st = this.state.icState.get(comp.id) ?? defaultIcState("74ls173");
        return [1, 2, 3, 4].map((n) => ({ pinId: `q${n}`, high: (st[`q${n}`] ?? 0) === 1 }));
      }
      case "74ls189": {
        const csLow = !this._logicHigh(comp, "/cs", x, power);
        const weHigh = this._logicHigh(comp, "/we", x, power);
        if (!csLow || !weHigh) return [];
        const st = this.state.icState.get(comp.id) ?? defaultIcState("74ls189");
        const data = st[`mem${this._readAddr4(comp, x, power)}`] ?? 0xf;
        return [0, 1, 2, 3].map((bit) => ({ pinId: `/o${bit + 1}`, high: ((data >> bit) & 1) === 0 }));
      }
      case "74hc595": {
        if (this._logicHigh(comp, "/oe", x, power)) return [];
        const latch = this.state.icState.get(comp.id)?.latch ?? 0;
        return ["qa", "qb", "qc", "qd", "qe", "qf", "qg", "qh"].map((pinId, bit) => ({
          pinId,
          high: ((latch >> bit) & 1) === 1,
        }));
      }
      case "74hc165": {
        const shift = this.state.icState.get(comp.id)?.shift ?? 0;
        const q7 = ((shift >> 7) & 1) === 1;
        return [{ pinId: "q7", high: q7 }, { pinId: "/q7", high: !q7 }];
      }
      // W2.2 sequential ICs
      case "74hc74": {
        const st = this.state.icState.get(comp.id) ?? defaultIcState("74hc74");
        const q1  = (st.q1  ?? 0) >= 0.5;
        const q1n = (st.q1n ?? 1) >= 0.5;
        const q2  = (st.q2  ?? 0) >= 0.5;
        const q2n = (st.q2n ?? 1) >= 0.5;
        return [
          { pinId: "q1",   high: q1  },
          { pinId: "q1_n", high: q1n },
          { pinId: "q2",   high: q2  },
          { pinId: "q2_n", high: q2n },
        ];
      }
      case "cd4017": {
        const count = this.state.icState.get(comp.id)?.count ?? 0;
        const targets: Array<{ pinId: string; high: boolean }> = [];
        for (let i = 0; i <= 9; i++) {
          targets.push({ pinId: `q${i}`, high: count === i });
        }
        targets.push({ pinId: "co", high: count < 5 });
        return targets;
      }
      case "cd4511": {
        const st = this.state.icState.get(comp.id) ?? defaultIcState("cd4511");
        const ltLow = !this._logicHighH(comp, "lt_n", x, power);
        const blLow = !this._logicHighH(comp, "bl_n", x, power);
        const segs = evalCD4511(st.latchedBcd ?? 0, ltLow, blLow);
        return Object.entries(segs).map(([pinId, high]) => ({ pinId, high }));
      }
      case "cd4060": {
        const st = this.state.icState.get(comp.id) ?? defaultIcState("cd4060");
        const resetHigh = this._logicHigh(comp, "reset", x, power);
        const count = resetHigh ? 0 : (st.count ?? 0);
        const targets: Array<{ pinId: string; high: boolean }> = [];
        // Only pinned stages — Q1-Q3 and Q11 are internal (no output pin)
        for (const [pinId, stage] of [
          ["q4", 4], ["q5", 5], ["q6", 6], ["q7", 7],
          ["q8", 8], ["q9", 9], ["q10", 10],
          ["q12", 12], ["q13", 13], ["q14", 14],
        ] as [string, number][]) {
          targets.push({ pinId, high: ((count >> (stage - 1)) & 1) === 1 });
        }
        // Always stamp inv outputs — both LOW during reset, non-floating on release.
        // inv1Out drives rtc (pin 10); inv2Out drives ctc (pin 9).
        targets.push({ pinId: "rtc", high: (st.inv1Out ?? 0) >= 0.5 });
        targets.push({ pinId: "ctc", high: (st.inv2Out ?? 0) >= 0.5 });
        return targets;
      }
      case "28c16":
      case "28c256": {
        const st = this.state.eeproms.get(comp.id);
        if (!st) return [];
        const oeLow = !this._logicHigh(comp, "/oe", x, power);
        const ceLow = !this._logicHigh(comp, "/ce", x, power);
        if (!oeLow || !ceLow) return [];
        const addrBits = comp.kind === "28c16" ? 11 : 15;
        let addr = 0;
        for (let i = 0; i < addrBits; i++) {
          if (this._logicHigh(comp, `a${i}`, x, power)) addr |= (1 << i);
        }
        const byte = st.bytes[addr] ?? 0xff;
        return Array.from({ length: 8 }, (_, bit) => ({
          pinId: `io${bit}`,
          high: ((byte >> bit) & 1) === 1,
        }));
      }
      // W6.2 — ULN2003/2803: report sinking outputs (low level) for sag monitoring.
      // Open-collector outputs that are actively sinking are the only driver side;
      // released (hi-Z) outputs cannot sag — the pull-up determines the voltage.
      case "uln2003":
      case "uln2803": {
        const channels_D = comp.kind === "uln2003" ? 7 : 8;
        const stUlnD = this.state.icState.get(comp.id) ?? defaultIcState(comp.kind);
        const targets: Array<{ pinId: string; high: boolean }> = [];
        for (let ch = 1; ch <= channels_D; ch++) {
          const committedInD = stUlnD[`in${ch}`] as number;
          // Sinking: report as LOW output (for output-sag monitoring).
          if (!Number.isNaN(committedInD) && committedInD >= 0.5) {
            targets.push({ pinId: `out${ch}`, high: false });
          }
        }
        return targets;
      }
      // W6.3 — L293D / TB6612: report driven output pins for output-sag monitoring.
      // Both HIGH (sourcing from VM) and LOW (sinking to GND) outputs are reported;
      // only HIZ outputs are excluded (they cannot sag since they are not driven).
      case "l293d": {
        const stL293D = this.state.icState.get(comp.id) ?? defaultIcState("l293d");
        const targets293: Array<{ pinId: string; high: boolean }> = [];
        const l293dOuts = [
          { pinId: "out1", state: stL293D.out1 as number },
          { pinId: "out2", state: stL293D.out2 as number },
          { pinId: "out3", state: stL293D.out3 as number },
          { pinId: "out4", state: stL293D.out4 as number },
        ];
        for (const { pinId, state } of l293dOuts) {
          if (state === 1) targets293.push({ pinId, high: true });
          else if (state === 0) targets293.push({ pinId, high: false });
          // HIZ (-1): not driven, skip.
        }
        return targets293;
      }
      case "tb6612": {
        const stTb6D = this.state.icState.get(comp.id) ?? defaultIcState("tb6612");
        const targetsTb: Array<{ pinId: string; high: boolean }> = [];
        const tb6Outs = [
          { pinId: "ao1", state: stTb6D.ao1 as number },
          { pinId: "ao2", state: stTb6D.ao2 as number },
          { pinId: "bo1", state: stTb6D.bo1 as number },
          { pinId: "bo2", state: stTb6D.bo2 as number },
        ];
        for (const { pinId, state } of tb6Outs) {
          if (state === 1) targetsTb.push({ pinId, high: true });
          else if (state === 0) targetsTb.push({ pinId, high: false });
        }
        return targetsTb;
      }
      default:
        return [];
    }
  }

  /**
   * After analog solve converges: read each Arduino input pin's net voltage
   * and push it back into the MCU so the next step sees correct PINX registers.
   */
  private _sampleArduinoInputs(record: StepRecord<StateSnapshot>): void {
    if (!this.circuit) return;
    for (const comp of this._mcuComponents) {
      const mcu = this.state.arduinos.get(comp.id);
      if (!mcu) continue;
      if (!this._mcuPowered(comp)) continue;
      const sync = this._pinSyncs.get(comp.id);
      const moving = sync?.intervalSolved(record.before, record.h) ?? null;
      // An input of wiring the program follows starts the step where the interval did, not where it ends.
      const levels = moving === null ? null : new Map(moving.digital);
      const volts = moving === null ? null : new Map(moving.analog);
      const shadowed = this._shadowedPins(comp.id, mcu);
      this._visitBoardPins(comp, mcu.ioPins, mcu.analogPins, (pinId, end) => {
        const drive = mcu.pinDriveState(pinId);
        if (drive === "out-high" || drive === "out-low" || shadowed?.has(pinId)) return;
        mcu.setInputBit(pinId, levels?.get(pinId) ?? end);
      }, (pinId, v, vcc) => {
        // ADC sampling: push real net voltages into the AVRADC channels so analogRead()
        // returns a true 10-bit value, not the binary threshold from the digital path above.
        mcu.setAnalogVolts(pinId, volts?.get(pinId) ?? v, vcc);
      });
    }
  }

  /**
   * The pins whose level a readback shadow gives the core as its step begins (H11). The net is one replay behind it, so
   * sampling that as well would put two edges on the pin that the part never made.
   */
  private _shadowedPins(mcuId: string, mcu: MicrocontrollerCore): ReadonlySet<string> | null {
    const candidates = this._readbackCandidatesFor(mcuId);
    if (candidates === null || mcu.setStepWriteObserver === undefined) return null;
    const x = this._lastX ?? new Float64Array(this.mna?.size ?? 0);
    const powered = candidates.filter(({ comp }) => this._icPowerInfo(comp, x).powered);
    return new Set(powered.flatMap(({ outputs }) => outputs.map(({ mcuPin }) => mcuPin)));
  }

  /** What a board's wired pins read at the last solve: logic levels, and volts for its ADC. */
  private _readBoardPins(comp: SimComponent, digitalPins: readonly string[], analogPins: readonly string[]): PinReadings {
    const digital: Array<readonly [string, 0 | 1]> = [];
    const analog: Array<readonly [string, number]> = [];
    const vcc = this._visitBoardPins(comp, digitalPins, analogPins, (pin, level) => void digital.push([pin, level]), (pin, v) => void analog.push([pin, v]));
    return { digital, analog, vcc };
  }

  /** Calls back with each wired pin's level or volts, against the board's own GND, and returns its supply. */
  private _visitBoardPins(
    comp: SimComponent,
    digitalPins: readonly string[],
    analogPins: readonly string[],
    digital: (pin: string, level: 0 | 1) => void,
    analog: (pin: string, volts: number, vcc: number) => void,
  ): number {
    const isPico = isUsb3v3BoardKind(comp.kind);
    const supplyPin = isPico ? "3v3" : "5v";
    const gnd = this._netVoltageForPin(comp.id, "gnd");
    const vcc = Math.max(0, this._netVoltageForPin(comp.id, supplyPin) - gnd) || Number(comp.params.vcc ?? (isPico ? 3.3 : 5));
    const vth = vcc * 0.6; // ~0.6·Vcc logic threshold (3 V @ 5 V, 1.98 V @ 3.3 V)
    for (const pinId of digitalPins) {
      const netId = this._netIdForPin(comp.id, pinId);
      if (netId) digital(pinId, (this.netV[netId] ?? 0) - gnd >= vth ? 1 : 0);
    }
    // Uno-kind boards skip A6/A7 because PC6/PC7 aren't bonded out on that footprint.
    const isUno = comp.kind === "arduino_uno";
    for (const pinId of analogPins) {
      if (isUno && (pinId === "a6" || pinId === "a7")) continue;
      const netId = this._netIdForPin(comp.id, pinId);
      if (netId) analog(pinId, (this.netV[netId] ?? 0) - gnd, vcc);
    }
    return vcc;
  }
}

function latin1(bytes: Uint8Array): string {
  let s = "";
  // Chunked so a large burst never exceeds the engine's argument-count limit for apply.
  for (let i = 0; i < bytes.length; i += 4096) s += String.fromCharCode.apply(null, Array.from(bytes.subarray(i, i + 4096)));
  return s;
}
