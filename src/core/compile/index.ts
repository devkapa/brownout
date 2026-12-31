/**
 * Compiles a SimCircuit into the core's "Program format, version 2"
 * (format.ts, core/README.md). This is the TS front end's half of the
 * division of labour described in core/README.md: net building, per-pin
 * open-flag/hash computation and parameter resolution live here so the Rust
 * side never has to know what a SimCircuit is, and node ids are exactly
 * buildNets' so classic and core agree on which physical net is which.
 *
 * v2 adds two things beyond W0's program: the option block (integration
 * method, ambient temperature, and the test-only exactness switches) and the
 * readout slot tables. "Keys are built in TS; Rust publishes numbers"
 * (core/README.md, "Readouts") — `SlotAllocator` below is the machinery a
 * kind's compiler case uses to claim a digital or channel slot. W1c's 11
 * combinational ICs are the first to claim a digital slot (one per
 * output-capable pin — see this file's IC dispatch case, and compile/ics.ts);
 * W1e's `rgb_led`/`bicolor_led`/`seg7_cc`/`seg7_ca` are the first to claim a
 * channel slot (compile/leds.ts), consecutively per component, in the same
 * allocation order. The machinery itself is exercised directly by
 * compile.test.ts's synthetic slot-table tests.
 */

import type { Net } from "../../sim/engine/graph.js";
import type { SimCircuit } from "../../sim/engine/sim-engine.js";
import { CORE_OPTION_KEYS, ProgramWriter, type ProgramDeviceInput, type ProgramOption } from "../format.js";
import { CORE_BENCH_PSU_PARAM, CORE_IMPLEMENTED_KINDS, CORE_KIND_CODES, CORE_RECORD_SHAPES } from "../kinds.js";
import {
  buildCoreNodes,
  buildPinRecord,
  computeOpenPinKeys,
  corePinKey,
  deadBandHashPrefix,
  type CoreNodeBuild,
} from "./topology.js";
import {
  compileCapacitor,
  compileDipSwitch,
  compileAudio,
  compileFuse,
  compilePtcFuse,
  compileSpdtSwitch,
  compileSwitchOrPushButton,
  PASSIVE_LIVE_PARAM_SPECS,
  type LiveParamSpec,
} from "./passives.js";
import { compileCombinationalIc } from "./ics.js";
import { compileRegisterIc } from "./registers.js";
import { compileMemoryIc } from "./memories.js";
import { compileBreakdownDiode, compileDiode } from "./diodes.js";
import { compileLm393, compileTl431 } from "./comparators.js";
import { compileBjt, compileMos } from "./transistors.js";
import { compileOpAmp } from "./opamps.js";
import { compileRegulator } from "./regulators.js";
import { compileDcdc } from "./dcdc.js";
import { compileAnalogSwitch, compileJfet, compileOpto, compileThyristor } from "./w3f.js";
import { compileBicolorLed, compileLed, compileRgbLed, compileSeg7 } from "./leds.js";
import { compileNe555 } from "./ne555.js";
import { BOARD_KINDS, MCU_BOARD_KINDS, compileBmp280Kind, compileBoardKind, compileDhtKind, compilePicoKind, compileHd44780Kind, compileMax7219Kind, compileServoKind, compileSsd1306Kind } from "./boards.js";
import type { KindCompileContext } from "./seam.js";
import { compileVariableKind, VARIABLE_LIVE_PARAM_SPECS } from "./variable.js";
import { compileMagneticsKind, MAGNETICS_LIVE_PARAM_SPECS } from "./magnetics.js";
import { compileSignalGenKind, SIGNAL_GEN_LIVE_PARAM_SPECS } from "./sources_w1h.js";
import { compileShiftIc, SHIFT_LIVE_PARAM_SPECS } from "./shift.js";
import { compileCounterIc, COUNTERS_LIVE_PARAM_SPECS } from "./counters.js";
import { compileDecoderIc, DECODER_LIVE_PARAM_SPECS } from "./decoder.js";
import { compileSlowRecords, slowPhysicsDeclines } from "./thermal.js";
import { snapLoopDecline } from "./snap-loops.js";
import type { ThermalDeviceProfile } from "../../sim/thermal-physics.js";
import {
  compileBatteryPack,
  compileBenchPsu,
  compileClock,
  compilePulseSource,
  duplicateComponentIds,
  findSectionAnchors,
  noSupplyReturnIds,
  withNoReturnSupplies,
  unknownComponentIds,
  type CompiledBatteryInfo,
} from "./sources.js";

export { buildCoreNodes, corePinKey } from "./topology.js";
export type { CoreNodeBuild } from "./topology.js";
export type { LiveParamSpec } from "./passives.js";
export type { CompiledBatteryInfo, SectionAnchor } from "./sources.js";

/**
 * Every kind's live-param spec (owner decision 1, `bo_engine_set_params`),
 * aggregated across the compiler's per-kind-family modules — the same
 * "index.ts aggregates, a per-kind-family module owns the actual logic"
 * split this file already uses for `compileCircuit`'s switch statement
 * itself. `CoreEngine.setParams` (engine.ts) is the only consumer: it maps a
 * caller's `(componentId, paramName)` to `(deviceIndex, paramIndex)` through
 * `compiled.devices[i].kind` -> this map -> `paramNames.indexOf`, then
 * gates the result against `CORE_RECORD_SHAPES.get(kindCode).liveParams`
 * before calling `resolveLiveValue`. Grows per sub-wave, alongside
 * `CORE_RECORD_SHAPES`/`CORE_IMPLEMENTED_KINDS` (kinds.ts) and whichever
 * compile/*.ts module a later kind's live params live in.
 */
export const LIVE_PARAM_SPECS: ReadonlyMap<string, LiveParamSpec> = new Map([
  ...PASSIVE_LIVE_PARAM_SPECS,
  // W2c, live V (ruling R57 D12 (a)): a set is a source edge in Rust. As the
  // compile case resolves it (`Number(params.voltage ?? 5)`); a non-finite
  // value is refused by setParams' finite check.
  ["voltage_source", { paramNames: ["voltage"], resolveLiveValue: (_paramName, rawValue) => Number((rawValue as number | string | undefined) ?? 5) }],
  // W1h: one map per item module (compile/seam.ts), empty until its item lands.
  ...VARIABLE_LIVE_PARAM_SPECS,
  ...MAGNETICS_LIVE_PARAM_SPECS,
  ...SIGNAL_GEN_LIVE_PARAM_SPECS,
  ...SHIFT_LIVE_PARAM_SPECS,
  ...COUNTERS_LIVE_PARAM_SPECS,
  ...DECODER_LIVE_PARAM_SPECS,
]);

// ─── Readout slot tables ────────────────────────────────────────────────────

/** A `digitalState` key, e.g. `u1/qa`, or a bare `u1` for a counter value (spec §10.9, core/README.md's "Readouts"). */
export type DigitalSlotKey = string;

/** `(componentId, channel)` — one `getElementChannelI()` entry (core/README.md's "Readouts"). */
export type ChannelSlotKey = readonly [componentId: string, channel: number];

/**
 * Assigns sequential slot indices to whatever a kind's compiler case gives
 * it, in allocation order — the exact machinery `compileCircuit` needs to
 * turn "kind X's compiler case wants a digital/channel slot for key K" into
 * the slot index that goes into the kind's blob (core/README.md: "Where a
 * kind publishes digital or channel readouts, its blob starts with the
 * index of its first slot of each kind it uses").
 *
 * Generic over the slot's key type so ONE class serves both the digital
 * table (`DigitalSlotKey`, a string) and the channel table (`ChannelSlotKey`,
 * a tuple) — the allocation logic itself (sequential indices, nothing more)
 * does not care which.
 */
export class SlotAllocator<T> {
  private readonly items: T[] = [];

  /** Claims the next slot for `value`, returning its index. */
  allocate(value: T): number {
    const index = this.items.length;
    this.items.push(value);
    return index;
  }

  get count(): number {
    return this.items.length;
  }

  /** The finished slot table, index === slot number. */
  get table(): readonly T[] {
    return this.items;
  }
}

// ─── Compile options (core/README.md's Options table) ──────────────────────

/**
 * Caller-supplied compile options. `ambientC` is deliberately NOT here: the
 * contract's `AMBIENT_C` is a fact about the circuit
 * (`circuit.environment?.temperatureC`, classic's own `_ambientTempC`
 * default source), not a caller preference, so `compileCircuit` always
 * derives it from `circuit` itself.
 */
export interface CompileOptions {
  /** `INTEGRATION` (default `"be"`, classic's own default — sim-engine.ts's `_integrationMethod`). */
  integrationMethod?: "be" | "trap";
  /** `NO_SOLUTION_CACHE` — an exactness switch; harness/tests only. */
  noSolutionCache?: boolean;
  /** `NO_RAIL_SHORTCUT` — an exactness switch; harness/tests only. */
  noRailShortcut?: boolean;
  /** `FORCE_STEPPED` — tests only (core/README.md's Options table). */
  forceStepped?: boolean;
  /**
   * `START_TIME` (default `0`) — the absolute time this program starts at,
   * core/README.md's Options table key 7: "classic keeps absolute simTime
   * across a reload, and time-dependent behaviour keys on it". `CoreEngine`
   * always supplies this itself on every `load()` (engine.ts), set to its own
   * carried-over facade clock, so Rust's internal clock is absolute and never
   * needs a TS-side offset layered back on top of it. A caller compiling
   * directly (tests, tooling) can still set it, but a normal host adapter
   * never needs to.
   */
  startTimeS?: number;
  /**
   * `AVR_RUNNING` (option key 8, tests only, AVRLEAD): every AVR board this
   * load powers up is already past its start-up from reset, its cycle 0 at
   * the load, as test/helpers/avr-running-engine.ts leaves a classic board.
   * A reset still waits the start-up out. Written only when on.
   */
  avrRunning?: boolean;
  /**
   * W2c: EEPROM images by component id that replace the authored `contents`
   * as the ROM blob: what a carrying reload hands on (src/core/carry.ts,
   * `eepromCarryImages`). An image of the wrong size is ignored.
   */
  eepromImages?: ReadonlyMap<string, Uint8Array>;
  /**
   * W4AVR-42: the classic step `h` this run mirrors, seconds (default `1e-4`, classic's default step). A servo's
   * shaft snaps a move from rest that one classic step at this `h` would finish, so it never switches the moving load
   * for it, as classic does not (core/src/mcu/avr/servo.rs `settle`). Not finite and > 0: the default.
   */
  stepS?: number;
}

/** W4AVR-42: `CompileOptions.stepS`'s default, classic's default step. */
export const DEFAULT_STEP_S = 1e-4;

/** Classic's own ambient default (`sim-engine.ts`'s `NOMINAL_TEMP_C`), used when `circuit.environment?.temperatureC` is absent (or non-finite — see compileCircuit's own check, which reports that case as `malformed:circuit:non-finite-ambient` rather than letting `ProgramWriter` throw). */
const AMBIENT_DEFAULT_C = 25;

function buildOptionPairs(ambientC: number, options: CompileOptions): ProgramOption[] {
  const pairs: ProgramOption[] = [];
  pairs.push([CORE_OPTION_KEYS.INTEGRATION, options.integrationMethod === "trap" ? 1 : 0]);
  if (options.noSolutionCache) pairs.push([CORE_OPTION_KEYS.NO_SOLUTION_CACHE, 1]);
  if (options.noRailShortcut) pairs.push([CORE_OPTION_KEYS.NO_RAIL_SHORTCUT, 1]);
  if (options.forceStepped) pairs.push([CORE_OPTION_KEYS.FORCE_STEPPED, 1]);
  if (options.avrRunning) pairs.push([CORE_OPTION_KEYS.AVR_RUNNING, 1]);
  pairs.push([CORE_OPTION_KEYS.AMBIENT_C, ambientC]);
  // Unlike the boolean switches above (omitted when off), START_TIME is
  // ALWAYS written, on every program: it's the load-time seed for Rust's own
  // clock (core/README.md, Options key 7), not an opt-in exactness switch, so
  // every load — including the very first, at time 0 — states it explicitly.
  pairs.push([CORE_OPTION_KEYS.START_TIME, options.startTimeS ?? 0]);
  return pairs;
}

// ─── compileCircuit ─────────────────────────────────────────────────────────

/**
 * One device record as the facade names it. `pinIds` is the record's pin
 * ids in pin-record order (for an IC, `vcc` and `gnd` first), so a
 * `bo_engine_records` record's `pin` index names classic's `pinId`
 * (core/README.md, Readouts, W1g). It is absent on the synthetic records,
 * which have no pins, and on a record with a by-id pin the component does not
 * declare, which no record ever names.
 */
export interface CompiledDevice {
  readonly componentId: string;
  readonly kind: string;
  readonly pinIds?: readonly string[];
  /** A `resistor` record an MCU board's supply adds (compile/boards.ts): its ohms. Classic rates none of them, so its
   *  rating record (every resistor needs one once any is present) never trips. */
  readonly boardResistorR?: number;
  /** On an NE555's two ladder records (compile/ne555.ts), whose ids name no component: the 555's index. */
  readonly ownerIndex?: number;
  /** An MCU board's record that is not its USB `voltage_source`: classic's board `elementI` is that source's branch
   *  current alone, so readout.ts leaves these records out of the board's sum. */
  readonly boardNonUsbRecord?: true;
  /** W4AVR-30: a DHT's DATA-VCC pull-up record, which its elementI leaves out (readout.ts). */
  readonly dhtPullUp?: true;
  /** The Uno's polyfuse F1 (compile/boards.ts), compiled with USB on or off: carry.ts moves its record by this
   *  identity when a usb_power toggle changes the board's record count (W4AVR-27). */
  readonly boardPtcFuse?: true;
}

/** A component with a code 91 record: what `getThermalState` composes classic's readout from. */
export interface CompiledThermalDevice {
  readonly profile: ThermalDeviceProfile;
  readonly catalogUid: string;
}

export interface CompiledCircuit {
  program: Float64Array;
  /** Exactly `buildNets(circuit)` — same ids, same order as the classic engine's `nets`. */
  nets: Net[];
  nodeOfNet: ReadonlyMap<string, number>;
  /** `null` for the synthetic datum when there is no "gnd" net. */
  netIdOfNode: readonly (string | null)[];
  /** Key `${componentId}\u0000${pinId}`. */
  pinNode: ReadonlyMap<string, number>;
  /**
   * One entry per device record, in record order: the components in circuit
   * order (skipping `ground`; an `ne555` is followed by its ladder's two
   * resistors), then one `section_anchor` entry per isolated section, then the
   * W1g `rating` and `thermal` records. None of those is a component, so each
   * takes a synthetic `componentId` (`ne555_ladder:<k>:<id>`, `section_anchor:<node>`,
   * `rating:<device>`, `thermal:<device>`, `device` the rated or heated
   * record's index), which no id-keyed lookup (`setParams`, `elementI`, the
   * device state) can mistake for the component that owns it; none gets an
   * `elementI` key (core/README.md, "Section anchor record", "Reader rules for
   * codes 90 and 91").
   */
  devices: ReadonlyArray<CompiledDevice>;
  /** Per `battery_pack` component id: the statics `getBatteryState` adds to the device state (core/README.md, "Readouts"). */
  batteries: ReadonlyMap<string, CompiledBatteryInfo>;
  /**
   * Per `bench_psu` component id: its record's `iLimit`, 0 for an ideal
   * source. It decides which device-state layout `getIcState` expects back
   * (core/README.md, `bo_engine_device_state`: one value, `reg`, when `> 0`;
   * none otherwise), so the facade reads the value Rust was given rather than
   * re-deriving it from the circuit.
   */
  benchPsuLimits: ReadonlyMap<string, number>;
  /** Per component id with a code 91 record, in record order: its profile and `catalogUid` (core/README.md, Readouts, `getThermalState`). */
  thermalDevices: ReadonlyMap<string, CompiledThermalDevice>;
  /** `AMBIENT_C`, the option this program was written with. */
  ambientC: number;
  /** Digital slot `i` -> `digitalState` key. Empty unless the circuit contains a kind that claims one — W1c's combinational ICs are the first (compile/ics.ts). */
  digitalSlots: readonly DigitalSlotKey[];
  /** Channel slot `j` -> `(componentId, channel)`. Empty until a compiled kind claims one (none through W1c). */
  channelSlots: readonly ChannelSlotKey[];
  /**
   * The `getElementI()` key set, in component order, by classic's
   * `_updateElementI` rule (spec §10.5): every component with at least two
   * pins, whether or not its kind has a current model (classic defaults it
   * to 0). A circuit whose only node is the datum gives an empty set, because
   * classic's MNA then has no rows and its `_solve` publishes `elementI = {}`.
   * A circuit like that can hold no ideal source for the core, which rejects
   * a shorted source as unsupported topology.
   */
  elementIKeys: readonly string[];
}

/**
 * Classic `_updateElementI`'s key set (spec §10.5): every component with at
 * least two pins, or none at all when the only node is the datum (classic's
 * MNA then has no rows and publishes `elementI = {}`). Exported so tests can
 * pin it against a real classic load on circuits the core cannot compile.
 */
export function classicElementIKeys(circuit: SimCircuit, nodeCount: number): string[] {
  if (nodeCount === 1) return [];
  return circuit.components.filter((component) => component.pins.length >= 2).map((component) => component.id);
}

type SimComponent = SimCircuit["components"][number];

/**
 * The pin ids of one compiled record, in pin-record order, read back through
 * the record's `deadHash`, a pure function of `(componentId, pinId)`
 * (core/README.md, pin records). Not `openHash`: a pin on an undriven net of
 * several inputs carries the net's shared open hash, not its own. Only the
 * component's declared pins are candidates: a by-id pin it does not declare
 * reads node 0 and has no id to name, so such a record gets none (no W1g
 * record names a pin of an LED or a display, the only kinds with one). Two
 * declared ids sharing the 32-bit prefix would be ambiguous; that throws
 * rather than guess.
 */
function pinIdsOfRecord(component: SimComponent, input: ProgramDeviceInput): string[] | undefined {
  const idByHash = new Map<number, string>();
  for (const { id } of component.pins) {
    const key = deadBandHashPrefix(component.id, id);
    const previous = idByHash.get(key);
    if (previous !== undefined && previous !== id) {
      throw new Error(`compileCircuit: pins "${previous}" and "${id}" of ${component.id} share a dead-band hash prefix`);
    }
    idByHash.set(key, id);
  }
  const pinIds: string[] = [];
  for (const pin of input.pins) {
    const id = idByHash.get(pin.deadHash);
    if (id === undefined) return undefined;
    pinIds.push(id);
  }
  return pinIds;
}

export type CompileResult =
  | { ok: true; compiled: CompiledCircuit }
  | { ok: false; reasons: string[] };

/**
 * Compiles `circuit` into a core v2 program, or collects every reason it
 * can't be compiled and returns them instead. Never throws for a user
 * circuit — an unsupported kind, a bad parameter, a non-finite
 * `circuit.environment.temperatureC`, a wire naming a component the
 * circuit does not hold (an ownerless net, which has no component to own a
 * section anchor), or a component id two components share is data about the
 * circuit, not a bug in this function, so all five are reported (sorted,
 * deduplicated) rather than raised.
 *
 * `implementedKinds` defaults to CORE_IMPLEMENTED_KINDS. The parameter
 * exists so a caller (chiefly tests) can compile against a narrower set —
 * e.g. to check that a kind this module *could* stamp is still correctly
 * refused when the caller's kind set does not include it. It is not a way
 * to ask this function to stamp a kind it has no case for below: a kind
 * that is "implemented" per the caller's set but unrecognised here is a
 * kinds.ts/compile.ts drift bug, not a user-circuit error, and is raised
 * loudly rather than swallowed into `reasons` (see the `default` case).
 */
export function compileCircuit(
  circuit: SimCircuit,
  implementedKinds: ReadonlySet<string> = CORE_IMPLEMENTED_KINDS,
  options: CompileOptions = {},
): CompileResult {
  const reasons = new Set<string>();
  for (const component of circuit.components) {
    if (!implementedKinds.has(component.kind)) {
      reasons.add(`unsupported-kind:${component.kind}`);
    }
  }

  const built = buildCoreNodes(circuit);
  const netOpenKeys = computeOpenPinKeys(circuit, built.nets);
  // W3-C4: classic's supply-gated parts with no supply return (`_noSupplyReturnIds`), read unpowered. GATE37: every
  // gated kind's, through its VCC and GND records flagged open (the lm393's through its no_return param).
  const noReturn = noSupplyReturnIds(circuit, built);
  const openKeys = withNoReturnSupplies(circuit, netOpenKeys, noReturn);

  // A net no existing component owns cannot take a section anchor's
  // `componentIndex`: decline it here, where the nets are first read, so the
  // anchor pass below never meets one (compile/sources.ts, unknownComponentIds).
  for (const componentId of unknownComponentIds(circuit, built)) {
    reasons.add(`malformed:${componentId}:unknown-component`);
  }
  // Every table below is keyed by component id, and classic's load is too: a
  // shared id aliases pins and state, and a shared source id leaves classic's
  // matrix singular (compile/sources.ts, duplicateComponentIds).
  for (const componentId of duplicateComponentIds(circuit)) {
    reasons.add(`malformed:${componentId}:duplicate-id`);
  }
  // SNAPDECL1: transistors that switch each other over need classic's balance test and snap-over march, which the
  // core has not built; decline them in every mode rather than rest on the balance point (compile/snap-loops.ts).
  const snapLoop = snapLoopDecline(circuit, built.nets);
  if (snapLoop !== null) reasons.add(snapLoop);

  const rawAmbientC = circuit.environment?.temperatureC;
  const ambientC = rawAmbientC === undefined ? AMBIENT_DEFAULT_C : rawAmbientC;
  if (!Number.isFinite(ambientC)) {
    reasons.add("malformed:circuit:non-finite-ambient");
  }
  // Never hand ProgramWriter a non-finite option value: when the ambient is
  // bad, `reasons` already carries the rejection above, and the program's
  // actual content is discarded (compileCircuit returns `ok: false` below)
  // — the placeholder here only keeps the writer itself from throwing.
  const optionPairs = buildOptionPairs(Number.isFinite(ambientC) ? ambientC : AMBIENT_DEFAULT_C, options);

  const writer = new ProgramWriter(built.programNodeCount, optionPairs);
  const devices: CompiledDevice[] = [];
  const digitalSlots = new SlotAllocator<DigitalSlotKey>();
  const channelSlots = new SlotAllocator<ChannelSlotKey>();
  const batteries = new Map<string, CompiledBatteryInfo>();
  const benchPsuLimits = new Map<string, number>();

  const pin = (kind: string, componentId: string, pinId: string) =>
    buildPinRecord(built, openKeys, kind, componentId, pinId);

  /**
   * Writes a component's record and its `devices` entry, and adds the slow
   * physics' declines for it (compile/thermal.ts). Every record's pins
   * come from `buildPinRecord` or `pinByIdOrGround`, whose two hash prefixes
   * are pure functions of `(componentId, pinId)`, so the pin ids are read
   * back from the record itself rather than restated beside each kind's
   * compiler, where a second list could drift from the first.
   */
  const addComponentDevice = (component: SimComponent, input: ProgramDeviceInput): void => {
    // Asked only of a component that otherwise compiles, so a part already
    // declined for its pins or params gets no second, derived reason.
    for (const reason of slowPhysicsDeclines(component)) reasons.add(reason);
    writer.addDevice(input);
    const pinIds = pinIdsOfRecord(component, input);
    const board = MCU_BOARD_KINDS.has(component.kind);
    // A DHT's DATA pull-up (W4AVR-30) is unrated on classic too: it takes the board resistors' unreachable rating.
    const boardR = (board || component.kind === "dht") && input.kindCode === CORE_KIND_CODES.resistor ? input.params[0] : undefined;
    const boardNonUsb = board && input.kindCode !== CORE_KIND_CODES.voltage_source;
    const boardPtc = board && input.kindCode === CORE_KIND_CODES.ptc_fuse;
    devices.push({
      componentId: component.id,
      kind: component.kind,
      ...(pinIds ? { pinIds } : {}),
      ...(boardR !== undefined ? { boardResistorR: boardR } : {}),
      ...(boardNonUsb ? { boardNonUsbRecord: true as const } : {}),
      ...(boardPtc ? { boardPtcFuse: true as const } : {}),
      ...(component.kind === "dht" && input.kindCode === CORE_KIND_CODES.resistor ? { dhtPullUp: true as const } : {}),
    });
  };

  // What a W1h kind's compiler module reads and writes (compile/seam.ts).
  const kindCtx: KindCompileContext = {
    circuit,
    built,
    openKeys,
    netOpenKeys,
    ambientC,
    stepS: typeof options.stepS === "number" && Number.isFinite(options.stepS) && options.stepS > 0 ? options.stepS : DEFAULT_STEP_S,
    reasons,
    digitalSlots,
    channelSlots,
    pin,
    addComponentDevice,
  };

  circuit.components.forEach((component, componentIndex) => {
    if (!implementedKinds.has(component.kind)) return; // already recorded above

    switch (component.kind) {
      case "ground":
        // Stamps nothing. Classic has no `ground` device model either: it is
        // a schematic symbol whose pin is an ordinary net member, and
        // buildNets, not this part, decides which net is the datum.
        return;

      case "resistor": {
        if (component.pins.length < 2) {
          reasons.add(`malformed:${component.id}:too-few-pins`);
          return;
        }
        // Mirrors devices/passives.ts resistorModel exactly: same default,
        // same 1e-3 floor. Neither reads a catalog default (compile/
        // catalog.ts is not called here — see its own header comment).
        const resistance = Math.max(1e-3, Number(component.params.resistance ?? 1000));
        if (!Number.isFinite(resistance)) {
          // A garbage string param makes R NaN (Math.max(1e-3, NaN) is NaN),
          // and classic's stampResistor has no finite guard, so classic
          // poisons its whole solve with it; an infinite R is an open
          // circuit there. Refusing routes the circuit to the classic
          // engine, so the user sees exactly what classic does with it and
          // the core never has to define NaN physics.
          reasons.add(`malformed:${component.id}:non-finite-resistance`);
          return;
        }
        addComponentDevice(component, {
          kindCode: CORE_KIND_CODES.resistor,
          componentIndex,
          pins: [
            pin(component.kind, component.id, component.pins[0]!.id),
            pin(component.kind, component.id, component.pins[1]!.id),
          ],
          params: [resistance],
        });
        return;
      }

      case "voltage_source": {
        if (component.pins.length < 2) {
          reasons.add(`malformed:${component.id}:too-few-pins`);
          return;
        }
        // Mirrors devices/sources.ts voltageSourceModel's default exactly.
        // pins[0] is + and pins[1] is -, per _stampIndependentVoltageSource.
        const voltage = Number(component.params.voltage ?? 5);
        if (!Number.isFinite(voltage)) {
          // Refused for the same reason as a non-finite resistance above.
          reasons.add(`malformed:${component.id}:non-finite-voltage`);
          return;
        }
        addComponentDevice(component, {
          kindCode: CORE_KIND_CODES.voltage_source,
          componentIndex,
          pins: [
            pin(component.kind, component.id, component.pins[0]!.id),
            pin(component.kind, component.id, component.pins[1]!.id),
          ],
          params: [voltage],
        });
        return;
      }

      case "capacitor": {
        const result = compileCapacitor(built, openKeys, component);
        if (!result.ok) {
          reasons.add(result.reason);
          return;
        }
        addComponentDevice(component, {
          kindCode: CORE_KIND_CODES.capacitor,
          componentIndex,
          pins: result.pins,
          params: result.params,
        });
        return;
      }

      case "switch":
      case "push_button": {
        const result = compileSwitchOrPushButton(
          built,
          openKeys,
          component.kind,
          component.id,
          component.pins,
          component.params,
        );
        if (!result.ok) {
          reasons.add(result.reason);
          return;
        }
        addComponentDevice(component, {
          kindCode: CORE_KIND_CODES[component.kind],
          componentIndex,
          pins: result.pins,
          params: result.params,
        });
        return;
      }

      case "spdt_switch": {
        const result = compileSpdtSwitch(built, openKeys, component.id, component.pins, component.params);
        if (!result.ok) {
          reasons.add(result.reason);
          return;
        }
        addComponentDevice(component, {
          kindCode: CORE_KIND_CODES.spdt_switch,
          componentIndex,
          pins: result.pins,
          params: result.params,
        });
        return;
      }

      case "dip_switch": {
        const result = compileDipSwitch(built, openKeys, component.id, component.params);
        if (!result.ok) {
          reasons.add(result.reason);
          return;
        }
        addComponentDevice(component, {
          kindCode: CORE_KIND_CODES.dip_switch,
          componentIndex,
          pins: result.pins,
          params: result.params,
        });
        return;
      }

      // `buzzer` and `speaker` (codes 126 and 127, W4A2): a fixed resistance; the core observes the detector.
      case "buzzer":
      case "speaker": {
        const result = compileAudio(built, openKeys, component);
        if (!result.ok) {
          reasons.add(result.reason);
          return;
        }
        addComponentDevice(component, {
          kindCode: CORE_KIND_CODES[component.kind],
          componentIndex,
          pins: result.pins,
          params: result.params,
        });
        return;
      }

      // `fuse` and `ptc_fuse` (codes 10 and 13, W1g): positional pins,
      // `[rNormal, iRating]` and `[rNormal, iHold]`, no slots (compile/passives.ts).
      case "fuse":
      case "ptc_fuse": {
        const result =
          component.kind === "fuse"
            ? compileFuse(built, openKeys, component)
            : compilePtcFuse(built, openKeys, component);
        if (!result.ok) {
          reasons.add(result.reason);
          return;
        }
        addComponentDevice(component, {
          kindCode: CORE_KIND_CODES[component.kind],
          componentIndex,
          pins: result.pins,
          params: result.params,
        });
        return;
      }

      // `battery_pack` (code 20): by-id pins `pos`/`neg`, the 9 model params and
      // the OCV table blob (compile/sources.ts). No slots, no live params.
      case "battery_pack": {
        const result = compileBatteryPack(
          built,
          openKeys,
          component,
          // A non-finite ambient is already a reason above; the placeholder keeps the model's own math finite.
          Number.isFinite(ambientC) ? ambientC : AMBIENT_DEFAULT_C,
        );
        if (!result.ok) {
          reasons.add(result.reason);
          return;
        }
        addComponentDevice(component, {
          kindCode: CORE_KIND_CODES.battery_pack,
          componentIndex,
          pins: result.pins,
          params: result.params,
          blob: result.blob,
        });
        batteries.set(component.id, result.info);
        return;
      }

      // `bench_psu` (code 21): positional pins, `[V, iLimit]`, no blob.
      case "bench_psu": {
        const result = compileBenchPsu(built, openKeys, component);
        if (!result.ok) {
          reasons.add(result.reason);
          return;
        }
        addComponentDevice(component, {
          kindCode: CORE_KIND_CODES.bench_psu,
          componentIndex,
          pins: result.pins,
          params: result.params,
        });
        benchPsuLimits.set(component.id, result.params[CORE_BENCH_PSU_PARAM.iLimit]!);
        return;
      }

      // `clock`, `clock_gen`, `pulse_source`, `pulse_gen` (codes 22-25):
      // positional pins and one digital slot each, keyed by the bare
      // component id. This dispatch's own job is the slot allocation, as for
      // the ICs above (compile/sources.ts owns the params and the declines).
      case "clock":
      case "clock_gen":
      case "pulse_source":
      case "pulse_gen": {
        const result =
          component.kind === "clock" || component.kind === "clock_gen"
            ? compileClock(built, openKeys, component)
            : compilePulseSource(built, openKeys, component);
        if (!result.ok) {
          reasons.add(result.reason);
          return;
        }
        const slotBase = digitalSlots.count;
        for (const key of result.digitalSlotKeys) digitalSlots.allocate(key);
        addComponentDevice(component, {
          kindCode: CORE_KIND_CODES[component.kind],
          componentIndex,
          pins: result.pins,
          params: result.params,
          blob: [slotBase],
        });
        return;
      }

      // `led` (code 30): positional pins, no channel slots (compile/leds.ts).
      case "led": {
        const result = compileLed(built, openKeys, component);
        if (!result.ok) {
          reasons.add(result.reason);
          return;
        }
        addComponentDevice(component, {
          kindCode: CORE_KIND_CODES.led,
          componentIndex,
          pins: result.pins,
          params: result.params,
        });
        return;
      }

      // `bjt_npn`, `bjt_pnp` (codes 110, 111, W3-T1): the BJT record, the
      // device kernel's first catalog kinds (compile/transistors.ts).
      case "bjt_npn":
      case "bjt_pnp": {
        const result = compileBjt(built, openKeys, component);
        if (!result.ok) {
          reasons.add(result.reason);
          return;
        }
        addComponentDevice(component, {
          kindCode: CORE_KIND_CODES[component.kind],
          componentIndex,
          pins: result.pins,
          params: result.params,
        });
        return;
      }

      // `nmos`, `pmos` (codes 112, 113, W3-T2): the MOS record on the device
      // kernel (compile/transistors.ts, core/src/devices/mosfet.rs).
      case "nmos":
      case "pmos": {
        const result = compileMos(built, openKeys, component);
        if (!result.ok) {
          reasons.add(result.reason);
          return;
        }
        addComponentDevice(component, {
          kindCode: CORE_KIND_CODES[component.kind],
          componentIndex,
          pins: result.pins,
          params: result.params,
        });
        return;
      }

      // `diode`, `schottky_diode` (codes 35, 36, W3-D1): the `led` record with
      // the diode literals (compile/diodes.ts).
      case "diode":
      case "schottky_diode": {
        const result = compileDiode(built, openKeys, component);
        if (!result.ok) {
          reasons.add(result.reason);
          return;
        }
        addComponentDevice(component, {
          kindCode: CORE_KIND_CODES[component.kind],
          componentIndex,
          pins: result.pins,
          params: result.params,
        });
        return;
      }
      // `zener_diode`, `tvs_diode` (codes 37, 38, W3-D2): the `zener` record, the
      // breakdown law's reads (compile/diodes.ts).
      case "zener_diode":
      case "tvs_diode": {
        const result = compileBreakdownDiode(built, openKeys, component);
        if (!result.ok) {
          reasons.add(result.reason);
          return;
        }
        addComponentDevice(component, {
          kindCode: CORE_KIND_CODES[component.kind],
          componentIndex,
          pins: result.pins,
          params: result.params,
        });
        return;
      }

      // `lm358`, `mcp6002`, `lm386` (codes 41-43), W3-O: the op-amp kernel
      // record (compile/opamps.ts). No slots.
      case "lm358":
      case "mcp6002":
      case "lm386": {
        const result = compileOpAmp(built, openKeys, component);
        if (!result.ok) {
          reasons.add(result.reason);
          return;
        }
        addComponentDevice(component, {
          kindCode: CORE_KIND_CODES[component.kind],
          componentIndex,
          pins: result.pins,
          params: result.params,
        });
        return;
      }
      // `lm393` (code 44) and `tl431` (code 114), W3-C: the comparator's and
      // the shunt reference's kernel records (compile/comparators.ts). No
      // slots; the tl431 carries the load-time ambient.
      case "lm393":
      case "tl431": {
        const result =
          component.kind === "lm393"
            ? compileLm393(built, openKeys, component, noReturn.has(component.id))
            : // A non-finite ambient is already a reason above; the placeholder keeps the record finite.
              compileTl431(built, openKeys, component, Number.isFinite(ambientC) ? ambientC : AMBIENT_DEFAULT_C);
        if (!result.ok) {
          reasons.add(result.reason);
          return;
        }
        addComponentDevice(component, {
          kindCode: CORE_KIND_CODES[component.kind],
          componentIndex,
          pins: result.pins,
          params: result.params,
        });
        return;
      }

      // `linear_reg` (code 115) and `lm317` (code 116), W3-R: one regime
      // kernel record each (compile/regulators.ts), the datum as a fourth pin.
      case "linear_reg":
      case "lm317": {
        const result = compileRegulator(built, openKeys, component);
        if (!result.ok) {
          reasons.add(result.reason);
          return;
        }
        addComponentDevice(component, {
          kindCode: CORE_KIND_CODES[component.kind],
          componentIndex,
          pins: result.pins,
          params: result.params,
        });
        return;
      }

      // W3-F: `njfet`, `pjfet` (120, 121), `opto_npn` (122, with its internal base node), `scr`, `triac` (123, 124)
      // and `analog_switch` (125), by-id pins, no slots (compile/w3f.ts).
      case "njfet":
      case "pjfet":
      case "opto_npn":
      case "scr":
      case "triac":
      case "analog_switch": {
        const result =
          component.kind === "opto_npn"
            ? compileOpto(built, openKeys, component)
            : component.kind === "analog_switch"
              ? compileAnalogSwitch(built, openKeys, component)
              : component.kind === "scr" || component.kind === "triac"
                ? compileThyristor(built, openKeys, component)
                : compileJfet(built, openKeys, component);
        if (!result.ok) {
          reasons.add(result.reason);
          return;
        }
        addComponentDevice(component, {
          kindCode: CORE_KIND_CODES[component.kind],
          componentIndex,
          pins: result.pins,
          params: result.params,
        });
        return;
      }

      // `dcdc_converter` (code 117), W3-X: one regime kernel record (compile/dcdc.ts).
      case "dcdc_converter": {
        const result = compileDcdc(built, openKeys, component);
        if (!result.ok) {
          reasons.add(result.reason);
          return;
        }
        addComponentDevice(component, {
          kindCode: CORE_KIND_CODES[component.kind],
          componentIndex,
          pins: result.pins,
          params: result.params,
        });
        return;
      }

      // `rgb_led`, `bicolor_led`, `seg7_cc`, `seg7_ca` (codes 31-34): by-id
      // pins, one shared channel-slot allocation (compile/leds.ts owns each
      // kind's own compiler; this dispatch's own job, as for the W1c ICs
      // above, is slot allocation — README's "Channel slots": consecutively
      // per component, in component order, `channelBase` written as the
      // record's only blob value).
      case "rgb_led":
      case "bicolor_led":
      case "seg7_cc":
      case "seg7_ca": {
        const result =
          component.kind === "rgb_led"
            ? compileRgbLed(built, openKeys, component)
            : component.kind === "bicolor_led"
              ? compileBicolorLed(built, openKeys, component)
              : compileSeg7(built, openKeys, component);
        if (!result.ok) {
          reasons.add(result.reason);
          return;
        }
        const channelCount = CORE_RECORD_SHAPES.get(CORE_KIND_CODES[component.kind])!.channelSlots ?? 0;
        const channelBase = channelSlots.count;
        for (let j = 0; j < channelCount; j++) channelSlots.allocate([component.id, j]);
        addComponentDevice(component, {
          kindCode: CORE_KIND_CODES[component.kind],
          componentIndex,
          pins: result.pins,
          params: result.params,
          blob: [channelBase],
        });
        return;
      }

      // `ne555` (code 40): by-id pins in the IC layout, one digital slot
      // keyed by the bare component id (compile/ne555.ts).
      case "ne555": {
        const result = compileNe555(built, openKeys, component);
        if (!result.ok) {
          reasons.add(result.reason);
          return;
        }
        const slotBase = digitalSlots.count;
        for (const key of result.digitalSlotKeys) digitalSlots.allocate(key);
        addComponentDevice(component, {
          kindCode: CORE_KIND_CODES.ne555,
          componentIndex,
          pins: result.pins,
          params: result.params,
          blob: [slotBase, ...result.pinFlags],
        });
        // The ladder carries an id of its own, as an anchor does: `elementI` stays the current out of pin 3, and every
        // table keyed by component id (carry, charge, live params) finds the 555.
        result.ladder.forEach(({ pins, ohms }, k) => {
          writer.addDevice({ kindCode: CORE_KIND_CODES.resistor, componentIndex, pins, params: [ohms] });
          devices.push({ componentId: `ne555_ladder:${k}:${component.id}`, kind: "ne555_ladder", boardResistorR: ohms, ownerIndex: componentIndex });
        });
        return;
      }

      // The 11 W1c combinational ICs (README's "Kind codes and records",
      // codes 50-59/61) share one compiler (compile/ics.ts): only the pin
      // table and the truth table differ per kind, and both are read from
      // classic's own tables (icPinMap, the catalog), not re-derived per
      // case here. This dispatch's own job is just slot allocation (README's
      // "Slot indices"): claim one digital slot per output-capable pin, IN
      // COMPONENT ORDER (nothing else claims a digital slot in W1c, so
      // `digitalSlots.count` right before the first allocate() call below
      // IS this record's slotBase, and the allocations that follow are
      // consecutive by construction).
      case "74ls00":
      case "74ls04":
      case "74ls08":
      case "74ls32":
      case "74ls86":
      case "74ls157":
      case "74ls283":
      case "74hc138":
      case "74hc14":
      case "74ls47":
      case "74ls245":
      case "74ls153":
      // HC: the 74HC logic family and the 7402 quad NOR (codes 63-69, 77).
      case "74ls02":
      case "74hc00":
      case "74hc02":
      case "74hc04":
      case "74hc08":
      case "74hc32":
      case "74hc86":
      case "74hc283": {
        const result = compileCombinationalIc(built, openKeys, component);
        if (!result.ok) {
          reasons.add(result.reason);
          return;
        }
        const slotBase = digitalSlots.count;
        for (const pinId of result.outputCapablePinIds) {
          digitalSlots.allocate(`${component.id}/${pinId}`);
        }
        addComponentDevice(component, {
          kindCode: CORE_KIND_CODES[component.kind],
          componentIndex,
          pins: result.pins,
          params: result.params,
          blob: [slotBase, ...result.pinFlags],
        });
        return;
      }

      // The 3 W1d sequential ICs (README's "Kind codes and records", codes
      // 70-72), one shared compiler (compile/registers.ts). Unlike the W1c
      // ICs above, the digital slot KEYS are not derived here from an
      // output-capable-pin list — compile/registers.ts hands back the
      // README's own fixed key list per kind (its own header explains why:
      // the 161's bare `<id>` count key and 74hc74's non-pin-order key
      // sequence can't be derived generically the way `${id}/${pinId}` was
      // for the W1c ICs).
      case "74ls161":
      case "74ls173":
      case "74hc74": {
        const result = compileRegisterIc(built, openKeys, component);
        if (!result.ok) {
          reasons.add(result.reason);
          return;
        }
        const slotBase = digitalSlots.count;
        for (const key of result.digitalSlotKeys) digitalSlots.allocate(key);
        addComponentDevice(component, {
          kindCode: CORE_KIND_CODES[component.kind],
          componentIndex,
          pins: result.pins,
          params: result.params,
          blob: [slotBase, ...result.pinFlags],
        });
        return;
      }

      // The 3 W1d memory ICs (README's "Kind codes and records", codes
      // 80-82), one shared compiler (compile/memories.ts). The EEPROMs'
      // blob additionally carries the ROM image words after the pin flags
      // (README's "ROM image"); the 189's carries its sixteen preload
      // nibbles there when it has `params.contents` (README's "RAM
      // preload"), and nothing otherwise.
      case "74ls189":
      case "28c16":
      case "28c256": {
        const result = compileMemoryIc(built, openKeys, component, options.eepromImages?.get(component.id));
        if (!result.ok) {
          reasons.add(result.reason);
          return;
        }
        const slotBase = digitalSlots.count;
        for (const key of result.digitalSlotKeys) digitalSlots.allocate(key);
        addComponentDevice(component, {
          kindCode: CORE_KIND_CODES[component.kind],
          componentIndex,
          pins: result.pins,
          params: result.params,
          blob: [slotBase, ...result.pinFlags, ...result.romWords],
        });
        return;
      }

      // W1h (compile/seam.ts): each kind goes to its item's module, a stub that
      // declines until the item lands. A `ferrite_bead` is a plain resistor record
      // and a `crystal` capacitor and inductor records plus an internal node
      // (R56 3), so neither has a kind code of its own.
      case "potentiometer":
      case "trimmer":
      case "resistor_array":
      case "resistor_array_sip":
      case "ldr":
      case "push_dpdt":
      case "current_source":
      case "ferrite_bead":
      case "thermistor":
        compileVariableKind(kindCtx, component, componentIndex);
        return;

      case "inductor":
      case "coupled_inductor":
      case "crystal":
        compileMagneticsKind(kindCtx, component, componentIndex);
        return;

      case "signal_gen":
        compileSignalGenKind(kindCtx, component, componentIndex);
        return;

      case "arduino_uno":
      case "arduino_nano":
        compileBoardKind(kindCtx, component, componentIndex);
        return;

      case "raspberry_pi_pico":
        compilePicoKind(kindCtx, component, componentIndex);
        return;

      case "dht":
        compileDhtKind(kindCtx, component, componentIndex);
        return;

      case "bmp280":
        compileBmp280Kind(kindCtx, component, componentIndex);
        return;

      case "ssd1306":
        compileSsd1306Kind(kindCtx, component, componentIndex);
        return;

      case "servo":
        compileServoKind(kindCtx, component, componentIndex);
        return;

      case "hd44780":
        compileHd44780Kind(kindCtx, component, componentIndex);
        return;

      case "max7219":
        compileMax7219Kind(kindCtx, component, componentIndex);
        return;

      case "74hc595":
      case "74hc165":
        compileShiftIc(kindCtx, component, componentIndex);
        return;

      case "cd4017":
      case "cd4060":
        compileCounterIc(kindCtx, component, componentIndex);
        return;

      case "cd4511":
        compileDecoderIc(kindCtx, component, componentIndex);
        return;

      default:
        // implementedKinds contains only ground/resistor/voltage_source in
        // W1a by construction (CORE_IMPLEMENTED_KINDS, kinds.ts). Reaching
        // here means the caller passed a custom implementedKinds set naming
        // a kind this switch has no case for — a drift bug between the
        // caller and this module, not a fact about the user's circuit, so
        // it is surfaced immediately instead of joining `reasons`.
        throw new Error(
          `compileCircuit: kind "${component.kind}" is in implementedKinds but has no compiler case`,
        );
    }
  });

  if (reasons.size > 0) {
    return { ok: false, reasons: [...reasons].sort() };
  }

  // One `section_anchor` record per isolated section, after every component
  // record, in ascending anchor node (core/README.md, "Section anchor
  // record"). Reached only by a circuit that compiled: a declined one returns
  // reasons and no program above, so it carries no anchors either.
  for (const anchor of findSectionAnchors(circuit, built)) {
    writer.addDevice({
      kindCode: CORE_KIND_CODES.section_anchor,
      componentIndex: anchor.componentIndex,
      pins: [buildPinRecord(built, netOpenKeys, anchor.kind, anchor.componentId, anchor.pinId)],
      params: [],
    });
    devices.push({ componentId: `section_anchor:${anchor.node}`, kind: "section_anchor" });
  }

  // The W1g rating and thermal records come after every component record and
  // every anchor, in ascending `device` (core/README.md, "Reader rules for
  // codes 90 and 91"); compileSlowRecords checks that order before it returns.
  const thermalDevices = new Map<string, CompiledThermalDevice>();
  for (const record of compileSlowRecords(circuit, devices)) {
    writer.addDevice(record.input);
    devices.push({ componentId: `${record.kind}:${record.device}`, kind: record.kind });
    if (record.profile) {
      const catalogUid = circuit.components[record.input.componentIndex]!.catalogUid!;
      thermalDevices.set(record.componentId, { profile: record.profile, catalogUid });
    }
  }

  return {
    ok: true,
    compiled: {
      program: writer.finish(digitalSlots.count, channelSlots.count),
      nets: built.nets,
      nodeOfNet: built.nodeOfNet,
      netIdOfNode: built.netIdOfNode,
      pinNode: built.pinNode,
      devices,
      batteries,
      benchPsuLimits,
      thermalDevices,
      ambientC,
      digitalSlots: digitalSlots.table,
      channelSlots: channelSlots.table,
      elementIKeys: classicElementIKeys(circuit, built.nodeCount),
    },
  };
}
