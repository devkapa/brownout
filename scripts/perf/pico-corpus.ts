/**
 * W7-R7d (P5): the Pico corpus on both engines, the core judged against classic (R172), modelled on
 * arduino-corpus.ts.
 *
 * Usage (after `pnpm run build:core`):
 *   pnpm exec tsx scripts/perf/pico-corpus.ts [--only <substr>] [--seconds <s>] [--h <s>]
 *
 * Each board is a normal board document: a `raspberry_pi_pico` with `params.script`, the MicroPython UF2 the
 * lock-step uses (test/fixtures/firmware/pico-micropython.uf2) registered for the kind (`setMcuFirmware`), as the
 * app's worker registers it. Classic runs SimEngine.step(h); the core CoreEngine.advance to the same times, told h
 * (`stepS`: the board pumps the REPL at classic's step ends).
 *
 * THE JUDGE (arduino-corpus.ts's, classic the reference with its one-step MCU lag, aligned per net as below);
 * every net voltage within W0 (100 uV + 1e-3 |v|) and every element current within 1 nA + 1e-3 |i| over
 * the aligned frames, a frame with some net a logic level (1 V) apart skipped and counted (at most two per edge);
 * every board-pin net's 1.65 V crossings the same number, each within one classic step of the aligned one (classic
 * index - core index in {0, 1, 2} on a pin the board ever drives, in {-1, 0, 1} on a passive one). IDENTICAL:
 * bit-equal and every edge exactly on its alignment; AGREES: within bounds; FAIL: anything else.
 * GATE3L (coordinator ruling) supersedes the per-net alignment below: every net, element current and per-pin draw
 * compares at the SAME step, core k against classic k. A frame outside W0 (or a logic level apart) whose every
 * reading is within W0 of classic's frame k + 1 is classic's recorded lag ("drives at most one step late"), counted
 * and listed; every edge off the same step is listed (window unchanged: 0..2 on a driven pin, -1..1 on a passive
 * one). W7-R7e/f's lagged nets, pad-change, rail-move and mixed-U1 frames are retired with the lag; decisions 2
 * (the per-pin split, its self-check), 3 (R174 RC) and 4 (ADC offsets) stand. The superseded text:
 * W7-R7e ruling (a): only a net the board drives carries classic's one-step MCU lag (R172's exception): the 3v3 net
 * and the net of every pin classic shows driving (out-high/out-low) at this step or the last, or whose pad state
 * (drive or pull) changes into this step or the next, compare core step k - 1 with classic step k; every other
 * (passive) net compares at the same instant, core step k with classic step k. In a frame where a pad's pull
 * changes (into it or the next), classic's step still has the old pad and the core's the new: that pin's net and
 * every element current are taken at the nearer of the two alignments (the frames counted). An element
 * current is aligned as the lagged nets when it touches one (the board's own current always).
 * W7-R7f (orchestrator decisions 1-4): (1) no nearer alignment: a pad change (pull or drive) into a frame or the
 * next is the script's, so that pin's net and every element current compare at core k - 1. (2) The board's current
 * per pin (`frameOf`; the core's pads from the test-only `picoPadStates`, classic's the drive states stamped into
 * the step): each pad's draw from 3v3 aligned as its net, the rest (idle load, regulator) lagged; a frame with a
 * passive pull drawing passes only if every part does. A pull-up's current is taken from its two nets each at its
 * own alignment; in a frame where the core's drive changed (the rail moves through the regulator's 10 mohm) a
 * pulled-up pad's net and every element current take the lag too ("rail-move frames", counted). The split is
 * checked against each engine's own I(U1) every frame. (3) R174: the RC on a clock whose edges fall on step ends
 * (adc-pot) is judged against its exact solution (`rcExact`), not classic; classic's distance is a divergence row.
 * (4) A frame apart only on an ADC board's driven pin inside one of its recorded R172 offsets is counted on its
 * own, not as a logic-level-apart frame (the limit of two per edge holds for the rest).
 * THE USB CDC TEXT (W7-R7e P4): the core's (drainSerialOutput, every step) equals classic's byte for byte (classic's
 * `cdc.onSerialData` bytes, tapped by a subclass registered as the Pico module; classic keeps them private).
 * POLLED boards (`polled`, button-pullup): classic is not the reference for the polled output's edges. Its `sleep_ms`
 * wakes early (rp2040js fires the alarm before the timer reaches it), so its polls drift ahead. The rule instead
 * (RP2040 datasheet 4.6.1 p.510 and 4.6.3 p.511: the counter steps once per microsecond, read by `time.ticks_us`; an alarm, which
 * `time.sleep_ms` waits on, fires when the counter matches it, never before): the source's edges are exact
 * (delay + n / 2f) and reach the input pad at that instant (no capacitance on it), so each edge is seen by the FIRST
 * poll that reads after it, and the output changes there. The program prints, at each change, the timer at the previous
 * poll (p), and before and after this poll's read and write (t, u). Judged: exactly one change per source edge after
 * the first poll, with p <= edge <= u + 1 us; t - p is one poll period (at least sleep_ms's 1000 us, at most
 * `periodMaxUs`); and the core's pin crosses in the step k with k h >= t and (k - 1) h < u + 1 us (one step, the
 * corpus's). The program's first write (no source edge) is allowed only as the first change. Classic's offsets on
 * the pin are printed, not judged. In the frames where the pin's level differs from classic's, its net, the currents it
 * reaches (`reached`: its load, the board's supply, and the CK-RB branch, pulled up to a 3v3 rail that moves with that
 * supply current) and the board's per-pin split are compared, within the same W0/A0, with classic's nearest frame that
 * has the same pad states and source level: the circuit has no capacitor or inductor, so that is the same DC state.
 * The printed text holds timer readings, so it is not compared with classic's.
 *
 * ADC boards (`adc`) print each poll's sample between two reads of the board clock; their text is not compared (the
 * samples differ by ruling (b): the core samples at the instant (datasheet), classic the previous step's volts, R172's
 * one-step lag). The `adc.pin` edges are judged against the board's own samples: as many core crossings as changes of
 * `sample > 32768` over the polls, each in the step range of the poll that changed (from its first clock read to the
 * next poll's); and every sample's 12-bit count within the counts of the core's own `sense` volts over the steps
 * around its clock bracket (a poll whose steps hold a source edge is counted, not judged: an RC turns there between
 * steps). Classic's crossings must match in number; their offsets are recorded as R172's lag.
 *
 * PIO boards (`pio`) are the ruled divergence R7c: classic's PIO runs from the host event loop, the core's in
 * simulated time. Their PIO pin is left out of the classic judge and is judged against the RP2040 datasheet
 * (RP-008371-DS-2 3.6.2, p.335-336: T1 3, T2 3, T3 4 cycles at 8 MHz, so T0H 375 ns, T1H 750 ns, a bit 1250 ns):
 * the core's pin sampled every 4 ns over the burst, every high width within one system clock (8 ns, the 15.625
 * divisor's delta-sigma) plus one sample of its nominal, every bit start one bit period apart within the same, and
 * the bits decoded equal to the word sent.
 * Exit 0 when no board FAILs. Not shipped: scripts/ is outside the package `files` list.
 */
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { setMcuFirmware, setRp2040Module } from "../../src/sim/engine/mcu.js";
import { RP2040Mcu } from "../../src/sim/engine/rp2040.js";
import { SimEngine, type SimCircuit } from "../../src/sim/engine/sim-engine.js";

const repoRoot = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..", "..");
const argv = process.argv.slice(2);
const argOf = (name: string): string | undefined => {
  const i = argv.indexOf(`--${name}`);
  return i >= 0 ? argv[i + 1] : undefined;
};
const ONLY = argOf("only");
const SECONDS = argOf("seconds") !== undefined ? Number(argOf("seconds")) : undefined;
const H = Number(argOf("h") ?? "1e-4");
// How many of a board's recorded-lag cases its line lists (GATE3L); the count is always printed.
const LIST_LAG = Number(argOf("list-lag") ?? "3");

type Part = SimCircuit["components"][number];
type Wire = SimCircuit["wires"][number];
const PICO_PINS = ["3v3", "gnd", ...Array.from({ length: 23 }, (_, i) => `gp${i}`), "gp25", "gp26", "gp27", "gp28"];
const wire = (a: string, ap: string, b: string, bp: string): Wire => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp }) as Wire;
const resistor = (id: string, ohms: number): Part => ({ id, kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: ohms } }) as Part;
const capacitor = (id: string, farads: number): Part => ({ id, kind: "capacitor", pins: [{ id: "a" }, { id: "b" }], params: { capacitance: farads } }) as Part;
const clock = (id: string, frequency: number, delay: number): Part =>
  ({ id, kind: "clock", pins: [{ id: "out" }, { id: "gnd" }], params: { frequency, duty: 0.5, v_high: 3.3, v_low: 0, delay } }) as Part;
/** `R` from a Pico pin to ground. */
const load = (id: string, pin: string, ohms: number): { parts: Part[]; wires: Wire[] } => ({ parts: [resistor(id, ohms)], wires: [wire("U1", pin, id, "a"), wire(id, "b", "G", "gnd")] });

function pico(script: string, parts: Part[], wires: Wire[]): SimCircuit {
  return {
    components: [
      { id: "U1", kind: "raspberry_pi_pico", pins: PICO_PINS.map((id) => ({ id })), params: { vcc: 3.3, usb_power: 1, script } } as Part,
      { id: "G", kind: "ground", pins: [{ id: "gnd" }], params: {} } as Part,
      ...parts,
    ],
    wires: [wire("U1", "gnd", "G", "gnd"), ...wires],
  } as SimCircuit;
}

interface Board {
  name: string;
  circuit: SimCircuit;
  seconds: number;
  pio?: { pin: string; marker: string; word: number; bits: number };
  polled?: { pin: string; reached: string[]; source: string; periodUs: number; periodMaxUs: number };
  adc?: { pin: string; sense: string; sourceEdges: (t0: number, t1: number) => boolean };
  rc?: RcReference;
}

/**
 * W7-R7f decision 3 (R174): a clock through `resistor` into `capacitor` on a Pico pin, judged against its exact
 * solution instead of classic. The clock's edges fall on the step grid (delay and half period whole steps); an edge
 * at a sample instant is in effect at it (the right limit: the capacitor's voltage continuous, the source and the
 * currents new), the core's rule for both edges. Classic applies a falling edge to the step ending at its instant
 * (one step early) and a rising one to the next step: recorded as a divergence row, classic unchanged.
 */
interface RcReference {
  pin: string;
  source: string;
  resistor: string;
  capacitor: string;
  r: number;
  c: number;
  clock: { frequency: number; delay: number; vHigh: number; vLow: number };
}

/** Classic's Pico with its USB CDC bytes tapped (rp2040.ts keeps them private, capped). Classic itself is unchanged. */
class CdcTapMcu extends RP2040Mcu {
  static last: CdcTapMcu | undefined;
  transcript = "";
  constructor(firmware?: Uint8Array) {
    super(firmware);
    this.tap();
    CdcTapMcu.last = this;
  }
  override reset(): void {
    super.reset();
    this.tap();
  }
  private tap(): void {
    const cdc = (this as unknown as { cdc: { onSerialData?: (buf: Uint8Array) => void } }).cdc;
    const inner = cdc.onSerialData;
    cdc.onSerialData = (buf) => {
      this.transcript += String.fromCharCode(...buf);
      inner?.(buf);
    };
  }
}

const led25 = load("RL", "gp25", 1000);
const ext15 = load("RX", "gp15", 330);
const BOARDS: Board[] = [
  {
    name: "blink",
    seconds: 1.6,
    circuit: pico(
      "from machine import Pin\nimport time\nled = Pin(25, Pin.OUT)\next = Pin(15, Pin.OUT)\nwhile True:\n    led.toggle()\n    ext.value(led.value())\n    time.sleep_ms(100)\n",
      [...led25.parts, ...ext15.parts],
      [...led25.wires, ...ext15.wires],
    ),
  },
  {
    // A button to ground on GP14 with the pad's pull-up, pressed and released by a 5 Hz source behind 1 kohm.
    name: "button-pullup",
    seconds: 1.6,
    polled: { pin: "gp15", reached: ["RX", "U1", "RB", "CK"], source: "CK", periodUs: 1000, periodMaxUs: 1200 },
    circuit: pico(
      "from machine import Pin\nimport time\nb = Pin(14, Pin.IN, Pin.PULL_UP)\nled = Pin(15, Pin.OUT)\nlast = False\np = time.ticks_us()\nwhile True:\n    t = time.ticks_us()\n    v = not b.value()\n    led.value(v)\n    u = time.ticks_us()\n    if v != last:\n        print(p, t, u)\n        last = v\n    p = t\n    time.sleep_ms(1)\n",
      [...ext15.parts, clock("CK", 5, 0.013), resistor("RB", 1000)],
      [...ext15.wires, wire("CK", "gnd", "G", "gnd"), wire("CK", "out", "RB", "a"), wire("RB", "b", "U1", "gp14")],
    ),
  },
  {
    // ADC0 (GP26) on a wiper that moves: a 4 Hz source through 10 kohm into 4.7 uF, a ramp up and down. Each poll
    // prints its sample between two reads of the board clock (the judge's reference, module doc).
    name: "adc-pot",
    seconds: 1.6,
    adc: { pin: "gp15", sense: "gp26", sourceEdges: (t0, t1) => Math.floor((t1 - 0.011) / 0.125) !== Math.floor((t0 - 0.011) / 0.125) },
    rc: { pin: "gp26", source: "CK", resistor: "RW", capacitor: "CW", r: 10_000, c: 4.7e-6, clock: { frequency: 4, delay: 0.011, vHigh: 3.3, vLow: 0 } },
    circuit: pico(
      "from machine import Pin, ADC\nimport time\na = ADC(26)\no = Pin(15, Pin.OUT)\nwhile True:\n    t = time.ticks_us()\n    v = a.read_u16()\n    u = time.ticks_us()\n    o.value(v > 32768)\n    print(t, u, v)\n    time.sleep_ms(2)\n",
      [...ext15.parts, clock("CK", 4, 0.011), resistor("RW", 10_000), capacitor("CW", 4.7e-6)],
      [...ext15.wires, wire("CK", "gnd", "G", "gnd"), wire("CK", "out", "RW", "a"), wire("RW", "b", "U1", "gp26"), wire("CW", "a", "U1", "gp26"), wire("CW", "b", "G", "gnd")],
    ),
  },
  {
    // The REPL banner and the program's output over USB CDC (judged byte for byte, P4), and UART0 TX on GP0 at 1200 baud (IBRD 6510, FBRD 27
    // from clk_peri 125 MHz), set through mem32 as the lock-step's r6-mpy-uart does (machine.UART storms on rp2040js).
    name: "uart-banner",
    seconds: 1.6,
    circuit: pico(
      "from machine import mem32\nimport time\nprint('banner')\nU=0x40034000\nmem32[0x40014004]=2\nmem32[U+0x24]=6510\nmem32[U+0x28]=27\nmem32[U+0x2c]=0x70\nmem32[U+0x30]=0x301\nwhile True:\n    for c in b'Hi':\n        mem32[U]=c\n    time.sleep_ms(40)\n",
      load("RT", "gp0", 10_000).parts,
      load("RT", "gp0", 10_000).wires,
    ),
  },
  {
    // A WS2812 bit stream from the datasheet's PIO program (3.6.2) on GP16, GP15 a marker raised 2 ms before it.
    name: "pio-ws2812",
    seconds: 1.4,
    pio: { pin: "gp16", marker: "gp15", word: 0xa5f00f, bits: 24 },
    circuit: pico(
      [
        "import rp2, time",
        "from machine import Pin",
        "@rp2.asm_pio(sideset_init=rp2.PIO.OUT_LOW, out_shiftdir=rp2.PIO.SHIFT_LEFT, autopull=True, pull_thresh=24)",
        "def ws2812():",
        "    wrap_target()",
        "    label('bitloop')",
        "    out(x, 1).side(0)[3]",
        "    jmp(not_x, 'do_zero').side(1)[2]",
        "    jmp('bitloop').side(1)[2]",
        "    label('do_zero')",
        "    nop().side(0)[2]",
        "    wrap()",
        "sm = rp2.StateMachine(0, ws2812, freq=8000000, sideset_base=Pin(16))",
        "sm.active(1)",
        "m = Pin(15, Pin.OUT)",
        "m.value(1)",
        "time.sleep_ms(2)",
        "sm.put(0xa5f00f << 8)",
        "",
      ].join("\n"),
      [...ext15.parts, ...load("RD", "gp16", 10_000).parts],
      [...ext15.wires, ...load("RD", "gp16", 10_000).wires],
    ),
  },
];

/** R174 divergence rows met on this run (classic off an exact reference), printed after the boards. */
const divergenceRows: string[] = [];
const w0V = (got: number, want: number): number => Math.abs(got - want) / (1e-4 + 1e-3 * Math.abs(want));
const w0I = (got: number, want: number): number => Math.abs(got - want) / (1e-9 + 1e-3 * Math.abs(want));
/**
 * A frame: both engines' readouts at a step end, the pads the circuit saw (classic: the drive states stamped into
 * the step, read before it; core: `picoPadStates`, test-only), and the board's current split per pin (decision 2):
 * `pinI` what each pad draws from `3v3` (classic `GATE_R_OUT` 50 ohm driving HIGH, `RP2040_PULL_R` 65 kohm pulled
 * up; a LOW or a pull-down returns to `gnd`, outside the regulator's branch), `rest` the board's current less them
 * (the idle load and the regulator: the 3v3 net's, so lagged).
 */
type Frame = { netV: Record<string, number>; elementI: Record<string, number>; pinI: Record<string, number>; rest: number; pads: Map<string, string> };
const PAD_OUT_R = 50;
const PAD_PULL_R = 65_000;
const PICO_IDLE_R = 3.3 / 0.025;
function frameOf(netV: Record<string, number>, elementI: Record<string, number>, pads: Map<string, string>, netOfPin: Map<string, string>, v3Net: string): Frame {
  const v3 = netV[v3Net] ?? 0;
  const pinI: Record<string, number> = {};
  let drawn = 0;
  for (const [pin, net] of netOfPin) {
    const pad = pads.get(pin);
    const v = netV[net] ?? 0;
    const i = pad === "out-high" ? (v3 - v) / PAD_OUT_R : pad === "input-pullup" ? (v3 - v) / PAD_PULL_R : 0;
    pinI[pin] = i;
    drawn += i;
  }
  return { netV, elementI, pinI, rest: (elementI["U1"] ?? 0) + drawn, pads };
}

/**
 * The RC's exact solution at every step end (RcReference): v the capacitor node, iC, iR its currents, vs the source.
 * `pulled(k, during)`: whether the pin's 65 kohm pull-down is on during step k (`during`) or at its end sample.
 */
function rcExact(rc: RcReference, steps: number, pulled: (k: number, during: boolean) => boolean): { v: Float64Array; iC: Float64Array; iR: Float64Array; vs: Float64Array } {
  const half = 1 / rc.clock.frequency / 2 / H;
  const first = rc.clock.delay / H;
  if (Math.abs(half - Math.round(half)) > 1e-9 || Math.abs(first - Math.round(first)) > 1e-9) throw new Error("rcExact: the clock's edges are off the step grid");
  const level = (k: number): number => {
    const n = k < Math.round(first) ? 0 : Math.floor((k - Math.round(first)) / Math.round(half)) + 1;
    return n % 2 === 1 ? rc.clock.vHigh : rc.clock.vLow;
  };
  const out = { v: new Float64Array(steps + 1), iC: new Float64Array(steps + 1), iR: new Float64Array(steps + 1), vs: new Float64Array(steps + 1) };
  let v = 0;
  for (let k = 1; k <= steps; k++) {
    // Over (t[k-1], t[k]) the source holds what it showed at t[k-1] (an edge at t[k] is in effect from t[k] on).
    const src = level(k - 1);
    const pd = pulled(k, true);
    const vth = pd ? (src * PAD_PULL_R) / (rc.r + PAD_PULL_R) : src;
    const rth = pd ? (rc.r * PAD_PULL_R) / (rc.r + PAD_PULL_R) : rc.r;
    v = vth + (v - vth) * Math.exp(-H / (rth * rc.c));
    const vs = level(k);
    const iR = (vs - v) / rc.r;
    out.v[k] = v;
    out.vs[k] = vs;
    out.iR[k] = iR;
    out.iC[k] = iR - (pulled(k, false) ? v / PAD_PULL_R : 0);
  }
  return out;
}
interface Result { name: string; verdict: "IDENTICAL" | "AGREES" | "FAIL"; detail: string; classicMs?: number; coreMs?: number }

/** The datasheet judge of a WS2812 burst sampled every `dt` s (module doc). */
function judgeWs2812(t: Float64Array, v: Float64Array, word: number, bits: number): string[] {
  const highs: { start: number; width: number }[] = [];
  let rise: number | null = null;
  for (let i = 1; i < v.length; i++) {
    const was = v[i - 1]! > 1.65;
    const is = v[i]! > 1.65;
    if (is && !was) rise = t[i]!;
    if (!is && was && rise !== null) {
      highs.push({ start: rise, width: t[i]! - rise });
      rise = null;
    }
  }
  const problems: string[] = [];
  if (highs.length !== bits) return [`${highs.length} high pulses, ${bits} bits sent`];
  const tol = 8e-9 + (t[1]! - t[0]!) + 1e-12;
  let decoded = 0;
  highs.forEach((p, i) => {
    const one = Math.abs(p.width - 750e-9) <= tol;
    const zero = Math.abs(p.width - 375e-9) <= tol;
    if (!one && !zero) problems.push(`bit ${i} high ${(p.width * 1e9).toFixed(0)} ns (375 or 750 +- ${(tol * 1e9).toFixed(0)})`);
    decoded = decoded * 2 + (one ? 1 : 0);
    if (i > 0 && Math.abs(p.start - highs[i - 1]!.start - 1250e-9) > tol) problems.push(`bit ${i} starts ${((p.start - highs[i - 1]!.start) * 1e9).toFixed(0)} ns after bit ${i - 1} (1250)`);
  });
  if (decoded !== word) problems.push(`decoded 0x${decoded.toString(16)}, sent 0x${word.toString(16)}`);
  const w = highs.map((p) => Math.round(p.width * 1e9));
  return problems.length ? problems : [`ok: highs ${Math.min(...w)}..${Math.max(...w)} ns, ${bits} bits 0x${decoded.toString(16)}`];
}

function judge(b: Board): Result {
  const seconds = SECONDS ?? b.seconds;
  const steps = Math.round(seconds / H);
  const core = new CoreEngine();
  core.load(b.circuit, undefined, { stepS: H });
  const classic = new SimEngine();
  classic.load(b.circuit);
  const tap = CdcTapMcu.last!;
  const netOf = (component: string, pin: string): string | undefined => {
    const n = core.getNetIdForPin(component, pin);
    return n === undefined || n === null ? undefined : String(n);
  };
  const pinNets = new Map<string, string>();
  const netOfPin = new Map<string, string>();
  for (const pin of PICO_PINS.slice(2)) {
    const net = netOf("U1", pin);
    if (net === undefined) continue;
    netOfPin.set(pin, net);
    if (b.pio && pin === b.pio.pin) continue;
    if (![...pinNets.values()].includes(net)) pinNets.set(pin, net);
  }
  const v3Net = netOf("U1", "3v3")!;
  const elementNets = new Map<string, string[]>();
  for (const c of b.circuit.components) elementNets.set(c.id, c.pins.map((p) => netOf(c.id, p.id)).filter((n): n is string => n !== undefined));
  const pioNet = b.pio ? netOf("U1", b.pio.pin) : undefined;
  const markerNet = b.pio ? netOf("U1", b.pio.marker) : undefined;
  const edges = new Map<string, { classic: number[]; core: number[]; level: { classic: boolean; core: boolean } }>();
  for (const [pin] of pinNets) edges.set(pin, { classic: [], core: [], level: { classic: false, core: false } });
  const crossings = (side: "classic" | "core", netV: Record<string, number>, k: number): void => {
    for (const [pin, net] of pinNets) {
      const e = edges.get(pin)!;
      const high = (netV[net] ?? 0) > 1.65;
      if (high !== e.level[side]) e[side].push(k);
      e.level[side] = high;
    }
  };
  let tClassic = 0;
  let tCore = 0;
  let worstV = 0;
  let worstI = 0;
  let whereV = "";
  let whereI = "";
  let bitEqual = true;
  let compared = 0;
  const skippedFrames: { kk: number; apart: string[] }[] = [];
  // GATE3L, classic's recorded lag (R172 (iv): "drives at most one step late"): a same-step frame that differs is
  // checked against the step classic shows it at, the core at k against classic at k + 1, within the SAME bounds.
  const lagCases: string[] = [];
  let lagFrames = 0;
  // Decision 3: the RC under a fine reference is left out of the classic judge (its node, the clock's, its parts).
  const rcNets = new Set<string>(b.rc ? [netOf("U1", b.rc.pin)!, netOf(b.rc.source, "out")!] : []);
  const rcParts = new Set<string>(b.rc ? [b.rc.source, b.rc.resistor, b.rc.capacitor] : []);
  const corePads: Map<string, string>[] = [];
  const classicPads: Map<string, string>[] = [];
  const rcCore: Frame[] = [];
  const classicFrames: Frame[] = [];
  let selfCheck = 0;
  let selfWhere = "";
  const everDriven = new Set<string>();
  // GATE3L: the steps in which classic's pad state (drive or pull) changed, per pin: the physical step of an edge
  // the board makes, for its listing.
  const padChanged = new Map<string, Set<number>>();
  let coreSerial = "";
  let armedAt: number | null = null;
  let pioVerdict: string[] = [];
  const coreFrames: Frame[] = [];
  type Pending = { kk: number; c: Frame; cur: Frame };
  let pending: Pending | undefined;
  const queued: [Pending, Frame | undefined][] = [];
  let sPrev = new Map<string, string>();
  for (const [pin] of netOfPin) sPrev.set(pin, tap.pinDriveState(pin));
  const isOut = (st: string | undefined) => st === "out-high" || st === "out-low";
  const polledNet = b.polled ? netOf("U1", b.polled.pin) : undefined;
  const polledApartOf = (o: Frame, c: Frame) => polledNet !== undefined && Math.abs((o.netV[polledNet] ?? 0) - (c.netV[polledNet] ?? 0)) > 1;
  const sourceNet = b.polled ? netOf(b.polled.source, "out") : undefined;
  let polledFrames = 0;
  let polledUnjudged = "";
  const skip = (net: string, _o: Frame, _c: Frame) => net === pioNet || rcNets.has(net);
  // The ruled PIO divergence reaches the board's supply current through the PIO pin's load: while the two PIO pins
  // differ, the board's current is not compared either.
  const pioApartOf = (o: Frame, c: Frame) => pioNet !== undefined && Math.abs((o.netV[pioNet] ?? 0) - (c.netV[pioNet] ?? 0)) > 1;
  const skipI = (id: string, o: Frame, c: Frame) => (b.pio && (id === "RD" || (id === "U1" && pioApartOf(o, c)))) || rcParts.has(id);
  // A polled board's frames where the core's polled pin is a logic level from classic's (classic's sleep_ms wakes
  // early, so its pin turns at another step). The circuit has no capacitor or inductor, so a frame is a DC solution
  // set by the pads and the source alone: the reference for the pin's net, the currents it reaches and the board's
  // supply is classic's nearest frame with the same pad states and the same source level.
  const samePads = (x: Frame, y: Frame) => [...netOfPin.keys()].every((pin) => x.pads.get(pin) === y.pads.get(pin));
  const polledRef = (kk: number, o: Frame, c: Frame): Frame | undefined => {
    const fits = (f: Frame | undefined): f is Frame => f !== undefined && samePads(o, f) && Math.abs((f.netV[sourceNet!] ?? NaN) - (o.netV[sourceNet!] ?? NaN)) <= 1e-3;
    for (let d = 0; d < steps; d++) {
      const f = [classicFrames[kk - 1 - d], classicFrames[kk - 1 + d]].find(fits);
      if (!f) continue;
      const elementI = { ...c.elementI };
      for (const id of b.polled!.reached) elementI[id] = f.elementI[id]!;
      return { netV: { ...c.netV, [polledNet!]: f.netV[polledNet!]! }, elementI, pinI: f.pinI, rest: f.rest, pads: f.pads };
    }
    return undefined;
  };
  /** The first reading of `o` outside W0 of `c` (nets, element currents, the board's per-pin split), else undefined. */
  const frameOut = (o: Frame, c: Frame): string | undefined => {
    for (const [net, want] of Object.entries(c.netV)) {
      if (!skip(net, o, c) && !(w0V(o.netV[net] ?? NaN, want) <= 1)) return `${net} core ${o.netV[net]} classic ${want}`;
    }
    for (const [id, want] of Object.entries(c.elementI)) {
      if (!skipI(id, o, c) && !(w0I(o.elementI[id] ?? NaN, want) <= 1)) return `I(${id}) core ${o.elementI[id]} classic ${want}`;
    }
    if (!skipI("U1", o, c)) {
      for (const [pin, want] of Object.entries(c.pinI)) if (!(w0I(o.pinI[pin] ?? NaN, want) <= 1)) return `I(U1:${pin}) core ${o.pinI[pin]} classic ${want}`;
      if (!(w0I(o.rest, c.rest) <= 1)) return `I(U1:rest) core ${o.rest} classic ${c.rest}`;
    }
    return undefined;
  };
  // GATE3L (coordinator ruling): every net and current at the SAME step, core k against classic k (W7-R7e/f's per-net
  // one-step lag is retired); `next` is classic's frame k + 1, for classic's recorded lag.
  const judgeFrame = ({ kk, c: own, cur }: Pending, next: Frame | undefined): void => {
    let c = own;
    if (polledApartOf(cur, own)) {
      polledFrames++;
      const ref = polledRef(kk, cur, own);
      if (ref) c = ref;
      if (!ref || polledApartOf(cur, ref)) polledUnjudged ||= `t=${(kk * H).toFixed(4)}: ${b.polled!.pin} core ${cur.netV[polledNet!]}, ${ref ? `classic's same DC state ${ref.netV[polledNet!]}` : "classic has no frame with these pads and source level"}`;
    }
    const out = frameOut(cur, c);
    if (out !== undefined && next && frameOut(cur, next) === undefined) {
      lagFrames++;
      lagCases.push(`frame t=${(kk * H).toFixed(4)}: ${out}; core = classic at k+1 within W0`);
      return;
    }
    const apart = Object.entries(c.netV).filter(([net, want]) => !skip(net, cur, c) && Math.abs((cur.netV[net] ?? NaN) - want) > 1).map(([net]) => net);
    if (apart.length > 0) {
      skippedFrames.push({ kk, apart });
      return;
    }
    compared++;
    for (const [net, want] of Object.entries(c.netV)) {
      if (skip(net, cur, c)) continue;
      const got = cur.netV[net]!;
      if (!Object.is(got, want)) bitEqual = false;
      const r = w0V(got, want);
      if (!(r <= worstV)) [worstV, whereV] = [r, `t=${(kk * H).toFixed(4)} ${net}: core ${got} classic ${want}`];
    }
    const judgeI = (label: string, got: number, want: number): void => {
      if (!Object.is(got, want)) bitEqual = false;
      const r = w0I(got, want);
      if (!(r <= worstI)) [worstI, whereI] = [r, `t=${(kk * H).toFixed(4)} I(${label}): core ${got} classic ${want}`];
    };
    for (const [id, want] of Object.entries(c.elementI)) {
      if (skipI(id, cur, c)) continue;
      if (id === "U1") {
        // Decision 2: the board's current per pin (each pad's draw from 3v3) and the rest, then whole.
        for (const [pin] of netOfPin) {
          const [got, wantPin] = [cur.pinI[pin]!, c.pinI[pin]!];
          if (got === 0 && wantPin === 0) continue;
          judgeI(`U1:${pin}`, got, wantPin);
        }
        judgeI("U1:rest", cur.rest, c.rest);
      }
      judgeI(id, cur.elementI[id]!, want);
    }
  };
  for (let k = 1; k <= steps; k++) {
    let t0 = performance.now();
    classic.step(H);
    tClassic += performance.now() - t0;
    const c = frameOf({ ...classic.getNetV() }, { ...classic.getElementI() }, sPrev, netOfPin, v3Net);
    classicPads.push(sPrev);
    if (b.rc || b.polled) classicFrames.push(c);
    crossings("classic", c.netV, k);
    t0 = performance.now();
    core.advance(k * H);
    tCore += performance.now() - t0;
    const padsNow = new Map<string, string>(Object.entries(core.picoPadStates()["U1"] ?? {}));
    const cur = frameOf({ ...core.getNetV() }, { ...core.getElementI() }, padsNow, netOfPin, v3Net);
    corePads.push(padsNow);
    if (b.rc) rcCore.push(cur);
    // The split's own check, each engine: the rest is the idle load's V(3v3) / (vcc / idle), to rounding.
    for (const [side, f] of [["classic", c], ["core", cur]] as const) {
      const r = w0I(f.rest, -(f.netV[v3Net] ?? 0) / PICO_IDLE_R);
      if (!(r <= selfCheck)) [selfCheck, selfWhere] = [r, `${side} t=${(k * H).toFixed(4)}: rest ${f.rest} idle ${-(f.netV[v3Net] ?? 0) / PICO_IDLE_R}`];
    }
    coreSerial += core.drainSerialOutput()["U1"] ?? "";
    if (b.adc) coreFrames.push(cur);
    crossings("core", cur.netV, k);
    // Ruling (a): the nets the board loads carry the lag where its pad changes: classic's drive state, judged one
    // frame late so the frame before a change (the core's step that made it) is aligned too.
    const sNow = new Map<string, string>();
    for (const [pin] of netOfPin) {
      const st = tap.pinDriveState(pin);
      sNow.set(pin, st);
      if (st === "out-high" || st === "out-low") everDriven.add(pin);
      if (st !== sPrev.get(pin)) {
        if (!padChanged.has(pin)) padChanged.set(pin, new Set());
        padChanged.get(pin)!.add(k);
      }
    }
    if (pending) queued.push([pending, c]);
    pending = { kk: k, c, cur };
    sPrev = sNow;
    if (b.pio && armedAt === null && (cur.netV[markerNet!] ?? 0) > 1.65) {
      armedAt = k * H;
      core.acquire([pioNet!], armedAt, 4e-9);
    }
    if (armedAt !== null && pioVerdict.length === 0 && k * H >= armedAt + 4e-3) {
      const s = core.takeSamples()!;
      pioVerdict = judgeWs2812(s.t, s.values[pioNet!]!, b.pio!.word, b.pio!.bits);
      core.acquire([pioNet!], 0, 0);
    }
  }
  if (pending) queued.push([pending, undefined]);
  // Judged after the run: a polled board's reference frame may be a later one.
  for (const [frame, next] of queued) judgeFrame(frame, next);
  const problems: string[] = [];
  // GATE3L: every 50 % clock's edge instants over the run (delay, then every half period), for the edge listing.
  const sourceEdges: number[] = [];
  for (const c of b.circuit.components) {
    if (c.kind !== "clock") continue;
    const [f, delay] = [Number(c.params?.frequency), Number(c.params?.delay ?? 0)];
    for (let n = 0; delay + n / (2 * f) <= seconds + 1e-9; n++) sourceEdges.push(delay + n / (2 * f));
  }
  let edgeCount = 0;
  let worstLag = 0;
  let allLagExact = true;
  let classicAdcLag = "";
  let classicPolledLag = "";
  for (const [pin, e] of edges) {
    edgeCount += e.core.length;
    if (pin === b.polled?.pin) {
      // Judged against the source and the board's timer below; classic's offsets are recorded only.
      const offs = e.classic.slice(0, e.core.length).map((kc, i) => kc - e.core[i]!);
      classicPolledLag = `, classic ${pin} ${e.classic.length} edges, ${offs.length ? `${Math.min(...offs)}..${Math.max(...offs)}` : "no"} steps from the core's (not judged: its sleep wakes early)`;
      continue;
    }
    if (e.core.length !== e.classic.length) {
      problems.push(`${pin} edges core ${e.core.length} classic ${e.classic.length} (first core ${e.core.slice(0, 4).map((x) => (x * H).toFixed(4))} classic ${e.classic.slice(0, 4).map((x) => (x * H).toFixed(4))})`);
      continue;
    }
    if (b.adc && pin === b.adc.pin) {
      // Judged against the board's own samples below; classic's offsets are R172's lag, recorded.
      const offs = e.classic.map((kc, i) => kc - e.core[i]!);
      classicAdcLag = offs.length ? `, classic ${b.adc.pin} lag ${Math.min(...offs)}..${Math.max(...offs)} steps (R172)` : "";
      continue;
    }
    // GATE3L: aligned at the same step (0); the window kept as it was: a driven pin's classic edge 0..2 steps
    // later, a passive pin's -1..1. Every edge off 0 is listed (classic's recorded lag is one step on a driven pin).
    const driven = everDriven.has(pin);
    // A clock or pulse source's edge exactly on step k's end (R174's case): the core shows it at k.
    const sourceEdgeAt = (k: number): boolean => sourceEdges.some((t) => Math.abs(t - k * H) <= 1e-9);
    e.classic.forEach((kc, i) => {
      const lag = kc - e.core[i]!;
      if (lag !== 0) {
        allLagExact = false;
        // The physical step: classic's pad change (drive or pull) in the core's step, shown `lag` later; else no
        // pad change of the board's there (the edge is the circuit's: a button, a source).
        const pad = padChanged.get(pin)?.has(e.core[i]!) === true;
        lagCases.push(`${pin} edge ${i} at ${(e.core[i]! * H).toFixed(4)} s: classic ${lag} step(s) later; ${pad ? `classic's pad changed in the core's step${lag === 1 ? " (classic drives one step late)" : " (PAST classic's recorded one-step lag)"}` : `no pad change of the board's in that step: the circuit's edge${sourceEdgeAt(e.core[i]!) ? `, a source's on this step's end (R174: classic shows it in the step its accumulated step time gives)` : rcNets.has(netOfPin.get(pin) ?? "") ? ", the RC decision 3 judges against its exact solution (R174)" : " (PAST classic's recorded one-step lag)"}`}`);
      }
      worstLag = Math.max(worstLag, Math.abs(lag));
      if (driven ? lag < 0 || lag > 2 : Math.abs(lag) > 1) problems.push(`${pin} edge ${i} at ${(e.core[i]! * H).toFixed(4)} s: classic ${lag} steps later`);
    });
  }
  let polledFigures = "";
  if (b.polled) {
    const rule = b.polled;
    const recs = [...coreSerial.matchAll(/^(?:>?OK)?(\d+) (\d+) (\d+)\r$/gm)].map((m) => ({ p: Number(m[1]), t: Number(m[2]), u: Number(m[3]) }));
    const src = b.circuit.components.find((c) => c.id === rule.source)!;
    const delayUs = Math.round(Number(src.params?.delay ?? 0) * 1e6);
    const halfUs = Math.round(5e5 / Number(src.params?.frequency));
    const srcEdgesUs: number[] = [];
    for (let us = delayUs; us <= seconds * 1e6; us += halfUs) srcEdgesUs.push(us);
    const e = edges.get(rule.pin)!;
    // The first change may be the program's first write (the source low, the output high), with no source edge.
    const first = recs[0];
    const initial = first !== undefined && !srcEdgesUs.some((x) => x >= first.p && x <= first.u + 1) ? 1 : 0;
    if (initial && srcEdgesUs.filter((x) => x <= first!.t).length % 2 !== 0) problems.push(`${rule.pin}'s first change at ${first!.t} us follows no source edge and the source is high`);
    // Source edges the program's polls can see: after the first change (or at it), and a poll period before the end.
    const due = first === undefined ? [] : srcEdgesUs.filter((x) => (initial ? x > first.u : x >= first.p) && x <= seconds * 1e6 - rule.periodMaxUs);
    const changes = recs.slice(initial);
    if (due.length < 10) problems.push(`only ${due.length} source edges to judge`);
    if (changes.length !== due.length) problems.push(`${changes.length} changes printed, ${due.length} source edges`);
    if (e.core.length !== recs.length) problems.push(`${rule.pin} edges core ${e.core.length}, changes printed ${recs.length}`);
    let periodLo = Infinity;
    let periodHi = 0;
    let afterHi = 0;
    changes.slice(0, due.length).forEach((r, j) => {
      const x = due[j]!;
      periodLo = Math.min(periodLo, r.t - r.p);
      periodHi = Math.max(periodHi, r.t - r.p);
      afterHi = Math.max(afterHi, r.u - x);
      if (!(r.p <= x && x <= r.u + 1)) problems.push(`source edge ${j} at ${x} us: the change is on the poll ${r.p}..${r.u} us, not the first after it`);
      if (!(r.t - r.p >= rule.periodUs && r.t - r.p <= rule.periodMaxUs)) problems.push(`source edge ${j}: poll period ${r.t - r.p} us outside ${rule.periodUs}..${rule.periodMaxUs}`);
    });
    recs.forEach((r, j) => {
      const k = e.core[j];
      if (k !== undefined && !(k * H >= r.t * 1e-6 - 1e-12 && (k - 1) * H < (r.u + 1) * 1e-6)) problems.push(`${rule.pin} edge ${j} at step ${k}: the board wrote it at ${r.t}..${r.u} us`);
    });
    polledFigures = `, ${rule.pin} ${e.core.length} edges: ${due.length} on the first poll after their source edge (poll period ${periodLo}..${periodHi} us, write at most ${afterHi} us after the source)${initial ? " + the first write" : ""}${classicPolledLag}, ${polledFrames} frames apart from classic (judged against its frame of the same pads and source level)`;
  }
  let adcFigures = "";
  if (b.adc) {
    // The board's own samples: "t u v" lines, t and u the board clock (us) around the read.
    const polls = [...coreSerial.matchAll(/^(?:OK)?(\d+) (\d+) (\d+)\r$/gm)].map((m) => ({ t: Number(m[1]) * 1e-6, u: (Number(m[2]) + 1) * 1e-6, v: Number(m[3]) }));
    const senseNet = netOf("U1", b.adc.sense)!;
    let judgedPolls = 0;
    let sourceEdgePolls = 0;
    for (const p of polls) {
      const k0 = Math.max(1, Math.floor(p.t / H));
      const k1 = Math.min(coreFrames.length, Math.ceil(p.u / H));
      if (k1 < k0) continue;
      if (b.adc.sourceEdges(k0 * H - H, k1 * H)) {
        sourceEdgePolls++;
        continue;
      }
      const counts = coreFrames.slice(k0 - 1, k1).map((f) => Math.round(Math.min(1, Math.max(0, (f.netV[senseNet] ?? 0) / (f.netV[v3Net] ?? 3.3))) * 4095));
      const got = p.v >> 4;
      judgedPolls++;
      if (got < Math.min(...counts) || got > Math.max(...counts)) {
        problems.push(`ADC sample at ${p.t.toFixed(6)} s: ${got} counts, the core's ${b.adc.sense} ${Math.min(...counts)}..${Math.max(...counts)} around it`);
        break;
      }
    }
    const e = edges.get(b.adc.pin)!;
    const want: number[] = [];
    let level = false;
    polls.forEach((p, i) => {
      const high = p.v > 32768;
      if (high !== level) want.push(i);
      level = high;
    });
    if (polls.length < 100) problems.push(`only ${polls.length} ADC polls printed`);
    // The last poll's edge may fall past the run.
    const last = want.length > 0 && polls[want[want.length - 1]!]!.u > steps * H - 2 * H ? 1 : 0;
    if (e.core.length !== want.length && e.core.length !== want.length - last) problems.push(`${b.adc.pin} edges core ${e.core.length}, the samples change ${want.length} times`);
    else {
      e.core.forEach((k, j) => {
        const i = want[j]!;
        const after = polls[i]!.t;
        const before = polls[i + 1]?.t ?? Infinity;
        if (!(k * H >= after && (k - 1) * H < before)) problems.push(`${b.adc!.pin} edge ${j} at step ${k}: not in poll ${i}'s range ${after.toFixed(6)}..${before.toFixed(6)} s`);
      });
    }
    adcFigures = `, ADC polls ${polls.length} (${judgedPolls} samples judged, ${sourceEdgePolls} at a source edge), ${b.adc.pin} edges ${e.core.length} on their polls${classicAdcLag}`;
  } else if (!b.polled && coreSerial !== tap.transcript) {
    let at = 0;
    while (at < coreSerial.length && coreSerial[at] === tap.transcript[at]) at++;
    problems.push(`CDC text differs at byte ${at}: core ${JSON.stringify(coreSerial.slice(at, at + 40))} classic ${JSON.stringify(tap.transcript.slice(at, at + 40))}`);
  }
  // Decision 4: a frame apart only on the ADC-driven pin, inside one of its recorded R172 offsets, is that lag:
  // counted on its own. GATE3L: at the same step the core's edge k and classic's edge show at their own frames.
  let r172Frames = 0;
  if (b.adc) {
    const e = edges.get(b.adc.pin)!;
    const net = netOfPin.get(b.adc.pin)!;
    const spans = e.classic.slice(0, e.core.length).map((kc, i) => [Math.min(e.core[i]!, kc), Math.max(e.core[i]!, kc) - 1] as const);
    r172Frames = skippedFrames.filter((f) => f.apart.every((n) => n === net) && spans.some(([a, z]) => f.kk >= a && f.kk <= z)).length;
  }
  const skipped = skippedFrames.length - r172Frames;
  // Decision 3 (R174): the RC against its exact solution. The core's pad on the RC pin changes somewhere inside the
  // step whose end first shows it: the core is held within W0 of the reference with the change at either end of
  // that step, so of the reference at any instant inside it. Classic's distance (its pads switch on step ends)
  // is the divergence row.
  let rcFigures = "";
  if (b.rc) {
    const rc = b.rc;
    const pulled = (pads: Map<string, string>[], k: number): boolean => {
      const st = pads[k - 1]?.get(rc.pin);
      if (st !== "input-pulldown" && st !== "input") throw new Error(`rcExact: ${rc.pin} shows ${st} at step ${k}`);
      return st === "input-pulldown";
    };
    const early = rcExact(rc, steps, (k) => pulled(corePads, k));
    const late = rcExact(rc, steps, (k, during) => pulled(corePads, during ? Math.max(1, k - 1) : k));
    const classicRef = rcExact(rc, steps, (k) => pulled(classicPads, k));
    // The reference refuses itself unless its two bracketing runs agree within 0.5 W0 everywhere.
    let bracket = 0;
    for (let k = 1; k <= steps; k++) bracket = Math.max(bracket, w0V(early.v[k]!, late.v[k]!), w0I(early.iC[k]!, late.iC[k]!));
    if (bracket > 0.5) problems.push(`R174 reference brackets ${bracket.toFixed(2)} W0 apart`);
    const n2 = netOf("U1", rc.pin)!;
    const nck = netOf(rc.source, "out")!;
    type Worst = { r: number; where: string };
    const core: Worst = { r: 0, where: "" };
    const cls: Worst = { r: 0, where: "" };
    const note = (w: Worst, r: number, where: string) => {
      if (!(r <= w.r)) [w.r, w.where] = [r, where];
    };
    for (let k = 1; k <= steps; k++) {
      const f = rcCore[k - 1]!;
      const t = (k * H).toFixed(4);
      const rows: [string, number, (ref: ReturnType<typeof rcExact>) => number, typeof w0V][] = [
        [rc.pin, f.netV[n2]!, (ref) => ref.v[k]!, w0V],
        [`${rc.source}.out`, f.netV[nck]!, (ref) => ref.vs[k]!, w0V],
        [`I(${rc.capacitor})`, f.elementI[rc.capacitor]!, (ref) => ref.iC[k]!, w0I],
        [`I(${rc.resistor})`, f.elementI[rc.resistor]!, (ref) => ref.iR[k]!, w0I],
        [`I(${rc.source})`, f.elementI[rc.source]!, (ref) => -ref.iR[k]!, w0I],
      ];
      for (const [label, got, ref, w] of rows) {
        note(core, Math.max(w(got, ref(early)), w(got, ref(late))), `t=${t} ${label}: core ${got} reference ${ref(early)}..${ref(late)}`);
      }
      const cf = classicFrames[k - 1]!;
      note(cls, w0V(cf.netV[n2]!, classicRef.v[k]!), `t=${t} ${rc.pin}: classic ${cf.netV[n2]} reference ${classicRef.v[k]}`);
      note(cls, w0I(cf.elementI[rc.capacitor]!, classicRef.iC[k]!), `t=${t} I(${rc.capacitor}): classic ${cf.elementI[rc.capacitor]} reference ${classicRef.iC[k]}`);
    }
    // Where classic put each edge: a frame at the edge's instant showing the new level means the step ending there
    // ran on it (one step early); showing the old one, the next step did (its sample the left limit).
    const tally = { fallAt: 0, fallNext: 0, riseAt: 0, riseNext: 0 };
    for (let k = 1; k <= steps; k++) {
      if (early.vs[k] === early.vs[k - 1] || k === 1) continue;
      const rising = early.vs[k]! > early.vs[k - 1]!;
      const atIt = Math.abs(classicFrames[k - 1]!.netV[nck]! - early.vs[k]!) < 1;
      tally[rising ? (atIt ? "riseAt" : "riseNext") : atIt ? "fallAt" : "fallNext"]++;
    }
    if (core.r > 1) problems.push(`R174: core ${core.r.toFixed(2)} W0 off the exact RC (${core.where})`);
    rcFigures = `, R174 core ${core.r.toFixed(3)} W0 off the exact RC (worst ${core.where}; brackets ${bracket.toFixed(3)} W0 apart)`;
    divergenceRows.push(
      `${b.name}: clock ${rc.source} (R174, classic's edge rule: an edge on a step end lands on the side its accumulated step time puts it, the step ending there or the next): classic ${cls.r.toFixed(2)} W0 off the exact RC (${cls.where}); classic's frame at the edge instant shows the new level for ${tally.fallAt} of ${tally.fallAt + tally.fallNext} falling and ${tally.riseAt} of ${tally.riseAt + tally.riseNext} rising edges (its accumulated step time); core ${core.r.toFixed(3)} W0`,
    );
  }
  if (polledUnjudged) problems.push(polledUnjudged);
  if (worstV > 1) problems.push(`V ${worstV.toFixed(2)} W0 (${whereV})`);
  if (worstI > 1) problems.push(`I ${worstI.toFixed(2)} W0 (${whereI})`);
  if (skipped > 2 * edgeCount + 2) problems.push(`${skipped} frames a logic level apart (edges ${edgeCount})`);
  if (b.pio) {
    if (armedAt === null) problems.push("PIO: the marker never rose on the core");
    else if (!pioVerdict[0]?.startsWith("ok")) problems.push(`PIO vs datasheet: ${pioVerdict.slice(0, 3).join("; ") || "no burst judged"}`);
  }
  if (selfCheck > 1e-3) problems.push(`the per-pin split misses the board's current by ${selfCheck.toExponential(2)} W0 (${selfWhere})`);
  const verdict = problems.length > 0 ? "FAIL" : bitEqual && allLagExact && skipped === 0 && r172Frames === 0 && lagCases.length === 0 && !b.adc && !b.rc && !b.polled ? "IDENTICAL" : "AGREES";
  const cdc = b.adc || b.polled ? "" : `, CDC ${coreSerial === tap.transcript ? "equal" : "differs"} (${tap.transcript.length} bytes, ends ${JSON.stringify(tap.transcript.slice(-24))})`;
  const figures = `V ${worstV.toFixed(3)} W0, I ${worstI.toFixed(3)} W0, edges ${edgeCount} (worst ${worstLag} step(s) apart), skipped ${skipped}/${compared + skippedFrames.length + lagFrames}${b.adc ? ` (+${r172Frames} on ${b.adc.pin}'s R172 offsets)` : ""}, split check ${selfCheck.toExponential(1)} W0${cdc}${adcFigures}${polledFigures}${rcFigures}${b.pio ? `, PIO ${pioVerdict[0] ?? "-"}` : ""}`;
  const lagNote = lagCases.length ? ` | classic's recorded lag: ${lagCases.length} case(s) (${lagFrames} frame(s)): ${lagCases.slice(0, LIST_LAG).join("; ")}` : "";
  const detail = verdict === "FAIL" ? `${problems.slice(0, 4).join("; ")} | ${figures}${lagNote}` : `${figures}${worstV > 0 ? ` | worst V ${whereV}` : ""}${lagNote}`;
  core.dispose();
  return { name: b.name, verdict, detail, classicMs: tClassic / seconds, coreMs: tCore / seconds };
}

async function main(): Promise<void> {
  await initCore();
  setRp2040Module(CdcTapMcu);
  setMcuFirmware("raspberry_pi_pico", new Uint8Array(fs.readFileSync(path.join(repoRoot, "test", "fixtures", "firmware", "pico-micropython.uf2"))));
  const results: Result[] = [];
  for (const b of BOARDS.filter((x) => ONLY === undefined || x.name.includes(ONLY))) {
    let r: Result;
    try {
      r = judge(b);
    } catch (err) {
      r = { name: b.name, verdict: "FAIL", detail: `threw: ${(err instanceof Error ? err.stack ?? err.message : String(err)).split("\n").slice(0, 3).join(" / ")}` };
    }
    results.push(r);
    console.log(`${r.verdict.padEnd(9)} ${r.name.padEnd(14)} ${r.detail}`);
  }
  if (divergenceRows.length > 0) console.log(`\nDIVERGENCE ROWS (R174)\n${divergenceRows.join("\n")}`);
  console.log("\nTIMING (ms of wall time per simulated second)");
  for (const r of results) if (r.classicMs !== undefined) console.log(`${r.name.padEnd(14)} classic ${r.classicMs.toFixed(0).padStart(8)} core ${r.coreMs!.toFixed(0).padStart(8)}`);
  const count = (v: Result["verdict"]): number => results.filter((r) => r.verdict === v).length;
  console.log(`\n${results.length} boards: ${count("IDENTICAL")} IDENTICAL, ${count("AGREES")} AGREES, ${count("FAIL")} FAIL (h ${H})`);
  // Exit explicitly: the engines leave the event loop alive (W7-R7d's runs never returned).
  process.exit(count("FAIL") > 0 ? 1 : 0);
}

void main();
