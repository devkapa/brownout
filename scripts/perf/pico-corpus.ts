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
 * W7-R7e ruling (a): only a net the board drives carries classic's one-step MCU lag (R172's exception): the 3v3 net
 * and the net of every pin classic shows driving (out-high/out-low) at this step or the last, or whose pad state
 * (drive or pull) changes into this step or the next, compare core step k - 1 with classic step k; every other
 * (passive) net compares at the same instant, core step k with classic step k. In a frame where a pad's pull
 * changes (into it or the next), classic's step still has the old pad and the core's the new: that pin's net and
 * every element current are taken at the nearer of the two alignments (the frames counted). An element
 * current is aligned as the lagged nets when it touches one (the board's own current always).
 * THE USB CDC TEXT (W7-R7e P4): the core's (drainSerialOutput, every step) equals classic's byte for byte (classic's
 * `cdc.onSerialData` bytes, tapped by a subclass registered as the Pico module; classic keeps them private).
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
  adc?: { pin: string; sense: string; sourceEdges: (t0: number, t1: number) => boolean };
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
    circuit: pico(
      "from machine import Pin\nimport time\nb = Pin(14, Pin.IN, Pin.PULL_UP)\nled = Pin(15, Pin.OUT)\nwhile True:\n    led.value(not b.value())\n    time.sleep_ms(1)\n",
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

const w0V = (got: number, want: number): number => Math.abs(got - want) / (1e-4 + 1e-3 * Math.abs(want));
const w0I = (got: number, want: number): number => Math.abs(got - want) / (1e-9 + 1e-3 * Math.abs(want));
type Frame = { netV: Record<string, number>; elementI: Record<string, number> };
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
  let skipped = 0;
  let prevCore: Frame | undefined;
  const everDriven = new Set<string>();
  let coreSerial = "";
  let armedAt: number | null = null;
  let pioVerdict: string[] = [];
  const coreFrames: Frame[] = [];
  type Pending = { kk: number; c: Frame; o: Frame | undefined; cur: Frame; sPrev: Map<string, string>; sNow: Map<string, string> };
  let pending: Pending | undefined;
  let changeFrames = 0;
  let sPrev = new Map<string, string>();
  const isOut = (st: string | undefined) => st === "out-high" || st === "out-low";
  const judgeFrame = ({ kk, c, o, cur, sPrev: s0, sNow: s1 }: Pending, s2: Map<string, string>): void => {
    // Driven: the lag. A pad change (pull or drive) into this frame or the next: classic's frame k holds the old
    // pad for its step, the core's the new one, so its net and every current is taken at the nearer alignment.
    const lagged = new Set<string>([v3Net]);
    const either = new Set<string>();
    for (const [pin, net] of netOfPin) {
      const [a, b1, n] = [s0.get(pin), s1.get(pin), s2.get(pin)];
      if (isOut(a) || isOut(b1)) lagged.add(net);
      else if ((s0.size > 0 && a !== b1) || n !== b1) either.add(net);
    }
    const change = either.size > 0;
    if (change) changeFrames++;
    if (o) {
      const coreV = (net: string): number => (lagged.has(net) ? o : cur).netV[net] ?? NaN;
      const skip = (net: string) => net === pioNet;
      if (Object.entries(c.netV).some(([net, want]) => !skip(net) && Math.abs(coreV(net) - want) > 1)) skipped++;
      else {
        compared++;
        for (const [net, want] of Object.entries(c.netV)) {
          if (skip(net)) continue;
          const got = either.has(net) && o && w0V(o.netV[net] ?? NaN, want) < w0V(coreV(net), want) ? o.netV[net]! : coreV(net);
          if (!Object.is(got, want)) bitEqual = false;
          const r = w0V(got, want);
          if (!(r <= worstV)) [worstV, whereV] = [r, `t=${(kk * H).toFixed(4)} ${net}${lagged.has(net) ? " (lagged)" : ""}: core ${got} classic ${want}`];
        }
        // The ruled PIO divergence reaches the board's supply current through the PIO pin's load: while the
        // two PIO pins differ, the board's current is not compared either.
        const pioApart = pioNet !== undefined && Math.abs((o.netV[pioNet] ?? 0) - (c.netV[pioNet] ?? 0)) > 1;
        for (const [id, want] of Object.entries(c.elementI)) {
          if (b.pio && (id === "RD" || (id === "U1" && pioApart))) continue;
          const lag = id === "U1" || (elementNets.get(id) ?? []).some((n) => lagged.has(n));
          const near = change && w0I(o.elementI[id]!, want) < w0I(cur.elementI[id]!, want) ? o : cur;
          const got = (lag ? o : near).elementI[id]!;
          if (!Object.is(got, want)) bitEqual = false;
          const r = w0I(got, want);
          if (!(r <= worstI)) [worstI, whereI] = [r, `t=${(kk * H).toFixed(4)} I(${id})${lag ? " (lagged)" : ""}: core ${got} classic ${want}`];
        }
      }
    }
  };
  for (let k = 1; k <= steps; k++) {
    let t0 = performance.now();
    classic.step(H);
    tClassic += performance.now() - t0;
    const c: Frame = { netV: { ...classic.getNetV() }, elementI: { ...classic.getElementI() } };
    crossings("classic", c.netV, k);
    t0 = performance.now();
    core.advance(k * H);
    tCore += performance.now() - t0;
    const cur: Frame = { netV: { ...core.getNetV() }, elementI: { ...core.getElementI() } };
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
    }
    if (pending) judgeFrame(pending, sNow);
    pending = { kk: k, c, o: prevCore, cur, sPrev, sNow };
    sPrev = sNow;
    prevCore = cur;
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
  if (pending) judgeFrame(pending, pending.sNow);
  const problems: string[] = [];
  let edgeCount = 0;
  let worstLag = 0;
  let allLagExact = true;
  let classicAdcLag = "";
  for (const [pin, e] of edges) {
    edgeCount += e.core.length;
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
    const expect = everDriven.has(pin) ? 1 : 0;
    e.classic.forEach((kc, i) => {
      const lag = kc - e.core[i]!;
      if (lag !== expect) allLagExact = false;
      worstLag = Math.max(worstLag, Math.abs(lag - expect));
      if (Math.abs(lag - expect) > 1) problems.push(`${pin} edge ${i} at ${(e.core[i]! * H).toFixed(4)} s: classic ${lag} steps later (want ${expect})`);
    });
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
  } else if (coreSerial !== tap.transcript) {
    let at = 0;
    while (at < coreSerial.length && coreSerial[at] === tap.transcript[at]) at++;
    problems.push(`CDC text differs at byte ${at}: core ${JSON.stringify(coreSerial.slice(at, at + 40))} classic ${JSON.stringify(tap.transcript.slice(at, at + 40))}`);
  }
  if (worstV > 1) problems.push(`V ${worstV.toFixed(2)} W0 (${whereV})`);
  if (worstI > 1) problems.push(`I ${worstI.toFixed(2)} W0 (${whereI})`);
  if (skipped > 2 * edgeCount + 2) problems.push(`${skipped} frames a logic level apart (edges ${edgeCount})`);
  if (b.pio) {
    if (armedAt === null) problems.push("PIO: the marker never rose on the core");
    else if (!pioVerdict[0]?.startsWith("ok")) problems.push(`PIO vs datasheet: ${pioVerdict.slice(0, 3).join("; ") || "no burst judged"}`);
  }
  const verdict = problems.length > 0 ? "FAIL" : bitEqual && allLagExact && skipped === 0 && !b.adc ? "IDENTICAL" : "AGREES";
  const cdc = b.adc ? "" : `, CDC ${coreSerial === tap.transcript ? "equal" : "differs"} (${tap.transcript.length} bytes, ends ${JSON.stringify(tap.transcript.slice(-24))})`;
  const figures = `V ${worstV.toFixed(3)} W0, I ${worstI.toFixed(3)} W0, edges ${edgeCount} (worst ${worstLag} step off the alignment), skipped ${skipped}/${compared + skipped}, pad-change frames ${changeFrames}${cdc}${adcFigures}${b.pio ? `, PIO ${pioVerdict[0] ?? "-"}` : ""}`;
  const detail = verdict === "FAIL" ? `${problems.slice(0, 4).join("; ")} | ${figures}` : `${figures}${worstV > 0 ? ` | worst V ${whereV}` : ""}`;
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
  console.log("\nTIMING (ms of wall time per simulated second)");
  for (const r of results) if (r.classicMs !== undefined) console.log(`${r.name.padEnd(14)} classic ${r.classicMs.toFixed(0).padStart(8)} core ${r.coreMs!.toFixed(0).padStart(8)}`);
  const count = (v: Result["verdict"]): number => results.filter((r) => r.verdict === v).length;
  console.log(`\n${results.length} boards: ${count("IDENTICAL")} IDENTICAL, ${count("AGREES")} AGREES, ${count("FAIL")} FAIL (h ${H})`);
  // Exit explicitly: the engines leave the event loop alive (W7-R7d's runs never returned).
  process.exit(count("FAIL") > 0 ? 1 : 0);
}

void main();
