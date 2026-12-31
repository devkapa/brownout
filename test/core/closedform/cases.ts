/**
 * CFGATE1 (release blocker 50): RC and RL tails whose answer is known in closed form, written here from first
 * principles (component values below, model resistances cited). The gate (closedform.gate.ts) runs each on the core
 * under `engine: "auto"` at 1 ms, 1/60 s and whole-run frames and holds the readings to these forms; the classic
 * comparison (scripts/core-closedform-classic.ts) runs the same cases on both engines.
 *
 * Model figures the closed forms use:
 * - An MCU board pin drives through GATE_R_OUT = 50 ohm (core/src/digital/power.rs:50, used at :384-385 when the
 *   record has no io_max; the kernel test core/src/mcu/avr/kernel_tests.rs:159 reads 5 * 1000 / 1050 into 1 kohm).
 * - A logic IC's output drives through vs / (4 io_max) clamped to [50, 1000] ohm (power.rs:384): the 74HC04's io_max
 *   is 25 mA (src/parts/default-parts.json, TI SCLS078H), so 5 / 0.1 = 50 ohm at 5 V.
 * - A closed switch is 1 mohm (src/sim/engine/devices/passives.ts switchModel, `0.001`).
 * - The 74HC14's VT+ is 2.7 V at VCC 5 V (default-parts.json `v_t_plus`, scaled with supply; core/src/digital/power.rs
 *   thresholds_for). Delays: 74HC04 9 ns, 74HC14 12 ns (src/parts/datasheet-delays.ts, TI SCLS078H / SCLS085L).
 * - The Uno's ATmega328P runs its cycle 0 at AVR_START_UP_CYCLES = 1,056,398 cycles of 16 MHz after power-up
 *   (src/sim/engine/arduino.ts:121, core/src/mcu/avr/host.rs:82). A pin edge is at the cycle its SBI/CBI writes
 *   (core/src/mcu/avr/instr.rs:755: the write precedes the instruction's second cycle; board.rs:352 stamps
 *   `ev.cycle`); the kernel drives the pin at that cycle / 16 MHz (kernel_tests.rs:144).
 */
import { existsSync, readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { cloneArduinoUnoPins } from "../../../src/circuit/arduino.js";
import type { SimCircuit } from "../../../src/sim/engine/sim-engine.js";

type Component = SimCircuit["components"][number];
type Wire = SimCircuit["wires"][number];

const part = (id: string, kind: string, pins: string[], params: Component["params"] = {}): Component => ({ id, kind, pins: pins.map((p) => ({ id: p })), params });
const wire = (a: string, ap: string, b: string, bp: string): Wire => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });

export const GATE_R_OUT = 50;
export const R_SWITCH = 0.001;
const CLOCK_HZ = 16e6;
const AVR_START_UP_CYCLES = 1_056_398;
const HC_PINS = ["1a", "1y", "2a", "2y", "3a", "3y", "gnd", "4y", "4a", "5y", "5a", "6y", "6a", "vcc"];
const HC04_TPD = 9e-9;
const HC14_TPD = 12e-9;
const HC14_VT_PLUS = 2.7;

/** A reading the closed form predicts: a net voltage (component pin) or an element current (into its first pin). */
export interface Probe {
  readonly label: string;
  readonly t: number;
  readonly v: readonly { readonly at: readonly [string, string]; readonly ref: number }[];
  readonly i: readonly { readonly el: string; readonly ref: number }[];
}

export interface Crossing {
  /** The digital slot that flips (`u/1y`) and the output net the classic comparison watches instead. */
  readonly slot: string;
  readonly outNet: readonly [string, string];
  /** The output's level after the flip (0 or 1) and the time the closed form puts the flip at (crossing + tpd). */
  readonly to: 0 | 1;
  readonly t: number;
  readonly tpd: number;
  /** Tolerance in seconds (see crossingTol). */
  readonly tol: number;
}

export interface ClosedFormCase {
  readonly id: string;
  readonly circuit: SimCircuit;
  /** A switch the host flips at `t` (a frame end in every frame size). */
  readonly flip?: { readonly t: number; readonly component: string; readonly closed: 0 | 1 };
  readonly tau: number;
  /** Where the judged tail starts (the edge) and ends (5 tau, of the slowest mode). */
  readonly tail: readonly [number, number];
  readonly probes: readonly Probe[];
  readonly crossing?: Crossing;
  /** The closed form at any t in the tail, for the classic comparison's dense check (same keys as the probes). */
  readonly at: (t: number) => { v: Record<string, number>; i: Record<string, number> };
}

/** W0 (R172): 100 uV + 1e-3|v|; 1 nA + 1e-3|i|. */
export const w0V = (ref: number): number => 100e-6 + 1e-3 * Math.abs(ref);
export const w0I = (ref: number): number => 1e-9 + 1e-3 * Math.abs(ref);

/**
 * The crossing-time tolerance: the time the closed form takes to move one W0 at the threshold,
 * W0_V(Vth) / |dv/dt|, and at least 1 ns. A reading held to W0 in volts cannot pin a crossing tighter than that, so
 * this is W0 restated in time; the 1 ns floor is the trace's resolution for a step input (an edge at a switch flip).
 */
export const crossingTol = (vth: number, slope: number): number => Math.max(1e-9, w0V(vth) / Math.abs(slope));

const K = [0.1, 1, 3, 5];

/** A first-order tail: x(t) = xInf + (x0 - xInf) e^{-(t - t0)/tau}, piecewise over levels. */
interface Segment { readonly t0: number; readonly x0: number; readonly xInf: number; readonly tau: number }
function piecewise(segments: readonly Segment[]): (t: number) => number {
  return (t) => {
    let s = segments[0]!;
    for (const seg of segments) if (seg.t0 <= t) s = seg;
    return t < s.t0 ? s.x0 : s.xInf + (s.x0 - s.xInf) * Math.exp(-(t - s.t0) / s.tau);
  };
}
function chain(edges: readonly { t: number; xInf: number; tau: number }[], x0 = 0): Segment[] {
  const out: Segment[] = [];
  let x = x0;
  for (const e of edges) {
    if (out.length) {
      const p = out[out.length - 1]!;
      x = p.xInf + (p.x0 - p.xInf) * Math.exp(-(e.t - p.t0) / p.tau);
    }
    out.push({ t0: e.t, x0: x, xInf: e.xInf, tau: e.tau });
  }
  return out;
}

// ─── Uno D8 (PORTB0) ──────────────────────────────────────────────────────────

/**
 * Intel HEX for: DDRB0 = 1, then each segment's SBI/CBI PORTB0 and a busy wait of `waitUs` (L = 4 waitUs loops of
 * SBIW + BRNE, 4 cycles each, the last 3), then a halt loop. Returns the edges' times under `auto` (start-up first).
 */
function unoProgram(segments: readonly { level: 0 | 1; waitUs: number }[]): { hex: string; edges: { t: number; level: 0 | 1 }[] } {
  return unoProgramBits(0x01, segments.map((s) => ({ bit: 0 as const, ...s })));
}

/**
 * unoProgram on PORTB bits 0 (D8) and 5 (D13): DDRB = `ddr`, then each segment's SBI/CBI PORTB, `bit` (2 cycles,
 * the write at its first) and its busy wait. Each edge carries its bit.
 */
function unoProgramBits(ddr: number, segments: readonly { bit: 0 | 5; level: 0 | 1; waitUs: number }[]): { hex: string; edges: { t: number; bit: 0 | 5; level: 0 | 1 }[] } {
  const words = [0xe000 | ((ddr & 0xf0) << 4) | (ddr & 0xf), 0xb904]; // ldi r16, ddr (1 cycle); out DDRB, r16 (1 cycle)
  let cycle = 2;
  const edges: { t: number; bit: 0 | 5; level: 0 | 1 }[] = [];
  for (const { bit, level, waitUs } of segments) {
    words.push((level ? 0x9a28 : 0x9828) | bit); // sbi / cbi PORTB, bit: writes at its first cycle, 2 cycles
    edges.push({ t: (AVR_START_UP_CYCLES + cycle) / CLOCK_HZ, bit, level });
    cycle += 2;
    if (waitUs > 0) {
      const loops = waitUs * 4;
      if (loops > 0xffff) throw new Error("unoProgram: wait too long for a 16-bit loop");
      words.push(0xe000 | ((loops & 0xf0) << 4) | 0x80 | (loops & 0xf), 0xe000 | ((loops >> 4) & 0xf00) | 0x90 | ((loops >> 8) & 0xf));
      words.push(0x9701, 0xf7f1); // sbiw r24, 1; brne back
      cycle += 2 + 4 * loops - 1;
    }
  }
  words.push(0xcfff);
  const bytes = words.flatMap((w) => [w & 0xff, w >> 8]);
  const lines: string[] = [];
  for (let at = 0; at < bytes.length; at += 16) {
    const data = bytes.slice(at, at + 16);
    const record = [data.length, at >> 8, at & 0xff, 0, ...data];
    lines.push(":" + [...record, -record.reduce((s, b) => s + b, 0) & 0xff].map((b) => b.toString(16).toUpperCase().padStart(2, "0")).join(""));
  }
  return { hex: [...lines, ":00000001FF", ""].join("\n"), edges };
}

const R_PD = 10e3;
const par = (a: number, b: number) => (a * b) / (a + b);
/**
 * The Thevenin source D8 and its 10k pull-down present, high and low. From the ideal 5 V the high level is 5 V
 * behind GATE_R_OUT. On USB the 5V rail is the 5 V source behind host + FET 0.27 ohm and F1 0.15 ohm (cold), loaded
 * by the board's idle resistor 5 / 0.045 A (src/core/compile/boards.ts:54-58, :151), so high is that rail's
 * Thevenin behind GATE_R_OUT more. Low is ground behind GATE_R_OUT either way.
 */
function pinThevenin(usb: boolean): { high: { v: number; r: number }; low: { v: number; r: number } } {
  const rs = 0.27 + 0.15, ri = 5 / 0.045;
  const [v5, r5] = usb ? [(5 * ri) / (ri + rs), par(rs, ri)] : [5, 0];
  const rh = r5 + GATE_R_OUT;
  return { high: { v: (v5 * R_PD) / (R_PD + rh), r: par(rh, R_PD) }, low: { v: 0, r: par(GATE_R_OUT, R_PD) } };
}
const R_TH = par(GATE_R_OUT, R_PD);

/**
 * The Uno from an ideal 5 V source on its 5V pin, USB off: on USB the board's rail sits behind 0.42 ohm and its idle
 * load (src/core/compile/boards.ts UNO_USB_HOST_FET_R, UNO_USB_PTC), which a 90 mA pin edge sags by about 0.4 %, so
 * the pin's high level would not be the closed form's 5 V.
 */
function unoBoard(hex: string, usb: boolean, load: Component[], loadWires: Wire[]): SimCircuit {
  const supply = usb ? [] : [part("vs", "voltage_source", ["p", "n"], { voltage: 5 }), part("g", "ground", ["gnd"])];
  const supplyWires = usb ? [] : [wire("vs", "p", "uno", "5v"), wire("vs", "n", "uno", "gnd"), wire("g", "gnd", "uno", "gnd")];
  return {
    components: [
      part("uno", "arduino_uno", cloneArduinoUnoPins().map(({ id }) => id), { vcc: 5, hex, usb_power: usb ? 1 : 0 }),
      ...supply,
      part("pd", "resistor", ["a", "b"], { resistance: R_PD }),
      ...load,
    ],
    wires: [...supplyWires, wire("uno", "d8", "pd", "a"), wire("uno", "gnd", "pd", "b"), ...loadWires],
  };
}

function probesFor(edgeT: number, tau: number, until: number, name: string, ref: (t: number) => Omit<Probe, "label" | "t">, ks: readonly number[] = K): Probe[] {
  return ks.filter((k) => edgeT + k * tau < until).map((k) => ({ label: `${name}+${k}tau`, t: edgeT + k * tau, ...ref(edgeT + k * tau) }));
}

/**
 * RC on D8 (10k pull-down, C to ground): high for `highUs`, then low. tau = (50 || 10k) C low (the nominal tau).
 * `ks`: the probes' multiples of tau after each edge (CAPF3's suggested test reads k = 2..12).
 */
function pinRc(id: string, tau: number, highUs: number, usb = false, ks: readonly number[] = K): ClosedFormCase {
  const C = tau / R_TH;
  const th = pinThevenin(usb);
  const { hex, edges } = unoProgram([{ level: 1, waitUs: highUs }, { level: 0, waitUs: 0 }]);
  const src = (t: number) => (t >= edges[1]!.t || t < edges[0]!.t ? th.low : th.high);
  const v = piecewise(chain(edges.map((e) => { const s = e.level ? th.high : th.low; return { t: e.t, xInf: s.v, tau: s.r * C }; })));
  const i = (t: number) => (src(t).v - v(t)) / src(t).r;
  const at = (t: number) => ({ v: { "c.a": v(t) }, i: { c: i(t) } });
  const ref = (t: number) => ({ v: [{ at: ["c", "a"] as const, ref: v(t) }], i: [{ el: "c", ref: i(t) }] });
  const fall = edges[1]!.t;
  return {
    id,
    circuit: unoBoard(hex, usb, [part("c", "capacitor", ["a", "b"], { capacitance: C })], [wire("uno", "d8", "c", "a"), wire("uno", "gnd", "c", "b")]),
    tau,
    tail: [fall, fall + 5 * tau],
    probes: [...probesFor(edges[0]!.t, tau, fall, "rise", ref, ks), ...probesFor(fall, tau, Infinity, "fall", ref, ks)],
    at,
  };
}

/** RL on D8: L then 100 ohm to ground. tau = L / ((50 || 10k) + 100); the pin node reads V_TH - R_TH i. */
function pinRl(id: string, tau: number, highUs: number): ClosedFormCase {
  const R = 100;
  const L = tau * (R_TH + R);
  const { hex, edges } = unoProgram([{ level: 1, waitUs: highUs }, { level: 0, waitUs: 0 }]);
  const V_TH = pinThevenin(false).high.v;
  const i = piecewise(chain(edges.map((e) => ({ t: e.t, xInf: e.level ? V_TH / (R_TH + R) : 0, tau }))));
  const level = (t: number) => (t >= edges[1]!.t ? 0 : t >= edges[0]!.t ? V_TH : 0);
  const at = (t: number) => ({ v: { "uno.d8": level(t) - R_TH * i(t) }, i: { l: i(t) } });
  const ref = (t: number) => ({ v: [{ at: ["uno", "d8"] as const, ref: level(t) - R_TH * i(t) }], i: [{ el: "l", ref: i(t) }] });
  const fall = edges[1]!.t;
  return {
    id,
    circuit: unoBoard(hex, false, [part("l", "inductor", ["a", "b"], { inductance: L }), part("r", "resistor", ["a", "b"], { resistance: R })], [
      wire("uno", "d8", "l", "a"), wire("l", "b", "r", "a"), wire("r", "b", "uno", "gnd"),
    ]),
    tau,
    tail: [fall, fall + 5 * tau],
    probes: [...probesFor(edges[0]!.t, tau, fall, "rise", ref), ...probesFor(fall, tau, Infinity, "fall", ref)],
    at,
  };
}

// ─── EXACT-R0: USB Uno, RC on D8 and an LED through a resistor on D13 ────────────

/** The LED (src/core/compile/leds.ts: vf, n, iRated, rs; core/src/devices/led.rs JunctionLaw::at) and its resistor. */
export const USB_LED = { vf: 1.8, n: 2, iRated: 0.02, rs: 1.6, rSeries: 330 } as const;

/**
 * One USB-LED case: the board of pinRc on USB (D8, 10k pull-down, C to ground) plus D13 into USB_LED.rSeries and
 * the LED to ground. `toggle` false: D13 goes high just before D8 rises and stays high (the LED steady on); true:
 * D13 also goes low 0.5 tau after each D8 edge and high again 2 tau after it, so the LED's load steps the rail inside
 * both tails. The reference is ngspice (scripts/core-closedform-ngspice.ts writes ngspice-usb-led.json from
 * usbLedDeck), not a closed form: the LED is a junction on the rail the RC's pin hangs from.
 */
export interface UsbLedSpec {
  readonly id: string;
  readonly tau: number;
  readonly C: number;
  readonly hex: string;
  readonly edges: readonly { t: number; bit: 0 | 5; level: 0 | 1 }[];
  readonly rise: number;
  readonly fall: number;
  readonly probes: readonly { label: string; t: number }[];
}

export function usbLedSpec(id: string, tau: number, toggle: boolean): UsbLedSpec {
  const C = tau / R_TH;
  const u = (k: number) => Math.round((k * tau) / 1e-6); // tau in whole microseconds of busy wait
  const segs: { bit: 0 | 5; level: 0 | 1; waitUs: number }[] = toggle
    ? [{ bit: 5, level: 1, waitUs: 0 }, { bit: 0, level: 1, waitUs: u(0.5) }, { bit: 5, level: 0, waitUs: u(1.5) }, { bit: 5, level: 1, waitUs: u(8) },
      { bit: 0, level: 0, waitUs: u(0.5) }, { bit: 5, level: 0, waitUs: u(1.5) }, { bit: 5, level: 1, waitUs: 0 }]
    : [{ bit: 5, level: 1, waitUs: 0 }, { bit: 0, level: 1, waitUs: u(10) }, { bit: 0, level: 0, waitUs: 0 }];
  const { hex, edges } = unoProgramBits(0x21, segs);
  const d8 = edges.filter((e) => e.bit === 0);
  const [rise, fall] = [d8[0]!.t, d8[1]!.t];
  const probes = [...K.filter((k) => rise + k * tau < fall).map((k) => ({ label: `rise+${k}tau`, t: rise + k * tau })), ...K.map((k) => ({ label: `fall+${k}tau`, t: fall + k * tau }))];
  return { id, tau, C, hex, edges, rise, fall, probes };
}

/** The readings each USB-LED probe holds: the RC node and current, the board's 5V rail and the LED's current. */
export const USB_LED_READINGS = ["c.a", "c", "uno.5v", "led"] as const;
type UsbLedReading = (typeof USB_LED_READINGS)[number];

/**
 * The ngspice deck of a USB-LED case, in time shifted by `shift` (ngspice starts 1 us before the first edge; the AVR
 * start-up before it holds every pin as an input, so the capacitor is at 0 and the LED off). The rail: 5 V behind
 * host + FET 0.27 and F1 0.15 ohm, loaded by the idle resistor 5 / 0.045 (src/core/compile/boards.ts:54-58). A pin is
 * its level times the rail behind GATE_R_OUT (core/src/digital/power.rs:50; low is ground behind it); a high pin's
 * current is drawn from the rail (`bi8`, `bi13`), a low pin's sinks to ground. The LED is the
 * core's Shockley law behind its series resistance: Is = iRated e^(-(vf - iRated rs) / (n Vt)) at 25 C (led.rs JunctionLaw::at_with_r), with ngspice's 1e-12 S gmin
 * as the core's GMIN_D. The 0 V sources read the capacitor's and the LED's currents into their first pins.
 */
export function usbLedDeck(spec: UsbLedSpec): { deck: string; shift: number } {
  const shift = spec.edges[0]!.t - 1e-6;
  const vt = 8.617_333_262_145e-5 * 298.15;
  const is = USB_LED.iRated * Math.exp(-(USB_LED.vf - USB_LED.iRated * USB_LED.rs) / (USB_LED.n * vt));
  const pwl = (bit: 0 | 5) => {
    const pts = ["0 0"];
    let level = 0;
    for (const e of spec.edges.filter((x) => x.bit === bit)) {
      const t = e.t - shift;
      // A 1 ns edge centred on the pin's instant (ngspice's step control stalls on a 1 ps edge into the rail's
      // current-drawing source); half of it is 1e-5 of the 50 us tau, inside W0's 1e-3.
      pts.push(`${(t - 0.5e-9).toPrecision(17)} ${level}`, `${(t + 0.5e-9).toPrecision(17)} ${e.level}`);
      level = e.level;
    }
    return pts.join(" ");
  };
  const end = spec.fall + 5 * spec.tau - shift + 1e-6;
  const tmax = spec.tau / 2000;
  const lines = [
    `* ${spec.id}: Uno on USB, RC on D8, LED on D13 (EXACT-R0)`,
    "vusb host 0 5",
    "rsrc host v5 0.42",
    `ridle v5 0 ${(5 / 0.045).toPrecision(17)}`,
    "vc8 c8 0 pwl(" + pwl(0) + ")",
    "vc13 c13 0 pwl(" + pwl(5) + ")",
    "b8 p8x 0 v = v(c8) * v(v5)",
    "vm8 p8x p8 0",
    "bi8 v5 0 i = v(c8) * i(vm8)",
    `r8 p8 d8 ${GATE_R_OUT}`,
    `rpd d8 0 ${R_PD}`,
    "vic d8 ca 0",
    `c1 ca 0 ${spec.C.toPrecision(17)}`,
    "b13 p13x 0 v = v(c13) * v(v5)",
    "vm13 p13x p13 0",
    "bi13 v5 0 i = v(c13) * i(vm13)",
    `r13 p13 d13 ${GATE_R_OUT}`,
    `rl d13 lb ${USB_LED.rSeries}`,
    "vil lb la 0",
    "d1 la 0 dled",
    `.model dled d(is=${is.toPrecision(17)} n=${USB_LED.n} rs=${USB_LED.rs})`,
    ".options tnom=25 reltol=1e-7 abstol=1e-13 vntol=1e-9 gmin=1e-12",
    ".temp 25",
    ".ic v(ca)=0",
    `.tran ${tmax.toPrecision(6)} ${end.toPrecision(17)} 0 ${tmax.toPrecision(6)} uic`,
    ".end",
  ];
  return { deck: lines.join("\n") + "\n", shift };
}

interface UsbLedReference {
  readonly id: string;
  readonly deck: string;
  readonly ngspiceVersion: string;
  readonly probes: Record<string, Record<UsbLedReading, number>>;
  /** The tail on a uniform grid (t0, dt): only the classic comparison's dense check reads it, interpolated. */
  readonly grid: { readonly t0: number; readonly dt: number } & Record<UsbLedReading, number[]>;
}

const USB_LED_REF = fileURLToPath(new URL("./ngspice-usb-led.json", import.meta.url));
const usbLedRefs: Record<string, UsbLedReference> = existsSync(USB_LED_REF) ? (JSON.parse(readFileSync(USB_LED_REF, "utf8")) as Record<string, UsbLedReference>) : {};

function usbLedCase(id: string, tau: number, toggle: boolean): ClosedFormCase {
  const spec = usbLedSpec(id, tau, toggle);
  const ref = usbLedRefs[id];
  const value = (label: string, r: UsbLedReading) => ref?.probes[label]?.[r] ?? Number.NaN;
  const atGrid = (t: number, r: UsbLedReading) => {
    if (!ref) return Number.NaN;
    const x = (t - ref.grid.t0) / ref.grid.dt, k = Math.min(Math.max(Math.floor(x), 0), ref.grid[r].length - 2);
    return ref.grid[r][k]! + (x - k) * (ref.grid[r][k + 1]! - ref.grid[r][k]!);
  };
  return {
    id,
    circuit: unoBoard(spec.hex, true, [
      part("c", "capacitor", ["a", "b"], { capacitance: spec.C }),
      part("rl", "resistor", ["a", "b"], { resistance: USB_LED.rSeries }),
      part("led", "led", ["a", "k"], { vf: USB_LED.vf, n: USB_LED.n, iRated: USB_LED.iRated, rs: USB_LED.rs }),
    ], [wire("uno", "d8", "c", "a"), wire("uno", "gnd", "c", "b"), wire("uno", "d13", "rl", "a"), wire("rl", "b", "led", "a"), wire("led", "k", "uno", "gnd")]),
    tau,
    tail: [spec.fall, spec.fall + 5 * tau],
    probes: spec.probes.map(({ label, t }) => ({
      label,
      t,
      v: [{ at: ["c", "a"] as const, ref: value(label, "c.a") }, { at: ["uno", "5v"] as const, ref: value(label, "uno.5v") }],
      i: [{ el: "c", ref: value(label, "c") }, { el: "led", ref: value(label, "led") }],
    })),
    at: (t) => ({ v: { "c.a": atGrid(t, "c.a"), "uno.5v": atGrid(t, "uno.5v") }, i: { c: atGrid(t, "c"), led: atGrid(t, "led") } }),
  };
}

// ─── An ideal 5 V source and a switch the host closes at t = 0 ────────────────

const source = [part("v", "voltage_source", ["p", "n"], { voltage: 5 }), part("g", "ground", ["gnd"]), part("sw", "switch", ["a", "b"], { closed: 0 })];
const sourceWires = [wire("g", "gnd", "v", "n"), wire("v", "p", "sw", "a")];

/** 5 V, switch, R, C to ground; the switch closes at 0. v = 5 (1 - e^{-t/tau}), tau = (R + 1 mohm) C. */
function switchRc(id: string, R: number, C: number): ClosedFormCase {
  const tau = (R + R_SWITCH) * C;
  const at = (t: number) => ({ v: { "c.a": 5 * (1 - Math.exp(-t / tau)) }, i: { c: (5 / (R + R_SWITCH)) * Math.exp(-t / tau) } });
  return {
    id,
    circuit: {
      components: [...source, part("r", "resistor", ["a", "b"], { resistance: R }), part("c", "capacitor", ["a", "b"], { capacitance: C })],
      wires: [...sourceWires, wire("sw", "b", "r", "a"), wire("r", "b", "c", "a"), wire("c", "b", "v", "n")],
    },
    flip: { t: 0, component: "sw", closed: 1 },
    tau,
    tail: [0, 5 * tau],
    probes: K.map((k) => { const a = at(k * tau); return { label: `close+${k}tau`, t: k * tau, v: [{ at: ["c", "a"], ref: a.v["c.a"]! }], i: [{ el: "c", ref: a.i.c! }] }; }),
    at,
  };
}

/** 5 V, switch, R, L to ground; closes at 0. i = 5/R' (1 - e^{-t/tau}), v_L = 5 e^{-t/tau}, tau = L / R'. */
function switchRl(id: string, R: number, L: number): ClosedFormCase {
  const Rt = R + R_SWITCH;
  const tau = L / Rt;
  const at = (t: number) => ({ v: { "l.a": 5 * Math.exp(-t / tau) }, i: { l: (5 / Rt) * (1 - Math.exp(-t / tau)) } });
  return {
    id,
    circuit: {
      components: [...source, part("r", "resistor", ["a", "b"], { resistance: R }), part("l", "inductor", ["a", "b"], { inductance: L })],
      wires: [...sourceWires, wire("sw", "b", "r", "a"), wire("r", "b", "l", "a"), wire("l", "b", "v", "n")],
    },
    flip: { t: 0, component: "sw", closed: 1 },
    tau,
    tail: [0, 5 * tau],
    probes: K.map((k) => { const a = at(k * tau); return { label: `close+${k}tau`, t: k * tau, v: [{ at: ["l", "a"], ref: a.v["l.a"]! }], i: [{ el: "l", ref: a.i.l! }] }; }),
    at,
  };
}

/**
 * 5 V, switch, R1 to node 1 (C1 to ground), R2 to node 2 (C2 to ground); closes at 0, both capacitors empty.
 * dx/dt = A x + b with x = (v1, v2), A = [[-(g1+g2)/C1, g2/C1], [g2/C2, -g2/C2]], g1 = 1/(R1 + 1 mohm), g2 = 1/R2.
 * The steady state is (5, 5); x(t) = 5 + sum_k c_k e^{lambda_k t} u_k over A's eigenpairs (real, distinct: A is
 * similar to a symmetric matrix), with c from x(0) = 0. Currents: i1 = C1 dv1/dt, i2 = C2 dv2/dt.
 */
function switch2c(id: string, R1: number, C1: number, R2: number, C2: number): ClosedFormCase {
  const g1 = 1 / (R1 + R_SWITCH), g2 = 1 / R2;
  const a = -(g1 + g2) / C1, b = g2 / C1, c = g2 / C2, d = -g2 / C2;
  const tr = a + d, det = a * d - b * c, disc = Math.sqrt((tr * tr) / 4 - det);
  const lam = [tr / 2 + disc, tr / 2 - disc];
  // Eigenvector for lambda: (b, lambda - a). Solve c1 u1 + c2 u2 = -(5, 5).
  const u = lam.map((l) => [b, l - a] as const);
  const D = u[0]![0] * u[1]![1] - u[1]![0] * u[0]![1];
  const k1 = (-5 * u[1]![1] + 5 * u[1]![0]) / D;
  const k2 = (-5 * u[0]![0] + 5 * u[0]![1]) / D;
  const kk = [k1, k2];
  const x = (t: number, j: 0 | 1) => 5 + kk[0]! * Math.exp(lam[0]! * t) * u[0]![j] + kk[1]! * Math.exp(lam[1]! * t) * u[1]![j];
  const dx = (t: number, j: 0 | 1) => kk[0]! * lam[0]! * Math.exp(lam[0]! * t) * u[0]![j] + kk[1]! * lam[1]! * Math.exp(lam[1]! * t) * u[1]![j];
  const tau = -1 / lam[0]!; // the slow mode
  const at = (t: number) => ({ v: { "c1.a": x(t, 0), "c2.a": x(t, 1) }, i: { c1: C1 * dx(t, 0), c2: C2 * dx(t, 1) } });
  return {
    id,
    circuit: {
      components: [...source, part("r1", "resistor", ["a", "b"], { resistance: R1 }), part("c1", "capacitor", ["a", "b"], { capacitance: C1 }),
        part("r2", "resistor", ["a", "b"], { resistance: R2 }), part("c2", "capacitor", ["a", "b"], { capacitance: C2 })],
      wires: [...sourceWires, wire("sw", "b", "r1", "a"), wire("r1", "b", "c1", "a"), wire("c1", "b", "v", "n"),
        wire("c1", "a", "r2", "a"), wire("r2", "b", "c2", "a"), wire("c2", "b", "v", "n")],
    },
    flip: { t: 0, component: "sw", closed: 1 },
    tau,
    tail: [0, 5 * tau],
    probes: K.map((k) => {
      const r = at(k * tau);
      return { label: `close+${k}tau`, t: k * tau, v: [{ at: ["c1", "a"], ref: r.v["c1.a"]! }, { at: ["c2", "a"], ref: r.v["c2.a"]! }], i: [{ el: "c1", ref: r.i.c1! }, { el: "c2", ref: r.i.c2! }] };
    }),
    at,
  };
}

// ─── EXACT-R2: RC networks with more than one capacitor ───────────────────────

/** Solves `m x = r` (Gaussian elimination, partial pivoting); `m` is n x n row-major nested. */
function solveDense(m: readonly (readonly number[])[], r: readonly number[]): number[] {
  const n = r.length;
  const a = m.map((row, i) => [...row, r[i]!]);
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let k = c + 1; k < n; k++) if (Math.abs(a[k]![c]!) > Math.abs(a[p]![c]!)) p = k;
    [a[c], a[p]] = [a[p]!, a[c]!];
    for (let k = c + 1; k < n; k++) {
      const f = a[k]![c]! / a[c]![c]!;
      for (let j = c; j <= n; j++) a[k]![j]! -= f * a[c]![j]!;
    }
  }
  const x = new Array<number>(n).fill(0);
  for (let c = n - 1; c >= 0; c--) {
    let s = a[c]![n]!;
    for (let j = c + 1; j < n; j++) s -= a[c]![j]! * x[j]!;
    x[c] = s / a[c]![c]!;
  }
  return x;
}

/** Cyclic Jacobi on a symmetric matrix: `s = q diag(lam) q^T`, q orthogonal (accurate for equal or near-equal eigenvalues). */
function jacobiEigen(s0: readonly (readonly number[])[]): { lam: number[]; q: number[][] } {
  const n = s0.length;
  const s = s0.map((r) => [...r]);
  const q: number[][] = s0.map((_, i) => s0.map((_, j) => (i === j ? 1 : 0)));
  for (let sweep = 0; sweep < 100; sweep++) {
    let off = 0;
    for (let i = 0; i < n; i++) for (let j = i + 1; j < n; j++) off += s[i]![j]! ** 2;
    if (off === 0) break;
    for (let p = 0; p < n; p++) for (let r = p + 1; r < n; r++) {
      if (s[p]![r] === 0) continue;
      const theta = (s[r]![r]! - s[p]![p]!) / (2 * s[p]![r]!);
      const t = Math.sign(theta || 1) / (Math.abs(theta) + Math.sqrt(theta * theta + 1));
      const c = 1 / Math.sqrt(t * t + 1), sn = t * c;
      for (let k = 0; k < n; k++) {
        const skp = s[k]![p]!, skr = s[k]![r]!;
        s[k]![p] = c * skp - sn * skr;
        s[k]![r] = sn * skp + c * skr;
      }
      for (let k = 0; k < n; k++) {
        const spk = s[p]![k]!, srk = s[r]![k]!;
        s[p]![k] = c * spk - sn * srk;
        s[r]![k] = sn * spk + c * srk;
      }
      for (let k = 0; k < n; k++) {
        const qkp = q[k]![p]!, qkr = q[k]![r]!;
        q[k]![p] = c * qkp - sn * qkr;
        q[k]![r] = sn * qkp + c * qkr;
      }
    }
  }
  return { lam: s.map((r, i) => r[i]!), q };
}

/**
 * A linear RC network from empty capacitors: free nodes with the nodal conductance matrix `g` (symmetric) and the
 * injection `j` the fixed sources push into them; capacitor `caps[k]` farads from node k to ground, or null for a
 * node with none. With the capless nodes eliminated (Kron), `C v' = -G v + J` in the capacitor nodes' voltages,
 * `G` symmetric positive definite, so `v(t) = v_inf + C^-1/2 Q e^(-L t) Q^T C^1/2 (0 - v_inf)` with
 * `C^-1/2 G C^-1/2 = Q L Q^T` (Jacobi: orthogonal Q, so equal and near-equal rates lose nothing). Returns each free
 * node's voltage and each capacitor's current into its node-side pin (`C v'`), and the slowest time constant.
 */
function rcNetwork(g: readonly (readonly number[])[], j: readonly number[], caps: readonly (number | null)[]): { tauSlow: number; tauFast: number; at: (t: number) => { v: number[]; i: number[] } } {
  const cn = caps.flatMap((c, k) => (c === null ? [] : [k]));
  const an = caps.flatMap((c, k) => (c === null ? [k] : []));
  const sub = (rows: number[], cols: number[]) => rows.map((r) => cols.map((c) => g[r]![c]!));
  // Gaa^-1 applied to each column of Gac and to Ja.
  const gaaInv = (rhs: number[]) => (an.length ? solveDense(sub(an, an), rhs) : []);
  const gac = sub(an, cn);
  const x = cn.map((_, k) => gaaInv(an.map((_, r) => gac[r]![k]!)));
  const ja = gaaInv(an.map((a) => j[a]!));
  const gr = cn.map((r, ri) => cn.map((c, ci) => g[r]![c]! - an.reduce((s, a, ai) => s + g[r]![a]! * x[ci]![ai]!, 0)));
  const jr = cn.map((r) => j[r]! - an.reduce((s, a, ai) => s + g[r]![a]! * ja[ai]!, 0));
  const vinf = solveDense(gr, jr);
  const sq = cn.map((k) => Math.sqrt(caps[k]!));
  const { lam, q } = jacobiEigen(gr.map((row, r) => row.map((v, c) => v / (sq[r]! * sq[c]!))));
  const n = cn.length;
  const z0 = lam.map((_, m) => -cn.reduce((s, _, r) => s + q[r]![m]! * sq[r]! * vinf[r]!, 0));
  const tauSlow = 1 / Math.min(...lam);
  const tauFast = 1 / Math.max(...lam);
  const at = (t: number) => {
    const e = lam.map((l, m) => Math.exp(-l * t) * z0[m]!);
    const vc = cn.map((_, r) => vinf[r]! + q[r]!.reduce((s, qv, m) => s + qv * e[m]!, 0) / sq[r]!);
    const ic = cn.map((_, r) => sq[r]! * q[r]!.reduce((s, qv, m) => s - qv * lam[m]! * e[m]!, 0));
    const va = an.map((a) => a).map((_, ai) => ja[ai]! - cn.reduce((s, _, ci) => s + x[ci]![ai]! * vc[ci]!, 0));
    const v = new Array<number>(caps.length).fill(0);
    const i = new Array<number>(caps.length).fill(0);
    cn.forEach((k, r) => { v[k] = vc[r]!; i[k] = ic[r]!; });
    an.forEach((k, ai) => { v[k] = va[ai]!; });
    void n;
    return { v, i };
  };
  return { tauSlow, tauFast, at };
}

/**
 * A network case: node names, resistors `[a, b, ohms]` between them ("gnd" ground, "src" the switch's far side, the
 * 5 V source behind the 1 mohm closed switch), capacitors `[node, farads]` to ground; the switch closes at 0. Probes
 * at k tau of the slowest mode read every capacitor's node voltage and current, and at `fastKs` multiples of the
 * fastest mode's.
 */
function rcNetCase(id: string, nodes: readonly string[], res: readonly (readonly [string, string, number])[], capsIn: readonly (readonly [string, number])[], ks: readonly number[] = K, fastKs: readonly number[] = []): ClosedFormCase {
  const all = ["sw", ...nodes];
  const idx = (name: string) => all.indexOf(name);
  const n = all.length;
  const g = all.map(() => new Array<number>(n).fill(0));
  const j = new Array<number>(n).fill(0);
  const branch = (a: number, b: number, cond: number) => {
    if (a >= 0) g[a]![a]! += cond;
    if (b >= 0) g[b]![b]! += cond;
    if (a >= 0 && b >= 0) { g[a]![b]! -= cond; g[b]![a]! -= cond; }
  };
  branch(idx("sw"), -1, 1 / R_SWITCH);
  j[idx("sw")]! += 5 / R_SWITCH;
  res.forEach(([a, b, r]) => branch(a === "src" ? idx("sw") : idx(a), b === "gnd" ? -1 : idx(b), 1 / r));
  const caps = all.map((name) => capsIn.find(([c]) => c === name)?.[1] ?? null);
  const net = rcNetwork(g, j, caps);
  const tau = net.tauSlow;
  const capIds = capsIn.map((_, k) => `c${k + 1}`);
  const at = (t: number) => {
    const r = net.at(t);
    const v: Record<string, number> = {}, i: Record<string, number> = {};
    capsIn.forEach(([node], k) => { v[`${capIds[k]}.a`] = r.v[idx(node)]!; i[capIds[k]!] = r.i[idx(node)]!; });
    return { v, i };
  };
  // Every node is a resistor pin; each net is joined to the first pin that names it.
  const comps: Component[] = [...source];
  const wires: Wire[] = [...sourceWires];
  const first = new Map<string, readonly [string, string]>([["src", ["sw", "b"]], ["gnd", ["v", "n"]]]);
  const join = (net: string, c: string, p: string) => {
    const f = first.get(net);
    if (f) wires.push(wire(f[0], f[1], c, p));
    else first.set(net, [c, p]);
  };
  res.forEach(([a, b, r], k) => { comps.push(part(`r${k + 1}`, "resistor", ["a", "b"], { resistance: r })); join(a, `r${k + 1}`, "a"); join(b, `r${k + 1}`, "b"); });
  capsIn.forEach(([node, c], k) => { comps.push(part(capIds[k]!, "capacitor", ["a", "b"], { capacitance: c })); join(node, capIds[k]!, "a"); join("gnd", capIds[k]!, "b"); });
  return {
    id,
    circuit: { components: comps, wires },
    flip: { t: 0, component: "sw", closed: 1 },
    tau,
    tail: [0, 5 * tau],
    probes: [...fastKs.map((k) => [`close+${k}tauFast`, k * net.tauFast] as const), ...ks.map((k) => [`close+${k}tau`, k * tau] as const)].map(([label, t]) => {
      const r = at(t);
      return { label, t, v: capIds.map((c) => ({ at: [c, "a"] as const, ref: r.v[`${c}.a`]! })), i: capIds.map((c) => ({ el: c, ref: r.i[c]! })) };
    }),
    at,
  };
}

/**
 * The design's round-1 shape on a free supply (EXACT1 DESIGN section 8): the USB Uno's 5V rail (5 V behind 0.42 ohm,
 * the idle load 5 / 0.045 A, as pinThevenin), a switch from the 5V pin into R1, C1, then R2, C2 to GND; the switch
 * closes at 0. The board's MCU has its supply on that rail and drives nothing (DDRB 0, start-up runs past the tail),
 * so the partition holds a free IC supply and no pin branch. Closed form: rcNetwork with the rail a capless node.
 */
function usbRail2c(id: string, R1: number, C1: number, R2: number, C2: number): ClosedFormCase {
  const rs = 0.27 + 0.15, ri = 5 / 0.045;
  // Nodes: 0 the rail, 1 the switch's far side, 2 C1's node, 3 C2's node.
  const g = [
    [1 / rs + 1 / ri + 1 / R_SWITCH, -1 / R_SWITCH, 0, 0],
    [-1 / R_SWITCH, 1 / R_SWITCH + 1 / R1, -1 / R1, 0],
    [0, -1 / R1, 1 / R1 + 1 / R2, -1 / R2],
    [0, 0, -1 / R2, 1 / R2],
  ];
  const net = rcNetwork(g, [5 / rs, 0, 0, 0], [null, null, C1, C2]);
  const tau = net.tauSlow;
  const at = (t: number) => {
    const r = net.at(t);
    return { v: { "c1.a": r.v[2]!, "c2.a": r.v[3]!, "uno.5v": r.v[0]! }, i: { c1: r.i[2]!, c2: r.i[3]! } };
  };
  const { hex } = unoProgramBits(0x00, []);
  const board = unoBoard(hex, true, [part("sw", "switch", ["a", "b"], { closed: 0 }), part("r1", "resistor", ["a", "b"], { resistance: R1 }), part("c1", "capacitor", ["a", "b"], { capacitance: C1 }),
    part("r2", "resistor", ["a", "b"], { resistance: R2 }), part("c2", "capacitor", ["a", "b"], { capacitance: C2 })], [
    wire("uno", "5v", "sw", "a"), wire("sw", "b", "r1", "a"), wire("r1", "b", "c1", "a"), wire("c1", "b", "uno", "gnd"),
    wire("c1", "a", "r2", "a"), wire("r2", "b", "c2", "a"), wire("c2", "b", "uno", "gnd"),
  ]);
  return {
    id,
    circuit: board,
    flip: { t: 0, component: "sw", closed: 1 },
    tau,
    tail: [0, 5 * tau],
    probes: K.map((k) => {
      const r = at(k * tau);
      return { label: `close+${k}tau`, t: k * tau, v: [{ at: ["c1", "a"], ref: r.v["c1.a"] }, { at: ["c2", "a"], ref: r.v["c2.a"] }, { at: ["uno", "5v"], ref: r.v["uno.5v"] }], i: [{ el: "c1", ref: r.i.c1 }, { el: "c2", ref: r.i.c2 }] };
    }),
    at,
  };
}

// ─── Logic ICs ────────────────────────────────────────────────────────────────

/** A 74HC from the 5 V source, every unused input grounded. */
function hcPart(kind: string): { comp: Component; wires: Wire[] } {
  return {
    comp: part("u", kind, HC_PINS, { vcc: 5 }),
    wires: [wire("u", "vcc", "v", "p"), wire("u", "gnd", "v", "n"), ...["2a", "3a", "4a", "5a", "6a"].map((p) => wire("u", p, "v", "n"))],
  };
}

/**
 * RC behind a 74HC04 output: 1a on the switch (10k to ground), 1y through 1k into 1 uF. The switch starts open, so
 * 1y is high from the load and charges the cap for 50 ms (47.6 tau); the host closes the switch at 50 ms and 1y
 * falls 9 ns later: v = V0 e^{-(t - te)/tau}, tau = (50 + 1000) C, V0 = 5 (1 - e^{-te/tau}).
 */
function hc04Rc(id: string): ClosedFormCase {
  const R = 1000, C = 1e-6, Rt = 50 + R, tau = Rt * C, tf = 0.05, te = tf + HC04_TPD;
  const v0 = 5 * (1 - Math.exp(-te / tau));
  const v = (t: number) => (t < te ? 5 * (1 - Math.exp(-t / tau)) : v0 * Math.exp(-(t - te) / tau));
  const i = (t: number) => (t < te ? (5 - v(t)) / Rt : -v(t) / Rt);
  const hc = hcPart("74hc04");
  const at = (t: number) => ({ v: { "c.a": v(t) }, i: { c: i(t) } });
  return {
    id,
    circuit: {
      components: [...source, part("pd", "resistor", ["a", "b"], { resistance: 10e3 }), hc.comp, part("r", "resistor", ["a", "b"], { resistance: R }), part("c", "capacitor", ["a", "b"], { capacitance: C })],
      wires: [...sourceWires, ...hc.wires, wire("sw", "b", "u", "1a"), wire("pd", "a", "u", "1a"), wire("pd", "b", "v", "n"), wire("u", "1y", "r", "a"), wire("r", "b", "c", "a"), wire("c", "b", "v", "n")],
    },
    flip: { t: tf, component: "sw", closed: 1 },
    tau,
    tail: [te, te + 5 * tau],
    probes: K.map((k) => ({ label: `fall+${k}tau`, t: te + k * tau, v: [{ at: ["c", "a"], ref: v(te + k * tau) }], i: [{ el: "c", ref: i(te + k * tau) }] })),
    crossing: { slot: "u/1y", outNet: ["u", "1y"], to: 0, t: te, tpd: HC04_TPD, tol: 1e-9 },
    at,
  };
}

/**
 * RC into a 74HC14 input: 5 V, switch, 1k, 1 uF; 1a on the cap. v = 5 (1 - e^{-t/tau}) crosses VT+ = 2.7 V at
 * t_c = tau ln(5 / (5 - 2.7)); 1y falls at t_c + 12 ns. A CMOS input draws nothing, so the tail is switchRc's.
 */
function hc14Threshold(id: string): ClosedFormCase {
  const base = switchRc(id, 1000, 1e-6);
  const hc = hcPart("74hc14");
  const tc = base.tau * Math.log(5 / (5 - HC14_VT_PLUS));
  const slope = ((5 - HC14_VT_PLUS) / base.tau);
  return {
    ...base,
    circuit: { components: [...base.circuit.components, hc.comp], wires: [...base.circuit.wires, ...hc.wires, wire("c", "a", "u", "1a")] },
    crossing: { slot: "u/1y", outNet: ["u", "1y"], to: 0, t: tc + HC14_TPD, tpd: HC14_TPD, tol: crossingTol(HC14_VT_PLUS, slope) },
  };
}

export const USB_LED_SPECS: readonly (readonly [string, number, boolean])[] = [
  ["pin-rc-50us-usb-led-on", 50e-6, false],
  ["pin-rc-1ms-usb-led-on", 1e-3, false],
  ["pin-rc-50us-usb-led-toggle", 50e-6, true],
  ["pin-rc-1ms-usb-led-toggle", 1e-3, true],
];

/** CAPF3's suggested reading: the capacitor's current at k tau, k = 2..12, after each pin edge. */
const K_CAPF3 = [2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12];
/** A pin's own load capacitance (20 pF behind the pin's 50 ohm, tau 1 ns, under the stepper's 10 ns floor). */
const K_FAST = [0.1, 1, 2, 3, 5, 8, 12];

export const CLOSED_FORM_CASES: readonly ClosedFormCase[] = [
  pinRc("pin-rc-10us", 10e-6, 100),
  pinRc("pin-rc-50us", 50e-6, 500),
  pinRc("pin-rc-1ms", 1e-3, 10_000),
  pinRc("pin-rc-20ms", 20e-3, 16_000),
  pinRc("pin-rc-10us-usb", 10e-6, 100, true),
  pinRc("pin-rc-50us-usb", 50e-6, 500, true),
  pinRc("pin-rc-1ms-usb", 1e-3, 10_000, true),
  pinRc("pin-rc-20ms-usb", 20e-3, 16_000, true),
  pinRl("pin-rl-50us", 50e-6, 500),
  switchRc("switch-rc-10us", 100, 0.1e-6),
  switchRc("switch-rc-1ms", 1000, 1e-6),
  switchRl("switch-rl-100us", 100, 10e-3),
  switch2c("switch-2c-distinct", 1000, 1e-6, 1000, 0.1e-6),
  switch2c("switch-2c-equal", 1000, 1e-6, 10e3, 0.1e-6),
  hc04Rc("hc04-rc-1.05ms"),
  hc14Threshold("hc14-threshold-1ms"),
  ...USB_LED_CASES(),
  ...EXACT_R2_CASES(),
];

/**
 * EXACT-R2 (ruling 53 R2): the exact step's multi-capacitor and IC-pin cases. Red on the base (4dc6ee46), where
 * the stepped pairs took them: switch-2c-fast (a 1 ns mode under the 10 ns step floor, 2.4e4 W0 of i(c1) at
 * 5 tauFast) and pin-rc-1ns (1.9e6 W0 of i(c) at 12 tau). Inside W0 on the base already, kept as the new path's
 * coverage: switch-2c-near (rates 1 +/- 1e-9 apart), star-3c-double (a double rate), ladder-3c-stiff (1 ms, 1 us,
 * 10 ns), pin-rc-50us-capf3 (CAPF3's k = 2..12 reading, 0.10 W0 since EXACT-R1). usb-rail-2c and
 * pin-rc-50us-usb-capf3 hold a free supply AND a crossing watch, so round 2 leaves them on the extrapolated
 * TR-BDF2 pair (round 3 drops the watch clause); green on both.
 */
export function EXACT_R2_CASES(): ClosedFormCase[] {
  return [
    switch2c("switch-2c-near", 1000, 1e-6 * (1 + 1e-9), 10e3, 0.1e-6 * (1 - 1e-9)),
    rcNetCase("star-3c-double", ["s", "n1", "n2", "n3"], [["src", "s", 100], ["s", "n1", 1000], ["s", "n2", 2000], ["s", "n3", 500]], [["n1", 1e-6], ["n2", 0.5e-6], ["n3", 2e-6]]),
    rcNetCase("ladder-3c-stiff", ["n1", "n2", "n3"], [["src", "n1", 1000], ["n1", "n2", 100], ["n2", "n3", 10]], [["n1", 1e-6], ["n2", 10e-9], ["n3", 1e-9]]),
    rcNetCase("switch-2c-fast", ["n1", "n2"], [["src", "n1", 10], ["src", "n2", 1000]], [["n1", 100e-12], ["n2", 1e-6]], K, K),
    usbRail2c("usb-rail-2c", 1000, 1e-6, 10e3, 0.1e-6),
    pinRc("pin-rc-1ns", R_TH * 20e-12, 1, false, K_FAST),
    pinRc("pin-rc-50us-capf3", R_TH * 1e-6, 650, false, K_CAPF3),
    pinRc("pin-rc-50us-usb-capf3", R_TH * 1e-6, 650, true, K_CAPF3),
  ];
}

/** EXACT-R0's four USB-LED cases (usbLedSpec), shared with the ngspice generator. */
export function USB_LED_CASES(): ClosedFormCase[] {
  return USB_LED_SPECS.map(([id, tau, toggle]) => usbLedCase(id, tau, toggle));
}
