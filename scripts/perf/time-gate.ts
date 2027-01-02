/**
 * The processor-time gate: this build against the last one whose speed was
 * accepted, on the same machine, in paired runs. The counted-work gates
 * (test/core/ne555-control-cost.test.ts, core-baseline.json) cannot see an
 * event that got dearer: 0.11.0-next.4 kept its counts and took a seventh more
 * processor time on a battery-fed breadboard computer.
 *
 *   pnpm run build && pnpm run test:time
 *   pnpm run test:time -- --base=<package dir> --cand=<package dir> --seconds=<n>
 *
 * Both sides are built packages (their dist/), so what is timed is what
 * ships. The base is the devDependency `brownout-base`, pinned to a published
 * version: move it only when a slower build is accepted on purpose, or to
 * bank a faster one. A base that followed every release would let the time
 * creep up a margin at a time.
 *
 * The two builds and a second copy of the base, the control, are loaded once
 * each, compiled apart (`engineOf`), and advanced over the same simulated
 * frames in turns, tens of milliseconds apart, and the figure is the median
 * over those slices of the ratio to the base. A shared machine changes speed
 * under a run (the one this was written on switches between two levels 25 %
 * apart, seconds at a time): neighbours see the same speed, and the few
 * slices a switch falls between are outliers to a median. It repeats within
 * 1 to 2 %, where whole runs compared by their medians or their least moved
 * by up to 12 %. The control should read 1; what it reads off it is the
 * noise.
 *
 * What stays is settled as a process starts, by how its code was compiled: on
 * the same two builds the ideal-supply board read 1.005 to 1.170 from one
 * process to the next, and measuring for longer reads the same again. So a
 * board that comes within `NEAR` of its limit, on either side, is measured
 * again in `PROCESSES` fresh processes, and the median of those decides. A
 * build that was slower on that board read 1.180 to 1.225 there, 1.192 at the
 * median, where the one it was fixed in read 1.130: its limit is between.
 * Those readings, and the limits set by them, are from when the control ran on
 * the base's own compiled code, which made every other build read about 2 %
 * slow on that board.
 *
 * BROWNOUT_SAP1_BOARDS adds the SAP-1 on a battery and on a bench supply, which
 * is not in this repo.
 */
import { spawnSync } from "node:child_process";
import fs from "node:fs";
import os from "node:os";
import path from "node:path";
import { fileURLToPath, pathToFileURL } from "node:url";

import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { loadSap1, withAppCatalogUids, withProgramInRam } from "./boards.js";

const FRAME_S = 1 / 60;
/** Slices left out of the figure while each side's code is still compiling. */
const WARM_SLICES = 5;
/** A reading over this share of the limit is not taken from one process: one can read a sixth under the next. */
const NEAR = 0.85;
/** Odd, so that the median is one of the readings. */
const PROCESSES = 5;
const repoRoot = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..", "..");

interface Engine {
  load(c: unknown): void;
  advance(t: number): void;
  readonly lastConverged: boolean;
  getNetV(): Record<string, number>;
  getNetIdForPin(component: string, pin: string): string | null | undefined;
  dispose(): void;
}
type EngineClass = new () => Engine;

interface Board {
  name: string;
  circuit: SimCircuit;
  /** Simulated frames a slice takes: enough for some milliseconds of work, and no whole number of the clock's 16 counts. */
  frames: number;
  /**
   * The most of the base's time it may take: 4 to 7 % over what was accepted when
   * the pin or this figure was last set, or 1.05 where that is the promise
   * itself. The base's own strong and weak spots are in it, so moving the pin
   * sets every one again.
   */
  limit: number;
  /** A counter's or clock's output that must be seen both high and low, so a board that has stopped is no measure. */
  alive: [component: string, pin: string];
}

/**
 * The engine of the package in `dir`, compiled for this `side` alone. V8 keeps
 * one compiled copy of identical wasm bytes, and one of a module imported
 * twice. So each side runs from a copy of its own in `tmp`, its wasm made
 * different by a custom section naming the side, which nothing reads.
 */
async function engineOf(dir: string, side: string, tmp: string): Promise<EngineClass> {
  const own = path.join(tmp, side);
  if (!fs.existsSync(path.join(dir, "dist", "core.js"))) throw new Error(`time-gate: ${dir}/dist/core.js is missing; build the package first`);
  fs.cpSync(path.join(dir, "dist"), path.join(own, "dist"), { recursive: true, dereference: true });
  fs.writeFileSync(path.join(own, "package.json"), '{ "type": "module" }');
  // Section 0, its length, then its name's length and its name: all under 128, so a byte each.
  const name = Buffer.from(side);
  fs.appendFileSync(path.join(own, "dist", "core", "brownout-core.wasm"), Buffer.from([0, name.length + 1, name.length, ...name]));
  const at = (rel: string) => pathToFileURL(path.join(own, "dist", rel)).href;
  const { initCore } = (await import(at("core/wasm.js"))) as { initCore: () => Promise<void> };
  await initCore();
  return ((await import(at("core.js"))) as { CoreEngine: EngineClass }).CoreEngine;
}

const fixture = (name: string) => JSON.parse(fs.readFileSync(path.join(repoRoot, "test", "fixtures", "core", `${name}.sim.json`), "utf8")) as SimCircuit;

/**
 * What a breadboard computer asks of its 555s, small enough to keep here:
 * four astables of `farads`, each CTL decoupled, on one supply that a 10 kHz
 * counter's loads step at every clock edge, by 20 mV on a pack of 0.9 ohm.
 */
function timers(supply: { kind: "battery_pack" | "voltage_source"; params: Record<string, number> }, farads: number): SimCircuit {
  const components: { id: string; kind: string; params: Record<string, number>; pins?: { id: string }[] }[] = [
    { id: "gnd", kind: "ground", params: {} },
    { id: "bat", ...supply },
    { id: "clk", kind: "pulse_source", params: { v1: 0, v2: 5, td: 0, tr: 1e-8, tf: 1e-8, pw: 5e-5, per: 1e-4 } },
    { id: "count", kind: "74ls161", params: {} },
  ];
  const wires: { from_component: string; from_pin: string; to_component: string; to_pin: string }[] = [];
  const wire = (a: string, b: string) => {
    const [from, to] = [a.split("."), b.split(".")] as [[string, string], [string, string]];
    wires.push({ from_component: from[0], from_pin: from[1], to_component: to[0], to_pin: to[1] });
  };
  wire("bat.neg", "gnd.gnd");
  wire("clk.neg", "bat.neg");
  wire("clk.pos", "count.clk");
  for (const pin of ["vcc", "/clr", "/load", "enp", "ent"]) wire(`count.${pin}`, "bat.pos");
  for (const pin of ["gnd", "a", "b", "c", "d"]) wire(`count.${pin}`, "bat.neg");
  for (const pin of ["qa", "qb", "qc", "qd", "rco"]) {
    components.push({ id: `load_${pin}`, kind: "resistor", params: { resistance: 1000 } });
    wire(`count.${pin}`, `load_${pin}.a`);
    wire(`load_${pin}.b`, "bat.neg");
  }
  for (let i = 0; i < 4; i++) {
    const [u, cv, ra, rb, ct, rl] = ["u", "cv", "ra", "rb", "ct", "rl"].map((s) => `${s}${i}`) as [string, string, string, string, string, string];
    components.push(
      { id: u, kind: "ne555", params: {} },
      { id: cv, kind: "capacitor", params: { capacitance: 1e-8 } },
      { id: ra, kind: "resistor", params: { resistance: 1000 + 170 * i } },
      { id: rb, kind: "resistor", params: { resistance: 2200 + 310 * i } },
      { id: ct, kind: "capacitor", params: { capacitance: farads } },
      { id: rl, kind: "resistor", params: { resistance: 1000 } },
    );
    for (const pin of ["8", "4"]) wire(`${u}.${pin}`, "bat.pos");
    wire(`${u}.1`, "bat.neg");
    wire(`${u}.5`, `${cv}.a`);
    wire(`${cv}.b`, "bat.neg");
    wire(`${ra}.a`, "bat.pos");
    wire(`${ra}.b`, `${u}.7`);
    wire(`${rb}.a`, `${u}.7`);
    wire(`${rb}.b`, `${ct}.a`);
    for (const pin of ["2", "6"]) wire(`${u}.${pin}`, `${ct}.a`);
    wire(`${ct}.b`, "bat.neg");
    wire(`${u}.3`, `${rl}.a`);
    wire(`${rl}.b`, "bat.neg");
  }
  // Every pin a part has is wired here. A source is polarised by the order of
  // its pins, positive first.
  const pins = (id: string) => new Set(wires.flatMap((w) => [...(w.from_component === id ? [w.from_pin] : []), ...(w.to_component === id ? [w.to_pin] : [])]));
  for (const c of components) c.pins = c.kind.endsWith("_source") ? [{ id: "pos" }, { id: "neg" }] : [...pins(c.id)].map((id) => ({ id }));
  return { id: "timers", components, wires } as unknown as SimCircuit;
}

/**
 * A clocked board on a bench supply: twelve counters, only the first at speed
 * and each next one a sixteenth as fast, every output into an LED. What the
 * core asks of the supply and of every output at each clock edge costs this
 * board more than the edge itself.
 */
function counterChain(): SimCircuit {
  const components: { id: string; kind: string; params: Record<string, number | string>; pins: { id: string }[] }[] = [
    { id: "gnd", kind: "ground", params: {}, pins: [{ id: "gnd" }] },
    { id: "psu", kind: "bench_psu", params: { voltage: 5, iLimit: 2 }, pins: [{ id: "pos" }, { id: "neg" }] },
    { id: "clk", kind: "clock", params: { frequency: 5000, duty: 0.5 }, pins: [{ id: "out" }, { id: "gnd" }] },
  ];
  const wires: { from_component: string; from_pin: string; to_component: string; to_pin: string }[] = [];
  const wire = (from: [string, string], to: [string, string]) => wires.push({ from_component: from[0], from_pin: from[1], to_component: to[0], to_pin: to[1] });
  wire(["psu", "neg"], ["gnd", "gnd"]);
  wire(["clk", "gnd"], ["psu", "neg"]);
  const outputs = ["qa", "qb", "qc", "qd", "rco"];
  const [high, low] = [["vcc", "/clr", "/load", "enp"], ["gnd", "a", "b", "c", "d"]];
  for (let i = 0; i < 12; i++) {
    const u = `count${i}`;
    components.push({ id: u, kind: "74ls161", params: {}, pins: [...high, ...low, ...outputs, "clk", "ent"].map((id) => ({ id })) });
    for (const pin of high) wire([u, pin], ["psu", "pos"]);
    for (const pin of low) wire([u, pin], ["psu", "neg"]);
    wire([u, "clk"], ["clk", "out"]);
    wire([u, "ent"], i === 0 ? ["psu", "pos"] : [`count${i - 1}`, "rco"]);
    for (const pin of outputs) {
      const [r, d] = [`r${i}_${pin}`, `d${i}_${pin}`];
      components.push({ id: r, kind: "resistor", params: { resistance: 1000 }, pins: [{ id: "a" }, { id: "b" }] });
      components.push({ id: d, kind: "led", params: { color: "red", vf: 1.8 }, pins: [{ id: "a" }, { id: "k" }] });
      wire([u, pin], [r, "a"]);
      wire([r, "b"], [d, "a"]);
      wire([d, "k"], ["psu", "neg"]);
    }
  }
  return { id: "counter-chain", components, wires } as unknown as SimCircuit;
}

function boards(): Board[] {
  const pack = (ohms: number) => ({ kind: "battery_pack" as const, params: { voltage: 5, ...(ohms > 0 ? { rInternal: ohms } : {}) } });
  const out: Board[] = [
    { name: "555 clocks, battery", circuit: fixture("78-battery-555-clocks-161"), frames: 4, limit: 0.6, alive: ["c1", "qa"] },
    { name: "counter and 555s, stiff pack", circuit: timers(pack(0), 1e-4), frames: 1, limit: 1.1, alive: ["count", "qa"] },
    { name: "counter and slow 555s, pack", circuit: timers(pack(0.9), 1e-2), frames: 1, limit: 1, alive: ["count", "qa"] },
    { name: "counter and 555s, ideal", circuit: timers({ kind: "voltage_source", params: { voltage: 5 } }, 1e-4), frames: 5, limit: 1.18, alive: ["count", "qa"] },
    { name: "counter chain, bench supply", circuit: counterChain(), frames: 1, limit: 0.65, alive: ["count0", "qa"] },
  ];
  const dir = process.env.BROWNOUT_SAP1_BOARDS;
  const file = dir === undefined ? undefined : path.join(dir, "sap1-max-ideal-running-catalog.sim.json");
  if (file !== undefined && fs.existsSync(file)) {
    const sap1 = (supply: { kind: string; params: Record<string, number> }) => {
      const circuit = withAppCatalogUids(withProgramInRam(loadSap1(file)));
      const psu = circuit.components.find((c) => c.id === "PSU1");
      if (psu === undefined) throw new Error("time-gate: the SAP-1 has no PSU1");
      return Object.assign(circuit, { components: circuit.components.map((c) => (c === psu ? { ...c, ...supply } : c)) });
    };
    out.push({ name: "SAP-1 on a battery", circuit: sap1({ kind: "battery_pack", params: { voltage: 5 } }), frames: 1, limit: 1.05, alive: ["U39", "3"] });
    out.push({ name: "SAP-1 on a bench supply", circuit: sap1({ kind: "bench_psu", params: { voltage: 5, iLimit: 2 } }), frames: 1, limit: 0.84, alive: ["U39", "3"] });
  }
  return out;
}

function median(xs: number[]): number {
  const s = [...xs].sort((a, b) => a - b);
  return (s[(s.length - 1) >> 1]! + s[s.length >> 1]!) / 2;
}

/** The candidate's and the control's ratio to the base, and the base's cost in processor ms per simulated second. */
function compare(sides: EngineClass[], b: Board, seconds: number) {
  const engines = sides.map((CoreEngine) => new CoreEngine());
  try {
    for (const e of engines) e.load(structuredClone(b.circuit));
    const ratios: [number, number][] = [];
    const costs: number[] = [];
    let [low, high] = [Infinity, -Infinity];
    const end = performance.now() + seconds * 1000;
    for (let slice = 0; performance.now() < end || costs.length < 20; slice++) {
      const ms = [0, 0, 0];
      for (let q = 0; q < engines.length; q++) {
        const i = (q + slice) % engines.length;
        const start = process.cpuUsage();
        for (let f = 1; f <= b.frames; f++) engines[i]!.advance((slice * b.frames + f) * FRAME_S);
        const { user, system } = process.cpuUsage(start);
        ms[i] = (user + system) / 1000;
      }
      const v = engines[1]!.getNetV()[engines[1]!.getNetIdForPin(...b.alive) ?? ""] ?? NaN;
      [low, high] = [Math.min(low, v), Math.max(high, v)];
      if (slice < WARM_SLICES) continue;
      ratios.push([ms[1]! / ms[0]!, ms[2]! / ms[0]!]);
      costs.push(ms[0]! / (b.frames * FRAME_S));
    }
    if (!engines.every((e) => e.lastConverged)) throw new Error(`time-gate: ${b.name} did not converge`);
    if (!(low < 1 && high > 3)) throw new Error(`time-gate: ${b.name} is not running: ${b.alive.join(".")} went from ${low} to ${high} V`);
    return { ratio: median(ratios.map((r) => r[0])), control: median(ratios.map((r) => r[1])), base: median(costs), slices: costs.length };
  } finally {
    for (const e of engines) e.dispose();
  }
}

/** The candidate's ratio to the base on one board, read in a process of its own. */
function freshRatio(b: Board, args: string[]): number {
  const run = spawnSync(process.execPath, [...process.execArgv, fileURLToPath(import.meta.url), ...args, `--only=${b.name}`], { encoding: "utf8", stdio: ["ignore", "pipe", "inherit"] });
  const ratio = Number(/^ratio (\S+)$/m.exec(run.stdout ?? "")?.[1]);
  if (run.status !== 0 || !(ratio > 0)) throw new Error(`time-gate: ${b.name}: a fresh process gave no reading (exit ${run.status ?? run.signal})`);
  return ratio;
}

async function main(): Promise<void> {
  let baseDir = path.join(repoRoot, "node_modules", "brownout-base");
  let candDir = repoRoot;
  let seconds = 8;
  let only: string | undefined;
  for (const arg of process.argv.slice(2)) {
    const [flag, value = ""] = arg.split("=", 2) as [string, string?];
    if (arg === "--") continue;
    if (flag === "--base") baseDir = path.resolve(value);
    else if (flag === "--cand") candDir = path.resolve(value);
    else if (flag === "--seconds") seconds = Number(value);
    else if (flag === "--only") only = value;
    else throw new Error(`time-gate: unknown flag ${arg}`);
  }
  if (!(seconds > 0)) throw new Error("time-gate: --seconds must be positive");
  const tmp = fs.mkdtempSync(path.join(os.tmpdir(), "time-gate-"));
  process.on("exit", () => fs.rmSync(tmp, { recursive: true, force: true }));
  const sides = [await engineOf(baseDir, "base", tmp), await engineOf(candDir, "candidate", tmp), await engineOf(baseDir, "control", tmp)];
  if (only !== undefined) {
    // A fresh process of the run below: one board, its ratio, no verdict.
    const b = boards().find((x) => x.name === only);
    if (b === undefined) throw new Error(`time-gate: no board ${only}`);
    console.log(`ratio ${compare(sides, b, seconds).ratio}`);
    return;
  }
  const version = (dir: string) => (JSON.parse(fs.readFileSync(path.join(dir, "package.json"), "utf8")) as { version: string }).version;
  console.log(`time gate: ${version(candDir)} against ${version(baseDir)}`);
  const over: string[] = [];
  for (const b of boards()) {
    const m = compare(sides, b, seconds);
    const near = !(m.ratio <= NEAR * b.limit);
    console.log(`  ${b.name.padEnd(29)} ${m.ratio.toFixed(3)}x of ${b.limit.toFixed(2)} (control ${m.control.toFixed(3)}x, base ${m.base.toFixed(0)} ms per simulated s, ${m.slices} slices)${near ? "  close" : ""}`);
    if (!near) continue;
    const again = Array.from({ length: PROCESSES }, () => freshRatio(b, [`--base=${baseDir}`, `--cand=${candDir}`, `--seconds=${seconds}`]));
    const ratio = median(again);
    const slow = !(ratio <= b.limit);
    console.log(`    ${PROCESSES} fresh processes: ${again.map((r) => r.toFixed(3)).join(" ")}, median ${ratio.toFixed(3)}x${slow ? "  OVER" : ""}`);
    if (slow) over.push(b.name);
  }
  if (over.length > 0) throw new Error(`time-gate: over the limit: ${over.join(", ")}`);
}

main().catch((err: unknown) => {
  console.error(err instanceof Error ? err.message : err);
  process.exitCode = 1;
});
