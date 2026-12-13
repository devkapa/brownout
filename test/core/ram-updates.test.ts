/**
 * RAMUPD: the ramUpdates channel and getIcState parity for the 74ls189, on
 * classic and the core, through HeadlessRunner (the surface Learn drives).
 *
 * THE BOARD is fixture 27 (one 74ls189 `u2`, /cs low, the address from
 * `dip_addr` and the data from `dip_data`, /we pulled up and grounded by
 * `sw_we`), plus a second 74ls189 `u3` that is powered but deselected and
 * never written. dip_addr closes sw1 and sw3 (a0, a2 high: address 5);
 * dip_data closes sw1 and sw4 (d1, d4 high: the word 0b1001 = 9). Closing
 * sw_we takes /we low; opening it again is the rising edge that writes.
 *
 * takeRamUpdates() gives, per 74ls189 whose words changed since the last
 * take (or the last load), a fresh Uint8Array(16) of its words in true sense
 * (classic's mem0..mem15). A blank 74ls189 holds 0xF at every address.
 */
import { readFileSync } from "node:fs";
import { beforeAll, describe, expect, it } from "vitest";
import { HeadlessRunner } from "../../src/host/headless.js";
import { initCore } from "../../src/core/wasm.js";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import type { TelemetryEngine } from "../../src/core/surface.js";

const fixture = (name: string): SimCircuit => JSON.parse(readFileSync(new URL(`../fixtures/core/${name}.sim.json`, import.meta.url), "utf8")) as SimCircuit;
const fixture27 = fixture("27-74ls189-write-read");
const fixture29 = fixture("29-28c16-write-poll");
/** Both engines' readouts carry getIcState (TelemetryEngine); the runner types its readout narrower. */
const icState = (r: HeadlessRunner, id: string) => (r.readout as TelemetryEngine).getIcState(id);

type Engine = "classic" | "core";
type Updates = Record<string, number[]>;

const PHASE_S = 2e-3;

/** Fixture 27 with the idle second chip `u3`: powered, /cs and /we high, address and data grounded. */
function board(): SimCircuit {
  const c = structuredClone(fixture27);
  const u2 = c.components.find((x) => x.id === "u2")!;
  c.components.push({ ...structuredClone(u2), id: "u3" });
  const w = (a: string, ap: string, b: string, bp: string) => c.wires.push({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
  w("vcc", "pos", "u3", "vcc");
  w("vcc", "neg", "u3", "gnd");
  w("vcc", "pos", "u3", "/cs");
  w("vcc", "pos", "u3", "/we");
  for (const pin of ["a0", "a1", "a2", "a3", "d1", "d2", "d3", "d4"]) w("vcc", "neg", "u3", pin);
  return c;
}

function withParams(circuit: SimCircuit, id: string, params: Record<string, number>): SimCircuit {
  const next = structuredClone(circuit);
  const comp = next.components.find((x) => x.id === id)!;
  comp.params = { ...comp.params, ...params };
  return next;
}

/** The runner's updates as plain arrays (toEqual on Uint8Array compares bytes, but arrays print better). */
function take(runner: HeadlessRunner): Updates {
  const out: Updates = {};
  for (const [id, words] of Object.entries(runner.takeRamUpdates())) {
    expect(words).toBeInstanceOf(Uint8Array);
    expect(words.length).toBe(16);
    out[id] = Array.from(words);
  }
  return out;
}

function runner(engine: Engine, circuit: SimCircuit): HeadlessRunner {
  const r = new HeadlessRunner({ engine });
  r.load(circuit);
  expect(r.activeEngine).toBe(engine);
  return r;
}

/** The write sequence as phases: idle, /we low, /we high (the write), idle; a take after each. */
function writeStream(engine: Engine): Updates[] {
  let c = board();
  const r = runner(engine, c);
  const stream: Updates[] = [];
  const phase = () => {
    r.run({ durationS: PHASE_S });
    stream.push(take(r));
  };
  phase();
  c = withParams(c, "sw_we", { closed: 1 });
  r.load(c);
  phase();
  c = withParams(c, "sw_we", { closed: 0 });
  r.load(c);
  phase();
  phase();
  return stream;
}

/** u2's words after the write: blank (0xF) except address 5, which holds 9. */
const WRITTEN = Array.from({ length: 16 }, (_, a) => (a === 5 ? 9 : 0xf));

beforeAll(async () => {
  await initCore();
});

describe("RAMUPD: takeRamUpdates", () => {
  for (const engine of ["classic", "core"] as const) {
    it(`${engine}: emits only the written chip, once, with its words`, () => {
      // Phase 1 is idle and phase 2 only takes /we low: nothing written, so {}.
      // Phase 3's rising /we writes 9 at address 5 of u2 alone (u3 is deselected).
      // Phase 4 writes nothing new: the change was already handed out.
      expect(writeStream(engine)).toEqual([{}, {}, { u2: WRITTEN }, {}]);
    });

    it(`${engine}: nothing is emitted when nothing is written`, () => {
      // sw_we never closes: /we stays high on both chips, so no word changes.
      const r = runner(engine, board());
      for (let k = 0; k < 4; k++) {
        r.run({ durationS: PHASE_S });
        expect(take(r)).toEqual({});
      }
    });

    it(`${engine}: a write before a reload is still handed out once, after it`, () => {
      // The write lands in phase 2; the reload that follows (dip_data changed,
      // which writes nothing while /we is high) must not lose it.
      let c = withParams(board(), "sw_we", { closed: 1 });
      const r = runner(engine, c);
      r.run({ durationS: PHASE_S });
      c = withParams(c, "sw_we", { closed: 0 });
      r.load(c);
      r.run({ durationS: PHASE_S });
      c = withParams(c, "dip_data", { sw2: 1 });
      r.load(c);
      r.run({ durationS: PHASE_S });
      expect(take(r)).toEqual({ u2: WRITTEN });
      expect(take(r)).toEqual({});
    });
  }

  it("both engines produce the same update stream on the 189 board", () => {
    expect(writeStream("core")).toEqual(writeStream("classic"));
  });
});

/**
 * `board()` with /we driven by a one-shot pulse source instead of `sw_we`: /we
 * falls at 3 ms and rises at 4 ms (the write), with no `load()` in between, so
 * a saveState taken before it survives (a core snapshot is retired by a load).
 */
function pulsedBoard(): SimCircuit {
  const c = board();
  c.components = c.components.filter((x) => x.id !== "sw_we");
  c.wires = c.wires.filter((w) => w.from_component !== "sw_we" && w.to_component !== "sw_we");
  c.components.push({
    id: "p_we",
    kind: "pulse_source",
    pins: [{ id: "pos" }, { id: "neg" }],
    params: { v1: 5, v2: 0, td: 3e-3, tr: 1e-6, tf: 1e-6, pw: 1e-3, per: 0 },
  } as SimCircuit["components"][number]);
  c.wires.push({ from_component: "p_we", from_pin: "pos", to_component: "u2", to_pin: "/we" });
  c.wires.push({ from_component: "p_we", from_pin: "neg", to_component: "vcc", to_pin: "neg" });
  return c;
}

type Snap = unknown;
const saved = (r: HeadlessRunner): Snap => (r.readout as unknown as { saveState(): Snap }).saveState();
const restore = (r: HeadlessRunner, s: Snap): void => (r.readout as unknown as { restoreState(s: Snap): void }).restoreState(s);

const BLANK = new Array(16).fill(0xf);

describe("RAMUPD: saveState / restoreState", () => {
  for (const engine of ["classic", "core"] as const) {
    it(`${engine}: a restore that changes the words reports the chip once, with the restored words`, () => {
      const r = runner(engine, pulsedBoard());
      r.run({ durationS: 1.5e-3 });
      expect(take(r)).toEqual({});
      const snap = saved(r);
      r.run({ durationS: 4e-3 });
      expect(take(r)).toEqual({ u2: WRITTEN });
      restore(r, snap);
      expect(take(r)).toEqual({ u2: BLANK });
      expect(take(r)).toEqual({});
    });

    it(`${engine}: a restore that leaves the words as last reported reports nothing`, () => {
      const r = runner(engine, pulsedBoard());
      r.run({ durationS: 5.5e-3 });
      expect(take(r)).toEqual({ u2: WRITTEN });
      const snap = saved(r);
      r.run({ durationS: 1e-3 });
      expect(take(r)).toEqual({});
      restore(r, snap);
      expect(take(r)).toEqual({});
      expect(take(r)).toEqual({});
    });
  }
});

describe("RAMUPD: getIcState parity for the memories", () => {
  it("a 74ls189 reads mem0..mem15 on the core, equal to classic's, after a write", () => {
    const states = (["classic", "core"] as const).map((engine) => {
      let c = withParams(board(), "sw_we", { closed: 1 });
      const r = runner(engine, c);
      r.run({ durationS: PHASE_S });
      c = withParams(c, "sw_we", { closed: 0 });
      r.load(c);
      r.run({ durationS: PHASE_S });
      return { u2: icState(r, "u2"), u3: icState(r, "u3") };
    });
    const memOf = (s: Record<string, number> | undefined) => Object.fromEntries(Object.entries(s ?? {}).filter(([k]) => /^mem\d+$/.test(k)));
    const words = (s: Record<string, number> | undefined) => Array.from({ length: 16 }, (_, a) => s?.[`mem${a}`]);
    // Classic's record also holds lastWE (an edge history, like the clocked
    // ICs' lastClk that W4AVR-47 leaves out); the core gives the words alone.
    expect(words(states[0]!.u2)).toEqual(WRITTEN);
    expect(states[1]!.u2).toEqual(memOf(states[0]!.u2));
    expect(states[1]!.u3).toEqual(memOf(states[0]!.u3));
    expect(words(states[1]!.u3)).toEqual(new Array(16).fill(0xf));
  });

  it("a 28c16 has no icState on either engine (classic keeps its image in state.eeproms)", () => {
    for (const engine of ["classic", "core"] as const) {
      const r = runner(engine, structuredClone(fixture29));
      r.run({ durationS: PHASE_S });
      expect(icState(r, "u2")).toBeUndefined();
      expect(r.takeRamUpdates()).toEqual({});
    }
  });
});
