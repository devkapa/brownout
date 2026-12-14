/**
 * W4AVR-30 (W4-AVR P4b, part 1): a DHT11/DHT22 module on a board pin, core against classic (compile/boards.ts
 * `compileDhtKind`, core/src/devices/ics.rs `Family::Part` and `update_parts`). The sketches are classic's own DHT
 * fixtures (adafruit_dht22.ino / adafruit_dht11.ino, Adafruit's DHT library, reading on D2 every 2.1 s and printing
 * `H=.. T=..` or `read failed`), run on the Uno and the Nano. Both engines step 1 ms; the core's frame `i` is held
 * against classic's `i + 1` (classic shows a board edge one step late, boards-classic.test.ts), frames where a net
 * sits at another logic level in that pair skipped. Voltages to W0 (100 uV + 1e-3 |v|), currents 1 nA + 1e-3 |i|.
 */
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { beforeAll, describe, expect, it } from "vitest";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { SimEngine, type SimCircuit } from "../../src/sim/engine/sim-engine.js";

const H = 1e-3;
const FIXTURES = join(__dirname, "../sim/engine/__fixtures__");
const hexOf = (name: string): string => readFileSync(join(FIXTURES, `${name}.hex`), "utf8");

type Board = "arduino_uno" | "arduino_nano";
type Part = SimCircuit["components"][number];
type Wire = SimCircuit["wires"][number];

const wire = (a: string, ap: string, b: string, bp: string): Wire => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp }) as Wire;

function boardPins(kind: Board): string[] {
  const analog = kind === "arduino_nano" ? 8 : 6;
  return ["5v", "gnd", ...Array.from({ length: 14 }, (_, i) => `d${i}`), ...Array.from({ length: analog }, (_, i) => `a${i}`)];
}

function dhtCircuit(
  kind: Board,
  { variant = 22, data = "d2", vcc = "5v" as string | null, params = {} as Record<string, number>, gndReturn = true } = {},
): SimCircuit {
  // GATE37: `gndReturn` false puts the module's GND on a 100 ohm resistor whose far leg is loose (no supply return).
  return {
    components: [
      { id: "U1", kind, pins: boardPins(kind).map((id) => ({ id })), params: { vcc: 5, hex: hexOf(`adafruit_dht${variant}`), usb_power: 1 } } as Part,
      { id: "G", kind: "ground", pins: [{ id: "gnd" }], params: {} } as Part,
      { id: "D1", kind: "dht", pins: [{ id: "vcc" }, { id: "data" }, { id: "gnd" }], params: { variant, ...params } } as Part,
      ...(gndReturn ? [] : [{ id: "RG", kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: 100 } } as Part]),
    ],
    wires: [
      wire("U1", "gnd", "G", "gnd"),
      gndReturn ? wire("U1", "gnd", "D1", "gnd") : wire("D1", "gnd", "RG", "a"),
      ...(vcc ? [wire("U1", vcc, "D1", "vcc")] : []),
      wire("U1", data, "D1", "data"),
    ],
  } as SimCircuit;
}

interface Frame {
  netV: Record<string, number>;
  elementI: Record<string, number>;
}

interface Run {
  classic: Frame[];
  core: Frame[];
  classicSerial: string;
  coreSerial: string;
}

/** Steps both engines to `seconds`; `edits` reloads both with a new circuit at a step. */
function runBoth(circuit: SimCircuit, seconds: number, edits: { at: number; circuit: SimCircuit }[] = []): Run {
  const classic = new SimEngine();
  classic.load(circuit);
  const core = new CoreEngine();
  core.load(circuit);
  const out: Run = { classic: [], core: [], classicSerial: "", coreSerial: "" };
  const steps = Math.round(seconds / H);
  for (let i = 1; i <= steps; i++) {
    for (const e of edits) {
      if (e.at === i) {
        classic.load(e.circuit);
        core.load(e.circuit);
      }
    }
    classic.step(H);
    core.advance(i * H);
    out.classicSerial += classic.drainSerialOutput().U1 ?? "";
    out.coreSerial += core.drainSerialOutput().U1 ?? "";
    out.classic.push({ netV: { ...classic.getNetV() }, elementI: { ...classic.getElementI() } });
    out.core.push({ netV: { ...core.getNetV() }, elementI: { ...core.getElementI() } });
  }
  return out;
}

const readings = (out: string) => [...out.matchAll(/H=(-?[\d.]+) T=(-?[\d.]+)/g)].map((m) => ({ h: Number(m[1]), t: Number(m[2]) }));
const lines = (out: string) => out.split(/\r?\n/).filter((l) => l.length > 0);

const w0V = (got: number, want: number): number => Math.abs(got - want) / (1e-4 + 1e-3 * Math.abs(want));
const w0I = (got: number, want: number): number => Math.abs(got - want) / (1e-9 + 1e-3 * Math.abs(want));

/** The worst W0 ratios, core frame `k` against classic's `k + 1`, frames with a net a logic level apart skipped. */
function worstAligned(run: Run): { v: number; i: number; where: string; skipped: number; compared: number } {
  let [v, i, where, skipped, compared] = [0, 0, "", 0, 0];
  for (let k = 0; k + 1 < run.core.length; k++) {
    const c = run.classic[k + 1]!;
    const o = run.core[k]!;
    if (Object.entries(c.netV).some(([net, want]) => Math.abs(o.netV[net]! - want) > 1)) {
      skipped++;
      continue;
    }
    compared++;
    for (const [net, want] of Object.entries(c.netV)) {
      const r = w0V(o.netV[net]!, want);
      if (r > v) [v, where] = [r, `${where} | frame ${k} net ${net}: core ${o.netV[net]} classic ${want}`];
    }
    for (const [id, want] of Object.entries(c.elementI)) {
      const r = w0I(o.elementI[id]!, want);
      if (r > i) [i, where] = [r, `${where} | frame ${k} I(${id}): core ${o.elementI[id]} classic ${want}`];
    }
  }
  return { v, i, where, skipped, compared };
}

beforeAll(async () => {
  await initCore();
});

describe("DHT on a board pin, core vs classic (W4AVR-30)", () => {
  for (const kind of ["arduino_uno", "arduino_nano"] as const) {
    it(`${kind}: a DHT22 reads classic's humidity and temperature, negative included; DATA and supply within W0`, () => {
      const run = runBoth(dhtCircuit(kind, { params: { humidity: 63.4, temperature: -7.8 } }), 4.5);
      expect(readings(run.classicSerial)).toEqual([{ h: 63.4, t: -7.8 }, { h: 63.4, t: -7.8 }]);
      expect(lines(run.coreSerial)).toEqual(lines(run.classicSerial));
      const w = worstAligned(run);
      expect(w.v, w.where).toBeLessThanOrEqual(1);
      expect(w.i, w.where).toBeLessThanOrEqual(1);
      // Only the start pulses' edges (two per read) sit a step apart.
      expect(w.skipped, w.where).toBeLessThanOrEqual(8);
      // The module's 10 kohm load and pull-up are on the board's supply: it reads them, as classic.
      expect(run.core.at(-2)!.elementI.D1).toBeGreaterThan(4e-4);
    });

    it(`${kind}: a DHT11 reads whole percent and tenths of a degree, as classic`, () => {
      const run = runBoth(dhtCircuit(kind, { variant: 11, params: { humidity: 41.6, temperature: 23.4 } }), 2.3);
      expect(readings(run.classicSerial)).toEqual([{ h: 42, t: 23.4 }]);
      expect(lines(run.coreSerial)).toEqual(lines(run.classicSerial));
      const w = worstAligned(run);
      expect(w.v, w.where).toBeLessThanOrEqual(1);
      expect(w.i, w.where).toBeLessThanOrEqual(1);
    });

    it(`${kind}: on another pin, with VCC unwired, or (GATE37) with GND on a loose resistor leg, the read fails as on classic, levels and currents within W0`, () => {
      // GATE37: GND with no supply return is classic's _noSupplyReturnIds: the module waits, reads unpowered, and
      // neither answers the board nor stamps its supply load.
      for (const c of [dhtCircuit(kind, { data: "d3" }), dhtCircuit(kind, { vcc: null }), dhtCircuit(kind, { gndReturn: false })]) {
        const run = runBoth(c, 2.3);
        expect(run.classicSerial).toContain("read failed");
        expect(readings(run.classicSerial)).toEqual([]);
        expect(lines(run.coreSerial)).toEqual(lines(run.classicSerial));
        const w = worstAligned(run);
        expect(w.v, w.where).toBeLessThanOrEqual(1);
        expect(w.i, w.where).toBeLessThanOrEqual(1);
      }
    });
  }

  it("an ambient edit carries across the reload: the change shows one reading late, as classic", () => {
    const before = dhtCircuit("arduino_uno", { params: { humidity: 40, temperature: 20 } });
    const after = dhtCircuit("arduino_uno", { params: { humidity: 80, temperature: 30 } });
    const run = runBoth(before, 6.6, [{ at: 2300, circuit: after }]);
    expect(readings(run.classicSerial)).toEqual([{ h: 40, t: 20 }, { h: 40, t: 20 }, { h: 80, t: 30 }]);
    expect(lines(run.coreSerial)).toEqual(lines(run.classicSerial));
  });

  it("a DHT that loses its supply stops answering, then needs its power-up second again, as classic", () => {
    // VCC from its own source, 0 V from 2.0 s to 3.5 s: the 2.1 s read fails (unpowered, and the module's pull-up
    // now holds DATA low), the 4.2 s one too (0.7 s after power-up), the 6.3 s one reads.
    const make = (voltage: number) => {
      const c = dhtCircuit("arduino_uno", { vcc: null, params: { humidity: 55, temperature: 21 } });
      const vs = { id: "VS", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage } } as Part;
      return { ...c, components: [...c.components, vs], wires: [...c.wires, wire("VS", "pos", "D1", "vcc"), wire("VS", "neg", "U1", "gnd")] } as SimCircuit;
    };
    const run = runBoth(make(5), 6.5, [{ at: 2000, circuit: make(0) }, { at: 3500, circuit: make(5) }]);
    expect(lines(run.classicSerial)).toEqual(["read failed", "read failed", "H=55.0 T=21.0"]);
    expect(lines(run.coreSerial)).toEqual(lines(run.classicSerial));
    const w = worstAligned(run);
    expect(w.v, w.where).toBeLessThanOrEqual(1);
    expect(w.i, w.where).toBeLessThanOrEqual(1);
  });
});
