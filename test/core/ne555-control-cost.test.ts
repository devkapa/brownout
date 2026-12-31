/**
 * What a settled NE555 CTL (pin 5) costs. A CTL left alone, or on its decoupling capacitor, stands still once charged, and
 * the comparators then stand against constants, as on a chip whose CTL is not wired: the engine must do no more counted
 * work for it than that. Each board is run beside the same one with pin 5 bare; the answers are
 * ne555-control-pin.test.ts's. Stat indices: core/README.md.
 */
import fs from "node:fs";
import path from "node:path";
import { beforeAll, describe, expect, it } from "vitest";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { defaultBoardsDir, loadSap1, withAppCatalogUids, withProgramInRam } from "../../scripts/perf/boards.js";

type Component = SimCircuit["components"][number];
const part = (id: string, kind: string, pins: string[], params: Record<string, number | string> = {}): Component => ({ id, kind, pins: pins.map((p) => ({ id: p })), params });
const wire = (a: string, ap: string, b: string, bp: string): SimCircuit["wires"][number] => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
const P8 = ["1", "2", "3", "4", "5", "6", "7", "8"];

const COUNTERS = { events: 4, passes: 5, "closed-form solves": 8, crossings: 9, "chip reads": 12, "rail moves": 14, "rail sensitivities": 16 };
type Work = Record<keyof typeof COUNTERS, number>;

function work(circuit: SimCircuit, from: number, to: number): Work {
  const e = new CoreEngine();
  e.load(circuit);
  let frame = 0;
  const read = (t: number) => {
    while (frame < Math.round(t * 60)) e.advance(++frame / 60);
    return e.statCounters(20);
  };
  const before = read(from);
  const after = read(to);
  expect(e.lastAdvanceFailure ?? null).toBeNull();
  e.dispose();
  return Object.fromEntries(Object.entries(COUNTERS).map(([name, i]) => [name, after[i]! - before[i]!])) as Work;
}

/** Every counter at most `share` over `want`, by no fewer than `few` counts. */
function expectNoMoreThan(got: Work, want: Work, share = 0.05, few = 5) {
  const over = Object.entries(want).filter(([name, n]) => got[name as keyof Work] > Math.max(n * (1 + share), n + few)).map(([name, n]) => `${name}: ${got[name as keyof Work]}, not ${n}`);
  expect(over).toEqual([]);
}

/** Astables at a few hundred hertz, each with `farads` on CTL, or CTL bare for 0. A bistable stands beside them. */
function clocks(supply: string, count: number, farads: number): SimCircuit {
  const components = [part("v", supply, ["pos", "neg"], { voltage: 5 }), part("load", "resistor", ["a", "b"], { resistance: 1000 }), part("bi", "ne555", P8), part("pull", "resistor", ["a", "b"], { resistance: 1000 })];
  const wires = [wire("load", "a", "v", "pos"), wire("load", "b", "v", "neg"), wire("bi", "8", "v", "pos"), wire("bi", "1", "v", "neg"), wire("bi", "4", "v", "pos"), wire("bi", "6", "v", "neg"), wire("pull", "a", "v", "pos"), wire("pull", "b", "bi", "2")];
  const control = (id: string) => {
    if (farads === 0) return;
    components.push(part(`dec-${id}`, "capacitor", ["a", "b"], { capacitance: farads }));
    wires.push(wire(`dec-${id}`, "a", id, "5"), wire(`dec-${id}`, "b", "v", "neg"));
  };
  control("bi");
  for (let i = 0; i < count; i++) {
    const [t, ra, rb, ct] = [`t${i}`, `ra${i}`, `rb${i}`, `ct${i}`] as [string, string, string, string];
    components.push(part(t, "ne555", P8), part(ra, "resistor", ["a", "b"], { resistance: 1000 }), part(rb, "resistor", ["a", "b"], { resistance: 20_000 + 3000 * i }), part(ct, "capacitor", ["a", "b"], { capacitance: 100e-9 }));
    wires.push(wire(t, "8", "v", "pos"), wire(t, "1", "v", "neg"), wire(t, "4", "v", "pos"), wire(ra, "a", "v", "pos"), wire(ra, "b", t, "7"), wire(rb, "a", t, "7"), wire(rb, "b", t, "6"), wire(t, "2", t, "6"), wire(ct, "a", t, "6"), wire(ct, "b", "v", "neg"));
    control(t);
  }
  return { components, wires };
}

beforeAll(async () => {
  await initCore();
});

describe("a settled CTL costs no more than a bare one", () => {
  it.each(["voltage_source", "bench_psu", "battery_pack"])("on a %s", (supply) => {
    for (const count of [1, 3]) {
      const bare = work(clocks(supply, count, 0), 0.1, 0.6);
      expect(bare.crossings).toBeGreaterThan(200 * count);
      // A pin on its way past a wired CTL is looked for again 1 mV further (ne555.rs, `CTL_RESOLUTION_V`). In the delay
      // before DIS turns it round that is aimed at once a crossing, and dropped unread: no pass, no solve.
      expectNoMoreThan(work(clocks(supply, count, 10e-9), 0.1, 0.6), { ...bare, events: bare.events + bare.crossings });
    }
  });
});

/** The board of sap1-catalog.test.ts, against the counts of the engine before CTL was modelled (5beef12b), over its first second. */
const DIR = process.env.BROWNOUT_SAP1_BOARDS ?? defaultBoardsDir();
const file = ["sap1-max-ideal-running-catalog.sim.json", "sap1-max-ideal-running.sim.json"].map((name) => path.join(DIR, name)).find((f) => fs.existsSync(f));

const BEFORE: [string, Work][] = [
  ["voltage_source", { events: 41_978, passes: 42_634, "closed-form solves": 3744, crossings: 1873, "chip reads": 81_471, "rail moves": 0, "rail sensitivities": 0 }],
  ["battery_pack", { events: 78_510, passes: 42_806, "closed-form solves": 3748, crossings: 1877, "chip reads": 105_109, "rail moves": 19_640, "rail sensitivities": 15_790 }],
];

// OUT and DIS follow a comparator 0.5 or about 1.4 us late, so each of the two clocks' edges is two instants and the battery's
// rail is brought to both: some 1900 more of its cheapest step.
const DELAYED: Partial<Work> = { "rail moves": 21_520 };

describe.skipIf(!file)("the breadboard computer costs what it did before CTL was modelled", () => {
  it.each(BEFORE)("on a %s", (kind, before) => {
    const board = withAppCatalogUids(withProgramInRam(loadSap1(file!)));
    Object.assign(board.components.find((c) => c.id === "PSU1")!, { kind, params: { voltage: 5 } });
    expectNoMoreThan(work(board, 0, 1), kind === "battery_pack" ? { ...before, ...DELAYED } : before);
  }, 60_000);
});
