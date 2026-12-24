/**
 * SNAPDECL1 (release blocker 19, interim): transistors that switch each other over are declined by the core and run
 * on classic, which has the balance test and the snap-over march (56ce41a3) the core has not built.
 *
 * The test is classic's own (findRegenerativeLoops, src/sim/engine/regenerative-loops.ts:66), so the two engines agree
 * on every loop classic treats; past its reach (rings of three or more, loops through JFETs, a search that cannot
 * finish) the core declines too. Boards with transistors and no such loop stay on the core.
 */
import { beforeAll, describe, expect, it } from "vitest";
import { planAnalysisEngine } from "../../src/analysis/engine.js";
import { snapLoopDecline } from "../../src/core/compile/snap-loops.js";
import { CoreEngine } from "../../src/core/engine.js";
import { CoreUnsupportedError } from "../../src/core/errors.js";
import { CORE_IMPLEMENTED_KINDS } from "../../src/core/kinds.js";
import { initCore } from "../../src/core/wasm.js";
import { HeadlessRunner } from "../../src/host/headless.js";
import { buildNets } from "../../src/sim/engine/graph.js";
import { findRegenerativeLoops } from "../../src/sim/engine/regenerative-loops.js";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";

type Component = SimCircuit["components"][number];

// Pins by kind, in the order the lines below give their nets; "+" and "-" are the 5 V supply's.
const PINS: Record<string, string[]> = {
  bjt_npn: ["c", "b", "e"], bjt_pnp: ["c", "b", "e"], nmos: ["d", "g", "s"], pmos: ["d", "g", "s"],
  njfet: ["d", "g", "s"], resistor: ["a", "b"], capacitor: ["a", "b"], led: ["anode", "cathode"],
  switch: ["a", "b"], speaker: ["a", "b"], dc_motor: ["a", "b"],
};
const PARAMS: Record<string, Record<string, number>> = {
  bjt_npn: { Is: 1e-14, betaF: 100, betaR: 1, nF: 1, nR: 1, earlyVoltage: 75 },
  bjt_pnp: { Is: 1e-14, betaF: 100, betaR: 1, nF: 1, nR: 1, earlyVoltage: 75 },
  nmos: { vto: 1.5, k: 0.01, lambda: 0, cgs: 0, cgd: 0 },
  pmos: { vto: -1.5, k: 0.01, lambda: 0, cgs: 0, cgd: 0 },
  capacitor: { capacitance: 1e-7 },
  switch: { closed: 1 },
};

/** A board from lines "id kind net net ..." on a 5 V source; a resistor's value is its id's number after "@". */
function board(...lines: string[]): SimCircuit {
  const components: Component[] = [{ id: "v", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 5 } } as Component];
  const onNet = new Map<string, [string, string][]>([["+", [["v", "pos"]]], ["-", [["v", "neg"]]]]);
  for (const line of lines) {
    const [named, kind, ...nets] = line.split(" ") as [string, string, ...string[]];
    const [id, value] = named.split("@") as [string, string | undefined];
    const pins = PINS[kind] ?? nets.map((_, k) => `p${k}`);
    const params = kind === "resistor" ? { resistance: Number(value ?? 1e4) } : { ...(PARAMS[kind] ?? {}) };
    components.push({ id, kind, pins: pins.map((pin) => ({ id: pin })), params } as Component);
    nets.forEach((net, k) => onNet.set(net, [...(onNet.get(net) ?? []), [id, pins[k]!]]));
  }
  const wires = [...onNet.values()].flatMap((pins) =>
    pins.slice(1).map((pin, i) => ({ from_component: pins[i]![0], from_pin: pins[i]![1], to_component: pin[0], to_pin: pin[1] })),
  );
  return { components, wires };
}

const BLINKER = [
  "rc1@1000 resistor + c1", "rc2@1000 resistor + c2", "rb1@47000 resistor + b1", "rb2@47000 resistor + b2",
  "k1 capacitor c1 b2", "k2 capacitor c2 b1", "q1 bjt_npn c1 b1 -", "q2 bjt_npn c2 b2 -",
];
const latch = (q: string, w: "c" | "d") =>
  [`rc1@1000 resistor + ${w}1`, `rc2@1000 resistor + ${w}2`, `rb1@47000 resistor ${w}2 g1`, `rb2@47000 resistor ${w}1 g2`, `q1 ${q} ${w}1 g1 -`, `q2 ${q} ${w}2 g2 -`];
const ring = (n: number, rb: number[], cap: boolean) =>
  Array.from({ length: n }, (_, k) => {
    const i = k + 1;
    const next = (i % n) + 1;
    return [`rc${i}@1000 resistor + c${i}`, `rb${next}@${rb[k]} resistor c${i} b${next}`, `q${i} bjt_npn c${i} b${i} -`, ...(cap ? [`k${i} capacitor b${i} -`] : [])];
  }).flat();

/** Boards with a loop, and the reason the core gives. */
const LOOPS: [string, string[], string][] = [
  ["a two-transistor blinker (through capacitors)", BLINKER, "topology:transistor-snap-loop:q1+q2"],
  ["a symmetric BJT latch", latch("bjt_npn", "c"), "topology:transistor-snap-loop:q1+q2"],
  ["a symmetric MOSFET latch", latch("nmos", "d"), "topology:transistor-snap-loop:q1+q2"],
  ["a latch of an NPN and a PNP", ["q1 bjt_npn x y -", "q2 bjt_pnp y x +", "r resistor y -", "l@1000 resistor + x"], "topology:transistor-snap-loop:q1+q2"],
  [
    "a latch of an NPN and an NMOS",
    ["rc1@1000 resistor + c1", "rd2@1000 resistor + d2", "rb1@47000 resistor d2 b1", "q1 bjt_npn c1 b1 -", "q2 nmos d2 c1 -"],
    "topology:transistor-snap-loop:q1+q2",
  ],
  [
    "a Schmitt trigger",
    ["ri resistor in b1", "vi@10000 resistor + in", "vg@10000 resistor in -", "rc1@1000 resistor + c1", "rc2@1000 resistor + c2", "rx resistor c1 b2", "re@100 resistor e -", "q1 bjt_npn c1 b1 e", "q2 bjt_npn c2 b2 e"],
    "topology:transistor-snap-loop:q1+q2",
  ],
  ["a ring of three inverters, unequal, with base capacitors", ring(3, [10e3, 12e3, 8.2e3], true), "topology:transistor-snap-loop:past-classic:q1+q2+q3"],
  ["a ring of three inverters, resistors only", ring(3, [10e3, 10e3, 10e3], false), "topology:transistor-snap-loop:past-classic:q1+q2+q3"],
  ["a ring of five inverters", ring(5, [10e3, 10e3, 10e3, 10e3, 10e3], true), "topology:transistor-snap-loop:past-classic:q1+q2+q3+q4+q5"],
];

/** Boards with transistors and no loop (classic's "finds none" list, regenerative-loops.test.ts). */
const NO_LOOPS: [string, string[], newtonFails?: true][] = [
  ["LED drivers on one supply", [1, 2, 3].flatMap((i) => [`d${i} led + a${i}`, `r${i}@330 resistor a${i} c${i}`, `b${i} resistor in${i} b${i}`, `s${i} switch + in${i}`, `q${i} bjt_npn c${i} b${i} -`])],
  ["a Darlington pair", ["r@1000 resistor + c", "b@100000 resistor in b1", "s switch + in", "q1 bjt_npn c b1 m", "q2 bjt_npn c m -"], true],
  ["a current mirror", ["r@4700 resistor + x", "q1 bjt_npn x x -", "q2 bjt_npn y x -", "l@1000 resistor + y"]],
  ["a two-stage amplifier with feedback", ["r1@10000 resistor + c1", "r2@1000 resistor + c2", "e@1000 resistor e2 -", "f@47000 resistor e2 b1", "q1 bjt_npn c1 b1 -", "q2 bjt_npn c2 c1 e2"], true],
  ["a MOSFET low-side switch", ["l@100 resistor + d", "g@10000 resistor + g", "q nmos d g -"]],
];

/** `engine` undefined: the host's default (classic), told nothing, as DECLINE1's routing table has it. */
function run(engine: "classic" | "core" | "auto" | undefined, circuit: SimCircuit) {
  const runner = new HeadlessRunner(engine === undefined ? {} : { engine, coreSupportedKinds: CORE_IMPLEMENTED_KINDS });
  runner.load(circuit);
  const result = runner.run({ durationS: 2e-3, maxSteps: 50_000 });
  const netV = runner.readout.getNetV();
  return { active: runner.activeEngine, reasons: [...runner.engineFallbackReasons], netV, simulatedS: result.simulatedS };
}

beforeAll(async () => {
  await initCore();
});

describe("the core declines transistors that switch each other over, and the board runs on classic", () => {
  it.each(LOOPS)("%s", (_name, lines, reason) => {
    const circuit = board(...lines);
    const classic = run(undefined, circuit);
    expect([classic.active, classic.reasons]).toEqual(["classic", []]);
    for (const engine of ["core", "auto"] as const) {
      const got = run(engine, circuit);
      expect(got.active, engine).toBe("classic");
      expect(got.reasons, engine).toEqual([reason]);
      expect(got.netV, engine).toEqual(classic.netV);
      expect(got.simulatedS, engine).toBe(classic.simulatedS);
    }
  });

  it.each(LOOPS)("in exact mode too, and in the analyses' planner: %s", (_name, lines, reason) => {
    const circuit = board(...lines);
    const exact = new CoreEngine();
    let thrown: unknown;
    try {
      exact.load(circuit, CORE_IMPLEMENTED_KINDS, { noSolutionCache: true, noRailShortcut: true, integrationMethod: "trap" });
    } catch (error) {
      thrown = error;
    }
    expect(thrown).toBeInstanceOf(CoreUnsupportedError);
    expect((thrown as CoreUnsupportedError).reasons).toEqual([reason]);
    const plan = planAnalysisEngine([circuit], { coreSupportedKinds: CORE_IMPLEMENTED_KINDS });
    expect(plan.engine).toBe("classic");
    expect(plan.fallbackReasons).toEqual([reason]);
    expect(() => planAnalysisEngine([circuit], { engine: "core", coreSupportedKinds: CORE_IMPLEMENTED_KINDS })).toThrow(reason);
  });

  it.each(NO_LOOPS)("but does not decline one without a loop: %s", (_name, lines, newtonFails) => {
    const circuit = board(...lines);
    expect(snapLoopDecline(circuit, buildNets(circuit))).toBeNull();
    for (const engine of ["core", "auto"] as const) {
      const got = run(engine, circuit);
      if (newtonFails) {
        // Not this decline: the core's load Newton fails on these on the base as here, and they run on classic.
        expect(got.active, engine).toBe("classic");
        expect(got.reasons, engine).toEqual([expect.stringMatching(/^solve-failed:partition \d+ \(\d+ node\(s\)\): Newton did not converge/)]);
      } else expect({ active: got.active, reasons: got.reasons }, engine).toEqual({ active: "core", reasons: [] });
    }
  });
});

describe("the test is classic's own", () => {
  // Classic's cases, wired by position as regenerative-loops.test.ts wires them.
  const positional = (...lines: string[]): SimCircuit => {
    const components: Component[] = [{ id: "v", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: {} } as Component];
    const onNet = new Map<string, [string, string][]>([["+", [["v", "pos"]]], ["-", [["v", "neg"]]]]);
    for (const line of lines) {
      const [id, kind, ...nets] = line.split(" ") as [string, string, ...string[]];
      components.push({ id, kind, pins: nets.map((_, k) => ({ id: `p${k}` })), params: {} } as Component);
      nets.forEach((net, k) => onNet.set(net, [...(onNet.get(net) ?? []), [id, `p${k}`]]));
    }
    const wires = [...onNet.values()].flatMap((pins) =>
      pins.slice(1).map((pin, i) => ({ from_component: pins[i]![0], from_pin: pins[i]![1], to_component: pin[0], to_pin: pin[1] })),
    );
    return { components, wires };
  };
  const CLASSIC_CASES: string[][] = [
    BLINKER,
    ["q1 bjt_npn x y -", "q2 bjt_pnp y x +", "r resistor y -"],
    ["ri resistor in b1", "vi potentiometer + in -", "rc1 resistor + c1", "rc2 resistor + c2", "rx resistor c1 b2", "re resistor e -", "q1 bjt_npn c1 b1 e", "q2 bjt_npn c2 b2 e"],
    ["sense resistor e -", ...Array.from({ length: 16 }, (_, i) => [`r${i} resistor + x${i}`, `b${i} resistor in y${i}`, `t${i} bjt_npn x${i} y${i} e`]).flat(), ...BLINKER],
    ["sw switch + rail", ...[1, 2, 3, 4].flatMap((i) => [`u${i} resistor rail b${i}`, `b${i} resistor b${i} in${i}`, `s${i} switch in${i} -`, `q${i} bjt_pnp c${i} b${i} rail`, `r${i} resistor c${i} a${i}`, `d${i} led a${i} -`])],
    ["sense resistor e -", ...[1, 2, 3, 4].flatMap((i) => [`r${i} resistor + c${i}`, `b${i} resistor in b${i}`, `q${i} bjt_npn c${i} b${i} e`]), "s switch + in"],
    ["b resistor in b", "s switch + in", "q1 bjt_npn + b o", "q2 bjt_pnp - b o", "l speaker o -"],
    ["m dc_motor o1 o2", "s1 switch + i1", "s2 switch + i2", "g1 resistor i1 -", "g2 resistor i2 -", "q1 nmos o1 i1 -", "q2 pmos o1 i1 +", "q3 nmos o2 i2 -", "q4 pmos o2 i2 +"],
    ["r1 resistor + c1", "r2 resistor + c2", "e resistor e2 -", "f resistor e2 b1", "q1 bjt_npn c1 b1 -", "q2 bjt_npn c2 c1 e2"],
  ].map((lines) => lines.map((line) => line.replace(/@\d+/, "")));

  it.each(CLASSIC_CASES.map((lines, k) => [k, lines] as const))("declines exactly where classic finds a loop: case %i", (_k, lines) => {
    const circuit = positional(...lines);
    const nets = buildNets(circuit);
    const classic = findRegenerativeLoops(circuit.components, nets);
    expect(snapLoopDecline(circuit, nets)).toBe(classic.length > 0 ? `topology:transistor-snap-loop:${classic[0]!.join("+")}` : null);
  });

  it("past classic's reach: a ring classic leaves out, and loops of JFETs", () => {
    const bjtRing = positional(...[1, 2, 3].flatMap((i) => [`r${i} resistor + c${i}`, `x${i} resistor c${i} b${(i % 3) + 1}`, `q${i} bjt_npn c${i} b${i} -`]));
    expect(findRegenerativeLoops(bjtRing.components, buildNets(bjtRing))).toEqual([]);
    expect(snapLoopDecline(bjtRing, buildNets(bjtRing))).toBe("topology:transistor-snap-loop:past-classic:q1+q2+q3");
    const jfetRing = board(...[1, 2, 3].flatMap((i) => [`r${i}@1000 resistor + d${i}`, `x${i} resistor d${i} g${(i % 3) + 1}`, `j${i} njfet d${i} g${i} -`]));
    expect(snapLoopDecline(jfetRing, buildNets(jfetRing))).toBe("topology:transistor-snap-loop:past-classic:j1+j2+j3");
    const jfetLatch = board("r1@1000 resistor + d1", "r2@1000 resistor + d2", "x1 resistor d1 g2", "x2 resistor d2 g1", "j1 njfet d1 g1 -", "j2 njfet d2 g2 -");
    expect(snapLoopDecline(jfetLatch, buildNets(jfetLatch))).toBe("topology:transistor-snap-loop:past-classic:j1+j2");
  });
});
