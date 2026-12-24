/**
 * The boards of test/sim/engine/floating-supply-transistors.test.ts (a transistor pair in a circuit with a supply that
 * nothing joins to the first) on the core, by the public host only.
 *
 * Every board here is declined at compile (SNAPDECL1): its pair switches each other over, which needs classic's
 * balance test and snap-over march (56ce41a3), not built on the core (compile/snap-loops.ts,
 * `topology:transistor-snap-loop:q1+q2`). Before that decline, 355cb057's boards (the open button joins bat1 to the
 * inverter chain on bat2) were declined by the Rust load for the joint hub rail (W3-H stage 2), and the core ran the
 * boards without the button: there the floating supply changed nothing (readings equal to one grounded battery's,
 * FLOATQ1), but the core rested on the balance point and the blinker never started. A host asked for the core or for
 * either engine now runs all of them on classic and says why, with classic's readings.
 */
import { beforeAll, describe, expect, it } from "vitest";
import { HeadlessRunner } from "../../src/host/headless.js";
import { CORE_IMPLEMENTED_KINDS } from "../../src/core/kinds.js";
import { initCore } from "../../src/core/wasm.js";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";

type Component = SimCircuit["components"][number];
type Pair = "blinker" | "latch" | "mos-latch";
type Supply = "bat1" | "bat2";

const part = (id: string, kind: string, pins: string, params: Record<string, number> = {}): Component =>
  ({ id, kind, pins: pins.split(" ").map((pinId) => ({ id: pinId })), params });
const battery = (id: string): Component =>
  part(id, "battery_pack", "pos neg", { voltage: 5, rInternal: 0.5, capacityAh: 2, charge: 1 });
const npn = (id: string): Component =>
  part(id, "bjt_npn", "c b e", { Is: 1e-14, betaF: 100, betaR: 1, nF: 1, nR: 1, earlyVoltage: 75 });
const nmos = (id: string): Component => part(id, "nmos", "d g s", { vto: 1.5, k: 0.01, lambda: 0, cgs: 0, cgd: 0 });
const resistor = (id: string, resistance: number): Component => part(id, "resistor", "a b", { resistance });
const capacitor = (id: string): Component => part(id, "capacitor", "a b", { capacitance: 1e-7 });

interface Board {
  pair: Pair;
  supply: Supply;
  /** "button": 355cb057's board; "apart": the chain on bat2 with no button; "alone": bat1 and the pair only. */
  chain: "button" | "apart" | "alone";
  grounds?: number;
  rc?: [number, number];
}

/** 355cb057's board, with a MOSFET latch beside its BJT pair and two ways to leave the button out. */
function board({ pair, supply, chain, grounds, rc = [1e3, 1e3] }: Board): SimCircuit {
  const [c, b, e] = pair === "mos-latch" ? ["d", "g", "s"] : ["c", "b", "e"];
  const q = pair === "mos-latch" ? nmos : npn;
  const components = [battery("bat1"), q("q1"), q("q2"), resistor("rc1", rc[0]), resistor("rc2", rc[1]), resistor("rb1", 47e3), resistor("rb2", 47e3)];
  const wires = [`${supply}.pos rc1.a`, `rc1.b q1.${c}`, `${supply}.pos rc2.a`, `rc2.b q2.${c}`, `${supply}.neg q1.${e}`, `${supply}.neg q2.${e}`];
  if (chain !== "alone") {
    components.push(battery("bat2"), part("ic", "74ls04", "1a 1y 2a 2y 3a 3y gnd 4y 4a 5y 5a 6y 6a vcc"));
    wires.push("bat2.pos ic.vcc", "bat2.neg ic.gnd", "ic.1y ic.2a", "ic.2y ic.3a", "ic.3y ic.4a", "ic.4y ic.5a", "ic.5y ic.6a");
  }
  if (chain === "button") {
    components.push(part("button", "push_button", "a b", { closed: 0 }));
    wires.push("bat1.pos button.a", "button.b ic.1a");
  }
  if (pair === "blinker") {
    components.push(capacitor("c1"), capacitor("c2"));
    wires.push(`${supply}.pos rb1.a`, "rb1.b q1.b", `${supply}.pos rb2.a`, "rb2.b q2.b", "q1.c c1.a", "c1.b q2.b", "q2.c c2.a", "c2.b q1.b");
  } else wires.push(`q1.${c} rb2.a`, `rb2.b q2.${b}`, `q2.${c} rb1.a`, `rb1.b q1.${b}`);
  if (grounds !== undefined) {
    components.push(resistor("grounds", grounds));
    wires.push("grounds.a bat1.neg", "grounds.b bat2.neg");
  }
  return {
    components,
    wires: wires.map((wire) => {
      const [[fromComponent, fromPin], [toComponent, toPin]] = wire.split(" ").map((end) => end.split("."));
      return { from_component: fromComponent!, from_pin: fromPin!, to_component: toComponent!, to_pin: toPin! };
    }),
  };
}

/** The pair's output voltages above its own supply's negative, at the end, and how often q1's turned off. */
function run(engine: "classic" | "core" | "auto", spec: Board) {
  const runner = new HeadlessRunner({ engine, coreSupportedKinds: CORE_IMPLEMENTED_KINDS });
  runner.load(board(spec));
  const read = runner.readout;
  const out = spec.pair === "mos-latch" ? "d" : "c";
  const volts = (id: string, pin: string): number => read.getNetV()[read.getNetIdForPin(id, pin)!]!;
  const collector = (id: string): number => volts(id, out) - volts(spec.supply, "neg");
  let rises = 0;
  let high = true;
  const result = runner.run({
    durationS: spec.pair === "blinker" ? 0.03 : 1e-3,
    onSample: () => {
      const now = collector("q1") > 1.75;
      if (now && !high) rises++;
      high = now;
    },
  });
  return {
    active: runner.activeEngine,
    reasons: runner.engineFallbackReasons.join("; "),
    simulatedS: result.simulatedS,
    collectors: [collector("q1"), collector("q2")],
    rises,
  };
}

beforeAll(async () => {
  await initCore();
});

describe("355cb057's boards with a floating supply, on a host asked for the core", () => {
  const BOARDS: Board[] = [
    { pair: "blinker", supply: "bat1", chain: "button", rc: [1e3, 1e3] },
    { pair: "blinker", supply: "bat2", chain: "button", rc: [1e3, 1e3] },
    { pair: "latch", supply: "bat1", chain: "button", rc: [1e3, 1e3] },
    { pair: "latch", supply: "bat2", chain: "button", rc: [1e3, 1e3] },
    { pair: "latch", supply: "bat2", chain: "button", rc: [470, 1012] },
    { pair: "latch", supply: "bat2", chain: "button", rc: [1012, 470] },
  ];

  it.each(BOARDS)("are declined, and run as on classic: $pair on $supply with $rc", (spec) => {
    const classic = run("classic", spec);
    for (const engine of ["core", "auto"] as const) {
      const got = run(engine, spec);
      expect(got.active).toBe("classic");
      expect(got.reasons).toBe("topology:transistor-snap-loop:q1+q2");
      expect(got.collectors).toEqual(classic.collectors);
      expect(got.rises).toBe(classic.rises);
    }
    // Classic switches the pair over: one side on, one off, and the blinker blinks.
    expect(Math.abs(classic.collectors[0]! - classic.collectors[1]!)).toBeGreaterThan(4);
    if (spec.pair === "blinker") expect(classic.rises).toBeGreaterThanOrEqual(4);
  });

  it.each(BOARDS)("are declined with the grounds joined too: $pair on $supply with $rc", (spec) => {
    const got = run("core", { ...spec, grounds: 1e6 });
    expect(got.active).toBe("classic");
    expect(got.reasons).toBe("topology:transistor-snap-loop:q1+q2");
  });
});

describe("a transistor pair on a supply that nothing joins to the first, on the core", () => {
  const CASES: [Pair, Supply, [number, number]][] = [
    ["blinker", "bat1", [1e3, 1e3]],
    ["blinker", "bat2", [1e3, 1e3]],
    ["latch", "bat1", [1e3, 1e3]],
    ["latch", "bat2", [1e3, 1e3]],
    ["mos-latch", "bat1", [1e3, 1e3]],
    ["mos-latch", "bat2", [1e3, 1e3]],
    ["mos-latch", "bat2", [470, 1012]],
    ["mos-latch", "bat2", [1012, 470]],
  ];

  it.each(CASES)("is declined as on one grounded battery: %s on %s with %j", (pair, supply, rc) => {
    const alone = run("core", { pair, supply: "bat1", chain: "alone", rc });
    const apart = run("core", { pair, supply, chain: "apart", rc });
    expect([alone.active, apart.active]).toEqual(["classic", "classic"]);
    expect([alone.reasons, apart.reasons]).toEqual(["topology:transistor-snap-loop:q1+q2", "topology:transistor-snap-loop:q1+q2"]);
  });

  it.each<[Supply, [number, number]]>([["bat1", [470, 1012]], ["bat2", [470, 1012]], ["bat2", [1012, 470]]])(
    "falls back to classic for an unequal BJT latch, as it does on one grounded battery: %s with %j",
    (supply, rc) => {
      for (const spec of [{ pair: "latch", supply, chain: "apart", rc }, { pair: "latch", supply: "bat1", chain: "alone", rc }] as Board[]) {
        const auto = run("auto", spec);
        expect(auto.active).toBe("classic");
        expect(auto.reasons).toBe("topology:transistor-snap-loop:q1+q2");
        expect(auto.collectors).toEqual(run("classic", spec).collectors);
      }
    },
  );

  // The core would rest on the balance point and the blinker would never start (FLOATQ1's `it.fails`): classic's
  // remedy for a pair that switches each other over (56ce41a3) is not built on the core, so the core declines the
  // pair (SNAPDECL1) and classic switches it over. When the remedy lands, these go back to `active: "core"` within W0.
  it.each(CASES)("switches over as classic does, on classic: %s on %s with %j", (pair, supply, rc) => {
    const spec: Board = { pair, supply, chain: "apart", rc };
    const classic = run("classic", spec);
    for (const engine of ["core", "auto"] as const) {
      const got = run(engine, spec);
      expect(got.active, engine).toBe("classic");
      expect(got.reasons, engine).toBe("topology:transistor-snap-loop:q1+q2");
      expect(got.collectors, engine).toEqual(classic.collectors);
      expect(got.rises, engine).toBe(classic.rises);
    }
    expect(Math.abs(classic.collectors[0]! - classic.collectors[1]!)).toBeGreaterThan(4);
    if (pair === "blinker") expect(classic.rises).toBeGreaterThanOrEqual(4);
  });
});
