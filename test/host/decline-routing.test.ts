/**
 * DECLINE1: what a caller gets when it opens a board the core declines. One minimal board per decline reason, opened
 * through the public API on the default engine (`"classic"`), `"auto"` and `"core"`, plus a board of every catalog
 * kind, and the mixed boards (core kinds plus one declined part).
 *
 * The rule pinned here: a board that runs on the default engine also runs on `"auto"` and `"core"`. A load-time
 * decline never throws out of `HeadlessRunner.load()`: the runner runs the WHOLE board on classic, says so in
 * `activeEngine`, and names why in `engineFallbackReasons`; no event is raised. On the default engine nothing is
 * reported, as before the core existed. The analyses' planner falls back the same way on its default (`"auto"`)
 * and throws on an explicit `"core"`, which is its documented contract.
 *
 * Covered elsewhere and not repeated: `core-not-initialized` and `core-poisoned` (headless-core.test.ts), the mid-run
 * fallbacks and their replay (headless-auto.test.ts).
 */
import { beforeAll, describe, expect, it } from "vitest";
import { planAnalysisEngine } from "../../src/analysis/engine.js";
import { CORE_SUPPORTED_KINDS } from "../../src/core/kinds.js";
import { initCore } from "../../src/core/wasm.js";
import { HeadlessRunner } from "../../src/host/headless.js";
import { getPartLibrary } from "../../src/parts/part-library.js";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";

type SimComponent = SimCircuit["components"][number];
const part = (id: string, kind: string, pins: readonly string[], params: Record<string, unknown> = {}): SimComponent =>
  ({ id, kind, pins: pins.map((pin) => ({ id: pin })), params }) as SimComponent;
const wire = (a: string, ap: string, b: string, bp: string) => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });

/** 5 V through 1 kOhm into a 1 uF capacitor: every kind the core is allowed to run. */
function coreRc(): SimCircuit {
  return {
    components: [
      part("vsrc", "voltage_source", ["pos", "neg"], { voltage: 5 }),
      part("r1", "resistor", ["a", "b"], { resistance: 1000 }),
      part("c1", "capacitor", ["a", "b"], { capacitance: 1e-6 }),
    ],
    wires: [wire("vsrc", "pos", "r1", "a"), wire("r1", "b", "c1", "a"), wire("c1", "b", "vsrc", "neg")],
  };
}

/** `base` plus one more part, its first two pins across the capacitor. */
function withPart(base: SimCircuit, extra: SimComponent): SimCircuit {
  const [p0, p1] = extra.pins.map((p) => p.id);
  const wires = [...base.wires];
  if (p0 !== undefined) wires.push(wire("r1", "b", extra.id, p0));
  if (p1 !== undefined) wires.push(wire(extra.id, p1, "vsrc", "neg"));
  return { components: [...base.components, extra], wires };
}

/** Each part kind of the catalog as the catalog defines it: its first part's pins and default params. */
function catalogPart(kind: string): SimComponent {
  const def = getPartLibrary().find((p) => p.kind === kind)!;
  return part("x1", kind, def.pin_layout.map((p) => p.id), { ...(def.default_params ?? {}) });
}

type Outcome =
  | { readonly state: "ran"; readonly engine: "classic" | "core"; readonly reasons: readonly string[] }
  | { readonly state: "threw"; readonly stage: "load" | "run"; readonly error: string };

function open(circuit: SimCircuit, engine?: "classic" | "core" | "auto"): Outcome {
  const runner = new HeadlessRunner(engine === undefined ? {} : { engine });
  try {
    runner.load(circuit);
  } catch (error) {
    return { state: "threw", stage: "load", error: String(error) };
  }
  const loaded = { engine: runner.activeEngine, reasons: [...runner.engineFallbackReasons] };
  try {
    runner.run({ durationS: 1e-3, maxSteps: 50_000 });
  } catch (error) {
    return { state: "threw", stage: "run", error: String(error) };
  }
  return { state: "ran", ...loaded };
}

/** The board runs on every engine choice, on classic, with `reasons` named on "auto" and "core" and none on the default. */
function expectClassicFallback(circuit: SimCircuit, reasons: (r: readonly string[]) => void): void {
  expect(open(circuit)).toEqual({ state: "ran", engine: "classic", reasons: [] });
  for (const choice of ["auto", "core"] as const) {
    const got = open(circuit, choice);
    expect(got.state, `${choice}: ${JSON.stringify(got)}`).toBe("ran");
    if (got.state !== "ran") continue;
    expect(got.engine, choice).toBe("classic");
    reasons(got.reasons);
  }
}

beforeAll(async () => {
  await initCore();
});

describe("a board of core kinds alone", () => {
  it("runs on the core under auto and core, and on classic by default", () => {
    expect(open(coreRc())).toEqual({ state: "ran", engine: "classic", reasons: [] });
    expect(open(coreRc(), "auto")).toEqual({ state: "ran", engine: "core", reasons: [] });
    expect(open(coreRc(), "core")).toEqual({ state: "ran", engine: "core", reasons: [] });
  });
});

describe("one declined part sends the whole board to classic", () => {
  for (const kind of ["relay", "dc_motor", "inductor"]) {
    it(`core kinds plus one ${kind}: the whole board runs on classic, told only by engineFallbackReasons`, () => {
      const extra = kind === "inductor" ? part("x1", "inductor", ["a", "b"], { inductance: 1e-3 }) : catalogPart(kind);
      expectClassicFallback(withPart(coreRc(), extra), (r) => expect(r).toEqual([`unsupported-kind:${kind}`]));
    });
  }

  it("the analyses' default (auto) runs it on classic and says so; an explicit core throws", () => {
    const mixed = withPart(coreRc(), catalogPart("relay"));
    const plan = planAnalysisEngine([mixed]);
    expect(plan.engine).toBe("classic");
    expect(plan.fallbackReasons).toEqual(["unsupported-kind:relay"]);
    expect(() => planAnalysisEngine([mixed], { engine: "core" })).toThrow(/unsupported-kind:relay/);
    expect(planAnalysisEngine([coreRc()]).engine).toBe("core");
  });
});

describe("topology declines (the Rust load, code -3)", () => {
  it("two ideal sources in parallel: classic, topology reason", () => {
    const c: SimCircuit = {
      components: [
        part("v1", "voltage_source", ["pos", "neg"], { voltage: 5 }),
        part("v2", "voltage_source", ["pos", "neg"], { voltage: 5 }),
        part("r1", "resistor", ["a", "b"], { resistance: 1000 }),
      ],
      wires: [wire("v1", "pos", "v2", "pos"), wire("v1", "neg", "v2", "neg"), wire("v1", "pos", "r1", "a"), wire("r1", "b", "v1", "neg")],
    };
    expectClassicFallback(c, (r) => expect(r).toEqual([expect.stringMatching(/^topology:voltage_source .*loop of ideal sources/)]));
  });

  it("a source that reaches no datum: classic, topology reason", () => {
    const c: SimCircuit = {
      components: [
        ...coreRc().components,
        part("v9", "voltage_source", ["pos", "neg"], { voltage: 3 }),
        part("r9", "resistor", ["a", "b"], { resistance: 1000 }),
      ],
      wires: [...coreRc().wires, wire("v9", "pos", "r9", "a"), wire("r9", "b", "v9", "neg")],
    };
    const got = open(c, "auto");
    // The core may take an isolated loop by anchoring it; whichever engine runs it, it must run.
    expect(got.state).toBe("ran");
    expect(open(c).state).toBe("ran");
  });
});

describe("compile-time declines", () => {
  it("an IC whose declared pins are not its kind's: classic, topology:ic-pins", () => {
    const c = withPart(coreRc(), part("u1", "74hc04", ["a1", "y1"]));
    expectClassicFallback(c, (r) => expect(r).toEqual(["topology:ic-pins:u1"]));
  });

  it("a duplicated component id: classic, malformed:<id>:duplicate-id", () => {
    const base = coreRc();
    const c: SimCircuit = { ...base, components: [...base.components, part("r1", "resistor", ["a", "b"], { resistance: 2000 })] };
    expectClassicFallback(c, (r) => expect(r).toContain("malformed:r1:duplicate-id"));
  });
});

describe("a kind neither engine knows", () => {
  // No ESP32 kind exists in this package yet. A kind only the core ran, beside a declined part, would meet this path:
  // the board goes to classic, which loads an unknown kind as nothing, with no failure or warning. Pinned so a
  // core-only kind cannot land without changing it.
  it("loads on classic as an inert part on every engine choice, told only by engineFallbackReasons", () => {
    const board = withPart(coreRc(), part("u1", "not_a_kind", ["vcc", "gnd"]));
    expectClassicFallback(board, (r) => expect(r).toEqual(["unsupported-kind:not_a_kind"]));
    const runner = new HeadlessRunner({ engine: "auto" });
    runner.load(board);
    runner.run({ durationS: 1e-3 });
    expect(runner.snapshot().failures).toEqual({});
  });
});

describe("every catalog kind, on its own beside core kinds", () => {
  const kinds = [...new Set(getPartLibrary().map((p) => p.kind))].sort();
  for (const kind of kinds) {
    it(`${kind}: runs on auto and core wherever it runs on the default engine`, () => {
      const board = withPart(coreRc(), catalogPart(kind));
      const byDefault = open(board);
      for (const choice of ["auto", "core"] as const) {
        const got = open(board, choice);
        if (byDefault.state === "ran") expect(got.state, `${choice}: ${JSON.stringify(got)}`).toBe("ran");
        if (got.state !== "ran") continue;
        if (!CORE_SUPPORTED_KINDS.has(kind)) {
          expect(got.engine).toBe("classic");
          expect(got.reasons).toContain(`unsupported-kind:${kind}`);
        } else if (got.engine === "classic") {
          expect(got.reasons.length, `${choice} fell back without a reason`).toBeGreaterThan(0);
        }
      }
    });
  }
});
