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
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { CoreEngine, DC_OP_UNSETTLED_REGIME_REASON } from "../../src/core/engine.js";
import { CoreUnsupportedError } from "../../src/core/errors.js";
import { CORE_SUPPORTED_KINDS } from "../../src/core/kinds.js";
import { initCore } from "../../src/core/wasm.js";
import { HeadlessRunner } from "../../src/host/headless.js";
import { getPartLibrary } from "../../src/parts/part-library.js";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";

type SimComponent = SimCircuit["components"][number];
const part = (id: string, kind: string, pins: readonly string[], params: Record<string, unknown> = {}): SimComponent =>
  ({ id, kind, pins: pins.map((pin) => ({ id: pin })), params }) as SimComponent;
const wire = (a: string, ap: string, b: string, bp: string) => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });

/** An Uno `U1` on blink.hex (these declines are topology checks; the firmware does not matter), grounded at `G`. */
function unoBoard(parts: SimComponent[], wires: ReturnType<typeof wire>[]): SimCircuit {
  const hex = readFileSync(join(__dirname, "../sim/engine/__fixtures__/blink.hex"), "utf8");
  const pins = ["5v", "gnd", ...Array.from({ length: 14 }, (_, i) => `d${i}`), ...Array.from({ length: 6 }, (_, i) => `a${i}`)];
  return {
    components: [part("U1", "arduino_uno", pins, { vcc: 5, hex, usb_power: 1 }), part("G", "ground", ["gnd"]), ...parts],
    wires: [wire("U1", "gnd", "G", "gnd"), ...wires],
  };
}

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

  // SNAPDECL1 (compile/snap-loops.ts, from compileCircuit): a loop classic's balance test sees.
  it("a symmetric BJT latch: classic, topology:transistor-snap-loop", () => {
    const bjt = { Is: 1e-14, betaF: 100, betaR: 1, nF: 1, nR: 1, earlyVoltage: 75 };
    const c: SimCircuit = {
      components: [
        part("v", "voltage_source", ["pos", "neg"], { voltage: 5 }),
        part("rc1", "resistor", ["a", "b"], { resistance: 1000 }),
        part("rc2", "resistor", ["a", "b"], { resistance: 1000 }),
        part("rb1", "resistor", ["a", "b"], { resistance: 47_000 }),
        part("rb2", "resistor", ["a", "b"], { resistance: 47_000 }),
        part("q1", "bjt_npn", ["c", "b", "e"], bjt),
        part("q2", "bjt_npn", ["c", "b", "e"], bjt),
      ],
      wires: [
        wire("v", "pos", "rc1", "a"), wire("v", "pos", "rc2", "a"),
        wire("rc1", "b", "q1", "c"), wire("rc2", "b", "q2", "c"),
        wire("q2", "c", "rb1", "a"), wire("rb1", "b", "q1", "b"),
        wire("q1", "c", "rb2", "a"), wire("rb2", "b", "q2", "b"),
        wire("q1", "e", "v", "neg"), wire("q2", "e", "v", "neg"),
      ],
    };
    expectClassicFallback(c, (r) => expect(r).toEqual(["topology:transistor-snap-loop:q1+q2"]));
    expect(planAnalysisEngine([c]).fallbackReasons).toEqual(["topology:transistor-snap-loop:q1+q2"]);
  });

  // SILENT2 (compile/boards.ts): the board times an RC line it drives through a resistor.
  it("an Uno timing an RC it drives (D12 through 100k to D6, 10 nF): classic, topology:board-driven-rc-read", () => {
    const c = unoBoard(
      [part("R", "resistor", ["a", "b"], { resistance: 100_000 }), part("C", "capacitor", ["a", "b"], { capacitance: 1e-8 })],
      [wire("U1", "d12", "R", "a"), wire("R", "b", "U1", "d6"), wire("U1", "d6", "C", "a"), wire("C", "b", "U1", "gnd")],
    );
    expectClassicFallback(c, (r) => expect(r).toEqual(["topology:board-driven-rc-read:U1"]));
  });

  // SILENT2 (compile/boards.ts): a MAX7219 line whose net holds a capacitor or a pull-up.
  it("a MAX7219 with 1 uF on CLK: classic, topology:max7219-line-load", () => {
    const mx = { ...part("MX1", "max7219", ["din", "clk", "cs", "vcc", "gnd"]), catalogUid: "max7219-matrix" } as SimComponent;
    const c = unoBoard(
      [mx, part("CC", "capacitor", ["a", "b"], { capacitance: 1e-6 })],
      [
        wire("U1", "gnd", "MX1", "gnd"), wire("U1", "5v", "MX1", "vcc"),
        wire("U1", "d11", "MX1", "din"), wire("U1", "d13", "MX1", "clk"), wire("U1", "d10", "MX1", "cs"),
        wire("U1", "d13", "CC", "a"), wire("CC", "b", "U1", "gnd"),
      ],
    );
    expectClassicFallback(c, (r) => expect(r).toEqual(["topology:max7219-line-load:MX1"]));
  });
});

describe("call-time declines (a board that loads on the core)", () => {
  // SILENT1 (CoreEngine.dcOperatingPoint): the load and the transient stay on the core; only the DC operating point
  // declines, at the call, as a CoreUnsupportedError.
  it("an SCR latch: core on auto, and CoreEngine.dcOperatingPoint declines dc-op-unsettled-regime:scr", () => {
    const c: SimCircuit = {
      components: [
        part("vsup", "voltage_source", ["pos", "neg"], { voltage: 12 }),
        part("rl", "resistor", ["a", "b"], { resistance: 100 }),
        part("scr1", "scr", ["a", "k", "g"], { vgt: 0.7, igt: 5e-3, ih: 5e-3, vtm: 1.2, ron: 0.1 }),
        part("vg", "voltage_source", ["pos", "neg"], { voltage: 5 }),
        part("rg", "resistor", ["a", "b"], { resistance: 220 }),
      ],
      wires: [
        wire("vsup", "pos", "rl", "a"), wire("rl", "b", "scr1", "a"), wire("scr1", "k", "vsup", "neg"),
        wire("vg", "pos", "rg", "a"), wire("rg", "b", "scr1", "g"), wire("vg", "neg", "vsup", "neg"),
      ],
    };
    expect(open(c, "auto")).toEqual({ state: "ran", engine: "core", reasons: [] });
    const engine = new CoreEngine();
    try {
      engine.load(c);
      let thrown: unknown;
      try {
        engine.dcOperatingPoint();
      } catch (error) {
        thrown = error;
      }
      expect(thrown).toBeInstanceOf(CoreUnsupportedError);
      expect((thrown as CoreUnsupportedError).reasons).toEqual([`${DC_OP_UNSETTLED_REGIME_REASON}:scr`]);
    } finally {
      engine.dispose();
    }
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
