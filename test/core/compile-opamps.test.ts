/**
 * W3-O2: compile/opamps.ts. `lm358`, `mcp6002` and `lm386` compile to the
 * op-amp kernel record (codes 41-43): eight pins in catalog order, params
 * `[vcc_min, vcc_max, gain, r_out, i_src, i_snk, i_q, gbw, slew]` from the
 * catalog and classic's `opAmpModelParams` (AR:75-137). Shapes mirror
 * core/src/kinds.rs (opamp.rs).
 */
import { afterEach, describe, expect, it } from "vitest";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { compileCircuit } from "../../src/core/compile/index.js";
import { decodeProgram } from "../../src/core/format.js";
import { CORE_IMPLEMENTED_KINDS, CORE_KIND_CODES } from "../../src/core/kinds.js";
import { resetPartLibrary } from "../../src/parts/part-library.js";

type SimComponent = SimCircuit["components"][number];
type Wire = SimCircuit["wires"][number];

afterEach(() => resetPartLibrary());

const w = (a: string, ap: string, b: string, bp: string): Wire => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
const src = (id: string, voltage: number): SimComponent => ({ id, kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage } });

/** A follower of `vin` (unit 1 on a dual; the lm386's IN+ with IN- grounded), supply on VCC (VS). */
function circuit(kind: "lm358" | "mcp6002" | "lm386", opts: { openVcc?: boolean; params?: Record<string, number> } = {}): SimCircuit {
  const supply = kind === "lm386" ? "6" : "8";
  const components: SimComponent[] = [
    src("v1", 5),
    src("vin", 1),
    { id: "u1", kind, pins: ["1", "2", "3", "4", "5", "6", "7", "8"].map((id) => ({ id })), params: opts.params ?? {} },
  ];
  const wires: Wire[] = [w("v1", "neg", "u1", "4"), w("vin", "pos", "u1", "3"), w("vin", "neg", "v1", "neg")];
  if (kind === "lm386") wires.push(w("u1", "2", "v1", "neg"));
  else wires.push(w("u1", "1", "u1", "2"));
  if (!opts.openVcc) wires.push(w("v1", "pos", "u1", supply));
  return { components, wires };
}

function record(c: SimCircuit) {
  const result = compileCircuit(c);
  if (!result.ok) throw new Error(`declined: ${result.reasons.join(", ")}`);
  const decoded = decodeProgram(result.compiled.program);
  const index = c.components.findIndex((x) => x.id === "u1");
  const device = decoded.devices.find((d) => d.componentIndex === index)!;
  return { kindCode: device.kindCode, params: [...device.params], pins: device.pins.map((p) => p.node), blob: [...device.blob] };
}

function reasons(c: SimCircuit): string[] {
  const result = compileCircuit(c);
  return result.ok ? [] : [...result.reasons];
}

describe("W3-O kind codes", () => {
  it("lm358 41, mcp6002 42, lm386 43, all implemented", () => {
    const codes = CORE_KIND_CODES as Record<string, number>;
    expect([codes.lm358, codes.mcp6002, codes.lm386]).toEqual([41, 42, 43]);
    for (const k of ["lm358", "mcp6002", "lm386"]) expect(CORE_IMPLEMENTED_KINDS.has(k)).toBe(true);
  });
});

describe("compileOpAmp", () => {
  it("emits eight pins and classic's parameters, the catalog's range and quiescent current", () => {
    const a = record(circuit("lm358"));
    expect(a.kindCode).toBe(41);
    expect(a.pins).toHaveLength(8);
    expect(a.blob).toEqual([]);
    expect(a.params.slice(2)).toEqual([1e5, 50, 0.04, 0.02, a.params[6], 1e6, 3e5]);
    expect(a.pins[0]).toBe(a.pins[1]);
    expect(a.pins[3]).toBe(0);
    expect(a.pins[7]).not.toBe(0);
    const m = record(circuit("mcp6002"));
    expect(m.kindCode).toBe(42);
    expect(m.params.slice(2)).toEqual([1e5, 50, 0.023, 0.023, m.params[6], 1e6, 6e5]);
    const l = record(circuit("lm386"));
    expect(l.kindCode).toBe(43);
    expect(l.params.slice(2)).toEqual([20, 2, 0.25, 0.25, l.params[6], 6e6, 3e5]);
    for (const r of [a, m, l]) {
      expect(r.params[0]).toBeGreaterThan(0);
      expect(r.params[1]).toBeGreaterThanOrEqual(r.params[0]);
      expect(r.params[6]).toBeGreaterThanOrEqual(0);
    }
  });

  it("takes classic's overrides (openLoopGain, gbw, slewRate, outputResistance, limits; the lm386's gain)", () => {
    const a = record(circuit("lm358", { params: { openLoopGain: 2e5, gbw: 3e6, slewRate: 1e6, outputResistance: 0.001, sourceCurrentLimit: 0.1, sinkCurrentLimit: 0.05 } }));
    expect(a.params.slice(2)).toEqual([2e5, 0.01, 0.1, 0.05, a.params[6], 3e6, 1e6]);
    expect(record(circuit("lm386", { params: { gain: 200 } })).params[2]).toBe(200);
    expect(record(circuit("lm386", { params: { gain: 0.5 } })).params[2]).toBe(1);
  });

  it("declines an open supply pin (classic reads it as unpowered)", () => {
    expect(reasons(circuit("lm358", { openVcc: true }))).toContain("unsupported-feature:opamp-open-supply:u1");
    expect(reasons(circuit("lm386", { openVcc: true }))).toContain("unsupported-feature:opamp-open-supply:u1");
  });
});
