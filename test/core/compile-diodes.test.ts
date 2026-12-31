/**
 * W3-D1: compile/diodes.ts. `diode` and `schottky_diode` compile to the `led`
 * record (codes 35, 36) with classic's `stampShockleyJunction` reads for
 * `isLed` false (w3-classic-semantics.md 1.2 and 2.1.1): vf params > specs >
 * 0.7, n params > 1, iRated params > specs.if_max > 0.1, Is params only.
 */
import { afterEach, describe, expect, it } from "vitest";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { compileCircuit } from "../../src/core/compile/index.js";
import { decodeProgram } from "../../src/core/format.js";
import { CORE_IMPLEMENTED_KINDS, CORE_KIND_CODES, CORE_LED_PARAM, CORE_SUPPORTED_KINDS } from "../../src/core/kinds.js";
import { resetPartLibrary } from "../../src/parts/part-library.js";

type SimComponent = SimCircuit["components"][number];

afterEach(() => resetPartLibrary());

/** `5 V --r-- d.a`, `d.k` to the source's negative. */
function circuit(kind: string, params: Record<string, number | string>, catalogUid?: string, pins: string[] = ["a", "k"]): SimCircuit {
  const components: SimComponent[] = [
    { id: "src", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 5 } },
    { id: "r", kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: 1000 } },
    { id: "d", kind, catalogUid, pins: pins.map((id) => ({ id })), params },
  ];
  const w = (a: string, ap: string, b: string, bp: string) => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
  return { components, wires: [w("src", "pos", "r", "a"), w("r", "b", "d", pins[0]!), ...(pins[1] ? [w("d", pins[1], "src", "neg")] : [])] };
}

function record(kind: string, params: Record<string, number | string>, catalogUid?: string) {
  const result = compileCircuit(circuit(kind, params, catalogUid));
  if (!result.ok) throw new Error(`declined: ${result.reasons.join(", ")}`);
  const decoded = decodeProgram(result.compiled.program);
  const device = decoded.devices.find((d) => d.componentIndex === 2)!;
  return { kindCode: device.kindCode, params: [...device.params], pins: device.pins.length, blob: [...device.blob] };
}

describe("compileDiode (W3-D1)", () => {
  it("is implemented on the core and promoted to auto routing (W3-D1f, R174)", () => {
    for (const kind of ["diode", "schottky_diode"]) {
      expect(CORE_IMPLEMENTED_KINDS.has(kind)).toBe(true);
      expect(CORE_SUPPORTED_KINDS.has(kind)).toBe(true);
    }
    expect([CORE_KIND_CODES.diode, CORE_KIND_CODES.schottky_diode]).toEqual([35, 36]);
  });

  it("emits the led record: two positional pins, six params, no blob", () => {
    const r = record("diode", { vf: 0.65, n: 1.5, iRated: 0.2 });
    expect(r.kindCode).toBe(35);
    expect(r.pins).toBe(2);
    expect(r.blob).toEqual([]);
    expect(r.params[CORE_LED_PARAM.vf]).toBe(0.65);
    expect(r.params[CORE_LED_PARAM.n]).toBe(1.5);
    expect(r.params[CORE_LED_PARAM.iRated]).toBe(0.2);
    expect([r.params[CORE_LED_PARAM.isSet], r.params[CORE_LED_PARAM.is], r.params[CORE_LED_PARAM.burnt]]).toEqual([0, 0, 0]);
  });

  it("a bare part takes its only catalog candidate's specs: vf 0.7 / 0.3 and if_max 1 A, n the literal 1", () => {
    // Section 2.1.1: "a bare diode without a uid resolves to its only candidate and therefore gets if_max = 1".
    expect(record("diode", {}).params).toEqual([0.7, 1, 1, 0, 0, 0, 0]);
    const s = record("schottky_diode", {});
    expect(s.kindCode).toBe(36);
    expect(s.params).toEqual([0.3, 1, 1, 0, 0, 0, 0]);
  });

  it("an explicit but unknown catalogUid resolves no specs, so the literals apply: vf 0.7, iRated 0.1", () => {
    expect(record("diode", {}, "no-such-part").params).toEqual([0.7, 1, 0.1, 0, 0, 0, 0]);
    expect(record("schottky_diode", {}, "no-such-part").params).toEqual([0.7, 1, 0.1, 0, 0, 0, 0]);
  });

  it("carries the Is override (SPICE models) and burnt by JS truthiness", () => {
    expect(record("diode", { Is: 2.52e-9, n: 1.752 }).params.slice(1, 5)).toEqual([1.752, 1, 1, 2.52e-9]);
    expect(record("diode", { burnt: "0" }).params[CORE_LED_PARAM.burnt]).toBe(1);
  });

  it("declines what classic cannot stamp: n <= 0, a non-finite value, fewer than two pins", () => {
    const reasons = (c: SimCircuit) => {
      const result = compileCircuit(c);
      return result.ok ? [] : result.reasons;
    };
    expect(reasons(circuit("diode", { n: 0 }))).toContain("malformed:d:non-positive-n");
    expect(reasons(circuit("schottky_diode", { vf: "x" }))).toContain("malformed:d:non-finite-vf");
    expect(reasons(circuit("diode", {}, undefined, ["a"]))).toContain("malformed:d:too-few-pins");
  });
});

describe("compileBreakdownDiode (W3-D2)", () => {
  it("is implemented on the core but not promoted to auto routing", () => {
    for (const kind of ["zener_diode", "tvs_diode"]) {
      expect(CORE_IMPLEMENTED_KINDS.has(kind)).toBe(true);
      expect(CORE_SUPPORTED_KINDS.has(kind)).toBe(false);
    }
    expect(CORE_KIND_CODES.zener_diode).toBe(37);
    expect(CORE_KIND_CODES.tvs_diode).toBe(38);
  });

  it("writes the zener's reads: vf, n, iRated, vz, iz_knee (Is not honoured), bidirectional 0", () => {
    // [vf, n, iRated, vz, izKnee, bidirectional, burnt] (CORE_ZENER_PARAM)
    expect(record("zener_diode", {})).toEqual({ kindCode: 37, params: [0.7, 1, 0.1, 5.1, 0.005, 0, 0], pins: 2, blob: [] });
    expect(record("zener_diode", { vf: 0.6, n: 1.5, iRated: 1, vz: 3.3, iz_knee: 0.001, Is: 1e-9, burnt: 1 }).params).toEqual([0.6, 1.5, 1, 3.3, 0.001, 0, 1]);
  });

  it("writes the TVS's reads: the literal 1.1 V and n 1 (params.vf ignored), vbr into vz, specs not read", () => {
    expect(record("tvs_diode", {})).toEqual({ kindCode: 38, params: [1.1, 1, 0.1, 6.8, 0.005, 0, 0], pins: 2, blob: [] });
    expect(record("tvs_diode", { vf: 0.3, n: 2, vbr: 15, bidirectional: 1, iRated: 1, iz_knee: 0.01 }).params).toEqual([1.1, 1, 1, 15, 0.01, 1, 0]);
  });

  it("declines a non-finite value or n <= 0 as compileDiode does", () => {
    for (const [kind, params, reason] of [
      ["zener_diode", { vz: "x" }, "non-finite-vz"],
      ["zener_diode", { n: 0 }, "non-positive-n"],
      ["tvs_diode", { vbr: "x" }, "non-finite-vbr"],
    ] as const) {
      const result = compileCircuit(circuit(kind, params));
      expect(result.ok).toBe(false);
      if (!result.ok) expect(result.reasons).toEqual([`malformed:d:${reason}`]);
    }
  });
});
