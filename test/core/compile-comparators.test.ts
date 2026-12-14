/**
 * W3-C2: compile/comparators.ts. `lm393` compiles to the comparator kernel
 * record (code 44, in the 40-89 IC block: it has a VCC pin) and `tl431` to the
 * shunt-reference record (code 114, outside that block: it has no supply
 * range, so compile/thermal.ts would decline it there). Shapes mirror
 * core/src/kinds.rs (comparator.rs, shunt_ref.rs).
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
const res = (id: string, resistance: number): SimComponent => ({ id, kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance } });

/** wave4's first LM393 case: 5 V supply, IN+ 3 V, IN- 2.5 V, a 10 k pull-up on OUT1. */
function lm393Circuit(opts: { openVcc?: boolean; params?: Record<string, number> } = {}): SimCircuit {
  const components: SimComponent[] = [
    src("v1", 5),
    src("vin", 3),
    src("vref", 2.5),
    res("rp", 10_000),
    { id: "u1", kind: "lm393", pins: ["1", "2", "3", "4", "5", "6", "7", "8"].map((id) => ({ id })), params: opts.params ?? {} },
  ];
  const wires: Wire[] = [
    w("v1", "pos", "rp", "a"),
    w("v1", "neg", "u1", "4"),
    w("vin", "pos", "u1", "3"),
    w("vin", "neg", "v1", "neg"),
    w("vref", "pos", "u1", "2"),
    w("vref", "neg", "v1", "neg"),
    w("u1", "1", "rp", "b"),
  ];
  if (!opts.openVcc) wires.push(w("v1", "pos", "u1", "8"));
  return { components, wires };
}

/** wave4's TL431 regulator: 5 V through 1 k into the cathode, REF tied to the cathode. */
function tl431Circuit(cathodeOnGround = false, temperatureC?: number): SimCircuit {
  const components: SimComponent[] = [
    src("vcc", 5),
    res("r1", 1000),
    { id: "u1", kind: "tl431", pins: [{ id: "ref" }, { id: "anode" }, { id: "cathode" }], params: {} },
  ];
  const wires: Wire[] = cathodeOnGround
    ? [w("vcc", "pos", "r1", "a"), w("r1", "b", "u1", "ref"), w("u1", "anode", "vcc", "neg"), w("u1", "cathode", "vcc", "neg")]
    : [w("vcc", "pos", "r1", "a"), w("r1", "b", "u1", "cathode"), w("r1", "b", "u1", "ref"), w("u1", "anode", "vcc", "neg")];
  return { components, wires, ...(temperatureC === undefined ? {} : { environment: { temperatureC } }) };
}

function record(circuit: SimCircuit, id: string) {
  const result = compileCircuit(circuit);
  if (!result.ok) throw new Error(`declined: ${result.reasons.join(", ")}`);
  const decoded = decodeProgram(result.compiled.program);
  const index = circuit.components.findIndex((c) => c.id === id);
  const device = decoded.devices.find((d) => d.componentIndex === index)!;
  return { kindCode: device.kindCode, params: [...device.params], pins: device.pins.map((p) => p.node), blob: [...device.blob] };
}

function reasons(circuit: SimCircuit): string[] {
  const result = compileCircuit(circuit);
  return result.ok ? [] : [...result.reasons];
}

describe("W3-C2 kind codes", () => {
  it("lm393 is 44 (IC block), tl431 is 114 (outside it); both implemented", () => {
    expect((CORE_KIND_CODES as Record<string, number>).lm393).toBe(44);
    expect((CORE_KIND_CODES as Record<string, number>).tl431).toBe(114);
    expect(CORE_IMPLEMENTED_KINDS.has("lm393")).toBe(true);
    expect(CORE_IMPLEMENTED_KINDS.has("tl431")).toBe(true);
  });
});

describe("compileLm393", () => {
  it("emits eight pins in catalog order and [vcc_min, vcc_max, io_max] from the catalog", () => {
    const r = record(lm393Circuit(), "u1");
    expect(r.kindCode).toBe(44);
    expect(r.pins).toHaveLength(8);
    expect(r.blob).toEqual([]);
    expect(r.params).toEqual([2, 36, 0.016]);
    // OUT1 = rp.b, GND (pin 4) = the datum, VCC (pin 8) = v1.pos.
    expect(r.pins[3]).toBe(0);
    expect(r.pins[7]).not.toBe(0);
    expect(r.pins[0]).not.toBe(r.pins[7]);
  });

  it("compiles an open supply pin with its open flag (W3-C3: the kernel reads it as classic's unpowered chip)", () => {
    expect(reasons(lm393Circuit({ openVcc: true }))).toEqual([]);
    const result = compileCircuit(lm393Circuit({ openVcc: true }));
    if (!result.ok) throw new Error("declined");
    const index = lm393Circuit({ openVcc: true }).components.findIndex((c) => c.id === "u1");
    const device = decodeProgram(result.compiled.program).devices.find((d) => d.componentIndex === index)!;
    expect(device.pins[7]!.open).toBe(true);
    expect(device.pins[3]!.open).toBe(false);
  });
});

describe("compileTl431", () => {
  it("emits [ref, anode, cathode] and the load-time ambient", () => {
    const r = record(tl431Circuit(), "u1");
    expect(r.kindCode).toBe(114);
    expect(r.blob).toEqual([]);
    expect(r.params).toEqual([25]);
    expect(r.pins[1]).toBe(0);
    expect(r.pins[0]).toBe(r.pins[2]);
    expect(record(tl431Circuit(false, 40), "u1").params).toEqual([40]);
  });

  it("is not declined by compile/thermal.ts's IC scan (no vcc_range)", () => {
    expect(reasons(tl431Circuit()).filter((x) => x.includes("no-vcc-range"))).toEqual([]);
  });

  it("declines the cathode on ground (classic stamps nothing yet publishes I_ka, Q-W3-62)", () => {
    expect(reasons(tl431Circuit(true))).toContain("unsupported-feature:tl431-cathode-on-ground:u1");
  });
});
