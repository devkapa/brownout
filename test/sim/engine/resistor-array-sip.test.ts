/**
 * resistor_array_sip: the Bourns 4608X-102 isolated network, an 8-pin SIP
 * (bourns.com/data/global/pdfs/4600X.pdf: "102 = Isolated", four resistors,
 * each between two adjacent pins, 0.30 W per resistor and 1.00 W per 8-pin
 * package at 70 C, +/-2 %).
 *
 * Electrically it is the DIP resistor_array: four isolated a_i <-> b_i
 * channels with one shared resistance. It is a kind of its own only because
 * the de:volt editor lays it out in one row, so these tests hold the two
 * kinds to the same engine behaviour on both engines, and the SIP to its own
 * datasheet rating.
 */

import { describe, expect, it } from "vitest";
import { SimEngine, specsForComponent, type SimCircuit } from "../../../src/sim/engine/sim-engine.js";
import defaultParts from "../../../src/parts/default-parts.json" with { type: "json" };
import { compileCircuit } from "../../../src/core/compile/index.js";
import { decodeProgram } from "../../../src/core/format.js";
import { CORE_IMPLEMENTED_KINDS, CORE_KIND_CODES, CORE_SUPPORTED_KINDS } from "../../../src/core/kinds.js";
import { failureKey, failuresFromRecords, type RecordNames } from "../../../src/core/failures.js";

type SimComponent = SimCircuit["components"][number];

const ARRAY_PINS = ["a1", "b1", "a2", "b2", "a3", "b3", "a4", "b4"];

function arrayPart(kind: string, params: Record<string, number> = {}, catalogUid?: string): SimComponent {
  return { id: "rn1", kind, pins: ARRAY_PINS.map((id) => ({ id })), params, ...(catalogUid ? { catalogUid } : {}) };
}

/**
 * Channel i across its own source of 1 + i volts, so every channel carries a
 * different current. The sources share their negative terminal (the datum),
 * which leaves the four a-pins at four different potentials: any leak between
 * channels would show in the currents.
 */
function fourChannels(kind: string, resistance: number): SimCircuit {
  const components: SimComponent[] = [arrayPart(kind, { resistance })];
  const wires: SimCircuit["wires"] = [];
  for (let i = 1; i <= 4; i++) {
    components.push({ id: `v${i}`, kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 1 + i } });
    wires.push({ from_component: `v${i}`, from_pin: "pos", to_component: "rn1", to_pin: `a${i}` });
    wires.push({ from_component: "rn1", from_pin: `b${i}`, to_component: `v${i}`, to_pin: "neg" });
    if (i > 1) wires.push({ from_component: "v1", from_pin: "neg", to_component: `v${i}`, to_pin: "neg" });
  }
  return { components, wires };
}

function run(circuit: SimCircuit, seconds: number, dt = 1e-3): SimEngine {
  const engine = new SimEngine();
  engine.load(circuit);
  for (let i = 0; i < Math.ceil(seconds / dt); i++) engine.step(dt);
  return engine;
}

describe("resistor_array_sip runs as the DIP array does", () => {
  it("carries exactly the DIP array's four channel currents", () => {
    const dip = run(fourChannels("resistor_array", 10_000), 0.01).getElementChannelI()["rn1"];
    const sip = run(fourChannels("resistor_array_sip", 10_000), 0.01).getElementChannelI()["rn1"];
    expect(dip).toHaveLength(4);
    expect(sip).toEqual(dip);
    // Channel 1: 2 V / 10 kohm.
    expect(Math.abs(sip![0]!)).toBeCloseTo(2e-4, 9);
  });

  it("fails an overloaded channel on its own against the datasheet's 0.30 W", () => {
    // 3 V across 10 ohm is 0.9 W on channel 2, three times the 0.30 W rating;
    // the other channels are idle.
    const circuit: SimCircuit = {
      components: [
        { id: "vs", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 3 } },
        arrayPart("resistor_array_sip", { resistance: 10 }, "resistor-array-sip"),
      ],
      wires: [
        { from_component: "vs", from_pin: "pos", to_component: "rn1", to_pin: "a2" },
        { from_component: "rn1", from_pin: "b2", to_component: "vs", to_pin: "neg" },
      ],
    };
    const engine = run(circuit, 1.2);
    const failures = Object.values(engine.getFailures());
    expect(failures).toHaveLength(1);
    expect(failures[0]).toMatchObject({ componentId: "rn1", pinId: "ch2", kind: "resistor_overload", limit: 0.3 });
    expect(engine.getElementChannelI()["rn1"]?.[1]).toBe(0);
  });

  it("does not fail a channel at 0.25 W, which fails the DIP's 0.125 W", () => {
    const quarterWatt = (kind: string): SimCircuit => ({
      components: [
        { id: "vs", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 5 } },
        arrayPart(kind, { resistance: 100 }),
      ],
      wires: [
        { from_component: "vs", from_pin: "pos", to_component: "rn1", to_pin: "a1" },
        { from_component: "rn1", from_pin: "b1", to_component: "vs", to_pin: "neg" },
      ],
    });
    expect(Object.values(run(quarterWatt("resistor_array_sip"), 1.2).getFailures())).toEqual([]);
    expect(Object.values(run(quarterWatt("resistor_array"), 1.2).getFailures())).toHaveLength(1);
  });
});

describe("resistor-array-sip in the package catalog", () => {
  const part = defaultParts.parts.find((p) => p.uid === "resistor-array-sip");

  it("is the 4608X-102: kind resistor_array_sip, 10 kohm, 0.30 W per channel, +/-2 %", () => {
    expect(part?.kind).toBe("resistor_array_sip");
    expect(part?.default_params).toEqual({ resistance: 10000 });
    expect(part?.electrical_specs?.p_max).toBe(0.3);
    expect(part?.electrical_specs?.value_tol).toBe(0.02);
  });

  it("puts pins 1-8 in one row as a1 b1 a2 b2 a3 b3 a4 b4 (each resistor across two adjacent pins)", () => {
    expect(part?.pin_layout.map((p) => p.id)).toEqual(ARRAY_PINS);
    const ys = new Set(part?.pin_layout.map((p) => p.offset.y));
    expect(ys.size).toBe(1);
  });

  it("resolves a SIP with no catalogUid to its own rating, and leaves the DIP's alone", () => {
    expect(specsForComponent(arrayPart("resistor_array_sip"))?.p_max).toBe(0.3);
    expect(specsForComponent(arrayPart("resistor_array"))?.p_max).toBe(0.125);
  });
});

describe("resistor_array_sip on the core", () => {
  it("is admitted wherever the DIP array is", () => {
    expect(CORE_IMPLEMENTED_KINDS.has("resistor_array_sip")).toBe(CORE_IMPLEMENTED_KINDS.has("resistor_array"));
    expect(CORE_SUPPORTED_KINDS.has("resistor_array_sip")).toBe(CORE_SUPPORTED_KINDS.has("resistor_array"));
  });

  it("compiles to the DIP array's record, carrying the SIP's own 0.30 W", () => {
    const result = compileCircuit({ components: [arrayPart("resistor_array_sip", { resistance: 4700 }, "resistor-array-sip")], wires: [] }, CORE_IMPLEMENTED_KINDS);
    if (!result.ok) throw new Error(result.reasons.join(", "));
    const devices = decodeProgram(result.compiled.program).devices.filter((d) => d.kindCode !== CORE_KIND_CODES.section_anchor);
    expect(devices[0]!.kindCode).toBe(CORE_KIND_CODES.resistor_array);
    expect(devices[0]!.pins).toHaveLength(8);
    expect(devices[0]!.params).toEqual([4700, 0.3]);
    expect(result.compiled.channelSlots).toEqual([["rn1", 0], ["rn1", 1], ["rn1", 2], ["rn1", 3]]);
  });

  it("names a SIP channel's overload ch<n>, as the DIP's", () => {
    const names: RecordNames = { devices: [{ componentId: "rn1", kind: "resistor_array_sip", pinIds: ARRAY_PINS }] };
    const ours = failuresFromRecords([{ device: 0, code: 1, pin: 2, since: 0.5, value: 0.4, limit: 0.3, aux: 0 }], names);
    expect(Object.keys(ours)).toEqual([failureKey("resistor_overload", "rn1", "ch3")]);
  });
});
