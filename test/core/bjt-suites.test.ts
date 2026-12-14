/**
 * W3-T1: the BJT cases of the classic suites, ported to the core.
 *
 * semiconductor-parasitics.test.ts is not wired into the core-suites run (its
 * MOSFET cases are W3-T2's and its stamp cases reach classic's MNA), so its two
 * engine cases are reproduced here, case for case, on CoreEngine: the Early
 * voltage through the stamp and the readout, and the exact-uid catalog default
 * (`modelParam`, rule 3) for an older save that lacks the param. Each expects
 * classic's own `bjtCurrents` at the forced bias to 12 digits, as the classic
 * case does. extended-semis.test.ts holds no BJT case (its transistors are the
 * JFETs, the opto and the thyristors, W3-F).
 *
 * The physics-reference "NPN DC point" runs through the core-suites adapter
 * (classification.json, portable since W3-T1); the open base (Q-W3-14) and the
 * PNP mirror of the Early case are added here.
 */
import { beforeAll, describe, expect, it } from "vitest";
import { initCore } from "../../src/core/wasm.js";
import { CoreEngine } from "../../src/core/engine.js";
import { bjtCurrents } from "../../src/sim/engine/elements.js";
import { thermalVoltage, type SimCircuit } from "../../src/sim/engine/sim-engine.js";

type Comp = SimCircuit["components"][number];

const voltageSource = (id: string, voltage: number): Comp => ({ id, kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage } }) as Comp;
const wire = (a: string, ap: string, b: string, bp: string) => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });

/** semiconductor-parasitics.test.ts's `bjtBiasCircuit`, with the kind and the two forced voltages as arguments. */
function bjtBiasCircuit(earlyVoltage: number, kind: "bjt_npn" | "bjt_pnp" = "bjt_npn", vc = 5, vb = 0.65): SimCircuit {
  return {
    components: [
      voltageSource("collector", vc),
      voltageSource("base", vb),
      { id: "q", kind, pins: [{ id: "c" }, { id: "b" }, { id: "e" }], params: { Is: 1e-15, betaF: 100, betaR: 2, nF: 1, nR: 1, earlyVoltage } } as Comp,
    ],
    wires: [wire("collector", "pos", "q", "c"), wire("base", "pos", "q", "b"), wire("collector", "neg", "q", "e"), wire("base", "neg", "collector", "neg")],
    environment: { temperatureC: 25 },
  } as SimCircuit;
}

beforeAll(async () => {
  await initCore();
});

describe("W3-T1: semiconductor-parasitics.test.ts's BJT engine cases on the core", () => {
  it("passes Early voltage through both the nonlinear stamp and engine current readout", () => {
    const va = 80;
    const engine = new CoreEngine();
    engine.load(bjtBiasCircuit(va));
    engine.advance(1e-5);
    const expected = bjtCurrents(0.65, 5, 0, 1, 1e-15, 100, 2, 1, 1, thermalVoltage(25), va).ic;
    expect(engine.getElementI().q).toBeCloseTo(expected, 12);
    engine.dispose();
  });

  it("applies an exact catalog Early-voltage default to an older identified save", () => {
    const circuit = bjtBiasCircuit(0);
    const transistor = circuit.components.find((component) => component.id === "q")!;
    transistor.catalogUid = "bjt-npn";
    delete transistor.params.earlyVoltage;
    const engine = new CoreEngine();
    engine.coldLoad(circuit);
    engine.advance(1e-5);
    const expected = bjtCurrents(0.65, 5, 0, 1, 1e-15, 100, 2, 1, 1, thermalVoltage(25), 75).ic;
    expect(engine.getElementI().q).toBeCloseTo(expected, 12);
    engine.dispose();
  });

  it("mirrors the Early case for a PNP (the collector current leaves the collector)", () => {
    const engine = new CoreEngine();
    engine.load(bjtBiasCircuit(80, "bjt_pnp", -5, -0.65));
    engine.advance(1e-5);
    const expected = bjtCurrents(-0.65, -5, 0, -1, 1e-15, 100, 2, 1, 1, thermalVoltage(25), 80).ic;
    expect(expected).toBeLessThan(0);
    expect(engine.getElementI().q).toBeCloseTo(expected, 12);
    engine.dispose();
  });

  it("reads an open-base transistor as absent (Q-W3-14): no collector current", () => {
    const circuit = bjtBiasCircuit(80);
    circuit.wires = circuit.wires.filter((w) => !(w.to_component === "q" && w.to_pin === "b"));
    const engine = new CoreEngine();
    engine.load(circuit);
    engine.advance(1e-5);
    expect(engine.getElementI().q).toBe(0);
    engine.dispose();
  });
});
