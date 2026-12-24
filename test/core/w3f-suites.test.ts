/**
 * W3-F: extended-semis.test.ts's dcOperatingPoint cases for the W3-F kinds, ported case for case onto CoreEngine.
 *
 * The suite file runs through the gate-1 adapter (classification.json), where its step-driven W3-F cases (the scr
 * lifecycle, the triac, the kind swap, the analog switch's snapshot replay) are portable. The adapter offers no
 * `dcOperatingPoint` (W6-A2), so the cases that call it are reproduced here on the same circuits and the same
 * expectations: the core's operating point is its first solve (`advance` past t = 0; every board here is static and
 * the regime devices settle inside that solve). Circuits and tolerances are the classic cases' own.
 *
 * The opto couples its photocurrent in the same solve (Q-W3-F1; classic lags it one accepted step and its DC
 * operating point iterates the lag to its fixed point, the same point).
 */
import { beforeAll, describe, expect, it } from "vitest";
import { initCore } from "../../src/core/wasm.js";
import { CoreEngine } from "../../src/core/engine.js";
import { CoreUnsupportedError } from "../../src/core/errors.js";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";

type Comp = SimCircuit["components"][number];
type Wire = SimCircuit["wires"][number];

const voltageSource = (id: string, voltage: number): Comp => ({ id, kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage } }) as Comp;
const resistor = (id: string, resistance: number): Comp => ({ id, kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance } }) as Comp;
const wire = (a: string, ap: string, b: string, bp: string): Wire => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp }) as Wire;

function solved(circuit: SimCircuit): CoreEngine {
  const engine = new CoreEngine();
  engine.load(circuit);
  engine.advance(1e-5);
  return engine;
}

function nodeVoltage(engine: CoreEngine, componentId: string, pinId: string): number {
  const net = engine.getNetIdForPin(componentId, pinId);
  const v = net === undefined ? undefined : engine.getNetV()[net];
  if (v === undefined || !Number.isFinite(v)) throw new Error(`no finite voltage at ${componentId}.${pinId}`);
  return v;
}

function expectRel(actual: number, expected: number, relTol: number, label: string): void {
  expect(Math.abs(actual - expected), `${label}: got ${String(actual)}, expected ${String(expected)} within ${String(relTol * 100)}%`).toBeLessThanOrEqual(relTol * Math.abs(expected));
}

beforeAll(async () => {
  await initCore();
});

// ── njfet ──
const JFET_VTO = -2;
const JFET_IDSS = 0.01;
const JFET_BETA = JFET_IDSS / (JFET_VTO * JFET_VTO);

function jfetBiasCircuit(vGate: number, lambda: number): SimCircuit {
  return {
    components: [voltageSource("vdd", 10), voltageSource("vg", vGate), { id: "j1", kind: "njfet", pins: [{ id: "d" }, { id: "g" }, { id: "s" }], params: { vto: JFET_VTO, idss: JFET_IDSS, lambda } } as Comp],
    wires: [wire("vdd", "pos", "j1", "d"), wire("j1", "s", "vdd", "neg"), wire("vg", "pos", "j1", "g"), wire("vg", "neg", "vdd", "neg")],
    environment: { temperatureC: 25 },
  } as SimCircuit;
}

describe("W3-F on the core: njfet — Shichman-Hodges channel physics (extended-semis dcOperatingPoint cases)", () => {
  it("conducts idss at vGS = 0 in saturation, within 1%", () => {
    const engine = solved(jfetBiasCircuit(0, 0));
    expectRel(engine.getElementI().j1 ?? Number.NaN, JFET_IDSS, 0.01, "Id at vGS=0");
    engine.dispose();
  });

  it("pinches off below vto: only leakage-scale current remains", () => {
    const engine = solved(jfetBiasCircuit(-3, 0));
    expect(Math.abs(engine.getElementI().j1 ?? Number.NaN)).toBeLessThan(1e-9);
    engine.dispose();
  });

  it("saturation transfer curve matches beta*(vGS-vto)^2*(1+lambda*vDS) within 1%", () => {
    const lambda = 0.05;
    for (const vgs of [-0.5, -1.0, -1.5]) {
      const engine = solved(jfetBiasCircuit(vgs, lambda));
      const vOV = vgs - JFET_VTO;
      expectRel(engine.getElementI().j1 ?? Number.NaN, JFET_BETA * vOV * vOV * (1 + lambda * 10), 0.01, `Id at vGS=${String(vgs)}`);
      engine.dispose();
    }
  });

  it("forward gate drive conducts through the physical gate junctions", () => {
    const engine = solved({
      components: [voltageSource("vg", 5), resistor("rg", 10_000), { id: "j1", kind: "njfet", pins: [{ id: "d" }, { id: "g" }, { id: "s" }], params: { vto: JFET_VTO, idss: JFET_IDSS, lambda: 0 } } as Comp],
      wires: [wire("vg", "pos", "rg", "a"), wire("rg", "b", "j1", "g"), wire("j1", "s", "vg", "neg"), wire("j1", "d", "vg", "neg")],
      environment: { temperatureC: 25 },
    } as SimCircuit);
    const vGate = nodeVoltage(engine, "j1", "g");
    expect(vGate).toBeGreaterThan(0.4);
    expect(vGate).toBeLessThan(0.8);
    expect(engine.getElementI().rg ?? Number.NaN).toBeGreaterThan(3e-4);
    engine.dispose();
  });

  it("pjfet mirrors the n-channel's idss at vGS = 0 (not a classic case: the mirrored law)", () => {
    const circuit = jfetBiasCircuit(0, 0);
    circuit.components = circuit.components.map((c) => (c.id === "j1" ? { ...c, kind: "pjfet" } : c.id === "vdd" ? { ...c, params: { voltage: -10 } } : c)) as Comp[];
    const engine = solved(circuit);
    expectRel(engine.getElementI().j1 ?? Number.NaN, -JFET_IDSS, 0.01, "Id at vGS=0");
    engine.dispose();
  });
});

// ── scr ──
const SCR_ON_CURRENT = (12 - 1.2) / (100 + 0.1);

function scrDcConductingCircuit(): SimCircuit {
  return {
    components: [voltageSource("vsup", 12), resistor("rl", 100), { id: "scr1", kind: "scr", pins: [{ id: "a" }, { id: "k" }, { id: "g" }], params: { vgt: 0.7, igt: 5e-3, ih: 5e-3, vtm: 1.2, ron: 0.1 } } as Comp, voltageSource("vg", 5), resistor("rg", 220)],
    wires: [wire("vsup", "pos", "rl", "a"), wire("rl", "b", "scr1", "a"), wire("scr1", "k", "vsup", "neg"), wire("vg", "pos", "rg", "a"), wire("rg", "b", "scr1", "g"), wire("vg", "neg", "vsup", "neg")],
    environment: { temperatureC: 25 },
  } as SimCircuit;
}

describe("W3-F on the core: scr — dcOperatingPoint (extended-semis case)", () => {
  it("dcOperatingPoint settles the latch into conduction, bit-identically across runs", () => {
    const baseline = solved(scrDcConductingCircuit());
    expectRel(baseline.getElementI().scr1 ?? Number.NaN, SCR_ON_CURRENT, 0.02, "OP on-state current");
    const baselineNetV = baseline.getNetV();
    for (let run = 0; run < 2; run++) {
      const repeat = solved(scrDcConductingCircuit());
      const netV = repeat.getNetV();
      for (const [netId, value] of Object.entries(baselineNetV)) {
        expect(netV[netId], `run ${String(run)}: net ${netId} diverged`).toBe(value);
      }
      repeat.dispose();
    }
    baseline.dispose();
  });
});

// ── opto_npn ──
const OPTO_CTR = 1.0;

function optoCircuit(ledVoltage: number, withShiftProbe: boolean): SimCircuit {
  const components: Comp[] = [
    voltageSource("vin", ledVoltage),
    resistor("rled", 383.6),
    { id: "oc1", kind: "opto_npn", pins: [{ id: "led_a" }, { id: "led_k" }, { id: "c" }, { id: "e" }], params: { ctr: OPTO_CTR, betaF: 100, vf: 1.2, iRated: 0.02 } } as Comp,
    voltageSource("vcc", 5),
    resistor("rc", 200),
  ];
  const wires: Wire[] = [wire("vin", "pos", "rled", "a"), wire("rled", "b", "oc1", "led_a"), wire("oc1", "led_k", "vin", "neg"), wire("vcc", "pos", "rc", "a"), wire("rc", "b", "oc1", "c"), wire("oc1", "e", "vcc", "neg")];
  if (withShiftProbe) {
    components.push(voltageSource("vshift", 100));
    wires.push(wire("vshift", "pos", "oc1", "e"), wire("vshift", "neg", "vin", "neg"));
  }
  return { components, wires, environment: { temperatureC: 25 } } as SimCircuit;
}

describe("W3-F on the core: opto_npn — current-transfer ratio and isolation (extended-semis dcOperatingPoint cases)", () => {
  it("transfers ctr * iLed to the collector within 5% at 10 mA drive", () => {
    const engine = solved(optoCircuit(5, false));
    const iLed = engine.getElementI().oc1 ?? Number.NaN;
    expectRel(iLed, 0.01, 0.02, "LED drive current");
    expectRel(engine.getElementI().rc ?? Number.NaN, OPTO_CTR * iLed, 0.05, "collector current vs ctr*iLed");
    engine.dispose();
  });

  it("is dark with the LED unpowered", () => {
    const engine = solved(optoCircuit(0, false));
    expect(Math.abs(engine.getElementI().oc1 ?? Number.NaN)).toBeLessThan(1e-9);
    expect(Math.abs(engine.getElementI().rc ?? Number.NaN)).toBeLessThan(1e-6);
    expect(nodeVoltage(engine, "oc1", "c") - nodeVoltage(engine, "oc1", "e")).toBeGreaterThan(4.9);
    engine.dispose();
  });

  it("has no DC input-output path: a 100 V common-mode tie carries only shunt leakage", () => {
    const engine = solved(optoCircuit(5, true));
    expect(Math.abs(engine.getElementI().vshift ?? Number.NaN)).toBeLessThan(1e-8);
    const iLed = engine.getElementI().oc1 ?? Number.NaN;
    expectRel(iLed, 0.01, 0.02, "LED current under common-mode shift");
    expectRel(engine.getElementI().rc ?? Number.NaN, OPTO_CTR * iLed, 0.05, "collector current under common-mode shift");
    engine.dispose();
  });
});

// ── analog_switch ──
const SWITCH_RON = 100;
const SWITCH_DIVIDER_V = (5 * 1_000) / (1_000 + SWITCH_RON + 1_000);

function analogSwitchCircuit(ctrlVoltage: number, roff = 1e9): SimCircuit {
  return {
    components: [voltageSource("vsrc", 5), resistor("r1", 1_000), { id: "sw1", kind: "analog_switch", pins: [{ id: "a" }, { id: "b" }, { id: "ctrl" }], params: { ron: SWITCH_RON, roff } } as Comp, resistor("r2", 1_000), voltageSource("vctrl", ctrlVoltage)],
    wires: [wire("vsrc", "pos", "r1", "a"), wire("r1", "b", "sw1", "a"), wire("sw1", "b", "r2", "a"), wire("r2", "b", "vsrc", "neg"), wire("vctrl", "pos", "sw1", "ctrl"), wire("vctrl", "neg", "vsrc", "neg")],
  } as SimCircuit;
}

describe("W3-F on the core: analog_switch — transmission gate (extended-semis dcOperatingPoint cases)", () => {
  it("ctrl high passes the divider through ron within 1%", () => {
    const engine = solved(analogSwitchCircuit(5));
    expectRel(nodeVoltage(engine, "sw1", "b"), SWITCH_DIVIDER_V, 0.01, "on-state divider voltage");
    engine.dispose();
  });

  it("ctrl low isolates the channel", () => {
    const engine = solved(analogSwitchCircuit(0));
    expect(nodeVoltage(engine, "sw1", "b")).toBeLessThan(1e-3);
    expect(Math.abs(engine.getElementI().sw1 ?? Number.NaN)).toBeLessThan(1e-8);
    engine.dispose();
  });

  it("an authored roff of 0 fails toward isolation, not toward a conducting off-state", () => {
    const engine = solved(analogSwitchCircuit(0, 0));
    expect(nodeVoltage(engine, "sw1", "b")).toBeLessThan(1e-3);
    expect(Math.abs(engine.getElementI().sw1 ?? Number.NaN)).toBeLessThan(1e-8);
    engine.dispose();
  });
});

// ── SILENT1: the core's own dcOperatingPoint on the latch kinds ──
// The cases above step (advance(1e-5)): the transient commits the latch at its first accepted step. The core's
// dcOperatingPoint did not: its regime settle commits no kernel's law between solves, so the point kept the regime
// held from the load (an scr or triac gated at 20 mA read its 1 nS leak, 1.2e-8 A; a switch driven at 5 V its roff,
// 5e-6 V). Until classic's commitState is ported there, the core declines the call with a named reason, so auto
// answers it on classic; the transient stays on the core.
function triacDcConductingCircuit(): SimCircuit {
  const circuit = scrDcConductingCircuit();
  return {
    ...circuit,
    components: circuit.components.map((c) => (c.id === "scr1" ? ({ ...c, kind: "triac", pins: [{ id: "mt1" }, { id: "mt2" }, { id: "g" }] } as Comp) : c)),
    wires: [wire("vsup", "pos", "rl", "a"), wire("rl", "b", "scr1", "mt2"), wire("scr1", "mt1", "vsup", "neg"), wire("vg", "pos", "rg", "a"), wire("rg", "b", "scr1", "g"), wire("vg", "neg", "vsup", "neg")],
  } as SimCircuit;
}

describe("SILENT1: dcOperatingPoint declines the latch kinds whose regime it cannot settle", () => {
  const cases: [string, () => SimCircuit, (engine: CoreEngine) => number, number][] = [
    ["scr", scrDcConductingCircuit, (e) => e.getElementI().scr1 ?? Number.NaN, SCR_ON_CURRENT],
    ["triac", triacDcConductingCircuit, (e) => -(e.getElementI().scr1 ?? Number.NaN), SCR_ON_CURRENT],
    ["analog_switch", () => analogSwitchCircuit(5), (e) => nodeVoltage(e, "sw1", "b"), SWITCH_DIVIDER_V],
  ];
  for (const [kind, circuit, reading, on] of cases) {
    it(`${kind}: declined with dc-op-unsettled-regime:${kind}, and the transient still latches on the core`, () => {
      const engine = new CoreEngine();
      engine.load(circuit());
      let thrown: unknown;
      try {
        engine.dcOperatingPoint();
      } catch (error) {
        thrown = error;
      }
      expect(thrown, "the operating point declines").toBeInstanceOf(CoreUnsupportedError);
      expect((thrown as CoreUnsupportedError).reasons).toEqual([`dc-op-unsettled-regime:${kind}`]);
      engine.advance(1e-5);
      expectRel(reading(engine), on, 0.02, `${kind} conducting after a step`);
      engine.dispose();
    });
  }

  it("a circuit without them keeps the core's operating point (njfet bias)", () => {
    const engine = new CoreEngine();
    engine.load(jfetBiasCircuit(0, 0));
    expect(engine.dcOperatingPoint().converged).toBe(true);
    expectRel(engine.getElementI().j1 ?? Number.NaN, JFET_IDSS, 0.01, "Id at vGS=0");
    engine.dispose();
  });
});

// ── SILENT2: the same unsettled regime on the LM393 after an edit ──
// Every production regime kind was probed (dcOperatingPoint after load, and after an edit that moves the point into
// another regime). The lm393 read the regime it held: a unit sinking at in+ 2 V < in- 2.5 V, edited to in+ 3 V, read
// 0.0388 V (its sink through the 10 k pull-up) where classic's carried and fresh operating points and the open
// collector's closed form give 5 V. The transient re-latches it. So the lm393 joins the decline set.
function lm393PullUpCircuit(vin: number): SimCircuit {
  return {
    components: [
      voltageSource("v1", 5),
      voltageSource("vin", vin),
      voltageSource("vref", 2.5),
      resistor("rp", 10_000),
      { id: "u1", kind: "lm393", pins: ["1", "2", "3", "4", "5", "6", "7", "8"].map((id) => ({ id })), params: {} } as Comp,
      { id: "gnd", kind: "ground", pins: [{ id: "gnd" }], params: {} } as Comp,
    ],
    wires: [
      wire("v1", "pos", "u1", "8"), wire("v1", "pos", "rp", "a"), wire("rp", "b", "u1", "1"),
      wire("v1", "neg", "u1", "4"), wire("v1", "neg", "vin", "neg"), wire("v1", "neg", "vref", "neg"), wire("v1", "neg", "gnd", "gnd"),
      wire("vin", "pos", "u1", "3"), wire("vref", "pos", "u1", "2"),
    ],
  } as SimCircuit;
}

describe("SILENT2: dcOperatingPoint declines the lm393, whose regime it does not settle after an edit", () => {
  it("lm393 sinking, edited released: declined with dc-op-unsettled-regime:lm393, and the transient releases it", () => {
    const engine = new CoreEngine();
    engine.load(lm393PullUpCircuit(2));
    engine.advance(0.01);
    expect(nodeVoltage(engine, "u1", "1"), "sinking before the edit").toBeLessThan(0.1);
    engine.setParams([{ componentId: "vin", params: { voltage: 3 } }]);
    let thrown: unknown;
    try {
      engine.dcOperatingPoint();
    } catch (error) {
      thrown = error;
    }
    expect(thrown, "the operating point declines").toBeInstanceOf(CoreUnsupportedError);
    expect((thrown as CoreUnsupportedError).reasons).toEqual(["dc-op-unsettled-regime:lm393"]);
    engine.advance(0.02);
    expectRel(nodeVoltage(engine, "u1", "1"), 5, 1e-3, "released after a step: the pull-up's 5 V");
    engine.dispose();
  });
});
