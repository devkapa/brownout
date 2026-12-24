/**
 * Fixed-step hosts (HeadlessRunner with adaptive: false, the analysis runners,
 * SPICE .tran) on a step the engine cannot solve whole: advanceFixedStep()
 * divides it and still lands on the grid. The case that needs it is a
 * two-transistor blinker, whose flips are only solved in a step of 10 ns
 * (test/sim/engine/transistor-blinker.test.ts). Before, the runner retried the
 * same failing step until maxSteps and the others gave up at the first flip.
 */
import { passAvrStartUp } from "../helpers/avr-running-engine.js";
import { describe, expect, it } from "vitest";
import { AnalysisConvergenceError, stepAnalysisEngine } from "../../src/analysis/index.js";
import { HeadlessRunner, type HeadlessSample } from "../../src/host/headless.js";
import { SimEngine, type SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { runSpice } from "../../src/sim/engine/spice/run.js";

const part = (id: string, kind: string, pins: string[], params: Record<string, number | string> = {}) => ({
  id,
  kind,
  pins: pins.map((pin) => ({ id: pin })),
  params,
});
const wire = (from: string, to: string) => {
  const [a, ap] = from.split(".") as [string, string];
  const [b, bp] = to.split(".") as [string, string];
  return { from_component: a, from_pin: ap, to_component: b, to_pin: bp };
};
const NPN = { Is: 1e-14, betaF: 100, betaR: 1, nF: 1, nR: 1, earlyVoltage: 75 };

// ngspice 42's period for this blinker (transistor-blinker.test.ts has the set-up).
const PERIOD_S = 6.77252e-2;

function blinker(extra: SimCircuit["components"] = []): SimCircuit {
  return {
    components: [
      part("v", "voltage_source", ["pos", "neg"], { voltage: 5 }),
      ...["rc1", "rc2"].map((id) => part(id, "resistor", ["a", "b"], { resistance: 1e3 })),
      ...["rb1", "rb2"].map((id) => part(id, "resistor", ["a", "b"], { resistance: 47e3 })),
      ...["c1", "c2"].map((id) => part(id, "capacitor", ["a", "b"], { capacitance: 1e-6 })),
      part("q1", "bjt_npn", ["c", "b", "e"], NPN),
      part("q2", "bjt_npn", ["c", "b", "e"], NPN),
      ...extra,
    ],
    wires: [
      ...["rc1.a", "rc2.a", "rb1.a", "rb2.a"].map((pin) => wire("v.pos", pin)),
      wire("rc1.b", "q1.c"),
      wire("rc2.b", "q2.c"),
      wire("rb1.b", "q1.b"),
      wire("rb2.b", "q2.b"),
      wire("c1.a", "q1.c"),
      wire("c1.b", "q2.b"),
      wire("c2.a", "q2.c"),
      wire("c2.b", "q1.b"),
      wire("q1.e", "v.neg"),
      wire("q2.e", "v.neg"),
    ],
  };
}

/** Two ideal sources in parallel that disagree: no step of any size solves it. */
const CONTRADICTION: SimCircuit = {
  components: [
    part("v5", "voltage_source", ["pos", "neg"], { voltage: 5 }),
    part("v3", "voltage_source", ["pos", "neg"], { voltage: 3 }),
    part("r", "resistor", ["a", "b"], { resistance: 1e3 }),
  ],
  wires: [wire("v5.pos", "v3.pos"), wire("v5.neg", "v3.neg"), wire("v5.pos", "r.a"), wire("r.b", "v5.neg")],
};

function processorClock(engine: SimEngine): { cycles: number; hz: number } {
  return (engine as unknown as {
    state: { arduinos: Map<string, { clock(): { cycles: number; hz: number } }> };
  }).state.arduinos.get("uno")!.clock();
}

function meanPeriod(samples: readonly { t: number; v: number }[]): number {
  const falls: number[] = [];
  samples.forEach(({ t, v }, i) => {
    const last = samples[i - 1];
    if (last && last.v > 1.75 && v <= 1.75) falls.push(t);
  });
  const settled = falls.slice(3);
  return (settled[settled.length - 1]! - settled[0]!) / (settled.length - 1);
}

describe("HeadlessRunner, adaptive: false", () => {
  it("carries a blinker through its flips with every sample on the caller's grid", () => {
    const runner = new HeadlessRunner();
    runner.load(blinker());
    const net = runner.engine.getNetIdForPin("q1", "c")!;
    const samples: HeadlessSample[] = [];
    const result = runner.run({ durationS: 0.8, adaptive: false, fixedStepS: 1e-4, onSample: (s) => samples.push(s) });

    expect(result.hitMinStep).toBe(false);
    expect(result.hitStepCap).toBe(false);
    expect(result.failedSteps).toBeGreaterThan(0);
    expect(samples).toHaveLength(8_000);
    let grid = 0;
    for (const sample of samples) {
      grid += 1e-4;
      expect(sample.h).toBe(1e-4);
      expect(sample.simTime).toBe(grid);
    }
    expect(Math.abs(meanPeriod(samples.map((s) => ({ t: s.simTime, v: s.netV[net]! }))) / PERIOD_S - 1)).toBeLessThan(0.01);
  });

  it("counts grid steps, not their parts, against maxSteps", () => {
    const runner = new HeadlessRunner();
    runner.load(blinker());
    const result = runner.run({ durationS: 1, adaptive: false, fixedStepS: 1e-3, maxSteps: 100 });
    expect(result.failedSteps).toBeGreaterThan(0);
    expect(result.acceptedSteps).toBe(100);
    expect(result.hitStepCap).toBe(true);
  });

  it("stops and says so when no step size solves the circuit", () => {
    const runner = new HeadlessRunner();
    runner.load(CONTRADICTION);
    const samples: HeadlessSample[] = [];
    const result = runner.run({ durationS: 1, adaptive: false, fixedStepS: 1e-3, onSample: (s) => samples.push(s) });
    expect(result.hitMinStep).toBe(true);
    expect(result.simulatedS).toBe(0);
    expect(result.acceptedSteps).toBe(0);
    expect(result.failedSteps).toBeLessThan(30);
    expect(samples).toHaveLength(0);
  });

  it("runs a board's processor for exactly the circuit's time, divided steps included", () => {
    const runner = new HeadlessRunner();
    // `rjmp .-2`: the processor loops for ever.
    runner.load(blinker([part("uno", "arduino_uno", ["5v", "gnd", "d13"], { hex: ":02000000FFCF30\n:00000001FF\n", usb_power: 1 })]));
    passAvrStartUp(runner.engine);
    const result = runner.run({ durationS: 0.2, adaptive: false, fixedStepS: 1e-4 });
    expect(result.failedSteps).toBeGreaterThan(0);
    const { cycles, hz } = processorClock(runner.engine);
    expect(Math.abs(cycles - 0.2 * hz)).toBeLessThan(10);
  });
});

describe("the analysis step", () => {
  it("carries a blinker through its flips, on the grid", () => {
    const engine = new SimEngine();
    engine.coldLoad(blinker());
    const net = engine.getNetIdForPin("q1", "c")!;
    const samples: { t: number; v: number }[] = [];
    let grid = 0;
    for (let i = 0; i < 8_000; i++) {
      stepAnalysisEngine(engine, 1e-4, "test point");
      grid += 1e-4;
      expect(engine.simTime).toBe(grid);
      samples.push({ t: engine.simTime, v: engine.getNetV()[net]! });
    }
    expect(Math.abs(meanPeriod(samples) / PERIOD_S - 1)).toBeLessThan(0.01);
  });

  it("still rejects a point no step size solves, with the state from before it", () => {
    const engine = new SimEngine();
    engine.coldLoad(CONTRADICTION);
    const before = { ...engine.getNetV() };
    expect(() => stepAnalysisEngine(engine, 1e-3, "test point")).toThrowError(AnalysisConvergenceError);
    expect(engine.simTime).toBe(0);
    expect(engine.getNetV()).toEqual(before);
  });

  it("does not leave a board's processor ahead of the circuit when it rejects a point", () => {
    const engine = new SimEngine();
    const uno = part("uno", "arduino_uno", ["5v", "gnd", "d13"], { hex: ":02000000FFCF30\n:00000001FF\n", usb_power: 1 });
    engine.coldLoad(blinker([uno]));
    passAvrStartUp(engine);
    // Every part of the third point after its first 300 us fails.
    const step = engine.step.bind(engine);
    engine.step = (h) => {
      if (engine.simTime + h > 2.3e-3) engine.lastConverged = false;
      else step(h);
    };
    stepAnalysisEngine(engine, 1e-3, "test point");
    stepAnalysisEngine(engine, 1e-3, "test point");
    expect(() => stepAnalysisEngine(engine, 1e-3, "test point")).toThrowError(/kept up to 0\.002\d+ s/);
    expect(engine.simTime).toBeGreaterThan(2.2e-3);
    // One instruction is 62.5 ns or a few of them.
    const { cycles, hz } = processorClock(engine);
    expect(Math.abs(cycles / hz - engine.simTime)).toBeLessThan(1e-6);
  });

  it.each(["be", "trap"] as const)("runs the blinker as a SPICE .tran: %s", (integrationMethod) => {
    // The supply switches on at 1 ms: from its DC point, both transistors on, a
    // blinker never starts, in ngspice either.
    const { tran } = runSpice(
      `* blinker
V1 vcc 0 PULSE(0 5 1m 1u 1u 10 20)
RC1 vcc c1 1k
RC2 vcc c2 1k
RB1 vcc b1 47k
RB2 vcc b2 47k
C1 c1 b2 1u
C2 c2 b1 1u
Q1 c1 b1 0 qq
Q2 c2 b2 0 qq
.model qq npn(is=1e-14 bf=100 br=1 vaf=75)
.tran 100u 0.8
.end
`,
      { integrationMethod, engine: "classic" },
    );
    const samples = tran!.timeS.map((t, i) => ({ t, v: tran!.nodeVoltages["c1"]![i]! }));
    expect(samples).toHaveLength(8_001);
    expect(Math.abs(meanPeriod(samples) / PERIOD_S - 1)).toBeLessThan(0.01);
  });
});
