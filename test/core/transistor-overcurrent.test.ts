/**
 * W3-T2c: `transistor_overcurrent` on the core, record for record against classic.
 *
 * Classic's producer (src/sim/engine/devices/semiconductors.ts, `commitTransistorOvercurrentWarning`, SC:690-731)
 * integrates `max(0, S + (|I| > i_c_max ? 1 : -0.25) h)` per committed step on the readout's collector or drain
 * current and latches the advisory at 1e-4 s of dwell, with `since = simTime + h`, `value = |I|`, `limit = i_c_max`
 * (the catalog's `electrical_specs.i_c_max`; no rating, no warning). The core's (settle.rs `drives()`) is the same
 * integrator on the stress machinery, latched through `latch_warning`, so its stamp never changes.
 *
 * engine-warnings.test.ts's eight cases run on the core through the core-suites adapter (classification.json, portable
 * since W3-T2c). Here each latching circuit runs on both engines and the records are compared: the same key, code,
 * component, limit and message; the value within W0 (1 nA + 1e-3 |I|); `since` within one host step (the core latches
 * where the integral crosses, classic at the end of the step that crosses it). The PNP and PMOS mirrors, which the
 * classic file does not hold, are added; and the trajectory is checked bit-identical with and without a rating where
 * the transistor sits in a dynamic (stepped) partition, as the classic file checks it for a static one.
 */
import { beforeAll, describe, expect, it } from "vitest";
import { initCore } from "../../src/core/wasm.js";
import { CoreEngine } from "../../src/core/engine.js";
import { SimEngine, type SimCircuit, type SimWarning } from "../../src/sim/engine/sim-engine.js";
import { BUNDLED_DEFAULT_PARTS, setPartLibrary } from "../../src/parts/part-library.js";

type Comp = SimCircuit["components"][number];
type Wire = SimCircuit["wires"][number];

const wire = (a: string, ap: string, b: string, bp: string): Wire => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
const supply = (id: string, voltage: number): Comp => ({ id, kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage } }) as Comp;
const resistor = (id: string, resistance: number): Comp => ({ id, kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance } }) as Comp;
const capacitor = (id: string, capacitance: number): Comp => ({ id, kind: "capacitor", pins: [{ id: "a" }, { id: "b" }], params: { capacitance } }) as Comp;
const bjt = (kind: "bjt_npn" | "bjt_pnp"): Comp =>
  ({
    id: "q1",
    kind,
    catalogUid: kind === "bjt_npn" ? "bjt-npn" : "bjt-pnp",
    pins: [{ id: "c" }, { id: "b" }, { id: "e" }],
    params: { Is: 1e-14, betaF: 100, betaR: 1, nF: 1, nR: 1, earlyVoltage: 75 },
  }) as Comp;
const mos = (kind: "nmos" | "pmos", extra: Record<string, number> = {}): Comp =>
  ({ id: "m1", kind, catalogUid: kind, pins: [{ id: "d" }, { id: "g" }, { id: "s" }], params: { vto: 0.7, k: 0.02, lambda: 0.02, ...extra } }) as Comp;

const w0i = (x: number): number => 1e-9 + 1e-3 * Math.abs(x);
const DT = 1e-5;

/** engine-warnings.test.ts's `npnLowSide`, and its mirror: a PNP high-side switch (emitter on the rail, base pulled to ground). */
function bjtSwitch(kind: "bjt_npn" | "bjt_pnp", rc: number, rb = 100, baseCap = 0): SimCircuit {
  const extra: Comp[] = baseCap > 0 ? [capacitor("cb", baseCap)] : [];
  const capWires: Wire[] = baseCap > 0 ? [wire("cb", "a", "q1", "b"), wire("cb", "b", "vcc", "neg")] : [];
  if (kind === "bjt_npn") {
    return {
      components: [supply("vcc", 5), resistor("rc", rc), resistor("rb", rb), bjt(kind), ...extra],
      wires: [
        wire("vcc", "pos", "rc", "a"),
        wire("rc", "b", "q1", "c"),
        wire("vcc", "pos", "rb", "a"),
        wire("rb", "b", "q1", "b"),
        wire("q1", "e", "vcc", "neg"),
        ...capWires,
      ],
    };
  }
  return {
    components: [supply("vcc", 5), resistor("rc", rc), resistor("rb", rb), bjt(kind), ...extra],
    wires: [
      wire("vcc", "pos", "q1", "e"),
      wire("q1", "c", "rc", "a"),
      wire("rc", "b", "vcc", "neg"),
      wire("q1", "b", "rb", "a"),
      wire("rb", "b", "vcc", "neg"),
      ...capWires,
    ],
  };
}

/** engine-warnings.test.ts's `nmosSaturated`, and its mirror (source on the rail, gate `vgate` under it). `rg` puts a gate resistor in. */
function mosSaturated(kind: "nmos" | "pmos", vgate: number, rg = 0, extra: Record<string, number> = {}): SimCircuit {
  const gate: Comp[] = rg > 0 ? [resistor("rg", rg)] : [];
  const g = rg > 0 ? (["rg", "b"] as const) : (["m1", "g"] as const);
  const gateWires: Wire[] = rg > 0 ? [wire("rg", "a", "m1", "g")] : [];
  if (kind === "nmos") {
    return {
      components: [supply("vcc", 12), supply("vg", vgate), mos(kind, extra), ...gate],
      wires: [wire("vcc", "pos", "m1", "d"), wire("vg", "pos", g[0], g[1]), wire("vg", "neg", "vcc", "neg"), wire("m1", "s", "vcc", "neg"), ...gateWires],
    };
  }
  return {
    components: [supply("vcc", 12), supply("vg", vgate), mos(kind, extra), ...gate],
    wires: [wire("vcc", "neg", "m1", "d"), wire("vg", "neg", g[0], g[1]), wire("vg", "pos", "vcc", "pos"), wire("m1", "s", "vcc", "pos"), ...gateWires],
  };
}

function runClassic(circuit: SimCircuit, seconds: number): SimEngine {
  const engine = new SimEngine();
  engine.load(circuit);
  for (let i = 0; i < Math.ceil(seconds / DT); i++) engine.step(DT);
  return engine;
}

function runCore(circuit: SimCircuit, seconds: number): CoreEngine {
  const engine = new CoreEngine();
  engine.load(circuit);
  for (let i = 1; i <= Math.ceil(seconds / DT); i++) engine.advance(i * DT);
  return engine;
}

function only(warnings: Record<string, SimWarning>): [string, SimWarning] {
  const entries = Object.entries(warnings);
  expect(entries).toHaveLength(1);
  return entries[0]!;
}

beforeAll(async () => {
  await initCore();
});

describe("W3-T2c: transistor_overcurrent, core against classic", () => {
  const latching: [string, SimCircuit, string][] = [
    ["bjt_npn low-side, 3.3 ohm (engine-warnings case 1)", bjtSwitch("bjt_npn", 3.3), "collector"],
    ["bjt_pnp high-side mirror, 3.3 ohm", bjtSwitch("bjt_pnp", 3.3), "collector"],
    ["nmos saturated at 16.5 V gate (engine-warnings case 3)", mosSaturated("nmos", 16.5), "drain"],
    ["pmos saturated mirror at 16.5 V gate", mosSaturated("pmos", 16.5), "drain"],
  ];
  for (const [name, circuit, terminal] of latching) {
    it(`latches the same record: ${name}`, () => {
      const classic = runClassic(circuit, 2e-3);
      const core = runCore(circuit, 2e-3);
      const [ck, cw] = only(classic.getWarnings());
      const [rk, rw] = only(core.getWarnings());
      expect(rk).toBe(ck);
      expect(rw.code).toBe("transistor_overcurrent");
      expect(rw.componentId).toBe(cw.componentId);
      expect(rw.limit).toBe(cw.limit);
      expect(Math.abs(rw.value! - cw.value!), `value core ${rw.value} classic ${cw.value}`).toBeLessThanOrEqual(w0i(cw.value!));
      expect(Math.abs(rw.since - cw.since), `since core ${rw.since} classic ${cw.since}`).toBeLessThanOrEqual(DT);
      expect(rw.message).toBe(cw.message);
      expect(rw.message).toContain(`of ${terminal} current`);
      // Announced once on each.
      expect(core.takeNewWarnings().map((w) => w.code)).toEqual(["transistor_overcurrent"]);
      expect(core.takeNewWarnings()).toEqual([]);
      core.dispose();
    });
  }

  const silent: [string, SimCircuit][] = [
    ["bjt_npn at ~90 % (9 ohm)", bjtSwitch("bjt_npn", 9)],
    ["bjt_pnp at ~90 % (9 ohm)", bjtSwitch("bjt_pnp", 9)],
    ["nmos at ~90 % (14.2 V gate)", mosSaturated("nmos", 14.2)],
    ["pmos at ~90 % (14.2 V gate)", mosSaturated("pmos", 14.2)],
  ];
  for (const [name, circuit] of silent) {
    it(`stays silent on both: ${name}`, () => {
      const classic = runClassic(circuit, 5e-3);
      const core = runCore(circuit, 5e-3);
      const id = circuit.components.some((c) => c.id === "q1") ? "q1" : "m1";
      const ci = classic.getElementI()[id]!;
      expect(Math.abs(core.getElementI()[id]! - ci)).toBeLessThanOrEqual(w0i(ci));
      expect(Math.abs(ci)).toBeGreaterThan(0.5 * (id === "q1" ? 0.6 : 5) * 1.6);
      expect(classic.getWarnings()).toEqual({});
      expect(core.getWarnings()).toEqual({});
      core.dispose();
    });
  }

  it("needs the dwell on the core as on classic: nothing after the load or one step", () => {
    const core = new CoreEngine();
    core.load(bjtSwitch("bjt_npn", 3.3));
    expect(core.getWarnings()).toEqual({});
    core.advance(DT);
    expect(core.getWarnings()).toEqual({});
    // 1e-4 s of dwell: the step before it is still quiet, the one after it latched.
    for (let i = 2; i <= 9; i++) core.advance(i * DT);
    expect(core.getWarnings()).toEqual({});
    for (let i = 10; i <= 12; i++) core.advance(i * DT);
    expect(Object.values(core.getWarnings()).map((w) => w.code)).toEqual(["transistor_overcurrent"]);
    core.dispose();
  });

  it("missing_flyback: the facade's derivation (classic's own helper) gives classic's record for a switched coil and a clamped one", () => {
    // engine-warnings.test.ts's `switchedCoil`: no Rust producer is needed (W1g point 11), and its four cases that use
    // implemented kinds run on the core through the adapter.
    const coil = (clamp: boolean): SimCircuit => ({
      components: [
        supply("vcc", 5),
        { id: "l1", kind: "inductor", pins: [{ id: "a" }, { id: "b" }], params: { inductance: 10e-3 } } as Comp,
        resistor("rb", 1000),
        bjt("bjt_npn"),
        ...(clamp ? [{ id: "d1", kind: "diode", pins: [{ id: "anode" }, { id: "cathode" }], params: {} } as Comp] : []),
      ],
      wires: [
        wire("vcc", "pos", "l1", "a"),
        wire("l1", "b", "q1", "c"),
        wire("vcc", "pos", "rb", "a"),
        wire("rb", "b", "q1", "b"),
        wire("q1", "e", "vcc", "neg"),
        ...(clamp ? [wire("d1", "anode", "q1", "c"), wire("d1", "cathode", "vcc", "pos")] : []),
      ],
    });
    for (const clamp of [false, true]) {
      const classic = runClassic(coil(clamp), 1e-3);
      const core = runCore(coil(clamp), 1e-3);
      expect(core.getWarnings()).toEqual(classic.getWarnings());
      expect(Object.keys(core.getWarnings())).toEqual(clamp ? [] : ["missing_flyback\u0000l1\u0000"]);
      core.dispose();
    }
  });

  // engine-warnings case 6 on a static partition runs through the adapter; here the transistor sits in a dynamic one
  // (a base capacitor; a MOS gate charge behind a gate resistor), where a latch inside a step must not move a step.
  const dynamic: [string, SimCircuit][] = [
    ["bjt_npn with a 1 uF base capacitor", bjtSwitch("bjt_npn", 3.3, 100, 1e-6)],
    ["nmos with Cgs/Cgd behind a 100 ohm gate resistor", mosSaturated("nmos", 16.5, 100, { cgs: 1e-9, cgd: 0.2e-9 })],
  ];
  for (const [name, circuit] of dynamic) {
    it(`does not change the core's trajectory: ${name}`, () => {
      const rated = runCore(circuit, 1e-3);
      expect(Object.values(rated.getWarnings()).map((w) => w.code)).toEqual(["transistor_overcurrent"]);
      try {
        setPartLibrary(
          BUNDLED_DEFAULT_PARTS.map((part) => {
            if (!part.electrical_specs || part.electrical_specs.i_c_max === undefined) return part;
            const { i_c_max: _dropped, ...specs } = part.electrical_specs;
            return { ...part, electrical_specs: specs };
          }),
        );
        const unrated = runCore(circuit, 1e-3);
        expect(unrated.getWarnings()).toEqual({});
        expect(unrated.getNetV()).toEqual(rated.getNetV());
        expect(unrated.getElementI()).toEqual(rated.getElementI());
        unrated.dispose();
      } finally {
        setPartLibrary([...BUNDLED_DEFAULT_PARTS]);
      }
      rated.dispose();
    });
  }
});
