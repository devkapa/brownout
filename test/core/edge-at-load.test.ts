/**
 * EDGELOAD1 (release blocker 37): no edge at load or at supply return. Coordinator ruling: an input already past its
 * threshold when the chip gets power is a level, not an edge, for every edge-triggered part, and a re-powered chip
 * agrees with a freshly loaded one. An input that truly rises after the chip is powered is a real edge and counts.
 *
 * References. Every part here acts on a clock TRANSITION (its datasheet's edge definition: TI SN74HC74 SCLS094F,
 * SN74HC595 SCLS041J and SN74HC165 SCLS116H "positive-going edge"/"low-to-high transition"; SN74LS161A SDLS060 and
 * SN74LS173A SDLS067A "positive-going edge"; CD4017B SCHS027C "positive-going clock transition"; CD4511B SCHS072B,
 * the code is latched "on the positive transition of LE"; 74LS189 data written while /WE is low, our model taking the
 * word on its trailing edge). A supply that comes up with the input already high makes no transition, so the state
 * stays the power-on record (core: count 0, Q 0, registers 0). The real edge (c) is a clock charged through an RC
 * from the load: v(t) = 5 (1 - exp(-t / RC)), so it crosses the input's threshold VT at t = RC ln(5 / (5 - VT)),
 * VT being the CD4017's Schmitt VT+ 2.9 V and the LS VIH 2.0 V (SDLS060/SDLS067A, VIH min). An HC input is
 * undefined between VIL and VIH (SCLS094F/SCLS041J/SCLS116H 6.3: VIL max 1.35 V at 4.5 V and 1.8 V at 6 V, VIH min
 * 3.15 V and 4.2 V); the model's band is 0.3-0.7 VCC = 1.5-3.5 V and each of these clock pins reads its band high,
 * so its edge is the band's lower edge, VT = 1.5 V (probe-hc-vt.mts in the EDGELOAD1 logs: 1.5000 V).
 */
import { beforeAll, describe, expect, it } from "vitest";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { BUNDLED_DEFAULT_PARTS } from "../../src/parts/part-library.js";

type Component = SimCircuit["components"][number];
const part = (id: string, kind: string, pins: string[], params: Record<string, number | string> = {}): Component => ({ id, kind, pins: pins.map((p) => ({ id: p })), params });
const chip = (id: string, kind: string): Component => {
  const def = BUNDLED_DEFAULT_PARTS.find((d) => d.kind === kind)!;
  return { id, kind, catalogUid: def.uid, pins: def.pin_layout.map((p) => ({ id: p.id })), params: {} } as Component;
};
const w = (a: string, ap: string, b: string, bp: string): SimCircuit["wires"][number] => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });

/**
 * One chip `u` of `kind`, its supply the source `vs`. Each input in `held` is driven by its own source `s_<pin>`
 * through 1 kohm (its level set with setParams); `hi`/`lo` pins tie to the chip's own VCC/GND; `rc` names an input
 * charged from 5 V through 10 kohm into 100 nF (RC = 1 ms) from the load.
 */
function circuit(kind: string, wiring: { held?: Record<string, number>; hi?: string[]; lo?: string[]; rc?: string }): SimCircuit {
  const comps: Component[] = [part("vs", "voltage_source", ["pos", "neg"], { voltage: 5 }), chip("u", kind)];
  const wires = [w("u", "vcc", "vs", "pos"), w("u", "gnd", "vs", "neg")];
  for (const [pin, v] of Object.entries(wiring.held ?? {})) {
    comps.push(part(`s_${pin}`, "voltage_source", ["pos", "neg"], { voltage: v }), part(`r_${pin}`, "resistor", ["a", "b"], { resistance: 1000 }));
    wires.push(w(`s_${pin}`, "neg", "vs", "neg"), w(`s_${pin}`, "pos", `r_${pin}`, "a"), w(`r_${pin}`, "b", "u", pin));
  }
  for (const pin of wiring.hi ?? []) wires.push(w("u", pin, "vs", "pos"));
  for (const pin of wiring.lo ?? []) wires.push(w("u", pin, "vs", "neg"));
  if (wiring.rc) {
    comps.push(part("s_rc", "voltage_source", ["pos", "neg"], { voltage: 5 }), part("r_rc", "resistor", ["a", "b"], { resistance: 10_000 }), part("c_rc", "capacitor", ["a", "b"], { capacitance: 100e-9 }));
    wires.push(w("s_rc", "neg", "vs", "neg"), w("s_rc", "pos", "r_rc", "a"), w("r_rc", "b", "u", wiring.rc), w("c_rc", "a", "u", wiring.rc), w("c_rc", "b", "vs", "neg"));
  }
  return { components: comps, wires };
}

const set = (e: CoreEngine, id: string, voltage: number) => expect(e.setParams([{ componentId: id, params: { voltage } }])).toBe(true);
const clock = new WeakMap<CoreEngine, number>();
const run = (e: CoreEngine, dt: number) => {
  const t = (clock.get(e) ?? 0) + dt;
  clock.set(e, t);
  e.advance(t);
};
const state = (e: CoreEngine, keys: string[]) => Object.fromEntries(keys.map((k) => [k, (e.getIcState("u") as Record<string, number>)[k]]));
const level = (e: CoreEngine, pin: string) => e.getNetV()[e.getNetIdForPin("u", pin)!]! > 2.5;

interface Family {
  kind: string;
  /** The clock input under test and the chip's other inputs. */
  clk: string;
  hi?: string[];
  lo?: string[];
  /** Read after each case: getIcState keys, or output pins read high/low. */
  keys?: string[];
  pins?: string[];
  /** The state at power-on, as the datasheet transition rule leaves it with no edge. */
  powerOn: Record<string, number | boolean>;
  /** The state while powered with the clock low, where that is not the power-on record (a transparent latch). */
  lowState?: Record<string, number | boolean>;
  /** One counted edge from power-on: the state, and the output that rises with it (for the timing check). */
  counted?: { state: Record<string, number | boolean>; rises: string; vt: number };
  /** The supply dip that is unpowered but remembers (above the forget level, under 0.9 x the working minimum). */
  dip: number;
}

const read = (e: CoreEngine, f: Family) => ({ ...(f.keys ? state(e, f.keys) : {}), ...Object.fromEntries((f.pins ?? []).map((p) => [p, level(e, p)])) });

const FAMILIES: Family[] = [
  { kind: "cd4017", clk: "clk", lo: ["clkinh", "reset"], keys: ["count"], powerOn: { count: 0 }, counted: { state: { count: 1 }, rises: "q1", vt: 2.9 }, dip: 2 },
  { kind: "74ls161", clk: "clk", hi: ["/clr", "/load", "enp", "ent"], lo: ["a", "b", "c", "d"], keys: ["count"], powerOn: { count: 0 }, counted: { state: { count: 1 }, rises: "qa", vt: 2.0 }, dip: 3.5 },
  { kind: "74hc74", clk: "clk1", hi: ["d1", "clr1_n", "pre1_n", "d2", "clr2_n", "pre2_n"], lo: ["clk2"], keys: ["q1", "q1n", "q2"], powerOn: { q1: 0, q1n: 1, q2: 0 }, counted: { state: { q1: 1, q1n: 0, q2: 0 }, rises: "q1", vt: 1.5 }, dip: 1.5 },
  { kind: "74ls173", clk: "clk", lo: ["/clr", "m", "n", "g1", "g2"], hi: ["d1", "d2", "d3", "d4"], keys: ["q1", "q2", "q3", "q4"], powerOn: { q1: 0, q2: 0, q3: 0, q4: 0 }, counted: { state: { q1: 1, q2: 1, q3: 1, q4: 1 }, rises: "q1", vt: 2.0 }, dip: 3.5 },
  { kind: "74hc595", clk: "srclk", hi: ["ser", "/srclr"], lo: ["rclk", "/oe"], keys: ["shift", "latch"], powerOn: { shift: 0, latch: 0 }, counted: { state: { shift: 1, latch: 0 }, rises: "", vt: 1.5 }, dip: 1.5 },
  { kind: "74hc165", clk: "cp", hi: ["/pl", "ds"], lo: ["cp_inh", "d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7"], keys: ["shift"], powerOn: { shift: 0 }, counted: { state: { shift: 1 }, rises: "", vt: 1.5 }, dip: 1.5 },
  // CD4511: LE's positive transition latches the code (here 8, all seven segments); held high from power-up it
  // holds the power-on latch (code 0: segment g dark).
  { kind: "cd4511", clk: "le", hi: ["lt_n", "bl_n", "d"], lo: ["a", "b", "c"], pins: ["g_out", "a_out"], powerOn: { g_out: false, a_out: true }, lowState: { g_out: true, a_out: true }, dip: 2 },
];

beforeAll(async () => {
  await initCore();
});

describe("an edge-triggered input already high when its chip gets power is a level, not an edge (EDGELOAD1)", () => {
  for (const f of FAMILIES) {
    const wiring = (clk: number) => ({ held: { [f.clk]: clk }, hi: f.hi, lo: f.lo });

    it(`${f.kind} ${f.clk}: loaded with ${f.clk} already high, nothing is clocked`, () => {
      const e = new CoreEngine();
      e.load(circuit(f.kind, wiring(5)));
      run(e, 1e-3);
      expect(read(e, f)).toEqual(f.powerOn);
    });

    it(`${f.kind} ${f.clk}: supply removed, ${f.clk} raised while it is out, supply restored: as loaded high`, () => {
      const e = new CoreEngine();
      e.load(circuit(f.kind, wiring(0)));
      run(e, 1e-3);
      expect(read(e, f), "powered, the clock low: nothing clocked").toEqual(f.lowState ?? f.powerOn);
      set(e, "vs", 0);
      run(e, 1e-3);
      set(e, `s_${f.clk}`, 5);
      run(e, 1e-3);
      set(e, "vs", 5);
      run(e, 1e-3);
      expect(read(e, f)).toEqual(f.powerOn);
      // Held high through a second outage, as the ruling's re-powered board.
      set(e, "vs", 0);
      run(e, 1e-3);
      set(e, "vs", 5);
      run(e, 1e-3);
      expect(read(e, f)).toEqual(f.powerOn);
    });

    if (f.counted) {
      const counted = f.counted;
      it(`${f.kind} ${f.clk}: a dip under the working minimum that keeps the state, ${f.clk} raised in it, is no edge either`, () => {
        const e = new CoreEngine();
        e.load(circuit(f.kind, wiring(0)));
        run(e, 1e-3);
        // One real edge while powered, so the kept state differs from power-on.
        set(e, `s_${f.clk}`, 5);
        run(e, 1e-3);
        set(e, `s_${f.clk}`, 0);
        run(e, 1e-3);
        expect(read(e, f), "one real edge counted").toEqual(counted.state);
        set(e, "vs", f.dip);
        run(e, 1e-3);
        set(e, `s_${f.clk}`, 5);
        run(e, 1e-3);
        set(e, "vs", 5);
        run(e, 1e-3);
        expect(read(e, f), "kept through the dip, not clocked at its end").toEqual(counted.state);
      });

      const tCross = 1e-3 * Math.log(5 / (5 - counted.vt));
      it(`${f.kind} ${f.clk}: charged through an RC from the load, it rises after power and counts once, at RC ln(5/(5-${counted.vt}))`, () => {
        const e = new CoreEngine();
        e.load(circuit(f.kind, { hi: f.hi, lo: f.lo, rc: f.clk }));
        e.enableTrace(true);
        e.clearTrace();
        run(e, 0.98 * tCross);
        expect(read(e, f), "before the crossing").toEqual(f.powerOn);
        run(e, 10e-3);
        expect(read(e, f), "after it").toEqual(counted.state);
        if (counted.rises) {
          const rises = e.readTrace().filter((x) => x.key === `u/${counted.rises}` && x.value > 0.5).map((x) => x.t);
          expect(rises.length).toBe(1);
          // The output follows the edge by the part's clock-to-Q delay (under 1 us for every kind here).
          expect(rises[0]! - tCross).toBeGreaterThanOrEqual(0);
          expect(rises[0]! - tCross).toBeLessThan(1e-6);
        }
      });
    }
  }

  it("74hc595 rclk: a dip that keeps the shift register, rclk raised in it, latches nothing", () => {
    const f = FAMILIES.find((x) => x.kind === "74hc595")!;
    const e = new CoreEngine();
    e.load(circuit("74hc595", { held: { srclk: 0, rclk: 0 }, hi: ["ser", "/srclr"], lo: ["/oe"] }));
    run(e, 1e-3);
    set(e, "s_srclk", 5);
    run(e, 1e-3);
    expect(read(e, f), "one bit shifted in, none latched").toEqual({ shift: 1, latch: 0 });
    set(e, "vs", f.dip);
    run(e, 1e-3);
    set(e, "s_rclk", 5);
    run(e, 1e-3);
    set(e, "vs", 5);
    run(e, 1e-3);
    expect(read(e, f)).toEqual({ shift: 1, latch: 0 });
    // A real RCLK edge while powered does latch (the transition rule itself is untouched).
    set(e, "s_rclk", 0);
    run(e, 1e-3);
    set(e, "s_rclk", 5);
    run(e, 1e-3);
    expect(read(e, f)).toEqual({ shift: 1, latch: 1 });
  });

  it("74ls189 /we: supply removed, /we raised while it is out, supply restored: no word written", () => {
    const e = new CoreEngine();
    // Data 0000 at address 0, so a write shows against the fresh word 0xF.
    const wiring = (we: number) => ({ held: { "/we": we }, lo: ["/cs", "a0", "a1", "a2", "a3", "d1", "d2", "d3", "d4"] });
    e.load(circuit("74ls189", wiring(0)));
    run(e, 1e-3);
    set(e, "vs", 0);
    run(e, 1e-3);
    set(e, "s_/we", 5);
    run(e, 1e-3);
    set(e, "vs", 5);
    run(e, 1e-3);
    // Below its forget level the RAM powers up afresh (no preload: every word 0xF), as a fresh load with /we high.
    const fresh = new CoreEngine();
    fresh.load(circuit("74ls189", wiring(5)));
    run(fresh, 1e-3);
    const mem0 = (x: CoreEngine) => (x.getIcState("u") as Record<string, number>).mem0;
    expect(mem0(e)).toBe(mem0(fresh));
  });
});
