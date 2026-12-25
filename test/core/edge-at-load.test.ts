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

/**
 * EDGELOAD2: the families EDGELOAD1 left out, same three cases (a) at load, (b) at supply return (and a dip that
 * keeps the state), (c) a real edge after power still acts.
 *
 * CD4060: "the state of the counter is advanced one step in binary order on the negative transition of phi I" (TI
 * SCHS049C, p. 1, and Fig. 1 note), phi I being the catalog's `clk_in` (RS, pin 11). A clock already LOW when power
 * comes makes no negative transition. (c) phi I is pulled down through 10 kohm from a 100 nF capacitor tied to 5 V,
 * uncharged at the load, so v(t) = 5 exp(-t / RC), RC = 1 ms: it falls through the input's threshold VT at
 * t = RC ln(5 / VT). The datasheet bounds VT by VIL max 1.5 V and VIH min 3.5 V at VDD 5 V (SCHS049C p. 2, static
 * characteristics), so the fall is read between RC ln(5/3.5) = 0.357 ms and RC ln(5/1.5) = 1.204 ms; the catalog's
 * Schmitt VT- (2.25 V, inside that band) puts it at RC ln(5/2.25) = 0.799 ms.
 *
 * 28C16 / 28C256: "the address is latched on the falling edge of /CE or /WE, whichever occurs last; the data is
 * latched by the first rising edge of /CE or /WE" (Atmel AT28C16 doc 0540B p. 2 "Byte Write"; AT28C256 doc 0006M
 * p. 2 sec 4.2), and no write is taken in the 5 ms after power-on (tINIT, the model's EEPROM_POWER_ON_DELAY_S). Data
 * here is 0x00 on a blank (0xFF) image, so the written address is the one byte that reads 0x00. With the line under
 * test (/we or /ce) already LOW when power comes (the other held low, /oe high), there is no falling edge, so no
 * address is latched at power-up: the write at the line's later rise goes to the address on the bus then (2), never to
 * the one present at power-up (1). A real falling edge after power does latch: its write goes to the latched 1.
 */
const eepromWiring = (kind: string, line: string, lineV: number, a0: number, a1: number) => {
  const pins = BUNDLED_DEFAULT_PARTS.find((d) => d.kind === kind)!.pin_layout.map((p) => p.id);
  const other = line === "/we" ? "/ce" : "/we";
  return {
    held: { [line]: lineV, a0, a1 },
    hi: ["/oe"],
    lo: [other, ...pins.filter((p) => (/^a\d+$/.test(p) && p !== "a0" && p !== "a1") || /^io\d$/.test(p))],
  };
};
/** The 28C256 loads with software data protection on (`sdpBypass` 0), which takes no plain byte write: bypassed. */
const eeprom = (kind: string, wiring: ReturnType<typeof eepromWiring>) => {
  const c = circuit(kind, wiring);
  if (kind === "28c256") c.components[1]!.params = { sdpBypass: 1 };
  return c;
};
const written = (e: CoreEngine) => {
  const img = e.takeEepromUpdates()["u"];
  return img ? [0, 1, 2, 3].map((a) => img[a]!) : [0xff, 0xff, 0xff, 0xff];
};

describe("EDGELOAD2: the CD4060's phi I and the EEPROMs' /WE and /CE take no edge from power-up", () => {
  // getIcState has no CD4060 layout and its first pinned stage is Q4 (count bit 3), so the count is read exactly
  // as the pulse at which Q4 first rises: the 8th negative transition after a count of 0, the 7th if one was taken.
  const cd4060 = (rs: number) => ({ held: { clk_in: rs }, lo: ["reset"] });
  const pulses = (e: CoreEngine, n: number) => {
    for (let k = 0; k < n; k++) {
      set(e, "s_clk_in", 5);
      run(e, 1e-4);
      set(e, "s_clk_in", 0);
      run(e, 1e-4);
    }
  };
  const fromZero = (e: CoreEngine, what: string) => {
    pulses(e, 7);
    expect(level(e, "q4"), `${what}: Q4 still low after 7 falls`).toBe(false);
    pulses(e, 1);
    expect(level(e, "q4"), `${what}: Q4 high at the 8th`).toBe(true);
  };

  it("cd4060 clk_in: loaded low, or loaded high, nothing is counted (each real fall after power counts one)", () => {
    const low = new CoreEngine();
    low.load(circuit("cd4060", cd4060(0)));
    run(low, 1e-3);
    fromZero(low, "loaded low");
    const high = new CoreEngine();
    high.load(circuit("cd4060", cd4060(5)));
    run(high, 1e-3);
    set(high, "s_clk_in", 0);
    run(high, 1e-4);
    pulses(high, 6);
    expect(level(high, "q4"), "loaded high: 7 falls").toBe(false);
    pulses(high, 1);
    expect(level(high, "q4"), "loaded high: the 8th").toBe(true);
  });

  it("cd4060 clk_in: supply removed, clk_in lowered while it is out, supply restored: as loaded low", () => {
    const e = new CoreEngine();
    e.load(circuit("cd4060", cd4060(5)));
    run(e, 1e-3);
    set(e, "vs", 0);
    run(e, 1e-3);
    set(e, "s_clk_in", 0);
    run(e, 1e-3);
    set(e, "vs", 5);
    run(e, 1e-3);
    fromZero(e, "after the return");
  });

  it("cd4060 clk_in: a dip that keeps the count, clk_in lowered in it, is no edge either", () => {
    const e = new CoreEngine();
    e.load(circuit("cd4060", cd4060(0)));
    run(e, 1e-3);
    pulses(e, 7);
    set(e, "s_clk_in", 5);
    run(e, 1e-3);
    expect(level(e, "q4"), "count 7").toBe(false);
    set(e, "vs", 2);
    run(e, 1e-3);
    set(e, "s_clk_in", 0);
    run(e, 1e-3);
    set(e, "vs", 5);
    run(e, 1e-3);
    expect(level(e, "q4"), "kept through the dip, not clocked at its end").toBe(false);
    pulses(e, 1);
    expect(level(e, "q4"), "the next real fall is the 8th").toBe(true);
  });

  it("cd4060 clk_in: discharged through an RC from the load, it falls after power at RC ln(5/VT-)", () => {
    // rtc is phi I's inverter (rtc = !RS, no delay): it rises when the input's read falls.
    const e = new CoreEngine();
    const c = circuit("cd4060", { lo: ["reset"] });
    c.components.push(part("s_rc", "voltage_source", ["pos", "neg"], { voltage: 5 }), part("c_rc", "capacitor", ["a", "b"], { capacitance: 100e-9 }), part("r_rc", "resistor", ["a", "b"], { resistance: 10_000 }));
    c.wires.push(w("s_rc", "neg", "vs", "neg"), w("s_rc", "pos", "c_rc", "a"), w("c_rc", "b", "u", "clk_in"), w("r_rc", "a", "u", "clk_in"), w("r_rc", "b", "vs", "neg"));
    e.load(c);
    e.enableTrace(true);
    e.clearTrace();
    expect(level(e, "rtc"), "phi I high at the load").toBe(false);
    run(e, 10e-3);
    const [tHi, tVt, tLo] = [3.5, 2.25, 1.5].map((vt) => 1e-3 * Math.log(5 / vt));
    const rises = e.readTrace().filter((x) => x.key === "u/rtc" && x.value > 0.5).map((x) => x.t);
    expect(rises.length).toBe(1);
    expect(rises[0]!).toBeGreaterThan(tHi);
    expect(rises[0]!).toBeLessThan(tLo);
    expect(Math.abs(rises[0]! - tVt)).toBeLessThan(0.01 * tVt);
  });

  for (const kind of ["28c16", "28c256"]) {
    for (const line of ["/we", "/ce"]) {
      it(`${kind} ${line}: low at the load latches no address; its later rise writes to the address then on the bus`, () => {
        const e = new CoreEngine();
        e.load(eeprom(kind, eepromWiring(kind, line, 0, 5, 0)));
        run(e, 6e-3);
        set(e, "s_a0", 0);
        set(e, "s_a1", 5);
        run(e, 1e-3);
        set(e, `s_${line}`, 5);
        run(e, 15e-3);
        expect(written(e)).toEqual([0xff, 0xff, 0x00, 0xff]);
      });

      it(`${kind} ${line}: supply removed, ${line} lowered while it is out, supply restored: no address latched at the return`, () => {
        const e = new CoreEngine();
        e.load(eeprom(kind, eepromWiring(kind, line, 5, 5, 0)));
        run(e, 6e-3);
        set(e, "vs", 0);
        run(e, 1e-3);
        set(e, `s_${line}`, 0);
        run(e, 1e-3);
        set(e, "vs", 5);
        run(e, 1e-3);
        set(e, "s_a0", 0);
        set(e, "s_a1", 5);
        run(e, 6e-3);
        set(e, `s_${line}`, 5);
        run(e, 15e-3);
        expect(written(e)).toEqual([0xff, 0xff, 0x00, 0xff]);
      });

      it(`${kind} ${line}: a real fall after power latches its address, and the rise writes there`, () => {
        const e = new CoreEngine();
        e.load(eeprom(kind, eepromWiring(kind, line, 5, 5, 0)));
        run(e, 6e-3);
        set(e, `s_${line}`, 0);
        run(e, 1e-3);
        set(e, "s_a0", 0);
        set(e, "s_a1", 5);
        run(e, 1e-3);
        set(e, `s_${line}`, 5);
        run(e, 15e-3);
        expect(written(e)).toEqual([0xff, 0x00, 0xff, 0xff]);
      });
    }
  }
});
