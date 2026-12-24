/**
 * R167 divergence counterparts (R180 option A). Classic's catalog figures (74LS47 35 ns, 74HC14 15 ns) and the
 * core's verified datasheet table (src/parts/datasheet-delays.ts: 74LS47 100 ns, 74HC14 12 ns) differ on purpose;
 * the two classic cases that observe the delay are classic-only in classification.json. These hold the core to
 * the datasheet figure, tightly enough that a catalog figure fails them.
 */
import { describe, expect, it } from "vitest";
import { SimEngine } from "./suites/adapter.js";
import "./suites/setup.js";

const pin = (id: string) => ({ id });
const wire = (a: string, ap: string, b: string, bp: string) => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
const comp = (id: string, kind: string, pins: string[], params: Record<string, number> = {}): any => ({
  id, kind, position: { x: 0, y: 0 }, rotation: 0, pins: pins.map(pin), params,
});

describe("R167 core delays tighter than the catalog figures", () => {
  it("74LS47: after the BCD input changes the segment is still 0 at 95 ns and 1 by 105 ns (100 ns, TI SDLS111 p11)", () => {
    const circuit: any = {
      components: [
        comp("u1", "74ls47", ["b", "c", "lt_n", "rbo_n", "rbi_n", "d", "a", "gnd", "e_out", "d_out", "c_out", "b_out", "a_out", "g_out", "f_out", "vcc"]),
        comp("vcc", "voltage_source", ["pos", "neg"], { voltage: 5 }),
        comp("va", "voltage_source", ["pos", "neg"], { voltage: 0 }),
        comp("vb", "voltage_source", ["pos", "neg"], { voltage: 0 }),
        comp("vc", "voltage_source", ["pos", "neg"], { voltage: 0 }),
        comp("vd", "voltage_source", ["pos", "neg"], { voltage: 0 }),
        comp("r_probe", "resistor", ["a", "b"], { resistance: 10000 }),
      ],
      wires: [
        wire("vcc", "pos", "u1", "vcc"), wire("vcc", "neg", "u1", "gnd"),
        wire("va", "pos", "u1", "a"), wire("va", "neg", "vcc", "neg"),
        wire("vb", "pos", "u1", "b"), wire("vb", "neg", "vcc", "neg"),
        wire("vc", "pos", "u1", "c"), wire("vc", "neg", "vcc", "neg"),
        wire("vd", "pos", "u1", "d"), wire("vd", "neg", "vcc", "neg"),
        wire("vcc", "pos", "u1", "lt_n"), wire("vcc", "pos", "u1", "rbi_n"),
        wire("vcc", "pos", "r_probe", "a"), wire("r_probe", "b", "u1", "a_out"),
      ],
    };
    const e = new SimEngine();
    e.load(circuit);
    e.step(1e-4);
    expect(e.digitalState["u1/a_out"]).toBe(0);
    circuit.components.find((c: any) => c.id === "va").params.voltage = 5;
    e.load(circuit);
    e.step(95e-9);
    expect(e.digitalState["u1/a_out"]).toBe(0);
    e.step(10e-9);
    expect(e.digitalState["u1/a_out"]).toBe(1);
  });

  it("74HC14: the commit lands within [12, 13) ns after the analytic VT+ crossing (12 ns, TI SCLS085L p6)", () => {
    const circuit: any = {
      components: [
        comp("u1", "74hc14", "1a,1y,2a,2y,3a,3y,gnd,4y,4a,5y,5a,6y,6a,vcc".split(",")),
        comp("vcc", "voltage_source", ["pos", "neg"], { voltage: 5 }),
        comp("r1", "resistor", ["a", "b"], { resistance: 1000 }),
        comp("c1", "capacitor", ["a", "b"], { capacitance: 1e-10 }),
        comp("r_out", "resistor", ["a", "b"], { resistance: 10000 }),
      ],
      wires: [
        wire("vcc", "pos", "u1", "vcc"), wire("vcc", "neg", "u1", "gnd"), wire("vcc", "pos", "r1", "a"),
        wire("r1", "b", "c1", "a"), wire("r1", "b", "u1", "1a"), wire("c1", "b", "vcc", "neg"),
        wire("vcc", "pos", "r_out", "a"), wire("r_out", "b", "u1", "1y"),
      ],
    };
    const e = new SimEngine();
    e.load(circuit);
    const dt = 1e-10;
    let prev = e.digitalState["u1/1y"];
    let commit = -1;
    for (let i = 1; i <= 2000 && commit < 0; i++) {
      e.step(dt);
      const d = e.digitalState["u1/1y"];
      if (d !== prev) commit = i * dt;
      prev = d;
    }
    expect(commit).toBeGreaterThan(0);
    const crossing = -1e-9 * 100 * Math.log(1 - 2.7 / 5); // RC = 100 ns
    const lag = (commit - crossing) * 1e9;
    expect(lag).toBeGreaterThanOrEqual(12 - 1e-6);
    expect(lag).toBeLessThan(13);
  });
});
