import { beforeAll, describe, expect, it } from "vitest";
import type { Circuit } from "../../src/circuit/types.js";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { fallingSetS, NE555_DELAYS } from "./equivalence/ne555-delays.js";
import { ne555Out } from "./equivalence/ne555-output.js";

beforeAll(async () => {
  await initCore();
});

type Part = { id: string; kind: string; pins: { id: string }[]; params: Record<string, unknown> };
const P = (id: string, kind: string, pins: string[], params: Record<string, unknown> = {}): Part => ({ id, kind, pins: pins.map((p) => ({ id: p })), params });
const R = (id: string, resistance: number) => P(id, "resistor", ["a", "b"], { resistance });
const C = (id: string, capacitance: number) => P(id, "capacitor", ["a", "b"], { capacitance });
const W = (...n: string[]) =>
  n.slice(1).map((x) => {
    const [a, b] = [n[0]!.split("."), x.split(".")];
    return { from_component: a[0]!, from_pin: a[1]!, to_component: b[0]!, to_pin: b[1]! };
  });
const circuit = (components: Part[], wires: ReturnType<typeof W>[]) => ({ components, wires: wires.flat() }) as unknown as Circuit;

const VS = 5;
type Values = { ra: number; rb: number; ct: number; rt: number; ctr: number };

const chip = (id: string) => P(id, "ne555", ["1", "2", "3", "4", "5", "6", "7", "8"]);
const pulse = (id: string, params: Record<string, number>) => P(id, "pulse_gen", ["pos", "neg"], params);

/** THR on a timing capacitor that DIS empties, TRIG on its own RC from OUT. */
const clock = (v: Values, supply = "voltage_source", more: Part[] = [], wires: ReturnType<typeof W>[] = []) =>
  circuit(
    [P("v", supply, ["pos", "neg"], { voltage: VS }), chip("t"), R("ra", v.ra), R("rb", v.rb), C("ct", v.ct), R("rt", v.rt), C("ctr", v.ctr), ...more],
    [W("v.pos", "t.8", "t.4", "ra.a"), W("v.neg", "t.1", "ct.b", "ctr.b"), W("t.7", "ra.b", "rb.a"), W("t.6", "rb.b", "ct.a"), W("t.3", "rt.a"), W("rt.b", "t.2", "ctr.a"), ...wires],
  );

function edges(c: Circuit, tEnd: number, frame: number, options: Record<string, unknown> = {}): { t: number; value: number }[] {
  const e = new CoreEngine();
  e.load(c, undefined, options);
  e.enableTrace(true);
  for (let k = 1; k <= Math.round(tEnd / frame); k++) e.advance(k * frame);
  expect(e.lastAdvanceFailure ?? null).toBeNull();
  const out = e.readTrace().filter((x) => x.key === "t" && x.t > 0);
  e.dispose();
  return out;
}

/** `c`'s `count` edges by `tEnd`, however it is split, are stepped mode's to 1 us. */
function sameAsStepped(c: Circuit, tEnd: number, splits: number[], count: number) {
  const want = edges(c, tEnd, tEnd, { forceStepped: true });
  expect(want.length).toBe(count);
  for (const n of splits) {
    const got = edges(c, tEnd, tEnd / n);
    expect(got.length, `${n} frames`).toBe(count);
    got.forEach((x, i) => expect(Math.abs(x.t - want[i]!.t)).toBeLessThan(1e-6));
  }
}

/** The first `count` instants the flip-flop changes at, from the four exponentials and
 * the two delays alone: OUT as `ne555Out` has it, DIS 10 ohm to
 * ground, both that long after it, and the comparators at `upper` and `lower`. */
function closedForm(v: Values, count: number, upper = (2 / 3) * VS, lower = (1 / 3) * VS): number[] {
  const out: number[] = [];
  const discharge = { v: (VS * 10) / (v.ra + 10), tau: (v.rb + (v.ra * 10) / (v.ra + 10)) * v.ct };
  const charge = { v: VS, tau: (v.ra + v.rb) * v.ct };
  const move = (from: number, to: number, tau: number, dt: number) => to + (from - to) * Math.exp(-dt / tau);
  const reach = (from: number, to: number, tau: number, at: number) => tau * Math.log((from - to) / (at - to));
  const [up, down] = [true, false].map((high) => {
    const { v: to, ohm } = ne555Out(high, VS);
    return { to, tau: (v.rt + ohm) * v.ctr };
  }) as [{ to: number; tau: number }, { to: number; tau: number }];
  let [t, thr, trig, lag] = [0, 0, 0, 0];
  while (out.length < count) {
    // OUT goes HIGH `lag` from now, and stays so until THR reaches `upper`.
    [thr, trig] = [move(thr, discharge.v, discharge.tau, lag), move(trig, down.to, down.tau, lag)];
    let dt = reach(thr, charge.v, charge.tau, upper);
    [t, thr, trig] = [t + lag + dt, upper, move(trig, up.to, up.tau, dt)];
    expect(trig, "TRIG is over its reference when THR arrives").toBeGreaterThan(lower);
    out.push(t);
    lag = NE555_DELAYS.resetS;
    [thr, trig] = [move(thr, charge.v, charge.tau, lag), move(trig, up.to, up.tau, lag)];
    dt = reach(trig, down.to, down.tau, lower);
    [t, thr, trig] = [t + lag + dt, move(thr, discharge.v, discharge.tau, dt), lower];
    out.push(t);
    lag = NE555_DELAYS.setS({ from: lower, to: down.to, tauS: down.tau, vs: VS });
  }
  return out;
}

// The first is the board the fuzzer found. It and "TRIG far faster" turn TRIG
// round in under 1e-15 s, which used to stop them; slower ones never did.
const BOARDS: Record<string, Values> = {
  "microseconds": { ra: 1436, rb: 3037, ct: 226e-9, rt: 1265, ctr: 1.734e-9 },
  "a longer LOW": { ra: 1000, rb: 47_000, ct: 100e-9, rt: 10_000, ctr: 10e-9 },
  "milliseconds": { ra: 10_000, rb: 47_000, ct: 1e-6, rt: 10_000, ctr: 100e-9 },
  "TRIG far faster": { ra: 60_900, rb: 1370, ct: 1.63e-6, rt: 1960, ctr: 1.21e-9 },
  "visible": { ra: 10_000, rb: 47_000, ct: 10e-6, rt: 10_000, ctr: 1e-6 },
};

describe("a 555 with TRIG fed from OUT through its own RC, THR on another capacitor", () => {
  for (const [name, v] of Object.entries(BOARDS)) {
    const next = closedForm(v, 41);
    const first = next.slice(0, 40);
    const tEnd = (next[39]! + next[40]!) / 2;
    for (const supply of ["voltage_source", "bench_psu"]) {
      it(`keeps switching at the closed form's instants (${name}, ${supply})`, () => {
        for (const frame of [tEnd, tEnd / 7, tEnd / 331]) {
          const got = edges(clock(v, supply), tEnd, frame);
          expect(got.length).toBe(first.length);
          got.forEach((x, i) => {
            expect(x.value).toBe(i % 2);
            expect(Math.abs(x.t - first[i]!)).toBeLessThan(2e-7 * first[i]!);
          });
        }
      });
    }
  }

  it("does so on a cell, whose rail its load moves, as in small steps", () => {
    const v = BOARDS["microseconds"]!;
    const next = closedForm(v, 41);
    const tEnd = (next[39]! + next[40]!) / 2;
    const [got, want] = [edges(clock(v, "battery_pack"), tEnd, tEnd), edges(clock(v, "battery_pack"), tEnd, tEnd, { forceStepped: true })];
    expect(got.length).toBe(want.length);
    got.forEach((x, i) => expect(Math.abs(x.t - want[i]!.t)).toBeLessThan(1e-3 * want[i]!.t));
  });

  it("does so with CTL held by a stiff divider, at half and all of what it holds", () => {
    // 100 and 150 ohm beside the chip's own 5 k and 10 k.
    const [top, bottom] = [1 / (1 / 100 + 1 / 5000), 1 / (1 / 150 + 1 / 10_000)];
    const upper = (VS * bottom) / (top + bottom);
    const v = BOARDS["microseconds"]!;
    const next = closedForm(v, 41, upper, upper / 2);
    const tEnd = (next[39]! + next[40]!) / 2;
    const c = clock(v, "voltage_source", [R("r1", 100), R("r2", 150)], [W("v.pos", "r1.a"), W("t.5", "r1.b", "r2.a"), W("v.neg", "r2.b")]);
    for (const frame of [tEnd, tEnd / 331]) {
      const got = edges(c, tEnd, frame);
      expect(got.length).toBe(40);
      got.forEach((x, i) => expect(Math.abs(x.t - next[i]!)).toBeLessThan(2e-7 * next[i]!));
    }
  });

  // A square wave on THR: each rise resets the output, and TRIG's RC sets it
  // again once THR is low.
  for (const [name, rt, ctr, pw] of [["slow", 10_000, 10e-9, 5e-5], ["fast", 1265, 1.734e-9, 1e-6]] as const) {
    it(`reads THR against where TRIG is when a source drives THR (${name})`, () => {
      const c = circuit(
        [P("v", "voltage_source", ["pos", "neg"], { voltage: VS }), pulse("g", { v1: 0, v2: 5, td: 1e-3, tr: 1e-7, tf: 1e-7, pw, per: 1e-3 }), chip("t"), R("rt", rt), C("ctr", ctr)],
        [W("v.pos", "t.8", "t.4"), W("v.neg", "t.1", "g.neg", "ctr.b"), W("g.pos", "t.6"), W("t.3", "rt.a"), W("rt.b", "t.2", "ctr.a")],
      );
      sameAsStepped(c, 20.5e-3, [1, 400], 40);
    });
  }

  it("reads RST where its own fast RC has it when a source drives TRIG", () => {
    // RST follows the output's inverse, made by a second 555, through 0.3 us.
    const c = circuit(
      [P("v", "voltage_source", ["pos", "neg"], { voltage: VS }), pulse("g", { v1: 5, v2: 0, td: 1e-4, tr: 1e-9, tf: 1e-9, pw: 3e-7, per: 1e-4 }), chip("t"), chip("n"), R("rr", 300), C("cr", 1e-9), R("ra", 10_000), C("ct", 2.2e-9)],
      [W("v.pos", "t.8", "n.8", "n.4", "ra.a"), W("v.neg", "t.1", "n.1", "g.neg", "cr.b", "ct.b"), W("t.3", "n.2", "n.6"), W("n.3", "rr.a"), W("rr.b", "cr.a", "t.4"), W("g.pos", "t.2"), W("ra.b", "t.7", "t.6", "ct.a")],
    );
    // Each fall of TRIG sets it, a third of the way down its 1 ns edge from
    // the bottom, at 5 V/ns until the chip's first look at it, 2 ns on. Its OUT
    // rises a delay later, the inverter's falls another after that; RST then
    // goes from OUT's HIGH to 0.5 V.
    const [up, down] = [ne555Out(true, VS).v, ne555Out(false, VS)];
    const width = fallingSetS((t) => Math.max(0, 1 / 3 - t / 1e-9)) + NE555_DELAYS.resetS + (300 + down.ohm) * 1e-9 * Math.log((up - down.v) / (0.5 - down.v));
    for (const n of [1, 41, 2050]) {
      const got = edges(c, 2.05e-3, 2.05e-3 / n);
      expect(got.length, `${n} frames`).toBe(40);
      got.forEach((x, i) => {
        const set = 1e-4 * (Math.floor(i / 2) + 1) + (2 / 3) * 1e-9;
        expect(Math.abs(x.t - (i % 2 ? set + width : set))).toBeLessThan(1e-11);
      });
    }
  });

  // A switch closed at the very instant the pin's 1 ms RC meets its reference
  // pulls the pin back over it within nanoseconds. The other pins' generator
  // then has the chip read again, inside the same frame.
  for (const [pin, held, pull, gen, reference, want] of [
    ["2", "neg", "pos", ["6"], VS / 3, "a reset"],
    ["6", "pos", "neg", ["2"], (2 * VS) / 3, "nothing"],
    ["4", "neg", "pos", ["2", "6"], 0.5, "every edge"],
  ] as const) {
    it(`reads pin ${pin} where a switch closed at its crossing has it`, () => {
      const e = new CoreEngine();
      e.load(
        circuit(
          [P("v", "voltage_source", ["pos", "neg"], { voltage: VS }), chip("t"), R("rq", 1000), C("cq", 1e-6), P("sw", "switch", ["a", "b"], { closed: 1 }), R("rs", 1), pulse("g", { v1: 0, v2: VS, td: 0, tr: 1e-9, tf: 1e-9, pw: 2e-5, per: 5e-5 })],
          [W("v.pos", "t.8", ...(pin === "4" ? [] : ["t.4"])), W("v.neg", "t.1", "g.neg", "cq.b"), W("cq.a", "rq.a", "rs.a", `t.${pin}`), W("rq.b", `v.${held}`), W("rs.b", "sw.a"), W(`v.${pull}`, "sw.b"), W("g.pos", ...gen.map((x) => `t.${x}`))],
        ),
      );
      e.enableTrace(true);
      e.advance(1.3e-4);
      const closed = (x: number) => e.setParams([{ componentId: "sw", params: { closed: x } }]);
      closed(0);
      const node = e.getNetIdForPin("cq", "a")!;
      let t0 = 0;
      for (let k = 0; Math.abs(e.getNetV()[node]! - reference) > 1e-8; k++) {
        expect(k).toBeLessThan(4000);
        t0 = e.nextEventTime();
        e.advance(t0);
      }
      const at = e.readTrace().length;
      closed(1);
      e.advance(t0 + 1e-3);
      const got = e.readTrace().slice(at).filter((x) => x.key === "t").map((x) => x.value);
      e.dispose();
      if (want === "a reset") expect(got.at(-1)).toBe(0);
      else if (want === "nothing") expect(got).toEqual([]);
      else expect(got.length).toBeGreaterThanOrEqual(40);
    });
  }

  for (const cc of [0, 10e-9]) {
    it(`does so while its TRIG node also triggers a monostable with ${cc ? "a capacitor" : "nothing"} on CTL`, () => {
      const v = BOARDS["microseconds"]!;
      const next = closedForm(v, 41);
      const tEnd = (next[39]! + next[40]!) / 2;
      const c = clock(
        v,
        "voltage_source",
        [chip("a"), R("rm", 10_000), C("cm", 1e-9), ...(cc ? [C("cc", cc)] : [])],
        [W("v.pos", "a.8", "a.4", "rm.a"), W("v.neg", "a.1", "cm.b", ...(cc ? ["cc.b"] : [])), W("t.2", "a.2"), W("rm.b", "a.6", "a.7", "cm.a"), ...(cc ? [W("a.5", "cc.a")] : [])],
      );
      for (const frame of [tEnd, tEnd / 331]) {
        const got = edges(c, tEnd, frame);
        expect(got.length).toBe(40);
        got.forEach((x, i) => expect(Math.abs(x.t - next[i]!)).toBeLessThan(2e-7 * next[i]!));
      }
    });
  }

  for (const thr of ["on the same capacitor", "on ground"]) {
    it(`reads TRIG where another 555 has taken it when a reset lets go, THR ${thr}`, () => {
      // "a" runs its capacitor between the thirds; "b" watches it and is let
      // out of reset now and then: it sets only if that is when "a" turns the
      // capacitor round at a third of the supply.
      const c = circuit(
        [P("v", "voltage_source", ["pos", "neg"], { voltage: VS }), pulse("g", { v1: 0, v2: 5, td: 2.35e-5, tr: 1e-9, tf: 1e-9, pw: 4e-6, per: 1.37e-5 }), chip("a"), chip("t"), R("ra", 1000), R("rb", 1000), C("ct", 1e-8)],
        [W("v.pos", "a.8", "a.4", "t.8", "ra.a"), W("v.neg", "a.1", "t.1", "g.neg", "ct.b"), W("a.7", "ra.b", "rb.a"), W("rb.b", "ct.a", "a.6", "a.2", "t.2"), W("g.pos", "t.4"), W(thr === "on ground" ? "v.neg" : "ct.a", "t.6")],
      );
      // By 37.3 us "a" has turned at a third once, "b" still in reset, and "b"
      // has been let go once since, with the capacitor at 2.7 V.
      for (const n of [1, 2, 46]) expect(edges(c, 37.3e-6, 37.3e-6 / n), `${n} frames`).toEqual([]);
      const want = edges(c, 400e-6, 400e-6 / 977);
      const got = edges(c, 400e-6, 400e-6);
      expect(got.length).toBe(want.length);
      got.forEach((x, i) => expect(Math.abs(x.t - want[i]!.t)).toBeLessThan(1e-12));
    });
  }
});
