/**
 * DLY1 (R167 phase 1) circuits: the course race and one scripted-edge bench
 * per memory/bus part, shared by test/core/datasheet-delays.test.ts and the
 * probes in scripts/dly1.
 */
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";

type Component = SimCircuit["components"][number];
type Wire = SimCircuit["wires"][number];

export const PINS: Readonly<Record<string, readonly string[]>> = {
  "74ls32": ["1a", "1b", "1y", "2a", "2b", "2y", "gnd", "3y", "3a", "3b", "4y", "4a", "4b", "vcc"],
  "74ls161": ["/clr", "clk", "a", "b", "c", "d", "enp", "gnd", "/load", "ent", "qd", "qc", "qb", "qa", "rco", "vcc"],
  "74ls173": ["m", "n", "q1", "q2", "q3", "q4", "clk", "gnd", "g1", "g2", "d4", "d3", "d2", "d1", "/clr", "vcc"],
  "74ls189": ["a0", "/cs", "/we", "d1", "/o1", "d2", "/o2", "gnd", "/o3", "d3", "/o4", "d4", "a3", "a2", "a1", "vcc"],
  "74ls157": ["sel", "1a", "1b", "1y", "2a", "2b", "2y", "gnd", "3y", "3b", "3a", "4y", "4b", "4a", "/oe", "vcc"],
  "74ls245": ["dir", "a1", "a2", "a3", "a4", "a5", "a6", "a7", "a8", "gnd", "b8", "b7", "b6", "b5", "b4", "b3", "b2", "b1", "/oe", "vcc"],
  "28c16": ["a7", "a6", "a5", "a4", "a3", "a2", "a1", "a0", "io0", "io1", "io2", "gnd", "io3", "io4", "io5", "io6", "io7", "/ce", "a10", "/oe", "/we", "a9", "a8", "vcc"],
  "28c256": ["a14", "a12", "a7", "a6", "a5", "a4", "a3", "a2", "a1", "a0", "io0", "io1", "io2", "gnd", "io3", "io4", "io5", "io6", "io7", "/ce", "a10", "/oe", "a11", "a9", "a8", "a13", "/we", "vcc"],
};

export const wire = (a: string, ap: string, b: string, bp: string): Wire => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
export const part = (id: string, kind: string, params: Record<string, number | string> = {}): Component =>
  ({ id, kind, pins: PINS[kind]!.map((p) => ({ id: p })), params: params as Component["params"] });
export const vcc: Component = { id: "vcc", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 5 } };
/** A 0 -> 5 V step at `td` with 1 ns edges, high for `pw`, period `per` (0: one pulse). */
export const pulse = (id: string, td: number, pw: number, per = 0, v1 = 0, v2 = 5): Component =>
  ({ id, kind: "pulse_source", pins: [{ id: "pos" }, { id: "neg" }], params: { v1, v2, td, tr: 1e-9, tf: 1e-9, pw, per } });
export const hi = (id: string, pin: string): Wire => wire("vcc", "pos", id, pin);
export const lo = (id: string, pin: string): Wire => wire("vcc", "neg", id, pin);
export const power = (id: string): Wire[] => [hi(id, "vcc"), lo(id, "gnd")];
export const src = (id: string, to: string, pin: string): Wire[] => [wire(id, "pos", to, pin), wire(id, "neg", "vcc", "neg")];

/** base64 of a 28C16 image whose byte 0 is 0x00 and byte 1 is 0xFF (the rest erased, 0xFF). */
export const ROM_0_FF = "AP8=";

/**
 * The course race (R167): one clock edge at `td` feeds two paths.
 * /WE path: CLK -> 74LS32 (1a, 1b low) -> 74LS157 sel (1a low, 1b high) -> 1y.
 * ROM path: CLK -> 74LS161 (counting, 0 -> 1) qa -> 28C16 a0 (byte 0 = 00, byte 1 = FF) -> io0.
 * On hardware 1y rises ~35 ns after the edge (LS32 + LS157 select) and io0 ~165 ns (161 clk-to-Q + 28C16 tACC).
 */
export function raceCircuit(td = 1e-6): SimCircuit {
  const rom = ["a1", "a2", "a3", "a4", "a5", "a6", "a7", "a8", "a9", "a10"];
  return {
    components: [vcc, pulse("clk", td, 2e-6, 4e-6), part("or", "74ls32"), part("mux", "74ls157"), part("cnt", "74ls161"), part("rom", "28c16", { contents: ROM_0_FF })],
    wires: [
      ...["or", "mux", "cnt", "rom"].flatMap(power),
      ...src("clk", "or", "1a"), wire("clk", "pos", "cnt", "clk"), lo("or", "1b"),
      wire("or", "1y", "mux", "sel"), lo("mux", "1a"), hi("mux", "1b"), lo("mux", "/oe"),
      ...["/clr", "/load", "enp", "ent"].map((p) => hi("cnt", p)), ...["a", "b", "c", "d"].map((p) => lo("cnt", p)),
      wire("cnt", "qa", "rom", "a0"), ...rom.map((p) => lo("rom", p)), lo("rom", "/ce"), lo("rom", "/oe"), hi("rom", "/we"),
    ],
  };
}
