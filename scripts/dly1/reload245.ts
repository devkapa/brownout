// DLY1B probe: does a reload change a 74LS245's enable timing vs an uninterrupted run with the same edges?
// Reload: before = B1 driven LOW (A1 low, /OE low); after = A1 high, /OE high until +oe, then low.
// Uninterrupted: one load; at T, A1 rises and /OE rises; /OE falls at T + oe. B1 on a 1 pF load (tau ~52 ps), so
// the 2.5 V crossing is the HIGH commit. Usage: tsx scripts/dly1/reload245.ts [wasm path]
import { readFileSync } from "node:fs";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";

type Comp = SimCircuit["components"][number];
const w = (a: string, ap: string, b: string, bp: string) => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
const src = (id: string, voltage: number): Comp => ({ id, kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage } }) as Comp;
const pulse = (id: string, p: Record<string, number>): Comp => ({ id, kind: "pulse_source", pins: [{ id: "pos" }, { id: "neg" }], params: p }) as Comp;
const pins245 = ["dir", "a1", "a2", "a3", "a4", "a5", "a6", "a7", "a8", "gnd", "b8", "b7", "b6", "b5", "b4", "b3", "b2", "b1", "/oe", "vcc"];
const u1: Comp = { id: "u1", kind: "74ls245", pins: pins245.map((id) => ({ id })), params: {} } as Comp;
const cap: Comp = { id: "cl", kind: "capacitor", pins: [{ id: "a" }, { id: "b" }], params: { capacitance: 1e-12 } } as Comp;
const T = 5e-6;
const common = [w("vcc", "pos", "u1", "vcc"), w("vcc", "neg", "u1", "gnd"), w("vcc", "pos", "u1", "dir"), w("u1", "b1", "cl", "a"), w("cl", "b", "vcc", "neg")];

const before: SimCircuit = { components: [src("vcc", 5), u1, cap], wires: [...common, w("vcc", "neg", "u1", "/oe"), w("vcc", "neg", "u1", "a1")] } as SimCircuit;
const after = (oe: number): SimCircuit => ({
  components: [src("vcc", 5), u1, cap, pulse("oe", { v1: 5, v2: 0, td: T + oe, tr: 1e-10, tf: 1e-10, pw: 1e-3, per: 0 })],
  wires: [...common, w("oe", "pos", "u1", "/oe"), w("oe", "neg", "vcc", "neg"), w("vcc", "pos", "u1", "a1")],
}) as SimCircuit;
const straight = (oe: number): SimCircuit => ({
  components: [src("vcc", 5), u1, cap,
    pulse("oe", { v1: 0, v2: 5, td: T, tr: 1e-10, tf: 1e-10, pw: oe, per: 0 }),
    pulse("a", { v1: 0, v2: 5, td: T, tr: 1e-10, tf: 1e-10, pw: 1e-3, per: 0 })],
  wires: [...common, w("oe", "pos", "u1", "/oe"), w("oe", "neg", "vcc", "neg"), w("a", "pos", "u1", "a1"), w("a", "neg", "vcc", "neg")],
}) as SimCircuit;

const wasm = process.argv[2];
await initCore(wasm ? readFileSync(wasm) : undefined);

function firstHigh(core: CoreEngine, from: number): number | null {
  const net = core.getNetIdForPin("u1", "b1")!;
  for (let k = 1; k <= 1200; k++) {
    core.advance(from + k * 0.1e-9);
    if ((core.getNetV()[net] ?? 0) > 2.5) return (core.simTime - T) / 1e-9;
  }
  return null;
}
for (const oe of [5e-9, 50e-9]) {
  const r = new CoreEngine();
  r.load(before);
  for (let i = 0; i < 500; i++) r.advance(r.simTime + 1e-8);
  r.load(after(oe));
  const reload = firstHigh(r, r.simTime);
  r.dispose();
  const s = new CoreEngine();
  s.load(straight(oe));
  for (let i = 0; i < 500; i++) s.advance(s.simTime + 1e-8);
  const straightNs = firstHigh(s, s.simTime);
  s.dispose();
  console.log(`/OE low at +${oe / 1e-9} ns: B1 HIGH at reload +${reload?.toFixed(2)} ns, uninterrupted +${straightNs?.toFixed(2)} ns`);
}
