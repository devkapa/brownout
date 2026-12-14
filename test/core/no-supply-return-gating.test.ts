/**
 * GATE37 (ruling R182): classic's no-supply-return gating (`_noSupplyReturnIds`, `_compileIsolatedSectionAnchors`) for
 * the supply-gated kinds other than the lm393, on both engines. A SUPPLY_GATED_KINDS chip whose VCC is on a 5 V rail
 * and whose GND reaches only a 100 ohm resistor with its far leg loose has no supply return outside itself: classic
 * leaves it waiting (it joins no isolated section) and reads it unpowered (`_icPowerInfo`'s `suppliesConnected` false),
 * so an output that would drive high when powered sits on its 10 kohm pull-down at 0 V. The control wires the
 * resistor's far leg to ground: the chip is powered and drives high. One board per IC family: combinational (74hc04),
 * registers (74hc74), counters (cd4017), memories (28c16), and the ne555. Displays and sensors on a board's pins are
 * in hd44780-classic and dht-classic ("no supply return" cases). Every pin's net to W0 (100 uV + 1e-3 |v|) at every
 * step; the core must run the board itself (no fallback). (100 ohm, not 1 kohm: with 1 kohm in a powered ne555's GND
 * lead the engines already differ before this change, classic reading it unpowered and the core powered at 2.38 V on
 * GND; ship-logs/gate37/NOTES.md.)
 */
import { afterAll, beforeAll, describe, expect, it } from "vitest";
import { initCore } from "../../src/core/wasm.js";
import { CoreEngine } from "../../src/core/engine.js";
import { CORE_IMPLEMENTED_KINDS } from "../../src/core/kinds.js";
import { compileCircuit } from "../../src/core/compile/index.js";
import { SimEngine, type SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { BUNDLED_DEFAULT_PARTS, resetPartLibrary } from "../../src/parts/part-library.js";

type Component = SimCircuit["components"][number];
type Wire = SimCircuit["wires"][number];

const wire = (a: string, ap: string, b: string, bp: string): Wire => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
const res = (id: string, ohms: number): Component => ({ id, kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance: ohms } });

function ic(id: string, kind: string): Component {
  const p = BUNDLED_DEFAULT_PARTS.find((x) => x.kind === kind);
  if (!p) throw new Error(`no bundled catalog part for ${kind}`);
  return { id, kind, catalogUid: p.uid, pins: p.pin_layout.map((x) => ({ id: x.id })), params: {} };
}

/**
 * The chip `u` with VCC on the 5 V rail and GND on `rg`'s leg a (far leg b on ground when `ret`, else loose), `high`
 * pins on the rail, `low` pins on ground, and `out` on a 10 kohm pull-down.
 */
function board(kind: string, pins: { vcc: string; gnd: string; high: string[]; low: string[]; out: string }, ret: boolean): SimCircuit {
  const components: Component[] = [
    { id: "G", kind: "ground", pins: [{ id: "gnd" }], params: {} },
    { id: "vext", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 5 } },
    ic("u", kind),
    res("rg", 100),
    res("rpd", 10000),
  ];
  const wires: Wire[] = [
    wire("vext", "neg", "G", "gnd"),
    wire("vext", "pos", "u", pins.vcc),
    wire("u", pins.gnd, "rg", "a"),
    ...(ret ? [wire("rg", "b", "G", "gnd")] : []),
    ...pins.high.map((p) => wire("vext", "pos", "u", p)),
    ...pins.low.map((p) => wire("G", "gnd", "u", p)),
    wire("u", pins.out, "rpd", "a"),
    wire("rpd", "b", "G", "gnd"),
  ];
  return { components, wires };
}

const FAMILIES: { name: string; kind: string; pins: Parameters<typeof board>[1] }[] = [
  // 1A low: 1Y high when powered.
  { name: "combinational", kind: "74hc04", pins: { vcc: "vcc", gnd: "gnd", high: [], low: ["1a"], out: "1y" } },
  // PRE1 low, CLR1 high: Q1 high when powered.
  { name: "register", kind: "74hc74", pins: { vcc: "vcc", gnd: "gnd", high: ["clr1_n"], low: ["pre1_n", "d1", "clk1"], out: "q1" } },
  // RESET high: Q0 high when powered.
  { name: "counter", kind: "cd4017", pins: { vcc: "vcc", gnd: "gnd", high: ["reset"], low: ["clk", "clkinh"], out: "q0" } },
  // /CE and /OE low, /WE high, address 0 of a blank EEPROM (0xFF): IO0 high when powered.
  {
    name: "memory",
    kind: "28c16",
    pins: { vcc: "vcc", gnd: "gnd", high: ["/we"], low: ["/ce", "/oe", ...Array.from({ length: 11 }, (_, i) => `a${i}`)], out: "io0" },
  },
  // RESET (4) high, TRIG (2) and THR (6) low: OUT (3) high when powered.
  { name: "ne555", kind: "ne555", pins: { vcc: "8", gnd: "1", high: ["4"], low: ["2", "6"], out: "3" } },
];

const STEPS = 40;
const H = 1e-6;

/** Both engines stepped `STEPS` x `H`; every pin's net to W0 at every step; the `out` pin's last voltage on each. */
function runBoth(c: SimCircuit, out: string): { classic: number; core: number } {
  const classic = new SimEngine();
  classic.load(c);
  const core = new CoreEngine();
  const keys = c.components.flatMap((comp) => comp.pins.map((p) => [comp.id, p.id] as const));
  try {
    core.load(c);
    for (let k = 1; k <= STEPS; k++) {
      classic.step(H);
      core.advance(k * H);
      const cv = classic.getNetV();
      const ov = core.getNetV();
      for (const [id, pin] of keys) {
        const want = cv[classic.getNetIdForPin(id, pin)!] ?? 0;
        const got = ov[core.getNetIdForPin(id, pin)!] ?? 0;
        expect(Math.abs(got - want), `step ${k} ${id}.${pin}: core ${got} V, classic ${want} V`).toBeLessThanOrEqual(100e-6 + 1e-3 * Math.abs(want));
      }
    }
    return {
      classic: classic.getNetV()[classic.getNetIdForPin("u", out)!] ?? 0,
      core: core.getNetV()[core.getNetIdForPin("u", out)!] ?? 0,
    };
  } finally {
    core.dispose();
  }
}

beforeAll(async () => {
  await initCore();
});
afterAll(() => resetPartLibrary());

describe("a supply-gated chip whose GND has no return reads unpowered on both engines (GATE37)", () => {
  for (const { name, kind, pins } of FAMILIES) {
    it(`${name} (${kind}): GND on a loose resistor leg: unpowered, OUT on its pull-down, nets within W0`, () => {
      const c = board(kind, pins, false);
      expect(compileCircuit(c, CORE_IMPLEMENTED_KINDS).ok).toBe(true);
      const { classic, core } = runBoth(c, pins.out);
      expect(classic, "classic").toBeLessThan(0.1);
      expect(core, "core").toBeLessThan(0.1);
    });

    it(`${name} (${kind}): control, the resistor's far leg on ground: powered, OUT driven high, nets within W0`, () => {
      const { classic, core } = runBoth(board(kind, pins, true), pins.out);
      expect(classic, "classic").toBeGreaterThan(3.5);
      expect(core, "core").toBeGreaterThan(3.5);
    });
  }
});
