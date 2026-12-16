/**
 * The core's side of EDGEIC: a 28C16/28C256 written by a /WE pulse of a few
 * microseconds, and two or three cascaded 74HC595s clocked at shiftOut()
 * speed (about 4 us a bit). The core has no MCU, so scripted pulse sources
 * make the edges a sketch would; the core is event-driven, so each edge is
 * its own instant and a chip's QH' reaches the next chip's SER a propagation
 * delay later, as on hardware. Classic's counterparts, driven by a real
 * sketch, are in test/sim/engine/mcu-edge-ordered-ics.test.ts.
 */
import { beforeAll, describe, expect, it } from "vitest";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { EEPROM_POWER_ON_DELAY_S } from "../../src/sim/engine/devices/digital-ics.js";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";

type Component = SimCircuit["components"][number];
type Wire = SimCircuit["wires"][number];

const HC595_PINS = ["qb", "qc", "qd", "qe", "qf", "qg", "qh", "gnd", "qh2", "/srclr", "srclk", "rclk", "/oe", "ser", "qa", "vcc"];
const OUTPUTS = ["qa", "qb", "qc", "qd", "qe", "qf", "qg", "qh"];
const PINS_28C16 = ["a7", "a6", "a5", "a4", "a3", "a2", "a1", "a0", "io0", "io1", "io2", "gnd", "io3", "io4", "io5", "io6", "io7", "/ce", "a10", "/oe", "/we", "a9", "a8", "vcc"];
const PINS_28C256 = ["a14", "a12", "a7", "a6", "a5", "a4", "a3", "a2", "a1", "a0", "io0", "io1", "io2", "gnd", "io3", "io4", "io5", "io6", "io7", "/ce", "a10", "/oe", "a11", "a9", "a8", "a13", "/we", "vcc"];

const US = 1e-6;
const P = 4 * US; // one shiftOut() bit
// An MCU pin's edge is a few nanoseconds. With 50 ns edges the third chip of a chain races (EDGEIC NOTES): each
// input's switching level is drawn between VIL and VIH, so on a slow ramp one chip's clock crossing can trail the
// chip before it by more than that chip's SRCLK-to-QH' delay, and it shifts in the new QH'.
const TR = 5e-9;

const wire = (a: string, ap: string, b: string, bp: string): Wire => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
const vcc: Component = { id: "vcc", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 5 } };
const pulse = (id: string, params: Record<string, number>): Component => ({ id, kind: "pulse_source", pins: [{ id: "pos" }, { id: "neg" }], params: { v1: 0, v2: 5, tr: TR, tf: TR, ...params } });

function run<T>(circuit: SimCircuit, untilS: number, read: (engine: CoreEngine) => T): T {
  const engine = new CoreEngine();
  try {
    engine.load(circuit);
    engine.advance(untilS);
    return read(engine);
  } finally {
    engine.dispose();
  }
}

beforeAll(async () => {
  await initCore();
});

describe("core: a 28C16/28C256 written by a 2 us /WE pulse", () => {
  // Address 0b101 (A0, A2 high), data 0xA5, /CE low, /OE high; /WE idles high and drops for 2 us at 20 us past the
  // part's 5 ms VCC power-on delay (EDGEIC5: no write is accepted inside it).
  const ADDR = 0b101;
  const DATA = 0xa5;
  for (const kind of ["28c16", "28c256"] as const) {
    it(`${kind}: the byte lands`, () => {
      const pins = kind === "28c16" ? PINS_28C16 : PINS_28C256;
      const addrBits = kind === "28c16" ? 11 : 15;
      const rom: Component = { id: "rom", kind, pins: pins.map((id) => ({ id })), params: kind === "28c256" ? { sdpBypass: 1 } : {} };
      const level = (bit: number) => (bit ? ["vcc", "pos"] : ["vcc", "neg"]) as [string, string];
      const circuit: SimCircuit = {
        components: [vcc, rom, pulse("we", { v1: 5, v2: 0, td: EEPROM_POWER_ON_DELAY_S + 20 * US, pw: 2 * US, per: 0 })],
        wires: [
          wire("vcc", "pos", "rom", "vcc"),
          wire("vcc", "neg", "rom", "gnd"),
          wire("vcc", "neg", "rom", "/ce"),
          wire("vcc", "pos", "rom", "/oe"),
          wire("we", "pos", "rom", "/we"),
          wire("we", "neg", "vcc", "neg"),
          ...Array.from({ length: addrBits }, (_, i) => wire(...level((ADDR >> i) & 1), "rom", `a${i}`)),
          ...Array.from({ length: 8 }, (_, i) => wire(...level((DATA >> i) & 1), "rom", `io${i}`)),
        ],
      };
      const image = run(circuit, EEPROM_POWER_ON_DELAY_S + (kind === "28c16" ? 1e-3 : 11e-3), (engine) => engine.takeEepromUpdates().rom);
      expect(image, "the write completed and published an image").toBeDefined();
      expect(image![ADDR]).toBe(DATA);
      expect([...image!].filter((b, a) => a !== ADDR && b !== 0xff)).toEqual([]);
    });
  }
});

/**
 * `n` cascaded 595s on shared SRCLK and RCLK sources: SRCLK rises at P, 2P,
 * 3P, ... (1 us high), SER is high for 2P of every 5P from 0.5P, and RCLK
 * pulses once at (8n + 0.5)P, after the 8n-th shift.
 */
function cascade(n: number): SimCircuit {
  const ids = Array.from({ length: n }, (_, i) => `u${i + 1}`);
  return {
    components: [
      vcc,
      ...ids.map((id): Component => ({ id, kind: "74hc595", pins: HC595_PINS.map((pin) => ({ id: pin })), params: {} })),
      pulse("sclk", { td: P, pw: US, per: P }),
      pulse("ser", { td: 0.5 * P, pw: 2 * P, per: 5 * P }),
      pulse("rclk", { td: (8 * n + 0.5) * P, pw: US, per: 0 }),
    ],
    wires: [
      ...ids.flatMap((id) => [wire("vcc", "pos", id, "vcc"), wire("vcc", "neg", id, "gnd"), wire("vcc", "pos", id, "/srclr"), wire("vcc", "neg", id, "/oe"), wire("sclk", "pos", id, "srclk"), wire("rclk", "pos", id, "rclk")]),
      wire("ser", "pos", "u1", "ser"),
      ...ids.slice(1).map((id, i) => wire(ids[i]!, "qh2", id, "ser")),
      ...["sclk", "ser", "rclk"].map((s) => wire(s, "neg", "vcc", "neg")),
    ],
  };
}

/** SER at the k-th SRCLK rise (k from 1): high in [0.5P, 2.5P) of every 5P. */
const serAt = (k: number): number => (((k * P - 0.5 * P) % (5 * P)) + 5 * P) % (5 * P) < 2 * P ? 1 : 0;

/** What chip `c` (0 = near) stores after 8n shifts: bits of shifts 8(n-c-1)+1 .. 8(n-c), the last one in QA. */
function expected(n: number, c: number): number {
  let byte = 0;
  for (let k = 8 * (n - c - 1) + 1; k <= 8 * (n - c); k++) byte = ((byte << 1) | serAt(k)) & 0xff;
  return byte;
}

describe("core: cascaded 74HC595s clocked at shiftOut() speed", () => {
  for (const n of [2, 3]) {
    it(`${n} chips each store their own byte`, () => {
      const got = run(cascade(n), (8 * n + 2) * P, (engine) =>
        Array.from({ length: n }, (_, c) => OUTPUTS.reduce((byte, pin, bit) => byte | ((engine.digitalState[`u${c + 1}/${pin}`] ?? 0) << bit), 0)));
      const want = Array.from({ length: n }, (_, c) => expected(n, c));
      // The pattern is not degenerate: the chips hold different bytes.
      expect(new Set(want).size).toBe(n);
      expect(got.map((b) => b.toString(16))).toEqual(want.map((b) => b.toString(16)));
    });
  }
});

/**
 * The programmer's write through a 595 chain on the core: 16 shifts of the SER pattern above put 0xC6 in the far
 * chip (A8-A10 = 0b110, QH = 1 holds /OE high) and 0x31 in the near one (A0-A7), RCLK stores them at 16.5P, and /WE
 * drops for 2 us at 18.5P with 0x5A on IO0-IO7: address 0x631 gets 0x5A.
 */
describe("core: an EEPROM addressed through two cascaded 595s", () => {
  it("writes the byte at the latched address and the 595s show it", () => {
    const base = cascade(2);
    const rom: Component = { id: "rom", kind: "28c16", pins: PINS_28C16.map((id) => ({ id })), params: {} };
    const level = (bit: number) => (bit ? ["vcc", "pos"] : ["vcc", "neg"]) as [string, string];
    const circuit: SimCircuit = {
      components: [...base.components, rom, pulse("we", { v1: 5, v2: 0, td: EEPROM_POWER_ON_DELAY_S + 18.5 * P, pw: 2 * US, per: 0 })],
      wires: [
        ...base.wires,
        wire("vcc", "pos", "rom", "vcc"),
        wire("vcc", "neg", "rom", "gnd"),
        wire("vcc", "neg", "rom", "/ce"),
        wire("we", "pos", "rom", "/we"),
        wire("we", "neg", "vcc", "neg"),
        wire("u2", "qh", "rom", "/oe"),
        ...OUTPUTS.map((pin, bit) => wire("u1", pin, "rom", `a${bit}`)),
        ...OUTPUTS.slice(0, 3).map((pin, bit) => wire("u2", pin, "rom", `a${8 + bit}`)),
        ...Array.from({ length: 8 }, (_, bit) => wire(...level((0x5a >> bit) & 1), "rom", `io${bit}`)),
      ],
    };
    // The /WE pulse waits out the EEPROM's 5 ms power-on delay (EDGEIC5); the 595s hold the address latched.
    const { image, bytes } = run(circuit, EEPROM_POWER_ON_DELAY_S + 1e-3, (engine) => ({
      image: engine.takeEepromUpdates().rom,
      bytes: ["u1", "u2"].map((id) => OUTPUTS.reduce((byte, pin, bit) => byte | ((engine.digitalState[`${id}/${pin}`] ?? 0) << bit), 0)),
    }));
    expect(bytes.map((b) => b.toString(16))).toEqual(["31", "c6"]);
    expect(image, "the write completed").toBeDefined();
    expect([...image!.keys()].filter((a) => image![a] !== 0xff).map((a) => `${a.toString(16)}:${image![a]!.toString(16)}`)).toEqual(["631:5a"]);
  });
});
