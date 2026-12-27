/**
 * RESETAREF3 (release blocker 71): RESET's threshold, the instant an RC on RESET crosses it, and the serial bytes a
 * reset cuts off. Datasheet: Atmel-42735B-ATmega328/P_Datasheet_Complete-11/2016.
 * - Threshold (item 3): the RESET input's typical thresholds at 25 C, read off Figure 34-28 (VIH, read as '1') and
 *   Figure 34-29 (VIL, read as '0'), p.418: at VCC = 5.0 V, VIL 2.12 V and VIH 2.20 V (+-0.02 V), the 0.08 V between
 *   them Figure 34-30's hysteresis at 5 V. A falling RESET holds the chip below VIL; a held one is released above VIH.
 * - Crossing instant (item 1): RESET is watched as the board's input pins are, so an RC on RESET holds and releases
 *   the chip at the closed-form instant its exponential crosses VIL / VIH (within the 5 us edge bound), not at the
 *   board's next stop. RESET's own pull-up is 5 V over 108 uA (Figure 34-20 p.414, as core/src/devices/ics.rs).
 * - Serial (item 2): "The I/O ports of the AVR are immediately reset to their initial state when a reset source goes
 *   active" (15.1 p.72), so the transmitter loses the TxD pin it overrides while enabled (24.7 p.231) mid-frame: the
 *   frame on the wire is cut, its stop bit never sent. A byte reaches the host only if its frame ended at or before
 *   the hold; bytes the chip ran ahead to past the hold were never sent. Bytes sent before the hold still reach the
 *   host however late it drains, the release's new machine notwithstanding. The same for a brown-out hold.
 * Release with no bootloader registered: the sketch at word 0 after the Table 13-4 start-up (RESETAREF2).
 */
import { beforeAll, describe, expect, it } from "vitest";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { cloneArduinoUnoPins } from "../../src/circuit/arduino.js";
import "../setup/register-mcu-modules.js";

type Component = SimCircuit["components"][number];
const part = (id: string, kind: string, pins: string[], params: Record<string, number | string> = {}): Component => ({ id, kind, pins: pins.map((p) => ({ id: p })), params });
const w = (a: string, ap: string, b: string, bp: string): SimCircuit["wires"][number] => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });

function intelHex(words: number[]): string {
  const bytes = words.flatMap((word) => [word & 0xff, (word >> 8) & 0xff]);
  const lines: string[] = [];
  for (let at = 0; at < bytes.length; at += 16) {
    const data = bytes.slice(at, at + 16);
    const record = [data.length, (at >> 8) & 0xff, at & 0xff, 0x00, ...data];
    const checksum = -record.reduce((sum, b) => sum + b, 0) & 0xff;
    lines.push(":" + [...record, checksum].map((b) => b.toString(16).toUpperCase().padStart(2, "0")).join(""));
  }
  lines.push(":00000001FF");
  return lines.join("\n");
}

/** sbi DDRB,4; sbi PORTB,4; rjmp . : D12 high from the sketch's first instructions. */
const D12_HIGH = [0x9a24, 0x9a2c, 0xcfff];
/**
 * UBRR0 = 0, UCSR0B = TXEN0 (1 Mbaud at 16 MHz, 8N1: 160 cycles a frame), then UDR0 = n, n + 1, ... whenever UDRE0:
 * ldi r16,0; sts 0xC5,r16; sts 0xC4,r16; ldi r16,8; sts 0xC1,r16; ldi r17,0;
 * l: lds r16,0xC0; sbrs r16,5; rjmp l; sts 0xC6,r17; inc r17; rjmp l
 */
const SERIAL_COUNT = [0xe000, 0x9300, 0x00c5, 0x9300, 0x00c4, 0xe008, 0x9300, 0x00c1, 0xe010, 0x9100, 0x00c0, 0xff05, 0xcffc, 0x9310, 0x00c6, 0x9513, 0xcff8];
const FRAME_CYCLES = 160;
const START_UP_S = 66.024875e-3;
const CLOCK_HZ = 16e6;
/** Figure 34-28 / 34-29 at VCC = 5.0 V (25 C). */
const VIL_5V = 2.12;
const VIH_5V = 2.2;
const RESET_PULLUP_OHMS = 5 / 108e-6;
const EDGE_S = 5e-6;

function board(words: number[], extra: Component[], wires: SimCircuit["wires"]): SimCircuit {
  const pins = cloneArduinoUnoPins().map((p) => ({ id: p.id }));
  return {
    components: [part("vcc", "voltage_source", ["pos", "neg"], { voltage: 5 }), { id: "U1", kind: "arduino_uno", pins, params: { vcc: 5, hex: intelHex(words), usb_power: 0 } } as Component, ...extra],
    wires: [w("U1", "5v", "vcc", "pos"), w("U1", "gnd", "vcc", "neg"), ...wires],
  };
}
const load = (extra: Component[]): Component[] => [part("rd", "resistor", ["a", "b"], { resistance: 10000 }), ...extra];
const d12Load: SimCircuit["wires"] = [w("rd", "a", "U1", "d12"), w("rd", "b", "vcc", "neg")];
const loadI = (e: CoreEngine): number => Math.abs(e.getElementI()["rd"] ?? 0);
/** D12 driven high into 10 kohm: well over 0.4 mA; tri-stated, nothing. */
const DRIVEN_A = 0.4e-3;

beforeAll(async () => {
  await initCore();
});

describe("RESETAREF3 item 3: RESET reads through its typical thresholds (Figures 34-28/29)", () => {
  /** RESET driven by `vr` at `v0` from the load; D12_HIGH with its 10 kohm load. */
  function at(v0: number): CoreEngine {
    const e = new CoreEngine();
    e.load(board(D12_HIGH, load([part("vr", "voltage_source", ["pos", "neg"], { voltage: v0 })]), [w("vr", "pos", "U1", "reset"), w("vr", "neg", "vcc", "neg"), ...d12Load]));
    return e;
  }

  it("2.5 V on RESET (above VIH 2.20 V, below the old 0.6 VCC = 3.0 V) runs the sketch; 2.05 V (below VIL) holds it", () => {
    const run = at(2.5);
    run.advance(START_UP_S + 4e-3);
    expect(loadI(run), "2.5 V: running").toBeGreaterThan(DRIVEN_A);
    const held = at(2.05);
    held.advance(START_UP_S + 4e-3);
    expect(loadI(held), "2.05 V: held").toBeLessThan(1e-9);
  });

  it("2.16 V, inside the hysteresis: a running chip runs on, a held one stays held; past VIH / under VIL it changes", () => {
    const run = at(5);
    run.advance(0.1);
    expect(loadI(run)).toBeGreaterThan(DRIVEN_A);
    expect(run.setParams([{ componentId: "vr", params: { voltage: 2.16 } }])).toBe(true);
    run.advance(0.12);
    expect(loadI(run), "falling to 2.16 V: not under VIL, runs on").toBeGreaterThan(DRIVEN_A);
    expect(run.setParams([{ componentId: "vr", params: { voltage: VIL_5V - 0.02 } }])).toBe(true);
    run.advance(0.13);
    expect(loadI(run), "under VIL: held").toBeLessThan(1e-9);
    expect(run.setParams([{ componentId: "vr", params: { voltage: 2.16 } }])).toBe(true);
    run.advance(0.14 + START_UP_S);
    expect(loadI(run), "rising to 2.16 V: not past VIH, still held").toBeLessThan(1e-9);
    expect(run.setParams([{ componentId: "vr", params: { voltage: VIH_5V + 0.02 } }])).toBe(true);
    run.advance(0.14 + 2 * START_UP_S + 1e-3);
    expect(loadI(run), "past VIH: released, the sketch after the start-up").toBeGreaterThan(DRIVEN_A);
  });
});

describe("RESETAREF3 item 1: an RC on RESET holds and releases the chip at its crossing instant", () => {
  // `vb` (the button side) through 10 kohm to RESET, 100 nF from RESET to GND, RESET's own pull-up to 5 V.
  const R = 10e3;
  const C = 100e-9;
  const rth = (R * RESET_PULLUP_OHMS) / (R + RESET_PULLUP_OHMS);
  const tau = rth * C;
  /** vb = 0: RESET settles at the divider's 5 V x R / (R + Rpull). */
  const vLow = (5 * R) / (R + RESET_PULLUP_OHMS);
  const PRESS_S = 0.1;
  const fallCross = PRESS_S + tau * Math.log((5 - vLow) / (VIL_5V - vLow));
  const RELEASE_S = 0.11; // 12 tau after the press: RESET within 1e-5 of vLow
  const riseCross = RELEASE_S + tau * Math.log((5 - vLow) / (5 - VIH_5V));
  const firstD12 = riseCross + START_UP_S + 2 / CLOCK_HZ;

  it("hold at the falling VIL crossing and release at the rising VIH crossing, each within 5 us of the closed form", () => {
    const e = new CoreEngine();
    e.load(
      board(D12_HIGH, load([part("vb", "voltage_source", ["pos", "neg"], { voltage: 5 }), part("rr", "resistor", ["a", "b"], { resistance: R }), part("cr", "capacitor", ["a", "b"], { capacitance: C })]), [
        w("vb", "neg", "vcc", "neg"),
        w("rr", "a", "vb", "pos"),
        w("rr", "b", "U1", "reset"),
        w("cr", "a", "U1", "reset"),
        w("cr", "b", "vcc", "neg"),
        ...d12Load,
      ]),
    );
    e.advance(PRESS_S);
    expect(loadI(e)).toBeGreaterThan(DRIVEN_A);
    expect(e.setParams([{ componentId: "vb", params: { voltage: 0 } }])).toBe(true);
    e.advance(fallCross - EDGE_S);
    expect(loadI(e), "before the VIL crossing: running").toBeGreaterThan(DRIVEN_A);
    e.advance(fallCross + EDGE_S);
    expect(loadI(e), "after the VIL crossing: held").toBeLessThan(1e-9);
    e.advance(RELEASE_S);
    expect(e.setParams([{ componentId: "vb", params: { voltage: 5 } }])).toBe(true);
    e.advance(firstD12 - EDGE_S);
    expect(loadI(e), "start-up from the VIH crossing not over").toBeLessThan(1e-9);
    e.advance(firstD12 + EDGE_S);
    expect(loadI(e), "the sketch, a start-up after the VIH crossing").toBeGreaterThan(DRIVEN_A);
  });
});

describe("RESETAREF3 item 2: no byte the chip had not finished sending at the hold reaches the host", () => {
  /** SERIAL_COUNT with RESET on `vr`; held and released once, so the sketch's cycle 0 is `t0`. */
  function printing(): { e: CoreEngine; t0: number } {
    const e = new CoreEngine();
    e.load(board(SERIAL_COUNT, [part("vr", "voltage_source", ["pos", "neg"], { voltage: 5 })], [w("vr", "pos", "U1", "reset"), w("vr", "neg", "vcc", "neg")]));
    e.advance(0.01);
    e.setParams([{ componentId: "vr", params: { voltage: 0 } }]);
    e.advance(0.02);
    e.drainSerialOutput();
    e.setParams([{ componentId: "vr", params: { voltage: 5 } }]);
    return { e, t0: 0.02 + START_UP_S };
  }
  /**
   * The hold instant: half-way through byte 1000's frame, its start taken from an identical run with no reset (the
   * board's UART traffic, `drainMcuBusEvents`, each byte's start `t` and its frame `cycles`: 160, 8N1 at UBRR0 = 0).
   * The sketch's polling makes the gaps 160-166 cycles, so the start is read, not counted. Bytes 0..999 have ended
   * by then; byte 1000 is cut.
   */
  const N = 1000;
  const holdAt = (t0: number): number => {
    const { e } = printing();
    e.advance(t0 + 0.0101);
    const tx = (e.drainMcuBusEvents()["U1"] ?? []).filter((x) => x.bus === "uart");
    const cut = tx[N] as unknown as { t: number; cycles: number };
    const last = tx[N - 1] as unknown as { t: number; cycles: number };
    expect(cut.cycles).toBe(FRAME_CYCLES);
    expect(last.t + FRAME_CYCLES / CLOCK_HZ).toBeLessThan(cut.t + FRAME_CYCLES / 2 / CLOCK_HZ);
    return cut.t + FRAME_CYCLES / 2 / CLOCK_HZ;
  };
  const expected = Array.from({ length: N }, (_, k) => String.fromCharCode(k & 0xff)).join("");
  const drained = (e: CoreEngine): string => e.drainSerialOutput()["U1"] ?? "";

  it("RESET low mid-frame, drained while held: exactly the bytes whose frames ended by then; none after the release", () => {
    const { e, t0 } = printing();
    const hold = holdAt(t0);
    e.advance(hold);
    e.setParams([{ componentId: "vr", params: { voltage: 0 } }]);
    e.advance(hold + 1e-3);
    const out = drained(e);
    expect(out.length, "bytes delivered").toBe(N);
    expect(out === expected, "0, 1, ... 999 (mod 256)").toBe(true);
    e.setParams([{ componentId: "vr", params: { voltage: 5 } }]);
    e.advance(hold + 2e-3);
    expect(drained(e), "nothing past the hold, after the release").toBe("");
  });

  it("RESET low mid-frame, drained only after the release: the bytes sent before the hold still arrive", () => {
    const { e, t0 } = printing();
    const hold = holdAt(t0);
    e.advance(hold);
    e.setParams([{ componentId: "vr", params: { voltage: 0 } }]);
    e.advance(hold + 1e-3);
    e.setParams([{ componentId: "vr", params: { voltage: 5 } }]);
    e.advance(hold + 2e-3);
    const out = drained(e);
    expect(out.length, "bytes delivered").toBe(N);
    expect(out === expected, "0, 1, ... 999 (mod 256)").toBe(true);
  });

  it("a brown-out mid-frame (VCC to 2 V, under VBOT-): the same bytes, the cut one dropped", () => {
    const { e, t0 } = printing();
    const hold = holdAt(t0);
    e.advance(hold);
    e.setParams([{ componentId: "vcc", params: { voltage: 2 } }]);
    e.advance(hold + 1e-3);
    e.setParams([{ componentId: "vcc", params: { voltage: 5 } }]);
    e.advance(hold + 2e-3);
    const out = drained(e);
    expect(out.length, "bytes delivered").toBe(N);
    expect(out === expected, "0, 1, ... 999 (mod 256)").toBe(true);
  });
});
