/**
 * RESETAREF4 items 2 and 3 (release blocker 71): a UART frame cut by a reset or brown-out hold, in the bus events as in
 * the serial bytes. Datasheet: Atmel-42735B-ATmega328/P_Datasheet_Complete-11/2016.
 * - "The I/O ports of the AVR are immediately reset to their initial state when a reset source goes active" (15.1
 *   p.72), so the transmitter loses the TxD pin it overrides while enabled (24.7 p.231) mid-frame: the frame is cut
 *   before its stop bit. RESETAREF3 kept that byte from the host's serial bytes; here the bus events
 *   (`drainMcuBusEvents`, what a decoded-serial view reads) agree: no event for a byte whose frame had not ended at the
 *   hold, and the bytes whose frames ended by then still come out however late the host drains.
 * - Item 3: a byte's frame is as long as the baud rate made it when the byte went out. A frame is (UBRR + 1) x 16 x 10
 *   cycles at 8N1, U2X0 = 0 (the asynchronous normal mode's baud rate fosc / (16 (UBRR + 1)), 24.4, and a frame of a
 *   start bit, 8 data bits and a stop bit, 24.6): UBRR0 = 103 gives 16,640 cycles, UBRR0 = 0 gives 160. A byte sent at
 *   UBRR0 = 103 and held 8,000 cycles in is cut even if UBRR0 was set to 0 just after it left; held 17,000 cycles in,
 *   its frame has ended and it arrives.
 * Release with no bootloader registered: the sketch at word 0 after the Table 13-4 p.52 start-up (RESETAREF2).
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

/** reset-rc.test.ts's SERIAL_COUNT: UBRR0 = 0, TXEN0, then UDR0 = 0, 1, 2, ... whenever UDRE0 (160-cycle frames). */
const SERIAL_COUNT = [0xe000, 0x9300, 0x00c5, 0x9300, 0x00c4, 0xe008, 0x9300, 0x00c1, 0xe010, 0x9100, 0x00c0, 0xff05, 0xcffc, 0x9310, 0x00c6, 0x9513, 0xcff8];
/**
 * ldi r16,103; sts UBRR0L,r16; ldi r16,0; sts UBRR0H,r16; ldi r16,8; sts UCSR0B,r16 (TXEN0); ldi r16,0x55;
 * sts UDR0,r16 (one byte at 9600 baud); ldi r16,0; sts UBRR0L,r16 (1 Mbaud from here); rjmp .
 */
const SLOW_THEN_FAST = [0xe607, 0x9300, 0x00c4, 0xe000, 0x9300, 0x00c5, 0xe008, 0x9300, 0x00c1, 0xe505, 0x9300, 0x00c6, 0xe000, 0x9300, 0x00c4, 0xcfff];
const FAST_FRAME = 1 * 16 * 10;
const SLOW_FRAME = 104 * 16 * 10;
const START_UP_S = 66.024875e-3;
const CLOCK_HZ = 16e6;

function board(words: number[]): SimCircuit {
  const pins = cloneArduinoUnoPins().map((p) => ({ id: p.id }));
  return {
    components: [
      part("vcc", "voltage_source", ["pos", "neg"], { voltage: 5 }),
      { id: "U1", kind: "arduino_uno", pins, params: { vcc: 5, hex: intelHex(words), usb_power: 0 } } as Component,
      part("vr", "voltage_source", ["pos", "neg"], { voltage: 5 }),
    ],
    wires: [w("U1", "5v", "vcc", "pos"), w("U1", "gnd", "vcc", "neg"), w("vr", "pos", "U1", "reset"), w("vr", "neg", "vcc", "neg")],
  };
}
type Tx = { t: number; value: number; cycles: number };
const txOf = (e: CoreEngine): Tx[] =>
  (e.drainMcuBusEvents()["U1"] ?? []).filter((x) => x.bus === "uart" && (x as { dir?: string }).dir === "tx").map((x) => x as unknown as Tx);
const serialOf = (e: CoreEngine): string => e.drainSerialOutput()["U1"] ?? "";
const asText = (tx: Tx[]): string => tx.map((x) => String.fromCharCode(x.value)).join("");

beforeAll(async () => {
  await initCore();
});

describe("RESETAREF4 item 2: the bus events show no byte the chip had not finished sending at the hold", () => {
  const N = 1000;
  /** reset-rc.test.ts's `printing`: held and released once at load, so the sketch's cycle 0 is `t0`. */
  function printing(): { e: CoreEngine; t0: number } {
    const e = new CoreEngine();
    e.load(board(SERIAL_COUNT));
    e.advance(0.01);
    e.setParams([{ componentId: "vr", params: { voltage: 0 } }]);
    e.advance(0.02);
    e.drainSerialOutput();
    e.drainMcuBusEvents();
    e.setParams([{ componentId: "vr", params: { voltage: 5 } }]);
    return { e, t0: 0.02 + START_UP_S };
  }
  /** Half-way through byte N's 160-cycle frame, its start read from an identical run with no hold (reset-rc.test.ts). */
  function holdAt(t0: number): number {
    const { e } = printing();
    e.advance(t0 + 0.0101);
    const tx = txOf(e);
    expect(tx[N]!.cycles).toBe(FAST_FRAME);
    return tx[N]!.t + FAST_FRAME / 2 / CLOCK_HZ;
  }
  const expected = Array.from({ length: N }, (_, k) => String.fromCharCode(k & 0xff)).join("");
  const endedBy = (tx: Tx[], hold: number): boolean => tx.every((x) => x.t + x.cycles / CLOCK_HZ <= hold + 1e-9);

  it("RESET low mid-frame, drained while held: bytes 0..999 as bus events, none for the cut byte 1000; the serial bytes agree", () => {
    const { e, t0 } = printing();
    const hold = holdAt(t0);
    e.advance(hold);
    e.setParams([{ componentId: "vr", params: { voltage: 0 } }]);
    e.advance(hold + 1e-3);
    const tx = txOf(e);
    expect(tx.length, "UART tx events").toBe(N);
    expect(asText(tx) === expected, "0, 1, ... 999 (mod 256)").toBe(true);
    expect(endedBy(tx, hold), "every frame ended by the hold").toBe(true);
    expect(serialOf(e) === asText(tx), "serial bytes = bus events").toBe(true);
    e.setParams([{ componentId: "vr", params: { voltage: 5 } }]);
    e.advance(hold + 2e-3);
    expect(txOf(e), "nothing after the release (the sketch is in its start-up)").toHaveLength(0);
  });

  it("RESET low mid-frame, drained only after the release: the 1000 ended frames still come out, the cut one never", () => {
    const { e, t0 } = printing();
    const hold = holdAt(t0);
    e.advance(hold);
    e.setParams([{ componentId: "vr", params: { voltage: 0 } }]);
    e.advance(hold + 1e-3);
    e.setParams([{ componentId: "vr", params: { voltage: 5 } }]);
    e.advance(hold + 2e-3);
    const tx = txOf(e);
    expect(tx.length, "UART tx events").toBe(N);
    expect(asText(tx) === expected).toBe(true);
    expect(endedBy(tx, hold)).toBe(true);
    expect(serialOf(e) === asText(tx), "serial bytes = bus events").toBe(true);
  });

  it("a brown-out mid-frame (VCC to 2 V, under VBOT-): the same 1000 events, the cut one dropped", () => {
    const { e, t0 } = printing();
    const hold = holdAt(t0);
    e.advance(hold);
    e.setParams([{ componentId: "vcc", params: { voltage: 2 } }]);
    e.advance(hold + 1e-3);
    e.setParams([{ componentId: "vcc", params: { voltage: 5 } }]);
    e.advance(hold + 2e-3);
    const tx = txOf(e);
    expect(tx.length, "UART tx events").toBe(N);
    expect(asText(tx) === expected).toBe(true);
    expect(endedBy(tx, hold)).toBe(true);
    expect(serialOf(e) === asText(tx), "serial bytes = bus events").toBe(true);
  });
});

describe("RESETAREF4 item 3: a byte is judged by its own frame length, not the baud rate at the hold", () => {
  /** The byte's start and frame, from a run with no hold. */
  function slowByte(): Tx {
    const e = new CoreEngine();
    e.load(board(SLOW_THEN_FAST));
    e.advance(START_UP_S + 0.01);
    const tx = txOf(e);
    expect(tx, "one byte").toHaveLength(1);
    expect(tx[0]!.value).toBe(0x55);
    expect(tx[0]!.cycles, "16,640 cycles: 9600 baud 8N1 at UBRR0 = 103").toBe(SLOW_FRAME);
    return tx[0]!;
  }
  function heldAfter(cycles: number): { serial: string; tx: Tx[] } {
    const start = slowByte().t;
    const e = new CoreEngine();
    e.load(board(SLOW_THEN_FAST));
    const hold = start + cycles / CLOCK_HZ;
    e.advance(hold);
    e.setParams([{ componentId: "vr", params: { voltage: 0 } }]);
    e.advance(hold + 2e-3);
    const held = { serial: serialOf(e), tx: txOf(e) };
    e.setParams([{ componentId: "vr", params: { voltage: 5 } }]);
    e.advance(hold + 3e-3);
    return { serial: held.serial + serialOf(e), tx: [...held.tx, ...txOf(e)] };
  }

  it("held 8,000 cycles into the 9600-baud frame, UBRR0 set to 1 Mbaud after it left: the byte is cut (serial and bus events)", () => {
    const { serial, tx } = heldAfter(8000);
    expect(serial, "serial bytes").toBe("");
    expect(tx, "UART tx events").toHaveLength(0);
  });

  it("held 17,000 cycles in, past the frame's 16,640: the byte arrives (serial and bus events)", () => {
    const { serial, tx } = heldAfter(17000);
    expect(serial).toBe("\u0055");
    expect(tx.map((x) => x.value)).toEqual([0x55]);
  });
});
