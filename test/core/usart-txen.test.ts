/**
 * The USART's transmitter sends only while it is on. References (the ATmega328P's USART chapter, Atmel-42735B, in the
 * wording Microchip's megaAVR data sheets share):
 * - UCSRnB.TXEN: writing it to one enables the transmitter; writing it to zero "will not become effective until ongoing
 *   and pending transmissions are completed".
 * - UDRn: "When data is written to the transmit buffer, and the Transmitter is enabled, the Transmitter will load the
 *   data into the Transmit Shift Register when the Shift Register is empty." A byte written with TXEN clear stays in
 *   the buffer (UDRE clear); that it goes out once TXEN is set is this model's reading, the data sheet does not say.
 *
 * A board with no sketch is where it showed: the CPU runs through erased flash into the bootloader, which starts the
 * absent sketch again, and each round leaves a return address on the stack. After some seconds the stack reaches the
 * registers and a return lands in the bootloader's send routine, which writes 0x00 to UDR0 for good, with TXEN0 clear.
 * The host was handed every one of those bytes.
 */
import { beforeAll, describe, expect, it } from "vitest";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { cloneArduinoUnoPins } from "../../src/circuit/arduino.js";
import { setMcuBootloader } from "../../src/sim/engine/mcu.js";
import { SimEngine, type SimCircuit } from "../../src/sim/engine/sim-engine.js";
import "../setup/register-mcu-modules.js";
import { AVR_BOOTLOADER_IMAGE, needsImage } from "../setup/avr-bootloader-image.js";

type Kind = "arduino_uno" | "arduino_nano";
const KINDS: Kind[] = ["arduino_uno", "arduino_nano"];

function intelHex(words: number[]): string {
  const bytes = words.flatMap((word) => [word & 0xff, (word >> 8) & 0xff]);
  const lines: string[] = [];
  for (let i = 0; i < bytes.length; i += 16) {
    const data = bytes.slice(i, i + 16);
    const record = [data.length, (i >> 8) & 0xff, i & 0xff, 0x00, ...data];
    const checksum = -record.reduce((sum, b) => sum + b, 0) & 0xff;
    lines.push(":" + [...record, checksum].map((b) => b.toString(16).toUpperCase().padStart(2, "0")).join(""));
  }
  return [...lines, ":00000001FF"].join("\n");
}

function board(kind: Kind, hex: string): SimCircuit {
  const pins = cloneArduinoUnoPins().map((p) => ({ id: p.id }));
  if (kind === "arduino_nano") pins.push({ id: "a6" }, { id: "a7" });
  return { components: [{ id: "U1", kind, pins, params: { vcc: 5, hex, usb_power: 1 } }], wires: [] };
}

const UCSR0A = 0xc0;
const UCSR0B = 0xc1;
const UDR0 = 0xc6;
const PORTB = 0x25;
const TXEN = 0x08;
/** One frame at UBRR 0: 10 bits of 16 cycles. */
const FRAME = 160;

/** ldi r16,value; sts address,r16: 3 cycles. */
const put = (address: number, value: number): number[] => [0xe000 | ((value & 0xf0) << 4) | (value & 0x0f), 0x9300, address];
/** ldi r17,n; dec r17; brne .-4: 3n cycles. */
const wait = (n: number): number[] => [0xe010 | ((n & 0xf0) << 4) | (n & 0x0f), 0x951a, 0xf7f1];
/** lds r16,UCSR0A; sts PORTB,r16: what the program reads of the flags. */
const showFlags = [0x9100, UCSR0A, 0x9300, PORTB];
const STOP = [0xcfff];
const UDRE = 0x20;

interface Run {
  text: string;
  /** Each sent frame's first cycle, from the sketch's first instruction. */
  starts: number[];
  portb: number;
}
function run(engine: "core" | "classic", program: number[]): Run {
  setMcuBootloader("arduino_uno", null);
  const e = engine === "core" ? new CoreEngine() : new SimEngine();
  e.load(board("arduino_uno", intelHex(program)));
  if (e instanceof CoreEngine) e.advance(0.08);
  else for (let i = 0; i < 80; i++) e.step(1e-3);
  const events = (e.drainMcuBusEvents().U1 ?? []).filter((x) => x.bus === "uart");
  return { text: e.drainSerialOutput().U1 ?? "", starts: events.map((x) => x.cycle), portb: e.readMcuData("U1", PORTB, 1)![0]! };
}

beforeAll(async () => {
  await initCore();
});

describe.each(["core", "classic"] as const)("USART0's transmitter on %s", (engine) => {
  it("sends nothing while TXEN0 is clear, and the byte waits in UDR0 (UDRE0 clear)", () => {
    const r = run(engine, [...put(UDR0, 0x41), ...wait(200), ...showFlags, ...STOP]);
    expect(r.text).toBe("");
    expect(r.starts).toEqual([]);
    expect(r.portb & UDRE).toBe(0);
  });

  it("sends the waiting byte once TXEN0 is set, and ignores a second written before it", () => {
    const early = [...put(UDR0, 0x41), ...put(UDR0, 0x42), ...wait(100)];
    const r = run(engine, [...early, ...put(UCSR0B, TXEN), ...wait(200), ...showFlags, ...STOP]);
    expect(r.text).toBe("A");
    expect(r.starts[0]).toBeGreaterThan(300);
    expect(r.portb & UDRE).toBe(UDRE);
  });

  it("finishes the frame going out and the byte waiting behind it when TXEN0 is cleared, then stops", () => {
    const pair = [...put(UCSR0B, TXEN), ...put(UDR0, 0x41), ...put(UDR0, 0x42), ...put(UCSR0B, 0)];
    const r = run(engine, [...pair, ...wait(200), ...put(UDR0, 0x43), ...STOP]);
    expect(r.text).toBe("AB");
    expect(r.starts[1]! - r.starts[0]!).toBe(FRAME);
  });

  it("sends a byte written after TXEN0 is cleared while a frame is still going out", () => {
    const r = run(engine, [...put(UCSR0B, TXEN), ...put(UDR0, 0x41), ...put(UCSR0B, 0), ...put(UDR0, 0x42), ...wait(200), ...put(UDR0, 0x43), ...STOP]);
    expect(r.text).toBe("AB");
    expect(r.starts[1]! - r.starts[0]!).toBe(FRAME);
  });
});

it("the core and classic send the same frames at the same cycles across TXEN0 changes", () => {
  const early = [...put(UDR0, 0x41), ...wait(50), ...put(UCSR0B, TXEN), ...put(UDR0, 0x42), ...put(UCSR0B, 0), ...wait(200)];
  const program = [...early, ...put(UDR0, 0x43), ...wait(20), ...put(UCSR0B, TXEN), ...wait(200), ...put(UDR0, 0x44), ...wait(200), ...showFlags, ...STOP];
  const core = run("core", program);
  expect(core.text).toBe("ABCD");
  expect(core).toEqual(run("classic", program));
});

describe("a board with no sketch sends nothing on its serial port", () => {
  for (const kind of KINDS) {
    for (const reset of [undefined, "button", "upload"] as const) {
      it.skipIf(!AVR_BOOTLOADER_IMAGE)(needsImage(`${kind}, 10 s${reset ? ` with a ${reset} reset at 1 s` : ""}`), () => {
        setMcuBootloader(kind, AVR_BOOTLOADER_IMAGE);
        const e = new CoreEngine();
        e.load(board(kind, ""));
        e.advance(1);
        if (reset) e.resetArduino("U1", reset);
        for (let t = 2; t <= 10; t++) e.advance(t);
        expect([...(e.drainSerialOutput().U1 ?? "")].length).toBe(0);
      });
    }
  }
});
