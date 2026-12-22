import { beforeEach, describe, expect, it } from "vitest";
import { readFileSync } from "node:fs";
import { fileURLToPath } from "node:url";
import { SimEngine, type SimCircuit } from "../../../src/sim/engine/sim-engine.js";
import { setMcuFirmware, setRp2040Module } from "../../../src/sim/engine/mcu.js";
import { RP2040Mcu } from "../../../src/sim/engine/rp2040.js";

// The RP2040 latches an edge interrupt when the level at a pad changes (datasheet 2.19.3). The engine feeds every
// input its level once per step, and rp2040js latched an edge on each of those, so `Pin.irq(IRQ_RISING)` on a pin wired
// to 3V3 ran its handler once per step.

const EDGE_HIGH = 8;
const EDGE_LOW = 4;
const LEVEL_HIGH = 2;
const LEVEL_LOW = 1;

const IO_BANK0 = 0x40014000;
const PADS_BANK0 = 0x4001c000;
const PAD_IE = 0x40;
const PAD_PULL_DOWN = 0x04;
const GPIO3_CTRL = IO_BANK0 + 3 * 8 + 4;
const FUNCTION_SIO = 5;
const SIO_OUT_SET = 0xd0000014;
const SIO_OUT_CLR = 0xd0000018;
const SIO_OE_SET = 0xd0000024;
const SIO_OE_CLR = 0xd0000028;
const IO_IRQ = 1 << 13;

describe("RP2040Mcu: what a pin's level latches", () => {
  let mcu: RP2040Mcu;
  let chip: { writeUint32(address: number, value: number): void; readUint32(address: number): number; core: { pendingInterrupts: number } };
  /** GP3's four INTR bits. */
  const status = () => (chip.readUint32(IO_BANK0 + 0xf0) >>> 12) & 0xf;
  const acknowledge = () => chip.writeUint32(IO_BANK0 + 0xf0, (EDGE_HIGH | EDGE_LOW) << 12);
  const enable = (events: number) => chip.writeUint32(IO_BANK0 + 0x100, events << 12);
  const inputBuffer = (on: boolean) => chip.writeUint32(PADS_BANK0 + 4 + 3 * 4, (on ? PAD_IE : 0) | PAD_PULL_DOWN);
  const pending = () => (chip.core.pendingInterrupts & IO_IRQ) !== 0;

  beforeEach(() => {
    mcu = new RP2040Mcu();
    chip = (mcu as unknown as { rp2040: typeof chip }).rp2040;
    inputBuffer(true);
    acknowledge();
  });

  it("latches one edge for each change, and none for a repeat", () => {
    for (const [level, edge, held] of [[1, EDGE_HIGH, LEVEL_HIGH], [0, EDGE_LOW, LEVEL_LOW], [1, EDGE_HIGH, LEVEL_HIGH]] as const) {
      mcu.setInputBit("gp3", level);
      expect(status()).toBe(edge | held);
      mcu.setInputBit("gp3", level);
      expect(status()).toBe(edge | held); // an edge stays until it is acknowledged
      acknowledge();
      mcu.setInputBit("gp3", level);
      expect(status()).toBe(held);
    }
  });

  it("raises the interrupt line once for one edge", () => {
    enable(EDGE_HIGH | EDGE_LOW);
    mcu.setInputBit("gp3", 0);
    expect(pending()).toBe(false);
    mcu.setInputBit("gp3", 1);
    expect(pending()).toBe(true);
    acknowledge();
    expect(pending()).toBe(false);
    mcu.setInputBit("gp3", 1);
    expect(pending()).toBe(false);
  });

  it("holds a level interrupt for as long as the level lasts", () => {
    enable(LEVEL_LOW);
    expect(pending()).toBe(true); // a pin nothing has fed is low
    mcu.setInputBit("gp3", 0);
    acknowledge(); // a level cannot be acknowledged
    expect(pending()).toBe(true);
    mcu.setInputBit("gp3", 1);
    expect(pending()).toBe(false);
    enable(LEVEL_HIGH);
    expect(pending()).toBe(true);
    mcu.setInputBit("gp3", 1);
    expect(pending()).toBe(true);
    mcu.setInputBit("gp3", 0);
    expect(pending()).toBe(false);
  });

  it("reports low, with no edge, before and after a first low sample, and again after a reset", () => {
    for (let run = 0; run < 2; run++) {
      const fresh = (mcu as unknown as { rp2040: typeof chip }).rp2040;
      const bits = () => (fresh.readUint32(IO_BANK0 + 0xf0) >>> 16) & 0xf; // GP4, untouched so far
      expect(bits()).toBe(LEVEL_LOW);
      mcu.setInputBit("gp4", 0);
      expect(bits()).toBe(LEVEL_LOW);
      mcu.setInputBit("gp4", 1);
      mcu.reset();
    }
  });

  it("sees the pad through its input buffer: turning that on or off is an edge only on a high pad", () => {
    inputBuffer(false);
    inputBuffer(true);
    expect(status()).toBe(LEVEL_LOW);
    inputBuffer(false);
    mcu.setInputBit("gp3", 1);
    expect(status()).toBe(LEVEL_LOW);
    inputBuffer(true);
    expect(status()).toBe(EDGE_HIGH | LEVEL_HIGH);
    acknowledge();
    inputBuffer(false);
    expect(status()).toBe(EDGE_LOW | LEVEL_LOW);
  });

  it("sees the level the pin itself drives, and the edge as the line goes back up", () => {
    chip.writeUint32(GPIO3_CTRL, FUNCTION_SIO);
    mcu.setInputBit("gp3", 1);
    acknowledge();
    chip.writeUint32(SIO_OUT_CLR, 1 << 3);
    chip.writeUint32(SIO_OE_SET, 1 << 3);
    expect(status()).toBe(EDGE_LOW | LEVEL_LOW);
    acknowledge();
    chip.writeUint32(SIO_OE_CLR, 1 << 3);
    mcu.setInputBit("gp3", 1);
    expect(status()).toBe(EDGE_HIGH | LEVEL_HIGH);
    acknowledge();
    chip.writeUint32(SIO_OUT_SET, 1 << 3);
    chip.writeUint32(SIO_OE_SET, 1 << 3);
    expect(status()).toBe(LEVEL_HIGH); // driven to the level it already had
  });
});

const UF2 = new Uint8Array(
  readFileSync(fileURLToPath(new URL("../../fixtures/firmware/pico-micropython.uf2", import.meta.url))),
);
setMcuFirmware("raspberry_pi_pico", UF2);
setRp2040Module(RP2040Mcu);

const RISING = "Pin.IRQ_RISING";
const FALLING = "Pin.IRQ_FALLING";
const BOTH = `${RISING} | ${FALLING}`;

type SimComponent = SimCircuit["components"][number];

/** Runs a program on a Pico until it prints `=<result>;`, and returns the result. */
function result(h: number, program: string, wires: ReadonlyArray<readonly [string, string]>, parts: SimComponent[] = []): string {
  const script = `from machine import Pin\nimport time\n${program}`.replace(/\n/g, "\r\n");
  const circuit: SimCircuit = {
    components: [
      {
        id: "pico",
        kind: "raspberry_pi_pico",
        pins: ["gp2", "gp3", "gp4", "3v3", "gnd"].map((id) => ({ id })),
        params: { vcc: 3.3, usb_power: 1, script },
      },
      ...parts,
    ],
    wires: wires.map(([from, to]) => {
      const [from_component, from_pin] = from.split(".") as [string, string];
      const [to_component, to_pin] = to.split(".") as [string, string];
      return { from_component, from_pin, to_component, to_pin };
    }),
  };
  const engine = new SimEngine();
  engine.load(circuit);
  const mcu = (engine as unknown as { state: { arduinos: Map<string, { _serialOut: string }> } }).state.arduinos.get("pico")!;
  for (let t = 0; t < 0.4; t += h) {
    engine.step(h);
    const printed = /=([^;'%]*);/.exec(mcu._serialOut);
    if (printed) return printed[1]!;
  }
  throw new Error(`no result: ${mcu._serialOut}`);
}

/** Counts GP3's interrupts while `body` runs. */
const counting = (events: string, body = "time.sleep_ms(20)", pin = "Pin(3, Pin.IN)") => `
n = 0
def seen(p):
    global n
    n += 1
o = Pin(2, Pin.OUT, value=0)
time.sleep_ms(3)
p = ${pin}
p.irq(seen, ${events}, hard=True)
${body}
print('=%d;' % n)
`;

const resistor = (id: string, resistance: number): SimComponent =>
  ({ id, kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance } });

describe.each([1e-3, 1e-4])("Pin.irq on a wired Pico, stepping %s s (real MicroPython)", (h) => {
  it.each([
    ["3v3", RISING],
    ["3v3", FALLING],
    ["gnd", RISING],
    ["gnd", FALLING],
  ])("never fires on a pin held at %s: %s", (rail, events) => {
    expect(result(h, counting(events), [[`pico.${rail}`, "pico.gp3"]])).toBe("0");
  }, 30_000);

  it.each([
    [RISING, "5"],
    [FALLING, "5"],
    [BOTH, "10"],
  ])("fires once for each edge of five pulses: %s", (events, count) => {
    const pulses = "for i in range(5):\n    o.value(1)\n    time.sleep_ms(3)\n    o.value(0)\n    time.sleep_ms(3)";
    const wires = [["pico.gp2", "r.a"], ["r.b", "pico.gp3"]] as const;
    expect(result(h, counting(events, pulses), wires, [resistor("r", 1000)])).toBe(count);
  }, 30_000);

  it("does not take a pull-up it has just turned on for an edge", () => {
    const wires = [["pico.gp3", "r.a"]] as const;
    expect(result(h, counting(BOTH, undefined, "Pin(3, Pin.IN, Pin.PULL_UP)"), wires, [resistor("r", 1000)])).toBe("0");
  }, 30_000);

  it("reads back the level a pin drives", () => {
    const program = "o = Pin(3, Pin.OUT)\no.value(1)\na = o.value()\no.value(0)\nprint('=%d%d;' % (a, o.value()))\n";
    expect(result(h, program, [["pico.gp3", "r.a"], ["r.b", "pico.gnd"]], [resistor("r", 1000)])).toBe("10");
  }, 30_000);

  it("reads a pulled-up line low while it pulls it and high as soon as it lets go", () => {
    const program = `
p = Pin(3, Pin.OPEN_DRAIN, value=1)
seen = ''
for i in range(4):
    p.value(0)
    seen += str(p.value())
    p.value(1)
    seen += str(p.value())
print('=%s;' % seen)
`;
    expect(result(h, program, [["pico.gp3", "r.a"], ["r.b", "pico.3v3"]], [resistor("r", 1000)])).toBe("01010101");
  }, 30_000);

  it("fires for both edges of a line it pulls low and lets go itself", () => {
    const pulses = "for i in range(5):\n    p.value(0)\n    time.sleep_ms(3)\n    p.value(1)\n    time.sleep_ms(3)";
    const wires = [["pico.gp3", "r.a"], ["r.b", "pico.3v3"]] as const;
    expect(result(h, counting(BOTH, pulses, "Pin(3, Pin.OPEN_DRAIN, value=1)"), wires, [resistor("r", 1000)])).toBe("10");
  }, 30_000);

  it("fires once for each edge of a line that charges through a resistor", () => {
    const toggles = "for i in range(40):\n    o.value(not i & 1)\n    time.sleep_us(4000 + 79 * i)";
    const wires = [["pico.gp2", "r.a"], ["r.b", "pico.gp3"], ["pico.gp3", "c.a"], ["c.b", "pico.gnd"]] as const;
    const cap: SimComponent = { id: "c", kind: "capacitor", pins: [{ id: "a" }, { id: "b" }], params: { capacitance: 50e-9 } };
    expect(result(h, counting(BOTH, toggles), wires, [resistor("r", 10_000), cap])).toBe("40");
  }, 30_000);

  it.each([
    ["and does not read", ""],
    ["and reads", "    p.value()\n"],
  ])("fires once for each rise of a flip-flop it clocks %s", (_, read) => {
    const pins = ["clr1_n", "d1", "clk1", "pre1_n", "q1", "q1_n", "gnd", "q2_n", "q2", "pre2_n", "clk2", "d2", "clr2_n", "vcc"];
    const flipFlop: SimComponent = { id: "f", kind: "74hc74", pins: pins.map((id) => ({ id })), params: {} };
    const wires: Array<readonly [string, string]> = [
      ["pico.gp2", "f.clk1"], ["f.q1", "pico.gp3"], ["f.q1_n", "f.d1"],
      ...["vcc", "clr1_n", "pre1_n", "clr2_n", "pre2_n"].map((pin) => ["pico.3v3", `f.${pin}`] as const),
      ...["gnd", "clk2", "d2"].map((pin) => ["pico.gnd", `f.${pin}`] as const),
    ];
    const clocks = `for i in range(60):\n    o.value(1)\n    o.value(0)\n${read}    time.sleep_us(1300)`;
    expect(result(h, counting(RISING, clocks), wires, [flipFlop])).toBe("30");
  }, 30_000);

  it("reads the rail a pin is wired to as soon as it stops driving against it", () => {
    const program = "p = Pin(3, Pin.OUT, value=1)\np = Pin(3, Pin.IN)\na = p.value()\nprint('=%d;' % a)\n";
    expect(result(h, program, [["pico.gp3", "pico.gnd"]])).toBe("0");
  }, 30_000);

  const WAIT = `
import rp2
@rp2.asm_pio()
def waits():
    wait(1, gpio, 3)
sm = rp2.StateMachine(0, waits)
`;

  it("goes on past a PIO program waiting for the pin", () => {
    const program = `${WAIT}
o = Pin(2, Pin.OUT, value=0)
p = Pin(3, Pin.IN)
sm.active(1)
o.value(1)
a = p.value()
o.value(0)
print('=%d%d;' % (a, p.value()))
`;
    expect(result(h, program, [["pico.gp2", "r.a"], ["r.b", "pico.gp3"]], [resistor("r", 1000)])).toBe("10");
  }, 30_000);

  it("keeps the edge that comes as the input buffer is turned on, with a PIO program waiting for the pin", () => {
    const pad = "0x4001C010"; // PADS_BANK0 GPIO3
    const body = `${WAIT}
from machine import mem32
sm.active(1)
mem32[${pad}] &= ~0x40
o.value(1)
mem32[${pad}] |= 0x40
time.sleep_ms(5)`;
    expect(result(h, counting(BOTH, body), [["pico.gp2", "r.a"], ["r.b", "pico.gp3"]], [resistor("r", 1000)])).toBe("1");
  }, 30_000);

  describe("on the output of a 74HC165 it clocks", () => {
    // D7..D0 hold 10101010: Q7 starts high and changes with each of the first seven clocks on GP2. GP4 is /PL.
    const register: SimComponent = {
      id: "u",
      kind: "74hc165",
      pins: ["/pl", "cp", "d4", "d5", "d6", "d7", "/q7", "gnd", "ds", "d0", "d1", "d2", "d3", "q7", "cp_inh", "vcc"].map((id) => ({ id })),
      params: {},
    };
    const wires: Array<readonly [string, string]> = [
      ["pico.gp4", "u./pl"], ["pico.gp2", "u.cp"], ["u.q7", "pico.gp3"], ["pico.3v3", "u.vcc"],
      ...["gnd", "cp_inh", "ds", "d0", "d2", "d4", "d6"].map((pin) => ["pico.gnd", `u.${pin}`] as const),
      ...["d1", "d3", "d5", "d7"].map((pin) => ["pico.3v3", `u.${pin}`] as const),
    ];
    const load = "load = Pin(4, Pin.OUT, value=0)\ntime.sleep_ms(3)\nload.value(1)\ntime.sleep_ms(3)\n";
    const clocks = "for i in range(7):\n    o.value(1)\n    o.value(0)\n    time.sleep_ms(3)";

    it.each([[BOTH, "7"], [RISING, "3"], [FALLING, "4"]])("fires once for each change: %s", (events, count) => {
      expect(result(h, load + counting(events, clocks), wires, [register])).toBe(count);
    }, 30_000);

    it("goes on past a PIO program waiting for it", () => {
      const program = `${load}${WAIT}
o = Pin(2, Pin.OUT, value=0)
p = Pin(3, Pin.IN)
o.value(1)
o.value(0)
a = p.value()
sm.active(1)
o.value(1)
o.value(0)
print('=%d%d;' % (a, p.value()))
`;
      expect(result(h, program, wires, [register])).toBe("01");
    }, 30_000);
  });
});
