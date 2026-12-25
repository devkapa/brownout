/**
 * Classic's AVR (avr8js) re-timed by the manual's cycle counts (AVRCYC3, ruling 54).
 *
 * The core times three things by the manual where avr8js does not:
 * - CBI takes 2 cycles (AVR Instruction Set Manual DS40002198A, 5.33 Table 5-33 p.54; ATmega328P datasheet 7810D,
 *   Instruction Set Summary p.281). avr8js runs it in 1. (SBI is 2 in both.)
 * - The interrupt response takes 4 cycles (7810D 6.7.1 p.15). avr8js takes 2.
 * - The instruction after SEI, and after RETI, runs before a pending interrupt is taken (DS40002198A 5.104.1 p.124;
 *   7810D 6.7 p.15). avr8js takes the interrupt at once.
 *
 * Tests that held the core to classic cycle for cycle now hold it to avr8js running the same program on those three
 * counts (`retimedAvr8`, `RetimedCPU`): avr8js's instructions and peripherals, the manual's cycles. Adding a fixed
 * offset to classic's cycles is not enough: a peripheral event is scheduled from the cycle of the write that started
 * it (a UART frame from its UDR write), so only the cycles since that write move it, and an interrupt then lands on
 * a different instruction boundary. Re-running avr8js on the manual's counts carries all of that, the SEI/RETI hold's
 * change of order included. Each run's ManualClock tallies what the manual added (CBIs, entries, holds), and the
 * content checks keep classic as shipped (`stockAvr8`) beside it.
 */
import * as avr8 from "avr8js";
import { setAvr8Module } from "../../src/sim/engine/arduino.js";

/** What the manual added to one avr8js CPU's run: the cycles, and the CBIs, entries and holds behind them. */
export class ManualClock {
  total = 0;
  cbi = 0;
  entries = 0;
  /** Cycles at which a pending interrupt waited one instruction after SEI or RETI (avr8js would take it at once). */
  readonly holds: number[] = [];
}

const SEI = 0x9478;
const RETI = 0x9518;
const isCbi = (op: number): boolean => (op & 0xff00) === 0x9800;

type Cpu = InstanceType<typeof avr8.CPU>;
const clocks = new WeakMap<object, ManualClock>();
const lastOp = new WeakMap<object, { op: number; end: number }>();

export function clockOf(cpu: object): ManualClock {
  let clock = clocks.get(cpu);
  if (!clock) {
    clock = new ManualClock();
    clocks.set(cpu, clock);
  }
  return clock;
}

function retimedInstruction(cpu: Cpu): void {
  const op = cpu.progMem[cpu.pc]!;
  avr8.avrInstruction(cpu);
  const clock = clockOf(cpu);
  if (isCbi(op)) {
    // DS40002198A 5.33 Table 5-33 p.54: CBI is 2 cycles on the AVRe; avr8js charges 1. (SBI is 2 in both; it can
    // also carry an EEPROM halt, so avr8js's spent cycles are not what is compared.)
    clock.cbi++;
    clock.total += 1;
    cpu.cycles += 1;
  }
  lastOp.set(cpu, { op, end: cpu.cycles });
}

/**
 * avr8js's CPU on the manual's interrupt timing. tick() fires the due clock event, then takes a pending interrupt if
 * SREG-I is set: the entry is charged 4 cycles (7810D 6.7.1 p.15), and right after SEI or RETI the interrupt waits one
 * instruction (I is hidden from that tick only; its clock event still fires), DS40002198A 5.104.1 p.124.
 */
class RetimedCPU extends avr8.CPU {
  override tick(): void {
    const before = this.cycles;
    const last = lastOp.get(this);
    const hold = last !== undefined && last.end === before && (last.op === SEI || last.op === RETI) && (this.data[0x5f]! & 0x80) !== 0;
    if (hold) {
      if (this.nextInterrupt >= 0) clockOf(this).holds.push(before);
      this.data[0x5f] = this.data[0x5f]! & 0x7f;
      super.tick();
      this.data[0x5f] = this.data[0x5f]! | 0x80;
      return;
    }
    super.tick();
    const spent = this.cycles - before;
    if (spent === 0) return;
    const clock = clockOf(this);
    clock.entries++;
    clock.total += 4 - spent;
    this.cycles += 4 - spent;
  }
}

/** The avr8js module with the re-timing hooks, for setAvr8Module (classic's boards then carry a ManualClock). */
export const retimedAvr8 = { ...avr8, CPU: RetimedCPU, avrInstruction: retimedInstruction };

/** One step of a bare avr8js CPU, re-timed (for traces run outside an engine). Use with a RetimedCPU. */
export function retimedStep(cpu: Cpu): void {
  retimedInstruction(cpu);
  cpu.tick();
}

export { RetimedCPU };

/** The ManualClock of classic's board `id` (its current CPU: a reset builds a new one, with a new clock). */
export function classicClock(engine: object, id: string): ManualClock {
  const mcu = (engine as { state: { arduinos: Map<string, { cpu?: object }> } }).state.arduinos.get(id);
  if (!mcu?.cpu) throw new Error(`classic has no AVR board ${id}`);
  return clockOf(mcu.cpu);
}

/** avr8js as shipped (classic's own timing), for the content checks against classic itself. */
export const stockAvr8 = avr8;

/**
 * Loads `engine` with its AVR boards on `mod` (the module is read when a board is built, at a load or a reload that
 * rebuilds it), then puts the re-timed module back as the default for the file.
 */
export function loadOn<C>(engine: { load(circuit: C): unknown }, circuit: C, mod: typeof stockAvr8 | typeof retimedAvr8): void {
  setAvr8Module(mod);
  try {
    engine.load(circuit);
  } finally {
    setAvr8Module(retimedAvr8);
  }
}
