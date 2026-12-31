/**
 * Classic beside a core that models the NE555's CTL divider. Classic leaves
 * pin 5 alone (sim-engine.ts reads and stamps nothing there), and its frozen
 * model stays that way. So a whole-board comparison hands classic the same
 * board with the chip's divider drawn on it: 5 kohm from pin 8 to pin 5 and
 * 10 kohm from pin 5 to pin 1 (TI SLFS022K section 6.2, page 10; the 5 kohm is
 * Philips NE/SA/SE555, 31 August 1994, page 347, R7 to R9). Classic then
 * solves two resistors as it solves any, and the comparison keeps its
 * tolerances. Pin 5 neither drives nor loads the node in classic
 * (devices/digital-ics.ts: ne555Model reads and stamps pins 1 to 4 and 6 to 8
 * alone), so the divider is counted once.
 *
 * Classic's thresholds stay at a third and two thirds of the supply whatever
 * CTL does, so it is a reference only where CTL stands at two thirds: open, or
 * with nothing but a bypass capacitor to pin 1, and that only once charged (a
 * 555 of such a board must not switch before; ne555-ladder.test.ts checks the
 * corpus). A board that loads or drives CTL is refused here: closed form or a
 * converged ngspice run judges it (ne555-control-pin.test.ts).
 */

import { buildNets } from "../../../src/sim/engine/graph.js";
import type { SimCircuit } from "../../../src/sim/engine/sim-engine.js";
import type { KnownDivergenceHit, Mismatch } from "./types.js";

const PREFIX = "ne555_ladder_";

/** `circuit` with each 555's divider wired as two resistors, or `circuit` itself where there is no 555. */
export function withNe555Ladder(circuit: SimCircuit): SimCircuit {
  const timers = circuit.components.filter((c) => c.kind === "ne555");
  if (timers.length === 0 || circuit.components.some((c) => c.id.startsWith(PREFIX))) return circuit;
  const components = [...circuit.components];
  const wires = [...circuit.wires];
  const nets = buildNets(circuit);
  const netOf = (id: string, pin: string) => nets.find((n) => n.pins.some(([c, p]) => c === id && p === pin));
  for (const { id } of timers) {
    for (const [other] of netOf(id, "5")?.pins ?? []) {
      if (other === id) continue;
      const part = circuit.components.find((c) => c.id === other)!;
      const bypass = part.kind === "capacitor" && part.pins.every((p) => ["1", "5"].some((pin) => netOf(id, pin) === netOf(other, p.id)));
      if (!bypass) throw new Error(`classic is no reference for ${id}: ${part.kind} ${other} is on its CTL pin, which classic's thresholds do not follow`);
    }
    if (netOf(id, "5") && netOf(id, "5") === netOf(id, "1")) throw new Error(`classic is no reference for ${id}: its CTL pin is on pin 1`);
    for (const [name, resistance, from, to] of [["upper", 5_000, "8", "5"], ["lower", 10_000, "5", "1"]] as const) {
      const r = `${PREFIX}${name}_${id}`;
      components.push({ id: r, kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance } });
      wires.push({ from_component: r, from_pin: "a", to_component: id, to_pin: from }, { from_component: r, from_pin: "b", to_component: id, to_pin: to });
    }
  }
  return { ...circuit, components, wires };
}

/** A per-element record without the divider's own resistors, which are no part of the board. */
export function withoutNe555Ladder<T>(record: Readonly<Record<string, T>>): Record<string, T> {
  return Object.fromEntries(Object.entries(record).filter(([id]) => !id.startsWith(PREFIX)));
}

/**
 * Classic's net voltages under `circuit`'s own net ids. The divider's wires
 * bring an open CTL pin into a net, which moves the numbers of those after it.
 */
export function netVOnBoard(circuit: SimCircuit, netV: Readonly<Record<string, number>>): Record<string, number> {
  const drawn = withNe555Ladder(circuit);
  if (drawn === circuit) return { ...netV };
  const idOf = new Map(buildNets(drawn).flatMap((net) => net.pins.map(([id, pin]) => [JSON.stringify([id, pin]), net.id] as const)));
  const out: Record<string, number> = {};
  for (const net of buildNets(circuit)) {
    const drawnId = net.pins.length > 0 ? idOf.get(JSON.stringify([net.pins[0]![0], net.pins[0]![1]])) : net.id;
    if (drawnId !== undefined && netV[drawnId] !== undefined) out[net.id] = netV[drawnId];
  }
  return out;
}

export const NE555_CTL_CHARGE_DIVERGENCE_ID = "ne555-ctl-bypass-charge";

/** A bypass capacitor on the CTL pin of a 555 whose supply is one ideal source. */
interface CtlCharge {
  readonly net: string;
  readonly capacitor: string;
  readonly supply: string;
  /** CTL's end point (2/3 of the supply) and its time constant through 5 kohm in parallel with 10 kohm. */
  readonly vInf: number;
  readonly tau: number;
}

const CTL_SOURCE_OHM = 10_000 / 3;

function ctlCharges(circuit: SimCircuit): CtlCharge[] {
  const nets = buildNets(circuit);
  const netOf = (id: string, pin: string) => nets.find((n) => n.pins.some(([c, p]) => c === id && p === pin));
  const out: CtlCharge[] = [];
  for (const timer of circuit.components.filter((c) => c.kind === "ne555")) {
    const ctl = netOf(timer.id, "5");
    const caps = circuit.components.filter((c) => c.kind === "capacitor" && c.pins.some((p) => netOf(c.id, p.id) === ctl));
    const supply = circuit.components.find((c) => c.kind === "voltage_source" && netOf(c.id, "pos") === netOf(timer.id, "8") && netOf(c.id, "neg") === netOf(timer.id, "1"));
    if (!ctl || caps.length !== 1 || caps[0]!.catalogUid !== undefined || !supply) continue;
    out.push({ net: ctl.id, capacitor: caps[0]!.id, supply: supply.id, vInf: (2 / 3) * Number(supply.params.voltage), tau: CTL_SOURCE_OHM * Number(caps[0]!.params.capacitance) });
  }
  return out;
}

/**
 * The stimuli path steps classic at a fixed 1 ms, thirty time constants of a
 * 10 nF bypass capacitor, so classic's backward Euler step leaves CTL 3 % low
 * at the first sample and is no reference for its charge. The closed form is:
 * `vInf (1 - e^(-t / tau))`, the capacitor's current `(vInf - v) / 3.33 kohm`,
 * and in the supply, against classic's, the 5 kohm's share of what backward
 * Euler (`v += (vInf - v) h / (tau + h)`) left CTL short by. A mismatch there
 * is explained only where the core is on that form, to `within`.
 */
export function explainCtlCharge(
  circuit: SimCircuit,
  mismatches: readonly Mismatch[],
  stepS: number,
  within: (category: "netV" | "elementI", want: number, got: number) => boolean,
): { readonly explained: readonly KnownDivergenceHit[]; readonly remaining: readonly Mismatch[] } {
  const charges = ctlCharges(circuit);
  const explained: KnownDivergenceHit[] = [];
  const remaining: Mismatch[] = [];
  for (const m of mismatches) {
    const core = Number(m.coreValue), classic = Number(m.classicValue), t = m.sampleTime;
    const hit = charges.some((c) => {
      const left = c.vInf * Math.exp(-t / c.tau);
      if (m.category === "netV" && m.id === c.net) return within("netV", c.vInf - left, core);
      if (m.category === "elementI" && m.id === c.capacitor) return within("elementI", left / CTL_SOURCE_OHM, core);
      if (m.category === "elementI" && m.id === c.supply) {
        const leftBe = c.vInf * (c.tau / (c.tau + stepS)) ** Math.round(t / stepS);
        return within("elementI", classic + (leftBe - left) / 5_000, core);
      }
      return false;
    });
    if (hit) {
      explained.push({ mismatch: m, divergenceId: NE555_CTL_CHARGE_DIVERGENCE_ID, decisionRef: "TI SLFS022K section 6.2; this file's explainCtlCharge", reason: `CTL's bypass capacitor charges through the divider's 3.33 kohm; the core is on the closed form at t=${t} and classic's ${stepS} s step is not` });
    } else {
      remaining.push(m);
    }
  }
  return { explained, remaining };
}
