/**
 * The hand model of a 555 on a battery's rail (ruling R122 (a), the
 * `handBound` marker; types.ts's `HandBoundSpec`). Shared by the harness's
 * hand-judged mode (hand-bound.ts) and by test/core/battery-555-corpus.test.ts.
 *
 * A 555's thresholds are 1/3 and 2/3 of its supply and the timing capacitor
 * charges toward the same supply, so a steady rail cancels: only R and C set
 * the times. What is left is the discharge pin, which pulls pin 7 to ground
 * through DIS_OHM while R_A still feeds it from the rail (core/README.md NE555
 * point 7), so the discharge runs through R_B + (DIS || R_A) toward
 * DIS / (DIS + R_A) of the rail instead of toward 0.
 *
 * OUT and DIS follow the flip-flop late (ne555-delays.ts), and the edges here
 * are the flip-flop's: every phase but the first starts with that delay, in
 * which the capacitor goes on the way it was going.
 *
 * Power-up (ruling R124): the model's rail is up at t = 0, but a cell with a
 * rail capacitor starts it discharged and charges it through its own r, so
 * the rail rises as E (1 - e^(-t / (r C_rail))). The timing capacitor charges
 * through R C (milliseconds) from that rail; for t much longer than r C_rail
 * a first-order lag of time constant tau delays such a response by tau, so
 * every edge timed from load lands r C_rail after the steady-rail value:
 * `railUpOffsetS` = r x C_rail (77: 2 ohm x 22 uF = 44 us; 78: 0.9 ohm x
 * 47 uF = 42.3 us). An edge timed from a later event (a button press, with
 * the rail long settled) carries no offset.
 */

import { NE555_DELAYS } from "./ne555-delays.js";

export const LN2 = Math.LN2;
export const LN3 = Math.log(3);

export interface AstableHandModel {
  readonly kind: "astable";
  readonly raOhm: number;
  readonly rbOhm: number;
  readonly cF: number;
  /** The discharge pin's resistance (core/README.md NE555 point 7: 10 ohm). */
  readonly disOhm: number;
  /** The cell's internal resistance and its rail capacitors' total (ruling R124's power-up offset; absent: 0). */
  readonly cellOhm?: number;
  readonly railCapF?: number;
}

export interface MonostableHandModel {
  readonly kind: "monostable";
  readonly rOhm: number;
  readonly cF: number;
  /** When the trigger button is pressed (the fixture's phase boundary). */
  readonly pressS: number;
  readonly cellOhm?: number;
  readonly railCapF?: number;
}

/**
 * A 555 astable whose second timing resistor is a potentiometer wired as a rheostat (cw to DIS, wiper and ccw to the
 * timing node): R2 = max(1 ohm, rTotal x (1 - position)), the end stop both engines share (`potentiometerSegments`).
 */
export interface PotAstableHandModel {
  readonly kind: "astable-pot";
  readonly raOhm: number;
  readonly potTotalOhm: number;
  readonly position: number;
  readonly cF: number;
  readonly disOhm: number;
  readonly cellOhm?: number;
  readonly railCapF?: number;
}

/** The R2 a potentiometer model stands for. */
export function potRheostatOhm(model: Pick<PotAstableHandModel, "potTotalOhm" | "position">): number {
  return Math.max(1, model.potTotalOhm * (1 - model.position));
}

export type HandModel = AstableHandModel | MonostableHandModel | PotAstableHandModel;

/** The OUT edges a hand model puts inside `[0, endS]`, and what follows from them. */
export interface HandEdges {
  readonly up: number[];
  readonly down: number[];
  /** Astable: the period, and the HIGH fraction of it. */
  readonly periodS?: number;
  readonly duty?: number;
  /** Monostable: each pulse's width, in order (the power-on pulse, then the pressed one). */
  readonly pulsesS?: number[];
  /** With a counter on the 555's OUT that reads 1 from load and adds one at each rise. */
  readonly finalCount: number;
}

/** The 555's power-on supply (core ne555: vccMin 4.5 V x 0.9; x555_tests.rs `V_ON`). */
export const V_ON = 4.05;
/** The pack's EMF the corpus boards load at (5 V). */
export const PACK_V = 5;
/** A 74LS161's operating minimum as the core powers it: 0.9 x 4.75 V (core/src/digital/power.rs `powered_window_ls`). */
export const V_ON_LS = 4.275;

/**
 * EDGELOAD3 (coordinator ruling): the instant the counter on the same rail gets power, its supply passing V_ON_LS on the
 * rise E (1 - e^(-t / (r C_rail))): r C_rail ln(E / (E - V_ON_LS)) (78: 81.7 us); 0 on a steady rail. A clock already
 * high then is a level (SN74LS161A SDLS060 counts on CLK's positive transition); a rise after it counts.
 */
export function counterPowerOnS(model: HandModel): number {
  const tau = railUpOffsetS(model);
  return tau > 0 ? tau * Math.log(PACK_V / (PACK_V - V_ON_LS)) : 0;
}

/**
 * BATRAIL18 (ruling R124): the power-on rise. From load the rail rises as E (1 - e^(-t / (r C_rail))) and OUT goes high
 * when the 555 powers, at V_ON: t = r C_rail ln(E / (E - V_ON)) (77: 73.1 us, 78: 70.2 us, 79: 73.1 us). A steady rail
 * (no r or no rail capacitor) has none: the 555 is powered at load. The core has the same cold power-up (one rise before
 * any fall). EDGELOAD3 (release blocker 37, coordinator ruling): the counter of board 78 counts only the rises after it
 * gets power itself (`counterPowerOnS`); this one comes before (70.2 us against 81.7 us), so OUT is already high when
 * the counter gets power: a level, not a count.
 */
export function powerOnRiseS(model: HandModel): number | undefined {
  const tau = railUpOffsetS(model);
  return tau > 0 ? tau * Math.log(PACK_V / (PACK_V - V_ON)) : undefined;
}

/** Ruling R124: the power-up delay of every edge timed from load, r x C_rail (the header). */
export function railUpOffsetS(model: HandModel): number {
  return (model.cellOhm ?? 0) * (model.railCapF ?? 0);
}

export function handEdges(model: HandModel, endS: number): HandEdges {
  if (model.kind === "astable-pot") {
    const { raOhm, cF, disOhm, cellOhm, railCapF } = model;
    return handEdges({ kind: "astable", raOhm, rbOhm: potRheostatOhm(model), cF, disOhm, ...(cellOhm !== undefined ? { cellOhm } : {}), ...(railCapF !== undefined ? { railCapF } : {}) }, endS);
  }
  const offset = railUpOffsetS(model);
  if (model.kind === "monostable") {
    // The power-on pulse is timed from load (offset); the pressed one from the press.
    // DIS has emptied the capacitor by then, and holds it for the delay.
    const width = LN3 * model.rOhm * model.cF;
    const pressed = NE555_DELAYS.setS() + width;
    const on = powerOnRiseS(model);
    return { up: [...(on !== undefined ? [on] : []), model.pressS], down: [offset + width, model.pressS + pressed], pulsesS: [offset + width, pressed], finalCount: 2 };
  }
  const { raOhm: ra, rbOhm: rb, cF: c, disOhm: dis } = model;
  const k = dis / (dis + ra);
  const [tauH, tauL] = [(ra + rb) * c, (rb + (dis * ra) / (dis + ra)) * c];
  // Of the rail: how far past each third the capacitor goes in the delay.
  const { resetS } = NE555_DELAYS;
  const setS = NE555_DELAYS.setS({ from: 1 / 3, to: k, tauS: tauL, vs: 1 });
  const bottom = k + (1 / 3 - k) * Math.exp(-setS / tauL);
  const top = 1 - (1 / 3) * Math.exp(-resetS / tauH);
  const tH = setS + tauH * Math.log(3 * (1 - bottom));
  const tL = resetS + tauL * Math.log((top - k) / (1 / 3 - k));
  const on = powerOnRiseS(model);
  const up: number[] = on !== undefined ? [on] : [];
  const down: number[] = [];
  // From load the capacitor is empty and OUT high: 0 to 2/3, behind the rail's power-up (r C_rail).
  let t = offset + LN3 * (ra + rb) * c;
  down.push(t);
  for (;;) {
    t += tL;
    if (t > endS) break;
    up.push(t);
    t += tH;
    if (t > endS) break;
    down.push(t);
  }
  // EDGELOAD3: OUT high at load (a steady rail) or high before the counter gets power is a level; count the rises after.
  const powered = counterPowerOnS(model);
  return { up, down, periodS: tH + tL, duty: tH / (tH + tL), finalCount: up.filter((u) => u > powered).length % 16 };
}

/** The same quantities read off measured edge lists. */
export function measuredQuantities(up: readonly number[], down: readonly number[], model: HandModel): { periodS?: number; duty?: number; pulsesS?: number[] } {
  if (model.kind === "monostable") {
    const pulses: number[] = [];
    if (down.length > 0) pulses.push(down[0]!);
    // The pressed pulse's rise: the first after the power-on pulse's fall (a cold rail's power-on rise comes before it).
    const press = down.length > 0 ? up.find((u) => u > down[0]!) : undefined;
    if (press !== undefined && down.length > 1) pulses.push(down[1]! - press);
    return { pulsesS: pulses };
  }
  // A complete cycle is a rise, the fall after it and the next rise.
  let high = 0;
  let low = 0;
  let n = 0;
  for (let i = 0; i + 1 < up.length; i++) {
    // A power-on rise (before any fall) starts no cycle: its high phase charges the timing capacitor from empty.
    if (down.length === 0 || up[i]! < down[0]!) continue;
    const fall = down.find((d) => d > up[i]!);
    if (fall === undefined || fall > up[i + 1]!) continue;
    high += fall - up[i]!;
    low += up[i + 1]! - fall;
    n++;
  }
  if (n === 0) return {};
  return { periodS: (high + low) / n, duty: high / (high + low) };
}
