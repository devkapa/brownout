/**
 * The NE555's output stage as the tests know it (core/README.md NE555 point 7
 * has TI's rows it is fitted to): OUT is `drop` volts short of its rail with
 * no load, behind `ohm`. The drop follows the supply so that the stage draws
 * the datasheet's supply current.
 */
const LOW = { ohm: 7, drop: (vs: number) => Math.max(0, 4.453e-3 * vs - 3.528e-3) };
const HIGH = { ohm: 20, drop: (vs: number) => Math.max(0, 1.2819e-2 * vs - 3.0534e-2) };

/** OUT's voltage above pin 1 with no load, and the resistance it is behind, on a supply of `vs`. */
export function ne555Out(high: boolean, vs: number): { v: number; ohm: number } {
  return high ? { v: vs - HIGH.drop(vs), ohm: HIGH.ohm } : { v: LOW.drop(vs), ohm: LOW.ohm };
}

/** What the stage itself takes from pin 8 to pin 1 with no load, amperes: all of the 555's own supply current but CTL's divider. */
export function ne555StageDraw(high: boolean, vs: number): number {
  const { ohm, drop } = high ? HIGH : LOW;
  return (drop(vs) / ohm) * (1 - drop(vs) / vs);
}
