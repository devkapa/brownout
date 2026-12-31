/**
 * The NE555's switching delays as the tests know them, from the datasheets and
 * not from the core (core/README.md NE555 point 4 has the sources). The
 * flip-flop, which the trace records, answers its comparators at once; OUT and
 * DIS follow together this much later.
 */
export interface Ne555Delays {
  /** To HIGH, DIS letting go; with no `fall`, for a trigger pulled to ground. */
  setS(fall?: TriggerFall): number;
  /** To LOW, DIS pulling: Philips NE/SA/SE555, 31 August 1994, page 349, tOFF. */
  readonly resetS: number;
}

/** TRIG on a capacitor: it passes its reference, `from` volts, on its way to `to` with time constant `tauS`. */
export interface TriggerFall {
  readonly from: number;
  readonly to: number;
  readonly tauS: number;
  /** The 555's supply, volts. */
  readonly vs: number;
}

/** TI SLFS022I (September 2014) figure 8 at 25 C: the lowest trigger level, of VCC, against ns. The first is the last line carried on to VCC / 3. */
const CURVE = [[1 / 3, 1400], [0.29, 1000], [0.25, 625], [0.2, 238], [0.15, 152], [0.1, 122], [0.05, 115]] as const;
const SOONEST_S = 115e-9;

/** Figure 8's delay for a trigger that goes to `level` of VCC and stays there. */
export function figure8S(level: number): number {
  if (level >= CURVE[0][0]) return CURVE[0][1] * 1e-9;
  const k = CURVE.findIndex(([l]) => l <= level);
  if (k < 0) return SOONEST_S;
  const [[l0, d0], [l1, d1]] = [CURVE[k - 1]!, CURVE[k]!];
  return (d1 + ((d0 - d1) * (level - l1)) / (l0 - l1)) * 1e-9;
}

/** When the chip reads a trigger it can tell ahead, seconds from its passing the reference; straight between, and on past the last. */
const LOOKS_S = [2, 8, 20, 40, 70, 115, 160, 220, 300, 400, 530, 700, 1000].map((ns) => ns * 1e-9);

/**
 * The delay of a trigger that stands at `level(t)` of VCC, `t` seconds after it passed its reference, and only falls: each
 * instant does `dt / figure8S` of the switching. Counted in even steps between the reads, where the core has a closed form.
 */
export function fallingSetS(level: (t: number) => number): number {
  const reads = [0, ...LOOKS_S].map((t) => [t, level(t)] as const);
  let done = 0;
  for (let k = 1; ; k++) {
    const [[t0, l0], [t1, l1]] = [reads[Math.min(k, reads.length - 1) - 1]!, reads[Math.min(k, reads.length - 1)]!];
    const pace = (l1 - l0) / (t1 - t0);
    const from = k < reads.length ? t0 : t1 + (k - reads.length) * 4e-7;
    const n = 4000;
    const h = (k < reads.length ? t1 - t0 : 4e-7) / n;
    for (let i = 0; i < n; i++) {
      const share = h / figure8S(l0 + pace * (from + (i + 0.5) * h - t0));
      if (done + share >= 1) return from + (i + (1 - done) / share) * h;
      done += share;
    }
  }
}

export const NE555_DELAYS: Ne555Delays = {
  setS: (fall) => (fall ? fallingSetS((t) => 1 / 3 - ((fall.from - fall.to) * -Math.expm1(-t / fall.tauS)) / fall.vs) : SOONEST_S),
  resetS: 500e-9,
};
