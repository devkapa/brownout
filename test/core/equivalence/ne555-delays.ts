/**
 * The NE555's switching delays as the tests know them, from the datasheets and
 * not from the core (core/README.md NE555 point 4 has the sources). The
 * flip-flop, which the trace records, answers its comparators at once; OUT and
 * DIS follow together this much later.
 */
export interface Ne555Delays {
  /** To HIGH, DIS letting go. PROVISIONAL: TI SLFS022J figure 5-8 is a curve. */
  readonly setS: number;
  /** To LOW, DIS pulling: Philips NE/SA/SE555, 31 August 1994, page 349, tOFF. */
  readonly resetS: number;
}

export const NE555_DELAYS: Ne555Delays = { setS: 200e-9, resetS: 500e-9 };
