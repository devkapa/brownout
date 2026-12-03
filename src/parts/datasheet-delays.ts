/**
 * R167 phase 1: the datasheet delay table for the memory and bus parts, the
 * one source of the figures. The core compiler resolves each kind's delay
 * tail through `datasheetPairS` (compile/delays.ts `resolveDelayTail`) and
 * the 157/245 data path (param 12) through `datasheetDataDelayS`
 * (compile/ics.ts `icBaseParams`). Phase 1 is CORE ONLY: the classic engine
 * keeps its own timing (`propagationDelayForComponent`, 20 ns for 74LS).
 *
 * Values are TYPICAL figures in ns (VCC 5 V, TA 25 C, the datasheet's test
 * load), `[low-to-high, high-to-low]` for a level path and
 * `[to-high, to-low]` / `[from-high, from-low]` for an enable / disable path.
 * Memories publish no typical access times, only guaranteed ones: their
 * column is the -15 speed grade's limit, the figure a board designer works to.
 * Timing corners (min/max) are later work (R167).
 *
 * `ls` is the 74LS (or the memory itself), `hc` the 74HC counterpart, which
 * no catalog kind uses yet (HC parts land with these figures, R167). HC
 * figures are TI's at VCC 4.5 V, CL 50 pF, TA 25 C (the nearest published
 * row to 5 V; Nexperia's 74HC sheets refused the fetch, HTTP 403, so the
 * NXP figures DLY1 carried were replaced by TI's, DLY1B 2026-12-03).
 *
 * `verified` says whether the figure was read off the datasheet PDF named in
 * `source` (page and table there). `verified: false` marks a figure carried
 * from the W1d catalog (or the package delay) because no datasheet with the
 * row could be fetched; it is kept so the part's timing does not move without
 * a source.
 */

/** One datasheet path: `[h, l]` in ns per family and where each figure comes from. */
export interface DatasheetPath {
  readonly ls?: readonly [number, number];
  readonly hc?: readonly [number, number];
  readonly source: { readonly ls?: string; readonly hc?: string };
  readonly verified: boolean;
}

export interface DatasheetPart {
  /** The plain data path (param 12 for the core, the default figure for classic). */
  readonly data?: DatasheetPath;
  /** Keyed by the core's delay-pair names (core/kinds.ts `CORE_IC_DELAY_PAIRS`). */
  readonly pairs: Readonly<Record<string, DatasheetPath>>;
}

const TI157 = "TI SN74LS157 (SDLS058A) p5, switching characteristics, VCC 5 V, CL 15 pF, RL 2 k, TYP";
const HC157 = "TI SN74HC157 (SCLS113F, rev. Feb 2025) p5, 4.5 Switching Characteristics, CL 50 pF, VCC 4.5 V, TYP";
const TI245 = "TI SN74LS245 (SDLS146B, rev. Sep 2016) p5, 7.6 Switching Characteristics, VCC 5 V, CL 45 pF (disable 5 pF), RL 667, TYP";
const HC245 = "TI SN74HC245 (SCLS131F, rev. Aug 2022) p6, 6.6 Switching Characteristics CL = 50 pF, VCC 4.5 V, TYP";
const TI161 = "TI SN74LS161A (SDLS060) p15, switching characteristics, VCC 5 V, CL 15 pF, RL 2 k, TYP";
const HC161 = "TI SN74HC161 (SCLS297D, rev. Sep 2003) p8, switching characteristics CL = 50 pF, VCC 4.5 V, TYP";
const TI173 = "TI SN74LS173A (SDLS067A) p8, switching characteristics, VCC 5 V, CL 45 pF (disable 5 pF), RL 667, TYP";
const HC173 = "TI CD74HC173 (SCHS158F, rev. Mar 2022) p6, 5.5 Switching Characteristics, HC types, TYP (note 1: tested at 5 V, CL 15 pF)";
const LS189 =
  "W1d catalog figure; NOT re-read: no 74LS189 switching table could be fetched (TI sn74ls189.pdf 404, Philips/Fairchild copies 404, " +
  "eater.net's 74189.pdf is the 74F189, TI's 1977 TTL supplement has only the 'to be announced' preview page)";
const AT16 = "Atmel AT28C16-15 (0540B-10/98) p5, AC Read Characteristics, max (no typical published)";
const AT256 = "Atmel AT28C256-15 (0006M-PEEPR-12/09) p6, 9. AC Read Characteristics, max (no typical published)";

const eeprom = (src: string): DatasheetPart => ({
  pairs: {
    addrIo: { ls: [150, 150], source: { ls: `${src}, tACC (address to output delay)` }, verified: true },
    ceEnable: { ls: [150, 150], source: { ls: `${src}, tCE (/CE to output delay)` }, verified: true },
    ceDisable: { ls: [50, 50], source: { ls: `${src}, tDF (/CE or /OE high to output float)` }, verified: true },
    oeEnable: { ls: [70, 70], source: { ls: `${src}, tOE (/OE to output delay)` }, verified: true },
    oeDisable: { ls: [50, 50], source: { ls: `${src}, tDF (/CE or /OE high to output float)` }, verified: true },
  },
});

export const DATASHEET_DELAYS: Readonly<Record<string, DatasheetPart>> = {
  "157": {
    data: { ls: [9, 9], hc: [13, 13], source: { ls: `${TI157}, From data to Y, tPLH/tPHL`, hc: `${HC157}, tpd A or B to Y` }, verified: true },
    pairs: {
      select: { ls: [15, 18], hc: [18, 18], source: { ls: `${TI157}, From select A/B to Y, tPLH/tPHL`, hc: `${HC157}, tpd A/B to Y` }, verified: true },
      strobe: { ls: [13, 14], hc: [16, 16], source: { ls: `${TI157}, From strobe G to Y, tPLH/tPHL`, hc: `${HC157}, tpd G to Y` }, verified: true },
    },
  },
  "245": {
    data: { ls: [8, 8], hc: [15, 15], source: { ls: `${TI245}, tPLH/tPHL`, hc: `${HC245}, tpd A or B to B or A` }, verified: true },
    pairs: {
      oeEnable: { ls: [25, 27], hc: [23, 23], source: { ls: `${TI245}, tPZH/tPZL`, hc: `${HC245}, ten OE to A or B` }, verified: true },
      oeDisable: { ls: [15, 15], hc: [25, 25], source: { ls: `${TI245}, tPHZ/tPLZ`, hc: `${HC245}, tdis OE to A or B` }, verified: true },
    },
  },
  "161": {
    pairs: {
      clkQ: { ls: [13, 18], hc: [25, 25], source: { ls: `${TI161}, From CLK to any Q, tPLH/tPHL`, hc: `${HC161}, tpd CLK to any Q` }, verified: true },
      clrQ: { ls: [20, 20], hc: [21, 21], source: { ls: `${TI161}, From CLR to any Q, tPHL (one direction)`, hc: `${HC161}, tPHL CLR to any Q` }, verified: true },
      clkRco: { ls: [20, 18], hc: [24, 24], source: { ls: `${TI161}, From CLK to RCO, tPLH/tPHL`, hc: `${HC161}, tpd CLK to RCO` }, verified: true },
      entRco: { ls: [9, 9], hc: [17, 17], source: { ls: `${TI161}, From ENT to RCO, tPLH/tPHL`, hc: `${HC161}, tpd ENT to RCO` }, verified: true },
    },
  },
  "173": {
    pairs: {
      clkQ: { ls: [17, 22], hc: [17, 17], source: { ls: `${TI173}, tPLH/tPHL from clock`, hc: `${HC173}, tpd clock to output` }, verified: true },
      clrQ: { ls: [26, 26], hc: [12, 12], source: { ls: `${TI173}, tPHL from clear (one direction)`, hc: `${HC173}, tpd MR to output` }, verified: true },
      mnEnable: { ls: [15, 18], hc: [12, 12], source: { ls: `${TI173}, tPZH/tPZL`, hc: `${HC173}, tpd output enable to Q` }, verified: true },
      mnDisable: {
        ls: [11, 11],
        hc: [12, 12],
        source: { ls: `${TI173}, tPHZ/tPLZ`, hc: `${HC173}, tpd output enable to Q (the sheet's one OE row, enable and disable)` },
        verified: true,
      },
    },
  },
  "189": {
    pairs: {
      addrO: { ls: [37, 37], source: { ls: `${LS189}, address access tAA` }, verified: false },
      csEnable: { ls: [10, 10], source: { ls: `${LS189}, /CS to output enable` }, verified: false },
      csDisable: { ls: [20, 20], source: { ls: "package delay (74LS default); no datasheet row in hand" }, verified: false },
      weEnable: { ls: [20, 20], source: { ls: "package delay (74LS default); no datasheet row in hand" }, verified: false },
      weDisable: { ls: [20, 20], source: { ls: "package delay (74LS default); no datasheet row in hand" }, verified: false },
    },
  },
  "28c16": eeprom(AT16),
  "28c256": eeprom(AT256),
};

/** The table key and family column for a catalog kind, or undefined for a kind the table does not cover. */
function entryFor(kind: string): { part: DatasheetPart; family: "ls" | "hc" } | undefined {
  const m = /^74(ls|hc)(\d+)$/.exec(kind);
  if (m) {
    const part = DATASHEET_DELAYS[m[2]!];
    return part ? { part, family: m[1] as "ls" | "hc" } : undefined;
  }
  const part = DATASHEET_DELAYS[kind];
  return part ? { part, family: "ls" } : undefined;
}

/** `[h, l]` in seconds for `kind`'s delay pair `pair`, or undefined when the table has no figure for it. */
export function datasheetPairS(kind: string, pair: string): readonly [number, number] | undefined {
  const e = entryFor(kind);
  const ns = e?.part.pairs[pair]?.[e.family];
  return ns ? [ns[0] * 1e-9, ns[1] * 1e-9] : undefined;
}

/** The data-path delay in seconds (the larger of tPLH/tPHL), or undefined when the table has none for `kind`. */
export function datasheetDataDelayS(kind: string): number | undefined {
  const e = entryFor(kind);
  const ns = e?.part.data?.[e.family];
  return ns ? Math.max(ns[0], ns[1]) * 1e-9 : undefined;
}
