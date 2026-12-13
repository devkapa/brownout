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
 * `ls` is the 74LS (or a non-74 part itself: the memories, the CD4000B
 * parts), `hc` the 74HC counterpart; a catalog `74hc*` kind reads `hc`.
 *
 * R167 phase 2 (DLY2, 2026-12-13): the logic families. A gate whose tPLH and
 * tPHL differ carries a core delay pair (`data`, which `datasheetPairS` reads
 * from the part's `data` row); a gate with one figure both ways rides param
 * 12 alone (`datasheetDataDelayS`). The 74HC74/595/165 and CD4017B/4060B/4511B
 * rows are the W1h figures (core/spec/w1-datasheet-delays.md, read off the TI
 * PDFs there), moved here so the table is the one source; their timing does
 * not move. The DLY2 gate figures were re-read off the TI PDFs named in
 * `source` in DLY2b (2026-12-13): all as cited except the 74HC14, 12 ns
 * (SCLS085L), not 13. HC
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

const TI00 = "TI SN74LS00 (SDLS025D, rev. May 2017) p7, 6.9 Switching Characteristics: SNx4LS00, VCC 5 V, CL 15 pF, RL 2 k, TYP";
const TI04 = "TI SN74LS04 (SDLS029C, rev. Jan 2004) p6, SN54LS04/SN74LS04 switching characteristics, VCC 5 V, CL 15 pF, RL 2 k, TYP";
const TI08 = "TI SN74LS08 (SDLS033, rev. Mar 1988) p4, SN54LS08/SN74LS08 switching characteristics, VCC 5 V, CL 15 pF, RL 2 k, TYP";
const TI32 = "TI SN74LS32 (SDLS100, rev. Mar 1988) p4, SN54LS32/SN74LS32 switching characteristics, VCC 5 V, CL 15 pF, RL 2 k, TYP";
const TI86 = "TI SN74LS86A (SDLS124, rev. Mar 1988) p4, SN54LS86A/SN74LS86A switching characteristics, VCC 5 V, CL 15 pF, RL 2 k, TYP";
const TI283 = "TI SN74LS283 (SDLS095A, rev. Mar 1988) p4, SN54LS283/SN74LS283 switching characteristics, VCC 5 V, CL 15 pF, RL 2 k, TYP";
const TI47 = "TI SN74LS47 (SDLS111, rev. Mar 1988) p11, SN54LS47/SN74LS47 switching characteristics, VCC 5 V, CL 15 pF, RL 665, MAX (no typical published)";
const HC14 = "TI SN74HC14 (SCLS085L, rev. Feb 2025) p6, 5.7 Switching Characteristics - 74, 25 C, VCC 4.5 V, TYP (CL 50 pF, 6 Parameter Measurement Information)";
const HC138 = "TI SN74HC138 (SCLS107G, rev. Oct 2021) p6, 6.9 Switching Characteristics, TA 25 C, CL 50 pF, VCC 4.5 V, TYP";
// HC (2026-12-13): the 74HC gates, the 74HC283 and the 7402, read off the TI PDFs (text layer, columns checked against the
// table header; the 74LS02 scan and the CD74HC283 table off page renders). HC at VCC 4.5 V, TA 25 C, TYP, CL 50 pF (the
// sheets' Parameter Measurement Information load) unless a row says otherwise.
const HC00 = "TI SN74HC00 (SCLS181H, rev. Aug 2021) p6, 6.7 Switching Characteristics - Commercial (74xx), 25 C, VCC 4.5 V, TYP";
const HC02 = "TI SN74HC02 (SCLS076G, rev. Dec 2020) p6, 6.7 Switching Characteristics - Commercial (74xx), 25 C, VCC 4.5 V, TYP";
const HC04 = "TI SN74HC04 (SCLS078H, rev. Apr 2021) p6, 6.7 Switching Characteristics - 74, 25 C, VCC 4.5 V, TYP";
const HC08 = "TI SN74HC08 (SCLS081J, rev. Feb 2025) p6, 5.7 Switching Characteristics - 74, 25 C, VCC 4.5 V, TYP";
const HC32 = "TI SN74HC32 (SCLS200F, rev. Apr 2021) p6, 6.8 Switching Characteristics - 74, CL 50 pF, 25 C, VCC 4.5 V, TYP";
const HC86 = "TI SN74HC86 (SCLS100F, rev. Apr 2021) p6, 6.6 Switching Characteristics - 74, 25 C, VCC 4.5 V, TYP";
const HC283 =
  "TI CD74HC283 (SCHS176E, rev. Jul 2022) p6, 5.5 Switching Characteristics, HC types, 25 C, TYP at VCC 5 V, CL 15 pF " +
  "(the sheet publishes no typical at 4.5 V / 50 pF, only MAX there: An,Bn to Sn 42, An,Bn to COUT 39; as the CD74HC173 row)";
const TI02 = "TI SN74LS02 (SDLS027, rev. Mar 1988) p4, SN54LS02/SN74LS02 switching characteristics, VCC 5 V, CL 15 pF, RL 2 k, TYP";
const TI153 = "TI SN74LS153 (SDLS055A) p5, switching characteristics, VCC 5 V, CL 15 pF, RL 2 k, TYP (core/spec/w1-datasheet-delays.md 10b)";
const W1 = (part: string, section: string) => `${part}, read in W1h (core/spec/w1-datasheet-delays.md ${section})`;
const HC74 = W1("TI SN74HC74 (SCLS094F) 6.9 Switching Characteristics, VCC 4.5 V, TYP", "3");
const HC595 = W1("TI SN74HC595 (SCLS041J) 6.7 Switching Characteristics, CL 50 pF, VCC 4.5 V, TYP", "4");
const HC165 = W1("TI SN74HC165 (SCLS116H) 6.8 Switching Characteristics, CL 50 pF, VCC 4.5 V, TYP", "5");
const CD17 = W1("TI CD4017B (SCHS027C) Dynamic Electrical Characteristics, VDD 5 V, CL 50 pF, TYP", "6");
const CD60 = W1("TI CD4060B Dynamic Electrical Characteristics, VDD 5 V, CL 50 pF, TYP", "7");
const CD11 = W1("TI CD4511B Dynamic Electrical Characteristics, VDD 5 V, CL 50 pF, TYP", "8");
const lsPath = (ls: readonly [number, number], source: string, verified = false): DatasheetPath => ({ ls, source: { ls: source }, verified });
const hcPath = (hc: readonly [number, number], source: string, verified = true): DatasheetPath => ({ hc, source: { hc: source }, verified });

export const DATASHEET_DELAYS: Readonly<Record<string, DatasheetPart>> = {
  // R167 phase 2 (DLY2): the logic families.
  // HC: each gate's hc column is its sheet's one tpd row (A or B to Y), the same figure both ways.
  "00": { data: { ls: [9, 10], hc: [9, 9], source: { ls: `${TI00}, A or B to Y, tPLH/tPHL`, hc: `${HC00}, tpd A or B to Y` }, verified: true }, pairs: {} },
  "02": { data: { ls: [10, 10], hc: [9, 9], source: { ls: `${TI02}, A or B to Y, tPLH/tPHL`, hc: `${HC02}, tpd A or B to Y` }, verified: true }, pairs: {} },
  "04": { data: { ls: [9, 10], hc: [9, 9], source: { ls: `${TI04}, A to Y, tPLH/tPHL`, hc: `${HC04}, tpd A to Y` }, verified: true }, pairs: {} },
  "08": { data: { ls: [8, 10], hc: [10, 10], source: { ls: `${TI08}, A or B to Y, tPLH/tPHL`, hc: `${HC08}, tpd A or B to Y` }, verified: true }, pairs: {} },
  "32": { data: { ls: [14, 14], hc: [10, 10], source: { ls: `${TI32}, A or B to Y, tPLH/tPHL`, hc: `${HC32}, tpd A or B to Y` }, verified: true }, pairs: {} },
  "86": {
    // The HC86 publishes one tpd (no other-input rows): the 74hc86 rides param 12, no tail.
    data: {
      ls: [12, 10],
      hc: [12, 12],
      source: { ls: `${TI86}, A or B to Y, other input LOW, tPLH/tPHL`, hc: `${HC86}, tpd A or B to Y` },
      verified: true,
    },
    pairs: { dataOtherHigh: lsPath([20, 13], `${TI86}, A or B to Y, other input HIGH, tPLH/tPHL`, true) },
  },
  "283": {
    pairs: {
      // C0 -> sum is 16/15 and Ai/Bi -> sum 15/15: one pair, the larger per direction (within 1 ns of both rows).
      // Ai/Bi -> C4 is 11/12 and C0 -> C4 11/11: the carry pair is the Ai/Bi row (within 1 ns of the C0 row).
      // HC: An,Bn to Sn 18 (CIN to S0..S3 is 13/15/16/19); An,Bn to COUT 16 (CIN to COUT is 16 too).
      sum: {
        ls: [16, 15],
        hc: [18, 18],
        source: { ls: `${TI283}, C0 or Ai/Bi to sum, tPLH/tPHL (the larger of the two rows)`, hc: `${HC283}, An,Bn to Sn, tPLH/tPHL` },
        verified: true,
      },
      carry: {
        ls: [11, 12],
        hc: [16, 16],
        source: { ls: `${TI283}, Ai/Bi to C4, tPLH/tPHL (C0 to C4 is 11/11)`, hc: `${HC283}, An,Bn to COUT, tPLH/tPHL` },
        verified: true,
      },
    },
  },
  "47": { data: lsPath([100, 100], `${TI47}, A to any output, toff/ton`, true), pairs: {} },
  "14": { data: { hc: [12, 12], source: { hc: `${HC14}, tpd A to Y (DLY2b: was 13, corrected off the page)` }, verified: true }, pairs: {} },
  "138": { data: { hc: [18, 18], source: { hc: `${HC138}, tpd A, B, C to Y (the enable rows ride the same figure)` }, verified: true }, pairs: {} },
  "153": {
    data: { ls: [10, 17], source: { ls: `${TI153}, From data to Y, tPLH/tPHL` }, verified: true },
    pairs: {
      strobe: { ls: [16, 21], source: { ls: `${TI153}, From strobe G to Y, tPLH/tPHL` }, verified: true },
      select: { ls: [19, 25], source: { ls: `${TI153}, From select to Y, tPLH/tPHL` }, verified: true },
    },
  },
  "74": { pairs: { clkQ: hcPath([20, 20], `${HC74}, tpd CLK to Q or /Q`), preClrQ: hcPath([20, 20], `${HC74}, tpd PRE or CLR to Q or /Q`) } },
  "595": {
    pairs: {
      srclkQh: hcPath([17, 17], `${HC595}, tpd SRCLK to QH'`),
      rclkQ: hcPath([17, 17], `${HC595}, tpd RCLK to QA-QH`),
      srclrQh: hcPath([18, 18], `${HC595}, tPHL /SRCLR to QH' (one direction)`),
      oeEnable: hcPath([15, 15], `${HC595}, ten /OE to QA-QH`),
      oeDisable: hcPath([23, 23], `${HC595}, tdis /OE to QA-QH`),
    },
  },
  "165": {
    pairs: {
      clkQ: hcPath([15, 15], `${HC165}, tpd CLK to QH or QH'`),
      shldQ: hcPath([20, 20], `${HC165}, tpd SH/LD to QH or QH'`),
      dataQ: hcPath([15, 15], `${HC165}, tpd H to QH or QH'`),
    },
  },
  cd4017: {
    pairs: {
      clkQ: lsPath([325, 325], `${CD17}, CLK to decoded out, tPHL/tPLH`, true),
      clrQ: lsPath([265, 265], `${CD17}, RESET to out, tPHL/tPLH`, true),
      clkCo: lsPath([300, 300], `${CD17}, CLK to carry out, tPHL/tPLH`, true),
    },
  },
  cd4060: {
    pairs: {
      clkQ: lsPath([370, 370], `${CD60}, phi I to Q4, tPHL/tPLH`, true),
      stageQ: lsPath([100, 100], `${CD60}, Qn to Qn+1, tPHL/tPLH`, true),
      clrQ: lsPath([180, 180], `${CD60}, RESET to Q, tPHL (one direction)`, true),
    },
  },
  cd4511: {
    pairs: {
      dataSeg: lsPath([660, 520], `${CD11}, data to segment, tPLH/tPHL`, true),
      blSeg: lsPath([400, 350], `${CD11}, BL to segment, tPLH/tPHL`, true),
      ltSeg: lsPath([150, 250], `${CD11}, LT to segment, tPLH/tPHL`, true),
    },
  },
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
  // R167 phase 2: a gate's `data` pair is its data row (one figure set, read by the pair and by param 12).
  const path = e?.part.pairs[pair] ?? (pair === "data" ? e?.part.data : undefined);
  const ns = path?.[e!.family];
  return ns ? [ns[0] * 1e-9, ns[1] * 1e-9] : undefined;
}

/** The data-path delay in seconds (the larger of tPLH/tPHL), or undefined when the table has none for `kind`. */
export function datasheetDataDelayS(kind: string): number | undefined {
  const e = entryFor(kind);
  const ns = e?.part.data?.[e.family];
  return ns ? Math.max(ns[0], ns[1]) * 1e-9 : undefined;
}
