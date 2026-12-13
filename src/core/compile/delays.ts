/**
 * The IC delay tail (core/README.md, "IC delay tail" and "Resolution"): each
 * kind's datasheet delay pairs, read from the resolved part's
 * `electrical_specs.switching_ns`, with classic's package delay (param 12) as
 * the fallback. The 157/245 compiler and the W1d register and memory
 * compilers all resolve through here, so a missing figure falls back the same
 * way for every kind and never declines a circuit.
 */

import type { ElectricalSpecs, SwitchingPathNs } from "../../circuit/types.js";
import { datasheetPairS } from "../../parts/datasheet-delays.js";
import { CORE_IC_DELAY_PAIRS } from "../kinds.js";

type SwitchingField = keyof SwitchingPathNs;

/**
 * Each pair's catalog path and the two fields it reads, `dH` first: a level
 * path reads tPLH/tPHL, an enable tPZH/tPZL, a disable tPHZ/tPLZ. The 245's and
 * the EEPROMs' `/OE` pairs share the `oe` path.
 */
export const CORE_DELAY_PATHS: Readonly<Record<string, { path: string; h: SwitchingField; l: SwitchingField }>> = {
  strobe: { path: "strobe", h: "tplh", l: "tphl" },
  // R167 phase 2 (DLY2): the gates' data rows, the 86's "other input HIGH" row, the 283's sum and carry rows.
  data: { path: "data", h: "tplh", l: "tphl" },
  dataOtherHigh: { path: "data_other_high", h: "tplh", l: "tphl" },
  sum: { path: "sum", h: "tplh", l: "tphl" },
  carry: { path: "carry", h: "tplh", l: "tphl" },
  select: { path: "select", h: "tplh", l: "tphl" },
  oeEnable: { path: "oe", h: "tpzh", l: "tpzl" },
  oeDisable: { path: "oe", h: "tphz", l: "tplz" },
  clkQ: { path: "clk_q", h: "tplh", l: "tphl" },
  clrQ: { path: "clr_q", h: "tplh", l: "tphl" },
  clkRco: { path: "clk_rco", h: "tplh", l: "tphl" },
  entRco: { path: "ent_rco", h: "tplh", l: "tphl" },
  mnEnable: { path: "mn", h: "tpzh", l: "tpzl" },
  mnDisable: { path: "mn", h: "tphz", l: "tplz" },
  preClrQ: { path: "pre_clr_q", h: "tplh", l: "tphl" },
  addrO: { path: "addr_o", h: "tplh", l: "tphl" },
  csEnable: { path: "cs", h: "tpzh", l: "tpzl" },
  csDisable: { path: "cs", h: "tphz", l: "tplz" },
  weEnable: { path: "we", h: "tpzh", l: "tpzl" },
  weDisable: { path: "we", h: "tphz", l: "tplz" },
  addrIo: { path: "addr_io", h: "tplh", l: "tphl" },
  ceEnable: { path: "ce", h: "tpzh", l: "tpzl" },
  ceDisable: { path: "ce", h: "tphz", l: "tplz" },
  // W1h (R56 10). `oeEnable`/`oeDisable` above serve the 595's /OE; `clkQ` and `clrQ` above serve the 165, 4017
  // and 4060. A path published in one direction only (a clear's tPHL) carries its figure both ways.
  srclkQh: { path: "srclk_qh", h: "tplh", l: "tphl" },
  rclkQ: { path: "rclk_q", h: "tplh", l: "tphl" },
  srclrQh: { path: "srclr_qh", h: "tplh", l: "tphl" },
  shldQ: { path: "shld_q", h: "tplh", l: "tphl" },
  dataQ: { path: "data_q", h: "tplh", l: "tphl" },
  clkCo: { path: "clk_co", h: "tplh", l: "tphl" },
  stageQ: { path: "stage_q", h: "tplh", l: "tphl" },
  dataSeg: { path: "data_seg", h: "tplh", l: "tphl" },
  blSeg: { path: "bl_seg", h: "tplh", l: "tphl" },
  ltSeg: { path: "lt_seg", h: "tplh", l: "tphl" },
};

/** A published figure in seconds, or undefined when the catalog has no finite, non-negative value for it. */
function figureS(specs: ElectricalSpecs | undefined, path: string, field: SwitchingField): number | undefined {
  const ns = specs?.switching_ns?.[path]?.[field];
  return typeof ns === "number" && Number.isFinite(ns) && ns >= 0 ? ns * 1e-9 : undefined;
}

/**
 * The kind's delay tail in seconds, `[dH0, dL0, dH1, dL1, ...]`, with
 * `dH = f(h) ?? f(l) ?? fallbackS` and `dL = f(l) ?? f(h) ?? fallbackS`: a
 * path published in one direction only (a clear's tPHL) carries its figure
 * both ways, and an unpublished path or a catalog without the field gets the
 * package delay. Empty for a kind with no pairs.
 */
export function resolveDelayTail(
  kind: string,
  specs: ElectricalSpecs | undefined,
  fallbackS: number,
  // R167 phase 2: every catalog kind with a tail is now in the table, so the catalog/package-delay fallback below is
  // reached only for a pair the table lacks; tests pass `() => undefined` to exercise it.
  table: (kind: string, pair: string) => readonly [number, number] | undefined = datasheetPairS,
): number[] {
  const tail: number[] = [];
  for (const pair of CORE_IC_DELAY_PAIRS[kind] ?? []) {
    const path = CORE_DELAY_PATHS[pair];
    if (!path) throw new Error(`resolveDelayTail: pair "${pair}" of ${kind} has no catalog path`);
    // R167: the datasheet table (parts/datasheet-delays.ts) is the one source both engines read; the catalog's
    // switching_ns only fills a pair the table does not cover.
    const fromTable = table(kind, pair);
    if (fromTable) {
      tail.push(fromTable[0], fromTable[1]);
      continue;
    }
    const h = figureS(specs, path.path, path.h);
    const l = figureS(specs, path.path, path.l);
    tail.push(h ?? l ?? fallbackS, l ?? h ?? fallbackS);
  }
  return tail;
}
