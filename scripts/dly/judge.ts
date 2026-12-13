/**
 * R167 per-board judge (DLY1B, generalised for phase 2 in DLY2), compare half: reads a base and a candidate recording
 * from scripts/dly/judge-record.ts (each made with its own tree's compiler and wasm) and judges every run.
 *
 *   IDENTICAL   every reading bit-equal (required for a board with none of the MOVED kinds).
 *   TIMING-ONLY a board with a MOVED kind whose readings differ only in timing: the same readings, the same digital
 *               slots at every reading (the steady state at each frame end), node voltages within --volts at every
 *               reading, and per digital slot the same sequence of trace values once runt pairs are stripped (R170: a
 *               pulse shorter than --runt ns that the new delays create or remove is a real hazard, accepted), every
 *               remaining edge shifted by at most --max-shift ns (sums of the table's per-path deltas along a chain).
 *   RULED       TIMING-ONLY but for one node of a RULED entry below, which passes --volts within that entry's bound.
 *   FAIL        anything else, with the first reason.
 *
 * Usage: tsx scripts/dly/judge.ts <base.json.gz> <candidate.json.gz> [--volts 1e-3] [--runt 30] [--max-shift 120]
 */
import fs from "node:fs";
import zlib from "node:zlib";

interface Frame { kind: string; label: string; code: number; nodeV: string; deviceI: string; digital: string; channel: string; trace: string; eeprom: string; time: number; tEnd: number }
interface Rec { name: string; declined?: string; error?: { message: string }; keys: Record<string, string[]>; frames: Frame[]; kinds: string[] }

const [basePath, candPath, ...rest] = process.argv.slice(2);
if (!basePath || !candPath) throw new Error("usage: judge.ts <base.json.gz> <candidate.json.gz>");
const flag = (name: string, dflt: number) => (rest.includes(name) ? Number(rest[rest.indexOf(name) + 1]) : dflt);
const VOLTS = flag("--volts", 1e-3);
const RUNT_NS = flag("--runt", 30);
const MAX_SHIFT_NS = flag("--max-shift", 120);
const load = (p: string) => JSON.parse(zlib.gunzipSync(fs.readFileSync(p)).toString("utf8")) as Rec[];
const f64 = (b64: string) => {
  const b = Buffer.from(b64, "base64");
  const out = new Float64Array(b.length / 8);
  for (let i = 0; i < out.length; i++) out[i] = b.readDoubleLE(i * 8);
  return out;
};
const NS = 1e-9;
// The kinds whose core timing R167 phase 2 moves against the base (130dc7f, phase 1 already in).
const MOVED = ["74ls00", "74ls04", "74ls08", "74ls32", "74ls86", "74ls283", "74ls153", "74ls47", "74hc14", "74hc138"];

/**
 * Ruled divergences (R167 (c), coordinator ruling DLY2b 2026-12-13): a node that may pass --volts on the named boards
 * only, up to `boundV`, because the measured cause is the ruled delay and nothing else. Every other node, the digital
 * slots at every reading and the edges are still judged as above.
 */
const RULED: readonly { id: string; boards: RegExp; node: string; boundV: number; maxShiftNs: number; why: string }[] = [
  {
    id: "r167-phase2-74hc14-rc-oscillator-phase",
    // Fixtures 19/21/22/23/24/26 at both frame rates: the 74HC14 RC relaxation oscillator (10 k, 100 nF), whose RC
    // node (r1.b, c1.a, u1.1a) is n2 on each.
    boards: /^(19-74hc14-relaxation-oscillator|21-74ls245-oe-toggle|22-74ls157-strobe-toggle|23-74ls245-dir-flip|24-74ls161-counter|26-74hc74-divide-by-two)@(60Hz|1ms)$/,
    node: "n2",
    // DLY2b, measured on fixture 19 (ship-logs/dly2/osc-core.log): period 919877.502 ns at the base's 15 ns, 919867.535
    // ns at the table's 12 ns (3.32 ns of period per ns of tpd), the same 326 cycles in 0.3 s; the candidate with the
    // 74HC14 forced to 15 ns records bit-identical to the base on all 12 boards. The phase drift at 0.1 s is 1076.5
    // ns; at the capacitor's steepest slope ((5 - 1.6) V / 1 ms) that is 3.66 mV, the bound.
    boundV: 3.7e-3,
    // The same drift moves every edge the oscillator clocks: about -10 ns a cycle (-3, -8.6, -13, -18.5 ... ns), 108
    // cycles in the 0.1 s run, so the last edge sits ~1077 ns early. Edge counts and values stay as strict as anywhere.
    maxShiftNs: 1100,
    why: "74HC14 tpd 12 ns (table) vs 15 ns (base): the oscillator's phase drifts, nothing else moves",
  },
];

/** `[t, v, t, v ...]` with every runt pair (two edges closer than RUNT_NS that put the value back) removed. */
function stripRunts(edges: number[]): { kept: number[]; runts: number } {
  const kept: number[] = [];
  let runts = 0;
  for (let k = 0; k < edges.length; k += 2) {
    const n = kept.length;
    if (n >= 4 && edges[k]! - kept[n - 2]! < RUNT_NS * NS && Object.is(edges[k + 1], kept[n - 3])) {
      kept.length = n - 2;
      runts++;
      continue;
    }
    kept.push(edges[k]!, edges[k + 1]!);
  }
  return { kept, runts };
}

const base = new Map(load(basePath).map((r) => [r.name, r]));
const cand = load(candPath);
let failed = 0;
const counts: Record<string, number> = {};
for (const c of cand) {
  const b = base.get(c.name);
  const moves = MOVED.some((k) => c.kinds.includes(k));
  const verdict = (v: string, why = "") => {
    counts[v] = (counts[v] ?? 0) + 1;
    if (v === "FAIL") failed++;
    if (v !== "IDENTICAL" || moves) console.log(`${v.padEnd(11)} ${c.name}${moves ? ` [${MOVED.filter((k) => c.kinds.includes(k)).join(",")}]` : ""} ${why}`);
  };
  if (!b) { verdict("FAIL", "no base run"); continue; }
  if (b.error || c.error) { verdict("FAIL", `error base=${b.error?.message ?? "-"} cand=${c.error?.message ?? "-"}`); continue; }
  if ((b.declined ?? "") !== (c.declined ?? "")) { verdict("FAIL", `declined base=${b.declined ?? "-"} cand=${c.declined ?? "-"}`); continue; }
  if (JSON.stringify(b.keys) !== JSON.stringify(c.keys) || b.frames.length !== c.frames.length) { verdict("FAIL", "keys or reading count differ"); continue; }
  const same = b.frames.every((f, i) => JSON.stringify(f) === JSON.stringify(c.frames[i]));
  if (same) { verdict("IDENTICAL", b.declined ? "(declined both)" : ""); continue; }
  if (!moves) {
    const i = b.frames.findIndex((f, k) => JSON.stringify(f) !== JSON.stringify(c.frames[k]));
    verdict("FAIL", `moved without a MOVED kind (first at reading ${i}, ${b.frames[i]!.label})`);
    continue;
  }
  // Steady state at every reading, analog closeness, per-slot trace values and shifts.
  let why = "";
  let maxDv = 0;
  const bt: number[][] = [], ct: number[][] = [];
  for (let i = 0; i < b.frames.length && !why; i++) {
    const fb = b.frames[i]!, fc = c.frames[i]!;
    if (fb.code !== fc.code) why = `advance code differs at ${fb.label}`;
    else if (fb.digital !== fc.digital) why = `digital slots differ at reading ${i} (${fb.label})`;
    else if (fb.eeprom !== fc.eeprom) why = `EEPROM updates differ at ${fb.label}`;
    const nb = f64(fb.nodeV), nc = f64(fc.nodeV);
    for (let k = 0; k < nb.length; k++) maxDv = Math.max(maxDv, Math.abs(nb[k]! - nc[k]!));
    const tb = f64(fb.trace), tc = f64(fc.trace);
    for (let k = 0; k + 2 < tb.length; k += 3) (bt[tb[k + 1]!] ??= []).push(tb[k]!, tb[k + 2]!);
    for (let k = 0; k + 2 < tc.length; k += 3) (ct[tc[k + 1]!] ??= []).push(tc[k]!, tc[k + 2]!);
  }
  // A ruled node is held to its own bound instead of --volts; every other node to --volts.
  const ruled = RULED.find((r) => r.boards.test(c.name));
  const ruledK = ruled ? c.keys.nodeV.indexOf(ruled.node) : -1;
  let ruledDv = 0;
  if (ruledK >= 0) {
    maxDv = 0;
    for (let i = 0; i < b.frames.length; i++) {
      const nb = f64(b.frames[i]!.nodeV), nc = f64(c.frames[i]!.nodeV);
      for (let k = 0; k < nb.length; k++) {
        const d = Math.abs(nb[k]! - nc[k]!);
        if (k === ruledK) ruledDv = Math.max(ruledDv, d);
        else maxDv = Math.max(maxDv, d);
      }
    }
    if (!why && ruledDv > ruled!.boundV) why = `ruled node ${ruled!.node} differs by ${ruledDv.toExponential(3)} V (> its bound ${ruled!.boundV})`;
  }
  if (!why && maxDv > VOLTS) why = `node voltage differs by ${maxDv.toExponential(3)} V (> ${VOLTS})`;
  const shifts = new Map<number, number>();
  let edges = 0;
  let runts = 0;
  for (let s = 0; s < Math.max(bt.length, ct.length) && !why; s++) {
    const sb = stripRunts(bt[s] ?? []), sc = stripRunts(ct[s] ?? []);
    runts += sb.runts + sc.runts;
    const eb = sb.kept, ec = sc.kept;
    if (eb.length !== ec.length) { why = `slot ${c.keys.digital[s]} has ${eb.length / 2} base edges, ${ec.length / 2} candidate (runts stripped)`; break; }
    for (let k = 0; k < eb.length; k += 2) {
      if (!Object.is(eb[k + 1], ec[k + 1])) { why = `slot ${c.keys.digital[s]} edge ${k / 2} value ${eb[k + 1]} vs ${ec[k + 1]}`; break; }
      const d = Math.round((ec[k]! - eb[k]!) / NS * 10) / 10;
      shifts.set(d, (shifts.get(d) ?? 0) + 1);
      edges++;
    }
  }
  const maxShift = ruledK >= 0 ? ruled!.maxShiftNs : MAX_SHIFT_NS;
  const off = [...shifts.keys()].filter((d) => Math.abs(d) > maxShift);
  if (!why && off.length) why = `edge shifts past ${maxShift} ns: ${off.slice(0, 8).join(", ")} ns`;
  const worst = [...shifts.keys()].reduce((w, d) => (Math.abs(d) > Math.abs(w) ? d : w), 0);
  const hist = [...shifts.entries()].sort((x, y) => y[1] - x[1]).slice(0, 8).map(([d, n]) => `${d}ns x${n}`).join(" ");
  const ruledNote = ruledK >= 0 && ruledDv > VOLTS ? `; ${ruled!.id}: ${ruled!.node} |dV| ${ruledDv.toExponential(2)} V (${ruled!.why})` : "";
  verdict(why ? "FAIL" : ruledNote ? "RULED" : "TIMING-ONLY", `${why ? `${why}; ` : ""}${edges} edges, ${runts} runt pairs, shifts {${hist}}, max |dV| ${maxDv.toExponential(2)} V${ruledNote}${ruledNote ? `, worst shift ${worst} ns` : ""}`);
}
console.log(`summary: ${Object.entries(counts).map(([k, v]) => `${k} ${v}`).join(", ")}; failed ${failed}`);
process.exit(failed ? 1 : 0);
