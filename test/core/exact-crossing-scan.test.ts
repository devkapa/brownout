/**
 * EXACT-R3 (ruling 53 R3, item 3): a brute-force scan of the closed form as
 * the crossing reference, through the wasm, on three boards whose watched
 * partition takes the exact step (fixtures 129-131 under test/fixtures/core).
 *
 * Each board runs at 1/60 s and 1 ms frames. Every partition commit is read
 * by a host stop there (`advance(t)`, then the published net voltages; how
 * the commits are found without a stop elsewhere: `commitTimes`). A stop at
 * every `nextEventTime()` would not do: a driver commit off the partition is
 * not one of its commits, and a stop there cuts its step (129 and 131 gained
 * a step per edge and 129's trace moved). Every test shows its stops leave
 * the run unchanged: the same board run without them gives bit-identical
 * digital traces, frame-end net voltages, element currents and per-path step
 * counts.
 *
 * Reference, per step between two commits: the exact solution of the linear
 * RC network (resistors, capacitors, the fixed 5 V rail, the 74HC14's output
 * Thevenin when the network holds it, the 1e-12 S node shunts
 * `static_part::NODE_RSHUNT_G`) from the published state at the first
 * commit, by the symmetric generalized eigenproblem (C, G) of the
 * Kron-reduced network. Its watched input is scanned on a 1 ns grid over the
 * step against the Schmitt threshold the reader watches at that commit
 * (catalog V_T+ 2.7 V rising while the input reads low, V_T- 1.6 V falling
 * while it reads high, at the nominal 5 V supply: src/parts/default-parts.json
 * ic-74hc14). Per step the count of reported edges equals the scan's count of
 * crossings, and each edge, less the datasheet propagation delay
 * (`datasheetDataDelayS("74hc14")`, the core's param 12), lies inside the
 * scan's 1 ns cell and within crossingTol of the crossing refined in it:
 * crossingTol = `stepped::CROSS_TOLERANCE_V` (1e-9 V, the stepper's crossing
 * landing tolerance, core/src/solve/stepped.rs) over the input's slope there.
 */
import { readFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { beforeAll, describe, expect, it } from "vitest";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { CoreEngine } from "../../src/core/engine.js";
import { initCore } from "../../src/core/wasm.js";
import { datasheetDataDelayS } from "../../src/parts/datasheet-delays.js";

const FIXTURES = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "../fixtures/core");
const CROSS_TOLERANCE_V = 1e-9; // core/src/solve/stepped.rs CROSS_TOLERANCE_V
const NODE_SHUNT = 1e-12; // core/src/solve/static_part.rs NODE_RSHUNT_G
const VT_PLUS = 2.7, VT_MINUS = 1.6; // ic-74hc14 v_t_plus / v_t_minus at nominal 5 V
const IO_MAX = 0.02; // ic-74hc14 io_max: output resistance vs / (4 io_max) (core/src/digital/power.rs ic_power)
const GRID = 1e-9;

beforeAll(async () => {
  await initCore();
});

interface Board { file: string; durationS: number; readers: [input: string, output: string][]; twiceInAFrame: boolean }
const BOARDS: Board[] = [
  { file: "129-74hc14-rc-pulse-twice-in-a-frame", durationS: 0.02, readers: [["1a", "1y"]], twiceInAFrame: true },
  { file: "130-74hc14-two-pole-rc-oscillator", durationS: 0.034, readers: [["1a", "1y"]], twiceInAFrame: true },
  { file: "131-74hc14-power-on-delay-two-readers", durationS: 0.034, readers: [["1a", "1y"], ["2a", "2y"]], twiceInAFrame: false },
];

type Trace = { t: number; key: string; value: number }[];
interface Run { trace: Trace; frames: { netV: Record<string, number>; elementI: Record<string, number> }[]; paths: number[]; commits: { t: number; netV: Record<string, number> }[] }

/**
 * The board run in frames of `frame`, with a host stop (`advance` then the
 * published net voltages) at each of `stops` (each inside its frame).
 */
function run(circuit: SimCircuit, frame: number, durationS: number, stops: readonly number[]): Run {
  const e = new CoreEngine();
  e.load(structuredClone(circuit));
  e.enableTrace(true);
  const out: Run = { trace: [], frames: [], paths: [], commits: [{ t: 0, netV: { ...e.getNetV() } }] };
  const n = Math.round(durationS / frame);
  let next = 0;
  for (let k = 1; k <= n; k++) {
    const end = k * frame;
    while (next < stops.length && stops[next]! < end) {
      e.advance(stops[next]!);
      out.commits.push({ t: stops[next]!, netV: { ...e.getNetV() } });
      next++;
    }
    e.advance(end);
    out.commits.push({ t: end, netV: { ...e.getNetV() } });
    out.frames.push({ netV: { ...e.getNetV() }, elementI: { ...e.getElementI() } });
  }
  out.trace = e.readTrace();
  out.paths = e.statCounters(71).slice(30, 50);
  e.dispose();
  return out;
}

/** Stepped steps taken by the time the run, stopped at `stops`, reaches `t` (stat 10). */
function stepsBy(circuit: SimCircuit, frame: number, stops: readonly number[], t: number): number {
  const e = new CoreEngine();
  e.load(structuredClone(circuit));
  for (const s of [...stops.filter((x) => x < t), t]) {
    for (let k = Math.floor(e.simTime / frame + 1e-9) + 1; k * frame < s; k++) e.advance(k * frame);
    e.advance(s);
  }
  const n = e.statCounters(11)[10]!;
  e.dispose();
  return n;
}

/**
 * The run's own partition commits inside the frames, read without changing
 * it. The next event (`nextEventTime()`) is a commit of the run when it is a
 * stepped partition's step end, or a driver commit on a net the watched
 * partition holds (`onPartitionDrivers`: the partition restarts there). A
 * driver commit OFF the partition is not one of its commits, and a stop there
 * would cut its step; the partition's next commit X past it is then found
 * without stopping before it: a run stopped at s in (driver, frame end) has
 * taken one stepped step past the last commit for every s <= X and two for
 * s > X, so X is the largest such s (bisection to adjacent doubles). The
 * caller proves the stops leave the run bit-identical.
 */
function commitTimes(circuit: SimCircuit, frame: number, durationS: number, onPartitionDrivers: boolean): number[] {
  const stops: number[] = [];
  const e = new CoreEngine();
  e.load(structuredClone(circuit));
  const n = Math.round(durationS / frame);
  for (let k = 1; k <= n; k++) {
    const end = k * frame;
    for (let guard = 0; ; guard++) {
      expect(guard).toBeLessThan(100_000);
      const t = e.nextEventTime();
      if (!(t < end) || !(t > e.simTime)) break;
      if (onPartitionDrivers || t < e.nextDigitalDueTime()) {
        e.advance(t);
        stops.push(t);
        continue;
      }
      const base = e.statCounters(11)[10]!;
      if (stepsBy(circuit, frame, stops, end) <= base + 1) break;
      let [lo, hi] = [t, end];
      while (true) {
        const mid = 0.5 * (lo + hi);
        if (mid <= lo || mid >= hi) break;
        if (stepsBy(circuit, frame, stops, mid) <= base + 1) lo = mid;
        else hi = mid;
      }
      e.advance(lo);
      stops.push(lo);
    }
    e.advance(end);
  }
  e.dispose();
  return stops;
}

// ---- the closed form of the board's linear network ----------------------

type Mat = number[][];
const zeros = (r: number, c: number): Mat => Array.from({ length: r }, () => new Array<number>(c).fill(0));
function solve(a: Mat, b: Mat): Mat {
  const n = a.length, m = b[0]!.length;
  const A = a.map((row, i) => [...row, ...b[i]!]);
  for (let c = 0; c < n; c++) {
    let p = c;
    for (let r = c + 1; r < n; r++) if (Math.abs(A[r]![c]!) > Math.abs(A[p]![c]!)) p = r;
    [A[c], A[p]] = [A[p]!, A[c]!];
    for (let r = 0; r < n; r++) {
      if (r === c) continue;
      const f = A[r]![c]! / A[c]![c]!;
      for (let k = c; k < n + m; k++) A[r]![k]! -= f * A[c]![k]!;
    }
  }
  return A.map((row, i) => row.slice(n).map((v) => v / row[i]!));
}
const mul = (a: Mat, b: Mat): Mat => a.map((row) => b[0]!.map((_, j) => row.reduce((s, v, k) => s + v * b[k]![j]!, 0)));
const tr = (a: Mat): Mat => a[0]!.map((_, j) => a.map((row) => row[j]!));
function cholesky(a: Mat): Mat {
  const n = a.length, l = zeros(n, n);
  for (let i = 0; i < n; i++)
    for (let j = 0; j <= i; j++) {
      let s = a[i]![j]!;
      for (let k = 0; k < j; k++) s -= l[i]![k]! * l[j]![k]!;
      l[i]![j] = i === j ? Math.sqrt(s) : s / l[j]![j]!;
    }
  return l;
}
/** Cyclic Jacobi on a symmetric matrix: eigenvalues and the orthogonal Q (columns). */
function jacobi(m: Mat): { lambda: number[]; q: Mat } {
  const n = m.length, a = m.map((r) => [...r]), q: Mat = zeros(n, n).map((r, i) => r.map((_, j): number => (i === j ? 1 : 0)));
  for (let sweep = 0; sweep < 100; sweep++) {
    let off = 0;
    for (let i = 0; i < n; i++) for (let j = i + 1; j < n; j++) off += a[i]![j]! ** 2;
    if (off < 1e-60) break;
    for (let p = 0; p < n; p++)
      for (let r = p + 1; r < n; r++) {
        if (a[p]![r] === 0) continue;
        const th = (a[r]![r]! - a[p]![p]!) / (2 * a[p]![r]!);
        const t = Math.sign(th || 1) / (Math.abs(th) + Math.sqrt(th * th + 1));
        const c = 1 / Math.sqrt(t * t + 1), s = t * c;
        for (let k = 0; k < n; k++) {
          const [akp, akr] = [a[k]![p]!, a[k]![r]!];
          a[k]![p] = c * akp - s * akr;
          a[k]![r] = s * akp + c * akr;
        }
        for (let k = 0; k < n; k++) {
          const [apk, ark] = [a[p]![k]!, a[r]![k]!];
          a[p]![k] = c * apk - s * ark;
          a[r]![k] = s * apk + c * ark;
        }
        for (let k = 0; k < n; k++) {
          const [qkp, qkr] = [q[k]![p]!, q[k]![r]!];
          q[k]![p] = c * qkp - s * qkr;
          q[k]![r] = s * qkp + c * qkr;
        }
      }
  }
  return { lambda: a.map((r, i) => r[i]!), q };
}

/** A net's voltage over a step as c0 + sum w_i e^(-lambda_i tau). */
interface Form { c0: number; w: number[]; lambda: number[] }
const evalForm = (f: Form, t: number) => f.w.reduce((s, w, i) => s + w * Math.exp(-f.lambda[i]! * t), f.c0);
const slope = (f: Form, t: number) => f.w.reduce((s, w, i) => s - f.lambda[i]! * w * Math.exp(-f.lambda[i]! * t), 0);

interface Net { fixed: Map<string, number>; unknown: string[]; g: Mat; i0: number[]; c: Mat; outputs: { net: string; drive: string }[] }

/** The board's linear network over the engine's own nets (`getNetIdForPin`), the IC's outputs left to `driveForms`. */
function network(circuit: SimCircuit, e: CoreEngine, outputPins: string[]): Net {
  const net = (c: string, p: string) => e.getNetIdForPin(c, p)!;
  const fixed = new Map<string, number>();
  for (const comp of circuit.components) {
    if (comp.kind === "voltage_source") {
      fixed.set(net(comp.id, "neg"), 0);
      fixed.set(net(comp.id, "pos"), Number(comp.params.voltage));
    }
  }
  const names = new Set<string>();
  for (const comp of circuit.components) if (comp.kind === "resistor" || comp.kind === "capacitor") for (const p of ["a", "b"]) names.add(net(comp.id, p));
  for (const p of outputPins) names.add(net("u1", p));
  const unknown = [...names].filter((n) => !fixed.has(n));
  const at = new Map(unknown.map((n, k) => [n, k]));
  const g = zeros(unknown.length, unknown.length), c = zeros(unknown.length, unknown.length), i0 = new Array<number>(unknown.length).fill(0);
  const stamp = (m: Mat, a: string, b: string, y: number) => {
    const [ia, ib] = [at.get(a), at.get(b)];
    if (ia !== undefined) m[ia]![ia]! += y;
    if (ib !== undefined) m[ib]![ib]! += y;
    if (ia !== undefined && ib !== undefined) { m[ia]![ib]! -= y; m[ib]![ia]! -= y; }
    if (m === g) {
      if (ia !== undefined && ib === undefined) i0[ia]! += y * fixed.get(b)!;
      if (ib !== undefined && ia === undefined) i0[ib]! += y * fixed.get(a)!;
    }
  };
  for (const comp of circuit.components) {
    if (comp.kind === "resistor") stamp(g, net(comp.id, "a"), net(comp.id, "b"), 1 / Number(comp.params.resistance));
    if (comp.kind === "capacitor") stamp(c, net(comp.id, "a"), net(comp.id, "b"), Number(comp.params.capacitance));
  }
  for (let k = 0; k < unknown.length; k++) g[k]![k]! += NODE_SHUNT;
  return { fixed, unknown, g, i0, c, outputs: outputPins.map((p) => ({ net: net("u1", p), drive: p })) };
}

/** Each watched net's closed form over a step from the published `netV`, the outputs high or low as published. */
function forms(nw: Net, netV: Record<string, number>, vcc: number, watched: string[]): Form[] {
  const g = nw.g.map((r) => [...r]), i0 = [...nw.i0];
  const at = new Map(nw.unknown.map((n, k) => [n, k]));
  const rOut = vcc / (4 * IO_MAX);
  for (const o of nw.outputs) {
    const k = at.get(o.net)!;
    g[k]![k]! += 1 / rOut;
    if (netV[o.net]! > vcc / 2) i0[k]! += vcc / rOut;
  }
  const S = nw.unknown.map((_, k) => k).filter((k) => nw.c[k]!.some((v) => v !== 0));
  const Q = nw.unknown.map((_, k) => k).filter((k) => !S.includes(k));
  const sub = (m: Mat, r: number[], c: number[]) => r.map((i) => c.map((j) => m[i]![j]!));
  const col = (v: number[], r: number[]) => r.map((i) => [v[i]!]);
  // x_Q = Gqq^-1 (I_Q - Gqs x_S): the Kron-reduced network on the capacitor nets.
  const [gss, gsq, gqs, gqq] = [sub(g, S, S), sub(g, S, Q), sub(g, Q, S), sub(g, Q, Q)];
  const kq = Q.length ? solve(gqq, gqs) : [], iq = Q.length ? solve(gqq, col(i0, Q)) : [];
  const gr = Q.length ? gss.map((row, i) => row.map((v, j) => v - mul(gsq, kq)[i]![j]!)) : gss;
  const ir = Q.length ? col(i0, S).map((v, i) => [v[0]! - mul(gsq, iq)[i]![0]!]) : col(i0, S);
  const xinf = solve(gr, ir);
  const l = cholesky(sub(nw.c, S, S)), linv = solve(l, zeros(S.length, S.length).map((r, i) => r.map((_, j) => (i === j ? 1 : 0))));
  const m = mul(mul(linv, gr), tr(linv));
  const sym = m.map((r, i) => r.map((v, j) => 0.5 * (v + m[j]![i]!)));
  const { lambda, q } = jacobi(sym);
  const y0 = S.map((k, i) => [netV[nw.unknown[k]!]! - xinf[i]![0]!]);
  const modal = mul(tr(q), mul(tr(l), y0)); // coordinates of y0
  const back = mul(tr(linv), q); // y(t) = back e^(-lambda t) modal
  return watched.map((name) => {
    const k = at.get(name)!;
    // The watched net as a row over S plus an offset (an algebraic net through Kron).
    let row: number[], off: number;
    const si = S.indexOf(k);
    if (si >= 0) { row = S.map((_, j) => (j === si ? 1 : 0)); off = 0; }
    else { const qi = Q.indexOf(k); row = kq[qi]!.map((v) => -v); off = iq[qi]![0]!; }
    const c0 = off + row.reduce((s, r, j) => s + r * xinf[j]![0]!, 0);
    const w = lambda.map((_, i) => row.reduce((s, r, j) => s + r * back[j]![i]!, 0) * modal[i]![0]!);
    return { c0, w, lambda };
  });
}

/** Every crossing of `th` in direction `rising` on the 1 ns grid over (0, h], as its cell [lo, hi]. */
function scan(f: Form, th: number, rising: boolean, h: number): [number, number][] {
  const out: [number, number][] = [];
  const n = Math.floor(h / GRID);
  let prevT = 0, prev = evalForm(f, 0) - th;
  for (let k = 1; k <= n + 1; k++) {
    const t = k <= n ? k * GRID : h;
    if (t <= prevT) continue;
    const v = evalForm(f, t) - th;
    if (rising ? prev <= 0 && v > 0 : prev >= 0 && v < 0) out.push([prevT, t]);
    prev = v;
    prevT = t;
  }
  return out;
}
function refine(f: Form, th: number, lo: number, hi: number): number {
  const s = Math.sign(evalForm(f, lo) - th);
  for (let k = 0; k < 200 && hi - lo > 0; k++) {
    const m = 0.5 * (lo + hi);
    if (m <= lo || m >= hi) break;
    if (Math.sign(evalForm(f, m) - th) === s) lo = m;
    else hi = m;
  }
  return 0.5 * (lo + hi);
}

const same = (a: unknown, b: unknown) => JSON.stringify(a, (_, v: unknown) => (typeof v === "number" ? (Object.is(v, -0) ? "-0" : v.toString()) : v)) === JSON.stringify(b, (_, v: unknown) => (typeof v === "number" ? (Object.is(v, -0) ? "-0" : v.toString()) : v));

describe("EXACT-R3: every reported edge on the exact step against a 1 ns scan of the closed form (wasm)", () => {
  const tpd = datasheetDataDelayS("74hc14");
  for (const board of BOARDS) {
    for (const [label, frame] of [["1/60 s", 1 / 60], ["1 ms", 1e-3]] as const) {
      it(`${board.file} at ${label} frames`, () => {
        expect(tpd, "the 74HC14's datasheet delay").toBeDefined();
        const circuit = JSON.parse(readFileSync(path.join(FIXTURES, `${board.file}.sim.json`), "utf8")) as SimCircuit;
        const onPartition = circuit.wires.some((w) => (w.from_component === "u1" && w.from_pin === "1y") || (w.to_component === "u1" && w.to_pin === "1y"));
        const plain = run(circuit, frame, board.durationS, []);
        const read = run(circuit, frame, board.durationS, commitTimes(circuit, frame, board.durationS, onPartition));
        // The commit reads do not change the run, bit for bit.
        expect(same(read.trace, plain.trace), "digital trace with and without the commit reads").toBe(true);
        expect(same(read.frames, plain.frames), "frame-end net voltages and element currents with and without the reads").toBe(true);
        expect(read.paths, "per-path partition and step counts with and without the reads").toEqual(plain.paths);
        // The watched partition takes the exact step (census path 0).
        expect(read.paths[0]!, "exact steps").toBeGreaterThan(0);
        expect(read.paths[2]! + read.paths[3]!, "no extrapolated trapezoid / TR-BDF2 steps").toBe(0);

        const e = new CoreEngine();
        e.load(structuredClone(circuit));
        const nw = network(circuit, e, onPartition ? ["1y"] : []);
        const vcc = 5;
        const report: string[] = [];
        let worstRatio = 0;
        for (const [input, output] of board.readers) {
          const inNet = e.getNetIdForPin("u1", input)!;
          const key = `u1/${output}`;
          // The output at load (the input at rest reads low: 1Y high); the trace records changes only.
          let last = e.digitalState[key]!;
          expect(last, `${key} at load`).toBe(1);
          const edges: { t: number; rising: boolean }[] = [];
          for (const ev of read.trace.filter((x) => x.key === key)) {
            if (ev.value !== last) edges.push({ t: ev.t - tpd!, rising: ev.value === 0 });
            last = ev.value;
          }
          // The input reads high once an edge set the output low; it starts low (the board starts at rest).
          let readsHigh = false;
          let matched = 0;
          for (let k = 0; k + 1 < read.commits.length; k++) {
            const [c0, c1] = [read.commits[k]!, read.commits[k + 1]!];
            const h = c1.t - c0.t;
            if (!(h > 0)) continue;
            const f = forms(nw, c0.netV, vcc, [inNet])[0]!;
            expect(Math.abs(evalForm(f, 0) - c0.netV[inNet]!), `closed form at the commit ${c0.t}`).toBeLessThan(1e-12);
            const th = readsHigh ? VT_MINUS : VT_PLUS;
            const cells = scan(f, th, !readsHigh, h);
            const inStep = edges.filter((x) => x.t > c0.t + 1e-15 && x.t <= c1.t + 1e-15);
            expect(inStep.length, `${input} step ${c0.t}..${c1.t}: edges vs the scan's crossings ${JSON.stringify(cells)}; edges near ${JSON.stringify(edges.filter((x) => Math.abs(x.t - c1.t) < 1e-3).map((x) => x.t))}; ${read.commits.slice(Math.max(0, k - 2), k + 4).map((c) => c.t).join(" ")}`).toBe(cells.length);
            for (const [j, edge] of inStep.entries()) {
              const [lo, hi] = cells[j]!;
              expect(edge.rising, `${input} edge at ${edge.t}: direction`).toBe(!readsHigh);
              const tau = edge.t - c0.t;
              const star = refine(f, th, lo, hi);
              const tol = CROSS_TOLERANCE_V / Math.abs(slope(f, star));
              expect(tau, `${input} edge at ${edge.t}: inside the scan's cell`).toBeGreaterThanOrEqual(lo - tol);
              expect(tau, `${input} edge at ${edge.t}: inside the scan's cell`).toBeLessThanOrEqual(hi + tol);
              expect(Math.abs(tau - star), `${input} edge at ${edge.t}: within crossingTol ${tol.toExponential(3)} s of the scan's crossing`).toBeLessThanOrEqual(tol);
              worstRatio = Math.max(worstRatio, Math.abs(tau - star) / tol);
              report.push(`${input} ${edge.rising ? "up" : "dn"} t ${edge.t.toFixed(12)} off ${(tau - star).toExponential(3)} s tol ${tol.toExponential(3)} s`);
              matched++;
              readsHigh = !readsHigh;
            }
          }
          expect(matched, `${input}: every edge was judged`).toBe(edges.length);
          expect(edges.length, `${input}: the board crosses`).toBeGreaterThan(0);
          if (board.twiceInAFrame) {
            const perFrame = new Map<number, number>();
            for (const x of edges) perFrame.set(Math.floor(x.t * 60), (perFrame.get(Math.floor(x.t * 60)) ?? 0) + 1);
            expect(Math.max(...perFrame.values()), `${input}: two crossings inside one 1/60 s frame`).toBeGreaterThanOrEqual(2);
          }
        }
        e.dispose();
        if (process.env.EXACT_SCAN_REPORT) process.stdout.write(`${board.file} ${label}: commits ${read.commits.length} exact steps ${read.paths[0]} worst ${worstRatio.toFixed(3)} x tol\n  ${report.join("\n  ")}\n`);
      }, 120_000);
    }
  }
});
