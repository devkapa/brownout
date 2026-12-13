/**
 * DLY1B per-board judge, recorder half. Records every identity run (the two ideal SAP-1 boards and every fixture at
 * 60 Hz and 1 ms frames, default load options) with THIS tree's compiler (src/core/compile) and the given wasm, and
 * writes the recordings to a gzipped JSON file. The same file is copied into a base tree (git archive of the base
 * commit) so the base recording uses the base's own compiler; scripts/dly/judge.ts compares the two.
 *
 * Usage: tsx <tree>/scripts/dly/judge-record.ts <wasm> <boardsDir> <out.json.gz> [--sap1-seconds 3] [--fixture-seconds 0.1]
 */
import fs from "node:fs";
import path from "node:path";
import zlib from "node:zlib";
import { fileURLToPath } from "node:url";
import type { SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { compileWasm, installWasm, recordRun, type PhaseSpec, type Recording, type RunSpec } from "../perf/identity-lib.js";
import { loadSap1, sap1BoardFiles } from "../perf/boards.js";

const [wasmPath, boardsDir, outPath, ...rest] = process.argv.slice(2);
if (!wasmPath || !boardsDir || !outPath) throw new Error("usage: judge-record.ts <wasm> <boardsDir> <out.json.gz>");
const opt = (name: string, d: number) => {
  const i = rest.indexOf(name);
  return i >= 0 ? Number(rest[i + 1]) : d;
};
const sap1Seconds = opt("--sap1-seconds", 3);
const fixtureSeconds = opt("--fixture-seconds", 0.1);
const repoRoot = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..", "..");
const FIXTURE_DIR = path.join(repoRoot, "test", "fixtures", "core");

const specs: { spec: RunSpec; kinds: string[] }[] = [];
for (const { name, file } of sap1BoardFiles({ boardsDir })) {
  const circuit = loadSap1(file);
  specs.push({ spec: { name, circuit, frameS: 1 / 60, seconds: sap1Seconds, bench: circuit.bench }, kinds: circuit.components.map((c) => c.kind) });
}
for (const file of fs.readdirSync(FIXTURE_DIR).filter((f) => f.endsWith(".sim.json")).sort()) {
  const base = file.replace(/\.sim\.json$/, "");
  const circuit = JSON.parse(fs.readFileSync(path.join(FIXTURE_DIR, file), "utf8")) as SimCircuit;
  const sidecarPath = path.join(FIXTURE_DIR, `${base}.expected.json`);
  const sidecar = (fs.existsSync(sidecarPath) ? JSON.parse(fs.readFileSync(sidecarPath, "utf8")) : {}) as { durationS?: number; phases?: PhaseSpec[] };
  for (const [suffix, frameS] of [["@60Hz", 1 / 60], ["@1ms", 1e-3]] as const) {
    specs.push({
      spec: { name: `${base}${suffix}`, circuit, frameS, seconds: Math.max(fixtureSeconds, sidecar.durationS ?? 0), ...(sidecar.phases ? { phases: sidecar.phases } : {}) },
      kinds: circuit.components.map((c) => c.kind),
    });
  }
}

const f64 = (a: Float64Array) => Buffer.from(a.buffer, a.byteOffset, a.byteLength).toString("base64");
const module = await compileWasm(new Uint8Array(fs.readFileSync(wasmPath)));
const out: unknown[] = [];
for (const { spec, kinds } of specs) {
  let rec: Recording;
  try {
    await installWasm(module);
    rec = recordRun(spec);
  } catch (err) {
    rec = { name: spec.name, error: { reading: 0, label: "record", message: String(err), isTrap: false }, keys: { nodeV: [], deviceI: [], digital: [], channel: [] }, frames: [], stats: [], cpuMs: 0 };
  }
  out.push({
    ...rec,
    kinds: [...new Set(kinds)].sort(),
    frames: rec.frames.map((f) => ({ ...f, nodeV: f64(f.nodeV), deviceI: f64(f.deviceI), digital: f64(f.digital), channel: f64(f.channel), trace: f64(f.trace), eeprom: f64(f.eeprom) })),
  });
  process.stdout.write(`${spec.name} ${rec.error ? `ERROR ${rec.error.message}` : rec.declined ? "declined" : `${rec.frames.length} readings`}\n`);
}
fs.writeFileSync(outPath, zlib.gzipSync(JSON.stringify(out)));
console.log(`wrote ${out.length} runs to ${outPath}`);
