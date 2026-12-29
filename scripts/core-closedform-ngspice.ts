/**
 * EXACT-R0: writes test/core/closedform/ngspice-usb-led.json, the ngspice reference of the closed-form gate's
 * USB-LED cases (cases.ts usbLedSpec / usbLedDeck): each probe's readings and the tail on a 201-point grid, read by
 * `meas tran ... find ... at=` from one transient per case. The reference is committed, so the gate needs no ngspice.
 *
 *   pnpm exec tsx scripts/core-closedform-ngspice.ts <work dir>      (NGSPICE_BIN overrides the binary)
 *
 * The decks and ngspice's output go in <work dir> (kept, for the record).
 */
import { spawnSync } from "node:child_process";
import { mkdirSync, writeFileSync } from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";
import { USB_LED_READINGS, USB_LED_SPECS, usbLedDeck, usbLedSpec } from "../test/core/closedform/cases.js";

const work = process.argv[2];
if (!work) {
  console.error("usage: tsx scripts/core-closedform-ngspice.ts <work dir>");
  process.exit(1);
}
mkdirSync(work, { recursive: true });
const bin = process.env.NGSPICE_BIN ?? "ngspice";
const version = (spawnSync(bin, ["--version"], { encoding: "utf8" }).stdout ?? "").split("\n").find((l) => /ngspice-\d+/.test(l))?.trim() ?? "unknown";
const VEC: Record<(typeof USB_LED_READINGS)[number], string> = { "c.a": "v(ca)", c: "i(vic)", "uno.5v": "v(v5)", led: "i(vil)" };
const out: Record<string, unknown> = {};
for (const [id, tau, toggle] of USB_LED_SPECS) {
  const spec = usbLedSpec(id, tau, toggle);
  const { deck, shift } = usbLedDeck(spec);
  const t0 = spec.fall, dt = (5 * tau) / 200;
  const times = [...spec.probes.map((p) => p.t), ...Array.from({ length: 201 }, (_, k) => t0 + k * dt)];
  const meas = times.flatMap((t, j) => USB_LED_READINGS.map((r, q) => `meas tran m${j}_${q} find ${VEC[r]} at=${(t - shift).toPrecision(17)}`));
  // meas echoes 6 digits; each result printed again under numdgt=15 is the one read (the later line wins).
  const prints = times.flatMap((_, j) => USB_LED_READINGS.map((_r, q) => `print m${j}_${q}`));
  const full = deck.replace(/\.end\n$/, [".control", "set numdgt=15", "run", ...meas, ...prints, "quit", ".endc", ".end", ""].join("\n"));
  const deckPath = path.join(work, `${id}.cir`);
  writeFileSync(deckPath, full);
  const run = spawnSync(bin, ["-b", deckPath], { cwd: work, encoding: "utf8", timeout: 600_000, maxBuffer: 64 << 20 });
  writeFileSync(path.join(work, `${id}.out`), `${run.stdout}\n${run.stderr}`);
  if (run.status !== 0) throw new Error(`ngspice exited ${String(run.status)} on ${id}`);
  const got = new Map<string, number>();
  for (const m of run.stdout.matchAll(/^(m\d+_\d+)\s*=\s*([-+0-9.eE]+)/gm)) got.set(m[1]!, Number(m[2]));
  const read = (j: number, q: number) => {
    const v = got.get(`m${j}_${q}`);
    if (v === undefined || !Number.isFinite(v)) throw new Error(`${id}: no meas m${j}_${q}`);
    return v;
  };
  const probes: Record<string, Record<string, number>> = {};
  spec.probes.forEach((p, j) => (probes[p.label] = Object.fromEntries(USB_LED_READINGS.map((r, q) => [r, read(j, q)]))));
  const n = spec.probes.length;
  const grid: Record<string, unknown> = { t0, dt };
  USB_LED_READINGS.forEach((r, q) => (grid[r] = Array.from({ length: 201 }, (_, k) => read(n + k, q))));
  out[id] = { id, deck, ngspiceVersion: version, probes, grid };
  console.log(`${id}: ${n} probes, grid 201`);
}
const dest = fileURLToPath(new URL("../test/core/closedform/ngspice-usb-led.json", import.meta.url));
writeFileSync(dest, `${JSON.stringify(out)}\n`);
console.log(`wrote ${dest}`);
