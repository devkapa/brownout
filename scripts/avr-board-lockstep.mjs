#!/usr/bin/env node
// Lock-step of the core's run-ahead Arduino board (core/src/mcu/avr/board.rs, feature `avr`) against classic's
// ArduinoMcu as the classic engine drives it (W4-AVR phase 1). Classic steps the board in fixed engine steps
// (--h, default the 100 us MCU_H_MAX cap) and sets every non-output pin's input level before each step, as
// SimEngine._sampleArduinoInputs does; the levels are a recorded pattern on D2-D10 that changes every few steps.
// The core's board runs ahead to its next edge or PINx read instead, and at each read sets the levels classic had
// applied by that cycle. Both must give the same pin-edge stream (pin, level, cycle; classic's PinEvent levels:
// High 1, Low 0, Hi-Z null), the same final cycle count and the same data space. The level stream cannot tell Input
// from InputPullUp (both Hi-Z), so the FULL drive state (out-high, out-low, input, input-pullup) is compared too: at
// every classic step end, classic's pinDriveState against the core's last edge before that step's end cycle (an edge's
// cycle is its write's, taken before the writing instruction's own cycles: one AT the end cycle ran in the next step).
//
// Usage: node --import tsx scripts/avr-board-lockstep.mjs [--seconds S] [--h H] [--every N] [image.hex ...]
//   The wasm is the lock-step build: node scripts/avr-lockstep.mjs --build (core/target/avr-lockstep).
//   With no images: brownout's blink, pin_echo (digitalRead/digitalWrite) and analog_digital (A0-A5 as digital pins,
//   pull-up enables that move no level) fixtures. Also prints wall time per simulated second for both.
// Not shipped: scripts/ is outside the package `files` list.
import fs from "node:fs";
import path from "node:path";
import { createRequire } from "node:module";
import { fileURLToPath } from "node:url";

const here = path.dirname(fileURLToPath(import.meta.url));
const repoRoot = path.resolve(here, "..");
const argv = process.argv.slice(2);
const argOf = (name, fallback) => { const i = argv.indexOf(`--${name}`); return i >= 0 && i + 1 < argv.length ? argv[i + 1] : fallback; };
const valued = new Set(["--seconds", "--h", "--every", "--wasm"]);
const images = argv.filter((a, i) => !a.startsWith("--") && !valued.has(argv[i - 1]));
if (images.length === 0) for (const f of ["blink", "pin_echo", "analog_digital"]) images.push(path.join(repoRoot, `test/sim/engine/__fixtures__/${f}.hex`));
const SECONDS = Number(argOf("seconds", "2"));
const H = Number(argOf("h", "1e-4"));
const EVERY = Number(argOf("every", "7"));
const wasmPath = argOf("wasm", path.join(repoRoot, "core/target/avr-lockstep/wasm32-unknown-unknown/release/brownout_core.wasm"));

const { setAvr8Module } = await import(path.join(repoRoot, "src/sim/engine/mcu.ts"));
const { ArduinoMcu, parseIntelHex } = await import(path.join(repoRoot, "src/sim/engine/arduino.ts"));
setAvr8Module(createRequire(path.join(repoRoot, "package.json"))("avr8js"));
const wasm = new WebAssembly.Instance(new WebAssembly.Module(fs.readFileSync(wasmPath)), { env: { bo_host_now_ms: () => 0 } }).exports;
if (!wasm.avr_board_create) { console.error(`${wasmPath} has no avr_board_* exports: rebuild it (node scripts/avr-lockstep.mjs --build)`); process.exit(2); }

const PIN_NAMES = [...Array.from({ length: 14 }, (_, i) => `d${i}`), ...Array.from({ length: 6 }, (_, i) => `a${i}`)];
const INPUT_PINS = [2, 3, 4, 5, 6, 7, 8, 9, 10, 14, 16, 18, 19];
const STATE_LEVEL = [0, 1, null, null]; // PinState Low, High, Input, InputPullUp
const STATE_DRIVE = ["out-low", "out-high", "input", "input-pullup"]; // the same, as classic's pinDriveState names them
const DATA_BYTES = 0x900; // the ATmega328P's data space; avr8js allocates more SRAM than the chip has

/** Pattern of input levels for classic step k: changes every EVERY steps (an LCG, so every pin moves). */
function levelsAt(k) {
  let s = (Math.floor(k / EVERY) * 2654435761 + 12345) >>> 0;
  return INPUT_PINS.map(() => { s = (Math.imul(s, 1103515245) + 12345) >>> 0; return (s >>> 16) & 1; });
}

/** Per-pin level streams with classic's dedupe (a pin's last level starts as null, Hi-Z). */
function normalize(events) {
  const last = new Map();
  const out = [];
  for (const e of events) {
    if ((last.has(e.pin) ? last.get(e.pin) : null) === e.level) continue;
    last.set(e.pin, e.level);
    out.push(`${e.cycle} ${e.pin} ${e.level}`);
  }
  return out;
}

function fnv(bytes) { let h = 0x811c9dc5; for (const b of bytes) { h ^= b; h = Math.imul(h, 0x01000193) >>> 0; } return h; }

let failures = 0;
for (const image of images) {
  const hexText = fs.readFileSync(image, "utf8");
  const name = path.basename(image);

  // ---- classic ----
  const mcu = new ArduinoMcu(hexText);
  const cpu = mcu.cpu;
  const applied = []; // [cycle, pinIndex, level] in application order
  const lastApplied = new Map();
  const classicEvents = [];
  const stepEnds = []; // cpu.cycles at each step's end
  const classicDrive = []; // per step: the 20 pins' pinDriveState, joined
  const steps = Math.round(SECONDS / H);
  let t0 = performance.now();
  for (let k = 0; k < steps; k++) {
    const levels = levelsAt(k);
    INPUT_PINS.forEach((pin, i) => {
      const drive = mcu.pinDriveState(PIN_NAMES[pin]);
      if (drive === "out-high" || drive === "out-low") return;
      mcu.setInputBit(PIN_NAMES[pin], levels[i]);
      if (lastApplied.get(pin) !== levels[i]) { lastApplied.set(pin, levels[i]); applied.push([cpu.cycles, pin, levels[i]]); }
    });
    mcu.step(H);
    for (const e of mcu.getStepPinEvents()) classicEvents.push({ cycle: e.cycle, pin: e.pin, level: e.level });
    stepEnds.push(cpu.cycles);
    classicDrive.push(PIN_NAMES.map((p) => mcu.pinDriveState(p)).join(" "));
  }
  const classicMs = performance.now() - t0;
  const endCycle = cpu.cycles;

  // ---- core run-ahead board ----
  const flash = parseIntelHex(hexText);
  const ptr = wasm.avr_alloc(flash.length);
  new Uint8Array(wasm.memory.buffer, ptr, flash.length).set(flash);
  const b = wasm.avr_board_create(ptr, flash.length);
  wasm.avr_free(ptr, flash.length);
  const edgeBuf = wasm.avr_alloc(3 * 8 * 256);
  const coreEvents = [];
  const drain = () => {
    for (;;) {
      const n = wasm.avr_board_drain_edges(b, edgeBuf, 256);
      const f = new Float64Array(wasm.memory.buffer, edgeBuf, n * 3);
      for (let i = 0; i < n; i++) coreEvents.push({ cycle: f[i * 3], pin: PIN_NAMES[f[i * 3 + 1]], level: STATE_LEVEL[f[i * 3 + 2]], drive: STATE_DRIVE[f[i * 3 + 2]] });
      if (n < 256) return;
    }
  };
  let next = 0; // next entry of `applied` not yet given to the board
  let reads = 0, edges = 0, adcs = 0;
  t0 = performance.now();
  for (;;) {
    const stop = wasm.avr_board_advance(b, endCycle, 1);
    if (stop === 0) break;
    if (stop === 1) { edges++; continue; }
    if (stop === 4) continue; // interrupt inputs changed: nothing to give
    if (stop === 3) { adcs++; continue; } // ADC start: no channel volts in this comparison (classic's stay 0 too)
    reads++;
    const now = wasm.avr_board_cycles(b);
    while (next < applied.length && applied[next][0] <= now) { wasm.avr_board_set_input(b, applied[next][1], applied[next][2]); next++; }
  }
  const coreMs = performance.now() - t0;
  // The levels set since the last read: a host syncs its inputs at the deadline too.
  for (; next < applied.length; next++) wasm.avr_board_set_input(b, applied[next][1], applied[next][2]);
  drain();
  const coreCycles = wasm.avr_board_cycles(b);
  const coreHash = fnv(new Uint8Array(wasm.memory.buffer, wasm.avr_board_data_ptr(b), DATA_BYTES));
  const classicHash = fnv(cpu.data.subarray(0, DATA_BYTES));
  wasm.avr_board_destroy(b);
  wasm.avr_free(edgeBuf, 3 * 8 * 256);

  // The core's drive state at each classic step end, from its edge stream (the board starts all Input, as the
  // ATmega328P's reset state; classic's step 0 state is compared like any other).
  const coreState = PIN_NAMES.map(() => "input");
  let ei = 0, driveDiff = -1;
  for (let k = 0; k < stepEnds.length && driveDiff < 0; k++) {
    while (ei < coreEvents.length && coreEvents[ei].cycle < stepEnds[k]) { const e = coreEvents[ei++]; coreState[PIN_NAMES.indexOf(e.pin)] = e.drive; }
    if (coreState.join(" ") !== classicDrive[k]) driveDiff = k;
  }
  const a = normalize(classicEvents), c = normalize(coreEvents);
  let firstDiff = -1;
  for (let i = 0; i < Math.max(a.length, c.length); i++) if (a[i] !== c[i]) { firstDiff = i; break; }
  const ok = firstDiff < 0 && driveDiff < 0 && coreCycles === endCycle && coreHash === classicHash;
  if (!ok) failures++;
  console.log(`${ok ? "OK  " : "FAIL"} ${name}: ${SECONDS} s at h ${H}: ${a.length} edges classic, ${c.length} core; cycles ${endCycle} / ${coreCycles}; data ${classicHash.toString(16)} / ${coreHash.toString(16)}; ${applied.length} input changes, core stops ${edges} edge + ${reads} read + ${adcs} adc; drive states ${driveDiff < 0 ? "equal" : "DIFFER"} at ${stepEnds.length} step ends`);
  console.log(`     wall per simulated s: classic ArduinoMcu ${(classicMs / SECONDS).toFixed(1)} ms, core board ${(coreMs / SECONDS).toFixed(1)} ms`);
  if (driveDiff >= 0) {
    const cls = classicDrive[driveDiff].split(" ");
    const pins = PIN_NAMES.filter((_, i) => cls[i] !== coreState[i]).map((p) => `${p} classic ${cls[PIN_NAMES.indexOf(p)]} core ${coreState[PIN_NAMES.indexOf(p)]}`);
    console.log(`     first drive-state difference at step ${driveDiff} (cycle ${stepEnds[driveDiff]}): ${pins.join(", ")}`);
    const lo = stepEnds[Math.max(0, driveDiff - 2)], hi = stepEnds[Math.min(stepEnds.length - 1, driveDiff + 2)];
    const near = (ev) => ev.filter((e) => e.cycle >= lo && e.cycle <= hi && cls[PIN_NAMES.indexOf(e.pin)] !== coreState[PIN_NAMES.indexOf(e.pin)]).map((e) => `${e.cycle}:${e.pin}:${e.drive ?? e.level}`).join(" ");
    console.log(`     near: steps ${stepEnds.slice(Math.max(0, driveDiff - 2), driveDiff + 3).join(" ")}; classic ${near(classicEvents)}; core ${near(coreEvents)}; classic states ${classicDrive.slice(Math.max(0, driveDiff - 2), driveDiff + 3).map((d) => d.split(" ")[PIN_NAMES.indexOf(pins[0].split(" ")[0])]).join(" ")}`);
  }
  if (firstDiff >= 0) console.log(`     first edge difference at #${firstDiff}: classic ${a[firstDiff] ?? "(none)"} core ${c[firstDiff] ?? "(none)"}`);
}
process.exit(failures ? 1 : 0);
