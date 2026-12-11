/**
 * W4AVR-35 (W4-AVR phase 5a): writes the Arduino corpus boards, test/fixtures/arduino-corpus/<name>.sim.json plus
 * <name>.expected.json (the sidecar shape test/fixtures/core uses: `durationS`, `phases`; and `serialIn`, text typed
 * into a board's serial port at a time, which only scripts/perf/arduino-corpus.ts replays).
 *
 * The corpus: brownout's nine original fixture sketches (test/sim/engine/__fixtures__: blink, hd44780_hello,
 * max7219_frame, servo_precision, shift_byte, shiftout_595, shiftin_165{,_partial,_second}), the ones W4-AVR added
 * (analog_digital, pin_echo, nano_idle, adc_bits, int_edges, pcint_b, busy_int, busy_noint, pwm_levels, tone_pin,
 * busy_serial), and devolt's firmware examples (apps/sim/lib/firmware: blink, traffic-light, button-led, rgb-cycle,
 * plus its pwm_half fixture), each on an Uno or a Nano wired as an app user would: LEDs through 220 ohm, buttons
 * with a pull resistor pressed on a schedule, a pot on an analog pin, the parts the sketch drives.
 *
 * Usage: pnpm exec tsx scripts/perf/arduino-corpus-gen.ts [--devolt <devolt checkout>]
 * Not shipped: scripts/ is outside the package `files` list.
 */
import fs from "node:fs";
import path from "node:path";
import { fileURLToPath } from "node:url";

const repoRoot = path.resolve(path.dirname(fileURLToPath(import.meta.url)), "..", "..");
const argv = process.argv.slice(2);
const devoltAt = argv.indexOf("--devolt");
/** The sibling devolt checkout: next to this repo, or next to the main checkout when this is a .claude/worktrees tree. */
const DEVOLT = devoltAt >= 0 ? argv[devoltAt + 1]! : [path.resolve(repoRoot, "..", "devolt"), path.resolve(repoRoot, "..", "..", "..", "..", "devolt")].find((d) => fs.existsSync(d))!;
const OUT = path.join(repoRoot, "test", "fixtures", "arduino-corpus");
const FIX = path.join(repoRoot, "test", "sim", "engine", "__fixtures__");

type Board = "arduino_uno" | "arduino_nano";
interface Part { id: string; kind: string; catalogUid?: string; pins: { id: string }[]; params: Record<string, number | string> }
interface Wire { from_component: string; from_pin: string; to_component: string; to_pin: string }
interface Phase { set?: { id: string; params: Record<string, number | string> }[]; durationS: number }
interface Entry { name: string; board: Board; hex: string; parts: Part[]; wires: Wire[]; phases?: Phase[]; durationS: number; serialIn?: { t: number; text: string }[]; note: string }

const boardPins = (kind: Board): string[] => {
  const analog = kind === "arduino_nano" ? 8 : 6;
  return ["5v", "gnd", ...Array.from({ length: 14 }, (_, i) => `d${i}`), ...Array.from({ length: analog }, (_, i) => `a${i}`)];
};
const w = (a: string, ap: string, b: string, bp: string): Wire => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
const p = (id: string, kind: string, pins: string[], params: Record<string, number | string> = {}, catalogUid?: string): Part =>
  ({ id, kind, ...(catalogUid ? { catalogUid } : {}), pins: pins.map((x) => ({ id: x })), params });
const VF: Record<string, number> = { red: 1.8, yellow: 2.0, green: 2.2, blue: 3.0 };

/** `pin` -> 220 ohm -> LED -> gnd. */
function led(pin: string, color = "red", ohms = 220): { parts: Part[]; wires: Wire[] } {
  const r = `R_${pin}`;
  const l = `LED_${pin}`;
  return {
    parts: [p(r, "resistor", ["a", "b"], { resistance: ohms }, "resistor"), p(l, "led", ["a", "k"], { color, vf: VF[color]! }, `led-${color}`)],
    wires: [w("U1", pin, r, "a"), w(r, "b", l, "a"), w(l, "k", "U1", "gnd")],
  };
}
/** A push button from `pin` to `to` ("gnd" or "5v"), with a 10k pull the other way when `pull`. */
function button(id: string, pin: string, to: "gnd" | "5v", pull: boolean): { parts: Part[]; wires: Wire[] } {
  const parts = [p(id, "push_button", ["a", "b"], { closed: 0, momentary: 1 }, "switch-push")];
  const wires = [w("U1", pin, id, "a"), w(id, "b", "U1", to)];
  if (pull) {
    parts.push(p(`R_${id}`, "resistor", ["a", "b"], { resistance: 10000 }, "resistor"));
    wires.push(w("U1", pin, `R_${id}`, "a"), w(`R_${id}`, "b", "U1", to === "gnd" ? "5v" : "gnd"));
  }
  return { parts, wires };
}
/**
 * A clock (signal source) into `pin`, referenced to the board's gnd. Its delay keeps every edge off the judge's 100 us
 * step grid: an edge exactly on a step end is a rounding toss on either engine (one step either way), and classic
 * hands a level its step-end solve saw to the MCU for that whole step, so an edge on the grid can reach the sketch
 * before an attachInterrupt made in that step (W4AVR-35 NOTES: int_edges at 2.1 ms).
 */
function clock(id: string, pin: string, frequency: number, delay: number): { parts: Part[]; wires: Wire[] } {
  return {
    parts: [p(id, "clock", ["out", "gnd"], { frequency, duty: 0.5, v_high: 5, v_low: 0, delay })],
    wires: [w(id, "out", "U1", pin), w(id, "gnd", "U1", "gnd")],
  };
}
const join = (...xs: { parts: Part[]; wires: Wire[] }[]): { parts: Part[]; wires: Wire[] } => ({ parts: xs.flatMap((x) => x.parts), wires: xs.flatMap((x) => x.wires) });
/** Press `id` at each [down, up] pair (seconds), as phases. */
function presses(id: string, at: [number, number][], end: number): Phase[] {
  const phases: Phase[] = [];
  let t = 0;
  for (const [down, up] of at) {
    phases.push({ ...(phases.length ? { set: [{ id, params: { closed: 0 } }] } : {}), durationS: down - t });
    phases.push({ set: [{ id, params: { closed: 1 } }], durationS: up - down });
    t = up;
  }
  phases.push({ set: [{ id, params: { closed: 0 } }], durationS: end - t });
  return phases;
}

const HC595 = ["qb", "qc", "qd", "qe", "qf", "qg", "qh", "gnd", "qh2", "/srclr", "srclk", "rclk", "/oe", "ser", "qa", "vcc"];
const HC165 = ["/pl", "cp", "d4", "d5", "d6", "d7", "/q7", "gnd", "ds", "d0", "d1", "d2", "d3", "q7", "cp_inh", "vcc"];
/** A 74HC595 on ser/srclk/rclk with an LED (330 ohm) on each output. */
function hc595(ser: string, srclk: string, rclk: string): { parts: Part[]; wires: Wire[] } {
  const parts = [p("U2", "74hc595", HC595, {}, "ic-74hc595")];
  const wires = [w("U1", "5v", "U2", "vcc"), w("U1", "gnd", "U2", "gnd"), w("U1", "5v", "U2", "/srclr"), w("U1", "gnd", "U2", "/oe"),
    w("U1", ser, "U2", "ser"), w("U1", srclk, "U2", "srclk"), w("U1", rclk, "U2", "rclk")];
  for (const q of ["qa", "qb", "qc", "qd", "qe", "qf", "qg", "qh"]) {
    parts.push(p(`R_${q}`, "resistor", ["a", "b"], { resistance: 330 }, "resistor"), p(`LED_${q}`, "led", ["a", "k"], { color: "red", vf: 1.8 }, "led-red"));
    wires.push(w("U2", q, `R_${q}`, "a"), w(`R_${q}`, "b", `LED_${q}`, "a"), w(`LED_${q}`, "k", "U1", "gnd"));
  }
  return { parts, wires };
}
const LS161 = ["/clr", "clk", "a", "b", "c", "d", "enp", "gnd", "rco", "qd", "qc", "qb", "qa", "/load", "ent", "vcc"];
const CD4511 = ["b", "c", "lt_n", "bl_n", "le", "d", "a", "gnd", "e_out", "d_out", "c_out", "b_out", "a_out", "g_out", "f_out", "vcc"];
const CD4017 = ["q5", "q1", "q0", "q2", "q6", "q7", "q3", "gnd", "q8", "q4", "q9", "co", "clkinh", "clk", "reset", "vcc"];
/** `ic`'s vcc/gnd on the board's 5v/gnd. */
const supply = (ic: string): Wire[] => [w("U1", "5v", ic, "vcc"), w("U1", "gnd", ic, "gnd")];
/** A CD4511 (U3; lt_n/bl_n high) on a common-cathode 7-segment through 330 ohm per segment. `inputs` wires a..d and le. */
function seg7Via4511(inputs: Wire[]): { parts: Part[]; wires: Wire[] } {
  const parts = [p("U3", "cd4511", CD4511, {}, "ic-cd4511"), p("DS1", "seg7_cc", ["a", "b", "c", "d", "e", "f", "g", "dp", "com", "com2"], {}, "seg7-cc")];
  const wires = [...supply("U3"), w("U1", "5v", "U3", "lt_n"), w("U1", "5v", "U3", "bl_n"), ...inputs, w("DS1", "com", "U1", "gnd")];
  for (const s of ["a", "b", "c", "d", "e", "f", "g"]) {
    parts.push(p(`R_${s}`, "resistor", ["a", "b"], { resistance: 330 }, "resistor"));
    wires.push(w("U3", `${s}_out`, `R_${s}`, "a"), w(`R_${s}`, "b", "DS1", s));
  }
  return { parts, wires };
}
/** A 74LS161 (U2, clocked by D2, /CLR on D3, counting always) into the 4511/7-segment (LE low). */
function counter161(): { parts: Part[]; wires: Wire[] } {
  const ctr = { parts: [p("U2", "74ls161", LS161, {}, "ic-74ls161")], wires: [...supply("U2"), w("U1", "d2", "U2", "clk"), w("U1", "d3", "U2", "/clr"),
    w("U1", "5v", "U2", "/load"), w("U1", "5v", "U2", "enp"), w("U1", "5v", "U2", "ent"), ...["a", "b", "c", "d"].map((x) => w("U1", "gnd", "U2", x))] };
  return join(ctr, seg7Via4511([w("U2", "qa", "U3", "a"), w("U2", "qb", "U3", "b"), w("U2", "qc", "U3", "c"), w("U2", "qd", "U3", "d"), w("U1", "gnd", "U3", "le")]));
}
/** A CD4017 (U2; clk D9, reset D10, clkinh low) with an LED (330 ohm) on Q0-Q4. */
function chaser4017(): { parts: Part[]; wires: Wire[] } {
  const parts = [p("U2", "cd4017", CD4017, {}, "ic-cd4017")];
  const wires = [...supply("U2"), w("U1", "d9", "U2", "clk"), w("U1", "d10", "U2", "reset"), w("U1", "gnd", "U2", "clkinh")];
  for (const q of ["q0", "q1", "q2", "q3", "q4"]) {
    parts.push(p(`R_${q}`, "resistor", ["a", "b"], { resistance: 330 }, "resistor"), p(`LED_${q}`, "led", ["a", "k"], { color: "red", vf: 1.8 }, "led-red"));
    wires.push(w("U2", q, `R_${q}`, "a"), w(`R_${q}`, "b", `LED_${q}`, "a"), w(`LED_${q}`, "k", "U1", "gnd"));
  }
  return { parts, wires };
}
/** Three 74HC595s chained QH' -> SER on D11/D12/D8 (EDGEIC's cascade), each with 8 LEDs. */
function cascade595(): { parts: Part[]; wires: Wire[] } {
  const first = hc595("d11", "d12", "d8");
  const parts = [...first.parts];
  const wires = [...first.wires];
  for (const [ic, prev] of [["U4", "U2"], ["U5", "U4"]] as const) {
    parts.push(p(ic, "74hc595", HC595, {}, "ic-74hc595"));
    wires.push(...supply(ic), w("U1", "5v", ic, "/srclr"), w("U1", "gnd", ic, "/oe"), w(prev, "qh2", ic, "ser"), w("U1", "d12", ic, "srclk"), w("U1", "d8", ic, "rclk"));
    for (const q of ["qa", "qb", "qc", "qd", "qe", "qf", "qg", "qh"]) {
      parts.push(p(`R_${ic}${q}`, "resistor", ["a", "b"], { resistance: 330 }, "resistor"), p(`LED_${ic}${q}`, "led", ["a", "k"], { color: "red", vf: 1.8 }, "led-red"));
      wires.push(w(ic, q, `R_${ic}${q}`, "a"), w(`R_${ic}${q}`, "b", `LED_${ic}${q}`, "a"), w(`LED_${ic}${q}`, "k", "U1", "gnd"));
    }
  }
  return { parts, wires };
}
/** A 74HC165 holding 0xB2 on D0-D7 (D8 /PL, D9 CP, Q7 into D10), DS on Q7 when `feedback`, plus the 595 on D11-D13. */
function readback(feedback: boolean): { parts: Part[]; wires: Wire[] } {
  const bits = [0, 1, 0, 0, 1, 1, 0, 1]; // d0..d7: 0xB2 with d7 the MSB
  const wires = [w("U1", "5v", "U3", "vcc"), w("U1", "gnd", "U3", "gnd"), w("U1", "gnd", "U3", "cp_inh"),
    ...bits.map((b, i) => w("U1", b ? "5v" : "gnd", "U3", `d${i}`)),
    w("U1", "d8", "U3", "/pl"), w("U1", "d9", "U3", "cp"), w("U3", "q7", "U1", "d10"),
    feedback ? w("U3", "q7", "U3", "ds") : w("U1", "gnd", "U3", "ds")];
  return join({ parts: [p("U3", "74hc165", HC165, {}, "ic-74hc165")], wires }, hc595("d11", "d12", "d13"));
}

const hexOf = (name: string): string => fs.readFileSync(path.join(FIX, `${name}.hex`), "utf8");
const devoltHex = (rel: string): string => fs.readFileSync(path.join(DEVOLT, rel), "utf8");
const LCD = ["vss", "vdd", "v0", "rs", "rw", "e", "d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7"];

const entries: Entry[] = [
  { name: "blink", board: "arduino_uno", hex: hexOf("blink"), ...led("d13"), durationS: 3, note: "brownout original: D13 at 1 Hz" },
  {
    name: "hd44780_hello", board: "arduino_uno", hex: hexOf("hd44780_hello"), durationS: 2, note: "brownout original: LiquidCrystal 4-bit",
    parts: [p("LCD1", "hd44780", LCD, {}, "hd44780-lcd")],
    wires: [w("U1", "5v", "LCD1", "vdd"), w("U1", "gnd", "LCD1", "vss"), w("U1", "gnd", "LCD1", "v0"), w("U1", "gnd", "LCD1", "rw"),
      w("U1", "d8", "LCD1", "rs"), w("U1", "d9", "LCD1", "e"), ...[4, 5, 6, 7].map((i) => w("U1", `d${i}`, "LCD1", `d${i}`))],
  },
  {
    name: "max7219_frame", board: "arduino_nano", hex: hexOf("max7219_frame"), durationS: 2, note: "brownout original: one MAX7219 frame",
    parts: [p("MX1", "max7219", ["din", "clk", "cs", "vcc", "gnd"], {}, "max7219-matrix")],
    wires: [w("U1", "5v", "MX1", "vcc"), w("U1", "gnd", "MX1", "gnd"), w("U1", "d11", "MX1", "din"), w("U1", "d13", "MX1", "clk"), w("U1", "d10", "MX1", "cs")],
  },
  {
    name: "servo_precision", board: "arduino_uno", hex: hexOf("servo_precision"), durationS: 2, note: "brownout original: servo pulses on D9",
    parts: [p("SV1", "servo", ["sig", "vplus", "gnd"], { idleR: 330, minPulseMs: 1, maxPulseMs: 2, minAngle: 0, maxAngle: 180 }, "servo-sg90")],
    wires: [w("U1", "d9", "SV1", "sig"), w("U1", "5v", "SV1", "vplus"), w("U1", "gnd", "SV1", "gnd")],
  },
  { name: "shift_byte", board: "arduino_nano", hex: hexOf("shift_byte"), ...hc595("d8", "d9", "d9"), durationS: 1, note: "brownout original: 0xB2 bit-banged on D8/D9 into a 595 (RCLK on CLK)" },
  { name: "shiftout_595", board: "arduino_uno", hex: hexOf("shiftout_595"), ...hc595("d11", "d12", "d8"), durationS: 1, note: "brownout original: shiftOut 0xB2 into a 595 with 8 LEDs" },
  { name: "shiftin_165", board: "arduino_uno", hex: hexOf("shiftin_165"), ...readback(false), durationS: 1, note: "brownout original: 165 read back into a 595" },
  { name: "shiftin_165_partial", board: "arduino_nano", hex: hexOf("shiftin_165_partial"), ...readback(false), durationS: 1, note: "brownout original: partial 165 read" },
  { name: "shiftin_165_second", board: "arduino_uno", hex: hexOf("shiftin_165_second"), ...readback(true), durationS: 1, note: "brownout original: second read, DS on Q7" },
  {
    name: "analog_digital", board: "arduino_nano", hex: hexOf("analog_digital"), durationS: 2, note: "W4-AVR: A0-A5 as digital pins",
    ...join(button("SW1", "a0", "gnd", false), button("SW2", "a2", "5v", true), led("a1"), led("a3", "green"), button("SW3", "d2", "gnd", false),
      { parts: [p("R_a4", "resistor", ["a", "b"], { resistance: 10000 }, "resistor")], wires: [w("U1", "a4", "R_a4", "a"), w("R_a4", "b", "U1", "gnd")] }),
    phases: [{ durationS: 0.3 }, { set: [{ id: "SW1", params: { closed: 1 } }], durationS: 0.4 }, { set: [{ id: "SW2", params: { closed: 1 } }], durationS: 0.5 },
      { set: [{ id: "SW1", params: { closed: 0 } }, { id: "SW3", params: { closed: 1 } }], durationS: 0.4 }, { set: [{ id: "SW2", params: { closed: 0 } }], durationS: 0.4 }],
  },
  {
    name: "pin_echo", board: "arduino_uno", hex: hexOf("pin_echo"), durationS: 2, note: "W4-AVR: D2/D3 clocked, D4 button, echoes on D11-D13",
    ...join(clock("CK2", "d2", 50, 0.00135), clock("CK3", "d3", 30, 0.00415), button("SW4", "d4", "5v", true), led("d13"), led("d12", "yellow"), led("d11", "green"),
      { parts: [p("R_d10", "resistor", ["a", "b"], { resistance: 10000 }, "resistor")], wires: [w("U1", "d10", "R_d10", "a"), w("R_d10", "b", "U1", "gnd")] }),
    phases: presses("SW4", [[0.5, 0.9], [1.3, 1.5]], 2),
  },
  { name: "nano_idle", board: "arduino_nano", hex: hexOf("nano_idle"), ...led("d13"), durationS: 2, note: "W4-AVR: empty sketch, idle board" },
  {
    name: "adc_bits", board: "arduino_uno", hex: hexOf("adc_bits"), durationS: 2, note: "W4-AVR: pot on A0, its 10 bits on D2-D11",
    ...join({ parts: [p("POT1", "potentiometer", ["cw", "wiper", "ccw"], { position: 0.25 }, "potentiometer")], wires: [w("U1", "5v", "POT1", "cw"), w("POT1", "wiper", "U1", "a0"), w("POT1", "ccw", "U1", "gnd")] },
      ...[2, 3, 4, 5, 6, 7, 8, 9, 10, 11].map((i) => led(`d${i}`))),
    phases: [{ durationS: 0.6 }, { set: [{ id: "POT1", params: { position: 0.7 } }], durationS: 0.7 }, { set: [{ id: "POT1", params: { position: 0.05 } }], durationS: 0.7 }],
  },
  {
    name: "int_edges", board: "arduino_nano", hex: hexOf("int_edges"), durationS: 2, note: "W4-AVR: INT0 on D2 from a 40 Hz clock, D4 mode button, count on D12/D13",
    ...join(clock("CK2", "d2", 40, 0.00213), button("SW4", "d4", "gnd", false), led("d12"), led("d13")),
    phases: presses("SW4", [[0.7, 1.4]], 2),
  },
  { name: "pcint_b", board: "arduino_uno", hex: hexOf("pcint_b"), ...join(clock("CK8", "d8", 40, 0.00173), led("d7")), durationS: 2, note: "W4-AVR: PCINT0 on D8, toggles D7" },
  { name: "busy_int", board: "arduino_nano", hex: hexOf("busy_int"), ...join(clock("CK2", "d2", 25, 0.00113), clock("CK3", "d3", 60, 0.00337), led("d13")), durationS: 2, note: "W4-AVR: busy loop with a CHANGE ISR on D2" },
  { name: "busy_noint", board: "arduino_uno", hex: hexOf("busy_noint"), ...join(clock("CK3", "d3", 60, 0.00337), led("d13")), durationS: 2, note: "W4-AVR: busy loop echoing D3 on D13" },
  { name: "pwm_levels", board: "arduino_nano", hex: hexOf("pwm_levels"), ...join(...[3, 5, 6, 9, 10, 11].map((i) => led(`d${i}`, "green"))), durationS: 1, note: "W4-AVR: analogWrite on every PWM pin" },
  { name: "tone_pin", board: "arduino_uno", hex: hexOf("tone_pin"), ...led("d8", "yellow"), durationS: 1, note: "W4-AVR: tone(8, 1000)" },
  {
    name: "busy_serial", board: "arduino_uno", hex: hexOf("busy_serial"), ...join(clock("CK3", "d3", 60, 0.00337), led("d13")), durationS: 2, note: "W4-AVR: busy loop with a 115200 serial echo",
    serialIn: [{ t: 0.4, text: "hello\n" }, { t: 1.2, text: "de:volt 123\n" }],
  },
  { name: "devolt_blink", board: "arduino_nano", hex: devoltHex("apps/sim/lib/firmware/blink.hex"), ...led("d13"), durationS: 3, note: "devolt firmware: Blink" },
  { name: "devolt_traffic_light", board: "arduino_uno", hex: devoltHex("apps/sim/lib/firmware/traffic-light.hex"), ...join(led("d2"), led("d3", "yellow"), led("d4", "green")), durationS: 4.5, note: "devolt firmware: Traffic Light" },
  {
    name: "devolt_button_led", board: "arduino_nano", hex: devoltHex("apps/sim/lib/firmware/button-led.hex"), durationS: 3, note: "devolt firmware: Button -> LEDs (D7 pulled down, pressed twice)",
    ...join(button("SW1", "d7", "5v", true), led("d2"), led("d3", "yellow"), led("d4", "green")),
    phases: presses("SW1", [[0.6, 1.1], [1.9, 2.3]], 3),
  },
  {
    name: "devolt_rgb_cycle", board: "arduino_uno", hex: devoltHex("apps/sim/lib/firmware/rgb-cycle.hex"), durationS: 3, note: "devolt firmware: RGB Colour Cycle (PWM on D3/D5/D6)",
    parts: [p("R_r", "resistor", ["a", "b"], { resistance: 220 }, "resistor"), p("R_g", "resistor", ["a", "b"], { resistance: 220 }, "resistor"), p("R_b", "resistor", ["a", "b"], { resistance: 220 }, "resistor"),
      p("RGB1", "rgb_led", ["r_a", "g_a", "b_a", "com_k"], { vf_r: 1.8, vf_g: 2.0, vf_b: 3.0 }, "led-rgb")],
    wires: [w("U1", "d3", "R_r", "a"), w("U1", "d5", "R_g", "a"), w("U1", "d6", "R_b", "a"), w("R_r", "b", "RGB1", "r_a"), w("R_g", "b", "RGB1", "g_a"), w("R_b", "b", "RGB1", "b_a"), w("RGB1", "com_k", "U1", "gnd")],
  },
  // W4AVR-36 (phase 5b): clocked ICs and a display decoder driven by board pins, with pulses far shorter than a step.
  { name: "counter_161_seg7", board: "arduino_uno", hex: hexOf("counter_161_seg7"), ...counter161(), durationS: 2, note: "W4-AVR: 74LS161 clocked by D2 pulses (/CLR on D3) into a CD4511 and a 7-segment" },
  {
    name: "bcd_4511", board: "arduino_nano", hex: hexOf("bcd_4511"), durationS: 2, note: "W4-AVR: BCD on D4-D7 into a CD4511 latched by D8, on a 7-segment",
    ...seg7Via4511([w("U1", "d4", "U3", "a"), w("U1", "d5", "U3", "b"), w("U1", "d6", "U3", "c"), w("U1", "d7", "U3", "d"), w("U1", "d8", "U3", "le")]),
  },
  { name: "chaser_4017", board: "arduino_nano", hex: hexOf("chaser_4017"), ...chaser4017(), durationS: 2, note: "W4-AVR: CD4017 clocked by D9 pulses, reset on D10, LEDs on Q0-Q4" },
  { name: "cascade_595", board: "arduino_uno", hex: hexOf("cascade_595"), ...cascade595(), durationS: 1, note: "EDGEIC: three bytes into three chained 74HC595s, 24 LEDs" },
  { name: "devolt_pwm_half", board: "arduino_nano", hex: devoltHex("apps/sim/lib/sim/engine/__fixtures__/pwm_half.hex"), ...led("d9"), durationS: 1, note: "devolt fixture: analogWrite(9, 128)" },
];

fs.mkdirSync(OUT, { recursive: true });
for (const e of entries) {
  const circuit = {
    components: [
      { id: "U1", kind: e.board, catalogUid: e.board === "arduino_uno" ? "ic-arduino-uno" : "ic-arduino-nano", pins: boardPins(e.board).map((id) => ({ id })), params: { vcc: 5, hex: e.hex, usb_power: 1 } },
      { id: "G", kind: "ground", pins: [{ id: "gnd" }], params: {} },
      ...e.parts,
    ],
    wires: [w("U1", "gnd", "G", "gnd"), ...e.wires],
  };
  // A board with a kind the core does not implement yet would be declined by design: identity.ts --corpus then
  // requires the decline on both sides, as it does for test/fixtures/core's core-declined sidecars. None is left:
  // the servo runs since W4AVR-40/41, the hd44780 since W4AVR-38, the max7219 since W4AVR-39.
  const notYetKinds: readonly string[] = [];
  const declined = e.parts.some((x) => notYetKinds.includes(x.kind));
  const sidecar = { status: declined ? "core-declined" : "arduino-corpus", note: e.note, durationS: e.durationS, ...(e.phases ? { phases: e.phases } : {}), ...(e.serialIn ? { serialIn: e.serialIn } : {}) };
  fs.writeFileSync(path.join(OUT, `${e.name}.sim.json`), `${JSON.stringify(circuit, null, 1)}\n`);
  fs.writeFileSync(path.join(OUT, `${e.name}.expected.json`), `${JSON.stringify(sidecar, null, 2)}\n`);
}
console.log(`wrote ${entries.length} boards to ${path.relative(repoRoot, OUT)}`);
