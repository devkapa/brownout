/**
 * Two different questions get asked about a device kind and the core, and
 * conflating them is the failure mode this file exists to prevent:
 *
 *   1. Does the TS compiler know how to turn this kind into a program
 *      record (or, for `ground`, into nothing), and does the W0 Rust kernel
 *      know that record's physics? -> CORE_IMPLEMENTED_KINDS.
 *   2. Has that implementation been PROVEN equivalent to the classic engine
 *      on real circuits, so it is safe to actually route a circuit's
 *      simulation through the core instead of the classic engine?
 *      -> CORE_SUPPORTED_KINDS.
 *
 * "Implemented" answers (1); "supported" answers (2). A kind can be
 * implemented for a long time before it is supported — that gap is
 * deliberate, not a bug: it is the space the equivalence work happens in.
 */

/**
 * Kinds compileCircuit (compile.ts) can turn into a program record, and the
 * W0 kernel's fixed-node/partition/solve logic (core/README.md, "W0 kernel
 * semantics") knows the physics of. `ground` is included even though it
 * compiles to no record at all: it is still a kind the compiler fully
 * understands, as opposed to one it has never heard of.
 *
 * This set is what a circuit is checked against to compile *at all* — it is
 * not, by itself, permission to run that circuit through the core instead
 * of the classic engine. See CORE_SUPPORTED_KINDS.
 */
export const CORE_IMPLEMENTED_KINDS: ReadonlySet<string> = new Set([
  "ground",
  "resistor",
  "voltage_source",
  "switch",
  "push_button",
  "spdt_switch",
  "dip_switch",
  "capacitor",
  // W1c: the 11 combinational ICs.
  "74ls00",
  "74ls04",
  "74ls08",
  "74ls32",
  "74ls86",
  "74ls157",
  "74ls283",
  "74hc138",
  "74hc14",
  "74ls47",
  "74ls245",
  // HC: the 74HC logic family and the 7402 quad NOR.
  "74ls02",
  "74hc00",
  "74hc02",
  "74hc04",
  "74hc08",
  "74hc32",
  "74hc86",
  "74hc283",
  "74ls161",
  "74ls173",
  "74hc74",
  "74ls189",
  "28c16",
  "28c256",
  // W1e: LEDs, the 7-segment displays and the NE555.
  "led",
  "rgb_led",
  "bicolor_led",
  "seg7_cc",
  "seg7_ca",
  "ne555",
  // W4-AVR P2: the MCU boards compile (compile/boards.ts); routing unchanged.
  "arduino_uno",
  "arduino_nano",
  // W7-R7d (P6): the Pico compiles (compile/boards.ts `compilePicoKind`); routing unchanged until its corpus agrees.
  "raspberry_pi_pico",
  // W4AVR-30 (W4-AVR P4b): the DHT on a board pin (compile/boards.ts `compileDhtKind`).
  "dht",
  // W4AVR-33: the BMP280 on a board's I2C bus (compile/boards.ts `compileBmp280Kind`).
  "bmp280",
  // W4AVR-34: the SSD1306 on a board's I2C bus (compile/boards.ts `compileSsd1306Kind`).
  "ssd1306",
  // W4AVR-40: the servo on a board pin (compile/boards.ts `compileServoKind`).
  "servo",
  // W4AVR-38: the HD44780 on a board's pins (compile/boards.ts `compileHd44780Kind`).
  "hd44780",
  // W4AVR-39: the MAX7219 on a board's pins (compile/boards.ts `compileMax7219Kind`).
  "max7219",
  // W1f: the sources (codes 20-25). The compiler adds a `section_anchor`
  // record (code 26) for each isolated section on its own; it is never a
  // component kind.
  "battery_pack",
  "bench_psu",
  "clock",
  "clock_gen",
  "pulse_source",
  "pulse_gen",
  // W1g: the fuses (codes 10 and 13). The compiler adds a `rating` record
  // (code 90) per resistor and a `thermal` record (code 91) per heated part
  // on its own (compile/thermal.ts); neither is ever a component kind.
  "fuse",
  "ptc_fuse",
  // W4A2: the buzzer and speaker (codes 126, 127): a fixed resistance and a detector the core observes at every
  // completed instant (compile/passives.ts `compileAudio`; core/src/devices/audio.rs `Bank`).
  "buzzer",
  "speaker",
  // W1h H1b: the LDR, push_dpdt and current source (codes 11, 18, 28) and the
  // ferrite bead (a `resistor` record), compile/variable.ts.
  "ldr",
  "push_dpdt",
  "current_source",
  "ferrite_bead",
  // W1h H1c: the potentiometer, trimmer and resistor_array (codes 8, 9, 16)
  // with their overloads: the pot's two-segment closed form (R56 2) and the
  // array's four per-channel latches.
  "potentiometer",
  "trimmer",
  "resistor_array",
  "resistor_array_sip",
  // W1h H3b: the signal generator (code 27) in its three forms and eight shapes (spec 8.12).
  "signal_gen",
  // W1h slice 2 (P0-IC), landed and not promoted (no CORE_SUPPORTED_KINDS entry until a verifier has been over the
  // branch): the cd4511 (code 60, compile/decoder.ts), the shift registers (codes 73 and 74; compile/shift.ts) and the
  // counters (codes 75 and 76; compile/counters.ts).
  "cd4511",
  "74ls153",
  "74hc595",
  "74hc165",
  "cd4017",
  "cd4060",
  // W1h slice 3 (P0-MAG), landed and not promoted: the inductor (code 15) and the coupled inductor (code 17), their
  // state in the stepped solver, and the crystal (capacitor, inductor and capacitor records around an internal node,
  // R56 3).
  "inductor",
  "coupled_inductor",
  "crystal",
  // W1h H4c: the thermistor (code 12), its body temperature a stepped state (R56 5).
  "thermistor",
  // W3-D1: the diode and the Schottky (codes 35, 36), the `led` junction path with the diode literals
  // (compile/diodes.ts, core/src/devices/diode.rs); promoted by W3-D1f (CORE_SUPPORTED_KINDS).
  "diode",
  "schottky_diode",
  // W3-C: the lm393 comparator (code 44, a regime kernel) and the tl431 shunt reference (code 114, a smooth kernel),
  // compile/comparators.ts, core/src/devices/comparator.rs and shunt_ref.rs.
  "lm393",
  "tl431",
  // W3-R: the linear regulators (codes 115 and 116, one regime kernel), compile/regulators.ts,
  // core/src/devices/regulator.rs.
  "linear_reg",
  "lm317",
  // W3-X: the dc-dc converter (code 117, a regime kernel), compile/dcdc.ts, core/src/devices/dcdc.rs.
  "dcdc_converter",
  // W3-D2, landed and not promoted: the zener and the TVS (codes 37, 38), the breakdown law as a second junction-law
  // form on the same path (compile/diodes.ts, core/src/devices/breakdown.rs).
  "zener_diode",
  "tvs_diode",
  // W3-T1, landed and not promoted: the bipolar transistors (codes 110, 111), the first catalog kinds on the device
  // kernel (compile/transistors.ts, core/src/devices/bjt.rs).
  "bjt_npn",
  "bjt_pnp",
  // W3-O: the op-amps (codes 41-43, one regime kernel with a pole node per unit), compile/opamps.ts,
  // core/src/devices/opamp.rs.
  "lm358",
  "mcp6002",
  "lm386",
  // W3-T2, landed and not promoted: the MOSFETs (codes 112, 113), level 1 with Cgs/Cgd and the body diode on the
  // device kernel (compile/transistors.ts, core/src/devices/mosfet.rs).
  "nmos",
  "pmos",
  // W3-F: the JFETs (codes 120, 121, a smooth kernel), the optocoupler (122, a smooth kernel on an internal base node),
  // the thyristors (123, 124) and the analog switch (125), regime kernels (compile/w3f.ts, core/src/devices/{jfet,
  // opto,thyristor,analog_switch}.rs).
  "njfet",
  "pjfet",
  "opto_npn",
  "scr",
  "triac",
  "analog_switch",
]);

/**
 * Kinds a host on "auto" routes to the core without being told to:
 * `HeadlessRunner`'s `engine: "auto"` and `"core"`, and the analyses'
 * `engine: "auto"`, read this list unless the caller passes its own
 * `coreSupportedKinds`.
 *
 * A kind is added here only after it passes all three accuracy gates:
 *   1. brownout's own analytic-golden and first-principles suites, run
 *      against the core instead of the classic engine
 *      (`pnpm run test:core-suites`);
 *   2. the dual-engine equivalence harness (core vs. classic, same
 *      circuits, same results within tolerance): the kind's row in the
 *      per-kind table must read "pass", which test/core/equivalence.test.ts
 *      checks for every kind listed here;
 *   3. the devolt sim/learn/simcore suites, green against the core.
 *
 * Promoted 2026-11-13 (rulings D19 and R116) on gate 1 at 327 portable
 * cases, the per-kind table of that day and devolt's engine matrix. Today
 * this is every implemented kind: `74ls47`, `clock_gen` and `spdt_switch`
 * had no passing row in gate 2's table at first (no corpus fixture ran them
 * on both engines) and joined with fixtures 66, 67 and 68
 * (test/fixtures/core), which do. The two lists are still separate on
 * purpose: a kind a later wave implements starts in CORE_IMPLEMENTED_KINDS
 * only, and a circuit holding it runs on classic under "auto", with
 * `unsupported-kind:<kind>` as the reason, until it has cleared the gates.
 *
 * The engine-selection flag routes a WHOLE circuit to the core only when
 * every kind that circuit uses is in this set. A circuit with even one
 * kind missing from CORE_SUPPORTED_KINDS falls back to the classic engine
 * in full — there is no per-device split between the two engines.
 */
export const CORE_SUPPORTED_KINDS: ReadonlySet<string> = new Set([
  "ground",
  "resistor",
  "voltage_source",
  "switch",
  "push_button",
  "spdt_switch",
  "dip_switch",
  "capacitor",
  "74ls00",
  "74ls04",
  "74ls08",
  "74ls32",
  "74ls86",
  "74ls157",
  "74ls283",
  "74hc138",
  "74hc14",
  "74ls47",
  "74ls245",
  // HC: the 74HC logic family and the 7402 quad NOR.
  "74ls02",
  "74hc00",
  "74hc02",
  "74hc04",
  "74hc08",
  "74hc32",
  "74hc86",
  "74hc283",
  "74ls161",
  "74ls173",
  "74hc74",
  "74ls189",
  "28c16",
  "28c256",
  "led",
  "rgb_led",
  "bicolor_led",
  // W3-D1f: the diode and the Schottky (codes 35, 36), promoted under R174: the diode skeleton within W0 of its fine
  // reference at every harness sample; the Schottky shares its path and law.
  "diode",
  "schottky_diode",
  "seg7_cc",
  "seg7_ca",
  "ne555",
  "battery_pack",
  "bench_psu",
  "clock",
  "clock_gen",
  "pulse_source",
  "pulse_gen",
  "fuse",
  "ptc_fuse",
  // P0-SG: each has a "pass" row from a repository fixture run on both engines, its state tests (snapshot, rollback,
  // carried reload) and its gate-1 rows green.
  "potentiometer",
  "trimmer",
  "resistor_array",
  "resistor_array_sip",
  "ldr",
  "ferrite_bead",
  "push_dpdt",
  "current_source",
  "signal_gen",
  // P0-IC: each has a "pass" row from repository fixtures run on both engines, state tests that bite (snapshot, rollback,
  // carried reload) and its gate-1 rows green; a verifier (P0-ICV) found nothing above LOW.
  "74hc595",
  "74hc165",
  "cd4017",
  "cd4060",
  "cd4511",
  "74ls153",
  // W4-AVR P5c (W4AVR-44): the boards and the parts that ride them. Each part's classic-comparison test passes on Uno
  // and Nano, and the Arduino corpus is judged against classic board by board (29 AGREES); the divergences ruled
  // acceptable are in the changeset (the one-step MCU lag, R172).
  "arduino_uno",
  "arduino_nano",
  "dht",
  "bmp280",
  "ssd1306",
  "servo",
  "hd44780",
  "max7219",
  // W3-C2 (R174): every sample within W0 of its references: the bisected closed forms at six cadences
  // (core/src/solve/w3c_tests.rs), an ngspice B-source deck of classic's law (test/core/tl431-ngspice.test.ts, worst
  // 0.035 W0), and classic on fixture 127, its skeleton and the three wave4 cases.
  "tl431",
  // W3-O4 (R174): every sample within W0 of its references: the closed forms at six cadences and the pole, slew and
  // rail laws (core/src/solve/w3o_tests.rs), ngspice B-source decks of classic's law (test/core/opamp-ngspice.test.ts:
  // five .op within 2.2e-7 W0, four .tran within 1.1e-4 of the swing RMS), their skeletons (the lm358 and mcp6002
  // against the unit's fine reference, classic's 1 ms backward Euler on the pole being off it) and the wave4-opamps and
  // opamp-dynamics suite cases on the core (16 portable; worst 0.78 W0 of classic, and 1.13 W0 where classic's backward
  // Euler is 2.4 mV off the settled pole after a reload). No board fixture holds an op-amp.
  "lm358",
  "mcp6002",
  "lm386",
  // W3-T2g: the bipolar transistors; fixtures 127 and 128 and the six-cadence cases agree with classic within W0 (R172).
  "bjt_npn",
  "bjt_pnp",
  // W3-T4 (R174): the MOSFETs. Their skeletons within W0 of each phase's DC point on the kernel's law where classic keeps
  // a settled gate-charge current (R177; fine-reference.ts mosSwitchReference); the gate-capacitance steps within W0 of
  // the closed form at every 1 ms sample to 12 ms and the Miller transient at six cadences (mos-equivalence.test.ts).
  "nmos",
  "pmos",
  // W3-C3 (R174): every sample within W0 of the Schmitt relaxation oscillator's piecewise closed form at six cadences
  // (worst 0.211 W0, every edge within W0 of IN1- at its crossing; core/src/solve/w3c_tests.rs), an ngspice B-source
  // deck of classic's law (test/core/lm393-ngspice.test.ts, RMS at most 0.0072 % of the swing), and classic on its
  // skeleton, the wave4 cases (the unpowered one included) and ls47's output_sag case. W3-C4: classic's no-supply-return
  // gating (_noSupplyReturnIds: compile/sources.ts, the record's no_return param; wave4's no-return cases).
  "lm393",
  // W3-R (R174), W3R7: the linear regulators (codes 115, 116). Every gate-1 case that builds one runs on the core and
  // passes (49 portable; the rest classic-internal or engine-independent), their skeletons pass, the closed forms hold
  // at six cadences (core/src/solve/w3r_tests.rs), the catalog thermal record trips, cools and restarts within W0's
  // thermal share of classic (test/core/w3r-thermal.test.ts), and the overload stress reads as classic's
  // (test/core/w3r-failure-stress.test.ts). The cold start through a series resistance is a registered divergence
  // (core/README.md, W3R5): there classic is off the physics and the core follows it.
  "linear_reg",
  "lm317",
  // P0MAG2 (R174): every sample within W0 of its references: its skeleton against the body's lag ODE by RK4
  // (fine-reference.ts thermistorDividerReference; worst 0.03 W0 in its Rust twin, magnetics_tests.rs), P0-MAGV V6's
  // self-heating boards at three cadences under both options, a thermistor across a fixed pair against its closed form
  // and an independent RK4. The stepped body is stamped at the temperature its step predicts (core/README.md, P0-MAG-2).
  "thermistor",
  // P0MAG4 (R174): every sample within W0 of its references: its skeleton against the exact solution (fine-reference.ts
  // coupledTransformerReference, exp(A h); worst 0.43 W0 on the secondary's tail at 24.1 ms), the transformer and open
  // secondary closed forms and RK4 twins in magnetics_tests.rs (the tail 0.45 W0 at 1 ms horizons), the open secondary
  // at load (core/README.md, P0-MAG-3). A winding's step error is held to a share of its move (stepped.rs).
  "coupled_inductor",
  // W3-F (R174): its six extended-semis lifecycle cases and the scr -> triac kind swap pass on the core through the
  // adapter, its dcOperatingPoint case on CoreEngine (test/core/w3f-suites.test.ts), its skeleton against classic (0 W0),
  // and the latch against its closed forms through every phase (core/src/solve/w3f_tests.rs).
  "scr",
  // W3-F (R174): the snapshot-replay case passes on the core through the adapter, the three dcOperatingPoint cases on
  // CoreEngine (test/core/w3f-suites.test.ts), its skeleton against classic (0 W0), and the VIH/VIL band on a divider
  // through every ctrl phase (core/src/solve/w3f_tests.rs).
  "analog_switch",
  // W3-F3 (R174, Q-W3-28): its three extended-semis cases pass on the core through the adapter, and its skeleton against
  // the latch's closed-form reference (test/core/equivalence/fine-reference.ts, triacLoadReference): the core within W0
  // at every sample, classic excused only from each commutation to the end of the accepted step after it.
  "triac",
  // W3-X (R174), W3X5: the dc-dc converter (code 117). Every gate-1 case that builds one runs on the core and passes
  // (29 portable; the shorted-source case and the two fixed-10-us trajectory pins classic-internal), its skeleton
  // passes, the closed forms and a 0.2 A limited supply's operating point hold at six cadences
  // (core/src/solve/w3x_tests.rs), and boards without it are identical. The UVLO hysteresis band and the two
  // trajectory pins are registered divergences (core/README.md, W3-X).
  "dcdc_converter",
  // W3-F (R174), promoted at INT3: the n-channel JFET's four extended-semis cases that call dcOperatingPoint pass on the
  // core through the gate-1 adapter, which now offers the core's own operating point (W6-A2), as they do on CoreEngine
  // (test/core/w3f-suites.test.ts); its skeleton passes against classic and the ngspice self-biased .op holds within W0
  // (core/src/solve/w3f_tests.rs). Its small-signal gain case waits for W6-B.
  "njfet",
  // W3-F (R174), promoted at INT3: the optocoupler's three extended-semis cases pass on the core through the adapter's
  // dcOperatingPoint (W6-A2), and its skeleton against classic.
  "opto_npn",
]);

/**
 * Kind codes for program format v2, mirroring core/src/kinds.rs and the
 * README's "Kind codes and records" table. The orchestrator owns this table:
 * it gains a kind's record shape below, and the README row, before the
 * sub-wave that ports that kind is dispatched. A code without a shape is
 * reserved; the Rust reader rejects it as -2.
 */
export const CORE_KIND_CODES = {
  resistor: 1,
  voltage_source: 2,
  capacitor: 3,
  switch: 4,
  push_button: 5,
  spdt_switch: 6,
  dip_switch: 7,
  potentiometer: 8,
  trimmer: 9,
  fuse: 10,
  ldr: 11,
  thermistor: 12,
  ptc_fuse: 13,
  // W1h. Codes 14 (`ferrite_bead`) and 19 (`crystal`) are deliberately NOT assigned: a bead compiles to a
  // plain `resistor` record and a crystal to capacitor and inductor records plus an internal node (R56 3),
  // so neither has a code of its own. Do not reuse them.
  inductor: 15,
  resistor_array: 16,
  coupled_inductor: 17,
  push_dpdt: 18,
  battery_pack: 20,
  bench_psu: 21,
  clock: 22,
  clock_gen: 23,
  pulse_source: 24,
  pulse_gen: 25,
  // Synthetic: emitted by the compiler for each isolated section, never a component kind (core/README.md, "Section anchor record").
  section_anchor: 26,
  signal_gen: 27,
  current_source: 28,
  led: 30,
  rgb_led: 31,
  bicolor_led: 32,
  seg7_cc: 33,
  seg7_ca: 34,
  // W3-D1: the `led` record with the diode literals (core/src/kinds.rs `DIODE`); 37 and 38 stay free for W3-D2.
  diode: 35,
  schottky_diode: 36,
  // W3-D2: the `zener` record (core/src/kinds.rs `ZENER_DIODE`, `zener_param`).
  zener_diode: 37,
  tvs_diode: 38,
  // W3-T1: the BJT record (core/src/kinds.rs `BJT_NPN`, `bjt_param`), a transistor block 110-119 (40-89 is the IC
  // range compile/thermal.ts scans); 112 and 113 stay free for W3-T2's MOSFETs.
  bjt_npn: 110,
  bjt_pnp: 111,
  // W3-T2: the MOS record (core/src/kinds.rs `NMOS`, `mos_param`).
  nmos: 112,
  pmos: 113,
  ne555: 40,
  // W3-O: the op-amps, in the IC block (each has a VCC pin and a catalog `vcc_range`).
  lm358: 41,
  mcp6002: 42,
  lm386: 43,
  // W3-C: the comparator stays in the IC block (it has a VCC pin; 41-43 are W3-O's op-amps).
  lm393: 44,
  "74ls00": 50,
  "74ls04": 51,
  "74ls08": 52,
  "74ls32": 53,
  "74ls86": 54,
  "74ls157": 55,
  "74ls283": 56,
  "74hc138": 57,
  "74hc14": 58,
  "74ls47": 59,
  cd4511: 60,
  "74ls245": 61,
  // P0-IC: the dual 4-to-1 multiplexer, next free code of the combinational range.
  "74ls153": 62,
  // HC: the 7402 quad NOR and the 74HC gates fill the combinational block (63-69); the 74HC283 takes 77, the first
  // free code after it (70-76 are the sequential ICs).
  "74ls02": 63,
  "74hc00": 64,
  "74hc02": 65,
  "74hc04": 66,
  "74hc08": 67,
  "74hc32": 68,
  "74hc86": 69,
  "74hc283": 77,
  "74ls161": 70,
  "74ls173": 71,
  "74hc74": 72,
  "74hc595": 73,
  "74hc165": 74,
  cd4017: 75,
  cd4060: 76,
  "74ls189": 80,
  "28c16": 81,
  "28c256": 82,
  // Synthetic: emitted by the compiler (compile/thermal.ts), never a component kind (core/README.md, "Rating record", "Thermal record").
  rating: 90,
  thermal: 91,
  // MCU boards (block 100-109; 102-109 reserved), W4-AVR P2: core/README.md "MCU boards".
  arduino_uno: 100,
  arduino_nano: 101,
  raspberry_pi_pico: 102,
  // W3-C2: the tl431 has no supply range, so it is outside the 40-89 IC block compile/thermal.ts scans for
  // `vcc_range` (112 and 113 are W3-T2's MOSFETs).
  tl431: 114,
  // W3-R: the linear regulators, one regime kernel; no supply range, so outside the IC block.
  linear_reg: 115,
  lm317: 116,
  // W3-F: outside the IC block (no supply range); 115 and 116 are W3-R's regulators, 117 is W3-X's dc-dc converter, 118 and 119 stay free.
  njfet: 120,
  pjfet: 121,
  opto_npn: 122,
  scr: 123,
  triac: 124,
  analog_switch: 125,
  // W3-X: the dc-dc converter, one regime kernel; outside the IC block as the regulators.
  dcdc_converter: 117,
  // Board parts (block 95-99, under the boards' 100), W4AVR-30: core/src/kinds.rs `DHT`.
  dht: 95,
  // W4AVR-33: core/src/kinds.rs `BMP280`.
  bmp280: 96,
  // W4AVR-34: core/src/kinds.rs `SSD1306`.
  ssd1306: 97,
  // W4AVR-40: core/src/kinds.rs `SERVO`.
  servo: 98,
  // W4AVR-38: core/src/kinds.rs `HD44780`.
  hd44780: 99,
  // W4AVR-39: core/src/kinds.rs `MAX7219` (94: the board parts stay one block, 94-99).
  max7219: 94,
  // W4-A (block 126-128; W4-A's 120-122 moved at INT3, W3-F holds 120-125): core/src/kinds.rs `BUZZER`, `SPEAKER`.
  buzzer: 126,
  speaker: 127,
} as const;

/**
 * FLOATSRC2: kind codes the core uses on its own and never reads from a
 * program (core/src/kinds.rs `FLOATING_SOURCE`, refused by the program reader
 * as `-2`): reserved here so no compiled kind takes them. `floating_source`
 * is the core's rewrite of an ideal source neither of whose terminals reaches
 * the datum (core/src/partition.rs `expand_floating_sources`); the compiler
 * emits the source as given.
 */
export const CORE_INTERNAL_KIND_CODES = {
  floating_source: 129,
} as const;

export type CoreKindCodeName = keyof typeof CORE_KIND_CODES;

/** A kind's record shape, mirroring core/src/kinds.rs `KindShape`. */
export interface CoreRecordShape {
  /** Minimum pin count, in the order the README's record-layout table gives. */
  pins: number;
  /** Maximum pin count; equal to `pins` except where the count follows a param (dip_switch). */
  pinsMax: number;
  params: number;
  /**
   * Exact blob length, one of two exact lengths (a record with an optional
   * tail, absent or whole: the 74ls189's preload, `BlobShape::Either`), a
   * floor for variable-length contents, or a table: `blob[0] = n` and the
   * blob holds `1 + 2n` values (core/src/kinds.rs `BlobShape::Table`, the
   * battery's OCV table).
   */
  blob: { exact: number } | { either: readonly [number, number] } | { atLeast: number } | { table: true };
  /** Param indices `bo_engine_set_params` may change after load (owner decision 1). */
  liveParams: readonly number[];
  /** Digital readout slots a record publishes, starting at `blob[0]` (core/README.md, "Slot indices"). 0 or absent: none. */
  digitalSlots?: number;
  /**
   * Channel readout slots a record publishes (core/README.md, "Slot indices"). Their base follows the
   * digital base in the blob, or is `blob[0]` when the kind has no digital slots. 0 or absent: none.
   */
  channelSlots?: number;
}

/** The params every W1c combinational IC carries, in order (core/README.md, "IC params"; core/src/kinds.rs `ic_param`). */
export const CORE_IC_PARAM = {
  vccMin: 0,
  vccMax: 1,
  famFlags: 2,
  vilFixed: 3,
  vil: 4,
  vihFixed: 5,
  vih: 6,
  schmitt: 7,
  vtPlus: 8,
  vtMinus: 9,
  nominal: 10,
  ioMax: 11,
  delay: 12,
} as const;
export const CORE_IC_PARAM_COUNT = 13;

/**
 * W4AVR-40: a servo record's params after the IC params (core/src/kinds.rs `servo_param`): idleR, movingR,
 * nominalVoltage, minimumOperatingVoltage, minPulseMs, maxPulseMs, minAngle, maxAngle, maxSpeedDegPerSecond, and
 * (W4AVR-42) the classic step `h` the run mirrors (`CompileOptions.stepS`).
 */
export const CORE_SERVO_PARAM_COUNT = 10;

/** `famFlags` bits and per-logic-pin blob flag bits (core/README.md, "IC params" and "IC blob"). */
export const CORE_IC_FAM_TTL = 1;
export const CORE_IC_FAM_CMOS_RATIO = 2;
export const CORE_IC_PIN_FLOATING_INPUT = 1;
export const CORE_IC_PIN_OPEN_COLLECTOR = 2;
/** An `ne555`'s CV pin only: another pin is on CTL's net, so its own voltage sets both comparator references. */
export const CORE_IC_PIN_CONTROL_WIRED = 4;

/**
 * The delay tail's pairs per kind, in order (core/README.md, "IC delay tail";
 * core/src/kinds.rs `delay_pairs`). Pair `k` is params `13 + 2k` (dH) and
 * `14 + 2k` (dL). A kind absent here has no tail.
 */
export const CORE_IC_DELAY_PAIRS: Readonly<Record<string, readonly string[]>> = {
  "74ls157": ["strobe", "select"],
  "74ls153": ["strobe", "data", "select"],
  // R167 phase 2 (DLY2): gates whose tPLH/tPHL differ (a symmetric gate rides param 12, the table's data row).
  "74ls00": ["data"],
  "74ls04": ["data"],
  "74ls08": ["data"],
  "74ls86": ["data", "dataOtherHigh"],
  "74ls283": ["sum", "carry"],
  // HC: the 74HC283 times sum and carry apart like the 74LS283; the HC gates and the 7402 publish one tpd each
  // way (param 12, the table's data row).
  "74hc283": ["sum", "carry"],
  "74ls245": ["oeEnable", "oeDisable"],
  "74ls161": ["clkQ", "clrQ", "clkRco", "entRco"],
  "74ls173": ["clkQ", "clrQ", "mnEnable", "mnDisable"],
  "74hc74": ["clkQ", "preClrQ"],
  "74ls189": ["addrO", "csEnable", "csDisable", "weEnable", "weDisable"],
  "28c16": ["addrIo", "ceEnable", "ceDisable", "oeEnable", "oeDisable"],
  "28c256": ["addrIo", "ceEnable", "ceDisable", "oeEnable", "oeDisable"],
  // W1h (R56 10; core/spec/w1-datasheet-delays.md). The 595's QH' pairs (`srclkQh`, `srclrQh`) are carried for a
  // later QH' fix and unused while Q-O58 holds. The 4511 carries only the Data row; `le`, `lt_n` and `bl_n` stay
  // on the package delay (param 12) until a figure is verified.
  "74hc595": ["srclkQh", "rclkQ", "srclrQh", "oeEnable", "oeDisable"],
  "74hc165": ["clkQ", "shldQ", "dataQ"],
  cd4017: ["clkQ", "clrQ", "clkCo"],
  cd4060: ["clkQ", "stageQ", "clrQ"],
  cd4511: ["dataSeg", "blSeg", "ltSeg"],
};

/** The EEPROMs' params after their delay tail (core/src/kinds.rs `eeprom_param`). */
export const CORE_EEPROM_PARAM = { tWC: 23, sdp: 24 } as const;
export const CORE_EEPROM_PARAM_COUNT = 25;

/** Words in a 74ls189's optional preload, which follows its pin flags in the blob, one nibble per address (core/README.md, "RAM preload"; core/src/kinds.rs `ram_preload_words`). */
export const CORE_RAM_189_PRELOAD_WORDS = 16;

/** EEPROM image sizes in bytes; the blob carries `size / 4` little-endian words (core/README.md, "ROM image"). */
export const CORE_EEPROM_SIZE: Readonly<Record<string, number>> = { "28c16": 2048, "28c256": 32768 };

/**
 * LED and display params (core/README.md, "LED and display records"; core/src/kinds.rs `led_param`,
 * `rgb_param`, `bicolor_param`, `seg7_param`). `led` carries no `ifMax`: its damage limit resolves
 * exactly as `iRated` does. `seg7` has no `burnt` and no damage limit (Q-O22).
 */
export const CORE_LED_PARAM = { vf: 0, n: 1, iRated: 2, isSet: 3, is: 4, burnt: 5, rs: 6 } as const;
export const CORE_LED_PARAM_COUNT = 7;
/** W3-D2: `zener_diode` and `tvs_diode` params (core/src/kinds.rs `zener_param`). */
export const CORE_ZENER_PARAM = { vf: 0, n: 1, iRated: 2, vz: 3, izKnee: 4, bidirectional: 5, burnt: 6 } as const;
export const CORE_ZENER_PARAM_COUNT = 7;
/** BJT params (W3-T1; core/src/kinds.rs `bjt_param`): pins C, B, E positional, no blob. `iCMax` 0: no rating (W3-T2c). */
export const CORE_BJT_PARAM = { is: 0, betaF: 1, betaR: 2, nF: 3, nR: 4, earlyVoltage: 5, iCMax: 6 } as const;
export const CORE_BJT_PARAM_COUNT = 7;
/** MOS params (W3-T2; core/src/kinds.rs `mos_param`): pins D, G, S positional, no blob. `iCMax` 0: no rating. */
export const CORE_MOS_PARAM = { vto: 0, k: 1, lambda: 2, cgs: 3, cgd: 4, bodyDiodeVf: 5, iCMax: 6 } as const;
export const CORE_MOS_PARAM_COUNT = 7;
export const CORE_RGB_LED_PARAM = { vfR: 0, vfG: 1, vfB: 2, iRated: 3, ifMax: 4, burnt: 5, rsR: 6, rsG: 7, rsB: 8 } as const;
export const CORE_RGB_LED_PARAM_COUNT = 9;
export const CORE_BICOLOR_LED_PARAM = { vf1: 0, vf2: 1, iRated: 2, ifMax: 3, burnt: 4, rs1: 5, rs2: 6 } as const;
export const CORE_BICOLOR_LED_PARAM_COUNT = 7;
export const CORE_SEG7_PARAM = { vf: 0, iRated: 1, rs: 2 } as const;
export const CORE_SEG7_PARAM_COUNT = 3;

/**
 * The battery record's params, in order (core/README.md, "Battery record"; core/src/kinds.rs `battery_param`).
 * The blob is the OCV table `[n, soc_0, v_0, ..., soc_{n-1}, v_{n-1}]` (`BlobShape::Table`).
 */
export const CORE_BATTERY_PARAM = {
  ocvScale: 0,
  rBase: 1,
  tempFactor: 2,
  depA: 3,
  depP: 4,
  depK: 5,
  capacityAh: 6,
  soc0: 7,
  profileCode: 8,
} as const;
export const CORE_BATTERY_PARAM_COUNT = 9;

/** `profileCode` by classic's profile id (core/README.md, "Battery record" index 8). Rust ignores it; TS reads the id and label from the profile. */
export const CORE_BATTERY_PROFILE_CODE: Readonly<Record<string, number>> = {
  "generic-primary": 0,
  "alkaline-aa-4s": 1,
  "alkaline-pp3-9v": 2,
  "lithium-cr2032": 3,
};

/** The bench PSU's params (core/README.md, "Bench PSU record"; core/src/kinds.rs). `iLimit` 0 is an ideal source. */
export const CORE_BENCH_PSU_PARAM = { V: 0, iLimit: 1 } as const;
export const CORE_BENCH_PSU_PARAM_COUNT = 2;

/** The clock's params (core/README.md, "Waveform source records"). */
export const CORE_CLOCK_PARAM = { freq: 0, duty: 1, vHigh: 2, vLow: 3, delay: 4 } as const;
export const CORE_CLOCK_PARAM_COUNT = 5;

/** The pulse source's params (core/README.md, "Waveform source records"). `per` 0 is a one-shot. */
export const CORE_PULSE_PARAM = { v1: 0, v2: 1, td: 2, tr: 3, tf: 4, pw: 5, per: 6 } as const;
export const CORE_PULSE_PARAM_COUNT = 7;

/** The fuse's params (core/README.md, "Fuse and PTC records"; core/src/kinds.rs). An `iRating <= 0` is no limit. */
export const CORE_FUSE_PARAM = { rNormal: 0, iRating: 1 } as const;
export const CORE_FUSE_PARAM_COUNT = 2;

/** The PTC fuse's params (core/README.md, "Fuse and PTC records"; core/src/kinds.rs). */
export const CORE_PTC_FUSE_PARAM = { rNormal: 0, iHold: 1 } as const;
export const CORE_PTC_FUSE_PARAM_COUNT = 2;

/** `buzzer` params (W4A2, core/src/kinds.rs `buzzer_param`): `passive` is 0 (active) or 1. */
export const CORE_BUZZER_PARAM = { resistance: 0, passive: 1 } as const;
export const CORE_BUZZER_PARAM_COUNT = 2;

/** `speaker` params (W4A2, core/src/kinds.rs `speaker_param`). */
export const CORE_SPEAKER_PARAM = { resistance: 0 } as const;
export const CORE_SPEAKER_PARAM_COUNT = 1;

/** The synthetic rating record's params (code 90; core/README.md, "Rating record"). `device` is the resistor's record index. */
export const CORE_RATING_PARAM = { device: 0, pMax: 1, rPower: 2 } as const;
export const CORE_RATING_PARAM_COUNT = 3;

/** The synthetic thermal record's params (code 91; core/README.md, "Thermal record"). `device` is the resistor's or `led`'s record index. */
export const CORE_THERMAL_PARAM = { device: 0, rThetaJA: 1, tauS: 2, hasShutdown: 3, tripC: 4, restartC: 5 } as const;
export const CORE_THERMAL_PARAM_COUNT = 6;

/**
 * W1h param layouts (core/README.md W1h contract; core/src/kinds.rs `pot_param` and the modules after it).
 * `CORE_POT_PARAM` serves `potentiometer` and `trimmer`: the segments are resolved in TS by classic's
 * `potentiometerSegments` (R56 1), `rCw` and `rCcw` are live, `pMax` is the rating in W (0 for none).
 */
export const CORE_POT_PARAM = { rCw: 0, rCcw: 1, pMax: 2 } as const;
export const CORE_POT_PARAM_COUNT = 3;
/** `resistor_array`: per-channel `R` and `pMax`; four signed channel slots, one per `a_i -> b_i`. */
export const CORE_RESISTOR_ARRAY_PARAM = { R: 0, pMax: 1 } as const;
export const CORE_RESISTOR_ARRAY_PARAM_COUNT = 2;
export const CORE_RESISTOR_ARRAY_CHANNELS = 4;
/** `ldr`: the resolved resistance, live so a facade `setEnvironment` can move it (R56 4). */
export const CORE_LDR_PARAM = { R: 0 } as const;
export const CORE_LDR_PARAM_COUNT = 1;
/** `thermistor`: the ambient is live (R56 4); the body temperature is a stepped-partition state (R56 5). */
export const CORE_THERMISTOR_PARAM = { rNominal: 0, beta: 1, dissipationFactor: 2, thermalTau: 3, ambientC: 4 } as const;
export const CORE_THERMISTOR_PARAM_COUNT = 5;
/** `inductor`: `dcr` and `coreLossResistance` 0 mean none, the capacitor's `esr`/`leakage` convention. */
export const CORE_INDUCTOR_PARAM = { L: 0, dcr: 1, coreLossResistance: 2 } as const;
export const CORE_INDUCTOR_PARAM_COUNT = 3;
/** `coupled_inductor`: `k` already clamped to `[0, CORE_COUPLING_K_MAX]`. */
export const CORE_COUPLED_INDUCTOR_PARAM = { l1: 0, l2: 1, k: 2, dcr1: 3, dcr2: 4 } as const;
export const CORE_COUPLED_INDUCTOR_PARAM_COUNT = 5;
export const CORE_COUPLING_K_MAX = 0.9999;
/** `push_dpdt`: 0 (left throws) or 1 (right throws), live. */
export const CORE_PUSH_DPDT_PARAM = { position: 0 } as const;
export const CORE_PUSH_DPDT_PARAM_COUNT = 1;
/**
 * `signal_gen`: classic's `parseSignalGenParams` order, clamps applied. The blob is the parsed PWL table
 * `[n, t0, v0, ..., t(n-1), v(n-1)]` (`n <= CORE_SIGNAL_GEN_PWL_MAX_POINTS`, sorted by time, `n = 0` unless
 * the shape is `pwl`). `rSource <= 0` is the ideal form, `> 0` the Norton one; `enabled` 0 is disabled.
 */
export const CORE_SIGNAL_GEN_PARAM = {
  waveform: 0,
  amplitude: 1,
  offset: 2,
  frequency: 3,
  phaseDeg: 4,
  duty: 5,
  delay: 6,
  tr: 7,
  tf: 8,
  pw: 9,
  seed: 10,
  enabled: 11,
  rSource: 12,
} as const;
export const CORE_SIGNAL_GEN_PARAM_COUNT = 13;
export const CORE_SIGNAL_GEN_PWL_MAX_POINTS = 64;
/** `signal_gen` `waveform` codes, in classic's `WAVEFORMS` order (`waveform.ts:85`). */
export const CORE_SIGNAL_GEN_SHAPE = { dc: 0, sine: 1, square: 2, pulse: 3, triangle: 4, ramp: 5, pwl: 6, noise: 7 } as const;
/** `current_source`: both live (R56 9); `rParallel` 0 is no shunt. */
export const CORE_CURRENT_SOURCE_PARAM = { current: 0, rParallel: 1 } as const;
export const CORE_CURRENT_SOURCE_PARAM_COUNT = 2;

/**
 * The W1h `bo_engine_device_state` layouts (R56 8; core/src/abi.rs `device_state_layout`): value names in
 * index order. `inductor`'s `i` is the winding current without the core-loss shunt's current, `v` the
 * terminal voltage `V(a) - V(b)`; `coupled_inductor`'s `i1`/`i2` run `a_w -> b_w` and `v1`/`v2` are the
 * winding terminal voltages. A later wave only appends.
 */
export const CORE_DEVICE_STATE_LAYOUT: Readonly<Record<"inductor" | "coupled_inductor" | "thermistor", readonly string[]>> = {
  inductor: ["i", "v"],
  coupled_inductor: ["i1", "i2", "v1", "v2"],
  // W1h H4c: the body temperature (classic's `getPartTemperature`).
  thermistor: ["temperatureC"],
};

/**
 * The five W1h logic ICs' record layout: `vcc`, `gnd`, 14 logic pins, blob `[slotBase, pinFlags x 14]`,
 * `13 + 2 * pairs` params. `CORE_W1H_IC_PINS` is each kind's logic pins in record order (core/src/digital/
 * {shift, counters, decoder}.rs `PINS_*`); `outputs` lists the driven pins, whose order is the slot order after
 * a counter's bare count key. Pin ids are the catalog's, not `icPinMap`'s (its cd4060 entry names the unpinned
 * stages `q3 q2 q1` where the catalog has `q9 q8 q10`).
 */
export const CORE_W1H_IC_PINS: Readonly<Record<string, readonly string[]>> = {
  "74hc595": ["/srclr", "srclk", "rclk", "/oe", "ser", "qa", "qb", "qc", "qd", "qe", "qf", "qg", "qh", "qh2"],
  "74hc165": ["/pl", "cp", "cp_inh", "ds", "d0", "d1", "d2", "d3", "d4", "d5", "d6", "d7", "q7", "/q7"],
  cd4017: ["clk", "clkinh", "reset", "q0", "q1", "q2", "q3", "q4", "q5", "q6", "q7", "q8", "q9", "co"],
  cd4060: ["clk_in", "reset", "q4", "q5", "q6", "q7", "q8", "q9", "q10", "q12", "q13", "q14", "rtc", "ctc"],
  cd4511: ["lt_n", "bl_n", "le", "a", "b", "c", "d", "a_out", "b_out", "c_out", "d_out", "e_out", "f_out", "g_out"],
};
/** Indices into `CORE_W1H_IC_PINS[kind]` that own a driver and a digital slot (the Rust `OUT_*` tables). */
export const CORE_W1H_IC_OUTPUTS: Readonly<Record<string, readonly number[]>> = {
  "74hc595": [5, 6, 7, 8, 9, 10, 11, 12, 13],
  "74hc165": [12, 13],
  cd4017: [3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13],
  cd4060: [2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13],
  cd4511: [7, 8, 9, 10, 11, 12, 13],
};

/** An LED-family shape (codes 30-34): `pins` by the README's table, `params`, and `channels` slots whose base is the blob's only value. */
function ledShape(pins: number, params: number, channels: number): CoreRecordShape {
  return { pins, pinsMax: pins, params, blob: { exact: channels > 0 ? 1 : 0 }, liveParams: [], channelSlots: channels };
}

/** A sequential or memory IC's shape (codes 70-82): `vcc`, `gnd`, `logic` pins, `params` in all, `blob` values in all. */
function w1dShape(logic: number, params: number, blob: number, slots: number): CoreRecordShape {
  return { pins: 2 + logic, pinsMax: 2 + logic, params, blob: { exact: blob }, liveParams: [], digitalSlots: slots };
}

/**
 * A combinational IC's shape: `vcc`, `gnd`, then `logic` pins; one digital
 * slot per output-capable pin. `pairs` is the kind's own delay-tail pair
 * count (0 for a plain W1c kind; 74ls157: 2 (R167), 74ls245: 2 — `CORE_IC_DELAY_PAIRS`),
 * adding `2 * pairs` params on top of the 13 plain IC params.
 */
function icShape(logic: number, outputs: number, pairs = 0): CoreRecordShape {
  return { pins: 2 + logic, pinsMax: 2 + logic, params: CORE_IC_PARAM_COUNT + 2 * pairs, blob: { exact: 1 + logic }, liveParams: [], digitalSlots: outputs };
}

/** Shapes of the kinds ported so far. Grows per sub-wave, in step with core/src/kinds.rs. */
export const CORE_RECORD_SHAPES: ReadonlyMap<number, CoreRecordShape> = new Map<number, CoreRecordShape>([
  [CORE_KIND_CODES.resistor, { pins: 2, pinsMax: 2, params: 1, blob: { exact: 0 }, liveParams: [] }],
  // RESETAREF: two more pins (AREF, RESET; compile/boards.ts `BOARD_CHIP_PINS`) when the document declares them.
  [CORE_KIND_CODES.arduino_uno, { pins: 22, pinsMax: 24, params: 3, blob: { atLeast: 21 }, liveParams: [] }],
  [CORE_KIND_CODES.arduino_nano, { pins: 24, pinsMax: 26, params: 3, blob: { atLeast: 23 }, liveParams: [] }],
  // W7-R7d: `[3v3, gnd, 27 logic pins]`, `[vcc, usb_power, idle, stepS]`, blob `[slotBase, flags x 27, n, rom x n, m, flash x m, script...]`.
  [CORE_KIND_CODES.raspberry_pi_pico, { pins: 29, pinsMax: 30, params: 4, blob: { atLeast: 30 }, liveParams: [] }],
  // `[vcc, gnd, data]`, the 13 IC params then `[variant, humidity, celsius]`, blob `[slotBase, dataFlags, board + 1, boardPin]`.
  // W4AVR-34: blob `[slotBase, 0, (board + 1, pin) ...]`, every board with an I/O pin on DATA.
  [CORE_KIND_CODES.dht, { pins: 3, pinsMax: 3, params: CORE_IC_PARAM_COUNT + 3, blob: { atLeast: 4 }, liveParams: [] }],
  // `[vcc, gnd]`, the 13 IC params then `[address, celsius, pascals]`, blob `[slotBase, board + 1]`.
  // W4AVR-34: blob `[slotBase, board + 1 ...]`, every board whose bus it is on.
  [CORE_KIND_CODES.bmp280, { pins: 2, pinsMax: 2, params: CORE_IC_PARAM_COUNT + 3, blob: { atLeast: 2 }, liveParams: [] }],
  // W4AVR-34: `[vcc, gnd]`, the 13 IC params then `[address, height, externalVcc]`, blob as the BMP280's.
  [CORE_KIND_CODES.ssd1306, { pins: 2, pinsMax: 2, params: CORE_IC_PARAM_COUNT + 3, blob: { atLeast: 2 }, liveParams: [] }],
  [CORE_KIND_CODES.hd44780, { pins: 13, pinsMax: 13, params: CORE_IC_PARAM_COUNT, blob: { exact: 23 }, liveParams: [] }],
  [CORE_KIND_CODES.max7219, { pins: 5, pinsMax: 5, params: CORE_IC_PARAM_COUNT, blob: { exact: 8 }, liveParams: [] }],
  [CORE_KIND_CODES.servo, { pins: 3, pinsMax: 3, params: CORE_IC_PARAM_COUNT + CORE_SERVO_PARAM_COUNT, blob: { exact: 4 }, liveParams: [] }],
  [CORE_KIND_CODES.voltage_source, { pins: 2, pinsMax: 2, params: 1, blob: { exact: 0 }, liveParams: [0] }],
  [CORE_KIND_CODES.capacitor, { pins: 2, pinsMax: 2, params: 3, blob: { exact: 0 }, liveParams: [] }],
  [CORE_KIND_CODES.switch, { pins: 2, pinsMax: 2, params: 1, blob: { exact: 0 }, liveParams: [0] }],
  [CORE_KIND_CODES.push_button, { pins: 2, pinsMax: 2, params: 1, blob: { exact: 0 }, liveParams: [0] }],
  [CORE_KIND_CODES.spdt_switch, { pins: 3, pinsMax: 3, params: 1, blob: { exact: 0 }, liveParams: [0] }],
  [CORE_KIND_CODES.dip_switch, { pins: 4, pinsMax: 16, params: 9, blob: { exact: 0 }, liveParams: [1, 2, 3, 4, 5, 6, 7, 8] }],
  // W1g (core/README.md, "Fuse and PTC records"): positional pins, no slots, no live params.
  [CORE_KIND_CODES.fuse, { pins: 2, pinsMax: 2, params: CORE_FUSE_PARAM_COUNT, blob: { exact: 0 }, liveParams: [] }],
  [CORE_KIND_CODES.ptc_fuse, { pins: 2, pinsMax: 2, params: CORE_PTC_FUSE_PARAM_COUNT, blob: { exact: 0 }, liveParams: [] }],
  [CORE_KIND_CODES.buzzer, { pins: 2, pinsMax: 2, params: CORE_BUZZER_PARAM_COUNT, blob: { exact: 0 }, liveParams: [] }],
  [CORE_KIND_CODES.speaker, { pins: 2, pinsMax: 2, params: CORE_SPEAKER_PARAM_COUNT, blob: { exact: 0 }, liveParams: [] }],
  // W1f sources (core/README.md, "Source records"): positional pins except the battery's `pos`/`neg`; no live params.
  [CORE_KIND_CODES.battery_pack, { pins: 2, pinsMax: 2, params: CORE_BATTERY_PARAM_COUNT, blob: { table: true }, liveParams: [] }],
  [CORE_KIND_CODES.bench_psu, { pins: 2, pinsMax: 2, params: CORE_BENCH_PSU_PARAM_COUNT, blob: { exact: 0 }, liveParams: [] }],
  [CORE_KIND_CODES.clock, { pins: 2, pinsMax: 2, params: CORE_CLOCK_PARAM_COUNT, blob: { exact: 1 }, liveParams: [], digitalSlots: 1 }],
  [CORE_KIND_CODES.clock_gen, { pins: 2, pinsMax: 2, params: CORE_CLOCK_PARAM_COUNT, blob: { exact: 1 }, liveParams: [], digitalSlots: 1 }],
  [CORE_KIND_CODES.pulse_source, { pins: 2, pinsMax: 2, params: CORE_PULSE_PARAM_COUNT, blob: { exact: 1 }, liveParams: [], digitalSlots: 1 }],
  [CORE_KIND_CODES.pulse_gen, { pins: 2, pinsMax: 2, params: CORE_PULSE_PARAM_COUNT, blob: { exact: 1 }, liveParams: [], digitalSlots: 1 }],
  [CORE_KIND_CODES.section_anchor, { pins: 1, pinsMax: 1, params: 0, blob: { exact: 0 }, liveParams: [] }],
  [CORE_KIND_CODES.led, ledShape(2, CORE_LED_PARAM_COUNT, 0)],
  [CORE_KIND_CODES.diode, ledShape(2, CORE_LED_PARAM_COUNT, 0)],
  [CORE_KIND_CODES.schottky_diode, ledShape(2, CORE_LED_PARAM_COUNT, 0)],
  [CORE_KIND_CODES.zener_diode, ledShape(2, CORE_ZENER_PARAM_COUNT, 0)],
  [CORE_KIND_CODES.tvs_diode, ledShape(2, CORE_ZENER_PARAM_COUNT, 0)],
  [CORE_KIND_CODES.bjt_npn, { pins: 3, pinsMax: 3, params: CORE_BJT_PARAM_COUNT, blob: { exact: 0 }, liveParams: [] }],
  [CORE_KIND_CODES.bjt_pnp, { pins: 3, pinsMax: 3, params: CORE_BJT_PARAM_COUNT, blob: { exact: 0 }, liveParams: [] }],
  [CORE_KIND_CODES.nmos, { pins: 3, pinsMax: 3, params: CORE_MOS_PARAM_COUNT, blob: { exact: 0 }, liveParams: [] }],
  [CORE_KIND_CODES.pmos, { pins: 3, pinsMax: 3, params: CORE_MOS_PARAM_COUNT, blob: { exact: 0 }, liveParams: [] }],
  [CORE_KIND_CODES.rgb_led, ledShape(4, CORE_RGB_LED_PARAM_COUNT, 3)],
  [CORE_KIND_CODES.bicolor_led, ledShape(3, CORE_BICOLOR_LED_PARAM_COUNT, 2)],
  [CORE_KIND_CODES.seg7_cc, ledShape(10, CORE_SEG7_PARAM_COUNT, 8)],
  [CORE_KIND_CODES.seg7_ca, ledShape(10, CORE_SEG7_PARAM_COUNT, 8)],
  // NE555: pins `8 1 2 3 4 5 6 7`, the 13 IC params with 7-9, 11 and 12 forced to 0, blob `[slotBase, 6 pin flags]`, all 0 but CV's.
  // W3-C: lm393 pins `1..8` positional, params `[vcc_min, vcc_max, io_max, no_return]` (W3-C4 added no_return); tl431 pins `[ref, anode, cathode]`,
  // params `[ambient_c]`. No blob, no slots.
  [CORE_KIND_CODES.lm393, { pins: 8, pinsMax: 8, params: 4, blob: { exact: 0 }, liveParams: [] }],
  // W3-O: op-amp pins `1..8` positional, params `[vcc_min, vcc_max, gain, r_out, i_src, i_snk, i_q, gbw, slew]`.
  [CORE_KIND_CODES.lm358, { pins: 8, pinsMax: 8, params: 9, blob: { exact: 0 }, liveParams: [] }],
  [CORE_KIND_CODES.mcp6002, { pins: 8, pinsMax: 8, params: 9, blob: { exact: 0 }, liveParams: [] }],
  [CORE_KIND_CODES.lm386, { pins: 8, pinsMax: 8, params: 9, blob: { exact: 0 }, liveParams: [] }],
  [CORE_KIND_CODES.tl431, { pins: 3, pinsMax: 3, params: 1, blob: { exact: 0 }, liveParams: [] }],
  // W3-R: pins `[in, gnd|adj, out, datum]`, params `[vreg, vdropout, iLimit, iq, r_pull]`.
  [CORE_KIND_CODES.linear_reg, { pins: 5, pinsMax: 5, params: 5, blob: { exact: 0 }, liveParams: [] }],
  [CORE_KIND_CODES.lm317, { pins: 5, pinsMax: 5, params: 5, blob: { exact: 0 }, liveParams: [] }],
  // W3-F: njfet/pjfet pins `[d, g, s]`, params `[vto, idss, lambda, Is]`; opto_npn pins `[led_a, led_k, c, e, b]` (b
  // the internal node), params `[ctr, betaF, vf, iRated, Is]`; scr `[a, k, g]` and triac `[mt1, mt2, g]`, params
  // `[vgt, igt, ih, vtm, ron]`; analog_switch `[a, b, ctrl]`, params `[ron, roff]`. All by id; no blob, no slots.
  [CORE_KIND_CODES.njfet, { pins: 3, pinsMax: 3, params: 4, blob: { exact: 0 }, liveParams: [] }],
  [CORE_KIND_CODES.pjfet, { pins: 3, pinsMax: 3, params: 4, blob: { exact: 0 }, liveParams: [] }],
  [CORE_KIND_CODES.opto_npn, { pins: 5, pinsMax: 5, params: 5, blob: { exact: 0 }, liveParams: [] }],
  [CORE_KIND_CODES.scr, { pins: 3, pinsMax: 3, params: 5, blob: { exact: 0 }, liveParams: [] }],
  [CORE_KIND_CODES.triac, { pins: 3, pinsMax: 3, params: 5, blob: { exact: 0 }, liveParams: [] }],
  [CORE_KIND_CODES.analog_switch, { pins: 3, pinsMax: 3, params: 2, blob: { exact: 0 }, liveParams: [] }],
  // W3-X: pins `[in+, in-, out+, out-, X]`, params `[vout, eta, iLimit, vinMin, vinMax, vdropout, hysteresis]`.
  [CORE_KIND_CODES.dcdc_converter, { pins: 5, pinsMax: 5, params: 7, blob: { exact: 0 }, liveParams: [] }],
  [CORE_KIND_CODES.ne555, { pins: 8, pinsMax: 8, params: CORE_IC_PARAM_COUNT, blob: { exact: 7 }, liveParams: [], digitalSlots: 1 }],
  [CORE_KIND_CODES["74ls00"], icShape(12, 4, 1)],
  [CORE_KIND_CODES["74ls04"], icShape(12, 6, 1)],
  [CORE_KIND_CODES["74ls08"], icShape(12, 4, 1)],
  [CORE_KIND_CODES["74ls32"], icShape(12, 4)],
  [CORE_KIND_CODES["74ls86"], icShape(12, 4, 2)],
  [CORE_KIND_CODES["74ls157"], icShape(14, 4, 2)],
  [CORE_KIND_CODES["74ls283"], icShape(14, 5, 2)],
  [CORE_KIND_CODES["74hc138"], icShape(14, 8)],
  [CORE_KIND_CODES["74hc14"], icShape(12, 6)],
  [CORE_KIND_CODES["74ls47"], icShape(14, 7)],
  [CORE_KIND_CODES["74ls245"], icShape(18, 16, 2)],
  [CORE_KIND_CODES["74ls153"], icShape(14, 2, 3)],
  [CORE_KIND_CODES["74ls02"], icShape(12, 4)],
  [CORE_KIND_CODES["74hc00"], icShape(12, 4)],
  [CORE_KIND_CODES["74hc02"], icShape(12, 4)],
  [CORE_KIND_CODES["74hc04"], icShape(12, 6)],
  [CORE_KIND_CODES["74hc08"], icShape(12, 4)],
  [CORE_KIND_CODES["74hc32"], icShape(12, 4)],
  [CORE_KIND_CODES["74hc86"], icShape(12, 4)],
  [CORE_KIND_CODES["74hc283"], icShape(14, 5, 2)],
  [CORE_KIND_CODES["74ls161"], w1dShape(14, 21, 1 + 14, 5)],
  [CORE_KIND_CODES["74ls173"], w1dShape(14, 21, 1 + 14, 4)],
  [CORE_KIND_CODES["74hc74"], w1dShape(12, 17, 1 + 12, 4)],
  // The 189's blob is `[slotBase, pinFlags x 14]`, or that and its sixteen preload nibbles.
  [CORE_KIND_CODES["74ls189"], { ...w1dShape(14, 23, 1 + 14, 4), blob: { either: [1 + 14, 1 + 14 + CORE_RAM_189_PRELOAD_WORDS] } }],
  [CORE_KIND_CODES["28c16"], w1dShape(22, CORE_EEPROM_PARAM_COUNT, 1 + 22 + 2048 / 4, 8)],
  [CORE_KIND_CODES["28c256"], w1dShape(26, CORE_EEPROM_PARAM_COUNT, 1 + 26 + 32768 / 4, 8)],
  // W1h (core/README.md W1h contract). The ldr, push_dpdt and current_source are in CORE_IMPLEMENTED_KINDS
  // (H1b); the rest are shapes only until their item lands.
  [CORE_KIND_CODES.potentiometer, { pins: 3, pinsMax: 3, params: CORE_POT_PARAM_COUNT, blob: { exact: 0 }, liveParams: [0, 1] }],
  [CORE_KIND_CODES.trimmer, { pins: 3, pinsMax: 3, params: CORE_POT_PARAM_COUNT, blob: { exact: 0 }, liveParams: [0, 1] }],
  [CORE_KIND_CODES.ldr, { pins: 2, pinsMax: 2, params: CORE_LDR_PARAM_COUNT, blob: { exact: 0 }, liveParams: [0] }],
  [CORE_KIND_CODES.thermistor, { pins: 2, pinsMax: 2, params: CORE_THERMISTOR_PARAM_COUNT, blob: { exact: 0 }, liveParams: [4] }],
  [CORE_KIND_CODES.inductor, { pins: 2, pinsMax: 2, params: CORE_INDUCTOR_PARAM_COUNT, blob: { exact: 0 }, liveParams: [] }],
  [
    CORE_KIND_CODES.resistor_array,
    { pins: 8, pinsMax: 8, params: CORE_RESISTOR_ARRAY_PARAM_COUNT, blob: { exact: 1 }, liveParams: [], channelSlots: CORE_RESISTOR_ARRAY_CHANNELS },
  ],
  [CORE_KIND_CODES.coupled_inductor, { pins: 4, pinsMax: 4, params: CORE_COUPLED_INDUCTOR_PARAM_COUNT, blob: { exact: 0 }, liveParams: [] }],
  [CORE_KIND_CODES.push_dpdt, { pins: 6, pinsMax: 6, params: CORE_PUSH_DPDT_PARAM_COUNT, blob: { exact: 0 }, liveParams: [0] }],
  [CORE_KIND_CODES.signal_gen, { pins: 2, pinsMax: 2, params: CORE_SIGNAL_GEN_PARAM_COUNT, blob: { atLeast: 1 }, liveParams: [] }],
  [CORE_KIND_CODES.current_source, { pins: 2, pinsMax: 2, params: CORE_CURRENT_SOURCE_PARAM_COUNT, blob: { exact: 0 }, liveParams: [0, 1] }],
  [CORE_KIND_CODES.cd4511, w1dShape(14, CORE_IC_PARAM_COUNT + 2 * 3, 1 + 14, 7)],
  [CORE_KIND_CODES["74hc595"], w1dShape(14, CORE_IC_PARAM_COUNT + 2 * 5, 1 + 14, 9)],
  [CORE_KIND_CODES["74hc165"], w1dShape(14, CORE_IC_PARAM_COUNT + 2 * 3, 1 + 14, 2)],
  [CORE_KIND_CODES.cd4017, w1dShape(14, CORE_IC_PARAM_COUNT + 2 * 3, 1 + 14, 12)],
  [CORE_KIND_CODES.cd4060, w1dShape(14, CORE_IC_PARAM_COUNT + 2 * 3, 1 + 14, 13)],
  // W1g synthetic records (core/README.md, "Rating record", "Thermal record"): no pins, no blob. Their
  // order and `device` references span records, so compile/thermal.ts checks those (`checkSlowRecords`).
  [CORE_KIND_CODES.rating, { pins: 0, pinsMax: 0, params: CORE_RATING_PARAM_COUNT, blob: { exact: 0 }, liveParams: [] }],
  [CORE_KIND_CODES.thermal, { pins: 0, pinsMax: 0, params: CORE_THERMAL_PARAM_COUNT, blob: { exact: 0 }, liveParams: [] }],
]);
