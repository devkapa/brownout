/**
 * findRegenerativeLoops(): which transistors the engine checks for a balance
 * point no real circuit rests at. A board whose transistors form no such loop
 * must come back empty, because then its steps do no extra work and stay
 * exactly as they were.
 */
import { describe, expect, it } from "vitest";
import { buildNets } from "../../../src/sim/engine/graph.js";
import { findRegenerativeLoops } from "../../../src/sim/engine/regenerative-loops.js";

/** Parts as "id kind net net ..."; pins are numbered in that order, and "+" and "-" are the supply's. */
function loops(...lines: string[]): string[] {
  const components = [{ id: "v", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }] }];
  const onNet = new Map<string, [string, string][]>([["+", [["v", "pos"]]], ["-", [["v", "neg"]]]]);
  for (const line of lines) {
    const [id, kind, ...nets] = line.split(" ") as [string, string, ...string[]];
    components.push({ id, kind, pins: nets.map((_, pin) => ({ id: `p${pin}` })) });
    nets.forEach((net, pin) => onNet.set(net, [...(onNet.get(net) ?? []), [id, `p${pin}`]]));
  }
  const wires = [...onNet.values()].flatMap((pins) =>
    pins.slice(1).map((pin, i) => ({
      from_component: pins[i]![0],
      from_pin: pins[i]![1],
      to_component: pin[0],
      to_pin: pin[1],
    })),
  );
  return findRegenerativeLoops(components, buildNets({ components, wires })).map((loop) => loop.join("+")).sort();
}

// Transistor pins: collector base emitter, or drain gate source.
const BLINKER = (p: string) => [
  `${p}rc1 resistor + ${p}c1`, `${p}rc2 resistor + ${p}c2`, `${p}rb1 resistor + ${p}b1`, `${p}rb2 resistor + ${p}b2`,
  `${p}k1 capacitor ${p}c1 ${p}b2`, `${p}k2 capacitor ${p}c2 ${p}b1`,
  `${p}q1 bjt_npn ${p}c1 ${p}b1 -`, `${p}q2 bjt_npn ${p}c2 ${p}b2 -`,
];

describe("finds transistors that can switch each other over", () => {
  it.each<[string, string[], string[]]>([
    ["a blinker", BLINKER(""), ["q1+q2"]],
    ["two blinkers, apart", [...BLINKER("x"), ...BLINKER("y")], ["xq1+xq2", "yq1+yq2"]],
    ["a latch of an NPN and a PNP", ["q1 bjt_npn x y -", "q2 bjt_pnp y x +", "r resistor y -"], ["q1+q2"]],
    [
      "a Schmitt trigger, through the shared emitter resistor",
      ["ri resistor in b1", "vi potentiometer + in -", "rc1 resistor + c1", "rc2 resistor + c2", "rx resistor c1 b2", "re resistor e -", "q1 bjt_npn c1 b1 e", "q2 bjt_npn c2 b2 e"],
      ["q1+q2"],
    ],
    [
      "a latch of diode-and-resistor gates, two parts from output to input",
      [
        "rc1 resistor + c1", "rc2 resistor + c2",
        "d1 diode g2 c1", "p2 resistor + g2", "s2 diode g2 b2", "d2 diode g1 c2", "p1 resistor + g1", "s1 diode g1 b1",
        "q1 bjt_npn c1 b1 -", "q2 bjt_npn c2 b2 -",
      ],
      ["q1+q2"],
    ],
    [
      "a blinker with a resistor either side of each capacitor",
      [
        ...["rc1 resistor + c1", "rc2 resistor + c2", "rb1 resistor + d1", "rb2 resistor + d2"],
        ...["s1 resistor c1 m1", "k1 capacitor m1 d2", "p2 resistor d2 b2", "s2 resistor c2 m2", "k2 capacitor m2 d1", "p1 resistor d1 b1"],
        ...["q1 bjt_npn c1 b1 -", "q2 bjt_npn c2 b2 -"],
      ],
      ["q1+q2"],
    ],
    [
      "a blinker listed after sixteen drivers on a sense resistor",
      ["sense resistor e -", ...Array.from({ length: 16 }, (_, i) => [`r${i} resistor + x${i}`, `b${i} resistor in y${i}`, `t${i} bjt_npn x${i} y${i} e`]).flat(), ...BLINKER("")],
      ["q1+q2"],
    ],
  ])("%s", (_name, lines, expected) => {
    expect(loops(...lines)).toEqual(expected);
  });
});

describe("finds none in", () => {
  it.each<[string, string[]]>([
    ["LED drivers on one supply", [1, 2, 3].flatMap((i) => [`d${i} led + a${i}`, `r${i} resistor a${i} c${i}`, `b${i} resistor in${i} b${i}`, `s${i} switch + in${i}`, `q${i} bjt_npn c${i} b${i} -`])],
    // Their emitters share a net that is a supply line, not a signal.
    ["PNP LED drivers behind a power switch", ["sw switch + rail", ...[1, 2, 3, 4].flatMap((i) => [`u${i} resistor rail b${i}`, `b${i} resistor b${i} in${i}`, `s${i} switch in${i} -`, `q${i} bjt_pnp c${i} b${i} rail`, `r${i} resistor c${i} a${i}`, `d${i} led a${i} -`])]],
    ["NPN drivers on one sense resistor", ["sense resistor e -", ...[1, 2, 3, 4].flatMap((i) => [`r${i} resistor + c${i}`, `b${i} resistor in b${i}`, `q${i} bjt_npn c${i} b${i} e`]), "s switch + in"]],
    ["a Darlington pair", ["r resistor + c", "b resistor in b1", "s switch + in", "q1 bjt_npn c b1 m", "q2 bjt_npn c m -"]],
    ["a push-pull follower", ["b resistor in b", "s switch + in", "q1 bjt_npn + b o", "q2 bjt_pnp - b o", "l speaker o -"]],
    ["a current mirror", ["r resistor + x", "q1 bjt_npn x x -", "q2 bjt_npn y x -", "l resistor + y"]],
    [
      "an H-bridge",
      ["m dc_motor o1 o2", "s1 switch + i1", "s2 switch + i2", "g1 resistor i1 -", "g2 resistor i2 -", "q1 nmos o1 i1 -", "q2 pmos o1 i1 +", "q3 nmos o2 i2 -", "q4 pmos o2 i2 +"],
    ],
    ["a two-stage amplifier with feedback, which holds itself steady", ["r1 resistor + c1", "r2 resistor + c2", "e resistor e2 -", "f resistor e2 b1", "q1 bjt_npn c1 b1 -", "q2 bjt_npn c2 c1 e2"]],
    ["a ring of three inverters, which has no balance to fall from", [1, 2, 3].flatMap((i) => [`r${i} resistor + c${i}`, `x${i} resistor c${i} b${(i % 3) + 1}`, `q${i} bjt_npn c${i} b${i} -`])],
  ])("%s", (_name, lines) => {
    expect(loops(...lines)).toEqual([]);
  });
});
