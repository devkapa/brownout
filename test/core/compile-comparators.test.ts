/**
 * W3-C2: compile/comparators.ts. `lm393` compiles to the comparator kernel
 * record (code 44, in the 40-89 IC block: it has a VCC pin) and `tl431` to the
 * shunt-reference record (code 114, outside that block: it has no supply
 * range, so compile/thermal.ts would decline it there). Shapes mirror
 * core/src/kinds.rs (comparator.rs, shunt_ref.rs).
 */
import { afterEach, describe, expect, it } from "vitest";
import { SimEngine, type SimCircuit } from "../../src/sim/engine/sim-engine.js";
import { compileCircuit } from "../../src/core/compile/index.js";
import { findSectionAnchors, noSupplyReturnIds, SUPPLY_GATED_KINDS } from "../../src/core/compile/sources.js";
import { supplyPinsForComponent } from "../../src/sim/engine/sim-engine.js";
import { buildCoreNodes, corePinKey } from "../../src/core/compile/topology.js";
import { decodeProgram } from "../../src/core/format.js";
import { CORE_IMPLEMENTED_KINDS, CORE_KIND_CODES } from "../../src/core/kinds.js";
import { BUNDLED_DEFAULT_PARTS, resetPartLibrary } from "../../src/parts/part-library.js";

type SimComponent = SimCircuit["components"][number];
type Wire = SimCircuit["wires"][number];

afterEach(() => resetPartLibrary());

const w = (a: string, ap: string, b: string, bp: string): Wire => ({ from_component: a, from_pin: ap, to_component: b, to_pin: bp });
const src = (id: string, voltage: number): SimComponent => ({ id, kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage } });
const res = (id: string, resistance: number): SimComponent => ({ id, kind: "resistor", pins: [{ id: "a" }, { id: "b" }], params: { resistance } });

/** wave4's first LM393 case: 5 V supply, IN+ 3 V, IN- 2.5 V, a 10 k pull-up on OUT1. */
function lm393Circuit(opts: { openVcc?: boolean; params?: Record<string, number> } = {}): SimCircuit {
  const components: SimComponent[] = [
    src("v1", 5),
    src("vin", 3),
    src("vref", 2.5),
    res("rp", 10_000),
    { id: "u1", kind: "lm393", pins: ["1", "2", "3", "4", "5", "6", "7", "8"].map((id) => ({ id })), params: opts.params ?? {} },
  ];
  const wires: Wire[] = [
    w("v1", "pos", "rp", "a"),
    w("v1", "neg", "u1", "4"),
    w("vin", "pos", "u1", "3"),
    w("vin", "neg", "v1", "neg"),
    w("vref", "pos", "u1", "2"),
    w("vref", "neg", "v1", "neg"),
    w("u1", "1", "rp", "b"),
  ];
  if (!opts.openVcc) wires.push(w("v1", "pos", "u1", "8"));
  return { components, wires };
}

/** wave4's TL431 regulator: 5 V through 1 k into the cathode, REF tied to the cathode. */
function tl431Circuit(cathodeOnGround = false, temperatureC?: number): SimCircuit {
  const components: SimComponent[] = [
    src("vcc", 5),
    res("r1", 1000),
    { id: "u1", kind: "tl431", pins: [{ id: "ref" }, { id: "anode" }, { id: "cathode" }], params: {} },
  ];
  const wires: Wire[] = cathodeOnGround
    ? [w("vcc", "pos", "r1", "a"), w("r1", "b", "u1", "ref"), w("u1", "anode", "vcc", "neg"), w("u1", "cathode", "vcc", "neg")]
    : [w("vcc", "pos", "r1", "a"), w("r1", "b", "u1", "cathode"), w("r1", "b", "u1", "ref"), w("u1", "anode", "vcc", "neg")];
  return { components, wires, ...(temperatureC === undefined ? {} : { environment: { temperatureC } }) };
}

function record(circuit: SimCircuit, id: string) {
  const result = compileCircuit(circuit);
  if (!result.ok) throw new Error(`declined: ${result.reasons.join(", ")}`);
  const decoded = decodeProgram(result.compiled.program);
  const index = circuit.components.findIndex((c) => c.id === id);
  const device = decoded.devices.find((d) => d.componentIndex === index)!;
  return { kindCode: device.kindCode, params: [...device.params], pins: device.pins.map((p) => p.node), blob: [...device.blob] };
}

function reasons(circuit: SimCircuit): string[] {
  const result = compileCircuit(circuit);
  return result.ok ? [] : [...result.reasons];
}

describe("W3-C2 kind codes", () => {
  it("lm393 is 44 (IC block), tl431 is 114 (outside it); both implemented", () => {
    expect((CORE_KIND_CODES as Record<string, number>).lm393).toBe(44);
    expect((CORE_KIND_CODES as Record<string, number>).tl431).toBe(114);
    expect(CORE_IMPLEMENTED_KINDS.has("lm393")).toBe(true);
    expect(CORE_IMPLEMENTED_KINDS.has("tl431")).toBe(true);
  });
});

describe("compileLm393", () => {
  it("emits eight pins in catalog order and [vcc_min, vcc_max, io_max] from the catalog", () => {
    const r = record(lm393Circuit(), "u1");
    expect(r.kindCode).toBe(44);
    expect(r.pins).toHaveLength(8);
    expect(r.blob).toEqual([]);
    expect(r.params).toEqual([2, 36, 0.016, 0]);
    // OUT1 = rp.b, GND (pin 4) = the datum, VCC (pin 8) = v1.pos.
    expect(r.pins[3]).toBe(0);
    expect(r.pins[7]).not.toBe(0);
    expect(r.pins[0]).not.toBe(r.pins[7]);
  });

  it("compiles an open supply pin with its open flag (W3-C3: the kernel reads it as classic's unpowered chip)", () => {
    expect(reasons(lm393Circuit({ openVcc: true }))).toEqual([]);
    const result = compileCircuit(lm393Circuit({ openVcc: true }));
    if (!result.ok) throw new Error("declined");
    const index = lm393Circuit({ openVcc: true }).components.findIndex((c) => c.id === "u1");
    const device = decodeProgram(result.compiled.program).devices.find((d) => d.componentIndex === index)!;
    expect(device.pins[7]!.open).toBe(true);
    expect(device.pins[3]!.open).toBe(false);
  });

  it("carries classic's no-supply-return verdict as param 3 and leaves the chip out of the section union (W3-C4)", () => {
    const circuit = noReturnCircuit(false);
    expect(record(circuit, "u1").params).toEqual([2, 36, 0.016, 1]);
    expect(record(noReturnCircuit(true), "u1").params).toEqual([2, 36, 0.016, 0]);
    // Classic anchors the loose island (pin 4 and rg) and unit 2's three unwired pins (5, 6, 7) each on their own;
    // joined through the chip they would have none.
    const result = compileCircuit(circuit);
    if (!result.ok) throw new Error("declined");
    expect(result.compiled.devices.filter((d) => d.kind === "section_anchor")).toHaveLength(4);
    const withReturn = compileCircuit(noReturnCircuit(true));
    if (!withReturn.ok) throw new Error("declined");
    expect(withReturn.compiled.devices.filter((d) => d.kind === "section_anchor")).toHaveLength(0);
  });

  it("noSupplyReturnIds and the section anchors are classic's, chains of gated chips included", () => {
    const boards: SimCircuit[] = [lm393Circuit(), lm393Circuit({ openVcc: true }), noReturnCircuit(false), noReturnCircuit(true), chainCircuit(false), chainCircuit(true)];
    for (const circuit of boards) {
      const engine = new SimEngine();
      engine.load(circuit);
      const internals = engine as unknown as { _noSupplyReturnIds: ReadonlySet<string>; _isolatedSectionAnchorRows: readonly number[] };
      const built = buildCoreNodes(circuit);
      expect([...noSupplyReturnIds(circuit, built)].sort()).toEqual([...internals._noSupplyReturnIds].sort());
      // Classic's anchor row r is core node r + 1 (compile/sources.ts findSectionAnchors). GATE37: equal on every board,
      // chainCircuit(false)'s waiting 74LS00 included (it joined the union before, as an ungated kind).
      expect(findSectionAnchors(circuit, built).map((a) => a.node)).toEqual([...internals._isolatedSectionAnchorRows].map((r) => r + 1).sort((a, b) => a - b));
    }
    expect([...noSupplyReturnIds(chainCircuit(false), buildCoreNodes(chainCircuit(false)))].sort()).toEqual(["g1", "u1"]);
    expect([...noSupplyReturnIds(chainCircuit(true), buildCoreNodes(chainCircuit(true)))]).toEqual([]);
  });
});

describe("GATE37: every supply-gated kind with no supply return (ruling R182)", () => {
  /**
   * Each SUPPLY_GATED_KINDS part with VCC on a 5 V rail and GND only on a 100 ohm resistor whose far leg is loose (its
   * other pins unwired), and the same with that leg on the rail's return: classic's waiting set and section anchors,
   * and the part's records. Waiting, its IC-family record (VCC and GND first) carries both supply pins open, classic's
   * suppliesConnected false; the lm393 carries it as param 3 (W3-C4), its supply pins unflagged. With the return,
   * nothing is flagged.
   */
  const gatedBoard = (kind: string, returned: boolean): SimCircuit => {
    const part = BUNDLED_DEFAULT_PARTS.find((x) => x.kind === kind);
    if (!part) throw new Error(`no bundled catalog part for ${kind}`);
    const u: SimCircuit["components"][number] = { id: "u", kind, catalogUid: part.uid, pins: part.pin_layout.map((x) => ({ id: x.id })), params: {} };
    const { vccPin, gndPin } = supplyPinsForComponent(u);
    if (vccPin === null || gndPin === null) throw new Error(`${kind}: no supply pins`);
    return {
      components: [{ id: "v1", kind: "voltage_source", pins: [{ id: "pos" }, { id: "neg" }], params: { voltage: 5 } }, u, res("rg", 100)],
      wires: [w("v1", "pos", "u", vccPin), w("u", gndPin, "rg", "a"), ...(returned ? [w("rg", "b", "v1", "neg")] : [])],
    };
  };
  for (const kind of SUPPLY_GATED_KINDS) {
    it(`${kind}: classic's waiting set and anchors; supply records flagged open only while waiting`, () => {
      for (const returned of [false, true]) {
        const circuit = gatedBoard(kind, returned);
        const engine = new SimEngine();
        engine.load(circuit);
        const internals = engine as unknown as { _noSupplyReturnIds: ReadonlySet<string>; _isolatedSectionAnchorRows: readonly number[] };
        expect([...internals._noSupplyReturnIds]).toEqual(returned ? [] : ["u"]);
        const built = buildCoreNodes(circuit);
        expect([...noSupplyReturnIds(circuit, built)]).toEqual(returned ? [] : ["u"]);
        // A 555's CTL divider, which classic lacks, ties pins 5 and 1 to VCC's rail: they need no anchor (compile/sources.ts).
        const divided = kind === "ne555" ? ["5", "1"].map((pin) => built.pinNode.get(corePinKey("u", pin))) : [];
        const rows = [...internals._isolatedSectionAnchorRows].map((r) => r + 1).filter((node) => !divided.includes(node));
        expect(findSectionAnchors(circuit, built).map((a) => a.node)).toEqual(rows.sort((a, b) => a - b));
        const result = compileCircuit(circuit);
        // A display bus on no board's pins is declined (compile/boards.ts); hd44780-classic runs one waiting on a board.
        if (!result.ok && (kind === "hd44780" || kind === "max7219")) {
          expect(result.reasons).toEqual([`topology:${kind}-bus:u`]);
          continue;
        }
        if (!result.ok) throw new Error(`declined: ${result.reasons.join(", ")}`);
        const index = circuit.components.findIndex((c) => c.id === "u");
        const device = decodeProgram(result.compiled.program).devices.find((d) => d.componentIndex === index && d.kindCode === CORE_KIND_CODES[kind as keyof typeof CORE_KIND_CODES])!;
        if (kind === "lm393") {
          expect(device.params[3]).toBe(returned ? 0 : 1);
          expect([device.pins[7]!.open, device.pins[3]!.open]).toEqual([false, false]);
        } else {
          expect([device.pins[0]!.open, device.pins[1]!.open]).toEqual([!returned, !returned]);
        }
      }
    });
  }
});

/** wave4's no-return case: VCC on the 5 V rail, GND (pin 4) only on rg, whose far leg is loose unless `returned`. */
function noReturnCircuit(returned: boolean): SimCircuit {
  const circuit = lm393Circuit();
  circuit.components.push(res("rg", 1000));
  circuit.wires = circuit.wires.filter((x) => !(x.to_component === "u1" && x.to_pin === "4"));
  circuit.wires.push(w("u1", "4", "rg", "a"));
  if (returned) circuit.wires.push(w("rg", "b", "v1", "neg"));
  return circuit;
}

/**
 * A chain: the lm393's GND reaches the rail's return only through a 74LS00 (its input 1a), whose own gnd is on the
 * rail's return and whose vcc is on rg. With rg's far leg on the rail the 74LS00 joins, and on the next pass the lm393
 * (earlier in circuit order) joins through it; with that leg loose both wait.
 */
function chainCircuit(returned: boolean): SimCircuit {
  const circuit = noReturnCircuit(false);
  const pins = ["1a", "1b", "1y", "2a", "2b", "2y", "gnd", "3y", "3a", "3b", "4y", "4a", "4b", "vcc"];
  circuit.components.push({ id: "g1", kind: "74ls00", pins: pins.map((id) => ({ id })), params: {} });
  circuit.wires = circuit.wires.filter((x) => !(x.from_component === "u1" && x.from_pin === "4"));
  circuit.wires.push(w("u1", "4", "g1", "1a"), w("g1", "gnd", "v1", "neg"), w("g1", "vcc", "rg", "a"));
  if (returned) circuit.wires.push(w("rg", "b", "v1", "pos"));
  return circuit;
}

describe("compileTl431", () => {
  it("emits [ref, anode, cathode] and the load-time ambient", () => {
    const r = record(tl431Circuit(), "u1");
    expect(r.kindCode).toBe(114);
    expect(r.blob).toEqual([]);
    expect(r.params).toEqual([25]);
    expect(r.pins[1]).toBe(0);
    expect(r.pins[0]).toBe(r.pins[2]);
    expect(record(tl431Circuit(false, 40), "u1").params).toEqual([40]);
  });

  it("is not declined by compile/thermal.ts's IC scan (no vcc_range)", () => {
    expect(reasons(tl431Circuit()).filter((x) => x.includes("no-vcc-range"))).toEqual([]);
  });

  it("declines the cathode on ground (classic stamps nothing yet publishes I_ka, Q-W3-62)", () => {
    expect(reasons(tl431Circuit(true))).toContain("unsupported-feature:tl431-cathode-on-ground:u1");
  });
});
