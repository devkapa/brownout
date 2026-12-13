/**
 * G-0 item 3's checks: the stored ngspice references match the decks, the
 * cases the core can run today (a resistive divider `.op`, an RC step
 * `.tran`) pass against them with the classic test's envelopes, the check can
 * fail (a 5 % wrong circuit is rejected), and every other case is still
 * declined by the core for exactly the packages it waits on.
 */
import { beforeAll, describe, expect, it } from "vitest";
import { initCore } from "../../../src/core/wasm.js";
import {
  NGSPICE_CASES,
  OP_LINEAR,
  buildCoreCircuit,
  compareOp,
  compareTran,
  findNgspice,
  generateReference,
  loadReference,
  ngspiceDeckFor,
  runCaseOnCore,
  waitsFor,
  type NgspiceCase,
} from "./ngspice-deck.js";

// P0-MAG: the K-coupled transformer runs on the core (coupled_inductor) and passes the classic test's envelope.
// rectifier-tran went live with W3-D1 (the diode on the core).
const LIVE_TODAY = ["divider-op", "rc-lowpass-tran", "transformer-tran", "rectifier-tran", "bjt-ce-op", "bjt-ce-tran", "nmos-cs-op", "nmos-cs-tran"];

function caseById(id: string): NgspiceCase {
  const found = NGSPICE_CASES.find((c) => c.id === id);
  if (!found) throw new Error(`no ngspice case ${id}`);
  return found;
}

beforeAll(async () => {
  await initCore();
});

describe("stored ngspice references", () => {
  it("exist for every case, hold their analysis's data, and carry the deck they were generated from", () => {
    for (const testCase of NGSPICE_CASES) {
      const reference = loadReference(testCase.id);
      expect(reference, `${testCase.id}: run pnpm run ngspice:reference`).not.toBeNull();
      expect(reference!.deck, `${testCase.id}: the case's deck drifted from its stored reference; regenerate it`).toBe(ngspiceDeckFor(testCase).deck);
      const a = testCase.analysis;
      if (a.kind === "op") expect(Object.keys(reference!.op ?? {}).sort()).toEqual([...a.nodes].sort());
      if (a.kind === "tran") {
        expect(Object.keys(reference!.tran ?? {}).sort()).toEqual([...a.nodes].sort());
        for (const node of a.nodes) expect(reference!.tran![node]!.t.length).toBeGreaterThan(50);
      }
      if (a.kind === "opac") {
        expect(Object.keys(reference!.op ?? {}).sort()).toEqual([...a.opNodes].sort());
        expect(reference!.ac?.length).toBe(10);
      }
    }
  });

  it("parse to a circuit whose kinds say what each case waits on", () => {
    const waits = Object.fromEntries(NGSPICE_CASES.map((c) => [c.id, waitsFor(c)]));
    expect(waits["divider-op"]).toEqual([]);
    expect(waits["rc-lowpass-tran"]).toEqual([]);
    expect(waits["transformer-tran"]).toEqual([]);
    expect(waits["rectifier-tran"]).toEqual([]);
    expect(waits["bjt-ce-op"]).toEqual([]);
    expect(waits["bjt-ce-tran"]).toEqual([]);
    expect(waits["nmos-cs-op"]).toEqual([]);
    expect(waits["nmos-cs-tran"]).toEqual([]);
    for (const id of ["bjt-ce-op-ac", "rlc-ringdown-tran", "jfet-bias-op"]) {
      expect(waits[id]!.length, `${id} waits on something`).toBeGreaterThan(0);
    }
  });
});

describe("the live cases run on the core against the stored reference", () => {
  for (const id of LIVE_TODAY) {
    it(`${id} passes with the classic test's envelope`, () => {
      const testCase = caseById(id);
      const result = runCaseOnCore(testCase, loadReference(id)!);
      expect(result.status, JSON.stringify(result)).toBe("pass");
    });
  }

  it("runs the half-wave rectifier (W3-D1: the SPICE model's Is and n through the diode's Is override) within 5 % RMS of swing, and fails with a quarter of its load", () => {
    const testCase = caseById("rectifier-tran");
    const result = runCaseOnCore(testCase, loadReference("rectifier-tran")!);
    expect(result.status, JSON.stringify(result)).toBe("pass");
    if (result.status !== "waiting") console.log(`rectifier-tran: ${result.detail}`);
    expect(buildCoreCircuit(testCase).circuit.components.find((c) => c.kind === "diode")?.params).toMatchObject({ Is: 2.52e-9, n: 1.752 });
    const wrong = runCaseOnCore(testCase, loadReference("rectifier-tran")!, { perturbFirstResistor: 0.25 });
    expect(wrong.status, JSON.stringify(wrong)).toBe("fail");
    if (wrong.status !== "waiting") console.log(`rectifier-tran with r1 / 4: ${wrong.detail}`);
  });

  it("runs the common-emitter stage (W3-T1: Gummel-Poon reduced to Ebers-Moll plus Early) within W0 on .op and 1 % RMS of swing on .tran, and fails both with a 5 % collector resistor", () => {
    const op = runCaseOnCore(caseById("bjt-ce-op"), loadReference("bjt-ce-op")!);
    expect(op.status, JSON.stringify(op)).toBe("pass");
    const tran = runCaseOnCore(caseById("bjt-ce-tran"), loadReference("bjt-ce-tran")!);
    expect(tran.status, JSON.stringify(tran)).toBe("pass");
    if (op.status !== "waiting" && tran.status !== "waiting") console.log(`bjt-ce-op: ${op.detail}; bjt-ce-tran: ${tran.detail}`);
    expect(buildCoreCircuit(caseById("bjt-ce-op")).circuit.components.find((c) => c.kind === "bjt_npn")?.params).toMatchObject({ Is: 1e-14, betaF: 200, earlyVoltage: 75 });
    // The first resistor is the base divider's top: a 5 % change moves the bias far past W0.
    const wrong = runCaseOnCore(caseById("bjt-ce-op"), loadReference("bjt-ce-op")!, { perturbFirstResistor: 1.05 });
    expect(wrong.status, JSON.stringify(wrong)).toBe("fail");
    const wrongTran = runCaseOnCore(caseById("bjt-ce-tran"), loadReference("bjt-ce-tran")!, { perturbFirstResistor: 1.05 });
    expect(wrongTran.status, JSON.stringify(wrongTran)).toBe("fail");
    if (wrong.status !== "waiting" && wrongTran.status !== "waiting") console.log(`with r1 x 1.05: ${wrong.detail}; ${wrongTran.detail}`);
  });

  it("runs the NMOS common-source stage (W3-T2: level 1, matched) within W0 on .op and 1 % RMS of swing on its UIC power-on .tran (R177), and fails both with a 5 % gate resistor", () => {
    const op = runCaseOnCore(caseById("nmos-cs-op"), loadReference("nmos-cs-op")!);
    expect(op.status, JSON.stringify(op)).toBe("pass");
    const tran = runCaseOnCore(caseById("nmos-cs-tran"), loadReference("nmos-cs-tran")!);
    expect(tran.status, JSON.stringify(tran)).toBe("pass");
    if (op.status !== "waiting" && tran.status !== "waiting") console.log(`nmos-cs-op: ${op.detail}; nmos-cs-tran: ${tran.detail}`);
    expect(buildCoreCircuit(caseById("nmos-cs-op")).circuit.components.find((c) => c.kind === "nmos")?.params).toMatchObject({ vto: 1, k: 1e-3, lambda: 0.02 });
    expect(buildCoreCircuit(caseById("nmos-cs-tran")).circuit.components.find((c) => c.kind === "nmos")?.params).toMatchObject({ cgs: 1e-9, cgd: 0.2e-9 });
    // The first resistor is the gate divider's top: a 5 % change moves the bias far past W0.
    const wrong = runCaseOnCore(caseById("nmos-cs-op"), loadReference("nmos-cs-op")!, { perturbFirstResistor: 1.05 });
    expect(wrong.status, JSON.stringify(wrong)).toBe("fail");
    const wrongTran = runCaseOnCore(caseById("nmos-cs-tran"), loadReference("nmos-cs-tran")!, { perturbFirstResistor: 1.05 });
    expect(wrongTran.status, JSON.stringify(wrongTran)).toBe("fail");
    if (wrong.status !== "waiting" && wrongTran.status !== "waiting") console.log(`nmos with rg1 x 1.05: ${wrong.detail}; ${wrongTran.detail}`);
  });

  it("rejects a divider that is 5 % wrong and an RC that is 10 % wrong, because the envelope is exceeded (not because the run errored)", () => {
    const divider = runCaseOnCore(caseById("divider-op"), loadReference("divider-op")!, { perturbFirstResistor: 1.05 });
    expect(divider.status).toBe("fail");
    expect(JSON.stringify(divider)).toMatch(/\.op worst \|dV\| [\d.e+-]+ V at v\(2\) \(envelope 4\.00e-2 V\)/);
    const rc = runCaseOnCore(caseById("rc-lowpass-tran"), loadReference("rc-lowpass-tran")!, { perturbFirstResistor: 1.1 });
    expect(rc.status).toBe("fail");
    expect(JSON.stringify(rc)).toMatch(/v\(out\) RMS [\d.e+-]+ V = [\d.]+% of 4\.750 V swing \(envelope 2%\)/);
    // The classic test's 2 % RMS envelope is as wide as that: a 5 % error in the RC's resistor (1.45 %) still passes, so the probe is 10 %.
    expect(runCaseOnCore(caseById("rc-lowpass-tran"), loadReference("rc-lowpass-tran")!, { perturbFirstResistor: 1.05 }).status).toBe("pass");
  });

  it("compares with the classic helpers' arithmetic: envelope edges and interpolation", () => {
    expect(compareOp({ a: 4.004 }, { a: 4 }, OP_LINEAR).ok).toBe(true);
    expect(compareOp({ a: 4.06 }, { a: 4 }, OP_LINEAR).ok).toBe(false);
    expect(compareOp({}, { a: 4 }, OP_LINEAR).ok).toBe(false);
    const ref = { t: [0, 1, 2], v: [0, 10, 0] };
    expect(compareTran([0, 0.5, 1, 1.5, 2], [0, 5, 10, 5, 0], ref, 2).pct).toBeCloseTo(0, 9);
    expect(compareTran([0, 1, 2], [0, 12, 0], ref, 2).ok).toBe(false);
  });
});

describe("the waiting cases are still declined by the core", () => {
  it("lists what each waits for and why the core says no", () => {
    const rows: string[] = [];
    for (const testCase of NGSPICE_CASES) {
      if (LIVE_TODAY.includes(testCase.id)) continue;
      const result = runCaseOnCore(testCase, loadReference(testCase.id)!);
      expect(result.status, `${testCase.id} is ready: the core runs it now, so list it in LIVE_TODAY and drop its extraWaits`).toBe("waiting");
      if (result.status === "waiting") rows.push(`${testCase.id}: waits for ${result.waitsFor.join(", ")}; core says ${result.declined.join(" | ") || "(extra wait only)"}`);
    }
    expect(rows.length).toBe(NGSPICE_CASES.length - LIVE_TODAY.length);
    // The circuits that hold a kind the core lacks are refused for that kind.
    expect(buildCoreCircuit(caseById("bjt-ce-op-ac")).circuit.components.some((c) => c.kind === "bjt_npn")).toBe(true);
  });
});

// With an ngspice binary on the machine, the stored references of the live cases are re-derived and must still agree
// (the stored file is not stale against the installed ngspice).
const ngspice = findNgspice();
describe.skipIf(ngspice === null)("stored references still match a live ngspice", () => {
  it("re-runs the live cases and agrees with the stored traces inside the envelope", () => {
    for (const id of LIVE_TODAY) {
      const testCase = caseById(id);
      const fresh = generateReference(testCase, ngspice!);
      const stored = loadReference(id)!;
      if (fresh.op) expect(compareOp(fresh.op, stored.op!, OP_LINEAR).ok, id).toBe(true);
      if (fresh.tran) {
        for (const [node, trace] of Object.entries(fresh.tran)) {
          expect(compareTran(trace.t, trace.v, stored.tran![node]!, 0.5).ok, `${id} v(${node})`).toBe(true);
        }
      }
    }
  });
});
