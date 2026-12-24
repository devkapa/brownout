/**
 * The core-suites stand-in for src/host/headless.ts, answering a suite file's
 * (or its helper's) import of it. `new HeadlessRunner()` defaults to the
 * CLASSIC engine, so a case that drove the host passed on classic. Here the
 * default is the core, a fallback to classic throws, and `engine` is the
 * adapter's classic-shaped view of the running core. A case that names an
 * engine itself keeps it.
 */
import { HeadlessRunner as Host, type HeadlessRunnerOptions } from "../../../src/host/headless.js";
import { CORE_IMPLEMENTED_KINDS } from "../../../src/core/kinds.js";
import { CoreSuiteFellBackError, SimEngine, coreSuiteRouteAuditOn, recordCoreSuiteRoute } from "./adapter.js";

export * from "../../../src/host/headless.js";

export class HeadlessRunner extends Host {
  private readonly _onCore: boolean;
  private _view: SimEngine | undefined;

  constructor(options?: HeadlessRunnerOptions) {
    // NOTYET1's route audit: a runner whose engine the case left open routes as the app's does ("auto" over
    // HeadlessRunner's own default kinds); the core-suites gate never turns the audit on.
    const audit = coreSuiteRouteAuditOn();
    const engine = options?.engine ?? (audit && !options?.avrRunning ? "auto" : "core");
    const kinds = options?.coreSupportedKinds ?? (audit ? undefined : CORE_IMPLEMENTED_KINDS);
    super({ ...options, engine, ...(kinds ? { coreSupportedKinds: kinds } : {}) });
    this._onCore = engine === "core";
  }

  private _refuseFallback(): void {
    if (this._onCore && this.activeEngine !== "core") throw new CoreSuiteFellBackError(this.engineFallbackReasons);
  }

  override load(...args: Parameters<Host["load"]>): ReturnType<Host["load"]> {
    const out = super.load(...args);
    recordCoreSuiteRoute("load", this);
    this._refuseFallback();
    return out;
  }

  override run(...args: Parameters<Host["run"]>): ReturnType<Host["run"]> {
    const out = super.run(...args);
    if (this.activeEngine !== "core") recordCoreSuiteRoute("run", this);
    this._refuseFallback();
    return out;
  }

  override get engine(): Host["engine"] {
    if (this.activeEngine !== "core") return super.engine;
    return (this._view ??= SimEngine.over(this)) as unknown as Host["engine"];
  }
}
