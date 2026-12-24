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
import { CoreSuiteFellBackError, SimEngine } from "./adapter.js";

export * from "../../../src/host/headless.js";

export class HeadlessRunner extends Host {
  private readonly _onCore: boolean;
  private _view: SimEngine | undefined;

  constructor(options?: HeadlessRunnerOptions) {
    const engine = options?.engine ?? "core";
    super({ ...options, engine, coreSupportedKinds: options?.coreSupportedKinds ?? CORE_IMPLEMENTED_KINDS });
    this._onCore = engine === "core";
  }

  private _refuseFallback(): void {
    if (this._onCore && this.activeEngine !== "core") throw new CoreSuiteFellBackError(this.engineFallbackReasons);
  }

  override load(...args: Parameters<Host["load"]>): ReturnType<Host["load"]> {
    const out = super.load(...args);
    this._refuseFallback();
    return out;
  }

  override run(...args: Parameters<Host["run"]>): ReturnType<Host["run"]> {
    const out = super.run(...args);
    this._refuseFallback();
    return out;
  }

  override get engine(): Host["engine"] {
    if (this.activeEngine !== "core") return super.engine;
    return (this._view ??= SimEngine.over(this)) as unknown as Host["engine"];
  }
}
