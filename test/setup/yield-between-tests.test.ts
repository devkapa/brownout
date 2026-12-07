/**
 * Guards test/setup/yield-between-tests.ts: between two tests of a file, the worker's event loop must reach its I/O
 * poll phase, where vitest's RPC replies from the main process are read. A message posted on a MessageChannel is
 * delivered there too, so it stands in for that reply: posted in one synchronous test, it must have arrived by the
 * next. Without the yield, vitest runs a file's synchronous tests back to back on microtasks alone, and a reply that
 * has waited out its 60 s timeout behind them fails the run with `Timeout calling "onTaskUpdate"` (CI, 2026-12-06).
 */

import { afterAll, describe, expect, it, vi } from "vitest";
import { MessageChannel } from "node:worker_threads";

describe("the event loop between tests", () => {
  const { port1, port2 } = new MessageChannel();
  let delivered = false;
  port1.on("message", () => {
    delivered = true;
  });
  afterAll(() => {
    port1.close();
  });

  it("posts a message, as the main process posts an RPC reply", () => {
    port2.postMessage("reply");
    expect(delivered).toBe(false);
  });

  it("has read it before the next test starts", () => {
    expect(delivered).toBe(true);
  });
});

describe("the yield under fake timers", () => {
  afterAll(() => {
    vi.useRealTimers();
  });

  // vitest fakes setImmediate by default, so a yield through the global one would wait forever (until the 10 s hook
  // timeout) after a test that left fake timers on. The yield holds the real one.
  it("still ends after a test that leaves fake timers on", () => {
    vi.useFakeTimers();
    expect(vi.isFakeTimers()).toBe(true);
  });
});
