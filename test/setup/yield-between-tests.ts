import { afterEach } from "vitest";

/**
 * Gives the worker's event loop a turn after every test, so vitest's own RPC replies are read between tests.
 *
 * vitest 2 runs a file's tests one after another on promise microtasks alone, so a file of synchronous tests never
 * yields to the event loop until it ends. A call the worker has already sent to the main process (the runner's batched
 * `onTaskUpdate`) waits that long for its reply to be read, and birpc's 60 s timeout runs meanwhile. Once the file
 * takes more than 60 s, the timeout can fire before the reply is read, and the run fails with
 * `[vitest-worker]: Timeout calling "onTaskUpdate"` though every test passed: test/core/signal-gen-engine.test.ts
 * (about 130 s on a GitHub runner, 45 s locally) did so in 3 of 7 CI jobs on 2026-12-06.
 *
 * Two `setImmediate` turns, not one and not `setTimeout(0)`: the second is queued from the check phase, so it runs on
 * the next loop iteration, after that iteration's I/O poll phase, where the reply is read, wherever the test ended.
 * A timer would resume in the timers phase, before the poll phase. The cost is two loop turns a test.
 *
 * This bounds the wait to one test's own run time, so a single synchronous test must still finish in under 60 s.
 *
 * The real `setImmediate`, held at load: `vi.useFakeTimers()` fakes the global one by default, and a test that left
 * fake timers on would otherwise hang this hook until its timeout.
 */
const realSetImmediate = globalThis.setImmediate;

afterEach(async () => {
  await new Promise<void>((resolve) => realSetImmediate(resolve));
  await new Promise<void>((resolve) => realSetImmediate(resolve));
});
