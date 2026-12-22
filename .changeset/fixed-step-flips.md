---
"brownout": patch
---

Fixed-step runs (`HeadlessRunner` with `adaptive: false`, the analysis runners and SPICE `.tran`) divide a step the engine cannot solve whole instead of giving up on it, so a two-transistor blinker now runs in them too. Samples stay on the caller's grid, `maxSteps` still counts grid steps, and a run whose steps all converge is unchanged. When no step size works, `HeadlessRunner` now stops at once with `hitMinStep` set; before, it retried the same step until `maxSteps` and reported `hitStepCap`. An analysis point rejected after part of it was solved is rolled back as before, except on a board with a microcontroller, whose processor cannot be: there the engine stays at the last instant solved.
