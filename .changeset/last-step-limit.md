---
"brownout": patch
---

The engine and its hosts now agree on which failed step is the last one. `HeadlessRunner` gives up on a failed step of up to 1.01 × 10 ns, but the engine held an unpowerable chip off only in steps of 10 ns or less, so a step between the two could stop the clock on a 555 or logic chip powering up. The limit is exported from `brownout/host` as `HOST_MIN_STEP_S` and `isAtHostFloor(h)`, for other step loops to use.
