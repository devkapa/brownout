---
"brownout": minor
---

Telemetry says what a chip draws from its supply, and every output's current has one sign.

- `buildPhysicsTelemetry` gives a chip a second figure, `supplyCurrent`, beside the `current` of its output: what flows into its positive supply pin, its own current and what its outputs deliver. A 555 with nothing on its output read about 0 A while its supply gave milliamps; now both are there. The NE555, LM358, MCP6002, LM386, the linear regulators, the LM317 and the DC-DC converter have it, on both engines. Other chips' own draw is not modelled, so for them it is absent, which means unknown and not zero. Both engines answer `getSupplyCurrent(componentId)`, and the operating point has it as `supplyCurrent` and, in its CSV, `supply_current_A`.
- **The `current` of a regulator, a DC-DC converter, an op-amp and an LM393 changes sign.** It is positive while the part delivers current out of its output and negative while the output sinks it, as the 555's always was, and carries `direction: "positive-delivered"`. An LM393 only sinks, so it reads negative.
- A TL431's current has the reference `"cathode"` instead of `"output"`. Its value is unchanged.
- `TelemetryEngine` requires `getSupplyCurrent`.

Nothing else moves: `getElementI()` keeps each part's raw branch current and sign, and no circuit solves differently.
