---
"brownout": patch
---

On `engine: "auto"` or `"core"`, and in the analyses, a board whose transistors switch each other over now runs on the classic engine, with `topology:transistor-snap-loop:<ids>` in the fallback reasons. That covers two-transistor blinkers, latches, monostables and Schmitt triggers (NPN, PNP, MOSFET or a mix), ring oscillators of three or more transistors, and loops through JFETs. Before, the core ran these and gave the wrong answer without saying so: a matched blinker never started and a matched latch rested with both transistors half on. Classic switches them over. Boards with transistors and no such loop still run on the core.
