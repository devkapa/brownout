# W3-D (wip/w3d, from wip/int2 57d3cbe): the diode family's last not-yet rows

## Done

- W3-D1, 4 rows (headless-auto x2, headless-core x2), commit 622b25e.
  - Cause: no engine gap. Each case got its classic leg from a kind the core did not run yet. That broke every time a kind landed: diode, then zener_diode, then speaker. The W3-D2 change swapped in speaker and left the rows stale.
  - Fix: the cases build a real diode and route with `CORE_IMPLEMENTED_KINDS` minus `"diode"`, the same way the spdt_switch case already does. Each one also asserts `CORE_IMPLEMENTED_KINDS.has("diode")`.
  - Fail first: with `"speaker"` added to `CORE_IMPLEMENTED_KINDS`, exactly these 4 cases fail before the change and pass after it.
  - Rows are `classic-only` / `host-selects-engine`, like every sibling in these files. They cannot be `portable`: the files are `unwired`, the tests drive HeadlessRunner, and classification-totals.test.ts rejects a portable row in an unwired file.
- W3-D2, 2 rows (wave3-protection `diagnostics: zener-over-dissipation`), now `portable`, commit 452a30a.
  - Cause: bookkeeping. Both cases already passed on the core at c2ec818 (checked by building that commit) and at int2. The W3-D2 change flipped the zener/tvs describe blocks and missed this block.
  - Checked against classic at every 100 us step over 120 ms:
    - 9 V / 22 ohm: within W0 everywhere (worst 2.6e-7 V and 9.6e-7 A, about 0.01 W0).
    - 30 V / 100 ohm: the resistor opens at the analytic 49.14679 ms on the core and at classic's 49.2 ms step end. Only the 49.2 ms sample differs. This is the Q-O31 latch-time rule, already registered.
  - A row with these numbers was added to core/README.md ("Registered divergences, W3-D").
- `pnpm run classification:totals`: W3-D1 0, W3-D2 0. Portable rows 777 -> 779, classic-only 1125 -> 1129.

## Checks (head 452a30a)

- cargo test, default features: 2116 passed, 0 failed, 75 ignored (none of the ignores are new).
- cargo test `--features avr,rp2040,fpga`: 2994 passed, 0 failed, 80 ignored.
- pnpm test: 276 files, 4898 passed, 1 skipped.
- typecheck: clean.
- Heap check (`gen_heap_bytes.py --check`): clean.
- test:core-suites: 777 passed, 2 FAILED; tvs_diode 6/6. The 2 failures are not from this branch (no src or core change here) and fail on int2 57d3cbe as built:
  - wave2-combinational "74ls47 uses catalog-declared prop_delay_ns=35": `u1/a_out` is 0 at 45 ns.
  - combinational-ics "74HC14 Schmitt ... propagation delay": the commit lands at step 17, before the crossing at step 18.

## Open

- The 2 IC-delay gate failures above need an owner (an IC-delay worker). They are not W3-D.
- core/README.md's kind table has no rows for codes 37/38 (zener_diode, tvs_diode) from W3-D2.
