# P0-MAG (wip/p0mag): state at the stop

Base: `57d3cbe` (wip/int2). Stopped on the coordinator's token-cap order. No new work after the stop.

## Done

- **coupled_inductor**: a coupled inductor with a free pin is stepped state of that pin's partition, whatever
  moves its fixed winding, so a sine or a pulse straight across the primary loads (`partition.rs`). The rust test
  `a_coupled_inductor_whose_primary_a_sine_fixes_steps_its_free_secondary` failed before the change and passes now.
  magnetics-crystal's turns-ratio row is portable.
- **thermistor**: a thermistor across two fixed, distinct, constant nodes runs as `solve::FixedPairThermistor`.
  It integrates the body by RK4 on a tau/64 grid, re-anchors on ambient and supply edits, carries the body across
  a reload (`FAMILY_THERMISTOR`) and is saved in snapshots. It still declines across a moving pair and when
  self-shorted. Four rust tests were shown to fail at the old partition. The environment.test.ts self-heating row
  is portable.
- **crystal**: the two AC placement rows now wait for W6-B (verified TypeError: `engine.loadedComponents`).
- **R174 fine reference** for the thermistor skeleton (`thermistorDividerReference`).
- **Divergence rows** P0-MAG-1 and P0-MAG-2, plus the open-secondary note, in `core/README.md`.
- **Kind codes**: no 200-209 codes were needed. The kinds already have 12 (thermistor), 15 (inductor) and
  17 (coupled_inductor). The crystal compiles to C, L and C records.

## Per kind (promotion: none)

- **inductor**: not promoted. The skeleton is still off truth after pulse edges (unpromoted-kinds.ts). The fix
  is in stepped.rs.
- **coupled_inductor**: not promoted. Under a sine, i1 is 6.3e-4 of the swing off the closed form on the core
  and 4.5e-2 on classic. That is 1.2e5 W0 at a zero crossing, where W0 is 1 nA. v2 is within W0 on both engines.
  The cause is the step control, `stepped::REL_TOL`.
- **crystal**: not promoted. The ring is 47-349 W0 off truth.
- **thermistor**: not promoted. On the skeleton, against R174: core n1 0.68 W0, th1 current 0.73 W0, rf/vcc
  current 3.10 W0 at 30.1 ms. Classic n1 is 255 W0 off. On the fixed pair: core is 3e-10 C off RK4 and classic
  is 0.082 W0.

## P0-MAG rows: 5 not-yet left with P0-MAG as the last blocker

- coupled-inductor-transient "an open secondary follows v2 = (M / L1) v1 at every step": the core holds a
  1.15e-6 V constant offset (0.012 W0) from the load seed, against a test bound of 1e-6 + 1e-6|v1|. The fix is
  in stepped.rs, which is off limits.
- Four run-sweep rows: their file is unwired, and HeadlessRunner chooses the engine. Following the P0-SG
  precedent, they are not flipped.

## Checks

- cargo test, default features: 2121 passed, 0 failed, 75 ignored. `--features avr,rp2040,fpga`: 2999 passed,
  0 failed, 80 ignored.
- `pnpm test`: 4902 passed, 1 skipped, 0 failed. `pnpm run typecheck`: clean. Heap check: clean after `--write`.
- `test:core-suites`: 777 passed, 2 failed. Both failures are digital propagation-delay rows outside P0-MAG:
  wave2-combinational "74ls47 uses catalog-declared prop_delay_ns=35" and combinational-ics "74HC14 Schmitt
  ... propagation delay". They were not checked at the base because of the stop. The machine was heavily
  loaded.

## Open

- stepped.rs (off limits for this package) holds every remaining accuracy fix: the inductor's edge offset, the
  coupled step control and seed, the crystal's ring, and the stepped thermistor's lag at its own step.
- Check the two core-suites delay failures at `57d3cbe`.

## P0MAG2 (stopped near the token cap; logs in devolt ship-logs/p0mag/p2-*)

Commits: d4c566e (coupled: flux of a source-fixed winding; floor step of a winding partition commits its two BE
halves), 40ca5a9 (thermistor stamped at its predicted body; self-short loads), df3d375 (body power through the
stamped R), 74bb97c (thermistor promoted, open-secondary row portable, README/classification).

- coupled_inductor: sine-driven i1 within W0 of (1 - cos wt)/(w L1) at every 0.1 ms and 50 us sample, both options
  (was 1.2e5 W0). Open secondary: the 1.15e-6 V came from the post-seed floor BE step landing the shunt's 8 pA
  (L' di/h), kept by the trapezoid; fixed. Still open: v2 at load 1.15e-2 V (1.4 W0), the seed's own 1 ps balance.
  NOT promoted: its skeleton (primary behind 100 ohm, pulse) still fails; the NOT_YET numbers there are P0-MAG's,
  not re-measured.
- thermistor: skeleton 0.022/0.030/0.029 W0 (n1/th1/rf; was 3.105 on rf). PROMOTED. Self-short decline lifted
  (fixed node: FixedPairThermistor at V = 0; free node: stepped). Moving-pair decline kept (FixedPairThermistor
  integrates a constant V only).
- crystal AC rows: loadedComponents is not the only gap (ac-analysis.ts reads dcOperatingPoint, matrixDimensions,
  netRow, acDeviceContext, isolatedSectionAnchorRows); left on W6-B, adapter unchanged.
- inductor, crystal: unpromoted, untouched beyond the floor-step change.

Checks run: cargo default lib 2124/0 at the state before 40ca5a9's self-short and df3d375 (p2-cargo-default.log);
magnetics_tests 37/0 and every `thermistor` test 21/0 after; heap clean; tsc clean; vitest equivalence + promoted
kinds + magv + classification-totals + compile-magnetics 586/0; core-suites on coupled-inductor-transient,
magnetics-crystal, environment 14/0. NOT run: full pnpm test, full core-suites, cargo avr,rp2040,fpga, a final full
default cargo run, identity --full, the A/B (load 45-66 all session): all in ship-logs/p0mag/gate.sh (not run).
