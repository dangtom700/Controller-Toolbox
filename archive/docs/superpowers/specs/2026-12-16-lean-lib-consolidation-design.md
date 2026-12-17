# Lean `lib/` - Shared Helpers and Family Files (Design Spec)

**Date:** 2026-12-16. **Status:** implemented 2026-12-16 (steps 1-8; see `cumulative_bug_report.md`
Part 75), final full `run.py` pending. Approved scope (owner: helpers + family merges, old per-class
headers removed, run after the green baseline and before DEBT-DI). **Type:** behaviour-preserving
refactor - no algorithm changes, no public class or Python name changes.

## 1. Why

`lib/` is 125 headers + 94 sources. Two separate costs:

1. **Duplicated logic** - the same routine copied into several files, already drifting
   (`logFreqGrid` exists 3 times; only the `LFTSystem` copy guards `N < 2` internally - the other
   two rely on call-site guards). A fix applied to one copy silently misses the others.
2. **Navigation cost** - many 60-250 line files for close variants of one idea. The repo already
   answers this with family files: `DiscreteSMC.h` holds 4 SMC variants and `TunerSuite.h` holds
   8 tuners. This spec extends that precedent to five more families.

Measured with a normalized duplicate-window scan (comments stripped, 4- and 6-line windows) over
`lib/*.{h,cpp}`. Real copy-paste is concentrated; most of `lib/` is not duplicated.

## 2. Shared helpers - new `lib/Numerics.h` (header-only, `ctrl::numerics` namespace)

| Helper | Replaces | Notes |
|---|---|---|
| `goldenSection(f, a, b, tol)` | `FOPDTIdentifier::goldenSection`, `SOPDTIdentifier::goldenSection` (identical private statics, deleted) | **Correction (step 1):** `goldenSectionMinimize` in `MuAnalysis.cpp` is a *different* variant (fixed iteration count, one `f` call per step, reuses interior points) whose iterates differ in the last bits - merging it would break bit-equality, so it stays file-local |
| `logFreqGrid(Ts, N, omega_min)` | file-local copies in `GapMetric.cpp`, `LFTSystem.cpp`, `MuAnalysis.cpp` | Includes the `N < 2 -> 2` guard (union of current behaviour) |
| `condensedPrediction(A, B, C, Np, Nc, hold_last)` -> `{F, Phi}` | `buildCondensedMatrices` prediction part in `ScenarioMPC`, `TubeMPC` (hold-last), and `buildPredictionMatrices` / `LPMPC` (no hold-last) | Cost/constraint assembly stays in each class - only `F`/`Phi` (and `Gu` step-response for the Delta-u form) move |
| `uniformPopulation(N, lower, upper, rng)` | population init in `GeneticAlgorithm`, `DifferentialEvolution`, `ParticleSwarmOptimizer` | Same RNG call order, so seeded results stay bit-identical |

`Numerics.h` is internal plumbing: included by `lib/` files, not added to the umbrella or bound to
Python.

## 3. Family files (old per-class headers removed)

| New file(s) | Absorbs | Files before -> after |
|---|---|---|
| `Optimizers.h` (header-only) | `GeneticAlgorithm.h`, `ParticleSwarmOptimizer.h`, `DifferentialEvolution.h`, `NelderMead.h` | 4 -> 1 |
| `ProcessModelIdentifier.{h,cpp}` | `FOPDTIdentifier.{h,cpp}`, `SOPDTIdentifier.{h,cpp}` - two classes kept, shared data-prep/SSE code as file-local functions, no new inheritance | 4 -> 2 |
| `NonlinearControllers.{h,cpp}` | `BacksteppingController`, `PassivityBasedController`, `CLFController`, `FeedbackLinearisationController` (file `FeedbackLinearisation.{h,cpp}`), `NonlinearIMC` | 10 -> 2 |
| `SignalConditioning.{h,cpp}` | `NotchFilter`, `PhaseLockedLoop` (both standalone, non-`IController`) | 4 -> 2 |
| `ControllerWrappers.h` (header-only) | `AntiWindupWrapper.h`, `ComputationalDelayWrapper.h`, `EventTriggeredWrapper.h` | 3 -> 1 |

Net: 25 files -> 8, plus `Numerics.h` = **-16 files**.

Deliberately **not** merged: `AutoTuner.h` (owns `TunerResult`/`CostFn`, used by every optimizer),
`FuzzySlidingModeController` (gated by `CTRL_ENABLE_FUZZY`; merging into `DiscreteSMC.h` would put
a flag-gated class in an always-built file), `ResonantController` (an `IController`, not a filter),
`DiscreteH2`/`DiscreteHinf` (flag-gated, and `DiscreteHinf.cpp` already hits the MinGW section limit
at `-O0`). Any feature-flag boundary is a file boundary.

Each merged file keeps every class's doc comment, `CTRL_REGISTER_FEATURE` line, and sign-convention
notes verbatim, in the old file order, separated by a banner comment per class.

## 4. What changes outside the moved code

- `lib/CMakeLists.txt` source list; `lib/ControllerToolbox.h` umbrella includes.
- Direct includes: 3 binding/test files include the optimizer headers; lib-internal includes.
  All 141 C++ examples use the umbrella only - no example edits expected.
- Docs that cite `lib/<OldName>.h`: `DOCUMENTATION.md`, `controller_design_guidebook.md`,
  `cheatsheet/`, `controller_selection_matrix.md`, `control_strategies_deep_dive.md`,
  `PROJECT_MASTER_STATE.md` Section 2. Historical logs (`cumulative_bug_report.md`, compact bug
  reports, archived plans, old specs) are **not** rewritten - they describe the past.
- `CLAUDE.md` s.3 rule "every class is `lib/ClassName.{h,cpp}`" becomes "one file per class **or
  per family** (`DiscreteSMC.h`, `TunerSuite.h`, `Optimizers.h`, ...); a feature flag is always a
  file boundary". Same note in `CONTRIBUTING.md#adding-a-new-controller`.
- Python: no change (bindings key on class names, which are unchanged).

## 5. Order and verification

One commit per row, in this order (helpers first, so merges move already-deduplicated code):

1. `Numerics.h` + `goldenSection`, `logFreqGrid` swaps.
2. `condensedPrediction` swap in the 4 MPC classes.
3. `uniformPopulation` + `Optimizers.h` merge.
4. `ProcessModelIdentifier` merge. 5. `NonlinearControllers` merge.
6. `SignalConditioning` merge. 7. `ControllerWrappers` merge. 8. Docs + CLAUDE.md/CONTRIBUTING.

**Fast loop per commit** (minutes, not hours):
`cmake --build build --target controller_toolbox test_catch2_advanced ctrl_toolbox`, then the
affected Catch2 tests, `bindings/smoke_test.py`, and the examples that exercise the touched
classes. Verified filters (tags checked against `tests/` on 2026-12-16; classes without a tag
are selected by Catch2 name wildcard):

| Step | Catch2 filter |
|---|---|
| 1 | `[gap]`, `[mimo_nugap]`, `[lft_system]`, `"computeMu*"`, `"*peakMu*"`, `"*FOPDTIdentifier*"`, `"*SOPDTIdentifier*"` |
| 2 | `[mpc]`, `[lp_mpc]`, `[scenario_mpc]`, `[tube_mpc]` |
| 3 | `[genetic_algorithm]`, `[pso]`, `[de]`, `[nelder_mead]` |
| 4 | `"*FOPDTIdentifier*"`, `"*SOPDTIdentifier*"`, `[smithpredictor]` |
| 5 | `"*BacksteppingController*"`, `"*CLFController*"`, `[passivity_based]`, `[nonlinear_imc]`, `[fl]`, `[linearisation]` |
| 6 | `[notch_filter]`, `[pll]` |
| 7 | `[anti_windup]`, `[anti_windup_contract]`, `[delay_wrapper]`, `[event_triggered]` |

**New guard test (step 2):** a Catch2 case checking `condensedPrediction` against brute-force
simulation of `x+ = Ax + Bu, y = Cx` for random `(A,B,C)` and a random input sequence, in both
hold-last and plain modes - an oracle independent of the code being replaced.

**Equality bar:** seeded optimizers must give bit-identical `TunerResult`s before/after (record
`best_cost` for each on a fixed cost function before step 3). MPC outputs must match to 1e-12 on
the existing `[mpc]` scenarios.

**Final gate:** one full `run.py` after step 8, plus `tools/check_build_target_drift.py` and a
grep that no live doc cites a removed header.

## 6. Risks

| Risk | Mitigation |
|---|---|
| Out-of-repo consumers including a removed header directly | Accepted by owner. Recorded in `cumulative_bug_report.md` Part 75 and `DOCUMENTATION.md` s.2.3 (use the umbrella or the family header) |
| ODR clash when file-local helpers become shared | Helpers live in `ctrl::numerics`, `inline`; remove the anonymous-namespace copies in the same commit |
| RNG order change alters seeded optimizer results | `uniformPopulation` reproduces the exact `uniform_real_distribution` per-dimension call order; bit-equality check above |
| Hidden behaviour difference between "identical" copies | Diff each copy before replacing (`logFreqGrid` already differs in its `N < 2` guard; union behaviour chosen, call sites already guard) |
