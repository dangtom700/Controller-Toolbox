# DEBT-DI - close the dynamic-inversion debt item on paper - Design (short)

**Date:** 2026-12-21. **Size:** small change, docs only - no `lib/`, bindings, example or test
changes. **Owner decision:** Option A (below).

## Intent

DEBT-DI is the last tech-debt item gating the roadmap pause (`ALGORITHM_ROADMAP_PHASE3.md:65`).
It stays open only because `control_strategies_deep_dive.md` still tags dynamic inversion
`[PLANNED]`. The capability already shipped in the 2026-06-26 small-extensions batch
(`archive/docs/superpowers/specs/2026-06-26-small-extensions-batch-design.md`, item 1, which
decided "No new class" and asked for the re-tag that never happened). Closing the item means making
the docs say what `lib/` already does, then lifting the pause.

## What already exists (verified in source 2026-12-21)

| Case | Toolbox path | Example |
|---|---|---|
| Biproper, minimum-phase plant (`num[0] != 0`, all zeros inside the unit circle) | `invertTransferFunction(G)` -> `tf2ss` -> `FeedforwardController`: exact, `y == r` every step | `ex116_dynamic_inversion_feedforward.cpp`, `python/ex133_dynamic_inversion_feedforward.py` |
| Strictly proper plant (discrete relative degree `d = n - m >= 1`) | `designZPETC(plant).filter` -> `FeedforwardController` (or `ssStep`): causal, output tracks `r` delayed by `d` samples | `ex59_zpetc.cpp`, `python/ex75_zpetc.py` |
| Non-minimum-phase zeros | `designZPETC`: stable inverse of `B+` only, unit DC gain, amplitude error away from DC (`dcAmplitudeError`) | same |
| Combine with feedback | `ControllerStack` Additive, or `TwoDOFController` | `FeedforwardControllers.h` docs |

## Approaches considered

- **A. Close on paper (chosen).** Re-tag the docs to point at the table above. Cheapest, and
  matches the June decision. Cost: delayed plants still lag by `d` samples, and no lag-free
  (look-ahead) inversion exists.
- B. Thin `IController` wrapper that picks exact or ZPETC inversion and adds a look-ahead call
  like `DiscreteMPC::computeRefPreview`. Rejected for now: new capability, not debt.
- C. Nonlinear dynamic inversion (aerospace NDI). Ruled out: overlaps
  `FeedbackLinearisationController` and roadmap `NC5`.

## Changes

1. `docs/control_strategies_deep_dive.md`
   - B7 (~l.443-456): replace the hand-rolled C++ sketch with the real three-line
     `invertTransferFunction` -> `tf2ss` -> `FeedforwardController` path; rewrite "Toolbox mapping"
     as the table's three cases; status -> `[EXISTS]`, naming the look-ahead gap as a known
     limitation, not a planned item.
   - The per-strategy status line (~l.714): same re-tag.
2. `docs/PROJECT_MASTER_STATE.md` - 0.3 row -> Done 2026-12-21; l.40 note "only IDA-PBC
   [deferred] remains"; l.21 Algorithms row: pause lifted, next item `DT2`; Section 6 `DEBT-DI`
   row closed and `ALG-P4/P5` row un-paused; next-steps list drops the DEBT-DI step. Keep the
   owner's pending uncommitted edit (the removed blank table line, ~l.559).
3. `docs/ALGORITHM_ROADMAP_PHASE3.md:65-67` - delete the pause note (as the status page directs).
4. `docs/cumulative_bug_report.md` - new short **Part 79** recording the closure and the decision.
5. This spec moves to `archive/docs/superpowers/specs/` once the change lands (shipped-spec rule).

## Non-goals

- No new class, no API change, no example or test changes.
- No fix to `ZeroPhaseTrackingFilter.h`'s wording. Its header claims "no phase lag" for NMP
  plants, but the composite `B-(z)/B-(1)` does carry phase. That is a separate doc-accuracy
  item, noted in Part 79 but not changed here.

## Verification

Docs only, so no full `run.py`. Run the source-scan phases that touch docs (Phase 1 ASCII scan;
Phases 2/2b are unaffected by `.md` files, but run them too since they are free), and check that
every file and symbol the new text names exists.
