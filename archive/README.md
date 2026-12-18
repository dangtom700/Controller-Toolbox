# archive/

Retired material, kept for reference only. Nothing here is built, run, tested, linked from
the API docs or kept up to date. If anything here disagrees with
[`docs/PROJECT_MASTER_STATE.md`](../docs/PROJECT_MASTER_STATE.md) or the source, trust those.

The layout mirrors where each file used to live, so `archive/docs/superpowers/specs/x.md`
was `docs/superpowers/specs/x.md`. Links *inside* archived files still point at their old
locations and are not maintained; living docs link to the archived copies.

## What goes here

- Plans, roadmaps and specs whose work has shipped or been dropped.
- Point-in-time reports (audits, triage, condensed history) superseded by the status page.
- Generated output or one-off scripts that nothing builds, runs or reads any more.

Code that still builds or runs stays in place until it is retired on purpose: moving it
changes the build and the `run.py` counts, so it needs its own decision and a green `run.py`.

## How to archive something

1. Check nothing live depends on it: `git grep -n "<file name>"` outside `archive/` and
   `docs/cumulative_bug_report.md`.
2. `git mv` it to the same relative path under `archive/`, and relink references in living
   files (the history journal `docs/cumulative_bug_report.md` is never re-edited).
3. Record the move in `docs/PROJECT_MASTER_STATE.md` and the current Part of
   `docs/cumulative_bug_report.md`.

## Contents

| Path | What it was | Archived |
|---|---|---|
| `docs/audit_report.md`, `docs/roadmap_deployment_frontend.md`, `docs/test_update.md` | Superseded docs, previously in `docs/archived/` | 2026-12-17 |
| `docs/compact_bug_report_parts_1-25.md`, `docs/compact_bug_report_parts_26-50.md` | Condensed history of Parts 1-50 (Part 51+ lives in `docs/cumulative_bug_report.md`) | 2026-12-17 |
| `docs/ALGORITHM_ROADMAP_PHASE2.md` | Phase-2 roadmap: 12/13 items shipped, D2 dropped | 2026-12-17 |
| `docs/robust_implementation_plan.md` | Robustness-analysis plan, all 5 phases shipped | 2026-12-17 |
| `docs/scope_triage_report.md` | 2026-06-26 scope triage; its Rejected/Deferred registries are the rationale record | 2026-12-17 |
| `docs/superpowers/specs/`, `docs/superpowers/plans/` | Design specs and implementation plans for features that have shipped | 2026-12-17 |
| `scripts/fix_examples_bindings.py` | One-off migration: replaced the inline MinGW DLL import block in Python examples with `import _setup_bindings` (already applied everywhere) | 2026-12-17 |
| `docs/server_plc_fusion_plan.md`, `docs/fusion_opportunity_backlog.md` | Plans of the frozen server/PLC fusion track (all stages done, A3 dropped). The code they describe - `lib/NetworkChannel.h`, `ex131`-`ex140` - is still built and run | 2026-12-17 |
| `case-study/` - Building Energy Management System, Data-Driven Sliding Mode Control of Soft Robot 2024, Heavy-Duty Parallel-Serial Hydraulic Manipulator VDC, Hybrid-Driven Tendon-Pneumatic Soft Manipulator, Underwater Robotic Manipulator Trajectory Tracking, Unmanned Surface Vehicle Wave-Predictive Attitude Control | Case studies that were never started (source PDF + README only, no code). Their plant-to-controller guidance stays in `docs/controller_selection_matrix.md` | 2026-12-17 |
| `case-study/` - Dual-Arm IAUV Motion Planning, Residential Building Comfort SMPC, Underwater Glider Trajectory Tracking | C++ scaffolds from `tools/new_case_study.py` (placeholder dynamics, `OpenLoop` only), never implemented or registered in the build | 2026-12-17 |
| `MATLAB/`, `case-study/Boiler Control MATLAB/` | The frozen MATLAB track: the `+ctrl` port (deprecated 2026-07-12), the `+ctrlanalysis` helpers and the MATLAB-native boiler twin (27 controllers x 8 scenarios). Moved together, so their relative paths still work; `case-study/Boiler Control/matlab/analyze.m` now loads `archive/MATLAB/`. Runnable by hand: `matlab -batch "addpath('archive/case-study/Boiler Control MATLAB/matlab'); run_all()"` | 2026-12-17 |
| `lib/NetworkChannel.h`, `examples/ex131`-`ex140`, `tests/test_network_channel.cpp` | The frozen server/PLC fusion track's code: the simulated master/slave link (was bound in Python as `ctrl.NetworkChannel`) and the ten fusion demos (`ex136`-`ex139` combine existing controllers and do not use the link). The test file holds the 12 `[network]` cases cut from `tests/test_catch2_advanced.cpp`. To restore: move the files back and re-add the build-list, umbrella-include and binding lines removed in the archiving commit | 2026-12-17 |
