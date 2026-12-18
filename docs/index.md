# Documentation Index

One map into all committed docs, organized by what you're trying to do rather than where
the file happens to live. Nothing here duplicates content - every line links to a single
source of truth.

---

## New to the repo

| Doc | What it's for |
|---|---|
| [README.md](../README.md) | Quick start, minimal example, repo layout, controller inventory |
| `.\setup.ps1` (Windows) / `./setup.sh` (Linux/macOS) | One-time toolchain + conda env + bindings bootstrap |
| [docs/PROJECT_MASTER_STATE.md](PROJECT_MASTER_STATE.md) | **Live project status** - the single dashboard: active vs frozen tracks, last verified `run.py`, counts, open items. Start here |
| [docs/handoff.md](handoff.md) | Onboarding tribal knowledge - cross-cutting caveats, sign conventions, per-study gotchas |

## Using the library

| Doc | What it's for |
|---|---|
| [docs/DOCUMENTATION.md](DOCUMENTATION.md) | Full API reference, class-by-class |
| [docs/control_strategies_deep_dive.md](control_strategies_deep_dive.md) | Strategy-family taxonomy, plant/controller interference, decision framework |
| [cheatsheet/controller_categories.md](../cheatsheet/controller_categories.md) | Controllers grouped by category |
| [cheatsheet/controller_list.md](../cheatsheet/controller_list.md) | Master algorithm list, implemented vs. not |
| [cheatsheet/control_design_pipeline.md](../cheatsheet/control_design_pipeline.md) | Requirements -> modeling -> design -> validation workflow |
| [cheatsheet/controller-tuning-reference.md](../cheatsheet/controller-tuning-reference.md) | Per-controller tuning parameter guide |
| [cheatsheet/tuning_methods.md](../cheatsheet/tuning_methods.md) | Tuning method notes (Ziegler-Nichols, relay, optimisation-based, ...) |
| [cheatsheet/system_identification.md](../cheatsheet/system_identification.md) | System ID method overview |
| [cheatsheet/system_identification/](../cheatsheet/system_identification/) | Worked examples: `fopdt.md`, `armax.md`, `n4sid.md` |
| [cheatsheet/advanced_model_estimation.md](../cheatsheet/advanced_model_estimation.md) | Grey-box / recursive grey-box / GP residual estimation |
| [cheatsheet/model_evaluation.md](../cheatsheet/model_evaluation.md) | Validating an identified model against data |
| [cheatsheet/mismatch_detection.md](../cheatsheet/mismatch_detection.md) | Runtime model-mismatch monitoring (CUSUM on innovations) |
| [cheatsheet/phase2_hybrid_modeling.md](../cheatsheet/phase2_hybrid_modeling.md) | Hybrid (physical + data-correction) modeling |
| [cheatsheet/embedded_and_realtime.md](../cheatsheet/embedded_and_realtime.md) | `lib/embedded/` header-only subset notes |

## Case studies

| Doc | What it's for |
|---|---|
| [case-study/](../case-study/) | The end-to-end physics studies (live count and status: `case_study_status.md` below) - start with the study's own `README.md` |
| [docs/case_study_status.md](case_study_status.md) | Auto-generated per-study status (regenerate via `tools/case_study_tracker.py`; never hand-edit) |
| [docs/case_study_copilot_reference.md](case_study_copilot_reference.md) | Condensed public-API map for scaffolding a new study |

## Deploying

| Doc | What it's for |
|---|---|
| [docs/deployment.md](deployment.md) | Parameter constraints, zero-allocation/RTOS guidance, lock-free parameter buffer, troubleshooting |
| [ros2/ctrl_toolbox_ros2/README.md](../ros2/ctrl_toolbox_ros2/README.md) | ROS 2 lifecycle node adapter |

## Contributing

| Doc | What it's for |
|---|---|
| [CONTRIBUTING.md](../CONTRIBUTING.md) | Build/test workflow, adding a controller/case study, sign conventions, numerical safety, PR checklist |

## Backlog / planned work

| Doc | What it's for |
|---|---|
| [docs/algorithm_backlog.md](algorithm_backlog.md) | Candidate algorithm list for future phases, deduped against current `lib/` contents |
| [docs/ALGORITHM_ROADMAP_PHASE3.md](ALGORITHM_ROADMAP_PHASE3.md) | Phase-3 roadmap - 32 designs sequencing every open `algorithm_backlog.md` item by value/ROI into 5 phases |
| `docs/superpowers/specs/` | Where a new design spec goes before implementation (none open now; every shipped spec and plan is in [archive/docs/superpowers/](../archive/docs/superpowers/)) |

## Frozen tracks (no further work - owner decision 2026-12-16; archived 2026-12-17)

Code, data and plans are all in `archive/` - not built or run; reference only.

| Doc | What it's for |
|---|---|
| [archive/docs/server_plc_fusion_plan.md](../archive/docs/server_plc_fusion_plan.md) | Server/PLC master-slave fusions - `archive/lib/NetworkChannel.h` + `archive/examples/ex131`-`ex135`, `ex140`; all stages done |
| [archive/docs/fusion_opportunity_backlog.md](../archive/docs/fusion_opportunity_backlog.md) | Controller-fusion backlog - `ex135`-`ex140` built, A3 dropped (networked control lives on as roadmap `DT3`). Keeps the 15 demo-design pitfalls and the recorded `clusterByGap` / `L1AdaptiveController` / `LyapunovRobustness` / UKF limits |
| [archive/MATLAB/HANDOFF.md](../archive/MATLAB/HANDOFF.md) | MATLAB track, **archived 2026-12-17** - `archive/case-study/Boiler Control MATLAB/` (27 controllers x 8 scenarios, still runnable by hand via `run_all.m`); second MATLAB study (MTL-2) dropped |

## Historical / internal records

These describe a point-in-time snapshot or a now-closed-out plan, not current state. If a
historical doc disagrees with [docs/PROJECT_MASTER_STATE.md](PROJECT_MASTER_STATE.md), `docs/case_study_status.md`,
or the source itself, trust the latter.

| Doc | What it's for |
|---|---|
| [archive/docs/ALGORITHM_ROADMAP_PHASE2.md](../archive/docs/ALGORITHM_ROADMAP_PHASE2.md) | Phase-2 roadmap - 12/13 items shipped, D2 (Digital Twin Lite) dropped 2026-12-16; kept as original design rationale |
| [archive/docs/robust_implementation_plan.md](../archive/docs/robust_implementation_plan.md) | Robustness-analysis implementation plan - all 5 phases complete |
| [archive/docs/scope_triage_report.md](../archive/docs/scope_triage_report.md) | 2026-06-26 scope triage - superseded by the status page; its Rejected/Deferred registries remain the rationale record |
| [docs/cumulative_bug_report.md](cumulative_bug_report.md) | Long-form, Part-numbered change/bug history (Part 51+) |
| [archive/docs/compact_bug_report_parts_1-25.md](../archive/docs/compact_bug_report_parts_1-25.md) / [26-50.md](../archive/docs/compact_bug_report_parts_26-50.md) | Condensed history for earlier parts |
| [archive/](../archive/README.md) | Everything retired: the rows above marked `archive/`, the old `docs/archived/` files (`test_update.md`, `audit_report.md`, `roadmap_deployment_frontend.md`) and shipped specs/plans. Not built, run or maintained |
