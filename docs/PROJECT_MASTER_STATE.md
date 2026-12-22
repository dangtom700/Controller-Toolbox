# Controller Toolbox -- Project Status (living dashboard)

> **This is the one living status page.** Last reconciled **2026-12-21** on `main`. Every other
> doc (CLAUDE.md, README, handoff.md, index.md) points here instead of restating counts --
> hand-copied counts drifted three times (Part 62, 2026-07-24, 2026-12-16). Per-study status
> is the auto-generated `docs/case_study_status.md` (`python tools/case_study_tracker.py`);
> this page defers to it and never lists studies by hand.

**Project:** Discrete-Time Controller Toolbox (C++20 / Eigen / pybind11 / Catch2)
**Latest Part:** 79 (DEBT-DI closed on paper - dynamic inversion already shipped; roadmap pause lifted, 2026-12-21; Part 78 LEAN-2, 2026-12-18). Part log: `docs/cumulative_bug_report.md`.
**Maintained by:** Claude Code. **Update cadence:** end of every major iteration (Section 9).

---

## 0. Dashboard

### 0.1 Active tracks

| Track | State | Next item | Source of truth |
|---|---|---|---|
| **Algorithms** | 26 of 32 roadmap designs shipped. Tech debt paid off (0.3; last item `DEBT-DI` closed 2026-12-21, Part 79) - **roadmap pause lifted** | Roadmap `DT2` (spec first) | [`ALGORITHM_ROADMAP_PHASE3.md`](ALGORITHM_ROADMAP_PHASE3.md), [`algorithm_backlog.md`](algorithm_backlog.md), shipped specs in [`archive/docs/superpowers/specs/`](../archive/docs/superpowers/specs/) |
| **Case studies** | **22 tracked, all Complete** (12 C++ + 10 Python). The 3 placeholders and 6 never-started studies were archived 2026-12-17 (`archive/case-study/`) | New studies via the `add-case-study` skill | [`case_study_status.md`](case_study_status.md) (auto) |
| **Packaging** | Part 74 done: `find_package`, `add_subdirectory`, `pip install .` all verified out-of-tree | Fix `CTRL_BUILD_EMBEDDED_ONLY` install (`EmbeddedControllers.h` reaches `../BasicPID.h`, `../BasicSMC.h`) | [`DOCUMENTATION.md` s.2.3](DOCUMENTATION.md) |
| **Docs** | Guidebook rewritten 2026-10-05; status docs consolidated onto this page 2026-12-16 | Keep this page current (Section 9) | [`index.md`](index.md), [`controller_design_guidebook.md`](controller_design_guidebook.md) |

### 0.2 Frozen tracks (owner decision 2026-12-16; both archived 2026-12-17 - not built or run)

| Track | What stays runnable | Dropped open items | Reference |
|---|---|---|---|
| **Server/PLC fusion demos** | **Archived 2026-12-17** (owner decision): `archive/lib/NetworkChannel.h` (Python binding and smoke section removed; its 12 `[network]` tests in `archive/tests/test_network_channel.cpp`) + `archive/examples/ex131`-`ex140` (10 build targets removed) | Fusion backlog `A3` (distributed MPC) - networked control lives on only as roadmap `DT3` | [`../archive/docs/server_plc_fusion_plan.md`](../archive/docs/server_plc_fusion_plan.md), [`../archive/docs/fusion_opportunity_backlog.md`](../archive/docs/fusion_opportunity_backlog.md) |
| **MATLAB-native studies** | **Archived 2026-12-17** (owner decision): `archive/case-study/Boiler Control MATLAB/` + `archive/MATLAB/` - not maintained, still runnable by hand via `run_all.m` (their relative paths survive the move) | `MTL-2` (second MATLAB study). `MATLAB/+ctrl/` was already frozen 2026-07-12 | [`archive/MATLAB/HANDOFF.md`](../archive/MATLAB/HANDOFF.md) |

Also dropped 2026-12-16: `D2` Digital Twin Lite (last open Phase-2 item).

### 0.3 Tech debt (gated the roadmap pause - all done, pause lifted 2026-12-21)

| Item | State |
|---|---|
| Stale `TODO: bind` comments in `bindings/analysis_bindings.cpp` (classes were already bound in `advanced_bindings.cpp`) | **Done 2026-12-16** |
| `[FUTURE]`/`[PLANNED]` tags in `control_strategies_deep_dive.md` re-tagged against `lib/` | **Done 2026-12-16** (only IDA-PBC [deferred] remains; dynamic inversion re-tagged [EXISTS] 2026-12-21) |
| Event-triggered wrapper, `MuAnalysis` RealScalar G-scaling, `monte_carlo.py` parallel workers, `DiscreteH2` D11 | **Done** (verified in source 2026-12-16) |
| Full `run.py` re-verification on the new toolchain (also closes fusion-plan Stage 4) | **Done 2026-12-16** - all 8 phases green (Section 1) |
| **LEAN `lib/`** - shared `Numerics.h` (golden-section, log frequency grid, condensed MPC prediction, optimizer population init) + 5 family files (`Optimizers.h`, `ProcessModelIdentifier`, `NonlinearControllers`, `SignalConditioning`, `ControllerWrappers.h`); -16 files, no public-name changes | **Done 2026-12-16** (steps 1-8, each bit-exact vs a seeded snapshot + targeted tests; Part 75); final full `run.py` green (Section 1) |
| **MPC-PHI** - `DiscreteMPC`/`LPMPC` prediction matches the documented incremental model; reference preview added | **Done 2026-12-17** (Part 76); remaining MPC debt is item `MPC-DEBT` (Section 6) |
| **LEAN-2** - 12 more family files (`AdaptiveControllers`, `FaultTolerance`, `FeedforwardControllers`, `FrequencyDomainFit`, `GaussianProcessModels`, `NeuralControllers`, `NonlinearKalmanFilters`, `PeriodicControllers`; `SmithPredictor`, `HybridModel`, `GapMetric`, `ControllerTuner` absorb a sibling); `lib/` 202 -> 170 files; one FOPDT IMC rule; GCC Release `-O2` (`.pyd` -15.4%) | **Done 2026-12-18** (branch `chore/lean-2`, Part 78); every merge bit-exact vs a 2457-line hex snapshot; sectioned verification (Section 1) |
| **DEBT-DI** - dynamic-inversion feedforward (`control_strategies_deep_dive.md` B7) | **Done 2026-12-21 on paper** (owner chose no new class; Part 79): already shipped 2026-06-26 as `invertTransferFunction` + `FeedforwardController` (ex116), with `designZPETC` for delayed and NMP plants; only the deep-dive `[PLANNED]` tag was stale. Look-ahead inversion stays a possible future feature |

---

## 1. Baseline Health

**LEAN-2 verified in sections, 2026-12-18** (owner instruction: no single full `run.py`; each
`run.py` phase called on its own on branch `chore/lean-2` at `ddf5adf`, GCC Release `-O2`): Phase 1/2/2b
scans passed (574 names); Phase 3 `compile.bat` 184/184 targets, 0 errors, 0 warnings (2990 s);
Phase 4 bindings + smoke test passed; Phase 5 185/185 executables (183 from `compile.bat` plus
leftover `tune_controllers`, `test_embedded_subset`); Phase 6 154/154 Python examples; Phase 7 10/10
Python case studies. Phase 8 (report regeneration) not run. Defender blocked nothing.

**Last full green `run.py`: 2026-12-16, after LEAN** (`run_20261216_210935.log`, 21:09 -> 23:53,
~2 h 44 min, existing `build/` after the LEAN header moves), all 8 phases passed, `run.py` exit
code 0. `bug_report.txt` listed 13 blocks / 76 indicators - all keyword false positives in passing
output (`nan` in the Phase 2 banner and OpenLoop `Ks = nan`; `alarms`/`failover`/`coeff error`
column text; the MATLAB study skip). Defender blocked nothing in this run. The pre-LEAN baseline
(`run_20261216_182740.log`, fresh `build/`, 572 TEST_CASE names) was green with the same counts.

| Phase | Result |
|-------|--------|
| 1 ASCII / 2 NaN-guard / 2b TEST_CASE-name scans | PASSED (0 files modified; every `compute()` override guarded; 574 names balanced) |
| 3 Compile | **194 / 194** targets |
| 4 Bindings + smoke | `ctrl_toolbox` rebuilt; `All smoke tests passed.` |
| 5 C++ executables | **193 / 193** (incl. frozen-track `ex131`-`ex140`, closing fusion-plan Stage 4) |
| 6 Python examples | **154 / 154** |
| 7 Python case studies | **10 / 10** |
| 8 Status + report | tracker unchanged (22 / 3 / 6); `docs/report.html` - 2529 runs across 23 studies (incl. the MATLAB twin) |

**Since then (sectioned, not a full `run.py` - owner instruction 2026-12-17):** the MPC-PHI merge
`9b2ee87` (with `archive/` batches 1-7) was built in a Release tree and verified in chunks:
184/184 targets, 22/22 test runners, smoke test, source scans, 185/185 executables, 154/154 Python
examples, 10/10 Python case studies (Part 76). Expected output changes are listed in Part 76.

**Toolchain of that run:** MSYS2 UCRT64 GCC 16.1.0, CMake 4.3.4, Ninja 1.13.2, conda
`soft_robotics` Python 3.12.13; pybind11 v2.13.6 / Catch2 v3.5.4 / nlohmann_json v3.11.3 via
FetchContent, Eigen 3.4 (system). First green run on GCC 16 / CMake 4 - no source changes were
needed. Two environment faults had blocked every run since 2026-09-03 and were fixed first: an
LF-only `compile.bat` (now forced CRLF by `.gitattributes`) and a `build/` cache pointing at the
repo's pre-move path (`Desktop/project/Controller-Toolbox`; rebuilt from scratch).

**`bug_report.txt` is a keyword scan, not a verdict** - the 2026-12-16 run's 103 indicators /
23 blocks are all false positives (Catch2 source filenames during its build, "nan"/"alarm"/"fail"/
"error" inside passing metric tables and demo narration, Eigen `-Wmaybe-uninitialized` noise).
Judge by the `EXIT 0 - PASSED` lines and per-phase summaries. (Cosmetic: Differential Drive's
OpenLoop row prints `Ks= nan` - a gain metric undefined for an open-loop controller.)

**Structural counts** (from the working tree, 2026-12-18, after LEAN-2):

| Suite | Count | How counted |
|-------|-------|-------------|
| `lib/` sources | **96 `.h` + 74 `.cpp`** (after LEAN-2; 114 + 88 after LEAN and the `NetworkChannel.h` archive; 125 + 94 at the baseline run) | `ls lib/*.h lib/*.cpp` (flat; `embedded/`, `hal/` excluded) |
| `IController` subclasses | **50** | distinct `class X ... : public IController` in `lib/` (older docs said 51) |
| Catch2 `TEST_CASE()` | **574** | 574 - 12 archived `[network]` + 11 from MPC-PHI + 1 LEAN-2 (FOPDT/StepResponseTuner IMC equivalence); across 18 files with cases; `test_catch2_advanced.cpp` holds most |
| C++ examples | **131** `examples/ex*.cpp` (ex131-ex140 archived) | all include only the umbrella `ControllerToolbox.h` |
| Python examples | **154** `examples/python/ex*.py` | 157 `.py` incl. 3 helpers |
| Case studies | **22 tracked, all Complete** (12 C++ + 10 Python); 9 unimplemented studies archived 2026-12-17 | `docs/case_study_status.md`; `common/` excluded by design |

---

## 2. Algorithm Inventory (~125 `lib/` modules -- updated through Part 74)

### 2.0 Algorithm Roadmap Phases 1-4 (Parts 67-72) -- 26 of 32 items shipped

The single largest change since Part 66. Source of truth for scope/status:
[`ALGORITHM_ROADMAP_PHASE3.md`](ALGORITHM_ROADMAP_PHASE3.md) (its own status table is current).
Phases 1-3 are **complete**; Phase 4 is **partial** (OC2, OC4, DT1 done).

| ID | Item | Class(es) | Header | `IController`? |
|----|------|-----------|--------|----------------|
| EF1 | H-infinity Filter | `HinfFilter` | HinfFilter.h | no (estimator) |
| RC1 | LFT Uncertainty Representation | `LFTSystem` | LFTSystem.h | no |
| NC1 | Backstepping | `BacksteppingController` | NonlinearControllers.h | **yes** |
| NC2 | Passivity-Based Control | `PassivityBasedController` | NonlinearControllers.h | **yes** |
| NC4 | CLF Synthesis / Lyapunov Redesign | `CLFController` | NonlinearControllers.h | **yes** |
| SI5 | Hammerstein-Wiener ID | `HammersteinWienerIdentifier` | HammersteinWienerIdentifier.h | no |
| SI2 | Correlation-Based ID | `CorrelationID` | CorrelationID.h | no |
| FD1 | Generalized SK Iteration | `SKFit` | FrequencyDomainFit.h | no |
| MO2 | Nelder-Mead Simplex | `NelderMead` | Optimizers.h | no (optimiser) |
| OC1 | Self-Tuning Regulator (merged) | `SelfTuningRegulator` | SelfTuningRegulator.h | **yes** |
| SI1 | Maximum Likelihood / MAP ID | `MLEIdentifier` | MLEIdentifier.h | no |
| EF2 | Set-Membership Estimation | `SetMembershipEstimator` | SetMembershipEstimator.h | no |
| EF3 | Particle Filter Variants | (extends `ParticleFilter`) | ParticleFilter.h | no |
| MO1 | Multi-Objective (Pareto) Optimisation | `NSGA2` | NSGA2.h | no (optimiser) |
| MO3 | Nonlinear Constrained Tuning | (free fns) | ConstrainedTuning.h | no |
| DT4 | Fault-Tolerant Reconfiguration | `FTCSupervisor`, `FaultClassifier` | FaultTolerance.h, FaultTolerance.h | **yes** (supervisor) |
| ML1 | NN Controller Core | `NeuralNetworkController` | NeuralControllers.h | **yes** |
| ML2 | NN-Adaptive Control | `NNAdaptiveController` | AdaptiveControllers.h | no |
| SI3 | MOESP / CVA Subspace Variants | (extends `SubspaceID`) | SubspaceID.h | no |
| SI4 | NARMAX | `NARMAXIdentifier` | NARMAXIdentifier.h | no |
| FD2 | Complex-Conjugate-Pole Vector Fitting | `ComplexVectorFit` | FrequencyDomainFit.h | no |
| NC3 | Nonlinear Internal Model Control | `NonlinearIMC` | NonlinearControllers.h | **yes** |
| ML3 | GP-MPC | `GPMPC` | GaussianProcessModels.h | no |
| OC2 | Dynamic Programming / Value Iteration | `ValueIterationSolver` | ValueIterationSolver.h | no |
| OC4 | Linear-Programming-Based Control | `LPMPC`, `LPSolver` | LPMPC.h, LPSolver.h | **yes** (`LPMPC`) |
| DT1 | Code Generation | `generateControllerC()` (free fns) | CodeGenC.h | n/a (emitter) |

**Still open (6):** `DT2` Real-Time Profiling Beyond WCET, `DT3` Distributed/Networked Control,
`RC2` LMI Solver (deliberately sequenced last in Phase 4) -- then Phase 5: `NC5` Globally
Linearizing Control, `OC3` Dual Control, `ML4` RL-Based Control (merged).

**DT1 shape (important, and deliberately un-class-like):** there is **no `ControllerCodeGenerator`
class**. `CodeGenC.h` exposes three free `generateControllerC()` overloads taking `PIDParams`,
`SMCParams`, or `LeadLagParams` + `Ts`, returning a `GeneratedCode{header, source}` plain struct
that emits a flat `double controller_step(double error)` / `void controller_reset(void)` C pair.
Scope is **step-based controllers only** (fixed single-pass O(1) update, no internal iteration) --
narrowed from the original spec in `96ebd09`; `FuzzyPD`/`FuzzyPID` and every predictive controller
are explicitly out of scope. It is the one new module **not** exposed to Python (correctly -- it is
a build-time emitter, not a runtime object).

### 2.0b Other new `lib/` modules (Parts 67-72, outside the roadmap)

| Class | Header | Notes |
|-------|--------|-------|
| `ResonantController` | PeriodicControllers.h | **`IController`**; Tustin-prewarped biquad |
| `NotchFilter`, `PhaseLockedLoop` | SignalConditioning.h | Standalone, deliberately **not** `IController` |
| `FractionalOrderPID` | FractionalOrderPID.h | **`IController`**; also declares `FractionalDifferintegrator` |
| `EventTriggeredWrapper` | ControllerWrappers.h | **`IController`** composition wrapper (nests like the others) |
| `DiscreteH2` | DiscreteH2.h | **`IController`**; was working-tree-only at Part 66, now committed |
| `FreqDomainIdentifier` | FrequencyDomainFit.h | v2 addition |
| `LyapunovRobustness`, `WorstCaseSearch` | LyapunovRobustness.h, WorstCaseSearch.h | Robustness analysis, free functions |

**Binding coverage:** every new runtime class above was verified bound into `ctrl_toolbox`
(spot-checked 2026-07-24 across `bindings/*.cpp`); `CodeGenC` is intentionally unbound.

### 2.0c `lib/` additions in Parts 73-74

| Class | Header | Notes |
|---|---|---|
| `CascadeController` | CascadeController.h | **`IController`**; real class now (has `CascadeParams::outerDecimation` for dual-rate). `ControllerStack` Additive mode is still the ad-hoc alternative |
| `DisturbanceObserverController` | DisturbanceObserverController.h | **`IController`**; harvested from case studies (Part 73) |
| `TwoDOFController` | FeedforwardControllers.h | **`IController`**; feedforward + feedback (Part 73) |
| `LearningFeedforwardController` | FeedforwardControllers.h | **`IController`**; owns an `ILCController` (Part 73) |
| `FuzzySlidingModeController` | FuzzySlidingModeController.h | **`IController`** (Part 73) |
| ~~`NetworkChannel<T, Capacity>`~~ | `archive/lib/NetworkChannel.h` | Header-only simulated latency/jitter/loss/reorder; **archived 2026-12-17** (0.2) |

Part 74 added no classes: it fixed `find_package`, added `CTRL_BUILD_TESTS`, fixed the empty
`pip` wheel, and replaced `M_PI` with `std::numbers::pi` in `PhaseLockedLoop.h`.

### 2.1 Pre-Part-66 inventory (unchanged below this line)

> Parts 26-33 added 13 new `lib/` algorithms (DeePC, ILC, SINDy, KoopmanEDMD, L1Adaptive,
> CBFSafetyFilter, GaussianProcess, EchoStateNetwork, NeuralPID, CEMController, DynaController,
> ScenarioMPC, BayesianOptimizer) plus 5 infrastructure modules (ControllerRegistry,
> ControllerRegistrations, ControllerMonitor, LQRAdapter/makeLQRController, ComputationalDelayWrapper).
> Parts 51-55 added DAE architecture (P1/P2/P3), GreyBoxEstimator (E1), RecursiveGreyBoxEstimator (E2),
> GPResidualModel (E3), MHE inequality constraints (E4), HybridModel/HybridMPC/HybridModelTrainer (H1-H4),
> MismatchDetector (D1), BasicPID<Scalar>/BasicSMC<Scalar> (M4), GeneticAlgorithm, ParticleSwarmOptimizer,
> DifferentialEvolution (C3 from Part 55). Parts 56-60 added CI/CD overhaul, cross-platform scripts,
> case study tracker, and ROS2 adapter (no new lib/ algorithms). Part 61 added the 10th C++ case study
> (6-DOF Stewart) and fixed a `NeuralPID` softplus overflow bug (no new lib/ algorithms). Part 62
> upgraded `case_study_tracker.py` to 4-tier status detection and reconciled project documentation
> (no new lib/ algorithms). Part 63 promoted `Aircraft Engine Thermal Management` into the
> official case-study roster (documentation only - no new lib/ algorithms). Direct count
> **as of Part 63 -- superseded, see Section 1 for the current 119/89**:
> `lib/*.h` = 84 headers, `lib/*.cpp` = 59 sources (flat, no
> subdirectories except `lib/embedded/` and `lib/hal/`) -- the "~90 modules" figure used throughout
> CLAUDE.md/README is an approximate module count (some headers bundle multiple param structs), not
> a literal file count; the two are in the same ballpark and both are fine to use loosely.

### Core Controllers
| Class | Header | Sign convention |
|-------|--------|----------------|
| `DiscretePID` | DiscretePID.h | `compute(r - y)` |
| `DiscreteMPC` | DiscreteMPC.h | `compute(e)` |
| `DiscreteLQR` / `LQRAdapter` | DiscreteLQR.h | state feedback; `makeLQRController()` factory |
| `DiscreteLQG` | DiscreteLQG.h | `compute(e)` |
| `DiscreteSMC` | DiscreteSMC.h | `compute(y - ref)` <- reversed convention |
| `DiscreteADRC` | DiscreteADRC.h | `compute(r - y)`; omega_o*Ts < 0.5 required |
| `DiscreteLeadLag` | DiscreteLeadLag.h | `compute(e)` |
| `ExtremumSeeker` | ExtremumSeeker.h | `compute(J)` -- NOT error |
| `SmithPredictor` | SmithPredictor.h | `compute(r - y)` |
| `AdaptiveSmithPredictor` | SmithPredictor.h | `compute(r - y)` |
| `FeedbackLinearisation` | NonlinearControllers.h | `compute(e)` + `setState(x)` |
| `MRACController` | AdaptiveControllers.h | `compute(y_plant)` -- NOT error |
| `RepetitiveController` | PeriodicControllers.h | `compute(e)` |
| `GPC` | GeneralizedPredictiveControl.h | velocity-form |
| `NonlinearMPC` | NonlinearMPC.h | `computeRef(x, y_ref)` |
| `TubeMPC` | TubeMPC.h | `computeRef(x, y_ref)` |
| `FeedforwardController` | FeedforwardControllers.h | `compute(r)` |
| `AntiWindupWrapper` | ControllerWrappers.h | do NOT wrap DiscretePID |

### Estimators
| Class | Header | Notes |
|-------|--------|-------|
| `KalmanFilter` | KalmanFilter.h | `covariance()` = post-update P |
| `ExtendedKalmanFilter` | NonlinearKalmanFilters.h | analytical/numerical Jacobians |
| `UnscentedKalmanFilter` | NonlinearKalmanFilters.h | alpha = sqrt((n+kappa)/n) |
| `MovingHorizonEstimator` | MovingHorizonEstimator.h | box constraints on w + x_0 (Part 34) |
| `ParticleFilter` | ParticleFilter.h | SIR; RMSE 4-10 is normal |

### System ID
| Class | Header | Notes |
|-------|--------|-------|
| `RecursiveLeastSquares` | RecursiveLeastSquares.h | ARX with forgetting; `params()` not `theta()` |
| `FOPDTIdentifier` | ProcessModelIdentifier.h | K, tau, theta + IMC-PID |
| `SOPDTIdentifier` | ProcessModelIdentifier.h | K, tau1, tau2, theta |
| `SubspaceID` | SubspaceID.h | N4SID / MOESP |
| `LPVSystemID` | LPVSystemID.h | input is (nxN) column-major |

### Gain Scheduling Pipeline
`GapMetric` (SISO+MIMO since Part 34) -> `LinearModelCluster` -> `GainScheduledController` -> `AutoGainScheduler`

### Tuning
`RelayAutoTuner`, `StepResponseTuner`, `LQRWeightTuner`, `MPCHorizonTuner`,
`ZieglerNicholsTuner`, `CohenCoonTuner`, `LoopShapingTuner`, `KalmanWeightTuner`,
`AutoTuner` (CMA-ES), `TunerSuite`, `BayesianOptimizer` (GP surrogate + UCB/EI)

### Optional Modules (all ON by default)
`FuzzyLogic` (Mamdani/TS), `DiscreteHinf` (DGKF 2-Riccati), `EKF`, `UKF`,
`SubspaceID`, `FunctionApproximator` (Taylor + Pade)

### Data-driven and ML algorithms (Parts 30-33)
| Class | Header | Notes |
|-------|--------|-------|
| `DeePC` | DeePC.h | ADMM Hankel-QP (Coulson 2019); `CTRL_REGISTER_FEATURE(deepc)` removed (B2 fix) |
| `ILCController` | IterativeLearningControl.h | P-type + norm-optimal; stores prev-trial u & e |
| `SINDy` / `SINDyModel` | SINDy.h | STLS sparse ID; training must have varied `u` |
| `KoopmanEDMD` | KoopmanEDMD.h | EDMD lift -> `StateSpace`; `A.rows() == nLifted - n_input` |
| `L1AdaptiveController` | AdaptiveControllers.h | LP-filtered MRAC; `compute(y_plant)` not error |
| `CBFSafetyFilter` | CBFSafetyFilter.h | 1D analytical QP safety wrapper |
| `GaussianProcess` | GaussianProcessModels.h | SE kernel + Cholesky; fixed-budget FIFO eviction |
| `EchoStateNetwork` | EchoStateNetwork.h | `reset()` preserves `W_out_` / `fitted_` |
| `NeuralPID` | NeuralControllers.h | 3->n_h->3 online backprop; softplus gains; numerically-stable two-branch softplus (Part 61 fix) |
| `CEMController` | CEMController.h | Elite-sample stochastic MPC; `computeRef(x, y_ref)` |
| `DynaController` | DynaController.h | Sutton Dyna MBRL; `modelRollout(e0, u_seq)` |
| `ScenarioMPC` | ScenarioMPC.h | N_s-scenario noise-averaged QP; H constant per episode |

### Infrastructure (Part 33-34)
| Class | Header | Notes |
|-------|--------|-------|
| `ControllerRegistry` | ControllerRegistry.h | Meyers singleton; `CTRL_REGISTER_FEATURE` macro in headers |
| `ControllerMonitor` | ControllerMonitor.h | CUSUM + EWMA SPC as `IControllerObserver` |
| `LQRAdapter` / `makeLQRController()` | DiscreteLQR.h | Factory returns `shared_ptr<IController>` for design_fn |
| `ComputationalDelayWrapper` | ControllerWrappers.h | One-sample delay decorator; first output = 0 |

### Model Estimation (Parts 51-54)
| Class | Header | Notes |
|-------|--------|-------|
| `GreyBoxEstimator` | GreyBoxEstimator.h | Levenberg-Marquardt ODE param fit; `fit(x0,U,Y)` -> `Result{params,cost,converged}` |
| `RecursiveGreyBoxEstimator` | RecursiveGreyBoxEstimator.h | Augmented-state UKF; `step(y,u)` online; requires `CTRL_ENABLE_ADVANCED_KALMAN` |
| `GPResidualModel` | GaussianProcessModels.h | GP on model-plant mismatch; `predictWithUncertainty(xf,model_pred)` |
| `MismatchDetector` | FaultTolerance.h | CUSUM on KF/MHE innovation; `enableMismatchDetection()` on KF and MHE |
| `DAESystem` | PlantModel.h | Index-1 semi-explicit DAE; `consistentInit`, `dae2ode`, `c2d(DAESystem)` |

### Metaheuristic Optimisers (Part 55)
| Class | Header | Notes |
|-------|--------|-------|
| `GeneticAlgorithm` | Optimizers.h | BLX-alpha crossover, tournament selection, elitism; `optimize(cost_fn)` -> `TunerResult` |
| `ParticleSwarmOptimizer` | Optimizers.h | Clerc-Kennedy w=0.729; V_max = v_frac*(upper-lower) |
| `DifferentialEvolution` | Optimizers.h | DE/rand/1/bin; population >= 4 required |

### Embedded Subset (Part 54/57E)
| Class | Header | Notes |
|-------|--------|-------|
| `BasicPID<Scalar>` | BasicPID.h | Header-only, no Eigen, no virtual; `compute(r-y)`; `Ts` in Params |
| `BasicSMC<Scalar>` | BasicSMC.h | Header-only, no Eigen; `K` is switching gain; `compute(r-y)` |
| `DiscreteIntegrator<Scalar>` | embedded/DiscreteIntegrator.h | Backward Euler; `integrate(x)`, `reset()`, `value()` |
| `FixedRateFilter<Scalar,N>` | embedded/FixedRateFilter.h | Compile-time order IIR; `filter(x)` |
| `RingBuffer<T,N>` | embedded/RingBuffer.h | Fixed FIFO; `push()`, `pop()`, `peek(i)` |

### Infrastructure (always)
`ControllerStack`, `ControllerTraits`, `MetricsAnalyzer`, `SystemAnalysis`,
`BalancedTruncation`, `ZeroPhaseTrackingFilter`, `LinearisationHelper`,
`GradientProjectionQP` (FISTA -- shared solver)

---

## 3. File Structure Map

```
Controller Toolbox/
|-- lib/                      Core library (counts: Section 1), FLAT (no lib/control/
|   |                          or lib/estimation/ subdirectories -- one file per class or per family)
|   |-- ControllerToolbox.h   Umbrella include
|   |-- IController.h         Abstract base (virtual name() + notifyObserverState())
|   |-- IControllerObserver.h Observer (virtual onState(key, vec) since Part 33)
|   |-- Features.h            Delegates to ControllerRegistry::all() (Part 33)
|   |-- ControllerRegistry.h  Meyers-singleton self-registration (Part 33)
|   |-- ControllerRegistrations.h  Pre-M2 centralized entries (include LAST in umbrella)
|   |-- ControllerMonitor.h   CUSUM + EWMA SPC observer (Part 33)
|   |-- ControllerWrappers.h  AntiWindup / ComputationalDelay / EventTriggered decorators
|   |-- GradientProjectionQP.h FISTA (header-only)
|   |-- embedded/              BasicPID, BasicSMC, DiscreteIntegrator, FixedRateFilter, RingBuffer
|   |-- hal/                  HAL: SimScheduler, FreeRTOS/Zephyr stubs
|-- bindings/                 pybind11 C++ + smoke_test.py
|   |-- module.cpp            PYBIND11_MODULE entry point; flat `ctrl_toolbox` module (no submodules)
|   |-- plantmodel_bindings.cpp / controllers_bindings.cpp / estimation_bindings.cpp
|   |-- advanced_bindings.cpp / analysis_bindings.cpp
|   |-- smoke_test.py
|-- tests/                    Catch2 + standalone test programs (counts: Section 1)
|   |-- test_catch2_advanced.cpp   (main suite, most of the TEST_CASEs)
|   |-- test_stability_margins.cpp, test_catch2_pilot.cpp, test_autoscheduling.cpp,
|   |   test_humidification.cpp, test_embedded_subset.cpp
|   |-- test_{boiler,buck_boost,humid,smismo,solar,solar_cooker,sotec,stewart,susp,tugsim}_regression.cpp
|-- examples/                 C++ examples (counts: Section 1; some numbers reused across batches)
|   |-- python/               Python examples (counts: Section 1; a few non-ex helpers)
|   |-- embedded/             examples for the no-Eigen lib/embedded/ subset
|-- scripts/                  tune_all.cpp / simulate_all.cpp / realtime_all.cpp (generic example-plant
|   |                          benchmarking, NOT case studies) + create_controller.py, deploy.py,
|   |                          generate_test_data.py, visualize.py
|-- benchmark/                bench_controllers.cpp -- per-step latency microbenchmark for every
|   |                          controller; opt-in via -DCTRL_BUILD_BENCHMARKS=ON, off by default
|-- cheatsheet/                Reference notes: controller_list.md, controller_categories.md,
|   |                          controller-tuning-reference.md, tuning_methods.md,
|   |                          control_design_pipeline.md, system_identification.md (+ armax.md/
|   |                          fopdt.md/n4sid.md subfolder), advanced_model_estimation.md,
|   |                          embedded_and_realtime.md, mismatch_detection.md, model_evaluation.md,
|   |                          phase2_hybrid_modeling.md
|-- tools/
|   |-- new_case_study.py        scaffolds a case-study framework (C++ or Python) from a source PDF
|   |-- case_study_tracker.py    scans case-study/*/ (skips case-study/common/, Part 66); writes
|   |                             docs/case_study_status.md (TRK-1, Part 62 rewrite)
|   |-- metrics.py / compare_controllers.py / monte_carlo.py / mc_plots.py
|   |-- fault_injector.py / fault_sweep.py / fault_plots.py
|   |-- anova.py / wcet_report.py / model_validation.py / mu_analysis.py / mu_plots.py
|   |-- generate_report.py       self-contained HTML report per study (RPT-1)
|   |-- generate_all_reports.bat drives run_analysis.py + generate_report.py across every
|   |                             case-study/*/ with a logs/ dir, then refreshes case_study_tracker.py;
|   |                             logs to tools/generate_all_reports.log (gitignored)
|   |-- study_protocol.py        documentation-as-code: the run_single/run_with_fault/grey_box_model
|                                  hook contract every Python case study's sim/main.py must honour
|-- case-study/               22 studies + common/ -- status is AUTO-TRACKED, never hand-list here.
|   |                          The tracker is scoped to C++/Python (Section 6, MTL-1); the MATLAB-
|   |                          native twin is archived (archive/case-study/Boiler Control MATLAB/).
|   |                          common/RobustnessStats.h (Part 64): header-only FaultSpec/MetricStats
|   |                          shared by every C++ study's robustness_main.cpp; not a case study
|   |                          itself (excluded from the tracker, see tools/case_study_tracker.py above).
|   |                          See docs/case_study_status.md (regenerate: `python tools/case_study_tracker.py`).
|   |                          4-tier status: Complete / On-going / Open placeholder / Not started.
|   |                          As of 2026-07-24: 21 Complete (11 C++ + 10 Python), 4 Open placeholder
|   |                          (all C++ scaffolds from tools/new_case_study.py, never implemented),
|   |                          6 Not started (PDF/README only) = 31 tracked. Full roster + tribal
|   |                          knowledge per study: CLAUDE.md "Case Studies" section and each
|   |                          study's own README.md.
|-- docs/                     living docs only (map: docs/index.md)
|   |-- PROJECT_MASTER_STATE.md       <- this file
|   |-- cumulative_bug_report.md      (Part 51+ history; Part-numbered, append-only)
|   |-- DOCUMENTATION.md              (API reference)
|   |-- deployment.md                 (RT/RTOS integration, troubleshooting)
|   |-- control_strategies_deep_dive.md / controller_selection_matrix.md / controller_design_guidebook.md
|   |-- ALGORITHM_ROADMAP_PHASE3.md / algorithm_backlog.md   (planning)
|   |-- case_study_status.md          (auto-generated case-study status tracker, 4-tier as of Part 62)
|   |-- superpowers/specs/            new design specs go here (none open; shipped ones are archived)
|-- archive/                  retired material, kept for reference only - not built, run or
|   |                          maintained (see archive/README.md). archive/docs/ holds the
|   |                          compact bug reports (Parts 1-50), ALGORITHM_ROADMAP_PHASE2.md,
|   |                          robust_implementation_plan.md, scope_triage_report.md, the old
|   |                          docs/archived/ files and every shipped superpowers spec/plan.
|-- ros2/ctrl_toolbox_ros2/           ROS 2 Humble ament_cmake package (DIST-3, Part 60)
|   |-- include/ctrl_toolbox_ros2/controller_node.hpp   ControllerNode<T> lifecycle node template
|   |-- example/pid_temperature_node.cpp
|   |-- CMakeLists.txt + package.xml + README.md
|-- run.py                            Master build + test runner (8 phases, cross-platform Part 60)
|-- compile.bat / compile.sh          Windows / Linux-macOS sequential build
|-- setup.ps1 / setup.sh              Windows / Linux-macOS bootstrap
|-- CMakeLists.txt
|-- CLAUDE.md                         Session guide (law of the project)
```

---

## 4. Configuration Specs

### Build toolchain
| Item | Value |
|------|-------|
| Language | C++20 |
| Math library | Eigen 3.4+ |
| Build system | CMake + Ninja |
| Python env | `soft_robotics` conda env |
| Bindings | pybind11, target `ctrl_toolbox` |
| Test framework | Catch2 (v3) |
| Toolchain last verified | MSYS2 UCRT64 GCC 16.1.0, CMake 4.3.4, Ninja 1.13.2 (2026-12-16, Section 1) |
| Release optimisation | **`-O2`** with GCC since LEAN-2 (Part 78; `CTRL_RELEASE_O3=ON` restores `-O3`). Measured on GCC 16.1 UCRT64, median of 3 interleaved `bench_controllers` rounds: cp312 `ctrl_toolbox.pyd` 9,511,424 -> 8,046,592 bytes (-15.4%); hex snapshot (2457 lines) bit-identical; Catch2 435/435; MPC/QP rows worst +2.4%, geomean -7.9%. Rejected: `-ffunction-sections -fdata-sections` + `--gc-sections` (only -0.06% more on the `.pyd`, `libcontroller_toolbox.a` +19%). |
| Build type | **Release** via `compile.bat` (`-DCMAKE_BUILD_TYPE=Release`). NOTE: `DiscreteHinf.cpp` requires Release on MinGW (Debug hits PE/COFF "too many sections" limit). |

### CMake key flags
```cmake
CTRL_BUILD_PYTHON_BINDINGS=ON
CTRL_HAS_ADVANCED_KALMAN   # EKF + UKF
CTRL_HAS_SUBSPACE          # N4SID
CTRL_HAS_FUZZY             # FuzzyLogic
CTRL_HAS_HINF              # DiscreteHinf
CTRL_HAS_FUNCTION_APPROX   # FunctionApproximator
CTRL_BUILD_BENCHMARKS      # benchmark/bench_controllers.cpp; OFF by default
CTRL_RELEASE_O3            # OFF: GCC Release uses -O2 (Part 78); ON keeps CMake's -O3
```

### Critical parameter constraints
```
DiscreteADRC:         omega_o * Ts < 0.5  (backward Euler stability - applies at ALL Ts values)
UKF alpha:            sqrt((n+kappa)/n)   (alpha=1 -> negative Wc0)
TubeMPC K:            u_tube = K*(x-x_nom); negate MATLAB lqr(): K = -K_lqr
LPVSystemID:          identifyLPV expects (nxN) column-major
phaseAt():            returns RADIANS (not degrees)
ComputationalDelay:   first compute() returns 0 - warm up one step before trusting output
```

---

## 5. Active API Endpoints / Public Interface

All classes expose `IController` base: `compute(double)`, `reset()`, `sampleTime()`, `bumplessInit(double)`.

Key non-virtual extras:
- `GainScheduledController::lastOutput()` -- not a virtual override
- `TubeMPC::computeRef(x, y_ref)` -- different signature than IController
- `NonlinearMPC::computeRef(x, y_ref)` -- same
- `makeLQRController()` -- free function, returns `shared_ptr<IController>` wrapping DiscreteLQR+LQRAdapter

Python binding rule: all `IController` subclasses need
`py::class_<T, ctrl::IController, std::shared_ptr<T>>` (not bare `shared_ptr<T>`).
Python import is flat: `import ctrl_toolbox as ctrl` -- no submodule hierarchy.

---

## 6. Open Items

### 6.1 Open -- active tracks only

| ID | Track | Description | Priority |
|----|-------|-------------|----------|
| **LEAN** | Algorithms | Behaviour-preserving `lib/` consolidation per the 2026-12-16 spec; old per-class headers removed (owner call). **Closed 2026-12-16** - final full `run.py` green (Section 1, Part 75) | - |
| **MPC-PHI** | Algorithms | `DiscreteMPC`/`LPMPC` predicted with one-step pulses while documenting persistent moves. **Closed 2026-12-17** (merge `9b2ee87`, Part 76): step-response `Phi`, FISTA adaptive restart, `qpMaxIter` 500, new `computeRefPreview`; Active Suspension, SMISMO, Wind-Wave, Buck-boost and PCM MPCs retuned or remodelled. Guard tests `[mpc_prediction]`, `[mpc][preview]` | - |
| **MPC-DEBT** | Algorithms | Left after MPC-PHI by owner decision (Part 76 item 7): Wind-Wave KoopmanMPC s01 +15.9%; untuned example weights `ex22_full_pipeline_robustness` (overshoot 5.3 -> 9.3%), `ex101_rl_mpc_stitching.py` (+21%), `ex65_mhe_mpc_dual.py`, `ex21_boiler_turbine_case_study` (+0.6%); MPC compute per step ~x2 (`realtime_all` 125 -> 241 us) | LOW |
| **LEAN-2** | Algorithms | Family merges, IMC unification, binary-size experiment. **Closed 2026-12-18** (Part 78). Behaviour change: `FOPDTIdentifier::imcTuning` now uses `StepResponseTuner`'s IMC rule `Kp = (2tau+theta)/(2K(lambda+theta))` - about 17% lower Kp than the old Chien-Fruehauf form (`ex48_fopdt_identification.py` 0.7535 -> 0.6279); Ti, Td unchanged. `SOPDTIdentifier::imcTuning` unchanged. Merged to `main` (`6332e96`) | - |
| **DEBT-DI** | Algorithms | Dynamic-inversion feedforward. **Closed 2026-12-21 on paper** (Part 79, owner chose no new class): already shipped as `invertTransferFunction` + `FeedforwardController` and `designZPETC`; deep-dive B7 re-tagged `[EXISTS]`; roadmap pause lifted | - |
| **ALG-P4/P5** | Algorithms | 6 roadmap designs open: `DT2`, `DT3`, `RC2` (Phase 4, `RC2` last), `NC5`, `OC3`, `ML4` (Phase 5). Each needs its own spec under `superpowers/specs/` first (Part 70 decision). Un-paused 2026-12-21 | MED |
| **C2** | Case studies | **Closed 2026-12-17 by archiving** (owner decision): the 3 Open placeholders (Dual-Arm IAUV Motion Planning, Residential Building Comfort SMPC, Underwater Glider Trajectory Tracking) and 6 Not started studies moved to `archive/case-study/`; their plant-to-controller guidance stays in `controller_selection_matrix.md` | - |
| **ROB-1** | Case studies | Robustness (fault sweep + MC + WCET via `case-study/common/RobustnessStats.h`) is done for all C++ studies; Python-only studies have only what `config/analysis.json` provides | MED |
| **PKG-EMB** | Packaging | `CTRL_BUILD_EMBEDDED_ONLY` install is incomplete (`EmbeddedControllers.h` includes `../BasicPID.h`, `../BasicSMC.h`, which pull in `ControllerRegistry.h`) | LOW |
| **R1** | Algorithms | Edge-case contract matrix tests for every controller family | MED |
| **T3** | Algorithms | Full DK-iteration with vector-fitting rational D(jomega) | LOW |

### 6.2 Dropped / frozen (2026-12-16)

`MTL-2` (second MATLAB study), fusion `A3` (distributed MPC), `D2` (Digital Twin Lite) - see 0.2.
`REL` (rebuild `.pyd` in Release) is closed by the 2026-12-16 clean rebuild.

### 6.3 Closed items (history)

| ID | Description | Priority | Status |
|----|-------------|----------|--------|
| **MTL-1** | MATLAB-native studies were being scored against a contract they were never meant to satisfy: `detect_language()` only tests for `sim/main.py` -> Python and `sim/src/main.cpp` -> C++, so `Boiler Control MATLAB` landed as **`undetermined` / `Not started`** despite holding 216 `logs/run_*.csv` and being smoke-verified 27/27 on R2026a. **Resolved by scoping the tracker to C++/Python only** (owner call) rather than by teaching it MATLAB: `is_matlab_study()` now skips them the same way `common/` is skipped, detecting by shape (no `sim/`, plus a `matlab/` dir or any `.m`/`.mlx`/`.slx`/`.mdl` file) so a second MATLAB study is excluded automatically. The generated table carries a scope banner naming what was skipped, and the tool prints it on every run. | **HIGH** | **DONE (2026-07-24)** |
| **ROB-1** | Robustness analysis (fault sweep + Monte Carlo + WCET via `case-study/common/RobustnessStats.h`) beyond the C++ roster | MED | **DONE for all 11 C++ studies (Parts 64/66/71)** -- still open for the Python-only and not-yet-implemented studies |
| **GR-1** | `tools/generate_report.py` `_section_comparison()` raised `KeyError` on any study with zero parseable run rows (every Open-placeholder/Not-started scaffold) -- indexed `df[[...]]` before the `df.empty` guard it fell through to | LOW | **DONE (Part 66)** |
| **AE-WCET** | Aircraft Engine Thermal Management `run_wcet_profile()` + `config/analysis.json`, bringing it in line with every other Python study's `tools/run_analysis.py` hook contract | LOW | **DONE (Part 66)** |
| **C2-NEW** | `Aircraft Engine Thermal Management` -- **Done Part 63**: promoted into the official roster. Added to README.md's and CLAUDE.md's Python-only studies tables (17 -> 18 studies, 7 -> 8 Python-only); controller roster + 4 tribal-knowledge gotchas added to CLAUDE.md. No code changes needed -- already fully implemented and already auto-discovered by `run.py` Phase 6. | -- | Done |
| **B36-3** | Unify NaN-guard across controller fleet -- now **enforced mechanically**, not just by convention: `run.py` **Phase 2** is a NaN-guard scan that fails the run unless every `IController::compute(double)` override leads with a non-finite guard and every `computeVec()` guards before committing an output (`12ace79`, `089387b`). Added because most CI/CD failures were NaN-guard related. Last run: "every compute() override is guarded." | MED | **DONE (post-Part-72)** |
| **TRK-2** | `case_study_tracker.py` 4-tier status detection (Complete / On-going / Open placeholder / Not started) replacing the old file-existence-only 3-tier scheme, which mis-classified untouched `new_case_study.py` scaffolds as "On-going" because the placeholder plant+controller still run and produce real-looking `logs/*.csv` | MED | **DONE (Part 62)** |
| **DOC-1** | Reconcile `docs/PROJECT_MASTER_STATE.md` (was 12 Parts behind CLAUDE.md) and fix stale references repo-wide: `prompt/prompt_enhanced.txt` (removed Part 62, doesn't exist), `docs/audit_report.md` / `docs/roadmap_deployment_frontend.md` (moved to `docs/archived/`), missing mentions of `scripts/`, `benchmark/`, `cheatsheet/` | MED | **DONE (Part 62)** |
| **P26-CS** | Meter-in-meter-out hydraulic case study | HIGH | **DONE (Part 26)** |
| **T1** | Case-study regression tests (Boiler/Solar/Humid) | HIGH | **DONE (Part 33)** |
| **T1-SMISMO** | SMISMO regression tests | HIGH | **DONE (Part 44, recreated)** |
| **M2** | Self-registration registry (`ControllerRegistry`) | HIGH | **DONE (Part 33)** |
| **M3** | `onState()` telemetry + `ControllerMonitor` SPC | MED | **DONE (Part 33)** |
| **A1-A11** | ML/DD algorithm batch (DeePC through DynaController) | HIGH | **DONE (Parts 30-33)** |
| **SMPC** | ScenarioMPC stochastic QP | MED | **DONE (Part 33)** |
| **BO** | BayesianOptimizer GP surrogate | MED | **DONE (Part 33)** |
| **G2** | LQRAdapter factory (`makeLQRController()`) | MED | **DONE (Part 34)** |
| **G3** | ComputationalDelayWrapper | MED | **DONE (Part 34)** |
| **T2** | MIMO nu-gap (subspace chordal distance) | LOW | **DONE (Part 34)** |
| **T4** | MHE state constraints | LOW | **DONE (Part 34)** |
| **T5** | LinearBlend bumpless transfer | LOW | **DONE (Part 34)** |
| **T7** | `compare_controllers.py` IAE/ISE table | LOW | **DONE (Part 34)** |
| **C2-partial** | Active Susp + BuckBoost + DrillString + WindWave + EHFS + Firefighting + BTMS + SurfaceShip + EV6x6 + Stewart case studies | HIGH | **DONE (Parts 37-61)** |
| **DIST-1..5, ANA-1..7, RPT-1, PLT-1, TRK-1, DIST-3** | Distribution/analysis/cross-platform/ROS2 tracks | -- | **DONE (Parts 57E-60)** -- see CLAUDE.md for the full breakdown |

---

## 7. Architectural Decisions Log

| Date | Decision | Rationale |
|------|----------|-----------|
| Pre-Part 1 | Discrete-time only; no continuous-time classes | Embedded deployment target; avoids ODE solver overhead |
| Pre-Part 1 | Single umbrella `ControllerToolbox.h` | Zero-friction include for downstream users |
| Part 1-5 | `IController` interface with `compute(double)` | Uniform swap-in-swap-out for benchmarking |
| Part 10 | `GradientProjectionQP` shared FISTA solver | Deduplication: MPC, GPC, MHE, NMPC, TubeMPC all share one QP core |
| Part 12 | `phaseAt()` fixed to return radians | Was wrongly documented as degrees; breaking fix applied |
| Part 15 | pybind11 `shared_ptr` as 3rd template arg for all IController subclasses | Required for Python GC interop; any bare class causes segfault on GC |
| Part 20 | `AntiWindupWrapper` must NOT wrap `DiscretePID` | PID has built-in Kb anti-windup; double-wrapping corrupts integrator |
| Part 25 | HAL headers commented out of umbrella by default | Avoids RTOS include pollution for desktop users |
| Part 25 | `TubeMPC K` sign: negate MATLAB `lqr()` output | MATLAB returns positive gain for min-norm convention; toolbox uses u = K*(x-x_nom) |
| Part 26 | Case-study controllers wrap `lib/` algos behind per-study `ControllerBase`, NOT `ctrl::IController` | Each plant has different I/O signature; uniform scalar IController forces lossy adapters |
| Part 26 | `AutoGS`/`GainScheduled` `design_fn` uses `makeLQRController()`, not raw `DiscreteLQR` | `DiscreteLQR` is not an `IController`; factory provides `shared_ptr<IController>` |
| Part 33 | `ControllerRegistrations.h` must be included AFTER all other lib/ headers | Meyers-singleton `map_()` must exist before any `addFeature()` call |
| Part 33 | `CTRL_REGISTER_FEATURE` macro placed in headers (not .cpp files) | `inline const bool` fires per-include; `.cpp` placement risks dead-strip in static archives |
| Part 33 | Case-study regression tests use `late_rmse < early_rmse * threshold`, not absolute IAE | Avoids baselines that rot when operating points change; catches divergence and sign flips |
| Part 34 | `makeLQRController()` factory pattern established | Closes G2 gap: LQR can now be used anywhere an `IController` is expected |
| Part 34 | `ComputationalDelayWrapper` warm-up required | First output is 0 (held initialisation); callers must warm up one step before trusting output |
| Part 39 | `CTRL_REGISTER_FEATURE(deepc)` removed from `ControllerRegistrations.h` | DeePC has no runtime feature implementation; false registration was misleading |
| Part 43 | Solar Cooker MRAC gammas must be negative for negative-gain plant | Positive gammas drive theta negative, clamping u to 0; plant free-heats past setpoint |
| Part 44 | SMISMO backpressure P_bd=20 bar is cavitation guard | Overrunning scenario causes pressure drop below P_bd; do not lower below ~5 bar |
| Part 46 | CEP replaces IAE as primary metric for firefighting planner studies | IAE undefined for open-loop trajectory planners; CEP (50th-pctile radial error) is the engineering metric |
| Part 46 | `_drift_sensitivity()` not `wy*t_fall` for lateral drift compensation | Forward-speed drag coupling reduces lateral drift to ~40% of linear estimate at V=50 m/s |
| Part 49 | MMG model SRUKF-identified parameters used directly | Paper (Meng 2025 Table 5) provides 19 identified parameters; re-identification from scratch unnecessary |
| Part 61 | Stewart Platform hinge geometry needs different base/platform half-angles | Equal half-angles make every leg a pure rotation of every other leg -- a genuine Jacobian singularity for vertical load at the home pose, verified empirically across phase/delta combinations |
| Part 62 | `case_study_tracker.py` status detection keys off literal placeholder-template fingerprints, not file existence | A freshly-scaffolded study's placeholder plant (`x' = -a*x + b*u`) and `OpenLoop` controller actually run, producing real-looking `logs/*.csv` -- file-existence checks alone would misclassify an untouched scaffold as "On-going" |
| Part 62 | `docs/PROJECT_MASTER_STATE.md`'s hand-maintained case-study tree (Section 3) replaced with a pointer to `docs/case_study_status.md` | The hand-maintained version had drifted 12 Parts out of date (missing the Stewart study, 8 undiscovered directories, stale controller/run counts); the auto-generated tracker is the single source of truth going forward |
| Part 63 | Promoted `Aircraft Engine Thermal Management` into the official 18-study roster rather than leaving it as a flagged-but-uncounted discovery | It was already fully implemented (real plant + 12 controllers, no placeholder fingerprint) and already auto-discovered by `run.py` Phase 6 - the only gap was documentation, and README.md's intro paragraph had already half-promoted it before this reconciliation, suggesting the promotion was simply left unfinished rather than intentionally deferred |
| Part 64 | Case-study robustness coverage uses a new, independent `case-study/common/RobustnessStats.h` (perturbs real physical plant parameters, reruns the actual nonlinear closed-loop sim) instead of wiring in the existing `lib/RobustnessAnalysis.h` (linearized `StateSpace` Monte Carlo) | `lib/RobustnessAnalysis.h`'s linearized-model Monte Carlo isn't meaningful for the SMC/ADRC/Fuzzy/GA-tuned nonlinear controllers most case studies actually use; `archive/docs/robust_implementation_plan.md`'s own proposed case-study integration path (via `ctrl.monteCarloAnalysis` + a `grey_box_model()` hook) was deliberately not followed for this reason |
| Part 66 | `tools/case_study_tracker.py` excludes `case-study/common/` from its directory scan | `common/` is a shared header-only tooling directory (Part 64's `RobustnessStats.h`), not a case study -- it has no `sim/` and was being mis-classified as "Not started" |
| Part 67 | `DiscreteHinf.cpp` must be built **Release**; Debug/`-O0` on MinGW is unsupported | The TU exceeds the PE/COFF section limit at `-O0` ("too many sections"). Workaround if a Debug build is genuinely needed: `-Wa,-mbig-obj`. Found while adding `ResonantController` |
| Part 67 | `NotchFilter` and `PhaseLockedLoop` are standalone classes, **not** `IController` subclasses (unlike `ResonantController`, which is) | Neither maps onto a scalar `compute(error) -> u` control law -- a notch is a signal-conditioning filter and a PLL is a phase estimator; forcing them onto `IController` would have required a lossy, meaningless error argument |
| Part 70 | `ALGORITHM_ROADMAP_PHASE3.md` is a planning reference, not 32 approved specs -- each item gets its own design spec under `docs/superpowers/specs/` before implementation | Class sketches in the roadmap are directional (sized to scope effort and identify reuse), not committed APIs; two items (`ComplexVectorFit`, subspace-ID variants) had their specs materially corrected after prototype verification, which would have shipped as a wrong API had the sketch been treated as binding |
| Part 72 | DT1 code generation emits **flat C** (free `generateControllerC()` overloads -> `GeneratedCode{header, source}`), with no `ControllerCodeGenerator` class and no inheritance in the emitted code | On the target MCU exactly one controller is compiled in; a class/vtable would cost indirection and code size for zero benefit. The emitted unit is a plain `controller_step()`/`controller_reset()` pair |
| Part 72 | DT1 scope narrowed to **step-based** controllers only (`DiscretePID`, `DiscreteSMC`, `DiscreteLeadLag`) | Only fixed single-pass O(1) updates translate to flat C without dragging in a solver; `FuzzyPD`/`FuzzyPID` and every predictive controller (MPC/GPC/NMPC/TubeMPC) need iteration or a QP and are explicitly out of scope (`96ebd09`) |
| post-Part-72 | NaN-guard compliance became a **hard `run.py` gate** (Phase 2) rather than a review-time convention | Most CI/CD failures traced back to an unguarded `compute()`; a mechanical scan catches it before the compile phase instead of at case-study runtime (`12ace79`) |
| 2026-07-12 | **MATLAB pivot:** do *not* recreate the `lib/` core in MATLAB. `MATLAB/+ctrl/` is frozen/deprecated; `MATLAB/+ctrlanalysis/` stays. New MATLAB work = **separate MATLAB-native case studies** built on the R2026a toolboxes | With Control System / MPC / Robust Control / System ID / Optimization / Fuzzy toolboxes installed, hand-porting ~90 classes duplicates `dlqr`/`kalman`/`c2d`/`quadprog`/`mixsyn`/`n4sid`. The value is native re-simulation per study, not a `+ctrl` re-expression of `lib/`. Owner call, recorded in `MATLAB/HANDOFF.md` Section 0 |
| 2026-07-12 | A MATLAB study is a **self-contained twin** with its own `config/`, `matlab/`, and `logs/` -- it never writes into the C++ study's `logs/` | Non-destructive by design: the C++ and MATLAB Boiler studies must stay independently reproducible, and the report pipeline discovers each as a distinct study with no Python changes provided the 23-column telemetry + `mc_summary` schemas are honoured |
| 2026-07-24 | `tools/case_study_tracker.py` is **scoped to C++ and Python studies only**; MATLAB-native studies are excluded (`is_matlab_study()`), not classified | Owner call. Every axis the tracker reports -- language, 4-tier status, placeholder-scaffold fingerprinting -- is defined in terms of a `sim/` framework that `run.py` builds and runs; a MATLAB study has no `sim/` and is driven by hand via `run_all.m`, so including it means scoring it against a contract it was never meant to satisfy (it read `undetermined`/`Not started` while holding 216 runs). Teaching the tracker MATLAB was rejected as the alternative: it would have made the tool responsible for a pipeline it does not drive. Detection is by shape (no `sim/`, plus `matlab/` or a `.m`/`.mlx`/`.slx`/`.mdl` file), so MTL-2's second study is excluded automatically; the generated table states the exclusion so it can't be mistaken for an oversight |
| Part 73 | Duplicated case-study composition patterns promoted into `lib/` classes (`CascadeController`, `DisturbanceObserverController`, `TwoDOFController`, `LearningFeedforwardController`, `FuzzySlidingModeController`) | Ten studies carried byte-identical hand-rolled blocks; each class composes existing ones, no control law re-derived |
| 2026-07-25 | `NetworkChannel` is a header-only **simulated** transport, not real sockets | Real network I/O is a deployment concern; simulated latency/jitter/loss is what the control demos need (also the DT3 rejection rationale) |
| Part 74 | `CTRL_BUILD_TESTS` defaults ON only when the repo is the top-level project; `pip install .` ships only the `python` install component | `add_subdirectory`/`FetchContent`/pip consumers should get the library alone, not ~190 test/example targets |
| 2026-12-16 | **Scope cut:** active tracks = algorithms, case studies, packaging, docs. Server/PLC fusion demos and MATLAB studies **frozen** (code kept, no new work); `MTL-2`, `A3`, `D2` dropped | Owner call - too many parallel workstreams that felt detached. Freezing (not deleting) keeps everything reversible and keeps `run.py` exercising the frozen code |
| 2026-12-16 | **One living status page** (this file); every other doc points here instead of restating counts | Hand-copied counts drifted three times |
| 2026-12-16 | **One file per class *or per family*** (extends the `DiscreteSMC.h` / `ControllerTuner.h` precedent); old per-class headers of merged families are removed, not forwarded; a feature flag is always a file boundary | Owner wants fewer small files; all examples use the umbrella header, so removal only touches lib internals, 3 binding/test includes, and docs |
| 2026-12-16 | `*.bat`/`*.cmd` forced to CRLF via `.gitattributes` | An LF-only `compile.bat` (since 2026-09-03) made cmd.exe mis-parse it (`setlocal` -> `tlocal`), silently blocking every `run.py` since |
| 2026-12-17 | **`archive/`** at the repo root holds retired material (shipped plans/specs, superseded reports, dead generated output); `docs/archived/` folded into it. Moved files keep their relative path under `archive/`; living docs are relinked, the history journal is not | Owner call: keep the working tree lean without deleting history. Running code (frozen tracks included) moves only by explicit decision, since it changes the build and `run.py` counts. Rules: [`archive/README.md`](../archive/README.md) |
| 2026-12-17 | **MPC-PHI fixed to match the docs** (`Phi` = step response) rather than the docs changed to the pulse model; studies whose MPC regressed were retuned or remodelled one by one, never by loosening a test | Owner call 2026-12-16. The pulse model planned as if every move vanished after one sample |
| 2026-12-18 | **One FOPDT IMC rule** - `FOPDTIdentifier::imcTuning` adopts `StepResponseTuner`'s (`PIDTuningRule::IMC`) Kp; a Catch2 test pins both APIs to identical Kp/Ki/Kd. Each API keeps its own N, Kb and limit conventions | Owner call (LEAN-2): one rule name, one set of gains. The dropped form is the more aggressive published variant |
| 2026-12-18 | **GCC Release builds use `-O2`**, not CMake's default `-O3`; opt-out `CTRL_RELEASE_O3`. Section garbage collection (`--gc-sections`) rejected | Measured (Section 4): `.pyd` -15.4%, results bit-identical, MPC/QP no slower. GC added 0.06%. Scoped to GCC, the only compiler measured |
| 2026-12-17 | `DiscreteMPC::computeRefPreview` - a separately named method (not a `computeRef` overload: both would take an `Eigen::VectorXd`), row `i` = `r[k+1+i]`, short previews hold the last row (MATLAB `mpcmove` convention) | Owner call after four other PCM fixes failed; a known reference schedule needs preview |
| 2026-12-21 | **No dedicated dynamic-inversion class** - DEBT-DI closed by re-tagging the docs: `invertTransferFunction` -> `tf2ss` -> `FeedforwardController` (exact) and `designZPETC` (delayed / NMP) compose the capability. A wrapper with look-ahead (`r[k+d]`, like `computeRefPreview`) and nonlinear NDI were both rejected for now | Owner call (Option A). Reaffirms the 2026-06-26 "No new class" decision; the item stayed open only because the deep-dive tag was never updated. Look-ahead would be new capability, not debt; NDI overlaps `FeedbackLinearisationController` and roadmap `NC5` |

---

## 8. Next Immediate Steps

1. **ALG-P4** - `DT2` (RT profiling beyond WCET) is next in roadmap order; spec first.
2. **PKG-EMB** - make the embedded-only install self-contained.

---

## 9. Update Protocol

At the end of every major iteration, update **sections 0, 1, 6, 7, and 8** of this document:
- Section 0: track states, next items, tech-debt table
- Section 1: new passing counts (always run `run.py` first to get actual numbers)
- Section 6: close finished items, add new discoveries
- Section 7: append new architectural decisions
- Section 8: rewrite next steps for the current phase

Also update `docs/cumulative_bug_report.md` (Part 45+ active log) and `CLAUDE.md` (the
canonical session guide). **Do not copy exact counts into any other doc** - CLAUDE.md, README,
handoff.md and index.md carry approximate figures plus a link here, by design (2026-12-16). `prompt/` holds task-specific templates (e.g. `make_case_study_cpp.md`,
`audit_project.md`), not a running session-history file -- there is no single "full handoff" file
to update; `prompt/handoff_prompt61.md` is a dated snapshot, not a living document.

---

*Last updated: 2026-12-16 - consolidated into the living dashboard; scope cut to 4 active tracks.*
