# Algorithm Backlog (Phase 4+ candidates)

Written 2026-06-22. Source: an external feature wishlist comparing this toolbox against
commercial offerings (MATLAB Control System / Robust Control Toolboxes), ~50 items across
11 categories. Every item below was cross-checked against `lib/` (80 headers as of this
writing) before being kept - items already implemented are marked **DONE** with the file
that covers them, not carried forward as backlog. This is a candidate list for scoping
*future* phases one at a time (the way `archive/docs/ALGORITHM_ROADMAP_PHASE2.md` scoped DAE->grey-box->
hybrid models, and the way [archive/docs/superpowers/specs/2026-06-22-frequency-domain-analysis-plots-design.md](../archive/docs/superpowers/specs/2026-06-22-frequency-domain-analysis-plots-design.md)
scoped classical frequency-domain plots) - not a commitment to build all of it, and not full
designs. Each entry is a one-line pointer, not a spec; brainstorm it properly before building.

**Shipped:** classical frequency-domain plots (Bode, Nyquist, Nichols, root locus,
singular-value) - Phase 4 Iteration 1, see
[2026-06-22-frequency-domain-analysis-plots-handoff.md](../archive/docs/superpowers/specs/2026-06-22-frequency-domain-analysis-plots-handoff.md).

**Shipped:** frequency-domain system identification (Levy's method,
`FreqDomainIdentifier::fitLevy`) - Phase 4 Iteration 2, see
[2026-06-22-frequency-domain-identification-handoff.md](../archive/docs/superpowers/specs/2026-06-22-frequency-domain-identification-handoff.md).

**Shipped:** Resonant Controller, Notch Filter, Phase-Locked Loop (the entire former
"Additional Controller Types" section), see
[2026-06-24-resonant-notch-pll-controllers-design.md](../archive/docs/superpowers/specs/2026-06-24-resonant-notch-pll-controllers-design.md).

**Shipped:** `ALGORITHM_ROADMAP_PHASE3.md` Phase 1 (9 designs: EF1, RC1, NC1, NC2, NC4, SI5,
SI2, FD1, MO2), see [2026-06-24-small-foundational-utilities-design.md](../archive/docs/superpowers/specs/2026-06-24-small-foundational-utilities-design.md),
[2026-06-24-hinf-filter-design.md](../archive/docs/superpowers/specs/2026-06-24-hinf-filter-design.md),
[2026-06-24-lft-system-design.md](../archive/docs/superpowers/specs/2026-06-24-lft-system-design.md),
[2026-06-24-nonlinear-control-trio-design.md](../archive/docs/superpowers/specs/2026-06-24-nonlinear-control-trio-design.md),
and [2026-06-24-hammerstein-wiener-design.md](../archive/docs/superpowers/specs/2026-06-24-hammerstein-wiener-design.md).

**Roadmap:** every item below is sequenced into 5 value/ROI-ordered phases (32 designs covering
all 35 open lines, 9 shipped so far) in [docs/ALGORITHM_ROADMAP_PHASE3.md](ALGORITHM_ROADMAP_PHASE3.md)
- goal, class sketch, reused components, effort estimate, and Catch2 test plan per item. Treat
this file as the dedup source of truth and that document as the sequencing/scoping layer on top
of it.

---

## Already done (removed from backlog, kept here so this doesn't get re-proposed)

| Wishlist item | Covered by |
|---|---|
| Model Reference Adaptive Control (MRAC) | `lib/AdaptiveControllers.h` |
| Feedback Linearization | `lib/NonlinearControllers.h` |
| SINDy (Sparse Identification of Nonlinear Dynamics) | `lib/SINDy.h` |
| Repetitive Control | `lib/PeriodicControllers.h` |
| Gaussian Process residual models | `lib/GaussianProcessModels.h`, `lib/GaussianProcessModels.h` |
| Disk Margin Analysis | `lib/SystemAnalysis.h` (`calculateDiskMargin`, Seiler/Packard/Gahinet 2020) |
| Time-domain analysis (rise/overshoot/settle/IAE/RMS) | `tools/metrics.py` |
| Worst-case / uncertain-system analysis (partial) | `lib/WorstCaseSearch.h` (CMA-ES), `lib/LyapunovRobustness.h` (polytopic uncertainty) - covers worst-case search and common-Lyapunov robustness; a general parametric-uncertainty (LFT) *representation* is still open, see Robust Control below |
| MHE nonlinear/constrained variants (partial) | `lib/MovingHorizonEstimator.h` already has polytopic inequality constraints (`../archive/docs/ALGORITHM_ROADMAP_PHASE2.md` E4) |
| Sanathanan-Koerner iteration / Vector Fitting (partial) | `lib/FrequencyDomainFit.h` implements SK iteration and real-pole Vector Fitting (Gustavsen & Semlyen 1999), but only for fitting a *real positive magnitude* profile (no phase) to a *real-pole* filter, built for `DiscreteHinf::solveMuSyn`'s D-scaling fits - not general complex-response identification. See "Frequency-Domain Identification Extensions" below for what's still open. |
| Frequency-domain identification | `lib/FrequencyDomainFit.h` (`fitLevy`, Levy 1959 linearised least-squares fit of a full complex frequency response to a `TransferFunction`) - Phase 4 Iteration 2. SK-iteration and complex-pole-pair generalizations are deliberately deferred, see "Frequency-Domain Identification Extensions" below. |
| Dynamic programming / value iteration | `lib/ValueIterationSolver.h` - grid-based synchronous value iteration, n<=3-4 states (Phase 4 OC2). |
| Linear-programming-based control | `lib/LPSolver.h` (two-phase simplex, Bland's rule) + `lib/LPMPC.h` (SISO L1-cost linear MPC) - Phase 4 OC4. Min-time/free-horizon control and MIMO are explicitly out of scope; see the design doc. |
| Code generation (C/C++ from controller design) | `lib/CodeGenC.h`/`.cpp` - flat, dependency-free C99 emission (no class/inheritance, matching the target's one-controller-one-corrector MCU constraint) for a single tuned `DiscretePID`/`DiscreteSMC` (first-order)/`DiscreteLeadLag` ("step-based": single-pass, O(1), no internal loop), with an optional `AntiWindupWrapper`-equivalent corrector fused inline - Phase 4 DT1. `FuzzyPD`/`FuzzyPID` (iterative CoG grid search per step), `DiscreteMPC` (iterative QP solve per step), `float` emission, and Python bindings for the generator are explicitly out of scope for CPU-cycle/memory predictability on constrained MCU targets; see the design doc. |
| H2 synthesis | `lib/DiscreteH2.h`/`.cpp` - discrete LQG separation-principle solve (two DAREs via `DiscreteLQR::solveDARE`, the "Riccati-based shortcut" this entry once said H2 needed instead of an LMI solver). Requires D11=0/D22=0 generalised plants (full D11!=0 loop-shifting support still open, see Robust Control below). Bound in `bindings/advanced_bindings.cpp` (`ctrl.DiscreteH2`), exercised by `examples/ex88_h2_synthesis.cpp`. |
| Structured H-infinity (fixed order/structure) | `DiscreteHinf::solveStructured()` in `lib/DiscreteHinf.h`/`.cpp` - CMA-ES (`AutoTuner`) direct search over a caller-supplied fixed-order parameterisation, exactly the non-LMI approach this entry predicted. **Caveat:** implemented but has no test/binding/example coverage yet (unlike `solve()`/`solveMuSyn()`) - verify behaviour before relying on it. |
| Mu-synthesis / structured-uncertainty analysis (partial) | `lib/MuAnalysis.h` (`UncertaintyStructure`/`computeMu`/`peakMu`/`robustStabilityRadius`, D-scaling upper bound on the structured singular value) plus `DiscreteHinf::solveMuSyn()` (DK-iteration). Covers the canonical block-diagonal multiplicative-output-uncertainty M-Delta loop; a general arbitrary P-Delta LFT interconnection builder is still open, see "General parametric-uncertainty representation (LFT)" below. |
| Resonant controllers | `lib/PeriodicControllers.h`/`.cpp` (`IController`, Tustin-prewarped biquad) - `examples/ex89_resonant_controller.cpp`. |
| Notch filters | `lib/SignalConditioning.h`/`.cpp` - `examples/ex90_notch_filter.cpp`. |
| Phase-locked loop (PLL) | `lib/SignalConditioning.h`/`.cpp` - `examples/ex91_phase_locked_loop.cpp`. |
| Correlation-based identification | `lib/CorrelationID.h`/`.cpp` (cross-correlation impulse-response estimation + PRBS generator) - Phase 3 SI2, `examples/ex92_correlation_id.cpp`. See [2026-06-24-small-foundational-utilities-design.md](../archive/docs/superpowers/specs/2026-06-24-small-foundational-utilities-design.md). |
| Nelder-Mead simplex | `lib/Optimizers.h` (header-only, shares `AutoTuner::CostFn`/`TunerResult`) - Phase 3 MO2, `examples/ex93_nelder_mead.cpp`. See [2026-06-24-small-foundational-utilities-design.md](../archive/docs/superpowers/specs/2026-06-24-small-foundational-utilities-design.md). |
| Generalize SK iteration to full complex-response fitting | `lib/FrequencyDomainFit.h`/`.cpp` (iteratively-reweighted Levy fit; also added `FreqDomainIdentifier::buildLevySystem`/`fitRMSE` as shared, weight-parameterized helpers) - Phase 3 FD1, `examples/ex94_sk_complex_fit.cpp`. See [2026-06-24-small-foundational-utilities-design.md](../archive/docs/superpowers/specs/2026-06-24-small-foundational-utilities-design.md). |
| H-infinity filter | `lib/HinfFilter.h`/`.cpp` (bordered-Riccati H-infinity state filter; promoted `DiscreteHinf::solveHinfDARE` to public for reuse) - Phase 3 EF1, `examples/ex95_hinf_filter.cpp`. See [2026-06-24-hinf-filter-design.md](../archive/docs/superpowers/specs/2026-06-24-hinf-filter-design.md). |
| General parametric-uncertainty representation (LFT) | `lib/LFTSystem.h`/`.cpp` (arbitrary multi-block `Delta` placement via `LFTChannelMap`, channel-gather onto an open-loop `StateSpace`) - Phase 3 RC1, `examples/ex96_lft_system.cpp`. See [2026-06-24-lft-system-design.md](../archive/docs/superpowers/specs/2026-06-24-lft-system-design.md). |
| Backstepping | `lib/NonlinearControllers.h`/`.cpp` (`IController`, N-stage recursive Lyapunov design) - Phase 3 NC1, `examples/ex97_backstepping.cpp`. See [2026-06-24-nonlinear-control-trio-design.md](../archive/docs/superpowers/specs/2026-06-24-nonlinear-control-trio-design.md). |
| Passivity-based control | `lib/NonlinearControllers.h`/`.cpp` (`IController`, PD+ energy-shaping/damping-injection regulation) - Phase 3 NC2, `examples/ex98_passivity_based.cpp`. See [2026-06-24-nonlinear-control-trio-design.md](../archive/docs/superpowers/specs/2026-06-24-nonlinear-control-trio-design.md). |
| Direct Lyapunov redesign / CLF synthesis | `lib/NonlinearControllers.h`/`.cpp` (`IController`, Sontag's universal formula) - Phase 3 NC4, `examples/ex99_clf_controller.cpp`. See [2026-06-24-nonlinear-control-trio-design.md](../archive/docs/superpowers/specs/2026-06-24-nonlinear-control-trio-design.md). |
| Hammerstein-Wiener models | `lib/HammersteinWienerIdentifier.h`/`.cpp` (alternating linear/nonlinear least squares; batch-ARX helper + approximate-inverse refresh for Wiener) - Phase 3 SI5, `examples/ex100_hammerstein_wiener.cpp`. See [2026-06-24-hammerstein-wiener-design.md](../archive/docs/superpowers/specs/2026-06-24-hammerstein-wiener-design.md). |
| Minimum-variance control / STR, adaptive pole placement, self-tuning regulators (merged) | `lib/SelfTuningRegulator.h`/`.cpp` (`IController`, RLS identification + selectable minimum-variance/pole-placement control law) - Phase 3 OC1, `examples/ex101_self_tuning_regulator.cpp`. See [2026-06-25-adaptive-identification-design.md](../archive/docs/superpowers/specs/2026-06-25-adaptive-identification-design.md). |
| Maximum Likelihood / MAP identification | `lib/MLEIdentifier.h`/`.cpp` (batch ARX fit maximizing Gaussian or Laplace likelihood, optional Gaussian prior/MAP) - Phase 3 SI1, `examples/ex102_mle_identification.cpp`. See [2026-06-25-adaptive-identification-design.md](../archive/docs/superpowers/specs/2026-06-25-adaptive-identification-design.md). |
| Set-membership estimation | `lib/SetMembershipEstimator.h`/`.cpp` (ellipsoidal bounded-error state estimation, S-procedure outer-bounding predict/update) - Phase 3 EF2, `examples/ex103_set_membership_estimation.cpp`. See [2026-06-25-estimation-extensions-design.md](../archive/docs/superpowers/specs/2026-06-25-estimation-extensions-design.md). |
| Particle filter variants (auxiliary, Rao-Blackwellized) | `lib/ParticleFilter.h`/`.cpp` (`ParticleFilterV2`; `ParticleFilter`'s `predict`/`update`/`step`/`resample` made virtual to support it) - Phase 3 EF3, `examples/ex104_particle_filter_variants.cpp`. See [2026-06-25-estimation-extensions-design.md](../archive/docs/superpowers/specs/2026-06-25-estimation-extensions-design.md). |
| Multi-objective (Pareto) optimization | `lib/NSGA2.h`/`.cpp` (NSGA-II: fast non-dominated sort + crowding distance) - Phase 3 MO1, `examples/ex105_nsga2.cpp`. See [2026-06-25-optimization-extensions-design.md](../archive/docs/superpowers/specs/2026-06-25-optimization-extensions-design.md). |
| General nonlinear constrained tuning | `lib/ConstrainedTuning.h`/`.cpp` (`tuneConstrained`, exterior-penalty wrapper around any `CostFn`-based optimizer) - Phase 3 MO3, `examples/ex106_constrained_tuning.cpp`. See [2026-06-25-optimization-extensions-design.md](../archive/docs/superpowers/specs/2026-06-25-optimization-extensions-design.md). |
| Fault-tolerant control reconfiguration | `lib/FaultTolerance.h`/`.cpp` + `lib/FaultTolerance.h`/`.cpp` (heuristic residual-based fault classifier driving `ControllerStack`'s active entry) - Phase 3 DT4, `examples/ex107_ftc_supervisor.cpp`. See [2026-06-25-ftc-reconfiguration-design.md](../archive/docs/superpowers/specs/2026-06-25-ftc-reconfiguration-design.md). |

**Shipped:** `ALGORITHM_ROADMAP_PHASE3.md` Phase 2 (7 designs: OC1, SI1, EF2, EF3, MO1, MO3, DT4),
see [2026-06-25-adaptive-identification-design.md](../archive/docs/superpowers/specs/2026-06-25-adaptive-identification-design.md),
[2026-06-25-estimation-extensions-design.md](../archive/docs/superpowers/specs/2026-06-25-estimation-extensions-design.md),
[2026-06-25-optimization-extensions-design.md](../archive/docs/superpowers/specs/2026-06-25-optimization-extensions-design.md),
and [2026-06-25-ftc-reconfiguration-design.md](../archive/docs/superpowers/specs/2026-06-25-ftc-reconfiguration-design.md).

| Direct NN controller architectures | `lib/NeuralControllers.h`/`.cpp` (generic feedforward forward-pass core, arbitrary depth/activation, offline-weight import) - Phase 3 ML1, `examples/ex108_neural_network_controller.cpp`. See `docs/cumulative_bug_report.md` Part 69. |
| Full neural-network adaptive control | `lib/AdaptiveControllers.h`/`.cpp` (inherits ML1; online output-layer adaptation via Lyapunov + sigma-modification, mirroring `MRACController`) - Phase 3 ML2, `examples/ex109_nn_adaptive_control.cpp`. See `docs/cumulative_bug_report.md` Part 69. |
| Nonlinear Internal Model Control | `lib/NonlinearControllers.h`/`.cpp` (nonlinear analogue of `SmithPredictor`'s model-in-the-loop structure; parallel one-step model + inverse + mismatch feedback) - Phase 3 NC3, `examples/ex110_nonlinear_imc.cpp`. See `docs/cumulative_bug_report.md` Part 69. |
| NARMAX | `lib/NARMAXIdentifier.h`/`.cpp` (polynomial NARMAX via Orthogonal Forward Regression / Error Reduction Ratio term selection, Extended Least Squares for noise terms) - Phase 3 SI4, `examples/ex111_narmax.cpp`. See `docs/cumulative_bug_report.md` Part 69. |
| MOESP / CVA (subspace ID variants) | `lib/SubspaceID.h`/`.cpp` (`SubspaceMethod` enum + `subspaceID()`; `n4sid()` becomes a delegating one-liner at `SubspaceMethod::MOESP`) - Phase 3 SI3, `examples/ex112_subspace_id_variants.cpp`. See [2026-06-25-subspace-id-variants-design.md](../archive/docs/superpowers/specs/2026-06-25-subspace-id-variants-design.md). |
| GP-MPC (combined) | `lib/GaussianProcessModels.h`/`.cpp` (inherits `NonlinearMPC`; tightens input bounds per RTI step proportional to `GPResidualModel`'s predicted variance, via a new protected `tightenStepBounds()` hook added to `NonlinearMPC`) - Phase 3 ML3, `examples/ex113_gp_mpc.cpp`. See [2026-06-25-gp-mpc-design.md](../archive/docs/superpowers/specs/2026-06-25-gp-mpc-design.md). |
| Complex-conjugate-pole Vector Fitting | `lib/FrequencyDomainFit.h`/`.cpp` (generalizes `VectorFitting`'s pole-relocation SK loop to a complex magnitude+phase target with complex-conjugate pole pairs; explicit pole/residue diagnostics) - Phase 3 FD2, `examples/ex114_complex_vector_fit.cpp`. See [2026-06-25-complex-vector-fit-design.md](../archive/docs/superpowers/specs/2026-06-25-complex-vector-fit-design.md). |

**Shipped:** `ALGORITHM_ROADMAP_PHASE3.md` Phase 3 **complete** (7 designs: ML1, ML2, NC3, SI4,
SI3, ML3, FD2), see `docs/cumulative_bug_report.md` Part 69,
[2026-06-25-subspace-id-variants-design.md](../archive/docs/superpowers/specs/2026-06-25-subspace-id-variants-design.md),
[2026-06-25-gp-mpc-design.md](../archive/docs/superpowers/specs/2026-06-25-gp-mpc-design.md), and
[2026-06-25-complex-vector-fit-design.md](../archive/docs/superpowers/specs/2026-06-25-complex-vector-fit-design.md).

---

## Robust Control

H2 synthesis and structured Hinf are **done** - see the "Already done" table above
(`lib/DiscreteH2.h`, `DiscreteHinf::solveStructured()`); neither ended up needing an LMI solver,
matching this section's original prediction that a Riccati shortcut / CMA-ES search would do.
What's left:

| Item | Notes |
|---|---|
| LMI solver (feasibility / cost-min / generalized eigenvalue-min) | No SDP solver exists in `lib/` today (`GradientProjectionQP` is QP, not SDP). With H2 and structured-Hinf both solved without it, the remaining motivation is purely for problems that genuinely need a convex LMI formulation (e.g. multi-objective Hinf/H2 mixed synthesis) - lower priority than originally scoped. |

General parametric-uncertainty representation (LFT) is **done** - see the "Already done" table above (`lib/LFTSystem.h`).

## Nonlinear Control

Backstepping, passivity-based control, direct Lyapunov redesign / CLF synthesis, and nonlinear
Internal Model Control are **done** - see the "Already done" table above
(`lib/NonlinearControllers.h`: `BacksteppingController`, `PassivityBasedController`, `CLFController`,
`NonlinearIMC`). What's left:

| Item | Notes |
|---|---|
| Globally Linearizing Control (GLC) | Niche/rare in practice - low priority. |

## System Identification

Correlation-based identification, Hammerstein-Wiener models, Maximum Likelihood / MAP
identification, NARMAX, and MOESP/CVA subspace ID variants are **done** - see the "Already
done" table above (`lib/CorrelationID.h`, `lib/HammersteinWienerIdentifier.h`,
`lib/MLEIdentifier.h`, `lib/NARMAXIdentifier.h`, `lib/SubspaceID.h`). Nothing left in this
category.

## Frequency-Domain Identification Extensions (follow-ups to Phase 4 Iteration 2)

`FreqDomainIdentifier::fitLevy` (Phase 4 Iteration 2,
[2026-06-22-frequency-domain-identification-design.md](../archive/docs/superpowers/specs/2026-06-22-frequency-domain-identification-design.md))
ships only Levy's method, fitting a full complex frequency response (magnitude + phase) to an
arbitrary `TransferFunction`. Two related algorithms were deliberately deferred rather than
shipped as stubbed/non-functional code, per this repo's "no half-finished implementations"
rule - **note both already exist in a narrower form** (see the "Already done" table above:
`lib/FrequencyDomainFit.h`, real-pole/magnitude-only, built for `DiscreteHinf::solveMuSyn`):

Generalizing SK iteration to full complex-response fitting, and complex-conjugate-pole Vector
Fitting, are both **done** - see the "Already done" table above (`lib/FrequencyDomainFit.h`,
`lib/FrequencyDomainFit.h`). No items remain open in this category.

## Optimal Control

Minimum-variance control / self-tuning regulator, dynamic programming / value iteration, and
linear-programming-based control are **done** - see the "Already done" table above
(`lib/SelfTuningRegulator.h`, `lib/ValueIterationSolver.h`, `lib/LPSolver.h` + `lib/LPMPC.h`).
What's left:

| Item | Notes |
|---|---|
| Dual control | Actively explores to reduce uncertainty - research-grade, niche; low priority. |

## Adaptive Control

Adaptive pole placement, self-tuning regulators, and full neural-network adaptive control are
**done** - see the "Already done" table above (`lib/SelfTuningRegulator.h`, merged with
minimum-variance control under OC1; `lib/AdaptiveControllers.h`). What's left:

| Item | Notes |
|---|---|
| Reinforcement-learning-based adaptive control | `DynaController` (Dyna-style MBRL) and `CEMController` are lightweight; a full RL-policy controller is a larger, separate effort (see Deep RL below - same gap, two wishlist entries). |

## Advanced Estimation & Filtering

H-infinity filter, set-membership estimation, and particle filter variants are **done** - see
the "Already done" table above (`lib/HinfFilter.h`, `lib/SetMembershipEstimator.h`,
`lib/ParticleFilter.h`'s `ParticleFilterV2`). Nothing left in this category.

## Machine Learning Integration

Direct neural-network controller architectures and GP-MPC are **done** - see the "Already
done" table above (`lib/NeuralControllers.h`, `lib/GaussianProcessModels.h`). What's left:

| Item | Notes |
|---|---|
| Deep reinforcement learning | Explicitly deferred already in `../archive/docs/ALGORITHM_ROADMAP_PHASE2.md` ("Full RL framework... no C++ RL core needed" - Python example only, same reasoning likely applies here). |

## Deployment & Real-Time Tools

*Kept here only as a marker - these are about embedded/deployment targets specifically, which
the frequency-domain-plots phase intentionally stepped outside of. Re-evaluate scope before
picking these up.*

| Item | Notes |
|---|---|
| Real-time profiling beyond WCET | `tools/wcet_report.py` covers worst-case execution time; finer-grained profiling is open. |
| Distributed / networked control | `ComputationalDelayWrapper` handles a single fixed delay; multi-node/networked control is a different problem. |

Fault-tolerant control reconfiguration is **done** - see the "Already done" table above
(`lib/FaultTolerance.h`, `lib/FaultTolerance.h`).

## Multi-Objective & Constrained Optimization

Nelder-Mead simplex, multi-objective (Pareto) optimization, and general nonlinear constrained
tuning are **done** - see the "Already done" table above (`lib/Optimizers.h`, `lib/NSGA2.h`,
`lib/ConstrainedTuning.h`). Nothing left in this category.
