#pragma once
/**
 * @file NonlinearControllers.h
 * @brief Model-based nonlinear state-feedback controllers: FeedbackLinearisationController,
 *        BacksteppingController, PassivityBasedController, CLFController and NonlinearIMC.
 *
 * One family file (2026-12-16 lean-lib consolidation; replaces FeedbackLinearisation.h,
 * BacksteppingController.h, PassivityBasedController.h, CLFController.h and NonlinearIMC.h).
 * All five are IController subclasses driven by user-supplied model callbacks
 * (std::function); each class keeps its own documentation block below.
 */
#include "IController.h"
#include "Features.h"
#include <Eigen/Dense>
#include <functional>
#include <memory>
#include <vector>

namespace ctrl {

// =============================================================================================
// FeedbackLinearisation
// =============================================================================================

/**
 * @brief Discrete-time feedback linearisation controller (SISO, relative degree 1).
 *
 * Implements exact feedback linearisation for a continuous-time nonlinear system of the
 * affine-in-control form:
 * @code
 *   xdot = f_drift(x) + g_gain(x) . u       (continuous-time, relative degree 1)
 *   y = C.x   (or any scalar output)
 * @endcode
 *
 * The control law:
 * @code
 *   u[k] = clamp( (v[k] - f(x[k], u[k-1])) / g(x[k], u[k-1]),  uMin, uMax )
 * @endcode
 *
 * where v[k] is the "virtual control" computed by an inner linear IController (e.g., PID)
 * on the tracking error `e = r - y`.  After the nonlinear terms are cancelled the closed-loop
 * dynamics seen by the inner controller are approximately those of an integrator chain, which
 * can be stabilised with a simple pole-placement or PID inner loop.
 *
 * @par Feasibility conditions
 *  - **Relative degree 1**: the control input u appears in the first time derivative of y.
 *    If relative degree > 1, cascade the FL with an integrator or use backstepping.
 *  - **Minimum phase**: the zero dynamics (dynamics when y=0) must be asymptotically stable.
 *    Unstable zeros cause internal states to grow even when y tracks the reference.
 *  - **g(x) != 0** across the operating region. The `regularisationEps` parameter prevents
 *    division by zero when g is near zero; choose it smaller than the minimum expected |g|.
 *  - Full state x[k] must be available each step (measured or estimated via EKF/UKF/MHE).
 *    Call `setState(x)` before each `compute()`.
 *
 * @par Usage
 * @code
 *   // System: xdot = -x^3 + u  (f = -x^3, g = 1)
 *   auto f = [](const Eigen::VectorXd& x, double) { return -x(0)*x(0)*x(0); };
 *   auto g = [](const Eigen::VectorXd&, double)   { return 1.0; };
 *
 *   ctrl::PIDParams pp; pp.Kp = 5.0; pp.Ki = 2.0;
 *   auto inner = std::make_shared<ctrl::DiscretePID>(pp, Ts);
 *
 *   ctrl::FLParams flp; flp.uMin = -20.0; flp.uMax = 20.0;
 *   ctrl::FeedbackLinearisationController fl(f, g, inner, flp, Ts);
 *
 *   // Simulation loop
 *   Eigen::VectorXd x(1); x(0) = 0.0;
 *   for (int k = 0; k < N; ++k) {
 *       fl.setState(x);                       // inject current state
 *       double u = fl.compute(ref - x(0));    // error = r - y
 *       x(0) += Ts * (-x(0)*x(0)*x(0) + u);  // Euler integration (plant)
 *   }
 * @endcode
 *
 * @warning Perfect cancellation relies on an exact model for f and g.  Model error enters
 *   as an unmatched disturbance in the inner-loop error dynamics.  For robustly uncertain
 *   plants, use SMC (DiscreteSMC) or ADRC (DiscreteADRC) instead.
 */

/** @brief Tuning parameters for FeedbackLinearisationController. */
struct FLParams
{
    double uMin              = -1.0e6; ///< Lower saturation limit on the physical control u [engineering units].
    double uMax              =  1.0e6; ///< Upper saturation limit on the physical control u.
    double regularisationEps =  1.0e-6; ///< Minimum |g| before clamping: u = (v-f) / max(|g|, eps).
};

/**
 * @brief Feedback linearisation controller - SISO, relative degree 1.
 *
 * Implements `IController` so it can be used inside `ControllerStack` or passed to any
 * tuner or metric that accepts `IController` references.
 */
class FeedbackLinearisationController : public IController
{
public:
    /** @brief Drift term f in xdot = f(x) + g(x).u, evaluated at (state, previous_u). Scalar return. */
    using DriftFn = std::function<double(const Eigen::VectorXd &x, double u_prev)>;
    /** @brief Input gain g in xdot = f(x) + g(x).u, evaluated at (state, previous_u). Scalar return. */
    using GainFn  = std::function<double(const Eigen::VectorXd &x, double u_prev)>;

    /**
     * @brief Construct the feedback linearisation controller.
     * @param f       Drift functor: f(x, u_prev) -> double.
     * @param g       Gain functor:  g(x, u_prev) -> double (must be non-zero in operating region).
     * @param inner   Inner linear IController that computes virtual control v from tracking error.
     * @param params  Output saturation limits and regularisation epsilon.
     * @param Ts      Sample time [s].
     */
    FeedbackLinearisationController(DriftFn f,
                                    GainFn  g,
                                    std::shared_ptr<IController> inner,
                                    const FLParams &params,
                                    double Ts);

    /**
     * @brief Compute one control step.
     *
     * Execution order:
     *  1. v = inner_->compute(error)          [virtual control from inner loop]
     *  2. f_val = f_(x_, u_last_)             [drift at current state]
     *  3. g_val = g_(x_, u_last_)             [gain at current state, regularised]
     *  4. u = clamp((v - f_val) / g_eff, uMin, uMax)
     *  5. Store u_last_ = u; return u
     *
     * @param error  Tracking error e = r - y (or y - r for systems where g < 0, see note).
     * @return       Physical control signal u[k].
     *
     * @note Call setState(x) before each compute() with the current plant state.
     */
    double compute(double error) override;

    // Other, not TrackingErrorRMinusY: the note above documents that the sign flips to
    // y - r for systems where g < 0 - it's plant-dependent, not a fixed class convention.
    SignConvention signConvention() const override { return SignConvention::Other; }

    /**
     * @brief Reset inner controller and clear u_last_.
     */
    void reset() override;

    /** @brief Sample time Ts [s]. */
    double sampleTime() const override { return Ts_; }

    /**
     * @brief Inject the current plant state x[k].
     * Must be called once per sample before compute().
     * @param x State vector (n * 1). Size must match n at construction.
     */
    void setState(const Eigen::VectorXd &x) { x_ = x; }

    /** @brief Current state held by the controller (as last set by setState()). */
    const Eigen::VectorXd &state() const { return x_; }

    /** @brief Last physical control output u[k-1]. */
    double lastOutput() const { return u_last_; }

    /** @brief Update parameters at runtime (saturation / regularisation only). */
    void setParams(const FLParams &p) { params_ = p; }

    /** @brief Current parameter set. */
    const FLParams &params() const { return params_; }

    /** @brief Access the inner controller for re-tuning. */
    std::shared_ptr<IController> innerController() const { return inner_; }

private:
    DriftFn                      f_;
    GainFn                       g_;
    std::shared_ptr<IController> inner_;
    FLParams                     params_;
    double                       Ts_;
    Eigen::VectorXd              x_;     ///< Current state (set by setState).
    double                       u_last_ = 0.0;
};

// =============================================================================================
// BacksteppingController
// =============================================================================================

/**
 * @brief Recursive Lyapunov design for strict-feedback nonlinear systems (Phase 3 NC1).
 *
 * Handles N-stage strict-feedback chains:
 * @code
 *   x1' = f_0(x) + g_0(x)*x2
 *   x2' = f_1(x) + g_1(x)*x3
 *   ...
 *   xN' = f_{N-1}(x) + g_{N-1}(x)*u
 * @endcode
 * (relative degree > 1 structures `FeedbackLinearisationController` - relative-degree-1
 * only - cannot handle directly).
 *
 * **Recursive control law** (1-indexed in the math, `z_i = x_i - alpha_{i-1}`,
 * `alpha_0 := r`):
 * @code
 *   alpha_i = (1/g_i) * ( -f_i - k_i*z_i + alpha_{i-1}' - [i>1] g_{i-1}*z_{i-1} )   (i < N)
 *   u = alpha_N
 * @endcode
 * `alpha_{i-1}'` (the previous stage's virtual-control derivative, needed for the Lyapunov
 * cross-term cancellation) is approximated via a backward finite difference over `Ts`
 * rather than computed analytically - this keeps the `DriftFn`/`GainFn` callback API as
 * simple as `FeedbackLinearisationController`'s (`(x, stage)`, no Jacobian callbacks needed)
 * at the cost of an O(Ts) lag in the cancellation term.
 *
 * @see archive/docs/superpowers/specs/2026-06-24-nonlinear-control-trio-design.md
 */

/** @brief Tuning parameters for BacksteppingController. */
struct BacksteppingParams
{
    std::vector<double> k_gains; ///< One stabilizing gain per recursion stage (size N).
    double uMin = -1e9, uMax = 1e9;
};

/**
 * @brief Recursive backstepping controller for an N-stage strict-feedback system.
 */
class BacksteppingController : public IController
{
public:
    /** @brief Drift term f_s(x), evaluated at the full state and the 0-indexed stage s. */
    using DriftFn = std::function<double(const Eigen::VectorXd &x, int stage)>;
    /** @brief Gain term g_s(x), evaluated at the full state and the 0-indexed stage s. */
    using GainFn  = std::function<double(const Eigen::VectorXd &x, int stage)>;

    /**
     * @brief Construct the backstepping controller.
     * @param f      Drift functors f_0..f_{N-1} (size N).
     * @param g      Gain functors g_0..g_{N-1} (size N), must be non-zero in the operating region.
     * @param params Per-stage gains (size N) and output saturation.
     * @param Ts     Sample time [s].
     * @throws std::invalid_argument If `f`, `g`, and `params.k_gains` don't all have the
     *         same non-zero size.
     */
    BacksteppingController(std::vector<DriftFn> f, std::vector<GainFn> g,
                            const BacksteppingParams &params, double Ts);

    /**
     * @brief Compute one control step.
     * @param error Top-level tracking error e = r - x1.
     * @return Physical control signal u[k] (the final recursion stage's virtual control).
     * @note Call setState(x) before each compute() with the current plant state.
     */
    double compute(double error) override;

    SignConvention signConvention() const override { return SignConvention::TrackingErrorRMinusY; }

    /** @brief Reset the finite-difference history and last output. Does not clear setState()'s x. */
    void reset() override;

    double sampleTime() const override { return Ts_; }

    /** @brief Inject the current plant state x[k] (size N). Must be called before compute(). */
    void setState(const Eigen::VectorXd &x) { x_ = x; }

    /** @brief Current state held by the controller (as last set by setState()). */
    const Eigen::VectorXd &state() const { return x_; }

private:
    std::vector<DriftFn> f_;
    std::vector<GainFn>  g_;
    BacksteppingParams   params_;
    double               Ts_;
    int                  N_;

    Eigen::VectorXd x_;
    double u_prev_ = 0.0;

    bool   initialized_ = false; ///< False until the first finite-difference history exists.
    double rPrev_ = 0.0;
    std::vector<double> alphaPrevStore_;
};

// =============================================================================================
// PassivityBasedController
// =============================================================================================

/**
 * @brief Energy-shaping + damping-injection regulation for Euler-Lagrange systems (Phase 3 NC2).
 *
 * Euler-Lagrange system: `M(q)*qddot + C(q,qdot)*qdot + dV(q) = u`. Regulates a constant
 * desired configuration `q_d` via the classical PD+ law (Takegaki & Arimoto 1981):
 * @code
 *   u = dV(q) - Kp*(q - q_d) - Kd*qdot
 * @endcode
 * `Kp` reshapes the total potential so its minimum sits at `q_d` ("energy shaping"); `Kd`
 * dissipates kinetic energy ("damping injection"). The Lyapunov/storage-function proof
 * (`V = 0.5*qdot'*M(q)*qdot + 0.5*(q-q_d)'*Kp*(q-q_d)`, `V' = -qdot'*Kd*qdot <= 0`) needs
 * **no explicit Coriolis cancellation in `u`** - the cross term vanishes via the standard
 * Lagrangian skew-symmetry property `qdot'*(Mdot(q) - 2*C(q,qdot))*qdot = 0`, which holds
 * when `C` is the conventional Christoffel-symbol factorization of `M`. `M`/`C` are still
 * evaluated every step to feed `storageEnergy()` (passivity monitoring/testing) even though
 * `u` itself never inverts or otherwise uses them beyond that diagnostic.
 *
 * @see archive/docs/superpowers/specs/2026-06-24-nonlinear-control-trio-design.md
 */

/** @brief Tuning parameters for PassivityBasedController. */
struct PBCParams
{
    Eigen::MatrixXd Kp; ///< Energy-shaping (stiffness) injection gain, PSD (n x n).
    Eigen::MatrixXd Kd; ///< Damping injection gain, PSD (n x n).
    double uMin = -1e9, uMax = 1e9;
};

/**
 * @brief Passivity-based (PD+) regulation controller for Euler-Lagrange systems.
 */
class PassivityBasedController : public IController
{
public:
    using MassMatrixFn    = std::function<Eigen::MatrixXd(const Eigen::VectorXd &q)>;
    using PotentialGradFn = std::function<Eigen::VectorXd(const Eigen::VectorXd &q)>;
    using CoriolisFn      = std::function<Eigen::MatrixXd(const Eigen::VectorXd &q,
                                                            const Eigen::VectorXd &qdot)>;

    PassivityBasedController(MassMatrixFn M, PotentialGradFn dV, CoriolisFn C,
                              const PBCParams &params, double Ts);

    /**
     * @brief Compute one control step.
     * @param state Raw stacked plant state `[q; qdot]` (size 2n).
     * @return Control vector u[k] (size n), clamped to [uMin, uMax] elementwise.
     */
    Eigen::VectorXd computeVec(const Eigen::VectorXd &state) override;

    /**
     * @brief Not supported - PassivityBasedController is MIMO-only.
     * @throws std::logic_error Always; call computeVec() instead.
     */
    double compute(double signal) override;

    SignConvention signConvention() const override { return SignConvention::PlantOutput; }

    void reset() override;
    double sampleTime() const override { return Ts_; }

    /** @brief Set the desired (constant) configuration q_d. */
    void setDesired(const Eigen::VectorXd &q_d) { q_d_ = q_d; }

    /**
     * @brief Shaped total-energy storage function from the last successful computeVec() call:
     *        `0.5*qdot'*M(q)*qdot + 0.5*(q-q_d)'*Kp*(q-q_d)`.
     */
    double storageEnergy() const { return storageEnergy_; }

private:
    MassMatrixFn    M_;
    PotentialGradFn dV_;
    CoriolisFn      C_;
    PBCParams       params_;
    double          Ts_;

    int             n_ = -1; ///< Configuration-space dimension, inferred from the first state.
    Eigen::VectorXd q_d_;
    Eigen::VectorXd u_prev_;
    double          storageEnergy_ = 0.0;
};

// =============================================================================================
// CLFController
// =============================================================================================

/**
 * @brief CLF synthesis via Sontag's universal formula (Phase 3 NC4).
 *
 * Given a candidate Control Lyapunov Function `V(x)` and its Lie derivatives, synthesizes a
 * stabilizing law toward `V`'s equilibrium via Sontag's universal formula - controller
 * *synthesis*, distinct from `LyapunovRobustness` (which only *analyzes* a fixed linear
 * system's robustness via polytopic vertex matrices, not a general nonlinear `V(x)`).
 *
 * **Constructor gap resolved:** the CLF decay condition `LfV + LgV*u <= -alpha*V` needs
 * `V(x)` itself, not just its Lie derivatives - a `VFn V` callback is therefore required
 * alongside `LfVFn`/`LgVFn`.
 *
 * **Control law (Sontag's universal formula):** with `a = LfV(x) + alpha*V(x)` and
 * `b = LgV(x)`,
 * @code
 *   u = -(a + sqrt(a^2 + b^4)) / b      if b != 0
 * @endcode
 * which is smooth and always satisfies `a + b*u <= 0` exactly (`a + b*u = -sqrt(a^2+b^4)`).
 * If `b == 0` (uncontrollable direction) and `a > 0` (drift not naturally decaying), the
 * problem is infeasible at this state - `isHealthy()` reports `false` and the last finite
 * output is held, rather than producing a divide-by-zero/nonsense result.
 *
 * **`useQP` note:** `GradientProjectionQP` solves box-constrained QPs only; the CLF-QP
 * problem's actual constraint is a half-space, not a box, so it cannot be expressed via that
 * solver directly. For the SISO scope here, `useQP=true` and `useQP=false` both run the
 * identical closed-form path above - `useQP` is kept for sketch-API compatibility and as a
 * hook for a future MIMO QP-based extension.
 *
 * @see archive/docs/superpowers/specs/2026-06-24-nonlinear-control-trio-design.md
 */

/** @brief Tuning parameters for CLFController. */
struct CLFParams
{
    double alpha = 1.0;        ///< Decay rate in LfV + LgV*u <= -alpha*V.
    double uMin = -1e9, uMax = 1e9;
    bool   useQP = true;       ///< No behavioral effect in v1 (SISO closed-form only); see header note.
};

/**
 * @brief CLF-synthesized controller via Sontag's universal formula (SISO).
 */
class CLFController : public IController
{
public:
    using VFn   = std::function<double(const Eigen::VectorXd &x)>;  ///< Candidate Lyapunov function V(x).
    using LfVFn = std::function<double(const Eigen::VectorXd &x)>;  ///< Drift Lie derivative.
    using LgVFn = std::function<double(const Eigen::VectorXd &x)>;  ///< Control Lie derivative.

    CLFController(VFn V, LfVFn LfV, LgVFn LgV, const CLFParams &params, double Ts);

    /**
     * @brief Compute one control step.
     * @param error Unused - CLFController regulates toward V's equilibrium using the state
     *              injected via setState(), not a tracking error (CLF synthesis is a
     *              regulation problem toward V's minimum, by construction).
     */
    double compute(double error) override;

    void setState(const Eigen::VectorXd &x) { x_ = x; }
    const Eigen::VectorXd &state() const { return x_; }

    void reset() override;
    double sampleTime() const override { return Ts_; }

    /** @brief False after a step where LgV(x) == 0 (uncontrollable) and the drift didn't decay. */
    bool isHealthy() const override { return healthy_; }

private:
    VFn    V_;
    LfVFn  LfV_;
    LgVFn  LgV_;
    CLFParams params_;
    double Ts_;

    Eigen::VectorXd x_;
    double u_prev_ = 0.0;
    bool   healthy_ = true;
};

// =============================================================================================
// NonlinearIMC
// =============================================================================================

/**
 * @brief Nonlinear Internal Model Control (Phase 3 NC3).
 *
 * The nonlinear analogue of the IMC structure `SmithPredictor` / SOPDT-Rivera-IMC provide for
 * linear plants: a user-supplied nonlinear one-step process model runs in parallel with the
 * plant, the controller inverts that model for feedforward, and the model-mismatch residual
 * `d = y - y_model` is fed back so steady-state offset and unmodelled dynamics are rejected.
 *
 * **Per-step law** (error convention `e = r - y`, classic IMC interconnection):
 * @code
 *   s[k]   = e[k] + y_model[k-1]          (= r - d, with d = y - y_model the model mismatch)
 *   sf[k]  = lambda . sf[k-1] + (1-lambda) . s[k]   (first-order IMC filter, robustness)
 *   u[k]   = clamp( inverse(x, sf[k]), uMin, uMax )  (invert the model to hit the filtered target)
 *   y_model[k] = model(x, u[k])           (advance the internal model)
 * @endcode
 *
 * **Exact-match property:** when the model equals the plant, `d == 0` and the loop tracks the
 * reference through the filter with no offset - IMC's defining property.
 *
 * @see SmithPredictor.h (linear model-in-the-loop structure this generalises).
 * @see docs/ALGORITHM_ROADMAP_PHASE3.md (NC3)
 */

/** @brief Parameters for NonlinearIMC. */
struct NonlinearIMCParams
{
    double filter_lambda = 0.5; ///< IMC filter pole in [0,1): larger = slower/more robust.
    double uMin = -1e9;         ///< Output lower saturation limit.
    double uMax =  1e9;         ///< Output upper saturation limit.
};

/**
 * @brief Nonlinear Internal Model Controller.
 */
class NonlinearIMC : public IController
{
public:
    /** @brief One-step process model: y_hat = model(x, u). */
    using ModelFn = std::function<double(const Eigen::VectorXd &x, double u)>;
    /** @brief Model inverse: u that drives model(x, u) to y_target. */
    using InverseModelFn = std::function<double(const Eigen::VectorXd &x, double y_target)>;

    /**
     * @brief Construct the nonlinear IMC controller.
     * @param model   One-step process model y_hat = f(x, u).
     * @param inverse Model inverse u = f^{-1}(x, y_target).
     * @param params  IMC filter pole + output saturation.
     * @param Ts      Sample time [s].
     * @throws std::invalid_argument If `model`/`inverse` are empty, Ts <= 0,
     *         filter_lambda not in [0,1), or uMin >= uMax.
     */
    NonlinearIMC(ModelFn model, InverseModelFn inverse,
                 const NonlinearIMCParams &params, double Ts);

    /**
     * @brief Compute u[k] from the tracking error e[k] = r[k] - y[k].
     * @param error Current tracking error.
     * @return Saturated control output; holds last output on a non-finite input or a
     *         non-finite inverse-model result (graceful fallback).
     * @note Call setState(x) before each compute() with the current plant state.
     */
    double compute(double error) override;

    SignConvention signConvention() const override { return SignConvention::TrackingErrorRMinusY; }

    void reset() override;
    double sampleTime() const override { return Ts_; }
    std::string name() const override { return "NonlinearIMC"; }

    /** @brief Inject the current plant state x[k]. Call before compute(). */
    void setState(const Eigen::VectorXd &x) { x_ = x; }

    /** @brief Current internal model output y_model[k] (mismatch-feedback diagnostic). */
    double modelOutput() const { return y_model_; }

private:
    ModelFn        model_;
    InverseModelFn inverse_;
    double         lambda_;
    double         uMin_, uMax_;
    double         Ts_;

    Eigen::VectorXd x_;            ///< Current plant state (from setState).
    double          y_model_ = 0.0; ///< Internal model output y_model[k-1].
    double          sf_      = 0.0; ///< IMC filter state.
    double          u_prev_  = 0.0; ///< Last finite output (hold-last NaN contract).
};

} // namespace ctrl

CTRL_REGISTER_FEATURE(backstepping_controller)
CTRL_REGISTER_FEATURE(passivity_based_controller)
CTRL_REGISTER_FEATURE(clf_controller)
CTRL_REGISTER_FEATURE(nonlinear_imc)
