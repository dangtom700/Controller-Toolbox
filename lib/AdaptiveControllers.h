#pragma once
/**
 * @file AdaptiveControllers.h
 * @brief Reference-model adaptive control: MRACController (Lyapunov MRAC with sigma-modification
 *        and projection), L1AdaptiveController (state predictor + fast adaptation behind a
 *        low-pass filter) and NNAdaptiveController (NN feature map with an online-adapted
 *        output layer, built on NeuralNetworkController).
 *
 * One family file (2026-12-18 LEAN-2; absorbs MRACController.h, L1AdaptiveController.h and
 * NNAdaptiveController.h). Each class keeps its own documentation block below.
 */
#include "IController.h"
#include "NeuralControllers.h"
#include "Features.h"
#include <Eigen/Dense>
#include <cmath>
#include <stdexcept>
#include <string>

namespace ctrl {

// =============================================================================================
// MRACController
// =============================================================================================

/**
 * @brief Discrete-time Model Reference Adaptive Control (MRAC) - SISO, relative degree 1.
 *
 * Forces the closed-loop output to track the output of a user-specified reference model M(z):
 * @code
 *   y_m[k+1] = a_m . y_m[k] + b_m . r[k]      (first-order discrete reference model)
 * @endcode
 *
 * **Control law (two-parameter MRAC):**
 * @code
 *   u[k] = theta_r[k] . r[k]  +  theta_y[k] . y[k]
 * @endcode
 *
 * **Lyapunov-based discrete adaptation with sigma-modification (Ioannou-Kokotovic 1983):**
 * @code
 *   theta_r[k+1] = theta_r[k] - Ts.( gamma_r . e_m[k] . r[k]  + sigma . theta_r[k] )
 *   theta_y[k+1] = theta_y[k] - Ts.( gamma_y . e_m[k] . y[k]  + sigma . theta_y[k] )
 *   e_m[k] = y[k] - y_m[k]   (tracking error, plant minus reference model)
 * @endcode
 *
 * sigma-modification prevents parameter drift in the presence of noise or unmodelled dynamics
 * by adding a damping term -sigma.theta to the gradient. Set sigma = 0 to disable.
 *
 * **Parameter projection** keeps ||[theta_r, theta_y]||2 <= theta_max, ensuring bounded parameters even
 * when the reference signal lacks Persistent Excitation.
 *
 * @par Feasibility conditions
 *  - Plant must be **minimum phase** (all zeros strictly inside the unit circle).
 *  - Plant input gain b_p must have **known sign** (same sign as gamma_r, gamma_y).
 *    For a positive-gain plant, use gamma_r, gamma_y > 0 (default).
 *    For a negative-gain plant, negate both (gamma_r < 0, gamma_y < 0).
 *  - Reference signal r[k] must be **persistently exciting** for parameter convergence
 *    (constant r -> tracking error converges, but theta may not reach true values).
 *  - |a_m| < 1 is required for the reference model to be stable.
 *
 * @par Usage (ADRC convention: compute takes plant output y, not error)
 * @code
 *   ctrl::MRACParams mp;
 *   mp.a_m = 0.5;           // desired closed-loop pole
 *   mp.b_m = 0.5;           // = 1 - a_m for unity DC gain
 *   mp.gamma_r = 2.0;       // adaptation rate (tune: larger = faster, may oscillate)
 *   mp.gamma_y = 2.0;
 *   mp.sigma   = 0.005;     // sigma-modification (small positive value)
 *   mp.theta_max = 20.0;
 *
 *   ctrl::MRACController mrac(mp, Ts);
 *
 *   for (int k = 0; k < N; ++k) {
 *       mrac.setReference(r);
 *       double u = mrac.compute(y);   // takes plant output, returns control
 *       // apply u to plant, get next y
 *   }
 * @endcode
 *
 * @see Astrom & Wittenmark, "Adaptive Control", 2nd ed. (1995), Ch. 4.
 * @see Ioannou & Sun, "Robust Adaptive Control" (1996), Ch. 5.
 */

/** @brief Parameters for MRACController. */
struct MRACParams
{
    double a_m       = 0.5;   ///< Reference model pole (|a_m| < 1 for stability). y_m[k+1]=a_m*y_m+b_m*r.
    double b_m       = 0.5;   ///< Reference model gain (set b_m=1-a_m for DC gain 1).
    double gamma_r   = 1.0;   ///< Adaptation rate for theta_r > 0 (positive for positive-gain plant).
    double gamma_y   = 1.0;   ///< Adaptation rate for theta_y > 0.
    double sigma     = 0.005; ///< sigma-modification gain >= 0 (0 = off; 0.005-0.05 typical).
    double theta_max = 50.0;  ///< Parameter projection bound: ||[theta_r, theta_y]||2 <= theta_max.
    double theta_r0  = 0.0;   ///< Initial theta_r (0 -> library sets b_m at construction).
    double theta_y0  = 0.0;   ///< Initial theta_y.
    double uMin      = -1e6;  ///< Lower output saturation limit.
    double uMax      =  1e6;  ///< Upper output saturation limit.
};

/**
 * @brief Discrete-time MRAC controller - SISO, first-order reference model.
 *
 * Implements `IController` with the ADRC output convention:
 * `compute(y_plant)` takes the plant output (not the error).
 * Call `setReference(r)` once per step before `compute()`.
 */
class MRACController : public IController
{
public:
    /**
     * @brief Construct with parameters and sample time.
     * @param params  MRAC tuning parameters.
     * @param Ts      Sample time [s].
     * @throws std::invalid_argument if |a_m| >= 1, Ts <= 0, gamma_r or gamma_y == 0,
     *   theta_max <= 0, or uMin >= uMax.
     */
    MRACController(const MRACParams &params, double Ts);

    /**
     * @brief Compute one control step.
     *
     * Execution order:
     *  1. e_m = y - y_m[k]                       (model tracking error)
     *  2. u = clamp(theta_r.r + theta_y.y, uMin, uMax)  (control law)
     *  3. theta_r, theta_y updated via gradient + sigma-mod  (adaptation)
     *  4. ||theta|| projected if > theta_max
     *  5. y_m[k+1] = a_m.y_m + b_m.r            (advance reference model)
     *
     * @param y_plant Current plant output y[k].
     * @return        Control signal u[k].
     */
    double compute(double y_plant) override;

    SignConvention signConvention() const override { return SignConvention::PlantOutput; }

    /** @brief Reset theta to initial values, y_m to 0, e_m to 0. */
    void reset() override;

    /** @brief Sample time Ts [s]. */
    double sampleTime() const override { return Ts_; }

    /** @brief Set the current reference r[k]. Must be called before each compute(). */
    void setReference(double r) { r_ = r; }

    /** @brief Current feed-forward parameter theta_r. */
    double theta_r() const { return theta_r_; }

    /** @brief Current output-feedback parameter theta_y. */
    double theta_y() const { return theta_y_; }

    /** @brief Reference model output y_m[k] (updated inside compute()). */
    double modelOutput() const { return y_m_; }

    /** @brief Tracking error e_m[k] = y[k] - y_m[k] from the last compute() call. */
    double modelError() const { return e_m_; }

    /** @brief Current parameter set. */
    const MRACParams &params() const { return params_; }

    /** @brief Update parameters at runtime (resets theta to new theta_r0/theta_y0 if changed). */
    void setParams(const MRACParams &p);

    /** @brief Seed the reference model state y_m without triggering adaptation.
     *  Useful when the plant output is already at a known value at t=0 so the
     *  reference model starts tracking from that point rather than from 0. */
    void setYm(double y_m) { y_m_ = y_m; }

private:
    MRACParams params_;
    double     Ts_;
    double     theta_r_;
    double     theta_y_;
    double     y_m_;      ///< Reference model state y_m[k].
    double     r_;        ///< Current reference (set by setReference).
    double     e_m_;      ///< Last tracking error y - y_m.
    double     u_prev_ = 0.0; ///< Last finite compute() return value (hold-last NaN contract).
};

// =============================================================================================
// L1AdaptiveController
// =============================================================================================

/**
 * @brief L1 Adaptive Controller (SISO).
 *
 * Hovakimyan & Cao, *L1 Adaptive Control Theory*, AIAA 2010.
 *
 * The key architectural difference from MRAC: a **low-pass filter C(s)**
 * is inserted in the control channel.  This separates the adaptation
 * time-scale (which can be arbitrarily fast) from the control bandwidth,
 * guaranteeing bounded transient performance regardless of the adaptation gain Gamma.
 *
 * **Architecture (discrete-time, 1st-order plant model):**
 * @code
 *   State predictor:  x^[k+1] = a_m . x^[k] + b_m . (u[k] + sigma^[k])
 *   Adaptation law:   sigma^[k]   += Gamma . Ts . (-ẽ[k] . b_m . P)
 *                     sigma^       clamped to [-sigma_max, sigma_max]
 *   Control law:      eta[k]    = -sigma^[k]
 *                     u[k]    = C(z) . (k_g . r[k] + eta[k])
 * @endcode
 *
 * Where ẽ[k] = x^[k] - x[k] (prediction error) and P solves the Lyapunov
 * equation  a_m^2 . P - P = -Q  (discrete-time, Q > 0, a_m stable).
 * C(z) is a first-order low-pass filter:
 * @code
 *   C(z) = (1 - a_lp) / (z - a_lp)    a_lp = exp(-omega_c . Ts)
 * @endcode
 *
 * **Comparison with MRACController:**
 *  - MRAC: no LP filter; adaptation directly modifies u; transient not bounded.
 *  - L1:   LP filter guarantees |u(t) - u_perf(t)| < epsilon regardless of Gamma.
 *
 * **Usage:**
 * @code
 *   ctrl::L1AdaptiveController::Params p;
 *   p.a_m    = 0.85;     // reference model pole (discrete)
 *   p.b_m    = 0.15;     // reference model input gain (DC gain = 1 if b_m=1-a_m)
 *   p.Gamma  = 100.0;    // adaptation gain (can be large with L1)
 *   p.omega_c = 0.5;     // LP filter bandwidth [rad/s]  (determines robustness margin)
 *   p.sigma_max = 10.0;
 *   ctrl::L1AdaptiveController ctrl(p, Ts);
 *
 *   ctrl.setReference(r);
 *   double u = ctrl.compute(y_plant);   // absolute plant output, NOT error
 * @endcode
 *
 * @note compute() receives the absolute plant output (same convention as MRACController).
 *       Call setReference(r) each step before compute(y).
 */
class L1AdaptiveController : public IController {
public:
    struct Params {
        double a_m      = 0.85;    ///< Reference model pole (|a_m| < 1 required)
        double b_m      = 0.15;    ///< Reference model input gain (b_m = 1 - a_m for unity DC)
        double k_g      = 1.0;     ///< Feedforward gain ( = 1/DC_gain_ref if DC tracking needed )
        double Gamma    = 50.0;    ///< Adaptation gain (large is OK: LP filter provides robustness)
        double omega_c  = 2.0;     ///< LP filter bandwidth [rad/s] (robustness-bandwidth tradeoff)
        double sigma_max= 20.0;    ///< Max magnitude of estimated disturbance sigma^
        double Q_lyap   = 1.0;     ///< Discrete Lyapunov weight for P computation (Q > 0)
        double uMin     = -1e9;    ///< Output lower bound
        double uMax     =  1e9;    ///< Output upper bound
    };

    L1AdaptiveController(const Params& p, double Ts);

    // ---- Primary interface -------------------------------------------------
    /** @brief Store the setpoint for the next compute() call. */
    void   setReference(double r) noexcept { r_ = r; }

    /**
     * @brief Compute control action.
     * @param y_plant Absolute plant output (NOT the tracking error).
     *        Same convention as MRACController: pass y directly, not r-y.
     *        Call setReference(r) before this.
     * @return Control input u.
     */
    double compute(double y_plant) override;

    SignConvention signConvention() const override { return SignConvention::PlantOutput; }

    void        reset()             override;
    double      sampleTime() const  override { return Ts_; }
    std::string name()        const override { return "L1Adaptive"; }

    // ---- Diagnostics -------------------------------------------------------
    double estimatedDisturbance() const noexcept { return sigma_hat_; }
    double predictionError()      const noexcept { return pred_err_;  }

private:
    Params p_;
    double Ts_;

    // Reference model: x_m[k+1] = a_m * x_m[k] + b_m * (u[k] + sigma_hat[k])
    double x_hat_   = 0.0;   ///< State predictor

    // Adaptation
    double sigma_hat_ = 0.0; ///< Estimated unknown disturbance/uncertainty
    double P_;               ///< Lyapunov solution: a_m^2*P - P = -Q  -> P = Q/(1-a_m^2)

    // Low-pass filter state: C(z) = b_lp / (z - a_lp)
    double a_lp_;            ///< LP pole  = exp(-omega_c * Ts)
    double b_lp_;            ///< LP gain  = 1 - a_lp
    double v_lp_   = 0.0;   ///< LP filter state

    double r_        = 0.0;  ///< Stored reference
    double pred_err_ = 0.0;  ///< Last prediction error |x_hat - y|

};

// =============================================================================================
// NNAdaptiveController
// =============================================================================================

/**
 * @brief Lyapunov-stable online NN-adaptive control over the ML1 forward-pass core (Phase 3 ML2).
 *
 * A single-hidden-layer (or deeper) network whose hidden layers are *fixed* random/trained
 * features phi(.) and whose **output layer adapts online**:
 * @code
 *   phi[k] = hiddenFeatures([y_m - y, r])    (fixed feature map, from ML1)
 *   u[k]   = clamp(theta[k] . phi[k] + b[k], uMin, uMax)
 * @endcode
 *
 * **Adaptation law (Lyapunov gradient + sigma-modification, MRAC convention):**
 * @code
 *   e_m[k]      = y[k] - y_m[k]
 *   theta[k+1]  = theta[k] - Ts.( gamma . e_m . phi  +  sigma . theta )
 *   b[k+1]      = b[k]     - Ts.( gamma . e_m         +  sigma . b )
 *   y_m[k+1]    = a_m . y_m[k] + b_m . r[k]   (first-order reference model)
 * @endcode
 *
 * sigma-modification (same role as `MRACController::sigma`) bounds weight drift under
 * persistent disturbance / lack of persistent excitation. The hidden layers are the
 * fixed nonlinear basis; this is the classic RBF/NN functional-approximation adaptive
 * controller, generalised to ML1's arbitrary fixed feature map.
 *
 * @par Convention
 *  compute() takes the plant output y (not the error), matching MRACController. The last
 *  layer of the supplied network must be Linear with a single output.
 *
 * @see MRACController above (sigma-modification convention), NeuralControllers.h (ML1 core).
 * @see docs/ALGORITHM_ROADMAP_PHASE3.md (ML2)
 */

/** @brief Parameters for NNAdaptiveController. */
struct NNAdaptiveParams
{
    NeuralControllerParams nn;        ///< ML1 base architecture; hidden layers fixed, output adapts.
    double gamma_adapt = 1.0;         ///< Adaptation gain (> 0).
    double sigma_mod   = 0.01;        ///< sigma-modification leakage (>= 0; same role as MRAC sigma).
    double a_m         = 0.5;         ///< Reference-model pole (|a_m| < 1).
    double b_m         = 0.5;         ///< Reference-model gain (b_m = 1 - a_m for unity DC gain).
    double uMin        = -1e9;        ///< Output lower saturation limit.
    double uMax        =  1e9;        ///< Output upper saturation limit.
};

/**
 * @brief NN-adaptive controller: online output-weight adaptation over a fixed ML1 feature map.
 */
class NNAdaptiveController : public NeuralNetworkController
{
public:
    /**
     * @brief Construct from an ML1 architecture plus adaptation parameters.
     * @param params NN architecture (last layer must be Linear, single output) + adaptation gains.
     * @param Ts     Sample time [s].
     * @throws std::invalid_argument If |a_m| >= 1, gamma_adapt <= 0, sigma_mod < 0, the network
     *         input width is not 2 ([y_m - y, r] feature convention), or the last layer is not
     *         Linear (validated on top of the base ML1 dimension checks).
     */
    NNAdaptiveController(const NNAdaptiveParams &params, double Ts);

    /**
     * @brief Compute one control step.
     * @param y_plant Current plant output y[k].
     * @return Saturated control action u[k]; holds last output on a non-finite input.
     */
    double compute(double y_plant) override;

    SignConvention signConvention() const override { return SignConvention::PlantOutput; }

    /** @brief Set the current reference r[k]. Call once per step before compute(). */
    void setReference(double r) { r_ = r; }

    void reset() override;
    std::string name() const override { return "NNAdaptiveController"; }

    /** @brief Reference-model output y_m[k] (updated inside compute()). */
    double modelOutput() const { return y_m_; }

    /** @brief Euclidean norm of the adapting output-layer weights (drift diagnostic). */
    double outputWeightNorm() const;

private:
    NNAdaptiveParams params_;
    double a_m_, b_m_, gamma_, sigma_;
    double uMin_, uMax_;
    double r_      = 0.0;   ///< Current reference.
    double y_m_    = 0.0;   ///< Reference-model state.
    double u_prev_ = 0.0;   ///< Last finite output (hold-last NaN contract).

    Eigen::MatrixXd theta0_; ///< Initial output-layer W (for reset()).
    Eigen::VectorXd b0_;     ///< Initial output-layer b (for reset()).
};

} // namespace ctrl

CTRL_REGISTER_FEATURE(nn_adaptive_controller)
