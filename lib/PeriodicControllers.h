#pragma once
/**
 * @file PeriodicControllers.h
 * @brief Controllers for periodic references and disturbances: ResonantController (one
 *        harmonic, internal-model resonant term) and RepetitiveController (whole period,
 *        plug-in repetitive learning around an inner controller).
 *
 * One family file (2026-12-17 LEAN-2; replaces ResonantController.h and
 * RepetitiveController.h). Each class keeps its own documentation block below.
 */
#include "IController.h"
#include "Features.h"
#include <Eigen/Dense>
#include <memory>
#include <vector>

namespace ctrl {

// =============================================================================================
// ResonantController
// =============================================================================================

/**
 * @brief Discrete-time non-ideal (finite-Q) resonant controller for single-harmonic rejection.
 *
 * **Continuous form** (avoids the phase singularity of the textbook infinite-gain resonant
 * term by using a finite damping bandwidth wc):
 * @code
 *   G_RC(s) = 2*Kr*wc*s / (s^2 + 2*wc*s + w0^2)      [w0 = 2*pi*targetFreqHz]
 * @endcode
 *
 * Discretised via Tustin with frequency prewarping at w0, so the digital resonance peak lands
 * exactly at targetFreqHz despite bilinear-transform frequency warping:
 * @code
 *   w0_warped = (2/Ts)*tan(w0*Ts/2)
 * @endcode
 *
 * By the exact bilinear-transform correspondence H_d(e^{j*theta}) = G(j*K*tan(theta/2)) (K=2/Ts),
 * the steady-state gain at theta = w0*Ts is exactly Kr (real, zero phase) - verified analytically
 * and numerically (see archive/docs/superpowers/plans/2026-06-24-resonant-notch-pll-controllers.md).
 *
 * Composes with a base controller through ControllerStack(StackMode::Additive) - add one
 * ResonantController per target harmonic alongside the base controller; the stack sums outputs.
 *
 * @see Yepes, Freijedo, Lopez & Doval-Gandoy, "High-Performance Digital Resonant Controllers
 *      Implemented With Two Integrators", IEEE Trans. Power Electronics (2011).
 */

/**
 * @brief Tuning parameters for ResonantController.
 */
struct ResonantParams
{
    double targetFreqHz;     ///< f0 - the harmonic frequency to reject/track [Hz].
    double dampingRadPerSec; ///< wc - bandwidth/peak-width parameter [rad/s]. Smaller = narrower/higher peak.
    double Kr;               ///< Resonant gain - the exact steady-state gain at targetFreqHz.
    double uMin = -1e9;      ///< Output saturation lower limit.
    double uMax =  1e9;      ///< Output saturation upper limit.
};

/**
 * @brief Discrete-time single-harmonic resonant controller.
 *
 * Inherits from IController so it composes through ControllerStack(Additive) alongside a base
 * controller (PID, etc.), one instance per target harmonic.
 */
class ResonantController : public IController
{
public:
    /**
     * @brief Construct the resonant controller and precompute biquad coefficients.
     * @param params Resonant tuning parameters (target frequency, damping, gain, limits).
     * @param Ts     Sample time [s].
     * @throws std::invalid_argument if targetFreqHz <= 0, dampingRadPerSec <= 0, or
     *         targetFreqHz is at/above the Nyquist frequency (1/(2*Ts)).
     */
    ResonantController(const ResonantParams &params, double Ts);

    /**
     * @brief Compute the resonant correction for the current tracking error.
     * @param error Tracking error e[k] = r[k] - y[k].
     * @return Resonant correction u[k], clamped to [uMin, uMax].
     */
    double compute(double error) override;

    /** @brief This controller's signal convention is e = r - y. */
    SignConvention signConvention() const override { return SignConvention::TrackingErrorRMinusY; }

    /** @brief Reset the biquad's internal state (previous inputs/outputs) to zero. */
    void reset() override;

    /** @brief Sample time Ts [s]. */
    double sampleTime() const override { return Ts_; }

    /** @brief Hot-update parameters and recompute biquad coefficients. */
    void setParams(const ResonantParams &p);

    /** @brief Read-only access to current parameters. */
    const ResonantParams &params() const { return p_; }

private:
    ResonantParams p_;
    double Ts_;
    double b0_ = 0.0, b2_ = 0.0, a1_ = 0.0, a2_ = 0.0; ///< Biquad coeffs (b1 is exactly 0).
    double e_prev1_ = 0.0, e_prev2_ = 0.0;             ///< e[k-1], e[k-2].
    double u_prev1_ = 0.0, u_prev2_ = 0.0;             ///< u[k-1], u[k-2].

    void computeCoeffs();
};

// =============================================================================================
// RepetitiveController
// =============================================================================================

/**
 * @brief Discrete-time Plug-in Repetitive Controller (RC).
 *
 * Cancels periodic references and disturbances with known period T = N.Ts by wrapping
 * any existing IController (base) and adding a learned periodic correction:
 *
 * @code
 *   v[k]  = Q.v[k-N] + Krc.e[k]   (repetitive learning law)
 *   u[k]  = u_base[k] + v[k]       (plug-in addition to base controller output)
 * @endcode
 *
 * @p v is a circular buffer of length N. Each element accumulates over periods:
 * - Q = 1: perfect cancellation after sufficient learning, zero robustness margin.
 * - Q < 1: exponential forgetting; suppresses model-mismatch instability.
 *
 * **Stability condition (sufficient, SISO linear base):**
 * The closed loop with the base controller must be stable, and
 * Q / |1 + L(e^jomega).P(e^jomega)| < 1 for all omega (internal model robustness test).
 *
 * @code
 * // Typical usage
 * auto pid = std::make_shared<ctrl::DiscretePID>(pp, Ts);
 * auto rc  = ctrl::RepetitiveController(pid, {100, 0.5, 0.98}, Ts);
 * double u = rc.compute(error);   // replaces pid.compute(error)
 * @endcode
 *
 * @see Hara et al., "Repetitive Control System: A New Type Servo System", IEEE TAC (1988).
 * @see Longman, "Iterative Learning and Repetitive Control" (2000).
 */

/**
 * @brief Tuning parameters for RepetitiveController.
 */
struct RepetitiveParams
{
    int    periodSteps = 100;  ///< Period N in samples (T = N.Ts).
    double Krc         = 0.5;  ///< Learning gain. Small = slow but stable. Typical: 0.3-0.8.
    double Q           = 0.98; ///< Forgetting/robustness factor \in (0, 1]. Typical: 0.95-1.0.
    double uMin        = -1e9; ///< Output saturation lower limit.
    double uMax        =  1e9; ///< Output saturation upper limit.
};

/**
 * @brief Discrete-time Plug-in Repetitive Controller.
 *
 * Inherits from IController so it can be used directly in ControllerStack.
 */
class RepetitiveController : public IController
{
public:
    /**
     * @brief Construct the repetitive controller.
     * @param inner  Base stabilising controller (must already close the loop adequately).
     * @param params Repetitive learning parameters (period, gain, forgetting factor, limits).
     * @param Ts     Sample time [s].
     */
    RepetitiveController(std::shared_ptr<IController> inner,
                         const RepetitiveParams &params,
                         double Ts);

    /**
     * @brief Compute base control + repetitive correction, clamped to [uMin, uMax].
     * @param error Current tracking error e[k].
     * @return Composite control output u[k].
     */
    double compute(double error) override;

    /** @brief Reset circular learning buffer and inner controller state. */
    void reset() override;

    /** @brief Sample time Ts [s]. */
    double sampleTime() const override { return Ts_; }

    /**
     * @brief Update parameters and resize the learning buffer if periodSteps changes.
     * @param p New repetitive parameters.
     */
    void setParams(const RepetitiveParams &p);

    /** @brief Read-only access to current parameters. */
    const RepetitiveParams &params() const { return p_; }

    /**
     * @brief Current repetitive correction term v[k].
     *
     * Useful for monitoring learning convergence. Should approach the negative of the
     * periodic disturbance after sufficient repetitions.
     */
    double correction() const { return v_now_; }

    /**
     * @brief Access the wrapped inner controller for runtime tuning.
     * @return Mutable reference to the base controller.
     */
    IController &innerController() { return *inner_; }

private:
    std::shared_ptr<IController> inner_;
    RepetitiveParams p_;
    double Ts_;
    std::vector<double> v_buf_; ///< Circular learning buffer (length N).
    int buf_idx_;               ///< Write pointer (wraps mod N).
    double v_now_;              ///< Most recent correction (for diagnostics).
    double u_prev_ = 0.0;      ///< Last finite compute() return value (hold-last NaN contract).
};

} // namespace ctrl

CTRL_REGISTER_FEATURE(resonant_controller)
