#pragma once
/**
 * @file SignalConditioning.h
 * @brief Measurement-side signal processing blocks (no IController base): NotchFilter
 *        (fixed-design biquad notch) and PhaseLockedLoop (SOGI-PLL phase/frequency estimator).
 *
 * One family file (2026-12-16 lean-lib consolidation; replaces NotchFilter.h and
 * PhaseLockedLoop.h). Each class keeps its own documentation block below.
 */
#include "Features.h"
#include <numbers>

namespace ctrl {

// =============================================================================================
// NotchFilter
// =============================================================================================

/**
 * @brief Discrete biquad notch filter (Bristow-Johnson "Audio EQ Cookbook" formulation).
 *
 * Attenuates a single frequency band in any sampled signal - no setpoint/error semantics, so
 * this is a standalone filter, not an IController. Apply it to a measurement, an actuator
 * command, or any other signal that needs a known resonance/disturbance frequency suppressed.
 *
 * **Digital design** (computed directly from the warped digital center frequency - the
 * standard "cookbook" approach, no separate continuous-to-discrete step):
 * @code
 *   omega = 2*pi*centerFreqHz*Ts
 *   alpha = sin(omega) / (2*Q)
 *   b0 =  1,            b1 = -2*cos(omega),  b2 =  1
 *   a0 =  1 + alpha,     a1 = -2*cos(omega),  a2 =  1 - alpha
 *   (normalise b0,b1,b2,a1,a2 by dividing through by a0)
 *
 *   y[k] = b0.x[k] + b1.x[k-1] + b2.x[k-2] - a1.y[k-1] - a2.y[k-2]
 * @endcode
 *
 * The numerator has exact zeros at z = e^{+-j*omega} (on the unit circle), so a sinusoid fed
 * in at exactly centerFreqHz is attenuated to (numerically) zero in steady state - verified
 * numerically in archive/docs/superpowers/plans/2026-06-24-resonant-notch-pll-controllers.md.
 *
 * @see Bristow-Johnson, "Cookbook formulae for audio EQ biquad filter coefficients".
 */

/**
 * @brief Tuning parameters for NotchFilter.
 */
struct NotchFilterParams
{
    double centerFreqHz; ///< f0 to attenuate [Hz].
    double Q;             ///< Quality factor = f0 / bandwidth. Higher Q = narrower notch.
};

/**
 * @brief Discrete biquad notch filter.
 */
class NotchFilter
{
public:
    /**
     * @brief Construct the filter and precompute biquad coefficients.
     * @param params Center frequency and Q.
     * @param Ts     Sample time [s].
     * @throws std::invalid_argument if centerFreqHz <= 0, Q <= 0, or centerFreqHz is at/above
     *         the Nyquist frequency (1/(2*Ts)).
     */
    NotchFilter(const NotchFilterParams &params, double Ts);

    /**
     * @brief Filter one sample.
     * @param x Input sample x[k].
     * @return Filtered output y[k].
     */
    double apply(double x);

    /** @brief Reset previous inputs/outputs to zero. */
    void reset();

    /** @brief Hot-update parameters and recompute biquad coefficients. */
    void setParams(const NotchFilterParams &p);

    /** @brief Read-only access to current parameters. */
    const NotchFilterParams &params() const { return p_; }

private:
    NotchFilterParams p_;
    double Ts_;
    double b0_ = 0.0, b1_ = 0.0, b2_ = 0.0, a1_ = 0.0, a2_ = 0.0;
    double x_prev1_ = 0.0, x_prev2_ = 0.0;
    double y_prev1_ = 0.0, y_prev2_ = 0.0;

    void computeCoeffs();
};

// =============================================================================================
// PhaseLockedLoop
// =============================================================================================

/**
 * @brief Single-input SOGI-PLL: tracks the phase and frequency of one sampled sinusoid.
 *
 * Produces an estimate (phase, frequency, amplitude), not a control action, so this is a
 * standalone estimator - same philosophy as KalmanFilter, no shared base with IController.
 *
 * **Pipeline per sample** (Ciobotaru, Teodorescu & Blaabjerg, "A New Single-Phase PLL
 * Structure Based on Second Order Generalized Integrator", IEEE PESC 2006):
 * 1. SOGI quadrature signal generator (forward-Euler discretised, tuned to the current
 *    frequency estimate w_hat) manufactures states x1, x2 from the single input sample. In
 *    steady state x1 ~= A*sin(theta_true), x2 ~= A*cos(theta_true) (verified numerically -
 *    this is the opposite role/sign pairing a naive continuous-domain phasor derivation
 *    suggests; see the implementation plan this class was specified from for the full
 *    derivation and the bug it caught).
 * 2. Park-transform-style error signal v_q = x1*cos(theta_hat) - x2*sin(theta_hat)
 *    (= A*sin(theta_true - theta_hat)), which vanishes when theta_hat == theta_true.
 * 3. A PI loop filter on v_q (direct, no extra sign flip) produces a frequency correction.
 * 4. The corrected frequency drives an NCO (phase integrator), wrapped to [-pi, pi).
 *
 * @see Ciobotaru, Teodorescu & Blaabjerg (2006).
 */

/**
 * @brief Tuning parameters for PhaseLockedLoop.
 */
struct PLLParams
{
    double nominalFreqHz;        ///< Expected/center frequency [Hz].
    double Kp;                   ///< PI loop-filter proportional gain.
    double Ki;                   ///< PI loop-filter integral gain.
    double sogiK = 1.41421356;   ///< SOGI damping gain (default sqrt(2)).
};

/**
 * @brief Single-input SOGI-based phase-locked loop.
 */
class PhaseLockedLoop
{
public:
    /**
     * @brief Construct the PLL and initialise its internal state at the nominal frequency.
     * @param params Nominal frequency and PI loop-filter gains.
     * @param Ts     Sample time [s].
     * @throws std::invalid_argument if nominalFreqHz <= 0, or nominalFreqHz is at/above the
     *         Nyquist frequency (1/(2*Ts)).
     */
    PhaseLockedLoop(const PLLParams &params, double Ts);

    /**
     * @brief Advance the PLL by one sample.
     * @param sample Measured sinusoid value v[k]. A non-finite sample is skipped entirely -
     *               the estimate holds at its last value and internal state is unchanged.
     */
    void step(double sample);

    /** @brief Current phase estimate theta_hat [rad], wrapped to [-pi, pi). */
    double phase() const { return theta_hat_; }

    /** @brief Current frequency estimate [Hz]. */
    // std::numbers::pi, not M_PI: this header is installed, and consumers building outside
    // this repo don't get the root CMakeLists' M_PI / _USE_MATH_DEFINES definitions.
    double frequencyHz() const { return w_hat_ / (2.0 * std::numbers::pi); }

    /** @brief Estimated input amplitude sqrt(x1^2 + x2^2) - a free byproduct of the SOGI. */
    double amplitude() const;

    /** @brief True once |v_q| has stayed below a small fraction of the amplitude for long enough. */
    bool locked() const { return lockCounter_ >= kLockCountRequired; }

    /** @brief Reset all internal state; frequency estimate returns to nominalFreqHz. */
    void reset();

    /** @brief Read-only access to current parameters. */
    const PLLParams &params() const { return p_; }

private:
    static constexpr int kLockCountRequired = 50;

    PLLParams p_;
    double Ts_;
    double x1_ = 0.0, x2_ = 0.0; ///< SOGI quadrature-generator states.
    double integral_ = 0.0;      ///< PI loop-filter integrator state.
    double theta_hat_ = 0.0;     ///< Phase estimate [rad].
    double w_hat_ = 0.0;         ///< Frequency estimate [rad/s].
    int    lockCounter_ = 0;
};

} // namespace ctrl

CTRL_REGISTER_FEATURE(notch_filter)
CTRL_REGISTER_FEATURE(phase_locked_loop)
