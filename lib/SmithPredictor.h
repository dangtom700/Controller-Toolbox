#pragma once
/**
 * @file SmithPredictor.h
 * @brief Dead-time compensation: SmithPredictor (fixed integer or fractional delay, model-based
 *        prediction around an inner controller) and AdaptiveSmithPredictor (re-estimates the
 *        delay online by cross-correlation and rebuilds the predictor).
 *
 * One family file (2026-12-17 LEAN-2; absorbs AdaptiveSmithPredictor.h). Each class keeps its
 * own documentation block below.
 */
#include "IController.h"
#include "PlantModel.h"
#include <deque>
#include <memory>
#include <optional>
#include <vector>

namespace ctrl {

// =============================================================================================
// SmithPredictor
// =============================================================================================

/**
 * @brief Smith Predictor - compensates for pure dead-time in discrete plants.
 *
 * Replaces the dead-time delay in the feedback path with a prediction from an internal model,
 * so the inner controller C(z) sees a delay-free loop.
 *
 * **Modified error delivered to the inner controller:**
 * @code
 *   e_sp[k] = (r[k] - y[k]) - (yhat_model[k] - yhat_model[k-d])
 *            = error - (current model output - d-step-delayed model output)
 * @endcode
 * Subtracting the model correction removes the delay: the inner controller C(z)
 * sees the delay-free error r[k] - yhat_model[k] as if no dead time existed.
 * Ref: Astrom & Wittenmark, CCS eq. (6.36); Smith, Chem. Eng. Prog. 53 (1957).
 *
 * **Requirements:** the @p delayModel must represent the delay-**free** plant P0(z).
 *
 * **Fractional dead-time support:**
 * If the true dead time theta is not an integer multiple of Ts, pass a first-order Pade filter
 * (from FunctionApproximator::padeDelayFilter()) for the sub-sample remainder. The filter
 * H_frac is connected in series with the delay model so the effective model is
 * P0_eff(z) = H_frac(z).P0(z), matching e^{-theta_frac.s} to first order without rounding.
 *
 * @see Smith, "Closed control of loops with dead time", Chem. Eng. Prog. 53 (1957).
 * @see Astrom & Wittenmark, "Computer Controlled Systems" Section 6.4.
 */

/**
 * @brief Smith Predictor wrapper for any IController inner loop.
 *
 * Three overloaded constructors support integer-only dead time, explicit fractional Pade
 * filters, and an automatic whole-dead-time constructor that splits theta = floor(theta/Ts).Ts + theta_frac.
 */
class SmithPredictor : public IController
{
public:
    /**
     * @brief Construct for an integer dead-time delay only.
     * @param inner      Base stabilising controller (e.g., DiscretePID).
     * @param delayModel State-space model of the plant **without** the dead-time delay.
     * @param delaySteps Integer dead-time length in samples d.
     */
    SmithPredictor(std::shared_ptr<IController> inner,
                   const StateSpace &delayModel,
                   int delaySteps);

    /**
     * @brief Construct with explicit fractional Pade filter for sub-sample dead time.
     * @param inner           Base stabilising controller.
     * @param delayModel      Delay-free plant model P0.
     * @param delaySteps      Integer part of dead time in samples d.
     * @param fracDelayFilter First-order StateSpace from padeDelayFilter(theta_frac, Ts).
     */
    SmithPredictor(std::shared_ptr<IController> inner,
                   const StateSpace &delayModel,
                   int delaySteps,
                   const StateSpace &fracDelayFilter);

    /**
     * @brief Convenient whole-dead-time constructor - handles fractional remainder automatically.
     *
     * Splits theta into floor(theta/Ts) integer steps and builds a first-order Pade filter for
     * the sub-sample remainder.
     *
     * @param inner      Base stabilising controller.
     * @param delayModel Delay-free plant model.
     * @param theta      Total dead time theta [s].
     * @param Ts         Sample time [s] (must match delayModel.Ts).
     */
    SmithPredictor(std::shared_ptr<IController> inner,
                   const StateSpace &delayModel,
                   double theta,
                   double Ts);

    /**
     * @brief Compute u[k] from closed-loop error e[k] = r[k] - y[k].
     * @param error Current tracking error.
     * @return Control output u[k] from the inner controller operating on the Smith-corrected error.
     */
    double compute(double error) override;

    SignConvention signConvention() const override { return SignConvention::TrackingErrorRMinusY; }

    /** @brief Reset model state, output buffer, and inner controller. */
    void reset() override;

    /** @brief Sample time Ts [s]. */
    double sampleTime() const override { return Ts_; }

    /**
     * @brief Access the wrapped inner controller for runtime tuning.
     * @return Mutable reference to the inner controller.
     */
    IController &innerController() { return *inner_; }

    /**
     * @brief Replace the delay-free plant model and dead-time length at runtime.
     *
     * Resets model state and output buffer (equivalent to reset()).
     * @param delayModel Updated delay-free model.
     * @param delaySteps New integer dead-time length in samples.
     */
    void setModel(const StateSpace &delayModel, int delaySteps);

    /**
     * @brief Replace the plant model with a fractional delay filter at runtime.
     * @param delayModel      Updated delay-free model.
     * @param delaySteps      New integer dead-time length in samples.
     * @param fracDelayFilter Updated first-order Pade filter for the sub-sample remainder.
     */
    void setModel(const StateSpace &delayModel, int delaySteps,
                  const StateSpace &fracDelayFilter);

private:
    void initBuffers();

    std::shared_ptr<IController> inner_;
    StateSpace                   model_;       ///< Delay-free plant model P0.
    int                          d_;           ///< Integer delay steps.
    double                       Ts_;
    bool                         has_frac_;    ///< @c true when a Pade filter is active.
    StateSpace                   frac_filter_; ///< H_frac state-space (1 state).
    Eigen::VectorXd              x_frac_;      ///< State of the fractional Pade filter.
    Eigen::VectorXd              x_model_;     ///< Internal model state x^.
    Eigen::VectorXd              u_prev_;      ///< u[k-1] for D.u feedthrough.
    std::vector<double>          y_buf_;       ///< Circular buffer for yhat delay (length d).
    int                          buf_head_;    ///< Write pointer into y_buf_.
};

// =============================================================================================
// AdaptiveSmithPredictor
// =============================================================================================

/**
 * @brief Smith Predictor with online dead-time estimation via cross-correlation.
 *
 * Wraps a SmithPredictor and periodically re-estimates the plant dead time by
 * computing the cross-correlation between past control inputs and plant outputs:
 * @code
 *   R_uy(tau) = sum_{k=tau}^{N-1} u[k-tau] * y[k]
 *   estimated_d = argmax_{0 <= tau <= maxDelaySteps} R_uy(tau)
 * @endcode
 *
 * This exploits the fact that for a plant with delay d samples,
 * y[k] approx = G(z) * u[k-d], so R_uy(tau) is maximised at tau = d.
 *
 * **Usage:**
 * @code
 *   ctrl::AdaptiveSPParams asp;
 *   asp.maxDelaySteps = 20; asp.estimateInterval = 100;
 *   ctrl::AdaptiveSmithPredictor asp_ctrl(inner, plant_model, 5, Ts, asp);
 *
 *   // Each step: feed the raw plant output before compute()
 *   asp_ctrl.setPlantOutput(y_meas);
 *   double u = asp_ctrl.compute(r - y_meas);
 * @endcode
 *
 * **Requirements:**
 * - setPlantOutput() should be called each step with the actual plant output
 *   for accurate cross-correlation.  If omitted, y is approximated as -error
 *   (valid for zero-setpoint regulation problems).
 * - At least (maxDelaySteps + bufferLen/2) steps must elapse before the first
 *   delay estimate is produced.
 *
 * @see Smith, O.J.M. (1957). Closed control of loops with dead time.
 * @see Astrom & Wittenmark, "Computer Controlled Systems" Section 6.4.
 */

/** @brief Tuning parameters for AdaptiveSmithPredictor. */
struct AdaptiveSPParams
{
    int maxDelaySteps    = 20;  ///< Maximum dead-time steps to search [0..maxDelaySteps].
    int estimateInterval = 100; ///< Re-estimate delay every N control steps.
    int bufferLen        = 200; ///< Cross-correlation buffer length (samples).
};

/**
 * @brief Smith Predictor with online dead-time estimation.
 *
 * Composes a SmithPredictor that is rebuilt whenever the delay estimate changes
 * by one or more samples.  The inner controller state is transferred to the new
 * predictor to avoid abrupt transients on re-identification.
 */
class AdaptiveSmithPredictor : public IController
{
public:
    /**
     * @brief Construct with a given inner controller and initial delay estimate.
     *
     * @param inner            Stabilising inner controller (e.g., DiscretePID).
     * @param delayModel       Delay-free plant model P0(z).
     * @param initialDelaySteps Initial dead-time estimate in samples.
     * @param Ts               Sample time [s].
     * @param params           Adaptation parameters.
     */
    AdaptiveSmithPredictor(std::shared_ptr<IController>  inner,
                           const StateSpace              &delayModel,
                           int                            initialDelaySteps,
                           double                         Ts,
                           const AdaptiveSPParams        &params = {});

    // -------------------------------------------------------------------------
    // IController interface
    // -------------------------------------------------------------------------

    /**
     * @brief Compute control output from tracking error.
     *
     * Appends the latest (u, y) pair to the correlation buffers and triggers
     * delay re-estimation every estimateInterval steps.
     *
     * @param error Tracking error e = r - y.
     * @return Control output u.
     */
    double compute(double error) override;

    /** @brief Reset buffers, inner SP, and step counter. */
    void reset() override;

    /** @brief Sample time Ts [s]. */
    double sampleTime() const override { return Ts_; }

    /** @brief Last control output. */
    double lastOutput() const { return last_output_; }

    // -------------------------------------------------------------------------
    // Adaptation interface
    // -------------------------------------------------------------------------

    /**
     * @brief Feed the raw plant output y for cross-correlation.
     *
     * Call this each step BEFORE compute() to populate the y buffer.
     * If not called, the approximation y approx = -error is used (good for r = 0).
     *
     * @param y Plant output measurement.
     */
    void setPlantOutput(double y)
    {
        last_y_ = y;
        has_y_  = true;
    }

    /** @brief Current delay estimate in samples. */
    int    estimatedDelaySteps()  const { return current_delay_; }

    /** @brief Current delay estimate in seconds. */
    double estimatedDelayTime()   const
    { return static_cast<double>(current_delay_) * Ts_; }

private:
    void estimateDelay();
    void rebuildSP();

    std::shared_ptr<IController>  inner_;
    StateSpace                    delay_model_;
    AdaptiveSPParams              params_;
    double                        Ts_;
    int                           current_delay_;

    std::shared_ptr<SmithPredictor> sp_;

    // Cross-correlation buffers (oldest first)
    std::deque<double> u_hist_;
    std::deque<double> y_hist_;

    double last_y_      = 0.0;
    bool   has_y_       = false;
    double last_u_      = 0.0;
    double last_output_ = 0.0;
    int    step_count_  = 0;
};

} // namespace ctrl
