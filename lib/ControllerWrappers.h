#pragma once
/**
 * @file ControllerWrappers.h
 * @brief Header-only IController decorators that wrap another controller:
 *        AntiWindupWrapper (conditioning-technique anti-windup), ComputationalDelayWrapper
 *        (one-sample actuator delay) and EventTriggeredWrapper (deadband-triggered recompute).
 *
 * One family file (2026-12-16 lean-lib consolidation; replaces AntiWindupWrapper.h,
 * ComputationalDelayWrapper.h and EventTriggeredWrapper.h). Each wrapper is itself an
 * IController, so they nest with each other, with ControllerStack, GainScheduledController and
 * SmithPredictor. Each class keeps its own documentation block below.
 */
#include "IController.h"
#include "ControllerRegistry.h"
#include <algorithm>
#include <cmath>
#include <memory>
#include <stdexcept>

namespace ctrl {

// =============================================================================================
// AntiWindupWrapper
// =============================================================================================

/**
 * @brief Generic anti-windup decorator for any IController.
 *
 * Wraps an arbitrary IController with output saturation and the Hanus (1987)
 * conditioning technique, which prevents integrator windup in controllers that
 * lack built-in anti-windup (e.g., DiscreteLQG, DiscreteHinf, DiscreteMPC
 * without explicit u-constraints).
 *
 * **Conditioning technique (Astrom & Wittenmark, "Computer Controlled Systems"
 * 3rd ed., Section 8.5):**
 *
 *   1. Augment the incoming error with the previous saturation correction:
 *        e_in[k] = e[k] + c[k-1]
 *   2. Compute the raw (unsaturated) output from the inner controller:
 *        u_raw[k] = C(z) * e_in[k]
 *   3. Saturate to actuator limits:
 *        u[k] = clamp(u_raw[k], uMin, uMax)
 *   4. Compute the correction for the next step:
 *        c[k] = Kb * (u[k] - u_raw[k])
 *
 * When unsaturated, c[k] = 0 and the wrapper is transparent (identity).
 * When saturated, the negative feedback correction c[k] progressively reduces
 * the augmented error e_in, steering the controller's internal state away from
 * the saturating region without requiring direct access to its integrators.
 *
 * **Kb tuning (Astrom & Wittenmark Section 3.5 analogy):**
 *   - Kb = 0   : pure output clamp; no conditioning. Windup is not prevented.
 *   - Kb = 1.0 : standard conditioning; good starting point for most plants.
 *   - Kb > 1   : aggressive reset; may excite high-frequency dynamics on exit
 *                from saturation.
 *
 * **When to use this wrapper vs. DiscretePID built-in anti-windup:**
 *   - DiscretePID already implements back-calculation natively (PIDParams::Kb).
 *     Use that directly; wrapping a PID with AntiWindupWrapper doubles the
 *     anti-windup correction and may destabilise the loop.
 *   - Use AntiWindupWrapper for DiscreteLQG, DiscreteHinf, NonlinearMPC
 *     (without u-bounds), GPC, and custom IController subclasses that have
 *     internal integrating states but no built-in saturation handling.
 *
 * **External actuator feedback:**
 *   Call setActualOutput(u_applied) *after* compute() each step when the actual
 *   applied output differs from the internally saturated value (e.g., hardware
 *   DAC clipping, external supervisory override). This feeds the true saturation
 *   error back into the conditioning correction.
 *
 * @see IController, DiscretePID (for PID-specific anti-windup)
 * @see Hanus R. (1987): "A new approach to the limitation problem of multivariable
 *      controllers", Control Engineering Practice.
 */

/**
 * @brief Generic anti-windup decorator for any IController.
 *
 * Thread safety: not thread-safe. All calls must come from the same thread.
 */
class AntiWindupWrapper : public IController {
public:
    /**
     * @brief Construct an anti-windup wrapper around an existing controller.
     *
     * @param inner  The controller to wrap. Must not be nullptr. The wrapper
     *               co-owns the inner controller via shared_ptr.
     * @param uMin   Lower actuator saturation limit.
     * @param uMax   Upper actuator saturation limit. Must be > uMin.
     * @param Kb     Conditioning gain. 0 = pure clamp; 1.0 = standard
     *               conditioning (default). Must be >= 0.
     * @throws std::invalid_argument If inner is nullptr, uMin >= uMax, or Kb < 0.
     */
    AntiWindupWrapper(std::shared_ptr<IController> inner,
                      double uMin, double uMax, double Kb = 1.0)
        : inner_(std::move(inner)), uMin_(uMin), uMax_(uMax), Kb_(Kb)
    {
        if (!inner_)
            throw std::invalid_argument("AntiWindupWrapper: inner controller is nullptr.");
        if (inner_->hasInternalAntiWindup())
            throw std::invalid_argument(
                "AntiWindupWrapper: inner controller already has built-in anti-windup "
                "(e.g., DiscretePID with Kb != 0). Wrapping it doubles the correction "
                "and may destabilise the loop. Set the inner controller's Kb = 0 first.");
        if (uMin_ >= uMax_)
            throw std::invalid_argument("AntiWindupWrapper: uMin must be < uMax.");
        if (Kb_ < 0.0)
            throw std::invalid_argument("AntiWindupWrapper: Kb must be >= 0.");
    }

    /**
     * @brief Advance one step with saturation and conditioning.
     *
     * Applies the conditioning correction from the previous step, delegates to
     * the inner controller, clamps the output, and stores the correction for the
     * next call.
     *
     * @param error Tracking error e[k] = r[k] - y[k] (or plant output y[k]
     *              for optimisation-based controllers like ESC).
     * @return Saturated control output u[k] in [uMin, uMax].
     */
    double compute(double error) override
    {
        // Step 1: augment error with conditioning correction from previous step
        const double e_in = error + correction_;

        // Step 2: raw (unsaturated) output from inner controller
        const double u_raw = inner_->compute(e_in);

        // Step 3: saturate
        const double u_sat = std::clamp(u_raw, uMin_, uMax_);

        // Step 4: conditioning correction for next step
        correction_ = Kb_ * (u_sat - u_raw);

        saturated_ = (std::abs(u_sat - u_raw) > 1e-12);
        sat_error_ = u_sat - u_raw;
        u_last_    = u_sat;
        has_actual_ = false;

        notifyObserver(u_sat, error);
        return u_sat;
    }

    /**
     * @brief Reset the wrapper and the inner controller.
     *
     * Clears the conditioning correction, saturation flag, and last output.
     */
    void reset() override
    {
        inner_->reset();
        correction_ = 0.0;
        u_last_     = 0.0;
        saturated_  = false;
        sat_error_  = 0.0;
        has_actual_ = false;
        notifyObserverReset();
    }

    /** @return Sample time [s] inherited from the inner controller. */
    double sampleTime() const override { return inner_->sampleTime(); }

    /**
     * @brief Delegates health check to the inner controller.
     *
     * Returns false when the inner controller reports failure (e.g., QP
     * did not converge in DiscreteMPC, DARE did not converge in DiscreteLQR).
     */
    bool isHealthy() const override { return inner_->isHealthy(); }

    /**
     * @brief Bumpless initialisation - prepares the wrapper for smooth activation.
     *
     * Delegates to the inner controller's bumplessInit() and resets the
     * conditioning correction so the wrapper does not inject spurious error
     * on the first compute() call after a supervisory switch.
     *
     * @param u_target The control output the loop is currently delivering.
     * @param error    The current tracking error.
     */
    void bumplessInit(double u_target, double error) override
    {
        inner_->bumplessInit(u_target, error);
        correction_ = 0.0;
        saturated_  = false;
        sat_error_  = 0.0;
        u_last_     = u_target;
    }

    // -----------------------------------------------------------------------
    // Wrapper-specific accessors
    // -----------------------------------------------------------------------

    /**
     * @brief Last saturated output u[k] returned by compute().
     * @return u_last [engineering units - same as inner controller output].
     */
    double lastOutput() const { return u_last_; }

    /**
     * @brief True when the previous compute() call hit the saturation limits.
     *
     * Useful for logging and supervisory logic. The flag is cleared by reset().
     *
     * @return true if |u_raw - u_sat| > 1e-12 on the last step.
     */
    bool isSaturated() const { return saturated_; }

    /**
     * @brief Saturation error from the last step: u_sat[k] - u_raw[k].
     *
     * Negative when the output was clamped below uMax; positive when clamped
     * above uMin. Zero when not saturated.
     *
     * @return Saturation error [engineering units].
     */
    double saturationError() const { return sat_error_; }

    /**
     * @brief Feed back the true applied actuator output for external clamping.
     *
     * Call this *after* compute() when the actual output applied to the plant
     * differs from the internally clamped value (hardware DAC clipping, external
     * override, etc.). The wrapper re-computes the conditioning correction using
     * (u_applied - u_raw) instead of the internal clamp result.
     *
     * Must be called before the next compute(); its effect lasts one step.
     *
     * @param u_applied Actual output applied to the plant this step.
     */
    void setActualOutput(double u_applied)
    {
        // u_raw for the last step is: u_raw = u_last_ - sat_error_
        // (u_last_ was the clamped output, sat_error_ = u_sat - u_raw)
        const double u_raw = u_last_ - sat_error_;
        correction_ = Kb_ * (u_applied - u_raw);
        sat_error_  = u_applied - u_raw;
        saturated_  = (std::abs(sat_error_) > 1e-12);
        u_last_     = u_applied;
        has_actual_ = true;
    }

    /** @return Pointer to the inner controller (non-owning). */
    IController *inner() const { return inner_.get(); }

private:
    std::shared_ptr<IController> inner_;
    double uMin_;
    double uMax_;
    double Kb_;

    double correction_{0.0}; ///< Conditioning correction c[k] injected into next error.
    double u_last_{0.0};     ///< Last saturated output.
    double sat_error_{0.0};  ///< u_sat[k] - u_raw[k] from last step.
    bool   saturated_{false};
    bool   has_actual_{false};
};

// =============================================================================================
// ComputationalDelayWrapper
// =============================================================================================

/**
 * @brief One-sample computational delay wrapper for any IController.
 *
 * Real digital control loops have at least one sample of computational delay:
 * the control law computed at step k cannot reach the actuator until step k+1
 * because ADC sampling, computation, and DAC output take time.  This wrapper
 * models that delay explicitly so that simulations and frequency-domain
 * robustness analyses reflect the actual deployed loop behaviour.
 *
 * **Timing model:**
 * @code
 *   u_inner[k] = inner->compute(signal[k])   // computed this step
 *   u_out[k]   = u_inner[k-1]                // applied to the plant (one step late)
 * @endcode
 *
 * @note A one-sample delay shifts the discrete-time Nyquist frequency phase margin
 *       by -pi (180 deg), which can destabilise loops tuned without it.  Use this
 *       wrapper to expose that margin to the controller designer, not to fix it.
 *
 * @see CONTRIBUTING.md#numerical-safety-rules (Rule 8, G3)
 * @see Astrom & Wittenmark, "Computer-Controlled Systems" Section 3.3.
 */

/**
 * @brief IController decorator that introduces exactly one sample of computational delay.
 *
 * The wrapped controller computes its output every step; the output is held for
 * one step before being returned to the caller.  The initial delayed output is
 * @p initial_output (default 0).
 */
class ComputationalDelayWrapper : public IController
{
public:
    /**
     * @brief Construct the wrapper around an existing controller.
     *
     * @param inner          Inner IController whose output will be delayed by one sample.
     * @param initial_output Value returned on the very first compute() call before the
     *                       inner controller has produced any output (default 0.0).
     * @throws std::invalid_argument If inner is null.
     */
    explicit ComputationalDelayWrapper(std::shared_ptr<IController> inner,
                                       double initial_output = 0.0)
        : inner_(std::move(inner)), u_delayed_(initial_output)
    {
        if (!inner_)
            throw std::invalid_argument(
                "ComputationalDelayWrapper: inner controller must not be null.");
    }

    /**
     * @brief Compute the delayed output.
     *
     * Returns the output computed in the *previous* step; schedules the inner
     * controller's computation for delivery next step.
     *
     * @param signal  Input to the inner controller (tracking error or plant output,
     *                depending on the wrapped controller's convention).
     * @return u[k-1] - the inner controller's output from the previous step.
     * @see CONTRIBUTING.md#sign-conventions
     */
    double compute(double signal) override
    {
        if (!std::isfinite(signal)) {
            notifyObserver(u_delayed_, signal);
            return u_delayed_;
        }
        const double u_now = inner_->compute(signal); // stored for next step
        const double u_out = u_delayed_;              // output this step's delayed value
        u_delayed_ = u_now;
        notifyObserver(u_out, signal);
        return u_out;
    }

    /**
     * @brief Reset the inner controller and clear the delayed output to 0.
     */
    void reset() override
    {
        inner_->reset();
        u_delayed_ = 0.0;
        notifyObserverReset();
    }

    /** @brief Sample time inherited from the wrapped controller. */
    double sampleTime() const override { return inner_->sampleTime(); }

    /**
     * @brief The output held in the one-step delay buffer.
     *
     * This is the value that was **returned** at the most recent compute() call
     * (the "last output" in the traditional sense), and is also the value that
     * **will be returned** at the next compute() call - because the one-step
     * delay means the inner controller's current result is only released after
     * one more sample.  The two descriptions are equivalent:
     * @code
     *   lastOutput() == u_out at the previous compute()
     *               == u_out at the NEXT compute()  (before it is overwritten)
     * @endcode
     */
    double lastOutput() const { return u_delayed_; }

    /** @brief Read-only access to the inner controller. */
    const IController& inner() const { return *inner_; }

private:
    std::shared_ptr<IController> inner_;
    double                       u_delayed_; ///< Output buffered from the previous step.
};

// =============================================================================================
// EventTriggeredWrapper
// =============================================================================================

/**
 * @brief Aperiodic-sampling (event-triggered) decorator for any IController.
 *
 * Periodic sampling recomputes the inner controller every step regardless of whether the
 * signal has changed meaningfully. Event-triggered control instead holds the last output
 * (zero-order hold) until the incoming signal drifts more than a deadband threshold @c sigma
 * away from the value at the last triggered computation, then recomputes once. Useful when
 * communication bandwidth or computation must be budgeted (networked control, IoT sensors).
 *
 * **Trigger rule (convention-agnostic):** unlike comparing a tracking error against a
 * reference directly (which requires knowing whether @c signal is `r-y`, `y-r`, or raw `y`),
 * this wrapper only ever compares the incoming @c signal to the @c signal value recorded at
 * the last trigger - so it works unchanged regardless of the wrapped controller's
 * @ref ctrl::SignConvention.
 *
 * @see archive/docs/superpowers/specs/2026-06-26-small-extensions-batch-design.md, item 5.
 */

/**
 * @brief Deadband threshold for EventTriggeredWrapper.
 */
struct EventTriggeredParams
{
    double sigma = 0.1; ///< Deadband threshold on the incoming signal [engineering units].
};

/**
 * @brief IController decorator that recomputes the inner controller only when the incoming
 * signal has moved more than @c sigma since the last triggered computation.
 */
class EventTriggeredWrapper : public IController
{
public:
    /**
     * @brief Construct the wrapper around an existing controller.
     *
     * @param inner  Inner IController to gate with event-triggered sampling.
     * @param params Deadband threshold (default sigma = 0.1).
     * @throws std::invalid_argument If inner is null.
     */
    explicit EventTriggeredWrapper(std::shared_ptr<IController> inner,
                                    const EventTriggeredParams& params = {})
        : inner_(std::move(inner)), params_(params)
    {
        if (!inner_)
            throw std::invalid_argument(
                "EventTriggeredWrapper: inner controller must not be null.");
    }

    /**
     * @brief Compute the event-triggered output.
     *
     * The very first call always triggers (there is no prior reference to compare against).
     * After that, recomputes only if @p signal has moved more than @c sigma away from the
     * signal value recorded at the last trigger; otherwise returns the held output unchanged.
     *
     * @param signal Input to the inner controller (tracking error or plant output, depending
     *                on the wrapped controller's convention).
     * @return u[k] - either a freshly computed output, or the held value from the last trigger.
     */
    double compute(double signal) override
    {
        if (!std::isfinite(signal)) {
            notifyObserver(u_held_, signal);
            return u_held_;
        }

        const bool should_trigger =
            !triggered_once_ || std::abs(signal - signal_last_triggered_) > params_.sigma;

        if (should_trigger) {
            u_held_                = inner_->compute(signal);
            signal_last_triggered_ = signal;
            triggered_once_        = true;
            ++n_triggered_;
        } else {
            ++n_held_;
        }

        notifyObserver(u_held_, signal);
        return u_held_;
    }

    /**
     * @brief Reset the inner controller and clear held state.
     *
     * The next compute() call will trigger unconditionally, mirroring the first-ever call.
     */
    void reset() override
    {
        inner_->reset();
        u_held_                = 0.0;
        signal_last_triggered_ = 0.0;
        triggered_once_        = false;
        n_triggered_           = 0;
        n_held_                = 0;
        notifyObserverReset();
    }

    /** @brief Sample time inherited from the wrapped controller. */
    double sampleTime() const override { return inner_->sampleTime(); }

    /** @brief The output held since the last triggered computation. */
    double lastOutput() const { return u_held_; }

    /** @brief Number of compute() calls that triggered a real inner computation. */
    int triggerCount() const { return n_triggered_; }

    /** @brief Number of compute() calls that returned the held output unchanged. */
    int holdCount() const { return n_held_; }

    /** @brief Read-only access to the inner controller. */
    const IController& inner() const { return *inner_; }

private:
    std::shared_ptr<IController> inner_;
    EventTriggeredParams         params_;
    double u_held_                = 0.0;
    double signal_last_triggered_ = 0.0;
    bool   triggered_once_        = false;
    int    n_triggered_           = 0;
    int    n_held_                = 0;
};

} // namespace ctrl

CTRL_REGISTER_FEATURE(computational_delay)
CTRL_REGISTER_FEATURE(event_triggered)
