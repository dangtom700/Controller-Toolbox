#pragma once
/**
 * @file FeedforwardControllers.h
 * @brief Feedforward control: FeedforwardController (state-space reference prefilter r -> u_ff,
 *        header-only), TwoDOFController (feedback trim plus a (r, d) -> u_ff map, with shared
 *        saturation and back-calculation anti-windup) and LearningFeedforwardController (a
 *        nominal controller whose feedforward is learned across repeated trials by ILC).
 *
 * One family file (2026-12-18 LEAN-2; absorbs FeedforwardController.h, TwoDOFController.h and
 * LearningFeedforwardController.h). Each class keeps its own documentation block below.
 */
#include "IController.h"
#include "PlantModel.h"
#include "ControllerRegistry.h"
#include "IterativeLearningControl.h"
#include <Eigen/Dense>
#include <functional>
#include <memory>
#include <string>

namespace ctrl {

// =============================================================================================
// FeedforwardController
// =============================================================================================

/**
 * @brief Discrete-time feedforward controller driven by the reference signal.
 *
 * Applies a pre-designed StateSpace filter G_ff(z) to the **reference** r[k]
 * (not the error), producing a feedforward command:
 * @code
 *   u_ff[k] = G_ff(z) * r[k]
 * @endcode
 *
 * Combine with a feedback controller via ControllerStack::Additive to form a
 * two-degree-of-freedom (2DOF) structure:
 * @code
 *   ctrl::ControllerStack stack(ctrl::StackMode::Additive, Ts);
 *   stack.addController(std::make_shared<ctrl::FeedforwardController>(Gff), "FF");
 *   stack.addController(std::make_shared<ctrl::DiscretePID>(pp, Ts),        "PID");
 *   // stack.compute(r) returns u_ff + u_pid (with r serving as both signal and error)
 * @endcode
 *
 * **Design guide (pdc-master reference - feedforward_widget.ipynb):**
 *
 * For a SISO plant G(z) with disturbance model Gd(z), the perfect
 * feedforward cancels disturbances exactly:
 * @code
 *   G_ff_ideal(z) = -Gd(z) / G(z)    (may be improper; need to add a filter)
 * @endcode
 *
 * For setpoint tracking, the lead-filter approximation:
 * @code
 *   G_ff(z) = (tau_p * z - 1) / (tau_ff * z - 1)   (discrete lead)
 * @endcode
 * where tau_p is the plant time constant and tau_ff is the desired closed-loop
 * time constant, is a practical 1st-order approximant (see Cohen & Coon, 1953).
 *
 * **Usage:**
 * @code
 *   // Inverse-plant feedforward for G(s)=1/(s+1) at Ts=0.1
 *   ctrl::StateSpace Gff = ctrl::c2d(G_model_inv_filtered, 0.1, ctrl::C2dMethod::ZOH);
 *   ctrl::FeedforwardController ff(Gff);
 *   double u_ff = ff.compute(ref);   // pass reference, not error
 * @endcode
 *
 * @note The compute() argument is the **reference signal r**, not the tracking
 * error. When used inside ControllerStack::Additive the stack passes its input
 * unchanged to each layer, so wire the reference (not error) into the stack.
 *
 * @see pdc-master/feedforward_widget.ipynb
 * @see ControllerStack - for combining FF with a feedback controller.
 * @see PlantModel.h    - for building discrete-time StateSpace filters.
 */

/**
 * @brief Feedforward controller: u_ff[k] = G_ff(z) * r[k].
 */
class FeedforwardController : public IController
{
public:
    /**
     * @brief Construct from a pre-designed discrete-time filter.
     *
     * @param ff_model Discrete-time StateSpace G_ff(z) (single-input, single-output
     *                 or MIMO if the plant is MIMO).
     *
     * @note G_ff must have Ts > 0 (already discretised). Use c2d() to convert
     *       a continuous-time inverse-plant model before passing it here.
     */
    explicit FeedforwardController(const StateSpace &ff_model)
        : model_(ff_model),
          x_(Eigen::VectorXd::Zero(ff_model.stateSize())),
          rv_(Eigen::VectorXd::Zero(ff_model.inputSize())),
          Ts_(ff_model.Ts)
    {}

    /**
     * @brief Compute u_ff[k] = G_ff(z) * r[k].
     *
     * @param r Reference signal r[k] (not tracking error).
     * @return  Feedforward command u_ff[k].
     */
    double compute(double r) override
    {
        rv_.fill(r);
        const double u_ff = (model_.C * x_ + model_.D * rv_)(0);
        x_ = model_.A * x_ + model_.B * rv_;
        notifyObserver(u_ff, r);   // (u, signal) convention: u_ff is output, r is input
        return u_ff;
    }

    /** @brief Reset internal filter state. */
    void reset() override
    {
        x_.setZero();
        notifyObserverReset();
    }

    /** @brief Sample time Ts [s]. */
    double sampleTime() const override { return Ts_; }

    /**
     * @brief MIMO feedforward: u_ff[k] = G_ff(z) * r[k].
     * @param r Reference vector (n_inputs * 1).
     * @return  Feedforward command vector (n_outputs * 1).
     */
    Eigen::VectorXd computeVec(const Eigen::VectorXd &r) override
    {
        const Eigen::VectorXd u_ff = model_.C * x_ + model_.D * r;
        x_ = model_.A * x_ + model_.B * r;
        return u_ff;
    }

    /** @brief Read-only access to the feedforward filter model. */
    const StateSpace &model() const { return model_; }

    /** @brief Current filter state x [n * 1]. */
    const Eigen::VectorXd &state() const { return x_; }

private:
    StateSpace       model_;
    Eigen::VectorXd  x_;
    Eigen::VectorXd  rv_;  ///< Pre-allocated input broadcast vector; avoids per-step heap alloc.
    double           Ts_;
};

// =============================================================================================
// TwoDOFController
// =============================================================================================

/**
 * @brief Two-degree-of-freedom control: functional feedforward plus a feedback trim.
 *
 * @code
 *   u[k] = clamp( u_ff(r[k], d[k]) + feedback.compute(e[k]) )
 * @endcode
 *
 * The feedforward is an arbitrary user callable, which is what separates this class
 * from the two existing near-neighbours:
 *
 * | Class                          | Feedforward source                              |
 * |--------------------------------|-------------------------------------------------|
 * | `FeedforwardController`        | a designed StateSpace filter G_ff(z) applied to r |
 * | `DiscretePID` (`b_weight`)     | setpoint weighting *inside* one PID              |
 * | `TwoDOFController` (this)      | any `double(double r, double d)` callable        |
 *
 * Use this one when the feedforward comes from a physics inversion or a measured
 * exogenous signal rather than a transfer function - the dominant case in practice
 * (steady-state duty from a converter mode, trim input from an equilibrium solve,
 * compressor speed matching a measured thermal load, ...).
 *
 * **Usage:**
 * @code
 *   auto ff = [](double r, double d) { return 0.42 * r + 0.1 * d; };
 *   ctrl::TwoDOFParams tp;  tp.uMin = -5.0;  tp.uMax = 5.0;
 *   ctrl::TwoDOFController c2(pid, ff, tp, Ts);
 *
 *   c2.setReference(r);
 *   c2.setMeasuredDisturbance(d);      // optional; defaults to 0
 *   double u = c2.compute(r - y);
 * @endcode
 *
 * **Anti-windup.** When the total command saturates, the feedback controller is
 * back-calculated via `bumplessInit(u_sat - u_ff, error)` so its integrator settles on
 * the achievable trim instead of winding up against the limit. Disable with
 * `TwoDOFParams::antiWindup = false` (e.g. when the feedback path has no integrator).
 *
 * @see FeedforwardController - use that instead when you have a designed G_ff(z).
 * @see Astrom & Hagglund (2006), Advanced PID Control, Ch. 6 (2-DOF structures).
 */

/** @brief Feedforward callable: (reference r, measured disturbance d) -> u_ff. */
using FeedforwardFn = std::function<double(double, double)>;

/** @brief Tuning parameters for @ref TwoDOFController. */
struct TwoDOFParams
{
    double uMin = -1e9;     ///< Lower saturation limit on the total command.
    double uMax = 1e9;      ///< Upper saturation limit on the total command.
    bool antiWindup = true; ///< Back-calculate the feedback path while the total is clamped.
};

/**
 * @brief Two-degree-of-freedom controller: u = u_ff(r, d) + feedback trim.
 */
class TwoDOFController : public IController
{
public:
    /**
     * @brief Construct from a feedback controller and a feedforward callable.
     * @param feedback Feedback (trim) controller.
     * @param ff       Feedforward map (r, d) -> u_ff. Must be callable and finite-valued.
     * @param params   Saturation and anti-windup settings.
     * @param Ts       Sample time [s].
     * @throws std::invalid_argument If feedback is null, ff is empty, Ts <= 0,
     *         or uMin >= uMax.
     */
    TwoDOFController(std::shared_ptr<IController> feedback,
                     FeedforwardFn ff,
                     const TwoDOFParams &params,
                     double Ts);

    /** @brief Set the reference r[k] passed to the feedforward map. */
    void setReference(double r) noexcept { r_ = r; }

    /** @brief Set the measured disturbance d[k] passed to the feedforward map. */
    void setMeasuredDisturbance(double d) noexcept { d_ = d; }

    // ---- IController -------------------------------------------------------

    /**
     * @brief Advance the feedback loop and add the feedforward term.
     * @param error Tracking error e = r - y.
     * @return Saturated total command u[k].
     */
    double compute(double error) override;

    SignConvention signConvention() const override { return SignConvention::TrackingErrorRMinusY; }

    void reset() override;
    double sampleTime() const override { return Ts_; }
    std::string name() const override { return "TwoDOFController"; }

    bool isHealthy() const override { return feedback_->isHealthy(); }

    /** @brief true when this class or the feedback controller handles windup. */
    bool hasInternalAntiWindup() const override
    {
        return p_.antiWindup || feedback_->hasInternalAntiWindup();
    }

    void bumplessInit(double u_target, double error) override;

    // ---- Diagnostics -------------------------------------------------------

    /** @brief Feedforward contribution u_ff from the last compute() call. */
    double feedforwardTerm() const noexcept { return u_ff_; }
    /** @brief Feedback contribution from the last compute() call. */
    double feedbackTerm() const noexcept { return u_fb_; }
    /** @brief true if the total command was saturated on the last call. */
    bool saturated() const noexcept { return saturated_; }
    /** @brief Last applied command u[k-1]. */
    double lastOutput() const noexcept { return u_prev_; }
    /** @brief Mutable access to the feedback controller. */
    const std::shared_ptr<IController> &feedbackController() const noexcept { return feedback_; }

private:
    std::shared_ptr<IController> feedback_;
    FeedforwardFn ff_;
    TwoDOFParams p_;
    double Ts_;

    double r_ = 0.0;         ///< Reference handed to the feedforward map.
    double d_ = 0.0;         ///< Measured disturbance handed to the feedforward map.
    double u_ff_ = 0.0;      ///< Last feedforward contribution.
    double u_fb_ = 0.0;      ///< Last feedback contribution.
    bool saturated_ = false; ///< Saturation flag for the last step.
    double u_prev_ = 0.0;    ///< Previous command u[k-1] (NaN-guard hold value).

    mutable Eigen::VectorXd notify_buf_{Eigen::VectorXd::Constant(1, 0.0)};
};

// =============================================================================================
// LearningFeedforwardController
// =============================================================================================

/**
 * @brief Iterative-learning feedforward layered on a nominal feedback controller.
 *
 * Packages the two-phase ILC pattern that repeating-task studies re-implement by hand:
 * @code
 *   trial 0 .. learnTrials-1 : u[k] = nominal.compute(e[k])                  (record only)
 *   trial learnTrials ..     : u[k] = ilc.feedforward(k) + nominal.compute(e[k])
 * @endcode
 *
 * The trial state machine - step index, wrap at `trialLength`, the
 * `ILC::updateFeedforward()` call at the trial boundary, and the switch from
 * recording to applying - lives here instead of in each caller.
 *
 * **Usage:**
 * @code
 *   ctrl::ILC::Params ip;   ip.N = 200;  ip.Ts = Ts;  ip.Lp = 0.5;
 *   ctrl::LearningFFParams lp;  lp.trialLength = 200;  lp.learnTrials = 1;
 *   ctrl::LearningFeedforwardController lff(pid, ip, lp, Ts);
 *
 *   for (int k = 0; k < 5 * 200; ++k)          // 5 trials of the same trajectory
 *       u = lff.compute(r[k % 200] - y);       // trials advance automatically
 * @endcode
 *
 * **Sign handling.** `error` is forwarded to the nominal controller unchanged. The
 * error handed to `ILC::recordError()` is negated when the nominal controller reports
 * `TrackingErrorYMinusR` (DiscreteSMC and friends), because ILC's update law assumes
 * e = r - y and would otherwise learn a feedforward of the wrong sign.
 *
 * @note ILC only converges when the reference and disturbance repeat trial-to-trial;
 *       on a non-repeating task the learned term is noise. `lastRMSError()` per trial
 *       is the signal to watch.
 *
 * @see ILC - the underlying update law (P-type, D-type, norm-optimal).
 * @see Bristow, D.A., Tharayil, M. & Alleyne, A.G. (2006). A survey of iterative
 *      learning control. IEEE Control Systems Magazine 26(3), 96-114.
 */

/** @brief Trial-management parameters for @ref LearningFeedforwardController. */
struct LearningFFParams
{
    int trialLength = 200;  ///< Steps per trial; must equal ILC::Params::N.
    int learnTrials = 1;    ///< Recording-only trials before the feedforward is applied; >= 0.
    bool autoAdvance = true;///< Call ILC::updateFeedforward() automatically at each trial boundary.
    double uMin = -1e9;     ///< Lower saturation limit on the total command.
    double uMax = 1e9;      ///< Upper saturation limit on the total command.
};

/**
 * @brief Nominal feedback plus a trial-to-trial learned feedforward.
 */
class LearningFeedforwardController : public IController
{
public:
    /**
     * @brief Construct from a nominal controller and an ILC configuration.
     * @param nominal Feedback controller run every step.
     * @param ilc_p   ILC parameters; `ilc_p.N` must equal `params.trialLength`.
     * @param params  Trial-management and saturation settings.
     * @param Ts      Sample time [s].
     * @throws std::invalid_argument If nominal is null, Ts <= 0, uMin >= uMax,
     *         learnTrials < 0, or trialLength != ilc_p.N.
     */
    LearningFeedforwardController(std::shared_ptr<IController> nominal,
                                  const ILC::Params &ilc_p,
                                  const LearningFFParams &params,
                                  double Ts);

    // ---- IController -------------------------------------------------------

    /**
     * @brief Advance the nominal loop, record the error, and add the learned term.
     * @param error Tracking error, in the nominal controller's own convention.
     * @return Saturated total command u[k].
     */
    double compute(double error) override;

    /** @brief Mirrors the nominal controller - `error` is forwarded to it unchanged. */
    SignConvention signConvention() const override { return nominal_->signConvention(); }

    void reset() override;
    double sampleTime() const override { return Ts_; }
    std::string name() const override { return "LearningFeedforwardController"; }

    bool isHealthy() const override { return nominal_->isHealthy(); }
    bool hasInternalAntiWindup() const override { return nominal_->hasInternalAntiWindup(); }

    void bumplessInit(double u_target, double error) override;

    // ---- Trial interface ---------------------------------------------------

    /**
     * @brief Close the current trial manually (only needed when autoAdvance is false).
     *
     * Runs `ILC::updateFeedforward()` and rewinds the step index to 0.
     */
    void endTrial();

    /** @brief Number of completed trials (equals ILC::trialIndex()). */
    int trialIndex() const noexcept { return ilc_.trialIndex(); }
    /** @brief Step index within the current trial, in [0, trialLength). */
    int stepIndex() const noexcept { return k_; }
    /** @brief true while still in a recording-only trial (no feedforward applied). */
    bool learning() const noexcept { return ilc_.trialIndex() < p_.learnTrials; }
    /** @brief RMS tracking error of the last completed trial. */
    double lastRMSError() const noexcept { return ilc_.lastRMSError(); }

    // ---- Diagnostics -------------------------------------------------------

    /** @brief Learned feedforward contribution from the last compute() call. */
    double feedforwardTerm() const noexcept { return u_ff_; }
    /** @brief Last applied command u[k-1]. */
    double lastOutput() const noexcept { return u_prev_; }
    /** @brief Read-only access to the underlying ILC. */
    const ILC &ilc() const noexcept { return ilc_; }
    /** @brief Mutable access to the nominal controller. */
    const std::shared_ptr<IController> &nominalController() const noexcept { return nominal_; }

private:
    std::shared_ptr<IController> nominal_;
    ILC ilc_;
    LearningFFParams p_;
    double Ts_;

    bool flip_record_ = false; ///< true when the nominal uses e = y - r; ILC needs r - y.
    int k_ = 0;                ///< Step index within the current trial.
    double u_ff_ = 0.0;        ///< Last learned feedforward contribution.
    double u_prev_ = 0.0;      ///< Previous command u[k-1] (NaN-guard hold value).

    mutable Eigen::VectorXd notify_buf_{Eigen::VectorXd::Constant(1, 0.0)};
};

} // namespace ctrl

CTRL_REGISTER_FEATURE(two_dof_controller)
CTRL_REGISTER_FEATURE(learning_feedforward)
