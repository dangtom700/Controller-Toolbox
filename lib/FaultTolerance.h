#pragma once
/**
 * @file FaultTolerance.h
 * @brief Fault detection and fault-tolerant control: MismatchDetector (CUSUM on estimator
 *        innovations, header-only), FaultClassifier (sorts a residual history into sensor bias,
 *        sensor noise, actuator loss or actuator stuck) and FTCSupervisor (switches a
 *        Supervisory ControllerStack to the controller registered for the classified fault).
 *
 * One family file (2026-12-18 LEAN-2; absorbs MismatchDetector.h, FaultClassifier.h and
 * FTCSupervisor.h). Each class keeps its own documentation block below.
 */
#include "ControllerMonitor.h"   // for CUSUMChart (reused as-is)
#include "ControllerRegistry.h"
#include "ControllerStack.h"
#include "IController.h"
#include <Eigen/Dense>
#include <array>
#include <cmath>
#include <memory>
#include <optional>
#include <string>

namespace ctrl {

// =============================================================================================
// MismatchDetector
// =============================================================================================

/**
 * @brief Real-time model-plant mismatch detection via CUSUM on innovation sequence (D1).
 *
 * `MismatchDetector` runs a two-sided CUSUM chart on the normalised innovation
 * (prediction error) from a `KalmanFilter` or `MovingHorizonEstimator`.  A
 * persistent upward shift in the innovation magnitude indicates that the filter
 * model no longer describes the plant accurately - i.e., model-plant mismatch.
 *
 * **Algorithm (two-sided CUSUM on innovation RMS):**
 * @code
 *   v_rms[k] = ||innovation[k]|| / sqrt(p)    // p = measurement dimension
 *   C_plus[k]  = max(0, C_plus[k-1]  + v_rms[k] - sigma*(1 + k_cusum))
 *   C_minus[k] = max(0, C_minus[k-1] - v_rms[k] - sigma*(1 + k_cusum))
 *   Alarm: C_plus >= h_threshold*sigma  OR  C_minus >= h_threshold*sigma
 * @endcode
 *
 * **Typical usage (after enabling on a KalmanFilter):**
 * @code
 *   ctrl::MismatchDetectorParams dp;
 *   dp.sigma      = 0.1;   // expected innovation RMS when model is correct
 *   dp.k_cusum    = 0.5;   // standard CUSUM slack (half-sigma)
 *   dp.h_threshold = 5.0;  // fire after ~10-20 samples of sustained shift
 *
 *   kf.enableMismatchDetection(dp);
 *   // ...
 *   kf.step(y, u);
 *   if (kf.mismatchDetected())
 *       std::puts("[D1] Model-plant mismatch detected - consider re-estimation.");
 * @endcode
 *
 * **Tuning sigma:**
 * Run the filter with a known-good model for a period, collect innovation samples,
 * and set `sigma = sample_std(||innov||/sqrt(p))`.  For a correctly tuned KF the
 * innovation is white with zero mean; a well-tuned filter in steady state has
 * `||innov||/sqrt(p) approx = sqrt(trace(S)/p)` where `S = C*P*C' + R`.
 *
 * @see ControllerMonitor.h - CUSUMChart (same algorithm, different wrapping).
 * @see KalmanFilter.h     - enableMismatchDetection().
 * @see MovingHorizonEstimator.h - enableMismatchDetection().
 */

/**
 * @brief Parameters for MismatchDetector.
 */
struct MismatchDetectorParams
{
    double sigma       = 1.0;   ///< Expected in-control innovation RMS (user must tune).
    double k_cusum     = 0.5;   ///< CUSUM slack in multiples of sigma (standard: 0.5).
    double h_threshold = 5.0;   ///< Detection threshold in multiples of sigma (standard: 4-5).
};

/**
 * @brief CUSUM-based model-plant mismatch detector for KF / MHE innovation sequences.
 *
 * Feed normalised innovations step-by-step via `update()`.  Query `detected()` and
 * `score()` at any time.  Does not depend on `IController` or observer infrastructure -
 * it is a plain stateful object that can also be used independently.
 */
class MismatchDetector
{
public:
    /** @brief Construct with optional parameters. */
    explicit MismatchDetector(const MismatchDetectorParams& p = {})
        : params_(p)
    {
        syncCusum();
    }

    /**
     * @brief Feed a scalar innovation sample (normalised by user).
     * @param scalar_innov  Normalised scalar innovation e.g. ||innov||/sqrt(p).
     */
    void update(double scalar_innov)
    {
        // Use absolute value so both sign conventions produce upward shifts.
        detected_ = cusum_.update(std::abs(scalar_innov));
    }

    /**
     * @brief Feed a vector innovation (computes ||v||/sqrt(p) internally).
     * @param innov  Innovation vector (p * 1).
     *
     * @note Zero-size innovation (e.g. called before the first measurement arrives)
     *       is handled safely: the scalar fed to the CUSUM is `||innov||` (= 0), so the
     *       CUSUM starts from zero and will not spuriously trigger the detector.
     *       The guard `sqrt(max(p,1))` avoids a division-by-zero on empty vectors.
     */
    void update(const Eigen::VectorXd& innov)
    {
        const double n = static_cast<double>(innov.size());
        // Guard: if innov is empty (p == 0), treat as p == 1 to avoid division-by-zero.
        update(innov.norm() / std::sqrt(n > 0.0 ? n : 1.0));
    }

    /**
     * @brief @c true if the CUSUM statistic has exceeded the detection threshold.
     *
     * Remains @c true until @c reset() is called; use @c score() to inspect magnitude.
     */
    bool detected() const { return detected_; }

    /**
     * @brief Current CUSUM statistic max(C+, C-) in raw units (not normalised by sigma).
     *
     * Compare against `h_threshold * sigma` for a threshold-relative reading.
     */
    double score() const { return cusum_.statistic(); }

    /** @brief Reset CUSUM accumulators and detection flag. */
    void reset()
    {
        cusum_.reset();
        detected_ = false;
    }

    /** @brief Update parameters (resets CUSUM to apply new thresholds cleanly). */
    void setParams(const MismatchDetectorParams& p)
    {
        params_ = p;
        syncCusum();
        reset();
    }

    /** @brief Read-only access to current parameters. */
    const MismatchDetectorParams& params() const { return params_; }

    /** @brief Direct access to the underlying CUSUMChart (read-only). */
    const CUSUMChart& cusum() const { return cusum_; }

private:
    void syncCusum()
    {
        cusum_.target = 0.0;             // innovation mean = 0 when consistent
        cusum_.sigma  = params_.sigma;
        cusum_.k      = params_.k_cusum;
        cusum_.h      = params_.h_threshold;
    }

    MismatchDetectorParams params_;
    CUSUMChart             cusum_;
    bool                   detected_ = false;
};

// =============================================================================================
// FaultClassifier
// =============================================================================================

/**
 * @brief Heuristic fault-type classifier over rolling residual statistics (Phase 3 Roadmap
 *        Phase 2 DT4).
 *
 * Distinguishes the four `tools/fault_injector.py` fault kinds using two structurally different
 * signatures recoverable from a scalar residual stream:
 *  - Actuator faults (loss, stuck) break the causal link between commanded u and measured y.
 *  - Sensor faults (bias, noise) leave that causal link intact but corrupt the residual's own
 *    distribution (persistent offset vs. elevated variance).
 *
 * This is a **heuristic** classifier, not a rigorous structured-residual FDI observer bank - a
 * genuinely ambiguous fault can still misclassify; see the design spec for the full rationale.
 *
 * @see archive/docs/superpowers/specs/2026-06-25-ftc-reconfiguration-design.md
 */

/** @brief Fault categories FaultClassifier distinguishes. */
enum class FaultType
{
    None,
    SensorBias,
    SensorNoise,
    ActuatorLoss,
    ActuatorStuck
};

/** @brief Parameters for FaultClassifier. */
struct FaultDetectorParams
{
    double residual_threshold = 3.0; ///< Absolute RMS(innovation) above which a fault is suspected.
    int confirm_window = 5;           ///< Rolling history length (>= 3).
    double corr_threshold = 0.3;      ///< |corr(du_cmd, dy_meas)| below this -> actuator suspected.
    double bias_threshold = 2.0;      ///< |mean(innov)|/stddev(innov) above this -> SensorBias.
    double stuck_du_threshold = 1e-3; ///< stddev(u_cmd) below this -> ActuatorStuck.
};

/**
 * @brief Heuristic per-step fault classifier over a rolling (innovation, u_cmd, y_meas) window.
 */
class FaultClassifier
{
public:
    explicit FaultClassifier(const FaultDetectorParams &p = {});

    /** @brief Feed one new residual sample and return the classified fault type. */
    FaultType classify(double innovation, double u_cmd, double y_meas);

    /** @brief Clear rolling history. */
    void reset();

private:
    FaultDetectorParams p_;
    Eigen::VectorXd innovHist_, uHist_, yHist_; // fixed-size circular buffers, size confirm_window
    int count_ = 0;
    int head_ = 0;
};

// =============================================================================================
// FTCSupervisor
// =============================================================================================

/**
 * @brief Fault-tolerant control reconfiguration on top of ControllerStack (Phase 3 Roadmap
 *        Phase 2 DT4).
 *
 * Closes the loop from fault detection to controller reconfiguration: a FaultClassifier drives
 * which single ControllerStack entry is `active` via ControllerStack::setActive(), reusing its
 * existing Supervisory-mode bumpless transfer wholesale - no ControllerStack changes needed.
 *
 * @see archive/docs/superpowers/specs/2026-06-25-ftc-reconfiguration-design.md
 */

/**
 * @brief Reconfiguring supervisor: classifies faults and switches ControllerStack entries.
 */
class FTCSupervisor : public IController
{
public:
    /**
     * @param stack Pre-populated ControllerStack (Supervisory mode); every entry that will be
     *        referenced by registerFaultResponse() must already be added via addController(),
     *        with no activationCondition (eligibility is driven entirely by this class).
     * @param fp Fault classifier parameters.
     * @param Ts Sample time [s].
     */
    FTCSupervisor(std::shared_ptr<ControllerStack> stack, const FaultDetectorParams &fp,
                  double Ts);

    /**
     * @brief Register which stack entry handles a given fault. FaultType::None registers the
     *        nominal/default controller - required exactly like every other fault type.
     * @param controllerName Must already have been added to the stack via addController().
     * @throws std::invalid_argument if controllerName is not found in the stack -
     *         ControllerStack::setActive() itself silently no-ops on an unknown name, so this
     *         class validates explicitly rather than letting a typo fail silently at runtime.
     */
    void registerFaultResponse(FaultType fault, const std::string &controllerName);

    /**
     * @brief Feed the latest residual triple. Call once per step BEFORE compute(), typically
     *        right after a KalmanFilter::update() call:
     *        feedResidual(kf.mismatch_score()-style innovation, u_prev, y_meas).
     */
    void feedResidual(double innovation, double u_cmd, double y_meas);

    double compute(double error) override;
    void reset() override;
    double sampleTime() const override { return Ts_; }

    FaultType currentFault() const { return currentFault_; }

private:
    std::shared_ptr<ControllerStack> stack_;
    FaultClassifier classifier_;
    std::array<std::string, 5> faultResponse_; // indexed by static_cast<int>(FaultType)
    FaultType currentFault_ = FaultType::None;
    FaultType lastApplied_ = FaultType::None;
    bool everApplied_ = false;
    double lastInnovation_ = 0.0, lastUCmd_ = 0.0, lastYMeas_ = 0.0;
    double u_prev_ = 0.0;
    double Ts_;
};

} // namespace ctrl

CTRL_REGISTER_FEATURE(mismatch_detector)
CTRL_REGISTER_FEATURE(fault_classifier)
CTRL_REGISTER_FEATURE(ftc_supervisor)
