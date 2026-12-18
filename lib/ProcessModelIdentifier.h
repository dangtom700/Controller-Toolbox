#pragma once
/**
 * @file ProcessModelIdentifier.h
 * @brief Step-response process-model identification: FOPDTIdentifier (first order plus dead
 *        time) and SOPDTIdentifier (second order plus dead time), each with an IMC-PID rule.
 *
 * One family file (2026-12-16 lean-lib consolidation; replaces FOPDTIdentifier.h and
 * SOPDTIdentifier.h). The two classes keep separate public APIs; their shared preprocessing
 * (step alignment, ZN tangent, percentage crossings, PID packing) lives once in
 * ProcessModelIdentifier.cpp.
 */
#include "DiscretePID.h"
#include <functional>
#include <stdexcept>
#include <vector>

namespace ctrl {

// =============================================================================================
// FOPDTIdentifier
// =============================================================================================

/**
 * @brief First-Order Plus Dead-Time (FOPDT) step-response identification.
 *
 * Fits the continuous-time model:
 * @code
 *   G(s) = K * exp(-theta * s) / (tau * s + 1)
 * @endcode
 * to an open-loop step-response data set (time vector, measured output).
 *
 * **Two identification methods:**
 *
 * 1. **Graphical (Ziegler-Nichols tangent method, default):**
 *    - K    = (y_final - y_initial) / stepMagnitude
 *    - theta = intercept of the steepest tangent with the y=y_initial line
 *    - tau   = t_{63.2%} - theta  (time constant = time to 63.2% of final value)
 *    - Fast, robust, used in PDC Module 06 (pdc-master reference).
 *
 * 2. **Optimization (least-squares refinement):**
 *    - Golden-section search on (theta, tau) pairs minimising SSE over the data.
 *    - More accurate for noisy data or unusual response shapes.
 *
 * **IMC-PID tuning rule (Rivera 1986):**
 * Given the identified model and a desired closed-loop speed lambda_c [s]:
 * @code
 *   Kp  = (2*tau + theta) / (2*K * (lambda_c + theta))   (same rule as StepResponseTuner IMC)
 *   Ti  = tau + theta/2         [s]
 *   Td  = tau * theta / (2*tau + theta)  [s]   (PID; set to 0 for PI)
 * @endcode
 *
 * **Usage:**
 * @code
 *   ctrl::FOPDTIdentifier id(t_vec, y_vec, step_mag, step_time);
 *   auto m = id.identify();
 *   std::cout << "K=" << m.K << " tau=" << m.tau << " theta=" << m.theta << "\n";
 *
 *   // Auto-tune PID with IMC rule, lambda_c = 2*theta:
 *   auto pp = ctrl::FOPDTIdentifier::imcTuning(m, 2.0 * m.theta, Ts);
 *   ctrl::DiscretePID pid(pp, Ts);
 * @endcode
 *
 * @see pdc-master/Module_06/1_Topic/FirstOrderPlusDeadTime_1.py
 * @see Rivera, Morari & Skogestad, "Internal Model Control", Ind. Eng. Chem. (1986).
 * @see Ziegler & Nichols, "Optimum Settings for Automatic Controllers", ASME (1942).
 */

/**
 * @brief Identified FOPDT model parameters.
 */
struct FOPDTModel
{
    double K;        ///< Process gain [output_unit / input_unit].
    double tau;      ///< Time constant [s]. Process variable reaches 63.2% of K at t=theta+tau.
    double theta;    ///< Dead time [s]. Output is flat for t in [t_step, t_step + theta].
    double fitRMSE;  ///< RMS residual of the model fit over the identification data [output_unit].
};

/**
 * @brief FOPDT identification method selector.
 */
enum class FOPDTMethod
{
    Graphical,    ///< Tangent + 63.2% intercept (fast; PDC Module 06 graphical method).
    Optimization, ///< Golden-section least-squares refinement (slower; more accurate).
};

/**
 * @brief First-Order Plus Dead-Time step-response identifier.
 */
class FOPDTIdentifier
{
public:
    /**
     * @brief Construct from open-loop step-response data.
     *
     * @param times         Time vector [s], monotonically increasing.
     * @param outputs       Measured output vector (same length as times).
     * @param stepMagnitude Magnitude of the step change in the manipulated variable.
     * @param stepTime      Time at which the step was applied [s] (default 0).
     *
     * @throws std::invalid_argument On dimension mismatch, constant output, or empty data.
     */
    FOPDTIdentifier(const std::vector<double> &times,
                    const std::vector<double> &outputs,
                    double stepMagnitude,
                    double stepTime = 0.0);

    /**
     * @brief Identify FOPDT parameters (K, tau, theta).
     *
     * @param method Identification method (default: Graphical).
     * @return FOPDTModel with K, tau, theta, and fitRMSE.
     */
    FOPDTModel identify(FOPDTMethod method = FOPDTMethod::Graphical) const;

    /**
     * @brief Evaluate the fitted FOPDT model step response at time @p t.
     *
     * Returns @c y0 + K * stepMagnitude * (1 - exp(-(t - stepTime - theta) / tau))
     * for t >= stepTime + theta, otherwise y0.
     *
     * @param m Identified FOPDT model.
     * @param t Evaluation time [s].
     * @return Predicted output at time t.
     */
    double evaluate(const FOPDTModel &m, double t) const;

    /**
     * @brief IMC-PID tuning from a FOPDT model (Rivera 1986).
     *
     * Yields a PID controller with:
     * @code
     *   Kp = (2*tau + theta) / (2*K * (lambdaC + theta))   (same as StepResponseTuner IMC)
     *   Ti = tau + theta/2
     *   Td = tau * theta / (2 * tau + theta)   [set to 0 for PI mode]
     * @endcode
     *
     * Rule of thumb: lambdaC = (1..3) * max(theta, tau) gives moderate speed;
     * lambdaC = theta/2 for aggressive response.
     *
     * @param model    Identified FOPDT model.
     * @param lambdaC  Closed-loop time constant [s]. Larger = more conservative.
     * @param Ts       Controller sample time [s].
     * @param piOnly   If true, Td is set to zero (PI instead of PID).
     * @return DiscretePIDParams ready for DiscretePID construction.
     */
    static PIDParams imcTuning(const FOPDTModel &model, double lambdaC,
                               double Ts, bool piOnly = false);

private:
    std::vector<double> t_;     // times relative to stepTime
    std::vector<double> y_;     // outputs (shifted so y[0] = 0)
    double              step_;  // stepMagnitude
    double              y0_;    // initial output level
    double              Ts_data_; // average sample interval [s]

    FOPDTModel identifyGraphical() const;
    FOPDTModel identifyOptimization() const;

    // SSE of FOPDT model (K_norm=1) given (theta, tau) over data
    double modelSSE(double K_norm, double tau, double theta) const;

};

// =============================================================================================
// SOPDTIdentifier
// =============================================================================================

/**
 * @brief Second-Order Plus Dead-Time (SOPDT) step-response identification.
 *
 * Fits the continuous-time model:
 * @code
 *   G(s) = K * exp(-theta * s) / ((tau1 * s + 1)(tau2 * s + 1))
 * @endcode
 * to an open-loop step-response data set.  Supports two identification methods
 * and an IMC-PID tuning rule.
 *
 * **Step response (overdamped, tau1 >= tau2 > 0):**
 * @code
 *   y(t) = K * u_step * [1 - (tau1*exp(-(t-theta)/tau1) - tau2*exp(-(t-theta)/tau2)) / (tau1 - tau2)]
 * @endcode
 * For critically damped (tau1 = tau2 = tau):
 * @code
 *   y(t) = K * u_step * [1 - (1 + (t-theta)/tau) * exp(-(t-theta)/tau)]
 * @endcode
 *
 * **Two identification methods:**
 *
 * 1. **Graphical (tangent + percentage-crossing):**
 *    - theta from ZN tangent intercept with y = y_initial (same as FOPDT).
 *    - tau_sum = tau1 + tau2 from 63.2% crossing.
 *    - Ratio tau1/tau2 estimated from the 28.3% crossing time relative to tau_sum.
 *    - Fast; good starting point for the optimization method.
 *
 * 2. **Optimization (least-squares):**
 *    - Outer golden-section on theta, middle on tau1, inner on tau2, minimising SSE.
 *    - Enforces tau1 >= tau2 so the model is uniquely ordered.
 *    - More accurate for noisy data or asymmetric responses.
 *
 * **IMC-PID tuning rule for SOPDT (Rivera 1986 extended):**
 * @code
 *   tau_eq = tau1 + tau2
 *   Kp  = tau_eq / (K * (lambdaC + theta / 2))
 *   Ti  = tau_eq
 *   Td  = tau1 * tau2 / (tau1 + tau2)  [set to 0 for PI mode]
 * @endcode
 *
 * **Usage:**
 * @code
 *   ctrl::SOPDTIdentifier id(t_vec, y_vec, step_mag);
 *   auto m = id.identify();           // graphical by default
 *   auto mo = id.identify(ctrl::SOPDTMethod::Optimization);
 *   auto pp = ctrl::SOPDTIdentifier::imcTuning(mo, 2.0 * mo.theta, Ts);
 *   ctrl::DiscretePID pid(pp, Ts);
 * @endcode
 *
 * @see FOPDTIdentifier for first-order identification.
 * @see pdc-master/Module_07/1_Topic/FirstOrderOptimization_*.py (reference data).
 * @see Rivera, Morari & Skogestad, "Internal Model Control", Ind. Eng. Chem. (1986).
 */

/**
 * @brief Identified SOPDT model parameters.
 */
struct SOPDTModel
{
    double K;        ///< Process gain [output_unit / input_unit].
    double tau1;     ///< Dominant time constant [s] (tau1 >= tau2).
    double tau2;     ///< Fast time constant [s].
    double theta;    ///< Dead time [s].
    double fitRMSE;  ///< RMS residual over the identification data [output_unit].
};

/**
 * @brief SOPDT identification method selector.
 */
enum class SOPDTMethod
{
    Graphical,    ///< Tangent + 63.2% + 28.3% crossing method (fast).
    Optimization, ///< Nested golden-section least-squares (slower, more accurate).
};

/**
 * @brief Second-Order Plus Dead-Time step-response identifier.
 */
class SOPDTIdentifier
{
public:
    /**
     * @brief Construct from open-loop step-response data.
     *
     * @param times         Time vector [s], monotonically increasing.
     * @param outputs       Measured output vector (same length as times).
     * @param stepMagnitude Magnitude of the step change in the manipulated variable.
     * @param stepTime      Time at which the step was applied [s] (default 0).
     *
     * @throws std::invalid_argument On dimension mismatch, constant output, or insufficient data.
     */
    SOPDTIdentifier(const std::vector<double> &times,
                    const std::vector<double> &outputs,
                    double stepMagnitude,
                    double stepTime = 0.0);

    /**
     * @brief Identify SOPDT parameters (K, tau1, tau2, theta).
     *
     * @param method Identification method (default: Graphical).
     * @return SOPDTModel with K, tau1, tau2, theta, and fitRMSE.
     */
    SOPDTModel identify(SOPDTMethod method = SOPDTMethod::Graphical) const;

    /**
     * @brief Evaluate the fitted SOPDT model step response at time @p t.
     *
     * @param m Identified SOPDT model.
     * @param t Evaluation time [s].
     * @return Predicted output at time t.
     */
    double evaluate(const SOPDTModel &m, double t) const;

    /**
     * @brief IMC-PID tuning from a SOPDT model (Rivera 1986 extended for SOPDT).
     *
     * Uses the equivalent FOPDT approximation tau_eq = tau1 + tau2:
     * @code
     *   Kp = tau_eq / (K * (lambdaC + theta / 2))
     *   Ti = tau_eq
     *   Td = tau1 * tau2 / (tau1 + tau2)   [zero for PI mode]
     * @endcode
     *
     * Rule of thumb: lambdaC = (1..2) * max(tau_eq, theta) for moderate speed.
     *
     * @param model    Identified SOPDT model.
     * @param lambdaC  Desired closed-loop time constant [s]. Larger = more conservative.
     * @param Ts       Controller sample time [s].
     * @param piOnly   If true, Td is set to zero (PI mode).
     * @return DiscretePIDParams ready for DiscretePID construction.
     */
    static PIDParams imcTuning(const SOPDTModel &model, double lambdaC,
                               double Ts, bool piOnly = false);

private:
    std::vector<double> t_;     ///< Times relative to stepTime.
    std::vector<double> y_;     ///< Outputs shifted so y[0] = 0.
    double              step_;  ///< stepMagnitude.
    double              y0_;    ///< Initial output level.
    double              Ts_data_; ///< Average sample interval [s].

    SOPDTModel identifyGraphical() const;
    SOPDTModel identifyOptimization() const;

    /// Evaluate SOPDT step response (zero-referenced, normalized by step_).
    /// Returns K * step_ * sopdt_unitstep(t, tau1, tau2) for t > theta, else 0.
    double sopdtResponse(double t, double K_norm, double tau1, double tau2,
                         double theta) const;

    /// SSE of SOPDT model over data.
    double modelSSE(double K_norm, double tau1, double tau2, double theta) const;

};

} // namespace ctrl
