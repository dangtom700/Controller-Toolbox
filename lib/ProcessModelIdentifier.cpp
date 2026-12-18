#include "ProcessModelIdentifier.h"
#include "Numerics.h"
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <stdexcept>
#include <string>
#include <tuple>

namespace ctrl {

// =============================================================================
// Shared step-response helpers (FOPDT and SOPDT)
// =============================================================================

namespace {

/// Align the data to the step: keep samples at/after stepTime, shift time so the step is at
/// t = 0 and output so the pre-step level is 0. Fills t, y, y0 and the mean sample interval.
void prepareStepData(const char *who,
                     const std::vector<double> &times, const std::vector<double> &outputs,
                     double stepMagnitude, double stepTime,
                     std::size_t minTotal, std::size_t minAfterStep,
                     std::vector<double> &t, std::vector<double> &y,
                     double &y0, double &Ts_data)
{
    const std::string w(who);
    if (times.size() != outputs.size())
        throw std::invalid_argument(w + ": times and outputs must have the same length.");
    if (times.size() < minTotal)
        throw std::invalid_argument(w + ": need at least " + std::to_string(minTotal)
                                    + " data points.");
    if (std::abs(stepMagnitude) < 1e-14)
        throw std::invalid_argument(w + ": stepMagnitude must be non-zero.");

    // First index at or after stepTime
    std::size_t start = 0;
    while (start < times.size() && times[start] < stepTime - 1e-12)
        ++start;
    if (start == times.size())
        throw std::invalid_argument(w + ": stepTime is beyond the data range.");

    // Initial output level = value just before step (or at start if no pre-step data)
    y0 = (start > 0) ? outputs[start - 1] : outputs[start];

    t.reserve(times.size() - start);
    y.reserve(times.size() - start);
    for (std::size_t i = start; i < times.size(); ++i) {
        t.push_back(times[i] - stepTime);
        y.push_back(outputs[i] - y0);
    }

    if (t.size() < minAfterStep)
        throw std::invalid_argument(w + ": fewer than " + std::to_string(minAfterStep)
                                    + " data points remain after stepTime.");

    Ts_data = (t.back() - t.front()) / static_cast<double>(t.size() - 1);
}

/// Ziegler-Nichols tangent: dead time = intercept of the steepest (centred-difference)
/// tangent with y = 0, clamped at 0. Returns 0 if the response never rises.
double tangentDeadTime(const std::vector<double> &t, const std::vector<double> &y)
{
    const int N = static_cast<int>(y.size());
    double max_slope = 0.0;
    int    slope_idx = 1;
    for (int i = 1; i < N - 1; ++i) {
        const double dt = t[i + 1] - t[i - 1];
        if (dt < 1e-14) continue;
        const double slope = (y[i + 1] - y[i - 1]) / dt;
        if (slope > max_slope) { max_slope = slope; slope_idx = i; }
    }
    if (max_slope > 1e-14)
        return std::max(0.0, t[slope_idx] - y[slope_idx] / max_slope);
    return 0.0;
}

/// First time y crosses @p level upward (linear interpolation); @p fallback if it never does.
double crossingTime(const std::vector<double> &t, const std::vector<double> &y,
                    double level, double fallback)
{
    const int N = static_cast<int>(y.size());
    for (int i = 0; i < N - 1; ++i) {
        if (y[i] <= level && y[i + 1] >= level) {
            const double frac = (level - y[i]) / (y[i + 1] - y[i] + 1e-30);
            return t[i] + frac * (t[i + 1] - t[i]);
        }
    }
    return fallback;
}

/// Ideal (Kp, Ti, Td) -> parallel-form PIDParams, unbounded output, N = 10.
PIDParams pidFromIdeal(double Kp, double Ti, double Td)
{
    PIDParams pp;
    pp.Kp   = Kp;
    pp.Ki   = (Ti > 1e-12) ? Kp / Ti : 0.0;
    pp.Kd   = Kp * Td;
    pp.N    = 10.0;  // derivative filter coefficient (10 = moderate filtering)
    pp.uMin = -std::numeric_limits<double>::infinity();
    pp.uMax =  std::numeric_limits<double>::infinity();
    return pp;
}

} // namespace

// =============================================================================
// FOPDTIdentifier
// =============================================================================

FOPDTIdentifier::FOPDTIdentifier(const std::vector<double> &times,
                                 const std::vector<double> &outputs,
                                 double stepMagnitude,
                                 double stepTime)
    : step_(stepMagnitude)
{
    prepareStepData("FOPDTIdentifier", times, outputs, stepMagnitude, stepTime,
                    4, 3, t_, y_, y0_, Ts_data_);
}

FOPDTModel FOPDTIdentifier::identify(FOPDTMethod method) const
{
    return (method == FOPDTMethod::Optimization) ? identifyOptimization()
                                                 : identifyGraphical();
}

double FOPDTIdentifier::evaluate(const FOPDTModel &m, double t) const
{
    const double dt = t - m.theta;   // t relative to step application
    if (dt <= 0.0) return y0_;
    return y0_ + m.K * step_ * (1.0 - std::exp(-dt / m.tau));
}

// IMC-PID tuning (Rivera, Morari & Skogestad 1986)
PIDParams FOPDTIdentifier::imcTuning(const FOPDTModel &m, double lambdaC,
                                     double Ts, bool piOnly)
{
    (void)Ts;  // reserved for future discrete IMC; continuous formula used here
    if (lambdaC <= 0.0)
        throw std::invalid_argument("FOPDTIdentifier::imcTuning: lambdaC must be > 0.");

    const double tau = std::max(m.tau,   1e-9);
    const double th  = std::max(m.theta, 0.0);

    const double Ti = tau + 0.5 * th;
    const double Td = piOnly ? 0.0 : (tau * th) / (2.0 * tau + th);
    // Same IMC rule as StepResponseTuner (PIDTuningRule::IMC); unified in LEAN-2 (Part 78).
    const double Kp = (2.0 * tau + th) / (2.0 * m.K * (lambdaC + th));
    return pidFromIdeal(Kp, Ti, Td);
}

// Graphical method: ZN tangent -> theta, 63.2% crossing -> tau.
FOPDTModel FOPDTIdentifier::identifyGraphical() const
{
    const int    N       = static_cast<int>(y_.size());
    const double y_final = y_.back();
    const double K       = y_final / step_;

    const double theta = tangentDeadTime(t_, y_);
    const double t_632 = crossingTime(t_, y_, 0.632 * y_final, t_.back());
    const double tau   = std::max(t_632 - theta, Ts_data_);

    return {K, tau, theta, std::sqrt(modelSSE(K, tau, theta) / N)};
}

// Optimization: golden-section on theta (outer) and tau (inner), minimising SSE.
FOPDTModel FOPDTIdentifier::identifyOptimization() const
{
    const int    N       = static_cast<int>(y_.size());
    const double y_final = y_.back();
    const double K       = y_final / step_;
    const double T       = t_.back();

    // For a fixed theta, minimise SSE over tau via golden-section
    auto best_tau_sse = [&](double theta) -> std::pair<double, double> {
        const double tau_lo  = Ts_data_;
        const double tau_hi  = std::max(T - theta, 2.0 * Ts_data_);
        const double opt_tau = numerics::goldenSection(
            [&](double tau) { return modelSSE(K, tau, theta); },
            tau_lo, tau_hi);
        return {opt_tau, modelSSE(K, opt_tau, theta)};
    };

    const double opt_theta = numerics::goldenSection(
        [&](double theta) { return best_tau_sse(theta).second; },
        0.0, 0.5 * T);

    auto [opt_tau, sse] = best_tau_sse(opt_theta);
    return {K, opt_tau, opt_theta, std::sqrt(sse / N)};
}

double FOPDTIdentifier::modelSSE(double K_norm, double tau, double theta) const
{
    double sse = 0.0;
    for (std::size_t i = 0; i < y_.size(); ++i) {
        const double dt    = t_[i] - theta;
        const double y_hat = (dt > 0.0) ? K_norm * step_ * (1.0 - std::exp(-dt / tau)) : 0.0;
        const double e     = y_[i] - y_hat;
        sse += e * e;
    }
    return sse;
}

// =============================================================================
// SOPDTIdentifier
// =============================================================================

SOPDTIdentifier::SOPDTIdentifier(const std::vector<double> &times,
                                 const std::vector<double> &outputs,
                                 double stepMagnitude,
                                 double stepTime)
    : step_(stepMagnitude)
{
    prepareStepData("SOPDTIdentifier", times, outputs, stepMagnitude, stepTime,
                    5, 4, t_, y_, y0_, Ts_data_);
}

SOPDTModel SOPDTIdentifier::identify(SOPDTMethod method) const
{
    return (method == SOPDTMethod::Optimization) ? identifyOptimization()
                                                 : identifyGraphical();
}

double SOPDTIdentifier::evaluate(const SOPDTModel &m, double t) const
{
    return y0_ + sopdtResponse(t - m.theta, m.K, m.tau1, m.tau2, 0.0);
}

// IMC-PID tuning (Rivera 1986 SOPDT extension): equivalent first-order tau_eq = tau1 + tau2.
PIDParams SOPDTIdentifier::imcTuning(const SOPDTModel &m, double lambdaC,
                                     double Ts, bool piOnly)
{
    (void)Ts;  // reserved for future discrete IMC; continuous formula used here
    if (lambdaC <= 0.0)
        throw std::invalid_argument(
            "SOPDTIdentifier::imcTuning: lambdaC must be > 0.");

    const double tau1  = std::max(m.tau1,  1e-9);
    const double tau2  = std::max(m.tau2,  0.0);
    const double theta = std::max(m.theta, 0.0);
    const double tauEq = tau1 + tau2;

    const double Ti = tauEq;
    const double Td = piOnly ? 0.0 : (tau1 * tau2) / tauEq;
    const double Kp = tauEq / (m.K * (lambdaC + 0.5 * theta));
    return pidFromIdeal(Kp, Ti, Td);
}

// SOPDT step response, zero-referenced; dt = t - theta (time past the dead-time horizon).
double SOPDTIdentifier::sopdtResponse(double dt, double K_norm,
                                      double tau1, double tau2,
                                      double /*theta*/) const
{
    if (dt <= 0.0) return 0.0;

    const double tol = 1e-9 * (tau1 + tau2 + 1e-30);
    double unit_step;
    if (std::abs(tau1 - tau2) < tol) {
        // Critically damped: 1 - (1 + dt/tau)*exp(-dt/tau)
        const double tau = 0.5 * (tau1 + tau2);
        unit_step = 1.0 - (1.0 + dt / tau) * std::exp(-dt / tau);
    } else {
        // Overdamped: 1 - (tau1*exp(-dt/tau1) - tau2*exp(-dt/tau2)) / (tau1-tau2)
        unit_step = 1.0 - (tau1 * std::exp(-dt / tau1)
                         - tau2 * std::exp(-dt / tau2)) / (tau1 - tau2);
    }
    return K_norm * step_ * unit_step;
}

// =============================================================================
// Graphical method
//   theta  : ZN tangent intercept (same as FOPDT)
//   tau_sum: 63.2%-crossing minus theta
//   tau1/tau2 split: estimated from 28.3%-crossing relative to tau_sum.
//     For FOPDT:  t_28.3 / t_63.2 = -ln(1-0.283) / 1.0 = 0.332
//     For SOPDT (equal poles): approximately 0.530
//   Interpolate linearly between these two extremes.
// =============================================================================

SOPDTModel SOPDTIdentifier::identifyGraphical() const
{
    const int    N       = static_cast<int>(y_.size());
    const double y_final = y_.back();
    const double K       = y_final / step_;

    const double theta   = tangentDeadTime(t_, y_);
    const double t_632   = crossingTime(t_, y_, 0.632 * y_final, t_.back());
    const double tau_sum = std::max(t_632 - theta, 2.0 * Ts_data_);

    // 28.3% crossing -> tau1/tau2 ratio (fallback: midpoint of the 63.2% time)
    const double t_283 = crossingTime(t_, y_, 0.283 * y_final, t_632 * 0.5);

    const double ratio_28 = std::max(0.0, (t_283 - theta) / (tau_sum + 1e-30));
    // Map ratio from [0.332, 0.530] to split alpha in [0, 0.5]
    // alpha=0 -> equal poles (tau1=tau2=tau_sum/2), alpha=0.5 -> FOPDT-like (tau2~0)
    constexpr double r_fopdt = 0.332;
    constexpr double r_crit  = 0.530;
    double alpha = 0.5 * (ratio_28 - r_crit) / (r_fopdt - r_crit + 1e-30);
    alpha = std::max(0.0, std::min(0.45, alpha));

    // tau1 is the dominant (larger) pole
    const double tau1 = tau_sum * (0.5 + alpha);
    const double tau2 = std::max(tau_sum * (0.5 - alpha), Ts_data_);

    return {K, tau1, tau2, theta, std::sqrt(modelSSE(K, tau1, tau2, theta) / N)};
}

// =============================================================================
// Optimization via nested golden-section search on (theta, tau1, tau2)
//   Outer: theta in [0, 0.5*T]
//   Middle: tau1 in [Ts_data, T - theta]
//   Inner: tau2 in [Ts_data, tau1]   (enforce tau1 >= tau2)
// =============================================================================

SOPDTModel SOPDTIdentifier::identifyOptimization() const
{
    const int    N       = static_cast<int>(y_.size());
    const double y_final = y_.back();
    const double K       = y_final / step_;
    const double T       = t_.back();

    // For fixed (theta, tau1), minimise over tau2 in [Ts_data, tau1]
    auto best_tau2_sse = [&](double theta, double tau1) -> std::pair<double, double> {
        const double tau2_lo = Ts_data_;
        const double tau2_hi = std::max(tau1, tau2_lo + 1e-9);
        const double opt_tau2 = numerics::goldenSection(
            [&](double tau2) { return modelSSE(K, tau1, tau2, theta); },
            tau2_lo, tau2_hi);
        return {opt_tau2, modelSSE(K, tau1, opt_tau2, theta)};
    };

    // For fixed theta, minimise over tau1 in [Ts_data, T-theta], then over tau2
    auto best_tau1_sse = [&](double theta) -> std::tuple<double, double, double> {
        const double tau1_lo = Ts_data_;
        const double tau1_hi = std::max(T - theta, 2.0 * Ts_data_);
        const double opt_tau1 = numerics::goldenSection(
            [&](double tau1) { return best_tau2_sse(theta, tau1).second; },
            tau1_lo, tau1_hi);
        auto [opt_tau2, sse] = best_tau2_sse(theta, opt_tau1);
        return {opt_tau1, opt_tau2, sse};
    };

    const double opt_theta = numerics::goldenSection(
        [&](double theta) { return std::get<2>(best_tau1_sse(theta)); },
        0.0, 0.5 * T);

    auto [opt_tau1, opt_tau2, sse] = best_tau1_sse(opt_theta);

    // Ensure tau1 >= tau2 (ordering convention)
    if (opt_tau1 < opt_tau2) std::swap(opt_tau1, opt_tau2);

    return {K, opt_tau1, opt_tau2, opt_theta, std::sqrt(sse / N)};
}

double SOPDTIdentifier::modelSSE(double K_norm, double tau1, double tau2,
                                 double theta) const
{
    double sse = 0.0;
    for (std::size_t i = 0; i < y_.size(); ++i) {
        const double y_hat = sopdtResponse(t_[i] - theta, K_norm, tau1, tau2, 0.0);
        const double e     = y_[i] - y_hat;
        sse += e * e;
    }
    return sse;
}

} // namespace ctrl
