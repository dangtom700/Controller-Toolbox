#pragma once
/**
 * @file Numerics.h
 * @brief Small numerical helpers shared by several lib/ algorithms.
 *
 * Internal plumbing, not part of the user-facing API: included by lib/ sources only, not by the
 * umbrella header, and not bound to Python. Each helper here replaced two or more identical
 * file-local copies (see docs/superpowers/specs/2026-12-16-lean-lib-consolidation-design.md).
 * Behaviour is bit-identical to the copies it replaced - do not "improve" an algorithm here
 * without checking every caller's tests, because seeded and tolerance-driven results depend on
 * the exact evaluation order.
 */

#include <cmath>
#include <functional>
#include <numbers>
#include <vector>

namespace ctrl::numerics {

/**
 * @brief 1-D golden-section search minimising @p f over [a, b], stopping when |b - a| <= tol.
 *
 * Re-evaluates f at both interior points every iteration (2 calls per step) - this is the exact
 * variant FOPDTIdentifier and SOPDTIdentifier have always used. MuAnalysis keeps its own
 * fixed-iteration, one-call-per-step variant on purpose: the two produce different
 * floating-point iterates, so merging them would change results.
 *
 * @return Midpoint of the final bracket.
 */
inline double goldenSection(const std::function<double(double)> &f, double a, double b,
                            double tol = 1e-5)
{
    constexpr double gr = 0.6180339887498949; // (sqrt(5)-1)/2
    double c = b - gr * (b - a);
    double d = a + gr * (b - a);
    while (std::abs(b - a) > tol) {
        if (f(c) < f(d)) { b = d; }
        else             { a = c; }
        c = b - gr * (b - a);
        d = a + gr * (b - a);
    }
    return 0.5 * (a + b);
}

/**
 * @brief Log-spaced frequency grid of @p N points from @p omega_min to the Nyquist frequency pi/Ts
 *        [rad/s]. N < 2 is raised to 2 (the grid needs both endpoints).
 *
 * Shared by GapMetric (nuGap), MuAnalysis (peakMu) and LFTSystem (peakMu).
 */
inline std::vector<double> logFreqGrid(double Ts, int N, double omega_min)
{
    if (N < 2) N = 2;
    const double omega_max = std::numbers::pi / Ts;
    const double log_min   = std::log(omega_min);
    const double log_max   = std::log(omega_max);
    std::vector<double> grid(N);
    for (int i = 0; i < N; ++i)
        grid[i] = std::exp(log_min + (log_max - log_min) * i / (N - 1));
    return grid;
}

} // namespace ctrl::numerics
