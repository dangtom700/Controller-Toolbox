#pragma once
/**
 * @file Numerics.h
 * @brief Small numerical helpers shared by several lib/ algorithms.
 *
 * Internal plumbing, not part of the user-facing API: included by lib/ sources only, not by the
 * umbrella header, and not bound to Python. Each helper here replaced two or more identical
 * file-local copies (see archive/docs/superpowers/specs/2026-12-16-lean-lib-consolidation-design.md).
 * Behaviour is bit-identical to the copies it replaced - do not "improve" an algorithm here
 * without checking every caller's tests, because seeded and tolerance-driven results depend on
 * the exact evaluation order.
 */

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <functional>
#include <numbers>
#include <random>
#include <vector>

namespace ctrl::numerics {

/// Condensed output-prediction matrices for linear MPC: Y = F*x + Phi*U (+ Gu*u_prev).
struct Prediction
{
    Eigen::MatrixXd F;   ///< (Np*p) x n   free response, block row i = C*A^(i+1).
    Eigen::MatrixXd Phi; ///< (Np*p) x (Nc*m) forced response to the decision sequence.
    Eigen::MatrixXd Gu;  ///< (Np*p) x m   cumulative step response to u_prev (Delta-u form only; empty otherwise).
};

/**
 * @brief Delta-u (velocity-form) prediction, as used by DiscreteMPC and LPMPC.
 *
 * Incremental input model: u[k+t] = u[k-1] + sum_{j <= min(t, Nc-1)} du[k+j], i.e. each move
 * persists and the input is held after the control horizon. With the step-response blocks
 * S_k = sum_{l=0..k} C*A^l*B:
 *   Gu block i       = S_i            (effect of holding u[k-1])
 *   Phi block (i, j) = S_{i-j}        for j <= min(i, Nc-1), else 0.
 * (Before 2026-12-16 Phi held the one-step pulse C*A^(i-j)*B - open item MPC-PHI.)
 */
inline Prediction predictionDeltaU(const Eigen::MatrixXd &A, const Eigen::MatrixXd &B,
                                   const Eigen::MatrixXd &C, int Np, int Nc)
{
    const int n = static_cast<int>(A.rows());
    const int m = static_cast<int>(B.cols());
    const int p = static_cast<int>(C.rows());

    std::vector<Eigen::MatrixXd> Apow(static_cast<std::size_t>(Np) + 1);
    Apow[0] = Eigen::MatrixXd::Identity(n, n);
    for (int k = 1; k <= Np; ++k)
        Apow[k] = A * Apow[k - 1];

    Prediction out;
    out.F.resize(Np * p, n);
    for (int i = 0; i < Np; ++i)
        out.F.block(i * p, 0, p, n) = C * Apow[i + 1];

    // Step-response blocks S_i, stored as Gu.
    out.Gu.resize(Np * p, m);
    out.Gu.block(0, 0, p, m) = C * B;
    for (int i = 1; i < Np; ++i)
        out.Gu.block(i * p, 0, p, m) = out.Gu.block((i - 1) * p, 0, p, m) + C * Apow[i] * B;

    out.Phi.resize(Np * p, Nc * m);
    out.Phi.setZero();
    for (int i = 0; i < Np; ++i)
        for (int j = 0; j <= std::min(i, Nc - 1); ++j)
            out.Phi.block(i * p, j * m, p, m) = out.Gu.block((i - j) * p, 0, p, m);
    return out;
}

/**
 * @brief Absolute-input prediction with hold-last, as used by ScenarioMPC and TubeMPC.
 *
 * The last decision u[Nu-1] is held for steps Nu..Np-1, so its column block accumulates every
 * later C*A^k*B contribution. Operation order matches the original ScenarioMPC/TubeMPC
 * buildCondensedMatrices exactly (free-response powers start from A, not A*I). Gu is left empty.
 */
inline Prediction predictionHoldLast(const Eigen::MatrixXd &A, const Eigen::MatrixXd &B,
                                     const Eigen::MatrixXd &C, int Np, int Nu)
{
    const int n  = static_cast<int>(A.rows());
    const int m  = static_cast<int>(B.cols());
    const int pp = static_cast<int>(C.rows());

    Prediction out;
    out.F.resize(Np * pp, n);
    out.Phi.resize(Np * pp, Nu * m);
    out.Phi.setZero();

    Eigen::MatrixXd Ak(n, n);
    Ak.setIdentity();
    std::vector<Eigen::MatrixXd> CAkB(static_cast<std::size_t>(Np)); // CAkB[k] = C*A^k*B
    for (int k = 0; k < Np; ++k) {
        CAkB[k] = C * Ak * B;
        Ak      = A * Ak;
    }

    Eigen::MatrixXd Aipow = A;
    for (int i = 0; i < Np; ++i) {
        out.F.block(i * pp, 0, pp, n) = C * Aipow;
        Aipow = A * Aipow;
    }

    for (int j = 0; j < Nu; ++j) {
        for (int i = j; i < Np; ++i)
            out.Phi.block(i * pp, j * m, pp, m) += CAkB[i - j];
        if (j == Nu - 1) {
            for (int t = Nu; t < Np; ++t)
                for (int i = t; i < Np; ++i)
                    out.Phi.block(i * pp, j * m, pp, m) += CAkB[i - t];
        }
    }
    return out;
}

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

/**
 * @brief Uniform random initial population for population-based optimizers (GA, DE).
 *
 * Draws pop[i][j] ~ U(lower[j], upper[j]) row by row and evaluates cost(pop[i]) right after
 * each row - the exact RNG/evaluation order the GA and DE loops used, so seeded runs are
 * unchanged. (PSO interleaves a velocity draw per gene, so it keeps its own loop.)
 */
template <class Rng, class Cost>
inline void uniformPopulation(int N, int n, const Eigen::VectorXd& lower,
                              const Eigen::VectorXd& upper, Rng& rng, const Cost& cost,
                              std::vector<Eigen::VectorXd>& pop, std::vector<double>& fitness)
{
    pop.assign(N, Eigen::VectorXd(n));
    fitness.assign(N, 0.0);
    for (int i = 0; i < N; ++i) {
        for (int j = 0; j < n; ++j) {
            std::uniform_real_distribution<double> ud(lower[j], upper[j]);
            pop[i][j] = ud(rng);
        }
        fitness[i] = cost(pop[i]);
    }
}

} // namespace ctrl::numerics
