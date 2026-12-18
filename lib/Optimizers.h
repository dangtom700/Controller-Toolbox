#pragma once
/**
 * @file Optimizers.h
 * @brief Header-only derivative-free optimizers for controller tuning: GeneticAlgorithm,
 *        ParticleSwarmOptimizer, DifferentialEvolution and NelderMead.
 *
 * One family file (2026-12-16 lean-lib consolidation; replaces GeneticAlgorithm.h,
 * ParticleSwarmOptimizer.h, DifferentialEvolution.h and NelderMead.h). All four share
 * `TunerResult`/`CostFn` with `AutoTuner` (CMA-ES) and `BayesianOptimizer`, so they drop into
 * the same call site. Each class keeps its own documentation block below.
 */
#include "AutoTuner.h"          // TunerResult, CostFn
#include "ControllerRegistry.h"
#include "Numerics.h"           // uniformPopulation (GA, DE)
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <numeric>
#include <random>
#include <stdexcept>
#include <vector>

namespace ctrl {

// =============================================================================================
// GeneticAlgorithm
// =============================================================================================

/**
 * @brief Header-only Genetic Algorithm (GA) for controller parameter tuning.
 *
 * Implements a real-valued GA with:
 * - Tournament selection (size 3)
 * - BLX-alpha crossover (blend-alpha, alpha=0.3 by default)
 * - Gaussian mutation (per-gene, sigma proportional to (upper-lower))
 * - Elitism (best `elite_frac` of population carry forward unchanged)
 *
 * Shares `TunerResult` and `CostFn` with `AutoTuner` and `BayesianOptimizer`.
 *
 * **Usage:**
 * @code
 *   ctrl::GAParams p;
 *   p.n_dim      = 3;
 *   p.lower      = Eigen::Vector3d(0, 0, 0);
 *   p.upper      = Eigen::Vector3d(10, 5, 2);
 *   p.population = 30;
 *   p.max_gen    = 80;
 *
 *   ctrl::GeneticAlgorithm ga(p);
 *   ctrl::TunerResult r = ga.optimize([&](const Eigen::VectorXd& x) {
 *       return simulate_cost(x);
 *   });
 *   // r.params  = best parameter vector
 *   // r.cost    = best cost
 *   // r.nGens   = generations completed
 *   // r.nEvals  = total cost evaluations
 * @endcode
 *
 * @see BayesianOptimizer -- GP surrogate for expensive functions (< 100 evals).
 * @see AutoTuner         -- CMA-ES for cheap cost functions (1000+ evals OK).
 * @see ParticleSwarmOptimizer, DifferentialEvolution -- alternative metaheuristics.
 */

/**
 * @brief Parameters for GeneticAlgorithm.
 */
struct GAParams
{
    int n_dim      = 1;      ///< Search space dimension (set before use).

    int population = 50;     ///< Population size. Must be >= 4.
    int max_gen    = 100;    ///< Maximum number of generations.

    double crossover    = 0.8;   ///< Crossover probability per pair.
    double mutation     = 0.1;   ///< Mutation probability per gene.
    double alpha        = 0.3;   ///< BLX-alpha blend factor (0 = no extrapolation).
    double elite_frac   = 0.05;  ///< Fraction of elites preserved per generation.
    double tol          = 1e-6;  ///< Convergence: stddev of population costs below tol.

    Eigen::VectorXd lower;       ///< Lower bounds (required, size n_dim).
    Eigen::VectorXd upper;       ///< Upper bounds (required, size n_dim).

    unsigned int seed = 42;      ///< RNG seed for reproducibility.
};

/**
 * @brief Real-valued Genetic Algorithm optimiser.
 */
class GeneticAlgorithm
{
public:
    using CostFn = AutoTuner::CostFn;

    explicit GeneticAlgorithm(const GAParams& p = GAParams{}) : p_(p), rng_(p.seed)
    {
        if (p_.population < 4)
            throw std::invalid_argument("GeneticAlgorithm: population must be >= 4");
        if (p_.lower.size() != p_.n_dim || p_.upper.size() != p_.n_dim)
            throw std::invalid_argument("GeneticAlgorithm: bounds size must equal n_dim");
    }

    /**
     * @brief Run the GA to minimise `cost`.
     * @param cost  Objective function f(x) -> non-negative scalar.
     * @return      TunerResult with best params, cost, nEvals, nGens, converged.
     */
    TunerResult optimize(const CostFn& cost)
    {
        const int N  = p_.population;
        const int n  = p_.n_dim;
        const int n_elite = std::max(1, static_cast<int>(std::round(p_.elite_frac * N)));

        // --- Initialise population uniformly in [lower, upper] ---
        std::vector<Eigen::VectorXd> pop;
        std::vector<double> fitness;
        numerics::uniformPopulation(N, n, p_.lower, p_.upper, rng_, cost, pop, fitness);
        int n_evals = N;

        Eigen::VectorXd best_x = pop[0];
        double best_cost = fitness[0];
        for (int i = 1; i < N; ++i) {
            if (fitness[i] < best_cost) { best_cost = fitness[i]; best_x = pop[i]; }
        }

        bool converged = false;
        int gen = 0;
        for (; gen < p_.max_gen; ++gen) {
            // --- Sort by fitness (ascending = better) ---
            std::vector<int> idx(N);
            std::iota(idx.begin(), idx.end(), 0);
            std::sort(idx.begin(), idx.end(),
                      [&](int a, int b){ return fitness[a] < fitness[b]; });

            std::vector<Eigen::VectorXd> new_pop(N, Eigen::VectorXd(n));
            std::vector<double> new_fit(N);

            // --- Elitism: copy best n_elite unchanged ---
            for (int e = 0; e < n_elite; ++e) {
                new_pop[e] = pop[idx[e]];
                new_fit[e] = fitness[idx[e]];
            }

            // --- Fill remainder via selection + crossover + mutation ---
            for (int child = n_elite; child < N; ++child) {
                // Tournament selection for two parents
                Eigen::VectorXd p1 = tournamentSelect(pop, fitness);
                Eigen::VectorXd p2 = tournamentSelect(pop, fitness);

                Eigen::VectorXd offspring(n);
                std::uniform_real_distribution<double> ud01(0.0, 1.0);
                if (ud01(rng_) < p_.crossover) {
                    // BLX-alpha crossover
                    for (int j = 0; j < n; ++j) {
                        double lo = std::min(p1[j], p2[j]);
                        double hi = std::max(p1[j], p2[j]);
                        double range = hi - lo;
                        std::uniform_real_distribution<double> blx(
                            lo - p_.alpha * range, hi + p_.alpha * range);
                        offspring[j] = blx(rng_);
                    }
                } else {
                    offspring = (ud01(rng_) < 0.5) ? p1 : p2;
                }

                // Gaussian mutation
                for (int j = 0; j < n; ++j) {
                    if (ud01(rng_) < p_.mutation) {
                        double sigma = 0.1 * (p_.upper[j] - p_.lower[j]);
                        std::normal_distribution<double> nd(0.0, sigma);
                        offspring[j] += nd(rng_);
                    }
                    // Clip to bounds
                    offspring[j] = std::max(p_.lower[j], std::min(p_.upper[j], offspring[j]));
                }

                new_pop[child] = offspring;
                new_fit[child] = cost(offspring);
                ++n_evals;
                if (new_fit[child] < best_cost) {
                    best_cost = new_fit[child];
                    best_x    = new_pop[child];
                }
            }

            pop     = std::move(new_pop);
            fitness = std::move(new_fit);

            // --- Convergence check: stddev of fitness ---
            double mean = 0.0;
            for (double f : fitness) mean += f;
            mean /= N;
            double var = 0.0;
            for (double f : fitness) var += (f - mean) * (f - mean);
            if (std::sqrt(var / N) < p_.tol) { converged = true; break; }
        }

        TunerResult r;
        r.params    = best_x;
        r.cost      = best_cost;
        r.nEvals    = n_evals;
        r.nGens     = gen + 1;
        r.converged = converged;
        return r;
    }

private:
    GAParams       p_;
    std::mt19937   rng_;

    // Tournament selection (size 3) - returns copy of winner individual
    Eigen::VectorXd tournamentSelect(const std::vector<Eigen::VectorXd>& pop,
                                     const std::vector<double>& fitness)
    {
        const int N = static_cast<int>(pop.size());
        std::uniform_int_distribution<int> uid(0, N - 1);
        int best = uid(rng_);
        for (int t = 1; t < 3; ++t) {
            int cand = uid(rng_);
            if (fitness[cand] < fitness[best]) best = cand;
        }
        return pop[best];
    }
};

// =============================================================================================
// ParticleSwarmOptimizer
// =============================================================================================

/**
 * @brief Header-only Particle Swarm Optimization (PSO) for controller parameter tuning.
 *
 * Implements the standard PSO with Clerc-Kennedy constriction coefficients:
 * - w  = 0.729  (inertia weight)
 * - c1 = 1.495  (cognitive / personal best)
 * - c2 = 1.495  (social / global best)
 * - Velocity clamping: V_max = 0.2 * (upper - lower) per dimension
 *
 * Shares `TunerResult` and `CostFn` with `AutoTuner` and `BayesianOptimizer`.
 *
 * **Usage:**
 * @code
 *   ctrl::PSOParams p;
 *   p.n_dim       = 3;
 *   p.lower       = Eigen::Vector3d(0, 0, 0);
 *   p.upper       = Eigen::Vector3d(10, 5, 2);
 *   p.n_particles = 20;
 *   p.max_iter    = 80;
 *
 *   ctrl::ParticleSwarmOptimizer pso(p);
 *   ctrl::TunerResult r = pso.optimize([&](const Eigen::VectorXd& x) {
 *       return simulate_cost(x);
 *   });
 * @endcode
 *
 * @see GeneticAlgorithm, DifferentialEvolution -- alternative metaheuristics.
 * @see Clerc & Kennedy (2002). The particle swarm - explosion, stability, and
 *      convergence in a multidimensional complex space. IEEE TEC 6(1):58-73.
 */

/**
 * @brief Parameters for ParticleSwarmOptimizer.
 */
struct PSOParams
{
    int n_dim       = 1;     ///< Search space dimension (set before use).

    int n_particles = 30;    ///< Swarm size.
    int max_iter    = 100;   ///< Maximum iterations.

    double w        = 0.729;  ///< Inertia weight (Clerc-Kennedy default).
    double c1       = 1.495;  ///< Cognitive coefficient (personal best).
    double c2       = 1.495;  ///< Social coefficient (global best).
    double v_frac   = 0.2;    ///< V_max as fraction of (upper - lower).
    double tol      = 1e-6;   ///< Convergence: swarm spread (std of costs) below tol.

    Eigen::VectorXd lower;    ///< Lower bounds (required, size n_dim).
    Eigen::VectorXd upper;    ///< Upper bounds (required, size n_dim).

    unsigned int seed = 42;   ///< RNG seed.
};

/**
 * @brief Particle Swarm Optimizer.
 */
class ParticleSwarmOptimizer
{
public:
    using CostFn = AutoTuner::CostFn;

    explicit ParticleSwarmOptimizer(const PSOParams& p = PSOParams{}) : p_(p), rng_(p.seed)
    {
        if (p_.n_particles < 2)
            throw std::invalid_argument("ParticleSwarmOptimizer: n_particles must be >= 2");
        if (p_.lower.size() != p_.n_dim || p_.upper.size() != p_.n_dim)
            throw std::invalid_argument("ParticleSwarmOptimizer: bounds size must equal n_dim");
    }

    /**
     * @brief Run PSO to minimise `cost`.
     * @return TunerResult with best params, cost, nEvals, nGens (= iterations), converged.
     */
    TunerResult optimize(const CostFn& cost)
    {
        const int N = p_.n_particles;
        const int n = p_.n_dim;

        // V_max per dimension
        Eigen::VectorXd v_max = p_.v_frac * (p_.upper - p_.lower);

        // --- Initialise positions and velocities ---
        std::vector<Eigen::VectorXd> pos(N, Eigen::VectorXd(n));
        std::vector<Eigen::VectorXd> vel(N, Eigen::VectorXd(n));
        std::vector<Eigen::VectorXd> pbest(N, Eigen::VectorXd(n));
        std::vector<double> pbest_cost(N, std::numeric_limits<double>::max());

        std::uniform_real_distribution<double> ud01(0.0, 1.0);

        for (int i = 0; i < N; ++i) {
            for (int j = 0; j < n; ++j) {
                std::uniform_real_distribution<double> udx(p_.lower[j], p_.upper[j]);
                pos[i][j] = udx(rng_);
                std::uniform_real_distribution<double> udv(-v_max[j], v_max[j]);
                vel[i][j] = udv(rng_);
            }
            pbest_cost[i] = cost(pos[i]);
            pbest[i]      = pos[i];
        }
        int n_evals = N;

        // Global best
        Eigen::VectorXd gbest(n);
        double gbest_cost = std::numeric_limits<double>::max();
        for (int i = 0; i < N; ++i) {
            if (pbest_cost[i] < gbest_cost) {
                gbest_cost = pbest_cost[i];
                gbest      = pbest[i];
            }
        }

        bool converged = false;
        int iter = 0;
        for (; iter < p_.max_iter; ++iter) {
            for (int i = 0; i < N; ++i) {
                for (int j = 0; j < n; ++j) {
                    double r1 = ud01(rng_);
                    double r2 = ud01(rng_);
                    vel[i][j] = p_.w  * vel[i][j]
                               + p_.c1 * r1 * (pbest[i][j] - pos[i][j])
                               + p_.c2 * r2 * (gbest[j]    - pos[i][j]);
                    // Velocity clamping
                    vel[i][j] = std::max(-v_max[j], std::min(v_max[j], vel[i][j]));

                    pos[i][j] += vel[i][j];
                    // Position clamping + zero velocity on boundary hit
                    if (pos[i][j] < p_.lower[j]) { pos[i][j] = p_.lower[j]; vel[i][j] = 0.0; }
                    if (pos[i][j] > p_.upper[j]) { pos[i][j] = p_.upper[j]; vel[i][j] = 0.0; }
                }

                double c = cost(pos[i]);
                ++n_evals;
                if (c < pbest_cost[i]) {
                    pbest_cost[i] = c;
                    pbest[i]      = pos[i];
                    if (c < gbest_cost) { gbest_cost = c; gbest = pos[i]; }
                }
            }

            // Convergence: stddev of personal best costs
            double mean = 0.0;
            for (double c : pbest_cost) mean += c;
            mean /= N;
            double var = 0.0;
            for (double c : pbest_cost) var += (c - mean) * (c - mean);
            if (std::sqrt(var / N) < p_.tol) { converged = true; break; }
        }

        TunerResult r;
        r.params    = gbest;
        r.cost      = gbest_cost;
        r.nEvals    = n_evals;
        r.nGens     = iter + 1;
        r.converged = converged;
        return r;
    }

private:
    PSOParams     p_;
    std::mt19937  rng_;
};

// =============================================================================================
// DifferentialEvolution
// =============================================================================================

/**
 * @brief Header-only Differential Evolution (DE) for controller parameter tuning.
 *
 * Implements DE/rand/1/bin:
 * - Mutation:  v = x_r1 + F * (x_r2 - x_r3)  (three random distinct parents)
 * - Crossover: binomial (per-gene coin flip with probability CR)
 * - Selection: greedy (trial vector replaces target if cost is lower)
 * - Boundary:  reflection for out-of-bounds mutants
 *
 * Shares `TunerResult` and `CostFn` with `AutoTuner` and `BayesianOptimizer`.
 *
 * **Usage:**
 * @code
 *   ctrl::DEParams p;
 *   p.n_dim    = 3;
 *   p.lower    = Eigen::Vector3d(0, 0, 0);
 *   p.upper    = Eigen::Vector3d(10, 5, 2);
 *   p.population = 20;
 *   p.max_gen    = 80;
 *   p.F  = 0.8;   // mutation factor
 *   p.CR = 0.9;   // crossover rate
 *
 *   ctrl::DifferentialEvolution de(p);
 *   ctrl::TunerResult r = de.optimize([&](const Eigen::VectorXd& x) {
 *       return simulate_cost(x);
 *   });
 * @endcode
 *
 * @see GeneticAlgorithm, ParticleSwarmOptimizer -- alternative metaheuristics.
 * @see Storn & Price (1997). Differential Evolution -- a simple and efficient
 *      heuristic for global optimization over continuous spaces. J. Global Opt. 11:341-359.
 */

/**
 * @brief Parameters for DifferentialEvolution.
 */
struct DEParams
{
    int n_dim      = 1;      ///< Search space dimension (set before use).

    int population = 30;     ///< Population size. Must be >= 4.
    int max_gen    = 100;    ///< Maximum number of generations.

    double F    = 0.8;       ///< Mutation factor in [0.5, 1.0]. Controls differential step.
    double CR   = 0.9;       ///< Crossover rate in [0, 1]. Higher = more mixing.
    double tol  = 1e-6;      ///< Convergence: stddev of population costs below tol.

    Eigen::VectorXd lower;   ///< Lower bounds (required, size n_dim).
    Eigen::VectorXd upper;   ///< Upper bounds (required, size n_dim).

    unsigned int seed = 42;  ///< RNG seed.
};

/**
 * @brief Differential Evolution optimiser.
 */
class DifferentialEvolution
{
public:
    using CostFn = AutoTuner::CostFn;

    explicit DifferentialEvolution(const DEParams& p = DEParams{}) : p_(p), rng_(p.seed)
    {
        if (p_.population < 4)
            throw std::invalid_argument("DifferentialEvolution: population must be >= 4");
        if (p_.lower.size() != p_.n_dim || p_.upper.size() != p_.n_dim)
            throw std::invalid_argument("DifferentialEvolution: bounds size must equal n_dim");
    }

    /**
     * @brief Run DE to minimise `cost`.
     * @return TunerResult with best params, cost, nEvals, nGens, converged.
     */
    TunerResult optimize(const CostFn& cost)
    {
        const int N = p_.population;
        const int n = p_.n_dim;

        // --- Initialise population uniformly in [lower, upper] ---
        std::vector<Eigen::VectorXd> pop;
        std::vector<double> fitness;
        numerics::uniformPopulation(N, n, p_.lower, p_.upper, rng_, cost, pop, fitness);
        int n_evals = N;

        int best_idx = static_cast<int>(
            std::min_element(fitness.begin(), fitness.end()) - fitness.begin());
        Eigen::VectorXd best_x    = pop[best_idx];
        double           best_cost = fitness[best_idx];

        bool converged = false;
        int gen = 0;

        std::uniform_int_distribution<int> uid(0, N - 1);
        std::uniform_real_distribution<double> ud01(0.0, 1.0);
        std::uniform_int_distribution<int> uid_dim(0, n - 1);

        for (; gen < p_.max_gen; ++gen) {
            for (int i = 0; i < N; ++i) {
                // Pick 3 distinct random indices != i
                int r1, r2, r3;
                do { r1 = uid(rng_); } while (r1 == i);
                do { r2 = uid(rng_); } while (r2 == i || r2 == r1);
                do { r3 = uid(rng_); } while (r3 == i || r3 == r1 || r3 == r2);

                // Mutation: DE/rand/1
                Eigen::VectorXd v = pop[r1] + p_.F * (pop[r2] - pop[r3]);

                // Boundary handling: reflect out-of-bounds genes (capped to avoid infinite loop
                // when lower==upper or a large mutation overshoots both bounds simultaneously)
                for (int j = 0; j < n; ++j) {
                    int reflect_iters = 0;
                    while ((v[j] < p_.lower[j] || v[j] > p_.upper[j]) && ++reflect_iters < 20) {
                        if (v[j] < p_.lower[j]) v[j] = 2.0 * p_.lower[j] - v[j];
                        if (v[j] > p_.upper[j]) v[j] = 2.0 * p_.upper[j] - v[j];
                    }
                    v[j] = std::clamp(v[j], p_.lower[j], p_.upper[j]);
                }

                // Crossover: binomial (at least one gene from mutant)
                Eigen::VectorXd trial = pop[i];
                int j_rand = uid_dim(rng_);
                for (int j = 0; j < n; ++j) {
                    if (j == j_rand || ud01(rng_) < p_.CR)
                        trial[j] = v[j];
                }

                // Greedy selection
                double trial_cost = cost(trial);
                ++n_evals;
                if (trial_cost <= fitness[i]) {
                    pop[i]     = trial;
                    fitness[i] = trial_cost;
                    if (trial_cost < best_cost) {
                        best_cost = trial_cost;
                        best_x    = trial;
                    }
                }
            }

            // Convergence: stddev of population fitness
            double mean = 0.0;
            for (double f : fitness) mean += f;
            mean /= N;
            double var = 0.0;
            for (double f : fitness) var += (f - mean) * (f - mean);
            if (std::sqrt(var / N) < p_.tol) { converged = true; break; }
        }

        TunerResult r;
        r.params    = best_x;
        r.cost      = best_cost;
        r.nEvals    = n_evals;
        r.nGens     = gen + 1;
        r.converged = converged;
        return r;
    }

private:
    DEParams      p_;
    std::mt19937  rng_;
};

// =============================================================================================
// NelderMead
// =============================================================================================

/**
 * @brief Header-only Nelder-Mead simplex optimizer (Phase 3 MO2).
 *
 * Derivative-free, non-population direct-search optimizer (reflect/expand/contract/
 * shrink) - a lighter-weight alternative to CMA-ES/GA/PSO/DE for low-dimensional
 * (n < 10) quick tuning where population overhead isn't justified: it needs only an
 * initial point, no bounds, no population sizing.
 *
 * Shares `TunerResult`/`CostFn` with `AutoTuner` and drops into the exact same call
 * site as `GeneticAlgorithm`/`ParticleSwarmOptimizer`/`DifferentialEvolution`.
 *
 * **Algorithm (Nelder & Mead 1965; Lagarias et al. 1998 conventions):** maintain
 * `n_dim + 1` simplex vertices sorted by cost ascending. Each iteration: reflect the
 * worst vertex through the centroid of the rest; expand further if the reflection
 * beat the best point; otherwise contract (outside/inside) toward the centroid; if
 * contraction doesn't improve, shrink the whole simplex toward the best vertex. If
 * the simplex collapses (max edge length below a numerical floor) before the cost
 * spread has actually converged, restart once from the best vertex with a fresh
 * perturbed simplex rather than silently returning a degenerate result.
 *
 * @see Nelder, J.A. & Mead, R. (1965). A simplex method for function minimization.
 *      Computer Journal, 7(4), 308-313.
 * @see Lagarias, J.C. et al. (1998). Convergence properties of the Nelder-Mead
 *      simplex method in low dimensions. SIAM J. Optim. 9(1), 112-147.
 */

/** @brief Parameters for NelderMead. */
struct NelderMeadParams
{
    int    n_dim    = 1;     ///< Search space dimension.
    int    max_iter = 500;   ///< Maximum iterations before stopping.
    double tol      = 1e-8;  ///< Converge when both the cost spread and simplex spread are below this.
    double alpha    = 1.0;   ///< Reflection coefficient.
    double gamma    = 2.0;   ///< Expansion coefficient.
    double rho      = 0.5;   ///< Contraction coefficient.
    double sigma    = 0.5;   ///< Shrink coefficient.
    unsigned seed   = 42;    ///< RNG seed for the initial-simplex perturbation.
};

/**
 * @brief Nelder-Mead simplex optimizer.
 */
class NelderMead
{
public:
    /** @brief Cost function type, shared with AutoTuner/GeneticAlgorithm/etc. */
    using CostFn = AutoTuner::CostFn;

    explicit NelderMead(const NelderMeadParams &p) : p_(p), rng_(p.seed)
    {
        if (p_.n_dim < 1)
            throw std::invalid_argument("NelderMead: n_dim must be >= 1");
    }

    /**
     * @brief Run Nelder-Mead to minimize `cost` starting from `x0`.
     * @param cost Objective function f(x) -> non-negative scalar.
     * @param x0   Initial point (n_dim x 1).
     * @return     TunerResult with best params, cost, eval counts, and convergence flag.
     */
    TunerResult optimize(const CostFn &cost, const Eigen::VectorXd &x0)
    {
        const int n = p_.n_dim;
        int n_evals = 0;
        bool restarted = false;

        std::vector<Eigen::VectorXd> simplex;
        std::vector<double> fval;
        buildInitialSimplex(x0, simplex);
        fval.resize(n + 1);
        for (int i = 0; i <= n; ++i) { fval[i] = cost(simplex[i]); ++n_evals; }

        bool converged = false;
        int iter = 0;
        for (; iter < p_.max_iter; ++iter)
        {
            sortByCost(simplex, fval);

            const double fspread = fval[n] - fval[0];
            double xspread = 0.0;
            for (int i = 1; i <= n; ++i)
                xspread = std::max(xspread, (simplex[i] - simplex[0]).cwiseAbs().maxCoeff());

            // Collapse detection (checked *before* the regular convergence test below):
            // the simplex has degenerated to a near-zero-size cluster - e.g. a flat-cost
            // plateau, where every reflect/contract step sees an unchanging cost and the
            // shrink step is all that's left, geometrically halving the simplex every
            // iteration without ever resolving a real minimum. kCollapseEps sits a few
            // orders of magnitude above `tol` so a *genuinely* converging search (where
            // xspread and fspread shrink together) is caught by the regular check first,
            // while a degenerate collapse - tiny xspread, but fspread not yet near tol -
            // is caught here instead. Restart once from the best vertex, using a
            // *randomized* (not axis-aligned) perturbation basis so the restart isn't
            // deterministically retracing the same degenerate directions.
            const double kCollapseEps = std::max(100.0 * p_.tol, 1e-10);
            if (xspread < kCollapseEps && !(fspread < p_.tol) && !restarted)
            {
                restarted = true;
                buildRandomSimplex(simplex[0], simplex);
                for (int i = 0; i <= n; ++i) { fval[i] = cost(simplex[i]); ++n_evals; }
                continue;
            }

            if (fspread < p_.tol && xspread < p_.tol)
            {
                converged = true;
                break;
            }

            Eigen::VectorXd centroid = Eigen::VectorXd::Zero(n);
            for (int i = 0; i < n; ++i) centroid += simplex[i];
            centroid /= static_cast<double>(n);

            const Eigen::VectorXd xr = centroid + p_.alpha * (centroid - simplex[n]);
            const double fr = cost(xr); ++n_evals;

            if (fr < fval[0])
            {
                // Expansion
                const Eigen::VectorXd xe = centroid + p_.gamma * (xr - centroid);
                const double fe = cost(xe); ++n_evals;
                if (fe < fr) { simplex[n] = xe; fval[n] = fe; }
                else         { simplex[n] = xr; fval[n] = fr; }
            }
            else if (fr < fval[n - 1])
            {
                // Accept reflection
                simplex[n] = xr; fval[n] = fr;
            }
            else
            {
                bool didContract = false;
                if (fr < fval[n])
                {
                    // Outside contraction
                    const Eigen::VectorXd xc = centroid + p_.rho * (xr - centroid);
                    const double fc = cost(xc); ++n_evals;
                    if (fc <= fr) { simplex[n] = xc; fval[n] = fc; didContract = true; }
                }
                else
                {
                    // Inside contraction
                    const Eigen::VectorXd xcc = centroid + p_.rho * (simplex[n] - centroid);
                    const double fcc = cost(xcc); ++n_evals;
                    if (fcc < fval[n]) { simplex[n] = xcc; fval[n] = fcc; didContract = true; }
                }

                if (!didContract)
                {
                    // Shrink toward the best vertex
                    for (int i = 1; i <= n; ++i)
                    {
                        simplex[i] = simplex[0] + p_.sigma * (simplex[i] - simplex[0]);
                        fval[i]    = cost(simplex[i]); ++n_evals;
                    }
                }
            }
        }

        sortByCost(simplex, fval);
        return TunerResult{simplex[0], fval[0], n_evals, iter + 1, converged};
    }

private:
    void buildInitialSimplex(const Eigen::VectorXd &x0, std::vector<Eigen::VectorXd> &simplex) const
    {
        const int n = p_.n_dim;
        simplex.assign(n + 1, x0);
        for (int i = 0; i < n; ++i)
        {
            const double step = std::max(0.05 * std::fabs(x0(i)), 1e-4);
            simplex[i + 1](i) += step;
        }
    }

    // Restart-after-collapse simplex: same per-axis step magnitude as buildInitialSimplex,
    // but each vertex is displaced along a random direction (not a single coordinate axis)
    // so a restart isn't deterministically retracing the directions that just collapsed.
    void buildRandomSimplex(const Eigen::VectorXd &x0, std::vector<Eigen::VectorXd> &simplex)
    {
        const int n = p_.n_dim;
        const double avgStep = [&] {
            double s = 0.0;
            for (int i = 0; i < n; ++i) s += std::max(0.05 * std::fabs(x0(i)), 1e-4);
            return s / n;
        }();

        std::normal_distribution<double> normal(0.0, 1.0);
        simplex.assign(n + 1, x0);
        for (int i = 1; i <= n; ++i)
        {
            Eigen::VectorXd dir(n);
            for (int j = 0; j < n; ++j) dir(j) = normal(rng_);
            const double norm = dir.norm();
            if (norm > 1e-300) dir /= norm;
            simplex[i] = x0 + avgStep * dir;
        }
    }

    static void sortByCost(std::vector<Eigen::VectorXd> &simplex, std::vector<double> &fval)
    {
        const int n1 = static_cast<int>(fval.size());
        std::vector<int> idx(n1);
        std::iota(idx.begin(), idx.end(), 0);
        std::sort(idx.begin(), idx.end(), [&](int a, int b) { return fval[a] < fval[b]; });

        std::vector<Eigen::VectorXd> s2(n1);
        std::vector<double> f2(n1);
        for (int i = 0; i < n1; ++i) { s2[i] = simplex[idx[i]]; f2[i] = fval[idx[i]]; }
        simplex = std::move(s2);
        fval    = std::move(f2);
    }

    NelderMeadParams p_;
    std::mt19937     rng_; ///< Drives buildRandomSimplex()'s restart-after-collapse perturbation.
};

} // namespace ctrl

CTRL_REGISTER_FEATURE(genetic_algorithm)
CTRL_REGISTER_FEATURE(particle_swarm)
CTRL_REGISTER_FEATURE(differential_evolution)
CTRL_REGISTER_FEATURE(nelder_mead)
