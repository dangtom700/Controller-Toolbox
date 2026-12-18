#pragma once
/**
 * @file GapMetric.h
 * @brief Vinnicombe nu-gap metric between linear models (nuGap, nuGapMatrix, subspaceDist)
 *        and gap-based model clustering (clusterByGap, suggestGapThreshold) for choosing a
 *        small set of representative models for gain scheduling or multi-model control.
 *
 * One family file (2026-12-17 LEAN-2; absorbs LinearModelCluster.h). Each part keeps its
 * own documentation block below.
 */
#include "PlantModel.h"
#include <Eigen/Dense>
#include <Eigen/SVD>
#include <algorithm>
#include <complex>
#include <functional>
#include <limits>
#include <map>
#include <numeric>
#include <vector>

namespace ctrl {

// =============================================================================================
// GapMetric
// =============================================================================================

/**
 * @brief Nu-gap (Vinnicombe gap) metric for SISO and MIMO discrete-time linear systems.
 *
 * The nu-gap delta_nu(P1, P2) measures the distance between two plants' closed-loop
 * behaviours. A value below 0.5 means a single robust controller can stabilise both
 * (Vinnicombe 2001, "Uncertainty and Feedback").
 *
 * **SISO implementation:** chordal metric on the Riemann sphere:
 * @code
 *   d_chordal(p1, p2) = |p1 - p2| / sqrt((1 + |p1|^2) * (1 + |p2|^2))
 * @endcode
 *
 * **MIMO implementation:** subspace chordal distance via normalised graph:
 * @code
 *   G_i(jw) = col-span of [P_i(jw); I]  (normalised via thin SVD: G_i = U_i S_i V_i^H)
 *   d_subspace(P1, P2) = sqrt(1 - sigma_min(U1^H * U2)^2)
 * @endcode
 * This equals the SISO formula for p=m=1 (verified analytically). For MIMO it measures
 * the largest principal angle between the two normalised-graph subspaces.
 *
 * @par Reference
 * Vinnicombe, G. (2001). *Uncertainty and Feedback*. Imperial College Press, Ch. 5.
 * Skogestad, S. & Postlethwaite, I. (2005). *Multivariable Feedback Design*, Ch. 9.
 */

/**
 * @brief Evaluate the discrete-time frequency response P(e^{j*omega*Ts}).
 *
 * @param sys         Discrete-time StateSpace model (any MIMO dimensions).
 * @param omega_grid  Frequencies [rad/s].
 * @return            Vector of p_out*m_in complex matrices, one per frequency.
 */
std::vector<Eigen::MatrixXcd> freqResponseGrid(const StateSpace& sys,
                                                const std::vector<double>& omega_grid);

/**
 * @brief SISO chordal distance on the Riemann sphere.
 *
 * d(p1, p2) = |p1 - p2| / sqrt((1 + |p1|^2) * (1 + |p2|^2))
 *
 * Range [0, 1]. Equals 0 iff p1 == p2.
 */
double chordalDist(std::complex<double> p1, std::complex<double> p2);

/**
 * @brief Subspace chordal distance between two MIMO frequency-response matrices.
 *
 * Forms the normalised graphs [P1; I] and [P2; I], computes their thin SVDs
 * to extract column spaces U1, U2, and returns sqrt(1 - sigma_min(U1^H * U2)^2).
 *
 * Reduces to chordalDist() for p=m=1 (SISO).
 *
 * @param H1  p*m complex frequency-response matrix of P1 at one frequency.
 * @param H2  p*m complex frequency-response matrix of P2 at one frequency.
 * @return    Subspace chordal distance in [0, 1].
 */
double subspaceDist(const Eigen::MatrixXcd& H1, const Eigen::MatrixXcd& H2);

/**
 * @brief Nu-gap upper bound between two discrete-time systems (SISO or MIMO).
 *
 * Dispatches to the scalar chordal formula (SISO) or the subspace formula (MIMO).
 * Both systems must have identical dimensions and the same Ts.
 *
 * @param P1          First discrete-time system.
 * @param P2          Second system (same p, m, Ts).
 * @param freq_points Log-spaced frequency grid size (default 200).
 * @param omega_min   Minimum frequency [rad/s] (default 0.01).
 * @return            Nu-gap upper bound in [0, 1].
 * @throws std::invalid_argument On dimension or Ts mismatch.
 */
double nuGap(const StateSpace& P1, const StateSpace& P2,
             int freq_points = 200, double omega_min = 1e-2);

/**
 * @brief Nu-gap upper bound between two SISO discrete TF models.
 *
 * Converts both to state-space internally.
 */
double nuGap(const TransferFunction& P1, const TransferFunction& P2,
             int freq_points = 200, double omega_min = 1e-2);

/**
 * @brief Symmetric N*N nu-gap distance matrix for a collection of systems.
 *
 * All systems must have the same p, m, and Ts.
 *
 * @param models      Collection of discrete-time state-space models.
 * @param freq_points Frequency resolution per pair.
 * @return            N*N symmetric Eigen matrix of gap distances.
 */
Eigen::MatrixXd nuGapMatrix(const std::vector<StateSpace>& models,
                             int freq_points = 200);

// =============================================================================================
// LinearModelCluster
// =============================================================================================

/**
 * @brief Single-linkage agglomerative clustering of linear models by nu-gap.
 *
 * Groups a collection of SISO discrete-time linear models into clusters such
 * that all models within a cluster are within `threshold` nu-gap distance of
 * each other. A representative model (the one with minimal average in-cluster
 * gap) is selected for each cluster.
 *
 * **Algorithm:** Single-linkage agglomerative clustering via Union-Find.
 *   Models i and j are merged into the same cluster if nuGap(i,j) < threshold.
 *   Single-linkage is appropriate here because the nu-gap threshold has a direct
 *   robust-stability interpretation: any controller that robustly stabilises the
 *   representative also stabilises every model in the cluster (Vinnicombe 2001).
 *
 * @par Typical workflow
 * @code
 *   // Compute pairwise gap matrix
 *   Eigen::MatrixXd G = ctrl::nuGapMatrix(models);
 *
 *   // Suggest an appropriate threshold
 *   double t = ctrl::suggestGapThreshold(G);
 *
 *   // Cluster
 *   ctrl::ClusterResult res = ctrl::clusterByGap(G, t);
 *   std::cout << res.numClusters << " clusters\n";
 *   for (int c : res.representatives)
 *       std::cout << "  rep at grid index " << c << "\n";
 * @endcode
 */

/**
 * @brief Result of gap-metric clustering.
 */
struct ClusterResult {
    std::vector<int>    labels;           ///< Cluster label (0..k-1) for each input model.
    std::vector<int>    representatives;  ///< Index in original list of each cluster's representative.
    std::vector<double> maxIntraGap;      ///< Maximum nu-gap between any two models in each cluster.
    int                 numClusters;      ///< Total number of clusters k.
    double              threshold;        ///< Threshold used.
};

/**
 * @brief Cluster N models using a pre-computed nu-gap distance matrix.
 *
 * Uses single-linkage: models i and j are in the same cluster whenever
 * gapMatrix(i,j) < threshold. The representative of each cluster minimises
 * the average gap to other cluster members.
 *
 * @param gapMatrix  N*N symmetric distance matrix (diagonal = 0).
 * @param threshold  Maximum intra-cluster gap (default 0.5).
 * @return           ClusterResult with labels, representatives, and diagnostics.
 */
inline ClusterResult clusterByGap(const Eigen::MatrixXd& gapMatrix,
                                  double threshold = 0.5)
{
    const int N = static_cast<int>(gapMatrix.rows());

    // ---- Union-Find --------------------------------------------------------
    std::vector<int> parent(N);
    std::iota(parent.begin(), parent.end(), 0);

    std::function<int(int)> find = [&](int x) -> int {
        return (parent[x] == x) ? x : (parent[x] = find(parent[x]));
    };
    auto unite = [&](int a, int b) { parent[find(a)] = find(b); };

    // Merge all pairs with gap < threshold (single-linkage)
    for (int i = 0; i < N; ++i)
        for (int j = i + 1; j < N; ++j)
            if (gapMatrix(i, j) < threshold)
                unite(i, j);

    // ---- Assign contiguous cluster labels -----------------------------------
    std::map<int, int> rootToLabel;
    std::vector<int> labels(N);
    int k = 0;
    for (int i = 0; i < N; ++i) {
        int root = find(i);
        if (rootToLabel.find(root) == rootToLabel.end())
            rootToLabel[root] = k++;
        labels[i] = rootToLabel[root];
    }

    // ---- Select representative: minimise average in-cluster gap -------------
    std::vector<int>    reps(k, -1);
    std::vector<double> bestScore(k, std::numeric_limits<double>::max());

    for (int i = 0; i < N; ++i) {
        int li = labels[i];
        double score = 0.0;
        int    cnt   = 0;
        for (int j = 0; j < N; ++j) {
            if (labels[j] == li) { score += gapMatrix(i, j); ++cnt; }
        }
        if (cnt > 1) score /= static_cast<double>(cnt - 1);
        if (score < bestScore[li]) { bestScore[li] = score; reps[li] = i; }
    }
    // Fallback for singleton clusters
    for (int c = 0; c < k; ++c) {
        if (reps[c] == -1) {
            for (int i = 0; i < N; ++i) {
                if (labels[i] == c) { reps[c] = i; break; }
            }
        }
    }

    // ---- Max intra-cluster gap ----------------------------------------------
    std::vector<double> maxGap(k, 0.0);
    for (int i = 0; i < N; ++i)
        for (int j = i + 1; j < N; ++j)
            if (labels[i] == labels[j])
                maxGap[labels[i]] = std::max(maxGap[labels[i]], gapMatrix(i, j));

    ClusterResult res;
    res.labels        = labels;
    res.representatives = reps;
    res.maxIntraGap   = maxGap;
    res.numClusters   = k;
    res.threshold     = threshold;
    return res;
}

/**
 * @brief Convenience overload: compute gap matrix then cluster.
 *
 * @param models      SISO discrete-time models with the same Ts.
 * @param threshold   Nu-gap threshold (default 0.5).
 * @param freq_points Frequency resolution for gap computation (default 200).
 */
inline ClusterResult clusterByGap(const std::vector<StateSpace>& models,
                                  double threshold  = 0.5,
                                  int    freq_points = 200)
{
    return clusterByGap(nuGapMatrix(models, freq_points), threshold);
}

/**
 * @brief Suggest a gap threshold by finding the "knee" of the cluster-count curve.
 *
 * Sweeps threshold from lo to hi, records the cluster count at each value,
 * and returns the threshold where the count first becomes stable (changes
 * by at most 1 for three consecutive steps).
 *
 * @param gapMatrix  Pre-computed gap matrix.
 * @param lo         Lower threshold bound (default 0.1).
 * @param hi         Upper threshold bound (default 0.9).
 * @param steps      Number of sweep points (default 20).
 * @return           Suggested threshold value.
 */
inline double suggestGapThreshold(const Eigen::MatrixXd& gapMatrix,
                                  double lo    = 0.1,
                                  double hi    = 0.9,
                                  int    steps = 20)
{
    if (steps < 3) steps = 3;
    std::vector<double> thresholds(steps);
    std::vector<int>    counts(steps);
    for (int i = 0; i < steps; ++i) {
        thresholds[i] = lo + (hi - lo) * i / (steps - 1);
        counts[i]     = clusterByGap(gapMatrix, thresholds[i]).numClusters;
    }
    // Find first plateau: |count[i] - count[i-1]| <= 1 for two consecutive steps
    for (int i = 2; i < steps; ++i) {
        if (std::abs(counts[i] - counts[i - 1]) <= 1 &&
            std::abs(counts[i - 1] - counts[i - 2]) <= 1)
            return thresholds[i - 1];
    }
    return thresholds[steps / 2]; // fallback: midpoint
}

} // namespace ctrl
