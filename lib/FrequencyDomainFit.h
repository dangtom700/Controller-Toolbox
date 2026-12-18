#pragma once
/**
 * @file FrequencyDomainFit.h
 * @brief Fitting discrete-time models to frequency-response data: FreqDomainIdentifier
 *        (Levy's linearised least squares), SKFit (Sanathanan-Koerner iterative reweighting of
 *        Levy), VectorFitting (real-pole fit to a magnitude response, returns a StateSpace) and
 *        ComplexVectorFit (vector fitting with complex-conjugate pole pairs for a complex
 *        response).
 *
 * One family file (2026-12-18 LEAN-2; absorbs FreqDomainIdentifier.h, SKFit.h, VectorFitting.h
 * and ComplexVectorFit.h). Each class keeps its own documentation block below. The pole
 * initialisation and stability-reflection helpers of VectorFitting and ComplexVectorFit stay
 * separate on purpose: they differ (single-pole midpoint, real clamp vs conjugate reflection).
 */
#include "PlantModel.h"
#include "Features.h"
#include <Eigen/Dense>
#include <complex>
#include <vector>

namespace ctrl {

// =============================================================================================
// FreqDomainIdentifier
// =============================================================================================

/**
 * @brief Frequency-domain system identification via Levy's method.
 *
 * Fits a SISO discrete-time @ref ctrl::TransferFunction directly to a set of
 * complex frequency-response samples `(freqs, response)` - the inverse direction
 * of `SystemAnalysis::getFrequencyResponse`.
 *
 * **Algorithm (Levy 1959):** the target model is `H(z^-1) = N(z^-1)/D(z^-1)` with
 * `D`'s constant term fixed to 1 (matching this codebase's `TransferFunction`
 * convention). Minimising `||H_data - N/D||^2` directly is nonlinear in the
 * unknown coefficients; Levy's method linearises by instead minimising the
 * equation residual `N(z_k^-1) - H_data,k * D(z_k^-1)` at each sample frequency,
 * which is linear. Stacking the real and imaginary parts of this residual across
 * all sample frequencies gives a real linear least-squares system, solved once
 * via `Eigen::ColPivHouseholderQR`.
 *
 * This is the classical single-shot fit behind MATLAB's `invfreqz`. It does not
 * iteratively reweight the residual (see Sanathanan-Koerner iteration in
 * `VectorFitting` (below), which fits only a real magnitude profile to real poles -
 * generalising it to a full complex-response fit is a deferred follow-up, see
 * `docs/algorithm_backlog.md`), so Levy's fit carries a known high-frequency
 * bias relative to SK/Vector-Fitting variants.
 *
 * @see Levy, "Complex curve fitting", IRE Trans. Automatic Control (1959).
 * @see VectorFitting (below) for the SK-iteration / real-pole magnitude-fitting sibling.
 */

/**
 * @brief Result of @ref FreqDomainIdentifier::fitLevy.
 */
struct FreqDomainFitResult
{
    TransferFunction tf;             ///< Fitted discrete-time model.
    double           rmse = 0.0;     ///< RMS of |H_data - H_fit| across the sample frequencies.
    bool             full_rank = true; ///< False if the linear system was rank-deficient (still
                                        ///< solved via the least-norm solution, but the fit may
                                        ///< be unreliable).
};

/**
 * @brief Frequency-domain system identification (Levy's method).
 */
class FreqDomainIdentifier
{
public:
    /**
     * @brief Fit a `num_order`/`den_order` TransferFunction to frequency-response data.
     *
     * @param freqs     Frequency vector [rad/s].
     * @param response  Complex frequency response H(e^{j*omega*Ts}) at each frequency in
     *                   @p freqs (same length).
     * @param num_order Numerator order m (N has m+1 coefficients).
     * @param den_order Denominator order n (D has n+1 coefficients; D's constant term is
     *                   fixed to 1).
     * @param Ts        Sample time [s] of the fitted model.
     * @return FreqDomainFitResult with the fitted TransferFunction, fit RMSE, and a rank flag.
     * @throws std::invalid_argument If @p freqs and @p response have different lengths, or if
     *         `freqs.size() < num_order + 1 + den_order` (system underdetermined).
     */
    static FreqDomainFitResult fitLevy(const std::vector<double> &freqs,
                                        const std::vector<std::complex<double>> &response,
                                        int num_order, int den_order, double Ts);

    /**
     * @brief Build the real-stacked Levy linear system Phi*x = y, optionally row-weighted.
     *
     * Extracted from @ref fitLevy so @ref SKFit can reuse the same linear-system-build step
     * inside an outer Sanathanan-Koerner reweighting loop. @p weights defaults to empty
     * (unweighted, i.e. identical to @ref fitLevy's own system) - passing an empty vector
     * reproduces @ref fitLevy's behavior exactly, with zero change for existing callers.
     *
     * @param freqs     Frequency vector [rad/s].
     * @param response  Complex frequency response at each frequency in @p freqs.
     * @param num_order Numerator order m.
     * @param den_order Denominator order n.
     * @param Ts        Sample time [s].
     * @param weights   Per-sample weight (size 0 = unweighted, size `freqs.size()` otherwise);
     *                  each sample's stacked real/imaginary row pair is scaled by its weight.
     * @param[out] Phi  Real-stacked system matrix (2*freqs.size() x (num_order+1+den_order)).
     * @param[out] y    Real-stacked right-hand side (2*freqs.size()).
     * @throws std::invalid_argument If @p freqs/@p response/@p weights have mismatched
     *         lengths (when @p weights is non-empty), or if the system is underdetermined.
     */
    static void buildLevySystem(const std::vector<double> &freqs,
                                 const std::vector<std::complex<double>> &response,
                                 int num_order, int den_order, double Ts,
                                 const std::vector<double> &weights,
                                 Eigen::MatrixXd &Phi, Eigen::VectorXd &y);

    /**
     * @brief RMS of |H_data - N/D| across the sample frequencies for a fitted num/den pair.
     *
     * Shared scoring step used by both @ref fitLevy and @ref SKFit::fitSK.
     */
    static double fitRMSE(const std::vector<double> &freqs,
                           const std::vector<std::complex<double>> &response,
                           const std::vector<double> &num, const std::vector<double> &den,
                           double Ts);
};

// =============================================================================================
// SKFit
// =============================================================================================

/**
 * @brief Sanathanan-Koerner-reweighted complex-response fitting (Phase 3 FD1).
 *
 * Generalizes `FreqDomainIdentifier::fitLevy`'s one-shot linear least-squares fit into an
 * iteratively-reweighted (Sanathanan-Koerner, 1963) fit against the full complex frequency
 * response, removing most of Levy's high-frequency bias. Reuses
 * `FreqDomainIdentifier::buildLevySystem`'s linear-system-build step (extracted from
 * `fitLevy` for exactly this purpose) inside an outer reweighting loop, rather than
 * `VectorFitting`'s real-pole/magnitude-only SK machinery (`VectorFitting::buildSKSystem`
 * is private and not applicable to a full complex-response, general num/den fit).
 *
 * @see FreqDomainIdentifier (above) for the unweighted (iteration-0-equivalent) Levy fit.
 * @see archive/docs/superpowers/specs/2026-06-24-small-foundational-utilities-design.md
 */

/**
 * @brief Result of @ref SKFit::fitSK.
 */
struct SKFitResult
{
    TransferFunction     model;     ///< Fitted discrete-time model after the final iteration.
    std::vector<double>  iterCost;  ///< RMSE per SK iteration (index 0 = unweighted baseline).
    bool                 converged = false; ///< True if coefficient displacement dropped below tol.
};

/**
 * @brief Iteratively-reweighted (Sanathanan-Koerner) complex-response fitting.
 */
class SKFit
{
public:
    /**
     * @brief Fit a num_order/den_order TransferFunction via SK-reweighted least squares.
     *
     * Iteration 0 is an unweighted Levy fit (identical to @ref FreqDomainIdentifier::fitLevy).
     * Each subsequent iteration reweights every sample by `1 / |D_prev(zinv_k)|`, where
     * `D_prev` is the previous iteration's fitted denominator - the classical SK reweighting,
     * which minimizes the residual `|N_k - H_k*D_k|^2 / |D_prev,k|^2` once squared inside the
     * least-squares solve.
     *
     * @param freqs     Frequency vector [rad/s].
     * @param response  Complex frequency response at each frequency in @p freqs.
     * @param num_order Numerator order m.
     * @param den_order Denominator order n.
     * @param Ts        Sample time [s].
     * @param max_iter  Maximum SK iterations.
     * @param tol       Stop when the coefficient vector's max absolute change drops below this.
     * @return SKFitResult with the final fitted model, the per-iteration RMSE history, and a
     *         convergence flag.
     * @throws std::invalid_argument If @p freqs/@p response have mismatched lengths, or if the
     *         system is underdetermined (same checks as `fitLevy`).
     */
    static SKFitResult fitSK(const std::vector<double> &freqs,
                              const std::vector<std::complex<double>> &response,
                              int num_order, int den_order, double Ts,
                              int max_iter = 20, double tol = 1e-4);
};

// =============================================================================================
// VectorFitting
// =============================================================================================

/**
 * @brief Rational approximation of frequency-domain magnitude data via Sanathanan-Koerner
 *        (SK) iterative weighted least-squares - the core step of full DK-iteration.
 *
 * Given a set of (omega, magnitude) samples, VectorFitting::fitMagnitude() returns a
 * stable discrete-time StateSpace H(z) such that |H(e^{jomegaTs})| approx = magnitude(omega) over the
 * provided frequency grid.
 *
 * **Algorithm (SK iteration, real-pole variant):**
 * 1. Initialise n_poles real poles: log-uniformly spaced on (0, pi/Ts) -> mapped inside
 *    the unit disk via p_k = exp(-sigma_k * Ts).
 * 2. Build the linear system in the SK frame (divides the numerator/denominator model by
 *    the previous-iteration denominator to re-linearise).
 * 3. Solve the over-determined real LS problem for numerator and denominator coefficients.
 * 4. Relocate poles to roots of the new denominator polynomial; enforce stability by
 *    reflecting any roots outside the unit disk back inside.
 * 5. Repeat for max_iter rounds or until pole displacement < tol.
 * 6. Return the rational model in first-companion state-space form.
 *
 * **Use in DK-iteration:** set MuSynParams::dFitOrder > 1.  The D-step fits a dFitOrder-pole
 * filter to the per-channel magnitude profile instead of the first-order
 * fitFirstOrderDFilter() heuristic.  This enables accurate approximation of structured
 * D-scalings with multiple frequency inflections.
 *
 * @see Gustavsen & Semlyen, "Rational approximation of frequency domain responses by
 *      vector fitting," IEEE Trans. Power Del. 14(3), 1999.
 * @see DiscreteHinf::solveMuSyn (MuSynParams::dFitOrder).
 */

/**
 * @brief Tuning parameters for VectorFitting::fitMagnitude().
 */
struct VectorFittingParams
{
    int    max_iter = 10;   ///< SK iteration limit.
    double tol      = 1e-5; ///< Stop when max pole displacement (|Deltap|) < tol.
    double eps_mag  = 1e-9; ///< Regularisation floor for near-zero magnitudes.
};

/**
 * @brief Result of VectorFitting::fitMagnitude().
 */
struct VectorFittingResult
{
    bool   converged = false; ///< @c true if pole displacement < VectorFittingParams::tol.
    int    iterations = 0;    ///< SK rounds performed.
    double rms_error  = 0.0;  ///< RMS relative error |fit - target| / |target| at data points.
};

/**
 * @brief Rational approximation of real positive frequency-domain magnitude profiles.
 *
 * All poles in the returned StateSpace are real and inside the unit disk (stable).
 * The filter has unity gain at omega = 0 (DC) by default - useful for D-scaling normalization.
 */
class VectorFitting
{
public:
    /**
     * @brief Fit a stable rational filter H(z) to the given magnitude profile.
     *
     * @param omega_grid  Frequency grid [rad/s] - strictly increasing, in [0, pi/Ts).
     * @param magnitude   Positive target magnitudes |H(jomega)| at each grid point.
     * @param n_poles     Number of real poles (order of the rational approximant).
     * @param Ts          Sample period [s].
     * @param[out] result Diagnostic information (convergence, iterations, RMS error).
     * @param params      Algorithm tuning (default suitable for D-scaling profiles).
     * @return            Discrete-time StateSpace H(z) of order n_poles.
     */
    static StateSpace fitMagnitude(
        const std::vector<double>      &omega_grid,
        const std::vector<double>      &magnitude,
        int                             n_poles,
        double                          Ts,
        VectorFittingResult            &result,
        const VectorFittingParams      &params = {});

    /**
     * @brief Evaluate |H(e^{jomegaTs})| for a given StateSpace and frequency.
     * @param sys StateSpace to evaluate.
     * @param omega Frequency [rad/s].
     * @return |H(e^{jomegaTs})| - positive real scalar.
     */
    static double evalMagnitude(const StateSpace &sys, double omega);

private:
    // Build the SK divided LS matrix and RHS for one iteration.
    static void buildSKSystem(
        const std::vector<std::complex<double>> &z_grid,   // z = exp(j*omega*Ts)
        const std::vector<double>               &mag,      // target magnitudes
        const Eigen::VectorXd                   &poles,    // current poles (real, inside disk)
        int n_poles,
        Eigen::MatrixXd &A_out,
        Eigen::VectorXd &b_out);

    // Stabilise poles: reflect |p| > 1 to 1/p.
    static void enforcePoleStability(Eigen::VectorXd &poles);

    // Build state-space from partial-fraction residues and real poles.
    static StateSpace buildStateSpace(
        const Eigen::VectorXd &poles,
        const Eigen::VectorXd &residues,
        double d_gain,
        double Ts);

    // Log-spaced initial poles inside the unit disk.
    static Eigen::VectorXd initPoles(int n_poles, double omega_max, double Ts);
};

// =============================================================================================
// ComplexVectorFit
// =============================================================================================

/**
 * @brief Vector Fitting with complex-conjugate pole pairs for resonant frequency-response data
 *        (Phase 3 FD2).
 *
 * Generalizes VectorFitting::fitMagnitude's real-pole/magnitude-only Sanathanan-Koerner loop to
 * (a) a full complex (magnitude+phase) target response and (b) complex-conjugate pole pairs, with
 * explicit pole/residue tracking - the one combination this codebase doesn't otherwise cover
 * (SKFit already fits a general complex response, but only ever returns polynomial
 * coefficients, not explicit pole locations).
 *
 * Basis convention matches TransferFunction's native form (H(zinv) = N(zinv)/D(zinv), D[0]=1,
 * zinv = z^-1), the same convention FreqDomainIdentifier::buildLevySystem/SKFit use - NOT
 * VectorFitting::buildSKSystem's internal ascending-z^{+j} convention, which is private to that
 * class's own StateSpace construction and would not produce valid TransferFunction coefficients
 * if copied directly.
 *
 * @see Gustavsen & Semlyen, "Rational approximation of frequency domain responses by vector
 *      fitting," IEEE Trans. Power Del. 14(3), 1999.
 * @see VectorFitting (above) for the real-pole/magnitude-only sibling this generalizes.
 * @see SKFit (above) for the complex-response sibling (Phase 3 FD1) - same input, but returns only
 *      polynomial coefficients, no explicit pole/residue tracking.
 * @see archive/docs/superpowers/specs/2026-06-25-complex-vector-fit-design.md
 */

/**
 * @brief Result of @ref ComplexVectorFit::fit.
 */
struct ComplexVectorFitResult
{
    TransferFunction model;                      ///< Fitted discrete-time model.
    std::vector<std::complex<double>> poles;     ///< Diagnostic: final pole locations.
    std::vector<std::complex<double>> residues;  ///< Diagnostic: partial-fraction residues.
    std::vector<double> iterError;                ///< RMSE per SK iteration.
    bool converged = false;                       ///< True if coefficient displacement < tol.
};

/**
 * @brief Vector Fitting with complex-conjugate pole pairs for a complex frequency response.
 */
class ComplexVectorFit
{
public:
    /**
     * @brief Fit n_real_poles real poles plus n_complex_pairs complex-conjugate pole pairs to a
     *        complex (magnitude+phase) frequency response.
     *
     * @param omega           Frequency grid [rad/s].
     * @param response        Complex frequency response H(e^{j*omega*Ts}) at each frequency.
     * @param n_real_poles    Number of real poles (>= 0).
     * @param n_complex_pairs Number of complex-conjugate pole pairs (>= 0).
     * @param Ts              Sample time [s].
     * @param max_iter        SK iteration limit.
     * @param tol             Stop when max coefficient displacement drops below this.
     * @return ComplexVectorFitResult with the fitted model, diagnostic poles/residues, the
     *         per-iteration RMSE history, and a convergence flag.
     * @throws std::invalid_argument If @p omega/@p response are empty or mismatched in length,
     *         if n_real_poles + n_complex_pairs <= 0, or if the system is underdetermined.
     */
    static ComplexVectorFitResult fit(const std::vector<double> &omega,
                                       const std::vector<std::complex<double>> &response,
                                       int n_real_poles, int n_complex_pairs, double Ts,
                                       int max_iter = 20, double tol = 1e-6);

private:
    // Build the SK divided LS system for a complex target response (real+imag stacked rows) in
    // the zinv domain: divides by D_prev(zinv) = prod_k(1 - poles[k]*zinv); D_prev=1 reproduces
    // FreqDomainIdentifier::buildLevySystem's unweighted basis exactly.
    static void buildSystem(const std::vector<std::complex<double>> &zinv_grid,
                             const std::vector<std::complex<double>> &response,
                             const std::vector<std::complex<double>> &poles,
                             Eigen::MatrixXd &A_out, Eigen::VectorXd &b_out);

    // p <- 1/conj(p) if |p| >= 1, else p unchanged.
    static std::complex<double> reflectPole(std::complex<double> p);

    // n_real_poles log-spaced real poles + n_complex_pairs log-spaced conjugate pairs (fixed
    // initial damping zeta=0.1), mapped into the unit disk.
    static std::vector<std::complex<double>> initPoles(int n_real_poles, int n_complex_pairs,
                                                         double omega_max, double Ts);
};

} // namespace ctrl

CTRL_REGISTER_FEATURE(freq_domain_identifier)
CTRL_REGISTER_FEATURE(sk_fit)
CTRL_REGISTER_FEATURE(vector_fitting)
CTRL_REGISTER_FEATURE(complex_vector_fit)
