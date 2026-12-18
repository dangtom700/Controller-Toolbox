#include "FrequencyDomainFit.h"
#include "GapMetric.h" // freqResponseGrid for eval
#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <complex>
#include <iostream>
#include <stdexcept>

namespace ctrl {

// =============================================================================================
// FreqDomainIdentifier
// =============================================================================================

void FreqDomainIdentifier::buildLevySystem(const std::vector<double> &freqs,
                                            const std::vector<std::complex<double>> &response,
                                            int num_order, int den_order, double Ts,
                                            const std::vector<double> &weights,
                                            Eigen::MatrixXd &Phi, Eigen::VectorXd &y)
{
    if (freqs.size() != response.size())
        throw std::invalid_argument(
            "FreqDomainIdentifier::buildLevySystem: freqs and response must have the same length.");
    if (!weights.empty() && weights.size() != freqs.size())
        throw std::invalid_argument(
            "FreqDomainIdentifier::buildLevySystem: weights must be empty or match freqs in length.");

    const int n_unknowns = num_order + 1 + den_order;
    const std::size_t M  = freqs.size();
    if (static_cast<int>(M) < n_unknowns)
        throw std::invalid_argument(
            "FreqDomainIdentifier::buildLevySystem: fewer frequency samples than unknown "
            "coefficients (system underdetermined).");

    // Build the real-stacked linear system Phi*x = y from the Levy residual
    // N(zinv_k) - H_data,k * D(zinv_k) = 0, with D's constant term fixed to 1:
    //   sum_i b_i*zinv_k^i - sum_j a_j*H_data,k*zinv_k^j = H_data,k
    // Each sample's stacked row pair is scaled by weights[k] (1.0 when unweighted).
    Phi.resize(2 * M, n_unknowns);
    y.resize(2 * M);

    for (std::size_t k = 0; k < M; ++k)
    {
        const std::complex<double> zinv = std::polar(1.0, -freqs[k] * Ts);
        const std::complex<double> &Hk  = response[k];
        const double w = weights.empty() ? 1.0 : weights[k];

        std::complex<double> zinv_pow(1.0, 0.0); // zinv^0
        for (int i = 0; i <= num_order; ++i)
        {
            Phi(2 * k,     i) = w * zinv_pow.real();
            Phi(2 * k + 1, i) = w * zinv_pow.imag();
            zinv_pow *= zinv;
        }

        zinv_pow = zinv; // zinv^1
        for (int j = 1; j <= den_order; ++j)
        {
            const std::complex<double> coeff = -(Hk * zinv_pow);
            Phi(2 * k,     num_order + j) = w * coeff.real();
            Phi(2 * k + 1, num_order + j) = w * coeff.imag();
            zinv_pow *= zinv;
        }

        y(2 * k)     = w * Hk.real();
        y(2 * k + 1) = w * Hk.imag();
    }
}

double FreqDomainIdentifier::fitRMSE(const std::vector<double> &freqs,
                                      const std::vector<std::complex<double>> &response,
                                      const std::vector<double> &num, const std::vector<double> &den,
                                      double Ts)
{
    const std::size_t M = freqs.size();
    const int num_order = static_cast<int>(num.size()) - 1;
    const int den_order = static_cast<int>(den.size()) - 1;

    double sse = 0.0;
    for (std::size_t k = 0; k < M; ++k)
    {
        const std::complex<double> zinv = std::polar(1.0, -freqs[k] * Ts);

        std::complex<double> N(0.0, 0.0), zinv_pow(1.0, 0.0);
        for (int i = 0; i <= num_order; ++i)
        {
            N += num[i] * zinv_pow;
            zinv_pow *= zinv;
        }

        std::complex<double> D(1.0, 0.0);
        zinv_pow = zinv;
        for (int j = 1; j <= den_order; ++j)
        {
            D += den[j] * zinv_pow;
            zinv_pow *= zinv;
        }

        const std::complex<double> diff = response[k] - N / D;
        sse += std::norm(diff);
    }
    return std::sqrt(sse / static_cast<double>(M));
}

FreqDomainFitResult FreqDomainIdentifier::fitLevy(const std::vector<double> &freqs,
                                                   const std::vector<std::complex<double>> &response,
                                                   int num_order, int den_order, double Ts)
{
    Eigen::MatrixXd Phi;
    Eigen::VectorXd y;
    buildLevySystem(freqs, response, num_order, den_order, Ts, {}, Phi, y);

    const int n_unknowns = num_order + 1 + den_order;
    Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(Phi);
    const Eigen::VectorXd x = qr.solve(y);
    const bool full_rank    = qr.rank() == n_unknowns;

    std::vector<double> num(num_order + 1);
    for (int i = 0; i <= num_order; ++i)
        num[i] = x(i);

    std::vector<double> den(den_order + 1);
    den[0] = 1.0;
    for (int j = 1; j <= den_order; ++j)
        den[j] = x(num_order + j);

    TransferFunction tf(num, den, Ts);
    const double rmse = fitRMSE(freqs, response, num, den, Ts);

    return FreqDomainFitResult{std::move(tf), rmse, full_rank};
}

// =============================================================================================
// SKFit
// =============================================================================================

SKFitResult SKFit::fitSK(const std::vector<double> &freqs,
                          const std::vector<std::complex<double>> &response,
                          int num_order, int den_order, double Ts,
                          int max_iter, double tol)
{
    if (freqs.size() != response.size())
        throw std::invalid_argument("SKFit::fitSK: freqs and response must have the same length.");

    const int n_unknowns = num_order + 1 + den_order;
    const std::size_t M  = freqs.size();
    if (static_cast<int>(M) < n_unknowns)
        throw std::invalid_argument(
            "SKFit::fitSK: fewer frequency samples than unknown coefficients (system underdetermined).");

    constexpr double kEpsD = 1e-9; // floor on |D_prev| to avoid divide-by-near-zero weights

    // SKFitResult holds a TransferFunction (no default constructor), so it cannot be
    // default-constructed and incrementally filled in across the loop - accumulate into
    // plain locals instead and build the result via aggregate-init only at the return.
    std::vector<double> weights; // empty = unweighted (iteration 0)
    std::vector<double> num(num_order + 1);
    std::vector<double> den(den_order + 1, 0.0);
    den[0] = 1.0;
    Eigen::VectorXd xPrev;
    std::vector<double> iterCost;
    bool converged = false;

    for (int iter = 0; iter < max_iter; ++iter)
    {
        Eigen::MatrixXd Phi;
        Eigen::VectorXd y;
        FreqDomainIdentifier::buildLevySystem(freqs, response, num_order, den_order, Ts,
                                               weights, Phi, y);

        Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(Phi);
        const Eigen::VectorXd x = qr.solve(y);

        for (int i = 0; i <= num_order; ++i)
            num[i] = x(i);
        den[0] = 1.0;
        for (int j = 1; j <= den_order; ++j)
            den[j] = x(num_order + j);

        iterCost.push_back(FreqDomainIdentifier::fitRMSE(freqs, response, num, den, Ts));

        if (iter > 0)
        {
            const double maxDelta = (x - xPrev).cwiseAbs().maxCoeff();
            if (maxDelta < tol)
            {
                converged = true;
                xPrev = x;
                break;
            }
        }
        xPrev = x;

        // Reweight for the next iteration: w_k = 1 / max(|D_prev(zinv_k)|, eps).
        weights.assign(M, 1.0);
        for (std::size_t k = 0; k < M; ++k)
        {
            const std::complex<double> zinv = std::polar(1.0, -freqs[k] * Ts);
            std::complex<double> D(1.0, 0.0), zinv_pow = zinv;
            for (int j = 1; j <= den_order; ++j)
            {
                D += den[j] * zinv_pow;
                zinv_pow *= zinv;
            }
            weights[k] = 1.0 / std::max(std::abs(D), kEpsD);
        }
    }

    return SKFitResult{TransferFunction(num, den, Ts), iterCost, converged};
}

// =============================================================================================
// VectorFitting
// =============================================================================================

    // ============================================================================
    // initPoles: log-spaced real poles inside the unit disk, mapped from
    //            continuous-time: sigma_k = exp(log(omega_min) + k*step) -> p_k = exp(-sigma_k*Ts)
    // ============================================================================
    Eigen::VectorXd VectorFitting::initPoles(int n_poles, double omega_max, double Ts)
    {
        if (n_poles <= 0)
            return Eigen::VectorXd();
        const double omega_min = 1e-3; // avoid DC pole
        const double sig_lo = omega_min;
        const double sig_hi = std::min(omega_max * 0.8, M_PI / Ts * 0.9);

        Eigen::VectorXd poles(n_poles);
        if (n_poles == 1)
        {
            poles(0) = std::exp(-0.5 * (sig_lo + sig_hi) * Ts);
            return poles;
        }
        for (int k = 0; k < n_poles; ++k)
        {
            const double t = static_cast<double>(k) / (n_poles - 1);
            // log-spaced sigma
            const double sigma = std::exp(std::log(sig_lo) * (1.0 - t) + std::log(sig_hi) * t);
            poles(k) = std::exp(-sigma * Ts);
        }
        return poles;
    }

    // ============================================================================
    // enforcePoleStability: reflect any pole |p| >= 1 back to 1/p, and ensure p > 0.
    // ============================================================================
    void VectorFitting::enforcePoleStability(Eigen::VectorXd &poles)
    {
        for (int k = 0; k < poles.size(); ++k)
        {
            double p = poles(k);
            if (std::abs(p) >= 1.0)
                p = 1.0 / p; // reflect inside unit disk
            // keep poles real and positive (negative poles cause aliasing issues)
            if (p <= 0.0)
                p = 1e-6;
            poles(k) = p;
        }
    }

    // ============================================================================
    // buildSKSystem - construct the Sanathanan-Koerner divided LS system.
    //
    // Model: H(z) = N(z)/D(z)   where D is monic, n_poles-th order in z^{-1}.
    //
    // At iteration k: divide by D^{(k)}(z) to linearise:
    //   D^{(k)} * H approx = N  ->  Sigma_j c_j * phi_j(z) = (D^{(k)}(z) * H(z)) / D^{(k)}(z)
    //
    // Basis functions phi_j(z) = z^{-j} / D^{(k)}(z)  for j=0..n_poles  (numerator)
    //   and  psi_j(z) = -H(z) * z^{-j} / D^{(k)}(z)  for j=1..n_poles (denominator)
    //
    // Because H and phi/psi are all real at real frequencies, we work with real LS.
    // ============================================================================
    void VectorFitting::buildSKSystem(
        const std::vector<std::complex<double>> &z_grid,
        const std::vector<double> &mag,
        const Eigen::VectorXd &poles,
        int n_poles,
        Eigen::MatrixXd &A_out,
        Eigen::VectorXd &b_out)
    {
        const int N = static_cast<int>(z_grid.size());
        const int nc = n_poles + 1; // numerator coefficients c_0..c_{n_poles}
        const int nad = n_poles;    // denominator adjustments a_1..a_{n_poles}
        const int ncols = nc + nad;

        A_out.resize(N, ncols);
        b_out.resize(N);

        for (int i = 0; i < N; ++i)
        {
            const std::complex<double> z = z_grid[i];
            const double H_i = mag[i];

            // Evaluate D^{(k)}(z) = prod(z - p_k) / z^{n_poles}  (monic in z-form)
            // For the LS problem, we use partial-fractions:  1/D^{(k)} evaluates as
            // the polynomial  Pi(z - p_k) in the denominator.
            // Simpler: denominator in z^{-1} form: D(z^{-1}) = 1 + Sigma_k a_k * z^{-k}
            // We compute D^{(k)}(z_i) explicitly from current poles:
            //   D(z) = prod_{k=1..n} (z - p_k) / z^n
            //   On unit circle z=e^{jomega}: this is the product of (z-p_k).

            std::complex<double> Dk(1.0, 0.0);
            for (int k = 0; k < n_poles; ++k)
            {
                // pole p_k is real; cast to complex for multiplication
                Dk *= (z - std::complex<double>(poles(k), 0.0));
            }
            // normalise: Dk is z^{n_poles} * monic-D(z^{-1}) evaluated at z
            const double Dk_abs2 = std::norm(Dk);
            if (Dk_abs2 < 1e-30)
            {
                A_out.row(i).setZero();
                b_out(i) = 0.0;
                continue;
            }

            // Numerator columns: z^{j} / Dk for j = 0..n_poles (in z basis)
            // In practice: col j corresponds to z^{j} / prod(z - p_k).
            // We take the real part of z^j / Dk, weighted by |Dk|^{-1}.
            std::complex<double> z_pow(1.0, 0.0); // z^0
            for (int j = 0; j < nc; ++j)
            {
                // real part of (z^j / Dk)
                const std::complex<double> basis = z_pow / Dk;
                A_out(i, j) = basis.real();
                z_pow *= z;
            }

            // Denominator columns: -H(z) * z^{j+1} / Dk  for j=0..n_poles-1
            std::complex<double> z_pow2 = z; // z^1
            for (int j = 0; j < nad; ++j)
            {
                const std::complex<double> basis = -std::complex<double>(H_i, 0.0) * z_pow2 / Dk;
                A_out(i, nc + j) = basis.real();
                z_pow2 *= z;
            }

            b_out(i) = (std::complex<double>(H_i, 0.0) / Dk).real();
        }
    }

    // ============================================================================
    // buildStateSpace - companion form from real poles and residues.
    // H(z) = Sigma_k r_k / (z - p_k) + d_gain
    //       = C (zI - A)^{-1} B + d_gain
    // Diagonal A = diag(p), B = ones, C = r'.
    // ============================================================================
    StateSpace VectorFitting::buildStateSpace(
        const Eigen::VectorXd &poles,
        const Eigen::VectorXd &residues,
        double d_gain,
        double Ts)
    {
        const int n = poles.size();
        Eigen::MatrixXd A = poles.asDiagonal(); // n*n diagonal
        Eigen::MatrixXd B = Eigen::MatrixXd::Ones(n, 1);
        Eigen::MatrixXd C = residues.transpose(); // 1*n
        Eigen::MatrixXd D(1, 1);
        D(0, 0) = d_gain;
        return StateSpace(A, B, C, D, Ts);
    }

    // ============================================================================
    // evalMagnitude
    // ============================================================================
    double VectorFitting::evalMagnitude(const StateSpace &sys, double omega)
    {
        const double Ts = sys.Ts;
        const std::complex<double> z(std::cos(omega * Ts), std::sin(omega * Ts));
        const int n = sys.A.rows();
        // const int ny = sys.C.rows();
        // const int nu = sys.D.cols();

        Eigen::MatrixXcd I = Eigen::MatrixXcd::Identity(n, n);
        Eigen::MatrixXcd zI = z * I;

        Eigen::FullPivLU<Eigen::MatrixXcd> lu(zI - sys.A.cast<std::complex<double>>());
        if (!lu.isInvertible())
            return 0.0;

        const Eigen::MatrixXcd H = sys.C.cast<std::complex<double>>() *
                                       lu.solve(sys.B.cast<std::complex<double>>()) +
                                   sys.D.cast<std::complex<double>>();
        return H.norm(); // Frobenius norm = |scalar| for SISO
    }

    // ============================================================================
    // fitMagnitude - main entry point
    // ============================================================================
    StateSpace VectorFitting::fitMagnitude(
        const std::vector<double> &omega_grid,
        const std::vector<double> &magnitude,
        int n_poles,
        double Ts,
        VectorFittingResult &result,
        const VectorFittingParams &params)
    {
        const int N = static_cast<int>(omega_grid.size());
        if (N == 0 || magnitude.size() != static_cast<size_t>(N))
            throw std::invalid_argument("VectorFitting: omega_grid and magnitude must be non-empty and same size.");
        if (n_poles < 1)
            throw std::invalid_argument("VectorFitting: n_poles must be >= 1.");

        // Build z-grid on the unit circle
        std::vector<std::complex<double>> z_grid(N);
        for (int i = 0; i < N; ++i)
            z_grid[i] = std::complex<double>(std::cos(omega_grid[i] * Ts),
                                             std::sin(omega_grid[i] * Ts));

        // Sanitise magnitudes: replace zeros with floor
        std::vector<double> mag(N);
        for (int i = 0; i < N; ++i)
            mag[i] = std::max(std::abs(magnitude[i]), params.eps_mag);

        // Initialise poles
        const double omega_max = omega_grid.back();
        Eigen::VectorXd poles = initPoles(n_poles, omega_max, Ts);

        result.converged = false;
        result.iterations = 0;

        Eigen::VectorXd residues = Eigen::VectorXd::Ones(n_poles) * 0.1;
        double d_gain = mag[N / 2]; // rough DC initialisation

        // Hoisted outside the SK loop to avoid reallocating the solver each iteration
        Eigen::MatrixXd companion = Eigen::MatrixXd::Zero(n_poles, n_poles);
        for (int k = 0; k < n_poles - 1; ++k)
            companion(k + 1, k) = 1.0;
        Eigen::EigenSolver<Eigen::MatrixXd> es;

        for (int iter = 0; iter < params.max_iter; ++iter)
        {
            Eigen::MatrixXd A;
            Eigen::VectorXd b;
            buildSKSystem(z_grid, mag, poles, n_poles, A, b);

            // Solve LS: A * x = b
            Eigen::VectorXd x = A.colPivHouseholderQr().solve(b);

            // Extract numerator coefficients c_0..c_{n_poles} and denominator adjustment a_1..a_{n_poles}
            const int nc = n_poles + 1;
            const Eigen::VectorXd c_coeff = x.head(nc);      // numerator
            const Eigen::VectorXd a_coeff = x.tail(n_poles); // denominator a_1..a_n

            // Update companion matrix denominator row (subdiagonal is fixed after hoisting)
            for (int k = 0; k < n_poles; ++k)
                companion(0, k) = -a_coeff(n_poles - 1 - k);

            es.compute(companion, false);
            Eigen::VectorXd new_poles(n_poles);
            const auto &evals = es.eigenvalues();
            // For a real polynomial, eigenvalues come as real scalars or conjugate pairs.
            // For each complex pair (r+ji, r-ji): represent as two real poles at r and
            // r+1e-6*|j| to avoid exact-duplicate degenerate poles in the LS system.
            std::vector<bool> conjugate_used(n_poles, false);
            for (int k = 0; k < n_poles; ++k)
            {
                if (conjugate_used[k]) continue;
                const std::complex<double> ev = evals(k);
                const double im = std::abs(ev.imag());
                if (im > 1e-10 * (std::abs(ev.real()) + 1.0)) {
                    // Complex eigenvalue: find and mark its conjugate
                    for (int j = k + 1; j < n_poles; ++j) {
                        if (!conjugate_used[j] &&
                            std::abs(evals(j).real() - ev.real()) < 1e-8 &&
                            std::abs(evals(j).imag() + ev.imag()) < 1e-8) {
                            // Conjugate found: second slot gets a slight perturbation to avoid
                            // rank-deficient Vandermonde when two poles are identical
                            new_poles(j) = ev.real() + 1e-6 * im;
                            conjugate_used[j] = true;
                            break;
                        }
                    }
                    std::clog << "[VectorFitting] complex pole " << k
                              << " (" << ev.real() << "+" << ev.imag() << "j)"
                              << " - real-pole approximation only; upgrade poles to VectorXcd for exact complex-pole support\n";
                }
                new_poles(k) = ev.real();
            }
            enforcePoleStability(new_poles);

            // Convergence check
            const double max_disp = (new_poles - poles).cwiseAbs().maxCoeff();
            poles = new_poles;
            ++result.iterations;

            // After pole update, solve for residues with fixed poles (one LS)
            // H(z) = Sigma_k r_k / (z - p_k) + d
            // Build a new LS for residues only
            Eigen::MatrixXd Ar(N, n_poles + 1);
            Eigen::VectorXd br(N);
            for (int i = 0; i < N; ++i)
            {
                const std::complex<double> z = z_grid[i];
                for (int k = 0; k < n_poles; ++k)
                {
                    const std::complex<double> term = 1.0 / (z - std::complex<double>(poles(k), 0.0));
                    Ar(i, k) = term.real();
                }
                Ar(i, n_poles) = 1.0; // constant term d
                br(i) = mag[i];
            }
            Eigen::VectorXd rd = Ar.colPivHouseholderQr().solve(br);
            residues = rd.head(n_poles);
            d_gain = rd(n_poles);

            if (max_disp < params.tol)
            {
                result.converged = true;
                break;
            }
        }

        // Compute RMS relative error
        {
            const StateSpace sys = buildStateSpace(poles, residues, d_gain, Ts);
            double rms = 0.0;
            for (int i = 0; i < N; ++i)
            {
                const double fit = evalMagnitude(sys, omega_grid[i]);
                const double rel = (fit - mag[i]) / mag[i];
                rms += rel * rel;
            }
            result.rms_error = std::sqrt(rms / N);
        }

        return buildStateSpace(poles, residues, d_gain, Ts);
    }

// =============================================================================================
// ComplexVectorFit
// =============================================================================================

std::complex<double> ComplexVectorFit::reflectPole(std::complex<double> p)
{
    if (std::abs(p) >= 1.0)
        return 1.0 / std::conj(p);
    return p;
}

std::vector<std::complex<double>> ComplexVectorFit::initPoles(
    int n_real_poles, int n_complex_pairs, double omega_max, double Ts)
{
    std::vector<std::complex<double>> poles;
    poles.reserve(n_real_poles + 2 * n_complex_pairs);

    const double omega_min = 1e-3;
    const double sig_lo = omega_min;
    const double sig_hi = std::min(omega_max * 0.8, M_PI / Ts * 0.9);

    for (int k = 0; k < n_real_poles; ++k)
    {
        const double t = (n_real_poles == 1) ? 0.5
                          : static_cast<double>(k) / (n_real_poles - 1);
        const double sigma = std::exp(std::log(sig_lo) * (1.0 - t) + std::log(sig_hi) * t);
        poles.emplace_back(std::exp(-sigma * Ts), 0.0);
    }

    constexpr double kZeta = 0.1;
    for (int k = 0; k < n_complex_pairs; ++k)
    {
        const double t = (n_complex_pairs == 1) ? 0.5
                          : static_cast<double>(k) / (n_complex_pairs - 1);
        const double wn = std::exp(std::log(sig_lo) * (1.0 - t) + std::log(sig_hi) * t);
        const double sigma = kZeta * wn;
        const double wd = wn * std::sqrt(1.0 - kZeta * kZeta);
        const std::complex<double> s(-sigma, wd);
        const std::complex<double> p = std::exp(s * Ts);
        poles.push_back(p);
        poles.push_back(std::conj(p));
    }
    return poles;
}

void ComplexVectorFit::buildSystem(
    const std::vector<std::complex<double>> &zinv_grid,
    const std::vector<std::complex<double>> &response,
    const std::vector<std::complex<double>> &poles,
    Eigen::MatrixXd &A_out,
    Eigen::VectorXd &b_out)
{
    const int N = static_cast<int>(zinv_grid.size());
    const int n_poles = static_cast<int>(poles.size());
    const int nc = n_poles + 1;
    const int ncols = nc + n_poles;

    A_out.resize(2 * N, ncols);
    b_out.resize(2 * N);

    for (int i = 0; i < N; ++i)
    {
        const std::complex<double> zinv = zinv_grid[i];
        const std::complex<double> H_i = response[i];

        std::complex<double> Dprev(1.0, 0.0);
        for (int k = 0; k < n_poles; ++k)
            Dprev *= (1.0 - poles[k] * zinv);

        if (std::norm(Dprev) < 1e-30)
        {
            A_out.row(2 * i).setZero();
            A_out.row(2 * i + 1).setZero();
            b_out(2 * i) = 0.0;
            b_out(2 * i + 1) = 0.0;
            continue;
        }

        std::complex<double> zinv_pow(1.0, 0.0);
        for (int j = 0; j < nc; ++j)
        {
            const std::complex<double> basis = zinv_pow / Dprev;
            A_out(2 * i, j)     = basis.real();
            A_out(2 * i + 1, j) = basis.imag();
            zinv_pow *= zinv;
        }

        zinv_pow = zinv;
        for (int j = 0; j < n_poles; ++j)
        {
            const std::complex<double> basis = -H_i * zinv_pow / Dprev;
            A_out(2 * i, nc + j)     = basis.real();
            A_out(2 * i + 1, nc + j) = basis.imag();
            zinv_pow *= zinv;
        }

        const std::complex<double> rhs = H_i / Dprev;
        b_out(2 * i)     = rhs.real();
        b_out(2 * i + 1) = rhs.imag();
    }
}

ComplexVectorFitResult ComplexVectorFit::fit(
    const std::vector<double> &omega,
    const std::vector<std::complex<double>> &response,
    int n_real_poles, int n_complex_pairs, double Ts,
    int max_iter, double tol)
{
    const int N = static_cast<int>(omega.size());
    if (N == 0 || response.size() != static_cast<size_t>(N))
        throw std::invalid_argument(
            "ComplexVectorFit::fit: omega and response must be non-empty and same size.");
    if (n_real_poles < 0 || n_complex_pairs < 0 || (n_real_poles + n_complex_pairs) <= 0)
        throw std::invalid_argument(
            "ComplexVectorFit::fit: need at least one pole (n_real_poles + n_complex_pairs > 0).");

    const int n_poles = n_real_poles + 2 * n_complex_pairs;
    const int n_unknowns = 2 * n_poles + 1;
    if (N < n_unknowns)
        throw std::invalid_argument(
            "ComplexVectorFit::fit: fewer frequency samples than unknown coefficients "
            "(system underdetermined).");

    std::vector<std::complex<double>> zinv_grid(N);
    for (int i = 0; i < N; ++i)
        zinv_grid[i] = std::polar(1.0, -omega[i] * Ts);

    std::vector<std::complex<double>> poles =
        initPoles(n_real_poles, n_complex_pairs, omega.back(), Ts);

    Eigen::MatrixXd companion = Eigen::MatrixXd::Zero(n_poles, n_poles);
    for (int k = 0; k < n_poles - 1; ++k)
        companion(k + 1, k) = 1.0;
    Eigen::EigenSolver<Eigen::MatrixXd> es;

    const int nc = n_poles + 1;
    std::vector<double> num(nc, 0.0);
    std::vector<double> den(nc, 0.0);
    den[0] = 1.0;
    Eigen::VectorXd xPrev;
    std::vector<double> iterError;
    bool converged = false;

    for (int iter = 0; iter < max_iter; ++iter)
    {
        Eigen::MatrixXd A;
        Eigen::VectorXd b;
        buildSystem(zinv_grid, response, poles, A, b);

        const Eigen::VectorXd x = A.colPivHouseholderQr().solve(b);

        for (int i = 0; i < nc; ++i)
            num[i] = x(i);
        den[0] = 1.0;
        for (int j = 1; j <= n_poles; ++j)
            den[j] = x(nc + j - 1);

        iterError.push_back(FreqDomainIdentifier::fitRMSE(omega, response, num, den, Ts));

        if (iter > 0)
        {
            const double maxDelta = (x - xPrev).cwiseAbs().maxCoeff();
            if (maxDelta < tol)
            {
                converged = true;
                xPrev = x;
                break;
            }
        }
        xPrev = x;

        for (int k = 0; k < n_poles; ++k)
            companion(0, k) = -den[k + 1];
        es.compute(companion, false);
        const auto &evals = es.eigenvalues();
        for (int k = 0; k < n_poles; ++k)
            poles[k] = reflectPole(evals(k));
    }

    for (int k = 0; k < n_poles; ++k)
        companion(0, k) = -den[k + 1];
    es.compute(companion, false);
    std::vector<std::complex<double>> finalPoles(n_poles);
    for (int k = 0; k < n_poles; ++k)
        finalPoles[k] = es.eigenvalues()(k);

    // Residues (diagnostic only, no model dependency): r_k = Nz(p_k)/Dz'(p_k), where
    // Nz(z) = sum_j num[j]*z^(n_poles-j), Dz(z) = sum_j den[j]*z^(n_poles-j) are num/den
    // re-expressed as polynomials in z (clearing the zinv powers) - H(1/z) = Nz(z)/Dz(z)
    // exactly, with Dz's roots being the companion matrix's eigenvalues found above.
    std::vector<std::complex<double>> residues(n_poles);
    for (int k = 0; k < n_poles; ++k)
    {
        const std::complex<double> p = finalPoles[k];
        std::complex<double> Nz(0.0, 0.0);
        for (int j = 0; j < nc; ++j)
            Nz = Nz * p + num[j];
        std::complex<double> Dzp(0.0, 0.0);
        for (int j = 0; j < n_poles; ++j)
            Dzp = Dzp * p + den[j] * static_cast<double>(n_poles - j);
        residues[k] = (std::abs(Dzp) > 1e-12) ? (Nz / Dzp) : std::complex<double>(0.0, 0.0);
    }

    TransferFunction model(num, den, Ts);
    return ComplexVectorFitResult{model, finalPoles, residues, iterError, converged};
}

} // namespace ctrl
