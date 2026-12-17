#include "SubspaceID.h"
#include <Eigen/QR>
#include <Eigen/SVD>

namespace ctrl
{

namespace
{

// Build block Hankel matrix: data is (q * N), output is (i*q * (N-i)).
// Column c of the result stacks data[:, c], data[:, c+1], ..., data[:, c+i-1].
Eigen::MatrixXd buildHankel(const Eigen::MatrixXd &data, int i)
{
    const int q = data.rows();
    const int N = data.cols();
    const int s = N - i;
    Eigen::MatrixXd H(i * q, s);
    for (int r = 0; r < i; ++r)
        H.middleRows(r * q, q) = data.middleCols(r, s);
    return H;
}

} // namespace

// ---------------------------------------------------------------------------
// subspaceID - MOESP / N4SID / CVA subspace identification
// ---------------------------------------------------------------------------
SubspaceIDResult subspaceID(const Eigen::MatrixXd &Y,
                            const Eigen::MatrixXd &U,
                            int n_order,
                            int i,
                            double Ts,
                            SubspaceMethod method,
                            double svd_tol)
{
    SubspaceIDResult res;
    const int p = Y.rows(); // output dimension
    const int m = U.rows(); // input dimension
    const int N = Y.cols(); // number of samples
    const int s = N - 2 * i; // number of Hankel columns

    // Input checks
    if (U.cols() != N)
    {
        res.message = "U and Y must have the same number of columns (time samples).";
        return res;
    }
    if (s <= n_order)
    {
        res.message = "Not enough data: need N > 2*i_horizon + n_order. "
                      "Increase N or reduce i_horizon / n_order.";
        return res;
    }
    if (i <= n_order / p)
    {
        res.message = "i_horizon too small: need i_horizon > n_order / p. "
                      "Increase i_horizon.";
        return res;
    }
    if (n_order < 1)
    {
        res.message = "n_order must be >= 1.";
        return res;
    }

    // ------------------------------------------------------------------
    // Step 1: build 2i-block Hankel matrices and partition past/future
    // ------------------------------------------------------------------
    const Eigen::MatrixXd Yh = buildHankel(Y, 2 * i); // 2i*p * s
    const Eigen::MatrixXd Uh = buildHankel(U, 2 * i); // 2i*m * s

    const Eigen::MatrixXd Yp = Yh.topRows(i * p);      // i*p * s  (past)
    const Eigen::MatrixXd Yf = Yh.bottomRows(i * p);   // i*p * s  (future)
    const Eigen::MatrixXd Up = Uh.topRows(i * m);      // i*m * s  (past)
    const Eigen::MatrixXd Uf = Uh.bottomRows(i * m);   // i*m * s  (future)

    // Wp = [Up; Yp]  (i*(m+p) * s)
    const int r_uf = i * m;
    const int r_wp = i * (m + p);
    const int r_yf = i * p;
    const int r_tot = r_uf + r_wp + r_yf;

    Eigen::MatrixXd Z(r_tot, s);
    Z.topRows(r_uf)              = Uf;
    Z.middleRows(r_uf, i * m)    = Up;
    Z.middleRows(r_uf + i * m, i * p) = Yp;
    Z.bottomRows(r_yf)           = Yf;

    // ------------------------------------------------------------------
    // Step 2: thin LQ decomposition of Z via QR of Z'.
    //   Z' = Q_thin * R_thin  (s * r_tot and r_tot * r_tot)
    //   Z  = R_thin' * Q_thin'  ->  L = R_thin', Q_rows = Q_thin'
    //
    // The (3,2) block of L (in the partition [Uf; Wp; Yf]) is the key quantity:
    //   L32 = L[r_uf+r_wp : r_tot, r_uf : r_uf+r_wp]   (r_yf x r_wp)
    //
    // WHY L32 equals the oblique projection (MOESP derivation):
    //   The LQ factorisation Z = L Q_rows' (Q_rows column-orthonormal) gives
    //   row-space projections via L's lower-triangular structure.  Specifically,
    //   for the block partition [Uf; Wp; Yf], the (3,2) block L32 satisfies:
    //
    //     L32 Q_rows_2'  =  Yf / Wp * Uf_perp          (oblique projection)
    //
    //   where "Yf / Wp * Uf_perp" denotes the projection of Yf onto the row
    //   space of Wp, along the row space of Uf.  This is the O_i*Xi estimate
    //   of Verhaegen & Dewilde (1992, Eq. 4.3): O_i * X_i = Yf /_{Uf} Wp,
    //   where the column space of L32 spans the extended observability matrix
    //   O_i = [C; CA; CA^2; ...; CA^{i-1}] times the state sequence X_i.
    //
    //   The LQ decomposition implements this cheaply because the row spaces of
    //   Uf and Wp are already split into orthogonal blocks by the triangular
    //   structure of L: L32 inherits only the Wp-direction component of Yf,
    //   with the Uf-direction removed by the L31 block.
    //
    // Ref: Verhaegen & Dewilde (1992) "Subspace model identification, Part 1",
    //      Int. J. Control 56(5); specifically Lemma 3 and Eq. (4.3).
    // ------------------------------------------------------------------
    Eigen::HouseholderQR<Eigen::MatrixXd> qr(Z.transpose()); // QR of (s * r_tot)
    // R is upper triangular (r_tot * r_tot in the thin form produced by the
    // full QR of a fat matrix); L = R' is lower triangular.
    const Eigen::MatrixXd L =
        qr.matrixQR()
          .topRows(r_tot)
          .triangularView<Eigen::Upper>()
          .transpose(); // r_tot * r_tot, lower triangular

    // Extract L32: (r_yf * r_wp)
    const Eigen::MatrixXd L32 = L.block(r_uf + r_wp, r_uf, r_yf, r_wp);
    const Eigen::MatrixXd L22 = L.block(r_uf, r_uf, r_wp, r_wp);
    const Eigen::MatrixXd L33 = L.block(r_uf + r_wp, r_uf + r_wp, r_yf, r_yf);

    // ------------------------------------------------------------------
    // Step 3: weight L32 by method, then SVD to get extended observability
    // matrix Gamma. See SubspaceID.h's subspaceID() docstring and
    // archive/docs/superpowers/specs/2026-06-25-subspace-id-variants-design.md for
    // the full numerical reasoning (in particular why CVA uses a per-channel
    // scalar weight rather than full canonical-variate matrix whitening).
    //
    //   MOESP: SVD(L32) directly (Verhaegen & Dewilde 1992 - no weighting).
    //   N4SID: SVD(L32 * L22^-1) - L22 is already a valid Cholesky-style
    //          square root of Sigma_{Wp|Uf} = L22*L22^T/s, so this is a
    //          single triangular solve, not a full matrix inverse.
    //   CVA:   SVD(diag(w) * L32 * L22^-1) - w is a per-output-channel
    //          noise-scale weight derived from L33 (Yf's residual after
    //          removing BOTH Uf and Wp, i.e. the unpredictable/noise part).
    //          L33's rows are indexed 1:1 by Yf's own row layout (i
    //          repeated blocks of p output channels), so per-channel
    //          noise variance is the mean squared row norm over the i
    //          repetitions.
    // ------------------------------------------------------------------
    Eigen::MatrixXd M;
    Eigen::VectorXd cva_w1; // per-row weight (length r_yf), populated only for CVA

    if (method == SubspaceMethod::MOESP)
    {
        M = L32;
    }
    else
    {
        const double l22_max_diag = L22.diagonal().cwiseAbs().maxCoeff();
        const double l22_min_diag = L22.diagonal().cwiseAbs().minCoeff();
        if (l22_max_diag < 1e-300 || l22_min_diag < 1e-10 * l22_max_diag)
        {
            res.message = "Input excitation too weak for weighted subspace ID "
                          "(L22 near-singular); check persistence of excitation.";
            return res;
        }

        const Eigen::MatrixXd L22_inv =
            L22.triangularView<Eigen::Lower>().solve(Eigen::MatrixXd::Identity(r_wp, r_wp));

        if (method == SubspaceMethod::N4SID)
        {
            M = L32 * L22_inv;
        }
        else // CVA
        {
            Eigen::VectorXd noise_var = Eigen::VectorXd::Zero(p);
            for (int r = 0; r < i; ++r)
                for (int j = 0; j < p; ++j)
                    noise_var(j) += L33.row(r * p + j).squaredNorm();
            noise_var /= static_cast<double>(i);

            const double floor_val = 1e-12 * std::max(noise_var.maxCoeff(), 1e-300);
            noise_var = noise_var.cwiseMax(floor_val);
            const Eigen::VectorXd sigma = noise_var.cwiseSqrt();

            cva_w1.resize(r_yf);
            for (int r = 0; r < i; ++r)
                cva_w1.segment(r * p, p) = sigma.cwiseInverse();

            M = (cva_w1.asDiagonal() * L32) * L22_inv;
        }
    }

    Eigen::JacobiSVD<Eigen::MatrixXd> svd(M, Eigen::ComputeThinU | Eigen::ComputeThinV);
    res.singularValues = svd.singularValues();

    if (svd_tol > 0.0)
    {
        int valid_rank = 0;
        for (int k = 0; k < svd.singularValues().size(); ++k)
        {
            if (svd.singularValues()(k) > svd_tol)
                valid_rank++;
        }
        if (n_order > valid_rank)
            n_order = std::max(1, valid_rank); // truncate n_order if it exceeds the number of SVs above tolerance
    }

    if (n_order > svd.singularValues().size())
    {
        res.message = "n_order exceeds rank of L32. Reduce n_order.";
        return res;
    }

    // Gamma: (i*p * n)
    const Eigen::VectorXd S_sqrt = svd.singularValues().head(n_order).cwiseSqrt();
    Eigen::MatrixXd Gamma = svd.matrixU().leftCols(n_order) * S_sqrt.asDiagonal();
    if (method == SubspaceMethod::CVA)
        Gamma = cva_w1.cwiseInverse().asDiagonal() * Gamma; // undo per-channel left weighting

    // ------------------------------------------------------------------
    // Step 4: extract C and A from shift invariance of Gamma
    //   C     = Gamma[:p, :]            (p * n)
    //   A approx = Gamma_up^T * Gamma_down      (n * n, least squares)
    //   Gamma_up   = Gamma[:(i-1)*p, :]
    //   Gamma_down = Gamma[p:, :]
    // ------------------------------------------------------------------
    const Eigen::MatrixXd C = Gamma.topRows(p);

    const Eigen::MatrixXd Gamma_up   = Gamma.topRows((i - 1) * p);
    const Eigen::MatrixXd Gamma_down = Gamma.bottomRows((i - 1) * p);

    // A = Gamma_up^T * Gamma_down  (n * n)
    const Eigen::MatrixXd A =
        Gamma_up.colPivHouseholderQr().solve(Gamma_down);

    // ------------------------------------------------------------------
    // Step 5: least-squares regression for B and D.
    //
    // Reconstruct approximate state sequence X_hat (n * s) from the
    // extended observability matrix Gamma and the future output block Yf:
    //   Gamma * X_hat approx= Yf   =>   X_hat = Gamma^+ * Yf
    //
    // This uses the shift-invariance of Gamma (its rows are C, CA, CA^2, ...)
    // to invert the observability map. The approximation is exact in the
    // noise-free case; in practice it inherits the SVD truncation error from Step 3.
    //
    // Given X_hat, solve two separate LS problems:
    //   y[k] = C*x[k] + D*u[k]   =>  (y[k] - C*x[k]) = D*u[k]   -> solve for D
    //   x[k+1] = A*x[k] + B*u[k] =>  (x[k+1] - A*x[k]) = B*u[k] -> solve for B
    //
    // The U column index i+k aligns with the future-block start at position i in the
    // original data, so the regression uses the same time index as X_hat.
    // ------------------------------------------------------------------
    const Eigen::MatrixXd X_hat = Gamma.colPivHouseholderQr().solve(Yf); // n * s

    // Build regression: stack y[k] = C*x[k] + D*u[k] over k=0..s-2
    // (use s-1 columns so x[k+1] exists)
    const int T = s - 1;
    Eigen::MatrixXd Phi_BD(T, m);      // input regressors (T * m)
    Eigen::MatrixXd Lhs_D(p, T);      // y[k] - C*x[k]   (p * T)
    Eigen::MatrixXd Lhs_B(n_order, T); // x[k+1] - A*x[k] (n * T)

    for (int k = 0; k < T; ++k)
    {
        // Use the column of U aligned with the future block start
        const Eigen::VectorXd u_k = U.col(i + k);
        const Eigen::VectorXd x_k   = X_hat.col(k);
        const Eigen::VectorXd x_k1  = X_hat.col(k + 1);
        const Eigen::VectorXd y_k   = Y.col(i + k);

        Phi_BD.row(k)  = u_k.transpose();
        Lhs_D.col(k)   = y_k   - C * x_k;
        Lhs_B.col(k)   = x_k1  - A * x_k;
    }

    // Solve D: (p * m) = Lhs_D * Phi_BD^T
    const Eigen::MatrixXd D =
        (Phi_BD.colPivHouseholderQr().solve(Lhs_D.transpose())).transpose();

    // Solve B: (n * m) = Lhs_B * Phi_BD^T
    const Eigen::MatrixXd B =
        (Phi_BD.colPivHouseholderQr().solve(Lhs_B.transpose())).transpose();

    // ------------------------------------------------------------------
    // Step 6: Stochastic realisation - estimate Kalman gain K and
    //         innovation covariance Lambda from the residuals.
    //
    //   Innovation:        epsilon[k]  = y[k] - C x^[k] - D u[k]          (p * T)
    //   State residual:    eta[k]  = x^[k+1] - A x^[k] - B u[k]        (n * T)
    //
    //   Kalman gain (LS):  K = eta * epsilon^^T  such that  eta approx = K epsilon
    //                      K = (Sigma eta epsilon') (Sigma epsilon epsilon')^{-1}
    //
    //   Innovation cov:    Lambda = (1/T) Sigma epsilon[k] epsilon[k]'
    //
    // K can be passed directly to KalmanFilter / DiscreteLQG to eliminate
    // manual Q/R tuning after identification.
    // ------------------------------------------------------------------
    {
        Eigen::MatrixXd eps(p, T);          // innovations
        Eigen::MatrixXd eta(n_order, T);    // state residuals

        for (int k = 0; k < T; ++k)
        {
            const Eigen::VectorXd u_k  = U.col(i + k);
            const Eigen::VectorXd x_k  = X_hat.col(k);
            const Eigen::VectorXd x_k1 = X_hat.col(k + 1);
            const Eigen::VectorXd y_k  = Y.col(i + k);

            eps.col(k) = y_k  - C * x_k  - D * u_k;
            eta.col(k) = x_k1 - A * x_k  - B * u_k;
        }

        // Lambda = (1/T) epsilon epsilon'
        const Eigen::MatrixXd innov_cov = (eps * eps.transpose()) / static_cast<double>(T);

        // K = (eta epsilon') (epsilon epsilon')^{-1} = (eta epsilon') Lambda^{-1} / T  - but Lambda already divided by T,
        // so K = (1/T) eta epsilon' * (Lambda)^{-1}.  Use LDLT to solve (epsilon epsilon')^{-1}.
        const Eigen::MatrixXd ee = eps * eps.transpose();       // p * p
        const Eigen::MatrixXd ne = eta * eps.transpose();       // n * p
        const Eigen::MatrixXd K_est = ee.ldlt().solve(ne.transpose()).transpose(); // n * p

        res.kalmanGain = K_est;
        res.innovCov   = innov_cov;
    }

    // ------------------------------------------------------------------
    // Pack result
    // ------------------------------------------------------------------
    res.model   = std::make_optional<StateSpace>(A, B, C, D, Ts);
    res.success = true;
    return res;
}

SubspaceIDResult n4sid(const Eigen::MatrixXd &Y,
                       const Eigen::MatrixXd &U,
                       int n_order,
                       int i_horizon,
                       double Ts,
                       double svd_tol)
{
    return subspaceID(Y, U, n_order, i_horizon, Ts, SubspaceMethod::MOESP, svd_tol);
}

// ---------------------------------------------------------------------------
// suggestOrder
// ---------------------------------------------------------------------------
int suggestOrder(const Eigen::VectorXd &sv, double threshold, int maxOrder)
{
    const int n = (maxOrder > 0)
                  ? std::min(static_cast<int>(sv.size()), maxOrder + 1)
                  : static_cast<int>(sv.size());

    if (n <= 1)
        return 1;

    // Elbow: find i* = argmax  sv(i) / sv(i+1)
    int    bestI    = 0;
    double bestRatio = 0.0;
    for (int i = 0; i < n - 1; ++i)
    {
        if (sv(i + 1) < 1e-14)
        {
            bestI = i; // everything beyond is numerical zero
            break;
        }
        const double ratio = sv(i) / sv(i + 1);
        if (ratio > bestRatio)
        {
            bestRatio = ratio;
            bestI     = i;
        }
    }
    int order = bestI + 1; // keep sv[0..bestI]

    // Threshold guard: cap at first index where sv(i)/sv(0) < threshold
    if (threshold > 0.0 && sv(0) > 1e-14)
    {
        for (int i = 0; i < n; ++i)
        {
            if (sv(i) / sv(0) < threshold)
            {
                order = std::min(order, i);
                break;
            }
        }
    }

    return std::max(1, order);
}

} // namespace ctrl
