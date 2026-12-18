#pragma once
/**
 * @file NonlinearKalmanFilters.h
 * @brief Nonlinear state estimation: ExtendedKalmanFilter (linearised with analytical or
 *        numerical Jacobians, optional DAE algebraic-state projection) and
 *        UnscentedKalmanFilter (sigma-point unscented transform, no Jacobians).
 *
 * Built only with CTRL_ENABLE_ADVANCED_KALMAN (CTRL_HAS_ADVANCED_KALMAN); this file is that
 * feature's boundary. One family file (2026-12-18 LEAN-2; absorbs ExtendedKalmanFilter.h and
 * UnscentedKalmanFilter.h). Each class keeps its own documentation block below.
 */
#include <Eigen/Dense>
#include <functional>
#include <stdexcept>

namespace ctrl {

// =============================================================================================
// ExtendedKalmanFilter
// =============================================================================================

/**
 * @brief Discrete-time Extended Kalman Filter (EKF) for nonlinear systems.
 *
 * Handles nonlinear process and measurement models with **additive** Gaussian noise:
 * @code
 *   x[k+1] = f(x[k], u[k]) + w[k],   w ~ N(0, Q_noise)
 *   y[k]   = h(x[k], u[k]) + v[k],   v ~ N(0, R_noise)
 * @endcode
 *
 * @par Noise model assumption
 * Process and measurement noise are **additive** as shown above. For multiplicative or
 * state-dependent noise (e.g., gyroscope scale-factor noise, Poisson photon counts),
 * the EKF must be reformulated with augmented state and noise channels - that form is
 * **not** implemented here.
 *
 * The EKF linearises around the current estimate at each step:
 * @code
 *   F[k] = df/dx |_(x^[k|k], u[k])     - state Jacobian (n*n)
 *   H[k] = dh/dx |_(x^[k+1|k], u[k])   - observation Jacobian (p*n)
 * @endcode
 *
 * **Predict:**
 * @code
 *   x^[k+1|k]  = f(x^[k|k], u[k])
 *   P[k+1|k]   = F[k].P[k|k].F[k]ᵀ + Q
 * @endcode
 *
 * **Update (Joseph form):**
 * @code
 *   S            = H[k].P[k+1|k].H[k]ᵀ + R
 *   K            = P[k+1|k].H[k]ᵀ.S^-^1
 *   x^[k+1|k+1] = x^[k+1|k] + K.(y - h(x^[k+1|k], u[k]))
 *   P[k+1|k+1]  = (I - K.H).P.(I - K.H)ᵀ + K.R.Kᵀ
 * @endcode
 *
 * Jacobians may be analytical (preferred) or computed numerically via numericalJacobian().
 *
 * @see Jazwinski, "Stochastic Processes and Filtering Theory" (1970).
 * @see Bar-Shalom et al., "Estimation with Applications to Tracking" (2001).
 */

/** @brief Function type for the nonlinear process model: x[k+1] = f(x[k], u[k]). */
using StateFunc  = std::function<Eigen::VectorXd(const Eigen::VectorXd &x,
                                                  const Eigen::VectorXd &u)>;

/** @brief Function type for the nonlinear measurement model: y[k] = h(x[k], u[k]). */
using MeasFunc   = std::function<Eigen::VectorXd(const Eigen::VectorXd &x,
                                                  const Eigen::VectorXd &u)>;

/** @brief Function type for a Jacobian: returns an (n*n) or (p*n) matrix given (x, u). */
using JacobianFn = std::function<Eigen::MatrixXd(const Eigen::VectorXd &x,
                                                  const Eigen::VectorXd &u)>;

/**
 * @brief Discrete-time Extended Kalman Filter.
 */
class ExtendedKalmanFilter
{
public:
    /**
     * @brief Construct the EKF with nonlinear models and noise statistics.
     * @param n       State dimension.
     * @param p       Measurement dimension.
     * @param f       Process function x[k+1] = f(x[k], u[k]).
     * @param h       Measurement function y[k] = h(x[k], u[k]).
     * @param Fjac    Jacobian df/dx (n * n), evaluated at (x^, u).
     * @param Hjac    Jacobian dh/dx (p * n), evaluated at (x^_pred, u).
     * @param Q_noise Process noise covariance (n * n, positive semi-definite).
     * @param R_noise Measurement noise covariance (p * p, positive definite).
     * @param Ts      Sample time [s].
     * @param P0      Initial error covariance (n * n). Defaults to identity when empty.
     */
    ExtendedKalmanFilter(int n, int p,
                         StateFunc f, MeasFunc h,
                         JacobianFn Fjac, JacobianFn Hjac,
                         const Eigen::MatrixXd &Q_noise,
                         const Eigen::MatrixXd &R_noise,
                         double Ts,
                         const Eigen::MatrixXd &P0 = Eigen::MatrixXd());

    /**
     * @brief Prediction step - propagate state through f and inflate covariance with F.
     * @param u Control input u[k] applied at the current sample.
     */
    void predict(const Eigen::VectorXd &u);

    /**
     * @brief Update step - incorporate measurement y[k].
     * @param y Current measurement y[k].
     * @param u Control input u[k] (used in innovation h(x^, u)).
     */
    void update(const Eigen::VectorXd &y, const Eigen::VectorXd &u);

    /**
     * @brief Combined predict + update - most common usage.
     * @param y      Measurement y[k].
     * @param u_prev Control input u[k-1] applied at the previous sample.
     */
    void step(const Eigen::VectorXd &y, const Eigen::VectorXd &u_prev);

    /** @brief Reset state estimate to zero and covariance to P0 (or identity). */
    void reset();

    /**
     * @brief Inject an initial state estimate.
     * @param x0 Initial state vector (n * 1).
     */
    void setState(const Eigen::VectorXd &x0) { x_hat_ = x0; }

    /** @brief Current state estimate x^[k|k] (n * 1). */
    const Eigen::VectorXd &state()      const { return x_hat_; }

    /** @brief Current error covariance P[k|k] (n * n). */
    const Eigen::MatrixXd &covariance() const { return P_; }

    /** @brief Sample time Ts [s]. */
    double sampleTime()                 const { return Ts_; }

    /**
     * @brief Attach a DAE algebraic constraint for post-update algebraic projection (P3).
     *
     * After every @c update() / @c step() call, the algebraic block x2 = x_hat[n_diff:]
     * is re-solved from @p g_alg(x1, x2, u) = 0 via Newton-Raphson, keeping the estimate
     * on the constraint manifold despite measurement noise.
     * The error covariance is projected accordingly: P <- J_proj . P . J_proj^T where
     * J_proj = [[I_{n_diff}, 0]; [-G2^{-1}.G1, 0_{n_alg}]].
     *
     * @param g_alg    Algebraic constraint: 0 = g(x1, x2, u) with signature
     *                 @c VectorXd(const VectorXd& x1, const VectorXd& x2, double u).
     * @param n_diff   Number of differential states (x1 dimension in the full state).
     * @param n_alg    Number of algebraic states (x2 dimension = state_size - n_diff).
     * @param newton_tol Newton convergence tolerance (default 1e-9).
     * @throws std::invalid_argument if n_diff + n_alg != n_states.
     */
    void setAlgebraicConstraint(
        std::function<Eigen::VectorXd(const Eigen::VectorXd &,
                                      const Eigen::VectorXd &,
                                      double)> g_alg,
        int n_diff, int n_alg,
        double newton_tol = 1e-9);

    /** @brief True if an algebraic constraint has been attached via setAlgebraicConstraint(). */
    bool hasAlgebraicConstraint() const { return alg_set_; }

    /**
     * @brief Central-difference numerical Jacobian with state-scaled step size.
     *
     * Per-element step: h_i = eps_scale . max(|x_i|, 1). This avoids near-zero absolute
     * steps for small-magnitude states and cancellation errors for large-magnitude states.
     * For heterogeneous state vectors (e.g., [position_m, velocity_m/s, angle_rad]) the
     * fixed-epsilon approach degrades significantly; this formulation is robust across scales.
     *
     * Use when analytical Jacobians are unavailable or too complex to maintain.
     * Bind u as a constant to obtain df/dx or dh/dx:
     * @code
     *   auto Fjac = [&](const Eigen::VectorXd& x, const Eigen::VectorXd& u) {
     *       return ExtendedKalmanFilter::numericalJacobian(
     *           [&](const Eigen::VectorXd& xx){ return f(xx, u); }, x);
     *   };
     * @endcode
     *
     * @param func      Scalar-to-vector function to differentiate.
     * @param x         Point at which to evaluate the Jacobian.
     * @param eps_scale Relative step scale (default 1e-4; absolute floor is eps_scale itself
     *                  when |x_i| < 1). Equivalent to the old fixed-eps when all |x_i| approx = 1.
     * @return Jacobian matrix (output_dim * input_dim).
     */
    static Eigen::MatrixXd numericalJacobian(
        const std::function<Eigen::VectorXd(const Eigen::VectorXd &)> &func,
        const Eigen::VectorXd &x,
        double eps_scale = 1e-4);

private:
    int n_states_, n_outputs_;
    StateFunc  f_;
    MeasFunc   h_;
    JacobianFn Fjac_, Hjac_;
    Eigen::MatrixXd Q_, R_;
    Eigen::VectorXd x_hat_; ///< State estimate x^[k|k].
    Eigen::MatrixXd P_;     ///< Error covariance P[k|k].
    double Ts_;

    // P3: DAE algebraic projection (optional, activated by setAlgebraicConstraint)
    using AlgConstraintFn = std::function<Eigen::VectorXd(const Eigen::VectorXd &,
                                                           const Eigen::VectorXd &,
                                                           double)>;
    AlgConstraintFn alg_g_;           ///< Algebraic constraint g(x1, x2, u) = 0.
    int    n_diff_alg_ = 0;           ///< Number of differential states for projection.
    int    n_alg_      = 0;           ///< Number of algebraic states for projection.
    double alg_tol_    = 1e-9;        ///< Newton convergence tolerance.
    bool   alg_set_    = false;       ///< True when constraint is active.
    bool   dae_projection_failed_ = false; ///< Set when G2 LDLT factorisation fails; P_ left unchanged.

    void projectAlgebraicStates(const Eigen::VectorXd &u);
};

// =============================================================================================
// UnscentedKalmanFilter
// =============================================================================================

/**
 * @brief Discrete-time Unscented Kalman Filter (UKF) for nonlinear systems.
 *
 * Handles nonlinear process and measurement models **without Jacobians**:
 * @code
 *   x[k+1] = f(x[k], u[k]) + w[k],   w ~ N(0, Q_noise)
 *   y[k]   = h(x[k], u[k]) + v[k],   v ~ N(0, R_noise)
 * @endcode
 *
 * @par Noise model assumption
 * Process and measurement noise are **additive** as shown above. For multiplicative or
 * state-dependent noise, augment the state vector with the noise channels and propagate
 * augmented sigma points - that form is **not** implemented here.
 *
 * The Unscented Transform propagates 2n+1 deterministically chosen sigma points through
 * the exact nonlinear functions, capturing mean and covariance to **third order** (vs.
 * EKF's first-order linearisation). No Jacobians are required.
 *
 * **Sigma points (scaled UT, Wan & Van der Merwe 2000):**
 * @code
 *   X_0     = x^
 *   X_i     = x^ + (\sqrt((n+lambda).P))_i       i = 1...n
 *   X_{n+i} = x^ - (\sqrt((n+lambda).P))_i       i = 1...n
 *   lambda = alpha^2.(n + κ) - n
 * @endcode
 *
 * **Weights:**
 * @code
 *   Wm0 = lambda/(n+lambda),           Wc0 = lambda/(n+lambda) + (1 - alpha^2 + beta)
 *   Wm_i = Wc_i = 1/(2(n+lambda))   i = 1...2n
 * @endcode
 *
 * **Recommended tuning:** alpha = 1e-3, beta = 2 (Gaussian prior), κ = 0.
 *
 * @par Alpha sensitivity for large state dimensions
 * For n >= 4, alpha = 1e-3 causes Wc0 to become large and negative, amplifying numerical noise.
 * Increase alpha toward 0.1-1.0 for larger state spaces. Setting alpha = \sqrt((κ + n) / n) gives Wc0 = 0.
 * The eigenvalue floor in update() is a backstop, not a substitute for a well-tuned alpha.
 *
 * @see Wan & Van der Merwe, "The UKF for Nonlinear Estimation", Proc. IEEE ASSPCC (2000).
 * @see Julier & Uhlmann, "A New Extension of the Kalman Filter" (1997).
 */

/**
 * @brief Discrete-time Unscented Kalman Filter.
 */
class UnscentedKalmanFilter
{
public:
    /**
     * @brief Construct the UKF with nonlinear models, noise statistics, and UT parameters.
     * @param n       State dimension.
     * @param p       Measurement dimension.
     * @param f       Process function x[k+1] = f(x[k], u[k]).
     * @param h       Measurement function y[k] = h(x[k], u[k]).
     * @param Q_noise Process noise covariance (n * n, positive semi-definite).
     * @param R_noise Measurement noise covariance (p * p, positive definite).
     * @param Ts      Sample time [s].
     * @param P0      Initial error covariance (n * n). Defaults to identity when empty.
     * @param alpha   Spread of sigma points around the mean (default 1e-3; increase to 0.1-1.0 for n >= 4).
     * @param beta    Prior distribution shape parameter (default 2.0 for Gaussian priors - encodes
     *                fourth-order kurtosis via Wc0 += 1 - alpha^2 + beta; set beta = 0 for unknown distributions).
     * @param kappa   Tertiary scaling parameter (default 0.0; use 3 - n to recover the minimum-variance
     *                unbiased estimator for Gaussian priors when n <= 3; negative lambda = alpha^2(n+κ)-n is
     *                permitted but can push sigma points outside the covariance ellipsoid).
     */
    UnscentedKalmanFilter(int n, int p,
                          std::function<Eigen::VectorXd(const Eigen::VectorXd &,
                                                        const Eigen::VectorXd &)> f,
                          std::function<Eigen::VectorXd(const Eigen::VectorXd &,
                                                        const Eigen::VectorXd &)> h,
                          const Eigen::MatrixXd &Q_noise,
                          const Eigen::MatrixXd &R_noise,
                          double Ts,
                          const Eigen::MatrixXd &P0 = Eigen::MatrixXd(),
                          double alpha = 1e-3,
                          double beta  = 2.0,
                          double kappa = 0.0);

    /**
     * @brief Prediction step - propagate sigma points through f and compute predicted mean/covariance.
     * @param u Control input u[k].
     */
    void predict(const Eigen::VectorXd &u);

    /**
     * @brief Update step - propagate predicted sigma points through h and compute Kalman gain.
     * @param y Measurement y[k].
     * @param u Control input u[k] (used in measurement function h).
     */
    void update(const Eigen::VectorXd &y, const Eigen::VectorXd &u);

    /**
     * @brief Combined predict + update - most common usage.
     * @param y      Measurement y[k].
     * @param u_prev Control input u[k-1] (predict step).
     */
    void step(const Eigen::VectorXd &y, const Eigen::VectorXd &u_prev);

    /** @brief Reset state estimate to zero and covariance to P0 (or identity). */
    void reset();

    /**
     * @brief Inject an initial state estimate.
     * @param x0 Initial state vector (n * 1).
     */
    void setState(const Eigen::VectorXd &x0) { x_hat_ = x0; }

    /** @brief Current state estimate x^[k|k] (n * 1). */
    const Eigen::VectorXd &state()      const { return x_hat_; }

    /** @brief Current error covariance P[k|k] (n * n). */
    const Eigen::MatrixXd &covariance() const { return P_; }

    /** @brief Sample time Ts [s]. */
    double sampleTime()                 const { return Ts_; }

private:
    /**
     * @brief Compute 2n+1 sigma points from the current state estimate and covariance.
     *
     * Writes into the pre-allocated mutable workspace @c sigma_pts_ws_ and returns a
     * const reference to it - no per-call heap allocation in steady state.
     *
     * @return Const reference to an n * (2n+1) matrix; each column is a sigma point.
     *         The reference is valid until the next call to sigmaPoints().
     */
    const Eigen::MatrixXd& sigmaPoints() const;

    int n_states_, n_outputs_;
    std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> f_, h_;
    Eigen::MatrixXd Q_, R_;
    Eigen::VectorXd x_hat_;
    Eigen::MatrixXd P_;
    double Ts_;

    mutable Eigen::MatrixXd sigma_pts_ws_; ///< Pre-allocated n * (2n+1) sigma-point workspace.

    double lambda_;          ///< UT scaling parameter lambda = alpha^2.(n+κ) - n.
    Eigen::VectorXd Wm_, Wc_; ///< Mean and covariance weights (2n+1), precomputed at construction.
};

} // namespace ctrl
