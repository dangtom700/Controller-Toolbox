#pragma once
/**
 * @file GaussianProcessModels.h
 * @brief Gaussian-process learning for control: GaussianProcess (SE-kernel regression,
 *        Cholesky inference, fixed-budget online data), GPResidualModel (learns the model-plant
 *        mismatch as a GP and returns a corrected prediction with its variance) and GPMPC
 *        (NonlinearMPC whose input bounds are tightened by the GP's predicted uncertainty).
 *
 * One family file (2026-12-18 LEAN-2; absorbs GaussianProcess.h, GPResidualModel.h and
 * GPMPC.h). Each class keeps its own documentation block below.
 */
#include "ControllerRegistry.h"
#include "NonlinearMPC.h"
#include <Eigen/Dense>
#include <deque>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace ctrl {

// =============================================================================================
// GaussianProcess
// =============================================================================================

/**
 * @brief Gaussian Process Regression (GPR) with squared-exponential kernel.
 *
 * Rasmussen & Williams, *Gaussian Processes for Machine Learning*, MIT Press 2006.
 *
 * Exact inference via Cholesky factorisation.  Supports a **fixed-budget** mode
 * that evicts the oldest training point when the budget N_max is reached, keeping
 * memory and computation bounded for online use.
 *
 * **Kernel:**
 * @code
 *   k(x, x') = sigma_f^2 . exp(-||x - x'||^2 / (2 . ℓ^2)) + sigma_n^2 . delta(x, x')
 * @endcode
 *
 * **Usage:**
 * @code
 *   ctrl::GaussianProcess::Params p;
 *   p.length_scale = 1.0; p.signal_var = 1.0; p.noise_var = 0.01;
 *   p.n_max = 100;   // fixed budget
 *   ctrl::GaussianProcess gp(1, p);   // 1-D input
 *
 *   gp.addPoint(x, y);   // add training data one at a time
 *   gp.fit();             // factorize covariance matrix
 *
 *   auto [mu, var] = gp.predict(x_test);
 * @endcode
 *
 * @note For use as an MPC plant model, wrap in a `StateFunc` that returns
 *       the GP mean prediction, and use the variance for constraint tightening.
 */
class GaussianProcess {
public:
    struct Params {
        double length_scale = 1.0;    ///< RBF length scale ℓ
        double signal_var   = 1.0;    ///< Signal variance sigma_f^2
        double noise_var    = 1e-4;   ///< Observation noise variance sigma_n^2
        int    n_max        = 200;    ///< Fixed budget (oldest points evicted; <=0 = unlimited)
    };

    struct Prediction {
        double mean;        ///< Posterior mean mu*(x)
        double variance;    ///< Posterior variance sigma^2*(x)  (>= 0)
    };

    /**
     * @brief Construct GP with given input dimension and parameters.
     * @param x_dim Input dimension (e.g., 1 for SISO plant).
     * @param p     Kernel and budget parameters (length-scale, noise variance, max points).
     */
    GaussianProcess(int x_dim, const Params& p);

    /**
     * @brief Add a training point (x, y) to the dataset.
     * If n_max > 0 and the budget is reached, the oldest point is removed.
     */
    void addPoint(const Eigen::VectorXd& x, double y);

    /**
     * @brief (Re-)compute the Cholesky factorisation of the training covariance.
     * Must be called after adding new data points and before calling predict().
     */
    void fit();

    /**
     * @brief Predict the posterior distribution at x_test.
     * @throws std::runtime_error if fit() has not been called yet.
     */
    Prediction predict(const Eigen::VectorXd& x_test) const;

    /** @brief Number of training points currently stored. */
    int  size()    const noexcept { return static_cast<int>(X_.size()); }
    bool isFitted() const noexcept { return fitted_; }

    /** @brief Input feature dimension this GP was constructed with. */
    int  xDim()     const noexcept { return x_dim_; }

    void reset();

private:
    int    x_dim_;
    Params p_;
    bool   fitted_ = false;

    // Training data stored as deques for O(1) push_back and pop_front (fixed-budget eviction)
    std::deque<Eigen::VectorXd>  X_;   // inputs
    std::deque<double>           Y_;   // outputs

    // LDLT factorisation of training covariance K + sigma_n^2 I  (rebuilt in fit())
    Eigen::LDLT<Eigen::MatrixXd> K_ldlt_;
    Eigen::VectorXd              alpha_;   // K^{-1} y

    double kernel(const Eigen::VectorXd& a, const Eigen::VectorXd& b) const;
};

// =============================================================================================
// GPResidualModel
// =============================================================================================

/**
 * @brief GP Residual Model - learn model-plant mismatch for risk-aware MPC (E3).
 *
 * Fits a Gaussian Process to the residuals epsilon_k = y_true_k - y_model_k,
 * where y_model is the prediction from a known (but imperfect) physical model.
 *
 * At prediction time:
 *   total = model_pred + GP_mean(x_feat)   -- bias-corrected output
 *   var   = GP_variance(x_feat)            -- uncertainty for constraint tightening
 *
 * Risk-aware MPC usage: tighten state constraints by sigma_k = sqrt(var_k),
 * so the controller keeps a safety margin when far from training data.
 *
 * @par Typical workflow
 * @code
 *   ctrl::GPResidualModel::Params p;
 *   p.gp.length_scale = 0.5;
 *   p.gp.signal_var   = 0.1;
 *   p.gp.noise_var    = 0.01;
 *   p.gp.n_max        = 200;
 *   ctrl::GPResidualModel grm(1, p);           // 1-D feature
 *
 *   // Option A: accumulate points online, then fit once
 *   grm.addResidualPoint(x_feat, y_true, model_output);
 *   grm.fit();
 *
 *   // Option B: batch fit from trajectory + model function
 *   grm.residualFit(X_feat, Y_true_vec,
 *                   [&](const auto& xf) { return linear_model(xf); });
 *
 *   // Prediction with uncertainty
 *   auto pred = grm.predictWithUncertainty(x_feat, model_output);
 *   // pred.mean_total = corrected estimate
 *   // pred.variance   = posterior GP variance (use sqrt for 1-sigma bound)
 * @endcode
 *
 * @see GaussianProcess for the underlying SE-kernel GP.
 */
class GPResidualModel {
public:
    /** @brief Physical model function: y_model = f(x_feat). */
    using ModelFn = std::function<double(const Eigen::VectorXd&)>;

    struct Params {
        GaussianProcess::Params gp;    ///< SE-kernel GP hyperparameters
    };

    struct Prediction {
        double mean_total;   ///< model_pred + GP correction mean  (corrected estimate)
        double gp_mean;      ///< GP correction mean only           (learned residual)
        double variance;     ///< GP posterior variance (>= 0)      (uncertainty measure)
    };

    /**
     * @brief Construct residual model.
     * @param x_dim  Dimension of the feature vector passed to the GP.
     * @param par    Parameters (GP hyperparameters).
     */
    GPResidualModel(int x_dim, const Params& par);

    /**
     * @brief Add one residual sample online.
     * Computes residual = y_true - y_model and appends to GP dataset.
     * Call fit() after accumulating sufficient points.
     * @param x_feat   Feature vector (x_dim x 1).
     * @param y_true   True plant output at this feature.
     * @param y_model  Physical model prediction at this feature.
     */
    void addResidualPoint(const Eigen::VectorXd& x_feat,
                           double y_true,
                           double y_model);

    /**
     * @brief Batch: compute residuals via model_fn, reset GP, and fit in one call.
     * @param X_feat    Feature matrix (x_dim x N); column k = feature[k].
     * @param Y_true    True outputs (N x 1).
     * @param model_fn  Physical model: f(x_feat) -> scalar prediction.
     */
    void residualFit(const Eigen::MatrixXd& X_feat,
                     const Eigen::VectorXd& Y_true,
                     ModelFn                model_fn);

    /** @brief (Re-)fit the GP Cholesky factorisation on all accumulated data. */
    void fit();

    /**
     * @brief Predict total output and uncertainty at x_feat.
     *
     * If not fitted yet, returns {model_pred, 0.0, 0.0} (no correction, zero variance).
     *
     * @param x_feat     Feature vector (x_dim x 1).
     * @param model_pred Physical model prediction at x_feat.
     * @return           Prediction struct with mean_total, gp_mean, variance.
     */
    Prediction predictWithUncertainty(const Eigen::VectorXd& x_feat,
                                       double model_pred) const;

    /** @brief Access underlying GP (read-only). */
    const GaussianProcess& gp()     const { return gp_; }

    /** @brief Number of residual data points stored. */
    int size()                      const { return gp_.size(); }

    /** @brief True if fit() has been called with at least one data point. */
    bool isFitted()                 const { return gp_.isFitted(); }

    /** @brief Input feature dimension of the underlying GP. */
    int xDim()                      const { return gp_.xDim(); }

    /** @brief Clear all stored data and reset the GP. */
    void reset();

private:
    GaussianProcess gp_;
    Params          par_;
};

// =============================================================================================
// GPMPC
// =============================================================================================

/**
 * @brief GP-uncertainty-aware tightening of NonlinearMPC's input bounds (Phase 3 ML3).
 *
 * Scoped-down from the textbook "tighten output/state constraints by GP variance" GP-MPC:
 * NonlinearMPC has no output/state constraints at all (only input box bounds), and its QP
 * solver only handles box constraints. GPMPC instead tightens the INPUT box bounds per
 * predicted step, mirroring TubeMPC's existing input-tightening precedent but made
 * time-varying across the horizon (driven by GP variance) instead of TubeMPC's static
 * disturbance-derived radius.
 *
 * @see NonlinearMPC for the base RTI-MPC this inherits.
 * @see GPResidualModel for the GP residual/uncertainty model consumed here.
 * @see archive/docs/superpowers/specs/2026-06-25-gp-mpc-design.md
 */

/**
 * @brief Parameters for @ref GPMPC.
 */
struct GPMPCParams
{
    NMPCParams nmpc;                     ///< Base NonlinearMPC params (horizons, weights, bounds).
    double uncertainty_inflation = 2.0;  ///< Tightening = inflation * sqrt(GP variance).
};

/**
 * @brief NonlinearMPC variant that tightens input bounds per step by GP-predicted variance.
 */
class GPMPC : public NonlinearMPC
{
public:
    /**
     * @brief Construct GPMPC with full-state output (C = I).
     * @param params Horizon/cost/bound params plus uncertainty_inflation.
     * @param f_d    Discrete-time dynamics x[k+1] = f(x[k], u[k]).
     * @param gp     Shared GP residual model; its xDim() must equal
     *               params.nmpc.n_states + params.nmpc.n_inputs.
     * @throws std::invalid_argument If gp is null or gp->xDim() doesn't match n_states + n_inputs.
     */
    GPMPC(const GPMPCParams &params, NonlinearMPC::DiscreteDynamics f_d,
          std::shared_ptr<GPResidualModel> gp);

    std::string name() const override { return "GPMPC"; }

    /**
     * @brief Per-step shrink amount applied to lb_qp_/ub_qp_ on the most recent compute()
     *        (length Nu*m, one block per held control step). Zero everywhere if the GP
     *        is unfitted. Mirrors TubeMPC's tightenedUMin()/tightenedUMax() convention.
     */
    const Eigen::VectorXd &lastTightening() const { return shrink_; }

protected:
    void tightenStepBounds() override;

private:
    GPMPCParams gp_params_;
    std::shared_ptr<GPResidualModel> gp_;
    Eigen::VectorXd shrink_;
};

} // namespace ctrl

CTRL_REGISTER_FEATURE(gp_residual_model)
CTRL_REGISTER_FEATURE(gp_mpc)
