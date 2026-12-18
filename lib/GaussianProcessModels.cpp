#include "GaussianProcessModels.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ctrl {

// =============================================================================================
// GaussianProcess
// =============================================================================================

GaussianProcess::GaussianProcess(int x_dim, const Params& p)
    : x_dim_(x_dim), p_(p)
{
    if (x_dim_ <= 0)
        throw std::invalid_argument("GaussianProcess: x_dim must be positive");
}

double GaussianProcess::kernel(const Eigen::VectorXd& a,
                                 const Eigen::VectorXd& b) const
{
    double d2 = (a - b).squaredNorm();
    return p_.signal_var * std::exp(-d2 / (2.0 * p_.length_scale * p_.length_scale));
}

void GaussianProcess::addPoint(const Eigen::VectorXd& x, double y)
{
    if (p_.n_max > 0 && static_cast<int>(X_.size()) >= p_.n_max) {
        X_.pop_front();
        Y_.pop_front();
    }
    X_.push_back(x);
    Y_.push_back(y);
    fitted_ = false;   // must re-fit after adding data
}

void GaussianProcess::fit()
{
    const int N = size();
    if (N == 0) {
        fitted_ = false;   // no data: predict() will correctly throw or return prior
        return;
    }

    Eigen::MatrixXd K(N, N);
    for (int i = 0; i < N; ++i) {
        K(i, i) = kernel(X_[i], X_[i]) + p_.noise_var;
        for (int j = i + 1; j < N; ++j) {
            double kij = kernel(X_[i], X_[j]);
            K(i, j) = K(j, i) = kij;
        }
    }

    K_ldlt_.compute(K);
    if (K_ldlt_.info() != Eigen::Success)
        throw std::runtime_error("GaussianProcess::fit(): covariance not positive-definite");

    Eigen::VectorXd y_vec(N);
    for (int i = 0; i < N; ++i) y_vec(i) = Y_[i];
    alpha_ = K_ldlt_.solve(y_vec);
    fitted_ = true;
}

GaussianProcess::Prediction
GaussianProcess::predict(const Eigen::VectorXd& x_test) const
{
    if (!fitted_)
        throw std::runtime_error("GaussianProcess::predict(): call fit() first");

    const int N = size();
    if (N == 0)
        return {0.0, p_.signal_var};

    // k_star: covariance between test point and training data
    Eigen::VectorXd k_star(N);
    for (int i = 0; i < N; ++i)
        k_star(i) = kernel(x_test, X_[i]);

    double mean = k_star.dot(alpha_);

    // Posterior variance: k** - k_*' K^{-1} k_*
    Eigen::VectorXd v = K_ldlt_.solve(k_star);
    double var = kernel(x_test, x_test) - k_star.dot(v);
    var = std::max(var, 0.0);   // numerical safety

    return {mean, var};
}

void GaussianProcess::reset()
{
    X_.clear();
    Y_.clear();
    alpha_.resize(0);
    fitted_ = false;
}

// =============================================================================================
// GPResidualModel
// =============================================================================================

GPResidualModel::GPResidualModel(int x_dim, const Params& par)
    : gp_(x_dim, par.gp), par_(par)
{
}

void GPResidualModel::addResidualPoint(const Eigen::VectorXd& x_feat,
                                        double y_true,
                                        double y_model)
{
    gp_.addPoint(x_feat, y_true - y_model);
}

void GPResidualModel::residualFit(const Eigen::MatrixXd& X_feat,
                                   const Eigen::VectorXd& Y_true,
                                   ModelFn model_fn)
{
    const int N = static_cast<int>(X_feat.cols());
    if (N != static_cast<int>(Y_true.size()))
        throw std::invalid_argument(
            "GPResidualModel::residualFit: X_feat.cols() must equal Y_true.size()");

    gp_.reset();
    for (int k = 0; k < N; ++k)
        gp_.addPoint(X_feat.col(k), Y_true(k) - model_fn(X_feat.col(k)));
    gp_.fit();
}

void GPResidualModel::fit()
{
    gp_.fit();
}

GPResidualModel::Prediction
GPResidualModel::predictWithUncertainty(const Eigen::VectorXd& x_feat,
                                         double model_pred) const
{
    if (!gp_.isFitted())
        return {model_pred, 0.0, 0.0};

    const auto [mu, var] = gp_.predict(x_feat);
    return {model_pred + mu, mu, var};
}

void GPResidualModel::reset()
{
    gp_.reset();
}

// =============================================================================================
// GPMPC
// =============================================================================================

namespace
{
NonlinearMPC::DiscreteDynamics validateAndForward(const GPMPCParams &params,
                                                   NonlinearMPC::DiscreteDynamics f_d,
                                                   const std::shared_ptr<GPResidualModel> &gp)
{
    if (!gp)
        throw std::invalid_argument("GPMPC: gp must not be null.");
    const int expected = params.nmpc.n_states + params.nmpc.n_inputs;
    if (gp->xDim() != expected)
        throw std::invalid_argument(
            "GPMPC: gp->xDim() (" + std::to_string(gp->xDim()) +
            ") must equal n_states + n_inputs (" + std::to_string(expected) + ").");
    return f_d;
}
} // namespace

GPMPC::GPMPC(const GPMPCParams &params, NonlinearMPC::DiscreteDynamics f_d,
             std::shared_ptr<GPResidualModel> gp)
    : NonlinearMPC(params.nmpc, validateAndForward(params, f_d, gp)),
      gp_params_(params),
      gp_(std::move(gp))
{
    shrink_ = Eigen::VectorXd::Zero(params.nmpc.n_inputs * params.nmpc.Nu);
}

void GPMPC::tightenStepBounds()
{
    const int m  = static_cast<int>(U_warm_.rows());
    const int Nu = static_cast<int>(U_warm_.cols());

    for (int k = 0; k < Nu; ++k)
    {
        // Feature convention mirrors HybridMPC::addStateObservation/refitDataModel
        // exactly (lib/HybridMPC.cpp:26-27,71-72): feat << x, u.
        Eigen::VectorXd feat(x_traj_[k].size() + m);
        feat << x_traj_[k], U_warm_.col(k);

        const auto pred = gp_->predictWithUncertainty(feat, 0.0); // model_pred unused for variance
        const double shrink_k = gp_params_.uncertainty_inflation
                               * std::sqrt(std::max(pred.variance, 0.0));

        for (int j = 0; j < m; ++j)
        {
            const int idx = k * m + j;
            const double mid = 0.5 * (lb_qp_(idx) + ub_qp_(idx));
            lb_qp_(idx) = std::min(lb_qp_(idx) + shrink_k, mid);
            ub_qp_(idx) = std::max(ub_qp_(idx) - shrink_k, mid);
            shrink_(idx) = shrink_k;
        }
    }
}

} // namespace ctrl
