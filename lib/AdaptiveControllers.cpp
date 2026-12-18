#include "AdaptiveControllers.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ctrl {

// =============================================================================================
// MRACController
// =============================================================================================

MRACController::MRACController(const MRACParams &params, double Ts)
    : params_(params), Ts_(Ts), r_(0.0), e_m_(0.0)
{
    if (std::abs(params_.a_m) >= 1.0)
        throw std::invalid_argument("MRACController: |a_m| must be < 1 (stable reference model).");
    if (Ts_ <= 0.0)
        throw std::invalid_argument("MRACController: Ts must be positive.");
    if (params_.theta_max <= 0.0)
        throw std::invalid_argument("MRACController: theta_max must be positive.");
    if (params_.uMin >= params_.uMax)
        throw std::invalid_argument("MRACController: uMin must be < uMax.");

    // Default theta_r0 = b_m (nominal feedforward for unity-gain plant)
    theta_r_ = (params_.theta_r0 != 0.0) ? params_.theta_r0 : params_.b_m;
    theta_y_ = params_.theta_y0;
    y_m_     = 0.0;
}

double MRACController::compute(double y_plant)
{
    if (!std::isfinite(y_plant)) return u_prev_;
    // 1. Model tracking error: e_m[k] = y[k] - y_m[k]
    e_m_ = y_plant - y_m_;

    // 2. Control law: u[k] = theta_r * r + theta_y * y
    double u = theta_r_ * r_ + theta_y_ * y_plant;
    u = std::clamp(u, params_.uMin, params_.uMax);

    // 3. Lyapunov adaptation with sigma-modification (discrete gradient descent + damping)
    //    theta[k+1] = theta[k] - Ts * (gamma * e_m * phi + sigma * theta[k])
    theta_r_ -= Ts_ * (params_.gamma_r * e_m_ * r_        + params_.sigma * theta_r_);
    theta_y_ -= Ts_ * (params_.gamma_y * e_m_ * y_plant   + params_.sigma * theta_y_);

    // 4. Parameter projection: clamp ||theta||2 <= theta_max
    const double theta_norm = std::sqrt(theta_r_ * theta_r_ + theta_y_ * theta_y_);
    if (theta_norm > params_.theta_max)
    {
        const double scale = params_.theta_max / theta_norm;
        theta_r_ *= scale;
        theta_y_ *= scale;
    }

    // 5. Advance reference model: y_m[k+1] = a_m * y_m[k] + b_m * r[k]
    y_m_ = params_.a_m * y_m_ + params_.b_m * r_;

    u_prev_ = u;
    return u;
}

void MRACController::reset()
{
    theta_r_ = (params_.theta_r0 != 0.0) ? params_.theta_r0 : params_.b_m;
    theta_y_ = params_.theta_y0;
    y_m_     = 0.0;
    r_       = 0.0;
    e_m_     = 0.0;
    u_prev_  = 0.0;
}

void MRACController::setParams(const MRACParams &p)
{
    params_  = p;
    theta_r_ = (p.theta_r0 != 0.0) ? p.theta_r0 : p.b_m;
    theta_y_ = p.theta_y0;
}

// =============================================================================================
// L1AdaptiveController
// =============================================================================================

L1AdaptiveController::L1AdaptiveController(const Params& p, double Ts)
    : p_(p), Ts_(Ts)
{
    if (std::abs(p_.a_m) >= 1.0)
        throw std::invalid_argument("L1AdaptiveController: |a_m| must be < 1");
    if (p_.b_m == 0.0)
        throw std::invalid_argument("L1AdaptiveController: b_m must be non-zero");
    if (p_.Gamma <= 0.0)
        throw std::invalid_argument("L1AdaptiveController: Gamma must be positive");
    if (p_.omega_c <= 0.0)
        throw std::invalid_argument("L1AdaptiveController: omega_c must be positive");

    // Discrete Lyapunov: a_m^2 * P - P + Q = 0  =>  P = Q / (1 - a_m^2)
    P_ = p_.Q_lyap / (1.0 - p_.a_m * p_.a_m);

    // Low-pass filter: first-order IIR, C(z) = (1-a_lp)/(z - a_lp)
    a_lp_ = std::exp(-p_.omega_c * Ts_);
    b_lp_ = 1.0 - a_lp_;
}

double L1AdaptiveController::compute(double y_plant)
{
    if (!std::isfinite(y_plant)) return v_lp_;  // hold last LP-filter output
    // Step 1: prediction error
    pred_err_         = x_hat_ - y_plant;

    // Step 2: adaptation law (gradient descent on Lyapunov function)
    // sigma^[k+1] = sigma^[k] - Gamma.Ts.(ẽ[k] . b_m . P)
    sigma_hat_        -= p_.Gamma * Ts_ * (pred_err_ * p_.b_m * P_);
    sigma_hat_         = std::clamp(sigma_hat_, -p_.sigma_max, p_.sigma_max);

    // Step 3: desired input to the LP filter  eta = -sigma^
    //         full signal = k_g*r + eta
    const double eta     = -sigma_hat_;
    const double signal  = p_.k_g * r_ + eta;

    // Step 4: LP filter  v[k+1] = a_lp * v[k] + b_lp * signal
    v_lp_   = a_lp_ * v_lp_ + b_lp_ * signal;
    double u = std::clamp(v_lp_, p_.uMin, p_.uMax);

    // Step 5: advance state predictor
    // x^[k+1] = a_m * x^[k] + b_m * (u[k] + sigma^[k])
    x_hat_  = p_.a_m * x_hat_ + p_.b_m * (u + sigma_hat_);

    notifyObserver(u, y_plant);
    return u;
}

void L1AdaptiveController::reset()
{
    x_hat_     = 0.0;
    sigma_hat_ = 0.0;
    v_lp_      = 0.0;
    pred_err_  = 0.0;
}

// =============================================================================================
// NNAdaptiveController
// =============================================================================================

NNAdaptiveController::NNAdaptiveController(const NNAdaptiveParams &params, double Ts)
    : NeuralNetworkController(params.nn, Ts),
      params_(params),
      a_m_(params.a_m), b_m_(params.b_m),
      gamma_(params.gamma_adapt), sigma_(params.sigma_mod),
      uMin_(params.uMin), uMax_(params.uMax)
{
    if (std::fabs(a_m_) >= 1.0)
        throw std::invalid_argument("NNAdaptiveController: |a_m| must be < 1.");
    if (gamma_ <= 0.0)
        throw std::invalid_argument("NNAdaptiveController: gamma_adapt must be > 0.");
    if (sigma_ < 0.0)
        throw std::invalid_argument("NNAdaptiveController: sigma_mod must be >= 0.");
    if (uMin_ >= uMax_)
        throw std::invalid_argument("NNAdaptiveController: uMin must be < uMax.");
    if (inputFeatures() != 2)
        throw std::invalid_argument(
            "NNAdaptiveController: network input width must be 2 ([y_m - y, r] feature convention).");
    if (layers_.back().activation != NNLayerSpec::Activation::Linear)
        throw std::invalid_argument(
            "NNAdaptiveController: the output layer must use Linear activation (it is the adaptive layer).");

    theta0_ = layers_.back().W;
    b0_     = layers_.back().b;
}

double NNAdaptiveController::compute(double y_plant)
{
    if (!std::isfinite(y_plant))
        return u_prev_; // hold-last NaN contract

    // Fixed feature map phi from the hidden layers: input = [y_m - y, r].
    Eigen::VectorXd in(2);
    in << (y_m_ - y_plant), r_;
    const Eigen::VectorXd phi = hiddenFeatures(in);

    // Control law over the adapting output layer (Linear): u = theta . phi + b.
    Eigen::MatrixXd &theta = layers_.back().W; // (1 x m)
    Eigen::VectorXd &b     = layers_.back().b; // (1)
    double u = theta.row(0).dot(phi) + b(0);
    if (!std::isfinite(u))
        return u_prev_;
    u = std::min(std::max(u, uMin_), uMax_);

    // Lyapunov gradient + sigma-modification adaptation (MRAC convention, e_m = y - y_m).
    const double e_m = y_plant - y_m_;
    const double Ts  = sampleTime();
    theta.row(0) -= Ts * (gamma_ * e_m * phi.transpose() + sigma_ * theta.row(0));
    b(0)         -= Ts * (gamma_ * e_m + sigma_ * b(0));

    // Advance the reference model.
    y_m_ = a_m_ * y_m_ + b_m_ * r_;

    u_prev_ = u;
    notifyObserver(u, y_plant);
    return u;
}

double NNAdaptiveController::outputWeightNorm() const
{
    return layers_.back().W.row(0).norm();
}

void NNAdaptiveController::reset()
{
    layers_.back().W = theta0_;
    layers_.back().b = b0_;
    y_m_    = 0.0;
    r_      = 0.0;
    u_prev_ = 0.0;
    notifyObserverReset();
}

} // namespace ctrl
