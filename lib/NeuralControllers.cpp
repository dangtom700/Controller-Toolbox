#include "NeuralControllers.h"
#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>

namespace ctrl {

// =============================================================================================
// NeuralNetworkController
// =============================================================================================

void NeuralNetworkController::validateLayers(const std::vector<NNLayerSpec> &layers, int n_input)
{
    if (layers.empty())
        throw std::invalid_argument("NeuralNetworkController: layer stack must be non-empty.");
    int prev_out = n_input;
    for (std::size_t i = 0; i < layers.size(); ++i)
    {
        const auto &L = layers[i];
        if (L.W.cols() != prev_out)
            throw std::invalid_argument(
                "NeuralNetworkController: layer " + std::to_string(i) +
                " input width does not match the previous layer's output width.");
        if (L.b.size() != L.W.rows())
            throw std::invalid_argument(
                "NeuralNetworkController: layer " + std::to_string(i) +
                " bias size does not match its output width.");
        prev_out = static_cast<int>(L.W.rows());
    }
    if (prev_out != 1)
        throw std::invalid_argument(
            "NeuralNetworkController: final layer must output exactly one value (the control u).");
}

NeuralNetworkController::NeuralNetworkController(const NeuralControllerParams &params, double Ts)
    : Ts_(Ts), uMin_(params.uMin), uMax_(params.uMax), n_input_(params.n_input_features)
{
    if (Ts_ <= 0.0)
        throw std::invalid_argument("NeuralNetworkController: Ts must be > 0.");
    if (uMin_ >= uMax_)
        throw std::invalid_argument("NeuralNetworkController: uMin must be < uMax.");
    if (n_input_ < 1)
        throw std::invalid_argument("NeuralNetworkController: n_input_features must be >= 1.");
    validateLayers(params.layers, n_input_);
    layers_ = params.layers;
}

Eigen::VectorXd NeuralNetworkController::applyActivation(const Eigen::VectorXd &z,
                                                         NNLayerSpec::Activation a)
{
    switch (a)
    {
    case NNLayerSpec::Activation::Tanh:
        return z.array().tanh().matrix();
    case NNLayerSpec::Activation::ReLU:
        return z.cwiseMax(0.0);
    case NNLayerSpec::Activation::Sigmoid:
        return (1.0 / (1.0 + (-z.array()).exp())).matrix();
    case NNLayerSpec::Activation::Softplus:
        // numerically stable log(1+exp(x)): x>0 -> x + log1p(exp(-x)); else log1p(exp(x))
        return z.unaryExpr([](double x) {
                    return x > 0.0 ? x + std::log1p(std::exp(-x)) : std::log1p(std::exp(x));
                }).matrix();
    case NNLayerSpec::Activation::Linear:
    default:
        return z;
    }
}

double NeuralNetworkController::forward(const Eigen::VectorXd &features) const
{
    Eigen::VectorXd a = features;
    for (const auto &L : layers_)
        a = applyActivation(L.W * a + L.b, L.activation);
    return a(0); // validateLayers guarantees a single output
}

Eigen::VectorXd NeuralNetworkController::hiddenFeatures(const Eigen::VectorXd &features) const
{
    Eigen::VectorXd a = features;
    for (std::size_t i = 0; i + 1 < layers_.size(); ++i)
        a = applyActivation(layers_[i].W * a + layers_[i].b, layers_[i].activation);
    return a; // input to the (linear) output layer
}

Eigen::VectorXd NeuralNetworkController::computeVec(const Eigen::VectorXd &features)
{
    if (features.size() != n_input_)
        throw std::invalid_argument(
            "NeuralNetworkController::computeVec: feature vector size does not match n_input_features.");
    if (!features.allFinite())
        return Eigen::VectorXd::Constant(1, u_prev_); // hold-last NaN contract

    double u = forward(features);
    if (!std::isfinite(u))
        return Eigen::VectorXd::Constant(1, u_prev_);
    u = std::min(std::max(u, uMin_), uMax_);
    u_prev_ = u;
    Eigen::VectorXd out = Eigen::VectorXd::Constant(1, u);
    notifyObserverVec(out, features);
    return out;
}

double NeuralNetworkController::compute(double signal)
{
    if (n_input_ != 1)
        throw std::logic_error(
            "NeuralNetworkController::compute: scalar interface requires n_input_features == 1; "
            "use computeVec() for multi-feature networks.");
    if (!std::isfinite(signal))
        return u_prev_; // hold-last NaN contract

    Eigen::VectorXd feat = Eigen::VectorXd::Constant(1, signal);
    double u = forward(feat);
    if (!std::isfinite(u))
        return u_prev_;
    u = std::min(std::max(u, uMin_), uMax_);
    u_prev_ = u;
    notifyObserver(u, signal);
    return u;
}

void NeuralNetworkController::loadWeights(const std::vector<NNLayerSpec> &layers)
{
    validateLayers(layers, n_input_);
    layers_ = layers;
}

void NeuralNetworkController::reset()
{
    u_prev_ = 0.0;
    notifyObserverReset();
}

// =============================================================================================
// NeuralPID
// =============================================================================================

NeuralPID::NeuralPID(const Params& p) : p_(p)
{
    if (p_.n_hidden <= 0)
        throw std::invalid_argument("NeuralPID: n_hidden must be positive");
    if (p_.plant_gain == 0.0)
        throw std::invalid_argument("NeuralPID: plant_gain must be non-zero");

    // He initialisation: W ~ N(0, 2/fan_in)
    std::mt19937 rng(42);
    std::normal_distribution<double> nd(0.0, 1.0);

    W1_.resize(p_.n_hidden, 3);
    b1_.setZero(p_.n_hidden);
    W2_.resize(3, p_.n_hidden);
    b2_.setZero(3);

    const double scale1 = std::sqrt(2.0 / 3.0);
    const double scale2 = std::sqrt(2.0 / p_.n_hidden);

    for (int i = 0; i < p_.n_hidden; ++i) {
        for (int j = 0; j < 3; ++j)
            W1_(i, j) = scale1 * nd(rng);
        for (int j = 0; j < 3; ++j)
            W2_(j, i) = scale2 * nd(rng);
    }

    // Bias initialisation: set b2 so initial gains approx = [Kp0, Ki0, Kd0]
    // softplus^{-1}(y) = log(exp(y) - 1); for y > 20, softplus(y) approx = y so use y directly
    // to avoid exp() overflow (e.g. Kp0=2000 would overflow to inf otherwise)
    auto sp_inv = [](double y) {
        return (y > 20.0) ? y : std::log(std::expm1(y));
    };
    b2_(0) = sp_inv(p_.Kp0);
    b2_(1) = sp_inv(p_.Ki0 + 1e-6);
    b2_(2) = sp_inv(p_.Kd0 + 1e-6);

    Kp_ = p_.Kp0;  Ki_ = p_.Ki0;  Kd_ = p_.Kd0;

    dW2_.resize(3, p_.n_hidden);
    db2_.resize(3);
    dJ_dh_.resize(p_.n_hidden);
    dJ_dpre1_.resize(p_.n_hidden);
    dW1_.resize(p_.n_hidden, 3);
    db1_.resize(p_.n_hidden);
    h_.resize(p_.n_hidden);
}

// ---------------------------------------------------------------------------
// Forward pass: z -> gains [Kp, Ki, Kd], stores hidden activations
// ---------------------------------------------------------------------------

Eigen::Vector3d NeuralPID::forward(const Eigen::Vector3d& z,
                                     Eigen::VectorXd& h_out) const
{
    // Hidden layer: h = tanh(W1*z + b1)
    h_out = (W1_ * z + b1_).array().tanh();

    // Output layer: gains = softplus(W2*h + b2)
    // Uses the overflow-safe two-branch form (matches the static softplus()
    // helper) - a naive log1p(exp(x)) overflows to inf for large pre-activations
    // (e.g. Kp0/Ki0 seeds in the thousands push b2_ itself past exp()'s range).
    Eigen::Vector3d pre = W2_ * h_out + b2_;
    return pre.unaryExpr([](double x) { return softplus(x); });
}

// ---------------------------------------------------------------------------
// compute()
// ---------------------------------------------------------------------------

double NeuralPID::compute(double error)
{
    if (!std::isfinite(error)) return u_prev_;
    const double e     = error;
    const double e_dot = (e - e_prev_) / p_.Ts;
    e_int_ += e * p_.Ts;

    Eigen::Vector3d z(e, e_dot, e_int_);

    // Forward pass (h_ is a pre-allocated member; no per-step heap alloc)
    Eigen::Vector3d gains = forward(z, h_);
    Kp_ = gains(0);
    Ki_ = gains(1);
    Kd_ = gains(2);

    // PID output
    double u = std::clamp(Kp_ * e + Ki_ * e_int_ + Kd_ * e_dot,
                          p_.uMin, p_.uMax);

    // Online gradient update
    // Loss J = e^2,  dJ/du = 2e * de/du approx = 2e * (-plant_gain)  (negative feedback)
    // dJ/dgains: du/dKp = e, du/dKi = e_int, du/dKd = e_dot
    const double dJ_du  = 2.0 * e * (-p_.plant_gain);
    Eigen::Vector3d du_dgains(e, e_int_, e_dot);
    Eigen::Vector3d dJ_dgains = dJ_du * du_dgains;

    // dgains_i/dpre_i = softplus'(pre_i)
    Eigen::Vector3d pre = W2_ * h_ + b2_;
    Eigen::Vector3d sp_d = pre.unaryExpr([](double x) { return 1.0 / (1.0 + std::exp(-x)); });

    // dJ/dpre = dJ_dgains .* sp_d
    Eigen::Vector3d dJ_dpre = dJ_dgains.array() * sp_d.array();

    // Gradients for W2, b2 (into pre-allocated members)
    dW2_.noalias() = dJ_dpre * h_.transpose();
    db2_ = dJ_dpre;

    // Backprop through hidden: dJ/dh = W2' * dJ_dpre,  dJ/dpre1 = dJ/dh .* (1-h^2)
    dJ_dh_.noalias()    = W2_.transpose() * dJ_dpre;
    dJ_dpre1_.array()   = dJ_dh_.array() * (1.0 - h_.array().square());

    dW1_.noalias() = dJ_dpre1_ * z.transpose();
    db1_ = dJ_dpre1_;

    // Gradient step
    W2_ -= p_.lr * dW2_;
    b2_ -= p_.lr * db2_;
    W1_ -= p_.lr * dW1_;
    b1_ -= p_.lr * db1_;

    clipWeights();

    e_prev_ = e;
    u_prev_ = u;
    notifyObserver(u, e);
    return u;
}

void NeuralPID::clipWeights()
{
    const double mn = p_.max_weight_norm;
    auto clip = [&](Eigen::MatrixXd& W) {
        double n = W.norm();
        if (n > mn) W *= mn / n;
    };
    clip(W1_); clip(W2_);
}

void NeuralPID::reset()
{
    e_prev_ = 0.0;
    e_int_  = 0.0;
    u_prev_ = 0.0;
    // Do NOT reset network weights - learning should persist across resets
}

} // namespace ctrl
