#include "NonlinearControllers.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ctrl {

// =============================================================================================
// FeedbackLinearisation
// =============================================================================================

FeedbackLinearisationController::FeedbackLinearisationController(
    DriftFn f,
    GainFn  g,
    std::shared_ptr<IController> inner,
    const FLParams &params,
    double Ts)
    : f_(std::move(f))
    , g_(std::move(g))
    , inner_(std::move(inner))
    , params_(params)
    , Ts_(Ts)
{
    if (!inner_)
        throw std::invalid_argument("FeedbackLinearisationController: inner controller is null.");
    if (params_.uMin >= params_.uMax)
        throw std::invalid_argument("FeedbackLinearisationController: uMin must be < uMax.");
    if (params_.regularisationEps <= 0.0)
        throw std::invalid_argument("FeedbackLinearisationController: regularisationEps must be > 0.");
    // Initialise x_ as empty until setState() is called the first time
    x_ = Eigen::VectorXd::Zero(1);
}

double FeedbackLinearisationController::compute(double error)
{
    if (!std::isfinite(error)) return u_last_;
    // Step 1: inner controller computes the virtual control v
    const double v = inner_->compute(error);

    // Step 2: evaluate the drift and gain at the current state
    const double f_val = f_(x_, u_last_);
    const double g_val = g_(x_, u_last_);

    // Step 3: regularise to prevent division by zero
    // Preserve sign of g so the inversion direction is correct
    const double g_sign = (g_val >= 0.0) ? 1.0 : -1.0;
    const double g_eff  = g_sign * std::max(std::abs(g_val), params_.regularisationEps);

    // Step 4: feedback linearisation inversion
    double u = (v - f_val) / g_eff;

    // Step 5: saturate and store
    u = std::clamp(u, params_.uMin, params_.uMax);
    u_last_ = u;
    return u;
}

void FeedbackLinearisationController::reset()
{
    u_last_ = 0.0;
    if (inner_)
        inner_->reset();
}

// =============================================================================================
// BacksteppingController
// =============================================================================================

BacksteppingController::BacksteppingController(std::vector<DriftFn> f, std::vector<GainFn> g,
                                                const BacksteppingParams &params, double Ts)
    : f_(std::move(f)), g_(std::move(g)), params_(params), Ts_(Ts)
{
    N_ = static_cast<int>(f_.size());
    if (N_ == 0 || static_cast<int>(g_.size()) != N_ ||
        static_cast<int>(params_.k_gains.size()) != N_)
        throw std::invalid_argument(
            "BacksteppingController: f, g, and params.k_gains must all have the same "
            "non-zero size (one entry per recursion stage).");

    x_ = Eigen::VectorXd::Zero(N_);
    alphaPrevStore_.assign(N_, 0.0);
}

double BacksteppingController::compute(double error)
{
    if (!std::isfinite(error) || !x_.allFinite())
        return u_prev_;

    const double r = x_(0) + error; // error = r - x1 => r = x1 + error

    const double rDot = initialized_ ? (r - rPrev_) / Ts_ : 0.0;

    std::vector<double> z(N_), alpha(N_), alphaDot(N_);
    double alphaPrevVal = r;
    double alphaPrevDot = rDot;
    double gPrevVal      = 0.0;

    for (int s = 0; s < N_; ++s)
    {
        z[s] = x_(s) - alphaPrevVal;

        const double fs = f_[s](x_, s);
        const double gs = g_[s](x_, s);
        constexpr double kEpsG = 1e-9;
        const double gEff = (std::fabs(gs) > kEpsG) ? gs : (gs >= 0.0 ? kEpsG : -kEpsG);

        const double crossTerm = (s > 0) ? gPrevVal * z[s - 1] : 0.0;
        alpha[s] = (-fs - params_.k_gains[s] * z[s] + alphaPrevDot - crossTerm) / gEff;

        alphaDot[s] = initialized_ ? (alpha[s] - alphaPrevStore_[s]) / Ts_ : 0.0;

        gPrevVal      = gs;
        alphaPrevVal  = alpha[s];
        alphaPrevDot  = alphaDot[s];
    }

    rPrev_ = r;
    alphaPrevStore_ = alpha; // store the *unclamped* virtual controls for the next finite difference
    initialized_ = true;

    const double u = std::clamp(alpha[N_ - 1], params_.uMin, params_.uMax);
    u_prev_ = u;
    notifyObserver(u, error);
    return u;
}

void BacksteppingController::reset()
{
    initialized_ = false;
    rPrev_ = 0.0;
    std::fill(alphaPrevStore_.begin(), alphaPrevStore_.end(), 0.0);
    u_prev_ = 0.0;
    notifyObserverReset();
}

// =============================================================================================
// PassivityBasedController
// =============================================================================================

PassivityBasedController::PassivityBasedController(MassMatrixFn M, PotentialGradFn dV,
                                                     CoriolisFn C, const PBCParams &params,
                                                     double Ts)
    : M_(std::move(M)), dV_(std::move(dV)), C_(std::move(C)), params_(params), Ts_(Ts)
{
}

Eigen::VectorXd PassivityBasedController::computeVec(const Eigen::VectorXd &state)
{
    const int total = static_cast<int>(state.size());
    if (total % 2 != 0)
        throw std::invalid_argument(
            "PassivityBasedController::computeVec: state must be [q; qdot], an even-length vector.");
    const int n = total / 2;

    if (n_ < 0)
    {
        n_ = n;
        if (q_d_.size() == 0) q_d_ = Eigen::VectorXd::Zero(n_);
        u_prev_ = Eigen::VectorXd::Zero(n_);
    }
    else if (n != n_)
    {
        throw std::invalid_argument(
            "PassivityBasedController::computeVec: state size changed between calls.");
    }

    if (!state.allFinite())
        return u_prev_;

    const Eigen::VectorXd q    = state.head(n_);
    const Eigen::VectorXd qdot = state.tail(n_);

    const Eigen::MatrixXd Mq = M_(q);
    const Eigen::MatrixXd Cq = C_(q, qdot);
    const Eigen::VectorXd dVq = dV_(q);

    if (!Mq.allFinite() || !Cq.allFinite() || !dVq.allFinite())
        return u_prev_; // caller-supplied physics callback hit a singular/boundary configuration

    const Eigen::VectorXd qErr = q - q_d_;
    Eigen::VectorXd u = dVq - params_.Kp * qErr - params_.Kd * qdot;
    u = u.cwiseMax(params_.uMin).cwiseMin(params_.uMax);

    storageEnergy_ = 0.5 * qdot.dot(Mq * qdot) + 0.5 * qErr.dot(params_.Kp * qErr);

    u_prev_ = u;
    notifyObserverVec(u, state);
    return u;
}

double PassivityBasedController::compute(double /*signal*/)
{
    throw std::logic_error(
        "PassivityBasedController is MIMO-only ([q;qdot] together) - call computeVec().");
}

void PassivityBasedController::reset()
{
    if (n_ >= 0)
        u_prev_ = Eigen::VectorXd::Zero(n_);
    storageEnergy_ = 0.0;
    notifyObserverReset();
}

// =============================================================================================
// CLFController
// =============================================================================================

CLFController::CLFController(VFn V, LfVFn LfV, LgVFn LgV, const CLFParams &params, double Ts)
    : V_(std::move(V)), LfV_(std::move(LfV)), LgV_(std::move(LgV)), params_(params), Ts_(Ts)
{
}

double CLFController::compute(double /*error*/)
{
    if (!x_.allFinite() || x_.size() == 0)
        return u_prev_;

    const double Vx  = V_(x_);
    const double a   = LfV_(x_) + params_.alpha * Vx;
    const double b   = LgV_(x_);

    if (!std::isfinite(a) || !std::isfinite(b))
        return u_prev_;

    constexpr double kEpsB = 1e-12;
    double u;
    if (std::fabs(b) > kEpsB)
    {
        u = -(a + std::sqrt(a * a + b * b * b * b)) / b;
        healthy_ = true;
    }
    else if (a <= 0.0)
    {
        u = 0.0; // drift already decaying; no control needed in this (uncontrollable) direction
        healthy_ = true;
    }
    else
    {
        // Uncontrollable direction (LgV == 0) with non-decaying drift: infeasible.
        healthy_ = false;
        return u_prev_;
    }

    u = std::clamp(u, params_.uMin, params_.uMax);
    u_prev_ = u;
    notifyObserver(u, 0.0);
    return u;
}

void CLFController::reset()
{
    u_prev_ = 0.0;
    healthy_ = true;
    notifyObserverReset();
}

// =============================================================================================
// NonlinearIMC
// =============================================================================================

NonlinearIMC::NonlinearIMC(ModelFn model, InverseModelFn inverse,
                           const NonlinearIMCParams &params, double Ts)
    : model_(std::move(model)), inverse_(std::move(inverse)),
      lambda_(params.filter_lambda), uMin_(params.uMin), uMax_(params.uMax), Ts_(Ts)
{
    if (!model_ || !inverse_)
        throw std::invalid_argument("NonlinearIMC: model and inverse callbacks must be set.");
    if (Ts_ <= 0.0)
        throw std::invalid_argument("NonlinearIMC: Ts must be > 0.");
    if (lambda_ < 0.0 || lambda_ >= 1.0)
        throw std::invalid_argument("NonlinearIMC: filter_lambda must be in [0, 1).");
    if (uMin_ >= uMax_)
        throw std::invalid_argument("NonlinearIMC: uMin must be < uMax.");
}

double NonlinearIMC::compute(double error)
{
    if (!std::isfinite(error))
        return u_prev_; // hold-last NaN contract

    // Corrected setpoint: s = r - d = e + y_model  (d = y - y_model is the model mismatch).
    const double s = error + y_model_;

    // First-order IMC filter on the corrected setpoint.
    sf_ = lambda_ * sf_ + (1.0 - lambda_) * s;

    // Invert the model to find u that drives the model output to the filtered target.
    double u = inverse_(x_, sf_);
    if (!std::isfinite(u))
        return u_prev_; // graceful fallback on a singular/ill-posed inverse
    u = std::min(std::max(u, uMin_), uMax_);

    // Advance the internal model with the chosen control.
    const double y_model_new = model_(x_, u);
    if (std::isfinite(y_model_new))
        y_model_ = y_model_new;

    u_prev_ = u;
    notifyObserver(u, error);
    return u;
}

void NonlinearIMC::reset()
{
    y_model_ = 0.0;
    sf_      = 0.0;
    u_prev_  = 0.0;
    notifyObserverReset();
}

} // namespace ctrl
