#include "FaultTolerance.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ctrl {

// =============================================================================================
// FaultClassifier
// =============================================================================================

namespace
{
double stddevOf(const Eigen::VectorXd &v)
{
    const double m = v.mean();
    return std::sqrt((v.array() - m).square().sum() / static_cast<double>(v.size()));
}
} // namespace

FaultClassifier::FaultClassifier(const FaultDetectorParams &p) : p_(p)
{
    const int n = std::max(p_.confirm_window, 1);
    innovHist_ = Eigen::VectorXd::Zero(n);
    uHist_ = Eigen::VectorXd::Zero(n);
    yHist_ = Eigen::VectorXd::Zero(n);
}

FaultType FaultClassifier::classify(double innovation, double u_cmd, double y_meas)
{
    const int n = static_cast<int>(innovHist_.size());
    innovHist_(head_) = innovation;
    uHist_(head_) = u_cmd;
    yHist_(head_) = y_meas;
    head_ = (head_ + 1) % n;
    count_ = std::min(count_ + 1, n);

    if (count_ < n) return FaultType::None;

    const double rmsInnov = std::sqrt(innovHist_.array().square().mean());
    if (rmsInnov < p_.residual_threshold) return FaultType::None;

    const double meanInnov = innovHist_.mean();
    const double sigmaInnov = std::max(stddevOf(innovHist_), 1e-12);

    // Read out in chronological order (oldest..newest); head_ currently points at the oldest
    // entry (the slot that was just overwritten with the newest sample, then advanced past).
    Eigen::VectorXd uChrono(n), yChrono(n);
    for (int i = 0; i < n; ++i)
    {
        const int idx = (head_ + i) % n;
        uChrono(i) = uHist_(idx);
        yChrono(i) = yHist_(idx);
    }
    const Eigen::VectorXd du = uChrono.tail(n - 1) - uChrono.head(n - 1);
    const Eigen::VectorXd dy = yChrono.tail(n - 1) - yChrono.head(n - 1);

    const double duStd = stddevOf(du);
    const double dyStd = stddevOf(dy);

    const double uStd = stddevOf(uHist_);
    if (uStd < p_.stuck_du_threshold) return FaultType::ActuatorStuck;

    // corr(du_cmd, dy_meas) only speaks to actuator-vs-sensor causality when the command is
    // actually moving (duStd above the noise floor) - if it isn't, there is nothing to correlate
    // against either way, and falling through to the residual-amplitude check below is correct
    // (not "low correlation"; the bare 1e-12 div-by-zero guard used to conflate the two, making a
    // perfectly healthy but quiescent closed loop misclassify as an actuator fault). When the
    // command IS moving but the output doesn't respond at all (dyStd collapses to ~0), that *is*
    // the textbook broken-causal-link actuator-loss signature - decide it directly rather than
    // dividing by a near-zero dyStd.
    if (duStd > p_.stuck_du_threshold)
    {
        if (dyStd <= p_.stuck_du_threshold) return FaultType::ActuatorLoss;

        const double duMean = du.mean();
        const double dyMean = dy.mean();
        const double corr = ((du.array() - duMean) * (dy.array() - dyMean)).sum() /
                             (static_cast<double>(du.size()) * duStd * dyStd);
        if (std::fabs(corr) < p_.corr_threshold) return FaultType::ActuatorLoss;
    }

    return (std::fabs(meanInnov) > p_.bias_threshold * sigmaInnov) ? FaultType::SensorBias
                                                                     : FaultType::SensorNoise;
}

void FaultClassifier::reset()
{
    innovHist_.setZero();
    uHist_.setZero();
    yHist_.setZero();
    count_ = 0;
    head_ = 0;
}

// =============================================================================================
// FTCSupervisor
// =============================================================================================

FTCSupervisor::FTCSupervisor(std::shared_ptr<ControllerStack> stack,
                              const FaultDetectorParams &fp, double Ts)
    : stack_(std::move(stack)), classifier_(fp), Ts_(Ts)
{
    if (!stack_)
        throw std::invalid_argument("FTCSupervisor: stack must not be null");
    if (Ts_ <= 0.0)
        throw std::invalid_argument("FTCSupervisor: Ts must be > 0");
}

void FTCSupervisor::registerFaultResponse(FaultType fault, const std::string &controllerName)
{
    const auto &entries = stack_->entries();
    const bool found = std::any_of(entries.begin(), entries.end(),
                                    [&](const StackEntry &e) { return e.name == controllerName; });
    if (!found)
        throw std::invalid_argument(
            "FTCSupervisor::registerFaultResponse: '" + controllerName +
            "' was not found in the stack - add it via stack->addController() first");
    faultResponse_[static_cast<size_t>(fault)] = controllerName;
}

void FTCSupervisor::feedResidual(double innovation, double u_cmd, double y_meas)
{
    lastInnovation_ = innovation;
    lastUCmd_ = u_cmd;
    lastYMeas_ = y_meas;
    currentFault_ = classifier_.classify(innovation, u_cmd, y_meas);
}

double FTCSupervisor::compute(double error)
{
    if (!std::isfinite(error))
        return u_prev_;

    // Only reconfigure when the newly classified fault has a *registered* response. A heuristic
    // classifier reading a noisy/small-sample residual window can transiently report a fault
    // type nobody registered a response for (e.g. SensorNoise/ActuatorLoss blips while the real
    // condition is SensorBias); reconfiguring on those would deactivate every stack entry
    // (silent output freeze), then bumplessly re-engage against a further-diverged error once
    // the classification flickers back - compounding instability instead of tolerating it. An
    // unregistered classification is therefore ignored: keep whatever response was last applied.
    const bool actionable = !faultResponse_[static_cast<size_t>(currentFault_)].empty();
    if (actionable && (!everApplied_ || currentFault_ != lastApplied_))
    {
        for (size_t f = 0; f < faultResponse_.size(); ++f)
        {
            const std::string &name = faultResponse_[f];
            if (!name.empty())
                stack_->setActive(name, static_cast<FaultType>(f) == currentFault_);
        }
        lastApplied_ = currentFault_;
        everApplied_ = true;
    }
    const double u = stack_->compute(error);
    u_prev_ = u;
    notifyObserver(u, error);
    return u;
}

void FTCSupervisor::reset()
{
    classifier_.reset();
    stack_->reset();
    currentFault_ = FaultType::None;
    lastApplied_ = FaultType::None;
    everApplied_ = false;
    u_prev_ = 0.0;
    notifyObserverReset();
}

} // namespace ctrl
