#include "LPMPC.h"
#include "Numerics.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace ctrl
{

LPMPC::LPMPC(const StateSpace &plant, const LPMPCParams &params)
    : plant_(plant), p_(params), Ts_(plant.Ts)
{
    if (plant.inputSize() != 1 || plant.outputSize() != 1)
        throw std::invalid_argument("LPMPC: plant must be SISO (1 input, 1 output)");
    if (p_.Nc < 1 || p_.Np < p_.Nc)
        throw std::invalid_argument("LPMPC: require Nc >= 1 and Np >= Nc");

#ifndef NDEBUG
    if (plant.D.norm() > 1e-12)
        std::cerr << "[LPMPC] WARNING: plant.D != 0. The compute(error) SISO wrapper uses "
                     "u[k-1] for the D*u term (one step stale). Use computeRef(x, r) directly "
                     "for D != 0 plants.\n";
#endif

    x_hat_ = Eigen::VectorXd::Zero(plant_.stateSize());
    buildCondensedMatrices();
}

// ---------------------------------------------------------------------------
// buildCondensedMatrices - rebuilds the SISO prediction matrices (F, Phi, Gu) identically to
// DiscreteMPC::buildPredictionMatrices (specialized to m=p=1), then the LP's structural pieces:
// A_ineq_ (Phi_/identity blocks, constant until setPlant/setParams) and c_ (cost weights) and
// the static (t_y, t_u) portions of lb_/ub_. The DeltaU portion of lb_/ub_ and b_ineq_'s
// rhs1-dependent rows are left as-is here; computeRef() overwrites them every call.
// ---------------------------------------------------------------------------
void LPMPC::buildCondensedMatrices()
{
    const int Np = p_.Np;
    const int Nc = p_.Nc;

    {
        auto pred = numerics::predictionDeltaU(plant_.A, plant_.B, plant_.C, Np, Nc);
        F_   = std::move(pred.F);
        Phi_ = std::move(pred.Phi);
        Gu_  = pred.Gu.col(0);
    }

    // LP variable layout: [DeltaU (Nc); t_y (Np); t_u (Nc)].
    const int colDU = 0, colTy = Nc, colTu = Nc + Np;
    const int n_lp  = 2 * Nc + Np;
    const int m_lp  = 2 * Np + 2 * Nc;

    A_ineq_ = Eigen::MatrixXd::Zero(m_lp, n_lp);
    A_ineq_.block(0, colDU, Np, Nc)      = Phi_;
    A_ineq_.block(0, colTy, Np, Np)      = -Eigen::MatrixXd::Identity(Np, Np);
    A_ineq_.block(Np, colDU, Np, Nc)     = -Phi_;
    A_ineq_.block(Np, colTy, Np, Np)     = -Eigen::MatrixXd::Identity(Np, Np);
    A_ineq_.block(2 * Np, colDU, Nc, Nc)          = Eigen::MatrixXd::Identity(Nc, Nc);
    A_ineq_.block(2 * Np, colTu, Nc, Nc)          = -Eigen::MatrixXd::Identity(Nc, Nc);
    A_ineq_.block(2 * Np + Nc, colDU, Nc, Nc)     = -Eigen::MatrixXd::Identity(Nc, Nc);
    A_ineq_.block(2 * Np + Nc, colTu, Nc, Nc)     = -Eigen::MatrixXd::Identity(Nc, Nc);

    c_ = Eigen::VectorXd::Zero(n_lp);
    c_.segment(colTy, Np) = Eigen::VectorXd::Constant(Np, p_.rho_y);
    c_.segment(colTu, Nc) = Eigen::VectorXd::Constant(Nc, p_.rho_u);

    b_ineq_ = Eigen::VectorXd::Zero(m_lp); // tail (groups 3/4) stays 0; head refreshed per step

    lb_ = Eigen::VectorXd::Zero(n_lp);
    ub_ = Eigen::VectorXd::Zero(n_lp);
    lb_.segment(colTy, Np) = Eigen::VectorXd::Zero(Np);
    ub_.segment(colTy, Np) = Eigen::VectorXd::Constant(Np, 1e9);
    lb_.segment(colTu, Nc) = Eigen::VectorXd::Zero(Nc);
    ub_.segment(colTu, Nc) = Eigen::VectorXd::Constant(Nc, 1e9);
    // lb_/ub_.head(Nc) (DeltaU) and the slack upper bounds are overwritten every computeRef().
    duAbsMax_ = Eigen::VectorXd::Zero(Nc);
}

double LPMPC::compute(double error)
{
    if (!std::isfinite(error)) return u_prev_;
    const double y_hat = (plant_.C * x_hat_)(0, 0) + plant_.D(0, 0) * u_prev_;
    const double r_ref = y_hat + error;
    return computeRef(x_hat_, r_ref);
}

double LPMPC::computeRef(const Eigen::VectorXd &x, double r_ref)
{
    const int Np = p_.Np;
    const int Nc = p_.Nc;

    const Eigen::VectorXd rhs1 = Eigen::VectorXd::Constant(Np, r_ref) - F_ * x - Gu_ * u_prev_;
    b_ineq_.head(Np)        = rhs1;
    b_ineq_.segment(Np, Np) = -rhs1;

    // Rolling worst-case tightened box bounds on DeltaU - scalar (m=1) port of
    // DiscreteMPC::computeRef's cumMin_/cumMax_ loop; QP/LP-agnostic.
    double cumMin = 0.0, cumMax = 0.0;
    for (int j = 0; j < Nc; ++j)
    {
        const double lo = std::max(p_.duMin, p_.uMin - u_prev_ - cumMax);
        const double hi = std::min(p_.duMax, p_.uMax - u_prev_ - cumMin);
        lb_(j) = lo;
        ub_(j) = (hi >= lo) ? hi : lo; // collapse infeasible interval to lo
        cumMin += lo;
        cumMax += ub_(j);
    }

    // Data-sized upper bounds for the epigraph slacks (never active at the optimum): for any
    // DeltaU in its box, |e_i| <= |rhs1_i| + sum_j |Phi_ij| * max(|lb_j|, |ub_j|) and
    // |DeltaU_j| <= max(|lb_j|, |ub_j|). A 1e9 sentinel here (clamped to 1e6 inside LPSolver)
    // inflates the tableau scale enough that Phase-1 rounding residuals can exceed the
    // feasibility floor and misreport a feasible LP as Infeasible (ex119, k=158).
    const int colTy = Nc, colTu = Nc + Np;
    for (int j = 0; j < Nc; ++j)
        duAbsMax_(j) = std::max(std::abs(lb_(j)), std::abs(ub_(j)));
    for (int i = 0; i < Np; ++i) {
        const double bound = std::abs(rhs1(i)) + Phi_.row(i).cwiseAbs().dot(duAbsMax_);
        ub_(colTy + i) = std::min(2.0 * bound + 1.0, 1e9);
    }
    for (int j = 0; j < Nc; ++j)
        ub_(colTu + j) = std::min(2.0 * duAbsMax_(j) + 1.0, 1e9);

    LPProblem problem;
    problem.c       = c_;
    problem.A_ineq  = A_ineq_;
    problem.b_ineq  = b_ineq_;
    problem.lb      = lb_;
    problem.ub      = ub_;
    // A_eq/b_eq left default-constructed (0 rows): LPMPC's cumulative-u bound is folded into
    // DeltaU's box above, exactly as DiscreteMPC does for its QP - no equality rows needed.

    const LPResult result = LPSolver::solve(problem, p_.lpMaxIter, p_.lpTol);
    last_lp_converged_ = (result.status == LPStatus::Optimal);
    last_lp_iters_      = result.iters;

    notify_buf_(0) = static_cast<double>(last_lp_iters_);
    notifyObserverState("lp_iters", notify_buf_);
    if (!last_lp_converged_)
    {
        notify_buf_(0) = 0.0;
        notifyObserverState("health", notify_buf_);
    }

#ifndef NDEBUG
    if (!last_lp_converged_)
        std::clog << "[LPMPC] WARNING: LP solver did not reach Optimal (status="
                  << static_cast<int>(result.status)
                  << "). Use lastLPConverged() to check per step.\n";
#endif

    // Degenerate LP (non-Optimal): hold u_prev_ rather than trust a meaningless DeltaU.
    const double du = last_lp_converged_ ? result.x(0) : 0.0;
    const double u  = std::clamp(u_prev_ + du, p_.uMin, p_.uMax);

    x_hat_  = plant_.A * x + plant_.B * u;
    u_prev_ = u;

    return u;
}

void LPMPC::setParams(const LPMPCParams &p)
{
    if (p.Nc < 1 || p.Np < p.Nc)
        throw std::invalid_argument("LPMPC: require Nc >= 1 and Np >= Nc");
    p_ = p;
    buildCondensedMatrices();
}

void LPMPC::setPlant(const StateSpace &plant)
{
    if (plant.inputSize() != 1 || plant.outputSize() != 1)
        throw std::invalid_argument("LPMPC: plant must be SISO (1 input, 1 output)");
    plant_ = plant;
    Ts_    = plant.Ts;
    buildCondensedMatrices();
}

void LPMPC::reset()
{
    x_hat_.setZero();
    u_prev_ = 0.0;
}

} // namespace ctrl
