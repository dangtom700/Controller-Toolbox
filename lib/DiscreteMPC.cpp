#include "DiscreteMPC.h"
#include "GradientProjectionQP.h"
#include "Numerics.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace ctrl
{

    DiscreteMPC::DiscreteMPC(const StateSpace &plant, const MPCParams &params)
        : plant_(plant), p_(params), Ts_(plant.Ts)
    {
#ifndef NDEBUG
        if (plant.D.norm() > 1e-12)
            std::cerr << "[DiscreteMPC] WARNING: plant.D != 0. The compute(error) SISO "
                         "wrapper uses u[k-1] for the D*u term (one step stale). "
                         "Use computeRef(x, r) directly for D != 0 plants.\n";
#endif

        x_hat_ = Eigen::VectorXd::Zero(plant_.stateSize());
        u_prev_ = Eigen::VectorXd::Zero(plant_.inputSize());
        buildCondensedMatrices();
    }

    // ---------------------------------------------------------------------------
    // buildPredictionMatrices - plant-dependent only (A, B, C).
    // Call when the state-space model changes (setPlant).
    //
    //   F(i.p : (i+1).p, :) = C . A^{i+1}        i = 0...Np-1
    //   Phi(i.p, j.m)        = C . A^{i-j} . B    j <= i, 0 otherwise
    //   Gu(i,:)              = Sigma_{j=0}^{i} C.A^j.B
    // ---------------------------------------------------------------------------
    void DiscreteMPC::buildPredictionMatrices()
    {
        auto pred = numerics::predictionDeltaU(plant_.A, plant_.B, plant_.C, p_.Np, p_.Nc);
        F_   = std::move(pred.F);
        Phi_ = std::move(pred.Phi);
        Gu_  = std::move(pred.Gu);
    }

    // ---------------------------------------------------------------------------
    // buildCostMatrix - weight-dependent only (rho_y, rho_u).
    // Requires Phi_ to be current. Call after buildPredictionMatrices or
    // whenever rho_y / rho_u change.
    // ---------------------------------------------------------------------------
    void DiscreteMPC::buildCostMatrix()
    {
        const int m  = plant_.inputSize();
        const int p  = plant_.outputSize();
        const int Np = p_.Np;
        const int Nc = p_.Nc;

        // Weight matrices
        Qy_ = p_.rho_y * Eigen::MatrixXd::Identity(Np * p, Np * p);
        Ru_ = p_.rho_u * Eigen::MatrixXd::Identity(Nc * m, Nc * m);

        // Precompute Hessian (positive definite for rho_u > 0)
        H_ = Phi_.transpose() * Qy_ * Phi_ + Ru_;

        // Lipschitz constant = max eigenvalue of H (gradient-projection step 1/L)
        L_ = H_.selfadjointView<Eigen::Upper>().eigenvalues().maxCoeff();

        // Pre-factor H_ once; reused every computeRef() call without re-factorisation.
        ldlt_ = H_.ldlt();

        // Pre-allocate work vectors so computeRef() is allocation-free per step
        R_stack_.resize(Np * p);
        pred_err_.resize(Np * p);
        grad_.resize(Nc * m);
        DeltaU_.resize(Nc * m);
        grad_k_.resize(Nc * m);
        DU_new_.resize(Nc * m);
        y_fista_.resize(Nc * m);
        lb_.resize(Nc * m);
        ub_.resize(Nc * m);
        cumMin_.resize(m);
        cumMax_.resize(m);
    }

    // Full rebuild - plant model + cost matrices. Used by constructor and setPlant().
    void DiscreteMPC::buildCondensedMatrices()
    {
        buildPredictionMatrices();
        buildCostMatrix();
    }

    // IController wrapper - reconstructs reference from error and delegates to computeRef.
    double DiscreteMPC::compute(double error)
    {
        if (!std::isfinite(error)) return u_prev_(0);
        const Eigen::VectorXd y_hat = plant_.C * x_hat_ + plant_.D * u_prev_;
        const Eigen::VectorXd r_ref = y_hat.array() + error; // r = y + (r - y)
        return computeRef(x_hat_, r_ref)(0);
    }

    // Full interface: optimise and return u[k].
    //
    // Solves the box-constrained QP:
    //   min_{DeltaU}  0.5 DeltaU'HDeltaU + g'DeltaU
    //   s.t.      lb_ <= DeltaU <= ub_
    //
    // via gradient projection with constant step alpha = 1/L (L = max eigenvalue of H).
    // Warm-started from the clamped unconstrained optimum; typically converges in
    // a handful of iterations for MPC horizon sizes.
    //
    // Bounds per horizon step j (rolling worst-case tightening):
    //   u[j] = u_prev + Sigma_{i=0}^{j} Deltau_i  must satisfy  uMin <= u[j] <= uMax.
    //
    //   At step j, Deltau_j is bounded by the worst-case contribution from prior steps:
    //     lb_(j,k) = max(duMin, uMin_k - u_prev_k - cumMax_k)
    //     ub_(j,k) = min(duMax, uMax_k - u_prev_k - cumMin_k)
    //   where cumMin/cumMax track the tightest possible cumulative Deltau range.
    //   This guarantees u feasibility across the full horizon without a full-QP reformulation.
    Eigen::VectorXd DiscreteMPC::computeRef(const Eigen::VectorXd &x,
                                            const Eigen::VectorXd &r_ref)
    {
        const int p = plant_.outputSize();

        // Stack reference for all prediction steps (r[k] held over the horizon)
        for (int i = 0; i < p_.Np; ++i)
            R_stack_.segment(i * p, p) = r_ref;

        return solveStackedReference(x);
    }

    // Reference preview: row i of r_preview is r[k+1+i]; the last row is held when the
    // preview is shorter than Np. Only the stacking differs from computeRef().
    Eigen::VectorXd DiscreteMPC::computeRefPreview(const Eigen::VectorXd &x,
                                                   const Eigen::MatrixXd &r_preview)
    {
        const int p = plant_.outputSize();
        if (r_preview.rows() < 1 || r_preview.cols() != p)
            throw std::invalid_argument(
                "DiscreteMPC::computeRefPreview: r_preview must have >= 1 row and one column "
                "per output (p)");

        const Eigen::Index last = r_preview.rows() - 1;
        for (int i = 0; i < p_.Np; ++i)
            R_stack_.segment(i * p, p) = r_preview.row(std::min<Eigen::Index>(i, last)).transpose();

        return solveStackedReference(x);
    }

    Eigen::VectorXd DiscreteMPC::solveStackedReference(const Eigen::VectorXd &x)
    {
        const int m  = plant_.inputSize();
        const int Nc = p_.Nc;

        // Gradient at DeltaU = 0: g = Phi'.Qy.(F.x + Gu.u_prev - R)
        pred_err_.noalias() = F_ * x + Gu_ * u_prev_ - R_stack_;
        grad_.noalias()     = Phi_.transpose() * (Qy_ * pred_err_);

        // Build rolling worst-case tightened box bounds lb_/ub_ on DeltaU \in R^{Nc*m}.
        // cumMin_(k) / cumMax_(k) track the range of cumulative Deltau for input channel k
        // up to (but not including) the current step, assuming each prior Deltau_i was at
        // its own tightened lb/ub.  This is conservative (over-tightens slightly) but
        // guarantees that u = u_prev + Sigma Deltau stays within [uMin, uMax] for every step.
        cumMin_.setZero();
        cumMax_.setZero();
        for (int j = 0; j < Nc; ++j)
        {
            for (int k = 0; k < m; ++k)
            {
                const int idx = j * m + k;
                const double lo = std::max(p_.duMin, p_.uMin - u_prev_(k) - cumMax_(k));
                const double hi = std::min(p_.duMax, p_.uMax - u_prev_(k) - cumMin_(k));
                lb_(idx) = lo;
                ub_(idx) = (hi >= lo) ? hi : lo; // collapse infeasible interval to lo
                cumMin_(k) += lo;
                cumMax_(k) += ub_(idx);
            }
        }

        // Warm-start: clamped unconstrained optimum (ldlt_ pre-factored in buildCondensedMatrices)
        if (ldlt_.info() != Eigen::Success)
            return u_prev_; // degenerate Hessian - hold previous input

        // Gradient projection - all work vectors pre-allocated; zero per-step allocation.
        const auto qp = solveGradientProjectionQP(
            H_, grad_, lb_, ub_, ldlt_, L_, p_.qpMaxIter, p_.qpTol,
            DeltaU_, grad_k_, DU_new_, y_fista_);
        last_qp_converged_ = qp.converged;
        last_qp_iters_     = qp.iters;

        // Emit convergence telemetry via observer (M3/R3).
        // "qp_iters" carries the iteration count; "health" is 1.0 (ok) / 0.0 (failed).
        // Zero-cost when no observer is attached.
        notify_buf_(0) = static_cast<double>(last_qp_iters_);
        notifyObserverState("qp_iters", notify_buf_);
        if (!last_qp_converged_) {
            notify_buf_(0) = 0.0;
            notifyObserverState("health", notify_buf_);
        }

        // Non-convergence is queryable via lastQPConverged() / isHealthy().
        // The clog print is debug-only: it produces ~50 k lines per boiler run at
        // default qpMaxIter (then 200) and corrupts stdout.  Use lastQPConverged() in
        // application code to detect and handle non-convergence.
#ifndef NDEBUG
        if (!last_qp_converged_)
            std::clog << "[DiscreteMPC] WARNING: QP solver reached max iterations ("
                      << p_.qpMaxIter << "). Use lastQPConverged() to check per step.\n";
#endif

        // Apply first control increment
        const Eigen::VectorXd du = DeltaU_.head(m);
        const Eigen::VectorXd u  = (u_prev_ + du).cwiseMax(p_.uMin).cwiseMin(p_.uMax);

        // Advance open-loop state estimate (used by compute() wrapper next step).
        // This is a pure-prediction step with no measurement correction. For plants
        // with model mismatch, persistent disturbances, or integrating modes, x_hat_
        // will drift away from the real plant state over time. Call setState() with an
        // external observer estimate (e.g., KalmanFilter::state()) before each step to
        // avoid this. The compute(error) wrapper is only reliable for D=0, well-matched
        // models without significant unmeasured disturbances.
        x_hat_  = plant_.A * x + plant_.B * u;
        u_prev_ = u;

        return u;
    }

    void DiscreteMPC::setParams(const MPCParams &p)
    {
        const bool horizon_changed = (p.Np != p_.Np) || (p.Nc != p_.Nc);
        p_ = p;
        // Horizon changes affect F_, Phi_, Gu_ - full rebuild required.
        // Weight-only changes (rho_y, rho_u) only need to rebuild H_, L_, ldlt_.
        if (horizon_changed)
            buildCondensedMatrices();
        else
            buildCostMatrix();
    }

    void DiscreteMPC::setPlant(const StateSpace &plant)
    {
        plant_ = plant;
        Ts_ = plant.Ts;
        buildCondensedMatrices();
    }

    void DiscreteMPC::reset()
    {
        x_hat_.setZero();
        u_prev_.setZero();
    }

} // namespace ctrl
