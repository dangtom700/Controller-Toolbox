#pragma once
/**
 * @file HybridModel.h
 * @brief Physics + data hybrid models: HybridModel (RK4-integrated physical model plus an
 *        optional learned residual) and HybridModelTrainer (fits that residual by ridge
 *        regression, Gaussian processes or an echo state network).
 *
 * One family file (2026-12-17 LEAN-2; absorbs HybridModelTrainer.h). Each class keeps its
 * own documentation block below.
 */
#include "NonlinearMPC.h"
#include "ControllerRegistry.h"
#include "GaussianProcessModels.h"
#include "EchoStateNetwork.h"
#include <Eigen/Dense>
#include <functional>
#include <memory>
#include <string>
#include <vector>

namespace ctrl {

// =============================================================================================
// HybridModel
// =============================================================================================

/**
 * @brief Hybrid plant model combining a physical ODE with a data-driven correction (H1).
 *
 * Represents the plant as:
 * @code
 *   x[k+1] = RK4( f_phys(x, u, p), Ts, rk4_steps ) + f_data(x, u)
 * @endcode
 *
 * where f_phys is the known continuous-time physical model (integrated by RK4)
 * and f_data is an optional discrete-time state correction learned from data
 * (e.g. GP residual, ESN, or ridge regression).
 *
 * **Typical workflow:**
 * @code
 *   // 1. Define physical ODE
 *   auto f_phys = [](const Eigen::VectorXd& x, const Eigen::VectorXd& u,
 *                    const Eigen::VectorXd& p) -> Eigen::VectorXd {
 *       Eigen::VectorXd xd(2);
 *       xd(0) = x(1);
 *       xd(1) = -p(0)*x(0) - p(1)*x(1) + u(0);
 *       return xd;
 *   };
 *
 *   ctrl::HybridModelParams hmp;
 *   hmp.n_states = 2; hmp.n_inputs = 1; hmp.Ts = 0.01;
 *   Eigen::VectorXd p_phys(2); p_phys << 4.0, 0.8;
 *   auto model = std::make_shared<ctrl::HybridModel>(f_phys, hmp, p_phys);
 *
 *   // 2. (Optional) attach a trained data correction
 *   model->setDataModel([](const Eigen::VectorXd& x, const Eigen::VectorXd& u) {
 *       return Eigen::VectorXd::Zero(x.size());  // placeholder
 *   });
 *
 *   // 3. Use in NonlinearMPC or HybridMPC
 *   ctrl::NMPCParams np; np.n_states = 2; np.n_inputs = 1; np.Np = 10; np.Ts = 0.01;
 *   ctrl::NonlinearMPC nmpc(np, model->dynamicsFunc());
 * @endcode
 *
 * @see HybridMPC   - NMPC variant that owns a HybridModel and refits f_data online.
 * @see HybridModelTrainer - Trains f_data from state-transition observations (H4).
 */

/** @brief Configuration for HybridModel. */
struct HybridModelParams
{
    int    n_states  = 1;    ///< State dimension (must match f_phys output size).
    int    n_inputs  = 1;    ///< Input dimension.
    int    n_outputs = 1;    ///< Output dimension (y = x[:n_outputs] by default).
    double Ts        = 0.01; ///< Sample time [s].
    int    rk4_steps = 4;    ///< RK4 substeps per Ts for physical integration.
};

/**
 * @brief Hybrid plant model: physics + data-driven additive correction.
 *
 * f_phys is integrated with RK4 over rk4_steps substeps.
 * f_data is a discrete-time state correction (same units as x) added after integration.
 *
 * Both functions must return Eigen::VectorXd of size n_states.
 */
class HybridModel
{
public:
    /** @brief Continuous-time physical ODE: x_dot = f_phys(x, u, p). */
    using PhysFunc = std::function<Eigen::VectorXd(const Eigen::VectorXd& x,
                                                    const Eigen::VectorXd& u,
                                                    const Eigen::VectorXd& p)>;

    /** @brief Discrete-time state correction: delta_x_next = f_data(x, u). */
    using DataFunc = std::function<Eigen::VectorXd(const Eigen::VectorXd& x,
                                                    const Eigen::VectorXd& u)>;

    /**
     * @brief Construct with physical model only.
     * @param f_phys Continuous-time ODE (integrated by RK4).
     * @param params Dimensions and integration settings.
     * @param p_phys Initial physical parameter vector (may be empty).
     */
    HybridModel(PhysFunc f_phys, const HybridModelParams& params,
                Eigen::VectorXd p_phys = {})
        : f_phys_(std::move(f_phys)), p_(params), p_phys_(std::move(p_phys))
    {}

    // -------------------------------------------------------------------------
    // Data model management
    // -------------------------------------------------------------------------

    /** @brief Attach (or replace) the data-driven correction function. */
    void setDataModel(DataFunc f_data) {
        f_data_   = std::move(f_data);
        has_data_ = true;
    }

    /** @brief Remove the data-driven correction (physical model only). */
    void clearDataModel() {
        f_data_   = DataFunc{};
        has_data_ = false;
    }

    /** @brief True if a data model has been attached. */
    bool hasDataModel() const noexcept { return has_data_; }

    // -------------------------------------------------------------------------
    // Physical parameter management
    // -------------------------------------------------------------------------

    /** @brief Update the physical model parameters p passed to f_phys. */
    void setPhysParams(const Eigen::VectorXd& p) { p_phys_ = p; }

    /** @brief Current physical model parameters. */
    const Eigen::VectorXd& physParams() const { return p_phys_; }

    // -------------------------------------------------------------------------
    // Prediction
    // -------------------------------------------------------------------------

    /**
     * @brief Combined discrete-time prediction.
     *
     * x[k+1] = RK4(f_phys, x, u, p, Ts/rk4_steps) + f_data(x, u)
     *
     * If no data model is attached, returns the physical-only prediction.
     */
    Eigen::VectorXd predict(const Eigen::VectorXd& x, const Eigen::VectorXd& u) const {
        Eigen::VectorXd x_next = rk4Step(x, u);
        if (has_data_) x_next += f_data_(x, u);
        return x_next;
    }

    /**
     * @brief Physical-only discrete-time prediction (no data correction).
     * Useful for computing residuals in online learning.
     */
    Eigen::VectorXd predictPhys(const Eigen::VectorXd& x, const Eigen::VectorXd& u) const {
        return rk4Step(x, u);
    }

    /**
     * @brief Return a NonlinearMPC::DiscreteDynamics capturing this model by shared_ptr.
     *
     * The returned lambda holds a shared_ptr copy of @p self so the HybridModel
     * remains alive as long as the lambda (and thus the NonlinearMPC) lives.
     * Any subsequent calls to setDataModel() on @p self are reflected in the lambda.
     *
     * @param self  shared_ptr to this object (pass std::shared_ptr<HybridModel>(this)
     *              when the model is heap-allocated, or use make_shared<HybridModel>).
     */
    static NonlinearMPC::DiscreteDynamics makeDynamicsFunc(std::shared_ptr<HybridModel> self) {
        return [m = std::move(self)](const Eigen::VectorXd& x, const Eigen::VectorXd& u) {
            return m->predict(x, u);
        };
    }

    /**
     * @brief Return a NonlinearMPC::DiscreteDynamics capturing this model by raw pointer.
     *
     * @deprecated Use HybridModel::makeDynamicsFunc(shared_ptr<HybridModel>) instead.
     *             The raw-pointer capture causes UB if the HybridModel is destroyed before
     *             the lambda (e.g. when passed to NonlinearMPC which outlives the model).
     */
    [[deprecated("use HybridModel::makeDynamicsFunc(shared_ptr<HybridModel>)")]]
    NonlinearMPC::DiscreteDynamics dynamicsFunc() {
        return [this](const Eigen::VectorXd& x, const Eigen::VectorXd& u) {
            return this->predict(x, u);
        };
    }

    // -------------------------------------------------------------------------
    // Accessors
    // -------------------------------------------------------------------------

    int    stateSize()  const noexcept { return p_.n_states;  }
    int    inputSize()  const noexcept { return p_.n_inputs;  }
    int    outputSize() const noexcept { return p_.n_outputs; }
    double sampleTime() const noexcept { return p_.Ts;        }

private:
    Eigen::VectorXd rk4Step(const Eigen::VectorXd& x, const Eigen::VectorXd& u) const {
        const double h = p_.Ts / static_cast<double>(p_.rk4_steps);
        Eigen::VectorXd xs = x;
        for (int s = 0; s < p_.rk4_steps; ++s) {
            const auto k1 = f_phys_(xs,            u, p_phys_);
            const auto k2 = f_phys_(xs + 0.5*h*k1, u, p_phys_);
            const auto k3 = f_phys_(xs + 0.5*h*k2, u, p_phys_);
            const auto k4 = f_phys_(xs + h*k3,      u, p_phys_);
            xs += (h / 6.0) * (k1 + 2.0*k2 + 2.0*k3 + k4);
        }
        return xs;
    }

    PhysFunc         f_phys_;
    DataFunc         f_data_;
    HybridModelParams p_;
    Eigen::VectorXd  p_phys_;
    bool             has_data_ = false;
};

// =============================================================================================
// HybridModelTrainer
// =============================================================================================

/**
 * @brief Off-line trainer for the data component of a HybridModel (H4).
 *
 * Given a batch of observed state transitions (x_k, u_k) -> x_next_k_true,
 * HybridModelTrainer computes the residuals against the physical model,
 * fits a data-driven function to those residuals, and installs it into the
 * HybridModel via setDataModel().
 *
 * Three training methods are provided:
 *
 * | Method | Class               | Notes                                       |
 * |--------|---------------------|---------------------------------------------|
 * | Ridge  | Eigen ridge regress | Linear, always converges, fastest           |
 * | GP     | n independent GPs   | Nonlinear + uncertainty, O(N^3) per state   |
 * | ESN    | EchoStateNetwork    | Nonlinear, reservoir in zero-state mode     |
 *
 * **Usage:**
 * @code
 *   ctrl::HybridModelTrainer::Params tp;
 *   tp.method = ctrl::HybridModelTrainer::Method::GP;
 *   tp.gp.length_scale = 0.5;
 *   ctrl::HybridModelTrainer trainer(tp);
 *
 *   // X_obs: (n_states x N), U_obs: (n_inputs x N), X_next_obs: (n_states x N)
 *   trainer.trainHybridModel(*model, X_obs, U_obs, X_next_obs);
 *
 *   double rmse = trainer.validate(*model, X_obs, U_obs, X_next_obs);
 *   std::cout << "validation RMSE: " << rmse << "\n";
 * @endcode
 *
 * @see HybridModel - H1 plant model.
 * @see HybridMPC   - H2 controller with built-in online ridge trainer.
 */

/**
 * @brief Trains the f_data component of a HybridModel from state-transition data.
 */
class HybridModelTrainer
{
public:
    /** @brief Training method selector. */
    enum class Method { Ridge, GP, ESN };

    struct Params
    {
        Method method = Method::Ridge;  ///< Which training algorithm to use.

        // Ridge options
        double ridge_lambda = 1e-4;     ///< Ridge regularisation coefficient.

        // GP options (one GP per state dimension)
        GaussianProcess::Params gp;     ///< SE-kernel GP hyperparameters applied to all dimensions.

        // ESN options (single ESN, n_out = n_states)
        EchoStateNetwork::Params esn;   ///< ESN architecture parameters; n_in/n_out are overridden.
    };

    /** @brief Result returned by trainHybridModel(). */
    struct Result
    {
        bool   success;      ///< Training completed without errors.
        double train_rmse;   ///< Root-mean-square residual prediction error on training data.
        std::string method;  ///< Which method was used ("Ridge", "GP", "ESN").
        int    n_samples;    ///< Number of training samples used.
    };

    /** @brief Construct trainer with default parameters. */
    HybridModelTrainer();
    /** @brief Construct trainer with given parameters. */
    explicit HybridModelTrainer(const Params& params);

    /**
     * @brief Train the data component and install it in model.
     *
     * Computes residuals  delta_x_k = X_next_obs.col(k) - model.predictPhys(x_k, u_k)
     * then fits the chosen model type on feature [x; u] -> delta_x.
     *
     * @param model        HybridModel to update (in-place via setDataModel()).
     * @param X_obs        State observations at step k    (n_states x N, column-major).
     * @param U_obs        Input observations at step k    (n_inputs x N).
     * @param X_next_obs   True next states                (n_states x N).
     * @return Result struct with success flag and training RMSE.
     */
    Result trainHybridModel(HybridModel&           model,
                             const Eigen::MatrixXd& X_obs,
                             const Eigen::MatrixXd& U_obs,
                             const Eigen::MatrixXd& X_next_obs) const;

    /**
     * @brief Evaluate prediction RMSE of model against observed transitions.
     *
     * Returns the root mean square of ||x_next_true - model.predict(x, u)||_2
     * over all N samples.
     */
    double validate(const HybridModel&     model,
                    const Eigen::MatrixXd& X_obs,
                    const Eigen::MatrixXd& U_obs,
                    const Eigen::MatrixXd& X_next_obs) const;

private:
    Params p_;

    HybridModel::DataFunc trainRidge(const Eigen::MatrixXd& Feat,
                                      const Eigen::MatrixXd& Resid) const;

    HybridModel::DataFunc trainGP(const Eigen::MatrixXd& Feat,
                                   const Eigen::MatrixXd& Resid) const;

    HybridModel::DataFunc trainESN(const Eigen::MatrixXd& Feat,
                                    const Eigen::MatrixXd& Resid) const;
};

} // namespace ctrl

CTRL_REGISTER_FEATURE(hybrid_model)
CTRL_REGISTER_FEATURE(hybrid_model_trainer)
