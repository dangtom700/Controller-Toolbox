#pragma once
/**
 * @file NeuralControllers.h
 * @brief Neural-network controllers: NeuralNetworkController (fixed feedforward forward pass,
 *        user-supplied weights) and NeuralPID (online-adapted PID gains from a small network).
 *
 * One family file (2026-12-17 LEAN-2; replaces NeuralNetworkController.h and NeuralPID.h).
 * Each class keeps its own documentation block below.
 */
#include "IController.h"
#include "Features.h"
#include "LinearisationHelper.h"
#include <Eigen/Dense>
#include <functional>
#include <stdexcept>
#include <string>
#include <vector>

namespace ctrl {

// =============================================================================================
// NeuralNetworkController
// =============================================================================================

/**
 * @brief Generic feedforward neural-network controller - forward-pass only (Phase 3 ML1).
 *
 * A depth-arbitrary fully-connected network mapping a feature vector to a single control
 * action `u`, usable as an `IController`. Unlike `NeuralPID` (which fixes a 3-layer
 * [e, e_dot, e_int] -> [Kp, Ki, Kd] architecture and adapts online), this class runs a
 * *fixed* forward pass with user-supplied weights - the intended workflow is training
 * offline (e.g. PyTorch on simulation data) and importing the weights for deployment.
 *
 * **Forward pass:**
 * @code
 *   a_0 = features                         (size n_input_features)
 *   a_i = activation_i(W_i . a_{i-1} + b_i) (per layer)
 *   u   = clamp(a_L(0), uMin, uMax)        (last layer must have a single output)
 * @endcode
 *
 * This is the forward-pass primitive `NNAdaptiveController` (ML2) layers online weight
 * adaptation on top of - hence "core".
 *
 * @note Research/deployment-import controller. The network is *not* trained here; supply
 *       pre-trained weights via the constructor or `loadWeights()`.
 * @see docs/ALGORITHM_ROADMAP_PHASE3.md (ML1)
 */

/** @brief One fully-connected layer: activation(W . a + b). */
struct NNLayerSpec
{
    /** @brief Elementwise activation applied after the affine map. */
    enum class Activation { Tanh, ReLU, Sigmoid, Linear, Softplus };

    Eigen::MatrixXd W;                          ///< Weight matrix (out_dim x in_dim).
    Eigen::VectorXd b;                          ///< Bias vector (out_dim).
    Activation      activation = Activation::Tanh; ///< Activation for this layer.
};

/** @brief Construction parameters for NeuralNetworkController. */
struct NeuralControllerParams
{
    std::vector<NNLayerSpec> layers;       ///< Layers in forward order; last must output a scalar.
    double uMin = -1e9;                    ///< Output lower saturation limit.
    double uMax =  1e9;                    ///< Output upper saturation limit.
    int    n_input_features = 1;           ///< Input feature count (must equal layers[0].W.cols()).
};

/**
 * @brief Feedforward neural-network controller (fixed forward pass, scalar output).
 */
class NeuralNetworkController : public IController
{
public:
    /**
     * @brief Construct from a layer stack.
     * @param params Network architecture, saturation, and input width.
     * @param Ts     Sample time [s].
     * @throws std::invalid_argument If Ts <= 0, uMin >= uMax, the layer stack is empty,
     *         layer dimensions are inconsistent, the first layer's input width does not
     *         match `n_input_features`, or the last layer does not output exactly 1 value.
     */
    NeuralNetworkController(const NeuralControllerParams &params, double Ts);

    /**
     * @brief Compute one control step from a scalar feature.
     * @param signal Single input feature (valid only when n_input_features == 1).
     * @return Saturated control action u[k]; holds last output on a non-finite input.
     * @throws std::logic_error If n_input_features != 1 (use computeVec() instead).
     */
    double compute(double signal) override;

    /**
     * @brief Compute one control step from the full feature vector.
     * @param features Input feature vector (size n_input_features).
     * @return 1-element control vector [u[k]]; holds last output on a non-finite input.
     * @throws std::invalid_argument If features.size() != n_input_features.
     */
    Eigen::VectorXd computeVec(const Eigen::VectorXd &features) override;

    void   reset() override;
    double sampleTime() const override { return Ts_; }
    std::string name() const override { return "NeuralNetworkController"; }

    /**
     * @brief Hot-swap the network weights at runtime (e.g. after re-training offline).
     * @param layers New layer stack; validated against the existing n_input_features.
     * @throws std::invalid_argument On the same dimension-consistency rules as the constructor.
     */
    void loadWeights(const std::vector<NNLayerSpec> &layers);

    /** @brief Number of input features the network expects. */
    int inputFeatures() const noexcept { return n_input_; }

    /** @brief Number of layers in the network. */
    int numLayers() const noexcept { return static_cast<int>(layers_.size()); }

protected:
    /** @brief Run the full forward pass over @p features (no saturation, no NaN guard). */
    double forward(const Eigen::VectorXd &features) const;

    /**
     * @brief Run all layers *except the last*, returning the last layer's input (the hidden
     *        feature vector phi). Used by NNAdaptiveController to adapt only the output layer.
     */
    Eigen::VectorXd hiddenFeatures(const Eigen::VectorXd &features) const;

    /** @brief Apply an elementwise activation. */
    static Eigen::VectorXd applyActivation(const Eigen::VectorXd &z, NNLayerSpec::Activation a);

    static void validateLayers(const std::vector<NNLayerSpec> &layers, int n_input);

    std::vector<NNLayerSpec> layers_;

private:
    double Ts_;
    double uMin_, uMax_;
    int    n_input_;
    double u_prev_ = 0.0; ///< Last finite output (hold-last NaN contract).
};

// =============================================================================================
// NeuralPID
// =============================================================================================

/**
 * @brief Online Neural PID - small network that adapts [Kp, Ki, Kd] each step.
 *
 * A 3-layer fully-connected network f: [e, e_dot, e_int] -> [Kp, Ki, Kd] adapts
 * its weights online using the gradient of the squared tracking error through the
 * linearised plant (Jacobian provided by `LinearisationHelper`).
 *
 * **Architecture:**
 * @code
 *   Input layer:   z = [e[k], ė[k], \inte dt]    (3 features)
 *   Hidden layer:  h = tanh(W1 . z + b1)       (n_hidden units)
 *   Output layer:  [Kp, Ki, Kd] = softplus(W2 . h + b2)   (ensures positive gains)
 *
 *   u[k] = Kp.e + Ki.e_int + Kd.(e[k]-e[k-1])/Ts
 *
 *   Loss:  J = e[k]^2
 *   Gradient:  dJ/dtheta via backprop through [u->y] Jacobian + chain rule
 * @endcode
 *
 * Weight norms are bounded at each step (`max_weight_norm`) to prevent divergence.
 *
 * **Usage:**
 * @code
 *   ctrl::NeuralPID::Params p;
 *   p.n_hidden = 8; p.lr = 1e-3; p.Ts = 0.01;
 *   p.uMin = -1.0; p.uMax = 1.0;
 *   // Plant I/O model for gradient path  (simple gain estimate)
 *   p.plant_gain = 0.2;   // dy/du at current operating point
 *   ctrl::NeuralPID npid(p);
 *
 *   double u = npid.compute(r - y);   // standard error convention
 * @endcode
 *
 * @note This is a research/demonstration controller.  Use `DiscretePID` for
 *       production; use `NeuralPID` when you need online gain adaptation.
 */
class NeuralPID : public IController {
public:
    struct Params {
        int    n_hidden      = 8;      ///< Hidden layer width
        double lr            = 1e-3;   ///< Online learning rate
        double Ts            = 0.01;   ///< Sample time [s]
        double plant_gain    = 1.0;    ///< Approximate dy/du for gradient path
        double max_weight_norm = 5.0;  ///< Max Frobenius norm per weight matrix (clipping)
        double uMin          = -1e9;   ///< Output lower bound
        double uMax          =  1e9;   ///< Output upper bound

        // Initial gain values (network output at initialisation)
        double Kp0 = 1.0;
        double Ki0 = 0.1;
        double Kd0 = 0.0;
    };

    explicit NeuralPID(const Params& p);

    // IController interface
    double compute(double error) override;
    void   reset()               override;
    double sampleTime() const    override { return p_.Ts; }
    std::string name()  const    override { return "NeuralPID"; }

    // Diagnostics
    double currentKp() const noexcept { return Kp_; }
    double currentKi() const noexcept { return Ki_; }
    double currentKd() const noexcept { return Kd_; }

private:
    Params p_;

    // Network weights  (3->n_h->3)
    Eigen::MatrixXd W1_;  // n_h * 3
    Eigen::VectorXd b1_;  // n_h
    Eigen::MatrixXd W2_;  // 3 * n_h
    Eigen::VectorXd b2_;  // 3

    // Pre-allocated gradient workspaces - sized in constructor
    Eigen::MatrixXd dW2_;       // 3 * n_h
    Eigen::VectorXd db2_;       // 3
    Eigen::VectorXd dJ_dh_;     // n_h
    Eigen::VectorXd dJ_dpre1_;  // n_h
    Eigen::MatrixXd dW1_;       // n_h * 3
    Eigen::VectorXd db1_;       // n_h
    Eigen::VectorXd h_;         // n_h - hidden activation workspace (eliminates per-step heap alloc)

    // Runtime state
    double e_prev_  = 0.0;
    double e_int_   = 0.0;
    double Kp_      = 1.0;
    double Ki_      = 0.1;
    double Kd_      = 0.0;
    double u_prev_  = 0.0;

    // Forward pass; returns gains and hidden activations
    Eigen::Vector3d forward(const Eigen::Vector3d& z,
                             Eigen::VectorXd& h_out) const;

    // Clip weight matrices to max_weight_norm
    void clipWeights();

    // softplus: log(1 + exp(x)) - numerically stable two-branch form
    // prevents exp() overflow for large positive pre-activations (x > ~710 overflows double)
    static double softplus(double x) {
        return x > 0.0 ? x + std::log1p(std::exp(-x)) : std::log1p(std::exp(x));
    }
};

} // namespace ctrl

CTRL_REGISTER_FEATURE(neural_network_controller)
