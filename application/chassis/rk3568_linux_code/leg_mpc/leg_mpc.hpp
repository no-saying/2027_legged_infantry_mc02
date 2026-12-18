#pragma once

#include <array>
#include <cstddef>
#include <vector>

namespace chassis {
namespace leg_mpc {

/**
 * Linear MPC parameters for body height (H) and roll (alpha) control.
 *
 * Model (linearized around alpha=0):
 *   M * H_ddot = (F_L + F_R) - M*g - b * H_dot
 *   I * alpha_ddot = (F_R - F_L) * R
 *
 * The MPC input is the deviation of the left/right normal support force
 * from the static equilibrium force F_eq = M*g/2:
 *   F_actual = F_eq + u
 *
 * The QP variables are U = [u_0_L, u_0_R, ..., u_{N-1}_L, u_{N-1}_R].
 */
struct Config {
    // Plant parameters (default values follow the reference document).
    double mass = 26.0;             // kg
    double roll_inertia = 0.64;     // kg*m^2
    double half_track = 0.16;       // m, half distance between leg forces
    double vertical_damping = 8.0;  // N*s/m
    double gravity = 9.81;          // m/s^2

    // Controller timing.
    double control_period = 0.01;   // s, 100 Hz
    int horizon = 15;               // prediction steps (0.15 s)

    // State reference / cost weights: [roll, roll_rate, height, height_rate].
    double q_roll = 2000.0;
    double q_roll_rate = 100.0;
    double q_height = 4000.0;
    double q_height_rate = 200.0;
    double terminal_scale = 2.0;    // terminal state cost = terminal_scale * Q
    double r_force = 0.01;          // cost on deviation force u (N^2 scale)

    // Support-force constraints (actual force, N).
    double force_min = 20.0;
    double force_max = 150.0;
    double max_force_step = 30.0;   // |F_k - F_{k-1}| <= this per step

    // Built-in dense ADMM QP solver settings.
    double solver_tolerance = 1e-4;
    int solver_max_iterations = 250;
    double solver_admm_rho = 1.0;
};

struct State {
    double roll = 0.0;       // rad
    double roll_rate = 0.0;  // rad/s
    double height = 0.10;    // m
    double height_rate = 0.0;// m/s
};

struct Output {
    double force_left = 0.0;       // N (actual support force command)
    double force_right = 0.0;      // N
    double equilibrium_force = 0.0;// N
    int iterations = 0;
    double primal_residual = 0.0;
    double dual_residual = 0.0;
    bool converged = false;
    bool saturated = false;        // output clamped to force/rate bounds
};

class LegMpc {
public:
    explicit LegMpc(const Config& config = Config{});

    const Config& config() const { return config_; }
    double equilibrium_force() const { return equilibrium_force_; }

    /** Use the internally stored previous force (initialized to equilibrium). */
    Output solve(const State& state, double height_ref);

    /** Explicit previous force makes the first-step rate constraint deterministic. */
    Output solve(const State& state, double height_ref,
                 const std::array<double, 2>& previous_force);

    /** Clear ADMM warm start and reset previous force to equilibrium. */
    void reset();

private:
    void validate_config() const;
    void build_model();
    void build_prediction();
    void build_constraints();
    void build_qp_solver();
    Output solve_impl(const State& state, double height_ref,
                      const std::array<double, 2>& previous_force);

    Config config_;
    double equilibrium_force_ = 0.0;

    static constexpr int kStateDim = 4;
    static constexpr int kInputDim = 2;

    int horizon_ = 0;
    int nvar_ = 0;   // 2 * horizon
    int ncon_ = 0;   // 4 * horizon: 2N box + 2N rate constraints
    int pred_rows_ = 0; // 4 * (horizon + 1)

    // Continuous discrete-time matrices (forward Euler, matching reference).
    std::vector<double> ad_; // 4 x 4, row-major
    std::vector<double> bd_; // 4 x 2, row-major

    // Prediction matrices: X = mpred * x0 + cpred * U.
    std::vector<double> mpred_; // (4(N+1)) x 4
    std::vector<double> cpred_; // (4(N+1)) x (2N)
    std::vector<double> qbar_diag_; // 4(N+1)

    // QP: min 0.5 U^T H U + f^T U, s.t. l <= A U <= u.
    std::vector<double> h_qp_; // nvar x nvar, row-major
    std::vector<double> a_con_; // ncon x nvar, row-major
    std::vector<double> l_con_;
    std::vector<double> u_con_;

    // Precomputed scaled Hessian and Cholesky factor of H_scaled + rho*A^T A.
    double h_scale_ = 1.0;
    std::vector<double> h_scaled_;
    std::vector<double> k_chol_; // nvar x nvar lower-triangular factor
    bool solver_ready_ = false;

    // ADMM warm-start vectors in constraint space.
    std::vector<double> admm_z_;
    std::vector<double> admm_y_;

    std::array<double, 2> last_force_;
};

} // namespace leg_mpc
} // namespace chassis
