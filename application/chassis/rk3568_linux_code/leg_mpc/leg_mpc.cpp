#include "leg_mpc.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <string>

namespace chassis {
namespace leg_mpc {
namespace {

bool finite(double v) { return std::isfinite(v); }

double clamp(double v, double lo, double hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

bool cholesky_factor(const std::vector<double>& a, int n,
                     std::vector<double>& l, double jitter = 0.0) {
    l.assign(static_cast<std::size_t>(n) * n, 0.0);
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j <= i; ++j) {
            double sum = a[static_cast<std::size_t>(i) * n + j];
            if (i == j) sum += jitter;
            for (int k = 0; k < j; ++k) {
                sum -= l[static_cast<std::size_t>(i) * n + k] *
                       l[static_cast<std::size_t>(j) * n + k];
            }
            if (i == j) {
                if (!finite(sum) || sum <= 1e-12) return false;
                l[static_cast<std::size_t>(i) * n + i] = std::sqrt(sum);
            } else {
                l[static_cast<std::size_t>(i) * n + j] =
                    sum / l[static_cast<std::size_t>(j) * n + j];
            }
        }
    }
    return true;
}

void cholesky_solve(const std::vector<double>& l, int n,
                    const std::vector<double>& b, std::vector<double>& x) {
    std::vector<double> y(static_cast<std::size_t>(n), 0.0);
    for (int i = 0; i < n; ++i) {
        double sum = b[static_cast<std::size_t>(i)];
        for (int k = 0; k < i; ++k) {
            sum -= l[static_cast<std::size_t>(i) * n + k] *
                   y[static_cast<std::size_t>(k)];
        }
        y[static_cast<std::size_t>(i)] =
            sum / l[static_cast<std::size_t>(i) * n + i];
    }
    x.assign(static_cast<std::size_t>(n), 0.0);
    for (int i = n - 1; i >= 0; --i) {
        double sum = y[static_cast<std::size_t>(i)];
        for (int k = i + 1; k < n; ++k) {
            sum -= l[static_cast<std::size_t>(k) * n + i] *
                   x[static_cast<std::size_t>(k)];
        }
        x[static_cast<std::size_t>(i)] =
            sum / l[static_cast<std::size_t>(i) * n + i];
    }
}

} // namespace

LegMpc::LegMpc(const Config& config) : config_(config) {
    validate_config();
    equilibrium_force_ = 0.5 * config_.mass * config_.gravity;
    build_model();
    build_prediction();
    build_constraints();
    build_qp_solver();
    reset();
}

void LegMpc::validate_config() const {
    const Config& c = config_;
    auto require = [](bool ok, const char* what) {
        if (!ok) throw std::invalid_argument(std::string("LegMpc config: ") + what);
    };
    require(finite(c.mass) && c.mass > 0.0, "mass must be > 0");
    require(finite(c.roll_inertia) && c.roll_inertia > 0.0,
            "roll_inertia must be > 0");
    require(finite(c.half_track) && c.half_track > 0.0,
            "half_track must be > 0");
    require(finite(c.vertical_damping) && c.vertical_damping >= 0.0,
            "vertical_damping must be >= 0");
    require(finite(c.gravity) && c.gravity > 0.0, "gravity must be > 0");
    require(finite(c.control_period) && c.control_period > 0.0,
            "control_period must be > 0");
    require(c.horizon >= 1 && c.horizon <= 200, "horizon must be in [1, 200]");
    require(finite(c.q_roll) && c.q_roll >= 0.0 &&
            finite(c.q_roll_rate) && c.q_roll_rate >= 0.0 &&
            finite(c.q_height) && c.q_height >= 0.0 &&
            finite(c.q_height_rate) && c.q_height_rate >= 0.0,
            "state weights must be finite and >= 0");
    require(c.q_roll > 0.0 || c.q_height > 0.0,
            "at least roll or height weight must be > 0");
    require(finite(c.terminal_scale) && c.terminal_scale >= 0.0,
            "terminal_scale must be >= 0");
    require(finite(c.r_force) && c.r_force > 0.0,
            "r_force must be > 0 (needed for a strictly convex QP)");
    require(finite(c.force_min) && finite(c.force_max) &&
            c.force_max > c.force_min,
            "force_min/max must be finite and force_max > force_min");
    require(finite(c.max_force_step) && c.max_force_step > 0.0,
            "max_force_step must be > 0");
    require(finite(c.solver_tolerance) && c.solver_tolerance > 0.0,
            "solver_tolerance must be > 0");
    require(c.solver_max_iterations >= 1, "solver_max_iterations must be >= 1");
    require(finite(c.solver_admm_rho) && c.solver_admm_rho > 0.0,
            "solver_admm_rho must be > 0");
    const double eq = 0.5 * c.mass * c.gravity;
    require(eq >= c.force_min && eq <= c.force_max,
            "equilibrium force 0.5*m*g must be within [force_min, force_max]");
}

void LegMpc::build_model() {
    const Config& c = config_;
    horizon_ = c.horizon;
    nvar_ = kInputDim * horizon_;
    ncon_ = 4 * horizon_;
    pred_rows_ = kStateDim * (horizon_ + 1);

    // Continuous linear model around alpha=0 and F_L=F_R=M*g/2.
    // State order: [roll, roll_rate, height, height_rate].
    // The input is the deviation of support force from equilibrium:
    //   u = [F_L - F_eq, F_R - F_eq]
    const double m = c.mass;
    const double i_roll = c.roll_inertia;
    const double r = c.half_track;
    const double b = c.vertical_damping;
    const double dt = c.control_period;

    // Forward-Euler discretization, matching the reference document:
    //   A_d = I + A*Ts, B_d = B*Ts
    ad_.assign(16, 0.0);
    bd_.assign(8, 0.0);
    for (int i = 0; i < kStateDim; ++i) ad_[static_cast<std::size_t>(i) * 4 + i] = 1.0;

    // roll_dot = roll_rate
    ad_[0 * 4 + 1] += dt;
    // roll_rate_dot = (R/I)*(F_R - F_L)
    bd_[1 * 2 + 0] = -r / i_roll * dt;
    bd_[1 * 2 + 1] =  r / i_roll * dt;
    // height_dot = height_rate
    ad_[2 * 4 + 3] += dt;
    // height_rate_dot = (F_L + F_R - M*g)/M - (b/M)*height_rate
    // Static gravity is removed by using the deviation input u.
    ad_[3 * 4 + 3] += -b / m * dt;
    bd_[3 * 2 + 0] = 1.0 / m * dt;
    bd_[3 * 2 + 1] = 1.0 / m * dt;
}

void LegMpc::build_prediction() {
    const int rows = pred_rows_;
    const int n = nvar_;
    mpred_.assign(static_cast<std::size_t>(rows) * kStateDim, 0.0);
    cpred_.assign(static_cast<std::size_t>(rows) * n, 0.0);

    // Block 0: x_0 = I * x_0 + 0 * U.
    for (int i = 0; i < kStateDim; ++i) mpred_[static_cast<std::size_t>(i) * 4 + i] = 1.0;

    // Current block matrices: state_k = cur_m * x0 + cur_c * U.
    std::vector<double> cur_m(16, 0.0), next_m(16, 0.0);
    for (int i = 0; i < kStateDim; ++i) cur_m[static_cast<std::size_t>(i) * 4 + i] = 1.0;
    std::vector<double> cur_c(static_cast<std::size_t>(kStateDim) * n, 0.0);
    std::vector<double> next_c(static_cast<std::size_t>(kStateDim) * n, 0.0);

    for (int k = 0; k < horizon_; ++k) {
        // next_m = Ad * cur_m
        std::fill(next_m.begin(), next_m.end(), 0.0);
        for (int i = 0; i < kStateDim; ++i) {
            for (int j = 0; j < kStateDim; ++j) {
                double acc = 0.0;
                for (int p = 0; p < kStateDim; ++p) {
                    acc += ad_[static_cast<std::size_t>(i) * 4 + p] *
                           cur_m[static_cast<std::size_t>(p) * 4 + j];
                }
                next_m[static_cast<std::size_t>(i) * 4 + j] = acc;
            }
        }
        // next_c = Ad * cur_c
        std::fill(next_c.begin(), next_c.end(), 0.0);
        for (int i = 0; i < kStateDim; ++i) {
            for (int col = 0; col < n; ++col) {
                double acc = 0.0;
                for (int p = 0; p < kStateDim; ++p) {
                    acc += ad_[static_cast<std::size_t>(i) * 4 + p] *
                           cur_c[static_cast<std::size_t>(p) * n + col];
                }
                next_c[static_cast<std::size_t>(i) * n + col] = acc;
            }
            // Input u_k contributes to x_{k+1} through Bd.
            for (int j = 0; j < kInputDim; ++j) {
                const int col = 2 * k + j;
                next_c[static_cast<std::size_t>(i) * n + col] +=
                    bd_[static_cast<std::size_t>(i) * 2 + j];
            }
        }

        const int base = kStateDim * (k + 1);
        for (int i = 0; i < kStateDim; ++i) {
            for (int j = 0; j < kStateDim; ++j) {
                mpred_[static_cast<std::size_t>(base + i) * 4 + j] =
                    next_m[static_cast<std::size_t>(i) * 4 + j];
            }
            for (int col = 0; col < n; ++col) {
                cpred_[static_cast<std::size_t>(base + i) * n + col] =
                    next_c[static_cast<std::size_t>(i) * n + col];
            }
        }
        cur_m.swap(next_m);
        cur_c.swap(next_c);
    }

    // Diagonal state cost for all predicted blocks (stage + terminal).
    qbar_diag_.assign(static_cast<std::size_t>(rows), 0.0);
    const double q[4] = {config_.q_roll, config_.q_roll_rate,
                         config_.q_height, config_.q_height_rate};
    for (int k = 0; k <= horizon_; ++k) {
        const double factor = (k == horizon_) ? config_.terminal_scale : 1.0;
        for (int i = 0; i < kStateDim; ++i) {
            qbar_diag_[static_cast<std::size_t>(kStateDim * k + i)] = factor * q[i];
        }
    }

    // Hessian H = C^T Qbar C + R for the deviation-force QP.
    h_qp_.assign(static_cast<std::size_t>(n) * n, 0.0);
    for (int r = 0; r < rows; ++r) {
        const double qr = qbar_diag_[static_cast<std::size_t>(r)];
        if (qr == 0.0) continue;
        const double* c_row = &cpred_[static_cast<std::size_t>(r) * n];
        for (int i = 0; i < n; ++i) {
            if (c_row[i] == 0.0) continue;
            for (int j = 0; j < n; ++j) {
                if (c_row[j] == 0.0) continue;
                h_qp_[static_cast<std::size_t>(i) * n + j] +=
                    qr * c_row[i] * c_row[j];
            }
        }
    }
    for (int i = 0; i < n; ++i) {
        h_qp_[static_cast<std::size_t>(i) * n + i] += config_.r_force;
    }
}

void LegMpc::build_constraints() {
    const int n = nvar_;
    a_con_.assign(static_cast<std::size_t>(ncon_) * n, 0.0);
    l_con_.assign(static_cast<std::size_t>(ncon_), 0.0);
    u_con_.assign(static_cast<std::size_t>(ncon_), 0.0);

    // Box constraints on deviation forces: F_min <= F_eq + u <= F_max.
    const double lo = config_.force_min - equilibrium_force_;
    const double hi = config_.force_max - equilibrium_force_;
    for (int col = 0; col < n; ++col) {
        const int row = col;
        a_con_[static_cast<std::size_t>(row) * n + col] = 1.0;
        l_con_[static_cast<std::size_t>(row)] = lo;
        u_con_[static_cast<std::size_t>(row)] = hi;
    }

    // Rate constraints: |F_k - F_{k-1}| <= max_force_step.
    // Rows for k=0 are completed in solve_impl using previous_force.
    const double dmax = config_.max_force_step;
    for (int k = 0; k < horizon_; ++k) {
        for (int j = 0; j < kInputDim; ++j) {
            const int row = 2 * horizon_ + 2 * k + j;
            const int col = 2 * k + j;
            a_con_[static_cast<std::size_t>(row) * n + col] = 1.0;
            if (k > 0) {
                const int prev_col = 2 * (k - 1) + j;
                a_con_[static_cast<std::size_t>(row) * n + prev_col] = -1.0;
                l_con_[static_cast<std::size_t>(row)] = -dmax;
                u_con_[static_cast<std::size_t>(row)] = dmax;
            } else {
                // Filled in solve_impl from the clamped previous actual force.
                l_con_[static_cast<std::size_t>(row)] = -dmax;
                u_con_[static_cast<std::size_t>(row)] = dmax;
            }
        }
    }
}

void LegMpc::build_qp_solver() {
    const int n = nvar_;
    const int m = ncon_;
    h_scale_ = 0.0;
    for (double v : h_qp_) h_scale_ = std::max(h_scale_, std::fabs(v));
    if (!(h_scale_ > 0.0) || !finite(h_scale_)) {
        throw std::runtime_error("LegMpc: invalid Hessian scale");
    }

    // Objective scaling does not change the minimizer and improves ADMM
    // conditioning. Constraints stay in physical force units.
    h_scaled_.resize(h_qp_.size());
    for (std::size_t i = 0; i < h_qp_.size(); ++i) h_scaled_[i] = h_qp_[i] / h_scale_;

    const double rho = config_.solver_admm_rho;
    std::vector<double> k = h_scaled_;
    for (int r = 0; r < m; ++r) {
        const double* row = &a_con_[static_cast<std::size_t>(r) * n];
        for (int i = 0; i < n; ++i) {
            if (row[i] == 0.0) continue;
            for (int j = 0; j < n; ++j) {
                if (row[j] == 0.0) continue;
                k[static_cast<std::size_t>(i) * n + j] += rho * row[i] * row[j];
            }
        }
    }

    std::vector<double> chol;
    bool ok = cholesky_factor(k, n, chol, 0.0);
    if (!ok) ok = cholesky_factor(k, n, chol, 1e-9);
    if (!ok) throw std::runtime_error("LegMpc: Cholesky factorization failed");
    k_chol_ = std::move(chol);
    solver_ready_ = true;
}

void LegMpc::reset() {
    last_force_ = {equilibrium_force_, equilibrium_force_};
    admm_z_.assign(static_cast<std::size_t>(ncon_), 0.0);
    admm_y_.assign(static_cast<std::size_t>(ncon_), 0.0);
}

Output LegMpc::solve(const State& state, double height_ref) {
    return solve(state, height_ref, last_force_);
}

Output LegMpc::solve(const State& state, double height_ref,
                             const std::array<double, 2>& previous_force) {
    if (!finite(state.roll) || !finite(state.roll_rate) ||
        !finite(state.height) || !finite(state.height_rate) ||
        !finite(height_ref)) {
        Output out;
        out.equilibrium_force = equilibrium_force_;
        std::array<double, 2> p = previous_force;
        for (double& v : p) {
            if (!finite(v)) v = equilibrium_force_;
            v = clamp(v, config_.force_min, config_.force_max);
        }
        out.force_left = p[0];
        out.force_right = p[1];
        out.saturated = true;
        out.converged = false;
        last_force_ = {out.force_left, out.force_right};
        return out;
    }
    return solve_impl(state, height_ref, previous_force);
}

Output LegMpc::solve_impl(const State& state, double height_ref,
                                  const std::array<double, 2>& previous_force) {
    const int n = nvar_;
    const int m = ncon_;
    const int rows = pred_rows_;
    // Guard against accidental use after a failed build; constructor guarantees.
    if (!solver_ready_) throw std::runtime_error("LegMpc: solver not initialized");

    // Evaluate M_pred * x0 - x_ref and build the QP gradient f.
    const double x0[4] = {state.roll, state.roll_rate, state.height, state.height_rate};
    std::vector<double> f(static_cast<std::size_t>(n), 0.0);
    for (int r = 0; r < rows; ++r) {
        const double q = qbar_diag_[static_cast<std::size_t>(r)];
        if (q == 0.0) continue;
        double err = 0.0;
        for (int j = 0; j < 4; ++j) {
            err += mpred_[static_cast<std::size_t>(r) * 4 + j] * x0[j];
        }
        if ((r % 4) == 2) err -= height_ref;
        const double* c_row = &cpred_[static_cast<std::size_t>(r) * n];
        for (int i = 0; i < n; ++i) {
            f[static_cast<std::size_t>(i)] += q * c_row[i] * err;
        }
    }
    // Hessian H = C^T Qbar C + R, built once in constructor (h_qp_).
    // Gradient f is computed from current x0/height_ref. Note the QP is
    //   min 0.5 U^T H_norm U + f_norm^T U,
    // equivalent to scaling the original MPC cost by 0.5.
    std::vector<double> f_scaled(static_cast<std::size_t>(n), 0.0);
    for (int i = 0; i < n; ++i) {
        f_scaled[static_cast<std::size_t>(i)] =
            f[static_cast<std::size_t>(i)] / h_scale_;
    }

    // Build bounds for this call: previous force clamps ensure feasibility
    // of the first rate constraint together with the force box.
    std::vector<double> l = l_con_;
    std::vector<double> u = u_con_;
    std::array<double, 2> prev_clamped{};
    for (int j = 0; j < kInputDim; ++j) {
        double p = finite(previous_force[j]) ? previous_force[j] : equilibrium_force_;
        p = clamp(p, config_.force_min, config_.force_max);
        prev_clamped[static_cast<std::size_t>(j)] = p;
        const int row = 2 * horizon_ + j;
        const double p_dev = p - equilibrium_force_;
        l[static_cast<std::size_t>(row)] = p_dev - config_.max_force_step;
        u[static_cast<std::size_t>(row)] = p_dev + config_.max_force_step;
    }

    // ADMM for min 0.5 U^T H_scaled U + f_scaled^T U, l <= A U <= u.
    // K = H_scaled + rho * A^T A is pre-factorized.
    const double rho = config_.solver_admm_rho;
    if (admm_z_.size() != static_cast<std::size_t>(m)) admm_z_.assign(m, 0.0);
    if (admm_y_.size() != static_cast<std::size_t>(m)) admm_y_.assign(m, 0.0);
    std::vector<double> u_opt(static_cast<std::size_t>(n), 0.0);
    std::vector<double> rhs(static_cast<std::size_t>(n), 0.0);
    std::vector<double> au(static_cast<std::size_t>(m), 0.0);
    std::vector<double> z_new(static_cast<std::size_t>(m), 0.0);
    std::vector<double> at_dz(static_cast<std::size_t>(n), 0.0);

    int iterations = 0;
    double rp = std::numeric_limits<double>::infinity();
    double rd = std::numeric_limits<double>::infinity();
    const double tol = config_.solver_tolerance;
    bool converged = false;

    for (int iter = 0; iter < config_.solver_max_iterations; ++iter) {
        iterations = iter + 1;

        // rhs = -f_scaled + rho * A^T (z - y)
        for (int i = 0; i < n; ++i) {
            double acc = -f_scaled[static_cast<std::size_t>(i)];
            for (int r = 0; r < m; ++r) {
                const double a = a_con_[static_cast<std::size_t>(r) * n + i];
                if (a != 0.0) {
                    acc += rho * a *
                           (admm_z_[static_cast<std::size_t>(r)] -
                            admm_y_[static_cast<std::size_t>(r)]);
                }
            }
            rhs[static_cast<std::size_t>(i)] = acc;
        }
        cholesky_solve(k_chol_, n, rhs, u_opt);

        // Au and z-update.
        for (int r = 0; r < m; ++r) {
            const double* row = &a_con_[static_cast<std::size_t>(r) * n];
            double acc = 0.0;
            for (int i = 0; i < n; ++i) acc += row[i] * u_opt[static_cast<std::size_t>(i)];
            au[static_cast<std::size_t>(r)] = acc;
            z_new[static_cast<std::size_t>(r)] = clamp(
                acc + admm_y_[static_cast<std::size_t>(r)],
                l[static_cast<std::size_t>(r)], u[static_cast<std::size_t>(r)]);
        }

        // residuals and dual updates.
        rp = 0.0;
        for (int r = 0; r < m; ++r) {
            rp = std::max(rp, std::fabs(au[static_cast<std::size_t>(r)] -
                                        z_new[static_cast<std::size_t>(r)]));
        }
        std::fill(at_dz.begin(), at_dz.end(), 0.0);
        for (int r = 0; r < m; ++r) {
            const double dz = z_new[static_cast<std::size_t>(r)] -
                              admm_z_[static_cast<std::size_t>(r)];
            if (dz == 0.0) continue;
            const double* row = &a_con_[static_cast<std::size_t>(r) * n];
            for (int i = 0; i < n; ++i) {
                if (row[i] != 0.0) {
                    at_dz[static_cast<std::size_t>(i)] += row[i] * dz;
                }
            }
        }
        rd = 0.0;
        for (int i = 0; i < n; ++i) {
            rd = std::max(rd, std::fabs(rho * at_dz[static_cast<std::size_t>(i)]));
        }
        for (int r = 0; r < m; ++r) {
            admm_y_[static_cast<std::size_t>(r)] +=
                au[static_cast<std::size_t>(r)] - z_new[static_cast<std::size_t>(r)];
            admm_z_[static_cast<std::size_t>(r)] = z_new[static_cast<std::size_t>(r)];
        }

        if (rp <= tol && rd <= tol) {
            converged = true;
            break;
        }
    }

    Output out;
    out.equilibrium_force = equilibrium_force_;
    out.iterations = iterations;
    out.primal_residual = rp;
    out.dual_residual = rd;
    out.converged = converged;

    // Convert deviation force to actual support force and enforce the first
    // step constraints on the output as a final hardware-safety clamp.
    double fl = equilibrium_force_ + u_opt[0];
    double fr = equilibrium_force_ + u_opt[1];
    const double lo_step_l = std::max(config_.force_min,
        prev_clamped[0] - config_.max_force_step);
    const double hi_step_l = std::min(config_.force_max,
        prev_clamped[0] + config_.max_force_step);
    const double lo_step_r = std::max(config_.force_min,
        prev_clamped[1] - config_.max_force_step);
    const double hi_step_r = std::min(config_.force_max,
        prev_clamped[1] + config_.max_force_step);
    const double fl_c = clamp(fl, lo_step_l, hi_step_l);
    const double fr_c = clamp(fr, lo_step_r, hi_step_r);
    out.saturated = (std::fabs(fl_c - fl) > 1e-7 || std::fabs(fr_c - fr) > 1e-7);
    out.force_left = fl_c;
    out.force_right = fr_c;
    last_force_ = {out.force_left, out.force_right};
    return out;
}

} // namespace leg_mpc
} // namespace chassis
