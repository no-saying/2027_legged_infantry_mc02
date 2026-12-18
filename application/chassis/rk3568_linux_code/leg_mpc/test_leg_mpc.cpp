#include "leg_mpc.hpp"

#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iostream>
#include <stdexcept>

using chassis::leg_mpc::Config;
using chassis::leg_mpc::LegMpc;
using chassis::leg_mpc::Output;
using chassis::leg_mpc::State;

namespace {

int g_failures = 0;

#define CHECK(cond) do { \
    if (!(cond)) { \
        std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        ++g_failures; \
    } \
} while (0)

void simulate(const Config& cfg, LegMpc& mpc, State& st,
              double height_ref, double seconds,
              double roll_disturbance = 0.0,
              double initial_force_shift = 0.0,
              double* max_abs_roll = nullptr,
              double* max_abs_height = nullptr,
              double* max_dforce = nullptr,
              double* avg_solve_us = nullptr) {
    const int steps = static_cast<int>(std::llround(seconds / cfg.control_period));
    const double eq = mpc.equilibrium_force();
    double prev_l = eq + initial_force_shift;
    double prev_r = eq + initial_force_shift;
    prev_l = std::max(cfg.force_min, std::min(cfg.force_max, prev_l));
    prev_r = std::max(cfg.force_min, std::min(cfg.force_max, prev_r));
    double max_df = 0.0;
    double max_roll = 0.0;
    double max_h = 0.0;
    double total_us = 0.0;
    for (int k = 0; k < steps; ++k) {
        const State s_before = st;
        auto t0 = std::chrono::steady_clock::now();
        Output out = mpc.solve(s_before, height_ref, {prev_l, prev_r});
        auto t1 = std::chrono::steady_clock::now();
        total_us += std::chrono::duration<double, std::micro>(t1 - t0).count() / steps;
        CHECK(out.force_left >= cfg.force_min - 1e-6);
        CHECK(out.force_left <= cfg.force_max + 1e-6);
        CHECK(out.force_right >= cfg.force_min - 1e-6);
        CHECK(out.force_right <= cfg.force_max + 1e-6);
        max_df = std::max(max_df, std::fabs(out.force_left - prev_l));
        max_df = std::max(max_df, std::fabs(out.force_right - prev_r));
        CHECK(std::fabs(out.force_left - prev_l) <= cfg.max_force_step + 1e-5);
        CHECK(std::fabs(out.force_right - prev_r) <= cfg.max_force_step + 1e-5);

        // Plant: continuous equations integrated with forward Euler.
        const double m = cfg.mass;
        const double inertia = cfg.roll_inertia;
        const double r = cfg.half_track;
        const double b = cfg.vertical_damping;
        const double dt = cfg.control_period;
        double roll_acc = (out.force_right - out.force_left) * r / inertia;
        double h_acc = (out.force_left + out.force_right - m * cfg.gravity) / m
                       - b * st.height_rate / m;
        if (roll_disturbance != 0.0 && k == 0) {
            st.roll_rate += roll_disturbance;
        }
        st.roll += st.roll_rate * dt + 0.5 * roll_acc * dt * dt;
        st.roll_rate += roll_acc * dt;
        st.height += st.height_rate * dt + 0.5 * h_acc * dt * dt;
        st.height_rate += h_acc * dt;
        prev_l = out.force_left;
        prev_r = out.force_right;
        max_roll = std::max(max_roll, std::fabs(st.roll));
        max_h = std::max(max_h, std::fabs(st.height - height_ref));
    }
    if (max_abs_roll) *max_abs_roll = max_roll;
    if (max_abs_height) *max_abs_height = max_h;
    if (max_dforce) *max_dforce = max_df;
    if (avg_solve_us) *avg_solve_us = total_us;
}

} // namespace

int main() {
    // 1. Equilibrium: zero state error should command exactly equilibrium force.
    {
        Config cfg;
        LegMpc mpc(cfg);
        State st;
        st.height = cfg.horizon > 0 ? 0.10 : 0.10;
        Output out = mpc.solve(st, 0.10, {mpc.equilibrium_force(), mpc.equilibrium_force()});
        std::printf("[equilibrium] FL=%.6f FR=%.6f iters=%d rp=%.2e rd=%.2e conv=%d\n",
                    out.force_left, out.force_right, out.iterations,
                    out.primal_residual, out.dual_residual, out.converged ? 1 : 0);
        CHECK(std::fabs(out.force_left - mpc.equilibrium_force()) < 1e-3);
        CHECK(std::fabs(out.force_right - mpc.equilibrium_force()) < 1e-3);
        CHECK(out.converged);
    }

    // 2. Height step: H_ref 0.10 -> 0.12 m.
    {
        Config cfg;
        LegMpc mpc(cfg);
        State st;
        st.height = 0.10;
        double max_df = 0.0, avg_us = 0.0;
        simulate(cfg, mpc, st, 0.12, 2.5, 0.0, 0.0, nullptr, nullptr, &max_df, &avg_us);
        std::printf("[height step] H=%.4f Hdot=%.4f max_dF=%.2f avg_solve=%.1fus\n",
                    st.height, st.height_rate, max_df, avg_us);
        CHECK(std::fabs(st.height - 0.12) < 0.004);
        CHECK(std::fabs(st.height_rate) < 0.03);
    }

    // 3. Roll disturbance/step: initial roll 0.08 rad; must return to ~0.
    {
        Config cfg;
        LegMpc mpc(cfg);
        State st;
        st.roll = 0.08;
        double max_df = 0.0;
        simulate(cfg, mpc, st, 0.10, 2.5, 0.0, 0.0, nullptr, nullptr, &max_df, nullptr);
        std::printf("[roll step] roll=%.5f roll_rate=%.5f max_dF=%.2f\n",
                    st.roll, st.roll_rate, max_df);
        CHECK(std::fabs(st.roll) < 0.005);
        CHECK(std::fabs(st.roll_rate) < 0.03);
    }

    // 4. Initial roll rate kick.
    {
        Config cfg;
        LegMpc mpc(cfg);
        State st;
        st.roll = 0.0;
        st.roll_rate = 0.8;
        simulate(cfg, mpc, st, 0.10, 2.5);
        std::printf("[roll rate kick] roll=%.5f roll_rate=%.5f\n", st.roll, st.roll_rate);
        CHECK(std::fabs(st.roll) < 0.005);
        CHECK(std::fabs(st.roll_rate) < 0.03);
    }

    // 5. Large height step must stay within force bounds and rate limit.
    {
        Config cfg;
        LegMpc mpc(cfg);
        State st;
        st.height = 0.08;
        double max_df = 0.0;
        double max_roll = 0.0;
        simulate(cfg, mpc, st, 0.14, 2.0, 0.0, -80.0, &max_roll, nullptr, &max_df, nullptr);
        std::printf("[constraints] H=%.4f max_dF=%.2f max_roll=%.4f\n",
                    st.height, max_df, max_roll);
        CHECK(max_df <= cfg.max_force_step + 1e-4);
        CHECK(st.height > 0.105);
    }

    // 6. Invalid config rejected.
    {
        bool threw = false;
        try {
            Config bad;
            bad.mass = -1.0;
            LegMpc mpc(bad);
        } catch (const std::invalid_argument&) {
            threw = true;
        }
        CHECK(threw);
    }

    if (g_failures == 0) {
        std::printf("ALL LEG_MPC TESTS PASSED\n");
        return 0;
    }
    std::fprintf(stderr, "%d LEG_MPC TESTS FAILED\n", g_failures);
    return 1;
}
