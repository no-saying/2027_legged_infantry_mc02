#pragma once

#include "power_model.hpp"
#include <array>
#include <cstdint>
#include <deque>
#include <string>

namespace chassis {
namespace power_ident {

struct RlsConfig {
    double forgetting_factor = 0.995; /* lambda; 1.0 = no forgetting */
    double prior_variance = 1.0e4;    /* P0 diagonal */
    double covariance_max = 1.0e8;    /* cap diagonal to prevent windup */
    double min_excite_v = 0.10;       /* m/s: below v and omega freeze update */
    double min_excite_omega = 0.15;   /* rad/s */
    double outlier_sigma = 5.0;       /* innovation gate: sigma*sqrt(phi^T P phi) */
    double outlier_floor_w = 60.0;    /* OR floor in W */
    double max_coefficient = 1.0e5;
    int rmse_window = 100;
    bool enable_rmse_rollback = true;
    double rmse_degrade_factor = 2.0; /* reject if candidate RMSE > factor * old */
    double rmse_degrade_floor_w = 5.0;
};

struct RlsUpdateResult {
    bool accepted = false;
    double predicted_w = 0.0;
    double innovation_w = 0.0;
    double rolling_rmse_w = 0.0;
    std::string reason; /* ok / no_excitation / outlier / rmse_degraded / invalid */
};

class RlsEstimator {
public:
    RlsEstimator(const RlsConfig& config, const PowerModel6& initial_model);

    RlsUpdateResult update(double v, double omega, double power_w);
    double predict(double v, double omega) const;
    const PowerModel6& model() const { return model_; }
    const RlsConfig& config() const { return cfg_; }

    void reset(const PowerModel6& initial_model);
    double rolling_rmse() const;
    uint64_t accepted_samples() const { return accepted_; }
    uint64_t rejected_samples() const { return rejected_; }
    double covariance_diag(int i) const;

private:
    struct HistorySample {
        std::array<double, 6> phi;
        double y;
    };

    static std::array<double, 6> regressors(double v, double omega);
    static std::array<double, 6> theta_of(const PowerModel6& m);
    static PowerModel6 model_of(const std::array<double, 6>& theta,
                                double max_coefficient);
    double evaluate_rmse(const std::array<double, 6>& theta,
                         const HistorySample* extra) const;
    void remember(const std::array<double, 6>& phi, double y);

    RlsConfig cfg_;
    std::array<double, 6> theta_{};
    PowerModel6 model_;
    std::array<std::array<double, 6>, 6> p_{};
    std::deque<HistorySample> history_;
    uint64_t accepted_ = 0;
    uint64_t rejected_ = 0;
};

} // namespace power_ident
} // namespace chassis
