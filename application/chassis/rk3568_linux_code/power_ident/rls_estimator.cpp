#include "rls_estimator.hpp"

#include <algorithm>
#include <cmath>

namespace chassis {
namespace power_ident {
namespace {
constexpr int kDim = 6;
}

RlsEstimator::RlsEstimator(const RlsConfig& config,
                           const PowerModel6& initial_model)
    : cfg_(config)
{
    reset(initial_model);
}

void RlsEstimator::reset(const PowerModel6& initial_model)
{
    const PowerModel6 init = initial_model.valid(cfg_.max_coefficient)
                                 ? initial_model
                                 : PowerModel6::default_placeholder();
    theta_ = theta_of(init);
    model_ = init;
    for (int i = 0; i < kDim; ++i) {
        for (int j = 0; j < kDim; ++j)
            p_[i][j] = (i == j) ? cfg_.prior_variance : 0.0;
    }
    history_.clear();
    accepted_ = 0;
    rejected_ = 0;
}

std::array<double, 6> RlsEstimator::regressors(double v, double omega)
{
    const double av = std::fabs(v);
    const double aw = std::fabs(omega);
    return {1.0, av, aw, v * v, omega * omega, av * aw};
}

std::array<double, 6> RlsEstimator::theta_of(const PowerModel6& m)
{
    return {m.c0, m.c5, m.c6, m.c7, m.c8, m.c11};
}

PowerModel6 RlsEstimator::model_of(const std::array<double, 6>& theta,
                                   double max_coefficient)
{
    auto clamp = [max_coefficient](double x) {
        if (!std::isfinite(x)) return 0.0;
        return std::min(std::max(x, 0.0), max_coefficient);
    };
    return PowerModel6{clamp(theta[0]), clamp(theta[1]), clamp(theta[2]),
                       clamp(theta[3]), clamp(theta[4]), clamp(theta[5])};
}

double RlsEstimator::predict(double v, double omega) const
{
    return model_.predict(v, omega);
}

double RlsEstimator::covariance_diag(int i) const
{
    return (i >= 0 && i < kDim) ? p_[i][i] : 0.0;
}

double RlsEstimator::rolling_rmse() const
{
    if (history_.empty()) return 0.0;
    return evaluate_rmse(theta_, nullptr);
}

double RlsEstimator::evaluate_rmse(const std::array<double, 6>& theta,
                                   const HistorySample* extra) const
{
    double sum = 0.0;
    std::size_t count = 0;
    auto add = [&](const HistorySample& s) {
        double pred = 0.0;
        for (int i = 0; i < kDim; ++i) pred += theta[i] * s.phi[i];
        const double e = s.y - pred;
        sum += e * e;
        ++count;
    };
    for (const auto& s : history_) add(s);
    if (extra != nullptr) add(*extra);
    return count ? std::sqrt(sum / static_cast<double>(count)) : 0.0;
}

void RlsEstimator::remember(const std::array<double, 6>& phi, double y)
{
    if (cfg_.rmse_window <= 0) return;
    history_.push_back({phi, y});
    while (static_cast<int>(history_.size()) > cfg_.rmse_window)
        history_.pop_front();
}

RlsUpdateResult RlsEstimator::update(double v, double omega, double power_w)
{
    RlsUpdateResult out;
    if (!std::isfinite(v) || !std::isfinite(omega) ||
        !std::isfinite(power_w)) {
        ++rejected_;
        out.reason = "invalid";
        return out;
    }

    const double av = std::fabs(v);
    const double aw = std::fabs(omega);
    if (av < cfg_.min_excite_v && aw < cfg_.min_excite_omega) {
        ++rejected_;
        out.predicted_w = predict(v, omega);
        out.innovation_w = power_w - out.predicted_w;
        out.rolling_rmse_w = rolling_rmse();
        out.reason = "no_excitation";
        return out;
    }

    const auto phi = regressors(v, omega);
    const auto theta = theta_;
    double y_hat = 0.0;
    for (int i = 0; i < kDim; ++i) y_hat += theta[i] * phi[i];
    const double innovation = power_w - y_hat;

    out.predicted_w = y_hat;
    out.innovation_w = innovation;
    out.rolling_rmse_w = rolling_rmse();

    /* phi^T P phi */
    std::array<double, kDim> p_phi{};
    double p_quad = 0.0;
    for (int i = 0; i < kDim; ++i) {
        double s = 0.0;
        for (int j = 0; j < kDim; ++j) s += p_[i][j] * phi[j];
        p_phi[i] = s;
        p_quad += phi[i] * s;
    }
    if (!std::isfinite(p_quad) || p_quad < 0.0) p_quad = 0.0;
    const double gate = std::max(cfg_.outlier_floor_w,
                                 cfg_.outlier_sigma * std::sqrt(p_quad));
    if (std::fabs(innovation) > gate) {
        ++rejected_;
        out.reason = "outlier";
        return out;
    }

    const double lambda = std::min(std::max(cfg_.forgetting_factor, 0.5), 1.0);
    const double denom = lambda + p_quad;
    if (!std::isfinite(denom) || denom <= 1e-12) {
        ++rejected_;
        out.reason = "invalid";
        return out;
    }

    /* RLS: K = P phi / (lambda + phi^T P phi) */
    std::array<double, kDim> k{};
    for (int i = 0; i < kDim; ++i) k[i] = p_phi[i] / denom;

    /* Keep the internal RLS estimate unconstrained while adapting. Clamping
     * after every step destroys the linear recurrence; the published model is
     * sanitized to non-negative physical coefficients below. */
    std::array<double, kDim> theta_new = theta;
    for (int i = 0; i < kDim; ++i) theta_new[i] += k[i] * innovation;
    for (double val : theta_new) {
        if (!std::isfinite(val)) {
            ++rejected_;
            out.reason = "invalid";
            return out;
        }
    }

    /* P_new = (P - K phi^T P) / lambda; symmetric + capped. */
    std::array<std::array<double, kDim>, kDim> p_new{};
    for (int i = 0; i < kDim; ++i) {
        for (int j = 0; j < kDim; ++j) {
            p_new[i][j] = (p_[i][j] - k[i] * p_phi[j]) / lambda;
        }
    }
    for (int i = 0; i < kDim; ++i) {
        for (int j = i + 1; j < kDim; ++j) {
            double avg = 0.5 * (p_new[i][j] + p_new[j][i]);
            p_new[i][j] = p_new[j][i] = avg;
        }
        if (!std::isfinite(p_new[i][i]) || p_new[i][i] < 1e-9)
            p_new[i][i] = 1e-9;
        if (p_new[i][i] > cfg_.covariance_max)
            p_new[i][i] = cfg_.covariance_max;
    }

    /* Reject an update that clearly worsens validated rolling RMSE. */
    if (cfg_.enable_rmse_rollback &&
        cfg_.rmse_window > 0 &&
        static_cast<int>(history_.size()) >= std::max(10, cfg_.rmse_window / 4)) {
        HistorySample extra{phi, power_w};
        const double old_rmse = evaluate_rmse(theta, &extra);
        const double new_rmse = evaluate_rmse(theta_new, &extra);
        if (new_rmse > old_rmse * cfg_.rmse_degrade_factor +
                           cfg_.rmse_degrade_floor_w) {
            ++rejected_;
            out.rolling_rmse_w = old_rmse;
            out.reason = "rmse_degraded";
            return out;
        }
    }

    theta_ = theta_new;
    model_ = model_of(theta_, cfg_.max_coefficient);
    p_ = p_new;
    remember(phi, power_w);
    ++accepted_;
    out.accepted = true;
    out.rolling_rmse_w = rolling_rmse();
    out.reason = "ok";
    return out;
}

} // namespace power_ident
} // namespace chassis
