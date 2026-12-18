#include "power_ident_service.hpp"

#include <algorithm>
#include <cmath>

namespace chassis {
namespace power_ident {

PowerIdentService::PowerIdentService(const PowerIdentConfig& config)
    : cfg_(config),
      estimator_(config.rls, PowerModel6::default_placeholder()),
      store_(ModelStoreConfig{config.store_directory, config.config_hash,
                              "power_model", config.rls.max_coefficient}),
      last_saved_model_(PowerModel6::default_placeholder())
{
    if (cfg_.enable_persistence && !cfg_.store_directory.empty())
        (void)load_persisted();
}

bool PowerIdentService::load_persisted()
{
    if (!cfg_.enable_persistence || cfg_.store_directory.empty())
        return false;
    StoredModel stored;
    std::string error;
    if (!store_.load(stored, &error))
        return false;
    estimator_.reset(stored.model);
    last_saved_model_ = stored.model;
    status_.loaded_from_store = true;
    status_.dirty = false;
    return true;
}

void PowerIdentService::use_default_model()
{
    estimator_.reset(PowerModel6::default_placeholder());
    last_saved_model_ = estimator_.model();
    status_.dirty = false;
}

bool PowerIdentService::save_now()
{
    if (!cfg_.enable_persistence || cfg_.store_directory.empty())
        return false;
    StoredModel entry;
    entry.model = estimator_.model();
    entry.config_hash = cfg_.config_hash;
    entry.timestamp_ms = last_sample_ms_;
    entry.sample_count = estimator_.accepted_samples();
    entry.rolling_rmse_w = estimator_.rolling_rmse();
    StoredModel saved;
    std::string error;
    if (!store_.save(entry, &saved, &error)) {
        ++status_.persist_failures;
        return false;
    }
    last_saved_model_ = saved.model;
    status_.dirty = false;
    ++status_.persist_saves;
    return true;
}

void PowerIdentService::maybe_persist(uint32_t now_ms)
{
    if (!cfg_.enable_persistence || cfg_.store_directory.empty() ||
        !status_.dirty)
        return;
    if (!persist_check_init_) {
        persist_check_init_ = true;
        last_persist_check_ms_ = now_ms;
        return;
    }
    const uint32_t elapsed = static_cast<uint32_t>(now_ms - last_persist_check_ms_);
    if (elapsed < cfg_.persist_interval_ms)
        return;
    last_persist_check_ms_ = now_ms;
    if (estimator_.model().l1_change(last_saved_model_) >=
        cfg_.persist_min_l1_change)
        (void)save_now();
}

RlsUpdateResult PowerIdentService::on_telemetry(const PowerTelemetry& sample)
{
    ++status_.telemetry_total;
    RlsUpdateResult out;
    if ((sample.flags & cfg_.required_telemetry_flags) !=
            cfg_.required_telemetry_flags ||
        !std::isfinite(sample.v_mps) || !std::isfinite(sample.omega_radps) ||
        !std::isfinite(sample.power_w) ||
        std::fabs(sample.v_mps) > cfg_.max_abs_v_mps ||
        std::fabs(sample.omega_radps) > cfg_.max_abs_omega_radps ||
        std::fabs(sample.power_w) > cfg_.max_abs_power_w) {
        ++status_.telemetry_rejected;
        out.reason = "invalid";
        return out;
    }

    double dt = 0.05;
    if (filter_init_) {
        const uint32_t dt_ms = static_cast<uint32_t>(sample.stm32_ms - last_sample_ms_);
        if (dt_ms == 0U || dt_ms > 1000U) {
            ++status_.telemetry_rejected;
            out.reason = "invalid_timestamp";
            return out;
        }
        dt = static_cast<double>(dt_ms) * 0.001;
    }
    const double alpha = (cfg_.filter_tau_s > 0.0)
                             ? dt / (cfg_.filter_tau_s + dt)
                             : 1.0;
    if (!filter_init_) {
        filtered_v_ = sample.v_mps;
        filtered_omega_ = sample.omega_radps;
        filtered_power_ = sample.power_w;
        filter_init_ = true;
    } else {
        filtered_v_ += alpha * (sample.v_mps - filtered_v_);
        filtered_omega_ += alpha * (sample.omega_radps - filtered_omega_);
        filtered_power_ += alpha * (sample.power_w - filtered_power_);
    }
    last_sample_ms_ = sample.stm32_ms;

    out = estimator_.update(filtered_v_, filtered_omega_, filtered_power_);
    if (out.accepted) {
        ++status_.rls_accepted;
        status_.dirty = true;
        maybe_persist(sample.stm32_ms);
    } else {
        ++status_.rls_rejected;
    }
    return out;
}

PowerIdentStatus PowerIdentService::status() const
{
    return status_;
}

} // namespace power_ident
} // namespace chassis
