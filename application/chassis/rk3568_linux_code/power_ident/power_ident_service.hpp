#pragma once

#include "model_store.hpp"
#include "rls_estimator.hpp"
#include <cstdint>
#include <string>

namespace chassis {
namespace power_ident {

struct PowerTelemetry {
    uint32_t stm32_ms = 0;
    double v_mps = 0.0;
    double omega_radps = 0.0;
    double power_w = 0.0;
    /* POWER_TELEM.flags: bit0 v valid, bit1 omega valid, bit2 power valid */
    uint16_t flags = 0U;
};

struct PowerIdentConfig {
    RlsConfig rls;
    double filter_tau_s = 0.3;       /* low-pass for v/omega/power */
    double max_abs_v_mps = 10.0;
    double max_abs_omega_radps = 30.0;
    double max_abs_power_w = 3000.0;
    uint16_t required_telemetry_flags = 0x0007U;
    bool enable_persistence = true;
    std::string store_directory;
    uint64_t config_hash = 0;
    uint32_t persist_interval_ms = 60000U;
    double persist_min_l1_change = 0.05;
};

struct PowerIdentStatus {
    uint64_t telemetry_total = 0;
    uint64_t telemetry_rejected = 0;
    uint64_t rls_accepted = 0;
    uint64_t rls_rejected = 0;
    uint64_t persist_saves = 0;
    uint64_t persist_failures = 0;
    bool loaded_from_store = false;
    bool dirty = false;
};

class PowerIdentService {
public:
    explicit PowerIdentService(const PowerIdentConfig& config);

    /* Load a validated semi-persistent model; returns false if none/invalid. */
    bool load_persisted();
    /* Process one POWER_TELEM sample (20 Hz nominal). */
    RlsUpdateResult on_telemetry(const PowerTelemetry& sample);
    /* Force save current model to the two-slot store. */
    bool save_now();
    /* Revert to built-in placeholder model and reset covariance. */
    void use_default_model();

    const PowerModel6& model() const { return estimator_.model(); }
    const RlsEstimator& estimator() const { return estimator_; }
    PowerIdentStatus status() const;
    const PowerIdentConfig& config() const { return cfg_; }

private:
    void maybe_persist(uint32_t now_ms);

    PowerIdentConfig cfg_;
    RlsEstimator estimator_;
    ModelStore store_;
    bool filter_init_ = false;
    double filtered_v_ = 0.0;
    double filtered_omega_ = 0.0;
    double filtered_power_ = 0.0;
    uint32_t last_sample_ms_ = 0;
    uint32_t last_persist_check_ms_ = 0;
    bool persist_check_init_ = false;
    PowerModel6 last_saved_model_;
    PowerIdentStatus status_;
};

} // namespace power_ident
} // namespace chassis
