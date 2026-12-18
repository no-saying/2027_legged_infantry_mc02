#pragma once

#include "power_model.hpp"
#include <cstdint>
#include <string>
#include <utility>

namespace chassis {
namespace power_ident {

struct StoredModel {
    PowerModel6 model;
    uint64_t config_hash = 0;
    uint64_t generation = 0;
    uint64_t timestamp_ms = 0;
    uint64_t sample_count = 0;
    double rolling_rmse_w = 0.0;
};

struct ModelStoreConfig {
    std::string directory;
    uint64_t config_hash = 0;
    std::string file_prefix = "power_model";
    double max_coefficient = 1.0e6;
};

/** Semi-persistent two-slot model store with CRC32, atomic rename and
 *  configuration-hash validation. */
class ModelStore {
public:
    explicit ModelStore(ModelStoreConfig config);

    bool save(StoredModel entry, StoredModel* saved = nullptr,
              std::string* error = nullptr);
    bool load(StoredModel& out, std::string* error = nullptr) const;

    std::pair<std::string, std::string> slot_paths() const;
    static uint64_t fnv1a64(const std::string& text);

private:
    bool load_slot(const std::string& path, StoredModel& out,
                   std::string* error) const;
    static std::string slot_error(const std::string& path,
                                  const std::string& why);

    ModelStoreConfig cfg_;
};

} // namespace power_ident
} // namespace chassis
