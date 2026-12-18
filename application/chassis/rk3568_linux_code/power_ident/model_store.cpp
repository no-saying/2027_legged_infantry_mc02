#include "model_store.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <fcntl.h>
#include <unistd.h>
#include <vector>

namespace chassis {
namespace power_ident {
namespace {

constexpr uint32_t kMagic = 0x50494431U; /* "PID1" little-endian */
constexpr uint16_t kFormatVersion = 1U;
constexpr std::size_t kSerializedSize = 100U;

uint32_t crc32_ieee(const uint8_t* data, std::size_t len)
{
    uint32_t crc = 0xFFFFFFFFU;
    for (std::size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            const uint32_t mask = (crc & 1U) ? 0xEDB88320U : 0U;
            crc = (crc >> 1U) ^ mask;
        }
    }
    return ~crc;
}

void put_u16(std::vector<uint8_t>& b, uint16_t v)
{
    b.push_back(static_cast<uint8_t>(v & 0xFFU));
    b.push_back(static_cast<uint8_t>((v >> 8U) & 0xFFU));
}

void put_u32(std::vector<uint8_t>& b, uint32_t v)
{
    for (int i = 0; i < 4; ++i)
        b.push_back(static_cast<uint8_t>((v >> (8 * i)) & 0xFFU));
}

void put_u64(std::vector<uint8_t>& b, uint64_t v)
{
    for (int i = 0; i < 8; ++i)
        b.push_back(static_cast<uint8_t>((v >> (8 * i)) & 0xFFU));
}

void put_double(std::vector<uint8_t>& b, double v)
{
    uint64_t bits = 0;
    static_assert(sizeof(bits) == sizeof(v), "double size");
    std::memcpy(&bits, &v, sizeof(bits));
    put_u64(b, bits);
}

uint16_t get_u16(const uint8_t* p)
{
    return static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8U));
}

uint32_t get_u32(const uint8_t* p)
{
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8U) |
           (static_cast<uint32_t>(p[2]) << 16U) |
           (static_cast<uint32_t>(p[3]) << 24U);
}

uint64_t get_u64(const uint8_t* p)
{
    uint64_t v = 0;
    for (int i = 0; i < 8; ++i)
        v |= static_cast<uint64_t>(p[i]) << (8 * i);
    return v;
}

double get_double(const uint8_t* p)
{
    const uint64_t bits = get_u64(p);
    double v = 0.0;
    std::memcpy(&v, &bits, sizeof(v));
    return v;
}

bool write_atomic(const std::string& path, const std::vector<uint8_t>& bytes)
{
    const std::string tmp = path + ".tmp";
    const int fd = ::open(tmp.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd < 0) return false;
    std::size_t offset = 0;
    while (offset < bytes.size()) {
        const ssize_t n = ::write(fd, bytes.data() + offset,
                                  bytes.size() - offset);
        if (n <= 0) {
            ::close(fd);
            ::unlink(tmp.c_str());
            return false;
        }
        offset += static_cast<std::size_t>(n);
    }
    if (::fsync(fd) != 0) {
        ::close(fd);
        ::unlink(tmp.c_str());
        return false;
    }
    if (::close(fd) != 0) {
        ::unlink(tmp.c_str());
        return false;
    }
    if (::rename(tmp.c_str(), path.c_str()) != 0) {
        ::unlink(tmp.c_str());
        return false;
    }
    return true;
}

std::vector<uint8_t> serialize(const StoredModel& s)
{
    std::vector<uint8_t> b;
    b.reserve(kSerializedSize);
    put_u32(b, kMagic);
    put_u16(b, kFormatVersion);
    put_u16(b, 0U);
    put_u64(b, s.config_hash);
    put_u64(b, s.generation);
    put_u64(b, s.timestamp_ms);
    put_u64(b, s.sample_count);
    put_double(b, s.rolling_rmse_w);
    put_double(b, s.model.c0);
    put_double(b, s.model.c5);
    put_double(b, s.model.c6);
    put_double(b, s.model.c7);
    put_double(b, s.model.c8);
    put_double(b, s.model.c11);
    const uint32_t crc = crc32_ieee(b.data(), b.size());
    put_u32(b, crc);
    return b;
}

} // namespace

ModelStore::ModelStore(ModelStoreConfig config) : cfg_(std::move(config)) {}

std::pair<std::string, std::string> ModelStore::slot_paths() const
{
    const std::filesystem::path dir(cfg_.directory);
    return {dir / (cfg_.file_prefix + "_a.bin"),
            dir / (cfg_.file_prefix + "_b.bin")};
}

uint64_t ModelStore::fnv1a64(const std::string& text)
{
    uint64_t h = 1469598103934665603ULL;
    for (unsigned char c : text) {
        h ^= static_cast<uint64_t>(c);
        h *= 1099511628211ULL;
    }
    return h;
}

std::string ModelStore::slot_error(const std::string& path,
                                   const std::string& why)
{
    return path + ": " + why;
}

bool ModelStore::load_slot(const std::string& path, StoredModel& out,
                           std::string* error) const
{
    std::ifstream f(path, std::ios::binary);
    if (!f) {
        if (error) *error = slot_error(path, "missing");
        return false;
    }
    std::vector<uint8_t> b((std::istreambuf_iterator<char>(f)),
                           std::istreambuf_iterator<char>());
    if (b.size() != kSerializedSize) {
        if (error) *error = slot_error(path, "bad size");
        return false;
    }
    if (get_u32(b.data()) != kMagic ||
        get_u16(b.data() + 4) != kFormatVersion) {
        if (error) *error = slot_error(path, "bad magic/version");
        return false;
    }
    const uint32_t stored_crc = get_u32(b.data() + b.size() - 4);
    if (stored_crc != crc32_ieee(b.data(), b.size() - 4)) {
        if (error) *error = slot_error(path, "bad crc");
        return false;
    }
    StoredModel s;
    s.config_hash = get_u64(b.data() + 8);
    if (s.config_hash != cfg_.config_hash) {
        if (error) *error = slot_error(path, "config hash mismatch");
        return false;
    }
    s.generation = get_u64(b.data() + 16);
    s.timestamp_ms = get_u64(b.data() + 24);
    s.sample_count = get_u64(b.data() + 32);
    s.rolling_rmse_w = get_double(b.data() + 40);
    s.model.c0 = get_double(b.data() + 48);
    s.model.c5 = get_double(b.data() + 56);
    s.model.c6 = get_double(b.data() + 64);
    s.model.c7 = get_double(b.data() + 72);
    s.model.c8 = get_double(b.data() + 80);
    s.model.c11 = get_double(b.data() + 88);
    if (!s.model.valid(cfg_.max_coefficient)) {
        if (error) *error = slot_error(path, "invalid coefficients");
        return false;
    }
    if (!std::isfinite(s.rolling_rmse_w) || s.rolling_rmse_w < 0.0) {
        if (error) *error = slot_error(path, "invalid rmse");
        return false;
    }
    out = s;
    return true;
}

bool ModelStore::load(StoredModel& out, std::string* error) const
{
    if (cfg_.directory.empty()) {
        if (error) *error = "empty store directory";
        return false;
    }
    const auto paths = slot_paths();
    StoredModel a, b;
    std::string ea, eb;
    const bool ok_a = load_slot(paths.first, a, &ea);
    const bool ok_b = load_slot(paths.second, b, &eb);
    if (ok_a && ok_b) {
        out = (a.generation >= b.generation) ? a : b;
        return true;
    }
    if (ok_a) { out = a; return true; }
    if (ok_b) { out = b; return true; }
    if (error) *error = ea + "; " + eb;
    return false;
}

bool ModelStore::save(StoredModel entry, StoredModel* saved,
                      std::string* error)
{
    if (cfg_.directory.empty()) {
        if (error) *error = "empty store directory";
        return false;
    }
    if (!entry.model.valid(cfg_.max_coefficient)) {
        if (error) *error = "refusing to save invalid model";
        return false;
    }
    if (!std::isfinite(entry.rolling_rmse_w) || entry.rolling_rmse_w < 0.0) {
        if (error) *error = "refusing to save invalid rmse";
        return false;
    }
    entry.config_hash = cfg_.config_hash;

    std::error_code ec;
    std::filesystem::create_directories(cfg_.directory, ec);
    if (ec) {
        if (error) *error = "create directory failed: " + ec.message();
        return false;
    }

    const auto paths = slot_paths();
    StoredModel a, b;
    std::string ea, eb;
    const bool ok_a = load_slot(paths.first, a, &ea);
    const bool ok_b = load_slot(paths.second, b, &eb);

    uint64_t max_gen = 0;
    if (ok_a) max_gen = std::max(max_gen, a.generation);
    if (ok_b) max_gen = std::max(max_gen, b.generation);
    entry.generation = max_gen + 1U;

    /* Overwrite the invalid or older slot; keep the other as fallback. */
    std::string target = paths.first;
    if (ok_a && ok_b) {
        target = (a.generation <= b.generation) ? paths.first : paths.second;
    } else if (ok_b) {
        target = paths.first;
    } else if (ok_a) {
        target = paths.second;
    }

    const std::vector<uint8_t> bytes = serialize(entry);
    if (!write_atomic(target, bytes)) {
        if (error) *error = "atomic write failed: " + target;
        return false;
    }
    if (saved) *saved = entry;
    return true;
}

} // namespace power_ident
} // namespace chassis
