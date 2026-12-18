#include "model_store.hpp"
#include "power_ident_service.hpp"
#include "rls_estimator.hpp"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <random>
#include <string>
#include <algorithm>
#include <vector>

using namespace chassis::power_ident;

namespace {
int g_failures = 0;

#define CHECK(cond) do { \
    if (!(cond)) { \
        std::fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
        ++g_failures; \
    } \
} while (0)

bool close_rel(double a, double b, double rel, double abs_tol = 1e-6)
{
    return std::fabs(a - b) <= std::max(abs_tol, rel * std::max(std::fabs(a), std::fabs(b)));
}

PowerModel6 true_model()
{
    return PowerModel6{20.0, 10.0, 4.0, 3.0, 1.0, 2.0};
}

void feed_model(RlsEstimator& rls, const PowerModel6& truth, int n,
                std::mt19937& rng)
{
    std::uniform_real_distribution<double> uv(-2.0, 2.0);
    std::uniform_real_distribution<double> uw(-1.5, 1.5);
    for (int i = 0; i < n; ++i) {
        double v = uv(rng);
        double w = uw(rng);
        if (std::fabs(v) < 0.15 && std::fabs(w) < 0.2) v = 0.5;
        double p = truth.predict(v, w);
        auto r = rls.update(v, w, p);
        (void)r;
    }
}

void test_rls_convergence_and_forgetting()
{
    RlsConfig cfg;
    cfg.forgetting_factor = 0.995;
    cfg.prior_variance = 1.0e4;
    cfg.enable_rmse_rollback = false;
    RlsEstimator rls(cfg, PowerModel6::default_placeholder());
    std::mt19937 rng(42);
    feed_model(rls, true_model(), 2500, rng);
    const auto& m = rls.model();
    const auto t = true_model();
    std::printf("[converge] c0=%.3f c5=%.3f c6=%.3f c7=%.3f c8=%.3f c11=%.3f accepted=%llu\n",
                m.c0, m.c5, m.c6, m.c7, m.c8, m.c11,
                (unsigned long long)rls.accepted_samples());
    CHECK(close_rel(m.c0, t.c0, 0.08, 1.0));
    CHECK(close_rel(m.c5, t.c5, 0.08, 0.5));
    CHECK(close_rel(m.c7, t.c7, 0.08, 0.5));

    // Change c5 and verify forgetting tracks it.
    PowerModel6 changed = t;
    changed.c5 = 20.0;
    feed_model(rls, changed, 2500, rng);
    const auto& m2 = rls.model();
    std::printf("[forget] c5=%.3f (target 20)\n", m2.c5);
    CHECK(close_rel(m2.c5, 20.0, 0.10, 1.0));
}

void test_gating_and_outlier()
{
    RlsConfig cfg;
    cfg.enable_rmse_rollback = false;
    RlsEstimator rls(cfg, true_model());
    const auto before = rls.model();
    for (int i = 0; i < 100; ++i) {
        auto r = rls.update(0.0, 0.0, 0.0);
        CHECK(!r.accepted);
        CHECK(r.reason == "no_excitation");
    }
    CHECK(rls.model().l1_change(before) == 0.0);

    auto spike = rls.update(1.0, 0.5, 5000.0);
    CHECK(!spike.accepted);
    CHECK(spike.reason == "outlier");

    auto invalid = rls.update(std::nan(""), 0.5, 30.0);
    CHECK(!invalid.accepted);
    CHECK(invalid.reason == "invalid");
}

void test_model_store_dual_slot_and_validation()
{
    const std::string dir = "/tmp/power_ident_test_store";
    std::filesystem::remove_all(dir);
    ModelStoreConfig cfg{dir, 0x123456789ABCDEF0ULL, "power_model", 1.0e6};
    ModelStore store(cfg);
    StoredModel s;
    std::string error;
    CHECK(!store.load(s, &error)); // missing

    StoredModel entry;
    entry.model = PowerModel6{10., 11., 12., 13., 14., 15.};
    entry.timestamp_ms = 1234;
    entry.sample_count = 50;
    entry.rolling_rmse_w = 2.5;
    StoredModel saved;
    CHECK(store.save(entry, &saved, &error));
    CHECK(saved.generation == 1);
    StoredModel loaded;
    CHECK(store.load(loaded, &error));
    CHECK(loaded.generation == 1);
    CHECK(close_rel(loaded.model.c5, 11., 1e-9));
    CHECK(loaded.sample_count == 50);

    // Second save alternates into the other slot, preserving slot A.
    entry.model.c5 = 22.0;
    StoredModel saved2;
    CHECK(store.save(entry, &saved2, &error));
    CHECK(saved2.generation == 2);
    const auto slots = store.slot_paths();
    CHECK(std::filesystem::exists(slots.first));
    CHECK(std::filesystem::exists(slots.second));

    // Corrupt newest slot; loader falls back to older valid slot (gen 1).
    const auto paths = store.slot_paths();
    std::string newest = (saved2.generation % 2 == 1) ? paths.first : paths.second;
    // Determine by reading both generations via load? Find slot by trying read.
    std::ifstream f1(paths.first, std::ios::binary);
    std::vector<char> bytes((std::istreambuf_iterator<char>(f1)),
                            std::istreambuf_iterator<char>());
    // Locate newest by generation field at offset 16 (little endian).
    auto gen_of = [](const std::vector<char>& b) {
        uint64_t g = 0;
        for (int i = 0; i < 8; ++i)
            g |= (uint64_t)(uint8_t)b[16 + i] << (8 * i);
        return g;
    };
    std::ifstream f2(paths.second, std::ios::binary);
    std::vector<char> bytes2((std::istreambuf_iterator<char>(f2)),
                             std::istreambuf_iterator<char>());
    newest = (gen_of(bytes) >= gen_of(bytes2)) ? paths.first : paths.second;
    { std::ofstream bad(newest, std::ios::binary | std::ios::trunc);
      bad << "corrupted"; }
    StoredModel fallback;
    CHECK(store.load(fallback, &error));
    CHECK(fallback.generation == 1);

    // Config hash mismatch rejects.
    ModelStoreConfig wrong{dir, 0xDEADBEEFULL, "power_model", 1.0e6};
    ModelStore wrong_store(wrong);
    CHECK(!wrong_store.load(fallback, &error));

    // Negative coefficient rejected on save.
    StoredModel badmodel;
    badmodel.model = PowerModel6{1., -2., 3., 4., 5., 6.};
    CHECK(!store.save(badmodel, nullptr, &error));
}

void test_service_and_semi_persistence()
{
    const std::string dir = "/tmp/power_ident_test_service";
    std::filesystem::remove_all(dir);
    PowerIdentConfig cfg;
    cfg.store_directory = dir;
    cfg.config_hash = ModelStore::fnv1a64("test-robot-v1");
    cfg.filter_tau_s = 0.0; // exact synthetic samples
    cfg.persist_interval_ms = 200;
    cfg.persist_min_l1_change = 0.0;
    cfg.rls.forgetting_factor = 0.995;
    cfg.rls.enable_rmse_rollback = false;
    PowerIdentService svc(cfg);
    const auto truth = true_model();

    std::mt19937 rng(7);
    std::uniform_real_distribution<double> uv(-2.0, 2.0);
    std::uniform_real_distribution<double> uw(-1.5, 1.5);
    uint32_t t_ms = 1000;
    for (int i = 0; i < 1200; ++i) {
        double v = uv(rng), w = uw(rng);
        if (std::fabs(v) < 0.15 && std::fabs(w) < 0.2) v = 0.5;
        PowerTelemetry s;
        s.stm32_ms = t_ms;
        s.v_mps = v;
        s.omega_radps = w;
        s.power_w = truth.predict(v, w);
        s.flags = 0x0007;
        auto r = svc.on_telemetry(s);
        if (i == 0) CHECK(r.accepted);
        t_ms += 50;
    }
    CHECK(svc.status().rls_accepted > 1000);
    CHECK(svc.save_now());
    CHECK(std::filesystem::exists(dir));

    // New service instance loads the saved model.
    PowerIdentService svc2(cfg);
    CHECK(svc2.status().loaded_from_store);
    CHECK(close_rel(svc2.model().c5, svc.model().c5, 1e-9));
    CHECK(svc2.model().c5 > 7.0 && svc2.model().c5 < 13.0);

    // Invalid telemetry rejected without changing model.
    const auto before = svc2.model();
    PowerTelemetry bad;
    bad.stm32_ms = t_ms + 50;
    bad.flags = 0x0001; // missing omega/power valid
    auto br = svc2.on_telemetry(bad);
    CHECK(!br.accepted);
    CHECK(svc2.model().l1_change(before) == 0.0);
}

} // namespace

int main()
{
    test_rls_convergence_and_forgetting();
    test_gating_and_outlier();
    test_model_store_dual_slot_and_validation();
    test_service_and_semi_persistence();
    if (g_failures == 0) {
        std::printf("ALL POWER_IDENT TESTS PASSED\n");
        return 0;
    }
    std::fprintf(stderr, "%d POWER_IDENT TESTS FAILED\n", g_failures);
    return 1;
}
