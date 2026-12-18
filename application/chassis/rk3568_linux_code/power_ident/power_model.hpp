#pragma once

#include <cstdint>

namespace chassis {
namespace power_ident {

/**
 * Document 6-term steady-state chassis power model:
 *   P[W] = c0 + c5*|v| + c6*|omega| + c7*v^2 + c8*omega^2 + c11*|v*omega|
 * v [m/s], omega [rad/s].
 */
struct PowerModel6 {
    double c0 = 0.0;
    double c5 = 0.0;
    double c6 = 0.0;
    double c7 = 0.0;
    double c8 = 0.0;
    double c11 = 0.0;

    static PowerModel6 default_placeholder();
    bool valid(double max_abs = 1e6) const;
    double predict(double v, double omega) const;
    double l1_change(const PowerModel6& other) const;
};

} // namespace power_ident
} // namespace chassis
