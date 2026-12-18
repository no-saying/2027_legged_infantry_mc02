#include "power_model.hpp"

#include <cmath>

namespace chassis {
namespace power_ident {

PowerModel6 PowerModel6::default_placeholder()
{
    // Reference document appendix coefficients; replace after real vehicle
    // identification. Kept non-negative so the online estimator starts valid.
    return PowerModel6{0.218199, 13.085010, 3.755907,
                       7.724018, 0.287786, 4.723325};
}

bool PowerModel6::valid(double max_abs) const
{
    const double vals[6] = {c0, c5, c6, c7, c8, c11};
    for (double v : vals) {
        if (!std::isfinite(v) || v < 0.0 || v > max_abs)
            return false;
    }
    return true;
}

double PowerModel6::predict(double v, double omega) const
{
    if (!std::isfinite(v)) v = 0.0;
    if (!std::isfinite(omega)) omega = 0.0;
    const double av = std::fabs(v);
    const double aw = std::fabs(omega);
    const double p = c0 + c5 * av + c6 * aw + c7 * v * v +
                     c8 * omega * omega + c11 * av * aw;
    return std::isfinite(p) ? p : 0.0;
}

double PowerModel6::l1_change(const PowerModel6& other) const
{
    return std::fabs(c0 - other.c0) + std::fabs(c5 - other.c5) +
           std::fabs(c6 - other.c6) + std::fabs(c7 - other.c7) +
           std::fabs(c8 - other.c8) + std::fabs(c11 - other.c11);
}

} // namespace power_ident
} // namespace chassis
