#ifndef slic3r_GCode_NonPlanarEndpoint_hpp_
#define slic3r_GCode_NonPlanarEndpoint_hpp_
// SPDX-License-Identifier: AGPL-3.0-or-later
#include "NonPlanarTopPlanner.hpp"
#include "../Point.hpp"

namespace Slic3r { namespace GCode { namespace NonPlanar {
// The planner starts/ends at unscaled integer input XY. Point::new_scale()
// truncates floating-point coordinates; the round trip can lose 0.000001 mm.
// Keep the exact original Point only when the planned endpoint has not moved.
inline std::optional<Slic3r::Point> exact_plan_endpoint(const Point &planned,
    const Slic3r::Point &original, double nominal_z)
{
    constexpr double epsilon = 1e-9; // 1000x smaller than a scaled XY unit.
    if (!finite(planned.xyz) || !std::isfinite(nominal_z) || !std::isfinite(planned.height_fraction) ||
        std::abs(planned.xyz.x - unscaled<double>(original.x())) > epsilon ||
        std::abs(planned.xyz.y - unscaled<double>(original.y())) > epsilon ||
        std::abs(planned.xyz.z - nominal_z) > epsilon ||
        std::abs(planned.height_fraction - 1.) > epsilon)
        return std::nullopt;
    return original;
}
}}}
#endif
