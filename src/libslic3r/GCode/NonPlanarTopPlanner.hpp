#ifndef slic3r_GCode_NonPlanarTopPlanner_hpp_
#define slic3r_GCode_NonPlanarTopPlanner_hpp_

// Experimental, independent geometry stage for a later native G-code integration.
// The caller supplies verified top and support geometry and the current print
// inventory in machine coordinates. Unknown clearance does not permit contouring.
// Inspired by OrcaSlicer's ZAA concept (PR 12736); independent implementation.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <optional>
#include <vector>

namespace Slic3r { namespace GCode { namespace NonPlanar {

struct XY { double x, y; };
struct XYZ { double x, y, z; };
struct VerticalSample {
    double roof;    // upward-facing model surface, mm
    double support; // exact local supporting top before this extrusion, mm
};
struct Point {
    XYZ xyz;
    double height_fraction;
    double e_fraction; // applies to the segment ending at this vertex
};
struct Options {
    double nominal_z;
    double layer_height;
    double line_width;
    double min_height;
    double max_slope; // rise / run; e.g. tan(20 degrees)
    double step;      // maximum sample spacing in mm
    double endpoint_ramp; // full nominal height at both ends, to preserve travel/wipe assumptions
    std::size_t sample_limit = 20000;
    double endpoint_guard = 0.; // leave the original planar connection beside walls
};
enum class Status { unchanged, changed, unsafe, invalid, ambiguous };
struct Plan {
    Status status;
    std::vector<Point> points;
};
enum class Clearance { blocked, unknown, clear };

inline bool finite(XY p) { return std::isfinite(p.x) && std::isfinite(p.y); }
inline bool finite(XYZ p) { return finite(XY{p.x,p.y}) && std::isfinite(p.z); }
struct Box { XYZ lo, hi; };
inline bool valid(Box b) {
    return finite(b.lo) && finite(b.hi) && b.lo.x<=b.hi.x && b.lo.y<=b.hi.y && b.lo.z<=b.hi.z;
}
inline bool intersects_segment(XYZ a, XYZ b, Box q)
{
    const std::array<double,3> lo{{q.lo.x,q.lo.y,q.lo.z}}, hi{{q.hi.x,q.hi.y,q.hi.z}}, start{{a.x,a.y,a.z}}, end{{b.x,b.y,b.z}};
    double t0=0,t1=1;
    for (std::size_t i=0;i<3;++i) {
        const double delta=end[i]-start[i];
        if (delta==0) {
            if (start[i]<lo[i] || start[i]>hi[i]) return false;
        } else {
            const double enter=(lo[i]-start[i])/delta, exit=(hi[i]-start[i])/delta;
            t0=std::max(t0,std::min(enter,exit));
            t1=std::min(t1,std::max(enter,exit));
            if (t0>t1) return false;
        }
    }
    return true;
}
// Fixed-orientation conservative AABB sweep: use component envelopes (the
// print head, nozzle AND any fixtures excluding the permitted depositing contact).
// Bounding boxes can reject valid paths, but unknown inventory never permits one.
// This is a geometric check only; the true print inventory and calibration must
// be supplied by the production caller, and any allowed deposition contact
// independently verified. Not a guarantee of physical clearance.
inline Clearance sweep_boxes(XYZ a, XYZ b, const std::vector<Box>& tool,
                             const std::vector<Box>& occupied, double margin,
                             bool assembly_verified, bool inventory_verified)
{
    if (!finite(a) || !finite(b) || !std::isfinite(margin) || margin<0 ||
        tool.empty() || !assembly_verified || !inventory_verified)
        return Clearance::unknown;
    for (Box t : tool) if (!valid(t)) return Clearance::unknown;
    for (Box o : occupied) if (!valid(o)) return Clearance::unknown;
    for (Box t : tool) for (Box o : occupied) {
        const Box expanded{{o.lo.x-t.hi.x-margin,o.lo.y-t.hi.y-margin,o.lo.z-t.hi.z-margin},
                           {o.hi.x-t.lo.x+margin,o.hi.y-t.lo.y+margin,o.hi.z-t.lo.z+margin}};
        if (!valid(expanded)) return Clearance::unknown;
        if (intersects_segment(a,b,expanded)) return Clearance::blocked;
    }
    return Clearance::clear;
}
inline double distance(XY a, XY b) { return std::hypot(a.x - b.x, a.y - b.y); }
inline double bead_area(double width, double height)
{
    // Same rounded-rectangle section normally used for extrusion flow calculation.
    return height * (width - (1.0 - 0.78539816339744830962) * height);
}

// Only linear paths with default scarf fractions enter this stage. Return no
// modified path on ambiguity, collision, non-finite values or no improvement.
// Surface callback must supply a unique top-facing hit and independently known
// underlayer. Clearance callback must analyze the full swept tool for each
// segment, including previously deposited paths and all other objects. Both
// callbacks are required; this code never assumes they found free space.
// The production callback must use transactional occupancy: check prior
// planned segments, commit when the entire path is accepted, otherwise roll
// back. It must also check continuous motion, not only vertices.
template<class SurfaceQuery, class ClearanceQuery>
Plan plan_top_path(const std::vector<XY> &xy, const Options &o, SurfaceQuery &&surface, ClearanceQuery &&clearance)
{
    const auto fail = [](Status status) { return Plan{status, {}}; };
    if (xy.size() < 2 || !std::isfinite(o.nominal_z) || !std::isfinite(o.layer_height)
        || !std::isfinite(o.line_width) || !std::isfinite(o.min_height)
        || !std::isfinite(o.max_slope) || !std::isfinite(o.step) || !std::isfinite(o.endpoint_ramp) || !std::isfinite(o.endpoint_guard)
        || !(o.nominal_z > o.layer_height && o.step > 0 && o.min_height > 0
            && o.layer_height >= o.min_height && o.line_width >= o.layer_height
            && o.max_slope > 0 && o.endpoint_ramp >= o.step && o.endpoint_guard >= 0 && o.sample_limit > 1))
        return fail(Status::invalid);
    for (XY p : xy)
        if (!finite(p)) return fail(Status::invalid);

    std::vector<XY> samples;
    std::vector<double> lengths;
    samples.push_back(xy.front());
    lengths.push_back(0);
    for (std::size_t i = 1; i < xy.size(); ++i) {
        const auto a = xy[i - 1], b = xy[i];
        const double len = distance(a, b);
        if (!std::isfinite(len)) return fail(Status::invalid);
        if (len <= 1e-8) continue;
        const double needed = std::ceil(len/o.step);
        if (needed > static_cast<double>(o.sample_limit - samples.size())) return fail(Status::invalid);
        const auto n = static_cast<std::size_t>(needed);
        for (std::size_t j = 1; j <= n; ++j) {
            const double t = double(j) / double(n);
            samples.push_back(XY{a.x+(b.x-a.x)*t, a.y+(b.y-a.y)*t});
            lengths.push_back(lengths.back()+len/double(n));
        }
    }
    if (samples.size() < 2) return fail(Status::unchanged);
    const double nominal_support = o.nominal_z - o.layer_height;
    const double nominal_area = bead_area(o.line_width, o.layer_height);
    const double full_length = lengths.back();
    auto result = Plan{Status::unchanged, {}};
    result.points.reserve(samples.size());
    std::vector<double> gaps;
    gaps.reserve(samples.size());
    bool moved = false;
    for (std::size_t i = 0; i < samples.size(); ++i) {
        const auto p = samples[i];
        const double fade=std::clamp(std::min({1.0,(lengths[i]-o.endpoint_guard)/o.endpoint_ramp,
                (full_length-lengths[i]-o.endpoint_guard)/o.endpoint_ramp}),0.,1.);
        // At an untouched end, the original nominal planar geometry is retained.
        // Transition and lowered vertices still require independently verified
        // geometry and support. This avoids smoothing through the perimeter.
        const std::optional<VerticalSample> s = (fade<=1e-8 && o.endpoint_guard>0)
            ? std::optional<VerticalSample>(VerticalSample{o.nominal_z,nominal_support}) : surface(p);
        if (!s || !std::isfinite(s->roof) || !std::isfinite(s->support))
            return fail(Status::ambiguous);
        // Initial port only targets roofs within the current nominal layer, with
        // a planar underlayer. Don't chase a lower cavity or modify raised features.
        constexpr double ztol = 1e-5;
        if (std::abs(s->support - nominal_support) > ztol ||
            s->roof > o.nominal_z + ztol || s->roof < nominal_support + o.min_height - ztol)
            return fail(Status::ambiguous);
        const double dz = std::clamp(s->roof - o.nominal_z, o.min_height-o.layer_height, 0.0) * std::clamp(fade, 0.0, 1.0);
        const double z = o.nominal_z + dz;
        if (i > 0) {
            const double run = lengths[i] - lengths[i-1];
            if (std::abs(z-result.points.back().xyz.z) > run*o.max_slope + ztol)
                return fail(Status::unsafe);
        }
        const double gap = z-s->support;
        if (!std::isfinite(gap) || gap < o.min_height-ztol || gap > o.layer_height+ztol)
            return fail(Status::unsafe);
        result.points.push_back({{p.x,p.y,z},1.0+dz/o.layer_height,1.0});
        gaps.push_back(gap);
        moved = moved || std::abs(dz) > ztol;
    }
    if (!moved) return fail(Status::unchanged);
    // Flow is the integral of a quadratic cross-section along each segment,
    // with linear interpolation of physical bead height (Simpson's rule exact).
    // We preserve volume per XY length: Prusa's native writer uses XY length.
    for (std::size_t i = 1; i < result.points.size(); ++i) {
        const auto a = result.points[i-1].xyz, b = result.points[i].xyz;
        if (clearance(a,b) != Clearance::clear)
            return fail(Status::unsafe);
        const double ga = gaps[i-1], gb = gaps[i];
        const double average_area = (bead_area(o.line_width,ga)
            +4*bead_area(o.line_width,(ga+gb)*0.5)+bead_area(o.line_width,gb))/6;
        result.points[i].e_fraction = average_area / nominal_area;
    }
    result.status = Status::changed;
    return result;
}

}}} // Slic3r::GCode::NonPlanar
#endif
