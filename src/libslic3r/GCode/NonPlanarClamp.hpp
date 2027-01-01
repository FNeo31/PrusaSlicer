#ifndef slic3r_GCode_NonPlanarClamp_hpp_
#define slic3r_GCode_NonPlanarClamp_hpp_
// SPDX-License-Identifier: AGPL-3.0-or-later
#include "NonPlanarTopPlanner.hpp"

namespace Slic3r { namespace GCode { namespace NonPlanar {

// A second, strictly raising-only attempt for a previously geometry-valid top
// path. Baseline=no contouring (nominal Z). For each segment, find a verified
// safe height between the desired contour and baseline. There is NO numerical
// penetration allowance and NO exemption for the nozzle's first millimetre.
// This helper assumes the current-layer occupancy never extends above the
// nominal baseline. It still checks every final segment again; the native
// caller must additionally replay the entire path with its same-strand/material
// inventory before emission. Unknown clearance always fails atomically.
template<class CurrentClearance>
Plan clamp_top_to_baseline(const Plan &desired,const Options &o,CurrentClearance &&clearance)
{
    const auto fail=[](Status s){return Plan{s,{}};};
    const auto &src=desired.points;
    if(desired.status!=Status::changed||src.size()<2||!std::isfinite(o.nominal_z)||
       !std::isfinite(o.layer_height)||!std::isfinite(o.line_width)||!std::isfinite(o.min_height)||
       !std::isfinite(o.max_slope)||o.layer_height<o.min_height||o.min_height<=0||
       o.line_width<o.layer_height||o.max_slope<=0)return fail(Status::invalid);
    const double floor=o.nominal_z-o.layer_height;
    const double nominal_area=bead_area(o.line_width,o.layer_height);
    if(!std::isfinite(nominal_area)||nominal_area<=0)return fail(Status::invalid);
    constexpr double eps=1e-8;
    std::vector<double> raised;raised.reserve(src.size());
    for(const auto &q:src){
        if(!finite(q.xyz)||q.xyz.z<floor+o.min_height-eps||q.xyz.z>o.nominal_z+eps)
            return fail(Status::invalid);
        raised.push_back(q.xyz.z);
    }
    if(std::abs(raised.front()-o.nominal_z)>eps||std::abs(raised.back()-o.nominal_z)>eps)
        return fail(Status::invalid);
    bool corrected=false;
    for(std::size_t i=1;i<src.size();++i){
        const XYZ a=src[i-1].xyz,b=src[i].xyz;
        const auto lift=[&](XYZ p,double f){p.z+=(o.nominal_z-p.z)*f;return p;};
        const auto baseline=clearance(lift(a,1.),lift(b,1.));
        if(baseline!=Clearance::clear)return fail(baseline==Clearance::unknown?Status::ambiguous:Status::unsafe);
        const auto request=clearance(a,b);
        if(request==Clearance::unknown)return fail(Status::ambiguous);
        if(request==Clearance::clear)continue;
        double lo=0.,hi=1.;
        for(int iter=0;iter<12;++iter){
            const double mid=(lo+hi)*.5;
            const auto v=clearance(lift(a,mid),lift(b,mid));
            if(v==Clearance::unknown)return fail(Status::ambiguous);
            if(v==Clearance::clear)hi=mid;else lo=mid;
        }
        // Upper (clear) bound, plus 0.001 mm upward reserve for Z writer rounding.
        // Never exceed or alter the original nominal baseline.
        constexpr double z_rounding_reserve=.001;
        raised[i-1]=std::max(raised[i-1],std::min(o.nominal_z,lift(a,hi).z+z_rounding_reserve));
        raised[i]=std::max(raised[i],std::min(o.nominal_z,lift(b,hi).z+z_rounding_reserve));
        corrected=true;
    }
    if(!corrected)return desired; // no changes whatsoever to an already clear plan
    // Propagate necessary lifts outward: raising only, never increasing the
    // existing maximum slope. A forward and reverse pass gives the minimal
    // Lipschitz majorant of the verified segment endpoint floors.
    std::vector<double> lengths(src.size(),0.);
    for(std::size_t i=1;i<src.size();++i){
        lengths[i]=std::hypot(src[i].xyz.x-src[i-1].xyz.x,src[i].xyz.y-src[i-1].xyz.y);
        if(!std::isfinite(lengths[i])||lengths[i]<=eps)return fail(Status::invalid);
        raised[i]=std::max(raised[i],raised[i-1]-lengths[i]*o.max_slope);
    }
    for(std::size_t i=src.size()-1;i>0;--i)
        raised[i-1]=std::max(raised[i-1],raised[i]-lengths[i]*o.max_slope);
    Plan result=desired;
    bool still_nonplanar=false;
    for(std::size_t i=0;i<src.size();++i){
        const double z=raised[i],gap=z-floor;
        if(!std::isfinite(z)||z<src[i].xyz.z-eps||z>o.nominal_z+eps||gap<o.min_height-eps||gap>o.layer_height+eps)
            return fail(Status::unsafe);
        if(i>0&&std::abs(z-raised[i-1])>lengths[i]*o.max_slope+eps)return fail(Status::unsafe);
        result.points[i].xyz.z=z;
        result.points[i].height_fraction=gap/o.layer_height;
        still_nonplanar=still_nonplanar||std::abs(z-o.nominal_z)>1e-5;
    }
    if(!still_nonplanar)return fail(Status::unchanged);
    for(std::size_t i=1;i<src.size();++i){
        const auto a=result.points[i-1].xyz,b=result.points[i].xyz;
        const auto check=clearance(a,b);
        if(check!=Clearance::clear)return fail(check==Clearance::unknown?Status::ambiguous:Status::unsafe);
        const double ga=a.z-floor,gb=b.z-floor;
        const double area=(bead_area(o.line_width,ga)+4*bead_area(o.line_width,(ga+gb)*.5)+bead_area(o.line_width,gb))/6;
        result.points[i].e_fraction=area/nominal_area;
        if(!std::isfinite(result.points[i].e_fraction)||result.points[i].e_fraction<=0||result.points[i].e_fraction>1.+eps)
            return fail(Status::unsafe);
    }
    return result;
}
}}}
#endif
