#ifndef slic3r_GCode_NonPlanarPositiveTexture_hpp_
#define slic3r_GCode_NonPlanarPositiveTexture_hpp_
// SPDX-License-Identifier: AGPL-3.0-or-later
#include "NonPlanarTopPlanner.hpp"
#include "NonPlanarInventory.hpp"

namespace Slic3r { namespace GCode { namespace NonPlanar {

// Experimental positive exterior-top texture geometry, not an enabled G-code
// mode. Positive relief breaks the existing writer invariant that all material
// is at/below nominal Z. A caller must use an atomic whole-layer plan including
// every subsequent extrusion/travel/wipe/end transition and actual current
// material top. This helper alone does not authorize emission.
template<class RequestedRise,class SweptClearance>
Plan plan_positive_top_path(const std::vector<XY> &xy,const Options &o,double max_rise,double max_flow_ratio,
    RequestedRise &&requested,SweptClearance &&clearance)
{
    const auto fail=[](Status s){return Plan{s,{}};};
    if(xy.size()<2||!std::isfinite(o.nominal_z)||!std::isfinite(o.layer_height)||!std::isfinite(o.line_width)||
       !std::isfinite(o.step)||!std::isfinite(o.endpoint_guard)||!std::isfinite(o.endpoint_ramp)||!std::isfinite(o.max_slope)||
       !std::isfinite(max_rise)||!std::isfinite(max_flow_ratio)||o.layer_height<=0||o.step<=0||o.endpoint_guard<0||o.endpoint_ramp<o.step||
       o.max_slope<=0||o.sample_limit<2||o.line_width<o.layer_height||max_rise<=0||max_flow_ratio<=1.)return fail(Status::invalid);
    // Limited to a quarter of the layer and a valid rounded-rectangle section.
    const double rise_limit=std::min({max_rise,o.layer_height*.25,o.line_width-o.layer_height});
    if(!std::isfinite(rise_limit)||rise_limit<=0)return fail(Status::invalid);
    std::vector<XY> samples{xy.front()};std::vector<double> lengths{0.};
    if(!finite(xy.front()))return fail(Status::invalid);
    for(size_t i=1;i<xy.size();++i){const XY a=xy[i-1],b=xy[i];if(!finite(b))return fail(Status::invalid);const double len=distance(a,b);if(!std::isfinite(len))return fail(Status::invalid);if(len<=1e-8)continue;
        const double needed=std::ceil(len/o.step);if(needed>double(o.sample_limit-samples.size()))return fail(Status::invalid);const size_t n=size_t(needed);
        for(size_t j=1;j<=n;++j){const double t=double(j)/n;samples.push_back({a.x+(b.x-a.x)*t,a.y+(b.y-a.y)*t});lengths.push_back(lengths.back()+len/n);}}
    if(samples.size()<2)return fail(Status::unchanged);
    const double total=lengths.back(),nom_area=bead_area(o.line_width,o.layer_height);Plan out{Status::changed,{}};out.points.reserve(samples.size());
    bool moved=false;
    for(size_t i=0;i<samples.size();++i){const auto p=samples[i];const auto height=requested(p);if(!height||!std::isfinite(*height)||*height<0)return fail(Status::ambiguous);
        const double fade=std::clamp(std::min({1.,(lengths[i]-o.endpoint_guard)/o.endpoint_ramp,(total-lengths[i]-o.endpoint_guard)/o.endpoint_ramp}),0.,1.);
        const double rise=std::min(*height,rise_limit)*fade,z=o.nominal_z+rise,h=o.layer_height+rise;
        if(i&&std::abs(z-out.points.back().xyz.z)>(lengths[i]-lengths[i-1])*o.max_slope+1e-8)return fail(Status::unsafe);
        out.points.push_back({{p.x,p.y,z},h/o.layer_height,1.});moved=moved||rise>1e-5;
    }
    if(!moved)return fail(Status::unchanged);
    for(size_t i=1;i<out.points.size();++i){const auto a=out.points[i-1].xyz,b=out.points[i].xyz;
        if(clearance(a,b)!=Clearance::clear)return fail(Status::unsafe);
        const double ha=o.layer_height+a.z-o.nominal_z,hb=o.layer_height+b.z-o.nominal_z;
        const double ratio=(bead_area(o.line_width,ha)+4*bead_area(o.line_width,(ha+hb)*.5)+bead_area(o.line_width,hb))/6/nom_area;
        if(!std::isfinite(ratio)||ratio<1.-1e-8||ratio>max_flow_ratio+1e-8)return fail(Status::unsafe);
        out.points[i].e_fraction=ratio;
    }
    return out;
}

// Travel candidate before and after a raised extrusion. The actual highest
// printed material (not nominal slice height) is the supplied bound. Every
// lift, XY traversal, and descent is checked, so a safe high XY move cannot
// excuse an unsafe approach to the next start. No direct nominal-Z traverse
// is permitted after a positive path. No writer mutation occurs here.
inline std::optional<std::array<XYZ,4>> positive_guarded_travel(const Beads &material,
    const HeadEnvelope &head,XYZ from,XYZ to,double highest_material,double floor_z,double machine_z_limit)
{
    if(!material.known||!finite(from)||!finite(to)||!std::isfinite(highest_material)||!std::isfinite(floor_z)||
       !std::isfinite(machine_z_limit)||!valid_head(head)||!material.tops_at_or_below(highest_material))return {};
    const double lift=std::max({from.z,to.z,highest_material+head.margin+.002});
    if(lift>machine_z_limit||lift<floor_z)return {};
    const std::array<XYZ,4> moves{from,XYZ{from.x,from.y,lift},XYZ{to.x,to.y,lift},to};
    for(size_t i=1;i<moves.size();++i){const auto a=moves[i-1],b=moves[i];const double gap=std::min(a.z,b.z)-floor_z;
        if(!clear_head(material,a,b,head,highest_material,gap))return {};}
    return moves;
}
}}}
#endif
