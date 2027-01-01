#ifndef slic3r_GCode_NonPlanarRegionOrder_hpp_
#define slic3r_GCode_NonPlanarRegionOrder_hpp_
// SPDX-License-Identifier: AGPL-3.0-or-later
// Experimental transaction planning; NOT connected to production output.
// Uses the same current-layer/head collision code as the existing native contour path.
#include "NonPlanarInventory.hpp"
#include <numeric>
#include <string>
namespace Slic3r { namespace GCode { namespace NonPlanar {

struct RegionLine { std::size_t id; std::vector<XYZ> points; double width; };
struct RegionCommand {
    XYZ a,b;
    bool extruding;
    std::size_t id;
    double width, volume; // material volume, not filament E
};
struct RegionOptions {
    double nominal_z, floor_z, min_height, max_drop, max_slope;
    double clearance_z, machine_max_z;
    std::size_t vertex_limit=20000;
    std::size_t line_limit=256;
};
struct RegionPlan {
    bool accepted=false;
    std::string reason;
    std::vector<RegionCommand> commands;
    double xy_length=0., variable_z_length=0., volume=0.;
};
inline bool region_same(XYZ a,XYZ b) {return a.x==b.x&&a.y==b.y&&a.z==b.z;}
inline bool region_snap(double v) {
    return std::isfinite(v) && std::abs(v-std::round(v*1000.)/1000.)<1e-8;
}
inline double region_length(XYZ a, XYZ b){return std::hypot(b.x-a.x,b.y-a.y);}
inline bool region_point(XYZ p){return region_snap(p.x)&&region_snap(p.y)&&region_snap(p.z);}

// Input must be a complete set of independently verified original XY lines,
// with sampled surface Z and the actual planar support floor. None of the
// input's deposited XY segments are duplicated, omitted or shifted. A simple
// single-valley profile may be split exactly at one original sample; both
// branches run monotonically uphill. More complicated profiles are deferred.
// Caller must verify full source roof+support and machine XY bounds on each
// segment, including the continuous interpolated profile and rounded coords.
template<class GeometryCert>
RegionPlan plan_region_low_first(const std::vector<RegionLine> &lines,
    const HeadEnvelope &head,const Beads &committed,const RegionOptions &o,
    XYZ entry,XYZ exit,GeometryCert &&geometry,
    bool low_first=true) // false only for deterministic diagnostic comparison
{
    const auto fail=[](const char *why){return RegionPlan{false,why,{}};};
    if(!committed.known||!committed.tops_at_or_below(o.nominal_z)||!valid_head(head)||
       !region_point(entry)||!region_point(exit)||entry.z!=o.nominal_z||exit.z!=o.nominal_z||
       !region_snap(o.nominal_z)||!region_snap(o.floor_z)||!region_snap(o.clearance_z)||
       !std::isfinite(o.min_height)||o.min_height<=0||
       !std::isfinite(o.max_drop)||o.max_drop<=0||
       !std::isfinite(o.max_slope)||o.max_slope<=0||
       !std::isfinite(o.machine_max_z)||o.floor_z+o.min_height>o.nominal_z||
       o.clearance_z<=o.nominal_z||o.clearance_z>o.machine_max_z||
       lines.empty()||lines.size()>o.line_limit)return fail("invalid_region");
    struct Stroke {std::size_t id,ordinal;double width;std::vector<XYZ> p;};
    std::vector<Stroke> strokes;
    double expected_length=0,expected_volume=0;
    std::size_t nv=0;
    std::optional<XY> axis;
    std::vector<double> tracks;
    for(std::size_t j=0;j<lines.size();++j){
        const auto &l=lines[j];
        if(l.points.size()<2||!std::isfinite(l.width)||l.width<o.nominal_z-o.floor_z||l.width>5||
           l.points.size()>o.vertex_limit-nv)return fail("invalid_line");
        for(std::size_t k=0;k<j;++k)if(lines[k].id==l.id)return fail("duplicate_line_id");
        nv+=l.points.size();
        // First native transaction only supports one parallel infill family.
        // Reject crossing, coincident or non-monotone lines; do not merge islands.
        const auto first=l.points.front(),last=l.points.back();
        const double L=region_length(first,last);
        if(!std::isfinite(L)||L<.1)return fail("short_line");
        const XY u{(last.x-first.x)/L,(last.y-first.y)/L};
        if(!axis)axis=u;
        if(std::abs(u.x*axis->y-u.y*axis->x)>.0001)return fail("nonparallel_lines");
        const double track=-axis->y*first.x+axis->x*first.y;
        for(double q:tracks)if(std::abs(track-q)<.003)return fail("overlapping_lines");
        tracks.push_back(track);
        double minz=o.nominal_z;
        for(auto p:l.points){
            if(!region_point(p)||std::abs((p.x-first.x)*u.y-(p.y-first.y)*u.x)>.002||p.z>o.nominal_z||p.z<o.floor_z+o.min_height-1e-8||
               p.z<o.nominal_z-o.max_drop-1e-8)return fail("height_or_rounding");
            minz=std::min(minz,p.z);
        }
        // Every segment exactly once, actual rounded XY and Z. Simpson integral
        // is exact for the quadratic rounded-rectangle area at linear height.
        const auto seg_volume=[&](XYZ a,XYZ b){
            const double ga=a.z-o.floor_z,gb=b.z-o.floor_z;
            return region_length(a,b)*(bead_area(l.width,ga)+4*bead_area(l.width,(ga+gb)*.5)+bead_area(l.width,gb))/6;
        };
        for(std::size_t i=1;i<l.points.size();++i){
            const auto a=l.points[i-1],b=l.points[i];
            const double len=region_length(a,b);
            if(!std::isfinite(len)||len<=1e-8||(b.x-a.x)*u.x+(b.y-a.y)*u.y<=0||
               std::abs(a.z-b.z)>len*o.max_slope+1e-8||
               geometry(a,b,l.width,true)!=Clearance::clear)return fail("geometry_support");
            expected_length+=len;expected_volume+=seg_volume(a,b);
        }
        std::size_t lo=0,hi=l.points.size()-1;
        while(lo<l.points.size()&&l.points[lo].z>minz)++lo;
        while(hi>lo&&l.points[hi].z>minz)--hi;
        // The entire valley minimum must be contiguous. Detect multi-valley
        // paths and never pretend their individual segments are monotone.
        for(std::size_t i=lo;i<=hi;++i)if(l.points[i].z!=minz)return fail("multiple_valleys");
        const std::size_t split=lo==0?0:hi+1==l.points.size()?hi:lo+(hi-lo)/2;
        for(std::size_t i=split;i>0;--i)if(l.points[i-1].z<l.points[i].z)return fail("nonmonotone");
        for(std::size_t i=split+1;i<l.points.size();++i)if(l.points[i].z<l.points[i-1].z)return fail("nonmonotone");
        if(split>0){
            Stroke s{l.id,strokes.size(),l.width,{}};
            for(std::size_t i=split+1;i>0;--i)s.p.push_back(l.points[i-1]);
            strokes.push_back(std::move(s));
        }
        if(split+1<l.points.size()){
            Stroke s{l.id,strokes.size(),l.width,{}};
            for(std::size_t i=split;i<l.points.size();++i)s.p.push_back(l.points[i]);
            strokes.push_back(std::move(s));
        }
    }
    if(!std::isfinite(expected_volume)||expected_volume<=0||strokes.empty())return fail("invalid_volume");
    if(low_first)std::stable_sort(strokes.begin(),strokes.end(),[](const auto &a,const auto &b){
        if(a.p.front().z!=b.p.front().z)return a.p.front().z<b.p.front().z;
        if(a.p.back().z!=b.p.back().z)return a.p.back().z<b.p.back().z;
        return a.ordinal<b.ordinal;
    });
    // Atomic region transaction. Never mutate the caller's committed inventory.
    Beads occupied=committed;
    RegionPlan result;
    XYZ pos=entry;
    const auto clear=[&](XYZ a,XYZ b,double w,bool e){
        if(region_same(a,b))return true;
        if(!region_point(a)||!region_point(b)||!finite(a)||!finite(b)||
           std::min(a.z,b.z)<o.floor_z+o.min_height-1e-8||
           std::max(a.z,b.z)>o.machine_max_z||
           geometry(a,b,w,e)!=Clearance::clear)return false;
        // No same-strand tip exemption. All pre-existing extrusions (including
        // the immediately contiguous strand) remain in the exact same inventory.
        if(!clear_head(occupied,a,b,head,o.nominal_z,std::min(a.z,b.z)-o.floor_z,false))
            return false;
        return true;
    };
    const auto travel=[&](XYZ q){
        if(region_same(pos,q))return true;
        if(!clear(pos,q,0,false))return false;
        result.commands.push_back({pos,q,false,0,0,0});pos=q;return true;
    };
    const auto goto_point=[&](XYZ q){
        if(region_same(pos,q))return true;
        return travel({pos.x,pos.y,o.clearance_z}) &&
               travel({q.x,q.y,o.clearance_z}) && travel(q);
    };
    for(const auto &s:strokes){
        if(!goto_point(s.p.front()))return fail("blocked_travel");
        for(std::size_t i=1;i<s.p.size();++i){
            const auto a=s.p[i-1],b=s.p[i];
            if(!region_same(pos,a)||!clear(a,b,s.width,true))return fail("blocked_extrusion");
            const double len=region_length(a,b),ga=a.z-o.floor_z,gb=b.z-o.floor_z;
            const double vol=len*(bead_area(s.width,ga)+4*bead_area(s.width,(ga+gb)*.5)+bead_area(s.width,gb))/6;
            if(!std::isfinite(vol)||vol<=0||!occupied.add({a,b,s.width,o.floor_z}))return fail("unknown_inventory");
            result.commands.push_back({a,b,true,s.id,s.width,vol});pos=b;
            result.xy_length+=len;result.volume+=vol;
            if(a.z!=b.z)result.variable_z_length+=len;
        }
    }
    if(!goto_point(exit))return fail("blocked_exit");
    if(!region_same(pos,exit)||std::abs(result.xy_length-expected_length)>1e-7*expected_length||
       std::abs(result.volume-expected_volume)>1e-7*expected_volume)
        return fail("transaction_incomplete");
    // All geometry known and same set of nominal XY segments. The actual
    // volume equals the requested varying-height bead integral (not false
    // conservation of planar volume over a smaller physical gap).
    result.accepted=true;result.reason="verified_region_dryrun";return result;
}
}}}
#endif
