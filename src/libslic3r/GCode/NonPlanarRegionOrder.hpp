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
    std::size_t raised_rows=0;
    double max_raise=0.;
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
// A raise-only row correction is permitted solely when its entire stroke/travel
// transaction is certified and its actual gap stays between the requested roof
// and the nominal baseline; no clearance or nozzle tolerance is relaxed.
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
    double expected_length=0,expected_volume=0,nominal_volume=0;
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
            if(committed.centerline_crossing(a,b))return fail("existing_centerline");
            expected_length+=len;expected_volume+=seg_volume(a,b);
            nominal_volume+=len*bead_area(l.width,o.nominal_z-o.floor_z);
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
    // Keep both halves of each original row together. Raising one half only
    // would leave a discontinuity at its shared valley endpoint.
    std::vector<std::vector<Stroke>> rows;
    for(auto &stroke:strokes){
        if(rows.empty()||rows.back().front().id!=stroke.id)rows.push_back({});
        rows.back().push_back(std::move(stroke));
    }
    if(low_first)std::stable_sort(rows.begin(),rows.end(),[](const auto &a,const auto &b){
        if(a.front().p.front().z!=b.front().p.front().z)return a.front().p.front().z<b.front().p.front().z;
        return a.front().ordinal<b.front().ordinal;
    });
    struct Trial {Beads occupied;RegionPlan result;XYZ pos;};
    Trial all{committed,{},entry};
    const auto motion=[&](Trial &t,XYZ a,XYZ b,double w,bool e){
        if(region_same(a,b))return Clearance::clear;
        if(!region_point(a)||!region_point(b)||!finite(a)||!finite(b)||
           std::min(a.z,b.z)<o.floor_z+o.min_height-1e-8||
           std::max(a.z,b.z)>o.machine_max_z)return Clearance::unknown;
        const auto g=geometry(a,b,w,e);
        if(g!=Clearance::clear)return g;
        return clear_head(t.occupied,a,b,head,o.nominal_z,std::min(a.z,b.z)-o.floor_z,false)?
            Clearance::clear:Clearance::blocked;
    };
    const auto travel=[&](Trial &t,XYZ q){
        if(region_same(t.pos,q))return Clearance::clear;
        const auto c=motion(t,t.pos,q,0,false);
        if(c!=Clearance::clear)return c;
        t.result.commands.push_back({t.pos,q,false,0,0,0});t.pos=q;return Clearance::clear;
    };
    const auto goto_point=[&](Trial &t,XYZ q){
        if(region_same(t.pos,q))return Clearance::clear;
        auto c=travel(t,{t.pos.x,t.pos.y,o.clearance_z});
        if(c!=Clearance::clear)return c;
        c=travel(t,{q.x,q.y,o.clearance_z});
        if(c!=Clearance::clear)return c;
        return travel(t,q);
    };
    const auto attempt=[&](const std::vector<Stroke> &row,int um,Trial &t){
        const auto raise=[&](XYZ p){p.z=std::min(o.nominal_z,std::round(p.z*1000.+um)/1000.);return p;};
        for(const auto &s:row){
            auto c=goto_point(t,raise(s.p.front()));if(c!=Clearance::clear)return c;
            for(std::size_t i=1;i<s.p.size();++i){
                const auto a=raise(s.p[i-1]),b=raise(s.p[i]);
                if(!region_same(t.pos,a))return Clearance::unknown;
                c=motion(t,a,b,s.width,true);
                if(c!=Clearance::clear)return c;
                const double len=region_length(a,b),ga=a.z-o.floor_z,gb=b.z-o.floor_z;
                const double vol=len*(bead_area(s.width,ga)+4*bead_area(s.width,(ga+gb)*.5)+bead_area(s.width,gb))/6;
                if(!std::isfinite(vol)||vol<=0||!t.occupied.add({a,b,s.width,o.floor_z}))return Clearance::unknown;
                t.result.commands.push_back({a,b,true,s.id,s.width,vol});t.pos=b;
                t.result.xy_length+=len;t.result.volume+=vol;
                if(a.z!=b.z)t.result.variable_z_length+=len;
            }
        }
        return Clearance::clear;
    };
    for(const auto &row:rows){
        Trial best{all.occupied,{},all.pos};
        auto c=attempt(row,0,best);
        int raised=0;
        if(c!=Clearance::clear){
            if(c==Clearance::unknown||!low_first)return fail(c==Clearance::unknown?"unknown_row":"blocked_row_order");
            // Nominal baseline is the strongest permitted correction. Test
            // it first; if even baseline cannot be certified, reject region.
            int hi=int(std::llround((o.nominal_z-row.front().p.front().z)*1000.));
            if(hi<=0)return fail("blocked_nominal_row");
            best=Trial{all.occupied,{},all.pos};
            c=attempt(row,hi,best);
            if(c!=Clearance::clear)return fail(c==Clearance::unknown?"unknown_row":"blocked_nominal_row");
            int lo=0;
            // Each bisection result is independently verified. Monotonicity
            // is not a proof of safety: retain only the last actual clear
            // trial, both row halves and all travels rechecked.
            while(hi-lo>1){
                const int mid=lo+(hi-lo)/2;
                Trial candidate{all.occupied,{},all.pos};
                c=attempt(row,mid,candidate);
                if(c==Clearance::unknown)return fail("unknown_row");
                if(c==Clearance::clear){hi=mid;best=std::move(candidate);}
                else lo=mid;
            }
            raised=hi;
        }
        all.occupied=std::move(best.occupied);all.pos=best.pos;
        all.result.commands.insert(all.result.commands.end(),best.result.commands.begin(),best.result.commands.end());
        all.result.xy_length+=best.result.xy_length;
        all.result.variable_z_length+=best.result.variable_z_length;
        all.result.volume+=best.result.volume;
        if(raised){++all.result.raised_rows;all.result.max_raise=std::max(all.result.max_raise,double(raised)/1000.);}
    }
    if(goto_point(all,exit)!=Clearance::clear)return fail("blocked_exit");
    auto &result=all.result;
    if(!region_same(all.pos,exit)||std::abs(result.xy_length-expected_length)>1e-7*expected_length||
       result.volume<expected_volume-1e-7*expected_volume||result.volume>nominal_volume+1e-7*nominal_volume)
        return fail("transaction_incomplete");
    // All XY edges preserved; volume integrates the final independently
    // certified height field, never larger than the original planar baseline.
    result.accepted=true;result.reason="verified_region_dryrun";return result;
}
}}}
#endif
