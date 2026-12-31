#ifndef slic3r_GCode_NonPlanarCurvedEmitter_hpp_
#define slic3r_GCode_NonPlanarCurvedEmitter_hpp_
// SPDX-License-Identifier: AGPL-3.0-or-later
#include "NonPlanarCurvedShellPlanner.hpp"
#include "NonPlanarInventory.hpp"
#include <deque>

namespace Slic3r { namespace GCode { namespace NonPlanar {
struct CurvedMotion {
    enum class Type { retract, travel_z, travel_xy, unretract, extrude } type;
    XYZ from,to;
    double volume=0, speed=0;
    unsigned shell=0;
    bool perimeter=false;
};
struct CurvedMotionLimits {
    Rect bed; // local nozzle coordinates (actual plate translated into object frame)
    double maximum_z=0, maximum_xy_speed=0, maximum_z_speed=0, maximum_volume_rate=0;
    double travel_clearance=.6, gap_min=.06, gap_max=.3, max_slope=.25;
    double floor_tolerance=.015;
    XY machine_origin{0,0}; // exact translation of object-local to G-code XY
};
struct CertifiedCurvedMotions {
    bool certified=false;
    std::string reason;
    XY machine_origin{0,0};
    std::vector<CurvedMotion> moves;
    double total_volume=0;
};
inline bool near(XYZ a,XYZ b,double tol=1e-7){return std::max({std::abs(a.x-b.x),std::abs(a.y-b.y),std::abs(a.z-b.z)})<=tol;}
inline bool contact_band(const Box &b,const HeadEnvelope &p){
    return b.lo.z<.05&&b.hi.z<=.050001&&std::max({std::abs(b.lo.x),std::abs(b.lo.y),std::abs(b.hi.x),std::abs(b.hi.y)})<=p.nozzle_diameter*.5+.00001;
}
// Sweep all measured tool bands against actual emitted material. No approximation
// by roof slopes or isolated endpoint samples. Only the contiguous recently
// laid strand can touch the nozzle face; the other bands are still checked.
inline bool cap_head_clear(const Beads &existing,XYZ a,XYZ b,const HeadEnvelope &p,double highest,bool recent_contact=false){
    if(!existing.known||!valid_head(p)||!finite(a)||!finite(b)||!std::isfinite(highest))return false;
    for(auto &band:p.bands){
        const double margin=band.lo.z<.6?0.:p.margin;
        if(recent_contact&&contact_band(band,p))continue;
        if(std::min(a.z,b.z)+band.lo.z-margin>=highest+.00001)continue;
        if(!existing.clear(a,b,band,margin))return false;
    }
    return true;
}
// Plan all travel and extrusion commands in memory before invoking a writer.
// This consumes actual emitted planar floor bead paths; a guessed floor or an
// incomplete inventory is rejected. `roof` supplies the exact source mesh top
// for every support/coverage check; no previously computed preview has authority.
template<class Height>
CertifiedCurvedMotions certify_curved_motions(const CurvedCapProposal &p,const HeadEnvelope &head,
        const Beads &actual_floor,XYZ start,const CurvedMotionLimits &lim,Height roof) {
    CertifiedCurvedMotions result;
    auto fail=[&](const char *why){result.moves.clear();result.total_volume=0;result.reason=why;result.certified=false;return result;};
    if(p.state!=CurvedCapProposal::State::geometry_only||p.shells.size()<2||!actual_floor.known||!valid_head(head)||
       !finite(start)||std::abs(start.z-p.floor_z)>.002||!finite(XY{lim.bed.x0,lim.bed.y0})||!finite(XY{lim.bed.x1,lim.bed.y1})||
       !(std::isfinite(lim.maximum_z)&&std::isfinite(lim.maximum_xy_speed)&&std::isfinite(lim.maximum_z_speed)&&std::isfinite(lim.maximum_volume_rate)&&
         lim.maximum_xy_speed>0&&lim.maximum_z_speed>0&&lim.maximum_volume_rate>0&&lim.maximum_z>p.roof_max&&
         lim.travel_clearance>=.3&&lim.gap_min>0&&lim.gap_max>=lim.gap_min&&lim.max_slope>0&&lim.floor_tolerance>=0&&lim.floor_tolerance<=.05)||
       !std::isfinite(p.width)||p.width<=0||!std::isfinite(p.target_volume)||p.target_volume<=0||
       std::abs(p.volume-p.target_volume)/p.target_volume>.08)return fail("unverified source, process bounds or cap material budget");
    // Unknown lower layers cannot collide if the complete assembly's expanded
    // bands are above the tip. Reject a profile whose margin reaches below it.
    for(const auto &b:head.bands)if(b.lo.z-(b.lo.z<.6?0.:head.margin)<-1e-7)return fail("head safety margin reaches below the known material floor");
    const auto floor_top=actual_floor.maximum_top();
    if(!floor_top||std::abs(*floor_top-p.floor_z)>.002||!finite(lim.machine_origin))return fail("floor inventory contains unverified high material");
    // Quantize in machine coordinates exactly as GCodeFormatter (XYZ 3 decimal
    // places) before proving any sweep; avoid a false clearance after rounding.
    auto quant=[](double x){return std::round(x*1000.)/1000.;};
    auto rounded=[&](XYZ q){return XYZ{quant(q.x+lim.machine_origin.x)-lim.machine_origin.x,
        quant(q.y+lim.machine_origin.y)-lim.machine_origin.y,quant(q.z)};};
    if(!near(start,rounded(start),1e-6))return fail("unknown rounded start position");
    result.machine_origin=lim.machine_origin;
    const double safe_z=std::ceil((p.roof_max+lim.travel_clearance)*1000.)/1000.;
    auto in_bounds=[&](XYZ q){return finite(q)&&q.x>=lim.bed.x0&&q.x<=lim.bed.x1&&q.y>=lim.bed.y0&&q.y<=lim.bed.y1&&q.z>=0&&q.z<=lim.maximum_z;};
    if(safe_z>lim.maximum_z||!in_bounds(start))return fail("insufficient safe travel height");
    Beads printed=actual_floor,previous=actual_floor; // only actual deposited material
    XYZ at=start;double highest=p.floor_z;
    const unsigned n=unsigned(p.shells.size());
    auto expected=[&](XY q,unsigned k)->std::optional<double>{auto z=roof(q);if(!z||!std::isfinite(*z))return {};return p.floor_z+double(k)/n*(*z-p.floor_z);};
    auto supported=[&](XY q,unsigned prev){auto z=expected(q,prev);return z&&previous.supports_curved(q,*z,lim.floor_tolerance);};
    auto move=[&](CurvedMotion::Type type,XYZ to,double v,double speed,unsigned layer,bool wall){
        if(!in_bounds(to)||!std::isfinite(v)||!std::isfinite(speed)||v<0||speed<0)return false;
        result.moves.push_back({type,at,to,v,speed,layer,wall});at=to;return true;
    };
    auto travel=[&](XYZ target,unsigned shell){
        if(!move(CurvedMotion::Type::retract,at,0,0,shell,false))return false;
        XYZ up{at.x,at.y,safe_z},above{target.x,target.y,safe_z};
        if(!cap_head_clear(printed,at,up,head,highest)||!move(CurvedMotion::Type::travel_z,up,0,lim.maximum_z_speed,shell,false))return false;
        if(!cap_head_clear(printed,at,above,head,highest)||!move(CurvedMotion::Type::travel_xy,above,0,lim.maximum_xy_speed,shell,false))return false;
        if(!cap_head_clear(printed,at,target,head,highest)||!move(CurvedMotion::Type::travel_z,target,0,lim.maximum_z_speed,shell,false))return false;
        return move(CurvedMotion::Type::unretract,at,0,0,shell,false);
    };
    // Coverage raster is checked against the actual per-shell inventory. Use
    // an interior margin only for rounded corners, and separately require the
    // closed wall path. This catches under-filled regions that a mere volume
    // sum cannot see. Bounds keep checks tractable on common systems.
    auto covers=[&](const Beads &material,unsigned k){
        const double border=p.width*.5,step=std::min(.15,p.width*.3);
        const double x0=p.footprint.x0+border,x1=p.footprint.x1-border,y0=p.footprint.y0+border,y1=p.footprint.y1-border;
        const unsigned nx=unsigned(std::ceil((x1-x0)/step)),ny=unsigned(std::ceil((y1-y0)/step));
        if(!nx||!ny||std::uint64_t(nx+1)*(ny+1)>350000)return false;
        for(unsigned j=0;j<=ny;++j)for(unsigned i=0;i<=nx;++i){XY q{x0+(x1-x0)*i/nx,y0+(y1-y0)*j/ny};auto z=expected(q,k);
            if(!z||!material.supports_curved(q,*z,lim.floor_tolerance))return false;}
        return true;
    };
    if(!covers(actual_floor,0))return fail("actual planar floor lacks continuous support");
    for(unsigned k=1;k<=n;++k){const auto &shell=p.shells[k-1];Beads current;
        if(shell.index!=k||shell.runs.empty()||!shell.runs.front().perimeter||shell.runs.front().spans.empty()||
           !near(shell.runs.front().spans.front().a,shell.runs.front().spans.back().b))return fail("shell perimeter is discontinuous");
        double shell_volume=0;
        for(const auto &run:shell.runs){
            if(run.spans.empty()||!travel(rounded(run.spans.front().a),k))return fail("unverified or obstructed inter-run travel");
            std::deque<Bead> recent; // only local, contiguous contact allowance
            Beads seam; double seam_high=-std::numeric_limits<double>::infinity(), seam_length=0;
            const XYZ seam_start=rounded(run.spans.front().a);
            const bool closed=run.perimeter&&near(seam_start,rounded(run.spans.back().b));
            double recent_length=0;
            for(const auto &original:run.spans){
                CurvedSpan s=original;s.a=rounded(s.a);s.b=rounded(s.b);
                const XY a{s.a.x,s.a.y},b{s.b.x,s.b.y};const double len=distance(a,b);
                if(!near(at,s.a)||!(len>1e-7)||len>.25||!in_bounds(s.b)||!std::isfinite(s.volume)||s.volume<=0||
                   s.height_a<lim.gap_min||s.height_b<lim.gap_min||s.height_a>lim.gap_max||s.height_b>lim.gap_max||
                   std::abs(s.b.z-s.a.z)>lim.max_slope*len+1e-7)return fail("unsafe shell segment or thickness");
                auto z0=expected(a,k),z1=expected(b,k),low0=expected(a,k-1),low1=expected(b,k-1);
                if(!z0||!z1||!low0||!low1||std::abs(*z0-s.a.z)>.002||std::abs(*z1-s.b.z)>.002||
                   std::abs((s.a.z-*low0)-s.height_a)>.002||std::abs((s.b.z-*low1)-s.height_b)>.002)
                    return fail("shell does not follow source or preceding shell");
                const double nx=-(b.y-a.y)/len,ny=(b.x-a.x)/len;
                for(double t:{0.,.5,1.})for(double edge:{-.18*p.width,0.,.18*p.width}){
                    XY q{a.x+(b.x-a.x)*t+nx*edge,a.y+(b.y-a.y)*t+ny*edge};
                    if(!supported(q,k-1))return fail("missing actual underlayer bead across shell footprint");
                }
                const double h0=s.a.z-*low0,h1=s.b.z-*low1;
                if(h0<lim.gap_min||h1<lim.gap_min||h0>lim.gap_max||h1>lim.gap_max)return fail("rounded shell thickness out of bounds");
                const double volume=len*(cap_bead_area(p.width,h0)+cap_bead_area(p.width,h1))*.5;
                if(std::abs(volume-s.volume)>std::max(1e-8,volume*.03))return fail("extrusion volume mismatch after rounding");
                while(!recent.empty()&&recent_length>head.nozzle_diameter*1.5+p.width){auto old=recent.front();recent.pop_front();recent_length-=distance({old.a.x,old.a.y},{old.b.x,old.b.y});
                    // Keep the first corner-sized piece of a closed wall separate
                    // so only its intended seam can contact the nozzle face.
                    if(closed&&seam_length<p.width+head.nozzle_diameter*.5){
                        if(!seam.add(old))return fail("invalid seam inventory");
                        seam_length+=distance({old.a.x,old.a.y},{old.b.x,old.b.y});seam_high=std::max({seam_high,old.a.z,old.b.z});
                    }else if(!printed.add(old))return fail("material inventory capacity exceeded");}
                Beads local;for(auto &piece:recent)if(!local.add(piece))return fail("invalid contiguous bead inventory");
                const bool closing_contact=closed&&seam_length>0&&
                    distance(a,{seam_start.x,seam_start.y})<=p.width+head.nozzle_diameter*.5+.25&&
                    seam_high<=std::min(s.a.z,s.b.z)+.015;
                const bool printed_ok=cap_head_clear(printed,s.a,s.b,head,highest),local_ok=cap_head_clear(local,s.a,s.b,head,highest,true),
                           seam_ok=cap_head_clear(seam,s.a,s.b,head,highest,closing_contact);
                if(!printed_ok||!local_ok||!seam_ok){
                    auto out=fail(!printed_ok?"full head sweep blocked by earlier material":!local_ok?"full head sweep blocked by local strand":"full head sweep blocked at seam");out.reason+=" (shell "+std::to_string(k)+", "+std::to_string(s.a.x)+", "+std::to_string(s.a.y)+", "+std::to_string(s.a.z)+")";return out;
                }
                const double speed=std::min({10.,lim.maximum_xy_speed,lim.maximum_volume_rate*len/volume,
                    lim.maximum_z_speed*len/std::max(std::abs(s.b.z-s.a.z),1e-9)});
                if(!(speed>0)||!move(CurvedMotion::Type::extrude,s.b,volume,speed,k,run.perimeter))return fail("invalid extrusion motion");
                Bead bead{s.a,s.b,p.width,std::min(*low0,*low1)};
                if(!current.add(bead))return fail("invalid new shell bead");
                recent.push_back(bead);recent_length+=len;highest=std::max({highest,s.a.z,s.b.z});shell_volume+=volume;
            }
            for(auto &piece:recent)if(!printed.add(piece))return fail("material inventory capacity exceeded");
            // Merge the known seam into the occupancy used by all future runs.
            if(closed&&seam_length>0){double length=0;for(auto &span:run.spans){
                if(length>=seam_length-1e-8)break;const XYZ sa=rounded(span.a),sb=rounded(span.b);const XY a{sa.x,sa.y},b{sb.x,sb.y};
                auto z0=expected(a,k-1),z1=expected(b,k-1);if(!z0||!z1||!printed.add({sa,sb,p.width,std::min(*z0,*z1)}))return fail("invalid seam commit");
                length+=distance(a,b);
            }}
        }
        if(!covers(current,k))return fail("curved shell leaves a gap in deposited coverage");
        if(std::abs(shell_volume-shell.volume)>std::max(1e-6,shell.volume*.01))return fail("shell material budget changed");
        result.total_volume+=shell_volume;previous=std::move(current);
    }
    if(std::abs(result.total_volume-p.target_volume)/p.target_volume>.08)return fail("final cap material budget mismatch");
    if(!move(CurvedMotion::Type::retract,at,0,0,n,false))return fail("failed final retract");
    XYZ end{at.x,at.y,safe_z};
    if(!cap_head_clear(printed,at,end,head,highest)||!move(CurvedMotion::Type::travel_z,end,0,lim.maximum_z_speed,n,false))return fail("obstructed final exit");
    result.reason="all proposed segment and travel sweeps, shell support, coverage and flow bounds accepted";
    result.certified=true;return result;
}
}}}
#endif
