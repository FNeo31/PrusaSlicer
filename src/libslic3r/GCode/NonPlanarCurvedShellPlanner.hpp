#ifndef slic3r_GCode_NonPlanarCurvedShellPlanner_hpp_
#define slic3r_GCode_NonPlanarCurvedShellPlanner_hpp_
// SPDX-License-Identifier: AGPL-3.0-or-later
// Independent, deliberately restricted native implementation of the curved cap
// concept documented in AnteDfff5/Non-Planar-OrcaSlicer-Plugin (AGPL-3.0+),
// source/nonplanar_orca/curved_tops.py, dd20e13e9244b6d747dc77cae747aca778fdabbc.
// https://github.com/AnteDfff5/Non-Planar-OrcaSlicer-Plugin
// No Python source copied. Here a complete rectangular roof has an actual
// planar floor; the N intermediate shells interpolate floor -> mesh roof.
// A proposal never authorizes extrusion or removal of any planar slice by itself.
#include "NonPlanarTopPlanner.hpp"
#include <functional>
#include <string>

namespace Slic3r { namespace GCode { namespace NonPlanar {
struct Rect { double x0,y0,x1,y1; };
struct CurvedSpan { XYZ a,b; double height_a,height_b,volume; };
struct CurvedRun { bool perimeter=false; std::vector<CurvedSpan> spans; };
struct CurvedShell { unsigned index; std::vector<CurvedRun> runs; double volume=0; };
struct CurvedCapProposal {
    enum class State { rejected, geometry_only } state=State::rejected;
    std::string reason;
    Rect footprint{};
    double floor_z=0, roof_min=0, roof_max=0, volume=0, target_volume=0, width=0;
    std::size_t floor_layer=0;
    std::vector<CurvedShell> shells;
};
struct CapOptions {
    unsigned shells=3;
    double width=.42, min_height=.08, max_height=.3, max_slope=.15, step=.1;
    std::size_t max_segments=250000;
};
inline double cap_bead_area(double w,double h) {
    return h*(w-h*(1.-3.14159265358979323846/4.));
}
// All samples must provide the true upward roof intersection, not simply
// the old layer level. Reject if a sample is unknown, or if any shell gap,
// slope or segment is outside the configured bounds. The caller must prove
// the rectangular roof/solid columns, using the original mesh and slices.
template<class Height>
CurvedCapProposal propose_cap(Rect r,double floor,const CapOptions &o,Height roof) {
    CurvedCapProposal result; result.footprint=r; result.floor_z=floor; result.width=o.width;
    auto fail=[&](const char *why){ result.reason=why; result.shells.clear(); result.state=CurvedCapProposal::State::rejected;return result;};
    if(!finite(XY{r.x0,r.y0})||!finite(XY{r.x1,r.y1})||!std::isfinite(floor)||floor<0||
       !std::isfinite(o.width)||o.width<=.1||!std::isfinite(o.step)||o.step<=.02||o.step>.25||
       !std::isfinite(o.min_height)||!std::isfinite(o.max_height)||o.min_height<=0||o.max_height<o.min_height||
       o.max_height>o.width||!std::isfinite(o.max_slope)||o.max_slope<=0||o.max_slope>.5||
       o.shells<2||o.shells>8||r.x1-r.x0<4*o.width||r.y1-r.y0<4*o.width||
       r.x1-r.x0>200||r.y1-r.y0>200||o.max_segments<100)return fail("invalid cap dimensions or process bounds");
    auto z_for=[&](XY p)->std::optional<double>{auto z=roof(p);if(!z||!std::isfinite(*z))return {};
        const double h=(*z-floor)/o.shells;
        if(h<o.min_height-1e-8||h>o.max_height+1e-8)return {};
        return *z;};
    // Footprint sampling uses bounded cell size and rejects any missing/gross
    // discontinuous roof. Native source additionally proves the mesh faces.
    std::size_t nx=std::size_t(std::ceil((r.x1-r.x0)/o.step)),ny=std::size_t(std::ceil((r.y1-r.y0)/o.step));
    if(nx>o.max_segments||ny>o.max_segments||(nx+1)>o.max_segments/(ny+1))return fail("roof sample budget exceeded");
    const double dx=(r.x1-r.x0)/nx,dy=(r.y1-r.y0)/ny;
    std::vector<double> prev(nx+1,0); result.roof_min=std::numeric_limits<double>::infinity();result.roof_max=-result.roof_min;
    double cap_volume=0;
    for(std::size_t j=0;j<=ny;++j){double last=0;
        for(std::size_t i=0;i<=nx;++i){auto z=z_for({r.x0+dx*i,r.y0+dy*j}); if(!z)return fail("roof gap or ray is unknown");
            if((i&&std::abs(*z-last)>o.max_slope*dx+1e-6)||(j&&std::abs(*z-prev[i])>o.max_slope*dy+1e-6))return fail("roof discontinuity or excessive slope");
            result.roof_min=std::min(result.roof_min,*z);result.roof_max=std::max(result.roof_max,*z);
            cap_volume+=(*z-floor)*dx*dy*(i==0||i==nx?.5:1.)*(j==0||j==ny?.5:1.); prev[i]=last=*z;
        }
    }
    if(result.roof_max-result.roof_min<.025)return fail("roof is already planar");
    const double x0=r.x0+o.width*.5,x1=r.x1-o.width*.5,y0=r.y0+o.width*.5,y1=r.y1-o.width*.5;
    // Standard rounded bead overlap model, using worst (largest) height for
    // spacing. Planar-floor and shell border overlap/density still need actual
    // deposited-material validation before export; this is a geometric proposal.
    const double pitch=o.width-o.max_height*(1.-3.14159265358979323846/4.);
    if(!(pitch>0.))return fail("invalid bead pitch");
    std::size_t count=0;
    for(unsigned k=1;k<=o.shells;++k){CurvedShell s{k,{ },0};
        auto run=[&](const std::vector<XY> &points,bool perimeter){CurvedRun path{perimeter,{}};
            for(std::size_t n=1;n<points.size();++n){XY a=points[n-1],b=points[n];double len=distance(a,b);if(!(len>1e-9))return false;
                std::size_t nseg=std::size_t(std::ceil(len/o.step));if(nseg>o.max_segments-count)return false;
                for(std::size_t q=0;q<nseg;++q){double t0=double(q)/nseg,t1=double(q+1)/nseg;
                    XY p0{a.x+(b.x-a.x)*t0,a.y+(b.y-a.y)*t0},p1{a.x+(b.x-a.x)*t1,a.y+(b.y-a.y)*t1};
                    auto a0=z_for(p0),b1=z_for(p1);if(!a0||!b1)return false;
                    double h0=(*a0-floor)/o.shells,h1=(*b1-floor)/o.shells;
                    double z0=floor+k*h0,z1=floor+k*h1,run=distance(p0,p1);
                    if(std::abs(z1-z0)>o.max_slope*run+1e-6)return false;
                    double v=run*(cap_bead_area(o.width,h0)+cap_bead_area(o.width,h1))*.5;
                    if(!std::isfinite(v)||!(v>0))return false;
                    path.spans.push_back({{p0.x,p0.y,z0},{p1.x,p1.y,z1},h0,h1,v});s.volume+=v;++count;
                }
            }
            if(path.spans.empty())return false;s.runs.push_back(std::move(path));return true;
        };
        // A closed wall starts at its highest vertex: the seam is approached
        // from below, limiting contact with the already printed start.
        std::vector<XY> wall{{x0,y0},{x1,y0},{x1,y1},{x0,y1}};
        auto high=std::max_element(wall.begin(),wall.end(),[&](XY a,XY b){return *z_for(a)<*z_for(b);});
        std::rotate(wall.begin(),high,wall.end());wall.push_back(wall.front());
        if(!run(wall,true))return fail("failed to create shell wall");
        // Interior rows/columns alternate; perimeter and each uninterrupted
        // interior run are explicit. Rewriter must plan safe retract/travels.
        const bool along_x=(k%2)!=0;
        double lo=(along_x?y0:x0)+pitch,hi=(along_x?y1:x1)-pitch;
        if(!(hi>lo))return fail("interior too narrow");
        std::size_t rows=1+std::size_t(std::ceil((hi-lo)/pitch));
        for(std::size_t i=0;i<rows;++i){double u=lo+(hi-lo)*double(i)/double(rows-1);
            XY a=along_x?XY{x0+pitch,u}:XY{u,y0+pitch},b=along_x?XY{x1-pitch,u}:XY{u,y1-pitch};
            // Print each independent run uphill (instead of forced zigzag).
            // This also makes the final retract/lift less likely to rub a bead.
            if(*z_for(a)>*z_for(b))std::swap(a,b);if(!run({a,b},false))return fail("failed to create shell fill");
        }
        result.volume+=s.volume;result.shells.push_back(std::move(s));
    }
    result.target_volume=cap_volume;
    if(!std::isfinite(cap_volume)||cap_volume<=0||!std::isfinite(result.volume)||
       std::abs(result.volume-cap_volume)/cap_volume>.15)return fail("cap volume mismatch; cannot replace planar material");
    result.state=CurvedCapProposal::State::geometry_only;
    result.reason="candidate geometry only; material continuity, full head sweep and native shell export not yet certified";
    return result;
}
}}}
#endif
