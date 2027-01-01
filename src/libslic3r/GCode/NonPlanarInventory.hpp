#ifndef slic3r_GCode_NonPlanarInventory_hpp_
#define slic3r_GCode_NonPlanarInventory_hpp_

#include "NonPlanarTopPlanner.hpp"
#include "NonPlanarHeadSupport.hpp"
#include <cstdint>
#include <locale>
#include <sstream>
#include <string>
#include <unordered_map>

namespace Slic3r { namespace GCode { namespace NonPlanar {

struct HeadEnvelope {
    double nozzle_diameter = 0;
    double margin = 0;
    std::vector<Box> bands;
    double mesh_padding=0.;
    std::vector<DirectionalFootprint> footprints; // empty: NP1/NP2 rectangular legacy
};

// Profile is data in the printer preset, not a local file or executable script.
// It is created only after the user checks the full assembly and tooltipature.
inline bool valid_head(const HeadEnvelope &p,bool verify_footprints=true)
{
    if (!std::isfinite(p.nozzle_diameter) || p.nozzle_diameter < .1 || p.nozzle_diameter > 3
        || !std::isfinite(p.margin) || p.margin < 0 || p.margin > 20
        || !std::isfinite(p.mesh_padding) || p.mesh_padding < 0 || p.mesh_padding > .1
        || p.bands.empty() || p.bands.size() > 400
        || (!p.footprints.empty() && p.footprints.size()!=p.bands.size()))
        return false;
    bool tip = false;
    double highest = 0;
    for (const Box &b : p.bands) {
        if (!valid(b) || b.lo.z < -1e-6 || b.hi.z > 300 ||
            std::max({std::abs(b.lo.x),std::abs(b.lo.y),std::abs(b.hi.x),std::abs(b.hi.y)}) > 300)
            return false;
        tip = tip || (b.lo.z < .00001 && b.lo.x <= 0 && b.hi.x >= 0 && b.lo.y <= 0 && b.hi.y >= 0);
        highest = std::max(highest,b.hi.z);
    }
    if(verify_footprints)for(std::size_t i=0;i<p.footprints.size();++i)
        if(!valid_footprint(p.footprints[i],p.bands[i]))return false;
    return tip && highest > 1.;
}

inline std::string serialize_head(const HeadEnvelope &p)
{
    if (!valid_head(p)) return {};
    std::ostringstream s;
    s.imbue(std::locale::classic());
    s.precision(17);
    if(!p.footprints.empty())s << "NP3 " << p.nozzle_diameter << ' ' << p.margin << ' ' << p.mesh_padding << ' ' << p.bands.size();
    else if(p.mesh_padding>0) s << "NP2 " << p.nozzle_diameter << ' ' << p.margin << ' ' << p.mesh_padding << ' ' << p.bands.size();
    else s << "NP1 " << p.nozzle_diameter << ' ' << p.margin << ' ' << p.bands.size();
    for (std::size_t i=0;i<p.bands.size();++i){const auto &b=p.bands[i];s << ' ' << b.lo.x << ' ' << b.lo.y << ' ' << b.lo.z
                                     << ' ' << b.hi.x << ' ' << b.hi.y << ' ' << b.hi.z;
        if(!p.footprints.empty())for(double v:p.footprints[i])s << ' ' << v;
    }
    return s.str();
}

inline std::optional<HeadEnvelope> deserialize_head(const std::string &text)
{
    if (text.empty() || text.size() > 512000) return std::nullopt;
    std::istringstream s(text);
    s.imbue(std::locale::classic());
    HeadEnvelope p;
    std::size_t n = 0;
    std::string tag;
    if (!(s>>tag>>p.nozzle_diameter>>p.margin) || (tag!="NP1"&&tag!="NP2"&&tag!="NP3"))return std::nullopt;
    if((tag=="NP2"||tag=="NP3")&&!(s>>p.mesh_padding))return std::nullopt;
    if(!(s>>n)||n==0||n>400)return std::nullopt;
    p.bands.resize(n);
    if(tag=="NP3")p.footprints.resize(n);
    for(std::size_t i=0;i<n;++i){auto &b=p.bands[i];
        if (!(s>>b.lo.x>>b.lo.y>>b.lo.z>>b.hi.x>>b.hi.y>>b.hi.z)) return std::nullopt;
        if(tag=="NP3")for(double &v:p.footprints[i])if(!(s>>v))return std::nullopt;
    }
    s>>std::ws;
    if (!s.eof() || !valid_head(p)) return std::nullopt;
    return p;
}

using Triangle = std::array<XYZ,3>;

inline std::vector<XYZ> clip_z(std::vector<XYZ> poly,double z,bool keep_above)
{
    std::vector<XYZ> result;
    if (poly.empty()) return result;
    auto inside=[&](XYZ p){return keep_above ? p.z>=z : p.z<=z;};
    XYZ a=poly.back();
    for (XYZ b:poly) {
        if (inside(a)!=inside(b)) {
            const double t=(z-a.z)/(b.z-a.z);
            result.push_back({a.x+t*(b.x-a.x),a.y+t*(b.y-a.y),z});
        }
        if (inside(b)) result.push_back(b);
        a=b;
    }
    return result;
}

// Conservative bounds for all triangles in vertical bands, relative to the tip.
// Small bands near the tip avoid including the entire hotend in the nozzle face.
inline std::optional<HeadEnvelope> head_from_mesh(const std::vector<Triangle> &triangles,
    XYZ tip,double diameter,double margin,double mesh_padding=0.)
{
    if (triangles.empty() || triangles.size()>400000 || !finite(tip) || !std::isfinite(mesh_padding) || mesh_padding<0 || mesh_padding>.1)
        return std::nullopt;
    auto p=HeadEnvelope{diameter,margin,{},mesh_padding};
    double max_z=-1, min_z=std::numeric_limits<double>::infinity();
    for (const auto &t:triangles) for (XYZ v:t) {
        if (!finite(v) || std::max(std::abs(v.x-tip.x),std::abs(v.y-tip.y)) > 300) return std::nullopt;
        min_z=std::min(min_z,v.z-tip.z); max_z=std::max(max_z,v.z-tip.z);
    }
    if (min_z < -1e-6 || min_z > std::max(1e-5,mesh_padding) || max_z <= 1 || max_z+mesh_padding > 300)
        return std::nullopt;
    std::vector<double> levels{0.};
    for (double z=0;z<max_z;) {
        const double step=z<.599? .05 : z<3.999? .25 : 1.;
        z=std::min(z+step,max_z);
        levels.push_back(z);
        if (levels.size()>401) return std::nullopt;
    }
    std::vector<std::optional<Box>> bins(levels.size()-1);
    std::vector<DirectionalFootprint> projections(bins.size(),empty_footprint());
    for (const auto &t:triangles) {
        std::vector<XYZ> shifted;
        double lo=std::numeric_limits<double>::infinity(),hi=-lo;
        for (auto v:t) { v.x-=tip.x;v.y-=tip.y;v.z=std::max(0.,v.z-tip.z);
            lo=std::min(lo,v.z);hi=std::max(hi,v.z);shifted.push_back(v); }
        auto first=std::upper_bound(levels.begin(),levels.end(),lo);
        std::size_t i=first==levels.begin()?0:std::min(bins.size()-1,std::size_t(first-levels.begin()-1));
        for (;i<bins.size() && levels[i]<=hi;++i) {
            auto poly=clip_z(clip_z(shifted,levels[i],true),levels[i+1],false);
            if (poly.empty()) continue;
            for (XYZ v:poly) {
                if (!bins[i]) bins[i]=Box{v,v};
                auto &b=*bins[i];
                include_footprint_vertex(projections[i],v);
                b.lo.x=std::min(b.lo.x,v.x);b.lo.y=std::min(b.lo.y,v.y);b.lo.z=std::min(b.lo.z,v.z);
                b.hi.x=std::max(b.hi.x,v.x);b.hi.y=std::max(b.hi.y,v.y);b.hi.z=std::max(b.hi.z,v.z);
            }
        }
    }
    for(std::size_t i=0;i<bins.size();++i)if(auto b=bins[i]){
        // STEP tessellation does not describe the exact solid boundary.
        // Expand each derived band on every axis by the mesh uncertainty,
        // retaining the explicit nozzle coordinate (never translate the model).
        b->lo.x-=mesh_padding;b->lo.y-=mesh_padding;
        b->hi.x+=mesh_padding;b->hi.y+=mesh_padding;
        b->lo.z=std::max(0.,b->lo.z-mesh_padding);b->hi.z+=mesh_padding;
        p.bands.push_back(*b);
        expand_footprint(projections[i],mesh_padding);
        p.footprints.push_back(projections[i]);
    }
    return valid_head(p) ? std::optional<HeadEnvelope>(std::move(p)) : std::nullopt;
}

struct Bead {
    XYZ a,b; // centerline and deposited TOP, in the same print frame
    double width;
    double floor_z;
};

inline double dist_sq(XY p,XYZ a,XYZ b)
{
    const double dx=b.x-a.x,dy=b.y-a.y;
    const double den=dx*dx+dy*dy;
    const double t=den>0?std::clamp(((p.x-a.x)*dx+(p.y-a.y)*dy)/den,0.,1.):0.;
    const double x=p.x-a.x-t*dx,y=p.y-a.y-t*dy;
    return x*x+y*y;
}
inline Box bead_box(const Bead &b)
{
    const double r=b.width*.5;
    return {{std::min(b.a.x,b.b.x)-r,std::min(b.a.y,b.b.y)-r,b.floor_z},
            {std::max(b.a.x,b.b.x)+r,std::max(b.a.y,b.b.y)+r,std::max(b.a.z,b.b.z)}};
}

// The broad-phase boxes are conservative but strongly inflate diagonal beads:
// a 0.5 mm diagonal centerline segment adds up to 0.25 mm to its cross-track
// AABB projection. Certify separation with the exact support interval of the
// bead capsule (centerline + radius) and the swept rectangular head band. Any
// one disjoint interval proves XY separation; overlapping intervals are NOT
// treated as proof of a collision-free move. No vertical or contact exemption
// is changed. The 0.002 mm radial allowance covers both native XY rounding
// displacements at typical 0.001 mm G-code precision, not physical tolerances.
inline constexpr double collision_xy_rounding_padding = .002;
inline bool capsule_separated_xy(const Bead &bead,XYZ a,XYZ b,Box tool,double margin,const DirectionalFootprint *footprint=nullptr)
{
    const auto separated=[&](double dx,double dy) {
        const double n=std::hypot(dx,dy);
        if(!std::isfinite(n)||n<=1e-10)return false;
        const double x=dx/n,y=dy/n;
        const auto dot=[&](XYZ p){ return p.x*x+p.y*y; };
        const double bead_radius=bead.width*.5+collision_xy_rounding_padding;
        const double bead_lo=std::min(dot(bead.a),dot(bead.b))-bead_radius;
        const double bead_hi=std::max(dot(bead.a),dot(bead.b))+bead_radius;
        const double tool_lo=-directional_support(tool,footprint,{-x,-y});
        const double tool_hi=directional_support(tool,footprint,{x,y});
        const double margin_support=margin*(std::abs(x)+std::abs(y));
        const double sweep_lo=std::min(dot(a),dot(b))+tool_lo-margin_support;
        const double sweep_hi=std::max(dot(a),dot(b))+tool_hi+margin_support;
        constexpr double epsilon=1e-9; // never clear an uncertain/tangent interval
        return sweep_lo>bead_hi+epsilon || bead_lo>sweep_hi+epsilon;
    };
    const double ax=bead.b.x-bead.a.x,ay=bead.b.y-bead.a.y;
    const double sx=b.x-a.x,sy=b.y-a.y;
    // Any axis can prove separation. These four match the capsule and swept
    // rectangle edge directions; retained overlaps continue to block.
    return separated(ax,ay)||separated(-ay,ax)||separated(sx,sy)||separated(-sy,sx)
        ||separated(1.,0.)||separated(0.,1.);
}

// XY spatial grid. Each recorded path is subdivided to keep conservative
// swept occupancy boxes tight. Two layers are sufficient because all accepted
// nozzle positions remain above the verified planar bottom of the current
// layer, and the head envelope contains no below-tip component.
class Beads {
    using ID=std::uint64_t;
    static constexpr double cell=2.;
    static int idx(double x) {return int(std::floor(x/cell));}
    static ID key(int x,int y) {return (ID(std::uint32_t(x))<<32) | std::uint32_t(y);}
    std::unordered_map<ID,std::vector<std::size_t>> cells;
    std::vector<Bead> values;
    double highest_top=-std::numeric_limits<double>::infinity();
public:
    bool known=true;
    void reset(){cells.clear(); values.clear(); highest_top=-std::numeric_limits<double>::infinity(); known=true;}
    bool tops_at_or_below(double z)const{return known&&std::isfinite(z)&&highest_top<=z+1e-8;}
    void invalidate(){known=false;}
    bool add(Bead b)
    {
        if(!known) return false;
        if(!finite(b.a)||!finite(b.b)||!std::isfinite(b.width)||!std::isfinite(b.floor_z)
            || b.width<=0 || b.width>5 || b.floor_z>std::min(b.a.z,b.b.z)+1e-7
            || std::max({std::abs(b.a.x),std::abs(b.a.y),std::abs(b.b.x),std::abs(b.b.y)})>10000){
            known=false;return false;
        }
        const double len=std::hypot(b.b.x-b.a.x,b.b.y-b.a.y);
        if(len<=1e-8)return true;
        const std::size_t n=std::max<std::size_t>(1,std::size_t(std::ceil(len/.5)));
        if(values.size()+n>1000000){known=false;return false;}
        highest_top=std::max({highest_top,b.a.z,b.b.z});
        auto interp=[&](double t){return XYZ{b.a.x+(b.b.x-b.a.x)*t,b.a.y+(b.b.y-b.a.y)*t,b.a.z+(b.b.z-b.a.z)*t};};
        for(std::size_t i=0;i<n;++i){
            Bead part{interp(double(i)/n),interp(double(i+1)/n),b.width,b.floor_z};
            const Box bb=bead_box(part);
            const auto vi=values.size(); values.push_back(part);
            for(int x=idx(bb.lo.x);x<=idx(bb.hi.x);++x)
                for(int y=idx(bb.lo.y);y<=idx(bb.hi.y);++y)cells[key(x,y)].push_back(vi);
        }
        return true;
    }
    // Region-order dry-run must never deposit a second centerline over a
    // previously printed line, even at nominal tip tangency. Capsule overlap
    // alone is normal for adjacent beads; this detects only XY centerline
    // crossing/coincidence, with a rounding-sized safety tolerance.
    bool centerline_crossing(XYZ a,XYZ b,double tol=.001)const{
        if(!known||!finite(a)||!finite(b)||!std::isfinite(tol)||tol<0)return true;
        const auto cross=[](XYZ p,XYZ q,XYZ r){
            return (q.x-p.x)*(r.y-p.y)-(q.y-p.y)*(r.x-p.x);
        };
        const auto hit=[&](const Bead &v){
            const auto c=v.a,d=v.b;
            if(std::max(a.x,b.x)+tol<std::min(c.x,d.x)||std::max(c.x,d.x)+tol<std::min(a.x,b.x)||
               std::max(a.y,b.y)+tol<std::min(c.y,d.y)||std::max(c.y,d.y)+tol<std::min(a.y,b.y))return false;
            const double x=cross(a,b,c),y=cross(a,b,d),u=cross(c,d,a),w=cross(c,d,b);
            if(((x<=0&&y>=0)||(x>=0&&y<=0))&&((u<=0&&w>=0)||(u>=0&&w<=0)))return true;
            const double r=tol*tol;
            return dist_sq({a.x,a.y},c,d)<=r||dist_sq({b.x,b.y},c,d)<=r||
                   dist_sq({c.x,c.y},a,b)<=r||dist_sq({d.x,d.y},a,b)<=r;
        };
        for(int x=idx(std::min(a.x,b.x)-tol);x<=idx(std::max(a.x,b.x)+tol);++x)
            for(int y=idx(std::min(a.y,b.y)-tol);y<=idx(std::max(a.y,b.y)+tol);++y){
                const auto it=cells.find(key(x,y));if(it==cells.end())continue;
                for(auto i:it->second)if(hit(values[i]))return true;
            }
        return false;
    }
    bool supports(XY p,double z) const
    {
        if(!known || !finite(p) || !std::isfinite(z)) return false;
        auto it=cells.find(key(idx(p.x),idx(p.y)));
        if(it==cells.end())return false;
        for(auto i:it->second){
            const auto &b=values[i];
            // Only a genuinely emitted, planar bead from the preceding layer.
            // Exclude the rounded edge by a modest tolerance.
            const double r=b.width*.5-.005;
            if(r>0 && std::abs(b.a.z-z)<.001 && std::abs(b.b.z-z)<.001 && dist_sq(p,b.a,b.b)<=r*r)
                return true;
        }
        return false;
    }
    // Read-only, exact slab intersection across the full motion, never just
    // endpoints. Allow exact nominal-Z tangency (numerical tolerance).
    bool clear(XYZ a,XYZ b,Box tool,double margin,const DirectionalFootprint *footprint=nullptr) const
    {
        if(!known||!finite(a)||!finite(b)||!valid(tool)||!std::isfinite(margin)||margin<0)return false;
        const double xy_margin=margin+collision_xy_rounding_padding;
        const Box swept{{std::min(a.x,b.x)+tool.lo.x-xy_margin,std::min(a.y,b.y)+tool.lo.y-xy_margin,std::min(a.z,b.z)+tool.lo.z-margin},
                        {std::max(a.x,b.x)+tool.hi.x+xy_margin,std::max(a.y,b.y)+tool.hi.y+xy_margin,std::max(a.z,b.z)+tool.hi.z+margin}};
        for(int x=idx(swept.lo.x);x<=idx(swept.hi.x);++x) for(int y=idx(swept.lo.y);y<=idx(swept.hi.y);++y){
            const auto it=cells.find(key(x,y));if(it==cells.end())continue;
            for(auto i:it->second){
                const Box o=bead_box(values[i]);
                if(o.hi.z <= swept.lo.z + .00001 || o.lo.z > swept.hi.z)continue;
                const Box expanded{{o.lo.x-tool.hi.x-xy_margin,o.lo.y-tool.hi.y-xy_margin,o.lo.z-tool.hi.z-margin},
                  {o.hi.x-tool.lo.x+xy_margin,o.hi.y-tool.lo.y+xy_margin,o.hi.z-tool.lo.z+margin-.00001}};
                if(valid(expanded) && intersects_segment(a,b,expanded) &&
                   !capsule_separated_xy(values[i],a,b,tool,margin,footprint))return false;
            }
        }
        return true;
    }
};

// The only permitted overlap is the immediately contiguous strand at the
// nozzle face. Non-contact bands are always screened. For other extrusions,
// use every head band including the nozzle face, without that exemption.
inline bool clear_head(const Beads &inventory,XYZ a,XYZ b,const HeadEnvelope &p,double nominal_z,
                       double gap,bool same_strand=false)
{
    if(!inventory.known || !valid_head(p,false) || !finite(a) || !finite(b)
       || !std::isfinite(nominal_z) || !std::isfinite(gap) || gap<=0) return false;
    const double descent=nominal_z-std::min(a.z,b.z);
    for(std::size_t i=0;i<p.bands.size();++i){const Box t=p.bands[i];
        // No extra margin is used in the material contact region,
        // while the configured head margin applies independently above 0.6 mm.
        const bool tip=t.lo.z < .05 && t.hi.z<=.050001+p.mesh_padding &&
            std::max({std::abs(t.lo.x),std::abs(t.lo.y),std::abs(t.hi.x),std::abs(t.hi.y)}) <= p.nozzle_diameter*.5+p.mesh_padding+.00001;
        if(same_strand && tip)continue;
        const double margin=t.lo.z<.6 ? 0.0 : p.margin;
        // Never allow the expanded tool to touch material below the current
        // layer in the contouring regime.
        if(t.lo.z-margin < -gap + .00001)return false;
        if(t.lo.z-margin >= descent+.00001)continue;
        const auto *footprint=p.footprints.empty()?nullptr:&p.footprints[i];
        if(!inventory.clear(a,b,t,margin,footprint))return false;
    }
    return true;
}

}}}
#endif
