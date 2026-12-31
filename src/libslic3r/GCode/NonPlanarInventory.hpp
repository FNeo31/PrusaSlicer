#ifndef slic3r_GCode_NonPlanarInventory_hpp_
#define slic3r_GCode_NonPlanarInventory_hpp_

#include "NonPlanarTopPlanner.hpp"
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
};

// Profile is data in the printer preset, not a local file or executable script.
// It is created only after the user checks the full assembly and tooltipature.
inline bool valid_head(const HeadEnvelope &p)
{
    if (!std::isfinite(p.nozzle_diameter) || p.nozzle_diameter < .1 || p.nozzle_diameter > 3
        || !std::isfinite(p.margin) || p.margin < 0 || p.margin > 20
        || p.bands.empty() || p.bands.size() > 400)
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
    return tip && highest > 1.;
}

inline std::string serialize_head(const HeadEnvelope &p)
{
    if (!valid_head(p)) return {};
    std::ostringstream s;
    s.imbue(std::locale::classic());
    s.precision(17);
    s << "NP1 " << p.nozzle_diameter << ' ' << p.margin << ' ' << p.bands.size();
    for (const Box &b : p.bands) s << ' ' << b.lo.x << ' ' << b.lo.y << ' ' << b.lo.z
                                     << ' ' << b.hi.x << ' ' << b.hi.y << ' ' << b.hi.z;
    return s.str();
}

inline std::optional<HeadEnvelope> deserialize_head(const std::string &text)
{
    if (text.empty() || text.size() > 100000) return std::nullopt;
    std::istringstream s(text);
    s.imbue(std::locale::classic());
    HeadEnvelope p;
    std::size_t n = 0;
    std::string tag;
    if (!(s>>tag>>p.nozzle_diameter>>p.margin>>n) || tag!="NP1" || n==0 || n>400)
        return std::nullopt;
    p.bands.resize(n);
    for (Box &b : p.bands)
        if (!(s>>b.lo.x>>b.lo.y>>b.lo.z>>b.hi.x>>b.hi.y>>b.hi.z)) return std::nullopt;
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
    XYZ tip,double diameter,double margin)
{
    if (triangles.empty() || triangles.size()>400000 || !finite(tip))
        return std::nullopt;
    auto p=HeadEnvelope{diameter,margin,{}};
    double max_z=-1, min_z=std::numeric_limits<double>::infinity();
    for (const auto &t:triangles) for (XYZ v:t) {
        if (!finite(v) || std::max(std::abs(v.x-tip.x),std::abs(v.y-tip.y)) > 300) return std::nullopt;
        min_z=std::min(min_z,v.z-tip.z); max_z=std::max(max_z,v.z-tip.z);
    }
    if (min_z < -1e-6 || min_z > 1e-5 || max_z <= 1 || max_z > 300)
        return std::nullopt;
    std::vector<double> levels{0.};
    for (double z=0;z<max_z;) {
        const double step=z<.599? .05 : z<3.999? .25 : 1.;
        z=std::min(z+step,max_z);
        levels.push_back(z);
        if (levels.size()>401) return std::nullopt;
    }
    std::vector<std::optional<Box>> bins(levels.size()-1);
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
                b.lo.x=std::min(b.lo.x,v.x);b.lo.y=std::min(b.lo.y,v.y);b.lo.z=std::min(b.lo.z,v.z);
                b.hi.x=std::max(b.hi.x,v.x);b.hi.y=std::max(b.hi.y,v.y);b.hi.z=std::max(b.hi.z,v.z);
            }
        }
    }
    for (auto b:bins) if(b) p.bands.push_back(*b);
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
public:
    bool known=true;
    std::optional<double> maximum_top() const {
        if(!known||values.empty())return {};
        double z=-std::numeric_limits<double>::infinity();
        for(const auto &b:values)z=std::max({z,b.a.z,b.b.z});
        return std::isfinite(z)?std::optional<double>(z):std::nullopt;
    }
    void reset(){cells.clear(); values.clear(); known=true;}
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
    // Curved support: interpolate the actual previously deposited bead at the
    // closest centerline point. The caller must pass the expected local shell
    // top and allowed Z tolerance; never treat an unknown or high bead as support.
    bool supports_curved(XY p,double z,double tolerance=.015) const
    {
        if(!known||!finite(p)||!std::isfinite(z)||!std::isfinite(tolerance)||tolerance<0||tolerance>.05)return false;
        auto it=cells.find(key(idx(p.x),idx(p.y)));if(it==cells.end())return false;
        for(auto i:it->second){const auto &b=values[i];
            const double dx=b.b.x-b.a.x,dy=b.b.y-b.a.y,den=dx*dx+dy*dy;
            if(!(den>1e-12))continue;
            const double t=std::clamp(((p.x-b.a.x)*dx+(p.y-b.a.y)*dy)/den,0.,1.);
            const double r=b.width*.5-.005;
            const double top=b.a.z+(b.b.z-b.a.z)*t;
            if(r>0&&std::abs(top-z)<=tolerance&&dist_sq(p,b.a,b.b)<=r*r)return true;
        }
        return false;
    }
    // Read-only, exact slab intersection across the full motion, never just
    // endpoints. Allow exact nominal-Z tangency (numerical tolerance).
    bool clear(XYZ a,XYZ b,Box tool,double margin) const
    {
        if(!known||!finite(a)||!finite(b)||!valid(tool)||!std::isfinite(margin)||margin<0)return false;
        const Box swept{{std::min(a.x,b.x)+tool.lo.x-margin,std::min(a.y,b.y)+tool.lo.y-margin,std::min(a.z,b.z)+tool.lo.z-margin},
                        {std::max(a.x,b.x)+tool.hi.x+margin,std::max(a.y,b.y)+tool.hi.y+margin,std::max(a.z,b.z)+tool.hi.z+margin}};
        for(int x=idx(swept.lo.x);x<=idx(swept.hi.x);++x) for(int y=idx(swept.lo.y);y<=idx(swept.hi.y);++y){
            const auto it=cells.find(key(x,y));if(it==cells.end())continue;
            for(auto i:it->second){
                const Box o=bead_box(values[i]);
                if(o.hi.z <= swept.lo.z + .00001 || o.lo.z > swept.hi.z)continue;
                const Box expanded{{o.lo.x-tool.hi.x-margin,o.lo.y-tool.hi.y-margin,o.lo.z-tool.hi.z-margin},
                  {o.hi.x-tool.lo.x+margin,o.hi.y-tool.lo.y+margin,o.hi.z-tool.lo.z+margin-.00001}};
                if(valid(expanded) && intersects_segment(a,b,expanded))return false;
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
    if(!inventory.known || !valid_head(p) || !finite(a) || !finite(b)
       || !std::isfinite(nominal_z) || !std::isfinite(gap) || gap<=0) return false;
    const double descent=nominal_z-std::min(a.z,b.z);
    for(Box t:p.bands){
        // No extra margin is used in the material contact region,
        // while the configured head margin applies independently above 0.6 mm.
        const bool tip=t.lo.z < .05 && t.hi.z<=.050001 &&
            std::max({std::abs(t.lo.x),std::abs(t.lo.y),std::abs(t.hi.x),std::abs(t.hi.y)}) <= p.nozzle_diameter*.5+.00001;
        if(same_strand && tip)continue;
        const double margin=t.lo.z<.6 ? 0.0 : p.margin;
        // Never allow the expanded tool to touch material below the current
        // layer in the contouring regime.
        if(t.lo.z-margin < -gap + .00001)return false;
        if(t.lo.z-margin >= descent+.00001)continue;
        if(!inventory.clear(a,b,t,margin))return false;
    }
    return true;
}

}}}
#endif
