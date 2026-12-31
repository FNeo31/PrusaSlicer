#ifndef slic3r_GCode_NonPlanarFlatContact_hpp_
#define slic3r_GCode_NonPlanarFlatContact_hpp_
// SPDX-License-Identifier: AGPL-3.0-or-later
#include "NonPlanarInventory.hpp"

namespace Slic3r { namespace GCode { namespace NonPlanar {

// Experimental opt-in physical process-contact model, NOT a blanket lower
// nozzle exemption. Default tolerance is zero. Positive tolerance is allowed
// solely in a user-confirmed flat circular face area, bounded by the source
// bottom-plane geometry, relative to a nominal planar baseline with no prior
// elevated material. This is a material-compression assumption, not proven
// physical safety. No native settings or output are enabled by this helper.
using ContactPolygon=std::vector<XY>;
struct FlatContactOption { double radius=0., tolerance=0.; bool confirmed=false; };
struct FlatContactPart {Box box; DirectionalFootprint footprint; double margin=0.; bool own_tip=false;};
struct FlatContactPlan {FlatContactOption option; std::vector<FlatContactPart> parts;};

inline double cross2(XY a,XY b,XY c){return (b.x-a.x)*(c.y-a.y)-(b.y-a.y)*(c.x-a.x);}
// Convex hull of bottom coplanar mesh faces. Its inscribed radius around tip
// caps the user's separately measured and confirmed outer flat-face radius.
// This does not claim that a bore/void within the hull is tool material.
inline std::optional<double> flat_face_radius_bound(const std::vector<Triangle>& triangles,XYZ tip,double mesh_padding)
{
    if(triangles.empty()||!finite(tip)||!std::isfinite(mesh_padding)||mesh_padding<0||mesh_padding>.1)return {};
    std::vector<XY> pts;
    for(auto tr:triangles){bool planar=true;for(auto v:tr)planar=planar&&finite(v)&&std::abs(v.z-tip.z)<=1e-6;
        if(!planar)continue;
        const XY a{tr[0].x-tip.x,tr[0].y-tip.y},b{tr[1].x-tip.x,tr[1].y-tip.y},c{tr[2].x-tip.x,tr[2].y-tip.y};
        if(std::abs(cross2(a,b,c))>1e-12){pts.push_back(a);pts.push_back(b);pts.push_back(c);}}
    std::sort(pts.begin(),pts.end(),[](XY a,XY b){return a.x<b.x||(a.x==b.x&&a.y<b.y);});
    pts.erase(std::unique(pts.begin(),pts.end(),[](XY a,XY b){return distance(a,b)<=1e-10;}),pts.end());
    if(pts.size()<3)return {};
    ContactPolygon hull;for(auto p:pts){while(hull.size()>=2&&cross2(hull[hull.size()-2],hull.back(),p)<=0)hull.pop_back();hull.push_back(p);}
    const size_t lower=hull.size();for(size_t i=pts.size()-1;i>0;--i){auto p=pts[i-1];while(hull.size()>lower&&cross2(hull[hull.size()-2],hull.back(),p)<=0)hull.pop_back();hull.push_back(p);}hull.pop_back();
    if(hull.size()<3)return {};
    double r=std::numeric_limits<double>::infinity();for(size_t i=0;i<hull.size();++i){const auto a=hull[i],b=hull[(i+1)%hull.size()];const double len=distance(a,b);if(len<=1e-12)return {};r=std::min(r,cross2(a,b,{0,0})/len);}
    // Inward allowance: uncertainty must never enlarge permission to press.
    r-=std::sqrt(2.)*mesh_padding+.002;
    return std::isfinite(r)&&r>0?std::optional<double>(r):std::nullopt;
}
inline ContactPolygon clip_contact_halfplane(const ContactPolygon &p,XY n,double limit)
{
    ContactPolygon out;if(p.empty())return out;constexpr double outward=1e-8;
    const auto signed_distance=[&](XY v){return v.x*n.x+v.y*n.y-limit-outward;};
    XY a=p.back();double da=signed_distance(a);
    for(auto b:p){const double db=signed_distance(b);if((da<=0)!=(db<=0)){const double t=da/(da-db);out.push_back({a.x+(b.x-a.x)*t,a.y+(b.y-a.y)*t});}if(db<=0)out.push_back(b);a=b;da=db;}
    return out;
}
inline ContactPolygon outer_band_polygon(Box b,const DirectionalFootprint *f)
{
    ContactPolygon p{{b.lo.x,b.lo.y},{b.hi.x,b.lo.y},{b.hi.x,b.hi.y},{b.lo.x,b.hi.y}};
    if(f&&valid_footprint(*f,b)){const auto &axes=footprint_directions();for(size_t i=0;i<footprint_axes;++i)p=clip_contact_halfplane(p,axes[i],(*f)[i]);}
    return p;
}
inline std::optional<FlatContactPart> contact_part(const ContactPolygon &p,double z0,double z1,double margin,bool own_tip)
{
    if(p.empty())return {};
    Box b{{p[0].x,p[0].y,z0},{p[0].x,p[0].y,z1}};auto f=empty_footprint();
    for(auto q:p){if(!finite(q))return {};b.lo.x=std::min(b.lo.x,q.x);b.lo.y=std::min(b.lo.y,q.y);b.hi.x=std::max(b.hi.x,q.x);b.hi.y=std::max(b.hi.y,q.y);include_footprint_vertex(f,{q.x,q.y,z0});}
    if(!valid(b)||!valid_footprint(f,b))return {};
    return FlatContactPart{b,f,margin,own_tip};
}
inline std::optional<FlatContactPlan> make_flat_contact_plan(const HeadEnvelope &p,FlatContactOption o,double source_face_bound)
{
    if(!valid_head(p)||!std::isfinite(o.tolerance)||o.tolerance<0||o.tolerance>.05)return {};
    FlatContactPlan result{o,{}};if(o.tolerance==0)return result; // exact old behavior, no measured input necessary
    if(!o.confirmed||!std::isfinite(o.radius)||!std::isfinite(source_face_bound)||o.radius<=.002||o.radius>source_face_bound)return {};
    const double r=o.radius-.002,limit=r*std::cos(footprint_step*.5);ContactPolygon permitted;
    std::array<XY,footprint_axes> normals{};
    for(size_t i=0;i<footprint_axes;++i){const double a=double(i)*footprint_step,b=a+footprint_step*.5;permitted.push_back({r*std::cos(a),r*std::sin(a)});normals[i]={std::cos(b),std::sin(b)};}
    double top=0.;for(size_t i=0;i<p.bands.size();++i){const Box b=p.bands[i];top=std::max(top,b.hi.z);const auto *f=p.footprints.empty()?nullptr:&p.footprints[i];
        const auto polygon=outer_band_polygon(b,f);if(polygon.empty())return {};
        const bool tip=b.lo.z<.05&&b.hi.z<=.050001+p.mesh_padding&&std::max({std::abs(b.lo.x),std::abs(b.lo.y),std::abs(b.hi.x),std::abs(b.hi.y)})<=p.nozzle_diameter*.5+p.mesh_padding+.00001;
        const double margin=b.lo.z<.6?0.:p.margin;
        if(b.hi.z>=o.tolerance){auto part=contact_part(polygon,std::max(b.lo.z,o.tolerance),b.hi.z,margin,tip);if(!part)return {};result.parts.push_back(*part);}
        if(b.lo.z<o.tolerance){
            // Lower tool volume OUTSIDE the inscribed face polygon is still
            // protected. Complement is the union of outside half-planes.
            for(auto normal:normals){auto outside=clip_contact_halfplane(polygon,{-normal.x,-normal.y},-limit);
                if(outside.empty())continue;auto part=contact_part(outside,b.lo.z,std::min(b.hi.z,o.tolerance),margin,tip);if(!part)return {};result.parts.push_back(*part);}
        }
    }
    // A conservative ceiling above the allowed face volume: even in a bore
    // or head gap, never permit a neighboring bead to penetrate farther than
    // user-authorized tolerance relative to planar contact.
    auto ceiling=contact_part(permitted,o.tolerance,std::max(top,o.tolerance+.1),0.,false);if(!ceiling)return {};result.parts.push_back(*ceiling);
    return result;
}
inline bool clear_head_with_flat_contact(const Beads &inventory,XYZ a,XYZ b,const HeadEnvelope &p,const FlatContactPlan &contact,
    double nominal_z,double gap,bool same_strand=false)
{
    if(contact.option.tolerance==0)return clear_head(inventory,a,b,p,nominal_z,gap,same_strand);
    if(!inventory.tops_at_or_below(nominal_z)||!valid_head(p)||!finite(a)||!finite(b)||!std::isfinite(gap)||gap<=0||contact.parts.empty())return false;
    // Baseline must itself be clear under the original strict geometry.
    auto base_a=a,base_b=b;base_a.z=base_b.z=nominal_z;
    if(!clear_head(inventory,base_a,base_b,p,nominal_z,gap,same_strand))return false;
    const double descent=nominal_z-std::min(a.z,b.z);
    for(const auto &part:contact.parts){const auto &t=part.box;const double margin=part.margin;
        if(same_strand&&part.own_tip)continue; // existing prior rule only
        if(t.lo.z-margin < -gap+.00001)return false;
        if(t.lo.z-margin >= descent+.00001)continue;
        if(!inventory.clear(a,b,t,margin,&part.footprint))return false;
    }
    return true;
}
}}}
#endif
