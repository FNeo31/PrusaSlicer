#ifndef slic3r_GCode_NonPlanarCurvedValidation_hpp_
#define slic3r_GCode_NonPlanarCurvedValidation_hpp_
// SPDX-License-Identifier: AGPL-3.0-or-later
#include "NonPlanarCurvedNative.hpp"
#include "NonPlanarCurvedWriter.hpp"
#include "../Geometry/ArcWelder.hpp"

namespace Slic3r { namespace GCode { namespace NonPlanar {
// Actual slicer dry-run: intercept the regular emitted layer chosen as the cap
// floor, preserving original slices; certify and exercise the real writer in
// memory. Explicitly refuses publishing G-code even if the test passes.
class NativeCurvedValidation {
    const PrintObject &object;
    const NativeCurvedTransaction &pending;
    AABBTreeIndirect::Tree<3,float> mesh_tree;
    Beads floor;
    std::optional<XY> origin;
    const PrintConfig &config;
    double roof_top;
public:
    NativeCurvedValidation(const PrintObject &o,const NativeCurvedTransaction &p):object(o),pending(p),
        mesh_tree(AABBTreeIndirect::build_aabb_tree_over_indexed_triangle_set(p.source_mesh.its.vertices,p.source_mesh.its.indices,1e-5f)),
        config(o.print()->config()),roof_top(p.source_mesh.bounding_box().max.z()+1.){}
    bool is_floor(double z)const{return std::abs(z-pending.proposal.floor_z)<.001;}
    bool belongs(const Layer *l,const PrintObject *o) const{return l&&o==&object&&l->object()==&object&&is_floor(l->print_z);}
    void invalidate(){floor.invalidate();}
    void record(const ExtrusionAttributes &attrs,const Geometry::ArcWelder::Path &path,XY shift){
        if(!floor.known||!finite(shift)||path.size()<2||attrs.role.is_bridge()||attrs.role.is_support()||attrs.role.is_skirt()||
           attrs.role==ExtrusionRole::WipeTower||attrs.role==ExtrusionRole::Ironing||!std::isfinite(attrs.mm3_per_mm)||attrs.mm3_per_mm<=0||
           !std::isfinite(attrs.width)||attrs.width<=0||!std::isfinite(attrs.height)||attrs.height<=0){invalidate();return;}
        if(origin&&(std::abs(origin->x-shift.x)>1e-6||std::abs(origin->y-shift.y)>1e-6)){invalidate();return;}origin=shift;
        auto p=[&](const Slic3r::Point &pt){return XYZ{GCodeFormatter::quantize_xyzf(unscaled<double>(pt.x())+shift.x)-shift.x,
          GCodeFormatter::quantize_xyzf(unscaled<double>(pt.y())+shift.y)-shift.y,GCodeFormatter::quantize_xyzf(pending.proposal.floor_z)};};
        for(size_t i=1;i<path.size();++i){if(!path[i].linear()||path[i].height_fraction!=1.f||path[i].e_fraction!=1.f||path[i-1].height_fraction!=1.f){invalidate();return;}
            if(!floor.add({p(path[i-1].point),p(path[i].point),attrs.width,pending.proposal.floor_z-attrs.height})){invalidate();return;}}
    }
    std::string validate_and_exercise(GCodeWriter &writer) {
        if(!origin||!floor.known)return "Curved cap dry-run rejected: actual floor extrusion inventory incomplete.";
        const auto xy=origin.value();const auto &bed=config.bed_shape.values;
        if(bed.size()!=4)return "Curved cap dry-run rejected: non-rectangular build plate.";
        Rect bounds{1e9,1e9,-1e9,-1e9};for(auto &p:bed){bounds.x0=std::min(bounds.x0,p.x()-xy.x);bounds.y0=std::min(bounds.y0,p.y()-xy.y);bounds.x1=std::max(bounds.x1,p.x()-xy.x);bounds.y1=std::max(bounds.y1,p.y()-xy.y);}
        for(auto &p:bed){const double x=p.x()-xy.x,y=p.y()-xy.y;if(!(std::abs(x-bounds.x0)<.001||std::abs(x-bounds.x1)<.001)||!(std::abs(y-bounds.y0)<.001||std::abs(y-bounds.y1)<.001))
            return "Curved cap dry-run rejected: non-rectangular build plate.";}
        if(config.machine_max_feedrate_x.values.empty()||config.machine_max_feedrate_y.values.empty()||config.machine_max_feedrate_z.values.empty()||config.filament_max_volumetric_speed.values.empty())
            return "Curved cap dry-run rejected: missing machine limits.";
        CurvedMotionLimits lim{bounds,config.max_print_height.value,
            std::min(config.machine_max_feedrate_x.values.front(),config.machine_max_feedrate_y.values.front()),config.machine_max_feedrate_z.values.front(),
            config.filament_max_volumetric_speed.values.front(),.6,.06,pending.head.nozzle_diameter*.75,.25,.02,xy};
        auto roof=[&](XY p)->std::optional<double>{const Vec3d from(p.x,p.y,roof_top),dir(0.,0.,-1.);igl::Hit hit;
            const auto &m=pending.source_mesh.its;
            if(!AABBTreeIndirect::intersect_ray_first_hit(m.vertices,m.indices,mesh_tree,from,dir,hit)||!std::isfinite(hit.t)||hit.id<0||size_t(hit.id)>=m.indices.size())return {};
            const auto idx=m.indices[size_t(hit.id)];const Vec3d a=m.vertices[idx.x()].cast<double>(),b=m.vertices[idx.y()].cast<double>(),c=m.vertices[idx.z()].cast<double>();
            if((b-a).cross(c-a).z()<=1e-7)return {};return roof_top-hit.t;};
        const Vec3d start=GCodeFormatter::quantize(writer.get_position());
        // Require the real writer position to match the certified command frame.
        if((writer.get_position()-start).norm()>.001)return "Curved cap dry-run rejected: undocumented start position.";
        auto result=certify_curved_motions(pending.proposal,pending.head,floor,{start.x()-xy.x,start.y()-xy.y,start.z()},lim,roof);
        if(!result.certified)return "Curved cap dry-run rejected: "+result.reason;
        auto native=emit_certified_shells(writer,result);
        if(!native||native->empty())return "Curved cap dry-run rejected by native writer.";
        return "Curved cap dry-run certified "+std::to_string(result.moves.size())+" motions and "+std::to_string(result.total_volume)+
            " mm3 through the native writer; planar slice commit remains disabled, no G-code published.";
    }
};
}}}
#endif
