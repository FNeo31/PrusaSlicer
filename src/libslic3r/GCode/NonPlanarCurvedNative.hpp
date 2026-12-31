#ifndef slic3r_GCode_NonPlanarCurvedNative_hpp_
#define slic3r_GCode_NonPlanarCurvedNative_hpp_
// SPDX-License-Identifier: AGPL-3.0-or-later
#include "NonPlanarCurvedShellPlanner.hpp"
#include "NonPlanarInventory.hpp"
#include "../AABBTreeIndirect.hpp"
#include "../Print.hpp"
#include "../Layer.hpp"
#include "../TriangleMesh.hpp"
#include "../Slicing.hpp"
#include "../Model.hpp"
#include "../ClipperUtils.hpp"

namespace Slic3r { namespace GCode { namespace NonPlanar {
struct PendingRegionCut {
    std::size_t layer;
    SurfaceCollection original, replacement;
};
struct NativeCurvedTransaction {
    CurvedCapProposal proposal;
    HeadEnvelope head;
    TriangleMesh source_mesh;
    std::vector<PendingRegionCut> cuts;
    // Intentionally NOT commit-ready. Pending cuts are atomic with a future
    // certified native emitter; applying them early would remove plastic without
    // replacement shells. Retain the original layers in this candidate.
    bool export_ready() const { return false; }
};
inline bool cap_comments_only(const std::string &text){std::istringstream input(text);std::string line;
    while(std::getline(input,line)){auto at=line.find_first_not_of(" \t\r");if(at!=std::string::npos&&line[at]!=';')return false;}return true;}
inline bool same_rectangle(const ExPolygon &e,const Rect &r) {
    if(!e.holes.empty()||e.contour.points.size()<4)return false;
    const auto b=get_extents(e);
    if(std::abs(unscaled<double>(b.min.x())-r.x0)>.001||std::abs(unscaled<double>(b.max.x())-r.x1)>.001||
       std::abs(unscaled<double>(b.min.y())-r.y0)>.001||std::abs(unscaled<double>(b.max.y())-r.y1)>.001)return false;
    const double area=e.area()*SCALING_FACTOR*SCALING_FACTOR;
    return std::abs(area-(r.x1-r.x0)*(r.y1-r.y0))<.01;
}
inline std::optional<NativeCurvedTransaction> prepare_curved_transaction(const PrintObject &o, std::string &reason) {
    auto fail=[&](const char *r)->std::optional<NativeCurvedTransaction>{reason=r;return {};};
    const Print &print=*o.print();const auto &c=print.config();
    auto head=deserialize_head(c.nonplanar_head_envelope.value);
    if(!head||c.nozzle_diameter.values.size()!=1||std::abs(head->nozzle_diameter-c.nozzle_diameter.values[0])>.0001)
        return fail("verified printhead envelope and matching nozzle required");
    if(print.objects().size()!=1||print.num_object_instances()!=1||o.num_printing_regions()!=1||
       o.model_object()->volumes.size()!=1||!o.model_object()->volumes.front()->is_model_part()||
       o.has_support_material()||o.has_brim()||o.is_mm_painted()||o.is_fuzzy_skin_painted()||
       c.complete_objects.value||c.spiral_vase.value||c.wipe_tower.value||c.skirts.value!=0||
       c.arc_fitting!=ArcFittingType::Disabled||std::abs(c.z_offset.value)>.0001||
       !cap_comments_only(c.start_gcode.value)||!cap_comments_only(c.before_layer_gcode.value)||!cap_comments_only(c.layer_gcode.value)||
       !c.post_process.values.empty()||!c.gcode_substitutions.values.empty()||!print.model().custom_gcode_per_print_z().gcodes.empty()||
       c.max_volumetric_extrusion_rate_slope_positive.value>0||c.max_volumetric_extrusion_rate_slope_negative.value>0||
       std::abs(o.config().xy_size_compensation.value)>.0001||
       std::abs(o.slicing_parameters().object_print_z_min)>.001||o.layer_count()<5)
        return fail("experimental rectangular cap requires one normal object and no raft, supports, brim or extra paths");
    if(std::any_of(c.filament_shrinkage_compensation_xy.values.begin(),c.filament_shrinkage_compensation_xy.values.end(),[](double x){return std::abs(x)>.0001;})||
       std::any_of(c.filament_shrinkage_compensation_z.values.begin(),c.filament_shrinkage_compensation_z.values.end(),[](double x){return std::abs(x)>.0001;}))
        return fail("shrinkage compensation changes mesh frame");
    const auto &reg=o.printing_region(0).config();
    if(reg.scarf_seam_placement!=ScarfSeamPlacement::nowhere||reg.ironing.value)
        return fail("scarf and ironing cannot yet be used with curved shells");
    TriangleMesh mesh=o.model_object()->raw_mesh();mesh.transform(o.trafo_centered(),true);
    if(mesh.empty()||mesh.its.indices.size()>1000000||its_num_open_edges(mesh.its)!=0)
        return fail("closed source mesh required");
    const auto bbox=mesh.bounding_box();
    const Rect rect{bbox.min.x(),bbox.min.y(),bbox.max.x(),bbox.max.y()};
    CapOptions opt; opt.shells=unsigned(c.nonplanar_curved_shells.value);opt.width=head->nozzle_diameter*1.05;
    opt.min_height=std::max(.06,head->nozzle_diameter*.2);opt.max_height=head->nozzle_diameter*.75;
    opt.max_slope=std::tan(12.*3.14159265358979323846/180.);
    if(opt.shells<2||opt.shells>8||!finite(XY{rect.x0,rect.y0})||!finite(XY{rect.x1,rect.y1})||
       !std::isfinite(bbox.max.z())||std::abs(bbox.min.z())>.001)
        return fail("invalid cap geometry or shell count");
    // The first native mode is deliberately restricted to a closed prismatic
    // cap: all upward faces form a gentle roof, all remaining faces above
    // the proposed horizontal floor are vertical on the footprint boundary.
    // A disconnected component, hole, cavity, roof overhang or non-rectangular
    // wall makes the proposal invalid rather than losing material.
    double roof_min=std::numeric_limits<double>::infinity(),roof_max=-roof_min;
    auto normal=[](const Vec3d&a,const Vec3d&b,const Vec3d&cc){return Vec3d((b-a).cross(cc-a));};
    for(auto &i:mesh.its.indices){const Vec3d a=mesh.its.vertices[i.x()].cast<double>(),b=mesh.its.vertices[i.y()].cast<double>(),cc=mesh.its.vertices[i.z()].cast<double>();
        auto n=normal(a,b,cc);if(!(n.norm()>1e-10))return fail("degenerate source triangle");
        if(n.z()>1e-7){if(std::hypot(n.x(),n.y())>n.z()*opt.max_slope+1e-7)return fail("roof exceeds slope limit");
            roof_min=std::min({roof_min,a.z(),b.z(),cc.z()});roof_max=std::max({roof_max,a.z(),b.z(),cc.z()});}
    }
    if(!std::isfinite(roof_min)||roof_max-roof_min<.025||std::abs(roof_max-bbox.max.z())>.001)
        return fail("no full non-planar roof candidate");
    std::size_t floor_i=o.layer_count();double error=std::numeric_limits<double>::infinity();
    for(std::size_t i=1;i+1<o.layer_count();++i){const auto *L=o.get_layer(int(i));
        if(L->lslices.size()!=1||!same_rectangle(L->lslices.front(),rect))continue;
        if((roof_min-L->print_z)/opt.shells<opt.min_height||(roof_max-L->print_z)/opt.shells>opt.max_height)continue;
        const double e=std::abs((roof_min+roof_max)*.5-L->print_z-opt.shells*.2);
        if(e<error){floor_i=i;error=e;}
    }
    if(floor_i==o.layer_count())return fail("no actual planar layer supports all proposed shells");
    const double floor=o.get_layer(int(floor_i))->print_z;
    for(auto &i:mesh.its.indices){const Vec3d a=mesh.its.vertices[i.x()].cast<double>(),b=mesh.its.vertices[i.y()].cast<double>(),cc=mesh.its.vertices[i.z()].cast<double>();
        if(std::max({a.z(),b.z(),cc.z()})<=floor+1e-6)continue;
        const Vec3d n=normal(a,b,cc);
        if(n.z()>1e-7)continue;
        const auto side=[&](int dim,double value){return std::abs(a[dim]-value)<.001&&std::abs(b[dim]-value)<.001&&std::abs(cc[dim]-value)<.001;};
        if(std::abs(n.z())>1e-7||!(side(0,rect.x0)||side(0,rect.x1)||side(1,rect.y0)||side(1,rect.y1)))return fail("internal or sloped underside in curved cap");
    }
    auto tree=AABBTreeIndirect::build_aabb_tree_over_indexed_triangle_set(mesh.its.vertices,mesh.its.indices,1e-5f);
    auto roof=[&](XY p)->std::optional<double>{
        // Points exactly on the model boundary can hit the side rather than
        // the roof. Clamp only these boundary samples by a few microns; wall
        // geometry above was verified independently and real paths are inset.
        const double x=std::clamp(p.x,rect.x0+1e-5,rect.x1-1e-5),y=std::clamp(p.y,rect.y0+1e-5,rect.y1-1e-5);
        const Vec3d from(x,y,bbox.max.z()+1.),dir(0.,0.,-1.);igl::Hit hit;
        if(!AABBTreeIndirect::intersect_ray_first_hit(mesh.its.vertices,mesh.its.indices,tree,from,dir,hit)||!std::isfinite(hit.t)||hit.id<0||std::size_t(hit.id)>=mesh.its.indices.size())return {};
        const auto idx=mesh.its.indices[std::size_t(hit.id)];
        const Vec3d a=mesh.its.vertices[idx.x()].cast<double>(),b=mesh.its.vertices[idx.y()].cast<double>(),cc=mesh.its.vertices[idx.z()].cast<double>();
        const Vec3d n=normal(a,b,cc);if(n.z()<=1e-7||std::hypot(n.x(),n.y())>n.z()*opt.max_slope+1e-7)return {};
        return from.z()-hit.t;
    };
    NativeCurvedTransaction tr;tr.head=std::move(*head);tr.proposal=propose_cap(rect,floor,opt,roof);
    if(tr.proposal.state!=CurvedCapProposal::State::geometry_only){reason=tr.proposal.reason;return {};}
    tr.proposal.floor_layer=floor_i;
    // Prepare the actual pre-infill region replacement transaction. In the
    // rectangular whole-cap restriction every original planar slice above the
    // floor belongs to the replacement. Nothing is mutated; future commit
    // must regenerate islands, upper/lower graphs and layer caches atomically.
    for(std::size_t i=floor_i+1;i<o.layer_count();++i){
        const Layer *L=o.get_layer(int(i));if(L->region_count()!=1)return fail("layer region changed");
        const auto &original=L->get_region(0)->slices();
        for(auto &s:original.surfaces){
            if(!s.expolygon.holes.empty())return fail("hole in a replaced planar slice");
            for(auto &pt:s.expolygon.contour.points){double x=unscaled<double>(pt.x()),y=unscaled<double>(pt.y());
                if(x<rect.x0-.001||x>rect.x1+.001||y<rect.y0-.001||y>rect.y1+.001)return fail("slice extends outside curved cap");}
        }
        tr.cuts.push_back({i,original,SurfaceCollection{}});
    }
    if(tr.cuts.empty())return fail("nothing to replace");
    tr.source_mesh=std::move(mesh);
    reason=tr.proposal.reason;return tr;
}
}}}
#endif
