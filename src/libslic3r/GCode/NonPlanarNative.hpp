#ifndef slic3r_GCode_NonPlanarNative_hpp_
#define slic3r_GCode_NonPlanarNative_hpp_

#include "NonPlanarInventory.hpp"
#include "NonPlanarZFuzzy.hpp"
#include "NonPlanarEndpoint.hpp"
#include "NonPlanarClamp.hpp"
#include <map>
#include "../AABBTreeIndirect.hpp"
#include "../Print.hpp"
#include "../Layer.hpp"
#include "../Slicing.hpp"
#include "../Model.hpp"
#include "../TriangleMesh.hpp"
#include "../Geometry/ArcWelder.hpp"
#include "GCodeWriter.hpp"

namespace Slic3r { namespace GCode { namespace NonPlanar {

inline bool comments_only(const std::string &text)
{
    std::istringstream s(text);
    std::string line;
    while(std::getline(s,line)){
        const auto pos=line.find_first_not_of(" \t\r");
        if(pos!=std::string::npos && line[pos]!=';')return false;
    }
    return true;
}

class NativeState {
    const PrintObject *object;
    HeadEnvelope head;
    TriangleMesh mesh;
    AABBTreeIndirect::Tree<3,float> tree;
    double ray_start=0, nominal_z=0,previous_z=0,z_offset=0;
    double min_height=0,max_slope=0,max_drop=0;
    bool zaa=true, fuzzy=false;
    double fuzzy_requested=0, fuzzy_spacing=0;
    Beads previous,current;
    bool valid_layer=false,active_layer=false,have_previous=false;
    const bool enabled=true;
    std::size_t accepted=0, fallback_paths=0, clamped_paths=0;
    std::size_t seen=0, invalidations=0, outside_top=0;
    std::map<std::string,std::size_t> rejections;

    static XY local(const Slic3r::Point &p) {return {unscaled<double>(p.x()),unscaled<double>(p.y())};}
    static bool regular_segment(const Geometry::ArcWelder::Segment &p) {
        return p.linear() && p.height_fraction==1.f && p.e_fraction==1.f;
    }
    NativeState(const PrintObject *obj,HeadEnvelope envelope,TriangleMesh m,double offset,
                double min_h,double slope,double drop,bool zaa_on,bool fuzzy_on,double fuzzy_h,double fuzzy_d):
        object(obj),head(std::move(envelope)),mesh(std::move(m)),
        tree(AABBTreeIndirect::build_aabb_tree_over_indexed_triangle_set(mesh.its.vertices,mesh.its.indices,1e-5f)),
        ray_start(mesh.bounding_box().max.z()+1.),z_offset(offset),min_height(min_h),max_slope(slope),max_drop(drop),zaa(zaa_on),fuzzy(fuzzy_on),fuzzy_requested(fuzzy_h),fuzzy_spacing(fuzzy_d) {}

public:
    // Only configurations whose current-layer deposited inventory this writer
    // can fully account for are supported on the first implementation.
    static std::unique_ptr<NativeState> create(const Print &print, std::string &reason) {
        const auto &c=print.config();
        auto fail=[&](const char *why)->std::unique_ptr<NativeState>{reason=why;return nullptr;};
        auto envelope=deserialize_head(c.nonplanar_head_envelope.value);
        if(!envelope) return fail("missing or invalid verified head envelope");
        if(print.objects().size()!=1 || print.num_object_instances()!=1 || c.nozzle_diameter.values.size()!=1 ||
            c.complete_objects.value || c.spiral_vase.value || c.arc_fitting!=ArcFittingType::Disabled ||
            (c.wipe_tower.value && print.has_wipe_tower()) ||
            c.max_volumetric_extrusion_rate_slope_positive.value>0 || c.max_volumetric_extrusion_rate_slope_negative.value>0 ||
            !c.gcode_substitutions.values.empty() || !c.post_process.values.empty() ||
            !comments_only(c.before_layer_gcode.value) || !comments_only(c.layer_gcode.value) ||
            !print.model().custom_gcode_per_print_z().gcodes.empty() ||
            (c.skirts.value>0 && (c.skirt_height.value>1 || c.draft_shield!=dsDisabled)) ||
            c.gcode_flavor==gcfNoExtrusion)
            return fail("unsupported print mode; use one object/nozzle, no pressure/arc/spiral/extra layer commands");
        if(std::abs(c.nozzle_diameter.values.front()-envelope->nozzle_diameter)>.0001)
            return fail("verified head diameter does not match the selected nozzle");
        const auto *obj=print.objects().front();
        if(obj->has_support_material() || !obj->support_layers().empty() || obj->num_printing_regions()!=1 ||
            obj->model_object()->volumes.size()!=1 || !obj->model_object()->volumes.front()->is_model_part() ||
            obj->is_mm_painted() || obj->is_fuzzy_skin_painted() ||
            std::abs(obj->slicing_parameters().object_print_z_min)>.001 ||
            std::abs(obj->config().xy_size_compensation.value)>.0001)
            return fail("support, multiple regions, raft, painter or XY compensation outside first mode");
        const auto &region=obj->printing_region(0).config();
        if(region.scarf_seam_placement!=ScarfSeamPlacement::nowhere || region.ironing.value)
            return fail("scarf or ironing active; keep planar until their integration is verified");
        if(c.machine_max_feedrate_z.values.empty() || c.machine_max_acceleration_z.values.empty() ||
            !(std::isfinite(c.machine_max_feedrate_z.values.front()) && c.machine_max_feedrate_z.values.front()>0 &&
              std::isfinite(c.machine_max_acceleration_z.values.front()) && c.machine_max_acceleration_z.values.front()>0))
            return fail("Z machine speed/acceleration limit unavailable");
        if(!std::isfinite(c.nonplanar_min_height.value)||c.nonplanar_min_height.value<.04||c.nonplanar_min_height.value>.3||
            !std::isfinite(c.nonplanar_max_slope.value)||c.nonplanar_max_slope.value<1||c.nonplanar_max_slope.value>20||
            !std::isfinite(c.nonplanar_max_drop.value)||c.nonplanar_max_drop.value<.02||c.nonplanar_max_drop.value>.15)
            return fail("invalid contour limits");
        if(std::any_of(c.filament_shrinkage_compensation_xy.values.begin(),c.filament_shrinkage_compensation_xy.values.end(),[](double x){return std::abs(x)>.0001;}) ||
           std::any_of(c.filament_shrinkage_compensation_z.values.begin(),c.filament_shrinkage_compensation_z.values.end(),[](double x){return std::abs(x)>.0001;}))
            return fail("shrinkage compensation changes mesh frame");
        TriangleMesh src=obj->model_object()->raw_mesh();
        src.transform(obj->trafo_centered(),true);
        if(src.empty()||src.its.indices.size()>1000000||src.its.vertices.size()>1000000)
            return fail("empty or oversized source mesh");
        if(std::any_of(src.its.vertices.begin(),src.its.vertices.end(),[](const auto &v){
            return !v.allFinite() || v.cwiseAbs().maxCoeff()>10000.f;
        }))return fail("invalid source mesh");
        const auto bbox=src.bounding_box();
        if(std::abs(bbox.min.z())>.001 || std::abs(bbox.max.z()-unscaled<double>(obj->height()))>.01)
            return fail("source mesh is not aligned with sliced Z frame");
        const double fuzzy_h=c.nonplanar_z_fuzzy_inherit.value?region.fuzzy_skin_thickness.value:c.nonplanar_z_fuzzy_height.value;
        const double fuzzy_d=c.nonplanar_z_fuzzy_inherit.value?region.fuzzy_skin_point_dist.value:c.nonplanar_z_fuzzy_spacing.value;
        if(c.nonplanar_z_fuzzy_enabled.value&&(!std::isfinite(fuzzy_h)||fuzzy_h<=0||!std::isfinite(fuzzy_d)||fuzzy_d<.15||fuzzy_d>10))
            return fail("invalid fuzzy Z depth or spacing");
        reason="verified profile; only straight, exposed, supported top paths";
        return std::unique_ptr<NativeState>(new NativeState(obj,std::move(*envelope),std::move(src),c.z_offset.value,
          c.nonplanar_min_height.value,std::tan(c.nonplanar_max_slope.value*3.14159265358979323846/180.),c.nonplanar_max_drop.value,
          c.nonplanar_top_enabled.value,c.nonplanar_z_fuzzy_enabled.value,fuzzy_h,fuzzy_d));
    }

    void next_layer(double z){
        have_previous=active_layer;
        previous_z=nominal_z;
        previous=std::move(current);
        current=Beads{};
        nominal_z=z;
        valid_layer=have_previous && previous.known && z>previous_z;
        active_layer=true;
    }
    bool belongs(const Layer *layer,const PrintObject *o) const {
        return enabled && active_layer && layer && o==object && layer->object()==object &&
               std::abs(layer->print_z+z_offset-nominal_z)<.001;
    }
    void invalidate(){current.invalidate();valid_layer=false;++invalidations;}
    void note_top_not_belonging(){++outside_top;}
    bool is_active() const {return active_layer;}
    std::size_t count()const{return accepted;}
    std::size_t fallbacks()const{return fallback_paths;}
    std::string diagnostics()const{
        std::string out="seen="+std::to_string(seen)+" invalidations="+std::to_string(invalidations)+" outside_top="+std::to_string(outside_top)+" clamped="+std::to_string(clamped_paths);
        for(const auto &[reason,n]:rejections)out+=" "+reason+"="+std::to_string(n);
        return out;
    }

    std::optional<double> roof(XY p)const{
        const Vec3d origin(p.x,p.y,ray_start),dir(0.,0.,-1.);
        igl::Hit hit;
        if(!AABBTreeIndirect::intersect_ray_first_hit(mesh.its.vertices,mesh.its.indices,tree,origin,dir,hit)||
           !std::isfinite(hit.t)||hit.id<0||std::size_t(hit.id)>=mesh.its.indices.size())return {};
        const auto &i=mesh.its.indices[std::size_t(hit.id)];
        const Vec3d a=mesh.its.vertices[i.x()].cast<double>(),bb=mesh.its.vertices[i.y()].cast<double>(),cc=mesh.its.vertices[i.z()].cast<double>();
        const Vec3d n=(bb-a).cross(cc-a);
        if(!(n.z()>1e-10)||std::hypot(n.x(),n.y())>n.z()*max_slope)return {};
        double z=ray_start-hit.t+z_offset;
        if(!std::isfinite(z))return {};
        return z;
    }
    std::optional<Geometry::ArcWelder::Path> contour(const ExtrusionAttributes &attrs,const Geometry::ArcWelder::Path &path) {
        if(attrs.role!=ExtrusionRole::TopSolidInfill)return {};
        ++seen;
        std::string why;
        auto fail=[&](const char *reason)->std::optional<Geometry::ArcWelder::Path>{++fallback_paths;++rejections[reason];return {};};
        const double h=attrs.height, width=attrs.width;
        if(!valid_layer||!current.known||!previous.known)return fail("inventory");
        if(path.size()<2||attrs.maybe_self_crossing)return fail("path_topology");
        if(!std::isfinite(h)||!std::isfinite(width)||std::abs(nominal_z-previous_z-h)>.001||h<=min_height||width<h)return fail("thickness");
        if(!std::all_of(path.begin(),path.end(),regular_segment))return fail("nonlinear_or_scarf");
        const XY start=local(path.front().point),end=local(path.back().point);
        const double len=distance(start,end);
        if(len<2.)return fail("short_path"); // short paths remain flat (safe endpoints).
        const double ux=(end.x-start.x)/len,uy=(end.y-start.y)/len;
        const double nx=-uy,ny=ux;
        std::vector<XY> pts;
        pts.reserve(path.size());
        double last=-1.;
        for(auto &s:path){
            const auto p=local(s.point);
            const double along=(p.x-start.x)*ux+(p.y-start.y)*uy;
            if(std::abs((p.x-start.x)*nx+(p.y-start.y)*ny)>.002||along+1e-7<last)return fail("connected_noncollinear");
            pts.push_back(p);last=along;
        }
        // Verify support from emitted beads at the centre and footprint sides.
        // Query topmost upwards source face (never a cavity below the mesh).
        // Both margins are evaluated before any change to the original path.
        auto surface=[&](XY p)->std::optional<VerticalSample>{
            if(!previous.supports(p,previous_z)){why="support_center";return {};}
            // Reject narrow edges or footprint support that is not proven.
            for(double d:{-.20*width,.20*width}){
                const XY edge{p.x+d*nx,p.y+d*ny};
                if(!previous.supports(edge,previous_z)){why="support_edge";return {};}
            }
            auto z=roof(p);
            if(!z){why="roof_ray";return {};}
            if(*z<nominal_z-max_drop-1e-6){why="roof_below_limit";return {};}
            if(!fuzzy){
                // Preserve the original ZAA behavior when texture is not selected.
                for(double d:{-.20*width,.20*width}){
                    const auto side=roof({p.x+d*nx,p.y+d*ny});
                    if(!side||std::abs(*side-*z)>max_slope*std::abs(d)+.001){why="roof_discontinuity";return {};}
                }
                return VerticalSample{*z,previous_z};
            }
            // Check the adjacent footprint too for a discontinuity and certify
            // the source roof as near-horizontal before any texture is used.
            const double flat_slope=std::tan(8.*3.14159265358979323846/180.);
            bool near_horizontal=true;
            for(const XY delta:{XY{-.20*width*nx,-.20*width*ny},XY{.20*width*nx,.20*width*ny},
                                XY{-.20*width*ux,-.20*width*uy},XY{.20*width*ux,.20*width*uy}}){
                const auto side=roof({p.x+delta.x,p.y+delta.y});
                if(!side||std::abs(*side-*z)>max_slope*.20*width+.001){why="roof_discontinuity";return {};}
                near_horizontal=near_horizontal && std::abs(*side-*z)<=flat_slope*.20*width+.001;
            }
            if(!fuzzy || !near_horizontal){if(!zaa){why="not_horizontal";return {};}return VerticalSample{*z,previous_z};}
            // TopSolidInfill may occur below another surface; the original
            // highest upward mesh hit must be within this layer's envelope.
            if(*z>nominal_z+h*.5+.001){why="roof_above_layer";return {};}
            double base=zaa?std::min(*z,nominal_z):nominal_z;
            const double amp=fuzzy_effective_amplitude(fuzzy_requested,fuzzy_spacing,h,min_height,max_drop,max_slope*.5);
            const auto depth=fuzzy_depth(p,amp,fuzzy_spacing);
            if(!depth){why="invalid_texture";return {};}
            const double room=std::max(0.,std::min(base-previous_z-min_height,base-nominal_z+max_drop));
            return VerticalSample{base-std::min(*depth,room),previous_z};
        };
        Beads tentative;
        auto swept=[&](XYZ a,XYZ b){
            // Evaluate full tool against already emitted material. For the
            // candidate's own contiguous extrusion only, its tiny contact
            // disc may touch new material; all other bands remain tested.
            if(!clear_head(current,a,b,head,nominal_z,std::min(a.z,b.z)-previous_z)){why="head_current_layer";return Clearance::blocked;}
            if(!clear_head(tentative,a,b,head,nominal_z,std::min(a.z,b.z)-previous_z,true)){why="head_same_strand";return Clearance::blocked;}
            if(!tentative.add({a,b,width,previous_z})){why="tentative_inventory";return Clearance::unknown;}
            return Clearance::clear;
        };
        const Options opt{nominal_z,h,width,min_height,max_slope,.1,.7,20000,.7};
        // Geometry is immutable during collision correction: generate the
        // desired plan once, then certify it against the real material state.
        Plan p=plan_top_path(pts,opt,surface,[](XYZ,XYZ){return Clearance::clear;});
        if(p.status!=Status::changed){
            if(!why.empty())return fail(why.c_str());
            switch(p.status){case Status::unchanged:return fail("unchanged");case Status::unsafe:return fail("slope_or_gap");
                case Status::invalid:return fail("invalid_geometry");case Status::ambiguous:return fail("ambiguous_surface");default:return fail("unknown");}
        }
        const auto certify=[&](const Plan &candidate){
            tentative.reset();why.clear();
            for(std::size_t i=1;i<candidate.points.size();++i)
                if(swept(candidate.points[i-1].xyz,candidate.points[i].xyz)!=Clearance::clear)return false;
            return true;
        };
        bool used_clamp=false;
        if(!certify(p)){
            // Only confirmed current-layer obstacles are candidates for a
            // raise-only correction. Uncertain material and same-strand/body
            // collisions retain the original atomic planar fallback.
            if(why!="head_current_layer"||!current.tops_at_or_below(nominal_z))return fail(why.empty()?"head_unknown":why.c_str());
            auto current_only=[&](XYZ a,XYZ b){
                if(!current.known)return Clearance::unknown;
                return clear_head(current,a,b,head,nominal_z,std::min(a.z,b.z)-previous_z)?Clearance::clear:Clearance::blocked;
            };
            Plan raised=clamp_top_to_baseline(p,opt,current_only);
            if(raised.status==Status::unchanged)return fail("head_current_layer_clamp_no_relief");
            if(raised.status!=Status::changed)return fail("head_current_layer_clamp_unproven");
            // The narrow-phase clamp is not itself authorization to emit:
            // replay every corrected segment from a fresh tentative inventory.
            // In particular, re-check the full tool against the new own strand.
            if(!certify(raised))return fail(why.empty()?"clamp_recertification":why.c_str());
            p=std::move(raised);used_clamp=true;
        }
        Geometry::ArcWelder::Path out;
        out.reserve(p.points.size());
        for(std::size_t i=0;i<p.points.size();++i){
            const auto &q=p.points[i];
            Geometry::ArcWelder::Segment s;
            if(i==0 || i+1==p.points.size()) {
                const auto &endpoint=i==0?path.front().point:path.back().point;
                const auto exact=exact_plan_endpoint(q,endpoint,nominal_z);
                if(!exact)return fail("endpoint_rounding");
                s.point=*exact;
            } else s.point=Slic3r::Point::new_scale(q.xyz.x,q.xyz.y);
            s.height_fraction=static_cast<float>(q.height_fraction);
            s.e_fraction=static_cast<float>(q.e_fraction);
            if(!out.empty() && out.back().point==s.point)return fail("rounded_duplicate");
            out.push_back(s);
        }
        if(out.front().point!=path.front().point||out.back().point!=path.back().point)return fail("endpoint_rounding");
        ++accepted;if(used_clamp)++clamped_paths;
        return out;
    }
    void record(const ExtrusionAttributes &attr,const Geometry::ArcWelder::Path &path,bool contoured) {
        if(!active_layer||!current.known||path.size()<2)return;
        if(attr.role.is_skirt()||attr.role.is_support()||attr.role==ExtrusionRole::WipeTower){
            // First-layer brim/skirt are below every contoured layer.
            if(have_previous) invalidate();
            return;
        }
        if(!std::isfinite(attr.mm3_per_mm)||!(attr.mm3_per_mm>0)){invalidate();return;}
        if(!std::isfinite(attr.height)||!std::isfinite(attr.width)||attr.height<=0||attr.width<=0||
           !std::all_of(path.begin(),path.end(),[&](const auto &s){
             return s.linear() && (contoured || regular_segment(s));
           })){invalidate();return;}
        for(std::size_t i=1;i<path.size();++i){
            auto a=local(path[i-1].point),b=local(path[i].point);
            const double za=nominal_z+(double(path[i-1].height_fraction)-1)*attr.height;
            const double zb=nominal_z+(double(path[i].height_fraction)-1)*attr.height;
            if(!current.add({{a.x,a.y,za},{b.x,b.y,zb},attr.width,nominal_z-attr.height})){
                invalidate();return;
            }
        }
    }
};

}}}
#endif
