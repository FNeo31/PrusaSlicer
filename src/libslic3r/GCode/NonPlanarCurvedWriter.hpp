#ifndef slic3r_GCode_NonPlanarCurvedWriter_hpp_
#define slic3r_GCode_NonPlanarCurvedWriter_hpp_
// SPDX-License-Identifier: AGPL-3.0-or-later
#include "NonPlanarCurvedEmitter.hpp"
#include "GCodeWriter.hpp"
#include "../Extruder.hpp"

namespace Slic3r { namespace GCode { namespace NonPlanar {
// This builds native writer G-code from a fully certified motion sequence.
// The production slice transaction is deliberately still gated until the
// actual floor capture, layer cache replacement, G-code processor/cooling
// integration and linked slicer regression are complete. No raw file writer.
// No output or writer mutation on rejected/stale command sequences.
inline std::optional<std::string> emit_certified_shells(GCodeWriter &writer,const CertifiedCurvedMotions &plan){
    if(!plan.certified||plan.moves.empty()||writer.multiple_extruders||!writer.extruder()||writer.extrusion_axis().empty()||
       !std::isfinite(plan.total_volume)||plan.total_volume<=0||!finite(plan.machine_origin))return {};
    const double conversion=writer.extruder()->e_per_mm3();
    if(!std::isfinite(conversion)||conversion<=0)return {};
    auto machine=[&](XYZ q){return Vec3d(q.x+plan.machine_origin.x,q.y+plan.machine_origin.y,q.z);};
    if((writer.get_position()-machine(plan.moves.front().from)).norm()>.001)return {};
    XYZ last=plan.moves.front().from;double total=0;unsigned shell=0;
    for(auto &m:plan.moves){
        if(!finite(m.from)||!finite(m.to)||!near(m.from,last)||!std::isfinite(m.volume)||m.volume<0||
           !std::isfinite(m.speed)||m.speed<0||m.shell<shell)return {};
        last=m.to;shell=m.shell;
        const Vec3d target=machine(m.to);
        if((GCodeFormatter::quantize(target)-target).norm()>1e-7)return {}; // proof must cover actual rounded commands
        if(m.type==CurvedMotion::Type::extrude){
            if(!(m.volume>0&&m.speed>0&&conversion*m.volume>=.00001))return {}; // never emit a zero-rounded extrusion
            total+=m.volume;
        }else if(m.volume!=0)return {};
        if((m.type==CurvedMotion::Type::travel_xy||m.type==CurvedMotion::Type::travel_z)&&m.speed<=0)return {};
        if(m.type==CurvedMotion::Type::travel_xy&&std::abs(m.to.z-m.from.z)>1e-8)return {};
        if(m.type==CurvedMotion::Type::travel_z&&(std::abs(m.to.x-m.from.x)>1e-8||std::abs(m.to.y-m.from.y)>1e-8))return {};
    }
    if(std::abs(total-plan.total_volume)>std::max(1e-6,plan.total_volume*.001))return {};
    // All checks above precede the first mutation. A native writer exception
    // must abort export (never attempt to publish a partially written program).
    struct RestoreSpeed {GCodeWriter &w;double xy,z;~RestoreSpeed(){w.config.travel_speed.value=xy;w.config.travel_speed_z.value=z;}};
    RestoreSpeed saved{writer,writer.config.travel_speed.value,writer.config.travel_speed_z.value};
    std::string output;unsigned current_shell=0;bool wall=false,first_extrusion=true;
    for(auto &m:plan.moves){
        if(m.shell!=current_shell){current_shell=m.shell;output+="; NONPLANAR_CURVED_SHELL "+std::to_string(current_shell)+"\n";first_extrusion=true;}
        switch(m.type){
        case CurvedMotion::Type::retract:output+=writer.retract();break;
        case CurvedMotion::Type::unretract:output+=writer.unretract();break;
        case CurvedMotion::Type::travel_z:
            writer.config.travel_speed_z.value=m.speed;
            output+=writer.travel_to_z(m.to.z,"curved shell clearance");break;
        case CurvedMotion::Type::travel_xy:
            writer.config.travel_speed.value=m.speed;
            output+=writer.travel_to_xy(machine(m.to).head<2>(),"curved shell safe travel");break;
        case CurvedMotion::Type::extrude:
            if(first_extrusion||wall!=m.perimeter){wall=m.perimeter;first_extrusion=false;
                output+=wall?";TYPE:External perimeter\n":";TYPE:Solid infill\n";}
            output+=writer.set_speed(m.speed*60.);
            output+=writer.extrude_to_xyz(machine(m.to),conversion*m.volume,"curved shell");break;
        }
    }
    return output;
}
}}}
#endif
