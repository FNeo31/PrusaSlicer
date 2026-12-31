#include "../../src/libslic3r/GCode/NonPlanarCurvedEmitter.hpp"
#include <cassert>
#include <iostream>
using namespace Slic3r::GCode::NonPlanar;
int main(){
    const Rect r{0,0,20,20}; CapOptions opt;
    auto roof=[](XY p)->std::optional<double>{return 4.4+.015*p.x;};
    auto p=propose_cap(r,4.,opt,roof);assert(p.state==CurvedCapProposal::State::geometry_only);
    // Synthetic point-like tip and tall body, for testing the mathematics only.
    const HeadEnvelope head{.4,.15,{{{-.02,-.02,0},{.02,.02,.025}},{{-.15,-.15,.2},{.15,.15,.25}},{{-.5,-.5,2},{.5,.5,2.1}}}};
    Beads floor;
    for(int j=0;j<=100;++j)assert(floor.add({{0,.2*j,4.},{20,.2*j,4.},.42,3.8}));
    const CurvedMotionLimits lim{{-1,-1,22,22},10,20,2,2,.6,.06,.3,.25,.02};
    auto result=certify_curved_motions(p,head,floor,{0,0,4.},lim,roof);
    std::cout<<result.reason<<" moves="<<result.moves.size()<<"\n";
    // Safety fence: an uncertified candidate must never expose even a partial set of commands.
    assert(result.certified&&!result.moves.empty()&&result.total_volume>0);
    for(auto&m:result.moves){
        if(m.type==CurvedMotion::Type::extrude)assert(m.volume>0&&m.speed>0&&m.speed<=10);
    }
    auto translated=lim;translated.machine_origin={.0004,.0007};
    auto shifted=certify_curved_motions(p,head,floor,{-.0004,.0003,4.},translated,roof);
    assert(shifted.certified&&!shifted.moves.empty());
    for(auto &m:shifted.moves){double x=m.to.x+translated.machine_origin.x,y=m.to.y+translated.machine_origin.y;
        assert(std::abs(x*1000-std::round(x*1000))<1e-6&&std::abs(y*1000-std::round(y*1000))<1e-6);}
    Beads obstructed=floor;assert(obstructed.add({{10,0,4.2},{10,20,4.2},.42,4.}));
    auto obstruction=certify_curved_motions(p,head,obstructed,{0,0,4.},lim,roof);
    assert(!obstruction.certified&&obstruction.moves.empty());
    Beads incomplete;assert(!certify_curved_motions(p,head,incomplete,{0,0,4.},lim,roof).certified);
    auto blocked=lim;blocked.maximum_z=5;auto b=certify_curved_motions(p,head,floor,{0,0,4.},blocked,roof);assert(!b.certified&&b.moves.empty());
    auto damaged=p;damaged.shells[1].runs.front().spans[0].volume*=2;
    b=certify_curved_motions(damaged,head,floor,{0,0,4.},lim,roof);assert(!b.certified&&b.moves.empty());
    std::cout<<"Atomic failure, floor coverage and travel bounds tests passed\n";
}
