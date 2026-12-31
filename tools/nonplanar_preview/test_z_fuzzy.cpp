#include "../../src/libslic3r/GCode/NonPlanarZFuzzy.hpp"
#include <cassert>
#include <iostream>
using namespace Slic3r::GCode::NonPlanar;
int main(){
    const double amp=fuzzy_effective_amplitude(.3,.8,.2,.06,.10,.10);
    assert(amp>0 && amp<=.1 && amp<=.14);
    assert(fuzzy_effective_amplitude(.1,.8,.05,.06,.1,.1)==0);
    assert(fuzzy_effective_amplitude(.1,.1,.2,.06,.1,.1)==0);
    assert(!fuzzy_depth({0,0},.1,.1));
    for(int y=-10;y<10;++y)for(int x=-100;x<100;++x){XY a{x*.03,y*.04},b{(x+1)*.03,y*.04};
        double z=*fuzzy_depth(a,amp,.8),z2=*fuzzy_depth(b,amp,.8);
        assert(z>=0&&z<=amp&&z==*fuzzy_depth(a,amp,.8));
        assert(std::abs(z-z2)<=.1*.03+1e-8);
    }
    auto surface=[&](XY p)->std::optional<VerticalSample>{return VerticalSample{1.-*fuzzy_depth(p,amp,.8),.8};};
    Options opt{1.,.2,.42,.06,.2,.1,.7,10000,.7};
    auto clear=[](XYZ,XYZ){return Clearance::clear;};
    auto plan=plan_top_path({{0,0},{10,0}},opt,surface,clear);
    assert(plan.status==Status::changed && plan.points.front().xyz.z==1. && plan.points.back().xyz.z==1.);
    for(auto &p:plan.points)assert(p.xyz.z<=1. && p.xyz.z>=.9 && p.e_fraction>0);
    assert(plan_top_path({{0,0},{10,0}},opt,surface,[](XYZ,XYZ){return Clearance::blocked;}).status==Status::unsafe);
    std::cout<<"Deterministic fuzzy Z, bounded thickness and slope, endpoint continuity and collision fallback passed\n";
}
