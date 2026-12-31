#include "../../src/libslic3r/GCode/NonPlanarCurvedShellPlanner.hpp"
#include <cassert>
#include <iostream>
using namespace Slic3r::GCode::NonPlanar;
int main(){
    const Rect r{0,0,20,20}; CapOptions opt;
    auto roof=[](XY p)->std::optional<double>{return 4.4+.015*p.x;};
    const auto plan=propose_cap(r,4.,opt,roof);
    std::cout<<plan.reason<<" volume="<<plan.volume<<"\n";
    assert(plan.state==CurvedCapProposal::State::geometry_only && plan.shells.size()==3);
    assert(plan.roof_max-plan.roof_min>.2); // relief greater than one .2 mm layer
    for(std::size_t k=0;k<plan.shells.size();++k){const auto &shell=plan.shells[k];assert(shell.index==k+1&&shell.runs.size()>10&&shell.runs.front().perimeter);
        for(const auto &run:shell.runs)for(const auto &span:run.spans){
            assert(span.volume>0 && span.height_a>=opt.min_height && span.height_b<=opt.max_height);
            assert(std::abs(span.a.z-(4.+(k+1)*(*roof({span.a.x,span.a.y})-4.)/3.))<1e-8);
            assert(std::hypot(span.b.x-span.a.x,span.b.y-span.a.y)<=opt.step+1e-8);
        }
    }
    assert(propose_cap(r,4.,opt,[](XY)->std::optional<double>{return 4.5;}).state==CurvedCapProposal::State::rejected);
    assert(propose_cap(r,4.,opt,[](XY p)->std::optional<double>{if(p.x>5&&p.x<6)return {};return 4.4+.015*p.x;}).state==CurvedCapProposal::State::rejected);
    assert(propose_cap(r,4.,opt,[](XY p)->std::optional<double>{return p.x<10?4.4:4.7;}).state==CurvedCapProposal::State::rejected);
    assert(propose_cap(r,4.,opt,[](XY p)->std::optional<double>{return 4.05+.01*p.x;}).state==CurvedCapProposal::State::rejected);
    assert(propose_cap(r,4.,opt,[](XY p)->std::optional<double>{return 4.8+.02*p.x;}).state==CurvedCapProposal::State::rejected);
    opt.max_segments=1000; assert(propose_cap(r,4.,opt,roof).state==CurvedCapProposal::State::rejected);
    std::cout<<"Curved cap 3-shell geometry, bounded height/slope, volume and fallback tests passed\n";
}
