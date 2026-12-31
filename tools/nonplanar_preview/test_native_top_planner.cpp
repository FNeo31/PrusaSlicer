#include "../../src/libslic3r/GCode/NonPlanarTopPlanner.hpp"
#include <cassert>
#include <iostream>

using namespace Slic3r::GCode::NonPlanar;
int main()
{
    const Options o{1.0,.2,.4,.06,.5,.1,.4};
    const std::vector<XY> line{{0,0},{1,0},{4,0}};
    size_t screened = 0;
    auto clear = [&](XYZ a, XYZ b) { ++screened; assert(std::hypot(b.x-a.x,b.y-a.y)<=.100001); return Clearance::clear; };
    auto slope = [](XY p)->std::optional<VerticalSample> {return VerticalSample{.90 + p.x*.01,.8};};
    auto r=plan_top_path(line,o,slope,clear);
    assert(r.status==Status::changed && r.points.size()==41 && screened==40);
    assert(r.points.front().xyz.x==0 && r.points.back().xyz.x==4);
    assert(std::abs(r.points.front().xyz.z-1)<1e-10 && std::abs(r.points.back().xyz.z-1)<1e-10);
    double nominal_volume=0,volume=0;
    for(size_t i=1;i<r.points.size();++i){
        const auto a=r.points[i-1],b=r.points[i];
        double run=std::hypot(a.xyz.x-b.xyz.x,a.xyz.y-b.xyz.y);
        assert(b.xyz.z<=1 && b.xyz.z>=.86-1e-8);
        assert(b.height_fraction>=.3-1e-8 && b.height_fraction<=1 && b.e_fraction>0 && b.e_fraction<=1+1e-8);
        nominal_volume+=run*bead_area(o.line_width,o.layer_height);
        volume+=run*bead_area(o.line_width,o.layer_height)*b.e_fraction;
    }
    assert(volume<nominal_volume);
    auto flat=[](XY)->std::optional<VerticalSample>{return VerticalSample{1.,.8};};
    assert(plan_top_path(line,o,flat,clear).status == Status::unchanged);
    auto ambiguous=[](XY)->std::optional<VerticalSample>{return std::nullopt;};
    assert(plan_top_path(line,o,ambiguous,clear).status == Status::ambiguous);
    auto unsupported=[](XY)->std::optional<VerticalSample>{return VerticalSample{.94,.72};};
    assert(plan_top_path(line,o,unsupported,clear).status == Status::ambiguous);
    auto deep=[](XY)->std::optional<VerticalSample>{return VerticalSample{.84,.8};};
    assert(plan_top_path(line,o,deep,clear).status == Status::ambiguous);
    auto above=[](XY)->std::optional<VerticalSample>{return VerticalSample{1.04,.8};};
    assert(plan_top_path(line,o,above,clear).status == Status::ambiguous);
    assert(plan_top_path(line,o,slope,[](XYZ,XYZ){return Clearance::unknown;}).status == Status::unsafe);
    assert(plan_top_path(line,o,slope,[](XYZ a,XYZ b){return a.x<2 && b.x>=2?Clearance::blocked:Clearance::clear;}).status == Status::unsafe);
    auto sharp=[](XY p)->std::optional<VerticalSample>{return VerticalSample{p.x < 2 ? .99:.87,.8};};
    assert(plan_top_path(line,o,sharp,clear).status == Status::unsafe);
    auto bad=o;bad.min_height=.3;
    assert(plan_top_path(line,bad,slope,clear).status==Status::invalid);
    bad=o;bad.sample_limit=20;
    assert(plan_top_path(line,bad,slope,clear).status==Status::invalid);
    assert(plan_top_path({{0,0},{0,0}},o,slope,clear).status==Status::unchanged);
    assert(plan_top_path({{0,0},{std::numeric_limits<double>::quiet_NaN(),0}},o,slope,clear).status==Status::invalid);
    auto thick=[](XY)->std::optional<VerticalSample>{return VerticalSample{.86,.8};};
    auto t=plan_top_path(line,o,thick,clear);
    assert(t.status==Status::changed && std::abs(t.points[10].height_fraction-.3)<1e-7);
    // A real continuous swept tool-envelope check, including thin obstacles
    // between adjacent samples. Synthetic verified fixtures (not a real printer).
    const std::vector<Box> tool{{{-.1,-.1,.2},{.1,.1,.5}}};
    const std::vector<Box> floor{{{-1,-1,0},{5,1,.8}}};
    const XYZ a{0,0,.9}, b{1,0,.9};
    assert(sweep_boxes(a,b,tool,floor,.01,true,true)==Clearance::clear);
    assert(sweep_boxes(a,b,tool,floor,.01,true,false)==Clearance::unknown);
    auto collision=floor;
    collision.push_back({{.499,-.02,1.05},{.501,.02,1.25}});
    assert(sweep_boxes(a,b,tool,collision,.01,true,true)==Clearance::blocked);
    auto bad_inventory=collision;
    bad_inventory.push_back({{1,1,1},{0,0,0}});
    assert(sweep_boxes(a,b,tool,bad_inventory,.01,true,true)==Clearance::unknown);
    assert(plan_top_path(line,o,slope,[&](XYZ a,XYZ b){return sweep_boxes(a,b,tool,collision,.01,true,true);}).status==Status::unsafe);
    std::cout << "19 geometry/flow/clearance cases passed; " << r.points.size() << " points; nominal/contoured bead volume mm3 " << nominal_volume << "/" << volume << "\n";
}
