#include "../../src/libslic3r/GCode/NonPlanarRegionOrder.hpp"
#include <cassert>
#include <fstream>
#include <iostream>
#include <map>
#include <tuple>
using namespace Slic3r::GCode::NonPlanar;
static double q(double v){return std::round(v*1000.)/1000.;}
static std::vector<RegionLine> make_lines(){
    std::vector<RegionLine> lines;
    for(int j=-7;j<=7;++j){
        RegionLine l{std::size_t(j+7),{},.42};
        const double base=std::min(4.,3.94+std::abs(j)*.010);
        for(int i=-120;i<=120;++i){
            const auto x=q(i*.1),y=q(j*.4);
            const auto z=q(std::min(4.,base+std::max(0.,std::abs(x)-2.)*.008));
            l.points.push_back({x,y,z});
        }
        lines.push_back(std::move(l));
    }
    return lines;
}
using Edge=std::tuple<int,int,int,int>;
static Edge edge(XYZ a,XYZ b){
    auto pt=[](XYZ p){return std::pair<int,int>{int(std::lround(1000*p.x)),int(std::lround(1000*p.y))};};
    auto p=pt(a),q=pt(b);if(q<p)std::swap(p,q);
    return {p.first,p.second,q.first,q.second};
}
int main(int argc,char **argv){
    assert(argc==2);
    std::ifstream f(argv[1]);std::string txt((std::istreambuf_iterator<char>(f)),{});
    auto h=deserialize_head(txt);assert(h&&h->footprints.size()==28);
    auto lines=make_lines();
    RegionOptions opt{4.,3.8,.08,.08,.25,4.2,250.};
    XYZ entry{-13,0,4},exit{-13,0,4};
    // Verified input fixture: solid planar underlayer covering every sample.
    // Roof is independently checked above for the test's explicit piecewise
    // linear, rounded surface; route bounds include traversal.
    Beads floor; for(int j=-12;j<=12;++j)assert(floor.add({{-15,j*.4,3.8},{15,j*.4,3.8},.42,3.6}));
    auto geom=[&](XYZ a,XYZ b,double w,bool e){
       if(!finite(a)||!finite(b)||std::max(std::abs(a.x),std::abs(b.x))>15||
          std::max(std::abs(a.y),std::abs(b.y))>5)return Clearance::unknown;
       if(e){
         if(w!=.42||a.z<3.88||b.z<3.88||a.z>4||b.z>4)return Clearance::blocked;
         for(double f:{0.,.5,1.}){double x=a.x+(b.x-a.x)*f,y=a.y+(b.y-a.y)*f,z=a.z+(b.z-a.z)*f;
           double roof=std::min(4.,3.94+std::abs(y)/.4*.010+std::max(0.,std::abs(x)-2.)*.008);
           if(std::abs(z-roof)>.001)return Clearance::blocked;
           for(double offset:{-.20*w,0.,.20*w})if(!floor.supports({x,y+offset},3.8))return Clearance::blocked;
         }
       }
       return Clearance::clear;
    };
    Beads occupied;
    // Existing nominal perimeters far enough from the lowered field. Edges
    // are at x +/-12.6 and y +/-3.4; adjacent outer infill rows are nominal.
    for(double x:{-12.6,12.6})assert(occupied.add({{x,-3.4,4},{x,3.4,4},.42,3.8}));
    for(double y:{-3.4,3.4})assert(occupied.add({{-12.6,y,4},{12.6,y,4},.42,3.8}));
    auto old=plan_region_low_first(lines,*h,occupied,opt,entry,exit,geom,false);
    std::cout<<"nominal-side-first: "<<old.accepted<<" "<<old.reason<<"\n";
    auto plan=plan_region_low_first(lines,*h,occupied,opt,entry,exit,geom,true);
    std::cout<<"low-first: "<<plan.accepted<<" "<<plan.reason<<" commands="<<plan.commands.size()<<" length="<<plan.xy_length<<" variable="<<plan.variable_z_length<<" volume="<<plan.volume<<"\n";
    if(!plan.accepted)return 2;
    assert(!old.accepted&&old.commands.empty());
    // Independent replay with no same-strand exemptions or threshold changes.
    Beads replay=occupied;
    std::map<Edge,int> expected,actual;
    double L=0,V=0;std::size_t extrudes=0,travels=0; XYZ pos=entry;
    for(const auto &l:lines)for(std::size_t i=1;i<l.points.size();++i)expected[edge(l.points[i-1],l.points[i])]++;
    for(const auto &c:plan.commands){
        assert(region_same(pos,c.a));pos=c.b;
        assert(clear_head(replay,c.a,c.b,*h,opt.nominal_z,std::min(c.a.z,c.b.z)-opt.floor_z,false));
        assert(geom(c.a,c.b,c.width,c.extruding)==Clearance::clear);
        if(c.extruding){
            ++extrudes;assert(c.b.z>=c.a.z);actual[edge(c.a,c.b)]++;
            L+=region_length(c.a,c.b);V+=c.volume;assert(replay.add({c.a,c.b,c.width,opt.floor_z}));
        }else{++travels;assert(c.volume==0);}
    }
    assert(expected==actual&&region_same(pos,exit));
    assert(std::abs(L-plan.xy_length)<1e-8&&std::abs(V-plan.volume)<1e-8);
    assert(plan.variable_z_length>0&&std::abs(plan.xy_length-360.)<1e-8);
    // Blocker, unknown geometry, insufficient travel height, malformed valley.
    Beads obstructed=occupied;assert(obstructed.add({{-3,0,4},{3,0,4},.42,3.8}));
    auto blocked=plan_region_low_first(lines,*h,obstructed,opt,entry,exit,geom);
    assert(!blocked.accepted&&blocked.commands.empty());
    auto unknown=plan_region_low_first(lines,*h,occupied,opt,entry,exit,[](XYZ,XYZ,double,bool){return Clearance::unknown;});
    assert(!unknown.accepted&&unknown.commands.empty());
    auto limited=opt;limited.machine_max_z=4.1;
    auto unsafe=plan_region_low_first(lines,*h,occupied,limited,entry,exit,geom);
    assert(!unsafe.accepted&&unsafe.commands.empty());
    auto dup=lines;dup.push_back(lines.front());dup.back().id=999;
    auto duplicate=plan_region_low_first(dup,*h,occupied,opt,entry,exit,geom);
    assert(!duplicate.accepted&&duplicate.commands.empty());
    auto mal=lines;mal[7].points[110].z=3.96;
    auto bad=plan_region_low_first(mal,*h,occupied,opt,entry,exit,geom);
    assert(!bad.accepted&&bad.commands.empty());
    std::cout<<"replay passed: "<<extrudes<<" exact XY edges; "<<travels<<" verified travels; coverage "<<100*plan.variable_z_length/plan.xy_length<<"%; blocked/unknown/ceiling/malformed tests passed\n";
}
