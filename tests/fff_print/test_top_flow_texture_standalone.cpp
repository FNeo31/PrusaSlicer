// Standalone native planner test. No mock of planner logic: same header as GCode.cpp.
// g++ -std=c++17 -O2 -Isrc tests/fff_print/test_top_flow_texture_standalone.cpp -o /tmp/test_top_flow_texture
#include "libslic3r/GCode/TopFlowTexture.hpp"
#include <cassert>
#include <array>
#include <cmath>
#include <iostream>
#include <fstream>
#include <limits>
#include <random>
#include <vector>
#include <iomanip>
using namespace Slic3r::TopFlowTexture;
using P=std::array<double,3>;
static double xyz(double n){return std::round(n*1000.)/1000.;}
static double eq(double n){return std::round(n*100000.)/100000.;}
static double norm(P a,P b){return std::hypot(a[0]-b[0],a[1]-b[1],a[2]-b[2]);}
static uint32_t cases=0,segments=0;
static std::vector<Segment> verify(P a,P b,Settings s,double e_per_mm,uint32_t seed,bool require_plan=true,std::ostream *csv=nullptr)
{
    for(auto &v:a)v=xyz(v);for(auto &v:b)v=xyz(v);
    auto pt=[&](double f){return P{xyz(a[0]+(b[0]-a[0])*f),xyz(a[1]+(b[1]-a[1])*f),xyz(a[2]+(b[2]-a[2])*f)};};
    auto ds=[&](double p,double q){return norm(pt(p),pt(q));};
    const double length=ds(0,1),base=length*e_per_mm;
    const auto plan1=plan(s,length,base,seed,ds,eq);
    const auto plan2=plan(s,length,base,seed,ds,eq);
    assert(plan1.size()==plan2.size());
    if(require_plan) assert(!plan1.empty());
    if(plan1.empty()) return plan1;
    double previous=0.,relative_e=0.,absolute_e=13.7;
    const double starting_absolute=absolute_e;
    double max_ratio=0.,min_ratio=2.;
    // Verify independent global/filament volumetric caps at each segment.
    const double area=.084, multiplier=1.05, cap=3.0, speed=cap/(area*multiplier*s.peak_factor());
    for(size_t i=0;i<plan1.size();++i){
        auto x=plan1[i];
        assert(x.fraction==plan2[i].fraction&&x.extrusion==plan2[i].extrusion);
        assert(x.fraction>previous&&x.fraction<=1.);
        const auto p=pt(x.fraction);
        const double ds1=ds(previous,x.fraction), ratio=x.extrusion/(e_per_mm*ds1);
        assert(ds1>=.45*s.bead&&x.extrusion>0.);
        for(unsigned j=0;j<3;j++)
            assert(std::abs(p[j]-(a[j]+(b[j]-a[j])*x.fraction))<=.00051);
        if(a[2]==b[2])assert(p[2]==a[2]);
        assert(ratio<=s.peak_factor()+1e-10);
        assert(ratio>=1.-s.effective_amplitude()-QuantizationMargin-1e-10);
        assert(area*multiplier*speed*ratio <= cap+1e-10);
        // Same quantized incremental E under either writer coordinate mode.
        relative_e+=eq(x.extrusion);
        const double new_abs=eq(absolute_e+eq(x.extrusion));
        assert(new_abs>absolute_e);
        absolute_e=new_abs;
        if(csv) *csv<<seed<<','<<p[0]<<','<<p[1]<<','<<p[2]<<','<<x.extrusion<<','<<ratio<<'\n';
        max_ratio=std::max(max_ratio,ratio);min_ratio=std::min(min_ratio,ratio);
        previous=x.fraction;
        ++segments;
    }
    assert(previous==1.&&pt(previous)==b);
    assert(std::abs(relative_e-eq(base))<1e-8);
    assert(std::abs((absolute_e-starting_absolute)-eq(base))<1e-8);
    if(s.effective_amplitude()>.02)assert(max_ratio>1.01&&min_ratio<.99);
    ++cases;
    return plan1;
}
int main(int argc,char**argv){
    Settings normal{.08,2.,.45},max{.15,1.,.6};
    std::ofstream csv;
    if(argc>1){csv.open(argv[1]);csv<<"seed,x,y,z,e,ratio\n";csv<<std::setprecision(10);}
    for(int row=0;row<20;++row){
        double y=double(row)*.45;
        // Exact same planar endpoint, separate row seeds; actual planned E.
        const auto seed=segment_seed(200,0,int64_t(y*1000.),40000,int64_t(y*1000.));
        verify({0,y,.2},{40,y,.2},normal,.0349,seed,true,csv.is_open()?&csv:nullptr);
    }
    verify({0,0,.2},{30,21,.2},max,.04,531);
    verify({30,21,.2},{0,0,.2},normal,.04,77);
    verify({0,0,.2},{0,40,.2},normal,.04,911);
    // Generic true XYZ segment lengths are supported; not certified nozzle
    // envelope or live integration of nonplanar geometry.
    verify({0,0,.2},{30,10,5.2},normal,.04,13);
    verify({0,0,.2},{1500,0,.2},max,.04,42);
    assert(verify({0,0,.2},{1,0,.2},normal,.04,17,false).empty());
    assert(verify({0,0,.2},{30,0,.2},{0,2,.4},.04,17,false).empty());
    assert(verify({0,0,.2},{30,0,.2},normal,1e-7,17,false).empty());
    assert(verify({0,0,.2},{30,0,.2},{.1,2,-1},.04,17,false).empty());
    assert(verify({0,0,.2},{30,0,.2},{.1,std::numeric_limits<double>::quiet_NaN(),.4},.04,17,false).empty());
    // Differential coverage: scaled nozzles, arbitrary orientations, output
    // quantization, very small intensity and varied material extrusion.
    std::mt19937 rng(44);std::uniform_real_distribution<double> rnd(0.,1.);
    for(unsigned i=0;i<1200;i++){
        const double x=xyz(3.+100.*rnd(rng)),y=xyz(-25.+50.*rnd(rng));
        Settings s{.02+.13*rnd(rng),1.+7.*rnd(rng),.25+.75*rnd(rng)};
        verify({0,0,.2},{x,y,.2},s,.015+.07*rnd(rng),rng(),s.eligible(std::hypot(x,y)));
    }
    assert(cases>1180);
    std::cout<<"PASS "<<cases<<" plans / "<<segments<<" segments, exact total E (absolute/relative), nozzle spacing, deterministic bounded flow and unchanged XYZ geometry\n";
}
