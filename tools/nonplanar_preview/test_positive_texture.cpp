#include "NonPlanarPositiveTexture.hpp"
#include <cassert>
#include <iostream>
using namespace Slic3r::GCode::NonPlanar;
int main(){const Options o{4.,.2,.402,.06,.21,.1,.7,20000,.7};const auto rise=[](XY){return std::optional<double>{.035};};const auto yes=[](XYZ,XYZ){return Clearance::clear;};
 const auto plan=plan_positive_top_path(std::vector<XY>{{0,0},{6,0}},o,.06,1.25,rise,yes);assert(plan.status==Status::changed);assert(plan.points.front().xyz.z==4.&&plan.points.back().xyz.z==4.);
 double max_z=4.,max_ratio=1.;for(auto p:plan.points){max_z=std::max(max_z,p.xyz.z);max_ratio=std::max(max_ratio,p.e_fraction);assert(p.xyz.z>=4.&&p.xyz.z<=4.05);assert(p.height_fraction>=1.&&p.height_fraction<=1.25);}
 assert(max_z>4.03&&max_ratio>1.);assert(plan_positive_top_path(std::vector<XY>{{0,0},{6,0}},o,.06,1.01,rise,yes).status==Status::unsafe);
 // The old nominal-Z travel invariant is no longer sufficient: a raised
 // bead obstructs direct motion. A verified lift clears the same crossing.
 Beads mat;assert(mat.add({{0,0,4.035},{6,0,4.035},.402,3.8}));const HeadEnvelope tool{.4,0.,{{{-.18,-.18,0},{.18,.18,.05}},{{-.15,-.15,.1},{.15,.15,.25}},{{-.5,-.5,2},{.5,.5,2.1}}},0.};
 assert(!clear_head(mat,{3,-1,4},{3,1,4},tool,4.035,.2));
 auto travel=positive_guarded_travel(mat,tool,{3,-1,4},{3,1,4},4.035,3.8,5.);assert(travel&&(*travel)[1].z>=4.037-1e-8);
 assert(!positive_guarded_travel(mat,tool,{3,-1,4},{3,0,4},4.035,3.8,5.)); // unsafe final descent
 assert(!positive_guarded_travel(mat,tool,{3,-1,4},{3,1,4},4.035,3.8,4.036)); // Z limit
 assert(!positive_guarded_travel(mat,tool,{3,-1,4},{3,1,4},4.,3.8,5.)); // falsely reported nominal material bound
 mat.invalidate();assert(!positive_guarded_travel(mat,tool,{3,-1,4},{3,1,4},4.035,3.8,5.));
 std::cout<<"positive relief Z="<<max_z<<" flow ratio="<<max_ratio<<"; direct travel rejected; verified lift passes; unsafe descent, ceiling and unknown rejected\n";
}
