#include "NonPlanarClamp.hpp"
#include "NonPlanarInventory.hpp"
#include <cassert>
#include <iostream>
using namespace Slic3r::GCode::NonPlanar;
int main(){
 const Options o{4.,.2,.402,.06,.21,.1,.7,20000,.7};
 const auto surface=[](XY){return std::optional<VerticalSample>{{3.94,3.8}};};
 const auto yes=[](XYZ,XYZ){return Clearance::clear;};
 const auto desire=plan_top_path(std::vector<XY>{{0,0},{6,0}},o,surface,yes);assert(desire.status==Status::changed);
 const auto unchanged=clamp_top_to_baseline(desire,o,yes);assert(unchanged.status==Status::changed);assert(unchanged.points.size()==desire.points.size());
 for(size_t i=0;i<desire.points.size();++i)assert(unchanged.points[i].xyz.z==desire.points[i].xyz.z&&unchanged.points[i].e_fraction==desire.points[i].e_fraction);
 // Original baseline is nominal; obstacle is a real previously deposited
 // adjacent wide-tip-overlapping bead only in the middle two millimetres.
 Beads inv;assert(inv.add({{2,.359,4},{4,.359,4},.402,3.8}));
 const HeadEnvelope wide{.4,0.,{{{-.18,-.18,0},{.18,.18,.05}},{{-.15,-.15,.1},{.15,.15,.25}},{{-.5,-.5,2},{.5,.5,2.1}}},0.};
 const auto clear=[&](XYZ a,XYZ b){return clear_head(inv,a,b,wide,o.nominal_z,std::min(a.z,b.z)-3.8)?Clearance::clear:Clearance::blocked;};
 const auto p=clamp_top_to_baseline(desire,o,clear);assert(p.status==Status::changed);assert(p.points.size()==desire.points.size());
 size_t raised=0,still_low=0;
 for(size_t i=0;i<p.points.size();++i){const auto &s=p.points[i],&d=desire.points[i];assert(s.xyz.x==d.xyz.x&&s.xyz.y==d.xyz.y);assert(s.xyz.z>=d.xyz.z-1e-9&&s.xyz.z<=4.+1e-9);raised+=s.xyz.z>d.xyz.z+1e-5;still_low+=s.xyz.z<4.-1e-5;
  if(i){const auto prev=p.points[i-1].xyz;assert(clear(prev,s.xyz)==Clearance::clear);assert(std::abs(s.xyz.z-prev.z)<=o.max_slope*std::hypot(s.xyz.x-prev.x,s.xyz.y-prev.y)+1e-8);const double ga=prev.z-3.8,gb=s.xyz.z-3.8;const double ratio=(bead_area(o.line_width,ga)+4*bead_area(o.line_width,(ga+gb)*.5)+bead_area(o.line_width,gb))/6/bead_area(o.line_width,.2);assert(std::abs(s.e_fraction-ratio)<1e-9);}}
 assert(raised&&still_low);assert(p.points.front().xyz.z==4.&&p.points.back().xyz.z==4.);
 // Atomic native-style recertification starts with an empty own-strand
 // inventory; full current-layer and same-strand/body checks for every move.
 assert(inv.tops_at_or_below(4.));Beads tentative;
 for(size_t i=1;i<p.points.size();++i){const auto a=p.points[i-1].xyz,b=p.points[i].xyz;
  const double gap=std::min(a.z,b.z)-3.8;assert(clear_head(inv,a,b,wide,4.,gap));
  assert(clear_head(tentative,a,b,wide,4.,gap,true));assert(tentative.add({a,b,.402,3.8}));}
 assert(tentative.tops_at_or_below(4.));
 // A previously printed higher obstacle violates monotone clamp assumptions.
 Beads higher;assert(higher.add({{0,0,4.01},{1,0,4.01},.4,3.8}));assert(!higher.tops_at_or_below(4.));
 higher.invalidate();assert(!higher.tops_at_or_below(4.2));higher.reset();assert(higher.tops_at_or_below(4.));
 // Real overlap along the whole adjacent line cannot be made fuzzy safely.
 inv.reset();assert(inv.add({{-1,.359,4},{7,.359,4},.402,3.8}));assert(clamp_top_to_baseline(desire,o,clear).status==Status::unchanged);
 const auto unknown=[](XYZ,XYZ){return Clearance::unknown;};assert(clamp_top_to_baseline(desire,o,unknown).status==Status::ambiguous);
 const auto blocked=[](XYZ,XYZ){return Clearance::blocked;};assert(clamp_top_to_baseline(desire,o,blocked).status==Status::unsafe);
 // If the baseline itself is invalid, an apparently free lower path may not
 // be used as evidence of relative safety.
 const auto invalid_baseline=[](XYZ a,XYZ b){return a.z==4.&&b.z==4.?Clearance::blocked:Clearance::clear;};assert(clamp_top_to_baseline(desire,o,invalid_baseline).status==Status::unsafe);
 std::cout<<"real local capsule obstacle: "<<raised<<" points lifted, "<<still_low<<" remain contoured; endpoints/Z/slope/flow/full current and own-strand recertification verified; wide whole-line blocked, baseline and unknown rejected\n";
}
