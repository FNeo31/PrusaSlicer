#include "NonPlanarInventory.hpp"
#include <cassert>
#include <iostream>
#include <random>
using namespace Slic3r::GCode::NonPlanar;
int main(){
 const double q=std::sqrt(.5), pitch=.359;
 const Bead line{{0,0,4},{.5*q,.5*q,4},.402,3.8};
 Beads inv;assert(inv.add(line));
 const Box thin{{-.01,-.01,0},{.01,.01,.05}}, wide{{-.18,-.18,0},{.18,.18,.05}};
 XYZ a{-.5*q-pitch*q,-.5*q+pitch*q,3.974},b{1*q-pitch*q,1*q+pitch*q,3.974};
 // The old AABB reports overlap, new projection proves the parallel separation.
 const Box ob=bead_box(line);const Box expanded{{ob.lo.x-thin.hi.x,ob.lo.y-thin.hi.y,ob.lo.z-thin.hi.z},{ob.hi.x-thin.lo.x,ob.hi.y-thin.lo.y,ob.hi.z-thin.lo.z-.00001}};
 assert(intersects_segment(a,b,expanded));assert(capsule_separated_xy(line,a,b,thin,0));assert(inv.clear(a,b,thin,0));
 // The wide tip genuinely overlaps the adjacent deposited bead when lowered.
 assert(!capsule_separated_xy(line,a,b,wide,0));assert(!inv.clear(a,b,wide,0));
 // At exact planar Z contact, even wide adjacent tool is allowed; positive Z penetration blocks.
 XYZ tangent=a,tangent_b=b;tangent.z=tangent_b.z=4.;assert(inv.clear(tangent,tangent_b,wide,0));
 tangent.z=tangent_b.z=3.999;assert(!inv.clear(tangent,tangent_b,wide,0));
 // Centerline crossing is never declared free.
 assert(!inv.clear({.25,-.2,3.95},{.25,.4,3.95},thin,0));
 // Near-boundary XY: preserve conservative uncertainty rather than claiming tangency free.
 Beads axis;assert(axis.add({{0,0,4},{1,0,4},.4,3.8}));
 assert(!axis.clear({0,.211,3.95},{1,.211,3.95},thin,0)); // 0.001mm geometric gap < rounding pad
 assert(axis.clear({0,.213,3.95},{1,.213,3.95},thin,0));
 assert(!axis.clear({0,.209,3.95},{1,.209,3.95},thin,0)); // true penetration XY
 // Moving-away Z still remains conservative, no new own-strand exemption.
 const HeadEnvelope hp{.4,0.,{wide,{{-.3,-.3,1.1},{.3,.3,1.2}}},0.};
 assert(valid_head(hp));assert(!clear_head(inv,a,b,hp,4.,.174));
 assert(clear_head(inv,a,b,hp,4.,.174,true)); // original same-contiguous tip exemption only
 // Randomized constructive witness: a point belongs to both the swept
 // head rectangle and the bead capsule. Any reported XY separation would
 // contradict that witness. Test arbitrary directions, tool offsets, widths.
 std::mt19937_64 rng(20261231);std::uniform_real_distribution<double> u(0.,1.);
 for(int i=0;i<100000;++i){
  const XYZ p0{20*u(rng)-10,20*u(rng)-10,3.98},p1{20*u(rng)-10,20*u(rng)-10,3.98};
  const double r=.05+.4*u(rng),m=.1*u(rng),t=u(rng);
  const Box tt{{-.5*u(rng),-.5*u(rng),0},{.5*u(rng),.5*u(rng),.05}};
  const double wx=p0.x+(p1.x-p0.x)*t+tt.lo.x-m+(tt.hi.x-tt.lo.x+2*m)*u(rng);
  const double wy=p0.y+(p1.y-p0.y)*t+tt.lo.y-m+(tt.hi.y-tt.lo.y+2*m)*u(rng);
  const double angle=6.283185307179586*u(rng),dx=std::cos(angle),dy=std::sin(angle),off=r*(2*u(rng)-1);
  const XYZ foot{wx-dy*off,wy+dx*off,4.};
  const Bead bb{{foot.x-dx*u(rng),foot.y-dy*u(rng),4.},{foot.x+dx*u(rng),foot.y+dy*u(rng),4.},2*r,3.8};
  // Use same length on X/Y to keep foot exactly on segment.
  const double len=.01+u(rng);const Bead witness{{foot.x-dx*len,foot.y-dy*len,4.},{foot.x+dx*len,foot.y+dy*len,4.},bb.width,3.8};
  assert(!capsule_separated_xy(witness,p0,p1,tt,m));
 }
 std::cout<<"diagonal AABB false positive removed; wide/positive penetration/crossing rejected; planar tangency and own-strand contact preserved; 0.002mm XY guard checked; 100000 overlap witnesses retained\n";
}
