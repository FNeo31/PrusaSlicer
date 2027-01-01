#include "NonPlanarEndpoint.hpp"
#include <cassert>
#include <iostream>
using namespace Slic3r;
using namespace Slic3r::GCode::NonPlanar;
int main(){
 size_t bad=0;
 for(coord_t i=-10000000;i<=10000000;++i){
  const Slic3r::Point p(i,-i);
  const double x=unscaled<double>(p.x()),y=unscaled<double>(p.y());
  const Slic3r::Point via=Slic3r::Point::new_scale(x,y);bad+=via!=p;
  const Slic3r::GCode::NonPlanar::Point q{{x,y,4.0},1.,1.};
  const auto kept=exact_plan_endpoint(q,p,4.0);
  assert(kept && *kept==p);
 }
 assert(bad>0);
 const Slic3r::Point original(10000001,-1234567);
 const Slic3r::GCode::NonPlanar::Point good{{unscaled<double>(original.x()),unscaled<double>(original.y()),4.},1.,1.};
 auto moved=good;moved.xyz.x+=1e-6;assert(!exact_plan_endpoint(moved,original,4.));
 moved=good;moved.xyz.y-=1e-6;assert(!exact_plan_endpoint(moved,original,4.));
 moved=good;moved.xyz.z-=0.001;assert(!exact_plan_endpoint(moved,original,4.));
 moved=good;moved.height_fraction=.99;assert(!exact_plan_endpoint(moved,original,4.));
 moved=good;moved.xyz.x=std::numeric_limits<double>::quiet_NaN();assert(!exact_plan_endpoint(moved,original,4.));
 assert(original==Slic3r::Point(10000001,-1234567));
 std::cout<<bad<<" lossy roundtrips; all 20000001 planned endpoints preserved exactly; 5 altered/nonfinite endpoints rejected\n";
}
