#include "NonPlanarInventory.hpp"
#include <cassert>
#include <iostream>
#include <random>
using namespace Slic3r::GCode::NonPlanar;
int main(){
 std::vector<Triangle> t;
 // A faceted synthetic cone (not Ender): radius .5 at z0, .5+z at z2.
 // Exact CAD uncertainty is simulated by 0.02 mm padding in all axes.
 constexpr int n=64;constexpr double tau=6.283185307179586;
 for(int i=0;i<n;++i){const double a=tau*i/n,b=tau*(i+1)/n;
  XYZ p{.5*std::cos(a),.5*std::sin(a),0},q{.5*std::cos(b),.5*std::sin(b),0};
  XYZ r{2.5*std::cos(a),2.5*std::sin(a),2},s{2.5*std::cos(b),2.5*std::sin(b),2};
  t.push_back({p,q,r});t.push_back({q,s,r});t.push_back({{XYZ{0,0,0},q,p}});t.push_back({{XYZ{0,0,2},r,s}});
 }
 // An arbitrary concave/asymmetric group in a higher band, including offset
 // and disconnected triangles. The support hull must never infer free gaps.
 t.push_back({XYZ{-4,2,1.3},XYZ{-2,2,1.3},XYZ{-4,4,1.8}});
 t.push_back({XYZ{3,-3,1.4},XYZ{5,-2,1.7},XYZ{3,-1,1.9}});
 const double pad=.02;
 auto p=head_from_mesh(t,{0,0,0},.4,0.,pad);assert(p&&valid_head(*p));assert(p->footprints.size()==p->bands.size());
 size_t checked=0,band_index=0;std::vector<double> levels{0.};for(double z=0;z<2.;){z=std::min(z+(z<.599?.05:z<3.999?.25:1.),2.);levels.push_back(z);}
 for(size_t k=0;k+1<levels.size();++k){
  std::vector<XYZ> points;for(const auto &tr:t){std::vector<XYZ> poly(tr.begin(),tr.end());poly=clip_z(clip_z(poly,levels[k],true),levels[k+1],false);points.insert(points.end(),poly.begin(),poly.end());}
  if(points.empty())continue;assert(band_index<p->bands.size());const auto &box=p->bands[band_index];const auto &f=p->footprints[band_index++];
  for(int j=0;j<197;++j){const double th=tau*(j+.37)/197;const XY u{std::cos(th),std::sin(th)};const double support=directional_support(box,&f,u);
   for(auto v:points){const double exact=v.x*u.x+v.y*u.y+pad*(std::abs(u.x)+std::abs(u.y));assert(support+1e-8>=exact);++checked;}
  }
 }
 assert(band_index==p->bands.size());
 const auto pack=serialize_head(*p);assert(pack.starts_with("NP3 "));auto restored=deserialize_head(pack);assert(restored&&serialize_head(*restored)==pack);
 auto legacy=*p;legacy.footprints.clear();auto np2=serialize_head(legacy);assert(np2.starts_with("NP2 "));assert(deserialize_head(np2)->footprints.empty());legacy.mesh_padding=0;auto np1=serialize_head(legacy);assert(np1.starts_with("NP1 "));assert(deserialize_head(np1)->footprints.empty());
 auto bad=*p;bad.footprints[0][0]-=.1;assert(!valid_head(bad));assert(serialize_head(bad).empty());assert(!deserialize_head(pack+" garbage"));
 // Actual cone section vs its broad-phase bounding square. At a 45-degree
 // adjacent line offset .84mm, this synthetic cone clears while its square
 // over-envelope would collide. Farther/higher neighboring material remains.
 const double q=std::sqrt(.5);const XY axis{-q,q};const auto &box=p->bands.front();const double rect=rectangle_support(box,axis),tight=directional_support(box,&p->footprints.front(),axis);
 assert(tight+0.15<rect);std::cout<<"near-tip diagonal support: AABB="<<rect<<" mm; directional="<<tight<<" mm\n";
 Beads inv;assert(inv.add({{0,0,4},{2*q,2*q,4},.402,3.8}));const double pitch=.84;
 XYZ a{-.5*q-pitch*q,-.5*q+pitch*q,3.974},b{2.5*q-pitch*q,2.5*q+pitch*q,3.974};
 auto old=*p;old.footprints.clear();assert(!clear_head(inv,a,b,old,4.,.174));assert(clear_head(inv,a,b,*p,4.,.174));
 const double closer=.6; a={-.5*q-closer*q,-.5*q+closer*q,3.974};b={2.5*q-closer*q,2.5*q+closer*q,3.974};assert(!clear_head(inv,a,b,*p,4.,.174));
 a.z=b.z=4.;assert(clear_head(inv,a,b,*p,4.,.2)); // true planar tangency
 // Random constructive collision witness inside actual source footprint.
 // Choose a convex combination of two original source vertices, move it
 // within the swept head at some t and through a deposited bead capsule.
 // The directional narrow-phase must never certify separation in these cases.
 std::mt19937_64 rng(20261231);std::uniform_real_distribution<double> u(0.,1.);
 for(size_t trial=0;trial<100000;++trial){
  std::array<XYZ,9> v{};Box bb{{1e10,1e10,0},{-1e10,-1e10,.05}};auto f=empty_footprint();
  for(auto &pt:v){pt={2*u(rng)-1,2*u(rng)-1,0};include_footprint_vertex(f,pt);bb.lo.x=std::min(bb.lo.x,pt.x);bb.lo.y=std::min(bb.lo.y,pt.y);bb.hi.x=std::max(bb.hi.x,pt.x);bb.hi.y=std::max(bb.hi.y,pt.y);}
  assert(valid_footprint(f,bb));
  const XYZ p0{20*u(rng)-10,20*u(rng)-10,3.98},p1{20*u(rng)-10,20*u(rng)-10,3.98};
  const double alpha=u(rng),beta=u(rng),margin=.1*u(rng),radius=.05+.4*u(rng);
  const auto &v0=v[trial%v.size()],&v1=v[(trial+4)%v.size()];
  const double wx=p0.x+(p1.x-p0.x)*alpha+v0.x+(v1.x-v0.x)*beta+margin*(2*u(rng)-1);
  const double wy=p0.y+(p1.y-p0.y)*alpha+v0.y+(v1.y-v0.y)*beta+margin*(2*u(rng)-1);
  const double a=tau*u(rng),dx=std::cos(a),dy=std::sin(a),off=radius*(2*u(rng)-1),len=.01+u(rng);
  const XYZ foot{wx-dy*off,wy+dx*off,4.};
  const Bead collision{{foot.x-dx*len,foot.y-dy*len,4.},{foot.x+dx*len,foot.y+dy*len,4.},2*radius,3.8};
  assert(!capsule_separated_xy(collision,p0,p1,bb,margin,&f));
 }
 std::cout<<checked<<" clipped-source vertex/support tests including 0.02mm mesh square padding, NP1/NP2/NP3 roundtrip, wide/true penetration and 100000 collision witnesses passed; profile "<<pack.size()<<" bytes\n";
}
