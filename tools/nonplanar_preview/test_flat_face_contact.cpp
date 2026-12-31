#include "NonPlanarFlatContact.hpp"
#include <cassert>
#include <iostream>
using namespace Slic3r::GCode::NonPlanar;
int main(){
 // Synthetic coplanar circular face with an outer cone; no real machine CAD.
 std::vector<Triangle> triangles;constexpr int N=64;const double tau=6.283185307179586;
 for(int i=0;i<N;++i){double a=tau*i/N,b=tau*(i+1)/N;XYZ p{.5*std::cos(a),.5*std::sin(a),0},q{.5*std::cos(b),.5*std::sin(b),0},r{2.5*std::cos(a),2.5*std::sin(a),2},s{2.5*std::cos(b),2.5*std::sin(b),2};triangles.push_back({XYZ{0,0,0},q,p});triangles.push_back({p,q,r});triangles.push_back({q,s,r});triangles.push_back({XYZ{0,0,2},r,s});}
 const auto radius=flat_face_radius_bound(triangles,{0,0,0},0.);assert(radius&&*radius>.49&&*radius<.5);
 const auto head=head_from_mesh(triangles,{0,0,0},.4,0.,0.);assert(head);
 const auto zero=make_flat_contact_plan(*head,{0,0,false},0);assert(zero);
 const auto allowed=make_flat_contact_plan(*head,{.49,.05,true},*radius);assert(allowed&&allowed->parts.size()>head->bands.size());
 assert(!make_flat_contact_plan(*head,{.5,.05,true},*radius));assert(!make_flat_contact_plan(*head,{.49,.05,false},*radius));assert(!make_flat_contact_plan(*head,{.49,.051,true},*radius));
 // Every sampled point of the actual conical outer surface outside the
 // measured contact disk stays covered by at least one checked part, even
 // below 0.05 mm. Higher cone/body points are covered too.
 for(int i=0;i<N;++i)for(int j=0;j<=50;++j){const double z=j*.001,angle=tau*i/N;const XYZ v{(.5+z)*std::cos(angle),(.5+z)*std::sin(angle),z};bool covered=false;
  for(const auto &part:allowed->parts){if(v.z<part.box.lo.z-1e-8||v.z>part.box.hi.z+1e-8)continue;bool inside=true;for(size_t k=0;k<footprint_axes;++k){const auto u=footprint_directions()[k];inside=inside&&(u.x*v.x+u.y*v.y<=part.footprint[k]+1e-7);}covered=covered||inside;}
  assert(covered);}
 std::vector<Triangle> no_face{triangles[1],triangles[2]};assert(!flat_face_radius_bound(no_face,{0,0,0},0.));

 // Constructed short prior bead fully within the confirmed face region, below
 // 0.05 maximum extra pressure. Strict rejects, optional process model clears.
 Beads center;assert(center.add({{-.03,0,4},{.03,0,4},.06,3.8}));XYZ a{-.02,0,3.97},b{.02,0,3.97};
 assert(!clear_head_with_flat_contact(center,a,b,*head,*zero,4.,.17));assert(clear_head_with_flat_contact(center,a,b,*head,*allowed,4.,.17));
 // The conical outer ring is not part of the face allowance.
 Beads ring;assert(ring.add({{.51,-.015,4},{.51,.015,4},.02,3.8}));assert(!clear_head_with_flat_contact(ring,a,b,*head,*allowed,4.,.17));
 // Material rising above the allowed compression, even inside the face,
 // remains blocked, upper cone/body remains protected.
 a.z=b.z=3.92;assert(!clear_head_with_flat_contact(center,a,b,*head,*allowed,4.,.12));
 a.z=b.z=4.;assert(clear_head_with_flat_contact(center,a,b,*head,*allowed,4.,.2));
 Beads higher;assert(higher.add({{-.03,0,4.01},{.03,0,4.01},.06,3.8}));assert(!clear_head_with_flat_contact(higher,a,b,*head,*allowed,4.,.2));
 center.invalidate();assert(!clear_head_with_flat_contact(center,a,b,*head,*allowed,4.,.2));
 std::cout<<"zero tolerance strict; explicit .05 local face contact accepted; outer cone ring / excess penetration / elevated and unknown inventory rejected; 3264 sampled conical outer points remain covered; source face bound "<<*radius<<"\n";
}
