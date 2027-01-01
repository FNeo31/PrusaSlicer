#include "../../src/libslic3r/GCode/NonPlanarInventory.hpp"
#include <cassert>
#include <iostream>

using namespace Slic3r::GCode::NonPlanar;
int main()
{
    // A mathematically defined test assembly only, not a practical printer head.
    std::vector<Triangle> t={
      {{{-.18,-.18,0},{.18,-.18,0},{.18,.18,0}}},
      {{{-.18,-.18,0},{.18,.18,0},{-.18,.18,0}}},
      {{{-.18,-.18,0},{.18,-.18,0},{.18,-.18,.04}}},
      {{{-.15,-.15,.10},{.15,-.15,.10},{.15,.15,.10}}},
      {{{-.5,-.5,2},{.5,-.5,2},{.5,.5,2}}}
    };
    auto profile=head_from_mesh(t,{0,0,0},.4,.15);
    assert(profile && valid_head(*profile));
    assert(!head_from_mesh(t,{0,0,.2},.4,.15)); // reference below assembly required
    std::string packed=serialize_head(*profile);
    assert(!packed.empty() && deserialize_head(packed)->bands.size()==profile->bands.size());
    assert(!deserialize_head("NP1 0.4 0.15 3019"));
    assert(!deserialize_head("NP1 0.4 0.15 1 -1 -1 -0.1 1 1 2"));
    assert(!deserialize_head(packed+" trailing"));
    auto cad=head_from_mesh(t,{0,0,0},.4,.15,.02);
    assert(cad&&cad->mesh_padding==.02&&serialize_head(*cad).find("NP3 ")==0);
    auto roundtrip=deserialize_head(serialize_head(*cad));assert(roundtrip&&roundtrip->mesh_padding==.02);
    assert(deserialize_head(packed)->mesh_padding==0.);
    auto old=*profile;old.footprints.clear();assert(serialize_head(old).find("NP1 ")==0);assert(deserialize_head(serialize_head(old))->footprints.empty());
    auto oldcad=*cad;oldcad.footprints.clear();assert(serialize_head(oldcad).find("NP2 ")==0);assert(deserialize_head(serialize_head(oldcad))->footprints.empty());
    assert(cad->bands.front().lo.x<=profile->bands.front().lo.x-.019999);
    assert(cad->bands.front().lo.z==0.); // no below-tip geometry or translation
    auto slightly_above=t;for(auto &tri:slightly_above)for(auto &v:tri)v.z+=.005;
    assert(head_from_mesh(slightly_above,{0,0,0},.4,.15,.02));
    assert(!head_from_mesh(slightly_above,{0,0,0},.4,.15));
    auto below=t;for(auto &tri:below)for(auto &v:tri)v.z-=.005;
    assert(!head_from_mesh(below,{0,0,0},.4,.15,.02));
    assert(!deserialize_head("NP2 0.4 0.15 2.0 1 -1 -1 0 1 1 2"));
    Beads lower;
    assert(lower.add({{0,0,.8},{5,0,.8},.4,.6}));
    assert(lower.supports({1,.15},.8));
    assert(!lower.supports({1,.25},.8));
    assert(!lower.supports({1,0},.7));
    Beads occupied;
    assert(occupied.add({{0,.5,1.},{5,.5,1.},.4,.8}));
    assert(clear_head(occupied,{1,0,.93},{2,0,.93},*profile,1.,.13));
    assert(!clear_head(occupied,{1,.3,.93},{2,.3,.93},*profile,1.,.13));
    assert(clear_head(occupied,{1,.3,1.},{2,.3,1.},*profile,1.,.2)); // nominal tangency is allowed
    occupied.invalidate();
    assert(!clear_head(occupied,{1,0,.93},{2,0,.93},*profile,1.,.13));
    auto guard=Options{1.,.2,.4,.06,.5,.1,.5,20000,.5};
    Beads actual_lower, actual_current, tentative;
    assert(actual_lower.add({{0,0,.8},{5,0,.8},.42,.6}));
    auto surface=[&](XY p)->std::optional<VerticalSample>{
        if(!actual_lower.supports(p,.8))return {};
        return VerticalSample{.97,.8};
    };
    auto check=[&](XYZ a,XYZ b){
        if(!clear_head(actual_current,a,b,*profile,1.,std::min(a.z,b.z)-.8)||
           !clear_head(tentative,a,b,*profile,1.,std::min(a.z,b.z)-.8,true))return Clearance::blocked;
        return tentative.add({a,b,.4,.8})?Clearance::clear:Clearance::unknown;
    };
    auto plan=plan_top_path({{0,0},{5,0}},guard,surface,check);
    assert(plan.status==Status::changed && plan.points[3].height_fraction==1);
    assert(plan.points[25].xyz.z<.99);
    assert(plan.points.back().xyz.z==1);
    actual_lower.invalidate();tentative.reset();
    assert(plan_top_path({{0,0},{5,0}},guard,surface,check).status==Status::ambiguous);
    std::cout<<"Head envelope, bead inventory, layer support and transactional contour integration tests passed\n";
}
