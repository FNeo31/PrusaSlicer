#ifndef slic3r_GCode_NonPlanarZFuzzy_hpp_
#define slic3r_GCode_NonPlanarZFuzzy_hpp_
// SPDX-License-Identifier: AGPL-3.0-or-later
#include "NonPlanarTopPlanner.hpp"
#include <cstdint>

namespace Slic3r { namespace GCode { namespace NonPlanar {
// Deterministic C1 continuous XY noise. A stable spatial field keeps adjacent
// raster lines coherent, independent of path order, reverse direction or seed
// state. No upward displacement: the current conservative writer can safely
// evaluate descending top skin without creating new obstacles for later paths.
inline std::uint64_t fuzzy_mix(std::uint64_t x){
    x^=x>>30;x*=0xbf58476d1ce4e5b9ull;x^=x>>27;x*=0x94d049bb133111ebull;return x^(x>>31);
}
inline double fuzzy_corner(int x,int y){
    std::uint64_t key=(std::uint64_t(std::uint32_t(x))<<32)|std::uint32_t(y);
    return double(fuzzy_mix(key^0x9e3779b97f4a7c15ull)>>11)*(1./9007199254740992.);
}
inline std::optional<double> fuzzy_depth(XY p,double amplitude,double spacing){
    if(!finite(p)||!std::isfinite(amplitude)||amplitude<0||!std::isfinite(spacing)||spacing<.15||spacing>10||
       std::abs(p.x)>10000||std::abs(p.y)>10000)return {};
    const double x=p.x/spacing,y=p.y/spacing;const int i=int(std::floor(x)),j=int(std::floor(y));
    auto s=[](double t){return t*t*(3.-2.*t);};
    const double u=s(x-i),v=s(y-j);
    const double a=fuzzy_corner(i,j)*(1.-u)+fuzzy_corner(i+1,j)*u;
    const double b=fuzzy_corner(i,j+1)*(1.-u)+fuzzy_corner(i+1,j+1)*u;
    return amplitude*(a*(1.-v)+b*v);
}
// Global height cap leaves a slope budget for roof variation and transitions.
// Local thickness/drop caps must still be applied to every sample and the
// complete existing planner's slope + swept head checks remain mandatory.
inline double fuzzy_effective_amplitude(double asked,double spacing,double layer_height,double min_height,double max_drop,double slope_budget){
    if(!std::isfinite(asked)||!std::isfinite(spacing)||!std::isfinite(layer_height)||!std::isfinite(min_height)||!std::isfinite(max_drop)||!std::isfinite(slope_budget)||
       asked<=0||spacing<.15||spacing>10||layer_height<=min_height||max_drop<=0||slope_budget<=0)return 0;
    return std::max(0.,std::min({asked,layer_height-min_height,max_drop,spacing*slope_budget/3.}));
}
}}}
#endif
