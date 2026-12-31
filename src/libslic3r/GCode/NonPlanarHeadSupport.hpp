#ifndef slic3r_GCode_NonPlanarHeadSupport_hpp_
#define slic3r_GCode_NonPlanarHeadSupport_hpp_
// SPDX-License-Identifier: AGPL-3.0-or-later
#include "NonPlanarTopPlanner.hpp"
#include <array>

namespace Slic3r { namespace GCode { namespace NonPlanar {

// Fixed directional support measurements define a circumscribed convex
// footprint of the clipped source mesh in one Z band. Concave/disconnected
// solids may be overcovered; never infer empty space between components.
inline constexpr std::size_t footprint_axes=32;
inline constexpr double footprint_step=6.283185307179586476925286766559/double(footprint_axes);
using DirectionalFootprint=std::array<double,footprint_axes>;

inline const std::array<XY,footprint_axes> &footprint_directions()
{
    static const auto axes=[](){
        std::array<XY,footprint_axes> result{};
        for(std::size_t i=0;i<footprint_axes;++i)result[i]={std::cos(double(i)*footprint_step),std::sin(double(i)*footprint_step)};
        result[0]={1,0};result[8]={0,1};result[16]={-1,0};result[24]={0,-1};
        return result;
    }();
    return axes;
}
inline DirectionalFootprint empty_footprint()
{
    DirectionalFootprint f;f.fill(-std::numeric_limits<double>::infinity());return f;
}
inline void include_footprint_vertex(DirectionalFootprint &f,XYZ v)
{
    const auto &axes=footprint_directions();
    for(std::size_t i=0;i<footprint_axes;++i)f[i]=std::max(f[i],axes[i].x*v.x+axes[i].y*v.y);
}
inline void expand_footprint(DirectionalFootprint &f,double square_padding)
{
    const auto &axes=footprint_directions();
    for(std::size_t i=0;i<footprint_axes;++i)f[i]+=square_padding*(std::abs(axes[i].x)+std::abs(axes[i].y));
}
inline double rectangle_support(Box b,XY axis)
{
    return std::max(b.lo.x*axis.x,b.hi.x*axis.x)+std::max(b.lo.y*axis.y,b.hi.y*axis.y);
}
inline bool valid_footprint(const DirectionalFootprint &f,Box b)
{
    if(!valid(b))return false;
    const auto &axes=footprint_directions();
    constexpr double eps=1e-7;
    for(std::size_t i=0;i<footprint_axes;++i){
        const auto axis=axes[i];const double upper=rectangle_support(b,axis),lower=-rectangle_support(b,{-axis.x,-axis.y});
        if(!std::isfinite(f[i])||f[i]<lower-eps||f[i]>upper+eps||f[i]+f[(i+footprint_axes/2)%footprint_axes]<-eps)return false;
        // Cardinal extrema must agree with the source AABB. Profiles are
        // generated from the same clipped vertices, not user-entered angles.
        if(i%8==0&&std::abs(f[i]-upper)>eps)return false;
    }
    return true;
}

// For any direction n between adjacent measured unit normals u,v, n=A*u+B*v
// with A,B>=0; therefore h(n)<=A*h(u)+B*h(v). This yields a conservative
// circumscribed support bound without constructing or storing polygons. The
// inclusive floating allowance and min with enclosing AABB are also conservative.
// A malformed measurement never grants a tighter bound than the original AABB.
inline double directional_support(Box b,const DirectionalFootprint *f,XY axis)
{
    const double rect=rectangle_support(b,axis);
    if(!f||!finite(axis))return rect;
    const double norm=std::hypot(axis.x,axis.y);
    if(!std::isfinite(norm)||norm<=1e-12)return rect;
    const XY u{axis.x/norm,axis.y/norm};
    double theta=std::atan2(u.y,u.x);if(theta<0)theta+=footprint_step*double(footprint_axes);
    const std::size_t raw=static_cast<std::size_t>(std::floor(theta/footprint_step));
    const std::size_t i=raw%footprint_axes,j=(i+1)%footprint_axes;
    const auto &axes=footprint_directions();
    const auto credible=[&](std::size_t k){const auto d=axes[k];return std::isfinite((*f)[k])&&
        (*f)[k]>=-rectangle_support(b,{-d.x,-d.y})-1e-7&&(*f)[k]<=rectangle_support(b,d)+1e-7;};
    if(!credible(i)||!credible(j))return rect;
    const double delta=std::clamp(theta-double(raw)*footprint_step,0.,footprint_step);
    const double denom=std::sin(footprint_step);
    const double a=std::sin(footprint_step-delta)/denom,beta=std::sin(delta)/denom;
    // Support interpolation may have cancellations for offset geometry. Bound
    // arithmetic error outward using maximum extent, never an inward tolerance.
    const double scale=1.+std::max({std::abs(b.lo.x),std::abs(b.lo.y),std::abs(b.hi.x),std::abs(b.hi.y)});
    const double estimate=norm*(a*(*f)[i]+beta*(*f)[j]+1e-8*scale);
    return std::isfinite(estimate)?std::min(rect,estimate):rect;
}
}}}
#endif
