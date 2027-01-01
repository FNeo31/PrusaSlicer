#ifndef slic3r_GCode_NonPlanarRegionFlow_hpp_
#define slic3r_GCode_NonPlanarRegionFlow_hpp_
// SPDX-License-Identifier: AGPL-3.0-or-later
#include "NonPlanarRegionOrder.hpp"
#include "TopFlowTexture.hpp"
#include <cstdint>
namespace Slic3r { namespace GCode { namespace NonPlanar {

struct RegionFlowSample {
    XYZ a,b;
    double nominal_e, max_native_e;
    double width, floor_z, e_per_mm3;
};
struct RegionFlowResult {
    std::vector<double> e;
    std::size_t changed=0, waves=0, fallback_waves=0, eligible_segments=0;
    double total_length=0., changed_length=0.;
    const char *reason="no_certified_wave";
};
inline constexpr double region_e_quantum=.00001;
inline std::int64_t region_e_units(double e){return std::llround(e/region_e_quantum);}
// All additional material must fit INSIDE the already certified bead
// envelope even at the smallest gap of the rounded sloping segment.
// Never enlarge a bead, change region/path order or XYZ, or increase the
// native full-rate E cap. Assumes the same attached, squashed bead model
// as the native geometry planner; not a physical swelling/contact proof.
// The actual quantized baseline E is conserved exactly per complete wave.
inline RegionFlowResult plan_region_flow(const std::vector<RegionFlowSample> &s,
    const TopFlowTexture::Settings &settings,std::uint32_t seed)
{
    RegionFlowResult out;
    if(s.empty()||s.size()>20000)return out;
    std::vector<double> ds;std::vector<std::int64_t> b,cap;
    ds.reserve(s.size());b.reserve(s.size());cap.reserve(s.size());out.e.reserve(s.size());
    const double amplitude=settings.effective_amplitude(),wave=settings.effective_wavelength();
    for(std::size_t i=0;i<s.size();++i){
        const auto &p=s[i];const double xy=region_length(p.a,p.b),xyz=std::hypot(xy,p.b.z-p.a.z);
        const double gap=std::min(p.a.z,p.b.z)-p.floor_z;
        if(!finite(p.a)||!finite(p.b)||!std::isfinite(p.width)||p.width<=0||
            !std::isfinite(gap)||gap<=0||gap>p.width||!std::isfinite(p.e_per_mm3)||p.e_per_mm3<=0||
            !std::isfinite(p.nominal_e)||p.nominal_e<=0||p.nominal_e>10000||
            !std::isfinite(p.max_native_e)||p.max_native_e<=0||p.max_native_e>10000||
            p.max_native_e<p.nominal_e-.5*region_e_quantum-1e-10||
            !std::isfinite(xy)||xy<=0||!std::isfinite(xyz)||
            (i&&!region_same(s[i-1].b,p.a)))return {};
        const auto u=region_e_units(p.nominal_e);
        if(u<=0||std::abs(p.nominal_e-u*region_e_quantum)>1e-10)return {};
        out.e.push_back(p.nominal_e);ds.push_back(xyz);b.push_back(u);out.total_length+=xyz;
        // Actual XYZ distance for wave; XY material density overestimates
        // sloped deposition. The existing native speed cap is unchanged.
        const double upper=std::min(p.max_native_e,xy*bead_area(p.width,gap)*p.e_per_mm3);
        const auto capacity=std::max<std::int64_t>(0,std::int64_t(std::floor(upper/region_e_quantum+1e-9))-u);
        cap.push_back(capacity);
        if(capacity>0)++out.eligible_segments;
    }
    if(amplitude<=0||wave<=0||out.total_length<wave){out.reason="disabled_or_short";return out;}
    constexpr double pi=3.14159265358979323846;
    for(std::size_t first=0;first<s.size();){
        std::size_t last=first;double length=0.;
        while(last<s.size()&&length<wave){length+=ds[last++];}
        if(length<wave||last-first<8){++out.fallback_waves;break;}
        std::vector<std::int64_t> want(last-first,0);std::int64_t positive=0,negative=0;
        double position=0.;const auto hash=TopFlowTexture::mix(seed+std::uint32_t(first));
        const double gain=(.65+.35*double((hash>>1)&255u)/255.)*((hash&1u)?-1.:1.);
        bool sampled=true;
        for(std::size_t i=first;i<last;++i){
            if(ds[i]>length/8+.001){sampled=false;break;}
            const double shape=gain*std::sin(2*pi*(position+.5*ds[i])/length);position+=ds[i];
            const auto ideal=std::int64_t(std::floor(amplitude*std::abs(shape)*b[i]));
            auto d=shape>=0?std::min(ideal,cap[i]):-std::min(ideal,b[i]-1);
            want[i-first]=d;if(d>0)positive+=d;else negative-=d;
        }
        const auto paired=std::min(positive,negative);
        if(!sampled||paired<=0){++out.fallback_waves;first=last;continue;}
        // Balance exact integer quantum counts; no negative-only texture.
        std::int64_t p_acc=0,n_acc=0,p_emit=0,n_emit=0;
        bool peak_plus=false,peak_minus=false,valid=true;
        std::vector<std::int64_t> actual(want.size());
        for(std::size_t k=0;k<want.size();++k){
            const auto w=want[k];std::int64_t d=0;
            if(w>0){p_acc+=w;const auto now=p_acc==positive?paired:std::int64_t(std::floor((long double)p_acc*paired/positive));d=now-p_emit;p_emit=now;}
            else if(w<0){n_acc-=w;const auto now=n_acc==negative?paired:std::int64_t(std::floor((long double)n_acc*paired/negative));d=-(now-n_emit);n_emit=now;}
            actual[k]=d;const auto i=first+k;
            if(b[i]+d<=0||d>cap[i]||std::abs(double(d))>amplitude*b[i]+1e-8){valid=false;break;}
            // Avoid reporting isolated quantization noise as useful texture.
            if(double(d)>=.01*b[i])peak_plus=true;
            if(double(-d)>=.01*b[i])peak_minus=true;
        }
        if(!valid||p_emit!=paired||n_emit!=paired||!peak_plus||!peak_minus){++out.fallback_waves;first=last;continue;}
        for(std::size_t k=0;k<actual.size();++k){const auto i=first+k;out.e[i]=(b[i]+actual[k])*region_e_quantum;if(actual[k]){++out.changed;out.changed_length+=ds[i];}}
        ++out.waves;first=last;
    }
    if(out.changed)out.reason="bounded_existing_envelope";
    return out;
}
}}}
#endif
