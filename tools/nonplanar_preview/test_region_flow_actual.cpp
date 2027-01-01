#include "../../src/libslic3r/GCode/NonPlanarRegionFlow.hpp"
#include <iostream>
#include <fstream>
#include <cassert>
#include <map>
#include <tuple>
#include <iomanip>
using namespace Slic3r::GCode::NonPlanar;
double q(double x){return std::round(x*1000.)/1000.;}
double vertex(double x,double y){return std::round(std::min(4.,3.94+std::abs(y)/.4*.010+std::max(0.,std::abs(x)-2.)*.008)*1000000.)/1000000.;}
double roof(double x,double y){
 int i=std::clamp(int(std::floor((x+12.6)/.2)),0,125);
 int j=std::clamp(int(std::floor((y+3.4)/.2)),0,33);
 double a=-12.6+i*.2,b=-3.4+j*.2,u=(x-a)/.2,v=(y-b)/.2;
 if(u>=v)return (1-u)*vertex(a,b)+(u-v)*vertex(a+.2,b)+v*vertex(a+.2,b+.2);
 return (1-v)*vertex(a,b)+(v-u)*vertex(a,b+.2)+u*vertex(a+.2,b+.2);
}
int main(int argc,char **argv){
 assert(argc==3||argc==4);
 std::ifstream hf(argv[1]);std::string txt((std::istreambuf_iterator<char>(hf)),{});auto head=deserialize_head(txt);assert(head);
 std::ifstream f(argv[2]);XYZ entry,exit;f>>entry.x>>entry.y>>entry.z>>exit.x>>exit.y>>exit.z;
 Beads previous,current;std::vector<RegionLine> lines;
 for(int g=0;g<3;++g){
  int n;f>>n;for(int j=0;j<n;++j){XYZ a,b;double w,h;f>>a.x>>a.y>>a.z>>b.x>>b.y>>b.z>>w>>h;assert(f);
   if(g!=2){assert((g==0?previous:current).add({a,b,w,a.z-h}));continue;}
   RegionLine l{std::size_t(j),{},w};
   const double len=region_length(a,b),ux=(b.x-a.x)/len,uy=(b.y-a.y)/len;
   int count=int(std::ceil(len/.099));
   for(int k=0;k<=count;++k){
    double t=double(k)/count,x=q(a.x+(b.x-a.x)*t),y=q(a.y+(b.y-a.y)*t);
    for(double d:{-.2*w,0.,.2*w}) if(!previous.supports({x-uy*d,y+ux*d},3.8)){
       std::cout<<"support fail line "<<j<<" "<<x<<" "<<y<<" "<<d<<"\n";return 3;
    }
    const double fade=std::clamp(std::min(t*len-.7,len-t*len-.7)/.7,0.,1.);
    const double d=4.-(4.-roof(x,y))*fade;
    l.points.push_back({x,y,q(std::min(4.,std::ceil((d-1e-9)*1000)/1000.))});
   }
   lines.push_back(std::move(l));
  }
 }
 const auto geom=[&](XYZ a,XYZ b,double w,bool e){
  if(e){const double dx=b.x-a.x,dy=b.y-a.y,len=std::hypot(dx,dy);
   for(double t:{0.,.5,1.}){double x=a.x+dx*t,y=a.y+dy*t,z=a.z+(b.z-a.z)*t;
     if(z<roof(x,y)-.001||z>4.)return Clearance::unknown;
     for(double d:{-.2*w,0.,.2*w}){
       double px=x-dy/len*d,py=y+dx/len*d;
       if(!previous.supports({px,py},3.8)||std::abs(roof(px,py)-roof(x,y))>.25*std::abs(d)+.001)return Clearance::unknown;
     }
   }
  }
  return Clearance::clear;
 };
 RegionOptions opt{4.,3.8,.08,.08,.25,4.2,250.};
 auto plan=plan_region_low_first(lines,*head,current,opt,entry,exit,geom);
 std::cout<<"actual native trace low-first "<<plan.accepted<<" "<<plan.reason<<" commands "<<plan.commands.size()<<" length "<<plan.xy_length<<" variable "<<plan.variable_z_length<<" raised_rows "<<plan.raised_rows<<" max_raise "<<plan.max_raise<<" volume "<<plan.volume<<"\n";
 if(!plan.accepted)return 4;
 using Edge=std::tuple<int,int,int,int>;
 const auto edge=[](XYZ a,XYZ b){auto p=std::pair<int,int>{int(std::lround(1000*a.x)),int(std::lround(1000*a.y))};auto q=std::pair<int,int>{int(std::lround(1000*b.x)),int(std::lround(1000*b.y))};if(q<p)std::swap(p,q);return Edge{p.first,p.second,q.first,q.second};};
 std::map<Edge,std::pair<double,double>> expected;
 double expected_len=0.,nominal_vol=0.;
 for(const auto &l:lines)for(std::size_t i=1;i<l.points.size();++i){
   const auto a=l.points[i-1],b=l.points[i];const auto key=edge(a,b);
   assert(expected.emplace(key,std::make_pair(std::min(a.z,b.z),std::max(a.z,b.z))).second);
   expected_len+=region_length(a,b);nominal_vol+=region_length(a,b)*bead_area(l.width,.2);
 }
 Beads occupied=current;XYZ pos=entry;double volume=0.,length=0.,e_target=0.,e_quantized=0.;std::size_t travel_count=0,extrude_count=0;
 constexpr double e_per_mm3=1./(3.14159265358979323846*.875*.875);
 for(const auto &c:plan.commands){
   assert(region_same(pos,c.a));pos=c.b;
   assert(geom(c.a,c.b,c.width,c.extruding)==Clearance::clear);
   assert(clear_head(occupied,c.a,c.b,*head,4.,std::min(c.a.z,c.b.z)-3.8,false));
   if(!c.extruding){assert(c.volume==0);++travel_count;continue;}
   ++extrude_count;auto it=expected.find(edge(c.a,c.b));assert(it!=expected.end());
   assert(std::min(c.a.z,c.b.z)>=it->second.first-1e-8&&std::max(c.a.z,c.b.z)>=it->second.second-1e-8);expected.erase(it);
   assert(occupied.add({c.a,c.b,c.width,3.8}));
   const auto len=region_length(c.a,c.b);
   const auto ga=c.a.z-3.8,gb=c.b.z-3.8;
   assert(std::abs(c.volume-len*(bead_area(c.width,ga)+4*bead_area(c.width,(ga+gb)*.5)+bead_area(c.width,gb))/6)<1e-10);
   for(auto z:{c.a.z,c.b.z}){float hf=float(1.+(z-4.)/.2);assert(std::abs(q(4.+(double(hf)-1.)*.2)-z)<1e-8);}
   const double target=c.volume*e_per_mm3,base_e=bead_area(c.width,.2)*len*e_per_mm3;
   const double budget=std::floor(target*100000.+1e-10)/100000.;float ef=float(std::min(1.,budget/base_e));
   double qe=std::round(base_e*ef*100000.)/100000.;
   assert(qe>0&&qe<=target+1e-10&&target-qe<=std::max(.000010001,target*.005));
   e_target+=target;e_quantized+=qe;length+=len;volume+=c.volume;
 }
 assert(expected.empty()&&region_same(pos,exit)&&std::abs(length-expected_len)<1e-7&&std::abs(volume-plan.volume)<1e-7);
 assert(volume<=nominal_vol+1e-7&&std::abs(e_target-e_quantized)<=std::max(.001,e_target*.005));
 std::cout<<"checked "<<extrude_count<<" exact source edges, "<<travel_count<<" traversals, volume "<<volume<<" nominal "<<nominal_vol<<" E error "<<100.*(e_target-e_quantized)/e_target<<"%\n";
 Beads blocked=current;const auto &line=lines.front();assert(blocked.add({line.points.front(),line.points.back(),line.width,3.8}));
 auto duplicate=plan_region_low_first(lines,*head,blocked,opt,entry,exit,geom);
 assert(!duplicate.accepted&&duplicate.commands.empty());
 auto no=plan_region_low_first(lines,*head,current,opt,entry,exit,[](XYZ,XYZ,double,bool){return Clearance::unknown;});
 assert(!no.accepted&&no.commands.empty());
 auto ceiling=opt;ceiling.machine_max_z=4.1;
 auto noceiling=plan_region_low_first(lines,*head,current,ceiling,entry,exit,geom);
 assert(!noceiling.accepted&&noceiling.commands.empty());
 if(argc==4){std::ofstream dump(argv[3]);dump<<std::setprecision(10);for(const auto &c:plan.commands)dump<<c.extruding<<","<<c.id<<","<<c.a.x<<","<<c.a.y<<","<<c.a.z<<","<<c.b.x<<","<<c.b.y<<","<<c.b.z<<","<<c.width<<","<<c.volume<<"\n";}
 // Test same exact accepted native XYZ and stroke ordering. At full
 // nominal material, insufficient positive capacity must retain nominal E.
 // Lower scale here is a hypothetical existing material-margin fixture,
 // never a printer calibration change or a claim about a measured print.
 for(double scale:{1.,.98,.95,.90,.80}){
  size_t changed=0,waves=0,fall=0,eligible=0;double touched=0.,full=0.;
  for(size_t i=0;i<plan.commands.size();){
   if(!plan.commands[i].extruding){++i;continue;}
   std::vector<RegionFlowSample> samples;auto id=plan.commands[i].id;
   for(;i<plan.commands.size()&&plan.commands[i].extruding&&plan.commands[i].id==id;++i){
    const auto &c=plan.commands[i];
    const double target=c.volume*scale*e_per_mm3;
    const double max_e=region_length(c.a,c.b)*bead_area(c.width,.2)*scale*e_per_mm3;
    const double budget=std::floor(target*100000.+1e-10)/100000.;float ef=float(std::min(1.,budget/max_e));
    double e=std::round(max_e*ef*100000.)/100000.;
    samples.push_back({c.a,c.b,e,max_e,c.width,3.8,e_per_mm3});
   }
   auto result=plan_region_flow(samples,{.08,2.,samples[0].width},42);
   assert(result.e.size()==samples.size());
   std::int64_t old=0,new_e=0;
   for(size_t k=0;k<samples.size();++k){
    const auto &p=samples[k];old+=region_e_units(p.nominal_e);new_e+=region_e_units(result.e[k]);
    assert(result.e[k]>0&&std::abs(result.e[k]/p.nominal_e-1.)<=.080000001);
    if(result.e[k]>p.nominal_e){
     const double cap=std::min(p.max_native_e,region_length(p.a,p.b)*bead_area(p.width,std::min(p.a.z,p.b.z)-p.floor_z)*p.e_per_mm3);
     assert(result.e[k]<=cap+1e-10);
    }
    const float emit=float(result.e[k]/p.max_native_e);
    assert(std::abs(std::round(p.max_native_e*emit*100000.)/100000.-result.e[k])<1e-10);
   }
   assert(old==new_e);
   changed+=result.changed;waves+=result.waves;fall+=result.fallback_waves;eligible+=result.eligible_segments;
   touched+=result.changed_length;full+=result.total_length;
  }
  std::cout<<"bounded material scale "<<scale<<" changed "<<changed<<" of "<<extrude_count
           <<" length "<<touched<<" / "<<full<<" waves "<<waves<<" fallback "<<fall<<" capacity "<<eligible<<"\n";
  if(scale==1. || plan.variable_z_length<=1e-8)assert(changed==0);
  else if(scale==.98)assert(changed>0&&waves>0&&touched>20.);
 }
 return 0;
}
