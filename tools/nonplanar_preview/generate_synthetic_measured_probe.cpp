#include "NonPlanarInventory.hpp"
#include <cassert>
#include <fstream>
#include <iostream>
using namespace Slic3r::GCode::NonPlanar;
int main(int argc,char**argv){
 if(argc!=2)return 1;const std::string prefix=argv[1];
 const double tau=6.2831853071795864769;constexpr size_t n=64;
 // A reproducible generic geometry only, not a manufacturer's real nozzle.
 // Outer face radius .5 mm, cone half-angle 45 degrees (z0..2), then shank
 // and simple heater envelope. Circumscribe the analytic rings so the mesh
 // does not under-report the radial extent of the solid probe.
 const std::array<double,5> z{0.,2.,4.8,5.,6.};const std::array<double,5> rad{.5,2.5,2.5,4.,4.};
 std::vector<std::array<XYZ,n>> ring(z.size());
 for(size_t j=0;j<z.size();++j)for(size_t i=0;i<n;++i){const double a=tau*i/n,r=rad[j]/std::cos(tau/(2*n))+1e-5;ring[j][i]={double(float(r*std::cos(a))),double(float(r*std::sin(a))),double(float(z[j]))};}
 std::vector<Triangle> triangles;
 for(size_t j=0;j+1<z.size();++j)for(size_t i=0;i<n;++i){size_t k=(i+1)%n;triangles.push_back({ring[j][i],ring[j][k],ring[j+1][i]});triangles.push_back({ring[j][k],ring[j+1][k],ring[j+1][i]});}
 for(size_t i=0;i<n;++i){const size_t j=(i+1)%n;triangles.push_back({XYZ{0,0,0},ring.front()[j],ring.front()[i]});triangles.push_back({XYZ{0,0,6},ring.back()[i],ring.back()[j]});}
 std::ofstream out(prefix+".stl",std::ios::binary);char header[80]={};out.write(header,80);uint32_t count=triangles.size();out.write(reinterpret_cast<char*>(&count),4);
 for(auto t:triangles){float a[12]={};for(size_t i=0;i<3;++i){a[3+i*3]=float(t[i].x);a[4+i*3]=float(t[i].y);a[5+i*3]=float(t[i].z);}out.write(reinterpret_cast<char*>(a),48);uint16_t zero=0;out.write(reinterpret_cast<char*>(&zero),2);}
 auto p=head_from_mesh(triangles,{0,0,0},.4,.15,0.);assert(p&&valid_head(*p));const auto np3=serialize_head(*p);assert(np3.starts_with("NP3 ")&&deserialize_head(np3));p->footprints.clear();const auto np1=serialize_head(*p);assert(np1.starts_with("NP1 ")&&deserialize_head(np1));
 std::ofstream(prefix+".np1")<<np1<<'\n';std::ofstream(prefix+".np3")<<np3<<'\n';
 std::cout<<count<<" synthetic triangles, "<<p->bands.size()<<" bands, NP1/NP3 verified; generic radius .5 and cone half-angle 45deg only\n";
}
