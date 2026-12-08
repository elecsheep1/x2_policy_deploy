#include "x2_sysid/core.hpp"
#include <cassert>
#include <filesystem>
#include <iostream>
int main(){
 using namespace x2_sysid;
 for(double t=0;t<5;t+=.001){auto s=trajectory(t,.02,.5,1,2);assert(std::isfinite(s.offset));assert(std::abs(s.offset)<=.0200001);assert(std::abs(s.velocity)<=.02*(pi+1.875));if(t>.001&&t<3.999){const double h=1e-6;auto a=trajectory(t+h,.02,.5,1,2),b=trajectory(t-h,.02,.5,1,2);assert(std::abs((a.offset-b.offset)/(2*h)-s.velocity)<1e-6);}}
 assert(trajectory(4,.02,.5,1,2).complete);assert(trajectory(4,.02,.5,1,2).offset==0);
 const auto path=std::filesystem::temp_directory_path()/"x2_sysid_core_test.csv";
 {AsyncLog log(path.string(),"header\n");for(int i=0;i<1000;++i)assert(log.push("row\n"));log.close();assert(!log.failed());}
 std::ifstream f(path);std::string line;int n=0;while(std::getline(f,line))++n;assert(n==1001);std::filesystem::remove(path);
 std::cout<<"trajectory derivative/bounds/endpoints and asynchronous drain PASS\n";
}
