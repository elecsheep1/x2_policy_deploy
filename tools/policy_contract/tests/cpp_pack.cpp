#include "observation.hpp"
#include <fstream>
#include <iostream>
#include <iomanip>
#include <sstream>
#include <vector>
int main(int argc,char**argv){
 if(argc!=3)return 1;
 x2_policy::Joints q0{},dq0{};for(int i=0;i<29;++i){q0[i]=float(i)*.01f;dq0[i]=float(i)*.001f;}
 x2_policy::ObservationBuilder builder(q0,dq0,.2f,.5f,.06f);
 std::ifstream in(argv[1]);std::ofstream out(argv[2]);out<<std::setprecision(9);std::string line;
 while(std::getline(in,line)){
  std::istringstream ss(line);std::vector<float> v;std::string cell;while(std::getline(ss,cell,','))v.push_back(std::stof(cell));if(v.size()!=99)return 2;
  x2_policy::Vec3 omega{},gravity{};x2_policy::Joints q{},dq{},action{};
  for(int j=0;j<3;++j){omega[j]=v[j];gravity[j]=v[3+j];}
  for(int j=0;j<29;++j){q[j]=v[6+j];dq[j]=v[35+j];action[j]=v[64+j];}
  if(v[98])builder.reset();auto x=builder.build(omega,gravity,q,dq,int(v[93]),v[94],v[95],bool(v[96]),int64_t(v[97]*1e9));
  for(size_t j=0;j<x.size();++j){if(j)out<<',';out<<x[j];}out<<'\n';builder.commit_action(action);
 }
}
