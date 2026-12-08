#pragma once
#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
namespace x2_policy {
using Joints=std::array<float,29>;
using Vec3=std::array<float,3>;
using ActorInput=std::array<float,471>;
inline Vec3 projected_gravity_xyzw(std::array<float,4> q){
 float n=0;for(float v:q){if(!std::isfinite(v))throw std::invalid_argument("quaternion nonfinite");n+=v*v;}n=std::sqrt(n);if(std::abs(n-1.f)>.01f)throw std::invalid_argument("bad quaternion norm");for(float&v:q)v/=n;
 // Inverse rotate world gravity [0,0,-1] by root-to-world xyzw.
 const float x=-q[0],y=-q[1],z=-q[2],w=q[3];const Vec3 t{-2*y,2*x,0};
 return {w*t[0]-z*t[1],w*t[1]+z*t[0],-1+x*t[1]-y*t[0]};
}
class ObservationBuilder {
 Joints q0_,dq0_,previous_{};
 std::array<std::array<float,93>,5> history_{};
 bool initialized_=false;int64_t stamp_=0;
 float enter_duration_,return_duration_,exit_duration_;
 template<size_t N>static void check(const std::array<float,N>&v){for(float x:v)if(!std::isfinite(x))throw std::invalid_argument("nonfinite observation");}
 public:
 ObservationBuilder(Joints q0,Joints dq0,float enter_duration,float return_duration,float exit_duration):q0_(q0),dq0_(dq0),enter_duration_(enter_duration),return_duration_(return_duration),exit_duration_(exit_duration){check(q0);check(dq0);for(float t:{enter_duration,return_duration,exit_duration})if(!std::isfinite(t)||t<=0)throw std::invalid_argument("goal durations");}
 void reset(){initialized_=false;previous_.fill(0);stamp_=0;}
 void commit_action(const Joints&raw){check(raw);previous_=raw;}
 ActorInput build(const Vec3&omega,const Vec3&gravity,const Joints&q,const Joints&dq,int mode,float enter_s,float exit_s,bool succeeded,int64_t timestamp_ns){
  check(omega);check(gravity);check(q);check(dq);
  if(mode<0||mode>2||!std::isfinite(enter_s)||!std::isfinite(exit_s)||enter_s<0||exit_s<0||(initialized_&&timestamp_ns<=stamp_))throw std::invalid_argument("goal or timestamp");
  std::array<float,93> frame{};
  std::copy(omega.begin(),omega.end(),frame.begin());std::copy(gravity.begin(),gravity.end(),frame.begin()+3);
  for(size_t j=0;j<29;++j){frame[6+j]=q[j]-q0_[j];frame[35+j]=dq[j]-dq0_[j];frame[64+j]=previous_[j];}
  if(!initialized_)for(auto&h:history_)h=frame;
  else{for(size_t h=0;h<4;++h)history_[h]=history_[h+1];history_[4]=frame;}
  initialized_=true;stamp_=timestamp_ns;ActorInput out{};size_t k=0;
  constexpr std::array<size_t,5> starts{0,3,6,35,64},dims{3,3,29,29,29};
  for(size_t term=0;term<5;++term)for(size_t h=0;h<5;++h)for(size_t j=0;j<dims[term];++j)out[k++]=history_[h][starts[term]+j];
  out[465+mode]=1;out[468]=std::clamp(enter_s/(mode==2?return_duration_:enter_duration_),0.f,1.f);out[469]=std::clamp(exit_s/exit_duration_,0.f,1.f);out[470]=succeeded?1.f:0.f;return out;
 }
};
}
