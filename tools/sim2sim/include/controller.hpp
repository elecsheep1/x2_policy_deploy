#pragma once
#include "observation.hpp"
#include <array>
#include <cmath>
#include <limits>
namespace x2_policy {
// Config array order is documented by CONFIG_KEYS in bridge.py.
using ModeConfig=std::array<float,17>;
using SuccessConfig=std::array<float,7>;
struct Geometry {float height,root_up,torso_up,speed,spin;bool feet;float success_speed;};
class Controller {
 ObservationBuilder builder_;Joints q0_,velocity_,lower_,upper_,previous_target_;ModeConfig c_;SuccessConfig success_;
 float dt_,clip_;bool target_ready_=false;int hold_steps_=0,max_hold_steps_=0;int mode_=0;bool succeeded_=false;float enter_=0,exit_=0;
 static float cosdeg(float x){return std::cos(x*3.14159265358979323846f/180.f);}
 public:
 Controller(Joints q0,Joints dq0,Joints velocity,Joints lower,Joints upper,ModeConfig cfg,SuccessConfig success,float dt,float clip):builder_(q0,dq0,cfg[4],cfg[16],cfg[11]),q0_(q0),velocity_(velocity),lower_(lower),upper_(upper),c_(cfg),success_(success),dt_(dt),clip_(clip){
  if(!std::isfinite(dt)||dt<=0||!std::isfinite(clip)||clip<0)throw std::invalid_argument("dt/clip");
  for(float x:cfg)if(!std::isfinite(x))throw std::invalid_argument("mode config");
  for(float x:success)if(!std::isfinite(x))throw std::invalid_argument("success config");
  for(size_t j=0;j<29;++j)if(!std::isfinite(velocity[j])||velocity[j]<=0||!std::isfinite(lower[j])||!std::isfinite(upper[j])||lower[j]>=upper[j])throw std::invalid_argument("joint bounds");
 }
 void reset(const Joints&measured){for(float x:measured)if(!std::isfinite(x))throw std::invalid_argument("reset q");builder_.reset();previous_target_=measured;target_ready_=true;mode_=0;succeeded_=false;enter_=exit_=0;hold_steps_=max_hold_steps_=0;}
 void update(const Geometry&g){
  for(float x:{g.height,g.root_up,g.torso_up,g.speed,g.spin,g.success_speed})if(!std::isfinite(x))throw std::invalid_argument("geometry");
  const int old=mode_;const float up=std::min(g.root_up,g.torso_up);
  const bool enter=g.height>=c_[0]&&up>=cosdeg(c_[1])&&g.feet&&g.speed<=c_[2]&&g.spin<=c_[3];
  const bool severe=g.height<c_[5]||up<cosdeg(c_[6]);
  const bool disturbed=g.height<c_[7]||up<cosdeg(c_[8])||g.speed>c_[9]||g.spin>c_[10];
  const bool balanced=g.height>=c_[12]&&up>=cosdeg(c_[13])&&g.feet&&g.speed<=c_[14]&&g.spin<=c_[15];
  enter_=((old==0&&enter)||(old==2&&balanced))?enter_+dt_:0;
  exit_=(old==1&&succeeded_&&disturbed)?exit_+dt_:0;
  if(old==0&&enter&&enter_+1e-6f>=c_[4])mode_=1;
  if(old==1&&succeeded_&&disturbed&&exit_+1e-6f>=c_[11])mode_=2;
  if(old==2&&balanced&&enter_+1e-6f>=c_[16])mode_=1;
  if(severe)mode_=0;
  if(mode_!=old)enter_=exit_=0;
  // Success updates AFTER mode update, as in training termination order.
  const bool valid=g.height>success_[0]&&g.root_up>std::cos(success_[1])&&g.torso_up>std::cos(success_[2])&&g.success_speed<success_[3]&&g.spin<success_[4]&&g.feet;
  hold_steps_=valid?hold_steps_+1:0;max_hold_steps_=std::max(max_hold_steps_,hold_steps_);
  if(hold_steps_>=int(std::ceil(double(success_[5])/double(dt_)-1e-5)))succeeded_=true;
 }
 ActorInput observe(const Vec3&omega,const Vec3&gravity,const Joints&q,const Joints&dq,int64_t timestamp){return builder_.build(omega,gravity,q,dq,mode_,enter_,exit_,succeeded_,timestamp);}
 Joints action(Joints raw,float scale,float fraction){
  if(!target_ready_)throw std::logic_error("reset before action");if(!std::isfinite(scale)||!std::isfinite(fraction)||fraction<=0||fraction>1)throw std::invalid_argument("action config");
  Joints target{};for(size_t j=0;j<29;++j){if(!std::isfinite(raw[j]))throw std::invalid_argument("nonfinite action");if(clip_>0)raw[j]=std::clamp(raw[j],-clip_,clip_);const float desired=std::clamp(q0_[j]+scale*raw[j],lower_[j],upper_[j]);const float prev=std::clamp(previous_target_[j],lower_[j],upper_[j]);const float delta=velocity_[j]*fraction*dt_;target[j]=std::clamp(prev+std::clamp(desired-prev,-delta,delta),lower_[j],upper_[j]);}
  previous_target_=target;builder_.commit_action(raw);return target;
 }
 std::array<float,7> state()const{return {float(mode_),enter_,exit_,succeeded_?1.f:0.f,hold_steps_*dt_,max_hold_steps_*dt_,float(hold_steps_)};}
};
}
