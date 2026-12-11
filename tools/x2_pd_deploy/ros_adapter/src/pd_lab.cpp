// Independent adaptation of X2 RL Deployment's PD field mapping/state semantics.
// Simulation namespace only. This does not implement real-MC ownership handover.
#include <rclcpp/rclcpp.hpp>
#include <aimdk_msgs/msg/joint_state_array.hpp>
#include <aimdk_msgs/msg/joint_command_array.hpp>
#include <chrono>
#include <cmath>
#include <array>
#include <algorithm>
using State=aimdk_msgs::msg::JointStateArray;
using Command=aimdk_msgs::msg::JointCommandArray;
using Clock=std::chrono::steady_clock;
static std::vector<std::string> names(){
 std::vector<std::string> v;
 for(auto side:{"left","right"})for(auto part:{"shoulder_pitch","shoulder_roll","shoulder_yaw","elbow","wrist_yaw","wrist_pitch","wrist_roll"})v.push_back(std::string(side)+"_"+part+"_joint");
 return v;
}
class Lab:public rclcpp::Node{
 const std::vector<std::string> names_=names();
 bool require_baseline_=false,have_baseline_=false;
 Command baseline_;
 std::vector<double> feedback_birth_;
 rclcpp::Subscription<Command>::SharedPtr baseline_sub_;
 bool supervisor_,started_=false,fault_=false,have_state_=false,have_intent_=false;
 State state_;Command intent_;std::vector<double> birth_;
 Clock::time_point state_at_{},intent_at_{},sequence_at_{},start_{},tick_{};
 uint32_t state_seq_=0,intent_seq_=0,out_seq_=0;double kp_;
 rclcpp::Publisher<Command>::SharedPtr pub_;
 rclcpp::Subscription<State>::SharedPtr sub_;
 rclcpp::Subscription<Command>::SharedPtr proposal_;
 rclcpp::TimerBase::SharedPtr timer_;
 double age(Clock::time_point x){return std::chrono::duration<double>(Clock::now()-x).count();}
 void fail(const std::string&why){if(!fault_){fault_=true;RCLCPP_ERROR(get_logger(),"LATCHED damping fallback: %s",why.c_str());}}
 template<class T>void private_topic(T x){if(std::string(x->get_topic_name()).rfind("/x2_pd_lab/",0)!=0)throw std::runtime_error("Only /x2_pd_lab/ topics allowed; hardware remap refused");}
 const std::array<double,14> lower_={-3.080506,-0.061087,-2.556907,-2.356194,-2.556907,-0.523599,-1.509710,-3.080506,-3.045600,-2.556907,-2.356194,-2.556907,-0.523599,-0.724312};
 const std::array<double,14> upper_={2.033309,3.045600,2.556907,0.000000,2.556907,0.523599,0.724312,2.033309,0.061087,2.556907,0.000000,2.556907,0.523599,1.509710};
 bool valid_state(const State&m){
  if(m.state.value!=0||m.joints.size()!=14)return false;
  for(size_t i=0;i<14;i++){auto&j=m.joints[i];if(j.name!=names_[i]||j.error_code||j.position<lower_[i]||j.position>upper_[i]||!std::isfinite(j.position)||!std::isfinite(j.velocity)||!std::isfinite(j.effort))return false;}
  return true;
 }
public:
 Lab():Node("x2_pd_lab"){
  require_baseline_=declare_parameter<bool>("require_baseline",false);
  supervisor_=declare_parameter<bool>("supervisor",true);kp_=declare_parameter<double>("elbow_kp",40.);
  if(kp_!=40.&&kp_!=45.)throw std::runtime_error("Only 40/2 and 45/2 simulation cases supported");
  auto qos=rclcpp::QoS(1).best_effort().durability_volatile();
  pub_=create_publisher<Command>(supervisor_?"/x2_pd_lab/arm/command":"/x2_pd_lab/arm/proposal",qos);private_topic(pub_);
  sub_=create_subscription<State>("/x2_pd_lab/arm/state",qos,[this](State::ConstSharedPtr m){
   if(!valid_state(*m)){fail("invalid state identity/value/error");return;}
   auto now=Clock::now();
   if(!have_state_||m->header.sequence!=state_seq_)sequence_at_=now;
   state_seq_=m->header.sequence;state_=*m;state_at_=now;
   if(!have_state_){for(auto&j:m->joints){feedback_birth_.push_back(j.position);if(!require_baseline_)birth_.push_back(j.position);}}have_state_=true;
  });private_topic(sub_);
  if(require_baseline_){
   baseline_sub_=create_subscription<Command>("/x2_pd_lab/arm/baseline",qos,[this](Command::ConstSharedPtr m){
    if(started_||have_baseline_)return;
    if(m->joints.size()!=14){fail("invalid baseline length");return;}
    auto stamp_age=(now()-rclcpp::Time(m->header.stamp)).seconds();
    if(stamp_age<-.01||stamp_age>.1){fail("stale baseline");return;}
    for(size_t i=0;i<14;i++){auto&j=m->joints[i];
     if(j.name!=names_[i]||!std::isfinite(j.position)||j.position<lower_[i]||j.position>upper_[i]||!std::isfinite(j.velocity)||!std::isfinite(j.effort)||!std::isfinite(j.stiffness)||!std::isfinite(j.damping)||j.stiffness<0||j.stiffness>100||j.damping<0||j.damping>5){fail("invalid baseline values");return;}
     if(j.velocity!=0||j.effort!=0){fail("baseline must have zero velocity/feedforward");return;}
    }
    baseline_=*m;birth_.clear();for(auto&j:m->joints)birth_.push_back(j.position);have_baseline_=true;
   });private_topic(baseline_sub_);
  }
  if(supervisor_){proposal_=create_subscription<Command>("/x2_pd_lab/arm/proposal",qos,[this](Command::ConstSharedPtr m){
   if(!have_state_||(require_baseline_&&!have_baseline_))return;
   if(m->joints.size()!=14){fail("invalid proposal length");return;}
   double stamp_age=(this->now()-rclcpp::Time(m->header.stamp)).seconds();
   if(stamp_age<-.01||stamp_age>.1){fail("stale/future proposal timestamp");return;}
   if(have_intent_&&int32_t(m->header.sequence-intent_seq_)<=0){fail("proposal sequence replay");return;}
   for(size_t i=0;i<14;i++){auto&j=m->joints[i];
    if(j.name!=names_[i]||!std::isfinite(j.position)||std::abs(j.position-birth_[i])>(i==3?.021:1e-6)||j.velocity!=0||j.effort!=0||!std::isfinite(j.damping)||!std::isfinite(j.stiffness)||
       (require_baseline_ ?
        (i==3 ? (j.stiffness<std::min(baseline_.joints[i].stiffness,kp_)||j.stiffness>std::max(baseline_.joints[i].stiffness,kp_)||j.damping<std::min(baseline_.joints[i].damping,2.)||j.damping>std::max(baseline_.joints[i].damping,2.)) : (j.stiffness!=baseline_.joints[i].stiffness||j.damping!=baseline_.joints[i].damping))
        : (j.damping!=2.||(i==3?(j.stiffness!=40.&&j.stiffness!=45.):j.stiffness!=40.)))){fail("proposal bounds or gains invalid");return;}
   }
   intent_=*m;intent_seq_=m->header.sequence;intent_at_=Clock::now();have_intent_=true;
  });private_topic(proposal_);}
  timer_=create_wall_timer(std::chrono::milliseconds(supervisor_?2:20),[this]{step();});
 }
 void step(){
  if(!have_state_||(require_baseline_&&!have_baseline_))return;
  if(!started_){if(birth_[3]-.02<=lower_[3]+.05||birth_[3]>=upper_[3]-.05){fail("elbow trajectory limit clearance");}
   if(supervisor_&&!have_intent_)return;
   start_=Clock::now();started_=true;}
  if(age(state_at_)>.1||age(sequence_at_)>.1)fail("state receive/sequence timeout");
  if(tick_!=Clock::time_point{}&&age(tick_)>.1)fail("loop stalled");
  tick_=Clock::now();
  if(supervisor_&&age(intent_at_)>.1)fail("controller heartbeat timeout");
  for(size_t i=0;i<14;i++)if(std::abs(state_.joints[i].position-feedback_birth_[i])>.08)fail("feedback displacement bound");
  if(supervisor_ && (count_publishers("/x2_pd_lab/arm/proposal")>1 || count_publishers("/x2_pd_lab/arm/command")>1))fail("competing publisher");
  Command out;
  if(supervisor_)out=intent_;
  else{
   double elapsed=age(start_);double t=elapsed-(require_baseline_?3.:0.),x=0.;if(t>3&&t<14){double z=t<7?(t-3)/4:t<=10?1.:(14-t)/4;x=-.02*z*z*z*(10-15*z+6*z*z);}
   for(size_t i=0;i<14;i++){aimdk_msgs::msg::JointCommand j;j.name=names_[i];j.position=birth_[i]+(i==3?x:0);j.stiffness=i==3?kp_:40.;j.damping=2.;
    if(require_baseline_){
     j.stiffness=baseline_.joints[i].stiffness;j.damping=baseline_.joints[i].damping;
     if(i==3){double z=std::clamp(elapsed/3.,0.,1.);double blend=z*z*z*(10-15*z+6*z*z);j.stiffness+=(kp_-j.stiffness)*blend;j.damping+=(2.-j.damping)*blend;}
    }
    out.joints.push_back(j);}
  }
  if(fault_){out.joints.clear();for(size_t i=0;i<14;i++){aimdk_msgs::msg::JointCommand j;j.name=names_[i];j.position=state_.joints[i].position;j.stiffness=0.;j.damping=2.;out.joints.push_back(j);}}
  out.header.stamp=now();out.header.sequence=out_seq_++;pub_->publish(out);
 }
};
int main(int argc,char**argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<Lab>());}catch(const std::exception&e){fprintf(stderr,"%s\n",e.what());rclcpp::shutdown();return 2;}rclcpp::shutdown();}
