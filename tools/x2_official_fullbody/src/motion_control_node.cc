// Adapted from official X2 RL Deployment. See provenance.json.
// Hardware command output is deliberately unavailable in this stage.
#include "x2_rl_deploy_controller/motion_control_node.h"
#include <stdexcept>
#include <algorithm>
static constexpr std::chrono::milliseconds kControlPeriod(2);
static constexpr double kJointDefaultDuration=1.5;
MotionControlNode::MotionControlNode():Node("x2_official_fullbody") {
 initJointNames();
 groups_={Group{"arm",arm_joint_names_},Group{"leg",leg_joint_names_},Group{"head",head_joint_names_},Group{"waist",waist_joint_names_}};
 const auto input=declare_parameter<std::string>("input_prefix","/x2_official_lab/joint");
 if(input!="/x2_official_lab/joint"&&input!="/aima/hal/joint")throw std::runtime_error("unsupported read-only input prefix");
 auto_hold_=declare_parameter<bool>("shadow_hold_on_ready",false);
 const auto joy=declare_parameter<std::string>("joy_topic","/x2_official_lab/joy");
 if(joy!="/x2_official_lab/joy"&&joy!="/joy")throw std::runtime_error("unsupported joy input");
 auto qos=rclcpp::QoS(1).best_effort().durability_volatile();
 auto make_pub=[&](const std::string&g){
  auto p=create_publisher<aimdk_msgs::msg::JointCommandArray>("/x2_official_lab/joint/"+g+"/command",qos);
  if(std::string(p->get_topic_name()).rfind("/x2_official_lab/",0)!=0)throw std::runtime_error("hardware output remap refused");
  return p;
 };
 arm_pub_=make_pub("arm");leg_pub_=make_pub("leg");head_pub_=make_pub("head");waist_pub_=make_pub("waist");
 for(size_t i=0;i<groups_.size();i++){
  states_[i]=create_subscription<aimdk_msgs::msg::JointStateArray>(input+"/"+groups_[i].name+"/state",qos,[this,i](aimdk_msgs::msg::JointStateArray::ConstSharedPtr m){stateCallback(i,*m);});
  baselines_[i]=create_subscription<aimdk_msgs::msg::JointCommandArray>(input+"/"+groups_[i].name+"/command",qos,[this,i](aimdk_msgs::msg::JointCommandArray::ConstSharedPtr m){baselineCallback(i,*m);});
 }
 joy_sub_=create_subscription<sensor_msgs::msg::Joy>(joy,qos,std::bind(&MotionControlNode::joyCallback,this,std::placeholders::_1));
 timer_=create_wall_timer(kControlPeriod,std::bind(&MotionControlNode::tick,this));
 RCLCPP_INFO(get_logger(),"Official four-group controller adapted: 31 joints, RL disabled, PRIVATE OUTPUT ONLY; input=%s",input.c_str());
}
void MotionControlNode::fault(const std::string&why){
 if(!fault_)RCLCPP_ERROR(get_logger(),"LATCHED DAMPING: %s",why.c_str());
 fault_=true;curr_action_=McAction::DAMPING_DEFAULT;
}
void MotionControlNode::stateCallback(size_t i,const aimdk_msgs::msg::JointStateArray&m){
 auto&g=groups_[i];
 if(m.state.value||m.joints.size()!=g.names.size()){fault(g.name+" invalid state/group");return;}
 for(size_t j=0;j<g.names.size();j++){auto&v=m.joints[j];
  if(v.name!=g.names[j]||v.error_code||!std::isfinite(v.position)||!std::isfinite(v.velocity)||!std::isfinite(v.effort)){fault(g.name+" state identity/value/error");return;}
 }
 auto t=std::chrono::steady_clock::now();
 if(g.have){uint32_t delta=m.header.sequence-g.seq;if(delta>=0x80000000u){fault(g.name+" sequence regressed");return;}if(delta)g.advanced=t;}
 else g.advanced=t;
 g.have=true;g.seq=m.header.sequence;g.received=t;
 StateDB state;state_db_.GetData(state);
 for(auto&j:m.joints)state.joints[j.name]={j.name,j.position,j.velocity,j.effort};
 state_db_.SetData(state);
}
void MotionControlNode::baselineCallback(size_t i,const aimdk_msgs::msg::JointCommandArray&m){
 if(ready_)return;
 auto&g=groups_[i];
 if(m.joints.size()!=g.names.size()){fault(g.name+" invalid baseline length");return;}
 for(size_t j=0;j<g.names.size();j++){auto&v=m.joints[j];
  if(v.name!=g.names[j]||!std::isfinite(v.position)||!std::isfinite(v.velocity)||!std::isfinite(v.effort)||!std::isfinite(v.stiffness)||!std::isfinite(v.damping)||v.stiffness<0||v.damping<0||std::abs(v.velocity)>1e-6||std::abs(v.effort)>1e-6){fault(g.name+" invalid/static baseline required");return;}
 }
 for(auto&j:m.joints)cfg_->default_joints.joints[j.name]={j.position,j.stiffness,j.damping};
 g.have_baseline=true;g.baseline_at=std::chrono::steady_clock::now();
}
void MotionControlNode::joyCallback(const sensor_msgs::msg::Joy::SharedPtr msg){
 if(msg->buttons.size()<4){fault("short joystick packet");return;}
 joy_at_=std::chrono::steady_clock::now();
 auto rising=[&](size_t i){return msg->buttons[i] && (buttons_.size()<4||!buttons_[i]);};
 if(!fault_){
  if(rising(0))curr_action_=McAction::PASSIVE_DEFAULT;
  else if(rising(1))curr_action_=McAction::DAMPING_DEFAULT;
  else if(rising(2)){if(ready_){curr_action_=McAction::JOINT_DEFAULT;is_interp_=false;}}
  else if(rising(3))RCLCPP_WARN(get_logger(),"RL/ONNX disabled; square ignored");
 }
 buttons_=msg->buttons;
}
void MotionControlNode::tick(){
 if(!ready_){
  if(!auto_hold_&&joy_at_==Time{})return;
  for(auto&g:groups_)if(!g.have||!g.have_baseline||age(g.received)>.1||age(g.advanced)>.1||age(g.baseline_at)>.1)return;
  ready_=true;
  if(auto_hold_&&!fault_)curr_action_=McAction::JOINT_DEFAULT;
  RCLCPP_INFO(get_logger(),"ALL FOUR GROUPS READY; baseline targets/gains captured, private mode=%s",auto_hold_?"HOLD":"PASSIVE");
 }
 if(tick_at_!=Time{}&&age(tick_at_)>.1)fault("control/publish scheduling timeout");
 tick_at_=std::chrono::steady_clock::now();
 for(auto&g:groups_)if(age(g.received)>.1||age(g.advanced)>.1)fault(g.name+" state receive/sequence timeout");
 if(!auto_hold_&&(joy_at_==Time{}||age(joy_at_)>1.))fault("joystick heartbeat timeout");
 switch(curr_action_){case McAction::PASSIVE_DEFAULT:PassiveDefault();break;case McAction::DAMPING_DEFAULT:DampingDefault();break;case McAction::JOINT_DEFAULT:JointDefault();break;}
 std::map<std::string,JointCommand> commands;
 if(command_db_.GetData(commands)){++sequence_;publishCommands(commands);}
}

void MotionControlNode::PassiveDefault()
{
  std::map<std::string, JointCommand> commands;

  for (const auto &name : all_joint_names_) {
    JointCommand command;
    command.name      = name;
    command.position  = 0.0;
    command.velocity  = 0.0;
    command.effort    = 0.0;
    command.stiffness = 0.0;
    command.damping   = 0.0;

    commands[name] = command;
  }

  command_db_.SetData(commands);
}

void MotionControlNode::DampingDefault()
{
  std::map<std::string, JointCommand> commands;

  for (const auto &name : all_joint_names_) {
    JointCommand command;
    command.name      = name;
    command.position  = 0.0;
    command.velocity  = 0.0;
    command.effort    = 0.0;
    command.stiffness = 0.0;
    command.damping   = 5.0;

    commands[name] = command;
  }

  command_db_.SetData(commands);
}

void MotionControlNode::JointDefault()
{
  if (!is_interp_) {
    StateDB state;
    if (!state_db_.GetData(state)) return;

    interp_pos_.clear();
    for (const auto &[name, joint_state] : state.joints) interp_pos_[name] = cfg_->default_joints.joints.at(name).position;

    curr_cycles_ = 0.0;
    is_interp_   = true;
    RCLCPP_INFO(this->get_logger(), "[JOINT_DEFAULT] Start Interpolation.");
  }

  total_cycles_ = kJointDefaultDuration / std::chrono::duration<double>(kControlPeriod).count();
  if (curr_cycles_ < total_cycles_) {
    ++curr_cycles_;
  }

  double progress = curr_cycles_ / total_cycles_;

  std::map<std::string, JointCommand> commands;

  for (const auto &name : all_joint_names_) {
    double start_pos = 0.0;
    if (interp_pos_.count(name)) start_pos = interp_pos_.at(name);

    double target_pos = 0.0;
    double kp         = cfg_->default_kp;
    double kd         = cfg_->default_kd;

    if (cfg_->default_joints.joints.count(name)) {
      const auto &param = cfg_->default_joints.joints.at(name);
      target_pos        = param.position;
      kp                = param.kp;
      kd                = param.kd;
    }

    double       curr_pos = start_pos + (target_pos - start_pos) * progress;
    JointCommand command;
    command.name      = name;
    command.position  = curr_pos;
    command.velocity  = 0.0;
    command.effort    = 0.0;
    command.stiffness = kp;
    command.damping   = kd;

    commands[name] = command;
  }

  command_db_.SetData(commands);
}

void MotionControlNode::publishCommands(const std::map<std::string, JointCommand> &commands)
{
  if (!arm_joint_names_.empty()) {
    arm_pub_->publish(createCommand(arm_joint_names_, commands));
  }
  if (!leg_joint_names_.empty()) {
    leg_pub_->publish(createCommand(leg_joint_names_, commands));
  }
  if (!head_joint_names_.empty()) {
    head_pub_->publish(createCommand(head_joint_names_, commands));
  }
  if (!waist_joint_names_.empty()) {
    waist_pub_->publish(createCommand(waist_joint_names_, commands));
  }
}

void MotionControlNode::initJointNames()
{
  if (robot_model.count(JointArea::ARM)) appendJoints(robot_model[JointArea::ARM], arm_joint_names_);
  if (robot_model.count(JointArea::LEG)) appendJoints(robot_model[JointArea::LEG], leg_joint_names_);
  if (robot_model.count(JointArea::HEAD)) appendJoints(robot_model[JointArea::HEAD], head_joint_names_);
  if (robot_model.count(JointArea::WAIST)) appendJoints(robot_model[JointArea::WAIST], waist_joint_names_);
}

void MotionControlNode::appendJoints(const std::vector<JointInfo> &joint_infos, std::vector<std::string> &joint_name)
{
  for (const auto &joint_info : joint_infos) {
    joint_name.push_back(joint_info.name);
    all_joint_names_.push_back(joint_info.name);
  }
}

aimdk_msgs::msg::JointCommandArray MotionControlNode::createCommand(const std::vector<std::string>            &joint_names,
                                                                    const std::map<std::string, JointCommand> &commands)
{
  aimdk_msgs::msg::JointCommandArray msg;

  for (const auto &joint_name : joint_names) {
    if (!commands.count(joint_name)) continue;
    const auto                   &command = commands.at(joint_name);
    aimdk_msgs::msg::JointCommand ros_command;
    ros_command.name      = command.name;
    ros_command.position  = command.position;
    ros_command.velocity  = command.velocity;
    ros_command.effort    = command.effort;
    ros_command.damping   = command.damping;
    ros_command.stiffness = command.stiffness;

    msg.joints.push_back(ros_command);
  }
  msg.header.stamp = now();
  msg.header.sequence = sequence_;
  return msg;
}
