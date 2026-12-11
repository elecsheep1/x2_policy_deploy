#pragma once
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <aimdk_msgs/msg/joint_command_array.hpp>
#include <aimdk_msgs/msg/joint_state_array.hpp>
#include <array>
#include <map>
#include <unordered_map>
#include <chrono>
#include <cmath>
#include "x2_rl_deploy_controller/data_board.h"
#include "x2_rl_deploy_controller/robot_model.h"
enum class McAction {PASSIVE_DEFAULT,DAMPING_DEFAULT,JOINT_DEFAULT};
struct JointState {std::string name;double position=0,velocity=0,effort=0;};
struct JointCommand {std::string name;double position=0,velocity=0,effort=0,stiffness=0,damping=0;};
struct DefaultParam {double position=0,kp=0,kd=0;};
struct Option {double default_kp=0,default_kd=0;struct {std::unordered_map<std::string,DefaultParam> joints;} default_joints;};
class MotionControlNode:public rclcpp::Node {
 using Time=std::chrono::steady_clock::time_point;
 struct StateDB {std::map<std::string,JointState> joints;};
 struct Group {std::string name;std::vector<std::string> names;Time received{},advanced{},baseline_at{};uint32_t seq=0;bool have=false,have_baseline=false;};
 std::array<Group,4> groups_;
 std::shared_ptr<Option> cfg_=std::make_shared<Option>();
 DataBoard<StateDB> state_db_;
 DataBoard<std::map<std::string,JointCommand>> command_db_;
 std::array<rclcpp::Subscription<aimdk_msgs::msg::JointStateArray>::SharedPtr,4> states_;
 std::array<rclcpp::Subscription<aimdk_msgs::msg::JointCommandArray>::SharedPtr,4> baselines_;
 rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
 rclcpp::Publisher<aimdk_msgs::msg::JointCommandArray>::SharedPtr arm_pub_,leg_pub_,head_pub_,waist_pub_;
 rclcpp::TimerBase::SharedPtr timer_;
 std::vector<std::string> arm_joint_names_,leg_joint_names_,head_joint_names_,waist_joint_names_,all_joint_names_;
 McAction curr_action_=McAction::PASSIVE_DEFAULT;
 double total_cycles_=0,curr_cycles_=0;bool is_interp_=false,ready_=false,fault_=false,auto_hold_=false;
 std::unordered_map<std::string,double> interp_pos_;
 std::vector<int32_t> buttons_;Time joy_at_{},tick_at_{};uint32_t sequence_=0;
 double age(Time t)const {return std::chrono::duration<double>(std::chrono::steady_clock::now()-t).count();}
 void fault(const std::string&why);
 void tick();
 void stateCallback(size_t i,const aimdk_msgs::msg::JointStateArray&m);
 void baselineCallback(size_t i,const aimdk_msgs::msg::JointCommandArray&m);
 void joyCallback(const sensor_msgs::msg::Joy::SharedPtr msg);
 void initJointNames();
 void appendJoints(const std::vector<JointInfo>&,std::vector<std::string>&);
 void publishCommands(const std::map<std::string,JointCommand>&);
 aimdk_msgs::msg::JointCommandArray createCommand(const std::vector<std::string>&,const std::map<std::string,JointCommand>&);
 public:
 MotionControlNode();
 void PassiveDefault();void DampingDefault();void JointDefault();
};
