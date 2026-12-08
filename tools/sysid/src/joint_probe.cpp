#include <rclcpp/rclcpp.hpp>
#include <aimdk_msgs/msg/joint_state_array.hpp>
#include <aimdk_msgs/msg/joint_command_array.hpp>
#include "x2_sysid/core.hpp"
#include <chrono>
#include <filesystem>
#include <sstream>
#include <iomanip>
#include <unordered_set>
#include <vector>
#include <iostream>
using State=aimdk_msgs::msg::JointStateArray;
using Command=aimdk_msgs::msg::JointCommandArray;
using Clock=std::chrono::steady_clock;
static int64_t ns(){
	return std::chrono::duration_cast<std::chrono::nanoseconds>(
		Clock::now().time_since_epoch()).count();
}
static std::string quote(const std::string&s){
	std::string r="\""; for (char c:s)
	{
		if (c=='\"')
		{
			r+='\"';
		}
		r+=c;
	}
	return r+'\"';
}
class Probe : public rclcpp::Node {
bool analytic_velocity_=false;
bool execute_, started_=false, hold_=false, fault_=false;
std::string group_, joint_, reason_="waiting";
double amp_, freq_, ramp_, test_, warm_, timeout_, max_error_, rate_; int index_=-1;
uint32_t sequence_=0;
int64_t latest_ns_=0, start_ns_=0, last_tick_ns_=0; State latest_;
std::vector<double> baseline_, kp_, kd_, lower_, upper_, vmax_, effmax_,
                    fault_kd_; std::vector<std::string> names_, expected_names_;
std::unique_ptr<x2_sysid::AsyncLog> log_; std::filesystem::path output_;
rclcpp::Subscription<State>::SharedPtr sub_; rclcpp::Publisher<Command>::SharedPtr pub_;
rclcpp::TimerBase::SharedPtr timer_;
void fault(const std::string&why){
	if (!fault_)
	{
		fault_=true; reason_=why;
		RCLCPP_ERROR(get_logger(),
		            "FAULT: %s. Damping commands continue; arrange controlled handover.",
		            why.c_str());
	}
}
int64_t constructed_ns_=ns();
bool fresh()const {
	return latest_ns_>0&&(ns()-latest_ns_)*1e-9<=timeout_;
}
void capture(){
	const auto n=latest_.joints.size(); if (n!=(group_=="arm"?14u:group_=="leg"?12u:3u))
	{
		throw std::runtime_error("unexpected joint count");
	}
	if (expected_names_.size()!=n)
	{
		throw std::runtime_error("joint_names must specify full group order");
	}
	for (const auto*v:{&kp_, &kd_, &lower_, &upper_, &vmax_, &effmax_, &fault_kd_})
	{
		if (v->size()!=n)
		{
			throw std::runtime_error(
				    "all gain/bound arrays must match full group length");
		}
	}
	std::unordered_set<std::string> unique;
	for (size_t i=0; i<n; ++i)
	{
		const auto&j=latest_.joints[i];
		if (j.name!=expected_names_[i]||j.name.empty()||!unique.insert(j.name).second)
		{
			throw std::runtime_error("joint names missing/duplicate");
		}
		names_.push_back(j.name); baseline_.push_back(j.position); if (j.name==joint_)
		{
			index_=int(i);
		}
		if (!std::isfinite(j.position)||!std::isfinite(j.velocity)||
		    !std::isfinite(j.effort)||j.error_code||latest_.state.value!=0)
		{
			throw std::runtime_error("invalid/error state at capture");
		}
		for (double x:{kp_[i], kd_[i], lower_[i], upper_[i], vmax_[i], effmax_[i],
		            fault_kd_[i]})
		{
			if (!std::isfinite(x))
			{
				throw std::runtime_error("nonfinite config");
			}
		}
		if (kp_[i]<=0||kd_[i]<=0||fault_kd_[i]<=0||vmax_[i]<=0||effmax_[i]<=0||
		    lower_[i]>=upper_[i]||j.position<=lower_[i]||j.position>=upper_[i])
		{
			throw std::runtime_error("invalid gain/bounds or birth outside bounds");
		}
		if (std::abs(j.velocity)>vmax_[i]||std::abs(j.effort)>effmax_[i])
		{
			throw std::runtime_error("initial velocity/effort over threshold");
		}
	}
	if (index_<0)
	{
		throw std::runtime_error("joint parameter must exactly match a live joint name");
	}
	if (baseline_[index_]-amp_<=lower_[index_]||baseline_[index_]+amp_>=upper_[index_])
	{
		throw std::runtime_error("trajectory violates reviewed position bounds");
	}
	if (amp_*(2*x2_sysid::pi*freq_+1.875/ramp_)>vmax_[index_])
	{
		throw std::runtime_error("trajectory velocity bound exceeds configured maximum");
	}
	started_=true; start_ns_=ns(); reason_="running";
	RCLCPP_INFO(get_logger(),
	            "Captured %zu joints. %s, target=%s. Other joints hold captured pose.", n,
	            execute_?"EXECUTE":"PREVIEW: NO COMMANDS", joint_.c_str());
}
void state(const State::ConstSharedPtr msg){
	latest_=*msg; latest_ns_=ns();
}
void tick(){
	const auto now=ns();
	if (!started_)
	{
		if ((now-constructed_ns_)*1e-9>15.)
		{
			fault("startup timeout: no ready state/subscriber"); rclcpp::shutdown();
			return;
		}
		if (!fresh())
		{
			return;
		}
		if (execute_&&pub_->get_subscription_count()==0)
		{
			return;
		}
		if (count_publishers("/aima/hal/joint/"+group_+"/command")>(execute_?1u:0u))
		{
			fault("another command publisher detected"); rclcpp::shutdown(); return;
		}
		try{capture();}catch (const std::exception&e){fault(e.what()); rclcpp::shutdown();
		} return;
	}
	if (!fresh())
	{
		fault("state timeout");
	}
	if (last_tick_ns_&&(now-last_tick_ns_)*1e-9>timeout_)
	{
		fault("control loop stalled");
	}
	last_tick_ns_=now;
	if (execute_&&count_publishers("/aima/hal/joint/"+group_+"/command")>1)
	{
		fault("another publisher detected");
	}
	if (log_->failed())
	{
		fault("command log failed");
	}
	if (latest_.joints.size()!=names_.size())
	{
		fault("joint count changed");
	}
	if (latest_.state.value!=0)
	{
		fault("group fault/mode state");
	}
	for (size_t i=0; i<names_.size()&&i<latest_.joints.size(); ++i)
	{
		const auto&j=latest_.joints[i];
		if (j.name!=names_[i]||j.error_code||!std::isfinite(j.position)||
		    !std::isfinite(j.velocity)||!std::isfinite(j.effort))
		{
			fault("joint identity/error/nonfinite state");
		}
		if (j.position<lower_[i]||j.position>upper_[i]||std::abs(j.velocity)>vmax_[i]||
		    std::abs(j.effort)>effmax_[i])
		{
			fault("measured joint bound exceeded");
		}
	}
	const double t=(now-start_ns_)*1e-9;
	const auto sample=x2_sysid::trajectory(std::max(0., t-warm_), amp_, freq_, ramp_, test_);
	if (sample.complete&&!hold_&&!fault_)
	{
		hold_=true; reason_="complete_hold";
		RCLCPP_INFO(get_logger(), "Test complete. %s",
		            execute_?
		            "Holding initial pose; keep running until controlled handover.":
		            "Preview complete.");
	}
	Command cmd; cmd.header.stamp=this->now(); cmd.header.sequence=sequence_++;
	std::ostringstream rows; rows<<std::setprecision(17);
	for (size_t i=0; i<names_.size(); ++i)
	{
		aimdk_msgs::msg::JointCommand j; j.name=names_[i];
		j.position=baseline_[i]+(int(i)==index_?sample.offset:0.);
		j.velocity=(analytic_velocity_&&int(i)==index_?sample.velocity:0.); j.effort=0.; j.stiffness=kp_[i];
		j.damping=kd_[i];
		if (!fault_&&fresh()&&i<latest_.joints.size()&&
		    std::abs(j.position-latest_.joints[i].position)>max_error_)
		{
			fault("tracking error exceeded");
		}
		cmd.joints.push_back(j);
	}
	if (fault_)
	{
		for (auto&j:cmd.joints)
		{
			j.stiffness=0.; j.velocity=0.; j.effort=0.;
			j.damping=fault_kd_[&j-cmd.joints.data()];
		}
	}
	// Use one fault decision for the complete group, never mixed PD/damping commands.
	if (execute_)
	{
		pub_->publish(cmd);
	}
	const auto send_ns=ns();
	for (size_t i=0; i<cmd.joints.size(); ++i)
	{
		const auto&j=cmd.joints[i];
		rows<<send_ns<<","<<cmd.header.stamp.sec<<","<<cmd.header.stamp.nanosec<<","<<
		        cmd.header.sequence<<","<<t<<","<<quote(reason_)<<","<<execute_<<","<<i<<
		        ","<<quote(j.name)<<","<<j.position<<","<<j.velocity<<","<<j.effort<<","<<
		        j.stiffness<<","<<j.damping<<"\n";
	}
	if (!log_->push(rows.str()))
	{
		fault("logging overflow/error");
	}
	if (!execute_&&(hold_||fault_))
	{
		rclcpp::shutdown();
	}
}
public:
Probe() : Node("x2_sysid_joint_probe"){
	analytic_velocity_=declare_parameter<bool>("analytic_velocity_target",false);
    group_=declare_parameter<std::string>("group", "arm");
	joint_=declare_parameter<std::string>("joint", "");
	execute_=declare_parameter<bool>("execute", false);
	if (group_!="arm"&&group_!="leg"&&group_!="waist")
	{
		throw std::runtime_error("group must be arm/leg/waist");
	}
	amp_=declare_parameter<double>("amplitude", .02);
	freq_=declare_parameter<double>("frequency", .25);
	ramp_=declare_parameter<double>("ramp_s", 2.);
	test_=declare_parameter<double>("test_s", 12.);
	warm_=declare_parameter<double>("warmup_s", 2.);
	timeout_=declare_parameter<double>("state_timeout_s",.1);
	max_error_=declare_parameter<double>("tracking_error_max",.1);
	rate_=declare_parameter<double>("command_hz", 500.);
	for (double x:{amp_, freq_, ramp_, test_, warm_, timeout_, max_error_, rate_})
	{
		if (!std::isfinite(x)||x<=0)
		{
			throw std::runtime_error("positive finite scalars required");
		}
	}
	if (rate_>1000||rate_<50)
	{
		throw std::runtime_error("command_hz must be 50..1000");
	}
	expected_names_=declare_parameter<std::vector<std::string>>("joint_names", std::vector<std::string>{});
	kp_=declare_parameter<std::vector<double>>("kp", std::vector<double>{});
	kd_=declare_parameter<std::vector<double>>("kd", std::vector<double>{}); lower_=declare_parameter<std::vector<double>>("lower", std::vector<double>{}); upper_=declare_parameter<std::vector<double>>("upper", std::vector<double>{}); vmax_=declare_parameter<std::vector<double>>("velocity_max", std::vector<double>{}); effmax_=declare_parameter<std::vector<double>>("effort_max", std::vector<double>{}); fault_kd_=declare_parameter<std::vector<double>>("fault_damping", std::vector<double>{});
	auto out=declare_parameter<std::string>("output", ""); if (out.empty() || out.find("CHANGE_")==0)
	{
		throw std::runtime_error("output required");
	}
	output_=std::filesystem::absolute(out); if (!std::filesystem::create_directories(output_))
	{
		throw std::runtime_error("output already exists");
	}
	log_=std::make_unique<x2_sysid::AsyncLog>((output_/"commands.csv").string(),
	                                        "send_steady_ns,stamp_sec,stamp_nanosec,sequence,elapsed_s,phase,executed,joint_index,joint_name,position,velocity,effort,kp,kd\n");
	std::ofstream meta(output_/"test.txt");
	meta<<std::setprecision(17)<<"group="<<group_<<"\njoint="<<joint_<<"\nexecute="<<execute_<<
	        "\namplitude="<<amp_<<"\nfrequency="<<freq_<<"\nramp_s="<<ramp_<<"\ntest_s="<<
	        test_<<"\nwarmup_s="<<warm_<<"\n";
	rclcpp::QoS qos(100); qos.best_effort().durability_volatile();
	sub_=create_subscription<State>("/aima/hal/joint/"+group_+"/state", qos,
	                                [this](State::ConstSharedPtr m){
			state(m);
		});
	if (execute_)
	{
		if (!declare_parameter<bool>("gains_and_limits_reviewed", false) || !declare_parameter<bool>("supported_and_reviewed", false))
		{
			throw std::runtime_error("execute requires supported_and_reviewed=true");
		}
		pub_=create_publisher<Command>("/aima/hal/joint/"+group_+"/command", qos);
	}
	timer_=create_wall_timer(std::chrono::nanoseconds(int64_t(1e9/rate_)), [this]{
			tick();
		});
	RCLCPP_INFO(get_logger(), "Waiting for valid group state%s",
	            execute_?" and command subscriber":"; preview only");
}
~Probe()override {
	if (log_)
	{
		log_->close(); std::ofstream f(output_/"result.txt");
		f<<"started="<<started_<<"\ncompleted="<<hold_<<"\nfault="<<fault_<<"\nreason="<<
		        reason_<<"\nlog_error="<<log_->error()<<"\n";
	}
}
bool failed()const {
	return fault_;
}
};
int main(int argc, char**argv){
	rclcpp::init(argc, argv); int rc=0;
	try{auto node=std::make_shared<Probe>(); rclcpp::spin(node); rc=node->failed()?2:0;
	}catch (const std::exception&e){std::cerr<<e.what()<<"\n"; rc=1;} if (rclcpp::ok())
	{
		rclcpp::shutdown();
	}
	return rc;
}
