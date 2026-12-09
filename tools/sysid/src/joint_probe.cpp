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
#include <mutex>
#include <thread>
#include <atomic>
#include <array>
#include <unistd.h>
#include <sys/syscall.h>
#include <sys/prctl.h>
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
uint64_t published_commands_=0;
uint64_t state_messages_received_=0, fault_received_count_=0;
int64_t observed_tick_ns_=0, fault_ns_=0, fault_state_receive_ns_=0;
double tick_gap_ms_=0., max_tick_gap_ms_=0., max_receive_gap_ms_=0., max_state_age_ms_=0.;
double fault_state_age_ms_=-1., fault_tick_gap_ms_=0.;
uint32_t fault_state_sequence_=0;
int64_t latest_ns_=0, start_ns_=0, last_tick_ns_=0; State latest_;
std::vector<double> baseline_, kp_, kd_, lower_, upper_, vmax_, effmax_,
                    fault_kd_; std::vector<std::string> names_, expected_names_;
std::unique_ptr<x2_sysid::AsyncLog> log_; std::filesystem::path output_;
rclcpp::Subscription<State>::SharedPtr sub_; rclcpp::Publisher<Command>::SharedPtr pub_;
rclcpp::TimerBase::SharedPtr timer_;
// The receiving executor never formats CSV or runs the 500 Hz control callback.
rclcpp::CallbackGroup::SharedPtr state_group_;
rclcpp::executors::SingleThreadedExecutor state_executor_;
std::thread state_thread_;
std::mutex state_mutex_;
State::ConstSharedPtr received_state_;
int64_t received_ns_=0;
uint64_t received_count_=0;
double received_max_gap_ms_=0.;
std::string received_error_, receiver_error_;
// Opt-in evidence collection is forbidden during active control.
bool receive_diagnostics_=false;
int64_t state_depth_=100;
double diagnostic_pause_s_=4.;
std::atomic<int64_t> receiver_tid_{0}, receiver_heartbeat_ns_{0};
std::atomic<int64_t> callback_enter_ns_{0}, callback_exit_ns_{0};
std::atomic<int> receiver_phase_{0}; // 0 not started, 1 spinning, 2 callback/lock, 3 exited
rclcpp::TimerBase::SharedPtr receiver_heartbeat_;
struct ReceiveEvent {
 int64_t enter_ns, exit_ns, wall_ns, stamp_ns, meas_ns;
 uint32_t sequence;
};
std::array<ReceiveEvent, 16384> receive_events_{};
uint64_t event_count_=0;
void save_receive_diagnostics(const char* label){
 if (!receive_diagnostics_) return;
 const auto detected_ns=ns();
 const auto tid=receiver_tid_.load();
 const auto heartbeat=receiver_heartbeat_ns_.load();
 const auto enter=callback_enter_ns_.load(), leave=callback_exit_ns_.load();
 const auto phase=receiver_phase_.load();
 std::ofstream f(output_/(std::string(label)+"_receiver.txt"));
 f << "pid=" << getpid() << "\nreceiver_tid=" << tid
   << "\ndetected_steady_ns=" << detected_ns
   << "\nreceiver_phase=" << phase
   << "\nreceiver_heartbeat_steady_ns=" << heartbeat
   << "\ncallback_enter_steady_ns=" << enter
   << "\ncallback_exit_steady_ns=" << leave
   << "\nstate_depth=" << state_depth_
   << "\nfault_state_receive_steady_ns=" << fault_state_receive_ns_
   << "\nfault_state_sequence=" << fault_state_sequence_ << "\n";
 // Do not turn diagnostic capture into another unbounded wait on the receiver lock.
 std::vector<ReceiveEvent> events; events.reserve(receive_events_.size());
 std::unique_lock<std::mutex> lock(state_mutex_,std::try_to_lock);
 f << "trace_lock_acquired=" << lock.owns_lock() << "\n";
 if (lock.owns_lock()) {
  const auto count=event_count_;
  for (uint64_t i=count>receive_events_.size()?count-receive_events_.size():0;i<count;++i)
   events.push_back(receive_events_[i%receive_events_.size()]);
  lock.unlock();
  std::ofstream csv(output_/(std::string(label)+"_receive.csv"));
  csv << "callback_enter_steady_ns,callback_exit_steady_ns,receive_wall_ns,stamp_ns,meas_stamp_ns,sequence\n";
  for (const auto& e:events) {
   csv << e.enter_ns << ',' << e.exit_ns << ',' << e.wall_ns << ','
       << e.stamp_ns << ',' << e.meas_ns << ',' << e.sequence << '\n';
  }
 }
}
void diagnostic_fault_pause(){
 if (!receive_diagnostics_) return;
 save_receive_diagnostics("fault");
 // The parent collects /proc first, then attempts GDB while the reader remains alive.
 std::ofstream marker(output_/"fault.ready.tmp");
 marker << getpid() << "\n"; marker.close();
 std::filesystem::rename(output_/"fault.ready.tmp",output_/"fault.ready");
 std::this_thread::sleep_for(std::chrono::duration<double>(diagnostic_pause_s_));
}
void snapshot_state(){
	State::ConstSharedPtr message;
	{
		std::lock_guard<std::mutex> lock(state_mutex_);
		message=received_state_; latest_ns_=received_ns_;
		state_messages_received_=received_count_;
		max_receive_gap_ms_=received_max_gap_ms_;
		receiver_error_=received_error_;
	}
	// Deep-copy outside the lock; the subscription retains an immutable shared message.
	if (message) latest_=*message;
}
void stop_receiver(){
	state_executor_.cancel();
	if (state_thread_.joinable()) state_thread_.join();
	snapshot_state();
}
void fault(const std::string&why){
	if (!fault_)
	{
		fault_=true; reason_=why;
		fault_ns_=ns(); fault_state_receive_ns_=latest_ns_;
		fault_state_age_ms_=latest_ns_>0?(fault_ns_-latest_ns_)*1e-6:-1.;
		fault_tick_gap_ms_=tick_gap_ms_; fault_received_count_=state_messages_received_;
		fault_state_sequence_=latest_.header.sequence;
		if (!execute_)
		{
			RCLCPP_ERROR(get_logger(), "PREVIEW rejected: %s. No joint commands were published.",
			             why.c_str());
		}
		else if (!started_)
		{
			RCLCPP_ERROR(get_logger(), "Startup rejected: %s. No joint commands were published.",
			             why.c_str());
		}
		else
		{
			RCLCPP_ERROR(get_logger(),
			             "FAULT: %s. Damping fallback selected; keep the process running and arrange controlled handover.",
			             why.c_str());
		}
		std::ostringstream timing;
		timing << std::setprecision(10) << "Timing snapshot: state_age_ms=" << fault_state_age_ms_
		       << ", tick_gap_ms=" << fault_tick_gap_ms_ << ", received=" << fault_received_count_
		       << ", last_sequence=" << fault_state_sequence_;
		RCLCPP_ERROR(get_logger(), "%s", timing.str().c_str());
        diagnostic_fault_pause();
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
	std::vector<std::string> errors;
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
		auto diagnostic = [&]() {
			std::ostringstream text;
			text << std::setprecision(10) << j.name << ": position=" << j.position
			     << " rad, configured open bounds=(" << lower_[i] << ", " << upper_[i]
			     << ") rad";
			return text.str();
		};
		if (!std::isfinite(j.position)||!std::isfinite(j.velocity)||
		    !std::isfinite(j.effort)||j.error_code||latest_.state.value!=0)
		{
			errors.push_back(diagnostic()+": invalid/nonfinite feedback or joint/group error");
		}
		bool finite_config = true;
		for (double x:{kp_[i], kd_[i], lower_[i], upper_[i], vmax_[i], effmax_[i],
		            fault_kd_[i]})
		{
			if (!std::isfinite(x))
			{
				finite_config = false;
			}
		}
		if (!finite_config || kp_[i]<=0||kd_[i]<=0||fault_kd_[i]<=0||vmax_[i]<=0||
		    effmax_[i]<=0||lower_[i]>=upper_[i])
		{
			errors.push_back(diagnostic()+": invalid/nonfinite gains or bounds");
		}
		if (j.position<=lower_[i]||j.position>=upper_[i])
		{
			errors.push_back(diagnostic()+": initial position outside configured open bounds");
		}
		if (std::abs(j.velocity)>vmax_[i]||std::abs(j.effort)>effmax_[i])
		{
			std::ostringstream details;
			details << diagnostic() << ": initial velocity=" << j.velocity
			        << " rad/s (max absolute " << vmax_[i] << "), effort=" << j.effort
			        << " (max absolute " << effmax_[i] << ") exceeds threshold";
			errors.push_back(details.str());
		}
	}
	if (!errors.empty())
	{
		std::ostringstream details;
		details << "initial group validation failed (" << errors.size() << " issue(s))";
		for (const auto& error : errors) details << "\n  " << error;
		throw std::runtime_error(details.str());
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
	            "Captured %zu joints. %s, target=%s. %s", n,
	            execute_?"EXECUTE":"PREVIEW: NO COMMANDS", joint_.c_str(),
	            execute_?"Other joints hold captured pose.":
	                     "Other joint targets are previewed at captured pose; nothing is sent.");
}
void state(const State::ConstSharedPtr msg){
	const auto receive_ns=ns();
 if (receive_diagnostics_) { callback_enter_ns_=receive_ns; receiver_phase_=2; }
 std::lock_guard<std::mutex> lock(state_mutex_);
	if (received_ns_>0)
		received_max_gap_ms_=std::max(received_max_gap_ms_,(receive_ns-received_ns_)*1e-6);
	received_state_=msg; received_ns_=receive_ns; ++received_count_;
 if (receive_diagnostics_) {
  const auto wall=std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
  const auto leave=ns();
  receive_events_[event_count_++%receive_events_.size()]={receive_ns,leave,wall,
    int64_t(msg->header.stamp.sec)*1000000000LL+msg->header.stamp.nanosec,
    int64_t(msg->header.meas_stamp.sec)*1000000000LL+msg->header.meas_stamp.nanosec,
    msg->header.sequence};
  callback_exit_ns_=leave; receiver_phase_=1;
 }
}
void tick(){
	snapshot_state();
	const auto now=ns();
	tick_gap_ms_=observed_tick_ns_>0?(now-observed_tick_ns_)*1e-6:0.;
	observed_tick_ns_=now;
	max_tick_gap_ms_=std::max(max_tick_gap_ms_,tick_gap_ms_);
	if (latest_ns_>0) max_state_age_ms_=std::max(max_state_age_ms_,(now-latest_ns_)*1e-6);
	if (!receiver_error_.empty())
	{
		fault("state receiver failed: "+receiver_error_);
		if (!started_ || !execute_) { rclcpp::shutdown(); return; }
	}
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
		const auto existing_publishers = count_publishers("/aima/hal/joint/"+group_+"/command");
		if (execute_ && existing_publishers>1u)
		{
			fault("another command publisher detected"); rclcpp::shutdown(); return;
		}
		if (!execute_ && existing_publishers>0u)
		{
			RCLCPP_INFO(get_logger(),
			            "PREVIEW observing %zu existing command publisher(s); no control takeover or joint commands.",
			            existing_publishers);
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
		++published_commands_;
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
 receive_diagnostics_=declare_parameter<bool>("receive_diagnostics",false);
 state_depth_=declare_parameter<int64_t>("state_depth",100);
 diagnostic_pause_s_=declare_parameter<double>("diagnostic_pause_s",4.);
 if (state_depth_!=1 && state_depth_!=100)
  throw std::runtime_error("state_depth must be 1 or 100");
 if (execute_ && (receive_diagnostics_ || state_depth_!=100))
  throw std::runtime_error("receive diagnostics / alternate depth are preview only");
 if (!std::isfinite(diagnostic_pause_s_) || diagnostic_pause_s_<0 || diagnostic_pause_s_>10)
  throw std::runtime_error("diagnostic_pause_s must be 0..10");
	const bool preview_only = declare_parameter<bool>("preview_only", false);
	if (preview_only && execute_)
	{
		throw std::runtime_error("preview_only config cannot execute; no command publisher created");
	}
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
	rclcpp::QoS qos(static_cast<size_t>(state_depth_)); qos.best_effort().durability_volatile();
	// Do not auto-add this group to the executor that owns the control timer.
	state_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
	rclcpp::SubscriptionOptions state_options;
	state_options.callback_group=state_group_;
	sub_=create_subscription<State>("/aima/hal/joint/"+group_+"/state", qos,
	                                [this](State::ConstSharedPtr m){
			state(m);
		}, state_options);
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
	if (receive_diagnostics_) {
  receiver_heartbeat_=create_wall_timer(std::chrono::milliseconds(10),[this]{
    receiver_heartbeat_ns_=ns();
  },state_group_);
  // Permit only the launching parent (and its descendants) to inspect this preview.
  const int rc=prctl(PR_SET_PTRACER,static_cast<unsigned long>(getppid()),0UL,0UL,0UL);
  std::ofstream info(output_/"diagnostic_process.txt");
  info << "pid=" << getpid() << "\nparent_pid=" << getppid()
       << "\nptracer_permission_result=" << rc << "\n";
 }
 state_executor_.add_callback_group(state_group_, get_node_base_interface());
	// Start last so a constructor exception cannot leave a joinable worker behind.
	state_thread_=std::thread([this]{
		receiver_tid_=syscall(SYS_gettid); receiver_phase_=1;
  try { state_executor_.spin(); }
		catch (const std::exception& error) {
			std::lock_guard<std::mutex> lock(state_mutex_);
			received_error_=error.what();
		}
		catch (...) {
			std::lock_guard<std::mutex> lock(state_mutex_);
			received_error_="unknown exception";
		}
        receiver_phase_=3;
	});
}
~Probe()override {
	stop_receiver();
    save_receive_diagnostics("final");
	if (log_)
	{
		log_->close(); std::ofstream f(output_/"result.txt");
		f<<"state_execution=dedicated_executor\n";
        f<<"receive_diagnostics="<<receive_diagnostics_<<"\nstate_depth="<<state_depth_<<"\n";
		f<<"execute="<<execute_<<"\ncommand_messages_published="<<published_commands_<<"\n";
		f<<std::setprecision(17)
		 <<"state_messages_received="<<state_messages_received_
		 <<"\nmax_receive_gap_ms="<<max_receive_gap_ms_
		 <<"\nmax_tick_gap_ms="<<max_tick_gap_ms_
		 <<"\nmax_state_age_ms="<<max_state_age_ms_
		 <<"\nfault_time_steady_ns="<<fault_ns_
		 <<"\nfault_state_receive_steady_ns="<<fault_state_receive_ns_
		 <<"\nfault_state_age_ms="<<fault_state_age_ms_
		 <<"\nfault_tick_gap_ms="<<fault_tick_gap_ms_
		 <<"\nfault_state_messages_received="<<fault_received_count_
		 <<"\nfault_state_sequence="<<fault_state_sequence_<<"\n";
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
