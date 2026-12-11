#pragma once
#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <fstream>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <cstdint>
namespace x2_sysid {
constexpr double pi = 3.14159265358979323846;
inline double smooth(double x) { x=std::clamp(x,0.,1.); return x*x*x*(10.+x*(-15.+6.*x)); }
inline double dsmooth(double x) { if(x<=0.||x>=1.)return 0.; return 30.*x*x*(1.-x)*(1.-x); }
struct Sample { double offset, velocity; bool complete; };
// Sine with quintic amplitude envelope. The target returns to its initial pose.
inline Sample trajectory(double t,double amplitude,double frequency,double ramp,double test) {
 if(!(ramp>0&&test>0&&frequency>0))throw std::invalid_argument("positive trajectory times/frequency required");
 const double duration=2*ramp+test;
 if(t<=0||t>=duration)return {0,0,t>=duration};
 double env=1.,denv=0.;
 if(t<ramp){env=smooth(t/ramp);denv=dsmooth(t/ramp)/ramp;}
 else if(t>ramp+test){const double x=(duration-t)/ramp;env=smooth(x);denv=-dsmooth(x)/ramp;}
 const double phase=2*pi*frequency*t;
 return {amplitude*env*std::sin(phase),amplitude*(denv*std::sin(phase)+env*2*pi*frequency*std::cos(phase)),false};
}
// Bounded nonblocking producer, disk writer in a separate thread.
// Overflow is a fatal acquisition error: caller must stop excitation.
class AsyncLog {
 std::ofstream out_;std::thread thread_;std::mutex mutex_;std::condition_variable cv_;
 std::deque<std::string> queue_;bool closing_=false,failed_=false;std::string error_;
 void run(){for(;;){std::string row;{std::unique_lock<std::mutex> l(mutex_);cv_.wait(l,[&]{return closing_||!queue_.empty();});if(queue_.empty()&&closing_)break;row=std::move(queue_.front());queue_.pop_front();}
 try{out_<<row;}catch(const std::exception&e){std::lock_guard<std::mutex> l(mutex_);failed_=true;error_=e.what();}}
 try{out_.flush();out_.close();}catch(const std::exception&e){std::lock_guard<std::mutex> l(mutex_);failed_=true;error_=e.what();}}
 public:
 explicit AsyncLog(const std::string& path,const std::string& header){out_.exceptions(std::ios::badbit|std::ios::failbit);out_.open(path);out_<<header;thread_=std::thread([this]{run();});}
 ~AsyncLog(){close();}
 bool push(std::string row){std::lock_guard<std::mutex> l(mutex_);if(closing_||failed_)return false;if(queue_.size()>=10000){failed_=true;error_="queue overflow";return false;}queue_.push_back(std::move(row));cv_.notify_one();return true;}
 bool failed(){std::lock_guard<std::mutex> l(mutex_);return failed_;}
 std::string error(){std::lock_guard<std::mutex> l(mutex_);return error_;}
 void close(){{std::lock_guard<std::mutex> l(mutex_);closing_=true;}cv_.notify_one();if(thread_.joinable())thread_.join();}
};
}
