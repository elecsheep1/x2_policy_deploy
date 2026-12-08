#include "controller.hpp"
#include <string>
#include <algorithm>
using x2_policy::Controller;
static thread_local std::string error;
template<size_t N>std::array<float,N> arr(const float*p){std::array<float,N>a;std::copy(p,p+N,a.begin());return a;}
extern "C" {
const char* xc_error(){return error.c_str();}
void* xc_create(const float*q0,const float*dq0,const float*v,const float*lo,const float*hi,const float*cfg,const float*success,float dt,float clip){try{return new Controller(arr<29>(q0),arr<29>(dq0),arr<29>(v),arr<29>(lo),arr<29>(hi),arr<17>(cfg),arr<7>(success),dt,clip);}catch(const std::exception&e){error=e.what();return nullptr;}}
int xc_reset(void*p,const float*q){try{static_cast<Controller*>(p)->reset(arr<29>(q));return 0;}catch(const std::exception&e){error=e.what();return -1;}}
int xc_update(void*p,const float*g){try{static_cast<Controller*>(p)->update({g[0],g[1],g[2],g[3],g[4],g[5]!=0,g[6]});return 0;}catch(const std::exception&e){error=e.what();return -1;}}
int xc_observe(void*p,const float*w,const float*g,const float*q,const float*dq,int64_t t,float*out){try{auto x=static_cast<Controller*>(p)->observe(arr<3>(w),arr<3>(g),arr<29>(q),arr<29>(dq),t);std::copy(x.begin(),x.end(),out);return 0;}catch(const std::exception&e){error=e.what();return -1;}}
int xc_action(void*p,const float*a,float scale,float fraction,float*out){try{auto x=static_cast<Controller*>(p)->action(arr<29>(a),scale,fraction);std::copy(x.begin(),x.end(),out);return 0;}catch(const std::exception&e){error=e.what();return -1;}}
void xc_state(void*p,float*out){auto x=static_cast<Controller*>(p)->state();std::copy(x.begin(),x.end(),out);}
void xc_destroy(void*p){delete static_cast<Controller*>(p);}
}
