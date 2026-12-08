"""Python bindings for the same C++ observation/mode/target core intended for deployment."""
import ctypes as ct,subprocess,hashlib
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parent
CONFIG_KEYS=('enter_height','enter_tilt_deg','enter_speed','enter_spin','enter_duration_s','severe_exit_height','severe_exit_tilt_deg','balance_enter_height','balance_enter_tilt_deg','balance_enter_speed','balance_enter_spin','balance_enter_duration_s','balance_return_height','balance_return_tilt_deg','balance_return_speed','balance_return_spin','balance_return_duration_s')
class Core:
 def __init__(self,protocol,lower,upper,build_dir):
  sources=[ROOT/'bridge.cpp',ROOT/'include/controller.hpp',ROOT.parent/'policy_contract/include/observation.hpp'];digest=hashlib.sha256(b''.join(p.read_bytes() for p in sources)).hexdigest()[:16];build_dir=Path(build_dir);build_dir.mkdir(parents=True,exist_ok=True);so=build_dir/f'core_{digest}.so'
  if not so.exists():subprocess.run(['g++','-O2','-std=c++17','-shared','-fPIC','-I',str(ROOT/'include'),'-I',str(ROOT.parent/'policy_contract/include'),str(ROOT/'bridge.cpp'),'-o',str(so)],check=True)
  self.lib=ct.CDLL(str(so));f=ct.POINTER(ct.c_float);p=ct.c_void_p
  self.lib.xc_error.restype=ct.c_char_p;self.lib.xc_create.argtypes=[f]*7+[ct.c_float]*2;self.lib.xc_create.restype=p
  self.lib.xc_reset.argtypes=[p,f];self.lib.xc_update.argtypes=[p,f];self.lib.xc_observe.argtypes=[p,f,f,f,f,ct.c_int64,f];self.lib.xc_action.argtypes=[p,f,ct.c_float,ct.c_float,f];self.lib.xc_state.argtypes=[p,f];self.lib.xc_state.restype=None;self.lib.xc_destroy.argtypes=[p];self.lib.xc_destroy.restype=None
  def ptr(a):return a.ctypes.data_as(f)
  self.ptr=ptr;self.protocol=protocol;s=protocol['success_cfg']
  if s['maximum_knee_angle'] is not None:raise ValueError('Knee success gate not implemented in this contract')
  arrays=[np.asarray(v,dtype=np.float32) for v in [protocol['default_joint_pos'],protocol['default_joint_vel'],protocol['velocity_limit'],lower,upper,[protocol['goal_cfg'][k] for k in CONFIG_KEYS],[s['minimum_height'],s['maximum_tilt'],s['maximum_torso_tilt'],s['maximum_linear_speed'],s['maximum_angular_speed'],s['hold_time'],s['force_threshold']]]]
  self.p=self.lib.xc_create(*(ptr(v) for v in arrays),protocol['policy_dt_s'],protocol['clip_actions'] or 0.)
  if not self.p:raise RuntimeError(self.lib.xc_error().decode())
  self.source_sha256=digest
 def check(self,result):
  if result:raise RuntimeError(self.lib.xc_error().decode())
 def array(self,x,n):
  a=np.ascontiguousarray(x,dtype=np.float32)
  if a.shape!=(n,) or not np.isfinite(a).all():raise ValueError(f'expected finite [{n}]')
  return a
 def reset(self,q):self.check(self.lib.xc_reset(self.p,self.ptr(self.array(q,29))))
 def update(self,h,ru,tu,speed,spin,feet,success_speed=None):self.check(self.lib.xc_update(self.p,self.ptr(self.array([h,ru,tu,speed,spin,feet,speed if success_speed is None else success_speed],7))))
 def observe(self,w,g,q,dq,t):
  arrays=[self.array(x,n) for x,n in zip([w,g,q,dq],[3,3,29,29])];out=np.zeros(471,dtype=np.float32);self.check(self.lib.xc_observe(self.p,*(self.ptr(a) for a in arrays),int(round(t*1e9)),self.ptr(out)));return out
 def action(self,a):
  out=np.zeros(29,dtype=np.float32);self.check(self.lib.xc_action(self.p,self.ptr(self.array(a,29)),self.protocol['action_scale'],self.protocol['target_velocity_fraction'],self.ptr(out)));return out
 def state(self):
  out=np.zeros(7,dtype=np.float32);self.lib.xc_state(self.p,self.ptr(out));return out
 def close(self):
  if getattr(self,'p',None):self.lib.xc_destroy(self.p);self.p=None
