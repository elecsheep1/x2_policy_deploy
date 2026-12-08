"""Reference implementation: RAW 471 actor observations, not normalized inputs."""
import numpy as np
TERM_DIMS=(3,3,29,29,29)
OFFSETS=(0,15,30,175,320,465,471)

def vector(x,n,name):
    a=np.asarray(x,dtype=np.float32)
    if a.shape!=(n,) or not np.isfinite(a).all():raise ValueError(f'{name}: expected finite [{n}]')
    return a.copy()

def projected_gravity_xyzw(root_to_world):
    q=vector(root_to_world,4,'root_to_world_xyzw');norm=float(np.linalg.norm(q))
    if abs(norm-1.)>.01:raise ValueError('quaternion norm outside tolerance')
    q=q/norm;v=np.array([0.,0.,-1.],dtype=np.float32);xyz=-q[:3];t=2*np.cross(xyz,v)
    return v+q[3]*t+np.cross(xyz,t)

class ObservationBuilder:
    def __init__(self,q_default,dq_default):
        self.q_default=vector(q_default,29,'q_default');self.dq_default=vector(dq_default,29,'dq_default');self.reset()
    def reset(self):self.history=None;self.previous_action=np.zeros(29,dtype=np.float32);self.last_timestamp=None
    def commit_action(self,raw_action):self.previous_action=vector(raw_action,29,'raw_action')
    def build(self,angular_velocity_b,gravity_b,joint_position,joint_velocity,mode,enter_s,exit_s,succeeded,goal_cfg,timestamp_s):
        if not isinstance(mode,(int,np.integer)) or isinstance(mode,(bool,np.bool_)) or mode not in (0,1,2):raise ValueError('mode must be integer 0/1/2')
        if not isinstance(succeeded,(bool,np.bool_)):raise ValueError('succeeded must be boolean')
        if not np.isfinite([enter_s,exit_s,timestamp_s]).all() or min(enter_s,exit_s)<0:raise ValueError('invalid timers/timestamp')
        if self.last_timestamp is not None and timestamp_s<=self.last_timestamp:raise ValueError('append once per increasing policy timestamp')
        enter_duration=goal_cfg['balance_return_duration_s'] if mode==2 else goal_cfg['enter_duration_s'];exit_duration=goal_cfg['balance_enter_duration_s']
        if not np.isfinite([enter_duration,exit_duration]).all() or min(enter_duration,exit_duration)<=0:raise ValueError('positive goal duration required')
        terms=[vector(angular_velocity_b,3,'angular_velocity_b'),vector(gravity_b,3,'gravity_b'),vector(joint_position,29,'q')-self.q_default,vector(joint_velocity,29,'dq')-self.dq_default,self.previous_action.copy()]
        if self.history is None:self.history=[np.repeat(t[None,:],5,axis=0) for t in terms]
        else:
            for h,t in zip(self.history,terms):h[:-1]=h[1:].copy();h[-1]=t
        goal=np.zeros(6,dtype=np.float32);goal[mode]=1.;goal[3]=np.clip(enter_s/enter_duration,0,1);goal[4]=np.clip(exit_s/exit_duration,0,1);goal[5]=float(succeeded)
        self.last_timestamp=float(timestamp_s)
        return np.concatenate([h.reshape(-1) for h in self.history]+[goal]).astype(np.float32)
