#!/usr/bin/env python3
"""Offline source probes and synthetic transport fixture; never connects to a robot."""
import argparse,ast,copy,importlib,json,sys,time,types
from pathlib import Path
import numpy as np
import mujoco
p=argparse.ArgumentParser();p.add_argument('--repo',required=True,type=Path);p.add_argument('--output',required=True,type=Path);a=p.parse_args()
a.repo=a.repo.resolve();a.output.mkdir(parents=True,exist_ok=False)
sys.path[:0]=[str(a.repo/'deployment/x2'),str(a.repo/'deployment')]
import lmj_deploy as dep
import lmj_aimdk as aim
import deploy_x2 as dx
from aimdk_msgs.msg import JointStateArray,JointState
from sensor_msgs.msg import Imu
from builtin_interfaces.msg import Time
model=mujoco.MjModel.from_xml_path(str(a.repo/'lmj_real/models/x2_ultra_real/x2_ultra_real.xml'))
data=mujoco.MjData(model);mujoco.mj_resetDataKeyframe(model,data,0);mujoco.mj_forward(model,data)
names=[model.joint(j).name for j in range(model.njnt) if model.jnt_type[j]!=mujoco.mjtJoint.mjJNT_FREE]
act_names=[model.joint(int(model.actuator_trnid[j,0])).name for j in range(model.nu)]
q_by={n:float(data.qpos[model.jnt_qposadr[model.joint(n).id]]) for n in names}
class Handle:
    def __init__(self):self.queue=[]
    def __enter__(self):return self
    def __exit__(self,*args):pass
    def take_message(self,*args):return (self.queue.pop(0),None) if self.queue else None
class Pub:
    def __init__(self):self.messages=[]
    def publish(self,m):self.messages.append(copy.deepcopy(m))
class Node:
    def __init__(self):self.handles={};self.pubs={}
    def create_subscription(self,typ,topic,*args):
        h=Handle();self.handles[topic]=h;return types.SimpleNamespace(handle=h)
    def create_publisher(self,typ,topic,*args):
        p=Pub();self.pubs[topic]=p;return p
    def get_clock(self):return types.SimpleNamespace(now=lambda:types.SimpleNamespace(to_msg=lambda:Time(sec=1)))
def inject(node,omit=None):
    for group in aim.BODY_GROUPS:
        msg=JointStateArray();msg.header.sequence=7
        for name in aim.GROUPS[group]:
            if name==omit:continue
            j=JointState();j.name=name;j.position=q_by[name];msg.joints.append(j)
        node.handles[aim.state_topic(group)].queue.append(msg)
    imu=Imu();imu.orientation.w=1.;node.handles[aim.IMU_TOPIC].queue.append(imu)
report={'upstream_commit':'dc9c4d0419d2202c254b4323257759027326197b','robot_connected':False,'mujoco_version':mujoco.__version__}
# Execute the original RobotState/Latest with fake transport handles, not a reimplementation.
n=Node();state=aim.RobotState(n,types.SimpleNamespace(joint_names=names));missing=names[0]
inject(n,omit=missing);state.poll()
assert state.complete and state.error is None
report['missing_joint_not_rejected']={'complete':state.complete,'missing':missing,'cached_value':float(state.q[names.index(missing)]),'expected_fixture_value':q_by[missing]}
n=Node();state=aim.RobotState(n,types.SimpleNamespace(joint_names=names))
inject(n);state.poll();initial_seq=state.sequence;time.sleep(.005);inject(n);state.poll()
assert state.sequence==initial_seq and state.age<.1
report['repeated_sequence_zero_header_marked_fresh']={'sequence':state.sequence,'age_s':state.age,'error':state.error}
# The second call after migration does not poll, since complete remains true.
class OldState:
    complete=True
    polls=0
    def poll(self):self.polls+=1
old=OldState();obj=types.SimpleNamespace(state=old,safety=types.SimpleNamespace(check=lambda s:None))
dx.Controller.wait_for_state(obj)
assert old.polls==0
report['post_migration_wait_does_not_refresh_completed_state']={'poll_calls':old.polls}
# The first ramp target is built from the old cache, before _fault refreshes it.
class Writer:
    def __init__(self):self.targets=[]
    def send(self,q,*args):self.targets.append(np.array(q))
state=types.SimpleNamespace(q=np.ones(1));writer=Writer()
class RampFinished(Exception):pass
def ticks():
    yield 0
    raise RampFinished()
def refresh():state.q[:]=.5;return None
ramp=types.SimpleNamespace(default_ref={'joint_pos':np.zeros(1)},stand_first=None,
    motions=types.SimpleNamespace(frame=lambda *x:{'joint_pos':np.zeros(1)}),motion='fixture',start_frame=0,
    safety=types.SimpleNamespace(lower=np.array([-2.]),upper=np.array([2.])),joint_of_actuator=np.array([0]),
    state=state,ramp_seconds=2.,hold_seconds=0.,dt=.02,_ticks=ticks,_fault=refresh,
    _operator_link=lambda:None,writer=writer,kp=np.array([1.]),kd=np.array([1.]),_show=lambda *x:None)
try:dx.Controller.ramp_and_hold(ramp)
except RampFinished:pass
jump=float(writer.targets[0][0]-.5)
assert jump>.4
report['ramp_cached_start_before_refresh']={'refreshed_q':.5,'first_target':float(writer.targets[0][0]),'first_target_gap_rad':jump,'speed_cap_per_tick_rad':dx.MAX_RAMP_SPEED*.02}
# A lost migration reply is polled, not retried. Constants only are mocked.
import aimdk_msgs.msg as messages
class FakeTime:
    def __init__(self):self.t=0.
    def monotonic(self):return self.t
    def sleep(self,t):self.t+=t
clock=FakeTime();original_time=aim.time
saved={k:getattr(messages,k,None) for k in ['CommonState','SystemStatus']}
messages.CommonState=types.SimpleNamespace(SUCCESS=1);messages.SystemStatus=types.SimpleNamespace(IN_READY=1)
try:
    aim.time=clock
    mode=aim.SystemMode.__new__(aim.SystemMode)
    mode._migrate=types.SimpleNamespace(srv_type=types.SimpleNamespace(Request=lambda:types.SimpleNamespace()))
    statuses=iter([('Business',1),('Develop_MC',2),('Develop_MC',1)])
    mode.get=lambda:next(statuses)
    calls=[]
    def lost(*args,**kwargs):calls.append(1);raise RuntimeError('simulated reply loss')
    mode._call=lost;mode.enter('Develop_MC',timeout=5)
    assert len(calls)==1
    report['migration_reply_loss_single_request_then_poll']=True
finally:
    aim.time=original_time
    for k,v in saved.items():
        if v is None:delattr(messages,k)
        else:setattr(messages,k,v)
# Writer emits all 31 slots; undeclared head is held separately.
n=Node();spec0=types.SimpleNamespace(actuator_joint_names=act_names)
w=aim.CommandWriter(n,spec0);kp=model.actuator_gainprm[:,0];kd=-model.actuator_biasprm[:,2]
w.send(np.array([q_by[n] for n in act_names]),kp,kd)
assert sum(len(p.messages[-1].joints) for p in n.pubs.values())==31
report['writer_covers_31_joint_slots']=True
# Syntax-only audit: no shell script execution or install steps.
files=sorted(a.repo.rglob('*.py'))
for f in files:compile(f.read_text(),str(f),'exec')
report['python_files_syntax_checked']=len(files)
# Build a synthetic zero-actor bundle, NOT a pretrained tracking policy.
tracked=['pelvis','left_hip_roll_link','left_knee_link','left_ankle_roll_link','right_hip_roll_link','right_knee_link','right_ankle_roll_link','torso_link','left_shoulder_roll_link','left_elbow_link','left_wrist_roll_link','right_shoulder_roll_link','right_elbow_link','right_wrist_roll_link']
terms=[];cursor=0
for name,typ,dim in [('tracking_goal','GoalTrajMimicAnchor',190),('last_action','LastAction',29),('joint_pos_rel','G1RealJointPosRel',29),('joint_vel','JointVelArray',29),('projected_gravity','ProjectedGravityVector',3),('base_ang_vel_r','EntryFromFreeJointVel',1),('base_ang_vel_p','EntryFromFreeJointVel',1),('base_ang_vel_y','EntryFromFreeJointVel',1)]:
    terms.append(dict(name=name,type=typ,dim=dim,start=cursor));cursor+=dim
spec=dep.PolicySpec(robot='X2UltraReal',env_name='SYNTHETIC_TRANSPORT_FIXTURE',source_checkpoint='NONE: NO TRAINED POLICY',sim_timestep=.005,n_substeps=4,model_options={},joint_names=names,default_joint_pos=[q_by[n] for n in names],actuator_joint_names=act_names,action_scale=[float(x) for x in .25*model.actuator_forcerange[:,1]/kp],action_offset=[q_by[n] for n in act_names],ctrl_range=[[None,None] for _ in act_names],kp=kp.tolist(),kd=kd.tolist(),effort_limit=model.actuator_forcerange[:,1].tolist(),tracked_body_names=tracked,anchor_body_index=0,end_effector_body_names=['left_ankle_roll_link','right_ankle_roll_link','left_wrist_roll_link','right_wrist_roll_link'],root_joint_name='root',hidden_layers=[],activation='tanh',obs_dim=cursor,action_dim=29,obs_terms=terms,use_anchor_pos=False)
bundle=a.output/'synthetic_bundle';bundle.mkdir();spec.save(bundle)
np.savez(bundle/'policy.npz',w0=np.zeros((cursor,29)),b0=np.zeros(29),obs_mean=np.zeros(cursor),obs_var=np.ones(cursor),log_std=np.zeros(29),obs_norm_count=np.array(1e9))
frames=100;body_names=[model.body(i).name for i in range(1,model.nbody)]
np.savez(bundle/'motions.lmj.npz',frequency=np.array(50.),joint_names=np.array([model.joint(i).name for i in range(model.njnt)]),jnt_type=model.jnt_type,body_names=np.array(body_names),split_points=np.array([0,frames]),metadata=np.array({'clip_names':['synthetic_stand']}),qpos=np.tile(data.qpos,(frames,1)),qvel=np.zeros((frames,model.nv)),xpos=np.tile(data.xpos[1:],(frames,1,1)),xquat=np.tile(data.xquat[1:],(frames,1,1)))
report['synthetic_fixture_created']=str(bundle)
# Compare vendor URDF names/ranges with this model; no model replacement.
urdf=Path('reference/official_20261208/agibot_x2_urdf/X2_URDF-v1.4.0/X2-Ultra.urdf')
import xml.etree.ElementTree as ET
joints={j.attrib['name']:j for j in ET.parse(urdf).getroot().findall('joint')}
diffs=[]
for name in names:
    lim=joints[name].find('limit').attrib;rng=model.jnt_range[model.joint(name).id]
    delta=max(abs(float(lim['lower'])-rng[0]),abs(float(lim['upper'])-rng[1]));diffs.append((name,delta))
report['model_comparison']={'controlled_joint_names_match_v140':all(n in joints for n in names),'controlled_dofs':len(names),'head_not_in_policy':['head_yaw_joint','head_pitch_joint'],'max_range_difference_rad':max(x[1] for x in diffs),'mass_kg':float(model.body_mass.sum())}
(a.output/'source_probes.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report,indent=2))
