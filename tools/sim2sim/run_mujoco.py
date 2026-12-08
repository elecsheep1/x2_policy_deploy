#!/usr/bin/env python3
"""Offline MuJoCo + ONNX + deployment C++ core; never creates ROS publishers."""
import argparse,collections,hashlib,json,math,sys,time,xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import mujoco
import onnxruntime as ort
from bridge import Core

def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()

def model_scene(xml,filters,output):
    xml=xml.resolve();tree=ET.parse(xml);root=tree.getroot();compiler=root.find('compiler')
    compiler.set('meshdir',str((xml.parent/compiler.get('meshdir','.')).resolve()))
    opt=root.find('option')
    if opt is None:opt=ET.SubElement(root,'option')
    opt.set('timestep','0.002');opt.set('integrator','implicitfast');opt.set('gravity','0 0 -9.81')
    asset=root.find('asset');ET.SubElement(asset,'texture',name='deployment_grid',type='2d',builtin='checker',width='512',height='512',rgb1='.18 .18 .18',rgb2='.28 .28 .28');ET.SubElement(asset,'material',name='deployment_floor',texture='deployment_grid',texrepeat='100 100',reflectance='0')
    world=root.find('worldbody');ET.SubElement(world,'geom',name='ground',type='plane',size='50 50 .1',material='deployment_floor',friction='.8 .005 .0001',condim='3')
    ET.SubElement(world,'light',pos='0 0 5',dir='0 0 -1',diffuse='.8 .8 .8')
    contact=root.find('contact')
    if contact is None:contact=ET.SubElement(root,'contact')
    existing={frozenset([e.attrib['body1'],e.attrib['body2']]) for e in contact.findall('exclude')}
    for pair in json.loads(filters.read_text())['pairs']:
        key=frozenset([pair['body_a'],pair['body_b']])
        if key not in existing:ET.SubElement(contact,'exclude',body1=pair['body_a'],body2=pair['body_b']);existing.add(key)
    scene=output/'scene.xml';tree.write(scene);return mujoco.MjModel.from_xml_path(str(scene.resolve())),scene

class Robot:
    def __init__(self,model,protocol):
        self.m=model;self.d=mujoco.MjData(model);self.p=protocol
        self.ids=np.array([model.joint(n).id for n in protocol['policy_joint_names']]);self.qadr=model.jnt_qposadr[self.ids];self.dadr=model.jnt_dofadr[self.ids]
        self.root=model.body('pelvis').id;self.torso=model.body('torso_link').id;self.free=model.joint('root').id;self.root_q=int(model.jnt_qposadr[self.free]);self.root_v=int(model.jnt_dofadr[self.free]);self.ground=model.geom('ground').id
        self.feet=[model.body(side+'_ankle_roll_link').id for side in ('left','right')];self.forces=collections.deque(maxlen=3);self.kp=np.array(protocol['kp']);self.kd=np.array(protocol['kd']);self.limit=np.array(protocol['effort_limit'])
        self.passive=[]
        for j in protocol['passive_joints']:
            jid=model.joint(j['name']).id;self.passive.append((int(model.jnt_qposadr[jid]),int(model.jnt_dofadr[jid]),j))
        self.jacp=np.zeros((3,model.nv));self.jacr=np.zeros((3,model.nv))
        if model.nu:raise ValueError('Expected torque-free source MJCF, not a legacy actuated model')
        self.lower=model.jnt_range[self.ids,0].copy();self.upper=model.jnt_range[self.ids,1].copy()
        if not np.allclose(self.lower,protocol['hard_lower_urdf'],atol=1e-4) or not np.allclose(self.upper,protocol['hard_upper_urdf'],atol=1e-4):raise ValueError('MJCF joint limits disagree with exported URDF')
    def initialize(self,motion,frame):
        mujoco.mj_resetData(self.m,self.d);self.d.qpos[self.qadr]=self.p['default_joint_pos']
        for q,v,j in self.passive:self.d.qpos[q]=j['default_pos']
        self.d.qpos[self.root_q:self.root_q+3]=[0,0,self.p['tracking_cfg']['target_root_height']]
        self.d.qpos[self.root_q+3:self.root_q+7]=[1,0,0,0]
        if motion:
            data=np.load(motion,allow_pickle=False)
            if not 0<=frame<len(data['joint_pos']):raise ValueError('motion frame out of range')
            names=[str(n) for n in data['joint_names']]
            for i,name in enumerate(names):
                jid=self.m.joint(name).id;self.d.qpos[self.m.jnt_qposadr[jid]]=data['joint_pos'][frame,i]
            self.d.qpos[self.root_q:self.root_q+3]=data['root_pos_w'][frame]+[0,0,.01]
            q=data['root_quat_xyzw'][frame];self.d.qpos[self.root_q+3:self.root_q+7]=q[[3,0,1,2]]
        # First-frame validation uses zero velocity, matching first-frame births.
        mujoco.mj_forward(self.m,self.d);self.forces.clear()
    def contacts(self):
        vectors=np.zeros((2,3));force=np.zeros(6)
        for i in range(self.d.ncon):
            c=self.d.contact[i]
            if self.ground not in (c.geom1,c.geom2):continue
            other=c.geom2 if c.geom1==self.ground else c.geom1;body=int(self.m.geom_bodyid[other])
            if body in self.feet:
                mujoco.mj_contactForce(self.m,self.d,i,force);vectors[self.feet.index(body)]+=c.frame.reshape(3,3).T@force[:3]
        self.forces.append(np.linalg.norm(vectors,axis=1))
    def read(self):
        mujoco.mj_jacBody(self.m,self.d,self.jacp,self.jacr,self.root);v=self.jacp@self.d.qvel;w=self.jacr@self.d.qvel;rotation=self.d.xmat[self.root].reshape(3,3);up=float(rotation[2,2]);tu=float(self.d.xmat[self.torso].reshape(3,3)[2,2]);feet=np.max(self.forces,axis=0) if self.forces else np.zeros(2)
        return dict(q=self.d.qpos[self.qadr].copy(),dq=self.d.qvel[self.dadr].copy(),omega=(rotation.T@w).astype('float32'),gravity=(rotation.T@np.array([0,0,-1])).astype('float32'),height=float(self.d.xpos[self.root,2]),root_up=up,torso_up=tu,success_speed=float(np.linalg.norm(v+np.cross(w,self.d.xipos[self.root]-self.d.xpos[self.root]))),speed=float(np.linalg.norm(v)),spin=float(np.linalg.norm(w)),feet=feet)
    def step(self,target):
        torque=np.clip(self.kp*(target-self.d.qpos[self.qadr])-self.kd*self.d.qvel[self.dadr],-self.limit,self.limit);self.d.qfrc_applied[:]=0;self.d.qfrc_applied[self.dadr]=torque
        for q,v,j in self.passive:self.d.qfrc_applied[v]=np.clip(j['kp']*(j['default_pos']-self.d.qpos[q])-j['kd']*self.d.qvel[v],-j['effort_limit'],j['effort_limit'])
        mujoco.mj_step(self.m,self.d);self.contacts();return torque

def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--artifact',type=Path,required=True);p.add_argument('--model',type=Path,required=True);p.add_argument('--filters',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--motion',type=Path);p.add_argument('--frame',type=int,default=0);p.add_argument('--duration',type=float,default=3.);p.add_argument('--viewer',action='store_true');p.add_argument('--push-time',type=float);p.add_argument('--push-dvx',type=float,default=.15);a=p.parse_args()
    if a.output.exists():p.error('output exists')
    if not math.isfinite(a.duration) or a.duration<=0:p.error('duration must be positive finite')
    a.output.mkdir(parents=True);proto=json.loads((a.artifact/'protocol.json').read_text());assert sha(a.artifact/'policy.onnx')==proto['onnx_sha256']
    model,scene=model_scene(a.model,a.filters,a.output);robot=Robot(model,proto);robot.initialize(a.motion,a.frame);dt=proto['policy_dt_s'];substeps=round(dt/model.opt.timestep);assert abs(substeps*model.opt.timestep-dt)<1e-9
    core=Core(proto,robot.lower,robot.upper,a.output/'build');core.reset(robot.d.qpos[robot.qadr]);options=ort.SessionOptions();options.intra_op_num_threads=1;session=ort.InferenceSession(str(a.artifact/'policy.onnx'),sess_options=options,providers=['CPUExecutionProvider']);assert session.get_inputs()[0].shape==[1,471]
    trace={k:[] for k in ('obs','actions','target','q','dq','mode','succeeded','hold_s','height','root_tilt_deg','torso_tilt_deg','speed','success_speed','spin','feet_force','time_s','torque_peak')};events=[];complete=False;error=None;viewer=None;push_done=False
    if a.viewer:
        from mujoco import viewer as mjviewer
        viewer=mjviewer.launch_passive(model,robot.d);viewer.cam.lookat[:]=[robot.d.xpos[robot.root,0],robot.d.xpos[robot.root,1],.5];viewer.cam.distance=2.5;viewer.cam.azimuth=135;viewer.cam.elevation=-18;viewer.opt.geomgroup[3]=0
    start=time.monotonic();lastmode=0
    try:
        for i in range(math.ceil(a.duration/dt)):
            if viewer and not viewer.is_running():break
            state=robot.read();clock=i*dt;obs=core.observe(state['omega'],state['gravity'],state['q'],state['dq'],clock);action=session.run(['actions'],{'obs':obs[None]})[0][0];target=core.action(action);mode,_,_,succeeded,hold,_,_=core.state()
            if int(mode)!=lastmode:events.append(dict(time_s=clock,old=lastmode,new=int(mode)));lastmode=int(mode)
            values=dict(obs=obs.copy(),actions=action.copy(),target=target.copy(),q=state['q'],dq=state['dq'],mode=int(mode),succeeded=bool(succeeded),hold_s=float(hold),height=state['height'],root_tilt_deg=float(np.degrees(np.arccos(np.clip(state['root_up'],-1,1)))),torso_tilt_deg=float(np.degrees(np.arccos(np.clip(state['torso_up'],-1,1)))),speed=state['speed'],success_speed=state['success_speed'],spin=state['spin'],feet_force=state['feet'],time_s=clock)
            peak=0.
            for _ in range(substeps):
                if a.push_time is not None and not push_done and robot.d.time>=a.push_time:robot.d.qvel[robot.root_v]+=a.push_dvx;push_done=True
                peak=max(peak,float(np.abs(robot.step(target)).max()))
                if not np.isfinite(robot.d.qpos).all() or not np.isfinite(robot.d.qvel).all() or np.max(np.abs(robot.d.qvel))>1000:raise RuntimeError('MuJoCo invalid or divergent state')
            values['torque_peak']=peak
            for k,v in values.items():trace[k].append(v)
            s=robot.read();core.update(s['height'],s['root_up'],s['torso_up'],s['speed'],s['spin'],bool((s['feet']>proto['success_cfg']['force_threshold']).all()),s['success_speed'])
            if viewer:
                viewer.sync();remaining=start+(i+1)*dt-time.monotonic()
                if remaining>0:time.sleep(min(remaining,dt))
        complete=len(trace['obs'])==math.ceil(a.duration/dt)
    except Exception as exc:error=repr(exc);raise
    finally:
        if viewer:viewer.close()
        arrays={k:np.asarray(v) for k,v in trace.items()};np.savez_compressed(a.output/'trace.npz',**arrays);final=core.state();summary=dict(complete=complete,error=error,steps=len(trace['obs']),duration_s=len(trace['obs'])*dt,ever_succeeded=bool(final[3]),final_hold_s=float(final[4]),max_hold_s=float(final[5]),mode_frames={str(m):int(sum(x==m for x in trace['mode'])) for m in range(3)},events=events,artifact_sha256=proto['onnx_sha256'],source_model_sha256=sha(a.model),scene_sha256=sha(scene),filters_sha256=sha(a.filters),cpp_core_hash=core.source_sha256,motion=str(a.motion),birth_velocity='zero',auxiliary_force_n=0,artificial_delay_steps=0,push_applied=push_done,mujoco_version=mujoco.__version__,limitations=['Uses MuJoCo truth for state estimation; not real IMU/contact estimation','Explicit torque-limited PD in MuJoCo differs from PhysX implicit PD','Nominal material/gains; training domain randomization and early termination not reproduced','Short intermediate-checkpoint rollout validates plumbing, not recovery performance']);(a.output/'report.json').write_text(json.dumps(summary,indent=2)+'\n');core.close();print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
