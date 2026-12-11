#!/usr/bin/env python3
"""Localhost-only MuJoCo -> controller -> supervisor -> MuJoCo closed-loop check."""
import os
os.environ['ROS_DOMAIN_ID']='219';os.environ['ROS_LOCALHOST_ONLY']='1'
import argparse,csv,json,time,subprocess,hashlib
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import mujoco,rclpy
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from aimdk_msgs.msg import JointStateArray,JointState,JointCommandArray
p=argparse.ArgumentParser(description=__doc__);p.add_argument('--model',required=True,type=Path);p.add_argument('--binary',required=True,type=Path);p.add_argument('--output',required=True,type=Path);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
r=ET.parse(a.model).getroot();r.find('compiler').set('meshdir',str((a.model.parent/'meshes').resolve()))
for parent in r.iter():
 for child in list(parent):
  if child.tag=='freejoint' or (child.tag=='joint' and child.get('type')=='free'):parent.remove(child)
for g in r.iter('geom'):g.set('contype','0');g.set('conaffinity','0')
base=mujoco.MjModel.from_xml_string(ET.tostring(r,encoding='unicode'));birth=base.qpos0.copy()
names=[f'{s}_{p}_joint' for s in ['left','right'] for p in ['shoulder_pitch','shoulder_roll','shoulder_yaw','elbow','wrist_yaw','wrist_pitch','wrist_roll']]
ids=[mujoco.mj_name2id(base,mujoco.mjtObj.mjOBJ_JOINT,n) for n in names]
assert min(ids)>=0
for i,v in zip(ids,[.356,-.032,0,-1.2,0,0,0,.356,.028,0,-1.2,0,0,0]):birth[base.jnt_qposadr[i]]=v
el=ids[3];eq=ET.SubElement(r,'equality')
for i in range(base.njnt):
 if i!=el:ET.SubElement(eq,'joint',joint1=mujoco.mj_id2name(base,mujoco.mjtObj.mjOBJ_JOINT,i),polycoef=f'{birth[base.jnt_qposadr[i]]} 0 0 0 0')
model=mujoco.MjModel.from_xml_string(ET.tostring(r,encoding='unicode'));dt=model.opt.timestep
qad=[model.jnt_qposadr[i] for i in ids];vad=[model.jnt_dofadr[i] for i in ids]
rclpy.init();node=rclpy.create_node('mujoco_pd_lab_bridge');qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)
pub=node.create_publisher(JointStateArray,'/x2_pd_lab/arm/state',qos);latest=[None];received=[0.];history=[]
def cb(msg):
 assert len(msg.joints)==14 and [j.name for j in msg.joints]==names
 latest[0]=msg;received[0]=time.monotonic();history.append((received[0],all(j.stiffness==0 and j.damping==2 for j in msg.joints)))
node.create_subscription(JointCommandArray,'/x2_pd_lab/arm/command',cb,qos)
results=[]
def run_case(kp,fault=None):
 latest[0]=None;history.clear();d=mujoco.MjData(model);d.qpos[:]=birth;mujoco.mj_forward(model,d)
 processes=[];logs=[];rows=[];tau=np.zeros(14);first=None;fault_at=None;last_pub=0.;last_log=0.;seq=0;peak_displacement=0.;finished=False
 case=f'kp{kp}'+('_'+fault if fault else '')
 try:
  for role in ['supervisor','controller']:
   f=(a.output/f'{case}_{role}.log').open('w');logs.append(f)
   cmd=[str(a.binary.resolve()),'--ros-args','-p',f'supervisor:={str(role=="supervisor").lower()}','-p',f'elbow_kp:={kp}.0','-r',f'__node:=pd_{role}']
   processes.append(subprocess.Popen(cmd,stdout=f,stderr=subprocess.STDOUT))
  start=time.monotonic();next_step=start
  while time.monotonic()-start<30:
   now=time.monotonic();rclpy.spin_once(node,timeout_sec=0)
   if latest[0] is not None and first is None:first=now;next_step=now
   elapsed=0. if first is None else now-first
   if fault and first and elapsed>=2 and fault_at is None:
    fault_at=now
    if fault=='controller_kill':processes[1].kill();processes[1].wait(timeout=3)
   paused=fault=='state_outage' and fault_at is not None
   if now-last_pub>=.002 and not paused:
    m=JointStateArray();m.header.stamp=node.get_clock().now().to_msg();m.header.sequence=seq;seq+=1
    for k,n in enumerate(names):
     j=JointState();j.name=n;j.position=float(d.qpos[qad[k]]);j.velocity=float(d.qvel[vad[k]]);j.effort=float(tau[k]);m.joints.append(j)
    pub.publish(m);last_pub=now
   if first:
    if now-received[0]>.2:raise RuntimeError('supervisor output missing over 200ms; bridge stopped')
    for _ in range(20):
     if next_step>now:break
     tau=np.array([j.stiffness*(j.position-d.qpos[qad[k]])+j.damping*(j.velocity-d.qvel[vad[k]])+j.effort for k,j in enumerate(latest[0].joints)])
     tau=np.clip(tau,-3.,3.);d.qfrc_applied[:]=0
     for k in range(14):d.qfrc_applied[vad[k]]=tau[k]
     mujoco.mj_step(model,d);next_step+=dt
    if not np.isfinite(d.qpos).all():raise RuntimeError('nonfinite physics')
    peak_displacement=max(peak_displacement,abs(float(d.qpos[qad[3]])-birth[qad[3]]))
    if now-last_log>=.02:
     c=latest[0].joints[3];rows.append([elapsed,float(d.time),c.position,float(d.qpos[qad[3]]),float(d.qvel[vad[3]]),c.stiffness,c.damping,float(tau[3]),now-received[0]]);last_log=now
    if fault_at:
     fallbacks=[t for t,yes in history if t>=fault_at and yes]
     if fallbacks and now-fault_at>.5:
      assert history[-1][1]
      finished=True;results.append({'case':case,'fallback_delay_s':fallbacks[0]-fault_at,'latched_damping':True,'rows':len(rows)});break
    elif elapsed>=20:
     if any(yes for _,yes in history):raise RuntimeError('unexpected latched fault; see supervisor log')
     assert any(abs(x[2]-birth[qad[3]])>.019 for x in rows),'trajectory not observed'
     finished=True;results.append({'case':case,'rows':len(rows),'final_target_rad':rows[-1][2],'final_position_rad':rows[-1][3],'final_error_rad':rows[-1][2]-rows[-1][3],'max_position_excursion_rad':peak_displacement,'sim_time_s':float(d.time),'wall_elapsed_s':elapsed});break
   time.sleep(.0002)
  if not finished:raise RuntimeError('closed loop case timed out')
 finally:
  for proc in processes:
   if proc.poll() is None:proc.terminate();proc.wait(timeout=5)
  for f in logs:f.close()
  with (a.output/f'{case}.csv').open('w',newline='') as f:
   w=csv.writer(f);w.writerow(['wall_elapsed_s','sim_time_s','target_rad','position_rad','velocity_rad_s','kp','kd','applied_effort_Nm','command_receive_age_s']);w.writerows(rows)
 # Drain old DDS output before resetting the next independent plant.
 end=time.monotonic()+.3
 while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.01)
try:
 for kp in [40,45]:run_case(kp)
 for fault in ['controller_kill','state_outage']:run_case(40,fault)
 assert not node.get_publishers_info_by_topic('/aima/hal/joint/arm/command')
 print(json.dumps(results,indent=2))
finally:
 node.destroy_node();rclpy.shutdown()
 (a.output/'report.json').write_text(json.dumps({'reference_chain':'X2 RL Deployment','hardware_commands_sent':0,'model_sha256':hashlib.sha256(a.model.read_bytes()).hexdigest(),'results':results,'assumptions':['fixed base, all non-elbow joints constrained, collisions disabled','model friction/inertias not identified on hardware','3Nm bridge torque cap is simulation-only','wall-clock controller and real-time-paced physics; no hardware handover validation']},indent=2)+'\n')
