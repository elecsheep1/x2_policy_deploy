#!/usr/bin/env python3
"""Offline MuJoCo PD check using official RL Deployment gain semantics. No ROS."""
import argparse,csv,json,hashlib
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import mujoco
import yaml

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--model',required=True,type=Path);p.add_argument('--output',required=True,type=Path)
a=p.parse_args();cfg=yaml.safe_load((Path(__file__).resolve().parents[1]/'config/pd_compare.yaml').read_text())
a.output.mkdir(parents=True,exist_ok=False)
r=ET.parse(a.model).getroot();r.find('compiler').set('meshdir',str((a.model.parent/'meshes').resolve()))
for parent in r.iter():
 for child in list(parent):
  if child.tag=='freejoint' or (child.tag=='joint' and child.get('type')=='free'):parent.remove(child)
# Offline fixed-base, constrained-other-joints test, not a whole-body sim2sim.
for g in r.iter('geom'):g.set('contype','0');g.set('conaffinity','0')
base=mujoco.MjModel.from_xml_string(ET.tostring(r,encoding='unicode'));q=base.qpos0.copy()
for side in ['left','right']:
 for part,value in [('shoulder_pitch',.356),('shoulder_roll',-.032 if side=='left' else .028),('elbow',cfg['baseline_position'])]:
  j=mujoco.mj_name2id(base,mujoco.mjtObj.mjOBJ_JOINT,f'{side}_{part}_joint')
  q[base.jnt_qposadr[j]]=value
j=mujoco.mj_name2id(base,mujoco.mjtObj.mjOBJ_JOINT,cfg['joint']);eq=ET.SubElement(r,'equality')
for i in range(base.njnt):
 if i!=j:
  name=mujoco.mj_id2name(base,mujoco.mjtObj.mjOBJ_JOINT,i)
  ET.SubElement(eq,'joint',joint1=name,polycoef=f'{q[base.jnt_qposadr[i]]} 0 0 0 0')
model=mujoco.MjModel.from_xml_string(ET.tostring(r,encoding='unicode'));adr=model.jnt_qposadr[j];dof=model.jnt_dofadr[j]
def offset(t):
 if not 3<t<14:return 0.
 x=(t-3)/4 if t<7 else 1. if t<=10 else (14-t)/4
 return -cfg['amplitude']*x**3*(10-15*x+6*x*x)
results=[]
for kp in cfg['kp_cases']:
 d=mujoco.MjData(model);d.qpos[:]=q;mujoco.mj_forward(model,d);trace=[]
 for i in range(round(22/model.opt.timestep)):
  t=i*model.opt.timestep;trial=t-3;target=cfg['baseline_position']+offset(trial)
  tau=np.clip(kp*(target-d.qpos[adr])-cfg['kd']*d.qvel[dof],-cfg['effort_limit'],cfg['effort_limit'])
  d.qfrc_applied[:]=0;d.qfrc_applied[dof]=tau;mujoco.mj_step(model,d)
  if not np.isfinite(d.qpos).all():raise RuntimeError('nonfinite simulation')
  if i%20==0:trace.append([trial,target,d.qpos[adr],d.qvel[dof],tau])
 with (a.output/f'kp_{kp:g}.csv').open('w',newline='') as f:
  w=csv.writer(f);w.writerow(['trial_s','target_rad','position_rad','velocity_rad_s','effort_Nm']);w.writerows(trace)
 results.append({'kp':kp,'kd':cfg['kd'],'final_position_rad':trace[-1][2],'final_error_rad':trace[-1][1]-trace[-1][2]})
(a.output/'report.json').write_text(json.dumps({'reference_chain':'X2 RL Deployment','hardware_commands_sent':0,'model_sha256':hashlib.sha256(a.model.read_bytes()).hexdigest(),'assumptions':['fixed base, other joints constrained','official model friction/inertias uncalibrated','no gravity feedforward','3Nm software effort cap, not a validated hardware limit','not validation of ROS transport, handover, process-death protection or real-robot gains'],'results':results},indent=2)+'\n')
print(json.dumps(results,indent=2))
