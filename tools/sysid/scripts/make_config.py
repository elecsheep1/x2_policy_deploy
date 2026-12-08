#!/usr/bin/env python3
"""Generate a PREVIEW config from observed joint names and v140 simulation candidates."""
import argparse,ast,csv,re,xml.etree.ElementTree as ET
from pathlib import Path
import yaml
p=argparse.ArgumentParser(description=__doc__);p.add_argument('--states',required=True,type=Path);p.add_argument('--group',choices=['arm','leg','waist'],required=True);p.add_argument('--joint',required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--asset-cfg',required=True,type=Path);p.add_argument('--urdf',required=True,type=Path);a=p.parse_args()
if a.output.exists():raise SystemExit('output exists')
with (a.states/(a.group+'.csv')).open() as f:rows=list(csv.DictReader(f))
if not rows:raise SystemExit('empty state capture')
latest=max(int(r['receive_steady_ns']) for r in rows);snapshot=sorted([r for r in rows if int(r['receive_steady_ns'])==latest],key=lambda r:int(r['joint_index']));names=[r['joint_name'] for r in snapshot]
if len(names)!={'arm':14,'leg':12,'waist':3}[a.group] or a.joint not in names or len(set(names))!=len(names):raise SystemExit('bad group names/count/selected joint')
tree=ast.parse(a.asset_cfg.read_text());act=next(k.value for n in ast.walk(tree) if isinstance(n,ast.Call) and getattr(n.func,'id','')=='ArticulationCfg' for k in n.keywords if k.arg=='actuators')
actuators=[{k.arg:ast.literal_eval(k.value) for k in v.keywords if k.arg in ('joint_names_expr','stiffness','damping')} for v in act.values]
urdf={j.attrib['name']:j for j in ET.parse(a.urdf).getroot().findall('joint')}
params=dict(group=a.group,joint=a.joint,execute=False,supported_and_reviewed=False,gains_and_limits_reviewed=False,output='CHANGE_TO_NEW_ABSOLUTE_OUTPUT_DIRECTORY',analytic_velocity_target=False,command_hz=500.0,amplitude=.02,frequency=.25,ramp_s=2.,test_s=12.,warmup_s=2.,state_timeout_s=.1,tracking_error_max=.1,joint_names=names,kp=[],kd=[],lower=[],upper=[],velocity_max=[],effort_max=[],fault_damping=[])
for name in names:
 key=name if name in urdf else name+'_joint'
 if key not in urdf:raise SystemExit('No URDF mapping: '+name)
 matches=[g for g in actuators if any(re.fullmatch(expr,key) for expr in g['joint_names_expr'])]
 if len(matches)!=1:raise SystemExit('ambiguous actuator '+key)
 g=matches[0];limit=urdf[key].find('limit');kp=float(g['stiffness']);kd=float(g['damping'])
 params['kp'].append(kp);params['kd'].append(kd);params['fault_damping'].append(kd)
 params['lower'].append(float(limit.attrib['lower'])+.05);params['upper'].append(float(limit.attrib['upper'])-.05)
 params['velocity_max'].append(min(.5,float(limit.attrib['velocity'])*.1));params['effort_max'].append(min(20.,float(limit.attrib['effort'])*.25))
a.output.parent.mkdir(parents=True,exist_ok=True);a.output.write_text('# CANDIDATE ONLY. Simulation gains and URDF-derived bounds are NOT hardware-approved.\n'+yaml.safe_dump({'x2_sysid_joint_probe':{'ros__parameters':params}},sort_keys=False));print('Generated PREVIEW config:',a.output)
