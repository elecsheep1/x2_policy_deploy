#!/usr/bin/env python3
"""Run upstream controller and bridge ONLY on localhost DDS domain 231, synthetic actor."""
import json,os,subprocess,sys,time
from pathlib import Path
root=Path(__file__).resolve().parents[2]
repo=root/'reference/loco-mujoco-real-audit-20261210'
out=root/'results/locomujoco_real_audit_20261210'
bundle=out/'synthetic_bundle'
env=os.environ.copy();env.update(ROS_DOMAIN_ID='231',ROS_LOCALHOST_ONLY='1',OPENBLAS_NUM_THREADS='1',PYTHONUNBUFFERED='1',PYTHONDONTWRITEBYTECODE='1')
for name in ['ROS_DISCOVERY_SERVER','FASTRTPS_DEFAULT_PROFILES_FILE','FASTDDS_DEFAULT_PROFILES_FILE','CYCLONEDDS_URI']:
    env.pop(name,None)
logs=[];procs=[];report=dict(robot_connected=False,synthetic_zero_actor=True,trained_policy_validated=False,domain=231,localhost_only=True,upstream_sources_modified=False)
try:
    f=(out/'controller_smoke.log').open('w');logs.append(f)
    controller_cmd=[sys.executable,'-B',str(repo/'deployment/x2/deploy_x2.py'),'--bundle',str(bundle),'--domain','231','--auto-start','--ramp-seconds','.2','--hold-seconds','.1','--damp-seconds','.2','--end','damp','--gamepad','none']
    controller=subprocess.Popen(controller_cmd,env=env,stdin=subprocess.DEVNULL,stdout=f,stderr=subprocess.STDOUT);procs.append(controller)
    f=(out/'bridge_smoke.log').open('w');logs.append(f)
    bridge_cmd=[sys.executable,'-B',str(repo/'deployment/x2/sim2sim_bridge.py'),'--bundle',str(bundle),'--domain','231','--duration','5']
    bridge=subprocess.Popen(bridge_cmd,env=env,stdin=subprocess.DEVNULL,stdout=f,stderr=subprocess.STDOUT);procs.append(bridge)
    try:
        controller.wait(timeout=20);bridge.wait(timeout=10)
    except subprocess.TimeoutExpired:
        report['timeout']=True
    report['controller_exit']=controller.poll();report['bridge_exit']=bridge.poll()
finally:
    for p in procs:
        if p.poll() is None:p.terminate()
    for p in procs:
        try:p.wait(timeout=5)
        except subprocess.TimeoutExpired:p.kill();p.wait(timeout=5)
    for f in logs:f.close()
c=(out/'controller_smoke.log').read_text();b=(out/'bridge_smoke.log').read_text()
report['controller_reached_policy']='policy at 50 Hz' in c
report['controller_normal_damping']='damping: end of clip' in c
report['bridge_received_commands']='commands:' in b and 'commands: 0 group' not in b
report['passed']=report.get('controller_exit')==0 and report.get('bridge_exit')==0 and all(report[k] for k in ('controller_reached_policy','controller_normal_damping','bridge_received_commands'))
(out/'transport_smoke.json').write_text(json.dumps(report,indent=2)+'\n')
print(json.dumps(report,indent=2));print(c[-3500:]);print(b[-2500:])
raise SystemExit(0 if report['passed'] else 2)
