#!/usr/bin/env python3
"""LOCAL MOCK ONLY: five-topic 500 Hz diagnostic and fault evidence regression."""
import os
os.environ['ROS_DOMAIN_ID']='207'
os.environ['ROS_LOCALHOST_ONLY']='1'
import argparse
import csv
import json
from pathlib import Path
import signal
import subprocess
import tempfile
import threading
import time
import yaml
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from aimdk_msgs.msg import JointStateArray, JointState, JointCommandArray
from sensor_msgs.msg import Imu

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--bin-dir',required=True,type=Path)
a=p.parse_args()
runner=Path(__file__).resolve().parents[1]/'scripts/diagnose_receive.py'
names=[f'{side}_{part}_joint' for side in ('left','right') for part in ('shoulder_pitch','shoulder_roll','shoulder_yaw','elbow','wrist_yaw','wrist_pitch','wrist_roll')]
rclpy.init();node=rclpy.create_node('LOCAL_receive_diagnostic_mock')
q=QoSProfile(depth=100,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.TRANSIENT_LOCAL)
pubs=[];messages=[]
for group,count in [('arm',14),('leg',12),('waist',3)]:
 pubs.append(node.create_publisher(JointStateArray,f'/aima/hal/joint/{group}/state',q))
 m=JointStateArray()
 for i in range(count):
  j=JointState();j.name=names[i] if group=='arm' else f'{group}_{i}';m.joints.append(j)
 messages.append(m)
for name in ['torso','chest']:
 pubs.append(node.create_publisher(Imu,f'/aima/hal/imu/{name}/state',q));m=Imu();m.orientation.w=1.;messages.append(m)
stop=threading.Event();pause_arm=threading.Event();command_count=[0]
sub=node.create_subscription(JointCommandArray,'/aima/hal/joint/arm/command',lambda m:command_count.__setitem__(0,command_count[0]+1),QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT))
def publish():
 deadline=time.monotonic();seq=0
 while not stop.is_set():
  stamp=node.get_clock().now().to_msg()
  for i,(pub,m) in enumerate(zip(pubs,messages)):
   if i==0 and pause_arm.is_set():continue
   m.header.stamp=stamp
   if isinstance(m,JointStateArray):m.header.sequence=seq;m.header.meas_stamp=stamp
   pub.publish(m)
  seq+=1;deadline+=.002;stop.wait(max(0,deadline-time.monotonic()))
thread=threading.Thread(target=publish);thread.start()
params=dict(group='arm',joint=names[3],joint_names=names,execute=False,preview_only=True,
 kp=[10.]*14,kd=[1.]*14,lower=[-1.]*14,upper=[1.]*14,velocity_max=[1.]*14,
 effort_max=[5.]*14,fault_damping=[1.]*14,amplitude=.002,frequency=.5,
 warmup_s=.2,ramp_s=.2,test_s=1.,state_timeout_s=.1,command_hz=500.,tracking_error_max=.1)
try:
 with tempfile.TemporaryDirectory(prefix='x2_diag_test_') as tmp:
  root=Path(tmp);cfg=root/'cfg.yaml';cfg.write_text(yaml.safe_dump({'x2_sysid_joint_probe':{'ros__parameters':params}}))
  for index,(standalone,depth,fault) in enumerate([(True,100,False),(False,100,False),(False,1,False),(False,100,True)]):
   pause_arm.clear();out=root/f'case_{index}';log=root/f'{index}.log'
   cmd=['python3','-B',str(runner),'--config',str(cfg),'--output',str(out),'--depth',str(depth)]
   if standalone:cmd.append('--standalone')
   with log.open('w') as f:
    proc=subprocess.Popen(cmd,stdout=f,stderr=f,start_new_session=True)
    deadline=time.monotonic()+18;paused=False
    while proc.poll() is None and time.monotonic()<deadline:
     rclpy.spin_once(node,timeout_sec=.001)
     commands=out/'probe/commands.csv'
     if fault and not paused and commands.exists() and commands.stat().st_size>1000:
      pause_arm.set();paused=True
     time.sleep(.001)
    if proc.poll() is None:
     os.killpg(proc.pid,signal.SIGINT);proc.wait(timeout=10);raise AssertionError('diagnostic runner hung: '+log.read_text())
   result=dict(line.split('=',1) for line in (out/'probe/result.txt').read_text().splitlines() if '=' in line)
   assert proc.returncode==(2 if fault else 0),log.read_text()
   assert result['command_messages_published']=='0' and result['execute']=='0',result
   assert result['state_depth']==str(depth) and result['receive_diagnostics']=='1',result
   assert node.count_publishers('/aima/hal/joint/arm/command')==0 and command_count[0]==0
   events=list(csv.DictReader((out/'probe/final_receive.csv').open()))
   assert events and all(int(e['callback_exit_steady_ns'])>=int(e['callback_enter_steady_ns']) for e in events)
   assert all(int(e['stamp_ns'])==int(e['meas_stamp_ns'])>0 for e in events)
   if fault:
    assert result['reason']=='state timeout' and float(result['fault_state_age_ms'])>=100,result
    snapshot=dict(line.split('=',1) for line in (out/'probe/fault_receiver.txt').read_text().splitlines() if '=' in line)
    assert int(snapshot['receiver_tid'])>0 and int(snapshot['receiver_heartbeat_steady_ns'])>int(snapshot['callback_enter_steady_ns']),snapshot
    assert (out/'probe/fault.ready').exists()
    proc_snapshot=json.loads((out/'threads_before_gdb.json').read_text())
    assert str(snapshot['receiver_tid']) in proc_snapshot['threads'],proc_snapshot
    assert (out/'gdb_status.txt').exists()
    print('GDB_CAPTURE', (out/'gdb_status.txt').read_text().strip(),flush=True)
   print('PASS', 'standalone' if standalone else 'combined','depth',depth,'injected_state_timeout',fault,flush=True)
  pause_arm.clear()
  for extras in [['-p','receive_diagnostics:=true'],['-p','state_depth:=1'],['-p','state_depth:=2']]:
   out=root/'must_not_create'
   result=subprocess.run([str(a.bin_dir/'joint_probe'),'--ros-args','--params-file',str(cfg),'-p','preview_only:=false','-p','execute:=true','-p',f'output:={out}']+extras,capture_output=True,text=True,timeout=5)
   assert result.returncode==1 and not out.exists(),result.stderr
  print('PASS diagnostic/depth guards reject active control before output or command publisher',flush=True)
finally:
 stop.set();thread.join();node.destroy_node();rclpy.shutdown()
