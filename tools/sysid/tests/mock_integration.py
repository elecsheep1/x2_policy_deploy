#!/usr/bin/env python3
"""LOCAL MOCK ONLY. Use a separate ROS domain; never run against robot middleware."""
import os
os.environ['ROS_DOMAIN_ID']='207'
os.environ['ROS_LOCALHOST_ONLY']='1'
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']='LOCALHOST'
import argparse,signal,subprocess,tempfile,time,csv,json
from pathlib import Path
import yaml,rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from aimdk_msgs.msg import JointStateArray,JointState,JointCommandArray
from sensor_msgs.msg import Imu
p=argparse.ArgumentParser();p.add_argument('--bin-dir',required=True,type=Path);a=p.parse_args()
names=[f'{side}_{part}_joint' for side in ('left','right') for part in ('shoulder_pitch','shoulder_roll','shoulder_yaw','elbow','wrist_yaw','wrist_pitch','wrist_roll')]
class Mock(Node):
 def __init__(self):
  super().__init__('x2_sysid_LOCAL_MOCK');q=QoSProfile(depth=100,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)
  self.q=[0.]*14;self.cmd=None;self.received=0;self.damping=False
  self.pub=self.create_publisher(JointStateArray,'/aima/hal/joint/arm/state',q)
  self.sub=self.create_subscription(JointCommandArray,'/aima/hal/joint/arm/command',self.command,q)
  self.imu=self.create_publisher(Imu,'/aima/hal/imu/torso/state',q);self.seq=0;self.enabled=True
 def command(self,m):self.cmd=m;self.received+=1;self.damping |= all(j.stiffness==0 for j in m.joints)
 def send(self):
  if not self.enabled:return
  m=JointStateArray();m.header.stamp=self.get_clock().now().to_msg();m.header.sequence=self.seq;self.seq+=1
  for i,name in enumerate(names):
   j=JointState();j.name=name
   if self.cmd:self.q[i]+=.05*(self.cmd.joints[i].position-self.q[i])
   j.position=self.q[i];m.joints.append(j)
  self.pub.publish(m);imu=Imu();imu.header.stamp=m.header.stamp;imu.orientation.w=1.;self.imu.publish(imu)
rclpy.init();node=Mock()
def drive(seconds,condition=lambda:False):
 end=time.monotonic()+seconds
 while time.monotonic()<end:
  node.send();rclpy.spin_once(node,timeout_sec=.002)
  if condition():return
with tempfile.TemporaryDirectory() as tmp:
 root=Path(tmp)
 for execute,stale in [(False,False),(True,False),(True,True)]:
  node.cmd=None;node.q=[0.]*14;node.received=0;node.damping=False;node.enabled=True
  out=root/f'probe_{execute}_{stale}';params=dict(output=str(out),group='arm',joint=names[0],joint_names=names,execute=execute,supported_and_reviewed=True,gains_and_limits_reviewed=True,kp=[10.]*14,kd=[1.]*14,lower=[-1.]*14,upper=[1.]*14,velocity_max=[1.]*14,effort_max=[5.]*14,fault_damping=[1.]*14,amplitude=.002,frequency=.5,warmup_s=.1,ramp_s=.2,test_s=1.,state_timeout_s=.2,command_hz=100.,tracking_error_max=.1)
  cfg=root/'config.yaml';cfg.write_text(yaml.safe_dump({'x2_sysid_joint_probe':{'ros__parameters':params}}))
  with (root/f'node_{execute}_{stale}.log').open('w') as log:
   proc=subprocess.Popen([str(a.bin_dir/'joint_probe'),'--ros-args','--params-file',str(cfg)],stdout=log,stderr=log)
   drive(1.2)
   if stale:node.enabled=False;drive(.8)
   else:drive(2.)
   if execute:proc.send_signal(signal.SIGINT)
   try:code=proc.wait(timeout=5)
   except subprocess.TimeoutExpired:proc.kill();raise
  result=(out/'result.txt').read_text();assert ('fault=1' if stale else 'fault=0') in result,result
  if execute:assert node.received>0
  else:assert node.received==0
  if stale:assert node.damping
  else:assert 'completed=1' in result,result
  print('PASS',execute,stale,'received',node.received)
 node.enabled=True
 out=root/'record'
 proc=subprocess.Popen([str(a.bin_dir/'record_states'),'--ros-args','-p',f'output:={out}','-p','duration_s:=1.0'],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
 drive(2.);assert proc.wait(timeout=5)==0
 rows=list(csv.DictReader((out/'arm.csv').open()));assert rows and set(r['joint_name'] for r in rows)==set(names);assert 'write_failed=0' in (out/'summary.txt').read_text()
 print('PASS recorder real ROS topic CSV ingestion')
node.destroy_node();rclpy.shutdown()
