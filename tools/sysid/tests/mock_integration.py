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
p=argparse.ArgumentParser();p.add_argument('--bin-dir',required=True,type=Path);p.add_argument('--concurrency-bin',type=Path);a=p.parse_args()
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
 for execute,stale,invalid,other in [(False,False,False,False),(False,False,True,False),(False,False,False,True),(False,False,True,True),(True,False,False,True),(True,False,True,False),(True,False,False,False),(True,True,False,False)]:
  node.cmd=None;node.q=[0.]*14;node.received=0;node.damping=False;node.enabled=True
  if invalid:node.q[1]=-1.2;node.q[8]=1.3
  competitor=node.create_publisher(JointCommandArray,'/aima/hal/joint/arm/command',QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT)) if other else None
  case=f'{execute}_{stale}_{invalid}_{other}'
  rejected=invalid or (execute and other)
  out=root/f'probe_{case}';params=dict(output=str(out),group='arm',joint=names[0],joint_names=names,execute=execute,supported_and_reviewed=True,gains_and_limits_reviewed=True,kp=[10.]*14,kd=[1.]*14,lower=[-1.]*14,upper=[1.]*14,velocity_max=[1.]*14,effort_max=[5.]*14,fault_damping=[1.]*14,amplitude=.002,frequency=.5,warmup_s=.1,ramp_s=.2,test_s=1.,state_timeout_s=.2,command_hz=100.,tracking_error_max=.1)
  cfg=root/'config.yaml';cfg.write_text(yaml.safe_dump({'x2_sysid_joint_probe':{'ros__parameters':params}}))
  with (root/f'node_{case}.log').open('w') as log:
   proc=subprocess.Popen([str(a.bin_dir/'joint_probe'),'--ros-args','--params-file',str(cfg)],stdout=log,stderr=log)
   drive(1.2)
   if not execute:assert node.count_publishers('/aima/hal/joint/arm/command')==int(other)
   if stale:node.enabled=False;drive(.8)
   else:drive(2.)
   if execute and proc.poll() is None:proc.send_signal(signal.SIGINT)
   try:code=proc.wait(timeout=5)
   except subprocess.TimeoutExpired:proc.kill();raise
  result=(out/'result.txt').read_text();assert ('fault=1' if stale or rejected else 'fault=0') in result,result
  if invalid:
   text=(root/f'node_{case}.log').read_text()
   assert code==2 and 'started=0' in result,result
   for name in (names[1],names[8]):assert name+': position=' in text,text
   assert 'configured open bounds=(-1, 1) rad' in text,text
   assert 'Damping' not in text,text
   assert 'No joint commands were published' in text,text
   assert 'command_messages_published=0' in result,result
  if execute and other:
   text=(root/f'node_{case}.log').read_text()
   assert code==2 and 'started=0' in result and 'another command publisher detected' in text,text
  if not execute and other:
   assert 'PREVIEW observing 1 existing command publisher(s)' in (root/f'node_{case}.log').read_text()
  if execute and not rejected:assert node.received>0
  else:
   assert node.received==0
   assert 'command_messages_published=0' in result,result
  timing=dict(line.split('=',1) for line in result.splitlines() if '=' in line)
  assert timing['state_execution']=='dedicated_executor',result
  assert int(timing['state_messages_received'])>0,result
  assert float(timing['max_tick_gap_ms'])>=0 and float(timing['max_receive_gap_ms'])>=0,result
  if not rejected:assert float(timing['max_receive_gap_ms'])>0,result
  if stale:
   assert node.damping
   assert float(timing['fault_state_age_ms'])>=params['state_timeout_s']*1000,result
   assert int(timing['fault_time_steady_ns'])>int(timing['fault_state_receive_steady_ns'])>0,result
   assert int(timing['fault_state_messages_received'])>0,result
   assert 'Timing snapshot: state_age_ms=' in (root/f'node_{case}.log').read_text()
  elif not rejected:assert 'completed=1' in result,result
  print('PASS',case,'received',node.received)
  if competitor is not None:node.destroy_publisher(competitor)
  drive(.2)
 node.enabled=True
 out=root/'record'
 proc=subprocess.Popen([str(a.bin_dir/'record_states'),'--ros-args','-p',f'output:={out}','-p','duration_s:=1.0'],stdout=subprocess.DEVNULL,stderr=subprocess.DEVNULL)
 drive(2.);assert proc.wait(timeout=5)==0
 rows=list(csv.DictReader((out/'arm.csv').open()));assert rows and set(r['joint_name'] for r in rows)==set(names);assert 'write_failed=0' in (out/'summary.txt').read_text()
 print('PASS recorder real ROS topic CSV ingestion')
 # The wrapper must override execute=true in a file unless --execute is explicit.
 node.cmd=None;node.q=[0.]*14;node.q[1]=-1.2;node.q[8]=1.3;node.received=0
 params['execute']=True
 cfg.write_text(yaml.safe_dump({'x2_sysid_joint_probe':{'ros__parameters':params}}))
 out=root/'runner_preview'
 runner=Path(__file__).resolve().parents[1]/'scripts/run_trial.py'
 with (root/'runner.log').open('w') as log:
  proc=subprocess.Popen(['python3',str(runner),'--config',str(cfg),'--output',str(out)],stdout=log,stderr=log)
  drive(10.,lambda:proc.poll() is not None)
  if proc.poll() is None:
   proc.send_signal(signal.SIGINT);proc.wait(timeout=20);raise AssertionError('preview runner failed to exit')
 assert proc.returncode==2, (root/'runner.log').read_text()
 assert yaml.safe_load((out/'effective.yaml').read_text())['x2_sysid_joint_probe']['ros__parameters']['execute'] is False
 result=(out/'probe/result.txt').read_text()
 assert 'command_messages_published=0' in result and node.received==0,result
 text=(root/'runner.log').read_text()
 assert 'PREVIEW only: this trial did not send joint commands.' in text,text
 assert 'Damping' not in text and 'hardware last command' not in text,text
 print('PASS preview runner forces execute=false and reports zero commands')
 # Defense in depth: both entry points reject preview-only configs even with reviews true.
 node.received=0;node.cmd=None;node.q=[0.]*14
 params.update(preview_only=True,execute=True,supported_and_reviewed=True,gains_and_limits_reviewed=True)
 params['output']=str(root/'blocked_direct')
 cfg.write_text(yaml.safe_dump({'x2_sysid_joint_probe':{'ros__parameters':params}}))
 proc=subprocess.Popen([str(a.bin_dir/'joint_probe'),'--ros-args','--params-file',str(cfg)],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
 drive(3.,lambda:proc.poll() is not None)
 text=proc.communicate(timeout=5)[0]
 assert proc.returncode==1 and 'preview_only config cannot execute' in text,text
 assert node.received==0 and not (root/'blocked_direct').exists()
 blocked=root/'blocked_runner'
 proc=subprocess.run(['python3',str(runner),'--config',str(cfg),'--output',str(blocked),'--execute'],capture_output=True,text=True,timeout=5)
 assert proc.returncode==2 and 'preview_only config cannot execute' in proc.stderr,proc.stderr
 assert not blocked.exists() and node.received==0
 # Normal preview-only path remains usable alongside an existing MC-like endpoint.
 params.update(execute=False,output=str(root/'allowed_preview_only'))
 cfg.write_text(yaml.safe_dump({'x2_sysid_joint_probe':{'ros__parameters':params}}))
 competitor=node.create_publisher(JointCommandArray,'/aima/hal/joint/arm/command',QoSProfile(depth=10,reliability=ReliabilityPolicy.BEST_EFFORT))
 proc=subprocess.Popen([str(a.bin_dir/'joint_probe'),'--ros-args','--params-file',str(cfg)],stdout=subprocess.PIPE,stderr=subprocess.STDOUT,text=True)
 drive(6.,lambda:proc.poll() is not None)
 text=proc.communicate(timeout=5)[0]
 assert proc.returncode==0,text
 result=(root/'allowed_preview_only/result.txt').read_text()
 assert 'completed=1' in result and 'command_messages_published=0' in result and node.received==0,result
 node.destroy_publisher(competitor)
 print('PASS preview-only config: direct/wrapper execution rejected; MC-like preview completes with zero commands')
 # A deliberately blocked control callback must not starve the receiver.
 if a.concurrency_bin:
  node.received=0;node.cmd=None;node.q=[0.]*14;node.enabled=True
  out=root/'control_stall'
  params.update(execute=False,preview_only=True,test_s=5.,output=str(out))
  cfg.write_text(yaml.safe_dump({'x2_sysid_joint_probe':{'ros__parameters':params}}))
  with (root/'control_stall.log').open('w') as log:
   proc=subprocess.Popen([str(a.concurrency_bin),'--ros-args','--params-file',str(cfg)],stdout=log,stderr=log)
   drive(5.,lambda:proc.poll() is not None)
   if proc.poll() is None:proc.kill();proc.wait();raise AssertionError('stall harness did not exit')
  result=(out/'result.txt').read_text()
  timing=dict(line.split('=',1) for line in result.splitlines() if '=' in line)
  assert proc.returncode==2 and 'reason=control loop stalled' in result,result
  assert float(timing['fault_tick_gap_ms'])>=300.,result
  assert 0<=float(timing['fault_state_age_ms'])<params['state_timeout_s']*1000,result
  assert int(timing['fault_state_messages_received'])>0,result
  assert node.received==0 and 'command_messages_published=0' in result,result
  print('PASS receiver continues during 350ms control callback stall; control-stall protection preserved')
node.destroy_node();rclpy.shutdown()
