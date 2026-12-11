#!/usr/bin/env python3
"""Localhost-only process failure tests. Never uses robot DDS domain."""
import os
os.environ['ROS_DOMAIN_ID']='219';os.environ['ROS_LOCALHOST_ONLY']='1'
import argparse,subprocess,time,threading,json
from pathlib import Path
import rclpy
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from aimdk_msgs.msg import JointStateArray,JointState,JointCommandArray
p=argparse.ArgumentParser();p.add_argument('--binary',required=True);p.add_argument('--output',required=True,type=Path);a=p.parse_args()
a.output.mkdir(parents=True,exist_ok=False)
rclpy.init();node=rclpy.create_node('local_pd_failure_injector')
q=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)
pub=node.create_publisher(JointStateArray,'/x2_pd_lab/arm/state',q)
msg=JointStateArray();names=[f'{s}_{p}_joint' for s in ('left','right') for p in ('shoulder_pitch','shoulder_roll','shoulder_yaw','elbow','wrist_yaw','wrist_pitch','wrist_roll')]
for n,v in zip(names,[.4,0,0,-1.2,0,0,0]*2):
 j=JointState();j.name=n;j.position=float(v);msg.joints.append(j)
outputs=[];pause=threading.Event();done=threading.Event();processes=[];logs=[]
node.create_subscription(JointCommandArray,'/x2_pd_lab/arm/command',lambda m:outputs.append((time.monotonic(),m)),q)
def io_loop():
 seq=0
 while not done.is_set():
  if not pause.is_set():msg.header.sequence=seq;msg.header.stamp=node.get_clock().now().to_msg();pub.publish(msg);seq+=1
  rclpy.spin_once(node,timeout_sec=.003)
thread=threading.Thread(target=io_loop);thread.start()
def launch(role,kp=45):
 f=(a.output/f'{role}_{len(processes)}.log').open('w');logs.append(f)
 args=[a.binary,'--ros-args','-p',f'supervisor:={str(role=="supervisor").lower()}','-p',f'elbow_kp:={kp}.0','-r',f'__node:=pd_{role}']
 proc=subprocess.Popen(args,stdout=f,stderr=subprocess.STDOUT);processes.append(proc);return proc
def stop(proc):
 if proc.poll() is None:proc.terminate();proc.wait(timeout=5)
def wait_for(predicate,seconds=5):
 end=time.monotonic()+seconds
 while time.monotonic()<end:
  if predicate():return
  time.sleep(.02)
 raise AssertionError('condition timeout')
def damping(m):return len(m.joints)==14 and all(j.stiffness==0 and j.damping==2 for j in m.joints)
report={}
try:
 supervisor=launch('supervisor');controller=launch('controller')
 wait_for(lambda:any(x.joints and x.joints[3].stiffness==45 for _,x in outputs))
 wait_for(lambda:any(x.joints and x.joints[3].position < -1.219 for _,x in outputs),10)
 report['single_joint_pd_and_trajectory']=True
 for _,m in outputs:
  if not damping(m):
   assert all(abs(j.position-msg.joints[i].position)<1e-9 and j.stiffness==40 for i,j in enumerate(m.joints) if i!=3)
   assert m.joints[3].stiffness==45 and all(j.effort==0 for j in m.joints)
 killed=time.monotonic();controller.kill();controller.wait(timeout=5)
 wait_for(lambda:any(t>killed and damping(m) for t,m in outputs),2)
 report['controller_exit_to_damping_s']=next(t-killed for t,m in outputs if t>killed and damping(m))
 controller=launch('controller');time.sleep(.5)
 assert damping(outputs[-1][1]);report['fault_latched_after_restart']=True
 stop(controller);stop(supervisor);time.sleep(.3);outputs.clear()
 supervisor=launch('supervisor');controller=launch('controller')
 wait_for(lambda:outputs and not damping(outputs[-1][1]))
 pause.set();cut=time.monotonic()
 wait_for(lambda:any(t>cut and damping(m) for t,m in outputs),2)
 pause.clear();time.sleep(.3);assert damping(outputs[-1][1]);report['state_outage_to_latched_damping']=True
 stop(controller);stop(supervisor)
 test=subprocess.run([a.binary,'--ros-args','-r','/x2_pd_lab/arm/command:=/aima/hal/joint/arm/command'],capture_output=True,text=True,timeout=5)
 assert test.returncode==2 and 'hardware remap refused' in test.stderr
 report['hardware_remap_rejected']=True
 assert not node.get_publishers_info_by_topic('/aima/hal/joint/arm/command')
 report['hardware_publishers_remaining']=0
 print(json.dumps(report,indent=2))
finally:
 for proc in processes:stop(proc)
 done.set();thread.join(timeout=3)
 node.destroy_node();rclpy.shutdown()
 for f in logs:f.close()
 (a.output/'report.json').write_text(json.dumps(report,indent=2)+'\n')
