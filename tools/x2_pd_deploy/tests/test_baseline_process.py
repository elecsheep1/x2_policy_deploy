#!/usr/bin/env python3
"""Real ROS/C++ baseline continuity test, isolated on localhost domain 220."""
import os
os.environ['ROS_DOMAIN_ID']='220'
os.environ['ROS_LOCALHOST_ONLY']='1'
import argparse, json, subprocess, time
from pathlib import Path
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from aimdk_msgs.msg import JointStateArray, JointState, JointCommandArray, JointCommand

p=argparse.ArgumentParser();p.add_argument('--binary',required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
a.output.mkdir(parents=True,exist_ok=False)
rclpy.init();node=rclpy.create_node('baseline_test')
q=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)
state_pub=node.create_publisher(JointStateArray,'/x2_pd_lab/arm/state',q)
base_pub=node.create_publisher(JointCommandArray,'/x2_pd_lab/arm/baseline',q)
state=JointStateArray();base=JointCommandArray()
names=[f'{s}_{p}_joint' for s in ('left','right') for p in ('shoulder_pitch','shoulder_roll','shoulder_yaw','elbow','wrist_yaw','wrist_pitch','wrist_roll')]
for i,name in enumerate(names):
    j=JointState();j.name=name;j.position=-1.18 if i in (3,10) else .0;state.joints.append(j)
    c=JointCommand();c.name=name;c.position=-1.2 if i in (3,10) else .01
    c.stiffness=float([30,20,20,50,50,20,20][i%7]);c.damping=1.;base.joints.append(c)
outputs=[]
sub=node.create_subscription(JointCommandArray,'/x2_pd_lab/arm/command',lambda m:outputs.append((time.monotonic(),m)),q)
procs=[];logs=[];report={}
try:
    for role in ('supervisor','controller'):
        f=(a.output/f'{role}.log').open('w');logs.append(f)
        procs.append(subprocess.Popen([a.binary,'--ros-args','-p',f'supervisor:={str(role=="supervisor").lower()}','-p','require_baseline:=true','-p','elbow_kp:=45.0','-r',f'__node:=baseline_{role}'],stdout=f,stderr=subprocess.STDOUT))
    begin=time.monotonic();seq=0
    while time.monotonic()-begin<7:
        stamp=node.get_clock().now().to_msg()
        state.header.stamp=stamp;state.header.sequence=seq
        base.header.stamp=stamp;base.header.sequence=seq
        state_pub.publish(state);base_pub.publish(base);seq+=1
        rclpy.spin_once(node,timeout_sec=.002)
    assert outputs,'no supervised output'
    assert all(p.poll() is None for p in procs),'child exited'
    for _,m in outputs:
        assert len(m.joints)==14
        assert m.joints[3].stiffness>0,'unexpected damping fault'
        for i,j in enumerate(m.joints):
            if i!=3:
                b=base.joints[i]
                assert (j.position,j.stiffness,j.damping)==(b.position,b.stiffness,b.damping),'non-target joint changed'
    first=outputs[0][1].joints[3];last=outputs[-1][1].joints[3]
    assert first.position==-1.2 and abs(first.stiffness-50.)<.01 and abs(first.damping-1.)<.01
    assert abs(last.stiffness-45.)<1e-9 and abs(last.damping-2.)<1e-9
    assert all(-1.221<=m.joints[3].position<=-1.2 for _,m in outputs)
    report=dict(passed=True,supervised_samples=len(outputs),non_target_commands_preserved=True,
                initial_target_is_mc_target_not_feedback=True,
                first_elbow_gain=[first.stiffness,first.damping],
                final_elbow_gain=[last.stiffness,last.damping],hardware_output=False)
    print(json.dumps(report,indent=2))
finally:
    for proc in procs:
        if proc.poll() is None:proc.terminate()
    for proc in procs:proc.wait(timeout=5)
    for f in logs:f.close()
    node.destroy_node();rclpy.shutdown()
    (a.output/'report.json').write_text(json.dumps(report,indent=2)+'\n')
