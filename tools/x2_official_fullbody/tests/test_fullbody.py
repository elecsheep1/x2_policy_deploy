#!/usr/bin/env python3
"""ROS process tests for the official-derived 31-joint controller; localhost only."""
import os
os.environ['ROS_DOMAIN_ID']='223'
os.environ['ROS_LOCALHOST_ONLY']='1'
import argparse, subprocess, time, json, collections, math
from pathlib import Path
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from aimdk_msgs.msg import JointStateArray,JointState,JointCommandArray,JointCommand
from sensor_msgs.msg import Joy
p=argparse.ArgumentParser();p.add_argument('--binary',required=True);p.add_argument('--output',required=True,type=Path);a=p.parse_args()
a.output.mkdir(parents=True,exist_ok=False)
groups=json.loads((Path(__file__).resolve().parents[1]/'groups.json').read_text())
rclpy.init();node=rclpy.create_node('fullbody_fixture')
q=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)
states={};baselines={};sp={};bp={};outputs={};subscriptions=[]
for area,names in groups.items():
    s=JointStateArray();b=JointCommandArray()
    for i,name in enumerate(names):
        js=JointState();js.name=name;js.position=-1.18 if 'elbow' in name else .01;s.joints.append(js)
        jc=JointCommand();jc.name=name;jc.position=-1.2 if 'elbow' in name else .02;jc.stiffness=float(20+i);jc.damping=1.;b.joints.append(jc)
    states[area]=s;baselines[area]=b
    sp[area]=node.create_publisher(JointStateArray,f'/aima/hal/joint/{area}/state',q)
    bp[area]=node.create_publisher(JointCommandArray,f'/aima/hal/joint/{area}/command',q)
    outputs[area]=collections.deque(maxlen=1500)
    subscriptions.append(node.create_subscription(JointCommandArray,f'/x2_official_lab/joint/{area}/command',lambda m,k=area: outputs[k].append((time.monotonic(),m)),q))
jp=node.create_publisher(Joy,'/x2_official_lab/joy',q)
joy=Joy();joy.buttons=[0,0,0,0]
seq=0;proc=None;logs=[];pause=set();freeze=set();send_joy=True;skip_baseline=set();report={}
def pump(seconds):
    global seq
    end=time.monotonic()+seconds;next_joy=0
    while time.monotonic()<end:
        stamp=node.get_clock().now().to_msg();seq+=1
        for k in groups:
            if k not in pause:
                states[k].header.stamp=stamp
                if k not in freeze:states[k].header.sequence=seq
                sp[k].publish(states[k])
            if k not in skip_baseline:
                baselines[k].header.stamp=stamp;baselines[k].header.sequence=seq;bp[k].publish(baselines[k])
        if send_joy and time.monotonic()>=next_joy:
            joy.header.stamp=stamp;jp.publish(joy);next_joy=time.monotonic()+.03
        rclpy.spin_once(node,timeout_sec=.002)
def wait(pred,seconds=5):
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        pump(.03)
        if pred():return
        if proc is not None and proc.poll() is not None:raise AssertionError('controller exited; inspect log')
    raise AssertionError('timeout waiting for outputs')
def stop():
    global proc
    if proc is not None and proc.poll() is None:proc.terminate();proc.wait(timeout=5)
    proc=None
    pump(.15)
    for v in outputs.values():v.clear()
def launch(auto=True):
    global proc
    stop();pause.clear();freeze.clear()
    f=(a.output/f'controller_{len(logs)}.log').open('w');logs.append(f)
    proc=subprocess.Popen([a.binary,'--ros-args','-p','input_prefix:=/aima/hal/joint','-p',f'shadow_hold_on_ready:={str(auto).lower()}'],stdout=f,stderr=subprocess.STDOUT)
def all_gain(kp,kd):
    return all(outputs[k] and all(j.stiffness==kp and j.damping==kd for j in outputs[k][-1][1].joints) for k in groups)
def hold_ok():
    for k in groups:
        if not outputs[k]:return False
        m=outputs[k][-1][1];b=baselines[k]
        if [j.name for j in m.joints]!=groups[k]:return False
        for x,y in zip(m.joints,b.joints):
            if abs(x.position-y.position)>1e-12 or x.stiffness!=y.stiffness or x.damping!=y.damping:return False
    return True
def button(index):
    joy.buttons=[0,0,0,0];pump(.08);joy.buttons[index]=1;pump(.08);joy.buttons=[0,0,0,0];pump(.08)
try:
    skip_baseline.add('head');launch()
    pump(1.)
    assert not any(outputs.values()),'published before complete four-group baseline'
    skip_baseline.clear();wait(hold_ok)
    report['four_group_readiness_gate']=True
    report['all_31_mc_targets_and_gains_preserved']=True
    report['four_group_message_order']={k:[j.name for j in outputs[k][-1][1].joints] for k in groups}
    launch(False);wait(lambda:all_gain(0.,0.))
    button(2);wait(hold_ok)
    button(3);assert hold_ok(),'disabled RL changed mode'
    button(1);wait(lambda:all_gain(0.,5.))
    button(0);wait(lambda:all_gain(0.,0.))
    report['official_joy_modes_and_RL_disabled']=True
    for k in groups:
        launch();wait(hold_ok)
        pause.add(k);cut=time.monotonic();wait(lambda:all_gain(0.,5.),2)
        lag=time.monotonic()-cut
        pause.clear();pump(.15);assert all_gain(0.,5.),'fault auto-cleared'
        report[k+'_outage_to_latched_damping_s']=lag
    launch();wait(hold_ok);freeze.add('waist');wait(lambda:all_gain(0.,5.),2)
    report['duplicate_sequence_does_not_refresh_watchdog']=True
    launch();wait(hold_ok)
    states['head'].joints[0].position=float('nan');wait(lambda:all_gain(0.,5.),2)
    states['head'].joints[0].position=.01
    report['nonfinite_feedback_to_damping']=True
    launch(False);wait(lambda:all_gain(0.,0.));button(2);wait(hold_ok)
    send_joy=False;wait(lambda:all_gain(0.,5.),2);send_joy=True
    report['joy_loss_to_damping']=True
    launch(False);wait(lambda:all_gain(0.,0.));joy.buttons=[1];wait(lambda:all_gain(0.,5.),2);joy.buttons=[0,0,0,0]
    report['short_joy_packet_safe']=True
    stop()
    bad=subprocess.run([a.binary,'--ros-args','-r','/x2_official_lab/joint/arm/command:=/aima/hal/joint/arm/command'],capture_output=True,text=True,timeout=8)
    assert bad.returncode==2 and 'hardware output remap refused' in bad.stderr
    report['hardware_output_remap_rejected']=True
    report['real_robot_connected']=False
    report['passed']=True
    print(json.dumps(report,indent=2))
finally:
    stop()
    for f in logs:f.close()
    node.destroy_node();rclpy.shutdown()
    (a.output/'report.json').write_text(json.dumps(report,indent=2)+'\n')
