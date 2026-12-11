#!/usr/bin/env python3
"""Read real HAL topics, verify official-derived private outputs; no HAL publishing."""
import argparse, subprocess, time, json, math
from pathlib import Path
import rclpy
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from aimdk_msgs.msg import JointCommandArray
from rosidl_runtime_py.convert import message_to_ordereddict

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--binary',required=True)
    ap.add_argument('--output',required=True,type=Path)
    ap.add_argument('--duration',type=float,default=10.)
    a=ap.parse_args()
    if not math.isfinite(a.duration) or not 5<=a.duration<=60:ap.error('duration must be 5..60')
    a.output.mkdir(parents=True,exist_ok=False)
    expected=json.loads((Path(__file__).parent/'groups.json').read_text())
    rclpy.init();node=rclpy.create_node('x2_official_shadow_observer')
    q=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)
    counts={g:0 for g in expected};first={};last={};previous={};gaps={g:0. for g in expected};errors=set();seq={};subs=[]
    def callback(group,m):
        now=time.monotonic();counts[group]+=1
        if group in previous:gaps[group]=max(gaps[group],now-previous[group])
        previous[group]=now
        if [j.name for j in m.joints]!=expected[group]:errors.add(group+': wrong output identity/order')
        if group in seq and ((m.header.sequence-seq[group])&0xffffffff)>=0x80000000:errors.add(group+': output sequence regressed')
        seq[group]=m.header.sequence
        for j in m.joints:
            if any(not math.isfinite(getattr(j,k)) for k in ('position','velocity','effort','stiffness','damping')):errors.add(group+': nonfinite output')
        if m.joints and all(j.stiffness==0 and j.damping==5 for j in m.joints):errors.add('controller entered damping; inspect controller.log')
        data=message_to_ordereddict(m)
        first.setdefault(group,data);last[group]=data
    for g in expected:
        subs.append(node.create_subscription(JointCommandArray,f'/x2_official_lab/joint/{g}/command',lambda m,g=g:callback(g,m),q))
    def graph():
        return {g:[p.node_name for p in node.get_publishers_info_by_topic(f'/aima/hal/joint/{g}/command')] for g in expected}
    log=(a.output/'controller.log').open('w');proc=None;graphs=[];end_time=None
    print('SHADOW ONLY: actual HAL inputs, private command outputs; MC stays running.',flush=True)
    try:
        # Allow graph discovery before recording the original publishers.
        deadline=time.monotonic()+2
        while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.02)
        graphs.append(graph())
        proc=subprocess.Popen([a.binary,'--ros-args','-p','input_prefix:=/aima/hal/joint','-p','shadow_hold_on_ready:=true'],stdout=log,stderr=subprocess.STDOUT)
        started=time.monotonic();next_graph=started+1.
        while time.monotonic()-started<a.duration:
            rclpy.spin_once(node,timeout_sec=.005)
            if proc.poll() is not None:errors.add('controller exited early');break
            now=time.monotonic()
            if now>=next_graph:graphs.append(graph());next_graph=now+1
        end_time=time.monotonic();graphs.append(graph())
    finally:
        if proc is not None and proc.poll() is None:proc.terminate();proc.wait(timeout=5)
        log.close()
        for g in expected:
            if counts[g]==0:errors.add(g+': no private commands')
            elif end_time-previous[g]>.1:errors.add(g+': output stopped before completion')
            if gaps[g]>.1:errors.add(g+': output receive gap >100ms')
        if graphs:
            for snapshot in graphs:
                for g,pubs in snapshot.items():
                    if len(pubs)!=1 or not pubs[0].startswith('mc_ros2_node'):errors.add(g+': expected sole official MC HAL publisher')
        else:errors.add('no HAL publisher graph evidence')
        text=(a.output/'controller.log').read_text()
        if 'ALL FOUR GROUPS READY' not in text:errors.add('controller never ready')
        if 'LATCHED DAMPING' in text:errors.add('controller faulted; inspect log')
        report=dict(shadow_only=True,hal_command_messages_published_by_tool=0,mc_stop_requests=0,
                    output_counts=counts,max_output_receive_gap_ms={g:v*1000 for g,v in gaps.items()},
                    hal_publisher_samples=graphs,passed=not errors,reasons=sorted(errors),
                    hardware_takeover_validated=False)
        (a.output/'report.json').write_text(json.dumps(report,indent=2)+'\n')
        (a.output/'private_commands.json').write_text(json.dumps(dict(first=first,last=last),indent=2)+'\n')
        node.destroy_node();rclpy.shutdown()
    print(json.dumps(report,indent=2));print('Saved:',a.output)
    return 0 if report['passed'] else 2

if __name__=='__main__':raise SystemExit(main())
