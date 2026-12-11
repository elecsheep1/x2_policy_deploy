#!/usr/bin/env python3
"""Read-only MC baseline capture. Never creates a joint-command publisher."""
import argparse
import json
import math
import time
from pathlib import Path

def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--output', required=True)
    ap.add_argument('--duration', type=float, default=15.)
    args=ap.parse_args()
    if not math.isfinite(args.duration) or not 5 <= args.duration <= 60:
        ap.error('duration must be 5..60 seconds')
    out=Path(args.output); out.mkdir(parents=True, exist_ok=False)
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from rclpy.node import Node
    from rosidl_runtime_py.convert import message_to_ordereddict
    from aimdk_msgs.msg import JointStateArray, JointCommandArray, McCommonState
    rclpy.init()
    node=Node('x2_pd_readonly_baseline', start_parameter_services=False,
              enable_rosout=False)
    qos=QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                   durability=DurabilityPolicy.VOLATILE)
    names=[f'{s}_{p}_joint' for s in ('left','right') for p in
           ('shoulder_pitch','shoulder_roll','shoulder_yaw','elbow',
            'wrist_yaw','wrist_pitch','wrist_roll')]
    latest={}; count={k:0 for k in ('state','command','mode')}
    previous={}; gaps={k:0. for k in count}; advanced={k:None for k in count}
    sequences={}; max_sequence_age={k:0. for k in count}; errors=[]
    graph_samples=[]; baseline=None
    started=time.monotonic()
    log=(out/'samples.jsonl').open('w')
    def callback(kind, msg):
        now=time.monotonic(); data=message_to_ordereddict(msg)
        if kind in previous: gaps[kind]=max(gaps[kind],now-previous[kind])
        previous[kind]=now; count[kind]+=1; latest[kind]=data
        seq=int(msg.header.sequence)
        if advanced[kind] is None or seq != sequences.get(kind):
            advanced[kind]=now
        sequences[kind]=seq
        if kind in ('state','command'):
            if [j.name for j in msg.joints] != names:
                errors.append(kind+': joint identity/order mismatch')
            for j in msg.joints:
                fields=('position','velocity','effort') if kind=='state' else ('position','velocity','effort','stiffness','damping')
                if any(not math.isfinite(getattr(j,f)) for f in fields):
                    errors.append(kind+': nonfinite joint value')
                if kind=='state' and j.error_code: errors.append(j.name+': nonzero error')
            if kind=='state' and msg.state.value: errors.append('nonzero group state')
        log.write(json.dumps(dict(kind=kind,receive_monotonic_s=now,data=data))+'\n')
    subs=[]
    for kind,topic,typ in (
        ('state','/aima/hal/joint/arm/state',JointStateArray),
        ('command','/aima/hal/joint/arm/command',JointCommandArray),
        ('mode','/aima/mc/common/state',McCommonState)):
        subs.append(node.create_subscription(typ,topic,lambda msg,k=kind:callback(k,msg),qos))
    print('READ ONLY: 15s default; no joint commands or mode requests.',flush=True)
    next_graph=started+2.
    try:
        while time.monotonic()-started < args.duration:
            rclpy.spin_once(node,timeout_sec=.005)
            now=time.monotonic()
            for k in ('state','command'):
                if advanced[k] is not None:
                    max_sequence_age[k]=max(max_sequence_age[k],now-advanced[k])
            if now>=next_graph:
                pubs=node.get_publishers_info_by_topic('/aima/hal/joint/arm/command')
                graph_samples.append(dict(time_s=now-started,publishers=[dict(name=p.node_name,namespace=p.node_namespace) for p in pubs]))
                next_graph=now+1.
            if 'state' in latest and 'command' in latest and all(now-previous[k]<.05 for k in ('state','command')):
                baseline=dict(captured_monotonic_s=now,command=latest['command'],state=latest['state'])
    finally:
        log.close()
        now=time.monotonic()
        for k in ('state','command'):
            if k in previous:gaps[k]=max(gaps[k],now-previous[k])
        reasons=sorted(set(errors))
        for k in count:
            if count[k]==0: reasons.append('missing '+k)
        for k in ('state','command'):
            if gaps[k]>.1 or max_sequence_age[k]>.1: reasons.append(k+': receive/sequence gap >100ms')
        if not graph_samples or any(len(g['publishers'])!=1 for g in graph_samples):
            reasons.append('command publisher count is not consistently one')
        mode=latest.get('mode',{}).get('action_info',{}).get('action_desc')
        if mode!='STAND_DEFAULT': reasons.append('expected STAND_DEFAULT')
        if baseline is None: reasons.append('no fresh paired baseline')
        report=dict(read_only=True,command_messages_published=0,counts=count,
                    max_receive_gap_ms={k:v*1000 for k,v in gaps.items()},
                    max_sequence_age_ms={k:max_sequence_age[k]*1000 for k in ('state','command')},
                    mode=mode,publisher_samples=graph_samples,
                    observation_passed=not reasons,reasons=reasons,
                    hardware_takeover_authorized=False,
                    note='Baseline is historical evidence, never a future handover seed; reacquire fresh commands at takeover.')
        (out/'report.json').write_text(json.dumps(report,indent=2)+'\n')
        if baseline:(out/'baseline.json').write_text(json.dumps(baseline,indent=2)+'\n')
        node.destroy_node();rclpy.shutdown()
    print(json.dumps(report,indent=2))
    print('Saved:',out)
    return 0 if report['observation_passed'] else 2

if __name__=='__main__':
    raise SystemExit(main())
