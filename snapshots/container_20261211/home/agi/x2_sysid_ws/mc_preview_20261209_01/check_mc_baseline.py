#!/usr/bin/env python3
"""MC upper-body baseline handover check; default is read-only preflight.

--send-baseline sends unchanged arm targets for 3 seconds. MC may change all
arm gains to its own 40/2 configuration. No elbow trajectory or mode switching.
Only supported here when both runtime hand types are NONE (0).
"""
import argparse
import csv
import json
import math
from pathlib import Path
import time

from preview_mc_elbow import NAMES, checked_snapshot, limits_from_urdf

EXPECTED_GAIN = [40.0, 2.0]


def check_hand(sample, now):
    if sample is None or not 0 <= now - sample[0] <= 0.1:
        raise ValueError('hand state missing or stale')
    msg = sample[1]
    if msg.left_hand_type.value != 0 or msg.right_hand_type.value != 0:
        raise ValueError('requires both hands NONE; do not use for connected hands')
    if msg.left_hands or msg.right_hands:
        raise ValueError('unexpected retained hand data; cannot establish empty-hand baseline')


def check_targets(current, baseline, gains, original, measured, birth):
    if any(abs(a-b) > 0.002 for a,b in zip(current, baseline)):
        raise ValueError('MC arm target changed beyond 0.002 rad')
    if any(g != old and g != EXPECTED_GAIN for g,old in zip(gains, original)):
        raise ValueError('unexpected MC gain')
    if any(not math.isfinite(a) or abs(a-b) > 0.08 for a,b in zip(measured, birth)):
        raise ValueError('arm feedback changed beyond 0.08 rad; operator handover required')


def payload_fields(baseline):
    if len(baseline) != 14 or not all(math.isfinite(v) for v in baseline):
        raise ValueError('invalid arm baseline')
    # Mode 0 is rejected by this firmware. Mode 1 requires two values. With both
    # configured hand types NONE, this firmware's hand writer skips both sides.
    # These values are NOT a generic way of preserving connected hand positions.
    return dict(source='sdk_x2_baseline_check', hand_sub_mode=1,
                head_pos=[0.0, 0.0], arm_pos=list(baseline), hand_pos=[0.0, 0.0])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--urdf', required=True, type=Path)
    p.add_argument('--output', required=True, type=Path)
    p.add_argument('--send-baseline', action='store_true', help='REAL COMMANDS, unchanged arm targets; MC gain handover to 40/2')
    a = p.parse_args()
    limits = limits_from_urdf(a.urdf)
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from aimdk_msgs.msg import JointStateArray, JointCommandArray, HandStateArray, McCommonState, UpperBodyCommandArray
    a.output.mkdir(parents=True, exist_ok=False)
    result = dict(send_baseline=a.send_baseline, command_messages_published=0,
                  completed=False, acceptance_confirmed_by_gain_transition=False,
                  trajectory_amplitude_rad=0, expected_mc_gain=EXPECTED_GAIN,
                  reason='setup incomplete', official_sdk_modified=False)
    rclpy.init(); node = rclpy.create_node('x2_mc_baseline_check')
    q = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
    samples = {}; publisher = None
    for key,topic,typ in [('state','/aima/hal/joint/arm/state',JointStateArray),
                         ('command','/aima/hal/joint/arm/command',JointCommandArray),
                         ('hand','/aima/hal/joint/hand/state',HandStateArray),
                         ('mode','/aima/mc/common/state',McCommonState)]:
        node.create_subscription(typ, topic, lambda msg,key=key:samples.__setitem__(key,(time.monotonic(),msg)), q)
    identity = None

    def graph_check(active):
        nonlocal identity
        pubs = node.get_publishers_info_by_topic('/aima/hal/joint/arm/command')
        if len(pubs) != 1 or not pubs[0].node_name.startswith('mc_ros2_node'):
            raise ValueError('expected exactly one official MC HAL command publisher')
        ident = (pubs[0].node_name, tuple(pubs[0].endpoint_gid))
        if identity is not None and ident != identity:
            raise ValueError('official MC publisher changed')
        identity = ident
        upper = node.get_publishers_info_by_topic('/mc/upper_body_command')
        if (not active and upper) or (active and (len(upper) != 1 or upper[0].node_name != node.get_name())):
            raise ValueError('unexpected upper-body command publisher')

    def snapshot():
        now = time.monotonic()
        current,gains = checked_snapshot(samples, now, limits)
        check_hand(samples.get('hand'), now)
        if samples['mode'][1].action_info.action_desc != 'UPPERBODY_REMOTE_SPLIT':
            raise ValueError('requires UPPERBODY_REMOTE_SPLIT, status 100')
        by_name = {j.name:j.position for j in samples['state'][1].joints}
        return current,gains,[by_name[n] for n in NAMES]

    print('REAL BASELINE COMMAND TEST: MC gains may change to 40/2; no elbow motion target.' if a.send_baseline else 'READ ONLY preflight: no command publisher.', flush=True)
    try:
        deadline = time.monotonic()+10; stable = None; baseline = None
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.005)
            if not all(k in samples for k in ('state','command','mode','hand')): continue
            current,gains,birth = snapshot()
            if baseline is None or any(abs(x-y)>1e-4 for x,y in zip(current,baseline)):
                baseline=current; stable=time.monotonic()
            if time.monotonic()-stable >= .5: break
        else: raise ValueError('no stable baseline within 10 seconds')
        original = gains
        graph_check(False)
        result.update(baseline_arm_targets=baseline, initial_mc_gains=original,
                      initial_measured_arm_positions=birth, hand_policy='both runtime hand types NONE only',
                      hand_sub_mode=1, hand_pos=[0.0,0.0], duration_s=3.0,
                      process_exit_does_not_restore_mc_gains=True)
        if a.send_baseline:
            if all(g == EXPECTED_GAIN for g in original):
                raise ValueError('gains already 40/2; this check cannot prove a new gain transition')
            publisher = node.create_publisher(UpperBodyCommandArray,'/mc/upper_body_command',q)
            discovery_end=time.monotonic()+.5
            while time.monotonic()<discovery_end:rclpy.spin_once(node,timeout_sec=.005)
            graph_check(True)
        payload=payload_fields(baseline)
        start=time.monotonic(); due=start; accepted_samples=0; previous=start
        with (a.output/'baseline_observations.csv').open('w',newline='') as f:
            w=csv.writer(f); w.writerow(['elapsed_s','command_count','all_gains_40_2','max_target_delta_rad','max_feedback_delta_rad'])
            for i in range(150):
                while time.monotonic()<due:
                    rclpy.spin_once(node,timeout_sec=min(.005,max(0,due-time.monotonic())))
                rclpy.spin_once(node,timeout_sec=0)
                now=time.monotonic()
                if now-previous>.1: raise ValueError('test loop paused over 100 ms')
                previous=now
                current,gains,measured=snapshot()
                check_targets(current,baseline,gains,original,measured,birth)
                if i%25==0: graph_check(a.send_baseline)
                expected=all(g==EXPECTED_GAIN for g in gains)
                if a.send_baseline and expected and result['command_messages_published']:
                    accepted_samples+=1
                if publisher is not None:
                    msg=UpperBodyCommandArray()
                    msg.header.stamp=node.get_clock().now().to_msg();msg.header.sequence=i
                    msg.header.frame_id='mc_upper_body'
                    for k,v in payload.items():setattr(msg,k,v)
                    publisher.publish(msg);result['command_messages_published']+=1
                w.writerow([now-start,result['command_messages_published'],int(expected),
                            max(abs(x-y) for x,y in zip(current,baseline)),
                            max(abs(x-y) for x,y in zip(measured,birth))])
                due=max(due+.02,now)
        result['acceptance_confirmed_by_gain_transition']=a.send_baseline and accepted_samples>=10
        if a.send_baseline and not result['acceptance_confirmed_by_gain_transition']:
            raise ValueError('did not observe sustained MC gain transition; acceptance unconfirmed')
        result.update(completed=True,reason='baseline handover observed; operator should return to SD' if a.send_baseline else 'read-only preflight complete')
        return 0
    except (Exception,KeyboardInterrupt) as exc:
        result['reason']=str(exc) or 'interrupted'
        return 2
    finally:
        if publisher is not None:node.destroy_publisher(publisher)
        (a.output/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps(result,indent=2),flush=True)
        node.destroy_node();rclpy.shutdown()

if __name__=='__main__':raise SystemExit(main())
