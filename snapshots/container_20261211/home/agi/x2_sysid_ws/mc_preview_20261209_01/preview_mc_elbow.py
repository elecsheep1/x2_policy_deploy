#!/usr/bin/env python3
"""Read-only MC elbow trajectory preview. Contains no ROS command publisher."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import time
import xml.etree.ElementTree as ET

NAMES = tuple(f'{side}_{part}_joint' for side in ('left', 'right') for part in
              ('shoulder_pitch', 'shoulder_roll', 'shoulder_yaw', 'elbow',
               'wrist_yaw', 'wrist_pitch', 'wrist_roll'))
TARGET = NAMES.index('left_elbow_joint')
HZ = 50.0
DURATION = 18.0
AMPLITUDE = 0.01
RAMP = 3.0
FREQUENCY = 0.1


def limits_from_urdf(path):
    root = ET.parse(path).getroot()
    limits = {}
    for j in root.findall('joint'):
        if j.get('name') in NAMES:
            name = j.get('name')
            if name in limits:
                raise ValueError(f'duplicate URDF joint: {name}')
            lim = j.find('limit')
            if lim is None:
                raise ValueError(f'missing URDF limit: {name}')
            lo, hi = float(lim.get('lower')), float(lim.get('upper'))
            if not (math.isfinite(lo) and math.isfinite(hi) and lo < hi):
                raise ValueError(f'invalid URDF limit: {name}')
            limits[name] = (lo, hi)
    if set(limits) != set(NAMES):
        raise ValueError('URDF does not contain all 14 arm limits')
    return limits


def ordered(joints):
    values = {}
    for j in joints:
        if j.name in values:
            raise ValueError(f'duplicate joint: {j.name}')
        values[j.name] = j
    if set(values) != set(NAMES):
        raise ValueError('expected exactly 14 named arm joints')
    return [values[n] for n in NAMES]


def validate_positions(positions, limits):
    if len(positions) != len(NAMES):
        raise ValueError('expected 14 arm positions')
    for n, p in zip(NAMES, positions):
        lo, hi = limits[n]
        if not math.isfinite(p) or not lo <= p <= hi:
            raise ValueError(f'{n}: {p} outside official URDF [{lo}, {hi}]')


def targets_at(seconds, baseline, limits):
    if not math.isfinite(seconds) or not 0 <= seconds <= DURATION:
        raise ValueError('invalid preview time')
    result = list(baseline)
    x = min(1.0, seconds / RAMP, (DURATION - seconds) / RAMP)
    envelope = x**3 * (10 - 15*x + 6*x*x)
    result[TARGET] += AMPLITUDE * envelope * math.sin(2*math.pi*FREQUENCY*seconds)
    validate_positions(result, limits)
    return result


def validate_plan(baseline, limits):
    validate_positions(baseline, limits)
    lo, hi = limits[NAMES[TARGET]]
    # Validate the full amplitude envelope, not just sampled points.
    if baseline[TARGET] - AMPLITUDE <= lo + 0.05 or baseline[TARGET] + AMPLITUDE >= hi - 0.05:
        raise ValueError('left elbow trajectory lacks 0.05 rad clearance to official limits')


def require_fresh(samples, now):
    for key, maximum in [('state', 0.1), ('command', 0.1), ('mode', 1.0)]:
        if key not in samples or not 0 <= now - samples[key][0] <= maximum:
            raise ValueError(f'{key} missing or stale')


def checked_snapshot(samples, now, limits):
    require_fresh(samples, now)
    state = samples['state'][1]
    mode = samples['mode'][1]
    if mode.action_info.action_desc not in ('JOINT_DEFAULT', 'UPPERBODY_REMOTE_SPLIT'):
        raise ValueError('preview requires JOINT_DEFAULT or UPPERBODY_REMOTE_SPLIT')
    if mode.action_info.status.value != 100:
        raise ValueError('MC action status is not 100')
    if state.state.value != 0:
        raise ValueError('nonzero arm group state')
    states = ordered(state.joints)
    if any(j.error_code != 0 or not all(math.isfinite(v) for v in
           (j.position, j.velocity, j.effort)) for j in states):
        raise ValueError('invalid arm feedback or nonzero joint error')
    validate_positions([j.position for j in states], limits)
    commands = ordered(samples['command'][1].joints)
    if any(not all(math.isfinite(getattr(j, f)) for f in
           ('position', 'velocity', 'effort', 'stiffness', 'damping')) or
           j.stiffness < 0 or j.damping < 0 for j in commands):
        raise ValueError('invalid existing MC command')
    baseline = [j.position for j in commands]
    validate_plan(baseline, limits)
    return baseline, [[j.stiffness, j.damping] for j in commands]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    limits = limits_from_urdf(args.urdf)
    # Imported here so trajectory validation can be tested without ROS.
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from aimdk_msgs.msg import JointStateArray, JointCommandArray, McCommonState
    args.output.mkdir(parents=True, exist_ok=False)
    summary = dict(preview_only=True, command_messages_published=0, completed=False,
                   active_execution_available=False, reason='setup incomplete',
                   unresolved=['hand target preservation and MC mode handover require verification'],
                   target=NAMES[TARGET], amplitude_rad=AMPLITUDE, command_hz=HZ,
                   duration_s=DURATION, frequency_hz=FREQUENCY, ramp_s=RAMP,
                   urdf=str(args.urdf.resolve()),
                   urdf_sha256=hashlib.sha256(args.urdf.read_bytes()).hexdigest())
    rclpy.init()
    node = rclpy.create_node('x2_mc_elbow_READ_ONLY_preview')
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE)
    samples = {}
    for key, topic, typ in [
        ('state', '/aima/hal/joint/arm/state', JointStateArray),
        ('command', '/aima/hal/joint/arm/command', JointCommandArray),
        ('mode', '/aima/mc/common/state', McCommonState)]:
        node.create_subscription(typ, topic,
            lambda msg, key=key: samples.__setitem__(key, (time.monotonic(), msg)), qos)
    publishers = []

    def check_publisher():
        nonlocal publishers
        pubs = node.get_publishers_info_by_topic('/aima/hal/joint/arm/command')
        if len(pubs) != 1 or not pubs[0].node_name.startswith('mc_ros2_node'):
            raise ValueError('expected exactly one official MC arm command publisher')
        identity = [pubs[0].node_name, list(pubs[0].endpoint_gid)]
        if publishers and identity != publishers:
            raise ValueError('MC command publisher changed')
        publishers = identity

    print('READ ONLY: no command publisher, no mode switching; waiting for stable MC targets.', flush=True)
    try:
        deadline = time.monotonic() + 10
        stable_since = None
        baseline = None
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.005)
            now = time.monotonic()
            if not all(k in samples for k in ('state', 'command', 'mode')):
                continue
            current, gains = checked_snapshot(samples, now, limits)
            if baseline is None or max(abs(a-b) for a, b in zip(current, baseline)) > 1e-4:
                baseline, stable_since = current, now
            if now - stable_since >= 0.5:
                check_publisher()
                break
        else:
            raise ValueError('no stable MC baseline within 10 seconds')
        summary.update(baseline_arm_targets=baseline, observed_mc_gains=gains,
                       baseline_source='official MC HAL command; not measured pose',
                       mode=samples['mode'][1].action_info.action_desc)
        captured_mode = summary['mode']
        captured_gains = gains
        start = time.monotonic()
        with (args.output / 'preview_arm_targets.csv').open('w', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['planned_elapsed_s', 'observed_elapsed_s', *NAMES])
            for i in range(int(DURATION*HZ) + 1):
                due = start + i/HZ
                while time.monotonic() < due:
                    remaining = max(0.0, due - time.monotonic())
                    rclpy.spin_once(node, timeout_sec=min(0.005, remaining))
                # Drain a ready callback even when a scheduling delay skipped waiting.
                rclpy.spin_once(node, timeout_sec=0)
                now = time.monotonic()
                current, gains = checked_snapshot(samples, now, limits)
                if samples['mode'][1].action_info.action_desc != captured_mode:
                    raise ValueError('MC mode changed during preview')
                if max(abs(a-b) for a,b in zip(current, baseline)) > 1e-4 or gains != captured_gains:
                    raise ValueError('MC targets or gains changed during preview')
                if i % int(HZ) == 0:
                    check_publisher()
                writer.writerow([i/HZ, now-start, *targets_at(i/HZ, baseline, limits)])
        summary['completed'] = True
        summary['reason'] = 'preview complete; generated targets were not sent'
        print(summary['reason'], flush=True)
        return 0
    except (Exception, KeyboardInterrupt) as exc:
        summary['reason'] = str(exc) or 'interrupted'
        print('PREVIEW stopped: ' + summary['reason'], flush=True)
        return 2
    finally:
        (args.output / 'summary.json').write_text(json.dumps(summary, indent=2) + '\n')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
