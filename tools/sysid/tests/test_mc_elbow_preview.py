"""Local virtual ROS tests: no robot connection or ROS command publisher."""
import csv
import importlib.util
import json
import math
from pathlib import Path
import sys
import tempfile
from types import ModuleType, SimpleNamespace as S
import unittest
from unittest.mock import patch

SCRIPT = Path(__file__).resolve().parents[1] / 'scripts/preview_mc_elbow.py'
spec = importlib.util.spec_from_file_location('preview', SCRIPT)
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
LIMITS = {n: (-3.0, 3.0) for n in m.NAMES}
LIMITS['left_elbow_joint'] = (-2.356194, 0.0)
BASE = [0.4, 0, 0, -1.2, 0, 0, 0] * 2


def messages():
    state = S(state=S(value=0), joints=[S(name=n, position=p, velocity=0., effort=0., error_code=0)
            for n,p in zip(m.NAMES, BASE)])
    command = S(joints=[S(name=n, position=p, velocity=0., effort=0., stiffness=30., damping=1.)
                for n,p in zip(m.NAMES, BASE)])
    mode = S(action_info=S(action_desc='JOINT_DEFAULT', status=S(value=100)))
    return state, command, mode


class PreviewTests(unittest.TestCase):
    def test_trajectory_preserves_thirteen_mc_targets(self):
        m.validate_plan(BASE, LIMITS)
        points = [m.targets_at(i/m.HZ, BASE, LIMITS) for i in range(int(m.DURATION*m.HZ)+1)]
        self.assertEqual(points[0], BASE)
        self.assertEqual(points[-1], BASE)
        self.assertGreater(max(abs(p[m.TARGET]-BASE[m.TARGET]) for p in points), .0099)
        for p in points:
            self.assertLessEqual(abs(p[m.TARGET]-BASE[m.TARGET]), .0100000001)
            self.assertTrue(all(p[i] == BASE[i] for i in range(14) if i != m.TARGET))

    def test_bad_targets_and_limits_fail(self):
        for bad in (float('nan'), float('inf'), .1, -.055, -2.31):
            baseline = BASE.copy(); baseline[m.TARGET] = bad
            with self.assertRaises(ValueError): m.validate_plan(baseline, LIMITS)
        with self.assertRaises(ValueError): m.targets_at(-1, BASE, LIMITS)
        with self.assertRaises(ValueError): m.validate_plan(BASE[:3], LIMITS)

    def test_mapping_and_faults(self):
        state, command, mode = messages()
        samples = {'state': (1., state), 'command': (1., command), 'mode': (1., mode)}
        command.joints.reverse()
        self.assertEqual(m.checked_snapshot(samples, 1.01, LIMITS)[0], BASE)
        state.joints[0].error_code = 1
        with self.assertRaises(ValueError): m.checked_snapshot(samples, 1.01, LIMITS)
        state.joints[0].error_code = 0
        with self.assertRaises(ValueError): m.checked_snapshot(samples, 1.11, LIMITS)
        mode.action_info.action_desc = 'PASSIVE_DEFAULT'
        with self.assertRaises(ValueError): m.checked_snapshot(samples, 1.01, LIMITS)
        with self.assertRaises(ValueError): m.ordered([state.joints[0]] * 14)

    def run_virtual_ros(self, failure=None):
        clock = [0.0]
        state, command, mode = messages()
        subscriptions = []
        class Node:
            # Intentionally no create_publisher method: any attempt fails this test.
            def create_subscription(self, typ, topic, callback, qos):
                subscriptions.append((topic, callback))
            def get_publishers_info_by_topic(self, topic):
                name = 'mc_ros2_node123'
                if failure == 'publisher' and clock[0] > 2: name = 'unexpected_writer'
                return [S(node_name=name, endpoint_gid=[1,2,3])]
            def destroy_node(self): pass
        def spin(node, timeout_sec=0):
            self.assertGreaterEqual(timeout_sec, 0)
            clock[0] += max(.001, timeout_sec)
            if failure == 'gain' and clock[0] > 2: command.joints[0].stiffness = 31.
            if failure == 'mode' and clock[0] > 2: mode.action_info.action_desc = 'PASSIVE_DEFAULT'
            if failure == 'target' and clock[0] > 2: command.joints[0].position = .401
            for topic, cb in subscriptions:
                if topic.endswith('/arm/state'):
                    if failure != 'stale' or clock[0] < 2: cb(state)
                elif topic.endswith('/arm/command'): cb(command)
                else: cb(mode)
        ros = ModuleType('rclpy'); ros.init=lambda:None; ros.shutdown=lambda:None
        ros.create_node=lambda _:Node(); ros.spin_once=spin
        qos = ModuleType('rclpy.qos'); qos.QoSProfile=lambda **kw:S(**kw)
        qos.ReliabilityPolicy=S(BEST_EFFORT=1); qos.DurabilityPolicy=S(VOLATILE=1)
        msgs=ModuleType('aimdk_msgs.msg')
        msgs.JointStateArray=type(state); msgs.JointCommandArray=type(command); msgs.McCommonState=type(mode)
        mods={'rclpy':ros, 'rclpy.qos':qos, 'aimdk_msgs':ModuleType('aimdk_msgs'), 'aimdk_msgs.msg':msgs}
        with tempfile.TemporaryDirectory() as tmp:
            tmp=Path(tmp); out=tmp/'output'; urdf=tmp/'model.urdf'
            urdf.write_text('<robot name="mock">'+''.join(f'<joint name="{n}"><limit lower="{lo}" upper="{hi}"/></joint>' for n,(lo,hi) in LIMITS.items())+'</robot>')
            with patch.dict(sys.modules, mods), patch.object(sys,'argv',[str(SCRIPT),'--urdf',str(urdf),'--output',str(out)]), patch.object(m.time,'monotonic',lambda:clock[0]):
                result=m.main()
            summary=json.loads((out/'summary.json').read_text())
            with (out/'preview_arm_targets.csv').open() as stream:
                rows=list(csv.DictReader(stream))
            return result, summary, rows

    def test_entire_preview_without_command_publisher(self):
        code, result, rows=self.run_virtual_ros()
        self.assertEqual(code,0); self.assertTrue(result['completed'])
        self.assertEqual(result['command_messages_published'],0)
        self.assertEqual(len(rows),901)
        for row in rows:
            for i,n in enumerate(m.NAMES):
                if i!=m.TARGET: self.assertEqual(float(row[n]), BASE[i])

    def test_stream_failures_stop_preview(self):
        for failure in ['stale','gain','mode','target','publisher']:
            with self.subTest(failure=failure):
                code,result,rows=self.run_virtual_ros(failure)
                self.assertEqual(code,2); self.assertFalse(result['completed'])
                self.assertEqual(result['command_messages_published'],0)
                self.assertLess(len(rows),901)

    def test_urdf_requires_unique_complete_finite_limits(self):
        with tempfile.TemporaryDirectory() as tmp:
            p=Path(tmp)/'bad.urdf'; p.write_text('<robot/>')
            with self.assertRaises(ValueError): m.limits_from_urdf(p)

if __name__ == '__main__': unittest.main()
