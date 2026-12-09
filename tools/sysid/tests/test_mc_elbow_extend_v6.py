"""Virtual ROS handover test; never connects to a robot."""
import contextlib
import importlib.util
import io
import json
from pathlib import Path
import sys
import tempfile
from types import ModuleType,SimpleNamespace as S
import unittest
from unittest.mock import patch

SCRIPTS=Path(__file__).resolve().parents[1]/'scripts'
sys.path.insert(0,str(SCRIPTS))
import trial_mc_elbow_extend_v6 as m
BASE=[.4,0.,0.,-1.2,0.,0.,0.]*2

class Tests(unittest.TestCase):
    def run_ros(self,send=False,failure=None,initial_expected=False):
        clock=[0.];callbacks=[];sent=[];active=[False]
        state=S(state=S(value=0),joints=[S(name=n,position=p,velocity=0.,effort=0.,error_code=0) for n,p in zip(m.NAMES,BASE)])
        cmd=S(joints=[S(name=n,position=p,velocity=0.,effort=0.,stiffness=50.,damping=1.) for n,p in zip(m.NAMES,BASE)])
        if initial_expected:
            for j in cmd.joints:j.stiffness=40.;j.damping=2.
        state.header=S(sequence=0,stamp=S(sec=0,nanosec=0))
        cmd.header=S(sequence=0,stamp=S(sec=0,nanosec=0))
        hand=S(left_hand_type=S(value=0),right_hand_type=S(value=0),left_hands=[],right_hands=[])
        mode=S(action_info=S(action_desc='UPPERBODY_REMOTE_SPLIT',status=S(value=100)))
        if failure=='connected_hand':hand.left_hand_type.value=1
        class Upper:
            def __init__(self):self.header=S(stamp=None,sequence=0,frame_id='')
        class Pub:
            def publish(self,msg):
                sent.append(msg)
                if failure!='no_acceptance':
                    for j,p in zip(cmd.joints,msg.arm_pos):j.stiffness=40.;j.damping=2.;j.position=p
                if failure=='follow':state.joints[3].position=BASE[3]+.8*(msg.arm_pos[3]-BASE[3])
                if failure=='position':state.joints[0].position+=.1
                if failure=='gain':cmd.joints[0].stiffness=100.
        class Node:
            def get_name(self):return 'x2_mc_baseline_check'
            def create_subscription(self,typ,topic,cb,q):callbacks.append((topic,cb))
            def create_publisher(self,typ,topic,q):
                if not send:raise AssertionError('read-only mode created a publisher')
                assert topic=='/mc/upper_body_command';active[0]=True;return Pub()
            def destroy_publisher(self,pub):active[0]=False
            def get_publishers_info_by_topic(self,topic):
                if topic=='/aima/hal/joint/arm/command':return [S(node_name='mc_ros2_node123',endpoint_gid=[1,2])]
                return [S(node_name=self.get_name())] if active[0] else []
            def get_clock(self):return S(now=lambda:S(to_msg=lambda:S(sec=int(clock[0]),nanosec=int(clock[0]%1*1e9))))
            def destroy_node(self):pass
        def spin(node,timeout_sec=0):
            self.assertGreaterEqual(timeout_sec,0);clock[0]+=max(.001,timeout_sec)
            if failure!='frozen_sequence':
                state.header.sequence+=1;cmd.header.sequence+=1
            state.header.stamp.nanosec=int(clock[0]*1e9);cmd.header.stamp.nanosec=int(clock[0]*1e9)
            for topic,cb in callbacks:
                if topic.endswith('/arm/state'):
                    if failure!='stale' or not sent:cb(state)
                elif topic.endswith('/arm/command'):cb(cmd)
                elif topic.endswith('/hand/state'):cb(hand)
                else:cb(mode)
        ros=ModuleType('rclpy');ros.init=lambda:None;ros.shutdown=lambda:None
        ros.create_node=lambda _:Node();ros.spin_once=spin
        qos=ModuleType('rclpy.qos');qos.QoSProfile=lambda **kw:S(**kw)
        qos.ReliabilityPolicy=S(BEST_EFFORT=1);qos.DurabilityPolicy=S(VOLATILE=1)
        msgs=ModuleType('aimdk_msgs.msg')
        for n in ['JointStateArray','JointCommandArray','HandStateArray','McCommonState']:setattr(msgs,n,S)
        msgs.UpperBodyCommandArray=Upper
        mods={'rclpy':ros,'rclpy.qos':qos,'aimdk_msgs':ModuleType('aimdk_msgs'),'aimdk_msgs.msg':msgs}
        with tempfile.TemporaryDirectory() as tmp:
            tmp=Path(tmp);u=tmp/'robot.urdf';out=tmp/'out'
            u.write_text('<robot>'+''.join(f'<joint name="{n}"><limit lower="-3" upper="3"/></joint>' for n in m.NAMES)+'</robot>')
            argv=[str(SCRIPTS/'check_mc_baseline.py'),'--urdf',str(u),'--output',str(out)]
            if send:argv.append('--execute')
            with patch.dict(sys.modules,mods),patch.object(sys,'argv',argv),patch.object(m.time,'monotonic',lambda:clock[0]),contextlib.redirect_stdout(io.StringIO()):
                code=m.main()
            result=json.loads((out/'summary.json').read_text())
        return code,result,sent

    def test_hold_schedule_and_other_targets_unchanged(self):
        for t in [0,1,3,14,16,19]:self.assertEqual(m.elbow_target(t,BASE),BASE)
        for t in [7,8,9,10]:self.assertAlmostEqual(m.elbow_target(t,BASE)[3],BASE[3]+.02)
        for i in range(951):
            q=m.elbow_target(i/50.,BASE)
            self.assertTrue(all(q[j]==BASE[j] for j in range(14) if j!=3))
            self.assertTrue(BASE[3]<=q[3]<=BASE[3]+.020000001)

    def test_default_is_read_only(self):
        code,r,sent=self.run_ros()
        self.assertEqual(code,0);self.assertTrue(r['completed']);self.assertEqual(sent,[])
        self.assertEqual(r['command_messages_published'],0)
        self.assertFalse(r['acceptance_confirmed_by_gain_transition'])

    def test_baseline_send_and_observed_gain_transition(self):
        code,r,sent=self.run_ros(send=True)
        self.assertEqual(code,0);self.assertTrue(r['completed'])
        self.assertTrue(r['acceptance_confirmed_by_gain_transition'])
        self.assertEqual(len(sent),951)
        self.assertEqual(sent[0].arm_pos,BASE);self.assertEqual(sent[-1].arm_pos,BASE)
        self.assertGreater(max(msg.arm_pos[3] for msg in sent),-1.1801)
        for msg in sent:
            self.assertTrue(all(msg.arm_pos[i]==BASE[i] for i in range(14) if i!=3))
            self.assertTrue(-1.2<=msg.arm_pos[3]<=-1.179999999)
            self.assertEqual(msg.hand_sub_mode,1)
            self.assertEqual(msg.hand_pos,[0.,0.]);self.assertEqual(msg.source,'sdk_x2_baseline_check')

    def test_existing_40_2_uses_actual_mc_target_tracking(self):
        code,r,sent=self.run_ros(send=True,initial_expected=True)
        self.assertEqual(code,0);self.assertTrue(r['completed'])
        self.assertFalse(r['acceptance_confirmed_by_gain_transition'])
        self.assertTrue(r['acceptance_confirmed_by_target_tracking'])
        self.assertEqual(len(sent),951)

    def test_existing_40_2_does_not_mask_rejected_commands(self):
        code,r,sent=self.run_ros(send=True,initial_expected=True,failure='no_acceptance')
        self.assertEqual(code,2);self.assertFalse(r['completed'])
        self.assertFalse(r['acceptance_confirmed_by_target_tracking'])

    def test_measured_response_and_fresh_sequence_logged(self):
        code,r,sent=self.run_ros(send=True,initial_expected=True,failure='follow')
        self.assertEqual(code,0);self.assertTrue(r['elbow_position_changed'])
        self.assertTrue(r['feedback_sequence_advanced'])

    def test_frozen_header_sequence_never_reports_success(self):
        code,r,sent=self.run_ros(send=True,initial_expected=True,failure='frozen_sequence')
        self.assertEqual(code,2);self.assertFalse(r['completed'])
        self.assertFalse(r['feedback_sequence_advanced'])

    def test_connected_hand_rejected_before_any_send(self):
        code,r,sent=self.run_ros(send=True,failure='connected_hand')
        self.assertEqual(code,2);self.assertEqual(sent,[])

    def test_faults_do_not_report_success(self):
        for failure in ['position','gain','stale','no_acceptance']:
            with self.subTest(failure=failure):
                code,r,sent=self.run_ros(send=True,failure=failure)
                self.assertEqual(code,2);self.assertFalse(r['completed'])
                self.assertFalse(r['acceptance_confirmed_by_gain_transition'])
                self.assertTrue(sent)
                self.assertTrue(all(all(msg.arm_pos[i]==BASE[i] for i in range(14) if i!=3) for msg in sent))

    def test_none_with_retained_hand_data_rejected(self):
        h=S(left_hand_type=S(value=0),right_hand_type=S(value=0),left_hands=[1],right_hands=[])
        with self.assertRaises(ValueError):m.check_hand((1.,h),1.01)

if __name__=='__main__':unittest.main()
