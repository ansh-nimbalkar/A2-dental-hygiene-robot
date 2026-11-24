#!/usr/bin/env python3
"""Fault injection at the tool-return boundary; no ROS nodes, network or hardware."""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as S
from unittest.mock import Mock,patch
from concurrent.futures import Future
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
for package in ['dental_perception','dental_tool_control']:sys.path.insert(0,str(ROOT/'src'/package))
from dental_tool_control.rack_manager import RackManager
from rclpy.action import GoalResponse


class RackReturnTest(unittest.TestCase):
    def setup_manager(self, fault='', servo_success=True):
        m=RackManager.__new__(RackManager)
        m.state='attached';m.stable=True;m.pose_mode='preset';m.ready=True;m.busy=True
        m.use_rack_gripper=False;m.release_clearance=.003;m.approach_distance=.100
        m.locked=False;m.allowed=True;m.localised=True;m.releasing=False;m.close_started=False
        import threading
        m.mutex=threading.RLock();m.rack=np.eye(4);m.rack[:3,3]=[.35,-.23,0]
        m.seat=np.eye(4);m.seat[:3,3]=[.00985,0,.187]
        transform=S(translation=S(x=0.,y=0.,z=0.),rotation=S(x=0.,y=0.,z=0.,w=1.))
        m.buf=S(lookup_transform=lambda *a:S(transform=transform))
        m.get_logger=lambda:Mock();m.lock_pub=Mock();m.state_pub=Mock();m.acquire=Mock()
        moves=[]
        def move(t,kind='ompl'):
            moves.append(kind)
            if kind.startswith('rack_'):m.close_started=True
            if fault==kind:raise RuntimeError('injected '+kind)
        m.move=move
        def model(attached):m.state='attached' if attached else 'detached'
        m.model=Mock(side_effect=model)
        accepted=S(accepted=True,get_result_async=lambda:S(result=S(success=servo_success,message='ACK mismatch')))
        m.servo=S(send_goal_async=lambda g:accepted)
        m.wait=lambda f,*a:f
        h=Mock();m.phase=Mock()
        return m,h,moves
    @patch('dental_tool_control.rack_manager.time.sleep')
    def test_complete_return(self,_):
        m,h,moves=self.setup_manager();r=m.deposit(h)
        self.assertTrue(r.success);self.assertEqual(moves,['ompl','ompl','rack_insert','rack_retract'])
        self.assertEqual(m.state,'detached');self.assertFalse(m.locked);self.assertFalse(m.busy)
        m.model.assert_called_once_with(False);h.succeed.assert_called_once()
    @patch('dental_tool_control.rack_manager.time.sleep')
    def test_release_above_rim_uses_new_empty_tool_goal(self,_):
        m,h,moves=self.setup_manager();waypoints=[];original=m.move
        def record(t,kind='ompl'):waypoints.append((kind,t.copy()));original(t,kind)
        m.move=record;m.servo.send_goal_async=Mock(return_value=S(accepted=True,get_result_async=lambda:S(result=S(success=True))))
        self.assertTrue(m.deposit(h).success)
        release=next(t for kind,t in waypoints if kind=='rack_insert')
        self.assertAlmostEqual(release[2,3],.190)
        self.assertEqual(m.servo.send_goal_async.call_args.args[0].tool_id,'none')
    @patch('dental_tool_control.rack_manager.time.sleep')
    def test_rack_open_failure_stops_before_insertion(self,_):
        m,h,moves=self.setup_manager();m.use_rack_gripper=True
        m.rack_servo=S(wait_for_service=lambda **kw:True,call_async=lambda _:S(success=False,message='injected rack failure'))
        self.assertFalse(m.deposit(h).success)
        self.assertEqual(moves,['ompl']);m.model.assert_not_called()
    @patch('dental_tool_control.rack_manager.time.sleep')
    def test_rack_remains_clamped_until_empty_withdrawal(self,_):
        m,h,moves=self.setup_manager();m.use_rack_gripper=True;events=[]
        original=m.move
        def move(t,kind='ompl'):events.append(kind);original(t,kind)
        m.move=move
        def open_rack(req):events.append('open');self.assertFalse(req.data);return S(success=True)
        def hold_rack(req):events.append('hold');return S(success=True)
        m.rack_servo=S(wait_for_service=lambda **kw:True,call_async=open_rack)
        m.rack_hold=S(call_async=hold_rack)
        self.assertTrue(m.deposit(h).success)
        self.assertLess(events.index('open'),events.index('rack_insert'))
        self.assertGreater(events.index('hold'),events.index('rack_retract'))
    @patch('dental_tool_control.rack_manager.time.sleep')
    def test_bad_servo_ack_never_withdraws(self,_):
        m,h,moves=self.setup_manager(servo_success=False);r=m.deposit(h)
        self.assertFalse(r.success);self.assertNotIn('rack_retract',moves)
        self.assertEqual(m.state,'unknown');self.assertTrue(m.locked);m.model.assert_not_called()
    @patch('dental_tool_control.rack_manager.time.sleep')
    def test_insertion_fault_never_releases(self,_):
        m,h,moves=self.setup_manager(fault='rack_insert');r=m.deposit(h)
        self.assertFalse(r.success);self.assertEqual(m.state,'unknown');self.assertTrue(m.locked)
        m.model.assert_not_called();self.assertNotIn('rack_retract',moves)
    @patch('dental_tool_control.rack_manager.time.sleep')
    def test_survey_fault_keeps_attached_state(self,_):
        m,h,moves=self.setup_manager(fault='ompl');r=m.deposit(h)
        self.assertFalse(r.success);self.assertEqual(m.state,'attached');self.assertFalse(m.locked)
        m.model.assert_not_called()
    @patch('dental_tool_control.rack_manager.time.sleep')
    def test_withdrawal_fault_requires_recovery(self,_):
        m,h,moves=self.setup_manager(fault='rack_retract');r=m.deposit(h)
        self.assertFalse(r.success);self.assertEqual(m.state,'unknown');self.assertTrue(m.locked)
        m.model.assert_called_once_with(False)
    def test_empty_or_unknown_arm_cannot_return(self):
        m,h,moves=self.setup_manager();m.busy=False
        for state in ['detached','unknown']:
            m.state=state;self.assertEqual(m.goal(S(tool_id='brush')),GoalResponse.REJECT)
        m.state='attached';self.assertEqual(m.goal(S(tool_id='brush')),GoalResponse.ACCEPT)
    def test_late_motion_acceptance_is_cancelled(self):
        m,h,moves=self.setup_manager();m.move=RackManager.move.__get__(m)
        pending=Future();m.motion=Mock();m.motion.send_goal_async.return_value=pending
        m.wait=Mock(side_effect=TimeoutError('late acceptance'))
        with self.assertRaises(TimeoutError):m.move(np.eye(4))
        late=Mock(accepted=True);pending.set_result(late)
        late.cancel_goal_async.assert_called_once();self.assertTrue(m.close_started)
    def test_unknown_state_never_dispatches_motion(self):
        m,h,moves=self.setup_manager();m.move=RackManager.move.__get__(m);m.state='unknown';m.motion=Mock()
        with self.assertRaisesRegex(RuntimeError,'unknown'):m.move(np.eye(4))
        m.motion.send_goal_async.assert_not_called()


if __name__=='__main__':unittest.main()
