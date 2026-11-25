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
        m.coarse_installed=False;m.state='attached';m.stable=True;m.pose_mode='preset';m.ready=True;m.busy=True
        m.use_rack_gripper=False;m.release_clearance=.003;m.approach_distance=.100
        m.locked=False;m.allowed=True;m.localised=True;m.releasing=False;m.close_started=False
        import threading
        m.mutex=threading.RLock();m.rack=np.eye(4);m.rack[:3,3]=[.35,-.23,0]
        m.seat=np.eye(4);m.seat[:3,3]=[.00985,0,.187]
        transform=S(translation=S(x=0.,y=0.,z=0.),rotation=S(x=0.,y=0.,z=0.,w=1.))
        m.buf=S(lookup_transform=lambda *a:S(transform=transform))
        m.get_logger=lambda:Mock();m.lock_pub=Mock();m.state_pub=Mock();m.acquire=Mock()
        m.search_region=Mock();m.get_parameter=lambda _:S(value=.40)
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
    def test_spacer_release_pose_preserves_three_mm_rim_clearance(self,_):
        m,h,moves=self.setup_manager();m.seat[2,3]+=.0056;targets=[];original=m.move
        def record(t,kind='ompl'):targets.append((kind,t.copy()));original(t,kind)
        m.move=record;self.assertTrue(m.deposit(h).success)
        release=next(t for kind,t in targets if kind=='rack_insert')
        self.assertAlmostEqual(release[2,3],.1956)
    @patch('dental_tool_control.rack_manager.time.sleep')
    def test_rack_open_failure_stops_before_insertion(self,_):
        m,h,moves=self.setup_manager();m.use_rack_gripper=True
        m.rack_servo=S(wait_for_service=lambda **kw:True,call_async=lambda _:S(success=False,message='injected rack failure'))
        self.assertFalse(m.deposit(h).success)
        self.assertEqual(moves,['ompl']);m.model.assert_not_called()
    @patch('dental_tool_control.rack_manager.time.sleep')
    def test_rack_remains_clamped_after_empty_withdrawal(self,_):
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
        self.assertNotIn('hold',events)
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
    @patch('dental_tool_control.rack_manager.time.sleep')
    def test_pickup_attaches_only_after_lock_ack_and_opens_rack(self,_):
        m,h,moves=self.setup_manager();m.state='detached';m.coarse=None;m.parked=m.seat.copy();m.parked[2,3]+=.003
        events=[];m.bench=lambda client,data,label:events.append(label);m.key=Mock()
        m.servo.send_goal_async=Mock(side_effect=lambda goal:events.append('servo '+goal.tool_id) or S(accepted=True,get_result_async=lambda:S(result=S(success=True))))
        original=m.model
        m.model=Mock(side_effect=lambda attached:events.append('attach') or original(attached))
        self.assertTrue(m.pickup(h).success)
        self.assertEqual(moves,['ompl','ompl','rack_pick_insert','rack_pick_retract'])
        self.assertEqual(events,['Key UNLOCK','servo brush','attach'])
        self.assertEqual(m.state,'attached');self.assertFalse(m.locked)
    @patch('dental_tool_control.rack_manager.time.sleep')
    def test_pickup_bad_ack_never_attaches_or_lifts(self,_):
        m,h,moves=self.setup_manager(servo_success=False);m.state='detached';m.coarse=None;m.parked=m.seat.copy();m.parked[2,3]+=.003
        m.bench=Mock();m.key=Mock()
        self.assertFalse(m.pickup(h).success)
        m.model.assert_not_called();self.assertNotIn('rack_pick_retract',moves);self.assertEqual(m.state,'unknown')
    @patch('dental_tool_control.rack_manager.time.sleep')
    def test_pickup_insertion_fault_never_locks(self,_):
        m,h,moves=self.setup_manager(fault='rack_pick_insert');m.state='detached';m.coarse=None;m.parked=m.seat.copy();m.parked[2,3]+=.003
        m.bench=Mock();m.key=Mock();m.servo.send_goal_async=Mock()
        self.assertFalse(m.pickup(h).success)
        m.servo.send_goal_async.assert_not_called();m.model.assert_not_called();self.assertEqual(m.state,'unknown')
    def test_pickup_requires_parked_tool_and_coarse_target(self):
        m,h,moves=self.setup_manager();m.busy=False;m.coarse=None;m.pose_mode='yolo';m.state='detached'
        self.assertEqual(m.pick_goal(S(tool_id='brush')),GoalResponse.REJECT)
        m.coarse=np.array([.35,-.23,0.]);self.assertEqual(m.pick_goal(S(tool_id='brush')),GoalResponse.ACCEPT)
        m.busy=False;m.state='attached';self.assertEqual(m.pick_goal(S(tool_id='brush')),GoalResponse.REJECT)
    @patch('dental_tool_control.rack_manager.time.sleep')
    def test_survey_seeds_fresh_search_and_uses_configured_optical_height(self,_):
        from dental_perception.rack_geometry import matrix
        m,h,moves=self.setup_manager();m.coarse=np.array([.6,.15,0.]);m.get_parameter=lambda _:S(value=.42)
        camera=matrix([-.016,-.099,.025],[0,0,0,1])
        cad=matrix([0,0,.0498],[1,0,0,0])
        from dental_tool_control.rack_manager import pose
        def lookup(parent,child,stamp):
            p=pose(camera if child=='camera_color_optical_frame' else cad)
            return S(transform=S(translation=p.position,rotation=p.orientation))
        m.buf=S(lookup_transform=lookup);goals=[]
        m.move=lambda t:goals.append(t.copy())
        m.survey(h,pickup=True)
        m.search_region.assert_called_once_with(m.coarse)
        view=goals[0]@camera
        np.testing.assert_allclose(view[:3,3],[.6,.15,.42],atol=1e-12)
        np.testing.assert_allclose(view[:3,2],[0,0,-1],atol=1e-12)
        m.acquire.assert_called_once();self.assertTrue(m.locked)
    def test_invalid_survey_height_never_dispatches_motion(self):
        for height in [.3,.7,float('nan')]:
            m,h,moves=self.setup_manager();m.coarse=None;m.get_parameter=lambda _:S(value=height)
            with self.assertRaisesRegex(RuntimeError,'survey optical height'):m.survey(h)
            self.assertEqual(moves,[]);m.acquire.assert_not_called()
    @patch('dental_tool_control.rack_manager.time.sleep')
    def test_survey_preserves_current_camera_heading_without_changing_docking_axes(self,_):
        from dental_perception.rack_geometry import matrix
        from dental_tool_control.rack_manager import pose
        m,h,moves=self.setup_manager();m.coarse=np.array([.6,.15,0.])
        heading=1.1
        current=matrix([.5,.15,.69],[np.cos(heading/2),np.sin(heading/2),0,0])
        def lookup(parent,child,stamp):
            p=pose(current if parent=='base_link' else np.eye(4))
            return S(transform=S(translation=p.position,rotation=p.orientation))
        m.buf=S(lookup_transform=lookup);goals=[];m.move=lambda t:goals.append(t)
        before=m.seat.copy();m.survey(h,pickup=True)
        np.testing.assert_allclose(goals[0][:2,0],current[:2,0],atol=1e-12)
        np.testing.assert_allclose(m.seat,before,atol=1e-12)
    @patch('dental_tool_control.rack_manager.time.sleep')
    def test_pickup_and_return_use_same_rack_relative_orientation(self,_):
        from dental_perception.rack_geometry import matrix
        m,h,moves=self.setup_manager();m.state='detached';m.coarse=None;m.parked=m.seat.copy();m.parked[2,3]+=.003
        m.rack=matrix([.4,.1,0],[0,0,np.sin(.65),np.cos(.65)])
        m.bench=Mock();m.key=Mock();waypoints=[];original=m.move
        def move(t,kind='ompl'):waypoints.append((kind,t.copy()));original(t,kind)
        m.move=move
        self.assertTrue(m.pickup(h).success);m.busy=True
        self.assertTrue(m.deposit(h).success)
        pick=next(t for kind,t in waypoints if kind=='rack_pick_insert')
        returned=next(t for kind,t in waypoints if kind=='rack_insert')
        np.testing.assert_allclose(pick,returned,atol=1e-12)
        np.testing.assert_allclose(pick[:3,:3],m.rack[:3,:3],atol=1e-12)
    def test_coarse_detection_never_installs_a_docking_pose(self):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        m,h,moves=self.setup_manager();m.coarse=None;m.coarse_stamp=0;m.coarse_samples=[]
        m.table=np.eye(4);m.size=np.array([1.6,1.4,.06]);m.table_z=0.
        m.get_clock=lambda:S(now=lambda:S(nanoseconds=10100000000))
        m.move_rack=Mock()
        for index in range(3):
            msg=PoseWithCovarianceStamped();msg.header.frame_id='base_link';msg.header.stamp.sec=10;msg.header.stamp.nanosec=index*1000
            msg.pose.pose.position.x=.4+index*.001;msg.pose.pose.position.y=.1
            msg.pose.pose.orientation.w=1.;m.coarse_observation(msg)
        np.testing.assert_allclose(m.coarse,[.401,.1,0])
        m.move_rack.assert_not_called()
    def test_coarse_detection_outside_worktop_is_rejected(self):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        m,h,moves=self.setup_manager();m.coarse=None;m.coarse_stamp=0;m.coarse_samples=[]
        m.table=np.eye(4);m.size=np.array([1.6,1.4,.06]);m.table_z=0.
        m.get_clock=lambda:S(now=lambda:S(nanoseconds=10100000000))
        msg=PoseWithCovarianceStamped();msg.header.frame_id='base_link';msg.header.stamp.sec=10;msg.pose.pose.position.x=5.
        m.coarse_observation(msg);self.assertIsNone(m.coarse);self.assertEqual(m.coarse_samples,[])
    def test_colour_observations_update_the_same_workcell_pipeline(self):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        m,h,moves=self.setup_manager();m.pose_mode='colour';m.candidates=[];m.last_stamp=0;m.table_z=0.
        m.table=np.eye(4);m.size=np.array([1.6,1.4,.06]);m.cfg={'bounds_min_m':[-.041,-.070,0.],'bounds_max_m':[.074,.070,.1]}
        m.get_clock=lambda:S(now=lambda:S(nanoseconds=10_100_000_000));m.move_rack=Mock()
        for i in range(3):
            msg=PoseWithCovarianceStamped();msg.header.frame_id='base_link';msg.header.stamp.sec=10;msg.header.stamp.nanosec=i*1000
            msg.pose.pose.position.x=.5;msg.pose.pose.position.y=.1;msg.pose.pose.orientation.w=1.
            m.observe(msg)
        self.assertTrue(m.stable);m.move_rack.assert_called_once()
    @patch('dental_tool_control.rack_manager.time.monotonic',return_value=100.)
    def test_fine_acquisition_uses_fresh_yaw_despite_scene_deadband(self,_):
        from dental_perception.rack_geometry import matrix
        m,h,moves=self.setup_manager();m.pose_mode='yolo';m.candidates=[];m.last_stamp=0
        m.get_clock=lambda:S(now=lambda:S(nanoseconds=10000000000))
        m.move_rack=Mock();m.acquire=RackManager.acquire.__get__(m)
        def fresh(_):
            m.candidates=[matrix([.35,-.23,0],[0,0,np.sin(yaw/2),np.cos(yaw/2)]) for yaw in [.009,.010,.011]]
            m.stable=True;m.last_stamp=10000000001
        with patch('dental_tool_control.rack_manager.time.sleep',side_effect=fresh):m.acquire()
        final=m.move_rack.call_args.args[0]
        self.assertAlmostEqual(np.arctan2(final[1,0],final[0,0]),.010)
    def test_coarse_collision_box_covers_unknown_rack_yaw_and_is_removed_atomically(self):
        m,h,moves=self.setup_manager();m.cfg={'bounds_min_m':[-.041,-.070,0.],'bounds_max_m':[.074,.070,.1]}
        m.coarse=np.array([.5,.2,0.]);m.apply_scene=Mock()
        m.install_coarse_obstacle()
        coarse=m.apply_scene.call_args.args[0].world.collision_objects[0]
        self.assertEqual(coarse.id,'tool_rack_coarse');self.assertGreater(coarse.primitives[0].dimensions[0],.320)
        self.assertAlmostEqual(coarse.pose.position.z-.150/2,0.)
        self.assertTrue(m.coarse_installed)
        m.move_rack(np.eye(4))
        update=m.apply_scene.call_args.args[0].world.collision_objects
        self.assertEqual({o.id for o in update},{'tool_rack','tool_rack_coarse'})
        self.assertEqual(next(o for o in update if o.id=='tool_rack_coarse').operation,coarse.REMOVE)
        self.assertFalse(m.coarse_installed)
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
