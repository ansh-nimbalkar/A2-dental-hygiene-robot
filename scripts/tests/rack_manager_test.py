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
from dental_tool_control.rack_manager import RackManager,OperationCancelled,TransitPlanRejected
from rclpy.action import GoalResponse

def completed(value):
    future=Future();future.set_result(value);return future


class RackReturnTest(unittest.TestCase):
    def setup_manager(self, fault='', servo_success=True):
        m=RackManager.__new__(RackManager)
        m.coarse_installed=False;m.state='attached';m.stable=True;m.pose_mode='preset';m.ready=True;m.busy=True
        m.perception_detail='';m.perception_detail_at=0.;m.pose_rejection='';m.last_stamp=0
        m.use_rack_gripper=False;m.release_clearance=.003;m.approach_distance=.100
        m.locked=False;m.allowed=True;m.localised=True;m.releasing=False;m.close_started=False
        m.cancel_requested=False;m.active_motion=None;m.active_servo=None;m.motion_pending=False;m.servo_pending=False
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
        accepted=S(accepted=True,get_result_async=lambda:completed(S(result=S(success=servo_success,message='ACK mismatch'))))
        m.servo=S(send_goal_async=lambda g:accepted)
        m.wait=lambda f,*a:f.result() if isinstance(f,Future) else f
        h=Mock();m.phase=Mock()
        return m,h,moves
    @patch('dental_tool_control.rack_manager.time.sleep')
    def test_complete_return(self,_):
        m,h,moves=self.setup_manager();r=m.deposit(h)
        self.assertTrue(r.success);self.assertEqual(moves,['view','ompl','rack_insert','rack_retract'])
        self.assertEqual(m.state,'detached');self.assertFalse(m.locked);self.assertFalse(m.busy)
        m.model.assert_called_once_with(False);h.succeed.assert_called_once()
    @patch('dental_tool_control.rack_manager.time.sleep')
    def test_release_above_rim_uses_new_empty_tool_goal(self,_):
        m,h,moves=self.setup_manager();waypoints=[];original=m.move
        def record(t,kind='ompl'):waypoints.append((kind,t.copy()));original(t,kind)
        m.move=record;m.servo.send_goal_async=Mock(return_value=S(accepted=True,get_result_async=lambda:completed(S(result=S(success=True)))))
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
        self.assertEqual(moves,['view']);m.model.assert_not_called()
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
        m,h,moves=self.setup_manager(fault='view');r=m.deposit(h)
        self.assertFalse(r.success);self.assertEqual(m.state,'attached');self.assertFalse(m.locked)
        m.model.assert_not_called()
    @patch('dental_tool_control.rack_manager.time.monotonic',return_value=100.)
    def test_fine_timeout_reports_recent_detector_rejection(self,_):
        m,h,moves=self.setup_manager();m.candidates=[]
        m.perception_status(S(data='RACK NOT VALID | Waiting for fresh exposure-time robot TF'))
        detail=m.acquisition_detail()
        self.assertIn('0/3 settled poses',detail)
        self.assertIn('exposure-time robot TF',detail)
        m.perception_detail_at=95.
        self.assertNotIn('Waiting for fresh exposure-time',m.acquisition_detail())
        self.assertIn('no recent rack detector status',m.acquisition_detail())
    def test_fine_timeout_distinguishes_pose_rejection_from_scatter(self):
        m,h,moves=self.setup_manager();m.candidates=[np.eye(4) for _ in range(3)]
        m.candidates[0][0,3]=-.002;m.candidates[2][0,3]=.002
        m.pose_rejection='Rack covariance exceeds 5 mm'
        detail=m.acquisition_detail()
        self.assertIn('XY spread 2.00 mm (limit 1.00 mm)',detail)
        self.assertIn('Rack covariance exceeds 5 mm',detail)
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
        m.servo.send_goal_async=Mock(side_effect=lambda goal:events.append('servo '+goal.tool_id) or S(accepted=True,get_result_async=lambda:completed(S(result=S(success=True)))))
        original=m.model
        m.model=Mock(side_effect=lambda attached:events.append('attach') or original(attached))
        self.assertTrue(m.pickup(h).success)
        self.assertEqual(moves,['view','ompl','rack_pick_insert','rack_pick_retract'])
        self.assertEqual(events,['Key UNLOCK','servo brush','attach'])
        self.assertEqual(m.state,'attached');self.assertFalse(m.locked)
    @patch('dental_tool_control.rack_manager.time.sleep')
    def test_pickup_opens_before_insertion_and_requests_lock_only_after_seating(self,_):
        m,h,moves=self.setup_manager();m.state='detached';m.coarse=None;m.parked=m.seat.copy()
        m.use_rack_gripper=True;m.key=Mock();m.rack_servo=Mock();events=[]
        m.bench=lambda client,data,label:events.append((label,data))
        original=m.move
        def move(t,kind='ompl'):
            original(t,kind);events.append(kind)
        m.move=move
        m.servo.send_goal_async=Mock(side_effect=lambda goal:events.append('servo '+goal.tool_id) or S(accepted=True,get_result_async=lambda:completed(S(result=S(success=True)))))
        self.assertTrue(m.pickup(h).success)
        self.assertEqual(events,['view','ompl',('Key UNLOCK',False),('Rack OPEN',False),
                                 'rack_pick_insert','servo brush','rack_pick_retract'])
        m.model.assert_called_once_with(True)
    @patch('dental_tool_control.rack_manager.time.sleep')
    def test_pickup_open_failure_never_inserts_or_locks(self,_):
        m,h,moves=self.setup_manager();m.state='detached';m.coarse=None;m.parked=m.seat.copy()
        m.use_rack_gripper=True;m.key=Mock();m.rack_servo=Mock()
        def bench(client,data,label):
            if label=='Rack OPEN':raise RuntimeError('Rack OPEN ACK failed')
        m.bench=bench;m.servo.send_goal_async=Mock()
        self.assertFalse(m.pickup(h).success)
        self.assertEqual(moves,['view','ompl']);m.servo.send_goal_async.assert_not_called()
        m.model.assert_not_called();self.assertEqual(m.state,'unknown')
    @patch('dental_tool_control.rack_manager.time.sleep')
    def test_pickup_cancel_after_insertion_never_requests_clamp_lock_or_lift(self,_):
        m,h,moves=self.setup_manager();m.state='detached';m.coarse=None;m.parked=m.seat.copy()
        m.use_rack_gripper=True;m.key=Mock();m.rack_servo=Mock();m.bench=Mock()
        original=m.move
        def move(t,kind='ompl'):
            original(t,kind)
            if kind=='rack_pick_insert':m.cancel_requested=True
        m.move=move;m.servo.send_goal_async=Mock()
        self.assertFalse(m.pickup(h).success)
        self.assertEqual(moves,['view','ompl','rack_pick_insert']);m.servo.send_goal_async.assert_not_called()
        self.assertEqual([call.args[1] for call in m.bench.call_args_list],[False,False])
        m.model.assert_not_called();h.canceled.assert_called_once()
    @patch('dental_tool_control.rack_manager.time.sleep')
    def test_pickup_bad_ack_never_attaches_or_lifts(self,_):
        m,h,moves=self.setup_manager(servo_success=False);m.state='detached';m.coarse=None;m.parked=m.seat.copy();m.parked[2,3]+=.003
        m.bench=Mock();m.key=Mock()
        self.assertFalse(m.pickup(h).success)
        m.model.assert_not_called();self.assertNotIn('rack_pick_retract',moves);self.assertEqual(m.state,'unknown')
    @patch('dental_tool_control.rack_manager.time.sleep')
    def test_pickup_insertion_fault_never_locks(self,_):
        m,h,moves=self.setup_manager(fault='rack_pick_insert');m.state='detached';m.coarse=None;m.parked=m.seat.copy();m.parked[2,3]+=.003
        m.use_rack_gripper=True;m.rack_servo=Mock();m.bench=Mock();m.key=Mock();m.servo.send_goal_async=Mock()
        self.assertFalse(m.pickup(h).success)
        m.servo.send_goal_async.assert_not_called();m.model.assert_not_called();self.assertEqual(m.state,'unknown')
        self.assertEqual([call.args[1] for call in m.bench.call_args_list],[False,False])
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
        m.move=lambda t,kind:goals.append(t.copy())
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
        m.buf=S(lookup_transform=lookup);goals=[];m.move=lambda t,kind:goals.append(t)
        before=m.seat.copy()
        for pickup in [True,False]:
            m.survey(h,pickup=pickup)
            np.testing.assert_allclose(goals[-1][:2,0],current[:2,0],atol=1e-12)
        np.testing.assert_allclose(m.seat,before,atol=1e-12)
        self.assertEqual(m.acquire.call_count,2)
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
        for mode in ['colour_edges','yolo']:
            with self.subTest(mode=mode):
                m,h,moves=self.setup_manager();m.pose_mode=mode;m.candidates=[];m.last_stamp=0;m.table_z=0.;m.stable=False
                m.table=np.eye(4);m.size=np.array([1.6,1.4,.06]);m.cfg={'bounds_min_m':[-.041,-.070,0.],'bounds_max_m':[.074,.070,.1]}
                m.get_clock=lambda:S(now=lambda:S(nanoseconds=10_100_000_000));m.move_rack=Mock()
                for i in range(3):
                    msg=PoseWithCovarianceStamped();msg.header.frame_id='base_link';msg.header.stamp.sec=10;msg.header.stamp.nanosec=i*1000
                    msg.pose.pose.position.x=.5;msg.pose.pose.position.y=.1;msg.pose.pose.orientation.w=1.
                    m.observe(msg)
                    if i<2:self.assertFalse(m.stable);m.move_rack.assert_not_called()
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
    def test_preset_coarse_keeps_exact_scene_geometry_for_repeat_cycles(self):
        m,h,moves=self.setup_manager();m.busy=False
        m.install_coarse_obstacle=Mock()
        response=m.coarse_request(S(),S(success=False,message=''))
        self.assertTrue(response.success)
        np.testing.assert_allclose(m.coarse,m.rack[:3,3])
        m.install_coarse_obstacle.assert_not_called()
        m.search_region.assert_called_with(m.coarse)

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
        terminal=Future();late=Mock(accepted=True);late.get_result_async.return_value=terminal;pending.set_result(late)
        late.cancel_goal_async.assert_called_once();self.assertTrue(m.close_started)
        self.assertTrue(m.motion_pending)
        terminal.set_result(S(result=S(success=False)))
        self.assertFalse(m.motion_pending)
    def test_manual_preparation_updates_both_software_states_without_servo_commands(self):
        for attached in [True,False,True]:
            m,h,moves=self.setup_manager();m.busy=False;m.assume=Mock()
            m.assume.wait_for_service.return_value=True;m.assume.call_async.return_value=S(success=True)
            m.servo=Mock();m.key=Mock();m.rack_servo=Mock()
            response=m.prepare_cycle(S(data=attached),S(success=False,message=''))
            self.assertTrue(response.success,response.message)
            self.assertEqual(m.assume.call_async.call_args.args[0].data,attached)
            m.model.assert_called_once_with(attached)
            self.assertEqual(m.state,'attached' if attached else 'detached')
            m.servo.send_goal_async.assert_not_called();m.key.call_async.assert_not_called();m.rack_servo.call_async.assert_not_called()
    def test_manual_preparation_cannot_override_a_pending_stop_or_servo(self):
        for flag in ['busy','motion_pending','servo_pending']:
            m,h,moves=self.setup_manager();m.busy=False;setattr(m,flag,True);m.assume=Mock()
            response=m.prepare_cycle(S(data=True),S(success=False,message=''))
            self.assertFalse(response.success);m.assume.call_async.assert_not_called();m.model.assert_not_called()
    @patch('dental_tool_control.rack_manager.rclpy.ok',return_value=True)
    def test_cancel_return_stops_active_motion_before_terminal_and_skips_servos(self,_):
        import threading
        m,h,moves=self.setup_manager();m.move=RackManager.move.__get__(m);m.wait=RackManager.wait.__get__(m)
        result=Future();accepted=S(accepted=True,get_result_async=lambda:result)
        def cancel():
            if not result.done():result.set_result(S(result=S(success=False,executed=False,message='cancelled')))
            return completed(S())
        accepted.cancel_goal_async=Mock(side_effect=cancel)
        timer=[]
        def send(*args,**kwargs):
            t=threading.Timer(.05,lambda:m.cancel(h));timer.append(t);t.start()
            return completed(accepted)
        m.motion=S(send_goal_async=send);m.bench=Mock();m.select_servo=Mock();h.is_cancel_requested=True
        response=m.deposit(h)
        for t in timer:t.join()
        self.assertFalse(response.success);h.canceled.assert_called_once()
        accepted.cancel_goal_async.assert_called();self.assertTrue(result.done());self.assertFalse(m.motion_pending)
        m.bench.assert_not_called();m.select_servo.assert_not_called();m.model.assert_not_called()
    def test_cancel_before_a_tool_step_never_dispatches_it(self):
        m,h,moves=self.setup_manager();m.cancel_requested=True;m.key=Mock()
        with self.assertRaises(OperationCancelled):RackManager.bench(m,m.key,False,'key')
        m.key.assert_not_called()
    def test_unknown_state_never_dispatches_motion(self):
        m,h,moves=self.setup_manager();m.move=RackManager.move.__get__(m);m.state='unknown';m.motion=Mock()
        with self.assertRaisesRegex(RuntimeError,'unknown'):m.move(np.eye(4))
        m.motion.send_goal_async.assert_not_called()
    def test_replans_a_rejected_transit_once_before_any_execution(self):
        m,h,moves=self.setup_manager()
        rejected=S(success=False,planned=False,executed=False,message='Trajectory rejected: Excessive cumulative transit joint travel')
        m._move_once=Mock(side_effect=[rejected,S(success=True,executed=True)])
        RackManager.move(m,np.eye(4))
        self.assertEqual(m._move_once.call_count,2)
    def test_transit_replanning_remains_bounded(self):
        m,h,moves=self.setup_manager()
        m._move_once=Mock(return_value=S(success=False,planned=False,executed=False,message='Trajectory rejected: joint travel'))
        with self.assertRaisesRegex(RuntimeError,'joint travel'):RackManager.move(m,np.eye(4))
        self.assertEqual(m._move_once.call_count,2)
    def test_never_retries_execution_failures_or_close_insertions(self):
        for kind,planned,executed,message in [
            ('ompl',True,False,'Trajectory rejected: execution preflight'),
            ('ompl',True,True,'controller stopped'),
            ('ompl',False,False,'Execution blocked: missing scene'),
            ('rack_insert',False,False,'Trajectory rejected: collision'),
            ('rack_pick_insert',False,False,'Trajectory rejected: collision')]:
            m,h,moves=self.setup_manager()
            m._move_once=Mock(return_value=S(success=False,planned=planned,executed=executed,message=message))
            with self.assertRaises(RuntimeError):RackManager.move(m,np.eye(4),kind)
            m._move_once.assert_called_once()
    def test_cancellation_prevents_a_second_planning_attempt(self):
        m,h,moves=self.setup_manager()
        def reject(*args):
            m.cancel_requested=True
            return S(success=False,planned=False,executed=False,message='Trajectory rejected: joint travel')
        m._move_once=Mock(side_effect=reject)
        with self.assertRaises(OperationCancelled):RackManager.move(m,np.eye(4))
        m._move_once.assert_called_once()
    @patch('dental_tool_control.rack_manager.time.sleep')
    def test_survey_requests_heading_comparison_and_never_retries_an_executed_fault(self,_):
        m,h,moves=self.setup_manager();m.coarse=None;targets=[]
        def move(target,kind='ompl'):
            targets.append((target.copy(),kind))
            raise RuntimeError('controller stopped')
        m.move=move;seat=m.seat.copy()
        with self.assertRaisesRegex(RuntimeError,'controller stopped'):m.survey(h)
        self.assertEqual(len(targets),1);self.assertEqual(targets[0][1],'view')
        np.testing.assert_allclose(m.seat,seat)
        m.acquire.assert_not_called();self.assertFalse(m.locked)


if __name__=='__main__':unittest.main()
