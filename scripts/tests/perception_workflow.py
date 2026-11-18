#!/usr/bin/env python3
"""Isolated synthetic RGB-D regression. Default mocks motion; --moveit uses UR fake hardware.

Starts and stops its own processes on localhost domain 96. Never starts real hardware.
Run from the repository root after building/sourcing the workspace.
"""
import argparse
import copy
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import threading
import time

os.environ.update(ROS_DOMAIN_ID="96", ROS_LOCALHOST_ONLY="1")
os.environ.setdefault("ROS_LOG_DIR", "/tmp/dental-perception-regression-ros")
# The OpenCV wheel changes Qt/plugin and library paths during import. Native
# ROS children (especially RViz) must inherit the original shell environment.
CHILD_ENV = os.environ.copy()
# A terminal opened by Snap VS Code can also inject incompatible GTK/GIO modules
# into a system Qt application. Preserve ordinary native paths.
for variable in ("GTK_PATH", "GTK_EXE_PREFIX", "GTK_IM_MODULE_FILE", "GIO_MODULE_DIR",
                 "GDK_PIXBUF_MODULE_FILE", "GDK_PIXBUF_MODULEDIR"):
    if "/snap/" in CHILD_ENV.get(variable, ""):
        CHILD_ENV.pop(variable)
import cv2
import numpy as np
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rclpy.time import Time
from dental_interfaces.action import MoveToPose, RunCycle, InspectTeeth
from dental_interfaces.srv import SelectTarget
from dental_interfaces.msg import DentalFindingArray, JawTracking
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from std_srvs.srv import SetBool
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from visualization_msgs.msg import MarkerArray
from dental_bringup.simulation_cameras import SyntheticCameras, matrix, transform_message

ROOT = Path(__file__).resolve().parents[2]
DESCRIPTION = ROOT / "src/dental_description"


class Fixture(SyntheticCameras):
    def __init__(self, moveit):
        super().__init__(use_robot_tf=moveit, node_name="synthetic_dental_fixture")
        self.scene, self.moves = {}, []
        self.scenario, self.fail_next = "clean", False
        self.applied, self.stable, self.red, self.findings = None, False, [], None
        self.tracking = None
        self.localisation_preview, self.inspection_preview = None, None
        self.scene_moves, self.hold_next, self.holding, self.cancel_seen = 0, False, False, False
        # Keep assertions/clients separate from the camera's mutually exclusive rendering callback.
        self.monitor=Node("dental_regression_observer")
        self.monitor_group=ReentrantCallbackGroup()
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subs = [self.monitor.create_subscription(PoseStamped, "/dental/workcell/jaw_pose", self.accept_jaw, qos, callback_group=self.monitor_group),
                     self.monitor.create_subscription(Bool, "/dental/workcell/jaw_stable", lambda m: setattr(self, "stable", m.data), qos, callback_group=self.monitor_group),
                     self.monitor.create_subscription(MarkerArray, "/dental/perception/blemishes", lambda m: setattr(self, "red", m.markers), qos, callback_group=self.monitor_group),
                     self.monitor.create_subscription(DentalFindingArray, "/dental/perception/findings", lambda m: setattr(self, "findings", m), 10, callback_group=self.monitor_group)]
        self.subs.extend([
            self.monitor.create_subscription(JawTracking, "/dental/perception/jaw_tracking",
                                     lambda m: setattr(self, "tracking", m), 10, callback_group=self.monitor_group),
            self.monitor.create_subscription(Image, "/dental/perception/localisation_overlay",
                                     lambda m: setattr(self, "localisation_preview", m), qos_profile_sensor_data, callback_group=self.monitor_group),
            self.monitor.create_subscription(Image, "/dental/perception/overlay",
                                     lambda m: setattr(self, "inspection_preview", m), qos_profile_sensor_data, callback_group=self.monitor_group)])
        if not moveit:
            group = ReentrantCallbackGroup()
            self.motion = ActionServer(self, MoveToPose, "/dental/motion/move_to_pose", self.move,
                                       cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group)
            self.get_service = self.create_service(GetPlanningScene, "/get_planning_scene", self.get_scene, callback_group=group)
            self.apply_service = self.create_service(ApplyPlanningScene, "/apply_planning_scene", self.apply_scene, callback_group=group)


    def accept_jaw(self, msg):
        self.applied = msg


    def get_scene(self, _, response):
        response.scene.world.collision_objects = list(self.scene.values())
        return response


    def apply_scene(self, request, response):
        for obj in request.scene.world.collision_objects:
            if obj.operation == obj.REMOVE:
                self.scene.pop(obj.id, None)
            elif obj.operation == obj.MOVE:
                if obj.id == "jaw_model": self.scene_moves += 1
                self.scene[obj.id].pose = obj.pose
            else:
                self.scene[obj.id] = copy.deepcopy(obj)
        response.success = True
        return response


    def move(self, goal):
        self.moves.append(copy.deepcopy(goal.request))
        result = MoveToPose.Result()
        if self.fail_next:
            self.fail_next = False
            result.message = "Injected planning failure"
            goal.abort(); return result
        if self.hold_next and len(self.moves)>1:
            self.hold_next, self.holding = False, True
            deadline = time.monotonic()+12
            while not goal.is_cancel_requested and time.monotonic() < deadline:
                time.sleep(.02)
            self.holding = False
            if goal.is_cancel_requested:
                self.cancel_seen = True
                result.message = "Held mock motion cancelled"
                goal.canceled(); return result
            result.message = "Held mock motion was not cancelled"
            goal.abort(); return result
        p = goal.request.target_pose.pose
        desired = matrix([p.position.x, p.position.y, p.position.z],
                         [p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w])
        if goal.request.execute:
            self.tool = desired
            tip = desired @ np.array([-.00985, 0, .2308, 1])
            if goal.request.planning_mode == "cartesian" and tip[2] < .05:
                self.near_visits += 1
                assert .034 < tip[2] < .039, f"TCP non-contact gap wrong: {tip}"
        result.success = result.planned = True
        result.executed = goal.request.execute
        result.message = "Mock motion verified"
        goal.succeed(); return result




def wait(future, seconds=30):
    end = time.monotonic()+seconds
    while not future.done() and time.monotonic() < end:
        time.sleep(.03)
    if not future.done():
        raise TimeoutError("ROS request timed out")
    return future.result()


def eventually(predicate, seconds=6):
    deadline=time.monotonic()+seconds
    while not predicate() and time.monotonic()<deadline: time.sleep(.05)
    assert predicate(), "Expected state did not settle"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--moveit", action="store_true")
    parser.add_argument("--rviz", action="store_true", help="Show the --moveit regression in RViz")
    parser.add_argument("--execution-disabled", action="store_true",
                        help="With --moveit, check the default plan-only workflow and all tooth hovers")
    args = parser.parse_args()
    if args.execution_disabled and not args.moveit:
        parser.error("--execution-disabled requires --moveit")
    if args.rviz and not args.moveit:
        parser.error("--rviz requires --moveit")
    processes = []
    logs = Path(tempfile.mkdtemp(prefix="dental-regression-"))
    print("Synthetic test logs:", logs, flush=True)

    def start(name, command):
        stream = (logs/(name+".log")).open("w")
        process = subprocess.Popen(command, cwd=ROOT, env=CHILD_ENV, stdout=stream,
                                   stderr=subprocess.STDOUT, start_new_session=True)
        processes.append((process, stream)); return process

    def stop(process):
        # Also stop descendants if a launcher exited before its child processes.
        try:
            os.killpg(process.pid, signal.SIGINT)
        except ProcessLookupError:
            return
        if process.poll() is None:
            try: process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL); process.wait()

    rclpy.init(args=[])
    probe = Node("synthetic_dental_isolation_check")
    deadline = time.monotonic()+3
    while time.monotonic() < deadline:
        rclpy.spin_once(probe, timeout_sec=.1)
    other_nodes = [name for name in probe.get_node_names() if name != probe.get_name()]
    probe.destroy_node()
    if other_nodes:
        rclpy.shutdown()
        raise RuntimeError(f"Domain 96 already contains nodes; no test started: {other_nodes}")
    node = Fixture(args.moveit)
    all_markers=node.markers[:]
    if not args.moveit:node.markers=all_markers[:2]
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    executor.add_node(node.monitor)
    def spin():
        try:
            executor.spin()
        except ExternalShutdownException:
            pass
    thread = threading.Thread(target=spin, daemon=True); thread.start()
    try:
        if args.moveit:
            workflow = start("workflow", ["ros2", "launch", "dental_bringup", "fake_workflow.launch.py",
                  "enable_perception:=true", "allow_fake_execution:="+str(not args.execution_disabled).lower(),
                  "launch_rviz:="+str(args.rviz).lower(), "ros_domain_id:=96", "jaw_secured:=true", "reliable_images:=true"])
        else:
            perception=start("perception", ["ros2", "run", "dental_perception", "perception_node", "--ros-args", "-p", "reliable_images:=true"])
            start("targets", ["ros2", "run", "dental_target_manager", "target_manager_node"])
            workcell=start("workcell", ["ros2", "run", "dental_workcell", "workcell_node", "--ros-args", "--params-file",
                 str(DESCRIPTION/"config/workcell.sim.yaml"), "-p", "enable_localization:=true", "-p", "jaw_secured:=true",
                 "-p", "maximum_occlusion_s:=3.0"])
            supervisor = start("supervisor", ["ros2", "run", "dental_supervisor", "supervisor_node", "--ros-args", "-p", "allow_execution_requests:=true"])
        cycle = ActionClient(node.monitor, RunCycle, "/dental/supervisor/run_cycle")
        assert cycle.wait_for_server(timeout_sec=60), "Supervisor unavailable"
        assert ActionClient(node.monitor,MoveToPose,"/dental/motion/move_to_pose").wait_for_server(timeout_sec=60)
        assert ActionClient(node.monitor,InspectTeeth,"/dental/perception/inspect").wait_for_server(timeout_sec=30)
        assert node.monitor.create_client(SetBool,"/dental/workcell/lock_jaw").wait_for_service(timeout_sec=30)
        assert node.monitor.create_client(SelectTarget,"/dental/targets/select").wait_for_service(timeout_sec=30)
        deadline = time.monotonic()+60
        time.sleep(3)
        print("Camera subscriber counts:", node.rgb_pub.get_subscription_count(), node.depth_pub.get_subscription_count(), flush=True)
        if not args.execution_disabled:
            # No separate world-fixed camera: the arm must first acquire the jaw.
            if not args.moveit:
                eventually(lambda:node.tracking is not None and node.tracking.marker_count==2)
                assert node.tracking.state==JawTracking.OCCLUDED and not node.stable
                node.tool[0,3]=-.3
                time.sleep(2.)
                assert not node.stable
                result=wait(wait(cycle.send_goal_async(RunCycle.Goal())).get_result_async(),30).result
                assert result.success and "Plan-only overview" in result.message and not node.stable,result
                node.markers=all_markers
            node.scenario="clean"
            acquired=wait(cycle.send_goal_async(RunCycle.Goal(execute=True)))
            assert acquired.accepted
            result=wait(acquired.get_result_async(),180).result
            assert result.success and result.treated_count==0,result
            print("PASS: unknown jaw -> overview camera move -> four-marker acquisition -> inspection",flush=True)
            eventually(lambda:node.applied is not None and node.stable,seconds=15)
            p=node.applied.pose.position
            assert np.linalg.norm([p.x-.54,p.y-.01,p.z])<.003,f"Wrong localised jaw: {p}"
        else:
            # The camera cannot visit overview; nominal tooth TFs still support planning.
            p=None
        scene_client = node.monitor.create_client(GetPlanningScene, "/get_planning_scene")
        assert scene_client.wait_for_service(timeout_sec=10)
        request = GetPlanningScene.Request(); request.components.components = 16
        objects = wait(scene_client.call_async(request)).scene.world.collision_objects
        assert len(objects) == 5, [o.id for o in objects]
        jaw = next(o for o in objects if o.id == "jaw_model")
        if not args.execution_disabled:
            assert np.linalg.norm([jaw.pose.position.x-p.x,jaw.pose.position.y-p.y,jaw.pose.position.z-p.z]) < 1e-6
        assert len(jaw.meshes[0].triangles) == 53152
        assert abs(jaw.mesh_poses[0].position.x) < 1e-9, "Jaw geometry root must carry absolute pose"
        print("PASS: wrist RGB-D -> grounded jaw scene MOVE -> tooth TF, five scene objects, v12 geometry", flush=True)

        if args.rviz:
            deadline = time.monotonic()+20
            while "rviz2_moveit" not in node.get_node_names() and time.monotonic() < deadline:
                time.sleep(.2)
            assert "rviz2_moveit" in node.get_node_names(), f"RViz failed to start; inspect {logs/'workflow.log'}"
            print("PASS: RViz started", flush=True)
            deadline = time.monotonic()+10
            while time.monotonic() < deadline:
                endpoints = node.get_subscriptions_info_by_topic("/dental/perception/blemishes")
                if any(e.node_name == "rviz2_moveit" for e in endpoints):
                    break
                time.sleep(.2)
            assert any(e.node_name == "rviz2_moveit" for e in endpoints), "RViz is not subscribed to the blemish MarkerArray topic"
            print("PASS: RViz subscribes to dental blemish markers", flush=True)

        manual = ActionClient(node.monitor, MoveToPose, "/dental/supervisor/move_to_pose")
        assert manual.wait_for_server(timeout_sec=15)
        goal = MoveToPose.Goal()
        goal.target_pose.header.frame_id = "base_link"
        t = transform_message("base_link", "goal", node.tool, node.get_clock().now().to_msg()).transform
        goal.target_pose.pose.position.x = t.translation.x
        goal.target_pose.pose.position.y = t.translation.y
        goal.target_pose.pose.position.z = t.translation.z
        goal.target_pose.pose.orientation = t.rotation
        result = wait(wait(manual.send_goal_async(goal)).get_result_async(), 60).result
        assert result.success and result.planned and not result.executed, result
        goal.planning_mode = "invalid"
        result = wait(wait(manual.send_goal_async(goal)).get_result_async(), 20).result
        if args.moveit: assert not result.success
        print("PASS: existing supervisor plan-only pose action", flush=True)

        if args.execution_disabled:
            for tooth in node.teeth:
                hover = MoveToPose.Goal()
                hover.target_pose.header.frame_id = tooth
                hover.target_pose.pose.position.z = .5
                hover.target_pose.pose.orientation.x = 1.
                hover.target_pose.pose.orientation.w = 0.
                result = wait(wait(manual.send_goal_async(hover)).get_result_async(), 60).result
                assert result.success and result.planned and not result.executed, (tooth, result)
            goal.execute = True; goal.planning_mode = ""
            assert not wait(manual.send_goal_async(goal)).accepted
            run = RunCycle.Goal(); run.execute = True
            assert not wait(cycle.send_goal_async(run)).accepted
            print("PASS: all ten tooth hover plans; execution disabled at supervisor/cycle", flush=True)
            return

        scenarios = ["persistent"] if args.moveit else ["clean", "clears", "persistent"]
        for scenario in scenarios:
            node.scenario, node.near_visits, node.moves = scenario, 0, []
            goal = RunCycle.Goal(); goal.execute = True
            phases = []
            handle = wait(cycle.send_goal_async(goal, feedback_callback=lambda m: phases.append(m.feedback.phase)))
            assert handle.accepted, "Cycle rejected"
            response = wait(handle.get_result_async(), 600)
            result = response.result
            print(scenario, result, flush=True)
            expected = {"clean":0, "clears":1, "persistent":3}[scenario]
            assert result.treated_count == expected, result
            assert result.success == (scenario != "persistent"), result
            if scenario == "persistent": assert "tooth_05" in result.message and "Unresolved" in result.message
            if not args.moveit:
                assert node.near_visits == expected
                assert [m.planning_mode for m in node.moves] == ["ompl","ompl"] + ["ompl","cartesian","cartesian","ompl"]*expected
            print("PASS:", scenario, "cycle and non-contact attempt bound", flush=True)

        assert any(m.action == m.ADD and m.color.r == 1. and m.color.a == 1. for m in node.red), "Missing red blemish marker"
        assert node.localisation_preview is not None and node.inspection_preview is not None, "Missing camera diagnostics"
        for preview in (node.localisation_preview, node.inspection_preview):
            pixels = np.frombuffer(preview.data, np.uint8).reshape(preview.height, preview.step)[:, :preview.width*3].reshape(preview.height, preview.width, 3)
            assert np.count_nonzero((pixels[:,:,1] > 120) & (pixels[:,:,0] < 100) & (pixels[:,:,2] < 100)) > 10, "Missing green marker/crown outlines"
        print("PASS: wrist ArUco and crown-region diagnostic images received", flush=True)
        selector = node.monitor.create_client(SelectTarget, "/dental/targets/select")
        request = SelectTarget.Request(); request.findings = copy.deepcopy(node.findings)
        selected = wait(selector.call_async(request))
        assert selected.success and selected.has_target and selected.target.header.frame_id == "base_link", selected
        point = selected.target.finding.position
        expected = node.jaw@np.r_[node.teeth["tooth_05"]["position_m"], 1]
        assert np.linalg.norm([point.x-expected[0],point.y-expected[1],point.z-expected[2]]) < .004
        assert selected.target.finding.surface_normal.z > .99
        request.excluded_tooth_ids = ["tooth_05"]
        selected = wait(selector.call_async(request)); assert selected.success and not selected.has_target
        request.excluded_tooth_ids = []; request.findings.header.stamp.sec -= 10
        assert not wait(selector.call_async(request)).success
        print("PASS: measured target/normal in base, exclusions, stale rejection, red RViz markers", flush=True)

        node.moves = []
        dry = RunCycle.Goal()
        result = wait(wait(cycle.send_goal_async(dry)).get_result_async(), 120).result
        assert result.success and result.treated_count == 0 and "Plan-only" in result.message
        if not args.moveit:
            assert len(node.moves) == 3 and node.moves[-1].cartesian_continuation.header.frame_id == "base_link"
            assert not any(m.execute for m in node.moves)
        print("PASS: plan-only checks use hypothetical continuation without executing or counting visits", flush=True)

        if args.moveit:
            apply = node.monitor.create_client(ApplyPlanningScene, "/apply_planning_scene")
            boundary = next(o for o in objects if o.id == "rear_safety_plane")
            remove = copy.deepcopy(boundary); remove.operation = remove.REMOVE
            change = ApplyPlanningScene.Request(); change.scene.is_diff = True
            change.scene.robot_state.is_diff = True; change.scene.world.collision_objects = [remove]
            assert wait(apply.call_async(change)).success
            current = node.buffer.lookup_transform("base_link", "tool0", Time()).transform
            goal = MoveToPose.Goal(); goal.execute = True
            goal.target_pose.header.frame_id = "base_link"
            goal.target_pose.pose.position.x = current.translation.x
            goal.target_pose.pose.position.y = current.translation.y
            goal.target_pose.pose.position.z = current.translation.z + .002
            goal.target_pose.pose.orientation = current.rotation
            result = wait(wait(manual.send_goal_async(goal)).get_result_async(), 30).result
            assert not result.success and not result.executed and "rear_safety_plane" in result.message, result
            boundary.operation = boundary.ADD; change.scene.world.collision_objects = [boundary]
            assert wait(apply.call_async(change)).success
            result = wait(wait(manual.send_goal_async(goal)).get_result_async(), 60).result
            assert result.success and result.executed, result
            print("PASS: missing boundary blocks fake execution, restored scene recovers", flush=True)
            blocked = copy.deepcopy(goal)
            blocked.cartesian_continuation = copy.deepcopy(goal.target_pose)
            blocked.cartesian_continuation.pose.position.z = .1  # Brush would be below the table.
            before = node.buffer.lookup_transform("base_link", "tool0", Time()).transform.translation
            result = wait(wait(manual.send_goal_async(blocked)).get_result_async(), 100).result
            after = node.buffer.lookup_transform("base_link", "tool0", Time()).transform.translation
            assert not result.success and not result.planned and not result.executed, result
            assert np.linalg.norm([before.x-after.x,before.y-after.y,before.z-after.z]) < .001
            print("PASS: blocked Cartesian continuation rejected before approach execution; arm unchanged", flush=True)
            raw_motion=ActionClient(node.monitor,MoveToPose,"/dental/motion/move_to_pose")
            assert raw_motion.wait_for_server(timeout_sec=10)
            current=node.buffer.lookup_transform("base_link","tool0",Time()).transform
            cancel_goal=MoveToPose.Goal();cancel_goal.execute=True
            cancel_goal.target_pose.header.frame_id="base_link"
            cancel_goal.target_pose.pose.position.x=current.translation.x
            cancel_goal.target_pose.pose.position.y=current.translation.y
            cancel_goal.target_pose.pose.position.z=current.translation.z+.04
            cancel_goal.target_pose.pose.orientation=current.rotation
            cancel_phases=[]
            accepted=wait(raw_motion.send_goal_async(cancel_goal,
                feedback_callback=lambda m:cancel_phases.append(m.feedback.phase)))
            assert accepted.accepted
            eventually(lambda:"EXECUTING" in cancel_phases,seconds=60)
            time.sleep(.1)
            cancellation=wait(accepted.cancel_goal_async())
            assert cancellation.goals_canceling
            stopped=wait(accepted.get_result_async(),15)
            assert stopped.status==GoalStatus.STATUS_CANCELED and not stopped.result.success,stopped
            time.sleep(.5)
            a=node.buffer.lookup_transform("base_link","tool0",Time()).transform.translation
            time.sleep(.4)
            b=node.buffer.lookup_transform("base_link","tool0",Time()).transform.translation
            assert np.linalg.norm([a.x-b.x,a.y-b.y,a.z-b.z])<.001
            print("PASS: cancelling an executing fake-UR MoveIt goal stops the arm and returns CANCELED",flush=True)

        if not args.moveit:
            jaw_lock = node.monitor.create_client(SetBool, "/dental/workcell/lock_jaw")
            def lock_jaw(enabled):
                request = SetBool.Request(); request.data = enabled
                assert wait(jaw_lock.call_async(request)).success
            original_jaw=node.jaw.copy()
            moves_before=node.scene_moves
            for offset in (.0004,-.0004,0.):
                node.jaw[0,3]=original_jaw[0,3]+offset
                time.sleep(.6)
            assert node.stable and node.scene_moves==moves_before
            assert abs(node.applied.pose.position.z)<1e-10
            print("PASS: stationary submillimetre noise does not move the scene; jaw stays on table",flush=True)
            lock_jaw(True)
            frozen_x = node.scene["jaw_model"].pose.position.x
            node.jaw[0, 3] += .01
            time.sleep(1.5)
            assert not node.stable and node.scene["jaw_model"].pose.position.x == frozen_x
            assert not any(m.action==m.ADD for m in node.red), "Stale blemishes remain after jaw moved"
            lock_jaw(False)
            eventually(lambda:node.stable and abs(node.applied.pose.position.x-.55)<.003)
            node.jaw[0, 3] -= .01
            eventually(lambda:node.stable and abs(node.applied.pose.position.x-.54)<.003)
            lock_jaw(True); node.send_markers = False; time.sleep(1.5)
            assert node.stable, "Secured fixture should allow short marker occlusion"
            time.sleep(2.5)
            assert not node.stable, "Repeated occlusion must not extend the deadline"
            lock_jaw(False); node.send_markers = True
            eventually(lambda:node.stable)
            print("PASS: locked jaw shift/tracking loss invalidates stability without moving frozen geometry; unlock recovers", flush=True)
            node.send_markers=False
            eventually(lambda:not node.stable)
            node.send_markers=True
            eventually(lambda:node.stable)
            print("PASS: tracking loss also invalidates an unlocked scene; settled reacquisition recovers",flush=True)
            lock_jaw(True);node.send_depth=False
            eventually(lambda:not node.stable,seconds=3)
            node.send_depth=True;time.sleep(1.5)
            assert not node.stable,"A locked camera fault must stay latched until cycle unlock"
            lock_jaw(False);eventually(lambda:node.stable)
            print("PASS: secured fixture never excuses RGB-D loss; locked faults remain latched",flush=True)
            render=node.render
            def out_of_range(camera_from_base):
                colour,depth=render(camera_from_base);depth[:]=np.nan
                return colour,depth
            lock_jaw(True);node.render=out_of_range
            eventually(lambda:not node.stable,seconds=3)
            node.render=render;lock_jaw(False);eventually(lambda:node.stable)
            lock_jaw(True);node.send_markers=False;node.render=out_of_range
            time.sleep(1.2)
            assert node.stable,"Fresh out-of-range images may coast only with an occluded secured fixture"
            node.render=render;node.send_markers=True
            eventually(lambda:node.applied is not None and node.stable and node.tracking.state==JawTracking.TRACKING)
            lock_jaw(False);eventually(lambda:node.stable)
            print("PASS: visible markers with bad depth stop; blind fresh out-of-range transit is bounded and reacquires",flush=True)
            markers=node.markers[:]
            lock_jaw(True);node.markers=markers[:2];time.sleep(1.)
            assert node.stable,"Valid partial visibility may use the bounded secured-fixture interval"
            node.jaw[0,3]+=.01
            eventually(lambda:not node.stable,seconds=3)
            node.jaw[0,3]-=.01;node.markers=markers;lock_jaw(False)
            eventually(lambda:node.stable)
            print("PASS: two visible markers still detect jaw displacement during a frozen pass",flush=True)
            node.hold_next,node.scenario,node.moves=True,"persistent",[]
            held=wait(cycle.send_goal_async(RunCycle.Goal(execute=True)))
            eventually(lambda:node.holding)
            node.jaw[0,3]+=.01
            cancelled=wait(held.get_result_async(),12).result
            assert not cancelled.success and node.cancel_seen and len(node.moves)==2, cancelled
            eventually(lambda:node.stable and abs(node.applied.pose.position.x-.55)<.003)
            node.jaw[0,3]-=.01
            eventually(lambda:node.stable and abs(node.applied.pose.position.x-.54)<.003)
            print("PASS: jaw motion cancels an active cycle waypoint before any further motion; unlocked scene reacquires",flush=True)
            # Check table-derived bounds independently of camera field of view.
            stop(perception)
            observations=node.create_publisher(PoseWithCovarianceStamped,"/dental/perception/jaw_pose",10)
            supported=copy.deepcopy(node.applied.pose);supported.position.y=.28
            def offer(pose,count=1,covariance=.00000625):
                for _ in range(count):
                    message=PoseWithCovarianceStamped();message.header.frame_id="base_link"
                    message.header.stamp=node.get_clock().now().to_msg();message.pose.pose=pose
                    for axis in range(3):message.pose.covariance[axis*7]=covariance
                    observations.publish(message);time.sleep(.5)
            offer(supported,count=3)
            eventually(lambda:node.stable and abs(node.applied.pose.position.y-.28)<.001)
            outside=copy.deepcopy(supported);outside.position.y=.35
            offer(outside,count=3);assert not node.stable
            floating=copy.deepcopy(supported);floating.position.z=.03
            offer(floating,count=3);assert not node.stable
            offer(supported,count=3,covariance=.001);assert not node.stable
            assert abs(node.scene["jaw_model"].pose.position.y-.28)<.001
            assert abs(node.scene["jaw_model"].pose.position.z)<1e-10
            perception=start("perception_reacquired",["ros2","run","dental_perception","perception_node","--ros-args","-p","reliable_images:=true"])
            eventually(lambda:node.stable and abs(node.applied.pose.position.y-.01)<.003)
            print("PASS: table-supported Y=.28 accepted; overhanging, floating and high-covariance poses rejected; geometry stays grounded",flush=True)
            node.fail_next, node.scenario, node.moves = True, "persistent", []
            goal = RunCycle.Goal(); goal.execute = True
            result = wait(wait(cycle.send_goal_async(goal)).get_result_async()).result
            assert not result.success and len(node.moves) == 1 and result.treated_count == 0
            print("PASS: planning failure stops all subsequent motions", flush=True)
            inspect = ActionClient(node.monitor, InspectTeeth, "/dental/perception/inspect")
            node.send_depth = False; time.sleep(.8)
            result = wait(wait(inspect.send_goal_async(InspectTeeth.Goal())).get_result_async(), 12).result
            assert not result.success and "fresh" in result.message
            print("PASS: missing depth fails inspection rather than reporting clean", flush=True)
            node.send_depth = True
            stop(supervisor)
            real_supervisor = start("real_gate", ["ros2", "run", "dental_supervisor", "supervisor_node", "--ros-args", "-p", "allow_execution_requests:=true", "-p", "robot_mode:=real"])
            time.sleep(3)
            assert not wait(cycle.send_goal_async(goal)).accepted
            print("PASS: assumed TCP/layout cannot authorize real autonomous execution", flush=True)
            stop(real_supervisor)
            start("workcell_gate", ["ros2", "run", "dental_supervisor", "supervisor_node", "--ros-args",
                  "-p", "allow_execution_requests:=true", "-p", "robot_mode:=real",
                  "-p", "brush_tip_calibrated:=true", "-p", "marker_layout_verified:=true"])
            time.sleep(3)
            assert not wait(cycle.send_goal_async(goal)).accepted
            print("PASS: provisional workcell cannot authorize a real autonomous cycle", flush=True)
            stop(workcell)
            node.monitor.destroy_client(jaw_lock)
            node.stable=False;node.applied=None
            start("strict_workcell",["ros2","run","dental_workcell","workcell_node","--ros-args",
                  "--params-file",str(DESCRIPTION/"config/workcell.sim.yaml"),
                  "-p","enable_localization:=true","-p","jaw_secured:=false"])
            jaw_lock=node.monitor.create_client(SetBool,"/dental/workcell/lock_jaw")
            assert jaw_lock.wait_for_service(timeout_sec=15)
            eventually(lambda:node.stable and node.applied is not None,seconds=15)
            lock_jaw(True);node.send_markers=False
            eventually(lambda:not node.stable,seconds=3)
            node.send_markers=True;lock_jaw(False);eventually(lambda:node.stable)
            print("PASS: strict visibility mode stops immediately on missing markers",flush=True)
        print("All synthetic regression checks passed. No physical hardware was used.", flush=True)
    except KeyboardInterrupt:
        print("Stopping synthetic workflow.", flush=True)
    except Exception:
        print("Last tracking:",node.tracking,"stable:",node.stable,flush=True)
        if not args.moveit:
            colour,depth=node.render(np.linalg.inv(node.tool@node.optical))
            cv2.imwrite(str(logs/"last_camera.png"),colour)
            print("Tool pose:",node.tool,flush=True)
        for path in logs.glob("*.log"):
            print("\n", path.name, "\n", path.read_text()[-5500:], flush=True)
        raise
    finally:
        for process, stream in reversed(processes): stop(process); stream.close()
        executor.shutdown(timeout_sec=3)
        rclpy.try_shutdown(); thread.join(timeout=3); node.monitor.destroy_node(); node.destroy_node()
        # Keep logs in /tmp for diagnosis, not in the repository.


if __name__ == "__main__":
    main()
