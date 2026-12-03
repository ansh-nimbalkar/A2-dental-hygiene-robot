#!/usr/bin/env python3
"""Isolated synthetic RGB-D regression. Default mocks motion; --moveit uses UR fake hardware.

Starts and stops its own processes on an empty localhost domain (default 96).
Never starts real hardware.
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
from collections import deque
import time
import yaml

os.environ.update(ROS_DOMAIN_ID="96", ROS_LOCALHOST_ONLY="1")
os.environ.setdefault("ROS_LOG_DIR", "/tmp/dental-perception-regression-ros")
# The OpenCV wheel changes Qt/plugin and library paths during import. Native
# ROS children (especially RViz) must inherit the original shell environment.
CHILD_ENV = os.environ.copy()
CHILD_ENV['PYTHONUNBUFFERED']='1'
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
from rclpy.parameter import Parameter
from rcl_interfaces.srv import SetParameters
from dental_interfaces.action import MoveToPose, RunCycle, InspectTeeth, TreatTarget
from dental_interfaces.srv import SelectTarget
from dental_interfaces.msg import DentalFindingArray, JawTracking
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, WrenchStamped, Pose
from sensor_msgs.msg import Image, PointCloud2
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool,Trigger
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene, GetPositionFK, GetStateValidity
from moveit_msgs.msg import PlanningSceneComponents, CollisionObject
from visualization_msgs.msg import MarkerArray
from dental_bringup.simulation_cameras import SyntheticCameras, matrix, transform_message

ROOT = Path(__file__).resolve().parents[2]
DESCRIPTION = ROOT / "src/dental_description"


class Fixture(SyntheticCameras):
    def __init__(self, moveit):
        super().__init__(use_robot_tf=moveit, node_name="synthetic_dental_fixture",
                         jaw_localization="colour_edges" if moveit else "aruco")
        if not moveit:
            # Same synthetic FOV at 640x480: a 320x240 crown leaves fewer than
            # six distinct white samples around the ink in sparse-depth tests.
            # Set this before starting callbacks; no live profile/calibration switch.
            self.width,self.height,self.focal=640,480,600.
            self.k=np.array([[600.,0,320],[0,600.,240],[0,0,1.]])
            yy,xx=np.indices((480,640))
            self.rays=np.stack(((xx-320)/600.,(yy-240)/600.,np.ones_like(xx)),axis=2)
        # Independent physical fixture: closed arch faces CAD +Y, IDs 1/3
        # at the front, 0/2 at the rear, with every print upright on its
        # confirmed 3 mm disk above the table. Do not
        # derive this from detector YAML: that hid the incorrect lab rotations.
        self.markers = [(i, matrix([x, y, .003], [0., 0., 0., 1.]))
                        for i, x, y in ((0, -.0465, -.06835), (1, -.0465, .06835),
                                        (2, .0465, -.06835), (3, .0465, .06835))]
        self.force,self.inject_force=0.,False
        self.force_triggered_at=None
        self.brush_paths=[]
        self.depth_preview=None
        self.corrupt_tooth_depth=False
        self.sparse_crown_depth=False
        self.tf_delay_s=0.;self.tf_paused=False;self.pending_tf=deque()
        if not moveit:
            self.immediate_tf=self.dynamic.sendTransform
            self.dynamic.sendTransform=self.publish_robot_tf
        self.wrench_pub=self.monitor_force_publisher()
        self.scene, self.moves, self.scene_colours = {}, [], {}
        self.scenario, self.fail_next = "clean", False
        self.applied, self.stable, self.red, self.findings = None, False, [], None
        self.blemish_markers_seen=[]
        self.tracking = None
        self.locked,self.release_hold=False,False
        self.localisation_preview, self.inspection_preview, self.live_preview = None, None, None
        self.inspection_crown_preview=None
        self.scene_moves, self.hold_next, self.holding, self.cancel_seen = 0, False, False, False
        # Keep assertions/clients separate from the camera's mutually exclusive rendering callback.
        self.monitor=Node("dental_regression_observer")
        self.monitor_group=ReentrantCallbackGroup()
        self.unloaded_wrench=None
        self.default_wrench_sub=self.monitor.create_subscription(WrenchStamped,
            '/force_torque_sensor_broadcaster/ft_data',lambda m:setattr(self,'unloaded_wrench',m),
            qos_profile_sensor_data,callback_group=self.monitor_group)
        self.force_timer=self.monitor.create_timer(.02,self.send_wrench,callback_group=self.monitor_group)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subs = [self.monitor.create_subscription(PoseStamped, "/dental/workcell/jaw_pose", self.accept_jaw, qos, callback_group=self.monitor_group),
                     self.monitor.create_subscription(Bool, "/dental/workcell/jaw_stable", lambda m: setattr(self, "stable", m.data), qos, callback_group=self.monitor_group),
                     self.monitor.create_subscription(MarkerArray, "/dental/perception/blemishes", self.accept_markers, qos, callback_group=self.monitor_group),
                     self.monitor.create_subscription(DentalFindingArray, "/dental/perception/findings", lambda m: setattr(self, "findings", m), 10, callback_group=self.monitor_group)]
        self.subs.extend([
            self.monitor.create_subscription(Bool,"/dental/workcell/jaw_locked",
                lambda m:setattr(self,"locked",m.data),qos,callback_group=self.monitor_group),
            self.monitor.create_subscription(JawTracking, "/dental/perception/jaw_tracking",
                                     lambda m: setattr(self, "tracking", m), 10, callback_group=self.monitor_group),
            self.monitor.create_subscription(Image, "/dental/perception/localisation_overlay",
                                     self.accept_localisation, qos_profile_sensor_data, callback_group=self.monitor_group),
            self.monitor.create_subscription(Image, "/dental/perception/overlay",
                                     self.accept_inspection, qos_profile_sensor_data, callback_group=self.monitor_group)])
        self.subs.extend([
            self.monitor.create_subscription(PointCloud2,"/dental/perception/depth_cloud",
                lambda m:setattr(self,"depth_preview",m),qos_profile_sensor_data,callback_group=self.monitor_group),
            self.monitor.create_subscription(MarkerArray,"/dental/motion/brushing_path",
                lambda m:self.brush_paths.append(m) if any(x.action==x.ADD and x.type==x.LINE_STRIP for x in m.markers) else None,qos,callback_group=self.monitor_group),
            self.monitor.create_subscription(TreatTarget.Impl.FeedbackMessage,
                "/dental/motion/treat_target/_action/feedback",self.treat_feedback,10,callback_group=self.monitor_group)])
        if not moveit:
            group = ReentrantCallbackGroup()
            self.motion = ActionServer(self, MoveToPose, "/dental/motion/move_to_pose", self.move,
                                       cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=group)
            self.get_service = self.create_service(GetPlanningScene, "/get_planning_scene", self.get_scene, callback_group=group)
            self.apply_service = self.create_service(ApplyPlanningScene, "/apply_planning_scene", self.apply_scene, callback_group=group)


    def monitor_force_publisher(self):
        return self.create_publisher(WrenchStamped,"/dental/test/contact_wrench",qos_profile_sensor_data)

    def publish_robot_tf(self,message):
        # Deliver the original measured timestamp late; do not change camera
        # intrinsics, TF values or image stamps to fake synchronisation.
        if self.tf_paused:self.pending_tf.clear();return
        self.pending_tf.append((time.monotonic()+self.tf_delay_s,message))
        while self.pending_tf and (self.tf_delay_s==0. or self.pending_tf[0][0]<=time.monotonic()):
            self.immediate_tf(self.pending_tf.popleft()[1])

    def render(self,camera_from_base):
        image,depth=super().render(camera_from_base)
        if self.sparse_crown_depth:
            original=depth.copy()
            for tooth in self.teeth.values():
                pose=camera_from_base@self.jaw@matrix(tooth['position_m'],tooth['orientation_xyzw'])
                polygon=self.polygon(pose,.003)
                if polygon is None:continue
                mask=np.zeros(depth.shape,np.uint8)
                cv2.fillConvexPoly(mask,np.round(polygon).astype(np.int32),255)
                depth[mask>0]=0.
                points=np.array([[x,y,0.] for x in [-.002,0.,.002] for y in [-.002,0.,.002]])@pose[:3,:3].T+pose[:3,3]
                if np.min(points[:,2])<=0:continue
                pixels=cv2.projectPoints(points,np.zeros(3),np.zeros(3),self.k,np.zeros(5))[0].reshape(-1,2)
                for x,y in np.rint(pixels).astype(int):
                    if 0<=y<depth.shape[0] and 0<=x<depth.shape[1] and image[y,x].mean()>180:
                        depth[y,x]=original[y,x]
        if self.corrupt_tooth_depth:
            tooth=self.teeth["tooth_05"]
            pose=camera_from_base@self.jaw@matrix(tooth["position_m"],tooth["orientation_xyzw"])
            polygon=self.polygon(pose,.003)
            if polygon is not None:
                mask=np.zeros(depth.shape,np.uint8)
                cv2.fillConvexPoly(mask,np.round(polygon).astype(np.int32),255)
                depth[mask>0]+=.012
        return image,depth

    def send_wrench(self):
        m=WrenchStamped();m.header.stamp=self.get_clock().now().to_msg();m.header.frame_id="tool0_controller"
        m.wrench.force.z=10.+self.force  # Simulated unloaded sensor bias.
        self.wrench_pub.publish(m)

    def treat_feedback(self,message):
        if self.inject_force and message.feedback.phase=="BRUSHING":
            self.force_triggered_at=time.monotonic();self.force=5.

    def accept_jaw(self, msg):
        self.applied = msg

    def accept_markers(self,msg):
        self.red=msg.markers
        # Unlocking/relocalising clears the current display after a cycle.
        # Verify detection published red markers before that valid clear.
        self.blemish_markers_seen.extend(m for m in msg.markers if m.action==m.ADD)

    def accept_inspection(self,msg):
        self.inspection_preview=msg
        pixels=np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)[:,:msg.width*3].reshape(msg.height,msg.width,3)
        if np.count_nonzero((pixels[:,:,1]>120)&(pixels[:,:,0]<100)&(pixels[:,:,2]<100))>10:
            self.inspection_crown_preview=msg

    def accept_localisation(self,msg):
        self.localisation_preview=msg
        pixels=np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.step)[:,:msg.width*3].reshape(msg.height,msg.width,3)
        if not self.locked and self.tracking is not None and self.tracking.state==JawTracking.TRACKING:
            if np.count_nonzero((pixels[:,:,1]>120)&(pixels[:,:,0]<100)&(pixels[:,:,2]<100))>10:
                self.live_preview=msg


    def get_scene(self, _, response):
        response.scene.world.collision_objects = list(self.scene.values())
        response.scene.object_colors = list(self.scene_colours.values())
        return response


    def apply_scene(self, request, response):
        for colour in request.scene.object_colors:self.scene_colours[colour.id]=copy.deepcopy(colour)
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
            self.hold_next, self.holding, self.release_hold = False, True, False
            deadline = time.monotonic()+60
            while rclpy.ok() and not goal.is_cancel_requested and not self.release_hold and time.monotonic() < deadline:
                time.sleep(.02)
            self.holding = False
            if goal.is_cancel_requested:
                self.cancel_seen = True
                result.message = "Held mock motion cancelled"
                goal.canceled(); return result
            if not self.release_hold:
                result.message = "Held mock motion timed out"
                goal.abort(); return result
        p = goal.request.target_pose.pose
        desired = matrix([p.position.x, p.position.y, p.position.z],
                         [p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w])
        if goal.request.execute:
            self.tool = desired
            tip = desired @ np.r_[self.tool_from_brush[:3,3],1]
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


def verify_wrist_collisions(node):
    """Check actual MoveIt collision participation, not just URDF presence."""
    clients=[node.monitor.create_client(kind,name) for kind,name in (
        (GetPlanningScene,'/get_planning_scene'),(ApplyPlanningScene,'/apply_planning_scene'),
        (GetPositionFK,'/compute_fk'),(GetStateValidity,'/check_state_validity'))]
    scene_client,apply,fk,validity=clients
    for client in clients:assert client.wait_for_service(timeout_sec=15)
    request=GetPlanningScene.Request();request.components.components=0x3ff
    scene=wait(scene_client.call_async(request)).scene
    acm=scene.allowed_collision_matrix
    def allowed(a,b):
        return a in acm.entry_names and b in acm.entry_names and acm.entry_values[acm.entry_names.index(a)].enabled[acm.entry_names.index(b)]
    for a,b in [('dental_camera_mount','camera_link'),('dental_camera_mount','wrist_3_link'),
                ('dental_receiver_housing','dental_ee_cad_origin')]:assert allowed(a,b),(a,b)
    for link in ('camera_link','dental_camera_mount','dental_receiver_housing'):
        for other in ('wrist_2_link','upper_arm_link','tabletop','ceiling'):assert not allowed(link,other),(link,other)
    check=GetStateValidity.Request();check.group_name='ur_manipulator';check.robot_state=scene.robot_state
    baseline=wait(validity.call_async(check));assert baseline.valid,baseline
    request=GetPositionFK.Request();request.header.frame_id='base_link';request.robot_state=scene.robot_state
    request.fk_link_names=['camera_link','dental_camera_mount']
    frames=wait(fk.call_async(request)).pose_stamped
    raw=(DESCRIPTION/'meshes/wrist_camera/cam_mount.stl').read_bytes()
    vertices=np.frombuffer(raw,dtype=[('n','<f4',3),('v','<f4',(3,3)),('a','u2')],offset=84)['v']
    top=vertices[np.all(abs(vertices[:,:,2]-5)<.001,axis=1)].mean(axis=1)
    plate=top[np.argmin(np.linalg.norm(top[:,:2]-[65,30],axis=1))]/1000
    plate[2]=.0045  # Cross the STL surface; FCL meshes are triangle shells.
    for link,frame,local in zip(request.fk_link_names,frames,([-.00825,-.0175,0],plate)):
        p=frame.pose;root=matrix([p.position.x,p.position.y,p.position.z],
            [p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w])
        xyz=root@np.r_[local,1.]
        obstacle=CollisionObject(id='wrist_collision_probe');obstacle.header.frame_id='base_link'
        obstacle.operation=obstacle.ADD;obstacle.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[.004]*3)]
        p=Pose();p.orientation.w=1.;p.position.x=float(xyz[0]);p.position.y=float(xyz[1]);p.position.z=float(xyz[2])
        obstacle.primitive_poses=[p]
        change=ApplyPlanningScene.Request();change.scene.is_diff=True;change.scene.robot_state.is_diff=True
        change.scene.world.collision_objects=[obstacle]
        try:
            assert wait(apply.call_async(change)).success
            blocked=wait(validity.call_async(check));assert not blocked.valid,link
            assert any(link in (c.contact_body_1,c.contact_body_2) for c in blocked.contacts),blocked
        finally:
            obstacle.operation=obstacle.REMOVE;assert wait(apply.call_async(change)).success
    assert wait(validity.call_async(check)).valid
    print('PASS: camera body and CAD plate collide with world obstacles in the arm planning group; baseline restored',flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fixture-mat", action="store_true", help="Exercise the full tool-return cycle on a measured synthetic 3 mm support")
    parser.add_argument("--moveit", action="store_true")
    parser.add_argument("--domain-id",type=int,default=96,help="Isolated test domain (default 96); must contain no other nodes")
    parser.add_argument("--tool-return", action="store_true", help="Full persistent-blemish cycle then R11 deposit/release on fake hardware")
    parser.add_argument("--rgb-only",action="store_true",help="Verify full tool-return workflow with depth verification disabled and no depth stream")
    parser.add_argument("--procedures",action="store_true",help="Switch all three operator-prepared procedures without restarting fake hardware")
    parser.add_argument("--repeat-cycles",action="store_true",help="Verify the fixed three-second overview pause, automatic repeat and cancellation on fake hardware")
    parser.add_argument("--cancel-cycle",action="store_true",help="SIGINT the send_goal client during real fake-controller motion")
    parser.add_argument("--brushing", action="store_true",help="Contact strokes and synthetic force-stop checks on fake UR hardware")
    parser.add_argument("--position-only", action="store_true",help="Focused --brushing check with no wrench stream and one successful cleaning pass")
    parser.add_argument("--rehearsal",action="store_true",help="Full non-contact brushing rehearsal on fake UR hardware")
    parser.add_argument("--rviz", action="store_true", help="Show the --moveit regression in RViz")
    parser.add_argument("--execution-disabled", action="store_true",
                        help="With --moveit, check the default plan-only workflow and all tooth hovers")
    args = parser.parse_args()
    if not 0<=args.domain_id<=232:parser.error("--domain-id must be in 0..232")
    os.environ['ROS_DOMAIN_ID']=str(args.domain_id);CHILD_ENV['ROS_DOMAIN_ID']=str(args.domain_id)
    if args.tool_return and (not args.moveit or args.execution_disabled):
        parser.error("--tool-return requires --moveit with fake execution")
    if args.procedures and not args.tool_return:parser.error('--procedures requires --tool-return')
    if args.rgb_only and not args.tool_return:parser.error('--rgb-only requires --tool-return')
    if args.repeat_cycles and not args.tool_return:parser.error('--repeat-cycles requires --tool-return')
    if args.cancel_cycle and (not args.moveit or args.execution_disabled):parser.error('--cancel-cycle requires executing fake MoveIt')
    if args.execution_disabled and not args.moveit:
        parser.error("--execution-disabled requires --moveit")
    if args.rviz and not args.moveit:
        parser.error("--rviz requires --moveit")
    if args.brushing and (not args.moveit or args.execution_disabled):
        parser.error("--brushing requires --moveit with fake execution")
    if args.position_only and not args.brushing:parser.error('--position-only requires --brushing')
    if args.rehearsal and (not args.moveit or args.execution_disabled or args.brushing):
        parser.error("--rehearsal requires --moveit and cannot combine with --brushing/--execution-disabled")
    if args.fixture_mat and not args.tool_return:parser.error("--fixture-mat requires --tool-return")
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
        raise RuntimeError(f"Domain {args.domain_id} already contains nodes; no test started: {other_nodes}")
    node = Fixture(args.moveit)
    if args.rgb_only:node.send_depth=False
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
        eventually(lambda:node.unloaded_wrench is not None)
        unloaded=node.unloaded_wrench
        assert unloaded.header.frame_id=='tool0_controller'
        assert node.monitor.get_clock().now().nanoseconds-rclpy.time.Time.from_msg(unloaded.header.stamp).nanoseconds<250000000
        assert np.linalg.norm([unloaded.wrench.force.x,unloaded.wrench.force.y,unloaded.wrench.force.z])==0.
        print('PASS: normal simulation publishes a fresh neutral wrench for its positive force guard',flush=True)
        if args.moveit:
            options=[]
            if args.brushing:
                config=yaml.safe_load((ROOT/"src/dental_motion/config/brushing.yaml").read_text())
                config["motion"]["ros__parameters"].update({"brushing.maximum_force_n":2.,"brushing.wrench_topic":"/dental/test/contact_wrench"})
                config_path=logs/"virtual_brushing.yaml";config_path.write_text(yaml.safe_dump(config))
                options=["treatment_mode:=brush","brushing_config:="+str(config_path)]
            if args.rehearsal:options=["treatment_mode:=brush_rehearsal"]
            if args.tool_return:options += ["enable_tool_return:=true"]
            if args.rgb_only:options += ["depth_verification:=false"]
            if args.repeat_cycles:options += ["repeat_cycles:=true"]
            if args.fixture_mat:
                profile=yaml.safe_load((DESCRIPTION/"config/workcell.sim.yaml").read_text())
                scene=profile["dental_workcell"]["ros__parameters"]
                scene["object_ids"].append("fixture_mat")
                node.mat={"enabled":True,"geometry_type":"box","dimensions_m":[.60,.70,.003],
                          "position_m":[.50,-.05,.0015],"orientation_xyzw":[0.,0.,0.,1.]}
                scene["objects"]["fixture_mat"]=node.mat
                node.jaw[2,3]=.003
                path=logs/"mat_workcell.yaml";path.write_text(yaml.safe_dump(profile))
                options+=["workcell_config:="+str(path)]
            workflow = start("workflow", ["ros2", "launch", "dental_bringup", "fake_workflow.launch.py",
                  "enable_perception:=true", "allow_fake_execution:="+str(not args.execution_disabled).lower(),
                  "launch_rviz:="+str(args.rviz).lower(), "ros_domain_id:="+str(args.domain_id), "reliable_images:=true"]+options)
        else:
            # This legacy ArUco fixture is wider than the current tape layout.
            # Keep both its initial and relocated cards inside the mock camera;
            # the MoveIt/colour regression uses the taught lab overview unchanged.
            supervisor_config=yaml.safe_load((ROOT/"src/dental_perception/config/perception.yaml").read_text())
            supervisor_config["supervisor"]["ros__parameters"]["overview_position_m"][1]=.18
            supervisor_config_path=logs/"legacy_aruco_overview.yaml"
            supervisor_config_path.write_text(yaml.safe_dump(supervisor_config))
            perception_command=["ros2","run","dental_perception","perception_node","--ros-args",
                                "-p","reliable_images:=true","-p","jaw_localization:=aruco"]
            perception=start("perception",perception_command)
            start("targets", ["ros2", "run", "dental_target_manager", "target_manager_node"])
            start("workcell", ["ros2", "run", "dental_workcell", "workcell_node", "--ros-args", "--params-file",
                 str(DESCRIPTION/"config/workcell.sim.yaml"), "-p", "enable_localization:=true"])
            supervisor = start("supervisor", ["ros2", "run", "dental_supervisor", "supervisor_node", "--ros-args", "--params-file", str(supervisor_config_path), "-p", "allow_execution_requests:=true"])
        cycle = ActionClient(node.monitor, RunCycle, "/dental/supervisor/run_cycle")
        assert cycle.wait_for_server(timeout_sec=60), "Supervisor unavailable"
        assert ActionClient(node.monitor,MoveToPose,"/dental/motion/move_to_pose").wait_for_server(timeout_sec=60)
        assert ActionClient(node.monitor,InspectTeeth,"/dental/perception/inspect").wait_for_server(timeout_sec=30)
        assert node.monitor.create_client(SetBool,"/dental/workcell/lock_jaw").wait_for_service(timeout_sec=30)
        assert node.monitor.create_client(SelectTarget,"/dental/targets/select").wait_for_service(timeout_sec=30)
        deadline = time.monotonic()+60
        time.sleep(3)
        print("Camera subscriber counts:", node.rgb_pub.get_subscription_count(), node.depth_pub.get_subscription_count(), flush=True)
        if args.moveit:verify_wrist_collisions(node)
        if args.tool_return:
            states=[];phases=[]
            state_sub=node.monitor.create_subscription(String,"/dental/tools/attachment_state",lambda m:states.append(m.data),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
            eventually(lambda:states and states[-1]=='detached',seconds=30)
            brush=node.buffer.lookup_transform('tool0','dental_brush_tip',Time()).transform.translation
            np.testing.assert_allclose([brush.x,brush.y,brush.z],[-.00985,0.,.2208],atol=1e-6)
            if args.repeat_cycles:
                control=node.monitor.create_client(SetParameters,'/supervisor/set_parameters')
                assert control.wait_for_service(timeout_sec=10)
                def repeat_enabled(value):
                    reply=wait(control.call_async(SetParameters.Request(parameters=[Parameter('repeat_cycles',value=value).to_parameter_msg()])))
                    assert reply.results[0].successful,reply
                def observe_phase(message):phases.append((message.feedback.phase,time.monotonic(),message.feedback.treated_count))
                def seen(name):return any(p==name for p,_,_ in phases)
                def tcp():
                    t=node.buffer.lookup_transform('base_link','tool0',Time()).transform.translation
                    return np.array([t.x,t.y,t.z])
                # Graceful stop interrupts the overview pause without movement.
                node.scenario='clean'
                first=wait(cycle.send_goal_async(RunCycle.Goal(execute=True,procedure='dock_clean_undock'),feedback_callback=observe_phase))
                assert first.accepted
                completed=first.get_result_async()
                eventually(lambda:seen('CYCLE_COMPLETE_1') and seen('WAITING_AT_OVERVIEW'),seconds=240)
                fixed=tcp();time.sleep(.4)
                assert not completed.done() and np.linalg.norm(tcp()-fixed)<.001
                repeat_enabled(False)
                result=wait(completed,5).result
                assert result.success and 'after 1 completed cycles' in result.message,result
                assert not seen('STARTING_CYCLE_2')
                print('PASS: repeat mode parks the tool; disabling repeat interrupts the overview pause without motion',flush=True)
                # A normal unresolved outcome also repeats. Neither fixture
                # moves or disappears; no human-change handshake is needed.
                repeat_enabled(True);node.scenario='persistent';phases.clear()
                previous_jaw=node.jaw.copy()
                def repeat_feedback(message):
                    observe_phase(message)
                    if message.feedback.phase=='STARTING_CYCLE_2':node.scenario='clean'
                active=wait(cycle.send_goal_async(RunCycle.Goal(execute=True,procedure='dock_clean_undock'),feedback_callback=repeat_feedback))
                assert active.accepted
                completed=active.get_result_async()
                eventually(lambda:seen('CYCLE_COMPLETE_1') and seen('WAITING_AT_OVERVIEW'),seconds=300)
                assert any(p=='CYCLE_COMPLETE_1' and n==3 for p,_,n in phases),phases
                fixed=tcp();time.sleep(.4)
                assert not seen('STARTING_CYCLE_2') and not completed.done()
                # Busy ownership spans the waiting interval.
                manual=ActionClient(node.monitor,MoveToPose,'/dental/supervisor/move_to_pose')
                request=MoveToPose.Goal();request.target_pose.header.frame_id='base_link';request.target_pose.pose.orientation.w=1.
                assert not wait(manual.send_goal_async(request)).accepted
                assert np.linalg.norm(tcp()-fixed)<.001
                eventually(lambda:seen('STARTING_CYCLE_2'),seconds=8)
                pause_started=next(t for p,t,_ in phases if p=='WAITING_AT_OVERVIEW')
                restart=next(t for p,t,_ in phases if p=='STARTING_CYCLE_2')
                assert 2.8<=restart-pause_started<6.,(pause_started,restart)
                np.testing.assert_allclose(node.jaw,previous_jaw)
                eventually(lambda:seen('CYCLE_COMPLETE_2') and phases[-1][0]=='WAITING_AT_OVERVIEW',seconds=240)
                assert sum(p=='LOCKING_TOOL' for p,_,_ in phases)==2
                assert sum(p=='RELEASING_TOOL' for p,_,_ in phases)==2
                assert sum(p=='PREPARING_TOOL_STATE' for p,_,_ in phases)==1,'Automatic repeats must verify parked state, not adopt it again'
                assert states[-1]=='detached' and not completed.done()
                cancelled=wait(active.cancel_goal_async());assert cancelled.goals_canceling
                response=wait(completed,5);assert response.status==GoalStatus.STATUS_CANCELED,response
                fixed=tcp();time.sleep(.4)
                assert not seen('STARTING_CYCLE_3') and np.linalg.norm(tcp()-fixed)<.001
                repeat_enabled(False)
                check=wait(cycle.send_goal_async(RunCycle.Goal(execute=False)));assert check.accepted
                assert wait(check.get_result_async(),90).result.success
                print('PASS: unchanged fixtures repeat after a three-second stationary overview pause; unresolved stains park/repeat; cancellation releases ownership',flush=True)
                phases.clear()
                single=wait(cycle.send_goal_async(RunCycle.Goal(execute=True,procedure='dock_clean_undock'),feedback_callback=observe_phase))
                assert single.accepted
                result=wait(single.get_result_async(),240).result
                assert result.success and result.treated_count==0 and states[-1]=='detached',result
                assert not seen('CYCLE_COMPLETE_1') and not seen('STARTING_CYCLE_2')
                print('PASS: repeat disabled preserves the original one-shot pickup/clean/return action',flush=True)
                print('Repeat-cycle regression passed. No physical hardware was used.',flush=True)
                return
            if args.cancel_cycle:
                from signal import SIGINT
                moving=[];cancel_phases=[]
                observer=node.monitor.create_subscription(MoveToPose.Impl.FeedbackMessage,'/dental/motion/move_to_pose/_action/feedback',
                    lambda m:moving.append(m.feedback.phase),10,callback_group=node.monitor_group)
                cycle_observer=node.monitor.create_subscription(RunCycle.Impl.FeedbackMessage,'/dental/supervisor/run_cycle/_action/feedback',
                    lambda m:cancel_phases.append(m.feedback.phase),10,callback_group=node.monitor_group)
                cli=start('cancel_cli',['ros2','action','send_goal','/dental/supervisor/run_cycle','dental_interfaces/action/RunCycle','{execute: true}','--feedback'])
                eventually(lambda:'EXECUTING' in moving and 'Goal accepted with ID:' in (logs/'cancel_cli.log').read_text(),seconds=60)
                cli.send_signal(SIGINT);cli.wait(timeout=20)
                text=(logs/'cancel_cli.log').read_text()
                assert 'CANCELED' in text and 'Goal canceled.' in text,text
                def tcp():return node.buffer.lookup_transform('base_link','tool0',Time()).transform.translation
                before=tcp();time.sleep(.5);after=tcp()
                assert np.linalg.norm([before.x-after.x,before.y-after.y,before.z-after.z])<.001
                assert 'PICKING_TOOL' not in cancel_phases and states[-1]=='detached',cancel_phases
                node.monitor.destroy_subscription(observer);node.monitor.destroy_subscription(cycle_observer)
                print('PASS: Ctrl+C send_goal -> cycle cancellation -> fake controller stop; TCP stationary and no pickup/servo sequence follows',flush=True)
            # Acquisition failure must stop at overview, before touching a tool.
            node.send_markers=False
            missing=wait(cycle.send_goal_async(RunCycle.Goal(execute=True),feedback_callback=lambda m:phases.append(m.feedback.phase)))
            assert missing.accepted
            failed=wait(missing.get_result_async(),120).result
            assert not failed.success and 'No fresh settled jaw' in failed.message,failed
            assert 'PICKING_TOOL' not in phases and 'COARSE_LOCALISING_RACK' not in phases,phases
            assert states[-1]=='detached'
            node.send_markers=True;phases.clear()
            if args.cancel_cycle and (args.brushing or args.rehearsal):
                node.scenario='persistent';treat_phases=[]
                observer=node.monitor.create_subscription(TreatTarget.Impl.FeedbackMessage,'/dental/motion/treat_target/_action/feedback',
                    lambda m:treat_phases.append(m.feedback.phase),10,callback_group=node.monitor_group)
                interrupted=wait(cycle.send_goal_async(RunCycle.Goal(execute=True,procedure='clean_only')))
                assert interrupted.accepted
                eventually(lambda:('BRUSHING' in treat_phases or 'REHEARSING' in treat_phases),seconds=120)
                # Cancel during the initial slow descent while the simulated
                # tip is still clear. This exercises the dispatched-contact latch.
                time.sleep(.2)
                cancellation=wait(interrupted.cancel_goal_async());assert cancellation.goals_canceling
                response=wait(interrupted.get_result_async(),15)
                assert response.status==GoalStatus.STATUS_CANCELED and not response.result.success,response
                before=node.buffer.lookup_transform('base_link','tool0',Time()).transform.translation
                time.sleep(.4);after=node.buffer.lookup_transform('base_link','tool0',Time()).transform.translation
                assert np.linalg.norm([before.x-after.x,before.y-after.y,before.z-after.z])<.001
                assert not wait(cycle.send_goal_async(RunCycle.Goal(execute=True,procedure='clean_only'))).accepted
                recovery=node.monitor.create_client(Trigger,'/dental/supervisor/reset_after_stop')
                assert recovery.wait_for_service(timeout_sec=5)
                reply=wait(recovery.call_async(Trigger.Request()),10);assert reply.success,reply
                node.scenario='clean'
                restarted=wait(cycle.send_goal_async(RunCycle.Goal(execute=True,procedure='clean_only')));assert restarted.accepted
                result=wait(restarted.get_result_async(),180).result;assert result.success,result
                node.monitor.destroy_subscription(observer)
                print('PASS: dispatched brushing cancellation stops fake controller; contact latch blocks restart; stationary operator recovery permits another procedure without restarting nodes',flush=True)
            node.scenario='persistent'
            acquired=wait(cycle.send_goal_async(RunCycle.Goal(execute=True,procedure='dock_clean_undock' if args.cancel_cycle else ''),feedback_callback=lambda m:phases.append(m.feedback.phase)))
            assert acquired.accepted
            result=wait(acquired.get_result_async(),600).result
            assert not result.success and result.treated_count==3 and 'tool deposited' in result.message,result
            required=['MOVING_TO_OVERVIEW','LOCALISING_JAW','COARSE_LOCALISING_RACK','PICKING_TOOL',
                      'FINE_LOCALISING_RACK','INSERTING_EMPTY','LOCKING_TOOL','WITHDRAWING_TOOL',
                      'MOVING_TO_INSPECTION','INSPECTING','RETURNING_TOOL','FINE_LOCALISING_RACK',
                      'INSERTING_TOOL','RELEASING_TOOL','WITHDRAWING_EMPTY','RETURNING_TO_OVERVIEW']
            cursor=0
            for phase in required:
                assert phase in phases[cursor:],(phase,phases)
                cursor=phases.index(phase,cursor)+1
            assert 'RETURNING_TO_OVERVIEW_WITH_TOOL' not in phases,phases
            eventually(lambda:states[-1]=='detached')
            client=node.monitor.create_client(GetPlanningScene,'/get_planning_scene');req=GetPlanningScene.Request();req.components.components=0x3ff
            scene=wait(client.call_async(req)).scene
            assert not scene.robot_state.attached_collision_objects
            stored={o.id:o for o in scene.world.collision_objects}
            assert {'dental_tool_body','dental_tool_bristles'}<=stored.keys()
            assert abs(stored['dental_tool_bristles'].primitives[0].dimensions[0]-.010)<1e-9
            body=stored['dental_tool_body'];rack=stored['tool_rack']
            if args.fixture_mat:
                assert 'fixture_mat' in stored
                assert abs(stored['jaw_model'].pose.position.z-.003)<1e-6
                assert abs(rack.pose.position.z-.003)<1e-6
            assert len(rack.meshes)==1 and abs(max(v.z for v in rack.meshes[0].vertices)-.1056)<1e-6
            for index in range(1,10):
                translation=lambda name: node.buffer.lookup_transform("dental_model",name,Time()).transform.translation
                gap=translation(f"gap_{index:02d}_{index+1:02d}")
                a,b=translation(f"tooth_{index:02d}"),translation(f"tooth_{index+1:02d}")
                for axis in ("x","y","z"):
                    assert abs(getattr(gap,axis)-(getattr(a,axis)+getattr(b,axis))/2)<1e-8
            rack_cfg=yaml.safe_load((DESCRIPTION/'config/rack.yaml').read_text())
            extension=rack_cfg.get('upper_extension_m',0.)
            parked_height=.187+extension+rack_cfg['release_clearance_m']
            assert abs(body.pose.position.z-rack.pose.position.z-parked_height)<1e-6
            tip=node.buffer.lookup_transform('tool_rack','dental_tool_tip',Time()).transform.translation
            assert np.linalg.norm([tip.x,tip.y,tip.z-(.016+extension+rack_cfg['release_clearance_m'])])<1e-5,'Measured 10 mm bristle tip must stay in the rack'
            assert 'attached' in states,'Pickup must attach the tool before treatment'
            assert 'REFINING_JAW_AT_INSPECTION' in phases
            assert phases.index('REFINING_JAW_AT_INSPECTION')<phases.index('INSPECTING')
            node.scenario='clean'
            procedures=['clean_only','clean_undock','dock_clean_undock'] if args.procedures else ['']
            for procedure in procedures:
                phases.clear()
                second=wait(cycle.send_goal_async(RunCycle.Goal(execute=True,procedure=procedure),feedback_callback=lambda m:phases.append(m.feedback.phase)))
                assert second.accepted,'Operator-prepared procedure rejected: '+procedure
                repeated=wait(second.get_result_async(),600).result
                assert repeated.success and repeated.treated_count==0,repeated
                pickup=procedure in ('','dock_clean_undock');deposit=procedure!='clean_only'
                assert ('LOCKING_TOOL' in phases)==pickup,phases
                assert ('RELEASING_TOOL' in phases)==deposit,phases
                if not deposit:assert 'COARSE_LOCALISING_RACK' not in phases and 'RETURNING_TOOL' not in phases,phases
                if procedure:assert 'PREPARING_TOOL_STATE' in phases
                eventually(lambda:states[-1]==('detached' if deposit else 'attached'))
                print('PASS: procedure',procedure or 'configured','without restarting nodes; initial state adopted and stages/attachment match',flush=True)
            # Deliberately propose the opposite image heading at the current
            # overview. The view planner must recover the zero-travel heading.
            view=node.buffer.lookup_transform('base_link','camera_color_optical_frame',Time()).transform
            tc=node.buffer.lookup_transform('tool0','camera_color_optical_frame',Time()).transform
            def rigid(t):return matrix([t.translation.x,t.translation.y,t.translation.z],
                [t.rotation.x,t.rotation.y,t.rotation.z,t.rotation.w])
            alternative=rigid(view)@np.diag([-1.,-1.,1.,1.])@np.linalg.inv(rigid(tc))
            proposal=MoveToPose.Goal(execute=True,planning_mode='view')
            t=transform_message('base_link','proposal',alternative,node.get_clock().now().to_msg())
            proposal.target_pose.header.frame_id='base_link';proposal.target_pose.pose.position.x=t.transform.translation.x
            proposal.target_pose.pose.position.y=t.transform.translation.y;proposal.target_pose.pose.position.z=t.transform.translation.z
            proposal.target_pose.pose.orientation=t.transform.rotation
            motion=ActionClient(node.monitor,MoveToPose,'/dental/motion/move_to_pose')
            proposal.execute=False;planning=[]
            handle=wait(motion.send_goal_async(proposal,feedback_callback=lambda m:planning.append(m.feedback.phase)))
            assert handle.accepted
            eventually(lambda:'PLANNING' in planning,seconds=5)
            started=time.monotonic();cancel=wait(handle.cancel_goal_async(),5)
            assert cancel.goals_canceling,cancel
            cancelled=wait(handle.get_result_async(),5)
            assert cancelled.status==GoalStatus.STATUS_CANCELED and not cancelled.result.executed,cancelled
            assert time.monotonic()-started<5
            print('PASS: cancelling a two-heading IK search ends promptly without executing or retaining busy state',flush=True)
            proposal.execute=True
            reply=wait(wait(motion.send_goal_async(proposal)).get_result_async(),90).result
            assert reply.success and reply.executed and 'already reached' in reply.message,reply
            print('PASS: opposite view proposal selects the current zero-travel heading without moving the arm',flush=True)
            print('PASS: missing jaw prevents pickup; overview acquires jaw + rack -> fine rack -> pickup -> direct inspection/three cleaning visits -> return -> empty overview; second pickup/clean/return cycle succeeded',flush=True)
            return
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
                # Only two markers must not authorise an autonomous acquisition.
                denied=wait(cycle.send_goal_async(RunCycle.Goal(execute=True)))
                denied_result=wait(denied.get_result_async(),30).result
                assert not denied_result.success and "markers 2/4" in denied_result.message,denied_result
                assert "stable=false" in denied_result.message and "Visible jaw markers" in denied_result.message,denied_result
                print("PASS: insufficient markers retain acquisition interlock and report the actual readiness details",flush=True)
                node.markers=all_markers
            node.scenario="clean"
            if not args.moveit:
                # Deliberately start facing inwards; overview must select the
                # calibrated outward mounting orientation instead of keeping it.
                heading=np.deg2rad(84.)
                downward=matrix([0.,0.,0.],[np.cos(heading/2),np.sin(heading/2),0.,0.])
                node.tool[:3,:3]=downward[:3,:3]@node.optical[:3,:3].T
                time.sleep(.6)  # Publish the artificial starting pose into TF before requesting overview.
                overview_index=len(node.moves)
            acquired=wait(cycle.send_goal_async(RunCycle.Goal(execute=True)))
            assert acquired.accepted
            result=wait(acquired.get_result_async(),180).result
            assert result.success and result.treated_count==0,result
            if not args.moveit:
                p0=node.moves[overview_index].target_pose.pose
                overview=matrix([p0.position.x,p0.position.y,p0.position.z],
                                [p0.orientation.x,p0.orientation.y,p0.orientation.z,p0.orientation.w])@node.optical
                mount=node.buffer.lookup_transform("tool0","camera_link",Time()).transform
                offset=np.array([mount.translation.x,mount.translation.y,mount.translation.z])
                outward=overview[:3,:3]@node.optical[:3,:3].T@offset
                overview_config=supervisor_config["supervisor"]["ros__parameters"]
                azimuth=overview_config["overview_mount_azimuth_rad"]
                if "overview_orientation_xyzw" in overview_config:
                    expected=matrix([0,0,0],overview_config["overview_orientation_xyzw"])
                    assert np.allclose(overview[:3,:3],expected[:3,:3],atol=1e-6)
                else:
                    assert np.allclose(outward[:2]/np.linalg.norm(outward[:2]),[np.cos(azimuth),np.sin(azimuth)],atol=1e-6),outward
                assert overview[2,2]<-.99
                assert np.allclose(overview[:3,3],overview_config["overview_position_m"],atol=1e-6)
                assert not np.allclose(overview[:3,:3],downward[:3,:3],atol=1e-3)
                p1=node.moves[overview_index+1].target_pose.pose
                inspection=matrix([p1.position.x,p1.position.y,p1.position.z],
                                  [p1.orientation.x,p1.orientation.y,p1.orientation.z,p1.orientation.w])@node.optical
                assert abs(inspection[:3,0]@node.jaw[:3,0])>.999,'Inspection must put the long jaw axis across the image width'
                assert inspection[:3,0]@overview[:3,0]>=-1e-6,'Inspection must use the nearer equivalent image heading'
                print("PASS: inward starting pose -> fixed outward camera mount at the captured live overview",flush=True)
                print("PASS: inspection image aligns with jaw using the nearer heading",flush=True)
            print("PASS: unknown jaw -> overview camera move -> four-marker acquisition -> inspection",flush=True)
            eventually(lambda:node.applied is not None and node.stable,seconds=15)
            p=node.applied.pose.position
            assert np.linalg.norm([p.x-.54,p.y-.01,p.z])<.003,f"Wrong localised jaw: {p}"
            q=node.applied.pose.orientation
            assert abs(q.z*np.sin(.025)+q.w*np.cos(.025))>.9999, f"Wrong jaw orientation: {q}"
        else:
            # The camera cannot visit overview; nominal tooth TFs still support planning.
            p=None
        scene_client = node.monitor.create_client(GetPlanningScene, "/get_planning_scene")
        assert scene_client.wait_for_service(timeout_sec=10)
        request = GetPlanningScene.Request()
        request.components.components = PlanningSceneComponents.WORLD_OBJECT_GEOMETRY | PlanningSceneComponents.OBJECT_COLORS
        scene = wait(scene_client.call_async(request)).scene
        objects = scene.world.collision_objects
        colours={entry.id:entry.color for entry in scene.object_colors}
        assert colours['jaw_model'].a>.99 and colours['jaw_model'].r>.9
        assert 0.<colours['rear_safety_plane'].a<.3 and 0.<colours['tabletop'].a<.5
        assert {o.id for o in objects} == {'tabletop','jaw_model','tool_rack','rear_safety_plane','right_safety_plane','ceiling'}, [o.id for o in objects]
        jaw = next(o for o in objects if o.id == "jaw_model")
        if not args.execution_disabled:
            assert np.linalg.norm([jaw.pose.position.x-p.x,jaw.pose.position.y-p.y,jaw.pose.position.z-p.z]) < 1e-6
        assert len(jaw.meshes[0].triangles) == 53152
        assert abs(jaw.mesh_poses[0].position.x) < 1e-9, "Jaw geometry root must carry absolute pose"
        print("PASS: wrist RGB-D -> grounded jaw scene MOVE -> tooth TF, six scene objects, v12 geometry", flush=True)
        if not args.execution_disabled:
            eventually(lambda:node.depth_preview is not None and node.depth_preview.width>0)
            cloud=node.depth_preview
            assert cloud.header.frame_id=="camera_color_optical_frame" and cloud.height==1
            assert {f.name for f in cloud.fields}=={"x","y","z","rgb"}
            assert node.width*node.height/4<cloud.width<=node.width*node.height
            samples=np.frombuffer(cloud.data,dtype=np.float32).reshape(-1,cloud.point_step//4)[:,:3]
            assert np.isfinite(samples).all() and (samples[:,2]>0).all()
            colours=np.frombuffer(cloud.data,dtype=np.uint32).reshape(-1,cloud.point_step//4)[:,3]
            assert np.any(colours==0xF0F0F0),"Calibrated cloud must retain the white jaw's RGB colour"
            print("PASS: full-resolution calibrated RGB cloud publishes without an SDK point-cloud filter",flush=True)

        if not args.moveit and not args.execution_disabled:
            original_jaw=node.jaw.copy()
            node.jaw[1,3]=.36  # Entire v12 footprint did not fit the old table's Y<=.40 edge.
            relocated=wait(wait(cycle.send_goal_async(RunCycle.Goal(execute=True))).get_result_async(),60).result
            assert relocated.success and abs(node.applied.pose.position.y-.36)<.003,relocated
            assert node.scene['jaw_model'].pose.position.y>.35
            node.jaw=original_jaw
            restored=wait(wait(cycle.send_goal_async(RunCycle.Goal(execute=True))).get_result_async(),60).result
            assert restored.success and abs(node.applied.pose.position.y-.01)<.003,restored
            print("PASS: captured overview reacquires a relocated jaw beyond the old table footprint and returns to the original fixture",flush=True)

        if not args.moveit:
            # Reproduce the photographed mismatch without changing detector settings.
            # Swapping front/rear cards reflects the ID layout; yaw alone cannot fix it.
            photographed=[]
            for marker_id,pose in all_markers:
                wrong=pose.copy();wrong[1,3]*=-1
                photographed.append((marker_id,wrong))
            node.markers=photographed
            eventually(lambda:node.tracking.state==JawTracking.INVALID and
                       "reprojection" in node.tracking.detail and not node.stable)
            node.markers=all_markers
            eventually(lambda:node.stable)
            print("PASS: independent upright 1/3-front fixture localises; photographed 0/2-front mismatch is rejected",flush=True)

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
            for topic in ('/dental/perception/localisation_overlay','/dental/perception/overlay','/dental/motion/brushing_path','/dental/perception/depth_cloud'):
                eventually(lambda:any(e.node_name=='rviz2_moveit' for e in node.get_subscriptions_info_by_topic(topic)),seconds=15)
            print("PASS: RViz opens and subscribes to both annotated camera views",flush=True)

        manual = ActionClient(node.monitor, MoveToPose, "/dental/supervisor/move_to_pose")
        assert manual.wait_for_server(timeout_sec=15)
        if args.moveit and not args.execution_disabled:
            request=GetPlanningScene.Request();request.components.components=PlanningSceneComponents.ROBOT_STATE
            state=wait(scene_client.call_async(request)).scene.robot_state
            fk=node.monitor.create_client(GetPositionFK,'/compute_fk')
            assert fk.wait_for_service(timeout_sec=5)
            request=GetPositionFK.Request();request.header.frame_id='base_link'
            request.fk_link_names=['tool0'];request.robot_state=state
            pose=wait(fk.call_async(request)).pose_stamped[0]
            reached=MoveToPose.Goal();reached.target_pose=pose;reached.execute=True
            result=wait(wait(manual.send_goal_async(reached)).get_result_async(),60).result
            assert result.success and result.executed and 'already reached' in result.message,result
            print('PASS: already-reached execution succeeds without a controller trajectory',flush=True)
            # Exercise real-only planning policy on mock hardware. These goals cannot execute.
            parameters=node.monitor.create_client(SetParameters,'/motion/set_parameters')
            assert parameters.wait_for_service(timeout_sec=5)
            def setting(name,value):
                response=wait(parameters.call_async(SetParameters.Request(parameters=[Parameter(name,value=value).to_parameter_msg()])))
                assert response.results[0].successful,response
            try:
                setting('robot_mode','real')
                result=wait(wait(cycle.send_goal_async(RunCycle.Goal(execute=False))).get_result_async(),90).result
                assert result.success and result.treated_count==0,result
                setting('max_real_joint_excursion_rad',.01)
                result=wait(wait(cycle.send_goal_async(RunCycle.Goal(execute=False))).get_result_async(),90).result
                assert not result.success and any(reason in result.message for reason in (
                    'Excessive joint movement', 'IK exceeds the configured per-request joint window')),result
                setting('max_real_joint_excursion_rad',0.)
                result=wait(wait(cycle.send_goal_async(RunCycle.Goal(execute=False))).get_result_async(),90).result
                assert result.success and result.treated_count==0,result
                print('PASS: default real policy allows normal transit; optional narrow cap rejects; disabling restores planning',flush=True)
            finally:
                setting('robot_mode','fake');setting('max_real_joint_excursion_rad',0.)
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

        acm_request=GetPlanningScene.Request()
        acm_request.components.components=PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        original_acm=wait(scene_client.call_async(acm_request)).scene.allowed_collision_matrix
        def position_brushing_cycle():
            setting('brushing.maximum_force_n',0.)
            # Alignment is opt-in. Verify it explicitly without changing the
            # default used by the rest of the regression or real workflow.
            supervisor_parameters=node.monitor.create_client(SetParameters,'/supervisor/set_parameters')
            assert supervisor_parameters.wait_for_service(timeout_sec=5)
            def alignment(value):
                reply=wait(supervisor_parameters.call_async(SetParameters.Request(parameters=[Parameter('align_brush_to_tooth',value=value).to_parameter_msg()])))
                assert reply.results[0].successful,reply
            alignment(True)
            node.force_timer.cancel()
            node.scenario='persistent'
            paths_before=len(node.brush_paths)
            position_phases=[];tip_headings=[]
            position_sub=node.monitor.create_subscription(TreatTarget.Impl.FeedbackMessage,
                '/dental/motion/treat_target/_action/feedback',
                lambda m:position_phases.append(m.feedback.phase),10,callback_group=node.monitor_group)
            def clear_stain_after_brushing(message):
                if message.feedback.phase in ('BRUSHING_tooth_05','RETRACTING'):
                    q=node.buffer.lookup_transform('base_link','dental_brush_tip',Time()).transform.rotation
                    tip_headings.append(matrix([0,0,0],[q.x,q.y,q.z,q.w])[:3,:3])
                if message.feedback.phase=='RETRACTING' and message.feedback.treated_count==1:
                    node.scenario='clean'
            time.sleep(.4)
            try:
                handle=wait(cycle.send_goal_async(RunCycle.Goal(execute=True),feedback_callback=clear_stain_after_brushing))
                assert handle.accepted
                result=wait(handle.get_result_async(),240).result
                assert result.success and result.treated_count==1,result
                assert 'BRUSHING' in position_phases and 'ZERO_LOAD_WRENCH_BASELINE' not in position_phases,position_phases
                assert len(node.brush_paths)>paths_before
                path=node.brush_paths[-1].markers[0].points
                tooth=node.jaw@matrix(node.teeth['tooth_05']['position_m'],node.teeth['tooth_05']['orientation_xyzw'])
                local=(np.array([[p.x,p.y,p.z] for p in path])-tooth[:3,3])@tooth[:3,:3]
                height=config['motion']['ros__parameters']['brushing.surface_offset_m']
                assert np.max(abs(local[:-1,2]-height))<.0001,local
                assert .004<np.ptp(local[:-1,0])<=.0051,local
                assert len(tip_headings)==2,tip_headings
                for rotation in tip_headings:
                    assert abs(rotation[:,0]@tooth[:3,0])>.9999,'Brush X must be parallel to the individual tooth'
                    assert rotation[:,2]@(-tooth[:3,2])>.9999,'Bristles must face the crown'
                np.testing.assert_allclose(tip_headings[0],tip_headings[1],atol=.001)
            finally:
                node.monitor.destroy_subscription(position_sub)
                alignment(False)
            print('PASS: tooth-aligned position-controlled brushing preserves stroke height/range and holds orientation without a wrench baseline',flush=True)

        if args.position_only:
            position_brushing_cycle()
            print('Focused position-controlled brushing regression passed. No physical hardware was used.',flush=True)
            return
        scenarios = ["persistent"] if args.moveit else ["clean", "clears", "persistent"]
        for scenario in scenarios:
            node.scenario, node.near_visits, node.moves = scenario, 0, []
            if scenario=="persistent" and not args.moveit:
                # First batch has invalid TARGET depth; after recovery, simulate
                # one missed stain. A clean confirmation must recover it.
                node.corrupt_tooth_depth=True
            goal = RunCycle.Goal(); goal.execute = True
            phases = []
            phase_times=[]
            def record_phase(message):
                phases.append(message.feedback.phase)
                phase_times.append((message.feedback.phase,time.monotonic()))
                if not args.moveit and scenario=="persistent":
                    if message.feedback.phase.startswith("RETRYING_INSPECTION"):
                        node.corrupt_tooth_depth=False
                        node.scenario="clean"
                    if message.feedback.phase=="CONFIRMING_CLEAN":
                        node.scenario="persistent"
            handle = wait(cycle.send_goal_async(goal, feedback_callback=record_phase))
            assert handle.accepted, "Cycle rejected"
            response = wait(handle.get_result_async(), 600)
            result = response.result
            print(scenario, result, flush=True)
            expected = {"clean":0, "clears":1, "persistent":3}[scenario]
            assert result.treated_count == expected, result
            assert result.success == (scenario != "persistent"), result
            settling=[t for phase,t in phase_times if phase=="SETTLING_FOR_INSPECTION"]
            inspecting=[t for phase,t in phase_times if phase=="INSPECTING"]
            assert len(settling)==len(inspecting)==expected+1,phase_times
            assert all(end-start>.8 for start,end in zip(settling,inspecting)),phase_times
            if scenario == "persistent": assert "tooth_05" in result.message and "Unresolved" in result.message
            if not args.moveit:
                assert node.near_visits == expected
                assert [m.planning_mode for m in node.moves] == ["ompl","view"] + ["ompl","cartesian","cartesian","ompl"]*expected
                if expected:
                    pose=node.moves[1].target_pose.pose
                    inspection=matrix([pose.position.x,pose.position.y,pose.position.z],
                                      [pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w])@node.optical
                    for waypoint in node.moves[2:]:
                        p=waypoint.target_pose.pose
                        rotation=matrix([0,0,0],[p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w])[:3,:3]
                        assert rotation[:,0]@inspection[:3,0]>.99,'Treatment must not undo the inspection heading with a half-turn'
                if scenario=="persistent":
                    assert any(p.startswith("RETRYING_INSPECTION") for p in phases),phases
                    assert "CONFIRMING_CLEAN" in phases,phases
                    print("PASS: transient depth failure retries without motion; clean confirmation recovers a missed stain",flush=True)
                else:assert "CONFIRMING_CLEAN" in phases,phases
            if (args.brushing or args.rehearsal) and scenario=="persistent":
                assert len(node.brush_paths)>=3 and sum(p.startswith("REHEARSING_" if args.rehearsal else "BRUSHING_") for p in phases)==3
                for path in node.brush_paths:
                    points=path.markers[0].points
                    assert len(points)==23
                    z=[p.z for p in points[:-1]]
                    assert max(z)-min(z)<.0001
                    if args.rehearsal:
                        assert abs(points[-1].z-points[0].z)<.0001
                        assert .034<points[0].z<.039
                    else:
                        expected_gap=.01-config['motion']['ros__parameters']['brushing.surface_offset_m']
                        assert abs(points[-1].z-points[0].z-expected_gap)<.001
                begins=[t for phase,t in phase_times if phase.startswith("REHEARSING_" if args.rehearsal else "BRUSHING_")]
                ends=[t for phase,t in phase_times if phase=="RETRACTING"]
                durations=[end-start for start,end in zip(begins,ends)]
                # Contact includes the deliberately slower 3 mm/s descent/retract.
                limit=15. if args.rehearsal else 35.
                assert len(durations)==3 and max(durations)<limit,durations
                print("PASS: ten faster cycles per visit; complete paths/standoff; brush pass durations",durations,flush=True)
            print("PASS:", scenario, "cycle and bounded attempt count", flush=True)

        if args.brushing or args.rehearsal:
            assert wait(scene_client.call_async(acm_request)).scene.allowed_collision_matrix==original_acm, "Contact planning changed the live ACM"
            print("PASS: live collision matrix unchanged by contact planning",flush=True)

        assert any(m.color.r == 1. and m.color.a == 1. for m in node.blemish_markers_seen), "Missing red blemish marker"
        assert node.localisation_preview is not None and node.inspection_preview is not None, "Missing camera diagnostics"
        assert node.live_preview is not None,"Missing annotated live ArUco view"
        assert node.inspection_crown_preview is not None,"Missing crown outlines before jaw unlock invalidates the inspection view"
        for name,preview in (('localisation',node.localisation_preview),('inspection',node.inspection_crown_preview)):
            pixels = np.frombuffer(preview.data, np.uint8).reshape(preview.height, preview.step)[:, :preview.width*3].reshape(preview.height, preview.width, 3)
            cv2.imwrite(str(logs/(name+'.png')),pixels)
            if name=='inspection':
                assert np.count_nonzero((pixels[:,:,1] > 120) & (pixels[:,:,0] < 100) & (pixels[:,:,2] < 100)) > 10, "Missing crown outlines"
        print("PASS: wrist ArUco and crown-region diagnostic images received", flush=True)
        preview=node.live_preview
        pixels=np.frombuffer(preview.data,np.uint8).reshape(preview.height,preview.step)[:,:preview.width*3].reshape(preview.height,preview.width,3)
        cv2.imwrite(str(logs/'localisation_live.png'),pixels)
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
            if "Plan-only overview" in result.message:
                assert len(node.moves)==1 # Unlock resets acquisition; a stationary camera cannot reacquire at the hypothetical overview.
            else:
                assert len(node.moves) == 3 and node.moves[-1].cartesian_continuation.header.frame_id == "base_link"
            assert not any(m.execute for m in node.moves)
        print("PASS: plan-only overview/continuation checks do not execute or count visits", flush=True)

        if not args.moveit:
            jaw_lock = node.monitor.create_client(SetBool, "/dental/workcell/lock_jaw")
            def lock_jaw(enabled):
                request = SetBool.Request(); request.data = enabled
                response=wait(jaw_lock.call_async(request));assert response.success,response
            inspector=ActionClient(node.monitor,InspectTeeth,'/dental/perception/inspect')
            eventually(lambda:node.stable and not node.locked)
            lock_jaw(True)
            original_period=node.timer.timer_period_ns
            try:
                node.timer.timer_period_ns=100000000;node.tf_delay_s=.30
                time.sleep(.8)
                phases=[];started=node.get_clock().now().nanoseconds
                delayed=wait(inspector.send_goal_async(InspectTeeth.Goal(),feedback_callback=lambda m:phases.append(m.feedback.phase)))
                assert delayed.accepted
                measured=wait(delayed.get_result_async(),15).result
                assert measured.success,measured
                assert 'WAITING_FOR_EXPOSURE_TIME_TF' in phases,phases
                assert measured.findings.header.stamp.sec*10**9+measured.findings.header.stamp.nanosec>started
                assert len(measured.findings.findings)==1
                print('PASS: 300 ms delayed exposure-time robot TF still permits a fresh registered inspection',flush=True)
                node.tf_paused=True;before=len(node.moves)
                missing=wait(inspector.send_goal_async(InspectTeeth.Goal()));assert missing.accepted
                failed=wait(missing.get_result_async(),10).result
                assert not failed.success and 'exposure-time TF' in failed.message,failed
                assert not failed.findings.findings and len(node.moves)==before
                phases=[]
                cancelled=wait(inspector.send_goal_async(InspectTeeth.Goal(),feedback_callback=lambda m:phases.append(m.feedback.phase)))
                assert cancelled.accepted
                eventually(lambda:'WAITING_FOR_EXPOSURE_TIME_TF' in phases,seconds=3)
                reply=wait(cancelled.cancel_goal_async());assert reply.goals_canceling
                stopped=wait(cancelled.get_result_async(),3)
                assert stopped.status==GoalStatus.STATUS_CANCELED and len(node.moves)==before,stopped
                print('PASS: missing TF cannot authorise inspection; cancellation remains responsive while waiting',flush=True)
            finally:
                node.tf_paused=False;node.tf_delay_s=0.;node.timer.timer_period_ns=original_period
                lock_jaw(False)
            eventually(lambda:node.stable and not node.locked)
            previous_scenario=node.scenario;node.scenario='clean';phases=[];paused_once=False
            def recover_tf(message):
                nonlocal paused_once
                phase=message.feedback.phase;phases.append(phase)
                if phase=='INSPECTING' and not paused_once:
                    node.tf_paused=True;paused_once=True
                if phase.startswith('RETRYING_INSPECTION_'):node.tf_paused=False
            try:
                retrying=wait(cycle.send_goal_async(RunCycle.Goal(execute=True),feedback_callback=recover_tf))
                assert retrying.accepted
                recovered=wait(retrying.get_result_async(),60).result
                assert recovered.success and recovered.treated_count==0,recovered
                assert 'RETRYING_INSPECTION_2' in phases,phases
                print('PASS: transient TF outage retries a fresh inspection batch and recovers without a tooth approach',flush=True)
            finally:node.tf_paused=False;node.scenario=previous_scenario
            eventually(lambda:node.stable and not node.locked)
            # Deterministic High Accuracy-style holes: observed bright points
            # span each crown; no measurements are added under the black ink.
            node.sparse_crown_depth=True;node.scenario='clears';node.near_visits=0;node.moves=[]
            try:
                sparse=wait(wait(cycle.send_goal_async(RunCycle.Goal(execute=True))).get_result_async(),90).result
                assert sparse.success and sparse.treated_count==1,sparse
                assert node.near_visits==1
            finally:node.sparse_crown_depth=False
            eventually(lambda:node.stable and not node.locked)
            print('PASS: distributed sparse crown depth completes stain treatment and clean reinspection',flush=True)
            node.corrupt_tooth_depth=True;node.scenario='clean';node.moves=[]
            try:
                clean=wait(wait(cycle.send_goal_async(RunCycle.Goal(execute=True))).get_result_async(),60).result
                assert clean.success and clean.treated_count==0,clean
                assert len(node.moves)==2,'RGB-clean crowns must not create a treatment approach'
            finally:node.corrupt_tooth_depth=False
            eventually(lambda:node.stable and not node.locked)
            print('PASS: unreliable depth on RGB-clean teeth does not block a confirmed-clean cycle',flush=True)
            node.corrupt_tooth_depth=True;node.scenario='persistent';node.moves=[]
            try:
                failed=wait(wait(cycle.send_goal_async(RunCycle.Goal(execute=True))).get_result_async(),60).result
                assert not failed.success and failed.treated_count==0 and "after 3 fresh inspection batches" in failed.message,failed
                assert len(node.moves)==2,"Invalid depth must not produce an approach"
            finally:node.corrupt_tooth_depth=False
            eventually(lambda:node.stable and not node.locked)
            print("PASS: persistent depth failure stops after three batches before any approach",flush=True)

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
            cancel_client=node.monitor.create_client(CancelGoal,"/dental/motion/move_to_pose/_action/cancel_goal")
            assert cancel_client.wait_for_service(timeout_sec=5)
            cancellation=wait(cancel_client.call_async(CancelGoal.Request()))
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
            original_jaw=node.jaw.copy()
            moves_before=node.scene_moves
            for offset in (.0004,-.0004,0.):
                node.jaw[0,3]=original_jaw[0,3]+offset
                time.sleep(.6)
            assert node.stable and node.scene_moves==moves_before
            assert abs(node.applied.pose.position.z)<1e-10
            print("PASS: stationary submillimetre noise does not move the scene; jaw stays on table",flush=True)
            lock_jaw(True)
            eventually(lambda:node.locked)
            frozen_x=node.scene["jaw_model"].pose.position.x
            node.jaw[0,3]+=.01
            time.sleep(1.5)
            assert node.stable and node.scene["jaw_model"].pose.position.x==frozen_x
            lock_jaw(False)
            eventually(lambda:not node.locked and node.stable and abs(node.applied.pose.position.x-.55)<.003)
            node.jaw[0,3]-=.01
            eventually(lambda:node.stable and abs(node.applied.pose.position.x-.54)<.003)
            print("PASS: cycle snapshot ignores observations; live localisation updates the jaw after unlock",flush=True)

            node.send_markers=False
            eventually(lambda:node.tracking.state==JawTracking.OCCLUDED)
            assert node.stable,"A single occlusion must not clear a recently settled scene"
            node.send_markers=True;eventually(lambda:node.tracking.state==JawTracking.TRACKING)
            print("PASS: brief occlusion holds the accepted scene without publishing a replacement pose",flush=True)
            node.send_markers=False
            eventually(lambda:not node.stable)
            node.send_markers=True;eventually(lambda:node.stable)
            render=node.render
            def out_of_range(camera_from_base):
                colour,depth=render(camera_from_base);depth[:]=np.nan
                return colour,depth
            node.render=out_of_range
            eventually(lambda:not node.stable,seconds=3)
            node.render=render;eventually(lambda:node.stable)
            print("PASS: localisation mode still validates visible markers, depth and stability",flush=True)

            # Hold a real supervisor waypoint longer than the removed 30-second restriction.
            node.hold_next,node.scenario,node.moves=True,"clean",[]
            phases=[]
            held=wait(cycle.send_goal_async(RunCycle.Goal(execute=True),
                feedback_callback=lambda m:phases.append(m.feedback.phase)))
            assert held.accepted
            eventually(lambda:node.holding and node.locked)
            frozen=copy.deepcopy(node.scene["jaw_model"].pose)
            freeze_time=node.get_clock().now().nanoseconds
            node.send_markers,node.send_rgb,node.send_depth=False,False,False
            time.sleep(31.5)
            assert node.stable and node.holding and not node.cancel_seen
            assert node.scene["jaw_model"].pose==frozen
            assert node.applied.header.stamp.sec*10**9+node.applied.header.stamp.nanosec<=freeze_time
            node.send_rgb,node.send_depth,node.release_hold=True,True,True
            result=wait(held.get_result_async(),20).result
            assert result.success and result.treated_count==0,result
            assert len(node.moves)==2 and "REACQUIRING_JAW" not in phases
            node.send_markers=True
            eventually(lambda:node.stable and not node.locked)
            print("PASS: no marker/camera heartbeat or 30-second limit during motion; marker-free RGB-D inspection succeeds",flush=True)
            # Check table-derived bounds independently of camera field of view.
            stop(perception)
            observations=node.create_publisher(PoseWithCovarianceStamped,"/dental/perception/jaw_pose",10)
            table_max_y=node.table[1,3]+node.table_dimensions[1]/2
            supported=copy.deepcopy(node.applied.pose);supported.position.y=table_max_y-.12
            def offer(pose,count=1,covariance=.00000625):
                for _ in range(count):
                    message=PoseWithCovarianceStamped();message.header.frame_id="base_link"
                    message.header.stamp=node.get_clock().now().to_msg();message.pose.pose=pose
                    for axis in range(3):message.pose.covariance[axis*7]=covariance
                    observations.publish(message);time.sleep(.5)
            offer(supported,count=2)
            assert not node.stable
            outlier=copy.deepcopy(supported);outlier.position.y-=.015
            offer(outlier);assert not node.stable
            offer(supported)
            eventually(lambda:node.stable and abs(node.applied.pose.position.y-supported.position.y)<.001)
            print("PASS: three-of-five acquisition excludes one displaced pose and requires three coherent samples",flush=True)
            outside=copy.deepcopy(supported);outside.position.y=table_max_y-.05
            offer(outside,count=3);assert not node.stable
            floating=copy.deepcopy(supported);floating.position.z=.03
            offer(floating,count=3);assert not node.stable
            offer(supported,count=3,covariance=.001);assert not node.stable
            assert abs(node.scene["jaw_model"].pose.position.y-supported.position.y)<.001
            assert abs(node.scene["jaw_model"].pose.position.z)<1e-10
            perception=start("perception_reacquired",perception_command)
            eventually(lambda:node.stable and abs(node.applied.pose.position.y-.01)<.003)
            print(f"PASS: expanded table supports Y={supported.position.y:.2f}; overhanging, floating and high-covariance poses rejected",flush=True)
            node.fail_next, node.scenario, node.moves = True, "persistent", []
            goal = RunCycle.Goal(); goal.execute = True
            result = wait(wait(cycle.send_goal_async(goal)).get_result_async()).result
            assert not result.success and len(node.moves) == 1 and result.treated_count == 0
            print("PASS: planning failure stops all subsequent motions", flush=True)
            inspect = ActionClient(node.monitor, InspectTeeth, "/dental/perception/inspect")
            eventually(lambda:node.stable)
            lock_jaw(True)
            node.send_depth = False; time.sleep(.8)
            result = wait(wait(inspect.send_goal_async(InspectTeeth.Goal())).get_result_async(), 12).result
            assert not result.success and "fresh" in result.message
            print("PASS: missing depth fails inspection rather than reporting clean", flush=True)
            node.send_depth = True
            lock_jaw(False);eventually(lambda:node.stable)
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
        if args.brushing or args.rehearsal:
            # Real contact remains disallowed, even with fake-only positive test cutoff.
            treat=ActionClient(node.monitor,TreatTarget,"/dental/motion/treat_target")
            assert treat.wait_for_server(timeout_sec=5)
            jaw_lock=node.monitor.create_client(SetBool,"/dental/workcell/lock_jaw")
            request=SetBool.Request();request.data=True
            eventually(lambda:node.stable)
            assert wait(jaw_lock.call_async(request)).success
            inspector=ActionClient(node.monitor,InspectTeeth,"/dental/perception/inspect")
            inspected=wait(wait(inspector.send_goal_async(InspectTeeth.Goal())).get_result_async(),15).result
            assert inspected.success,inspected
            request=SelectTarget.Request();request.findings=inspected.findings
            target=wait(selector.call_async(request)).target
            invalid=TreatTarget.Goal(target=copy.deepcopy(target),tool_id="toothbrush",execute=False)
            invalid.target.finding.tooth_id="tooth_0A"
            assert not wait(treat.send_goal_async(invalid)).accepted
            setting("robot_mode","real");setting("allow_real_execution",True)
            contact=TreatTarget.Goal(target=target,tool_id="toothbrush",execute=True)
            assert not wait(treat.send_goal_async(contact)).accepted
            setting("robot_mode","fake");setting("allow_real_execution",False)

            # Place fake hardware at hover, then obstruct only the rigid body with
            # additional geometry belonging to jaw_model. The bristle exception
            # must never permit this rigid-assembly/jaw collision.
            position=target.finding.position;normal=target.finding.surface_normal
            current=node.buffer.lookup_transform("base_link","tool0",Time()).transform
            tool=matrix([0.,0.,0.],[current.rotation.x,current.rotation.y,current.rotation.z,current.rotation.w])
            desired_tip=np.array([position.x,position.y,position.z])+.01*np.array([normal.x,normal.y,normal.z])
            xyz=desired_tip-tool[:3,:3]@node.tool_from_brush[:3,3]
            hover=MoveToPose.Goal(execute=True);hover.target_pose.header.frame_id="base_link"
            hover.target_pose.pose.position.x=float(xyz[0]);hover.target_pose.pose.position.y=float(xyz[1]);hover.target_pose.pose.position.z=float(xyz[2])
            hover.target_pose.pose.orientation=current.rotation
            reached=wait(wait(manual.send_goal_async(hover)).get_result_async(),90).result
            assert reached.success,reached
            planned=TreatTarget.Goal(target=target,tool_id="toothbrush",execute=False,noncontact_rehearsal=args.rehearsal)
            result=wait(wait(treat.send_goal_async(planned)).get_result_async(),30).result
            assert result.success and result.planned and not result.contact_started,result
            # Real-mode rehearsal can plan with contact permission disabled;
            # the fake hardware must still prevent any real-mode execution.
            setting("robot_mode","real");setting("allow_real_execution",True)
            rehearsal=TreatTarget.Goal(target=target,tool_id="toothbrush",execute=False,noncontact_rehearsal=True)
            reply=wait(wait(treat.send_goal_async(rehearsal)).get_result_async(),30).result
            assert reply.success and reply.planned and not reply.executed,reply
            rehearsal.execute=True
            accepted=wait(treat.send_goal_async(rehearsal));assert accepted.accepted
            reply=wait(accepted.get_result_async(),30).result
            assert not reply.success and not reply.contact_started and "hardware" in reply.message.lower(),reply
            # A zero cutoff now permits position-controlled real contact when
            # explicitly authorised; fake hardware must still block dispatch.
            setting('allow_real_contact_execution',True)
            setting('brushing.maximum_force_n',0.)
            accepted=wait(treat.send_goal_async(contact));assert accepted.accepted
            reply=wait(accepted.get_result_async(),30).result
            assert not reply.success and not reply.contact_started and 'hardware' in reply.message.lower(),reply
            setting('allow_real_contact_execution',False)
            setting('brushing.maximum_force_n',2. if args.brushing else 0.)
            setting("robot_mode","fake");setting("allow_real_execution",False)
            print("PASS: rehearsal and authorised zero-cutoff contact retain real hardware identity checks",flush=True)
            request_scene=GetPlanningScene.Request();request_scene.components.components=PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
            original=next(o for o in wait(scene_client.call_async(request_scene)).scene.world.collision_objects if o.id=="jaw_model")
            blocked=copy.deepcopy(original);blocked.operation=blocked.ADD
            rigid=node.buffer.lookup_transform("base_link","dental_ee_cad_origin",Time()).transform
            local=np.linalg.inv(matrix([original.pose.position.x,original.pose.position.y,original.pose.position.z],
                [original.pose.orientation.x,original.pose.orientation.y,original.pose.orientation.z,original.pose.orientation.w]))@np.array([rigid.translation.x,rigid.translation.y,rigid.translation.z,1.])
            box=SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[.05,.05,.05]);pose=Pose();pose.orientation.w=1.
            pose.position.x=float(local[0]);pose.position.y=float(local[1]);pose.position.z=float(local[2])
            blocked.primitives.append(box);blocked.primitive_poses.append(pose)
            change=ApplyPlanningScene.Request();change.scene.is_diff=True;change.scene.robot_state.is_diff=True
            change.scene.world.collision_objects=[blocked];assert wait(apply.call_async(change)).success
            try:
                result=wait(wait(treat.send_goal_async(planned)).get_result_async(),30).result
                assert not result.success and not result.planned and "collision" in result.message,result
            finally:
                original.operation=original.ADD;change.scene.world.collision_objects=[original]
                assert wait(apply.call_async(change)).success
            print("PASS: full plan-only contact path; rigid assembly/jaw collision rejected before contact",flush=True)
            request=SetBool.Request();request.data=False
            assert wait(jaw_lock.call_async(request)).success
            if args.brushing:
                # Inject overload only after baseline capture and actual contact-path dispatch.
                node.force,node.inject_force=0.,True
                handle=wait(cycle.send_goal_async(RunCycle.Goal(execute=True)))
                assert handle.accepted
                failed=wait(handle.get_result_async(),240).result
                assert node.force_triggered_at is not None and time.monotonic()-node.force_triggered_at<5.
                assert not failed.success and "force limit exceeded" in failed.message,failed
                assert node.locked,"Jaw scene must stay frozen after a contact fault"
                assert not wait(cycle.send_goal_async(RunCycle.Goal(execute=True))).accepted
                current=node.buffer.lookup_transform("base_link","tool0",Time()).transform.translation
                time.sleep(.5)
                stopped=node.buffer.lookup_transform("base_link","tool0",Time()).transform.translation
                assert np.linalg.norm([current.x-stopped.x,current.y-stopped.y,current.z-stopped.z])<.001
                print("PASS: real contact denied; synthetic overload stops fake execution, locks scene and blocks restart",flush=True)
                # Simulate the operator clearing the brush after the confirmed
                # stop. Recovery acknowledges clearance; it must not move it.
                node.inject_force=False;node.force=0.
                recovery=node.monitor.create_client(Trigger,'/dental/supervisor/reset_after_stop')
                assert recovery.wait_for_service(timeout_sec=5)
                acknowledged=wait(recovery.call_async(Trigger.Request()),10)
                assert acknowledged.success,acknowledged
                restarted=wait(cycle.send_goal_async(RunCycle.Goal(execute=False,procedure='clean_only')))
                assert restarted.accepted,'Stationary operator recovery must permit another request'
                result=wait(restarted.get_result_async(),90).result;assert result.success,result
                print('PASS: confirmed stationary force-stop recovery permits a new procedure without restarting nodes',flush=True)
                position_brushing_cycle()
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
        node.release_hold=True
        # Stop synthetic image/wrench timers before shutting down their executor
        # and the child launch. Do not keep enqueueing work during teardown.
        for owner in (node,node.monitor):
            for timer in owner.timers:timer.cancel()
        executor.shutdown(timeout_sec=3)
        rclpy.try_shutdown(); thread.join(timeout=3)
        for process, stream in reversed(processes): stop(process); stream.close()
        node.monitor.destroy_node(); node.destroy_node()
        print("Synthetic workflow shutdown complete.",flush=True)
        # Keep logs in /tmp for diagnosis, not in the repository.


if __name__ == "__main__":
    main()
