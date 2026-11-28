"""R11 scene ownership and guarded tool pickup/return; no serial protocol duplication."""
import copy
import struct
import threading
import time
from pathlib import Path
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.action import ActionClient,ActionServer,GoalResponse,CancelResponse
from rclpy.qos import QoSProfile,DurabilityPolicy
from rclpy.time import Time
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose,PoseStamped,PoseArray,Point,TransformStamped
from shape_msgs.msg import Mesh,MeshTriangle,SolidPrimitive
from moveit_msgs.msg import CollisionObject,AttachedCollisionObject,ObjectColor
from moveit_msgs.srv import ApplyPlanningScene,GetPlanningScene
from std_msgs.msg import String,Bool
from std_srvs.srv import Trigger,SetBool
from tf2_ros import Buffer,TransformListener,TransformBroadcaster
from dental_interfaces.action import MoveToPose,ChangeTool
from geometry_msgs.msg import PoseWithCovarianceStamped
from dental_perception.rack_geometry import matrix,quaternion,from_transform


def pose(t):
    p=Pose();p.position.x,p.position.y,p.position.z=t[:3,3].tolist();p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w=quaternion(t[:3,:3]).tolist();return p


def mesh(path):
    raw=Path(path).read_bytes();count=struct.unpack_from('<I',raw,80)[0]
    tri=np.frombuffer(raw,dtype=np.dtype([('n','<f4',3),('v','<f4',(3,3)),('a','<u2')]),offset=84,count=count)['v'].reshape(-1,3)*.001
    vertices,index=np.unique(tri,axis=0,return_inverse=True);out=Mesh()
    out.vertices=[Point(x=float(v[0]),y=float(v[1]),z=float(v[2])) for v in vertices]
    out.triangles=[MeshTriangle(vertex_indices=t.tolist()) for t in index.reshape(-1,3)]
    return out


class OperationCancelled(RuntimeError):
    pass


class TransitPlanRejected(RuntimeError):
    """A transit failed during planning, before any controller execution."""


class RackManager(Node):
    def __init__(self):
        super().__init__('rack_manager');self.group=ReentrantCallbackGroup();self.mutex=threading.RLock();self.busy=False;self.releasing=False;self.active_motion=None
        self.cancel_requested=False;self.active_servo=None;self.motion_pending=False;self.servo_pending=False
        desc=Path(get_package_share_directory('dental_description'))
        self.mode=self.declare_parameter('robot_mode','fake').value
        self.pose_mode=self.declare_parameter('rack_pose_mode','preset').value
        if self.mode=='real' and self.pose_mode not in ('colour_edges','yolo'):raise ValueError('Real tool return requires live colour or YOLO rack localisation')
        self.allowed=self.declare_parameter('allow_execution',False).value
        self.declare_parameter('rack_survey_height_m',.40)
        self.pickup_first=self.declare_parameter('pickup_before_cleaning',True).value
        self.use_rack_gripper=self.declare_parameter('use_rack_gripper',True).value
        if self.pickup_first and not self.use_rack_gripper:
            raise ValueError('Automatic pickup requires the approved rack gripper; use pickup_before_cleaning=false for the legacy return-only setup')
        self.cfg=yaml.safe_load(Path(self.declare_parameter('rack_config',str(desc/'config/rack.yaml')).value).read_text())
        extension=float(self.cfg.get('upper_extension_m',0.))
        if not np.isfinite(extension) or not 0<=extension<=.020:raise ValueError('Rack upper extension must be 0..20 mm')
        self.geometry=yaml.safe_load(Path(self.declare_parameter('tool_geometry_file',str(desc/'config/tool_geometry.yaml')).value).read_text())
        scene=yaml.safe_load(Path(self.declare_parameter('workcell_config',str(desc/'config/workcell.sim.yaml')).value).read_text())['dental_workcell']['ros__parameters']
        objects=scene['objects']
        mat_enabled='fixture_mat' in scene['object_ids'] and objects['fixture_mat']['enabled']
        table=objects['fixture_mat' if mat_enabled else 'tabletop']
        rack=objects['tool_rack'];self.table=matrix(table['position_m'],table['orientation_xyzw']);self.size=np.array(table['dimensions_m']);self.table_z=self.table[2,3]+self.size[2]/2
        self.rack=matrix(rack['position_m'],rack['orientation_xyzw']);self.candidates=[];self.last=0.;self.last_stamp=0;self.stable=self.pose_mode=='preset';self.locked=False;self.ready=False;self.state='unknown';self.last_command='';self.localised=self.pose_mode=='preset';self.close_started=False
        if mat_enabled:self.rack[2,3]=self.table_z
        self.seat=np.eye(4);self.seat[:3,3]=self.cfg['seated_ee_xyz_m']
        self.seat[2,3]+=extension
        self.release_clearance=float(self.cfg.get('release_clearance_m',.003))
        self.approach_distance=float(self.cfg['approach_distance_m'])
        if not 0<=self.release_clearance<=.010 or self.approach_distance<.100:
            raise ValueError('Rack release clearance must be 0..10 mm, with at least 100 mm approach')
        self.parked=self.seat.copy()
        if self.use_rack_gripper:self.parked[2,3]+=self.release_clearance
        self.coarse=None;self.coarse_stamp=0;self.coarse_samples=[];self.coarse_installed=False
        self.perception_detail='';self.perception_detail_at=0.;self.pose_rejection=''
        self.body=mesh(desc/'meshes/end_effector_v7/tool.stl')
        self.apply=self.create_client(ApplyPlanningScene,'/apply_planning_scene',callback_group=self.group)
        self.get=self.create_client(GetPlanningScene,'/get_planning_scene',callback_group=self.group)
        self.motion=ActionClient(self,MoveToPose,'/dental/motion/move_to_pose',callback_group=self.group)
        self.servo=ActionClient(self,ChangeTool,'/dental/tools/change_tool',callback_group=self.group)
        self.rack_servo=self.create_client(SetBool,'/dental/tools/rack_clamp',callback_group=self.group)
        self.key=self.create_client(SetBool,'/dental/tools/lock',callback_group=self.group)
        self.assume=self.create_client(SetBool,'/dental/tools/assume_attached',callback_group=self.group)
        self.buf=Buffer();self.listener=TransformListener(self.buf,self);self.tf=TransformBroadcaster(self)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub=self.create_publisher(String,'/dental/tools/attachment_state',qos);self.stable_pub=self.create_publisher(Bool,'/dental/workcell/rack_stable',qos);self.lock_pub=self.create_publisher(Bool,'/dental/workcell/rack_locked',qos);self.pose_pub=self.create_publisher(PoseStamped,'/dental/workcell/rack_pose',qos)
        self.search_pub=self.create_publisher(PoseArray,'/dental/workcell/rack_search_region',qos)
        self.sub=self.create_subscription(PoseWithCovarianceStamped,'/dental/perception/rack_pose',self.observation,10)
        self.status_sub=self.create_subscription(String,'/dental/perception/rack_status',self.perception_status,10)
        self.coarse_sub=self.create_subscription(PoseWithCovarianceStamped,'/dental/perception/rack_coarse_pose',self.coarse_observation,10)
        self.coarse_srv=self.create_service(Trigger,'/dental/workcell/acquire_rack_coarse',self.coarse_request,callback_group=self.group)
        self.command_sub=self.create_subscription(String,'/dental/tools/current',self.command,qos)
        self.acquire_srv=self.create_service(Trigger,'/dental/workcell/acquire_rack',self.acquire_request,callback_group=self.group)
        self.lock_srv=self.create_service(SetBool,'/dental/workcell/lock_rack',self.lock_request,callback_group=self.group)
        self.confirm_srv=self.create_service(Trigger,'/dental/tools/confirm_attached',self.confirm_attached,callback_group=self.group)
        self.prepare_srv=self.create_service(SetBool,'/dental/tools/prepare_cycle',self.prepare_cycle,callback_group=self.group)
        self.server=ActionServer(self,ChangeTool,'/dental/tools/return_tool',self.deposit,goal_callback=self.goal,cancel_callback=self.cancel,callback_group=self.group)
        self.pick_server=ActionServer(self,ChangeTool,'/dental/tools/pick_tool',self.pickup,goal_callback=self.pick_goal,cancel_callback=self.cancel,callback_group=self.group)
        self.last_error=0.;self.timer=self.create_timer(.1,self.tick)
    def check_cancel(self):
        if self.busy and self.cancel_requested:raise OperationCancelled('Tool operation cancelled; no further motion or servo commands requested')
    def cancel(self,handle):
        self.cancel_requested=True
        for active in [self.active_motion,self.active_servo]:
            if active is not None:active.cancel_goal_async()
        return CancelResponse.ACCEPT
    def wait(self,future,timeout=5,interruptible=True):
        end=time.monotonic()+timeout
        while rclpy.ok() and not future.done() and time.monotonic()<end:
            if interruptible:self.check_cancel()
            time.sleep(.01)
        if not future.done():raise RuntimeError('Tool-return dependency timed out; verify physical state before retrying')
        return future.result()
    def prepare_cycle(self,req,res):
        with self.mutex:
            if self.busy or self.motion_pending or self.servo_pending:
                res.message='Tool operation/stop still pending; wait until it finishes';return res
            self.busy=True;self.releasing=True;self.cancel_requested=False
        try:
            if not self.assume.wait_for_service(timeout_sec=3):raise RuntimeError('Tool state confirmation service unavailable')
            confirmed=self.wait(self.assume.call_async(SetBool.Request(data=req.data)),5)
            if not confirmed.success:raise RuntimeError(confirmed.message)
            with self.mutex:
                self.model(req.data);self.last_command='brush' if req.data else 'none'
                self.ready=True;self.locked=False;self.lock_pub.publish(Bool(data=False))
            res.success=True;res.message='Operator-confirmed '+('attached tool' if req.data else 'empty arm and parked tool')+' installed in scene; no servo commands sent'
        except Exception as e:
            self.state='unknown';self.state_pub.publish(String(data='unknown'));res.message=str(e)
        finally:self.releasing=False;self.busy=False
        return res
    def scene(self):
        if not self.get.service_is_ready():raise RuntimeError('Waiting for planning scene')
        req=GetPlanningScene.Request();req.components.components=0x3ff
        return self.wait(self.get.call_async(req)).scene
    def apply_scene(self,change):
        req=ApplyPlanningScene.Request();req.scene=change
        if not self.wait(self.apply.call_async(req)).success:raise RuntimeError('MoveIt rejected tool/rack scene update')
    def change(self):
        from moveit_msgs.msg import PlanningScene
        p=PlanningScene();p.is_diff=True;p.robot_state.is_diff=True;return p
    def objects(self,frame,root):
        body=CollisionObject();body.id='dental_tool_body';body.header.frame_id=frame;body.operation=body.ADD;body.pose=pose(root);body.meshes=[self.body];body.mesh_poses=[pose(np.eye(4))]
        brush=CollisionObject();brush.id='dental_tool_bristles';brush.header.frame_id=frame;brush.operation=brush.ADD;brush.pose=pose(root)
        b=self.geometry['brush'];mid=np.eye(4);mid[:3,3]=b['tip_xyz_m'];mid[2,3]+=b['extension_m']/2
        brush.primitives=[SolidPrimitive(type=SolidPrimitive.CYLINDER,dimensions=[float(b['extension_m']),float(b['envelope_radius_m'])])];brush.primitive_poses=[pose(mid)]
        return [body,brush]
    def model(self,attached):
        change=self.change()
        for name,rgb in [('dental_tool_body',(.25,.70,.65)),('dental_tool_bristles',(.9,.9,.9))]:
            colour=ObjectColor();colour.id=name;colour.color.r,colour.color.g,colour.color.b=rgb;colour.color.a=1.;change.object_colors.append(colour)
        for obj in self.objects('dental_ee_cad_origin' if attached else 'base_link',np.eye(4) if attached else self.rack@self.parked):
            a=AttachedCollisionObject();a.link_name='dental_ee_cad_origin';a.object=copy.deepcopy(obj)
            if attached:
                a.touch_links=['dental_ee_cad_origin','dental_ee_bristles','dental_brush_tip'];change.robot_state.attached_collision_objects.append(a)
            else:
                a.object.operation=CollisionObject.REMOVE;change.robot_state.attached_collision_objects.append(a);change.world.collision_objects.append(obj)
        # Adjacent removable tool/bristle geometry may touch, as in the old URDF.
        acm=self.scene().allowed_collision_matrix
        for name in ['dental_tool_body','dental_tool_bristles']:
            if name not in acm.entry_names:
                from moveit_msgs.msg import AllowedCollisionEntry
                acm.entry_names.append(name)
                for row in acm.entry_values:row.enabled.append(False)
                acm.entry_values.append(AllowedCollisionEntry(enabled=[False]*len(acm.entry_names)))
        a,b=[acm.entry_names.index(x) for x in ['dental_tool_body','dental_tool_bristles']];acm.entry_values[a].enabled[b]=True;acm.entry_values[b].enabled[a]=True;change.allowed_collision_matrix=acm
        self.apply_scene(change)
        checked=self.scene();ids={a.object.id for a in checked.robot_state.attached_collision_objects};world={a.id for a in checked.world.collision_objects}
        expected={'dental_tool_body','dental_tool_bristles'}
        if not (expected<=ids if attached else expected<=world and not expected&ids):raise RuntimeError('Tool attachment scene verification failed')
        self.model_attached=attached
        self.state='attached' if attached else 'detached';self.state_pub.publish(String(data=self.state))
    def move_rack(self,t):
        change=self.change();obj=CollisionObject();obj.id='tool_rack';obj.header.frame_id='base_link';obj.operation=obj.MOVE;obj.pose=pose(t);change.world.collision_objects=[obj]
        if self.state=='detached':
            for obj in self.objects('base_link',t@self.parked):obj.operation=obj.MOVE;change.world.collision_objects.append(obj)
        if self.coarse_installed:
            obj=CollisionObject();obj.id='tool_rack_coarse';obj.header.frame_id='base_link';obj.operation=obj.REMOVE;change.world.collision_objects.append(obj)
        self.apply_scene(change);self.rack=t.copy();self.coarse_installed=False
    def install_coarse_obstacle(self):
        # Protect the high survey transit before the exact rack/tool pose is
        # known. Unknown yaw and 3 x 20 mm coarse uncertainty enlarge the CAD.
        radius=max(np.linalg.norm([x,y]) for x in [self.cfg['bounds_min_m'][0],self.cfg['bounds_max_m'][0]] for y in [self.cfg['bounds_min_m'][1],self.cfg['bounds_max_m'][1]])+.060
        root=np.eye(4);root[:3,3]=self.coarse+[0,0,.075]
        obj=CollisionObject();obj.id='tool_rack_coarse';obj.header.frame_id='base_link';obj.operation=obj.ADD;obj.pose=pose(root)
        obj.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[2*radius,2*radius,.150])];obj.primitive_poses=[pose(np.eye(4))]
        change=self.change();change.world.collision_objects=[obj]
        colour=ObjectColor();colour.id=obj.id;colour.color.r,colour.color.g,colour.color.b,colour.color.a=1.,.6,.1,.25
        change.object_colors=[colour];self.apply_scene(change);self.coarse_installed=True
    def observation(self,msg):
        with self.mutex:self.observe(msg)
    def perception_status(self,msg):
        with self.mutex:self.perception_detail=msg.data;self.perception_detail_at=time.monotonic()
    def observe(self,msg):
        if self.locked or self.pose_mode not in ('colour_edges','yolo'):return
        try:
            age=(self.get_clock().now().nanoseconds-msg.header.stamp.sec*10**9-msg.header.stamp.nanosec)/1e9
            if msg.header.frame_id!='base_link' or age<-.1 or age>1.:raise ValueError('Stale rack observation')
            p=msg.pose.pose;t=matrix([p.position.x,p.position.y,p.position.z],[p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w])
            if abs(t[2,3]-self.table_z)>.002 or t[2,2]<.999:raise ValueError('Rack not grounded on table')
            for x in [self.cfg['bounds_min_m'][0],self.cfg['bounds_max_m'][0]]:
                for y in [self.cfg['bounds_min_m'][1],self.cfg['bounds_max_m'][1]]:
                    q=np.linalg.inv(self.table)@t@np.array([x,y,0,1.])
                    if np.any(abs(q[:2])>self.size[:2]/2):raise ValueError('Rack footprint outside worktop')
            if not np.isfinite(msg.pose.covariance).all() or max(msg.pose.covariance[0],msg.pose.covariance[7])>.000025:raise ValueError('Rack covariance exceeds 5 mm')
            stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            if stamp<=self.last_stamp:return
            self.pose_rejection=''
            if self.candidates and (np.linalg.norm(t[:2,3]-self.candidates[0][:2,3])>.003 or np.linalg.norm(t[:3,:3]-self.candidates[0][:3,:3])>.04):self.candidates=[];self.stable=False
            self.candidates.append(t);self.candidates=self.candidates[-3:];self.last=time.monotonic();self.last_stamp=stamp
            if len(self.candidates)==3 and self.ready:
                avg=t.copy();avg[:2,3]=np.mean([x[:2,3] for x in self.candidates],axis=0)
                if np.linalg.norm(avg[:2,3]-self.rack[:2,3])>.0015 or np.linalg.norm(avg[:3,:3]-self.rack[:3,:3])>.015:self.move_rack(avg)
                self.stable=True;self.localised=True
        except Exception as e:self.stable=False;self.candidates=[];self.pose_rejection=str(e);self.get_logger().warning('Rack update rejected: '+str(e))
    def coarse_observation(self,msg):
        with self.mutex:
            age=(self.get_clock().now().nanoseconds-msg.header.stamp.sec*10**9-msg.header.stamp.nanosec)/1e9
            p=msg.pose.pose.position
            if msg.header.frame_id!='base_link' or not -.1<=age<=1. or not np.isfinite([p.x,p.y,p.z]).all():return
            if abs(p.z-self.table_z)>.002:return
            local=np.linalg.inv(self.table)@np.array([p.x,p.y,p.z,1.])
            if np.any(abs(local[:2])>self.size[:2]/2-.08):return
            stamp=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            if stamp<=self.coarse_stamp:return
            point=np.array([p.x,p.y,p.z])
            if self.coarse_samples and np.linalg.norm(point-self.coarse_samples[0])>.025:self.coarse_samples=[]
            self.coarse_samples.append(point);self.coarse_samples=self.coarse_samples[-3:]
            self.coarse_stamp=stamp
            if len(self.coarse_samples)==3:self.coarse=np.mean(self.coarse_samples,axis=0)
    def coarse_request(self,req,res):
        if self.busy:res.message='Tool exchange owns rack acquisition';return res
        if not self.ready:res.message='Tool/rack scene not ready';return res
        self.search_region()  # Overview must acquire a fresh object, not reuse a prior search.
        if self.pose_mode=='preset':
            try:
                # The simulation preset already has exact CAD position/yaw in
                # the scene. An unknown-yaw uncertainty box can engulf a valid
                # overview arm pose on a repeated cycle. Keep the actual mesh;
                # live colour/YOLO acquisition still installs its coarse guard.
                self.coarse=self.rack[:3,3].copy();self.search_region(self.coarse);res.success=True;res.message='Preset coarse rack location'
            except Exception as e:res.message=str(e)
            return res
        with self.mutex:
            after=self.get_clock().now().nanoseconds;self.coarse_samples=[];self.coarse=None
        end=time.monotonic()+12
        while time.monotonic()<end:
            with self.mutex:
                if self.coarse is not None and self.coarse_stamp>after:
                    try:self.install_coarse_obstacle()
                    except Exception as e:res.message='Coarse rack collision update failed: '+str(e);return res
                    self.search_region(self.coarse);res.success=True;res.message='Fresh coarse rack target; fine acquisition still required';return res
            time.sleep(.05)
        res.message='No fresh coherent rack detection in overview; check colour overlay and image-time TF';return res
    def search_region(self,centre=None):
        msg=PoseArray();msg.header.frame_id='base_link';msg.header.stamp=self.get_clock().now().to_msg()
        if centre is not None:
            root=np.eye(4);root[:3,3]=centre;msg.poses=[pose(root)]
        self.search_pub.publish(msg)
    def survey(self,h,pickup=False):
        self.phase(h,'FINE_LOCALISING_RACK')
        tc=from_transform(self.buf.lookup_transform('tool0','camera_color_optical_frame',Time()).transform)
        tool_from_cad=from_transform(self.buf.lookup_transform('tool0','dental_ee_cad_origin',Time()).transform)
        # Survey does not need docking clocking: retain the camera heading to
        # avoid a needless wrist spin. Physical insertion still uses rack CAD axes.
        aligned=self.rack@self.seat@np.linalg.inv(tool_from_cad)@tc
        current=from_transform(self.buf.lookup_transform('base_link','camera_color_optical_frame',Time()).transform)
        heading=current[:3,0].copy();heading[2]=0
        if np.linalg.norm(heading)<.05:heading=aligned[:3,0].copy();heading[2]=0
        heading/=np.linalg.norm(heading)
        down=np.array([0.,0.,-1.]);view=np.eye(4);view[:3,:3]=np.c_[heading,np.cross(down,heading),down]
        centre=self.coarse if pickup and self.coarse is not None else self.rack[:3,3]
        height=float(self.get_parameter('rack_survey_height_m').value)
        if not np.isfinite(height) or not .38<=height<=.60:raise RuntimeError('Rack survey optical height must be 0.38..0.60 m above the table')
        self.search_region(centre)
        view[:3,3]=centre+[0,0,height]
        # Motion compares both image headings by joint travel before dispatch.
        # The subsequent mechanical docking pose still uses the fixed rack axes.
        self.move(view@np.linalg.inv(tc),'view')
        time.sleep(.5);self.acquire()
        with self.mutex:self.locked=True;self.lock_pub.publish(Bool(data=True))
        return tool_from_cad
    def bench(self,client,data,label):
        self.check_cancel()
        if not client.wait_for_service(timeout_sec=3.):raise RuntimeError(label+' service unavailable')
        response=self.wait(client.call_async(SetBool.Request(data=data)),6,False)
        if not response.success:raise RuntimeError(label+': '+response.message)
        self.check_cancel()
    def select_servo(self,tool_id):
        self.check_cancel();self.releasing=True;self.servo_pending=True
        pending=self.servo.send_goal_async(ChangeTool.Goal(tool_id=tool_id))
        try:accepted=self.wait(pending,5)
        except Exception:
            def cancel_late(f):
                try:
                    h=f.result()
                    if h.accepted:
                        h.cancel_goal_async();h.get_result_async().add_done_callback(lambda _:setattr(self,'servo_pending',False))
                    else:self.servo_pending=False
                except Exception:pass
            pending.add_done_callback(cancel_late);raise
        if not accepted.accepted:self.servo_pending=False;raise RuntimeError('Servo rejected '+tool_id)
        self.active_servo=accepted
        if self.cancel_requested:accepted.cancel_goal_async()
        future=accepted.get_result_async()
        future.add_done_callback(lambda _:setattr(self,'servo_pending',False))
        try:result=self.wait(future,15,False).result
        finally:self.active_servo=None
        self.check_cancel()
        if not result.success:raise RuntimeError(result.message)
    def pick_goal(self,request):
        with self.mutex:
            if not self.allowed or not self.ready or self.busy or self.motion_pending or self.servo_pending or self.state!='detached' or request.tool_id!='brush' or (self.coarse is None and self.pose_mode!='preset'):return GoalResponse.REJECT
            self.busy=True;self.cancel_requested=False;return GoalResponse.ACCEPT
    def pickup(self,h):
        result=ChangeTool.Result();self.close_started=False;dispatched=False
        try:
            tool_from_cad=self.survey(h,pickup=True)
            above=self.rack@self.seat;above[2,3]+=self.approach_distance
            seated=self.rack@self.parked
            self.phase(h,'MOVING_ABOVE_STORED_TOOL');self.move(above@np.linalg.inv(tool_from_cad))
            # Opening serial here is safe: the arm is empty and the stored tool
            # is supported. Initialise the key before using the rack service.
            self.phase(h,'PREPARING_PICKUP');dispatched=True
            self.bench(self.key,False,'Key UNLOCK')
            if self.use_rack_gripper:self.bench(self.rack_servo,False,'Rack OPEN')
            self.phase(h,'INSERTING_EMPTY');self.move(seated@np.linalg.inv(tool_from_cad),'rack_pick_insert')
            # The servo action clamps only now, after successful full insertion,
            # immediately before key LOCK; it then opens the rack for withdrawal.
            self.phase(h,'LOCKING_TOOL');self.select_servo('brush')
            self.model(True);self.releasing=False
            self.phase(h,'WITHDRAWING_TOOL');self.move(above@np.linalg.inv(tool_from_cad),'rack_pick_retract')
            self.locked=False;result.success=True;result.message='Tool locked, rack opened and attached tool withdrawn'
        except Exception as e:
            if dispatched or self.close_started:self.state='unknown';self.state_pub.publish(String(data='unknown'))
            else:self.locked=False
            result.message='Tool pickup stopped: '+str(e);self.get_logger().error(result.message)
        finally:
            was_cancelled=self.cancel_requested;self.releasing=False
        if was_cancelled:
            while rclpy.ok() and not h.is_cancel_requested:time.sleep(.001)
            h.canceled()
        elif result.success:h.succeed()
        else:h.abort()
        self.busy=False
        return result
    def acquire(self):
        if not self.ready:raise RuntimeError('Tool/rack scene not ready')
        if self.pose_mode=='preset':
            if self.coarse_installed:self.move_rack(self.rack)
            self.stable=True;return
        with self.mutex:
            self.locked=False;self.stable=False;self.candidates=[];after=self.get_clock().now().nanoseconds;end=time.monotonic()+12
        while time.monotonic()<end:
            self.check_cancel()
            with self.mutex:
                if self.stable and self.last_stamp>after:
                    centre=np.mean([x[:2,3] for x in self.candidates],axis=0)
                    if max(np.linalg.norm(x[:2,3]-centre) for x in self.candidates)<=.001:
                        final=self.candidates[-1].copy();final[:2,3]=centre
                        yaw=np.arctan2(np.mean([x[1,0] for x in self.candidates]),np.mean([x[0,0] for x in self.candidates]))
                        c,s=np.cos(yaw),np.sin(yaw);final[:3,:3]=[[c,-s,0],[s,c,0],[0,0,1]]
                        self.move_rack(final);return
            time.sleep(.05)
        raise RuntimeError('No fresh stable rack pose; '+self.acquisition_detail())
    def acquisition_detail(self):
        with self.mutex:
            detail=f'{len(self.candidates)}/3 settled poses'
            if self.candidates:
                centre=np.mean([x[:2,3] for x in self.candidates],axis=0)
                spread=max(np.linalg.norm(x[:2,3]-centre) for x in self.candidates)
                detail+=f', XY spread {spread*1000:.2f} mm (limit 1.00 mm)'
            if self.last_stamp:
                age=(self.get_clock().now().nanoseconds-self.last_stamp)/1e9
                detail+=f', last fine pose age {age:.2f} s'
            if self.pose_rejection:detail+='; pose rejected: '+self.pose_rejection
            if self.perception_detail and time.monotonic()-self.perception_detail_at<=3.:
                detail+='; '+self.perception_detail
            else:detail+='; no recent rack detector status; check colour overlay and image-time TF'
            return detail
    def acquire_request(self,req,res):
        if self.busy:res.message='Tool return owns rack localisation';return res
        try:self.acquire();res.success=True;res.message='Rack pose accepted by MoveIt'
        except Exception as e:res.message=str(e)
        return res
    def lock_request(self,req,res):
        if self.busy:res.message='Tool return owns the rack lock until withdrawal';return res
        if req.data and not self.stable:res.message='Rack not stable';return res
        self.locked=req.data;self.lock_pub.publish(Bool(data=self.locked));res.success=True;return res
    def command(self,msg):
        self.last_command=msg.data
        if self.ready and not self.releasing and not (msg.data=='none' and self.state=='detached') and not (msg.data=='brush' and self.state=='attached'):
            self.state='unknown';self.state_pub.publish(String(data=self.state))
            if self.active_motion is not None:self.active_motion.cancel_goal_async()
    def confirm_attached(self,req,res):
        if self.busy or self.last_command!='brush':res.message='Physically attach/lock the tool with ChangeTool brush, then confirm';return res
        try:self.model(True);self.locked=False;res.success=True;res.message='Operator-confirmed attached tool installed in scene'
        except Exception as e:res.message=str(e)
        return res
    def tick(self):
        try:
            if not self.ready:
                if not self.apply.service_is_ready() or not self.get.service_is_ready():return
                if not any(o.id=='tool_rack' for o in self.scene().world.collision_objects):return
                expected='none' if self.pickup_first else 'brush'
                if self.last_command!=expected:raise RuntimeError('Initial tool controller state must be '+expected+' before installing scene')
                self.model(not self.pickup_first);self.ready=True
            if self.pose_mode!='preset' and not self.locked and time.monotonic()-self.last>1.5:self.stable=False
            now=self.get_clock().now().to_msg();frames=[]
            for child,t in [('tool_rack',self.rack)]:
                m=TransformStamped();m.header.frame_id='base_link';m.header.stamp=now;m.child_frame_id=child;m.transform.translation.x,m.transform.translation.y,m.transform.translation.z=t[:3,3].tolist();m.transform.rotation.x,m.transform.rotation.y,m.transform.rotation.z,m.transform.rotation.w=quaternion(t[:3,:3]).tolist();frames.append(m)
            root=from_transform(self.buf.lookup_transform('base_link','dental_ee_cad_origin',Time()).transform) if self.model_attached else self.rack@self.parked
            tip=root@matrix(self.geometry['brush']['tip_xyz_m'],[1,0,0,0]);m=TransformStamped();m.header.frame_id='base_link';m.header.stamp=now;m.child_frame_id='dental_tool_tip';m.transform.translation.x,m.transform.translation.y,m.transform.translation.z=tip[:3,3].tolist();m.transform.rotation.x,m.transform.rotation.y,m.transform.rotation.z,m.transform.rotation.w=quaternion(tip[:3,:3]).tolist();frames.append(m);self.tf.sendTransform(frames)
            self.stable_pub.publish(Bool(data=self.stable));self.lock_pub.publish(Bool(data=self.locked));p=PoseStamped();p.header.frame_id='base_link';p.header.stamp=now;p.pose=pose(self.rack);self.pose_pub.publish(p)
        except Exception as e:
            if time.monotonic()-self.last_error>5:
                self.get_logger().warning('Rack/tool scene: '+str(e));self.last_error=time.monotonic()
    def goal(self,request):
        with self.mutex:
            if not self.allowed or not self.ready or self.busy or self.motion_pending or self.servo_pending or self.state!='attached' or not self.localised or request.tool_id!='brush':return GoalResponse.REJECT
            self.busy=True;self.cancel_requested=False;return GoalResponse.ACCEPT
    def phase(self,h,text):
        self.check_cancel();h.publish_feedback(ChangeTool.Feedback(phase=text))
    def move(self,t,kind='ompl'):
        for attempt in range(2):
            result=self._move_once(t,kind)
            if result.success and result.executed:return
            # OMPL is stochastic. A rejected candidate has sent no controller
            # trajectory, so allow one fresh plan from the unchanged arm state.
            # Execution/preflight failures and close insertion never retry.
            if attempt==0 and kind in ('ompl','view') and not result.planned and not result.executed and result.message.startswith('Trajectory rejected:'):
                self.check_cancel();self.get_logger().warning('Rack transit replanning once: '+result.message)
                continue
            if kind in ('ompl','view') and not result.planned and not result.executed and result.message.startswith((
                'Trajectory rejected:', 'Direct joint path meets an obstacle:',
                'IK exceeds the configured', 'MoveIt IK failed', 'MoveIt failed to generate a trajectory')):
                raise TransitPlanRejected(result.message)
            raise RuntimeError(result.message)
    def _move_once(self,t,kind):
        self.check_cancel()
        if self.state=='unknown':raise RuntimeError('Tool state unknown; operator recovery required')
        g=MoveToPose.Goal();g.execute=True;g.planning_mode=kind;g.target_pose.header.frame_id='base_link';g.target_pose.pose=pose(t)
        self.motion_pending=True
        pending=self.motion.send_goal_async(g,feedback_callback=lambda m:setattr(self,'close_started',True) if kind.startswith('rack_') and m.feedback.phase=='EXECUTING' else None)
        try:accepted=self.wait(pending,8)
        except Exception:
            self.close_started=True
            def cancel_late(f):
                try:
                    handle=f.result()
                    if handle.accepted:
                        handle.cancel_goal_async();handle.get_result_async().add_done_callback(lambda _:setattr(self,'motion_pending',False))
                    else:self.motion_pending=False
                except Exception:pass
            pending.add_done_callback(cancel_late);raise
        if not accepted.accepted:self.motion_pending=False;raise RuntimeError('Motion rejected rack waypoint')
        self.active_motion=accepted;f=accepted.get_result_async()
        try:
            self.check_cancel()
            if self.state=='unknown':accepted.cancel_goal_async();raise RuntimeError('Tool state changed during motion acceptance')
            r=self.wait(f,180).result
        except Exception:
            self.close_started=True
            accepted.cancel_goal_async()
            # Do not release ownership or change the model until the motion
            # server has reported a terminal result. A stop request alone is
            # not evidence that the controller has stopped.
            while rclpy.ok() and not f.done():time.sleep(.02)
            raise
        finally:
            self.active_motion=None
            if f.done():self.motion_pending=False
        self.check_cancel()
        return r
    def deposit(self,h):
        result=ChangeTool.Result();dispatched=False;self.close_started=False
        try:
            if not self.stable and self.pose_mode=='preset':self.stable=True
            tool_from_cad=self.survey(h)
            seated=self.rack@self.seat;above=seated.copy();above[2,3]+=self.approach_distance
            release=seated.copy();release[2,3]+=self.release_clearance
            if self.use_rack_gripper:
                self.phase(h,'OPENING_RACK')
                self.bench(self.rack_servo,False,'Rack OPEN')
            self.phase(h,'MOVING_ABOVE_RACK');self.move(above@np.linalg.inv(tool_from_cad))
            self.phase(h,'INSERTING_TOOL');self.move(release@np.linalg.inv(tool_from_cad),'rack_insert')
            self.phase(h,'RELEASING_TOOL');dispatched=True;self.select_servo('none')
            self.model(False);self.releasing=False
            self.phase(h,'WITHDRAWING_EMPTY');self.move(above@np.linalg.inv(tool_from_cad),'rack_retract')
            # Rack stays CLAMPED while parked; the next pickup opens it before insertion.
            self.locked=False;result.success=True;result.message='Tool released, stored in rack and empty end effector withdrawn'
        except Exception as e:
            # An acknowledged command is not a physical release sensor. Ambiguous
            # outcomes require recovery; never withdraw or issue another servo command.
            if dispatched or self.close_started:self.state='unknown';self.state_pub.publish(String(data='unknown'))
            else:self.locked=False
            result.message='Tool return stopped: '+str(e);self.get_logger().error(result.message)
        finally:
            was_cancelled=self.cancel_requested;self.releasing=False
        if was_cancelled:
            while rclpy.ok() and not h.is_cancel_requested:time.sleep(.001)
            h.canceled()
        elif result.success:h.succeed()
        else:h.abort()
        self.busy=False
        return result

def main():
    rclpy.init();node=RackManager();executor=MultiThreadedExecutor(num_threads=6);executor.add_node(node)
    try:executor.spin()
    except KeyboardInterrupt:pass
    finally:executor.shutdown();node.destroy_node();rclpy.shutdown()
