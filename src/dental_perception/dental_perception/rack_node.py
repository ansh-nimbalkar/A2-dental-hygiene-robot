"""Keyed outlines or optional YOLO rack localisation. No motion."""
import time
import textwrap
from array import array as byte_array
from collections import deque
from pathlib import Path
import cv2
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image,CameraInfo
from geometry_msgs.msg import PoseWithCovarianceStamped,PoseArray
from std_msgs.msg import String
from tf2_ros import Buffer,TransformListener
from ament_index_python.packages import get_package_share_directory
from .rack_geometry import fine_rack_pose,decode_pose_candidates,select_rack_candidate,table_depth_bias,rack_search_box,from_transform,quaternion,unrotate_candidates,RackAmbiguous
from .rack_colour import verify_colour_depth
from .rack_edges import colour_rack_edges,edge_geometry


def overlay_message(image,header):
    """Pack standard BGR bytes without cv_bridge's OpenCV enum lookup.

    Humble cv_bridge's lookup is incompatible with the installed OpenCV 5 wheel.
    ROS Image layout itself is unchanged; preserve acquisition time and frame.
    """
    if image.dtype!=np.uint8 or image.ndim!=3 or image.shape[2]!=3:
        raise ValueError('Rack overlay requires a uint8 BGR image')
    msg=Image();msg.header=header;msg.height,msg.width=image.shape[:2]
    # Humble validates an ordinary bytes sequence byte by byte in Python.
    # A correctly typed array uses its direct buffer path (same wire bytes).
    msg.encoding='bgr8';msg.is_bigendian=0;msg.step=msg.width*3;msg.data=byte_array('B',image.tobytes())
    return msg


def ready_rgbd(colours,depths,info,buffer,now_ns,after_ns,max_age_s=.65,require_depth=True):
    """Newest fresh exposure whose exact robot TF has already arrived.

    Do not block the executor on the newest image or substitute the latest TF.
    A slightly earlier exposure remains valid during TF delivery. Colour mode
    uses RGB/CameraInfo/TF; synchronised depth is optional verification data.
    """
    stamp=lambda m:m.header.stamp.sec*10**9+m.header.stamp.nanosec
    colours=list(colours);depths=list(depths)
    if not colours or (require_depth and not depths) or info is None:
        raise ValueError('Waiting for registered rack RGB-D/CameraInfo')
    error='No fresh synchronised rack RGB-D'
    for colour in reversed(colours):
        exposure=stamp(colour)
        if exposure<=after_ns or not -.1e9<=now_ns-exposure<=max_age_s*1e9:continue
        depth=min(depths,key=lambda m:abs(stamp(m)-exposure)) if depths else None
        if depth is not None and colour.header.frame_id!=depth.header.frame_id:
            error='Rack depth must be colour registered';depth=None
        if depth is not None and abs(stamp(depth)-exposure)>.05e9:depth=None
        if require_depth and depth is None:continue
        if info.header.frame_id!=colour.header.frame_id:
            error='Rack depth must be colour registered';continue
        try:
            tf=buffer.lookup_transform('base_link',colour.header.frame_id,Time.from_msg(colour.header.stamp))
        except Exception as failure:
            error='Waiting for fresh exposure-time robot TF: '+str(failure);continue
        return colour,depth,tf
    raise ValueError(error)


class RackPerception(Node):
    def __init__(self):
        super().__init__('rack_perception');cv2.setNumThreads(1)
        self.sensor_group=ReentrantCallbackGroup()
        self.mode=self.declare_parameter('rack_pose_mode','colour_edges').value
        self.declare_parameter('depth_verification',True)
        self.model=self.declare_parameter('rack_model','').value
        self.table_z=self.declare_parameter('table_height_m',0.).value
        self.side=self.declare_parameter('input_size',640).value
        cfg=self.declare_parameter('rack_config',str(Path(get_package_share_directory('dental_description'))/'config/rack.yaml')).value
        config=yaml.safe_load(Path(cfg).read_text());self.cad=np.array(config['keypoints_m'])
        self.colour_settings=config.get('colour_features',{})
        self.extension=float(config.get('upper_extension_m',0.))
        self.edge_settings=config.get('edge_features',{})
        if self.mode=='colour_edges':
            if not self.edge_settings:raise ValueError('colour_edges requires edge_features in rack_config')
            edge_geometry(self.edge_settings,self.extension)
        if not np.isfinite(self.extension) or not 0<=self.extension<=.020:raise ValueError('Rack upper extension must be 0..20 mm')
        self.cad[:,2]+=self.extension
        if self.mode=='colour_edges' and abs(edge_geometry(self.edge_settings,self.extension)[3]-self.cad[0,2])>1e-6:
            raise ValueError('Rack outline and fastener lid-height datums disagree')
        self.clearance=float(config.get('release_clearance_m',.003)) if self.declare_parameter('use_rack_gripper',True).value else 0.
        self.get_logger().info(f'Rack upper-body extension {self.extension*1000:.1f} mm; lid/fasteners {(self.extension+.0688)*1000:.1f} mm, entrance {(self.extension+.100)*1000:.1f} mm above rack base; base stays on table')
        self.attachment='unknown'
        self.search_centre=None
        self.detector_rotation=0
        self.search_sub=self.create_subscription(PoseArray,'/dental/workcell/rack_search_region',self.search_region,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL),callback_group=self.sensor_group)
        self.attachment_sub=self.create_subscription(String,'/dental/tools/attachment_state',lambda m:setattr(self,'attachment',m.data),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL),callback_group=self.sensor_group)
        self.bridge=CvBridge();self.rgb=deque(maxlen=16);self.depth=deque(maxlen=16);self.info=None;self.last=0
        self.buf=Buffer();self.listener=TransformListener(self.buf,self)
        self.pub=self.create_publisher(PoseWithCovarianceStamped,'/dental/perception/rack_pose',10)
        self.coarse_pub=self.create_publisher(PoseWithCovarianceStamped,'/dental/perception/rack_coarse_pose',10)
        self.overlay=self.create_publisher(Image,'/dental/perception/rack_overlay',1)
        self.status=self.create_publisher(String,'/dental/perception/rack_status',10)
        self.subs=[self.create_subscription(Image,'/camera/camera/color/image_raw',self.rgb.append,qos_profile_sensor_data,callback_group=self.sensor_group),self.create_subscription(Image,'/camera/camera/aligned_depth_to_color/image_raw',self.depth.append,qos_profile_sensor_data,callback_group=self.sensor_group),self.create_subscription(CameraInfo,'/camera/camera/color/camera_info',lambda m:setattr(self,'info',m),qos_profile_sensor_data,callback_group=self.sensor_group)]
        self.net=None;self.warned=0
        if self.mode=='yolo' and self.model:
            self.net=cv2.dnn.readNetFromONNX(self.model)
        elif self.mode not in ('preset','yolo','colour_edges'):raise ValueError('rack_pose_mode must be preset, colour_edges or yolo')
        self.get_logger().info('Rack localisation method: '+self.mode)
        self.timer=self.create_timer(.5,self.detect)
    def search_region(self,msg):
        self.search_centre=None
        if msg.header.frame_id!='base_link' or len(msg.poses)!=1:return
        p=msg.poses[0].position;centre=np.array([p.x,p.y,p.z])
        if np.isfinite(centre).all() and abs(centre[2]-self.table_z)<.002:self.search_centre=centre
    def publish_pose(self,publisher,pose,colour,sigma):
        age=(self.get_clock().now().nanoseconds-self.last)/1e9
        if age>1.:raise ValueError(f'Rack frame is stale: image age {age:.2f} s exceeds 1.00 s')
        msg=PoseWithCovarianceStamped();msg.header.stamp=colour.header.stamp;msg.header.frame_id='base_link'
        msg.pose.pose.position.x,msg.pose.pose.position.y,msg.pose.pose.position.z=pose[:3,3].tolist()
        q=quaternion(pose[:3,:3]);msg.pose.pose.orientation.x,msg.pose.pose.orientation.y,msg.pose.pose.orientation.z,msg.pose.pose.orientation.w=q.tolist()
        for axis in range(3):msg.pose.covariance[axis*7]=sigma**2
        msg.pose.covariance[35]=np.deg2rad(1.)**2 if sigma<.005 else np.pi**2
        publisher.publish(msg)
    @staticmethod
    def stamp(m):return m.header.stamp.sec*10**9+m.header.stamp.nanosec
    def draw_geometry(self,image,pose,pixels,scores,k,d,base,parked,colour=(40,230,40),observed_edges=None):
        if observed_edges is None:
            for i,(p,s) in enumerate(zip(pixels,scores)):
                if s>=.5:cv2.circle(image,tuple(np.rint(p).astype(int)),4,(0,200,255),2);cv2.putText(image,str(i),tuple(np.rint(p+[5,-5]).astype(int)),0,.5,(0,200,255),1)
        else:
            for p in observed_edges:cv2.circle(image,tuple(np.rint(p).astype(int)),2,(0,255,80),-1)
            cv2.putText(image,'green dots: measured outer edges; outlines/circle: CAD', (12,image.shape[0]-12),0,.45,(0,255,80),1,cv2.LINE_AA)
        cam=np.linalg.inv(base)@pose
        projected=cv2.projectPoints(self.cad[:4],cv2.Rodrigues(cam[:3,:3])[0],cam[:3,3],k,d)[0].reshape(-1,2)
        if observed_edges is None:
            for point in np.rint(projected).astype(int):cv2.drawMarker(image,tuple(point),colour,cv2.MARKER_CROSS,12,2)
        angles=np.linspace(0,2*np.pi,100)
        height=self.extension+(.108+self.clearance if parked else .100)
        for radius in ((.021,.0415) if parked else (.0275,.041)):
            ring=np.c_[radius*np.cos(angles),radius*np.sin(angles),np.full(100,height)]
            drawn=cv2.projectPoints(ring,cv2.Rodrigues(cam[:3,:3])[0],cam[:3,3],k,d)[0]
            cv2.polylines(image,[np.rint(drawn).astype(np.int32)],True,colour,2)
        lid=np.array([[-.031,-.056,.0688],[.074,-.056,.0688],[.074,.056,.0688],[-.031,.056,.0688]])
        lid[:,2]+=self.extension
        drawn=cv2.projectPoints(lid,cv2.Rodrigues(cam[:3,:3])[0],cam[:3,3],k,d)[0]
        cv2.polylines(image,[np.rint(drawn).astype(np.int32)],True,colour,2)
        axis=cv2.projectPoints(np.array([[0.,0.,.100+self.extension],[.060,0.,.100+self.extension]]),cv2.Rodrigues(cam[:3,:3])[0],cam[:3,3],k,d)[0].reshape(-1,2)
        start,end=np.rint(axis).astype(int);cv2.arrowedLine(image,tuple(start),tuple(end),colour,2)
        cv2.putText(image,'motor +X',tuple(end),0,.5,colour,1,cv2.LINE_AA)
    def detect(self):
        if self.mode=='preset' or not self.rgb:return
        colour=self.rgb[-1]
        if self.stamp(colour)==self.last:return
        image=None;coarse_valid=False;expected_overview=False;observed_edges=None
        started=time.monotonic()
        colour_mode=self.mode=='colour_edges'
        verify_depth=not colour_mode or bool(self.get_parameter('depth_verification').value)
        try:
            if self.mode=='yolo' and self.net is None:raise ValueError('Set rack_model to the trained five-keypoint YOLOv8 ONNX file')
            colour,depth,tf=ready_rgbd(self.rgb,self.depth,self.info,self.buf,self.get_clock().now().nanoseconds,self.last,require_depth=not colour_mode)
            self.last=self.stamp(colour)
            image=self.bridge.imgmsg_to_cv2(colour,'bgr8').copy()
            raw_image=image.copy()
            h,w=image.shape[:2]
            k=np.array(self.info.k).reshape(3,3);d=np.array(self.info.d)
            base=from_transform(tf.transform)
            if self.info.width!=w or self.info.height!=h:raise ValueError('Rack RGB and CameraInfo resolutions must match')
            metric=None
            if verify_depth and depth is not None and depth.encoding in ('16UC1','32FC1'):
                metric=self.bridge.imgmsg_to_cv2(depth).astype(np.float32)
                if depth.encoding=='16UC1':metric*=.001
                if metric.shape!=image.shape[:2]:metric=None
            if not colour_mode and metric is None:raise ValueError('Rack requires registered metric depth matching RGB dimensions')
            seed=self.search_centre
            landmark_pose=None;fit_error=0.
            if colour_mode:
                landmark_pose,pixels,fit_error,edge_count,observed_edges,edge_ids=colour_rack_edges(
                    raw_image,k,d,base,self.table_z,self.colour_settings,self.edge_settings,self.extension)
                scores=np.isfinite(pixels).all(1).astype(float)
                if seed is not None and np.linalg.norm(landmark_pose[:2,3]-seed[:2])>.10:
                    raise ValueError('Coloured rack moved outside acquired search region; reacquire from overview')
                box=rack_search_box(landmark_pose[:3,3],k,d,base,self.table_z,image.shape,upper_extension=self.extension)
                # RGB supplies the survey target. Consistent contradictory depth
                # vetoes fine acquisition while allowing a better survey view.
                self.publish_pose(self.coarse_pub,landmark_pose,colour,.02);coarse_valid=True
                self.draw_geometry(image,landmark_pose,pixels,scores,k,d,base,self.attachment=='detached',colour=(60,210,255),observed_edges=observed_edges)
                depth_status=(verify_colour_depth(metric,pixels,k,d,base,self.table_z+self.cad[0,2],
                    self.edge_settings['strip_width_m'],sample_label='edges')
                    if verify_depth else 'DEPTH OFF | RGB/CAD')
            elif seed is None:
                # One inference per fresh frame. Search camera headings on a
                # miss, then retain the successful heading for stable tracking.
                rotated=np.ascontiguousarray(np.rot90(raw_image,self.detector_rotation));rh,rw=rotated.shape[:2]
                scale=min(self.side/rw,self.side/rh);resized=cv2.resize(rotated,(round(rw*scale),round(rh*scale)));canvas=np.full((self.side,self.side,3),114,np.uint8);x=(self.side-resized.shape[1])//2;y=(self.side-resized.shape[0])//2;canvas[y:y+resized.shape[0],x:x+resized.shape[1]]=resized
                self.net.setInput(cv2.dnn.blobFromImage(canvas,1/255.,swapRB=True));out=self.net.forward()
                try:
                    candidates=unrotate_candidates(decode_pose_candidates(out,self.side,rotated.shape),self.detector_rotation,image.shape)
                    candidate,coarse=select_rack_candidate(candidates,metric,k,d,base,self.table_z,self.extension)
                except RackAmbiguous:raise
                except ValueError:
                    self.detector_rotation=(self.detector_rotation+1)%4
                    raise
                for other in candidates:
                    ox,oy,ow,oh=np.rint(other[3]).astype(int)
                    cv2.rectangle(image,(ox,oy),(ox+ow,oy+oh),(110,110,110),1)
                pixels,scores,confidence,box=candidate
                self.publish_pose(self.coarse_pub,coarse,colour,.02);coarse_valid=True
            else:
                box=rack_search_box(seed,k,d,base,self.table_z,image.shape,image=raw_image,parked=self.attachment=='detached',clearance=self.clearance,upper_extension=self.extension)
                pixels,scores=np.zeros((5,2)),np.zeros(5)
            x,y,w,h=np.rint(box).astype(int);cv2.rectangle(image,(x,y),(x+w,y+h),(255,180,0),2)
            # Geometry uses the original RGB-D, never the annotated image.
            if self.attachment not in ('attached','detached'):raise ValueError('Waiting for a known tool attachment state')
            parked=self.attachment=='detached'
            if colour_mode:
                if base[2,2]>-.94 or base[2,3]-self.table_z>.60:
                    expected_overview=True
                    raise ValueError('Colour overview acquired; fine pose requires a close near-vertical survey')
                pose=landmark_pose;rim_error=0.
            else:
                bias=table_depth_bias(metric,box,k,d,base,self.table_z)
                # Preserve complete contours and lid corners for the legacy fit.
                fine_box=np.array(box,float);padding=np.maximum(fine_box[2:]*.10,8.)
                fine_box[:2]-=padding;fine_box[2:]+=2*padding
                pose,rim_error=fine_rack_pose(metric,fine_box,k,d,base,self.table_z,parked,self.clearance,image=raw_image,depth_bias=bias,upper_extension=self.extension)
            age=(self.get_clock().now().nanoseconds-self.last)/1e9
            if age>1.:raise ValueError(f'Rack inference too slow; image age {age:.2f} s, processing {time.monotonic()-started:.2f} s (age limit 1.00 s)')
            self.publish_pose(self.pub,pose,colour,max(.0007,rim_error,fit_error))
            if seed is not None:
                self.publish_pose(self.coarse_pub,pose,colour,.02);coarse_valid=True
            self.draw_geometry(image,pose,pixels,scores,k,d,base,parked,observed_edges=observed_edges)
            if self.mode=='colour_edges':
                text=f'RACK FINE | edges {edge_count}/4 + orange L | fit {fit_error*1000:.2f}mm | {depth_status} | CAD entrance'
            else:
                method='geometry search' if seed is not None else 'YOLO + geometry'
                text=f'RACK FINE | {"parked flange" if parked else "empty rim"} | {method} | rim {rim_error*1000:.2f}mm | bias {bias*1000:+.1f}mm'
        except Exception as error:
            text=('RACK COARSE ONLY | ' if coarse_valid else 'RACK NOT VALID | ')+str(error)
            if not expected_overview and time.monotonic()-self.warned>5:self.get_logger().warning(text);self.warned=time.monotonic()
        if image is None:
            try:image=self.bridge.imgmsg_to_cv2(colour,'bgr8').copy()
            except Exception:image=np.zeros((120,960,3),np.uint8)
        status_colour=(70,230,90) if text.startswith('RACK FINE') else ((60,210,255) if coarse_valid else (80,90,255))
        lines=textwrap.wrap(text,width=max(35,int((image.shape[1]-16)/10)))[:3]
        cv2.rectangle(image,(0,0),(image.shape[1],8+24*len(lines)),(25,25,25),-1)
        for index,line in enumerate(lines):
            cv2.putText(image,line,(8,24+24*index),0,.55,status_colour,1,cv2.LINE_AA)
        self.status.publish(String(data=text))
        self.overlay.publish(overlay_message(image,colour.header))

def main():
    rclpy.init();node=RackPerception();executor=MultiThreadedExecutor(num_threads=3);executor.add_node(node)
    try:executor.spin()
    except KeyboardInterrupt:pass
    finally:executor.shutdown();node.destroy_node();rclpy.shutdown()
