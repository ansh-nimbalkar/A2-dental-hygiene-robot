"""Optional YOLOv8-pose/registered-depth rack localisation. No robot commands."""
import time
from collections import deque
from pathlib import Path
import cv2
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data,QoSProfile,DurabilityPolicy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image,CameraInfo
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import String
from tf2_ros import Buffer,TransformListener
from ament_index_python.packages import get_package_share_directory
from .rack_geometry import coarse_rack_pose,fine_rack_pose,decode_pose_output,from_transform,quaternion

class RackPerception(Node):
    def __init__(self):
        super().__init__('rack_perception');cv2.setNumThreads(1)
        self.mode=self.declare_parameter('rack_pose_mode','preset').value
        self.model=self.declare_parameter('rack_model','').value
        self.table_z=self.declare_parameter('table_height_m',0.).value
        self.side=self.declare_parameter('input_size',640).value
        cfg=self.declare_parameter('rack_config',str(Path(get_package_share_directory('dental_description'))/'config/rack.yaml')).value
        config=yaml.safe_load(Path(cfg).read_text());self.cad=np.array(config['keypoints_m'])
        self.clearance=float(config.get('release_clearance_m',.003)) if self.declare_parameter('use_rack_gripper',True).value else 0.
        self.attachment='unknown'
        self.attachment_sub=self.create_subscription(String,'/dental/tools/attachment_state',lambda m:setattr(self,'attachment',m.data),QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.bridge=CvBridge();self.rgb=deque(maxlen=6);self.depth=deque(maxlen=6);self.info=None;self.last=0
        self.buf=Buffer();self.listener=TransformListener(self.buf,self)
        self.pub=self.create_publisher(PoseWithCovarianceStamped,'/dental/perception/rack_pose',10)
        self.coarse_pub=self.create_publisher(PoseWithCovarianceStamped,'/dental/perception/rack_coarse_pose',10)
        self.overlay=self.create_publisher(Image,'/dental/perception/rack_overlay',1)
        self.subs=[self.create_subscription(Image,'/camera/camera/color/image_raw',self.rgb.append,qos_profile_sensor_data),self.create_subscription(Image,'/camera/camera/aligned_depth_to_color/image_raw',self.depth.append,qos_profile_sensor_data),self.create_subscription(CameraInfo,'/camera/camera/color/camera_info',lambda m:setattr(self,'info',m),qos_profile_sensor_data)]
        self.net=None;self.warned=0
        if self.mode=='yolo' and self.model:
            self.net=cv2.dnn.readNetFromONNX(self.model)
        elif self.mode not in ('preset','yolo'):raise ValueError('rack_pose_mode must be preset or yolo')
        self.timer=self.create_timer(.5,self.detect)
    def publish_pose(self,publisher,pose,colour,sigma):
        if (self.get_clock().now().nanoseconds-self.last)>1.e9:raise ValueError('Rack frame is stale')
        msg=PoseWithCovarianceStamped();msg.header.stamp=colour.header.stamp;msg.header.frame_id='base_link'
        msg.pose.pose.position.x,msg.pose.pose.position.y,msg.pose.pose.position.z=pose[:3,3].tolist()
        q=quaternion(pose[:3,:3]);msg.pose.pose.orientation.x,msg.pose.pose.orientation.y,msg.pose.pose.orientation.z,msg.pose.pose.orientation.w=q.tolist()
        for axis in range(3):msg.pose.covariance[axis*7]=sigma**2
        msg.pose.covariance[35]=np.deg2rad(1.)**2 if sigma<.005 else np.pi**2
        publisher.publish(msg)
    @staticmethod
    def stamp(m):return m.header.stamp.sec*10**9+m.header.stamp.nanosec
    def detect(self):
        if self.mode=='preset' or not self.rgb:return
        colour=self.rgb[-1]
        if self.stamp(colour)==self.last:return
        self.last=self.stamp(colour);image=self.bridge.imgmsg_to_cv2(colour,'bgr8').copy();coarse_valid=False
        try:
            if self.net is None:raise ValueError('Set rack_model to the trained five-keypoint YOLOv8 ONNX file')
            if self.info is None or not self.depth:raise ValueError('Waiting for registered rack RGB-D/CameraInfo')
            depth=min(self.depth,key=lambda m:abs(self.stamp(m)-self.last))
            if abs(self.stamp(depth)-self.last)>.05e9 or (self.get_clock().now().nanoseconds-self.last)>.65e9:raise ValueError('No fresh synchronised rack RGB-D')
            if colour.header.frame_id!=depth.header.frame_id or self.info.header.frame_id!=colour.header.frame_id:raise ValueError('Rack depth must be colour registered')
            h,w=image.shape[:2];scale=min(self.side/w,self.side/h);resized=cv2.resize(image,(round(w*scale),round(h*scale)));canvas=np.full((self.side,self.side,3),114,np.uint8);x=(self.side-resized.shape[1])//2;y=(self.side-resized.shape[0])//2;canvas[y:y+resized.shape[0],x:x+resized.shape[1]]=resized
            self.net.setInput(cv2.dnn.blobFromImage(canvas,1/255.,swapRB=True));out=self.net.forward()
            pixels,scores,confidence,box=decode_pose_output(out,self.side,image.shape,with_box=True)
            k=np.array(self.info.k).reshape(3,3);d=np.array(self.info.d)
            base=from_transform(self.buf.lookup_transform('base_link',colour.header.frame_id,Time.from_msg(colour.header.stamp)).transform)
            metric=self.bridge.imgmsg_to_cv2(depth).astype(np.float32)
            if metric.shape!=image.shape[:2] or self.info.width!=w or self.info.height!=h:
                raise ValueError('Rack RGB, aligned depth and CameraInfo resolutions must match')
            if depth.encoding=='16UC1':metric*=.001
            elif depth.encoding!='32FC1':raise ValueError('Unsupported rack depth encoding')
            coarse=coarse_rack_pose(metric,box,k,d,base,self.table_z)
            self.publish_pose(self.coarse_pub,coarse,colour,.02)
            coarse_valid=True
            x,y,w,h=np.rint(box).astype(int);cv2.rectangle(image,(x,y),(x+w,y+h),(255,180,0),2)
            # Geometry uses the original RGB-D, never the annotated image.
            if self.attachment not in ('attached','detached'):raise ValueError('Waiting for a known tool attachment state')
            parked=self.attachment=='detached'
            pose,rim_error=fine_rack_pose(metric,box,k,d,base,self.table_z,parked,self.clearance)
            if (self.get_clock().now().nanoseconds-self.last)>1.e9:raise ValueError('Rack inference too slow; frame is stale')
            self.publish_pose(self.pub,pose,colour,max(.0007,rim_error))
            for i,(p,s) in enumerate(zip(pixels,scores)):
                if s>=.5:cv2.circle(image,tuple(np.rint(p).astype(int)),4,(0,200,255),2);cv2.putText(image,str(i),tuple(np.rint(p+[5,-5]).astype(int)),0,.5,(0,200,255),1)
            cam=np.linalg.inv(base)@pose
            projected=cv2.projectPoints(self.cad[:4],cv2.Rodrigues(cam[:3,:3])[0],cam[:3,3],k,d)[0].reshape(-1,2)
            for point in np.rint(projected).astype(int):cv2.drawMarker(image,tuple(point),(40,230,40),cv2.MARKER_CROSS,12,2)
            angles=np.linspace(0,2*np.pi,100)
            height=.108+self.clearance if parked else .100
            for radius in ((.021,.0415) if parked else (.0275,.041)):
                ring=np.c_[radius*np.cos(angles),radius*np.sin(angles),np.full(100,height)]
                drawn=cv2.projectPoints(ring,cv2.Rodrigues(cam[:3,:3])[0],cam[:3,3],k,d)[0]
                cv2.polylines(image,[np.rint(drawn).astype(np.int32)],True,(40,230,40),2)
            lid=np.array([[-.031,-.056,.0688],[.074,-.056,.0688],[.074,.056,.0688],[-.031,.056,.0688]])
            drawn=cv2.projectPoints(lid,cv2.Rodrigues(cam[:3,:3])[0],cam[:3,3],k,d)[0]
            cv2.polylines(image,[np.rint(drawn).astype(np.int32)],True,(40,230,40),2)
            axis=cv2.projectPoints(np.array([[0.,0.,.100],[.060,0.,.100]]),cv2.Rodrigues(cam[:3,:3])[0],cam[:3,3],k,d)[0].reshape(-1,2)
            start,end=np.rint(axis).astype(int);cv2.arrowedLine(image,tuple(start),tuple(end),(40,230,40),2)
            cv2.putText(image,'motor +X',tuple(end),0,.5,(40,230,40),1,cv2.LINE_AA)
            text=f'RACK FINE | {"parked flange" if parked else "empty rim"} | fit {rim_error*1000:.2f}mm | CAD lid yaw verified'
        except Exception as error:
            text=('RACK COARSE ONLY | ' if coarse_valid else 'RACK NOT VALID | ')+str(error)
            if time.monotonic()-self.warned>5:self.get_logger().warning(text);self.warned=time.monotonic()
        status_colour=(70,230,90) if text.startswith('RACK FINE') else ((60,210,255) if coarse_valid else (80,90,255))
        cv2.rectangle(image,(0,0),(image.shape[1],35),(25,25,25),-1);cv2.putText(image,text,(8,24),0,.55,status_colour,1,cv2.LINE_AA)
        overlay=self.bridge.cv2_to_imgmsg(image,'bgr8');overlay.header=colour.header;self.overlay.publish(overlay)

def main():
    rclpy.init();node=RackPerception()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()
