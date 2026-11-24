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
from rclpy.qos import qos_profile_sensor_data
from cv_bridge import CvBridge
from sensor_msgs.msg import Image,CameraInfo
from geometry_msgs.msg import PoseWithCovarianceStamped
from tf2_ros import Buffer,TransformListener
from ament_index_python.packages import get_package_share_directory
from .rack_geometry import grounded_pose,depth_support,decode_pose_output,from_transform,quaternion,refine_entrance

class RackPerception(Node):
    def __init__(self):
        super().__init__('rack_perception');cv2.setNumThreads(1)
        self.mode=self.declare_parameter('rack_pose_mode','preset').value
        self.model=self.declare_parameter('rack_model','').value
        self.table_z=self.declare_parameter('table_height_m',0.).value
        self.side=self.declare_parameter('input_size',640).value
        cfg=self.declare_parameter('rack_config',str(Path(get_package_share_directory('dental_description'))/'config/rack.yaml')).value
        self.cad=np.array(yaml.safe_load(Path(cfg).read_text())['keypoints_m'])
        self.bridge=CvBridge();self.rgb=deque(maxlen=6);self.depth=deque(maxlen=6);self.info=None;self.last=0
        self.buf=Buffer();self.listener=TransformListener(self.buf,self)
        self.pub=self.create_publisher(PoseWithCovarianceStamped,'/dental/perception/rack_pose',10)
        self.overlay=self.create_publisher(Image,'/dental/perception/rack_overlay',1)
        self.subs=[self.create_subscription(Image,'/camera/camera/color/image_raw',self.rgb.append,qos_profile_sensor_data),self.create_subscription(Image,'/camera/camera/aligned_depth_to_color/image_raw',self.depth.append,qos_profile_sensor_data),self.create_subscription(CameraInfo,'/camera/camera/color/camera_info',lambda m:setattr(self,'info',m),qos_profile_sensor_data)]
        self.net=None;self.warned=0
        if self.mode=='yolo' and self.model:
            self.net=cv2.dnn.readNetFromONNX(self.model)
        elif self.mode not in ('preset','yolo'):raise ValueError('rack_pose_mode must be preset or yolo')
        self.timer=self.create_timer(.5,self.detect)
    @staticmethod
    def stamp(m):return m.header.stamp.sec*10**9+m.header.stamp.nanosec
    def detect(self):
        if self.mode=='preset' or not self.rgb:return
        colour=self.rgb[-1]
        if self.stamp(colour)==self.last:return
        self.last=self.stamp(colour);image=self.bridge.imgmsg_to_cv2(colour,'bgr8').copy()
        try:
            if self.net is None:raise ValueError('Set rack_model to the trained five-keypoint YOLOv8 ONNX file')
            if self.info is None or not self.depth:raise ValueError('Waiting for registered rack RGB-D/CameraInfo')
            depth=min(self.depth,key=lambda m:abs(self.stamp(m)-self.last))
            if abs(self.stamp(depth)-self.last)>.05e9 or (self.get_clock().now().nanoseconds-self.last)>.65e9:raise ValueError('No fresh synchronised rack RGB-D')
            if colour.header.frame_id!=depth.header.frame_id or self.info.header.frame_id!=colour.header.frame_id:raise ValueError('Rack depth must be colour registered')
            h,w=image.shape[:2];scale=min(self.side/w,self.side/h);resized=cv2.resize(image,(round(w*scale),round(h*scale)));canvas=np.full((self.side,self.side,3),114,np.uint8);x=(self.side-resized.shape[1])//2;y=(self.side-resized.shape[0])//2;canvas[y:y+resized.shape[0],x:x+resized.shape[1]]=resized
            self.net.setInput(cv2.dnn.blobFromImage(canvas,1/255.,swapRB=True));out=self.net.forward()
            pixels,scores,confidence=decode_pose_output(out,self.side,image.shape)
            k=np.array(self.info.k).reshape(3,3);d=np.array(self.info.d)
            base=from_transform(self.buf.lookup_transform('base_link',colour.header.frame_id,Time.from_msg(colour.header.stamp)).transform)
            pose,rms=grounded_pose(pixels,scores,self.cad,k,d,base,self.table_z,3.*min(k[0,0],k[1,1])/607.65)
            pose,rim_error=refine_entrance(image,pose,k,d,base)
            metric=self.bridge.imgmsg_to_cv2(depth).astype(np.float32)
            if depth.encoding=='16UC1':metric*=.001
            elif depth.encoding!='32FC1':raise ValueError('Unsupported rack depth encoding')
            cad=self.cad.copy();cad[:,2]+=self.table_z
            supports=depth_support(metric,pixels,cad,scores,k,d,base)
            # Output time remains acquisition time, never processing time.
            if (self.get_clock().now().nanoseconds-self.last)>1.e9:raise ValueError('Rack inference too slow; frame is stale')
            msg=PoseWithCovarianceStamped();msg.header.stamp=colour.header.stamp;msg.header.frame_id='base_link';msg.pose.pose.position.x,msg.pose.pose.position.y,msg.pose.pose.position.z=pose[:3,3].tolist();q=quaternion(pose[:3,:3]);msg.pose.pose.orientation.x,msg.pose.pose.orientation.y,msg.pose.pose.orientation.z,msg.pose.pose.orientation.w=q.tolist()
            for axis in range(3):msg.pose.covariance[axis*7]=max(.0003,rim_error)**2
            self.pub.publish(msg)
            for i,(p,s) in enumerate(zip(pixels,scores)):
                if s>=.5:cv2.circle(image,tuple(np.rint(p).astype(int)),4,(0,200,255),2);cv2.putText(image,str(i),tuple(np.rint(p+[5,-5]).astype(int)),0,.5,(0,200,255),1)
            cam=np.linalg.inv(base)@pose
            angles=np.linspace(0,2*np.pi,100)
            ring=np.c_[.0275*np.cos(angles),.0275*np.sin(angles),np.full(100,.100)]
            drawn=cv2.projectPoints(ring,cv2.Rodrigues(cam[:3,:3])[0],cam[:3,3],k,d)[0]
            cv2.polylines(image,[np.rint(drawn).astype(np.int32)],True,(40,230,40),2)
            text=f'RACK | {confidence:.0%} | RMS {rms:.2f}px | rim {rim_error*1000:.2f}mm | depth {supports}/4'
        except Exception as error:
            text='RACK NOT VALID | '+str(error)
            if time.monotonic()-self.warned>5:self.get_logger().warning(text);self.warned=time.monotonic()
        cv2.rectangle(image,(0,0),(image.shape[1],35),(25,25,25),-1);cv2.putText(image,text,(8,24),0,.55,(60,210,255),1,cv2.LINE_AA)
        overlay=self.bridge.cv2_to_imgmsg(image,'bgr8');overlay.header=colour.header;self.overlay.publish(overlay)

def main():
    rclpy.init();node=RackPerception()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.shutdown()
