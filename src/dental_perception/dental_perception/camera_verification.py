"""Read-only multi-view camera/robot consistency check using loose fixed ArUco cards.

No known board layout, depth correction, robot command or calibration writes.
Repeatability cannot establish absolute base-frame accuracy or brush TCP accuracy.
"""
import json
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener

from .rack_geometry import from_transform
from .rack_node import ready_rgbd, overlay_message


def rotation_distance(a,b):
    return float(np.arccos(np.clip((np.trace(a[:3,:3].T@b[:3,:3])-1)/2,-1,1)))


def distinct_view(a,b):
    return np.linalg.norm(a[:3,3]-b[:3,3])>=.04 or rotation_distance(a,b)>=np.deg2rad(10)


def detect_markers(image):
    """Support the installed OpenCV wheel as well as Ubuntu's OpenCV 4 API."""
    aruco=cv2.aruco;dictionary=aruco.getPredefinedDictionary(aruco.DICT_ARUCO_ORIGINAL)
    parameters=aruco.DetectorParameters() if hasattr(aruco,'DetectorParameters') else aruco.DetectorParameters_create()
    parameters.cornerRefinementMethod=aruco.CORNER_REFINE_SUBPIX
    return (aruco.ArucoDetector(dictionary,parameters).detectMarkers(image) if hasattr(aruco,'ArucoDetector')
            else aruco.detectMarkers(image,dictionary,parameters=parameters))


def marker_measurements(image,k,d,base,depth=None,size=.056):
    """PnP centres from RGB only; independent white-cell depth residuals in metres."""
    if not .01<=size<=.20:raise ValueError('Encoded marker side must be 0.01..0.20 m')
    h=size/2;obj=np.array([[-h,h,0],[h,h,0],[h,-h,0],[-h,-h,0]],float)
    corners,ids,_=detect_markers(image)
    overlay=image.copy();centres={};residuals={};errors={}
    if ids is None:return centres,residuals,errors,overlay
    wanted=[int(i) for i in ids.ravel() if int(i) in (0,1,2,3)]
    if len(wanted)!=len(set(wanted)):raise ValueError('Duplicate verification marker IDs')
    cv2.aruco.drawDetectedMarkers(overlay,corners,ids)
    for square,identity in zip(corners,ids.ravel()):
        identity=int(identity)
        if identity not in wanted:continue
        pixels=np.asarray(square,float).reshape(4,2)
        if min(np.linalg.norm(np.roll(pixels,-1,axis=0)-pixels,axis=1))<20:continue
        solutions=[]
        for method in (cv2.SOLVEPNP_IPPE_SQUARE,cv2.SOLVEPNP_ITERATIVE):
            ok,rv,tv=cv2.solvePnP(obj,pixels,k,d,flags=method)
            if not ok or not np.isfinite([rv,tv]).all():continue
            rotation=cv2.Rodrigues(rv)[0];translation=tv.ravel()
            if translation[2]<=.15 or rotation[2,2]>=0:continue
            projected=cv2.projectPoints(obj,rv,tv,k,d)[0].reshape(4,2)
            rms=float(np.sqrt(np.mean(np.sum((pixels-projected)**2,axis=1))))
            solutions.append((rms,rotation,translation))
        if not solutions:continue
        rms,rotation,translation=min(solutions,key=lambda s:s[0])
        if rms>1.5:continue
        centres[identity]=(base@np.r_[translation,1])[:3];errors[identity]=rms
        if depth is not None:
            mask=np.zeros(image.shape[:2],np.uint8)
            cv2.fillConvexPoly(mask,np.rint(pixels).astype(np.int32),255)
            mask=cv2.erode(mask,np.ones((3,3),np.uint8))
            grey=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)
            yy,xx=np.where((mask>0)&(grey>160)&np.isfinite(depth)&(depth>.15)&(depth<1.5))
            if len(xx)>=12:
                rays=np.c_[cv2.undistortPoints(np.c_[xx,yy].astype(float),k,d).reshape(-1,2),np.ones(len(xx))]
                normal=rotation[:,2]
                offsets=(rays*depth[yy,xx,None]-translation)@normal
                residuals[identity]=float(np.median(offsets))
    return centres,residuals,errors,overlay


def settled_capture(samples):
    """Ten distinct exposures from a settled wrist; outliers stay diagnostic."""
    if len(samples)<10 or len({s['stamp'] for s in samples})!=len(samples):return None
    common=set.intersection(*(set(s['centres']) for s in samples))
    if len(common)<3:return None
    anchor=samples[-1]['base']
    if any(np.linalg.norm(s['base'][:3,3]-anchor[:3,3])>.001 or
           rotation_distance(s['base'],anchor)>np.deg2rad(.5) for s in samples):return None
    centres={i:np.median([s['centres'][i] for s in samples],axis=0) for i in common}
    jitter=max(np.linalg.norm(s['centres'][i]-centres[i]) for s in samples for i in common)
    if jitter>.005:return None
    offsets=[v for s in samples for v in s['depth'].values()]
    return {'base':anchor.copy(),'centres':centres,'jitter_m':float(jitter),
            'depth_offsets_m':offsets,'first_stamp_ns':samples[0]['stamp'],
            'last_stamp_ns':samples[-1]['stamp'],
            'reprojection_rms_px':max(v for s in samples for v in s['errors'].values())}


def verification_report(views):
    common=set.intersection(*(set(v['centres']) for v in views)) if views else set()
    translation=max((np.linalg.norm(a['base'][:3,3]-b['base'][:3,3]) for a in views for b in views),default=0.)
    tilt=max((np.arccos(np.clip(a['base'][:3,2]@b['base'][:3,2],-1,1)) for a in views for b in views),default=0.)
    shifts={str(i):max(np.linalg.norm(a['centres'][i]-b['centres'][i]) for a in views for b in views)*1000 for i in sorted(common)}
    complete=len(views)>=3 and len(common)>=3 and translation>=.04 and tilt>=np.deg2rad(10)
    geometry='inconclusive' if not complete else ('consistent' if max(shifts.values())<=5. else 'recheck')
    offsets=np.array([v for view in views for v in view['depth_offsets_m']])
    bias=float(np.median(offsets)*1000) if offsets.size else None
    mad=float(np.median(abs(offsets-np.median(offsets)))*1000) if offsets.size else None
    return {'geometry_status':geometry,'depth_status':'unavailable' if bias is None else
            ('consistent' if abs(bias)<=12 and mad<=4 else 'recheck'),
            'views':len(views),'common_marker_ids':sorted(common),'translation_baseline_mm':float(translation*1000),
            'viewing_tilt_deg':float(np.rad2deg(tilt)),'max_pairwise_marker_shift_mm':shifts,
            'depth_normal_bias_mm':bias,'depth_normal_mad_mm':mad,
            'calibration_modified':False,
            'scope':'Multi-view repeatability only; no absolute base, tool TCP or contact accuracy certificate.',
            'captures':[{'base_from_optical':v['base'].tolist(),
                         'marker_centres_base_m':{str(i):p.tolist() for i,p in v['centres'].items()},
                         'jitter_mm':v['jitter_m']*1000,'reprojection_rms_px':v['reprojection_rms_px'],
                         'first_stamp_ns':v['first_stamp_ns'],'last_stamp_ns':v['last_stamp_ns']} for v in views]}


class CameraVerification(Node):
    def __init__(self,**kwargs):
        super().__init__('camera_verification',**kwargs);cv2.setNumThreads(1)
        self.output=self.declare_parameter('output','').value
        if self.output and Path(self.output).resolve().suffix!='.json':
            raise ValueError('Verification output must be a separate .json report, never a calibration YAML')
        self.size=float(self.declare_parameter('marker_size_m',.056).value)
        self.timeout=float(self.declare_parameter('timeout_s',180.).value)
        if not np.isfinite([self.size,self.timeout]).all() or not .01<=self.size<=.20 or not 5<=self.timeout<=600:
            raise ValueError('Marker size must be 0.01..0.20 m and timeout 5..600 seconds')
        self.started=time.monotonic();self.last_warning=0.;self.last=0;self.done=False;self.report=None
        self.rgb=deque(maxlen=16);self.depth=deque(maxlen=16);self.info=None;self.samples=deque(maxlen=10);self.views=[];self.model=None
        self.bridge=CvBridge();self.buf=Buffer();self.listener=TransformListener(self.buf,self)
        self.subs=[self.create_subscription(Image,'/camera/camera/color/image_raw',self.rgb.append,qos_profile_sensor_data),
                   self.create_subscription(Image,'/camera/camera/aligned_depth_to_color/image_raw',self.depth.append,qos_profile_sensor_data),
                   self.create_subscription(CameraInfo,'/camera/camera/color/camera_info',lambda m:setattr(self,'info',m),qos_profile_sensor_data)]
        self.overlay=self.create_publisher(Image,'/dental/verification/camera_overlay',qos_profile_sensor_data)
        self.timer=self.create_timer(.1,self.tick)
        self.get_logger().info('READ ONLY: fix ArUco ORIGINAL IDs 0–3 flat on the table, 56 mm encoded square (not backing). '
                               'Keep cards/camera mount fixed. In freedrive take three settled wrist views: translate >=40 mm and tilt >=10 degrees. '
                               'Release freedrive and settle 2 s per view. No robot or calibration commands are sent.')

    def finish(self):
        self.report=verification_report(self.views)
        self.report['marker_size_m']=self.size
        if self.model is not None:self.report['camera_model']=self.model
        text=json.dumps(self.report,indent=2,allow_nan=False)
        if self.output:
            output=Path(self.output).expanduser();output.parent.mkdir(parents=True,exist_ok=True)
            output.write_text(text+'\n')
        self.get_logger().info(text)
        self.get_logger().info('Verification finished; calibration/verification flags were not changed.'+
                               (' Report: '+self.output if self.output else ''))
        self.done=True

    def tick(self):
        if self.done:return
        if time.monotonic()-self.started>=self.timeout:self.finish();return
        selected=False
        try:
            colour,depth,tf=ready_rgbd(self.rgb,self.depth,self.info,self.buf,self.get_clock().now().nanoseconds,self.last,require_depth=False)
            selected=True
            self.last=colour.header.stamp.sec*10**9+colour.header.stamp.nanosec
            image=self.bridge.imgmsg_to_cv2(colour,'bgr8').copy()
            if (self.info.width,self.info.height)!=(image.shape[1],image.shape[0]):raise ValueError('RGB/CameraInfo resolution mismatch')
            if self.info.distortion_model not in ('','plumb_bob','rational_polynomial'):raise ValueError('Unsupported camera distortion model')
            model={'frame':colour.header.frame_id,'width':self.info.width,'height':self.info.height,
                   'k':list(self.info.k),'d':list(self.info.d),'distortion_model':self.info.distortion_model}
            if self.model is not None and self.model!=model:
                raise ValueError('CameraInfo changed during verification; restart the check')
            self.model=model;k=np.array(self.info.k).reshape(3,3);d=np.array(self.info.d)
            if not np.isfinite(k).all() or min(k[0,0],k[1,1])<=1:raise ValueError('Invalid camera intrinsics')
            metric=None
            if depth is not None and depth.encoding in ('16UC1','32FC1'):
                metric=self.bridge.imgmsg_to_cv2(depth).astype(float)
                if depth.encoding=='16UC1':metric*=.001
                if metric.shape!=image.shape[:2]:metric=None
            base=from_transform(tf.transform)
            centres,offsets,errors,overlay=marker_measurements(image,k,d,base,metric,self.size)
            cv2.putText(overlay,f'VERIFICATION ONLY | views {len(self.views)}/3 | IDs {sorted(centres)}',(12,25),cv2.FONT_HERSHEY_SIMPLEX,.6,(0,255,255),2)
            self.overlay.publish(overlay_message(overlay,colour.header))
            if len(centres)<3:self.samples.clear();raise ValueError(f'Need >=3 of IDs 0–3; found {sorted(centres)}')
            if any(not distinct_view(base,v['base']) for v in self.views):self.samples.clear();return
            self.samples.append({'base':base,'centres':centres,'depth':offsets,'errors':errors,'stamp':self.last})
            capture=settled_capture(list(self.samples))
            if capture is None:return
            if self.views and len(set(capture['centres']).intersection(*(set(v['centres']) for v in self.views)))<3:
                self.samples.clear();raise ValueError('Keep at least three of the same marker IDs visible in every view')
            self.views.append(capture);self.samples.clear()
            self.get_logger().info(f'Captured settled view {len(self.views)}: IDs {sorted(capture["centres"])}, '
                                   f'jitter {capture["jitter_m"]*1000:.1f} mm. Move to a different view; include a slight wrist tilt.')
            report=verification_report(self.views)
            if report['geometry_status']!='inconclusive' or len(self.views)>=6:self.finish()
        except Exception as error:
            # A timer can run between exposures, especially with delayed TF.
            # Waiting for the next frame is not evidence that the wrist moved.
            age=self.get_clock().now().nanoseconds-self.last
            if selected or age>.7e9:self.samples.clear()
            if not selected and self.rgb:
                newest=self.rgb[-1].header.stamp
                if newest.sec*10**9+newest.nanosec==self.last and age<.65e9:return
            if time.monotonic()-self.last_warning>5:
                self.get_logger().warning(str(error).replace('rack RGB-D','wrist RGB-D'));self.last_warning=time.monotonic()


def main():
    rclpy.init();node=CameraVerification()
    try:
        while rclpy.ok() and not node.done:rclpy.spin_once(node,timeout_sec=.2)
    except (KeyboardInterrupt,ExternalShutdownException):
        if not node.done:node.finish()
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
