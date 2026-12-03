#!/usr/bin/env python3
"""Replay saved RGB-D/K/TF through the production rack callback, without a ROS graph.

NPZ fields: image (BGR8), depth (metres), k, d, base (camera -> base_link).
Requires explicit occupancy; repeated frames test software flow, not live stability.
Reports geometric consistency, not absolute physical accuracy.
"""
import argparse
from collections import deque
import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace as S
from unittest.mock import Mock
import cv2
import numpy as np
import yaml
from cv_bridge import CvBridge
from geometry_msgs.msg import Transform
from sensor_msgs.msg import CameraInfo,Image
from std_msgs.msg import Header

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/dental_perception'))
from dental_perception.rack_node import RackPerception,overlay_message
from dental_perception.rack_geometry import quaternion


def replay(path,net,occupancy,output,extension=0.,method='yolo',expect_fine=True,depth_verification=True):
    with np.load(path) as saved:
        data={key:saved[key] for key in ['image','depth','k','d','base']}
    bgr,depth=data['image'],data['depth']
    assert bgr.shape[:2]==depth.shape and bgr.dtype==np.uint8
    node=RackPerception.__new__(RackPerception)
    node.mode=method;node.side=640;node.net=net;node.bridge=CvBridge()
    node.get_parameter=lambda _:S(value=depth_verification)
    node.table_z=0.;node.clearance=.003;node.attachment='detached' if occupancy=='parked' else 'attached'
    node.extension=extension
    node.search_centre=None;node.detector_rotation=0;node.last=0;node.warned=0
    config=yaml.safe_load((ROOT/'src/dental_description/config/rack.yaml').read_text())
    node.cad=np.array(config['keypoints_m']);node.colour_settings=config['colour_features'];node.edge_settings=config.get('edge_features',{})
    node.cad[:,2]+=extension
    node.pub=Mock();node.coarse_pub=Mock();node.overlay=Mock();node.status=Mock();node.get_logger=lambda:Mock()
    tf=Transform();tf.translation.x,tf.translation.y,tf.translation.z=data['base'][:3,3].tolist()
    tf.rotation.x,tf.rotation.y,tf.rotation.z,tf.rotation.w=quaternion(data['base'][:3,:3]).tolist()
    node.buf=S(lookup_transform=lambda *a,**kw:S(transform=tf))
    node.info=CameraInfo();node.info.width=bgr.shape[1];node.info.height=bgr.shape[0]
    node.info.header.frame_id='camera_color_optical_frame'
    node.info.k=data['k'].ravel().tolist();node.info.d=data['d'].ravel().tolist()
    frame=0;elapsed=[]
    def tick(metric=depth,stale=False,blank_rgb=False):
        nonlocal frame
        frame+=1;header=Header(frame_id='camera_color_optical_frame');header.stamp.sec=100+frame
        node.rgb=deque([overlay_message(np.full_like(bgr,180) if blank_rgb else bgr,header)])
        msg=Image();msg.header=header;msg.width=depth.shape[1];msg.height=depth.shape[0]
        msg.encoding='32FC1';msg.step=msg.width*4;msg.data=np.asarray(metric,dtype='<f4').tobytes()
        node.depth=deque([msg]);start=time.monotonic()
        node.get_clock=lambda:S(now=lambda:S(nanoseconds=int((100+frame)*1e9+(.05+(time.monotonic()-start)+(2. if stale else 0.))*1e9)))
        node.detect();elapsed.append(time.monotonic()-start)
    for _ in range(6):
        tick()
        if node.coarse_pub.publish.called:break
    assert node.coarse_pub.publish.called,'No coarse proposal after four camera headings'
    coarse=node.coarse_pub.publish.call_args.args[0].pose.pose.position
    record={'capture':str(path),'method':method,'coarse':True,'inference_quarter_turns':node.detector_rotation}
    # Distant overview finds a survey target; docking requires a new close view.
    close=data['base'][2,3]<=.60 and data['base'][2,2]<=-.94
    if close:
        node.search_centre=np.array([coarse.x,coarse.y,coarse.z]);node.pub.reset_mock()
        tick()
        assert node.pub.publish.called==expect_fine,'Unexpected fine-pose acceptance/rejection'
        if expect_fine:
            msg=node.pub.publish.call_args.args[0];p=msg.pose.pose.position
            record.update(fine=True,position_m=[p.x,p.y,p.z],sigma_xy_m=float(np.sqrt(msg.pose.covariance[0])))
        else:record['fine']=False
    else:record.update(fine='requires close survey')
    preview=node.overlay.publish.call_args.args[0]
    image=np.frombuffer(bytes(preview.data),np.uint8).reshape(preview.height,preview.width,3)
    cv2.imwrite(str(output/(path.stem+'.png')),image)
    node.pub.reset_mock();node.coarse_pub.reset_mock()
    tick(np.zeros_like(depth))
    if method in ('colour_edges',):
        assert node.coarse_pub.publish.called,'Colour detection must tolerate missing circular depth'
        record['missing_depth_diagnostic_only']=True
    else:
        assert not node.pub.publish.called and not node.coarse_pub.publish.called,'Invalid depth authorised a rack pose'
        record['invalid_depth_rejected']=True
    for stale in [False,True]:
        node.pub.reset_mock();node.coarse_pub.reset_mock()
        tick(depth,stale=stale,blank_rgb=not stale)
        assert not node.pub.publish.called and not node.coarse_pub.publish.called,'Blank/stale RGB authorised a rack pose'
    record.update(blank_rgb_rejected=True,stale_rejected=True,max_callback_s=max(elapsed))
    return record


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--method',choices=['colour_edges','yolo'],default='yolo')
    p.add_argument('--model',type=Path,help='Required only for --method yolo')
    p.add_argument('--occupancy',choices=['parked','empty'],required=True)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--upper-extension-m',type=float,default=0.,help='Spacer used by the recording; old captures default to zero')
    p.add_argument('captures',nargs='+',type=Path)
    args=p.parse_args();args.output.mkdir(parents=True,exist_ok=True)
    if args.method=='yolo' and args.model is None:p.error('--model is required for --method yolo')
    cv2.setNumThreads(1);net=cv2.dnn.readNetFromONNX(str(args.model)) if args.method=='yolo' else None;records=[]
    for capture in args.captures:
        try:record=replay(capture,net,args.occupancy,args.output,args.upper_extension_m,args.method);record['passed']=True
        except Exception as error:record={'capture':str(capture),'passed':False,'error':str(error)}
        records.append(record);print(json.dumps(record),flush=True)
    (args.output/'report.json').write_text(json.dumps({'note':'Saved-frame software replay; no absolute pose ground truth or live temporal verification.','results':records},indent=2))
    return 0 if all(r['passed'] for r in records) else 1


if __name__=='__main__':raise SystemExit(main())
