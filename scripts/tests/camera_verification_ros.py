#!/usr/bin/env python3
"""Isolated synthetic RGB-D/TF verification replay; never connects to hardware."""
import hashlib
import json
import os
from pathlib import Path
import tempfile
import time

os.environ.update(ROS_DOMAIN_ID='94',ROS_LOCALHOST_ONLY='1',ROS_LOG_DIR='/tmp/dental-camera-verification-ros')
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from dental_bringup.simulation_cameras import SyntheticCameras,matrix_rpy,transform_message
from dental_perception.camera_verification import CameraVerification

ROOT=Path(__file__).resolve().parents[2]


def main():
    rclpy.init();probe=Node('camera_verification_isolation_probe')
    end=time.monotonic()+2
    while time.monotonic()<end:rclpy.spin_once(probe,timeout_sec=.1)
    others=[n for n in probe.get_node_names() if n!=probe.get_name()]
    probe.destroy_node()
    if others:rclpy.shutdown();raise RuntimeError(f'Domain 94 already occupied: {others}')
    source=ROOT/'src/dental_description/config/tool_geometry.yaml'
    original=hashlib.sha256(source.read_bytes()).hexdigest()
    fixture=SyntheticCameras(use_robot_tf=False,node_name='verification_rgbd_fixture',jaw_localization='aruco')
    fixture.width,fixture.height,fixture.focal=1280,720,1100.
    fixture.k=np.array([[1100.,0,640],[0,1100.,360],[0,0,1.]])
    yy,xx=np.indices((720,1280));fixture.rays=np.stack(((xx-640)/1100.,(yy-360)/1100.,np.ones_like(xx)),axis=2)
    tilted=matrix_rpy([0,0,.52],[np.pi+.25,0,.05])
    # Keep the fixed cards centred while changing viewing angle.
    tilted[:2,3]=np.array([.54,.01])+.52*tilted[:2,2]/tilted[2,2]
    views=[matrix_rpy([.54,.01,.5],[np.pi,0,0]),matrix_rpy([.60,.01,.5],[np.pi,0,0]),tilted]
    # These scenes and views are stationary. Pre-render exact images so Python
    # ray tracing at native RGB resolution does not simulate a slow camera/CPU.
    rendered=[(np.linalg.inv(view),fixture.render(np.linalg.inv(view))) for view in views]
    fixture.render=lambda camera:next(images for expected,images in rendered if np.allclose(camera,expected,atol=1e-10))
    executor=MultiThreadedExecutor(num_threads=4);executor.add_node(fixture)
    try:
        with tempfile.TemporaryDirectory(prefix='dental-camera-verification-') as temp:
            for wrong in (False,True):
                fixture.tool=views[0]@np.linalg.inv(fixture.optical)
                if wrong:
                    biased=fixture.optical.copy();biased[:3,3]+=[0,.06,0]
                    fixture.static.sendTransform(transform_message('tool0','camera_color_optical_frame',biased,fixture.get_clock().now().to_msg()))
                output=Path(temp)/('wrong.json' if wrong else 'correct.json')
                check=CameraVerification(parameter_overrides=[Parameter('output',value=str(output)),Parameter('timeout_s',value=40.)])
                executor.add_node(check);deadline=time.monotonic()+45
                try:
                    while not check.done and time.monotonic()<deadline:
                        fixture.tool=views[min(len(check.views),2)]@np.linalg.inv(fixture.optical)
                        executor.spin_once(timeout_sec=.05)
                    assert check.done,'Check did not capture three settled, diverse views'
                    report=json.loads(output.read_text())
                    expected='recheck' if wrong else 'consistent'
                    assert report['geometry_status']==expected,report
                    assert len(check.views)==3 and len(report['common_marker_ids'])>=3,report
                    assert report['calibration_modified'] is False
                    assert all('/dental/verification/' in name or name in ('/rosout','/parameter_events')
                               for name,_ in check.get_publisher_names_and_types_by_node(check.get_name(),check.get_namespace()))
                    print('PASS: synthetic RGB-D/exact TF detects '+('a wrong extrinsic' if wrong else 'consistent calibration')+'; report only, no actuator publishers',flush=True)
                finally:executor.remove_node(check);check.destroy_node()
        assert hashlib.sha256(source.read_bytes()).hexdigest()==original
        print('PASS: calibration file unchanged',flush=True)
    finally:
        executor.remove_node(fixture);fixture.destroy_node();executor.shutdown();rclpy.shutdown()


if __name__=='__main__':main()
