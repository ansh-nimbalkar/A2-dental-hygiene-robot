#!/usr/bin/env python3
"""Read-only camera-check geometry tests; no ROS graph or physical hardware."""
import copy
from pathlib import Path
import sys
import unittest
from unittest.mock import patch
import cv2
import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/dental_perception'))
from dental_perception.camera_verification import marker_measurements,settled_capture,verification_report,distinct_view
from dental_perception.rack_geometry import matrix


def camera(x=0.,tilt=0.):
    t=matrix([x,0,.5],[1,0,0,0])
    t[:3,:3]=t[:3,:3]@cv2.Rodrigues(np.array([0.,tilt,0.]))[0]
    return t


def sample(base=None,offset=0.,stamp=1):
    return {'base':camera() if base is None else base,'centres':{i:np.array([.08*(i%2),.08*(i//2),0.]) for i in range(4)},
            'depth':{i:offset for i in range(4)},'errors':{i:.2 for i in range(4)},'stamp':stamp}


def capture(base=None,offset=0.):
    return settled_capture([sample(base,offset,s) for s in range(1,11)])


class CameraVerificationTest(unittest.TestCase):
    def test_stationary_view_needs_ten_exposures_and_three_markers(self):
        self.assertIsNone(settled_capture([sample()]*9))
        self.assertIsNone(settled_capture([sample()]*10))
        samples=[sample(stamp=i) for i in range(10)]
        for s in samples:s['centres']={i:p for i,p in s['centres'].items() if i<2}
        self.assertIsNone(settled_capture(samples))
    def test_moving_arm_or_noisy_pnp_cannot_count_as_settled(self):
        samples=[sample(stamp=i) for i in range(10)];samples[0]['base'][0,3]+=.002
        self.assertIsNone(settled_capture(samples))
        samples=[sample(stamp=i) for i in range(10)];samples[0]['centres'][0][0]+=.01
        self.assertIsNone(settled_capture(samples))
    def test_small_noise_is_robustly_averaged_without_moving_calibration(self):
        samples=[sample(stamp=i) for i in range(10)]
        for i,s in enumerate(samples):
            for p in s['centres'].values():p[0]+=(i-4.5)*.0001
        result=settled_capture(samples)
        self.assertIsNotNone(result);self.assertLess(result['jitter_m'],.0005)
        np.testing.assert_allclose(result['centres'][0],[0,0,0],atol=1e-12)
    def test_three_diverse_views_are_consistent_and_serialisable(self):
        import json
        report=verification_report([capture(),capture(camera(.06)),capture(camera(-.04,.25))])
        self.assertEqual(report['geometry_status'],'consistent');self.assertEqual(report['depth_status'],'consistent')
        self.assertFalse(report['calibration_modified']);json.dumps(report,allow_nan=False)
    def test_same_orientation_cannot_verify_camera_lever_arm(self):
        report=verification_report([capture(camera(x)) for x in [-.06,0.,.06]])
        self.assertEqual(report['geometry_status'],'inconclusive')
        self.assertFalse(distinct_view(camera(),camera(.001,.001)))
    def test_pose_dependent_error_requires_recheck(self):
        views=[capture(),capture(camera(.06)),capture(camera(-.04,.25))]
        views[-1]['centres'][2][0]+=.008
        self.assertEqual(verification_report(views)['geometry_status'],'recheck')
    def test_constant_absolute_error_is_explicitly_unobservable(self):
        views=[capture(),capture(camera(.06)),capture(camera(-.04,.25))]
        for view in views:
            for centre in view['centres'].values():centre[0]+=.03
        report=verification_report(views)
        self.assertEqual(report['geometry_status'],'consistent')
        self.assertIn('no absolute base',report['scope'])
    def test_depth_is_reported_separately_and_never_corrects_rgb_positions(self):
        views=[capture(offset=.02),capture(camera(.06),.02),capture(camera(-.04,.25),.02)]
        original=copy.deepcopy(views);report=verification_report(views)
        self.assertEqual(report['geometry_status'],'consistent');self.assertEqual(report['depth_status'],'recheck')
        self.assertAlmostEqual(report['depth_normal_bias_mm'],20.)
        for a,b in zip(original,views):np.testing.assert_array_equal(a['base'],b['base'])
        for v in views:v['depth_offsets_m']=[]
        self.assertEqual(verification_report(views)['depth_status'],'unavailable')
    def test_empty_or_incomplete_views_never_report_consistency(self):
        self.assertEqual(verification_report([])['geometry_status'],'inconclusive')
        self.assertEqual(verification_report([capture()])['geometry_status'],'inconclusive')
    def test_rgb_pose_and_depth_normal_residual_on_independent_projection(self):
        k=np.array([[600.,0,320],[0,600.,240],[0,0,1.]])
        base=camera();cam=np.linalg.inv(base);world=np.array([.02,.01,0.,1.]);centre=(cam@world)[:3]
        h=.028;obj=np.array([[-h,h,0],[h,h,0],[h,-h,0],[-h,-h,0]],float)
        rotation=cam[:3,:3];rv=cv2.Rodrigues(rotation)[0]
        corners=cv2.projectPoints(obj,rv,centre,k,np.zeros(5))[0].reshape(1,4,2).astype(np.float32)
        image=np.full((480,640,3),240,np.uint8);depth=np.full((480,640),.503)
        aruco=cv2.aruco
        with patch('dental_perception.camera_verification.detect_markers',return_value=([corners],np.array([[2]]),[])):
            centres,offsets,errors,_=marker_measurements(image,k,np.zeros(5),base,depth)
        np.testing.assert_allclose(centres[2],world[:3],atol=.00001)
        self.assertAlmostEqual(offsets[2],-.003,places=4)
        self.assertLess(errors[2],.01)
    def test_duplicate_ids_are_rejected(self):
        square=np.array([[[20,20],[70,20],[70,70],[20,70]]],np.float32)
        with patch('dental_perception.camera_verification.detect_markers',return_value=([square,square],np.array([[0],[0]]),[])):
            with self.assertRaisesRegex(ValueError,'Duplicate'):marker_measurements(np.zeros((100,100,3),np.uint8),np.eye(3),np.zeros(5),np.eye(4))
    def test_overlay_and_synthetic_image_bytes_headers_and_stride_are_preserved(self):
        from dental_perception.rack_node import overlay_message
        from dental_bringup.simulation_cameras import image_message
        from std_msgs.msg import Header
        header=Header(frame_id='camera_color_optical_frame');header.stamp.sec=123;header.stamp.nanosec=456
        image=np.random.default_rng(8).integers(0,256,(720,1280,3),np.uint8)
        overlay=overlay_message(image,header);synthetic=image_message(image,'bgr8',header.frame_id,header.stamp)
        for message in (overlay,synthetic):
            self.assertEqual(message.header,header);self.assertEqual(message.step,1280*3)
            self.assertEqual(message.encoding,'bgr8');self.assertEqual(bytes(message.data),image.tobytes())


if __name__=='__main__':unittest.main()
