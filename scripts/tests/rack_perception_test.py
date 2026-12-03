#!/usr/bin/env python3
"""Rack image/status regression; no ROS graph, camera, robot or serial hardware."""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace as S
from unittest.mock import Mock
from collections import deque
import numpy as np
from sensor_msgs.msg import Image
from std_msgs.msg import Header
from geometry_msgs.msg import PoseArray,Pose

sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src/dental_perception'))
from dental_perception.rack_node import RackPerception,overlay_message,ready_rgbd


class RackOverlayTest(unittest.TestCase):
    def test_disabled_depth_verification_accepts_contradiction_without_changing_colour_pose(self):
        import tempfile
        from rack_edges_test import RackEdgesTest
        from rack_recorded_test import replay
        fixture=RackEdgesTest();fixture.setUp()
        image=fixture.render()
        with tempfile.TemporaryDirectory(prefix='dental-rgb-rack-') as directory:
            path=Path(directory)/'rgb_rack.npz'
            np.savez_compressed(path,image=image,depth=np.full(image.shape[:2],.9,np.float32),
                                k=fixture.k,d=fixture.d,base=fixture.base)
            report=replay(path,None,'empty',Path(directory),extension=.0056,method='colour_edges',depth_verification=False)
        self.assertTrue(report['fine']);self.assertTrue(report['blank_rgb_rejected']);self.assertTrue(report['stale_rejected'])
        self.assertLess(np.linalg.norm(np.array(report['position_m'])-fixture.pose[:3,3]),.002)
    def test_colour_production_callback_without_a_yolo_model(self):
        import tempfile
        from rack_edges_test import RackEdgesTest
        from rack_recorded_test import replay
        fixture=RackEdgesTest();fixture.setUp()
        image=fixture.render();depth=np.full(image.shape[:2],.45-.0744,np.float32)
        with tempfile.TemporaryDirectory(prefix='dental-colour-test-') as directory:
            path=Path(directory)/'synthetic.npz'
            np.savez_compressed(path,image=image,depth=depth,k=fixture.k,d=fixture.d,base=fixture.base)
            report=replay(path,None,'empty',Path(directory),extension=.0056,method='colour_edges')
        self.assertTrue(report['fine']);self.assertTrue(report['missing_depth_diagnostic_only']);self.assertTrue(report['blank_rgb_rejected']);self.assertTrue(report['stale_rejected'])
        self.assertLess(np.linalg.norm(np.array(report['position_m'])-fixture.pose[:3,3]),.002)
    def test_exact_bgr_layout_and_acquisition_header(self):
        pixels=np.arange(72,dtype=np.uint8).reshape(4,6,3)[:,::2,:]
        header=Header(frame_id='camera_color_optical_frame');header.stamp.sec=123;header.stamp.nanosec=456
        msg=overlay_message(pixels,header)
        self.assertEqual((msg.height,msg.width,msg.step,msg.encoding,msg.is_bigendian),(4,3,9,'bgr8',0))
        self.assertEqual(bytes(msg.data),pixels.tobytes())
        self.assertEqual(msg.header,header)
    def test_invalid_overlay_type_is_rejected(self):
        with self.assertRaises(ValueError):overlay_message(np.zeros((4,6),np.float32),Header())
    def detector(self):
        node=RackPerception.__new__(RackPerception);node.mode='yolo';node.last=0;node.warned=0
        msg=Image();msg.header.stamp.sec=1;msg.header.frame_id='camera_color_optical_frame'
        node.rgb=deque([msg]);node.bridge=Mock();node.overlay=Mock();node.status=Mock();node.get_logger=Mock()
        node.net=None;node.info=None;node.depth=deque()
        return node
    def test_detection_failure_still_publishes_live_overlay(self):
        node=self.detector();node.bridge.imgmsg_to_cv2.return_value=np.zeros((80,640,3),np.uint8)
        node.bridge.cv2_to_imgmsg.side_effect=KeyError(16)
        node.detect()
        msg=node.overlay.publish.call_args.args[0]
        self.assertEqual(msg.encoding,'bgr8');self.assertEqual(msg.header,node.rgb[-1].header)
        self.assertTrue(any(msg.data),'Failure banner must remain visible')
        self.assertIn('Set rack_model',node.status.publish.call_args.args[0].data)
    def test_bad_camera_image_does_not_kill_node(self):
        node=self.detector();node.bridge.imgmsg_to_cv2.side_effect=ValueError('bad image encoding')
        node.detect()
        self.assertEqual(node.overlay.publish.call_args.args[0].encoding,'bgr8')
    def test_coarse_search_is_separate_from_an_accepted_pose(self):
        node=self.detector();node.table_z=0.;node.pub=Mock();node.coarse_pub=Mock()
        msg=PoseArray();msg.header.frame_id='base_link';p=Pose();p.position.x=.6;p.position.y=.1
        msg.poses=[p];node.search_region(msg)
        np.testing.assert_allclose(node.search_centre,[.6,.1,0.])
        node.pub.publish.assert_not_called();node.coarse_pub.publish.assert_not_called()
        msg.poses=[];node.search_region(msg);self.assertIsNone(node.search_centre)
        msg.poses=[p];msg.header.frame_id='camera_color_optical_frame'
        node.search_region(msg);self.assertIsNone(node.search_centre)
        msg.header.frame_id='base_link';p.position.z=.01
        node.search_region(msg);self.assertIsNone(node.search_centre)


class RackTimingTest(unittest.TestCase):
    def frame(self,nanoseconds):
        msg=Image();msg.header.frame_id='camera_color_optical_frame'
        msg.header.stamp.sec,msg.header.stamp.nanosec=divmod(nanoseconds,10**9)
        return msg
    def test_newest_tf_ready_exposure_selected_without_waiting_or_latest_fallback(self):
        frames=[self.frame(x) for x in [10_700_000_000,10_800_000_000,10_900_000_000]]
        buffer=Mock()
        def lookup(parent,child,time):
            self.assertNotEqual(time.nanoseconds,0)
            if time.nanoseconds>10_800_000_000:raise ValueError('future extrapolation')
            return 'exact exposure TF'
        buffer.lookup_transform.side_effect=lookup
        colour,depth,tf=ready_rgbd(frames,frames,frames[0],buffer,11_000_000_000,10_600_000_000)
        self.assertIs(colour,frames[1]);self.assertIs(depth,frames[1]);self.assertEqual(tf,'exact exposure TF')
        self.assertEqual(buffer.lookup_transform.call_count,2)
    def test_no_tf_ready_pair_cannot_authorise_pose(self):
        frame=self.frame(10_900_000_000);buffer=Mock()
        buffer.lookup_transform.side_effect=ValueError('future extrapolation')
        with self.assertRaisesRegex(ValueError,'exposure-time robot TF'):
            ready_rgbd([frame],[frame],frame,buffer,11_000_000_000,0)
        with self.assertRaisesRegex(ValueError,'exposure-time robot TF'):
            ready_rgbd([frame],[],frame,buffer,11_000_000_000,0,require_depth=False)
    def test_rgb_only_uses_earlier_fresh_exact_tf_instead_of_future_or_latest(self):
        frames=[self.frame(x) for x in [10_800_000_000,10_900_000_000]];buffer=Mock()
        def lookup(parent,child,time):
            self.assertNotEqual(time.nanoseconds,0)
            if time.nanoseconds>10_800_000_000:raise ValueError('future extrapolation')
            return 'captured RGB transform'
        buffer.lookup_transform.side_effect=lookup
        rgb,depth,tf=ready_rgbd(frames,[],frames[0],buffer,11_000_000_000,0,require_depth=False)
        self.assertIs(rgb,frames[0]);self.assertIsNone(depth);self.assertEqual(tf,'captured RGB transform')
    def test_old_rgb_or_repeated_exposure_cannot_be_reused(self):
        frame=self.frame(10_000_000_000);buffer=Mock()
        for now,after in [(11_000_000_000,0),(10_100_000_000,10_000_000_000)]:
            with self.assertRaisesRegex(ValueError,'fresh synchronised'):
                ready_rgbd([frame],[frame],frame,buffer,now,after)
        buffer.lookup_transform.assert_not_called()
    def test_unmatched_depth_cannot_authorise_pose(self):
        frame=self.frame(10_900_000_000);depth=self.frame(10_800_000_000);buffer=Mock()
        with self.assertRaisesRegex(ValueError,'fresh synchronised'):
            ready_rgbd([frame],[depth],frame,buffer,11_000_000_000,0)
        buffer.lookup_transform.assert_not_called()
    def test_registration_frame_mismatch_is_rejected(self):
        frame=self.frame(10_900_000_000);depth=self.frame(10_900_000_000);buffer=Mock()
        depth.header.frame_id='camera_depth_optical_frame'
        with self.assertRaisesRegex(ValueError,'colour registered'):
            ready_rgbd([frame],[depth],frame,buffer,11_000_000_000,0)
        buffer.lookup_transform.assert_not_called()
    def test_colour_uses_fresh_rgb_tf_when_depth_is_absent(self):
        frame=self.frame(10_900_000_000);buffer=Mock()
        colour,depth,_=ready_rgbd([frame],[],frame,buffer,11_000_000_000,0,require_depth=False)
        self.assertIs(colour,frame);self.assertIsNone(depth)
        buffer.lookup_transform.assert_called_once()


if __name__=='__main__':unittest.main()
