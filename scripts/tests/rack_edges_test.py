#!/usr/bin/env python3
"""Independent keyed-lid projections; no ROS graph or physical hardware."""
import sys
import unittest
from pathlib import Path
import cv2
import numpy as np
import yaml

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/dental_perception'))
from dental_perception.rack_geometry import matrix
from dental_perception.rack_edges import colour_rack_edges,edge_geometry


class RackEdgesTest(unittest.TestCase):
    def setUp(self):
        cv2.setNumThreads(1)
        self.cfg=yaml.safe_load((ROOT/'src/dental_description/config/rack.yaml').read_text())
        self.k=np.array([[700.,0,480],[0,700.,360],[0,0,1]])
        self.d=np.zeros(5);self.base=matrix([.45,.1,.45],[1,0,0,0])
        self.pose=matrix([.42,.12,0],[0,0,0,1])
    def render(self,yaw=0.,omit=(),key=True,brightness=1.,parked=False,dimensions=None,flange_radius=.0415,xy=(.42,.12),strip_width=.005,key_length=.015):
        self.pose=matrix([*xy,0],[0,0,np.sin(yaw/2),np.cos(yaw/2)])
        image=np.full((720,960,3),(109,118,132),np.uint8)
        # Independent CAD dimensions: upper plane in spacer-inclusive STL.
        a,b,c,d=(-.031,.074,-.056,.056) if dimensions is None else dimensions
        z=.0744;w=strip_width;length=key_length
        camera=np.linalg.inv(self.base)@self.pose
        def rectangle(x0,x1,y0,y1,colour):
            xyz=np.array([[x0,y0,z],[x1,y0,z],[x1,y1,z],[x0,y1,z]])
            pixels=cv2.projectPoints(xyz,cv2.Rodrigues(camera[:3,:3])[0],camera[:3,3],self.k,self.d)[0]
            cv2.fillConvexPoly(image,np.rint(pixels).astype(np.int32),colour)
        rectangle(a,b,c,d,(212,177,76))
        for edge,rect in enumerate([(a,a+w,c,d),(a,b,c,c+w),(b-w,b,c,d),(a,b,d-w,d)]):
            if edge not in omit:rectangle(*rect,(138,144,13))
        if key:
            rectangle(b-length,b,d-w,d,(93,89,144));rectangle(b-w,b,d-length,d,(93,89,144))
        if parked:
            angles=np.linspace(0,2*np.pi,150)
            # tool.stl spans 83 mm across its flange; the top at release is
            # 116.6 mm above the rack base including spacer and clearance.
            xyz=np.c_[flange_radius*np.cos(angles),flange_radius*np.sin(angles),np.full(150,.1166)]
            pixels=cv2.projectPoints(xyz,cv2.Rodrigues(camera[:3,:3])[0],camera[:3,3],self.k,self.d)[0]
            cv2.fillConvexPoly(image,np.rint(pixels).astype(np.int32),(12,12,12))
        return np.clip(image.astype(float)*brightness,0,255).astype(np.uint8)
    def solve(self,image):
        return colour_rack_edges(image,self.k,self.d,self.base,0.,self.cfg['colour_features'],self.cfg['edge_features'],.0056)
    def test_rotation_and_brightness(self):
        for yaw in [-2.8,-1.5,0.,.7,1.8,3.14]:
            for brightness in [.6,1.]:
                with self.subTest(yaw=yaw,brightness=brightness):
                    pose,pixels,error,count,observed,subset=self.solve(self.render(yaw,brightness=brightness))
                    self.assertLess(np.linalg.norm(pose[:2,3]-self.pose[:2,3]),.002)
                    angle=np.arctan2(pose[1,0],pose[0,0])-yaw
                    self.assertLess(abs(np.arctan2(np.sin(angle),np.cos(angle))),np.deg2rad(1.5))
                    self.assertGreaterEqual(count,3);self.assertEqual(pixels.shape,(4,2));self.assertGreater(len(observed),10)
    def test_parked_black_tool_may_occlude_one_edge(self):
        for yaw in [0.,.7,-1.5]:
            pose,_,_,count,_,_=self.solve(self.render(yaw,parked=True))
            self.assertLess(np.linalg.norm(pose[:2,3]-self.pose[:2,3]),.002)
            self.assertGreaterEqual(count,3)
    def test_one_missing_edge_is_allowed(self):
        for edge in range(4):
            pose,_,_,count,_,_=self.solve(self.render(.4,omit=(edge,)))
            self.assertEqual(count,3)
            self.assertLess(np.linalg.norm(pose[:2,3]-self.pose[:2,3]),.002)
    def test_hand_cut_width_and_key_length_variation(self):
        for width in [.004,.005,.006]:
            for length in [.014,.016]:
                pose,*_=self.solve(self.render(.7,strip_width=width,key_length=length))
                self.assertLess(np.linalg.norm(pose[:2,3]-self.pose[:2,3]),.002)
    def test_small_outer_edge_inconsistency_does_not_block_pose(self):
        for inset in [-.0008,.0008]:
            image=self.render(.7,dimensions=(-.031+inset,.074-inset,-.056+inset,.056-inset))
            pose,*_=self.solve(image)
            self.assertLess(np.linalg.norm(pose[:2,3]-self.pose[:2,3]),.002)
    def test_camera_pose_changes_do_not_move_the_fixture(self):
        poses=[]
        for camera in [[.45,.10,.40],[.42,.12,.57],[.39,.10,.50]]:
            self.base[:3,3]=camera
            poses.append(self.solve(self.render(.7))[0])
        for pose in poses:
            self.assertLess(np.linalg.norm(pose[:2,3]-self.pose[:2,3]),.002)
    def test_blur_and_short_glare_gaps_keep_long_edge_support(self):
        image=self.render(.7)
        camera=np.linalg.inv(self.base)@self.pose
        for xyz in [[-.0285,0.,.0744],[.0715,0.,.0744],[.015,-.0535,.0744],[.015,.0535,.0744]]:
            pixel=cv2.projectPoints(np.array([xyz]),cv2.Rodrigues(camera[:3,:3])[0],camera[:3,3],self.k,self.d)[0]
            cv2.circle(image,tuple(np.rint(pixel).astype(int).ravel()),7,(212,177,176),-1)
        image=cv2.GaussianBlur(image,(5,5),.8)
        pose,*_=self.solve(image)
        self.assertLess(np.linalg.norm(pose[:2,3]-self.pose[:2,3]),.002)
    def test_two_missing_edges_cannot_authorise_pose(self):
        with self.assertRaises(ValueError):self.solve(self.render(omit=(0,1)))
    def test_excessive_occlusion_does_not_invent_an_edge(self):
        with self.assertRaises(ValueError):self.solve(self.render(parked=True,flange_radius=.050))
    def test_missing_key_cannot_authorise_clocking(self):
        with self.assertRaisesRegex(ValueError,'orange'):self.solve(self.render(key=False))
    def test_warm_table_grain_cannot_merge_into_the_orange_orientation_key(self):
        for yaw in [-1.5,0.,.7]:
            image=self.render(yaw)
            background=np.all(image==[109,118,132],axis=2)
            image[background]=[85,99,116]  # Measured wood: orange HSV but low red/green contrast.
            pose,*_=self.solve(image)
            self.assertLess(np.linalg.norm(pose[:2,3]-self.pose[:2,3]),.002)
    def test_orange_wood_cannot_replace_a_missing_orientation_key(self):
        image=self.render(key=False)
        image[np.all(image==[109,118,132],axis=2)]=[85,99,116]
        with self.assertRaisesRegex(ValueError,'orange'):self.solve(image)
    def test_wrong_dimensions_are_rejected(self):
        with self.assertRaises(ValueError):self.solve(self.render(dimensions=(-.031,.074,-.065,.065)))
    def test_blank_image_rejected(self):
        with self.assertRaises(ValueError):self.solve(np.full((720,960,3),180,np.uint8))
    def test_two_racks_are_ambiguous(self):
        self.base[0,3]=.39
        image=self.render(xy=(.25,.12));other=self.render(xy=(.48,.12))
        foreground=np.any(other!=[109,118,132],axis=2);image[foreground]=other[foreground]
        with self.assertRaisesRegex(ValueError,'ambiguous'):self.solve(image)
    def test_distorted_tilted_camera_retains_reference_geometry(self):
        self.d=np.array([.06,-.03,.001,-.002,0.])
        angle=.12;c,s=np.cos(angle),np.sin(angle)
        self.base[:3,:3]=self.base[:3,:3]@np.array([[c,0,s],[0,1,0],[-s,0,c]])
        pose,*_=self.solve(self.render(.7))
        self.assertLess(np.linalg.norm(pose[:2,3]-self.pose[:2,3]),.002)
    def test_pad_layout_does_not_activate_edge_mode(self):
        image=self.render(omit=(0,1,2,3),key=False)
        for x,y in [(350,280),(350,440),(530,280),(530,440)]:
            cv2.rectangle(image,(x,y),(x+12,y+12),(138,144,13),-1)
        with self.assertRaises(ValueError):self.solve(image)
    def test_inputs_and_reference_calibration_are_unchanged(self):
        image=self.render(.7);original=image.copy();k=self.k.copy();base=self.base.copy()
        self.solve(image)
        np.testing.assert_array_equal(image,original);np.testing.assert_array_equal(self.k,k);np.testing.assert_array_equal(self.base,base)
    def test_configuration_matches_actual_mesh_upper_plane(self):
        import struct
        raw=(ROOT/'src/dental_description/meshes/Tool_rack.stl').read_bytes()
        count=struct.unpack_from('<I',raw,80)[0]
        vertices=np.frombuffer(raw,dtype=[('n','<f4',3),('v','<f4',(3,3)),('a','<u2')],offset=84,count=count)['v']*.001
        plane=vertices[np.max(abs(vertices[:,:,2]-.0744),axis=1)<1e-6].reshape(-1,3)
        bounds,_,_,height=edge_geometry(self.cfg['edge_features'],self.cfg['upper_extension_m'])
        np.testing.assert_allclose(bounds,[plane[:,0].min(),plane[:,0].max(),plane[:,1].min(),plane[:,1].max()],atol=1e-6)
        self.assertAlmostEqual(height,float(plane[:,2].mean()),places=6)


class RackEdgeCallbackTest(unittest.TestCase):
    def test_production_callback_empty_and_parked(self):
        import tempfile
        from rack_recorded_test import replay
        for parked in [False,True]:
            fixture=RackEdgesTest();fixture.setUp();image=fixture.render(.7,parked=parked)
            depth=np.full(image.shape[:2],.45-.0744,np.float32)
            with tempfile.TemporaryDirectory(prefix='dental-rack-edge-') as directory:
                path=Path(directory)/'projection.npz'
                np.savez_compressed(path,image=image,depth=depth,k=fixture.k,d=fixture.d,base=fixture.base)
                report=replay(path,None,'parked' if parked else 'empty',Path(directory),.0056,'colour_edges')
                self.assertTrue(report['fine']);self.assertTrue(report['missing_depth_diagnostic_only'])
                self.assertLess(np.linalg.norm(np.array(report['position_m'])-fixture.pose[:3,3]),.002)
    def test_depth_contradiction_keeps_coarse_proposal_but_blocks_fine(self):
        import tempfile
        from rack_recorded_test import replay
        fixture=RackEdgesTest();fixture.setUp();image=fixture.render(.7)
        # Consistent 25 mm height disagreement must never authorise docking.
        depth=np.full(image.shape[:2],.45-.0744-.025,np.float32)
        with tempfile.TemporaryDirectory(prefix='dental-rack-edge-depth-') as directory:
            path=Path(directory)/'projection.npz'
            np.savez_compressed(path,image=image,depth=depth,k=fixture.k,d=fixture.d,base=fixture.base)
            report=replay(path,None,'empty',Path(directory),.0056,'colour_edges',expect_fine=False)
            self.assertTrue(report['coarse']);self.assertFalse(report['fine'])


if __name__=='__main__':unittest.main()
