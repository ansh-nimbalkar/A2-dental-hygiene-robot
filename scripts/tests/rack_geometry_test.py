#!/usr/bin/env python3
"""Independent synthetic projection checks; no ROS graph, hardware or learned weights."""
import sys
import unittest
from pathlib import Path
import cv2
import numpy as np
import yaml

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/dental_perception'))
from dental_perception.rack_geometry import matrix,grounded_pose,depth_support,decode_pose_output,refine_entrance


class RackGeometryTest(unittest.TestCase):
    def setUp(self):
        self.cad=np.array(yaml.safe_load((ROOT/'src/dental_description/config/rack.yaml').read_text())['keypoints_m'])
        self.k=np.array([[900.,0,480],[0,900,360],[0,0,1]])
        self.d=np.zeros(5);self.camera=matrix([.4,.1,.6],[1,0,0,0])
        self.rack=matrix([.42,.12,0],[0,0,np.sin(.35),np.cos(.35)])
        self.cam=np.linalg.inv(self.camera)@self.rack
        self.pixels=cv2.projectPoints(self.cad,cv2.Rodrigues(self.cam[:3,:3])[0],self.cam[:3,3],self.k,self.d)[0].reshape(-1,2)
    def test_grounded_rotated_fit(self):
        actual,rms=grounded_pose(self.pixels,np.ones(5),self.cad,self.k,self.d,self.camera)
        np.testing.assert_allclose(actual,self.rack,atol=1e-8);self.assertLess(rms,1e-8)
    def test_wrong_keypoint_identity_rejected(self):
        wrong=self.pixels.copy();wrong[[0,1]]=wrong[[1,0]]
        with self.assertRaisesRegex(ValueError,'reprojection'):grounded_pose(wrong,np.ones(5),self.cad,self.k,self.d,self.camera)
    def test_missing_keypoints_rejected(self):
        with self.assertRaisesRegex(ValueError,'four visible'):grounded_pose(self.pixels,[1,1,1,0,0],self.cad,self.k,self.d,self.camera)
    def test_depth_validates_surface_not_hole(self):
        depth=np.zeros((720,960),np.float32)
        for x,y in self.pixels[:4].round().astype(int):depth[y-2:y+3,x-2:x+3]=.6-.0648
        self.assertEqual(depth_support(depth,self.pixels,self.cad,np.ones(5),self.k,self.d,self.camera),4)
        depth[depth>0]=.6
        with self.assertRaisesRegex(ValueError,'surface depth'):depth_support(depth,self.pixels,self.cad,np.ones(5),self.k,self.d,self.camera)
    def test_pose_decoder_letterbox_and_ambiguity(self):
        out=np.zeros((1,20,3),np.float32);row=out[0,:,0];row[:5]=[320,320,200,200,.9]
        raw=np.c_[self.pixels*(2/3)+[0,80],np.ones(5)];row[5:]=raw.ravel()
        points,_,_=decode_pose_output(out,640,(720,960,3));np.testing.assert_allclose(points,self.pixels,atol=1e-4)
        out[0,:,1]=out[0,:,0];out[0,0,1]=30
        with self.assertRaisesRegex(ValueError,'independent'):decode_pose_output(out,640,(720,960,3))
    def test_rim_refinement_and_missing_rim(self):
        image=np.zeros((720,960,3),np.uint8)
        a=np.linspace(0,2*np.pi,200);ring=np.c_[.0275*np.cos(a),.0275*np.sin(a),np.full(len(a),.1)]
        p=cv2.projectPoints(ring,cv2.Rodrigues(self.cam[:3,:3])[0],self.cam[:3,3],self.k,self.d)[0]
        cv2.polylines(image,[np.rint(p).astype(np.int32)],True,(255,255,255),1)
        predicted=self.rack.copy();predicted[0,3]+=.0015
        fitted,error=refine_entrance(image,predicted,self.k,self.d,self.camera)
        self.assertLess(np.linalg.norm(fitted[:2,3]-self.rack[:2,3]),.0005)
        self.assertLess(error,.0008)
        with self.assertRaisesRegex(ValueError,'edges not visible'):refine_entrance(image*0,predicted,self.k,self.d,self.camera)


if __name__=='__main__':unittest.main()
