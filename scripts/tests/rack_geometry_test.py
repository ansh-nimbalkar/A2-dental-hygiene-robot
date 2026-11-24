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
from dental_perception.rack_geometry import matrix,grounded_pose,decode_pose_output,refine_entrance,fine_rack_pose,coarse_rack_pose


class RackGeometryTest(unittest.TestCase):
    def setUp(self):
        self.cad=np.array(yaml.safe_load((ROOT/'src/dental_description/config/rack.yaml').read_text())['keypoints_m'])
        self.k=np.array([[900.,0,480],[0,900,360],[0,0,1]])
        self.d=np.zeros(5);self.camera=matrix([.4,.1,.6],[1,0,0,0])
        self.rack=matrix([.42,.12,0],[0,0,np.sin(.35),np.cos(.35)])
        self.cam=np.linalg.inv(self.camera)@self.rack
        self.pixels=cv2.projectPoints(self.cad,cv2.Rodrigues(self.cam[:3,:3])[0],self.cam[:3,3],self.k,self.d)[0].reshape(-1,2)
    def depth_fixture(self):
        # Independent ray-cast annulus + asymmetric lid, not detector landmarks.
        yy,xx=np.mgrid[:720,:960]
        rays=np.c_[(xx.ravel()-480)/900,(yy.ravel()-360)/900,np.ones(720*960)]
        world_rays=rays@self.camera[:3,:3].T
        depth=np.zeros(720*960,np.float32)
        for height in [.0688,.100]:
            distance=(height-self.camera[2,3])/world_rays[:,2]
            world=self.camera[:3,3]+world_rays*distance[:,None]
            local=(world-self.rack[:3,3])@self.rack[:3,:3]
            if height==.100:
                radius=np.linalg.norm(local[:,:2],axis=1);good=(radius>=.0275)&(radius<=.041)
            else:good=(local[:,0]>=-.031)&(local[:,0]<=.074)&(abs(local[:,1])<=.056)
            depth[good]=distance[good]
        rng=np.random.default_rng(42);good=depth>0
        depth[good]+=rng.normal(0,.0005,good.sum())
        return depth.reshape(720,960),[230,80,540,510]
    def test_depth_fit_independent_of_bad_learned_keypoints(self):
        for yaw in [0.,.7,1.57,2.5,3.14,-2.2]:
            self.rack=matrix([.42,.12,0],[0,0,np.sin(yaw/2),np.cos(yaw/2)])
            depth,box=self.depth_fixture()
            fitted,error=fine_rack_pose(depth,box,self.k,self.d,self.camera,0.)
            self.assertLess(np.linalg.norm(fitted[:2,3]-self.rack[:2,3]),.001)
            actual=np.arctan2(fitted[1,0],fitted[0,0])
            self.assertLess(abs(np.arctan2(np.sin(actual-yaw),np.cos(actual-yaw))),np.deg2rad(1.))
            self.assertLess(error,.0012)
            coarse=coarse_rack_pose(depth,box,self.k,self.d,self.camera,0.)
            self.assertLess(np.linalg.norm(coarse[:2,3]-self.rack[:2,3]),.02)
    def test_rim_fit_tolerates_missing_depth_without_filling_hole(self):
        depth,box=self.depth_fixture();rng=np.random.default_rng(123)
        good=depth>0;depth[good]+=rng.normal(0,.001,good.sum())
        depth[rng.random(depth.shape)<.15]=0
        fitted,_=fine_rack_pose(depth,box,self.k,self.d,self.camera,0.)
        self.assertLess(np.linalg.norm(fitted[:2,3]-self.rack[:2,3]),.001)
    def test_filled_disk_is_not_a_valid_rack_entrance(self):
        depth,box=self.depth_fixture()
        centre=cv2.projectPoints(np.array([[0.,0.,.100]]),cv2.Rodrigues(self.cam[:3,:3])[0],self.cam[:3,3],self.k,self.d)[0].reshape(2)
        cv2.circle(depth,tuple(np.rint(centre).astype(int)),int(.0275*900/.5),.5,-1)
        with self.assertRaisesRegex(ValueError,'annulus'):fine_rack_pose(depth,box,self.k,self.d,self.camera,0.)
    def test_one_occluded_lid_corner_keeps_verified_orientation(self):
        depth,box=self.depth_fixture();yy,xx=np.mgrid[:720,:960]
        rays=np.c_[(xx.ravel()-480)/900,(yy.ravel()-360)/900,np.ones(720*960)]@self.camera[:3,:3].T
        world=self.camera[:3,3]+rays*depth.ravel()[:,None]
        local=(world-self.rack[:3,3])@self.rack[:3,:3]
        occluded=(local[:,0]>.05)&(local[:,1]>.03)&(abs(local[:,2]-.0688)<.004)
        depth.ravel()[occluded]=0
        fitted,_=fine_rack_pose(depth,box,self.k,self.d,self.camera,0.)
        self.assertLess(abs(np.arctan2(fitted[1,0],fitted[0,0])-.7),np.deg2rad(1.))
    def test_missing_lid_cannot_supply_docking_yaw(self):
        depth,box=self.depth_fixture();depth[abs(depth-(.6-.0688))<.003]=0
        with self.assertRaisesRegex(ValueError,'lid depth'):fine_rack_pose(depth,box,self.k,self.d,self.camera,0.)
    def test_table_plane_cannot_become_rack(self):
        depth,box=self.depth_fixture();depth[depth>0]=.6
        with self.assertRaisesRegex(ValueError,'height'):fine_rack_pose(depth,box,self.k,self.d,self.camera,0.)
    def mesh_depth_fixture(self,parked):
        import struct
        def load(path):
            raw=path.read_bytes();count=struct.unpack_from('<I',raw,80)[0]
            dtype=np.dtype([('n','<f4',3),('v','<f4',(3,3)),('a','<u2')])
            return np.frombuffer(raw,dtype=dtype,offset=84,count=count)['v'].astype(float)*.001
        triangles=load(ROOT/'src/dental_description/meshes/Tool_rack.stl')
        if parked:
            tool=load(ROOT/'src/dental_description/meshes/end_effector_v7/tool.stl')+[.00985,0,.190]
            triangles=np.concatenate([triangles,tool])
        # Exact downward visibility: paint actual horizontal mesh faces back to
        # front. This exposes occlusion hidden by the ideal annulus fixture.
        triangles=triangles[np.ptp(triangles[:,:,2],axis=1)<1e-7]
        triangles=triangles[np.argsort(triangles[:,:,2].mean(1))]
        depth=np.full((720,960),self.camera[2,3],np.float32)
        cam=np.linalg.inv(self.camera)@self.rack
        for triangle in triangles:
            points=triangle@cam[:3,:3].T+cam[:3,3]
            pixel=points[:,:2]/points[:,2,None]*900+[480,360]
            cv2.fillConvexPoly(depth,np.rint(pixel).astype(np.int32),float(points[0,2]))
        depth+=np.random.default_rng(44).normal(0,.0007,depth.shape)
        return depth,[180,30,620,620]
    def test_actual_mesh_visibility_with_and_without_parked_tool(self):
        for yaw in [0.,.7,2.2]:
            self.rack=matrix([.42,.12,0],[0,0,np.sin(yaw/2),np.cos(yaw/2)])
            for parked in [False,True]:
                with self.subTest(yaw=yaw,parked=parked):
                    depth,box=self.mesh_depth_fixture(parked)
                    fitted,_=fine_rack_pose(depth,box,self.k,self.d,self.camera,0.,parked)
                    self.assertLess(np.linalg.norm(fitted[:2,3]-self.rack[:2,3]),.001)
                    actual=np.arctan2(fitted[1,0],fitted[0,0])
                    self.assertLess(abs(np.arctan2(np.sin(actual-yaw),np.cos(actual-yaw))),np.deg2rad(1.))
    def test_parked_flange_cannot_be_accepted_as_an_empty_rack(self):
        depth,box=self.mesh_depth_fixture(True)
        with self.assertRaises(ValueError):fine_rack_pose(depth,box,self.k,self.d,self.camera,0.,False)
    def test_grounded_rotated_fit(self):
        actual,rms=grounded_pose(self.pixels,np.ones(5),self.cad,self.k,self.d,self.camera)
        np.testing.assert_allclose(actual,self.rack,atol=1e-8);self.assertLess(rms,1e-8)
    def test_wrong_keypoint_identity_rejected(self):
        wrong=self.pixels.copy();wrong[[0,1]]=wrong[[1,0]]
        with self.assertRaisesRegex(ValueError,'reprojection'):grounded_pose(wrong,np.ones(5),self.cad,self.k,self.d,self.camera)
    def test_missing_keypoints_rejected(self):
        with self.assertRaisesRegex(ValueError,'four visible'):grounded_pose(self.pixels,[1,1,1,0,0],self.cad,self.k,self.d,self.camera)
    def test_configured_lid_fasteners_match_mesh_recesses(self):
        import struct
        raw=(ROOT/'docs/R11_motorised_rack_1station_full.stl').read_bytes()
        count=struct.unpack_from('<I',raw,80)[0]
        dtype=np.dtype([('n','<f4',3),('v','<f4',(3,3)),('a','<u2')])
        vertices=np.unique(np.frombuffer(raw,dtype=dtype,offset=84,count=count)['v'].reshape(-1,3),axis=0)*.001
        for point in self.cad[:4]:
            at_level=vertices[abs(vertices[:,2]-point[2])<1e-7]
            radius=np.linalg.norm(at_level[:,:2]-point[:2],axis=1)
            self.assertGreaterEqual(np.count_nonzero(abs(radius-.00325)<1e-6),24)
            self.assertAlmostEqual(point[2],.0688)
    def test_pose_decoder_letterbox_and_ambiguity(self):
        out=np.zeros((1,20,3),np.float32);row=out[0,:,0];row[:5]=[320,320,200,200,.9]
        raw=np.c_[self.pixels*(2/3)+[0,80],np.ones(5)];row[5:]=raw.ravel()
        points,_,_=decode_pose_output(out,640,(720,960,3));np.testing.assert_allclose(points,self.pixels,atol=1e-4)
        _,_,_,box=decode_pose_output(out,640,(720,960,3),with_box=True)
        np.testing.assert_allclose(box,[330,210,300,300],atol=1e-4)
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
