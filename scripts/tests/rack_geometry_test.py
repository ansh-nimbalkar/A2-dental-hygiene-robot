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
from dental_perception.rack_geometry import matrix,grounded_pose,decode_pose_output,refine_entrance,fine_rack_pose,coarse_rack_pose,select_rack_candidate,table_depth_bias,lid_screw_yaw,rack_search_box,unrotate_candidates,RackAmbiguous
from dental_perception.rack_colour import colour_rack_pose,colour_masks,verify_colour_depth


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
    def colour_image(self,image=None,omit=(),brightness=1.,pad_dimensions=(.008,.008)):
        image=np.full((720,960,3),180,np.uint8) if image is None else image.copy()
        cam=np.linalg.inv(self.camera)@self.rack
        for i,point in enumerate(self.cad[:4]):
            if i in omit:continue
            half_x,half_y=np.asarray(pad_dimensions)/2
            square=point+np.array([[-half_x,-half_y,0],[half_x,-half_y,0],[half_x,half_y,0],[-half_x,half_y,0]])
            pixels=cv2.projectPoints(square,cv2.Rodrigues(cam[:3,:3])[0],cam[:3,3],self.k,self.d)[0]
            colour=np.array([25,140,245] if i==2 else [35,200,35])*brightness
            cv2.fillConvexPoly(image,np.rint(pixels).astype(np.int32),tuple(int(x) for x in colour))
        return image
    def colour_fit(self,image):
        settings=yaml.safe_load((ROOT/'src/dental_description/config/rack.yaml').read_text())['colour_features']
        return colour_rack_pose(image,self.cad,self.k,self.d,self.camera,0.,settings)
    def test_colour_pose_rotation_brightness_and_offcentre_view(self):
        for yaw in [-2.7,-1.2,0.,.7,1.6,3.14]:
            self.rack=matrix([.42,.12,0],[0,0,np.sin(yaw/2),np.cos(yaw/2)])
            for brightness in [.4,1.]:
                with self.subTest(yaw=yaw,brightness=brightness):
                    pose,pixels,error=self.colour_fit(self.colour_image(brightness=brightness))
                    self.assertLess(np.linalg.norm(pose[:2,3]-self.rack[:2,3]),.001)
                    angle=np.arctan2(pose[1,0],pose[0,0])-yaw
                    self.assertLess(abs(np.arctan2(np.sin(angle),np.cos(angle))),np.deg2rad(1.))
                    self.assertEqual(np.isfinite(pixels).all(1).sum(),4)
    def test_colour_one_green_occlusion_keeps_identified_pose(self):
        for omitted in [0,1,3]:
            pose,pixels,_=self.colour_fit(self.colour_image(omit=[omitted]))
            self.assertLess(np.linalg.norm(pose[:2,3]-self.rack[:2,3]),.001)
            self.assertEqual(np.isfinite(pixels).all(1).sum(),3)
    def test_hand_cut_large_rectangular_patches_preserve_metric_pose(self):
        for dimensions in [(.025,.018),(.018,.025),(.030,.020)]:
            for yaw in [0.,.7,2.2]:
                self.rack=matrix([.42,.12,0],[0,0,np.sin(yaw/2),np.cos(yaw/2)])
                pose,pixels,_=self.colour_fit(self.colour_image(pad_dimensions=dimensions))
                self.assertLess(np.linalg.norm(pose[:2,3]-self.rack[:2,3]),.001)
                self.assertEqual(np.isfinite(pixels).all(1).sum(),4)
    def test_recommended_eight_mm_pads_at_overview_and_survey(self):
        for height in [.69,.40]:
            self.camera[2,3]=height
            for yaw in [-.8,0.,1.4]:
                self.rack=matrix([.42,.12,0],[0,0,np.sin(yaw/2),np.cos(yaw/2)])
                pose,pixels,_=self.colour_fit(self.colour_image(pad_dimensions=(.008,.008)))
                self.assertEqual(np.isfinite(pixels).all(1).sum(),4)
                self.assertLess(np.linalg.norm(pose[:2,3]-self.rack[:2,3]),.001)
    def test_large_patches_cannot_hide_wrong_centre_spacing(self):
        self.cad[2,0]+=.012;image=self.colour_image(pad_dimensions=(.025,.018));self.cad[2,0]-=.012
        with self.assertRaisesRegex(ValueError,'spacing'):
            self.colour_fit(image)
    def test_oversized_coloured_regions_are_still_rejected_with_diagnostics(self):
        with self.assertRaisesRegex(ValueError,'size.*rejects.*mask pixels'):
            self.colour_fit(self.colour_image(pad_dimensions=(.045,.045)))
    def test_colour_orange_is_required_for_orientation(self):
        with self.assertRaisesRegex(ValueError,'need orange'):
            self.colour_fit(self.colour_image(omit=[2]))
    def test_colour_white_jaw_and_black_tool_are_not_tape_pads(self):
        for value in [0,180,255]:
            with self.assertRaisesRegex(ValueError,'need orange'):
                self.colour_fit(np.full((720,960,3),value,np.uint8))
    def test_colour_wrong_pad_spacing_is_rejected(self):
        self.cad[2,0]+=.012;image=self.colour_image();self.cad[2,0]-=.012
        with self.assertRaisesRegex(ValueError,'spacing'):
            self.colour_fit(image)
    def test_colour_two_identified_racks_are_ambiguous(self):
        image=self.colour_image();self.rack[0,3]-=.18
        image=self.colour_image(image)
        with self.assertRaisesRegex(ValueError,'ambiguous'):
            self.colour_fit(image)
    def test_colour_depth_is_optional_but_strong_height_disagreement_is_rejected(self):
        depth,_=self.depth_fixture();pose,pixels,_=self.colour_fit(self.colour_image())
        self.assertIn('unavailable',verify_colour_depth(None,pixels,self.k,self.d,self.camera,.0688,.008))
        self.assertIn('sparse',verify_colour_depth(np.zeros_like(depth),pixels,self.k,self.d,self.camera,.0688,.008))
        self.assertIn('depth',verify_colour_depth(depth,pixels,self.k,self.d,self.camera,.0688,.008))
        depth[depth>0]-=.020
        with self.assertRaisesRegex(ValueError,'height disagreement'):
            verify_colour_depth(depth,pixels,self.k,self.d,self.camera,.0688,.008)
    def test_colour_depth_tolerates_small_stereo_bias(self):
        depth,_=self.depth_fixture();_,pixels,_=self.colour_fit(self.colour_image())
        depth[depth>0]-=.006
        self.assertIn('depth',verify_colour_depth(depth,pixels,self.k,self.d,self.camera,.0688,.008))
    def test_colour_parked_black_tool_leaves_pad_pattern_visible(self):
        image,depth,box=self.black_flange_fixture();image=self.colour_image(image)
        pose,_,_=self.colour_fit(image)
        self.assertLess(np.linalg.norm(pose[:2,3]-self.rack[:2,3]),.001)
    def test_colour_offcentre_camera_headings(self):
        for dx,dy in [(-.12,-.10),(-.12,.10),(.12,-.10),(.12,.10)]:
            self.camera=matrix([.4+dx,.1+dy,.6],[1,0,0,0])
            co,si=np.cos(.8),np.sin(.8)
            self.camera[:3,:3]=np.array([[co,-si,0],[si,co,0],[0,0,1]])@self.camera[:3,:3]
            pose,_,_=self.colour_fit(self.colour_image())
            self.assertLess(np.linalg.norm(pose[:2,3]-self.rack[:2,3]),.001)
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
    def trimmed_lid(self,erosion):
        depth,box=self.depth_fixture();yy,xx=np.mgrid[:720,:960]
        rays=np.c_[(xx.ravel()-480)/900,(yy.ravel()-360)/900,np.ones(720*960)]@self.camera[:3,:3].T
        world=self.camera[:3,3]+rays*depth.ravel()[:,None]
        local=(world-self.rack[:3,3])@self.rack[:3,:3]
        lid=abs(local[:,2]-.0688)<.003
        edge=(local[:,0]<-.031+erosion)|(local[:,0]>.074-erosion)|(abs(local[:,1])>.056-erosion)
        depth.ravel()[lid&edge]=0
        return depth,box
    def test_small_stereo_lid_edge_loss_preserves_docking_yaw(self):
        depth,box=self.trimmed_lid(.0015)
        fitted,_=fine_rack_pose(depth,box,self.k,self.d,self.camera,0.)
        self.assertLess(np.linalg.norm(fitted[:2,3]-self.rack[:2,3]),.001)
        self.assertLess(abs(np.arctan2(fitted[1,0],fitted[0,0])-.7),np.deg2rad(2.))
    def test_large_missing_lid_edges_still_reject_docking_yaw(self):
        depth,box=self.trimmed_lid(.008)
        with self.assertRaisesRegex(ValueError,'corners.*mm.*orientation not verified'):
            fine_rack_pose(depth,box,self.k,self.d,self.camera,0.)
    def test_fragmented_lid_retains_supported_corner_islands(self):
        depth,box=self.depth_fixture();yy,xx=np.mgrid[:720,:960]
        lid=abs(depth-(.6-.0688))<.003
        gaps=((xx>=480)&(xx<=489))|((yy>=340)&(yy<=349))
        depth[lid&gaps]=0
        fitted,_=fine_rack_pose(depth,box,self.k,self.d,self.camera,0.)
        self.assertLess(np.linalg.norm(fitted[:2,3]-self.rack[:2,3]),.001)
        self.assertLess(abs(np.arctan2(fitted[1,0],fitted[0,0])-.7),np.deg2rad(1.))
    def test_jaw_false_positive_is_rejected_by_height_not_confidence(self):
        depth,box=self.depth_fixture();depth[30:190,20:180]=.58  # 20 mm jaw surface
        jaw=(np.zeros((5,2)),np.ones(5),.99,np.array([20,30,160,160]))
        rack=(self.pixels,np.ones(5),.80,np.array(box))
        selected,_=select_rack_candidate([jaw,rack],depth,self.k,self.d,self.camera,0.)
        self.assertEqual(selected[2],.80)
    def test_two_depth_supported_candidates_remain_ambiguous(self):
        depth=np.full((720,960),.6,np.float32)
        depth[100:300,100:300]=.5312;depth[100:300,600:800]=.5312
        candidates=[(np.zeros((5,2)),np.ones(5),score,np.array(box)) for score,box in [(.99,[100,100,200,200]),(.8,[600,100,200,200])]]
        with self.assertRaisesRegex(ValueError,'2 depth-supported'):select_rack_candidate(candidates,depth,self.k,self.d,self.camera,0.)
    def black_flange_fixture(self):
        depth,box=self.depth_fixture();depth[depth==0]=.6
        image=np.full((720,960,3),180,np.uint8)
        angle=np.linspace(0,2*np.pi,256)
        circle=np.c_[.0415*np.cos(angle),.0415*np.sin(angle),np.full(len(angle),.111)]
        gear=np.array([[.032,-.009,.111],[.052,-.009,.111],[.052,.009,.111],[.032,.009,.111]])
        for shape in [circle,gear]:
            pixel=cv2.projectPoints(shape,cv2.Rodrigues(self.cam[:3,:3])[0],self.cam[:3,3],self.k,self.d)[0]
            cv2.fillConvexPoly(image,np.rint(pixel).astype(np.int32),(35,35,35))
        depth[image[:,:,0]<80]=0  # RealSense has no useful return from black plastic.
        depth[depth>0]-=.003
        return image,depth,box
    def test_black_flange_uses_rgb_with_biased_depth_lid_validation(self):
        image,depth,box=self.black_flange_fixture()
        bias=table_depth_bias(depth,box,self.k,self.d,self.camera,0.)
        self.assertAlmostEqual(bias,.003,places=6)
        fitted,error=fine_rack_pose(depth,box,self.k,self.d,self.camera,0.,True,image=image,depth_bias=bias)
        self.assertLess(np.linalg.norm(fitted[:2,3]-self.rack[:2,3]),.001)
        self.assertLess(error,.0012)
    def test_rgb_circle_without_lid_depth_cannot_authorise_pose(self):
        image,depth,box=self.black_flange_fixture();depth[abs(depth-(.6-.0688-.003))<.004]=0
        with self.assertRaisesRegex(ValueError,'lid depth'):fine_rack_pose(depth,box,self.k,self.d,self.camera,0.,True,image=image,depth_bias=.003)
    def test_coarse_seed_recovers_parked_rack_without_learned_landmarks(self):
        image,depth,_=self.black_flange_fixture()
        seed=self.rack[:3,3]+[.06,-.04,0.]
        box=rack_search_box(seed,self.k,self.d,self.camera,0.,image.shape,image=image,parked=True)
        bias=table_depth_bias(depth,box,self.k,self.d,self.camera,0.)
        fitted,_=fine_rack_pose(depth,box,self.k,self.d,self.camera,0.,True,image=image,depth_bias=bias)
        self.assertLess(np.linalg.norm(fitted[:2,3]-self.rack[:2,3]),.001)
        depth[abs(depth-(.6-.0688-.003))<.004]=0
        with self.assertRaisesRegex(ValueError,'lid depth'):
            fine_rack_pose(depth,box,self.k,self.d,self.camera,0.,True,image=image,depth_bias=bias)
    def test_search_roi_contains_rotated_rack_and_rejects_out_of_view(self):
        for heading in [0.,np.pi/2,np.pi]:
            camera=self.camera.copy();co,si=np.cos(heading),np.sin(heading)
            camera[:3,:3]=np.array([[co,-si,0],[si,co,0],[0,0,1.]])@camera[:3,:3]
            box=rack_search_box(self.rack[:3,3],self.k,self.d,camera,0.,(720,960,3))
            cam=np.linalg.inv(camera)@self.rack
            points=cv2.projectPoints(self.cad,cv2.Rodrigues(cam[:3,:3])[0],cam[:3,3],self.k,self.d)[0].reshape(-1,2)
            self.assertTrue(((points>=box[:2])&(points<=box[:2]+box[2:])).all())
        with self.assertRaisesRegex(ValueError,'outside'):
            rack_search_box([4.,4.,0.],self.k,self.d,self.camera,0.,(720,960,3))
    def test_excessive_table_bias_is_rejected(self):
        _,depth,box=self.black_flange_fixture();depth[depth>0]-=.02
        with self.assertRaises(ValueError):table_depth_bias(depth,box,self.k,self.d,self.camera,0.)
    def screw_image(self,count):
        image=np.full((720,960,3),180,np.uint8)
        points=cv2.projectPoints(self.cad[:count],cv2.Rodrigues(self.cam[:3,:3])[0],self.cam[:3,3],self.k,self.d)[0].reshape(-1,2)
        for point in points:cv2.circle(image,tuple(np.rint(point).astype(int)),5,(45,45,45),-1)
        return image
    def test_three_natural_fasteners_recover_metric_yaw(self):
        for count in [3,4]:
            fitted=lid_screw_yaw(self.screw_image(count),[180,30,620,620],self.k,self.d,self.camera,.0688,self.rack[:2,3])
            self.assertIsNotNone(fitted)
            yaw,error=fitted
            self.assertLess(abs(yaw-.7),np.deg2rad(1.))
            self.assertLess(error,.0015)
    def test_two_fasteners_cannot_replace_lid_verification(self):
        self.assertIsNone(lid_screw_yaw(self.screw_image(2),[180,30,620,620],self.k,self.d,self.camera,.0688,self.rack[:2,3]))
    def test_shadow_connected_recesses_still_resolve_yaw(self):
        image=self.screw_image(4)
        pixels=cv2.projectPoints(self.cad[:4],cv2.Rodrigues(self.cam[:3,:3])[0],self.cam[:3,3],self.k,self.d)[0].reshape(-1,2)
        for x,y in np.rint(pixels).astype(int):
            cv2.line(image,(x,y+4),(x,y+35),(45,45,45),2)
        fit=lid_screw_yaw(image,[180,30,620,620],self.k,self.d,self.camera,.0688,self.rack[:2,3])
        self.assertIsNotNone(fit)
        self.assertLess(abs(fit[0]-.7),np.deg2rad(1.))
    def test_incorrect_circle_pattern_cannot_supply_docking_yaw(self):
        image=np.full((720,960,3),180,np.uint8)
        wrong=self.cad[:4].copy();wrong[:,:2]*=1.25
        points=cv2.projectPoints(wrong,cv2.Rodrigues(self.cam[:3,:3])[0],self.cam[:3,3],self.k,self.d)[0].reshape(-1,2)
        for point in points:cv2.circle(image,tuple(np.rint(point).astype(int)),6,(45,45,45),-1)
        self.assertIsNone(lid_screw_yaw(image,[180,30,620,620],self.k,self.d,self.camera,.0688,self.rack[:2,3]))
    def test_rotated_inference_preserves_original_calibrated_pixels(self):
        pixels=np.array([[0.,0.],[639.,0.],[639.,479.],[0.,479.],[200.,150.]])
        for turns in range(4):
            x,y=pixels.T
            rotated=[pixels,np.c_[y,639-x],np.c_[639-x,479-y],np.c_[479-y,x]][turns]
            lo=rotated.min(0);box=np.r_[lo,rotated.max(0)-lo]
            result=unrotate_candidates([(rotated,np.ones(5),.9,box)],turns,(480,640,3))[0]
            np.testing.assert_allclose(result[0],pixels)
            np.testing.assert_allclose(result[3],[0,0,639,479])
    def test_fasteners_use_observed_bounded_lid_plane(self):
        image,depth,box=self.black_flange_fixture()
        lid=abs(depth-(.6-.0688-.003))<.003
        depth[lid]=.6-.0718-.003
        landmarks=self.cad[:3].copy();landmarks[:,2]=.0718
        pixels=cv2.projectPoints(landmarks,cv2.Rodrigues(self.cam[:3,:3])[0],self.cam[:3,3],self.k,self.d)[0].reshape(-1,2)
        for point in pixels:cv2.circle(image,tuple(np.rint(point).astype(int)),5,(45,45,45),-1)
        pose,_=fine_rack_pose(depth,box,self.k,self.d,self.camera,0.,True,image=image,depth_bias=.003)
        self.assertLess(abs(np.arctan2(pose[1,0],pose[0,0])-.7),np.deg2rad(1.))
    def test_table_plane_cannot_become_rack(self):
        depth,box=self.depth_fixture();depth[depth>0]=.6
        with self.assertRaisesRegex(ValueError,'height'):fine_rack_pose(depth,box,self.k,self.d,self.camera,0.)
    def mesh_depth_fixture(self,parked,extension=0.):
        import struct
        def load(path):
            raw=path.read_bytes();count=struct.unpack_from('<I',raw,80)[0]
            dtype=np.dtype([('n','<f4',3),('v','<f4',(3,3)),('a','<u2')])
            return np.frombuffer(raw,dtype=dtype,offset=84,count=count)['v'].astype(float)*.001
        triangles=load(ROOT/'src/dental_description/meshes/Tool_rack.stl')
        triangles[:,:,2]+=extension
        if parked:
            tool=load(ROOT/'src/dental_description/meshes/end_effector_v7/tool.stl')+[.00985,0,.190+extension]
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
    def test_internal_spacer_moves_upper_surfaces_but_keeps_rack_origin_on_table(self):
        for parked in [False,True]:
            depth,box=self.mesh_depth_fixture(parked,.0056)
            fitted,_=fine_rack_pose(depth,box,self.k,self.d,self.camera,0.,parked,upper_extension=.0056)
            self.assertEqual(fitted[2,3],0.)
            self.assertLess(np.linalg.norm(fitted[:2,3]-self.rack[:2,3]),.0015)
            with self.assertRaises(ValueError):fine_rack_pose(depth,box,self.k,self.d,self.camera,0.,parked)
    def test_raising_only_entrance_does_not_match_an_upper_body_spacer(self):
        depth,box=self.depth_fixture()
        entrance=abs(depth-(.6-.100))<.003
        depth[entrance]-=.0056
        with self.assertRaisesRegex(ValueError,'lid depth'):
            fine_rack_pose(depth,box,self.k,self.d,self.camera,0.,upper_extension=.0056)
    def test_offcentre_actual_mesh_fits_empty_and_occupied_rack(self):
        for dx,dy in [(-.12,-.10),(-.12,.10),(.12,-.10),(.12,.10)]:
            self.camera=matrix([.4+dx,.1+dy,.6],[1,0,0,0])
            box=rack_search_box(self.rack[:3,3],self.k,self.d,self.camera,0.,(720,960,3))
            for parked in [False,True]:
                depth,_=self.mesh_depth_fixture(parked)
                fitted,_=fine_rack_pose(depth,box,self.k,self.d,self.camera,0.,parked)
                self.assertLess(np.linalg.norm(fitted[:2,3]-self.rack[:2,3]),.0015)
                self.assertLess(abs(np.arctan2(fitted[1,0],fitted[0,0])-.7),np.deg2rad(1.))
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
