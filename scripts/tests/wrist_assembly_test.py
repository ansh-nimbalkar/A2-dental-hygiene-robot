#!/usr/bin/env python3
"""Offline CAD-bound and calibrated-frame checks; no ROS graph or camera."""
import hashlib
import json
from pathlib import Path
import struct
import unittest
import xml.etree.ElementTree as ET

import numpy as np
import xacro
import yaml

ROOT=Path(__file__).resolve().parents[2]
DESCRIPTION=ROOT/'src/dental_description'


def transform(xyz, rpy=(0.,0.,0.)):
    r,p,y=rpy;sr,sp,sy=np.sin([r,p,y]);cr,cp,cy=np.cos([r,p,y])
    t=np.eye(4);t[:3,3]=xyz
    t[:3,:3]=[[cy*cp,cy*sp*sr-sy*cr,cy*sp*cr+sy*sr],
              [sy*cp,sy*sp*sr+cy*cr,sy*sp*cr-cy*sr],[-sp,cp*sr,cp*cr]]
    return t


def fixed(root,child):
    if child=='tool0':return np.eye(4)
    joint=next(j for j in root.findall('joint') if j.find('child').get('link')==child)
    assert joint.get('type')=='fixed',child
    origin=joint.find('origin')
    values=lambda name:[float(v) for v in origin.get(name,'0 0 0').split()]
    return fixed(root,joint.find('parent').get('link'))@transform(values('xyz'),values('rpy'))


class WristAssemblyTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.assembly=yaml.safe_load((DESCRIPTION/'config/wrist_assembly.yaml').read_text())
        cls.geometry=yaml.safe_load((DESCRIPTION/'config/tool_geometry.yaml').read_text())
        cls.manifest=json.loads((DESCRIPTION/'meshes/wrist_camera/manifest.json').read_text())

    def expand(self,geometry=None,detachable=False):
        mappings={'name':'ur5e','ur_type':'ur5e','robot_ip':'0.0.0.0',
                  'use_fake_hardware':'true','detachable_tool':str(detachable).lower()}
        if geometry:mappings['tool_geometry_file']=str(geometry)
        return ET.fromstring(xacro.process_file(str(DESCRIPTION/'urdf/ur5e_dental.urdf.xacro'),mappings=mappings).toxml())

    def test_calibrated_frames_and_tcp_unchanged_with_and_without_tool(self):
        camera=self.geometry['wrist_camera']
        for detachable in (False,True):
            model=self.expand(detachable=detachable)
            np.testing.assert_allclose(fixed(model,'camera_link'),transform(camera['xyz_m'],camera['rpy_rad']),atol=1e-12)
            np.testing.assert_allclose(fixed(model,'dental_brush_tip')[:3,3],[-.00985,0,.2208],atol=1e-12)
            self.assertEqual(len(model.findall("joint[@name='dental_wrist_camera_joint']")),1)
            self.assertIsNone(model.find("link[@name='camera_color_optical_frame']"))

    def test_existing_lab_geometry_profiles_remain_compatible(self):
        profiles=list((ROOT/'calibration').glob('*/tool_geometry.yaml'))
        self.assertTrue(profiles)
        for profile in profiles:
            geometry=yaml.safe_load(profile.read_text());model=self.expand(profile)
            camera=geometry['wrist_camera']
            np.testing.assert_allclose(fixed(model,camera['frame']),transform(camera['xyz_m'],camera['rpy_rad']),atol=1e-12)

    def test_camera_collision_encloses_official_mesh_in_calibrated_link(self):
        body=self.assembly['d435_body'];centre=np.array(body['xyz_m']);half=np.array(body['dimensions_m'])/2
        low,high=np.array(self.manifest['d435_camera_link_bounds_m'])
        self.assertTrue(np.all(centre-half<=low));self.assertTrue(np.all(centre+half>=high))
        # Avoid a wrongly centred 90 mm box that misses the real case by 17.5 mm.
        self.assertLess(centre[1],-.017)

    def test_plate_mesh_source_units_and_camera_side(self):
        manifest=self.manifest
        self.assertEqual(hashlib.sha256((ROOT/'docs/cam_mount.step').read_bytes()).hexdigest(),manifest['plate_sha256'])
        raw=(DESCRIPTION/'meshes/wrist_camera/cam_mount.stl').read_bytes();count=struct.unpack_from('<I',raw,80)[0]
        self.assertEqual(len(raw),84+50*count)
        points=np.frombuffer(raw,dtype=[('n','<f4',3),('v','<f4',(3,3)),('a','u2')],offset=84)['v'].reshape(-1,3)
        # Curved edge triangulation need not hit the exact analytic extrema.
        np.testing.assert_allclose(points.min(0),[-37.5,-45,0],atol=.01)
        np.testing.assert_allclose(points.max(0),[112.5,45,5],atol=.01)
        mount=self.assembly['camera_mount'];extension=transform(mount['xyz_m'],mount['rpy_rad'])@np.array([.1125,0,0,1])
        self.assertLess(extension[1],-.11)

    def test_receiver_envelope_uses_included_35mm_stack_once(self):
        receiver=self.assembly['receiver_stack'];z=receiver['xyz_m'][2];half=receiver['dimensions_m'][2]/2
        self.assertAlmostEqual(z-half,.005)
        self.assertAlmostEqual(z+half,.040)
        self.assertAlmostEqual(self.geometry['mount']['xyz_m'][2]-.0098,z+half)


if __name__=='__main__':unittest.main()
