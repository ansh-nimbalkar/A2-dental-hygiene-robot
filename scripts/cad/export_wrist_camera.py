"""Export the course plate and record official D435 bounds; export tools only.

Requires gmsh 4.14.1 and numpy, not needed by ROS. The original calibration is
never edited. Supply the official realsense2_description/meshes/d435.dae locally.
"""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import tempfile
import xml.etree.ElementTree as ET

import gmsh
import numpy as np


def export(source, d435, output):
    ns={'c':'http://www.collada.org/2005/11/COLLADASchema'}
    tree=ET.parse(d435)
    if float(tree.find('c:asset/c:unit',ns).get('meter'))!=1:
        raise ValueError('Review D435 mesh units before exporting')
    for node in tree.findall('.//c:visual_scene//c:node',ns):
        if any(node.find('c:'+tag,ns) is not None for tag in ('matrix','translate','rotate','scale')):
            raise ValueError('D435 node transforms changed; review bounds conversion')
    points=[]
    for geometry in tree.findall('.//c:geometry',ns):
        sources={s.get('id'):s for s in geometry.findall('c:mesh/c:source',ns)}
        for vertex in geometry.findall('c:mesh/c:vertices/c:input',ns):
            if vertex.get('semantic')=='POSITION':
                data=sources[vertex.get('source')[1:]].find('c:float_array',ns).text
                points.append(np.fromstring(data,sep=' ').reshape(-1,3))
    # Official _d435.urdf.xacro visual origin: Rz(pi/2)Rx(pi/2),
    # xyz [zero_depth_to_glass + glass_to_front, -0.0175, 0].
    rotation=np.array([[0,0,1],[1,0,0],[0,1,0.]])
    body=np.concatenate(points)@rotation.T+[.0043,-.0175,0]
    if not np.isfinite(body).all():raise ValueError('Invalid D435 vertices')
    low,high=body.min(0),body.max(0)
    if not np.allclose(high-low,[.02505,.090,.025],atol=.0002):
        raise ValueError('D435 dimensions changed; review camera model')

    gmsh.initialize(['dental_wrist_export','-nopopup'])
    try:
        gmsh.option.setNumber('General.Terminal',0)
        gmsh.option.setString('Geometry.OCCTargetUnit','MM')
        solids=gmsh.model.occ.importShapes(str(source));gmsh.model.occ.synchronize()
        if len(solids)!=1 or solids[0][0]!=3:raise ValueError('Expected one camera plate solid')
        bounds=np.array(gmsh.model.getBoundingBox(*solids[0]))
        if not np.allclose(bounds,[-37.5,-45,0,112.5,45,5],atol=.0001):
            raise ValueError('Course plate bounds changed; review mounting placement')
        for name,value in {'Mesh.MeshSizeMin':.5,'Mesh.MeshSizeMax':2.,'Mesh.MeshSizeFromCurvature':24,'Mesh.Binary':1}.items():
            gmsh.option.setNumber(name,value)
        gmsh.model.mesh.generate(2)
        with tempfile.TemporaryDirectory(prefix='dental_wrist_export_') as directory:
            path=Path(directory)/'cam_mount.stl';gmsh.write(str(path));raw=path.read_bytes()
        count=struct.unpack_from('<I',raw,80)[0]
        if len(raw)!=84+50*count:raise ValueError('Expected binary STL')
        triangles=np.frombuffer(raw,dtype=[('n','<f4',3),('v','<f4',(3,3)),('a','<u2')],offset=84)['v'].astype(float)
        volume=np.einsum('ij,ij->i',triangles[:,0],np.cross(triangles[:,1],triangles[:,2])).sum()/6
        mass=gmsh.model.occ.getMass(*solids[0]);error=abs(volume-mass)/mass
        if count<4 or error>.02:raise ValueError('Plate mesh volume/winding validation failed')
        manifest={'plate_source':source.name,'plate_sha256':hashlib.sha256(source.read_bytes()).hexdigest(),
                  'mesh_units':'millimetres','gmsh_version':gmsh.__version__,'plate_bounds_mm':bounds.tolist(),
                  'plate_triangles':count,'relative_volume_error':error,
                  'd435_mesh_source':'https://github.com/realsenseai/realsense-ros/blob/ros2-master/realsense2_description/meshes/d435.dae',
                  'd435_urdf_source':'https://github.com/realsenseai/realsense-ros/blob/ros2-master/realsense2_description/urdf/_d435.urdf.xacro',
                  'd435_mesh_sha256':hashlib.sha256(d435.read_bytes()).hexdigest(),
                  'd435_camera_link_bounds_m':[low.tolist(),high.tolist()],
                  'd435_representation':'Conservative box enclosing official visual mesh in existing camera_link; no optical TF replacement'}
        output.mkdir(parents=True,exist_ok=True)
        (output/'cam_mount.stl').write_bytes(raw)
        (output/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
        print(json.dumps(manifest,indent=2))
    finally:gmsh.finalize()


if __name__=='__main__':
    root=Path(__file__).resolve().parents[2]
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source',type=Path,default=root/'docs/cam_mount.step')
    parser.add_argument('--d435-mesh',type=Path,required=True)
    parser.add_argument('--output',type=Path,default=root/'src/dental_description/meshes/wrist_camera')
    args=parser.parse_args();export(args.source,args.d435_mesh,args.output)
