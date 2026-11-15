"""Tessellate the EE_v7 locked STEP assembly, preserving its CAD coordinates.

Export-only dependencies: gmsh 4.14.1 and numpy. Neither is needed to load
the packaged STL meshes or the URDF in ROS.
"""

import argparse
import hashlib
import json
from pathlib import Path
import struct

import gmsh
import numpy as np


PARTS = (
    "lid", "frame", "cup", "face_plate", "servo", "cable_px", "cable_nx",
    "horn", "coupler", "shim", "key", "tool",
)
STL_RECORD = np.dtype([
    ("normal", "<f4", (3,)), ("vertices", "<f4", (3, 3)), ("attribute", "<u2"),
])


def export(source, output):
    source_bytes = source.read_bytes()
    if not source_bytes.startswith(b"ISO-10303-21;"):
        raise ValueError("Expected a non-empty STEP assembly")
    if b"SI_UNIT(.MILLI.,.METRE.)" not in source_bytes:
        raise ValueError("The EE_v7 export expects CAD coordinates in millimetres")

    gmsh.initialize(["dental_end_effector_export", "-nopopup"])
    try:
        gmsh.option.setNumber("General.Terminal", 0)
        solids = gmsh.model.occ.importShapes(str(source))
        gmsh.model.occ.synchronize()
        parts = {}
        for dim, tag in solids:
            name = gmsh.model.getEntityName(dim, tag).split("/")[-1]
            if dim != 3 or name in parts:
                raise ValueError("Expected uniquely named assembly solids")
            parts[name] = tag
        if set(parts) != set(PARTS):
            raise ValueError("STEP parts changed; review the URDF before exporting")

        gmsh.option.setNumber("Mesh.MeshSizeMin", 0.5)
        gmsh.option.setNumber("Mesh.MeshSizeMax", 2.0)
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 20)
        gmsh.option.setNumber("Mesh.ElementOrder", 1)
        gmsh.model.mesh.generate(2)
        node_tags, coordinates, _ = gmsh.model.mesh.getNodes()
        order = np.argsort(node_tags)
        node_tags = np.asarray(node_tags)[order]
        coordinates = np.asarray(coordinates).reshape(-1, 3)[order]

        exports = {}
        entries = []
        for name in PARTS:
            tag = parts[name]
            faces = []
            # Gmsh already orients the imported solid's surface triangles.
            for _, surface in gmsh.model.getBoundary([(3, tag)], oriented=False):
                types, _, node_arrays = gmsh.model.mesh.getElements(2, surface)
                for element_type, nodes in zip(types, node_arrays):
                    if element_type != 2:
                        raise ValueError("Expected linear triangular elements")
                    indices = np.searchsorted(node_tags, np.asarray(nodes).reshape(-1, 3))
                    faces.append(coordinates[indices])
            triangles = np.concatenate(faces)
            normals = np.cross(triangles[:, 1] - triangles[:, 0],
                               triangles[:, 2] - triangles[:, 0])
            lengths = np.linalg.norm(normals, axis=1)
            keep = lengths > 1e-12
            triangles = triangles[keep]
            normals = normals[keep] / lengths[keep, None]
            records = np.zeros(len(triangles), dtype=STL_RECORD)
            records["normal"] = normals
            records["vertices"] = triangles

            # Validate the actual float32 export, including face winding.
            vertices = records["vertices"].astype(float)
            if len(vertices) < 4 or not np.isfinite(vertices).all():
                raise ValueError("Invalid tessellated solid: " + name)
            mesh_volume = np.einsum(
                "ij,ij->i", vertices[:, 0], np.cross(vertices[:, 1], vertices[:, 2])
            ).sum() / 6.0
            cad_volume = gmsh.model.occ.getMass(3, tag)
            volume_error = abs(mesh_volume - cad_volume) / cad_volume
            if volume_error > 0.02:
                raise ValueError("Mesh volume/winding differs from STEP: " + name)

            bounds = np.asarray(gmsh.model.getBoundingBox(3, tag))
            centre = (bounds[:3] + bounds[3:]) * 0.0005
            entries.append({
                "name": name,
                "triangles": len(records),
                "cad_bounds_mm": bounds.tolist(),
                "frame_xyz_m": centre.tolist(),
                "cad_volume_mm3": cad_volume,
                "mesh_volume_mm3": mesh_volume,
                "relative_volume_error": volume_error,
            })
            header = b"EE_v7 locked assembly; CAD coordinates in millimetres".ljust(80, b" ")
            exports[name] = header + struct.pack("<I", len(records)) + records.tobytes()

        # Write only after every solid has passed validation.
        output.mkdir(parents=True, exist_ok=True)
        for name, data in exports.items():
            (output / (name + ".stl")).write_bytes(data)
        manifest = {
            "source_filename": source.name,
            "source_sha256": hashlib.sha256(source_bytes).hexdigest(),
            "cad_units": "millimetres",
            "gmsh_version": gmsh.__version__,
            "mesh_size_min_mm": 0.5,
            "mesh_size_max_mm": 2.0,
            "curvature_points_per_2pi": 20,
            "frame_definition": "CAD bounding-box centres; axes parallel to CAD origin",
            "parts": entries,
        }
        (output / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
        for entry in entries:
            print(f"{entry['name']}: {entry['triangles']} triangles, "
                  f"volume error {entry['relative_volume_error']:.4%}")
    finally:
        gmsh.finalize()


if __name__ == "__main__":
    root = Path(__file__).resolve().parents[2]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=root / "docs/End_effector_CAD_model.step")
    parser.add_argument("--output", type=Path,
                        default=root / "src/dental_description/meshes/end_effector_v7")
    args = parser.parse_args()
    export(args.source, args.output)
