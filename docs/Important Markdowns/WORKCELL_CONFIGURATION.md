# Simulation workcell and locked end-effector model

`src/dental_description/config/workcell.sim.yaml` remains a provisional,
uncalibrated `base_link` configuration. The workcell node supports only this
simulation profile. The UR5e driver, MoveIt, workcell node and supervisor still
have separate startup responsibilities.

## Safety boundaries

The rear and right boundaries use thin collision boxes, following the approach
in *MoveIt! Tips and Tricks*. Their coordinates come from the existing
simulation tabletop, rather than the guide's UR10e example. The user selected
the guide's provisional axis convention: rear is -Y and right is -X in
`base_link`. These labels/axes are not measurements of the physical lab cell.

| Object ID | Enabled | Dimensions XYZ (m) | Centre XYZ in base_link (m) |
| --- | --- | --- | --- |
| `tabletop` | yes | 1.20, 0.80, 0.06 | 0.40, 0.00, -0.08 |
| `rear_safety_plane` | yes | 1.24, 0.04, 1.60 | 0.38, -0.42, 0.69 |
| `right_safety_plane` | yes | 0.04, 0.84, 1.60 | -0.22, -0.02, 0.69 |
| `ceiling` | no | 1.24, 0.84, 0.04 | 0.38, -0.02, 1.51 |

The tabletop spans X=[-0.20, 1.00], Y=[-0.40, 0.40], Z=[-0.11, -0.05].
The walls' inner faces meet its negative X/Y edges, with wall thickness outside
the table area. The walls extend up to Z=1.49 m. The optional ceiling's lower
face is at that height. The course's three required planes are table, rear and
right; the ceiling is an extra configurable object.

Each object has an independent `enabled` flag, pose and dimensions. Keep its ID
in `object_ids` when disabling it: the node removes disabled registered objects
from an existing scene. It cannot remove an old ID that has been dropped from
the registry. Configuration is read at startup; restart the workcell node after
changing YAML. Avoid running two workcell publishers concurrently.

These finite boxes model obstacles for MoveIt collision checking. Their extent,
start-state clearance and trajectory behaviour still require fake validation.
Node startup checks IDs/presence, rather than comparing returned geometry.

## Jaw v8

The `jaw_model` object now uses the packaged `meshes/Jaw_model_v8.stl`, copied
unchanged from `docs/Jaw_model_v8.stl`. Its CAD coordinates are millimetres and
the configured scale remains 0.001. Its bounds are approximately
188 x 231.703 x 26 mm; the local bottom is Z=0.

The object ID, `dental_model` TF, pose and orientation are preserved. The model
therefore rests on the existing simulated tabletop at Z=-0.05 m. The previous
`meshes/Jaw_model.stl` remains available for historical comparison. Existing
target coordinates must be rechecked against the larger model.

## End-effector CAD recovery

The two renamed files in `docs/` contained only CRLF when inspected. Their full
contents were recovered from commit `c92ffba` and written under the intended
current filenames using normal file copies. Git history, index and refs were
not modified:

| Current file | Original path in c92ffba | Bytes |
| --- | --- | ---: |
| `docs/End_effector_CAD_model.step` | `docs/EE_v7_assembly_LOCK_with_tool.step` | 4,304,024 |
| `docs/end_effector_parts_for_printing.stl` | `docs/HUB_1_EndEffector_parts.stl` | 3,144,484 |

The STEP is the EE_v7 assembly in its locked pose, with 12 named solids:
lid, frame, cup, face_plate, servo, cable_px, cable_nx, horn, coupler, shim, key
and tool. The printing STL is not used as an assembled collision model.

## End-effector URDF and frames

`urdf/dental_end_effector.urdf.xacro` provides a rigid assembly macro. Its root
`dental_ee_cad_origin` contains visual and collision geometry for all 12 solids.
The solids stay in their original assembled CAD coordinates, scaled from mm
to m. They belong to one rigid collision link; touching internal components
do not become separate self-collision pairs.

Twelve fixed children, named `dental_ee_<part>_cad_frame`, mark each solid's CAD
bounding-box centre. Their axes are parallel to the CAD origin. These are
geometry reference frames, not measured servo axes, a flange mounting frame,
or a brush TCP. Servo motion, inertia and contact dynamics are not modelled.

Build and display the standalone preview from a ROS-configured terminal:

```bash
colcon build --symlink-install --packages-select dental_description
source install/local_setup.bash
ros2 launch dental_description end_effector_preview.launch.py
```

This launch starts a namespaced robot-state publisher and optional RViz. It
starts no UR driver, controller, MoveIt server or motion action client. To omit
RViz, pass `launch_rviz:=false`. The fixed frame is `dental_ee_cad_origin` and the
description topic is `/dental_ee_preview/robot_description`. Toggle RobotModel's
collision display to inspect the collision meshes.

For later UR5e integration, `mounted_dental_end_effector` requires explicit
`parent`, `prefix`, `mount_xyz` and `mount_rpy` arguments. Use the installed UR
description's `flange` attachment frame and a verified flange-to-CAD transform.
Add a separately verified TCP transform before making it a motion target.
The current fake/real launches and `tool0` target remain unchanged. Adding the
model to the complete robot description, consistently across state publishing
and MoveIt, is a separate integration step. An end effector must move with the
robot; it is not added as a stationary workcell obstacle.

## Re-exporting the assembly

The runtime uses packaged STL files and requires no CAD conversion library.
The optional export tool `scripts/cad/export_end_effector_meshes.py` uses Gmsh
4.14.1 and NumPy. Run it only in an environment containing those export tools:

```bash
python3 scripts/cad/export_end_effector_meshes.py
```

It preserves millimetre CAD coordinates, checks the expected solid names, and
compares each exported mesh's signed volume with its STEP solid before writing.
`meshes/end_effector_v7/manifest.json` records source SHA256, tessellation
settings, bounds, frame centres and volume errors. If the STEP changes, review
the URDF frame origins as well as re-exporting meshes.

## Verification and remaining fake checks

Static checks validate YAML arrays/quaternions, mesh contents/scale, table-edge
alignment, preserved TF names, Xacro expansion, the URDF tree and mesh resources.
These checks do not establish a collision-free robot start state or successful
MoveIt trajectories.

Verified on 14 November 2026:

- `dental_description` builds and installs successfully with colcon.
- The native ROS YAML parser accepts the configuration.
- Xacro expansion and `check_urdf` pass for the installed standalone model;
  it has 13 links and 12 fixed joints, with all 12 visual/collision resources
  present in the installed package.
- All 12 exported meshes load with Assimp. The maximum signed-volume error
  against the STEP solids is approximately 0.445%; the source hash matches.
- The mounting macro preserves an explicit non-zero transform and rejects a
  missing mounting transform. The installed preview launch's `--show-args`
  check passes without starting nodes.

No ROS nodes, RViz GUI, robot controllers or motion goals were started during
these checks. Fake MoveIt validation is still pending.

Before accepting the new workcell in fake mode:

1. Use one fake driver/MoveIt pair and one workcell node with this YAML.
2. Inspect `/get_planning_scene`: five enabled IDs should exist; `ceiling`
   should be absent. Compare primitive dimensions, frames, poses and jaw mesh.
3. Inspect the full robot start state for collision against both walls and jaw v8.
4. Recheck representative plan-only goals and a deliberately obstructed target.
5. Preserve the known Cartesian failure as a baseline; geometry changes can
   change planning outcomes, and must not be used to conceal a motion failure.
6. Verify disabling/re-enabling a boundary across workcell-node restarts while
   MoveIt stays running, so stale-object removal is exercised.

Physical measurements, mounting/TCP calibration, complete robot integration and
supervised hardware validation remain outstanding.
