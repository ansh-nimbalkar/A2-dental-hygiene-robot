# Integrated UR5e workflow

Supervisor-mediated planning with the attached locked end effector and workcell
has been verified in simulation and on the lab UR5e. The subsequent optional
perception cycle and optional contact strokes are described in [the perception guide](PERCEPTION_HANDOFF.md).
Physical brushing and tool actuation remain outside this increment.

## Maintained launch files

All supported launch files live in `src/dental_bringup/launch/`:

| File | Purpose |
| --- | --- |
| `fake_workflow.launch.py` | Public entry point for mock hardware |
| `simulation.launch.py` | Full fake workflow plus a synthetic wrist RGB-D stream |
| `real_workflow.launch.py` | Public entry point for the physical UR5e |
| `cameras.launch.py` | Live wrist RealSense with aligned depth |
| `calibrate_robot.launch.py` | Read this arm's factory kinematics to a new YAML |
| `perception.launch.py` | Perception/target manager using an existing workcell and cameras |
| `workflow.launch.py` | Shared model generation, driver, supervisor and workcell startup |
| `moveit.launch.py` | Shared MoveIt, RViz and motion-node configuration |

The workflow renders one UR5e/end-effector model into a temporary directory.
The driver/state publisher, MoveIt and motion node read the same file and receive
identical robot descriptions. The temporary model is removed on shutdown. If
the workcell process exits, the workflow shuts down. Configuration loads once
at startup; restart after changing geometry. Run only one workflow per domain.

The retired `scripts/launch` files and generic `nodes.launch.py` are removed.
Servo, warehouse-database configuration and historical pose-goal comparison
code are not part of this pose workflow. The CAD mesh exporter remains useful
for maintaining collision geometry; it is not a preview/test launcher.

## Build and fake workflow

```bash
source scripts/source_ros.sh --underlays-only
colcon build --symlink-install --packages-up-to dental_bringup
source install/local_setup.bash
ros2 launch dental_bringup fake_workflow.launch.py
```

The default `tool0 -> CAD` is now `(0,0,0.0498)` m, Rx=pi. This combines the
5 mm camera plate, the supplied 35 mm receiver-to-male datum measurement and
the male dovetail's CAD top at Z=9.8 mm. The previous 28 mm provisional value
is superseded. See `dental_description/config/tool_geometry.yaml` for the
derivation and overrides. The body extends along tool0 +Z. The new brush tip is
CAD `(-9.85,0,-181)` mm, using the authorised but unmeasured 20 mm extension;
its composed tool0 position is `(-9.85,0,230.8)` mm. Measure this before real
near-tooth execution. Camera and receiver collision meshes remain incomplete.

The default is localhost ROS domain 87. Set `ros_domain_id` to another unused
domain when necessary. In every client terminal:

```bash
source scripts/source_ros.sh
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
```

RViz includes selected dental TF axes and both perception Image panels. Its fixed frame is `base_link`,
planning-scene topic `/monitored_planning_scene`, and Scene Geometry enabled.
Wait for `Workcell synchronised: 6 enabled, 0 disabled, frame=base_link`.
A frame-navigation check places **tool0** 500 mm above a crown, pointing +Z
towards it; this is not a contact/cleaning pose:

```bash
ros2 action send_goal /dental/supervisor/move_to_pose dental_interfaces/action/MoveToPose \
  "{target_pose: {header: {frame_id: tooth_05}, pose: {position: {x: 0.0, y: 0.0, z: 0.5}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}}, execute: false}" \
  --feedback
ros2 run tf2_ros tf2_echo base_link tooth_05
```

Execution defaults to false at the supervisor, motion node **and MoveIt**, so
RViz's execute action is disabled too. `allow_fake_execution:=true` enables
execution on verified `mock_components/GenericSystem` hardware through
`joint_trajectory_controller`. Plan-only requests do not update current joints.

## Physical UR5e entry point

The real workflow requires the actual robot IP, calibration extracted from
that robot and a separate measured
workcell file. The existing `calibration/ur5e_kinematics.yaml` contains a UR
calibration hash; its match to the connected arm must be confirmed in the lab.
The mounting default is derived above; no measured real workcell is supplied.

The following placeholders must be replaced with measured values and paths;
the command is for onsite use, not an automated test:

```bash
ros2 launch dental_bringup real_workflow.launch.py \
  robot_ip:=ROBOT_IPV4 \
  kinematics_params_file:=/absolute/path/to/matching_ur5e_kinematics.yaml \
  workcell_config:=/absolute/path/to/measured_workcell.yaml \
  allow_real_execution:=false
```

The real workcell uses the same `dental_workcell.ros__parameters` schema as the
simulation YAML, but must have `profile: real`, `calibrated: true`,
`reference_frame: base_link`, measured object placements and enabled table,
jaw, rack, rear and right boundaries. Merely changing the profile labels does
not calibrate the geometry. Both the launcher and C++ loader reject profile/mode
mismatches by default.

For operator-supervised commissioning with the explicitly accepted provisional
placements, `allow_provisional_workcell:=true` permits `workcell.sim.yaml` on the
real arm. Its `profile: simulation` and `calibrated: false` remain unchanged, and
the loader logs the uncalibrated state. Real hardware/controller checks, execution
permissions and any explicitly configured commissioning cap remain active. This opt-in supports
small clear-space motion tests; it does not establish physical tooth/contact
coordinates or accurate fixture collision geometry.

The real model selects `ur_robot_driver/URPositionHardwareInterface`, includes
the calibration hash, external-control script and RTDE recipes, and selects
only `scaled_joint_trajectory_controller` in MoveIt. Dashboard autostart,
headless mode and tool communication are disabled. With the default execution
flag, MoveIt execution is disabled and the real motion controller stays inactive.
After onsite model/scene checks, relaunching with `allow_real_execution:=true`
enables the application/MoveIt gates and activates the scaled controller.
The pendant must have the External Control program configured and running.

The scaled controller follows the pendant's speed scaling. MoveIt's execution
**duration** monitoring is disabled for that controller as recommended by the
[UR MoveIt configuration documentation](https://docs.universal-robots.com/Universal_Robots_ROS2_Documentation/doc/ur_robot_driver/ur_moveit_config/doc/index.html).
See also the [driver startup instructions](https://docs.universal-robots.com/Universal_Robots_ROS2_Documentation/doc/ur_robot_driver/ur_robot_driver/doc/usage/startup.html)
for calibration and controller checks.

Offline configuration and mock tests cannot establish successful physical
execution. The adapter collision geometry, actual mounting/TCP calibration and
supervised attached-arm execution still require lab validation.

## Simulation geometry and tooth frames

`src/dental_description/config/workcell.sim.yaml` is explicitly uncalibrated.
The tabletop top is `base_link` Z=0; its 60 mm thickness puts its centre at
Z=-0.03 m. Jaw and rack bottoms both sit at Z=0. Rear=-Y and right=-X follow the
provisional convention selected from *MoveIt! Tips and Tricks*.

| Object | Dimensions XYZ (m) | Centre XYZ (m) |
| --- | --- | --- |
| tabletop | 1.60, 1.40, 0.06 | 0.60, 0.30, -0.03 |
| rear_safety_plane | 1.64, 0.04, 1.60 | 0.58, -0.42, 0.74 |
| right_safety_plane | 0.04, 1.44, 1.60 | -0.22, 0.28, 0.74 |
| ceiling | 3.00, 3.00, 0.04 | 0.60, 0.30, 0.92 |

The tabletop spans X=[-0.20,1.40], Y=[-0.40,1.00], Z=[-0.06,0.00]. Its provisional
coverage was expanded to contain the live overview camera footprint captured on
2026-11-24: X approximately [0.232,0.833], Y [-0.355,0.646] m. These are coverage
extents, not a new measurement of the physical table. The negative table edges
and wall collision faces remain at X=-0.20 and Y=-0.40; walls extend parallel to
those faces to cover the larger worktop. Jaw bounds use this same table geometry.
Wall inner faces meet its negative edges and extend to Z=1.54 m. The translucent
virtual ceiling has its lower face 0.90 m above the tabletop. Objects have stable
IDs, independent enable flags and configurable poses/dimensions. Keep disabled
IDs in `object_ids` so the loader can remove stale objects. Unmanaged objects
are preserved. Get/ApplyPlanningScene replies have bounded waits and retries.

The jaw uses v12 STL, scaled from millimetres by 0.001. Bounds are
188 x 187.2 x 26 mm, with local bottom Z=0. `dental_model` is placed at
(0.55,0,0) m; the rack at (0.35,-0.23,0) m. The STEP is one fused solid with
ten modeled teeth, each with a 6 x 6 mm planar crown at local Z=26 mm.

`tooth_01` through `tooth_10` are children of `dental_model`, at crown centres.
+Z points outward; +X follows the CAD face tangent. IDs run from negative to
positive CAD X and are not anatomical/FDI numbers. These are CAD landmarks,
not calibrated brush contact poses. Positions below are local to the jaw:

The default detector fits keyed coloured edges directly in the CAD frame. The jaw
and rack share the measured mousepad top when a fixture mat is configured.
The nine frames `gap_01_02` through `gap_09_10` give adjacent crown-centre
midpoints with +X along the chord towards the higher tooth ID and +Z out of the
plate. They are references at crown height. A probe depth requires a separate
surface measurement. See [jaw tape and support setup](../tool_return.md#coloured-edge-localisation-default).

The optional `jaw_localization:=aruco` applies `jaw_yaw_offset_rad` between the nominal marker layout
and this CAD frame. The confirmed physical front pair is IDs 1/3, so the current
default perception configuration records a pi offset; the nominal front pair is 0/2.
See [the top-view layout diagram](../marker_jaw_layout.svg). The corrected jaw
root drives both mesh placement and tooth TFs; camera extrinsics stay unchanged.
With the closed arch facing up in that top view, IDs 1/3 are top-left/top-right
and IDs 0/2 are bottom-left/bottom-right. All printed ID tabs face the closed
arch; marker yaws are all pi in the nominal layout frame (upright in CAD).
The encoded faces are 3 mm above the tabletop on black mounting disks, so their
layout Z coordinates are 0.003 m. The jaw CAD bottom remains on the table itself.
The wrist optical pose is transformed at the RGB image timestamp. Registered
marker depth independently checks the configured table surface.

For live tracking the perception node intersects undistorted marker rays with
the configured tabletop and fits only X/Y/yaw. Jaw bottom Z and roll/pitch stay
on that plane; free 3D PnP is not used for the live tabletop fixture. Integrated
bringup derives `table_height_m` from the configured support box; separate perception startup
defaults to the agreed base_link Z=0 tabletop. The workcell also enforces the
oriented v12 footprint inside the table and any explicitly configured jaw bounds.

Localisation starts unstable. Three consistent observations from the latest five,
spanning at least 0.8 seconds and agreeing with the newest pose, are required
before a scene update. The accepted pose is held within
a 2 mm / 0.01 rad deadband, so small detector noise does not rewrite MoveIt or TF.
Mesh and TF change together only after ApplyPlanningScene succeeds. Rejected or
stale tracking freezes geometry and invalidates stability, including when unlocked.
The wrist localisation overlay redraws the current frame, shows accepted scene axes while
stable, and otherwise labels rejection/reacquisition. Old blemish markers clear
when stability is lost.

All four markers move rigidly with the jaw. In live localisation mode, moving
it invalidates the current tracking until the replacement pose settles. The
supervisor enables this mode at overview, acquires all four markers and holds
the accepted scene during rack pickup. With colour localisation it reacquires a
new settled pose at the close inspection view, requires inspection-ready depth
quality and locks that refined pose before tooth inspection/treatment. While locked, localisation is
paused and the saved mesh/TF pose stays fixed without any marker-visibility timer
or heartbeat requirement. Marker observations do not alter or cancel a cycle.
The jaw is assumed fixed during that cycle; physical changes are incorporated
when live localisation resumes afterward. Each inspection still needs fresh
registered RGB-D, independently of landmark visibility. The jaw unlocks only after
a terminal motion result. An unconfirmed stop leaves it locked and blocks new cycles.
The existing lock_jaw service and jaw_locked topic expose these modes for idle
localisation demonstrations; see the perception runbook.

| Frame | CAD X (mm) | CAD Y (mm) | CAD Z (mm) | Yaw (degrees) |
| --- | ---: | ---: | ---: | ---: |
| `tooth_01` | -57.5718 | -12.6233 | 26.0 | 50.8625 |
| `tooth_02` | -47.6470 | -1.8653 | 26.0 | 43.3072 |
| `tooth_03` | -35.9300 | 7.3446 | 26.0 | 32.4153 |
| `tooth_04` | -22.2168 | 13.8526 | 26.0 | 17.9504 |
| `tooth_05` | -7.3308 | 16.6422 | 26.0 | 3.9287 |
| `tooth_06` | 7.3308 | 16.6422 | 26.0 | -3.9287 |
| `tooth_07` | 22.2168 | 13.8526 | 26.0 | -17.9504 |
| `tooth_08` | 35.9300 | 7.3446 | 26.0 | -32.4153 |
| `tooth_09` | 47.6470 | -1.8653 | 26.0 | -43.3072 |
| `tooth_10` | 57.5718 | -12.6233 | 26.0 | -50.8625 |

Optional per-object `frame_ids` / `frames` YAML entries are relative to its
`tf_frame`, independently of mesh scale. Duplicate/root-cycle/invalid poses
fail before scene changes. Enabled frames publish at 10 Hz after scene
verification; disabling the jaw stops its landmark publication. The workcell includes the jaw, rack, ten tooth frames and nine gap frames.

## End-effector geometry maintenance

`urdf/ur5e_dental.urdf.xacro` composes the UR5e and the locked EE_v7 assembly.
The assembly has twelve named visual/collision solids in one rigid collision
link. Fixed part-centre frames are CAD references, not servo axes or measured
TCPs. The STEP source and export settings are recorded in
`meshes/end_effector_v7/manifest.json`.

To regenerate packaged meshes after a reviewed CAD change, use an environment
with Gmsh 4.14.1 and NumPy and run:

```bash
python3 scripts/cad/export_end_effector_meshes.py
```

The runtime does not require those export tools. Recheck part frames, mount
transform and collision geometry when CAD changes. The printing STL is not
an assembled collision model; no preview launch/RViz files are maintained.

## Planning and execution behaviour

Both modes use RRTConnect and a collision-free IK joint goal seeded from the
same current-state snapshot used for planning. The IK search samples
nearby and alternative elbow/wrist seeds. Each revolute goal uses its nearest equivalent winding
within the physical model bounds. IK candidates are scored by raw joint travel
with twice the weight on wrist travel. Up to three nearby endpoints are retained.
A straight joint interpolation is checked every 0.002 rad against the full live
scene, including the attached tool; IPTP preserves its checked positions during
retiming. If direct paths are blocked, bounded OMPL alternatives are compared,
including a cheaper detour to a nearer endpoint. RViz shows the selected plan.
This does not guarantee a globally shortest path or straight TCP motion.
Returned trajectories and their guards are never wrapped. The default
`max_joint_excursion_rad:=3.141592653589793` bounds each joint to +/-180 degrees
from the request's starting position, during OMPL planning and at final checking
in both fake and real modes. Equivalent IK answers are normalised before this
test. OMPL joint intervals are further restricted to the start/goal range plus
`joint_path_margin_rad=0.261799...` (15 degrees). Complete transits are rejected
if any joint travels more than 180 degrees in total, or exceeds its raw endpoint
distance by `max_joint_detour_rad=0.523599...` (30 degrees). These checks apply to
ordinary, Cartesian and rack moves. Intentional repeated brushing is separate.

Rack surveys propose the current camera heading; jaw inspection aligns the jaw's
long axis with the wide image dimension. Both use `planning_mode=view`: the motion
node compares IK endpoints for both equivalent 180-degree image headings by raw
joint travel before selecting a collision-checked path. The optical centre and
viewing normal are identical; the calibrated off-axis camera requires a different
tool0 position for each heading. After execution, the supervisor saves the actual
inspection pose for repeat visits. Mechanical insertion still uses the fixed rack
CAD axes for pickup and return, and overview keeps its taught orientation.
The 0.90 m ceiling leaves room for wrist bodies above
the captured 0.572 m camera position. The previous 0.69 m overview required
this ceiling height to clear its wrist geometry. A real
start in ceiling collision requires manual recovery to a valid posture, not
disabling the collision guard. Fake startup faces the camera towards the table;
real hardware always uses its actual joints.

Execution preflight checks permission, active hardware plugin, active expected
controller and all five required scene object IDs in both modes, using bounded
service waits. Fake transits default to 30% velocity/20% acceleration scaling;
real transits use 15%/10%. The optional `max_real_joint_excursion_rad` commissioning cap defaults
to 0 (disabled); a positive value in (0,pi] enables it. Physical joint bounds,
collision checks and rejection of raw full-turn trajectories remain active.
Already-reached single-point plans are accepted only when they match the robot
start state; execution then completes without dispatching a controller trajectory.
That guard applies to supervisor/motion requests, including plan-only requests;
RViz goals go directly to MoveIt and do not pass through the dental supervisor's
guard. Cartesian planning remains a separate mode with collision checking,
2 mm interpolation, full-path acceptance and 3% timing scales.

## Verification and remaining work

The cleanup milestone passed these checks (15 November 2026):

- Build of description, workcell, motion, supervisor and bringup packages.
- Full fake workflow: identical attached robot descriptions, active mock
  hardware/controller, five correct scene objects, twelve workcell TFs and a
  collision-free initial state. All ten 500 mm tooth hover goals planned through
  the supervisor; all 716 returned waypoints were independently collision-checked.
  FK endpoint errors were below 0.080 mm and 0.000207 rad. Invalid targets/modes,
  unreachable poses and disabled execution were rejected; recovery succeeded.
- The default MoveIt execute action was blocked as well as the supervisor gate.
  With mock execution enabled, two small supervised movements completed and
  joint-state movement was observed. Removing a required boundary blocked
  execution; restoring it allowed execution again.
- A real-mode motion node on the verified mock stack rejected an excessive
  joint excursion and refused execution because the hardware plugin was mock.
- Offline expansion checked fake/real configurations with execution both off
  and on, controller selection, identical models, real calibration hash and
  driver resource paths. Invalid mounts, absent calibration and use of the
  simulation workcell in real mode failed before nodes started.
- The C++ real-profile loader applied a synthetic real profile to a mock scene
  service, published twelve frames, and rejected mismatched mode, uncalibrated
  real data and a disabled required boundary. This validates profile handling,
  not physical calibration.

Temporary test scripts/results remain outside the repository under
`/tmp/dental-milestone/`. Earlier CAD checks matched every tooth frame to its
actual 6 x 6 mm crown face in the runtime STL. The user subsequently verified
the baseline attached model and planning pipeline on the lab UR5e. The new
mount/brush/perception increment needs its own lab verification.

Known limits remain: a 350 mm hover with the historical quaternion produced
awkward IK branches/OMPL failures, while 500 mm hover goals validate frame
navigation only. Earlier Cartesian paths completed only 14.222% or 0% and were
correctly rejected. Neither issue is resolved by the successful OMPL hover
checks. The new cycle uses per-goal Cartesian descent/retract and reports a
failure unless the complete segment plans. The wrist assembly now includes the
course `cam_mount.step` exported in millimetres, a box enclosing the official D435
visual mesh in the calibrated camera_link, and one conservative 86 x 86 x 35 mm
receiver-stack envelope. The confirmed 35 mm includes the female adapter; there
is no additional adapter part or mounting offset. These shapes are configured in
`wrist_assembly.yaml`; existing lab camera/TCP transforms remain unchanged.
Only fixed mating pairs are allowed to overlap: plate/wrist_3, plate/camera,
plate/receiver and receiver/EE. Checks against other arm links and the workcell
remain active. The official D435 frame has an offset body, so centring a 90 mm
box on camera_link would miss part of the actual case. Export bounds and hashes
are in `meshes/wrist_camera/manifest.json`; loose cables are not modelled.
Physical assembly clearance, perception accuracy, tool actuation and brushing
still need lab verification. Do not weaken the real raw-joint excursion
guard to force an inspection transit; begin from a commissioned nearby pose.
