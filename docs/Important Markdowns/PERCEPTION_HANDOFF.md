> Current localisation: `colour_edges` is the default for jaw and rack. Square-pad
> pose methods have been removed. Follow the [current edge placement and validation
> guide](../tool_return.md#coloured-edge-localisation-default). Camera intrinsics and
> camera-to-tool TF are unchanged. ArUco remains a separate verification option.

# Wrist RealSense: simulation and UR5e testing protocol

The current default is keyed jaw edges. The printed-card calibration below applies to
`jaw_localization:=aruco`. Follow the [jaw tape placement and commissioning guide](../tool_return.md#coloured-edge-localisation-default)
for the new fixture and its independent layout verification.


All launch entry points are in dental_bringup. The wrist RealSense supplies both
edge localisation and registered RGB-D inspection; no overhead camera is used.
Its mount is fixed to tool0, and the robot TF at image acquisition time supplies
its changing pose in base_link.

The default protocol covers inspection and non-contact visits. Optional contact
strokes are described below; physical cleaning efficacy has not been verified.
Actual camera/TCP/workcell alignment must be checked at the bench.
The repository's brush, marker-layout and workcell verification flags are false;
a default real autonomous request is therefore deliberately rejected.

## 1. Build before the lab

```bash
cd ~/Desktop/4231/A2-dental-hygiene-robot
source scripts/source_ros.sh --underlays-only
colcon build --symlink-install --packages-up-to dental_bringup --parallel-workers 2
source scripts/source_ros.sh

colcon test --packages-select dental_perception --event-handlers console_direct+
colcon test-result --test-result-base build/dental_perception --verbose
```

For the full simulation:

```bash
ros2 launch dental_bringup simulation.launch.py allow_fake_execution:=true
```

In another sourced repository terminal:

```bash
export ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=1
ros2 action send_goal /dental/supervisor/run_cycle \
  dental_interfaces/action/RunCycle '{region_id: "", execute: true}' --feedback
```

Wait for Motion node ready and Workcell synchronised before sending a goal.
Persistent ink yields three visits and an unresolved tooth_05 result; this is
expected because no ink is physically removed. scenario:=clean gives success
without visits. Close simulation before using the regression's domain 96:

```bash
/usr/bin/python3 scripts/tests/perception_workflow.py
/usr/bin/python3 scripts/tests/perception_workflow.py --moveit --rviz
/usr/bin/python3 scripts/tests/perception_workflow.py --moveit --execution-disabled
```

Synthetic images use compact, reliable RGB-D transport with scaled intrinsics
preserving the optical field of view. Live camera resolution and sensor-data
QoS are unchanged.

## Optional contact-stroke simulation and commissioning

Rebuild all packages through dental_bringup after this increment: TreatTarget's
interface now includes execute/planned/executed/contact_started fields. Restart
existing nodes after rebuilding.

```bash
ros2 launch dental_bringup simulation.launch.py \
  allow_fake_execution:=true treatment_mode:=brush
```

Send the same RunCycle goal on domain 96 shown above. After NONCONTACT, expect
BRUSHING_tooth_05, then retraction and reinspection. The bristle tip reaches the
RGB-D measured surface plane and translates along the tooth tangent, initially
+/-2 mm, for ten back-and-forth cycles with a 30 mm/s stroke cap. Stroke
timing uses 20% joint velocity and 30% acceleration scaling before applying
the TCP speed cap; reversals still stop completely. Contact
approach and withdrawal keep a 3 mm/s cap. Each straight leg is timed separately
with zero boundary velocity/acceleration at reversals. Stroke endpoints
are clipped to the crown interior. There is zero intentional compression and no
rotation during contact. The complete contact/stroke/retract trajectory is
planned before dispatch. Only the separate bristle link may contact jaw_model
in a local planning snapshot; rigid assembly, robot and other workcell collisions
remain checked. The live scene's allowed-collision matrix is unchanged.
RViz's cyan Brush contact path display and normal trajectory preview show the
planned pass; the cyan line clears when live localisation resumes. RunCycle
execute=false retains the existing partial overview/approach dry-run semantics;
it does not certify an entire hypothetical contact cycle. TreatTarget with
execute=false plans the complete stroke from the current aligned hover.
Default synthetic ink persists, so three visits end unresolved;
simulation does not model bristle deformation, contact forces or ink removal.

After closing simulation, the fake-hardware regression also injects a virtual
wrench overload (its 2 N threshold is a test fixture only):

```bash
/usr/bin/python3 scripts/tests/perception_workflow.py --moveit --brushing --rviz
```

For a complete non-contact rehearsal, use treatment_mode:=brush_rehearsal in
simulation.launch.py or real_workflow.launch.py. It runs the stroke pattern with
the existing dental_brush_tip TCP 10 mm above the measured surface; the transform
is unchanged. RViz labels the cyan path REHEARSAL +10 mm and the supervisor
reports REHEARSING_tooth_XX. Bristle/jaw collisions remain checked in rehearsal.
A tested force cutoff/contact permission is only needed for actual contact mode.
The TreatTarget goal now has an immutable noncontact_rehearsal flag (default false);
rebuild/restart consumers after changing the interface. Its legacy contact_started
result is a trajectory-dispatch recovery flag, including for rehearsal, rather
than proof of physical contact.

Transit joint velocity/acceleration fractions now default to 0.30/0.20 on fake
hardware and 0.15/0.10 on real hardware. velocity_scaling/acceleration_scaling
launch arguments override these. Updating the corresponding /motion parameters
between requests affects subsequent transit plans. Pendant speed scaling also
slows real execution. Tooth-adjacent Cartesian transits keep their existing low
limits. These settings do not change inspection settling or depth consistency.

The rehearsal regression uses fake hardware exclusively:

```bash
/usr/bin/python3 scripts/tests/perception_workflow.py --moveit --rehearsal --rviz
```

The recorded-session command below applies only to that same arm, wrist mount
and station. A different robot needs a fresh factory-kinematics file; a changed
station also needs its table/rack/boundary geometry checked. The previous +2 mm
table datum and verification flags are not a calibration for a different setup.
Use the commissioning stages below for a new station.

To test the complete cycle on the existing lab setup with the brush head absent,
stop old launches and use the recorded 23 November geometry/calibration:

```bash
cd ~/Desktop/4231/A2-dental-hygiene-robot
source scripts/source_ros.sh
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
export DENTAL_LAB_DIR="$PWD/calibration/lab_20261123"

ros2 launch dental_bringup real_workflow.launch.py \
  robot_ip:=192.168.0.100 \
  kinematics_params_file:="$DENTAL_LAB_DIR/ur5e_kinematics_new.yaml" \
  workcell_config:="$DENTAL_LAB_DIR/workcell.yaml" \
  tool_geometry_file:="$DENTAL_LAB_DIR/tool_geometry.yaml" \
  perception_config:="$DENTAL_LAB_DIR/perception.yaml" \
  enable_perception:=true launch_cameras:=true \
  publish_pointcloud:=false launch_rviz:=true \
  treatment_mode:=brush_rehearsal \
  allow_real_contact_execution:=false allow_real_execution:=true
```

Require Calibration checked successfully for the connected arm. Load/play the
pendant's External Control program, starting near 20% pendant speed scaling.
In another sourced repository terminal on domain 87:

```bash
ros2 control list_controllers
ros2 topic echo /io_and_status_controller/robot_program_running --once
ros2 param get /supervisor treatment_mode
ros2 param get /motion allow_real_contact_execution

ros2 action send_goal /dental/supervisor/run_cycle \
  dental_interfaces/action/RunCycle '{region_id: "", execute: true}' --feedback
```

Require active scaled_joint_trajectory_controller, program_running=true,
brush_rehearsal mode and contact permission=false. Jaw stability can be false
until overview acquisition. Expect overview, localisation, inspection,
REHEARSING_tooth_XX, retraction and reinspection. Examine ArUco/crown overlays,
red findings, model alignment and the cyan rehearsal path in RViz. Remaining
ink is expected with an absent brush, so three visits may end unresolved.
Do not switch to contact mode until the brush is fitted and the tested force
cutoff is supplied. The rehearsal offset preserves a further 10 mm virtual-tip
clearance even with the assumed bristle geometry displayed.

Real contact is disabled by default. A tested maximum force is still pending.
Keep using the existing non-contact real workflow until that value is supplied.
The new configuration is src/dental_motion/config/brushing.yaml; use a session
copy via brushing_config. To commission real contact later, that copy must hold
the tested positive brushing.maximum_force_n and the actual wrench topic;
treatment_mode=brush and allow_real_contact_execution=true are also required,
in addition to the existing real execution/calibration permissions.
Do not enable those contact permissions without the tested cutoff.

The UR driver publishes tool-frame force on
/force_torque_sensor_broadcaster/ft_data. Before starting a pass, the motion node
captures ten fresh unloaded samples at hover and subtracts that baseline. It
holds orientation constant and monitors the norm of the change in force.
An overload, invalid/changing wrench frame, or a stream older than 250 ms stops
execution via a 50 ms watchdog. This is a software cutoff on position-controlled
motion, not force regulation or a safety-rated force limit; stopping has latency.
Use the correct installed payload/centre of mass and test cutoff behaviour at
the bench. See the [UR controller documentation](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver/blob/main/ur_controllers/doc/index.rst).

The supervisor brushing_timeout_s defaults to 900 seconds so a slow pendant
speed slider can stretch the controller trajectory without triggering the
ordinary transit timeout. This deadline is configurable (30-1800 seconds);
the wrench watchdog remains active throughout contact execution.

A fault after contact-path dispatch keeps the jaw scene locked and blocks new
motion/cycles. Verify the arm has stopped, clear the brush using the pendant's
normal recovery procedure, and restart the workflow. It does not automatically
retract through an unverified contact after a force fault. A planning/baseline
failure before dispatch does not require contact recovery.

Inspection now combines three distinct fresh, registered RGB-D frames only when
the camera is stationary. Median RGB/depth removes isolated outliers, requiring
two agreeing valid depths at each pixel. The existing 4 mm crown consistency
gate remains. A persistent surface offset or shifted crown outline still fails;
this requires correcting registration, localisation or the table datum rather
than hiding it with a larger tolerance. Missing or contradictory depth must not
be interpreted as a clean tooth.

Inspection fits the surface from bright unmarked crown pixels so IR-biased ink
depth does not shift the cleaning target. The required depth coverage applies to
those reference pixels, with the existing six-sample minimum and 4 mm geometric
gate retained. Black cores grow through connected darker-gray stain pixels;
fragmented cores are not silently discarded. Gray regions without reliable
black evidence fail as uncertain rather than reporting a clean tooth.

Keep publish_pointcloud:=false during normal lab operation. Dense textured
point-cloud generation is optional and can add processing load; the localisation
and inspection algorithms consume RGB and aligned depth directly. If it was
enabled, it can be disabled without stopping the driver:

```bash
ros2 param set /camera/camera pointcloud.enable false
```

Do not increase image-age or synchronisation tolerances to hide a delayed camera
pipeline. Perception supplies a separate lightweight depth preview for alignment
without enabling the driver's dense textured cloud.

## 2. Common setup in every lab terminal

```bash
cd ~/Desktop/4231/A2-dental-hygiene-robot
source scripts/source_ros.sh
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
export ROBOT_IP=192.168.0.100
export DENTAL_LAB_DIR="$PWD/calibration/lab_$(TZ=Australia/Sydney date +%Y%m%d)_new_robot"
export UR_CALIB="$DENTAL_LAB_DIR/ur5e_kinematics.yaml"
mkdir -p "$DENTAL_LAB_DIR"
```

Choose a separate directory for each physical arm and station, including when
switching robots on the same day. Extract its factory calibration before the
main launch; do not carry another arm's file or calibrated workcell flags over.
The factory file does not calibrate wrist-camera extrinsics, tool geometry or
table/rack/boundary poses. Reuse the wrist transform only with the same physical
mount and clocking; the RealSense supplies its own camera intrinsics.

Use terminal 1 for the main launch, terminal 2 for actions/checks, and optionally
terminal 3 for continuous topic monitoring/recording. Use one driver and one
RealSense process. The laptop HP Vision camera and LifeCam are unused.

On the bench, secure the jaw and all four markers as one assembly. Fit the
measured camera plate/receiver/end effector and the intended toothbrush. Clear
the robot's planned working area and keep the pendant stop accessible.

## 3. Network, pendant and factory arm calibration

In terminal 1:

```bash
ip -4 route get "$ROBOT_IP"
ping -c 3 "$ROBOT_IP"
```

The route's src address is the PC address to enter in the pendant's External
Control URCap. Use the wired interface facing the robot. Configure External
Control with that PC address and port 50002. The workflow uses headless_mode=false:
load an External Control program and press Play on the pendant after the PC
driver starts. Local pendant control is sufficient; remote/dashboard control is
not needed. Power on/release brakes through the normal lab procedure.
Use the lab installation's appropriate payload/centre-of-mass settings for the
attached assembly; the CAD/URDF does not configure the pendant's payload.

The two retained calibration files describe different arms:
- calibration/lab_20261118/ur5e_kinematics.yaml: calib_10921388720633806739.
- calibration/ur5e_kinematics.yaml: calib_13202339666004192988.

Use the matching file, not a generic UR5e calibration. To extract calibration
from a different/uncertain arm, before starting the driver:

```bash
ros2 launch dental_bringup calibrate_robot.launch.py \
  robot_ip:="$ROBOT_IP" \
  target_filename:="$UR_CALIB"
```

The extractor sends no robot motion and refuses to overwrite a file. If that
output already exists, reuse it only after identifying the arm, or choose a new
filename. Keep the UR_CALIB override in the terminal used for the main launch.

During driver startup require Calibration checked successfully. A checksum
mismatch invalidates the robot model's physical pose accuracy even if RViz looks
reasonable. See the [UR startup guide](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver/blob/main/ur_robot_driver/doc/usage/startup.rst)
and [External Control setup](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver/blob/main/ur_robot_driver/doc/operation_modes.rst).

## 4. Prepare session configuration without changing measurements or verification

This copies the existing defaults only when session files do not already exist:

```bash
/usr/bin/python3 - <<'PY'
import os, shutil, yaml
from pathlib import Path
lab = Path(os.environ["DENTAL_LAB_DIR"])
sources = {
    "workcell.yaml": Path("src/dental_description/config/workcell.sim.yaml"),
    "tool_geometry.yaml": Path("src/dental_description/config/tool_geometry.yaml"),
    "perception.yaml": Path("src/dental_perception/config/perception.yaml"),
}
for name, source in sources.items():
    destination = lab / name
    if not destination.exists():
        shutil.copy2(source, destination)
        if name == "perception.yaml":
            data = yaml.safe_load(destination.read_text())
            data["perception"]["ros__parameters"]["allow_assumed_marker_layout"] = True
            destination.write_text(yaml.safe_dump(data, sort_keys=False))
    print(destination)
PY
```

The provisional copy allows the agreed marker-layout assumptions for sensor-only
inspection; marker_layout_verified remains false and autonomous execution stays
disabled until the station checks are completed.

The default mounting transform remains tool0 -> CAD:
XYZ [0,0,0.0498] m, RPY [pi,0,0]. It combines the 5 mm camera plate, measured
35 mm receiver datum and 9.8 mm CAD offset. The measured 10 mm bristle
extension puts dental_brush_tip at tool0 XYZ [-0.00985,0,0.2208] m.

The table top is base_link Z=0. Rack and safety boundaries still use the agreed
provisional positions. ArUco black encoded squares are 56 mm, not the 83 mm
backings; dictionary DICT_ARUCO_ORIGINAL, IDs 0–3. Physical jaw front is the
curved/closed tooth-arch end nearest the central teeth: IDs 1/3 are on that side.
The default pi jaw offset and recorded print rotations are already configured.
See [marker layout](../marker_jaw_layout.svg).

Viewed from above with the curved/closed end pointing up, place IDs 1/3 at
top-left/top-right and IDs 0/2 at bottom-left/bottom-right. All printed ID tabs
point up towards the curved end. The 2026-11-23 fix sets all marker yaws to pi
in the nominal layout frame; the CAD frame itself retains its pi offset.
Older session copies must use these rotations too; no reprojection/depth limit
was relaxed. The photographed 0/2-front arrangement must be repositioned before
using this configuration.

The black marker mounting disks raise the encoded faces 3 mm above the table;
all four marker Z coordinates therefore use 0.003 m. This elevation belongs to
the marker layout, not to the jaw CAD origin. The initial 2026-11-23 table datum
of +0.004 m passed the first stationary view but failed crown depth after moving
to inspection. Replaying six recorded RGB-D/TF frames from both poses supported
a shared local horizontal approximation of base_link Z=+0.002 m: all ten crown
checks passed in both views, with unchanged 4 mm depth and 4 px/10 px reprojection
limits (RMS about 3.82 px in the first view and 3.12 px at inspection). That day's
session table, nominal jaw and rack use this common datum. The session overview
camera position was [0.54,0.08,0.55] m, shifted towards the configured table
centre [0.40,0.00] while covering the jaw-search area. The current default is
[0.5201,0.1445,0.6900] m, captured from the live camera on 2026-11-24. The table-datum adjustment stays local to
the session. This remains a camera-derived approximation: residual
table-normal differences across wrist poses need physical alignment checks;
do not keep retuning the datum from individual views or loosen depth rejection.

## 5. Start real hardware and cameras with execution disabled

Terminal 1:

```bash
ros2 launch dental_bringup real_workflow.launch.py \
  robot_ip:="$ROBOT_IP" \
  kinematics_params_file:="$UR_CALIB" \
  workcell_config:="$DENTAL_LAB_DIR/workcell.yaml" \
  tool_geometry_file:="$DENTAL_LAB_DIR/tool_geometry.yaml" \
  perception_config:="$DENTAL_LAB_DIR/perception.yaml" \
  allow_provisional_workcell:=true \
  enable_perception:=true launch_cameras:=true \
  publish_pointcloud:=false launch_rviz:=true \
  max_real_joint_excursion_rad:=0.0 \
  allow_real_execution:=false
```

This starts the actual UR driver, not mock hardware, while supervisor, motion
and MoveIt execution permissions remain disabled. Press Play for the pendant's
External Control program after startup. No ROS motion is sent by launching.

Terminal 2:

```bash
ros2 control list_hardware_components
ros2 control list_controllers
ros2 topic echo /joint_states --once
ros2 topic echo /io_and_status_controller/robot_program_running --once
ros2 topic hz /camera/camera/color/image_raw
# Stop hz with Ctrl+C, then:
ros2 topic hz /camera/camera/aligned_depth_to_color/image_raw
ros2 topic echo /camera/camera/color/camera_info --once
ros2 run tf2_ros tf2_echo tool0 camera_color_optical_frame
```

Expect URPositionHardwareInterface active, live joint states, External Control
running=true, and fresh colour/aligned-depth streams. In the execution-disabled
stage the scaled trajectory controller may be inactive. With execution enabled
later it must be active. No mock_components/GenericSystem should be loaded.

Colour and aligned depth must share the colour optical frame and resolution;
CameraInfo must match the colour stream with valid focal lengths. No external
intrinsics file or /dev/video selection is needed. The
[RealSense wrapper](https://github.com/realsenseai/realsense-ros) supplies factory
CameraInfo, aligned depth and camera-internal TFs.

Camera bringup requests 1280x720 at 15 fps for both native depth and RGB, with
`enable_camera_sync:=true`. These profiles were confirmed in the connected D435's
supported-profile descriptors. This improves image sampling over its previous
640x480 colour stream and avoids independent RGB/depth delivery. CameraInfo is
read from the active stream; do not reuse scaled intrinsics by hand. Simulation
keeps its existing compact synthetic streams. Hardware verification requires a
camera/workflow restart: the running driver is not changed by editing launch.
`color_profile` and `depth_profile` can override these requests for other devices.
For the earlier D435 settings use `color_profile:=640x480x30` and
`depth_profile:=848x480x30`; `enable_camera_sync:=false` restores independent
delivery. Higher resolution is not a calibration fix: repeat the crown/depth
alignment check before near-tooth execution.
The marker reprojection gate preserves its original angular tolerance: the
configured 4 px at reference focal length 607.65 px scales by the active
CameraInfo focal length. The overlay shows raw RMS / active limit in pixels.
This compensates resolution/FOV changes, not metric layout or calibration error;
the 4 mm crown-depth and 10 mm marker/table-depth checks are unchanged.

If you want to run perception separately, start the main workflow above with
launch_perception_nodes:=false, then use another terminal:

```bash
ros2 launch dental_bringup perception.launch.py \
  robot_mode:=real perception_config:="$DENTAL_LAB_DIR/perception.yaml"
```

If the configured table top is not Z=0, pass that value as table_height_m to the
standalone perception launch. Integrated bringup derives it from the table box.

For cameras separately, use launch_cameras:=false on the main workflow and:

```bash
ros2 launch dental_bringup cameras.launch.py publish_pointcloud:=false
```

Do not start duplicate camera or perception processes.

## 6. Check RViz and physical agreement before enabling motion

RViz opens with:
- the actual UR5e/end-effector state and MoveIt planned-path display;
- a white jaw, brown translucent table, coloured rack and translucent blue
  collision boundaries (transparency does not disable collision checking);
- Jaw localisation - ArUco and Tooth inspection - blemishes image panels;
- red 3D stain spheres with tooth/confidence labels;
- selected dental/camera/brush/tooth TF axes;
- a Live wrist depth display, enabled by default for alignment checks.

The fixed frame is base_link. Live wrist depth uses
/dental/perception/depth_cloud with Best Effort reliability and RGB8 colouring.
The existing perception node projects full-resolution aligned depth with matching
RGB at 2 Hz, only while a cloud subscriber exists. It does not require the camera
driver's dense pointcloud filter. Invalid ranges are omitted; raw XYZ is retained
so physical alignment offsets remain visible. This restores the detail/colour
needed to compare teeth and ink with the collision mesh. The camera still supplies
RGB-D at 15 Hz for perception. If necessary, set `depth_cloud_stride` to `2` on
`/perception` to reduce only display density; `1` restores full density.
Turn off the display for an uncluttered motion view. If dock panels overlap on a
small screen, drag the two image panels beside the 3D view. No second RViz process
is needed.
The cloud is an alignment visualisation; it does not add live obstacles to an
Octomap. Collision planning uses the configured workcell and attached tool.

If acquisition stops with "No fresh settled jaw accepted by workcell", the
supervisor reports the latest marker count, stable flag, tracking state, observation
ages and perception detail. Four visible markers and observations captured after
the overview move are required; a previously accepted pose alone cannot start a
cycle. Check the localisation overlay and that detail before changing calibration.

Inspection also checks four known flat patches of the v12 main plate, whose top
is CAD Z=5 mm. Cyan rectangles show these patches in the inspection overlay.
At least three need sufficient bright, stable depth; their offsets must agree
within 4 mm and the common normal offset must stay within 10 mm. The current
batch's median offset becomes a depth datum, shown in the overlay. It adjusts
inspection residuals only: camera TF, accepted jaw pose, collision mesh and raw
point cloud do not move. No previous inspection's correction is reused.

Possible stains still need the 4 mm crown-depth check before yielding a 3D target.
For the known flat v12 teeth, their RGB rays intersect the CAD crown planes after
this validation. Targets stay on the verified tooth-frame surface rather than
following millimetre-scale depth fluctuations; measured ink depth must still agree
with the surrounding measured white surface.
Clearly white, unmarked regions use a 6 mm presence check; they produce no contact
point. This remains smaller than the 9 mm CAD crown-to-arch-support step. Missing
base/crown depth, unstable reference patches, background/support depth and uncertain
dark regions fail inspection. This separates visibility checks on clean teeth from
the more precise depth required for a treatment target. The reference does not
establish hand-eye calibration accuracy on a different station; inspect the raw
cloud against the table/jaw before physical contact commissioning.

With robot motion disabled, use freedrive and release it before observing:

1. Check the actual arm posture and attached assembly against RViz.
2. For factory kinematics, compare the pendant Base pose with ROS base -> tool0
   when the pendant's active TCP is zero. base and base_link have different axis
   conventions. A pendant pose with an active brush TCP must instead be compared
   with the corresponding brush frame, not tool0.
3. Confirm the configured bristle tip is at the physical bristle end. The measured
   extension is 10 mm in the default and 2026-11-26 profile. A flange/tool0 pose is
   not the brush-tip pose.
   The URDF now includes the course camera plate, D435 body bounds and a single
   conservative receiver-stack envelope. The calibrated camera frame and TCP are
   unchanged. Compare these shapes with the installed assembly; loose cables
   still need a separate sweep-clearance check.
4. Confirm table height, rack pose/extents and boundary placement agree with the
   station. Correct the session workcell YAML if needed. Grounding the jaw mesh
   to a configured table cannot establish the table's actual location.
5. Position the wrist camera above the jaw so all four cards are visible. Check
   IDs, front orientation, v12 base and each tooth-frame crown centre.
6. Compare the live cloud to the model: table points at its top and tooth points
   at crown surfaces, without a systematic offset. Use a side view/Measure tool.
7. Keep the jaw fixed and repeat from two nearby wrist views. The jaw should stay
   in the same place. A systematic jump with wrist movement indicates camera
   extrinsic, arm calibration, timing or layout error, not a reason to move the
   mesh by hand.
8. While idle, move the whole jaw/marker assembly slightly in the camera view;
   the mesh and tooth frames should settle together at the new pose.

Restart the execution-disabled launch after editing session geometry and repeat
these checks: editing YAML does not reload a running robot model or table/rack.
If brush extension changes, update both extension_m and tip_xyz_m consistently;
changing the envelope length alone does not move the brush-tip frame.

Useful terminal 2 commands (stop each continuous echo with Ctrl+C):

```bash
ros2 run tf2_ros tf2_echo base tool0
ros2 run tf2_ros tf2_echo base dental_brush_tip
ros2 run tf2_ros tf2_echo base_link dental_model
ros2 run tf2_ros tf2_echo dental_model tooth_05
ros2 topic echo /dental/perception/jaw_tracking
ros2 topic echo /dental/workcell/jaw_pose --once
ros2 topic echo /dental/workcell/jaw_stable --once
ros2 topic echo /dental/workcell/jaw_locked --once
```

Expect tooth_05 CAD coordinates [-0.0073308244,0.016642155,0.026] m. The jaw base
must be on the configured tabletop. The localisation HUD shows marker count,
depth support, fit RMS and base-frame coordinates. Require all four IDs to
start a cycle, a stable scene and reproducible alignment. Live tracking uses at
least three markers, three consistent observations over 0.8 s, and a 2 mm /
0.01 rad deadband. Marker/table depth support uses 10 mm; crown depth uses 4 mm.
These rejection tolerances are not physical accuracy guarantees.

Mode controls for idle demonstrations:

```bash
ros2 service call /dental/workcell/lock_jaw std_srvs/srv/SetBool '{data: false}'
# false = live localisation, true = hold the accepted scene pose:
ros2 service call /dental/workcell/lock_jaw std_srvs/srv/SetBool '{data: true}'
# Resume live mode before continuing:
ros2 service call /dental/workcell/lock_jaw std_srvs/srv/SetBool '{data: false}'
```

A held-pose overlay is explicitly labelled. The supervisor handles modes
automatically: overview localises, the whole cycle holds that pose, and live
updates resume at completion. No marker heartbeat or blind-pass timeout is
required during movement. The jaw is assumed fixed for that cycle.

## 7. Verify blemish detection independently

Position the camera approximately 0.35 m above the crowns, looking down, with
all ten teeth visible; release freedrive and let it settle. With live localisation
stable, terminal 2:

```bash
ros2 action send_goal /dental/perception/inspect \
  dental_interfaces/action/InspectTeeth '{region_id: ""}' --feedback

ros2 topic echo /dental/perception/findings --once
```

Check a clean jaw first: success=true, zero findings; gaps and ArUco cards should
not become blemishes. Then add one small black mark to tooth_05 and repeat.
Expect the correct tooth_id, confidence and measured camera-frame 3D point,
a red crosshair/tooth label in the inspection image and a red 3D sphere/label
at that tooth in RViz. Repeat on tooth_01 and tooth_10 to verify assignment.

The inspection panel is the last actual inspection, not a continuous detector.
Its HUD states result/count and capture age at processing time. Green polygons
are crown regions; orange/red failure status explains registration, depth or
illumination problems. Missing depth must fail rather than report a clean jaw.

Executed cycles pause for `inspection_settle_s` (default 1 second, range 0–5)
before every inspection, including after returning from a non-contact pass.
Feedback reports SETTLING_FOR_INSPECTION. Both RGB and aligned-depth acquisition
timestamps must then pass the inspection's freshness boundary. This reduces
motion/settling transients without widening the 4 mm crown check or retrying
until a frame happens to pass. If the failure persists during repeated stationary
inspections, check crown overlays, RGB-D registration and camera/tooth transforms.
A physical brush-tip discrepancy is a separate calibration issue: verify the
tool0-to-bristle-tip translation/orientation, including the measured 10 mm
bristle extension, before continuing near-tooth motion. Do not shift jaw/tooth
frames to compensate for an incorrect TCP.

RGB alone can detect ArUco markers and black blemishes. With known marker size
and intrinsics it can also estimate marker pose; mapping a stain pixel into 3D
without depth would then rely on the registered CAD crown surface. This workflow
retains RGB-D so the measured surface can check that model. A report with all
depth pixels valid but none on the crown indicates a disagreement with the
predicted surface, not a missing-depth condition. Check crown-overlay alignment,
RGB/depth registration, jaw geometry and wrist extrinsics rather than disabling
depth to make that report disappear. `inspection_settle_s` is a supervisor-cycle
pause; standalone InspectTeeth calls do not use it.

## 8. Record bench verification in the session files

After the physical checks above agree, correct any numeric session values and
record verification using this block. It sets metadata, not measured geometry:

```bash
/usr/bin/python3 - <<'PY'
import os
from pathlib import Path
import yaml
lab = Path(os.environ["DENTAL_LAB_DIR"])
updates = {
    "workcell.yaml": lambda d: d["dental_workcell"]["ros__parameters"].update(profile="real", calibrated=True),
    "tool_geometry.yaml": lambda d: d["brush"].update(calibrated=True),
    "perception.yaml": lambda d: d["perception"]["ros__parameters"].update(marker_layout_verified=True),
}
for name, update in updates.items():
    path = lab / name
    data = yaml.safe_load(path.read_text())
    update(data)
    path.write_text(yaml.safe_dump(data, sort_keys=False))
    print("Bench verification recorded:", path)
PY
```

If geometry is still uncertain, keep its flag false and continue the
execution-disabled checks. Simply flipping flags does not improve accuracy.
Session copies preserve repository defaults and keep commissioning observations
separate from simulation assumptions.

## 9. Restart with reviewed real execution enabled

Stop the External Control program on the pendant. Ctrl+C terminal 1 and wait
for the old workflow to exit. Relaunch in that terminal:

```bash
ros2 launch dental_bringup real_workflow.launch.py \
  robot_ip:="$ROBOT_IP" \
  kinematics_params_file:="$UR_CALIB" \
  workcell_config:="$DENTAL_LAB_DIR/workcell.yaml" \
  tool_geometry_file:="$DENTAL_LAB_DIR/tool_geometry.yaml" \
  perception_config:="$DENTAL_LAB_DIR/perception.yaml" \
  allow_provisional_workcell:=false \
  enable_perception:=true launch_cameras:=true \
  publish_pointcloud:=false launch_rviz:=true \
  max_real_joint_excursion_rad:=0.0 \
  allow_real_execution:=true
```

Press Play on External Control again. Begin with the pendant speed slider around
20%, not zero, and a clear starting pose near overview with the brush pointing
down. Verify terminal 2:

```bash
ros2 control list_hardware_components
ros2 control list_controllers
ros2 topic echo /io_and_status_controller/robot_program_running --once
ros2 param get /motion robot_mode
ros2 param get /motion allow_real_execution
ros2 param get /motion max_real_joint_excursion_rad
ros2 param get /supervisor allow_execution_requests
ros2 param get /supervisor brush_tip_calibrated
ros2 param get /supervisor marker_layout_verified
ros2 param get /supervisor workcell_calibrated
```

Expect the real plugin active, scaled_joint_trajectory_controller active, program
running=true, robot_mode=real, the requested limit and every permission/verification
flag true.

The extra commissioning angle cap is disabled by default:
`max_real_joint_excursion_rad:=0.0`. A positive value in (0,pi] enables it when
small initial test movements are desired. The former 0.35-rad default rejected
ordinary jaw-alignment movements and is no longer required. Physical URDF joint
limits, collision checks, complete Cartesian continuation and raw full-turn
rejection remain active. Nearest equivalent in-bounds joint angles are chosen
before planning; completed trajectories are never wrapped to conceal a turn.
IK samples nearby and alternative elbow/wrist branches without the old 1.75-rad
search box. Travel scoring penalises wrist travel twice and arm travel once.
Up to three IK endpoints per requested heading are retained. Straight joint paths
are sampled against the live scene every 0.002 rad; blocked nearer endpoints can
receive two bounded OMPL attempts. Complete trajectory travel determines the
selected plan, shown in RViz with total joint/wrist travel reported in the logs.
This is a preference among sampled candidates, not a proof of a globally shortest
collision-free path. Review the selected path before commissioning execution.
Restart the rebuilt workflow before using 0.0: the old node rejected that value.

Overview uses the optical pose captured on 2026-11-26: base_link
[0.523924,0.236293,0.571897] m, quaternion xyzw
[-0.707492028,0.70672129,0.000052917,0.000214681]. Position and orientation are
configured by `overview_position_m` and `overview_orientation_xyzw`; they do not
depend on the starting wrist orientation. Older profiles without a quaternion
retain the mount-azimuth convention. The 1.60 x 1.40 m worktop is a provisional
coverage model; visible edges and the orientation key, a reachable view and
consistent image-time transforms remain necessary.

Jaw inspection and rack survey compare both equivalent image headings by joint
travel while preserving the optical centre and viewing normal. The supervisor
retains the executed inspection pose for return visits. Mechanical rack insertion
keeps its CAD clocking. The camera plate, official D435 body bounds and one
receiver-stack envelope now participate in arm/workcell collision checks; the
measured 35 mm receiver stack and existing camera/TCP calibration are unchanged.
This increment has offline fake-hardware verification; real assembly clearance
and the selected paths still need commissioning review.

Joint-limit rejection messages report
the peak raw excursion over the entire trajectory, not the first threshold
crossing; do not infer the required bound from the older message format.

Transient inspection failures (insufficient/unstable depth or a settling RGB-D
batch) get up to three fresh action requests at the same pose. RETRYING_INSPECTION
feedback identifies these retries. Persistent failure still stops before an
approach; frame/calibration errors, inconsistent base reference and motion faults
are not retried. `inspection_retry_attempts` may be 1-3, default 3. Two independent
clean inspections are needed to finish; CONFIRMING_CLEAN identifies the second.
If it redetects a stain, the normal target/attempt-limit workflow continues.

## 10. Plan and execute one high hover, then the cycle

With localisation stable, freeze the accepted jaw while testing a manual hover:

```bash
ros2 service call /dental/workcell/lock_jaw std_srvs/srv/SetBool '{data: true}'

ros2 action send_goal /dental/supervisor/move_to_pose \
  dental_interfaces/action/MoveToPose \
  '{target_pose: {header: {frame_id: dental_model}, pose: {position: {x: 0.0, y: 0.0, z: 0.50}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}}, planning_mode: ompl, execute: false}' \
  --feedback
```

This targets tool0 0.50 m above the jaw origin, with the brush down; the configured
brush tip remains about 0.24 m above the crowns. Inspect the entire planned arm
and tool sweep in RViz. A plan-only goal must not move the robot. Execute through
the dental action, since RViz's direct Execute button bypasses the dental
supervisor/motion-node guards. If satisfactory:

```bash
ros2 action send_goal /dental/supervisor/move_to_pose \
  dental_interfaces/action/MoveToPose \
  '{target_pose: {header: {frame_id: dental_model}, pose: {position: {x: 0.0, y: 0.0, z: 0.50}, orientation: {x: 1.0, y: 0.0, z: 0.0, w: 0.0}}}, planning_mode: ompl, execute: true}' \
  --feedback

ros2 service call /dental/workcell/lock_jaw std_srvs/srv/SetBool '{data: false}'
```

Require success=true, planned=true, executed=true and visual physical agreement.
Already-reached targets succeed without dispatching a controller trajectory.

Now exercise the supervisor's dry run:

```bash
ros2 action send_goal /dental/supervisor/run_cycle \
  dental_interfaces/action/RunCycle '{region_id: "", execute: false}' --feedback
```

Plan-only checks overview and, if a jaw/image is available, inspection/first
selected approach plus its Cartesian continuation. It does not simulate subsequent
executed robot states or prove every future pass. If no jaw is visible, it only
checks overview and says so.

Start with clean teeth for the first executed autonomous cycle:

```bash
ros2 action send_goal /dental/supervisor/run_cycle \
  dental_interfaces/action/RunCycle '{region_id: "", execute: true}' --feedback
```

Expected: MOVING_TO_OVERVIEW -> LOCALISING_JAW -> MOVING_TO_INSPECTION ->
INSPECTING -> success=true, treated_count=0.

Once idle, add a single black mark, secure the assembly and repeat the same
execute:true command. Expected additional phases: APPROACHING_tooth_XX,
NONCONTACT_tooth_XX, RETRACTING, RETURNING_TO_INSPECTION and INSPECTING.
The brush tip approaches to the configured 10 mm gap, retracts and reinspects.
ArUco is paused during these motions; fresh RGB-D remains necessary at inspection.

Because no physical brushing occurs, persistent ink is expected to yield
success=false, treated_count=3 and an unresolved tooth message after three visits.
This is the correct bounded workflow result, not a planning failure. With several
marked teeth, there may be three visits per affected tooth. Remove ink only after
the arm/cycle is idle, then rerun to demonstrate a clean result. No reaching into
the moving workcell is needed to demonstrate the reinspection logic.

## 11. Monitor, record and stop

Optional terminal 3:

```bash
ros2 topic echo /dental/workcell/jaw_locked
# Or, in a separate terminal:
ros2 topic echo /dental/targets/selected
```

jaw_locked=true throughout a cycle; the mesh/teeth remain fixed while robot/camera
TF follows the actual joints. Targets are in base_link with measured unit normals.
The selected-target topic emits on selection, not on every standalone inspection.

For compact recording outside the repository:

```bash
mkdir -p "$HOME/dental_lab_runs"
ros2 bag record -o "$HOME/dental_lab_runs/run_$(date +%Y%m%d_%H%M%S)" \
  /joint_states /tf /tf_static \
  /dental/workcell/jaw_pose /dental/workcell/jaw_stable /dental/workcell/jaw_locked \
  /dental/perception/findings /dental/targets/selected
```

Add the two overlay topics if images are needed; these use substantially more disk.
Stop recording with Ctrl+C.

Use the pendant Stop to stop the program at any phase; use the physical emergency
stop for immediate danger. RunCycle's action cancellation is not implemented, so
do not rely on cancelling that high-level action. For a currently executing
motion goal only, the lower-level motion server also accepts:

```bash
ros2 service call /dental/motion/move_to_pose/_action/cancel_goal \
  action_msgs/srv/CancelGoal '{}'
```

An empty request cancels currently active motion goals. It does not cancel a
cycle during a phase with no active motion; use the pendant for a whole-program
stop. An unconfirmed motion stop leaves the jaw locked and prevents new cycles.
After an interruption, inspect the cause, restart External Control as needed,
and start a new cycle from overview.

For normal shutdown: wait for the cycle to finish, stop the pendant program,
stop recording, then Ctrl+C the main launch. The launch owns and shuts down its
camera, perception, workcell, planner, RViz and driver processes.

## Failure checks

| Symptom | Check |
| --- | --- |
| Calibration checksum mismatch | Extract/reuse the matching arm file before judging camera/mesh alignment. |
| Action goal rejected immediately | Read `RunCycle rejected:` in the supervisor terminal: it names disabled permission/verification flags, missing dependencies, a busy supervisor, or an unconfirmed motion stop. Check ROS_DOMAIN_ID in the client terminal too. |
| Expected active controller not found | Start External Control and verify scaled_joint_trajectory_controller active. |
| No fresh RGB-D / TF lookup error | Check both streams, CameraInfo frames/resolution and robot TF; do not treat this as clean teeth. |
| Marker count below four at overview | Reposition the configured overview/fixture so the whole board is visible. |
| Jaw floats or cloud is offset | Check actual table height and camera mount; a grounded CAD mesh alone proves no calibration. |
| Wrong jaw orientation | Check IDs 1/3 on the physical front and session marker layout/yaw offset. |
| Insufficient tooth surface depth | Check crown contours/cloud alignment, registered depth and brush/camera mounting. |
| Excessive joint movement | Review the full path and configured real joint bound; reposition/replan if needed. |
| Very slow move times out | Existing waypoint timeout is 120 s; a very low/paused speed slider can exceed it. |
| No red marks | Request an inspection, check its success/findings, and enable Dental blemishes in RViz. |
| Blank image panel | Check image topic publisher and enable its RViz Image display; overlays use Reliable/Volatile QoS. |

The physical test completes successfully when the independent camera/geometry
checks agree, the clean cycle succeeds, marked teeth receive correct measured
targets/visuals, three non-contact visits and reinspection execute as specified,
and the real driver/controller/stop behaviour is confirmed at the station.
