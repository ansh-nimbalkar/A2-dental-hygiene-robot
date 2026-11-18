# Wrist RealSense inspection workflow

The wrist-mounted RealSense supplies **both jaw localisation and blemish RGB-D**.
There is no overhead driver, image topic, extrinsic calibration or calibration helper.
The camera is fixed to tool0; its pose in base_link changes with the arm. Localisation
uses the robot TF at each colour image timestamp, not a fixed camera-to-base transform.

## Build and simulate

Run from the repository root:

```bash
source scripts/source_ros.sh --underlays-only
colcon build --symlink-install --packages-up-to dental_bringup --parallel-workers 2
source scripts/source_ros.sh
ros2 launch dental_bringup simulation.launch.py allow_fake_execution:=true
```

Wait for `Workcell synchronised` and `Motion node ready`, then use another sourced terminal:

```bash
export ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=1
ros2 action send_goal /dental/supervisor/run_cycle \
  dental_interfaces/action/RunCycle '{region_id: "", execute: true}' --feedback
```

Expected phases: MOVING_TO_OVERVIEW, LOCALISING_JAW, MOVING_TO_INSPECTION,
INSPECTING, APPROACHING_tooth_05, NONCONTACT_tooth_05,
RETRACTING, RETURNING_TO_INSPECTION. The default persistent stain stays present,
so three visits end with an unresolved tooth_05 result. This is expected because
the simulation does not erase ink. Use scenario:=clean for immediate success.

RViz opens by default; launch_rviz:=false permits headless use. The red stain
marker is on tooth_05 after inspection. It is cleared whenever the scene becomes
invalid. The simulator renders markers, teeth and registered depth through the
same moving camera, including marker loss during a near-tooth pass.
Simulation automatically uses reliable RGB-D transport with a short history to
avoid dropped large-image fragments. Live camera subscriptions retain sensor-data
QoS. Both modes keep the same image/depth freshness and registration checks.
Synthetic images are 320x240 at 5 Hz, with proportionally scaled intrinsics to
preserve the camera's field of view. Live image resolution is unchanged.

Plan-only is the default. A cycle with execute:false plans overview; if the jaw
has never been observed, it stops successfully with an explicit overview-only
result. Planning does not move the camera or claim an inspection occurred.

## Lab startup

Every terminal:

```bash
cd ~/Desktop/4231/A2-dental-hygiene-robot
source scripts/source_ros.sh
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
export DENTAL_LAB_DIR="$PWD/calibration/lab_20261118"
```

The two retained UR kinematics YAML files have different factory calibration
hashes. Use the file matching the connected arm. The latest lab-session file is
calibration/lab_20261118/ur5e_kinematics.yaml; the root calibration file is retained
for the other recorded arm. Extract a replacement only if needed:

```bash
ros2 launch dental_bringup calibrate_robot.launch.py \
  robot_ip:=192.168.0.100 \
  target_filename:="$DENTAL_LAB_DIR/ur5e_kinematics_new.yaml"
```

Check the calibration launch's --show-args before extraction; avoid overwriting
the correct saved arm calibration unnecessarily.

Start the integrated real driver, planning scene, perception, camera and RViz,
with motion execution disabled for commissioning:

```bash
ros2 launch dental_bringup real_workflow.launch.py \
  robot_ip:=192.168.0.100 \
  kinematics_params_file:="$DENTAL_LAB_DIR/ur5e_kinematics.yaml" \
  workcell_config:="$PWD/src/dental_description/config/workcell.sim.yaml" \
  allow_provisional_workcell:=true \
  enable_perception:=true launch_cameras:=true
```

This retains the agreed provisional table/marker/tool dimensions and does not
authorize an autonomous real approach. Do not also start another camera driver
or perception process. To run them separately, use:

```bash
ros2 launch dental_bringup cameras.launch.py publish_pointcloud:=true

# Only when workflow was started with launch_perception_nodes:=false:
ros2 launch dental_bringup perception.launch.py robot_mode:=real
```

No /dev/video selection or external intrinsic file is required. The driver
publishes factory CameraInfo and depth aligned to the colour optical frame.
Robot TF must come from the integrated driver/description.

## Observe localisation and inspect before executing

With motion disabled, use freedrive to put the wrist camera above the jaw,
looking down at all four markers, then release freedrive and let the arm settle.
All four markers must move rigidly with the jaw.

```bash
ros2 topic hz /camera/camera/color/image_raw
ros2 topic hz /camera/camera/aligned_depth_to_color/image_raw
ros2 topic echo /camera/camera/color/camera_info --once
ros2 run tf2_ros tf2_echo tool0 camera_color_optical_frame
ros2 topic echo /dental/perception/jaw_tracking
ros2 topic echo /dental/workcell/jaw_stable --once
ros2 topic echo /dental/workcell/jaw_pose --once
ros2 action send_goal /dental/perception/inspect \
  dental_interfaces/action/InspectTeeth '{region_id: ""}' --feedback
```

Use RViz Image displays or rqt_image_view for:
- /dental/perception/localisation_overlay: current decoded IDs/outlines,
  reprojection error, depth support and accepted scene axes.
- /dental/perception/overlay: tooth crown outlines and measured black findings.
- RViz MarkerArray /dental/perception/blemishes: red 3D stain locations.
- RViz TF: dental_model and tooth_01 through tooth_10.

Expected tracking states: 0=TRACKING (at least three valid markers),
1=OCCLUDED (fewer than three markers, but fresh registered RGB-D and robot TF),
2=INVALID (camera/TF/depth/layout validation failed). Initial overview acquisition
requires all four marker IDs. An invalid image is never a successful clean inspection.

Jaw bottom Z must equal the configured tabletop top (base_link Z=0 by default).
Marker white-cell depths must independently agree with that surface to within
10 mm. A failure indicates a depth/TF/table inconsistency; the node rejects it
rather than lifting the mesh to hide an error. Blemish depth tolerance remains
4 mm. The tabletop assumption does not calibrate an incorrect wrist extrinsic.

When unlocked, move the secured jaw/marker assembly: the old scene first becomes
unstable, then updates after three consistent observations spanning 0.8 seconds.
Watch the mesh and tooth TF move together after MoveIt acknowledges the update.
Small changes inside 2 mm / 0.01 rad do not repeatedly move the scene.

## Localisation and cycle modes

Overview runs live ArUco localisation and requires a fresh accepted four-marker
jaw pose. The supervisor then holds that pose for the entire cycle, including
returning to inspection and reinspecting blemishes. ArUco processing pauses while
the pose is held; markers leaving view, tracking warnings and camera stream loss
do not cancel an in-progress motion or expire the saved pose. There is no
30-second blind-pass timer or strict tracking mode.

The jaw is assumed fixed during the cycle. Even visible marker changes do not
change the active collision scene or interrupt treatment. Live localisation
resumes automatically after the cycle; subsequent physical changes are then
reflected in the mesh and tooth TF. Reinspection needs fresh registered RGB-D
and valid tooth-surface depth, without another ArUco acquisition. A failed
inspection stops subsequent treatment goals and never reports a clean jaw.

For demonstrations while idle, use the existing mode service:

```bash
# Enable live localisation and move the jaw/marker assembly within camera view.
ros2 service call /dental/workcell/lock_jaw std_srvs/srv/SetBool '{data: false}'

# Hold the currently accepted pose (requires an already localised, stable scene).
ros2 service call /dental/workcell/lock_jaw std_srvs/srv/SetBool '{data: true}'

# true = saved pose held; false = live localisation enabled.
ros2 topic echo /dental/workcell/jaw_locked --once
```

The localisation overlay labels a held pose with CYCLE: USING SAVED JAW POSE.
The supervisor controls these modes automatically during RunCycle. Existing
collision checks, planning limits, motion timeouts and explicit cancellation
remain active. An unconfirmed motion stop retains the lock and blocks new cycles.

Real autonomous execution keeps the existing gates:
- tool geometry brush.calibrated=true,
- perception marker_layout_verified=true,
- workcell profile=real and calibrated=true,
- allow_real_execution:=true.

Keep the measured mounting and 20 mm provisional bristle extension unchanged
unless updating their actual configuration. Use verified copies of those existing
YAML files for real autonomous operation:

```bash
ros2 launch dental_bringup real_workflow.launch.py \
  robot_ip:=192.168.0.100 \
  kinematics_params_file:="$DENTAL_LAB_DIR/ur5e_kinematics.yaml" \
  workcell_config:="$DENTAL_LAB_DIR/workcell.real.yaml" \
  tool_geometry_file:="$DENTAL_LAB_DIR/tool_geometry.yaml" \
  perception_config:="$DENTAL_LAB_DIR/perception.yaml" \
  launch_cameras:=true enable_perception:=true allow_real_execution:=true

# Separate sourced terminal, domain 87:
ros2 action send_goal /dental/supervisor/run_cycle \
  dental_interfaces/action/RunCycle '{region_id: "", execute: true}' --feedback
```

The three verified YAML copies are operator inputs, not files generated by this
change. The commissioning command above works with the existing repository files.

Overview is the camera optical centre at base_link [0.55, 0.0, 0.55] m, looking
down, with a one-second settling delay. Change supervisor.overview_position_m
in the shared perception YAML when an actual lab overview pose is selected.
Inspection stays 0.35 m above the crowns; approach 60 mm, near gap 10 mm, maximum
three attempts. Marker visibility is required for initial localisation, not
continuous motion or reinspection.
The existing real joint-excursion and speed limits also remain in force. Start
from a clear pose near overview; an arbitrary starting configuration may be
rejected by those guards. The one overview view covers the configured jaw area,
not the entire tabletop. A jaw outside that view causes acquisition to time out.

## Regression and limits

```bash
colcon test --packages-select dental_perception --event-handlers console_direct+
colcon test-result --test-result-base build/dental_perception --verbose
/usr/bin/python3 scripts/tests/perception_workflow.py
/usr/bin/python3 scripts/tests/perception_workflow.py --moveit
/usr/bin/python3 scripts/tests/perception_workflow.py --moveit --execution-disabled
```

The regression owns domain 96 and refuses to start if other nodes are present;
close the interactive simulation first. It never starts physical hardware.
Synthetic images verify software contracts, grounding, motion sequencing and
failure handling. They do not establish live-camera accuracy, table alignment,
physical clearance, marker print placement or toothbrush TCP accuracy.
