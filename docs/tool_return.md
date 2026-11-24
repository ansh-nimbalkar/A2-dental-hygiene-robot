# R11 tool return

This optional extension preserves the cleaning workflow. Set `enable_tool_return:=true`
to acquire the rack from overview, clean, survey the rack again, insert, release,
withdraw empty and return to overview. A normal three-attempt unresolved result
still deposits the tool, then reports the unresolved teeth. A motion, inspection
or servo fault stops the sequence; it does not start another movement.

## Geometry and state

- Installed `meshes/Tool_rack.stl` now contains `R11_motorised_rack_1station_full.stl`.
  Its CAD origin is the entrance axis at the bottom plane; units are converted mm→m.
- Rim Z=100 mm, inner radius=27.5 mm. The tool's wide flange underside is CAD
  Z=−87 mm. The confirmed seated assembly origin is therefore `[9.85, 0, 187]` mm
  relative to the rack, with parallel CAD axes. The virtual bristle tip is 6 mm
  above the tabletop at the flange-on-rim datum. Release now occurs **3 mm
  above that datum** (assembly origin Z=190 mm), supported by the rack gripper;
  the held bristle tip is 9 mm above the table. The 100 mm approach remains,
  with a configurable 20 mm/s Cartesian speed cap instead of 3 mm/s.
- `src/dental_description/config/rack.yaml` records these CAD measurements and
  the five detector landmarks. The current insertion corridor uses this exact R11
  geometry; another rack/seat requires updating and retesting the motion guard.
  `insertion_speed_mps`, `release_clearance_m` and `approach_distance_m` are
  consumed by both bringup and motion, so the manager and guard agree.
- Only `tool.stl` and the bristles detach. The housing, servo, coupler and key stay
  on the arm. The opt-in URDF keeps the calibrated mounting and TCP reference
  links, while MoveIt's attached/world collision objects carry the removable
  tool's geometry. This updates RViz and collision checking without restarting the
  UR driver. `dental_tool_tip` follows the actual tool, including after release;
  `dental_brush_tip` remains the arm's calibrated tool-mount reference.
- `/dental/tools/attachment_state` is `attached`, `detached` or `unknown`.
  Startup follows the specified workflow assumption: the operator has already
  attached and secured the tool. There is no latch/occupancy sensor.
- The updated controller uses `S <channel> <angle>` and requires the exact
  `OK <channel> <angle>` reply. Channel 0 uses logical LOCK=55°, UNLOCK=0°;
  firmware owns `KEY_REVERSED`, so ROS does not reverse the angles again.
  Channel 1 uses OPEN=0°, HOLD=100°, CLAMP=102°. Flash the matching updated
  firmware before real tests; the previous one-channel protocol is incompatible.
  `ChangeTool` now accepts `none` for return/empty and `brush` for selecting it.
  The integrated launch loads `tool_control.yaml`, starts with `initial_tool=brush`,
  and sets `use_motion=false`: all arm motion remains owned by the existing
  supervisor/rack manager. ACKs still are not physical release sensing.
  **Opening USB can reset this controller to unlocked.** Integrated startup
  defers opening the port; initialise it with the tool supported as below before
  the first cycle. Do not separately
  start another tool-control node or open its serial monitor while carrying a tool.
- The gripper opens before insertion, clamps before key unlock and stays clamped
  throughout withdrawal. The manager calls rack HOLD only after the empty arm
  clears. `use_rack_gripper:=false` retains the prior single-servo setup, with
  the detached tool model seated on the rim rather than supported 3 mm above it.
- Rack poses update live when seen, grounded to the configured tabletop. Before
  insertion the manager requires fresh stable observations, then holds the rack
  pose until withdrawal completes. Losing sight during this held pass is expected.
  An uncertain release or interrupted insertion leaves state `unknown`, stops
  subsequent motion requests and requires operator recovery.

The rack motion checks every 0.5 mm waypoint against the full scene. Only the
tool/rim seating contact at the final 0.1 mm and the locked-CAD key/tool overlap
during the first 30 mm of empty withdrawal receive local collision exemptions.
Robot/table/jaw/rack-body collisions and joint bounds remain active.

## Build and simulation

From the repository root:

```bash
source scripts/source_ros.sh --underlays-only
colcon build --symlink-install --packages-up-to dental_bringup
source scripts/source_ros.sh
export ROS_DOMAIN_ID=96 ROS_LOCALHOST_ONLY=1
ros2 launch dental_bringup simulation.launch.py \
  enable_tool_return:=true allow_fake_execution:=true \
  treatment_mode:=brush_rehearsal scenario:=persistent
```

In another sourced terminal on domain 96:

```bash
ros2 action send_goal /dental/supervisor/run_cycle \
  dental_interfaces/action/RunCycle '{region_id: "", execute: true}' --feedback
ros2 topic echo /dental/tools/attachment_state --once
ros2 run tf2_ros tf2_echo tool_rack dental_tool_tip
```

Expect three treatment attempts, `VERIFYING_RACK`, `MOVING_ABOVE_RACK`,
`INSERTING_TOOL`, `RELEASING_TOOL`, `WITHDRAWING_EMPTY`, `HOLDING_STORED_TOOL`,
`RETURNING_TO_OVERVIEW`.
The persistent synthetic stain cannot be removed: the final result remains
unresolved/ABORTED **with the tool deposited**, rather than claiming cleaning
success. Use `scenario:=clean` for a successful no-stain cycle and tool deposit.
RViz's MotionPlanning scene should show the tool leave the arm and stay in the
entrance. The camera and permanent assembly remain on the robot. Simulation uses
the preset rack location and fake servo; it does not test trained detection.

Automated checks (stop any other domain-96 simulation first):

```bash
/usr/bin/python3 scripts/tests/rack_geometry_test.py
/usr/bin/python3 scripts/tests/rack_manager_test.py
/usr/bin/python3 scripts/tests/perception_workflow.py --moveit --tool-return
# Existing pipeline without tool-return extension:
/usr/bin/python3 scripts/tests/perception_workflow.py
```

## Tomorrow: capture, label, train

Use the existing calibrated wrist RealSense, without changing camera/tool geometry.
Start its existing bringup, with the real UR driver available for camera TFs when
checking localisation. Image capture and labelling themselves command no robot.

```bash
source scripts/source_ros.sh
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
export RACK_DATA="$HOME/dental-rack-data"
ros2 launch dental_bringup cameras.launch.py
# Separate sourced terminal:
/usr/bin/python3 scripts/train_rack.py capture --directory "$RACK_DATA"
```

SPACE saves an RGB image and intrinsics metadata; Q exits. Capture approximately
80–150 varied views in at least five separate capture sessions: overview and
close survey heights, different table positions/yaws, lighting, and some empty
table negatives. Keep the rack empty. Avoid filling the dataset with adjacent
identical frames. At least two sessions are required for an independent split.

```bash
/usr/bin/python3 scripts/train_rack.py label --directory "$RACK_DATA"
/usr/bin/python3 scripts/train_rack.py prepare --directory "$RACK_DATA"
```

Click the rack's bounding box top-left/bottom-right, then these five points:

| Index | Landmark | Rack CAD X/Y/Z, mm |
|---|---|---|
| 0 | screw at −X, −Y | −27, −44, 64.8 |
| 1 | screw at +X, −Y | 70, −44, 64.8 |
| 2 | screw at +X, +Y | 70, 44, 64.8 |
| 3 | screw at −X, +Y | −27, 44, 64.8 |
| 4 | round entrance centre | 0, 0, 100 |

The motor side projects towards CAD +X (the screw pair at X=70 mm). Preserve
these physical identities as the rack rotates; do not relabel by image corner.
Right-click marks an invisible landmark, Enter saves, R resets, B saves a
negative image. The runtime needs at least four visible identified keypoints.
The centre is a keypoint, **not a depth sample inside the empty hole**.

Training uses a separate environment; do not install Torch into the ROS Python
environment. Downloads and GPU training take place on the lab/training machine:

```bash
python3 -m venv "$HOME/dental-rack-training"
source "$HOME/dental-rack-training/bin/activate"
python -m pip install ultralytics onnx onnxslim onnxruntime pyyaml
python scripts/train_rack.py train --directory "$RACK_DATA" --epochs 100 --device 0
deactivate
```

Use `--device cpu` if necessary. The helper fine-tunes YOLOv8n-pose and exports
static 640×640 ONNX with one class and five keypoints. Runtime uses OpenCV DNN,
not Torch. Preserve the printed `best.onnx` path. Train/validation are separated
by capture session. Review validation images for correct landmark identities;
model confidence alone does not establish insertion accuracy.

YOLO pose/keypoint supervision follows the
[official pose dataset format](https://docs.ultralytics.com/datasets/pose/) and
[YOLOv8 pose/export support](https://docs.ultralytics.com/models/yolov8/).
The training helper is deliberately confined to `scripts/train_rack.py`; it and
the external dataset/training environment can be removed once the model is stable.

## Live localisation and real return

Retain the verified robot-specific calibration and existing perception/tool/workcell
files. Example for the latest robot-2 setup (re-extract calibration if using another
UR5e). Close previous workflow launches before enabling the detachable model:

```bash
source scripts/source_ros.sh
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
export DENTAL_LAB_DIR="$PWD/calibration/lab_20261124_robot2"
export RACK_MODEL="$RACK_DATA/runs/rack/weights/best.onnx"
ros2 launch dental_bringup real_workflow.launch.py \
  robot_ip:=192.168.0.100 \
  kinematics_params_file:="$DENTAL_LAB_DIR/ur5e_kinematics.yaml" \
  workcell_config:="$DENTAL_LAB_DIR/workcell.yaml" \
  tool_geometry_file:="$DENTAL_LAB_DIR/tool_geometry.yaml" \
  perception_config:="$DENTAL_LAB_DIR/perception.yaml" \
  enable_perception:=true enable_tool_return:=true rack_model:="$RACK_MODEL" \
  tool_serial_port:=/dev/ttyACM0 launch_cameras:=true \
  allow_real_execution:=true treatment_mode:=brush_rehearsal
```

Change `tool_serial_port` to the actual controller's port. Start External Control
on the pendant as in the established workflow. This example uses non-contact
brushing rehearsal; real-contact force calibration/permission is unchanged.

Before the first moving cycle, keep the tool physically supported while opening
the controller and locking it. This avoids a USB-reset unlock dropping a carried
tool. These services command servos only; they do not move the arm:

```bash
ros2 service call /dental/tools/lock std_srvs/srv/SetBool '{data: true}'
ros2 service call /dental/tools/rack_clamp std_srvs/srv/SetBool '{data: false}'
```

Expect success for both. Subsequent cycles reuse the open port. Confirm the actual
rack supports the tool at the configured 3 mm release height, including after
CLAMP transitions to HOLD. Servo ACKs alone cannot establish that mechanical fit.

Before running the autonomous cycle, put the rack within the wrist view and inspect:

```bash
ros2 topic echo /dental/workcell/rack_stable --once
ros2 topic echo /dental/tools/attachment_state --once
ros2 service call /dental/workcell/acquire_rack std_srvs/srv/Trigger '{}'
ros2 run tf2_ros tf2_echo base_link tool_rack
```

In RViz enable **Tool rack - YOLO and rim** and the MotionPlanning scene's robot
and scene geometry. Numbered landmarks must sit on the four screw centres and
entrance; the green fitted circle must coincide with the inner rim. The mesh base
must rest on the table and follow deliberately repositioning the empty rack.
Verify close-survey alignment as well as overview: depth must support actual
screw surfaces, and the fitted entrance must remain stable. If the overlay is
invalid, the return request fails before insertion; inspect its reason instead
of increasing thresholds. Secure the rack before insertion.

For a supervised rack-only commissioning pass (this **moves and releases**):

```bash
ros2 action send_goal /dental/tools/return_tool \
  dental_interfaces/action/ChangeTool '{tool_id: "brush"}' --feedback
```

This includes a close camera survey, fresh rack acquisition, insertion, release
and withdrawal; the supervisor's full cycle additionally returns to overview.
Then verify the tool is physically released and supported, RViz shows a detached
tool, and the permanent key clears it. There is no force-based insertion detection
or release sensor: these first real mechanical checks remain necessary.

For another run, manually reinstall/support and lock the tool, then confirm:

```bash
ros2 action send_goal /dental/tools/change_tool \
  dental_interfaces/action/ChangeTool '{tool_id: "brush"}' --feedback
ros2 service call /dental/tools/confirm_attached std_srvs/srv/Trigger '{}'
ros2 action send_goal /dental/supervisor/run_cycle \
  dental_interfaces/action/RunCycle '{region_id: "", execute: true}' --feedback
```

Do not confirm attachment unless it is physically secured. On an insertion or
release fault, first recover the robot/tool physically; the software cannot infer
whether a partly released tool is still held. No real rack images, trained model
or physical insertion/release test were available during offline implementation.
