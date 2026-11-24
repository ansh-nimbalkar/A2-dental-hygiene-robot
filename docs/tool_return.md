# R11 tool pickup and return

Set `enable_tool_return:=true` to run the complete rack/cleaning cycle. It now
starts with an **empty arm and a tool parked/clamped in the rack**:

1. Overview → coarse YOLO/RGB-D rack acquisition.
2. Survey directly above the rack → fresh depth/CAD fine localisation.
3. Fixed-orientation axial empty insertion → key LOCK → rack OPEN → lift.
4. Return to overview → existing jaw localisation, inspection and cleaning.
5. Fresh rack survey/fine localisation → axial insertion → rack CLAMP → key UNLOCK.
6. Withdraw empty and return home (the existing overview). Leave the rack CLAMPED.

The next cycle automatically picks the same tool up again. A normal unresolved
three-attempt result still deposits the tool and reports unresolved teeth. Motion,
inspection or servo faults stop the sequence. `pickup_before_cleaning:=false`
retains the earlier attached-start, return-only cycle. Disabling `enable_tool_return`
retains the established jaw-only pipeline.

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
  Startup assumes an empty arm and a tool parked in the configured orientation,
  supported by the rack at the same 3 mm clearance used by return. There is no
  latch/occupancy sensor. The manager checks the controller also reports `none`.
- The updated controller uses `S <channel> <angle>` and requires the exact
  `OK <channel> <angle>` reply. Channel 0 uses logical LOCK=55°, UNLOCK=0°;
  firmware owns `KEY_REVERSED`, so ROS does not reverse the angles again.
  Channel 1 uses OPEN=0°, HOLD=100°, CLAMP=102°. Flash the matching updated
  firmware before real tests; the previous one-channel protocol is incompatible.
  `ChangeTool` now accepts `none` for return/empty and `brush` for selecting it.
  The integrated launch loads `tool_control.yaml`, starts with `initial_tool=none`,
  and sets `use_motion=false`: all arm motion remains owned by the existing
  supervisor/rack manager. ACKs still are not physical release sensing.
  **Opening USB can reset this controller to unlocked.** Integrated startup
  defers opening the port until pickup preparation, with the arm empty and tool
  supported. The firmware startup now selects CLAMP, not HOLD. Do not separately
  start another tool-control node or open its serial monitor while carrying a tool.
- Pickup unlocks the empty key and clamps the stored tool before insertion. The
  existing tool-control action locks the key before opening the rack. Return
  opens the rack before insertion, then clamps before key unlock. No HOLD command
  follows withdrawal: it stays CLAMPED until the next pickup. The new automatic
  pickup requires the rack gripper. The legacy single-servo return-only mode is
  available with `pickup_before_cleaning:=false use_rack_gripper:=false`.
- The docking axes are fixed in rack CAD coordinates (EE CAD rotation identity,
  axis X=9.85 mm). Both passes reuse these axes; incoming wrist orientation never
  determines tool alignment. The rack's asymmetric lid resolves the 180° ambiguity.
- Rack poses update live when seen, grounded to the configured tabletop. Before
  insertion the manager requires fresh stable observations, then holds the rack
  pose until withdrawal completes. Losing sight during this held pass is expected.
  An uncertain release or interrupted insertion leaves state `unknown`, stops
  subsequent motion requests and requires operator recovery.

The rack motion checks every 0.5 mm waypoint against the full scene. Only the
tool/rim seating contact at the final 0.1 mm and the locked-CAD key/tool overlap
during the last/first 30 mm of empty insertion/withdrawal receive local collision exemptions.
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

Expect `COARSE_LOCALISING_RACK`, `FINE_LOCALISING_RACK`, `INSERTING_EMPTY`,
`LOCKING_TOOL`, `WITHDRAWING_TOOL`, `RETURNING_TO_OVERVIEW_WITH_TOOL`, the existing
cleaning phases, then `FINE_LOCALISING_RACK`, `INSERTING_TOOL`, `RELEASING_TOOL`,
`WITHDRAWING_EMPTY`, `RETURNING_TO_OVERVIEW`. A second goal repeats pickup automatically.
The persistent synthetic stain cannot be removed: the final result remains
unresolved/ABORTED **with the tool deposited**, rather than claiming cleaning
success. Use `scenario:=clean` for a successful no-stain cycle and tool deposit.
RViz's MotionPlanning scene should show the parked tool attach to the arm on
pickup, then leave the arm and stay in the entrance on return. The camera and permanent assembly remain on the robot. Simulation uses
the preset rack location and fake servo; it does not test trained detection.

Automated checks (stop any other domain-96 simulation first):

```bash
/usr/bin/python3 scripts/tests/rack_geometry_test.py
/usr/bin/python3 scripts/tests/rack_manager_test.py
/usr/bin/python3 scripts/tests/perception_workflow.py --moveit --tool-return --rehearsal --domain-id 97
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
| 0 | outer lid fastener at −X, −Y | −27, −52, 68.8 |
| 1 | outer lid fastener at +X, −Y | 70, −52, 68.8 |
| 2 | outer lid fastener at +X, +Y | 70, 52, 68.8 |
| 3 | outer lid fastener at −X, +Y | −27, 52, 68.8 |
| 4 | round entrance centre | 0, 0, 100 |

The motor side projects towards CAD +X (the screw pair at X=70 mm). Preserve
these physical identities as the rack rotates; do not relabel by image corner.
These are the visible lid fasteners, not the separate inner pattern at Y=±44 mm
and Z=64.8 mm. The corrected geometry fits the existing manual labels; relabelling
the entire dataset is not required on that basis.
Right-click marks an invisible landmark, Enter saves, R resets, B saves a
negative image. The runtime now uses the learned box for acquisition; predicted keypoints remain
in the overlay for diagnosis but do not determine docking coordinates.
The centre is a keypoint, **not a depth sample inside the empty hole**.

For a rotated or diamond-shaped rack, press **P** to start outline mode. Click
around the rack's visible outer edges, including motor/base overhangs, then
press **Enter** to generate the enclosing horizontal box. Continue with
keypoints 0–4 and press Enter again to save. Right-click undoes an outline point;
after the box is set, it marks the next keypoint invisible. The saved box stays
compatible with YOLO-pose; the keypoints encode the rack's orientation.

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

### Offline verification without cameras or robot

Replay the held-out RGB images through the same OpenCV ONNX decoder used live:

```bash
/usr/bin/python3 scripts/train_rack.py verify \
  --directory "$HOME/dental-rack-data" \
  --model "$HOME/dental-rack-data/runs/rack/weights/best.onnx" \
  --output /tmp/dental-rack-offline-check
```

Inspect `overview_01.jpg` and the other overview sheets, individual annotated
images, and `report.json` in the output directory. Green crosses are manual
labels; orange numbered circles are predictions. The report includes detections,
false positives, per-landmark pixel errors and processing times. The optional
PnP pose and rim test use saved intrinsics to form a camera-relative hypothesis.
They are geometry-consistency checks, not measured robot-frame localisation.
Capture saved RGB and intrinsics only: depth, timestamped robot TF and physical
pose ground truth are unavailable offline, so live depth/TF/workcell acceptance
and insertion accuracy still need lab verification. High aggregate pose mAP
does not establish the landmark precision needed for the rack bore.

`manual_label_geometry` reports the CAD reprojection error using the manual labels
alone. This distinguishes a metric landmark/label inconsistency from a model
prediction error. With the corrected outer-lid fasteners, the existing validation
labels fit at median 1.35 px (95th percentile 2.66 px); they do not need wholesale
relabelling. In contrast, the original model averages about 23.5 px landmark error.

Optional fine-tuning uses `train --model PATH_TO_PT --keypoint-sigma 0.05` and
stores a separate training YAML, preserving the original dataset and labels.
`--output DIRECTORY` keeps experimental runs separate. The supplied starting model
uses a smaller AdamW learning rate for fine-tuning. Custom OKS sigmas are supported
by [Ultralytics](https://docs.ultralytics.com/datasets/pose/); evaluate candidates
with the pixel-error report and geometry checks before selecting them for runtime.
The offline experiments have not replaced the original model. The RGB-only rim
check is still an offline diagnostic; runtime docking now uses the depth/CAD fit
described below. These RGB-only recordings cannot validate that new depth fit.

## Coarse and fine markerless localisation

YOLO supplies the bounding box (the existing five-keypoint ONNX remains compatible).
The coarse topic `/dental/perception/rack_coarse_pose` uses rack-height depth inside
that box. It is a survey target only, with 20 mm position uncertainty and unknown
yaw. It never authorises insertion or installs a precisely localised rack mesh.

The fine estimator requires a near-vertical view and valid registered depth of:

- The 100 mm-high upper annulus, with its 41 mm outer radius. It fits the outer
  contour in the tabletop plane and verifies annular material and coverage.
- The 68.8 mm-high lid, whose footprint is X=[−31,74], Y=[−56,56] mm. At least three
  supported corners and asymmetric entrance offset determine yaw independently
  of the learned keypoints. Incomplete or ambiguous fits are rejected.

The hole centre's depth is never used. No hole filling is introduced. The fit is
anchored to the configured table top, so the mesh cannot float with noisy depth.
Fine poses publish on `/dental/perception/rack_pose`; three fresh consistent
observations update MoveIt, the parked tool and TF together. Close movements lock
this accepted pose until withdrawal. The existing jaw thresholds/filters are unchanged.

Independent synthetic depth tests exercise the CAD fit, noise, rotation, missing
lid and wrong surface height. Simulation uses the preset rack and validates arm,
servo sequencing and attachment changes, rather than trained rack detection.
**Live depth fitting and mechanical engagement still require lab verification.**
There are no recorded rack depth/robot-TF samples in the training dataset.

## Lab startup and commissioning

Retain the verified robot-specific calibration and perception/tool/workcell files.
Close previous workflow launches before enabling the detachable model. Start with
an empty arm, key unlocked, and tool parked/clamped in the rack at the configured
3 mm supported clearance. Its CAD axes must match the parked tool orientation.
Flash the matching two-channel firmware, including startup CLAMP, before this test.
The model assumes the gripper prevents the stored tool rotating; there is no
occupancy, engagement or force sensor for docking.

```bash
source scripts/source_ros.sh
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
export DENTAL_LAB_DIR="$PWD/calibration/lab_20261124_robot2"
export RACK_MODEL="$HOME/dental-rack-data/runs/rack/weights/best.onnx"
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

Use the actual controller port, calibration directory and robot IP. Start External
Control on the pendant. This selects the existing non-contact rehearsal; real
brushing force calibration/permission remains unchanged. Do not open a serial
monitor or a second tool controller during execution.

The first cycle must be supervised. In RViz enable **Tool rack - YOLO and rim**,
the live depth cloud and the MotionPlanning robot/scene geometry. The orange box
is coarse detection; the green ring and `RACK FINE` banner indicate a successful
depth/CAD pose. Predicted yellow keypoints are diagnostic only. Check that the mesh
base lies on the tabletop, entrance/rim align with the physical rack and the motor
side/yaw agree. Verify the same alignment at the close survey before insertion.
Secure the rack and check key engagement and gripper support during the first pass.

Optional staged test, with the rack already visible in the wrist camera:

```bash
ros2 topic echo /dental/tools/attachment_state --once  # detached initially
ros2 service call /dental/workcell/acquire_rack_coarse std_srvs/srv/Trigger '{}'
# MOVES: survey, fine acquisition, empty insertion, lock/open, attached lift.
ros2 action send_goal /dental/tools/pick_tool \
  dental_interfaces/action/ChangeTool '{tool_id: "brush"}' --feedback
ros2 topic echo /dental/tools/attachment_state --once  # attached
ros2 run tf2_ros tf2_echo base_link tool_rack
# Stop tf2_echo with Ctrl+C, then MOVES: fine survey, insertion, clamp/unlock/lift.
ros2 action send_goal /dental/tools/return_tool \
  dental_interfaces/action/ChangeTool '{tool_id: "brush"}' --feedback
```

After this staged pass, start the complete cycle from the empty/parked state:

```bash
ros2 action send_goal /dental/supervisor/run_cycle \
  dental_interfaces/action/RunCycle '{region_id: "", execute: true}' --feedback
```

Expected attachment sequence is `detached → attached → detached`. On completion
the tool stays clamped and home is overview. Another RunCycle repeats pickup with
no manual reattachment. The three-attempt unresolved result still returns the tool.
On an insertion/servo fault, verify and recover the physical robot/tool before
restarting; software cannot infer whether a partly engaged tool is secured.

For useful offline diagnostics, record the **raw registered** inputs and TF:

```bash
ros2 bag record -o "$DENTAL_LAB_DIR/rack_rgbd" \
  /camera/camera/color/image_raw /camera/camera/color/camera_info \
  /camera/camera/aligned_depth_to_color/image_raw /tf /tf_static /joint_states \
  /dental/perception/rack_coarse_pose /dental/perception/rack_pose \
  /dental/perception/rack_overlay /dental/workcell/rack_pose
```
