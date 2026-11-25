# R11 tool pickup and return

Set `enable_tool_return:=true` to run the complete rack/cleaning cycle. It now
starts with an **empty arm and a tool parked/clamped in the rack**:

1. Overview → fresh four-marker jaw acquisition and coarse colour rack acquisition.
2. Hold the accepted jaw pose → survey above the rack → fresh colour/depth verification.
3. Fixed-orientation axial empty insertion → key LOCK → rack OPEN → lift.
4. Proceed directly to jaw inspection and the existing cleaning/reinspection loop.
5. Fresh rack survey/fine localisation → axial insertion → rack CLAMP → key UNLOCK.
6. Withdraw empty and return home (the existing overview). Leave the rack CLAMPED.

Both fixtures must be acquired before pickup. The jaw is checked again after
coarse rack acquisition, then its accepted scene/tooth frames are held through
pickup and cleaning. This uses the existing secured-jaw assumption. There is no
intermediate overview visit after pickup. Live jaw localisation resumes after
returning home. Return still performs a fresh close rack acquisition before
insertion; it does not blindly reuse the pickup pose.

The next cycle automatically picks the same tool up again. A normal unresolved
three-attempt result still deposits the tool and reports unresolved teeth. Motion,
inspection or servo faults stop the sequence. `pickup_before_cleaning:=false`
retains the earlier attached-start, return-only cycle. Disabling `enable_tool_return`
retains the established jaw-only pipeline.

## Colour tape localisation (default on real hardware)

`rack_localization:=colour` uses OpenCV HSV masks, with no model or training.
Use four uniform **8 × 8 mm matte, flat tape squares**, centred over the **outer
lid screw recesses**, not the inner pattern. Seen from above with the motor/CAD
+X side to the right:

```text
                       CAD +Y
    GREEN (3)                       ORANGE (2)
           circular entrance
    GREEN (0)                       GREEN (1)       motor / CAD +X →
```

| Pad | Colour | Centre X/Y, mm from entrance axis |
| --- | --- | --- |
| 0 | green | −27, −52 |
| 1 | green | +70, −52 |
| 2 | bright orange | +70, +52 |
| 3 | green | −27, +52 |

The original 8 mm squares and larger hand-cut rectangular patches are supported.
`pad_min_size_m`/`pad_max_size_m` admit 4..35 mm dimensions; the approximately
25×18 mm patches in the phone reference fall within that range. Compactness and
CAD centre-spacing checks still reject background regions. `pad_size_m=0.008`
keeps depth verification sampling near each patch centre; it no longer restricts
the whole patch to an 8 mm square. Reject messages separate mask, size and shape
counts. The phone check verifies colours/sizes after plane rectification, not
real-camera calibration or robot-frame pose.

Keep tape taut across each recess, without dipping into it or wrapping over the
edge. Centre each pad within about 1 mm. Leave the entrance, flange seating rim
and gripper clear. No circular tape outline is required; the parked flange can
hide one. All pads share the lid datum, currently 74.4 mm above the base including
the spacer. These positions remain outside the parked flange.

At least three pads including orange must be visible; four are preferred. The mask
rejects white jaw/black tool regions and wrong-sized blobs. Proper rigid pattern
matching identifies the CAD axes and rejects multiple matching racks. The colour
pattern supplies both XY and yaw from the known lid plane, camera intrinsics and
exposure-time robot TF. It also determines the CAD entrance axis, including when
the parked tool hides the opening. There is no required circular depth fit.
Fresh registered depth checks the flat pad interiors as a verification layer:
sparse/noisy returns are diagnostic; at least three well-supported pads consistently
disagreeing with the expected height by more than 12 mm reject the measurement.
The overlay reports the depth residual. This is deliberately a broad consistency
check, not a claim of 12 mm docking precision. Accurate placement, calibrated
camera mounting and the table datum remain necessary. Fresh RGB/TF, stable
observations and existing motion/servo interlocks remain active.

RViz's **Tool rack - colour and geometry** image tints the detected masks, labels
the matched pads 0–3 and draws the **CAD-projected** lid, circle and motor axis
(amber overview, green accepted fine pose). The circle is not a measured contour. Check it
with both an empty rack and a parked tool before enabling exchange motion.
HSV bounds and pad colours are in `colour_features` in `rack.yaml`; restart after
editing. Saturated green and orange tape must be distinct under the lab lighting.

The existing `real_workflow.launch.py` uses colour by default; no `rack_model` is
needed. `rack_localization:=yolo rack_model:=/path/to/best.onnx` retains the previous
method for comparison. Simulation retains its preset rack and existing complete
cycle. Synthetic colour tests cover camera/rack rotations, brightness, occlusion,
incorrect spacing, ambiguous layouts, a parked tool and absent/noisy depth. Physical
tape detection and mechanical docking still need lab verification.

## Geometry and state

The current rack has a confirmed **5.6 mm internal spacer between its base plate
and upper body**. `upper_extension_m` in `rack.yaml` raises the entire upper body,
including lid/fasteners, entrance and docking targets once, while
the CAD base remains on the bare table. Current lid/entrance/flange-top heights
are 74.4/105.6/116.6 mm. Seated EE origin is 192.6 mm; parked/release origin is
195.6 mm with the existing 3 mm clearance. Perception, overlays, manager and
Cartesian motion checks read this correction. The collision proxy is the union
of the original rack and its raised copy, a conservative envelope pending revised
spacer CAD. It is not a newly measured mesh. Coordinates below describe nominal CAD.

No mousepad is included. Installing a pad requires a separate support-height
update for jaw, rack and ArUco holders; do not change tabletop/robot-base height
to compensate. Black pads may reduce infrared depth coverage. Keep visible bare
table references around the fixtures during commissioning.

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

Expect `LOCALISING_JAW`, `COARSE_LOCALISING_RACK`, `FINE_LOCALISING_RACK`, `INSERTING_EMPTY`,
`LOCKING_TOOL`, `WITHDRAWING_TOOL`, then `MOVING_TO_INSPECTION` and the existing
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

## Legacy YOLO: capture, label, train (optional)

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

## Legacy YOLO coarse and fine localisation

YOLO supplies the bounding box (the existing five-keypoint ONNX remains compatible).
The coarse topic `/dental/perception/rack_coarse_pose` uses rack-height depth inside
that box. It is a survey target only, with 20 mm position uncertainty and unknown
yaw. It never authorises insertion. MoveIt receives a temporary
`tool_rack_coarse` box covering the CAD at any yaw plus 60 mm position margin,
150 mm high. Fine acceptance atomically removes it and installs the precise pose.

If a fresh image has no depth-supported detection, the next image is checked
at the next quarter-turn orientation. One inference runs per frame; a successful
heading is retained. Detections are mapped back to the original calibrated pixels
before depth/TF calculations. Multiple depth-supported racks remain ambiguous.
The existing model is unchanged; its keypoints do not set docking coordinates.

The fine estimator requires a near-vertical view and valid registered depth of:

- With the tool on the arm, the empty rack has a 100 mm-high annulus, outer
  radius 41 mm. Before pickup the parked tool hides that rim. The fit instead
  uses its coaxial flange: outer/inner radii 41.5/21 mm, top Z=111 mm at the
  approved 3 mm parked clearance. For black plastic with missing stereo returns,
  its RGB silhouette supplies the metric circle in that known plane; fresh lid
  depth is still required. The latched attachment state selects the fit.
- The 68.8 mm-high lid, whose footprint is X=[−31,74], Y=[−56,56] mm. At least three
  identified fasteners or supported corners and the asymmetric entrance offset
  determine yaw independently of the learned keypoints. Incomplete or ambiguous
  fits are rejected.

Circular recess edges supplement dark connected components when a fastener joins
a shadow near the lid edge. At least three unique CAD fasteners, the original
metric residual limits and the independently measured lid footprint remain required.

The depth-footprint alternative permits up to 4 mm at three supported lid corners
and 3 mm combined footprint RMS, to tolerate stereo edge loss. Circular centre
accuracy checks and rejection of ambiguous docking yaw remain unchanged. Rejection
messages include the measured corner distances and footprint residual. The startup
log reports the loaded upper-body extension and lid/entrance heights.

Rack processing selects the newest fresh synchronised RGB-D exposure whose exact
robot TF has arrived, rather than blocking on the newest image. Inputs older than
650 ms and outputs older than one second are still rejected. It never substitutes
the latest robot pose for a missing image-time transform.

The hole centre's depth is never used. No hole filling is introduced. The fit is
anchored to the configured table top, so the mesh cannot float with noisy depth.
Fine poses publish on `/dental/perception/rack_pose`; three fresh consistent
observations update MoveIt, the parked tool and TF together. Close movements lock
this accepted pose until withdrawal. The existing jaw thresholds/filters are unchanged.

Independent depth tests render the actual rack/tool STL surfaces, including
parked-flange occlusion, noise, rotation, missing lid and wrong surface height.
Simulation uses the preset rack and validates arm,
servo sequencing and attachment changes, rather than trained rack detection.
**Live depth fitting and mechanical engagement still require lab verification.**
There are no recorded rack depth/robot-TF samples in the training dataset.

Saved RGB-D captures can exercise the production rack callback offline:

```bash
/usr/bin/python3 scripts/tests/rack_recorded_test.py \
  --model "$HOME/dental-rack-data/runs/rack/weights/best.onnx" \
  --occupancy parked --output /tmp/dental-rack-replay \
  /path/to/capture.npz
```

Each NPZ supplies BGR `image`, metric `depth`, calibrated `k`/`d`, and the
image-time camera-to-base `base` matrix. Occupancy must match the recorded scene.
Use `--upper-extension-m 0.0056` for new spacer recordings; the default zero
preserves pre-spacer captures.
The report and overlays distinguish coarse overview acquisition from close fine
acquisition, and check stale/missing-depth rejection. Repeated saved frames test
software flow, not physical stability or absolute pose accuracy. No model training
is required for these checks. New lab tests should include both occupancy states
at the centre and corners of the usable RGB-D field, with all jaw markers visible.

## Complete lab protocol

Offline tests verify software behaviour. Live camera/hand-eye alignment, YOLO
detection of the parked tool, gripper support and key engagement still need
physical verification. Use `brush_rehearsal`: the tested force cutoff for real
contact brushing has not been supplied. Servo ACKs are not engagement sensing.

### 1. Build and create one environment for the new robot/station

Use a normal Bash terminal outside the training virtual environment:

```bash
cd ~/Desktop/4231/A2-dental-hygiene-robot
source scripts/source_ros.sh --underlays-only
colcon build --symlink-install --packages-up-to dental_bringup
source scripts/source_ros.sh
/usr/bin/python3 scripts/tests/rack_geometry_test.py
/usr/bin/python3 scripts/tests/rack_manager_test.py
/usr/bin/python3 scripts/tests/tool_control_serial_test.py
```

The serial test uses a private pseudo-terminal on empty domain 95, never physical
hardware. It verifies real serial-node code, both channels and failure handling.

Make a different session directory for each robot/station. Change `armA` when
switching robots. Create this environment file once; do not overwrite an active
session. Set its IP to the one shown on the actual pendant:

```bash
export DENTAL_LAB_DIR="$PWD/calibration/lab_$(TZ=Australia/Sydney date +%Y%m%d)_armA"
mkdir -p "$DENTAL_LAB_DIR"
cat > "$DENTAL_LAB_DIR/environment.sh" <<'SH'
export DENTAL_LAB_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$DENTAL_LAB_DIR/../.."
source scripts/source_ros.sh
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
export ROBOT_IP=192.168.0.100
export UR_CALIB="$DENTAL_LAB_DIR/ur5e_kinematics.yaml"
dental_lab_launch() {
  ros2 launch dental_bringup real_workflow.launch.py \
    robot_ip:="$ROBOT_IP" kinematics_params_file:="$UR_CALIB" \
    workcell_config:="$DENTAL_LAB_DIR/workcell.yaml" \
    tool_geometry_file:="$DENTAL_LAB_DIR/tool_geometry.yaml" \
    perception_config:="$DENTAL_LAB_DIR/perception.yaml" \
    enable_perception:=true enable_tool_return:=true \
    rack_localization:=colour tool_serial_port:=auto \
    launch_cameras:=true publish_pointcloud:=false \
    treatment_mode:=brush_rehearsal "$@"
}
SH
source "$DENTAL_LAB_DIR/environment.sh"
echo "$DENTAL_LAB_DIR/environment.sh"
```

In every later terminal **source that printed environment.sh path**. The shell
function saves typing; all maintained launches remain in `dental_bringup`.

### 2. Network, pendant and USB devices

```bash
ip -br addr
ip -4 route get "$ROBOT_IP"
ping -c 3 "$ROBOT_IP"
lsusb
lsusb -t
ls -l /dev/serial/by-id/
id -nG
```

The route must use the wired interface. If ping fails, configure it on the
robot's actual subnet first. Enter the route's **src PC address** and port
**50002** in the pendant's External Control URCap. Load an External Control
program, use normal lab power/brake procedures and appropriate payload/centre
of mass, then press Play after the PC driver starts. This uses
`headless_mode=false`; remote/dashboard mode is unnecessary. See
[UR Humble setup](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver/blob/humble/ur_robot_driver/doc/usage.rst).

Connect the wrist D435 by USB 3, normally `5000M` in `lsusb -t`. HP Vision and
LifeCam are unused. RealSense supplies intrinsics and depth-to-colour calibration.
Reuse the existing tool0-to-camera transform only with the **same camera model,
plate and mounting/clocking**. A different UR5e alone does not require hand-eye
recalibration; a changed mount does. Factory arm extraction does not calibrate it.

The **Teensy 4.1 is already flashed**. Its two-channel firmware uses pin 3 for the
key, pin 5 for the rack, 9600 baud, startup key UNLOCK/rack CLAMP. Use a USB data
cable and the proper servo supply/common ground. Auto-selection requires exactly
one Teensy USB serial ID. To choose explicitly, add
`tool_serial_port:=/dev/serial/by-id/YOUR_ACTUAL_DEVICE` to a launch invocation.
Missing/unreadable devices fail before the integrated pipeline starts. Do not
open a serial monitor or a second tool controller while this one is running.

Only if permissions fail, install the official
[PJRC udev rules](https://www.pjrc.com/teensy/td_download.html) before launching:

```bash
curl -fL https://www.pjrc.com/teensy/00-teensy.rules -o /tmp/00-teensy.rules
sudo install -m 0644 /tmp/00-teensy.rules /etc/udev/rules.d/00-teensy.rules
sudo udevadm control --reload-rules
```

Unplug/replug Teensy. For a dialout-owned port without a matching rule,
`sudo usermod -aG dialout "$USER"` needs logout/login. Do not run ROS as root.
If no serial port appears, check the cable and USB Type Serial firmware setting.

### 3. Extract this arm's factory calibration

Before starting the driver:

```bash
ros2 launch dental_bringup calibrate_robot.launch.py \
  robot_ip:="$ROBOT_IP" target_filename:="$UR_CALIB"
```

This sends no movement. Expect a saved YAML with `kinematics.hash`; stop with
Ctrl+C if the extractor stays open after saving. It refuses to overwrite a file:
reuse one only for the identified same arm, otherwise choose another session.
During main startup require **Calibration checked successfully**. A checksum
mismatch needs the correct arm file, not a changed verification flag.

### 4. Prepare the station configuration

Copy the previous verified jaw/tool/camera assembly settings. Existing session
files are preserved; the new workcell starts unverified:

```bash
/usr/bin/python3 - <<'PY'
import os, shutil, yaml
from pathlib import Path
lab=Path(os.environ['DENTAL_LAB_DIR'])
baseline=Path('calibration/lab_20261124_robot2')
for name in ['workcell.yaml','tool_geometry.yaml','perception.yaml']:
    destination=lab/name
    if destination.exists():
        print('Preserved:',destination)
        continue
    shutil.copy2(baseline/name,destination)
    if name=='workcell.yaml':
        data=yaml.safe_load(destination.read_text())
        data['dental_workcell']['ros__parameters'].update(profile='simulation',calibrated=False)
        destination.write_text(yaml.safe_dump(data,sort_keys=False))
    print('Prepared:',destination)
PY
```

This preserves previous assembly verification, not a changed mount/toothbrush.
The approved rehearsal retains the virtual 20 mm bristle extension. Check table
height/bounds, robot mounting height and safety planes for the new station.

### 5. Start everything without arm execution

Terminal 1:

```bash
dental_lab_launch allow_provisional_workcell:=true
```

Execution defaults to false. This starts driver, robot TF, workcell, wrist camera,
both perception nodes, targets, motion, supervisor, tool control, rack manager
and RViz. Startup sends no arm action. Press Play on the pendant. The scaled
trajectory controller may be inactive until the execution-enabled launch.

Terminal 2, sourced with the same environment:

```bash
ros2 node list
ros2 control list_controllers
ros2 topic echo /camera/camera/color/camera_info --once --field k
ros2 topic hz /camera/camera/color/image_raw --window 30
# Ctrl+C after several reports, then:
ros2 topic hz /camera/camera/aligned_depth_to_color/image_raw --window 30
```

Expect matching RGB/aligned-depth dimensions and rates near 15 Hz; stop monitors
with Ctrl+C. A specific RealSense can be selected with
`camera_serial:=_ACTUAL_SERIAL` on the launch command; the underscore follows the
[wrapper's convention](https://github.com/realsenseai/realsense-ros#parameters-that-cannot-be-changed-in-runtime).
Defaults use RGB 1280×720×15 and the restored native D435 depth resolution
848×480×15, High Accuracy preset 3, with sync/alignment on. Aligned depth output
still matches RGB. The emitter remains enabled at 150 with auto exposure and
gain 16; the spatial, temporal and hole-filling filters are disabled.
`depth_profile:=640x480x15` retains the last reduced-resolution lab setting for
comparison. Neither resolution nor preset tuning removes camera/robot frame bias.
The default `depth_preset:=high_accuracy` selects built-in preset 3 without adding
a JSON file. It raises stereo confidence requirements and can reduce valid-depth
coverage. `depth_preset:=keep` preserves existing advanced settings; selecting
`default` applies the SDK's default preset and does not restore an earlier custom
configuration. Presets are stereo tuning, not camera-to-robot calibration.
Do not loosen depth gates to hide alignment errors. Native temporal persistence
and hole filling remain disabled for the moving wrist camera.

The default and current `lab_20261125_armA`/`armB` workcells enable a translucent
3×3 m ceiling whose lower face is 0.90 m above the tabletop. This accounts for
wrist collision bodies above the 0.69 m overview camera. Pose requests retain a
start-centred ±180° window, with a tighter OMPL corridor only 15° beyond the
start/goal interval. Every transit caps each joint at 180° cumulative travel and
30° extra travel over its endpoint distance. Collision-checked direct joint paths
and nearby IK branches are compared with bounded OMPL alternatives. Survey keeps
the incoming camera heading, inspection keeps the overview heading, and docking
still uses the fixed rack orientation. The optional
`max_real_joint_excursion_rad` commissioning cap can narrow the window on hardware.

With an **empty arm**, and the tool removed or supported during bench tests:

```bash
ros2 service call /dental/tools/lock std_srvs/srv/SetBool '{data: false}'
ros2 service call /dental/tools/lock std_srvs/srv/SetBool '{data: true}'
ros2 service call /dental/tools/lock std_srvs/srv/SetBool '{data: false}'
ros2 service call /dental/tools/rack_clamp std_srvs/srv/SetBool '{data: true}'
ros2 topic echo /dental/tools/current --once
ros2 topic echo /dental/tools/attachment_state --once
```

Expect success for every service, current `none`, attachment `detached`. These
move servos only. Check the actual key direction. If the tool is removed/supported,
optionally test rack OPEN with `rack_clamp '{data: false}'`, then CLAMP true. Put
the tool back in the approved orientation and supported **3 mm above the rim
seat**; leave it CLAMPED. With the current spacer, the tool flange top is
116.6 mm above the rack base (111 mm for the original unextended rack).
ACKs alone do not prove movement, engagement or mechanical support.

### 6. Verify RViz alignment and perception

RViz includes MotionPlanning robot/scene geometry, **Live wrist depth**,
**Jaw localisation - ArUco**, **Tooth inspection - blemishes**,
**Tool rack - colour and geometry**, **Dental coordinate frames**, red **Dental blemishes**
and the cyan **Brush contact path**. The live cloud is
`/dental/perception/depth_cloud` (RGB8, Best Effort); keep the camera driver's
dense pointcloud disabled. These are separate cloud implementations.

Use safe pendant freedrive views, then release freedrive and settle. Check:

```bash
ros2 run tf2_ros tf2_echo tool0 camera_link
ros2 run tf2_ros tf2_echo tool0 dental_brush_tip
ros2 run tf2_ros tf2_echo base_link dental_model
```

Ctrl+C stops each monitor. Unchanged mounts give camera translation approximately
`[-0.01615,-0.09938,0.02493]` m and virtual tip `[-0.00985,0,0.2308]` m from tool0.
The pendant Base frame is not automatically `base_link`: use ROS TF. With the
jaw fixed, compare two settled views; its base-frame pose and raw depth alignment
should remain consistent. View-dependent shifts suggest extrinsics, wrong arm
calibration or image/TF timing, not a collision-mesh offset to tune by eye.

Viewed above with front/central teeth at the top, IDs are **1 top-left, 3 top-right,
0 bottom-left, 2 bottom-right**, tabs pointing up. Encoded squares are 56 mm,
raised 3 mm by the black disks. All markers move with the jaw. The mesh bottom
must lie on the table and crown outlines must cover the actual tooth tops/stain.

```bash
ros2 topic echo /dental/perception/jaw_tracking --once
ros2 topic echo /dental/workcell/jaw_stable --once
ros2 action send_goal /dental/perception/inspect \
  dental_interfaces/action/InspectTeeth '{region_id: ""}' --feedback
```

Repeat inspection three times with a known stain. Expect the same tooth, image
crosshair and red RViz finding. An empty finding list is not a clean-validation
test until a known stain is detected reliably. Fix lighting/depth or displaced
outlines at the station; a depth failure must not be interpreted as clean.

With the **whole rack and parked tool visible**:

```bash
ros2 service call /dental/workcell/acquire_rack_coarse std_srvs/srv/Trigger '{}'
ros2 service call /dental/workcell/acquire_rack std_srvs/srv/Trigger '{}'
ros2 topic echo /dental/workcell/rack_stable --once
ros2 run tf2_ros tf2_echo base_link tool_rack
```

The coarse call installs the temporary obstacle and supplies a search region.
Fine uses fresh RGB-D geometry within that region, so the rotated docking view
does not need another YOLO detection. The prior cannot authorise docking by itself;
the flange/rim and asymmetric lid must still pass the geometric checks.
Automated pickup surveys with the optical centre **0.40 m above the tabletop**.
Use `rack_survey_height_m:=0.40` at launch or
`ros2 param set /rack_manager rack_survey_height_m 0.40` before a new exchange
to configure it (accepted range 0.38–0.60 m). Fine needs a near-vertical view. Expect
`RACK FINE | parked flange`, aligned green flange/lid contours and motor +X arrow.
Green crosses show CAD screw positions; yellow learned points are diagnostic.
Before return, with the tool on the arm, the fit says `empty rim`. Fine acceptance
removes the coarse box and updates the rack, stored tool and TF together.

Overview defaults to optical centre `[0.5201,0.1445,0.6900]` m in `base_link`.
Both fixtures must fit its visible, reachable area. This camera cannot see an
entire 1.60×1.40 m table from that height; no whole-table search is implemented.
Adjust the session supervisor overview vector if the new station needs it.
While idle, moving a fixture as a rigid assembly should update its mesh/TF and
settle. Secure both fixtures before close movements.

After checking table/boundaries and alignment, stop terminal 1 with Ctrl+C.
Adjust the workcell if needed, then record its verification:

```bash
nano "$DENTAL_LAB_DIR/workcell.yaml"
/usr/bin/python3 - <<'PY'
import os,yaml
from pathlib import Path
p=Path(os.environ['DENTAL_LAB_DIR'])/'workcell.yaml'
data=yaml.safe_load(p.read_text())
data['dental_workcell']['ros__parameters'].update(profile='real',calibrated=True)
p.write_text(yaml.safe_dump(data,sort_keys=False))
PY
```

This flag records verification; it does not perform calibration. If the unchanged
assembly checks passed, copied jaw/tool verification settings are already usable.
Changed assemblies require their own verification before retaining those flags.

### 7. Enable execution; test pickup and return separately

Terminal 1:

```bash
dental_lab_launch allow_real_execution:=true
```

Press Play on External Control. Terminal 2:

```bash
ros2 control list_controllers
ros2 topic echo /io_and_status_controller/robot_program_running --once
ros2 action send_goal /dental/supervisor/run_cycle \
  dental_interfaces/action/RunCycle '{region_id: "", execute: false}' --feedback
```

Expect `scaled_joint_trajectory_controller` active and program-running true.
The plan-only request checks **overview only**, without moving the camera,
actuating tools or inspecting. Review the trajectory in RViz; this is not a
full-cycle dry run. Use the lab's initial commissioning speed-slider setting.

With the rack visible and arm empty:

```bash
ros2 service call /dental/workcell/acquire_rack_coarse std_srvs/srv/Trigger '{}'
# MOVES: survey/fine, empty insertion, key LOCK, rack OPEN, attached lift.
ros2 action send_goal /dental/tools/pick_tool \
  dental_interfaces/action/ChangeTool '{tool_id: "brush"}' --feedback
ros2 topic echo /dental/tools/attachment_state --once
# MOVES: fresh survey/fine, insertion, rack CLAMP, key UNLOCK, empty lift.
ros2 action send_goal /dental/tools/return_tool \
  dental_interfaces/action/ChangeTool '{tool_id: "brush"}' --feedback
ros2 topic echo /dental/tools/attachment_state --once
```

Expect `detached → attached → detached`, matching physical tool and RViz geometry.
Check engagement, retention, clearance and support. Standalone return ends above
the rack; the full cycle additionally homes. The rack stays CLAMPED between cycles.

### 8. Full cycle, repeatability and shutdown

Start empty, with the tool parked/clamped:

```bash
ros2 action send_goal /dental/supervisor/run_cycle \
  dental_interfaces/action/RunCycle '{region_id: "", execute: true}' --feedback
```

Expect overview → jaw and coarse rack acquisition → survey/fine → pickup
→ direct inspection/cleaning/reinspection → fresh rack survey/fine → CLAMP/key UNLOCK
→ empty withdrawal → overview/home. Run first with a clean jaw, expecting success
and zero treatment visits, then a known stain for correct-tooth rehearsal passes.
Rehearsal does not remove ink: after three visits an unresolved/ABORTED result
**with successful deposit** is expected. Repeat another goal to verify pickup
without manual reattachment. Real contact efficacy remains unverified.

For a short diagnostic capture in another sourced terminal:

```bash
ros2 bag record -o "$DENTAL_LAB_DIR/rack_rgbd_$(date +%H%M%S)" \
  /camera/camera/color/image_raw /camera/camera/color/camera_info \
  /camera/camera/aligned_depth_to_color/image_raw /tf /tf_static /joint_states \
  /dental/perception/rack_coarse_pose /dental/perception/rack_pose \
  /dental/perception/rack_overlay /dental/perception/localisation_overlay \
  /dental/perception/overlay /dental/workcell/jaw_pose /dental/workcell/rack_pose \
  /dental/tools/attachment_state /dental/tools/current
```

Raw recording is large and can affect laptop load; use short stationary captures
and stop recording before performance tests. Keep action results and launch
warnings. For rejection, check attachment/current, execution permissions,
`ros2 param get /supervisor workcell_calibrated` and the stated fault. Do not
raise depth/joint thresholds to bypass a busy, unknown or recovery state.

After a fault, use the pendant stop if needed, secure the physical tool first,
and restart only with the declared empty/parked state restored. Do not issue raw
ChangeTool actions behind the manager or confirm an unsecured attachment.
Opening USB can unlock the key; do not restart the controller while carrying a
tool. After normal deposit, stop recording and main launch with Ctrl+C, then use
the station's normal pendant shutdown procedure.
