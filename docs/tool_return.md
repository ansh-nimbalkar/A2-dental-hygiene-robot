# R11 tool pickup and return

Set `enable_tool_return:=true` to run the complete rack/cleaning cycle. It now
starts with an **empty arm and a tool parked/clamped in the rack**:

1. Overview → fresh keyed-edge jaw acquisition and coarse colour rack acquisition.
2. Hold the accepted jaw pose → survey above the rack → fresh colour/depth verification.
3. Empty key UNLOCK → rack OPEN → fixed-orientation axial empty insertion → rack CLAMP → key LOCK → rack OPEN → lift.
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

## Coloured edge localisation (default)

Both jaw and rack now use `colour_edges`; square-pad pose estimation has been
removed. Remove the previous pads when fitting the new strips. No YOLO model or
new camera calibration is needed. Existing intrinsics, camera-to-tool TF, support
height, tooth frames, docking clocking and supervisor cycle remain unchanged.
The four ArUco cards remain available for a separate camera verification test;
`jaw_localization:=aruco` is retained for that purpose.

### Rack placement

Follow the [upper-lid drawing](rack_edge_pattern.svg). Viewed from above with the
motor/CAD +X to the right and +Y up:

- Fit **5 mm green strips** along all four straight edges of the **105 × 112 mm
  upper lid**. Align each tape's outer edge flush with the lid edge.
- At the **upper-right (+X,+Y)** corner, replace both strip ends with a single-layer
  **orange L**, with **15 mm long, 5 mm wide arms**. Butt joins, no tape stacks.
- Keep the circular rim, entrance, gripper and seating faces clear. The raised rim
  or parked flange may hide the middle of the left strip. Leave that section clear
  where the flat lid ends; do not put tape on the raised rim or lower base.

### Jaw placement

Follow the [jaw placement drawing](jaw_edge_pattern.svg). Central/front teeth face
+Y (up in the drawing). The wide base section is **188 × 53.7 mm**; the narrow
+Y/−Y locating tabs are excluded from this rectangle.

- Fit **5 mm orange strips** along the four straight edges of the wide section,
  with the outer tape edge flush to the plate edge.
- At the **front-left (−X,+Y)** corner, replace the orange ends with a **green L**:
  **15 mm arms, 5 mm width**, one layer.
- Leave a **44 mm central gap in the front strip** (22 mm each side of centre)
  to clear the raised arch foot and front tab. Leave a **12 mm central gap at the
  rear tab**. Continue along the same straight edge; do not trace around tabs. Keep the teeth, arch and flat white reference areas
  clear; do not wrap tape up a tooth or around the plate side walls.

### Placement tolerance and detection behaviour

Aim for 5 mm width and 15 mm key arms. Offline tests cover 4–6 mm width, small
outer-edge inconsistencies and short glare gaps. Edge alignment determines the
pose; strip-centre spacing no longer does. Use flat matte tape. If using the
existing glossy tape, lightly and uniformly abrade a spare P400 sample first;
retain saturated colour and avoid grey/patchy sanding. The shared colour masks
include the observed cyan-green and red/pink shifts under the lab D435.

Each pose needs **at least three measured edge spans and its orientation L**.
One hidden edge is allowed. Wrong dimensions, conflicting outlines, missing keys
and coherent depth contradictions remain invalid. Depth never raises or tilts a
fixture off its configured support. Rack RGB provides the survey target; fresh
strip-interior depth is a consistency check, with no circular depth-fit requirement.
Jaw overview can acquire strong edge geometry with sparse depth. At close range,
three consistent independent white-base depth patches are required for
`inspection_ready`; an isolated fourth bad patch is excluded. Common depth bias
is diagnostic: at most 25 mm in overview and 12 mm at inspection. It does not
change TF or rewrite camera calibration. Crown-depth inspection retains its
separate checks.

Brief jaw edge occlusion holds the accepted scene until the existing **1.5 second**
watchdog expires. It sends no new pose, does not refresh the acquisition timestamp
and cannot authorise a fresh acquisition. Contradictory depth/ambiguous geometry
invalidates tracking. Stable reacquisition and the secured cycle snapshot remain
in place. A physical displacement requires new settled observations.
`JawTracking.edge_localisation=true` identifies edge counts in the existing
`marker_count` field; three spans suffice in edge mode, while ArUco acquisition
still requires its configured marker count.

### Offline and lab checks

```bash
source scripts/source_ros.sh --underlays-only
colcon build --symlink-install --packages-up-to dental_bringup
source scripts/source_ros.sh
build/dental_perception/vision_test
/usr/bin/python3 scripts/tests/rack_edges_test.py
```

The normal simulation launch now renders the jaw edge pattern:

```bash
ros2 launch dental_bringup simulation.launch.py \
  allow_fake_execution:=true enable_tool_return:=true
```

Use domain 96 in another sourced terminal for the usual RunCycle action. Fake
rack placement remains preset; the offline rack projection/callback tests exercise
its RGB edge detector. A normal full fake cycle therefore verifies new jaw edges
and existing tool exchange coordination, not physical rack perception accuracy.

At the next lab session, use the existing station-specific real launch with
`allow_real_execution:=false`. Both localisers default to `colour_edges`; remove
any old `jaw_localization:=colour` or `rack_localization:=colour` arguments. Keep
all existing camera/robot calibration inputs. Restart running nodes after this
build, since the tracking message has one new field.

RViz **Jaw localisation** and **Tool rack - colour and geometry** distinguish green
measured samples from projected CAD outlines; the entrance circle is a CAD
projection. Check several settled camera views with the jaw fixed, and the rack
empty and occupied. Projections should stay on the same physical boundaries.
Then test services at overview and the manually established close rack survey:

```bash
ros2 topic echo /dental/perception/jaw_tracking --once
ros2 topic echo /dental/workcell/jaw_stable --once
ros2 service call /dental/workcell/acquire_rack_coarse std_srvs/srv/Trigger '{}'
ros2 service call /dental/workcell/acquire_rack std_srvs/srv/Trigger '{}'
ros2 topic echo /dental/workcell/rack_stable --once
```

The services send no motion or servo commands. Verify projections and repeatable
localisation before enabling tool insertion or contact. Synthetic tests exercise
software behaviour, not measured physical accuracy.

## Fixture support and close-view refinement


**Mousepad.** Measure width, length, loaded thickness, centre XY and yaw in
`base_link`. Put both fixtures fully on one flat pad. In your lab `workcell.yaml`,
append `fixture_mat` to `dental_workcell.ros__parameters.object_ids` and add
a box under `objects`. This **simulation example** shows a 600 × 700 × 3 mm pad
on a table whose top is Z = 0. Replace the dimensions and pose with the lab measurements.

```yaml
fixture_mat:
  enabled: true
  geometry_type: box
  dimensions_m: [0.60, 0.70, 0.003]
  position_m: [0.50, -0.05, 0.0015]
  orientation_xyzw: [0.0, 0.0, 0.0, 1.0]
```

Use centre Z = tabletop top + half the loaded thickness. For yaw θ use
`[0, 0, sin(θ/2), cos(θ/2)]`. Integrated bringup uses the box top for both
localisers and both fixtures' starting heights. MoveIt displays the pad, and
live jaw/rack footprint checks use its edges. For a separate perception-only
launch, pass `table_height_m:=<pad top in base_link metres>`.
The current lab profiles use the bare table. Thin double-sided tape is also
suitable when its installed height is negligible. If a soft pad rocks or tilts
under the tool, use the rigid setup.

The supervisor holds the settled overview jaw while acquiring the rack and
picking up the tool. After moving above the jaw it publishes
`REFINING_JAW_AT_INSPECTION`, unlocks localisation and waits for three newly
settled close-view observations. `JawTracking.inspection_ready` must be true
before the scene is locked again and tooth inspection/treatment proceeds.
Settling requires three poses agreeing with the newest sample from a window of
five, spanning at least 0.8 seconds. Invalid geometry or stale input still clears
acquisition. Inspection's base-depth datum likewise requires three coherent
patches; one isolated bad patch is excluded, while a two-versus-two disagreement
is rejected. The common close-view depth-bias limit is 12 mm.
The scalar inspection base datum uses the midpoint median of its already-coherent
patch estimates, avoiding an upward depth-step bias when four patches straddle
two quantised values. Patch outlier/coherence limits remain unchanged.
Inspection also checks whether the raised crowns share a different stereo-depth
bias from the flat base. A crown datum needs at least three separated crowns
spanning 20 mm, a 60% majority of the requested teeth and a coherent depth fit.
Sparse crown evidence retains the 6 mm base-difference limit (or less with a
tighter configured tolerance). Dense, spatially distributed crowns may use the
existing 7.5 mm outer height band when establishing the shared datum, avoiding a
6 mm threshold cliff from differential stereo bias. The 9 mm lower arch support must
not become a crown datum. Normal-depth tolerance and stability gates remain in place. This shared datum affects
depth validation only: tooth TFs, raw cloud and CAD brush targets remain fixed.
The inspection overlay reports both base and crown datums and their support counts.
After that independent jaw-base validation, inspection classifies every requested
tooth in RGB first. Visibly clean teeth need no crown depth returns. Missing or
noisy depth on an unrelated clean tooth therefore does not stop cleaning. RGB
visibility, image resolution, brightness and ambiguous-shadow checks still apply.
This clean result relies on the registered rigid CAD model; it is not an
independent depth confirmation of each physical tooth.

Only teeth with detected black blemishes need local depth validation. At least
six measured bright crown samples must agree with the closer of the independently
validated base or optional shared crown datum, within the existing 4 mm target
tolerance. They must represent at least half of that tooth's valid crown returns.
No percentage of projected image area, convex hull, or depth directly through the
ink is required. A single requested tooth uses the same rule. Every blemished
tooth is validated before its findings are published, not only the first one.

The independent 7.5 mm base-relative guard still rejects the CAD arch support
9 mm below a target crown. Depth-spread, temporal agreement and contradictory
ink-depth checks remain. Surface/ink comparisons allow 0.01 mm projection-boundary
roundoff. A blemished tooth with no usable depth still fails; unrelated teeth
cannot supply its samples. Raw depth, calibration, tooth TFs and CAD brush targets
are not altered or filled. Inspection without a jaw-base reference retains its
previous per-tooth depth-density requirement.

RViz's tooth inspection image draws blue/cyan dots at measured target-depth
samples and reports `depth targets N` and `RGB clean N`. Green crown outlines are
projected CAD, not measured boundaries. Depth failures identify the affected
target tooth, measured/required counts and base/crown offsets.
Repeat standalone inspection with a known stain before enabling an approach.
The deterministic offline check is:

```bash
build/dental_perception/vision_test --gtest_filter='InspectionTest.*:CrownReferenceTest.*'
```

These tests verify noisy/sparse-depth handling and rejection cases. They do not
prove physical camera-to-crown alignment; misaligned outlines require localisation
verification rather than increasing the depth tolerance.
A close-view failure stops the cycle at the inspection position. The stage
change adds no near-tooth motion. Live localisation resumes between cycles.

### Image-time transforms and delayed TF

Inspection now uses the same fresh-frame selection policy as C++ jaw localisation.
It selects the newest registered RGB-D pair whose **exact exposure-time** camera
and tooth/jaw transforms are available. If the newest pair is ahead of the TF
stream, an earlier fresh pair can be selected. Both RGB and depth exposures need
their own transforms; depth skew remains at most 50 ms and image age below 0.7 s.
CameraInfo may retain its factory timestamp, but its optical frame and dimensions
must match. Intrinsics and camera-to-tool calibration are reused unchanged.

The three-frame batch stores those measured transforms for stationarity checks,
tooth projection and findings. It does not query a newer camera pose afterwards.
Selection makes no blocking TF waits while holding the image queue mutex and
never substitutes a latest/time-zero robot transform. Stationarity limits remain
0.25 mm translation and 0.001 rad rotation during the batch.

`InspectTeeth` may report `WAITING_FOR_EXPOSURE_TIME_TF` while the driver catches up.
The existing six-second collection deadline and fresh-batch supervisor retries
remain bounded. If input never becomes ready, the error reports the captured pair
count and the missing TF/registration condition. No finding or approach is produced
from stale data. Cancellation remains available during that wait.

Offline selection tests and the synthetic delayed-TF regression:

```bash
build/dental_perception/vision_test --gtest_filter='RgbdSelection.*'
/usr/bin/python3 scripts/tests/perception_workflow.py --domain-id 98
```

The workflow test uses a stationary synthetic camera with 300 ms delayed delivery
of the original robot-transform timestamps, then a TF outage and cancellation.
Normal simulation/lab launch commands require no new arguments. Long TF delays,
clock disagreement or stopped robot state publication still require fixing the
underlying driver/time source rather than increasing image age limits.

**Commissioning.** Start the real workflow with execution disabled. In RViz,
check the keyed edges against the physical strips and compare the tooth outlines with
the actual crowns. With the jaw stationary, acquire it from two wrist views,
check the pose agrees within about 2 mm and 1°, then translate and rotate the
jaw while idle and check it settles again. One obscured edge may retain acquisition;
cover the orientation key and verify that no fresh acquisition is accepted. With only the rack in
view the jaw must stay invalid. Confirm rack acquisition with both fixtures visible.
Once these checks and standalone inspection pass, set `jaw_tape_layout_verified: true` under `perception.ros__parameters` in this lab's perception YAML and
relaunch. Keep the existing motion and contact permissions for the test.
For the previously commissioned printed cards, use `jaw_localization:=aruco`.

## Geometry and state

The current rack has a confirmed **5.6 mm internal spacer between its base plate
and upper body**. `upper_extension_m` in `rack.yaml` raises the entire upper body,
including lid/fasteners, entrance and docking targets once, while
the CAD base remains on the bare table. Current lid/entrance/flange-top heights
are 74.4/105.6/116.6 mm. Seated EE origin is 192.6 mm; parked/release origin is
195.6 mm with the existing 3 mm clearance. Perception, overlays, manager and
Cartesian motion checks read this correction. The single MoveIt mesh uses the spacer-inclusive
`docs/tool_rack1_with_spacer.stl` at its original datum. The virtual bristle tip
is 11.6 mm above the support at the seat and 14.6 mm at release. Rack survey,
pickup and return share the same support plane as the jaw.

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
  For an attached-start recovery (`pickup_before_cleaning:=false`) after
  restarting tool control, keep the arm stationary and physically support the
  tool. Initialise the existing controller with
  `ros2 service call /dental/tools/lock std_srvs/srv/SetBool '{data: true}'`.
  Require `success: true` and verify the key is locked before removing support
  or starting arm motion. This opens USB and commands LOCK without opening the
  rack. An `initial_tool=brush` software state alone does not open the port.
- Pickup unlocks the empty key and opens the rack for compliant insertion. After
  full insertion succeeds, the existing tool-control action clamps the rack,
  locks the key, then opens the rack for withdrawal. Return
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

Offline tests verify software behaviour. Live camera/hand-eye alignment, colour
detection of the parked tool, gripper support and key engagement need physical
verification. Contact brushing uses the measured 10 mm bristle extension and
a stroke plane 4 mm outwards from the nominal tooth surface. This is a local
brushing adjustment; the TCP, docking geometry and tooth TFs are unchanged.
The default zero force cutoff disables wrench-baseline capture and force monitoring.
It still requires explicit real-contact permission. Servo ACKs are not engagement sensing.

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
    rack_localization:=colour_edges tool_serial_port:=auto \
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
baseline=Path('calibration/lab_20261126_armA')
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
The physical bristles extend 10 mm beyond the CAD tool end. Check table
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
wrist collision bodies above the captured 0.572 m overview camera. Pose requests retain a
start-centred ±180° window, with a tighter OMPL corridor only 15° beyond the
start/goal interval. Every transit caps each joint at 180° cumulative travel and
30° extra travel over its endpoint distance. Collision-checked direct joint paths
and nearby IK branches are compared with bounded OMPL alternatives. Survey keeps
the incoming camera heading. Inspection aligns the image width with the jaw's
long axis and selects the nearer of the two equivalent headings from the current
camera orientation. Treatment keeps that selected direction through close-view
refinement so the approach does not add a half-turn. Docking still uses the fixed rack orientation. The optional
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

Optional quick camera/robot consistency check, with the workflow and wrist camera
already running and arm execution disabled:

```bash
ros2 launch dental_bringup verify_camera.launch.py \
  output:="$DENTAL_LAB_DIR/camera_check.json"
```

Lay the four original IDs 0–3 flat and fixed on the table, clear of the fixtures.
The encoded black square is 56 mm; the 83 mm backing is not the marker dimension.
No measured card-to-card layout is needed. Use the existing 1280 x 720 RGB stream.
With an empty arm, use freedrive to keep at least three of the same cards visible
in three settled views: a central view, a lateral shift of at least 40 mm and a
slightly tilted view (10–15 degrees), re-aimed to keep the cards centred. Release
freedrive and settle for two seconds in each view; capture is automatic after
ten fresh exposures. The cards and camera mounting must stay fixed throughout.
The tool sends no robot or servo commands. It exits after sufficient diverse
views, six captured views or the three-minute timeout. It never changes TF,
factory calibration, intrinsics, depth or the workflow's verification flags.

The separate JSON reports `geometry_status` (a 5 mm multi-view repeatability
guide), `depth_status` and per-marker shifts. `inconclusive` means missing views,
shared IDs or tilt/translation diversity. `recheck` can indicate marker print/
corner quality, camera/robot timing or a mount/calibration mismatch; it does not
identify which one. A consistent result does not certify absolute base position,
tooth alignment or the brush TCP. Depth bias is diagnostic and never applied as
a correction. This optional report does not gate the normal workflow.
Add an RViz Image display for `/dental/verification/camera_overlay` to see its
detected cards, then remove the cards and resume the fixture checks below.

RViz includes MotionPlanning robot/scene geometry, **Live wrist depth**,
**Jaw localisation**, **Tooth inspection - blemishes**,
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
`[-0.01615,-0.09938,0.02493]` m and measured-length tip `[-0.00985,0,0.2208]` m from tool0.
The pendant Base frame is not automatically `base_link`: use ROS TF. With the
jaw fixed, compare two settled views; its base-frame pose and raw depth alignment
should remain consistent. View-dependent shifts suggest extrinsics, wrong arm
calibration or image/TF timing, not a collision-mesh offset to tune by eye.

With jaw edges, measured edge spans and the keyed CAD outline should follow the
wide white plate; the tooth overlay should follow the actual crowns. Use the placement and
commissioning checks above before enabling the full cycle.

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

The coarse call installs a temporary obstacle and supplies the rack search region.
At the close survey, check the fresh tape fit and its projected entrance against
the actual rack. Registered depth verifies height where available.
Automated pickup surveys with the optical centre **0.40 m above the tabletop**.
Use `rack_survey_height_m:=0.40` at launch or
`ros2 param set /rack_manager rack_survey_height_m 0.40` before a new exchange
to configure it (accepted range 0.38–0.60 m). Fine needs a near-vertical view. In edge mode expect
`RACK FINE | edges`, the supported edge count, metric fit, depth status, a projected CAD
circle and motor +X arrow. Fine acceptance
removes the coarse box and updates the rack, stored tool and TF together.

Overview defaults to optical centre `[0.523924,0.236293,0.571897]` m in `base_link`.
The saved `overview_orientation_xyzw` reproduces the optical orientation captured
on 2026-11-26. Localisation searches the full image; both fixtures' edge patterns and
required geometry must remain visible within the reachable area. Adjust the
session supervisor overview pose if a new station needs a different view.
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

Set `jaw_tape_layout_verified: true` in the session perception YAML after completing
the [jaw tape alignment checks](#coloured-edge-localisation-default). The
supervisor reads this value on relaunch. Older printed-card verification applies
only when starting with `jaw_localization:=aruco`.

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
# MOVES: survey/fine, rack OPEN, empty insertion, rack CLAMP, key LOCK, rack OPEN, attached lift.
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

After a fault, use the pendant stop if needed and secure the physical tool first.
The procedures below let the operator restore the declared physical tool state
without restarting the workflow. Do not issue raw ChangeTool actions behind the
manager or confirm an unsecured attachment.
Opening USB can unlock the key; do not restart the controller while carrying a
tool. After normal deposit, stop recording and main launch with Ctrl+C, then use
the station's normal pendant shutdown procedure.

### Repeatable procedures and cancellation

Rebuild and restart the workflow once after updating `RunCycle.action`; subsequent
procedure changes need no restart. All commands use the same sourced lab environment.
Each explicit procedure is the operator's confirmation of its starting physical
tool state. Software adoption updates attachment TF/collision geometry without
opening USB or moving servos. Execution, calibration and contact guards remain active.

```bash
# Empty arm; tool parked and clamped: pick up, clean, deposit, overview.
ros2 action send_goal /dental/supervisor/run_cycle \
  dental_interfaces/action/RunCycle \
  '{region_id: "", execute: true, procedure: "dock_clean_undock"}' --feedback

# Tool physically attached: clean, deposit, overview.
ros2 action send_goal /dental/supervisor/run_cycle \
  dental_interfaces/action/RunCycle \
  '{region_id: "", execute: true, procedure: "clean_undock"}' --feedback

# Tool physically attached: clean only, retain tool at inspection.
ros2 action send_goal /dental/supervisor/run_cycle \
  dental_interfaces/action/RunCycle \
  '{region_id: "", execute: true, procedure: "clean_only"}' --feedback
```

An omitted/empty procedure preserves the configured startup behaviour and tool
checks. Explicit procedures replace only the initial attachment check. After a
new tool-controller process starts with a manually attached tool, support it and
initialise LOCK as described above. `clean_undock` checks `/dental/tools/serial_ready`
before moving, so a cold USB connection cannot unexpectedly unlock a carried tool
at the end of cleaning. Normal empty-arm pickup initialises USB itself.

To enable actual contact, relaunch using the same verified station profile:

```bash
dental_lab_launch allow_real_execution:=true \
  treatment_mode:=brush allow_real_contact_execution:=true
ros2 param get /motion brushing.maximum_force_n
ros2 param get /motion brushing.surface_offset_m
ros2 run tf2_ros tf2_echo tool0 dental_brush_tip
```

Expect `brushing.maximum_force_n` to be `0.0` and TCP translation
`[-0.00985, 0, 0.2208]` m for the unchanged mount. Bristles extend 10 mm beyond the
CAD tool end. Contact uses a +/-2.5 mm, ten-cycle stroke capped at 35 mm/s,
with acceleration scaling 0.35. `brushing.surface_offset_m=0.004` raises the
stroke 4 mm along the outward tooth normal, without changing the initial or
return hover. Rehearsal stays at +10 mm. The side-to-side range is clipped to
the existing crown bounds; approach/retract stay at 3 mm/s. Keep the jaw fixed
with thin double-sided tape.
No wrench topic or baseline is required in this position-controlled mode. Contact
force is not measured or limited by this mode; it depends on actual alignment and
bristle deflection. Collision checks, joint limits, cancellation and real execution
permissions remain active. A positive `brushing.maximum_force_n` explicitly restores
the optional baseline-relative force guard and its fresh/stable wrench requirement.

Press **Ctrl+C in the accepted send-goal terminal** to cancel. Alternatively:

```bash
ros2 service call /dental/supervisor/run_cycle/_action/cancel_goal \
  action_msgs/srv/CancelGoal '{}'
```

Cancellation requests a stop of the active MoveIt motion and prevents subsequent
waypoints/servo operations. A servo command already sent must finish its ACK;
there is no firmware stop command for that atomic operation. No automatic retract
is requested after cancellation. This is a software cancellation, not the pendant
stop. Wait for the terminal CANCELED result and verify the arm is stationary.

Rack transits allow one fresh plan after a trajectory is rejected before planning
completion and before any execution. Controller/preflight faults and close
insertions are not retried. Both attempts enforce the existing collision and
joint-travel limits.
Rack surveys use `planning_mode=view` to compare both equivalent image headings
at the same optical centre and height before executing the cheaper feasible path.
Jaw inspection does the same and saves the executed pose for repeat visits.
Docking clocking and the taught overview orientation remain fixed. Camera body,
plate and receiver-stack geometry participate in normal collision checks.

Rack return still needs three fresh fine poses agreeing within the existing
1 mm XY spread limit. A shifted rack may be reacquired after it settles; it is
not forced back to its original coordinates. Secure the rack to avoid movement
during engagement. Occupied and empty racks use the same colour-edge calibration.
The orange orientation-key mask additionally rejects low red/green-contrast
wood grain that can otherwise connect to the tape and invalidate its contour.
Metric fit, orientation, ambiguity and exposure-time TF checks are unchanged.
Acquisition timeouts now include pose count/spread, any pose rejection, and the
recent detector reason from `/dental/perception/rack_status`. Stale-frame errors
also report image age and, when applicable, processing time; their age limits
are unchanged. Run builds and heavy simulation tests between physical cycles.

If brushing was dispatched, physically clear the brush from the tooth before
acknowledging recovery:

```bash
ros2 service call /dental/supervisor/reset_after_stop std_srvs/srv/Trigger '{}'
```

The service checks stationary joints and refuses an active motion. It sends no
movement, clears the contact-recovery latch and allows a newly prepared procedure
on the same running nodes. It cannot verify physical clearance for the operator.
If cancellation interrupted a tool exchange, support and manually restore a known
physical tool state before selecting the matching procedure.

### Continuous cycles with a three-second overview pause

Repeat mode is off by default. After updating/restarting the supervisor once,
enable it with `repeat_cycles:=true` on the existing real/fake workflow launch,
or set it while idle and send the usual full-cycle goal:

```bash
ros2 param set /supervisor repeat_cycles true
ros2 action send_goal /dental/supervisor/run_cycle \
  dental_interfaces/action/RunCycle \
  '{region_id: "", execute: true, procedure: "dock_clean_undock"}' --feedback
```

The action stays active across cycles. At overview, with the tool deposited and
the jaw unlocked for live localisation, feedback reports `CYCLE_COMPLETE_N` and
`WAITING_AT_OVERVIEW`. The arm stays still for three seconds, then reports
`STARTING_CYCLE_N` and repeats the full pickup, cleaning, return and overview
sequence. No jaw/rack movement, visibility-loss event or operator confirmation
is required. The pause uses wall time and does not depend on camera updates.

Every new cycle still reacquires both fixtures normally; freshness, geometry,
collision and tool-state checks remain active. No motion/servo requests are
issued during the pause. The robot restarts automatically after three seconds:
pause/cancel before reaching into the workspace, and secure fixtures for active
cycles. Real execution/calibration/contact permissions remain required.

Normal unresolved blemishes after the attempt limit still deposit the tool and
repeat after the overview pause. An active-cycle motion, inspection or tool
fault stops the action; it is not retried forever. Automatic repeats verify the
tool remains parked/detached instead of adopting an assumed tool state again.
`treated_count` remains a per-cycle pass count; the completion phase identifies
the cycle number. Repeat mode requires a complete pickup/return procedure;
`clean_only` and `clean_undock` retain their single-cycle use with repeat disabled.

To finish the current cycle, return to overview and end the repeating action:

```bash
ros2 param set /supervisor repeat_cycles false
```

During the overview pause, that command ends the action without motion.
Ctrl+C in the accepted send-goal terminal, or the existing cancel service above,
cancels immediately using the established stop/recovery behaviour. Enabling
repeat again requires a new explicit RunCycle goal. Changing treatment mode
while armed stops repeat; send a new goal for the new treatment mode.

### Optional RGB/CAD mode without depth rejection

`depth_verification` defaults to `true`, preserving the tested depth checks.
For the coloured-edge workflow, add `depth_verification:=false` to the existing
`dental_bringup` real/fake workflow launch (or the `dental_demo_launch` shortcut).
This forwards the same option to jaw/teeth and rack perception. Restart updated
nodes once with the tool parked before using the new option.

While idle, the installed nodes can also switch without relaunching:

```bash
ros2 param set /perception depth_verification false
ros2 param set /rack_perception depth_verification false
```

Set both back to `true` to restore validation. Inspection snapshots its mode at
action start, so change modes before sending a cycle. In RGB/CAD mode:

- Jaw and tooth inspection need fresh RGB/CameraInfo and RGB image-time robot
  transforms, not a depth stream, depth timestamp or RGB/depth synchronisation.
- Keyed jaw edges, white base support, table height, stability and close-view
  geometry still apply; depth no longer gates inspection readiness.
- RGB stains intersect the existing tooth CAD planes. Missing, inconsistent or
  contradictory base/crown/stain depth cannot reject the inspection or move TCPs.
- Rack coloured-edge poses retain colour/CAD geometry, orientation and stability
  checks; depth cannot veto an accepted fit. Legacy YOLO remains depth-dependent.
- The original depth stream/cloud remains available for RViz when present.
  Overlays identify `DEPTH OFF`; no depth is fabricated or filled.

Camera/robot calibration, fixed support heights, crown boundaries, collision and
joint checks, docking heights, brush offsets and cancellation are unchanged.
This mode trusts calibrated RGB/CAD geometry instead of independently checking
its height with depth. A genuine **RGB exposure-time TF** failure still prevents
localisation: it is not a depth error, and using the latest transform while the
wrist moves would misplace the fixtures. Existing selection of an earlier fresh
image with an available exact TF remains active.

Offline full-cycle check with no published depth images:

```bash
/usr/bin/python3 scripts/tests/perception_workflow.py \
  --moveit --tool-return --brushing --rgb-only --domain-id 97
```

### Brush heading follows the individual tooth

`/supervisor` parameter `align_brush_to_tooth` defaults to `false`, preserving
the verified jaw-wide heading. Opt in while idle with
`ros2 param set /supervisor align_brush_to_tooth true` for brushing/rehearsal.
At the approach waypoint, brush-tip X is made parallel to the
target tooth frame's X axis (the existing side-to-side stroke axis), projected
onto the measured surface plane. Bristles continue to face the crown. Of the
two parallel headings, the nearer full rotation is chosen from the current
brush pose, avoiding an unnecessary half-turn. Heading remains fixed throughout
the Cartesian descent, stroke and retraction; no twisting is added at contact.
The TCP, 4 mm stroke offset, speed/range, perception and rack docking orientation
are unchanged. Set `align_brush_to_tooth=false` to retain the earlier jaw-wide
heading. Non-contact-only treatment retains its existing heading.

Offline checks (isolated fake hardware only):

```bash
build/dental_supervisor/tooth_orientation_test
/usr/bin/python3 scripts/tests/perception_workflow.py \
  --moveit --tool-return --repeat-cycles --domain-id 97
/usr/bin/python3 scripts/tests/perception_workflow.py \
  --moveit --brushing --position-only --domain-id 96
```
