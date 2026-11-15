# CHANGES: core node rewrite (16 Nov 2026)

Overnight rewrite of the four core nodes in this local copy. No git operations
were run. Every changed file has its previous version next to it as
`<file>.orig`; delete the `.orig` files (or do not `git add` them) once you are
happy. Nothing was compiled here: there is no ROS install in the environment
this was written in, so the first `colcon build` in your VM is the real check.

## Files changed

| File | Change |
| --- | --- |
| `src/dental_perception/src/perception_node.cpp` | Full InspectTeeth implementation |
| `src/dental_supervisor/src/supervisor_node.cpp` | RunCycle implemented; MoveToPose forwarding unchanged |
| `src/dental_target_manager/src/target_manager_node.cpp` | Full selection + TF2 implementation |
| `src/dental_target_manager/CMakeLists.txt`, `package.xml` | Added `geometry_msgs`, `tf2`, `tf2_ros`, `tf2_geometry_msgs`, `visualization_msgs` |
| `src/dental_motion/src/motion_node.cpp` | TreatTarget draft; MoveIt init moved into `init_move_group()` (same code, now shared) |

Untouched as instructed: `dental_interfaces`, `workcell_node`, `tool_control_node`.
`dental_perception` and `dental_supervisor` build files needed no change (your
step 1 commit already added the perception dependencies). The motion node uses
Eigen through `moveit_core`, so its build files are also unchanged.

Spec references below: **3.1.1** computer vision, **3.1.2** custom end
effector, **3.1.3** visualisation, **3.1.4** closed loop, **3.3** safety
planes, plus **PH n** = acceptance criterion n in `PERCEPTION_HANDOFF.md` and
**ARCH** = the contracts in `ROS2_ARCHITECTURE.md`.

---

## 1. perception_node.cpp

Written as a continuation of your 3a–c version: your code is kept word for
word (`pair_is_usable`, the 2 s status timer, the goal checks, `busy_`, the
detached thread), new members are grouped under step comments, and the
helpers follow the 3d/3e plan (`publish_phase`, `finish_failed`,
`wait_for_fresh_pair`, phases STARTING / WAITING_FOR_FRAMES / FRAMES_RECEIVED).

| Step | What it does | Spec | Course |
| --- | --- | --- | --- |
| 3d | `publish_phase`, `finish_failed` (CANCELED vs ABORTED, never publishes, releases `busy_`) | PH 6, PH 7 | Lecture 2 actions |
| 3e | `data_mutex_` in callbacks/timer; `wait_for_fresh_pair` waits for a usable pair newer than the request, inside `rgb_depth_tolerance_s` | PH 2, PH 7 | Lecture 2 threads |
| 3f | Cancel accepted, checked between stages | PH 6 | Lecture 2 |
| 4 | TF2 lookup of every tooth frame in the camera frame at capture time; nearest tooth within 10 mm gives `tooth_id`; `region_id` filters by tooth | ARCH, PH 5 | Lecture 2, Lab 2 |
| 5 | HSV `inRange` (red wrap-around), valid-depth mask, morphological open, contours, area filter | 3.1.1, PH 3 | Lecture 3, Lab 3 |
| 6 | Moments centroid, median blob depth, pinhole deprojection, PCA plane normal with a depth gate | PH 4 | Lecture 5 |
| 7 | `DentalFindingArray` with the colour image header, published only on success, same data in the result, plus `/dental/perception/debug_image` | PH 3, ARCH, 3.1.3 | Lecture 5 custom messages |

### Verification done on perception (16 Nov, 01:20–02:00)

No ROS here, so the node was compiled against the real OpenCV with stand-in
ROS headers that copy the Humble signatures, and run on synthetic RGB-D data.

- Strict compile (`-Wall -Wextra -Wpedantic -Wshadow -Wconversion`): no warnings.
- 40 behaviour checks pass: goal accept/reject, busy flag, all `pair_is_usable`
  failures, blob detection, red wrap-around, small-speck and no-depth
  rejection, exact 3D position (0.0 mm error on clean data), tilted-plane
  normal, rgb8 + 16UC1 and 32FC1 paths, tooth labelling, region filter,
  stale frame abort, time-gap abort, cancel, region without TF, clean jaw
  publishes an empty array, nothing published on failure, phases in order.
- ThreadSanitizer run (camera, timer and inspection threads together):
  no data races, 20/20 inspections correct.
- Noise test (1.5 mm noise, 1 mm depth steps, 5 % holes): position within
  0.8 mm.

**Bug found and fixed by this verification:** the first version fitted the
normal over a 7 px window with a 1 cm depth gate. On a 6 mm crown with gum
8 mm behind it, the gum points entered the fit and the normal was 70–90°
wrong. Now:
- `normal_depth_gate_m` (4 mm) keeps other surfaces out and the window is
  10 px; the fitted normal is about 17° average, 26° worst on that scene,
  which is the limit of a D435 on a 9 px wide crown.
- When a finding is matched to a tooth, its normal is that tooth frame's +Z
  axis (the CAD crown normal, from the same TF lookup), which is exact as long
  as the jaw is where the workcell says.

The real camera can still differ from these tests (lighting, reflections on
the printed jaw, colour of the actual plaque), so the lab checks below still
matter.

## 2. supervisor_node.cpp

MoveToPose forwarding (Ansh's code) is unchanged apart from sharing `busy_`
with RunCycle, so a manual move and a cycle can never overlap.

| Section | What it does | Spec | Course |
| --- | --- | --- | --- |
| Parameters | tool id, `request_tool_change`, `max_treatments`, inspection pose, per-stage timeouts | — | Lecture 1 |
| Clients + target subscription | InspectTeeth, TreatTarget, ChangeTool, MoveToPose clients; latest `/dental/targets/selected` under a mutex | ARCH | Lecture 2 |
| RunCycle goal callback | Region check, all needed servers ready, busy check | — | Lecture 2 |
| `call_action<ActionT>` | One template that sends a child goal, waits on the result from the cycle thread, cancels the child on cycle cancel or timeout | — | Lecture 2 actions, templates |
| `inspect` | Move to inspection pose (plan-only if execution is disabled), clear any old target, InspectTeeth | 3.1.1 | — |
| `wait_for_target` | Waits for a target whose stamp equals the inspection's stamp | ARCH | — |
| `run_cycle` | inspect → select → treat → reinspect until clean or `max_treatments`; dry-run stops after one planned treatment | **3.1.4 closed loop** | Lecture 2 |

How the closed loop works: every pass re-measures the jaw, so if the jaw is
moved or a deposit survives brushing, the next target comes from the new
measurement. That is the demonstrable closed-loop behaviour for the marking
rubric ("if the drop-off location is moved, the robot must still succeed").

Feedback phases: CHANGING_TOOL, MOVING_TO_INSPECTION_POSE, INSPECTING,
SELECTING_TARGET, TREATING, REINSPECTING, each with `treated_count`.

### Verification done on the supervisor (16 Nov)

Same method as perception: strict compile against stand-in Humble headers,
then 28 scripted scenarios with fake perception, motion and tool servers.
Ansh's code is kept: 184 of his 189 lines are unchanged, and the other five
are the RunCycle placeholder and one comment.

- Strict compile: no warnings.
- Goal checks: bad region, perception or treat server down, busy (including
  a manual MoveToPose during a cycle) are all rejected.
- Cycles: clean jaw; one deposit cleaned; **closed loop**, where the second
  brushing follows the re-measured position after the jaw moved; uncleanable
  deposit stops at 5; dry run plans once with `execute=false`.
- Failures: no target from the target manager, a target from an older
  inspection, perception abort, treat rejection, child timeout (child is
  cancelled), cancel during TREATING (child cancelled, cycle CANCELED).
- Tool change runs first when `request_tool_change` is on.
- Ansh's MoveToPose forwarding still succeeds and releases `busy_`.
- ThreadSanitizer over all scenarios: no data races.

## 3. target_manager_node.cpp

| Section | What it does | Spec | Course |
| --- | --- | --- | --- |
| Parameters | base frame, `min_confidence`, TF timeout, workspace box, `min_normal_z` | 3.3 | Lecture 1 |
| `valid_measurement` | Confidence threshold, finite values, unit normal | ARCH | — |
| `on_findings` | One TF2 lookup at the capture stamp, `doTransform` on the point (full transform) and the normal (rotation only), renormalise, check, keep the most confident | ARCH ("both transformed") | Lecture 2, Lab 2 |
| `reachable` | Inside the jaw workspace box, normal not facing the table | 3.3 | MoveIt Tips and Tricks (safety planes) |
| Publish | `DentalTarget` with the findings stamp and `base_link`; nothing published if every finding fails | ARCH | — |
| `publish_marker` | Arrow on `/dental/targets/marker` showing the approach direction | 3.1.3 | Lecture 2 RViz |

### Verification done on the target manager (16 Nov)

- Ansh's original lines restored where only type names had changed: 29 of
  his 36 lines are unchanged; the other 7 are the TODO and "scaffold ready"
  placeholders. Two float-conversion warnings in the marker colour were fixed.
- 12 checks with a camera 0.5 m above the jaw looking straight down (answers
  worked out by hand): point transformed to (0.57, −0.01, 0.03), the normal
  only rotated (optical −Z → base +Z), stamp and ids carried through, marker
  arrow 3 cm long, highest confidence chosen, and six kinds of invalid finding
  rejected (low confidence, non-unit normal, NaN, below the table, outside
  the box, facing the table). A near-unit normal is renormalised, and side
  faces are allowed.

## 4. motion_node.cpp (TreatTarget draft)

| Section | What it does | Spec | Course |
| --- | --- | --- | --- |
| `treat_*` parameters | TCP offset, approach stand-off, press depth, stroke length/count, speed scales, joint guard, contact collision switch, known tools | 3.1.2 | Lecture 1 |
| TreatTarget goal callback | Known tool, valid target, shared busy flag | ARCH | Lecture 2 |
| `init_move_group` | Ansh's lazy MoveIt setup moved out of `plan_pose` so both actions share it | — | Lecture 2 MoveIt |
| Brush pose | Tool +Z = −normal, tool +X = base X projected onto the surface; flange pose = tip − offset × tool Z (Eigen) | 3.1.2 | Lecture 2 quaternions |
| Approach | OMPL via the existing `set_seeded_joint_target` | 3.3 | Lecture 2, Lab 3 MoveIt |
| `plan_treat_segment` | Cartesian segment from an explicit start state (2 mm steps, full path only, TOTG timing) | — | MoveIt Tips and Tricks (Cartesian) |
| `end_state` | Chains segments without moving the robot | — | — |
| Plan-all-then-execute | Press, strokes and retract are all planned first; real-mode joint guard; whole treatment shown on `/display_planned_path` | 3.1.3, 3.3 | — |
| Execution | Dry run if execution is disabled; otherwise `execution_ready` then segments in order; cancel honoured only at the stand-off pose | 3.3 | — |

Hard safety limits that reject a goal regardless of parameters: press depth
over 5 mm, stroke over 30 mm, more than 10 strokes, approach under 10 mm.

---

## Every TODO(david)

| File | TODO | Why it was left |
| --- | --- | --- |
| perception | HSV plaque range (default pink disclosing dye) | Depends on the plaque material and lab lighting |
| perception | `stain_enabled` and stain HSV | Only label what can be told apart (handoff) |
| perception | `min_blob_area_px`, `full_confidence_area_px`, depth limits | Depend on camera height |
| perception | `normal_window_px` 10, `normal_depth_gate_m` 4 mm | Tested on synthetic crowns only |
| perception | CAD tooth normal used on matched teeth | Wrong for plaque on side faces; keep the fitted normal there if so |
| perception | Confidence formula | Needs the labelled photo set |
| supervisor | `tool_id` "brush" | tool_control has no tool names yet |
| supervisor | Inspection pose (500 mm over `dental_model`, tool0 down) | Camera offset on the EE is unmeasured |
| supervisor | Topic handshake vs a SelectTarget service | Avoids changing dental_interfaces |
| target manager | `min_confidence` 0.75 | Must be tuned with perception's area score |
| target manager | Workspace box | Must follow the measured real jaw placement |
| target manager | `min_normal_z` | Side-face approaches untested |
| motion | `treat_tcp_offset_m` 0.15 | Estimate from mount + CAD; measure the brush tip |
| motion | Approach distance, press depth, stroke length/count, speed scales | Need trials |
| motion | `treat_max_joint_excursion_rad` 0.35 | The approach will probably exceed it on the real arm |
| motion | `treat_contact_collision_check` false | Needs an allowed-collision entry (see below) |
| motion | `treat_known_tools` | Match tool_control |
| motion | Stroke direction and bristle direction | Unknown until the EE is mounted |

---

## Recommended changes outside scope

1. **Camera and TCP frames in the URDF** (`dental_end_effector.urdf.xacro`).
   Add `camera_link` / `camera_color_optical_frame` (port from
   `z5488191-urdf`) and a `dental_ee_tcp` link at the brush tip. Without the
   camera frame, perception cannot label teeth and the target manager cannot
   transform anything. A TCP link would replace `treat_tcp_offset_m`.
2. **Launch** (`workflow.launch.py`): add the two new nodes next to the
   supervisor.
   ```python
   Node(package="dental_perception", executable="perception_node", output="screen"),
   Node(package="dental_target_manager", executable="target_manager_node", output="screen"),
   ```
   The motion node's `allow_*_execution` already gates TreatTarget.
3. **Allowed collision** between the EE link (`dental_ee_cad_origin`) and
   `jaw_model`, applied by the workcell or motion node during treatment, so
   `treat_contact_collision_check` can be turned on. With it off, the contact
   segments skip all collision checks, including the safety planes; they are
   only a few millimetres long, but this is the main safety gap in the draft.
4. **dental_interfaces** (team decision, not changed):
   - `DentalFinding`: add `float32 area_px` or `coverage`, so the supervisor
     can report the "≥75 % deposit reduction" metric from Gateway 1.
   - `RunCycle.Result`: add `uint32 remaining_count` for the same reason.
   - A `SelectTarget.srv` would replace the stamp-matching topic handshake.
5. **tool_control_node**: currently rejects every goal. When implemented, its
   tool names must match `tool_id` (supervisor) and `treat_known_tools`
   (motion), then set `request_tool_change:=true`.
6. **workcell.real.yaml**: needed before real runs; then update the target
   manager workspace box to the measured jaw placement.
7. **Docs**: `ROS2_ARCHITECTURE.md` still says InspectTeeth rejects all goals,
   and should record the "target stamp = findings stamp" convention and the
   new `/dental/perception/debug_image` and `/dental/targets/marker` topics.

---

## What to test (in order)

Build first:
```bash
colcon build --symlink-install --packages-up-to dental_bringup dental_perception dental_target_manager
source install/local_setup.bash
```
Perception has been compile-checked against the real OpenCV, so build errors
there would most likely be ROS-side (for example, the `declare_parameter<int>` /
`std::vector<int64_t>` parameters).

**Perception alone** (RealSense in the lab, or a rosbag):
```bash
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true
ros2 run dental_perception perception_node            # expect "Camera OK" every 5 s
ros2 action send_goal /dental/perception/inspect dental_interfaces/action/InspectTeeth "{region_id: ''}" --feedback
ros2 run rqt_image_view rqt_image_view /dental/perception/debug_image
```
- Put a known coloured dot on the jaw, measure its distance from the camera
  with a ruler, compare with the finding's `position.z` (PH 4).
- Check the normal of a flat crown points back towards the camera.
- `{region_id: 'banana'}` is rejected; `{region_id: 'tooth_05'}` aborts
  until the camera frame is in TF (expected).
- Unplug the camera: the goal aborts after 2 s and nothing is published on
  `/dental/perception/findings` (PH 7).
- Cancel mid-goal with Ctrl+C on `send_goal`: result is CANCELED.
- Rosbag: `ros2 bag play <bag> --clock` and run the node with
  `--ros-args -p use_sim_time:=true`.

**Target manager**: needs a camera → base_link transform. Before the URDF
frame exists, fake one:
```bash
ros2 run tf2_ros static_transform_publisher --x 0.55 --y 0 --z 0.5 --roll 3.1416 --pitch 0 --yaw 0 --frame-id base_link --child-frame-id camera_color_optical_frame
ros2 run dental_target_manager target_manager_node
ros2 topic echo /dental/targets/selected
```
Add a Marker display on `/dental/targets/marker` in RViz: the arrow should
end on the deposit and point into the tooth.

**TreatTarget dry run (fake workflow, execution disabled)**:
```bash
ros2 action send_goal /dental/motion/treat_target dental_interfaces/action/TreatTarget \
  "{tool_id: brush, target: {header: {frame_id: tooth_05}, finding: {position: {x: 0, y: 0, z: 0}, surface_normal: {x: 0, y: 0, z: 1}, confidence: 1.0}}}" --feedback
```
Expect PLANNING_APPROACH → PLANNING_CONTACT → "Treatment planned (execution
disabled)", and the four segments animate in RViz (Planned Path display on
`/display_planned_path`). If the approach fails, try
`treat_approach_distance_m` 0.08–0.10 (the 350 mm hover already showed IK
branch problems).

**RunCycle**: dry run first (fake workflow, execution off), then with
`allow_fake_execution:=true`:
```bash
ros2 action send_goal /dental/supervisor/run_cycle dental_interfaces/action/RunCycle "{region_id: ''}" --feedback
```
- Clean jaw → "No issues found".
- One dot → dry run reports the planned finding; with execution on, one
  treatment then a reinspection.
- **Closed-loop demo**: move the jaw (or the dot) between the first
  inspection and the reinspection; the next target must follow it.
- Cancel during TREATING: the cycle reports CANCELED straight away. The
  motion node stops if it is still planning or at the stand-off pose;
  otherwise it finishes the press/strokes/retract so the brush ends clear.
- Uncleanable dot → stops after `max_treatments` with the remaining count.
