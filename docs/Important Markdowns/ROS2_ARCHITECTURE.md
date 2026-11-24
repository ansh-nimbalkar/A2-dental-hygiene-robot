# ROS 2 architecture (MTRN4231)

The supervisor, pose-motion planner and configured workcell form the working
pipeline. Optional perception now localises the jaw, produces RGB-D blemish
findings and drives a bounded inspection cycle with default non-contact visits
and optional guarded contact strokes. Physical tool actuation remains incomplete; see [PERCEPTION_HANDOFF.md](PERCEPTION_HANDOFF.md).

## Package ownership (Tentative)

| Package | Owner | Future development |
| --- | --- | --- |
| dental_interfaces | shared | Contracts below |
| dental_perception | Pradheep | Actual camera RGB-D -> image processing and 3D findings |
| dental_target_manager | Ansh | selection, TF2, reachability/geometry checks |
| dental_supervisor | Ansh | state machine and retry/inspection workflow |
| dental_motion | Ansh | MoveIt planning and execution for UR5e |
| dental_tool_control | Ansh | physical tool selection + calibrated TCP |
| dental_bringup | shared | C++ node launch and mode parameters |

## Defined message/action contracts

- `/dental/perception/findings`: `dental_interfaces/msg/DentalFindingArray`.
  Every published message represents a **completed actual inspection**. `header.stamp`
  reflects sensor acquisition, `frame_id` is the camera optical frame (or another
  accurately calibrated and named frame). A successful no-findings inspection may
  send an empty array; lack of any message is *not* an empty inspection.
- `/dental/perception/inspect`: `dental_interfaces/action/InspectTeeth`.
  On-demand fresh RGB-D inspection. Failed acquisition never publishes a clean
  array. Its successful result agrees with the inspection findings topic.
- `/dental/targets/selected`: `dental_interfaces/msg/DentalTarget`.
  Contains a selected measured finding, with position and outward surface normal
  **both transformed into** `header.frame_id` (typically `base_link`). Publish only
  after successful TF2 transform and validations.
- `/dental/supervisor/run_cycle`: `dental_interfaces/action/RunCycle`.
  Explicit execute flag; camera overview, four-marker localisation, inspection, non-contact visit, retract,
  reinspect, at most three visits per affected tooth. treatment_mode=brush adds
  contact strokes at each visit; brush_rehearsal runs the same pattern at a
  10 mm TCP standoff with full collisions and contact execution disabled.
  Tool actuation remains separate.
- `/dental/targets/select`: `dental_interfaces/srv/SelectTarget` accepts exact
  inspection findings and exhausted tooth IDs, avoiding topic/service races.
- `/dental/perception/jaw_pose` -> workcell ApplyPlanningScene ->
  `/dental/workcell/jaw_pose`: acknowledged pose; tooth TF follows accepted geometry.
- `/dental/perception/jaw_tracking`: `dental_interfaces/msg/JawTracking`;
  timestamped TRACKING/OCCLUDED/INVALID state and visible marker count while
  localisation is enabled. Both
  localisation and blemish findings use the wrist RealSense's registered RGB-D.
- `/dental/workcell/lock_jaw`: selects live localisation (false) or holds the
  accepted scene pose for a cycle (true). `/dental/workcell/jaw_locked` reports
  this mode. ArUco localisation pauses while held; marker/camera visibility is
  not a motion interlock. Inspections still require fresh registered RGB-D.
- `/dental/supervisor/move_to_pose`: `dental_interfaces/action/MoveToPose`;
  forwards validated requests and feedback to `/dental/motion/move_to_pose`.
- `/dental/motion/treat_target`: `dental_interfaces/action/TreatTarget`.
  Explicit execute flag and full contact/stroke/retract planning from an aligned
  hover. Contact uses a local bristle/jaw collision exception; the live scene
  stays unchanged. Real execution requires a tested wrench cutoff and explicit
  contact permission. A fault after dispatch requires operator recovery.
  `/dental/motion/brushing_path` publishes the cyan RViz path while the jaw is locked.
- `/dental/tools/change_tool`: `dental_interfaces/action/ChangeTool`.

## Coordinate and interpretation contract for perception

- Positions: metres, frame = `DentalFindingArray.header.frame_id`.
- Outward surface normals: unit vectors in the same frame (typically camera optical).
- Confidence: [0, 1].
- `id`: inspection-local finding ID; no guarantees across inspections.
- `tooth_id`: optional, use empty string if unknown.
- `issue_type`: value defined in `DentalFinding.msg`.
- Using real synchronized RGB, registered depth and appropriate camera intrinsics.
  A raw 2D image alone cannot produce metric 3D positions.
- Camera optical axis conventions should follow the installed ROS optical frame;
  the robot manager handles TF2 camera -> base transform once calibrated.
- A normal alone does not define the full tool orientation or a safe contact path.
  Contact angle, tool approach, TCP calibration and force/motion limits belong
  to the motion/tool implementation.

## Fake vs real UR5e

`dental_bringup` owns the maintained workflow launch files. Both public entry
points share `workflow.launch.py` and `moveit.launch.py` so the state publisher,
MoveIt and motion node use the same attached UR5e/end-effector description.

- `fake_workflow.launch.py`: mock hardware, unscaled trajectory controller and
  the uncalibrated simulation workcell.
- `real_workflow.launch.py`: physical hardware plugin, scaled trajectory
  controller, extracted robot calibration, measured mounting transform and a
  separate calibrated real workcell supplied by the operator.
- Both launch the supervisor and workcell. Execution is disabled by default at
  the supervisor, motion node and MoveIt. The real motion controller is also
  inactive until the launch execution flag is enabled.
- `enable_perception:=true` adds localisation/inspection/target selection and
  the non-contact cycle. Real approaches require verified marker layout, TCP
  and calibrated real workcell geometry.
  `TreatTarget` implements optional surface-tangent brushing with zero intentional
  compression and software wrench monitoring. Real contact defaults to disabled
  pending a tested force limit; physical cleaning efficacy is unverified.
  `ChangeTool` remains unimplemented. The
  previous generic `nodes.launch.py` and standalone `scripts/launch` files
  have been removed.

See [WORKCELL_CONFIGURATION.md](WORKCELL_CONFIGURATION.md) for commands,
calibration requirements and the limits of fake/offline validation.

## Branch workflow (tentative)

Suggested follow-ons:

- `feature/pradheep-perception`
- `feature/ansh-target-manager-tf2`
- `feature/ansh-supervisor-state-machine`
- `feature/ansh-ur5e-motion`
- `feature/ansh-tool-control`

