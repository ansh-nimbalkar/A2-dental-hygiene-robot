# ROS 2 architecture (MTRN4231)

The supervisor, pose-motion planner and configured workcell form the working
pipeline. Perception, target selection, treatment cycles and tool actuation
retain their existing interfaces for subsequent increments.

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
  On-demand acquisition action. Current implementation rejects all goals until implemented.
  Its result should agree with the inspection findings topic.
- `/dental/targets/selected`: `dental_interfaces/msg/DentalTarget`.
  Contains a selected measured finding, with position and outward surface normal
  **both transformed into** `header.frame_id` (typically `base_link`). Publish only
  after successful TF2 transform and validations.
- `/dental/supervisor/run_cycle`: `dental_interfaces/action/RunCycle`.
- `/dental/supervisor/move_to_pose`: `dental_interfaces/action/MoveToPose`;
  forwards validated requests and feedback to `/dental/motion/move_to_pose`.
- `/dental/motion/treat_target`: `dental_interfaces/action/TreatTarget`.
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
- Perception, target selection, treatment cycles and tool actuation remain
  incomplete; their existing package/action interfaces are retained. The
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

