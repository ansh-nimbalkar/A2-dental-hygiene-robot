# Autonomous Oral Hygiene Product Tester

**MTRN4231 Robotics Group Project | UNSW Sydney | UR5e · ROS 2 Humble · MoveIt 2**

A vision-guided robotic platform for repeatable bench testing of oral hygiene products on a standardised printed dental model. The system combines camera-based localisation, targeted treatment planning, and visual re-inspection.

## Table of Contents

## Project Overview

Oral hygiene product manufacturers, research engineers and quality-assurance teams need consistent test conditions. Manual brushing introduces variation in trajectory, contact and timing, making comparisons difficult. Our UR5e prototype aims to standardise the test by locating a movable jaw, inspecting simulated deposits, selecting a target, planning tool motion and assessing the result through re-inspection. The 3-D printed dental model represents a repeatable laboratory test specimen, not a patient or clinical treatment system.

# Summary

The robot is designed to perform autonomous tooth-cleaning cycles on a 3D-printed jaw model for factory quality assurance, research, and product testing—minimising manual human intervention. 

First, the system detects the pose of the jaw model, picks up the brush from its docking station, and moves above the jaw to inspect for regions requiring cleaning. Once a target area is identified, the robot moves to the region and executes the desired brushing motion. After completing the pass, it returns above the jaw to re-inspect whether the area is clean and check if any remaining spots need attention. Once all areas pass inspection, the robot automatically returns the brush to its designated docking station and moves back to its home position.

## System Demonstration

[![Demo Video](https://img.shields.io/badge/▶_Watch_Demo_Video-Google_Drive-4285F4?style=for-the-badge&logo=googledrive&logoColor=white)](https://drive.google.com/file/d/1M4ayrhbpzl0i348gjYW8aTB7iRmWhlsJ/view?usp=sharing)

Watch the full autonomous cycle that includes closed-loop visual re-inspection and live RViz2 trajectory, visualisation from the link above.

## 3. System Architecture

### 3.1 ROS 2 Nodes, Topics, Services & Actions

```mermaid
flowchart LR
    %% External Inputs & Hardware
    CAM([RGB-D Camera])
    OP([Operator / CLI])
    MOVEIT([MoveIt 2 / UR5e Driver])
    TEENSY([Teensy 4.1 Microcontroller\n/dev/ttyACM0 @ 115200])

    %% Nodes
    PERC((/perception))
    TGT((/target_manager))
    SUP((/supervisor))
    MOT((/motion))
    TOOL((/tool_control))

    %% Topics
    CAM -->|"/camera/color/image_raw\n[sensor_msgs/Image]"| PERC
    CAM -->|"/camera/aligned_depth_to_color/image_raw\n[sensor_msgs/Image]"| PERC
    CAM -->|"/camera/color/camera_info\n[sensor_msgs/CameraInfo]"| PERC
    PERC -->|"/dental/perception/findings\n[DentalFindingArray]"| TGT
    TGT -->|"/dental/targets/selected\n[DentalTarget]"| SUP

    %% Actions
    OP ==>|"/dental/supervisor/run_cycle\n[Action: RunCycle]"| SUP
    OP ==>|"/dental/supervisor/move_to_pose\n[Action: MoveToPose]"| SUP
    SUP <==>|"/dental/perception/inspect\n[Action: InspectTeeth]"| PERC
    SUP <==>|"/dental/motion/move_to_pose\n[Action: MoveToPose]"| MOT
    SUP <==>|"/dental/motion/treat_target\n[Action: TreatTarget]"| MOT
    SUP <==>|"/dental/tools/change_tool\n[Action: ChangeTool]"| TOOL

    %% Parameter Service
    SUP -.->|"/motion/set_parameters\n[Service: SetParameters]"| MOT

    %% Hardware Bridges
    MOT <-->|"MoveGroupInterface /\nPlanningSceneInterface"| MOVEIT
    TOOL <-->|"UART Serial\n(LOCK/UNLOCK ↔ BRUSH_DETECTED)"| TEENSY
```

---

### 3.2 Package-Level Architecture

```mermaid
flowchart TD
    BRINGUP["dental_bringup\n(nodes.launch.py)"]
    IFACES["dental_interfaces\n(Custom .msg & .action definitions)"]
    DESC["dental_description & dental_workcell\n(UR5e URDF, End-Effector & Fixture Meshes)"]

    PERC["dental_perception\n(RGB-D localisation & blemish detection)"]
    TGT["dental_target_manager\n(Confidence filtering & TF2 base_link transform)"]
    SUP["dental_supervisor\n(Cycle orchestration & safety gatekeeper)"]
    MOT["dental_motion\n(MoveIt 2 OMPL/Cartesian trajectory execution)"]
    TOOL["dental_tool_control\n(Tool-changer actuation & Teensy serial)"]

    BRINGUP -. "launches & configures" .-> PERC & TGT & SUP & MOT & TOOL
    IFACES -. "interface dependency" .-> PERC & TGT & SUP & MOT & TOOL
    DESC -. "kinematics & collision geometry" .-> MOT

    PERC -->|"DentalFindingArray"| TGT
    TGT -->|"DentalTarget"| SUP
    SUP <-->|"InspectTeeth"| PERC
    SUP <-->|"MoveToPose / TreatTarget"| MOT
    SUP <-->|"ChangeTool"| TOOL
```

---

#### 3.3 Closed-Loop Behaviour State Machine

```mermaid
stateDiagram-v2
    [*] --> IDLE : Supervisor Ready

    state "Validation & Guard Checks" as GUARD {
        [*] --> CheckPermissions
        CheckPermissions --> CheckServers : allow_execution_requests == true
        CheckPermissions --> REJECTED : Execution disabled
        CheckServers --> AcquireLock : Motion & Tool servers ready
        CheckServers --> REJECTED : Downstream server unavailable
        AcquireLock --> [*] : busy_ = true
        AcquireLock --> REJECTED : busy_ == true
    }

    IDLE --> GUARD : Action /dental/supervisor/run_cycle
    REJECTED --> IDLE

    state "1. Localise & Lock Scene" as LOCALISE {
        [*] --> SURVEY_WORKSPACE
        SURVEY_WORKSPACE : HSV tape outline + green corner orientation\nRay-plane intersection & CAD pose fit
        SURVEY_WORKSPACE --> LOCK_SCENE : Stable jaw & tool rack pose accepted
        LOCK_SCENE : Update dental_workcell collision meshes & tooth frames
        LOCK_SCENE --> [*]
    }

    GUARD --> LOCALISE : Goal Accepted

    state "2. Coordinated Tool Pickup (Docking)" as TOOL_PICKUP {
        [*] --> REFINE_RACK
        REFINE_RACK : Hover over rack & refine fine pose
        REFINE_RACK --> OPEN_AND_INSERT : Unlock EE (Servo 1) & open rack V-jaws (Servo 2)\nCartesian descent into funnel seat
        OPEN_AND_INSERT --> CLAMP_AND_LOCK : Clamp tool shank in rack V-jaws\nRotate EE key 95° to lock tool lugs
        CLAMP_AND_LOCK --> OPEN_AND_LIFT : Open rack V-jaws & Cartesian lift away
        OPEN_AND_LIFT --> MOVING_TO_JAW : RRTConnect transit to jaw staging pose
        MOVING_TO_JAW --> [*]
    }

    LOCALISE --> TOOL_PICKUP

    state "3. Bounded Closed-Loop Inspection & Treatment" as CLOSED_LOOP {
        [*] --> INSPECT_TEETH
        INSPECT_TEETH : Acquire fresh RGB-D frame (stale != clean)\nInspect CAD crown windows -> DentalFindingArray
        INSPECT_TEETH --> EVALUATE_CLEAN : 0 deposits detected
        INSPECT_TEETH --> SELECT_TARGET : Deposit flagged (confidence >= 0.75)

        EVALUATE_CLEAN : Increment consecutive clean count
        EVALUATE_CLEAN --> ALL_CLEAN : 2 consecutive clean inspections confirmed
        EVALUATE_CLEAN --> INSPECT_TEETH : Re-verify (1 of 2 clean passes)

        SELECT_TARGET : Check visit_count < 3 per tooth & TF2 transform to base_link
        SELECT_TARGET --> TREAT_TARGET : Visits <= 3
        SELECT_TARGET --> FAULT_STOP : Max 3 visits exhausted (report unresolved)

        TREAT_TARGET : Cartesian brushing pass (±2.5 mm, 10 cycles, <= 35 mm/s)
        TREAT_TARGET --> RETRACT_AND_REINSPECT : Retract to overhead view
        RETRACT_AND_REINSPECT --> INSPECT_TEETH : Fresh RGB-D re-inspection
    }

    TOOL_PICKUP --> CLOSED_LOOP

    state "4. Coordinated Tool Return (Undocking)" as UNDOCKING {
        [*] --> HOVER_RACK
        HOVER_RACK : Hover & refine rack pose
        HOVER_RACK --> OPEN_AND_LOWER : Open rack V-jaws & Cartesian lower into seat
        OPEN_AND_LOWER --> CLAMP_AND_UNLOCK : Clamp tool shank in rack V-jaws\nUnlock EE key (Servo 1)
        CLAMP_AND_UNLOCK --> LIFT_AWAY : Lift empty EE away & return home
        LIFT_AWAY --> [*]
    }

    ALL_CLEAN --> UNDOCKING

    %% Error / Abort Handling
    LOCALISE --> ABORTED : Fixture pose invalid / timeout
    TOOL_PICKUP --> ABORTED : Planning failed / Teensy timeout
    CLOSED_LOOP --> ABORTED : Cartesian coverage < 95% / Sensor fault
    FAULT_STOP --> UNDOCKING : Safe exit (return tool & flag unresolved)
    UNDOCKING --> ABORTED : Undocking motion or unlock failed

    ABORTED : Release busy_ flag & abort RunCycle\n(Hold safe pose / flag manual inspection)
    DONE : Release busy_ flag & succeed RunCycle

    UNDOCKING --> DONE : Cycle complete
    ABORTED --> IDLE
    DONE --> IDLE
```

### 3.4 Node Descriptions

The runtime system comprises five core ROS 2 C++ nodes launched via `dental_bringup` (`nodes.launch.py`):

| Node | Package | Primary Role | Key Interfaces |
| :--- | :--- | :--- | :--- |
| **`supervisor_node`** | `dental_supervisor` | Central state machine & safety gatekeeper | `/dental/supervisor/run_cycle`, `/dental/supervisor/move_to_pose` |
| **`perception_node`** | `dental_perception` | RGB-D camera ingestion & surface inspection | `/dental/perception/inspect`, `/dental/perception/findings` |
| **`target_manager_node`** | `dental_target_manager` | Target filtering & TF2 frame transformation | `/dental/targets/selected` |
| **`motion_node`** | `dental_motion` | MoveIt 2 path planning & collision enforcement | `/dental/motion/treat_target`, `/dental/motion/move_to_pose` |
| **`tool_control_node`** | `dental_tool_control` | End-effector locking & Teensy serial bridge | `/dental/tools/change_tool` |

1. **`supervisor_node` (`dental_supervisor`):** Orchestrates the full autonomous workflow, validates execution permissions (`allow_execution_requests`) and downstream action server readiness, holds an atomic `busy_` lock against overlapping commands, and dynamically switches `motion_node` between `ompl` free-space transit and `cartesian` straight-line rack docking via `/motion/set_parameters`.
2. **`perception_node` (`dental_perception`):** Subscribes to `/camera/color/image_raw`, `/camera/aligned_depth_to_color/image_raw`, and `/camera/color/camera_info` using `SensorDataQoS`, serves `/dental/perception/inspect`, and publishes detected 3D surface findings on `/dental/perception/findings`.
3. **`target_manager_node` (`dental_target_manager`):** Filters incoming detections on `/dental/perception/findings` against `min_confidence` (`0.75`), transforms validated 3D points and surface normals via TF2 into `base_link`, and publishes the selected target on `/dental/targets/selected`.
4. **`motion_node` (`dental_motion`):** Wraps MoveIt 2 (`MoveGroupInterface` and `PlanningSceneInterface`) for the `ur_manipulator` group, inserts the $Z = 0$ `safety_floor_plane` collision boundary at startup, enforces conservative velocity/acceleration scaling (`0.1`), and verifies `> 95%` Cartesian path completion prior to execution.
5. **`tool_control_node` (`dental_tool_control`):** Serves `/dental/tools/change_tool` to lock or unlock the brush attachment. In `real` mode it exchanges `LOCK`/`UNLOCK` and `BRUSH_DETECTED`/`NO_BRUSH` messages with a Teensy 4.1 over UART (`/dev/ttyACM0`, `115200` baud), while `fake` mode simulates actuation for offline testing.

---

### 3.5 Custom Messages & Action Interfaces (`dental_interfaces`)

All inter-node communication uses strongly typed custom interfaces defined in the `dental_interfaces` package:

#### Custom Messages (`.msg`)

| Message | Topic | Fields & Purpose |
| :--- | :--- | :--- |
| **`DentalFinding.msg`** | *(Nested in array & target)* | Represents a single detected surface anomaly in camera coordinates: `uint32 id`, `uint8 issue_type` (`ISSUE_UNKNOWN=0`, `ISSUE_PLAQUE=1`, `ISSUE_STAIN=2`, `ISSUE_OTHER=3`), `string tooth_id`, `geometry_msgs/Point position` (m), `geometry_msgs/Vector3 surface_normal` (unit vector), and `float32 confidence` (`[0, 1]`). |
| **`DentalFindingArray.msg`** | `/dental/perception/findings` | Stamped batch output (`std_msgs/Header header`, `DentalFinding[] findings`) from one completed inspection pass; an empty array signals a clean inspection. |
| **`DentalTarget.msg`** | `/dental/targets/selected` | Selected highest-priority finding (`std_msgs/Header header`, `DentalFinding finding`) transformed by `target_manager_node` into `base_link` for trajectory planning. |

#### Custom Actions (`.action`)

| Action | Server Endpoint | Purpose & Feedback |
| :--- | :--- | :--- |
| **`RunCycle.action`** | `/dental/supervisor/run_cycle` | Top-level trigger to execute a complete autonomous pickup, inspection, treatment, and docking cycle; publishes live state `phase` and `treated_count` feedback. |
| **`InspectTeeth.action`** | `/dental/perception/inspect` | Triggers a vision inspection pass over the jaw model and returns completion status alongside detected findings. |
| **`TreatTarget.action`** | `/dental/motion/treat_target` | Commands `motion_node` to plan and execute a surface-aligned brushing trajectory over a specified `DentalTarget`. |
| **`MoveToPose.action`** | `/dental/supervisor/move_to_pose`<br>`/dental/motion/move_to_pose` | Executes a supervised or direct MoveIt 2 motion to a stamped target pose (`target_pose`, `execute` flag), returning `planned`, `executed`, and `success` states. |
| **`ChangeTool.action`** | `/dental/tools/change_tool` | Commands `tool_control_node` (`tool_id`: `"lock"` / `"unlock"`) to actuate the end-effector coupler and verify sensor state. |

#### Any custom message - A

## 4. Technical Components

### 4.1 Computer Vision (`dental_perception` & `dental_target_manager`)

The perception pipeline replaces brittle fiducial markers with **tape-outline HSV segmentation**, **ray-plane intersection**, and **CAD-constrained pose estimation**, enabling fast, unambiguous fixture localisation and tooth-level blemish inspection across variable tabletop placements.

* **Calibrated RGB-D Ingestion:** `perception_node` subscribes to `/camera/color/image_raw`, `/camera/aligned_depth_to_color/image_raw`, and `/camera/color/camera_info` (`SensorDataQoS`), pairing colour frames with aligned depth maps and camera intrinsics.
* **Tape-Outline & Green-Corner Fixture Localisation:**
  * **Jaw Model Localisation:** Segments the high-contrast orange perimeter tape outline (`Edges 4/4`, `~0.93–1.07 mm` CAD fit error) to recover the jaw's planar footprint via ray-plane intersection, while an asymmetric **green corner key** resolves unambiguous `180°` yaw orientation in `base_link`.
  * **Coarse-to-Fine Tool Rack Localisation:** Acquires the rack from the overhead view using its colour/tape profile (`RACK COARSE`), then hovers for a close near-vertical survey (`RACK FINE`) fitting the outer edges, corner fiducials, and circular CAD entry bore (`~1.07–1.13 mm` fit error) to align the tool-changer axis.
* **CAD-Guided Crown Inspection & TF2 Target Selection:** Projects individual CAD crown inspection windows onto each tooth along the arch, detects simulated deposits (`ISSUE_PLAQUE`, `ISSUE_STAIN`) with depth validation to reject glare, and publishes metric 3D points, surface normals, and confidence scores on `/dental/perception/findings` (`DentalFindingArray`). `target_manager_node` filters detections (`min_confidence >= 0.75`), transforms validated coordinates into `base_link` via TF2, and publishes the active target on `/dental/targets/selected` (`DentalTarget`).

| Jaw localisation — initial orientation | Jaw localisation — rotated fixture |
| :---: | :---: |
| ![Jaw localisation, 4 of 4 edges, 1.07 mm fit residual](docs/images/jaw_localisation_straight.jpeg) | ![Rotated jaw localisation, 4 of 4 edges, 1.01 mm fit residual](docs/images/jaw_localisation_rotated.jpeg) |
| *4/4 edges; 1.07 mm fit residual; base_link X = 0.491 m, Y = 0.257 m.* | *4/4 edges; 1.01 mm fit residual; base_link X = 0.529 m, Y = 0.262 m.* |

| Rack coarse localisation | Rack fine localisation — orientation A | Rack fine localisation — orientation B |
| :---: | :---: | :---: |
| ![Coarse rack localisation with CAD outline](docs/images/rack_coarse_localisation.jpeg) | ![Fine rack localisation, 1.13 mm fit residual](docs/images/rack_fine_localisation_a.jpeg) | ![Fine rack localisation, 1.07 mm fit residual](docs/images/rack_fine_localisation_b.jpeg) |
| *Colour overview acquired; fine pose still requires a close near-vertical survey.* | *RACK FINE: 4/4 edges and orange L orientation key; 1.13 mm fit residual.* | *RACK FINE: 4/4 edges and orange L orientation key; 1.07 mm fit residual.* |

*The fine rack and jaw screenshots report RGB/CAD localisation with depth disabled. The reported fit residuals describe agreement with the fitted geometry, not independently measured absolute positioning error. These examples demonstrate localisation at different orientations, not a full tool-exchange or cleaning trial.*



---

### 4.2 Custom End-Effector & Motorised Tool Rack - D

| Custom End-Effector | Tool Rack and Dental Jaw |
| :---: | :---: |
| <img src="docs/images/rviz_end_effector.jpeg" alt="UR5e with custom end-effector and attached brush model" width="380"> | <img src="docs/images/rviz_jaw_and_rack_closeup.jpeg" alt="Close-up of rack and dental jaw in RViz" width="560"> |
| *RViz model showing the wrist-mounted end-effector assembly and brush.* | *Close-up workcell view showing the rack, dental jaw and tooth coordinate frames.* |

#### Physical Hardware

| Wrist-mounted end-effector | Motorised tool rack | Printed dental jaw |
| :---: | :---: | :---: |
| <img src="docs/images/physical_end_effector_detail.jpeg" alt="Actual wrist-mounted end-effector and electrical connections" width="280"> | <img src="docs/images/physical_tool_rack.jpeg" alt="Actual printed motorised rack with black circular insert" width="280"> | <img src="docs/images/physical_dental_jaw.jpeg" alt="Actual printed dental jaw with coloured reference patches" width="280"> |
| *Detail cropped from the laboratory workcell photograph, showing the mounted coupler and wiring.* | *Physical rack with the circular tool holder and coloured orientation references.* | *Standardised printed dental specimen with coloured reference patches from the fixture development stage.* |

<p align="center">
  <img src="docs/images/physical_workcell.jpeg" alt="Physical UR5e workcell with wrist-mounted end-effector, motorised rack and printed dental jaw" width="480">
</p>

*Figure: Actual laboratory hardware showing the UR5e, custom end-effector, tool rack and dental jaw together. The photographs document the physical assembly; they do not independently establish tool-exchange success or cleaning performance. The later edge-aligned tape configuration is shown in Section 4.1.*

### 4.3 System Visualisation (RViz2 & MoveIt 2)

The system is visualised in **RViz2** (`workflow.rviz`) alongside the **MoveIt 2 MotionPlanning plugin** (`fake_ur_moveit.launch.py`), providing a real-time digital twin combining kinematic simulation, collision geometry, and live camera overlays.

<p align="center">
  <img src="docs/images/rviz_integrated_perception.jpeg" alt="RViz workcell with jaw localisation and rack fine localisation image panels" width="760">
</p>

*Figure: Integrated RViz workcell showing the UR5e, custom end-effector, rack, jaw and the jaw/rack localisation image panels. The tool is shown parked at the station in this view.*

| Fixture and Tooth Frames | Planning Scene Overview |
| :---: | :---: |
| ![Top view of localised fixtures and tooth frames](docs/images/rviz_fixture_top_view.jpeg) | ![Wide view of the robot and translucent planning scene geometry](docs/images/rviz_planning_scene.jpeg) |
| *Top view showing the rack, jaw and individual tooth coordinate frames over the tabletop representation.* | *Wide RViz view showing the robot, tabletop and translucent workcell geometry.* |

*The supplied visual evidence shows fixture localisation and workcell visualisation. A dedicated blemish-detection result and brushing-trajectory capture are not included in this image set.*

* **Perception-Aligned 3D Workcell (`dental_workcell` & `/monitored_planning_scene`):** Renders the UR5e manipulator (`ur_manipulator`), the custom end-effector and attached brush on `tool0`, the $Z = 0$ `safety_floor_plane`, and the 3D meshes of the **tool rack** and **jaw model** snapped in real time to their tape-localised `base_link` poses.
* **Multi-Stream Vision Panels:** Docks live OpenCV/ROS panels inside RViz2—**Jaw localisation**, **Tool rack - colour and geometry**, and **Tooth inspection - blemishes**—displaying CAD edge fit errors and red-flagged dirty tooth windows alongside planned trajectories.
* **Hybrid Trajectory & Safety Preview:** Visualises `RRTConnect` joint-space transits and constrained Cartesian brushing/docking paths before execution, confirming collision-free clearance and `> 95%` Cartesian path coverage.

---

### 4.4 Closed-Loop Operation

The platform operates as a **bounded closed-loop system** (`Localise & Lock Scene` $\rightarrow$ `Inspect` $\rightarrow$ `Treat` $\rightarrow$ `Reinspect & Decide`) rather than executing blind open-loop waypoints:

1. **Scene Localisation & Locking:** At cycle start, `perception_node` solves the live `base_link` pose of the movable jaw and tool rack from the orange tape outlines and green orientation corners, locking the `dental_workcell` collision scene and tooth frames for the run.
2. **Coordinated Dual-Servo Tool Handover:** During pickup and return, `supervisor_node` coordinates `motion_node` (`cartesian` straight-line descent with `contact_object = "tool_rack"`) with `tool_control_node`, sequencing the rack V-jaw clamp (`Servo 2`) and end-effector rotary key (`Servo 1`) while verifying Teensy serial sensor feedback (`BRUSH_DETECTED`).
3. **Controlled Cartesian Brushing & Fresh Re-Inspection:** For each flagged tooth (`confidence >= 0.75`), `motion_node` executes a surface-normal-aligned Cartesian brushing pass (`±2.5 mm` nominal stroke amplitude, `10` stroke cycles per visit, `35 mm/s` stroke speed cap). After each pass, the arm retracts to the overhead camera view to capture a **fresh RGB-D image** (`stale ≠ clean`) and re-evaluates the tooth crown window.
4. **Deterministic Exit Criteria & Safety Gates:**
   * **Clean Confirmation (`2` Passes):** Requires **two consecutive fresh clean inspections** before declaring the jaw clean and returning the brush to the rack.
   * **Bounded Retries (`≤ 3` Visits/Tooth):** Caps treatment at **3 visits per tooth** (`visit → retract → re-inspect`); if a mark persists after 3 attempts or a sensor/planning fault occurs, the supervisor safely aborts, returns the tool, and flags the unresolved tooth.
   * **Execution Safeguards:** Enforces a `0.1` speed scaling factor, $Z = 0$ safety floor plane, `> 95%` Cartesian path coverage check, and RAII `busy_` lock cleanup (`BusyGuard`) on every exit path[cite: 1, 7, 8, 9, 10, 11, 26].
#### 1. Multi-Layer Feedback Mechanisms

| Feedback Loop | Sensor / Signal Source | ROS 2 Interface | Real-Time Adaptation |
| :--- | :--- | :--- | :--- |
| **Fixture Pose Feedback** | Overhead RGB-D camera (`Edges 4/4` CAD edge fit on jaw & tool rack) | `perception_node` $\rightarrow$ `base_link` TF2 / Planning Scene | Dynamically updates workcell collision meshes and approach poses (`above_brush`, `on_brush`, `at_jaw`) when fixtures are moved or rotated on the bench. |
| **Post-Treatment Visual Re-Inspection** | RGB-D arch inspection (`DentalFindingArray`) | `/dental/perception/inspect` (`InspectTeeth`) & `/dental/perception/findings` | Compares before-and-after surface detections to verify deposit removal, re-treating stubborn spots or advancing to the next contaminated tooth. |
| **End-Effector Hardware Sensor Feedback** | Teensy 4.1 reed/hall state sensor (`BRUSH_DETECTED` / `NO_BRUSH`) | `/dental/tools/change_tool` (`ChangeTool` UART feedback) | Confirms physical brush engagement before lifting from the rack; aborts safely within a `3.0 s` watchdog timeout if locking fails. |
| **Motion Planning & Execution Feedback** | MoveIt 2 Cartesian path solver & action phase feedback | `/dental/motion/treat_target` & `/dental/motion/move_to_pose` | Evaluates trajectory coverage (`fraction > 0.95`) before execution and streams live phase updates (`MOVING_TO_BRUSH`, `GOING_DOWN`, `ROTATING_KEY`, `LIFTING_BRUSH`, `MOVING_TO_JAW`) back to `supervisor_node`. |

---

#### 2. How Feedback Adapts System Behaviour in Real Time

1. **Dynamic Target Selection & Re-Planning (`perception_node` $\rightarrow$ `target_manager_node` $\rightarrow$ `motion_node`):**
   * After `supervisor_node` positions the arm at the overhead staging pose (`at_jaw`), `perception_node` evaluates individual tooth regions and publishes detected blemishes (`ISSUE_PLAQUE`, `ISSUE_STAIN`) with metric 3D coordinates, outward surface normals, and confidence scores on `/dental/perception/findings`.
   * `target_manager_node` filters out low-confidence noise (`confidence < 0.75`), transforms valid findings via TF2 into `base_link`, and publishes the highest-priority target on `/dental/targets/selected` (`DentalTarget`).
   * `motion_node` computes a surface-normal-aligned Cartesian brushing trajectory (`5 mm` `eef_step`) specifically for that target rather than running a blind full-arch sweep.
2. **Closed-Loop Verification & Bounded Retry Logic (`supervisor_node`):**
   * Once `TreatTarget` completes a brushing pass, the arm returns to the overhead inspection pose and triggers `InspectTeeth` again to re-evaluate the treated region.
   * **If residual deposits remain** above the confidence threshold, `target_manager_node` selects the updated target and the supervisor dispatches another targeted cleaning pass (capped by a maximum retry limit to prevent infinite loops on permanent marks).
   * **Once consecutive clean inspections confirm** zero remaining findings (`DentalFindingArray.findings` is empty), the supervisor exits the treatment loop, switches `motion_node` via `/motion/set_parameters` (`planning_mode = "cartesian"`, `contact_object = "tool_rack"`), docks the brush (`UNLOCK`), and returns the UR5e to its home configuration.
3. **Fault-Aware Guarding & Safe Abort Transitions:**
   * Every action handoff in `supervisor_node` enforces strict timeout (`step_timeout_s`) and state checks—if Cartesian path coverage drops below `95%`, camera frames stall, or the Teensy 4.1 fails to confirm `BRUSH_DETECTED`, the cycle immediately aborts, releases the atomic `busy_` lock via RAII (`BusyGuard`), and holds a safe pose without risking hardware collision[cite: 1, 4, 5, 6, 7, 8, 9, 10, 11].

## Installation and Setup

# Clear instruction of launching the system - A

# Example commands - A

# Expected behaviour and example outputs. - A
- Optional troubleshooting notes.
- The system should be launched by a single command (e.g. via a launch file, shell script
or Docker image), without manual sequencing. 

## Result and Demonstrations

# Clear instruction for launching and running complete system

# Example commands

## 8. Discussion and Future Work

### Engineering challenges and solutions

The main difficulties faced were to ensure accurate tool rack and dental jaw localization. The first marker-based system was then replaced by an edge-aligned coloured-tape system, which was able to estimate position and orientation with an asymmetric orientation key, based on the known geometry of the fixtures. This helps the system to cope with the possibility of fixture positioning variations on the tabletop, but it is dependent on visibility, lighting and calibration.

Another challenge was transforming RGB-D observations to accurate treatment targets. Calibrated camera transforms, tooth specific inspection regions and depth validation are utilized in the perception pipeline to dismiss inconsistent measurements. MoveIt 2 offers collision-aware motion planning and precise tool positioning is supported with controlled Cartesian approaches and retreats. Due to the custom servo-operated end-effector and motorised rack, there are extra alignment and retention requirements, and these are solved using coarse and fine rack localisation, and a sequenced tool exchange procedure.

### Version 2.0 improvements

Future development will include better localisation in different lighting conditions, better camera and tool-centre-point calibration, and direct tool attachment secure confirmation. In the future, when it is physically commissioned, force feedback control will be able to enhance the consistency of brushing and the safety of contact. Conducting repeated physical tests should produce quantitative data on the accuracy of the detection, positioning error, reduction of deposit, cycle time and reliability of exchange of tools compared to the Gateway 1 original targets.

### Innovation and engineering value

The main innovation is a modular ROS 2 system which integrates perception guided treatment with interchangeable tooling and closed-loop visual feedback. The supervisor does not have a fixed brushing plan but chooses the teeth to be brushed based on the condition of the teeth and adjusts the next steps accordingly based on the brushing effect. Only two clean inspections are needed to ensure successful completion, and treatment attempts are limited in order to prevent endless repetition. It can be combined with a standardised printed jaw and controlled motion to facilitate repeatable and adaptable oral-hygiene product testing.

## 9. Contributors and Roles

**Charchit Bhatnagar** — System integration, wiring, safety and testing, including workflow coordination, subsystem communication and performance evaluation.

**Pradheep Janakiraman** — Computer vision and localisation, including RGB-D camera integration, jaw and fixture detection, tooth blemish inspection and perception development.

**Ansh Nimbalkar** — Motion planning and visualisation, including MoveIt 2 integration, robot description, coordinate frames, collision-aware trajectories and RViz workcell representation.

**David Hong** — Mechanical design and hardware, including the custom end-effector, tool coupling, motorised rack and servo-operated mechanisms.

All members contributed to collaborative integration, testing and project documentation.

## 10. Repository Structure

```text
A2-dental-hygiene-robot/
├── README.md
├── calibration/
├── docs/
├── firmware/
│   └── end_effector/
├── runs/
├── scripts/
└── src/
    ├── dental_bringup/
    ├── dental_description/
    ├── dental_interfaces/
    ├── dental_motion/
    ├── dental_perception/
    ├── dental_supervisor/
    ├── dental_target_manager/
    ├── dental_tool_control/
    └── dental_workcell/
```

The [`src/`](src/) directory contains the nine ROS 2 packages responsible for perception, target selection, supervision, motion planning, tool control, workcell modelling, robot description, interfaces and system launch. The [`calibration/`](calibration/) directory stores robot-specific calibration and workcell configuration files. The [`docs/`](docs/) directory contains CAD models, engineering diagrams and operating procedures. The [`firmware/`](firmware/) directory contains the microcontroller code for servo operation. The [`scripts/`](scripts/) directory provides setup, CAD processing and regression-testing utilities, while [`runs/`](runs/) contains recorded pose-prediction outputs. The root `README.md` describes the system and provides instructions for reproducing its operation.


## 11. References and Acknowledgements

### 11.1 External Libraries and Technical Resources

| Resource | Application in the Project |
| :--- | :--- |
| [ROS 2 Humble](https://docs.ros.org/en/humble/) | Node communication, custom messages, services, actions and TF2 transformations. |
| [MoveIt 2](https://moveit.picknik.ai/humble/) | Collision-aware motion planning, Cartesian trajectories and planning scene management. |
| [Universal Robots ROS 2 Driver](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver) | UR5e control, calibration and hardware integration. |
| [RealSense ROS](https://github.com/realsenseai/realsense-ros) | D435 RGB-D camera integration and registered depth images. |
| [OpenCV](https://docs.opencv.org/4.x/) | Colour segmentation, edge detection, fixture localisation and tooth blemish inspection. |
| [OMPL](https://ompl.kavrakilab.org/) | RRTConnect motion planning through MoveIt 2. |
| [RViz2](https://github.com/ros2/rviz) | Robot visualisation, coordinate frames and planning scenes. |
| [NumPy](https://numpy.org/) and [PyYAML](https://pyyaml.org/) | Numerical processing and configuration management. |
| [Teensyduino](https://www.pjrc.com/teensy/td_download.html) | Microcontroller firmware, servo actuation and serial communication. |
| [Gmsh](https://gmsh.info/) | CAD mesh processing and wrist-assembly geometry export. |
| [Mermaid](https://mermaid.js.org/) | System architecture and state-machine diagrams. |

### 11.2 Prior Codebases and Calibration Resources

- [UR5e Camera Calibration Reference](https://github.com/phantom16361/ur5e-camera-calib/blob/main/reference/REFERENCE.md) — Existing wrist-camera calibration reference reused in the project's tool geometry configuration.

- [PickNik / MoveIt 2](https://github.com/moveit/moveit2) — MoveIt launch code credited to PickNik, Inc. (2021), originally authored by Denis Stogl, with the original copyright and licence notice retained.

- [RealSense Robot Description](https://github.com/realsenseai/realsense-ros/tree/ros2-master/realsense2_description) — Official D435 geometry referenced for wrist-camera modelling and collision representation.

### 11.3 Acknowledgements

The team would like to acknowledge the UNSW MTRN4231 teaching team and laboratory staff for the course resources and laboratory facilities that supported the development of this project.

We also acknowledge the open-source robotics community and the maintainers of the libraries and technical resources listed above.



