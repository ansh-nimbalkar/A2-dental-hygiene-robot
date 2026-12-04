# Autonomous Oral Hygiene Product Tester

**MTRN4231 Robotics Group Project | UNSW Sydney | UR5e · ROS 2 Humble · MoveIt 2**

Vision-guided UR5e platform for repeatable bench testing of oral hygiene products on a standardised 3D-printed dental model.

## Table of Contents

- [1. Project Overview](#1-project-overview)
   - [1.1 System Demonstration](#11-system-demonstration)
- [2. System Architecture](#2-system-architecture)
   - [2.1 ROS 2 Nodes, Topics, Services & Actions](#21-ros-2-nodes-topics-services--actions)
   - [2.2 Package-Level Architecture](#22-package-level-architecture)
   - [2.3 Closed-Loop Behaviour State Machine](#23-closed-loop-behaviour-state-machine)
   - [2.4 Node Descriptions](#24-node-descriptions)
   - [2.5 Custom Interfaces (`dental_interfaces`)](#25-custom-interfaces-dental_interfaces)
- [3. Technical Components](#3-technical-components)
   - [3.1 Computer Vision (`dental_perception` & `dental_target_manager`)](#31-computer-vision-dental_perception--dental_target_manager)
   - [3.2 Custom End-Effector & Motorised Tool Rack](#32-custom-end-effector--motorised-tool-rack)
   - [3.3 System Visualisation (RViz2 & MoveIt 2)](#33-system-visualisation-rviz2--moveit-2)
   - [3.4 Closed-Loop Operation](#34-closed-loop-operation)
- [4. Installation and Setup](#4-installation-and-setup)
   - [4.1 Software Prerequisites](#41-software-prerequisites)
   - [4.2 Build the Workspace](#42-build-the-workspace)
   - [4.3 Physical Setup](#43-physical-setup)
   - [4.4 Wiring and Hardware Connections](#44-wiring-and-hardware-connections)
   - [4.5 Arm Calibration and Configuration](#45-arm-calibration-and-configuration)
- [5. Running the System](#5-running-the-system)
   - [5.1 Simulation](#51-simulation)
   - [5.2 Real UR5e](#52-real-ur5e)
   - [5.3 Start a Cycle](#53-start-a-cycle)
   - [5.4 Expected Behaviour](#54-expected-behaviour)
   - [5.5 Troubleshooting](#55-troubleshooting)
- [6. Results and Demonstration](#6-results-and-demonstration)
   - [6.1 Performance Against Design Goals](#61-performance-against-design-goals)
   - [6.2 Robustness, Adaptability and Innovation](#62-robustness-adaptability-and-innovation)
- [7. Discussion and Future Work](#7-discussion-and-future-work)
   - [7.1 Challenges and Solutions](#71-challenges-and-solutions)
   - [7.2 Version 2.0](#72-version-20)
   - [7.3 Novelty](#73-novelty)
- [8. Contributors and Roles](#8-contributors-and-roles)
- [9. Repository Structure](#9-repository-structure)
- [10. References and Acknowledgements](#10-references-and-acknowledgements)
   - [10.1 Libraries and Tools](#101-libraries-and-tools)
   - [10.2 Prior Codebases](#102-prior-codebases)
   - [10.3 Acknowledgements](#103-acknowledgements)

## 1. Project Overview

**Problem.** Oral hygiene manufacturers, research engineers and QA teams need repeatable test conditions. Manual brushing varies in path, contact and timing, so product comparisons are inconsistent and repeated trials are labour-intensive.

**Customer.** Product test laboratories comparing brushes and cleaning procedures on a standard specimen. The printed jaw is a test specimen; the system is not a clinical device.

**Functionality.**

- Localises a movable jaw and tool rack on the table from coloured tape outlines.
- Picks up the brush from a motorised rack with a servo-locked end-effector.
- Inspects each tooth crown for simulated stains with the wrist RGB-D camera.
- Brushes the selected tooth, then re-inspects.
- Repeats until two consecutive clean inspections, or 3 attempts per tooth, then returns the brush and reports unresolved teeth.

### 1.1 System Demonstration

[![Demo Video](https://img.shields.io/badge/▶_Watch_Demo_Video-Google_Drive-4285F4?style=for-the-badge&logo=googledrive&logoColor=white)](https://drive.google.com/file/d/1M4ayrhbpzl0i348gjYW8aTB7iRmWhlsJ/view?usp=sharing)

Full autonomous cycle with closed-loop re-inspection and live RViz visualisation.

## 2. System Architecture

### 2.1 ROS 2 Nodes, Topics, Services & Actions

Circles are project nodes; rounded shapes are external systems.

```mermaid
%%{init: {"themeVariables": {"fontSize": "20px"}, "flowchart": {"nodeSpacing": 45, "rankSpacing": 60, "curve": "linear"}}}%%
flowchart LR
    CAM([/camera/camera<br/>RealSense])
    OP([Operator / CLI])
    MOVEIT([MoveIt 2 / UR5e Driver])
    TEENSY([Teensy 4.1<br/>Key + rack servos])

    subgraph VISION["Perception & jaw scene"]
        PERC((/perception))
        RACKP((/rack_perception))
        WC((/dental_workcell))
    end
    subgraph COORD["Cycle, targets & tool exchange"]
        SUP((/supervisor))
        TGT((/target_manager))
        RACKM((/rack_manager))
    end
    subgraph EXEC["Motion & actuation"]
        MOT((/motion))
        TOOL((/tool_control))
    end
    %% Topics: arrows follow published data.
    CAM -->|"/camera/camera/color/image_raw<br/>/camera/camera/color/camera_info<br/>/camera/camera/aligned_depth_to_color/image_raw"| PERC
    CAM -->|"/camera/camera/color/image_raw<br/>/camera/camera/color/camera_info<br/>/camera/camera/aligned_depth_to_color/image_raw"| RACKP
    PERC -->|"/dental/perception/findings"| TGT
    PERC -->|"/dental/perception/jaw_pose<br/>/dental/perception/jaw_tracking"| WC
    PERC -->|"/dental/perception/jaw_tracking"| SUP
    WC -->|"/dental/workcell/jaw_pose<br/>/dental/workcell/jaw_stable"| SUP
    RACKP -->|"/dental/perception/rack_coarse_pose<br/>/dental/perception/rack_pose"| RACKM

    %% Actions: goals, feedback and results.
    OP ==>|"/dental/supervisor/run_cycle<br/>/dental/supervisor/move_to_pose"| SUP
    SUP <==>|"/dental/perception/inspect"| PERC
    SUP <==>|"/dental/motion/move_to_pose<br/>/dental/motion/treat_target"| MOT
    SUP <==>|"/dental/tools/pick_tool<br/>/dental/tools/return_tool"| RACKM
    RACKM <==>|"/dental/motion/move_to_pose"| MOT
    RACKM <==>|"/dental/tools/change_tool"| TOOL

    %% Services: requests and responses.
    SUP <-.->|"/dental/targets/select"| TGT
    SUP <-.->|"/dental/workcell/lock_jaw"| WC
    SUP <-.->|"/dental/workcell/acquire_rack_coarse"| RACKM
    RACKM <-.->|"/dental/tools/lock<br/>/dental/tools/rack_clamp"| TOOL
    WC <-.->|"/get_planning_scene<br/>/apply_planning_scene"| MOVEIT
    RACKM <-.->|"/get_planning_scene<br/>/apply_planning_scene"| MOVEIT

    %% MoveIt action servers and the non-ROS servo connection.
    MOT <==>|"/move_action<br/>/execute_trajectory"| MOVEIT
    TOOL <-->|"USB serial: 9600 baud"| TEENSY

    classDef sense fill:#E0F2FE,stroke:#0369A1,stroke-width:2px,color:#0C4A6E
    classDef plan fill:#EDE9FE,stroke:#6D28D9,stroke-width:2px,color:#3B0764
    classDef act fill:#FFEDD5,stroke:#C2410C,stroke-width:2px,color:#7C2D12
    classDef ext fill:#F8FAFC,stroke:#64748B,stroke-width:1.5px,stroke-dasharray:5 3,color:#1E293B
    class PERC,RACKP,WC sense
    class SUP,TGT,RACKM plan
    class MOT,TOOL act
    class CAM,OP,MOVEIT,TEENSY ext
    style VISION fill:#0369A10D,stroke:#0369A1,stroke-dasharray:6 4
    style COORD fill:#6D28D90D,stroke:#6D28D9,stroke-dasharray:6 4
    style EXEC fill:#C2410C0D,stroke:#C2410C,stroke-dasharray:6 4
```

Solid: topics. Thick: actions. Dotted: services. Colour: blue perception, violet coordination, orange motion and actuation, grey dashed external. Visualisation topics (overlays, blemish markers, brushing path, depth cloud) and internal readiness, state and reset endpoints (`/dental/tools/prepare_cycle`, `/dental/tools/serial_ready`, `/dental/tools/attachment_state`, `/dental/workcell/rack_locked`, `/dental/supervisor/reset_after_stop`) are omitted for clarity.

### 2.2 Package-Level Architecture

```mermaid
%%{init: {"themeVariables": {"fontSize": "20px"}, "flowchart": {"nodeSpacing": 40, "rankSpacing": 55}}}%%
flowchart TD
    subgraph SHARED["Launch & shared resources"]
        BRINGUP["dental_bringup<br/>Real / fake workflow launches"]
        IFACES["dental_interfaces<br/>Messages, services & actions"]
        DESC["dental_description<br/>URDF, CAD meshes & fixture config"]
    end

    subgraph RUNTIME["Runtime packages"]
        PERC["dental_perception<br/>Jaw / rack localisation<br/>Tooth inspection"]
        TGT["dental_target_manager<br/>Target selection<br/>Transform findings to base_link"]
        WC["dental_workcell<br/>Jaw / tooth frames<br/>Fixture collision scene"]
        SUP["dental_supervisor<br/>Cycle sequencing<br/>Retries, cancellation & recovery"]
        TOOL["dental_tool_control<br/>Rack pickup / return sequencing<br/>Servos, serial & tool attachment"]
        MOT["dental_motion<br/>MoveIt planning & execution<br/>Cartesian brushing"]
    end

    %% Show shared support once, rather than repeating a link to every package.
    BRINGUP -.->|"Launch & configure"| RUNTIME
    IFACES -.->|"Shared ROS interfaces"| RUNTIME
    DESC -.->|"Geometry & configuration"| RUNTIME

    %% Main runtime collaborations; exact ROS endpoints are shown above.
    PERC -->|"Findings"| TGT
    SUP <-->|"SelectTarget"| TGT
    SUP <-->|"InspectTeeth"| PERC
    PERC -->|"Jaw pose & tracking"| WC
    WC -->|"Accepted jaw pose<br/>& stability"| SUP
    PERC -->|"Rack observations"| TOOL
    SUP <-->|"Pick / return tool"| TOOL
    SUP <-->|"MoveToPose<br/>TreatTarget"| MOT
    TOOL -->|"Rack approach<br/>& insertion moves"| MOT

    classDef sense fill:#E0F2FE,stroke:#0369A1,stroke-width:2px,color:#0C4A6E
    classDef plan fill:#EDE9FE,stroke:#6D28D9,stroke-width:2px,color:#3B0764
    classDef act fill:#FFEDD5,stroke:#C2410C,stroke-width:2px,color:#7C2D12
    classDef ext fill:#F8FAFC,stroke:#64748B,stroke-width:1.5px,stroke-dasharray:5 3,color:#1E293B
    classDef shared fill:#F1F5F9,stroke:#475569,stroke-width:1.5px,color:#1E293B
    class PERC,WC sense
    class SUP,TGT plan
    class MOT,TOOL act
    class BRINGUP,IFACES,DESC shared
    style SHARED fill:#4755690D,stroke:#475569,stroke-dasharray:6 4
    style RUNTIME fill:#64748B08,stroke:#64748B,stroke-dasharray:6 4
```

`dental_perception` holds both perception nodes; `dental_tool_control` holds rack sequencing and servo control. Real and fake launches share `workflow.launch.py`.

### 2.3 Closed-Loop Behaviour State Machine

Executed `dock_clean_undock` cycle. Colour: blue sensing, violet decisions, orange arm and servo motion, green success, red unresolved or stopped.

```mermaid
%%{init: {"themeVariables": {"fontSize": "20px"}}}%%
stateDiagram-v2
    direction TB
    state "Idle" as IDLE
    state "Validate request" as VALIDATE
    [*] --> IDLE
    IDLE --> VALIDATE : RunCycle request
    VALIDATE --> IDLE : Rejected
    VALIDATE --> ACTIVE : Accepted

    state "Autonomous cycle" as ACTIVE {
        [*] --> OVERVIEW
        state "Move to overview" as OVERVIEW
        state "Localise jaw and coarse rack" as LOCALISE
        OVERVIEW --> LOCALISE
        LOCALISE --> PICKUP

        state "1. Tool pickup / docking" as PICKUP {
            [*] --> PICK_SURVEY
            state "Survey and refine rack pose" as PICK_SURVEY
            state "Hover, unlock key and open rack" as PICK_PREP
            state "Descend with rack open" as PICK_INSERT
            state "Clamp rack, then lock key" as PICK_LOCK
            state "Open rack and lift tool" as PICK_LIFT
            PICK_SURVEY --> PICK_PREP
            PICK_PREP --> PICK_INSERT
            PICK_INSERT --> PICK_LOCK
            PICK_LOCK --> PICK_LIFT
            PICK_LIFT --> [*]
        }

        PICKUP --> VIEW
        state "2. Inspection and treatment" as VIEW {
            [*] --> INSPECTION_POSE
            state "Move to inspection" as INSPECTION_POSE
            state "Settle and inspect teeth" as INSPECT
            state "Confirm with a fresh inspection" as CONFIRM
            state "Select an eligible tooth" as SELECT
            state "Approach and treat" as TREAT
            state "Retract and return to inspection" as RETRACT
            state "Clean confirmed" as CLEAN
            state "Record unresolved blemishes" as UNRESOLVED
            INSPECTION_POSE --> INSPECT
            INSPECT --> CONFIRM : No blemishes
            CONFIRM --> CLEAN : Also clean
            CONFIRM --> SELECT : Blemish detected
            INSPECT --> SELECT : Blemishes detected
            SELECT --> TREAT : Eligible target
            TREAT --> RETRACT
            RETRACT --> INSPECT
            SELECT --> UNRESOLVED : No eligible target remains
            CLEAN --> [*]
            UNRESOLVED --> [*]
        }

        VIEW --> RETURN
        state "3. Tool return / undocking" as RETURN {
            [*] --> RETURN_SURVEY
            state "Survey and refine rack pose" as RETURN_SURVEY
            state "Open rack and move above entrance" as RETURN_PREP
            state "Lower tool to the release pose" as RETURN_INSERT
            state "Clamp rack, then unlock key" as RETURN_UNLOCK
            state "Lift empty arm" as RETURN_LIFT
            RETURN_SURVEY --> RETURN_PREP
            RETURN_PREP --> RETURN_INSERT
            RETURN_INSERT --> RETURN_UNLOCK
            RETURN_UNLOCK --> RETURN_LIFT
            RETURN_LIFT --> [*]
        }

        state "Return to overview" as PARK
        state NEXT <<choice>>
        state "Wait 3 seconds at overview" as PAUSE
        RETURN --> PARK
        PARK --> NEXT
        NEXT --> PAUSE : Repeat enabled
        PAUSE --> OVERVIEW : Reacquire both fixtures
        NEXT --> [*] : Single cycle or repeat disabled
        PAUSE --> [*] : Repeat disabled during pause
    }

    state "Cycle complete" as RESULT
    state "Stopped / cancelled" as STOPPED
    ACTIVE --> RESULT : Finished
    ACTIVE --> STOPPED : Fault or cancellation in any phase
    RESULT --> IDLE
    STOPPED --> IDLE

    classDef sense fill:#E0F2FE,stroke:#0369A1,stroke-width:2px,color:#0C4A6E
    classDef plan fill:#EDE9FE,stroke:#6D28D9,stroke-width:2px,color:#3B0764
    classDef act fill:#FFEDD5,stroke:#C2410C,stroke-width:2px,color:#7C2D12
    classDef ok fill:#DCFCE7,stroke:#15803D,stroke-width:2px,color:#14532D
    classDef fault fill:#FFE4E6,stroke:#BE123C,stroke-width:2px,color:#881337
    class OVERVIEW,LOCALISE,INSPECTION_POSE,INSPECT,CONFIRM,PICK_SURVEY,RETURN_SURVEY,PAUSE,PARK sense
    class IDLE,VALIDATE,SELECT plan
    class PICK_PREP,PICK_INSERT,PICK_LOCK,PICK_LIFT,TREAT,RETRACT,RETURN_PREP,RETURN_INSERT,RETURN_UNLOCK,RETURN_LIFT act
    class CLEAN,RESULT ok
    class UNRESOLVED,STOPPED fault
```

| Rule | Default |
| :--- | :--- |
| Treatment attempts per tooth | 3, then the tooth is excluded |
| Inspection attempts | Up to 3 fresh batches total: initial attempt + 2 retries for recognised transient failures |
| Completion | 2 consecutive valid clean inspections |
| Missing or invalid data | Never counts as clean |
| Unresolved stain | Tool returned, `success: false` |
| Unrecovered fault or cancellation | Sequence stops; flagged stop/contact faults need operator reset |

`clean_undock` skips pickup. `clean_only` also skips rack localisation and return, and keeps the tool at inspection.

### 2.4 Node Descriptions

Eight project nodes (six C++, two Python), launched by `dental_bringup/workflow.launch.py`.

| Node | Package | Function | Main Interfaces |
| :--- | :--- | :--- | :--- |
| `/supervisor` (C++) | `dental_supervisor` | Runs the cycle state machine, execution permissions, attempt limits, cancellation and repeat | `/dental/supervisor/run_cycle`, `/dental/supervisor/move_to_pose` |
| `/perception` (C++) | `dental_perception` | Localises the jaw, inspects crowns, publishes findings and overlays | `/dental/perception/inspect`, `/dental/perception/findings` |
| `/rack_perception` (Python) | `dental_perception` | Estimates coarse and fine rack pose from tape outline and L key | `/dental/perception/rack_coarse_pose`, `/dental/perception/rack_pose` |
| `/target_manager` (C++) | `dental_target_manager` | Filters findings by confidence, geometry and excluded teeth; transforms the target to `base_link` | `/dental/targets/select` |
| `/dental_workcell` (C++) | `dental_workcell` | Holds fixture and safety-plane collision objects, broadcasts tooth frames, locks the jaw pose | `/dental/workcell/jaw_pose`, `/dental/workcell/lock_jaw` |
| `/motion` (C++) | `dental_motion` | MoveIt 2 transits, Cartesian approaches and brushing strokes with trajectory checks | `/dental/motion/move_to_pose`, `/dental/motion/treat_target` |
| `/rack_manager` (Python) | `dental_tool_control` | Sequences pickup and return, attaches the tool in the planning scene | `/dental/tools/pick_tool`, `/dental/tools/return_tool` |
| `/tool_control` (C++) | `dental_tool_control` | Drives key and rack servos over serial, checks Teensy acknowledgements | `/dental/tools/change_tool`, `/dental/tools/rack_clamp` |

### 2.5 Custom Interfaces (`dental_interfaces`)

Four messages, one service and five actions. Positions in metres, normals as unit vectors.

| Interface | Key Fields | Purpose |
| :--- | :--- | :--- |
| [DentalFinding.msg](src/dental_interfaces/msg/DentalFinding.msg) | `tooth_id`, `issue_type`, `position`, `surface_normal`, `confidence` | One detected deposit |
| [DentalFindingArray.msg](src/dental_interfaces/msg/DentalFindingArray.msg) | `header`, `findings[]` | One inspection batch; empty means clean only after a successful inspection |
| [DentalTarget.msg](src/dental_interfaces/msg/DentalTarget.msg) | `header`, `finding` | Selected target in `base_link` |
| [JawTracking.msg](src/dental_interfaces/msg/JawTracking.msg) | `state`, `marker_count`, `inspection_ready` | Jaw tracking status: `TRACKING`, `OCCLUDED` or `INVALID` |
| [SelectTarget.srv](src/dental_interfaces/srv/SelectTarget.srv) | `findings`, `excluded_tooth_ids[]` → `has_target`, `target` | Picks the highest-confidence eligible finding (≥ 0.75) |
| [RunCycle.action](src/dental_interfaces/action/RunCycle.action) | `procedure`, `execute` → `treated_count` | Top-level cycle trigger |
| [InspectTeeth.action](src/dental_interfaces/action/InspectTeeth.action) | `region_id` → `findings` | One inspection pass |
| [MoveToPose.action](src/dental_interfaces/action/MoveToPose.action) | `target_pose`, `planning_mode`, `execute` → `planned`, `executed` | Supervised or direct arm motion |
| [TreatTarget.action](src/dental_interfaces/action/TreatTarget.action) | `target`, `tool_id: "toothbrush"`, `execute`, `noncontact_rehearsal` → `contact_started` | Brushing pass on one target |
| [ChangeTool.action](src/dental_interfaces/action/ChangeTool.action) | `tool_id` | Tool pickup, return and servo actuation |

All actions return `success` and `message` and publish `phase` feedback. The detector emits `ISSUE_STAIN`; `ISSUE_PLAQUE` and `ISSUE_OTHER` are reserved.

Both `/dental/tools/pick_tool` and `/dental/tools/return_tool` require `tool_id: "brush"`; `/dental/tools/change_tool` also accepts `"none"`. `contact_started` records treatment execution dispatch, including rehearsal or partial execution; it does not confirm physical contact.

## 3. Technical Components

### 3.1 Computer Vision (`dental_perception` & `dental_target_manager`)

1. **Calibrated input.** Wrist D435 colour, `CameraInfo` and optional aligned depth. Camera-to-tool calibration and TF at image time map pixels to `base_link`.
2. **Fixture localisation.** HSV masks extract the jaw's orange outline with green corner key and the rack's green outline with orange L. Undistorted rays meet the known fixture plane; a CAD edge fit gives X, Y and yaw. The colour keys remove the 180° ambiguity.
3. **Rack refinement.** The overview gives a coarse rack pose. A close near-vertical survey refines it, and CAD offsets locate the tool bore. A YOLOv8-pose rack detector was trialled and dropped for poor accuracy.
4. **Crown inspection.** Three fresh stationary frames are median-fused. Crown masks projected from tooth TFs limit detection to each tooth. The white reference is the 95th-percentile crown brightness. Pixels below 0.60 × white form candidate regions; regions smaller than 3 pixels are ignored. A remaining region is a stain only if it contains at least 3 pixels darker than min(70, 0.40 × white), otherwise it is treated as shadow and the inspection fails rather than reporting clean. Ray–crown intersection gives the 3D point; CAD gives the surface normal.
5. **Confidence.** `0.70 + 0.20 × (white − mean stain brightness) / white + 0.09 × (depth-supported crown fraction)`, clamped to 0.99. Darker stains and stronger depth support score higher.
6. **Target selection.** `/dental/targets/select` applies the 0.75 confidence threshold and attempt limit, then transforms the target to `base_link`.

`depth_verification:=true` adds depth consistency checks on the jaw base, crowns and rack edges. With it off, localisation uses calibrated RGB and CAD geometry only.

| Jaw: initial orientation | Jaw: rotated |
| :---: | :---: |
| ![Jaw localisation, initial orientation](docs/images/jaw_localisation_straight.jpeg) | ![Jaw localisation, rotated](docs/images/jaw_localisation_rotated.jpeg) |

| Rack coarse | Rack fine A | Rack fine B |
| :---: | :---: | :---: |
| ![Coarse rack localisation](docs/images/rack_coarse_localisation.jpeg) | ![Fine rack localisation A](docs/images/rack_fine_localisation_a.jpeg) | ![Fine rack localisation B](docs/images/rack_fine_localisation_b.jpeg) |

### 3.2 Custom End-Effector & Motorised Tool Rack

- **End-effector.** Dovetail mount on the UR5e wrist. A servo turns a key through a hex coupler to lock or release the brush lugs.
- **Tool rack.** Holds the brush in a flared seat. A servo-driven pinion closes two slider jaws on the shank so the key can lock or unlock against a fixed tool.

| RViz model | Rack and jaw in RViz |
| :---: | :---: |
| <img src="docs/images/rviz_end_effector.jpeg" alt="RViz end-effector and brush" width="380"> | <img src="docs/images/rviz_jaw_and_rack_closeup.jpeg" alt="RViz rack, jaw and tooth frames" width="560"> |

| End-effector | Tool rack | Dental jaw |
| :---: | :---: | :---: |
| <img src="docs/images/physical_end_effector_detail.jpeg" alt="End-effector on the UR5e wrist" width="280"> | <img src="docs/images/tool_rack_updated1.jpeg" alt="Tool rack with green outline and orange L key" width="280"> | <img src="docs/images/jaw_model_updated.jpeg" alt="Dental jaw with orange outline and green key" width="240"> |
| *Coupler and wiring on the wrist* | *Rack v11, green outline, orange L key* | *Jaw v12, orange outline, green key* |

<p align="center">
  <img src="docs/images/full_implementation_hardware.jpeg" alt="UR5e with end-effector and brush above the tool rack and dental jaw" width="640">
</p>

*Full hardware: UR5e with end-effector and brush, tool rack and dental jaw.*

#### Engineering Drawings

Each set: general arrangement sheet (views, key dimensions, datums) and exploded sheet (assembly sequence, BOM). Select a preview to open the PDF.

| End-Effector Assembly | Tool Rack Station |
| :---: | :---: |
| [<img src="docs/drawings/EE_sheet1_preview.png" alt="End-effector drawing, sheet 1" width="420">](docs/drawings/MTRN4231_EE_drawings.pdf) | [<img src="docs/drawings/Rack_sheet1_preview.png" alt="Tool rack drawing, sheet 1" width="420">](docs/drawings/MTRN4231_Rack_drawings.pdf) |
| MTRN4231-EE-001 - A3, 2 sheets | MTRN4231-RK-001 - A3, 2 sheets |
| [**Open drawing set (PDF)**](docs/drawings/MTRN4231_EE_drawings.pdf) | [**Open drawing set (PDF)**](docs/drawings/MTRN4231_Rack_drawings.pdf) |

#### Control and Integration

| Channel | Teensy Pin | Mechanism | Positions |
| :--- | :--- | :--- | :--- |
| 0 | 3 | End-effector key (SF3218MG) | `UNLOCK 0°`, `LOCK 55°` |
| 1 | 5 | Rack jaws (SF3218MG) | `OPEN 0°`, `HOLD 100°`, `CLAMP 102°` |

- **Protocol.** `tool_control` sends `S <ch> <angle>` at 9600 baud. Firmware (`firmware/end_effector/servo_controller.ino`) replies `OK <ch> <angle>` after settling, or `ERR <reason>`. No reply within 3.0 s aborts the step.
- **Limits.** Angle limits are enforced in firmware. Servos never move together because they share the I/O box 5 V.
- **Pickup sequence.** Hover above rack → unlock key, open jaws → descend → clamp shank → lock key → open jaws → attach tool in the planning scene → lift.
- **Tool state.** Tracked in software; there is no presence sensor.

### 3.3 System Visualisation (RViz2 & MoveIt 2)

RViz2 (`workflow.rviz`) with the MoveIt 2 MotionPlanning plugin, all in `base_link`.

| Display | Shows |
| :--- | :--- |
| Workcell | UR5e, camera, end-effector, jaw, rack, table and safety planes; tool attached or parked |
| TF frames | Jaw, each tooth, wrist camera and brush TCP |
| Image panels | Jaw and rack edge fits, keys, fit errors, tooth inspection with flagged crowns |
| Markers | Red 3D stain markers with tooth ID and confidence |
| Motion | Planned trajectories and brushing paths before execution |

<p align="center">
  <img src="docs/images/rviz_integrated_perception.jpeg" alt="RViz workcell with jaw and rack localisation panels" width="760">
</p>

| Fixture and tooth frames | Planning scene |
| :---: | :---: |
| ![Localised fixtures and tooth frames](docs/images/rviz_fixture_top_view.jpeg) | ![Robot and collision geometry](docs/images/rviz_planning_scene.jpeg) |

### 3.4 Closed-Loop Operation

| Feedback | Adaptation |
| :--- | :--- |
| Fixture poses (camera) | Collision meshes, tooth frames and rack approach poses update each cycle; fixtures can move between runs |
| Crown inspection (camera) | Next target is the highest-confidence eligible stain: re-brush, switch tooth or finish |
| Action and servo results | Supervisor advances only on success; unrecovered failures stop the cycle |

With `repeat_cycles: true`, one `RunCycle` goal loops: overview → localise → pick → inspect/treat → return → 3 s pause → repeat. Each loop re-localises both fixtures and resets attempt counts. Feedback phases `CYCLE_COMPLETE_n`, `WAITING_AT_OVERVIEW` and `STARTING_CYCLE_n` mark the transitions.

## 4. Installation and Setup

### 4.1 Software Prerequisites

Ubuntu 22.04, ROS 2 Humble, and the course [MoveIt 2](https://moveit.picknik.ai/humble/doc/tutorials/getting_started/getting_started.html) and [UR driver](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver/tree/humble) workspaces at `~/ws_moveit2` and `~/ws_ur_driver` (paths used by `scripts/source_ros.sh`).

### 4.2 Build the Workspace

```bash
git clone https://github.com/UNSW-MTRN4231/A2-dental-hygiene-robot.git
cd A2-dental-hygiene-robot
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-rosdep
sudo rosdep init   # first time only
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
source scripts/source_ros.sh --underlays-only
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -y   # includes realsense2_camera
colcon build --symlink-install --packages-up-to dental_bringup --parallel-workers 2
source scripts/source_ros.sh
```

### 4.3 Physical Setup

Arm powered on, pendant in manual mode.

1. **UR5e Ethernet.** Connect the control box to the PC. Configure the PC’s wired interface with an unused address on the robot’s subnet; for example, `192.168.0.77` Confirm connectivity with `ping 192.168.0.100`. Set the External Control URCap’s host address to the **PC’s wired IP**, then load a pendant program containing ROS 2 External Control.
2. **End-effector.** Slide the end-effector lid dovetail into the attachment point mounted on the UR5e wrist until fully seated. Plug the wrist 3-pin power and 8-pin data connectors into the servo leads.
3. **Camera.** The D435 is pre-mounted on the wrist. Connect its USB cable to the PC.
4. **Teensy 4.1.** Flash `firmware/end_effector/servo_controller.ino` (Arduino IDE + Teensyduino). Connect by USB. Add serial access once: `sudo usermod -aG dialout $USER`, then log out and in. Check: send `S 0 0` at 9600 baud and expect `OK 0 0`.
5. **Wire the servos.** Follow [Wiring and Hardware Connections](#44-wiring-and-hardware-connections) below. Check the rack servo power polarity with a multimeter before applying power.
6. **Tool rack.** Place on the table in the overview camera's view with the green outline and L key visible. Park the brush in the seat; the firmware starts the jaws at `CLAMP`.
7. **Dental jaw.** Place flat on the table, clear of the rack, at any position and yaw within the camera's view.

### 4.4 Wiring and Hardware Connections

<p align="center">
  <img src="docs/wiring/wiring_pin_level_v2.png" alt="Pin-level wiring of the Teensy, I/O box, wrist connectors and servos" width="720">
</p>

Key servo signal runs through the arm (I/O box D1 to wrist D1); rack servo signal runs across the table to Teensy pin 5. Both servos use the I/O box 5 V.

### 4.5 Arm Calibration and Configuration

Run the following once per session in the workflow terminal. Extract fresh factory kinematics whenever using a different arm. `DENTAL_LAB_DIR` selects the station configuration; the supplied demo profile is an example:

```bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
source scripts/source_ros.sh
export ROBOT_IP=192.168.0.100
export DENTAL_LAB_DIR="$PWD/calibration/demo_20261130_armA"
export UR_CALIBRATION="/tmp/dental_ur5e_$(date +%Y%m%d_%H%M%S).yaml"
ros2 launch dental_bringup calibrate_robot.launch.py \
  robot_ip:="$ROBOT_IP" target_filename:="$UR_CALIBRATION"
```

Wait for `Calibration correction done`.

| File | Required Configuration |
| :--- | :--- |
| `$UR_CALIBRATION` | Fresh factory kinematics from the connected UR5e (written by the command above) |
| `$DENTAL_LAB_DIR/workcell.yaml` | Table and safety-plane geometry in `base_link`; `profile: real`, `calibrated: true` |
| `$DENTAL_LAB_DIR/tool_geometry.yaml` | End-effector mount, brush TCP and wrist-camera transform; `brush.calibrated: true` |
| `$DENTAL_LAB_DIR/perception.yaml` | Fixture geometry, HSV thresholds and view settings; `jaw_tape_layout_verified: true` |

On the real arm, `RunCycle` is rejected unless all three calibration flags are `true`. The three configuration flags record operator verification of the corresponding geometry and layout.

## 5. Running the System

Run one workflow at a time. Source each new terminal from the repository root:

```bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
source scripts/source_ros.sh
```

### 5.1 Simulation

Fake UR5e, synthetic camera, perception, tool control and RViz:

```bash
ros2 launch dental_bringup simulation.launch.py \
  ros_domain_id:="$ROS_DOMAIN_ID" \
  enable_tool_return:=true allow_fake_execution:=true \
  treatment_mode:=brush
```

### 5.2 Real UR5e

One launch starts the driver, MoveIt, all eight nodes, the D435 and RViz:

```bash
ros2 launch dental_bringup real_workflow.launch.py \
  robot_ip:="$ROBOT_IP" \
  kinematics_params_file:="$UR_CALIBRATION" \
  workcell_config:="$DENTAL_LAB_DIR/workcell.yaml" \
  tool_geometry_file:="$DENTAL_LAB_DIR/tool_geometry.yaml" \
  perception_config:="$DENTAL_LAB_DIR/perception.yaml" \
  launch_cameras:=true enable_perception:=true enable_tool_return:=true \
  treatment_mode:=brush allow_real_contact_execution:=true \
  allow_real_execution:=true depth_verification:=false
```

Then press play on the pendant's External Control program. Arm calibration (4.5) and pressing play are once per session; each cycle is started by one action goal (5.3).

### 5.3 Start a Cycle

In a second terminal:

```bash
ros2 action send_goal /dental/supervisor/run_cycle \
  dental_interfaces/action/RunCycle \
  "{region_id: '', execute: true, procedure: 'dock_clean_undock'}" --feedback
```

| Procedure | Start State | Sequence |
| :--- | :--- | :--- |
| `dock_clean_undock` | Tool in rack | Pick → clean → return → overview |
| `clean_undock` | Tool on arm | Clean → return → overview |
| `clean_only` | Tool on arm | Clean, keep tool |

For `clean_undock` with a hand-fitted tool, lock it first: `ros2 service call /dental/tools/lock std_srvs/srv/SetBool '{data: true}'`.

Repeat mode requires the full `dock_clean_undock` procedure. Set `repeat_cycles` to `false` before requesting `clean_undock` or `clean_only`.

| Action | Command |
| :--- | :--- |
| Enable repeat (before sending the goal) | `ros2 param set /supervisor repeat_cycles true` |
| Stop repeating after this cycle | `ros2 param set /supervisor repeat_cycles false` |
| Cancel | Ctrl+C in the goal terminal, or `ros2 service call /dental/supervisor/run_cycle/_action/cancel_goal action_msgs/srv/CancelGoal '{}'` |
| Reset after a stop/contact fault | `ros2 service call /dental/supervisor/reset_after_stop std_srvs/srv/Trigger '{}'` |

Before calling `reset_after_stop`, confirm that the arm is stationary and the brush is physically clear of the jaw.

### 5.4 Expected Behaviour

Feedback streams phases in order, for example:

```text
MOVING_TO_OVERVIEW → LOCALISING_JAW → COARSE_LOCALISING_RACK → PICKING_TOOL
→ MOVING_TO_INSPECTION → INSPECTING → APPROACHING_… → BRUSHING_… → RETRACTING
→ RETURNING_TO_INSPECTION → CONFIRMING_CLEAN → RETURNING_TOOL → RETURNING_TO_OVERVIEW
```

A clean jaw returns `success: true` with `treated_count`. A stain left after 3 attempts returns the tool and reports `success: false`. The default simulation keeps its stain, so it ends unresolved.

### 5.5 Troubleshooting

| Symptom | Fix |
| :--- | :--- |
| `Expected one Teensy under /dev/serial/by-id` | Connect exactly one Teensy, or pass `tool_serial_port:=/dev/serial/by-id/<device>` |
| Teensy not recognised | In a VM, attach the Teensy USB device to the VM. Check the port with `ls /dev/ttyACM*`; if it is not `/dev/ttyACM0` (e.g. `/dev/ttyACM1`), pass `tool_serial_port:=/dev/ttyACM1` |
| Serial permission error | Add the user to `dialout`, then log out and in |
| `RunCycle rejected: real verification flags` | Set the calibration flags after the corresponding geometry and layout have been validated [4.5](#45-arm-calibration-and-configuration) |
| Robot does not move after launch | Press play on the External Control program; check `allow_real_execution:=true` |
| Jaw tracking `OCCLUDED` or `INVALID` | Clear the view, fix peeling tape, even out lighting |
| Teensy resets or servo twitches | 5 V brownout on the I/O box; command one servo at a time |

## 6. Results and Demonstration

### 6.1 Performance Against Design Goals

| Metric | Design Target | Measured | Trials | Status |
| :--- | :--- | :--- | :--- | :---: |
| Jaw localisation RMS edge-fit error | ≤ 5 mm | 1.01 to 1.07 mm | 2 orientations | Met |
| Rack fine localisation RMS edge-fit error | ≤ 5 mm | 1.07 to 1.13 mm | 2 orientations | Met |
| Stain detection rate | ≥ 90% | 92% (23/25) | 25 stain placements | Met |
| Tool-tip positioning error | ≤ 5.0 mm | < 2 mm (ruler and visual check against the target crown) | 18 runs | Met |
| Stain removal | ≥ 75% | 100% (20/20) | 20 stains | Met |
| Tool pickup and return | No failed lifts | 90% (18/20), brush seated in the rack in the correct orientation | 20 runs | Not met |
| Full cycle time (pickup, treatment, return) | ≤ 120 s per treated tooth | 80% (12/15) within 120 s | 15 runs | Partially met |
| Full-cycle success | ≥ 80% | 87% (13/15) | 15 runs | Met |

Full-cycle success counts runs that completed pickup, inspection, treatment and return without operator intervention, regardless of cycle time. Tool pickup missed its target in 2 of 20 runs; the key lock sensor planned for [Version 2.0](#72-version-20) would let the system detect a failed engagement before lifting. The [demo video](https://drive.google.com/file/d/1M4ayrhbpzl0i348gjYW8aTB7iRmWhlsJ/view?usp=sharing) was recorded with cautious approach speeds around the tool rack and jaw model, so its cycle (2 min 36 s) runs longer than the timed trials. The demo video and [Section 3.1](#31-computer-vision-dental_perception--dental_target_manager) images show operation. Fit error is agreement between detected tape edges and the CAD outline, not independently measured position error.

### 6.2 Robustness, Adaptability and Innovation

- **Movable fixtures.** Jaw and rack are re-localised every cycle; no fixed placement.
- **Bounded closed loop.** 3 attempts per tooth; up to 3 inspection batches (initial attempt + 2 retries for recognised transient failures); 2 clean confirmations.
- **Safeguards.** Execution needs explicit launch permissions. Real transits default to velocity scaling 0.15 and acceleration scaling 0.10. Cartesian paths must plan to 100% before execution. Table, rear and right safety planes and a ceiling are collision objects.
- **Fault handling.** Unrecovered motion, perception or tool faults stop the cycle; `BusyGuard` releases the motion lock on every exit path, and stop or contact faults need an operator reset.
- **Autonomous tool exchange.** Two-servo rack and key let the arm pick up and return the brush without an operator.

## 7. Discussion and Future Work

### 7.1 Challenges and Solutions

| Challenge | Solution | Trade-off |
| :--- | :--- | :--- |
| Marker-based jaw localisation was brittle (still selectable with `jaw_localization:=aruco`) | Tape outlines with asymmetric colour keys, fitted to CAD edges | Sensitive to lighting, shadow and tape condition |
| Mapping pixels to brush targets | Calibrated rays, CAD crown masks and CAD normals; optional depth checks | Accuracy depends on hand-eye and TCP calibration |
| Rack localisation for tool exchange | Colour-edge fit with a close fine survey; a trained YOLOv8-pose detector was trialled and dropped | Requires an extra survey move before each exchange |
| Engaging a tool with only two servos | Rack clamps the shank while the wrist key turns | Rack must be finely localised before every exchange |
| Safe contact brushing | Slow Cartesian strokes (±2.5 mm, 35 mm/s) offset along the tooth normal | Position control only; no force feedback |

### 7.2 Version 2.0

- Adaptive colour thresholds for lighting robustness.
- Hall or limit sensor on the key to confirm tool lock before lifting.
- Force-controlled brushing using the UR5e F/T sensor (guard currently disabled, `brushing.maximum_force_n: 0.0`).
- Plaque and other deposit classes (reserved in `DentalFinding`).
- Logged repeated trials for every design target.

### 7.3 Novelty

- Treatment is chosen from inspection, so only stained teeth are brushed and each pass is verified.
- Servo-locked tool exchange with an active rack, built from the two supplied servos.
- ArUco-free fixture localisation that tolerates moved or rotated fixtures between runs.

## 8. Contributors and Roles

| Member | Responsibility |
| :--- | :--- |
| Ansh Nimbalkar | ROS 2 architecture and integration: supervisor, MoveIt 2 motion, perception, workcell and URDF, colour-strip jaw and rack localisation, closed-loop inspection and brushing, tool-exchange integration, launch files |
| David Hong | Mechanical and hardware: end-effector, motorised tool rack and dental jaw CAD and drawings, Teensy firmware, wiring, tool control node and servo calibration |
| Charchit Bhatnagar | Manual Teensy servo testing, demo video, README results section, wiring, code to connect with end effector, soldering and assistance to make final product robust |
| Pradheep Janakiraman | Early perception and YOLO prototypes (not integrated), README images and references |

## 9. Repository Structure

```text
A2-dental-hygiene-robot/
├── calibration/      Demo workcell, tool and perception configuration
├── docs/             CAD, drawings, wiring, images and design notes
├── firmware/         Teensy servo controller
├── scripts/          ROS sourcing, CAD export and tests
└── src/              Nine ROS 2 packages (below)
```

| Package | Contents |
| :--- | :--- |
| `dental_bringup` | Real, fake and calibration launch files |
| `dental_description` | URDF/xacro, CAD meshes, fixture config |
| `dental_interfaces` | Custom messages, service and actions |
| `dental_perception` | Jaw and rack localisation, tooth inspection |
| `dental_target_manager` | Target filtering and transform |
| `dental_supervisor` | Cycle state machine |
| `dental_motion` | MoveIt 2 planning and brushing |
| `dental_tool_control` | Rack manager and servo control |
| `dental_workcell` | Collision scene and tooth frames |

## 10. References and Acknowledgements

### 10.1 Libraries and Tools

| Software | Use |
| :--- | :--- |
| [ROS 2 Humble](https://docs.ros.org/en/humble/) | Communication, custom interfaces, actions, services, TF2 |
| [MoveIt 2](https://moveit.picknik.ai/humble/) | Collision-aware planning, Cartesian trajectories |
| [OMPL](https://ompl.kavrakilab.org/) | RRTConnect planner |
| [Universal Robots ROS 2 Driver](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver) | UR5e control and calibration |
| [RealSense ROS](https://github.com/realsenseai/realsense-ros) | D435 driver and camera description |
| [OpenCV](https://docs.opencv.org/4.x/) | Colour segmentation, fixture localisation, stain detection |
| [RViz2](https://github.com/ros2/rviz) | Robot, frame and workcell visualisation |
| [NumPy](https://numpy.org/), [PyYAML](https://pyyaml.org/) | Numerical processing, configuration files |
| [Teensyduino](https://www.pjrc.com/teensy/td_download.html) | Teensy firmware toolchain |
| [Gmsh](https://gmsh.info/) | CAD to mesh export |
| [Ultralytics YOLOv8](https://github.com/ultralytics/ultralytics) | Trialled rack detector (not in final system) |
| [Mermaid](https://mermaid.js.org/) | Architecture and state diagrams |

### 10.2 Prior Codebases

- [UR5e Camera Calibration](https://github.com/phantom16361/ur5e-camera-calib): reference for wrist camera calibration and tool geometry.
- [MoveIt 2 source](https://github.com/moveit/moveit2): launch configuration adapted from PickNik, Inc. and Denis Stogl; original copyright and licence notices retained.
- [RealSense ROS](https://github.com/realsenseai/realsense-ros): camera description and geometry.
- MTRN4231 (UNSW Sydney) course material: UR5e workcell, quick-release interface and wrist camera mount.

### 10.3 Acknowledgements

- Alex Cronin, lab demonstrator, for lab support and feedback.
- Will Midgley, for project support.
- Jade Gavin, for suggesting coloured tape outlines for jaw and rack localisation.
- The MTRN4231 teaching team and laboratory staff, for facilities and technical support.
