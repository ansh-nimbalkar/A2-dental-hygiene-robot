# Autonomous Oral Hygiene Product Tester

**MTRN4231 Robotics Group Project | UNSW Sydney | UR5e · ROS 2 Humble · MoveIt 2**

A vision-guided robotic platform for repeatable bench testing of oral hygiene products on a standardised printed dental model. The system combines camera-based localisation, targeted treatment planning, and visual re-inspection.

## Table of Contents

- [Project Overview](#project-overview)
- [System Architecture](#system-architecture)
- [Technical Components](#technical-components)
- [Installation and Setup](#installation-and-setup)
- [Running the System](#running-the-system)
- [Results and Demonstration](#results-and-demonstration)
- [Discussion and Future Work](#discussion-and-future-work)
- [Contributors and Roles](#contributors-and-roles)
- [Repository Structure](#repository-structure)
- [References and Acknowledgements](#references-and-acknowledgements)

## Project Overview

Oral-hygiene product manufacturers, research engineers and quality-assurance teams need consistent test conditions to compare product performance. Manual brushing varies in motion, duration and surface coverage, making comparisons difficult and repeated trials labour-intensive. The Autonomous Oral Hygiene Product Tester addresses this problem by automating a targeted brushing workflow on a standardised 3D-printed dental model, aiming to improve consistency while minimising human intervention.

The UR5e platform combines a wrist-mounted camera, a custom brush end-effector and a motorised tool rack. Vision localises the movable jaw and rack from coloured fixture outlines and identifies simulated deposits on individual teeth. The robot retrieves the brush, performs controlled brushing motions at the detected targets, and visually re-inspects after each pass. This standardises commanded motion and timing while adapting treatment to the observed condition of the teeth.

During a full cycle, treatment is limited to three attempts per tooth. The robot returns the tool and moves to overview when cleaning is confirmed or the attempt limit is reached, reporting any unresolved deposits. Tool handling, inspection and treatment proceed automatically after operator setup and initiation; motion, perception or tool-control faults stop the sequence for operator recovery.

### System Demonstration

[![Demo Video](https://img.shields.io/badge/▶_Watch_Demo_Video-Google_Drive-4285F4?style=for-the-badge&logo=googledrive&logoColor=white)](https://drive.google.com/file/d/1Hx7WuVAROBA7CWRqgn1Lx4c8GP4Y_ylD/view?usp=drive_link)

Watch the autonomous cleaning cycle, including closed-loop visual re-inspection and live RViz visualisation.

## System Architecture

### ROS 2 Nodes, Topics, Services & Actions

Main ROS graph: circles are project nodes; rounded shapes are external systems. Links show fully qualified interface names.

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
```

Solid links are topics; thick links are actions; dotted links are services. The labelled serial link is not ROS. Aligned depth is optional. Diagnostic outputs and recovery services are omitted; the interface tables below give custom types and fields.

---

### Package-Level Architecture

Rectangles are ROS 2 packages, grouped by responsibility.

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
```

Dotted links show launch/shared resources; solid links show runtime collaboration. `dental_perception` contains both perception nodes; `dental_tool_control` contains rack sequencing and servo control. The real and fake workflow launches share `workflow.launch.py`.

---

### Closed-Loop Behaviour State Machine

Executed `dock_clean_undock` cycle. Unresolved blemishes lead to tool return; faults and cancellation stop further motion requests.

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
```

Defaults: **three treatment attempts per tooth**, up to **three fresh batches** for transient inspection failures, and **two consecutive valid clean inspections** before success. Missing or invalid data never counts as clean. The rack remains clamped around the deposited tool.

Unresolved blemishes produce `success: false` after tool return. Full-procedure repeat mode restarts after a three-second overview pause following either clean or unresolved outcomes; faults stop it. `clean_undock` skips pickup; `clean_only` also skips rack acquisition/return and retains the tool at inspection. Explicit procedures confirm operator-prepared tool state; plan-only requests do not execute this sequence.

Accepted jaw poses update collision geometry and tooth TFs. Faults/cancellation cancel active requests; flagged stop/contact faults require operator recovery acknowledgement.

### Node Descriptions

The full workflow uses **eight project nodes: six C++ and two Python**, launched through `dental_bringup/workflow.launch.py`.

| ROS Node | Package / Executable | Responsibility | Main Interfaces |
| :--- | :--- | :--- | :--- |
| **`/supervisor`** (C++) | `dental_supervisor`<br/>`supervisor_node` | Coordinates procedures, execution permissions, treatment attempts, cancellation and repeat cycles. | `/dental/supervisor/run_cycle`<br/>`/dental/supervisor/move_to_pose` |
| **`/perception`** (C++) | `dental_perception`<br/>`perception_node` | Localises the jaw, inspects tooth crowns and publishes findings, tracking status and visual overlays. | `/dental/perception/inspect`<br/>`/dental/perception/findings` |
| **`/rack_perception`** (Python) | `dental_perception`<br/>`rack_perception.py` | Estimates coarse and fine rack poses from the coloured outline and orientation key; publishes a diagnostic overlay. | `/dental/perception/rack_coarse_pose`<br/>`/dental/perception/rack_pose` |
| **`/target_manager`** (C++) | `dental_target_manager`<br/>`target_manager_node` | Applies confidence, geometry and supervisor-supplied tooth-exclusion filters; transforms the selected point and normal into `base_link`. | `/dental/targets/select`<br/>`/dental/targets/selected` |
| **`/dental_workcell`** (C++) | `dental_workcell`<br/>`workcell_node` | Maintains fixture and safety-boundary collision geometry, accepts jaw updates, broadcasts tooth frames and manages the jaw lock. | `/dental/workcell/jaw_pose`<br/>`/dental/workcell/lock_jaw` |
| **`/motion`** (C++) | `dental_motion`<br/>`motion_node` | Plans and executes transits, Cartesian approaches and brushing; checks trajectories, collisions and execution readiness. | `/dental/motion/move_to_pose`<br/>`/dental/motion/treat_target` |
| **`/rack_manager`** (Python) | `dental_tool_control`<br/>`rack_manager.py` | Accepts rack poses, sequences pickup and return, requests arm and servo actions, and updates tool attachment in the scene. | `/dental/tools/pick_tool`<br/>`/dental/tools/return_tool` |
| **`/tool_control`** (C++) | `dental_tool_control`<br/>`tool_control_node` | Sequences key and rack servos, checks Teensy acknowledgements and reports commanded tool state. | `/dental/tools/change_tool`<br/>`/dental/tools/rack_clamp` |

The supervisor uses the target-selection service; the selected-target topic supports monitoring. Planning mode is supplied in motion goals. During tool exchange, the rack manager requests arm movement and runs tool control with `use_motion: false`. Teensy commands are `S ch angle`, acknowledged as `OK ch angle`; attachment state is recorded in software without a tool-presence sensor.

---

### Custom Interfaces (`dental_interfaces`)

Four messages, one service and five action types define the application contracts. Source links provide the complete typed definitions. Positions are in metres; normals are unit vectors. Headers specify timestamps and coordinate frames.

#### Messages (`.msg`)

| Message | Fields | Use |
| :--- | :--- | :--- |
| [DentalFinding.msg](src/dental_interfaces/msg/DentalFinding.msg) | `id`, `issue_type`, `tooth_id`, `position`, `surface_normal`, `confidence` | One deposit, expressed in its containing array/target frame. ID is local to the inspection; confidence is `[0, 1]`. |
| [DentalFindingArray.msg](src/dental_interfaces/msg/DentalFindingArray.msg) | `header`, `findings[]` | `/dental/perception/findings`: camera-frame inspection batch. Empty means clean **only after a successful inspection**. |
| [DentalTarget.msg](src/dental_interfaces/msg/DentalTarget.msg) | `header`, `finding` | Service-selected target in `base_link`; also published on `/dental/targets/selected`. |
| [JawTracking.msg](src/dental_interfaces/msg/JawTracking.msg) | `header`, `state`, `marker_count`, `detail`, `inspection_ready`, `edge_localisation` | `/dental/perception/jaw_tracking`: `TRACKING=0`, `OCCLUDED=1`, `INVALID=2`. In edge mode, `marker_count` counts observed edges; `inspection_ready` reports close-view readiness. |

The detector emits `ISSUE_STAIN=2`. The schema also reserves `ISSUE_UNKNOWN=0`, `ISSUE_PLAQUE=1` and `ISSUE_OTHER=3`; these do not imply implemented deposit classification.

#### Service (`.srv`)

| Service / Endpoint | Request | Response / Behaviour |
| :--- | :--- | :--- |
| [SelectTarget.srv](src/dental_interfaces/srv/SelectTarget.srv)<br/>`/dental/targets/select` | `findings`, `excluded_tooth_ids[]` | `success`, `has_target`, `target`, `message`. Filters confidence (default `0.75`), tooth geometry and exclusions; transforms the highest-confidence eligible finding to `base_link`. On success, `has_target` distinguishes selection from a valid empty/exhausted result. |

#### Actions (`.action`)

All actions return `success` and `message`, and publish `phase` feedback. Additional fields are listed below.

| Action / Server Endpoint(s) | Goal | Additional Result / Feedback |
| :--- | :--- | :--- |
| [RunCycle.action](src/dental_interfaces/action/RunCycle.action)<br/>`/dental/supervisor/run_cycle` | `region_id`, `execute`, `procedure` | Result and feedback: `treated_count` (completed treatment passes). Procedures: `dock_clean_undock`, `clean_undock`, `clean_only`; empty uses launch configuration. |
| [InspectTeeth.action](src/dental_interfaces/action/InspectTeeth.action)<br/>`/dental/perception/inspect` | `region_id` (empty: whole jaw) | Result: `findings`. Failed inspection cannot establish a clean jaw. |
| [MoveToPose.action](src/dental_interfaces/action/MoveToPose.action)<br/>`/dental/supervisor/move_to_pose`<br/>`/dental/motion/move_to_pose` | `target_pose`, `execute`, `planning_mode`, `cartesian_continuation` | Result: `planned`, `executed`. The optional Cartesian continuation is checked, not executed by this goal. |
| [TreatTarget.action](src/dental_interfaces/action/TreatTarget.action)<br/>`/dental/motion/treat_target` | `target`, `tool_id: "toothbrush"`, `execute`, `noncontact_rehearsal` | Result: `planned`, `executed`, `contact_started`. The last field records treatment-path dispatch, including rehearsal; it does not prove contact. |
| [ChangeTool.action](src/dental_interfaces/action/ChangeTool.action)<br/>`/dental/tools/pick_tool`<br/>`/dental/tools/return_tool`<br/>`/dental/tools/change_tool` | `tool_id: "brush"` for rack pickup/return; `"brush"` or `"none"` for tool control | No additional fields. The rack manager owns arm motion; tool control sequences the servos and checks serial acknowledgements. |

Standard `std_srvs/srv/SetBool` services control the jaw lock, key and rack clamp. `std_srvs/srv/Trigger` services request coarse/fine rack acquisition. Motion goals execute only with `execute: true` and the relevant execution permissions.

## Technical Components

### Computer Vision (`dental_perception` & `dental_target_manager`)

OpenCV vision localises fixtures and detects deposits, supplying metric targets for tool exchange and closed-loop cleaning.

1. **Acquire calibrated views.** The wrist D435 supplies colour, `CameraInfo` and optional aligned depth under `/camera/camera/`. Intrinsics, camera-to-tool calibration and exposure-time robot TF relate pixels to `base_link`.
2. **Localise fixtures.** HSV masks extract the jaw's orange perimeter/green corner key and the rack's green perimeter/orange L. Undistorted rays intersect configured fixture planes; CAD edge fits recover position and yaw at the known height. Colour keys resolve orientation ambiguity.
3. **Refine approach geometry.** Overview yields jaw and coarse rack poses. A close, near-vertical rack survey refines alignment; CAD offsets locate the entrance. The jaw pose is refined at the teeth-inspection view.
4. **Inspect tooth crowns.** Three fresh, stationary frames are median-fused. Crown masks projected from tooth TFs, brightness-relative thresholds and component filters restrict dark-deposit detection to tooth interiors. Tooth masks assign IDs; ray–crown intersections give metric points, and CAD supplies surface normals (`ISSUE_STAIN`).
5. **Select and re-inspect.** `/dental/targets/select` applies confidence (default `0.75`), geometry and attempt-limit filters, then transforms the selected finding into `base_link`. Reinspection determines whether to repeat, switch teeth or finish. Image overlays and red RViz markers show the detections.

With `depth_verification:=true`, aligned depth checks jaw-base/crown and rack-edge consistency. With it disabled, localisation and targets use calibrated RGB/CAD geometry. Fresh images, exposure-time TF and correct fixture heights remain required; the pipeline does not perform point-cloud-to-CAD registration.

| Jaw localisation — initial orientation | Jaw localisation — rotated fixture |
| :---: | :---: |
| ![Jaw localisation, 4 of 4 edges, 1.07 mm fit residual](docs/images/jaw_localisation_straight.jpeg) | ![Rotated jaw localisation, 4 of 4 edges, 1.01 mm fit residual](docs/images/jaw_localisation_rotated.jpeg) |
| *4/4 edges; 1.07 mm fit residual; base_link X = 0.491 m, Y = 0.257 m.* | *4/4 edges; 1.01 mm fit residual; base_link X = 0.529 m, Y = 0.262 m.* |

| Rack coarse localisation | Rack fine localisation — orientation A | Rack fine localisation — orientation B |
| :---: | :---: | :---: |
| ![Coarse rack localisation with CAD outline](docs/images/rack_coarse_localisation.jpeg) | ![Fine rack localisation, 1.13 mm fit residual](docs/images/rack_fine_localisation_a.jpeg) | ![Fine rack localisation, 1.07 mm fit residual](docs/images/rack_fine_localisation_b.jpeg) |
| *Colour overview acquired; fine pose still requires a close near-vertical survey.* | *RACK FINE: 4/4 edges and orange L orientation key; 1.13 mm fit residual.* | *RACK FINE: 4/4 edges and orange L orientation key; 1.07 mm fit residual.* |

*These jaw/fine-rack views use RGB/CAD localisation with depth disabled. Fit residuals measure CAD agreement, not independently measured positioning accuracy. The images demonstrate localisation at different orientations.*

---

### Custom End-Effector & Motorised Tool Rack

The tool exchange uses two servo mechanisms driven by one Teensy 4.1. The **wrist-mounted end-effector** slides onto the UR5e quick-release dovetail and turns a key through a hex coupler to lock or release the brush tool. The **motorised tool rack** holds the parked brush in a funnel seat and grips its shank with two rack-and-pinion slider jaws, so the arm can lock or unlock the key against a fixed tool.

| Custom End-Effector | Tool Rack and Dental Jaw |
| :---: | :---: |
| <img src="docs/images/rviz_end_effector.jpeg" alt="UR5e with custom end-effector and attached brush model" width="380"> | <img src="docs/images/rviz_jaw_and_rack_closeup.jpeg" alt="Close-up of rack and dental jaw in RViz" width="560"> |
| *RViz model showing the wrist-mounted end-effector assembly and brush.* | *Close-up workcell view showing the rack, dental jaw and tooth coordinate frames.* |

#### Physical Hardware

| Wrist-mounted end-effector | Motorised tool rack | Printed dental jaw |
| :---: | :---: | :---: |
| <img src="docs/images/physical_end_effector_detail.jpeg" alt="Wrist-mounted end-effector and electrical connections" width="280"> | <img src="docs/tool_rack_updated1.jpeg" alt="Tool rack with green perimeter tape and orange L orientation key" width="280"> | <img src="docs/jaw_model_updated.jpeg" alt="Printed dental jaw with orange perimeter tape and green corner key" width="240"> |
| *Mounted coupler and wiring on the UR5e wrist.* | *Rack v11 with funnel seat, green perimeter tape and orange L orientation key.* | *Jaw v12 on its base plate with orange perimeter tape and green corner key.* |

<p align="center">
  <img src="docs/images/full_implementation_hardware.jpeg" alt="Physical UR5e workcell with the custom end-effector holding the brush above the motorised tool rack and taped dental jaw" width="640">
</p>

*Figure: Full hardware implementation in the laboratory workcell. The UR5e carries the custom end-effector with the brush attached, above the motorised tool rack and the dental jaw in their edge-taped configuration used for [Computer Vision](#computer-vision-dental_perception--dental_target_manager) localisation.*

#### Engineering Drawings

Each drawing set is an A3 PDF with a general arrangement sheet (orthographic and isometric views, key dimensions and datums) and an exploded sheet (assembly sequence and bill of materials). Select a preview to open the full drawing.

| End-Effector Assembly | Tool Rack Station |
| :---: | :---: |
| [<img src="docs/drawings/EE_sheet1_preview.png" alt="End-effector assembly drawing, sheet 1" width="420">](docs/drawings/MTRN4231_EE_drawings.pdf) | [<img src="docs/drawings/Rack_sheet1_preview.png" alt="Tool rack station drawing, sheet 1" width="420">](docs/drawings/MTRN4231_Rack_drawings.pdf) |
| MTRN4231-EE-001 - A3, 2 sheets | MTRN4231-RK-001 - A3, 2 sheets |
| 📄 [**Open drawing set (PDF)**](docs/drawings/MTRN4231_EE_drawings.pdf) | 📄 [**Open drawing set (PDF)**](docs/drawings/MTRN4231_Rack_drawings.pdf) |

| Key Dimension | End-Effector | Tool Rack |
| :--- | :--- | :--- |
| Overall envelope | Ø87 mm body, 170.8 mm tall from datum A (flange face) | 140 × 140 mm footprint |
| Tool interface | Tool axis offset 9.85 mm from dovetail centre; key locks tool lugs at 95° | Ø49 mm bore with Ø82 mm entry flare; tool seat 105.6 mm above bench |
| Functional reference | Brush TCP approx. 172 mm below datum A | Jaws grip the shank 60 to 69.6 mm above bench; 5.6 mm spacer clip |
| Material and fixing | PETG/PLA prints; M3 screws into printed pilot holes, no nuts | PETG/PLA prints; M3 screws; housing clamped to bench |

#### Control and Integration

| Channel | Mechanism | Servo | Commanded Positions |
| :--- | :--- | :--- | :--- |
| 0 | End-effector key | SF3218MG, 270° | `UNLOCK = 0°`, `LOCK = 55°` |
| 1 | Rack slider jaws | SF3218MG, 270° | `OPEN = 0°`, `HOLD = 100°`, `CLAMP = 102°` |

`tool_control_node` sends `S <channel> <angle>` over USB serial at 9600 baud, and the Teensy firmware (`firmware/end_effector/servo_controller.ino`) replies `OK <channel> <angle>` after the servo settles, or `ERR <reason>` for an unknown, malformed or out-of-range command. Angle limits are enforced in firmware, and only one servo moves at a time because both share the I/O box 5 V supply. `rack_manager` sequences each exchange: hold the arm above the rack, open the jaws, descend, clamp the shank, turn the key, open the jaws and lift. The attached tool is then added to the MoveIt planning scene so later motions account for it.

### System Visualisation (RViz2 & MoveIt 2)

**RViz2** uses `workflow.rviz` and the **MoveIt 2 MotionPlanning plugin** to display robot state, collision geometry, perception results and planned motion in `base_link`.

| Display | What It Demonstrates |
| :--- | :--- |
| **3D workcell** | UR5e, camera mount, end-effector, jaw, rack, tabletop and safety boundaries; the tool is shown attached or parked according to its recorded state. |
| **Coordinate frames** | Alignment of the jaw, individual teeth, wrist camera and brush TCP. |
| **Localisation overlays** | Detected jaw/rack colour edges, orientation keys, CAD fit residuals and localisation status. |
| **Tooth inspection** | Projected crown regions, detected deposits and red 3D blemish markers labelled with tooth IDs and confidence. |
| **Motion previews** | Planned arm trajectories and brushing-path markers for checking approach direction and clearance. |
| **Live wrist depth** | Colour-aligned surface points for comparing observed surfaces with the CAD scene when registered depth is available. |

RViz supports visual inspection; the motion node enforces trajectory acceptance and collision checks.

<p align="center">
  <img src="docs/images/rviz_integrated_perception.jpeg" alt="RViz workcell with jaw localisation and rack fine localisation image panels" width="760">
</p>

*Integrated workcell and jaw/rack localisation panels, with the tool parked in the rack.*

| Fixture and Tooth Frames | Planning Scene Overview |
| :---: | :---: |
| ![Top view of localised fixtures and tooth frames](docs/images/rviz_fixture_top_view.jpeg) | ![Wide view of the robot and translucent planning scene geometry](docs/images/rviz_planning_scene.jpeg) |
| *Localised fixtures and individual tooth frames.* | *Robot, table and translucent workcell collision geometry.* |

*These screenshots show fixture localisation and workcell alignment; dedicated blemish and brushing-path captures are not included.*

---

### Closed-Loop Operation

With `repeat_cycles: true` set before an executed `dock_clean_undock` request, **one RunCycle action repeats without a fixed cycle limit**:

**Overview → localise fixtures → pick tool → inspect/treat/reinspect → return tool → overview → wait 3 seconds → repeat.**

Restart does not require fixture movement or another command. Each iteration reacquires the jaw and rack and resets the tooth-attempt counters, allowing changed fixture poses and new deposits to guide the next run.

| Feedback | How Behaviour Adapts |
| :--- | :--- |
| **Fixture observations** | Fresh poses update inspection and approach targets. The rack is refined before pickup and return; the jaw is refined at inspection. Its accepted pose is held during treatment. |
| **Tooth inspection** | Each fresh inspection supplies current deposit locations. The target manager selects the highest-confidence eligible finding, so the robot can revisit a stained tooth, switch to another tooth or finish. |
| **Motion and servo results** | The supervisor advances only after successful action completion. Teensy acknowledgements confirm servo command completion; attachment state is tracked in software. |

Within each cycle, treatment is limited to **three attempts per tooth**. Teeth at the limit are excluded while other eligible targets remain. **Two consecutive valid clean inspections** confirm completion; invalid or missing data never counts as clean. Persistent deposits are reported as unresolved after tool return. Repeat mode continues after either clean or unresolved outcomes.

Live `phase` and per-cycle `treated_count` feedback report progress. `CYCLE_COMPLETE_n`, `WAITING_AT_OVERVIEW` and `STARTING_CYCLE_n` identify transitions between iterations; RViz shows fixture poses, detections and motion previews.

Disabling repeat lets the current cycle finish. Cancellation or an unrecoverable perception, motion or tool fault stops the sequence and reports the cause; recovery acknowledgement may be required before restarting.

## Installation and Setup

### Software Prerequisites

Use **Ubuntu 22.04 / ROS 2 Humble** with the course [MoveIt 2](https://moveit.picknik.ai/humble/doc/tutorials/getting_started/getting_started.html) and [Universal Robots driver](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver/tree/humble) workspaces built at `~/ws_moveit2` and `~/ws_ur_driver`. These locations are required by `scripts/source_ros.sh`.

### Build the Workspace

Use a new Bash terminal at the repository root:

```bash
sudo apt update
sudo apt install -y python3-colcon-common-extensions python3-rosdep
```

If rosdep is not already configured, run `sudo rosdep init` once. Then install project dependencies and build:

```bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
source scripts/source_ros.sh --underlays-only
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -y
colcon build --symlink-install --packages-up-to dental_bringup --parallel-workers 2
source scripts/source_ros.sh
```

### Physical Setup

Complete these steps with the arm powered on and the teach pendant in **manual mode**, before Fresh-Arm Setup.

1. **Connect the UR5e over Ethernet.** Plug the orange Ethernet cable from the UR5e control box into the PC. Give the PC's wired interface a static address on the robot's `192.168.0.x` subnet, then confirm the link with `ping 192.168.0.100`. On the pendant, create a program containing only the **External Control** URCap, with its host IP set to the PC's address. It is played after the workflow launches (see [Real UR5e](#real-ur5e)).
2. **Mount the camera and end-effector.** Fit the Intel RealSense D435 to the wrist using the course camera mount (`docs/cam_mount.step`). Slide the end-effector lid dovetail into the UR5e quick-release until it seats against datum A, then plug the wrist 3-pin power and 8-pin data connectors into the end-effector leads. Connect the D435 to the PC with a USB 3 cable routed along the arm with enough slack for full wrist rotation.
3. **Flash and connect the Teensy 4.1.** Upload `firmware/end_effector/servo_controller.ino` with the Arduino IDE and Teensyduino. Connect the Teensy to the PC by USB; it appears as `/dev/ttyACM*`, and your user needs serial access (`sudo usermod -aG dialout $USER`, then log out and back in). The launch file selects the connected Teensy automatically. To check it by hand, send `S 0 0` in a 9600 baud serial monitor and expect `OK 0 0`.
4. **Wire the servos.** Follow [Wiring and Hardware Connections](#wiring-and-hardware-connections) below. Check the rack servo power polarity with a multimeter before applying power.
5. **Place the tool rack.** Set the rack on the tabletop within the overview camera's view and clamp the lower housing to the bench. Keep the green perimeter tape and orange L key unobstructed. Park the brush in the funnel seat; the firmware starts the rack jaws in `CLAMP`, so the parked tool stays held until pickup.
6. **Place the dental jaw.** Set the jaw base plate flat on the table, clear of the rack and inside the configured table bounds. Any position and yaw within the camera's view is accepted, because the orange outline and green corner key are localised at the start of every cycle.
7. **Check the scene before launch.** Make sure the arm has a clear path between overview, rack and jaw, that no tape edges are peeling or shadowed, and that lighting is even across both fixtures.

### Wiring and Hardware Connections

<p align="center">
  <img src="docs/wiring/wiring_pin_level_v2.png" alt="Pin-level wiring of the Teensy 4.1, lab I/O box, UR5e wrist connectors and both servos" width="720">
</p>

| Connection | From | To | Notes |
| :--- | :--- | :--- | :--- |
| Key servo signal | Teensy pin 3 | I/O box data D1 → wrist data D1 → servo signal | D1 passes internally through the UR5e arm |
| Key servo power | Wrist 3-pin 5 V and 0 V | Key servo red and black | Wrist 12 V is left unconnected |
| Rack servo signal | Teensy pin 5 | Rack servo signal | Runs across the table, not through the arm |
| Rack servo power | I/O box power out 5 V; data input 0 GND | Rack servo red and black | Fit a 470 to 1000 µF capacitor across red and black |
| Common ground | Teensy GND | I/O box power out 0 V | Shared reference for both PWM signals |
| PC link | Teensy USB | PC | Serial at 9600 baud; also powers the Teensy |

Both servos draw from the I/O box 5 V rail, so they are never commanded at the same time. If the Teensy resets or a servo twitches during a move, the 5 V supply is browning out; check the rail's current capacity (the clamped rack servo draws holding current).

### Fresh-Arm Setup

For every real-robot setup, run from the repository root in the terminal that will launch the workflow. Set the connected controller IP and select the station's geometry/perception profile:

```bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
source scripts/source_ros.sh
export ROBOT_IP=192.168.0.100
export DENTAL_LAB_DIR="$PWD/calibration/demo_20261130_armA"
export UR_CALIBRATION="/tmp/dental_ur5e_$(date +%Y%m%d_%H%M%S).yaml"

ros2 launch dental_bringup calibrate_robot.launch.py \
  robot_ip:="$ROBOT_IP" \
  target_filename:="$UR_CALIBRATION"
```

Wait for `Calibration correction done`, then use this terminal for the real launch. A new temporary file is extracted from the connected arm each time; the profile's recorded arm-calibration file is not used. Station geometry must still match the table, boundaries and mounted tool/camera.

| File | Required Configuration |
| :--- | :--- |
| `$UR_CALIBRATION` | Fresh factory kinematics from the connected UR5e. |
| `workcell.yaml` | Matching table/boundary geometry in `base_link`, with `profile: real` and `calibrated: true`. |
| `tool_geometry.yaml` | Matching mount, brush TCP and existing wrist-camera transform; `brush.calibrated: true` for the verified TCP. |
| `perception.yaml` | Jaw geometry/colour thresholds and view settings; `jaw_tape_layout_verified: true` for the verified layout. |

## Running the System

Run **one workflow at a time**. In every terminal, start at the repository root:

```bash
export ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1
source scripts/source_ros.sh
```

### Simulation

This starts fake UR5e hardware, synthetic camera images, perception, tool control and RViz:

```bash
ros2 launch dental_bringup simulation.launch.py \
  ros_domain_id:="$ROS_DOMAIN_ID" \
  enable_tool_return:=true allow_fake_execution:=true \
  treatment_mode:=brush
```

### Real UR5e

After Fresh-Arm Setup, use the same terminal and its exported paths:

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

This starts the integrated workflow, D435 and RViz, and automatically selects one connected Teensy. Play the pendant's External Control program after startup. The example uses RGB/CAD localisation with depth rejection disabled; set `depth_verification:=true` to enable it.

### Cycle Commands

In a second sourced terminal, choose the procedure matching the prepared tool state:

| Procedure | Initial Tool State | Sequence |
| :--- | :--- | :--- |
| `dock_clean_undock` | Empty arm; tool parked in rack | Pick up → clean → deposit → overview. |
| `clean_undock` | Tool attached | Clean → deposit → overview. |
| `clean_only` | Tool attached | Clean; retain tool at inspection. |

```bash
export DENTAL_PROCEDURE=dock_clean_undock
ros2 action send_goal /dental/supervisor/run_cycle \
  dental_interfaces/action/RunCycle \
  "{region_id: '', execute: true, procedure: '$DENTAL_PROCEDURE'}" --feedback
```

After a fresh real launch with a manually attached tool, support the tool and initialise its key lock once **before `clean_undock`**:

```bash
ros2 service call /dental/tools/lock std_srvs/srv/SetBool '{data: true}'
```

### Repeat and Cancellation

Use another sourced terminal for controls while a goal is active.

For endless full cycles, enable repeat **before sending a `dock_clean_undock` goal**:

```bash
ros2 param set /supervisor repeat_cycles true
```

To finish the current cycle and stop repeating:

```bash
ros2 param set /supervisor repeat_cycles false
```

To cancel the active cycle, press Ctrl+C in its accepted send-goal terminal, or run:

```bash
ros2 service call /dental/supervisor/run_cycle/_action/cancel_goal \
  action_msgs/srv/CancelGoal '{}'
```

Cancellation stops further sequence steps; a servo command already dispatched completes its acknowledgement. If brushing cancellation requires recovery, wait until stationary and clear the brush before acknowledging:

```bash
ros2 service call /dental/supervisor/reset_after_stop std_srvs/srv/Trigger '{}'
```

Ctrl+C in the launch terminal shuts down the workflow.

### Expected Behaviour

Action feedback reports `phase` and `treated_count`; RViz shows localisation, detections and motion. Clean completion returns `success: true`. The default simulation keeps its stain, so it returns the tool and reports unresolved after three attempts. Repeat mode continues after either normal outcome, pausing three seconds at overview.

## 7. Results and Demonstration
| Design Goal / Metric | Target Benchmark (Gateway 1) | Observed Performance & Verification Status |
| :--- | :--- | :--- |
| **Fixture CAD Fit Residual (Jaw & Rack)** | Sub-5 mm geometric alignment | **`0.93–1.07 mm`** CAD edge residual across rotated jaw poses (`Edges 4/4`); **`1.07–1.13 mm`** residual on fine rack alignment (`Edges 4/4 + orange L key`). *(Measures geometric CAD fit agreement rather than independent ground-truth laser/CMM positioning error.)* |
| **Dirty-Tooth Detection Accuracy** | `≥ 90%` detection rate | Consistent identification of simulated `ISSUE_PLAQUE` and `ISSUE_STAIN` deposits (`confidence >= 0.75`) via CAD-projected crown windows and depth-validated glare rejection. |
| **Tool-Tip Positioning Accuracy** | `≤ 5.0 mm` at target crown | Enforced via calibrated RGB-D-to-`base_link` TF2 transforms, coarse-to-fine rack survey, and constrained Cartesian approach paths (`5 mm` `eef_step`). |
| **Deposit Reduction & Feedback Decisions** | `≥ 75%` reduction; `≥ 90%` decision accuracy | Controlled brushing (`±2.5 mm` amplitude, `10` strokes/visit, `≤ 35 mm/s`) validated through mandatory fresh post-brush RGB-D re-inspection (`2` consecutive clean passes required). |
| **Cartesian Trajectory Completeness** | `> 95%` path fraction | Verified automatically in `motion_node` prior to execution; trajectories falling below `95%` coverage abort safely before arm motion. |
| **Tool-Exchange Handshake** | Zero unverified lifts | Dual-servo handover confirmed via Teensy 4.1 serial sensor feedback (`BRUSH_DETECTED` / `NO_BRUSH`) within a `3.0 s` UART watchdog timeout. |
| **Cycle Time & Bounded Execution** | `≤ 120 s` per tooth; `≥ 80%` run success | Capped at `≤ 3` treatment visits per tooth under conservative `0.1` velocity/acceleration scaling, preventing infinite retry loops on persistent marks. |



---

### 7 Robustness, Adaptability, and Innovation

- **Adaptability to Unfixed Tabletop Layouts:** Replacing fragile paper fiducials with perimeter tape-outline segmentation and asymmetric orientation keys enables the system to adapt automatically when the dental jaw or tool rack is repositioned or rotated—recomputing `base_link` collision meshes, docking axes, and tooth targets on every run.
- **Closed-Loop Self-Correction (`stale ≠ clean`):** Rather than executing blind open-loop sweeps, `supervisor_node` enforces fresh post-treatment RGB-D re-inspection. Residual deposits automatically trigger targeted follow-up passes (bounded to `≤ 3` visits per tooth), whereas clean teeth are skipped to prevent unnecessary mechanical wear on the test model.
- **Multi-Layer Hardware & Software Interlocks:** Safe bench operation is maintained through a `Z = 0` virtual safety floor plane, `0.1` speed scaling, `> 95%` Cartesian trajectory coverage checks, a `3.0 s` Teensy UART sensor watchdog, and RAII lock cleanup (`BusyGuard`) that safely halts and releases system state on any sensor or planning fault.
- **Modular Bench-Testing Architecture:** Decoupling perception, TF2 target selection, MoveIt 2 motion planning, dual-servo tool changing, and supervisory control into independent ROS 2 actions allows oral-hygiene researchers to swap brush heads or update dental CAD models without modifying core control logic.

## Discussion and Future Work

### Engineering challenges and solutions

The main difficulties faced were to ensure accurate tool rack and dental jaw localization. The first marker-based system was then replaced by an edge-aligned coloured-tape system, which was able to estimate position and orientation with an asymmetric orientation key, based on the known geometry of the fixtures. This helps the system to cope with the possibility of fixture positioning variations on the tabletop, but it is dependent on visibility, lighting and calibration.

Another challenge was transforming RGB-D observations to accurate treatment targets. Calibrated camera transforms, tooth specific inspection regions and depth validation are utilized in the perception pipeline to dismiss inconsistent measurements. MoveIt 2 offers collision-aware motion planning and precise tool positioning is supported with controlled Cartesian approaches and retreats. Due to the custom servo-operated end-effector and motorised rack, there are extra alignment and retention requirements, and these are solved using coarse and fine rack localisation, and a sequenced tool exchange procedure.

### Version 2.0 improvements

Future development will include better localisation in different lighting conditions, better camera and tool-centre-point calibration, and direct tool attachment secure confirmation. In the future, when it is physically commissioned, force feedback control will be able to enhance the consistency of brushing and the safety of contact. Conducting repeated physical tests should produce quantitative data on the accuracy of the detection, positioning error, reduction of deposit, cycle time and reliability of exchange of tools compared to the Gateway 1 original targets.

### Innovation and engineering value

The main innovation is a modular ROS 2 system which integrates perception guided treatment with interchangeable tooling and closed-loop visual feedback. The supervisor does not have a fixed brushing plan but chooses the teeth to be brushed based on the condition of the teeth and adjusts the next steps accordingly based on the brushing effect. Only two clean inspections are needed to ensure successful completion, and treatment attempts are limited in order to prevent endless repetition. It can be combined with a standardised printed jaw and controlled motion to facilitate repeatable and adaptable oral-hygiene product testing.

## Contributors and Roles

**Charchit Bhatnagar** — System integration, wiring, safety and testing, including workflow coordination, subsystem communication and performance evaluation.

**Pradheep Janakiraman** — Computer vision and localisation, including RGB-D camera integration, jaw and fixture detection, tooth blemish inspection and perception development.

**Ansh Nimbalkar** — Motion planning and visualisation, including MoveIt 2 integration, robot description, coordinate frames, collision-aware trajectories and RViz workcell representation.

**David Hong** — Mechanical design and hardware, including the custom end-effector, tool coupling, motorised rack and servo-operated mechanisms.

All members contributed to collaborative integration, testing and project documentation.

## Repository Structure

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

- [ROS 2 Humble](https://docs.ros.org/en/humble/) — Robot communication, custom interfaces, actions, services and TF2 transformations.
- [MoveIt 2](https://moveit.picknik.ai/humble/) — Collision-aware motion planning and Cartesian trajectory generation.
- [Universal Robots ROS 2 Driver](https://github.com/UniversalRobots/Universal_Robots_ROS2_Driver) — UR5e robot control and hardware integration.
- [Intel RealSense ROS](https://github.com/realsenseai/realsense-ros) — RGB-D camera integration and depth image acquisition.
- [OpenCV](https://docs.opencv.org/4.x/) — Colour segmentation, fixture localisation and tooth blemish detection.
- [OMPL](https://ompl.kavrakilab.org/) — RRTConnect motion planning.
- [RViz2](https://github.com/ros2/rviz) — Robot, coordinate frame and workcell visualisation.
- [NumPy](https://numpy.org/) — Numerical calculations and data processing.
- [PyYAML](https://pyyaml.org/) — Configuration and calibration file processing.
- [Teensyduino](https://www.pjrc.com/teensy/td_download.html) — Servo control and microcontroller serial communication.
- [Gmsh](https://gmsh.info/) — CAD geometry and mesh processing.
- [Mermaid](https://mermaid.js.org/) — System architecture and workflow diagrams.

### 11.2 Prior Codebases and Calibration Resources

- [UR5e Camera Calibration](https://github.com/phantom16361/ur5e-camera-calib) — Reference for wrist-mounted camera calibration and tool geometry.
- [MoveIt 2 Source Repository](https://github.com/moveit/moveit2) — Existing launch configuration resources credited to PickNik, Inc. and Denis Stogl, with original copyright and licence notices retained.
- [RealSense ROS Repository](https://github.com/realsenseai/realsense-ros) — Camera description and geometry resources.

### 11.3 Acknowledgements

The team would like to acknowledge the UNSW MTRN4231 teaching team, demonstrators and laboratory staff for providing technical resources, laboratory facilities and support throughout the development of this project.

We also acknowledge the open-source robotics community and the developers and maintainers of the libraries and technical resources used in this project.
