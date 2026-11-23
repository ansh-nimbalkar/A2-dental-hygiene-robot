# Dental Hygiene Product Tester

**MTRN4231 — Robotics Group Project**

## Overview

This project aims to develop a vision-guided autonomous robotic system for automated dental hygiene product testing using a Universal Robots UR5e robotic arm and a 3D-printed dental model.

The system is intended to support repeatable testing of dental cleaning tools and procedures by identifying simulated plaque or staining, planning appropriate cleaning actions, executing them using a robotic end effector, and evaluating the results through visual re-inspection.

## Proposed System Workflow

1. **Inspect:** Capture images of the dental model using a camera.
2. **Detect:** Identify and localise simulated plaque or staining.
3. **Plan:** Select the appropriate cleaning tool and generate a collision-free robotic trajectory.
4. **Execute:** Position the UR5e and perform the cleaning operation.
5. **Verify:** Re-inspect the treated region and evaluate cleaning performance.
6. **Repeat:** Apply additional cleaning where required.

## Key Objectives

- Develop a ROS 2-based modular robotic control system.
- Integrate camera-based detection and localisation.
- Implement robotic motion planning using the UR5e.
- Develop and control a custom end-effector/tool-changing mechanism.
- Incorporate visual feedback and closed-loop cleaning correction.
- Quantitatively evaluate cleaning performance, including cleaning efficiency.

## Technology Stack

- **Robot:** Universal Robots UR5e
- **Middleware:** ROS 2 Humble
- **Programming:** Python and C++
- **Motion Planning:** MoveIt 2
- **Perception:** Camera-based computer vision
- **End Effector:** Custom cleaning-tool mechanism and controller

## Repository Structure

- `src/` — ROS 2 packages for perception, planning, control, interfaces and launch files.
- `firmware/end_effector/` — Microcontroller software for the custom end effector.
- `docs/` — System architecture, hardware design, calibration and testing documentation.

## ROS 2 Environment Setup

### Prerequisites

This project uses **Ubuntu 22.04 with ROS 2 Humble**. The following dependencies are required:

- ROS 2 Humble
- MoveIt 2
- Universal Robots ROS 2 Driver (`ur_robot_driver`, `ur_moveit_config`)
- RViz 2 and `ros2_control`
- Colcon build tools

MoveIt 2 and the UR driver may be installed from source in separate workspaces.

### Workspace Configuration

Before running the project, source ROS 2 and any required dependency workspaces:

```bash
source /opt/ros/humble/setup.bash
source /path/to/ws_moveit2/install/local_setup.bash
source /path/to/ws_ur_driver/install/local_setup.bash
```

Replace the paths with the locations of your own installations. **Source MoveIt before the UR driver** when using this workspace arrangement.

Verify that the packages are available:

```bash
ros2 pkg prefix moveit_ros_planning_interface
ros2 pkg prefix ur_robot_driver
ros2 pkg prefix ur_moveit_config
```

The `scripts/source_ros.sh` file provides an example of a working environment configuration. It is specific to Ansh's development machine and is not required for other setups.

### ROS Domain ID

ROS 2 uses `ROS_DOMAIN_ID=50` to separate communication between independent ROS systems.

```bash
export ROS_DOMAIN_ID=50
```

Set the domain ID in each terminal before launching ROS 2 nodes.

### Integrated UR5e workflow

Build the maintained packages and source the overlay:

```bash
source scripts/source_ros.sh --underlays-only
colcon build --symlink-install --packages-up-to dental_bringup
source install/local_setup.bash
```

Start the supervisor, motion planner, workcell, driver and RViz together.
The mounting and brush geometry defaults come from `tool_geometry.yaml`:

```bash
ros2 launch dental_bringup fake_workflow.launch.py
```

For the full perception-guided simulation with synthetic wrist RGB-D/ArUco camera,
RViz and fake execution enabled:

```bash
ros2 launch dental_bringup simulation.launch.py allow_fake_execution:=true
```

Use domain 96 in client terminals for this simulation. Send a RunCycle action
to move to a configurable table overview, acquire all four markers, then inspect
and visit affected teeth; the launch stays open until Ctrl+C. `scenario:=clean` selects
a jaw without ink; the default persistent mark remains unresolved after three visits.
The regression runner under `scripts/tests` is separate from normal startup.
The default overview camera optical centre is base_link [0.54,0.08,0.55] m;
`overview_position_m` in the perception configuration can override it.
RViz includes both annotated camera panels, dental TF axes, labelled red findings
and a coloured workcell. The optional live depth cloud helps check physical alignment.

Execution is disabled by default. `allow_fake_execution:=true` enables mock
execution. The fake/real workflow entry points use domain 87; the full simulation
uses domain 96. Set the matching `ROS_DOMAIN_ID` and `ROS_LOCALHOST_ONLY=1` in
client terminals; `ros_domain_id` can select another unused domain.

For the physical UR5e, use `real_workflow.launch.py` with the robot IP, matching
robot calibration, measured mounting transform and a calibrated real workcell.
`launch_cameras:=true` starts the wrist RealSense with registered depth and factory
CameraInfo, requesting synchronised 1280x720 RGB/depth at 15 fps (configurable
through `color_profile`, `depth_profile` and `enable_camera_sync`).
The wrist camera supplies both jaw localisation and blemish inspection;
no overhead calibration is used.
`allow_real_execution` defaults to false. The optional extra joint-excursion cap
defaults to disabled (`max_real_joint_excursion_rad:=0.0`). IK uses nearest
in-bounds joint windings, and candidate plans are ranked by raw travel with extra
weight on wrist movement. Physical limits, collisions and full-turn rejection
remain enforced. A positive commissioning cap can still be selected. See the
[workcell guide](docs/Important%20Markdowns/WORKCELL_CONFIGURATION.md) for the
command, required inputs and verification limits. Real hardware is not started
by the fake workflow. All maintained launch files are in `dental_bringup/launch`.

## Development Status

**Supervisor, motion planning and integrated workcell verified in simulation and on the lab UR5e.**

The optional perception increment adds v12 marker localisation, registered RGB-D
black blemish detection, target selection and a bounded non-contact inspection
cycle. Physical perception accuracy and the assumed brush TCP need lab verification;
tool actuation and physical brushing are not implemented. See the
[perception setup and verification guide](docs/Important%20Markdowns/PERCEPTION_HANDOFF.md).
That guide includes the ordered lab runbook: factory calibration extraction,
the wrist camera, separate perception checks and integrated execution. Overview
localises the jaw, then the cycle uses that saved pose without continuous marker
tracking. Live localisation resumes between cycles; inspections still require fresh RGB-D.
See [simulation workcell and end-effector configuration](docs/Important%20Markdowns/WORKCELL_CONFIGURATION.md)
for the tabletop datum, jaw v12 tooth frames, safety boundaries, the combined-UR5e
fake/real workflows, mounting requirements and the recorded verification results.

## Contributors

Ansh Nimbalkar
David Hong
Charchit Bhatnagar
Pradheep
