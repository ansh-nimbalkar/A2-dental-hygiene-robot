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
- **Motion Planning:** MoveIt 2 (planned)
- **Perception:** Camera-based computer vision
- **End Effector:** Custom cleaning-tool mechanism and controller

## Repository Structure

- `src/` — ROS 2 packages for perception, planning, control, interfaces and launch files.
- `firmware/end_effector/` — Microcontroller software for the custom end effector.
- `docs/` — System architecture, hardware design, calibration and testing documentation.

## Development Status

**Initial setup — implementation in progress.**

System modules, interfaces, dependencies, and launch instructions will be documented as development progresses.

## Contributors

MTRN4231 project group members.

## Project Scope

This is an academic robotic prototype intended to demonstrate automated testing on a dental model. It is not designed or validated for clinical treatment or use on patients.
