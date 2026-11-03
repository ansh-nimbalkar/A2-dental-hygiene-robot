# Real UR5e: current-state home (minimal alternate home mode)

This patch changes **only the real home reference source**. The original commissioned-home mode remains the default. The fake MVP remains unchanged.

When launched with `real_home_mode:=current_state`, the **first** supervisor `home` action:

1. Reads at least six fresh `/joint_states` samples over a window up to one second.
2. Rejects moving joints (>0.004 rad variation), high reported velocities (>0.02 rad/s), stale timestamps (>0.5 s), missing joints and disagreement between live `/joint_states` and MoveIt's current state (>0.02 rad).
3. Saves MoveIt's six-joint current state in memory as the return-home target.
4. Reports `CURRENT_STATE_HOME_LATCHED_NO_MOTION` and **does not command a trajectory**.

Subsequent `home` actions use the stored joint vector with the existing MoveIt path validation, collision scene and controller feedback. This reference remains fixed until the station node restarts. A restarting robot node or new launch creates a **new** reference only when the first home action is accepted.

## Build and verify (on lab Ubuntu ROS 2 Humble)

```bash
cd ~/Desktop/4231/A2-dental-hygiene-robot
source scripts/source_ros.sh --underlays-only
colcon build --packages-select dental_motion --symlink-install
source scripts/source_ros.sh
python3 scripts/tests/check_launch_structure.py
ros2 pkg executables dental_motion
strings install/dental_motion/lib/dental_motion/station_motion_node | grep DENTAL_CURRENT_STATE_HOME_V1
```

If applying the patch to an existing checkout, do not overwrite your measured calibration files. `git apply --check <PATH_TO_PATCH>` followed by `git apply <PATH_TO_PATCH>` should apply the patch to the matching uploaded baseline. Review `git diff` before building.

## Hardware connections

Start the UR driver separately with the correct robot IP, matching robot-specific kinematics YAML, active scaled trajectory controller and approved lab External Control procedure. **Do not run the separate RealSense or LifeCam ROS image drivers simultaneously with the dental perception nodes** (both attempt to own the cameras). Stop manually started camera static TF publishers if the calibrated dental launcher publishes the same child frames.

## Offline preflight

The former `home.approved.yaml` is **not needed** in this mode:

```bash
python3 scripts/tests/preflight_real_offline.py \
  --mode execution --home-mode current_state \
  --cameras calibration/cameras.real.yaml \
  --workcell calibration/workcell.real.yaml \
  --perception calibration/session/perception.real.yaml \
  --kinematics /ACTUAL/robot-specific-kinematics.yaml
```

Other commissioning checks are **not bypassed**. The uploaded baseline had `calibrated: false` in camera/workcell YAML and lacked `calibration/session/perception.real.yaml`; these must be completed from verified measurements. In particular the earlier overhead-camera calibration (38.338 px reprojection RMS, 66.9–148 mm leave-one-out) is inadequate for tooth-relative physical execution. Do not substitute placeholder or guessed values or falsely claim operator confirmation.

## Command to start the already-commissioned physical MVP

After confirming actual physical clearances, planning scene, camera frame accuracy, lab operator approval, and successful offline preflight:

```bash
ros2 launch scripts/launch/mvp_real.launch.py \
  real_home_mode:=current_state \
  confirm_current_state_home:=true \
  robot_kinematics_file:=/ACTUAL/robot-specific-kinematics.yaml \
  cameras_config:=$(pwd)/calibration/cameras.real.yaml \
  workcell_config:=$(pwd)/calibration/workcell.real.yaml \
  perception_config:=$(pwd)/calibration/session/perception.real.yaml \
  brush_tip_offset_x_m:=0.0 \
  brush_tip_offset_y_m:=0.0 \
  brush_tip_offset_z_m:=0.0 \
  confirm_real_calibration:=true \
  confirm_real_workcell:=true \
  load_workcell:=true \
  execute_real_motion:=true \
  enable_real_cycle:=true \
  launch_rviz:=true
```

`brush_tip_offset_* = 0` is only correct when no tool extension remains attached. Confirm the actual collision geometry for **whatever remains installed**, including camera bracket and flange attachments. `confirm_*` flags are operator declarations that must reflect real checks, not workarounds.

The launch does **not** command motion by itself. The following sends a **physical robot action goal** and must only be used after live preflight, inspection of the planned path and lab approval:

```bash
python3 scripts/tests/preflight_real_live.py --timeout 30 --require-scene
python3 scripts/tests/run_mvp_cycle.py --timeout 600 --goal-response-timeout 45
```

Expect the first home action feedback `CURRENT_STATE_HOME_LATCHED_NO_MOTION` with no movement. The first physical travel is toward inspection; if it is not clear, do not start the action. Never use RViz Execute to bypass the supervisor.

## Not validated here

This patch has been syntax/offline-tested only. The ROS 2 C++ package must be built on your Ubuntu setup and tested against fake hardware and live robot feedback before executing physical motion. Camera extrinsics, the ArUco layout, workcell geometry, UR kinematics/controller configuration and travel clearance were not certified from the uploaded ZIP.
