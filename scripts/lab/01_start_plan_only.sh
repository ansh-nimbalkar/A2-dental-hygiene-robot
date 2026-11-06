#!/usr/bin/env bash
# Launch dental real-robot perception and MoveIt WITHOUT dental physical execution.
# The real UR driver must already be running in a DIFFERENT terminal.
# Stop standalone realsense2_camera/usb_cam drivers before using direct CV camera mode.
# Do not use RViz Execute (it is separate from the dental motion flag).
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT"
source scripts/source_ros.sh
printf 'Starting live perception and MoveIt PLAN-ONLY; physical dental execution disabled.\n'
exec ros2 launch scripts/launch/mvp_real.launch.py \
  real_home_mode:=current_state \
  robot_kinematics_file:="$PWD/calibration/ur5e_kinematics.yaml" \
  cameras_config:="$PWD/calibration/cameras.real.yaml" \
  workcell_config:="$PWD/calibration/workcell.real.yaml" \
  perception_config:="$PWD/src/dental_perception/config/perception.real.yaml" \
  rviz_config_file:="$PWD/scripts/rviz/dental_real_v5.rviz" \
  brush_tip_offset_x_m:=0.0 \
  brush_tip_offset_y_m:=0.0 \
  brush_tip_offset_z_m:=0.0 \
  load_workcell:=false \
  confirm_current_state_home:=false \
  confirm_real_calibration:=false \
  confirm_real_workcell:=false \
  execute_real_motion:=false \
  enable_real_cycle:=false \
  launch_rviz:=true
