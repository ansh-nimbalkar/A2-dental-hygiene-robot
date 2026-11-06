# Real UR5e lab-day commands — repository (3), current-state home

This is a **launch/diagnostic overlay**, not an automated execution script. It
changes no C++ motion, supervisor, or perception logic. The bundled RViz config
has one display fix: `Fixed Frame: base_link`. The lab scripts add no motion
commands. The stored `calibration/ur5e_kinematics.yaml` was present in repo (3);
confirm the UR driver uses the SAME actual robot calibration.

## Exact current-state inventory

- `calibration/ur5e_kinematics.yaml`: present, contains `calib_...` hash.
- `calibration/cameras.real.yaml`: both transforms populated, `calibrated: true`.
  IMPORTANT: this flag does not remedy the measured C2 RMS of 38.338 px and
  leave-one-out errors of 66.9–148 mm. Not qualified for tooth-relative motion.
- `src/dental_perception/config/perception.real.yaml`: correct dictionary number
  `5` (`DICT_5X5_100`), **but still `marker_size_m: 0.06` even though mounted
  jaw markers are smaller**, centres all zero, layout false.
- `calibration/workcell.real.yaml`: calibrated false, table/jaw/brush dimensions
  null. Don't turn it into a fake scene or invent dimensions.
- `real_home_mode:=current_state`: already supported; no old home YAML required.
- Physical end effector absent: brush offsets 0.0 for provisional planning,
  but remaining bracket/camera/fixture collisions still need representation.
- `scripts/launch/mvp_real.launch.py` publishes both static camera transforms
  when `cameras.real.yaml` says `calibrated: true`. **Do not also start their
  standalone TF publishers**, which would create duplicate children.

## Before visiting the lab: one-time local preparation

Extract this overlay into the **existing** project directory (don't replace
`src/` or `calibration/cameras.real.yaml`). From the project root:

```bash
source scripts/source_ros.sh --underlays-only
colcon build --symlink-install --packages-up-to dental_motion dental_perception dental_supervisor dental_target_manager dental_bringup
source scripts/source_ros.sh
bash scripts/lab/00_prepare_offline.sh
```

The ZIP's source wasn't compiled in this environment. Build on Ubuntu ROS 2 Humble.

## On the physical robot — terminal 1 (UR driver)

With the robot connected and a trained lab operator controlling the pendant:

```bash
cd ~/Desktop/4231/A2-dental-hygiene-robot
source scripts/source_ros.sh
ros2 launch ur_robot_driver ur_control.launch.py \
  ur_type:=ur5e \
  robot_ip:=<REAL_ROBOT_IP> \
  kinematics_params_file:="$PWD/calibration/ur5e_kinematics.yaml" \
  launch_rviz:=false
```

Use the IP shown on the lab pendant. If a driver is already running, keep it;
do not start a second instance. For a strictly plan-only setup, launch the
robot driver with its trajectory controller **inactive** if supported by your
installed version (`ros2 launch ... --show-args`); the dental execution flag
does not disable RViz's independent Execute button. Never press RViz Execute.

## Cameras — IMPORTANT, select ONE ownership mode

**Recommended for the dental MVP:** the dental C++ nodes open both camera
devices directly; **DO NOT start** `rs_launch.py` or
`./setup_overhead_cam.sh --launch`. Those are for standalone C2 calibration,
and previously caused `Device or resource busy` / missing alias errors.

The LifeCam's previously observed device was `/dev/video2`, but recheck on
lab day (numbers may change):

```bash
v4l2-ctl --list-devices
ls -l /dev/dental_overhead
```

If alias missing and current LifeCam primary capture endpoint is `/dev/video2`:

```bash
bash scripts/cameras/setup_overhead_udev.sh /dev/video2
```

This script asks before installing a udev rule. The rule identifies the
actual USB camera, not just the ephemeral `/dev/videoN` index.

## Terminal 2 — Start dental live perception and MoveIt, plan ONLY

```bash
cd ~/Desktop/4231/A2-dental-hygiene-robot
bash scripts/lab/01_start_plan_only.sh
```

This starts the existing `mvp_real.launch.py` with:
`real_home_mode=current_state`, `execute_real_motion=false`,
`enable_real_cycle=false`, `load_workcell=false`, and brush offsets=0.
The dental launcher publishes the two camera static TFs; no extra camera or
TF terminal is needed.

RViz: Fixed Frame `base_link`, RobotModel and TF visible. Select
`ur_manipulator` in MotionPlanning; set Start State to Current State.
Show both Image topics `/dental/perception/overhead_preview` and
`/dental/perception/rgbd_preview` with Best Effort QoS if necessary.
Do **Plan**, never Execute or Plan & Execute. A good plan from current joints
is **not** evidence the path clears the real table or jaw.

## Terminal 3 — Check live feedback and both CV streams

```bash
cd ~/Desktop/4231/A2-dental-hygiene-robot
bash scripts/lab/02_readonly_diagnostics.sh
```

Additional individual read-only TF commands (Ctrl+C after output):

```bash
ros2 run tf2_ros tf2_echo base_link tool0
ros2 run tf2_ros tf2_echo base_link overhead_cam_optical
ros2 run tf2_ros tf2_echo tool0 rgbd_color_optical_frame
ros2 topic echo /dental/perception/model_localized --once
```

`model_localized=false` is expected while marker centres/yaws remain
uncommissioned. The 60 mm setting is for the **older, larger C2 markers**, not
the actual smaller jaw fiducials. Don't change the flag without real geometry.

## Terminal 4 — Existing real execution file gate (no motion)

After stop the plan-only instance, run:

```bash
cd ~/Desktop/4231/A2-dental-hygiene-robot
bash scripts/lab/03_execution_file_gate.sh
```

As uploaded, this returns
`FAIL: Real localization must be marker-calibrated and use no offline findings`.
After a genuine measured marker layout is commissioned, it will next check
table/jaw/brush collision geometry. That's a **required physical safety
condition**, not a spurious launch blocker. Do not mark unknown dimensions
`calibrated: true` merely to pass this test.

## Only after calibration and scene are actually complete

Stop the plan-only launch. UR driver remains running. The repository's real
launch supports the following **conditional** command; it must not be used
with the uploaded placeholder perception and workcell configurations:

```bash
cd ~/Desktop/4231/A2-dental-hygiene-robot
source scripts/source_ros.sh
ros2 launch scripts/launch/mvp_real.launch.py \
  real_home_mode:=current_state \
  confirm_current_state_home:=true \
  robot_kinematics_file:="$PWD/calibration/ur5e_kinematics.yaml" \
  cameras_config:="$PWD/calibration/cameras.real.yaml" \
  workcell_config:="$PWD/calibration/workcell.real.yaml" \
  perception_config:="$PWD/src/dental_perception/config/perception.real.yaml" \
  brush_tip_offset_x_m:=0.0 \
  brush_tip_offset_y_m:=0.0 \
  brush_tip_offset_z_m:=0.0 \
  confirm_real_calibration:=true \
  confirm_real_workcell:=true \
  load_workcell:=true \
  execute_real_motion:=true \
  enable_real_cycle:=true \
  rviz_config_file:="$PWD/scripts/rviz/dental_real_v5.rviz" \
  launch_rviz:=true
```

The `confirm_*` flags declare that real checks have occurred, **not** an
alternative to them. When truly commissioned, from separate terminals:

```bash
python3 scripts/tests/preflight_real_live.py --timeout 30 --require-scene
python3 scripts/tests/run_mvp_cycle.py --timeout 600 --goal-response-timeout 45
```

The second command **issues a physical action goal** and may move the robot.
Keep the pendant/E-stop available, supervise the entire path, and never run
it from a bad C2 transform or empty collision scene. Without a mounted
end-effector the original no-contact goal targets may bring the flange itself
close to the model; inspect the real hardware clearances accordingly.

Expected MVP result when the black stain remains: 2 hover passes, 3 inspections,
return to latched current-state home, a reported **residual stain**, and an
ABORTED action status (successful workflow demo, not cleaning success).
