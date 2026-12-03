"""Shared startup for the fake and real UR5e workflow entry points."""

import ipaddress
import math
import os
import stat
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, GroupAction, IncludeLaunchDescription
from launch.actions import OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, TimerAction
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro
import yaml


def _vector(context, name, fallback):
    try:
        text = LaunchConfiguration(name).perform(context)
        values = [float(value) for value in text.split()] if text else list(fallback)
    except ValueError as exc:
        raise RuntimeError(f"{name} must contain three numeric values") from exc
    if len(values) != 3 or not all(math.isfinite(value) for value in values):
        raise RuntimeError(f"{name} must contain three finite values")
    return " ".join(str(value) for value in values)


def fixture_support(config):
    table = config["objects"]["tabletop"]
    mat = config["objects"].get("fixture_mat", {})
    if not mat.get("enabled", False):
        return table
    if "fixture_mat" not in config["object_ids"] or mat.get("geometry_type") != "box":
        raise RuntimeError("Register the enabled fixture_mat box in object_ids")

    def horizontal_box(box):
        x, y, z = box["position_m"]
        w, h, thickness = box["dimensions_m"]
        qx, qy, qz, qw = box["orientation_xyzw"]
        if (not all(math.isfinite(v) for v in (x,y,z,w,h,thickness,qx,qy,qz,qw)) or
                min(w,h,thickness) <= 0 or abs(qx)+abs(qy) > 1e-5 or
                not math.isclose(qz*qz+qw*qw,1.,abs_tol=.001)):
            raise RuntimeError("The tabletop and fixture_mat must be horizontal boxes with finite dimensions")
        return x,y,z,w,h,thickness,2*math.atan2(qz,qw)

    tx,ty,tz,tw,th,td,ta = horizontal_box(table)
    x,y,z,w,h,d,a = horizontal_box(mat)
    if not math.isclose(z-d/2,tz+td/2,abs_tol=.0002):
        raise RuntimeError("The bottom of fixture_mat must rest on the tabletop")
    dx, dy = x-tx, y-ty
    c, s = abs(math.cos(a-ta)), abs(math.sin(a-ta))
    if (abs(math.cos(ta)*dx+math.sin(ta)*dy)+(w*c+h*s)/2 > tw/2+.0002 or
            abs(-math.sin(ta)*dx+math.cos(ta)*dy)+(w*s+h*c)/2 > th/2+.0002):
        raise RuntimeError("fixture_mat extends outside the tabletop")
    return mat


def _setup(context):
    mode = LaunchConfiguration("robot_mode").perform(context)
    fake = mode == "fake"
    tool_return = LaunchConfiguration("enable_tool_return").perform(context) == "true"
    provisional = LaunchConfiguration("allow_provisional_workcell").perform(context) == "true"
    description = Path(get_package_share_directory("dental_description"))
    geometry_file = LaunchConfiguration("tool_geometry_file").perform(context)
    with open(geometry_file) as stream:
        tool_geometry = yaml.safe_load(stream)
    parent = LaunchConfiguration("mount_parent").perform(context) or tool_geometry["mount"]["parent"]
    if parent not in ("flange", "tool0"):
        raise RuntimeError("mount_parent must be flange or tool0")
    if parent != tool_geometry["mount"]["parent"] and not all(
        LaunchConfiguration(name).perform(context) for name in ("mount_xyz", "mount_rpy")
    ):
        raise RuntimeError("Changing mount_parent requires explicit mount_xyz and mount_rpy")
    xyz = _vector(context, "mount_xyz", tool_geometry["mount"]["xyz_m"])
    rpy = _vector(context, "mount_rpy", tool_geometry["mount"]["rpy_rad"])
    bringup = Path(get_package_share_directory("dental_bringup"))
    driver = Path(get_package_share_directory("ur_robot_driver"))
    ip = "127.0.0.1" if fake else LaunchConfiguration("robot_ip").perform(context)
    if not fake:
        address = ipaddress.IPv4Address(ip)
        if address.is_unspecified or address.is_multicast:
            raise RuntimeError("robot_ip must identify the physical UR5e")
    workcell_path = LaunchConfiguration("workcell_config").perform(context)
    if not workcell_path:
        if not fake:
            raise RuntimeError("Real mode requires a measured workcell_config")
        workcell_path = str(description / "config/workcell.sim.yaml")
    workcell_path = str(Path(workcell_path).expanduser().resolve(strict=True))
    with open(workcell_path) as stream:
        config = yaml.safe_load(stream)["dental_workcell"]["ros__parameters"]
    expected_profile = "simulation" if fake else "real"
    profile_matches = config.get("profile") == expected_profile and config.get("calibrated") is (not fake)
    provisional_matches = (not fake and provisional and
                           config.get("profile") == "simulation" and config.get("calibrated") is False)
    if not (profile_matches or provisional_matches):
        raise RuntimeError(f"{mode} mode requires profile={expected_profile}, calibrated={not fake}")
    if config.get("reference_frame") != "base_link":
        raise RuntimeError("The integrated UR5e workcell must use reference_frame=base_link")
    support = fixture_support(config)
    support_z = support["position_m"][2] + support["dimensions_m"][2]/2
    required = {"tabletop", "jaw_model", "tool_rack", "rear_safety_plane", "right_safety_plane"}
    if not fake and not all(
        name in config.get("object_ids", []) and config.get("objects", {}).get(name, {}).get("enabled") is True
        for name in required
    ):
        raise RuntimeError("The real workcell must enable table, jaw, rack, rear and right boundaries")

    mappings = {
        "name": "ur5e", "ur_type": "ur5e", "use_fake_hardware": str(fake).lower(),
        "robot_ip": ip, "safety_limits": "true", "mount_parent": parent,
        "mount_xyz": xyz, "mount_rpy": rpy, "tool_geometry_file": geometry_file,
        "detachable_tool": str(tool_return).lower(),
    }
    if fake:
        mappings["initial_positions_file"] = str(description / "config/fake_initial_positions.yaml")
    if not fake:
        calibration_path = Path(LaunchConfiguration("kinematics_params_file").perform(context)).expanduser().resolve(strict=True)
        with calibration_path.open() as stream:
            calibration = yaml.safe_load(stream)
        if not isinstance(calibration, dict) or not calibration.get("kinematics", {}).get("hash"):
            raise RuntimeError("kinematics_params_file must contain extracted UR calibration with a hash")
        mappings.update({
            "kinematics_params": str(calibration_path),
            "script_filename": str(Path(get_package_share_directory("ur_client_library")) / "resources/external_control.urscript"),
            "input_recipe_filename": str(driver / "resources/rtde_input_recipe.txt"),
            "output_recipe_filename": str(driver / "resources/rtde_output_recipe.txt"),
            "headless_mode": "false", "use_tool_communication": "false",
        })
    model = xacro.process_file(str(description / "urdf/ur5e_dental.urdf.xacro"), mappings=mappings)
    temporary_model = tempfile.TemporaryDirectory(prefix="dental_workflow_")
    model_path = Path(temporary_model.name) / "ur5e_dental.urdf"
    model_path.write_text(model.toprettyxml(indent="  "))
    allow_execution = LaunchConfiguration("allow_fake_execution" if fake else "allow_real_execution")
    enable_perception = LaunchConfiguration("enable_perception").perform(context) == "true"
    perception_path = LaunchConfiguration("perception_config").perform(context)
    with open(perception_path) as stream:
        perception_config = yaml.safe_load(stream)["perception"]["ros__parameters"]
    perception_nodes = []
    if enable_perception and LaunchConfiguration("launch_perception_nodes").perform(context) == "true":
        perception_nodes = [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup / "launch/perception.launch.py")),
            launch_arguments={"robot_mode": mode, "perception_config": perception_path,
                              "reliable_images": LaunchConfiguration("reliable_images"),
                              "table_height_m": str(support_z),
                              "jaw_localization": LaunchConfiguration("jaw_localization"),
                              "rack_config": LaunchConfiguration("rack_config"),
                              "depth_verification": LaunchConfiguration("depth_verification"),
                              "ros_domain_id": LaunchConfiguration("ros_domain_id")}.items(),
        )]
    workcell = Node(
        package="dental_workcell", executable="workcell_node", output="screen",
        parameters=[workcell_path, {"robot_mode": mode, "allow_provisional_workcell": provisional,
                                   "enable_localization": enable_perception,
                                   "external_rack_updates": tool_return}],
    )

    def cleanup(_context):
        temporary_model.cleanup()
        return []

    driver_arguments = {
        "ur_type": "ur5e", "robot_ip": ip, "use_fake_hardware": str(fake).lower(),
        "initial_joint_controller": "joint_trajectory_controller" if fake else "scaled_joint_trajectory_controller",
        "activate_joint_controller": "true" if fake else allow_execution,
        "description_package": "ur_description", "description_file": str(model_path),
        "launch_rviz": "false", "launch_dashboard_client": "false",
        "headless_mode": "false", "use_tool_communication": "false",
    }
    if not fake:
        driver_arguments["kinematics_params_file"] = str(calibration_path)
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        RegisterEventHandler(OnProcessExit(
            target_action=workcell,
            on_exit=[EmitEvent(event=Shutdown(reason="Workcell stopped; stopping UR5e workflow"))],
        )),
        GroupAction(scoped=True, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(driver / "launch/ur_control.launch.py")),
            launch_arguments=driver_arguments.items(),
        )]),
        GroupAction(scoped=True, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(bringup / "launch/moveit.launch.py")),
            launch_arguments={
                "robot_description_file": str(model_path), "robot_mode": mode,
                "velocity_scaling": LaunchConfiguration("velocity_scaling"),
                "acceleration_scaling": LaunchConfiguration("acceleration_scaling"),
                "brushing_config": LaunchConfiguration("brushing_config"),
                "allow_real_contact_execution": LaunchConfiguration("allow_real_contact_execution"),
                "allow_execution": allow_execution, "launch_rviz": LaunchConfiguration("launch_rviz"),
                "max_real_joint_excursion_rad": LaunchConfiguration("max_real_joint_excursion_rad"),
                "max_joint_excursion_rad": LaunchConfiguration("max_joint_excursion_rad"),
                "enable_tool_return": str(tool_return).lower(),
                "rack_config": LaunchConfiguration("rack_config"),
            }.items(),
        )]),
        Node(
            package="dental_supervisor", executable="supervisor_node", output="screen",
            parameters=[perception_path, {
                "treatment_mode": LaunchConfiguration("treatment_mode"),
                "repeat_cycles": ParameterValue(LaunchConfiguration("repeat_cycles"), value_type=bool),
                "allow_real_contact_execution": ParameterValue(LaunchConfiguration("allow_real_contact_execution"), value_type=bool),
                "allow_execution_requests": ParameterValue(allow_execution, value_type=bool),
                "robot_mode": mode,
                "enable_tool_return": tool_return,
                "pickup_before_cleaning": ParameterValue(LaunchConfiguration("pickup_before_cleaning"), value_type=bool),
                "refine_jaw_at_inspection": enable_perception and LaunchConfiguration("jaw_localization").perform(context)=="colour_edges",
                "brush_tip_calibrated": tool_geometry["brush"].get("calibrated") is True,
                "marker_layout_verified": perception_config.get("jaw_tape_layout_verified" if LaunchConfiguration("jaw_localization").perform(context)=="colour_edges" else "marker_layout_verified") is True,
                "workcell_calibrated": config.get("profile") == "real" and config.get("calibrated") is True,
            }],
        ),
        TimerAction(period=5.0, actions=[workcell]),
    ] + perception_nodes + tool_nodes(context, tool_return, fake, workcell_path, geometry_file, support_z)


def tool_serial_port(value, fake=False):
    if fake:
        return "/dev/ttyACM0" if value == "auto" else value
    if value == "auto":
        ports = sorted(p for p in Path("/dev/serial/by-id").glob("*") if "teensy" in p.name.lower())
        if len(ports) != 1:
            raise RuntimeError("Expected one Teensy under /dev/serial/by-id; connect it with USB Serial firmware, "
                               "or pass tool_serial_port:=/dev/serial/by-id/<your-device>")
        value = str(ports[0])
    port = Path(value).expanduser()
    if not port.exists() or not stat.S_ISCHR(port.stat().st_mode):
        raise RuntimeError(f"Tool serial port is not a connected character device: {port}")
    if not os.access(port, os.R_OK | os.W_OK):
        raise RuntimeError(f"No read/write access to {port}; check dialout/Teensy udev permissions and log in again")
    return str(port)


def tool_nodes(context, enabled, fake, workcell_path, geometry_file, support_z):
    if not enabled:
        return []
    serial_port = tool_serial_port(LaunchConfiguration("tool_serial_port").perform(context), fake)
    method=LaunchConfiguration("rack_localization").perform(context)
    if not fake and method=="yolo":
        model = Path(LaunchConfiguration("rack_model").perform(context)).expanduser()
        if not model.is_file() or not os.access(model, os.R_OK):
            raise RuntimeError("Real rack localisation requires a readable rack_model:=/absolute/path/best.onnx")
    pose_mode = "preset" if fake else method
    shared = {"robot_mode": "fake" if fake else "real", "rack_pose_mode": pose_mode,
              "rack_config": LaunchConfiguration("rack_config"),
              "use_rack_gripper": ParameterValue(LaunchConfiguration("use_rack_gripper"), value_type=bool),
              "tool_geometry_file": geometry_file, "workcell_config": workcell_path,
              "pickup_before_cleaning": ParameterValue(LaunchConfiguration("pickup_before_cleaning"), value_type=bool)}
    return [
        Node(package="dental_tool_control", executable="tool_control_node", output="screen",
             parameters=[str(Path(get_package_share_directory("dental_tool_control"))/"config/tool_control.yaml"),
                         {"robot_mode": "fake" if fake else "real", "use_motion": False, "defer_rack_hold": True,
                          "initial_tool": "none" if LaunchConfiguration("pickup_before_cleaning").perform(context)=="true" else "brush",
                          "use_rack_gripper": ParameterValue(LaunchConfiguration("use_rack_gripper"), value_type=bool),
                          "serial_port": serial_port,
                          "open_serial_on_goal": True}]),
        Node(package="dental_tool_control", executable="rack_manager.py", output="screen",
             parameters=[shared, {"allow_execution": ParameterValue(
                 LaunchConfiguration("allow_fake_execution" if fake else "allow_real_execution"), value_type=bool),
                 "rack_survey_height_m": ParameterValue(LaunchConfiguration("rack_survey_height_m"),value_type=float)}]),
        Node(package="dental_perception", executable="rack_perception.py", output="screen",
             parameters=[{"rack_pose_mode": pose_mode, "rack_config": LaunchConfiguration("rack_config"),
                          "use_rack_gripper": ParameterValue(LaunchConfiguration("use_rack_gripper"), value_type=bool),
                          "rack_model": LaunchConfiguration("rack_model"),
                          "depth_verification": ParameterValue(LaunchConfiguration("depth_verification"), value_type=bool),
                          "table_height_m": support_z}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("velocity_scaling", default_value="", description="Transit velocity fraction: fake 0.30, real 0.15"),
        DeclareLaunchArgument("acceleration_scaling", default_value="", description="Transit acceleration fraction: fake 0.20, real 0.10"),
        DeclareLaunchArgument("treatment_mode", default_value="noncontact", choices=["noncontact", "brush_rehearsal", "brush"]),
        DeclareLaunchArgument("repeat_cycles", default_value="false", choices=["true", "false"],
                              description="After full pickup/clean/return, pause at overview for 3 seconds and repeat"),
        DeclareLaunchArgument("brushing_config", default_value=str(Path(get_package_share_directory("dental_motion")) / "config/brushing.yaml")),
        DeclareLaunchArgument("allow_real_contact_execution", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("tool_geometry_file", default_value=str(Path(get_package_share_directory("dental_description")) / "config/tool_geometry.yaml")),
        DeclareLaunchArgument("enable_perception", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("depth_verification", default_value="true", choices=["true", "false"],
                              description="False uses RGB/CAD localisation and inspection without depth rejection; RGB exposure-time TF remains required"),
        DeclareLaunchArgument("enable_tool_return", default_value="false", choices=["true", "false"],
                              description="Localise R11 rack, pick up brush, clean and return tool; starts tool control"),
        DeclareLaunchArgument("pickup_before_cleaning", default_value="true", choices=["true", "false"],
                              description="Start empty with parked tool; false retains the earlier return-only cycle"),
        DeclareLaunchArgument("jaw_localization", default_value="colour_edges", choices=["colour_edges", "aruco"]),
        DeclareLaunchArgument("rack_config", default_value=str(Path(get_package_share_directory("dental_description")) / "config/rack.yaml")),
        DeclareLaunchArgument("rack_localization", default_value="colour_edges", choices=["colour_edges","yolo"], description="Live rack localisation: keyed upper-lid outline (default), or legacy YOLO"),
        DeclareLaunchArgument("rack_model", default_value="", description="Trained YOLOv8 pose ONNX; required only for rack_localization=yolo"),
        DeclareLaunchArgument("rack_survey_height_m", default_value="0.40", description="Wrist optical height above table for fresh rack geometry acquisition (0.38..0.60 m)"),
        DeclareLaunchArgument("use_rack_gripper", default_value="true", choices=["true", "false"],
                              description="Enable the new channel-1 rack servo during tool return"),
        DeclareLaunchArgument("tool_serial_port", default_value="auto",
                              description="Automatically select one Teensy by USB ID, or specify its serial device"),
        DeclareLaunchArgument("reliable_images", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("launch_perception_nodes", default_value="true", choices=["true", "false"],
                              description="False permits separately launched perception while keeping jaw localisation enabled"),
        DeclareLaunchArgument("perception_config", default_value=str(Path(get_package_share_directory("dental_perception")) / "config/perception.yaml")),
        DeclareLaunchArgument("robot_mode", default_value="fake", choices=["fake", "real"]),
        DeclareLaunchArgument("mount_parent", default_value="", description="Empty uses tool_geometry_file"),
        DeclareLaunchArgument("mount_xyz", default_value="", description="Measured parent-to-CAD X Y Z in metres"),
        DeclareLaunchArgument("mount_rpy", default_value="", description="Measured parent-to-CAD roll pitch yaw in radians"),
        DeclareLaunchArgument("robot_ip", default_value=""),
        DeclareLaunchArgument("kinematics_params_file", default_value=""),
        DeclareLaunchArgument("workcell_config", default_value=""),
        DeclareLaunchArgument("allow_fake_execution", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("allow_real_execution", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("max_real_joint_excursion_rad", default_value="0.0",
                              description="Optional per-joint commissioning cap in radians; 0 disables it"),
        DeclareLaunchArgument("max_joint_excursion_rad", default_value="3.141592653589793",
                              description="Per-request raw joint window in fake and real modes; default 180 degrees; cumulative travel and detour guards also apply"),
        DeclareLaunchArgument("allow_provisional_workcell", default_value="false", choices=["true", "false"],
                              description="Commissioning opt-in: use uncalibrated simulation geometry on the real arm"),
        DeclareLaunchArgument("launch_rviz", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("ros_domain_id", default_value="87"),
        SetEnvironmentVariable("ROS_DOMAIN_ID", LaunchConfiguration("ros_domain_id")),
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
        OpaqueFunction(function=_setup),
    ])
