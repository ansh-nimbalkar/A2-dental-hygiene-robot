"""Shared startup for the fake and real UR5e workflow entry points."""

import ipaddress
import math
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


def _vector(context, name):
    try:
        values = [float(value) for value in LaunchConfiguration(name).perform(context).split()]
    except ValueError as exc:
        raise RuntimeError(f"{name} must contain three numeric values") from exc
    if len(values) != 3 or not all(math.isfinite(value) for value in values):
        raise RuntimeError(f"{name} must contain three finite values")
    return " ".join(str(value) for value in values)


def _setup(context):
    mode = LaunchConfiguration("robot_mode").perform(context)
    fake = mode == "fake"
    provisional = LaunchConfiguration("allow_provisional_workcell").perform(context) == "true"
    parent = LaunchConfiguration("mount_parent").perform(context)
    if parent not in ("flange", "tool0"):
        raise RuntimeError("mount_parent must be flange or tool0")
    xyz, rpy = _vector(context, "mount_xyz"), _vector(context, "mount_rpy")
    description = Path(get_package_share_directory("dental_description"))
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
    required = {"tabletop", "jaw_model", "tool_rack", "rear_safety_plane", "right_safety_plane"}
    if not fake and not all(
        name in config.get("object_ids", []) and config.get("objects", {}).get(name, {}).get("enabled") is True
        for name in required
    ):
        raise RuntimeError("The real workcell must enable table, jaw, rack, rear and right boundaries")

    mappings = {
        "name": "ur5e", "ur_type": "ur5e", "use_fake_hardware": str(fake).lower(),
        "robot_ip": ip, "safety_limits": "true", "mount_parent": parent,
        "mount_xyz": xyz, "mount_rpy": rpy,
    }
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
    workcell = Node(
        package="dental_workcell", executable="workcell_node", output="screen",
        parameters=[workcell_path, {"robot_mode": mode, "allow_provisional_workcell": provisional}],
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
                "allow_execution": allow_execution, "launch_rviz": LaunchConfiguration("launch_rviz"),
            }.items(),
        )]),
        Node(
            package="dental_supervisor", executable="supervisor_node", output="screen",
            parameters=[{"allow_execution_requests": ParameterValue(allow_execution, value_type=bool)}],
        ),
        TimerAction(period=5.0, actions=[workcell]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot_mode", default_value="fake", choices=["fake", "real"]),
        DeclareLaunchArgument("mount_parent", choices=["flange", "tool0"]),
        DeclareLaunchArgument("mount_xyz", description="Measured parent-to-CAD X Y Z in metres"),
        DeclareLaunchArgument("mount_rpy", description="Measured parent-to-CAD roll pitch yaw in radians"),
        DeclareLaunchArgument("robot_ip", default_value=""),
        DeclareLaunchArgument("kinematics_params_file", default_value=""),
        DeclareLaunchArgument("workcell_config", default_value=""),
        DeclareLaunchArgument("allow_fake_execution", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("allow_real_execution", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("allow_provisional_workcell", default_value="false", choices=["true", "false"],
                              description="Commissioning opt-in: use uncalibrated simulation geometry on the real arm"),
        DeclareLaunchArgument("launch_rviz", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("ros_domain_id", default_value="87"),
        SetEnvironmentVariable("ROS_DOMAIN_ID", LaunchConfiguration("ros_domain_id")),
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
        OpaqueFunction(function=_setup),
    ])
