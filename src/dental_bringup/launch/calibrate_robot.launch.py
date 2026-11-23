"""Extract the connected UR's factory kinematics without starting robot control."""
import ipaddress
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    address = ipaddress.IPv4Address(LaunchConfiguration("robot_ip").perform(context))
    if address.is_unspecified or address.is_multicast:
        raise RuntimeError("robot_ip must identify the UR controller")
    target = Path(LaunchConfiguration("target_filename").perform(context)).expanduser().resolve()
    if target.exists():
        raise RuntimeError(f"Calibration output already exists: {target}; reuse it after verification or select a new filename")
    if not target.parent.is_dir():
        raise RuntimeError(f"Create the calibration directory first: {target.parent}")
    return [Node(
        package="ur_calibration", executable="calibration_correction", output="screen",
        parameters=[{"robot_ip": str(address), "output_filename": str(target)}],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot_ip"),
        DeclareLaunchArgument("target_filename", description="New absolute YAML output path; existing files are preserved"),
        DeclareLaunchArgument("ros_domain_id", default_value="87"),
        SetEnvironmentVariable("ROS_DOMAIN_ID", LaunchConfiguration("ros_domain_id")),
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
        OpaqueFunction(function=_setup),
    ])
