"""Integrated UR5e supervisor, motion and workcell: real hardware."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot_ip", description="Physical UR5e IPv4 address"),
        DeclareLaunchArgument("kinematics_params_file", description="Calibration YAML extracted from this UR5e"),
        DeclareLaunchArgument("workcell_config", description="Measured profile=real, calibrated=true workcell YAML"),
        DeclareLaunchArgument("launch_cameras", default_value="false", choices=["true", "false"],
                              description="Start the wrist RealSense RGB-D driver"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                get_package_share_directory("dental_bringup") + "/launch/workflow.launch.py"),
            launch_arguments={
                "robot_mode": "real",
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                get_package_share_directory("dental_bringup") + "/launch/cameras.launch.py"),
            condition=IfCondition(LaunchConfiguration("launch_cameras")),
        ),
    ])
