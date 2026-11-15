"""Integrated UR5e supervisor, motion and workcell: real hardware."""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mount_parent", choices=["flange", "tool0"]),
        DeclareLaunchArgument("mount_xyz", description="Parent-to-CAD X Y Z in metres"),
        DeclareLaunchArgument("mount_rpy", description="Parent-to-CAD roll pitch yaw in radians"),
        DeclareLaunchArgument("robot_ip", description="Physical UR5e IPv4 address"),
        DeclareLaunchArgument("kinematics_params_file", description="Calibration YAML extracted from this UR5e"),
        DeclareLaunchArgument("workcell_config", description="Measured profile=real, calibrated=true workcell YAML"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                get_package_share_directory("dental_bringup") + "/launch/workflow.launch.py"),
            launch_arguments={
                "robot_mode": "real",
                "mount_parent": LaunchConfiguration("mount_parent"),
                "mount_xyz": LaunchConfiguration("mount_xyz"),
                "mount_rpy": LaunchConfiguration("mount_rpy"),
            }.items(),
        ),
    ])
