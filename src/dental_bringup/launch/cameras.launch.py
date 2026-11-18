"""Wrist RealSense RGB-D capture; robot TF comes from the existing workflow."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.actions import ResetLaunchConfigurations, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    arguments = {
        "camera_namespace": "camera", "camera_name": "camera",
        "align_depth.enable": "true",
        "pointcloud.enable": LaunchConfiguration("publish_pointcloud"),
    }
    return LaunchDescription([
        DeclareLaunchArgument("ros_domain_id", default_value="87"),
        DeclareLaunchArgument("publish_pointcloud", default_value="false", choices=["true", "false"]),
        SetEnvironmentVariable("ROS_DOMAIN_ID", LaunchConfiguration("ros_domain_id")),
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
        GroupAction(actions=[
            ResetLaunchConfigurations(arguments),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(Path(get_package_share_directory("realsense2_camera")) / "launch/rs_launch.py")),
            ),
        ]),
    ])
