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
        "serial_no": LaunchConfiguration("camera_serial"),
        "align_depth.enable": "true",
        "rgb_camera.color_profile": LaunchConfiguration("color_profile"),
        "depth_module.depth_profile": LaunchConfiguration("depth_profile"),
        "enable_sync": LaunchConfiguration("enable_camera_sync"),
        "pointcloud.enable": LaunchConfiguration("publish_pointcloud"),
    }
    return LaunchDescription([
        DeclareLaunchArgument("ros_domain_id", default_value="87"),
        DeclareLaunchArgument("camera_serial", default_value="''",
                              description="Optional RealSense serial; prefix numeric serials with _ as required by the wrapper"),
        DeclareLaunchArgument("publish_pointcloud", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("color_profile", default_value="1280x720x15",
                              description="RealSense RGB width x height x fps; use a profile supported by the device"),
        DeclareLaunchArgument("depth_profile", default_value="1280x720x15",
                              description="Native RealSense depth profile before colour alignment"),
        DeclareLaunchArgument("enable_camera_sync", default_value="true", choices=["true", "false"],
                              description="Synchronise RGB/depth framesets; choose matching stream frame rates"),
        SetEnvironmentVariable("ROS_DOMAIN_ID", LaunchConfiguration("ros_domain_id")),
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
        GroupAction(actions=[
            ResetLaunchConfigurations(arguments),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(Path(get_package_share_directory("realsense2_camera")) / "launch/rs_launch.py")),
            ),
        ]),
    ])
