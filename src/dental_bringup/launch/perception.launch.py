"""Perception and target selection against existing cameras, robot TF and workcell."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _setup(context):
    parameters = [str(Path(LaunchConfiguration("perception_config").perform(context)).expanduser().resolve(strict=True))]
    parameters.append({"robot_mode": LaunchConfiguration("robot_mode").perform(context),
                       "reliable_images": ParameterValue(LaunchConfiguration("reliable_images"), value_type=bool),
                       "jaw_table_height_m": float(LaunchConfiguration("table_height_m").perform(context))})
    return [
        Node(package="dental_perception", executable="perception_node", output="screen", parameters=parameters),
        Node(package="dental_target_manager", executable="target_manager_node", output="screen"),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot_mode", default_value="real", choices=["real", "fake"]),
        DeclareLaunchArgument("reliable_images", default_value="false", choices=["true", "false"],
                              description="Reliable synthetic RGB-D; live sensor-data QoS stays the default"),
        DeclareLaunchArgument("perception_config", default_value=str(Path(get_package_share_directory("dental_perception")) / "config/perception.yaml")),
        DeclareLaunchArgument("table_height_m", default_value="0.0", description="Top of the configured table in base_link metres"),
        DeclareLaunchArgument("ros_domain_id", default_value="87"),
        SetEnvironmentVariable("ROS_DOMAIN_ID", LaunchConfiguration("ros_domain_id")),
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
        OpaqueFunction(function=_setup),
    ])
