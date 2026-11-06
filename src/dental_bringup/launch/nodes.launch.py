"""Bring up C++ app nodes only. Does not launch or control the UR driver."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mode = LaunchConfiguration("robot_mode")
    enable_perception = LaunchConfiguration("enable_perception")
    rgb_topic = LaunchConfiguration("rgb_topic")
    depth_topic = LaunchConfiguration("depth_topic")
    camera_info_topic = LaunchConfiguration("camera_info_topic")

    return LaunchDescription([
        DeclareLaunchArgument("robot_mode", default_value="fake",
                              description="fake or real; sets parameters only; never starts a UR driver"),
        DeclareLaunchArgument("enable_perception", default_value="false",
                              description="Start perception C++ node when sensor topics exist"),
        DeclareLaunchArgument("rgb_topic", default_value="/camera/color/image_raw"),
        DeclareLaunchArgument("depth_topic", default_value="/camera/aligned_depth_to_color/image_raw"),
        DeclareLaunchArgument("camera_info_topic", default_value="/camera/color/camera_info"),
        Node(package="dental_perception", executable="perception_node", output="screen",
             condition=IfCondition(enable_perception),
             parameters=[{"rgb_topic": rgb_topic,
                          "depth_topic": depth_topic,
                          "camera_info_topic": camera_info_topic}]),
        Node(package="dental_target_manager", executable="target_manager_node", output="screen"),
        Node(package="dental_supervisor", executable="supervisor_node", output="screen"),
        Node(package="dental_motion", executable="motion_node", output="screen",
             parameters=[{"robot_mode": mode}]),
        Node(package="dental_tool_control", executable="tool_control_node", output="screen",
             parameters=[{"robot_mode": mode}]),
    ])
