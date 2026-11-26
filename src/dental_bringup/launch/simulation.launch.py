"""Full fake UR5e, synthetic cameras and perception; start cycles through actions."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription
from launch.actions import RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory("dental_bringup"))
    description = Path(get_package_share_directory("dental_description"))
    cameras = Node(
        package="dental_bringup", executable="simulation_cameras.py", output="screen",
        parameters=[{
            "jaw_localization": LaunchConfiguration("jaw_localization"),
            "scenario": LaunchConfiguration("scenario"),
            "workcell_config": LaunchConfiguration("workcell_config"),
            "tool_geometry_file": LaunchConfiguration("tool_geometry_file"),
            "perception_config": LaunchConfiguration("perception_config"),
        }],
    )
    return LaunchDescription([
        DeclareLaunchArgument("ros_domain_id", default_value="96"),
        DeclareLaunchArgument("treatment_mode", default_value="noncontact", choices=["noncontact", "brush_rehearsal", "brush"]),
        DeclareLaunchArgument("jaw_localization", default_value="colour_edges", choices=["colour_edges", "aruco"]),
        DeclareLaunchArgument("scenario", default_value="persistent", choices=["persistent", "clean"]),
        DeclareLaunchArgument("launch_rviz", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("pickup_before_cleaning", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("enable_tool_return", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("allow_fake_execution", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("perception_config", default_value=str(Path(get_package_share_directory("dental_perception")) / "config/perception.yaml")),
        DeclareLaunchArgument("workcell_config", default_value=str(description / "config/workcell.sim.yaml")),
        DeclareLaunchArgument("tool_geometry_file", default_value=str(description / "config/tool_geometry.yaml")),
        SetEnvironmentVariable("ROS_DOMAIN_ID", LaunchConfiguration("ros_domain_id")),
        SetEnvironmentVariable("ROS_LOCALHOST_ONLY", "1"),
        RegisterEventHandler(OnProcessExit(
            target_action=cameras,
            on_exit=[EmitEvent(event=Shutdown(reason="Synthetic cameras stopped"))],
        )),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / "launch/fake_workflow.launch.py")),
            launch_arguments={
                "jaw_localization": LaunchConfiguration("jaw_localization"),
                "enable_perception": "true",
                "enable_tool_return": LaunchConfiguration("enable_tool_return"),
                "pickup_before_cleaning": LaunchConfiguration("pickup_before_cleaning"),
                "treatment_mode": LaunchConfiguration("treatment_mode"),
                "reliable_images": "true",
                "perception_config": LaunchConfiguration("perception_config"),
                "allow_fake_execution": LaunchConfiguration("allow_fake_execution"),
                "launch_rviz": LaunchConfiguration("launch_rviz"),
                "ros_domain_id": LaunchConfiguration("ros_domain_id"),
                "workcell_config": LaunchConfiguration("workcell_config"),
                "tool_geometry_file": LaunchConfiguration("tool_geometry_file"),
            }.items(),
        ),
        cameras,
    ])
