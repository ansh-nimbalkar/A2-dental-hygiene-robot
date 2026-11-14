"""Display the locked CAD assembly and its reference frames."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    description = FindPackageShare("dental_description")
    model = PathJoinSubstitution([description, "urdf", "end_effector_preview.urdf.xacro"])
    rviz_config = PathJoinSubstitution([description, "rviz", "end_effector_preview.rviz"])
    robot_description = ParameterValue(
        Command([FindExecutable(name="xacro"), " ", model]), value_type=str
    )

    return LaunchDescription([
        DeclareLaunchArgument("launch_rviz", default_value="true"),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="dental_ee_preview_state_publisher",
            namespace="dental_ee_preview",
            parameters=[{"robot_description": robot_description}],
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="dental_ee_preview_rviz",
            arguments=["-d", rviz_config],
            condition=IfCondition(LaunchConfiguration("launch_rviz")),
        ),
    ])
