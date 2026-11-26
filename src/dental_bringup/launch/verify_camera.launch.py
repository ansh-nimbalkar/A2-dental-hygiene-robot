"""Read-only multi-view check; use the already-running wrist camera and robot TF."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler, SetEnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    check=Node(package='dental_perception',executable='verify_camera.py',output='screen',parameters=[{
        'output':ParameterValue(LaunchConfiguration('output'),value_type=str),'marker_size_m':ParameterValue(LaunchConfiguration('marker_size_m'),value_type=float),
        'timeout_s':ParameterValue(LaunchConfiguration('timeout_s'),value_type=float)}])
    return LaunchDescription([
        DeclareLaunchArgument('ros_domain_id',default_value='87'),
        DeclareLaunchArgument('output',default_value='',description='Optional separate JSON report; calibration YAML is never written'),
        DeclareLaunchArgument('marker_size_m',default_value='0.056'),
        DeclareLaunchArgument('timeout_s',default_value='180.0'),
        SetEnvironmentVariable('ROS_DOMAIN_ID',LaunchConfiguration('ros_domain_id')),
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY','1'),
        RegisterEventHandler(OnProcessExit(target_action=check,on_exit=[EmitEvent(event=Shutdown(reason='Camera verification finished'))])),
        check])
