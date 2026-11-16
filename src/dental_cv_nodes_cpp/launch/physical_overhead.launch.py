from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    config = os.path.join(get_package_share_directory('dental_cv_nodes_cpp'),'config','pipeline.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('overhead_topic', default_value='/overhead/image_raw'),
        Node(package='dental_cv_nodes_cpp', executable='overhead_marker_node', name='overhead_marker_node',
             output='screen', parameters=[config, {'image_topic': LaunchConfiguration('overhead_topic')}]),
    ])
