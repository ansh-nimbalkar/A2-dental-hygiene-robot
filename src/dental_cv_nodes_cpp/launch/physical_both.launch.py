"""Launch two independent C++ perception nodes; no camera drivers, action servers, or UR5e commands."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    params = os.path.join(get_package_share_directory('dental_cv_nodes_cpp'), 'config', 'pipeline.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('overhead_topic', default_value='/overhead/image_raw'),
        DeclareLaunchArgument('rgb_topic', default_value='/camera/camera/color/image_raw'),
        DeclareLaunchArgument('depth_topic', default_value='/camera/camera/aligned_depth_to_color/image_raw'),
        DeclareLaunchArgument('info_topic', default_value='/camera/camera/color/camera_info'),
        Node(package='dental_cv_nodes_cpp', executable='overhead_marker_node', name='overhead_marker_node', output='screen',
             parameters=[params, {'image_topic': LaunchConfiguration('overhead_topic')}]),
        Node(package='dental_cv_nodes_cpp', executable='rgbd_blemish_node', name='rgbd_blemish_node', output='screen',
             parameters=[params, {'rgb_topic': LaunchConfiguration('rgb_topic'),
                                  'depth_topic': LaunchConfiguration('depth_topic'),
                                  'camera_info_topic': LaunchConfiguration('info_topic')}]),
    ])
