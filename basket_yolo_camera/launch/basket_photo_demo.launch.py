"""Run saved basket image publisher and YOLO subscriber without a live camera."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_image = PathJoinSubstitution([
        FindPackageShare('basket_yolo_camera'), 'examples', 'basket_top_view.jpg'
    ])
    return LaunchDescription([
        DeclareLaunchArgument('image_path', default_value=default_image),
        DeclareLaunchArgument('model', default_value='yolo11n.pt'),
        DeclareLaunchArgument('confidence', default_value='0.25'),
        Node(
            package='basket_yolo_camera', executable='photo_replay_node',
            output='screen', parameters=[{
                'image_path': LaunchConfiguration('image_path'),
                'output_topic': '/basket/test/image_raw',
                'fps': 2.0,
            }],
        ),
        Node(
            package='basket_yolo_camera', executable='basket_node',
            output='screen', parameters=[{
                'source': 'ros', 'input_topic': '/basket/test/image_raw',
                'model': LaunchConfiguration('model'),
                'target_classes': 'bowl,basket',
                'confidence': ParameterValue(LaunchConfiguration('confidence'), value_type=float),
                'max_fps': 2.0,
            }],
        ),
    ])
