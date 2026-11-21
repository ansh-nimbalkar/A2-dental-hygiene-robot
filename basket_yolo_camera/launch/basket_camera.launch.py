from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    arguments = [
        DeclareLaunchArgument('source', default_value='ros'),
        DeclareLaunchArgument('input_topic', default_value='/camera/camera/color/image_raw'),
        DeclareLaunchArgument('camera_index', default_value='0'),
        DeclareLaunchArgument('model', default_value='yolo11n.pt'),
        DeclareLaunchArgument('target_classes', default_value='bowl,basket'),
        DeclareLaunchArgument('confidence', default_value='0.25'),
        DeclareLaunchArgument('max_fps', default_value='8.0'),
    ]
    node = Node(
        package='basket_yolo_camera', executable='basket_node',
        name='basket_yolo_camera', output='screen',
        parameters=[{
            'source': LaunchConfiguration('source'),
            'input_topic': LaunchConfiguration('input_topic'),
            'camera_index': ParameterValue(LaunchConfiguration('camera_index'), value_type=int),
            'model': LaunchConfiguration('model'),
            'target_classes': LaunchConfiguration('target_classes'),
            'confidence': ParameterValue(LaunchConfiguration('confidence'), value_type=float),
            'max_fps': ParameterValue(LaunchConfiguration('max_fps'), value_type=float),
        }],
    )
    return LaunchDescription(arguments + [node])
