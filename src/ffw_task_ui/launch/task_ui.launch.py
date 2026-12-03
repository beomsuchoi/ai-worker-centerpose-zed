from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('target_namespace', default_value=''),
        DeclareLaunchArgument('request_timeout_sec', default_value='5.0'),
        DeclareLaunchArgument('image_topic', default_value='/centerpose/image_axes/compressed',
                              description='CompressedImage topic containing the XYZ overlay'),
        Node(package='ffw_task_ui', executable='task_ui', output='screen', parameters=[{
            'target_namespace': ParameterValue(LaunchConfiguration('target_namespace'), value_type=str),
            'request_timeout_sec': ParameterValue(LaunchConfiguration('request_timeout_sec'), value_type=float),
            'image_topic': ParameterValue(LaunchConfiguration('image_topic'), value_type=str),
        }]),
    ])
