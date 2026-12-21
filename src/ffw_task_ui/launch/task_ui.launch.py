from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import EqualsSubstitution, IfElseSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    yopo = EqualsSubstitution(LaunchConfiguration('pose_backend'), 'yopo')
    topic = ParameterValue(LaunchConfiguration('image_topic'), value_type=str)
    return LaunchDescription([
        DeclareLaunchArgument('pose_backend', default_value='centerpose',
                              choices=['centerpose', 'yopo']),
        DeclareLaunchArgument('target_namespace', default_value=''),
        DeclareLaunchArgument('request_timeout_sec', default_value='5.0'),
        DeclareLaunchArgument('image_topic', default_value=IfElseSubstitution(
            yopo, if_value='/yopo/image_depth_visualized/compressed',
            else_value='/centerpose/image_axes/compressed')),
        Node(package='ffw_task_ui', executable='yopo_preview', output='screen',
             condition=IfCondition(yopo), parameters=[{'image_topic': topic}]),
        Node(package='ffw_task_ui', executable='task_ui', output='screen',
             condition=UnlessCondition(yopo), parameters=[{
            'target_namespace': ParameterValue(LaunchConfiguration('target_namespace'), value_type=str),
            'request_timeout_sec': ParameterValue(LaunchConfiguration('request_timeout_sec'), value_type=float),
            'image_topic': topic,
        }]),
    ])
