"""Bin picking node (CenterPose detections -> top-down grasps -> MoveIt)."""
from ffw_centerpose.pick_place_base import load_camera_topics
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    camera = load_camera_topics()
    args = [
        DeclareLaunchArgument('pose_backend', default_value='centerpose',
                              description='centerpose | yopo (/yopo/detections_depth, '
                                          'all classes in one node)'),
        DeclareLaunchArgument('object_type', default_value='',
                              description='box | bottle (CenterPose: must match the model) | '
                                          'auto (YOPO: each object by its class). '
                                          'Empty = box for centerpose, auto for yopo'),
        DeclareLaunchArgument('execute_motion', default_value='false',
                              description='false: ~/plan only shows plans in RViz'),
        DeclareLaunchArgument('arm_mode', default_value='auto', description='auto | left | right'),
        DeclareLaunchArgument('detections_topic', default_value='',
                              description='empty = auto from pose_backend/position_source'),
        DeclareLaunchArgument('camera_info_topic', default_value=camera['camera_info']),
        DeclareLaunchArgument('depth_topic', default_value=camera['depth']),
        DeclareLaunchArgument('max_grasp_x', default_value='0.7'),
        DeclareLaunchArgument('velocity_scaling', default_value='0.2'),
        DeclareLaunchArgument('lin_velocity_scaling', default_value='0.1'),
        DeclareLaunchArgument('obstacle_cloud_input', default_value='',
                              description='e.g. /centerpose/cloud_cropped (for use_octomap)'),
        DeclareLaunchArgument('calibration_file', default_value='',
                              description='empty = config/bin_pick_calibration.yaml'),
    ]
    names = ['pose_backend', 'object_type', 'execute_motion', 'arm_mode', 'detections_topic',
             'camera_info_topic', 'depth_topic', 'max_grasp_x', 'velocity_scaling',
             'lin_velocity_scaling', 'obstacle_cloud_input', 'calibration_file']
    node = Node(
        package='ffw_bin_pick',
        executable='bin_pick_node',
        name='bin_pick',
        output='screen',
        parameters=[{name: LaunchConfiguration(name) for name in names}],
    )
    return LaunchDescription(args + [node])
