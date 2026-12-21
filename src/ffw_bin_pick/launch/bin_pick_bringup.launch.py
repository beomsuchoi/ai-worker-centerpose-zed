"""move_group (+ RViz) and the bin picking node in one launch."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory('ffw_bin_pick')
    args = [
        DeclareLaunchArgument('pose_backend', default_value='centerpose',
                              description='centerpose | yopo'),
        DeclareLaunchArgument('object_type', default_value='',
                              description='box | bottle | auto (yopo); empty = box / auto'),
        DeclareLaunchArgument('execute_motion', default_value='false'),
        DeclareLaunchArgument('arm_mode', default_value='auto'),
        DeclareLaunchArgument('use_octomap', default_value='false'),
        DeclareLaunchArgument('obstacle_cloud_input', default_value=''),
        DeclareLaunchArgument('start_rviz', default_value='true'),
    ]
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'bin_pick_moveit.launch.py')),
        launch_arguments={'use_octomap': LaunchConfiguration('use_octomap'),
                          'start_rviz': LaunchConfiguration('start_rviz')}.items(),
    )
    node = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'bin_pick.launch.py')),
        launch_arguments={name: LaunchConfiguration(name) for name in (
            'pose_backend', 'object_type', 'execute_motion', 'arm_mode',
            'obstacle_cloud_input')}.items(),
    )
    return LaunchDescription(args + [moveit, node])
