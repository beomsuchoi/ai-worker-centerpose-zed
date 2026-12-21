"""Offline demo in RViz: fake AI Worker -> initial pose -> pick & place a virtual object.

    # fresh terminal WITHOUT zenoh_env.sh
    source /opt/ros/jazzy/setup.bash && source ~/ai-worker_ws/install/setup.bash
    export ROS_DOMAIN_ID=99
    ros2 launch ffw_bin_pick bin_pick_demo.launch.py              # left arm
    ros2 launch ffw_bin_pick bin_pick_demo.launch.py arm_mode:=right

Everything runs on the fake robot (refuses to start on zenoh / domain 67).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def generate_launch_description():
    share = get_package_share_directory('ffw_bin_pick')

    def include(name, **arguments):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', name)),
            launch_arguments=arguments.items())

    with open(os.path.join(share, 'config', 'bin_pick_initial_positions.yaml')) as f:
        lift = yaml.safe_load(f)['lift_joint_trajectory_executor']['ros__parameters']
    lift_target = float(lift[lift['step_names'][0]][0])

    return LaunchDescription([
        DeclareLaunchArgument('arm_mode', default_value='auto',
                              description='auto (center object -> left) | left | right'),
        DeclareLaunchArgument('object_type', default_value='box'),
        DeclareLaunchArgument('runs', default_value='1'),
        DeclareLaunchArgument('start_rviz', default_value='true'),
        DeclareLaunchArgument('calibration_file', default_value='',
                              description='empty = config/bin_pick_calibration.yaml'),
        include('bin_pick_sim.launch.py'),
        include('bin_pick_moveit.launch.py', start_rviz=LaunchConfiguration('start_rviz'),
                use_octomap='false'),
        include('bin_pick.launch.py', execute_motion='true',
                arm_mode=LaunchConfiguration('arm_mode'),
                object_type=LaunchConfiguration('object_type'),
                calibration_file=LaunchConfiguration('calibration_file')),
        # Give RViz / move_group a moment so the start pose is visible, then the initial pose.
        TimerAction(period=8.0, actions=[include('bin_pick_initial_pose.launch.py')]),
        Node(package='ffw_bin_pick', executable='demo_runner', output='screen',
             parameters=[{'lift_target': lift_target, 'runs': LaunchConfiguration('runs')}]),
    ])
