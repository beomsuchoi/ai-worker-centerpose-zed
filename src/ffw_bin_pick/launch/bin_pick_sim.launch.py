"""Offline rehearsal: robot_state_publisher + fake AI Worker (no hardware, no MoveL).

Run in a terminal WITHOUT zenoh_env.sh and with its own domain, e.g.
    export ROS_DOMAIN_ID=99
then use bin_pick_initial_pose / bin_pick_bringup exactly as on the robot.

model:=real (default) uses the description captured from the robot
(config/robot_description_sg2_real.urdf: its link names and joint limits differ from this
workspace's ffw_description); model:=local builds this workspace's xacro instead.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro


def launch_setup(context):
    if (os.environ.get('RMW_IMPLEMENTATION') == 'rmw_zenoh_cpp'
            or os.environ.get('ROS_DOMAIN_ID', '0') == '67'):
        raise RuntimeError('bin_pick_sim must not run on the robot network (zenoh / domain 67): '
                           'open a fresh terminal without zenoh_env.sh and '
                           'export ROS_DOMAIN_ID=99')
    if context.launch_configurations['model'] == 'local':
        urdf = xacro.process_file(os.path.join(
            get_package_share_directory('ffw_description'), 'urdf', 'ffw_sg2_rev1_follower',
            'ffw_sg2_follower.urdf.xacro')).toxml()
    else:
        with open(os.path.join(get_package_share_directory('ffw_bin_pick'), 'config',
                               'robot_description_sg2_real.urdf')) as f:
            urdf = f.read()
    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(urdf, value_type=str)}],
             output='log'),
        Node(package='ffw_bin_pick', executable='fake_robot', output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('model', default_value='real', description='real | local'),
        OpaqueFunction(function=launch_setup),
    ])
