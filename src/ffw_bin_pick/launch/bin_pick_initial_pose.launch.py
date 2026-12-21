"""Bin picking start pose: fold the left arm, then the right arm, then lift (mid) + head (down).

THE ROBOT MOVES. Run it while the MoveL controller and MoveIt execution are idle.
The arms are folded first so the lift never moves with an arm stretched out. Each step waits
for the command topic to be connected and for the joints to arrive before the next one.
Values: config/bin_pick_initial_positions.yaml.
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='ffw_bin_pick', executable='initial_pose', output='screen'),
    ])
