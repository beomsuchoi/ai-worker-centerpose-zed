"""move_group (+ RViz) for bin picking, using ffw_moveit_config.

The robot model comes from the robot's /robot_description topic (bringup must be running).
use_octomap:=true adds the obstacle cloud from bin_pick_node to the planning scene
(needs ros-jazzy-moveit-ros-perception).
"""
import os
from pathlib import Path
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


CAMERA_ALIASES = {
    'camera_l_link': ['camera_left_link'],
    'camera_l_base_link': ['camera_left_bottom_screw_frame', 'camera_l_bottom_screw_frame'],
    'camera_r_link': ['camera_right_link'],
    'camera_r_base_link': ['camera_right_bottom_screw_frame', 'camera_r_bottom_screw_frame'],
    'zedm_camera_center': ['zed_camera_center'],
    'camera_head_link': ['zed_camera_link', 'zedm_camera_link'],
}
EXTRA_PAIRS = [  # rigidly connected camera links (Adjacent)
    (f'camera_{side}_bottom_screw_frame', f'camera_{side}_link')
    for side in ('left', 'right', 'l', 'r')
] + [('arm_l_link7', 'camera_left_bottom_screw_frame'),
     ('arm_r_link7', 'camera_right_bottom_screw_frame'),
     ('arm_l_link7', 'camera_l_bottom_screw_frame'),
     ('arm_r_link7', 'camera_r_bottom_screw_frame'),
     ('zed_camera_link', 'zed_camera_center'), ('zedm_camera_link', 'zedm_camera_center')]


def with_camera_aliases(srdf):
    pattern = re.compile(
        r'<disable_collisions link1="([^"]+)" link2="([^"]+)" reason="([^"]+)"\s*/>')
    existing = {frozenset(m.group(1, 2)) for m in pattern.finditer(srdf)}
    added = []

    def add(a, b, reason):
        key = frozenset((a, b))
        if a != b and key not in existing:
            existing.add(key)
            added.append(f'  <disable_collisions link1="{a}" link2="{b}" reason="{reason}"/>')

    for m in pattern.finditer(srdf):
        a, b, reason = m.groups()
        for a2 in [a] + CAMERA_ALIASES.get(a, []):
            for b2 in [b] + CAMERA_ALIASES.get(b, []):
                if (a2, b2) != (a, b):
                    add(a2, b2, reason)
    for a, b in EXTRA_PAIRS:
        add(a, b, 'Adjacent')
    return srdf.replace('</robot>', '\n'.join(added) + '\n</robot>')


def launch_setup(context):
    use_octomap = context.launch_configurations['use_octomap'].lower() == 'true'
    start_rviz = context.launch_configurations['start_rviz'].lower() == 'true'

    builder = (
        MoveItConfigsBuilder(robot_name='ffw', package_name='ffw_moveit_config')
        .robot_description_semantic(Path('config') / 'ffw.srdf')
    )
    extra = {}
    if use_octomap:
        builder = builder.sensors_3d(os.path.join(
            get_package_share_directory('ffw_bin_pick'), 'config', 'sensors_3d.yaml'))
        extra = {'octomap_frame': 'base_link', 'octomap_resolution': 0.02, 'max_range': 2.0}
    moveit_config = builder.to_moveit_configs()
    # ffw_moveit_config's SRDF names the camera links of an older description (camera_l_link,
    # camera_l_base_link, zedm_camera_center, camera_head_link). The robot's current description
    # uses camera_left_link / camera_left_bottom_screw_frame / zed_camera_*; without these pairs
    # the wrist camera always "collides" with arm_<l|r>_link7 and every IK / plan fails.
    semantic = moveit_config.robot_description_semantic
    semantic['robot_description_semantic'] = with_camera_aliases(
        semantic['robot_description_semantic'])
    # ffw_moveit_config gives KDL 5 ms per IK call, too short for the low top-down poses here
    # (Pilz LIN needs an IK solution for its goal): allow 50 ms.
    kinematics = moveit_config.robot_description_kinematics['robot_description_kinematics']
    for group in ('arm_l', 'arm_r'):
        kinematics[group]['kinematics_solver_timeout'] = 0.05

    # A real arm ends a trajectory a little off its last point; allow that much at the start
    # of the next one (default 0.01 rad) so chained segments are not rejected.
    execution = {'trajectory_execution.allowed_start_tolerance': 0.03}
    nodes = [Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[moveit_config.to_dict(), extra, execution,
                    {'publish_robot_description_semantic': True}],
    )]
    if start_rviz:
        nodes.append(Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2_bin_pick',
            output='log',
            arguments=['-d', os.path.join(get_package_share_directory('ffw_moveit_config'),
                                          'config', 'moveit.rviz')],
            parameters=[moveit_config.robot_description_semantic,
                        moveit_config.robot_description_kinematics,
                        moveit_config.planning_pipelines,
                        moveit_config.joint_limits],
        ))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_octomap', default_value='false'),
        DeclareLaunchArgument('start_rviz', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])
