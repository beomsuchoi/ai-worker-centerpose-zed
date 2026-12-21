from os.path import join
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as Arg
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def include(pkg, file, condition, **params):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(join(share(pkg), 'launch', file)),
        condition=IfCondition(Arg(condition)), launch_arguments=params.items())


def generate_launch_description():
    defaults = dict(pick_x_offset='0.06', place_left_xy='[0.40,0.38]', place_right_xy='[0.40,-0.38]',
                    place_z_offset='0.0', lift_distance='0.24', start_ui='true', start_moveit='true', start_rviz='true',
                    execute_motion='false', coordinate_preview='false', max_lift_drop='0.13', arm_mode='auto',
                    scene_file=join(share('ffw_topdown_init'), 'config', 'scene.yaml'),
                    detections_topic='/centerpose/detections_depth', camera_frame='')
    args = [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
    params = {k: ParameterValue(Arg(k), value_type=str) for k in
              ('arm_mode', 'scene_file', 'detections_topic', 'camera_frame',
               'place_left_xy', 'place_right_xy')}
    params['coordinate_preview'] = ParameterValue(Arg('coordinate_preview'), value_type=bool)
    params['execute_motion'] = ParameterValue(Arg('execute_motion'), value_type=bool)
    params['pick_x_offset'] = ParameterValue(Arg('pick_x_offset'), value_type=float)
    params['place_z_offset'] = ParameterValue(Arg('place_z_offset'), value_type=float)
    params['lift_distance'] = ParameterValue(Arg('lift_distance'), value_type=float)
    params['max_lift_drop'] = ParameterValue(Arg('max_lift_drop'), value_type=float)
    return LaunchDescription(args + [
        include('ffw_bin_pick', 'bin_pick_moveit.launch.py', 'start_moveit',
                start_rviz=Arg('start_rviz')),
        Node(package='ffw_topdown_pick', executable='pick_server', output='screen',
             parameters=[params]),
        include('ffw_task_ui', 'task_ui.launch.py', 'start_ui',
                target_namespace='/topdown_pick'),
    ])
