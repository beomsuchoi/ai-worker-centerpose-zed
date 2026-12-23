"""Run only the local ZED driver and the isolated F2G preview."""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable, Shutdown)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import IfElseSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def check_preview(context):
    if not IfCondition(LaunchConfiguration('preview_only')).evaluate(context):
        raise ValueError('F2G is experimental and requires preview_only:=true')
    return []


def shutdown_preview(event, context):
    if context.is_shutdown:
        return []
    return [Shutdown(reason='F2G preview exited')]


def generate_launch_description():
    package = Path(get_package_share_directory('ffw_f2g'))
    yopo = Path(get_package_share_directory('ffw_yopo'))
    assets = Path(os.environ.get(
        'F2G_ASSETS', '/workspaces/isaac_ros-dev/isaac_ros_assets/f2g')).resolve()
    defaults = {
        'use_camera': 'true',
        'preview_only': 'true',
        'image_topic': '/zed/zed_node/rgb/color/rect/image',
        'depth_topic': '/zed/zed_node/depth/depth_registered',
        'info_topic': '/zed/zed_node/rgb/color/rect/camera_info',
        'weights': str(assets / 'yolo11n-seg.pt'),
        'threshold': '0.45',
        'batch': 'true',
        'fp16': 'true',
        'crop_size': '336',
        'fast_camera': 'true',
        'labels': '',
        'image_view': 'true' if os.getenv('DISPLAY') else 'false',
    }
    args = [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
    if not os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE'):
        profile = assets.parent.parent / 'src/zedm_centerpose_eval/config/fastdds_shm.xml'
        if profile.is_file():
            args.append(SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', str(profile)))
    zed = Path(get_package_share_directory('zed_wrapper'))
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(zed / 'launch/zed_camera.launch.py')),
        condition=IfCondition(LaunchConfiguration('use_camera')),
        launch_arguments={
            'camera_model': 'zedm', 'camera_name': 'zed', 'publish_tf': 'false',
            'publish_map_tf': 'false', 'publish_urdf': 'false', 'publish_imu_tf': 'false',
            'ros_params_override_path': IfElseSubstitution(
                LaunchConfiguration('fast_camera'),
                if_value=str(package / 'config/zedm_f2g.yaml'),
                else_value=str(yopo / 'config/zedm_depth.yaml'))
        }.items())
    types = {'batch': bool, 'fp16': bool, 'threshold': float, 'weights': str,
             'crop_size': int, 'labels': str}
    preview = Node(
        package='ffw_f2g', executable='f2g_node', output='screen', on_exit=shutdown_preview,
        parameters=[{key: ParameterValue(LaunchConfiguration(key), value_type=kind)
                     for key, kind in types.items()}],
        remappings=[(key, LaunchConfiguration(key + '_topic')) for key in ('image', 'depth', 'info')],
        additional_env={'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '2'})
    viewer = Node(
        package='image_view', executable='image_view', name='f2g_viewer',
        condition=IfCondition(LaunchConfiguration('image_view')),
        parameters=[{'window_name': 'ZED Mini | F2G-Pose 6DoF', 'autosize': True}],
        remappings=[('image', '/f2g_preview/poses')], on_exit=shutdown_preview)
    return LaunchDescription([*args, OpaqueFunction(function=check_preview), camera, preview, viewer])
