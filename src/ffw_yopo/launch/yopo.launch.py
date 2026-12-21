import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable, Shutdown)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import IfElseSubstitution, LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue


def on_preview_exit(event, context):
    # Ctrl+C already shuts down the parent launch and its ROS adapter.
    if context.is_shutdown:
        return []
    return [Shutdown(reason='YOPO task window closed')]


def check_preview(context):
    if (IfCondition(LaunchConfiguration('task_ui')).evaluate(context)
            and not IfCondition(LaunchConfiguration('depth_check')).evaluate(context)):
        raise ValueError('task_ui:=true requires depth_check:=true for synchronized coordinates')
    return []


def generate_launch_description():
    share = Path(get_package_share_directory('ffw_yopo'))
    zed = Path(get_package_share_directory('zed_wrapper'))
    defaults = {
        'use_camera': 'false',
        'compressed_input': 'false',
        'preview_only': 'false',
        'task_ui': 'false',
        'depth_topic': '/zed/zed_node/depth/depth_registered',
        'depth_check': 'false',
        'fast_camera': 'false',
        'image_view': 'true' if os.getenv('DISPLAY') else 'false',
        'image_topic': '/zed/zed_node/rgb/color/rect/image',
        'info_topic': '/zed/zed_node/rgb/color/rect/camera_info',
        'threshold': '0.30',
        'input_width': '640',
        'cuda_graph': 'false',
        'stabilize': 'false',
        'fp16': 'true',
    }
    args = [DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()]
    # Use the existing shared-memory profile for multi-MB ZED images.
    workspace = Path(os.environ.get('YOPO_ASSETS',
                        '/workspaces/isaac_ros-dev/isaac_ros_assets/yopo')).parents[1]
    profile = workspace / 'src/zedm_centerpose_eval/config/fastdds_shm.xml'
    if profile.is_file() and not os.environ.get('FASTRTPS_DEFAULT_PROFILES_FILE'):
        args.append(SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', str(profile)))
    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(zed / 'launch/zed_camera.launch.py')),
        condition=IfCondition(LaunchConfiguration('use_camera')),
        launch_arguments={
            'camera_model': 'zedm', 'camera_name': 'zed',
            'publish_tf': 'false', 'publish_map_tf': 'false',
            'publish_urdf': 'false', 'publish_imu_tf': 'false',
            'ros_params_override_path': IfElseSubstitution(
                LaunchConfiguration('depth_check'), if_value=IfElseSubstitution(
                    LaunchConfiguration('fast_camera'), if_value=str(share / 'config/zedm_fast.yaml'),
                    else_value=str(share / 'config/zedm_depth.yaml')),
                else_value=str(share / 'config/zedm_rgb.yaml')),
        }.items(),
    )
    # Scope the preview and the detector together so test data never reaches task topics.
    for name in ('detections', 'detections_depth', 'image_visualized',
                 'image_depth_visualized', 'image_depth_visualized/compressed',
                 'depth_status', 'bottle/detections_depth', 'box/detections_depth',
                 'can/detections_depth'):
        args.append(SetRemap(src='/yopo/' + name, dst='/yopo_test_view/' + name,
                             condition=IfCondition(LaunchConfiguration('preview_only'))))
    compressed = LaunchConfiguration('compressed_input')

    def input_topic(key, suffix):
        return [LaunchConfiguration(key), IfElseSubstitution(
            compressed, if_value=suffix, else_value='')]

    detector = Node(
        package='ffw_yopo', executable='yopo_node', name='yopo', output='screen',
        # Small 3D matrix operations suffer from a large BLAS thread pool.
        additional_env={'OPENBLAS_NUM_THREADS': '1', 'OMP_NUM_THREADS': '2',
                        'MKL_NUM_THREADS': '2'},
        parameters=[{
            'compressed_input': ParameterValue(compressed, value_type=bool),
            'depth_check': ParameterValue(LaunchConfiguration('depth_check'), value_type=bool),
            'threshold': ParameterValue(LaunchConfiguration('threshold'), value_type=float),
            'stabilize': ParameterValue(LaunchConfiguration('stabilize'), value_type=bool),
            'cuda_graph': ParameterValue(LaunchConfiguration('cuda_graph'), value_type=bool),
            'input_width': ParameterValue(LaunchConfiguration('input_width'), value_type=int),
            'fp16': ParameterValue(LaunchConfiguration('fp16'), value_type=bool),
        }],
        remappings=[('image', input_topic('image_topic', '/compressed')),
                    ('camera_info', LaunchConfiguration('info_topic')),
                    ('/zed/zed_node/depth/depth_registered',
                     input_topic('depth_topic', '/compressedDepth'))],
    )
    viewer = Node(
        package='image_view', executable='image_view', name='yopo_viewer',
        condition=IfCondition(LaunchConfiguration('image_view')),
        parameters=[{'window_name': 'YOPO | ZED Mini', 'autosize': True}],
        remappings=[('image', IfElseSubstitution(
            LaunchConfiguration('depth_check'), if_value='/yopo/image_depth_visualized',
            else_value='/yopo/image_visualized'))],
    )
    preview = Node(
        package='ffw_task_ui', executable='yopo_preview', output='screen',
        condition=IfCondition(LaunchConfiguration('task_ui')),
        on_exit=on_preview_exit,
    )
    return LaunchDescription([*args, OpaqueFunction(function=check_preview),
                              camera, detector, viewer, preview])
