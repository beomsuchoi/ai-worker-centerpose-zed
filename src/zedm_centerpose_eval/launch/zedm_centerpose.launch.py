# ZED M (노트북 직결) + Isaac ROS CenterPose 단독 평가용 launch
#
# Isaac 컨테이너 안에서 경로로 직접 실행:
#   ros2 launch /workspaces/isaac_ros-dev/src/zedm_centerpose_eval/launch/zedm_centerpose.launch.py \
#       model_name:=centerpose_bottle object_name:=bottle
#
# 파이프라인:
#   zed_node(rgb/color/rect/image, BGRA) -> ImageFormatConverter(rgb8) -> /centerpose/input/image
#   -> DnnImageEncoder(512x512) -> Triton(TensorRT plan) -> CenterPoseDecoder -> /centerpose/detections
#   -> CenterPoseVisualizer -> /centerpose/image_visualized
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            OpaqueFunction, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

# 워크스페이스 루트 = 이 파일 기준 ../../.. (ISAAC_ROS_WS 는 zed 레이어가 /opt/ros_ws 로 덮어쓸 수 있어 사용하지 않음)
WS = os.path.abspath(os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', '..'))

RESOLUTIONS = {  # ZED M 지원 해상도 (grab_resolution -> width, height)
    'HD2K': (2208, 1242),
    'HD1080': (1920, 1080),
    'HD720': (1280, 720),
    'VGA': (672, 376),
}

TENSOR_NAMES = ['bboxes', 'scores', 'kps', 'clses', 'obj_scale',
                'kps_displacement_mean', 'kps_heatmap_mean']


def _setup(context, *args, **kwargs):
    cfg = {k: LaunchConfiguration(k).perform(context) for k in (
        'camera_name', 'grab_resolution', 'grab_frame_rate', 'pub_frame_rate',
        'depth_mode', 'model_name', 'model_repository', 'object_name',
        'score_threshold', 'cuboid_scaling_factor', 'keep_aspect_ratio',
        'show_axes', 'serial_number', 'svo_path', 'use_camera',
        'input_width', 'input_height', 'depth_stabilization', 'isaac_axes',
        'depth_scale', 'calib_frames', 'image_topic', 'camera_info_topic', 'depth_topic',
        'image_transport')}

    if cfg['grab_resolution'] not in RESOLUTIONS:
        raise RuntimeError(f"grab_resolution은 {list(RESOLUTIONS)} 중 하나여야 합니다")
    width, height = RESOLUTIONS[cfg['grab_resolution']]
    # SVO 가 다른 해상도로 녹화됐거나 카메라 없이 외부 토픽을 쓸 때 수동 지정
    if int(cfg['input_width']) > 0 and int(cfg['input_height']) > 0:
        width, height = int(cfg['input_width']), int(cfg['input_height'])
    cam = cfg['camera_name']
    zed_root = f'/{cam}/zed_node'
    # 입력 토픽: 기본은 이 노트북의 ZED(wrapper 5.x 이름). 로봇 ZED 를 받을 때는 직접 지정
    #   예) 로봇(wrapper 4.x): /zed/zed_node/left/image_rect_color, /zed/zed_node/left/camera_info
    image_topic = cfg['image_topic'] or f'{zed_root}/rgb/color/rect/image'
    info_topic = cfg['camera_info_topic'] or f'{zed_root}/rgb/color/rect/camera_info'
    depth_topic = cfg['depth_topic'] or f'{zed_root}/depth/depth_registered'
    use_camera = cfg['use_camera'].lower() == 'true'
    compressed_in = cfg['image_transport'] == 'compressed'

    # Triton 은 저장소의 모든 모델을 GPU 에 올리므로, 선택한 모델 하나만 담은 임시 저장소를 만든다
    model_src = os.path.join(cfg['model_repository'], cfg['model_name'])
    if not os.path.isfile(os.path.join(model_src, '1', 'model.plan')):
        raise RuntimeError(f'{model_src}/1/model.plan 이 없습니다. '
                           'scripts/prepare_models.sh 로 먼저 엔진을 만드세요.')
    run_repo = tempfile.mkdtemp(prefix='centerpose_repo_')
    os.symlink(model_src, os.path.join(run_repo, cfg['model_name']))

    depth_on = cfg['depth_mode'] != 'NONE'
    # ZED wrapper 파라미터 override (common_stereo.yaml + zedm.yaml 위에 덮어씀)
    override = f"""/**:
    ros__parameters:
        general:
            grab_resolution: '{cfg['grab_resolution']}'
            grab_frame_rate: {int(cfg['grab_frame_rate'])}
            pub_resolution: 'NATIVE'
            pub_frame_rate: {float(cfg['pub_frame_rate'])}
        video:
            publish_rgb: true
        depth:
            depth_mode: '{cfg['depth_mode']}'
            depth_stabilization: {int(cfg['depth_stabilization'])}
            publish_depth_map: {str(depth_on).lower()}
            publish_point_cloud: {str(depth_on).lower()}
        pos_tracking:
            pos_tracking_enabled: {str(int(cfg['depth_stabilization']) > 0).lower()}
            pos_tracking_mode: 'GEN_1'
        object_detection:
            od_enabled: false
        body_tracking:
            bt_enabled: false
"""
    fd, override_path = tempfile.mkstemp(prefix='zedm_override_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        f.write(override)

    zed_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('zed_wrapper'), 'launch', 'zed_camera.launch.py')),
        launch_arguments={
            'camera_model': 'zedm',
            'camera_name': cam,
            'serial_number': cfg['serial_number'],
            'ros_params_override_path': override_path,
            'publish_tf': 'false',
            'publish_map_tf': 'false',
            # 같은 프로세스(centerpose 컨테이너)에 로드 -> 영상이 DDS 를 거치지 않음 (intra-process)
            'container_name': 'centerpose_container',
            'svo_path': cfg['svo_path'] or 'live',
        }.items(),
    )

    format_node = ComposableNode(
        name='image_format_converter',
        namespace='/centerpose',
        package='isaac_ros_image_proc',
        plugin='nvidia::isaac_ros::image_proc::ImageFormatConverterNode',
        parameters=[{
            'encoding_desired': 'rgb8',
            'image_width': width,
            'image_height': height,
        }],
        remappings=[('image_raw', '/centerpose/input/raw' if compressed_in else image_topic),
                    ('image', '/centerpose/input/image')],
        extra_arguments=[{'use_intra_process_comms': True}],
    )

    # 네트워크(로봇 -> 노트북)로 받을 때: 압축(JPEG) 영상을 같은 프로세스 안에서 raw 로 복원
    #   raw 720p BGRA 30Hz = 약 110MB/s (기가비트 랜 한계 수준), JPEG 은 수 MB/s
    decompress_node = ComposableNode(
        name='input_decompressor',
        namespace='/centerpose',
        package='image_transport',
        plugin='image_transport::Republisher',
        parameters=[{'in_transport': 'compressed', 'out_transport': 'raw'}],
        remappings=[('in/compressed', image_topic + '/compressed'),
                    ('out', '/centerpose/input/raw')],
        extra_arguments=[{'use_intra_process_comms': True}],
    )

    inference_node = ComposableNode(
        name='centerpose_inference',
        namespace='/',
        package='isaac_ros_triton',
        plugin='nvidia::isaac_ros::dnn_inference::TritonNode',
        parameters=[{
            'model_name': cfg['model_name'],
            'model_repository_paths': [run_repo],
            'max_batch_size': 0,
            'input_tensor_names': ['input_tensor'],
            'input_binding_names': ['input'],
            'output_tensor_names': TENSOR_NAMES,
            'output_binding_names': TENSOR_NAMES,
        }],
    )

    decoder_node = ComposableNode(
        name='centerpose_decoder_node',
        namespace='/',
        package='isaac_ros_centerpose',
        plugin='nvidia::isaac_ros::centerpose::CenterPoseDecoderNode',
        parameters=[{
            'output_field_size': [128, 128],
            'cuboid_scaling_factor': float(cfg['cuboid_scaling_factor']),
            'score_threshold': float(cfg['score_threshold']),
            'object_name': cfg['object_name'],
        }],
        remappings=[('camera_info', info_topic)],
    )

    visualizer_node = ComposableNode(
        name='centerpose_visualizer_node',
        namespace='/',
        package='isaac_ros_centerpose',
        plugin='nvidia::isaac_ros::centerpose::CenterPoseVisualizerNode',
        parameters=[{
            # 4.6 의 축 그리기는 버그(DrawAxes keypoints3d comma-init)가 있어 끄고
            # scripts/axes_overlay.py 에서 직접 그린다
            'show_axes': cfg['isaac_axes'].lower() == 'true',   # 비교 실험용 (기본 false)
            'bounding_box_color': 0x000000ff,
        }],
        remappings=[('image', '/centerpose/input/image'), ('camera_info', info_topic)],
    )

    # 시각화 영상을 같은 프로세스 안에서 JPEG 압축 -> /centerpose/image_visualized/compressed
    # (raw 1280x720 rgb8 = 2.7MB/frame 을 rqt 로 직접 보내면 표시가 끊김)
    vis_compress_node = ComposableNode(
        name='vis_compressor',
        namespace='/centerpose',
        package='image_transport',
        plugin='image_transport::Republisher',
        parameters=[{
            'in_transport': 'raw',
            'out_transport': 'compressed',
            '.out.compressed.jpeg_quality': 80,
        }],
        remappings=[('in', '/centerpose/image_visualized'),
                    ('out/compressed', '/centerpose/image_visualized/compressed')],
    )

    container_path = f'/{cam}/centerpose_container' if use_camera else '/centerpose_container'
    container = ComposableNodeContainer(
        # ZED launch 는 '/<camera_name>/<container_name>' 컨테이너에 노드를 로드하므로 namespace=camera_name
        name='centerpose_container',
        namespace=cam if use_camera else '',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=(
            [decompress_node] if compressed_in else []) + [
            format_node, inference_node, decoder_node, visualizer_node, vis_compress_node],
        output='screen',
    )

    encoder_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('isaac_ros_dnn_image_encoder'),
            'launch', 'dnn_image_encoder.launch.py')),
        launch_arguments={
            'input_image_width': str(width),
            'input_image_height': str(height),
            'network_image_width': '512',
            'network_image_height': '512',
            'image_mean': '[0.408, 0.447, 0.47]',
            'image_stddev': '[0.289, 0.274, 0.278]',
            'attach_to_shared_component_container': 'True',
            'component_container_name': container_path,
            'dnn_image_encoder_namespace': 'centerpose_encoder',
            'image_input_topic': '/centerpose/input/image',
            'camera_info_input_topic': info_topic,
            'tensor_output_topic': '/tensor_pub',
            'tensor_name': 'input_tensor',
            'keep_aspect_ratio': cfg['keep_aspect_ratio'],
        }.items(),
    )

    print(f'[zedm_centerpose] model={cfg["model_name"]} object={cfg["object_name"]} '
          f'res={cfg["grab_resolution"]}({width}x{height}) depth={cfg["depth_mode"]} '
          f'override={override_path}')
    actions = [container, encoder_launch]
    # depth 로 거리(스케일) 보정 -> /centerpose/detections_depth
    if cfg['depth_scale'] != 'off':
        if use_camera and cfg['depth_mode'] == 'NONE':
            print('[zedm_centerpose] depth_scale 은 depth_mode 가 NONE 이 아닐 때만 동작합니다 -> 끔')
        else:
            actions.append(ExecuteProcess(
                cmd=['python3', os.path.join(WS, 'src', 'zedm_centerpose_eval', 'scripts',
                                             'depth_scale_node.py'),
                     '--ros-args', '-p', f'camera_name:={cam}',
                     '-p', f'camera_info_topic:={info_topic}',
                     '-p', f'depth_topic:={depth_topic}',
                     '-p', f"mode:={cfg['depth_scale']}",
                     '-p', f"calib_frames:={int(cfg['calib_frames'])}"],
                output='screen',
            ))
    if cfg['show_axes'].lower() == 'true':
        actions.append(ExecuteProcess(
            cmd=['python3', os.path.join(WS, 'src', 'zedm_centerpose_eval', 'scripts',
                                         'axes_overlay.py'),
                 '--ros-args', '-p', f'camera_info_topic:={info_topic}'],
            output='screen',
        ))
    if use_camera:
        actions.insert(0, zed_launch)
    return actions


def generate_launch_description():
    args = [
        DeclareLaunchArgument('camera_name', default_value='zed'),
        DeclareLaunchArgument('serial_number', default_value='0'),
        DeclareLaunchArgument('grab_resolution', default_value='HD720',
                              description='HD2K | HD1080 | HD720 | VGA'),
        DeclareLaunchArgument('grab_frame_rate', default_value='30'),
        DeclareLaunchArgument('pub_frame_rate', default_value='30.0'),
        DeclareLaunchArgument('depth_mode', default_value='NONE',
                              description='NONE | PERFORMANCE | QUALITY | ULTRA ... '
                                          '(NEURAL* 는 AI 모듈 미설치로 사용 불가)'),
        DeclareLaunchArgument('model_name', default_value='centerpose_shoe',
                              description='centerpose_<cat> (DLA34) / centerpose_<cat>_fan'),
        DeclareLaunchArgument('model_repository',
                              default_value=f'{WS}/isaac_ros_assets/models/triton'),
        DeclareLaunchArgument('object_name', default_value='shoe'),
        DeclareLaunchArgument('score_threshold', default_value='0.3'),
        DeclareLaunchArgument('cuboid_scaling_factor', default_value='1.0'),
        DeclareLaunchArgument('keep_aspect_ratio', default_value='True',
                              description='True: letterbox (디코더의 max(w,h) affine 과 일치). '
                                          'False: 늘려서 리사이즈 -> 16:9 에서 keypoint 왜곡'),
        DeclareLaunchArgument('show_axes', default_value='True'),
        DeclareLaunchArgument('svo_path', default_value='',
                              description='ZED SVO 파일 재생 (같은 영상으로 모델/설정 비교)'),
        DeclareLaunchArgument('use_camera', default_value='true',
                              description='false: ZED 노드를 띄우지 않음 (bag 등 외부 입력)'),
        DeclareLaunchArgument('depth_stabilization', default_value='0',
                              description='0-100. >0 이면 positional tracking 필요 (GEN_1 사용)'),
        DeclareLaunchArgument('input_width', default_value='0'),
        DeclareLaunchArgument('input_height', default_value='0'),
        DeclareLaunchArgument('isaac_axes', default_value='false',
                              description='true: Isaac 4.6 시각화 노드의 (버그 있는) 축도 그림 - 비교용'),
        DeclareLaunchArgument('depth_scale', default_value='frame',
                              description='off | frame(매 프레임 depth 로 거리 보정) | '
                                          'calib(처음 N 프레임으로 k 고정)'),
        DeclareLaunchArgument('calib_frames', default_value='60'),
        DeclareLaunchArgument('image_topic', default_value='',
                              description='입력 영상 토픽 (기본: /<camera_name>/zed_node/rgb/color/rect/image)'),
        DeclareLaunchArgument('camera_info_topic', default_value=''),
        DeclareLaunchArgument('depth_topic', default_value='',
                              description='depth 보정용 (기본: /<camera_name>/zed_node/depth/depth_registered)'),
        DeclareLaunchArgument('image_transport', default_value='raw',
                              description='raw | compressed (로봇에서 네트워크로 받을 때 compressed)'),
        DeclareLaunchArgument('image_view', default_value='true'),
        DeclareLaunchArgument('view_topic', default_value='/centerpose/image_axes',
                              description='뷰어가 볼 영상 (compressed transport)'),
    ]

    # 압축(JPEG) transport 로 구독하는 뷰어. rqt_image_view 는 인자로 준 '/.../compressed' 를
    # raw Image 토픽으로 구독하려다 타입 충돌로 죽으므로 image_view 를 쓴다.
    image_view = Node(
        package='image_view', executable='image_view', name='centerpose_viewer',
        parameters=[{'image_transport': 'compressed', 'autosize': True}],
        # 축이 그려진 영상 (show_axes:=false 면 /centerpose/image_visualized 를 보면 됨)
        remappings=[('image', LaunchConfiguration('view_topic')),
                    ('output', '/centerpose/viewer_output')],
        condition=IfCondition(LaunchConfiguration('image_view')),
    )
    # 큰 메시지(depth 3.7MB 등)를 프로세스 간 공유메모리로 보내도록 FastDDS SHM 세그먼트 확대
    # (기본값이면 UDP 조각 전송 -> depth 보정 노드가 11Hz/최대 870ms 끊김, 적용 후 29Hz/끊김 0)
    shm_profile = SetEnvironmentVariable(
        'FASTRTPS_DEFAULT_PROFILES_FILE',
        os.path.join(WS, 'src', 'zedm_centerpose_eval', 'config', 'fastdds_shm.xml'))
    return LaunchDescription(
        args + [shm_profile, OpaqueFunction(function=_setup), image_view])
