# zedm_centerpose_eval

ZED M을 노트북에 USB로 바로 연결해서 Isaac ROS CenterPose(사전학습 모델)의 위치 추정 정확도를
단독으로 확인하는 환경입니다. 로봇이나 Zenoh 없이 Isaac 컨테이너 하나 안에서 모두 실행됩니다.
`COLCON_IGNORE`가 있어서 호스트 colcon 빌드에는 포함되지 않고, launch 파일은 경로로 직접 실행합니다.

## 구성

| 항목 | 위치 |
|---|---|
| 이미지 레이어 | `.isaac-ros-cli/config.yaml`: `centerpose`, `zed`(ZED SDK 5.2 + zed-ros2-wrapper v5.2.0), `zed_centerpose`(isaac_ros_zed, rviz2 등) |
| 추가 레이어 Dockerfile | `docker/Dockerfile.zed_centerpose` |
| ZED 레이어 수정본 | `docker/Dockerfile.zed`: `tools/gen_dockerfile_zed.sh`가 설치된 isaac-ros-cli 원본을 복사하고 NITROS 연동만 끔(저장소에는 넣지 않음). Isaac ROS 4.6의 `isaac_ros_nitros`에 `nitros_type_view.hpp`가 없어서 zed_components 빌드가 실패하기 때문 |
| ZED 캘리브레이션 저장 | `${ISAAC_ROS_WS}/zed_settings` → 컨테이너 `/usr/local/zed/settings` (`scripts/.isaac_ros_dev-dockerargs`) |
| ONNX 원본 (NGC) | `isaac_ros_assets/models/onnx_download/` (8종 × DLA34 / FAN_small) |
| Triton 모델 저장소 | `isaac_ros_assets/models/triton/centerpose_<cat>[_fan]` |

사전학습 카테고리: `bike book bottle camera cereal_box chair laptop shoe`
(NGC에 cup 모델은 없습니다.)

- `centerpose_<cat>`: DLA34 백본 (Isaac ROS 기본값, 빠름)
- `centerpose_<cat>_fan`: FAN-small 백본 (정확도가 더 높고 느림)

## 0. 호스트 1회 설정 (sudo 필요)

```bash
~/ai-worker_ws/src/zedm_centerpose_eval/host/setup_host.sh   # ZED udev 규칙 (USB/IMU 권한)
```

## 1. 컨테이너 진입

```bash
isaac-ros activate          # 이미 실행 중이면 같은 컨테이너에 attach
```

## 2. ZED M 동작 확인

- 영상 장치가 `lsusb`에 `2b03:f682 ZED-M camera`로 보여야 합니다(USB 3.0, 5000M).
  `f681 HID`만 보이면 **카메라 쪽 USB-C 커넥터를 뒤집어서** 다시 꽂으세요.
- 캘리브레이션: 처음 열 때 ZED SDK가 시리얼 번호로 `zed_settings/SN<시리얼>.conf`를 자동으로 받습니다(인터넷 필요).
  수동으로 받으려면 `curl -L -o zed_settings/SN<시리얼>.conf "https://calib.stereolabs.com/?SN=<시리얼>"`로 받습니다.
- `isaac_setup.sh`는 로봇 Zenoh 설정을 source하므로, 노트북 단독 테스트에서는 실행하지 마세요.

```bash
lsusb | grep 2b03                     # STEREOLABS 장치 확인 (USB 3.0 포트에 연결)
/usr/local/zed/tools/ZED_Explorer     # 영상 확인 (GUI)
```

## 3. TensorRT 엔진 생성 (최초 1회, 모델당 수 분)

```bash
src/zedm_centerpose_eval/scripts/prepare_models.sh               # 전체
src/zedm_centerpose_eval/scripts/prepare_models.sh bottle shoe   # 일부
PRECISION=fp16 src/zedm_centerpose_eval/scripts/prepare_models.sh bottle  # FP16 비교용
```

## 4. 실행

간단 실행: `scripts/run_model.sh <카테고리> <물체높이_m> [dla|fan] [추가 인자]`
(depth ULTRA를 켜고 모델 이름, object_name, cuboid_scaling_factor를 자동으로 맞춤)

```bash
src/zedm_centerpose_eval/scripts/run_model.sh shoe 0.11          # 신발, DLA34
src/zedm_centerpose_eval/scripts/run_model.sh bottle 0.21 fan    # 물병, FAN-small
```

직접 실행:

```bash
ros2 launch src/zedm_centerpose_eval/launch/zedm_centerpose.launch.py \
    model_name:=centerpose_bottle object_name:=bottle
```

주요 인자:

| 인자 | 기본값 | 설명 |
|---|---|---|
| `model_name` | `centerpose_shoe` | Triton 모델 이름 |
| `object_name` | `shoe` | 검출 결과 class 이름 |
| `grab_resolution` | `HD720` | `HD2K / HD1080 / HD720 / VGA` |
| `pub_frame_rate` | `30.0` | |
| `depth_mode` | `NONE` | depth 비교용: `ULTRA` / `QUALITY` / `PERFORMANCE`. ZED SDK AI 모듈 없이 설치해서 `NEURAL*`은 쓸 수 없음 |
| `score_threshold` | `0.3` | |
| `depth_stabilization` | `0` | depth 시간 안정화(0-100). 0보다 크면 positional tracking(GEN_1)이 함께 켜짐. 기본 GEN_3는 이 환경에서 시작에 실패함 |
| `cuboid_scaling_factor` | `1.0` | **절대 위치에 가장 큰 영향을 주는 값.** 아래 설명 참고 |
| `svo_path` | (없음) | ZED SVO 파일 재생. 같은 영상으로 모델과 설정을 비교할 때 |
| `use_camera` / `input_width` / `input_height` | `true` / 0 / 0 | 카메라 없이 외부 토픽(bag 등)을 입력할 때 |
| `keep_aspect_ratio` | `True` | 512x512로 리사이즈할 때 종횡비 유지(letterbox). 디코더가 `max(w,h)` 정사각형 affine을 가정하므로 True가 기하학적으로 맞음. False(Isaac 예제 fragment 설정)는 16:9 영상에서 keypoint가 왜곡됨 → 비교 실험용 |
| `image_view` | `true` | `image_view` 창으로 압축(JPEG 품질 80) 시각화 영상 표시 (`view_topic`, 기본 `/centerpose/image_axes`) |
| `show_axes` | `True` | 물체 좌표축 표시 (X 빨강 / Y 초록 / Z 파랑, 길이 = 물체 높이의 절반) |

토픽: `/centerpose/detections`(Detection3DArray, `zed_left_camera_frame_optical` 기준),
`/centerpose/image_visualized`, `/zed/zed_node/rgb/color/rect/image`.

### cuboid_scaling_factor (스케일 문제)

CenterPose는 단안 모델이라 `obj_scale`을 **상대 크기**(높이 y ≈ 1로 정규화)로 출력합니다.
디코더는 `obj_scale × cuboid_scaling_factor`로 3D 박스를 만들고 PnP를 풀기 때문에,
**출력되는 위치와 거리는 이 값에 정비례**합니다.
기본값 1.0은 "물체 높이가 1m"라는 가정이라서, quickstart의 신발이 15m 거리로 나옵니다.
실제 물체 높이(m)를 넣어야 하고(예: 신발 0.10, 500ml 물병 0.20), ZED depth로 보정할 수 있습니다(5절).

## 5. 정확도 확인

다른 터미널에서 `isaac-ros activate` 후:

```bash
python3 src/zedm_centerpose_eval/scripts/centerpose_stats.py --window 30
# 실측 위치(카메라 광학 좌표계 x右 y下 z前, m)를 알면:
python3 src/zedm_centerpose_eval/scripts/centerpose_stats.py --gt 0.0,0.05,0.60 --csv /tmp/bottle.csv
```

출력: 위치 평균, 표준편차(지터, mm), 거리, 크기, score.
depth를 켜고 실행하면(`depth_mode:=ULTRA`) 검출 중심 위치의 ZED depth와 CenterPose z의 차이,
그리고 depth 기준으로 추천하는 `cuboid_scaling_factor`도 출력합니다(`--scale`에 현재 값을 넣으세요).

```bash
ros2 launch src/zedm_centerpose_eval/launch/zedm_centerpose.launch.py \
    model_name:=centerpose_bottle_fan object_name:=bottle depth_mode:=ULTRA cuboid_scaling_factor:=0.2
python3 src/zedm_centerpose_eval/scripts/centerpose_stats.py --scale 0.2
```

## 5-1. depth로 거리 보정 (`/centerpose/detections_depth`)

`scripts/depth_scale_node.py`: **회전은 CenterPose, 거리(스케일)는 ZED depth**에서 가져옵니다.
`depth_mode`가 NONE이 아니면 자동으로 실행됩니다(`depth_scale:=frame`이 기본값).

- 원리: CenterPose pose로 3D 박스를 depth 이미지에 렌더링해 픽셀마다 예측 표면 거리 `d_pred`를 구합니다.
  같은 픽셀의 ZED 측정값 `d_zed`와의 비율의 중앙값을 k로 씁니다(`k = median(d_zed / d_pred)`).
  결과는 `위치·크기 × k`, 회전은 그대로입니다.
  - 박스를 k배 하면 표면의 각 점이 시선 방향으로 정확히 k배 멀어지므로 픽셀마다 비율이 k가 됩니다.
  - 표면끼리 비교하므로, 중심 한 점 방식에서 생기는 표면과 중심의 편향(합성 테스트에서 -9.8%)이 없습니다.
  - 비율이 중앙값에서 ±10% 넘게 벗어나는 픽셀(가림, 배경)은 버립니다.
- `cuboid_scaling_factor`(높이 입력)와 상관없이 같은 미터 단위 결과가 나옵니다.
  출력 크기 `size × k`가 물체의 실제 크기 추정값이므로 줄자로 잰 값과 비교해 검증할 수 있습니다.

| 인자 | 기본값 | 설명 |
|---|---|---|
| `depth_scale` | `frame` | `off` / `frame`(매 프레임 k 추정) / `calib`(처음 `calib_frames`개 유효 프레임의 중앙값으로 k 고정, 물체 크기를 자동으로 재는 셈) |
| `calib_frames` | `60` | calib 모드 프레임 수. 다시 측정: `ros2 service call /depth_scale/recalibrate std_srvs/srv/Trigger` |

```bash
src/zedm_centerpose_eval/scripts/run_model.sh shoe 0.11                       # frame 모드 (기본)
src/zedm_centerpose_eval/scripts/run_model.sh shoe 0.11 depth_scale:=calib    # calib 모드
python3 src/zedm_centerpose_eval/scripts/centerpose_stats.py --detections /centerpose/detections_depth --gt x,y,z
```
로그 `[depth_scale]`: k 중앙값과 흔들림, 사용 중인 k, 보정 거리, 보정 크기(cm), 유효 픽셀 수, inlier 비율

합성 데이터 테스트: `python3 src/zedm_centerpose_eval/test/test_depth_scale.py`

## 6. 카메라 없이 파이프라인 확인 (quickstart bag)

```bash
ros2 launch src/zedm_centerpose_eval/launch/zedm_centerpose.launch.py \
    use_camera:=false input_width:=600 input_height:=800
ros2 bag play isaac_ros_assets/isaac_ros_centerpose/quickstart.bag --loop \
    --remap image_rect:=/zed/zed_node/rgb/color/rect/image camera_info_rect:=/zed/zed_node/rgb/color/rect/camera_info
```

## 참고

- **좌표축은 Isaac 시각화 노드가 아니라 `scripts/axes_overlay.py`가 그립니다.**
  Isaac ROS 4.6 `CenterPoseVisualizer`의 축 그리기에 버그가 있습니다
  (`keypoints3d << points_3d_cam_mean, points_3d_cam;`에서 3x1과 8x3을 comma-init해 행과 열이 섞임. 5.0에서 수정).
  이 버그 때문에 축이 신발과 상관없는 곳에서 튀거나 아예 안 보입니다.
  박스와 `/centerpose/detections`의 pose는 영향을 받지 않습니다.
  4.6의 축은 물체 크기와 상관없이 0.5m로 고정되어 있었다는 점도 참고하세요.

- ZED 노드와 CenterPose 노드는 같은 프로세스(`/zed/centerpose_container`)에서 돕니다.
  처음에는 프로세스가 분리되어 있어서, 3.7MB BGRA 영상이 DDS로 전송되는 과정에서 약 350ms 끊김이
  20초에 6~29회 생겼습니다. 같은 프로세스로 합친 뒤에는 0회입니다(최대 간격 85ms).
- 끊김 분석: `python3 src/zedm_centerpose_eval/scripts/gap_stats.py 20 /centerpose/detections /centerpose/image_visualized/compressed`

- rqt로 직접 볼 때: `ros2 run rqt_image_view rqt_image_view`를 실행한 뒤 토픽은 `/centerpose/image_visualized`,
  transport는 드롭다운에서 `compressed`를 고르세요.
  인자로 `/centerpose/image_visualized/compressed`를 주면 raw Image로 구독하려다 타입 충돌로 종료됩니다.

- 시각화는 같은 컨테이너 안에서 JPEG로 압축해 `/centerpose/image_visualized/compressed`로 보냅니다.
  raw 1280x720(2.7MB/프레임)을 rqt로 직접 보내면 표시가 끊기기 때문입니다. 압축하면 약 68KB/프레임입니다.
- 토픽 주기 확인: `python3 src/zedm_centerpose_eval/scripts/topic_rates.py 10`
  (`ros2 topic hz`는 큰 영상에서 Python 역직렬화가 느려서 실제보다 낮게 나옵니다)

- launch는 실행할 때마다 선택한 모델 하나만 담은 임시 Triton 저장소를 만듭니다.
  Triton은 저장소의 모든 모델을 GPU에 올리기 때문입니다.

## 7. 로봇(AI Worker) ZED로 실행

로봇 ZED 영상을 Zenoh로 받아 노트북에서 CenterPose를 실행합니다. 노트북 ZED는 쓰지 않습니다.
로봇 bringup이 떠 있고 `zenoh_env.sh`의 로봇 주소(`tcp/192.168.6.2:7447`)와 도메인(67)이 맞아야 합니다.

```bash
isaac-ros activate
cd /workspaces/isaac_ros-dev
src/zedm_centerpose_eval/scripts/run_robot.sh bottle 0.21       # 물병, 높이 0.21m
```

- 입력: `/zed/zed_node/left/image_rect_color`(raw), `/zed/zed_node/left/camera_info`, `/zed/zed_node/depth/depth_registered`
- 해상도는 로봇 camera_info에서 자동으로 읽습니다(2026-11-10 기준 672x376 VGA).
- 확인 결과(2026-11-10): raw 영상, depth, 검출 결과, 시각화 모두 30Hz이고 100ms 넘는 끊김은 0회였습니다.
- 대역폭이 부족하면 끝에 `image_transport:=compressed`를 붙이세요. 로봇의 JPEG 영상을 같은 컨테이너 안에서 풀어서 씁니다.
- 출력 토픽(`/centerpose/detections` 등)은 노트북 단독 실행 때와 같고, frame은 로봇의 `zed_left_camera_optical_frame`입니다.
