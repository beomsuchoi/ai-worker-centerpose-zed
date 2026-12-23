# ffw_yopo · ZED Mini 실시간 다중 물체 자세 추정

YOLO 세그멘테이션과 깊이를 함께 쓰는 백엔드는 [F2G-Pose 실험](../ffw_f2g/README.md)과 [실행 명령](../../README.md#f2g-pose-미리보기)을 참고한다. 아래 최초 설치 절차는 YOPO용이다.

ROBOTIS AI Worker 워크스페이스의 Isaac ROS 컨테이너에서 실행한다. HouseCat6D Swin-L로 정류 RGB 한 장에서 물병, 박스, 캔의 자세와 크기를 예측한다. ZED 깊이는 선택적 후처리에만 쓴다. 추가 학습, rosbag, YOLO, SAM, CAD, 마커가 필요 없다. 로봇 제어, TF 발행, Task Planner 연결은 하지 않는다.

## 최초 설치

이미 설치한 워크스페이스라면 [실행](#실행)으로 이동한다. 아래 절차는 Ubuntu 24.04 x86_64와 Isaac ROS 4.6 기반이며, 설치 스크립트는 Python 3.12용 MMCV 패키지를 사용한다.

- 최초 설치에는 인터넷 연결이 필요하다. Git에는 YOPO 원본, 가중치, 가상환경, 빌드 결과가 포함되지 않는다.
- 시험 노트북의 `isaac_ros_assets/yopo/` 사용량은 약 **6.6 GiB**였다. 이 수치에는 가중치(약 892 MB)와 가상환경이 포함된다. Docker 이미지와 설치 중 임시 파일에는 추가 공간이 필요하다.

### 1. Ubuntu 호스트에서 워크스페이스 준비

**새 PC**에서는 [호스트 사전 준비](../../README.md#사전-준비-한-번)에 따라 NVIDIA 드라이버, Docker, NVIDIA Container Toolkit을 준비한다. 다음 명령은 YOPO만 사용할 때 CenterPose 모델 다운로드와 TensorRT 엔진 생성을 생략한다. CenterPose도 사용할 경우 마지막 줄을 `./setup.sh`로 바꾼다.

```bash
git clone --branch feature/yopo-multi-object \
  https://github.com/beomsuchoi/ai-worker-centerpose-zed.git ~/ai-worker_ws
cd ~/ai-worker_ws
SKIP_MODELS=1 SKIP_ENGINES=1 ./setup.sh
```

`setup.sh`가 끝나면 새 터미널을 열어 `ISAAC_ROS_WS` 설정을 적용하고 2단계로 이동한다.

**기존 CenterPose 환경**에서는 저장소를 다시 복제할 필요가 없다. 로컬 변경 사항을 확인한 후 기존 저장소에서 다음 명령을 실행한다.

```bash
cd ~/ai-worker_ws
git fetch origin
git switch feature/yopo-multi-object
git pull --ff-only origin feature/yopo-multi-object
```

### 2. 호스트에서 Isaac ROS 컨테이너 진입

```bash
cd ~/ai-worker_ws
isaac-ros activate
```

### 3. 컨테이너 안에서 설치 및 빌드

```bash
cd /workspaces/isaac_ros-dev
sudo apt-get update
sudo apt-get install -y python3-venv python3-tk python3-pil python3-pil.imagetk
./src/ffw_yopo/scripts/install.sh
```

`python3-venv`는 추론용 가상환경에, Tkinter와 Pillow는 작업 화면에 사용한다. [설치 스크립트](scripts/install.sh)는 YOPO 소스와 가중치를 내려받고 [Python 의존성](requirements.txt)을 설치한다. PyTorch가 GPU를 인식하면 GPU 이름을 출력하고 `ffw_yopo`와 `ffw_task_ui`를 빌드한다. 두 패키지의 빌드가 완료되면 같은 컨테이너에서 바로 실행할 수 있다.

## 실행

### AI Worker bringup 영상 사용 (기본)

로봇에서 AI Worker bringup과 Zenoh를 먼저 실행한다. YOPO는 [Zenoh 설정](../../zenoh_env.sh)을 불러와 로봇이 발행하는 [ZED 토픽](#입출력과-화면-표시)을 구독한다. **로컬 ZED 드라이버는 시작하지 않는다.** 로봇 영상이 들어오지 않아도 로컬 카메라로 자동 전환하지 않는다.

노트북 **호스트**에서 컨테이너에 들어간다. 이미 컨테이너 안에 있다면 이 단계는 건너뛴다.

```bash
cd ~/ai-worker_ws
isaac-ros activate
```

**컨테이너 안에서** YOPO와 작업 화면을 시작한다. `camera_source:=robot`을 지정해도 동일하다. `DISPLAY=:0`은 시험 노트북의 화면이다.

```bash
cd /workspaces/isaac_ros-dev
DISPLAY=:0 ./scripts/run_pose.sh pose_backend:=yopo
```

### AI Worker 압축 영상으로 분리 시험

기존 작업 노드가 `/yopo/detections_depth`를 구독 중일 수 있다. 작업용 토픽과 분리해서 시험할 때는 아래 명령을 사용한다. 같은 출력 경로에는 하나의 YOPO만 실행한다.

```bash
cd /workspaces/isaac_ros-dev
DISPLAY=:0 ./scripts/run_pose.sh pose_backend:=yopo compressed_input:=true preview_only:=true
```

- `compressed_input:=true`는 RGB 기본 토픽 뒤에 `/compressed`, 등록 깊이 기본 토픽 뒤에 `/compressedDepth`를 붙인다. JPEG와 PNG compressedDepth(32FC1 역깊이 또는 16UC1 mm)를 사용한다. 원래 촬영 시각과 광학 프레임으로 두 입력을 대조한다.
- `preview_only:=true`는 검출과 화면 출력 전체를 `/yopo_test_view/` 아래로 옮긴다. 예를 들어 보정 결과는 `/yopo_test_view/detections_depth`, 시각화는 `/yopo_test_view/image_depth_visualized/compressed`, 실패 사유와 ID는 `/yopo_test_view/depth_status`다. 아래 표의 나머지 토픽도 같은 접두어를 쓴다.
- 두 옵션은 서로 독립적이고 기본값은 모두 `false`다. 보정 결과를 읽으려면 같은 컨테이너의 다른 셸에서 아래 명령을 실행한다.

```bash
cd /workspaces/isaac_ros-dev
source ./zenoh_env.sh
ros2 topic echo /yopo_test_view/detections_depth --once
```

### 노트북에 ZED Mini를 직접 연결할 때

USB 3.0 포트에 연결한 ZED Mini를 사용할 때는 위 실행 명령 대신 아래 두 경우 중 하나를 선택한다. 로컬 모드는 `zenoh_env.sh`를 불러오지 않는다.

```bash
# YOPO와 함께 로컬 ZED 드라이버 시작 (use_camera:=true만 지정해도 동일)
DISPLAY=:0 ./scripts/run_pose.sh pose_backend:=yopo camera_source:=local

# 별도 터미널에서 이미 실행 중인 로컬 ZED 드라이버 사용
DISPLAY=:0 ./scripts/run_pose.sh pose_backend:=yopo camera_source:=local use_camera:=false
```

입력 토픽 이름이 다르면 `image_topic`, `info_topic`, `depth_topic`을 지정한다. 로봇 영상을 사용하면서 로컬 드라이버도 시작하도록 `camera_source:=robot use_camera:=true`를 함께 지정하면 실행을 중단한다.

### 다중 물체 작업 화면

- 물체 종류나 개수를 인자로 지정하지 않는다. 한 프레임에서 한 번 추론해 물병, 박스, 캔의 모든 검출을 표시한다. 같은 종류의 물체는 행을 나눠 표시한다.
- `Capture coordinates`를 누르면 화면에 보이는 이미지와 표가 함께 고정된다. 깊이 검사를 통과한 행 하나를 선택하면 그 물체의 카메라 좌표가 하단에 표시된다. 주황색 RGB 행은 선택할 수 없다. `Resume live`로 선택을 지우고 현재 영상으로 돌아간다.
- 이 모드는 인식 및 좌표 검증 전용이다. 캡처 중에도 추론과 토픽 발행은 계속된다. 선택은 화면에서만 유효하다. 실제 로봇 실행, 파지 오프셋 및 TF 보정은 포함하지 않는다.
- 영상과 좌표의 원본 시각과 광학 프레임이 일치해야 한다. 0.8초 넘게 지연된 장면은 새로 캡처할 수 없다. 외부 카메라를 사용할 때는 두 장치의 시계 동기화도 확인한다.

```bash
# AI Worker 영상에 작업 화면 없이 image_view 사용
DISPLAY=:0 ./scripts/run_pose.sh pose_backend:=yopo task_ui:=false image_view:=true

# GUI 없이 YOPO를 실행하고 다른 셸에서 작업 화면만 시작할 경우
./scripts/run_pose.sh pose_backend:=yopo task_ui:=false
# 두 번째 컨테이너 셸에서도 같은 로봇의 Zenoh 설정을 불러온다.
cd /workspaces/isaac_ros-dev
source ./zenoh_env.sh
source /opt/ros_ws/install/setup.bash
source isaac_ros_assets/yopo/install/local_setup.bash
DISPLAY=:0 ros2 launch ffw_task_ui task_ui.launch.py pose_backend:=yopo

# YOPO 종료 후 로컬 ZED와 기존 CenterPose 물병 모델로 전환
DISPLAY=:0 ./scripts/run_pose.sh pose_backend:=centerpose bottle 0.21
```

`pose_backend`를 생략하면 기존 CenterPose 실행 방식을 사용한다. CenterPose의 기본 카메라는 노트북에 연결한 ZED이며, 로봇 영상을 쓰려면 `camera_source:=robot`을 지정한다.

직접 실행한 터미널에서는 Ctrl+C로 종료한다. 백그라운드에서 실행한 실험은 같은 컨테이너에서 아래 명령으로 중단한다. 저장한 PID와 ROS launch 명령을 확인하고 SIGINT를 보낸다.

```bash
./src/ffw_yopo/scripts/live.sh stop
```

### 로컬 실험용 실행 옵션

`live.sh`, `run.sh`, `ros2 launch ffw_yopo yopo.launch.py`를 직접 사용하면 현재 셸의 ROS 환경에서 로컬 형식의 토픽을 구독한다. 기본값은 `use_camera:=false`이다. 로봇의 Zenoh 설정과 토픽을 자동으로 적용하려면 위의 `run_pose.sh pose_backend:=yopo`를 사용한다. 아래 명령은 각각 따로 실행한다.

```bash
# 실시간 권장 설정. HD720 30 Hz 촬영, 15 Hz 발행, ULTRA 깊이
DISPLAY=:0 ./src/ffw_yopo/scripts/run.sh use_camera:=true depth_check:=true input_width:=416 cuda_graph:=true stabilize:=true

# RGB 단독 기준 설정. 640 폭, FP16, 검출 기준 0.30
DISPLAY=:0 ./src/ffw_yopo/scripts/run.sh use_camera:=true

# ZED wrapper를 별도로 실행 중인 경우
./src/ffw_yopo/scripts/run.sh use_camera:=false image_view:=false
```

`run.sh`는 환경을 불러와 `ros2 launch ffw_yopo yopo.launch.py`를 실행한다. RGB와 CameraInfo 토픽은 `image_topic`, `info_topic` 인자로 바꾼다. `image_view:=false`로 창을 끌 수 있다. 비교용 설정은 `fp16:=false`, `cuda_graph:=false`, `stabilize:=false`이다. `depth_check:=true fast_camera:=true`는 60 Hz 촬영과 15 Hz 발행을 사용하는 시험 옵션이다. SDK 5.2.3에서 PERFORMANCE 깊이 모드의 지원 종료 예정 경고가 뜬다. 기본 실시간 설정은 ULTRA를 쓴다.

## 설치 환경과 파일

- Ubuntu 24.04, Isaac ROS 4.6, ROS 2 Jazzy, ZED SDK 5.2.3 및 zed_wrapper, Python 3.12.3, x86_64. 기존 `/opt/ros/jazzy`와 `/opt/ros_ws/install` 환경, vision_msgs, cv_bridge, image_view를 사용한다.
- GeForce RTX 3060 Laptop 6144 MiB, 드라이버 595.99.02, 컨테이너 CUDA Toolkit 13.2. YOPO 가상환경에서는 PyTorch 2.4.0+cu121, torchvision 0.19, MMCV 2.2.0, MMEngine 0.10.7을 쓴다. 시스템의 ROS Python 패키지를 읽을 수 있도록 기존 컨테이너 내부에 `--system-site-packages`로 설치한다.
- [공식 코드](https://github.com/pitin-ev/YOPO/tree/fa679875b1532f057229b03226fa66aa41165758)의 `configs/yopo/housecat6d_yopo_swinl.py`와 [v1.0.0 체크포인트](https://github.com/pitin-ev/YOPO/releases/download/v1.0.0/housecat6d_yopo_swinl.pth)를 사용한다. 설치 스크립트에서 저장소 리비전, 가중치와 MMCV wheel의 SHA-256을 검사한다. [논문](https://arxiv.org/abs/2508.14965)과 [공식 데모](https://mikigom.github.io/YOPO-project-page/)도 참고할 수 있다.
- `isaac_ros_assets/yopo/` 아래에 YOPO 원본, 가중치, venv, build, install, log를 둔다. 이 폴더는 Git 추적과 일반 colcon 검색에서 제외한다. `ffw_yopo`와 `ffw_task_ui` 두 패키지를 별도로 symlink-install한다. 기존 CenterPose와 YOPO 원본 소스를 수정하지 않았다. Fast DDS 공유 메모리 프로필은 `src/zedm_centerpose_eval/config/fastdds_shm.xml`을 읽는다.

| 추가한 경로 | 역할 |
|---|---|
| package.xml, setup.py, setup.cfg, resource/, requirements.txt | ROS 패키지 등록 및 의존성 |
| config/zedm_*.yaml, launch/yopo.launch.py | ZED 설정, 노드, 시각화 창 |
| ffw_yopo/inference.py, fast.py | ROS와 분리된 Swin-L 모델 및 선택적 CUDA Graph 실행 |
| ffw_yopo/geometry.py, selection.py | 투영, 유효성 검사, 프레임별 후보 선택 |
| ffw_yopo/node.py, visualization.py, tabletop.py | ROS 입출력, 렌더링, 물체별 깊이 보정 |
| scripts/install.sh, run.sh, live.sh | 설치, 실행, 실험 설정과 종료 |
| scripts/measure.py, compare.py, latency.py, test/ | 실시간 계측 및 테스트 |

## 입출력과 화면 표시

| 토픽 | 타입 | 의미 |
|---|---|---|
| /zed/zed_node/left/image_rect_color | sensor_msgs/msg/Image | AI Worker 정류 RGB 입력 (기본) |
| /zed/zed_node/left/camera_info | sensor_msgs/msg/CameraInfo | AI Worker 왼쪽 카메라 보정 정보 (기본) |
| /zed/zed_node/rgb/color/rect/image | sensor_msgs/msg/Image | 로컬 ZED 정류 RGB 입력 |
| /zed/zed_node/rgb/color/rect/camera_info | sensor_msgs/msg/CameraInfo | 로컬 ZED 정류 후 투영행렬 P와 영상 크기 |
| /zed/zed_node/depth/depth_registered | sensor_msgs/msg/Image | 깊이 모드에서 사용. 32FC1은 m, 16UC1은 mm |
| /yopo/detections | vision_msgs/msg/Detection3DArray | YOPO RGB 검출과 보정 전 자세 |
| /yopo/image_visualized | sensor_msgs/msg/Image | RGB 추정 결과, BGR8. 깊이 모드에서는 구독자가 있을 때 렌더링 |
| /yopo/detections_depth | vision_msgs/msg/Detection3DArray | 깊이 제약을 통과한 물체만 포함 |
| /yopo/image_depth_visualized | sensor_msgs/msg/Image | 보정된 자세와 보정 실패 시 RGB 원본 자세를 함께 표시 |
| /yopo/image_depth_visualized/compressed | sensor_msgs/msg/CompressedImage | 작업 UI가 구독할 때만 JPEG로 인코딩 |
| /yopo/bottle/detections_depth | vision_msgs/msg/Detection3DArray | 깊이 보정된 모든 물병 |
| /yopo/box/detections_depth | vision_msgs/msg/Detection3DArray | 깊이 보정된 모든 박스 |
| /yopo/can/detections_depth | vision_msgs/msg/Detection3DArray | 깊이 보정된 모든 캔 |
| /yopo/depth_status | std_msgs/msg/String | JSON으로 원본 시각, 물체별 승인 여부, 실패 원인, 원본 Z와 보정 Z를 기록 |

종류별 토픽은 보정 결과를 한 번 분리한다. 각 토픽에 같은 원본 헤더를 사용하고, 검출이 없을 때도 빈 배열을 발행한다. 단일 클래스 파지 노드가 전체 배열을 처리하면 다른 종류까지 포함할 수 있다. 추후 연동할 때는 해당 클래스의 토픽을 사용하고 물체 축과 위치 기준을 먼저 검증한다. 단일 물체 선택은 클래스 분리와 별개다.

실시간 기본 설정인 `stabilize:=true`에서는 클래스, 2D 상자 겹침, 3D 중심 거리를 이용해 물체를 일대일로 연결한다. 영상과 UI의 번호는 `Detection3D.id` 및 상태의 `track_id`와 같다. `index`는 현재 프레임의 표 순서다. 0.45초 이상 시야에서 사라지거나 입력 시각이 역행하거나 프레임이 바뀌면 ID가 바뀔 수 있다. ID는 재실행 후 유지되지 않으며 두 물체가 겹치면 바뀔 수 있다. `stabilize:=false`이면 표시 순서만 사용한다.

깊이 보정에 성공한 현재 검출에만 위치·크기 평활화와 쿼터니언 SLERP를 적용한다. 급격한 이동이나 관측 중단 시 필터를 초기화한다. 깊이 보정에 실패한 물체는 과거의 보정 좌표를 재발행하지 않는다. RGB 토픽에는 필터 적용 전 예측을 유지한다.

흰 점은 중심이며 X는 빨강, Y는 초록, Z는 파랑이다. XYZ는 m, 화면의 크기는 mm, 회전은 xyz 순서의 RPY 각도다. 상단 FPS는 최근 30개 검출 프레임 기준이며 ms는 해당 프레임의 모델 전처리부터 CPU 결과 수신까지다. 전체 지연은 latency.py로 따로 측정한다. depth 2/3은 표시한 3개 중 2개가 보정됐다는 뜻이다.

| 표시 | 해석 |
|---|---|
| RGB | 보정 실패. 원본 YOPO 자세만 표시하고 보정 토픽에서 제외 |
| AXIAL | 물병과 캔을 세워진 원통으로 근사. 대칭축 주위 실제 회전은 알 수 없음 |
| FACES | 박스에서 서로 수직인 두 면을 확인하고 폭과 두께를 추정 |
| FACES* | 점수가 낮은 박스를 연속 관측하고 두 면도 확인해 깊이 토픽에만 추가. 상태의 rgb_detection은 false |
| PRIOR | 한 면만 확인해 두께에 YOPO가 예측한 크기를 사용 |

### 좌표와 보정의 한계

- RGB와 CameraInfo의 frame_id가 일치해야 한다. 정류 P의 왼쪽 3×3을 쓰고 모두 0이면 K를 쓴다. 입력 크기가 다르면 두 행에 가로와 세로 비율을 각각 적용한다. YOPO 내부 ResizeforPose를 거친 중심 픽셀은 공식 후처리의 rescale=True로 복원하므로 K에 모델 축소율을 다시 곱하지 않는다. 실측 예는 1280×720, fx와 fy 약 733.1, cx 약 610.56, cy 약 364.46이다. 이 값을 하드코딩하지 않는다.
- RGB 결과는 results.T의 회전 부분과 마지막 열의 이동 벡터, 별도 sizes를 쓴다. 좌표는 물체에서 zed_left_camera_frame_optical로 변환하며 +X 오른쪽, +Y 아래, +Z 전방이다. ROS 위치와 크기는 m, 쿼터니언 순서는 xyzw이다. bbox.center와 results[0].pose.pose에 같은 자세를 넣고 hypothesis에 클래스와 점수를 넣는다. HouseCat6D의 box 0, bottle 1, can 2를 사용한다.
- 기존 `src/zedm_centerpose_eval/scripts/depth_scale_node.py`는 표면 깊이 비율로 위치와 크기에 공통 배율을 곱한다. YOPO는 위치와 크기를 직접 예측하므로 이 노드를 직렬로 적용하지 않는다. 보정할 때마다 원본 예측과 동일 시각의 등록 깊이를 이용한다. ZED의 표면 깊이에서 원통 반지름이나 박스 반두께를 고려해 중심을 구한다.
- 평평한 곳에 세워진 물체가 대상이다. RANSAC과 SVD로 받침면을 추정하고 전역 평면을 찾지 못하면 물체 하단 주변에서 검출 영역과 거리 차가 큰 점을 제외하고 바구니 안의 받침면을 추정한다. 측정한 박스 면으로 수직 방향을 보완하고, 공통 영역도 실패하면 물체별 받침면을 검사한다. 박스의 세 축 중 바닥 법선과 가장 나란한 축을 높이로 선택하고, 인접 면을 검증할 수 없는 경우에만 모델 두께를 사용한다. 보정 좌표계는 Y를 위로, Z를 선택한 면 바깥쪽 또는 원통에서 카메라를 향하는 수평 방향으로 정한다. 박스 두 면이 보이면 긴 변을 X축으로 삼는다. 원본 모델의 물체 축과 규약이 다를 수 있다. 면 선택이 달라지는 경우 회전이 튈 수 있다.
- `unmatched_stamp`는 같은 시각의 깊이 없음, `weak_plane`은 평면 지지점 부족, `not_upright`는 수직 조건 실패, `few_depth_pixels`는 유효 깊이 부족, `reprojection`은 투영 결과 불일치다. 카메라를 기울이거나 물체가 잘리거나 손이 가리면 실패할 수 있다. 새 바닥의 무늬와 광택, 주변 배경도 바뀌므로 바닥만의 영향을 분리한 실험은 아니다.
- `stabilize:=true`에서는 같은 클래스의 IoU 0.8 초과 중복을 제거한다. 기준 점수 0.30에서 일시적으로 0.15까지 떨어지면 0.8초 이내 강한 관측과 위치가 일치할 때 유지한다. 박스는 0.4초 이내 연속 두 프레임에서 IoU 0.8 이상과 Z 차이 12% 미만을 만족해도 허용한다. 0.075 이상 0.15 미만인 박스 후보는 이 연속성 조건과 현재 깊이의 두 면 검사를 모두 통과해야 FACES*로 추가된다. 이 경계값들은 threshold에 비례한다. 화면에 실제 점수를 표시하며 미검출 시 이전 자세를 복제하지 않는다. 약한 후보를 허용하면 오검출 가능성도 있다.
- CUDA Graph는 입력 크기가 고정된 배치 1에서 모델 연산을 재사용한다. 첫 프레임에 일반 실행과 그래프 출력이 일치하는지 검사한다. 그래프를 만들 때 약 1초가 더 소요되어 첫 깊이 쌍이 누락될 수 있다. 입력 크기나 모델을 바꿔 검사가 실패하면 `run.sh`에서 `cuda_graph:=false`로 일반 실행한다.

## 테스트 재현

같은 컨테이너의 새 셸에서 실행한다. 실시간 계측에는 실행 중인 노드와 같은 ROS 환경이 필요하다. AI Worker 영상을 계측할 때는 아래에서 Zenoh 설정 줄의 주석을 해제한다. 기존 로컬 시험의 ROS_DOMAIN_ID는 99였다.

```bash
cd /workspaces/isaac_ros-dev
source /opt/ros/jazzy/setup.bash
# source ./zenoh_env.sh  # AI Worker 영상을 계측할 때만 사용
source /opt/ros_ws/install/setup.bash
A="$PWD/isaac_ros_assets/yopo"
source "$A/install/local_setup.bash"
"$A/venv/bin/python" -m pytest -q src/ffw_yopo/test
python3 src/ffw_yopo/scripts/measure.py --frames 100
python3 src/ffw_yopo/scripts/compare.py --frames 100
python3 src/ffw_yopo/scripts/latency.py
python3 src/ffw_yopo/scripts/check_scene.py --frames 150
ros2 topic echo /yopo/depth_status --once
```

measure.py는 RGB 검출 조합을 센다. compare.py는 같은 원본 시각의 RGB와 깊이 결과를 비교한다. 클래스별 위치 및 회전 통계는 두 토픽에서 해당 클래스가 한 개씩이고 점수가 일치하는 프레임만 대상으로 한다. 같은 종류가 둘 이상이면 검출 수만 센다. latency.py는 14초간 카메라 원본 시각부터 ROS 구독자 수신까지 측정한다. 화면 출력과 원격 데스크톱 지연은 포함되지 않는다.

일반 사진은 [COCO128](https://docs.ultralytics.com/datasets/detect/coco128/)의 `000000000283.jpg`로 시험했다. 사진은 이 노트북의 `$A/test/`에 있으며 Git에는 포함하지 않았다. 아래 K는 이 사진용 예시라서 절대 거리 검증에 사용할 수 없다.

```bash
"$A/venv/bin/python" -m ffw_yopo.inference "$A/test/000000000283.jpg" \
    "$A/test/283_vis.png" --intrinsics 540 540 214 320 --runs 4
```

ROS 통신 시험은 두 셸에서 각각 위 환경을 불러오고 아래 환경 변수를 설정한다. 첫 셸에서 실행한 뒤 두 번째 셸에서 `python3 src/ffw_yopo/test/ros_smoke.py`를 실행한다.

```bash
export ROS_DOMAIN_ID=116 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
./src/ffw_yopo/scripts/run.sh use_camera:=false image_view:=false \
    image_topic:=/yopo_test/image info_topic:=/yopo_test/camera_info
```

## 2026-12-21 노트북 실측

- 단위 테스트 13개 통과. 투영, 쿼터니언, 다중 검출, 잘못된 출력 제거, 평면 실패, 두 면 복원, 약한 후보 선택과 표시를 검사했다.
- 일반 사진에서 물병 한 개를 FP32 점수 약 0.745, FP16 약 0.764로 검출했다. ROS 격리 시험에서는 사진 한 장, 같은 사진 두 장을 붙인 입력, 빈 화면에서 각각 물병 1개, 2개, 0개를 확인했다. 조건마다 시각이 일치하는 출력 5쌍을 검사했다.
- ZED Mini 실물 물병 한 개에서 점수 0.944를 확인했다. 새 받침면에서 물병 2개와 흰 박스 1개로 최종 설정을 시험했다. 첫 100프레임은 두 토픽 모두 100회 세 개가 함께 나왔다. 이어서 별도 300프레임을 동시 수신한 결과는 아래와 같다.

| 같은 시각의 300프레임 | RGB 검출 | 깊이 보정 결과 |
|---|---:|---:|
| 물병 2개와 박스 1개 동시 출력 | 256 | 298 |
| 물병 2개만 출력 | 43 | 1 |
| 물병 1개와 박스 1개 출력 | 1 | 1 |
| 누적 물병 수 | 599 | 599 |
| 누적 박스 수 | 257 | 299 |

같은 장면에서 클래스 조합이 일치한 횟수다. 라벨링된 정답을 대조한 검출 정확도나 자세 성공률로 해석할 수 없다. 약한 후보를 추가 검증하므로 깊이 보정 토픽의 박스 수가 RGB보다 많을 수 있다. 초기 보정 영상에서는 RGB 검출도 깊이 실패 시 함께 사라졌다. 70프레임에서 물병 누적 131건 중 28건만 표시된 구간을 확인하고 RGB 표시를 유지하도록 수정했다.

300프레임 중 비교 가능한 박스 257쌍에서 Z 표준편차는 7.51 → 2.83 mm, 연속 프레임 회전 변화량 95백분위는 25.79 → 4.03°였다. X와 Y 표준편차는 각각 1.36 → 1.77 mm, 0.82 → 1.75 mm로 커졌다. Z 중앙값은 0.6924 → 0.6546 m였다. 이전 별도 정지 장면에서는 물병 한 개의 Z 표준편차가 2.94 → 0.27 mm였다. 실측 기준점이나 정답 자세가 없어 절대 오차는 검증하지 않았다.

| 구간별 시각화 토픽 | 발행률 | 지연 중앙값 | 지연 95백분위 |
|---|---:|---:|---:|
| 초기 640 FP16, 깊이 사용 | 4.44 Hz | 298.3 ms | 366.6 ms |
| 512 CUDA Graph, ULTRA | 6.86 Hz | 216.3 ms | 295.0 ms |
| 최종 416 CUDA Graph, ULTRA, 후보 안정화 | 8.19 Hz | 203.8 ms | 268.3 ms |

최종 14초 구간에서 RGB 입력은 15.01 Hz, 도착 지연 중앙값 49.7 ms, RGB 검출은 174.0 ms였다. NVIDIA GPU 사용률은 35개 표본 평균 약 70%, 전체 VRAM 사용량은 2220/6144 MiB였다. VRAM 부족 징후는 관찰되지 않았다. 300프레임 구간에서 비교 노드가 받은 속도는 7.68 FPS였다. 모델 추론 외에도 촬영, 프레임 선택, 깊이, 렌더링, ROS 전달에 시간이 든다. 각 설정은 다른 실시간 구간에서 시험해 물체 배치와 배경이 달랐다.

검출 및 보정 수는 `$A/compare_extended.txt`, 100프레임 통계는 `$A/compare_verified.txt`, 지연은 `$A/lat_verified.txt`, GPU 기록은 `$A/gpu_verified.csv`, 최종 화면 예시는 `$A/yopo_zed.jpg`에 남겼다. 실행 로그는 이 세션의 `$A/live.log`에 있다.

**남은 검증**  손으로 박스를 가리거나 옮긴 중간 시험 구간에서는 100프레임 중 66프레임에서만 세 개의 RGB 검출이 함께 나왔다. 실제 캔은 검증하지 못했고 뚜껑이 있는 컵이 캔으로 분류된 적이 있다. 반사나 투명 재질, 큰 가림, 바닥이 거의 보이지 않는 장면, 기울거나 누운 물체는 추가 검증이 필요하다. 5개 배치, 동일 영상 CenterPose 대조, 물리 기준을 이용한 위치와 회전 오차 평가 및 로봇 제어는 진행하지 않았다.

## 최신 main 적용 후 재시험 (2026-12-21 15시 39분 KST)

`main`의 `f577d49`에 이 패키지를 추가하고 기존 Isaac ROS 컨테이너에서 `ffw_yopo`를 다시 빌드했다. 위의 초기 개발 기록과 별개로 ZED Mini를 직접 연결해 시험했다. CenterPose, 작업 UI, 로봇 제어 노드는 실행하지 않았다.

- 단위 테스트 13개를 통과했다. 별도 도메인에서 물병 1개, 같은 사진을 두 장 붙인 입력, 빈 화면에 대해 각각 5쌍의 검출 및 영상 메시지를 검증했다.
- `live.sh`로 실행하고 노트북에서 1280×720 시각화와 물병 2개, 박스 1개를 확인했다. 5개 출력 토픽이 같은 시각인 12프레임에서 광학 프레임, 쿼터니언 길이, 크기, 보정 승인 수를 점검했다.
- 같은 시각의 300프레임에서 두 물병과 박스가 함께 출력된 횟수는 RGB 256회, 깊이 보정 후 295회였다. 보정 후 나머지 5프레임은 박스 누락 4회, 물병 1개 누락 1회였다. 300프레임 수신 속도는 7.72 FPS였다.
- 비교 가능한 박스 256쌍의 위치 표준편차는 XYZ 순으로 [1.62, 1.61, 4.66] mm에서 [1.66, 1.05, 0.93] mm로 변했다. 연속 프레임 간 회전 변화량의 95백분위는 13.46°에서 2.16°로 줄었다. 실제 캔이나 정답 자세는 이 시험에 포함되지 않았다.
- 별도 14초 계측에서 검출 토픽 지연 중앙값은 162.2 ms였다. 깊이 시각화 토픽은 8.67 Hz, 지연 중앙값 195.1 ms, 95백분위 260.5 ms였다. 전체 GPU 메모리 사용량은 2220/6144 MiB였다.
- 종료 시 image_view가 Qt 타이머 경고를 출력했다. launch 로그에서 세 프로세스의 정상 종료와 카메라 해제를 확인했다.

로컬 계측 파일은 `isaac_ros_assets/yopo/`의 `compare_main_f577d49_1538.txt`, `lat_main_f577d49_1538.txt`, `topics_main_f577d49_1538.txt`에 있다. 실행 로그는 `live_main_f577d49_1538.log`이며 캡처와 함께 Git에서 제외했다.

## 작업 화면과 모델 선택 재시험 (2026-12-21)

- 기존 컨테이너에서 두 패키지를 함께 빌드했다. `ffw_yopo` 15개, `ffw_task_ui` 48개가 통과했다. UI 시험의 서비스 호출은 격리된 ROS 도메인에서 모의 서버만 사용했다.
- 테스트용 물병 3개, 박스 2개, 캔 2개를 모델 반환값으로 주입했다. 프레임당 한 번만 추론하며 전체 7개가 보존되는지, 각 토픽에 올바른 물체만 들어가는지, 깊이가 누락되면 이전 후보가 지워지는지 확인했다. 실제 물체 7개로 측정한 검출률은 아니다.
- ZED Mini 실시간 시험에서 `scripts/check_scene.py`로 150프레임의 JPEG, 상태, 전체 보정 배열, 세 종류별 배열을 대조했다. 모든 시각과 분류, 점수, 위치가 일치했다. 최종 구간에서 물병 2개와 박스 1개가 146회 함께 표시되고 보정됐다. 나머지 4회에는 박스가 누락됐다. 초기 구간에서는 물병이 하나 더 표시된 경우도 3회 있었다.
- 최종 14초간 시각화 영상 수신 속도 8.46 Hz, 지연 중앙값 195.5 ms, 95백분위 263.9 ms였다. 센서 원본 시각부터 ROS 영상 수신까지 측정했다. 실제 화면 표시 지연은 포함하지 않는다.
- 실시간 영상에서 화면 고정, 개별 행 선택, 실시간 복귀를 시험했다. 기본 CenterPose와 YOPO 작업 화면에서 각각 올바른 압축 영상 토픽을 구독했다. 기존 CenterPose 물병 모델도 전환 명령으로 실행해 검출·보정·축 영상 메시지를 각각 12개씩 받았다.
- 실물 캔, 로봇 제어, 로봇 카메라 전송과 절대 자세 정확도는 검증하지 않았다. 이번 작업에서는 기존 CenterPose 소스와 외부 `src/ai_worker`를 변경하지 않았다. 최신 상위 저장소의 로봇 파지 패치는 적용 가능 여부만 확인했으며 실제 로봇 연동 전에 확인해야 한다.

## 카메라 선택 시험 (2026-12-21)

- 카메라 선택 관련 9개를 포함해 `ffw_yopo` 테스트 24개가 통과했다. 기본 실행, 로컬 드라이버 시작과 재사용, 충돌하는 인자 처리, 기존 CenterPose 실행 경로를 확인했다.
- 노트북 내부의 Zenoh 라우터와 모의 bringup을 사용했다. 로컬 ZED 노드가 시작되지 않았고, 같은 물병 사진을 입력한 5프레임에서 검출 결과와 시각화 JPEG의 시각이 일치했다. 실제 AI Worker와의 통신은 시험하지 않았다.

## 바구니 안의 6DoF 안정화 시험 (2026-12-22)

같은 시각의 RGB, CameraInfo, 등록 깊이 72쌍을 사용했다. AI Worker 영상은 672×376이며 정지한 물병 두 개와 박스 한 개가 있다. 두 입력 폭 모두 모든 프레임에서 세 물체를 검출했다. 추론 시간은 GPU에서 YOPO 하나만 실행하고 처음 세 프레임을 제외한 중앙값이다.

| 입력 폭 | 모델 추론 | 기존 보정 통과 | 변경 후 보정 통과 | 세 개 모두 보정된 프레임 |
|---|---:|---:|---:|---:|
| 416 | 68.3 ms | 0/216 | 213/216 | 70/72 |
| 640 | 122.6 ms | 6/216 | 196/216 | 56/72 |

416에서 오른쪽 물병의 연속 프레임 회전 변화 중앙값은 RGB 원본 11.54°(71쌍), 보정 성공이 연속된 결과 0.14°(67쌍)였다. 원통의 축 주위 회전은 카메라 방향으로 정한 표시 규약이다. 이 수치는 정지 장면에서의 흔들림을 나타내며 실제 회전과 위치의 절대 오차는 측정하지 않았다.

실시간 압축 입력 시험에서 100프레임 모두 세 물체의 ID가 유지됐다. 보정 토픽과 상태의 ID 및 클래스가 100회 일치했다. 94프레임에서 세 개 모두 보정됐고 6프레임은 동일 시각 깊이가 없어 보정에서 제외됐다. 촬영부터 상태 수신까지 지연 중앙값은 약 100 ms였다. 분리 실행 옵션으로 로컬 모의 입력 6프레임도 확인했다. 테스트는 모델 패키지 33개, 작업 UI 48개가 통과했다. 실물 캔, 움직이는 물체의 교차, 실제 파지는 이번 시험에 포함하지 않았다.
