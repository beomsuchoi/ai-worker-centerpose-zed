# ffw_f2g · YOLO 세그멘테이션과 F2G-Pose

[컨테이너 진입·설치·로컬 실행](../../README.md#f2g-pose-미리보기) · [AI Worker bringup 연동](#ai-worker-bringup-연동) · [F2G 설치 사양](https://github.com/jrryzh/F2G-Pose/blob/6141733a61d9a6e764bb0a72d2c5ecde06adc1db/docs/INSTALL.md) · [공식 API](https://github.com/jrryzh/F2G-Pose/blob/6141733a61d9a6e764bb0a72d2c5ecde06adc1db/docs/USAGE.md)

**2026-12-23 실측 결론** — 물병 한 개의 크기 중 높이와 위치 Y의 흔들림은 F2G가 작았다. 연속 회전과 중심축 기울기, 처리 속도는 YOPO 깊이 보정이 유리했다. 회전이 중요한 기존 작업은 YOPO 깊이 보정을 유지하고, 추가 클래스와 크기 검토에는 F2G를 쓴다. 실제 치수와 기준 자세가 없어 아래 수치는 반복 안정성과 처리 성능을 나타낸다.

## 패키지 실행

`ffw_f2g`는 `ament_python` ROS 2 패키지다. 컨테이너의 작업 경로는 `/workspaces/isaac_ros-dev`다. 처음 설치할 때는 `bash src/ffw_f2g/scripts/install.sh`로 모델·가상환경과 ROS 패키지를 설치한다. 이미 설치한 뒤 소스나 launch 설정을 갱신할 때는 다음과 같이 빌드한다.

```bash
cd /workspaces/isaac_ros-dev
bash src/ffw_f2g/scripts/build.sh
```

노트북에 직접 연결한 ZED Mini는 `./scripts/run_pose.sh pose_backend:=f2g camera_source:=local preview_only:=true`로 실행한다. 기존 F2G 가상환경을 새 패키지와 처음 연결할 때 이 명령이 ROS 빌드를 자동으로 실행한다. 로컬 카메라를 ROS 패키지 이름으로 직접 실행하려면 다음 명령을 사용한다.

```bash
cd /workspaces/isaac_ros-dev
source /opt/ros/jazzy/setup.bash
source /opt/ros_ws/install/setup.bash
source isaac_ros_assets/f2g/install/local_setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 pkg executables ffw_f2g
DISPLAY=:0 ros2 launch ffw_f2g f2g.launch.py preview_only:=true image_view:=true
```

`ffw_f2g`의 `f2g_node`가 전용 가상환경에서 추론한다. 좌표 투영, 추적, ROS 메시지 변환, 3D 표시와 15 Hz 카메라 설정은 `ffw_yopo`에서 가져온다. 빌드 스크립트가 두 패키지를 F2G 전용 디렉터리에 설치한다. YOPO 모델과 가상환경은 비교 실험의 YOPO 경로에서만 필요하다.

## AI Worker bringup 연동

로봇의 `ffw_bringup`이 머리에 장착된 ZED Mini를 열고, 노트북의 `isaac_ros_dev_container`가 Zenoh로 RGB·정렬된 깊이 영상·카메라 보정 정보를 받는다. **bringup만 실행하면 F2G는 시작되지 않는다.** 노트북에서 F2G를 별도로 실행하면 노트북 GPU가 YOLO 세그멘테이션과 6DoF 추론을 수행한다.

| 항목 | 노트북 USB 직결 | AI Worker SG2 bringup |
|---|---|---|
| 카메라를 여는 곳 | 노트북의 F2G launch | 로봇의 ZED 드라이버 |
| 기본 촬영 설정 | [HD720, 30 Hz, ULTRA](config/zedm_f2g.yaml) | [VGA, 30 Hz](https://github.com/ROBOTIS-GIT/ai_worker/blob/f48d37b240a8f7784a057b1cc87baa77f9dca286/ffw_bringup/config/common/zedm.yaml), [깊이 꺼짐](https://github.com/ROBOTIS-GIT/ai_worker/blob/f48d37b240a8f7784a057b1cc87baa77f9dca286/ffw_bringup/config/common/common_stereo.yaml) |
| 노트북 ROS 환경 | 도메인 78, 로컬 통신 | [Zenoh 설정](../../zenoh_env.sh), 도메인 67 |
| F2G 실행 방식 | `camera_source:=local` | `use_camera:=false`와 입력 토픽 3개 지정 |
| 검증 범위 | [실시간 측정](#실시간-측정) 완료 | 로봇 연결과 네트워크 포함 지연은 미검증 |

### 1. 로봇에서 깊이 발행 확인

[ffw_sg2_follower_ai.launch.py](https://github.com/ROBOTIS-GIT/ai_worker/blob/f48d37b240a8f7784a057b1cc87baa77f9dca286/ffw_bringup/launch/ffw_sg2_follower_ai.launch.py)의 기본값은 `launch_cameras:=true`, `head_camera_type:=zed`다. **기본값 `init_position:=true`로 bringup을 시작하면 로봇이 초기 자세로 움직일 수 있다.** 이미 실행 중이면 그대로 두고 2단계에서 입력을 먼저 확인한다. 카메라 시작 지연은 초기 자세 설정을 켰을 때 20초, 껐을 때 10초다.

저장소의 `ffw_bringup/config/common/common_stereo.yaml`은 `depth_mode: 'NONE'`이다. 이 상태에서는 RGB가 보여도 F2G가 깊이 영상을 기다리므로 추론이 시작되지 않는다. 실제 로봇에 설치된 설정은 다를 수 있다. 로봇에서 bringup에 사용한 ROS 환경을 불러온 터미널로 확인한다.

```bash
grep -E '^[[:space:]]*depth_mode:' "$(ros2 pkg prefix --share ffw_bringup)/config/common/common_stereo.yaml"
```

깊이 발행이 꺼져 있다면 로봇 쪽 설정의 `ros__parameters.depth.depth_mode`를 `'ULTRA'` 등 지원되는 깊이 모드로 바꾼다. 변경 사항을 로봇의 설치본에 반영한 뒤 ZED 드라이버를 다시 시작한다. 노트북의 `fast_camera` 옵션은 로봇 카메라 설정에 영향을 주지 않는다. 같은 ZED Mini를 두 드라이버에서 동시에 열지 않는다.

### 2. 노트북 컨테이너에서 입력 확인

로봇의 bringup과 Zenoh 라우터가 실행 중이어야 한다. [새 컨테이너 터미널](../../README.md#f2g-pose-미리보기)에서 아래 명령을 실행한다. [기존 로봇 실행 스크립트](../zedm_centerpose_eval/scripts/run_robot.sh)의 ZED 토픽 이름을 기준으로 한다.

```bash
cd /workspaces/isaac_ros-dev
unset ROS_AUTOMATIC_DISCOVERY_RANGE ROS_LOCALHOST_ONLY
source ./zenoh_env.sh
ros2 topic list -t | grep '^/zed/zed_node/'
ros2 topic echo /zed/zed_node/left/image_rect_color sensor_msgs/msg/Image --once --timeout 10 --qos-reliability best_effort --no-arr
ros2 topic echo /zed/zed_node/depth/depth_registered sensor_msgs/msg/Image --once --timeout 10 --qos-reliability best_effort --no-arr
ros2 topic echo /zed/zed_node/left/camera_info sensor_msgs/msg/CameraInfo --once --timeout 10 --qos-reliability best_effort --no-arr
```

- 토픽이 하나도 보이지 않으면 `zenoh_env.sh`의 라우터 주소와 ROS 도메인을 확인한다. 영상 이름이 다르면 아래 실행 명령의 세 토픽을 실제 이름으로 바꾼다.
- 깊이만 시간 초과되면 로봇의 깊이 설정과 발행 상태를 확인한다. F2G는 원본 `Image`를 구독하며 `compressed`와 `compressedDepth`를 직접 해제하지 않는다.
- [F2G 노드](ffw_f2g/node.py)는 같은 프레임의 세 메시지에서 `stamp`와 `frame_id`가 일치해야 처리한다. RGB와 깊이의 해상도도 같아야 한다. 위 명령은 순차 실행하므로 서로 다른 촬영 시각이 출력될 수 있다.

### 3. 같은 컨테이너 터미널에서 F2G 실행

```bash
DISPLAY=:0 ./scripts/run_pose.sh pose_backend:=f2g \
    use_camera:=false preview_only:=true image_view:=true \
    image_topic:=/zed/zed_node/left/image_rect_color \
    depth_topic:=/zed/zed_node/depth/depth_registered \
    info_topic:=/zed/zed_node/left/camera_info
```

`use_camera:=false`는 노트북에서 ZED 드라이버를 띄우지 않고 기존 토픽을 구독한다. 현재 [실행 스크립트](../../scripts/run_pose.sh)의 F2G 경로는 `camera_source:=robot`을 지정하면 종료한다. Zenoh 설정과 토픽 선택을 한 번에 처리하는 로봇 모드는 아직 구현되지 않았다.

화면에 물체별 3D 박스와 자세가 표시되며 `/f2g_preview/detections`에 카메라 광학 좌표계 기준 6DoF 결과가 발행된다. F2G는 로봇 베이스 좌표 변환이나 팔 제어를 수행하지 않는다. 이 터미널에서 Ctrl+C를 누르면 미리보기만 종료되고 로봇의 bringup은 계속 실행된다.

## 실행 환경과 데이터 경로

- Ubuntu 24.04.3, ROS 2 Jazzy, ZED Mini, ZED SDK 5.2.3, RTX 3060 Laptop 6144 MiB, 드라이버 595.99.02, 컨테이너 CUDA 13.2, Python 3.12.3에서 시험했다.
- `scripts/install.sh`는 ROS Python과 호환되는 별도 가상환경에 PyTorch 2.4.0+cu124, torchvision 0.19.0+cu124, NumPy 1.26.4, OpenCV 4.10, Ultralytics 8.3.228을 설치한다. PointNet++와 Chamfer는 로컬 CUDA 12.4로 빌드한다. YOPO는 기존 PyTorch 2.4.0+cu121 환경에서 실행했다.
- F2G `6141733`, RADIO `fbd19ec`를 고정하고 가중치의 SHA-256을 확인했다. YOLO11n-seg, F2G와 별도 RADIO v2.5-L을 노드 시작 시 한 번씩 로드한다. 공식 ROPE 주전자 예제에서 FP32, `return_shape=False`로 첫 호출 324 ms, 이후 4회 103~106 ms, PyTorch 최대 할당 1641 MiB를 기록했다.
- `../../scripts/run_pose.sh`에서 `launch/f2g.launch.py`를 호출한다. `config/zedm_f2g.yaml`은 정류 HD720, 30 Hz 촬영·발행, ULTRA, 깊이 안정화 0이다. `fast_camera:=false`는 기존 `zedm_depth.yaml`의 15 Hz 발행을 선택한다.
- `ffw_f2g/node.py`는 `message_filters`로 다음 세 토픽의 stamp가 일치할 때만 처리한다. 직전 프레임을 계산하는 동안 대기하는 동기화 묶음은 최신 한 건이다. 영상·깊이의 크기와 세 헤더를 검증하고 정류 P의 왼쪽 3×3을 실제 영상 크기로 맞춘다.

| 실행 인자 | 기본 토픽 | 실제 입력 |
|---|---|---|
| `image_topic` | `/zed/zed_node/rgb/color/rect/image` | 1280×720 BGRA8 |
| `depth_topic` | `/zed/zed_node/depth/depth_registered` | 32FC1 m, 배율 1.0. 16UC1 mm이면 0.001 |
| `info_topic` | `/zed/zed_node/rgb/color/rect/camera_info` | fx, fy 약 733.1, cx 약 610.56, cy 약 364.46 |

녹화 시 `/zed/zed_node/depth/camera_info`까지 네 헤더와 두 P 행렬을 대조했다. 광학 프레임은 `zed_left_camera_frame_optical`이며 +X 오른쪽, +Y 아래, +Z 전방이다.

`ffw_f2g/inference.py`가 프레임당 한 번 YOLO를 실행한다. `retina_masks=True`로 원본 격자의 물체별 마스크를 얻는다. 순차 모드에서는 공식 전처리를 호출한다. 배치 모드에서는 `ffw_f2g/crop.py`가 카메라 격자와 유효 깊이 계산을 공유한다. 마스크 내부, 자른 영역, 이상점 제거 단계에서 각각 50점 미만이면 해당 물체의 제외 사유를 기록한다. 추론은 프레임당 최대 6개씩 묶어 모두 처리하고 각 물체의 3D 중심을 개별 복원한다.

`ffw_yopo/tracking.py`가 클래스, 2D 겹침, 3D 중심으로 ID를 붙인다. F2G의 재연결 유효 시간은 2초다. `ffw_yopo/visualization.py`는 같은 프레임의 3D 박스와 물체 축을 그린다. 검출이 사라지면 해당 ID의 과거 포즈를 출력하지 않는다.

| 미리보기 토픽 | 형식과 해석 |
|---|---|
| `/f2g_preview/detections` | `vision_msgs/msg/Detection3DArray` 한 건에 같은 촬영 시각의 모든 유효 물체. 전부 실패하면 빈 배열 |
| `/f2g_preview/poses` | 6DoF 화면. ID, 클래스, 신뢰도, XYZ(m), RPY(°), 크기(mm), 처리 시간, 출력 FPS |
| `/f2g_preview/instances` | 전체 마스크와 YOLO 이름·점수. 깊이 부족으로 3D에서 제외된 후보도 확인 가능 |

메시지는 원본 stamp와 frame_id를 쓴다. `Detection3D.id`는 추적 번호이고 `results[0].hypothesis`에 클래스와 점수를 저장한다. 물체에서 카메라로의 변환은 `bbox.center`와 `results[0].pose.pose`에 위치(m)와 쿼터니언 xyzw로 들어간다. `bbox.size`는 물체 축 순서의 전체 길이(m)다. YOPO 보정은 지지면에 맞춰 축을 정하고 F2G는 모델 축을 사용한다. 원통의 축 주위 회전에는 대칭 모호성이 있다.

## 실시간 측정

최종 설정은 전체 클래스, 신뢰도 0.45, 입력 크기 336, FP16, 동시 전처리와 배치, 30 Hz 카메라다. 화면을 켠 상태에서 수신 노드가 같은 stamp의 3D 메시지와 영상을 묶었다. 지연은 촬영 시각부터 같은 PC에서 두 메시지를 받은 시점까지이며 모니터 자체의 표시 시간은 측정 범위 밖이다.

| 실제 ZED Mini 측정 구간 | 표본 | 결과 |
|---|---:|---|
| 물병·노트북·휴대폰 정지 | 100회 | 세 ID 동시 100/100, 6.73 FPS, 중앙값 214.3 ms, p95 225.7 ms |
| `ffw_f2g` 패키지 분리 후 같은 세 종류 재시험 | 100회 | 세 ID 동시 100/100, 6.66 FPS, 중앙값 215.1 ms, p95 225.3 ms |
| 장면이 변한 별도 구간 | 100회 | 세 클래스 동시 70/100, 전체 배열 7.59 FPS, 세 클래스 동시 5.31 FPS, 빈 배열 17회 |
| 별도 토픽별 계측 | 약 14초 | 카메라 29.85 Hz, 3D 배열 6.52 Hz, 3D 중앙값/p95 212.5/218.8 ms, 영상 220.7/227.7 ms, GPU 전체 최대 3080 MiB |

100/100은 처리해 수신한 배열 기준이다. 30 Hz 입력 중 처리 대기 중에 교체된 프레임은 이 분모에서 빠진다. 물체 3개의 동시 갱신 속도는 15 Hz 목표에 미달한다. 특정 클래스만 자주 봐야 하면 `labels:=bottle`을 쓸 수 있다. 이때 화면 안의 병을 모두 처리한다. 개별 ID 한 개만 우선 갱신하는 방식은 후속 선택지다.

## 동일 녹화 비교

15 Hz로 녹화한 물병 장면 300프레임을 각각 빠짐없이 재생했다. YOPO는 입력 폭 416, FP16, CUDA Graph, 신뢰도 0.30, 자세 평활화와 후보 안정화 끔으로 실행했다. 깊이 보정은 기존 Tabletop을 썼다. F2G 기준값은 `bottle`만 선택한 FP32 순차 결과다. 새 필터와 치수 고정은 적용하지 않았다.

재생은 5회 예열 후 메모리에 읽은 입력부터 로컬 ROS 수신까지 측정했다. 파일 읽기와 화면 렌더링은 제외했다. 원본 stamp는 대응과 추적용이고 재생 시간은 단조 시계를 사용한다. 아래 FPS는 완전한 결과 수를 처리 시간 합으로 나눈 값이다. VRAM은 100 ms 간격으로 수집한 GPU 전체 사용량의 최댓값이다.

| 경로 | 동시 성공 | FPS | 처리 중앙값/p95 (ms) | ROS 평균 (ms) | VRAM (MiB) |
|---|---:|---:|---:|---:|---:|
| YOPO 원본 | 300/300 | 14.26 | 70.1 / 71.0 | 0.46 | 1345 |
| YOPO 깊이 보정 | 300/300 | 13.49 | 74.0 / 75.2 | 0.35 | 1345 |
| F2G 원본 | 300/300 | 8.07 | 123.8 / 126.2 | 0.47 | 1887 |

YOPO 모델 평균 69.35 ms, 깊이 보정 추가 3.42 ms였다. 보정 경로에는 원본 배열의 로컬 수신 대기도 포함한다. F2G는 YOLO와 마스크 복원 6.37 ms, 전처리 21.56 ms, 모델 95.16 ms였다. 최적화 후 물병만 처리한 30프레임 재생은 평균 59.65 ms였다.

정지 물체는 기준 사각형과 같은 클래스의 예측을 IoU 0.4 이상에서 일대일로 연결했다. 표준편차는 같은 ID끼리 계산하고 회전각은 연속한 두 프레임에 동일 ID가 있는 쌍만 쓴다. 기울기는 가장 긴 물체 축의 부호를 무시한 각도 변화다. 물병 미검출은 세 경로 모두 0회였다. YOPO 두 경로는 중복 15건과 매칭 ID 변경 7회가 있었다. 표에는 연속 회전쌍이 있는 두 ID만 표시했다. F2G는 중복과 ID 변경이 모두 0회였다.

| 물병 경로 · ID | 표본 | 위치 σ XYZ (mm) | 크기 σ XYZ (mm) | 회전 p95 | 기울기 p95 |
|---|---:|---|---|---:|---:|
| YOPO · 1 | 163 | 0.22 / 4.94 / 4.44 | 1.19 / 2.38 / 1.19 | 6.08° | 1.46° |
| YOPO · 10 | 134 | 0.32 / 5.71 / 4.16 | 1.15 / 2.87 / 1.39 | 6.45° | 1.21° |
| 보정 · 1 | 163 | 0.44 / 3.35 / 0.60 | 0.76 / 6.58 / 0.76 | 0.54° | 0.53° |
| 보정 · 10 | 134 | 0.41 / 3.71 / 0.81 | 0.84 / 7.64 / 0.84 | 0.68° | 0.67° |
| F2G · 1 | 300 | 0.58 / 0.64 / 1.09 | 1.47 / 1.43 / 1.26 | 5.24° | 1.80° |

## 다중 물체 최적화

같은 녹화의 첫 30프레임에서 신뢰도 0.30, 전체 클래스, 마스크 총 152건을 처리했다. 잘못 검출한 후보도 처리량에 포함됐다. 아래 표의 물체 수는 실제 물체 수를 보장하지 않는다.

| 설정 | YOLO+마스크 (ms) | 전처리 (ms) | F2G (ms) | 전체 평균 (ms) |
|---|---:|---:|---:|---:|
| FP32 순차 | 7.4 | 108.5 | 509.7 | 627.1 |
| FP32 배치 | 7.7 | 111.8 | 407.9 | 528.9 |
| FP16 배치·병렬 전처리 | 7.2 | 34.5 | 135.1 | 178.1 |
| FP16 배치·공유 전처리 | 7.2 | 17.2 | 134.5 | 160.3 |
| 위 설정에서 224픽셀 입력 | 7.0 | 16.0 | 82.9 | 107.3 |

공유 전처리와 직전 FP16 경로의 152건 예측이 일치했다. FP32 배치와 FP16 배치 간 위치 차이 중앙값은 0.55 mm, 회전 차이 중앙값은 0.56°이고 p95는 10.30°였다. 224픽셀은 336픽셀 대비 물병 크기 최대 축 차이의 중앙값이 4.67 mm였고 전체 후보의 회전 차이 p95가 173.47°까지 커져 336을 선택했다.

**별도 3개 장면**은 물병·노트북·휴대폰을 29.61 Hz로 300프레임 녹화했다. 신뢰도 0.30에서 추가 검출된 마우스 후보 593건은 0.45에서 사라졌다. 다른 장면에서는 0.45 미만의 실제 물체도 제외될 수 있다. 최종 설정으로 재생한 결과는 세 물체 동시 출력 300/300, 각 ID 변경·미검출 0회, 8.93 FPS, 처리 중앙값/p95 111.8/116.5 ms, GPU 최대 2097 MiB였다. 평균 YOLO+마스크 7.15 ms, 전처리 14.21 ms, F2G 89.43 ms, ROS 0.62 ms였다.

| 물체 | 위치 σ XYZ (mm) | 크기 σ XYZ (mm) | 상대 회전 p95 |
|---|---|---|---:|
| 물병 | 0.52 / 0.67 / 0.92 | 1.31 / 1.61 / 1.34 | 4.58° |
| 노트북 | 3.41 / 2.73 / 2.55 | 6.50 / 5.88 / 5.21 | 4.39° |
| 휴대폰 | 1.75 / 2.25 / 5.56 | 12.84 / 5.60 / 3.92 | 167.92° |

휴대폰은 같은 ID가 유지돼도 추정 축이 크게 바뀌었다. 물병 중심축 변화 p95는 1.55°였다. 실제 물병 두 개와 박스 한 개, 실물 5개 정지 조건, 박스 축 교환 횟수, 통제된 실물 가림·이동 후 재검출은 미검증이다. ZED 녹화로 합성한 두 병의 ROS 시험에서는 한쪽 깊이 누락, 전체 누락, 한쪽 가림, 위치 변경과 mm 입력을 차례로 적용했다. 6개 배열의 길이는 2, 1, 0, 1, 2, 2였고 복귀한 두 ID가 유지됐다.

## 실험 재현

컨테이너에서 실행한다. 실행 창과 측정 터미널의 ROS 도메인을 맞춘다. ZED가 실행 중일 때 별도 터미널에서 영상과 깊이를 녹화한다. 첫 번째 인자는 새 폴더여야 한다. 300프레임마다 약 1.9 GiB를 사용한다.

```bash
cd /workspaces/isaac_ros-dev
source /opt/ros/jazzy/setup.bash
source /opt/ros_ws/install/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/src/zedm_centerpose_eval/config/fastdds_shm.xml"
export F2G_ASSETS="$PWD/isaac_ros_assets/f2g"
source "$F2G_ASSETS/install/local_setup.bash"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2
export YOLO_CONFIG_DIR="$F2G_ASSETS/ultralytics"
scripts=src/ffw_f2g/scripts
python3 "$scripts/record_rgbd.py" "$F2G_ASSETS/capture" --frames 300
```

실시간 지연만 재려면 다음 명령을 사용한다. `latency.py` 출력에 표시되는 YOPO 토픽 이름은 아래 두 remap에 따라 F2G 배열과 영상에 대응한다.

```bash
python3 src/ffw_yopo/scripts/latency.py --ros-args \
    -r /yopo/detections:=/f2g_preview/detections \
    -r /yopo/image_depth_visualized:=/f2g_preview/poses
```

재생 시험은 실시간 창을 종료한 후 진행한다. 기본 입력 예시는 이번 PC에 저장한 `one`(물병 비교)과 `many`(3개)이다. 저장소를 새로 받은 경우에는 위에서 만든 `capture` 경로와 그 영상에 맞는 좌표로 바꾼다. 결과 파일을 덮어쓰지 않도록 실행할 때마다 새 폴더를 만든다. YOPO 비교에는 [기존 YOPO 설치](../ffw_yopo/README.md#최초-설치)가 필요하다.

```bash
results=$(mktemp -d "$F2G_ASSETS/measure.XXXXXXXX")
f2g="$F2G_ASSETS/venv/bin/python"
yopo="$PWD/isaac_ros_assets/yopo/venv/bin/python"
"$yopo" "$scripts/replay_rgbd.py" yopo "$F2G_ASSETS/one" "$results/yopo.jsonl"
"$f2g" "$scripts/replay_rgbd.py" f2g "$F2G_ASSETS/one" "$results/raw.jsonl" --labels bottle
"$f2g" "$scripts/replay_rgbd.py" f2g "$F2G_ASSETS/many" "$results/three.jsonl" \
    --batch --fp16 --threshold 0.45
"$f2g" "$scripts/score_rgbd.py" "$results/yopo.jsonl" --target bottle 582 315 685 629
"$f2g" "$scripts/score_rgbd.py" "$results/raw.jsonl" --target bottle 582 315 685 629
"$f2g" "$scripts/score_rgbd.py" "$results/three.jsonl" \
    --target bottle 556 296 657 620 --target laptop 766 262 1279 691 \
    --target 'cell phone' 668 573 839 720
```

`--target`의 네 숫자는 원본 영상의 왼쪽 위 x·y와 오른쪽 아래 x·y다. 같은 클래스가 여럿이면 물체별로 반복한다. `score_rgbd.py`는 정지 장면용이다. `replay_rgbd.py`는 비교용 기본값으로 FP32 순차·신뢰도 0.30을 쓴다. 재생 시 `--batch`는 공유 전처리도 활성화한다. 프레임별 JSONL에 stamp, 시간, ID, 위치, 크기, 회전행렬, 제외 사유를 기록한다. 이번 PC의 결과는 `isaac_ros_assets/f2g/` 아래 `yopo.jsonl`, `bottle.jsonl`, `final_three.jsonl`에 있다.

## 박스와 캔 추가

기본 가중치의 실제 클래스 목록에서 `bottle`은 39번이다. 일반 상자와 음료 캔을 추가하려면 YOLO 인스턴스 세그멘테이션 데이터에 `bottle`, `box`, `can`을 정의하고 물체마다 보이는 외곽선을 독립된 다각형으로 라벨링한다. 검출 사각형은 마스크로 쓰지 않는다. [Ultralytics 세그멘테이션](https://docs.ultralytics.com/tasks/segment/) · [COCO 클래스 목록](https://docs.ultralytics.com/datasets/segment/coco/)

- ZED Mini로 서로 다른 크기·포장·방향·반사·가림·조명과 배경을 촬영한다. 두 병이 닿는 경우와 컵·책 등 혼동 물체도 포함한다. 연속 프레임이 학습과 검증에 섞이지 않게 촬영 세션과 실물별로 나눈다.
- 데이터 루트에 `images/train`, `images/val`, `labels/train`, `labels/val`을 둔다. 이미지와 같은 파일명의 txt에 물체별로 한 줄씩 클래스 번호와 0~1로 정규화된 다각형 꼭짓점 좌표를 쓴다. 다음은 데이터가 준비된 뒤 사용할 학습 시작 설정이다.

```yaml
# objects.yaml
path: /workspaces/isaac_ros-dev/isaac_ros_assets/f2g/objects
train: images/train
val: images/val
names: [bottle, box, can]
```

```bash
"$F2G_ASSETS/venv/bin/yolo" segment train model="$F2G_ASSETS/yolo11n-seg.pt" \
    data="$F2G_ASSETS/objects.yaml" imgsz=640 batch=4 epochs=100 device=0 \
    project="$F2G_ASSETS/runs" name=objects
./scripts/run_pose.sh pose_backend:=f2g camera_source:=local preview_only:=true \
    weights:="$F2G_ASSETS/runs/objects/weights/best.pt"
```

이 예시의 클래스 수는 3개다. 기존 COCO 전체도 필요하면 기존 클래스와 학습 데이터를 함께 구성하고 클래스 번호를 일관되게 맞춘다. 추가 학습과 해당 가중치 검증은 미실시다.
