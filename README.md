# ai-worker_ws: ZED M + Isaac ROS CenterPose

노트북에 ZED M을 직접 연결해 Isaac ROS CenterPose(사전학습 모델)의 6D 자세 추정 정확도를 평가하는 워크스페이스입니다.
AI Worker(ROBOTIS) 연동용 소스도 함께 받습니다.

- 검증 환경: Ubuntu 24.04, RTX 4070 Laptop, NVIDIA 드라이버 610.57, Isaac ROS 4.6 (Jazzy, Docker 모드), ZED SDK 5.2
- 사용법과 결과 해석: [`src/zedm_centerpose_eval/README.md`](src/zedm_centerpose_eval/README.md)

**ZED Mini로 YOPO를 사용하려면** 새 PC에서는 [사전 준비](#사전-준비-한-번)부터, 기존 CenterPose 환경에서는 [YOPO 최초 설치](#yopo-최초-설치)부터 진행합니다. 이미 설치했다면 [실행 명령](#centerpose와-yopo-선택-실행)만 사용합니다. 인식과 좌표 확인에는 로봇 팔이나 호스트의 로봇 제어 패키지가 필요 없습니다.

## 구성

| 경로 | 내용 |
|---|---|
| `setup.sh` | 새 노트북 1회 설정 (아래 '설치') |
| `ai_worker_ws.repos` | 외부 소스 (ai_worker `feature-centerpose`, cyclo_control, robotis_interfaces), 검증한 커밋으로 고정 |
| `patches/<저장소>/*.patch` | 외부 소스에 대한 이 저장소의 수정. `setup.sh`가 소스를 받은 뒤 자동 적용 (이미 적용돼 있으면 건너뜀) |
| `src/zedm_centerpose_eval/` | launch, 모델 준비, 축 오버레이, depth 거리 보정, 측정 스크립트 |
| `src/ffw_yopo/` | ZED Mini로 물병·박스·캔을 동시에 추정하고 3D 상자와 자세를 표시하는 ROS 2 패키지. [설치 및 실측 결과](src/ffw_yopo/README.md) |
| `src/ffw_task_ui/` | pick & place 작업 UI (Tkinter): CenterPose 화면 + `capture`/`execute`/`cancel` 버튼 |
| `src/ffw_bin_pick/` | 물류 상자 안 물체를 위에서 집어 꺼내기 (CenterPose + depth 윗면 + MoveIt, 양팔, 리프트 자동). 가짜 로봇 RViz 데모 포함. [README](src/ffw_bin_pick/README.md) |
| `src/ffw_topdown_init/` | 좌우 대칭 관찰(init) 자세를 로컬 URDF로 찾고 검사 (C++). 기본은 로봇에 명령 안 보냄. [README](src/ffw_topdown_init/README.md) |
| `src/ffw_topdown_pick/` | 위에서 수직 파지: 좌표 기반 경로 미리보기, 캡처 → 실행, `pick_x_offset`. [README](src/ffw_topdown_pick/README.md) |
| `docker/Dockerfile.centerpose`, `docker/Dockerfile.zed_centerpose` | Isaac ROS 이미지에 얹는 레이어 |
| `tools/gen_dockerfile_zed.sh` | `docker/Dockerfile.zed` 생성 (NVIDIA 원본 + NITROS 비활성화 패치) |
| `.isaac-ros-cli/config.yaml` | 이미지 레이어 키 (`zed`, `centerpose`, `zed_centerpose`) |
| `scripts/.isaac_ros_dev-dockerargs` | 컨테이너 마운트 (`${ISAAC_ROS_WS}/zed_settings`, `/dev`) |
| `isaac_setup.sh`, `zenoh_env.sh` | 로봇(AI Worker) Zenoh 연결용 |
| `RUN_ROBOT.md` | 로봇 pick & place 실행 순서 (터미널별 명령, 주의 사항) |
| `verify_axes/` | Isaac ROS 4.6 시각화 좌표축 버그 검증 자료 (재현 코드, 비교 이미지) |

저장소에 넣지 않는 것: 모델 파일(NGC에서 다운로드), TensorRT 엔진(GPU마다 다시 생성), 빌드 결과, ZED 캘리브레이션(SDK가 자동 다운로드), NVIDIA 라이선스 파일(`docker/Dockerfile.zed`는 생성).

## 사전 준비 (한 번)

1. **NVIDIA 드라이버** 610 이상 (CUDA 13.x). 설치 후 재부팅하고 `nvidia-smi`로 확인합니다.
2. **Docker** + 현재 사용자를 docker 그룹에 추가합니다(적용하려면 재로그인 또는 재부팅).
   ```bash
   sudo apt-get install -y docker.io docker-buildx git python3-vcstool
   sudo usermod -aG docker $USER
   ```
3. **NVIDIA Container Toolkit** ([설치 안내](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html))
   ```bash
   sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl restart docker
   ```

Isaac ROS CLI(`isaac-ros`)는 `setup.sh`가 없으면 설치합니다(apt 저장소 release-4.6).

## 설치

새 PC에서 CenterPose와 YOPO를 함께 쓰려면 아래 순서로 설치합니다. **YOPO만 사용할 경우** [모델과 엔진 생성을 생략하는 설치 절차](src/ffw_yopo/README.md#최초-설치)를 따르세요.

**`~/ai-worker_ws`에 받는 것을 권장합니다.** 기존 `~/.bashrc` 설정과 문서의 경로가 이 위치를 기준으로 되어 있습니다.

```bash
git clone --branch feature/yopo-multi-object \
  https://github.com/beomsuchoi/ai-worker-centerpose-zed.git ~/ai-worker_ws
cd ~/ai-worker_ws
./setup.sh                          # 전체: 모델 8종 x 2 백본 (다운로드 약 1.7GB, 엔진 생성 약 40분)
# MODELS="shoe bottle" ./setup.sh   # 일부 모델만
```

`setup.sh`가 하는 일:
1. 사전 조건 확인, Isaac ROS CLI 설치 및 Docker 모드 초기화
2. 외부 소스 받기 (`vcs import src < ai_worker_ws.repos`) + `patches/` 적용
3. `docker/Dockerfile.zed` 생성
4. ZED udev 규칙 설치 (sudo)
5. CenterPose ONNX 모델 다운로드 (NGC)
6. Isaac ROS 이미지 빌드 (`isaac-ros activate --build-local --build-only`, 처음에는 수십 분)
7. TensorRT 엔진 생성
8. `~/.bashrc`에 `ISAAC_ROS_WS` 추가

## YOPO 최초 설치

위의 `setup.sh`는 Isaac ROS 컨테이너와 ZED, CenterPose를 준비합니다. YOPO 모델과 Python 환경은 아래에서 따로 설치합니다. 인터넷 연결이 필요합니다. 시험 노트북에서 `isaac_ros_assets/yopo/`는 약 **6.6 GiB**를 사용했습니다. Docker 이미지와 설치 중 임시 파일을 위한 여유 공간은 별도로 확보하세요.

**1. Ubuntu 호스트에서 브랜치를 준비합니다.** 새 PC에서 위의 설치를 마쳤다면 새 터미널을 열고 2단계로 이동합니다. 기존 CenterPose 저장소를 사용한다면 작업 중인 변경 사항을 먼저 확인한 뒤 다음을 실행합니다.

```bash
cd ~/ai-worker_ws
git fetch origin
git switch feature/yopo-multi-object
git pull --ff-only origin feature/yopo-multi-object
```

**2. 호스트에서 기존 Isaac ROS 컨테이너에 들어갑니다.**

```bash
cd ~/ai-worker_ws
isaac-ros activate
```

**3. 컨테이너 안에서 가상환경과 작업 화면에 필요한 패키지를 설치하고 YOPO를 빌드합니다.**

```bash
cd /workspaces/isaac_ros-dev
sudo apt-get update
sudo apt-get install -y python3-venv python3-tk python3-pil python3-pil.imagetk
./src/ffw_yopo/scripts/install.sh
```

`install.sh`가 YOPO 공식 소스와 HouseCat6D Swin-L 가중치(약 892 MB)를 받고, 전용 가상환경에 Python 의존성을 설치합니다. GPU 인식을 확인한 뒤 `ffw_yopo`와 `ffw_task_ui`를 빌드합니다. 완료되면 같은 컨테이너에서 [YOPO를 실행](#centerpose와-yopo-선택-실행)하세요.

## 호스트 설정 (로봇 pick & place용, 직접 실행)

`setup.sh`는 컨테이너 쪽(ZED, CenterPose)만 준비합니다. 로봇을 움직이는 노드(MoveL 컨트롤러, `ffw_centerpose`, `ffw_task_ui`)는
**호스트**에서 돌기 때문에, 아래를 한 번 직접 해야 합니다. (`setup.sh`를 먼저 실행해 `src/`에 외부 소스와 패치가 들어와 있어야 함)

1. **ROS 2 Jazzy** ([설치 안내](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html), `ros-jazzy-desktop`)
2. **의존 패키지**
   ```bash
   sudo apt-get install -y ros-jazzy-rmw-zenoh-cpp ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
       ros-jazzy-pinocchio ros-jazzy-moveit ros-jazzy-dynamixel-interfaces python3-rosdep python3-colcon-common-extensions python3-pil.imagetk
   sudo rosdep init 2>/dev/null; rosdep update
   cd ~/ai-worker_ws && source /opt/ros/jazzy/setup.bash
   rosdep install --from-paths src/ai_worker src/cyclo_control src/robotis_interfaces src/ffw_task_ui \
       src/ffw_bin_pick src/ffw_topdown_init src/ffw_topdown_pick \
       --ignore-src -y --skip-keys "ament_python python3-pil.imagetk"
   ```
3. **빌드** (필요한 패키지만. `src/`의 ZED wrapper 등 컨테이너용 패키지는 빌드하지 않음)
   ```bash
   cd ~/ai-worker_ws && source /opt/ros/jazzy/setup.bash
   colcon build --symlink-install \
       --packages-up-to ffw_centerpose cyclo_motion_controller_ros ffw_task_ui ffw_description \
       ffw_bin_pick ffw_topdown_init ffw_topdown_pick
   ```
   빌드되는 패키지: `ffw_centerpose`, `ffw_description`, `ffw_moveit_config`, `ffw_task_ui`, `ffw_bin_pick`, `ffw_topdown_init`,
   `ffw_topdown_pick`, `cyclo_motion_controller_*` 4개, `osqp_eigen_vendor`, `robotis_interfaces`

그 다음 실행 순서는 [`RUN_ROBOT.md`](RUN_ROBOT.md)를 봅니다.

## 실행

```bash
isaac-ros activate                                   # 컨테이너 진입 (이미 실행 중이면 attach)
cd /workspaces/isaac_ros-dev
src/zedm_centerpose_eval/scripts/run_model.sh shoe 0.11        # 신발, DLA34, 높이 0.11m
src/zedm_centerpose_eval/scripts/run_model.sh bottle 0.21 fan  # 물병, FAN-small
```

자세한 인자, 정확도 측정, depth 거리 보정은 [`src/zedm_centerpose_eval/README.md`](src/zedm_centerpose_eval/README.md)를 보세요.

### CenterPose와 YOPO 선택 실행

**YOPO는 기본으로 AI Worker bringup이 발행하는 ZED 영상을 구독합니다.** 로봇에서 bringup과 Zenoh를 먼저 실행하세요. YOPO는 노트북의 ZED 드라이버를 시작하지 않습니다.

호스트에서 컨테이너에 들어갑니다. 이미 컨테이너 안이라면 이 단계는 건너뜁니다.

```bash
cd ~/ai-worker_ws
isaac-ros activate
```

[최초 설치](#yopo-최초-설치)를 마친 뒤 컨테이너에서 다음 명령으로 YOPO와 작업 화면을 엽니다. 스크립트가 [Zenoh 설정](zenoh_env.sh)을 불러옵니다. `DISPLAY=:0`은 시험 노트북의 화면입니다.

```bash
cd /workspaces/isaac_ros-dev
DISPLAY=:0 ./scripts/run_pose.sh pose_backend:=yopo
```

다른 작업 노드가 실행 중일 때는 [압축 영상으로 분리 시험](src/ffw_yopo/README.md#ai-worker-압축-영상으로-분리-시험)을 권장합니다. 위 명령에 `compressed_input:=true preview_only:=true`를 붙이면 보정 좌표를 `/yopo_test_view/detections_depth`로 발행합니다.

노트북에 ZED Mini를 직접 연결해 드라이버도 함께 시작하려면 위 명령에 `camera_source:=local`을 추가합니다.

```bash
DISPLAY=:0 ./scripts/run_pose.sh pose_backend:=yopo camera_source:=local
```

YOPO는 물병·박스·캔 종류를 지정하지 않아도 한 번에 추론합니다. `Capture coordinates`로 화면과 좌표를 함께 고정한 뒤 표에서 물체 한 개를 선택합니다. `Resume live`로 돌아가면 선택이 해제됩니다. 이 화면은 좌표 확인용이며 로봇에 명령을 보내지 않습니다.

CenterPose의 기본값은 기존과 같습니다. YOPO를 종료한 뒤 로봇 영상에는 `camera_source:=robot`을 지정하고, 노트북에 직접 연결한 ZED Mini에는 아래 명령을 사용합니다.

```bash
DISPLAY=:0 ./scripts/run_pose.sh pose_backend:=centerpose bottle 0.21
```

노트북 화면에 실시간 3D 박스, 중심, 축, 위치와 회전이 표시됩니다. Ctrl+C로 종료합니다. YOPO는 같은 컨테이너의 다른 터미널에서 `./src/ffw_yopo/scripts/live.sh stop`으로 종료할 수도 있습니다.

RGB 추정은 `/yopo/detections`, 깊이 보정을 통과한 결과는 `/yopo/detections_depth`로 발행합니다. `/yopo/image_depth_visualized`에서 `RGB`로 표시된 물체는 깊이 보정을 통과하지 못한 경우입니다. [YOPO 실행 옵션과 검증 범위](src/ffw_yopo/README.md)를 참고하세요.

## 외부 소스 수정 (patches)

| 패치 | 내용 |
|---|---|
| `ai_worker/0001-ffw-centerpose-local-changes.patch` | ROBOTIS `ffw_centerpose`에 대한 이 환경의 수정 전체:<br>• `position_source` 설정 추가 (`pick_place_base.py`): `cuboid_center`면 depth로 미터 단위를 맞춘 CenterPose 박스 중심(`/centerpose/detections_depth`, `depth_scale_node.py` 출력)으로 잡을 위치를 정하고, `surface_depth`면 예전처럼 중심 픽셀의 표면 depth + `<물체>_depth_center_offset`을 씀. 세 물체 모두 `cuboid_center`로 설정<br>• 물병에 `bottle_depth_center_offset: 0.0175` 추가 (`surface_depth`일 때만 사용)<br>• 실제 로봇에서 맞춘 `grasp_position_offset` (물병 `[-3.0, 0, 0]`, 박스 `[0.0, -0.03, 0]`, 신발 `[0.03, -0.02, 0]`)<br>• 박스 그리퍼 닫힘 0.57 → 0.75<br>• launch의 `detections_topic` 기본값을 비워 `position_source`에 맞게 자동 선택<br>• 양팔 제어 (`pick_place_base.py`): 물체 y ≥ `arm_split_y`면 왼팔, 아니면 오른팔(`/r_goal_move`, 오른쪽 그리퍼 궤적). 팔별 보정은 YAML의 `right_arm:` 섹션(왼팔 값을 거울 대칭한 초기값). launch `arm_mode:=auto/left/right` |

`src/ai_worker`에서 고친 내용을 저장소에 반영하려면 패치를 다시 만듭니다.
```bash
git -C src/ai_worker diff > patches/ai_worker/0001-ffw-centerpose-local-changes.patch
```

## 알려진 문제와 해결

| 증상 | 원인과 해결 |
|---|---|
| `lsusb`에 `2b03:f681 HID`만 보이고 영상이 안 나옴 | 카메라 쪽 USB-C 커넥터를 뒤집어 다시 꽂고, USB 3.0 포트에 직접 연결 |
| ZED를 다시 꽂은 뒤 `CAMERA STREAM FAILED TO START` / `MCU ... Permissions denied` | 컨테이너가 새 장치 노드를 못 봄. `scripts/.isaac_ros_dev-dockerargs`의 `-v /dev:/dev`로 해결됨. 이 설정 전에 만든 컨테이너는 한 번 재시작 (`docker stop isaac_ros_dev_container` 후 `isaac-ros activate`) |
| zed_components 빌드 실패 (`nitros_type_view.hpp: No such file`) | Isaac ROS 4.6 NITROS 패키지 문제. `tools/gen_dockerfile_zed.sh`가 NITROS 연동을 끄고 빌드하도록 패치 |
| 시각화 좌표축이 튀거나 안 보임 | Isaac ROS 4.6 `CenterPoseVisualizer` 축 그리기 버그. `axes_overlay.py`로 대체 (`verify_axes/` 참고) |
| `libnvcuvid.so.1` 없음 | 컨테이너에 `NVIDIA_DRIVER_CAPABILITIES=all` 필요 (`isaac-ros activate`는 자동 설정) |
