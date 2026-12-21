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
| `src/ffw_bin_pick/` | 물류 상자 안 물체를 위에서 집어 꺼내기 (CenterPose/YOPO + depth 윗면 + MoveIt, 양팔, 리프트 자동, 닿지 않으면 기울여 잡기). 가짜 로봇 RViz 데모 포함. [README](src/ffw_bin_pick/README.md), [오차 범위와 한계점](#바구니-집기-오차-범위와-한계점-ffw_bin_pick--yopo-2026-12-22) |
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

## 바구니 집기 오차 범위와 한계점 (`ffw_bin_pick` + YOPO, 2026-12-22)

테이블 위 600×400 바구니에서 위로 집는 구성(`ffw_bin_pick`, `pose_backend:=yopo`)을 정리했습니다. 근거는 다음과 같습니다.
- 실제 로봇 실행 로그 3회(2026-12-22 01:50, 01:53, 02:34)
- 로봇 카메라로 잰 바구니 값
- 가짜 로봇 데모와 오프라인 IK 계산

실행 방법은 [`RUN_ROBOT.md`](RUN_ROBOT.md)와 [`src/ffw_bin_pick/README.md`](src/ffw_bin_pick/README.md)를 보세요.

> **줄자로 잰 실제 위치와 비교한 적은 아직 없습니다.** 아래 오차는 반복성(물체를 움직이지 않고 여러 번 capture했을 때의 흔들림)과 실제 집기 결과에서 추정한 값입니다. 절대 정확도는 아직 모릅니다.

### 실제 로봇 결과

| 실행 | 결과 | 비고 |
|---|---|---|
| 01:50 | 0/3 | 박스(긴 변 약 50°)와 먼 물병(팔 기준 x 0.65)에 팔이 닿지 않음. 오른쪽 물병은 위로 이동 중 컨트롤러가 실행을 거부함(`CONTROL_FAILED`, 다시 계획해도 같음) |
| 01:53 | 2/3 | 물병 2개 성공. 박스는 팔이 닿지 않음 |
| 02:34 (기울여 잡기 추가 후) | 3/3 | 박스는 25° 기울여 리프트 -0.10에서 집음. 계획에 52초 걸림. 물병 2개는 수직 |

"성공"은 로그상 모든 동작이 끝났다는 뜻입니다. 노드는 물체를 실제로 쥐었는지 확인하지 않습니다.

### 오차 범위

인식 (YOPO `/yopo/detections_depth` + depth 윗면):

| 항목 | 값 | 근거 |
|---|---|---|
| 위치 흔들림 (물체 고정, 연속 capture) | 물병 1~10 mm, 박스 x 9 mm / y 4 mm | 9초 동안 5번 capture |
| 박스, 손가락이 닫히는 방향 | 5 mm | 위 데이터를 박스 방향으로 나눠 계산 |
| 박스, 긴 변 방향 | 최대 2.9 cm | 손가락이 긴 변을 따라 미끄러지는 방향이라 잡는 데는 거의 영향 없음 |
| 윗면 높이 흔들림 | 박스 1~6 mm, 물병 3~11 mm | 물병 뚜껑은 depth 점이 250~700개로 적음 |
| 박스 방향(yaw) | 45~52° (±3°) | 같은 박스, 연속 capture |
| 폭(w) | 물병 3.9~6.8 cm, 박스 6.6~7.6 cm | 그리퍼에 들어가는지 확인할 때만 씀 |
| 기울기 | 서 있는 물체도 4~12° | 잡음으로 보고 무시하고, 25°를 넘으면 거부 |
| 프레임 누락 | 약 3% | 5번 중 1번 박스가 빠진 기록이 있음. capture는 최근 0.7초 중 가장 많이 잡힌 프레임을 씀 |

보정과 바구니 모델:

| 항목 | 값 | 비고 |
|---|---|---|
| 카메라→팔 보정 | x +5 cm (`grasp_offset_xyz`) | 2026-12-18 실험값. 원인(카메라 TF 등)은 확인하지 못함. 머리 각도나 카메라 장착이 바뀌면 다시 맞춰야 함 |
| 바구니 테두리 높이 | 1.046~1.058 m (±0.6 cm) | depth로 측정 |
| 바구니 깊이 | 10 cm | 줄자 실측 |
| 바구니 중심·안쪽 크기 | 미검증 | depth와 RGB 경계로 잼 |
| 테이블 높이 | 측정 불가 (0.945 m로 가정) | 놓을 때 몇 cm 위에서 떨어질 수 있음 |

허용 오차 (그리퍼 기준):
- 손가락은 10.6 cm까지 벌어집니다. 위치가 아래 여유보다 더 틀리면 손가락이 물체 윗면에 닿습니다.
  - 박스(약 7.5 cm): 좌우 여유 약 1.5 cm
  - 물병(약 6.5 cm): 좌우 여유 약 2 cm
- 잡는 깊이(박스 4.5 cm, 물병 4 cm)에서 손바닥과 물체 윗면 사이 여유는 박스 1 cm, 물병 1.5 cm입니다.
  - 윗면 높이가 이만큼 틀리면 손바닥이 물체에 닿습니다.
  - 물병 윗면은 반복 측정에서 최대 1.1 cm 흔들려 여유가 빠듯합니다.

### 한계점

팔이 닿는 범위:
- 수직으로 집을 때 가운데(y≈0)는 x 약 0.53까지, 양옆(|y|≈0.2)은 약 0.61까지 닿습니다(팔 기준 좌표, 보정 포함).
- 수직 자세가 안 되면 그리퍼를 15°, 25°, 35° 기울여 다시 계획합니다(`tilt_candidates_deg`).
  - 물병은 x 0.68까지 닿습니다(데모).
  - 박스는 x 0.70이면 양팔 모두 닿지 않습니다.
  - 긴 변이 약 50° 돌아간 박스는 바구니 가운데 근처에서 수직 자세의 해가 없어 기울여서만 집힙니다.
- 계획 시간이 깁니다.
  - 기울인 자세까지 가면 최대 약 1분 걸립니다.
  - 아예 닿지 않으면 팔마다 약 35초 뒤에 포기합니다.
- 리프트는 시작 높이(-0.05)에서 5 cm만 더 올라갑니다(관절 상한 0.0).

인식:
- YOPO는 물병, 박스, 캔만 알아봅니다. 신발은 CenterPose로 실행합니다.
- 바구니 안쪽(검정)과 테이블(흰색)은 ZED depth가 거의 없어서, 바구니 바닥을 카메라로 잴 수 없습니다.
- 투명하거나 반사가 심한 물체는 depth가 비거나 틀릴 수 있습니다.
- 로봇 카메라가 672×376이라 멀리 있는 물병 뚜껑은 depth 점이 적습니다.
- 서 있는 물체만 집습니다. 누워 있거나 겹친 물체는 다루지 않습니다.

안전과 동작:
- 충돌 지도(octomap)가 기본으로 꺼져 있습니다(`use_octomap:=false`).
  - 계획기는 YAML의 바구니·테이블과 YOPO가 찾은 물체만 압니다.
  - 그 밖의 물건이나 사람 손은 보지 못합니다.
- 잡았는지 확인하지 않습니다. 놓쳐도 그대로 놓는 곳까지 이동합니다.
- 놓는 자리는 팔마다 한 곳(`place_hover_xyz`)이고, 놓은 물체를 기억하지 않습니다.
  - 앞서 놓은 물체를 치우지 않으면 다음 물체가 그 위로 내려갑니다.
- 기울여 잡기는 실제 로봇에서 한 번(02:34, 박스 25°)만 실행됐습니다.

검증 방법:
- 가짜 로봇 데모에는 물리가 없습니다. 경로가 되는지만 보여주고, 실제로 쥐어지는지는 모릅니다.
- 오프라인 IK 계산은 충돌을 보지 않습니다.
- 바구니, 로봇, 머리 각도가 바뀌면 바구니 값과 +5 cm 보정을 다시 재야 합니다.

`ffw_centerpose`(옆에서 수평으로 집기)의 한계:
- 바구니 안 물체는 집을 수 없습니다.
- 경로 검사(`path_check`)는 카메라에 보이는 것만 확인합니다.

절대 정확도를 재려면, 박스 하나를 줄자로 위치를 잰 자리에 두고 capture 값과 비교합니다. 이 비교는 토픽만 읽으므로 로봇을 움직이지 않습니다.

## 외부 소스 수정 (patches)

| 패치 | 내용 |
|---|---|
| `ai_worker/0001-ffw-centerpose-local-changes.patch` | ROBOTIS `ffw_centerpose`에 대한 이 환경의 수정 전체:<br>• `position_source` 설정 추가 (`pick_place_base.py`): `cuboid_center`면 depth로 미터 단위를 맞춘 CenterPose 박스 중심(`/centerpose/detections_depth`, `depth_scale_node.py` 출력)으로 잡을 위치를 정하고, `surface_depth`면 예전처럼 중심 픽셀의 표면 depth + `<물체>_depth_center_offset`을 씀. 세 물체 모두 `cuboid_center`로 설정<br>• 물병에 `bottle_depth_center_offset: 0.0175` 추가 (`surface_depth`일 때만 사용)<br>• 실제 로봇에서 맞춘 `grasp_position_offset` (물병 `[-3.0, 0, 0]`, 박스 `[0.0, -0.03, 0]`, 신발 `[0.03, -0.02, 0]`)<br>• 박스 그리퍼 닫힘 0.57 → 0.75<br>• launch의 `detections_topic` 기본값을 비워 `position_source`에 맞게 자동 선택<br>• 양팔 제어 (`pick_place_base.py`): 물체 y ≥ `arm_split_y`면 왼팔, 아니면 오른팔(`/r_goal_move`, 오른쪽 그리퍼 궤적). 팔별 보정은 YAML의 `right_arm:` 섹션(왼팔 값을 거울 대칭한 초기값). launch `arm_mode:=auto/left/right`<br>• YOPO 입력 (`pick_place_base.py`): launch `pose_backend:=yopo`면 `/yopo/detections_depth`(모든 클래스)를 받아 노드의 클래스만 사용. 보정 YAML의 `yopo:` 섹션이 CenterPose용 값을 덮어씀. 박스는 YOPO 축을 CenterPose 규약(X = 긴 변)으로 맞춤<br>• 잡는 높이·경로 검사 (`pick_place_base.py`, YAML 설정, YOPO 섹션에서 켬): `grasp_z_source: measured`면 고정 높이 대신 물체 중심 높이에서 잡고, `place_z_follows_grasp`면 놓는 자세도 그만큼 옮김. `path_check`면 capture 때 손이 지나갈 MoveL 직선 경로를 depth와 겹쳐 보고, 막히면 `BLOCKED` 표시 후 execute 거부 |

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
