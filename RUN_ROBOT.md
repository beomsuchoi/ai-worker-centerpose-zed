# 로봇 Pick & Place 실행 순서 (박스 기준)

로봇 ZED 영상을 노트북에서 CenterPose로 처리하고, 물체 위치에 따라 왼팔 또는 오른팔 MoveL로 박스를 집습니다.
로봇 bringup이 먼저 떠 있어야 합니다.

## 터미널 준비

| 종류 | 여는 방법 | 매번 먼저 실행 |
|---|---|---|
| **컨테이너** (`admin@...`) | `isaac-ros activate` | 없음 (스크립트가 알아서 설정) |
| **호스트** (`beomsu@...`) | 일반 터미널 | 아래 두 줄 |

```bash
source ~/ai-worker_ws/zenoh_env.sh
source ~/ai-worker_ws/install/setup.bash
```

처음 한 번(새 노트북): README의 **'호스트 설정'**(ROS Jazzy, 의존 패키지, 빌드)을 먼저 합니다.
코드나 YAML을 고친 뒤 다시 빌드할 때:

```bash
cd ~/ai-worker_ws && source /opt/ros/jazzy/setup.bash
colcon build --symlink-install \
    --packages-up-to ffw_centerpose cyclo_motion_controller_ros ffw_task_ui ffw_description \
    ffw_bin_pick ffw_topdown_init ffw_topdown_pick
```

물류 상자 안 물체 집기(MoveIt)는 이 문서가 아니라 [`src/ffw_bin_pick/README.md`](src/ffw_bin_pick/README.md)의 순서를 따릅니다.
MoveL 컨트롤러(아래 3번)가 켜져 있으면 MoveIt 동작이 취소되므로 끄고 실행합니다.

## 실행 순서

ai worker bringup 실행 & zenoh 실행
```
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash

export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ROS_DOMAIN_ID=67

ros2 launch ffw_bringup ffw_sg2_follower_ai.launch.py
```

| # | 위치 | 명령 | 역할 |
|---|---|---|---|
| 1 | 컨테이너 | `cd /workspaces/isaac_ros-dev && src/zedm_centerpose_eval/scripts/run_robot.sh cereal_box 0.11` | CenterPose 검출 + depth 보정(`/centerpose/detections_depth`) + 화면 |
| 2 | 호스트 | `ros2 launch ffw_centerpose centerpose_initial_pose.launch.py` | 팔·리프트를 초기 자세로 (**팔이 움직임**) |
| 3 | 호스트 | `ros2 launch cyclo_motion_controller_ros ai_worker_controller.launch.py controller_type:=movel` | MoveL 컨트롤러 (2번이 끝난 뒤) |
| 4 | 호스트 | `ros2 launch ffw_centerpose centerpose_pointcloud.launch.py` | 점군·책상 평면·박스 마커 (RViz 확인용, 선택) |
| 5 | 호스트 | `ros2 launch ffw_centerpose centerpose_box.launch.py execute_motion:=true` | 박스 pick & place 노드 |
| 6 | 호스트 | `ros2 launch ffw_task_ui task_ui.launch.py` | 작업 UI: 시각화 + capture/execute/cancel 버튼 (서비스 호출 대신, 선택) |

## 실행 (호스트) *** 6번을 실행했다면 아래 service call 명령어 사용 X

```bash
ros2 service call /centerpose_box/capture std_srvs/srv/Trigger {}   # 목표 위치 확인
ros2 service call /centerpose_box/execute std_srvs/srv/Trigger {}   # 실행 (비상정지 스위치 준비)
ros2 service call /centerpose_box/cancel  std_srvs/srv/Trigger {}   # 중단
```

## CenterPose 대신 YOPO로 실행

YOPO(`ffw_yopo`)는 물병·박스·캔을 **한 번에** 추정해 `/yopo/detections_depth`로 냅니다(설치: README 'YOPO 최초 설치').
집는 노드에 `pose_backend:=yopo`를 주면 이 토픽을 받아 **자기 물체 종류만** 골라 씁니다. 나머지 순서는 위와 같고, 바뀌는 곳만 적습니다.

| # | 바뀌는 명령 | 설명 |
|---|---|---|
| 1 | 컨테이너: `cd /workspaces/isaac_ros-dev && ./scripts/run_pose.sh pose_backend:=yopo task_ui:=false` | CenterPose `run_robot.sh` 대신. 물체 종류 인자 없음 |
| 5 | `ros2 launch ffw_centerpose centerpose_box.launch.py pose_backend:=yopo execute_motion:=true` | 물병: `centerpose_bottle.launch.py pose_backend:=yopo ...` |
| 6 | `ros2 launch ffw_task_ui task_ui.launch.py image_topic:=/yopo/image_depth_visualized/compressed` | capture/execute 버튼이 있는 작업 UI에 YOPO 화면. (`pose_backend:=yopo`로 띄우는 UI는 좌표 확인 전용이라 버튼이 없음) |

물류 상자 집기(MoveIt): `ros2 launch ffw_bin_pick bin_pick_bringup.launch.py pose_backend:=yopo`.
노드 하나가 물병과 박스를 **같이** 집고(물체마다 그리퍼 닫힘·파지 깊이를 클래스별로 적용), 캔처럼 설정이 없는 물체는
충돌 물체로만 넣습니다. 한 종류만 집으려면 `object_type:=bottle`(다른 물체는 충돌 물체).

주의:
- **YOPO 설정은 보정 YAML 끝 `yopo:` 섹션에 따로 있고**, `pose_backend:=yopo`일 때만 위쪽 값을 덮어씁니다.
  - 위치: `/yopo/detections_depth`의 depth 보정된 물체 중심(`cuboid_center`).
  - **잡는 높이:** `grasp_z_source: measured`, 즉 `fixed_grasp_z`(0.824, 예전 낮은 테이블에서 맞춘 값) 대신 **물체 중심 높이**에서 잡습니다.
  - **놓는 높이:** `place_z_follows_grasp: true`. 놓는 자세들(place, 물병 상자 위)을 잡는 높이가 바뀐 만큼 같이 올리거나 내립니다.
    ROBOTIS가 집는 곳과 놓는 곳을 같은 테이블에서 맞췄기 때문입니다.
    놓는 곳이 집는 곳보다 낮으면(예: 바구니 바닥보다 낮은 테이블) 그만큼 위에서 놓습니다.
  - 오프셋(물병 `[0, 0, 0]`, 박스 왼팔 `[0, -0.03, 0]`/오른팔 `[0, 0.03, 0]`)은 **로봇에서 맞추지 않은 시작값**입니다.
    처음에는 `capture`의 목표 좌표를 실제 물체 위치와 비교한 뒤 `execute` 합니다.
- **경로 검사(`path_check: true`):** `capture` 때 손(과 잡은 물체)이 지나갈 직선 경로 전체를 현재 depth 영상에 겹쳐 봅니다.
  경로 안에 depth 점이 있으면(바구니 벽, 옆 물체, 테이블) 그 물체에 `BLOCKED (...)`가 붙고 `execute`가 거부합니다.
  - 노드 로그의 `path ...` 줄에서 단계별 충돌 점 수와 위치를 볼 수 있습니다.
  - 카메라에 보이는 것만 검사하고 손 크기는 대략값이라, **통과가 안전을 보장하지는 않습니다.**
- **바구니 안 물체는 이 노드로 못 집습니다.** 이 노드는 손을 **수평으로** 물체 옆에서 밀어 넣어 잡습니다(MoveL, 충돌 회피 없음).
  - 지금 장면은 바구니 테두리(≈1.06 m)가 물체 중심(≈1.05 m)보다 높습니다. 그래서 손이 벽을 지나가야 하고, 경로 검사가 모두 `BLOCKED`로 막습니다.
  - 바구니에서 집으려면 `ffw_bin_pick`(위에서 집기, MoveIt 충돌 회피)을 씁니다.
  - 이 노드로 하려면 물체를 바구니 밖 테이블에 서로 떨어뜨려 놓습니다.
- **박스 방향:** 이 노드는 박스의 얇은 쪽을 집도록 손을 박스 yaw만큼 돌려(최대 ±60°) **비스듬히** 들어갑니다.
  넓은 면이 로봇을 보게 놓으면(yaw ≈ ±60~90°) 손이 옆 물체 쪽에서 들어와 막히거나 덜 돌아간 채로 잡습니다.
  - 좁은 면이 로봇을 보게(yaw 0 근처) 놓습니다.
  - 노드는 YOPO 박스 축을 CenterPose 규약(Y 위, X = 긴 변)으로 맞춥니다.
    보정 때와 같은 방향(0도)으로 둔 박스의 `box_yaw`가 90도 근처로 나오면, `yopo:`의 `object_orientation_offset_xyzw`에 `[0, 0.7071, 0, 0.7071]`을 넣습니다.
- **`ffw_bin_pick`(바구니에서 위로 집기):**
  - 바구니 값은 2026-12-22 로봇 카메라로 잰 값입니다. 테이블 위 600×400 상자로, 안쪽 0.353×0.578 m, 테두리 1.055 m입니다.
    깊이는 직접 잰 10 cm(바닥 0.955 m)입니다.
    바구니 아래 테이블도 충돌 물체로 들어가 있습니다.
    **바구니나 로봇 위치가 바뀌면 다시 재야 합니다.**
  - 위치는 depth로 재고 기존 `grasp_offset_xyz`(x +5 cm)를 씁니다. 바구니·테이블 모델에도 같은 보정을 적용합니다.
  - YOPO는 depth 확인을 거친 `/yopo/detections_depth`를 씁니다. RGB 결과는 박스 두께와 물병 기울기가 틀려 빠졌습니다.
    capture는 최근 0.7초 중 물체가 가장 많이 잡힌 프레임을 씁니다.
  - 잡는 깊이(2026-12-22 실제 실행 후 조정): 손끝이 윗면에서 박스 4.5 cm, 물병 4 cm 아래까지 내려갑니다(전에는 2.5 / 2 cm).
    위 자세는 윗면 5 cm 위(전 8 cm)입니다. 들어 올릴 때는 물체 바닥이 테두리와 다른 물체보다 6 cm(전 3 cm) 위로 갈 때까지 올립니다.
    놓는 곳까지 그 높이로 옮긴 뒤 내려서, 바구니 벽 위를 지날 때 처지지 않습니다.
  - 놓는 곳은 바구니 옆 테이블 (0.42, ±0.45)입니다. 집은 높이보다 낮게 내리지 않으므로 몇 cm 위에서 놓을 수 있습니다.
  - **기울여 잡기:** 수직으로 내려가는 자세가 어느 리프트 높이에서도 안 되면, 그리퍼를 손가락이 닫히는 축으로 15°, 25°, 35° 기울여 다시 계획합니다.
    손가락은 같은 두 면을 잡고, 물체는 놓을 때까지 똑바로 서 있습니다. 로그에 `grasp yaw .. deg, tilted .. deg`가 나옵니다.
    - 가운데쯤 50° 돌아간 박스는 수직 자세의 IK 해가 양팔 모두 없습니다(오프라인 IK로 확인). 가짜 로봇 데모에서는 15° / 25° 기울여 집고 놓습니다.
      확인한 위치: 지난 실행 로그의 (0.594, -0.099), (0.533, -0.078), (0.582, -0.030).
    - 물병은 (0.607, 0.211)과 (0.565, -0.208)에서 수직으로, 더 먼 (0.68, 0.17)에서는 35° 기울여 집힙니다.
    - 박스를 x 0.70까지 밀면 기울여도 양팔 모두 안 닿습니다. 이런 경우 포기까지 계획만 약 35초 걸립니다.
    - `tilt_candidates_deg: []`이면 예전처럼 수직만 씁니다.
  - 확인(로봇 안 움직임): `ros2 launch ffw_bin_pick bin_pick_demo.launch.py`(가짜 로봇)
    또는 `calibration_file:=<yaml>`로 `virtual_test:` 물체 위치를 바꿔서 봅니다.
- 신발은 YOPO에 없습니다(물병·박스·캔만). 신발은 CenterPose로 실행합니다.

`capture` 결과의 x가 팔이 닿는 범위인지 먼저 확인한 뒤 `execute` 합니다.

## 다른 물체

| 물체 | 1번 인자 | 5번 launch | 서비스 |
|---|---|---|---|
| 박스 | `cereal_box 0.11` | `centerpose_box.launch.py` | `/centerpose_box/...` |
| 물병 | `bottle 0.21` | `centerpose_bottle.launch.py` | `/centerpose_bottle/...` |
| 신발 | `shoe 0.11` | `centerpose_shoe.launch.py` (**켜자마자 팔이 움직임**) | `/centerpose_shoe/...` |

1번의 모델과 5번의 노드가 같은 물체여야 합니다. 다르면 `capture`가 검출을 못 하거나 서비스가 `waiting` 상태로 멈춥니다.

## 주의

- **`max_grasp_x`는 함부로 키우지 않습니다.** 팔이 실제로 닿는 최대 x(높이 0.824m, 박스 잡는 자세 기준, URDF로 계산)는
  리프트 위치에 따라 다릅니다. 현재 초기 자세(리프트 -0.165)에서는 **약 0.62m**입니다.

  | 리프트 (`lift_joint`) | 박스 최대 x | 물병 최대 x |
  |---|---|---|
  | -0.165 (현재 초기 자세) | 0.62 m | 0.64 m |
  | -0.30 | 0.73 m | 0.75 m |
  | -0.50 (최저) | 0.80 m | 0.83 m |

  `max_grasp_x:=1.6`처럼 크게 주면 안전 검사가 사실상 꺼지고, 닿지 않는 목표로도 팔이 움직입니다.
  기본값(0.7)을 쓰고, 멀리 있으면 물체를 가까이 두는 것이 가장 안전합니다.
- **depth 보정 노드는 1번(`run_robot.sh`)이 이미 실행하며, pick & place에 꼭 필요합니다.**
  박스·물병·신발 노드는 보정 YAML의 `position_source: cuboid_center` 설정으로
  `/centerpose/detections_depth`(depth로 미터 단위를 맞춘 CenterPose 박스 중심)를 받아 잡을 위치를 정합니다.
  `depth_scale_node.py`를 따로 또 켜면 같은 노드가 두 개 떠서 결과가 중복되니 켜지 않습니다.
  예전 방식(중심 픽셀의 표면 depth + `<물체>_depth_center_offset`)으로 돌리려면 YAML에서
  `position_source: surface_depth`로 바꿉니다. 방식을 바꾸면 오프셋을 다시 맞춰야 합니다.
- **양팔:** 물체가 `arm_split_y`(보정 YAML, 기본 0.0)보다 왼쪽(y ≥)이면 왼팔, 오른쪽이면 오른팔이 잡고
  각자 쪽의 place/home 위치로 갑니다. `capture` 결과에 물체마다 `left arm` / `right arm`이 표시되니
  `execute` 전에 확인합니다. 물체가 여러 개면 화면 왼쪽부터 한 개씩 순서대로 처리합니다.
  - 오른팔 값은 YAML 끝의 `right_arm:` 섹션(없는 키는 왼팔과 공통)입니다. 지금 값은 왼팔 값을 로봇
    xz 평면에 대해 대칭시킨 **초기값**(URDF 상 오른팔 끝점은 왼팔의 정확한 거울상)이라, 실제 로봇에서
    오른쪽 place/home 위치를 교시하고 오프셋을 다시 맞춰야 합니다. 오른쪽 place 자리에 상자를 둡니다.
  - 한쪽 팔만 쓰려면 5번 launch에 `arm_mode:=left` 또는 `arm_mode:=right`를 붙입니다.
    오른팔 첫 테스트는 `arm_mode:=right`, 오른쪽 물체 하나로 합니다.
  - 신발 노드는 켜자마자 **사용하는 팔 모두**(기본: 왼팔 → 오른팔 순)를 startup → start 자세로 옮깁니다.
- 오프셋(`grasp_position_offset`), 고정 높이(`fixed_grasp_z`)는
  `src/ai_worker/ffw_centerpose/config/ffw_sg2_rev1_follower/centerpose_<물체>_calibration.yaml`에서 바꾸고,
  해당 노드(5번)만 재시작하면 반영됩니다.

## 자주 걸리는 것

| 증상 | 해결 |
|---|---|
| `Could not determine the type for the passed topic` | 그 터미널에서 두 줄 `source` 후 `ros2 daemon stop` |
| 서비스 호출이 `waiting...`에서 멈춤 | 5번 노드가 다른 물체이거나 꺼져 있음 |
| `refusing to move: captured x >= 0.70m` | 목표가 너무 멂. 물체를 로봇 쪽으로 당기기 (위 '주의' 참고) |
| ZED를 다시 꽂은 뒤 카메라가 안 열림 | 컨테이너 재시작: `docker stop isaac_ros_dev_container` 후 `isaac-ros activate` |
