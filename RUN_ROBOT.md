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
