# ffw_bin_pick: 물류 상자 안 물체를 위에서 집어 꺼내기 (CenterPose + MoveIt)

열린 물류 상자 안에 **서 있는** 물병·작은 상자를 CenterPose 6-DoF 검출로 찾아서,
MoveIt으로 위에서 수직으로 집어 상자 밖으로 꺼냅니다.

```
① 상자 위 (OMPL)  →  ② 수직 하강 (Pilz LIN)  →  ③ 그리퍼 닫기 + 물체를 그리퍼에 부착
→  ④ 물체 바닥이 테두리를 넘을 때까지 수직 상승 (LIN, 물체까지 충돌 검사)
→  ⑤ 놓을 위치 위 (OMPL) → 내려놓기 (LIN) → 열기 → 부착 해제 → 위로 (LIN) → 준비 자세
```

- 위치·높이 (`position_source: depth_top`, 기본): CenterPose 박스를 화면에 투영한 영역에서 depth 점을 모아
  **물체 윗면 높이와 윗면 중심 xy**를 직접 잼 (CenterPose의 3D 크기·거리 추정은 상자 안에서 21 cm 물체를 0.18~0.30 m로
  흔들리게 추정해 파지가 수 cm 빗나갔음). CenterPose는 영역과 방향(yaw)만 씀. 남는 일정한 오차는 팔별 `grasp_offset_xyz`로 보정
- 그리퍼 yaw: 박스는 짧은 변을 잡도록 자세에서 계산, 물병은 후보 yaw를 차례로 시도
- 팔: 물체 y ≥ `arm_split_y`면 왼팔, 아니면 오른팔 (`ffw_centerpose` 공통 클래스 재사용)
- 충돌: 상자(바닥+벽 4개, YAML), 같이 검출된 다른 물체(박스), 선택하면 포인트클라우드 octomap

## 도달 범위, 리프트 자동 제어 (실제 로봇 모델로 계산)

상자 높이(바닥→테두리) 0.88 m, 안쪽 깊이 9.5 cm. 초기 자세는 **팔 접고 리프트 -0.05**, 머리 0.69 (카메라는 박스 윗면을 x 0.36 m부터 봄).

물체마다 지금 리프트 높이에서 위에서 집는 경로를 먼저 계획하고, 안 되면 `lift_candidates`(0.0, -0.10 … -0.25, 가까운 순)로
다시 계획합니다. 되는 높이가 있으면 **팔을 접은 채 리프트를 그 높이로 옮긴 뒤**(충돌 검사) 집고, 놓은 뒤 원래 높이로 되돌립니다.
가운데(±12 cm) 물체를 한 팔이 못 잡으면 다른 팔로 다시 계획합니다(이때까지는 아무것도 안 움직임).

박스(높이 11 cm), 가짜 로봇 + MoveIt으로 확인한 결과 (팔 / 쓴 리프트 높이):

| x \ y | +0.20 | +0.10 | 0 | -0.10 | -0.20 |
|---|---|---|---|---|---|
| 0.36~0.40 | 왼 -0.05 | 왼 -0.05 | 왼 -0.05 | 오 -0.05 | 오 -0.05 |
| 0.44 | 왼 -0.05 | 왼 -0.05 | 왼 **-0.10** | 오 -0.05 | 오 -0.05 |
| 0.48 | 왼 -0.05 | 왼 -0.05 | 왼 **-0.15** | 오 -0.05 | 오 -0.05 |
| 0.52 | 안 됨 | 왼 **-0.20** | 안 됨 | 오 **-0.20** | 안 됨 |

수직 하강·상승은 MoveIt `compute_cartesian_path`(5 mm마다 IK를 이어서 풂)로 먼저 계획하고, 안 되면 Pilz LIN을 씁니다.

모든 리프트 높이에서 수직 자세가 안 되면 `tilt_candidates_deg`(15, 25, 35°)만큼 그리퍼를 손가락이 닫히는 축으로 기울여
같은 순서로 다시 계획합니다. 이때 손가락 방향으로 내려가고 똑바로 올라오며, 놓을 때도 같은 기울기라서 물체는 똑바로 섭니다.
예를 들어 50° 돌아간 박스가 가운데 근처에 있으면 수직 자세로는 어느 팔도 닿지 않아서, 기울여 잡아야 합니다.

## 시뮬레이션 데모 (RViz로 보기)

로봇 없이 가짜 AI Worker로 **초기 자세 → 가상 물체 집기 → 들어 올리기 → 옆에 놓기 → 접힌 자세 복귀**를
RViz에서 봅니다. zenoh_env.sh를 source하지 않은 새 터미널에서:

```bash
source /opt/ros/jazzy/setup.bash && source ~/ai-worker_ws/install/setup.bash
export ROS_DOMAIN_ID=99
ros2 launch ffw_bin_pick bin_pick_demo.launch.py                  # 왼팔 (가운데 물체)
ros2 launch ffw_bin_pick bin_pick_demo.launch.py arm_mode:=right  # 오른팔
ros2 service call /bin_pick/test_virtual std_srvs/srv/Trigger {}  # 끝난 뒤 다시 보기 (같은 터미널 설정)
```

RViz의 MotionPlanning 화면에 로봇, 가상 상자(초록 상자 벽), 집는 순간 그리퍼에 붙는 물체가 보입니다.
Zenoh 환경이거나 도메인 67이면 시작을 거부합니다(실제 로봇과 섞이지 않게).

## 가상 물체 테스트 (실제 로봇, 카메라·물체 없이)

정면 가운데(x 0.42, y 0)에 높이 11 cm 박스가 상자(0.88 m) 안에 서 있다고 가정하고 실제 로봇으로 집기 동작만 확인합니다.
그리퍼는 빈 공기를 잡습니다. 설정: `bin_pick_calibration.yaml`의 `virtual_test:`.

```bash
ros2 launch ffw_bin_pick bin_pick_initial_pose.launch.py          # 왼팔 접기 → 오른팔 접기 → 리프트 -0.05·머리
ros2 launch ffw_bin_pick bin_pick_bringup.launch.py                # 계획만 (execute_motion:=false)
ros2 service call /bin_pick/test_virtual std_srvs/srv/Trigger {}  # RViz에 경로 표시
# 확인 후: bringup을 execute_motion:=true 로 다시 띄우고 같은 서비스 호출 → 실제로 움직임
```

초기 자세는 `initial_pose` 노드가 왼팔 → 오른팔 → 리프트·머리 순서로, 명령 토픽 연결과 도착을 확인하며 진행합니다
(ROBOTIS 실행기는 명령을 한 번만 보내고 허용오차 0.1이라 작은 이동은 전달 전에 끝나 버릴 수 있음).

## 실행 (로봇)

MoveL 컨트롤러(`ai_worker_controller.launch.py controller_type:=movel`)는 **켜지 않습니다**.
MoveIt이 `arm_l/r_controller`의 action으로 궤적을 보내고, 그리퍼도 같은 action에 그리퍼 조인트만
보냅니다. 다른 노드가 `/leader/joint_trajectory_command_broadcaster_*` 토픽에 명령을 보내면
컨트롤러가 진행 중인 MoveIt 궤적을 취소합니다.

호스트 터미널은 매번 `source ~/ai-worker_ws/zenoh_env.sh && source ~/ai-worker_ws/install/setup.bash`.

| # | 위치 | 명령 | 비고 |
|---|---|---|---|
| 1 | 컨테이너 | `src/zedm_centerpose_eval/scripts/run_robot.sh cereal_box 0.11` | 물병: `bottle 0.21`. depth 보정 포함 |
| 2 | 호스트 | `ros2 launch ffw_bin_pick bin_pick_initial_pose.launch.py` | **로봇이 움직임**: 왼팔 접기 → 오른팔 접기 → 리프트 -0.05·머리. 끝나면 자동 종료 |
| 3 | 호스트 | `ros2 launch ffw_bin_pick bin_pick_bringup.launch.py object_type:=box` | move_group + RViz + 노드. 물병: `object_type:=bottle` |
| 3' | 호스트 | `ros2 launch ffw_bin_pick bin_pick_bringup.launch.py pose_backend:=yopo` | YOPO(`ffw_yopo`)를 쓸 때: 노드 하나가 물병·박스를 함께 집음(클래스별 설정). 캔 등 `objects:`에 없는 종류는 충돌 물체로만. 한 종류만: `object_type:=bottle` |

```bash
ros2 service call /bin_pick/capture std_srvs/srv/Trigger {}   # 물체별 팔/파지 높이, 못 잡는 이유
ros2 service call /bin_pick/plan    std_srvs/srv/Trigger {}   # 계획만: RViz에 경로 표시 (움직이지 않음)
```

RViz에서 경로를 확인한 뒤 3번을 `execute_motion:=true`로 다시 띄우고:

```bash
ros2 service call /bin_pick/capture std_srvs/srv/Trigger {}
ros2 service call /bin_pick/execute std_srvs/srv/Trigger {}   # 비상정지 스위치 준비
ros2 service call /bin_pick/cancel  std_srvs/srv/Trigger {}
```

처음에는 `arm_mode:=left`로 물체 하나만 넣고 해 봅니다.

## 로봇 없이 리허설 (가짜 로봇)

실제 로봇 네트워크와 섞이지 않도록 **zenoh_env.sh를 source하지 않은 새 터미널**에서, 도메인을 따로 둡니다
(Zenoh나 도메인 67이면 시뮬레이션이 시작을 거부합니다).

```bash
source /opt/ros/jazzy/setup.bash && source ~/ai-worker_ws/install/setup.bash
export ROS_DOMAIN_ID=99
ros2 launch ffw_bin_pick bin_pick_sim.launch.py              # 가짜 AI Worker + robot_state_publisher
ros2 launch ffw_bin_pick bin_pick_initial_pose.launch.py     # (다른 터미널, 같은 설정)
ros2 launch ffw_bin_pick bin_pick_bringup.launch.py execute_motion:=true
```

한 번에 보려면 위의 `bin_pick_demo.launch.py`를 씁니다(이 세 개 + RViz + 자동 실행).

## 포인트클라우드 회피 (선택)

```bash
sudo apt install ros-jazzy-moveit-ros-perception      # octomap 플러그인
ros2 launch ffw_centerpose centerpose_pointcloud.launch.py   # /centerpose/cloud_cropped
ros2 launch ffw_bin_pick bin_pick_moveit.launch.py use_octomap:=true
ros2 launch ffw_bin_pick bin_pick.launch.py obstacle_cloud_input:=/centerpose/cloud_cropped
```

노드가 클라우드를 base_link로 옮기면서 **지금 잡으려는 물체 영역을 지워서** `/bin_pick/obstacle_cloud`로
보냅니다(그대로 두면 계획기가 잡을 물체를 장애물로 봄). 카메라에 안 보이는 벽은 octomap에 비어 있으므로
상자 자체는 항상 YAML 모델로도 넣습니다.

## 보정 (`config/bin_pick_calibration.yaml`)

| 키 | 내용 |
|---|---|
| `tote_center_xy`, `tote_yaw_deg`, `tote_inner_size` | **TODO 실측**. 상자 안쪽 중심·방향·크기 |
| `tote_rim_z` 0.88, `tote_depth` 0.095 | 실측값 (바닥→테두리, 테두리→안쪽 바닥) |
| `objects.<box/bottle>.grasp_depth` | 물체 윗면에서 손끝을 얼마나 내릴지 (박스 0.045, 물병 0.04) |
| `approach_clearance`, `lift_clearance` | 위 자세 높이(윗면 위 0.05), 꺼낼 때 물체 바닥을 테두리·다른 물체보다 얼마나 올릴지(0.06). 놓는 곳까지 그 높이로 이동 |
| `tilt_candidates_deg` | 수직이 안 될 때 시도할 기울기(닫히는 축 기준, 15/25/35). `[]` = 수직만 |
| `place_hover_xyz`, `place_lower_distance` | **TODO 교시**. 꺼낸 물체 놓을 곳 (팔별, `right_arm:`) |
| `ready_joints` | 끝나고 돌아갈 자세 (centerpose 초기 자세) |

수정 후 `colcon build --packages-select ffw_bin_pick`, 3번 재시작.

## 알아 둘 것

- `ffw_moveit_config`의 KDL IK 제한 시간(5 ms)은 낮은 위치의 수직 자세에서 자주 실패해서,
  `bin_pick_moveit.launch.py`가 50 ms로 늘립니다. 하강 계획이 실패하면 상자 위 자세를 다시 뽑아 3번까지,
  그다음 yaw 후보로 넘어갑니다.
- move_group 시작 시 `Semantic description is not specified for the same robot as the URDF`와
  SRDF의 없는 링크(`camera_head_link`, `gripper_*_hx2_*` 등) 경고가 나옵니다. `ffw_moveit_config`의 SRDF가
  여러 모델용이라 생기는 것이고, 계획·충돌 검사는 정상 동작했습니다.

그리퍼 기하(`grasp.py`, URDF 충돌 메시로 측정): 손가락은 끝점 프레임 −Z 방향, ±Y로 닫힘.
벌린 손끝은 끝점 원점보다 2.0 cm 위, 닫으면 0.8 cm 아래까지 내려옴, 최대 벌림 10.6 cm.
