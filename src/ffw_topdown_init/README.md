# ffw_topdown_init

SG2의 좌우 대칭 관찰 자세를 로컬 URDF로 검사해 출력하는 ROS 2 노드입니다.
기본 설정에서는 로봇에 명령을 보내지 않습니다. execute_motion:=true는 실제로 움직입니다.

```bash
cd ~/ai-worker_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_DOMAIN_ID=199 ros2 run ffw_topdown_init find_init
```

## 기본 관찰 자세

- 리프트는 최고점 0 m, 머리는 아래쪽 한계 0.6951 rad, 좌우 회전 0 rad입니다.
- 양손의 TCP 목표는 base_link 기준 [0.46, ±0.47, 1.17] m입니다. 양손 간격은 94 cm입니다. 양팔 1번은 −90°, 6번은 +60°입니다. 양손을 열고 그리퍼의 로컬 +X축을 바닥으로 향합니다.
- config/scene.yaml의 park_left는 왼팔 1~7번 관절의 라디안 값입니다. 오른팔은 2·3·5·7번만 부호를 반전합니다.
- 팔, 손목 카메라와 그리퍼의 충돌 형상이 y = ±0.13 m 영역에 들어오지 않도록 0.02 m 여유를 검사합니다.
  두 카메라 원점과 바구니가 모두 이 영역 안에 있으므로 이들 사이의 선분도 영역 안에 있습니다.
  실제 렌즈 시야각, 케이블과 미등록 장애물은 검사하지 않습니다.

## 선택적 수직 파지 분석

위 실행 명령 끝에 `--ros-args -p check_grasp:=true`를 붙이면 관찰 자세 출력 뒤 한 팔씩 수직 하강 후보를 검색합니다.
관찰 자세에서 물체 위로 이동하는 구간과 그리퍼 닫기, 물체 들기는 평가하지 않습니다.
파지 후보가 없어도 이미 출력된 관찰 자세와 구분됩니다. 이 경우 종료 코드는 2입니다.
상단 0.880 m, 깊이 0.098 m, 바닥 0.782 m입니다. 외곽 폭 0.26 m에 벽 두께를 각 0.01 m로 가정했습니다.
전후 치수와 위치, 물체 크기와 방향은 예시입니다. 실측값을 입력한 뒤 measured를 true로 바꾸세요.

## 현재 자세에서 init으로 복귀

브링업은 켜 두세요. 홈 자세로 초기화하거나 브링업을 다시 시작할 필요가 없습니다.
로봇과 동일한 ROS 환경에서 실행합니다. 기본 실행은 이전과 같이 목표 자세만 출력합니다.

현재 관절 상태를 읽고 경로만 계산하려면 다음 명령을 사용하세요. 이 모드에서는 제어 토픽을 발행하지 않습니다.

```bash
ros2 run ffw_topdown_init find_init --ros-args -p preview_from_current:=true
```

실물 복귀는 아래 명령으로 요청합니다. 양손이 비어 있고, 이동 공간이 비어 있고, 다른 조작기가 정지한 상태에서 사용하세요.

```bash
ros2 run ffw_topdown_init find_init --ros-args -p execute_motion:=true
```

- /joint_states에서 현재 양팔, 그리퍼, 머리와 리프트를 읽습니다. 시작 자세의 좌우 대칭 여부는 제한하지 않습니다.
- 리프트가 내려가 있으면 먼저 수직으로 올리는 경로를 우선합니다. 이미 목표에 도달한 그룹은 건너뜁니다.
- 로컬 MoveIt 모델로 전체 경로를 먼저 검사합니다. 충돌하는 구간이 있으면 그룹 순서를 바꾸거나 OMPL로 팔의 우회 경로를 찾습니다. 별도의 move_group은 필요 없습니다.
- 복귀 중에는 팔이 시야 중앙에서 빠져나올 수 있습니다. 중앙 시야 확보 조건은 최종 관찰 자세에서 검사합니다. 설정된 바구니, 물체와 로봇의 충돌 검사는 복귀 경로 전체에 적용합니다.
- 각 그룹이 목표에 도달한 뒤 다음 그룹으로 진행합니다. 시작 상태가 바뀌거나 도달을 확인할 수 없으면 남은 구간을 보내지 않습니다. 프로세스 종료만으로 이미 전송한 구간을 취소할 수 없습니다.
- 닫힌 그리퍼는 기본적으로 현재 각도를 유지합니다. 빈 그리퍼까지 열어 초기화하려면 실행 명령에 `-p open_grippers:=true`를 추가하세요.
- 이 모델은 손에 든 물체나 미등록 장애물을 포함하지 않습니다. 기본 scene.yaml의 작업물 위치와 크기는 예시입니다. 실제 배치가 다르면 측정값으로 수정하세요.

## 격리된 모의 테스트

워크스페이스에서 ROS 환경을 불러온 뒤 아래 명령을 실행합니다. 무작위 접두사가 붙은 테스트 토픽만 사용합니다.

```bash
env -u ROS_STATIC_PEERS -u ROS_LOCALHOST_ONLY ROS_DOMAIN_ID=183 RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST python3 src/ffw_topdown_init/test/check_return.py
```
