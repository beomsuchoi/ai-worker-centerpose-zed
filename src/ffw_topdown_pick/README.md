# ffw_topdown_pick

## 좌표 기반 경로 미리보기

`ros2 launch ffw_topdown_pick topdown_pick.launch.py coordinate_preview:=true`

CenterPose 좌표에서 물체 최상단 위로 접근한 뒤 수직 하강하고 같은 높이로 돌아오는 경로를 계산합니다.
이 모드는 바구니 인식 없이 동작하며 바닥, 벽, 물체, 파지 하중을 MoveIt에 추가하지 않습니다.
기존 MoveIt 장면은 지우지 않습니다. 실물 파지와 충돌 여부를 검증하는 모드는 아닙니다.
실물 명령을 보내지 않으며 execute_motion과 함께 켤 수 없습니다.

## 캡처와 파지 위치

UI에서 캡처할 때 base_link로 변환한 파지 대상의 X 좌표에 pick_x_offset을 한 번 더합니다.
기본값은 +0.06 m이며 양팔에 동일하게 적용합니다. UI는 보정된 파지 좌표를 표시합니다.
내려놓는 위치와 init에는 오프셋을 적용하지 않습니다.

실행 시 캡처해 둔 대상과 주변 물체를 사용합니다. 리프트 이동 뒤에도 CenterPose를 다시 읽지 않습니다.
캡처는 한 번만 사용할 수 있고 20초 안에 실행을 요청해야 합니다. 물체나 주변 배치가 달라지면 다시 캡처하세요.
