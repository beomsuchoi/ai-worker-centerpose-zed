#!/bin/bash
# 로봇(AI Worker) ZED 영상을 Zenoh 로 받아 노트북에서 CenterPose 실행 (Isaac 컨테이너 안에서 실행)
#
#   run_robot.sh <카테고리> <물체높이_m> [dla|fan] [추가 launch 인자...]
#   예) run_robot.sh bottle 0.21
#
# 로봇 ZED(wrapper 4.x) 토픽을 그대로 입력으로 쓴다. 노트북 ZED 노드는 띄우지 않는다.
#   영상  /zed/zed_node/left/image_rect_color   (raw: VGA 기준 30Hz 문제 없음, 확인 2026-11-10)
#   정보  /zed/zed_node/left/camera_info        (해상도는 여기서 자동으로 읽음)
#   depth /zed/zed_node/depth/depth_registered  (depth 거리 보정용)
# 대역폭이 부족하면 마지막에 image_transport:=compressed 를 붙인다.
set -e
DIR=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
WS=$(cd "$DIR/../../.." && pwd)
# shellcheck source=/dev/null
source "$WS/zenoh_env.sh"
# shellcheck source=/dev/null
[ -f /opt/ros_ws/install/setup.bash ] && source /opt/ros_ws/install/setup.bash

INFO=/zed/zed_node/left/camera_info
echo ">> 로봇 camera_info 확인 중 ($INFO) ..."
WH=$(timeout 15 python3 - "$INFO" <<'PY'
import sys, rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo
rclpy.init(); n = Node('robot_info_probe'); got = []
n.create_subscription(CameraInfo, sys.argv[1], lambda m: got.append(m), 1)
while not got:
    rclpy.spin_once(n, timeout_sec=0.2)
print(got[0].width, got[0].height)
PY
) || { echo "로봇 camera_info 를 받지 못했습니다. 로봇 bringup / Zenoh 연결을 확인하세요."; exit 1; }
read -r W H <<< "$WH"
echo ">> 로봇 영상 ${W}x${H}"

exec "$DIR/run_model.sh" "$@" use_camera:=false input_width:="$W" input_height:="$H" \
  image_topic:=/zed/zed_node/left/image_rect_color camera_info_topic:="$INFO" \
  depth_topic:=/zed/zed_node/depth/depth_registered
