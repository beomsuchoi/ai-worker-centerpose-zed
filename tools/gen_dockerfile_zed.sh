#!/bin/bash
# docker/Dockerfile.zed 와 docker/scripts/install-zed-*.sh 를 생성한다.
#
# 원본은 isaac-ros-cli 패키지가 설치하는 /etc/isaac-ros-cli/docker 에 있다 (NVIDIA 라이선스 파일이라
# 저장소에 넣지 않고 설치된 원본에서 생성). 수정 사항은 한 가지:
#   Isaac ROS 4.6 의 isaac_ros_nitros 패키지에 nitros_type_view.hpp 가 빠져 있어 zed_components 의
#   NITROS 자동 연동 빌드가 실패하므로 colcon build 에 -DCMAKE_DISABLE_FIND_PACKAGE_isaac_ros_common=TRUE 추가
set -e
WS=$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)
SRC=/etc/isaac-ros-cli/docker
if [ ! -f "$SRC/Dockerfile.zed" ]; then
  echo "[gen_dockerfile_zed] $SRC/Dockerfile.zed 가 없습니다. isaac-ros-cli 를 먼저 설치하세요." >&2
  exit 1
fi
mkdir -p "$WS/docker/scripts"
cp "$SRC/scripts/install-zed-x86_64.sh" "$SRC/scripts/install-zed-aarch64.sh" "$WS/docker/scripts/"
{
  echo '# [ai-worker_ws] /etc/isaac-ros-cli/docker/Dockerfile.zed 복사본.'
  echo '# Isaac ROS 4.6 의 isaac_ros_nitros 패키지에 nitros_type_view.hpp 가 빠져 있어'
  echo '# zed_components 의 NITROS 자동 연동을 끄고 빌드한다 (CMAKE_DISABLE_FIND_PACKAGE_isaac_ros_common).'
  echo
  sed 's|colcon build --symlink-install --packages-up-to zed_wrapper|colcon build --symlink-install --packages-up-to zed_wrapper --cmake-args -DCMAKE_DISABLE_FIND_PACKAGE_isaac_ros_common=TRUE|' \
    "$SRC/Dockerfile.zed"
} > "$WS/docker/Dockerfile.zed"
if ! grep -q 'CMAKE_DISABLE_FIND_PACKAGE_isaac_ros_common' "$WS/docker/Dockerfile.zed"; then
  echo "[gen_dockerfile_zed] 원본 Dockerfile.zed 의 colcon build 줄이 바뀌어 패치가 적용되지 않았습니다." >&2
  exit 1
fi
echo "[gen_dockerfile_zed] 생성 완료: docker/Dockerfile.zed, docker/scripts/install-zed-*.sh"
