#!/bin/bash
# 새 노트북에서 이 환경을 처음 만들 때 1회 실행 (Ubuntu 24.04 + NVIDIA GPU)
#
#   ./setup.sh                        # 전체 (모델 8종 x 2 백본)
#   MODELS="shoe bottle" ./setup.sh   # 모델 일부만
#   SKIP_IMAGE=1 SKIP_ENGINES=1 ./setup.sh   # 단계 건너뛰기 (SKIP_SRC / SKIP_UDEV / SKIP_MODELS 도 있음)
#
# 사전 준비(README 의 '사전 준비' 참고): NVIDIA 드라이버, Docker + docker 그룹, NVIDIA Container Toolkit
set -e
WS=$(cd "$(dirname "$(readlink -f "$0")")" && pwd)
read -r -a CATS <<< "${MODELS:-}"
step() { echo; echo "================ $* ================"; }
die()  { echo "[setup] $*" >&2; exit 1; }

step "0. 사전 조건 확인"
command -v nvidia-smi >/dev/null || die "NVIDIA 드라이버가 없습니다 (README '사전 준비' 1)"
nvidia-smi --query-gpu=name,driver_version --format=csv,noheader
command -v docker >/dev/null || die "Docker 가 없습니다 (README '사전 준비' 2)"
id -nG | grep -qw docker || die "현재 사용자가 docker 그룹에 없습니다: sudo usermod -aG docker \$USER 후 재로그인"
docker info >/dev/null 2>&1 || die "docker 명령을 실행할 수 없습니다 (재로그인/재부팅 필요할 수 있음)"
docker buildx version >/dev/null 2>&1 || die "docker-buildx 가 없습니다: sudo apt-get install -y docker-buildx"
docker info 2>/dev/null | grep -qi nvidia || die "Docker 에 nvidia 런타임이 없습니다: sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl restart docker"
command -v git >/dev/null || die "git 이 없습니다: sudo apt-get install -y git"

if ! command -v isaac-ros >/dev/null; then
  step "0-1. Isaac ROS CLI 설치 (release-4.6, sudo)"
  sudo apt-get update && sudo apt-get install -y curl gnupg
  curl -fsSL https://isaac.download.nvidia.com/isaac-ros/repos.key \
    | sudo gpg --dearmor --yes -o /usr/share/keyrings/nvidia-isaac-ros.gpg
  echo "deb [signed-by=/usr/share/keyrings/nvidia-isaac-ros.gpg] https://isaac.download.nvidia.com/isaac-ros/release-4.6 noble main" \
    | sudo tee /etc/apt/sources.list.d/nvidia-isaac-ros.list
  sudo apt-get update && sudo apt-get install -y isaac-ros-cli
fi
if ! isaac-ros status 2>/dev/null | grep -q 'mode: docker'; then
  sudo isaac-ros init --yes docker
fi

if [ -z "$SKIP_SRC" ]; then
  step "1. 외부 소스 받기 (src/ai_worker, cyclo_control, robotis_interfaces)"
  if command -v vcs >/dev/null; then
    mkdir -p "$WS/src" && vcs import "$WS/src" < "$WS/ai_worker_ws.repos"
  else
    # vcstool 이 없을 때: 같은 내용을 git 으로
    python3 - "$WS" <<'PY'
import os, re, subprocess, sys
ws = sys.argv[1]
text = open(os.path.join(ws, 'ai_worker_ws.repos')).read()
for name, url, ver in re.findall(r'\n  (\w+):\n    type: git\n    url: (\S+)\n    version: (\S+)', text):
    d = os.path.join(ws, 'src', name)
    if not os.path.isdir(d):
        subprocess.check_call(['git', 'clone', url, d])
    subprocess.check_call(['git', '-C', d, 'fetch', '--all', '-q'])
    subprocess.check_call(['git', '-C', d, 'checkout', '-q', ver])
    print(f'{name}: {ver}')
PY
  fi

  # 외부 소스에 대한 이 저장소의 수정 사항 (patches/<repo>/*.patch). 이미 적용돼 있으면 건너뜀
  for p in "$WS"/patches/*/*.patch; do
    [ -e "$p" ] || continue
    repo="$WS/src/$(basename "$(dirname "$p")")"
    if git -C "$repo" apply --reverse --check "$p" 2>/dev/null; then
      echo "[patch] 이미 적용됨: $(basename "$p")"
    elif git -C "$repo" apply --check "$p" 2>/dev/null; then
      git -C "$repo" apply "$p" && echo "[patch] 적용: $(basename "$p")"
    else
      die "패치를 적용할 수 없습니다: $p (src 쪽에 다른 수정이 있는지 확인)"
    fi
  done
fi

step "2. docker/Dockerfile.zed 생성 (설치된 isaac-ros-cli 원본 + NITROS 비활성화 패치)"
"$WS/tools/gen_dockerfile_zed.sh"
mkdir -p "$WS/zed_settings"

if [ -z "$SKIP_UDEV" ]; then
  step "3. ZED udev 규칙 설치 (sudo)"
  "$WS/src/zedm_centerpose_eval/host/setup_host.sh" || true
fi

if [ -z "$SKIP_MODELS" ]; then
  step "4. CenterPose 사전학습 모델 다운로드 (NGC)"
  "$WS/src/zedm_centerpose_eval/scripts/download_models.sh" "${CATS[@]}"
fi

if [ -z "$SKIP_IMAGE" ]; then
  step "5. Isaac ROS 이미지 빌드 (처음에는 수십 분)"
  ISAAC_ROS_WS="$WS" isaac-ros activate --build-local --build-only
fi

if [ -z "$SKIP_ENGINES" ]; then
  step "6. TensorRT 엔진 생성 (이 GPU 전용, 모델당 2~3분)"
  IMG=$(docker images --format '{{.Repository}}:{{.Tag}}' \
        | grep 'isaac/ros:isaac_ros-.*zed_centerpose' | head -1)
  [ -n "$IMG" ] || die "빌드된 이미지를 찾지 못했습니다 (5단계 확인)"
  echo "image: $IMG"
  docker run --rm --gpus all --user "$(id -u):$(id -g)" \
    -v "$WS:/workspaces/isaac_ros-dev" --entrypoint bash "$IMG" \
    -c "/workspaces/isaac_ros-dev/src/zedm_centerpose_eval/scripts/prepare_models.sh ${CATS[*]}"
fi

step "7. ~/.bashrc 에 ISAAC_ROS_WS 설정"
if grep -q 'ISAAC_ROS_WS' ~/.bashrc; then
  echo "~/.bashrc 에 이미 ISAAC_ROS_WS 설정이 있습니다. 값이 $WS 인지 확인하세요."
else
  cat >> ~/.bashrc <<EOF

# Isaac ROS 워크스페이스 (호스트: $WS, 컨테이너: /workspaces/isaac_ros-dev)
if [ -d /workspaces/isaac_ros-dev ]; then
    export ISAAC_ROS_WS=/workspaces/isaac_ros-dev
else
    export ISAAC_ROS_WS=$WS
fi
EOF
  echo "추가했습니다. 새 터미널을 열거나 source ~/.bashrc 하세요."
fi

step "완료"
cat <<EOF
다음:
  1) ZED M 을 USB 3.0 포트에 연결 (lsusb 에 2b03:f682 가 보여야 함)
  2) 새 터미널에서  isaac-ros activate
  3) 컨테이너 안에서
       cd /workspaces/isaac_ros-dev
       src/zedm_centerpose_eval/scripts/run_model.sh shoe 0.11
  4) 로봇 pick & place: README '호스트 설정'(ROS Jazzy, 의존 패키지, 호스트 빌드) 후 RUN_ROBOT.md
EOF
