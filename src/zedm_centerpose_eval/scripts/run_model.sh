#!/bin/bash
# ZED M + CenterPose 실행 단축 스크립트 (Isaac 컨테이너 안에서 실행)
#
#   run_model.sh <카테고리> <물체높이_m> [dla|fan] [추가 launch 인자...]
#
# 예)
#   run_model.sh shoe 0.11                 # 신발, DLA34 모델, 신발 높이 11cm
#   run_model.sh bottle 0.21 fan           # 물병, FAN-small 모델
#   run_model.sh bottle 0.21 fan depth_mode:=NONE score_threshold:=0.5
#
# 카테고리: bike book bottle camera cereal_box chair laptop shoe
# 물체높이: 줄자로 잰 실제 높이(m). CenterPose 위치/거리가 이 값에 정비례한다.
set -e
CATS="bike book bottle camera cereal_box chair laptop shoe"
if [ $# -lt 2 ] || ! echo " $CATS " | grep -q " $1 "; then
  sed -n 2,12p "$0"; exit 1
fi
cat=$1; height=$2; shift 2
bb=dla
if [ "$1" = "dla" ] || [ "$1" = "fan" ]; then bb=$1; shift; fi
model=centerpose_${cat}
if [ "$bb" = "fan" ]; then model=${model}_fan; fi

DIR=$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)
echo ">> model=${model} object=${cat} cuboid_scaling_factor=${height} $*"
exec ros2 launch "${DIR}/launch/zedm_centerpose.launch.py" \
  model_name:=${model} object_name:=${cat} cuboid_scaling_factor:=${height} \
  depth_mode:=ULTRA "$@"
