#!/bin/bash
# NGC CenterPose 사전학습 ONNX -> Triton 모델 저장소(config.pbtxt + model.plan) 생성
# Isaac 컨테이너 안에서 실행 (trtexec, GPU 필요)
#
# 사용법:
#   prepare_models.sh                 # 다운로드된 모든 모델 (FP32)
#   prepare_models.sh bottle shoe     # 특정 카테고리만 (DLA34 + FAN 둘 다)
#   PRECISION=fp16 prepare_models.sh  # FP16 엔진 (모델 이름에 _fp16 접미사)
#   FORCE=1 prepare_models.sh         # 기존 model.plan 재생성
#
# 생성되는 모델 이름:
#   centerpose_<cat>          : DLA34 백본 (Isaac ROS 기본, 빠름)
#   centerpose_<cat>_fan      : FAN-small 백본 (더 정확, 느림)
#   ..._fp16                  : PRECISION=fp16 일 때
set -e

WS=$(cd "$(dirname "$(readlink -f "$0")")/../../.." && pwd)
SRC=${WS}/isaac_ros_assets/models/onnx_download
REPO=${WS}/isaac_ros_assets/models/triton
PRECISION=${PRECISION:-fp32}
TRTEXEC=${TRTEXEC:-/usr/src/tensorrt/bin/trtexec}
[ -x "$TRTEXEC" ] || TRTEXEC=$(command -v trtexec)

CATS=("$@")
[ ${#CATS[@]} -eq 0 ] && CATS=(bike book bottle camera cereal_box chair laptop shoe)

write_config() {  # $1=model_name $2=dir
cat > "$2/config.pbtxt" <<EOF
name: "$1"
platform: "tensorrt_plan"
max_batch_size: 0
input [
  { name: "input" data_type: TYPE_FP32 dims: [ 1, 3, 512, 512 ] }
]
output [
  { name: "bboxes" data_type: TYPE_FP32 dims: [ 1, 100, 4 ] },
  { name: "scores" data_type: TYPE_FP32 dims: [ 1, 100, 1 ] },
  { name: "kps" data_type: TYPE_FP32 dims: [ 1, 100, 16 ] },
  { name: "clses" data_type: TYPE_FP32 dims: [ 1, 100, 1 ] },
  { name: "obj_scale" data_type: TYPE_FP32 dims: [ 1, 100, 3 ] },
  { name: "kps_displacement_mean" data_type: TYPE_FP32 dims: [ 1, 100, 16 ] },
  { name: "kps_heatmap_mean" data_type: TYPE_FP32 dims: [ 1, 100, 16 ] }
]
version_policy: { specific { versions: [ 1 ] } }
EOF
}

for cat in "${CATS[@]}"; do
  for bb in DLA34 FAN_small; do
    onnx="${SRC}/${cat}_${bb}.onnx"
    [ -s "$onnx" ] || { echo "[skip] $onnx 없음"; continue; }
    name="centerpose_${cat}"
    [ "$bb" = "FAN_small" ] && name="${name}_fan"
    [ "$PRECISION" = "fp16" ] && name="${name}_fp16"
    dir="${REPO}/${name}"
    mkdir -p "${dir}/1"
    write_config "$name" "$dir"
    # 상대 경로 링크 (호스트/컨테이너 양쪽에서 유효)
    [ -e "${dir}/1/model.onnx" ] || ln -s "../../../onnx_download/$(basename "$onnx")" "${dir}/1/model.onnx"
    if [ -s "${dir}/1/model.plan" ] && [ -z "$FORCE" ]; then
      echo "[ok] ${name} (기존 엔진 사용)"; continue
    fi
    echo "[build] ${name} <- $(basename "$onnx") (${PRECISION})"
    extra=()
    [ "$PRECISION" = "fp16" ] && extra+=(--fp16)
    "$TRTEXEC" --onnx="$onnx" --saveEngine="${dir}/1/model.plan" "${extra[@]}" \
      > "${dir}/trtexec.log" 2>&1 \
      || { echo "[FAIL] ${name}: ${dir}/trtexec.log 확인"; continue; }
    echo "[done] ${name}"
  done
done
ls "${REPO}"
