#!/bin/bash
# NGC 에서 CenterPose 사전학습 ONNX 모델을 받는다 (호스트/컨테이너 어디서든 실행 가능)
#   download_models.sh                 # 8종 x 2 백본 (약 1.7GB)
#   download_models.sh shoe bottle     # 일부만
# 저장 위치: <ws>/isaac_ros_assets/models/onnx_download/<cat>_{DLA34,FAN_small}.onnx
# 이후 TensorRT 엔진은 컨테이너 안에서 prepare_models.sh 로 만든다.
set -e
WS=$(cd "$(dirname "$(readlink -f "$0")")/../../.." && pwd)
D=${WS}/isaac_ros_assets/models/onnx_download
mkdir -p "$D"
CATS=("$@")
[ ${#CATS[@]} -eq 0 ] && CATS=(bike book bottle camera cereal_box chair laptop shoe)
NGC=https://api.ngc.nvidia.com/v2/models/nvidia/tao/centerpose/versions
for c in "${CATS[@]}"; do
  for v in deployable_dla34:DLA34 deployable_fan_small:FAN_small; do
    ver=${v%%:*}; bb=${v##*:}; f=${c}_${bb}.onnx
    if [ -s "$D/$f" ]; then echo "[ok]   $f"; continue; fi
    echo "[down] $f"
    curl -sSfL -o "$D/$f.part" "$NGC/$ver/files/$f" && mv "$D/$f.part" "$D/$f" || {
      rm -f "$D/$f.part"; echo "[FAIL] $f"; exit 1; }
  done
done
ls -la "$D"
