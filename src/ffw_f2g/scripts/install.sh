#!/usr/bin/env bash
# Run as admin in isaac_ros_dev_container. Keep the compiler and venv local.
set -eo pipefail
cd "$(dirname "$0")/../../.."
workspace=$PWD
assets=${F2G_ASSETS:-$PWD/isaac_ros_assets/f2g}
mkdir -p "$assets/ultralytics"
cd "$assets"
assets=$PWD
touch COLCON_IGNORE
repo=$assets/F2G-Pose
radio=$repo/third_party_local/RADIO

checkout() {
    if [[ ! -d "$2/.git" ]]; then
        git clone "$1" "$2"
        git -C "$2" checkout --detach "$3"
    fi
    if [[ $(git -C "$2" rev-parse HEAD) != "$3" ]]; then
        echo "Expected $2 at $3. Check the local checkout." >&2
        exit 1
    fi
}
checkout https://github.com/jrryzh/F2G-Pose.git "$repo" 6141733a61d9a6e764bb0a72d2c5ecde06adc1db
checkout https://github.com/NVlabs/RADIO.git "$radio" fbd19ec1e68483482d7d96a59cb639880a8b33ed

if [[ ! -f yolo11n-seg.pt ]]; then
    curl -fsSL --retry 3 https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo11n-seg.pt -o yolo11n-seg.pt.part
    mv yolo11n-seg.pt.part yolo11n-seg.pt
fi
echo '55ed65c56c91713d23e8402371c6c49a6fd84f257f7dce452e8d70e41dcbe152  yolo11n-seg.pt' | sha256sum -c -

download() {
    local output="$repo/weights/$2"
    if [[ -f "$output" ]]; then
        echo "$3  $output" | sha256sum -c -
    else
        python3 "$repo/scripts/download_weights.py" --output "$output" --sha256 "$3" \
            --url "https://huggingface.co/$1/resolve/main/$2?download=true"
    fi
}
download J3rr1/F2G-Pose f2g-pose.pt bff06bd58a42fd805d8232f9ab7b4612b8eb833edf6b6cccd23e5040a8c9ca18
download nvidia/RADIO radio-v2.5-l_half.pth.tar 50324e8cb086885126a896ad9ecbac46355cf0e4c1d8363763b01693a4618ff1

# Jazzy's cv_bridge requires the system Python ABI and NumPy 1.x.
python3 -m venv --system-site-packages venv
source venv/bin/activate
python -m pip install uv==0.14.0
uv pip install --index https://download.pytorch.org/whl/cu124 --index-strategy unsafe-best-match \
    torch==2.4.0+cu124 torchvision==0.19.0+cu124 numpy==1.26.4 scipy==1.15.3 \
    timm==1.0.22 opencv-python==4.10.0.84 PyYAML==6.0.2 easydict==1.13 einops==0.8.1 \
    ninja==1.13.2 setuptools==75.8.0 wheel==0.48.0 ultralytics==8.3.228 pytest==8.4.2

export CUDA_HOME="$assets/cuda"
mkdir -p "$CUDA_HOME"
cd "$CUDA_HOME"
if [[ ! -f include/curand.h || ! -x bin/nvcc || ! -e lib/libcudart.so || ! -d include/cub ]]; then
    python - <<'PY'
import hashlib
import json
from pathlib import Path
import subprocess
import urllib.request

base = 'https://developer.download.nvidia.com/compute/cuda/redist/'
index = json.load(urllib.request.urlopen(base + 'redistrib_12.4.1.json'))
for name in ['cuda_nvcc', 'cuda_cudart', 'cuda_cccl', 'libcurand']:
    record = index[name]['linux-x86_64']
    archive = Path(name + '.tar.xz')
    urllib.request.urlretrieve(base + record['relative_path'], archive)
    if hashlib.sha256(archive.read_bytes()).hexdigest() != record['sha256']:
        raise ValueError(f'Invalid CUDA archive {name}')
    subprocess.run(['tar', 'xf', archive, '--strip-components=1'], check=True)
    archive.unlink()
PY
fi

cd "$repo"
export TORCH_CUDA_ARCH_LIST=${TORCH_CUDA_ARCH_LIST:-8.6} MAX_JOBS=${MAX_JOBS:-3}
export PATH=$CUDA_HOME/bin:$PATH
for dir in "$VIRTUAL_ENV"/lib/python*/site-packages/nvidia/{cusparse,cublas,cusolver}/include; do
    export CPATH="$dir${CPATH:+:$CPATH}"
done
uv pip install --no-build-isolation --no-deps ./third_party/pointnet2_ops ./third_party/chamfer -e .
deactivate
F2G_ASSETS="$assets" bash "$workspace/src/ffw_f2g/scripts/build.sh"
