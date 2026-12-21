#!/usr/bin/env bash
# Execute as admin inside the existing Isaac ROS Jazzy container.
set -eo pipefail
cd "$(dirname "$0")/../../.."
source /opt/ros/jazzy/setup.bash
source /opt/ros_ws/install/setup.bash
export PYTHONNOUSERSITE=1 PIP_DISABLE_PIP_VERSION_CHECK=1
A="$PWD/isaac_ros_assets/yopo"
mkdir -p "$A"
touch "$A/COLCON_IGNORE"
(
    cd "$A"
    rev=fa679875b1532f057229b03226fa66aa41165758
    if [[ ! -d YOPO ]]; then
        git clone https://github.com/pitin-ev/YOPO.git YOPO
        git -C YOPO checkout --detach "$rev"
    fi
    [[ "$(git -C YOPO rev-parse HEAD)" == "$rev" ]] || { echo 'Unexpected YOPO revision'; exit 1; }
    weights=housecat6d_yopo_swinl.pth
    if [[ ! -f "$weights" ]]; then
        curl -fLSs --retry 3 -o "$weights.part" "https://github.com/pitin-ev/YOPO/releases/download/v1.0.0/$weights"
        mv "$weights.part" "$weights"
    fi
    echo "0c010ebf94930358490ef6b6bb75abd33a03c98a3275134fa835bc577e02d009  $weights" | sha256sum -c -
    whl=mmcv-2.2.0-cp312-cp312-manylinux1_x86_64.whl
    if [[ ! -f "$whl" ]]; then
        curl -fLSs --retry 3 -o "$whl.part" "https://download.openmmlab.com/mmcv/dist/cu121/torch2.4.0/$whl"
        mv "$whl.part" "$whl"
    fi
    echo "0c5fa8f302f99f6b64f11c767ceb504def84ef44849fc83378a99906463ac68e  $whl" | sha256sum -c -
    [[ -x venv/bin/python ]] || python3 -m venv --system-site-packages venv
    venv/bin/python -m pip install --no-cache-dir 'setuptools<81' wheel
    venv/bin/python -m pip install --no-cache-dir "$whl" -r ../../src/ffw_yopo/requirements.txt
    venv/bin/python -c 'import torch, mmcv.ops; assert torch.cuda.is_available(); print(torch.__version__, torch.cuda.get_device_name(0))'
)
colcon --log-base "$A/log" build --base-paths src/ffw_yopo src/ffw_task_ui \
    --packages-select ffw_yopo ffw_task_ui \
    --symlink-install --build-base "$A/build" --install-base "$A/install"
