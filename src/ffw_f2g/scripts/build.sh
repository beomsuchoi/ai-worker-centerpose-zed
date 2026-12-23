#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../../.."
source /opt/ros/jazzy/setup.bash
source /opt/ros_ws/install/setup.bash
assets=${F2G_ASSETS:-$PWD/isaac_ros_assets/f2g}
mkdir -p "$assets"
touch "$assets/COLCON_IGNORE"
colcon --log-base "$assets/log" build --base-paths src/ffw_yopo src/ffw_f2g \
    --packages-up-to ffw_f2g --symlink-install \
    --build-base "$assets/build" --install-base "$assets/install"
