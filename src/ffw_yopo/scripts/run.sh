#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/../../.."
source /opt/ros/jazzy/setup.bash
source /opt/ros_ws/install/setup.bash
export YOPO_ASSETS="$PWD/isaac_ros_assets/yopo"
source "$YOPO_ASSETS/install/local_setup.bash"
exec ros2 launch ffw_yopo yopo.launch.py "$@"
