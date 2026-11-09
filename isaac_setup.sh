if ! dpkg -s ros-jazzy-rmw-zenoh-cpp ros-jazzy-isaac-ros-centerpose >/dev/null 2>&1; then
    sudo apt-get update
    sudo apt-get install -y ros-jazzy-rmw-zenoh-cpp ros-jazzy-isaac-ros-centerpose
fi
source /workspaces/isaac_ros-dev/zenoh_env.sh
