source /opt/ros/jazzy/setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
export ROS_DOMAIN_ID=67
export ZENOH_CONFIG_OVERRIDE='transport/shared_memory/enabled=false;mode="client";connect/endpoints=["tcp/192.168.6.2:7447"]'
