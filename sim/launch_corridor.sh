#!/usr/bin/env bash
# T1.5: one command per scenario.   bash sim/launch_corridor.sh S1   |   bash sim/launch_corridor.sh S2
set -eo pipefail
SCEN=$(echo "${1:-S1}" | tr 'A-Z' 'a-z')
case "$SCEN" in s1|s2) ;; *) echo "usage: $0 S1|S2"; exit 1 ;; esac
source /opt/ros/humble/setup.bash
source ~/hunav_ws/install/setup.bash
WR=$HOME/hunav_ws/install/hunav_gazebo_fortress_wrapper
# The wrapper's launch file crashes if these are unset (T1.4 log). Same as sim/hunav_env.sh once T1.4 is merged.
export GZ_SIM_RESOURCE_PATH=$WR/share/hunav_gazebo_fortress_wrapper/worlds:${GZ_SIM_RESOURCE_PATH:-}
export IGN_GAZEBO_RESOURCE_PATH=$WR/share/hunav_gazebo_fortress_wrapper/worlds:${IGN_GAZEBO_RESOURCE_PATH:-}
export GAZEBO_RESOURCE_PATH=${GAZEBO_RESOURCE_PATH:-}
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=$WR/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}
export GZ_SIM_SYSTEM_PLUGIN_PATH=$WR/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
# Gazebo's clock (needed with use_sim_time) and the overhead camera, bridged into ROS
ros2 run ros_gz_bridge parameter_bridge \
  /clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock \
  /overhead_camera@sensor_msgs/msg/Image[ignition.msgs.Image &
BRIDGE=$!
trap 'kill $BRIDGE 2>/dev/null || true' EXIT
ros2 launch hunav_gazebo_fortress_wrapper simulation_fortress.launch.py \
  environment_name:=corridor configuration_file:=corridor_${SCEN}.yaml \
  robot_name:=robot ignore_models:="ground_plane overhead_camera overhead corridor_walls sun sunVisual"
