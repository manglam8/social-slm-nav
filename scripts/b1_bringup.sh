#!/usr/bin/env bash
# T1.6b: B1 robot side. Start the corridor first (bash sim/launch_corridor.sh S1|S2), then run this.
# Bridges cmd_vel, odometry and TF, serves the corridor map, and starts Nav2 with configs/b1_nav2.yaml.
# Robot: DRIVE=holo (default, T1.6c holonomic) or DRIVE=diff (T1.6b differential drive).
set -eo pipefail
REPO="$(cd "$(dirname "$0")/.." && pwd)"
source "$REPO/scripts/b1_env.sh"
case "${DRIVE:-holo}" in
  holo) PARAMS="$REPO/configs/b1_nav2_holo.yaml" ;;
  diff) PARAMS="$REPO/configs/b1_nav2.yaml" ;;
  *) echo "DRIVE must be holo or diff"; exit 1 ;;
esac
echo "b1_bringup: DRIVE=${DRIVE:-holo}, Nav2 parameters $PARAMS"
# On exit, including Ctrl+C, stop every process this script started, children of children included.
trap 'kill 0' EXIT

ros2 run ros_gz_bridge parameter_bridge \
  /cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist \
  /model/robot/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry \
  /model/robot/pose@tf2_msgs/msg/TFMessage[ignition.msgs.Pose_V \
  --ros-args -r /model/robot/odometry:=/odom -r /model/robot/pose:=/tf &

ros2 run nav2_map_server map_server --ros-args \
  -p yaml_filename:="$REPO/sim/maps/corridor.yaml" -p use_sim_time:=true &
ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -r __node:=lifecycle_manager_map \
  -p node_names:="['map_server']" -p autostart:=true -p use_sim_time:=true &

ros2 launch nav2_bringup navigation_launch.py \
  params_file:="$PARAMS" use_sim_time:=true
