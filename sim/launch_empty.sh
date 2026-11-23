#!/usr/bin/env bash
# T1.6b: the corridor with no pedestrians and no HuNavSim, for the "empty corridor 5/5" check.
# Starts Gazebo on sim/worlds/corridor.sdf, bridges /clock, and publishes map -> odom
# (the HuNavSim launch file normally does both). Then run scripts/b1_bringup.sh.
# Robot: DRIVE=holo (default, T1.6c holonomic) or DRIVE=diff (T1.6b differential drive).
set -eo pipefail
SIM="$(cd "$(dirname "$0")" && pwd)"
source /opt/ros/humble/setup.bash
# On exit, including Ctrl+C, stop every process this script started.
trap 'kill 0' EXIT

ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock &
ros2 run tf2_ros static_transform_publisher --frame-id map --child-frame-id odom &
case "${DRIVE:-holo}" in holo) W=corridor_holo.sdf ;; diff) W=corridor.sdf ;; *) echo "DRIVE must be holo or diff"; exit 1 ;; esac
echo "launch_empty: DRIVE=${DRIVE:-holo}, world $W"
ign gazebo -r "$SIM/worlds/$W"
