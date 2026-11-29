#!/usr/bin/env bash
# T1.5: one command per scenario.   bash sim/launch_corridor.sh S1   |   bash sim/launch_corridor.sh S2
# Optional second argument: an absolute path to a scenario file (seeded runs, tools/run_one.sh).
# The launch file joins it onto its scenarios folder, and an absolute path replaces that folder.
# Robot: DRIVE=holo (default, T1.6c holonomic) or DRIVE=diff (T1.6b differential drive).
set -eo pipefail
SCEN=$(echo "${1:-S1}" | tr 'A-Z' 'a-z')
case "$SCEN" in s1|s2|s3|s4) ;; *) echo "usage: $0 S1|S2|S3|S4"; exit 1 ;; esac
source "$(dirname "$0")/hunav_env.sh"
SIM="$(cd "$(dirname "$0")" && pwd)"
# Both worlds must be linked into the wrapper's worlds folder (sim/README.md, one-time setup). HuNavSim
# writes generatedWorld.sdf next to the base world, but Gazebo always loads the one in the wrapper's
# installed worlds folder. An absolute path outside it (the holonomic setup until Nov 25) made Gazebo load
# a stale generated world: in S3 it had two people instead of three and the differential-drive robot.
case "${DRIVE:-holo}" in
  holo) WORLD=corridor_holo ;;  # worlds/corridor_holo.sdf, linked to sim/worlds/corridor_holo.sdf
  diff) WORLD=corridor ;;       # worlds/corridor.sdf, linked to sim/worlds/corridor.sdf
  *) echo "DRIVE must be holo or diff"; exit 1 ;;
esac
SHARE="$(ros2 pkg prefix hunav_gazebo_fortress_wrapper)/share/hunav_gazebo_fortress_wrapper"
[ -e "$SHARE/worlds/$WORLD.sdf" ] || { echo "launch_corridor: $SHARE/worlds/$WORLD.sdf missing; do the one-time setup in sim/README.md"; exit 1; }
echo "launch_corridor: DRIVE=${DRIVE:-holo}, world $WORLD"

# Gazebo clock bridge (needed with use_sim_time)
ros2 run ros_gz_bridge parameter_bridge \
  /clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock &
BRIDGE=$!
trap 'kill $BRIDGE 2>/dev/null || true' EXIT

ros2 launch hunav_gazebo_fortress_wrapper simulation_fortress.launch.py \
  environment_name:="$WORLD" configuration_file:="${2:-corridor_${SCEN}.yaml}" \
  robot_name:=robot ignore_models:="ground_plane overhead_camera overhead corridor_walls sun sunVisual"
