#!/usr/bin/env bash
# T1.7 pause test. Run in a second terminal while `bash sim/launch_corridor.sh S1`
# (or S2) is running. Usage: bash tools/t1_7_pause_test.sh [pause_seconds]
set -eo pipefail
cd "$(dirname "$0")/.."
source sim/hunav_env.sh
PAUSE=${1:-5}

echo "--- stamp (simulation seconds expected, not 1795...) ---"
timeout 10 ros2 topic echo /people --once | grep -A2 "stamp:" | head -4

timeout 10 ros2 topic echo /people --once | grep -E "name:|x:|y:" > "$HOME/t17_before.txt"

python3 - "$PAUSE" <<'PY'
import os, sys, time
sys.path.insert(0, os.path.join(os.getcwd(), "ros2_ws/src/run_harness"))
from run_harness.world_control import set_paused
print("pause ack:", set_paused("corridor", True))
time.sleep(float(sys.argv[1]))
print("resume ack:", set_paused("corridor", False))
PY

sleep 2
timeout 10 ros2 topic echo /people --once | grep -E "name:|x:|y:" > "$HOME/t17_after.txt"

echo "--- before pause ---"; cat "$HOME/t17_before.txt"
echo "--- after resume ---"; cat "$HOME/t17_after.txt"
echo "Expect: both acks True; each x change about 0.25 m/s (S1) or 0.5 m/s (S2)"
echo "times the running time, not the pause; y stays within +/-1.5 m; no jump in Gazebo."
