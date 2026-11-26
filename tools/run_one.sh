#!/usr/bin/env bash
# One complete run, unattended (T1.10 / T3.4 first version).
#   bash tools/run_one.sh <B1|A0|A1|...> <S1|S2|S3> <seed>
# Leaves runs/<cond>/<scenario>/1/<seed>/ with:
#   scenario.yaml  run.json  metrics.json  trajectory.csv  decisions.jsonl  sim.log  nav.log  cond.log  logger.log
# Environment (optional): TIMEOUT_S (wall seconds, default 300), GOAL_X (18.0), GOAL_Y (0.0),
#   OLLAMA_URL (http://127.0.0.1:11435), HEADLESS=1 closes the Gazebo window after start-up.
# DRIVE=holo (default, holonomic robot, T1.6c) or DRIVE=diff (differential drive, T1.6b).
# Phase is 1 (world paused while the SLM thinks), as set in configs/a0.yaml.
set -uo pipefail
COND=${1:?condition, e.g. B1 or A0}; SCEN=${2:?S1 or S2}; SEED=${3:?seed}
REPO="$(cd "$(dirname "$0")/.." && pwd)"
TIMEOUT_S=${TIMEOUT_S:-300}; GOAL_X=${GOAL_X:-18.0}; GOAL_Y=${GOAL_Y:-0.0}
OLLAMA_URL=${OLLAMA_URL:-http://127.0.0.1:11435}; HEADLESS=${HEADLESS:-0}
export DRIVE=${DRIVE:-holo}
case "$DRIVE" in holo|diff) ;; *) echo "DRIVE must be holo or diff"; exit 1 ;; esac
OUT="$REPO/runs/$DRIVE/$COND/$SCEN/1/$SEED"
cond_l=$(echo "$COND" | tr 'A-Z' 'a-z')

if [ -f "$OUT/run.json" ] && ! grep -q '"outcome": "crash"' "$OUT/run.json"; then
  echo "[run_one] $DRIVE $COND $SCEN $SEED already done, skipping"; exit 0
fi
rm -rf "$OUT"; mkdir -p "$OUT"
set +u; source "$REPO/scripts/b1_env.sh"; source "$REPO/ros2_ws/install/setup.bash"; set -u
# Logs go to files, which Python (ros2 launch) and rcutils buffer; the waits below read them live.
export PYTHONUNBUFFERED=1 RCUTILS_LOGGING_BUFFERED_STREAM=0

log() { echo "[run_one $(date +%T)] $*" | tee -a "$OUT/run_one.log"; }
PGIDS=()
start() {  # start <name> <command...>: own process group, output to $OUT/<name>.log
  local name=$1; shift
  setsid "$@" > "$OUT/$name.log" 2>&1 < /dev/null &
  PGIDS+=("$!"); log "started $name (pgid $!)"
}
stop_all() {
  local i
  for (( i=${#PGIDS[@]}-1; i>=0; i-- )); do kill -INT -- "-${PGIDS[$i]}" 2>/dev/null; done
  for _ in $(seq 1 10); do
    local alive=0
    for p in "${PGIDS[@]}"; do kill -0 -- "-$p" 2>/dev/null && alive=1; done
    [ $alive = 0 ] && break; sleep 1
  done
  for p in "${PGIDS[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done
  # Leftovers seen before (T1.6b notes): the /clock bridge and Gazebo can outlive Ctrl+C.
  pkill -f parameter_bridge 2>/dev/null; pkill -f "ign gazebo" 2>/dev/null; pkill -f "gz sim" 2>/dev/null
  pkill -f a0_node 2>/dev/null; pkill -f run_logger 2>/dev/null; pkill -f hunav_agent_manager 2>/dev/null
  # Nav2 servers left over from the previous run keep the same node names, and the next
  # bring-up can then hang in "Configuring controller_server" (seen twice on Nov 22).
  pkill -f "controller_server|planner_server|bt_navigator|behavior_server|smoother_server|waypoint_follower|velocity_smoother|lifecycle_manager|map_server" 2>/dev/null
  sleep 2
}
finish() {  # finish <outcome> [reason]
  local outcome=$1 reason=${2:-} wall=$(( $(date +%s) - T_START ))
  stop_all
  [ "$outcome" != crash ] && python3 "$REPO/analysis/run_metrics.py" "$OUT" --goal-x "$GOAL_X" --outcome "$outcome" --reason "$reason" > /dev/null 2>> "$OUT/run_one.log"
  python3 - "$OUT/run.json" <<PY
import json, sys
json.dump({"drive": "$DRIVE", "condition": "$COND", "scenario": "$SCEN", "phase": 1, "seed": $SEED,
           "outcome": "$outcome", "reason": "$reason", "wall_s": $wall,
           "goal": [$GOAL_X, $GOAL_Y], "timeout_s": $TIMEOUT_S, "headless": $HEADLESS,
           "git": "$(git -C "$REPO" rev-parse --short HEAD)$(git -C "$REPO" diff --quiet || echo -dirty)",
           "started": "$(date -d @$T_START +%FT%T)"}, open(sys.argv[1], "w"), indent=2)
PY
  log "$DRIVE $COND $SCEN seed $SEED: $outcome ${reason:+($reason)} in ${wall}s wall"
  exit 0
}
trap 'finish crash interrupted' INT TERM
T_START=$(date +%s)
pgrep -af "ign gazebo|gz sim|parameter_bridge|a0_node|controller_server|bt_navigator" > /dev/null && { log "processes from an earlier run are still alive; cleaning up"; stop_all; }
# Fresh ROS 2 daemon every run (Nov 26): after a day of killed runs the daemon went stale, `ros2 topic echo`
# could no longer see /people, and every run crashed after about 137 s although the simulation was fine.
ros2 daemon stop > /dev/null 2>&1; ros2 daemon start > /dev/null 2>&1

# 1. Scenario file for this seed, then the simulation.
python3 "$REPO/sim/make_scenario.py" "$SCEN" "$SEED" > "$OUT/scenario.yaml" || finish crash "make_scenario failed"
start sim bash "$REPO/sim/launch_corridor.sh" "$SCEN" "$OUT/scenario.yaml"
ok=0
for _ in $(seq 1 60); do
  timeout 3 ros2 topic echo /people --once > /dev/null 2>&1 && { ok=1; break; }; sleep 2
done
[ $ok = 1 ] || finish crash "no /people within about 3 minutes"
# The world Gazebo loaded must match DRIVE and the scenario (Nov 25: a stale generated world gave the
# holonomic runs the differential-drive robot, and S3 two people instead of three).
if grep -q "Obstacle name: left_wheel" "$OUT/sim.log"; then loaded=diff; else loaded=holo; fi
[ "$loaded" = "$DRIVE" ] || finish crash "wrong world: Gazebo loaded the $loaded robot for DRIVE=$DRIVE"
want=$(python3 -c "import yaml,sys;print(len(yaml.safe_load(open(sys.argv[1]))['hunav_loader']['ros__parameters']['agents']))" "$OUT/scenario.yaml")
got=$(grep -o "Agents received: [0-9]*" "$OUT/sim.log" | head -1 | grep -o "[0-9]*$")
[ "$got" = "$want" ] || finish crash "wrong world: ${got:-?} people in Gazebo, scenario has $want"
log "simulation up ($loaded robot, $got people)"
if [ "$HEADLESS" = 1 ]; then pkill -f "gz_args.*-g" 2>/dev/null; pkill -f "ign gazebo -g" 2>/dev/null; log "closed Gazebo window"; fi

# 2. Nav2 (same bring-up for every condition).
start nav bash "$REPO/scripts/b1_bringup.sh"
ok=0
for _ in $(seq 1 12); do
  # Ask the node itself rather than only trusting the log.
  timeout 5 ros2 lifecycle get /bt_navigator 2>/dev/null | grep -q "^active" && { ok=1; break; }
  grep -q "lifecycle_manager_navigation\]: Managed nodes are active" "$OUT/nav.log" && { ok=1; break; }
  sleep 2
done
[ $ok = 1 ] || finish crash "Nav2 did not become active"  # normally 3-12 s; give up after about 1 minute and let the batch retry
log "Nav2 active"

# 3. Logger, then the condition.
start logger ros2 run run_harness run_logger --ros-args -p use_sim_time:=true -p out_dir:="$OUT"
sleep 3
case "$COND" in
  B1)
    start cond ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
      "{pose: {header: {frame_id: map}, pose: {position: {x: $GOAL_X, y: $GOAL_Y}, orientation: {w: 1.0}}}}" ;;
  A*)
    curl -s -m 5 "$OLLAMA_URL/api/version" > /dev/null || finish crash "Ollama not reachable at $OLLAMA_URL (tunnel down?)"
    PARAMS="$REPO/configs/$cond_l.yaml"; [ -f "$PARAMS" ] || finish crash "no $PARAMS"
    cp "$PARAMS" "$OUT/"
    start cond env PYTHONUNBUFFERED=1 RCUTILS_LOGGING_BUFFERED_STREAM=0 ros2 run decision_node a0_node \
      --ros-args --params-file "$PARAMS" -p goal_x:="$GOAL_X" -p goal_y:="$GOAL_Y" -p ollama_url:="$OLLAMA_URL" ;;
  *) finish crash "unknown condition $COND" ;;
esac

# 4. Wait for the verdict: goal area reached (logged robot x >= GOAL_X - 0.25, the time-to-goal rule),
#    Nav2's Goal succeeded / Goal failed, or the timeout. See DECISIONS.md (T1.6c, Nov 22).
T_COND=$(date +%s)
THRESH=$(python3 -c "print($GOAL_X - 0.25)")
while [ $(( $(date +%s) - T_COND )) -lt "$TIMEOUT_S" ]; do
  awk -F, -v th="$THRESH" '$2=="robot" && $3+0 >= th {f=1} END {exit !f}' "$OUT/trajectory.csv" 2>/dev/null && finish success goal_area
  grep -q "bt_navigator\]: Goal succeeded" "$OUT/nav.log" && finish success nav2
  grep -q "bt_navigator\]: Goal failed" "$OUT/nav.log" && finish failed
  grep -qE "Ollama not reachable|Traceback" "$OUT/cond.log" 2>/dev/null && finish crash "condition node error (see cond.log)"
  # Infrastructure check (Nov 22, holo A0 S2 seed 1): goals were sent and accepted, but the robot never
  # moved and the run timed out. A robot that has not moved 0.5 m within 60 s of the goal is a crash, not a result.
  if [ $(( $(date +%s) - T_COND )) -ge 60 ] && ! awk -F, '$2=="robot" {x=$3+0; if (n++==0) x0=x; if (x-x0>0.5 || x0-x>0.5) f=1} END {exit !f}' "$OUT/trajectory.csv" 2>/dev/null; then
    finish crash "robot did not move within 60 s of the goal"
  fi
  sleep 2
done
finish timeout
