#!/usr/bin/env bash
# Run a list of runs, one at a time (T3.4 first version). Safe to restart: finished runs are skipped.
#   bash tools/run_batch.sh runlists/<name>.txt
# Each line: <condition> <scenario> <seed>   (blank lines and # comments ignored)
# A run that ends in "crash" (infrastructure, not robot behaviour) is retried once; if it
# crashes again it is listed in runs/failed_runs.csv. Robot failures and timeouts are results.
set -uo pipefail
LIST=${1:?run list}
REPO="$(cd "$(dirname "$0")/.." && pwd)"
FAILED="$REPO/runs/failed_runs.csv"
[ -f "$FAILED" ] || echo "condition,scenario,seed,reason,when" > "$FAILED"
n=0; total=$(grep -cvE '^\s*(#|$)' "$LIST")
while read -r COND SCEN SEED _; do
  [[ -z "${COND:-}" || "$COND" == \#* ]] && continue
  n=$((n+1)); echo "=== [$n/$total] $COND $SCEN $SEED"
  for attempt in 1 2; do
    bash "$REPO/tools/run_one.sh" "$COND" "$SCEN" "$SEED" < /dev/null
    R="$REPO/runs/$COND/$SCEN/1/$SEED/run.json"
    outcome=$(python3 -c "import json;print(json.load(open('$R'))['outcome'])" 2>/dev/null || echo skipped)
    [ "$outcome" != crash ] && break
    reason=$(python3 -c "import json;print(json.load(open('$R'))['reason'])" 2>/dev/null)
    if [ $attempt = 1 ]; then
      echo "    crash ($reason); retrying once"; mv "$REPO/runs/$COND/$SCEN/1/$SEED" "$REPO/runs/$COND/$SCEN/1/$SEED.crash1"
    else
      echo "$COND,$SCEN,$SEED,\"$reason\",$(date +%FT%T)" >> "$FAILED"
    fi
  done
done < "$LIST"
echo "=== batch done: $LIST"
