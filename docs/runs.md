# Running experiments (T1.10, T2.1, T2.4, T3.4)

One run, unattended:

    bash tools/run_one.sh B1 S1 101        # or A0, A1; A* conditions read configs/<cond>.yaml

It generates the seeded scenario (`sim/make_scenario.py`), starts the corridor, waits for `/people`,
starts Nav2 (`scripts/b1_bringup.sh`, the same for every condition), starts the logger
(`ros2 run run_harness run_logger`), then the condition: B1 sends the goal; A* starts the decision node.
It waits for Nav2's `Goal succeeded` or `Goal failed` (or `TIMEOUT_S`, default 300 s wall),
stops everything, and computes `metrics.json` (`analysis/run_metrics.py`).

Robot: `DRIVE=holo` (default, holonomic, T1.6c) or `DRIVE=diff` (differential drive, T1.6b), e.g.
`DRIVE=diff bash tools/run_batch.sh runlists/presentation.txt`. Both share the same scenarios, Nav2
settings apart from the motion model, and A0 code, so they can be compared.

Output: `runs/<drive>/<cond>/<scenario>/1/<seed>/` with `run.json` (outcome, wall time, git commit),
`metrics.json`, `trajectory.csv` (10 Hz simulation time), `decisions.jsonl`, `scenario.yaml` and logs.

Many runs (skips finished ones, retries a crash once, lists repeat crashes in `runs/failed_runs.csv`):

    bash tools/run_batch.sh runlists/smoke.txt
    bash tools/run_batch.sh runlists/presentation.txt

Before A* runs: the ccfr11 tunnel must answer `curl -s http://127.0.0.1:11435/api/version`.
Options: `HEADLESS=1` closes the Gazebo window after start-up (saves CPU); `TIMEOUT_S`, `GOAL_X`, `GOAL_Y`.
The lab VM logs out every 2 hours: split long lists, or rerun the same list; finished runs are skipped.

Outcomes: `success`, `failed` (Nav2 aborted) and `timeout` are results. `crash` is infrastructure
(simulation, Nav2 or Ollama did not start) and is never analysed.

A1: before the first A1 run, check its wording against the models, as for A0 (DECISIONS.md, T1.9):

    python3 tools/prompt_check.py --url http://127.0.0.1:11435 --stage A1 | tee runs/prompt_check/<date>_a1.txt

Then `bash tools/run_batch.sh runlists/presentation_a1.txt` with the same DRIVE as the B1/A0 batch.
