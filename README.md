# social-slm-nav

EECS 5324/4421 (York University, Fall 2026) team project:
**Pass Left, Pass Right, or Wait? Testing a Local Language Model as the Mid-Range Planner for Robot Navigation in Crowds.**

A small language model (SLM) running locally through Ollama picks LEFT, RIGHT or STRAIGHT at a higher planning level. Nav2 (Smac planner, MPPI controller, social costmap) turns that choice into motion. We test it in Gazebo Fortress with HuNavSim pedestrians in two corridor scenarios (same direction, opposite direction) and compare it with two baselines and with real pedestrians from ETH/UCY.

The full plan, with tasks, owners, due dates and checks, lives in the team's Project Plan doc. This README only covers the repository.

## Layout

```
social-slm-nav/
  README.md               this file
  DECISIONS.md            dated decisions with reasons (cite these in the report)
  docs/                   install, machines, resources, tuning and evaluation protocols, demo steps
  sim/                    corridor world, S1 and S2 scenario files, seed generator
  ros2_ws/src/
    decision_node/        prompts, Ollama client, stages A0 to A3, exit plan, executor
    baselines/            B1 (Nav2 social costmap) configs, B2 (Social Force or ORCA) controller
    run_harness/          pause and resume, phase flag, logger, batch runner
  human_ref/              ETH/UCY loading, encounter extraction, measures
  analysis/               metrics table, statistical tests, figures (one command)
  configs/                one YAML per condition; final ones tagged final-config
  runs/                   one folder per run (large files are not committed)
  report/                 drafts, figures, slides
  tools/                  stand-alone scripts (latency benchmark)
```

## Getting started

1. Install ROS 2 Humble, Gazebo Fortress, Nav2 and HuNavSim following `docs/install.md` (T1.3, T1.4).
2. Install Ollama and pull the candidate models:
   ```bash
   ollama pull qwen2.5:0.5b
   ollama pull llama3.2:1b
   ollama pull llama3.2:3b
   ```
3. Python tools outside ROS:
   ```bash
   python3 -m pip install -r requirements.txt
   ```
4. Latency benchmark (T1.8):
   ```bash
   python3 tools/bench_latency.py --models qwen2.5:0.5b llama3.2:1b llama3.2:3b --n 100 --label YOUR_UNIQUE_RUN_LABEL --machine YOUR_MACHINE --execution cpu
   ```
   Set machine/execution labels to match the intended server. Review the
   [benchmark protocol](docs/latency_benchmark.md) for hardware metadata,
   placement evidence, completed local CPU results, and output protection.
   YorkU server CPU and GPU measurements are pending.
5. Build the ROS 2 workspace:
   ```bash
   cd ros2_ws
   source /opt/ros/humble/setup.bash
   colcon build --symlink-install
   source install/setup.bash
   ```

A0 setup and behavior: [decision_node documentation](ros2_ws/src/decision_node/README.md).

## How we work

- **One branch per task**, named after its ID in the plan, for example `T2.3-features`. Always branch from an up-to-date `main`, never from another open branch.
- **Branch protection** is on: `main` changes only through a reviewed pull request.
- **Pull requests** use the template in `.github/pull_request_template.md`. The task's reviewer runs its checks, approves and merges with **Squash and merge** (the only method the repo allows), keeping the PR title, task ID first, as the commit message.
- **After your PR is merged:** `git switch main && git pull --rebase && git branch -D <your-branch>`. Use `-D` because a squash merge leaves the branch's own commits off `main`, and run it only after GitHub shows the PR as Merged.
- **Run folders** are `runs/<condition>/<scenario>/<phase>/<seed>/` and hold the config, ROS 2 bag, `decisions.csv`, `metrics.json` and video. They are git-ignored; share them through the department machines.
- **Decisions** (thresholds, starting values, tool choices) go in `DECISIONS.md` before anyone looks at results that depend on them.
- **Numbers in the report** come only from `analysis/` output, never typed by hand.
- **Raw ETH/UCY files** are never edited; derived tables go to `human_ref/derived/`.

## Team

| Name | Workstream |
| --- | --- |
| Tirth Patel | Simulation |
| Kevin Wang | Decision layer |
| Huiling Tang | Baselines |
| Kumar Manglam Pandey | Evaluation and coordination |
