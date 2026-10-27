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
   python3 tools/bench_latency.py --models qwen2.5:0.5b llama3.2:1b llama3.2:3b --n 100
   ```
5. Build the ROS 2 workspace:
   ```bash
   cd ros2_ws
   source /opt/ros/humble/setup.bash
   colcon build --symlink-install
   source install/setup.bash
   ```

## A0 corridor goal configuration

A0 requires explicit `goal_x` and `goal_y` runtime parameters. Both must be finite
numbers in `goal_frame` (default `map`); explicit zero is accepted. Missing,
partial, boolean, string, NaN or infinite coordinates fail startup before A0
subscriptions, its Nav2 action client or inference timer are created.

After sourcing the built workspace, supply team-confirmed values through a ROS
parameter file or `-p` overrides. This shell template requires values rather than
providing example coordinates:

```bash
ros2 run decision_node a0_node --ros-args --params-file configs/a0.yaml \
  -p "goal_x:=${A0_GOAL_X:?set the confirmed robot endpoint x}" \
  -p "goal_y:=${A0_GOAL_Y:?set the confirmed robot endpoint y}"
```

Coordinates, coordinate frame and final heading remain pending confirmation from
Kumar's actual corridor world. Record the confirmed robot endpoint and its source
in `DECISIONS.md`; pedestrian placements and corridor dimensions do not establish
that endpoint. Override `goal_frame` if the confirmed frame differs from `map`.
A0 performs no TF conversion: input positions and endpoint coordinates must
already share the selected frame.

Each Nav2 request contains the avoidance waypoint first and the fixed corridor
endpoint second, with a shared timestamp and frame. Both poses retain the latest
robot yaw under the existing straight-corridor orientation policy; this is not a
confirmed terminal heading. A0 does not automatically navigate when no pedestrian
is selected for inference.

## How we work

- **One branch per task**, named after its ID in the plan, for example `T2.3-features`.
- **Pull requests** use the template in `.github/pull_request_template.md`. The task's reviewer runs its checks and approves before merging.
- **Run folders** are `runs/<condition>/<scenario>/<phase>/<seed>/` and hold the config, ROS 2 bag, `decisions.csv`, `metrics.json` and video. They are git-ignored; share them through the department machines.
- **Decisions** (thresholds, starting values, tool choices) go in `DECISIONS.md` before anyone looks at results that depend on them.
- **Numbers in the report** come only from `analysis/` output, never typed by hand.
- **Raw ETH/UCY files** are never edited; derived tables go to `human_ref/derived/`.

## Team

Replace the placeholders at the kickoff (T1.1).

| Placeholder | Name | Workstream |
| --- | --- | --- |
| member_1 | | Simulation |
| member_2 | | Decision layer |
| member_3 | Huiling Tang | Baselines |
| member_4 | | Evaluation and coordination |
