# Simulation (member_1)

- `worlds/`: the corridor world (T1.5). Record length and width in `DECISIONS.md`.
- `scenarios/`: generated per-seed parameter files (T2.1), built with `seed_generator.py`:
  ```bash
  python3 sim/seed_generator.py --scenario S2 --seed 101 --out sim/scenarios/S2/101.yaml
  ```
- The conversion from these parameters into HuNavSim's agent YAML is TODO once T1.4 shows the wrapper's format.
- Overhead camera: a fixed camera covering the whole corridor (T1.5, T3.5).

S1: pedestrians ahead of the robot walking the same way, slower than the robot.
S2: pedestrians from the far end walking toward the robot.

## Corridor and scenarios (T1.5, Oct 25, 2026, Kumar)

### Run

    bash sim/launch_corridor.sh S1      # or S2

Needs HuNavSim built as in docs/install.md (T1.4) plus the wrapper patch below. The launcher sets the environment the wrapper's launch file needs, bridges /clock and /overhead_camera into ROS, ignores the phantom obstacles listed below, and stops the bridge on Ctrl+C.

### One-time setup on a new machine

    # 1. Apply our fixes to the HuNavSim Fortress wrapper, then rebuild it
    cd ~/hunav_ws/src/hunav_gazebo_fortress_wrapper && git apply ~/social-slm-nav/sim/patches/hunav_gazebo_fortress_wrapper_v2.0.patch
    # 2. Link our world, scenarios and behaviour trees into the wrapper
    W=~/hunav_ws/src/hunav_gazebo_fortress_wrapper
    ln -sf ~/social-slm-nav/sim/worlds/corridor.sdf $W/worlds/corridor.sdf
    ln -sf ~/social-slm-nav/sim/scenarios/corridor_s1.yaml $W/scenarios/corridor_s1.yaml
    ln -sf ~/social-slm-nav/sim/scenarios/corridor_s2.yaml $W/scenarios/corridor_s2.yaml
    for f in ~/social-slm-nav/sim/behavior_trees/*.xml; do ln -sf $f $W/behavior_trees/$(basename $f); done
    cd ~/hunav_ws && source /opt/ros/humble/setup.bash && colcon build --symlink-install --packages-select hunav_gazebo_fortress_wrapper

(If the T1.4 CMake edit was already made by hand, `git apply` refuses; in that case run `git checkout CMakeLists.txt` in the wrapper folder first.)

### Files

- worlds/corridor.sdf: 20 m x 3.0 m corridor along +x (x 0 to 20, y -1.5 to 1.5), walls 2 m high, placeholder model "robot" at (1, 0) for T1.6 to replace under the same name, overhead camera at 14 m (640x360, 10 Hz, topic overhead_camera). No <plugin> systems (see findings).
- scenarios/corridor_s1.yaml, corridor_s2.yaml: HuNavSim agent files, 2 Regular agents each, cyclic_goals false.
- behavior_trees/corridor_s{1,2}__agent_{1,2}_bt.xml: generated from the café agent tree with its goals replaced (HuNavSim loads <yaml_base_name>__agent_<id>_bt.xml from the wrapper's source folder).
- patches/hunav_gazebo_fortress_wrapper_v2.0.patch: our two fixes to the wrapper (see findings).

Starting values (also in DECISIONS.md): S1 agents start at x 5 and 7 and walk +x at 0.4 m/s to x 19. S2 agents start at x 18 and 16 and walk -x at 1.0 m/s to x 0.5. The robot must go faster than 0.4 m/s for S1 to be an overtaking scenario.

### Findings

- The HuNavSim world generator always inserts the Physics, Sensors (render engine ogre), UserCommands and SceneBroadcaster systems, plus a <physics> block with a 1 ms step and real_time_update_rate 1000. Base worlds must not declare these systems: declaring them twice loaded two Sensors systems and crashed Gazebo (OGRE "scene node agent1 already exists", exit 134) with the real-time factor near 0.
- Wrapper bug (patched): HuNavSystemPluginIGN::PreUpdate reads a.goals[0] for every agent every 1000 updates (unused debug code). With cyclic_goals false an agent's goal list is empty after its final goal, and Gazebo segfaulted (exit 139) about 3.5 min into S1, when both agents were near their goals. The patch skips agents with no goals. We keep cyclic_goals false so people do not walk back toward the robot.
- The plugin treats every entity without a box/sphere/cylinder shape as a 0.35 m obstacle at its centre. The corridor_walls model and the overhead camera sensor both sit at (10, 0), the middle of the corridor, so the launcher ignores them by name. The wall boxes themselves remain obstacles.
- Before the patch run, people stayed inside the corridor (|y| < 1 in S1) and walked at the configured speed (agent2 about 0.39 m/s against max_vel 0.4, measured from /people over 15 s wall at RTF 0.65).
- Overhead camera reduced from 1280x720 to 640x360 to limit software rendering cost in the VM (no GPU); it shows the whole corridor (screenshot in the PR). RTF in the VM in S1: 0.65 to 0.73.
- After a Gazebo crash the ROS 2 daemon can stop answering (`ros2 topic echo` fails with "!rclpy.ok()"). Fix: ros2 daemon stop; ros2 daemon start.
- A second terminal must source ~/hunav_ws/install/setup.bash as well as ROS, or people_msgs is unknown.

### Check outputs, S1 with the patch (VM 4421: 12 GB, 6 CPUs, no GPU)
```
$ crash/abort lines in the S1 launch log (Segmentation fault | process has died | already exists)
0
$ /people positions every 30 s wall
== t+0s wall
- name: agent2
    x: 8.971054514108838
    y: 0.6284758690008381
- name: agent1
    x: 6.886427695052733
    y: -0.7456376717820151
== t+30s wall
- name: agent2
    x: 16.854497030350693
    y: -0.22681647144957193
- name: agent1
    x: 12.600160950414624
    y: -0.10654581280407104
== t+60s wall
- name: agent2
    x: 13.920926406538065
    y: 0.5548940083841101
- name: agent1
    x: 18.597985873629302
    y: -0.07262764749126355
== t+90s wall
- name: agent2
    x: 13.017613729256873
    y: -0.5059577243428502
- name: agent1
    x: 17.678536423961518
    y: -0.9210778334205562
== t+120s wall
- name: agent2
    x: 18.266078923652927
    y: -0.354497764238861
- name: agent1
    x: 13.083329889018813
    y: -0.47955952624813886
== t+150s wall
- name: agent2
    x: 10.679748381596742
    y: 0.38526289599264557
- name: agent1
    x: 5.487816306559531
    y: -0.10516513272094345
== t+180s wall
== t+210s wall
== t+240s wall
$ obstacles registered by the HuNavSim plugin
Obstacle name: agent1, position [0,0]
Obstacle name: base_link, position [1,0]
Obstacle name: c, position [1,0]
Obstacle name: end_c, position [20.1,0]
Obstacle name: end_v, position [20.1,0]
Obstacle name: left_c, position [10,1.6]
Obstacle name: left_v, position [10,1.6]
Obstacle name: right_c, position [10,-1.6]
Obstacle name: right_v, position [10,-1.6]
Obstacle name: robot, position [1,0]
Obstacle name: start_c, position [-0.1,0]
Obstacle name: start_v, position [-0.1,0]
Obstacle name: v, position [1,0]
$ ign service -l | grep /control
```

### Status (corrected after reading the patched S1 run)

- The patch stops the segfault, but S1 does NOT pass yet:
  1. After reaching its final goal (x ~18.6 at t+60 s wall) each agent turns round and walks back toward the start (agent1 at x 5.5 by t+150 s). With cyclic_goals false and no goals left, HuNavSim apparently sends the agent back toward the origin or its start.
  2. Gazebo froze about 3 min into the run with no crash in the log (/people stopped after t+150 s). Cause not confirmed. No /compute_agents failures were logged, and the launch log ends at "Enabling camera sensor: 'overhead_camera::link::overhead'" with nothing after it (output may be unflushed). Next test: run S1 for 5 min with the overhead_camera model removed; if it no longer freezes, the camera's software rendering in the VM is the cause, and the camera should only be enabled for recording runs (T3.5), ideally on the GPU node. Also log `ign topic -e -t /stats` every 30 s to see whether RTF decays before the freeze.
- Proposal for T1.5 (to agree): open both corridor ends and put goals far outside (S1 x 40, S2 x -20), with the run time limit shorter than the time people need to reach them, so no agent ever reaches its final goal during a run.
- S2: files written, not yet run.
