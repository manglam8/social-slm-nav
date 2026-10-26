# Install log (T1.3, T1.4)

Write **every command you actually ran** here, in order, so the next machine takes minutes. The steps below are the starting point from the official docs; correct them as you go.

Target: Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress.

## 1. ROS 2 Humble and Nav2 (T1.3)

Follow the official Debian install guide:
https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html

Then:

```bash
sudo apt install ros-humble-desktop ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-ros-gz
```

## 2. Gazebo Fortress (T1.3)

Guide: https://gazebosim.org/docs/fortress/install_ubuntu (package `ignition-fortress`).

```bash
sudo apt install ignition-fortress
```

Checks:

- [ ] `ign gazebo shapes.sdf` opens a world
- [ ] `ros2 pkg list | grep -E "nav2_mppi_controller|nav2_smac_planner"` lists both

## 3. HuNavSim v2.0 with the Fortress wrapper (T1.4)

Follow the HuNavSim README: https://github.com/robotics-upo/hunav_sim (branch v2.0). It lists these dependencies:

- `lightsfm`: https://github.com/robotics-upo/lightsfm (`make`, then `sudo make install`)
- ROS 2 `people_msgs`, copied into the workspace (link in the HuNavSim README)
- BehaviorTree.CPP and BehaviorTree.ROS2 (links in the HuNavSim README)

We build HuNavSim in its own workspace, ~/hunav_ws, not in ros2_ws/src. The exact steps are in "Log: HuNavSim v2.0 (T1.4)" at the end of this file. Original template:

```bash
cd ros2_ws/src
git clone -b v2.0 https://github.com/robotics-upo/hunav_sim.git
git clone -b v2.0 https://github.com/robotics-upo/hunav_gazebo_fortress_wrapper.git
cd ..
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

If the build still fails after one full day, use the containers instead and log it in `DECISIONS.md`:
https://github.com/robotics-upo/hunavsim_containers/tree/v2.0

Checks:

- [ ] Example world launches and people walk
- [ ] `ros2 topic list` shows the people topics. Positions and velocities are on `/people` (people_msgs/People, frame `map`); see the T1.4 log
- [ ] `hunav_evaluator` writes one results file

## 4. Nav2 social costmap plugin (T1.6)

https://github.com/robotics-upo/nav2_social_costmap_plugin (Humble). It subscribes to `people_msgs/People` on `/people` by default.

```bash
cd ros2_ws/src
git clone -b humble https://github.com/robotics-upo/nav2_social_costmap_plugin.git
```

## 5. Ollama (T1.8)

Install from https://ollama.com, then:

```bash
ollama pull qwen2.5:0.5b
ollama pull llama3.2:1b
ollama pull llama3.2:3b
```

## Commands actually run

| Date | Machine | Command | Notes |
| --- | --- | --- | --- |
| | | | |

## Log: HuNavSim v2.0 (T1.4), Oct 25, 2026 (Kumar, 4421 VM on ea04)

HuNavSim is built in its own workspace, ~/hunav_ws, so third-party code never enters our repo.

    # lightsfm is header-only: make install just copies headers to /usr/local/include/lightsfm
    mkdir -p ~/deps && cd ~/deps && git clone --depth 1 https://github.com/robotics-upo/lightsfm.git
    cd lightsfm && make && sudo make install

    mkdir -p ~/hunav_ws/src && cd ~/hunav_ws/src
    git clone --depth 1 -b v2.0 https://github.com/robotics-upo/hunav_sim.git
    git clone --depth 1 -b v2.0 https://github.com/robotics-upo/hunav_gazebo_fortress_wrapper.git
    touch hunav_sim/hunav_behavior_tree_generator/COLCON_IGNORE   # needs the Gazebo Classic wrapper and OpenAI; not used
    touch hunav_sim/hunav_rviz2_panel/COLCON_IGNORE               # GUI agent editor; not needed
    sed -i '/LIBRARY DESTINATION ${ignition-gazebo6_PLUGIN_PATH}/d' hunav_gazebo_fortress_wrapper/CMakeLists.txt   # second install path pointed into Gazebo's system plugin folder

    # people_msgs: not available from apt for Humble, so only that package is copied from source
    git clone --depth 1 -b ros2 https://github.com/wg-perception/people.git ~/deps/people
    cp -r ~/deps/people/people_msgs ~/hunav_ws/src/

    cd ~/hunav_ws && source /opt/ros/humble/setup.bash
    rosdep install --from-paths src --ignore-src -r -y
    sudo apt install -y python3-pandas python3-matplotlib ros-humble-angles   # evaluator needs these; not declared in its package.xml
    colcon build --symlink-install     # 6 packages finished in 37.9 s; warnings only, no errors

    # Launch the café example: source the environment first and pass BOTH arguments
    source ~/social-slm-nav/sim/hunav_env.sh
    ros2 launch hunav_gazebo_fortress_wrapper simulation_fortress.launch.py environment_name:=cafe configuration_file:=cafe_agents.yaml

    # Evaluator check (second terminal): bridge /clock first, then record ~30 s
    source ~/social-slm-nav/sim/hunav_env.sh
    ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock &
    ros2 run hunav_evaluator hunav_evaluator_node --ros-args \
      --params-file $(ros2 pkg prefix hunav_evaluator)/share/hunav_evaluator/config/metrics.yaml \
      -p result_path:=$HOME/social-slm-nav/runs/t14_eval/ &
    ros2 service call /hunav_start_recording hunav_msgs/srv/StartEvaluation "{experiment_tag: 't14', run_id: 1, robot_goal: {header: {frame_id: map}, pose: {position: {x: 0.0, y: 0.0}}}}"
    sleep 30; ros2 service call /hunav_stop_recording std_srvs/srv/Empty

Findings:

- The wrapper README's launch command (cafe_fortress_test.launch.py) does not exist. The working launch file is simulation_fortress.launch.py, and its default arguments point to files that are not in the repo (cafe_test.sdf, agents_test.yaml), so environment_name and configuration_file must be passed.
- The launch file crashes with "environment variable 'GZ_SIM_RESOURCE_PATH' does not exist" unless the resource variables are already set. sim/hunav_env.sh sets them.
- Nothing bridges Gazebo's /clock into ROS by default. With use_sim_time: true, ROS time stays at 0 and timer-based nodes (the evaluator at frequency > 0, later Nav2 and our logger) never run. Fix: ros2 run ros_gz_bridge parameter_bridge /clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock
- hunav_evaluator imports pandas, matplotlib and angles without declaring them in package.xml, so rosdep misses them.
- The evaluator's default result_path is a folder on the HuNavSim authors' machine; pass -p result_path:=... . Without a map server it skips the "surprise" metrics (warning in its log).
- BehaviorTree.CPP v4 (4.10.0, used by HuNavSim) and v3 (3.8.7, used by Nav2) are both installed from apt without conflict. BehaviorTree.ROS2 is not needed.
- The Fortress wrapper is marked "work in progress" and has no ROS-drivable robot: a standing actor ("Paco") plays the robot. T1.6 has to add a Nav2-drivable model.
- /people header stamps are wall-clock time, not simulation time (stamp.sec matched today's date while Gazebo ran at RTF ~0.48). Nodes using use_sim_time must not compare /people stamps with /clock.
- /people publishes at ~620 Hz (launch default plugin update_rate 1000). Recording it raw will make bags large; rate to be decided in T1.5/T1.10.
- /people z values are not meaningful (position z ~ -2.35, velocity z ~ -74); only x and y are used.
- Real-time factor on the 4421 VM (12 GB, 6 CPUs, no GPU) was 0.48 with one walking agent; phase-2 latency effects depend on this.
- The café models downloaded from Gazebo Fuel on the first launch, so the York network did not block Fuel.
- cafe_agents.yaml has agents 1 and 3 commented out, so one person walks in the café example.
- The evaluator wrote metrics.csv, metrics_steps_t14_1.csv and the files for behaviour 1 (the only behaviour present), then crashed in the stop service: ZeroDivisionError in avg_pedestrian_velocity (hunav_metrics.py, line 783). No files exist for behaviours 2 to 6, consistent with it dividing by zero for a behaviour with no agents. The node exits after every stop, so the batch runner (T3.4) must start a fresh evaluator per run, or T2.4 adds a guard.
- time_to_reach_goal was 28.65 s for a recording of about 30 s wall-clock time at RTF 0.48 (about 14 s simulated). The evaluator appears to use wall-clock message stamps, so time-based metrics would be off by the RTF whenever RTF < 1. To be confirmed and handled in T2.4.
- path_length and robot speeds are 0 because the "robot" (Paco) is a static actor.

Check outputs:
```
$ ros2 topic list | grep -iE "people|human|robot_states"
/human_states
/people
/robot_states
$ ros2 topic echo /people --once   (first 25 lines)
header:
  stamp:
    sec: 1792977339
    nanosec: 735129623
  frame_id: map
people:
- name: agent2
  position:
    x: -2.1269211552763694
    y: -2.481359001298504
    z: -2.3518803119659424
  velocity:
    x: -1.2672892808914185
    y: -1.2782713174819946
    z: -73.93360137939453
  reliability: 1.0
  tagnames:
  - id
  - group_id
  - behavior
  tags:
  - '2'
  - '-1'
  - '1'
---
$ ros2 topic hz /people   (last lines)
	min: 0.000s max: 0.011s std dev: 0.00127s window: 3786
average rate: 619.493
	min: 0.000s max: 0.011s std dev: 0.00132s window: 4345
$ ign service -l | grep /control
/world/cafe_world/control
/world/cafe_world/control/state
/world/cafe_world/playback/control
$ ign topic -e -t /stats -n 1 | grep real_time_factor   (VM: 12 GB, 6 CPUs, no GPU)
real_time_factor: 0.4832
$ dpkg -l | grep -E "behaviortree|people-msgs"
ros-humble-behaviortree-cpp 4.10.0-1jammy.20260908.003400
ros-humble-behaviortree-cpp-v3 3.8.7-1jammy.20260908.003336
$ ros2 topic echo /clock --once   (after the bridge)
clock:
  sec: 529
  nanosec: 449000000
---
$ evaluator log (Collected line)
Collected 19 messages of agents (rest of this log line was overwritten by interleaved output)
$ ls -la runs/t14_eval/
total 24
drwxrwxr-x 2 common common 4096 Oct 25 21:26 .
drwxrwxr-x 3 common common 4096 Oct 25 21:15 ..
-rw-rw-r-- 1 common common 1065 Oct 25 21:26 metrics_beh_1.csv
-rw-rw-r-- 1 common common 3633 Oct 25 21:26 metrics_beh_1_steps_t14_1.csv
-rw-rw-r-- 1 common common 1065 Oct 25 21:26 metrics.csv
-rw-rw-r-- 1 common common 3581 Oct 25 21:26 metrics_steps_t14_1.csv
```
