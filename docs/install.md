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

Then clone into `ros2_ws/src/` and build:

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
- [ ] `ros2 topic list` shows the people topics. Write here which topic carries positions and velocities: `TODO`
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
