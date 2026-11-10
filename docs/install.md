# Install log (T1.3, T1.4)

Write **every command you actually ran** here, in order, so the next machine takes minutes. The steps below are the starting point from the official docs; correct them as you go.

Target: Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress.

## Quick start: new 4421 lab VM (read this first)

On the EECS host (EA or Crimson machine), with the VM shut down:

    eecsvm install 4421    # once; never run eecsvm reset unless you want to delete all your VMs
    VBoxManage modifyvm 4421 --memory 12288 --cpus 6
    eecsvm start 4421

Inside the VM:

    git clone git@github.com:manglam8/social-slm-nav.git ~/social-slm-nav
    cd ~/social-slm-nav && bash scripts/setup_node.sh    # must end with "Setup OK"

Do not start with the plain `sudo apt install ...` commands in section 1. On the 4421 image they fail with EXPKEYSIG F42ED6FBAB17C654 and then 404 errors, because the image's ROS signing key has expired; `setup_node.sh` refreshes the key first. Sections 1 and 2 are the original template, kept for reference; the log at the end records what was actually run.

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

## 4. Nav2 social costmap plugin and the B1 robot (T1.6)

https://github.com/robotics-upo/nav2_social_costmap_plugin (branch humble). It subscribes to `people_msgs/People` on `/people`.

Build it in its own workspace, `~/deps_ws`, overlaid on `~/hunav_ws`: the plugin needs `people_msgs`, which comes from `~/hunav_ws` (section 3), so `rosdep` must skip it. Apply our patch before building: without it, Nav2 never plans while `/people` is empty (see `DECISIONS.md`, T1.6b).

```bash
mkdir -p ~/deps_ws/src && cd ~/deps_ws/src
git clone -b humble https://github.com/robotics-upo/nav2_social_costmap_plugin.git
git -C nav2_social_costmap_plugin apply ~/social-slm-nav/sim/patches/nav2_social_costmap_plugin_humble.patch
cd ~/deps_ws
source /opt/ros/humble/setup.bash && source ~/hunav_ws/install/setup.bash
rosdep install --from-paths src --ignore-src -r -y --skip-keys people_msgs
colcon build --symlink-install
```

Built the plugin before Nov 10? Stop Nav2, apply the patch, then `colcon build --symlink-install --packages-select nav2_social_costmap_plugin`.

In every new terminal, `source ~/social-slm-nav/scripts/b1_env.sh` loads the whole chain (`/opt/ros/humble`, then `~/hunav_ws`, then `~/deps_ws`). Don't source it in a terminal you use to rebuild `~/hunav_ws`.

### Run B1

The robot is the model `robot` in `sim/worlds/corridor.sdf`: DiffDrive moves it from `/cmd_vel`, and OdometryPublisher reports its true pose. There is no laser; both costmaps read the walls from `sim/maps/corridor.yaml` (regenerate it with `python3 sim/maps/make_corridor_map.py`).

```bash
bash sim/launch_corridor.sh S1   # terminal 1 (or S2); empty corridor: bash sim/launch_empty.sh
bash scripts/b1_bringup.sh       # terminal 2: bridge, map server, Nav2 with configs/b1_nav2.yaml
rviz2 -d /opt/ros/humble/share/nav2_bringup/rviz/nav2_default_view.rviz --ros-args -p use_sim_time:=true
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: map}, pose: {position: {x: 18.0, y: 0.0}, orientation: {w: 1.0}}}}"
```

map -> odom comes from the HuNavSim launch file (or from `launch_empty.sh`), and odom -> base_link comes from the robot, so no static transforms are needed by hand.

Checks (Nov 10, VM 4421):

- [x] Empty corridor, goals at x 2 and x 18 in turn: 5 out of 5 succeeded.
- [x] RViz shows cost around each pedestrian in S1 and S2 while the robot drives; in S2 Nav2 steers around the oncoming pedestrians.
- [x] No TF extrapolation warnings over a full S1 run, so no `/people` relay is needed.
- [x] `ros2 param get /local_costmap/local_costmap social_layer.amplitude` returns 254.0.

Notes:

- In the empty corridor the layer logs `SocialLayer::updateCosts. No people` on every update. That's expected.
- Restart RViz after restarting the simulation: `/clock` starts again from 0, and RViz may stop showing goals or costmaps.
- `launch_corridor.sh` can leave its `/clock` bridge running after Ctrl+C; check with `pgrep -af parameter_bridge` before the next run. `b1_bringup.sh` and `launch_empty.sh` clean up after themselves.
- `/people` stamps are wall time, not sim time (issue #9). B1 is not affected (see the checks above).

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

## Log: lab VM, Oct 25, 2026 (Kumar, host ea04, eecsvm 4421)

Base image: Ubuntu 22.04.5 with ROS 2 Humble (ros-humble-desktop 0.10.0, July 2024 build); colcon present. Not installed: Nav2, ros_gz, rosdep, Gazebo. sudo works for user "common".

On the EECS host, with the VM shut down ("Send the shutdown signal"). Image default was 4096 MB and 2 CPUs:

    VBoxManage modifyvm 4421 --memory 12288 --cpus 6
    eecsvm start 4421

Then, inside the VM, run `bash scripts/setup_node.sh`: it does everything below in one go. The steps below record what was done by hand the first time.

Inside the VM. The first apt update failed with EXPKEYSIG F42ED6FBAB17C654 (the image's ROS key had expired), and every ROS package then returned 404 because apt fell back to the image's old index. Nothing was installed by that attempt. Fix and install:

    sudo wget -qO /usr/share/keyrings/ros-archive-keyring.gpg https://raw.githubusercontent.com/ros/rosdistro/master/ros.key
    sudo apt update
    sudo apt full-upgrade -y
    sudo apt install -y ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-ros-gz python3-colcon-common-extensions python3-rosdep git lsb-release wget gnupg
    sudo rosdep init && rosdep update

Gazebo: ros-humble-ros-gz pulled in Gazebo Sim 6.18.0 (Fortress), so the OSRF repository step was not needed.

Checks passed: nav2_mppi_controller, nav2_smac_planner and ros_gz_bridge listed; `timeout 20 ign gazebo -s -r shapes.sdf` exited 124 (ran the full 20 s); `bash scripts/setup_node.sh` ended with "Setup OK" (installed versions: navigation2 1.1.20, ros-gz 0.244.26).

Disk: /opt/ros/humble is 366 MB; / went from 20G to 21G used (df, rounded), 17 GB free of 39 GB after install.

Review run (Huiling, Oct 26, host ruby, 4421 VM with 12 GB / 6 CPUs): `bash scripts/setup_node.sh` ended with "Setup OK" without help; nav2_mppi_controller and nav2_smac_planner listed; `ign gazebo shapes.sdf` opens in the GUI; headless test exits 124. Disk after the script: 39G size, 21G used, 16G available; /opt/ros/humble 366M. Her "after" matches ours (21G used), which supports the 20G "before" figure, but an independent "before" (`df -h /` before running the script) is still to be measured on the next fresh VM.
