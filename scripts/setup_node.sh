#!/usr/bin/env bash
# One-command setup for Ubuntu 22.04 with ROS 2 Humble already installed
# (for example the EECS 4421 VM image). Needs sudo. Safe to rerun.
set -euo pipefail

if ! ls /etc/apt/sources.list.d/ | grep -q ros2; then
  echo "No ROS 2 apt source. Install ROS 2 Humble first: https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html"
  exit 1
fi

# The 4421 image ships an expired ROS signing key (EXPKEYSIG F42ED6FBAB17C654). Refresh it.
if grep -qs "signed-by=/usr/share/keyrings/ros-archive-keyring.gpg" /etc/apt/sources.list.d/ros2.list; then
  sudo wget -qO /usr/share/keyrings/ros-archive-keyring.gpg https://raw.githubusercontent.com/ros/rosdistro/master/ros.key
fi

sudo apt update
sudo apt full-upgrade -y
sudo apt install -y ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-ros-gz \
  python3-colcon-common-extensions python3-rosdep git lsb-release wget gnupg

# Gazebo Fortress: add the OSRF repo only if ros-gz did not already bring a working "ign gazebo".
if ! ign gazebo --version > /dev/null 2>&1; then
  sudo wget https://packages.osrfoundation.org/gazebo.gpg -O /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
  echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
  sudo apt update && sudo apt install -y ignition-fortress
fi

[ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || sudo rosdep init
rosdep update

set +u; source /opt/ros/humble/setup.bash; set -u
for p in nav2_mppi_controller nav2_smac_planner ros_gz_bridge; do
  ros2 pkg prefix "$p" > /dev/null 2>&1 || { echo "missing $p"; exit 1; }
done
ign gazebo --version
echo "Setup OK"
