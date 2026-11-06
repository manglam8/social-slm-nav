# Source (do not run) in every new terminal before using B1: source scripts/b1_env.sh
# Order matters: system ROS, then HuNavSim (people_msgs), then the social costmap plugin.
source /opt/ros/humble/setup.bash
source ~/hunav_ws/install/setup.bash
source ~/deps_ws/install/setup.bash
