# Source before any HuNavSim launch:  source ~/social-slm-nav/sim/hunav_env.sh
# The wrapper's launch file crashes if GZ_SIM_RESOURCE_PATH / GAZEBO_RESOURCE_PATH are unset (T1.4 log).
source /opt/ros/humble/setup.bash
source ~/hunav_ws/install/setup.bash
WR=$HOME/hunav_ws/install/hunav_gazebo_fortress_wrapper
export GZ_SIM_RESOURCE_PATH=$WR/share/hunav_gazebo_fortress_wrapper/worlds:${GZ_SIM_RESOURCE_PATH:-}
export IGN_GAZEBO_RESOURCE_PATH=$WR/share/hunav_gazebo_fortress_wrapper/worlds:${IGN_GAZEBO_RESOURCE_PATH:-}
export GAZEBO_RESOURCE_PATH=${GAZEBO_RESOURCE_PATH:-}
export IGN_GAZEBO_SYSTEM_PLUGIN_PATH=$WR/lib:${IGN_GAZEBO_SYSTEM_PLUGIN_PATH:-}
export GZ_SIM_SYSTEM_PLUGIN_PATH=$WR/lib:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
