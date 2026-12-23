#!/usr/bin/env bash
# ROS setup / argcomplete are not nounset-safe (tab → COMPREPLY unbound).
# Keep caller's -u state; never force set -u on interactive shells.
__env_had_nounset=0
case $- in *u*) __env_had_nounset=1 ;; esac
set +u

source /opt/ros/humble/setup.bash
source ~/third_party/gmapping_ws/install/setup.bash
if [ -f "$HOME/third_party/sclidar_ros2/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "$HOME/third_party/sclidar_ros2/install/setup.bash"
fi
# shellcheck disable=SC1091
source "$HOME/ros2_ws/.typerc"
export LD_LIBRARY_PATH="$HOME/ros2_ws/src/peripherals/scripts:${LD_LIBRARY_PATH:-}"
if [ -f "$HOME/ros2_ws/install/setup.bash" ]; then
  source "$HOME/ros2_ws/install/setup.bash"
fi

# DDS for ROS 2 applications; the micro-ROS Agent launch overrides its child to Fast DDS.
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file://${HOME}/ros2_ws/src/navigation/config/cyclonedds_navigation.xml"

# Interactive: leave nounset off so ros2/colcon tab completion works.
# Non-interactive: restore caller's previous -u if they had it.
if [[ $- == *i* ]]; then
  set +u
elif (( __env_had_nounset )); then
  set -u
fi
unset __env_had_nounset
