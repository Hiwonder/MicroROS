#!/bin/bash
gnome-terminal \
--tab -e "bash -c 'source ~/ros2_ws/env.sh; ros2 launch slam slam.launch.py enable_save:=false'" \
--tab -e "bash -c 'source ~/ros2_ws/env.sh; sleep 10; ros2 launch peripherals teleop_key_control.launch.py'" \
--tab -e "bash -c 'source ~/ros2_ws/env.sh; sleep 10; ros2 launch slam rviz_slam.launch.py rviz_config:=slam_desktop.rviz'"
