#!/bin/bash

MAP="${1:-map_01}"
RVIZ_CONFIG="${RVIZ_CONFIG:-navigation_desktop.rviz}"
ENV_SH="${HOME}/ros2_ws/env.sh"

gnome-terminal \
--tab -e "bash -c 'source ${ENV_SH}; ros2 launch navigation rviz_navigation.launch.py rviz_config:=${RVIZ_CONFIG}; exec bash'" \
--tab -e "bash -c 'source ${ENV_SH}; ros2 launch navigation navigation.launch.py map:=${MAP}; exec bash'"
