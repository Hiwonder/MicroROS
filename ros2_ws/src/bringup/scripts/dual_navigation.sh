#!/bin/bash

MAP="${1:-map_01}"
MASTER_NS="${MASTER_NS:-robot_1}"     # 出图的车（起 map_server）
SLAVE_NS="${SLAVE_NS:-robot_2}"       # 复用 /map 的车
SLAVE_DELAY="${SLAVE_DELAY:-25}"      # 第二套导航错开启动，避开第一套的加载高峰
ENV_SH="${HOME}/ros2_ws/env.sh"
NAV_PKG="${HOME}/ros2_ws/src/navigation"
RVIZ_SRC="${NAV_PKG}/rviz/${RVIZ_CONFIG:-navigation_desktop.rviz}"
RVIZ_OUT="/tmp/navigation_dual_${MASTER_NS}_${SLAVE_NS}.rviz"

# 先等该车 ESP32 的雷达数据到了再起它的导航：ESP32 没连上 agent 时在这里就能看出来。
# （旧版 sclidar_topic 收不到数据会永久卡死，2026-12-04 已修成断流后自动恢复，这里只是多一层保险。）
nav_cmd() {  # $1=namespace $2=启动前等待秒数
  echo "source ${ENV_SH}; export ROS_NAMESPACE=/$1 MASTER=/${MASTER_NS}; sleep $2; until timeout 6 ros2 topic echo /$1/esp32_scan --once --qos-reliability best_effort >/dev/null 2>&1; do echo 等待 /$1/esp32_scan 数据，请检查这台车的 ESP32 是否连上 agent; sleep 1; done; ros2 launch navigation navigation.launch.py map:=${MAP}; exec bash"
}

gnome-terminal \
--tab -t agent -e "bash -c 'source ${ENV_SH}; ros2 launch micro_ros_agent micro_ros_agent_launch.py; exec bash'" \
--tab -t "${MASTER_NS}" -e "bash -c '$(nav_cmd "${MASTER_NS}" 3)'" \
--tab -t "${SLAVE_NS}" -e "bash -c '$(nav_cmd "${SLAVE_NS}" "${SLAVE_DELAY}")'" \
--tab -t rviz -e "bash -c 'source ${ENV_SH}; python3 ${NAV_PKG}/tools/make_dual_rviz.py ${RVIZ_SRC} ${RVIZ_OUT} ${MASTER_NS} ${SLAVE_NS} && rviz2 -d ${RVIZ_OUT} --ros-args -r __node:=rviz_navigation -r __ns:=/${MASTER_NS}; exec bash'"
