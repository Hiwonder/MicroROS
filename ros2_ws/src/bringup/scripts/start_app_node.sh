#!/bin/bash

source /home/ubuntu/ros2_ws/env.sh || exit 1
# 手机 App 固定根命名空间，必须为空（覆盖 .typerc / 外部环境）
export ROS_NAMESPACE=

if [[ "${MICROROS_MODE^^}" != "AP" ]]; then
    echo "MICROROS_MODE=${MICROROS_MODE:-未设置}，跳过启动。"
    exit 0
fi

pids=()
cleanup() {
    trap - EXIT
    if (( ${#pids[@]} )); then
        kill -TERM "${pids[@]}" 2>/dev/null || true
        wait "${pids[@]}" 2>/dev/null || true
    fi
}
trap cleanup EXIT
trap 'exit 0' INT TERM

# 手机 App 固定根命名空间，不透传 ROS_NAMESPACE
ros2 launch micro_ros_agent micro_ros_agent_launch.py &
pids+=("$!")
ros2 launch bringup bringup.launch.py start_agent:=false &
pids+=("$!")

wait -n "${pids[@]}"
exit 1
