#!/usr/bin/env bash
set -euo pipefail

goal_topic="/goal_pose"
duration="0"
log_root="$HOME/ros2_ws/nav_debug_logs"

usage() {
  printf 'Usage: %s [--goal-topic TOPIC] [--duration SECONDS] [--log-dir DIR]\n' "$0"
  printf '\n'
  printf 'Wait for a navigation goal, then record useful debug topics to log files.\n'
  printf '\n'
  printf 'Options:\n'
  printf '  --goal-topic TOPIC   Goal topic to wait for. Default: /goal_pose\n'
  printf '  --duration SECONDS   Stop automatically after N seconds. Default: 0, run until Ctrl-C\n'
  printf '  --log-dir DIR        Directory for run folders. Default: ~/ros2_ws/nav_debug_logs\n'
  printf '  -h, --help           Show this help\n'
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    --goal-topic)
      goal_topic="${2:?missing value for --goal-topic}"
      shift 2
      ;;
    --duration)
      duration="${2:?missing value for --duration}"
      shift 2
      ;;
    --log-dir)
      log_root="${2:?missing value for --log-dir}"
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      printf 'Unknown option: %s\n\n' "$1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

if ! command -v ros2 >/dev/null 2>&1; then
  printf 'ros2 command not found. Source your ROS 2 environment first.\n' >&2
  exit 1
fi

timestamp="$(date +%Y%m%d_%H%M%S)"
run_dir="${log_root%/}/nav_debug_${timestamp}"
mkdir -p "$run_dir"

goal_log="$run_dir/goal_pose.yaml"
meta_log="$run_dir/topic_info.txt"

printf 'Waiting for one message on %s ...\n' "$goal_topic"
printf 'Logs will be written to: %s\n' "$run_dir"

ros2 topic echo --once "$goal_topic" > "$goal_log"

printf 'Goal received. Saved to: %s\n' "$goal_log"
printf 'Starting topic collectors. Press Ctrl-C to stop.\n'

pids=()

stop_collectors() {
  if [[ ${#pids[@]} -gt 0 ]]; then
    printf '\nStopping collectors...\n'
    for pid in "${pids[@]}"; do
      if kill -0 "$pid" >/dev/null 2>&1; then
        kill "$pid" >/dev/null 2>&1 || true
      fi
    done
    wait "${pids[@]}" >/dev/null 2>&1 || true
  fi
  printf 'Done. Logs are in: %s\n' "$run_dir"
}

trap stop_collectors EXIT INT TERM

record_topic() {
  local name="$1"
  shift
  local out_file="$run_dir/${name}.log"

  {
    printf '### command: ros2 topic echo'
    printf ' %q' "$@"
    printf '\n'
    printf '### started_at: %s\n\n' "$(date --iso-8601=seconds)"
    exec stdbuf -oL -eL ros2 topic echo "$@"
  } > "$out_file" 2>&1 &

  pids+=("$!")
  printf '  %-28s -> %s\n' "$name" "$out_file"
}

{
  printf '### collected_at: %s\n' "$(date --iso-8601=seconds)"
  printf '### goal_topic: %s\n\n' "$goal_topic"
  for topic in /controller/cmd_vel /ros_robot_controller/set_motor /odom_raw /odom_rf2o; do
    printf '===== %s =====\n' "$topic"
    ros2 topic info -v "$topic" 2>&1 || true
    printf '\n'
  done
} > "$meta_log"

record_topic "controller_cmd_vel" /controller/cmd_vel
record_topic "ros_robot_controller_set_motor" /ros_robot_controller/set_motor
record_topic "odom_raw_twist" /odom_raw --field twist.twist
record_topic "odom_rf2o" /odom_rf2o

if [[ "$duration" != "0" ]]; then
  printf 'Collecting for %s seconds...\n' "$duration"
  sleep "$duration"
else
  while true; do
    sleep 3600
  done
fi
