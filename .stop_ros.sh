#!/bin/bash

pids=$(ps -eo pid=,cmd= | awk '/--ros-args/ || /(^|[^[:alnum:]_])ros2([^[:alnum:]_]|$)/ { print $1 }')
if [ -n "$pids" ]; then
  kill -9 $pids
fi
