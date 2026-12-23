#!/bin/bash
source /home/ubuntu/ros2_ws/env.sh
exec python3 /home/ubuntu/software/collect_picture/main.py "$@"
