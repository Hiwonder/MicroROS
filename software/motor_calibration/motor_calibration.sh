#!/bin/bash

source /home/ubuntu/ros2_ws/env.sh
exec python3 /home/ubuntu/software/motor_calibration/motor_calibration_ui.py "$@"
