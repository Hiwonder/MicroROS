#!/bin/bash


source /home/ubuntu/ros2_ws/env.sh
exec python3 /home/ubuntu/software/pwm_servo_control/servo_ui.py "$@"
