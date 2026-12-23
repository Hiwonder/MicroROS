cmake_minimum_required(VERSION 3.8)
project(ros_robot_controller_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MotorState.msg"
  "msg/MotorsState.msg"
  "msg/PWMServoState.msg"
  "msg/SetPWMServoState.msg"
  "msg/BuzzerControl.msg"
  "msg/BuzzerState.msg"
  "msg/GetPWMServoCmd.msg"
  "srv/LowVoltageAlarm.srv"
  "srv/GetPWMServoState.srv"
  "srv/MotorCalibrate.srv"
  "srv/CameraConfig.srv"
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
