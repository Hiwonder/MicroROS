cmake_minimum_required(VERSION 3.8)
project(ros_robot_controller_msgs)

if(POLICY CMP0148)
  cmake_policy(SET CMP0148 OLD)
endif()

find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PWMServoState.msg"
  "msg/SetPWMServoState.msg"
  "msg/GetPWMServoCmd.msg"
  "msg/ServoPosition.msg"
  "msg/ServosPosition.msg"
  "msg/BusServoState.msg"
  "msg/SetBusServoState.msg"
  "msg/GetBusServoCmd.msg"
  "msg/RGBState.msg"
  "msg/RGBStates.msg"
  "msg/BuzzerControl.msg"
  "msg/BuzzerState.msg"
  "msg/MotorState.msg"
  "msg/MotorsState.msg"
  "srv/GetPWMServoState.srv"
  "srv/GetBusServoState.srv"
  "srv/LowVoltageAlarm.srv"
  "srv/MotorCalibrate.srv"
  DEPENDENCIES std_msgs
)

ament_package()
