cmake_minimum_required(VERSION 3.8)
project(peripherals)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(OpenCV REQUIRED)

# Python 包（原 ament_python 入口保留）
ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS peripherals/teleop_key_control.py
  DESTINATION lib/${PROJECT_NAME} RENAME teleop_key_control)
install(PROGRAMS peripherals/joystick_control.py
  DESTINATION lib/${PROJECT_NAME} RENAME joystick_control)
install(PROGRAMS peripherals/tf_broadcaster_imu.py
  DESTINATION lib/${PROJECT_NAME} RENAME tf_broadcaster_imu)

add_executable(compressed_to_raw src/compressed_to_raw.cpp)
target_include_directories(compressed_to_raw PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(compressed_to_raw
  ${OpenCV_LIBS}
  turbojpeg
)
ament_target_dependencies(compressed_to_raw rclcpp sensor_msgs)

install(TARGETS compressed_to_raw
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL)

ament_package()
