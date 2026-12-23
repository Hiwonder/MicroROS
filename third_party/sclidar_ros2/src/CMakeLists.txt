cmake_minimum_required(VERSION 3.5)
project(sclidar_ros2)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

set(SDK_PATH "./src/")

FILE(GLOB SDK_SRC
  "${SDK_PATH}*.cpp"
)
list(FILTER SDK_SRC EXCLUDE REGEX ".*/main\\.cpp$")
list(FILTER SDK_SRC EXCLUDE REGEX ".*/main_topic\\.cpp$")

include_directories(
  ${PROJECT_SOURCE_DIR}/include/m1ct_d2
)

add_executable(sclidar ${SDK_SRC} ${SDK_PATH}main.cpp)
add_executable(sclidar_topic ${SDK_SRC} ${SDK_PATH}main_topic.cpp)

ament_target_dependencies(sclidar
  "rclcpp"
  "sensor_msgs"
  "std_msgs"
  "visualization_msgs"
  "geometry_msgs"
)

ament_target_dependencies(sclidar_topic
  "rclcpp"
  "sensor_msgs"
  "std_msgs"
  "visualization_msgs"
  "geometry_msgs"
)

install(TARGETS
  sclidar
  sclidar_topic
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
