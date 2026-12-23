cmake_minimum_required(VERSION 3.16)

# This project vendors all required components. Disable registry resolution so
# unrelated local manifests (for example esp32-camera/esp_jpeg) cannot block it.
set(ENV{IDF_COMPONENT_MANAGER} "0")

# Build only the application component and its dependency graph. The ESP-IDF
# installation on the validation host contains an extra esp32-camera component
# whose optional esp_jpeg header is unavailable when registry resolution is off.
set(COMPONENTS main)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(esp32s3_microros_basic)
