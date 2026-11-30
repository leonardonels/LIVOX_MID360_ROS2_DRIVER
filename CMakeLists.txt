# Copyright(c) 2020 livoxtech limited.

cmake_minimum_required(VERSION 3.14)
project(livox_mid360_driver)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wno-unused-parameter)
endif()

# Print version info
include(cmake/version.cmake)
project(${PROJECT_NAME} VERSION ${LIVOX_MID360_DRIVER_VERSION} LANGUAGES CXX)
message(STATUS "${PROJECT_NAME} version: ${LIVOX_MID360_DRIVER_VERSION}")

# find dependencies
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()
find_package(PCL REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# check apr
find_package(PkgConfig)
pkg_check_modules(APR apr-1)
if (APR_FOUND)
  message(${APR_INCLUDE_DIRS})
  message(${APR_LIBRARIES})
endif (APR_FOUND)

# generate custom msg headers
set(LIVOX_INTERFACES ${PROJECT_NAME}_msgs)
rosidl_generate_interfaces(${LIVOX_INTERFACES}
  "msg/CustomPoint.msg"
  "msg/CustomMsg.msg"
  "msg/LidarMetrics.msg"
  "msg/DriverMetrics.msg"
  DEPENDENCIES builtin_interfaces std_msgs
  LIBRARY_NAME ${PROJECT_NAME}
)

## Livox-SDK2: first the colcon workspace (src/LIVOX-SDK2 -> install/livox_sdk2, isolated or
## merged install), then a system install (/usr/local). -DLIVOX_SDK2_ROOT=<prefix> overrides both.
set(LIVOX_SDK2_HINTS
  ${LIVOX_SDK2_ROOT}
  ${CMAKE_INSTALL_PREFIX}/../livox_sdk2
  ${CMAKE_INSTALL_PREFIX}
  /usr/local)
find_library(LIVOX_LIDAR_SDK_LIBRARY
  NAMES livox_lidar_sdk_shared
  HINTS ${LIVOX_SDK2_HINTS}
  PATH_SUFFIXES lib
  REQUIRED)
find_path(LIVOX_LIDAR_SDK_INCLUDE_DIR
  NAMES "livox_lidar_api.h" "livox_lidar_def.h"
  HINTS ${LIVOX_SDK2_HINTS}
  PATH_SUFFIXES include
  REQUIRED)
message(STATUS "Livox-SDK2: ${LIVOX_LIDAR_SDK_LIBRARY}")

## PCL library
link_directories(${PCL_LIBRARY_DIRS})
add_definitions(${PCL_DEFINITIONS})

# livox ros2 driver target
ament_auto_add_library(${PROJECT_NAME} SHARED
  src/driver_node.cpp
  src/lidar_publisher.cpp
  src/lidar_data_source.cpp
  src/livox_lidar_source.cpp

  src/common/common.cpp
  src/common/cache_index.cpp
  src/common/lidar_data_queue.cpp
  src/common/imu_data_queue.cpp
  src/common/semaphore.cpp
  src/common/pub_handler.cpp
  src/common/driver_metrics.cpp

  src/config/summary_config_parser.cpp
  src/config/lidar_config_parser.cpp

  src/callbacks/lidar_common_callback.cpp
  src/callbacks/livox_lidar_callback.cpp
)

# link the custom msg typesupport (Humble and newer)
rosidl_get_typesupport_target(cpp_typesupport_target
  ${LIVOX_INTERFACES} "rosidl_typesupport_cpp")
target_link_libraries(${PROJECT_NAME} "${cpp_typesupport_target}")

# include directories
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/3rdparty>
  ${PCL_INCLUDE_DIRS}
  ${APR_INCLUDE_DIRS}
  ${LIVOX_LIDAR_SDK_INCLUDE_DIR}
)

# link libraries
target_link_libraries(${PROJECT_NAME}
  ${LIVOX_LIDAR_SDK_LIBRARY}
  ${PCL_LIBRARIES}
  ${APR_LIBRARIES}
)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "livox_ros::DriverNode"
  EXECUTABLE ${PROJECT_NAME}_node
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package(INSTALL_TO_SHARE
  config
  launch
)
