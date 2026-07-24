cmake_minimum_required(VERSION 3.0.2)
project(multi_lidar_calibration)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  geometry_msgs
  pcl_conversions
  pcl_ros
  tf2
  tf2_ros
  message_filters
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES multi_lidar_calibration_icp multi_lidar_calibration_ndt
  CATKIN_DEPENDS roscpp sensor_msgs geometry_msgs pcl_conversions pcl_ros tf2 tf2_ros message_filters
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
  set(CMAKE_CXX_EXTENSIONS OFF)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()


# Declare a C++ executable

add_library(multi_lidar_calibration_icp SHARED
  src/multi_lidar_calibration_icp.cpp
)
target_link_libraries(multi_lidar_calibration_icp ${catkin_LIBRARIES})

add_executable(
  multi_lidar_calibration_icp_node
  src/multi_lidar_calibration_icp_node.cpp
)

target_link_libraries(
  multi_lidar_calibration_icp_node
  multi_lidar_calibration_icp
  ${catkin_LIBRARIES}
)

add_library(multi_lidar_calibration_ndt SHARED
  src/multi_lidar_calibration_ndt.cpp
)
target_link_libraries(multi_lidar_calibration_ndt ${catkin_LIBRARIES})

add_executable(
  multi_lidar_calibration_ndt_node
  src/multi_lidar_calibration_ndt_node.cpp
)

target_link_libraries(
  multi_lidar_calibration_ndt_node
  multi_lidar_calibration_ndt
  ${catkin_LIBRARIES}
)

install(TARGETS
  multi_lidar_calibration_icp
  multi_lidar_calibration_ndt
  multi_lidar_calibration_icp_node
  multi_lidar_calibration_ndt_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
