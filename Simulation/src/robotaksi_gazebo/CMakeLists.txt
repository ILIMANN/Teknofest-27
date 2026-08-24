cmake_minimum_required(VERSION 3.8)
project(robotaksi_gazebo)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(can_msgs REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(robotaksi_can_vehicle_plugin SHARED
  src/robotaksi_can_vehicle_plugin.cpp
)
ament_target_dependencies(robotaksi_can_vehicle_plugin
  can_msgs
  gazebo_ros
  geometry_msgs
  nav_msgs
  rclcpp
  std_msgs
  tf2_ros
)

install(TARGETS robotaksi_can_vehicle_plugin
  LIBRARY DESTINATION lib
)

install(DIRECTORY launch maps meshes models urdf worlds
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/setup_vcan.sh
  scripts/sim_ins.py
  scripts/sim_velodyne.py
  scripts/sim_xsens.py
  scripts/zed_remapper.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
