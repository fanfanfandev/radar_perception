cmake_minimum_required(VERSION 3.0)
project(radar_perception)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  roscpp
  sensor_msgs
  visualization_msgs
  pcl_ros
)

catkin_package()

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_executable(radar_node
  src/radar_node.cpp
  src/parser.cpp
  src/visualization.cpp
)

target_link_libraries(radar_node
  ${catkin_LIBRARIES}
)
