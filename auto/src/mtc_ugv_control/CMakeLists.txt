cmake_minimum_required(VERSION 3.0.2)
project(mtc_ugv_control)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  geometry_msgs
  nav_msgs
  sensor_msgs
  mavros_msgs
  mtc_ugv_msgs
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp rospy std_msgs geometry_msgs nav_msgs sensor_msgs mavros_msgs mtc_ugv_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_executable(pixhawk_bridge_node src/pixhawk_bridge_node.cpp)
target_link_libraries(pixhawk_bridge_node ${catkin_LIBRARIES})
add_dependencies(pixhawk_bridge_node ${catkin_EXPORTED_TARGETS})
