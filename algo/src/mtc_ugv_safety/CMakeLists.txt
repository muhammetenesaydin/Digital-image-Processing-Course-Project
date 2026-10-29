cmake_minimum_required(VERSION 3.0.2)
project(mtc_ugv_safety)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  mtc_ugv_msgs
)

catkin_package(
  CATKIN_DEPENDS roscpp rospy std_msgs mtc_ugv_msgs
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_executable(safety_watchdog_node src/safety_watchdog_node.cpp)
target_link_libraries(safety_watchdog_node ${catkin_LIBRARIES})
add_dependencies(safety_watchdog_node ${catkin_EXPORTED_TARGETS})
