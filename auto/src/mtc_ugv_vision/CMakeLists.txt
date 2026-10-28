cmake_minimum_required(VERSION 3.0.2)
project(mtc_ugv_vision)

find_package(catkin REQUIRED COMPONENTS
    rospy
  sensor_msgs
  std_msgs
  cv_bridge
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS rospy sensor_msgs std_msgs cv_bridge
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)
