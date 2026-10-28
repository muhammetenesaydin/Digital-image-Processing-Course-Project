cmake_minimum_required(VERSION 3.0.2)
project(mtc_ugv_teleop)

find_package(catkin REQUIRED COMPONENTS
    roscpp
  rospy
  sensor_msgs
  geometry_msgs
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp rospy sensor_msgs geometry_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)
