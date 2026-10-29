cmake_minimum_required(VERSION 3.0.2)
project(mtc_ugv_bringup)

find_package(catkin REQUIRED COMPONENTS
    roscpp
  rospy
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp rospy
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)
