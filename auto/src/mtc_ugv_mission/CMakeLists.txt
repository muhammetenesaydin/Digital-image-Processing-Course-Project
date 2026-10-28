cmake_minimum_required(VERSION 3.0.2)
project(mtc_ugv_mission)

find_package(catkin REQUIRED COMPONENTS
    rospy
  std_msgs
  actionlib
  mtc_ugv_msgs
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS rospy std_msgs actionlib mtc_ugv_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)
