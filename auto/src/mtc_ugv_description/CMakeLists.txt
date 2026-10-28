cmake_minimum_required(VERSION 3.0.2)
project(mtc_ugv_description)

find_package(catkin REQUIRED COMPONENTS
    urdf
  xacro
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS urdf xacro
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)
