cmake_minimum_required(VERSION 3.0.2)
project(mtc_ugv_navigation)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  geometry_msgs
  nav_msgs
  sensor_msgs
  visualization_msgs
  pcl_ros
  pcl_conversions
  mtc_ugv_msgs
)

find_package(PCL REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp rospy geometry_msgs nav_msgs sensor_msgs visualization_msgs pcl_ros pcl_conversions mtc_ugv_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

# 1. Waypoint Takip Düğümü
add_executable(waypoint_follower_node src/waypoint_follower_node.cpp)
target_link_libraries(waypoint_follower_node ${catkin_LIBRARIES})
add_dependencies(waypoint_follower_node ${catkin_EXPORTED_TARGETS})

# 2. Şerit ve LiDAR Füzyonlu Costmap Düğümü
add_executable(costmap_node src/costmap_node.cpp)
target_link_libraries(costmap_node ${catkin_LIBRARIES} ${PCL_LIBRARIES})
add_dependencies(costmap_node ${catkin_EXPORTED_TARGETS})
