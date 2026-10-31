cmake_minimum_required(VERSION 3.0.2)
project(mtc_ugv_perception)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  sensor_msgs
  std_msgs
  cv_bridge
  image_transport
  pcl_ros
  pcl_conversions
)

find_package(OpenCV REQUIRED)
find_package(PCL REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp rospy sensor_msgs std_msgs cv_bridge image_transport pcl_ros pcl_conversions
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

# 1. ZED Kamera Şerit Tespit Düğümü
add_executable(lane_detector_node src/lane_detector_node.cpp)
target_link_libraries(lane_detector_node ${catkin_LIBRARIES} ${OpenCV_LIBRARIES} ${PCL_LIBRARIES})
add_dependencies(lane_detector_node ${catkin_EXPORTED_TARGETS})

# 2. LiDAR Engel Tespit Düğümü
add_executable(obstacle_detector_node src/obstacle_detector_node.cpp)
target_link_libraries(obstacle_detector_node ${catkin_LIBRARIES} ${PCL_LIBRARIES})
add_dependencies(obstacle_detector_node ${catkin_EXPORTED_TARGETS})
