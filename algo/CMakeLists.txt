cmake_minimum_required(VERSION 3.10)
project(algo)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# MAVLink üçüncü parti C kütüphanesi paketleme uyarılarını sustur
add_compile_options(-Wno-address-of-packed-member)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)

include_directories(
  include
  include/mavlink
  src/mtc_ugv_control/include
  src/mtc_ugv_navigation/include
  src/mtc_ugv_perception/include
  ${OpenCV_INCLUDE_DIRS}
)

# 1. MTC UGV Control - MAVLink Sürücü Kütüphanesi
add_library(algo_mavlink STATIC
  src/mtc_ugv_control/src/mavlink_driver.cpp
)

# 2. MTC UGV Perception - Şerit Takip ve Hector SLAM / LiDAR Engelden Kaçış Düğümü
add_executable(lane_follower_node
  src/mtc_ugv_perception/src/lane_follower_node.cpp
)

target_link_libraries(lane_follower_node
  algo_mavlink
  ${OpenCV_LIBRARIES}
)

ament_target_dependencies(lane_follower_node
  rclcpp
  nav_msgs
  sensor_msgs
  geometry_msgs
  visualization_msgs
  std_msgs
  cv_bridge
)

# 3. MTC UGV Navigation - GPS / CSV Waypoint Seyrüsefer Düğümü
add_executable(waypoint_follower_node
  src/mtc_ugv_navigation/src/waypoint_follower_node.cpp
)

target_link_libraries(waypoint_follower_node
  algo_mavlink
)

ament_target_dependencies(waypoint_follower_node
  rclcpp
  nav_msgs
  sensor_msgs
  geometry_msgs
  visualization_msgs
  std_msgs
)

# 4. SLAM kendi kendini test (sentetik LiDAR ile Hector SLAM doğruluk testi)
add_executable(slam_selftest
  src/mtc_ugv_navigation/test/slam_selftest.cpp
)

ament_target_dependencies(slam_selftest
  rclcpp
  nav_msgs
  sensor_msgs
)

# 5. Uçtan uca kapalı döngü testi (sentetik kamera + LiDAR → şerit + engel + SLAM → planlayıcı)
add_executable(lane_pipeline_selftest
  src/mtc_ugv_navigation/test/lane_pipeline_selftest.cpp
)

target_link_libraries(lane_pipeline_selftest
  ${OpenCV_LIBRARIES}
)

ament_target_dependencies(lane_pipeline_selftest
  rclcpp
  nav_msgs
  sensor_msgs
)

install(TARGETS
  lane_follower_node
  waypoint_follower_node
  algo_mavlink
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

ament_package()
