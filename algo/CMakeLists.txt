cmake_minimum_required(VERSION 3.10)
project(algo)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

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

include_directories(
  include
  include/mavlink
)

# MAVLink İletişim Kütüphanesi
add_library(algo_mavlink STATIC
  src/mavlink_driver.cpp
)

# Otonom Navigasyon ve Engelden Kaçış Düğümü
add_executable(waypoint_follower_node
  src/waypoint_follower_node.cpp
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

install(TARGETS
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

