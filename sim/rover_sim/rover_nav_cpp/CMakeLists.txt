cmake_minimum_required(VERSION 3.10)
project(rover_nav_cpp)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wno-address-of-packed-member)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_msgs REQUIRED)

include_directories(
  include
  include/mavlink
)

add_library(${PROJECT_NAME}_lib
  src/mavlink_driver.cpp
  src/rover_navigator.cpp
)

ament_target_dependencies(${PROJECT_NAME}_lib
  rclcpp
  nav_msgs
  geometry_msgs
  visualization_msgs
  std_msgs
)

add_executable(rover_nav_node
  src/main.cpp
)

target_link_libraries(rover_nav_node
  ${PROJECT_NAME}_lib
)

install(TARGETS
  ${PROJECT_NAME}_lib
  rover_nav_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_package()

