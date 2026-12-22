cmake_minimum_required(VERSION 3.16)
project(tether_angle_sensor)

find_package(ament_cmake REQUIRED)
find_package(gz-sim7 REQUIRED)
find_package(gz-transport12 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_library(TetherAngleSensor SHARED TetherAngleSensor.cc)
target_compile_features(TetherAngleSensor PRIVATE cxx_std_17)
target_link_libraries(TetherAngleSensor
  gz-sim7::gz-sim7
  gz-transport12::gz-transport12
)
ament_target_dependencies(TetherAngleSensor geometry_msgs rclcpp std_msgs)

set_target_properties(TetherAngleSensor PROPERTIES
  LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib"
)
