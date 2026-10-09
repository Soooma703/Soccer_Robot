cmake_minimum_required(VERSION 3.8)
project(musashi_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(musashi_player_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(hardware_node src/hardware_node.cpp)
target_include_directories(hardware_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(hardware_node
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  musashi_player_msgs
  tf2_ros
)

install(TARGETS hardware_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_package()
