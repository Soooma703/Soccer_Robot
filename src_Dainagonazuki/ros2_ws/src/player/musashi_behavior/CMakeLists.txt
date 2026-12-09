cmake_minimum_required(VERSION 3.8)
project(musashi_behavior)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(musashi_player_msgs REQUIRED)
find_package(musashi_msgs REQUIRED)
find_package(musashi_geometry REQUIRED)

# --- strategy core: the legacy behaviour code, ported (no ROS dependency) ---
file(GLOB_RECURSE CORE_SOURCES CONFIGURE_DEPENDS src/core/*.cpp)
add_library(behavior_core STATIC ${CORE_SOURCES} src/world_io.cpp)
target_include_directories(behavior_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>)
target_link_libraries(behavior_core PUBLIC musashi_geometry::musashi_geometry)
target_compile_definitions(behavior_core PRIVATE MUSASHI_BEHAVIOR_CORE)
# The ported files keep the legacy style on purpose (easy diff with the
# original); keep the compiler quiet about style, not about errors.
target_compile_options(behavior_core PRIVATE -w)
set_target_properties(behavior_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

# --- ROS node ---
add_executable(behavior_node src/behavior_node.cpp)
target_compile_options(behavior_node PRIVATE -Wall -Wextra)
target_link_libraries(behavior_node behavior_core)
ament_target_dependencies(behavior_node
  rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs musashi_player_msgs musashi_msgs)

# --- headless match runner (no ROS): compares strategies fast ---
add_executable(musashi_arena src/arena/arena.cpp)
target_compile_options(musashi_arena PRIVATE -Wall -Wextra -O2)
target_link_libraries(musashi_arena behavior_core)

install(TARGETS behavior_node musashi_arena DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME} OPTIONAL)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_behavior_core test/test_behavior_core.cpp)
  target_link_libraries(test_behavior_core behavior_core)
endif()

ament_package()
