cmake_minimum_required(VERSION 3.16)
project(path_to_cmdvel)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(humanoid_nav_common REQUIRED)
find_package(scan_humanoid_adaptation REQUIRED)
find_package(nav_safety_supervisor REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# Follower core library (no ROS dependency).
add_library(path_to_cmdvel src/follower_core.cpp)
add_library(path_to_cmdvel::path_to_cmdvel ALIAS path_to_cmdvel)
target_include_directories(path_to_cmdvel PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(path_to_cmdvel PUBLIC humanoid_nav_common::humanoid_nav_common)

# Node: trajectory -> guard -> follower -> supervisor -> /cmd_vel.
add_executable(path_to_cmdvel_node src/path_to_cmdvel_node.cpp)
target_link_libraries(path_to_cmdvel_node
  path_to_cmdvel
  scan_humanoid_adaptation::scan_humanoid_adaptation
  nav_safety_supervisor::nav_safety_supervisor)
ament_target_dependencies(path_to_cmdvel_node
  rclcpp
  nav_msgs
  geometry_msgs
  std_msgs
  tf2_ros)

install(TARGETS path_to_cmdvel
  EXPORT export_path_to_cmdvel
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS path_to_cmdvel_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_path_to_cmdvel HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(humanoid_nav_common)
ament_package()
