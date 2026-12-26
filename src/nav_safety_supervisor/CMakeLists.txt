cmake_minimum_required(VERSION 3.16)
project(nav_safety_supervisor)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(humanoid_nav_common REQUIRED)

add_library(nav_safety_supervisor src/safety_supervisor.cpp)
add_library(nav_safety_supervisor::nav_safety_supervisor ALIAS nav_safety_supervisor)
target_include_directories(nav_safety_supervisor PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(nav_safety_supervisor PUBLIC humanoid_nav_common::humanoid_nav_common)

install(TARGETS nav_safety_supervisor
  EXPORT export_nav_safety_supervisor
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_nav_safety_supervisor HAS_LIBRARY_TARGET)
ament_export_include_directories(include)

ament_export_dependencies(humanoid_nav_common)
ament_package()
