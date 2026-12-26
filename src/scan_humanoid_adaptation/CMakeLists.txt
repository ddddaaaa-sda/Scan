cmake_minimum_required(VERSION 3.16)
project(scan_humanoid_adaptation)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(humanoid_nav_common REQUIRED)

add_library(scan_humanoid_adaptation src/trajectory_guard.cpp)
add_library(scan_humanoid_adaptation::scan_humanoid_adaptation ALIAS scan_humanoid_adaptation)
target_include_directories(scan_humanoid_adaptation PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(scan_humanoid_adaptation PUBLIC humanoid_nav_common::humanoid_nav_common)

install(TARGETS scan_humanoid_adaptation
  EXPORT export_scan_humanoid_adaptation
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_scan_humanoid_adaptation HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_export_dependencies(humanoid_nav_common)
ament_package()
