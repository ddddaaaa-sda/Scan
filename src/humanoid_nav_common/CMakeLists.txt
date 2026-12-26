cmake_minimum_required(VERSION 3.16)
project(humanoid_nav_common)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

add_library(humanoid_nav_common src/profile_validation.cpp)
add_library(humanoid_nav_common::humanoid_nav_common ALIAS humanoid_nav_common)
target_include_directories(humanoid_nav_common PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

install(TARGETS humanoid_nav_common
  EXPORT export_humanoid_nav_common
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_humanoid_nav_common HAS_LIBRARY_TARGET)
ament_export_include_directories(include)

ament_package()
