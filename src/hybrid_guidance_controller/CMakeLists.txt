cmake_minimum_required(VERSION 3.8)

project(hybrid_guidance_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)

find_package(pluginlib REQUIRED)
find_package(tf2_ros REQUIRED)

find_package(std_msgs REQUIRED)

add_library(
  hybrid_guidance_controller
  SHARED

  src/hybrid_guidance_controller.cpp
  src/path_processor.cpp
  src/human_state_estimator.cpp
  src/smooth_local_planner.cpp
)


target_include_directories(
  hybrid_guidance_controller
  PUBLIC

  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)


ament_target_dependencies(
  hybrid_guidance_controller

  rclcpp
  rclcpp_lifecycle

  geometry_msgs
  nav_msgs

  nav2_core
  nav2_costmap_2d

  pluginlib
  tf2_ros
  
  std_msgs
)


pluginlib_export_plugin_description_file(
  nav2_core
  hybrid_guidance_controller_plugin.xml
)


install(
  TARGETS
  hybrid_guidance_controller

  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)


install(
  DIRECTORY include/
  DESTINATION include
)


install(
  FILES
  hybrid_guidance_controller_plugin.xml
  DESTINATION share/${PROJECT_NAME}
)


ament_export_include_directories(include)

ament_export_libraries(
  hybrid_guidance_controller
)

ament_export_dependencies(
  rclcpp
  rclcpp_lifecycle
  geometry_msgs
  nav_msgs
  nav2_core
  nav2_costmap_2d
  pluginlib
  tf2_ros
  std_msgs
)


ament_package()
