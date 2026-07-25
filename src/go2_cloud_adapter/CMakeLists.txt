cmake_minimum_required(VERSION 3.8)
project(go2_cloud_adapter)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(
    -Wall
    -Wextra
    -Wpedantic
  )
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)

find_package(
  PCL REQUIRED
  COMPONENTS
    common
    filters
)

add_executable(
  cloud_adapter_node
  src/cloud_adapter_node.cpp
)

target_compile_features(
  cloud_adapter_node
  PUBLIC
  cxx_std_17
)

target_include_directories(
  cloud_adapter_node
  PRIVATE
  ${PCL_INCLUDE_DIRS}
)

ament_target_dependencies(
  cloud_adapter_node
  rclcpp
  sensor_msgs
  pcl_conversions
)

target_link_libraries(
  cloud_adapter_node
  ${PCL_LIBRARIES}
)

if(PCL_DEFINITIONS)
  target_compile_options(
    cloud_adapter_node
    PRIVATE
    ${PCL_DEFINITIONS}
  )
endif()

install(
  TARGETS
    cloud_adapter_node
  DESTINATION
    lib/${PROJECT_NAME}
)

install(
  DIRECTORY
    launch
    config
  DESTINATION
    share/${PROJECT_NAME}
)

ament_package()
