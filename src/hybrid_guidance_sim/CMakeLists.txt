cmake_minimum_required(VERSION 3.8)

project(hybrid_guidance_sim)

find_package(ament_cmake REQUIRED)


install(
  PROGRAMS
    scripts/human_path_follower.py
    scripts/guidance_geometry_markers.py
    scripts/human_state_adapter.py
    scripts/spawn_human_relative.py
    scripts/leash_visualizer.py
  
  DESTINATION
    lib/${PROJECT_NAME}
)


install(
  DIRECTORY
    launch
    models
    worlds
    rviz

  DESTINATION
    share/${PROJECT_NAME}
)


ament_package()
