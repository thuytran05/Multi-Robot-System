cmake_minimum_required(VERSION 3.12)
project(amr_simulation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds maps launch models
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/lightweight_fleet_sim.py
  scripts/pedestrian_controller_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
