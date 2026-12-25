cmake_minimum_required(VERSION 3.12)
project(amr_simulation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds maps launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/lightweight_fleet_sim.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
