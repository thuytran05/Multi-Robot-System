cmake_minimum_required(VERSION 3.12)
project(amr_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config urdf launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
