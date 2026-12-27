cmake_minimum_required(VERSION 3.12)
project(amr_navigation)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_mppi_controller REQUIRED)
find_package(nav2_util REQUIRED)
find_package(amr_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(amr_corridor_graph_planner SHARED
  src/corridor_graph_planner.cpp
)
target_include_directories(amr_corridor_graph_planner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(amr_corridor_graph_planner
  rclcpp
  rclcpp_lifecycle
  nav2_core
  nav2_costmap_2d
  nav2_util
  nav_msgs
  geometry_msgs
  std_msgs
  pluginlib
  tf2_ros
)
target_link_libraries(amr_corridor_graph_planner yaml-cpp)

add_library(amr_keep_right_critic SHARED
  src/keep_right_critic.cpp
)
target_include_directories(amr_keep_right_critic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(amr_keep_right_critic
  rclcpp
  rclcpp_lifecycle
  nav2_costmap_2d
  nav2_mppi_controller
  nav2_util
  amr_interfaces
  geometry_msgs
  std_msgs
  pluginlib
  tf2
  tf2_geometry_msgs
  tf2_ros
)

pluginlib_export_plugin_description_file(nav2_core corridor_graph_planner_plugin.xml)
pluginlib_export_plugin_description_file(nav2_mppi_controller mppi_critics_plugin.xml)

install(TARGETS amr_corridor_graph_planner amr_keep_right_critic
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(amr_corridor_graph_planner amr_keep_right_critic)
ament_export_dependencies(
  rclcpp
  rclcpp_lifecycle
  nav2_core
  nav2_costmap_2d
  nav2_mppi_controller
  nav2_util
  amr_interfaces
  nav_msgs
  geometry_msgs
  std_msgs
  pluginlib
  tf2
  tf2_geometry_msgs
  tf2_ros
)

ament_package()
