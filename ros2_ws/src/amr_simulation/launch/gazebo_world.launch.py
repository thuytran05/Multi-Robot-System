"""Launch Gazebo Harmonic world, /clock bridge, and shared global /map server."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    sim_share = get_package_share_directory("amr_simulation")
    ros_gz_share = get_package_share_directory("ros_gz_sim")

    default_world = os.path.join(sim_share, "worlds", "warehouse_sorting.sdf")
    default_map = os.path.join(sim_share, "maps", "warehouse_sorting.yaml")

    headless = LaunchConfiguration("headless")
    world_file = LaunchConfiguration("world_file")
    map_file = LaunchConfiguration("map_file")
    use_sim_time = LaunchConfiguration("use_sim_time")

    gz_server_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_share, "launch", "gz_sim.launch.py")),
        condition=IfCondition(headless),
        launch_arguments={"gz_args": ["-r -s --headless-rendering ", world_file]}.items(),
    )

    gz_server_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_share, "launch", "gz_sim.launch.py")),
        condition=UnlessCondition(headless),
        launch_arguments={"gz_args": ["-r ", world_file]}.items(),
    )

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="gz_clock_bridge",
        output="screen",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
    )

    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "yaml_filename": map_file,
        }],
    )

    map_lifecycle = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_map",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "autostart": True,
            "node_names": ["map_server"],
            "bond_timeout": 10.0,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="true"),
        DeclareLaunchArgument("world_file", default_value=default_world),
        DeclareLaunchArgument("map_file", default_value=default_map),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        gz_server_headless,
        gz_server_gui,
        clock_bridge,
        map_server,
        map_lifecycle,
    ])
