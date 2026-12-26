"""
Launch Gazebo Harmonic physics server, optional separate Gazebo GUI client
(matching the legacy Linorobot2 `-r -s` + `-g` architecture), /clock bridge,
shared global /map server, and optional physical dynamic pedestrian obstacle.

Closing Gazebo GUI NEVER stops Gazebo Physics, Nav2, Open-RMF, or active tasks!
"""

from __future__ import annotations

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def _launch_setup(context, *args, **kwargs):
    sim_share = get_package_share_directory("amr_simulation")
    ros_gz_share = get_package_share_directory("ros_gz_sim")

    headless = LaunchConfiguration("headless").perform(context).lower() == "true"
    world_file = LaunchConfiguration("world_file").perform(context)
    map_file = LaunchConfiguration("map_file").perform(context)
    layout_config = LaunchConfiguration("layout_config").perform(context)
    gui_config = LaunchConfiguration("gui_config").perform(context)
    enable_dynamic_pedestrian = (
        LaunchConfiguration("enable_dynamic_pedestrian").perform(context).lower() == "true"
    )
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"

    actions = []

    # 1. Always launch Gazebo Harmonic PHYSICS SERVER as an independent process (`-r -s --headless-rendering`).
    #    Sensors (2D gpu_lidar) render via NVIDIA EGL headless; GUI attaches/detaches freely via `gz sim -g`.
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(ros_gz_share, "launch", "gz_sim.launch.py")),
            launch_arguments={"gz_args": f"-r -s --headless-rendering {world_file}"}.items(),
        )
    )

    # 2. Launch Gazebo GUI Client as a SEPARATE process (`-g`) only when headless:=false
    if not headless:
        gui_args = f"-g --gui-config {gui_config}" if gui_config and Path(gui_config).exists() else "-g"
        actions.append(
            TimerAction(
                period=2.5,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(os.path.join(ros_gz_share, "launch", "gz_sim.launch.py")),
                        launch_arguments={"gz_args": gui_args}.items(),
                    )
                ],
            )
        )

    # 3. /clock bridge & shared global /map server
    actions.append(
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="gz_clock_bridge",
            output="screen",
            arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        )
    )
    actions.append(
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "yaml_filename": map_file,
            }],
        )
    )
    actions.append(
        Node(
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
    )

    # 4. Optional physical dynamic pedestrian obstacle (Phase 7.6 P1)
    if enable_dynamic_pedestrian and layout_config and Path(layout_config).exists():
        with open(layout_config, "r", encoding="utf-8") as f:
            layout = yaml.safe_load(f) or {}
        for dyn in layout.get("dynamic_obstacles", []):
            oid = str(dyn["id"])
            model_sdf = os.path.join(sim_share, "models", f"{oid}.sdf")
            if not Path(model_sdf).exists():
                continue
            x0 = str(float(dyn["start_x"]))
            y0 = str(float(dyn["start_y"]))
            actions.append(
                TimerAction(
                    period=2.0,
                    actions=[
                        Node(
                            package="ros_gz_sim",
                            executable="create",
                            name=f"spawn_{oid}",
                            output="screen",
                            arguments=[
                                "-file", model_sdf,
                                "-name", oid,
                                "-x", x0,
                                "-y", y0,
                                "-z", "0.0",
                            ],
                        ),
                        Node(
                            package="ros_gz_bridge",
                            executable="parameter_bridge",
                            name=f"{oid}_bridge",
                            output="screen",
                            arguments=[
                                f"/model/{oid}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
                                f"/model/{oid}/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                            ],
                        ),
                        Node(
                            package="amr_simulation",
                            executable="pedestrian_controller_node.py",
                            name=f"{oid}_controller",
                            output="screen",
                            parameters=[{
                                "use_sim_time": use_sim_time,
                                "layout_config": layout_config,
                                "obstacle_id": oid,
                                "yield_distance_m": 1.25,
                            }],
                        ),
                    ],
                )
            )

    return actions


def generate_launch_description() -> LaunchDescription:
    sim_share = get_package_share_directory("amr_simulation")
    default_world = os.path.join(sim_share, "worlds", "warehouse_large.sdf")
    default_map = os.path.join(sim_share, "maps", "warehouse_large.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="true"),
        DeclareLaunchArgument("world_file", default_value=default_world),
        DeclareLaunchArgument("map_file", default_value=default_map),
        DeclareLaunchArgument("layout_config", default_value="/workspace/config/warehouse/warehouse_large_layout.yaml"),
        DeclareLaunchArgument("gui_config", default_value="/workspace/config/gazebo/gui_balanced.config"),
        DeclareLaunchArgument("enable_dynamic_pedestrian", default_value="true"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        OpaqueFunction(function=_launch_setup),
    ])
