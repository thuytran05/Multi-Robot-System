"""
Master Configurable Multi-Robot Warehouse AMR System Launch.

Reads config/fleet/<fleet_profile>.yaml and config/warehouse/<warehouse_layout>.yaml
(default: `warehouse_sorting` 20m x 15m; scalable: `warehouse_large` 36m x 24m)
and launches:
  1. Simulation layer (`sim_engine:=gazebo` or `sim_engine:=lightweight`)
  2. Shared `/map` server
  3. N isolated robot stacks (zero hard-coded robot count!)
  4. Native Open-RMF traffic schedule, blockade & task dispatcher nodes
  5. Unified `amr_fleet_adapter` (Open-RMF EasyFullControl) + `amr_task_manager` (WMS generator)
"""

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
    config_root = Path(LaunchConfiguration("config_dir").perform(context))
    fleet_profile = LaunchConfiguration("fleet_profile").perform(context)
    warehouse_layout = LaunchConfiguration("warehouse_layout").perform(context)
    sim_engine = LaunchConfiguration("sim_engine").perform(context)
    headless = LaunchConfiguration("headless").perform(context)
    task_seed = int(LaunchConfiguration("task_seed").perform(context))
    auto_tasks = LaunchConfiguration("auto_tasks").perform(context).lower() == "true"
    auto_interval_s = float(LaunchConfiguration("auto_interval_s").perform(context))
    enable_rmf = LaunchConfiguration("enable_rmf").perform(context).lower() == "true"
    enable_nav2 = LaunchConfiguration("enable_nav2").perform(context).lower() == "true"
    enable_dynamic_pedestrian = LaunchConfiguration("enable_dynamic_pedestrian").perform(context)
    gui_config = LaunchConfiguration("gui_config").perform(context)
    controller_type = LaunchConfiguration("controller_type").perform(context)
    planner_type = LaunchConfiguration("planner_type").perform(context)
    navigation_mode = LaunchConfiguration("navigation_mode").perform(context)

    fleet_yaml = config_root / "fleet" / f"{fleet_profile}.yaml"
    with fleet_yaml.open("r", encoding="utf-8") as f:
        fleet_cfg = yaml.safe_load(f)

    # Allow fleet profile to declare a default warehouse_layout if caller left default
    if warehouse_layout == "auto":
        warehouse_layout = str(fleet_cfg.get("warehouse_layout", "warehouse_large"))

    if warehouse_layout == "warehouse_sorting":
        layout_yaml = config_root / "warehouse" / "warehouse_layout.yaml"
        stations_yaml = config_root / "warehouse" / "stations.yaml"
        rmf_nav_yaml = config_root / "rmf" / "warehouse_nav_graph.yaml"
        world_filename = "warehouse_sorting.sdf"
        map_filename = "warehouse_sorting.yaml"
    else:
        layout_yaml = config_root / "warehouse" / f"{warehouse_layout}_layout.yaml"
        stations_yaml = config_root / "warehouse" / f"{warehouse_layout}_stations.yaml"
        rmf_nav_yaml = config_root / "rmf" / f"{warehouse_layout}_nav_graph.yaml"
        world_filename = f"{warehouse_layout}.sdf"
        map_filename = f"{warehouse_layout}.yaml"

    rmf_fleet_yaml = config_root / "rmf" / "fleet_config.yaml"

    use_sim_time_str = "true" if sim_engine == "gazebo" else "false"
    use_sim_time = sim_engine == "gazebo"

    sim_share = get_package_share_directory("amr_simulation")
    bringup_share = get_package_share_directory("amr_bringup")
    world_file = os.path.join(sim_share, "worlds", world_filename)
    map_file = os.path.join(sim_share, "maps", map_filename)

    actions = []

    # 1. World / Simulation Engine
    if sim_engine == "gazebo":
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(sim_share, "launch", "gazebo_world.launch.py")),
                launch_arguments={
                    "headless": headless,
                    "world_file": world_file,
                    "map_file": map_file,
                    "layout_config": str(layout_yaml),
                    "gui_config": gui_config,
                    "enable_dynamic_pedestrian": enable_dynamic_pedestrian,
                    "use_sim_time": "true",
                }.items(),
            )
        )
    else:
        actions.append(
            Node(
                package="amr_simulation",
                executable="lightweight_fleet_sim.py",
                name="lightweight_fleet_sim",
                output="screen",
                parameters=[{
                    "fleet_config": str(fleet_yaml),
                    "layout_config": str(layout_yaml),
                }],
            )
        )
        actions.append(
            Node(
                package="nav2_map_server",
                executable="map_server",
                name="map_server",
                output="screen",
                parameters=[{"use_sim_time": False, "yaml_filename": map_file}],
            )
        )
        actions.append(
            Node(
                package="nav2_lifecycle_manager",
                executable="lifecycle_manager",
                name="lifecycle_manager_map",
                output="screen",
                parameters=[{
                    "use_sim_time": False,
                    "autostart": True,
                    "node_names": ["map_server"],
                }],
            )
        )

    # 2. Spawn N configurable robots (staggered cleanly in Gazebo mode)
    lidar_samples = str(fleet_cfg.get("lidar_samples", 180))
    lidar_rate = str(fleet_cfg.get("lidar_rate_hz", 8.0))
    imu_rate = str(fleet_cfg.get("imu_rate_hz", 40.0))
    controller_hz = str(fleet_cfg.get("nav2_controller_hz", 8.0))
    discharge_mult = str(fleet_cfg.get("battery", {}).get("discharge_multiplier", 1.0))
    charge_rate_mult = str(fleet_cfg.get("battery", {}).get("charge_rate_multiplier", 1.0))

    for idx, r in enumerate(fleet_cfg["robots"]):
        sp = r["spawn"]
        delay = (1.5 + idx * 1.5) if sim_engine == "gazebo" else (0.5 + idx * 0.05)
        robot_inc = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bringup_share, "launch", "single_robot.launch.py")),
            launch_arguments={
                "robot_name": str(r["id"]),
                "robot_profile": str(r.get("profile", "diff_drive")),
                "sim_engine": sim_engine,
                "spawn_x": str(sp["x"]),
                "spawn_y": str(sp["y"]),
                "spawn_yaw": str(sp["yaw"]),
                "initial_battery_pct": str(r.get("initial_battery_pct", 100.0)),
                "discharge_multiplier": discharge_mult,
                "charge_rate_multiplier": charge_rate_mult,
                "lidar_samples": lidar_samples,
                "lidar_rate": lidar_rate,
                "imu_rate": imu_rate,
                "controller_hz": controller_hz,
                "controller_type": controller_type,
                "planner_type": planner_type,
                "layout_config": str(layout_yaml),
                "use_sim_time": use_sim_time_str,
                "enable_nav2": "true" if enable_nav2 else "false",
            }.items(),
        )
        actions.append(TimerAction(period=delay, actions=[robot_inc]))

    # 3. Native Open-RMF Traffic Schedule, Blockade, & Task Dispatcher
    if enable_rmf:
        actions.extend([
            Node(
                package="rmf_traffic_ros2",
                executable="rmf_traffic_schedule",
                name="rmf_traffic_schedule_primary",
                output="screen",
                parameters=[{"use_sim_time": use_sim_time}],
            ),
            Node(
                package="rmf_traffic_ros2",
                executable="rmf_traffic_blockade",
                name="rmf_traffic_blockade",
                output="screen",
                parameters=[{"use_sim_time": use_sim_time}],
            ),
            Node(
                package="rmf_fleet_adapter",
                executable="mutex_group_supervisor",
                name="rmf_mutex_group_supervisor",
                output="screen",
                parameters=[{"use_sim_time": use_sim_time}],
            ),
            Node(
                package="rmf_task_ros2",
                executable="rmf_task_dispatcher",
                name="rmf_task_dispatcher",
                output="screen",
                parameters=[{"use_sim_time": use_sim_time}],
            ),
        ])

    # 4. Unified Open-RMF Fleet Adapter (EasyFullControl) + WMS Generator
    fleet_start_delay = 3.5 if sim_engine == "gazebo" else 1.5
    actions.append(
        TimerAction(
            period=fleet_start_delay,
            actions=[
                Node(
                    package="amr_fleet_adapter",
                    executable="fleet_adapter_node",
                    name="amr_fleet_adapter",
                    output="screen",
                    parameters=[{
                        "use_sim_time": use_sim_time,
                        "fleet_config": str(fleet_yaml),
                        "layout_config": str(layout_yaml),
                        "rmf_fleet_config": str(rmf_fleet_yaml),
                        "rmf_nav_graph": str(rmf_nav_yaml),
                        "sim_engine": sim_engine,
                        "warehouse_layout_name": warehouse_layout,
                        "task_seed": task_seed,
                        "auto_tasks": auto_tasks,
                        "auto_interval_s": auto_interval_s,
                        "enable_rmf_easy_control": enable_rmf,
                        "navigation_mode": navigation_mode,
                        "controller_type": controller_type,
                        "planner_type": planner_type,
                    }],
                ),
                Node(
                    package="amr_task_manager",
                    executable="wms_task_node",
                    name="wms_task_node",
                    output="screen",
                    parameters=[{
                        "use_sim_time": use_sim_time,
                        "stations_config": str(stations_yaml),
                        "seed": task_seed,
                        "auto_enabled": auto_tasks,
                        "interval_sec": auto_interval_s,
                    }],
                ),
            ],
        )
    )

    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("config_dir", default_value="/workspace/config"),
        DeclareLaunchArgument("fleet_profile", default_value="standard_5"),
        DeclareLaunchArgument("warehouse_layout", default_value="auto"),
        DeclareLaunchArgument("sim_engine", default_value="gazebo"),
        DeclareLaunchArgument("headless", default_value="true"),
        DeclareLaunchArgument("task_seed", default_value="42"),
        DeclareLaunchArgument("auto_tasks", default_value="false"),
        DeclareLaunchArgument("auto_interval_s", default_value="12.0"),
        DeclareLaunchArgument("enable_rmf", default_value="false"),
        DeclareLaunchArgument("enable_nav2", default_value="true"),
        DeclareLaunchArgument("enable_dynamic_pedestrian", default_value="true"),
        DeclareLaunchArgument("gui_config", default_value="/workspace/config/gazebo/gui_balanced.config"),
        DeclareLaunchArgument("controller_type", default_value="mppi"),
        DeclareLaunchArgument("planner_type", default_value="navfn"),
        DeclareLaunchArgument("navigation_mode", default_value="nav2_native"),
        OpaqueFunction(function=_launch_setup),
    ])
