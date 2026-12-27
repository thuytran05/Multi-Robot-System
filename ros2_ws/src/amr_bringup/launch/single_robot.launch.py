"""Launch one isolated AMR robot stack (spawn + EKF/AMCL + Nav2 + RobotAgent)."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    ns = LaunchConfiguration("robot_name").perform(context)
    profile = LaunchConfiguration("robot_profile").perform(context)
    sim_engine = LaunchConfiguration("sim_engine").perform(context)
    x = LaunchConfiguration("spawn_x").perform(context)
    y = LaunchConfiguration("spawn_y").perform(context)
    yaw = LaunchConfiguration("spawn_yaw").perform(context)
    bat = float(LaunchConfiguration("initial_battery_pct").perform(context))
    discharge_mult = float(LaunchConfiguration("discharge_multiplier").perform(context))
    charge_rate_mult = float(LaunchConfiguration("charge_rate_multiplier").perform(context))
    lidar_samples = LaunchConfiguration("lidar_samples").perform(context)
    lidar_rate = LaunchConfiguration("lidar_rate").perform(context)
    imu_rate = LaunchConfiguration("imu_rate").perform(context)
    controller_hz = LaunchConfiguration("controller_hz").perform(context)
    controller_type = LaunchConfiguration("controller_type").perform(context)
    planner_type = LaunchConfiguration("planner_type").perform(context)
    layout_config = LaunchConfiguration("layout_config").perform(context)
    use_sim_time_str = LaunchConfiguration("use_sim_time").perform(context).lower()
    use_sim_time = use_sim_time_str == "true"
    enable_nav2 = LaunchConfiguration("enable_nav2").perform(context).lower() == "true"

    sim_share = get_package_share_directory("amr_simulation")
    loc_share = get_package_share_directory("amr_localization")
    nav_share = get_package_share_directory("amr_navigation")
    desc_share = get_package_share_directory("amr_description")

    actions = []

    if sim_engine == "gazebo":
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(sim_share, "launch", "spawn_robot.launch.py")),
                launch_arguments={
                    "robot_name": ns,
                    "spawn_x": x,
                    "spawn_y": y,
                    "spawn_z": "0.02",
                    "spawn_yaw": yaw,
                    "lidar_samples": lidar_samples,
                    "lidar_rate": lidar_rate,
                    "imu_rate": imu_rate,
                    "use_sim_time": use_sim_time_str,
                }.items(),
            )
        )
        actions.append(
            TimerAction(
                period=2.5,
                actions=[
                    IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(os.path.join(loc_share, "launch", "localization.launch.py")),
                        launch_arguments={
                            "robot_name": ns,
                            "use_sim_time": use_sim_time_str,
                            "init_x": x,
                            "init_y": y,
                            "init_yaw": yaw,
                        }.items(),
                    )
                ],
            )
        )
        if enable_nav2:
            actions.append(
                TimerAction(
                    period=4.5,
                    actions=[
                        IncludeLaunchDescription(
                            PythonLaunchDescriptionSource(os.path.join(nav_share, "launch", "navigation.launch.py")),
                            launch_arguments={
                                "robot_name": ns,
                                "controller_hz": controller_hz,
                                "controller_type": controller_type,
                                "planner_type": planner_type,
                                "layout_config": layout_config,
                                "use_sim_time": use_sim_time_str,
                            }.items(),
                        )
                    ],
                )
            )
    else:
        # Lightweight scale mode: launch robot_state_publisher (no Gazebo/Nav2)
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(desc_share, "launch", "description.launch.py")),
                launch_arguments={
                    "robot_name": ns,
                    "use_sim_time": "false",
                    "use_gazebo": "false",
                }.items(),
            )
        )

    agent_node = Node(
        package="amr_robot_agent",
        executable="robot_agent_node",
        namespace=ns,
        name="robot_agent",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time if sim_engine == "gazebo" else False,
            "robot_id": ns,
            "robot_profile": profile,
            "sim_engine": sim_engine,
            "layout_config": layout_config,
            "initial_x": float(x),
            "initial_y": float(y),
            "initial_yaw": float(yaw),
            "initial_battery_pct": bat,
            "discharge_multiplier": discharge_mult,
            "charge_rate_multiplier": charge_rate_mult,
            "require_fleet_heartbeat": True,
            "heartbeat_timeout_s": 6.0,
            "heartbeat_startup_grace_s": 25.0,
        }],
    )
    actions.append(agent_node)
    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("robot_name", default_value="robot_01"),
        DeclareLaunchArgument("robot_profile", default_value="diff_drive"),
        DeclareLaunchArgument("sim_engine", default_value="gazebo"),
        DeclareLaunchArgument("spawn_x", default_value="4.5"),
        DeclareLaunchArgument("spawn_y", default_value="1.0"),
        DeclareLaunchArgument("spawn_yaw", default_value="1.5708"),
        DeclareLaunchArgument("initial_battery_pct", default_value="100.0"),
        DeclareLaunchArgument("discharge_multiplier", default_value="1.0"),
        DeclareLaunchArgument("charge_rate_multiplier", default_value="1.0"),
        DeclareLaunchArgument("lidar_samples", default_value="180"),
        DeclareLaunchArgument("lidar_rate", default_value="8.0"),
        DeclareLaunchArgument("imu_rate", default_value="40.0"),
        DeclareLaunchArgument("controller_hz", default_value="8.0"),
        DeclareLaunchArgument("controller_type", default_value="mppi"),
        DeclareLaunchArgument("planner_type", default_value="corridor_graph"),
        DeclareLaunchArgument(
            "layout_config",
            default_value="/workspace/config/warehouse/warehouse_large_layout.yaml",
        ),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("enable_nav2", default_value="true"),
        OpaqueFunction(function=_launch_setup),
    ])
