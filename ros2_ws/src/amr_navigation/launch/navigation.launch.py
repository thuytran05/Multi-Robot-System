"""Launch per-robot namespaced Nav2 stack with velocity routing through safety guard."""

import os
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _render_nav2_params(ns: str, controller_hz: str, use_sim_time: str) -> str:
    pkg_share = get_package_share_directory("amr_navigation")
    tmpl = Path(pkg_share, "config", "nav2_params_template.yaml").read_text(encoding="utf-8")
    rendered = (
        tmpl.replace("<ROBOT_NS>", ns)
        .replace("<CONTROLLER_HZ>", controller_hz)
        .replace("<USE_SIM_TIME>", use_sim_time)
    )
    out_dir = Path(tempfile.gettempdir()) / "warehouse_amr_nav2"
    out_dir.mkdir(parents=True, exist_ok=True)
    out_path = out_dir / f"{ns}_nav2_params.yaml"
    out_path.write_text(rendered, encoding="utf-8")
    return str(out_path)


def _launch_setup(context, *args, **kwargs):
    ns = LaunchConfiguration("robot_name").perform(context)
    controller_hz = LaunchConfiguration("controller_hz").perform(context)
    use_sim_time_str = LaunchConfiguration("use_sim_time").perform(context).lower()
    use_sim_time = use_sim_time_str == "true"

    params_file = _render_nav2_params(ns, controller_hz, use_sim_time_str)

    # Note: Nav2 publishes velocity commands to cmd_vel_nav; amr_robot_agent's safety
    # guard validates heartbeat, software-stop, and LiDAR collision zone before
    # forwarding to /<ns>/cmd_vel!
    nodes = [
        Node(
            package="nav2_controller",
            executable="controller_server",
            namespace=ns,
            name="controller_server",
            output="screen",
            parameters=[params_file],
            remappings=[("cmd_vel", "cmd_vel_raw")],
        ),
        Node(
            package="nav2_smoother",
            executable="smoother_server",
            namespace=ns,
            name="smoother_server",
            output="screen",
            parameters=[params_file],
        ),
        Node(
            package="nav2_planner",
            executable="planner_server",
            namespace=ns,
            name="planner_server",
            output="screen",
            parameters=[params_file],
        ),
        Node(
            package="nav2_behaviors",
            executable="behavior_server",
            namespace=ns,
            name="behavior_server",
            output="screen",
            parameters=[params_file],
            remappings=[("cmd_vel", "cmd_vel_raw")],
        ),
        Node(
            package="nav2_bt_navigator",
            executable="bt_navigator",
            namespace=ns,
            name="bt_navigator",
            output="screen",
            parameters=[params_file],
        ),
        Node(
            package="nav2_velocity_smoother",
            executable="velocity_smoother",
            namespace=ns,
            name="velocity_smoother",
            output="screen",
            parameters=[params_file],
            remappings=[
                ("cmd_vel", "cmd_vel_raw"),
                ("cmd_vel_smoothed", "cmd_vel_nav"),
            ],
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            namespace=ns,
            name="lifecycle_manager_navigation",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "autostart": True,
                "node_names": [
                    "controller_server",
                    "smoother_server",
                    "planner_server",
                    "behavior_server",
                    "bt_navigator",
                    "velocity_smoother",
                ],
                "bond_timeout": 15.0,
            }],
        ),
    ]
    return nodes


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("robot_name", default_value="robot_01"),
        DeclareLaunchArgument("controller_hz", default_value="8.0"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        OpaqueFunction(function=_launch_setup),
    ])
