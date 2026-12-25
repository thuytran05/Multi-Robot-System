"""Launch per-robot EKF and AMCL localization with strict single-owner TF."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def _launch_setup(context, *args, **kwargs):
    ns = LaunchConfiguration("robot_name").perform(context)
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context).lower() == "true"
    init_x = float(LaunchConfiguration("init_x").perform(context))
    init_y = float(LaunchConfiguration("init_y").perform(context))
    init_yaw = float(LaunchConfiguration("init_yaw").perform(context))

    pkg_share = get_package_share_directory("amr_localization")
    ekf_cfg = os.path.join(pkg_share, "config", "ekf_template.yaml")
    amcl_cfg = os.path.join(pkg_share, "config", "amcl_template.yaml")

    ekf_node = Node(
        package="robot_localization",
        executable="ekf_node",
        namespace=ns,
        name="ekf_filter_node",
        output="screen",
        parameters=[
            ekf_cfg,
            {
                "use_sim_time": use_sim_time,
                "odom_frame": f"{ns}/odom",
                "base_link_frame": f"{ns}/base_footprint",
                "world_frame": f"{ns}/odom",
                "odom0": f"/{ns}/odom/unfiltered",
                "imu0": f"/{ns}/imu/data",
            },
        ],
        remappings=[("odometry/filtered", "odom")],
    )

    amcl_node = Node(
        package="nav2_amcl",
        executable="amcl",
        namespace=ns,
        name="amcl",
        output="screen",
        parameters=[
            amcl_cfg,
            {
                "use_sim_time": use_sim_time,
                "base_frame_id": f"{ns}/base_footprint",
                "odom_frame_id": f"{ns}/odom",
                "global_frame_id": "map",
                "scan_topic": f"/{ns}/scan",
                "map_topic": "/map",
                "set_initial_pose": True,
                "initial_pose": {
                    "x": init_x,
                    "y": init_y,
                    "z": 0.0,
                    "yaw": init_yaw,
                },
            },
        ],
    )

    lifecycle_mgr = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        namespace=ns,
        name="lifecycle_manager_localization",
        output="screen",
        parameters=[{
            "use_sim_time": use_sim_time,
            "autostart": True,
            "node_names": ["amcl"],
            "bond_timeout": 10.0,
        }],
    )

    return [ekf_node, amcl_node, lifecycle_mgr]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("robot_name", default_value="robot_01"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("init_x", default_value="4.5"),
        DeclareLaunchArgument("init_y", default_value="1.0"),
        DeclareLaunchArgument("init_yaw", default_value="1.5708"),
        OpaqueFunction(function=_launch_setup),
    ])
