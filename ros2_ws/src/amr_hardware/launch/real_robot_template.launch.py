"""
TEMPLATE (Phase 8 Deferred): Real Hardware Bringup for Raspberry Pi + ESP32-S3 + YDLIDAR + MPU6050.
Do NOT execute without completing physical calibration in README.md (section Real Robot Deployment).
Uses identical topic contract (/robot_XX/cmd_vel, odom/unfiltered, scan, imu/data, joint_states, battery_state)
so Nav2, EKF, AMCL, Open-RMF Fleet Adapter, and Dashboard remain unchanged from simulation.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description() -> LaunchDescription:
    robot_name = LaunchConfiguration("robot_name")
    desc_share = get_package_share_directory("amr_description")
    loc_share = get_package_share_directory("amr_localization")
    nav_share = get_package_share_directory("amr_navigation")

    return LaunchDescription([
        DeclareLaunchArgument("robot_name", default_value="robot_01"),
        DeclareLaunchArgument("serial_port", default_value="/dev/ttyACM0"),
        DeclareLaunchArgument("lidar_port", default_value="/dev/ttyUSB0"),
        # NOTE: In Phase 8, add micro_ros_agent and ydlidar_ros2_driver nodes configured
        # from config/hardware_templates/ before starting localization and navigation.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(desc_share, "launch", "description.launch.py")),
            launch_arguments={
                "robot_name": robot_name,
                "use_sim_time": "false",
                "use_gazebo": "false",
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(loc_share, "launch", "localization.launch.py")),
            launch_arguments={
                "robot_name": robot_name,
                "use_sim_time": "false",
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav_share, "launch", "navigation.launch.py")),
            launch_arguments={
                "robot_name": robot_name,
                "use_sim_time": "false",
            }.items(),
        ),
    ])
