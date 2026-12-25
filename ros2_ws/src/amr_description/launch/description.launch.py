"""Launch robot_state_publisher for a single namespaced AMR."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    robot_name = LaunchConfiguration("robot_name")
    use_sim_time = LaunchConfiguration("use_sim_time")
    use_gazebo = LaunchConfiguration("use_gazebo")
    lidar_samples = LaunchConfiguration("lidar_samples")
    lidar_rate = LaunchConfiguration("lidar_rate")
    imu_rate = LaunchConfiguration("imu_rate")

    xacro_path = PathJoinSubstitution(
        [FindPackageShare("amr_description"), "urdf", "amr_diff_drive.urdf.xacro"]
    )
    profile_path = PathJoinSubstitution(
        [FindPackageShare("amr_description"), "config", "diff_drive_profile.yaml"]
    )

    robot_description = ParameterValue(
        Command([
            "xacro ", xacro_path,
            " robot_name:=", robot_name,
            " profile_file:=", profile_path,
            " lidar_samples:=", lidar_samples,
            " lidar_rate:=", lidar_rate,
            " imu_rate:=", imu_rate,
            " use_gazebo:=", use_gazebo,
        ]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument("robot_name", default_value="robot_01"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("use_gazebo", default_value="true"),
        DeclareLaunchArgument("lidar_samples", default_value="180"),
        DeclareLaunchArgument("lidar_rate", default_value="8.0"),
        DeclareLaunchArgument("imu_rate", default_value="40.0"),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            namespace=robot_name,
            name="robot_state_publisher",
            output="screen",
            parameters=[{
                "use_sim_time": use_sim_time,
                "robot_description": robot_description,
            }],
        ),
    ])
