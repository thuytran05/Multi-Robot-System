"""Spawn a single namespaced Differential Drive AMR in Gazebo Harmonic with isolated topic bridges."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    ns = LaunchConfiguration("robot_name").perform(context)
    x = LaunchConfiguration("spawn_x").perform(context)
    y = LaunchConfiguration("spawn_y").perform(context)
    z = LaunchConfiguration("spawn_z").perform(context)
    yaw = LaunchConfiguration("spawn_yaw").perform(context)
    lidar_samples = LaunchConfiguration("lidar_samples").perform(context)
    lidar_rate = LaunchConfiguration("lidar_rate").perform(context)
    imu_rate = LaunchConfiguration("imu_rate").perform(context)
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context)

    desc_share = get_package_share_directory("amr_description")

    desc_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(desc_share, "launch", "description.launch.py")),
        launch_arguments={
            "robot_name": ns,
            "use_sim_time": use_sim_time,
            "use_gazebo": "true",
            "lidar_samples": lidar_samples,
            "lidar_rate": lidar_rate,
            "imu_rate": imu_rate,
        }.items(),
    )

    spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        namespace=ns,
        name="spawn_entity",
        output="screen",
        arguments=[
            "-topic", f"/{ns}/robot_description",
            "-name", ns,
            "-x", x,
            "-y", y,
            "-z", z,
            "-Y", yaw,
        ],
    )

    # Strictly namespaced Gazebo <-> ROS 2 topic bridge (NO /tf bridge so EKF owns TF!)
    robot_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        namespace=ns,
        name="gz_robot_bridge",
        output="screen",
        arguments=[
            f"/{ns}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
            f"/{ns}/odom/unfiltered@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            f"/{ns}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
            f"/{ns}/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU",
            f"/{ns}/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
            f"/model/{ns}/pose@geometry_msgs/msg/PoseStamped[gz.msgs.Pose",
        ],
        remappings=[
            (f"/model/{ns}/pose", f"/{ns}/ground_truth_pose"),
        ],
    )

    return [desc_launch, spawn_entity, robot_bridge]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument("robot_name", default_value="robot_01"),
        DeclareLaunchArgument("spawn_x", default_value="4.5"),
        DeclareLaunchArgument("spawn_y", default_value="1.0"),
        DeclareLaunchArgument("spawn_z", default_value="0.02"),
        DeclareLaunchArgument("spawn_yaw", default_value="1.5708"),
        DeclareLaunchArgument("lidar_samples", default_value="180"),
        DeclareLaunchArgument("lidar_rate", default_value="8.0"),
        DeclareLaunchArgument("imu_rate", default_value="40.0"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        OpaqueFunction(function=_launch_setup),
    ])
