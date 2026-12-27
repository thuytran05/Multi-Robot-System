"""Launch per-robot namespaced Nav2 stack with velocity routing through safety guard."""

import os
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


_RPP_BLOCK = """      FollowPath:
        plugin: "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
        desired_linear_vel: 0.60
        lookahead_dist: 0.55
        min_lookahead_dist: 0.30
        max_lookahead_dist: 0.85
        lookahead_time: 1.2
        rotate_to_heading_angular_vel: 1.1
        transform_tolerance: 0.5
        use_velocity_scaled_lookahead_dist: true
        min_approach_linear_velocity: 0.10
        approach_velocity_scaling_dist: 0.6
        use_collision_detection: true
        max_allowed_time_to_collision_up_to_carrot: 1.0
        use_regulated_linear_velocity_scaling: true
        use_fixed_curvature_lookahead: false
        curvature_lookahead_dist: 0.35
        use_cost_regulated_linear_velocity_scaling: true
        regulated_linear_scaling_min_radius: 0.7
        regulated_linear_scaling_min_speed: 0.18
        use_rotate_to_heading: true
        allow_reversing: false
        rotate_to_heading_min_angle: 0.65
        max_angular_accel: 2.0
        max_robot_pose_search_dist: 6.0"""

_DWB_BLOCK = """      FollowPath:
        plugin: "dwb_core::DWBLocalPlanner"
        debug_trajectory_details: false
        min_vel_x: -0.15
        min_vel_y: 0.0
        max_vel_x: 0.62
        max_vel_y: 0.0
        max_vel_theta: 1.25
        min_speed_xy: 0.0
        max_speed_xy: 0.62
        min_speed_theta: 0.0
        acc_lim_x: 0.70
        acc_lim_y: 0.0
        acc_lim_theta: 2.0
        decel_lim_x: -1.0
        decel_lim_y: 0.0
        decel_lim_theta: -2.2
        vx_samples: 16
        vy_samples: 1
        vtheta_samples: 20
        sim_time: 1.7
        linear_granularity: 0.05
        angular_granularity: 0.025
        transform_tolerance: 0.5
        xy_goal_tolerance: 0.20
        trans_stopped_velocity: 0.08
        short_circuit_trajectory_evaluation: true
        stateful: true
        critics: ["RotateToGoal", "Oscillation", "BaseObstacle", "GoalAlign", "PathAlign", "PathDist", "GoalDist"]
        BaseObstacle.scale: 0.045
        PathAlign.scale: 18.0
        PathAlign.forward_point_distance: 0.38
        GoalAlign.scale: 14.0
        GoalAlign.forward_point_distance: 0.38
        PathDist.scale: 24.0
        GoalDist.scale: 32.0
        RotateToGoal.scale: 16.0
        RotateToGoal.slowing_factor: 4.0
        RotateToGoal.lookahead_time: -1.0
        Oscillation.scale: 1.0
        Oscillation.oscillation_reset_dist: 0.08
        Oscillation.oscillation_reset_angle: 0.25"""

# MPPI Controller adapted from real-robot `thuytran05/ws` DiffDrive config (`navigation_guard_diffdrive.yaml`)
# Tuned for 5-robot Gazebo + active local obstacle avoidance in 2.2-2.6m wide corridors:
#   - 3.0s rollout horizon (30 x 0.10s), 600 trajectories, regenerate_noises=true
#   - CostCritic (consider_footprint=true) maintains full safety margin (inflation=0.42m UNCHANGED)
#   - Balanced PathAlignCritic (7.5) + PathFollowCritic (6.5) lets MPPI smoothly swerve around
#     stopped obstacles/peers inside wide corridors and seamlessly rejoin the Global Path!
_MPPI_BLOCK = """      FollowPath:
        plugin: "nav2_mppi_controller::MPPIController"
        time_steps: 28
        model_dt: <MPPI_MODEL_DT>
        batch_size: 600
        ax_max: 1.4
        ax_min: -1.8
        ay_max: 0.0
        ay_min: 0.0
        az_max: 2.6
        vx_std: 0.22
        vy_std: 0.0
        wz_std: 0.48
        vx_max: 0.62
        vx_min: -0.15
        vy_max: 0.0
        wz_max: 1.25
        iteration_count: 1
        prune_distance: 1.7
        transform_tolerance: 0.4
        temperature: 0.3
        gamma: 0.015
        motion_model: "DiffDrive"
        visualize: true
        TrajectoryVisualizer:
          trajectory_step: 50
          time_step: 10
        regenerate_noises: true
        critics: ["ConstraintCritic", "CostCritic", "GoalCritic", "GoalAngleCritic", "PathAlignCritic", "PathFollowCritic", "PathAngleCritic", "PreferForwardCritic", "KeepRightCritic"]
<KEEP_RIGHT_CRITIC_BLOCK>
        ConstraintCritic:
          enabled: true
          cost_power: 1
          cost_weight: 4.0
        GoalCritic:
          enabled: true
          cost_power: 1
          cost_weight: 6.0
          threshold_to_consider: 1.4
        GoalAngleCritic:
          enabled: true
          cost_power: 1
          cost_weight: 3.0
          threshold_to_consider: 0.5
        PreferForwardCritic:
          enabled: true
          cost_power: 1
          cost_weight: 5.5
          threshold_to_consider: 0.5
        CostCritic:
          enabled: true
          cost_power: 1
          cost_weight: 4.5
          critical_cost: 300.0
          consider_footprint: true
          collision_cost: 1000000.0
          near_goal_distance: 1.0
          trajectory_point_step: 2
        PathAlignCritic:
          enabled: true
          cost_power: 1
          cost_weight: 7.5
          max_path_occupancy_ratio: 0.08
          trajectory_point_step: 3
          threshold_to_consider: 0.5
          offset_from_furthest: 18
          use_path_orientations: false
        PathFollowCritic:
          enabled: true
          cost_power: 1
          cost_weight: 6.5
          offset_from_furthest: 6
          threshold_to_consider: 1.4
        PathAngleCritic:
          enabled: true
          cost_power: 1
          cost_weight: 2.0
          offset_from_furthest: 4
          threshold_to_consider: 0.5
          max_angle_to_furthest: 1.0
          mode: 0"""

_CONTROLLER_BLOCKS = {
    "rpp": _RPP_BLOCK,
    "dwb": _DWB_BLOCK,
    "mppi": _MPPI_BLOCK,
}

_CORRIDOR_GRAPH_PLANNER_BLOCK = """      GridBased:
        plugin: "amr_navigation::CorridorGraphPlanner"
        layout_config: "<LAYOUT_CONFIG>"
        robot_id: "<ROBOT_NS>"
        constraints_topic: "/fleet/corridor_constraints"
        path_resolution: 0.05
        corner_fillet_radius: 0.48
        direct_goal_threshold: 1.25
        costmap_check_enabled: true"""

_NAVFN_PLANNER_BLOCK = """      GridBased:
        plugin: "nav2_navfn_planner::NavfnPlanner"
        tolerance: 0.35
        use_astar: true
        allow_unknown: false"""

_PLANNER_BLOCKS = {
    "corridor_graph": _CORRIDOR_GRAPH_PLANNER_BLOCK,
    "navfn": _NAVFN_PLANNER_BLOCK,
}


def _load_keep_right_block(pkg_share: str, ns: str) -> str:
    kr_path = Path(pkg_share, "config", "keep_right_params.yaml")
    lines = ["        KeepRightCritic:"]
    if kr_path.exists():
        raw_lines = kr_path.read_text(encoding="utf-8").splitlines()
        in_section = False
        for line in raw_lines:
            stripped = line.strip()
            if not stripped or stripped.startswith("#"):
                continue
            if stripped == "KeepRightCritic:":
                in_section = True
                continue
            if in_section:
                if not line.startswith(" "):
                    break
                lines.append(f"          {stripped}")
    lines.append(f'          robot_id: "{ns}"')
    return "\n".join(lines)


def _render_nav2_params(
    ns: str,
    controller_hz: str,
    use_sim_time: str,
    controller_type: str = "mppi",
    planner_type: str = "navfn",
    layout_config: str = "/workspace/config/warehouse/warehouse_large_layout.yaml",
) -> str:
    pkg_share = get_package_share_directory("amr_navigation")
    tmpl = Path(pkg_share, "config", "nav2_params_template.yaml").read_text(encoding="utf-8")
    bt_xml_path = str(Path(pkg_share, "config", "corridor_navigate_through_poses.xml"))
    nav_to_pose_bt_xml_path = str(Path(pkg_share, "config", "nav2_to_pose_keep_right.xml"))
    cblock = _CONTROLLER_BLOCKS.get(controller_type.strip().lower(), _MPPI_BLOCK)
    kr_block = _load_keep_right_block(pkg_share, ns)
    cblock = cblock.replace("<KEEP_RIGHT_CRITIC_BLOCK>", kr_block)
    pblock = _PLANNER_BLOCKS.get(planner_type.strip().lower(), _NAVFN_PLANNER_BLOCK)
    mppi_dt = f"{1.0 / max(1.0, float(controller_hz)):.4f}"
    rendered = (
        tmpl.replace("<CONTROLLER_BLOCK>", cblock)
        .replace("<PLANNER_BLOCK>", pblock)
        .replace("<MPPI_MODEL_DT>", mppi_dt)
        .replace("<LAYOUT_CONFIG>", layout_config)
        .replace("<ROBOT_NS>", ns)
        .replace("<CONTROLLER_HZ>", controller_hz)
        .replace("<USE_SIM_TIME>", use_sim_time)
        .replace("<BT_XML_PATH>", bt_xml_path)
        .replace("<NAV_TO_POSE_BT_XML_PATH>", nav_to_pose_bt_xml_path)
    )
    out_dir = Path(tempfile.gettempdir()) / "warehouse_amr_nav2"
    out_dir.mkdir(parents=True, exist_ok=True)
    out_path = out_dir / f"{ns}_nav2_params.yaml"
    out_path.write_text(rendered, encoding="utf-8")
    return str(out_path)


def _launch_setup(context, *args, **kwargs):
    ns = LaunchConfiguration("robot_name").perform(context)
    controller_hz = LaunchConfiguration("controller_hz").perform(context)
    controller_type = LaunchConfiguration("controller_type").perform(context)
    planner_type = LaunchConfiguration("planner_type").perform(context)
    layout_config = LaunchConfiguration("layout_config").perform(context)
    use_sim_time_str = LaunchConfiguration("use_sim_time").perform(context).lower()
    use_sim_time = use_sim_time_str == "true"

    params_file = _render_nav2_params(
        ns, controller_hz, use_sim_time_str, controller_type, planner_type, layout_config
    )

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
        DeclareLaunchArgument("controller_type", default_value="mppi"),
        DeclareLaunchArgument("planner_type", default_value="navfn"),
        DeclareLaunchArgument(
            "layout_config",
            default_value="/workspace/config/warehouse/warehouse_large_layout.yaml",
        ),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        OpaqueFunction(function=_launch_setup),
    ])
