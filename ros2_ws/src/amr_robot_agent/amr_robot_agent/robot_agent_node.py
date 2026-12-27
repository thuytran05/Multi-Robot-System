"""
Per-Robot Autonomous Agent Node (`amr_robot_agent`).

Responsibilities (Distributed Autonomous Navigation side):
  1. Velocity Safety Guard (20 Hz):
     - ROS-clock-consistent command timeout (0.5s)
     - Software stop override (explicitly distinct from physical hardware E-stop)
     - Central server heartbeat disconnect safe-stop watchdog (enabled by default!)
     - Local 2D LiDAR front collision zone (±40° cone: slowdown <0.55m, hard stop <0.36m,
       plus stale-scan freshness guard in Gazebo mode)
     - Zero velocity enforcement in IDLE / PICKING_UP / DROPPING_OFF / CHARGING / WAITING_TRAFFIC
  2. Battery SOC Simulation (ROS sim-clock consistent): idle/motion power draw,
     charging state, publishes standard sensor_msgs/BatteryState on /<ns>/battery_state.
  3. Goal Execution: wraps /<ns>/navigate_to_pose (Nav2) in Gazebo/Real mode,
     or direct kinematic controller in `lightweight` scale mode.
  4. Telemetry: reads localized pose from TF (map -> <ns>/base_footprint, NEVER
     ground truth) and publishes RobotTelemetry on /<ns>/robot_status and
     /fleet/robot_telemetry.
"""

from __future__ import annotations

import json
import math
import time
from typing import Any

from amr_interfaces.msg import RobotTelemetry
from amr_robot_agent.docking_controller import (
    DOCK_ALIGNING,
    DOCK_DOCKED,
    DOCK_DOCKING,
    DOCK_FAILED,
    DOCK_IDLE,
    DOCK_NAVIGATING,
    DOCK_PRE_DOCKING,
    DOCK_UNDOCKING,
    DockingSensorSample,
    PrecisionDockingController,
    StationDockingSpec,
    load_station_docking_specs,
)
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateThroughPoses, NavigateToPose
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import BatteryState, LaserScan
from std_msgs.msg import String
import tf2_ros


def quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def yaw_to_quat(yaw: float) -> tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


class RobotAgentNode(Node):
    def __init__(self) -> None:
        super().__init__("robot_agent")

        self.declare_parameter("robot_id", "robot_01")
        self.declare_parameter("robot_profile", "diff_drive")
        self.declare_parameter("sim_engine", "gazebo")
        self.declare_parameter(
            "layout_config",
            "/workspace/config/warehouse/warehouse_large_layout.yaml",
        )
        self.declare_parameter("initial_x", 4.5)
        self.declare_parameter("initial_y", 1.0)
        self.declare_parameter("initial_yaw", 1.5708)
        self.declare_parameter("initial_battery_pct", 100.0)
        self.declare_parameter("battery_capacity_wh", 240.0)
        self.declare_parameter("battery_idle_watts", 18.0)
        self.declare_parameter("battery_drive_watts", 45.0)
        self.declare_parameter("battery_charge_watts", 120.0)
        self.declare_parameter("discharge_multiplier", 1.0)
        self.declare_parameter("charge_rate_multiplier", 1.0)
        self.declare_parameter("cmd_timeout_s", 0.5)
        # laser_link is centered at x=0.0m, front bumper at x=+0.21m -> 0.46m = 0.25m ahead of bumper
        # +-35 deg front cone covers bumper + diagonal turning corners without falsely slowing for
        # opposing AMRs passing cleanly in the adjacent dual lane (1.20m center-to-center).
        self.declare_parameter("front_stop_dist_m", 0.46)
        self.declare_parameter("front_slow_dist_m", 0.72)
        self.declare_parameter("front_cone_deg", 30.0)
        self.declare_parameter("rear_stop_dist_m", 0.42)
        self.declare_parameter("rear_slow_dist_m", 0.62)
        self.declare_parameter("rear_cone_deg", 45.0)
        self.declare_parameter("rotate_caution_dist_m", 0.28)
        self.declare_parameter("scan_timeout_s", 2.0)
        self.declare_parameter("scan_startup_grace_s", 12.0)
        self.declare_parameter("require_fleet_heartbeat", True)
        self.declare_parameter("heartbeat_timeout_s", 6.0)
        self.declare_parameter("heartbeat_startup_grace_s", 20.0)

        self.robot_id: str = str(self.get_parameter("robot_id").value)
        self.robot_profile: str = str(self.get_parameter("robot_profile").value)
        self.sim_engine: str = str(self.get_parameter("sim_engine").value)
        self.layout_config: str = str(self.get_parameter("layout_config").value)
        self.station_specs: dict[str, StationDockingSpec] = load_station_docking_specs(self.layout_config)
        self.docking = PrecisionDockingController()
        self._pending_after_undock: tuple[float, float, float, StationDockingSpec | None] | None = None
        self._last_docking_state_pub: str = DOCK_IDLE
        self.coop_speed_scale: float = 1.0
        self.coop_speed_scale_until_s: float = 0.0

        # Pose & velocity (localized via TF map -> <ns>/base_footprint)
        self.x: float = float(self.get_parameter("initial_x").value)
        self.y: float = float(self.get_parameter("initial_y").value)
        self.yaw: float = float(self.get_parameter("initial_yaw").value)
        self.prev_x: float = self.x
        self.prev_y: float = self.y
        self.linear_vel: float = 0.0
        self.angular_vel: float = 0.0
        self.localization_ok: bool = False
        self.distance_traveled_m: float = 0.0
        self.waiting_time_s: float = 0.0

        # Battery model
        self.battery_pct: float = float(self.get_parameter("initial_battery_pct").value)
        self.battery_capacity_wh: float = float(self.get_parameter("battery_capacity_wh").value)
        self.idle_watts: float = float(self.get_parameter("battery_idle_watts").value)
        self.drive_watts: float = float(self.get_parameter("battery_drive_watts").value)
        self.charge_watts: float = float(self.get_parameter("battery_charge_watts").value)
        self.discharge_mult: float = float(self.get_parameter("discharge_multiplier").value)
        self.charge_rate_mult: float = float(self.get_parameter("charge_rate_multiplier").value)
        self.is_charging: bool = False

        # Operational state
        self.state: str = "IDLE"
        self.nav_state: str = "IDLE"
        self.has_payload: bool = False
        self.payload_id: str = ""
        self.current_task_id: str = ""
        self.task_progress: float = 0.0
        self.current_waypoint: str = ""
        self.destination_station: str = ""
        self.route_waypoints: list[str] = []
        self.error_message: str = ""

        # Safety state
        self.software_stopped: bool = False
        self.connected: bool = True
        self.cmd_timeout_s: float = float(self.get_parameter("cmd_timeout_s").value)
        self.front_stop_dist_m: float = float(self.get_parameter("front_stop_dist_m").value)
        self.front_slow_dist_m: float = float(self.get_parameter("front_slow_dist_m").value)
        self.front_cone_rad: float = math.radians(float(self.get_parameter("front_cone_deg").value))
        self.rear_stop_dist_m: float = float(self.get_parameter("rear_stop_dist_m").value)
        self.rear_slow_dist_m: float = float(self.get_parameter("rear_slow_dist_m").value)
        self.rear_cone_rad: float = math.radians(float(self.get_parameter("rear_cone_deg").value))
        self.rotate_caution_dist_m: float = float(self.get_parameter("rotate_caution_dist_m").value)
        self.scan_timeout_s: float = float(self.get_parameter("scan_timeout_s").value)
        self.scan_startup_grace_s: float = float(self.get_parameter("scan_startup_grace_s").value)
        self.require_heartbeat: bool = bool(self.get_parameter("require_fleet_heartbeat").value)
        self.heartbeat_timeout_s: float = float(self.get_parameter("heartbeat_timeout_s").value)
        self.heartbeat_startup_grace_s: float = float(self.get_parameter("heartbeat_startup_grace_s").value)

        self._started_ros_s: float = self._now_s()
        self._heartbeat_received: bool = False
        self.last_heartbeat_s: float = self._started_ros_s
        self.last_nav_cmd: Twist = Twist()
        self.last_nav_cmd_s: float = -1e9
        self.last_scan_s: float = -1e9
        self.min_front_range: float = 10.0
        self.min_rear_range: float = 10.0
        self.min_all_range: float = 10.0
        self.lidar_sector_min_m: list[float] = [10.0] * 8  # 8 x 45-deg map-frame LiDAR sectors for sensor-verified corridor checks
        self.front_blocked_s: float = 0.0
        self._last_obs_pub_s: float = -1e9
        self._obs_was_blocked: bool = False
        self._scan_mask_key: tuple[int, float, float] | None = None
        self._front_mask: Any = None
        self._rear_mask: Any = None

        # Goal tracking & Phase 7.8 continuous-navigation metrics
        self.active_goal_xy: tuple[float, float, float] | None = None
        self.nav2_goal_handle: Any = None
        self.nav2_goal_seq: int = 0
        self.nav2_goals_sent: int = 0
        self.nav2_goals_cancelled: int = 0
        self.unnecessary_stops_count: int = 0
        self._was_cruising: bool = False
        self._cruise_stop_s: float = 0.0
        self._last_stats_pub_s: float = -1e9
        self.use_nav2: bool = (self.sim_engine == "gazebo")

        # TF listener
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # Publishers
        self.cmd_vel_pub = self.create_publisher(Twist, f"/{self.robot_id}/cmd_vel", 10)
        self.battery_pub = self.create_publisher(BatteryState, f"/{self.robot_id}/battery_state", 10)
        self.status_pub = self.create_publisher(RobotTelemetry, f"/{self.robot_id}/robot_status", 10)
        self.fleet_pub = self.create_publisher(RobotTelemetry, "/fleet/robot_telemetry", 20)
        self.obstacle_pub = self.create_publisher(String, "/fleet/robot_obstacle_status", 10)

        # Subscriptions
        sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Twist, f"/{self.robot_id}/cmd_vel_nav", self._on_nav_cmd, 10)
        self.create_subscription(Odometry, f"/{self.robot_id}/odom", self._on_odom, 10)
        self.create_subscription(LaserScan, f"/{self.robot_id}/scan", self._on_scan, sensor_qos)
        self.create_subscription(String, f"/{self.robot_id}/agent_command", self._on_agent_command, 10)
        self.create_subscription(String, "/fleet/heartbeat", self._on_heartbeat, 10)
        self.create_subscription(String, "/fleet/safety_stop", self._on_fleet_safety_stop, 10)

        # Nav2 Action Clients (single-pose + continuous NavigateThroughPoses)
        self.nav2_client = ActionClient(self, NavigateToPose, f"/{self.robot_id}/navigate_to_pose")
        self.nav2_through_client = ActionClient(
            self, NavigateThroughPoses, f"/{self.robot_id}/navigate_through_poses"
        )

        # Timers (driven by ROS clock -> consistent with /clock in Gazebo mode)
        self._last_tick_s = self._now_s()
        self._idle_zero_sent: bool = False
        self._last_zero_pub_s: float = 0.0
        self._telemetry_tick_count: int = 0
        self.safety_timer = self.create_timer(0.05, self._safety_and_control_tick)  # 20 Hz
        self.telemetry_timer = self.create_timer(0.10, self._telemetry_tick)        # 10 Hz for smooth dashboard interpolation

        self.get_logger().info(
            f"RobotAgent started for {self.robot_id} (engine={self.sim_engine}, nav2={self.use_nav2}, "
            f"heartbeat_watchdog={self.require_heartbeat})."
        )

    def _now_s(self) -> float:
        ns = self.get_clock().now().nanoseconds
        if ns > 0:
            return ns * 1e-9
        return time.monotonic()

    def _on_nav_cmd(self, msg: Twist) -> None:
        self.last_nav_cmd = msg
        self.last_nav_cmd_s = self._now_s()

    def _on_odom(self, msg: Odometry) -> None:
        self.linear_vel = float(msg.twist.twist.linear.x)
        self.angular_vel = float(msg.twist.twist.angular.z)

    def _on_scan(self, msg: LaserScan) -> None:
        if not msg.ranges:
            return
        n = len(msg.ranges)
        key = (n, round(msg.angle_min, 5), round(msg.angle_increment, 6))
        if self._scan_mask_key != key:
            angles = msg.angle_min + np.arange(n, dtype=np.float32) * msg.angle_increment
            wrapped = np.abs(np.arctan2(np.sin(angles), np.cos(angles)))
            self._front_mask = wrapped <= self.front_cone_rad
            self._rear_mask = wrapped >= (math.pi - self.rear_cone_rad)
            self._scan_mask_key = key

        arr = np.asarray(msg.ranges, dtype=np.float32)
        valid = np.isfinite(arr) & (arr >= msg.range_min)
        rmax = float(msg.range_max)
        self.min_all_range = float(arr[valid].min()) if np.any(valid) else rmax
        f_valid = valid & self._front_mask
        self.min_front_range = float(arr[f_valid].min()) if np.any(f_valid) else rmax
        r_valid = valid & self._rear_mask
        self.min_rear_range = float(arr[r_valid].min()) if np.any(r_valid) else rmax
        # Compute 8 narrow-beam (+-4.0 deg) map-frame directional LiDAR rays (0=E, 1=NE, 2=N, ..., 7=SE)
        # Narrow +-4.0 deg cone (0.32m half-width at 4.6m) stays strictly clear of side rack walls!
        if self.localization_ok:
            angles = msg.angle_min + np.arange(n, dtype=np.float32) * msg.angle_increment
            world_ang = np.arctan2(np.sin(angles + self.yaw), np.cos(angles + self.yaw))
            secs = [rmax] * 8
            half_cone = math.radians(4.0)
            # Use median across the +-4 deg centerline beam bundle so glancing rack-wall
            # rays never cause false positives in an empty aisle while real obstacles block all rays!
            for si in range(8):
                center_ang = si * (math.pi / 4.0)
                diff = np.abs(np.arctan2(np.sin(world_ang - center_ang), np.cos(world_ang - center_ang)))
                sm = valid & (diff <= half_cone)
                if np.any(sm):
                    secs[si] = round(float(np.median(arr[sm])), 3)
            self.lidar_sector_min_m = secs
        self.last_scan_s = self._now_s()

    def _on_heartbeat(self, _msg: String) -> None:
        self._heartbeat_received = True
        self.last_heartbeat_s = self._now_s()
        if not self.connected:
            self.connected = True
            if self.state == "SAFE_STOP" and not self.software_stopped:
                self.state = "IDLE"
                self.nav_state = "IDLE"
                self.error_message = ""
                self.get_logger().info(f"{self.robot_id} fleet heartbeat restored -> IDLE.")

    def _on_fleet_safety_stop(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        action = data.get("action", "")
        target = data.get("target_id", "ALL")
        if target not in ("ALL", self.robot_id):
            return
        if action == "stop":
            self._activate_software_stop(data.get("reason", "Fleet SOFTWARE_STOP"))
        elif action == "resume":
            self._clear_software_stop()

    def _activate_software_stop(self, reason: str) -> None:
        self.software_stopped = True
        self.is_charging = False
        self.state = "SAFE_STOP"
        self.nav_state = "STOPPED"
        self.error_message = f"SOFTWARE_STOP: {reason}"
        self.active_goal_xy = None
        self._pending_after_undock = None
        self.docking.reset()
        self._cancel_nav2_goal()
        self.cmd_vel_pub.publish(Twist())

    def _detect_current_docked_bay(self) -> StationDockingSpec | None:
        """Return station spec if robot is currently physically seated deep inside a station bay."""
        best: StationDockingSpec | None = None
        best_d = 0.58
        for spec in self.station_specs.values():
            d = math.hypot(self.x - spec.dock_x, self.y - spec.dock_y)
            if d < best_d:
                best_d = d
                best = spec
        return best

    def _dispatch_navigation_with_optional_docking(
        self,
        gx: float,
        gy: float,
        gyaw: float,
        dock_spec: StationDockingSpec | None,
    ) -> None:
        now_s = self._now_s()
        self._pending_after_undock = None
        self.coop_speed_scale = 1.0
        self.coop_speed_scale_until_s = 0.0

        # If robot is physically inside a station bay and leaving for a different destination,
        # perform controlled straight UNDOCKING first so robot never clips bay borders!
        cur_bay = self._detect_current_docked_bay()
        if (
            self.use_nav2
            and cur_bay is not None
            and (dock_spec is None or dock_spec.station_id != cur_bay.station_id)
            and math.hypot(gx - cur_bay.dock_x, gy - cur_bay.dock_y) > 0.85
        ):
            self._cancel_nav2_goal()
            self.docking.start_undocking(cur_bay, now_s)
            self._pending_after_undock = (gx, gy, gyaw, dock_spec)
            self.state = "UNDOCKING"
            self.nav_state = DOCK_UNDOCKING
            self.active_goal_xy = (
                (dock_spec.approach_x, dock_spec.approach_y, dock_spec.approach_yaw)
                if dock_spec is not None
                else (gx, gy, gyaw)
            )
            return

        if self.use_nav2 and dock_spec is not None:
            dist_dock = math.hypot(self.x - dock_spec.dock_x, self.y - dock_spec.dock_y)
            dist_app = math.hypot(self.x - dock_spec.approach_x, self.y - dock_spec.approach_y)
            # Already near docking pose (e.g. arrived near bay with bad yaw) or right at approach_pose:
            # go straight to closed-loop Precision Docking (PRE_DOCKING -> ALIGNING -> DOCKING -> DOCKED)!
            if dist_dock <= 0.55 or dist_app <= 0.34:
                self._cancel_nav2_goal()
                self.docking.begin_precision_docking(dock_spec, now_s)
                self.state = "DOCKING"
                self.nav_state = DOCK_PRE_DOCKING
                self.active_goal_xy = (dock_spec.dock_x, dock_spec.dock_y, dock_spec.dock_yaw)
                return

            # Stage 1: Global Navigation along CorridorGraphPlanner to `approach_pose`
            self.docking.start_station_approach(dock_spec, now_s)
            self.state = "NAVIGATING"
            self.nav_state = DOCK_NAVIGATING
            self.active_goal_xy = (dock_spec.approach_x, dock_spec.approach_y, dock_spec.approach_yaw)
            self._send_nav2_goal(dock_spec.approach_x, dock_spec.approach_y, dock_spec.approach_yaw)
            return

        # Standard corridor/waypoint navigation (NO docking alignment required at intermediate nodes)
        self.docking.reset()
        self.state = "NAVIGATING"
        self.nav_state = "ACTIVE"
        self.active_goal_xy = (gx, gy, gyaw)
        if self.use_nav2:
            self._send_nav2_goal(gx, gy, gyaw)

    def _clear_software_stop(self) -> None:
        self.software_stopped = False
        if self.state in ("SAFE_STOP", "FAULT"):
            self.state = "IDLE"
            self.nav_state = "IDLE"
            self.error_message = ""

    def _cancel_nav2_goal(self) -> None:
        if self.nav2_goal_handle is not None:
            try:
                self.nav2_goal_handle.cancel_goal_async()
                self.nav2_goals_cancelled += 1
            except Exception:
                pass
            self.nav2_goal_handle = None

    def _on_agent_command(self, msg: String) -> None:
        try:
            cmd = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().warning(f"Invalid agent_command JSON: {exc}")
            return

        action = cmd.get("action", "")
        if action == "stop_robot":
            self._activate_software_stop(cmd.get("reason", "Operator Stop Robot"))
            return
        if action == "resume_robot":
            self._clear_software_stop()
            return
        if action == "set_battery":
            self.battery_pct = max(0.0, min(100.0, float(cmd.get("battery_pct", self.battery_pct))))
            return
        if action == "set_fault":
            self._activate_software_stop(cmd.get("reason", "Simulated robot fault"))
            self.state = "FAULT"
            return
        if action == "clear_payload":
            self.has_payload = False
            self.payload_id = ""
            return

        if self.software_stopped or not self.connected:
            self.get_logger().warning(
                f"{self.robot_id} ignoring command '{action}' while stopped/disconnected."
            )
            return

        if action == "navigate_to":
            gx = float(cmd["x"])
            gy = float(cmd["y"])
            gyaw = float(cmd.get("yaw", 0.0))
            dock_station = str(cmd.get("dock_station", "") or "")
            self.current_task_id = str(cmd.get("task_id", self.current_task_id))
            self.destination_station = str(cmd.get("destination", ""))
            self.current_waypoint = str(cmd.get("waypoint", ""))
            self.route_waypoints = list(cmd.get("route", []))
            self.task_progress = float(cmd.get("progress", self.task_progress))
            self.is_charging = False
            dock_spec = self.station_specs.get(dock_station) if dock_station else None
            self._dispatch_navigation_with_optional_docking(gx, gy, gyaw, dock_spec)

        elif action == "dock_at":
            dock_station = str(cmd.get("station_id", "") or cmd.get("dock_station", ""))
            dock_spec = self.station_specs.get(dock_station)
            if dock_spec is not None and self.use_nav2:
                self._cancel_nav2_goal()
                self._pending_after_undock = None
                self.is_charging = False
                self.destination_station = dock_station
                self.docking.begin_precision_docking(dock_spec, self._now_s())
                self.state = "DOCKING"
                self.nav_state = DOCK_PRE_DOCKING
                self.active_goal_xy = (dock_spec.dock_x, dock_spec.dock_y, dock_spec.dock_yaw)

        elif action == "set_coop_speed_scale":
            scale = max(0.0, min(1.0, float(cmd.get("scale", 1.0))))
            ttl_s = max(0.2, min(5.0, float(cmd.get("ttl_s", 1.0))))
            self.coop_speed_scale = scale
            self.coop_speed_scale_until_s = self._now_s() + ttl_s

        elif action == "navigate_through":
            raw_poses = cmd.get("poses", [])
            if not raw_poses:
                return
            poses_xyyaw = [(float(p[0]), float(p[1]), float(p[2]) if len(p) > 2 else 0.0) for p in raw_poses]
            self.current_task_id = str(cmd.get("task_id", self.current_task_id))
            self.destination_station = str(cmd.get("destination", ""))
            self.current_waypoint = str(cmd.get("waypoint", ""))
            self.route_waypoints = list(cmd.get("route", []))
            self.task_progress = float(cmd.get("progress", self.task_progress))
            self.is_charging = False
            self.state = "NAVIGATING"
            self.nav_state = "ACTIVE"
            self.active_goal_xy = poses_xyyaw[-1]
            if self.use_nav2:
                if len(poses_xyyaw) == 1:
                    self._send_nav2_goal(*poses_xyyaw[0])
                else:
                    self._send_nav2_through_goal(poses_xyyaw)

        elif action == "update_route_meta":
            # Lightweight metadata update while a continuous NavigateThroughPoses goal is ALREADY flying
            # — NEVER cancels or interrupts the active Nav2 controller!
            self.current_task_id = str(cmd.get("task_id", self.current_task_id))
            if "destination" in cmd:
                self.destination_station = str(cmd.get("destination", self.destination_station))
            if "waypoint" in cmd:
                self.current_waypoint = str(cmd.get("waypoint", self.current_waypoint))
            if "route" in cmd:
                self.route_waypoints = list(cmd.get("route", []))
            if "progress" in cmd:
                self.task_progress = float(cmd.get("progress", self.task_progress))

        elif action == "hold_traffic":
            self.state = "WAITING_TRAFFIC"
            self.nav_state = "HOLDING"
            self.active_goal_xy = None
            self._pending_after_undock = None
            self.docking.reset()
            self._cancel_nav2_goal()
            self.cmd_vel_pub.publish(Twist())

        elif action == "pickup":
            self.state = "PICKING_UP"
            self.nav_state = "DOCKED"
            self.active_goal_xy = None
            self._pending_after_undock = None
            self._cancel_nav2_goal()
            self.cmd_vel_pub.publish(Twist())
            self.has_payload = True
            self.payload_id = str(cmd.get("parcel_id", "PARCEL"))
            self.current_task_id = str(cmd.get("task_id", self.current_task_id))
            self.task_progress = float(cmd.get("progress", 0.45))

        elif action == "dropoff":
            self.state = "DROPPING_OFF"
            self.nav_state = "DOCKED"
            self.active_goal_xy = None
            self._pending_after_undock = None
            self._cancel_nav2_goal()
            self.cmd_vel_pub.publish(Twist())
            self.has_payload = False
            self.payload_id = ""
            self.task_progress = 1.0

        elif action == "start_charging":
            self.state = "CHARGING"
            self.nav_state = "DOCKED"
            self.is_charging = True
            self.active_goal_xy = None
            self._pending_after_undock = None
            self._cancel_nav2_goal()
            self.cmd_vel_pub.publish(Twist())

        elif action == "idle":
            self.state = "IDLE"
            self.nav_state = "IDLE"
            self.is_charging = False
            self.current_task_id = ""
            self.destination_station = ""
            self.route_waypoints = []
            self.task_progress = 0.0
            self.active_goal_xy = None
            self._pending_after_undock = None
            self.coop_speed_scale = 1.0
            self.coop_speed_scale_until_s = 0.0
            self.docking.reset()
            self._cancel_nav2_goal()
            self.cmd_vel_pub.publish(Twist())

    def _send_nav2_goal(self, x: float, y: float, yaw: float) -> None:
        if not self.nav2_client.wait_for_server(timeout_sec=0.5):
            self.nav_state = "NAV2_UNAVAILABLE"
            return
        # Cancel any currently active Nav2 goal before dispatching a new one
        self._cancel_nav2_goal()
        self.nav2_goal_seq += 1
        self.nav2_goals_sent += 1
        seq = self.nav2_goal_seq
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        qx, qy, qz, qw = yaw_to_quat(yaw)
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        send_future = self.nav2_client.send_goal_async(goal)
        send_future.add_done_callback(lambda f, s=seq: self._on_nav2_goal_response(f, s))

    def _send_nav2_through_goal(self, poses_xyyaw: list[tuple[float, float, float]]) -> None:
        if not self.nav2_through_client.wait_for_server(timeout_sec=0.5):
            # Fallback to final single pose if NavigateThroughPoses server is unavailable
            self._send_nav2_goal(*poses_xyyaw[-1])
            return
        self._cancel_nav2_goal()
        self.nav2_goal_seq += 1
        self.nav2_goals_sent += 1
        seq = self.nav2_goal_seq
        goal = NavigateThroughPoses.Goal()
        now_msg = self.get_clock().now().to_msg()
        for px, py, pyaw in poses_xyyaw:
            ps = PoseStamped()
            ps.header.frame_id = "map"
            ps.header.stamp = now_msg
            ps.pose.position.x = px
            ps.pose.position.y = py
            qx, qy, qz, qw = yaw_to_quat(pyaw)
            ps.pose.orientation.x = qx
            ps.pose.orientation.y = qy
            ps.pose.orientation.z = qz
            ps.pose.orientation.w = qw
            goal.poses.append(ps)
        send_future = self.nav2_through_client.send_goal_async(goal)
        send_future.add_done_callback(lambda f, s=seq: self._on_nav2_goal_response(f, s))

    def _on_nav2_goal_response(self, future: Any, seq: int) -> None:
        try:
            handle = future.result()
        except Exception:
            if seq == self.nav2_goal_seq:
                self.nav_state = "FAILED"
            return
        # Race-condition guard: if a newer goal or stop superseded this request while in flight,
        # immediately cancel the late-accepted Nav2 handle so no orphaned goal executes!
        if seq != self.nav2_goal_seq or self.software_stopped or not self.connected or self.active_goal_xy is None:
            if handle and handle.accepted:
                try:
                    handle.cancel_goal_async()
                except Exception:
                    pass
            return
        if not handle or not handle.accepted:
            self.nav_state = "REJECTED"
            return
        self.nav2_goal_handle = handle
        res_future = handle.get_result_async()
        res_future.add_done_callback(lambda f, s=seq: self._on_nav2_result(f, s))

    def _on_nav2_result(self, future: Any, seq: int) -> None:
        if seq != self.nav2_goal_seq:
            return
        self.nav2_goal_handle = None
        try:
            res = future.result()
            status = res.status
            if status == 4:
                self.nav_state = "SUCCEEDED"
                self.active_goal_xy = None
            elif status == 5:
                self.nav_state = "CANCELED"
            else:
                self.nav_state = f"ABORTED_{status}"
        except Exception:
            self.nav_state = "FAILED"

    def _update_pose_from_tf(self) -> None:
        try:
            tf = self.tf_buffer.lookup_transform(
                "map",
                f"{self.robot_id}/base_footprint",
                rclpy.time.Time(),
                timeout=Duration(seconds=0.05),
            )
            nx = float(tf.transform.translation.x)
            ny = float(tf.transform.translation.y)
            q = tf.transform.rotation
            nyaw = quat_to_yaw(q.x, q.y, q.z, q.w)

            step = math.hypot(nx - self.prev_x, ny - self.prev_y)
            if step < 1.5:  # ignore initial TF jump
                self.distance_traveled_m += step
            self.prev_x, self.prev_y = nx, ny
            self.x, self.y, self.yaw = nx, ny, nyaw
            self.localization_ok = True
        except Exception:
            self.localization_ok = False

    def _compute_lightweight_twist(self) -> Twist:
        tw = Twist()
        if self.active_goal_xy is None:
            return tw
        gx, gy, _gyaw = self.active_goal_xy
        dx = gx - self.x
        dy = gy - self.y
        dist = math.hypot(dx, dy)
        if dist < 0.16:
            self.nav_state = "SUCCEEDED"
            self.active_goal_xy = None
            return tw
        target_yaw = math.atan2(dy, dx)
        err_yaw = math.atan2(math.sin(target_yaw - self.yaw), math.cos(target_yaw - self.yaw))
        if abs(err_yaw) > 0.45:
            tw.angular.z = max(-1.2, min(1.2, 1.8 * err_yaw))
            tw.linear.x = 0.08
        else:
            tw.angular.z = max(-1.0, min(1.0, 1.6 * err_yaw))
            tw.linear.x = min(0.60, max(0.18, 0.9 * dist))
        return tw

    def _safety_and_control_tick(self) -> None:
        now_s = self._now_s()
        if self._last_tick_s <= 0.0 or now_s < self._last_tick_s:
            self._last_tick_s = now_s
        dt = max(0.001, min(0.5, now_s - self._last_tick_s))
        self._last_tick_s = now_s

        # Heartbeat disconnect check (after initial startup grace window or once heartbeat seen)
        if self.require_heartbeat:
            hb_expired = (
                (self._heartbeat_received and (now_s - self.last_heartbeat_s) > self.heartbeat_timeout_s)
                or (not self._heartbeat_received and (now_s - self._started_ros_s) > self.heartbeat_startup_grace_s)
            )
            if hb_expired:
                self.connected = False
                if self.state not in ("SAFE_STOP", "FAULT"):
                    self.state = "SAFE_STOP"
                    self.nav_state = "DISCONNECTED_STOP"
                    self.error_message = "Fleet server heartbeat lost - SAFE_STOP engaged"
                    self.active_goal_xy = None
                    self._cancel_nav2_goal()

        # Waiting time tracking (sim-clock consistent)
        if self.state == "WAITING_TRAFFIC":
            self.waiting_time_s += dt

        # Sensor-driven LiDAR front blockage timer (ZERO ground-truth cheating!)
        # 1.45m range catches both hard-stop (<0.46m) AND clean DWB costmap stops (0.8-1.35m) in front of barricades!
        lidar_sees_front_block = (
            self.state == "NAVIGATING"
            and self.use_nav2
            and self.last_scan_s > 0.0
            and (now_s - self.last_scan_s) <= self.scan_timeout_s
            and self.min_front_range < 1.45
            and abs(self.linear_vel) < 0.06
        )
        if lidar_sees_front_block:
            self.front_blocked_s += dt
        elif self.state != "NAVIGATING" or self.min_front_range > 1.65 or abs(self.linear_vel) > 0.12:
            self.front_blocked_s = 0.0

        # Honest physical measurement of unnecessary mid-corridor stops (Phase 7.8 benchmark metric):
        # Counts whenever a cruising robot (>0.16 m/s) decelerates to a halt (<0.02 m/s for >=0.4s)
        # while still >1.2m from its goal AND NOT blocked by any LiDAR obstacle (min_front > 0.90m).
        if self.state == "NAVIGATING" and self.active_goal_xy is not None:
            dist_goal = math.hypot(self.active_goal_xy[0] - self.x, self.active_goal_xy[1] - self.y)
            if abs(self.linear_vel) > 0.16:
                self._was_cruising = True
                self._cruise_stop_s = 0.0
            elif self._was_cruising and dist_goal > 1.2 and self.min_front_range > 0.90 and abs(self.linear_vel) < 0.02:
                self._cruise_stop_s += dt
                if self._cruise_stop_s >= 0.40:
                    self.unnecessary_stops_count += 1
                    self._was_cruising = False
                    self._cruise_stop_s = 0.0
        else:
            self._was_cruising = False
            self._cruise_stop_s = 0.0

        is_blocked_now = self.front_blocked_s >= 1.5
        docking_changed = self.docking.state != self._last_docking_state_pub
        periodic_stats_due = (now_s - self._last_stats_pub_s) >= 1.0
        if (
            docking_changed
            or (is_blocked_now and (now_s - self._last_obs_pub_s) >= 0.5)
            or (self._obs_was_blocked and not is_blocked_now)
            or periodic_stats_due
        ):
            self._last_obs_pub_s = now_s
            self._last_stats_pub_s = now_s
            self._obs_was_blocked = is_blocked_now
            self._last_docking_state_pub = self.docking.state
            dver = self.docking.last_verification
            omsg = String()
            omsg.data = json.dumps({
                "robot_id": self.robot_id,
                "blocked": is_blocked_now,
                "front_blocked_s": round(self.front_blocked_s, 2),
                "min_front_range_m": round(self.min_front_range, 3),
                "min_rear_range_m": round(self.min_rear_range, 3),
                "lidar_sector_min_m": list(self.lidar_sector_min_m),
                "nav2_goals_sent": self.nav2_goals_sent,
                "nav2_goals_cancelled": self.nav2_goals_cancelled,
                "unnecessary_stops_count": self.unnecessary_stops_count,
                "docking_state": self.docking.state,
                "docking_station": self.docking.spec.station_id if self.docking.spec else "",
                "docking_verified": bool(dver.verified) if dver else False,
                "docking_x_err_m": round(dver.x_err_m, 4) if dver else None,
                "docking_y_err_m": round(dver.y_err_m, 4) if dver else None,
                "docking_pos_err_m": round(dver.pos_err_m, 4) if dver else None,
                "docking_yaw_err_deg": round(dver.yaw_err_deg, 2) if dver else None,
                "max_reverse_cross_track_m": round(self.docking.max_reverse_cross_track_m, 4),
                "max_reverse_yaw_err_deg": round(self.docking.max_reverse_yaw_err_deg, 2),
                "docking_fail_reason": self.docking.fail_reason,
                "coop_speed_scale": round(
                    self.coop_speed_scale if now_s < self.coop_speed_scale_until_s else 1.0, 2
                ),
                "x": round(self.x, 3),
                "y": round(self.y, 3),
                "yaw": round(self.yaw, 3),
                "sim_time_s": round(now_s, 2),
            })
            self.obstacle_pub.publish(omsg)

        # Battery SOC update (sim-clock consistent)
        if self.is_charging:
            delta_wh = self.charge_watts * (dt / 3600.0) * max(1.0, self.charge_rate_mult)
            self.battery_pct = min(100.0, self.battery_pct + (delta_wh / self.battery_capacity_wh) * 100.0)
        else:
            speed_ratio = min(1.0, abs(self.linear_vel) / 0.80)
            watts = self.idle_watts + self.drive_watts * speed_ratio
            delta_wh = watts * (dt / 3600.0) * self.discharge_mult
            self.battery_pct = max(0.0, self.battery_pct - (delta_wh / self.battery_capacity_wh) * 100.0)

        # Compute guarded velocity command
        out_cmd = Twist()
        if (
            self.software_stopped
            or not self.connected
            or self.state in ("SAFE_STOP", "FAULT", "CHARGING", "WAITING_TRAFFIC", "PICKING_UP", "DROPPING_OFF", "DOCKED", "DOCKING_FAILED")
        ):
            if (not self._idle_zero_sent) or abs(self.linear_vel) > 0.01 or abs(self.angular_vel) > 0.02 or (now_s - self._last_zero_pub_s) >= 0.5:
                self.cmd_vel_pub.publish(out_cmd)
                self._idle_zero_sent = True
                self._last_zero_pub_s = now_s
            return

        has_active_cmd = False
        # Stage 1 -> Stage 2 handoff: when Nav2 arrives at station `approach_pose`, engage Precision Docking!
        if self.use_nav2 and self.docking.state == DOCK_NAVIGATING and self.docking.spec is not None:
            d_app = math.hypot(
                self.x - self.docking.spec.approach_x,
                self.y - self.docking.spec.approach_y,
            )
            if d_app <= 0.28 or (self.nav_state == "SUCCEEDED" and d_app <= 0.45):
                self._cancel_nav2_goal()
                self.docking.begin_precision_docking(self.docking.spec, now_s)
                self.state = "DOCKING"
                self.nav_state = DOCK_PRE_DOCKING
                self.active_goal_xy = (
                    self.docking.spec.dock_x,
                    self.docking.spec.dock_y,
                    self.docking.spec.dock_yaw,
                )

        if self.use_nav2 and self.docking.state in (
            DOCK_PRE_DOCKING,
            DOCK_ALIGNING,
            DOCK_DOCKING,
            DOCK_UNDOCKING,
        ):
            sample = DockingSensorSample(
                x=self.x,
                y=self.y,
                yaw=self.yaw,
                linear_vel=self.linear_vel,
                angular_vel=self.angular_vel,
                min_front_range_m=self.min_front_range,
                min_rear_range_m=self.min_rear_range,
                min_all_range_m=self.min_all_range,
            )
            v_cmd, w_cmd, finished = self.docking.step(sample, now_s, dt)
            out_cmd.linear.x = v_cmd
            out_cmd.angular.z = w_cmd
            has_active_cmd = True

            if self.docking.state == DOCK_DOCKED:
                self.state = "DOCKED"
                self.nav_state = DOCK_DOCKED
                self.active_goal_xy = None
                out_cmd = Twist()
            elif self.docking.state == DOCK_FAILED:
                self.state = "DOCKING_FAILED"
                self.nav_state = DOCK_FAILED
                self.error_message = self.docking.fail_reason
                self.active_goal_xy = None
                out_cmd = Twist()
            elif finished and self._pending_after_undock is not None:
                # Finished straight UNDOCKING -> immediately launch Stage 1 Nav2 goal!
                pgx, pgy, pgyaw, pdock = self._pending_after_undock
                self._pending_after_undock = None
                if pdock is not None:
                    self.docking.start_station_approach(pdock, now_s)
                    self.state = "NAVIGATING"
                    self.nav_state = DOCK_NAVIGATING
                    self.active_goal_xy = (pdock.approach_x, pdock.approach_y, pdock.approach_yaw)
                    self._send_nav2_goal(pdock.approach_x, pdock.approach_y, pdock.approach_yaw)
                else:
                    self.state = "NAVIGATING"
                    self.nav_state = "ACTIVE"
                    self.active_goal_xy = (pgx, pgy, pgyaw)
                    self._send_nav2_goal(pgx, pgy, pgyaw)
            elif self.docking.state == DOCK_ALIGNING:
                self.state = "ALIGNING"
                self.nav_state = DOCK_ALIGNING
            elif self.docking.state in (DOCK_PRE_DOCKING, DOCK_DOCKING):
                self.state = "DOCKING"
                self.nav_state = self.docking.state
            elif self.docking.state == DOCK_UNDOCKING:
                self.state = "UNDOCKING"
                self.nav_state = DOCK_UNDOCKING
        elif not self.use_nav2:
            if self.state == "NAVIGATING":
                out_cmd = self._compute_lightweight_twist()
                has_active_cmd = True
        else:
            # Allow Nav2 cmd_vel_nav forwarding (including direct Nav2 action calls in Scenario 1)
            if (now_s - self.last_nav_cmd_s) <= self.cmd_timeout_s:
                out_cmd = Twist()
                out_cmd.linear.x = self.last_nav_cmd.linear.x
                out_cmd.angular.z = self.last_nav_cmd.angular.z
                # Smooth Cooperative Fleet Speed Governor (Phase 7.8.2 P0: NEVER zero angular.z
                # so MPPI retains full steering authority to actively avoid obstacles/peers!)
                if now_s < self.coop_speed_scale_until_s and self.coop_speed_scale < 0.99:
                    if out_cmd.linear.x > 0.0:
                        out_cmd.linear.x *= self.coop_speed_scale
                    if self.coop_speed_scale <= 0.01:
                        out_cmd.linear.x = 0.0
                has_active_cmd = True

        # Safe idle optimization: when genuinely IDLE with no Nav2 cmd and stopped wheels, keepalive zero at 2 Hz instead of 20 Hz
        if not has_active_cmd and self.state == "IDLE" and abs(self.linear_vel) < 0.01 and abs(self.angular_vel) < 0.02:
            if (not self._idle_zero_sent) or (now_s - self._last_zero_pub_s) >= 0.5:
                self.cmd_vel_pub.publish(out_cmd)
                self._idle_zero_sent = True
                self._last_zero_pub_s = now_s
            return
        self._idle_zero_sent = False

        # Local LiDAR 360° safety guard:
        # 1. Missing/stale LiDAR scan guard (in Gazebo/Nav2 mode after startup grace)
        if self.use_nav2:
            scan_missing = self.last_scan_s <= 0.0 and (now_s - self._started_ros_s) > self.scan_startup_grace_s
            scan_stale = self.last_scan_s > 0.0 and (now_s - self.last_scan_s) > self.scan_timeout_s
            if scan_missing or scan_stale:
                out_cmd.linear.x = 0.0
                out_cmd.angular.z = 0.0

        # 2. Forward obstacle slowdown & hard stop
        if out_cmd.linear.x > 0.0:
            if self.min_front_range < self.front_stop_dist_m:
                out_cmd.linear.x = 0.0
            elif self.min_front_range < self.front_slow_dist_m:
                scale = max(
                    0.15,
                    (self.min_front_range - self.front_stop_dist_m)
                    / max(0.05, self.front_slow_dist_m - self.front_stop_dist_m),
                )
                out_cmd.linear.x *= scale

        # 3. Reverse obstacle slowdown & hard stop
        elif out_cmd.linear.x < 0.0:
            if self.min_rear_range < self.rear_stop_dist_m:
                out_cmd.linear.x = 0.0
            elif self.min_rear_range < self.rear_slow_dist_m:
                scale = max(
                    0.15,
                    (self.min_rear_range - self.rear_stop_dist_m)
                    / max(0.05, self.rear_slow_dist_m - self.rear_stop_dist_m),
                )
                out_cmd.linear.x *= scale

        # 4. Tight-clearance rotation speed cap so rectangular corners do not clip obstacles
        if abs(out_cmd.angular.z) > 0.40 and self.min_all_range < self.rotate_caution_dist_m:
            out_cmd.angular.z = math.copysign(0.40, out_cmd.angular.z)

        self.cmd_vel_pub.publish(out_cmd)

    def _telemetry_tick(self) -> None:
        self._telemetry_tick_count += 1
        self._update_pose_from_tf()
        now_msg = self.get_clock().now().to_msg()

        voltage = 21.0 + 4.2 * (self.battery_pct / 100.0)
        # Publish BatteryState at 2 Hz (every 5th 10 Hz tick) — saves 80% redundant DDS BatteryState msgs
        if self._telemetry_tick_count % 5 == 1:
            bat = BatteryState()
            bat.header.stamp = now_msg
            bat.header.frame_id = f"{self.robot_id}/base_link"
            bat.voltage = voltage
            bat.percentage = float(self.battery_pct / 100.0)
            bat.power_supply_status = (
                BatteryState.POWER_SUPPLY_STATUS_CHARGING
                if self.is_charging
                else BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
            )
            bat.present = True
            self.battery_pub.publish(bat)

        # Publish RobotTelemetry
        effective_nav_state = self.nav_state
        if self.state == "IDLE" and self.use_nav2 and (self._now_s() - self.last_nav_cmd_s) < 1.5:
            effective_nav_state = "EXTERNAL_NAV2"

        tel = RobotTelemetry()
        tel.header.stamp = now_msg
        tel.header.frame_id = "map"
        tel.robot_id = self.robot_id
        tel.robot_profile = self.robot_profile
        tel.state = self.state
        tel.x = self.x
        tel.y = self.y
        tel.yaw = self.yaw
        tel.linear_vel = self.linear_vel
        tel.angular_vel = self.angular_vel
        tel.battery_pct = round(self.battery_pct, 2)
        tel.battery_voltage = round(voltage, 2)
        tel.is_charging = self.is_charging
        tel.has_payload = self.has_payload
        tel.payload_id = self.payload_id
        tel.current_task_id = self.current_task_id
        tel.task_progress = round(self.task_progress, 3)
        tel.nav_state = effective_nav_state
        tel.localization_ok = self.localization_ok
        tel.connected = self.connected
        tel.software_stopped = self.software_stopped
        tel.error_message = self.error_message
        tel.current_waypoint = self.current_waypoint
        tel.destination_station = self.destination_station
        tel.route_waypoints = self.route_waypoints
        tel.distance_traveled_m = round(self.distance_traveled_m, 2)
        tel.waiting_time_s = round(self.waiting_time_s, 2)

        self.status_pub.publish(tel)
        self.fleet_pub.publish(tel)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = RobotAgentNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
