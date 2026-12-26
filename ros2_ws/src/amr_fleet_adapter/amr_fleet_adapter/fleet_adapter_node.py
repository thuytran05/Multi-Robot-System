"""
Unified Native Open-RMF Fleet Adapter & Industrial WMS/Safety Supervisor (`amr_fleet_adapter`).

Phase 7.1 Architectural Unification (Single Traffic & Dispatch Authority = Open-RMF):
  - Instantiates native `rmf_adapter.Adapter` + `EasyFullControl` (`FleetConfiguration.from_config_files`)
    connected directly to `rmf_traffic_schedule_primary`, `rmf_traffic_blockade`, and `rmf_task_dispatcher`.
  - Registers every YAML-configured robot as a real RMF Schedule Participant (`easy_fleet.add_robot`),
    feeding live localized TF pose (AMCL + EKF, NEVER ground truth) and battery SOC at 4 Hz so
    Open-RMF submits real itineraries (`/rmf_traffic/itinerary_set`) and runs space-time traffic
    negotiation (`/rmf_traffic/negotiation_notice`, `/rmf_traffic/negotiation_conclusion`).
  - Dispatches WMS sorting tasks as Open-RMF `compose` tasks (`go_to_place(pickup)` ->
    `perform_action(pickup)` -> `go_to_place(dropoff)` -> `perform_action(dropoff)`) via
    `/task_api_requests` (`TRANSIENT_LOCAL` QoS) so `rmf_task_dispatcher` performs real bidding
    and task award (`/rmf_task/bid_notice`, `/rmf_task/dispatch_request`).
  - Executes RMF `navigate`, `stop`, and `action_executor` (`pickup`, `dropoff`, `charge`) callbacks
    through per-robot `amr_robot_agent` -> Nav2 (`/<ns>/navigate_to_pose`) or lightweight mode.
  - Provides non-conflicting WMS domain gating (station capacity=1 on pickup & dropoff, strict
    payload integrity, exclusive charger allocation) and independent safety/progress auditing
    (physical collision/near-miss, starvation, no-progress timeout + RMF replan, livelock).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from datetime import timedelta
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import threading
import time
from typing import Any

from amr_fleet_adapter.resource_manager import (
    RobotResourceView,
    StationResourceManager,
    STATUS_AVAILABLE,
    STATUS_BLOCKED,
    STATUS_CHARGING,
    STATUS_OCCUPIED,
    STATUS_RESERVED,
    STATUS_VACATING,
)
from amr_fleet_adapter.route_planner import build_mission_leg_route
from amr_fleet_adapter.traffic_coordinator import TrafficCoordinator
from amr_interfaces.msg import RobotTelemetry, TrafficState
from amr_interfaces.srv import FleetControl
from amr_task_manager.task_engine import SortingTask, TaskEngine
from nav_msgs.msg import Path as NavPath
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rmf_task_msgs.msg import ApiRequest, ApiResponse, BidNotice, DispatchCommand
from rmf_traffic_msgs.msg import (
    ItineraryClear,
    ItinerarySet,
    NegotiationConclusion,
    NegotiationNotice,
    Participants,
)
from std_msgs.msg import String
import yaml


@dataclass
class RobotMissionState:
    robot_id: str
    default_charger: str
    current_wp: str = ""
    target_wp: str = ""
    active_task_id: str = ""
    assigned_charger: str = ""
    route_preview: list[str] = field(default_factory=list)
    rmf_itinerary_xy: list[list[float]] = field(default_factory=list)
    rmf_itinerary_seq: int = 0
    mission_route_xy: list[list[float]] = field(default_factory=list)
    mission_route_seq: int = 0
    mission_route_source: str = "none"  # rmf_itinerary | rmf_itinerary_plus_graph | graph_preview | none
    mission_route_cache_key: tuple[Any, ...] = field(default_factory=tuple)
    nav2_path_xy: list[list[float]] = field(default_factory=list)
    nav2_path_seq: int = 0
    # Post-delivery / post-charge waiting-bay vacate & real idle diagnostics
    vacating_to_wp: str = ""
    vacating_rmf_task_id: str = ""
    wait_mission_id: str = ""
    waiting_for_free_wait_bay: bool = False
    # Unified charging lifecycle & reservation token tracking (Phase 7.4)
    charge_mission_id: str = ""
    charge_complete_pending_vacate: bool = False
    charge_completed_sim_s: float = 0.0
    vacating_from_charger: str = ""
    charge_nav_failures: int = 0
    charge_failed_chargers: set[str] = field(default_factory=set)
    charge_nav_failed_flag: bool = False
    pending_charge_preempt: tuple[str, str, str, float] | None = None  # (old_wms_tid, charger, token, sent_sim_s)
    idle_since_sim_s: float = 0.0
    idle_reason: str = ""
    idle_reason_detail: str = ""
    last_stalled_sim_s: float = -1e9
    last_unknown_idle_log_sim_s: float = -1e9
    # Open-RMF EasyFullControl runtime handles
    easy_handle: Any = None
    current_activity: Any = None
    nav_exec: Any = None
    nav_dest_name: str = ""
    nav_dest_xyyaw: tuple[float, float, float] | None = None
    nav_cmd_sent_key: str = ""
    nav_cmd_sent_sim_s: float = 0.0
    hold_requested: bool = False
    # Open-RMF perform_action runtime handles
    action_exec: Any = None
    action_category: str = ""
    action_desc: dict[str, Any] = field(default_factory=dict)
    action_started_sim_s: float = 0.0
    action_cmd_sent: bool = False
    # Safety, commission & telemetry state
    decommissioned: bool = False
    commission_accept_dispatched: bool = True
    resume_grace_until_sim_s: float = 0.0
    last_telemetry_sim_s: float = 0.0
    last_telemetry_wall_s: float = 0.0
    telemetry: dict[str, Any] = field(default_factory=dict)


class FleetAdapterNode(Node):
    def __init__(self) -> None:
        super().__init__("amr_fleet_adapter")

        self.declare_parameter("fleet_config", "/workspace/config/fleet/standard_5.yaml")
        self.declare_parameter("layout_config", "/workspace/config/warehouse/warehouse_large_layout.yaml")
        self.declare_parameter("rmf_fleet_config", "/workspace/config/rmf/fleet_config.yaml")
        self.declare_parameter("rmf_nav_graph", "/workspace/config/rmf/warehouse_large_nav_graph.yaml")
        self.declare_parameter("sim_engine", "gazebo")
        self.declare_parameter("warehouse_layout_name", "warehouse_large")
        self.declare_parameter("task_seed", 42)
        self.declare_parameter("auto_tasks", False)
        self.declare_parameter("auto_interval_s", 12.0)
        self.declare_parameter("enable_rmf_easy_control", True)

        fleet_path = Path(str(self.get_parameter("fleet_config").value))
        layout_path = Path(str(self.get_parameter("layout_config").value))
        self.rmf_fleet_cfg_path = Path(str(self.get_parameter("rmf_fleet_config").value))
        self.rmf_nav_graph_path = Path(str(self.get_parameter("rmf_nav_graph").value))
        self.sim_engine: str = str(self.get_parameter("sim_engine").value)
        self.warehouse_layout_name: str = str(self.get_parameter("warehouse_layout_name").value)
        self.use_sim_time: bool = bool(self.get_parameter("use_sim_time").value)

        with fleet_path.open("r", encoding="utf-8") as f:
            self.fleet_cfg = yaml.safe_load(f)

        self.fleet_name: str = str(self.fleet_cfg.get("fleet_name", "warehouse_amr_fleet"))
        self.profile_name: str = str(self.fleet_cfg.get("profile_name", "standard_5"))
        bat_cfg = self.fleet_cfg.get("battery", {})
        self.low_bat_pct: float = float(bat_cfg.get("low_threshold_pct", 25.0))
        self.crit_bat_pct: float = float(bat_cfg.get("critical_threshold_pct", 12.0))
        self.full_bat_pct: float = float(bat_cfg.get("full_threshold_pct", 95.0))

        self._lock = threading.RLock()

        # Warehouse graph, safety/progress monitor, and WMS task engine
        self.traffic = TrafficCoordinator(layout_path)
        stations_by_type: dict[str, list[str]] = {"inbound": [], "sorting": [], "charger": [], "waiting": []}
        station_coords: dict[str, tuple[float, float]] = {}
        for wp_id, wp in self.traffic.waypoints.items():
            if wp.station_type in stations_by_type:
                stations_by_type[wp.station_type].append(wp_id)
                station_coords[wp_id] = (wp.x, wp.y)

        self.inbound_stations = sorted(stations_by_type["inbound"])
        self.sorting_stations = sorted(stations_by_type["sorting"])
        self.charger_stations = sorted(stations_by_type["charger"])
        self.waiting_stations = sorted(stations_by_type["waiting"])
        self.charger_coords = [station_coords[c] for c in self.charger_stations]
        self.resources = StationResourceManager(
            traffic=self.traffic,
            charger_stations=self.charger_stations,
            waiting_stations=self.waiting_stations,
        )

        self.task_engine = TaskEngine(
            inbound_stations=self.inbound_stations,
            sorting_stations=self.sorting_stations,
            station_coords=station_coords,
            seed=int(self.get_parameter("task_seed").value),
            low_battery_pct=self.low_bat_pct,
            critical_battery_pct=self.crit_bat_pct,
        )
        self.task_engine.auto_enabled = bool(self.get_parameter("auto_tasks").value)
        self.task_engine.auto_interval_s = float(self.get_parameter("auto_interval_s").value)

        # Fleet state
        self.fleet_stopped: bool = False
        self.missions: dict[str, RobotMissionState] = {}
        self.agent_pubs: dict[str, Any] = {}
        self.events: list[dict[str, Any]] = []
        self._events_seq: int = 0
        self._last_sent_events_seq: int = -1
        self._snapshot_tick_count: int = 0
        self._metrics_stop = threading.Event()
        self._ros_container_metrics: dict[str, Any] = {
            "cpu_usage_usec": None,
            "ram_bytes": None,
            "wall_ts": time.time(),
            "sample_mono_s": time.monotonic(),
            "sample_seq": 0,
            "pid": os.getpid(),
            "gpu_util_pct": None,
            "gpu_vram_used_mib": None,
            "gpu_vram_total_mib": None,
        }
        self._terminal_entry_lanes: dict[str, list[int]] = {}
        self._closed_terminal_lanes: set[int] = set()
        self._terminal_station_names: set[str] = set()
        self._metrics_thread = threading.Thread(
            target=self._container_metrics_loop, name="ros_container_metrics", daemon=True
        )
        self._metrics_thread.start()
        self._req_to_wms_task: dict[str, str] = {}           # rmf request_id -> wms task_id
        self._rmf_to_wms_task: dict[str, str] = {}           # rmf task_id -> wms task_id
        self._cancel_req_to_wms_task: dict[str, str] = {}    # cancel request_id -> wms task_id
        self._cancel_req_sent_sim_s: dict[str, float] = {}   # wms_task_id -> cancel sent sim_s
        self._rmf_participant_id_to_robot: dict[int, str] = {}  # RMF participant id -> robot_id
        self._active_neg_by_version: dict[int, set[str]] = {}   # conflict_version -> set(robot_id)
        self._last_busy_pickups: set[str] = set()
        self._last_busy_dropoffs: set[str] = set()

        for idx, r in enumerate(self.fleet_cfg["robots"]):
            rid = r["id"]
            sp = r["spawn"]
            near_wp = self.traffic.nearest_waypoint(float(sp["x"]), float(sp["y"]))
            default_chg = str(r.get("charger", self.charger_stations[idx % len(self.charger_stations)]))
            if default_chg not in self.charger_stations:
                default_chg = self.charger_stations[idx % len(self.charger_stations)]
            self.missions[rid] = RobotMissionState(
                robot_id=rid,
                default_charger=default_chg,
                current_wp=near_wp,
                telemetry={
                    "robot_id": rid,
                    "robot_profile": r.get("profile", "diff_drive"),
                    "state": "IDLE",
                    "x": float(sp["x"]),
                    "y": float(sp["y"]),
                    "yaw": float(sp["yaw"]),
                    "linear_vel": 0.0,
                    "angular_vel": 0.0,
                    "battery_pct": float(r.get("initial_battery_pct", 100.0)),
                    "battery_voltage": 25.2,
                    "is_charging": False,
                    "has_payload": False,
                    "payload_id": "",
                    "current_task_id": "",
                    "task_progress": 0.0,
                    "nav_state": "IDLE",
                    "localization_ok": False,
                    "connected": True,
                    "software_stopped": False,
                    "error_message": "",
                    "current_waypoint": near_wp,
                    "destination_station": "",
                    "mission_destination": "",
                    "mission_destination_xy": None,
                    "current_nav_goal_xy": None,
                    "route_waypoints": [],
                    "mission_route": [],
                    "mission_route_seq": 0,
                    "mission_route_source": "none",
                    "rmf_itinerary": [],
                    "rmf_itinerary_seq": 0,
                    "nav2_path": [],
                    "nav2_path_seq": 0,
                    "target_xy": None,
                    "is_vacating": False,
                    "idle_reason": "NO_ELIGIBLE_TASK",
                    "idle_reason_detail": "Initialized at standby bay",
                    "pose_wall_ts": round(time.time(), 4),
                    "distance_traveled_m": 0.0,
                    "waiting_time_s": 0.0,
                },
            )
            self.agent_pubs[rid] = self.create_publisher(String, f"/{rid}/agent_command", 10)
            self.create_subscription(
                NavPath,
                f"/{rid}/plan",
                lambda msg, r_id=rid: self._on_nav2_plan(r_id, msg),
                5,
            )

        # Open-RMF Native Integration & Observability Metrics
        self.rmf_adapter: Any = None
        self.rmf_easy_fleet: Any = None
        self.rmf_adapter_active: bool = False
        self.rmf_participants: list[str] = []
        self.rmf_itinerary_updates: int = 0
        self.rmf_negotiations_triggered: int = 0
        self.rmf_negotiations_concluded: int = 0
        self.rmf_bids_received: int = 0
        self.rmf_tasks_dispatched: int = 0

        # Open-RMF Task API Publisher/Subscriber (TRANSIENT_LOCAL QoS required by rmf_task_dispatcher!)
        rmf_tl_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=50,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.rmf_api_req_pub = self.create_publisher(ApiRequest, "/task_api_requests", rmf_tl_qos)
        self.create_subscription(ApiResponse, "/task_api_responses", self._on_rmf_api_response, rmf_tl_qos)
        self.create_subscription(Participants, "/rmf_traffic/participants", self._on_rmf_participants, rmf_tl_qos)
        self.create_subscription(ItinerarySet, "/rmf_traffic/itinerary_set", self._on_rmf_itinerary, 50)
        self.create_subscription(ItineraryClear, "/rmf_traffic/itinerary_clear", self._on_rmf_itinerary_clear, 50)
        self.create_subscription(NegotiationNotice, "/rmf_traffic/negotiation_notice", self._on_rmf_neg_notice, 50)
        self.create_subscription(NegotiationConclusion, "/rmf_traffic/negotiation_conclusion", self._on_rmf_neg_done, 50)
        self.create_subscription(BidNotice, "/rmf_task/bid_notice", self._on_rmf_bid_notice, 50)
        self.create_subscription(DispatchCommand, "/rmf_task/dispatch_request", self._on_rmf_dispatch_cmd, 50)

        # Initialize REAL Open-RMF EasyFullControl Adapter!
        if bool(self.get_parameter("enable_rmf_easy_control").value):
            self._init_rmf_easy_adapter()

        # Fleet Telemetry, Traffic, Heartbeat, Safety, & WMS Publishers/Subscribers
        self.fleet_json_pub = self.create_publisher(String, "/fleet/state_json", 10)
        self.traffic_pub = self.create_publisher(TrafficState, "/fleet/traffic_state", 10)
        self.heartbeat_pub = self.create_publisher(String, "/fleet/heartbeat", 10)
        self.safety_stop_pub = self.create_publisher(String, "/fleet/safety_stop", 10)
        self.wms_cfg_pub = self.create_publisher(String, "/wms/config", 10)

        self.create_subscription(RobotTelemetry, "/fleet/robot_telemetry", self._on_telemetry, 50)
        self.create_subscription(String, "/wms/orders", self._on_wms_order, 20)
        self.control_srv = self.create_service(FleetControl, "/fleet/control", self._on_control)

        # Periodic timers (ROS clock)
        self.control_timer = self.create_timer(0.25, self._fleet_tick)         # 4 Hz control & RMF sync
        self.snapshot_timer = self.create_timer(0.10, self._snapshot_tick)     # 10 Hz smooth telemetry snapshots
        self.heartbeat_timer = self.create_timer(1.0, self._heartbeat_tick)    # 1 Hz safety heartbeat

        self._log_event(
            "INFO",
            "SYSTEM",
            f"FleetAdapter started ({self.profile_name}, {len(self.missions)} robots, "
            f"engine={self.sim_engine}, layout={self.warehouse_layout_name}, "
            f"rmf_easy_full_control={self.rmf_adapter_active})",
        )

    def _now_sim(self) -> float:
        ns = self.get_clock().now().nanoseconds
        if ns > 0:
            return ns * 1e-9
        return time.monotonic()

    # ==========================================================================
    # Native Open-RMF EasyFullControl Integration
    # ==========================================================================
    def _init_rmf_easy_adapter(self) -> None:
        """Instantiate native Open-RMF Adapter + EasyFullControl and register all robots."""
        try:
            import rmf_adapter as adpt
            import rmf_adapter.easy_full_control as easy

            adpt.init_rclcpp()
            adapter = adpt.Adapter.make("amr_rmf_easy_adapter")
            if adapter is None:
                raise RuntimeError("rmf_adapter.Adapter.make returned None")

            if self.use_sim_time:
                adapter.node.use_sim_time()

            fc = easy.FleetConfiguration.from_config_files(
                str(self.rmf_fleet_cfg_path),
                str(self.rmf_nav_graph_path),
            )
            if fc is None:
                raise RuntimeError(
                    f"FleetConfiguration.from_config_files failed for "
                    f"{self.rmf_fleet_cfg_path} / {self.rmf_nav_graph_path}"
                )

            # Phase 7.6 P0: Keep default_max_merge_waypoint_distance at stock 0.001m (changing it causes
            # ResponsiveWait infinite recursion in rmf_fleet_adapter 2.7.3!), while relaxing only
            # lane merge distance (0.30 -> 0.55m) alongside tightened 0.22m junction arrive_tol.
            # NOTE: Dynamic close_lanes() is intentionally NOT used because rmf_traffic 2.7.3 leaks
            # >20 GB RAM during active planning when 10+ dead-end spurs are dynamically closed.
            # Instead, terminal station spurs use docking speed_limit=0.35 m/s in the static nav graph
            # + tightened 0.22m junction arrival tolerance + [NAV_AUDIT]/[NAV_DETOUR] telemetry.
            try:
                fc.default_max_merge_lane_distance = 0.55
            except Exception:
                pass

            self._terminal_station_names = (
                set(self.inbound_stations) | set(self.sorting_stations) | set(self.charger_stations)
            )
            self._nav_detour_count = 0

            # Register robot configurations for all N YAML-configured robots
            for rid, m in self.missions.items():
                fc.add_known_robot_configuration(rid, easy.RobotConfiguration([m.default_charger]))

            easy_fleet = adapter.add_easy_fleet(fc)
            if easy_fleet is None:
                raise RuntimeError("adapter.add_easy_fleet returned None")

            # Register warehouse sorting performable actions with Open-RMF
            def _accept_action(_desc: Any) -> Any:
                c = adpt.fleet_update_handle.Confirmation()
                c.accept()
                return c

            for act_cat in ("pickup", "dropoff", "charge"):
                easy_fleet.more().add_performable_action(act_cat, _accept_action)

            adapter.start()

            # Wait for adapter.node's internal /clock subscription to switch from wall-clock (~1.8e9 s)
            # to Gazebo sim_time (<1e8 s) BEFORE calling add_robot()! Prevents the -1.8e9 s (57-year)
            # delay error and 20+ GB memory explosion inside rmf_traffic_schedule_primary.
            if self.use_sim_time:
                t_clk0 = time.monotonic()
                while time.monotonic() - t_clk0 < 12.0:
                    try:
                        rmf_now_s = float(adapter.node.now().total_seconds())
                    except Exception:
                        rmf_now_s = 0.0
                    if 0.05 < rmf_now_s < 1e8:
                        break
                    time.sleep(0.1)

            # Register every robot as a real Open-RMF traffic schedule participant
            for rid, m in self.missions.items():
                t = m.telemetry
                ix, iy = float(t["x"]), float(t["y"])
                # Phase 7.6 Hardening: Offset initial RMF registration by 5mm if sitting at
                # exact 0.000m on a holding waypoint to prevent rmf_fleet_adapter 2.7.3
                # ResponsiveWait infinite recursion before first noisy AMCL pose arrives.
                wp_obj = self.traffic.waypoints.get(m.current_wp)
                if wp_obj and math.hypot(ix - wp_obj.x, iy - wp_obj.y) < 0.002:
                    iy += 0.005
                init_state = easy.RobotState(
                    "L1",
                    np.array([ix, iy, float(t["yaw"])], dtype=float),
                    max(0.05, float(t["battery_pct"]) / 100.0),
                )
                rc = fc.get_known_robot_configuration(rid)
                cbs = self._make_rmf_callbacks(rid, easy)
                handle = easy_fleet.add_robot(rid, init_state, rc, cbs)
                if handle is None:
                    raise RuntimeError(f"easy_fleet.add_robot failed for {rid}")
                m.easy_handle = handle

            self.rmf_adapter = adapter
            self.rmf_easy_fleet = easy_fleet
            self.rmf_adapter_active = True
            self.get_logger().info(
                f"Native Open-RMF EasyFullControl active: registered {len(self.missions)} robots "
                f"with rmf_traffic_schedule_primary & rmf_task_dispatcher (use_sim_time={self.use_sim_time})."
            )
        except Exception as exc:
            self.rmf_adapter_active = False
            self.get_logger().error(f"Failed to initialize native Open-RMF EasyFullControl: {exc}")

    def _make_rmf_callbacks(self, rid: str, easy_mod: Any) -> Any:
        def _on_navigate(dest: Any, exec_handle: Any) -> None:
            with self._lock:
                m = self.missions.get(rid)
                if not m:
                    return
                pos = dest.position
                prev_dest = m.nav_dest_name
                new_dest = str(dest.name)
                m.nav_exec = exec_handle
                m.nav_dest_name = new_dest
                m.nav_dest_xyyaw = (float(pos[0]), float(pos[1]), float(pos[2]))
                m.current_activity = exec_handle.identifier
                m.nav_cmd_sent_key = ""
                m.hold_requested = False

                # Phase 7.6 P0 Navigation Audit logging: link robot, mission, goal, and RMF itinerary version.
                # Exclude legitimate active task pickup/dropoff/charger targets and the bay the robot is already departing from.
                mission_ref = m.active_task_id or m.charge_mission_id or m.wait_mission_id or "idle"
                mission_dest = m.target_wp or m.vacating_to_wp or ""
                allowed_terminals: set[str] = {d for d in (mission_dest, m.assigned_charger, m.current_wp) if d}
                atask = self.task_engine.tasks.get(m.active_task_id) if m.active_task_id else None
                if atask:
                    allowed_terminals.update({atask.pickup_station, atask.dropoff_station})
                rx_now = float(m.telemetry.get("x", 0.0))
                ry_now = float(m.telemetry.get("y", 0.0))
                already_inside = math.hypot(float(pos[0]) - rx_now, float(pos[1]) - ry_now) < 0.65
                if (
                    new_dest in self._terminal_station_names
                    and mission_dest
                    and new_dest not in allowed_terminals
                    and not already_inside
                ):
                    self._nav_detour_count += 1
                    self._log_event(
                        "WARN",
                        "NAV_DETOUR",
                        f"[NAV_DETOUR] {rid} mission={mission_ref} target={mission_dest} commanded into "
                        f"non-target terminal station {new_dest} (prev={prev_dest or '-'}, "
                        f"itinerary_seq={m.rmf_itinerary_seq})",
                        robot_id=rid,
                        task_id=m.active_task_id,
                    )
                elif new_dest and new_dest != prev_dest and new_dest in self._terminal_station_names:
                    self._log_event(
                        "INFO",
                        "NAV_AUDIT",
                        f"[NAV_AUDIT] {rid} mission={mission_ref} entering terminal {new_dest} "
                        f"(target={mission_dest or new_dest}, itinerary_seq={m.rmf_itinerary_seq})",
                        robot_id=rid,
                        task_id=m.active_task_id,
                    )

        def _on_stop(activity: Any) -> None:
            with self._lock:
                m = self.missions.get(rid)
                if not m:
                    return
                m.current_activity = activity
                m.nav_exec = None
                m.nav_dest_name = ""
                m.nav_dest_xyyaw = None
                m.nav_cmd_sent_key = ""
                m.hold_requested = True

        def _on_action(category: str, description: Any, exec_handle: Any) -> None:
            with self._lock:
                m = self.missions.get(rid)
                if not m:
                    return
                desc_dict = description if isinstance(description, dict) else {}
                m.action_exec = exec_handle
                m.action_category = str(category)
                m.action_desc = desc_dict
                m.action_started_sim_s = self._now_sim()
                m.action_cmd_sent = False
                m.current_activity = exec_handle.identifier
                m.nav_exec = None
                m.nav_dest_xyyaw = None

        return easy_mod.RobotCallbacks(_on_navigate, _on_stop, _on_action)

    # ==========================================================================
    # Open-RMF Observability Subscriptions
    # ==========================================================================
    def _on_rmf_participants(self, msg: Participants) -> None:
        with self._lock:
            self.rmf_participants = sorted(p.description.name for p in msg.participants)
            for p in msg.participants:
                self._rmf_participant_id_to_robot[int(p.id)] = str(p.description.name)

    def _on_rmf_itinerary(self, msg: ItinerarySet) -> None:
        with self._lock:
            self.rmf_itinerary_updates += 1
            rid = self._rmf_participant_id_to_robot.get(int(msg.participant))
            if not rid or rid not in self.missions:
                return
            pts: list[list[float]] = []
            for route in msg.itinerary:
                for wp in route.trajectory.waypoints:
                    px = round(float(wp.position[0]), 3)
                    py = round(float(wp.position[1]), 3)
                    if not pts or math.hypot(px - pts[-1][0], py - pts[-1][1]) >= 0.08:
                        pts.append([px, py])
            if len(pts) > 120:
                step = max(1, len(pts) // 120)
                pts = pts[::step] + [pts[-1]]
            self.missions[rid].rmf_itinerary_xy = pts
            self.missions[rid].rmf_itinerary_seq += 1
            m_it = self.missions[rid]
            if m_it.nav_exec is not None and m_it.rmf_itinerary_seq > 1:
                in_neg = any(rid in s for s in self._active_neg_by_version.values())
                reason = "rmf_negotiation" if in_neg else "replan_or_progress"
                if in_neg:
                    self._log_event(
                        "INFO",
                        "NAV_AUDIT",
                        f"[RMF_REPLAN] {rid} mission={m_it.active_task_id or m_it.charge_mission_id or 'idle'} "
                        f"target={m_it.target_wp or '-'} nav_goal={m_it.nav_dest_name or '-'} "
                        f"itinerary_seq={m_it.rmf_itinerary_seq} cause={reason}",
                        robot_id=rid,
                        task_id=m_it.active_task_id,
                    )

    def _on_rmf_itinerary_clear(self, msg: ItineraryClear) -> None:
        with self._lock:
            rid = self._rmf_participant_id_to_robot.get(int(msg.participant))
            if rid and rid in self.missions:
                self.missions[rid].rmf_itinerary_xy = []
                self.missions[rid].rmf_itinerary_seq += 1

    def _on_nav2_plan(self, robot_id: str, msg: NavPath) -> None:
        pts: list[list[float]] = []
        for ps in msg.poses:
            px = round(float(ps.pose.position.x), 3)
            py = round(float(ps.pose.position.y), 3)
            if not pts or math.hypot(px - pts[-1][0], py - pts[-1][1]) >= 0.10:
                pts.append([px, py])
        if msg.poses:
            last = msg.poses[-1].pose.position
            lx, ly = round(float(last.x), 3), round(float(last.y), 3)
            if not pts or math.hypot(lx - pts[-1][0], ly - pts[-1][1]) >= 0.04:
                pts.append([lx, ly])
        if len(pts) > 120:
            step = max(1, len(pts) // 120)
            pts = pts[::step] + [pts[-1]]
        with self._lock:
            m = self.missions.get(robot_id)
            if m is not None:
                m.nav2_path_xy = pts
                m.nav2_path_seq += 1

    def _on_rmf_neg_notice(self, msg: NegotiationNotice) -> None:
        with self._lock:
            self.rmf_negotiations_triggered += 1
            rids = {
                self._rmf_participant_id_to_robot.get(int(pid), f"rmf_p{pid}")
                for pid in msg.participants
            }
            self._active_neg_by_version[int(msg.conflict_version)] = rids
            self.traffic._record_conflict(
                f"rmf_p{msg.participants[0] if msg.participants else 0}",
                f"rmf_p{msg.participants[1] if len(msg.participants) > 1 else 0}",
                "RMF_NEGOTIATION",
                f"conflict_v{msg.conflict_version}",
                "Open-RMF traffic schedule negotiating",
            )

    def _on_rmf_neg_done(self, msg: NegotiationConclusion) -> None:
        with self._lock:
            self.rmf_negotiations_concluded += 1
            self._active_neg_by_version.pop(int(msg.conflict_version), None)
            loc = f"conflict_v{msg.conflict_version}"
            self.traffic.active_conflicts = [
                c for c in self.traffic.active_conflicts
                if not (c.conflict_type == "RMF_NEGOTIATION" and c.location == loc)
            ]

    def _on_rmf_bid_notice(self, _msg: BidNotice) -> None:
        with self._lock:
            self.rmf_bids_received += 1

    def _on_rmf_dispatch_cmd(self, _msg: DispatchCommand) -> None:
        with self._lock:
            self.rmf_tasks_dispatched += 1

    def _on_rmf_api_response(self, msg: ApiResponse) -> None:
        try:
            resp = json.loads(msg.json_msg)
        except Exception:
            return
        with self._lock:
            # Handle explicit cancellation acknowledgements from Open-RMF
            cancel_wms_tid = self._cancel_req_to_wms_task.pop(msg.request_id, None)
            if cancel_wms_tid:
                ctask = self.task_engine.tasks.get(cancel_wms_tid)
                # Check if any robot was waiting for this cancel ACK to start a preempted charge mission
                preempt_robot: RobotMissionState | None = None
                for om in self.missions.values():
                    if om.pending_charge_preempt and om.pending_charge_preempt[0] == cancel_wms_tid:
                        preempt_robot = om
                        break
                if resp.get("success"):
                    self._log_event(
                        "INFO",
                        "RMF",
                        f"Open-RMF confirmed cancellation for {cancel_wms_tid}",
                        task_id=cancel_wms_tid,
                    )
                    if preempt_robot is not None:
                        self._complete_charge_preempt(preempt_robot, cancel_confirmed=True)
                    elif ctask and ctask.rmf_cancel_pending and ctask.status == "DISPATCHED":
                        ctask.rmf_cancel_pending = False
                        ctask.status = "PENDING"
                        ctask.started_time = 0.0
                        ctask.rmf_request_id = ""
                        ctask.rmf_task_id = ""
                        ctask.assigned_robot = ""
                else:
                    self._log_event(
                        "WARN",
                        "RMF",
                        f"Open-RMF cancellation response for {cancel_wms_tid}: {resp.get('errors', resp)}",
                        task_id=cancel_wms_tid,
                    )
                    if preempt_robot is not None:
                        self._complete_charge_preempt(preempt_robot, cancel_confirmed=False)
                    elif ctask:
                        ctask.rmf_cancel_pending = False
                return

            wms_tid = self._req_to_wms_task.get(msg.request_id)
            if not wms_tid:
                return
            task = self.task_engine.tasks.get(wms_tid)
            if not task:
                return
            # Late-ACK duplicate prevention: if a stale request_id arrives AFTER this task was already
            # re-dispatched or completed/cancelled, immediately cancel the late RMF booking!
            if resp.get("success") and (
                (task.rmf_request_id and msg.request_id != task.rmf_request_id)
                or task.status in ("COMPLETED", "CANCELLED", "FAILED")
            ):
                late_rmf_tid = str(resp.get("state", {}).get("booking", {}).get("id", ""))
                if late_rmf_tid:
                    creq = ApiRequest()
                    creq.request_id = f"cancel-late-{wms_tid}-{int(time.time() * 1000)}"
                    creq.json_msg = json.dumps({
                        "type": "cancel_task_request",
                        "task_id": late_rmf_tid,
                        "labels": ["late_ack_duplicate_guard"],
                    })
                    self.rmf_api_req_pub.publish(creq)
                    self._log_event(
                        "WARN",
                        "RMF",
                        f"Cancelled late-ACK duplicate RMF booking {late_rmf_tid} for {wms_tid}",
                        task_id=wms_tid,
                    )
                return

            if resp.get("success"):
                state_obj = resp.get("state", {})
                rmf_tid = str(state_obj.get("booking", {}).get("id", ""))
                if rmf_tid:
                    task.rmf_task_id = rmf_tid
                    self._rmf_to_wms_task[rmf_tid] = wms_tid
                assigned_name = str(state_obj.get("assigned_to", {}).get("name", ""))
                if assigned_name and assigned_name in self.missions:
                    task.assigned_robot = assigned_name
                    am = self.missions[assigned_name]
                    if task.status in ("DISPATCHED", "PENDING"):
                        task.status = "ASSIGNED"
                        task.phase = "TO_PICKUP" if task.source != "charging" else "TO_CHARGER"
                        task.started_time = self._now_sim()
                        if not am.active_task_id:
                            if am.vacating_rmf_task_id:
                                self._publish_rmf_cancel_task(am.vacating_rmf_task_id, ["preempt_for_wms_task"])
                            if am.vacating_to_wp:
                                self.resources.release_wait_reservation(
                                    am.vacating_to_wp,
                                    assigned_name,
                                    self._now_sim(),
                                    mission_id=am.wait_mission_id,
                                    robots=self._build_robot_resource_views(),
                                )
                            am.active_task_id = wms_tid
                            am.target_wp = task.pickup_station
                            am.vacating_to_wp = ""
                            am.vacating_rmf_task_id = ""
                            am.wait_mission_id = ""
                            am.waiting_for_free_wait_bay = False
                        self._log_event(
                            "INFO",
                            "TASK",
                            f"Open-RMF awarded {wms_tid} ({rmf_tid}) to {assigned_name}: "
                            f"{task.pickup_station} -> {task.dropoff_station}",
                            robot_id=assigned_name,
                            task_id=wms_tid,
                        )
            else:
                # Re-queue cleanly if RMF rejected dispatch
                if task.status == "DISPATCHED":
                    task.status = "PENDING"
                    task.started_time = 0.0
                    task.rmf_request_id = ""
                    task.rmf_task_id = ""
                self._log_event(
                    "WARN",
                    "RMF",
                    f"RMF dispatcher rejected {wms_tid}: {resp.get('errors', resp)}",
                    task_id=wms_tid,
                )

    # ==========================================================================
    # Core Event & Telemetry Helpers
    # ==========================================================================
    def _container_metrics_loop(self) -> None:
        """
        Decoupled 1 Hz cgroup v2 + 0.5 Hz NVIDIA GPU sampler running on a background thread.
        Phase 7.6 P0: Captures `sample_mono_s = time.monotonic()` at the exact instant cgroup
        `cpu.stat` is read (BEFORE running `nvidia-smi`), exports monotonic `sample_seq` + `pid`,
        and compensates sleep duration so backend computes exact ROS CPU% with zero beat spikes.
        """
        has_nvidia_smi = shutil.which("nvidia-smi") is not None
        my_pid = os.getpid()
        tick = 0
        sample_seq = 0
        gpu_util: float | None = None
        vram_used: float | None = None
        vram_total: float | None = None
        while not self._metrics_stop.is_set():
            loop_start = time.monotonic()
            cpu_usec: int | None = None
            ram_bytes: int | None = None
            try:
                with open("/sys/fs/cgroup/cpu.stat", "r", encoding="utf-8") as f:
                    for ln in f:
                        if ln.startswith("usage_usec "):
                            cpu_usec = int(ln.split()[1])
                            break
            except Exception:
                cpu_usec = None
            sample_mono_s = time.monotonic()
            sample_wall_ts = time.time()
            try:
                with open("/sys/fs/cgroup/memory.current", "r", encoding="utf-8") as f:
                    ram_bytes = int(f.read().strip())
            except Exception:
                ram_bytes = None

            if has_nvidia_smi and (tick % 2 == 0):
                try:
                    out = subprocess.check_output(
                        [
                            "nvidia-smi",
                            "--query-gpu=utilization.gpu,memory.used,memory.total",
                            "--format=csv,noheader,nounits",
                        ],
                        text=True,
                        timeout=2.0,
                    ).strip()
                    parts = [p.strip() for p in out.splitlines()[0].split(",")]
                    if len(parts) >= 3:
                        gpu_util = float(parts[0])
                        vram_used = float(parts[1])
                        vram_total = float(parts[2])
                except Exception:
                    gpu_util, vram_used, vram_total = None, None, None

            sample_seq += 1
            self._ros_container_metrics = {
                "cpu_usage_usec": cpu_usec,
                "ram_bytes": ram_bytes,
                "wall_ts": round(sample_wall_ts, 3),
                "sample_mono_s": round(sample_mono_s, 6),
                "sample_seq": sample_seq,
                "pid": my_pid,
                "gpu_util_pct": gpu_util,
                "gpu_vram_used_mib": vram_used,
                "gpu_vram_total_mib": vram_total,
            }
            tick += 1
            elapsed = time.monotonic() - loop_start
            self._metrics_stop.wait(max(0.15, 1.0 - elapsed))

    def _sync_terminal_station_lanes(self) -> None:
        """
        Native Open-RMF terminal-station entry lane gating (Phase 7.6 P0).
        Keeps ENTRY lanes (`junction -> INBOUND/SORTING/CHARGER`) OPEN for any station with
        pending/dispatched/active task demand, charger reservation, or active robot goal;
        closes ENTRY lanes for idle unassigned terminal stations so RMF traffic negotiation
        never ducks a robot into an unrelated sorting/inbound/charger bay as a passing pocket.
        EXIT lanes (`station -> junction`) are NEVER closed so docked robots can always leave.
        """
        if not self.rmf_adapter_active or self.rmf_easy_fleet is None or not self._terminal_entry_lanes:
            return

        active_stations: set[str] = set()
        for t in self.task_engine.tasks.values():
            if t.status not in ("COMPLETED", "CANCELLED", "FAILED"):
                if t.pickup_station:
                    active_stations.add(t.pickup_station)
                if t.dropoff_station:
                    active_stations.add(t.dropoff_station)
        for cid, rec in self.resources.chargers.items():
            if rec.reserved_by or rec.occupied_by or rec.status in ("RESERVED", "CHARGING"):
                active_stations.add(cid)
        for m in self.missions.values():
            if m.target_wp in self._terminal_station_names:
                active_stations.add(m.target_wp)
            if m.nav_dest_name in self._terminal_station_names:
                active_stations.add(m.nav_dest_name)
            if m.current_wp in self._terminal_station_names:
                active_stations.add(m.current_wp)
            if m.assigned_charger:
                active_stations.add(m.assigned_charger)

        desired_closed: set[int] = set()
        for st_name, lane_ids in self._terminal_entry_lanes.items():
            if st_name not in active_stations:
                desired_closed.update(lane_ids)

        to_open = sorted(self._closed_terminal_lanes - desired_closed)
        to_close = sorted(desired_closed - self._closed_terminal_lanes)
        if not to_open and not to_close:
            return
        try:
            more = self.rmf_easy_fleet.more()
            if to_open:
                more.open_lanes(to_open)
            if to_close:
                more.close_lanes(to_close)
            self._closed_terminal_lanes = desired_closed
        except Exception as exc:
            self.get_logger().debug(f"Terminal lane gating skipped: {exc}")

    def _refresh_mission_route(self, m: RobotMissionState) -> None:
        """
        Build & cache the full remaining mission-leg route to `m.target_wp` (Phase 7.5 P0).
        Only recomputes when current_wp, mission destination, RMF itinerary version, or blocked zones change.
        """
        dest_wp = m.target_wp
        if not dest_wp or dest_wp not in self.traffic.waypoints:
            if m.mission_route_xy:
                m.mission_route_xy = []
                m.mission_route_source = "none"
                m.mission_route_seq += 1
                m.route_preview = []
                m.mission_route_cache_key = ()
            return

        blocked_key = tuple(sorted(self.traffic.blocked_zones.keys()))
        cache_key = (m.current_wp, dest_wp, m.rmf_itinerary_seq, blocked_key)
        if cache_key == m.mission_route_cache_key and m.mission_route_xy:
            return

        rx = float(m.telemetry.get("x", 0.0))
        ry = float(m.telemetry.get("y", 0.0))
        pts, src, wps = build_mission_leg_route(
            self.traffic,
            (rx, ry),
            m.current_wp,
            dest_wp,
            m.rmf_itinerary_xy,
        )
        m.mission_route_cache_key = cache_key
        m.mission_route_source = src
        if wps:
            m.route_preview = wps
        elif m.current_wp in self.traffic.waypoints:
            m.route_preview = [m.current_wp, dest_wp]
        if pts != m.mission_route_xy:
            m.mission_route_xy = pts
            m.mission_route_seq += 1

    def _log_event(
        self, level: str, category: str, message: str, robot_id: str = "", task_id: str = ""
    ) -> None:
        ev = {
            "timestamp": round(time.time(), 3),
            "level": level,
            "category": category,
            "message": message,
            "robot_id": robot_id,
            "task_id": task_id,
        }
        self.events.append(ev)
        self._events_seq += 1
        if len(self.events) > 300:
            self.events = self.events[-300:]
        self.get_logger().info(f"[{category}] {message}")

    def _send_agent_cmd(self, robot_id: str, payload: dict[str, Any]) -> None:
        pub = self.agent_pubs.get(robot_id)
        if pub is None:
            return
        msg = String()
        msg.data = json.dumps(payload)
        pub.publish(msg)

    def _on_telemetry(self, msg: RobotTelemetry) -> None:
        with self._lock:
            m = self.missions.get(msg.robot_id)
            if not m:
                return
            now_wall = time.time()
            m.last_telemetry_sim_s = self._now_sim()
            m.last_telemetry_wall_s = now_wall
            near_wp = self.traffic.nearest_waypoint(float(msg.x), float(msg.y))
            m.current_wp = near_wp
            # Clear stale Nav2 path when robot is stationary/idle/charging
            if msg.state in ("IDLE", "CHARGING", "PICKING_UP", "DROPPING_OFF", "SAFE_STOP", "FAULT"):
                if m.nav2_path_xy:
                    m.nav2_path_xy = []
                    m.nav2_path_seq += 1
            current_nav_goal_xy = None
            if m.nav_dest_xyyaw is not None:
                current_nav_goal_xy = [round(m.nav_dest_xyyaw[0], 3), round(m.nav_dest_xyyaw[1], 3)]
            mission_dest_xy = None
            if m.target_wp and m.target_wp in self.traffic.waypoints:
                twp = self.traffic.waypoints[m.target_wp]
                mission_dest_xy = [round(twp.x, 3), round(twp.y, 3)]
            target_xy = mission_dest_xy or current_nav_goal_xy
            m.telemetry = {
                "robot_id": msg.robot_id,
                "robot_profile": msg.robot_profile,
                "state": msg.state,
                "x": round(msg.x, 3),
                "y": round(msg.y, 3),
                "yaw": round(msg.yaw, 3),
                "linear_vel": round(msg.linear_vel, 3),
                "angular_vel": round(msg.angular_vel, 3),
                "battery_pct": round(msg.battery_pct, 2),
                "battery_voltage": round(msg.battery_voltage, 2),
                "is_charging": msg.is_charging,
                "has_payload": msg.has_payload,
                "payload_id": msg.payload_id,
                "current_task_id": m.active_task_id or msg.current_task_id,
                "task_progress": round(msg.task_progress, 3),
                "nav_state": msg.nav_state,
                "localization_ok": msg.localization_ok,
                "connected": msg.connected,
                "software_stopped": msg.software_stopped,
                "error_message": msg.error_message,
                "current_waypoint": near_wp,
                "destination_station": m.target_wp or msg.destination_station,
                "mission_destination": m.target_wp,
                "mission_destination_xy": mission_dest_xy,
                "current_nav_goal_xy": current_nav_goal_xy,
                "route_waypoints": list(m.route_preview),
                "mission_route": list(m.mission_route_xy),
                "mission_route_seq": m.mission_route_seq,
                "mission_route_source": m.mission_route_source,
                "rmf_itinerary": list(m.rmf_itinerary_xy),
                "rmf_itinerary_seq": m.rmf_itinerary_seq,
                "nav2_path": list(m.nav2_path_xy),
                "nav2_path_seq": m.nav2_path_seq,
                "target_xy": target_xy,
                "is_vacating": bool(m.vacating_to_wp),
                "idle_reason": m.idle_reason,
                "idle_reason_detail": m.idle_reason_detail,
                "pose_wall_ts": round(now_wall, 4),
                "distance_traveled_m": round(msg.distance_traveled_m, 2),
                "waiting_time_s": round(msg.waiting_time_s, 2),
            }

    def _on_wms_order(self, msg: String) -> None:
        try:
            order = json.loads(msg.data)
            with self._lock:
                task = self.task_engine.create_task(
                    pickup_station=order.get("pickup_station"),
                    dropoff_station=order.get("dropoff_station"),
                    priority=int(order.get("priority", 2)),
                    parcel_id=order.get("parcel_id"),
                    source=str(order.get("source", "auto")),
                    now_s=self._now_sim(),
                )
            self._log_event(
                "INFO",
                "TASK",
                f"WMS created {task.task_id} ({task.parcel_id}): "
                f"{task.pickup_station} -> {task.dropoff_station} (P{task.priority})",
                task_id=task.task_id,
            )
        except Exception as exc:
            self._log_event("ERROR", "TASK", f"Invalid WMS order: {exc}")

    # ==========================================================================
    # Unified Charger & Waiting Bay Resource Management (Phase 7.4)
    # ==========================================================================
    def _build_robot_resource_views(self) -> dict[str, RobotResourceView]:
        views: dict[str, RobotResourceView] = {}
        for rid, m in self.missions.items():
            t = m.telemetry
            active_task = self.task_engine.tasks.get(m.active_task_id) if m.active_task_id else None
            views[rid] = RobotResourceView(
                robot_id=rid,
                x=float(t.get("x", 0.0)),
                y=float(t.get("y", 0.0)),
                yaw=float(t.get("yaw", 0.0)),
                battery_pct=float(t.get("battery_pct", 100.0)),
                is_charging=bool(t.get("is_charging", False)),
                state=str(t.get("state", "IDLE")),
                connected=bool(t.get("connected", True)),
                software_stopped=bool(t.get("software_stopped", False)),
                decommissioned=m.decommissioned,
                has_payload=bool(t.get("has_payload", False)),
                active_task_id=m.active_task_id,
                active_task_is_charging=bool(active_task and active_task.source == "charging"),
                assigned_charger=m.assigned_charger,
                charge_mission_id=m.charge_mission_id,
                charge_complete_pending_vacate=m.charge_complete_pending_vacate,
                vacating_from_charger=m.vacating_from_charger,
                vacating_to_wp=m.vacating_to_wp,
                wait_mission_id=m.wait_mission_id,
                target_wp=m.target_wp,
                nav_dest_name=m.nav_dest_name,
                current_wp=m.current_wp,
            )
        return views

    def _reconcile_resources(self) -> dict[str, RobotResourceView]:
        now_sim = self._now_sim()
        views = self._build_robot_resource_views()
        transitions = self.resources.reconcile(views, now_sim)
        for st_id, ev_type, msg in transitions:
            lvl = "WARN" if ev_type == "BLOCKED" else "INFO"
            cat = "CHARGING" if st_id in self.resources.chargers else "TRAFFIC"
            self._log_event(lvl, cat, msg)
        # Clear post-charge vacate marker once robot footprint physically exited its charger bay
        for rid, m in self.missions.items():
            if m.vacating_from_charger:
                phys_chg = self.resources.get_physically_occupied_charger(rid)
                if phys_chg != m.vacating_from_charger:
                    m.vacating_from_charger = ""
                    m.charge_complete_pending_vacate = False
        return views

    def _allocate_free_charger(
        self,
        robot_id: str,
        avoid_chargers: set[str] | None = None,
    ) -> tuple[str | None, str]:
        m = self.missions.get(robot_id)
        if not m:
            return None, ""
        now_sim = self._now_sim()
        views = self._reconcile_resources()
        return self.resources.allocate_charger(
            robot_id=robot_id,
            start_wp=m.current_wp,
            robots=views,
            now_sim=now_sim,
            preferred_charger=m.default_charger,
            avoid_chargers=avoid_chargers,
        )

    def _release_charger_reservation(
        self, robot_id: str, charger_id: str = "", mission_id: str = ""
    ) -> None:
        now_sim = self._now_sim()
        views = self._build_robot_resource_views()
        if charger_id:
            self.resources.release_charger_reservation(
                charger_id, robot_id, now_sim, mission_id=mission_id, robots=views
            )
            return
        for cid, res in self.resources.chargers.items():
            if res.reserved_by == robot_id:
                self.resources.release_charger_reservation(
                    cid, robot_id, now_sim, mission_id=mission_id, robots=views
                )

    def _publish_rmf_cancel_task(
        self, rmf_task_id: str, labels: list[str], wms_task_id: str = ""
    ) -> str:
        """
        Safely cancel any Open-RMF task (dispatched or direct) via `/task_api_requests`.
        Avoids C++ pybind11 `RobotUpdateHandle.kill_task/cancel_task` callback segfaults
        observed in `rmf_fleet_adapter_python 2.7.3` when cancelling active `EasyFullControl` actions.
        """
        if not rmf_task_id:
            return ""
        creq_id = f"cancel-{wms_task_id or rmf_task_id}-{int(time.time() * 1000)}"
        if wms_task_id:
            self._cancel_req_to_wms_task[creq_id] = wms_task_id
        creq = ApiRequest()
        creq.request_id = creq_id
        creq.json_msg = json.dumps({
            "type": "cancel_task_request",
            "task_id": rmf_task_id,
            "labels": list(labels),
        })
        self.rmf_api_req_pub.publish(creq)
        return creq_id

    def _set_robot_commission_full(
        self, m: RobotMissionState, accept_dispatched: bool, accept_direct: bool
    ) -> None:
        """Stable Open-RMF Commission update (replaces unstable_decommission/unstable_declare_holding)."""
        if not self.rmf_adapter_active or m.easy_handle is None:
            return
        try:
            more = m.easy_handle.more()
            comm = more.commission()
            comm.accept_dispatched_tasks = accept_dispatched
            comm.accept_direct_tasks = accept_direct
            comm.perform_idle_behavior = accept_direct
            more.set_commission(comm)
            m.commission_accept_dispatched = accept_dispatched
            if not accept_dispatched:
                try:
                    more.reassign_dispatched_tasks()
                except Exception:
                    pass
        except Exception as exc:
            self.get_logger().warning(f"Failed to update RMF commission for {m.robot_id}: {exc}")

    def _set_robot_dispatch_commission(self, m: RobotMissionState, accept_dispatched: bool) -> None:
        """Use native Open-RMF RobotUpdateHandle Commission to include/exclude robot from task bidding."""
        if not self.rmf_adapter_active or m.easy_handle is None:
            return
        if m.commission_accept_dispatched == accept_dispatched:
            return
        try:
            more = m.easy_handle.more()
            comm = more.commission()
            comm.accept_dispatched_tasks = accept_dispatched
            comm.accept_direct_tasks = True
            more.set_commission(comm)
            m.commission_accept_dispatched = accept_dispatched
            if not accept_dispatched:
                # Re-bid any dispatched task already queued behind this robot (e.g. while charging)
                try:
                    more.reassign_dispatched_tasks()
                except Exception:
                    pass
            self._log_event(
                "INFO",
                "RMF",
                f"Updated Open-RMF commission for {m.robot_id}: accept_dispatched_tasks={accept_dispatched}",
                robot_id=m.robot_id,
            )
        except Exception as exc:
            self.get_logger().warning(f"Failed to set RMF commission for {m.robot_id}: {exc}")

    def _submit_direct_go_to_place(
        self,
        m: RobotMissionState,
        target_wp: str,
        category_tag: str = "park_waiting_bay",
        is_vacate: bool = False,
        wait_mission_id: str = "",
    ) -> bool:
        """
        Submit a valid Open-RMF `compose` direct task containing a single `go_to_place` activity.
        Note: Open-RMF Jazzy EasyFullControl requires `category: "compose"` (raw top-level
        `category: "go_to_place"` is rejected with code 4 Unsupported type!).
        """
        if not self.rmf_adapter_active or m.easy_handle is None:
            return False
        req_id = f"{category_tag}-{m.robot_id}-{int(time.time() * 1000)}"
        req_json = {
            "category": "compose",
            "description": {
                "category": category_tag,
                "phases": [
                    {"activity": {"category": "go_to_place", "description": target_wp}},
                ],
            },
            "unix_millis_earliest_start_time": 0,
        }

        def _on_direct_resp(resp: Any) -> None:
            with self._lock:
                ok = isinstance(resp, dict) and bool(resp.get("success"))
                if ok:
                    rmf_tid = str(resp.get("state", {}).get("booking", {}).get("id", ""))
                    if is_vacate and (not wait_mission_id or m.wait_mission_id == wait_mission_id):
                        m.vacating_rmf_task_id = rmf_tid
                    self._log_event(
                        "INFO",
                        "RMF",
                        f"Open-RMF accepted direct {category_tag} for {m.robot_id} -> {target_wp} ({rmf_tid})",
                        robot_id=m.robot_id,
                    )
                else:
                    if is_vacate and (not wait_mission_id or m.wait_mission_id == wait_mission_id):
                        self.resources.release_wait_reservation(
                            target_wp,
                            m.robot_id,
                            self._now_sim(),
                            mission_id=wait_mission_id,
                            robots=self._build_robot_resource_views(),
                        )
                        m.vacating_to_wp = ""
                        m.vacating_rmf_task_id = ""
                        m.wait_mission_id = ""
                        if not m.active_task_id:
                            m.target_wp = ""
                    self._log_event(
                        "WARN",
                        "RMF",
                        f"Open-RMF rejected direct {category_tag} for {m.robot_id} -> {target_wp}: {resp}",
                        robot_id=m.robot_id,
                    )

        try:
            m.easy_handle.more().submit_direct_request(req_json, req_id, _on_direct_resp)
            m.target_wp = target_wp
            if is_vacate:
                m.vacating_to_wp = target_wp
                m.wait_mission_id = wait_mission_id
                m.waiting_for_free_wait_bay = False
            return True
        except Exception as exc:
            if is_vacate and target_wp in self.resources.waiting_bays:
                self.resources.release_wait_reservation(
                    target_wp,
                    m.robot_id,
                    self._now_sim(),
                    mission_id=wait_mission_id,
                    robots=self._build_robot_resource_views(),
                )
            self.get_logger().warning(f"Failed direct {category_tag} for {m.robot_id} -> {target_wp}: {exc}")
            return False

    def _dispatch_direct_rmf_charge(
        self, m: RobotMissionState, charger: str, ctask: SortingTask, mission_token: str
    ) -> bool:
        if not self.rmf_adapter_active or m.easy_handle is None:
            return False
        # Cancel any pending waiting-bay vacate before heading to charger
        if m.vacating_rmf_task_id:
            self._publish_rmf_cancel_task(m.vacating_rmf_task_id, ["preempt_for_charge"])
        if m.vacating_to_wp:
            self.resources.release_wait_reservation(
                m.vacating_to_wp,
                m.robot_id,
                self._now_sim(),
                mission_id=m.wait_mission_id,
                robots=self._build_robot_resource_views(),
            )
            m.vacating_to_wp = ""
            m.vacating_rmf_task_id = ""
            m.wait_mission_id = ""

        # Exclude charging robot from Open-RMF sorting task bids until charged!
        self._set_robot_dispatch_commission(m, False)
        self.resources.dequeue_for_charging(m.robot_id)

        bat = float(m.telemetry.get("battery_pct", 25.0))
        est_charge_ms = max(45000, int(max(10.0, self.full_bat_pct - bat) * 2000))
        req_id = f"chg-{ctask.task_id}-{int(time.time()*1000)}"
        ctask.rmf_request_id = req_id
        self._req_to_wms_task[req_id] = ctask.task_id
        req_json = {
            "category": "compose",
            "description": {
                "category": "warehouse_charging",
                "phases": [
                    {"activity": {"category": "go_to_place", "description": charger}},
                    {
                        "activity": {
                            "category": "perform_action",
                            "description": {
                                "unix_millis_action_duration_estimate": est_charge_ms,
                                "category": "charge",
                                "description": {
                                    "wms_task_id": ctask.task_id,
                                    "charger": charger,
                                    "robot_id": m.robot_id,
                                    "mission_token": mission_token,
                                },
                            },
                        }
                    },
                ],
            },
            "unix_millis_earliest_start_time": 0,
        }

        def _on_direct_resp(resp: Any) -> None:
            with self._lock:
                # Stale callback protection: ignore if robot has moved on to a newer charge mission!
                if m.charge_mission_id != mission_token:
                    if isinstance(resp, dict) and resp.get("success"):
                        late_tid = str(resp.get("state", {}).get("booking", {}).get("id", ""))
                        if late_tid:
                            self._publish_rmf_cancel_task(late_tid, ["stale_charge_callback"])
                    return
                if isinstance(resp, dict) and resp.get("success"):
                    rmf_tid = str(resp.get("state", {}).get("booking", {}).get("id", ""))
                    if rmf_tid:
                        ctask.rmf_task_id = rmf_tid
                        self._rmf_to_wms_task[rmf_tid] = ctask.task_id
                else:
                    # Clean up phantom charging task on direct request rejection
                    ctask.status = "FAILED"
                    ctask.error_message = f"RMF rejected direct charge: {resp}"
                    if m.active_task_id == ctask.task_id:
                        m.active_task_id = ""
                        m.assigned_charger = ""
                        m.charge_mission_id = ""
                        m.target_wp = ""
                    self._release_charger_reservation(m.robot_id, charger_id=charger, mission_id=mission_token)
                    self._log_event(
                        "WARN",
                        "CHARGING",
                        f"Open-RMF rejected direct charge for {m.robot_id} -> {charger}: {resp}",
                        robot_id=m.robot_id,
                        task_id=ctask.task_id,
                    )

        m.easy_handle.more().submit_direct_request(req_json, req_id, _on_direct_resp)
        m.active_task_id = ctask.task_id
        m.assigned_charger = charger
        m.charge_mission_id = mission_token
        m.target_wp = charger
        m.charge_complete_pending_vacate = False
        m.charge_nav_failed_flag = False
        m.waiting_for_free_wait_bay = False
        return True

    def _complete_charge_preempt(self, m: RobotMissionState, cancel_confirmed: bool) -> None:
        """Finish preempting an old pre-pickup task for charging once RMF cancel ACK arrives (or verified inactive)."""
        if m.pending_charge_preempt is None:
            return
        old_tid, charger, mission_token, _sent_s = m.pending_charge_preempt
        m.pending_charge_preempt = None
        old_task = self.task_engine.tasks.get(old_tid)
        now_sim = self._now_sim()

        if not cancel_confirmed:
            # Verify whether RMF already dropped old_task before deciding
            still_running = False
            if old_task and old_task.rmf_task_id and m.easy_handle is not None:
                try:
                    still_running = str(m.easy_handle.more().current_task_id()) == old_task.rmf_task_id
                except Exception:
                    still_running = False
            if still_running or m.telemetry.get("has_payload"):
                if old_task:
                    old_task.rmf_cancel_pending = False
                self._release_charger_reservation(m.robot_id, charger_id=charger, mission_id=mission_token)
                self._log_event(
                    "WARN",
                    "CHARGING",
                    f"Aborted charge preemption for {m.robot_id}: {old_tid} could not be safely cancelled",
                    robot_id=m.robot_id,
                    task_id=old_tid,
                )
                return

        if old_task:
            old_task.rmf_cancel_pending = False
            if old_task.status not in ("COMPLETED", "CANCELLED", "FAILED"):
                self.task_engine.reassign_task(old_tid, reason=f"{m.robot_id} redirected to charger")
        if m.active_task_id == old_tid:
            m.active_task_id = ""
            m.target_wp = ""

        ctask = self.task_engine.create_charging_task(m.robot_id, charger, now_s=now_sim)
        if self._dispatch_direct_rmf_charge(m, charger, ctask, mission_token):
            self._log_event(
                "INFO",
                "CHARGING",
                f"Preempted {old_tid} -> dispatched {ctask.task_id} for {m.robot_id} to {charger}",
                robot_id=m.robot_id,
                task_id=ctask.task_id,
            )
        else:
            ctask.status = "FAILED"
            self._release_charger_reservation(m.robot_id, charger_id=charger, mission_id=mission_token)

    def _finish_charging_cycle(
        self, m: RobotMissionState, charger_id: str, atask: SortingTask | None, now_sim: float
    ) -> None:
        """
        Unified post-charge completion (used by both direct `charge` action AND native RMF fallback):
        - Stops charging cleanly.
        - Transitions charger to `VACATING` (NEVER marks `AVAILABLE` while robot footprint is still docked!).
        - Re-enables Open-RMF commission so a waiting task can immediately pull the robot out,
          otherwise `_maybe_vacate_idle_robots` moves it to an AVAILABLE waiting bay.
        """
        rid = m.robot_id
        bat = float(m.telemetry.get("battery_pct", 100.0))
        if atask and atask.source == "charging":
            atask.status = "COMPLETED"
            atask.progress = 1.0
            atask.completed_time = now_sim

        actual_charger = charger_id or m.assigned_charger or self.resources.get_physically_occupied_charger(rid) or m.current_wp
        if actual_charger in self.resources.chargers:
            self.resources.mark_charger_vacating(actual_charger, rid, now_sim)

        m.active_task_id = ""
        m.assigned_charger = ""
        m.charge_mission_id = ""
        m.target_wp = ""
        m.route_preview = []
        m.rmf_itinerary_xy = []
        m.rmf_itinerary_seq += 1
        m.nav2_path_xy = []
        m.nav2_path_seq += 1
        m.charge_complete_pending_vacate = True
        m.vacating_from_charger = actual_charger if actual_charger in self.resources.chargers else ""
        m.charge_completed_sim_s = now_sim
        m.idle_since_sim_s = now_sim
        m.charge_nav_failures = 0
        m.charge_failed_chargers.clear()
        m.charge_nav_failed_flag = False
        self.resources.dequeue_for_charging(rid)
        self._send_agent_cmd(rid, {"action": "idle"})
        self._set_robot_dispatch_commission(m, True)
        self._log_event(
            "INFO",
            "CHARGING",
            f"{rid} finished charging ({bat:.1f}%) at {actual_charger} -> charger marked VACATING until footprint clears.",
            robot_id=rid,
            task_id=atask.task_id if atask else "",
        )

    def _check_battery_and_charging(
        self, precomputed_views: dict[str, RobotResourceView] | None = None
    ) -> dict[str, RobotResourceView]:
        now_sim = self._now_sim()
        views = precomputed_views if precomputed_views is not None else self._reconcile_resources()

        # Check pending preempt-for-charge cancel ACK timeouts (3.5s safe verified-inactive check)
        for rid, m in self.missions.items():
            if m.pending_charge_preempt is not None:
                old_tid, _chg, _tok, sent_s = m.pending_charge_preempt
                if (now_sim - sent_s) > 3.5:
                    old_task = self.task_engine.tasks.get(old_tid)
                    still_running = False
                    if old_task and old_task.rmf_task_id and m.easy_handle is not None:
                        try:
                            still_running = str(m.easy_handle.more().current_task_id()) == old_task.rmf_task_id
                        except Exception:
                            still_running = False
                    if not still_running:
                        self._complete_charge_preempt(m, cancel_confirmed=True)
                    elif (now_sim - sent_s) > 15.0:
                        self._complete_charge_preempt(m, cancel_confirmed=False)

        for rid, m in self.missions.items():
            t = m.telemetry
            if t.get("software_stopped") or not t.get("connected", True) or t.get("state") == "FAULT":
                self._set_robot_dispatch_commission(m, False)
                continue
            bat = float(t.get("battery_pct", 100.0))
            active_task = self.task_engine.tasks.get(m.active_task_id) if m.active_task_id else None
            is_charge_task = bool(active_task and active_task.source == "charging")

            # Support native RMF ChargeBattery retreat OR direct charging completion when docked at any charger
            if t.get("is_charging") and bat >= self.full_bat_pct and m.action_exec is None:
                self._finish_charging_cycle(m, m.assigned_charger or m.current_wp, active_task, now_sim)
                continue

            # Synchronize Open-RMF dispatch commission with battery, charging & charging queue eligibility
            queued_low_bat = rid in self.resources.charging_queue and bat < self.low_bat_pct
            if t.get("is_charging") or is_charge_task or bat < self.low_bat_pct or queued_low_bat or m.pending_charge_preempt is not None:
                self._set_robot_dispatch_commission(m, False)
            elif not m.decommissioned:
                self._set_robot_dispatch_commission(m, True)

            # If RMF natively docked a low-battery robot at a charger waypoint, validate ownership via Resource Manager!
            if (
                not t.get("is_charging")
                and bat < self.full_bat_pct
                and m.nav_exec is None
                and m.action_exec is None
                and m.current_wp in self.charger_stations
                and bat <= self.low_bat_pct + 2.0
                and not m.charge_complete_pending_vacate
            ):
                cwp = self.traffic.waypoints[m.current_wp]
                if math.hypot(float(t["x"]) - cwp.x, float(t["y"]) - cwp.y) < 0.45:
                    claimed, token = self.resources.claim_native_charger(m.current_wp, rid, now_sim)
                    if claimed:
                        m.assigned_charger = m.current_wp
                        m.charge_mission_id = token
                        self.resources.dequeue_for_charging(rid)
                        self._set_robot_dispatch_commission(m, False)
                        self._send_agent_cmd(rid, {"action": "start_charging", "task_id": m.active_task_id})
                        self._log_event(
                            "INFO",
                            "CHARGING",
                            f"{rid} docked at {m.current_wp} (RMF native retreat, verified free) and started charging.",
                            robot_id=rid,
                        )
                    else:
                        # NEVER overwrite another robot's charger reservation! Enqueue for a free charger.
                        self.resources.enqueue_for_charging(rid, bat, now_sim, is_manual=False)
                        self._log_event(
                            "WARN",
                            "CHARGING",
                            f"{rid} native retreat at {m.current_wp} denied (owned by another robot) -> queued for free charger.",
                            robot_id=rid,
                        )
                    continue

            # Enqueue idle low-battery robots into unified priority charging queue
            if (
                bat <= self.low_bat_pct
                and not m.active_task_id
                and not t.get("is_charging")
                and not t.get("has_payload")
                and m.action_exec is None
                and m.pending_charge_preempt is None
                and not m.charge_nav_failed_flag
            ):
                self._set_robot_dispatch_commission(m, False)
                self.resources.enqueue_for_charging(rid, bat, now_sim, is_manual=False)

        # Drain prioritized charging queue into genuinely AVAILABLE chargers (atomic!)
        if self.fleet_stopped or not self.rmf_adapter_active:
            return views
        for entry in self.resources.sorted_charging_queue(now_sim):
            rid = entry.robot_id
            m = self.missions.get(rid)
            if not m:
                self.resources.dequeue_for_charging(rid)
                continue
            t = m.telemetry
            if (
                t.get("software_stopped")
                or not t.get("connected", True)
                or t.get("state") == "FAULT"
                or t.get("has_payload")
                or t.get("is_charging")
                or m.active_task_id
                or m.action_exec is not None
                or m.pending_charge_preempt is not None
            ):
                continue

            charger, token = self.resources.allocate_charger(
                robot_id=rid,
                start_wp=m.current_wp,
                robots=views,
                now_sim=now_sim,
                preferred_charger=m.default_charger,
                avoid_chargers=m.charge_failed_chargers,
            )
            if not charger:
                # No charger available: if queued robot is blocking an inbound/sorting bay, move it to an AVAILABLE WAIT bay!
                if (
                    not m.vacating_to_wp
                    and m.nav_exec is None
                    and (m.current_wp in self.sorting_stations or m.current_wp in self.inbound_stations)
                ):
                    wait_wp, wait_tok = self.resources.allocate_wait_bay(rid, m.current_wp, views, now_sim)
                    if wait_wp:
                        self._submit_direct_go_to_place(
                            m, wait_wp, category_tag="wait_for_charger", is_vacate=True, wait_mission_id=wait_tok
                        )
                continue

            ctask = self.task_engine.create_charging_task(rid, charger, now_s=now_sim)
            if self._dispatch_direct_rmf_charge(m, charger, ctask, token):
                views = self._build_robot_resource_views()
                self._log_event(
                    "INFO" if entry.is_manual else "WARN",
                    "CHARGING",
                    f"{rid} ({'manual' if entry.is_manual else f'low bat {entry.battery_pct:.1f}%'}) "
                    f"-> allocated {charger} ({ctask.task_id}, token={token})",
                    robot_id=rid,
                    task_id=ctask.task_id,
                )
            else:
                ctask.status = "FAILED"
                self._release_charger_reservation(rid, charger_id=charger, mission_id=token)
        return views

    # ==========================================================================
    # WMS -> Open-RMF Task Dispatcher (`rmf_task_dispatcher` via `/task_api_requests`)
    # ==========================================================================
    def _dispatch_pending_tasks_to_rmf(self) -> None:
        if self.fleet_stopped or not self.rmf_adapter_active:
            return

        now_sim = self._now_sim()

        # Check starvation & boost waiting task priorities
        for starved in self.task_engine.check_starvation(now_s=now_sim):
            self._log_event(
                "WARN",
                "TASK",
                f"Starvation detected: {starved.task_id} waited >{self.task_engine.starvation_threshold_s:.0f}s -> boosted to P{starved.priority}",
                task_id=starved.task_id,
            )

        # Count available eligible robots (idle or vacating, healthy, battery >= low, commissioned)
        eligible_robots = [
            rid
            for rid, m in self.missions.items()
            if not m.active_task_id
            and not m.decommissioned
            and m.commission_accept_dispatched
            and not m.telemetry.get("software_stopped")
            and m.telemetry.get("connected", True)
            and m.telemetry.get("state") not in ("FAULT", "SAFE_STOP", "CHARGING")
            and not m.telemetry.get("has_payload")
            and float(m.telemetry.get("battery_pct", 100.0)) >= self.low_bat_pct
        ]
        dispatched_waiting = [
            t for t in self.task_engine.tasks.values()
            if t.source != "charging" and t.status == "DISPATCHED"
        ]
        # Safe stale-dispatch handling (NEVER create duplicate RMF tasks without cancelling prior rmf_task_id!)
        for dt in dispatched_waiting:
            if dt.started_time <= 0 or dt.assigned_robot:
                continue
            age_s = now_sim - dt.started_time
            if not dt.rmf_task_id and age_s > 15.0:
                # rmf_task_dispatcher never returned an rmf_task_id -> safe to re-queue
                dt.status = "PENDING"
                dt.started_time = 0.0
                dt.rmf_request_id = ""
            elif dt.rmf_task_id and age_s > 120.0 and not dt.rmf_cancel_pending:
                # Explicit cancellation request before ever re-queueing!
                dt.rmf_cancel_pending = True
                self._cancel_req_sent_sim_s[dt.task_id] = now_sim
                creq_id = f"cancel-stale-{dt.task_id}-{int(time.time() * 1000)}"
                self._cancel_req_to_wms_task[creq_id] = dt.task_id
                creq = ApiRequest()
                creq.request_id = creq_id
                creq.json_msg = json.dumps({
                    "type": "cancel_task_request",
                    "task_id": dt.rmf_task_id,
                    "labels": ["stale_dispatch_recovery"],
                })
                self.rmf_api_req_pub.publish(creq)
                self._log_event(
                    "WARN",
                    "RMF",
                    f"Dispatched {dt.task_id} ({dt.rmf_task_id}) unassigned >120s -> sent cancel_task_request",
                    task_id=dt.task_id,
                )
            elif dt.rmf_cancel_pending:
                # Recovery if cancel_task_response ACK itself was lost (>15s) and no robot is running rmf_task_id
                sent_at = self._cancel_req_sent_sim_s.get(dt.task_id, now_sim)
                if (now_sim - sent_at) > 15.0:
                    still_active = False
                    for om in self.missions.values():
                        if om.easy_handle is not None:
                            try:
                                if str(om.easy_handle.more().current_task_id()) == dt.rmf_task_id:
                                    still_active = True
                                    break
                            except Exception:
                                pass
                    if not still_active:
                        dt.rmf_cancel_pending = False
                        dt.status = "PENDING"
                        dt.started_time = 0.0
                        dt.rmf_request_id = ""
                        dt.rmf_task_id = ""
                        dt.assigned_robot = ""
                        self._log_event(
                            "WARN",
                            "RMF",
                            f"Cancel ACK timeout (>15s) for {dt.task_id}; verified inactive -> safely re-queued PENDING",
                            task_id=dt.task_id,
                        )

        dispatched_waiting = [
            t for t in self.task_engine.tasks.values()
            if t.source != "charging" and t.status == "DISPATCHED"
        ]
        open_slots = len(eligible_robots) - len(dispatched_waiting)
        if open_slots <= 0:
            return

        # Station capacity=1 guard on BOTH pickup AND dropoff bays.
        # IMPORTANT (Phase 7.2 P0 fix): Only treat physically occupied bays as blocked when occupied
        # by an IMMOVABLE / BUSY robot (active task, carrying payload, stopped, faulted, charging,
        # or decommissioned). An IDLE available robot sitting at SORTING_* can immediately leave
        # when awarded its next task OR will auto-vacate to a waiting bay in <= 3s!
        immovable_occupied_stations: set[str] = set()
        for m in self.missions.values():
            if m.current_wp not in self.inbound_stations and m.current_wp not in self.sorting_stations:
                continue
            wp = self.traffic.waypoints.get(m.current_wp)
            if wp is None:
                continue
            dist_wp = math.hypot(float(m.telemetry["x"]) - wp.x, float(m.telemetry["y"]) - wp.y)
            if dist_wp > 0.85:
                continue
            is_immovable_or_busy = bool(
                m.active_task_id
                or m.decommissioned
                or m.telemetry.get("software_stopped")
                or not m.telemetry.get("connected", True)
                or m.telemetry.get("has_payload")
                or m.telemetry.get("state") in ("FAULT", "SAFE_STOP", "CHARGING", "PICKING_UP", "DROPPING_OFF")
            )
            if is_immovable_or_busy:
                immovable_occupied_stations.add(m.current_wp)

        busy_pickups = {
            t.pickup_station
            for t in self.task_engine.tasks.values()
            if t.source != "charging"
            and t.status in ("DISPATCHED", "ASSIGNED", "PICKING_UP")
            and t.phase in ("TO_PICKUP", "PICKING_UP")
        } | (immovable_occupied_stations & set(self.inbound_stations))
        busy_dropoffs = {
            t.dropoff_station
            for t in self.task_engine.tasks.values()
            if t.source != "charging"
            and t.status in ("DISPATCHED", "ASSIGNED", "PICKING_UP", "IN_TRANSIT", "DROPPING_OFF")
        } | (immovable_occupied_stations & set(self.sorting_stations))
        self._last_busy_pickups = set(busy_pickups)
        self._last_busy_dropoffs = set(busy_dropoffs)

        for task in self.task_engine.pending_tasks_sorted():
            if open_slots <= 0:
                break
            if task.pickup_station in busy_pickups or task.dropoff_station in busy_dropoffs:
                continue

            req_id = f"wms-{task.task_id}-{int(time.time()*1000)}"
            task.rmf_request_id = req_id
            task.status = "DISPATCHED"
            task.started_time = now_sim
            self._req_to_wms_task[req_id] = task.task_id

            rmf_req = ApiRequest()
            rmf_req.request_id = req_id
            rmf_req.json_msg = json.dumps({
                "type": "dispatch_task_request",
                "request": {
                    "category": "compose",
                    "description": {
                        "category": "warehouse_sorting",
                        "phases": [
                            {"activity": {"category": "go_to_place", "description": task.pickup_station}},
                            {
                                "activity": {
                                    "category": "perform_action",
                                    "description": {
                                        "unix_millis_action_duration_estimate": 2000,
                                        "category": "pickup",
                                        "description": {
                                            "wms_task_id": task.task_id,
                                            "parcel_id": task.parcel_id,
                                            "station": task.pickup_station,
                                        },
                                    },
                                }
                            },
                            {"activity": {"category": "go_to_place", "description": task.dropoff_station}},
                            {
                                "activity": {
                                    "category": "perform_action",
                                    "description": {
                                        "unix_millis_action_duration_estimate": 1500,
                                        "category": "dropoff",
                                        "description": {
                                            "wms_task_id": task.task_id,
                                            "parcel_id": task.parcel_id,
                                            "station": task.dropoff_station,
                                        },
                                    },
                                }
                            },
                        ],
                    },
                    "unix_millis_earliest_start_time": 0,
                },
            })
            self.rmf_api_req_pub.publish(rmf_req)
            busy_pickups.add(task.pickup_station)
            busy_dropoffs.add(task.dropoff_station)
            open_slots -= 1
            self._log_event(
                "INFO",
                "RMF",
                f"Submitted {task.task_id} ({task.parcel_id}) to rmf_task_dispatcher: "
                f"{task.pickup_station} -> {task.dropoff_station} (P{task.priority})",
                task_id=task.task_id,
            )

    def _maybe_vacate_idle_robots(
        self, precomputed_views: dict[str, RobotResourceView] | None = None
    ) -> None:
        """
        Post-delivery & post-charge waiting-bay management (Phase 7.4 P0):
        - Covers sorting docks, inbound docks, AND charging bays!
        - A robot that finished charging gets a short 2.5s grace period to accept a waiting
          WMS task directly (0.0s grace if another robot is queued in `charging_queue`),
          then automatically vacates to an AVAILABLE waiting bay via Open-RMF `compose/go_to_place`.
        - Uses `StationResourceManager.allocate_wait_bay()` with ZERO fallback to occupied
          waiting bays! If all waiting bays are unavailable, sets `waiting_for_free_wait_bay`
          and retries safely on future ticks.
        """
        if self.fleet_stopped or not self.rmf_adapter_active or not self.waiting_stations:
            return
        now_sim = self._now_sim()
        views = precomputed_views if precomputed_views is not None else self._reconcile_resources()
        dock_station_set = set(self.sorting_stations) | set(self.inbound_stations) | set(self.charger_stations)
        targeted_bays = {
            t.pickup_station
            for t in self.task_engine.tasks.values()
            if t.source != "charging" and t.status in ("DISPATCHED", "ASSIGNED", "PICKING_UP")
        } | {
            t.dropoff_station
            for t in self.task_engine.tasks.values()
            if t.source != "charging"
            and t.status in ("DISPATCHED", "ASSIGNED", "PICKING_UP", "IN_TRANSIT", "DROPPING_OFF")
        }

        for rid, m in self.missions.items():
            # Clear vacating marker once robot arrived at waiting bay or picked up a real task
            if m.vacating_to_wp:
                if m.active_task_id:
                    self.resources.release_wait_reservation(
                        m.vacating_to_wp, rid, now_sim, mission_id=m.wait_mission_id, robots=views
                    )
                    m.vacating_to_wp = ""
                    m.vacating_rmf_task_id = ""
                    m.wait_mission_id = ""
                    m.waiting_for_free_wait_bay = False
                else:
                    vwp = self.traffic.waypoints.get(m.vacating_to_wp)
                    if vwp and m.nav_exec is None:
                        d_vac = math.hypot(float(m.telemetry["x"]) - vwp.x, float(m.telemetry["y"]) - vwp.y)
                        if d_vac < 0.55:
                            m.vacating_to_wp = ""
                            m.vacating_rmf_task_id = ""
                            m.wait_mission_id = ""
                            m.target_wp = ""
                            m.waiting_for_free_wait_bay = False
                continue

            if (
                m.active_task_id
                or m.decommissioned
                or m.nav_exec is not None
                or m.action_exec is not None
                or m.pending_charge_preempt is not None
                or m.telemetry.get("software_stopped")
                or not m.telemetry.get("connected", True)
                or m.telemetry.get("has_payload")
                or m.telemetry.get("is_charging")
                or m.telemetry.get("state") in ("FAULT", "SAFE_STOP", "CHARGING", "NAVIGATING")
                or float(m.telemetry.get("battery_pct", 100.0)) < self.low_bat_pct
            ):
                m.waiting_for_free_wait_bay = False
                continue

            # Check physical occupancy of a charger bay OR proximity to inbound/sorting bay
            phys_charger = self.resources.get_physically_occupied_charger(rid)
            in_charger_bay = bool(phys_charger)
            if not in_charger_bay:
                if m.current_wp not in dock_station_set:
                    m.waiting_for_free_wait_bay = False
                    continue
                st_wp = self.traffic.waypoints.get(m.current_wp)
                if not st_wp:
                    continue
                rx, ry = float(m.telemetry["x"]), float(m.telemetry["y"])
                if math.hypot(rx - st_wp.x, ry - st_wp.y) > 0.85:
                    m.waiting_for_free_wait_bay = False
                    continue
                if m.current_wp in self.charger_stations:
                    in_charger_bay = True
                    phys_charger = m.current_wp

            if m.idle_since_sim_s <= 0.0:
                m.idle_since_sim_s = now_sim

            idle_elapsed = now_sim - m.idle_since_sim_s
            if in_charger_bay:
                # Immediately vacate charger if another robot is waiting in charging queue,
                # else allow a short 2.5s grace window for Open-RMF to award a pending sorting task directly.
                charger_needed = bool(self.resources.charging_queue)
                if not charger_needed and idle_elapsed < 2.5:
                    continue
                if phys_charger in self.resources.chargers:
                    self.resources.mark_charger_vacating(phys_charger, rid, now_sim)
                    m.vacating_from_charger = phys_charger
                    m.charge_complete_pending_vacate = True
            else:
                bay_needed_by_other = m.current_wp in targeted_bays
                if not bay_needed_by_other and idle_elapsed < 3.0:
                    continue

            # Allocate a genuinely AVAILABLE waiting bay — NEVER fall back to occupied bays!
            vacate_wp, wait_tok = self.resources.allocate_wait_bay(rid, m.current_wp, views, now_sim)
            if not vacate_wp:
                if not m.waiting_for_free_wait_bay:
                    m.waiting_for_free_wait_bay = True
                    self._log_event(
                        "WARN",
                        "TRAFFIC",
                        f"{rid} at {phys_charger or m.current_wp} cannot vacate: all waiting bays unavailable (WAITING_FOR_FREE_WAIT_BAY)",
                        robot_id=rid,
                    )
                continue

            m.waiting_for_free_wait_bay = False
            tag = "vacate_charger" if in_charger_bay else "vacate_bay"
            if self._submit_direct_go_to_place(
                m, vacate_wp, category_tag=tag, is_vacate=True, wait_mission_id=wait_tok
            ):
                views = self._build_robot_resource_views()

    # ==========================================================================
    # Open-RMF State Sync, Callback Execution & Safety/Progress Monitoring
    # ==========================================================================
    def _sync_rmf_and_execute(self) -> None:
        now_sim = self._now_sim()
        robot_poses = {
            rid: (float(m.telemetry["x"]), float(m.telemetry["y"]))
            for rid, m in self.missions.items()
        }
        robot_poses_xyyaw = {
            rid: (float(m.telemetry["x"]), float(m.telemetry["y"]), float(m.telemetry["yaw"]))
            for rid, m in self.missions.items()
        }
        faulted = {
            rid
            for rid, m in self.missions.items()
            if (now_sim >= m.resume_grace_until_sim_s)
            and (
                m.telemetry.get("software_stopped")
                or not m.telemetry.get("connected", True)
                or m.telemetry.get("state") == "FAULT"
            )
        }
        self.traffic.update_occupied_zones(robot_poses_xyyaw, faulted)

        # Handle faulted/stopped robots: safely decommission via stable Commission (no unstable_* C++ segfaults!)
        for rid, m in self.missions.items():
            if rid in faulted:
                if not m.decommissioned and m.easy_handle is not None:
                    self._set_robot_commission_full(m, accept_dispatched=False, accept_direct=False)
                    m.decommissioned = True
                # Cleanly terminate active RMF action/nav handles when robot is software-stopped/faulted
                if m.action_exec is not None:
                    try:
                        m.action_exec.finished()
                    except Exception:
                        pass
                    m.action_exec = None
                    m.action_cmd_sent = False
                if m.pending_charge_preempt is not None:
                    old_tid, pre_chg, pre_tok, _ = m.pending_charge_preempt
                    m.pending_charge_preempt = None
                    self._release_charger_reservation(rid, charger_id=pre_chg, mission_id=pre_tok)
                    ot = self.task_engine.tasks.get(old_tid)
                    if ot:
                        ot.rmf_cancel_pending = False
                if m.active_task_id and not self.fleet_stopped:
                    task = self.task_engine.tasks.get(m.active_task_id)
                    if task and task.status not in ("COMPLETED", "CANCELLED", "FAILED"):
                        rmf_tid = task.rmf_task_id
                        if rmf_tid:
                            self._publish_rmf_cancel_task(rmf_tid, ["safety_stop"], wms_task_id="")
                        if task.source == "charging":
                            task.status = "FAILED"
                            task.error_message = f"{rid} stopped/faulted during charging mission"
                            old_chg = m.assigned_charger
                            old_tok = m.charge_mission_id
                            m.assigned_charger = ""
                            m.charge_mission_id = ""
                            if old_chg:
                                # Releases ONLY if robot is NOT physically occupying the bay; otherwise stays BLOCKED!
                                self._release_charger_reservation(rid, charger_id=old_chg, mission_id=old_tok)
                            self._log_event(
                                "WARN",
                                "CHARGING",
                                f"Charging task {task.task_id} halted because {rid} stopped/faulted (bay preserved if occupied).",
                                robot_id=rid,
                                task_id=task.task_id,
                            )
                        else:
                            reassigned = self.task_engine.reassign_task(
                                task.task_id, reason=f"{rid} stopped/faulted"
                            )
                            if reassigned:
                                self._log_event(
                                    "WARN",
                                    "SAFETY",
                                    f"Task {task.task_id} safely re-queued from stopped {rid}",
                                    robot_id=rid,
                                    task_id=task.task_id,
                                )
                            else:
                                self._log_event(
                                    "ERROR",
                                    "SAFETY",
                                    f"Task {task.task_id} FAILED: {rid} stopped while carrying parcel {task.parcel_id}",
                                    robot_id=rid,
                                    task_id=task.task_id,
                                )
                        m.active_task_id = ""
                        m.target_wp = ""
                        m.route_preview = []
            else:
                if m.decommissioned and not self.fleet_stopped and m.easy_handle is not None:
                    bat_ok = float(m.telemetry.get("battery_pct", 100.0)) >= self.low_bat_pct
                    self._set_robot_commission_full(m, accept_dispatched=bat_ok, accept_direct=True)
                    m.decommissioned = False

        # Feed live localized pose + battery SOC into Open-RMF EasyFullControl for EVERY robot
        if self.rmf_adapter_active:
            import rmf_adapter.easy_full_control as easy

            for rid, m in self.missions.items():
                if m.easy_handle is None:
                    continue
                t = m.telemetry
                state = easy.RobotState(
                    "L1",
                    np.array([float(t["x"]), float(t["y"]), float(t["yaw"])], dtype=float),
                    max(0.01, min(1.0, float(t["battery_pct"]) / 100.0)),
                )
                try:
                    m.easy_handle.update(state, m.current_activity)
                except Exception as exc:
                    self.get_logger().warning(f"RMF update error for {rid}: {exc}")

                # Sync RMF task assignment back to WMS task table
                try:
                    rmf_tid = str(m.easy_handle.more().current_task_id())
                except Exception:
                    rmf_tid = ""
                if rmf_tid and rmf_tid in self._rmf_to_wms_task:
                    wms_tid = self._rmf_to_wms_task[rmf_tid]
                    task = self.task_engine.tasks.get(wms_tid)
                    if task and task.status in ("DISPATCHED", "PENDING", "ASSIGNED"):
                        was_unassigned = task.status in ("DISPATCHED", "PENDING") or not m.active_task_id
                        task.assigned_robot = rid
                        if task.status in ("DISPATCHED", "PENDING"):
                            task.status = "ASSIGNED"
                            task.phase = "TO_PICKUP" if task.source != "charging" else "TO_CHARGER"
                            task.started_time = now_sim
                        m.active_task_id = wms_tid
                        m.vacating_to_wp = ""
                        m.vacating_rmf_task_id = ""
                        if not m.target_wp:
                            m.target_wp = task.pickup_station
                        if was_unassigned:
                            self._log_event(
                                "INFO",
                                "TASK",
                                f"Open-RMF executing {wms_tid} ({rmf_tid}) on {rid}: "
                                f"{task.pickup_station} -> {task.dropoff_station}",
                                robot_id=rid,
                                task_id=wms_tid,
                            )

        # Execute active RMF actions and navigation commands per robot
        active_nav_poses: dict[str, tuple[float, float]] = {}
        active_nav_wps: dict[str, str] = {}

        for rid, m in self.missions.items():
            if rid in faulted or self.fleet_stopped:
                continue

            task = self.task_engine.tasks.get(m.active_task_id) if m.active_task_id else None

            # Handle PAUSED task: hold robot without finishing RMF CommandExecution
            if task and task.status == "PAUSED":
                if m.telemetry.get("state") != "WAITING_TRAFFIC":
                    self._send_agent_cmd(rid, {"action": "hold_traffic"})
                m.nav_cmd_sent_key = ""
                continue

            # Handle CANCELLED task cleanup
            if task and task.status == "CANCELLED":
                old_chg = m.assigned_charger
                old_tok = m.charge_mission_id
                m.active_task_id = ""
                m.assigned_charger = ""
                m.charge_mission_id = ""
                m.target_wp = ""
                m.route_preview = []
                m.nav_exec = None
                m.nav_dest_xyyaw = None
                m.action_exec = None
                if old_chg:
                    self._release_charger_reservation(rid, charger_id=old_chg, mission_id=old_tok)
                self._send_agent_cmd(rid, {"action": "idle"})
                continue

            # 1. Active RMF perform_action (`pickup`, `dropoff`, `charge`)
            if m.action_exec is not None:
                if not m.action_exec.okay():
                    m.action_exec = None
                    m.action_cmd_sent = False
                    continue

                cat = m.action_category
                desc = m.action_desc
                wms_tid = str(desc.get("wms_task_id", m.active_task_id))
                atask = self.task_engine.tasks.get(wms_tid)
                rx, ry = robot_poses[rid]

                if cat == "pickup":
                    station = str(desc.get("station", atask.pickup_station if atask else ""))
                    st_wp = self.traffic.waypoints.get(station)
                    dist_st = math.hypot(st_wp.x - rx, st_wp.y - ry) if st_wp else 0.0
                    if not m.action_cmd_sent:
                        if dist_st > 0.65:
                            self._log_event(
                                "WARN",
                                "TASK",
                                f"{rid} pickup proximity check warning: dist={dist_st:.2f}m from {station}",
                                robot_id=rid,
                                task_id=wms_tid,
                            )
                        parcel_id = str(desc.get("parcel_id", atask.parcel_id if atask else "PARCEL"))
                        if atask:
                            atask.assigned_robot = rid
                            atask.phase = "PICKING_UP"
                            atask.status = "PICKING_UP"
                            atask.progress = 0.40
                            m.active_task_id = atask.task_id
                        self._send_agent_cmd(
                            rid,
                            {
                                "action": "pickup",
                                "parcel_id": parcel_id,
                                "task_id": wms_tid,
                                "progress": 0.40,
                            },
                        )
                        m.action_cmd_sent = True
                    elif (now_sim - m.action_started_sim_s) >= 2.0:
                        # Verify payload picked up before advancing to dropoff
                        if m.telemetry.get("has_payload"):
                            if atask:
                                atask.payload_picked_up = True
                                atask.phase = "TO_DROPOFF"
                                atask.status = "IN_TRANSIT"
                                atask.progress = 0.50
                                m.target_wp = atask.dropoff_station
                            m.action_exec.finished()
                            m.action_exec = None
                            m.action_cmd_sent = False
                            self._log_event(
                                "INFO",
                                "TASK",
                                f"{rid} picked up {desc.get('parcel_id')} at {station} -> transporting to {m.target_wp}",
                                robot_id=rid,
                                task_id=wms_tid,
                            )

                elif cat == "dropoff":
                    station = str(desc.get("station", atask.dropoff_station if atask else ""))
                    st_wp = self.traffic.waypoints.get(station)
                    dist_st = math.hypot(st_wp.x - rx, st_wp.y - ry) if st_wp else 0.0
                    if not m.action_cmd_sent:
                        if atask and not atask.payload_picked_up:
                            atask.status = "FAILED"
                            atask.error_message = "Dropoff attempted without verified pickup"
                            m.action_exec.error("Missing verified pickup")
                            m.action_exec = None
                            m.action_cmd_sent = False
                            continue
                        if dist_st > 0.65:
                            self._log_event(
                                "WARN",
                                "TASK",
                                f"{rid} dropoff proximity check warning: dist={dist_st:.2f}m from {station}",
                                robot_id=rid,
                                task_id=wms_tid,
                            )
                        if atask:
                            atask.phase = "DROPPING_OFF"
                            atask.status = "DROPPING_OFF"
                            atask.progress = 0.90
                        self._send_agent_cmd(rid, {"action": "dropoff", "task_id": wms_tid})
                        m.action_cmd_sent = True
                    elif (now_sim - m.action_started_sim_s) >= 1.5:
                        # Verify payload released before marking task COMPLETED
                        if not m.telemetry.get("has_payload"):
                            if atask:
                                atask.payload_dropped_off = True
                                atask.status = "COMPLETED"
                                atask.progress = 1.0
                                atask.completed_time = now_sim
                            m.active_task_id = ""
                            m.target_wp = ""
                            m.route_preview = []
                            m.rmf_itinerary_xy = []
                            m.rmf_itinerary_seq += 1
                            m.nav2_path_xy = []
                            m.nav2_path_seq += 1
                            m.vacating_to_wp = ""
                            m.vacating_rmf_task_id = ""
                            m.idle_since_sim_s = now_sim
                            self._send_agent_cmd(rid, {"action": "idle"})
                            m.action_exec.finished()
                            m.action_exec = None
                            m.action_cmd_sent = False
                            self._log_event(
                                "INFO",
                                "TASK",
                                f"Completed {wms_tid} ({desc.get('parcel_id')}) via {rid} at {station}",
                                robot_id=rid,
                                task_id=wms_tid,
                            )

                elif cat == "charge":
                    charger = str(desc.get("charger", m.assigned_charger))
                    if not m.action_cmd_sent:
                        if atask:
                            atask.phase = "CHARGING"
                            atask.status = "IN_TRANSIT"
                            atask.progress = 0.50
                        self._send_agent_cmd(rid, {"action": "start_charging", "task_id": wms_tid})
                        m.action_cmd_sent = True
                        self._log_event(
                            "INFO",
                            "CHARGING",
                            f"{rid} docked at {charger} and started charging.",
                            robot_id=rid,
                            task_id=wms_tid,
                        )
                    else:
                        bat = float(m.telemetry.get("battery_pct", 100.0))
                        rem_s = max(5.0, (self.full_bat_pct - bat) * 2.0)
                        try:
                            m.action_exec.update_remaining_time(timedelta(seconds=rem_s))
                        except Exception:
                            pass
                        if bat >= self.full_bat_pct:
                            m.action_exec.finished()
                            m.action_exec = None
                            m.action_cmd_sent = False
                            self._finish_charging_cycle(m, charger, atask, now_sim)
                continue

            # 2. Active RMF stop / traffic hold
            if m.hold_requested and m.nav_exec is None:
                if m.telemetry.get("state") not in ("IDLE", "WAITING_TRAFFIC", "CHARGING"):
                    self._send_agent_cmd(rid, {"action": "hold_traffic"})
                continue

            # 3. Active RMF navigate command
            if m.nav_exec is not None and m.nav_dest_xyyaw is not None:
                if not m.nav_exec.okay():
                    m.nav_exec = None
                    m.nav_dest_xyyaw = None
                    m.nav_cmd_sent_key = ""
                    continue

                gx, gy, gyaw = m.nav_dest_xyyaw
                rx, ry = robot_poses[rid]
                dist_to_dest = math.hypot(gx - rx, gy - ry)
                # Phase 7.6 P0: Tighten arrival tolerance at station-spur junctions (I_E_*, I_W_*, I_N_C*, I_S_W*)
                # so robots fully merge onto the highway before exec_done.finished() instead of triggering
                # RMF "too far from commanded path" U-turns back into the station bay!
                is_station_junction = m.nav_dest_name.startswith(("I_E_", "I_W_", "I_N_C", "I_S_W"))
                if self.sim_engine == "gazebo":
                    arrive_tol = 0.22 if is_station_junction else 0.28
                else:
                    arrive_tol = 0.22

                if dist_to_dest < arrive_tol:
                    # Arrived at RMF-negotiated waypoint -> finish RMF CommandExecution!
                    exec_done = m.nav_exec
                    dest_reached = m.nav_dest_name
                    m.nav_exec = None
                    m.nav_dest_xyyaw = None
                    m.nav_cmd_sent_key = ""
                    if m.easy_handle is not None:
                        import rmf_adapter.easy_full_control as easy

                        t = m.telemetry
                        m.easy_handle.update(
                            easy.RobotState(
                                "L1",
                                np.array([rx, ry, float(t["yaw"])], dtype=float),
                                max(0.01, min(1.0, float(t["battery_pct"]) / 100.0)),
                            ),
                            exec_done.identifier,
                        )
                    exec_done.finished()
                    # If this was a waiting-bay vacate or direct waypoint with no active WMS task,
                    # transition robot_agent cleanly back to IDLE so state reflects reality!
                    if not m.active_task_id and (
                        (m.vacating_to_wp and dest_reached == m.vacating_to_wp)
                        or (m.target_wp and dest_reached == m.target_wp)
                    ):
                        m.vacating_to_wp = ""
                        m.vacating_rmf_task_id = ""
                        m.wait_mission_id = ""
                        m.target_wp = ""
                        m.route_preview = []
                        m.rmf_itinerary_xy = []
                        m.rmf_itinerary_seq += 1
                        m.nav2_path_xy = []
                        m.nav2_path_seq += 1
                        self._send_agent_cmd(rid, {"action": "idle"})
                    continue

                # Track active navigation for progress & livelock auditing
                active_nav_poses[rid] = (rx, ry)
                active_nav_wps[rid] = m.nav_dest_name or m.current_wp

                # Update cached full mission-leg route (Phase 7.5 P0: zero redundant Dijkstra!)
                self._refresh_mission_route(m)

                # Retry Nav2 hop if it aborted/ended prematurely while still far from RMF target
                nav_st = str(m.telemetry.get("nav_state", ""))
                cmd_key = f"{m.nav_dest_name}:{gx:.2f},{gy:.2f}"
                if (
                    m.nav_cmd_sent_key == cmd_key
                    and (now_sim - m.nav_cmd_sent_sim_s) > 2.5
                    and (
                        nav_st in ("SUCCEEDED", "CANCELED", "FAILED", "IDLE", "REJECTED", "NAV2_UNAVAILABLE")
                        or nav_st.startswith("ABORTED")
                    )
                ):
                    m.nav_cmd_sent_key = ""

                if m.nav_cmd_sent_key != cmd_key:
                    # Do not preempt an external direct Nav2 test goal when robot has no active fleet task
                    if (
                        not m.active_task_id
                        and m.nav_cmd_sent_key == ""
                        and (
                            m.telemetry.get("nav_state") == "EXTERNAL_NAV2"
                            or abs(float(m.telemetry.get("linear_vel", 0.0))) > 0.03
                            or abs(float(m.telemetry.get("angular_vel", 0.0))) > 0.05
                        )
                    ):
                        continue
                    prog = 0.25
                    if task:
                        if task.phase == "TO_PICKUP":
                            prog = min(0.38, max(0.10, task.progress + 0.04))
                        elif task.phase == "TO_DROPOFF":
                            prog = min(0.88, max(0.55, task.progress + 0.04))
                        else:
                            prog = 0.30
                        task.progress = round(prog, 3)

                    self._send_agent_cmd(
                        rid,
                        {
                            "action": "navigate_to",
                            "x": gx,
                            "y": gy,
                            "yaw": gyaw,
                            "waypoint": m.nav_dest_name,
                            "destination": m.target_wp or m.nav_dest_name,
                            "route": m.route_preview,
                            "task_id": m.active_task_id,
                            "progress": prog,
                        },
                    )
                    m.nav_cmd_sent_key = cmd_key
                    m.nav_cmd_sent_sim_s = now_sim

        # Independent Progress, No-Progress Timeout & Livelock Auditing (with RMF replan & bounded charger fallback!)
        stalled, livelocked = self.traffic.monitor_progress(now_sim, active_nav_poses, active_nav_wps)
        for rid in set(stalled + livelocked):
            m = self.missions.get(rid)
            if not m:
                continue
            reason = "NO_PROGRESS" if rid in stalled else "LIVELOCK"
            task = self.task_engine.tasks.get(m.active_task_id) if m.active_task_id else None
            # Bounded charging navigation recovery (Section 8: switch charger up to 2 attempts, NEVER infinite loop!)
            if task and task.source == "charging" and task.phase == "TO_CHARGER":
                m.charge_nav_failures += 1
                if m.charge_nav_failures >= 2:
                    old_chg = m.assigned_charger
                    old_tok = m.charge_mission_id
                    if task.rmf_task_id:
                        self._publish_rmf_cancel_task(task.rmf_task_id, ["charger_nav_failed"])
                    task.status = "FAILED"
                    task.error_message = f"Charging navigation {reason} toward {old_chg}"
                    m.active_task_id = ""
                    m.assigned_charger = ""
                    m.charge_mission_id = ""
                    m.target_wp = ""
                    m.nav_cmd_sent_key = ""
                    if old_chg:
                        m.charge_failed_chargers.add(old_chg)
                        self._release_charger_reservation(rid, charger_id=old_chg, mission_id=old_tok)
                    m.charge_nav_failures = 0
                    if len(m.charge_failed_chargers) < 2:
                        alt_chg, alt_tok = self._allocate_free_charger(rid, avoid_chargers=m.charge_failed_chargers)
                        if alt_chg:
                            alt_task = self.task_engine.create_charging_task(rid, alt_chg, now_s=now_sim)
                            if self._dispatch_direct_rmf_charge(m, alt_chg, alt_task, alt_tok):
                                self._log_event(
                                    "WARN",
                                    "CHARGING",
                                    f"{rid} failed navigating to {old_chg} -> switched to alternate charger {alt_chg}",
                                    robot_id=rid,
                                    task_id=alt_task.task_id,
                                )
                                continue
                            alt_task.status = "FAILED"
                            self._release_charger_reservation(rid, charger_id=alt_chg, mission_id=alt_tok)
                    m.charge_nav_failed_flag = True
                    self._send_agent_cmd(rid, {"action": "idle"})
                    self._log_event(
                        "ERROR",
                        "CHARGING",
                        f"CHARGER_NAVIGATION_FAILED for {rid} after trying {sorted(m.charge_failed_chargers)}; halting retries.",
                        robot_id=rid,
                        task_id=task.task_id,
                    )
                    continue

            self._log_event(
                "WARN",
                "TRAFFIC",
                f"{reason} detected for {rid} near {m.current_wp} (dest={m.nav_dest_name}) -> triggering Open-RMF replan",
                robot_id=rid,
                task_id=m.active_task_id,
            )
            m.nav_cmd_sent_key = ""
            m.last_stalled_sim_s = now_sim
            if m.easy_handle is not None:
                try:
                    m.easy_handle.more().replan()
                except Exception:
                    pass

        self.traffic.clear_stale_conflicts()

    def _update_robot_diagnostics(self) -> None:
        """
        Compute real, evidence-backed robot idle/waiting diagnostics (Phase 7.3 Section 4).
        NEVER assigns guessed labels — emits `UNKNOWN` + diagnostic WARN log if an IDLE
        eligible robot has feasible pending tasks without an identified blocker.
        """
        now_sim = self._now_sim()
        sorting_tasks = [t for t in self.task_engine.tasks.values() if t.source != "charging"]
        pending = [t for t in sorting_tasks if t.status == "PENDING"]
        dispatched = [t for t in sorting_tasks if t.status == "DISPATCHED"]
        neg_robots: set[str] = set()
        for rset in self._active_neg_by_version.values():
            neg_robots |= rset

        # Recompute live busy bays so diagnostics stay accurate even when open_slots == 0
        immovable: set[str] = set()
        for om in self.missions.values():
            if om.current_wp in self.inbound_stations or om.current_wp in self.sorting_stations:
                wp = self.traffic.waypoints.get(om.current_wp)
                if wp and math.hypot(float(om.telemetry["x"]) - wp.x, float(om.telemetry["y"]) - wp.y) <= 0.85:
                    if (
                        om.active_task_id
                        or om.decommissioned
                        or om.telemetry.get("software_stopped")
                        or not om.telemetry.get("connected", True)
                        or om.telemetry.get("has_payload")
                        or om.telemetry.get("state") in ("FAULT", "SAFE_STOP", "CHARGING", "PICKING_UP", "DROPPING_OFF")
                    ):
                        immovable.add(om.current_wp)

        busy_pu = {
            t.pickup_station
            for t in sorting_tasks
            if t.status in ("DISPATCHED", "ASSIGNED", "PICKING_UP")
            and t.phase in ("TO_PICKUP", "PICKING_UP")
        } | (immovable & set(self.inbound_stations))
        busy_do = {
            t.dropoff_station
            for t in sorting_tasks
            if t.status in ("DISPATCHED", "ASSIGNED", "PICKING_UP", "IN_TRANSIT", "DROPPING_OFF")
        } | (immovable & set(self.sorting_stations))

        for rid, m in self.missions.items():
            t = m.telemetry
            st = str(t.get("state", "IDLE"))
            nav_st = str(t.get("nav_state", "IDLE"))
            bat = float(t.get("battery_pct", 100.0))

            reason = ""
            detail = ""

            if t.get("software_stopped") or m.decommissioned or not t.get("connected", True) or st in ("FAULT", "SAFE_STOP"):
                reason = "ROBOT_UNAVAILABLE"
                detail = str(t.get("error_message") or f"state={st}, connected={t.get('connected')}, decommissioned={m.decommissioned}")
            elif not t.get("localization_ok", False):
                reason = "ROBOT_UNAVAILABLE"
                detail = "Waiting for AMCL/EKF map->base_footprint TF"
            elif t.get("is_charging") or st == "CHARGING":
                reason = "CHARGING"
                detail = f"Charging at {m.assigned_charger or m.current_wp} ({bat:.1f}%)"
            elif m.charge_nav_failed_flag:
                reason = "CHARGER_NAVIGATION_FAILED"
                detail = f"Charging navigation failed for {', '.join(sorted(m.charge_failed_chargers)) or 'assigned bay'}"
            elif m.assigned_charger and (
                (m.active_task_id and self.task_engine.tasks.get(m.active_task_id) and self.task_engine.tasks[m.active_task_id].source == "charging")
                or m.pending_charge_preempt is not None
            ):
                chg_res = self.resources.chargers.get(m.assigned_charger)
                if chg_res and chg_res.status == STATUS_BLOCKED:
                    reason = "CHARGER_BLOCKED"
                    detail = f"Assigned charger {m.assigned_charger} blocked: {chg_res.blocked_reason}"
                else:
                    reason = "MOVING_TO_CHARGER"
                    detail = f"Heading to reserved charger {m.assigned_charger}"
            elif rid in self.resources.charging_queue:
                q_ordered = self.resources.sorted_charging_queue(now_sim)
                q_pos = next((i for i, e in enumerate(q_ordered, 1) if e.robot_id == rid), len(q_ordered))
                all_blocked = all(c.status == STATUS_BLOCKED for c in self.resources.chargers.values())
                if all_blocked:
                    reason = "CHARGER_BLOCKED"
                    detail = f"All chargers blocked/unavailable (queue #{q_pos}, bat={bat:.1f}%)"
                else:
                    reason = "WAITING_FOR_CHARGER"
                    detail = f"Queued for available charger (#{q_pos}, bat={bat:.1f}%)"
            elif m.waiting_for_free_wait_bay:
                reason = "WAITING_FOR_FREE_WAIT_BAY"
                detail = f"All waiting bays occupied/blocked; holding safely at {m.vacating_from_charger or m.current_wp}"
            elif m.vacating_from_charger and m.vacating_to_wp:
                reason = "VACATING_CHARGER"
                detail = f"Vacating {m.vacating_from_charger} -> {m.vacating_to_wp}"
            elif m.charge_complete_pending_vacate and m.vacating_from_charger:
                reason = "CHARGE_COMPLETE"
                detail = f"Full ({bat:.1f}%) at {m.vacating_from_charger}; awaiting task or vacate"
            elif bat < self.low_bat_pct:
                reason = "LOW_BATTERY"
                detail = f"Battery {bat:.1f}% < {self.low_bat_pct:.0f}% threshold"
            elif m.vacating_to_wp:
                reason = "MOVING_TO_WAITING_BAY"
                detail = f"Vacating station -> {m.vacating_to_wp}"
            elif m.hold_requested or st == "WAITING_TRAFFIC" or rid in neg_robots:
                reason = "RMF_NEGOTIATION"
                detail = "Yielding for Open-RMF traffic negotiation"
            elif (
                nav_st in ("REJECTED", "FAILED", "NAV2_UNAVAILABLE")
                or nav_st.startswith("ABORTED")
                or (now_sim - m.last_stalled_sim_s) < 15.0
            ):
                reason = "NAVIGATION_BLOCKED"
                detail = f"Nav2/progress recovery ({nav_st})"
            elif m.active_task_id:
                reason = ""
                detail = ""
            else:
                # Robot is IDLE and eligible — determine exact queue/RMF/station cause
                timed_out = [
                    dt for dt in dispatched
                    if dt.rmf_cancel_pending or (dt.started_time > 0 and not dt.rmf_task_id and (now_sim - dt.started_time) > 10.0)
                ]
                if timed_out:
                    reason = "DISPATCH_TIMEOUT"
                    detail = f"Awaiting RMF recovery for {timed_out[0].task_id}"
                elif dispatched:
                    reason = "WAITING_RMF_ASSIGNMENT"
                    detail = f"Pending RMF award ({dispatched[0].task_id})"
                elif not pending:
                    reason = "NO_ELIGIBLE_TASK"
                    detail = "Task queue empty"
                else:
                    feasible = [
                        pt for pt in pending
                        if pt.pickup_station not in busy_pu and pt.dropoff_station not in busy_do
                    ]
                    if not feasible:
                        pu_blocked = [pt.pickup_station for pt in pending if pt.pickup_station in busy_pu]
                        do_blocked = [pt.dropoff_station for pt in pending if pt.dropoff_station in busy_do]
                        if pu_blocked and len(pu_blocked) >= len(do_blocked):
                            reason = "PICKUP_STATION_OCCUPIED"
                            detail = f"Pickup busy: {', '.join(sorted(set(pu_blocked)))}"
                        else:
                            reason = "DROPOFF_STATION_OCCUPIED"
                            detail = f"Dropoff busy: {', '.join(sorted(set(do_blocked)))}"
                    else:
                        # Feasible task exists & robot is eligible -> genuine UNKNOWN diagnostic!
                        reason = "UNKNOWN"
                        detail = (
                            f"Eligible IDLE at {m.current_wp} while {len(feasible)} feasible task(s) pending "
                            f"({feasible[0].task_id}: {feasible[0].pickup_station}->{feasible[0].dropoff_station})"
                        )
                        if (now_sim - m.last_unknown_idle_log_sim_s) > 15.0 and (now_sim - m.idle_since_sim_s) > 3.0:
                            m.last_unknown_idle_log_sim_s = now_sim
                            self._log_event(
                                "WARN",
                                "DIAGNOSTIC",
                                f"UNKNOWN IDLE on {rid}: {detail} (commission={m.commission_accept_dispatched}, rmf_active={self.rmf_adapter_active})",
                                robot_id=rid,
                                task_id=feasible[0].task_id,
                            )

            m.idle_reason = reason
            m.idle_reason_detail = detail
            m.telemetry["idle_reason"] = reason
            m.telemetry["idle_reason_detail"] = detail

    def _fleet_tick(self) -> None:
        with self._lock:
            # Single ResourceManager reconciliation per 4 Hz control tick (eliminates 3-5x redundant checks!)
            views = self._reconcile_resources()
            views = self._check_battery_and_charging(views)
            self._dispatch_pending_tasks_to_rmf()
            self._maybe_vacate_idle_robots(views)
            self._sync_rmf_and_execute()
            for m in self.missions.values():
                self._refresh_mission_route(m)
            self._update_robot_diagnostics()

    def _snapshot_tick(self) -> None:
        with self._lock:
            self._publish_snapshots()

    def _heartbeat_tick(self) -> None:
        msg = String()
        msg.data = json.dumps({"ts": time.time(), "fleet": self.fleet_name, "stopped": self.fleet_stopped})
        self.heartbeat_pub.publish(msg)

    def _publish_snapshots(self) -> None:
        self._snapshot_tick_count += 1
        tr = self.traffic.snapshot()
        # Publish ROS TrafficState at 2 Hz (every 5th 10 Hz snapshot tick) — saves 80% DDS TrafficState JSON churn
        if self._snapshot_tick_count % 5 == 1:
            tmsg = TrafficState()
            tmsg.header.stamp = self.get_clock().now().to_msg()
            tmsg.header.frame_id = "map"
            tmsg.active_reservations_json = json.dumps(tr["vertex_locks"])
            tmsg.active_conflicts_json = json.dumps(tr["active_conflicts"])
            tmsg.blocked_zones_json = json.dumps(tr["blocked_zones"])
            tmsg.mutex_owners_json = json.dumps(tr["mutex_owners"])
            tmsg.deadlock_count = int(tr["deadlock_count"])
            tmsg.collision_count = int(tr["collision_count"])
            tmsg.active_conflict_count = int(tr["active_conflict_count"])
            self.traffic_pub.publish(tmsg)

        # Only include recent events batch when new events occurred (or every 10th tick = 1 Hz sync)
        events_changed = self._events_seq != self._last_sent_events_seq
        if events_changed or (self._snapshot_tick_count % 10 == 1):
            events_payload = self.events[-25:]
            self._last_sent_events_seq = self._events_seq
        else:
            events_payload = []

        snapshot = {
            "timestamp": round(time.time(), 3),
            "sim_time_s": round(self._now_sim(), 3),
            "fleet_name": self.fleet_name,
            "profile_name": self.profile_name,
            "sim_engine": self.sim_engine,
            "warehouse_layout": self.warehouse_layout_name,
            "fleet_stopped": self.fleet_stopped,
            "rmf_adapter_active": self.rmf_adapter_active,
            "rmf_metrics": {
                "easy_full_control_active": self.rmf_adapter_active,
                "participants_count": len(self.rmf_participants),
                "participants": list(self.rmf_participants),
                "itinerary_updates": self.rmf_itinerary_updates,
                "negotiations_triggered": self.rmf_negotiations_triggered,
                "negotiations_concluded": self.rmf_negotiations_concluded,
                "bids_received": self.rmf_bids_received,
                "tasks_dispatched": self.rmf_tasks_dispatched,
            },
            "auto_tasks_enabled": self.task_engine.auto_enabled,
            "auto_interval_s": self.task_engine.auto_interval_s,
            "task_seed": self.task_engine.seed,
            "robots": {rid: m.telemetry for rid, m in self.missions.items()},
            "tasks": [t.to_dict() for t in self.task_engine.tasks.values()],
            "task_metrics": self.task_engine.summary_metrics(),
            "traffic": {**tr, "nav_detour_count": int(getattr(self, "_nav_detour_count", 0))},
            "chargers": self.resources.chargers_snapshot(),
            "waiting_bays": self.resources.waiting_bays_snapshot(),
            "charging_queue": self.resources.charging_queue_snapshot(self._now_sim()),
            "ros_container_metrics": dict(self._ros_container_metrics),
            "events_seq": self._events_seq,
            "events": events_payload,
        }
        smsg = String()
        smsg.data = json.dumps(snapshot, separators=(",", ":"))
        self.fleet_json_pub.publish(smsg)

    # ==========================================================================
    # FleetControl Service Handler (Backend / Dashboard / QA)
    # ==========================================================================
    def _on_control(
        self, req: FleetControl.Request, resp: FleetControl.Response
    ) -> FleetControl.Response:
        cmd = req.command.strip().lower()
        target = req.target_id.strip()
        try:
            payload = json.loads(req.payload_json) if req.payload_json else {}
        except Exception:
            payload = {}

        with self._lock:
            try:
                if cmd == "stop_fleet":
                    self.fleet_stopped = True
                    self._broadcast_safety("stop", "ALL", payload.get("reason", "Operator Stop Fleet"))
                    for m in self.missions.values():
                        m.nav_cmd_sent_key = ""
                    self._log_event(
                        "WARN",
                        "SAFETY",
                        "SOFTWARE_STOP activated for ENTIRE FLEET (does not replace physical E-stop)",
                    )
                    resp.success, resp.message = True, "Fleet software stop activated"

                elif cmd == "resume_fleet":
                    self.fleet_stopped = False
                    self._broadcast_safety("resume", "ALL", "Operator Resume Fleet")
                    grace_until = self._now_sim() + 2.5
                    for rid, m in self.missions.items():
                        m.nav_cmd_sent_key = ""
                        m.resume_grace_until_sim_s = grace_until
                        m.telemetry["software_stopped"] = False
                        self._send_agent_cmd(rid, {"action": "resume_robot"})
                    self._log_event("INFO", "SAFETY", "Fleet resumed from software stop")
                    resp.success, resp.message = True, "Fleet resumed"

                elif cmd == "stop_robot":
                    if target not in self.missions:
                        resp.success, resp.message = False, f"Unknown robot {target}"
                    else:
                        self._broadcast_safety(
                            "stop", target, payload.get("reason", f"Operator Stop {target}")
                        )
                        self._send_agent_cmd(target, {"action": "stop_robot", "reason": payload.get("reason", f"Operator Stop {target}")})
                        self.missions[target].nav_cmd_sent_key = ""
                        self._log_event(
                            "WARN", "SAFETY", f"SOFTWARE_STOP activated for {target}", robot_id=target
                        )
                        resp.success, resp.message = True, f"Robot {target} stopped"

                elif cmd == "resume_robot":
                    if target not in self.missions:
                        resp.success, resp.message = False, f"Unknown robot {target}"
                    else:
                        self._broadcast_safety("resume", target, f"Operator Resume {target}")
                        self._send_agent_cmd(target, {"action": "resume_robot"})
                        m = self.missions[target]
                        m.nav_cmd_sent_key = ""
                        m.resume_grace_until_sim_s = self._now_sim() + 2.5
                        m.telemetry["software_stopped"] = False
                        self._log_event("INFO", "SAFETY", f"Robot {target} resumed", robot_id=target)
                        resp.success, resp.message = True, f"Robot {target} resumed"

                elif cmd == "create_task":
                    task = self.task_engine.create_task(
                        pickup_station=payload.get("pickup_station"),
                        dropoff_station=payload.get("dropoff_station"),
                        priority=int(payload.get("priority", 2)),
                        parcel_id=payload.get("parcel_id"),
                        source=str(payload.get("source", "manual")),
                        now_s=self._now_sim(),
                    )
                    self._log_event(
                        "INFO",
                        "TASK",
                        f"Created {task.task_id}: {task.pickup_station} -> {task.dropoff_station}",
                        task_id=task.task_id,
                    )
                    resp.success = True
                    resp.message = f"Created {task.task_id}"
                    resp.result_json = json.dumps(task.to_dict())

                elif cmd == "cancel_task":
                    task = self.task_engine.tasks.get(target)
                    force = bool(payload.get("force", False))
                    ok, msg = self.task_engine.cancel_task(target, force=force, now_s=self._now_sim())
                    if ok and task and task.rmf_task_id:
                        self._publish_rmf_cancel_task(task.rmf_task_id, ["operator_cancel"], wms_task_id=target)
                    self._log_event("WARN" if ok else "ERROR", "TASK", msg, task_id=target)
                    resp.success, resp.message = ok, msg

                elif cmd == "pause_task":
                    ok, msg = self.task_engine.pause_task(target)
                    self._log_event("INFO", "TASK", msg, task_id=target)
                    resp.success, resp.message = ok, msg

                elif cmd == "resume_task":
                    ok, msg = self.task_engine.resume_task(target)
                    if ok:
                        task = self.task_engine.tasks.get(target)
                        if task and task.assigned_robot in self.missions:
                            self.missions[task.assigned_robot].nav_cmd_sent_key = ""
                    self._log_event("INFO", "TASK", msg, task_id=target)
                    resp.success, resp.message = ok, msg

                elif cmd == "set_auto_tasks":
                    enabled = bool(payload.get("enabled", False))
                    interval_s = float(payload.get("interval_sec", self.task_engine.auto_interval_s))
                    seed = int(payload.get("seed", self.task_engine.seed))
                    self.task_engine.auto_enabled = enabled
                    self.task_engine.auto_interval_s = interval_s
                    self.task_engine.reset_seed(seed)
                    wmsg = String()
                    wmsg.data = json.dumps({"auto_enabled": enabled, "interval_sec": interval_s, "seed": seed})
                    self.wms_cfg_pub.publish(wmsg)
                    self._log_event(
                        "INFO",
                        "WMS",
                        f"Auto task generation set to {enabled} (interval={interval_s}s, seed={seed})",
                    )
                    resp.success, resp.message = True, f"Auto tasks={'ON' if enabled else 'OFF'}"

                elif cmd == "send_to_charger":
                    m = self.missions.get(target)
                    now_sim = self._now_sim()
                    if not m:
                        resp.success, resp.message = False, f"Unknown robot {target}"
                    elif m.telemetry.get("software_stopped") or not m.telemetry.get("connected", True) or m.telemetry.get("state") == "FAULT":
                        resp.success, resp.message = False, f"Robot {target} is unavailable ({m.telemetry.get('state')})"
                    elif m.telemetry.get("has_payload"):
                        resp.success = False
                        resp.message = (
                            f"Cannot send {target} to charger while carrying parcel "
                            f"{m.telemetry.get('payload_id')}. Complete dropoff first."
                        )
                    elif m.telemetry.get("is_charging") or m.telemetry.get("state") == "CHARGING":
                        chg_now = m.assigned_charger or self.resources.get_physically_occupied_charger(target) or m.current_wp
                        resp.success = True
                        resp.message = f"{target} is already charging at {chg_now}"
                    elif m.pending_charge_preempt is not None:
                        resp.success = True
                        resp.message = f"{target} already has a charging transfer pending to {m.pending_charge_preempt[1]}"
                    else:
                        active_task = self.task_engine.tasks.get(m.active_task_id) if m.active_task_id else None
                        if active_task and active_task.source == "charging" and active_task.status not in ("COMPLETED", "CANCELLED", "FAILED"):
                            # Strictly idempotent: never spawn duplicate charging tasks!
                            resp.success = True
                            resp.message = f"{target} is already heading to {m.assigned_charger} ({active_task.task_id})"
                        elif active_task and (active_task.payload_picked_up or active_task.phase in ("PICKING_UP", "TO_DROPOFF", "DROPPING_OFF")):
                            resp.success = False
                            resp.message = f"Cannot interrupt {target}: actively handling parcel {active_task.parcel_id} ({active_task.phase})"
                        elif target in self.resources.charging_queue:
                            q_pos = self.resources.enqueue_for_charging(
                                target, float(m.telemetry.get("battery_pct", 50.0)), now_sim, is_manual=True
                            )
                            resp.success = False
                            resp.message = f"No charging bay available; {target} is already queued (#{q_pos}, WAITING_FOR_CHARGER)"
                            resp.result_json = json.dumps({"queued": True, "queue_position": q_pos, "status": "WAITING_FOR_CHARGER"})
                        else:
                            # Reset previous nav-failure latch on fresh operator command
                            m.charge_nav_failed_flag = False
                            m.charge_nav_failures = 0
                            m.charge_failed_chargers.clear()

                            # Check & atomically reserve an AVAILABLE charger BEFORE touching any active task!
                            charger, token = self._allocate_free_charger(target)
                            if not charger:
                                if active_task:
                                    resp.success = False
                                    resp.message = (
                                        f"No free charging bays available; kept {target} on active task {active_task.task_id}"
                                    )
                                    resp.result_json = json.dumps({"queued": False, "status": "NO_CHARGER_AVAILABLE"})
                                else:
                                    q_pos = self.resources.enqueue_for_charging(
                                        target, float(m.telemetry.get("battery_pct", 50.0)), now_sim, is_manual=True
                                    )
                                    resp.success = False
                                    resp.message = (
                                        f"No free charging bays available; {target} queued for next free charger (#{q_pos}, WAITING_FOR_CHARGER)"
                                    )
                                    resp.result_json = json.dumps({"queued": True, "queue_position": q_pos, "status": "WAITING_FOR_CHARGER"})
                            elif active_task and active_task.source != "charging":
                                # Preempt pre-pickup sorting task safely via RMF cancellation ACK!
                                if active_task.rmf_task_id and m.easy_handle is not None:
                                    active_task.rmf_cancel_pending = True
                                    m.pending_charge_preempt = (active_task.task_id, charger, token, now_sim)
                                    self._cancel_req_sent_sim_s[active_task.task_id] = now_sim
                                    self._publish_rmf_cancel_task(
                                        active_task.rmf_task_id, ["preempt_for_charge"], wms_task_id=active_task.task_id
                                    )
                                    resp.success = True
                                    resp.message = (
                                        f"Reserved {charger} for {target}; cancelling {active_task.task_id} before charging"
                                    )
                                    resp.result_json = json.dumps({"charger": charger, "mission_id": token, "preempting": active_task.task_id})
                                else:
                                    self.task_engine.reassign_task(
                                        active_task.task_id, reason=f"{target} redirected to charger"
                                    )
                                    m.active_task_id = ""
                                    ctask = self.task_engine.create_charging_task(target, charger, now_s=now_sim)
                                    if self._dispatch_direct_rmf_charge(m, charger, ctask, token):
                                        resp.success, resp.message = True, f"Sending {target} to {charger}"
                                        resp.result_json = json.dumps({"charger": charger, "task_id": ctask.task_id, "mission_id": token})
                                    else:
                                        ctask.status = "FAILED"
                                        self._release_charger_reservation(target, charger_id=charger, mission_id=token)
                                        resp.success, resp.message = False, "RMF EasyFullControl unavailable"
                            else:
                                ctask = self.task_engine.create_charging_task(target, charger, now_s=now_sim)
                                if self._dispatch_direct_rmf_charge(m, charger, ctask, token):
                                    self._log_event(
                                        "INFO",
                                        "CHARGING",
                                        f"Manual charge command: {target} -> {charger} ({ctask.task_id}, token={token})",
                                        robot_id=target,
                                        task_id=ctask.task_id,
                                    )
                                    resp.success, resp.message = True, f"Sending {target} to {charger}"
                                    resp.result_json = json.dumps({"charger": charger, "task_id": ctask.task_id, "mission_id": token})
                                else:
                                    ctask.status = "FAILED"
                                    self._release_charger_reservation(target, charger_id=charger, mission_id=token)
                                    resp.success, resp.message = False, "RMF EasyFullControl unavailable"

                elif cmd == "set_station_blocked":
                    blocked = bool(payload.get("blocked", True))
                    reason = str(payload.get("reason", "Operator blocked" if blocked else ""))
                    ok_st = self.resources.set_station_disabled(target, blocked, reason=reason, now_sim=self._now_sim())
                    if ok_st:
                        self._reconcile_resources()
                        self._log_event(
                            "WARN" if blocked else "INFO",
                            "CHARGING" if target in self.resources.chargers else "TRAFFIC",
                            f"Station {target} {'BLOCKED' if blocked else 'UNBLOCKED'} ({reason or 'cleared'})",
                        )
                        resp.success, resp.message = True, f"Station {target} blocked={blocked}"
                    else:
                        resp.success, resp.message = False, f"Unknown managed station {target}"

                elif cmd == "set_battery":
                    if target not in self.missions:
                        resp.success, resp.message = False, f"Unknown robot {target}"
                    else:
                        pct = max(0.0, min(100.0, float(payload.get("battery_pct", 50.0))))
                        self._send_agent_cmd(target, {"action": "set_battery", "battery_pct": pct})
                        self.missions[target].telemetry["battery_pct"] = pct
                        resp.success, resp.message = True, f"Set {target} battery to {pct}%"

                elif cmd == "send_waypoint":
                    m = self.missions.get(target)
                    wp = str(payload.get("waypoint", ""))
                    if not m or wp not in self.traffic.waypoints:
                        resp.success, resp.message = False, f"Invalid robot ({target}) or waypoint ({wp})"
                    elif m.active_task_id or m.telemetry.get("has_payload"):
                        resp.success = False
                        resp.message = f"Robot {target} is busy ({m.active_task_id}); cannot override with raw waypoint"
                    elif not self.rmf_adapter_active or m.easy_handle is None:
                        resp.success, resp.message = False, "RMF EasyFullControl unavailable"
                    else:
                        ok_wp = self._submit_direct_go_to_place(m, wp, category_tag="direct_waypoint", is_vacate=False)
                        if ok_wp:
                            resp.success, resp.message = True, f"Directing {target} to {wp} via Open-RMF"
                        else:
                            resp.success, resp.message = False, f"Failed to submit Open-RMF direct waypoint {wp} for {target}"

                else:
                    resp.success, resp.message = False, f"Unsupported command: {cmd}"
            except Exception as exc:
                resp.success, resp.message = False, f"Control error: {exc}"

        return resp

    def _broadcast_safety(self, action: str, target_id: str, reason: str) -> None:
        msg = String()
        msg.data = json.dumps({"action": action, "target_id": target_id, "reason": reason})
        self.safety_stop_pub.publish(msg)

    def destroy_node(self) -> bool:
        self._metrics_stop.set()
        try:
            if self.rmf_adapter is not None:
                self.rmf_adapter.stop()
        except Exception:
            pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FleetAdapterNode()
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
