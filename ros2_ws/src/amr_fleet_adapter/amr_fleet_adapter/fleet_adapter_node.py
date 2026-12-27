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

from amr_fleet_adapter.corridor_manager import (
    BLOCK_CLEAR,
    BLOCK_OPERATOR,
    BLOCK_PERSISTENT,
    BLOCK_ROBOT_FAULT,
    BLOCK_ROBOT_TRAFFIC,
    BLOCK_TEMPORARY,
    CorridorNetworkManager,
)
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
from amr_fleet_adapter.route_planner import build_mission_leg_route_bundle
from amr_fleet_adapter.traffic_coordinator import TrafficCoordinator
from amr_interfaces.msg import RobotTelemetry, TrafficState
from amr_interfaces.srv import FleetControl
from amr_task_manager.task_engine import SortingTask, TaskEngine
from nav_msgs.msg import Path as NavPath
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rmf_fleet_msgs.msg import MutexGroupStates
from rmf_task_msgs.msg import ApiRequest, ApiResponse, BidNotice, DispatchCommand
from rmf_traffic_msgs.msg import (
    ItineraryClear,
    ItineraryDelay,
    ItineraryExtend,
    ItineraryReached,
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
    mission_leg_id: str = ""
    route_preview: list[str] = field(default_factory=list)
    rmf_itinerary_xy: list[list[float]] = field(default_factory=list)
    rmf_itinerary_seq: int = 0
    rmf_plan_id: int = -1
    rmf_itinerary_version: int = -1
    rmf_confirmed_route_xy: list[list[float]] = field(default_factory=list)
    graph_preview_route_xy: list[list[float]] = field(default_factory=list)
    mission_route_xy: list[list[float]] = field(default_factory=list)
    mission_route_seq: int = 0
    mission_route_source: str = "none"  # rmf_itinerary | rmf_itinerary_plus_graph | graph_preview | none
    mission_route_cache_key: tuple[Any, ...] = field(default_factory=tuple)
    nav2_path_xy: list[list[float]] = field(default_factory=list)
    nav2_path_seq: int = 0
    nav2_local_path_xy: list[list[float]] = field(default_factory=list)
    nav2_local_path_seq: int = 0
    # Phase 7.9 Nav2-Native RMF-free mission execution state
    native_leg_type: str = ""  # TO_PICKUP | PICKING_UP | TO_DROPOFF | DROPPING_OFF | TO_CHARGER | CHARGING | VACATE_WAIT | DIRECT_WAYPOINT | YIELD_RECOVERY
    native_leg_target: str = ""
    native_leg_started_s: float = 0.0
    native_action_started_s: float = 0.0
    native_nav_retries: int = 0
    native_last_retry_s: float = -1e9
    native_last_progress_xy: tuple[float, float] | None = None
    native_last_progress_s: float = 0.0
    native_yield_resume: tuple[str, str, str, float] | None = None  # (leg_type, target_wp, task_id, progress)
    native_yield_until_s: float = 0.0
    native_stall_since_s: float = 0.0
    # Phase 7.7 AMR operational diagnostics & distance/utilization tracking
    replan_count: int = 0
    last_replan_reason: str = ""
    blocking_resource: str = ""
    blocking_robot: str = ""
    negotiation_state: str = "NONE"  # NONE | NEGOTIATING | WAITING_MUTEX | REROUTING
    lidar_blocked_s: float = 0.0
    lidar_min_front_m: float = 10.0
    lidar_sector_min_m: list[float] = field(default_factory=lambda: [10.0] * 8)
    loaded_distance_m: float = 0.0
    empty_distance_m: float = 0.0
    active_mission_time_s: float = 0.0
    completed_tasks_count: int = 0
    _prev_pose_xy: tuple[float, float] | None = None
    _last_util_sim_s: float = 0.0
    _last_lidar_block_replan_s: float = -1e9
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
    # Phase 7.8 Continuous Global Path Execution & Narrow Recovery state
    cont_segment_key: str = ""
    cont_segment_wps: list[str] = field(default_factory=list)
    cont_segment_end_wp: str = ""
    cont_segment_sent_sim_s: float = 0.0
    nav2_goals_sent: int = 0
    nav2_goals_cancelled: int = 0
    unnecessary_stops_count: int = 0
    min_rear_range_m: float = 10.0
    operator_assist_required: bool = False
    operator_assist_reason: str = ""
    narrow_wait_since_sim_s: float = 0.0
    # Phase 7.8.1 Precision Docking & Autonomous Graph Planner state
    docking_state: str = "IDLE"
    docking_station: str = ""
    docking_verified: bool = False
    docking_x_err_m: float | None = None
    docking_y_err_m: float | None = None
    docking_pos_err_m: float | None = None
    docking_yaw_err_deg: float | None = None
    docking_max_reverse_cross_m: float = 0.0
    docking_max_reverse_yaw_deg: float = 0.0
    docking_fail_reason: str = ""
    autonomous_plan_wps: list[str] = field(default_factory=list)
    autonomous_plan_version: int = 0
    autonomous_strategic_aligned: bool = True
    autonomous_replan_reason: str = ""
    leg_strategic_route_wps: list[str] = field(default_factory=list)
    leg_strategic_leg_id: str = ""
    _last_strategic_sync_sim_s: float = -1e9
    coop_yielding_to: str = ""
    coop_yield_since_sim_s: float = 0.0
    coop_last_scale: float = 1.0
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
        self.declare_parameter("enable_rmf_easy_control", False)
        self.declare_parameter("navigation_mode", "nav2_native")
        self.declare_parameter("controller_type", "mppi")
        self.declare_parameter("planner_type", "navfn")

        fleet_path = Path(str(self.get_parameter("fleet_config").value))
        layout_path = Path(str(self.get_parameter("layout_config").value))
        self.rmf_fleet_cfg_path = Path(str(self.get_parameter("rmf_fleet_config").value))
        self.rmf_nav_graph_path = Path(str(self.get_parameter("rmf_nav_graph").value))
        self.sim_engine: str = str(self.get_parameter("sim_engine").value)
        self.warehouse_layout_name: str = str(self.get_parameter("warehouse_layout_name").value)
        self.use_sim_time: bool = bool(self.get_parameter("use_sim_time").value)
        self.enable_rmf: bool = bool(self.get_parameter("enable_rmf_easy_control").value)
        self.planner_type: str = str(self.get_parameter("planner_type").value).strip().lower()
        self.global_planner_label: str = (
            "NavfnPlanner (A*)" if self.planner_type == "navfn" else "CorridorGraphPlanner"
        )
        self.navigation_mode: str = str(self.get_parameter("navigation_mode").value).strip().lower()
        if not self.enable_rmf:
            self.navigation_mode = "nav2_native"
        elif self.navigation_mode not in ("corridor_continuous", "waypoint_legacy", "nav2_native"):
            self.navigation_mode = "corridor_continuous"
        self.controller_type: str = str(self.get_parameter("controller_type").value).strip().lower()

        with fleet_path.open("r", encoding="utf-8") as f:
            self.fleet_cfg = yaml.safe_load(f)

        self.fleet_name: str = str(self.fleet_cfg.get("fleet_name", "warehouse_amr_fleet"))
        self.profile_name: str = str(self.fleet_cfg.get("profile_name", "standard_5"))
        bat_cfg = self.fleet_cfg.get("battery", {})
        self.low_bat_pct: float = float(bat_cfg.get("low_threshold_pct", 25.0))
        self.crit_bat_pct: float = float(bat_cfg.get("critical_threshold_pct", 12.0))
        self.full_bat_pct: float = float(bat_cfg.get("full_threshold_pct", 95.0))

        self._lock = threading.RLock()

        # Warehouse graph, geometric corridor network, safety/progress monitor, and WMS task engine
        self.traffic = TrafficCoordinator(layout_path)
        self.corridors = CorridorNetworkManager(self.traffic)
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
            inbound_stations=self.inbound_stations,
            sorting_stations=self.sorting_stations,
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
        self._rmf_edge_to_lanes: dict[tuple[str, str], list[int]] = {}
        self._rmf_slowed_lanes: dict[tuple[str, str], tuple[list[int], str, float]] = {}  # (u,v) -> (lane_ids, reason, since_sim)
        self._rmf_mutex_owners: dict[str, str] = {}
        self._fault_blocked_edges: dict[str, set[tuple[str, str]]] = {}  # robot_id -> set((u,v))
        self._sim_start_s: float = 0.0
        self._docking_records: list[dict[str, Any]] = []
        self._last_constraints_payload: str = ""
        # Load per-station docking tolerances from unified layout YAML
        self._station_dock_specs: dict[str, dict[str, Any]] = {}
        dock_defs = self.traffic.layout.get("docking_defaults", {})
        for st in self.traffic.layout.get("stations", []):
            stype = str(st.get("type", "waiting"))
            dd = dock_defs.get(stype, {})
            self._station_dock_specs[str(st["id"])] = {
                "x": float(st["x"]),
                "y": float(st["y"]),
                "yaw": float(st.get("yaw", 0.0)),
                "position_tolerance_m": float(st.get("position_tolerance_m", dd.get("position_tolerance_m", 0.08))),
                "angular_tolerance_deg": float(st.get("angular_tolerance_deg", dd.get("angular_tolerance_deg", 4.5))),
            }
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
                    "rmf_confirmed_route": [],
                    "graph_preview_route": [],
                    "mission_leg_id": "",
                    "mission_route_seq": 0,
                    "mission_route_source": "none",
                    "rmf_itinerary": [],
                    "rmf_itinerary_seq": 0,
                    "rmf_plan_id": -1,
                    "rmf_itinerary_version": -1,
                    "nav2_path": [],
                    "nav2_path_seq": 0,
                    "nav2_local_path": [],
                    "nav2_local_path_seq": 0,
                    "target_xy": None,
                    "is_vacating": False,
                    "idle_reason": "NO_ELIGIBLE_TASK",
                    "idle_reason_detail": "Initialized at standby bay",
                    "blocking_resource": "",
                    "blocking_robot": "",
                    "negotiation_state": "NONE",
                    "replan_count": 0,
                    "last_replan_reason": "",
                    "loaded_distance_m": 0.0,
                    "empty_distance_m": 0.0,
                    "utilization_pct": 0.0,
                    "nav2_goals_sent": 0,
                    "nav2_goals_cancelled": 0,
                    "unnecessary_stops_count": 0,
                    "operator_assist_required": False,
                    "operator_assist_reason": "",
                    "docking_state": "IDLE",
                    "docking_station": "",
                    "docking_verified": False,
                    "docking_x_err_m": None,
                    "docking_y_err_m": None,
                    "docking_pos_err_m": None,
                    "docking_yaw_err_deg": None,
                    "docking_fail_reason": "",
                    "global_planner": self.global_planner_label,
                    "autonomous_plan_wps": [],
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
            self.create_subscription(
                NavPath,
                f"/{rid}/optimal_trajectory",
                lambda msg, r_id=rid: self._on_nav2_local_plan(r_id, msg),
                5,
            )
            if self.enable_rmf:
                self.create_subscription(
                    String,
                    f"/{rid}/corridor_plan_meta",
                    lambda msg, r_id=rid: self._on_corridor_plan_meta(r_id, msg),
                    5,
                )

        # Open-RMF Native Integration & Observability Metrics (ONLY active when enable_rmf=True!)
        self.rmf_adapter: Any = None
        self.rmf_easy_fleet: Any = None
        self.rmf_adapter_active: bool = False
        self.rmf_participants: list[str] = []
        self.rmf_itinerary_updates: int = 0
        self.rmf_negotiations_triggered: int = 0
        self.rmf_negotiations_concluded: int = 0
        self.rmf_bids_received: int = 0
        self.rmf_tasks_dispatched: int = 0
        self.rmf_api_req_pub: Any = None
        self.corridor_constraints_pub: Any = None

        rmf_tl_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=50,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        if self.enable_rmf:
            # Open-RMF Task API Publisher/Subscriber (TRANSIENT_LOCAL QoS required by rmf_task_dispatcher!)
            self.rmf_api_req_pub = self.create_publisher(ApiRequest, "/task_api_requests", rmf_tl_qos)
            self.create_subscription(ApiResponse, "/task_api_responses", self._on_rmf_api_response, rmf_tl_qos)
            self.create_subscription(Participants, "/rmf_traffic/participants", self._on_rmf_participants, rmf_tl_qos)
            self.create_subscription(ItinerarySet, "/rmf_traffic/itinerary_set", self._on_rmf_itinerary, 50)
            self.create_subscription(ItineraryExtend, "/rmf_traffic/itinerary_extend", self._on_rmf_itinerary_extend, 50)
            self.create_subscription(ItineraryReached, "/rmf_traffic/itinerary_reached", self._on_rmf_itinerary_reached, 50)
            self.create_subscription(ItineraryDelay, "/rmf_traffic/itinerary_delay", self._on_rmf_itinerary_delay, 50)
            self.create_subscription(ItineraryClear, "/rmf_traffic/itinerary_clear", self._on_rmf_itinerary_clear, 50)
            self.create_subscription(MutexGroupStates, "/mutex_group_states", self._on_rmf_mutex_states, rmf_tl_qos)
            self.create_subscription(NegotiationNotice, "/rmf_traffic/negotiation_notice", self._on_rmf_neg_notice, 50)
            self.create_subscription(NegotiationConclusion, "/rmf_traffic/negotiation_conclusion", self._on_rmf_neg_done, 50)
            self.create_subscription(BidNotice, "/rmf_task/bid_notice", self._on_rmf_bid_notice, 50)
            self.create_subscription(DispatchCommand, "/rmf_task/dispatch_request", self._on_rmf_dispatch_cmd, 50)
            self.corridor_constraints_pub = self.create_publisher(String, "/fleet/corridor_constraints", rmf_tl_qos)
            self._init_rmf_easy_adapter()

        # Fleet Telemetry, Traffic, Heartbeat, Safety, & WMS Publishers/Subscribers
        self.fleet_json_pub = self.create_publisher(String, "/fleet/state_json", 10)
        self.traffic_pub = self.create_publisher(TrafficState, "/fleet/traffic_state", 10)
        self.heartbeat_pub = self.create_publisher(String, "/fleet/heartbeat", 10)
        self.safety_stop_pub = self.create_publisher(String, "/fleet/safety_stop", 10)
        self.wms_cfg_pub = self.create_publisher(String, "/wms/config", 10)

        self.create_subscription(RobotTelemetry, "/fleet/robot_telemetry", self._on_telemetry, 50)
        self.create_subscription(String, "/fleet/robot_obstacle_status", self._on_robot_obstacle_status, 20)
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
                # Phase 7.7 P0: Tighter max_delay (8s) so native Open-RMF detects slowed/stalled
                # robots early and triggers proactive space-time traffic replanning/negotiation.
                fc.max_delay = timedelta(seconds=8.0)
            except Exception:
                pass

            # Build (u_name, v_name) -> RMF lane indices lookup for coordinated blocked-aisle speed limiting
            try:
                g = fc.graph
                self._rmf_edge_to_lanes.clear()
                for li in range(g.num_lanes):
                    ln = g.get_lane(li)
                    u_name = str(g.get_waypoint(ln.entry.waypoint_index).waypoint_name)
                    v_name = str(g.get_waypoint(ln.exit.waypoint_index).waypoint_name)
                    if u_name and v_name:
                        self._rmf_edge_to_lanes.setdefault((u_name, v_name), []).append(int(li))
            except Exception as exc:
                self.get_logger().warning(f"Failed indexing RMF graph lanes: {exc}")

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
                was_holding = m.hold_requested
                m.nav_exec = exec_handle
                m.nav_dest_name = new_dest
                m.nav_dest_xyyaw = (float(pos[0]), float(pos[1]), float(pos[2]))
                m.current_activity = exec_handle.identifier
                m.hold_requested = False

                # Phase 7.8 P0: Preserve active continuous NavigateThroughPoses goal if Open-RMF
                # simply advanced to the next waypoint along our ALREADY-FLYING continuous segment!
                keep_continuous = (
                    self.navigation_mode == "corridor_continuous"
                    and not was_holding
                    and bool(m.cont_segment_key)
                    and bool(m.cont_segment_wps)
                    and new_dest in m.cont_segment_wps
                    and (not m.target_wp or m.cont_segment_end_wp == m.target_wp or m.cont_segment_end_wp in m.route_preview)
                )
                if not keep_continuous:
                    m.nav_cmd_sent_key = ""
                    m.cont_segment_key = ""
                    m.cont_segment_wps = []
                    m.cont_segment_end_wp = ""

                # Phase 7.6 P0 Navigation Audit logging: link robot, mission, goal, and RMF itinerary version.
                # Exclude legitimate active task pickup/dropoff/charger targets and the bay the robot is already departing from.
                mission_ref = m.active_task_id or m.charge_mission_id or m.wait_mission_id or "idle"
                mission_dest = m.target_wp or m.vacating_to_wp or ""
                allowed_terminals: set[str] = {
                    d for d in (mission_dest, m.assigned_charger, m.current_wp, m.docking_station) if d
                }
                atask = self.task_engine.tasks.get(m.active_task_id) if m.active_task_id else None
                if atask:
                    allowed_terminals.update({atask.pickup_station, atask.dropoff_station})
                rx_now = float(m.telemetry.get("x", 0.0))
                ry_now = float(m.telemetry.get("y", 0.0))
                already_inside = math.hypot(float(pos[0]) - rx_now, float(pos[1]) - ry_now) < 1.20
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
                m.cont_segment_key = ""
                m.cont_segment_wps = []
                m.cont_segment_end_wp = ""
                m.hold_requested = True
                # Instant 0-ms traffic yield brake so continuous Nav2 goals never coast into crossings!
                if m.telemetry.get("state") == "NAVIGATING":
                    self._send_agent_cmd(rid, {"action": "hold_traffic"})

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
                m.cont_segment_key = ""
                m.cont_segment_wps = []
                m.cont_segment_end_wp = ""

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
            m_it = self.missions[rid]
            plan_id = int(msg.plan)
            it_ver = int(msg.itinerary_version)
            # Enforce monotonic itinerary ordering per plan (ignore out-of-order older messages!)
            if m_it.rmf_plan_id == plan_id and it_ver < m_it.rmf_itinerary_version:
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
            prev_plan = m_it.rmf_plan_id
            m_it.rmf_plan_id = plan_id
            m_it.rmf_itinerary_version = it_ver
            m_it.rmf_itinerary_xy = pts
            m_it.rmf_itinerary_seq += 1
            if m_it.nav_exec is not None and m_it.rmf_itinerary_seq > 1:
                in_neg = any(rid in s for s in self._active_neg_by_version.values())
                if in_neg:
                    m_it.replan_count += 1
                    m_it.last_replan_reason = "RMF_NEGOTIATION"
                    self._log_event(
                        "INFO",
                        "NAV_AUDIT",
                        f"[RMF_REPLAN] {rid} mission={m_it.active_task_id or m_it.charge_mission_id or 'idle'} "
                        f"target={m_it.target_wp or '-'} nav_goal={m_it.nav_dest_name or '-'} "
                        f"plan={plan_id} ver={it_ver} cause=rmf_negotiation",
                        robot_id=rid,
                        task_id=m_it.active_task_id,
                    )
                elif prev_plan >= 0 and plan_id != prev_plan:
                    m_it.replan_count += 1
                    if not m_it.last_replan_reason:
                        m_it.last_replan_reason = "RMF_PLAN_UPDATE"

    def _on_rmf_itinerary_extend(self, msg: ItineraryExtend) -> None:
        with self._lock:
            rid = self._rmf_participant_id_to_robot.get(int(msg.participant))
            if not rid or rid not in self.missions:
                return
            m_it = self.missions[rid]
            it_ver = int(msg.itinerary_version)
            if it_ver <= m_it.rmf_itinerary_version:
                return
            pts = list(m_it.rmf_itinerary_xy)
            for route in msg.routes:
                for wp in route.trajectory.waypoints:
                    px = round(float(wp.position[0]), 3)
                    py = round(float(wp.position[1]), 3)
                    if not pts or math.hypot(px - pts[-1][0], py - pts[-1][1]) >= 0.08:
                        pts.append([px, py])
            if len(pts) > 140:
                step = max(1, len(pts) // 140)
                pts = pts[::step] + [pts[-1]]
            m_it.rmf_itinerary_version = it_ver
            m_it.rmf_itinerary_xy = pts
            m_it.rmf_itinerary_seq += 1

    def _on_rmf_itinerary_reached(self, msg: ItineraryReached) -> None:
        with self._lock:
            rid = self._rmf_participant_id_to_robot.get(int(msg.participant))
            if not rid or rid not in self.missions:
                return
            m_it = self.missions[rid]
            if int(msg.plan) == m_it.rmf_plan_id:
                # Trigger lightweight route re-trim on checkpoint progress
                m_it.mission_route_cache_key = ()

    def _on_rmf_itinerary_delay(self, msg: ItineraryDelay) -> None:
        with self._lock:
            rid = self._rmf_participant_id_to_robot.get(int(msg.participant))
            if not rid or rid not in self.missions:
                return
            delay_s = float(msg.delay) * 1e-9
            if delay_s >= 3.0:
                m = self.missions[rid]
                if m.negotiation_state == "NONE":
                    m.negotiation_state = "DELAYED"

    def _on_rmf_itinerary_clear(self, msg: ItineraryClear) -> None:
        with self._lock:
            rid = self._rmf_participant_id_to_robot.get(int(msg.participant))
            if rid and rid in self.missions:
                m = self.missions[rid]
                m.rmf_itinerary_xy = []
                m.rmf_plan_id = -1
                m.rmf_itinerary_version = -1
                m.rmf_itinerary_seq += 1

    def _on_corridor_plan_meta(self, rid: str, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        with self._lock:
            m = self.missions.get(rid)
            if not m:
                return
            wps = [str(w) for w in data.get("waypoints", [])]
            pver = int(data.get("plan_version", m.autonomous_plan_version))
            aligned = bool(data.get("strategic_aligned", True))
            reason = str(data.get("replan_reason", ""))
            m.autonomous_plan_wps = wps
            m.autonomous_plan_version = pver
            m.autonomous_strategic_aligned = aligned
            m.autonomous_replan_reason = reason
            m.telemetry["autonomous_plan_wps"] = wps
            m.telemetry["autonomous_plan_version"] = pver
            m.telemetry["autonomous_strategic_aligned"] = aligned
            m.telemetry["global_planner"] = str(data.get("planner", "CorridorGraphPlanner"))
            # Coherent Global Plan (Phase 7.8.2 P0): ONLY request Open-RMF replan when a REAL
            # corridor blockage exists and invalidated RMF's strategic corridor (8.0s cooldown;
            # NEVER interrupt MPPI or cancel Nav2 goals during normal periodic refreshes!).
            now_sim = self._now_sim()
            if (
                not aligned
                and bool(self.corridors.blockages)
                and reason == "blockage_or_deviation_replan"
                and m.nav_exec is not None
                and m.easy_handle is not None
                and (now_sim - m._last_strategic_sync_sim_s) >= 8.0
            ):
                m._last_strategic_sync_sim_s = now_sim
                m.replan_count += 1
                m.last_replan_reason = "AUTONOMOUS_CORRIDOR_SYNC"
                try:
                    m.easy_handle.more().replan()
                except Exception:
                    pass

    def _publish_corridor_constraints(self, force: bool = False) -> None:
        """
        Publish live dynamic corridor constraints (blocked edges, narrow-aisle mutex owners,
        and stable per-leg RMF-accepted strategic corridor routes) to `/fleet/corridor_constraints`
        so EVERY robot's autonomous C++ CorridorGraphPlanner stays coherent with Open-RMF!
        """
        if not self.enable_rmf or self.corridor_constraints_pub is None:
            return
        blocked = self.corridors.get_all_blocked_directed_edges()
        narrow_owners = {
            k: v for k, v in self._rmf_mutex_owners.items() if k.startswith("large_narrow") or "narrow" in k
        }
        strategic_routes: dict[str, list[str]] = {}
        for rid, m in self.missions.items():
            if m.target_wp and (m.active_task_id or m.vacating_to_wp or m.nav_exec is not None):
                # Capture full un-shrunk strategic route once per mission leg (or when RMF plan changes)
                # so prefix trimming NEVER causes false strategic_version churn!
                leg_key = f"{m.mission_leg_id}:{m.rmf_plan_id}:{len(blocked)}"
                if m.leg_strategic_leg_id != leg_key and len(m.route_preview) >= 2:
                    m.leg_strategic_leg_id = leg_key
                    m.leg_strategic_route_wps = list(m.route_preview)
                if len(m.leg_strategic_route_wps) >= 2:
                    strategic_routes[rid] = list(m.leg_strategic_route_wps)
            else:
                m.leg_strategic_leg_id = ""
                m.leg_strategic_route_wps = []
        payload = json.dumps(
            {
                "blocked_edges": blocked,
                "narrow_mutex_owners": narrow_owners,
                "strategic_routes": strategic_routes,
            },
            separators=(",", ":"),
        )
        if not force and payload == self._last_constraints_payload:
            return
        self._last_constraints_payload = payload
        msg = String()
        msg.data = payload
        self.corridor_constraints_pub.publish(msg)

    def _on_rmf_mutex_states(self, msg: MutexGroupStates) -> None:
        """Synchronize live native Open-RMF mutex_group_supervisor locks into TrafficCoordinator."""
        with self._lock:
            owners: dict[str, str] = {}
            for asgn in msg.assignments:
                group = str(asgn.group)
                cid = int(asgn.claimant)
                # Ignore released / unowned RMF mutex sentinel (uint64_t(-1) == 18446744073709551615)
                if not group or cid >= (1 << 62):
                    continue
                owner = self._rmf_participant_id_to_robot.get(cid, f"rmf_p{cid}")
                owners[group] = owner
            self._rmf_mutex_owners = owners
            self.traffic.mutex_owners = dict(owners)
            self._publish_corridor_constraints()

    def _on_robot_obstacle_status(self, msg: String) -> None:
        """
        Sensor-driven LiDAR blockage feedback from `amr_robot_agent` (ZERO ground-truth obstacle input!).
        Distinguishes temporary dynamic avoidance (pedestrian/AMR yield) from a persistent blocked aisle
        and coordinates global Open-RMF rerouting via `limit_lane_speeds()`.
        """
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        rid = str(data.get("robot_id", ""))
        if not rid or rid not in self.missions:
            return
        with self._lock:
            m = self.missions[rid]
            blocked = bool(data.get("blocked", False))
            dur_s = float(data.get("front_blocked_s", 0.0))
            min_front = float(data.get("min_front_range_m", 10.0))
            m.lidar_blocked_s = dur_s if blocked else 0.0
            m.lidar_min_front_m = min_front
            if "lidar_sector_min_m" in data and isinstance(data["lidar_sector_min_m"], list) and len(data["lidar_sector_min_m"]) == 8:
                m.lidar_sector_min_m = [float(v) for v in data["lidar_sector_min_m"]]
            if "min_rear_range_m" in data:
                m.min_rear_range_m = float(data["min_rear_range_m"])
            if "nav2_goals_sent" in data:
                m.nav2_goals_sent = int(data["nav2_goals_sent"])
                m.telemetry["nav2_goals_sent"] = m.nav2_goals_sent
            if "nav2_goals_cancelled" in data:
                m.nav2_goals_cancelled = int(data["nav2_goals_cancelled"])
                m.telemetry["nav2_goals_cancelled"] = m.nav2_goals_cancelled
            if "unnecessary_stops_count" in data:
                m.unnecessary_stops_count = int(data["unnecessary_stops_count"])
                m.telemetry["unnecessary_stops_count"] = m.unnecessary_stops_count
            if "docking_state" in data:
                m.docking_state = str(data.get("docking_state", "IDLE"))
                m.docking_station = str(data.get("docking_station", ""))
                m.docking_verified = bool(data.get("docking_verified", False))
                m.docking_x_err_m = data.get("docking_x_err_m")
                m.docking_y_err_m = data.get("docking_y_err_m")
                m.docking_pos_err_m = data.get("docking_pos_err_m")
                m.docking_yaw_err_deg = data.get("docking_yaw_err_deg")
                m.docking_max_reverse_cross_m = float(data.get("max_reverse_cross_track_m", m.docking_max_reverse_cross_m))
                m.docking_max_reverse_yaw_deg = float(data.get("max_reverse_yaw_err_deg", m.docking_max_reverse_yaw_deg))
                m.docking_fail_reason = str(data.get("docking_fail_reason", ""))
                m.telemetry["docking_state"] = m.docking_state
                m.telemetry["docking_station"] = m.docking_station
                m.telemetry["docking_verified"] = m.docking_verified
                m.telemetry["docking_x_err_m"] = m.docking_x_err_m
                m.telemetry["docking_y_err_m"] = m.docking_y_err_m
                m.telemetry["docking_pos_err_m"] = m.docking_pos_err_m
                m.telemetry["docking_yaw_err_deg"] = m.docking_yaw_err_deg
                m.telemetry["max_reverse_cross_track_m"] = round(m.docking_max_reverse_cross_m, 4)
                m.telemetry["max_reverse_yaw_err_deg"] = round(m.docking_max_reverse_yaw_deg, 2)
                m.telemetry["docking_fail_reason"] = m.docking_fail_reason
            if not blocked or dur_s < 5.0:
                return
            # In AGV baseline mode, do NOT perform intelligent global aisle rerouting (demonstrates AMR advantage!)
            if self.task_engine.coordination_mode == "agv_baseline":
                return
            now_sim = self._now_sim()
            if (now_sim - m._last_lidar_block_replan_s) < 12.0:
                return
            if not m.nav_dest_name or m.nav_exec is None:
                return
            rx, ry = float(m.telemetry.get("x", 0.0)), float(m.telemetry.get("y", 0.0))
            ryaw = float(m.telemetry.get("yaw", 0.0))
            # Check if another AMR is directly ahead (< 2.0m in front cone) — if so, it's ROBOT_TRAFFIC, not a barricade!
            for other_id, om in self.missions.items():
                if other_id == rid:
                    continue
                ox, oy = float(om.telemetry.get("x", 0.0)), float(om.telemetry.get("y", 0.0))
                d_other = math.hypot(ox - rx, oy - ry)
                if d_other < 2.1:
                    ang = math.atan2(oy - ry, ox - rx)
                    rel = abs(math.atan2(math.sin(ang - ryaw), math.cos(ang - ryaw)))
                    if rel < 0.9:
                        return
            # Identify the physically blocked corridor lane ahead (never block terminal station spurs!)
            lane = self.traffic.find_lane_containing_point(rx, ry, target_wp=m.nav_dest_name, max_dist_m=1.8)
            if not lane:
                return
            u, v = lane
            if u in self._terminal_station_names or v in self._terminal_station_names:
                return
            # Coordinate dynamic TEMPORARY_OBSTACLE blockage (auto-reopens via CLEARING -> CLEAR when gone!)
            m._last_lidar_block_replan_s = now_sim
            if self._set_corridor_blocked(
                u,
                v,
                True,
                reason=f"LIDAR_OBSTRUCTION({rid},d={min_front:.2f}m)",
                bidirectional=True,
                blockage_state=BLOCK_TEMPORARY,
                owner_robot=rid,
            ):
                m.replan_count += 1
                m.last_replan_reason = f"BLOCKED_AISLE_LIDAR({u}<->{v})"
                m.negotiation_state = "REROUTING"
                self._log_event(
                    "WARN",
                    "AMR_REPLAN",
                    f"[AMR_REPLAN] {rid} LiDAR detected sustained blockage ({dur_s:.1f}s, {min_front:.2f}m) "
                    f"on corridor {u}<->{v} -> TEMPORARY_OBSTACLE + Open-RMF global reroute",
                    robot_id=rid,
                    task_id=m.active_task_id,
                )
                self._trigger_replan_affected(reason=f"BLOCKED_AISLE({u}<->{v})", blocked_edge=(u, v), force_robot=rid)

    def _set_corridor_blocked(
        self,
        u: str,
        v: str,
        blocked: bool,
        reason: str = "",
        bidirectional: bool = True,
        blockage_state: str = BLOCK_OPERATOR,
        owner_robot: str = "",
        ttl_override_s: float | None = None,
        is_traffic_hint: bool = False,
    ) -> bool:
        """
        Coordinate corridor blockage globally across CorridorNetworkManager (6-state lifecycle),
        Open-RMF (`limit_lane_speeds` -> 0.02 m/s / `remove_speed_limits`), TrafficCoordinator,
        and `/fleet/corridor_constraints` (hard exclusion in every robot's CorridorGraphPlanner).
        """
        if u not in self.traffic.waypoints or v not in self.traffic.waypoints:
            return False
        if not self.traffic.graph.has_edge(u, v) and not self.traffic.graph.has_edge(v, u):
            return False
        now_sim = self._now_sim()
        if blocked:
            rec = self.corridors.report_blockage(
                u,
                v,
                state=blockage_state,
                reason=reason,
                now_sim=now_sim,
                owner_robot=owner_robot,
                bidirectional=bidirectional,
                ttl_override_s=ttl_override_s,
                is_traffic_hint=is_traffic_hint,
            )
            if rec is None:
                return False
        else:
            self.corridors.clear_blockage(u, v, bidirectional=bidirectional)

        self.traffic.set_edge_blocked(u, v, blocked, reason=reason, bidirectional=bidirectional)
        pairs = [(u, v)]
        if bidirectional and self.traffic.graph.has_edge(v, u):
            pairs.append((v, u))

        lane_indices: list[int] = []
        for pu, pv in pairs:
            lane_indices.extend(self._rmf_edge_to_lanes.get((pu, pv), []))
        lane_indices = sorted(set(lane_indices))

        if self.rmf_adapter_active and self.rmf_easy_fleet is not None and lane_indices:
            try:
                import rmf_adapter as adpt

                more = self.rmf_easy_fleet.more()
                if blocked:
                    reqs = [adpt.fleet_update_handle.SpeedLimitRequest(li, 0.02) for li in lane_indices]
                    more.limit_lane_speeds(reqs)
                    self._rmf_slowed_lanes[(u, v)] = (lane_indices, reason, now_sim)
                else:
                    more.remove_speed_limits(lane_indices)
                    self._rmf_slowed_lanes.pop((u, v), None)
                    self._rmf_slowed_lanes.pop((v, u), None)
            except Exception as exc:
                self.get_logger().warning(f"RMF lane speed-limit update failed for {u}<->{v}: {exc}")
        elif not blocked:
            self._rmf_slowed_lanes.pop((u, v), None)
            self._rmf_slowed_lanes.pop((v, u), None)

        # Invalidate route caches (and continuous segment ONLY for robots crossing this edge!)
        for om in self.missions.values():
            om.mission_route_cache_key = ()
            if blocked and om.cont_segment_wps and (u in om.cont_segment_wps and v in om.cont_segment_wps):
                om.cont_segment_key = ""
                om.cont_segment_wps = []
                om.cont_segment_end_wp = ""
                om.nav_cmd_sent_key = ""
        self._publish_corridor_constraints(force=True)
        return True

    def _trigger_replan_affected(
        self, reason: str, blocked_edge: tuple[str, str] | None = None, force_robot: str = ""
    ) -> None:
        """
        Surgically replan ONLY robots whose active route/goal uses `blocked_edge` (or `force_robot`),
        preventing unnecessary global pause/negotiation storms on unaffected highways!
        """
        bu, bv = blocked_edge if blocked_edge else ("", "")
        for rid, om in self.missions.items():
            if om.easy_handle is None or not (om.nav_exec is not None or om.active_task_id):
                continue
            affected = (rid == force_robot) or (blocked_edge is None)
            if not affected and blocked_edge is not None:
                if om.nav_dest_name in (bu, bv):
                    affected = True
                elif bu in om.route_preview and bv in om.route_preview:
                    affected = True
            if not affected:
                continue
            try:
                om.nav_cmd_sent_key = ""
                om.cont_segment_key = ""
                om.cont_segment_wps = []
                om.cont_segment_end_wp = ""
                om.easy_handle.more().replan()
                om.replan_count += 1
                om.last_replan_reason = reason
            except Exception:
                pass

    def _set_mission_leg(self, m: RobotMissionState, leg_id: str, target_wp: str) -> None:
        """
        Phase 7.7 P0 Atomic Mission-Leg Switch:
        Whenever a robot starts a new task, transitions pickup -> dropoff, starts charging,
        starts vacating, or goes idle, atomically clear stale RMF itinerary & Nav2 path so
        ZERO segments from an older task/leg can ever contaminate the new RMF Planned Route!
        """
        if m.mission_leg_id == leg_id and m.target_wp == target_wp:
            return
        m.mission_leg_id = leg_id
        m.target_wp = target_wp
        m.rmf_itinerary_xy = []
        m.rmf_plan_id = -1
        m.rmf_itinerary_version = -1
        m.rmf_itinerary_seq += 1
        m.rmf_confirmed_route_xy = []
        m.graph_preview_route_xy = []
        m.mission_route_xy = []
        m.mission_route_source = "none"
        m.mission_route_cache_key = ()
        m.mission_route_seq += 1
        m.route_preview = []
        m.nav2_path_xy = []
        m.nav2_path_seq += 1
        m.cont_segment_key = ""
        m.cont_segment_wps = []
        m.cont_segment_end_wp = ""
        if target_wp:
            self._refresh_mission_route(m)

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
                if not self.enable_rmf:
                    return
                # Phase 7.7/7.8 P1: Distinguish local avoidance vs full corridor blockage (ZERO rogue Nav2 aisle detours!).
                # In continuous corridor mode, compare against the actual continuous segment destination
                # (NOT an intermediate waypoint) so multi-aisle NavigateThroughPoses paths never false-trigger!
                if (
                    len(pts) >= 4
                    and m.nav_exec is not None
                    and m.nav_dest_xyyaw is not None
                    and m.nav_dest_name
                    and self.task_engine.coordination_mode != "agv_baseline"
                ):
                    rx = float(m.telemetry.get("x", 0.0))
                    ry = float(m.telemetry.get("y", 0.0))
                    if self.navigation_mode == "corridor_continuous" and m.cont_segment_end_wp in self.traffic.waypoints:
                        seg_end = self.traffic.waypoints[m.cont_segment_end_wp]
                        gx, gy = seg_end.x, seg_end.y
                        expected_d = (
                            self.traffic.route_distance(m.cont_segment_wps)
                            if len(m.cont_segment_wps) >= 2
                            else math.hypot(gx - rx, gy - ry)
                        )
                    else:
                        gx, gy, _ = m.nav_dest_xyyaw
                        expected_d = math.hypot(gx - rx, gy - ry)
                    plan_len = sum(
                        math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
                        for i in range(len(pts) - 1)
                    )
                    now_sim = self._now_sim()
                    # Verify this Nav2 plan actually targets the active goal (not a stale pre-replan path)
                    goal_matches = math.hypot(pts[-1][0] - gx, pts[-1][1] - gy) <= 0.90
                    robot_slowed = abs(float(m.telemetry.get("linear_vel", 0.0))) < 0.15 or m.lidar_blocked_s >= 1.5
                    if (
                        goal_matches
                        and robot_slowed
                        and 1.2 <= expected_d <= 24.0
                        and plan_len > max(expected_d * 2.4, expected_d + 9.0)
                        and (now_sim - m._last_lidar_block_replan_s) >= 10.0
                    ):
                        lane = self.traffic.find_lane_containing_point(rx, ry, target_wp=m.nav_dest_name, max_dist_m=1.8)
                        if (
                            lane
                            and lane[0] not in self._terminal_station_names
                            and lane[1] not in self._terminal_station_names
                            and lane not in self.traffic.blocked_edges
                        ):
                            m._last_lidar_block_replan_s = now_sim
                            u, v = lane
                            if self._set_corridor_blocked(
                                u,
                                v,
                                True,
                                reason=f"NAV2_LIDAR_BLOCKED({robot_id},plan={plan_len:.1f}m/exp={expected_d:.1f}m)",
                                bidirectional=True,
                                blockage_state=BLOCK_TEMPORARY,
                                owner_robot=robot_id,
                            ):
                                m.replan_count += 1
                                m.last_replan_reason = f"BLOCKED_AISLE_COSTMAP({u}<->{v})"
                                m.negotiation_state = "REROUTING"
                                self._log_event(
                                    "WARN",
                                    "AMR_REPLAN",
                                    f"[AMR_REPLAN] {robot_id} Nav2 costmap detected blocked corridor {u}<->{v} "
                                    f"(plan={plan_len:.1f}m vs exp={expected_d:.1f}m) -> TEMPORARY_OBSTACLE + Open-RMF reroute",
                                    robot_id=robot_id,
                                    task_id=m.active_task_id,
                                )
                                self._trigger_replan_affected(reason=f"BLOCKED_AISLE({u}<->{v})", blocked_edge=(u, v), force_robot=robot_id)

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
                            am.vacating_to_wp = ""
                            am.vacating_rmf_task_id = ""
                            am.wait_mission_id = ""
                            am.waiting_for_free_wait_bay = False
                            self._set_mission_leg(am, f"{wms_tid}:TO_PICKUP:{task.pickup_station}", task.pickup_station)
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
        Build & cache the atomic, loop-free remaining mission-leg route to `m.target_wp` (Phase 7.7 P0).
        Separates confirmed Open-RMF itinerary from unconfirmed directed-graph preview and trims
        passed segments continuously without leaking stale routes across legs or tasks.
        """
        dest_wp = m.target_wp
        if not dest_wp or dest_wp not in self.traffic.waypoints:
            if m.mission_route_xy or m.rmf_confirmed_route_xy or m.graph_preview_route_xy:
                m.mission_route_xy = []
                m.rmf_confirmed_route_xy = []
                m.graph_preview_route_xy = []
                m.mission_route_source = "none"
                m.mission_route_seq += 1
                m.route_preview = []
                m.mission_route_cache_key = ()
            return

        blocked_key = (
            tuple(sorted(self.traffic.blocked_zones.keys())),
            tuple(sorted(self.traffic.blocked_edges.keys())),
        )
        nav_goal_key = m.nav_dest_name
        rx = float(m.telemetry.get("x", 0.0))
        ry = float(m.telemetry.get("y", 0.0))
        # Quantize pose cell (0.35m) so passed itinerary prefix trims cleanly as robot advances
        pose_cell = (int(round(rx / 0.35)), int(round(ry / 0.35)))
        cache_key = (m.mission_leg_id, m.current_wp, dest_wp, nav_goal_key, m.rmf_itinerary_seq, blocked_key, pose_cell)
        if cache_key == m.mission_route_cache_key and m.mission_route_xy:
            return

        nav_xy = (m.nav_dest_xyyaw[0], m.nav_dest_xyyaw[1]) if m.nav_dest_xyyaw is not None else None
        bundle = build_mission_leg_route_bundle(
            traffic=self.traffic,
            robot_xy=(rx, ry),
            current_wp=m.current_wp,
            mission_dest_wp=dest_wp,
            rmf_itinerary_xy=m.rmf_itinerary_xy,
            nav_dest_xy=nav_xy,
            blocked_edges=set(self.traffic.blocked_edges.keys()),
        )
        m.mission_route_cache_key = cache_key
        m.mission_route_source = bundle.route_source
        m.rmf_confirmed_route_xy = bundle.rmf_confirmed_xy
        m.graph_preview_route_xy = bundle.graph_preview_xy
        if bundle.route_waypoints:
            m.route_preview = bundle.route_waypoints
        elif m.current_wp in self.traffic.waypoints:
            m.route_preview = [m.current_wp, dest_wp]
        if bundle.full_route_xy != m.mission_route_xy:
            m.mission_route_xy = bundle.full_route_xy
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
            now_sim = self._now_sim()
            if self._sim_start_s <= 0.0 and now_sim > 0.05:
                self._sim_start_s = now_sim
            m.last_telemetry_sim_s = now_sim
            m.last_telemetry_wall_s = now_wall
            rx_f, ry_f = float(msg.x), float(msg.y)
            # Track exact loaded vs empty (deadhead) distance & active mission utilization
            if m._prev_pose_xy is not None:
                step = math.hypot(rx_f - m._prev_pose_xy[0], ry_f - m._prev_pose_xy[1])
                if 0.002 <= step < 1.5:
                    if msg.has_payload:
                        m.loaded_distance_m += step
                    else:
                        m.empty_distance_m += step
            m._prev_pose_xy = (rx_f, ry_f)
            if m._last_util_sim_s > 0.0 and now_sim > m._last_util_sim_s:
                dt_u = min(1.0, now_sim - m._last_util_sim_s)
                if m.active_task_id or msg.state in ("NAVIGATING", "PICKING_UP", "DROPPING_OFF", "WAITING_TRAFFIC"):
                    m.active_mission_time_s += dt_u
            m._last_util_sim_s = now_sim
            elapsed_total = max(1.0, now_sim - self._sim_start_s) if self._sim_start_s > 0.0 else 1.0
            util_pct = round(min(100.0, (m.active_mission_time_s / elapsed_total) * 100.0), 1)
            near_wp = self.traffic.nearest_waypoint(rx_f, ry_f)
            m.current_wp = near_wp
            # Clear stale Nav2 path when robot is stationary/idle/charging
            if msg.state in ("IDLE", "CHARGING", "PICKING_UP", "DROPPING_OFF", "SAFE_STOP", "FAULT"):
                if m.nav2_path_xy:
                    m.nav2_path_xy = []
                    m.nav2_path_seq += 1
                if m.nav2_local_path_xy:
                    m.nav2_local_path_xy = []
                    m.nav2_local_path_seq += 1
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
                "mission_leg_id": m.mission_leg_id,
                "mission_route": list(m.mission_route_xy),
                "rmf_confirmed_route": list(m.rmf_confirmed_route_xy),
                "graph_preview_route": list(m.graph_preview_route_xy),
                "mission_route_seq": m.mission_route_seq,
                "mission_route_source": m.mission_route_source,
                "rmf_itinerary": list(m.rmf_itinerary_xy),
                "rmf_itinerary_seq": m.rmf_itinerary_seq,
                "rmf_plan_id": m.rmf_plan_id,
                "rmf_itinerary_version": m.rmf_itinerary_version,
                "nav2_path": list(m.nav2_path_xy),
                "nav2_path_seq": m.nav2_path_seq,
                "nav2_local_path": list(m.nav2_local_path_xy),
                "nav2_local_path_seq": m.nav2_local_path_seq,
                "target_xy": target_xy,
                "is_vacating": bool(m.vacating_to_wp),
                "idle_reason": m.idle_reason,
                "idle_reason_detail": m.idle_reason_detail,
                "blocking_resource": m.blocking_resource,
                "blocking_robot": m.blocking_robot,
                "negotiation_state": m.negotiation_state,
                "replan_count": m.replan_count,
                "last_replan_reason": m.last_replan_reason,
                "loaded_distance_m": round(m.loaded_distance_m, 2),
                "empty_distance_m": round(m.empty_distance_m, 2),
                "utilization_pct": util_pct,
                "nav2_goals_sent": m.nav2_goals_sent,
                "nav2_goals_cancelled": m.nav2_goals_cancelled,
                "unnecessary_stops_count": m.unnecessary_stops_count,
                "operator_assist_required": m.operator_assist_required,
                "operator_assist_reason": m.operator_assist_reason,
                "docking_state": m.docking_state,
                "docking_station": m.docking_station,
                "docking_verified": m.docking_verified,
                "docking_x_err_m": m.docking_x_err_m,
                "docking_y_err_m": m.docking_y_err_m,
                "docking_pos_err_m": m.docking_pos_err_m,
                "docking_yaw_err_deg": m.docking_yaw_err_deg,
                "max_reverse_cross_track_m": round(m.docking_max_reverse_cross_m, 4),
                "max_reverse_yaw_err_deg": round(m.docking_max_reverse_yaw_deg, 2),
                "docking_fail_reason": m.docking_fail_reason,
                "global_planner": self.global_planner_label,
                "autonomous_plan_wps": list(m.autonomous_plan_wps),
                "autonomous_plan_version": m.autonomous_plan_version,
                "autonomous_strategic_aligned": m.autonomous_strategic_aligned,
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
            if is_vacate:
                m.vacating_to_wp = target_wp
                m.wait_mission_id = wait_mission_id
                m.waiting_for_free_wait_bay = False
            self._set_mission_leg(m, f"{category_tag}:{wait_mission_id or req_id}:{target_wp}", target_wp)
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
        m.charge_complete_pending_vacate = False
        m.charge_nav_failed_flag = False
        m.waiting_for_free_wait_bay = False
        self._set_mission_leg(m, f"{ctask.task_id}:TO_CHARGER:{charger}", charger)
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
        self._set_mission_leg(m, "", "")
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

        # Count available eligible robots (idle or vacating, healthy, battery >= low, commissioned, not on direct waypoint)
        eligible_robots = [
            rid
            for rid, m in self.missions.items()
            if not m.active_task_id
            and not (m.target_wp and not m.vacating_to_wp)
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

        # Station capacity=1 guard on BOTH pickup AND dropoff bays backed by unified OBB physical
        # occupancy in StationResourceManager.
        # Phase 7.8.2 P0 (Direct Task Continuation): if an eligible IDLE robot is currently sitting
        # inside a SORTING bay `sid` that NO active task targets, allow that SAME robot to take a
        # new pending order (even if its dropoff happens to be `sid`, since the robot immediately
        # undocks from `sid` to go to INBOUND first!).
        phys_busy_inbounds = {
            sid for sid in self.inbound_stations if self.resources.is_work_station_physically_busy(sid)
        }
        active_dropoffs = {
            t.dropoff_station
            for t in self.task_engine.tasks.values()
            if t.source != "charging"
            and t.status in ("DISPATCHED", "ASSIGNED", "PICKING_UP", "IN_TRANSIT", "DROPPING_OFF")
        }
        idle_eligible_set = set(eligible_robots)
        idle_sorting_occupant: dict[str, str] = {}
        phys_busy_sortings: set[str] = set()
        for sid in self.sorting_stations:
            if self.resources.is_work_station_physically_busy(sid):
                res_obj = self.resources.work_stations.get(sid)
                occ = res_obj.occupied_by if res_obj else ""
                if occ in idle_eligible_set and sid not in active_dropoffs:
                    idle_sorting_occupant[sid] = occ
                else:
                    phys_busy_sortings.add(sid)

        busy_pickups = {
            t.pickup_station
            for t in self.task_engine.tasks.values()
            if t.source != "charging"
            and t.status in ("DISPATCHED", "ASSIGNED", "PICKING_UP")
            and t.phase in ("TO_PICKUP", "PICKING_UP")
        } | phys_busy_inbounds
        busy_dropoffs = active_dropoffs | phys_busy_sortings
        self._last_busy_pickups = set(busy_pickups)
        self._last_busy_dropoffs = set(busy_dropoffs)

        # Build directed-graph route distance helper & live corridor congestion counts
        eligible_robot_views: dict[str, dict[str, Any]] = {}
        for rid in eligible_robots:
            m = self.missions[rid]
            eligible_robot_views[rid] = {
                "battery_pct": float(m.telemetry.get("battery_pct", 100.0)),
                "current_waypoint": m.current_wp,
                "completed_count": m.completed_tasks_count,
            }

        corridor_congestion: dict[str, int] = {}
        for om in self.missions.values():
            if om.active_task_id and om.target_wp:
                corridor_congestion[om.target_wp] = corridor_congestion.get(om.target_wp, 0) + 1

        _dist_cache: dict[tuple[str, str], float] = {}

        def _graph_dist(u: str, v: str) -> float:
            key = (u, v)
            if key in _dist_cache:
                return _dist_cache[key]
            if not u or not v or u not in self.traffic.waypoints or v not in self.traffic.waypoints:
                _dist_cache[key] = -1.0
                return -1.0
            if u == v:
                _dist_cache[key] = 0.0
                return 0.0
            avoid = (set(self.inbound_stations) | set(self.sorting_stations) | set(self.charger_stations) | set(self.waiting_stations)) - {u, v}
            path = self.traffic.plan_route(u, v, avoid_waypoints=avoid)
            if not path or path[-1] != v:
                _dist_cache[key] = -1.0
                return -1.0
            d = self.traffic.route_distance(path)
            _dist_cache[key] = d
            return d

        feasible_pending = [
            t
            for t in self.task_engine.pending_tasks_sorted()
            if t.pickup_station not in busy_pickups and t.dropoff_station not in busy_dropoffs
        ]
        batch = self.task_engine.select_dispatch_batch(
            feasible_tasks=feasible_pending,
            eligible_robots=eligible_robot_views,
            route_distance_fn=_graph_dist,
            charger_stations=self.charger_stations,
            busy_pickups=busy_pickups,
            busy_dropoffs=busy_dropoffs,
            max_dispatch=open_slots,
            now_s=now_sim,
            corridor_congestion=corridor_congestion,
        )

        for task, rec_rid, alloc_info in batch:
            if open_slots <= 0:
                break
            if task.pickup_station in busy_pickups or task.dropoff_station in busy_dropoffs:
                continue

            req_id = f"wms-{task.task_id}-{int(time.time()*1000)}"
            task.rmf_request_id = req_id
            task.status = "DISPATCHED"
            task.started_time = now_sim
            self._req_to_wms_task[req_id] = task.task_id

            compose_desc = {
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
            }

            # In `agv_baseline` mode, dispatch directly to the static round-robin robot via Open-RMF
            # direct request (still using full Open-RMF traffic schedule & Nav2 safety!).
            # In `amr_intelligent` mode, use Open-RMF `rmf_task_dispatcher` bidding whenever all
            # commissioned idle robots are battery-feasible for this task; if any commissioned idle
            # robot would fail the conservative battery safety margin for this long trip (e.g. 26% SOC
            # on a cross-warehouse order), award directly to our multi-factor winner `rec_rid` so a
            # borderline-battery robot NEVER steals an infeasible task!
            loaded_d = _graph_dist(task.pickup_station, task.dropoff_station)
            chg_ds = [_graph_dist(task.dropoff_station, cid) for cid in self.charger_stations]
            valid_chg_d = min([d for d in chg_ds if d > 0.0], default=15.0)
            has_infeasible_bidder = False
            if self.task_engine.coordination_mode == "amr_intelligent" and loaded_d > 0.0:
                for cand_rid, cand_view in eligible_robot_views.items():
                    if cand_rid == rec_rid:
                        continue
                    cd = _graph_dist(str(cand_view.get("current_waypoint", "")), task.pickup_station)
                    if cd >= 0.0:
                        req_b = (cd + loaded_d + valid_chg_d) * 0.25 + 5.0
                        if (float(cand_view.get("battery_pct", 100.0)) - req_b) < self.crit_bat_pct:
                            has_infeasible_bidder = True
                            break

            # Phase 7.8.2 P0 (Direct Task Continuation):
            # If the pending task's dropoff bay currently holds an IDLE eligible robot, award it
            # directly to THAT robot so it undocks immediately toward NEXT INBOUND without going to WAIT!
            # Also, if our chosen robot is currently mid-vacate to WAIT_*, preempt the vacate task
            # cleanly so it goes straight to NEXT INBOUND instead of finishing a detour to WAIT!
            forced_direct_for_self_bay = False
            if task.dropoff_station in idle_sorting_occupant:
                occ_rid = idle_sorting_occupant[task.dropoff_station]
                if occ_rid in self.missions and self.missions[occ_rid].easy_handle is not None:
                    rec_rid = occ_rid
                    forced_direct_for_self_bay = True

            rec_is_vacating = bool(
                rec_rid in self.missions and self.missions[rec_rid].vacating_rmf_task_id
            )
            use_direct_for_mode = (
                (
                    self.task_engine.coordination_mode == "agv_baseline"
                    or has_infeasible_bidder
                    or forced_direct_for_self_bay
                    or rec_is_vacating
                )
                and rec_rid in self.missions
                and self.missions[rec_rid].easy_handle is not None
            )
            if use_direct_for_mode:
                rec_m = self.missions[rec_rid]
                if rec_m.vacating_rmf_task_id:
                    self._publish_rmf_cancel_task(rec_m.vacating_rmf_task_id, ["direct_continuation_preempt"])
                if rec_m.vacating_to_wp:
                    self.resources.release_wait_reservation(
                        rec_m.vacating_to_wp,
                        rec_rid,
                        now_sim,
                        mission_id=rec_m.wait_mission_id,
                        robots=self._build_robot_resource_views(),
                    )
                    rec_m.vacating_to_wp = ""
                    rec_m.vacating_rmf_task_id = ""
                    rec_m.wait_mission_id = ""
                    rec_m.waiting_for_free_wait_bay = False
                direct_json = {
                    "category": "compose",
                    "description": compose_desc,
                    "unix_millis_earliest_start_time": 0,
                }

                def _on_agv_direct(resp_d: Any, tid_ref: str = task.task_id, r_ref: str = rec_rid) -> None:
                    with self._lock:
                        t_obj = self.task_engine.tasks.get(tid_ref)
                        if not t_obj:
                            return
                        if isinstance(resp_d, dict) and resp_d.get("success"):
                            rmf_tid = str(resp_d.get("state", {}).get("booking", {}).get("id", ""))
                            if rmf_tid:
                                t_obj.rmf_task_id = rmf_tid
                                self._rmf_to_wms_task[rmf_tid] = tid_ref
                            t_obj.assigned_robot = r_ref
                            t_obj.status = "ASSIGNED"
                            t_obj.phase = "TO_PICKUP"
                            rm = self.missions.get(r_ref)
                            if rm and not rm.active_task_id:
                                rm.active_task_id = tid_ref
                                rm.vacating_to_wp = ""
                                rm.vacating_rmf_task_id = ""
                                rm.wait_mission_id = ""
                                self._set_mission_leg(rm, f"{tid_ref}:TO_PICKUP:{t_obj.pickup_station}", t_obj.pickup_station)
                        elif t_obj.status == "DISPATCHED":
                            t_obj.status = "PENDING"
                            t_obj.started_time = 0.0
                            t_obj.rmf_request_id = ""

                rec_m.easy_handle.more().submit_direct_request(direct_json, req_id, _on_agv_direct)
            else:
                rmf_req = ApiRequest()
                rmf_req.request_id = req_id
                rmf_req.json_msg = json.dumps({
                    "type": "dispatch_task_request",
                    "request": {
                        "category": "compose",
                        "description": compose_desc,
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
                f"[ALLOC_AUDIT] Submitted {task.task_id} ({task.parcel_id}) {task.pickup_station}->{task.dropoff_station} "
                f"(P{task.priority}, mode={alloc_info.get('mode')}, rec={rec_rid}, "
                f"deadhead={alloc_info.get('deadhead_m', '-')}m, bat_margin={alloc_info.get('battery_margin_pct', '-')}%)",
                robot_id=rec_rid,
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
        # Phase 7.8.2 P0 (Direct Task Continuation):
        # Only ACTIVE tasks belonging to OTHER robots urgently need a bay vacated!
        # NEVER put `PENDING` orders into `urgent_targeted_bays` — otherwise a robot finishing
        # dropoff is immediately forced to `WAIT_*` at t=0.0s before Open-RMF awards the next order!
        urgent_targeted_bays = {
            t.pickup_station
            for t in self.task_engine.tasks.values()
            if t.source != "charging" and t.status in ("ASSIGNED", "PICKING_UP")
        } | {
            t.dropoff_station
            for t in self.task_engine.tasks.values()
            if t.source != "charging"
            and t.status in ("ASSIGNED", "PICKING_UP", "IN_TRANSIT", "DROPPING_OFF")
        }
        has_waiting_wms_work = any(
            t.source != "charging" and t.status in ("PENDING", "DISPATCHED")
            for t in self.task_engine.tasks.values()
        )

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
                bay_needed_urgently = m.current_wp in urgent_targeted_bays
                # If pending/dispatched WMS tasks are waiting and no other active robot needs this
                # bay right now, give Open-RMF a clean 7.0s direct-continuation window to award
                # `SORTING -> UNDOCKING -> NEXT INBOUND` directly without any detour to WAIT!
                grace_s = 7.0 if has_waiting_wms_work else 2.5
                if not bay_needed_urgently and idle_elapsed < grace_s:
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
                        self._set_mission_leg(m, "", "")
                # Protect faulted/stopped robot's occupied corridor lane in Open-RMF so other AMRs route around it!
                if (
                    rid not in self._fault_blocked_edges
                    and self.task_engine.coordination_mode != "agv_baseline"
                    and not self.fleet_stopped
                ):
                    fx, fy = robot_poses[rid]
                    flane = self.traffic.find_lane_containing_point(fx, fy, max_dist_m=1.2)
                    if flane and flane[0] not in self._terminal_station_names and flane[1] not in self._terminal_station_names:
                        if self._set_corridor_blocked(
                            flane[0],
                            flane[1],
                            True,
                            reason=f"FAULTED_ROBOT({rid})",
                            bidirectional=True,
                            blockage_state=BLOCK_ROBOT_FAULT,
                            owner_robot=rid,
                        ):
                            self._fault_blocked_edges[rid] = {flane}
                            self._log_event(
                                "WARN",
                                "SAFETY",
                                f"[AMR_REPLAN] Protected corridor {flane[0]}<->{flane[1]} around faulted {rid} (ROBOT_FAULT, no auto-TTL) -> rerouting active AMRs",
                                robot_id=rid,
                            )
                            self._trigger_replan_affected(reason=f"FAULTED_ROBOT({rid})", blocked_edge=flane)
            else:
                if rid in self._fault_blocked_edges:
                    for fu, fv in self._fault_blocked_edges.pop(rid):
                        self._set_corridor_blocked(fu, fv, False, bidirectional=True)
                    self.corridors.clear_fault_blockages_for_robot(rid)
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
                        if not m.target_wp or not m.mission_leg_id.startswith(f"{wms_tid}:"):
                            leg_phase = "TO_CHARGER" if task.source == "charging" else "TO_PICKUP"
                            self._set_mission_leg(m, f"{wms_tid}:{leg_phase}:{task.pickup_station}", task.pickup_station)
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
                self._set_mission_leg(m, "", "")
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
                        ver = self._verify_and_record_docking(m, station, "pickup", wms_tid, now_sim)
                        if not ver["verified"] and self.sim_engine == "gazebo":
                            self._log_event(
                                "WARN",
                                "DOCKING",
                                f"{rid} pickup docking alignment check warning at {station}: "
                                f"pos_err={ver['pos_err_m']:.3f}m, yaw_err={ver['yaw_err_deg']:.1f}deg",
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
                                self._set_mission_leg(
                                    m, f"{atask.task_id}:TO_DROPOFF:{atask.dropoff_station}", atask.dropoff_station
                                )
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
                        ver = self._verify_and_record_docking(m, station, "dropoff", wms_tid, now_sim)
                        if not ver["verified"] and self.sim_engine == "gazebo":
                            self._log_event(
                                "WARN",
                                "DOCKING",
                                f"{rid} dropoff docking alignment check warning at {station}: "
                                f"pos_err={ver['pos_err_m']:.3f}m, yaw_err={ver['yaw_err_deg']:.1f}deg",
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
                                m.completed_tasks_count += 1
                            m.active_task_id = ""
                            self._set_mission_leg(m, "", "")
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
                            # Immediately evaluate direct next-task continuation on the same tick!
                            self._dispatch_pending_tasks_to_rmf()

                elif cat == "charge":
                    charger = str(desc.get("charger", m.assigned_charger))
                    if not m.action_cmd_sent:
                        ver = self._verify_and_record_docking(m, charger, "charge", wms_tid, now_sim)
                        if atask:
                            atask.phase = "CHARGING"
                            atask.status = "IN_TRANSIT"
                            atask.progress = 0.50
                        self._send_agent_cmd(rid, {"action": "start_charging", "task_id": wms_tid})
                        m.action_cmd_sent = True
                        self._log_event(
                            "INFO",
                            "CHARGING",
                            f"{rid} docked at {charger} (pos_err={ver['pos_err_m']:.3f}m, "
                            f"yaw_err={ver['yaw_err_deg']:.1f}deg) and started charging.",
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

            # 3. Active RMF navigate command (Phase 7.8: Continuous Global Path Execution + Legacy Benchmark Mode)
            if m.nav_exec is not None and m.nav_dest_xyyaw is not None:
                if not m.nav_exec.okay():
                    m.nav_exec = None
                    m.nav_dest_xyyaw = None
                    m.nav_cmd_sent_key = ""
                    m.cont_segment_key = ""
                    m.cont_segment_wps = []
                    m.cont_segment_end_wp = ""
                    continue

                gx, gy, gyaw = m.nav_dest_xyyaw
                rx, ry = robot_poses[rid]
                dist_to_dest = math.hypot(gx - rx, gy - ry)

                # Determine whether current RMF waypoint is an unrestricted pass-through corridor node
                # inside an ALREADY-FLYING continuous NavigateThroughPoses segment (ZERO stops!).
                is_passthrough = (
                    self.navigation_mode == "corridor_continuous"
                    and self.sim_engine == "gazebo"
                    and bool(m.cont_segment_key)
                    and bool(m.cont_segment_wps)
                    and m.nav_dest_name in m.cont_segment_wps[:-1]
                    and m.nav_dest_name != m.target_wp
                    and m.nav_dest_name not in self._terminal_station_names
                    and not m.nav_dest_name.startswith("WAIT_")
                )
                checkpoint_reached = False
                if is_passthrough:
                    # Pass-through radius (0.90m) is strictly wider than Nav2's <RemovePassedGoals radius="0.7"/>
                    # so Open-RMF checkpoints NEVER fall behind a continuously gliding Nav2 robot!
                    if dist_to_dest < 0.90:
                        checkpoint_reached = True
                    else:
                        try:
                            idx_cur = m.cont_segment_wps.index(m.nav_dest_name)
                            nxt_wp = self.traffic.waypoints.get(m.cont_segment_wps[idx_cur + 1])
                            if nxt_wp is not None:
                                vx, vy = nxt_wp.x - gx, nxt_wp.y - gy
                                vlen = math.hypot(vx, vy)
                                if vlen > 0.1:
                                    # Projection onto outgoing corridor segment + lateral distance inside corridor
                                    proj = ((rx - gx) * vx + (ry - gy) * vy) / vlen
                                    perp = abs((rx - gx) * (-vy) + (ry - gy) * vx) / vlen
                                    if proj >= -0.20 and perp <= 1.25 and proj <= vlen + 0.5:
                                        checkpoint_reached = True
                            # Safety catch-up: if live AMCL+EKF TF confirms robot already reached a LATER
                            # waypoint in this exact continuous segment (or arrived at segment end), advance immediately!
                            if not checkpoint_reached:
                                for later_id in m.cont_segment_wps[idx_cur + 1 :]:
                                    lwp = self.traffic.waypoints.get(later_id)
                                    if lwp and math.hypot(rx - lwp.x, ry - lwp.y) < 1.35:
                                        checkpoint_reached = True
                                        break
                        except Exception:
                            pass
                else:
                    # Terminal bay precision docking gate vs corridor holding boundary
                    is_terminal_dest = (
                        m.nav_dest_name in self._terminal_station_names
                        or m.nav_dest_name.startswith("WAIT_")
                    )
                    if is_terminal_dest and self.sim_engine == "gazebo":
                        # Phase 7.8.1 P0 Precision Docking Gate: NEVER confirm station arrival merely
                        # from loose XY proximity — require verified DOCKED pose + yaw + zero velocity!
                        dspec = self._station_dock_specs.get(m.nav_dest_name)
                        pos_tol = float(dspec["position_tolerance_m"]) if dspec else 0.08
                        ang_tol = float(dspec["angular_tolerance_deg"]) if dspec else 5.0
                        ryaw_now = float(m.telemetry.get("yaw", 0.0))
                        target_yaw = float(dspec["yaw"]) if dspec else gyaw
                        yaw_err_deg = abs(
                            math.degrees(math.atan2(math.sin(target_yaw - ryaw_now), math.cos(target_yaw - ryaw_now)))
                        )
                        v_lin = abs(float(m.telemetry.get("linear_vel", 0.0)))
                        v_ang = abs(float(m.telemetry.get("angular_vel", 0.0)))
                        pose_and_vel_ok = (
                            dist_to_dest <= (pos_tol + 0.015)
                            and yaw_err_deg <= (ang_tol + 0.5)
                            and v_lin < 0.035
                            and v_ang < 0.055
                        )
                        if m.docking_state == "DOCKING_FAILED" and m.docking_station == m.nav_dest_name:
                            if not m.operator_assist_required:
                                m.operator_assist_required = True
                                m.operator_assist_reason = m.docking_fail_reason or f"DOCKING_FAILED at {m.nav_dest_name}"
                                m.telemetry["operator_assist_required"] = True
                                m.telemetry["operator_assist_reason"] = m.operator_assist_reason
                                self._log_event(
                                    "ERROR",
                                    "DOCKING",
                                    f"[DOCKING_FAILED] {rid} at {m.nav_dest_name}: {m.operator_assist_reason}",
                                    robot_id=rid,
                                    task_id=m.active_task_id,
                                )
                            continue
                        checkpoint_reached = (
                            pose_and_vel_ok
                            and (
                                (m.docking_state == "DOCKED" and m.docking_station == m.nav_dest_name)
                                or (m.docking_state == "IDLE" and m.nav_cmd_sent_key == "")
                            )
                        )
                        # Record WAIT park verification ONLY on real precision docking arrival (not 30s ResponsiveWait keepalive)
                        if checkpoint_reached and m.nav_dest_name.startswith("WAIT_") and m.docking_state == "DOCKED":
                            self._verify_and_record_docking(m, m.nav_dest_name, "park", m.active_task_id, now_sim)
                    else:
                        is_station_junction = m.nav_dest_name.startswith(("I_E_", "I_W_", "I_N_C", "I_S_W"))
                        if self.sim_engine == "gazebo":
                            arrive_tol = 0.28 if is_station_junction else 0.32
                        else:
                            arrive_tol = 0.24
                        checkpoint_reached = dist_to_dest < arrive_tol

                if checkpoint_reached:
                    # Arrived at / physically crossed RMF-negotiated waypoint -> finish RMF CommandExecution!
                    exec_done = m.nav_exec
                    dest_reached = m.nav_dest_name
                    m.nav_exec = None
                    m.nav_dest_xyyaw = None
                    if not is_passthrough:
                        m.nav_cmd_sent_key = ""
                        m.cont_segment_key = ""
                        m.cont_segment_wps = []
                        m.cont_segment_end_wp = ""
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
                    # If this was a waiting-bay vacate/park or direct waypoint with no active WMS task,
                    # transition robot_agent cleanly back to IDLE so state reflects reality!
                    if not m.active_task_id and (
                        dest_reached.startswith("WAIT_")
                        or (m.vacating_to_wp and dest_reached == m.vacating_to_wp)
                        or (m.target_wp and dest_reached == m.target_wp)
                    ):
                        m.vacating_to_wp = ""
                        m.vacating_rmf_task_id = ""
                        m.wait_mission_id = ""
                        self._set_mission_leg(m, "", "")
                        self._send_agent_cmd(rid, {"action": "idle"})
                    continue

                # Track active navigation for progress & livelock auditing
                active_nav_poses[rid] = (rx, ry)
                active_nav_wps[rid] = m.nav_dest_name or m.current_wp

                # Phase 7.8.2 P0 Context-Aware Cooperative Speed Governor (Active Local Avoidance!):
                # NEVER paralyze MPPI with scale=0.0 behind a stationary/slow robot inside a wide
                # corridor (2.2-2.6m) where local costmap bypass space exists!
                #   - Wide corridor + stationary/slow robot ahead: gentle caution cap (0.55..0.75)
                #     so MPPI actively swerves around via LiDAR + local costmap and rejoins Global Path!
                #   - Head-on converging encounter: asymmetric priority slowdown; hard brake ONLY
                #     at emergency close proximity (<= 0.56m), while angular.z & 20 Hz LiDAR safety
                #     guard (0.46m) ALWAYS protect against physical collision!
                ryaw_now = float(m.telemetry.get("yaw", 0.0))
                hx, hy = math.cos(ryaw_now), math.sin(ryaw_now)
                in_narrow_aisle = abs(rx - 10.5) < 1.25 and 4.0 <= ry <= 20.0
                desired_scale = 1.0
                yield_peer = ""
                if m.docking_state not in ("PRE_DOCKING", "ALIGNING", "DOCKING", "DOCKED", "UNDOCKING"):
                    my_prio = self._coop_priority_key(rid, m)
                    for other_id, (ox, oy) in robot_poses.items():
                        if other_id == rid:
                            continue
                        dx_o, dy_o = ox - rx, oy - ry
                        d_o = math.hypot(dx_o, dy_o)
                        engage_r = 1.15 if m.coop_yielding_to == other_id else 1.02
                        if d_o >= engage_r or d_o < 1e-3:
                            continue
                        fwd_proj = dx_o * hx + dy_o * hy
                        lat_gap = abs(-dx_o * hy + dy_o * hx)
                        if fwd_proj <= 0.15 or lat_gap >= 0.68:
                            continue
                        om = self.missions[other_id]
                        other_prio = self._coop_priority_key(other_id, om)
                        oyaw = float(om.telemetry.get("yaw", 0.0))
                        other_fwd_cos = ((-dx_o) * math.cos(oyaw) + (-dy_o) * math.sin(oyaw)) / d_o
                        is_following_behind = other_fwd_cos < 0.15
                        o_vel = abs(float(om.telemetry.get("linear_vel", 0.0)))

                        # Case 1: Stationary or slow robot ahead inside a WIDE corridor -> DO NOT freeze!
                        # Keep scale >= 0.55 so MPPI actively plans a smooth local bypass trajectory!
                        if (not in_narrow_aisle) and (o_vel < 0.12 or is_following_behind):
                            cand_scale = 0.55 if d_o <= 0.78 else 0.75
                            if cand_scale < desired_scale:
                                desired_scale = cand_scale
                                yield_peer = other_id
                            continue

                        # Case 2: Head-on / converging moving robots -> lower-priority yields smoothly
                        should_yield = my_prio < other_prio
                        if not should_yield:
                            continue
                        if (
                            m.coop_yielding_to == other_id
                            and o_vel < 0.03
                            and (now_sim - m.coop_yield_since_sim_s) > 4.0
                        ):
                            continue
                        if d_o <= 0.56:
                            cand_scale = 0.0
                        elif in_narrow_aisle and d_o <= 0.80:
                            cand_scale = 0.0
                        else:
                            cand_scale = max(0.35, (d_o - 0.56) / 0.45)
                        if cand_scale < desired_scale:
                            desired_scale = cand_scale
                            yield_peer = other_id

                if desired_scale < 0.99:
                    if m.coop_yielding_to != yield_peer:
                        m.coop_yielding_to = yield_peer
                        m.coop_yield_since_sim_s = now_sim
                    m.coop_last_scale = desired_scale
                    self._send_agent_cmd(
                        rid,
                        {"action": "set_coop_speed_scale", "scale": round(desired_scale, 2), "ttl_s": 0.9},
                    )
                elif m.coop_last_scale < 0.99:
                    m.coop_yielding_to = ""
                    m.coop_yield_since_sim_s = 0.0
                    m.coop_last_scale = 1.0
                    self._send_agent_cmd(rid, {"action": "set_coop_speed_scale", "scale": 1.0, "ttl_s": 0.5})

                # Update cached full mission-leg route (Phase 7.5 P0: zero redundant Dijkstra!)
                self._refresh_mission_route(m)

                # Retry Nav2 goal ONLY if it aborted/ended prematurely while NOT actively docking/undocking
                nav_st = str(m.telemetry.get("nav_state", ""))
                in_dock_phase = m.docking_state in ("PRE_DOCKING", "ALIGNING", "DOCKING", "DOCKED", "UNDOCKING")
                if (
                    not in_dock_phase
                    and m.nav_cmd_sent_key
                    and (now_sim - m.nav_cmd_sent_sim_s) > 2.5
                    and (
                        nav_st in ("SUCCEEDED", "CANCELED", "FAILED", "IDLE", "REJECTED", "NAV2_UNAVAILABLE")
                        or nav_st.startswith("ABORTED")
                    )
                ):
                    m.nav_cmd_sent_key = ""
                    m.cont_segment_key = ""
                    m.cont_segment_wps = []
                    m.cont_segment_end_wp = ""

                # Compute desired single-goal mission-leg dispatch (Phase 7.8.1 P0:
                # Server dispatches ONE destination goal; robot's own C++ CorridorGraphPlanner
                # computes the full graph-constrained Global Path autonomously!)
                if self.navigation_mode == "corridor_continuous" and self.sim_engine == "gazebo":
                    if m.cont_segment_key and m.cont_segment_wps and m.nav_dest_name in m.cont_segment_wps and m.nav_cmd_sent_key == m.cont_segment_key:
                        prog = 0.25
                        if task:
                            if task.phase == "TO_PICKUP":
                                prog = min(0.38, max(0.10, task.progress + 0.02))
                            elif task.phase == "TO_DROPOFF":
                                prog = min(0.88, max(0.55, task.progress + 0.02))
                            else:
                                prog = 0.30
                            task.progress = round(prog, 3)
                        self._send_agent_cmd(
                            rid,
                            {
                                "action": "update_route_meta",
                                "waypoint": m.nav_dest_name,
                                "destination": m.target_wp or m.cont_segment_end_wp,
                                "route": m.route_preview,
                                "task_id": m.active_task_id,
                                "progress": prog,
                            },
                        )
                        continue

                    seg_wps, guide_poses = self._build_continuous_segment(m)
                    seg_end = seg_wps[-1] if seg_wps else m.nav_dest_name
                    cmd_key = f"AUTO_GRAPH:{m.mission_leg_id}:{seg_end}"
                else:
                    seg_wps = [m.nav_dest_name] if m.nav_dest_name else []
                    guide_poses = [[gx, gy, gyaw]]
                    seg_end = m.nav_dest_name
                    cmd_key = f"{m.nav_dest_name}:{gx:.2f},{gy:.2f}"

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

                    tx, ty, tyaw = guide_poses[-1]
                    dock_st = (
                        seg_end
                        if (seg_end in self._terminal_station_names or seg_end.startswith("WAIT_"))
                        else ""
                    )
                    self._send_agent_cmd(
                        rid,
                        {
                            "action": "navigate_to",
                            "x": tx,
                            "y": ty,
                            "yaw": tyaw,
                            "dock_station": dock_st,
                            "waypoint": m.nav_dest_name,
                            "destination": m.target_wp or seg_end or m.nav_dest_name,
                            "route": m.route_preview,
                            "task_id": m.active_task_id,
                            "progress": prog,
                        },
                    )
                    if self.navigation_mode == "corridor_continuous" and self.sim_engine == "gazebo" and len(seg_wps) >= 1:
                        m.cont_segment_key = cmd_key
                        m.cont_segment_wps = seg_wps
                        m.cont_segment_end_wp = seg_end
                        m.cont_segment_sent_sim_s = now_sim
                    else:
                        m.cont_segment_key = ""
                        m.cont_segment_wps = []
                        m.cont_segment_end_wp = ""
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
            m.cont_segment_key = ""
            m.cont_segment_wps = []
            m.cont_segment_end_wp = ""
            m.last_stalled_sim_s = now_sim
            m.replan_count += 1
            m.last_replan_reason = reason
            # Phase 7.8 Tier 3 Narrow Corridor Bounded Recovery: check if stalled in/near NARROW_AISLE_1 with another robot
            rx_s, ry_s = robot_poses[rid]
            if abs(rx_s - 10.5) < 1.2:
                opposing = [
                    oid
                    for oid, (ox, oy) in robot_poses.items()
                    if oid != rid and abs(ox - 10.5) < 1.5 and math.hypot(ox - rx_s, oy - ry_s) < 6.5
                ]
                if opposing:
                    other_id = opposing[0]
                    prios = {
                        r_k: (self.task_engine.tasks[mm.active_task_id].priority if mm.active_task_id in self.task_engine.tasks else 1)
                        for r_k, mm in self.missions.items()
                    }
                    progs = {
                        r_k: float(mm.telemetry.get("task_progress", 0.0))
                        for r_k, mm in self.missions.items()
                    }
                    rears = {r_k: mm.min_rear_range_m for r_k, mm in self.missions.items()}
                    plan = self.corridors.plan_narrow_recovery(rid, other_id, robot_poses, prios, progs, rears)
                    ym = self.missions.get(plan.yield_robot_id)
                    if ym:
                        if not plan.safe_to_execute:
                            ym.operator_assist_required = True
                            ym.operator_assist_reason = plan.reason
                            ym.telemetry["operator_assist_required"] = True
                            ym.telemetry["operator_assist_reason"] = plan.reason
                            self._send_agent_cmd(plan.yield_robot_id, {"action": "hold_traffic"})
                            self._log_event(
                                "ERROR",
                                "TRAFFIC",
                                f"[NARROW_RECOVERY] {plan.reason}",
                                robot_id=plan.yield_robot_id,
                                task_id=ym.active_task_id,
                            )
                            continue
                        elif plan.hold_waypoint in self.traffic.waypoints:
                            hwp = self.traffic.waypoints[plan.hold_waypoint]
                            self._send_agent_cmd(
                                plan.yield_robot_id,
                                {
                                    "action": "navigate_to",
                                    "x": hwp.x,
                                    "y": hwp.y,
                                    "yaw": 0.0,
                                    "waypoint": plan.hold_waypoint,
                                    "destination": plan.hold_waypoint,
                                    "route": [plan.hold_waypoint],
                                    "task_id": ym.active_task_id,
                                    "progress": float(ym.telemetry.get("task_progress", 0.2)),
                                },
                            )
                            self._log_event(
                                "WARN",
                                "TRAFFIC",
                                f"[NARROW_RECOVERY] {plan.reason}",
                                robot_id=plan.yield_robot_id,
                                task_id=ym.active_task_id,
                            )
            if m.easy_handle is not None:
                try:
                    m.easy_handle.more().replan()
                except Exception:
                    pass

        self.traffic.clear_stale_conflicts()

    # ==========================================================================
    # Phase 7.8: Continuous Corridor Segment Builder & Blockage/Narrow Lifecycle
    # ==========================================================================
    def _build_continuous_segment(self, m: RobotMissionState) -> tuple[list[str], list[list[float]]]:
        """
        Build the longest safe, unrestricted continuous navigation segment starting at Open-RMF's
        commanded `m.nav_dest_name` and ending at the next mandatory control boundary:
          - Mission destination (`m.target_wp`), OR
          - Exterior holding boundary BEFORE an unowned NARROW_CORRIDOR edge, OR
          - Any blocked corridor edge, OR
          - Highway junction outside a physically occupied terminal bay.
        Aligns strictly with Open-RMF's published itinerary whenever available so Nav2 NEVER diverges
        from Open-RMF's chosen strategic corridor!
        """
        start_wp = m.nav_dest_name
        if not start_wp or start_wp not in self.traffic.waypoints:
            if m.nav_dest_xyyaw:
                return [], [[m.nav_dest_xyyaw[0], m.nav_dest_xyyaw[1], m.nav_dest_xyyaw[2]]]
            return [], []

        dest_wp = m.target_wp
        if (
            not dest_wp
            or start_wp == dest_wp
            or start_wp in self._terminal_station_names
            or start_wp.startswith("WAIT_")
        ):
            wp0 = self.traffic.waypoints[start_wp]
            gyaw = m.nav_dest_xyyaw[2] if m.nav_dest_xyyaw else wp0.yaw
            return [start_wp], [[wp0.x, wp0.y, gyaw]]

        # 1. Extract candidate waypoint sequence aligned with Open-RMF itinerary first, else route_preview
        cand_wps: list[str] = []
        if m.rmf_itinerary_xy and len(m.rmf_itinerary_xy) >= 2:
            snapped: list[str] = []
            for px, py in m.rmf_itinerary_xy:
                best_id = ""
                best_d = 0.40
                for wid, wobj in self.traffic.waypoints.items():
                    d = math.hypot(wobj.x - px, wobj.y - py)
                    if d < best_d:
                        best_d = d
                        best_id = wid
                if best_id and (not snapped or snapped[-1] != best_id):
                    snapped.append(best_id)
            if start_wp in snapped:
                idx0 = snapped.index(start_wp)
                cand_wps = snapped[idx0:]
                # Extend to mission destination along directed nav graph if RMF itinerary was partial
                if cand_wps[-1] != dest_wp and dest_wp in self.traffic.waypoints:
                    avoid = (self._terminal_station_names | set(self.waiting_stations)) - {cand_wps[-1], dest_wp}
                    tail = self.traffic.plan_route(cand_wps[-1], dest_wp, avoid_waypoints=avoid)
                    if tail and tail[-1] == dest_wp:
                        cand_wps = cand_wps + tail[1:]

        if not cand_wps or cand_wps[0] != start_wp:
            if m.route_preview and start_wp in m.route_preview:
                cand_wps = list(m.route_preview[m.route_preview.index(start_wp):])
            else:
                avoid = (self._terminal_station_names | set(self.waiting_stations)) - {start_wp, dest_wp}
                cand_wps = self.traffic.plan_route(start_wp, dest_wp, avoid_waypoints=avoid)
        if not cand_wps or cand_wps[0] != start_wp:
            wp0 = self.traffic.waypoints[start_wp]
            gyaw = m.nav_dest_xyyaw[2] if m.nav_dest_xyyaw else wp0.yaw
            return [start_wp], [[wp0.x, wp0.y, gyaw]]

        # 2. Truncate cleanly at the first mandatory stop/control boundary
        seg: list[str] = [cand_wps[0]]
        for nxt in cand_wps[1:]:
            prev = seg[-1]
            # Stop BEFORE any blocked edge
            if (prev, nxt) in self.traffic.blocked_edges:
                break
            # Stop BEFORE entering a NARROW_CORRIDOR unless this robot already owns its RMF mutex!
            if self.corridors.is_narrow_edge(prev, nxt):
                edge_data = self.traffic.graph.get_edge_data(prev, nxt) or {}
                mx = str(edge_data.get("mutex_group", ""))
                if not mx or self._rmf_mutex_owners.get(mx) != m.robot_id:
                    break
            # Terminal station boundary handling
            if nxt in self._terminal_station_names or nxt.startswith("WAIT_"):
                if nxt != dest_wp:
                    break
                # Stop outside if another robot still physically occupies this terminal bay
                wres = self.resources.work_stations.get(nxt)
                if wres and wres.occupied_by and wres.occupied_by != m.robot_id:
                    break
                if nxt in self.resources.chargers:
                    crec = self.resources.chargers[nxt]
                    if crec.occupied_by and crec.occupied_by != m.robot_id:
                        break
                seg.append(nxt)
                break
            seg.append(nxt)
            if nxt == dest_wp:
                break

        # 3. Phase 7.8.1 P0: Emit ONLY the single final target pose (`seg_end`)!
        #    ZERO sparse guide poses or server-pushed intermediate waypoints — each robot's
        #    own C++ `CorridorGraphPlanner` computes the complete directed graph path locally!
        end_wid = seg[-1]
        end_w = self.traffic.waypoints[end_wid]
        if end_wid in self._terminal_station_names or end_wid.startswith("WAIT_"):
            end_yaw = end_w.yaw
        elif len(seg) >= 2:
            pw = self.traffic.waypoints[seg[-2]]
            end_yaw = math.atan2(end_w.y - pw.y, end_w.x - pw.x)
        else:
            end_yaw = m.nav_dest_xyyaw[2] if m.nav_dest_xyyaw else end_w.yaw
        final_pose = [round(end_w.x, 3), round(end_w.y, 3), round(end_yaw, 4)]
        return seg, [final_pose]

    def _coop_priority_key(self, rid: str, m: RobotMissionState) -> tuple[int, int, float, int]:
        """Strict total-order priority key for Asymmetric Cooperative Yield (prevents mutual deadlock)."""
        has_payload = 1 if m.telemetry.get("has_payload") else 0
        task = self.task_engine.tasks.get(m.active_task_id) if m.active_task_id else None
        prio = int(task.priority) if task else 0
        prog = round(float(m.telemetry.get("task_progress", 0.0)), 2)
        try:
            rnum = int(rid.split("_")[-1])
        except Exception:
            rnum = 999
        return (has_payload, prio, prog, -rnum)

    def _verify_and_record_docking(
        self, m: RobotMissionState, station_id: str, action_type: str, task_id: str, now_sim: float
    ) -> dict[str, Any]:
        """Audit exact (x_err, y_err, pos_err, yaw_err_deg, velocities) at pickup/dropoff/charge/park."""
        dspec = self._station_dock_specs.get(station_id)
        rx = float(m.telemetry.get("x", 0.0))
        ry = float(m.telemetry.get("y", 0.0))
        ryaw = float(m.telemetry.get("yaw", 0.0))
        v_lin = float(m.telemetry.get("linear_vel", 0.0))
        v_ang = float(m.telemetry.get("angular_vel", 0.0))
        if dspec:
            tx, ty, tyaw = dspec["x"], dspec["y"], dspec["yaw"]
            pos_tol = dspec["position_tolerance_m"]
            ang_tol = dspec["angular_tolerance_deg"]
        else:
            wp = self.traffic.waypoints.get(station_id)
            tx, ty, tyaw = (wp.x, wp.y, wp.yaw) if wp else (rx, ry, ryaw)
            pos_tol, ang_tol = 0.08, 5.0
        x_err = rx - tx
        y_err = ry - ty
        pos_err = math.hypot(x_err, y_err)
        yaw_err_deg = abs(math.degrees(math.atan2(math.sin(tyaw - ryaw), math.cos(tyaw - ryaw))))
        verified = (
            pos_err <= (pos_tol + 0.015)
            and yaw_err_deg <= (ang_tol + 0.5)
            and abs(v_lin) < 0.035
            and abs(v_ang) < 0.055
        )
        rec = {
            "sim_time_s": round(now_sim, 2),
            "robot_id": m.robot_id,
            "station_id": station_id,
            "action": action_type,
            "task_id": task_id,
            "x_err_m": round(x_err, 4),
            "y_err_m": round(y_err, 4),
            "pos_err_m": round(pos_err, 4),
            "yaw_err_deg": round(yaw_err_deg, 2),
            "linear_vel_mps": round(v_lin, 3),
            "angular_vel_rps": round(v_ang, 3),
            "pos_tol_m": pos_tol,
            "ang_tol_deg": ang_tol,
            "max_reverse_cross_track_m": round(m.docking_max_reverse_cross_m, 4),
            "max_reverse_yaw_err_deg": round(m.docking_max_reverse_yaw_deg, 2),
            "verified": verified,
        }
        self._docking_records.append(rec)
        if len(self._docking_records) > 200:
            self._docking_records = self._docking_records[-200:]
        return rec

    def _tick_corridor_blockages_and_narrow_control(self) -> None:
        """
        Phase 7.8.1 P0 Sensor-Verified Blockage Lifecycle & Tier-2 Narrow Rerouting:
          1. TTL ONLY advances physical obstacles to `CLEARING` (`needs_verification=True`).
          2. `CLEARING -> CLEAR` happens ONLY when a real robot's LiDAR observes the blocked edge
             unobstructed (or when an operator explicitly clears an OPERATOR_BLOCK).
          3. Syncs `/fleet/corridor_constraints` so every robot's CorridorGraphPlanner stays locked.
        """
        now_sim = self._now_sim()
        reopened = self.corridors.tick_blockages(now_sim)
        for u, v, bidir, prev_reason in reopened:
            self._set_corridor_blocked(u, v, False, bidirectional=bidir)
            self._log_event(
                "INFO",
                "AMR_REPLAN",
                f"[CORRIDOR_REOPEN] Traffic hint {u}<->{v} expired ({prev_reason}) -> reopened in Open-RMF",
            )

        # Sensor-Verified Reopening Check for edges in CLEARING (`needs_verification=True`):
        # Uses REAL 360-degree map-frame LiDAR sector ray toward the blocked edge midpoint (u<->v)!
        # Any robot passing an adjacent intersection (<= 4.8m from midpoint) naturally sweeps the
        # corridor with its real 2D LiDAR: if obstacle still hits the ray -> reconfirm PERSISTENT_BLOCKAGE;
        # if ray extends cleanly past the midpoint -> VERIFIED CLEAR -> reopen!
        for key, rec in list(self.corridors.blockages.items()):
            if rec.state != "CLEARING" or not rec.needs_verification:
                continue
            wu = self.traffic.waypoints.get(rec.edge[0])
            wv = self.traffic.waypoints.get(rec.edge[1])
            if not wu or not wv:
                continue
            mx, my = 0.5 * (wu.x + wv.x), 0.5 * (wu.y + wv.y)
            for rid, om in self.missions.items():
                if not om.telemetry.get("localization_ok", False):
                    continue
                if om.telemetry.get("software_stopped") or not om.telemetry.get("connected", True):
                    continue
                rx, ry = float(om.telemetry.get("x", 0.0)), float(om.telemetry.get("y", 0.0))
                d_mid = math.hypot(mx - rx, my - ry)
                if d_mid > 4.8 or d_mid < 0.25:
                    continue
                # Ensure robot is strictly inside the corridor line-of-sight band (lat_d <= 0.45m)
                # so its LiDAR ray looks cleanly DOWN the aisle instead of hitting adjacent rack corners!
                edx, edy = wv.x - wu.x, wv.y - wu.y
                elen = max(1e-6, math.hypot(edx, edy))
                lat_d = abs((rx - wu.x) * (-edy) + (ry - wu.y) * edx) / elen
                if lat_d > 0.30:
                    continue
                ang_to_mid = math.atan2(my - ry, mx - rx)
                sec_idx = int(math.floor(((ang_to_mid + math.pi / 8.0) % (2.0 * math.pi)) / (math.pi / 4.0))) % 8
                ray_m = float(om.lidar_sector_min_m[sec_idx]) if len(om.lidar_sector_min_m) == 8 else om.lidar_min_front_m
                # Obstacle still physically present along ray -> reconfirm PERSISTENT_BLOCKAGE!
                if ray_m < max(1.0, d_mid - 0.15):
                    self.corridors.reconfirm_edge_blocked(
                        rec.edge[0], rec.edge[1], rid, now_sim, reason=f"LIDAR_RECONFIRMED({rid},ray={ray_m:.2f}m)"
                    )
                    self._publish_corridor_constraints(force=True)
                    self._log_event(
                        "WARN",
                        "AMR_REPLAN",
                        f"[CORRIDOR_RECONFIRMED] {rid} LiDAR ray (sec={sec_idx}) still detects obstacle on {rec.edge[0]}<->{rec.edge[1]} "
                        f"({ray_m:.2f}m < {d_mid:.2f}m) -> escalated to PERSISTENT_BLOCKAGE",
                        robot_id=rid,
                    )
                    break
                # Ray extends cleanly past the blocked midpoint -> VERIFIED CLEAR by real 2D LiDAR!
                if ray_m >= min(4.8, d_mid + 0.55):
                    ok, ev_msg = self.corridors.confirm_edge_observed_clear(
                        rec.edge[0],
                        rec.edge[1],
                        rid,
                        now_sim,
                        evidence=f"lidar_360_clear(sec={sec_idx},d_mid={d_mid:.2f}m,ray={ray_m:.2f}m)",
                        bidirectional=rec.bidirectional,
                    )
                    if ok:
                        self._set_corridor_blocked(rec.edge[0], rec.edge[1], False, bidirectional=rec.bidirectional)
                        self._log_event(
                            "INFO",
                            "AMR_REPLAN",
                            f"[CORRIDOR_REOPEN_VERIFIED] {rec.edge[0]}<->{rec.edge[1]} reopened after real LiDAR verification ({ev_msg})",
                            robot_id=rid,
                        )
                    break

        # Tier 2 Narrow Corridor ETA Rerouting
        if self.task_engine.coordination_mode == "agv_baseline":
            return
        for rid, m in self.missions.items():
            if not m.active_task_id or not m.target_wp:
                m.narrow_wait_since_sim_s = 0.0
                continue
            waiting_narrow = (
                (m.hold_requested or m.negotiation_state == "WAITING_MUTEX")
                and m.blocking_resource.startswith("large_narrow_")
            )
            if not waiting_narrow:
                m.narrow_wait_since_sim_s = 0.0
                continue
            if m.narrow_wait_since_sim_s <= 0.0:
                m.narrow_wait_since_sim_s = now_sim
            wait_elapsed = now_sim - m.narrow_wait_since_sim_s
            if wait_elapsed < 3.0:
                continue
            narrow_edges = set(self.traffic.narrow_edges)
            task = self.task_engine.tasks.get(m.active_task_id)
            prio = task.priority if task else 2
            bat = float(m.telemetry.get("battery_pct", 100.0))
            should_rr, alt_path, rr_info = self.corridors.evaluate_narrow_reroute(
                robot_id=rid,
                current_wp=m.current_wp,
                dest_wp=m.target_wp,
                contested_narrow_edges=narrow_edges,
                estimated_wait_s=max(12.0, wait_elapsed + 10.0),
                now_sim=now_sim,
                battery_pct=bat,
                task_priority=prio,
            )
            if should_rr and m.easy_handle is not None:
                # Briefly penalize the contested narrow edge (12s TEMPORARY TTL) and trigger RMF replan ONLY for this robot!
                for nu, nv in list(narrow_edges):
                    edge_data = self.traffic.graph.get_edge_data(nu, nv) or {}
                    if str(edge_data.get("mutex_group", "")) == m.blocking_resource:
                        self._set_corridor_blocked(
                            nu,
                            nv,
                            True,
                            reason=f"NARROW_CONGESTION_BYPASS({rid})",
                            bidirectional=True,
                            blockage_state=BLOCK_TEMPORARY,
                            owner_robot=rid,
                            ttl_override_s=12.0,
                            is_traffic_hint=True,
                        )
                        break
                m.cont_segment_key = ""
                m.cont_segment_wps = []
                m.cont_segment_end_wp = ""
                m.nav_cmd_sent_key = ""
                m.replan_count += 1
                m.last_replan_reason = f"NARROW_ETA_REROUTE(gain={rr_info.get('gain_s', 0)}s)"
                try:
                    m.easy_handle.more().replan()
                except Exception:
                    pass
                self._log_event(
                    "INFO",
                    "AMR_REPLAN",
                    f"[NARROW_REROUTE] {rid} bypassed contested {m.blocking_resource} via Wide Corridor "
                    f"(ETA_wait={rr_info.get('eta_wait_s')}s vs ETA_alt={rr_info.get('eta_alt_s')}s, gain={rr_info.get('gain_s')}s)",
                    robot_id=rid,
                    task_id=m.active_task_id,
                )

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
                if timed_out and self.enable_rmf:
                    reason = "DISPATCH_TIMEOUT"
                    detail = f"Awaiting RMF recovery for {timed_out[0].task_id}"
                elif dispatched and self.enable_rmf:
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
            # Populate traffic blocker & negotiation state for Dashboard operational visibility (Phase 7.7)
            blocker_res = ""
            blocker_rob = ""
            neg_st = "NONE"
            if rid in neg_robots:
                neg_st = "NEGOTIATING"
                for rset in self._active_neg_by_version.values():
                    if rid in rset:
                        others = sorted(o for o in rset if o != rid)
                        if others:
                            blocker_rob = others[0]
                        break
            elif m.hold_requested or st == "WAITING_TRAFFIC":
                neg_st = "WAITING_MUTEX"
                # Check if next target station/lane mutex is held by another robot
                if m.nav_dest_name:
                    mx_cand = f"station_{m.nav_dest_name}"
                    owner = self._rmf_mutex_owners.get(mx_cand, "")
                    if owner and owner != rid:
                        blocker_res = mx_cand
                        blocker_rob = owner
                if not blocker_res:
                    for mx_name, owner in self._rmf_mutex_owners.items():
                        if owner and owner != rid:
                            blocker_res = mx_name
                            blocker_rob = owner
                            break
            elif reason in ("PICKUP_STATION_OCCUPIED", "DROPOFF_STATION_OCCUPIED"):
                blocker_res = detail
            elif m.lidar_blocked_s >= 1.5:
                blocker_res = f"LIDAR_OBSTACLE({m.lidar_min_front_m:.2f}m)"

            m.blocking_resource = blocker_res
            m.blocking_robot = blocker_rob
            m.negotiation_state = neg_st
            m.telemetry["idle_reason"] = reason
            m.telemetry["idle_reason_detail"] = detail
            m.telemetry["blocking_resource"] = blocker_res
            m.telemetry["blocking_robot"] = blocker_rob
            m.telemetry["negotiation_state"] = neg_st
            m.telemetry["replan_count"] = m.replan_count
            m.telemetry["last_replan_reason"] = m.last_replan_reason

    # ==========================================================================
    # Phase 7.9 — Pure Nav2-Native Fleet Management (ZERO Open-RMF Dependencies)
    # ==========================================================================
    def _on_nav2_local_plan(self, robot_id: str, msg: NavPath) -> None:
        if not msg.poses:
            return
        frame_id = str(msg.header.frame_id or "").strip()
        is_odom_frame = frame_id != "map" and ("odom" in frame_id or frame_id != "")
        with self._lock:
            m = self.missions.get(robot_id)
            if m is None:
                return
            rx = float(m.telemetry.get("x", 0.0))
            ry = float(m.telemetry.get("y", 0.0))
            ryaw = float(m.telemetry.get("yaw", 0.0))

        p0 = msg.poses[0].pose
        x0 = float(p0.position.x)
        y0 = float(p0.position.y)
        q0 = p0.orientation
        yaw0 = math.atan2(2.0 * (q0.w * q0.z + q0.x * q0.y), 1.0 - 2.0 * (q0.y * q0.y + q0.z * q0.z))
        dth = ryaw - yaw0
        c_d, s_d = math.cos(dth), math.sin(dth)

        pts: list[list[float]] = []
        for ps in msg.poses:
            ox = float(ps.pose.position.x)
            oy = float(ps.pose.position.y)
            if is_odom_frame:
                dx = ox - x0
                dy = oy - y0
                px = round(rx + dx * c_d - dy * s_d, 3)
                py = round(ry + dx * s_d + dy * c_d, 3)
            else:
                px = round(ox, 3)
                py = round(oy, 3)
            if not pts or math.hypot(px - pts[-1][0], py - pts[-1][1]) >= 0.06:
                pts.append([px, py])
        if len(pts) > 35:
            step = max(1, len(pts) // 35)
            pts = pts[::step] + [pts[-1]]
        with self._lock:
            m = self.missions.get(robot_id)
            if m is not None:
                m.nav2_local_path_xy = pts
                m.nav2_local_path_seq += 1

    def _direct_distance_between(self, u: str, v: str) -> float:
        if u == v:
            return 0.0
        wu = self.traffic.waypoints.get(u)
        wv = self.traffic.waypoints.get(v)
        if not wu or not wv:
            return -1.0
        return round(math.hypot(wv.x - wu.x, wv.y - wu.y) * 1.15, 2)

    def _dispatch_native_goal(
        self,
        m: RobotMissionState,
        leg_type: str,
        target_wp: str,
        task_id: str = "",
        progress: float = 0.0,
        custom_xyyaw: tuple[float, float, float] | None = None,
    ) -> bool:
        now_sim = self._now_sim()
        if custom_xyyaw is not None:
            gx, gy, gyaw = custom_xyyaw
            dock_station = ""
        else:
            wp = self.traffic.waypoints.get(target_wp)
            if wp is None:
                return False
            gx, gy, gyaw = float(wp.x), float(wp.y), float(wp.yaw)
            dock_station = target_wp if target_wp in self._station_dock_specs else ""

        m.native_leg_type = leg_type
        m.native_leg_target = target_wp
        m.native_leg_started_s = now_sim
        m.native_nav_retries = 0
        m.native_last_retry_s = now_sim
        m.native_stall_since_s = 0.0
        m.target_wp = target_wp
        m.nav_dest_name = target_wp
        m.nav_dest_xyyaw = (gx, gy, gyaw)
        m.mission_leg_id = f"{task_id or leg_type}:{target_wp}"
        m.mission_route_source = "nav2_native"
        m.mission_route_xy = []
        m.rmf_confirmed_route_xy = []
        m.graph_preview_route_xy = []
        m.route_preview = []
        m.docking_verified = False
        m.docking_fail_reason = ""
        m.idle_since_sim_s = 0.0
        self._send_agent_cmd(
            m.robot_id,
            {
                "action": "navigate_to",
                "x": gx,
                "y": gy,
                "yaw": gyaw,
                "task_id": task_id,
                "destination": target_wp,
                "waypoint": target_wp,
                "dock_station": dock_station,
                "route": [target_wp] if target_wp else [],
                "progress": progress,
            },
        )
        return True

    def _dispatch_native_charge(
        self, m: RobotMissionState, charger_id: str, ctask: SortingTask, mission_token: str
    ) -> bool:
        now_sim = self._now_sim()
        if m.vacating_to_wp:
            self.resources.release_wait_reservation(
                m.vacating_to_wp,
                m.robot_id,
                now_sim,
                mission_id=m.wait_mission_id,
                robots=self._build_robot_resource_views(),
            )
            m.vacating_to_wp = ""
            m.wait_mission_id = ""
        m.active_task_id = ctask.task_id
        m.assigned_charger = charger_id
        m.charge_mission_id = mission_token
        ctask.status = "ASSIGNED"
        ctask.assigned_robot = m.robot_id
        ctask.phase = "TO_CHARGER"
        ctask.progress = 0.1
        self.resources.dequeue_for_charging(m.robot_id)
        return self._dispatch_native_goal(m, "TO_CHARGER", charger_id, task_id=ctask.task_id, progress=0.1)

    def _check_battery_and_charging_native(
        self, views: dict[str, RobotResourceView]
    ) -> dict[str, RobotResourceView]:
        now_sim = self._now_sim()
        for rid, m in self.missions.items():
            t = m.telemetry
            if t.get("software_stopped") or not t.get("connected", True) or t.get("state") == "FAULT":
                continue
            bat = float(t.get("battery_pct", 100.0))
            active_task = self.task_engine.tasks.get(m.active_task_id) if m.active_task_id else None

            if (t.get("is_charging") or m.native_leg_type == "CHARGING") and bat >= self.full_bat_pct:
                m.native_leg_type = ""
                m.native_leg_target = ""
                self._finish_charging_cycle(m, m.assigned_charger or m.current_wp, active_task, now_sim)
                continue

            if (
                bat <= self.low_bat_pct
                and not m.active_task_id
                and not t.get("is_charging")
                and not t.get("has_payload")
                and m.native_leg_type not in ("TO_CHARGER", "CHARGING")
                and not m.charge_nav_failed_flag
            ):
                self.resources.enqueue_for_charging(rid, bat, now_sim, is_manual=False)

        if self.fleet_stopped:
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
                if (
                    not m.vacating_to_wp
                    and not m.native_leg_type
                    and (m.current_wp in self.sorting_stations or m.current_wp in self.inbound_stations)
                ):
                    wait_wp, wait_tok = self.resources.allocate_wait_bay(rid, m.current_wp, views, now_sim)
                    if wait_wp:
                        m.vacating_to_wp = wait_wp
                        m.wait_mission_id = wait_tok
                        self._dispatch_native_goal(m, "VACATE_WAIT", wait_wp, progress=0.0)
                continue

            ctask = self.task_engine.create_charging_task(rid, charger, now_s=now_sim)
            if self._dispatch_native_charge(m, charger, ctask, token):
                views = self._build_robot_resource_views()
                self._log_event(
                    "INFO" if entry.is_manual else "WARN",
                    "CHARGING",
                    f"[NAV2_NATIVE] {rid} ({'manual' if entry.is_manual else f'low bat {entry.battery_pct:.1f}%'}) "
                    f"-> allocated {charger} ({ctask.task_id}, token={token})",
                    robot_id=rid,
                    task_id=ctask.task_id,
                )
            else:
                ctask.status = "FAILED"
                self._release_charger_reservation(rid, charger_id=charger, mission_id=token)
        return views

    def _dispatch_pending_tasks_nav2_native(self) -> None:
        if self.fleet_stopped:
            return
        now_sim = self._now_sim()

        for starved in self.task_engine.check_starvation(now_s=now_sim):
            self._log_event(
                "WARN",
                "TASK",
                f"Starvation detected: {starved.task_id} waited >{self.task_engine.starvation_threshold_s:.0f}s -> boosted to P{starved.priority}",
                task_id=starved.task_id,
            )

        eligible_robots = [
            rid
            for rid, m in self.missions.items()
            if not m.active_task_id
            and m.native_leg_type in ("", "VACATE_WAIT")
            and not m.telemetry.get("software_stopped")
            and m.telemetry.get("connected", True)
            and m.telemetry.get("localization_ok", False)
            and m.telemetry.get("state") not in ("FAULT", "SAFE_STOP", "CHARGING")
            and not m.telemetry.get("has_payload")
            and float(m.telemetry.get("battery_pct", 100.0)) >= self.low_bat_pct
            and rid not in self.resources.charging_queue
        ]
        if not eligible_robots:
            return

        phys_busy_inbounds = {
            sid for sid in self.inbound_stations if self.resources.is_work_station_physically_busy(sid)
        }
        active_dropoffs = {
            t.dropoff_station
            for t in self.task_engine.tasks.values()
            if t.source != "charging"
            and t.status in ("DISPATCHED", "ASSIGNED", "PICKING_UP", "IN_TRANSIT", "DROPPING_OFF")
        }
        idle_eligible_set = set(eligible_robots)
        phys_busy_sortings: set[str] = set()
        for sid in self.sorting_stations:
            if self.resources.is_work_station_physically_busy(sid):
                res_obj = self.resources.work_stations.get(sid)
                occ = res_obj.occupied_by if res_obj else ""
                if occ in idle_eligible_set and sid not in active_dropoffs:
                    continue  # Direct Task Continuation: same robot will undock to go to INBOUND first!
                phys_busy_sortings.add(sid)

        busy_pickups = {
            t.pickup_station
            for t in self.task_engine.tasks.values()
            if t.source != "charging"
            and t.status in ("DISPATCHED", "ASSIGNED", "PICKING_UP")
            and t.phase in ("TO_PICKUP", "PICKING_UP")
        } | phys_busy_inbounds
        busy_dropoffs = active_dropoffs | phys_busy_sortings
        self._last_busy_pickups = set(busy_pickups)
        self._last_busy_dropoffs = set(busy_dropoffs)

        eligible_robot_views: dict[str, dict[str, Any]] = {}
        for rid in eligible_robots:
            m = self.missions[rid]
            eligible_robot_views[rid] = {
                "battery_pct": float(m.telemetry.get("battery_pct", 100.0)),
                "current_waypoint": m.current_wp,
                "completed_count": m.completed_tasks_count,
            }

        feasible_pending = [
            t
            for t in self.task_engine.pending_tasks_sorted()
            if t.pickup_station not in busy_pickups and t.dropoff_station not in busy_dropoffs
        ]
        if not feasible_pending:
            return

        batch = self.task_engine.select_dispatch_batch(
            feasible_tasks=feasible_pending,
            eligible_robots=eligible_robot_views,
            route_distance_fn=self._direct_distance_between,
            charger_stations=self.charger_stations,
            busy_pickups=busy_pickups,
            busy_dropoffs=busy_dropoffs,
            max_dispatch=len(eligible_robots),
            now_s=now_sim,
            corridor_congestion={},
        )

        views = self._build_robot_resource_views()
        for task, rec_rid, alloc_info in batch:
            m = self.missions.get(rec_rid)
            if not m or m.active_task_id:
                continue
            if task.pickup_station in busy_pickups or task.dropoff_station in busy_dropoffs:
                continue

            # Preempt any in-progress WAIT vacate immediately so robot goes directly to INBOUND!
            if m.vacating_to_wp:
                self.resources.release_wait_reservation(
                    m.vacating_to_wp,
                    rec_rid,
                    now_sim,
                    mission_id=m.wait_mission_id,
                    robots=views,
                )
                m.vacating_to_wp = ""
                m.wait_mission_id = ""
                m.waiting_for_free_wait_bay = False

            task.status = "ASSIGNED"
            task.assigned_robot = rec_rid
            task.phase = "TO_PICKUP"
            task.started_time = now_sim
            task.progress = 0.1
            m.active_task_id = task.task_id
            m.charge_complete_pending_vacate = False

            self._dispatch_native_goal(m, "TO_PICKUP", task.pickup_station, task_id=task.task_id, progress=0.1)
            busy_pickups.add(task.pickup_station)
            busy_dropoffs.add(task.dropoff_station)
            self._log_event(
                "INFO",
                "TASK",
                f"[NAV2_NATIVE] Assigned {task.task_id} ({task.parcel_id}) {task.pickup_station}->{task.dropoff_station} "
                f"to {rec_rid} (P{task.priority}, dist~{alloc_info.get('deadhead_m', '-')}m)",
                robot_id=rec_rid,
                task_id=task.task_id,
            )

    def _maybe_vacate_idle_robots_native(self, views: dict[str, RobotResourceView]) -> None:
        if self.fleet_stopped or not self.waiting_stations:
            return
        now_sim = self._now_sim()
        dock_station_set = set(self.sorting_stations) | set(self.inbound_stations) | set(self.charger_stations)
        urgent_targeted_bays = {
            t.pickup_station
            for t in self.task_engine.tasks.values()
            if t.source != "charging" and t.status in ("ASSIGNED", "PICKING_UP")
        } | {
            t.dropoff_station
            for t in self.task_engine.tasks.values()
            if t.source != "charging"
            and t.status in ("ASSIGNED", "PICKING_UP", "IN_TRANSIT", "DROPPING_OFF")
        }
        has_waiting_wms_work = any(
            t.source != "charging" and t.status == "PENDING"
            for t in self.task_engine.tasks.values()
        )

        for rid, m in self.missions.items():
            if (
                m.active_task_id
                or m.vacating_to_wp
                or m.native_leg_type
                or m.telemetry.get("software_stopped")
                or not m.telemetry.get("connected", True)
                or not m.telemetry.get("localization_ok", False)
                or m.telemetry.get("has_payload")
                or m.telemetry.get("is_charging")
                or m.telemetry.get("state") in ("FAULT", "SAFE_STOP", "CHARGING", "NAVIGATING", "DOCKING", "ALIGNING", "UNDOCKING")
                or float(m.telemetry.get("battery_pct", 100.0)) < self.low_bat_pct
            ):
                m.waiting_for_free_wait_bay = False
                continue

            phys_charger = self.resources.get_physically_occupied_charger(rid)
            in_charger_bay = bool(phys_charger)
            if not in_charger_bay:
                if m.current_wp not in dock_station_set:
                    m.waiting_for_free_wait_bay = False
                    continue
                st_wp = self.traffic.waypoints.get(m.current_wp)
                if not st_wp:
                    continue
                if math.hypot(float(m.telemetry["x"]) - st_wp.x, float(m.telemetry["y"]) - st_wp.y) > 0.85:
                    m.waiting_for_free_wait_bay = False
                    continue
                if m.current_wp in self.charger_stations:
                    in_charger_bay = True
                    phys_charger = m.current_wp

            if m.idle_since_sim_s <= 0.0:
                m.idle_since_sim_s = now_sim
            idle_elapsed = now_sim - m.idle_since_sim_s

            if in_charger_bay:
                charger_needed = bool(self.resources.charging_queue)
                if not charger_needed and idle_elapsed < 2.5:
                    continue
                if phys_charger in self.resources.chargers:
                    self.resources.mark_charger_vacating(phys_charger, rid, now_sim)
                    m.vacating_from_charger = phys_charger
                    m.charge_complete_pending_vacate = True
            else:
                bay_needed_urgently = m.current_wp in urgent_targeted_bays
                grace_s = 7.0 if has_waiting_wms_work else 2.5
                if not bay_needed_urgently and idle_elapsed < grace_s:
                    continue

            vacate_wp, wait_tok = self.resources.allocate_wait_bay(rid, m.current_wp, views, now_sim)
            if not vacate_wp:
                if not m.waiting_for_free_wait_bay:
                    m.waiting_for_free_wait_bay = True
                    self._log_event(
                        "WARN",
                        "TRAFFIC",
                        f"{rid} at {phys_charger or m.current_wp} cannot vacate: all waiting bays unavailable",
                        robot_id=rid,
                    )
                continue

            m.waiting_for_free_wait_bay = False
            m.vacating_to_wp = vacate_wp
            m.wait_mission_id = wait_tok
            self._dispatch_native_goal(m, "VACATE_WAIT", vacate_wp, progress=0.0)
            views = self._build_robot_resource_views()
            self._log_event(
                "INFO",
                "TRAFFIC",
                f"[NAV2_NATIVE] {rid} vacating {phys_charger or m.current_wp} -> {vacate_wp}",
                robot_id=rid,
            )

    def _progress_nav2_native_missions(self, now_sim: float) -> None:
        any_task_completed = False
        for rid, m in self.missions.items():
            leg = m.native_leg_type
            if not leg:
                continue
            t = m.telemetry
            if t.get("software_stopped") or not t.get("connected", True) or t.get("state") == "FAULT":
                continue

            st = str(t.get("state", "IDLE"))
            nav_st = str(t.get("nav_state", "IDLE"))
            target = m.native_leg_target
            atask = self.task_engine.tasks.get(m.active_task_id) if m.active_task_id else None

            if leg == "YIELD_RECOVERY":
                d_goal = (
                    math.hypot(float(t["x"]) - m.nav_dest_xyyaw[0], float(t["y"]) - m.nav_dest_xyyaw[1])
                    if m.nav_dest_xyyaw
                    else 0.0
                )
                saved = m.native_yield_resume
                winner_blocking = False
                if saved is not None and len(saved) >= 6:
                    w_id = saved[5]
                    mw = self.missions.get(w_id)
                    if mw is not None:
                        dw = math.hypot(
                            float(t["x"]) - float(mw.telemetry["x"]),
                            float(t["y"]) - float(mw.telemetry["y"]),
                        )
                        winner_blocking = dw < 2.6 and str(mw.telemetry.get("state", "")) == "NAVIGATING"
                arrived_pocket = d_goal <= 0.45 or nav_st == "SUCCEEDED"
                if (arrived_pocket and not winner_blocking) or now_sim >= m.native_yield_until_s:
                    m.native_yield_resume = None
                    if saved is not None:
                        s_leg, s_wp, s_tid, s_prog = saved[:4]
                        s_xyyaw = saved[4] if len(saved) >= 5 else None
                        if s_wp not in self.traffic.waypoints and s_xyyaw is not None:
                            self._dispatch_native_goal(
                                m, s_leg, s_wp, task_id=s_tid, progress=s_prog, custom_xyyaw=s_xyyaw
                            )
                        else:
                            self._dispatch_native_goal(m, s_leg, s_wp, task_id=s_tid, progress=s_prog)
                        self._log_event(
                            "INFO",
                            "TRAFFIC",
                            f"[NAV2_NATIVE] {rid} yield recovery done -> resuming {s_leg} -> {s_wp}",
                            robot_id=rid,
                            task_id=s_tid,
                        )
                    else:
                        m.native_leg_type = ""
                        m.native_leg_target = ""
                        m.target_wp = ""
                        self._send_agent_cmd(rid, {"action": "idle"})
                continue

            if leg == "PICKING_UP":
                if (now_sim - m.native_action_started_s) >= 2.0:
                    if atask:
                        atask.status = "IN_TRANSIT"
                        atask.phase = "TO_DROPOFF"
                        atask.progress = 0.55
                        self._dispatch_native_goal(
                            m, "TO_DROPOFF", atask.dropoff_station, task_id=atask.task_id, progress=0.55
                        )
                    else:
                        m.native_leg_type = ""
                        m.native_leg_target = ""
                        self._send_agent_cmd(rid, {"action": "idle"})
                continue

            if leg == "DROPPING_OFF":
                if (now_sim - m.native_action_started_s) >= 1.5:
                    tid_done = atask.task_id if atask else ""
                    if atask:
                        atask.status = "COMPLETED"
                        atask.phase = "DONE"
                        atask.progress = 1.0
                        atask.completed_time = now_sim
                        m.completed_tasks_count += 1
                    m.active_task_id = ""
                    m.native_leg_type = ""
                    m.native_leg_target = ""
                    m.target_wp = ""
                    m.nav_dest_name = ""
                    m.nav_dest_xyyaw = None
                    m.idle_since_sim_s = now_sim
                    self._send_agent_cmd(rid, {"action": "idle"})
                    self._log_event(
                        "INFO",
                        "TASK",
                        f"[NAV2_NATIVE] {rid} completed {tid_done} at {target}",
                        robot_id=rid,
                        task_id=tid_done,
                    )
                    any_task_completed = True
                continue

            if leg == "CHARGING":
                continue

            # Navigating legs: TO_PICKUP, TO_DROPOFF, TO_CHARGER, VACATE_WAIT, DIRECT_WAYPOINT
            if (now_sim - m.native_leg_started_s) < 0.75:
                continue

            is_station = target in self._station_dock_specs
            docked_ok = (
                is_station
                and (st == "DOCKED" or m.docking_state == "DOCKED")
                and m.docking_station == target
                and m.docking_verified
            )
            non_station_arrived = (
                (not is_station)
                and (
                    nav_st == "SUCCEEDED"
                    or (
                        m.nav_dest_xyyaw is not None
                        and math.hypot(float(t["x"]) - m.nav_dest_xyyaw[0], float(t["y"]) - m.nav_dest_xyyaw[1]) <= 0.35
                    )
                )
            )

            if docked_ok or non_station_arrived:
                if leg == "TO_PICKUP":
                    rec = self._verify_and_record_docking(m, target, "pickup", m.active_task_id, now_sim)
                    if not rec["verified"]:
                        self._send_agent_cmd(rid, {"action": "dock_at", "station_id": target})
                        continue
                    m.native_leg_type = "PICKING_UP"
                    m.native_action_started_s = now_sim
                    if atask:
                        atask.status = "PICKING_UP"
                        atask.phase = "PICKING_UP"
                        atask.payload_picked_up = True
                        atask.progress = 0.45
                    self._send_agent_cmd(
                        rid,
                        {
                            "action": "pickup",
                            "task_id": m.active_task_id,
                            "parcel_id": atask.parcel_id if atask else "PARCEL",
                            "progress": 0.45,
                        },
                    )
                elif leg == "TO_DROPOFF":
                    rec = self._verify_and_record_docking(m, target, "dropoff", m.active_task_id, now_sim)
                    if not rec["verified"]:
                        self._send_agent_cmd(rid, {"action": "dock_at", "station_id": target})
                        continue
                    m.native_leg_type = "DROPPING_OFF"
                    m.native_action_started_s = now_sim
                    if atask:
                        atask.status = "DROPPING_OFF"
                        atask.phase = "DROPPING_OFF"
                        atask.progress = 0.92
                    self._send_agent_cmd(rid, {"action": "dropoff", "task_id": m.active_task_id})
                elif leg == "TO_CHARGER":
                    rec = self._verify_and_record_docking(m, target, "charge", m.active_task_id, now_sim)
                    if not rec["verified"]:
                        self._send_agent_cmd(rid, {"action": "dock_at", "station_id": target})
                        continue
                    m.native_leg_type = "CHARGING"
                    if atask:
                        atask.status = "IN_TRANSIT"
                        atask.phase = "CHARGING"
                        atask.progress = 0.5
                    self._send_agent_cmd(rid, {"action": "start_charging", "task_id": m.active_task_id})
                    self._log_event(
                        "INFO",
                        "CHARGING",
                        f"[NAV2_NATIVE] {rid} docked verified at {target} and started charging.",
                        robot_id=rid,
                        task_id=m.active_task_id,
                    )
                elif leg in ("VACATE_WAIT", "DIRECT_WAYPOINT"):
                    if is_station:
                        self._verify_and_record_docking(m, target, "park", "", now_sim)
                    m.native_leg_type = ""
                    m.native_leg_target = ""
                    m.vacating_to_wp = ""
                    m.wait_mission_id = ""
                    m.target_wp = ""
                    m.nav_dest_name = ""
                    m.nav_dest_xyyaw = None
                    m.idle_since_sim_s = now_sim
                    self._send_agent_cmd(rid, {"action": "idle"})
                continue

            # Handle DOCKING_FAILED (e.g., physical obstacle inside bay) — never fake pickup/dropoff!
            if st == "DOCKING_FAILED" or m.docking_state == "DOCKING_FAILED":
                self._log_event(
                    "ERROR",
                    "DOCKING",
                    f"[NAV2_NATIVE] {rid} DOCKING_FAILED at {target}: {m.docking_fail_reason}",
                    robot_id=rid,
                    task_id=m.active_task_id,
                )
                if leg == "TO_CHARGER":
                    m.charge_failed_chargers.add(target)
                    self._release_charger_reservation(rid, charger_id=target, mission_id=m.charge_mission_id)
                    m.assigned_charger = ""
                    m.charge_mission_id = ""
                    if atask:
                        atask.status = "FAILED"
                    m.active_task_id = ""
                    m.charge_nav_failed_flag = True
                elif leg in ("TO_PICKUP", "TO_DROPOFF") and atask:
                    if not atask.payload_picked_up:
                        self.task_engine.reassign_task(atask.task_id, reason=f"DOCKING_FAILED at {target}")
                    else:
                        atask.status = "FAILED"
                        atask.error_message = f"DOCKING_FAILED at {target}"
                    m.active_task_id = ""
                m.native_leg_type = ""
                m.native_leg_target = ""
                m.vacating_to_wp = ""
                m.target_wp = ""
                self._send_agent_cmd(rid, {"action": "idle"})
                continue

            # Recover cleanly from Nav2 ABORTED / FAILED / REJECTED
            nav_failed = (
                nav_st.startswith("ABORTED")
                or nav_st in ("FAILED", "REJECTED", "NAV2_UNAVAILABLE")
            )
            if nav_failed and (now_sim - m.native_last_retry_s) >= 2.0:
                m.native_nav_retries += 1
                m.native_last_retry_s = now_sim
                m.replan_count += 1
                m.last_replan_reason = f"NAV2_RETRY_{nav_st}"
                if m.native_nav_retries <= 5:
                    wp = self.traffic.waypoints.get(target)
                    retry_xyyaw = (
                        (float(wp.x), float(wp.y), float(wp.yaw))
                        if wp is not None
                        else m.nav_dest_xyyaw
                    )
                    if retry_xyyaw is not None:
                        self._send_agent_cmd(
                            rid,
                            {
                                "action": "navigate_to",
                                "x": float(retry_xyyaw[0]),
                                "y": float(retry_xyyaw[1]),
                                "yaw": float(retry_xyyaw[2]),
                                "task_id": m.active_task_id,
                                "destination": target,
                                "waypoint": target,
                                "dock_station": target if is_station else "",
                                "progress": atask.progress if atask else 0.0,
                            },
                        )
                        self._log_event(
                            "WARN",
                            "TRAFFIC",
                            f"[NAV2_NATIVE] {rid} Nav2 {nav_st} -> retry #{m.native_nav_retries} to {target}",
                            robot_id=rid,
                            task_id=m.active_task_id,
                        )
                elif leg == "TO_CHARGER":
                    m.charge_failed_chargers.add(target)
                    self._release_charger_reservation(rid, charger_id=target, mission_id=m.charge_mission_id)
                    m.assigned_charger = ""
                    m.charge_mission_id = ""
                    if atask:
                        atask.status = "FAILED"
                    m.active_task_id = ""
                    m.native_leg_type = ""
                    m.native_leg_target = ""
                    m.charge_nav_failed_flag = True
                    self._send_agent_cmd(rid, {"action": "idle"})

        if any_task_completed:
            # Direct Task Continuation on the exact same tick (ZERO detour to WAIT!)
            self._dispatch_pending_tasks_nav2_native()

    def _resolve_nav2_native_conflicts(self, now_sim: float) -> None:
        """
        Minimal multi-robot conflict & deadlock recovery (Phase 7.9 Section 5):
        - Normal wide-corridor passing & obstacle avoidance is 100% autonomous (LiDAR + Costmap + MPPI).
        - Intervenes ONLY when two navigating robots are mutually stalled near each other (<1.55m,
          both |v| < 0.05 m/s for >= 2.5s):
            1) At >=2.5s: lower-priority robot pauses briefly while higher-priority robot refreshes
               NavFn A* + MPPI to route cleanly around.
            2) At >=6.0s (true head-on lock, e.g. 1.4m narrow aisle): lower-priority robot performs a
               bounded YIELD_RECOVERY backoff toward the nearest open cross-avenue / apron, then resumes.
        """
        nav_ids: list[str] = []
        for rid, m in self.missions.items():
            st = str(m.telemetry.get("state", "IDLE"))
            if (
                st == "NAVIGATING"
                and m.native_leg_type in ("TO_PICKUP", "TO_DROPOFF", "TO_CHARGER", "VACATE_WAIT", "DIRECT_WAYPOINT")
                and m.docking_state in ("IDLE", "NAVIGATING")
            ):
                nav_ids.append(rid)
                v = abs(float(m.telemetry.get("linear_vel", 0.0)))
                w = abs(float(m.telemetry.get("angular_vel", 0.0)))
                if v < 0.05 and w < 0.12:
                    if m.native_stall_since_s <= 0.0:
                        m.native_stall_since_s = now_sim
                else:
                    m.native_stall_since_s = 0.0
            else:
                m.native_stall_since_s = 0.0

        active_pairs: set[str] = set()
        for i in range(len(nav_ids)):
            for j in range(i + 1, len(nav_ids)):
                ra, rb = nav_ids[i], nav_ids[j]
                if ra in active_pairs or rb in active_pairs:
                    continue
                ma, mb = self.missions[ra], self.missions[rb]
                xa, ya = float(ma.telemetry["x"]), float(ma.telemetry["y"])
                xb, yb = float(mb.telemetry["x"]), float(mb.telemetry["y"])
                yawa, yawb = float(ma.telemetry["yaw"]), float(mb.telemetry["yaw"])
                dist = math.hypot(xa - xb, ya - yb)
                opposing = math.cos(yawa - yawb) < -0.35
                max_stall_dist = 2.35 if opposing else 1.60
                if dist > max_stall_dist:
                    continue
                stall_a = (now_sim - ma.native_stall_since_s) if ma.native_stall_since_s > 0.0 else 0.0
                stall_b = (now_sim - mb.native_stall_since_s) if mb.native_stall_since_s > 0.0 else 0.0
                if stall_a < 2.0 or stall_b < 2.0:
                    continue

                # Deterministic anti-starvation priority (longer wait/loaded/higher task prio wins)
                ka = (1 if stall_a > 12.0 else 0, *self._coop_priority_key(ra, ma))
                kb = (1 if stall_b > 12.0 else 0, *self._coop_priority_key(rb, mb))
                winner, loser = (ra, rb) if ka >= kb else (rb, ra)
                mw, ml = self.missions[winner], self.missions[loser]
                active_pairs.add(ra)
                active_pairs.add(rb)

                # Stage 2 (>= 4.0s mutual stall): execute bounded yield pull-back to off-axis open pocket!
                if min(stall_a, stall_b) >= 4.0:
                    xl, yl = float(ml.telemetry["x"]), float(ml.telemetry["y"])
                    xw, yw = float(mw.telemetry["x"]), float(mw.telemetry["y"])
                    dx, dy = xl - xw, yl - yw
                    nrm = max(0.05, math.hypot(dx, dy))
                    ux, uy = dx / nrm, dy / nrm
                    # Perpendicular right vector relative to loser retreating direction
                    px_perp, py_perp = -uy, ux
                    # Dynamic geometric pull-out candidates + off-axis cross-avenue / apron pockets
                    cand_pts = [
                        (xl + ux * 2.4 + px_perp * 1.4, yl + uy * 2.4 + py_perp * 1.4),
                        (xl + ux * 2.4 - px_perp * 1.4, yl + uy * 2.4 - py_perp * 1.4),
                        (xl + ux * 3.0, yl + uy * 3.0),
                        (8.2, 2.9),
                        (12.8, 2.9),
                        (8.2, 9.0),
                        (12.8, 9.0),
                        (8.2, 15.0),
                        (12.8, 15.0),
                        (8.2, 21.1),
                        (12.8, 21.1),
                        (15.5, 9.0),
                        (20.5, 9.0),
                        (15.5, 15.0),
                        (20.5, 15.0),
                        (23.0, 9.0),
                        (28.0, 9.0),
                        (23.0, 15.0),
                        (28.0, 15.0),
                    ]
                    best_pt = None
                    best_score = 1e9
                    for cx, cy in cand_pts:
                        if not (2.5 <= cx <= 33.5 and 2.2 <= cy <= 21.8):
                            continue
                        # Reject points inside any storage rack (+0.52m margin)
                        in_rack = any(
                            (rk["x_min"] - 0.52) <= cx <= (rk["x_max"] + 0.52)
                            and (rk["y_min"] - 0.52) <= cy <= (rk["y_max"] + 0.52)
                            for rk in self.traffic.layout.get("racks", [])
                        )
                        if in_rack:
                            continue
                        if math.hypot(cx - xw, cy - yw) < 2.2:
                            continue
                        # Prefer pockets that step laterally off the winner's forward conflict axis
                        lat_off = abs((cx - xw) * px_perp + (cy - yw) * py_perp)
                        axis_pen = 3.0 if lat_off < 1.1 else 0.0
                        d_l = math.hypot(cx - xl, cy - yl) + axis_pen
                        if d_l < best_score:
                            best_score = d_l
                            best_pt = (cx, cy)
                    if best_pt is not None:
                        atask_l = self.task_engine.tasks.get(ml.active_task_id) if ml.active_task_id else None
                        ml.native_yield_resume = (
                            ml.native_leg_type,
                            ml.native_leg_target,
                            ml.active_task_id,
                            atask_l.progress if atask_l else 0.0,
                            ml.nav_dest_xyyaw,
                            winner,
                        )
                        ml.native_yield_until_s = now_sim + 14.0
                        ml.replan_count += 1
                        ml.last_replan_reason = f"DEADLOCK_YIELD_TO_{winner}"
                        yaw_away = math.atan2(best_pt[1] - yl, best_pt[0] - xl)
                        self._dispatch_native_goal(
                            ml,
                            "YIELD_RECOVERY",
                            ml.native_leg_target,
                            task_id=ml.active_task_id,
                            custom_xyyaw=(best_pt[0], best_pt[1], yaw_away),
                        )
                        self._log_event(
                            "WARN",
                            "TRAFFIC",
                            f"[NAV2_NATIVE] Mutual stall ({dist:.2f}m, {min(stall_a, stall_b):.1f}s) {winner} vs {loser} "
                            f"-> {loser} backing off to ({best_pt[0]:.1f},{best_pt[1]:.1f})",
                            robot_id=loser,
                            task_id=ml.active_task_id,
                        )
                else:
                    # Stage 1 (2.5-6.0s): brief pause on lower-priority robot so winner's MPPI/NavFn passes cleanly
                    self._send_agent_cmd(loser, {"action": "set_coop_speed_scale", "scale": 0.0, "ttl_s": 1.6})
                    if (now_sim - mw.native_last_retry_s) >= 2.5 and mw.native_leg_target in self.traffic.waypoints:
                        mw.native_last_retry_s = now_sim
                        mw.replan_count += 1
                        mw.last_replan_reason = f"CONFLICT_PASS_{loser}"
                        wp = self.traffic.waypoints[mw.native_leg_target]
                        self._send_agent_cmd(
                            winner,
                            {
                                "action": "navigate_to",
                                "x": float(wp.x),
                                "y": float(wp.y),
                                "yaw": float(wp.yaw),
                                "task_id": mw.active_task_id,
                                "destination": mw.native_leg_target,
                                "waypoint": mw.native_leg_target,
                                "dock_station": mw.native_leg_target if mw.native_leg_target in self._station_dock_specs else "",
                            },
                        )

    def _tick_nav2_native(self) -> None:
        now_sim = self._now_sim()
        views = self._reconcile_resources()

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

        # Safe fault handling: reassign pre-pickup tasks if an individual robot faults
        for rid in faulted:
            m = self.missions[rid]
            if m.active_task_id and not self.fleet_stopped:
                task = self.task_engine.tasks.get(m.active_task_id)
                if task and task.status not in ("COMPLETED", "CANCELLED", "FAILED"):
                    if task.source == "charging":
                        task.status = "CANCELLED"
                        if not self.resources.get_physically_occupied_charger(rid):
                            self._release_charger_reservation(rid, charger_id=m.assigned_charger, mission_id=m.charge_mission_id)
                        m.assigned_charger = ""
                        m.charge_mission_id = ""
                        m.active_task_id = ""
                        m.native_leg_type = ""
                        m.native_leg_target = ""
                    elif not task.payload_picked_up:
                        self.task_engine.reassign_task(task.task_id, reason=f"{rid} stopped/faulted")
                        m.active_task_id = ""
                        m.native_leg_type = ""
                        m.native_leg_target = ""
                        m.target_wp = ""
                        self._log_event(
                            "WARN",
                            "TASK",
                            f"[NAV2_NATIVE] Reassigned {task.task_id} from faulted/stopped {rid} -> PENDING",
                            robot_id=rid,
                            task_id=task.task_id,
                        )

        views = self._check_battery_and_charging_native(views)
        self._dispatch_pending_tasks_nav2_native()
        self._progress_nav2_native_missions(now_sim)
        self._maybe_vacate_idle_robots_native(views)
        self._resolve_nav2_native_conflicts(now_sim)
        self._update_robot_diagnostics()

    def _fleet_tick(self) -> None:
        with self._lock:
            if not self.enable_rmf:
                self._tick_nav2_native()
                return
            # Legacy Open-RMF mode (opt-in via enable_rmf:=true)
            views = self._reconcile_resources()
            self._tick_corridor_blockages_and_narrow_control()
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

        now_sim_snap = self._now_sim()
        elapsed_sim = max(1.0, now_sim_snap - self._sim_start_s) if self._sim_start_s > 0.0 else 1.0
        tm_sum = self.task_engine.summary_metrics()
        tot_loaded = round(sum(m.loaded_distance_m for m in self.missions.values()), 2)
        tot_empty = round(sum(m.empty_distance_m for m in self.missions.values()), 2)
        tot_dist = round(tot_loaded + tot_empty, 2)
        deadhead_pct = round((tot_empty / tot_dist) * 100.0, 1) if tot_dist > 0.1 else 0.0
        avg_util = round(
            sum(float(m.telemetry.get("utilization_pct", 0.0)) for m in self.missions.values())
            / max(1, len(self.missions)),
            1,
        )
        tot_replans = sum(m.replan_count for m in self.missions.values())
        tot_wait = round(sum(float(m.telemetry.get("waiting_time_s", 0.0)) for m in self.missions.values()), 2)
        tot_nav_goals = sum(m.nav2_goals_sent for m in self.missions.values())
        tot_nav_cancels = sum(m.nav2_goals_cancelled for m in self.missions.values())
        tot_unnec_stops = sum(m.unnecessary_stops_count for m in self.missions.values())
        throughput_hr = round((float(tm_sum.get("completed_tasks", 0)) / elapsed_sim) * 3600.0, 1)

        snapshot = {
            "timestamp": round(time.time(), 3),
            "sim_time_s": round(now_sim_snap, 3),
            "fleet_name": self.fleet_name,
            "profile_name": self.profile_name,
            "sim_engine": self.sim_engine,
            "warehouse_layout": self.warehouse_layout_name,
            "coordination_mode": "nav2_native" if not self.enable_rmf else self.task_engine.coordination_mode,
            "navigation_mode": self.navigation_mode,
            "controller_type": self.controller_type,
            "planner_type": self.planner_type,
            "rmf_enabled": self.enable_rmf,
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
                "active_mutex_locks": len(self._rmf_mutex_owners),
            },
            "amr_metrics": {
                "coordination_mode": self.task_engine.coordination_mode,
                "navigation_mode": self.navigation_mode,
                "controller_type": self.controller_type,
                "throughput_tasks_per_hr": throughput_hr,
                "total_distance_m": tot_dist,
                "loaded_distance_m": tot_loaded,
                "empty_distance_m": tot_empty,
                "deadhead_ratio_pct": deadhead_pct,
                "fleet_utilization_pct": avg_util,
                "total_waiting_time_s": tot_wait,
                "total_replans": tot_replans,
                "blocked_aisle_count": len(self.traffic.blocked_edges),
                "total_nav2_goals_sent": tot_nav_goals,
                "total_nav2_goals_cancelled": tot_nav_cancels,
                "total_unnecessary_stops": tot_unnec_stops,
            },
            "corridor_network": self.corridors.snapshot(),
            "docking_records": self._docking_records[-50:],
            "auto_tasks_enabled": self.task_engine.auto_enabled,
            "auto_interval_s": self.task_engine.auto_interval_s,
            "task_seed": self.task_engine.seed,
            "robots": {rid: m.telemetry for rid, m in self.missions.items()},
            "tasks": [t.to_dict() for t in self.task_engine.tasks.values()],
            "task_metrics": tm_sum,
            "traffic": {**tr, "nav_detour_count": int(getattr(self, "_nav_detour_count", 0))},
            "chargers": self.resources.chargers_snapshot(),
            "waiting_bays": self.resources.waiting_bays_snapshot(),
            "work_stations": self.resources.work_stations_snapshot(),
            "charging_queue": self.resources.charging_queue_snapshot(now_sim_snap),
            "ros_container_metrics": dict(self._ros_container_metrics),
            "events_seq": self._events_seq,
            "events": events_payload,
        }
        if self.enable_rmf and self._snapshot_tick_count % 10 == 1:
            self._publish_corridor_constraints(force=True)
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
                        if not self.enable_rmf and m.native_leg_type in ("TO_PICKUP", "TO_DROPOFF", "TO_CHARGER", "VACATE_WAIT", "DIRECT_WAYPOINT") and m.native_leg_target:
                            self._dispatch_native_goal(m, m.native_leg_type, m.native_leg_target, task_id=m.active_task_id)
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
                        if not self.enable_rmf and m.native_leg_type in ("TO_PICKUP", "TO_DROPOFF", "TO_CHARGER", "VACATE_WAIT", "DIRECT_WAYPOINT") and m.native_leg_target:
                            self._dispatch_native_goal(m, m.native_leg_type, m.native_leg_target, task_id=m.active_task_id)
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
                    if ok and task:
                        if self.enable_rmf and task.rmf_task_id:
                            self._publish_rmf_cancel_task(task.rmf_task_id, ["operator_cancel"], wms_task_id=target)
                        elif not self.enable_rmf and task.assigned_robot in self.missions:
                            mr = self.missions[task.assigned_robot]
                            if mr.active_task_id == target:
                                mr.active_task_id = ""
                                mr.native_leg_type = ""
                                mr.native_leg_target = ""
                                mr.target_wp = ""
                                mr.nav_dest_name = ""
                                mr.nav_dest_xyyaw = None
                                self._send_agent_cmd(task.assigned_robot, {"action": "idle"})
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
                                    m.native_leg_type = ""
                                    m.native_leg_target = ""
                                    ctask = self.task_engine.create_charging_task(target, charger, now_s=now_sim)
                                    ok_chg = (
                                        self._dispatch_direct_rmf_charge(m, charger, ctask, token)
                                        if self.enable_rmf
                                        else self._dispatch_native_charge(m, charger, ctask, token)
                                    )
                                    if ok_chg:
                                        resp.success, resp.message = True, f"Sending {target} to {charger}"
                                        resp.result_json = json.dumps({"charger": charger, "task_id": ctask.task_id, "mission_id": token})
                                    else:
                                        ctask.status = "FAILED"
                                        self._release_charger_reservation(target, charger_id=charger, mission_id=token)
                                        resp.success, resp.message = False, "Charger dispatch failed"
                            else:
                                ctask = self.task_engine.create_charging_task(target, charger, now_s=now_sim)
                                ok_chg = (
                                    self._dispatch_direct_rmf_charge(m, charger, ctask, token)
                                    if self.enable_rmf
                                    else self._dispatch_native_charge(m, charger, ctask, token)
                                )
                                if ok_chg:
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
                                    resp.success, resp.message = False, "Charger dispatch failed"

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

                elif cmd == "send_pose":
                    m = self.missions.get(target)
                    if not m or self.enable_rmf:
                        resp.success, resp.message = False, f"Invalid robot ({target}) or RMF mode active"
                    elif m.active_task_id or m.telemetry.get("has_payload"):
                        resp.success = False
                        resp.message = f"Robot {target} is busy ({m.active_task_id}); cannot override with raw pose"
                    else:
                        gx = float(payload.get("x", 0.0))
                        gy = float(payload.get("y", 0.0))
                        gyaw = float(payload.get("yaw", 0.0))
                        label = str(payload.get("label", f"POSE_{gx:.1f}_{gy:.1f}"))
                        ok_p = self._dispatch_native_goal(
                            m, "DIRECT_WAYPOINT", label, custom_xyyaw=(gx, gy, gyaw)
                        )
                        if ok_p:
                            resp.success, resp.message = True, f"Directing {target} to ({gx:.2f},{gy:.2f},{gyaw:.2f})"
                        else:
                            resp.success, resp.message = False, f"Failed to dispatch pose for {target}"

                elif cmd == "send_waypoint":
                    m = self.missions.get(target)
                    wp = str(payload.get("waypoint", ""))
                    if not m or wp not in self.traffic.waypoints:
                        resp.success, resp.message = False, f"Invalid robot ({target}) or waypoint ({wp})"
                    elif m.active_task_id or m.telemetry.get("has_payload"):
                        resp.success = False
                        resp.message = f"Robot {target} is busy ({m.active_task_id}); cannot override with raw waypoint"
                    elif not self.enable_rmf:
                        ok_wp = self._dispatch_native_goal(m, "DIRECT_WAYPOINT", wp)
                        if ok_wp:
                            resp.success, resp.message = True, f"Directing {target} to {wp} via Nav2-Native"
                        else:
                            resp.success, resp.message = False, f"Failed to dispatch Nav2 waypoint {wp} for {target}"
                    elif not self.rmf_adapter_active or m.easy_handle is None:
                        resp.success, resp.message = False, "RMF EasyFullControl unavailable"
                    else:
                        ok_wp = self._submit_direct_go_to_place(m, wp, category_tag="direct_waypoint", is_vacate=False)
                        if ok_wp:
                            resp.success, resp.message = True, f"Directing {target} to {wp} via Open-RMF"
                        else:
                            resp.success, resp.message = False, f"Failed to submit Open-RMF direct waypoint {wp} for {target}"

                elif cmd == "set_coordination_mode":
                    mode = str(payload.get("mode", "amr_intelligent")).strip().lower()
                    if mode not in ("amr_intelligent", "agv_baseline"):
                        resp.success, resp.message = False, f"Invalid coordination mode: {mode}"
                    else:
                        self.task_engine.coordination_mode = mode
                        self._log_event("INFO", "SYSTEM", f"Coordination mode set to {mode}")
                        resp.success, resp.message = True, f"Coordination mode={mode}"

                elif cmd == "set_navigation_mode":
                    nmode = str(payload.get("mode", "corridor_continuous")).strip().lower()
                    if nmode not in ("corridor_continuous", "waypoint_legacy"):
                        resp.success, resp.message = False, f"Invalid navigation mode: {nmode}"
                    else:
                        self.navigation_mode = nmode
                        for om in self.missions.values():
                            om.cont_segment_key = ""
                            om.cont_segment_wps = []
                            om.cont_segment_end_wp = ""
                            om.nav_cmd_sent_key = ""
                        self._log_event("INFO", "SYSTEM", f"Navigation mode set to {nmode}")
                        resp.success, resp.message = True, f"Navigation mode={nmode}"

                elif cmd == "set_lane_blocked":
                    u = str(payload.get("from_wp", "")).strip()
                    v = str(payload.get("to_wp", "")).strip()
                    blocked = bool(payload.get("blocked", True))
                    reason = str(payload.get("reason", "Operator blocked corridor" if blocked else ""))
                    bidir = bool(payload.get("bidirectional", True))
                    bstate = str(payload.get("state", BLOCK_OPERATOR)).strip().upper()
                    ttl_ov = float(payload["ttl_s"]) if "ttl_s" in payload and payload["ttl_s"] is not None else None
                    if self._set_corridor_blocked(
                        u,
                        v,
                        blocked,
                        reason=reason,
                        bidirectional=bidir,
                        blockage_state=bstate,
                        ttl_override_s=ttl_ov,
                    ):
                        if blocked:
                            self._trigger_replan_affected(reason=f"BLOCKED_AISLE({u}<->{v})", blocked_edge=(u, v))
                        self._log_event(
                            "WARN" if blocked else "INFO",
                            "AMR_REPLAN",
                            f"Corridor {u}<->{v} {'BLOCKED (' + bstate + ')' if blocked else 'UNBLOCKED'} ({reason or 'cleared'})",
                        )
                        resp.success, resp.message = True, f"Corridor {u}<->{v} blocked={blocked} ({bstate})"
                    else:
                        resp.success, resp.message = False, f"Invalid corridor lane {u}->{v}"

                elif cmd == "clear_blocked_lanes":
                    for (u, v) in list(self.traffic.blocked_edges.keys()):
                        self._set_corridor_blocked(u, v, False, bidirectional=True)
                    self.corridors.blockages.clear()
                    self._fault_blocked_edges.clear()
                    resp.success, resp.message = True, "Cleared all blocked corridor lanes"

                elif cmd == "clear_operator_assist":
                    if target in self.missions:
                        m = self.missions[target]
                        m.operator_assist_required = False
                        m.operator_assist_reason = ""
                        m.telemetry["operator_assist_required"] = False
                        m.telemetry["operator_assist_reason"] = ""
                        self.corridors.reset_recovery_retries(target)
                        resp.success, resp.message = True, f"Cleared operator assist flag for {target}"
                    else:
                        resp.success, resp.message = False, f"Unknown robot {target}"

                elif cmd == "inject_fault":
                    if target not in self.missions:
                        resp.success, resp.message = False, f"Unknown robot {target}"
                    else:
                        reason = str(payload.get("reason", f"Simulated drive fault on {target}"))
                        self._send_agent_cmd(target, {"action": "set_fault", "reason": reason})
                        self.missions[target].nav_cmd_sent_key = ""
                        self._log_event("ERROR", "SAFETY", f"FAULT injected on {target}: {reason}", robot_id=target)
                        resp.success, resp.message = True, f"Injected FAULT on {target}"

                elif cmd == "clear_fault":
                    if target not in self.missions:
                        resp.success, resp.message = False, f"Unknown robot {target}"
                    else:
                        self._send_agent_cmd(target, {"action": "resume_robot"})
                        m = self.missions[target]
                        m.nav_cmd_sent_key = ""
                        m.resume_grace_until_sim_s = self._now_sim() + 2.5
                        m.telemetry["software_stopped"] = False
                        m.telemetry["state"] = "IDLE"
                        self._log_event("INFO", "SAFETY", f"Cleared FAULT on {target}", robot_id=target)
                        resp.success, resp.message = True, f"Cleared FAULT on {target}"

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
