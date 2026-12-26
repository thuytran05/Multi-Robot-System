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
from pathlib import Path
import threading
import time
from typing import Any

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
    nav2_path_xy: list[list[float]] = field(default_factory=list)
    nav2_path_seq: int = 0
    # Post-delivery waiting-bay vacate & real idle diagnostics
    vacating_to_wp: str = ""
    vacating_rmf_task_id: str = ""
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
        self.charger_occupants: dict[str, str] = {}  # charger_id -> robot_id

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
                    "route_waypoints": [],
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

            # Register every robot as a real Open-RMF traffic schedule participant
            for rid, m in self.missions.items():
                t = m.telemetry
                init_state = easy.RobotState(
                    "L1",
                    np.array([float(t["x"]), float(t["y"]), float(t["yaw"])], dtype=float),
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
                m.nav_exec = exec_handle
                m.nav_dest_name = str(dest.name)
                m.nav_dest_xyyaw = (float(pos[0]), float(pos[1]), float(pos[2]))
                m.current_activity = exec_handle.identifier
                m.nav_cmd_sent_key = ""
                m.hold_requested = False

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
                if resp.get("success"):
                    self._log_event(
                        "INFO",
                        "RMF",
                        f"Open-RMF confirmed cancellation for {cancel_wms_tid}",
                        task_id=cancel_wms_tid,
                    )
                    if ctask and ctask.rmf_cancel_pending and ctask.status == "DISPATCHED":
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
                    if ctask:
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
                            if am.vacating_rmf_task_id and am.easy_handle is not None:
                                try:
                                    am.easy_handle.more().cancel_task(
                                        am.vacating_rmf_task_id, ["preempt_for_wms_task"], lambda _ok: None
                                    )
                                except Exception:
                                    pass
                            am.active_task_id = wms_tid
                            am.target_wp = task.pickup_station
                            am.vacating_to_wp = ""
                            am.vacating_rmf_task_id = ""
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
            target_xy = None
            if m.nav_dest_xyyaw is not None:
                target_xy = [round(m.nav_dest_xyyaw[0], 3), round(m.nav_dest_xyyaw[1], 3)]
            elif m.target_wp and m.target_wp in self.traffic.waypoints:
                twp = self.traffic.waypoints[m.target_wp]
                target_xy = [round(twp.x, 3), round(twp.y, 3)]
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
                "route_waypoints": list(m.route_preview),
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
    # Charger Allocation & Direct Open-RMF Charging Requests
    # ==========================================================================
    def _allocate_free_charger(self, robot_id: str, rx: float, ry: float) -> str | None:
        for cid, owner in self.charger_occupants.items():
            if owner == robot_id:
                return cid
        free = [c for c in self.charger_stations if c not in self.charger_occupants]
        if not free:
            return None
        chosen = min(
            free,
            key=lambda c: math.hypot(
                self.traffic.waypoints[c].x - rx, self.traffic.waypoints[c].y - ry
            ),
        )
        self.charger_occupants[chosen] = robot_id
        return chosen

    def _release_charger(self, robot_id: str) -> None:
        for cid in list(self.charger_occupants.keys()):
            if self.charger_occupants[cid] == robot_id:
                del self.charger_occupants[cid]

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
                    if is_vacate:
                        m.vacating_rmf_task_id = rmf_tid
                    self._log_event(
                        "INFO",
                        "RMF",
                        f"Open-RMF accepted direct {category_tag} for {m.robot_id} -> {target_wp} ({rmf_tid})",
                        robot_id=m.robot_id,
                    )
                else:
                    if is_vacate:
                        m.vacating_to_wp = ""
                        m.vacating_rmf_task_id = ""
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
            return True
        except Exception as exc:
            self.get_logger().warning(f"Failed direct {category_tag} for {m.robot_id} -> {target_wp}: {exc}")
            return False

    def _dispatch_direct_rmf_charge(self, m: RobotMissionState, charger: str, ctask: SortingTask) -> bool:
        if not self.rmf_adapter_active or m.easy_handle is None:
            return False
        # Exclude charging robot from Open-RMF sorting task bids until charged!
        self._set_robot_dispatch_commission(m, False)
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
                        m.target_wp = ""
                    self._release_charger(m.robot_id)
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
        m.target_wp = charger
        m.vacating_to_wp = ""
        m.vacating_rmf_task_id = ""
        return True

    def _check_battery_and_charging(self) -> None:
        now_sim = self._now_sim()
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
                if is_charge_task and active_task:
                    active_task.status = "COMPLETED"
                    active_task.progress = 1.0
                    active_task.completed_time = now_sim
                m.active_task_id = ""
                m.assigned_charger = ""
                m.target_wp = ""
                m.idle_since_sim_s = now_sim
                self._release_charger(rid)
                self._send_agent_cmd(rid, {"action": "idle"})
                self._set_robot_dispatch_commission(m, True)
                self._log_event(
                    "INFO",
                    "CHARGING",
                    f"{rid} finished charging ({bat:.1f}%) and returned to fleet.",
                    robot_id=rid,
                )
                continue

            # Synchronize Open-RMF dispatch commission with battery & charging eligibility
            if t.get("is_charging") or is_charge_task or bat < self.low_bat_pct:
                self._set_robot_dispatch_commission(m, False)
            elif not m.decommissioned:
                self._set_robot_dispatch_commission(m, True)

            # If RMF natively docked a low-battery robot at a charger waypoint, engage charging
            if (
                not t.get("is_charging")
                and bat < self.full_bat_pct
                and m.nav_exec is None
                and m.action_exec is None
                and m.current_wp in self.charger_stations
                and bat <= self.low_bat_pct + 2.0
            ):
                cwp = self.traffic.waypoints[m.current_wp]
                if math.hypot(float(t["x"]) - cwp.x, float(t["y"]) - cwp.y) < 0.45:
                    self.charger_occupants[m.current_wp] = rid
                    m.assigned_charger = m.current_wp
                    self._set_robot_dispatch_commission(m, False)
                    self._send_agent_cmd(rid, {"action": "start_charging", "task_id": m.active_task_id})
                    self._log_event(
                        "INFO",
                        "CHARGING",
                        f"{rid} docked at {m.current_wp} (RMF native retreat) and started charging.",
                        robot_id=rid,
                    )
                    continue

            # Trigger automatic charging when idle, no payload, and below low threshold
            if (
                bat <= self.low_bat_pct
                and not m.active_task_id
                and not t.get("is_charging")
                and not t.get("has_payload")
                and m.action_exec is None
            ):
                charger = self._allocate_free_charger(rid, float(t["x"]), float(t["y"]))
                if charger:
                    ctask = self.task_engine.create_charging_task(rid, charger, now_s=now_sim)
                    if self._dispatch_direct_rmf_charge(m, charger, ctask):
                        self._log_event(
                            "WARN",
                            "CHARGING",
                            f"{rid} low battery ({bat:.1f}%) -> Open-RMF charging task {ctask.task_id} to {charger}",
                            robot_id=rid,
                            task_id=ctask.task_id,
                        )
                    else:
                        ctask.status = "FAILED"
                        self._release_charger(rid)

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

    def _maybe_vacate_idle_robots(self) -> None:
        """
        Post-delivery waiting-bay management (Phase 7.2 Section 3.3):
        - If a robot finished dropoff and immediately receives another WMS task from Open-RMF,
          it leaves directly for the next pickup without detouring.
        - If it remains IDLE inside a sorting or inbound station bay for >= 3.0s with no task
          (OR immediately if another active task targets that exact bay), dispatch a valid
          Open-RMF `compose` go_to_place request to the nearest free waiting bay (`WAIT_*`)
          so dead-end station bays and aisles stay clear.
        """
        if self.fleet_stopped or not self.rmf_adapter_active or not self.waiting_stations:
            return
        now_sim = self._now_sim()
        station_set = set(self.sorting_stations) | set(self.inbound_stations)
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
                    m.vacating_to_wp = ""
                    m.vacating_rmf_task_id = ""
                else:
                    vwp = self.traffic.waypoints.get(m.vacating_to_wp)
                    if vwp and m.nav_exec is None:
                        d_vac = math.hypot(float(m.telemetry["x"]) - vwp.x, float(m.telemetry["y"]) - vwp.y)
                        if d_vac < 0.55:
                            m.vacating_to_wp = ""
                            m.vacating_rmf_task_id = ""
                            m.target_wp = ""
                continue

            if (
                m.active_task_id
                or m.decommissioned
                or m.nav_exec is not None
                or m.action_exec is not None
                or m.telemetry.get("software_stopped")
                or not m.telemetry.get("connected", True)
                or m.telemetry.get("has_payload")
                or m.telemetry.get("state") in ("FAULT", "SAFE_STOP", "CHARGING", "NAVIGATING")
                or float(m.telemetry.get("battery_pct", 100.0)) < self.low_bat_pct
            ):
                continue

            if m.current_wp not in station_set:
                continue

            st_wp = self.traffic.waypoints.get(m.current_wp)
            if not st_wp:
                continue
            rx, ry = float(m.telemetry["x"]), float(m.telemetry["y"])
            if math.hypot(rx - st_wp.x, ry - st_wp.y) > 0.85:
                continue

            if m.idle_since_sim_s <= 0.0:
                m.idle_since_sim_s = now_sim

            # Vacate immediately if another active task needs this bay, else after 3.0s grace
            # (allowing Open-RMF to award any compatible pending task directly first).
            bay_needed_by_other = m.current_wp in targeted_bays
            idle_elapsed = now_sim - m.idle_since_sim_s
            if not bay_needed_by_other and idle_elapsed < 3.0:
                continue

            occupied_waits = {
                om.current_wp for om in self.missions.values() if om.current_wp in self.waiting_stations
            } | {
                om.target_wp for om in self.missions.values() if om.target_wp in self.waiting_stations
            } | {
                om.vacating_to_wp for om in self.missions.values() if om.vacating_to_wp in self.waiting_stations
            }
            free_waits = [w for w in self.waiting_stations if w not in occupied_waits]
            candidates = free_waits if free_waits else list(self.waiting_stations)
            vacate_wp = min(
                candidates,
                key=lambda w: math.hypot(
                    self.traffic.waypoints[w].x - rx, self.traffic.waypoints[w].y - ry
                ),
            )
            self._submit_direct_go_to_place(m, vacate_wp, category_tag="vacate_bay", is_vacate=True)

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

        # Handle faulted/stopped robots: decommission in RMF, hold occupied zone, reassign pre-pickup tasks
        for rid, m in self.missions.items():
            if rid in faulted:
                if not m.decommissioned and m.easy_handle is not None:
                    try:
                        m.easy_handle.more().unstable_decommission()
                        t = m.telemetry
                        m.easy_handle.more().unstable_declare_holding(
                            "L1",
                            np.array([float(t["x"]), float(t["y"]), float(t["yaw"])], dtype=float),
                            30.0,
                        )
                        m.decommissioned = True
                    except Exception:
                        pass
                if m.active_task_id and not self.fleet_stopped:
                    task = self.task_engine.tasks.get(m.active_task_id)
                    if task and task.status not in ("COMPLETED", "CANCELLED", "FAILED"):
                        rmf_tid = task.rmf_task_id
                        reassigned = self.task_engine.reassign_task(
                            task.task_id, reason=f"{rid} stopped/faulted"
                        )
                        if rmf_tid and m.easy_handle is not None:
                            try:
                                m.easy_handle.more().kill_task(rmf_tid, ["safety_stop"], lambda _ok: None)
                            except Exception:
                                pass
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
                    try:
                        m.easy_handle.more().unstable_recommission()
                        m.decommissioned = False
                    except Exception:
                        pass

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
                m.active_task_id = ""
                m.target_wp = ""
                m.route_preview = []
                m.nav_exec = None
                m.nav_dest_xyyaw = None
                m.action_exec = None
                self._release_charger(rid)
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
                            if atask:
                                atask.status = "COMPLETED"
                                atask.progress = 1.0
                                atask.completed_time = now_sim
                            m.active_task_id = ""
                            m.assigned_charger = ""
                            m.target_wp = ""
                            m.route_preview = []
                            m.rmf_itinerary_xy = []
                            m.rmf_itinerary_seq += 1
                            m.nav2_path_xy = []
                            m.nav2_path_seq += 1
                            m.idle_since_sim_s = now_sim
                            self._release_charger(rid)
                            self._send_agent_cmd(rid, {"action": "idle"})
                            m.action_exec.finished()
                            m.action_exec = None
                            m.action_cmd_sent = False
                            self._set_robot_dispatch_commission(m, True)
                            self._log_event(
                                "INFO",
                                "CHARGING",
                                f"{rid} finished charging ({bat:.1f}%) and returned to fleet.",
                                robot_id=rid,
                                task_id=wms_tid,
                            )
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
                arrive_tol = 0.35 if self.sim_engine == "gazebo" else 0.24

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

                # Update route preview purely for Dashboard Live Map visualization
                if m.target_wp and m.current_wp in self.traffic.waypoints and m.target_wp in self.traffic.waypoints:
                    m.route_preview = self.traffic.plan_route(m.current_wp, m.target_wp)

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

        # Independent Progress, No-Progress Timeout & Livelock Auditing (with RMF replan recovery!)
        stalled, livelocked = self.traffic.monitor_progress(now_sim, active_nav_poses, active_nav_wps)
        for rid in set(stalled + livelocked):
            m = self.missions.get(rid)
            if not m:
                continue
            reason = "NO_PROGRESS" if rid in stalled else "LIVELOCK"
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
            self._check_battery_and_charging()
            self._dispatch_pending_tasks_to_rmf()
            self._maybe_vacate_idle_robots()
            self._sync_rmf_and_execute()
            self._update_robot_diagnostics()

    def _snapshot_tick(self) -> None:
        with self._lock:
            self._publish_snapshots()

    def _heartbeat_tick(self) -> None:
        msg = String()
        msg.data = json.dumps({"ts": time.time(), "fleet": self.fleet_name, "stopped": self.fleet_stopped})
        self.heartbeat_pub.publish(msg)

    def _publish_snapshots(self) -> None:
        tr = self.traffic.snapshot()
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
            "traffic": tr,
            "chargers": {
                cid: {
                    "x": self.traffic.waypoints[cid].x,
                    "y": self.traffic.waypoints[cid].y,
                    "occupied_by": self.charger_occupants.get(cid, ""),
                    "status": "OCCUPIED" if cid in self.charger_occupants else "AVAILABLE",
                }
                for cid in self.charger_stations
            },
            "events": self.events[-100:],
        }
        smsg = String()
        smsg.data = json.dumps(snapshot)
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
                        # Cancel inside Open-RMF task dispatcher & robot handle
                        if task.assigned_robot and task.assigned_robot in self.missions:
                            m = self.missions[task.assigned_robot]
                            if m.easy_handle is not None:
                                try:
                                    m.easy_handle.more().cancel_task(
                                        task.rmf_task_id,
                                        ["operator_cancel"],
                                        lambda ok_ack, tid=target: self._log_event(
                                            "INFO" if ok_ack else "WARN",
                                            "RMF",
                                            f"RobotUpdateHandle.cancel_task ack for {tid}: {ok_ack}",
                                            task_id=tid,
                                        ),
                                    )
                                except Exception:
                                    pass
                        creq_id = f"cancel-{target}-{int(time.time()*1000)}"
                        self._cancel_req_to_wms_task[creq_id] = target
                        creq = ApiRequest()
                        creq.request_id = creq_id
                        creq.json_msg = json.dumps({
                            "type": "cancel_task_request",
                            "task_id": task.rmf_task_id,
                            "labels": ["operator_cancel"],
                        })
                        self.rmf_api_req_pub.publish(creq)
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
                    if not m:
                        resp.success, resp.message = False, f"Unknown robot {target}"
                    elif m.telemetry.get("has_payload"):
                        resp.success = False
                        resp.message = (
                            f"Cannot send {target} to charger while carrying parcel "
                            f"{m.telemetry.get('payload_id')}. Complete dropoff first."
                        )
                    else:
                        # Cleanly re-queue any pre-pickup active task before charging
                        if m.active_task_id:
                            old_task = self.task_engine.tasks.get(m.active_task_id)
                            if old_task and old_task.source != "charging":
                                if old_task.rmf_task_id and m.easy_handle is not None:
                                    try:
                                        m.easy_handle.more().cancel_task(
                                            old_task.rmf_task_id, ["preempt_for_charge"], lambda _r: None
                                        )
                                    except Exception:
                                        pass
                                self.task_engine.reassign_task(
                                    old_task.task_id, reason=f"{target} redirected to charger"
                                )
                                m.active_task_id = ""
                        charger = self._allocate_free_charger(
                            target, float(m.telemetry["x"]), float(m.telemetry["y"])
                        )
                        if not charger:
                            resp.success, resp.message = False, "No free charging bays available"
                        else:
                            ctask = self.task_engine.create_charging_task(
                                target, charger, now_s=self._now_sim()
                            )
                            if self._dispatch_direct_rmf_charge(m, charger, ctask):
                                self._log_event(
                                    "INFO",
                                    "CHARGING",
                                    f"Manual charge command: {target} -> {charger} ({ctask.task_id})",
                                    robot_id=target,
                                    task_id=ctask.task_id,
                                )
                                resp.success, resp.message = True, f"Sending {target} to {charger}"
                            else:
                                ctask.status = "FAILED"
                                self._release_charger(target)
                                resp.success, resp.message = False, "RMF EasyFullControl unavailable"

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
