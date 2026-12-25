"""
Open-RMF Fleet Adapter & Industrial Traffic/Task Supervisor (`amr_fleet_adapter`).

Centralized Fleet Management Layer:
  - Bridges live robot telemetry (`/fleet/robot_telemetry`) to Open-RMF (`rmf_fleet_msgs/FleetState`
    and optional `rmf_adapter` EasyFullControl handle when RMF schedule node is active).
  - Runs `TrafficCoordinator` over `config/warehouse/warehouse_layout.yaml` for intersection,
    narrow-aisle mutex, following clearance, deadlock detection/recovery, and fault zone locks.
  - Runs `TaskEngine` for priority + battery/ETA-aware sorting task allocation, WMS `/wms/orders`
    ingestion, cancellation, pause/resume, reassignment, and exclusive charging bay allocation.
  - Exposes `/fleet/control` (`amr_interfaces/srv/FleetControl`) for Backend, Dashboard, & QA.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
import math
from pathlib import Path
import time
from typing import Any

from amr_fleet_adapter.traffic_coordinator import TrafficCoordinator
from amr_interfaces.msg import RobotTelemetry, TrafficState
from amr_interfaces.srv import FleetControl
from amr_task_manager.task_engine import SortingTask, TaskEngine
import rclpy
from rclpy.node import Node
from rmf_fleet_msgs.msg import FleetState, Location, RobotMode, RobotState
from std_msgs.msg import String
import yaml


@dataclass
class RobotMissionState:
    robot_id: str
    default_charger: str
    route: list[str] = field(default_factory=list)
    route_index: int = 0
    current_wp: str = ""
    target_wp: str = ""
    active_task_id: str = ""
    assigned_charger: str = ""
    dwell_until: float = 0.0
    last_command_sent_wp: str = ""
    last_command_sent_wall: float = 0.0
    last_telemetry_wall: float = 0.0
    telemetry: dict[str, Any] = field(default_factory=dict)


class FleetAdapterNode(Node):
    def __init__(self) -> None:
        super().__init__("amr_fleet_adapter")

        self.declare_parameter("fleet_config", "/workspace/config/fleet/standard_5.yaml")
        self.declare_parameter("layout_config", "/workspace/config/warehouse/warehouse_layout.yaml")
        self.declare_parameter("rmf_fleet_config", "/workspace/config/rmf/fleet_config.yaml")
        self.declare_parameter("rmf_nav_graph", "/workspace/config/rmf/warehouse_nav_graph.yaml")
        self.declare_parameter("task_seed", 42)
        self.declare_parameter("auto_tasks", False)
        self.declare_parameter("auto_interval_s", 12.0)
        self.declare_parameter("enable_rmf_easy_control", True)

        fleet_path = Path(str(self.get_parameter("fleet_config").value))
        layout_path = Path(str(self.get_parameter("layout_config").value))
        self.rmf_fleet_cfg_path = Path(str(self.get_parameter("rmf_fleet_config").value))
        self.rmf_nav_graph_path = Path(str(self.get_parameter("rmf_nav_graph").value))

        with fleet_path.open("r", encoding="utf-8") as f:
            self.fleet_cfg = yaml.safe_load(f)

        self.fleet_name: str = str(self.fleet_cfg.get("fleet_name", "warehouse_amr_fleet"))
        self.profile_name: str = str(self.fleet_cfg.get("profile_name", "standard_5"))
        bat_cfg = self.fleet_cfg.get("battery", {})
        self.low_bat_pct: float = float(bat_cfg.get("low_threshold_pct", 25.0))
        self.crit_bat_pct: float = float(bat_cfg.get("critical_threshold_pct", 12.0))
        self.full_bat_pct: float = float(bat_cfg.get("full_threshold_pct", 95.0))

        # Core Traffic & Task Engines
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

        for r in self.fleet_cfg["robots"]:
            rid = r["id"]
            sp = r["spawn"]
            near_wp = self.traffic.nearest_waypoint(float(sp["x"]), float(sp["y"]))
            self.missions[rid] = RobotMissionState(
                robot_id=rid,
                default_charger=str(r.get("charger", self.charger_stations[0])),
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
                    "distance_traveled_m": 0.0,
                    "waiting_time_s": 0.0,
                },
            )
            self.traffic.vertex_locks[near_wp] = rid
            self.agent_pubs[rid] = self.create_publisher(String, f"/{rid}/agent_command", 10)

        # Open-RMF Native Bridge Status
        self.rmf_adapter_active: bool = False
        self.rmf_fleet_state_pub = self.create_publisher(FleetState, "/fleet_states", 10)
        self._init_rmf_bridge()

        # Fleet Telemetry, Traffic, Heartbeat, Safety, & WMS Publishers/Subscribers
        self.fleet_json_pub = self.create_publisher(String, "/fleet/state_json", 10)
        self.traffic_pub = self.create_publisher(TrafficState, "/fleet/traffic_state", 10)
        self.heartbeat_pub = self.create_publisher(String, "/fleet/heartbeat", 10)
        self.safety_stop_pub = self.create_publisher(String, "/fleet/safety_stop", 10)
        self.wms_cfg_pub = self.create_publisher(String, "/wms/config", 10)

        self.create_subscription(RobotTelemetry, "/fleet/robot_telemetry", self._on_telemetry, 50)
        self.create_subscription(String, "/wms/orders", self._on_wms_order, 20)
        self.control_srv = self.create_service(FleetControl, "/fleet/control", self._on_control)

        # Periodic timers
        self.control_timer = self.create_timer(0.25, self._fleet_tick)       # 4 Hz
        self.heartbeat_timer = self.create_timer(1.0, self._heartbeat_tick)  # 1 Hz
        self.rmf_timer = self.create_timer(0.5, self._publish_rmf_state)     # 2 Hz

        self._log_event("INFO", "SYSTEM", f"FleetAdapter started ({self.profile_name}, {len(self.missions)} robots, Open-RMF FleetState active)")

    def _init_rmf_bridge(self) -> None:
        """Verify Open-RMF Python bindings & config validity."""
        try:
            import rmf_adapter  # noqa: F401
            self.rmf_adapter_active = (
                self.rmf_fleet_cfg_path.exists() and self.rmf_nav_graph_path.exists()
            )
            self.get_logger().info(
                f"Open-RMF Python bindings loaded (rmf_adapter_active={self.rmf_adapter_active})."
            )
        except Exception as exc:
            self.rmf_adapter_active = False
            self.get_logger().warning(f"Open-RMF Python adapter bindings unavailable: {exc}")

    def _log_event(self, level: str, category: str, message: str, robot_id: str = "", task_id: str = "") -> None:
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
        m = self.missions.get(msg.robot_id)
        if not m:
            return
        m.last_telemetry_wall = time.monotonic()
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
            "current_task_id": msg.current_task_id,
            "task_progress": round(msg.task_progress, 3),
            "nav_state": msg.nav_state,
            "localization_ok": msg.localization_ok,
            "connected": msg.connected,
            "software_stopped": msg.software_stopped,
            "error_message": msg.error_message,
            "current_waypoint": m.current_wp,
            "destination_station": msg.destination_station,
            "route_waypoints": list(m.route),
            "distance_traveled_m": round(msg.distance_traveled_m, 2),
            "waiting_time_s": round(msg.waiting_time_s, 2),
        }

    def _on_wms_order(self, msg: String) -> None:
        try:
            order = json.loads(msg.data)
            task = self.task_engine.create_task(
                pickup_station=order.get("pickup_station"),
                dropoff_station=order.get("dropoff_station"),
                priority=int(order.get("priority", 2)),
                parcel_id=order.get("parcel_id"),
                source=str(order.get("source", "auto")),
            )
            self._log_event(
                "INFO", "TASK",
                f"WMS created {task.task_id} ({task.parcel_id}): {task.pickup_station} -> {task.dropoff_station} (P{task.priority})",
                task_id=task.task_id,
            )
        except Exception as exc:
            self._log_event("ERROR", "TASK", f"Invalid WMS order: {exc}")

    def _allocate_free_charger(self, robot_id: str, rx: float, ry: float) -> str | None:
        # Check if robot already owns a charger
        for cid, owner in self.charger_occupants.items():
            if owner == robot_id:
                return cid
        free = [c for c in self.charger_stations if c not in self.charger_occupants]
        if not free:
            return None
        chosen = min(
            free,
            key=lambda c: math.hypot(self.traffic.waypoints[c].x - rx, self.traffic.waypoints[c].y - ry),
        )
        self.charger_occupants[chosen] = robot_id
        return chosen

    def _release_charger(self, robot_id: str) -> None:
        for cid in list(self.charger_occupants.keys()):
            if self.charger_occupants[cid] == robot_id:
                del self.charger_occupants[cid]

    def _assign_route_to_station(self, mission: RobotMissionState, dest_wp: str, avoid_wps: set[str] | None = None) -> bool:
        rx = float(mission.telemetry["x"])
        ry = float(mission.telemetry["y"])
        start_wp = self.traffic.nearest_waypoint(rx, ry)
        mission.current_wp = start_wp
        route = self.traffic.plan_route(start_wp, dest_wp, avoid_waypoints=avoid_wps)
        if not route:
            return False
        mission.route = route
        mission.route_index = 0
        mission.target_wp = dest_wp
        mission.last_command_sent_wp = ""
        return True

    def _check_battery_and_charging(self) -> None:
        for rid, m in self.missions.items():
            t = m.telemetry
            if t.get("software_stopped") or not t.get("connected", True) or t.get("state") == "FAULT":
                continue
            bat = float(t.get("battery_pct", 100.0))

            # Complete charging when full_bat_pct reached
            if t.get("is_charging") and bat >= self.full_bat_pct:
                task = self.task_engine.tasks.get(m.active_task_id)
                if task and task.source == "charging":
                    task.status = "COMPLETED"
                    task.progress = 1.0
                    task.completed_time = time.time()
                m.active_task_id = ""
                m.assigned_charger = ""
                self._release_charger(rid)
                self._send_agent_cmd(rid, {"action": "idle"})
                self._log_event("INFO", "CHARGING", f"{rid} finished charging ({bat:.1f}%) and returned to fleet.", robot_id=rid)
                continue

            # Trigger automatic charging when idle & below low threshold
            if bat <= self.low_bat_pct and not m.active_task_id and not t.get("is_charging"):
                charger = self._allocate_free_charger(rid, float(t["x"]), float(t["y"]))
                if charger:
                    ctask = self.task_engine.create_charging_task(rid, charger)
                    m.active_task_id = ctask.task_id
                    m.assigned_charger = charger
                    if self._assign_route_to_station(m, charger):
                        self._log_event(
                            "WARN", "CHARGING",
                            f"{rid} low battery ({bat:.1f}%) -> auto-routed to {charger} ({ctask.task_id})",
                            robot_id=rid, task_id=ctask.task_id,
                        )

    def _assign_pending_tasks(self) -> None:
        if self.fleet_stopped:
            return
        robots_map = {rid: m.telemetry for rid, m in self.missions.items()}
        for rid, m in self.missions.items():
            if m.active_task_id:
                robots_map[rid] = dict(robots_map[rid], current_task_id=m.active_task_id)

        congestion = len(self.traffic.active_conflicts)
        # Station capacity=1 guard: avoid sending 2 robots into the same dead-end pickup dock simultaneously
        busy_pickups = {
            t.pickup_station
            for t in self.task_engine.tasks.values()
            if t.source != "charging" and t.status in ("ASSIGNED", "PICKING_UP") and t.phase in ("TO_PICKUP", "PICKING_UP")
        }
        for task in self.task_engine.pending_tasks_sorted():
            if task.pickup_station in busy_pickups:
                continue
            best_rid = self.task_engine.select_best_robot(
                task, robots_map, self.charger_coords, traffic_congestion=float(congestion)
            )
            if not best_rid:
                continue
            m = self.missions[best_rid]
            if not self._assign_route_to_station(m, task.pickup_station):
                continue
            task.assigned_robot = best_rid
            task.status = "ASSIGNED"
            task.phase = "TO_PICKUP"
            task.started_time = time.time()
            m.active_task_id = task.task_id
            busy_pickups.add(task.pickup_station)
            robots_map[best_rid] = dict(robots_map[best_rid], current_task_id=task.task_id)
            self._log_event(
                "INFO", "TASK",
                f"Assigned {task.task_id} ({task.parcel_id}) to {best_rid}: {task.pickup_station} -> {task.dropoff_station}",
                robot_id=best_rid, task_id=task.task_id,
            )

    def _advance_missions(self) -> None:
        now = time.monotonic()
        robot_poses = {rid: (float(m.telemetry["x"]), float(m.telemetry["y"])) for rid, m in self.missions.items()}
        faulted = {
            rid for rid, m in self.missions.items()
            if m.telemetry.get("software_stopped") or not m.telemetry.get("connected", True) or m.telemetry.get("state") == "FAULT"
        }
        self.traffic.update_occupied_zones(robot_poses, faulted)

        # Safe reassignment if a robot faults before pickup
        for rid in faulted:
            m = self.missions[rid]
            if m.active_task_id:
                task = self.task_engine.tasks.get(m.active_task_id)
                if task and task.status not in ("COMPLETED", "CANCELLED", "FAILED"):
                    reassigned = self.task_engine.reassign_task(task.task_id, reason=f"{rid} stopped/faulted")
                    if reassigned:
                        self._log_event("WARN", "SAFETY", f"Task {task.task_id} reassigned from stopped {rid}", robot_id=rid, task_id=task.task_id)
                    m.active_task_id = ""
                    m.route = []

        for rid, m in self.missions.items():
            if rid in faulted or self.fleet_stopped:
                continue
            if not m.active_task_id:
                continue
            task = self.task_engine.tasks.get(m.active_task_id)
            if not task:
                m.active_task_id = ""
                continue
            if task.status == "CANCELLED":
                m.active_task_id = ""
                m.route = []
                self._release_charger(rid)
                self.traffic.release_all_for_robot(rid, keep_current_wp=m.current_wp)
                self._send_agent_cmd(rid, {"action": "idle"})
                continue
            if task.status == "PAUSED":
                self._send_agent_cmd(rid, {"action": "hold_traffic"})
                continue

            # Dwell timer for pickup / dropoff
            if m.dwell_until > 0.0:
                if now < m.dwell_until:
                    continue
                m.dwell_until = 0.0
                if task.phase == "PICKING_UP":
                    task.phase = "TO_DROPOFF"
                    task.status = "IN_TRANSIT"
                    task.progress = 0.50
                    self._assign_route_to_station(m, task.dropoff_station)
                elif task.phase == "DROPPING_OFF":
                    task.status = "COMPLETED"
                    task.progress = 1.0
                    task.completed_time = time.time()
                    m.active_task_id = ""
                    m.route = []
                    self.traffic.release_all_for_robot(rid, keep_current_wp=m.current_wp)
                    self._send_agent_cmd(rid, {"action": "idle"})
                    self._log_event("INFO", "TASK", f"Completed {task.task_id} ({task.parcel_id}) via {rid}", robot_id=rid, task_id=task.task_id)
                continue

            if task.phase == "CHARGING":
                continue

            if not m.route:
                continue

            # Check arrival at current target hop
            curr_idx = min(m.route_index, len(m.route) - 1)
            hop_wp = m.route[curr_idx]
            wp_info = self.traffic.waypoints[hop_wp]
            rx, ry = robot_poses[rid]
            dist_to_hop = math.hypot(wp_info.x - rx, wp_info.y - ry)

            if dist_to_hop < 0.35:
                # Reached current hop -> release ALL stale vertex locks except hop_wp
                m.current_wp = hop_wp
                keep_mx = set()
                if curr_idx + 1 < len(m.route):
                    nxt = m.route[curr_idx + 1]
                    mx = self.traffic.edge_mutex.get((hop_wp, nxt), "")
                    if mx:
                        keep_mx.add(mx)
                for wp_locked in list(self.traffic.vertex_locks.keys()):
                    if self.traffic.vertex_locks[wp_locked] == rid and wp_locked != hop_wp:
                        del self.traffic.vertex_locks[wp_locked]
                for mx in list(self.traffic.mutex_owners.keys()):
                    if self.traffic.mutex_owners[mx] == rid and mx not in keep_mx:
                        del self.traffic.mutex_owners[mx]
                self.traffic.vertex_locks[hop_wp] = rid

                if curr_idx >= len(m.route) - 1:
                    # Arrived at phase destination!
                    if task.phase == "TO_PICKUP":
                        task.phase = "PICKING_UP"
                        task.status = "PICKING_UP"
                        task.progress = 0.40
                        m.dwell_until = now + 2.0
                        self._send_agent_cmd(rid, {"action": "pickup", "parcel_id": task.parcel_id, "task_id": task.task_id, "progress": 0.40})
                    elif task.phase == "TO_DROPOFF":
                        task.phase = "DROPPING_OFF"
                        task.status = "DROPPING_OFF"
                        task.progress = 0.90
                        m.dwell_until = now + 1.5
                        self._send_agent_cmd(rid, {"action": "dropoff", "task_id": task.task_id})
                    elif task.phase == "TO_CHARGER":
                        task.phase = "CHARGING"
                        task.status = "IN_TRANSIT"
                        task.progress = 0.50
                        self._send_agent_cmd(rid, {"action": "start_charging", "task_id": task.task_id})
                        self._log_event("INFO", "CHARGING", f"{rid} docked at {m.assigned_charger} and started charging.", robot_id=rid, task_id=task.task_id)
                    continue
                else:
                    # Request traffic clearance for next hop
                    next_wp = m.route[curr_idx + 1]
                    allowed, _blocker, _ctype = self.traffic.request_step_clearance(
                        rid, hop_wp, next_wp, robot_poses
                    )
                    if allowed:
                        m.route_index += 1
                        hop_wp = next_wp
                        wp_info = self.traffic.waypoints[hop_wp]
                    else:
                        if m.telemetry.get("state") != "WAITING_TRAFFIC":
                            self._send_agent_cmd(rid, {"action": "hold_traffic"})
                        continue

            # Retry hop if Nav2 ended prematurely (preemption race or transient abort) while still far from hop
            nav_st = str(m.telemetry.get("nav_state", ""))
            if (
                m.last_command_sent_wp == hop_wp
                and dist_to_hop >= 0.35
                and (now - m.last_command_sent_wall) > 2.0
                and (nav_st in ("SUCCEEDED", "CANCELED", "FAILED", "IDLE", "REJECTED", "NAV2_UNAVAILABLE") or nav_st.startswith("ABORTED"))
            ):
                m.last_command_sent_wp = ""

            # Issue navigation command if not already sent for this hop
            if m.last_command_sent_wp != hop_wp:
                base_prog = 0.0 if task.phase == "TO_PICKUP" else 0.50
                frac = (m.route_index / max(1, len(m.route) - 1)) * 0.40
                task.progress = round(min(0.95, base_prog + frac), 3)
                self._send_agent_cmd(
                    rid,
                    {
                        "action": "navigate_to",
                        "x": wp_info.x,
                        "y": wp_info.y,
                        "yaw": wp_info.yaw,
                        "waypoint": hop_wp,
                        "destination": m.target_wp,
                        "route": m.route[m.route_index:],
                        "task_id": task.task_id,
                        "progress": task.progress,
                    },
                )
                m.last_command_sent_wp = hop_wp
                m.last_command_sent_wall = now

        # Deadlock detection & safe spur-exit / rerouting recovery
        victims = self.traffic.detect_and_resolve_deadlocks()
        for vid in victims:
            m = self.missions.get(vid)
            if not m or not m.target_wp:
                continue
            # If blocking a dead-end station mouth, advance one hop along corridor to let docked robot exit
            neighbors = [
                n for n in self.traffic.graph.successors(m.current_wp)
                if n not in self.traffic.vertex_locks and self.traffic.waypoints[n].station_type == "waypoint"
            ]
            if neighbors:
                escape_wp = neighbors[0]
                tail = self.traffic.plan_route(escape_wp, m.target_wp)
                if tail:
                    self.traffic.release_all_for_robot(vid, keep_current_wp=m.current_wp)
                    m.route = [m.current_wp] + tail
                    m.route_index = 0
                    m.last_command_sent_wp = ""
                    self._log_event("WARN", "TRAFFIC", f"Deadlock recovery: {vid} yielding via {escape_wp} -> {m.target_wp}", robot_id=vid)
                    continue
            avoid = {wp for wp, owner in self.traffic.vertex_locks.items() if owner != vid}
            new_route = self.traffic.plan_route(m.current_wp, m.target_wp, avoid_waypoints=avoid)
            if new_route and len(new_route) > 1:
                self.traffic.release_all_for_robot(vid, keep_current_wp=m.current_wp)
                m.route = new_route
                m.route_index = 0
                m.last_command_sent_wp = ""
                self._log_event("WARN", "TRAFFIC", f"Deadlock recovery: rerouted {vid} -> {m.target_wp}", robot_id=vid)

        self.traffic.clear_stale_conflicts()

    def _fleet_tick(self) -> None:
        self._check_battery_and_charging()
        self._assign_pending_tasks()
        self._advance_missions()
        self._publish_snapshots()

    def _heartbeat_tick(self) -> None:
        msg = String()
        msg.data = json.dumps({"ts": time.time(), "fleet": self.fleet_name, "stopped": self.fleet_stopped})
        self.heartbeat_pub.publish(msg)

    def _publish_rmf_state(self) -> None:
        fs = FleetState()
        fs.name = self.fleet_name
        now_msg = self.get_clock().now().to_msg()
        for rid, m in self.missions.items():
            t = m.telemetry
            rs = RobotState()
            rs.name = rid
            rs.model = str(t.get("robot_profile", "diff_drive"))
            rs.task_id = str(m.active_task_id)
            rs.battery_percent = float(t.get("battery_pct", 100.0))

            mode = RobotMode()
            st = t.get("state", "IDLE")
            if st == "IDLE":
                mode.mode = RobotMode.MODE_IDLE
            elif st == "CHARGING":
                mode.mode = RobotMode.MODE_CHARGING
            elif st == "NAVIGATING":
                mode.mode = RobotMode.MODE_MOVING
            elif st == "WAITING_TRAFFIC":
                mode.mode = RobotMode.MODE_PAUSED
            elif st in ("SAFE_STOP", "FAULT"):
                mode.mode = RobotMode.MODE_EMERGENCY
            else:
                mode.mode = RobotMode.MODE_GOING_HOME
            rs.mode = mode

            loc = Location()
            loc.t = now_msg
            loc.x = float(t.get("x", 0.0))
            loc.y = float(t.get("y", 0.0))
            loc.yaw = float(t.get("yaw", 0.0))
            loc.level_name = "L1"
            rs.location = loc
            fs.robots.append(rs)

        self.rmf_fleet_state_pub.publish(fs)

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
            "fleet_name": self.fleet_name,
            "profile_name": self.profile_name,
            "fleet_stopped": self.fleet_stopped,
            "rmf_adapter_active": self.rmf_adapter_active,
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

    def _on_control(self, req: FleetControl.Request, resp: FleetControl.Response) -> FleetControl.Response:
        cmd = req.command.strip().lower()
        target = req.target_id.strip()
        try:
            payload = json.loads(req.payload_json) if req.payload_json else {}
        except Exception:
            payload = {}

        try:
            if cmd == "stop_fleet":
                self.fleet_stopped = True
                self._broadcast_safety("stop", "ALL", payload.get("reason", "Operator Stop Fleet"))
                self._log_event("WARN", "SAFETY", "SOFTWARE_STOP activated for ENTIRE FLEET (does not replace physical E-stop)")
                resp.success, resp.message = True, "Fleet software stop activated"

            elif cmd == "resume_fleet":
                self.fleet_stopped = False
                self._broadcast_safety("resume", "ALL", "Operator Resume Fleet")
                self._log_event("INFO", "SAFETY", "Fleet resumed from software stop")
                resp.success, resp.message = True, "Fleet resumed"

            elif cmd == "stop_robot":
                if target not in self.missions:
                    resp.success, resp.message = False, f"Unknown robot {target}"
                else:
                    self._broadcast_safety("stop", target, payload.get("reason", f"Operator Stop {target}"))
                    self._log_event("WARN", "SAFETY", f"SOFTWARE_STOP activated for {target}", robot_id=target)
                    resp.success, resp.message = True, f"Robot {target} stopped"

            elif cmd == "resume_robot":
                if target not in self.missions:
                    resp.success, resp.message = False, f"Unknown robot {target}"
                else:
                    self._broadcast_safety("resume", target, f"Operator Resume {target}")
                    self._log_event("INFO", "SAFETY", f"Robot {target} resumed", robot_id=target)
                    resp.success, resp.message = True, f"Robot {target} resumed"

            elif cmd == "create_task":
                task = self.task_engine.create_task(
                    pickup_station=payload.get("pickup_station"),
                    dropoff_station=payload.get("dropoff_station"),
                    priority=int(payload.get("priority", 2)),
                    parcel_id=payload.get("parcel_id"),
                    source=str(payload.get("source", "manual")),
                )
                self._log_event("INFO", "TASK", f"Created {task.task_id}: {task.pickup_station} -> {task.dropoff_station}", task_id=task.task_id)
                resp.success, resp.message, resp.result_json = True, f"Created {task.task_id}", json.dumps(task.to_dict())

            elif cmd == "cancel_task":
                ok, msg = self.task_engine.cancel_task(target)
                self._log_event("WARN" if ok else "ERROR", "TASK", msg, task_id=target)
                resp.success, resp.message = ok, msg

            elif cmd == "pause_task":
                ok, msg = self.task_engine.pause_task(target)
                self._log_event("INFO", "TASK", msg, task_id=target)
                resp.success, resp.message = ok, msg

            elif cmd == "resume_task":
                ok, msg = self.task_engine.resume_task(target)
                self._log_event("INFO", "TASK", msg, task_id=target)
                resp.success, resp.message = ok, msg

            elif cmd == "set_auto_tasks":
                enabled = bool(payload.get("enabled", False))
                interval_s = float(payload.get("interval_sec", self.task_engine.auto_interval_s))
                seed = int(payload.get("seed", self.task_engine.seed))
                self.task_engine.auto_enabled = enabled
                self.task_engine.auto_interval_s = interval_s
                wmsg = String()
                wmsg.data = json.dumps({"auto_enabled": enabled, "interval_sec": interval_s, "seed": seed})
                self.wms_cfg_pub.publish(wmsg)
                self._log_event("INFO", "WMS", f"Auto task generation set to {enabled} (interval={interval_s}s, seed={seed})")
                resp.success, resp.message = True, f"Auto tasks={'ON' if enabled else 'OFF'}"

            elif cmd == "send_to_charger":
                m = self.missions.get(target)
                if not m:
                    resp.success, resp.message = False, f"Unknown robot {target}"
                else:
                    charger = self._allocate_free_charger(target, float(m.telemetry["x"]), float(m.telemetry["y"]))
                    if not charger:
                        resp.success, resp.message = False, "No free charging bays available"
                    else:
                        ctask = self.task_engine.create_charging_task(target, charger)
                        m.active_task_id = ctask.task_id
                        m.assigned_charger = charger
                        self._assign_route_to_station(m, charger)
                        self._log_event("INFO", "CHARGING", f"Manual charge command: {target} -> {charger}", robot_id=target, task_id=ctask.task_id)
                        resp.success, resp.message = True, f"Sending {target} to {charger}"

            elif cmd == "set_battery":
                if target not in self.missions:
                    resp.success, resp.message = False, f"Unknown robot {target}"
                else:
                    pct = float(payload.get("battery_pct", 50.0))
                    self._send_agent_cmd(target, {"action": "set_battery", "battery_pct": pct})
                    self.missions[target].telemetry["battery_pct"] = pct
                    resp.success, resp.message = True, f"Set {target} battery to {pct}%"

            elif cmd == "send_waypoint":
                m = self.missions.get(target)
                wp = str(payload.get("waypoint", ""))
                if not m or wp not in self.traffic.waypoints:
                    resp.success, resp.message = False, f"Invalid robot ({target}) or waypoint ({wp})"
                else:
                    task = self.task_engine.create_task(
                        pickup_station=wp if wp in self.task_engine.station_coords else self.inbound_stations[0],
                        dropoff_station=self.sorting_stations[0],
                        priority=3,
                        source="manual",
                    )
                    task.status = "ASSIGNED"
                    task.assigned_robot = target
                    task.phase = "TO_PICKUP"
                    task.started_time = time.time()
                    m.active_task_id = task.task_id
                    self._assign_route_to_station(m, wp)
                    resp.success, resp.message = True, f"Directing {target} to {wp}"

            else:
                resp.success, resp.message = False, f"Unsupported command: {cmd}"
        except Exception as exc:
            resp.success, resp.message = False, f"Control error: {exc}"

        return resp

    def _broadcast_safety(self, action: str, target_id: str, reason: str) -> None:
        msg = String()
        msg.data = json.dumps({"action": action, "target_id": target_id, "reason": reason})
        self.safety_stop_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = FleetAdapterNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
