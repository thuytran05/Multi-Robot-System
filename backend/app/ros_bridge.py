"""
ROS 2 DDS Bridge for FastAPI Backend.

Connects to live ROS 2 topics (`/fleet/state_json`) and `/fleet/control` service.
Never fabricates telemetry when the robotics stack is offline.
Dynamically synchronizes active warehouse layout and live simulation engine from ROS 2.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
import threading
import time
from typing import Any

import yaml

from app.resource_monitor import SystemResourceMonitor
from app.storage import StorageBackend


class FleetRosBridge:
    def __init__(self, config_dir: Path, storage: StorageBackend, enable_ros: bool = True) -> None:
        self.config_dir = config_dir
        self.storage = storage
        self.enable_ros = enable_ros

        self._lock = threading.Lock()
        self._ros_ready = False
        self._ros_error = ""
        self._last_rx_wall = 0.0
        self._node: Any = None
        self._client: Any = None
        self._thread: threading.Thread | None = None
        self._stop_evt = threading.Event()

        self._layout_name = os.environ.get("WAREHOUSE_LAYOUT", "warehouse_large")
        if self._layout_name == "auto":
            self._layout_name = "warehouse_large"
        self.layout: dict[str, Any] = self._load_layout_by_name(self._layout_name)
        self.fleet_profiles: list[str] = sorted(
            p.stem for p in (config_dir / "fleet").glob("*.yaml")
        ) if (config_dir / "fleet").exists() else []

        self._live_state: dict[str, Any] = {
            "timestamp": 0.0,
            "sim_time_s": 0.0,
            "fleet_name": "warehouse_amr_fleet",
            "profile_name": os.environ.get("FLEET_PROFILE", "standard_5"),
            "sim_engine": os.environ.get("SIM_ENGINE", "gazebo"),
            "warehouse_layout": "warehouse_large",
            "navigation_mode": "nav2_native",
            "planner_type": "navfn",
            "controller_type": "mppi",
            "rmf_enabled": False,
            "fleet_stopped": False,
            "rmf_adapter_active": False,
            "rmf_metrics": {
                "easy_full_control_active": False,
                "participants_count": 0,
                "participants": [],
                "itinerary_updates": 0,
                "negotiations_triggered": 0,
                "negotiations_concluded": 0,
                "bids_received": 0,
                "tasks_dispatched": 0,
            },
            "auto_tasks_enabled": False,
            "auto_interval_s": 12.0,
            "task_seed": 42,
            "robots": {},
            "tasks": [],
            "task_metrics": {
                "total_tasks": 0,
                "completed_tasks": 0,
                "active_tasks": 0,
                "paused_tasks": 0,
                "pending_tasks": 0,
                "failed_tasks": 0,
                "cancelled_tasks": 0,
                "starvation_count": 0,
                "avg_completion_time_s": 0.0,
                "success_rate_pct": 0.0,
            },
            "traffic": {
                "vertex_locks": {},
                "mutex_owners": {},
                "blocked_zones": {},
                "active_conflicts": [],
                "deadlock_count": 0,
                "collision_count": 0,
                "near_miss_count": 0,
                "no_progress_count": 0,
                "livelock_count": 0,
                "min_inter_robot_dist_m": None,
                "active_conflict_count": 0,
            },
            "chargers": {},
            "waiting_bays": {},
            "charging_queue": [],
            "events": [],
        }
        self._throughput_history: list[dict[str, Any]] = []
        self._last_events_seq: int = -1
        self.resource_monitor = SystemResourceMonitor(self._get_ros_resource_inputs, max_samples=1800, interval_s=1.0)

    def _get_ros_resource_inputs(self) -> dict[str, Any]:
        with self._lock:
            live = self._last_rx_wall > 0.0 and (time.monotonic() - self._last_rx_wall) < 5.0
            return {
                "simulation_live": live,
                "sim_time_s": self._live_state.get("sim_time_s"),
                "ros_container_metrics": self._live_state.get("ros_container_metrics") or {},
            }

    def _load_layout_by_name(self, name: str) -> dict[str, Any]:
        if name == "warehouse_sorting":
            path = self.config_dir / "warehouse" / "warehouse_layout.yaml"
        else:
            path = self.config_dir / "warehouse" / f"{name}_layout.yaml"
        if not path.exists():
            path = self.config_dir / "warehouse" / "warehouse_layout.yaml"
        return self._load_yaml(path)

    @staticmethod
    def _load_yaml(path: Path) -> dict[str, Any]:
        if not path.exists():
            return {}
        with path.open("r", encoding="utf-8") as f:
            return yaml.safe_load(f) or {}

    def start(self) -> None:
        self.resource_monitor.start()
        if not self.enable_ros:
            return
        self._thread = threading.Thread(target=self._ros_loop, name="ros2_bridge", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self.resource_monitor.stop()
        self._stop_evt.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)

    def _ros_loop(self) -> None:
        try:
            import rclpy
            from rclpy.node import Node
            from std_msgs.msg import String
            from amr_interfaces.srv import FleetControl

            if not rclpy.ok():
                rclpy.init()

            node = Node("amr_backend_bridge")
            self._node = node
            self._client = node.create_client(FleetControl, "/fleet/control")

            def _on_state(msg: String) -> None:
                try:
                    data = json.loads(msg.data)
                except Exception:
                    return
                now_wall = time.monotonic()
                with self._lock:
                    self._live_state = data
                    self._last_rx_wall = now_wall
                    new_layout = str(data.get("warehouse_layout", "warehouse_sorting"))
                    if new_layout != self._layout_name:
                        self._layout_name = new_layout
                        self.layout = self._load_layout_by_name(new_layout)
                    ev_seq = data.get("events_seq")
                    if ev_seq is None or ev_seq != self._last_events_seq:
                        for ev in data.get("events", [])[-25:]:
                            self.storage.append_event(ev)
                        if ev_seq is not None:
                            self._last_events_seq = int(ev_seq)
                    if not self._throughput_history or (
                        data.get("timestamp", 0) - self._throughput_history[-1]["timestamp"] >= 5.0
                    ):
                        tm = data.get("task_metrics", {})
                        rsum = self.resource_monitor.get_summary()
                        self._throughput_history.append({
                            "timestamp": data.get("timestamp", time.time()),
                            "completed_tasks": tm.get("completed_tasks", 0),
                            "active_tasks": tm.get("active_tasks", 0),
                            "active_conflicts": data.get("traffic", {}).get("active_conflict_count", 0),
                            "cpu_pct": rsum.get("host_cpu_10s_pct") or rsum.get("cpu_pct", 0.0),
                            "ram_pct": rsum.get("host_ram_10s_pct") or rsum.get("ram_pct", 0.0),
                        })
                        if len(self._throughput_history) > 120:
                            self._throughput_history = self._throughput_history[-120:]

            node.create_subscription(String, "/fleet/state_json", _on_state, 10)
            self._ros_ready = True

            while not self._stop_evt.is_set() and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)

            node.destroy_node()
        except Exception as exc:
            self._ros_error = str(exc)
            self._ros_ready = False

    def is_simulation_live(self) -> bool:
        with self._lock:
            return self._last_rx_wall > 0.0 and (time.monotonic() - self._last_rx_wall) < 5.0

    def get_snapshot(self, include_events: bool = True, include_history: bool = True) -> dict[str, Any]:
        with self._lock:
            snap = dict(self._live_state)
            live = self._last_rx_wall > 0.0 and (time.monotonic() - self._last_rx_wall) < 5.0
            snap["ros_bridge_ready"] = self._ros_ready
            snap["ros_error"] = self._ros_error
            snap["simulation_live"] = live
            snap["ros_domain_id"] = int(os.environ.get("ROS_DOMAIN_ID", "77"))
            snap["sim_engine"] = snap.get("sim_engine") or os.environ.get("SIM_ENGINE", "gazebo")
            snap["warehouse_layout"] = snap.get("warehouse_layout") or self._layout_name
            snap["system_metrics"] = self.resource_monitor.get_summary()
            snap["events"] = self.storage.get_events(limit=100) if include_events else []
            snap["throughput_history"] = list(self._throughput_history) if include_history else []
            return snap

    def send_control(
        self, command: str, target_id: str = "", payload: dict[str, Any] | None = None
    ) -> tuple[bool, str, dict | None]:
        if not self._ros_ready or self._client is None or self._node is None:
            return False, "ROS 2 Fleet Adapter is not connected. Start simulation first (`make demo-5`).", None

        try:
            from amr_interfaces.srv import FleetControl

            if not self._client.wait_for_service(timeout_sec=1.5):
                return False, "FleetControl service (/fleet/control) unavailable. Is amr_fleet_adapter running?", None

            req = FleetControl.Request()
            req.command = command
            req.target_id = target_id
            req.payload_json = json.dumps(payload or {})

            future = self._client.call_async(req)
            deadline = time.monotonic() + 4.0
            while not future.done() and time.monotonic() < deadline:
                time.sleep(0.02)

            if not future.done():
                return False, f"Timeout calling /fleet/control ({command})", None

            resp = future.result()
            parsed = json.loads(resp.result_json) if resp.result_json else None
            return bool(resp.success), str(resp.message), parsed
        except Exception as exc:
            return False, f"Service call error: {exc}", None
