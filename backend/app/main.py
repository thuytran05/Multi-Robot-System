"""
warehouse_amr_system - FastAPI + WebSocket Fleet Management Backend.

Serves:
  - REST API under /api/* (health, layout, fleet, robots, tasks, traffic, charging,
    analytics, logs, settings, and live robot/fleet control commands).
  - Real-time WebSocket stream at /ws (~4 Hz bounded refresh).
  - Local development binding by default (127.0.0.1:18080 via Docker Compose).
"""

from __future__ import annotations

import asyncio
from contextlib import asynccontextmanager
import os
from pathlib import Path
import time
from typing import Any

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware

from app.ros_bridge import FleetRosBridge
from app.schemas import (
    AutoTaskConfigRequest,
    BatteryOverrideRequest,
    ControlResponse,
    CreateTaskRequest,
)
from app.storage import FileBackedMemoryStorage


CONFIG_DIR = Path(os.environ.get("AMR_CONFIG_DIR", "/workspace/config"))
DATA_DIR = Path(os.environ.get("AMR_DATA_DIR", "/workspace/benchmarks/logs"))
ENABLE_ROS = os.environ.get("AMR_DISABLE_ROS_BRIDGE", "false").lower() != "true"

storage = FileBackedMemoryStorage(DATA_DIR)
bridge = FleetRosBridge(CONFIG_DIR, storage, enable_ros=ENABLE_ROS)


@asynccontextmanager
async def lifespan(_app: FastAPI):
    bridge.start()
    yield
    bridge.stop()


app = FastAPI(
    title="warehouse_amr_system Fleet API",
    version="1.0.0",
    description="Centralized AMR Fleet Management REST & WebSocket API (ROS 2 Jazzy + Open-RMF)",
    lifespan=lifespan,
)

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=False,
    allow_methods=["*"],
    allow_headers=["*"],
)


@app.get("/api/health")
def get_health() -> dict[str, Any]:
    snap = bridge.get_snapshot()
    return {
        "status": "ok",
        "ros_bridge_ready": snap["ros_bridge_ready"],
        "simulation_live": snap["simulation_live"],
        "rmf_adapter_active": snap.get("rmf_adapter_active", False),
        "rmf_metrics": snap.get("rmf_metrics", {}),
        "ros_domain_id": snap["ros_domain_id"],
        "fleet_name": snap["fleet_name"],
        "profile_name": snap["profile_name"],
        "sim_engine": snap.get("sim_engine", "gazebo"),
        "warehouse_layout": snap.get("warehouse_layout", "warehouse_sorting"),
        "robot_count": len(snap.get("robots", {})),
        "system_metrics": snap["system_metrics"],
    }


@app.get("/api/layout")
def get_layout() -> dict[str, Any]:
    return bridge.layout


@app.get("/api/fleet")
def get_fleet() -> dict[str, Any]:
    return bridge.get_snapshot()


@app.get("/api/robots")
def get_robots() -> list[dict[str, Any]]:
    snap = bridge.get_snapshot()
    return sorted(snap.get("robots", {}).values(), key=lambda r: r.get("robot_id", ""))


@app.get("/api/robots/{robot_id}")
def get_robot(robot_id: str) -> dict[str, Any]:
    snap = bridge.get_snapshot()
    rob = snap.get("robots", {}).get(robot_id)
    if not rob:
        raise HTTPException(status_code=404, detail=f"Robot {robot_id} not found")
    return rob


@app.post("/api/robots/{robot_id}/stop", response_model=ControlResponse)
def stop_robot(robot_id: str) -> ControlResponse:
    ok, msg, res = bridge.send_control("stop_robot", robot_id, {"reason": "Dashboard Operator Stop"})
    return ControlResponse(success=ok, message=msg, result=res)


@app.post("/api/robots/{robot_id}/resume", response_model=ControlResponse)
def resume_robot(robot_id: str) -> ControlResponse:
    ok, msg, res = bridge.send_control("resume_robot", robot_id)
    return ControlResponse(success=ok, message=msg, result=res)


@app.post("/api/robots/{robot_id}/charge", response_model=ControlResponse)
def send_robot_to_charger(robot_id: str) -> ControlResponse:
    ok, msg, res = bridge.send_control("send_to_charger", robot_id)
    return ControlResponse(success=ok, message=msg, result=res)


@app.post("/api/robots/{robot_id}/battery", response_model=ControlResponse)
def override_robot_battery(robot_id: str, body: BatteryOverrideRequest) -> ControlResponse:
    ok, msg, res = bridge.send_control("set_battery", robot_id, {"battery_pct": body.battery_pct})
    return ControlResponse(success=ok, message=msg, result=res)


@app.post("/api/robots/{robot_id}/fault", response_model=ControlResponse)
def inject_robot_fault(robot_id: str, reason: str = "Simulated drive fault") -> ControlResponse:
    ok, msg, res = bridge.send_control("inject_fault", robot_id, {"reason": reason})
    return ControlResponse(success=ok, message=msg, result=res)


@app.post("/api/robots/{robot_id}/clear-fault", response_model=ControlResponse)
def clear_robot_fault(robot_id: str) -> ControlResponse:
    ok, msg, res = bridge.send_control("clear_fault", robot_id)
    return ControlResponse(success=ok, message=msg, result=res)


@app.post("/api/traffic/lane-block", response_model=ControlResponse)
def set_lane_block(from_wp: str, to_wp: str, blocked: bool = True, reason: str = "Blocked aisle") -> ControlResponse:
    ok, msg, res = bridge.send_control(
        "set_lane_blocked",
        "",
        {"from_wp": from_wp, "to_wp": to_wp, "blocked": blocked, "reason": reason, "bidirectional": True},
    )
    return ControlResponse(success=ok, message=msg, result=res)


@app.post("/api/fleet/coordination-mode", response_model=ControlResponse)
def set_coordination_mode(mode: str = "amr_intelligent") -> ControlResponse:
    ok, msg, res = bridge.send_control("set_coordination_mode", "", {"mode": mode})
    return ControlResponse(success=ok, message=msg, result=res)


@app.post("/api/fleet/stop", response_model=ControlResponse)
def stop_fleet() -> ControlResponse:
    ok, msg, res = bridge.send_control("stop_fleet", "ALL", {"reason": "Dashboard Stop Fleet"})
    return ControlResponse(success=ok, message=msg, result=res)


@app.post("/api/fleet/resume", response_model=ControlResponse)
def resume_fleet() -> ControlResponse:
    ok, msg, res = bridge.send_control("resume_fleet", "ALL")
    return ControlResponse(success=ok, message=msg, result=res)


@app.post("/api/testing/batch-orders", response_model=ControlResponse)
def create_batch_orders(count: int = 3, seed: int = 42, scenario: str = "standard") -> ControlResponse:
    """Quick-create 1, 3, 5, or 10 deterministic orders on the running simulation (capped at <=10)."""
    import random as _rnd

    if count not in (1, 3, 5, 10):
        raise HTTPException(status_code=400, detail="Batch count must be 1, 3, 5, or 10 (max 10).")
    snap = bridge.get_snapshot()
    if not snap.get("simulation_live"):
        return ControlResponse(success=False, message="Simulation offline. Start with `make run` first.", result=None)

    stations = bridge.layout.get("stations", [])
    inbounds = [s["id"] for s in stations if s.get("type") == "inbound"] or ["INBOUND_1", "INBOUND_2"]
    sortings = [s["id"] for s in stations if s.get("type") == "sorting"] or ["SORTING_A", "SORTING_B"]

    rng = _rnd.Random(seed)
    presets: dict[str, list[tuple[str, str, int]]] = {
        "wide_passing": [("INBOUND_2", "SORTING_G", 2), ("INBOUND_5", "SORTING_B", 2), ("INBOUND_3", "SORTING_E", 2)],
        "narrow_aisle": [("INBOUND_1", "SORTING_G", 3), ("INBOUND_6", "SORTING_A", 2), ("INBOUND_4", "SORTING_H", 2)],
        "intersection": [("INBOUND_2", "SORTING_F", 2), ("INBOUND_5", "SORTING_C", 2), ("INBOUND_1", "SORTING_H", 3)],
    }

    created_ids: list[str] = []
    preset_list = presets.get(scenario, [])
    for idx in range(count):
        if idx < len(preset_list):
            pu, do, prio = preset_list[idx]
        else:
            pu = inbounds[(idx + rng.randrange(len(inbounds))) % len(inbounds)]
            do = sortings[(idx + rng.randrange(len(sortings))) % len(sortings)]
            prio = rng.choice([1, 2, 2, 3])
        parcel = f"MAN-S{seed}-{idx + 1:02d}"
        ok, _m, res = bridge.send_control(
            "create_task",
            "",
            {
                "pickup_station": pu,
                "dropoff_station": do,
                "priority": prio,
                "parcel_id": parcel,
                "source": "manual_test",
            },
        )
        if ok and isinstance(res, dict) and res.get("task_id"):
            created_ids.append(str(res["task_id"]))
    return ControlResponse(
        success=len(created_ids) == count,
        message=f"Created {len(created_ids)}/{count} orders (scenario={scenario}, seed={seed})",
        result={"task_ids": created_ids, "count": len(created_ids), "seed": seed, "scenario": scenario},
    )


@app.post("/api/testing/reset-session", response_model=ControlResponse)
def reset_testing_session(confirm: bool = False) -> ControlResponse:
    """Confirmed safe session reset: cancels active/pending tasks and returns robots to IDLE/WAIT."""
    if not confirm:
        raise HTTPException(status_code=400, detail="Confirmation required (confirm=true).")
    snap = bridge.get_snapshot()
    if not snap.get("simulation_live"):
        return ControlResponse(success=False, message="Simulation offline.", result=None)
    bridge.send_control("set_auto_tasks", "", {"enabled": False, "interval_sec": 12.0, "seed": 42})
    cancelled = 0
    for t in snap.get("tasks", []):
        if t.get("status") in ("PENDING", "DISPATCHED", "ASSIGNED", "PICKING_UP", "IN_TRANSIT", "DROPPING_OFF", "PAUSED"):
            ok, _, _ = bridge.send_control("cancel_task", str(t["task_id"]))
            if ok:
                cancelled += 1
    return ControlResponse(
        success=True,
        message=f"Session reset: disabled Auto WMS & cancelled {cancelled} active/pending task(s). For full Gazebo reset run `make reset-sim`.",
        result={"cancelled_tasks": cancelled},
    )


@app.get("/api/tasks")
def get_tasks() -> dict[str, Any]:
    snap = bridge.get_snapshot()
    return {
        "tasks": sorted(snap.get("tasks", []), key=lambda t: t.get("created_time", 0), reverse=True),
        "metrics": snap.get("task_metrics", {}),
        "auto_tasks_enabled": snap.get("auto_tasks_enabled", False),
        "auto_interval_s": snap.get("auto_interval_s", 12.0),
        "task_seed": snap.get("task_seed", 42),
    }


@app.post("/api/tasks", response_model=ControlResponse)
def create_task(body: CreateTaskRequest) -> ControlResponse:
    ok, msg, res = bridge.send_control(
        "create_task",
        "",
        {
            "pickup_station": body.pickup_station,
            "dropoff_station": body.dropoff_station,
            "priority": body.priority,
            "parcel_id": body.parcel_id,
            "source": "manual",
        },
    )
    if not ok and "not connected" not in msg.lower():
        raise HTTPException(status_code=400, detail=msg)
    return ControlResponse(success=ok, message=msg, result=res)


@app.post("/api/tasks/{task_id}/cancel", response_model=ControlResponse)
def cancel_task(task_id: str) -> ControlResponse:
    ok, msg, res = bridge.send_control("cancel_task", task_id)
    return ControlResponse(success=ok, message=msg, result=res)


@app.post("/api/tasks/{task_id}/pause", response_model=ControlResponse)
def pause_task(task_id: str) -> ControlResponse:
    ok, msg, res = bridge.send_control("pause_task", task_id)
    return ControlResponse(success=ok, message=msg, result=res)


@app.post("/api/tasks/{task_id}/resume", response_model=ControlResponse)
def resume_task(task_id: str) -> ControlResponse:
    ok, msg, res = bridge.send_control("resume_task", task_id)
    return ControlResponse(success=ok, message=msg, result=res)


@app.post("/api/tasks/auto", response_model=ControlResponse)
def configure_auto_tasks(body: AutoTaskConfigRequest) -> ControlResponse:
    ok, msg, res = bridge.send_control(
        "set_auto_tasks",
        "",
        {"enabled": body.enabled, "interval_sec": body.interval_sec, "seed": body.seed},
    )
    return ControlResponse(success=ok, message=msg, result=res)


@app.get("/api/traffic")
def get_traffic() -> dict[str, Any]:
    return bridge.get_snapshot().get("traffic", {})


@app.get("/api/charging")
def get_charging() -> dict[str, Any]:
    snap = bridge.get_snapshot()
    return {
        "chargers": snap.get("chargers", {}),
        "waiting_bays": snap.get("waiting_bays", {}),
        "charging_queue": snap.get("charging_queue", []),
        "robots": [
            {
                "robot_id": r["robot_id"],
                "battery_pct": r["battery_pct"],
                "battery_voltage": r["battery_voltage"],
                "is_charging": r["is_charging"],
                "state": r["state"],
                "idle_reason": r.get("idle_reason", ""),
                "idle_reason_detail": r.get("idle_reason_detail", ""),
            }
            for r in sorted(snap.get("robots", {}).values(), key=lambda x: x["robot_id"])
        ],
    }


@app.get("/api/resources")
def get_system_resources(window_min: int = 5) -> dict[str, Any]:
    """Decoupled 1 Hz System & Docker Project Resource history (5m / 15m / 30m)."""
    return bridge.resource_monitor.get_window_report(window_min=window_min)


@app.get("/api/analytics")
def get_analytics() -> dict[str, Any]:
    snap = bridge.get_snapshot()
    robots = list(snap.get("robots", {}).values())
    total_dist = round(sum(float(r.get("distance_traveled_m", 0.0)) for r in robots), 2)
    total_wait = round(sum(float(r.get("waiting_time_s", 0.0)) for r in robots), 2)
    avg_bat = round(sum(float(r.get("battery_pct", 0.0)) for r in robots) / len(robots), 1) if robots else 0.0
    return {
        "task_metrics": snap.get("task_metrics", {}),
        "traffic": snap.get("traffic", {}),
        "total_distance_m": total_dist,
        "total_waiting_time_s": total_wait,
        "avg_battery_pct": avg_bat,
        "system_metrics": snap.get("system_metrics", {}),
        "throughput_history": snap.get("throughput_history", []),
        "saved_benchmarks": storage.list_benchmarks(),
    }


@app.get("/api/logs")
def get_logs(limit: int = 100) -> list[dict[str, Any]]:
    return storage.get_events(limit=min(500, max(1, limit)))


@app.get("/api/settings")
def get_settings() -> dict[str, Any]:
    snap = bridge.get_snapshot()
    return {
        "fleet_name": snap["fleet_name"],
        "profile_name": snap["profile_name"],
        "available_profiles": bridge.fleet_profiles,
        "ros_domain_id": snap["ros_domain_id"],
        "sim_engine": snap["sim_engine"],
        "rmf_adapter_active": snap.get("rmf_adapter_active", False),
        "auto_tasks_enabled": snap.get("auto_tasks_enabled", False),
        "auto_interval_s": snap.get("auto_interval_s", 12.0),
        "task_seed": snap.get("task_seed", 42),
        "safety_notice": "Software stop controls halt simulation navigation only; they do NOT replace SIL/PL physical E-stop hardware.",
    }


@app.websocket("/ws")
async def websocket_fleet_stream(ws: WebSocket) -> None:
    await ws.accept()
    tick = 0
    try:
        while True:
            # Send full events & throughput_history only at 1 Hz (every 10th frame) to minimize 10 Hz WS overhead!
            sync_aux = (tick % 10 == 0)
            snap = bridge.get_snapshot(include_events=sync_aux, include_history=sync_aux)
            snap["server_wall_ts"] = round(time.time(), 4)
            if sync_aux and isinstance(snap.get("events"), list) and len(snap["events"]) > 40:
                snap["events"] = snap["events"][-40:]
            if not sync_aux:
                # Omit unchanged auxiliary arrays so client keeps its latest cached arrays without 10 Hz churn
                snap.pop("events", None)
                snap.pop("throughput_history", None)
            await ws.send_json(snap)
            tick += 1
            await asyncio.sleep(0.10)  # 10 Hz live telemetry stream for smooth 60 FPS canvas interpolation
    except WebSocketDisconnect:
        return
    except Exception:
        return
