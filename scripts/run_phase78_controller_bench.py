#!/usr/bin/env python3
"""
Phase 7.8 P1 — Fair Live Gazebo Controller Benchmark (RPP vs DWB vs MPPI).

Evaluates all 3 Nav2 differential-drive controllers under IDENTICAL conditions:
  - 5 robots, warehouse_large (36m x 24m), NVIDIA GPU headless, Native Open-RMF
  - Continuous Corridor Navigation mode (`navigation_mode:=corridor_continuous`)
  - Dynamic physical pedestrian active in WIDE_AISLE_1 (`enable_dynamic_pedestrian:=true`)
  - Identical 4-task workload designed to create opposing traffic in Wide Corridors & intersections
  - Measures: completion, makespan, avg task duration, Nav2 goals/cancels, unnecessary stops,
    min OBB clearance, collisions, CPU (host & project), GPU, RAM, and Gazebo RTF.

Outputs raw evidence JSON to benchmarks/results/phase78_controller_bench.json.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import statistics
import subprocess
import time
from typing import Any
import urllib.request

ROOT = Path(__file__).resolve().parent.parent
OUT_PATH = ROOT / "benchmarks/results/phase78_controller_bench.json"
BACKEND = "http://127.0.0.1:18080"

# Identical 4-task workload driving opposing flows across WIDE_AISLE_1, WIDE_AISLE_2, CROSS_AVENUE_1/2
WORKLOAD = [
    {"pickup_station": "INBOUND_1", "dropoff_station": "SORTING_G", "priority": 2, "parcel_id": "CTRL-01"},
    {"pickup_station": "INBOUND_6", "dropoff_station": "SORTING_B", "priority": 2, "parcel_id": "CTRL-02"},
    {"pickup_station": "INBOUND_3", "dropoff_station": "SORTING_F", "priority": 2, "parcel_id": "CTRL-03"},
    {"pickup_station": "INBOUND_5", "dropoff_station": "SORTING_C", "priority": 2, "parcel_id": "CTRL-04"},
]


def _api_get(path: str) -> dict[str, Any]:
    with urllib.request.urlopen(f"{BACKEND}{path}", timeout=5.0) as r:
        return json.loads(r.read().decode("utf-8"))


def _api_post(path: str, body: dict[str, Any] | None = None) -> dict[str, Any]:
    data = json.dumps(body or {}).encode("utf-8")
    req = urllib.request.Request(
        f"{BACKEND}{path}",
        data=data,
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    with urllib.request.urlopen(req, timeout=8.0) as r:
        return json.loads(r.read().decode("utf-8"))


def _stop_sim() -> None:
    subprocess.run(
        ["docker", "exec", "warehouse_amr_ros", "python3", "/workspace/scripts/stop_sim.py"],
        check=False,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    time.sleep(2.5)


def _start_sim(controller_type: str, navigation_mode: str = "corridor_continuous") -> None:
    _stop_sim()
    log_path = f"/tmp/phase78_ctrl_{controller_type}.log"
    launch_cmd = (
        "source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && "
        f"nohup ros2 launch amr_bringup warehouse_system.launch.py "
        f"fleet_profile:=standard_5 warehouse_layout:=warehouse_large sim_engine:=gazebo "
        f"headless:=true auto_tasks:=false enable_dynamic_pedestrian:=true "
        f"controller_type:={controller_type} navigation_mode:={navigation_mode} "
        f"> {log_path} 2>&1 &"
    )
    subprocess.run(["docker", "exec", "-d", "warehouse_amr_ros", "bash", "-lc", launch_cmd], check=True)


def _wait_ready(timeout_s: float = 90.0) -> tuple[bool, float]:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        try:
            s = _api_get("/api/fleet")
            robots = s.get("robots", {})
            loc_ok = sum(1 for r in robots.values() if r.get("localization_ok"))
            rmf_ok = bool(s.get("rmf_adapter_active")) and len(s.get("rmf_metrics", {}).get("participants", [])) >= 5
            if s.get("simulation_live") and loc_ok >= 5 and rmf_ok and float(s.get("sim_time_s", 0.0)) > 8.0:
                return True, round(time.monotonic() - t0, 1)
        except Exception:
            pass
        time.sleep(1.5)
    return False, round(time.monotonic() - t0, 1)


def _obb_clear_min(robots: dict[str, Any]) -> float:
    rlist = list(robots.values())
    min_d = 99.0
    for i in range(len(rlist)):
        for j in range(i + 1, len(rlist)):
            d = math.hypot(float(rlist[i]["x"]) - float(rlist[j]["x"]), float(rlist[i]["y"]) - float(rlist[j]["y"]))
            min_d = min(min_d, d)
    # Approximate body-edge clearance (subtract 2 * 0.21m half-length conservative envelope)
    return max(0.0, min_d - 0.42)


def run_single(controller_type: str, max_run_s: float = 210.0) -> dict[str, Any]:
    print(f"\n=== Benchmarking controller={controller_type} (5 robots, warehouse_large, corridor_continuous) ===", flush=True)
    _start_sim(controller_type, navigation_mode="corridor_continuous")
    ready, boot_s = _wait_ready(timeout_s=95.0)
    if not ready:
        return {"controller": controller_type, "verdict": "FAIL", "error": f"Stack did not become ready in {boot_s}s"}

    # Warm-up 10s
    time.sleep(10.0)
    s0 = _api_get("/api/fleet")
    sim_t0 = float(s0.get("sim_time_s", 0.0))
    wall_t0 = time.monotonic()

    # Dispatch identical 4 tasks
    tids: list[str] = []
    for item in WORKLOAD:
        r = _api_post("/api/tasks", item)
        if r.get("success") and r.get("result"):
            tids.append(r["result"]["task_id"])
        time.sleep(0.3)

    host_cpus: list[float] = []
    proj_cpus: list[float] = []
    gpu_utils: list[float] = []
    rams_mb: list[float] = []
    rtfs: list[float] = []
    nav_vels: list[float] = []
    min_clr = 99.0
    completed = 0
    makespan_sim_s = 0.0

    offline_ticks = 0
    while time.monotonic() - wall_t0 < max_run_s:
        try:
            ov = _api_get("/api/fleet")
            if not ov.get("simulation_live"):
                offline_ticks += 1
                if offline_ticks >= 4:
                    print(f"  [ERROR] simulation_live dropped to False for {controller_type} — aborting early!", flush=True)
                    break
            else:
                offline_ticks = 0
            res = _api_get("/api/resources?window_min=5")
            rsum = res.get("summary", {})
            if rsum.get("host_cpu_10s_pct") is not None:
                host_cpus.append(float(rsum["host_cpu_10s_pct"]))
            if rsum.get("project_cpu_10s_pct") is not None:
                proj_cpus.append(float(rsum["project_cpu_10s_pct"]))
            if rsum.get("gpu_util_10s_pct") is not None:
                gpu_utils.append(float(rsum["gpu_util_10s_pct"]))
            if rsum.get("project_ram_gb") is not None:
                rams_mb.append(round(float(rsum["project_ram_gb"]) * 1024.0, 1))
            if rsum.get("gazebo_rtf") is not None:
                rtfs.append(float(rsum["gazebo_rtf"]))

            robots = ov.get("robots", {})
            min_clr = min(min_clr, _obb_clear_min(robots))
            for rob in robots.values():
                if rob.get("state") == "NAVIGATING":
                    nav_vels.append(abs(float(rob.get("linear_vel", 0.0))))

            tasks_by_id = {t["task_id"]: t for t in ov.get("tasks", [])}
            done = [tid for tid in tids if tasks_by_id.get(tid, {}).get("status") == "COMPLETED"]
            completed = len(done)
            if completed == len(tids):
                makespan_sim_s = round(float(ov.get("sim_time_s", 0.0)) - sim_t0, 2)
                break
        except Exception:
            pass
        time.sleep(2.0)

    s_end = _api_get("/api/fleet")
    if makespan_sim_s <= 0.0:
        makespan_sim_s = round(float(s_end.get("sim_time_s", 0.0)) - sim_t0, 2)
    amr = s_end.get("amr_metrics", {})
    tr = s_end.get("traffic", {})
    tasks_end = [t for t in s_end.get("tasks", []) if t["task_id"] in tids]
    durs = [
        float(t["completed_time"]) - float(t["created_time"])
        for t in tasks_end
        if t.get("status") == "COMPLETED" and t.get("completed_time", 0) > t.get("created_time", 0)
    ]

    result = {
        "controller": controller_type,
        "boot_time_s": boot_s,
        "tasks_created": len(tids),
        "tasks_completed": completed,
        "verdict": "PASS" if completed == len(tids) and int(tr.get("collision_count", 0)) == 0 else "PARTIAL",
        "makespan_sim_s": makespan_sim_s,
        "avg_task_duration_s": round(statistics.mean(durs), 2) if durs else None,
        "total_nav2_goals_sent": int(amr.get("total_nav2_goals_sent", 0)),
        "total_nav2_goals_cancelled": int(amr.get("total_nav2_goals_cancelled", 0)),
        "total_unnecessary_stops": int(amr.get("total_unnecessary_stops", 0)),
        "total_distance_m": float(amr.get("total_distance_m", 0.0)),
        "total_waiting_time_s": float(amr.get("total_waiting_time_s", 0.0)),
        "total_replans": int(amr.get("total_replans", 0)),
        "mean_nav_speed_mps": round(statistics.mean(nav_vels), 3) if nav_vels else 0.0,
        "min_obb_clearance_m": round(float(tr.get("min_obb_clearance_m", min_clr)), 3),
        "collision_count": int(tr.get("collision_count", 0)),
        "deadlock_count": int(tr.get("deadlock_count", 0)),
        "host_cpu_avg_pct": round(statistics.mean(host_cpus), 1) if host_cpus else None,
        "project_cpu_avg_pct": round(statistics.mean(proj_cpus), 1) if proj_cpus else None,
        "project_cpu_peak_pct": round(max(proj_cpus), 1) if proj_cpus else None,
        "gpu_util_avg_pct": round(statistics.mean(gpu_utils), 1) if gpu_utils else None,
        "project_ram_mb": round(statistics.mean(rams_mb), 1) if rams_mb else None,
        "gazebo_rtf_avg": round(statistics.mean(rtfs), 3) if rtfs else None,
    }
    print(f"  -> {controller_type}: {json.dumps(result)}", flush=True)
    return result


def main() -> None:
    results = []
    for ctrl in ("rpp", "dwb", "mppi"):
        results.append(run_single(ctrl))
    _stop_sim()

    payload = {
        "benchmark": "phase78_controller_comparison",
        "timestamp_wall": round(time.time(), 2),
        "conditions": {
            "robots": 5,
            "layout": "warehouse_large (36m x 24m)",
            "navigation_mode": "corridor_continuous",
            "dynamic_pedestrian": True,
            "workload_tasks": len(WORKLOAD),
        },
        "results": results,
    }
    OUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    OUT_PATH.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print(f"\nSaved controller benchmark to {OUT_PATH}", flush=True)


if __name__ == "__main__":
    main()
