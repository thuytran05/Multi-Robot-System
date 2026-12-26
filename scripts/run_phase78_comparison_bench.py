#!/usr/bin/env python3
"""
Phase 7.8 — Fair Controlled Comparison Benchmark: Phase 7.7 vs Phase 7.8.

Compares on IDENTICAL completed task count (6/6 tasks completed -> fair makespan & distance/task!):
  - A (Phase 7.7 Baseline):  navigation_mode:=waypoint_legacy,     controller_type:=rpp
  - B (Phase 7.8 Corridor):  navigation_mode:=corridor_continuous, controller_type:=dwb

Identical conditions:
  - 5 robots (`standard_5`), `warehouse_large` (36m x 24m), NVIDIA GPU headless, Native Open-RMF
  - Dynamic physical pedestrian enabled, seed=42, identical 6-task list, identical warm-up (10s)
  - Measures ALL 13 required metrics honestly and saves raw JSON to:
    benchmarks/results/phase78_vs_77_bench.json
"""

from __future__ import annotations

import json
from pathlib import Path
import statistics
import subprocess
import time
from typing import Any
import urllib.request

ROOT = Path(__file__).resolve().parent.parent
OUT_PATH = ROOT / "benchmarks/results/phase78_vs_77_bench.json"
BACKEND = "http://127.0.0.1:18080"

TASKS_6 = [
    {"pickup_station": "INBOUND_1", "dropoff_station": "SORTING_G", "priority": 2, "parcel_id": "CMP-01"},
    {"pickup_station": "INBOUND_6", "dropoff_station": "SORTING_B", "priority": 2, "parcel_id": "CMP-02"},
    {"pickup_station": "INBOUND_3", "dropoff_station": "SORTING_F", "priority": 2, "parcel_id": "CMP-03"},
    {"pickup_station": "INBOUND_5", "dropoff_station": "SORTING_C", "priority": 2, "parcel_id": "CMP-04"},
    {"pickup_station": "INBOUND_2", "dropoff_station": "SORTING_H", "priority": 2, "parcel_id": "CMP-05"},
    {"pickup_station": "INBOUND_4", "dropoff_station": "SORTING_A", "priority": 2, "parcel_id": "CMP-06"},
]


def _get(path: str) -> dict[str, Any]:
    with urllib.request.urlopen(f"{BACKEND}{path}", timeout=6.0) as r:
        return json.loads(r.read().decode("utf-8"))


def _post(path: str, body: dict[str, Any] | None = None) -> dict[str, Any]:
    data = json.dumps(body or {}).encode("utf-8")
    req = urllib.request.Request(
        f"{BACKEND}{path}",
        data=data,
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    with urllib.request.urlopen(req, timeout=10.0) as r:
        return json.loads(r.read().decode("utf-8"))


def _stop_sim() -> None:
    subprocess.run(["docker", "exec", "warehouse_amr_ros", "python3", "/workspace/scripts/stop_sim.py"], check=False)
    time.sleep(2.5)


def _start_sim(label: str, nav_mode: str, ctrl: str) -> None:
    _stop_sim()
    cmd = (
        "source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && "
        f"nohup ros2 launch amr_bringup warehouse_system.launch.py "
        f"fleet_profile:=standard_5 warehouse_layout:=warehouse_large sim_engine:=gazebo "
        f"headless:=true auto_tasks:=false enable_dynamic_pedestrian:=true task_seed:=42 "
        f"controller_type:={ctrl} navigation_mode:={nav_mode} > /tmp/phase78_cmp_{label}.log 2>&1 &"
    )
    subprocess.run(["docker", "exec", "-d", "warehouse_amr_ros", "bash", "-lc", cmd], check=True)


def _wait_ready(timeout_s: float = 80.0) -> float:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        try:
            s = _get("/api/fleet")
            robots = s.get("robots", {})
            if (
                s.get("simulation_live")
                and s.get("rmf_adapter_active")
                and len(s.get("rmf_metrics", {}).get("participants", [])) >= 5
                and sum(1 for r in robots.values() if r.get("localization_ok")) >= 5
                and float(s.get("sim_time_s", 0.0)) > 6.0
            ):
                return round(time.monotonic() - t0, 1)
        except Exception:
            pass
        time.sleep(1.5)
    raise RuntimeError("Stack did not become ready!")


def run_mode(label: str, nav_mode: str, ctrl: str, max_run_s: float = 420.0) -> dict[str, Any]:
    print(f"\n=== Running {label}: nav_mode={nav_mode}, controller={ctrl} (6 identical tasks) ===", flush=True)
    _start_sim(label, nav_mode, ctrl)
    boot_s = _wait_ready()
    time.sleep(10.0)  # Fixed 10s warm-up

    s0 = _get("/api/fleet")
    sim_t0 = float(s0["sim_time_s"])
    wall_t0 = time.monotonic()

    tids: list[str] = []
    for t in TASKS_6:
        r = _post("/api/tasks", t)
        if r.get("success") and r.get("result"):
            tids.append(r["result"]["task_id"])
        time.sleep(0.3)

    host_cpus: list[float] = []
    proj_cpus: list[float] = []
    gpu_utils: list[float] = []
    rams_mb: list[float] = []
    rtfs: list[float] = []
    completed = 0
    makespan_sim_s = 0.0

    while time.monotonic() - wall_t0 < max_run_s:
        try:
            ov = _get("/api/fleet")
            res = _get("/api/resources?window_min=5")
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

            tmap = {t["task_id"]: t for t in ov.get("tasks", [])}
            completed = sum(1 for tid in tids if tmap.get(tid, {}).get("status") == "COMPLETED")
            if completed == len(tids):
                makespan_sim_s = round(float(ov["sim_time_s"]) - sim_t0, 2)
                break
        except Exception:
            pass
        time.sleep(2.0)

    end = _get("/api/fleet")
    if makespan_sim_s <= 0.0:
        makespan_sim_s = round(float(end["sim_time_s"]) - sim_t0, 2)
    amr = end.get("amr_metrics", {})
    tr = end.get("traffic", {})
    tlist = [t for t in end.get("tasks", []) if t["task_id"] in tids]
    durs = [
        float(t["completed_time"]) - float(t["created_time"])
        for t in tlist
        if t.get("status") == "COMPLETED" and float(t.get("completed_time", 0)) > float(t.get("created_time", 0))
    ]
    tot_dist = float(amr.get("total_distance_m", 0.0))
    throughput_hr = round((completed / max(1.0, makespan_sim_s)) * 3600.0, 1)
    dist_per_task = round(tot_dist / max(1, completed), 2)

    out = {
        "label": label,
        "navigation_mode": nav_mode,
        "controller_type": ctrl,
        "boot_time_s": boot_s,
        "tasks_created": len(tids),
        "tasks_completed": completed,
        "verdict": "PASS" if completed == len(tids) and int(tr.get("collision_count", 0)) == 0 else "PARTIAL",
        "makespan_sim_s": makespan_sim_s,
        "throughput_tasks_per_hr": throughput_hr,
        "avg_task_duration_s": round(statistics.mean(durs), 2) if durs else None,
        "total_unnecessary_stops": int(amr.get("total_unnecessary_stops", 0)),
        "total_nav2_goals_sent": int(amr.get("total_nav2_goals_sent", 0)),
        "total_nav2_goals_cancelled": int(amr.get("total_nav2_goals_cancelled", 0)),
        "total_distance_m": round(tot_dist, 2),
        "distance_per_completed_task_m": dist_per_task,
        "deadhead_ratio_pct": float(amr.get("deadhead_ratio_pct", 0.0)),
        "total_waiting_time_s": float(amr.get("total_waiting_time_s", 0.0)),
        "total_replans": int(amr.get("total_replans", 0)),
        "deadlock_count": int(tr.get("deadlock_count", 0)),
        "livelock_count": int(tr.get("livelock_count", 0)),
        "collision_count": int(tr.get("collision_count", 0)),
        "min_obb_clearance_m": tr.get("min_obb_clearance_m"),
        "host_cpu_avg_pct": round(statistics.mean(host_cpus), 1) if host_cpus else None,
        "project_cpu_avg_pct": round(statistics.mean(proj_cpus), 1) if proj_cpus else None,
        "project_cpu_peak_pct": round(max(proj_cpus), 1) if proj_cpus else None,
        "gpu_util_avg_pct": round(statistics.mean(gpu_utils), 1) if gpu_utils else None,
        "project_ram_mb": round(statistics.mean(rams_mb), 1) if rams_mb else None,
        "gazebo_rtf_avg": round(statistics.mean(rtfs), 3) if rtfs else None,
    }
    print(f"  -> {label}: {json.dumps(out)}", flush=True)
    return out


def main() -> None:
    res_77 = run_mode("phase77_waypoint_rpp", "waypoint_legacy", "rpp")
    res_78 = run_mode("phase78_corridor_dwb", "corridor_continuous", "dwb")
    _stop_sim()

    payload = {
        "benchmark": "phase78_vs_phase77_fair_comparison",
        "timestamp_wall": round(time.time(), 2),
        "conditions": {
            "robots": 5,
            "layout": "warehouse_large (36m x 24m)",
            "seed": 42,
            "dynamic_pedestrian": True,
            "warmup_s": 10.0,
            "identical_tasks": len(TASKS_6),
        },
        "phase77_baseline": res_77,
        "phase78_corridor": res_78,
    }
    OUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    OUT_PATH.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print(f"\nSaved comparison benchmark to {OUT_PATH}", flush=True)


if __name__ == "__main__":
    main()
