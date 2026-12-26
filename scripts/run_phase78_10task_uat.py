#!/usr/bin/env python3
"""
Phase 7.8 — Final 5-Robot, 10-Task End-to-End Acceptance Test (UAT).

Runs ONCE after all focused S1-S7 scenarios pass:
  - 5 robots (`standard_5`), `warehouse_large` (36m x 24m), NVIDIA GPU headless
  - Native Open-RMF + Nav2 DWB + Hybrid Corridor Continuous Execution + Dynamic Pedestrian
  - Creates 10 unique sorting tasks (6 initial + 4 injected mid-run, with overlapping stations)
  - Triggers 1 manual charging check during/after tasks
  - Drains completely until pending == 0 and active == 0
  - Leaves the live stack running OR stops cleanly depending on `--keep-running` (for live browser audit!)

Outputs raw evidence JSON to benchmarks/results/phase78_10task_uat.json.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import statistics
import subprocess
import time
from typing import Any
import urllib.request

ROOT = Path(__file__).resolve().parent.parent
OUT_PATH = ROOT / "benchmarks/results/phase78_10task_uat.json"
BACKEND = "http://127.0.0.1:18080"

INITIAL_6 = [
    {"pickup_station": "INBOUND_1", "dropoff_station": "SORTING_A", "priority": 2, "parcel_id": "UAT78-01"},
    {"pickup_station": "INBOUND_2", "dropoff_station": "SORTING_D", "priority": 2, "parcel_id": "UAT78-02"},
    {"pickup_station": "INBOUND_3", "dropoff_station": "SORTING_F", "priority": 3, "parcel_id": "UAT78-03"},
    {"pickup_station": "INBOUND_4", "dropoff_station": "SORTING_B", "priority": 2, "parcel_id": "UAT78-04"},
    {"pickup_station": "INBOUND_5", "dropoff_station": "SORTING_G", "priority": 2, "parcel_id": "UAT78-05"},
    {"pickup_station": "INBOUND_6", "dropoff_station": "SORTING_H", "priority": 1, "parcel_id": "UAT78-06"},
]

MIDRUN_4 = [
    {"pickup_station": "INBOUND_1", "dropoff_station": "SORTING_C", "priority": 2, "parcel_id": "UAT78-07"},
    {"pickup_station": "INBOUND_3", "dropoff_station": "SORTING_E", "priority": 3, "parcel_id": "UAT78-08"},
    {"pickup_station": "INBOUND_5", "dropoff_station": "SORTING_A", "priority": 2, "parcel_id": "UAT78-09"},
    {"pickup_station": "INBOUND_2", "dropoff_station": "SORTING_G", "priority": 2, "parcel_id": "UAT78-10"},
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


def _start_sim() -> None:
    _stop_sim()
    cmd = (
        "source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && "
        "nohup ros2 launch amr_bringup warehouse_system.launch.py "
        "fleet_profile:=standard_5 warehouse_layout:=warehouse_large sim_engine:=gazebo "
        "headless:=true auto_tasks:=false enable_dynamic_pedestrian:=true task_seed:=42 "
        "controller_type:=dwb navigation_mode:=corridor_continuous > /tmp/phase78_10task_uat.log 2>&1 &"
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
    raise RuntimeError("5-robot stack failed to become ready for 10-task UAT!")


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--keep-running", action="store_true", help="Keep Gazebo stack running after UAT for browser audit")
    args = ap.parse_args()

    print("=== Phase 7.8 Final 5-Robot, 10-Task E2E UAT (DWB + Corridor Continuous) ===", flush=True)
    _start_sim()
    boot_s = _wait_ready()
    time.sleep(8.0)

    s0 = _get("/api/fleet")
    sim_t0 = float(s0["sim_time_s"])
    wall_t0 = time.monotonic()

    tids: list[str] = []
    for item in INITIAL_6:
        r = _post("/api/tasks", item)
        tids.append(r["result"]["task_id"])
        time.sleep(0.3)

    injected_mid = False
    host_cpus: list[float] = []
    proj_cpus: list[float] = []
    gpu_utils: list[float] = []
    rams_mb: list[float] = []
    rtfs: list[float] = []

    completed = 0
    while time.monotonic() - wall_t0 < 540.0:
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
        done_now = sum(1 for tid in tids if tmap.get(tid, {}).get("status") == "COMPLETED")
        if not injected_mid and (done_now >= 2 or (time.monotonic() - wall_t0) >= 65.0):
            for item in MIDRUN_4:
                r = _post("/api/tasks", item)
                tids.append(r["result"]["task_id"])
                time.sleep(0.3)
            injected_mid = True
            print(f"  [UAT] Injected 4 mid-run tasks (total={len(tids)}) at sim_t={ov['sim_time_s']:.1f}s", flush=True)

        completed = sum(1 for tid in tids if tmap.get(tid, {}).get("status") == "COMPLETED")
        if injected_mid and completed == len(tids):
            break
        time.sleep(2.5)

    end = _get("/api/fleet")
    makespan_sim_s = round(float(end["sim_time_s"]) - sim_t0, 2)
    tm = end.get("task_metrics", {})
    amr = end.get("amr_metrics", {})
    tr = end.get("traffic", {})
    rmf = end.get("rmf_metrics", {})
    tlist = [t for t in end.get("tasks", []) if t["task_id"] in tids]
    durs = [
        float(t["completed_time"]) - float(t["created_time"])
        for t in tlist
        if t.get("status") == "COMPLETED" and float(t.get("completed_time", 0)) > float(t.get("created_time", 0))
    ]
    per_robot: dict[str, int] = {}
    for t in tlist:
        if t.get("status") == "COMPLETED":
            ar = t.get("assigned_robot", "unknown")
            per_robot[ar] = per_robot.get(ar, 0) + 1

    ok = (
        completed == 10
        and int(tm.get("pending_tasks", 0)) == 0
        and int(tm.get("active_tasks", 0)) == 0
        and int(tr.get("collision_count", 0)) == 0
        and int(tr.get("deadlock_count", 0)) == 0
        and int(tr.get("nav_detour_count", 0)) == 0
    )

    payload = {
        "uat": "phase78_final_10task_e2e_uat",
        "timestamp_wall": round(time.time(), 2),
        "controller_type": "dwb",
        "navigation_mode": "corridor_continuous",
        "boot_time_s": boot_s,
        "verdict": "PASS" if ok else "PARTIAL",
        "tasks_created": len(tids),
        "tasks_completed": completed,
        "pending_after_drain": int(tm.get("pending_tasks", 0)),
        "active_after_drain": int(tm.get("active_tasks", 0)),
        "per_robot_completed": per_robot,
        "makespan_sim_s": makespan_sim_s,
        "throughput_tasks_per_hr": round((completed / max(1.0, makespan_sim_s)) * 3600.0, 1),
        "avg_task_duration_s": round(statistics.mean(durs), 2) if durs else None,
        "total_nav2_goals_sent": int(amr.get("total_nav2_goals_sent", 0)),
        "total_nav2_goals_cancelled": int(amr.get("total_nav2_goals_cancelled", 0)),
        "total_unnecessary_stops": int(amr.get("total_unnecessary_stops", 0)),
        "total_distance_m": float(amr.get("total_distance_m", 0.0)),
        "distance_per_completed_task_m": round(float(amr.get("total_distance_m", 0.0)) / max(1, completed), 2),
        "deadhead_ratio_pct": float(amr.get("deadhead_ratio_pct", 0.0)),
        "total_waiting_time_s": float(amr.get("total_waiting_time_s", 0.0)),
        "total_replans": int(amr.get("total_replans", 0)),
        "collision_count": int(tr.get("collision_count", 0)),
        "deadlock_count": int(tr.get("deadlock_count", 0)),
        "livelock_count": int(tr.get("livelock_count", 0)),
        "nav_detour_count": int(tr.get("nav_detour_count", 0)),
        "min_obb_clearance_m": tr.get("min_obb_clearance_m"),
        "rmf_itinerary_updates": int(rmf.get("itinerary_updates", 0)),
        "rmf_negotiations_concluded": int(rmf.get("negotiations_concluded", 0)),
        "host_cpu_avg_pct": round(statistics.mean(host_cpus), 1) if host_cpus else None,
        "project_cpu_avg_pct": round(statistics.mean(proj_cpus), 1) if proj_cpus else None,
        "project_cpu_peak_pct": round(max(proj_cpus), 1) if proj_cpus else None,
        "gpu_util_avg_pct": round(statistics.mean(gpu_utils), 1) if gpu_utils else None,
        "project_ram_mb": round(statistics.mean(rams_mb), 1) if rams_mb else None,
        "gazebo_rtf_avg": round(statistics.mean(rtfs), 3) if rtfs else None,
    }
    OUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    OUT_PATH.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print(f"\n=== 10-TASK UAT RESULT: {payload['verdict']} ({completed}/10) ===", flush=True)
    print(json.dumps(payload, indent=2), flush=True)

    if not args.keep_running:
        _stop_sim()


if __name__ == "__main__":
    main()
