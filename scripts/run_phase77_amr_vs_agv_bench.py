#!/usr/bin/env python3
"""
Phase 7.7 — Fair Head-to-Head Benchmark: AMR Intelligent Coordination vs Simple AGV Baseline.

Both runs execute on the EXACT SAME:
  - 5-robot Gazebo Harmonic full physics (`standard_5`, `warehouse_large` 36m x 24m, NVIDIA GPU headless)
  - Identical safety guards (LiDAR 20 Hz guard, Nav2 costmap inflation 0.42m, OBB collision audit)
  - Identical fixed 6-task workload (seed=42) spanning West/East bays + a physical barricade across
    Wide Aisle 1 (18.0, 12.0) + one cross-aisle navigation demand
  - Identical warm-up, measurement window, and completion definition

Modes compared honestly:
  1. `agv_baseline`: Static FIFO + round-robin task assignment, fixed corridor routing (no global blocked-aisle reroute).
  2. `amr_intelligent`: Graph-cost deadhead/battery/priority allocation + Open-RMF proactive mutex/negotiation +
                        sensor-driven LiDAR blocked-aisle global rerouting.
"""

from __future__ import annotations

from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys
import time
from typing import Any

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import run_phase77_scenarios as harness  # noqa: E402


OUT_JSON = ROOT / "benchmarks/results/phase77_amr_vs_agv_bench.json"

WORKLOAD: list[dict[str, Any]] = [
    {"pickup_station": "INBOUND_6", "dropoff_station": "SORTING_H", "priority": 2, "parcel_id": "CMP-01"},
    {"pickup_station": "INBOUND_1", "dropoff_station": "SORTING_A", "priority": 4, "parcel_id": "CMP-02"},
    {"pickup_station": "INBOUND_4", "dropoff_station": "SORTING_E", "priority": 3, "parcel_id": "CMP-03"},
    {"pickup_station": "INBOUND_2", "dropoff_station": "SORTING_C", "priority": 2, "parcel_id": "CMP-04"},
    {"pickup_station": "INBOUND_5", "dropoff_station": "SORTING_G", "priority": 3, "parcel_id": "CMP-05"},
    {"pickup_station": "INBOUND_3", "dropoff_station": "SORTING_D", "priority": 2, "parcel_id": "CMP-06"},
]


def run_single_mode(mode: str, max_window_s: float = 210.0) -> dict[str, Any]:
    print(f"\n================ BENCHMARK MODE: {mode} ================")
    log_path = ROOT / f"benchmarks/logs/phase77_bench_{mode}.log"
    boot_s = harness.start_sim("standard_5", enable_pedestrian=True, log_file=log_path)
    ok_mode, msg_mode = harness.ros_control("set_coordination_mode", "", {"mode": mode})
    print(f"  Booted in {boot_s}s; set_coordination_mode({mode}) -> {ok_mode}: {msg_mode}")

    # Place identical physical barricade across Wide Aisle 1 (18.0, 12.0) to test obstacle resilience fairly!
    barricade_name = f"bench_barricade_{mode}"
    harness.spawn_gz_box(barricade_name, 18.0, 12.0, 2.40, 0.45, 1.10, rgba="0.9 0.2 0.1 1")
    time.sleep(2.0)

    snap0 = harness.api_get("/api/fleet")
    sim0 = float(snap0.get("sim_time_s", 0.0))
    wall0 = time.monotonic()

    # Submit identical 6-task workload + 1 cross-aisle charger trip that nominally uses Wide Aisle 1!
    created_ids: list[str] = []
    for w in WORKLOAD:
        r = harness.api_post("/api/tasks", w)
        tid = (r.get("result") or {}).get("task_id", "")
        if tid:
            created_ids.append(tid)
    # Also send robot_03 from WAIT_7 to CHARGER_5 across the barricaded Wide Aisle 1!
    harness.ros_control("send_waypoint", "robot_03", {"waypoint": "CHARGER_5"})

    r3_reached_charger = False
    cpu_host_samples: list[float] = []
    cpu_proj_samples: list[float] = []
    ram_proj_samples: list[float] = []
    route_errors: list[str] = []
    all_done_sim_s: float | None = None

    try:
        while (time.monotonic() - wall0) < max_window_s:
            snap = harness.api_get("/api/fleet")
            sm = snap.get("system_metrics", {})
            if sm.get("host_cpu_current_pct") is not None:
                cpu_host_samples.append(float(sm["host_cpu_current_pct"]))
            if sm.get("project_cpu_current_pct") is not None:
                cpu_proj_samples.append(float(sm["project_cpu_current_pct"]))
            if sm.get("project_ram_gb") is not None:
                ram_proj_samples.append(float(sm["project_ram_gb"]))
            route_errors.extend(harness.audit_route_integrity(snap))

            r3 = snap.get("robots", {}).get("robot_03", {})
            if math.hypot(float(r3.get("x", 0.0)) - 20.0, float(r3.get("y", 0.0)) - 22.8) < 0.8:
                r3_reached_charger = True

            tasks_by_id = {t["task_id"]: t for t in snap.get("tasks", [])}
            completed_n = sum(1 for tid in created_ids if tasks_by_id.get(tid, {}).get("status") == "COMPLETED")
            if completed_n == len(created_ids) and r3_reached_charger:
                all_done_sim_s = float(snap.get("sim_time_s", 0.0)) - sim0
                break
            time.sleep(1.5)
    finally:
        harness.remove_gz_entity(barricade_name)

    snap_end = harness.api_get("/api/fleet")
    wall_elapsed = time.monotonic() - wall0
    sim_elapsed = max(1.0, float(snap_end.get("sim_time_s", 0.0)) - sim0)
    rtf = round(sim_elapsed / max(1.0, wall_elapsed), 3)
    tasks_by_id = {t["task_id"]: t for t in snap_end.get("tasks", [])}
    completed = [tasks_by_id[tid] for tid in created_ids if tasks_by_id.get(tid, {}).get("status") == "COMPLETED"]
    incomplete = [tid for tid in created_ids if tasks_by_id.get(tid, {}).get("status") != "COMPLETED"]
    amr = snap_end.get("amr_metrics", {})
    tr = snap_end.get("traffic", {})
    tm = snap_end.get("task_metrics", {})

    harness.stop_sim()

    return {
        "mode": mode,
        "boot_s": boot_s,
        "window_wall_s": round(wall_elapsed, 1),
        "window_sim_s": round(sim_elapsed, 1),
        "rtf": rtf,
        "tasks_total": len(created_ids),
        "tasks_completed": len(completed),
        "tasks_incomplete_at_timeout": len(incomplete),
        "blocked_aisle_mission_completed": r3_reached_charger,
        "all_missions_completion_time_s": round(all_done_sim_s, 1) if all_done_sim_s is not None else None,
        "avg_task_completion_s": tm.get("avg_completion_time_s", 0.0),
        "throughput_tasks_per_hr": round((len(completed) / sim_elapsed) * 3600.0, 1),
        "total_distance_m": amr.get("total_distance_m", 0.0),
        "loaded_distance_m": amr.get("loaded_distance_m", 0.0),
        "empty_distance_m": amr.get("empty_distance_m", 0.0),
        "deadhead_ratio_pct": amr.get("deadhead_ratio_pct", 0.0),
        "total_waiting_time_s": amr.get("total_waiting_time_s", 0.0),
        "total_replans": amr.get("total_replans", 0),
        "blocked_aisles_detected": amr.get("blocked_aisle_count", 0),
        "deadlocks": tr.get("deadlock_count", 0),
        "starvation_count": tm.get("starvation_count", 0),
        "collisions": tr.get("collision_count", 0),
        "obb_collisions": tr.get("obb_collision_count", 0),
        "near_misses": tr.get("near_miss_count", 0),
        "min_inter_robot_dist_m": tr.get("min_inter_robot_dist_m"),
        "min_obb_clearance_m": tr.get("min_obb_clearance_m"),
        "host_cpu_avg_pct": round(sum(cpu_host_samples) / len(cpu_host_samples), 1) if cpu_host_samples else None,
        "project_cpu_avg_pct": round(sum(cpu_proj_samples) / len(cpu_proj_samples), 1) if cpu_proj_samples else None,
        "project_ram_peak_gb": round(max(ram_proj_samples), 2) if ram_proj_samples else None,
        "route_integrity_errors": len(route_errors),
    }


def main() -> int:
    agv = run_single_mode("agv_baseline", max_window_s=260.0)
    amr = run_single_mode("amr_intelligent", max_window_s=260.0)

    report = {
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "warehouse_layout": "warehouse_large",
        "robot_count": 5,
        "seed": 42,
        "workload_size": len(WORKLOAD),
        "agv_baseline": agv,
        "amr_intelligent": amr,
        "comparison": {
            "completed_delta": amr["tasks_completed"] - agv["tasks_completed"],
            "blocked_aisle_resilience": f"AMR={amr['blocked_aisle_mission_completed']} vs AGV={agv['blocked_aisle_mission_completed']}",
            "empty_distance_delta_m": round(amr["empty_distance_m"] - agv["empty_distance_m"], 2),
            "deadhead_ratio_delta_pp": round(amr["deadhead_ratio_pct"] - agv["deadhead_ratio_pct"], 1),
            "throughput_delta_per_hr": round(amr["throughput_tasks_per_hr"] - agv["throughput_tasks_per_hr"], 1),
        },
    }
    OUT_JSON.parent.mkdir(parents=True, exist_ok=True)
    OUT_JSON.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2))
    print(f"\nSaved AMR vs AGV benchmark -> {OUT_JSON}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
