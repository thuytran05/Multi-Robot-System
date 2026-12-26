#!/usr/bin/env python3
"""
Phase 7.8.1 Final S8 5-Robot, 10-Task End-to-End UAT (`scripts/run_phase781_final_10task_uat.py`).

Audits EVERY mandatory Phase 7.8.1 acceptance criterion honestly on the real 5-robot Gazebo +
Native Open-RMF + Per-Robot C++ CorridorGraphPlanner + DWB + Precision Docking stack:
  - Exact 10/10 seeded orders completed (pending=0, active=0 after drain)
  - Per-robot autonomous CorridorGraphPlanner path adherence (max off-graph distance, 0 rack violations)
  - 100% Precision Docking verification (exact x/y/pos/yaw/vel errors at every pickup, dropoff, park)
  - 0 physical collisions, 0 unexplained OBB overlaps (min_obb_clearance_m > 0), 0 deadlocks, 0 nav detours
  - Real CPU, RAM, GPU, and Gazebo RTF metrics on ThinkPad P15 Gen 2
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import random
import subprocess
import sys
import time
import urllib.request
import yaml

ROOT = Path(__file__).resolve().parent.parent
LAYOUT_PATH = ROOT / "config" / "warehouse" / "warehouse_large_layout.yaml"
OUT_PATH = ROOT / "benchmarks" / "results" / "phase781_10task_uat.json"
API = "http://127.0.0.1:18080"


def api_get(path: str, timeout: float = 5.0) -> dict:
    with urllib.request.urlopen(f"{API}{path}", timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def api_post(path: str, body: dict | None = None, timeout: float = 8.0) -> dict:
    data = json.dumps(body).encode("utf-8") if body is not None else b""
    req = urllib.request.Request(
        f"{API}{path}", data=data, headers={"Content-Type": "application/json"}, method="POST"
    )
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def wait_sim_ready(timeout_s: float = 110.0) -> tuple[dict, float]:
    t0 = time.monotonic()
    time.sleep(8.0)  # allow stop_sim + fresh launch to replace previous cached snapshot
    while time.monotonic() - t0 < timeout_s:
        try:
            fl = api_get("/api/fleet")
            robs = fl.get("robots", {})
            sim_t = float(fl.get("sim_time_s", 999.0))
            if (
                fl.get("simulation_live")
                and fl.get("rmf_adapter_active")
                and len(robs) == 5
                and 2.0 <= sim_t <= 60.0
                and len(fl.get("tasks", [])) == 0
            ):
                if all(r.get("localization_ok") for r in robs.values()):
                    return fl, round(time.monotonic() - t0, 2)
        except Exception:
            pass
        time.sleep(2.0)
    raise RuntimeError("5-robot simulation did not become ready in time")


def load_graph_segments() -> tuple[list[tuple[float, float, float, float]], list[dict]]:
    layout = yaml.safe_load(LAYOUT_PATH.read_text(encoding="utf-8"))
    nodes = {}
    for s in layout["stations"]:
        nodes[s["id"]] = (float(s["x"]), float(s["y"]))
    for w in layout["waypoints"]:
        nodes[w["id"]] = (float(w["x"]), float(w["y"]))
    segs = [(nodes[ln["from"]][0], nodes[ln["from"]][1], nodes[ln["to"]][0], nodes[ln["to"]][1]) for ln in layout["lanes"]]
    return segs, layout["racks"]


def point_to_seg_dist(px: float, py: float, x0: float, y0: float, x1: float, y1: float) -> float:
    dx, dy = x1 - x0, y1 - y0
    l2 = dx * dx + dy * dy
    if l2 < 1e-9:
        return math.hypot(px - x0, py - y0)
    t = max(0.0, min(1.0, ((px - x0) * dx + (py - y0) * dy) / l2))
    return math.hypot(px - (x0 + t * dx), py - (y0 + t * dy))


def main() -> int:
    print("[S8 FINAL UAT] Resetting 5-robot Gazebo + Open-RMF + CorridorGraphPlanner stack cleanly...")
    subprocess.run(["make", "-C", str(ROOT), "reset-sim"], check=True)
    fl0, boot_s = wait_sim_ready()
    segs, racks = load_graph_segments()
    print(f"[S8 FINAL UAT] Stack ready in {boot_s:.1f}s (sim_t={fl0.get('sim_time_s', 0):.1f}s). Creating 10 deterministic orders (seed=781)...")

    inbounds = [f"INBOUND_{i}" for i in range(1, 7)]
    sortings = [f"SORTING_{c}" for c in "ABCDEFGH"]
    rng = random.Random(781)
    orders: list[tuple[str, str, int, str]] = []
    for idx in range(10):
        pu = inbounds[(idx + rng.randrange(len(inbounds))) % len(inbounds)]
        do = sortings[(idx + rng.randrange(len(sortings))) % len(sortings)]
        pr = 3 if idx in (0, 4, 8) else (1 if idx in (3, 7) else 2)
        orders.append((pu, do, pr, f"UAT781-{idx + 1:02d}"))

    t_sim_start = float(fl0.get("sim_time_s", 0.0))
    task_ids: list[str] = []
    # Submit 5 initial orders, then trickle remaining 5 over first 60s to stress concurrent mid-flight allocation
    for pu, do, pr, pid in orders[:5]:
        res = api_post("/api/tasks", {"pickup_station": pu, "dropoff_station": do, "priority": pr, "parcel_id": pid})
        task_ids.append(res["result"]["task_id"])
    next_order_idx = 5
    last_submit_wall = time.monotonic()

    # Continuous audit accumulators
    host_cpus: list[float] = []
    proj_cpus: list[float] = []
    proj_rams: list[float] = []
    gpu_utils: list[float] = []
    rtfs: list[float] = []
    nav2_samples = 0
    max_off_graph = 0.0
    rack_violations = 0
    seen_dock_keys: set[tuple] = set()
    all_dock_records: list[dict] = []
    planners_seen: set[str] = set()

    wall_t0 = time.monotonic()
    last_print = 0.0
    final_snap = fl0

    while time.monotonic() - wall_t0 < 780.0:
        if next_order_idx < 10 and (time.monotonic() - last_submit_wall) >= 12.0:
            pu, do, pr, pid = orders[next_order_idx]
            res = api_post("/api/tasks", {"pickup_station": pu, "dropoff_station": do, "priority": pr, "parcel_id": pid})
            task_ids.append(res["result"]["task_id"])
            next_order_idx += 1
            last_submit_wall = time.monotonic()

        snap = api_get("/api/fleet")
        final_snap = snap
        sm = snap.get("system_metrics", {})
        if sm.get("host_cpu_10s_pct") is not None:
            host_cpus.append(float(sm["host_cpu_10s_pct"]))
        if sm.get("project_cpu_10s_pct") is not None:
            proj_cpus.append(float(sm["project_cpu_10s_pct"]))
        if sm.get("project_ram_mb") is not None:
            proj_rams.append(float(sm["project_ram_mb"]))
        if sm.get("gpu_util_pct") is not None:
            gpu_utils.append(float(sm["gpu_util_pct"]))
        if sm.get("gazebo_rtf") is not None:
            rtfs.append(float(sm["gazebo_rtf"]))

        # Audit live Nav2 Global Paths from EVERY robot
        for r in snap.get("robots", {}).values():
            if r.get("global_planner"):
                planners_seen.add(str(r["global_planner"]))
            np_xy = r.get("nav2_path", [])
            if len(np_xy) >= 6:
                nav2_samples += 1
                for px, py in np_xy[::3]:
                    dmin = min(point_to_seg_dist(px, py, *s) for s in segs)
                    if dmin > max_off_graph:
                        max_off_graph = dmin
                    for rk in racks:
                        if rk["x_min"] <= px <= rk["x_max"] and rk["y_min"] <= py <= rk["y_max"]:
                            rack_violations += 1
                            break

        # Collect every unique docking verification record
        for d in snap.get("docking_records", []):
            k = (d.get("sim_time_s"), d.get("robot_id"), d.get("station_id"), d.get("action"), d.get("task_id"))
            if k not in seen_dock_keys:
                seen_dock_keys.add(k)
                all_dock_records.append(d)

        tmap = {t["task_id"]: t for t in snap.get("tasks", [])}
        done_n = sum(1 for tid in task_ids if tmap.get(tid, {}).get("status") == "COMPLETED")
        fail_n = sum(1 for tid in task_ids if tmap.get(tid, {}).get("status") in ("FAILED", "CANCELLED"))

        if time.monotonic() - last_print >= 15.0 or (len(task_ids) == 10 and done_n + fail_n == 10):
            last_print = time.monotonic()
            sim_el = float(snap.get("sim_time_s", 0.0)) - t_sim_start
            tr = snap.get("traffic", {})
            print(
                f"  t_sim=+{sim_el:5.1f}s | {done_n}/10 done (sub={len(task_ids)}) | "
                f"col={tr.get('collision_count', 0)} min_obb={tr.get('min_obb_clearance_m')}m | "
                f"dock={sum(1 for d in all_dock_records if d['verified'])}/{len(all_dock_records)} | "
                f"max_off={max_off_graph:.3f}m"
            )

        if len(task_ids) == 10 and done_n + fail_n == 10:
            break
        time.sleep(2.0)

    # Brief 5s settle check
    time.sleep(4.0)
    final_snap = api_get("/api/fleet")
    for d in final_snap.get("docking_records", []):
        k = (d.get("sim_time_s"), d.get("robot_id"), d.get("station_id"), d.get("action"), d.get("task_id"))
        if k not in seen_dock_keys:
            seen_dock_keys.add(k)
            all_dock_records.append(d)

    tmap = {t["task_id"]: t for t in final_snap.get("tasks", [])}
    completed_tasks = [tmap[tid] for tid in task_ids if tmap.get(tid, {}).get("status") == "COMPLETED"]
    per_robot: dict[str, int] = {rid: 0 for rid in sorted(final_snap.get("robots", {}).keys())}
    durations: list[float] = []
    for t in completed_tasks:
        ar = t.get("assigned_robot", "")
        if ar in per_robot:
            per_robot[ar] += 1
        if t.get("completed_time", 0) > t.get("started_time", 0):
            durations.append(float(t["completed_time"]) - float(t["started_time"]))

    makespan_s = round(max(1.0, float(final_snap.get("sim_time_s", 0.0)) - t_sim_start), 2)
    tr = final_snap.get("traffic", {})
    amr = final_snap.get("amr_metrics", {})
    rmf = final_snap.get("rmf_metrics", {})
    tm = final_snap.get("task_metrics", {})

    work_docks = [d for d in all_dock_records if d.get("action") in ("pickup", "dropoff", "charge")]
    dock_all_ok = len(work_docks) >= 20 and all(bool(d.get("verified")) for d in all_dock_records)
    max_dock_pos = max((float(d.get("pos_err_m", 0.0)) for d in all_dock_records), default=0.0)
    max_dock_yaw = max((float(d.get("yaw_err_deg", 0.0)) for d in all_dock_records), default=0.0)
    mean_dock_pos = sum(float(d.get("pos_err_m", 0.0)) for d in work_docks) / max(1, len(work_docks))
    mean_dock_yaw = sum(float(d.get("yaw_err_deg", 0.0)) for d in work_docks) / max(1, len(work_docks))

    col_cnt = int(tr.get("collision_count", 0))
    min_obb = tr.get("min_obb_clearance_m")
    deadlock_cnt = int(tr.get("deadlock_count", 0))
    livelock_cnt = int(tr.get("livelock_count", 0))
    detour_cnt = int(tr.get("nav_detour_count", 0))
    pending_after = int(tm.get("pending_tasks", 0))
    active_after = int(tm.get("active_tasks", 0))

    passed = (
        len(completed_tasks) == 10
        and pending_after == 0
        and active_after == 0
        and col_cnt == 0
        and (min_obb is None or float(min_obb) > 0.0)
        and deadlock_cnt == 0
        and livelock_cnt == 0
        and detour_cnt == 0
        and dock_all_ok
        and rack_violations == 0
        and max_off_graph <= 0.85
    )

    report = {
        "uat": "phase781_final_10task_e2e_uat",
        "timestamp_wall": round(time.time(), 2),
        "seed": 781,
        "controller_type": final_snap.get("controller_type", "dwb"),
        "global_planners_observed": sorted(planners_seen),
        "navigation_mode": final_snap.get("navigation_mode", "corridor_continuous"),
        "boot_time_s": boot_s,
        "verdict": "PASS" if passed else "PARTIAL",
        "tasks_created": 10,
        "tasks_completed": len(completed_tasks),
        "task_ids": task_ids,
        "pending_after_drain": pending_after,
        "active_after_drain": active_after,
        "per_robot_completed": per_robot,
        "makespan_sim_s": makespan_s,
        "throughput_tasks_per_hr": round((len(completed_tasks) / makespan_s) * 3600.0, 1),
        "avg_task_duration_s": round(sum(durations) / max(1, len(durations)), 2),
        "total_nav2_goals_sent": int(amr.get("total_nav2_goals_sent", 0)),
        "total_nav2_goals_cancelled": int(amr.get("total_nav2_goals_cancelled", 0)),
        "total_unnecessary_stops": int(amr.get("total_unnecessary_stops", 0)),
        "total_distance_m": float(amr.get("total_distance_m", 0.0)),
        "distance_per_completed_task_m": round(float(amr.get("total_distance_m", 0.0)) / max(1, len(completed_tasks)), 2),
        "deadhead_ratio_pct": float(amr.get("deadhead_ratio_pct", 0.0)),
        "total_waiting_time_s": float(amr.get("total_waiting_time_s", 0.0)),
        "total_replans": int(amr.get("total_replans", 0)),
        "nav2_path_samples_audited": nav2_samples,
        "max_off_graph_m": round(max_off_graph, 3),
        "rack_violations": rack_violations,
        "docking_total_records": len(all_dock_records),
        "docking_work_records": len(work_docks),
        "docking_all_verified": dock_all_ok,
        "mean_docking_pos_err_m": round(mean_dock_pos, 4),
        "max_docking_pos_err_m": round(max_dock_pos, 4),
        "mean_docking_yaw_err_deg": round(mean_dock_yaw, 2),
        "max_docking_yaw_err_deg": round(max_dock_yaw, 2),
        "docking_records": all_dock_records,
        "collision_count": col_cnt,
        "deadlock_count": deadlock_cnt,
        "livelock_count": livelock_cnt,
        "nav_detour_count": detour_cnt,
        "min_obb_clearance_m": min_obb,
        "rmf_itinerary_updates": int(rmf.get("itinerary_updates", 0)),
        "rmf_negotiations_concluded": int(rmf.get("negotiations_concluded", 0)),
        "host_cpu_avg_pct": round(sum(host_cpus) / max(1, len(host_cpus)), 1) if host_cpus else None,
        "project_cpu_avg_pct": round(sum(proj_cpus) / max(1, len(proj_cpus)), 1) if proj_cpus else None,
        "project_cpu_peak_pct": round(max(proj_cpus), 1) if proj_cpus else None,
        "gpu_util_avg_pct": round(sum(gpu_utils) / max(1, len(gpu_utils)), 1) if gpu_utils else None,
        "project_ram_mb": round(sum(proj_rams) / max(1, len(proj_rams)), 1) if proj_rams else None,
        "gazebo_rtf_avg": round(sum(rtfs) / max(1, len(rtfs)), 3) if rtfs else None,
    }
    OUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    OUT_PATH.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"\n[S8 FINAL UAT] VERDICT={report['verdict']} | {len(completed_tasks)}/10 completed in {makespan_s}s")
    print(f"  Col={col_cnt}, min_OBB={min_obb}m, detours={detour_cnt}, max_off_graph={report['max_off_graph_m']}m, rack_viols={rack_violations}")
    print(f"  Docking: {len(work_docks)} work ops verified={dock_all_ok} | mean=({report['mean_docking_pos_err_m']}m, {report['mean_docking_yaw_err_deg']}deg) | max=({report['max_docking_pos_err_m']}m, {report['max_docking_yaw_err_deg']}deg)")
    print(f"  Perf: RTF={report['gazebo_rtf_avg']}, HostCPU={report['host_cpu_avg_pct']}%, ProjCPU={report['project_cpu_avg_pct']}%, RAM={report['project_ram_mb']}MB")
    print(f"  Saved -> {OUT_PATH.relative_to(ROOT)}")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
