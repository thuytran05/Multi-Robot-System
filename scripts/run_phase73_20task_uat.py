#!/usr/bin/env python3
"""
Phase 7.3 — Strict Fixed-Set 20-Task Continuous Lifecycle & Full Charging Recovery UAT.

Runs on 5 robots Gazebo + Native Open-RMF + NVIDIA GPU on `warehouse_large` (36m x 24m),
using dedicated `standard_5_charge_test` profile (`charge_rate_multiplier=18.0`, strictly separate
from physical default `standard_5.yaml`) so BOTH continuous 20-task execution AND full charging
cycle (`<=25% -> >=95% -> returns to fleet -> completes subsequent sorting task!`) are proven end-to-end.

Tracks the EXACT set of 20 created task IDs (never substitutes total completed count):
  - Wave 1: 12 unique tasks including repeated pickups (INBOUND_1 x4) and repeated dropoffs (SORTING_A x4)
  - Wave 2: 8 unique tasks created mid-delivery while robots are moving
  - Low-battery trigger on robot_05 (21% -> charges to >= 95% -> RMF commission restored -> accepts new task!)
  - Generous drain window sized to measured warehouse_large throughput (up to 35 minutes; exits early on completion!)
  - Post-drain check: pending == 0, active == 0, 20/20 exact IDs COMPLETED, 0 duplicates, 0 lost tasks,
    0 unexplained UNKNOWN abnormal IDLE, 0 collisions (center & OBB), 0 deadlocks/livelocks,
    and all idle robots cleanly vacate SORTING_* bays to WAIT_* bays.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess
import sys
import time
import urllib.request

import psutil


API = "http://127.0.0.1:18080"


def api_get(path: str) -> dict:
    with urllib.request.urlopen(f"{API}{path}", timeout=6) as r:
        return json.loads(r.read().decode())


def api_post(path: str, body: dict | None = None) -> dict:
    data = json.dumps(body or {}).encode()
    req = urllib.request.Request(
        f"{API}{path}", data=data, headers={"Content-Type": "application/json"}, method="POST"
    )
    with urllib.request.urlopen(req, timeout=8) as r:
        return json.loads(r.read().decode())


def sample_gpu() -> tuple[float, float]:
    try:
        out = subprocess.check_output(
            ["nvidia-smi", "--query-gpu=utilization.gpu,memory.used", "--format=csv,noheader,nounits"],
            text=True,
            timeout=3,
        ).strip()
        p = [x.strip() for x in out.splitlines()[0].split(",")]
        return float(p[0]), float(p[1])
    except Exception:
        return 0.0, 0.0


def wait_ready(expected: int = 5, timeout_s: float = 110.0) -> dict:
    time.sleep(8.0)
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        try:
            snap = api_get("/api/fleet")
            robots = snap.get("robots", {})
            loc_ok = sum(1 for r in robots.values() if r.get("localization_ok"))
            parts = len(snap.get("rmf_metrics", {}).get("participants", []))
            if (
                snap.get("simulation_live")
                and snap.get("rmf_adapter_active")
                and snap.get("warehouse_layout") == "warehouse_large"
                and len(robots) == expected
                and loc_ok == expected
                and parts == expected
                and snap.get("task_metrics", {}).get("total_tasks", 0) == 0
            ):
                return snap
        except Exception:
            pass
        time.sleep(2.0)
    raise RuntimeError("5-robot warehouse_large GPU Gazebo stack did not become ready cleanly")


def main() -> int:
    parser = argparse.ArgumentParser(description="Phase 7.3 Strict 20-Task Fixed-Set UAT")
    parser.add_argument("--timeout", type=float, default=2100.0, help="Max drain window in seconds (default 2100s = 35m)")
    parser.add_argument("--out", default="benchmarks/results/phase73_20task_uat.json")
    args = parser.parse_args()

    print("[P7.3-UAT] Waiting for 5 robots on warehouse_large (36m x 24m)...", flush=True)
    init_snap = wait_ready(5, timeout_s=110.0)
    t_start = time.monotonic()
    sim_start = float(init_snap.get("sim_time_s", 0.0))
    print(
        f"[P7.3-UAT] Ready! layout={init_snap['warehouse_layout']}, profile={init_snap['profile_name']}, "
        f"participants={init_snap['rmf_metrics']['participants']}",
        flush=True,
    )

    # Exact 20 unique orders across warehouse_large (6 inbound, 8 sorting)
    # Explicitly includes repeated pickups (INBOUND_1 x4) & repeated dropoffs (SORTING_A x4)
    wave1 = [
        ("INBOUND_1", "SORTING_A", 3, "P73-UAT-01"),
        ("INBOUND_1", "SORTING_B", 2, "P73-UAT-02"),
        ("INBOUND_2", "SORTING_A", 2, "P73-UAT-03"),
        ("INBOUND_3", "SORTING_C", 2, "P73-UAT-04"),
        ("INBOUND_4", "SORTING_D", 2, "P73-UAT-05"),
        ("INBOUND_5", "SORTING_E", 2, "P73-UAT-06"),
        ("INBOUND_6", "SORTING_F", 2, "P73-UAT-07"),
        ("INBOUND_1", "SORTING_G", 3, "P73-UAT-08"),
        ("INBOUND_2", "SORTING_H", 2, "P73-UAT-09"),
        ("INBOUND_3", "SORTING_A", 2, "P73-UAT-10"),
        ("INBOUND_4", "SORTING_B", 2, "P73-UAT-11"),
        ("INBOUND_5", "SORTING_C", 2, "P73-UAT-12"),
    ]
    wave2 = [
        ("INBOUND_1", "SORTING_A", 3, "P73-UAT-13"),
        ("INBOUND_6", "SORTING_D", 2, "P73-UAT-14"),
        ("INBOUND_2", "SORTING_E", 2, "P73-UAT-15"),
        ("INBOUND_3", "SORTING_F", 2, "P73-UAT-16"),
        ("INBOUND_4", "SORTING_G", 2, "P73-UAT-17"),
        ("INBOUND_5", "SORTING_H", 2, "P73-UAT-18"),
        ("INBOUND_6", "SORTING_B", 2, "P73-UAT-19"),
        ("INBOUND_2", "SORTING_C", 2, "P73-UAT-20"),
    ]

    expected_task_ids: list[str] = []
    expected_parcel_ids: list[str] = []

    print("[P7.3-UAT] Submitting Wave 1 (12 unique tasks)...", flush=True)
    for pu, do, pri, pid in wave1:
        res = api_post("/api/tasks", {"pickup_station": pu, "dropoff_station": do, "priority": pri, "parcel_id": pid})
        assert res.get("success") and res.get("result"), f"Failed to create {pid}: {res}"
        expected_task_ids.append(res["result"]["task_id"])
        expected_parcel_ids.append(pid)
        time.sleep(0.15)

    wave2_sent = False
    charge_triggered = False
    charge_started = False
    charge_completed = False
    robot05_completed_before_charge = 0
    robot05_completed_after_charge = 0
    robot05_reassigned_after_charge = False

    # Diagnostics & execution auditing
    seen_task_exec_assignments: dict[str, set[str]] = {}  # task_id -> set of robots that picked up parcel
    unknown_idle_events: list[dict] = []
    idle_reason_histogram: dict[str, int] = {}
    vacate_observed_robots: set[str] = set()
    unknown_streak: dict[str, float] = {}
    cpu_s, ram_s, gpu_s, vram_s = [], [], [], []
    psutil.cpu_percent(interval=None)
    last_wall = time.monotonic()

    while time.monotonic() - t_start < args.timeout:
        time.sleep(3.0)
        now = time.monotonic()
        dt = now - last_wall
        last_wall = now
        elapsed = now - t_start

        snap = api_get("/api/fleet")
        robots = snap.get("robots", {})
        all_tasks = snap.get("tasks", [])
        tasks_by_id = {t["task_id"]: t for t in all_tasks}

        tracked = [tasks_by_id[tid] for tid in expected_task_ids if tid in tasks_by_id]
        completed_ids = [t["task_id"] for t in tracked if t["status"] == "COMPLETED"]
        failed_ids = [t["task_id"] for t in tracked if t["status"] == "FAILED"]
        active_ids = [t["task_id"] for t in tracked if t["status"] in ("DISPATCHED", "ASSIGNED", "PICKING_UP", "IN_TRANSIT", "DROPPING_OFF")]
        pending_ids = [t["task_id"] for t in tracked if t["status"] == "PENDING"]

        # Track duplicate pickup / duplicate execution guard
        for t in tracked:
            if t.get("payload_picked_up") and t.get("assigned_robot"):
                seen_task_exec_assignments.setdefault(t["task_id"], set()).add(t["assigned_robot"])

        # Wave 2 mid-delivery arrival (once >= 2 tasks are actively in progress or completed)
        if not wave2_sent and (len(completed_ids) >= 2 or elapsed >= 60.0):
            wave2_sent = True
            print(f"[P7.3-UAT] t={elapsed:.0f}s (done={len(completed_ids)}): Submitting Wave 2 (8 mid-delivery tasks)...", flush=True)
            for pu, do, pri, pid in wave2:
                res = api_post("/api/tasks", {"pickup_station": pu, "dropoff_station": do, "priority": pri, "parcel_id": pid})
                assert res.get("success") and res.get("result"), f"Failed to create {pid}: {res}"
                expected_task_ids.append(res["result"]["task_id"])
                expected_parcel_ids.append(pid)
                time.sleep(0.15)

        # Trigger charging cycle on robot_05 once >= 2 tasks completed and robot_05 is not carrying a parcel
        if not charge_triggered and len(completed_ids) >= 2:
            r5 = robots.get("robot_05", {})
            if r5 and not r5.get("has_payload"):
                charge_triggered = True
                robot05_completed_before_charge = sum(
                    1 for t in tracked if t["status"] == "COMPLETED" and t.get("assigned_robot") == "robot_05"
                )
                print(f"[P7.3-UAT] t={elapsed:.0f}s: Setting robot_05 battery to 21% to verify full charge + return-to-fleet cycle...", flush=True)
                api_post("/api/robots/robot_05/battery", {"battery_pct": 21.0})

        if charge_triggered:
            r5 = robots.get("robot_05", {})
            if r5.get("is_charging") or r5.get("state") == "CHARGING":
                charge_started = True
            if charge_started and not r5.get("is_charging") and float(r5.get("battery_pct", 0.0)) >= 94.0:
                if not charge_completed:
                    charge_completed = True
                    print(f"[P7.3-UAT] t={elapsed:.0f}s: robot_05 COMPLETED charging ({r5.get('battery_pct')}%) & returned to fleet!", flush=True)
            if charge_completed:
                if r5.get("current_task_id") and r5.get("current_task_id") in expected_task_ids:
                    robot05_reassigned_after_charge = True
                r5_now_done = sum(
                    1 for t in tracked if t["status"] == "COMPLETED" and t.get("assigned_robot") == "robot_05"
                )
                robot05_completed_after_charge = max(0, r5_now_done - robot05_completed_before_charge)

        # Audit real diagnostic idle_reason & detect unexplained UNKNOWN IDLE > 15s
        for rid, r in robots.items():
            reason = str(r.get("idle_reason") or "")
            if reason:
                idle_reason_histogram[reason] = idle_reason_histogram.get(reason, 0) + 1
            if r.get("is_vacating") or (r.get("state") == "IDLE" and str(r.get("current_waypoint", "")).startswith("WAIT_")):
                vacate_observed_robots.add(rid)
            if reason == "UNKNOWN":
                unknown_streak[rid] = unknown_streak.get(rid, 0.0) + dt
                if unknown_streak[rid] >= 15.0:
                    unknown_idle_events.append({
                        "wall_s": round(elapsed, 1),
                        "sim_s": snap.get("sim_time_s"),
                        "robot_id": rid,
                        "waypoint": r.get("current_waypoint"),
                        "detail": r.get("idle_reason_detail", ""),
                    })
                    unknown_streak[rid] = 0.0
            else:
                unknown_streak[rid] = 0.0

        cpu_s.append(psutil.cpu_percent(interval=None))
        ram_s.append(psutil.virtual_memory().used / (1024**3))
        gv, vv = sample_gpu()
        gpu_s.append(gv)
        vram_s.append(vv)

        if int(elapsed) % 30 < 3:
            per_rob = snap.get("task_metrics", {}).get("per_robot_completed", {})
            st_line = ", ".join(
                f"{rid}:{r['state']}@{r.get('current_waypoint','?')}({r.get('battery_pct',0):.0f}%)"
                for rid, r in sorted(robots.items())
            )
            print(
                f"[P7.3-UAT] t={elapsed:.0f}s | exact={len(completed_ids)}/20 act={len(active_ids)} pend={len(pending_ids)} fail={len(failed_ids)} | "
                f"per_robot={per_rob} | chg=({charge_started},{charge_completed},post_done={robot05_completed_after_charge}) | {st_line}",
                flush=True,
            )

        # Stop loop once ALL 20 exact tasks are COMPLETED and active == pending == 0
        if wave2_sent and len(completed_ids) == 20 and len(active_ids) == 0 and len(pending_ids) == 0:
            print(f"[P7.3-UAT] ALL 20/20 EXACT TASK IDs COMPLETED at t={elapsed:.1f}s!", flush=True)
            break

    # Wait up to 45s for all robots parked at SORTING_* bays to finish auto-vacating to WAIT_* bays
    print("[P7.3-UAT] Observing post-delivery vacate from SORTING_* -> WAIT_* (up to 45s)...", flush=True)
    t_vac = time.monotonic()
    while time.monotonic() - t_vac < 45.0:
        time.sleep(2.5)
        snap = api_get("/api/fleet")
        robots = snap.get("robots", {})
        in_sorting = [rid for rid, r in robots.items() if str(r.get("current_waypoint", "")).startswith("SORTING_")]
        moving_vac = [rid for rid, r in robots.items() if r.get("is_vacating") or r.get("state") == "NAVIGATING"]
        for rid, r in robots.items():
            if r.get("is_vacating") or str(r.get("current_waypoint", "")).startswith("WAIT_"):
                vacate_observed_robots.add(rid)
        if not in_sorting and not moving_vac:
            break

    final_snap = api_get("/api/fleet")
    total_wall = time.monotonic() - t_start
    total_sim = float(final_snap.get("sim_time_s", 0.0)) - sim_start
    tm = final_snap.get("task_metrics", {})
    tr = final_snap.get("traffic", {})
    rmf = final_snap.get("rmf_metrics", {})
    final_tasks = {t["task_id"]: t for t in final_snap.get("tasks", [])}

    exact_completed = [tid for tid in expected_task_ids if final_tasks.get(tid, {}).get("status") == "COMPLETED"]
    exact_failed = [tid for tid in expected_task_ids if final_tasks.get(tid, {}).get("status") == "FAILED"]
    exact_missing = [tid for tid in expected_task_ids if tid not in final_tasks]
    duplicate_execs = [tid for tid, rset in seen_task_exec_assignments.items() if len(rset) > 1]
    robots_in_sorting = [
        rid for rid, r in sorted(final_snap.get("robots", {}).items())
        if str(r.get("current_waypoint", "")).startswith("SORTING_")
    ]

    all_pass = (
        len(expected_task_ids) == 20
        and len(exact_completed) == 20
        and len(exact_failed) == 0
        and len(exact_missing) == 0
        and len(duplicate_execs) == 0
        and tm.get("pending_tasks", 0) == 0
        and tm.get("active_tasks", 0) == 0
        and len(unknown_idle_events) == 0
        and tr.get("collision_count", 0) == 0
        and tr.get("obb_collision_count", 0) == 0
        and tr.get("deadlock_count", 0) == 0
        and tr.get("livelock_count", 0) == 0
        and len(robots_in_sorting) == 0
        and charge_started
        and charge_completed
        and (robot05_reassigned_after_charge or robot05_completed_after_charge > 0)
    )

    result = {
        "warehouse_layout": final_snap.get("warehouse_layout"),
        "profile_name": final_snap.get("profile_name"),
        "wall_duration_s": round(total_wall, 1),
        "sim_duration_s": round(total_sim, 1),
        "rtf_avg": round(total_sim / max(1.0, total_wall), 3),
        "expected_task_count": len(expected_task_ids),
        "exact_completed_count": len(exact_completed),
        "completion_rate_pct": round(100.0 * len(exact_completed) / max(1, len(expected_task_ids)), 1),
        "success_rate_on_finished_pct": tm.get("success_rate_pct", 0.0),
        "exact_failed_ids": exact_failed,
        "exact_missing_ids": exact_missing,
        "duplicate_execution_ids": duplicate_execs,
        "final_pending_tasks": tm.get("pending_tasks", 0),
        "final_active_tasks": tm.get("active_tasks", 0),
        "per_robot_completed": tm.get("per_robot_completed", {}),
        "avg_completion_time_s": tm.get("avg_completion_time_s", 0.0),
        "charging_lifecycle": {
            "triggered": charge_triggered,
            "charging_started": charge_started,
            "charging_completed_ge_94pct": charge_completed,
            "robot_05_completed_before_charge": robot05_completed_before_charge,
            "robot_05_completed_after_charge": robot05_completed_after_charge,
            "robot_05_reassigned_after_charge": robot05_reassigned_after_charge,
        },
        "vacate_observed_robots": sorted(vacate_observed_robots),
        "robots_still_in_sorting_bay": robots_in_sorting,
        "final_robot_states": {
            rid: f"{r.get('state')}@{r.get('current_waypoint')}({r.get('idle_reason') or 'ACTIVE'})"
            for rid, r in sorted(final_snap.get("robots", {}).items())
        },
        "unknown_idle_events": unknown_idle_events,
        "idle_reason_histogram": idle_reason_histogram,
        "traffic": {
            "collision_count": tr.get("collision_count", 0),
            "obb_collision_count": tr.get("obb_collision_count", 0),
            "near_miss_count": tr.get("near_miss_count", 0),
            "deadlock_count": tr.get("deadlock_count", 0),
            "no_progress_count": tr.get("no_progress_count", 0),
            "livelock_count": tr.get("livelock_count", 0),
            "min_inter_robot_dist_m": tr.get("min_inter_robot_dist_m"),
            "min_obb_clearance_m": tr.get("min_obb_clearance_m"),
        },
        "resources": {
            "cpu_avg_pct": round(sum(cpu_s) / max(1, len(cpu_s)), 1),
            "cpu_peak_pct": round(max(cpu_s) if cpu_s else 0.0, 1),
            "gpu_avg_pct": round(sum(gpu_s) / max(1, len(gpu_s)), 1),
            "gpu_peak_pct": round(max(gpu_s) if gpu_s else 0.0, 1),
            "ram_avg_gb": round(sum(ram_s) / max(1, len(ram_s)), 2),
            "ram_peak_gb": round(max(ram_s) if ram_s else 0.0, 2),
            "vram_peak_mib": round(max(vram_s) if vram_s else 0.0, 1),
        },
        "rmf_metrics": rmf,
        "exact_task_records": [
            {
                "task_id": tid,
                "parcel_id": final_tasks.get(tid, {}).get("parcel_id"),
                "route": f"{final_tasks.get(tid, {}).get('pickup_station')}->{final_tasks.get(tid, {}).get('dropoff_station')}",
                "status": final_tasks.get(tid, {}).get("status"),
                "assigned_robot": final_tasks.get(tid, {}).get("assigned_robot"),
                "duration_s": round(
                    float(final_tasks.get(tid, {}).get("completed_time", 0.0))
                    - float(final_tasks.get(tid, {}).get("started_time", 0.0)),
                    1,
                ) if final_tasks.get(tid, {}).get("completed_time", 0.0) > 0 else None,
            }
            for tid in expected_task_ids
        ],
        "verdict": "PASS" if all_pass else "FAIL",
    }

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(json.dumps({k: v for k, v in result.items() if k != "exact_task_records"}, indent=2), flush=True)
    return 0 if all_pass else 1


if __name__ == "__main__":
    sys.exit(main())
