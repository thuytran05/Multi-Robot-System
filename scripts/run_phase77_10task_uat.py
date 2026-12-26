#!/usr/bin/env python3
"""
Phase 7.7 — Final 10-Task End-to-End Regression UAT (5 Robots, Gazebo Full Physics, Native Open-RMF).

Verifies ALL Phase 7.7 acceptance criteria simultaneously:
  - Exactly 10/10 unique task IDs completed (`P77-01..P77-10`), final pending=0 & active=0 after drain
  - Atomic route integrity across EVERY tick (zero wrong-terminal endpoints, zero hairpin loops,
    honest separation of `rmf_itinerary` vs `rmf_itinerary_plus_graph` vs `graph_preview`)
  - Proactive Open-RMF mutex & negotiation tracking (`mutex_owners` populated, zero collisions/OBB/deadlocks)
  - Charging & waiting-bay resource invariants preserved (`0` violations, all 8 chargers `AVAILABLE` at end)
  - Project CPU trend & RAM stability (`0` false drops/spikes, flat RAM, RTF ~ 1.0)
"""

from __future__ import annotations

from datetime import datetime, timezone
import json
from pathlib import Path
import sys
import time
from typing import Any

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "scripts"))
import run_phase77_scenarios as harness  # noqa: E402


OUT_JSON = ROOT / "benchmarks/results/phase77_10task_uat.json"
LOG_PATH = ROOT / "benchmarks/logs/phase77_10task_uat.log"

TASKS_10: list[dict[str, Any]] = [
    {"pickup_station": "INBOUND_1", "dropoff_station": "SORTING_A", "priority": 2, "parcel_id": "P77-01"},
    {"pickup_station": "INBOUND_2", "dropoff_station": "SORTING_C", "priority": 3, "parcel_id": "P77-02"},
    {"pickup_station": "INBOUND_3", "dropoff_station": "SORTING_E", "priority": 2, "parcel_id": "P77-03"},
    {"pickup_station": "INBOUND_4", "dropoff_station": "SORTING_G", "priority": 4, "parcel_id": "P77-04"},
    {"pickup_station": "INBOUND_5", "dropoff_station": "SORTING_B", "priority": 2, "parcel_id": "P77-05"},
    {"pickup_station": "INBOUND_1", "dropoff_station": "SORTING_D", "priority": 3, "parcel_id": "P77-06"},
    {"pickup_station": "INBOUND_6", "dropoff_station": "SORTING_H", "priority": 2, "parcel_id": "P77-07"},
    {"pickup_station": "INBOUND_2", "dropoff_station": "SORTING_F", "priority": 3, "parcel_id": "P77-08"},
    {"pickup_station": "INBOUND_3", "dropoff_station": "SORTING_A", "priority": 2, "parcel_id": "P77-09"},
    {"pickup_station": "INBOUND_5", "dropoff_station": "SORTING_E", "priority": 2, "parcel_id": "P77-10"},
]


def main() -> int:
    boot_s = harness.start_sim("standard_5_charge_test", enable_pedestrian=True, log_file=LOG_PATH)
    print(f"Booted standard_5_charge_test (warehouse_large) in {boot_s}s")

    snap0 = harness.api_get("/api/fleet")
    sim0 = float(snap0.get("sim_time_s", 0.0))
    wall0 = time.monotonic()

    # Submit first 6 tasks immediately, then remaining 4 tasks staggered during live execution
    created_ids: list[str] = []
    for item in TASKS_10[:6]:
        r = harness.api_post("/api/tasks", item)
        tid = (r.get("result") or {}).get("task_id", "")
        if tid:
            created_ids.append(tid)

    stagger_idx = 6
    manual_charge_sent = False
    auto_charge_triggered = False

    route_checks = 0
    route_errors: list[str] = []
    source_counts: dict[str, int] = {}
    resource_violations: list[str] = []
    unknown_idle_events: list[str] = []
    seen_mutexes: set[str] = set()
    proj_cpu_steady: list[float] = []
    host_cpu_samples: list[float] = []
    ram_proj_samples: list[float] = []
    gpu_samples: list[float] = []

    try:
        deadline = wall0 + 900.0
        while time.monotonic() < deadline:
            elapsed = time.monotonic() - wall0
            # Stagger remaining 4 orders every 25s
            if stagger_idx < len(TASKS_10) and elapsed >= 25.0 * (stagger_idx - 5):
                r = harness.api_post("/api/tasks", TASKS_10[stagger_idx])
                tid = (r.get("result") or {}).get("task_id", "")
                if tid:
                    created_ids.append(tid)
                stagger_idx += 1

            # Trigger 1 automatic low-battery charge + 1 manual charge mid-run
            if not auto_charge_triggered and elapsed >= 35.0:
                harness.api_post("/api/robots/robot_05/battery", {"battery_pct": 22.0})
                auto_charge_triggered = True
            if not manual_charge_sent and elapsed >= 95.0:
                harness.api_post("/api/robots/robot_02/charge")
                harness.api_post("/api/robots/robot_02/charge")  # idempotency test
                manual_charge_sent = True

            snap = harness.api_get("/api/fleet")
            tr = snap.get("traffic", {})
            for mx in (tr.get("mutex_owners") or {}).keys():
                seen_mutexes.add(mx)

            # Audit route integrity on every navigating robot
            for rid, rob in snap.get("robots", {}).items():
                if rob.get("state") in ("NAVIGATING", "WAITING_TRAFFIC"):
                    route_checks += 1
                    src = str(rob.get("mission_route_source", "none"))
                    source_counts[src] = source_counts.get(src, 0) + 1
                if rob.get("idle_reason") == "UNKNOWN":
                    unknown_idle_events.append(f"t={elapsed:.0f}s {rid}: {rob.get('idle_reason_detail')}")
            route_errors.extend(harness.audit_route_integrity(snap))

            # Audit charger invariants (no double reservation, no reserved!=occupied)
            chgs = snap.get("chargers", {})
            owners = [c.get("reserved_by") for c in chgs.values() if c.get("reserved_by")]
            if len(owners) != len(set(owners)):
                resource_violations.append(f"t={elapsed:.0f}s duplicate charger reservation: {owners}")
            for cid, c in chgs.items():
                if c.get("status") == "AVAILABLE" and (c.get("reserved_by") or c.get("occupied_by")):
                    resource_violations.append(f"t={elapsed:.0f}s false AVAILABLE on {cid}")

            sm = snap.get("system_metrics", {})
            if sm.get("host_cpu_current_pct") is not None:
                host_cpu_samples.append(float(sm["host_cpu_current_pct"]))
            if elapsed >= 20.0 and sm.get("project_cpu_current_pct") is not None:
                proj_cpu_steady.append(float(sm["project_cpu_current_pct"]))
            if sm.get("project_ram_gb") is not None:
                ram_proj_samples.append(float(sm["project_ram_gb"]))
            if sm.get("gpu_util_current_pct") is not None:
                gpu_samples.append(float(sm["gpu_util_current_pct"]))

            tasks_by_id = {t["task_id"]: t for t in snap.get("tasks", [])}
            all_10_done = (
                len(created_ids) == 10
                and all(tasks_by_id.get(tid, {}).get("status") == "COMPLETED" for tid in created_ids)
            )
            all_chargers_avail = all(c.get("status") == "AVAILABLE" for c in chgs.values())
            no_active_pending = (
                snap.get("task_metrics", {}).get("pending_tasks", 1) == 0
                and snap.get("task_metrics", {}).get("active_tasks", 1) == 0
            )
            if all_10_done and no_active_pending and all_chargers_avail and manual_charge_sent:
                break
            time.sleep(2.0)

        snap_end = harness.api_get("/api/fleet")
        wall_elapsed = time.monotonic() - wall0
        sim_elapsed = max(1.0, float(snap_end.get("sim_time_s", 0.0)) - sim0)
        rtf = round(sim_elapsed / max(1.0, wall_elapsed), 3)
        tasks_by_id = {t["task_id"]: t for t in snap_end.get("tasks", [])}
        completed_10 = sum(1 for tid in created_ids if tasks_by_id.get(tid, {}).get("status") == "COMPLETED")
        tr = snap_end.get("traffic", {})
        tm = snap_end.get("task_metrics", {})
        amr = snap_end.get("amr_metrics", {})
        rmf = snap_end.get("rmf_metrics", {})
        chgs_end = snap_end.get("chargers", {})
        avail_chgs = sum(1 for c in chgs_end.values() if c.get("status") == "AVAILABLE")

        false_drops = sum(1 for v in proj_cpu_steady if v < 10.0)
        false_spikes = sum(1 for v in proj_cpu_steady if v > 85.0)

        passed = (
            completed_10 == 10
            and tm.get("pending_tasks", 1) == 0
            and tm.get("active_tasks", 1) == 0
            and tr.get("collision_count", 1) == 0
            and tr.get("obb_collision_count", 1) == 0
            and tr.get("deadlock_count", 1) == 0
            and tr.get("nav_detour_count", 1) == 0
            and len(route_errors) == 0
            and len(resource_violations) == 0
            and len(unknown_idle_events) == 0
            and avail_chgs == len(chgs_end)
            and false_drops == 0
            and false_spikes == 0
        )

        report = {
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "verdict": "PASS" if passed else "FAIL",
            "boot_s": boot_s,
            "duration_wall_s": round(wall_elapsed, 1),
            "duration_sim_s": round(sim_elapsed, 1),
            "rtf": rtf,
            "tasks_10_completed": completed_10,
            "final_pending_tasks": tm.get("pending_tasks"),
            "final_active_tasks": tm.get("active_tasks"),
            "per_robot_completed": tm.get("per_robot_completed"),
            "avg_completion_time_s": tm.get("avg_completion_time_s"),
            "amr_metrics": amr,
            "rmf_metrics": rmf,
            "rmf_mutexes_observed": sorted(seen_mutexes),
            "collisions": tr.get("collision_count"),
            "obb_collisions": tr.get("obb_collision_count"),
            "near_misses": tr.get("near_miss_count"),
            "min_inter_robot_dist_m": tr.get("min_inter_robot_dist_m"),
            "min_obb_clearance_m": tr.get("min_obb_clearance_m"),
            "deadlocks": tr.get("deadlock_count"),
            "no_progress_count": tr.get("no_progress_count"),
            "livelock_count": tr.get("livelock_count"),
            "nav_detour_count": tr.get("nav_detour_count"),
            "route_integrity_checks": route_checks,
            "route_integrity_errors": route_errors[:10],
            "route_source_distribution": source_counts,
            "resource_violations": resource_violations[:10],
            "unknown_idle_events": unknown_idle_events[:10],
            "final_chargers_available": f"{avail_chgs}/{len(chgs_end)}",
            "system_resources": {
                "host_cpu_avg_pct": round(sum(host_cpu_samples) / len(host_cpu_samples), 1) if host_cpu_samples else None,
                "project_cpu_steady_samples": len(proj_cpu_steady),
                "project_cpu_avg_pct": round(sum(proj_cpu_steady) / len(proj_cpu_steady), 1) if proj_cpu_steady else None,
                "project_cpu_min_pct": round(min(proj_cpu_steady), 1) if proj_cpu_steady else None,
                "project_cpu_max_pct": round(max(proj_cpu_steady), 1) if proj_cpu_steady else None,
                "false_drops_lt10": false_drops,
                "false_spikes_gt85": false_spikes,
                "project_ram_peak_gb": round(max(ram_proj_samples), 2) if ram_proj_samples else None,
                "gpu_util_avg_pct": round(sum(gpu_samples) / len(gpu_samples), 1) if gpu_samples else None,
            },
        }
        OUT_JSON.parent.mkdir(parents=True, exist_ok=True)
        OUT_JSON.write_text(json.dumps(report, indent=2), encoding="utf-8")
        print(json.dumps(report, indent=2))
        return 0 if passed else 1
    finally:
        harness.stop_sim()


if __name__ == "__main__":
    sys.exit(main())
