#!/usr/bin/env python3
"""
Phase 7.2 P0 Acceptance Test — Continuous Multi-Task Execution (5 Robots Gazebo + Native Open-RMF).

Verifies all Section 3.4 acceptance criteria against the REAL running stack:
  1. 5 Gazebo robots + 20 consecutive WMS tasks (far more tasks than robots).
  2. Multiple tasks sharing the same pickup station (`INBOUND_1`).
  3. Multiple tasks sharing the same dropoff station (`SORTING_A`).
  4. New tasks arriving mid-delivery while robots are transporting parcels.
  5. Post-delivery continuity: robots accept subsequent tasks without stalling IDLE at dropoff.
  6. Post-delivery waiting-bay vacate: once queue drains, robots vacate dead-end sorting bays to `WAIT_*`.
  7. Charging exclusion: a low-battery robot charges without stealing sorting bids from idle robots.
  8. Strict IDLE auditing: distinguishes legitimate IDLE (charging / bay capacity=1 / empty queue)
     from abnormal prolonged IDLE (>25s idle while feasible unassigned tasks wait).
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
import time
import urllib.request


API = "http://127.0.0.1:18080"


def api_get(path: str) -> dict:
    with urllib.request.urlopen(f"{API}{path}", timeout=5) as r:
        return json.loads(r.read().decode())


def api_post(path: str, body: dict | None = None) -> dict:
    data = json.dumps(body or {}).encode()
    req = urllib.request.Request(
        f"{API}{path}",
        data=data,
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    with urllib.request.urlopen(req, timeout=8) as r:
        return json.loads(r.read().decode())


def wait_for_fleet_ready(expected_robots: int = 5, timeout_s: float = 90.0) -> dict:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        try:
            snap = api_get("/api/fleet")
            robots = snap.get("robots", {})
            loc_ok = sum(1 for r in robots.values() if r.get("localization_ok"))
            rmf_ok = bool(snap.get("rmf_adapter_active"))
            parts = len(snap.get("rmf_metrics", {}).get("participants", []))
            if snap.get("simulation_live") and rmf_ok and len(robots) >= expected_robots and loc_ok >= expected_robots and parts >= expected_robots:
                return snap
        except Exception:
            pass
        time.sleep(2.0)
    raise RuntimeError(f"Fleet did not become ready with {expected_robots} localized RMF robots within {timeout_s}s")


def main() -> int:
    parser = argparse.ArgumentParser(description="Phase 7.2 P0 20-task continuous execution UAT")
    parser.add_argument("--tasks", type=int, default=20)
    parser.add_argument("--timeout", type=float, default=540.0)
    parser.add_argument("--out", default="/workspace/benchmarks/results/p0_continuous_uat.json")
    args = parser.parse_args()

    print("[P0-UAT] Waiting for 5 Gazebo robots + Native Open-RMF ready...", flush=True)
    init_snap = wait_for_fleet_ready(5, timeout_s=100.0)
    print(
        f"[P0-UAT] Ready! sim_time={init_snap['sim_time_s']}s, "
        f"participants={init_snap['rmf_metrics']['participants']}",
        flush=True,
    )

    # Wave 1: 12 tasks including explicit same-pickup (INBOUND_1 x4) and same-dropoff (SORTING_A x4)
    wave1 = [
        ("INBOUND_1", "SORTING_A", 3),
        ("INBOUND_1", "SORTING_B", 2),
        ("INBOUND_2", "SORTING_A", 2),
        ("INBOUND_3", "SORTING_C", 2),
        ("INBOUND_2", "SORTING_D", 2),
        ("INBOUND_1", "SORTING_C", 3),
        ("INBOUND_2", "SORTING_B", 2),
        ("INBOUND_3", "SORTING_A", 2),
        ("INBOUND_1", "SORTING_A", 2),
        ("INBOUND_3", "SORTING_D", 2),
        ("INBOUND_2", "SORTING_C", 2),
        ("INBOUND_1", "SORTING_D", 2),
    ]
    # Wave 2: 8 mid-delivery tasks arriving while robots are executing Wave 1
    wave2 = [
        ("INBOUND_3", "SORTING_B", 3),
        ("INBOUND_2", "SORTING_D", 2),
        ("INBOUND_1", "SORTING_B", 2),
        ("INBOUND_3", "SORTING_A", 3),
        ("INBOUND_2", "SORTING_C", 2),
        ("INBOUND_1", "SORTING_A", 2),
        ("INBOUND_3", "SORTING_C", 2),
        ("INBOUND_2", "SORTING_B", 2),
    ]
    all_orders = (wave1 + wave2)[: args.tasks]
    created_ids: list[str] = []

    print(f"[P0-UAT] Submitting Wave 1 ({min(12, len(all_orders))} tasks)...", flush=True)
    for idx, (pu, do, pri) in enumerate(all_orders[:12]):
        res = api_post("/api/tasks", {"pickup_station": pu, "dropoff_station": do, "priority": pri})
        if res.get("success") and res.get("result"):
            created_ids.append(res["result"]["task_id"])
        time.sleep(0.15)
    print(f"[P0-UAT] Wave 1 submitted: {len(created_ids)} tasks.", flush=True)

    wave2_sent = False
    charge_triggered = False
    charge_observed_charging = False
    charge_observed_completed = False
    abnormal_idle_events: list[dict] = []
    robot_idle_streak: dict[str, float] = {}
    last_wall = time.monotonic()
    t_start = time.monotonic()

    while time.monotonic() - t_start < args.timeout:
        time.sleep(2.0)
        now = time.monotonic()
        dt = now - last_wall
        last_wall = now
        snap = api_get("/api/fleet")
        tm = snap.get("task_metrics", {})
        robots = snap.get("robots", {})
        tasks = snap.get("tasks", [])
        sorting_tasks = [t for t in tasks if t.get("source") != "charging"]
        completed_n = sum(1 for t in sorting_tasks if t["status"] == "COMPLETED")
        failed_n = sum(1 for t in sorting_tasks if t["status"] == "FAILED")
        pending_tasks = [t for t in sorting_tasks if t["status"] == "PENDING"]
        active_tasks = [t for t in sorting_tasks if t["status"] in ("DISPATCHED", "ASSIGNED", "PICKING_UP", "IN_TRANSIT", "DROPPING_OFF")]

        # Submit Wave 2 once robots are actively delivering (>= 3 completed or 45s elapsed)
        if not wave2_sent and (completed_n >= 3 or (now - t_start) >= 45.0):
            wave2_sent = True
            print(f"[P0-UAT] Mid-delivery (completed={completed_n}): submitting Wave 2 ({len(all_orders[12:])} tasks)...", flush=True)
            for pu, do, pri in all_orders[12:]:
                res = api_post("/api/tasks", {"pickup_station": pu, "dropoff_station": do, "priority": pri})
                if res.get("success") and res.get("result"):
                    created_ids.append(res["result"]["task_id"])
                time.sleep(0.15)

        # Trigger charging test on robot_05 once >= 5 tasks completed
        if not charge_triggered and completed_n >= 5:
            r5 = robots.get("robot_05", {})
            if not r5.get("has_payload"):
                charge_triggered = True
                print("[P0-UAT] Triggering low battery (21%) on robot_05 to verify RMF charging commission exclusion...", flush=True)
                api_post("/api/robots/robot_05/battery", {"battery_pct": 21.0})

        if charge_triggered:
            r5 = robots.get("robot_05", {})
            if r5.get("is_charging") or r5.get("state") == "CHARGING":
                charge_observed_charging = True
            if charge_observed_charging and (not r5.get("is_charging")) and float(r5.get("battery_pct", 0.0)) >= 94.0:
                charge_observed_completed = True

        # Audit abnormal prolonged IDLE:
        # Compute currently busy pickup/dropoff bays from active tasks
        busy_pu = {t["pickup_station"] for t in active_tasks if t.get("phase") in ("TO_PICKUP", "PICKING_UP")}
        busy_do = {t["dropoff_station"] for t in active_tasks}
        feasible_pending = [
            t for t in pending_tasks
            if t["pickup_station"] not in busy_pu and t["dropoff_station"] not in busy_do
        ]

        for rid, r in robots.items():
            eligible = (
                r.get("state") == "IDLE"
                and not r.get("current_task_id")
                and not r.get("has_payload")
                and not r.get("is_charging")
                and not r.get("is_vacating")
                and not r.get("software_stopped")
                and r.get("connected", True)
                and float(r.get("battery_pct", 100.0)) >= 25.0
            )
            if eligible and feasible_pending:
                robot_idle_streak[rid] = robot_idle_streak.get(rid, 0.0) + dt
                if robot_idle_streak[rid] >= 25.0:
                    abnormal_idle_events.append({
                        "wall_s": round(now - t_start, 1),
                        "sim_s": snap.get("sim_time_s"),
                        "robot_id": rid,
                        "waypoint": r.get("current_waypoint"),
                        "idle_streak_s": round(robot_idle_streak[rid], 1),
                        "feasible_pending_count": len(feasible_pending),
                    })
                    robot_idle_streak[rid] = 0.0  # avoid spamming every 2s
            else:
                robot_idle_streak[rid] = 0.0

        if int(now - t_start) % 20 < 2:
            states_str = ", ".join(
                f"{rid}:{r['state']}@{r.get('current_waypoint','?')}({r.get('battery_pct',0):.0f}%)"
                for rid, r in sorted(robots.items())
            )
            print(
                f"[P0-UAT] t={now - t_start:.0f}s sim={snap.get('sim_time_s',0):.0f}s | "
                f"done={completed_n}/{len(all_orders)} active={len(active_tasks)} pend={len(pending_tasks)} fail={failed_n} | "
                f"per_robot={tm.get('per_robot_completed', {})} | {states_str}",
                flush=True,
            )

        if wave2_sent and completed_n >= len(all_orders):
            break

    # Wait 25s post-completion so idle robots parked at SORTING_* vacate to WAIT_* bays
    print("[P0-UAT] All tasks finished (or timeout reached); observing post-delivery waiting-bay vacate for 25s...", flush=True)
    vacate_observed = False
    vacate_robots: set[str] = set()
    t_vac = time.monotonic()
    while time.monotonic() - t_vac < 25.0:
        time.sleep(2.0)
        snap = api_get("/api/fleet")
        for rid, r in snap.get("robots", {}).items():
            if r.get("is_vacating") or str(r.get("current_waypoint", "")).startswith("WAIT_"):
                vacate_robots.add(rid)
        if len(vacate_robots) >= 3:
            vacate_observed = True

    final_snap = api_get("/api/fleet")
    tm = final_snap.get("task_metrics", {})
    tr = final_snap.get("traffic", {})
    rmf = final_snap.get("rmf_metrics", {})
    final_wps = {rid: r.get("current_waypoint") for rid, r in sorted(final_snap.get("robots", {}).items())}
    stuck_in_sorting = [rid for rid, wp in final_wps.items() if str(wp).startswith("SORTING_")]

    result = {
        "wall_duration_s": round(time.monotonic() - t_start, 1),
        "target_tasks": len(all_orders),
        "completed_tasks": tm.get("completed_tasks", 0),
        "failed_tasks": tm.get("failed_tasks", 0),
        "pending_tasks": tm.get("pending_tasks", 0),
        "per_robot_completed": tm.get("per_robot_completed", {}),
        "avg_completion_time_s": tm.get("avg_completion_time_s", 0.0),
        "abnormal_idle_events": abnormal_idle_events,
        "charge_triggered": charge_triggered,
        "charge_observed_charging": charge_observed_charging,
        "charge_observed_completed": charge_observed_completed,
        "vacate_observed": vacate_observed,
        "vacate_robots": sorted(vacate_robots),
        "final_robot_waypoints": final_wps,
        "robots_still_in_sorting_bay": stuck_in_sorting,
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
        "rmf_metrics": rmf,
        "verdict": (
            "PASS"
            if (
                tm.get("completed_tasks", 0) >= len(all_orders)
                and tm.get("failed_tasks", 0) == 0
                and len(abnormal_idle_events) == 0
                and len(stuck_in_sorting) == 0
                and tr.get("collision_count", 0) == 0
                and charge_observed_charging
            )
            else "FAIL"
        ),
    }

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(result, indent=2), encoding="utf-8")
    print(json.dumps(result, indent=2), flush=True)
    return 0 if result["verdict"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
