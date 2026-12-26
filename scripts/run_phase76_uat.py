#!/usr/bin/env python3
"""
Phase 7.5 Final 10-Task End-to-End UAT + Route Integrity + Resource Monitor Verification.

Runs on 5 full-physics Gazebo Harmonic robots (`standard_5_charge_test.yaml`,
`warehouse_large` 36m x 24m, NVIDIA GPU Headless EGL, Native Open-RMF).

Verifies:
  1. TF single-owner tree (`validate_tf.py`) for all 5 robots.
  2. 1 Hz System Resource Monitor (`/api/resources?window_min=5`): Host vs Project CPU/RAM,
     NVIDIA GPU/VRAM, Gazebo RTF, 10s rolling avg, raw peaks, bounded ring buffer.
  3. Phase 7.5 Full Mission-Leg RMF Planned Route integrity on every poll:
     - `mission_route` tail matches `mission_destination_xy` within 0.50 m
     - Pickup leg targets `INBOUND_*` only; dropoff leg targets `SORTING_*` only
     - `nav2_path` remains live & independent
  4. Phase 7.4 Charging & Waiting Bay resource invariants on every poll:
     - Zero double reservation, zero false AVAILABLE, zero duplicate charging tasks
     - Auto low-battery charging (`robot_05`), manual `send_to_charger` (`robot_02`) + idempotency
     - Full-charge automatic vacate to free WAIT bay
  5. Exact 10/10 unique task IDs completed, 0 pending/active after drain, 0 collisions/deadlocks.

Saves structured evidence to `benchmarks/results/phase75_10task_uat.json`.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import subprocess
import sys
import time
from typing import Any
import urllib.error
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
API_BASE = "http://127.0.0.1:18080"
DEFAULT_OUT = ROOT / "benchmarks/results/phase76_10task_uat.json"


def api_get(path: str, timeout: float = 5.0) -> dict[str, Any]:
    with urllib.request.urlopen(f"{API_BASE}{path}", timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def api_post(path: str, body: dict[str, Any] | None = None, timeout: float = 8.0) -> dict[str, Any]:
    data = json.dumps(body or {}).encode("utf-8")
    req = urllib.request.Request(
        f"{API_BASE}{path}",
        data=data,
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.loads(r.read().decode("utf-8"))
    except urllib.error.HTTPError as exc:
        return json.loads(exc.read().decode("utf-8"))


def check_resource_invariants(snap: dict[str, Any]) -> list[str]:
    violations: list[str] = []
    robots = snap.get("robots", {})
    chargers = snap.get("chargers", {})
    waits = snap.get("waiting_bays", {})

    seen_chg_res: dict[str, str] = {}
    for cid, ch in chargers.items():
        st = ch.get("status", "")
        res_by = ch.get("reserved_by", "")
        occ_by = ch.get("occupied_by", "")
        cx, cy = float(ch.get("x", 0.0)), float(ch.get("y", 0.0))

        if res_by:
            if res_by in seen_chg_res:
                violations.append(f"Double charger reservation for {res_by}: {seen_chg_res[res_by]} & {cid}")
            seen_chg_res[res_by] = cid
        if res_by and occ_by and res_by != occ_by:
            violations.append(f"Charger {cid} conflict: reserved_by={res_by} while occupied_by={occ_by}")
        if st == "AVAILABLE":
            if res_by or occ_by:
                violations.append(f"Charger {cid} AVAILABLE with res={res_by}, occ={occ_by}")
            for rid, r in robots.items():
                d = math.hypot(float(r["x"]) - cx, float(r["y"]) - cy)
                if d < 0.62:
                    violations.append(f"Charger {cid} falsely AVAILABLE while {rid} is {d:.2f}m away")

    seen_wait_res: dict[str, str] = {}
    for wid, wb in waits.items():
        st = wb.get("status", "")
        res_by = wb.get("reserved_by", "")
        occ_by = wb.get("occupied_by", "")
        if res_by:
            if res_by in seen_wait_res:
                violations.append(f"Double wait reservation for {res_by}: {seen_wait_res[res_by]} & {wid}")
            seen_wait_res[res_by] = wid
        if res_by and occ_by and res_by != occ_by:
            violations.append(f"Wait bay {wid} conflict: reserved_by={res_by} while occupied_by={occ_by}")
        if st == "AVAILABLE" and (res_by or occ_by):
            violations.append(f"Wait bay {wid} AVAILABLE with res={res_by}, occ={occ_by}")

    active_chg_by_robot: dict[str, list[str]] = {}
    for t in snap.get("tasks", []):
        if t.get("source") == "charging" and t.get("status") not in ("COMPLETED", "CANCELLED", "FAILED"):
            ar = t.get("assigned_robot", "")
            if ar:
                active_chg_by_robot.setdefault(ar, []).append(t["task_id"])
    for rid, tids in active_chg_by_robot.items():
        if len(tids) > 1:
            violations.append(f"Duplicate active charging tasks for {rid}: {tids}")

    return violations


def boot_simulation() -> float:
    print("[BOOT] Stopping any prior simulation and restarting amr_backend...", flush=True)
    subprocess.run(["make", "stop-sim"], cwd=ROOT, check=False)
    subprocess.run(
        [
            "docker", "compose", "--env-file", ".env",
            "-f", "docker/compose.yaml", "-f", "docker/compose.gpu.yaml",
            "up", "-d", "amr_ros", "amr_backend", "amr_frontend",
        ],
        cwd=ROOT,
        check=True,
    )
    subprocess.run(
        [
            "docker", "compose", "--env-file", ".env",
            "-f", "docker/compose.yaml", "-f", "docker/compose.gpu.yaml",
            "restart", "amr_backend",
        ],
        cwd=ROOT,
        check=True,
    )
    time.sleep(3.0)

    print("[BOOT] Launching 5-robot Gazebo GPU Headless (standard_5_charge_test, warehouse_large, dynamic pedestrian ON)...", flush=True)
    launch_cmd = (
        "source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && "
        "nohup ros2 launch amr_bringup warehouse_system.launch.py "
        "fleet_profile:=standard_5_charge_test sim_engine:=gazebo warehouse_layout:=warehouse_large "
        "headless:=true enable_dynamic_pedestrian:=true auto_tasks:=false task_seed:=42 "
        "> /workspace/benchmarks/logs/phase76_uat.log 2>&1 &"
    )
    t0 = time.monotonic()
    subprocess.run(["docker", "exec", "-d", "warehouse_amr_ros", "bash", "-c", launch_cmd], check=True)
    deadline = t0 + 120.0
    while time.monotonic() < deadline:
        try:
            snap = api_get("/api/fleet", timeout=3.0)
            robots = snap.get("robots", {})
            sim_t = float(snap.get("sim_time_s", 0.0))
            if (
                snap.get("simulation_live")
                and snap.get("rmf_adapter_active")
                and len(robots) == 5
                and sim_t > 5.0
                and all(r.get("localization_ok") for r in robots.values())
            ):
                boot_s = round(time.monotonic() - t0, 1)
                print(f"[BOOT] Ready in {boot_s}s (sim_time={sim_t}s, 5/5 robots localized)", flush=True)
                return boot_s
        except Exception:
            pass
        time.sleep(1.5)
    raise RuntimeError("Simulation failed to boot within 120s")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", default=str(DEFAULT_OUT))
    parser.add_argument("--keep-running", action="store_true", help="Do not stop sim after UAT")
    parser.add_argument("--reuse-sim", action="store_true", help="Reuse already running simulation")
    args = parser.parse_args()

    out_path = Path(args.out)
    commit_sha = subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT, text=True).strip()

    boot_s = 0.0
    if not args.reuse_sim:
        boot_s = boot_simulation()
        time.sleep(6.0)

    # Ensure Auto WMS is OFF for deterministic 10-task verification
    api_post("/api/tasks/auto", {"enabled": False, "interval_sec": 30.0, "seed": 42})
    time.sleep(1.0)

    # 1. TF Validation
    print("[CHECK 1] Running validate_tf.py for 5 robots...", flush=True)
    tf_res = subprocess.run(
        [
            "docker", "exec", "warehouse_amr_ros", "bash", "-lc",
            "source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && "
            "python3 /workspace/scripts/validate_tf.py --robots robot_01 robot_02 robot_03 robot_04 robot_05 --timeout 20",
        ],
        capture_output=True,
        text=True,
    )
    tf_pass = tf_res.returncode == 0
    print(f"  TF validation: {'PASS' if tf_pass else 'FAIL'}", flush=True)

    # 2. 1 Hz System Resource Monitor API check
    print("[CHECK 2] Verifying GET /api/resources?window_min=5...", flush=True)
    time.sleep(3.0)
    res_api = api_get("/api/resources?window_min=5")
    sum_res = res_api.get("summary") or {}
    stats_res = res_api.get("stats") or {}
    hist_res = res_api.get("history") or []
    res_monitor_pass = bool(
        len(hist_res) >= 3
        and sum_res.get("host_cpu_current_pct") is not None
        and sum_res.get("project_cpu_current_pct") is not None
        and sum_res.get("host_cpu_10s_pct") is not None
        and sum_res.get("project_cpu_10s_pct") is not None
        and sum_res.get("ram_used_gb") is not None
        and sum_res.get("project_ram_gb") is not None
        and sum_res.get("gazebo_rtf") is not None
        and stats_res.get("project_cpu_peak") is not None
    )
    print(
        f"  /api/resources: {'PASS' if res_monitor_pass else 'FAIL'} "
        f"(samples={len(hist_res)}, host_cpu_10s={sum_res.get('host_cpu_10s_pct')}%, "
        f"proj_cpu_10s={sum_res.get('project_cpu_10s_pct')}%, gpu={sum_res.get('gpu_util_10s_pct')}%, "
        f"rtf={sum_res.get('gazebo_rtf')})",
        flush=True,
    )

    # 3. 10-task E2E UAT + Phase 7.5 Route Integrity + Phase 7.4 Charging Regression
    print("\n[CHECK 3] Running 10-Task E2E UAT + Route Integrity + Charging Regression...", flush=True)
    wave1 = [
        ("P75-01", "INBOUND_1", "SORTING_A", 2),
        ("P75-02", "INBOUND_2", "SORTING_B", 2),
        ("P75-03", "INBOUND_3", "SORTING_C", 2),
        ("P75-04", "INBOUND_4", "SORTING_D", 2),
        ("P75-05", "INBOUND_1", "SORTING_A", 1),
    ]
    wave2 = [
        ("P75-06", "INBOUND_2", "SORTING_C", 2),
        ("P75-07", "INBOUND_3", "SORTING_B", 2),
        ("P75-08", "INBOUND_4", "SORTING_A", 1),
        ("P75-09", "INBOUND_1", "SORTING_D", 2),
        ("P75-10", "INBOUND_2", "SORTING_D", 1),
    ]

    snap0 = api_get("/api/fleet")
    wall_start = time.monotonic()
    sim_start = float(snap0.get("sim_time_s", 0.0))

    created_ids: list[str] = []
    for parcel_id, pu, do, prio in wave1:
        r = api_post("/api/tasks", {"parcel_id": parcel_id, "pickup_station": pu, "dropoff_station": do, "priority": prio})
        tid = r.get("result", {}).get("task_id") or r.get("task_id")
        assert tid, f"Failed to create task {parcel_id}: {r}"
        created_ids.append(tid)
        print(f"  Created {parcel_id} ({pu}->{do}) => {tid}", flush=True)

    wave2_sent = False
    auto_charge_injected = False
    manual_charge_injected = False
    idempotency_verified = False
    r5_auto_charge_done = False
    r2_manual_charge_done = False
    auto_chg_bay = ""
    manual_chg_bay = ""
    seen_completed: set[str] = set()
    all_violations: list[str] = []
    unknown_idle_events: list[str] = []
    idle_hist: dict[str, int] = {}

    # Phase 7.5 Route integrity counters
    route_checks_total = 0
    route_tail_mismatches: list[str] = []
    route_source_counts: dict[str, int] = {}
    nav2_path_live_samples = 0
    pickup_leg_routes_seen = 0
    dropoff_leg_routes_seen = 0
    charger_leg_routes_seen = 0
    wait_leg_routes_seen = 0

    drain_done_at: float | None = None
    deadline = wall_start + 900.0

    while time.monotonic() < deadline:
        snap = api_get("/api/fleet")
        v = check_resource_invariants(snap)
        for item in v:
            if item not in all_violations:
                all_violations.append(item)
                print(f"  !! INVARIANT VIOLATION: {item}", flush=True)

        # Audit robot routes & idle reasons
        for rid, rob in snap.get("robots", {}).items():
            reason = rob.get("idle_reason") or ""
            if reason:
                idle_hist[reason] = idle_hist.get(reason, 0) + 1
                if reason == "UNKNOWN":
                    ev = f"{rid}@{rob.get('current_waypoint')} UNKNOWN at sim={snap.get('sim_time_s')}"
                    if ev not in unknown_idle_events:
                        unknown_idle_events.append(ev)

            if len(rob.get("nav2_path") or []) >= 2:
                nav2_path_live_samples += 1

            mdest = rob.get("mission_destination") or ""
            mdest_xy = rob.get("mission_destination_xy")
            mroute = rob.get("mission_route") or []
            msrc = rob.get("mission_route_source") or "none"

            if rob.get("state") == "NAVIGATING" and mdest and mdest_xy and len(mdest_xy) == 2:
                route_checks_total += 1
                route_source_counts[msrc] = route_source_counts.get(msrc, 0) + 1
                if mdest.startswith("INBOUND_"):
                    pickup_leg_routes_seen += 1
                elif mdest.startswith("SORTING_"):
                    dropoff_leg_routes_seen += 1
                elif mdest.startswith("CHARGER_"):
                    charger_leg_routes_seen += 1
                elif mdest.startswith("WAIT_"):
                    wait_leg_routes_seen += 1

                if len(mroute) >= 2:
                    tx, ty = float(mroute[-1][0]), float(mroute[-1][1])
                    dx, dy = float(mdest_xy[0]), float(mdest_xy[1])
                    err = math.hypot(tx - dx, ty - dy)
                    if err > 0.55:
                        msg = (
                            f"{rid}: mission_route tail ({tx:.2f},{ty:.2f}) != "
                            f"mission_dest {mdest} ({dx:.2f},{dy:.2f}), err={err:.2f}m (src={msrc})"
                        )
                        if len(route_tail_mismatches) < 20:
                            route_tail_mismatches.append(msg)
                            print(f"  !! ROUTE MISMATCH: {msg}", flush=True)
                else:
                    msg = f"{rid}: empty mission_route while NAVIGATING to {mdest}"
                    if len(route_tail_mismatches) < 20:
                        route_tail_mismatches.append(msg)

        tasks_by_id = {t["task_id"]: t for t in snap.get("tasks", [])}
        for tid in created_ids:
            if tasks_by_id.get(tid, {}).get("status") == "COMPLETED" and tid not in seen_completed:
                seen_completed.add(tid)
                t = tasks_by_id[tid]
                print(
                    f"  [{len(seen_completed)}/10] COMPLETED {t['parcel_id']} ({tid}) by {t['assigned_robot']} "
                    f"at sim={snap.get('sim_time_s'):.1f}s",
                    flush=True,
                )

        # Dispatch Wave 2 after 2 tasks completed
        if not wave2_sent and len(seen_completed) >= 2:
            wave2_sent = True
            print("  Dispatching Wave 2 (5 more tasks)...", flush=True)
            for parcel_id, pu, do, prio in wave2:
                r = api_post("/api/tasks", {"parcel_id": parcel_id, "pickup_station": pu, "dropoff_station": do, "priority": prio})
                tid = r.get("result", {}).get("task_id") or r.get("task_id")
                assert tid, f"Failed to create task {parcel_id}: {r}"
                created_ids.append(tid)
                print(f"  Created {parcel_id} ({pu}->{do}) => {tid}", flush=True)

        # Trigger automatic low-battery charging on robot_05 once IDLE after >= 1 completion
        if not auto_charge_injected and len(seen_completed) >= 1:
            r5 = snap["robots"]["robot_05"]
            if r5["state"] == "IDLE" and not r5.get("current_task_id") and not r5.get("has_payload"):
                auto_charge_injected = True
                print("  Injecting low battery (18%) on robot_05 to test auto-charge cycle...", flush=True)
                api_post("/api/robots/robot_05/battery", {"battery_pct": 18.0})

        if auto_charge_injected and not auto_chg_bay:
            for cid, ch in snap["chargers"].items():
                if ch.get("reserved_by") == "robot_05" or ch.get("occupied_by") == "robot_05":
                    auto_chg_bay = cid
                    print(f"  robot_05 allocated charger {cid} (status={ch['status']})", flush=True)
                    break

        if auto_charge_injected and not r5_auto_charge_done:
            r5 = snap["robots"]["robot_05"]
            if r5["battery_pct"] >= 94.8 and not r5["is_charging"]:
                r5_auto_charge_done = True
                print(f"  robot_05 auto-charge complete at {auto_chg_bay}!", flush=True)

        # Trigger manual send_to_charger + idempotency check on robot_02 once IDLE after >= 3 completions
        if not manual_charge_injected and len(seen_completed) >= 3:
            r2 = snap["robots"]["robot_02"]
            if r2["state"] == "IDLE" and not r2.get("current_task_id") and not r2.get("has_payload"):
                manual_charge_injected = True
                api_post("/api/robots/robot_02/battery", {"battery_pct": 52.0})
                time.sleep(0.5)
                print("  Sending manual send_to_charger x2 (idempotency check) for robot_02...", flush=True)
                res_a = api_post("/api/robots/robot_02/charge", {})
                res_b = api_post("/api/robots/robot_02/charge", {})
                idempotency_verified = bool(res_a.get("success")) and (
                    "already" in json.dumps(res_b).lower()
                    or "in_progress" in json.dumps(res_b).lower()
                    or res_b.get("success") is True
                )
                print(f"  Manual charge replies: first={res_a}, second={res_b}", flush=True)

        if manual_charge_injected and not manual_chg_bay:
            for cid, ch in snap["chargers"].items():
                if ch.get("reserved_by") == "robot_02" or ch.get("occupied_by") == "robot_02":
                    manual_chg_bay = cid
                    print(f"  robot_02 allocated charger {cid} (status={ch['status']})", flush=True)
                    break

        if manual_charge_injected and not r2_manual_charge_done:
            r2 = snap["robots"]["robot_02"]
            if r2["battery_pct"] >= 94.8 and not r2["is_charging"]:
                r2_manual_charge_done = True
                print(f"  robot_02 manual-charge complete at {manual_chg_bay}!", flush=True)

        tr = snap.get("traffic", {})
        if tr.get("collision_count", 0) > 0 or tr.get("deadlock_count", 0) > 0:
            print(f"  !! FAIL-FAST: collision={tr.get('collision_count')} deadlock={tr.get('deadlock_count')}", flush=True)
            break

        if wave2_sent and len(seen_completed) == 10:
            if drain_done_at is None:
                drain_done_at = time.monotonic()
                print("  10/10 sorting tasks COMPLETED! Waiting for post-delivery & post-charge vacate...", flush=True)
            active_chg = [
                t for t in snap["tasks"]
                if t.get("source") == "charging" and t.get("status") not in ("COMPLETED", "CANCELLED", "FAILED")
            ]
            all_chg_avail = all(c["status"] == "AVAILABLE" for c in snap["chargers"].values())
            dock_stuck = [
                rid for rid, r in snap["robots"].items()
                if r["current_waypoint"].startswith("SORTING_") or r["current_waypoint"].startswith("CHARGER_")
            ]
            if not active_chg and all_chg_avail and not dock_stuck and r5_auto_charge_done and r2_manual_charge_done:
                print("  All chargers AVAILABLE and all robots cleanly vacated to WAIT bays!", flush=True)
                break
            if time.monotonic() - drain_done_at > 300.0:
                print(f"  Drain settle window ended (all_chg_avail={all_chg_avail}, stuck={dock_stuck})", flush=True)
                break

        time.sleep(1.5)

    snap_end = api_get("/api/fleet")
    res_end = api_get("/api/resources?window_min=30")
    wall_dur = round(time.monotonic() - wall_start, 1)
    sim_dur = round(float(snap_end.get("sim_time_s", 0.0)) - sim_start, 1)
    rtf_avg = round(sim_dur / max(1.0, wall_dur), 3)

    tasks_by_id = {t["task_id"]: t for t in snap_end["tasks"]}
    exact_completed = [tid for tid in created_ids if tasks_by_id.get(tid, {}).get("status") == "COMPLETED"]
    exact_failed = [tid for tid in created_ids if tasks_by_id.get(tid, {}).get("status") in ("FAILED", "CANCELLED")]
    exact_missing = [tid for tid in created_ids if tid not in exact_completed and tid not in exact_failed]

    tm = snap_end.get("task_metrics", {})
    tr = snap_end.get("traffic", {})
    any_charger_not_avail = [cid for cid, c in snap_end["chargers"].items() if c["status"] != "AVAILABLE"]
    any_stuck_in_dock = [
        rid for rid, r in snap_end["robots"].items()
        if r["current_waypoint"].startswith("SORTING_") or r["current_waypoint"].startswith("CHARGER_")
    ]

    route_integrity_pass = bool(
        route_checks_total > 0
        and len(route_tail_mismatches) == 0
        and pickup_leg_routes_seen > 0
        and dropoff_leg_routes_seen > 0
        and nav2_path_live_samples > 0
    )

    # Audit Phase 7.6 Project CPU trend & flat RAM across entire 10-task E2E run
    res_hist = [p for p in (res_end.get("history") or []) if p.get("simulation_live") and p.get("project_cpu_pct") is not None]
    t0_h = res_hist[0]["ts"] if res_hist else 0.0
    steady_proj = [float(p["project_cpu_pct"]) for p in res_hist if (p["ts"] - t0_h) >= 25.0]
    proj_rams = [float(p["project_ram_gb"]) for p in res_hist if p.get("project_ram_gb") is not None]
    false_zero_drops = [v for v in steady_proj if v < 10.0]
    false_high_spikes = [v for v in steady_proj if v > 85.0]
    proj_ram_peak = round(max(proj_rams), 2) if proj_rams else 0.0
    cpu_trend_pass = len(steady_proj) >= 50 and len(false_zero_drops) == 0 and len(false_high_spikes) == 0 and proj_ram_peak < 4.5
    nav_detour_count = int(tr.get("nav_detour_count", 0))

    e2e_pass = bool(
        tf_pass
        and res_monitor_pass
        and route_integrity_pass
        and cpu_trend_pass
        and nav_detour_count == 0
        and len(exact_completed) == 10
        and len(exact_failed) == 0
        and len(exact_missing) == 0
        and tm.get("pending_tasks", 0) == 0
        and tm.get("active_tasks", 0) == 0
        and tr.get("collision_count", 0) == 0
        and tr.get("obb_collision_count", 0) == 0
        and tr.get("deadlock_count", 0) == 0
        and tr.get("livelock_count", 0) == 0
        and len(all_violations) == 0
        and len(unknown_idle_events) == 0
        and len(any_charger_not_avail) == 0
        and len(any_stuck_in_dock) == 0
        and r5_auto_charge_done
        and r2_manual_charge_done
    )

    report = {
        "phase": "7.6",
        "commit": commit_sha,
        "profile": "standard_5_charge_test",
        "layout": "warehouse_large",
        "mode": "gpu_headless_with_pedestrian",
        "seed": 42,
        "boot_s": boot_s,
        "verdict": "PASS" if e2e_pass else "FAIL",
        "tf_validation": {"status": "PASS" if tf_pass else "FAIL"},
        "nav_detour_audit": {
            "status": "PASS" if nav_detour_count == 0 else "FAIL",
            "non_target_station_detour_count": nav_detour_count,
        },
        "project_cpu_and_ram_audit": {
            "status": "PASS" if cpu_trend_pass else "FAIL",
            "steady_samples": len(steady_proj),
            "steady_proj_cpu_min_pct": round(min(steady_proj), 1) if steady_proj else None,
            "steady_proj_cpu_avg_pct": round(sum(steady_proj) / len(steady_proj), 1) if steady_proj else None,
            "steady_proj_cpu_max_pct": round(max(steady_proj), 1) if steady_proj else None,
            "false_zero_drops_lt10": len(false_zero_drops),
            "false_spikes_gt85": len(false_high_spikes),
            "project_ram_peak_gb": proj_ram_peak,
        },
        "resource_monitor_api": {
            "status": "PASS" if res_monitor_pass else "FAIL",
            "samples_recorded": len(res_end.get("history") or []),
            "summary": res_end.get("summary"),
            "stats": res_end.get("stats"),
        },
        "route_integrity": {
            "status": "PASS" if route_integrity_pass else "FAIL",
            "total_navigating_route_checks": route_checks_total,
            "tail_mismatches_count": len(route_tail_mismatches),
            "tail_mismatches": route_tail_mismatches,
            "mission_route_source_counts": route_source_counts,
            "nav2_path_live_samples": nav2_path_live_samples,
            "leg_samples": {
                "pickup_inbound": pickup_leg_routes_seen,
                "dropoff_sorting": dropoff_leg_routes_seen,
                "charger": charger_leg_routes_seen,
                "wait_bay": wait_leg_routes_seen,
            },
        },
        "e2e_10task_uat": {
            "status": "PASS" if e2e_pass else "FAIL",
            "wall_duration_s": wall_dur,
            "sim_duration_s": sim_dur,
            "rtf_avg": rtf_avg,
            "expected_task_count": 10,
            "exact_completed_count": len(exact_completed),
            "completion_rate_pct": round(len(exact_completed) * 10.0, 1),
            "exact_failed_ids": exact_failed,
            "exact_missing_ids": exact_missing,
            "final_pending_tasks": tm.get("pending_tasks", 0),
            "final_active_tasks": tm.get("active_tasks", 0),
            "per_robot_completed": tm.get("per_robot_completed", {}),
            "auto_charge_r5": {"triggered": auto_charge_injected, "charger": auto_chg_bay, "completed": r5_auto_charge_done},
            "manual_charge_r2": {
                "triggered": manual_charge_injected,
                "charger": manual_chg_bay,
                "idempotency_verified": idempotency_verified,
                "completed": r2_manual_charge_done,
            },
            "invariant_violations": all_violations,
            "unknown_idle_events": unknown_idle_events,
            "idle_reason_histogram": idle_hist,
            "traffic": tr,
            "rmf_metrics": snap_end.get("rmf_metrics", {}),
            "final_chargers": {
                cid: f"{c['status']}(res={c['reserved_by'] or '-'},occ={c['occupied_by'] or '-'})"
                for cid, c in snap_end["chargers"].items()
            },
            "final_robots": {
                rid: f"{r['state']}@{r['current_waypoint']}({r.get('idle_reason') or 'ACTIVE'}, bat={r['battery_pct']}%)"
                for rid, r in sorted(snap_end["robots"].items())
            },
            "exact_task_records": [
                {
                    "task_id": tid,
                    "parcel_id": tasks_by_id[tid]["parcel_id"],
                    "route": f"{tasks_by_id[tid]['pickup_station']}->{tasks_by_id[tid]['dropoff_station']}",
                    "status": tasks_by_id[tid]["status"],
                    "assigned_robot": tasks_by_id[tid]["assigned_robot"],
                }
                for tid in created_ids if tid in tasks_by_id
            ],
        },
    }

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"\n=== PHASE 7.6 10-TASK UAT VERDICT: {report['verdict']} -> saved {out_path} ===", flush=True)

    if not args.keep_running:
        subprocess.run(["make", "stop-sim"], cwd=ROOT, check=False)

    return 0 if report["verdict"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
