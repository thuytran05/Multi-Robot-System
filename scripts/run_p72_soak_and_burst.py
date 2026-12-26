#!/usr/bin/env python3
"""
Phase 7.2 — 30-Minute Continuous 5-Robot Gazebo + Native Open-RMF Soak & Burst Workload Test.

Runs on the live 5-robot Gazebo + Native Open-RMF stack (NVIDIA GPU headless EGL):
  - Phase A (Burst 20-task UAT, ~0..12 min):
      * Wave 1 (12 tasks, incl. same pickup INBOUND_1 & same dropoff SORTING_A)
      * Wave 2 (8 tasks arriving mid-delivery)
      * Low-battery charging test on robot_05 (21% -> auto charge -> returns to fleet >= 94%)
  - Phase B (Continuous Sustainable Auto-WMS Workload, until T = 28 min):
      * Deterministic auto task generation every 30s (matching ~2.0 tasks/min 5-robot Gazebo throughput)
  - Phase C (Final 2 min Drain & Waiting-Bay Vacate):
      * Disables auto generation and observes robots vacating SORTING_* bays to WAIT_* bays.

Audits every 5s:
  - Per-robot completions, queue growth, throughput, completion time
  - Abnormal prolonged IDLE (>30s eligible IDLE while feasible unassigned task waits)
  - CPU%, GPU%, RAM GB (start/end memory growth), VRAM MiB, RTF
  - Collisions, OBB collisions, near-misses, deadlocks, no-progress, livelock
  - Real Open-RMF itineraries, negotiations, bids, dispatches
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


def wait_ready(expected: int = 5, timeout_s: float = 100.0) -> dict:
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
                and len(robots) >= expected
                and loc_ok >= expected
                and parts >= expected
                and snap.get("task_metrics", {}).get("total_tasks", 0) == 0
            ):
                return snap
        except Exception:
            pass
        time.sleep(2.0)
    raise RuntimeError("5-robot Gazebo + Native Open-RMF stack did not become ready with 0 initial tasks")


def main() -> int:
    parser = argparse.ArgumentParser(description="Phase 7.2 30-min Soak + Burst Workload Test")
    parser.add_argument("--duration", type=float, default=1800.0, help="Total duration in seconds (default 1800 = 30 min)")
    parser.add_argument("--auto-interval", type=float, default=30.0)
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--out", default="benchmarks/results/phase72_soak_30min.json")
    args = parser.parse_args()

    print("[SOAK-30M] Waiting for fresh 5-robot GPU Gazebo + Native Open-RMF stack...", flush=True)
    init_snap = wait_ready(5, timeout_s=100.0)
    t_start = time.monotonic()
    sim_start = float(init_snap.get("sim_time_s", 0.0))
    ram_start_gb = psutil.virtual_memory().used / (1024**3)
    print(f"[SOAK-30M] Ready! sim={sim_start:.1f}s, ram={ram_start_gb:.2f}GB, participants={init_snap['rmf_metrics']['participants']}", flush=True)

    # Phase A: Burst 20 tasks (same pickup + same dropoff + mid-delivery wave)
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

    print("[SOAK-30M] Phase A: Submitting Burst Wave 1 (12 tasks)...", flush=True)
    for pu, do, pri in wave1:
        api_post("/api/tasks", {"pickup_station": pu, "dropoff_station": do, "priority": pri})
        time.sleep(0.12)

    wave2_sent = False
    charge_triggered = False
    charge_started = False
    charge_completed = False
    burst_20_completed_at_s: float | None = None
    auto_started = False
    drain_started = False

    cpu_samples: list[float] = []
    ram_samples: list[float] = []
    gpu_samples: list[float] = []
    vram_samples: list[float] = []
    queue_depths: list[int] = []
    abnormal_idle_events: list[dict] = []
    robot_idle_streak: dict[str, float] = {}
    vacate_observed_robots: set[str] = set()
    timeline: list[dict] = []

    psutil.cpu_percent(interval=None)
    last_loop = time.monotonic()

    while True:
        time.sleep(5.0)
        now = time.monotonic()
        elapsed = now - t_start
        dt = now - last_loop
        last_loop = now

        snap = api_get("/api/fleet")
        tm = snap.get("task_metrics", {})
        robots = snap.get("robots", {})
        tasks = [t for t in snap.get("tasks", []) if t.get("source") != "charging"]
        completed_n = tm.get("completed_tasks", 0)
        pending_tasks = [t for t in tasks if t["status"] == "PENDING"]
        active_tasks = [t for t in tasks if t["status"] in ("DISPATCHED", "ASSIGNED", "PICKING_UP", "IN_TRANSIT", "DROPPING_OFF")]

        # Wave 2 mid-delivery
        if not wave2_sent and (completed_n >= 2 or elapsed >= 45.0):
            wave2_sent = True
            print(f"[SOAK-30M] t={elapsed:.0f}s: Submitting Burst Wave 2 (8 mid-delivery tasks)...", flush=True)
            for pu, do, pri in wave2:
                api_post("/api/tasks", {"pickup_station": pu, "dropoff_station": do, "priority": pri})
                time.sleep(0.12)

        # Charging exclusion & full recovery test on robot_05
        if not charge_triggered and completed_n >= 4:
            r5 = robots.get("robot_05", {})
            if not r5.get("has_payload"):
                charge_triggered = True
                print(f"[SOAK-30M] t={elapsed:.0f}s: Triggering 21% low-battery charging test on robot_05...", flush=True)
                api_post("/api/robots/robot_05/battery", {"battery_pct": 21.0})

        if charge_triggered:
            r5 = robots.get("robot_05", {})
            if r5.get("is_charging") or r5.get("state") == "CHARGING":
                charge_started = True
            if charge_started and not r5.get("is_charging") and float(r5.get("battery_pct", 0.0)) >= 94.0:
                if not charge_completed:
                    charge_completed = True
                    print(f"[SOAK-30M] t={elapsed:.0f}s: robot_05 finished charging ({r5.get('battery_pct')}%) & returned to fleet!", flush=True)

        # Detect completion of initial 20 burst tasks -> transition to Phase B sustainable auto-arrival
        if burst_20_completed_at_s is None and wave2_sent and completed_n >= 20:
            burst_20_completed_at_s = round(elapsed, 1)
            print(f"[SOAK-30M] t={elapsed:.0f}s: ALL 20 BURST TASKS COMPLETED! Per-robot={tm.get('per_robot_completed')}", flush=True)

        if not auto_started and (burst_20_completed_at_s is not None or elapsed >= 780.0) and elapsed < (args.duration - 150.0):
            auto_started = True
            print(f"[SOAK-30M] t={elapsed:.0f}s: Phase B — Enabling deterministic Auto WMS (interval={args.auto_interval}s, seed={args.seed})...", flush=True)
            api_post("/api/tasks/auto", {"enabled": True, "interval_sec": args.auto_interval, "seed": args.seed})

        # Phase C: Final 2.5 minutes drain & waiting-bay vacate
        if auto_started and not drain_started and elapsed >= (args.duration - 150.0):
            drain_started = True
            print(f"[SOAK-30M] t={elapsed:.0f}s: Phase C — Disabling Auto WMS for final drain & waiting-bay vacate...", flush=True)
            api_post("/api/tasks/auto", {"enabled": False, "interval_sec": args.auto_interval, "seed": args.seed})

        # Resource sampling
        cpu_v = psutil.cpu_percent(interval=None)
        ram_v = psutil.virtual_memory().used / (1024**3)
        gpu_v, vram_v = sample_gpu()
        cpu_samples.append(cpu_v)
        ram_samples.append(ram_v)
        gpu_samples.append(gpu_v)
        vram_samples.append(vram_v)
        queue_depths.append(len(pending_tasks))

        # Track waiting bay vacate
        for rid, r in robots.items():
            if r.get("is_vacating") or (r.get("state") == "IDLE" and str(r.get("current_waypoint", "")).startswith("WAIT_")):
                vacate_observed_robots.add(rid)

        # Audit abnormal prolonged IDLE (>30s eligible IDLE while feasible unassigned task waits)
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
                if robot_idle_streak[rid] >= 30.0:
                    abnormal_idle_events.append({
                        "wall_s": round(elapsed, 1),
                        "sim_s": snap.get("sim_time_s"),
                        "robot_id": rid,
                        "waypoint": r.get("current_waypoint"),
                        "idle_streak_s": round(robot_idle_streak[rid], 1),
                        "feasible_pending": len(feasible_pending),
                    })
                    robot_idle_streak[rid] = 0.0
            else:
                robot_idle_streak[rid] = 0.0

        # Print every 60s
        if int(elapsed) % 60 < 5:
            rtf_now = (float(snap.get("sim_time_s", 0.0)) - sim_start) / max(1.0, elapsed)
            timeline.append({
                "wall_s": round(elapsed, 1),
                "completed": completed_n,
                "active": len(active_tasks),
                "pending": len(pending_tasks),
                "cpu_pct": round(cpu_v, 1),
                "ram_gb": round(ram_v, 2),
                "gpu_pct": round(gpu_v, 1),
                "vram_mib": round(vram_v, 1),
                "rtf": round(rtf_now, 3),
            })
            print(
                f"[SOAK-30M] t={elapsed/60:.1f}m | done={completed_n} act={len(active_tasks)} pend={len(pending_tasks)} "
                f"fail={tm.get('failed_tasks',0)} | per_robot={tm.get('per_robot_completed')} | "
                f"CPU={cpu_v:.1f}% GPU={gpu_v:.0f}% RAM={ram_v:.2f}GB VRAM={vram_v:.0f}MiB RTF={rtf_now:.3f} | "
                f"abn_idle={len(abnormal_idle_events)}",
                flush=True,
            )

        if elapsed >= args.duration:
            break

    final_snap = api_get("/api/fleet")
    total_wall = time.monotonic() - t_start
    total_sim = float(final_snap.get("sim_time_s", 0.0)) - sim_start
    ram_end_gb = psutil.virtual_memory().used / (1024**3)
    tm = final_snap.get("task_metrics", {})
    tr = final_snap.get("traffic", {})
    rmf = final_snap.get("rmf_metrics", {})
    final_wps = {rid: f"{r.get('state')}@{r.get('current_waypoint')}" for rid, r in sorted(final_snap.get("robots", {}).items())}
    online_robots = sum(1 for r in final_snap.get("robots", {}).values() if r.get("connected"))

    report = {
        "duration_wall_s": round(total_wall, 1),
        "duration_sim_s": round(total_sim, 1),
        "rtf_avg": round(total_sim / max(1.0, total_wall), 3),
        "burst_20_completed_at_s": burst_20_completed_at_s,
        "task_metrics": tm,
        "throughput_tasks_per_min": round(tm.get("completed_tasks", 0) / max(0.1, total_wall / 60.0), 2),
        "queue_depth_max": max(queue_depths) if queue_depths else 0,
        "queue_depth_end": queue_depths[-1] if queue_depths else 0,
        "abnormal_idle_events": abnormal_idle_events,
        "charge_triggered": charge_triggered,
        "charge_started": charge_started,
        "charge_completed": charge_completed,
        "vacate_observed_robots": sorted(vacate_observed_robots),
        "final_robot_states": final_wps,
        "robot_availability_pct": round(100.0 * online_robots / max(1, len(final_snap.get("robots", {}))), 1),
        "resources": {
            "cpu_avg_pct": round(sum(cpu_samples) / max(1, len(cpu_samples)), 1),
            "cpu_peak_pct": round(max(cpu_samples) if cpu_samples else 0.0, 1),
            "gpu_avg_pct": round(sum(gpu_samples) / max(1, len(gpu_samples)), 1),
            "gpu_peak_pct": round(max(gpu_samples) if gpu_samples else 0.0, 1),
            "ram_start_gb": round(ram_start_gb, 2),
            "ram_end_gb": round(ram_end_gb, 2),
            "ram_growth_gb": round(ram_end_gb - ram_start_gb, 2),
            "ram_peak_gb": round(max(ram_samples) if ram_samples else 0.0, 2),
            "vram_avg_mib": round(sum(vram_samples) / max(1, len(vram_samples)), 1),
            "vram_peak_mib": round(max(vram_samples) if vram_samples else 0.0, 1),
        },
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
        "timeline": timeline,
        "verdict": (
            "PASS"
            if (
                tm.get("completed_tasks", 0) >= 20
                and tm.get("failed_tasks", 0) == 0
                and len(abnormal_idle_events) == 0
                and tr.get("collision_count", 0) == 0
                and tr.get("obb_collision_count", 0) == 0
                and tr.get("deadlock_count", 0) == 0
                and charge_started
                and online_robots == 5
            )
            else "PARTIAL"
        ),
    }

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps(report, indent=2), flush=True)
    return 0 if report["verdict"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
