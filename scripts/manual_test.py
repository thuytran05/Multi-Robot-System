#!/usr/bin/env python3
"""
Phase 7.8.1 Manual Testing Toolkit CLI (`scripts/manual_test.py`).

Supports:
  - `status`: Concise live health, robot states, tasks, docking accuracy, CPU/RAM/RTF.
  - `run --count 3|5|10 --seed 42 --mode inject|fresh`:
      * Prevents concurrent test runs via exclusive flock (`/tmp/warehouse_amr_manual_test.lock`).
      * `inject` (default): creates seeded orders on the currently running simulation without
        disturbing existing active tasks.
      * `fresh`: cleanly resets simulation (`stop_sim.py` + `start-sim`) before running.
      * Tracks ONLY the exact created task IDs, docking errors, collisions & makespan.
      * Writes timestamped JSON to `benchmarks/manual_runs/run_<timestamp>_<n>tasks.json`
        (NEVER overwrites committed benchmark JSONs!).
  - `summary`: Prints the latest saved manual run summary (or lists recent runs).
"""

from __future__ import annotations

import argparse
import fcntl
import json
from pathlib import Path
import subprocess
import sys
import time
import urllib.error
import urllib.request

ROOT = Path(__file__).resolve().parent.parent
RUNS_DIR = ROOT / "benchmarks" / "manual_runs"
LOCK_FILE = Path("/tmp/warehouse_amr_manual_test.lock")
API_BASE = "http://127.0.0.1:18080"


def _http_get(path: str, timeout: float = 4.0) -> dict | None:
    try:
        with urllib.request.urlopen(f"{API_BASE}{path}", timeout=timeout) as r:
            return json.loads(r.read().decode("utf-8"))
    except Exception:
        return None


def _http_post(path: str, body: dict | None = None, timeout: float = 8.0) -> dict | None:
    data = json.dumps(body).encode("utf-8") if body is not None else b""
    req = urllib.request.Request(
        f"{API_BASE}{path}",
        data=data,
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.loads(r.read().decode("utf-8"))
    except Exception as exc:
        return {"success": False, "message": str(exc)}


def cmd_status() -> int:
    health = _http_get("/api/health")
    fleet = _http_get("/api/fleet")
    if not health or not fleet:
        print("[STATUS] Backend API (http://127.0.0.1:18080) is unreachable. Run `make up-gpu` or `make run`.")
        return 1

    live = bool(fleet.get("simulation_live"))
    rmf_on = bool(fleet.get("rmf_enabled") or fleet.get("rmf_adapter_active"))
    robots = sorted(fleet.get("robots", {}).values(), key=lambda r: r.get("robot_id", ""))
    tm = fleet.get("task_metrics", {})
    tr = fleet.get("traffic", {})
    sm = fleet.get("system_metrics", {})
    dock_recs = fleet.get("docking_records", [])

    print("====================================================================")
    print(f" warehouse_amr_system Status | Live={live} | Mode={'Open-RMF' if rmf_on else 'Nav2-Native'}")
    print(
        f" Layout={fleet.get('warehouse_layout')} | Planner={fleet.get('planner_type', 'navfn')} | "
        f"Ctrl={fleet.get('controller_type', 'mppi')} | Nav={fleet.get('navigation_mode')}"
    )
    print("====================================================================")
    print(
        f" Sim Time: {fleet.get('sim_time_s', 0):.1f}s | RTF: {sm.get('gazebo_rtf', 'N/A')} | "
        f"Host CPU: {sm.get('host_cpu_10s_pct', sm.get('cpu_pct', 'N/A'))}% | "
        f"Proj CPU: {sm.get('project_cpu_10s_pct', 'N/A')}% | Proj RAM: {sm.get('project_ram_mb', 'N/A')} MB"
    )
    print(
        f" Tasks: total={tm.get('total_tasks', 0)} completed={tm.get('completed_tasks', 0)} "
        f"active={tm.get('active_tasks', 0)} pending={tm.get('pending_tasks', 0)} failed={tm.get('failed_tasks', 0)}"
    )
    print(
        f" Safety: collisions={tr.get('collision_count', 0)} deadlocks={tr.get('deadlock_count', 0)} "
        f"min_obb={tr.get('min_obb_clearance_m', 'N/A')}m | nav_detours={tr.get('nav_detour_count', 0)} | "
        f"dock_verified={sum(1 for d in dock_recs if d.get('verified'))}/{len(dock_recs)}"
    )
    print("--------------------------------------------------------------------")
    for r in robots:
        dock_s = r.get("docking_state", "IDLE")
        dock_tag = f" dock={dock_s}" if dock_s and dock_s != "IDLE" else ""
        print(
            f"  {r['robot_id']}: {r['state']:<13} @ ({r['x']:5.2f},{r['y']:5.2f},{r['yaw']:5.2f}) "
            f"bat={r['battery_pct']:5.1f}% task={r.get('current_task_id') or '-':<10}"
            f"dest={r.get('mission_destination') or '-':<10}{dock_tag}"
        )
    print("====================================================================")
    return 0


def _wait_sim_ready(timeout_s: float = 95.0) -> bool:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        fleet = _http_get("/api/fleet")
        if fleet and fleet.get("simulation_live"):
            rmf_required = bool(fleet.get("rmf_enabled", False))
            if rmf_required and not fleet.get("rmf_adapter_active"):
                time.sleep(2.0)
                continue
            robots = fleet.get("robots", {})
            if len(robots) >= 1 and all(r.get("localization_ok") for r in robots.values()):
                return True
        time.sleep(2.0)
    return False


def cmd_run(count: int, seed: int, mode: str, scenario: str, wait_drain: bool, timeout_s: float) -> int:
    if count not in (1, 3, 5, 10):
        print(f"[ERROR] Count must be 1, 3, 5, or 10 (got {count}).")
        return 2

    LOCK_FILE.parent.mkdir(parents=True, exist_ok=True)
    lock_fd = LOCK_FILE.open("w")
    try:
        fcntl.flock(lock_fd.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        print("[ERROR] Another manual test run is already active! Wait for it to finish before starting a new run.")
        return 3

    try:
        if mode == "fresh":
            print("[MANUAL TEST] Fresh mode requested -> resetting simulation cleanly...")
            subprocess.run(["make", "-C", str(ROOT), "reset-sim"], check=True)
            if not _wait_sim_ready(timeout_s=100.0):
                print("[ERROR] Simulation failed to become ready after reset.")
                return 4
        else:
            fleet = _http_get("/api/fleet")
            if not fleet or not fleet.get("simulation_live"):
                print("[ERROR] No live simulation detected. Start it first with `make run` (or pass `--mode fresh`).")
                return 4

        pre = _http_get("/api/fleet") or {}
        t_sim_start = float(pre.get("sim_time_s", 0.0))
        pre_col = int(pre.get("traffic", {}).get("collision_count", 0))
        pre_dock_n = len(pre.get("docking_records", []))

        res = _http_post(f"/api/testing/batch-orders?count={count}&seed={seed}&scenario={scenario}")
        if not res or not res.get("success"):
            print(f"[ERROR] Failed to create {count} orders: {res}")
            return 5
        task_ids = list((res.get("result") or {}).get("task_ids", []))
        run_id = f"run_{time.strftime('%Y%m%d_%H%M%S')}_{count}tasks_s{seed}"
        print(f"[MANUAL TEST] {run_id} ({mode}): created {len(task_ids)}/{count} orders -> {task_ids}")

        if not wait_drain:
            print("[MANUAL TEST] Injected orders cleanly (non-blocking). Check progress with `make status`.")
            return 0

        print(f"[MANUAL TEST] Monitoring exact task IDs until completion (timeout {timeout_s:.0f}s)...")
        wall_t0 = time.monotonic()
        done_ids: set[str] = set()
        failed_ids: set[str] = set()
        last_print = 0.0
        final_snap: dict = {}

        while time.monotonic() - wall_t0 < timeout_s:
            snap = _http_get("/api/fleet")
            if not snap:
                time.sleep(2.0)
                continue
            final_snap = snap
            tmap = {t["task_id"]: t for t in snap.get("tasks", [])}
            done_ids = {tid for tid in task_ids if tmap.get(tid, {}).get("status") == "COMPLETED"}
            failed_ids = {tid for tid in task_ids if tmap.get(tid, {}).get("status") in ("FAILED", "CANCELLED")}
            if time.monotonic() - last_print >= 10.0 or len(done_ids) + len(failed_ids) == len(task_ids):
                last_print = time.monotonic()
                sim_el = float(snap.get("sim_time_s", 0.0)) - t_sim_start
                print(
                    f"  t_sim=+{sim_el:5.1f}s | done={len(done_ids)}/{len(task_ids)} "
                    f"failed={len(failed_ids)} | col={int(snap.get('traffic', {}).get('collision_count', 0)) - pre_col}"
                )
            if len(done_ids) + len(failed_ids) == len(task_ids):
                break
            time.sleep(2.0)

        sim_end = float(final_snap.get("sim_time_s", t_sim_start))
        new_col = max(0, int(final_snap.get("traffic", {}).get("collision_count", pre_col)) - pre_col)
        all_dock = final_snap.get("docking_records", [])
        run_dock = [d for d in all_dock[pre_dock_n:] if d.get("task_id") in task_ids or d.get("action") in ("pickup", "dropoff", "charge")]
        max_pos_err = max((float(d.get("pos_err_m", 0.0)) for d in run_dock), default=0.0)
        max_yaw_err = max((float(d.get("yaw_err_deg", 0.0)) for d in run_dock), default=0.0)
        dock_ok = all(bool(d.get("verified")) for d in run_dock) if run_dock else True
        verdict = "PASS" if (len(done_ids) == len(task_ids) and new_col == 0 and dock_ok) else "PARTIAL"

        RUNS_DIR.mkdir(parents=True, exist_ok=True)
        out_path = RUNS_DIR / f"{run_id}.json"
        report = {
            "run_id": run_id,
            "mode": mode,
            "scenario": scenario,
            "seed": seed,
            "timestamp_wall": round(time.time(), 2),
            "verdict": verdict,
            "tasks_requested": count,
            "task_ids": task_ids,
            "tasks_completed": len(done_ids),
            "tasks_failed": len(failed_ids),
            "makespan_sim_s": round(max(0.0, sim_end - t_sim_start), 2),
            "new_collisions": new_col,
            "min_obb_clearance_m": final_snap.get("traffic", {}).get("min_obb_clearance_m"),
            "nav_detour_count": final_snap.get("traffic", {}).get("nav_detour_count", 0),
            "docking_verifications": len(run_dock),
            "docking_all_verified": dock_ok,
            "max_docking_pos_err_m": round(max_pos_err, 4),
            "max_docking_yaw_err_deg": round(max_yaw_err, 2),
            "docking_records": run_dock,
            "system_metrics": final_snap.get("system_metrics", {}),
        }
        out_path.write_text(json.dumps(report, indent=2), encoding="utf-8")
        print(f"\n[MANUAL TEST] Verdict={verdict} | {len(done_ids)}/{len(task_ids)} completed in {report['makespan_sim_s']}s")
        print(f"  Collisions={new_col} | Max Dock PosErr={max_pos_err:.3f}m | Max Dock YawErr={max_yaw_err:.1f}deg")
        print(f"  Saved report -> {out_path.relative_to(ROOT)}")
        return 0 if verdict == "PASS" else 1
    finally:
        fcntl.flock(lock_fd.fileno(), fcntl.LOCK_UN)
        lock_fd.close()


def cmd_summary() -> int:
    if not RUNS_DIR.exists():
        print("[SUMMARY] No manual test runs recorded yet. Run `make test-3`, `make test-5`, or `make test-10`.")
        return 0
    files = sorted(RUNS_DIR.glob("run_*.json"))
    if not files:
        print("[SUMMARY] No manual test runs recorded yet.")
        return 0
    print(f"Recent manual test runs ({len(files)} total in benchmarks/manual_runs/):")
    print("--------------------------------------------------------------------------------")
    for fp in files[-5:]:
        try:
            d = json.loads(fp.read_text(encoding="utf-8"))
            print(
                f"  {d.get('run_id', fp.stem):<32} | {d.get('verdict', '?'):<7} | "
                f"{d.get('tasks_completed', 0)}/{d.get('tasks_requested', 0)} tasks | "
                f"{d.get('makespan_sim_s', 0):5.1f}s | col={d.get('new_collisions', 0)} | "
                f"dock_max=({d.get('max_docking_pos_err_m', 0):.3f}m, {d.get('max_docking_yaw_err_deg', 0):.1f}deg)"
            )
        except Exception:
            continue
    print("--------------------------------------------------------------------------------")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="Manual Testing Toolkit for warehouse_amr_system")
    sub = parser.add_subparsers(dest="cmd", required=True)
    sub.add_parser("status")
    sub.add_parser("summary")
    pr = sub.add_parser("run")
    pr.add_argument("--count", type=int, required=True, choices=[1, 3, 5, 10])
    pr.add_argument("--seed", type=int, default=42)
    pr.add_argument("--mode", choices=["inject", "fresh"], default="inject")
    pr.add_argument("--scenario", default="standard")
    pr.add_argument("--no-wait", action="store_true")
    pr.add_argument("--timeout", type=float, default=420.0)
    args = parser.parse_args()

    if args.cmd == "status":
        return cmd_status()
    if args.cmd == "summary":
        return cmd_summary()
    return cmd_run(args.count, args.seed, args.mode, args.scenario, not args.no_wait, args.timeout)


if __name__ == "__main__":
    sys.exit(main())
