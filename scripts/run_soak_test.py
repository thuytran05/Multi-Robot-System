#!/usr/bin/env python3
"""
Long-Duration Soak Test Harness (`scripts/run_soak_test.py` — Phase 7.1).

Runs continuous multi-robot Gazebo Harmonic operation (default: 30 minutes = 1800s)
with automated WMS task generation and records time-series snapshots every 60 seconds:
  - Task throughput, completions, queue growth (pending/active/failed)
  - Physical ground-truth collisions (<0.50m) & near-misses (<0.65m)
  - AMCL localization RMSE / max error
  - Deadlock, starvation, no-progress, livelock counts
  - Charging events & battery range
  - Process RSS memory growth (fleet_adapter, rmf_traffic_schedule, gz, total RAM)
  - CPU usage, Gazebo RTF, robot availability %
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import subprocess
import time
from typing import Any

from amr_interfaces.srv import FleetControl
from geometry_msgs.msg import PoseStamped
import psutil
import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
import yaml


class SoakMonitor(Node):
    def __init__(self, robot_ids: list[str]) -> None:
        super().__init__("amr_soak_monitor")
        self.robot_ids = robot_ids
        self.latest_state: dict[str, Any] = {}
        self.gt_poses: dict[str, tuple[float, float]] = {}
        self.clock_samples: list[tuple[float, float]] = []
        self.gt_min_dist_m: float = 999.0
        self.gt_collisions: int = 0
        self.gt_near_misses: int = 0
        self._col_pairs: set[tuple[str, str]] = set()
        self._near_pairs: set[tuple[str, str]] = set()
        self.loc_sq_errs: list[float] = []
        self.loc_max_err: float = 0.0
        self.charging_events_seen: set[str] = set()

        self.create_subscription(String, "/fleet/state_json", self._on_state, 10)
        self.create_subscription(Clock, "/clock", self._on_clock, 10)
        for rid in robot_ids:
            self.create_subscription(
                PoseStamped,
                f"/{rid}/ground_truth_pose",
                lambda m, r=rid: self._on_gt(r, m),
                10,
            )
        self.ctrl = self.create_client(FleetControl, "/fleet/control")

    def _on_state(self, msg: String) -> None:
        try:
            self.latest_state = json.loads(msg.data)
            for rid, r in self.latest_state.get("robots", {}).items():
                if r.get("is_charging") or r.get("state") == "CHARGING":
                    self.charging_events_seen.add(f"{rid}@{r.get('current_task_id', 'chg')}")
        except Exception:
            pass

    def _on_clock(self, msg: Clock) -> None:
        self.clock_samples.append((time.monotonic(), msg.clock.sec + msg.clock.nanosec * 1e-9))
        if len(self.clock_samples) > 400:
            self.clock_samples = self.clock_samples[-400:]

    def _on_gt(self, rid: str, msg: PoseStamped) -> None:
        self.gt_poses[rid] = (float(msg.pose.position.x), float(msg.pose.position.y))

    def audit_gt(self) -> None:
        rids = sorted(self.gt_poses.keys())
        cur_c: set[tuple[str, str]] = set()
        cur_n: set[tuple[str, str]] = set()
        for i in range(len(rids)):
            for j in range(i + 1, len(rids)):
                ra, rb = rids[i], rids[j]
                d = math.hypot(
                    self.gt_poses[ra][0] - self.gt_poses[rb][0],
                    self.gt_poses[ra][1] - self.gt_poses[rb][1],
                )
                if d < self.gt_min_dist_m:
                    self.gt_min_dist_m = d
                pair = (ra, rb)
                if d < 0.50:
                    cur_c.add(pair)
                    if pair not in self._col_pairs:
                        self.gt_collisions += 1
                elif d < 0.65:
                    cur_n.add(pair)
                    if pair not in self._near_pairs:
                        self.gt_near_misses += 1
        self._col_pairs = cur_c
        self._near_pairs = cur_n

        robs = self.latest_state.get("robots", {})
        for rid, (gx, gy) in self.gt_poses.items():
            rt = robs.get(rid)
            if not rt or not rt.get("localization_ok"):
                continue
            err = math.hypot(float(rt["x"]) - gx, float(rt["y"]) - gy)
            self.loc_sq_errs.append(err * err)
            if len(self.loc_sq_errs) > 5000:
                self.loc_sq_errs = self.loc_sq_errs[-5000:]
            if err > self.loc_max_err:
                self.loc_max_err = err

    def window_rtf(self) -> float | None:
        if len(self.clock_samples) < 4:
            return None
        w0, s0 = self.clock_samples[0]
        w1, s1 = self.clock_samples[-1]
        if w1 - w0 < 1.0:
            return None
        return round((s1 - s0) / (w1 - w0), 3)

    def call(self, cmd: str, target: str = "", payload: dict[str, Any] | None = None) -> tuple[bool, str]:
        if not self.ctrl.wait_for_service(timeout_sec=10.0):
            return False, "unavailable"
        req = FleetControl.Request()
        req.command = cmd
        req.target_id = target
        req.payload_json = json.dumps(payload or {})
        fut = self.ctrl.call_async(req)
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < 6.0:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not fut.done():
            return False, "timeout"
        res = fut.result()
        return bool(res.success), str(res.message)


def process_rss_mib() -> dict[str, float]:
    buckets = {"fleet_adapter": 0.0, "rmf_schedule": 0.0, "gazebo": 0.0, "nav2_total": 0.0}
    for p in psutil.process_iter(["cmdline", "memory_info"]):
        try:
            cmd = " ".join(p.info["cmdline"] or [])
            rss = p.info["memory_info"].rss / (1024**2)
            if "fleet_adapter_node" in cmd:
                buckets["fleet_adapter"] += rss
            elif "rmf_traffic_schedule" in cmd:
                buckets["rmf_schedule"] += rss
            elif "gz sim" in cmd:
                buckets["gazebo"] += rss
            elif any(k in cmd for k in ("controller_server", "planner_server", "bt_navigator", "amcl", "ekf_node")):
                buckets["nav2_total"] += rss
        except Exception:
            continue
    return {k: round(v, 1) for k, v in buckets.items()}


def git_sha() -> str:
    try:
        return subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], cwd="/workspace", text=True).strip()
    except Exception:
        return "unknown"


def main() -> None:
    parser = argparse.ArgumentParser(description="Long-duration Gazebo AMR soak test.")
    parser.add_argument("--profile", default="standard_5")
    parser.add_argument("--duration-s", type=float, default=1800.0, help="Total soak duration in seconds (default 1800s = 30m)")
    parser.add_argument("--interval-s", type=float, default=22.0, help="Auto WMS task generation interval (s)")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--sample-period-s", type=float, default=60.0)
    parser.add_argument("--trigger-charge-test-at-s", type=float, default=420.0, help="Set robot_03 to 22%% at this mark to verify live mid-soak charging")
    parser.add_argument("--output", type=Path, default=Path("/workspace/benchmarks/soak_standard_5_gazebo.json"))
    args = parser.parse_args()

    fleet_cfg = yaml.safe_load(Path(f"/workspace/config/fleet/{args.profile}.yaml").read_text(encoding="utf-8"))
    robot_ids = [str(r["id"]) for r in fleet_cfg["robots"]]

    rclpy.init()
    node = SoakMonitor(robot_ids)
    try:
        # Wait for full readiness
        t_wait = time.monotonic()
        while time.monotonic() - t_wait < 60.0:
            rclpy.spin_once(node, timeout_sec=0.2)
            st = node.latest_state
            robs = st.get("robots", {})
            if (
                len(robs) >= len(robot_ids)
                and all(r.get("localization_ok") for r in robs.values())
                and int(st.get("rmf_metrics", {}).get("participants_count", 0)) >= len(robot_ids)
            ):
                break

        # Enable automated seeded WMS task generation
        node.call("set_auto_tasks", "", {"enabled": True, "interval_sec": args.interval_s, "seed": args.seed})

        t_start = time.monotonic()
        last_sample = t_start
        charge_triggered = False
        psutil.cpu_percent(interval=None)
        timeline: list[dict[str, Any]] = []
        avail_ticks = 0
        total_ticks = 0
        cpu_samples: list[float] = []
        ram_samples: list[float] = []
        rtf_samples: list[float] = []

        while time.monotonic() - t_start < args.duration_s:
            rclpy.spin_once(node, timeout_sec=0.25)
            node.audit_gt()
            elapsed = time.monotonic() - t_start

            # Optional live mid-soak charging verification (sets robot_03 to 22% once)
            if args.trigger_charge_test_at_s > 0 and not charge_triggered and elapsed >= args.trigger_charge_test_at_s:
                charge_triggered = True
                target_rid = robot_ids[min(2, len(robot_ids) - 1)]
                node.call("set_battery", target_rid, {"battery_pct": 22.0})

            robs = node.latest_state.get("robots", {})
            if robs:
                total_ticks += 1
                online = sum(
                    1 for r in robs.values()
                    if r.get("connected", True) and r.get("localization_ok") and r.get("state") != "FAULT"
                )
                avail_ticks += online / len(robs)

            if time.monotonic() - last_sample >= args.sample_period_s:
                last_sample = time.monotonic()
                cpu = round(psutil.cpu_percent(interval=None), 1)
                ram_mib = round(psutil.virtual_memory().used / (1024**2), 1)
                rtf = node.window_rtf()
                cpu_samples.append(cpu)
                ram_samples.append(ram_mib)
                if rtf is not None:
                    rtf_samples.append(rtf)
                st = node.latest_state
                tm = st.get("task_metrics", {})
                tr = st.get("traffic", {})
                rmf = st.get("rmf_metrics", {})
                bats = [float(r.get("battery_pct", 0.0)) for r in st.get("robots", {}).values()]
                snap = {
                    "elapsed_s": round(elapsed, 1),
                    "sim_time_s": st.get("sim_time_s", 0.0),
                    "completed_tasks": tm.get("completed_tasks", 0),
                    "active_tasks": tm.get("active_tasks", 0),
                    "pending_tasks": tm.get("pending_tasks", 0),
                    "failed_tasks": tm.get("failed_tasks", 0),
                    "starvation_count": tm.get("starvation_count", 0),
                    "throughput_per_min": round(tm.get("completed_tasks", 0) / max(0.01, elapsed / 60.0), 2),
                    "gt_collisions": node.gt_collisions,
                    "gt_near_misses": node.gt_near_misses,
                    "deadlocks": tr.get("deadlock_count", 0),
                    "no_progress": tr.get("no_progress_count", 0),
                    "livelocks": tr.get("livelock_count", 0),
                    "rmf_itineraries": rmf.get("itinerary_updates", 0),
                    "rmf_negotiations": rmf.get("negotiations_triggered", 0),
                    "min_battery_pct": round(min(bats), 1) if bats else 0.0,
                    "charging_robots": sum(1 for r in st.get("robots", {}).values() if r.get("is_charging")),
                    "cpu_pct": cpu,
                    "ram_mib": ram_mib,
                    "rtf": rtf,
                    "proc_rss_mib": process_rss_mib(),
                }
                timeline.append(snap)
                print(json.dumps(snap), flush=True)

                # Periodically flush partial report to disk so progress is never lost
                args.output.parent.mkdir(parents=True, exist_ok=True)
                args.output.write_text(json.dumps({"status": "RUNNING", "timeline": timeline}, indent=2), encoding="utf-8")

        # Disable auto tasks cleanly at end
        node.call("set_auto_tasks", "", {"enabled": False, "interval_sec": args.interval_s, "seed": args.seed})

        st = node.latest_state
        tm = st.get("task_metrics", {})
        tr = st.get("traffic", {})
        rmf = st.get("rmf_metrics", {})
        elapsed_total = round(time.monotonic() - t_start, 2)
        loc_rmse = round(math.sqrt(sum(node.loc_sq_errs) / len(node.loc_sq_errs)), 4) if node.loc_sq_errs else None

        mem_growth_mib = round(timeline[-1]["ram_mib"] - timeline[0]["ram_mib"], 1) if len(timeline) >= 2 else 0.0
        adapter_rss_growth = (
            round(timeline[-1]["proc_rss_mib"]["fleet_adapter"] - timeline[0]["proc_rss_mib"]["fleet_adapter"], 1)
            if len(timeline) >= 2 else 0.0
        )
        rmf_rss_growth = (
            round(timeline[-1]["proc_rss_mib"]["rmf_schedule"] - timeline[0]["proc_rss_mib"]["rmf_schedule"], 1)
            if len(timeline) >= 2 else 0.0
        )

        report = {
            "status": "COMPLETED",
            "timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
            "commit_sha": git_sha(),
            "profile": args.profile,
            "sim_engine": "gazebo",
            "seed": args.seed,
            "auto_interval_s": args.interval_s,
            "duration_s": elapsed_total,
            "robot_count": len(robot_ids),
            "summary": {
                "total_tasks_generated": tm.get("total_tasks", 0),
                "completed_tasks": tm.get("completed_tasks", 0),
                "active_tasks_at_end": tm.get("active_tasks", 0),
                "pending_tasks_at_end": tm.get("pending_tasks", 0),
                "failed_tasks": tm.get("failed_tasks", 0),
                "avg_completion_time_s": tm.get("avg_completion_time_s", 0.0),
                "throughput_tasks_per_min": round(tm.get("completed_tasks", 0) / max(0.01, elapsed_total / 60.0), 2),
                "gt_physical_collisions": node.gt_collisions,
                "gt_near_misses": node.gt_near_misses,
                "gt_min_inter_robot_dist_m": round(node.gt_min_dist_m, 3) if node.gt_min_dist_m < 900 else None,
                "amcl_localization_rmse_m": loc_rmse,
                "amcl_localization_max_err_m": round(node.loc_max_err, 4) if node.loc_sq_errs else None,
                "deadlock_count": tr.get("deadlock_count", 0),
                "no_progress_count": tr.get("no_progress_count", 0),
                "livelock_count": tr.get("livelock_count", 0),
                "starvation_count": tm.get("starvation_count", 0),
                "charging_events_observed": sorted(node.charging_events_seen),
                "rmf_participants_count": rmf.get("participants_count", 0),
                "rmf_itinerary_updates": rmf.get("itinerary_updates", 0),
                "rmf_negotiations_triggered": rmf.get("negotiations_triggered", 0),
                "rmf_negotiations_concluded": rmf.get("negotiations_concluded", 0),
                "robot_availability_pct": round((avail_ticks / max(1, total_ticks)) * 100.0, 2),
                "avg_cpu_pct": round(sum(cpu_samples) / max(1, len(cpu_samples)), 1),
                "peak_cpu_pct": round(max(cpu_samples) if cpu_samples else 0.0, 1),
                "avg_ram_mib": round(sum(ram_samples) / max(1, len(ram_samples)), 1),
                "peak_ram_mib": round(max(ram_samples) if ram_samples else 0.0, 1),
                "ram_growth_mib": mem_growth_mib,
                "fleet_adapter_rss_growth_mib": adapter_rss_growth,
                "rmf_schedule_rss_growth_mib": rmf_rss_growth,
                "avg_gazebo_rtf": round(sum(rtf_samples) / len(rtf_samples), 3) if rtf_samples else None,
                "min_gazebo_rtf": min(rtf_samples) if rtf_samples else None,
            },
            "timeline": timeline,
        }
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
        print("=== SOAK SUMMARY ===", flush=True)
        print(json.dumps(report["summary"], indent=2), flush=True)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
