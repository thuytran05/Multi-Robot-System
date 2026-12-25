#!/usr/bin/env python3
"""
Fair, Reproducible Multi-Robot Benchmark Runner (`scripts/run_benchmark.py` — Phase 7.1).

Methodology guarantees fair cross-profile comparisons:
  1. Standardized Warm-up: Waits for all N robots to achieve TF localization AND Open-RMF
     schedule registration (`participants_count >= N`), then runs a fixed `--warmup-s` settle window.
  2. Identical Workload: Deterministic seeded stream (`--seed`, `--tasks`, `--arrival-interval-s`)
     generated dynamically from the active warehouse's inbound & sorting stations.
  3. Delta-Window Metrics: Measures distance, waiting time, RMF itineraries/negotiations, and
     task counts strictly within `[t_measure_start, t_measure_end]`.
  4. Honest Task Accounting: Explicitly separates `tasks_completed`, `tasks_in_progress_at_cutoff`,
     `tasks_pending_at_cutoff`, `tasks_failed`, and `tasks_cancelled` (never conflating cutoff-incomplete
     tasks with task failures!).
  5. Independent Ground-Truth Auditing (Evaluation-Only, Rule 9): Subscribes directly to
     `/<ns>/ground_truth_pose` to verify true physical inter-robot distances, physical collisions
     (`< 0.50 m`), near-misses (`< 0.65 m`), and AMCL+EKF localization RMSE/max error.
  6. Progress, Starvation, No-Progress, Deadlock & Livelock Auditing.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
import random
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


class FairBenchmarkCollector(Node):
    def __init__(self, robot_ids: list[str]) -> None:
        super().__init__("amr_fair_benchmark_collector")
        self.robot_ids = list(robot_ids)
        self.latest_state: dict[str, Any] = {}
        self.clock_samples: list[tuple[float, float]] = []  # (wall_s, sim_s)
        self.gt_poses: dict[str, tuple[float, float]] = {}
        self.gt_min_dist_m: float = 999.0
        self.gt_collision_count: int = 0
        self.gt_near_miss_count: int = 0
        self._gt_colliding_pairs: set[tuple[str, str]] = set()
        self._gt_near_pairs: set[tuple[str, str]] = set()
        self.loc_sq_errors: list[float] = []
        self.loc_max_err_m: float = 0.0

        self.create_subscription(String, "/fleet/state_json", self._on_state, 10)
        self.create_subscription(Clock, "/clock", self._on_clock, 10)
        for rid in self.robot_ids:
            self.create_subscription(
                PoseStamped,
                f"/{rid}/ground_truth_pose",
                lambda msg, r=rid: self._on_gt(r, msg),
                10,
            )
        self.control_client = self.create_client(FleetControl, "/fleet/control")

    def _on_state(self, msg: String) -> None:
        try:
            self.latest_state = json.loads(msg.data)
        except Exception:
            pass

    def _on_clock(self, msg: Clock) -> None:
        sim_s = msg.clock.sec + msg.clock.nanosec * 1e-9
        self.clock_samples.append((time.monotonic(), sim_s))

    def _on_gt(self, rid: str, msg: PoseStamped) -> None:
        self.gt_poses[rid] = (float(msg.pose.position.x), float(msg.pose.position.y))

    def audit_ground_truth(self) -> None:
        """Compute physical collisions, near-misses, and AMCL localization error from ground truth."""
        rids = sorted(self.gt_poses.keys())
        cur_col: set[tuple[str, str]] = set()
        cur_near: set[tuple[str, str]] = set()
        for i in range(len(rids)):
            for j in range(i + 1, len(rids)):
                ra, rb = rids[i], rids[j]
                xa, ya = self.gt_poses[ra]
                xb, yb = self.gt_poses[rb]
                d = math.hypot(xa - xb, ya - yb)
                if d < self.gt_min_dist_m:
                    self.gt_min_dist_m = d
                pair = (ra, rb)
                if d < 0.50:
                    cur_col.add(pair)
                    if pair not in self._gt_colliding_pairs:
                        self.gt_collision_count += 1
                elif d < 0.65:
                    cur_near.add(pair)
                    if pair not in self._gt_near_pairs:
                        self.gt_near_miss_count += 1
        self._gt_colliding_pairs = cur_col
        self._gt_near_pairs = cur_near

        # Localization error (AMCL+EKF telemetry pose vs Gazebo ground truth)
        robs = self.latest_state.get("robots", {})
        for rid, (gx, gy) in self.gt_poses.items():
            rt = robs.get(rid)
            if not rt or not rt.get("localization_ok"):
                continue
            err = math.hypot(float(rt["x"]) - gx, float(rt["y"]) - gy)
            self.loc_sq_errors.append(err * err)
            if err > self.loc_max_err_m:
                self.loc_max_err_m = err

    def call_control(
        self, command: str, target: str = "", payload: dict[str, Any] | None = None
    ) -> tuple[bool, str, dict]:
        if not self.control_client.wait_for_service(timeout_sec=5.0):
            return False, "Service unavailable", {}
        req = FleetControl.Request()
        req.command = command
        req.target_id = target
        req.payload_json = json.dumps(payload or {})
        fut = self.control_client.call_async(req)
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < 5.0:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not fut.done():
            return False, "Timeout", {}
        resp = fut.result()
        parsed = json.loads(resp.result_json) if resp.result_json else {}
        return bool(resp.success), str(resp.message), parsed

    def compute_rtf(self) -> float | None:
        if len(self.clock_samples) < 4:
            return None
        w0, s0 = self.clock_samples[0]
        w1, s1 = self.clock_samples[-1]
        dw = w1 - w0
        if dw <= 0.5:
            return None
        return round((s1 - s0) / dw, 3)


def git_sha() -> str:
    try:
        return subprocess.check_output(
            ["git", "rev-parse", "--short", "HEAD"], cwd="/workspace", text=True
        ).strip()
    except Exception:
        return "unknown"


def load_profile_and_stations(config_dir: Path, profile: str, layout_override: str) -> tuple[list[str], str, list[str], list[str]]:
    fleet_cfg = yaml.safe_load((config_dir / "fleet" / f"{profile}.yaml").read_text(encoding="utf-8"))
    robot_ids = [str(r["id"]) for r in fleet_cfg["robots"]]
    layout_name = layout_override if layout_override != "auto" else str(fleet_cfg.get("warehouse_layout", "warehouse_sorting"))
    stations_path = (
        config_dir / "warehouse" / "stations.yaml"
        if layout_name == "warehouse_sorting"
        else config_dir / "warehouse" / f"{layout_name}_stations.yaml"
    )
    st_cfg = yaml.safe_load(stations_path.read_text(encoding="utf-8"))
    inbounds = sorted(k for k, v in st_cfg["stations"].items() if v["type"] == "inbound")
    sortings = sorted(k for k, v in st_cfg["stations"].items() if v["type"] == "sorting")
    return robot_ids, layout_name, inbounds, sortings


def main() -> None:
    parser = argparse.ArgumentParser(description="Run fair reproducible warehouse AMR benchmark.")
    parser.add_argument("--config-dir", type=Path, default=Path("/workspace/config"))
    parser.add_argument("--profile", default="standard_5")
    parser.add_argument("--layout", default="auto")
    parser.add_argument("--engine", default="gazebo")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--trial", type=int, default=1)
    parser.add_argument("--tasks", type=int, default=10, help="Fixed task count dispatched during measurement window")
    parser.add_argument("--arrival-interval-s", type=float, default=6.0, help="Inter-arrival spacing between dispatched tasks (0=burst)")
    parser.add_argument("--warmup-s", type=float, default=12.0, help="Fixed warm-up settle period after readiness")
    parser.add_argument("--duration", type=float, default=180.0, help="Fixed measurement window duration (seconds)")
    parser.add_argument("--commit-sha", default="")
    parser.add_argument("--output", type=Path, default=Path("/workspace/benchmarks/latest_benchmark.json"))
    args = parser.parse_args()

    robot_ids, layout_name, inbounds, sortings = load_profile_and_stations(args.config_dir, args.profile, args.layout)

    rclpy.init()
    node = FairBenchmarkCollector(robot_ids)
    try:
        # 1. Wait for full readiness: all N robots localized + RMF registered
        t_wait = time.monotonic()
        ready = False
        while time.monotonic() - t_wait < 60.0:
            rclpy.spin_once(node, timeout_sec=0.2)
            st = node.latest_state
            robs = st.get("robots", {})
            rmf_p = int(st.get("rmf_metrics", {}).get("participants_count", 0))
            if (
                len(robs) >= len(robot_ids)
                and all(r.get("localization_ok") for r in robs.values())
                and rmf_p >= len(robot_ids)
            ):
                ready = True
                break
        if not ready:
            st = node.latest_state
            raise RuntimeError(
                f"System not ready within 60s: robots={len(st.get('robots', {}))}/{len(robot_ids)}, "
                f"rmf_participants={st.get('rmf_metrics', {}).get('participants_count', 0)}"
            )

        # 2. Fixed Warm-up Period
        t_warm = time.monotonic()
        while time.monotonic() - t_warm < args.warmup_s:
            rclpy.spin_once(node, timeout_sec=0.2)

        # Capture baseline deltas right at measurement start
        base = node.latest_state
        base_dist = sum(float(r.get("distance_traveled_m", 0.0)) for r in base.get("robots", {}).values())
        base_wait = sum(float(r.get("waiting_time_s", 0.0)) for r in base.get("robots", {}).values())
        base_rmf = dict(base.get("rmf_metrics", {}))
        base_tr = dict(base.get("traffic", {}))
        base_starv = int(base.get("task_metrics", {}).get("starvation_count", 0))
        node.clock_samples.clear()
        node.gt_min_dist_m = 999.0
        node.gt_collision_count = 0
        node.gt_near_miss_count = 0
        node.loc_sq_errors.clear()
        node.loc_max_err_m = 0.0

        # 3. Deterministic Seeded Workload Schedule
        rng = random.Random(args.seed)
        schedule: list[tuple[float, str, str, int, str]] = []
        for i in range(args.tasks):
            p = rng.choice(inbounds)
            d = rng.choice(sortings)
            prio = rng.choices([1, 2, 3, 4], weights=[0.15, 0.55, 0.22, 0.08], k=1)[0]
            rel_t = i * args.arrival_interval_s
            schedule.append((rel_t, p, d, prio, f"BM-{args.seed}-T{args.trial}-{i+1:03d}"))

        dispatched_tids: list[str] = []
        next_idx = 0
        cpu_samples: list[float] = []
        ram_samples: list[float] = []
        psutil.cpu_percent(interval=None)

        t_start = time.monotonic()
        makespan_s = args.duration
        all_done_early = False

        while time.monotonic() - t_start < args.duration:
            elapsed = time.monotonic() - t_start
            while next_idx < len(schedule) and elapsed >= schedule[next_idx][0]:
                _, p, d, prio, pid = schedule[next_idx]
                ok, _msg, res = node.call_control(
                    "create_task",
                    "",
                    {"pickup_station": p, "dropoff_station": d, "priority": prio, "parcel_id": pid},
                )
                if ok and res.get("task_id"):
                    dispatched_tids.append(res["task_id"])
                next_idx += 1

            rclpy.spin_once(node, timeout_sec=0.25)
            node.audit_ground_truth()
            cpu_samples.append(psutil.cpu_percent(interval=None))
            ram_samples.append(psutil.virtual_memory().used / (1024**2))

            if next_idx >= len(schedule) and dispatched_tids:
                tasks_by_id = {t["task_id"]: t for t in node.latest_state.get("tasks", [])}
                batch_states = [tasks_by_id.get(tid, {}).get("status", "UNKNOWN") for tid in dispatched_tids]
                if all(s in ("COMPLETED", "FAILED", "CANCELLED") for s in batch_states):
                    makespan_s = round(time.monotonic() - t_start, 2)
                    all_done_early = True
                    break

        # 4. Compute Fair, Delta-Windowed & Ground-Truth-Verified Metrics
        st = node.latest_state
        robots = list(st.get("robots", {}).values())
        tasks_by_id = {t["task_id"]: t for t in st.get("tasks", [])}
        batch = [tasks_by_id[tid] for tid in dispatched_tids if tid in tasks_by_id]

        completed = [t for t in batch if t["status"] == "COMPLETED"]
        in_progress = [t for t in batch if t["status"] in ("DISPATCHED", "ASSIGNED", "PICKING_UP", "IN_TRANSIT", "DROPPING_OFF", "PAUSED")]
        pending = [t for t in batch if t["status"] == "PENDING"]
        failed = [t for t in batch if t["status"] == "FAILED"]
        cancelled = [t for t in batch if t["status"] == "CANCELLED"]

        comp_durations = [
            (t["completed_time"] - t["started_time"])
            for t in completed
            if t.get("completed_time", 0) > t.get("started_time", 0) > 0
        ]
        avg_comp_s = round(sum(comp_durations) / len(comp_durations), 2) if comp_durations else 0.0

        end_dist = sum(float(r.get("distance_traveled_m", 0.0)) for r in robots)
        end_wait = sum(float(r.get("waiting_time_s", 0.0)) for r in robots)
        end_rmf = st.get("rmf_metrics", {})
        end_tr = st.get("traffic", {})
        end_starv = int(st.get("task_metrics", {}).get("starvation_count", 0))

        elapsed_min = max(0.01, makespan_s / 60.0)
        loc_rmse = round(math.sqrt(sum(node.loc_sq_errors) / len(node.loc_sq_errors)), 4) if node.loc_sq_errors else None

        result = {
            "methodology_version": "7.1-fair",
            "timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
            "commit_sha": args.commit_sha or git_sha(),
            "profile": args.profile,
            "warehouse_layout": layout_name,
            "sim_engine": args.engine,
            "seed": args.seed,
            "trial": args.trial,
            "warmup_s": args.warmup_s,
            "measurement_window_s": args.duration,
            "arrival_interval_s": args.arrival_interval_s,
            "robot_count": len(robots),
            # Fair task accounting (cutoff-incomplete explicitly separated from failures!)
            "tasks_dispatched": len(dispatched_tids),
            "tasks_completed": len(completed),
            "tasks_in_progress_at_cutoff": len(in_progress),
            "tasks_pending_at_cutoff": len(pending),
            "tasks_failed": len(failed),
            "tasks_cancelled": len(cancelled),
            "all_tasks_finished_before_cutoff": all_done_early,
            "completion_ratio_pct": round((len(completed) / max(1, len(dispatched_tids))) * 100.0, 1),
            "terminal_success_rate_pct": round(
                (len(completed) / max(1, len(completed) + len(failed))) * 100.0, 1
            ) if (completed or failed) else None,
            "makespan_s": round(makespan_s, 2),
            "throughput_tasks_per_min": round(len(completed) / elapsed_min, 2),
            "avg_completion_time_s": avg_comp_s,
            # Window-delta motion & traffic
            "delta_distance_m": round(max(0.0, end_dist - base_dist), 2),
            "delta_waiting_time_s": round(max(0.0, end_wait - base_wait), 2),
            "telemetry_collision_count": int(end_tr.get("collision_count", 0)) - int(base_tr.get("collision_count", 0)),
            "telemetry_near_miss_count": int(end_tr.get("near_miss_count", 0)) - int(base_tr.get("near_miss_count", 0)),
            "deadlock_cycle_count": int(end_tr.get("deadlock_count", 0)) - int(base_tr.get("deadlock_count", 0)),
            "no_progress_count": int(end_tr.get("no_progress_count", 0)) - int(base_tr.get("no_progress_count", 0)),
            "livelock_count": int(end_tr.get("livelock_count", 0)) - int(base_tr.get("livelock_count", 0)),
            "starvation_count": max(0, end_starv - base_starv),
            # Independent Ground-Truth physical verification (Rule 9: eval only!)
            "gt_physical_collisions": node.gt_collision_count,
            "gt_near_misses": node.gt_near_miss_count,
            "gt_min_inter_robot_dist_m": round(node.gt_min_dist_m, 3) if node.gt_min_dist_m < 900 else None,
            "amcl_localization_rmse_m": loc_rmse,
            "amcl_localization_max_err_m": round(node.loc_max_err_m, 4) if node.loc_sq_errors else None,
            # Real Open-RMF metrics
            "rmf_participants_count": int(end_rmf.get("participants_count", 0)),
            "rmf_delta_itineraries": max(0, int(end_rmf.get("itinerary_updates", 0)) - int(base_rmf.get("itinerary_updates", 0))),
            "rmf_delta_negotiations_triggered": max(0, int(end_rmf.get("negotiations_triggered", 0)) - int(base_rmf.get("negotiations_triggered", 0))),
            "rmf_delta_negotiations_concluded": max(0, int(end_rmf.get("negotiations_concluded", 0)) - int(base_rmf.get("negotiations_concluded", 0))),
            "rmf_delta_tasks_dispatched": max(0, int(end_rmf.get("tasks_dispatched", 0)) - int(base_rmf.get("tasks_dispatched", 0))),
            # System resources
            "avg_cpu_pct": round(sum(cpu_samples) / max(1, len(cpu_samples)), 1),
            "peak_cpu_pct": round(max(cpu_samples) if cpu_samples else 0.0, 1),
            "avg_ram_mib": round(sum(ram_samples) / max(1, len(ram_samples)), 1),
            "peak_ram_mib": round(max(ram_samples) if ram_samples else 0.0, 1),
            "gazebo_rtf": node.compute_rtf() if args.engine == "gazebo" else None,
        }

        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
        print(json.dumps(result, indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
