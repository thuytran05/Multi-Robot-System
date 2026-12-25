#!/usr/bin/env python3
"""
Reproducible Multi-Robot Benchmark Runner (`scripts/run_benchmark.py`).

Captures real measured telemetry from the running ROS 2 + Open-RMF system:
  - Seed, profile, simulation engine (`gazebo` vs `lightweight`), commit SHA, software versions
  - CPU %, RAM MiB, Gazebo Real-Time Factor (measured from /clock vs wall time)
  - Task success rate, makespan, throughput, average completion time
  - Total travel distance, waiting time, collision count, deadlock count
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import subprocess
import time
from typing import Any

from amr_interfaces.srv import FleetControl
import psutil
import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String


class BenchmarkCollector(Node):
    def __init__(self) -> None:
        super().__init__("amr_benchmark_collector")
        self.latest_state: dict[str, Any] = {}
        self.clock_samples: list[tuple[float, float]] = []  # (wall_s, sim_s)
        self.create_subscription(String, "/fleet/state_json", self._on_state, 10)
        self.create_subscription(Clock, "/clock", self._on_clock, 10)
        self.control_client = self.create_client(FleetControl, "/fleet/control")

    def _on_state(self, msg: String) -> None:
        try:
            self.latest_state = json.loads(msg.data)
        except Exception:
            pass

    def _on_clock(self, msg: Clock) -> None:
        sim_s = msg.clock.sec + msg.clock.nanosec * 1e-9
        self.clock_samples.append((time.monotonic(), sim_s))

    def call_control(self, command: str, target: str = "", payload: dict[str, Any] | None = None) -> tuple[bool, str]:
        if not self.control_client.wait_for_service(timeout_sec=5.0):
            return False, "Service unavailable"
        req = FleetControl.Request()
        req.command = command
        req.target_id = target
        req.payload_json = json.dumps(payload or {})
        fut = self.control_client.call_async(req)
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < 5.0:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not fut.done():
            return False, "Timeout"
        resp = fut.result()
        return bool(resp.success), str(resp.message)

    def compute_rtf(self) -> float | None:
        if len(self.clock_samples) < 4:
            return None
        w0, s0 = self.clock_samples[0]
        w1, s1 = self.clock_samples[-1]
        dw = w1 - w0
        if dw <= 0.1:
            return None
        return round((s1 - s0) / dw, 3)


def git_sha() -> str:
    try:
        return subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], cwd="/workspace", text=True).strip()
    except Exception:
        return "unknown"


def main() -> None:
    parser = argparse.ArgumentParser(description="Run reproducible warehouse AMR benchmark.")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--tasks", type=int, default=6)
    parser.add_argument("--duration", type=float, default=65.0)
    parser.add_argument("--engine", default="gazebo")
    parser.add_argument("--profile", default="standard_5")
    parser.add_argument("--commit-sha", default="")
    parser.add_argument("--output", type=Path, default=Path("/workspace/benchmarks/latest_benchmark.json"))
    args = parser.parse_args()

    rclpy.init()
    node = BenchmarkCollector()
    try:
        # Wait for live fleet state
        t_wait = time.monotonic()
        while not node.latest_state and time.monotonic() - t_wait < 20.0:
            rclpy.spin_once(node, timeout_sec=0.2)
        if not node.latest_state:
            raise RuntimeError("No /fleet/state_json received; ensure simulation is running.")

        baseline_completed = int(node.latest_state.get("task_metrics", {}).get("completed_tasks", 0))
        node.clock_samples.clear()

        # Dispatch deterministic batch of sorting tasks
        pairs = [
            ("INBOUND_1", "SORTING_A"),
            ("INBOUND_2", "SORTING_B"),
            ("INBOUND_3", "SORTING_C"),
            ("INBOUND_1", "SORTING_D"),
            ("INBOUND_2", "SORTING_A"),
            ("INBOUND_3", "SORTING_B"),
            ("INBOUND_1", "SORTING_C"),
            ("INBOUND_2", "SORTING_D"),
        ]
        created_ids: list[str] = []
        t_start = time.monotonic()
        for i in range(args.tasks):
            p, d = pairs[(i + args.seed) % len(pairs)]
            ok, msg = node.call_control(
                "create_task",
                "",
                {"pickup_station": p, "dropoff_station": d, "priority": (i % 3) + 1, "parcel_id": f"BM-{args.seed}-{i+1:03d}"},
            )
            if ok:
                created_ids.append(msg)

        cpu_samples: list[float] = []
        ram_samples: list[float] = []
        psutil.cpu_percent(interval=None)

        makespan_s = args.duration
        while time.monotonic() - t_start < args.duration:
            rclpy.spin_once(node, timeout_sec=0.25)
            cpu_samples.append(psutil.cpu_percent(interval=None))
            ram_samples.append(psutil.virtual_memory().used / (1024**2))
            done_now = int(node.latest_state.get("task_metrics", {}).get("completed_tasks", 0)) - baseline_completed
            if done_now >= args.tasks:
                makespan_s = round(time.monotonic() - t_start, 2)
                break

        st = node.latest_state
        robots = list(st.get("robots", {}).values())
        completed_batch = int(st.get("task_metrics", {}).get("completed_tasks", 0)) - baseline_completed
        elapsed_min = max(0.01, makespan_s / 60.0)

        result = {
            "timestamp": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
            "commit_sha": args.commit_sha or git_sha(),
            "profile": args.profile,
            "sim_engine": args.engine,
            "seed": args.seed,
            "robot_count": len(robots),
            "tasks_dispatched": args.tasks,
            "tasks_completed": completed_batch,
            "task_success_rate_pct": round((completed_batch / max(1, args.tasks)) * 100.0, 1),
            "makespan_s": round(makespan_s, 2),
            "throughput_tasks_per_min": round(completed_batch / elapsed_min, 2),
            "avg_completion_time_s": st.get("task_metrics", {}).get("avg_completion_time_s", 0.0),
            "total_distance_m": round(sum(float(r.get("distance_traveled_m", 0.0)) for r in robots), 2),
            "total_waiting_time_s": round(sum(float(r.get("waiting_time_s", 0.0)) for r in robots), 2),
            "collision_count": st.get("traffic", {}).get("collision_count", 0),
            "deadlock_count": st.get("traffic", {}).get("deadlock_count", 0),
            "avg_cpu_pct": round(sum(cpu_samples) / max(1, len(cpu_samples)), 1),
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
