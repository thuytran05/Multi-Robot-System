#!/usr/bin/env python3
"""
Phase 7.3 — Per-Node CPU Profiling & Fair 1/5-Robot Benchmark on `warehouse_large` (36m x 24m).

Measures:
  1. Per-process / per-ROS-node CPU% and RSS MB breakdown for 5-robot Gazebo on `warehouse_large`:
     - Gazebo server, Nav2 controller/planner/bt_navigator/behavior/smoother, AMCL, EKF,
       ros_gz_bridge, robot_state_publisher, robot_agent, fleet_adapter, Open-RMF nodes, backend.
  2. Fair comparative benchmarks on `warehouse_large` (36m x 24m), seed=42, 12s warm-up, 90s measure:
     - `dev_1` (1 robot, NVIDIA GPU headless)
     - `standard_5` (5 robots, NVIDIA GPU headless)
     - `standard_5` (5 robots, CPU headless fallback)
  3. Real LaserScan Hz measured on `/robot_01/scan` via rclpy probe.
"""

from __future__ import annotations

from collections import defaultdict
import json
from pathlib import Path
import subprocess
import sys
import time
import urllib.request

import psutil


ROOT = Path(__file__).resolve().parent.parent
API = "http://127.0.0.1:18080"


def sh(cmd: list[str], timeout: float = 120.0, check: bool = True) -> subprocess.CompletedProcess:
    return subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, timeout=timeout, check=check)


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


def profile_ros_nodes(samples: int = 6, interval_s: float = 2.0) -> dict:
    """Measure per-node CPU% (sum of core-% across instances) and RSS MB inside warehouse_amr_ros + backend."""
    categories = [
        ("gz_sim_server", ["gz sim", "ruby /usr/bin/gz"]),
        ("nav2_controller_server", ["controller_server"]),
        ("nav2_planner_server", ["planner_server"]),
        ("nav2_bt_navigator", ["bt_navigator"]),
        ("nav2_behavior_server", ["behavior_server"]),
        ("nav2_velocity_smoother", ["velocity_smoother"]),
        ("nav2_smoother_server", ["smoother_server"]),
        ("nav2_lifecycle_and_map", ["lifecycle_manager", "map_server"]),
        ("amcl", ["/amcl", "amcl --ros-args"]),
        ("ekf_localization", ["ekf_node"]),
        ("ros_gz_bridge", ["parameter_bridge"]),
        ("robot_state_publisher", ["robot_state_publisher"]),
        ("robot_agent", ["robot_agent_node"]),
        ("fleet_adapter_easy_rmf", ["fleet_adapter_node"]),
        ("open_rmf_core", ["rmf_traffic_schedule", "rmf_traffic_blockade", "mutex_group_supervisor", "rmf_task_dispatcher"]),
        ("wms_task_node", ["wms_task_node"]),
        ("backend_uvicorn", ["uvicorn"]),
    ]

    def classify(cmdline: str) -> str:
        low = cmdline.lower()
        for cat, pats in categories:
            if any(p in low for p in pats):
                return cat
        return "other"

    cpu_acc: dict[str, list[float]] = defaultdict(list)
    rss_acc: dict[str, list[float]] = defaultdict(list)
    cnt_map: dict[str, int] = {}

    for _ in range(samples):
        # Use ps inside warehouse_amr_ros and warehouse_amr_backend for exact container-isolated measurements
        per_cat_cpu: dict[str, float] = defaultdict(float)
        per_cat_rss: dict[str, float] = defaultdict(float)
        per_cat_cnt: dict[str, int] = defaultdict(int)

        for cname in ("warehouse_amr_ros", "warehouse_amr_backend"):
            res = subprocess.run(
                ["docker", "exec", cname, "ps", "-eo", "pcpu,rss,args", "--no-headers"],
                capture_output=True,
                text=True,
                timeout=10,
            )
            for line in res.stdout.splitlines():
                parts = line.strip().split(None, 2)
                if len(parts) < 3:
                    continue
                try:
                    pcpu = float(parts[0])
                    rss_mb = float(parts[1]) / 1024.0
                except ValueError:
                    continue
                cmd = parts[2]
                if cmd.startswith("ps -eo") or cmd == "sleep infinity":
                    continue
                cat = classify(cmd)
                if cat == "other":
                    continue
                per_cat_cpu[cat] += pcpu
                per_cat_rss[cat] += rss_mb
                per_cat_cnt[cat] += 1

        for cat in per_cat_cnt:
            cpu_acc[cat].append(per_cat_cpu[cat])
            rss_acc[cat].append(per_cat_rss[cat])
            cnt_map[cat] = per_cat_cnt[cat]
        time.sleep(interval_s)

    summary = {}
    total_core_pct = 0.0
    total_rss_mb = 0.0
    for cat in sorted(cpu_acc.keys(), key=lambda c: sum(cpu_acc[c]) / max(1, len(cpu_acc[c])), reverse=True):
        avg_cpu = round(sum(cpu_acc[cat]) / max(1, len(cpu_acc[cat])), 1)
        avg_rss = round(sum(rss_acc[cat]) / max(1, len(rss_acc[cat])), 1)
        total_core_pct += avg_cpu
        total_rss_mb += avg_rss
        summary[cat] = {
            "processes": cnt_map.get(cat, 0),
            "cpu_core_pct_avg": avg_cpu,
            "host_16t_pct_equiv": round(avg_cpu / 16.0, 2),
            "rss_mb_avg": avg_rss,
        }
    return {
        "total_cpu_core_pct": round(total_core_pct, 1),
        "total_host_16t_pct_equiv": round(total_core_pct / 16.0, 1),
        "total_rss_mb": round(total_rss_mb, 1),
        "by_component": summary,
    }


def measure_scan_hz(robot_id: str = "robot_01", duration_s: float = 6.0) -> float | None:
    cmd = (
        "source /opt/ros/jazzy/setup.bash && "
        f"timeout {int(duration_s + 2)} ros2 topic hz /{robot_id}/scan --window 30 2>&1"
    )
    res = subprocess.run(
        ["docker", "exec", "warehouse_amr_ros", "bash", "-c", cmd],
        capture_output=True,
        text=True,
        timeout=duration_s + 10,
    )
    hz_vals = []
    for line in res.stdout.splitlines():
        if "average rate:" in line:
            try:
                hz_vals.append(float(line.split("average rate:")[1].strip()))
            except ValueError:
                pass
    return round(hz_vals[-1], 2) if hz_vals else None


def switch_mode(mode: str) -> None:
    subprocess.run(
        ["docker", "compose", "--env-file", ".env", "-f", "docker/compose.yaml", "exec", "-T", "amr_ros", "python3", "/workspace/scripts/stop_sim.py"],
        cwd=ROOT,
        capture_output=True,
        timeout=30,
    )
    if mode == "gpu_headless":
        compose = ["docker", "compose", "--env-file", ".env", "-f", "docker/compose.yaml", "-f", "docker/compose.gpu.yaml"]
    else:
        compose = ["docker", "compose", "--env-file", ".env", "-f", "docker/compose.yaml"]
    sh(compose + ["up", "-d", "--force-recreate", "amr_ros"], timeout=60)
    time.sleep(2.5)


def run_benchmark(mode: str, profile: str, expected_robots: int, num_tasks: int, measure_s: float, do_profile: bool) -> dict:
    print(f"\n[P7.3-BENCH] === {mode} | profile={profile} ({expected_robots} robots) | layout=warehouse_large ===", flush=True)
    switch_mode(mode)
    t_boot0 = time.monotonic()

    sh(
        [
            "docker", "compose", "--env-file", ".env", "-f", "docker/compose.yaml",
            "exec", "-d", "amr_ros", "bash", "-c",
            f"mkdir -p /workspace/benchmarks/logs && source /opt/ros/jazzy/setup.bash && "
            f"source /workspace/ros2_ws/install/setup.bash && "
            f"ros2 launch amr_bringup warehouse_system.launch.py "
            f"fleet_profile:={profile} warehouse_layout:=warehouse_large sim_engine:=gazebo "
            f"headless:=true task_seed:=42 > /workspace/benchmarks/logs/sim_launch.log 2>&1",
        ],
        timeout=30,
    )

    time.sleep(8.0)
    ready = False
    while time.monotonic() - t_boot0 < 100.0:
        try:
            snap = api_get("/api/fleet")
            robots = snap.get("robots", {})
            loc_ok = sum(1 for r in robots.values() if r.get("localization_ok"))
            parts = len(snap.get("rmf_metrics", {}).get("participants", []))
            if (
                snap.get("simulation_live")
                and snap.get("warehouse_layout") == "warehouse_large"
                and snap.get("profile_name") == profile
                and len(robots) == expected_robots
                and loc_ok == expected_robots
                and parts == expected_robots
                and snap.get("task_metrics", {}).get("total_tasks", 0) == 0
            ):
                ready = True
                break
        except Exception:
            pass
        time.sleep(2.0)

    boot_s = round(time.monotonic() - t_boot0, 1)
    if not ready:
        return {"mode": mode, "profile": profile, "status": "FAILED_BOOT", "boot_s": boot_s}

    print(f"[P7.3-BENCH] Ready in {boot_s}s! Warm-up 12s...", flush=True)
    time.sleep(12.0)

    # Dispatch deterministic identical workload on warehouse_large
    orders = [
        ("INBOUND_1", "SORTING_A", 2),
        ("INBOUND_2", "SORTING_C", 2),
        ("INBOUND_3", "SORTING_E", 2),
        ("INBOUND_4", "SORTING_G", 2),
        ("INBOUND_5", "SORTING_B", 3),
        ("INBOUND_6", "SORTING_D", 2),
        ("INBOUND_1", "SORTING_F", 2),
        ("INBOUND_2", "SORTING_H", 2),
    ][:num_tasks]
    for pu, do, pri in orders:
        api_post("/api/tasks", {"pickup_station": pu, "dropoff_station": do, "priority": pri})
        time.sleep(0.15)

    lidar_hz = measure_scan_hz("robot_01", duration_s=6.0)
    node_profile = profile_ros_nodes(samples=6, interval_s=2.0) if do_profile else None

    start_snap = api_get("/api/fleet")
    t0_wall = time.monotonic()
    t0_sim = float(start_snap.get("sim_time_s", 0.0))

    cpu_s, ram_s, gpu_s, vram_s, q_s = [], [], [], [], []
    psutil.cpu_percent(interval=None)
    while time.monotonic() - t0_wall < measure_s:
        time.sleep(2.0)
        cpu_s.append(psutil.cpu_percent(interval=None))
        ram_s.append(psutil.virtual_memory().used / (1024**3))
        gv, vv = sample_gpu()
        gpu_s.append(gv)
        vram_s.append(vv)
        try:
            q_s.append(api_get("/api/fleet").get("task_metrics", {}).get("pending_tasks", 0))
        except Exception:
            pass

    end_snap = api_get("/api/fleet")
    d_wall = time.monotonic() - t0_wall
    d_sim = float(end_snap.get("sim_time_s", 0.0)) - t0_sim
    tm = end_snap.get("task_metrics", {})
    tr = end_snap.get("traffic", {})
    rmf = end_snap.get("rmf_metrics", {})

    subprocess.run(
        ["docker", "compose", "--env-file", ".env", "-f", "docker/compose.yaml", "exec", "-T", "amr_ros", "python3", "/workspace/scripts/stop_sim.py"],
        cwd=ROOT,
        capture_output=True,
        timeout=30,
    )

    out = {
        "mode": mode,
        "profile": profile,
        "layout": "warehouse_large",
        "expected_robots": expected_robots,
        "status": "OK",
        "seed": 42,
        "boot_s": boot_s,
        "warmup_s": 12.0,
        "measure_wall_s": round(d_wall, 1),
        "measure_sim_s": round(d_sim, 1),
        "rtf": round(d_sim / max(0.1, d_wall), 3),
        "cpu_avg_pct": round(sum(cpu_s) / max(1, len(cpu_s)), 1),
        "cpu_peak_pct": round(max(cpu_s) if cpu_s else 0.0, 1),
        "ram_avg_gb": round(sum(ram_s) / max(1, len(ram_s)), 2),
        "ram_peak_gb": round(max(ram_s) if ram_s else 0.0, 2),
        "gpu_util_avg_pct": round(sum(gpu_s) / max(1, len(gpu_s)), 1),
        "gpu_util_peak_pct": round(max(gpu_s) if gpu_s else 0.0, 1),
        "vram_avg_mib": round(sum(vram_s) / max(1, len(vram_s)), 1),
        "vram_peak_mib": round(max(vram_s) if vram_s else 0.0, 1),
        "lidar_hz_measured": lidar_hz,
        "tasks_submitted": num_tasks,
        "tasks_completed": tm.get("completed_tasks", 0),
        "tasks_active": tm.get("active_tasks", 0),
        "tasks_pending": tm.get("pending_tasks", 0),
        "tasks_failed": tm.get("failed_tasks", 0),
        "avg_completion_time_s": tm.get("avg_completion_time_s", 0.0),
        "queue_depth_max": max(q_s) if q_s else 0,
        "collisions": tr.get("collision_count", 0),
        "obb_collisions": tr.get("obb_collision_count", 0),
        "near_misses": tr.get("near_miss_count", 0),
        "deadlocks": tr.get("deadlock_count", 0),
        "livelocks": tr.get("livelock_count", 0),
        "min_inter_robot_dist_m": tr.get("min_inter_robot_dist_m"),
        "rmf_itineraries": rmf.get("itinerary_updates", 0),
        "rmf_negotiations": rmf.get("negotiations_concluded", 0),
        "node_cpu_profile": node_profile,
    }
    print(json.dumps(out, indent=2), flush=True)
    return out


def main() -> int:
    results = [
        run_benchmark("gpu_headless", "dev_1", 1, 3, measure_s=90.0, do_profile=False),
        run_benchmark("gpu_headless", "standard_5", 5, 8, measure_s=120.0, do_profile=True),
        run_benchmark("cpu_headless", "standard_5", 5, 8, measure_s=120.0, do_profile=False),
    ]
    out_path = ROOT / "benchmarks/results/phase73_cpu_profile_and_bench.json"
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps({"warehouse_layout": "warehouse_large", "seed": 42, "results": results}, indent=2), encoding="utf-8")
    print(f"\n[P7.3-BENCH] Saved to {out_path}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
