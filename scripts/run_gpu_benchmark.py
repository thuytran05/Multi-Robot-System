#!/usr/bin/env python3
"""
Fair CPU vs NVIDIA GPU Gazebo Benchmark Suite (Phase 7.2 — GPU Acceleration & CPU Offloading).

Compares identical warehouse scenarios under:
  - `cpu_headless`: docker/compose.yaml (LIBGL_ALWAYS_SOFTWARE=1, Mesa llvmpipe)
  - `gpu_headless`: docker/compose.yaml + docker/compose.gpu.yaml (NVIDIA RTX A3000 EGL)

Across configurable profiles:
  - 1 robot  (`dev_1`, `warehouse_sorting`)
  - 5 robots (`standard_5`, `warehouse_sorting`)
  - 10 robots (`scale_10_large`, `warehouse_large`)
  - 20 robots (`stress_20_large`, `warehouse_large`)

Measures real:
  - Host CPU % (avg/peak), RAM GB (avg/peak)
  - NVIDIA GPU utilization % (avg/peak), VRAM MiB (avg/peak) via `nvidia-smi`
  - Real-Time Factor (RTF = delta_sim_time / delta_wall_time)
  - Measured LaserScan Hz on /robot_01/scan
  - Tasks completed / active / failed & avg completion time
  - Collision count, OBB collision count, near-miss count, min inter-robot distance
  - Active OpenGL/EGL renderer check inside container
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


ROOT = Path(__file__).resolve().parent.parent
API = "http://127.0.0.1:18080"


def sh(cmd: list[str], timeout: float = 120.0, check: bool = True) -> subprocess.CompletedProcess:
    return subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True, timeout=timeout, check=check)


def api_get(path: str) -> dict:
    with urllib.request.urlopen(f"{API}{path}", timeout=5) as r:
        return json.loads(r.read().decode())


def api_post(path: str, body: dict | None = None) -> dict:
    data = json.dumps(body or {}).encode()
    req = urllib.request.Request(
        f"{API}{path}", data=data, headers={"Content-Type": "application/json"}, method="POST"
    )
    with urllib.request.urlopen(req, timeout=8) as r:
        return json.loads(r.read().decode())


def sample_gpu() -> tuple[float, float]:
    """Return (gpu_util_pct, vram_used_mib) via host nvidia-smi."""
    try:
        out = subprocess.check_output(
            ["nvidia-smi", "--query-gpu=utilization.gpu,memory.used", "--format=csv,noheader,nounits"],
            text=True,
            timeout=3,
        ).strip()
        line = out.splitlines()[0]
        parts = [p.strip() for p in line.split(",")]
        return float(parts[0]), float(parts[1])
    except Exception:
        return 0.0, 0.0


def switch_mode(mode: str) -> str:
    """Switch warehouse_amr_ros cleanly between cpu_headless and gpu_headless (NEVER touches other projects)."""
    if mode == "gpu_headless":
        compose_cmd = ["docker", "compose", "--env-file", ".env", "-f", "docker/compose.yaml", "-f", "docker/compose.gpu.yaml"]
    else:
        compose_cmd = ["docker", "compose", "--env-file", ".env", "-f", "docker/compose.yaml"]

    # Stop any running ROS sim first
    subprocess.run(
        ["docker", "compose", "--env-file", ".env", "-f", "docker/compose.yaml", "exec", "-T", "amr_ros", "python3", "/workspace/scripts/stop_sim.py"],
        cwd=ROOT,
        capture_output=True,
        timeout=30,
    )
    sh(compose_cmd + ["up", "-d", "--force-recreate", "amr_ros"], timeout=60)
    time.sleep(2.5)

    # Detect GPU / renderer inside container
    probe = sh(
        compose_cmd + [
            "exec", "-T", "amr_ros", "bash", "-c",
            'echo "LIBGL=$LIBGL_ALWAYS_SOFTWARE"; nvidia-smi --query-gpu=name --format=csv,noheader 2>/dev/null || echo "NO_NVIDIA_IN_CONTAINER"',
        ],
        timeout=15,
        check=False,
    )
    return probe.stdout.strip().replace("\n", " | ")


def measure_scan_hz(robot_id: str = "robot_01", duration_s: float = 6.0) -> float | None:
    """Measure real /<robot_id>/scan message rate inside warehouse_amr_ros."""
    script = (
        "import rclpy, time; from rclpy.node import Node; from rclpy.qos import QoSProfile, ReliabilityPolicy; "
        "from sensor_msgs.msg import LaserScan; "
        "rclpy.init(); n=Node('scan_hz_probe'); cnt=[0]; t0=[0.0]; "
        "def cb(_m): cnt[0]+=1; t0[0]=t0[0] or time.monotonic()\n"
        f"n.create_subscription(LaserScan, '/{robot_id}/scan', cb, QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)); "
        f"end=time.monotonic()+{duration_s}; "
        "while time.monotonic()<end: rclpy.spin_once(n, timeout_sec=0.05)\n"
        "span=max(0.1, time.monotonic()-t0[0]) if t0[0]>0 else 1.0; "
        "print(round((cnt[0]-1)/span, 2) if cnt[0]>1 else 0.0); "
        "n.destroy_node(); rclpy.shutdown()"
    )
    res = sh(
        [
            "docker", "compose", "--env-file", ".env", "-f", "docker/compose.yaml",
            "exec", "-T", "amr_ros", "bash", "-c",
            f"source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && python3 -c \"{script}\"",
        ],
        timeout=duration_s + 15,
        check=False,
    )
    for line in reversed(res.stdout.strip().splitlines()):
        try:
            return float(line.strip())
        except ValueError:
            continue
    return None


def check_gz_ogre_renderer() -> str:
    """Inspect sim_launch.log for OGRE2 / NVIDIA / llvmpipe hints."""
    log_p = ROOT / "benchmarks" / "logs" / "sim_launch.log"
    if not log_p.exists():
        return "unknown"
    txt = log_p.read_text(encoding="utf-8", errors="ignore")
    if "llvmpipe" in txt.lower():
        return "Mesa llvmpipe (CPU software)"
    if "nvidia" in txt.lower() or "rtx" in txt.lower():
        return "NVIDIA GPU (OGRE2 EGL)"
    return "OGRE2 headless (check nvidia-smi VRAM)"


def run_single_trial(
    mode: str,
    profile: str,
    layout: str,
    expected_robots: int,
    warmup_s: float,
    measure_s: float,
    num_tasks: int,
    seed: int,
) -> dict:
    print(f"\n[GPU-BENCH] === Starting {mode} | profile={profile} ({expected_robots} robots) | layout={layout} ===", flush=True)
    env_probe = switch_mode(mode)

    # Launch simulation
    sh(
        [
            "docker", "compose", "--env-file", ".env", "-f", "docker/compose.yaml",
            "exec", "-d", "amr_ros", "bash", "-c",
            f"mkdir -p /workspace/benchmarks/logs && source /opt/ros/jazzy/setup.bash && "
            f"source /workspace/ros2_ws/install/setup.bash && "
            f"ros2 launch amr_bringup warehouse_system.launch.py "
            f"fleet_profile:={profile} warehouse_layout:={layout} sim_engine:=gazebo "
            f"headless:=true task_seed:={seed} > /workspace/benchmarks/logs/sim_launch.log 2>&1",
        ],
        timeout=30,
    )

    # Wait for robots to come online & localize
    ready_timeout = 90.0 if expected_robots <= 5 else (150.0 if expected_robots <= 10 else 220.0)
    t_wait = time.monotonic()
    ready = False
    ready_snap: dict = {}
    time.sleep(8.0)  # allow old backend cache to clear & new adapter to start
    while time.monotonic() - t_wait < ready_timeout:
        try:
            snap = api_get("/api/fleet")
            robots = snap.get("robots", {})
            loc_ok = sum(1 for r in robots.values() if r.get("localization_ok"))
            parts = len(snap.get("rmf_metrics", {}).get("participants", []))
            if (
                snap.get("simulation_live")
                and snap.get("profile_name") == profile
                and len(robots) >= expected_robots
                and loc_ok >= expected_robots
                and parts >= expected_robots
            ):
                ready = True
                ready_snap = snap
                break
        except Exception:
            pass
        time.sleep(2.5)

    if not ready:
        return {
            "mode": mode,
            "profile": profile,
            "expected_robots": expected_robots,
            "status": "FAILED_BOOT",
            "env_probe": env_probe,
        }

    # Warm-up window
    print(f"[GPU-BENCH] Booted {expected_robots} robots in {time.monotonic()-t_wait:.1f}s. Warming up {warmup_s}s...", flush=True)
    time.sleep(warmup_s)

    # Dispatch deterministic fixed batch of tasks
    layout_data = api_get("/api/layout")
    inbounds = [s["id"] for s in layout_data.get("stations", []) if s["type"] == "inbound"]
    sortings = [s["id"] for s in layout_data.get("stations", []) if s["type"] == "sorting"]
    for i in range(num_tasks):
        pu = inbounds[i % len(inbounds)]
        do = sortings[(i * 3 + 1) % len(sortings)]
        try:
            api_post("/api/tasks", {"pickup_station": pu, "dropoff_station": do, "priority": 2})
        except Exception:
            pass
        time.sleep(0.1)

    # Measure LaserScan Hz during active workload
    lidar_hz = measure_scan_hz("robot_01", duration_s=6.0)

    # Measure steady-state window
    start_snap = api_get("/api/fleet")
    t0_wall = time.monotonic()
    t0_sim = float(start_snap.get("sim_time_s", 0.0))

    cpu_samples: list[float] = []
    ram_samples: list[float] = []
    gpu_samples: list[float] = []
    vram_samples: list[float] = []
    psutil.cpu_percent(interval=None)

    while time.monotonic() - t0_wall < measure_s:
        time.sleep(2.0)
        cpu_samples.append(psutil.cpu_percent(interval=None))
        ram_samples.append(psutil.virtual_memory().used / (1024**3))
        g_util, g_vram = sample_gpu()
        gpu_samples.append(g_util)
        vram_samples.append(g_vram)

    end_snap = api_get("/api/fleet")
    d_wall = time.monotonic() - t0_wall
    d_sim = float(end_snap.get("sim_time_s", 0.0)) - t0_sim
    rtf = round(d_sim / max(0.1, d_wall), 3)

    tm = end_snap.get("task_metrics", {})
    tr = end_snap.get("traffic", {})
    rmf = end_snap.get("rmf_metrics", {})

    # Stop sim cleanly
    subprocess.run(
        ["docker", "compose", "--env-file", ".env", "-f", "docker/compose.yaml", "exec", "-T", "amr_ros", "python3", "/workspace/scripts/stop_sim.py"],
        cwd=ROOT,
        capture_output=True,
        timeout=30,
    )

    result = {
        "mode": mode,
        "profile": profile,
        "layout": layout,
        "expected_robots": expected_robots,
        "status": "OK",
        "seed": seed,
        "measure_wall_s": round(d_wall, 1),
        "measure_sim_s": round(d_sim, 1),
        "rtf": rtf,
        "cpu_avg_pct": round(sum(cpu_samples) / max(1, len(cpu_samples)), 1),
        "cpu_peak_pct": round(max(cpu_samples) if cpu_samples else 0.0, 1),
        "ram_avg_gb": round(sum(ram_samples) / max(1, len(ram_samples)), 2),
        "ram_peak_gb": round(max(ram_samples) if ram_samples else 0.0, 2),
        "gpu_util_avg_pct": round(sum(gpu_samples) / max(1, len(gpu_samples)), 1),
        "gpu_util_peak_pct": round(max(gpu_samples) if gpu_samples else 0.0, 1),
        "vram_avg_mib": round(sum(vram_samples) / max(1, len(vram_samples)), 1),
        "vram_peak_mib": round(max(vram_samples) if vram_samples else 0.0, 1),
        "lidar_hz": lidar_hz,
        "tasks_submitted": num_tasks,
        "tasks_completed": tm.get("completed_tasks", 0),
        "tasks_active": tm.get("active_tasks", 0),
        "tasks_pending": tm.get("pending_tasks", 0),
        "tasks_failed": tm.get("failed_tasks", 0),
        "avg_completion_time_s": tm.get("avg_completion_time_s", 0.0),
        "collisions": tr.get("collision_count", 0),
        "obb_collisions": tr.get("obb_collision_count", 0),
        "near_misses": tr.get("near_miss_count", 0),
        "min_inter_robot_dist_m": tr.get("min_inter_robot_dist_m"),
        "rmf_itineraries": rmf.get("itinerary_updates", 0),
        "env_probe": env_probe,
        "gz_renderer_hint": check_gz_ogre_renderer(),
    }
    print(json.dumps(result, indent=2), flush=True)
    return result


def main() -> int:
    parser = argparse.ArgumentParser(description="Fair CPU vs NVIDIA GPU Gazebo Benchmark")
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--measure", type=float, default=60.0)
    parser.add_argument("--include-20", action="store_true")
    parser.add_argument("--out", default="benchmarks/results/gpu_vs_cpu_benchmark.json")
    args = parser.parse_args()

    scenarios = [
        ("dev_1", "warehouse_sorting", 1, 3),
        ("standard_5", "warehouse_sorting", 5, 8),
        ("scale_10_large", "warehouse_large", 10, 12),
    ]
    if args.include_20:
        scenarios.append(("stress_20_large", "warehouse_large", 20, 16))

    results: list[dict] = []
    for mode in ("cpu_headless", "gpu_headless"):
        for profile, layout, n_rob, n_tasks in scenarios:
            res = run_single_trial(
                mode=mode,
                profile=profile,
                layout=layout,
                expected_robots=n_rob,
                warmup_s=8.0,
                measure_s=args.measure,
                num_tasks=n_tasks,
                seed=args.seed,
            )
            results.append(res)

    out_path = ROOT / args.out
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps({"seed": args.seed, "results": results}, indent=2), encoding="utf-8")
    print(f"\n[GPU-BENCH] Saved benchmark results to {out_path}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
