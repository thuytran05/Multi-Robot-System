#!/usr/bin/env python3
"""
Phase 7.5 Controlled Before/After Runtime CPU & Telemetry Benchmark.

Measures 5 robots (`standard_5`) on `warehouse_large` (36m x 24m), NVIDIA GPU Headless EGL,
Native Open-RMF, seed=42 under strictly identical conditions:
  - Phase A (IDLE): 30s steady-state idle measurement (all 5 robots parked, 0 active tasks).
  - Phase B (ACTIVE): 90s active multi-robot delivery measurement (6 seeded tasks across all 5 robots).
Records:
  - Host CPU (avg, p50, p95, peak) & Host RAM (avg, peak)
  - Docker Project CPU & RAM (sum of warehouse_amr_ros + warehouse_amr_backend cgroups)
  - NVIDIA GPU Util & VRAM
  - Gazebo RTF
  - Per-component ROS/Backend CPU% & RSS MB breakdown (17 groups)
  - WebSocket / REST snapshot payload byte size
  - Fleet Adapter & Backend process CPU% directly
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import re
import subprocess
import sys
import time
from typing import Any
import urllib.request

import psutil

ROOT = Path(__file__).resolve().parents[1]
API_BASE = "http://127.0.0.1:18080"


def api_get(path: str, timeout: float = 5.0) -> tuple[dict[str, Any], int]:
    with urllib.request.urlopen(f"{API_BASE}{path}", timeout=timeout) as r:
        raw = r.read()
        return json.loads(raw.decode("utf-8")), len(raw)


def api_post(path: str, body: dict[str, Any] | None = None, timeout: float = 8.0) -> dict[str, Any]:
    data = json.dumps(body or {}).encode("utf-8")
    req = urllib.request.Request(
        f"{API_BASE}{path}",
        data=data,
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def read_container_cgroup(container: str) -> tuple[int, int]:
    """Returns (cpu_usage_usec, memory_bytes) from container cgroup v2."""
    res = subprocess.run(
        [
            "docker", "exec", container, "bash", "-c",
            "awk '/^usage_usec/{print $2}' /sys/fs/cgroup/cpu.stat && cat /sys/fs/cgroup/memory.current",
        ],
        capture_output=True,
        text=True,
        timeout=4,
    )
    lines = [ln.strip() for ln in res.stdout.splitlines() if ln.strip()]
    if len(lines) >= 2:
        return int(lines[0]), int(lines[1])
    return 0, 0


def query_gpu() -> tuple[float, float]:
    try:
        out = subprocess.check_output(
            ["nvidia-smi", "--query-gpu=utilization.gpu,memory.used", "--format=csv,noheader,nounits"],
            text=True,
            timeout=3,
        ).strip()
        parts = [p.strip() for p in out.splitlines()[0].split(",")]
        return float(parts[0]), float(parts[1])
    except Exception:
        return 0.0, 0.0


def classify_proc(cmd: str) -> str:
    if "fleet_adapter_node" in cmd:
        return "fleet_adapter_easy_rmf"
    if "robot_agent_node" in cmd:
        return "robot_agent"
    if "wms_task_node" in cmd:
        return "wms_task_node"
    if "rmf_" in cmd:
        return "open_rmf_core"
    if "gz sim" in cmd or "ruby /usr/bin/gz" in cmd:
        return "gz_sim_server"
    if "parameter_bridge" in cmd or "ros_gz" in cmd:
        return "ros_gz_bridge"
    if "controller_server" in cmd:
        return "nav2_controller_server"
    if "planner_server" in cmd:
        return "nav2_planner_server"
    if "bt_navigator" in cmd:
        return "nav2_bt_navigator"
    if "behavior_server" in cmd:
        return "nav2_behavior_server"
    if "smoother_server" in cmd:
        return "nav2_smoother_server"
    if "velocity_smoother" in cmd:
        return "nav2_velocity_smoother"
    if "lifecycle_manager" in cmd or "map_server" in cmd:
        return "nav2_lifecycle_and_map"
    if "/amcl" in cmd or " amcl " in cmd or cmd.endswith("/amcl"):
        return "amcl"
    if "ekf_node" in cmd:
        return "ekf_localization"
    if "robot_state_publisher" in cmd:
        return "robot_state_publisher"
    if "uvicorn" in cmd:
        return "backend_uvicorn"
    return "other"


def sample_per_node_cpu() -> dict[str, dict[str, float]]:
    totals: dict[str, dict[str, float]] = {}
    for container in ("warehouse_amr_ros", "warehouse_amr_backend"):
        res = subprocess.run(
            ["docker", "exec", container, "ps", "-eo", "pcpu,rss,args", "--no-headers"],
            capture_output=True,
            text=True,
            timeout=5,
        )
        for line in res.stdout.splitlines():
            m = re.match(r"\s*([0-9.]+)\s+([0-9]+)\s+(.*)$", line)
            if not m:
                continue
            pcpu = float(m.group(1))
            rss_mb = float(m.group(2)) / 1024.0
            cmd = m.group(3)
            grp = classify_proc(cmd)
            if grp == "other":
                continue
            ent = totals.setdefault(grp, {"procs": 0, "cpu_core_pct": 0.0, "rss_mb": 0.0})
            ent["procs"] += 1
            ent["cpu_core_pct"] += pcpu
            ent["rss_mb"] += rss_mb
    return totals


def measure_window(duration_s: float, label: str, n_cpus: int) -> dict[str, Any]:
    psutil.cpu_percent(interval=None)
    snap0, sz0 = api_get("/api/fleet")
    sim0 = float(snap0.get("sim_time_s", 0.0))
    wall0 = time.monotonic()

    ros_u0, ros_m0 = read_container_cgroup("warehouse_amr_ros")
    be_u0, be_m0 = read_container_cgroup("warehouse_amr_backend")
    prev_t = wall0
    prev_ros_u, prev_be_u = ros_u0, be_u0

    host_cpus: list[float] = []
    proj_cpus: list[float] = []
    host_rams: list[float] = []
    proj_rams: list[float] = []
    gpu_utils: list[float] = []
    vrams: list[float] = []
    snap_sizes: list[int] = [sz0]
    node_samples: list[dict[str, dict[str, float]]] = []

    step = 0
    while time.monotonic() - wall0 < duration_s:
        time.sleep(2.0)
        now = time.monotonic()
        dt = max(0.1, now - prev_t)
        h_cpu = psutil.cpu_percent(interval=None)
        h_ram = psutil.virtual_memory().used / (1024 ** 3)
        ros_u, ros_m = read_container_cgroup("warehouse_amr_ros")
        be_u, be_m = read_container_cgroup("warehouse_amr_backend")
        d_usec = max(0, (ros_u - prev_ros_u) + (be_u - prev_be_u))
        p_cpu = min(100.0, (d_usec / (dt * 1e6 * n_cpus)) * 100.0)
        p_ram = (ros_m + be_m) / (1024 ** 3)
        gu, vr = query_gpu()

        host_cpus.append(h_cpu)
        proj_cpus.append(p_cpu)
        host_rams.append(h_ram)
        proj_rams.append(p_ram)
        gpu_utils.append(gu)
        vrams.append(vr)

        _, sz = api_get("/api/fleet")
        snap_sizes.append(sz)
        if step % 3 == 1:
            node_samples.append(sample_per_node_cpu())

        prev_t = now
        prev_ros_u, prev_be_u = ros_u, be_u
        step += 1

    snap1, _ = api_get("/api/fleet")
    sim1 = float(snap1.get("sim_time_s", 0.0))
    wall1 = time.monotonic()
    wall_s = wall1 - wall0
    sim_s = sim1 - sim0

    # Aggregate per-node profile
    agg_nodes: dict[str, dict[str, float]] = {}
    if node_samples:
        all_keys = sorted({k for s in node_samples for k in s.keys()})
        for k in all_keys:
            vals = [s[k] for s in node_samples if k in s]
            avg_core = sum(v["cpu_core_pct"] for v in vals) / len(vals)
            avg_rss = sum(v["rss_mb"] for v in vals) / len(vals)
            procs = int(round(sum(v["procs"] for v in vals) / len(vals)))
            agg_nodes[k] = {
                "processes": procs,
                "cpu_core_pct_avg": round(avg_core, 1),
                "host_pct_equiv": round(avg_core / n_cpus, 2),
                "rss_mb_avg": round(avg_rss, 1),
            }
        agg_nodes = dict(sorted(agg_nodes.items(), key=lambda kv: -kv[1]["cpu_core_pct_avg"]))

    sorted_h = sorted(host_cpus)
    p95_idx = min(len(sorted_h) - 1, int(len(sorted_h) * 0.95))
    return {
        "phase": label,
        "wall_s": round(wall_s, 1),
        "sim_s": round(sim_s, 1),
        "rtf": round(sim_s / max(0.1, wall_s), 3),
        "host_cpu_avg_pct": round(sum(host_cpus) / len(host_cpus), 1),
        "host_cpu_p95_pct": round(sorted_h[p95_idx], 1),
        "host_cpu_peak_pct": round(max(host_cpus), 1),
        "project_cpu_avg_pct": round(sum(proj_cpus) / len(proj_cpus), 1),
        "project_cpu_peak_pct": round(max(proj_cpus), 1),
        "host_ram_avg_gb": round(sum(host_rams) / len(host_rams), 2),
        "project_ram_avg_gb": round(sum(proj_rams) / len(proj_rams), 2),
        "gpu_util_avg_pct": round(sum(gpu_utils) / len(gpu_utils), 1),
        "gpu_util_peak_pct": round(max(gpu_utils), 1),
        "vram_peak_mib": round(max(vrams), 1),
        "snapshot_bytes_avg": int(sum(snap_sizes) / len(snap_sizes)),
        "tasks_completed": snap1.get("task_metrics", {}).get("completed_tasks", 0),
        "tasks_active": snap1.get("task_metrics", {}).get("active_tasks", 0),
        "collisions": snap1.get("traffic", {}).get("collision_count", 0),
        "obb_collisions": snap1.get("traffic", {}).get("obb_collision_count", 0),
        "rmf_itineraries": snap1.get("rmf_metrics", {}).get("itinerary_updates", 0),
        "rmf_negotiations": snap1.get("rmf_metrics", {}).get("negotiations_triggered", 0),
        "by_component": agg_nodes,
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--label", required=True, help="before_opt or after_opt")
    parser.add_argument("--out", required=True, help="Output JSON path")
    args = parser.parse_args()

    commit = subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT, text=True).strip()
    n_cpus = psutil.cpu_count(logical=True) or 16
    print(f"=== Phase 7.5 CPU Benchmark ({args.label}, commit={commit}, logical_cpus={n_cpus}) ===", flush=True)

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
    launch_cmd = (
        "source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && "
        "nohup ros2 launch amr_bringup warehouse_system.launch.py "
        "fleet_profile:=standard_5 sim_engine:=gazebo warehouse_layout:=warehouse_large "
        "headless:=true auto_tasks:=false task_seed:=42 "
        "> /workspace/benchmarks/logs/phase75_bench.log 2>&1 &"
    )
    t_boot0 = time.monotonic()
    subprocess.run(["docker", "exec", "-d", "warehouse_amr_ros", "bash", "-c", launch_cmd], check=True)

    # Wait for stack
    while time.monotonic() - t_boot0 < 90.0:
        try:
            snap, _ = api_get("/api/fleet")
            robots = snap.get("robots", {})
            if snap.get("simulation_live") and snap.get("rmf_adapter_active") and len(robots) == 5 and all(r.get("localization_ok") for r in robots.values()):
                break
        except Exception:
            pass
        time.sleep(1.5)
    boot_s = round(time.monotonic() - t_boot0, 1)
    print(f"  Booted in {boot_s}s -> 12s warm-up...", flush=True)
    time.sleep(12.0)

    # Phase A: IDLE (30s)
    print("  Measuring IDLE phase (30s)...", flush=True)
    idle_res = measure_window(30.0, "idle_5robots", n_cpus)
    print(
        f"  [IDLE] Host CPU={idle_res['host_cpu_avg_pct']}% (peak {idle_res['host_cpu_peak_pct']}%), "
        f"Proj CPU={idle_res['project_cpu_avg_pct']}%, RTF={idle_res['rtf']}, snap={idle_res['snapshot_bytes_avg']}B",
        flush=True,
    )

    # Phase B: ACTIVE (6 tasks across all 5 robots, 90s)
    orders = [
        ("INBOUND_1", "SORTING_A", 2, "P75-B-01"),
        ("INBOUND_2", "SORTING_B", 3, "P75-B-02"),
        ("INBOUND_3", "SORTING_C", 2, "P75-B-03"),
        ("INBOUND_4", "SORTING_D", 4, "P75-B-04"),
        ("INBOUND_5", "SORTING_E", 2, "P75-B-05"),
        ("INBOUND_6", "SORTING_F", 3, "P75-B-06"),
    ]
    for pu, do, prio, pid in orders:
        api_post("/api/tasks", {"pickup_station": pu, "dropoff_station": do, "priority": prio, "parcel_id": pid})
    print("  Injected 6 tasks -> measuring ACTIVE phase (90s)...", flush=True)
    active_res = measure_window(90.0, "active_5robots_6tasks", n_cpus)
    print(
        f"  [ACTIVE] Host CPU={active_res['host_cpu_avg_pct']}% (peak {active_res['host_cpu_peak_pct']}%), "
        f"Proj CPU={active_res['project_cpu_avg_pct']}%, RTF={active_res['rtf']}, snap={active_res['snapshot_bytes_avg']}B",
        flush=True,
    )

    subprocess.run(["make", "stop-sim"], cwd=ROOT, check=False)

    out_data = {
        "label": args.label,
        "commit": commit,
        "profile": "standard_5",
        "layout": "warehouse_large",
        "mode": "gpu_headless",
        "seed": 42,
        "logical_cpus": n_cpus,
        "boot_s": boot_s,
        "idle": idle_res,
        "active": active_res,
    }
    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(json.dumps(out_data, indent=2), encoding="utf-8")
    print(f"Saved -> {out_path}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
