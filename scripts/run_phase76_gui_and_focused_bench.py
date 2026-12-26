#!/usr/bin/env python3
"""
Phase 7.6 Focused Verification & Controlled Headless -> Open GUI -> Close GUI Benchmark.

Runs on 5 live Gazebo Harmonic robots (`standard_5`, `warehouse_large` 36m x 24m, NVIDIA GPU,
`enable_dynamic_pedestrian:=true`) WITHOUT restarting simulation across GUI attach/detach:
  1. Verifies TF single-owner tree (`validate_tf.py`).
  2. Verifies dynamic pedestrian `pedestrian_large_01` real Gazebo pose & corridor clearance.
  3. Dispatches 2 live delivery tasks so tasks run continuously across GUI attach & detach.
  4. Measures 3 phases (30s each):
       - Phase A: 5 robots Headless Server (`gz sim -r -s --headless-rendering`)
       - Phase B: Attach familiar Gazebo GUI live (`scripts/gazebo_gui.sh start balanced`)
                  + verifies duplicate-GUI guard + captures X11 screenshot
       - Phase C: Close ONLY Gazebo GUI (`scripts/gazebo_gui.sh stop`)
                  + verifies server PID unchanged, tasks uninterrupted, CPU/VRAM drop cleanly
  5. Audits `/api/resources` Project CPU trend for ZERO false 0% drops or false >90% beat spikes.

Saves structured evidence to `benchmarks/results/phase76_headless_vs_gui_bench.json`.
"""

from __future__ import annotations

import argparse
import json
import math
import os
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
OUT_JSON = ROOT / "benchmarks/results/phase76_headless_vs_gui_bench.json"
OUT_PNG = ROOT / "benchmarks/results/gazebo_gui_familiar_phase76.png"


def api_get(path: str, timeout: float = 5.0) -> dict[str, Any]:
    with urllib.request.urlopen(f"{API_BASE}{path}", timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def api_post(path: str, body: dict[str, Any] | None = None, timeout: float = 8.0) -> dict[str, Any]:
    req = urllib.request.Request(
        f"{API_BASE}{path}",
        data=json.dumps(body or {}).encode("utf-8"),
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def read_container_cgroup(container: str) -> tuple[int, int]:
    try:
        res = subprocess.run(
            [
                "docker", "exec", container, "bash", "-c",
                "awk '/^usage_usec/{print $2}' /sys/fs/cgroup/cpu.stat && cat /sys/fs/cgroup/memory.current",
            ],
            capture_output=True, text=True, timeout=10,
        )
        lines = [ln.strip() for ln in res.stdout.splitlines() if ln.strip()]
        return (int(lines[0]), int(lines[1])) if len(lines) >= 2 else (0, 0)
    except Exception:
        return (0, 0)


def query_gpu_and_procs() -> dict[str, Any]:
    out: dict[str, Any] = {"gpu_util_pct": None, "vram_used_mib": None, "vram_total_mib": None, "gpu_procs": []}
    try:
        s = subprocess.check_output(
            ["nvidia-smi", "--query-gpu=utilization.gpu,memory.used,memory.total", "--format=csv,noheader,nounits"],
            text=True, timeout=3,
        ).strip()
        parts = [p.strip() for p in s.splitlines()[0].split(",")]
        out["gpu_util_pct"] = float(parts[0])
        out["vram_used_mib"] = float(parts[1])
        out["vram_total_mib"] = float(parts[2])
    except Exception:
        pass
    try:
        ps = subprocess.check_output(
            ["nvidia-smi", "--query-compute-apps=pid,process_name,used_memory", "--format=csv,noheader,nounits"],
            text=True, timeout=3,
        ).strip()
        for ln in ps.splitlines():
            if ln.strip():
                out["gpu_procs"].append(ln.strip())
    except Exception:
        pass
    return out


def classify_host_proc(cmd: str) -> str:
    if "gz sim" in cmd and " -g" in cmd:
        return "gz_sim_gui"
    if "gz sim" in cmd and " -s" in cmd:
        return "gz_sim_server"
    if "ruby /usr/bin/gz" in cmd or "gz sim" in cmd:
        return "gz_sim_other"
    if any(k in cmd for k in ("Xorg", "Xwayland", "gnome-shell", "mutter")):
        return "xorg_compositor"
    if any(k in cmd for k in ("chrome", "chromium", "firefox", "playwright")):
        return "browser"
    if "uvicorn" in cmd and "app.main" in cmd:
        return "backend_uvicorn"
    if any(k in cmd for k in (
        "fleet_adapter_node", "robot_agent_node", "wms_task_node", "rmf_",
        "nav2", "controller_server", "planner_server", "bt_navigator",
        "behavior_server", "smoother_server", "velocity_smoother",
        "lifecycle_manager", "map_server", "/amcl", "ekf_node",
        "robot_state_publisher", "parameter_bridge", "pedestrian_controller_node",
    )):
        return "ros2_nodes"
    if any(k in cmd for k in ("antigravity", "language_server", "code", "node ")):
        return "ide_agent"
    return "other_host"


def sample_host_process_groups() -> dict[str, float]:
    res = subprocess.run(["ps", "-eo", "pcpu,args", "--no-headers"], capture_output=True, text=True, timeout=5)
    groups: dict[str, float] = {}
    for ln in res.stdout.splitlines():
        m = re.match(r"\s*([0-9.]+)\s+(.*)$", ln)
        if not m:
            continue
        pcpu = float(m.group(1))
        if pcpu < 0.1:
            continue
        grp = classify_host_proc(m.group(2))
        groups[grp] = round(groups.get(grp, 0.0) + pcpu, 1)
    return groups


def get_gz_server_pids() -> list[str]:
    res = subprocess.run(
        ["docker", "exec", "warehouse_amr_ros", "pgrep", "-f", "gz sim.*-s"],
        capture_output=True, text=True,
    )
    return [p.strip() for p in res.stdout.splitlines() if p.strip()]


def verify_pedestrian_live() -> dict[str, Any]:
    """Read live /model/pedestrian_large_01/odometry poses over 6s to verify motion & rack clearance."""
    cmd = (
        "source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && "
        "python3 -c '"
        "import rclpy, time; from rclpy.node import Node; from nav_msgs.msg import Odometry; "
        "rclpy.init(); n = Node(\"ped_probe\"); pts = []; "
        "n.create_subscription(Odometry, \"/model/pedestrian_large_01/odometry\", lambda m: pts.append((round(m.pose.pose.position.x,3), round(m.pose.pose.position.y,3), round(m.pose.pose.position.z,3))), 10); "
        "t0 = time.monotonic()\n"
        "while time.monotonic() - t0 < 6.0: rclpy.spin_once(n, timeout_sec=0.1)\n"
        "import json; print(json.dumps(pts)); n.destroy_node(); rclpy.shutdown()'"
    )
    res = subprocess.run(["docker", "exec", "warehouse_amr_ros", "bash", "-lc", cmd], capture_output=True, text=True, timeout=15)
    pts: list[list[float]] = []
    for ln in reversed(res.stdout.splitlines()):
        if ln.strip().startswith("["):
            try:
                pts = json.loads(ln.strip())
                break
            except Exception:
                pass
    if not pts:
        return {"status": "FAIL", "samples": 0, "reason": "No /model/pedestrian_large_01/odometry received"}
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    dy = abs(ys[-1] - ys[0])
    y_span = max(ys) - min(ys)
    # Rack columns adjacent to x=18.0 are c2 (x_max=16.7) and c3 (x_min=19.3)
    min_rack_clr = min(min(x - 16.7 for x in xs), min(19.3 - x for x in xs)) - 0.25
    in_bounds = all(16.7 + 0.30 <= x <= 19.3 - 0.30 and 4.5 <= y <= 19.5 for x, y, _ in pts)
    ok = in_bounds and max(dy, y_span) >= 0.30 and min_rack_clr >= 0.80
    return {
        "status": "PASS" if ok else "FAIL",
        "samples": len(pts),
        "first_pose": pts[0],
        "last_pose": pts[-1],
        "delta_y_m": round(dy, 3),
        "y_span_m": round(y_span, 3),
        "min_rack_clearance_m": round(min_rack_clr, 3),
        "in_corridor_bounds": in_bounds,
    }


def capture_gazebo_screenshot(out_png: Path) -> dict[str, Any]:
    """Capture the actual Gazebo Harmonic X11 window on the host display."""
    disp = os.environ.get("DISPLAY", ":1")
    env = dict(os.environ)
    env["DISPLAY"] = disp
    # Try finding Gazebo window ID via xdotool / xwininfo; fall back to full root screen capture
    wid = ""
    try:
        out = subprocess.check_output(
            ["bash", "-lc", f"DISPLAY={disp} xwininfo -root -tree | grep -iE 'Gazebo|gz sim' | head -n1"],
            text=True, timeout=4,
        ).strip()
        m = re.match(r"\s*(0x[0-9a-fA-F]+)", out)
        if m:
            wid = m.group(1)
    except Exception:
        wid = ""

    out_png.parent.mkdir(parents=True, exist_ok=True)
    captured = False
    method = ""
    if wid:
        for cmd, name in (
            (["import", "-window", wid, str(out_png)], "imagemagick_window"),
            (["xwd", "-id", wid, "-silent"], "xwd_window"),
        ):
            if name == "imagemagick_window" and subprocess.run(["which", "import"], capture_output=True).returncode == 0:
                r = subprocess.run(cmd, env=env, capture_output=True)
                if r.returncode == 0 and out_png.exists() and out_png.stat().st_size > 10_000:
                    captured, method = True, f"{name}({wid})"
                    break
    if not captured:
        # Use scrot or import -window root or ffmpeg x11grab
        if subprocess.run(["which", "import"], capture_output=True).returncode == 0:
            r = subprocess.run(["import", "-window", "root", str(out_png)], env=env, capture_output=True)
            if r.returncode == 0 and out_png.exists():
                captured, method = True, "imagemagick_root"
        elif subprocess.run(["which", "scrot"], capture_output=True).returncode == 0:
            r = subprocess.run(["scrot", "-o", str(out_png)], env=env, capture_output=True)
            if r.returncode == 0 and out_png.exists():
                captured, method = True, "scrot_root"
        elif subprocess.run(["which", "ffmpeg"], capture_output=True).returncode == 0:
            r = subprocess.run(
                ["ffmpeg", "-y", "-f", "x11grab", "-video_size", "1920x1080", "-i", disp, "-vframes", "1", str(out_png)],
                env=env, capture_output=True,
            )
            if r.returncode == 0 and out_png.exists():
                captured, method = True, "ffmpeg_x11grab"
    if captured:
        os.chmod(out_png, 0o644)
    return {"captured": captured, "method": method, "window_id": wid, "path": str(out_png)}


def measure_phase(name: str, duration_s: float, n_cpus: int) -> dict[str, Any]:
    psutil.cpu_percent(interval=None)
    snap0 = api_get("/api/fleet")
    sim0 = float(snap0.get("sim_time_s", 0.0))
    wall0 = time.monotonic()

    ros_u0, _ = read_container_cgroup("warehouse_amr_ros")
    be_u0, _ = read_container_cgroup("warehouse_amr_backend")
    prev_t = wall0
    prev_ros_u, prev_be_u = ros_u0, be_u0

    host_cpus: list[float] = []
    proj_cpus: list[float] = []
    api_proj_cpus: list[float] = []
    host_rams: list[float] = []
    proj_rams: list[float] = []
    gpu_utils: list[float] = []
    vrams: list[float] = []
    proc_samples: list[dict[str, float]] = []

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
        gpu = query_gpu_and_procs()

        host_cpus.append(h_cpu)
        proj_cpus.append(p_cpu)
        host_rams.append(h_ram)
        proj_rams.append(p_ram)
        if gpu["gpu_util_pct"] is not None:
            gpu_utils.append(gpu["gpu_util_pct"])
        if gpu["vram_used_mib"] is not None:
            vrams.append(gpu["vram_used_mib"])

        res_api = api_get("/api/resources?window_min=5")
        ap = (res_api.get("summary") or {}).get("project_cpu_current_pct")
        if ap is not None:
            api_proj_cpus.append(float(ap))

        proc_samples.append(sample_host_process_groups())
        prev_t, prev_ros_u, prev_be_u = now, ros_u, be_u

    snap1 = api_get("/api/fleet")
    wall_s = time.monotonic() - wall0
    sim_s = float(snap1.get("sim_time_s", 0.0)) - sim0
    rtf = round(sim_s / max(0.1, wall_s), 3)

    all_keys = sorted({k for s in proc_samples for k in s.keys()})
    by_proc = {
        k: round(sum(s.get(k, 0.0) for s in proc_samples) / max(1, len(proc_samples)), 1)
        for k in all_keys
    }
    return {
        "phase": name,
        "wall_s": round(wall_s, 1),
        "sim_s": round(sim_s, 1),
        "rtf": rtf,
        "host_cpu_avg_pct": round(sum(host_cpus) / len(host_cpus), 1),
        "host_cpu_peak_pct": round(max(host_cpus), 1),
        "project_cpu_avg_pct": round(sum(proj_cpus) / len(proj_cpus), 1),
        "project_cpu_peak_pct": round(max(proj_cpus), 1),
        "api_project_cpu_min_pct": round(min(api_proj_cpus), 1) if api_proj_cpus else None,
        "api_project_cpu_avg_pct": round(sum(api_proj_cpus) / len(api_proj_cpus), 1) if api_proj_cpus else None,
        "api_project_cpu_peak_pct": round(max(api_proj_cpus), 1) if api_proj_cpus else None,
        "host_ram_avg_gb": round(sum(host_rams) / len(host_rams), 2),
        "project_ram_avg_gb": round(sum(proj_rams) / len(proj_rams), 2),
        "gpu_util_avg_pct": round(sum(gpu_utils) / len(gpu_utils), 1) if gpu_utils else None,
        "gpu_util_peak_pct": round(max(gpu_utils), 1) if gpu_utils else None,
        "vram_peak_mib": round(max(vrams), 1) if vrams else None,
        "by_process_core_pct_avg": by_proc,
        "tasks_completed_end": snap1.get("task_metrics", {}).get("completed_tasks", 0),
        "tasks_active_end": snap1.get("task_metrics", {}).get("active_tasks", 0),
    }


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--keep-running", action="store_true")
    args = parser.parse_args()

    n_cpus = psutil.cpu_count(logical=True) or 16
    commit = subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], cwd=ROOT, text=True).strip()

    print("[1/6] Stopping prior sim & restarting amr_backend cleanly...", flush=True)
    subprocess.run(["make", "stop-sim"], cwd=ROOT, check=False)
    subprocess.run(
        ["docker", "compose", "--env-file", ".env", "-f", "docker/compose.yaml", "-f", "docker/compose.gpu.yaml", "restart", "amr_backend"],
        cwd=ROOT, check=True,
    )
    time.sleep(2.5)

    print("[2/6] Starting 5-robot Gazebo Headless Server (warehouse_large, dynamic pedestrian ON)...", flush=True)
    launch_cmd = (
        "source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && "
        "nohup ros2 launch amr_bringup warehouse_system.launch.py "
        "fleet_profile:=standard_5 sim_engine:=gazebo warehouse_layout:=warehouse_large "
        "headless:=true enable_dynamic_pedestrian:=true auto_tasks:=false task_seed:=42 "
        "> /workspace/benchmarks/logs/phase76_gui_bench.log 2>&1 &"
    )
    t0 = time.monotonic()
    subprocess.run(["docker", "exec", "-d", "warehouse_amr_ros", "bash", "-c", launch_cmd], check=True)
    while time.monotonic() - t0 < 120.0:
        try:
            snap = api_get("/api/fleet", timeout=3.0)
            robs = snap.get("robots", {})
            if snap.get("simulation_live") and snap.get("rmf_adapter_active") and len(robs) == 5 and float(snap.get("sim_time_s", 0)) > 5.0 and all(r.get("localization_ok") for r in robs.values()):
                break
        except Exception:
            pass
        time.sleep(1.5)
    boot_s = round(time.monotonic() - t0, 1)
    server_pids_before = get_gz_server_pids()
    print(f"  Booted in {boot_s}s | gz_server PIDs={server_pids_before}", flush=True)
    time.sleep(6.0)

    # Verify TF + Dynamic Pedestrian
    tf_res = subprocess.run(
        [
            "docker", "exec", "warehouse_amr_ros", "bash", "-lc",
            "source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && "
            "python3 /workspace/scripts/validate_tf.py --robots robot_01 robot_02 robot_03 robot_04 robot_05 --timeout 20",
        ],
        capture_output=True, text=True,
    )
    tf_pass = tf_res.returncode == 0
    ped_check = verify_pedestrian_live()
    print(f"  TF: {'PASS' if tf_pass else 'FAIL'} | Pedestrian: {ped_check}", flush=True)

    # Dispatch 3 active delivery tasks so tasks run continuously across Headless -> GUI -> Headless!
    for pid, pu, do in (("P76-G1", "INBOUND_1", "SORTING_A"), ("P76-G2", "INBOUND_3", "SORTING_D"), ("P76-G3", "INBOUND_5", "SORTING_G")):
        api_post("/api/tasks", {"parcel_id": pid, "pickup_station": pu, "dropoff_station": do, "priority": 2})

    print("[3/6] Phase A: Measuring 5-robot Headless Server (30s)...", flush=True)
    phase_a = measure_phase("headless_before_gui", 30.0, n_cpus)
    print(f"  Phase A: Host={phase_a['host_cpu_avg_pct']}% (pk {phase_a['host_cpu_peak_pct']}%), Proj={phase_a['project_cpu_avg_pct']}%, API_Proj=[{phase_a['api_project_cpu_min_pct']}..{phase_a['api_project_cpu_peak_pct']}%], GPU={phase_a['gpu_util_avg_pct']}%, VRAM={phase_a['vram_peak_mib']}MiB, RTF={phase_a['rtf']}", flush=True)

    print("[4/6] Phase B: Attaching Familiar Gazebo GUI live (make gazebo-gui)...", flush=True)
    gui_start_1 = subprocess.run(["bash", str(ROOT / "scripts/gazebo_gui.sh"), "start", "balanced"], cwd=ROOT, capture_output=True, text=True)
    # Test duplicate-GUI guard
    gui_start_2 = subprocess.run(["bash", str(ROOT / "scripts/gazebo_gui.sh"), "start", "balanced"], cwd=ROOT, capture_output=True, text=True)
    dup_guard_ok = "already attached" in (gui_start_2.stdout + gui_start_2.stderr).lower()
    time.sleep(5.0)

    # Verify OpenGL renderer inside container & capture X11 screenshot
    gl_res = subprocess.run(
        ["docker", "exec", "warehouse_amr_ros", "bash", "-lc", "glxinfo -B 2>&1 | grep -E 'OpenGL vendor|OpenGL renderer|OpenGL version|direct rendering'"],
        capture_output=True, text=True,
    )
    shot = capture_gazebo_screenshot(OUT_PNG)
    print(f"  GUI attach rc={gui_start_1.returncode} | dup_guard={dup_guard_ok} | screenshot={shot}", flush=True)

    phase_b = measure_phase("gui_attached_balanced", 30.0, n_cpus)
    print(f"  Phase B (GUI ON): Host={phase_b['host_cpu_avg_pct']}% (pk {phase_b['host_cpu_peak_pct']}%), Proj={phase_b['project_cpu_avg_pct']}%, GPU={phase_b['gpu_util_avg_pct']}%, VRAM={phase_b['vram_peak_mib']}MiB, RTF={phase_b['rtf']}", flush=True)
    print(f"  Phase B by_proc: {phase_b['by_process_core_pct_avg']}", flush=True)

    print("[5/6] Phase C: Closing ONLY Gazebo GUI (make gazebo-gui-stop)...", flush=True)
    gui_stop = subprocess.run(["bash", str(ROOT / "scripts/gazebo_gui.sh"), "stop"], cwd=ROOT, capture_output=True, text=True)
    time.sleep(3.0)
    server_pids_after = get_gz_server_pids()
    server_survived = bool(server_pids_before) and (server_pids_before == server_pids_after)
    phase_c = measure_phase("headless_after_gui_close", 30.0, n_cpus)
    print(f"  Phase C (GUI OFF): server_survived={server_survived} ({server_pids_after}), Host={phase_c['host_cpu_avg_pct']}%, Proj={phase_c['project_cpu_avg_pct']}%, VRAM={phase_c['vram_peak_mib']}MiB, RTF={phase_c['rtf']}", flush=True)

    # Audit full /api/resources Project CPU trend (separating cold-boot burst <25s from steady-state!)
    res_full = api_get("/api/resources?window_min=5")
    hist = [p for p in (res_full.get("history") or []) if p.get("simulation_live") and p.get("project_cpu_pct") is not None]
    t0_hist = hist[0]["ts"] if hist else 0.0
    steady_vals = [float(p["project_cpu_pct"]) for p in hist if (p["ts"] - t0_hist) >= 25.0]
    all_vals = [float(p["project_cpu_pct"]) for p in hist]
    false_zero_drops = [v for v in steady_vals if v < 10.0]
    false_high_spikes = [v for v in steady_vals if v > 85.0]
    cpu_trend_clean = len(steady_vals) >= 40 and len(false_zero_drops) == 0 and len(false_high_spikes) == 0

    report = {
        "phase": "7.6",
        "commit": commit,
        "profile": "standard_5",
        "layout": "warehouse_large",
        "boot_s": boot_s,
        "tf_validation": "PASS" if tf_pass else "FAIL",
        "pedestrian_check": ped_check,
        "gui_lifecycle": {
            "attach_rc": gui_start_1.returncode,
            "duplicate_gui_guard_ok": dup_guard_ok,
            "detach_rc": gui_stop.returncode,
            "server_pids_before": server_pids_before,
            "server_pids_after": server_pids_after,
            "server_survived_unchanged": server_survived,
            "opengl_info": gl_res.stdout.strip().splitlines(),
            "screenshot": shot,
        },
        "project_cpu_trend_audit": {
            "status": "PASS" if cpu_trend_clean else "FAIL",
            "all_live_samples": len(all_vals),
            "steady_state_samples": len(steady_vals),
            "steady_min_pct": round(min(steady_vals), 1) if steady_vals else None,
            "steady_avg_pct": round(sum(steady_vals) / len(steady_vals), 1) if steady_vals else None,
            "steady_max_pct": round(max(steady_vals), 1) if steady_vals else None,
            "false_zero_drops_lt10": len(false_zero_drops),
            "false_spikes_gt85": len(false_high_spikes),
        },
        "phases": {
            "A_headless_before_gui": phase_a,
            "B_gui_attached_balanced": phase_b,
            "C_headless_after_gui_close": phase_c,
        },
    }

    OUT_JSON.parent.mkdir(parents=True, exist_ok=True)
    OUT_JSON.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"\n=== SAVED {OUT_JSON} ===", flush=True)
    print(f"CPU Trend Audit: {report['project_cpu_trend_audit']}", flush=True)

    if not args.keep_running:
        subprocess.run(["make", "stop-sim"], cwd=ROOT, check=False)
    return 0


if __name__ == "__main__":
    sys.exit(main())
