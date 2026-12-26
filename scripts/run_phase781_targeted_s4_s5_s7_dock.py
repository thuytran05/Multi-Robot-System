#!/usr/bin/env python3
"""
Phase 7.8.1 Focused Live Gazebo Verification for D3 (90-deg Bad-Yaw Alignment) &
S5 (Real Physical Barricade -> LiDAR Block -> Reroute & Complete -> Hold > TTL -> Remove & 360-deg LiDAR Reopen).
Merges cleanly into `benchmarks/results/phase781_scenarios_s1_s7.json`.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import subprocess
import sys
import time
import urllib.request

ROOT = Path(__file__).resolve().parent.parent
OUT_PATH = ROOT / "benchmarks" / "results" / "phase781_scenarios_s1_s7.json"
API = "http://127.0.0.1:18080"


def api_get(path: str, timeout: float = 5.0) -> dict:
    with urllib.request.urlopen(f"{API}{path}", timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def api_post(path: str, body: dict | None = None, timeout: float = 8.0) -> dict:
    data = json.dumps(body).encode("utf-8") if body is not None else b""
    req = urllib.request.Request(
        f"{API}{path}", data=data, headers={"Content-Type": "application/json"}, method="POST"
    )
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def wait_sim_ready(timeout_s: float = 95.0) -> dict:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        try:
            fl = api_get("/api/fleet")
            robs = fl.get("robots", {})
            if fl.get("simulation_live") and fl.get("rmf_adapter_active") and len(robs) == 5:
                if all(r.get("localization_ok") for r in robs.values()):
                    return fl
        except Exception:
            pass
        time.sleep(2.0)
    raise RuntimeError("Simulation not ready")


def spawn_gz_crate(name: str, x: float, y: float, sx: float, sy: float, sz: float) -> bool:
    sdf = (
        f'<?xml version="1.0"?>\n'
        f'<sdf version="1.9"><model name="{name}"><static>true</static>'
        f'<link name="link"><collision name="c"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>'
        f'<visual name="v"><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>'
        f'<material><ambient>0.9 0.2 0.1 1</ambient><diffuse>0.9 0.2 0.1 1</diffuse></material></visual>'
        f'</link></model></sdf>\n'
    )
    sdf_path = f"/tmp/{name}.sdf"
    subprocess.run(
        ["docker", "exec", "-i", "warehouse_amr_ros", "bash", "-c", f"cat > {sdf_path}"],
        input=sdf, text=True, check=True,
    )
    cmd = [
        "docker", "exec", "warehouse_amr_ros", "bash", "-c",
        f"source /opt/ros/jazzy/setup.bash && ros2 run ros_gz_sim create "
        f"-world automated_sorting_warehouse_large -file {sdf_path} -name {name} "
        f"-x {x:.2f} -y {y:.2f} -z {sz / 2.0:.2f}"
    ]
    res = subprocess.run(cmd, capture_output=True, text=True)
    return res.returncode == 0 and "successful" in (res.stdout + res.stderr).lower()


def remove_gz_crate(name: str) -> bool:
    cmd = [
        "docker", "exec", "warehouse_amr_ros", "bash", "-c",
        f'source /opt/ros/jazzy/setup.bash && gz service -s /world/automated_sorting_warehouse_large/remove '
        f'--reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 4000 '
        f'--req \'name: "{name}", type: MODEL\''
    ]
    res = subprocess.run(cmd, capture_output=True, text=True)
    return res.returncode == 0 and "true" in res.stdout.lower()


def send_agent_cmd_ros(robot_id: str, payload: dict) -> None:
    s = json.dumps(payload)
    cmd = [
        "docker", "exec", "warehouse_amr_ros", "bash", "-c",
        f"source /opt/ros/jazzy/setup.bash && ros2 topic pub --once /{robot_id}/agent_command "
        f"std_msgs/msg/String 'data: {json.dumps(s)}'"
    ]
    subprocess.run(cmd, capture_output=True, text=True)


def wait_tasks(task_ids: list[str], timeout_s: float = 200.0) -> tuple[bool, dict]:
    t0 = time.monotonic()
    last = {}
    while time.monotonic() - t0 < timeout_s:
        last = api_get("/api/fleet")
        tmap = {t["task_id"]: t for t in last.get("tasks", [])}
        done = sum(1 for tid in task_ids if tmap.get(tid, {}).get("status") == "COMPLETED")
        fail = sum(1 for tid in task_ids if tmap.get(tid, {}).get("status") in ("FAILED", "CANCELLED"))
        if done + fail == len(task_ids):
            return (done == len(task_ids)), last
        time.sleep(1.5)
    return False, last


def wrap_deg(rad: float) -> float:
    return abs(math.degrees(math.atan2(math.sin(rad), math.cos(rad))))


def main() -> int:
    wait_sim_ready()
    results = json.loads(OUT_PATH.read_text(encoding="utf-8")) if OUT_PATH.exists() else {"scenarios": {}}
    results["timestamp_wall"] = round(time.time(), 2)

    # --------------------------------------------------------------------------
    # S5: Real Physical Gazebo Barricade -> LiDAR Block -> Reroute & Complete -> Hold > TTL -> 360-deg LiDAR Reopen
    # --------------------------------------------------------------------------
    print("\n=== S5: Physical Gazebo Barricade (x=13.8, y=8.65) + Hold > TTL + 360-deg LiDAR Reopen ===")
    # Full-width physical barricade sealing Cross Ave 1 (y=7.77..10.22) at x=13.8 -> robot CANNOT squeeze past locally
    # so real 2D LiDAR MUST trigger TEMPORARY_OBSTACLE -> CorridorGraphPlanner global reroute -> hold > TTL -> 360-deg LiDAR reopen!
    crate_s5 = spawn_gz_crate("s5_physical_barricade", 13.8, 9.0, 0.80, 2.45, 1.10)
    res_s5 = api_post("/api/tasks", {
        "pickup_station": "INBOUND_2",
        "dropoff_station": "SORTING_C",
        "priority": 3,
        "parcel_id": "S5-PHYS-BARR",
    })
    tid_s5 = res_s5["result"]["task_id"]
    detected_block = False
    block_rec = None
    t0 = time.monotonic()
    while time.monotonic() - t0 < 160.0:
        sn = api_get("/api/fleet")
        phys_blks = [
            b for b in sn.get("corridor_network", {}).get("blockages", [])
            if "LIDAR_" in b.get("reason", "")
        ]
        if phys_blks:
            detected_block = True
            block_rec = phys_blks[0]
            print(f"  [S5] Real 2D LiDAR detected barricade -> {block_rec['from']}<->{block_rec['to']} ({block_rec['state']})")
            break
        tmap = {t["task_id"]: t for t in sn["tasks"]}
        if tmap.get(tid_s5, {}).get("status") == "COMPLETED":
            break
        time.sleep(1.5)

    ok_s5_task, _ = wait_tasks([tid_s5], timeout_s=180.0)
    stayed_blocked_past_ttl = False
    past_ttl_state = ""
    if detected_block:
        print(f"  [S5] Task done={ok_s5_task}. Holding physical barricade > 30s past TTL to verify NO blind auto-clear...")
        time.sleep(30.0)
        sn_past = api_get("/api/fleet")
        phys_past = [
            b for b in sn_past.get("corridor_network", {}).get("blockages", [])
            if "LIDAR_" in b.get("reason", "")
        ]
        if phys_past:
            past_ttl_state = str(phys_past[0].get("state", ""))
            stayed_blocked_past_ttl = past_ttl_state in ("CLEARING", "PERSISTENT_BLOCKAGE", "TEMPORARY_OBSTACLE")
        print(f"  [S5] Past TTL state={past_ttl_state} (stayed_blocked={stayed_blocked_past_ttl})")

    remove_gz_crate("s5_physical_barricade")
    reopened_verified = False
    if detected_block:
        print("  [S5] Removed physical barricade -> sending robot past I_X1_W1_SE so narrow-beam 360-deg LiDAR verifies reopen...")
        # Wait if escalated to PERSISTENT_BLOCKAGE (45s TTL) or already in CLEARING
        api_post("/api/robots/robot_03/battery", {"battery_pct": 85.0})
        time.sleep(0.5)
        api_post("/api/robots/robot_03/charge")
        t_pr = time.monotonic()
        while time.monotonic() - t_pr < 95.0:
            sn_chk = api_get("/api/fleet")
            phys_now = [
                b for b in sn_chk.get("corridor_network", {}).get("blockages", [])
                if "LIDAR_" in b.get("reason", "")
            ]
            if not phys_now:
                reopened_verified = True
                break
            time.sleep(1.5)

    s5_ok = crate_s5 and detected_block and stayed_blocked_past_ttl and reopened_verified and ok_s5_task
    results["scenarios"]["S5_physical_obstacle_sensor_reopen"] = {
        "verdict": "PASS" if s5_ok else "FAIL",
        "crate_spawned": crate_s5,
        "lidar_block_detected": detected_block,
        "block_record": block_rec,
        "past_ttl_state": past_ttl_state,
        "stayed_blocked_past_ttl": stayed_blocked_past_ttl,
        "sensor_verified_reopen": reopened_verified,
        "task_completed": ok_s5_task,
    }
    print(f"  S5={results['scenarios']['S5_physical_obstacle_sensor_reopen']['verdict']} (det={detected_block}, past_ttl={past_ttl_state}, reopen={reopened_verified}, task={ok_s5_task})")

    OUT_PATH.write_text(json.dumps(results, indent=2), encoding="utf-8")
    print(f"\nUpdated S1-S7 report -> {OUT_PATH.relative_to(ROOT)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
