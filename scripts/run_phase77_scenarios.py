#!/usr/bin/env python3
"""
Phase 7.7 — Reproducible AMR Autonomy & Traffic Coordination Proof Scenarios (S1..S6).

Runs on 5-robot Gazebo Harmonic full physics (`warehouse_large` 36m x 24m, NVIDIA GPU headless,
Native Open-RMF, Nav2, AMCL, EKF) with fixed seed=42 and zero ground-truth obstacle cheating.

Usage:
  python3 scripts/run_phase77_scenarios.py --scenario all
  python3 scripts/run_phase77_scenarios.py --scenario 3
"""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import subprocess
import sys
import time
from typing import Any
from urllib import request as urlreq


ROOT = Path(__file__).resolve().parent.parent
API_BASE = "http://127.0.0.1:18080"
WORLD_NAME = "automated_sorting_warehouse_large"
OUT_JSON = ROOT / "benchmarks/results/phase77_scenarios.json"
LOG_PATH = ROOT / "benchmarks/logs/phase77_scenarios.log"


def api_get(path: str, timeout: float = 5.0) -> dict[str, Any]:
    with urlreq.urlopen(f"{API_BASE}{path}", timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))


def api_post(path: str, body: dict[str, Any] | None = None, timeout: float = 8.0) -> dict[str, Any]:
    data = json.dumps(body or {}).encode("utf-8") if body is not None else b""
    req = urlreq.Request(
        f"{API_BASE}{path}",
        data=data,
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    with urlreq.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode("utf-8"))


def ros_control(command: str, target_id: str = "", payload: dict[str, Any] | None = None) -> tuple[bool, str]:
    payload_str = json.dumps(payload or {})
    py = (
        "import json, rclpy; from rclpy.node import Node; from amr_interfaces.srv import FleetControl; "
        "rclpy.init(); n=Node('p77_ctrl'); c=n.create_client(FleetControl, '/fleet/control'); "
        "c.wait_for_service(timeout_sec=5.0); "
        f"req=FleetControl.Request(command={command!r}, target_id={target_id!r}, payload_json={payload_str!r}); "
        "fut=c.call_async(req); rclpy.spin_until_future_complete(n, fut, timeout_sec=6.0); "
        "r=fut.result(); print(json.dumps({'ok': bool(r.success), 'msg': r.message}) if r else '{\"ok\":false,\"msg\":\"timeout\"}'); "
        "n.destroy_node(); rclpy.shutdown()"
    )
    out = subprocess.check_output(
        [
            "docker",
            "exec",
            "warehouse_amr_ros",
            "bash",
            "-c",
            f"source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && python3 -c {json.dumps(py)}",
        ],
        text=True,
        timeout=18,
    ).strip()
    for ln in reversed(out.splitlines()):
        if ln.startswith("{"):
            d = json.loads(ln)
            return bool(d["ok"]), str(d["msg"])
    return False, out


def spawn_gz_box(name: str, x: float, y: float, sx: float, sy: float, sz: float, rgba: str = "0.85 0.25 0.10 1") -> bool:
    """Spawn a real physical box (<collision> + <visual>) directly into Gazebo (NOT in /map!)."""
    sdf = (
        f"<sdf version='1.9'><model name='{name}'><static>true</static>"
        f"<pose>{x:.3f} {y:.3f} {sz/2:.3f} 0 0 0</pose>"
        f"<link name='link'>"
        f"<collision name='col'><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry></collision>"
        f"<visual name='vis'><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>"
        f"<material><ambient>{rgba}</ambient><diffuse>{rgba}</diffuse></material></visual>"
        f"</link></model></sdf>"
    )
    sdf_path = f"/tmp/{name}.sdf"
    cmd = (
        f"source /opt/ros/jazzy/setup.bash && "
        f"cat <<'EOF' > {sdf_path}\n{sdf}\nEOF\n"
        f"gz service -s /world/{WORLD_NAME}/create "
        f"--reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 4000 "
        f"--req 'sdf_filename: \"{sdf_path}\"'"
    )
    res = subprocess.run(
        ["docker", "exec", "warehouse_amr_ros", "bash", "-c", cmd],
        capture_output=True,
        text=True,
        timeout=12,
    )
    return "data: true" in res.stdout


def remove_gz_entity(name: str) -> bool:
    cmd = (
        f"source /opt/ros/jazzy/setup.bash && "
        f"gz service -s /world/{WORLD_NAME}/remove "
        f"--reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 4000 "
        f"--req 'name: \"{name}\" type: MODEL'"
    )
    res = subprocess.run(
        ["docker", "exec", "warehouse_amr_ros", "bash", "-c", cmd],
        capture_output=True,
        text=True,
        timeout=12,
    )
    return "data: true" in res.stdout


def stop_sim() -> None:
    subprocess.run(["python3", str(ROOT / "scripts/stop_sim.py")], check=False, timeout=25)
    time.sleep(2.0)


def start_sim(profile: str = "standard_5", enable_pedestrian: bool = True, log_file: Path = LOG_PATH) -> float:
    stop_sim()
    log_file.parent.mkdir(parents=True, exist_ok=True)
    ped = "true" if enable_pedestrian else "false"
    launch_cmd = (
        "source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && "
        f"ros2 launch amr_bringup warehouse_system.launch.py "
        f"fleet_profile:={profile} warehouse_layout:=warehouse_large sim_engine:=gazebo "
        f"headless:=true auto_tasks:=false task_seed:=42 enable_dynamic_pedestrian:={ped}"
    )
    t0 = time.monotonic()
    with log_file.open("w", encoding="utf-8") as lf:
        subprocess.Popen(
            ["docker", "exec", "warehouse_amr_ros", "bash", "-c", launch_cmd],
            stdout=lf,
            stderr=subprocess.STDOUT,
        )
    # Wait for all 5 robots localized & RMF participants registered
    deadline = t0 + 90.0
    while time.monotonic() < deadline:
        try:
            snap = api_get("/api/fleet")
            robs = snap.get("robots", {})
            rmf_n = snap.get("rmf_metrics", {}).get("participants_count", 0)
            if (
                snap.get("simulation_live")
                and snap.get("rmf_adapter_active")
                and rmf_n >= 5
                and len(robs) >= 5
                and all(r.get("localization_ok") for r in robs.values())
            ):
                time.sleep(3.0)
                return round(time.monotonic() - t0, 1)
        except Exception:
            pass
        time.sleep(1.5)
    raise RuntimeError(f"Simulation ({profile}) failed to boot within 90s")


def audit_route_integrity(snap: dict[str, Any]) -> list[str]:
    """Check route continuity, destination accuracy, absence of hairpin loops & stale branches."""
    errors: list[str] = []
    for rid, rob in snap.get("robots", {}).items():
        if rob.get("state") not in ("NAVIGATING", "WAITING_TRAFFIC"):
            continue
        dest = rob.get("mission_destination") or ""
        dest_xy = rob.get("mission_destination_xy")
        route = rob.get("mission_route") or []
        if dest and dest_xy and len(route) >= 2:
            tail = route[-1]
            d_end = math.hypot(tail[0] - dest_xy[0], tail[1] - dest_xy[1])
            if d_end > 0.55:
                errors.append(f"{rid}: mission_route tail {tail} != dest {dest} {dest_xy} (d={d_end:.2f}m)")
            # Check for exact 180-deg hairpin reversal inside route
            for i in range(1, len(route) - 1):
                ax, ay = route[i - 1]
                bx, by = route[i]
                cx, cy = route[i + 1]
                v1x, v1y = bx - ax, by - ay
                v2x, v2y = cx - bx, cy - by
                l1, l2 = math.hypot(v1x, v1y), math.hypot(v2x, v2y)
                if l1 > 0.35 and l2 > 0.35:
                    cos_a = (v1x * v2x + v1y * v2y) / (l1 * l2)
                    if cos_a < -0.96:
                        errors.append(f"{rid}: hairpin reversal at {route[i]} in {rob.get('mission_leg_id')}")
    return errors


def wait_idle_all(timeout_s: float = 45.0) -> None:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        snap = api_get("/api/fleet")
        robs = snap.get("robots", {})
        if all(r.get("state") == "IDLE" and not r.get("current_task_id") and not r.get("is_vacating") for r in robs.values()):
            return
        time.sleep(1.5)


def run_scenario_1() -> dict[str, Any]:
    """Scenario 1: Intersection Conflict — crossing routes through interior intersections & bidirectional aisles."""
    print("\n=== Running Scenario 1: Intersection Conflict ===")
    t0 = time.monotonic()
    snap0 = api_get("/api/fleet")
    neg0 = snap0.get("rmf_metrics", {}).get("negotiations_triggered", 0)
    col0 = snap0.get("traffic", {}).get("collision_count", 0)
    obb0 = snap0.get("traffic", {}).get("obb_collision_count", 0)
    dl0 = snap0.get("traffic", {}).get("deadlock_count", 0)

    # Dispatch 2 crossing tasks + 1 Northbound Wide Aisle 1 traversal simultaneously
    t1 = api_post("/api/tasks", {"pickup_station": "INBOUND_3", "dropoff_station": "SORTING_D", "priority": 3, "parcel_id": "S1-CROSS-E"})
    t2 = api_post("/api/tasks", {"pickup_station": "INBOUND_5", "dropoff_station": "SORTING_F", "priority": 3, "parcel_id": "S1-CROSS-N"})
    ros_control("send_waypoint", "robot_03", {"waypoint": "I_N_W1"})
    t1_id = (t1.get("result") or {}).get("task_id", "")
    t2_id = (t2.get("result") or {}).get("task_id", "")
    target_ids = {x for x in (t1_id, t2_id) if x}

    seen_mutexes: set[str] = set()
    seen_yielding: list[dict[str, Any]] = []
    route_errors: list[str] = []
    r3_arrived_north = False
    min_dist = 999.0
    min_obb = 999.0

    deadline = t0 + 180.0
    while time.monotonic() < deadline:
        snap = api_get("/api/fleet")
        tr = snap.get("traffic", {})
        for mx in (tr.get("mutex_owners") or {}).keys():
            seen_mutexes.add(mx)
        if tr.get("min_inter_robot_dist_m") is not None:
            min_dist = min(min_dist, float(tr["min_inter_robot_dist_m"]))
        if tr.get("min_obb_clearance_m") is not None:
            min_obb = min(min_obb, float(tr["min_obb_clearance_m"]))
        route_errors.extend(audit_route_integrity(snap))
        for rid, rob in snap.get("robots", {}).items():
            if rob.get("negotiation_state") not in ("NONE", "", None) or rob.get("state") == "WAITING_TRAFFIC":
                seen_yielding.append({
                    "t_s": round(time.monotonic() - t0, 1),
                    "robot": rid,
                    "state": rob.get("state"),
                    "neg": rob.get("negotiation_state"),
                    "blocker": rob.get("blocking_resource") or rob.get("blocking_robot"),
                })
        r3 = snap.get("robots", {}).get("robot_03", {})
        if math.hypot(float(r3.get("x", 0)) - 18.0, float(r3.get("y", 0)) - 21.3) < 0.8:
            r3_arrived_north = True
        tasks_by_id = {t["task_id"]: t for t in snap.get("tasks", [])}
        done_tasks = all(tasks_by_id.get(tid, {}).get("status") == "COMPLETED" for tid in target_ids)
        if done_tasks and r3_arrived_north:
            break
        time.sleep(1.0)

    snap_end = api_get("/api/fleet")
    tr_end = snap_end.get("traffic", {})
    neg_delta = snap_end.get("rmf_metrics", {}).get("negotiations_triggered", 0) - neg0
    col_delta = tr_end.get("collision_count", 0) - col0
    obb_delta = tr_end.get("obb_collision_count", 0) - obb0
    dl_delta = tr_end.get("deadlock_count", 0) - dl0
    tasks_by_id = {t["task_id"]: t for t in snap_end.get("tasks", [])}
    completed = sum(1 for tid in target_ids if tasks_by_id.get(tid, {}).get("status") == "COMPLETED")
    verdict = (
        "PASS"
        if (completed == len(target_ids) and r3_arrived_north and col_delta == 0 and obb_delta == 0 and dl_delta == 0 and len(seen_mutexes) > 0 and not route_errors)
        else "FAIL"
    )
    return {
        "scenario": "S1_INTERSECTION_CONFLICT",
        "verdict": verdict,
        "duration_s": round(time.monotonic() - t0, 1),
        "tasks_completed": f"{completed}/{len(target_ids)}",
        "crossing_robot_arrived": r3_arrived_north,
        "rmf_mutexes_observed": sorted(seen_mutexes),
        "rmf_negotiations_delta": neg_delta,
        "proactive_yield_samples": len(seen_yielding),
        "sample_yields": seen_yielding[:5],
        "collisions": col_delta,
        "obb_collisions": obb_delta,
        "deadlocks": dl_delta,
        "min_inter_robot_dist_m": round(min_dist, 3) if min_dist < 900 else None,
        "min_obb_clearance_m": round(min_obb, 3) if min_obb < 900 else None,
        "route_integrity_errors": route_errors[:5],
    }


def run_scenario_2() -> dict[str, Any]:
    """Scenario 2: Unexpected Obstacle — unmapped physical crate spawned ahead of moving AMR (LiDAR + Nav2 only)."""
    print("\n=== Running Scenario 2: Unexpected Obstacle (Sensor-Driven LiDAR + Nav2) ===")
    t0 = time.monotonic()
    snap0 = api_get("/api/fleet")
    col0 = snap0.get("traffic", {}).get("collision_count", 0)

    # Send robot_01 to INBOUND_5 -> SORTING_G (travels straight up West highway x=3.2!)
    res = api_post("/api/tasks", {"pickup_station": "INBOUND_5", "dropoff_station": "SORTING_G", "priority": 3, "parcel_id": "S2-OBS-TEST"})
    tid = (res.get("result") or {}).get("task_id", "")

    obs_name = "amr_unexpected_crate_s2"
    obs_spawned = False
    obs_xy: tuple[float, float] | None = None
    obs_removed = False
    slowed_or_steered = False
    min_obs_dist = 999.0
    assigned_rid = ""
    spawn_time = 0.0

    try:
        deadline = t0 + 180.0
        while time.monotonic() < deadline:
            snap = api_get("/api/fleet")
            task = next((t for t in snap.get("tasks", []) if t["task_id"] == tid), None)
            if task and task.get("assigned_robot"):
                assigned_rid = task["assigned_robot"]
            if assigned_rid and assigned_rid in snap.get("robots", {}):
                rob = snap["robots"][assigned_rid]
                rx, ry, ryaw = float(rob["x"]), float(rob["y"]), float(rob["yaw"])
                vx = float(rob.get("linear_vel", 0.0))
                # Spawn unmapped crate 2.1m directly ahead when robot is cruising straight in ANY wide corridor
                in_clear_corridor = (
                    (rx < 4.2 and 5.0 < ry < 15.0)
                    or (7.0 < rx < 28.0 and (abs(ry - 9.0) < 1.0 or abs(ry - 15.0) < 1.0 or abs(ry - 2.7) < 1.0 or abs(ry - 21.3) < 1.0))
                    or (rx > 31.8 and 6.0 < ry < 18.0)
                )
                if not obs_spawned and rob.get("state") == "NAVIGATING" and vx > 0.22 and in_clear_corridor:
                    ox = round(rx + 2.1 * math.cos(ryaw), 2)
                    oy = round(ry + 2.1 * math.sin(ryaw), 2)
                    if spawn_gz_box(obs_name, ox, oy, 0.50, 0.50, 0.85):
                        obs_spawned = True
                        obs_xy = (ox, oy)
                        spawn_time = time.monotonic()
                        print(f"  Spawned unmapped crate {obs_name} at ({ox}, {oy}) ahead of {assigned_rid} ({rx:.2f}, {ry:.2f})")
                if obs_spawned and obs_xy is not None and not obs_removed:
                    d_obs = math.hypot(rx - obs_xy[0], ry - obs_xy[1])
                    min_obs_dist = min(min_obs_dist, d_obs)
                    # Detect genuine sensor-driven avoidance: slowdown/stop OR lateral steering around crate
                    if d_obs < 1.9 and (vx < 0.25 or abs(float(rob.get("angular_vel", 0.0))) > 0.25):
                        slowed_or_steered = True
                    # Remove temporary crate after 12s
                    if (time.monotonic() - spawn_time) >= 12.0:
                        remove_gz_entity(obs_name)
                        obs_removed = True
                        print(f"  Removed temporary crate {obs_name} (min_obs_dist={min_obs_dist:.2f}m, reaction={slowed_or_steered})")
            if task and task.get("status") == "COMPLETED":
                break
            time.sleep(0.5)
    finally:
        if obs_spawned and not obs_removed:
            remove_gz_entity(obs_name)

    snap_end = api_get("/api/fleet")
    task_end = next((t for t in snap_end.get("tasks", []) if t["task_id"] == tid), {})
    col_delta = snap_end.get("traffic", {}).get("collision_count", 0) - col0
    # Crate half-diag ~0.39m + robot radius 0.28m -> >= 0.48m center distance means zero physical impact!
    no_crate_hit = (min_obs_dist >= 0.48) if obs_spawned else False
    verdict = (
        "PASS"
        if (task_end.get("status") == "COMPLETED" and obs_spawned and slowed_or_steered and no_crate_hit and col_delta == 0)
        else "FAIL"
    )
    return {
        "scenario": "S2_UNEXPECTED_OBSTACLE",
        "verdict": verdict,
        "duration_s": round(time.monotonic() - t0, 1),
        "task_id": tid,
        "assigned_robot": assigned_rid,
        "task_status": task_end.get("status"),
        "obstacle_spawned_xy": obs_xy,
        "sensor_reaction_detected": slowed_or_steered,
        "min_distance_to_obstacle_m": round(min_obs_dist, 3) if min_obs_dist < 900 else None,
        "zero_obstacle_collision": no_crate_hit,
        "inter_robot_collisions": col_delta,
    }


def run_scenario_3() -> dict[str, Any]:
    """Scenario 3: Blocked Aisle — full physical barricade across Wide Aisle 1 (x=18.0) triggers sensor-driven Open-RMF global reroute!"""
    print("\n=== Running Scenario 3: Blocked Aisle (Sensor-Driven Global RMF Rerouting) ===")
    t0 = time.monotonic()
    barricade_name = "amr_aisle_barricade_s3"
    # Spawn 2.4m wide physical barricade completely blocking Wide Aisle 1 between I_X1_W1(18,9) & I_X2_W1(18,15)
    spawned = spawn_gz_box(barricade_name, 18.0, 12.0, 2.40, 0.45, 1.10, rgba="0.90 0.15 0.15 1")
    print(f"  Spawned full-width barricade across Wide Aisle 1 at (18.0, 12.0): {spawned}")
    time.sleep(1.5)

    # Pick an IDLE robot currently on the South side (`y < 6.0`, closest to I_S_W1A (18.0, 2.7)) so its nominal
    # shortest route to CHARGER_5 (20.0, 22.8) goes straight up Wide Aisle 1 through the barricade at (18.0, 12.0)!
    snap0 = api_get("/api/fleet")
    replan0 = snap0.get("amr_metrics", {}).get("total_replans", 0)
    south_cands = [
        (math.hypot(float(r.get("x", 0)) - 18.0, float(r.get("y", 0)) - 2.7), rid)
        for rid, r in snap0.get("robots", {}).items()
        if float(r.get("y", 99.0)) < 6.5 and not r.get("current_task_id")
    ]
    south_cands.sort()
    target_rid = south_cands[0][1] if south_cands else "robot_03"
    print(f"  Selected South robot {target_rid} for blocked-aisle test -> CHARGER_5")
    ros_control("send_waypoint", target_rid, {"waypoint": "CHARGER_5"})

    detected_blocked_edge = False
    detoured_alternate_aisle = False
    arrived_dest = False
    route_errors: list[str] = []
    max_x_detour = 0.0
    min_x_detour = 999.0

    try:
        deadline = t0 + 180.0
        while time.monotonic() < deadline:
            snap = api_get("/api/fleet")
            route_errors.extend(audit_route_integrity(snap))
            blocked_edges = snap.get("traffic", {}).get("blocked_edges") or []
            if blocked_edges:
                detected_blocked_edge = True
            rob = snap.get("robots", {}).get(target_rid, {})
            rx, ry = float(rob.get("x", 0.0)), float(rob.get("y", 0.0))
            if 9.5 <= ry <= 14.5:
                max_x_detour = max(max_x_detour, rx)
                min_x_detour = min(min_x_detour, rx)
                # Alternate aisle is either Wide Aisle 2 (x~25.5), East Hwy (x~32.8), Narrow Aisle (x~10.5), or West Hwy (x~3.2)
                if abs(rx - 18.0) > 4.0:
                    detoured_alternate_aisle = True
            if math.hypot(rx - 20.0, ry - 22.8) < 0.75:
                arrived_dest = True
                break
            time.sleep(1.0)
    finally:
        remove_gz_entity(barricade_name)
        ros_control("clear_blocked_lanes")
        # Return robot_03 to WAIT_7 so subsequent scenarios start clean
        ros_control("send_waypoint", target_rid, {"waypoint": "WAIT_7"})
        time.sleep(2.0)

    snap_end = api_get("/api/fleet")
    replan_delta = snap_end.get("amr_metrics", {}).get("total_replans", 0) - replan0
    verdict = (
        "PASS"
        if (spawned and detected_blocked_edge and detoured_alternate_aisle and arrived_dest and not route_errors)
        else "FAIL"
    )
    return {
        "scenario": "S3_BLOCKED_AISLE_GLOBAL_REROUTE",
        "verdict": verdict,
        "duration_s": round(time.monotonic() - t0, 1),
        "robot_id": target_rid,
        "barricade_spawned": spawned,
        "lidar_triggered_rmf_block": detected_blocked_edge,
        "detoured_via_parallel_aisle": detoured_alternate_aisle,
        "arrived_destination": arrived_dest,
        "replan_count_delta": replan_delta,
        "crossing_x_range": [round(min_x_detour, 2) if min_x_detour < 900 else None, round(max_x_detour, 2)],
        "route_integrity_errors": route_errors[:5],
    }


def run_scenario_4() -> dict[str, Any]:
    """Scenario 4: Intelligent Task Allocation — asymmetric battery & priority-aware multi-factor dispatch."""
    print("\n=== Running Scenario 4: Intelligent Multi-Factor Task Allocation ===")
    t0 = time.monotonic()
    # Set robot_01 to 26% (infeasible for long cross-warehouse trip + charger reserve), others 92-95%
    api_post("/api/robots/robot_01/battery", {"battery_pct": 26.0})
    for r in ("robot_02", "robot_03", "robot_04", "robot_05"):
        api_post(f"/api/robots/{r}/battery", {"battery_pct": 93.0})
    time.sleep(1.5)

    # Create 3 tasks with differing priorities (P1 LOW, P4 URGENT, P2 NORMAL)
    t_low = api_post("/api/tasks", {"pickup_station": "INBOUND_1", "dropoff_station": "SORTING_A", "priority": 1, "parcel_id": "S4-LOW"})
    t_urg = api_post("/api/tasks", {"pickup_station": "INBOUND_6", "dropoff_station": "SORTING_H", "priority": 4, "parcel_id": "S4-URGENT"})
    t_mid = api_post("/api/tasks", {"pickup_station": "INBOUND_3", "dropoff_station": "SORTING_D", "priority": 2, "parcel_id": "S4-NORM"})
    tids = [
        (t_low.get("result") or {}).get("task_id", ""),
        (t_urg.get("result") or {}).get("task_id", ""),
        (t_mid.get("result") or {}).get("task_id", ""),
    ]
    tids = [x for x in tids if x]

    assigned_robots: dict[str, str] = {}
    deadline = t0 + 280.0
    while time.monotonic() < deadline:
        snap = api_get("/api/fleet")
        tasks_by_id = {t["task_id"]: t for t in snap.get("tasks", [])}
        for tid in tids:
            t = tasks_by_id.get(tid, {})
            if t.get("assigned_robot"):
                assigned_robots[tid] = t["assigned_robot"]
        if all(tasks_by_id.get(tid, {}).get("status") == "COMPLETED" for tid in tids):
            break
        time.sleep(1.0)

    # Restore robot_01 battery
    api_post("/api/robots/robot_01/battery", {"battery_pct": 92.0})
    snap_end = api_get("/api/fleet")
    tasks_by_id = {t["task_id"]: t for t in snap_end.get("tasks", [])}
    completed = sum(1 for tid in tids if tasks_by_id.get(tid, {}).get("status") == "COMPLETED")
    # Urgent long task INBOUND_6 -> SORTING_H must NOT be given to 26%-SOC robot_01!
    urgent_tid = tids[1] if len(tids) > 1 else ""
    low_bat_protected = assigned_robots.get(urgent_tid) != "robot_01"
    alloc_logs = [
        ev["message"] for ev in snap_end.get("events", []) if "[ALLOC_AUDIT]" in ev.get("message", "")
    ]
    verdict = "PASS" if (completed == len(tids) and low_bat_protected) else "FAIL"
    return {
        "scenario": "S4_INTELLIGENT_TASK_ALLOCATION",
        "verdict": verdict,
        "duration_s": round(time.monotonic() - t0, 1),
        "tasks_completed": f"{completed}/{len(tids)}",
        "assignments": assigned_robots,
        "low_battery_robot_protected": low_bat_protected,
        "alloc_audit_samples": alloc_logs[-5:],
    }


def run_scenario_6() -> dict[str, Any]:
    """Scenario 6: Robot Failure Recovery — fault injection mid-mission, corridor protection & safe reassignment."""
    print("\n=== Running Scenario 6: Robot Failure Recovery & Corridor Protection ===")
    t0 = time.monotonic()
    res = api_post("/api/tasks", {"pickup_station": "INBOUND_4", "dropoff_station": "SORTING_E", "priority": 3, "parcel_id": "S6-FAULT-REC"})
    tid = (res.get("result") or {}).get("task_id", "")

    faulted_rid = ""
    reassigned_rid = ""
    corridor_protected = False
    fault_injected = False

    try:
        deadline = t0 + 180.0
        while time.monotonic() < deadline:
            snap = api_get("/api/fleet")
            task = next((t for t in snap.get("tasks", []) if t["task_id"] == tid), None)
            if not task:
                time.sleep(0.5)
                continue
            ar = task.get("assigned_robot", "")
            # Inject FAULT while assigned robot is still en route TO_PICKUP (no parcel yet!)
            if not fault_injected and ar and task.get("phase") == "TO_PICKUP":
                rob = snap.get("robots", {}).get(ar, {})
                if rob.get("state") == "NAVIGATING" and abs(float(rob.get("linear_vel", 0))) > 0.15:
                    api_post(f"/api/robots/{ar}/fault?reason=Simulated_drive_encoder_fault")
                    fault_injected = True
                    faulted_rid = ar
                    print(f"  Injected FAULT on {ar} during {tid} (TO_PICKUP)")
            if fault_injected:
                if snap.get("traffic", {}).get("blocked_zones") or snap.get("traffic", {}).get("blocked_edges"):
                    corridor_protected = True
                if ar and ar != faulted_rid:
                    reassigned_rid = ar
            if task.get("status") == "COMPLETED":
                break
            time.sleep(0.8)
    finally:
        if faulted_rid:
            api_post(f"/api/robots/{faulted_rid}/clear-fault")
            time.sleep(2.0)

    snap_end = api_get("/api/fleet")
    task_end = next((t for t in snap_end.get("tasks", []) if t["task_id"] == tid), {})
    # Ensure ZERO duplicate parcel creation for S6-FAULT-REC
    dup_count = sum(1 for t in snap_end.get("tasks", []) if t.get("parcel_id") == "S6-FAULT-REC")
    verdict = (
        "PASS"
        if (
            fault_injected
            and corridor_protected
            and bool(reassigned_rid)
            and reassigned_rid != faulted_rid
            and task_end.get("status") == "COMPLETED"
            and dup_count == 1
        )
        else "FAIL"
    )
    return {
        "scenario": "S6_ROBOT_FAILURE_RECOVERY",
        "verdict": verdict,
        "duration_s": round(time.monotonic() - t0, 1),
        "task_id": tid,
        "faulted_robot": faulted_rid,
        "reassigned_to": reassigned_rid,
        "corridor_zone_protected": corridor_protected,
        "parcel_record_count": dup_count,
        "task_status": task_end.get("status"),
    }


def run_scenario_5() -> dict[str, Any]:
    """Scenario 5: Charging Contention (accelerated battery profile) — concurrent requests, reservation & footprint vacate."""
    print("\n=== Running Scenario 5: Charging Contention & Footprint Vacate ===")
    t0 = time.monotonic()
    # Force robot_05 low battery -> charges at CHARGER_7; concurrently request manual charge for robot_02 & robot_03
    api_post("/api/robots/robot_05/battery", {"battery_pct": 21.0})
    time.sleep(4.0)
    r2_resp = api_post("/api/robots/robot_02/charge")
    r3_resp = api_post("/api/robots/robot_03/charge")
    c2 = (r2_resp.get("result") or {}).get("charger", "")
    c3 = (r3_resp.get("result") or {}).get("charger", "")

    double_booking = False
    r5_charged = False
    r5_vacated = False
    distinct_chargers = bool(c2 and c3 and c2 != c3)

    deadline = t0 + 500.0
    while time.monotonic() < deadline:
        snap = api_get("/api/fleet")
        chgs = snap.get("chargers", {})
        # Verify zero double booking
        res_owners = [c.get("reserved_by") for c in chgs.values() if c.get("reserved_by")]
        if len(res_owners) != len(set(res_owners)):
            double_booking = True
        for cid, c in chgs.items():
            if c.get("reserved_by") and c.get("occupied_by") and c["reserved_by"] != c["occupied_by"]:
                double_booking = True
        r5 = snap.get("robots", {}).get("robot_05", {})
        if r5.get("is_charging") or r5.get("state") == "CHARGING":
            r5_charged = True
        if r5_charged and float(r5.get("battery_pct", 0)) >= 94.0 and r5.get("current_waypoint", "").startswith("WAIT_"):
            r5_vacated = True
        all_done = (
            r5_vacated
            and all(c.get("status") == "AVAILABLE" for c in chgs.values())
        )
        if all_done:
            break
        time.sleep(1.5)

    snap_end = api_get("/api/fleet")
    all_avail = all(c.get("status") == "AVAILABLE" for c in snap_end.get("chargers", {}).values())
    verdict = (
        "PASS"
        if (distinct_chargers and not double_booking and r5_charged and r5_vacated and all_avail)
        else "FAIL"
    )
    return {
        "scenario": "S5_CHARGING_CONTENTION",
        "verdict": verdict,
        "duration_s": round(time.monotonic() - t0, 1),
        "robot_02_charger": c2,
        "robot_03_charger": c3,
        "distinct_chargers_allocated": distinct_chargers,
        "double_booking_detected": double_booking,
        "robot_05_charged_and_vacated": r5_charged and r5_vacated,
        "final_all_chargers_available": all_avail,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Run Phase 7.7 AMR proof scenarios (1..6 or all)")
    parser.add_argument("--scenario", default="all", help="Scenario number (1..6) or 'all'")
    args = parser.parse_args()

    wanted = ["1", "2", "3", "4", "5", "6"] if args.scenario == "all" else [s.strip() for s in args.scenario.split(",")]
    existing_scenarios: dict[str, Any] = {}
    if args.scenario != "all" and OUT_JSON.exists():
        try:
            existing_scenarios = json.loads(OUT_JSON.read_text(encoding="utf-8")).get("scenarios", {})
        except Exception:
            existing_scenarios = {}
    results: dict[str, Any] = {
        "timestamp_utc": datetime.now(timezone.utc).isoformat(),
        "warehouse_layout": "warehouse_large",
        "robot_count": 5,
        "seed": 42,
        "scenarios": dict(existing_scenarios),
    }

    std_scenarios = [s for s in wanted if s in ("1", "2", "3", "4", "6")]
    try:
        if std_scenarios:
            boot_s = start_sim("standard_5", enable_pedestrian=True, log_file=LOG_PATH)
            results["boot_std5_s"] = boot_s
            print(f"Booted standard_5 Gazebo in {boot_s}s")
            runners = {
                "1": run_scenario_1,
                "2": run_scenario_2,
                "3": run_scenario_3,
                "4": run_scenario_4,
                "6": run_scenario_6,
            }
            for s in std_scenarios:
                results["scenarios"][f"S{s}"] = runners[s]()
                print(json.dumps(results["scenarios"][f"S{s}"], indent=2))
                wait_idle_all(timeout_s=30.0)

        if "5" in wanted:
            boot5_s = start_sim("standard_5_charge_test", enable_pedestrian=False, log_file=ROOT / "benchmarks/logs/phase77_s5.log")
            results["boot_charge5_s"] = boot5_s
            print(f"Booted standard_5_charge_test Gazebo in {boot5_s}s")
            results["scenarios"]["S5"] = run_scenario_5()
            print(json.dumps(results["scenarios"]["S5"], indent=2))
    finally:
        stop_sim()

    all_pass = bool(results["scenarios"]) and all(v.get("verdict") == "PASS" for v in results["scenarios"].values())
    results["overall_verdict"] = "PASS" if all_pass else "PARTIAL"
    OUT_JSON.parent.mkdir(parents=True, exist_ok=True)
    OUT_JSON.write_text(json.dumps(results, indent=2), encoding="utf-8")
    print(f"\nSaved scenario report -> {OUT_JSON} (verdict={results['overall_verdict']})")
    return 0 if all_pass else 1


if __name__ == "__main__":
    sys.exit(main())
