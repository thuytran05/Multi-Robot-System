#!/usr/bin/env python3
"""
Phase 7.9 — Simplified Nav2-Native Multi-Robot Validation Suite (Tests A–E).

Fast, focused validation (~10–14 min) testing ONLY the new Nav2-native architecture:
  - Test A: Pure Native Nav2 (NavFn A* + MPPI, ZERO Open-RMF nodes/topics, ZERO CorridorGraphPlanner)
  - Test B: Active Obstacle Avoidance (unmapped physical crate -> MPPI swerve / NavFn replan, 0 collisions)
  - Test C: Multi-Robot Conflict (two robots crossing paths -> pass/yield without collision or deadlock)
  - Test D: RMF-Free Task & Station Management (direct dispatch, charger reservation, straight docking, direct task continuation)
  - Test E: Single Final E2E 5-Robot, 5-Task Integration Test (CPU, RAM, RTF, dockings, collisions, deadlocks)

Mandatory Section 9 Auto-Stop Policy:
  - Always runs `gazebo_gui.sh stop` and `make stop-sim` in `finally:` (on PASS, FAIL, timeout, exception,
    SIGINT, or SIGTERM) and verifies zero lingering Gazebo/Nav2 simulation processes remain, unless
    `KEEP_RUNNING=1` is explicitly set by the user.
"""

from __future__ import annotations

import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import urllib.request

ROOT = Path(__file__).resolve().parent.parent
API = "http://127.0.0.1:18080"
OUT_JSON = ROOT / "benchmarks/results/phase79_validation.json"
ROS_CONTAINER = "warehouse_amr_ros"


def http_get(path: str, timeout: float = 5.0) -> dict | None:
    try:
        with urllib.request.urlopen(f"{API}{path}", timeout=timeout) as r:
            return json.loads(r.read().decode("utf-8"))
    except Exception:
        return None


def http_post(path: str, body: dict | None = None, timeout: float = 8.0) -> dict | None:
    data = json.dumps(body or {}).encode("utf-8")
    req = urllib.request.Request(
        f"{API}{path}", data=data, headers={"Content-Type": "application/json"}, method="POST"
    )
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.loads(r.read().decode("utf-8"))
    except Exception as exc:
        return {"success": False, "message": str(exc)}


def ros_exec(cmd: str, timeout: float = 45.0) -> subprocess.CompletedProcess:
    full = f"source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && {cmd}"
    return subprocess.run(
        ["docker", "exec", ROS_CONTAINER, "bash", "-c", full],
        capture_output=True,
        text=True,
        timeout=timeout,
    )


def send_waypoint_srv(robot_id: str, waypoint: str) -> bool:
    raw = json.dumps({"waypoint": waypoint}).replace('"', '\\"')
    p = ros_exec(
        f'ros2 service call /fleet/control amr_interfaces/srv/FleetControl '
        f'"{{command: \'send_waypoint\', target_id: \'{robot_id}\', payload_json: \'{raw}\'}}"',
        timeout=15.0,
    )
    return p.returncode == 0 and "success=True" in p.stdout


def spawn_box(name: str, x: float, y: float, sx: float, sy: float, sz: float = 0.85) -> bool:
    sdf = (
        f"<?xml version='1.0'?><sdf version='1.9'><model name='{name}'><static>true</static>"
        f"<link name='link'><collision name='c'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry></collision>"
        f"<visual name='v'><geometry><box><size>{sx} {sy} {sz}</size></box></geometry>"
        f"<material><ambient>0.9 0.25 0.1 1</ambient><diffuse>0.9 0.25 0.1 1</diffuse></material></visual>"
        f"</link></model></sdf>"
    )
    path = f"/tmp/{name}.sdf"
    ros_exec(f"cat <<'EOF' > {path}\n{sdf}\nEOF", timeout=10.0)
    p = ros_exec(
        f"ros2 run ros_gz_sim create -world automated_sorting_warehouse_large "
        f"-file {path} -name {name} -x {x:.3f} -y {y:.3f} -z {sz/2:.3f}",
        timeout=20.0,
    )
    return p.returncode == 0


def remove_entity(name: str) -> None:
    ros_exec(
        f"gz service -s /world/automated_sorting_warehouse_large/remove "
        f"--reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 3000 "
        f"--req \"name: '{name}', type: MODEL\"",
        timeout=12.0,
    )


def count_sim_processes() -> int:
    p = subprocess.run(
        [
            "docker",
            "exec",
            ROS_CONTAINER,
            "bash",
            "-c",
            "ps -eo args | grep -E 'gz sim|controller_server|planner_server|fleet_adapter_node|robot_agent_node|amcl' | grep -v grep | wc -l",
        ],
        capture_output=True,
        text=True,
        timeout=15.0,
    )
    try:
        return int(p.stdout.strip())
    except Exception:
        return -1


def cleanup_simulation() -> int:
    if os.environ.get("KEEP_RUNNING", "0") == "1":
        print("\n[CLEANUP] KEEP_RUNNING=1 set -> keeping simulation running as explicitly requested.")
        return count_sim_processes()
    print("\n[CLEANUP] Stopping Gazebo GUI (if open) and simulation (`make stop-sim`)...")
    subprocess.run(["bash", "scripts/gazebo_gui.sh", "stop"], cwd=ROOT, check=False)
    subprocess.run(["make", "stop-sim"], cwd=ROOT, check=False)
    time.sleep(2.0)
    rem = count_sim_processes()
    print(f"[CLEANUP] Verified remaining simulation processes inside {ROS_CONTAINER}: {rem}")
    return rem


def restart_sim_clean() -> float:
    t0 = time.monotonic()
    subprocess.run(["make", "reset-sim"], cwd=ROOT, check=True)
    deadline = time.monotonic() + 75.0
    while time.monotonic() < deadline:
        fl = http_get("/api/fleet")
        if fl and fl.get("simulation_live") and not fl.get("rmf_enabled"):
            st = float(fl.get("sim_time_s") or 0.0)
            robs = fl.get("robots", {})
            tasks = fl.get("tasks", [])
            if (
                2.0 <= st <= 45.0
                and len(robs) == 5
                and len(tasks) == 0
                and all(r.get("localization_ok") for r in robs.values())
            ):
                time.sleep(2.5)
                return round(time.monotonic() - t0, 1)
        time.sleep(1.5)
    raise RuntimeError("Nav2-native 5-robot simulation did not become ready within 75s")


def run_test_a_native_nav2() -> dict:
    print("\n=== Test A: Pure Native Nav2 (NavFn A* + MPPI, ZERO Open-RMF / ZERO CorridorGraphPlanner) ===")
    nodes_out = ros_exec("ros2 node list", timeout=15.0).stdout.splitlines()
    topics_out = ros_exec("ros2 topic list", timeout=15.0).stdout.splitlines()
    rmf_nodes = [n.strip() for n in nodes_out if "rmf" in n.lower() or "mutex_group" in n.lower()]
    rmf_topics = [t.strip() for t in topics_out if t.strip().startswith("/rmf_") or "corridor_constraints" in t or "corridor_plan_meta" in t]

    planner_param = ros_exec("ros2 param get /robot_01/planner_server GridBased.plugin", timeout=15.0).stdout.strip()
    ctrl_param = ros_exec("ros2 param get /robot_01/controller_server FollowPath.plugin", timeout=15.0).stdout.strip()
    navfn_ok = "NavfnPlanner" in planner_param
    mppi_ok = "MPPIController" in ctrl_param

    ok_wp = send_waypoint_srv("robot_01", "CHARGER_1")
    t0 = time.monotonic()
    arrived = False
    plan_samples = 0
    local_traj_samples = 0
    while time.monotonic() - t0 < 95.0:
        fl = http_get("/api/fleet")
        if fl:
            r1 = fl.get("robots", {}).get("robot_01", {})
            if len(r1.get("nav2_path") or []) >= 2:
                plan_samples += 1
            if len(r1.get("nav2_local_path") or []) >= 2:
                local_traj_samples += 1
            dist = math.hypot(float(r1.get("x", 0.0)) - 8.0, float(r1.get("y", 0.0)) - 22.8)
            if dist <= 0.15 and r1.get("state") in ("IDLE", "DOCKED"):
                arrived = True
                break
        time.sleep(0.5)

    fl_end = http_get("/api/fleet") or {}
    r1_end = fl_end.get("robots", {}).get("robot_01", {})
    verdict = (
        "PASS"
        if (
            len(rmf_nodes) == 0
            and len(rmf_topics) == 0
            and navfn_ok
            and mppi_ok
            and ok_wp
            and arrived
            and plan_samples >= 3
        )
        else "FAIL"
    )
    print(
        f"  -> Test A Verdict: {verdict} | rmf_nodes={len(rmf_nodes)} rmf_topics={len(rmf_topics)} "
        f"navfn={navfn_ok} mppi={mppi_ok} arrived={arrived} plans={plan_samples} local_traj={local_traj_samples} "
        f"elapsed={time.monotonic()-t0:.1f}s"
    )
    return {
        "verdict": verdict,
        "rmf_nodes_found": rmf_nodes,
        "rmf_topics_found": rmf_topics,
        "planner_plugin": planner_param,
        "controller_plugin": ctrl_param,
        "goal_dispatched": ok_wp,
        "arrived_charger_1": arrived,
        "final_pose": [r1_end.get("x"), r1_end.get("y"), r1_end.get("yaw")],
        "nav2_plan_samples": plan_samples,
        "mppi_local_traj_samples": local_traj_samples,
        "duration_s": round(time.monotonic() - t0, 1),
    }


def run_test_b_obstacle_avoidance() -> dict:
    print("\n=== Test B: Active Obstacle Avoidance (Unmapped Crate -> MPPI Swerve / NavFn Replan) ===")
    obs_name = "p79_test_crate"
    # Spawn crate directly on the natural NavFn path of robot_04 (24.0, 1.2) -> CHARGER_3 (28.0, 22.8)
    # inside Wide Aisle 2 (x=25.5, y=11.8, width=2.6m -> plenty of room to swerve!)
    obs_x, obs_y = 25.5, 11.8
    spawn_box(obs_name, obs_x, obs_y, 0.42, 0.42, 0.85)
    time.sleep(1.5)

    fl0 = http_get("/api/fleet") or {}
    col_start = int(fl0.get("traffic", {}).get("collision_count", 0))
    ok_wp = send_waypoint_srv("robot_04", "CHARGER_3")

    t0 = time.monotonic()
    min_obs_dist = 99.0
    max_lat_swerve = 0.0
    reached = False
    local_traj_samples = 0
    try:
        while time.monotonic() - t0 < 105.0:
            fl = http_get("/api/fleet")
            if fl:
                r4 = fl.get("robots", {}).get("robot_04", {})
                rx, ry = float(r4.get("x", 0.0)), float(r4.get("y", 0.0))
                d_obs = math.hypot(rx - obs_x, ry - obs_y)
                min_obs_dist = min(min_obs_dist, d_obs)
                if 9.5 <= ry <= 14.5:
                    max_lat_swerve = max(max_lat_swerve, abs(rx - obs_x))
                if len(r4.get("nav2_local_path") or []) >= 2:
                    local_traj_samples += 1
                if math.hypot(rx - 28.0, ry - 22.8) <= 0.18 and r4.get("state") in ("IDLE", "DOCKED"):
                    reached = True
                    break
            time.sleep(0.35)
    finally:
        remove_entity(obs_name)

    fl_end = http_get("/api/fleet") or {}
    new_col = max(0, int(fl_end.get("traffic", {}).get("collision_count", col_start)) - col_start)
    verdict = "PASS" if (ok_wp and reached and new_col == 0 and min_obs_dist >= 0.42) else "FAIL"
    print(
        f"  -> Test B Verdict: {verdict} | reached={reached} min_obs_dist={min_obs_dist:.3f}m "
        f"max_swerve={max_lat_swerve:.3f}m new_col={new_col} local_traj={local_traj_samples} "
        f"elapsed={time.monotonic()-t0:.1f}s"
    )
    return {
        "verdict": verdict,
        "obstacle_xy": [obs_x, obs_y],
        "reached_charger_3": reached,
        "min_obs_dist_m": round(min_obs_dist, 3),
        "max_lateral_swerve_m": round(max_lat_swerve, 3),
        "new_collisions": new_col,
        "mppi_local_traj_samples": local_traj_samples,
        "duration_s": round(time.monotonic() - t0, 1),
    }


def run_test_c_multi_robot_conflict() -> dict:
    print("\n=== Test C: Multi-Robot Conflict (Two Robots Crossing Center Corridors Simultaneously) ===")
    fl0 = http_get("/api/fleet") or {}
    col_start = int(fl0.get("traffic", {}).get("collision_count", 0))
    dl_start = int(fl0.get("traffic", {}).get("deadlock_count", 0))

    # Send robot_02 (South-West x=12) -> SORTING_G (East y=18.0) and
    # robot_05 (South-East x=30) -> INBOUND_5 (West y=16.5) simultaneously so paths intersect!
    ok2 = send_waypoint_srv("robot_02", "SORTING_G")
    ok5 = send_waypoint_srv("robot_05", "INBOUND_5")

    t0 = time.monotonic()
    r2_done = False
    r5_done = False
    min_pair_dist = 99.0
    while time.monotonic() - t0 < 120.0:
        fl = http_get("/api/fleet")
        if fl:
            robs = fl.get("robots", {})
            r2 = robs.get("robot_02", {})
            r5 = robs.get("robot_05", {})
            d25 = math.hypot(float(r2.get("x", 0.0)) - float(r5.get("x", 0.0)), float(r2.get("y", 0.0)) - float(r5.get("y", 0.0)))
            min_pair_dist = min(min_pair_dist, d25)
            if math.hypot(float(r2.get("x", 0.0)) - 34.5, float(r2.get("y", 0.0)) - 18.0) <= 0.18 and r2.get("state") in ("IDLE", "DOCKED"):
                r2_done = True
            if math.hypot(float(r5.get("x", 0.0)) - 1.5, float(r5.get("y", 0.0)) - 16.5) <= 0.18 and r5.get("state") in ("IDLE", "DOCKED"):
                r5_done = True
            if r2_done and r5_done:
                break
        time.sleep(0.4)

    fl_end = http_get("/api/fleet") or {}
    new_col = max(0, int(fl_end.get("traffic", {}).get("collision_count", col_start)) - col_start)
    new_dl = max(0, int(fl_end.get("traffic", {}).get("deadlock_count", dl_start)) - dl_start)
    min_obb = fl_end.get("traffic", {}).get("min_obb_clearance_m")
    verdict = "PASS" if (ok2 and ok5 and r2_done and r5_done and new_col == 0 and new_dl == 0) else "FAIL"
    print(
        f"  -> Test C Verdict: {verdict} | r2_done={r2_done} r5_done={r5_done} "
        f"min_pair_dist={min_pair_dist:.3f}m min_obb={min_obb} col={new_col} dl={new_dl} "
        f"elapsed={time.monotonic()-t0:.1f}s"
    )
    return {
        "verdict": verdict,
        "robot_02_arrived": r2_done,
        "robot_05_arrived": r5_done,
        "min_pair_dist_m": round(min_pair_dist, 3),
        "min_obb_clearance_m": min_obb,
        "new_collisions": new_col,
        "new_deadlocks": new_dl,
        "duration_s": round(time.monotonic() - t0, 1),
    }


def run_test_d_task_charging_and_continuation() -> dict:
    print("\n=== Test D: RMF-Free Task Dispatch, Charging Reservation, Straight Docking & Direct Continuation ===")
    # Pause robot_01 and robot_04 so robot_03 handles 2 consecutive orders cleanly
    # while robot_05 & robot_02 test atomic RMF-free charger allocation (zero double-booking)!
    for rid in ("robot_01", "robot_04"):
        http_post(f"/api/robots/{rid}/stop", {"reason": "Test D isolation"})
    time.sleep(1.0)

    # 1. Set battery to 50% on robot_05 & robot_02 so they stay charging cleanly while robot_03
    #    handles both sequential orders, and verify atomic allocation of 2 DISTINCT chargers!
    http_post("/api/robots/robot_05/battery", {"battery_pct": 50.0})
    http_post("/api/robots/robot_02/battery", {"battery_pct": 50.0})
    time.sleep(0.5)
    chg5_res = http_post("/api/robots/robot_05/charge", {})
    chg5_ok = bool((chg5_res or {}).get("success"))
    chg5 = str(((chg5_res or {}).get("result") or {}).get("charger", ""))

    chg2_res = http_post("/api/robots/robot_02/charge", {})
    chg2_ok = bool((chg2_res or {}).get("success"))
    chg2 = str(((chg2_res or {}).get("result") or {}).get("charger", ""))

    # 2. Create 2 sequential orders so robot_03 performs Direct Task Continuation (SORTING_A -> INBOUND_2, NO WAIT!)
    r1 = http_post("/api/tasks", {"pickup_station": "INBOUND_1", "dropoff_station": "SORTING_A", "priority": 3, "parcel_id": "P79-CONT1"})
    r2 = http_post("/api/tasks", {"pickup_station": "INBOUND_2", "dropoff_station": "SORTING_B", "priority": 2, "parcel_id": "P79-CONT2"})
    tid1 = str((r1 or {}).get("result", {}).get("task_id", "") or (r1 or {}).get("task_id", ""))
    tid2 = str((r2 or {}).get("result", {}).get("task_id", "") or (r2 or {}).get("task_id", ""))

    t0 = time.monotonic()
    order1_done = False
    order2_done = False
    went_to_wait_between = False
    r5_charging = False
    r2_charging = False
    local_traj_samples = 0
    trace: list[str] = []

    while time.monotonic() - t0 < 360.0:
        fl = http_get("/api/fleet")
        if fl:
            robs = fl.get("robots", {})
            r3 = robs.get("robot_03", {})
            r5 = robs.get("robot_05", {})
            r2_rob = robs.get("robot_02", {})
            if len(r3.get("nav2_local_path") or []) >= 2:
                local_traj_samples += 1
            if r5.get("is_charging") or r5.get("state") == "CHARGING":
                r5_charging = True
            if r2_rob.get("is_charging") or r2_rob.get("state") == "CHARGING":
                r2_charging = True
            tmap = {t["task_id"]: t for t in fl.get("tasks", [])}
            s1 = tmap.get(tid1, {}).get("status", "")
            s2 = tmap.get(tid2, {}).get("status", "")
            if s1 == "COMPLETED" and not order1_done:
                order1_done = True
                trace.append(f"t={time.monotonic()-t0:.1f}s: {tid1} COMPLETED")
            if order1_done and not order2_done:
                dest = str(r3.get("mission_destination") or r3.get("destination_station") or "")
                if r3.get("is_vacating") or dest.startswith("WAIT_"):
                    went_to_wait_between = True
                    trace.append(f"WAIT_DETOUR:{dest}")
                elif s2 in ("ASSIGNED", "PICKING_UP", "IN_TRANSIT"):
                    tag = f"direct:{s2}:{dest}"
                    if not trace or trace[-1] != tag:
                        trace.append(tag)
            if s1 == "COMPLETED" and s2 == "COMPLETED":
                order2_done = True
                if r5_charging and r2_charging:
                    break
        time.sleep(0.5)

    for rid in ("robot_01", "robot_04"):
        http_post(f"/api/robots/{rid}/resume", {})

    fl_end = http_get("/api/fleet") or {}
    dock_recs = [d for d in fl_end.get("docking_records", []) if d.get("task_id") in (tid1, tid2)]
    all_dock_ok = bool(dock_recs) and all(bool(d.get("verified")) for d in dock_recs)
    max_rev_cross = max((float(d.get("max_reverse_cross_track_m", 0.0)) for d in dock_recs), default=0.0)
    max_rev_yaw = max((float(d.get("max_reverse_yaw_err_deg", 0.0)) for d in dock_recs), default=0.0)

    distinct_chargers = bool(chg5 and chg2 and chg5 != chg2)
    verdict = (
        "PASS"
        if (
            chg5_ok
            and chg2_ok
            and distinct_chargers
            and r5_charging
            and r2_charging
            and order1_done
            and order2_done
            and not went_to_wait_between
            and all_dock_ok
        )
        else "FAIL"
    )
    print(
        f"  -> Test D Verdict: {verdict} | chg5={chg5}({r5_charging}) chg2={chg2}({r2_charging}) "
        f"distinct={distinct_chargers} orders={order1_done and order2_done} wait_detour={went_to_wait_between} "
        f"dock={len(dock_recs)} verified={all_dock_ok} rev_cross={max_rev_cross:.3f}m rev_yaw={max_rev_yaw:.2f}deg "
        f"local_traj={local_traj_samples} elapsed={time.monotonic()-t0:.1f}s"
    )
    return {
        "verdict": verdict,
        "robot_05_charger": chg5,
        "robot_02_charger": chg2,
        "distinct_chargers_allocated": distinct_chargers,
        "robot_05_charging_verified": r5_charging,
        "robot_02_charging_verified": r2_charging,
        "task_ids": [tid1, tid2],
        "order1_completed": order1_done,
        "order2_completed": order2_done,
        "went_to_wait_between_tasks": went_to_wait_between,
        "transition_trace": trace[:12],
        "docking_records_count": len(dock_recs),
        "docking_all_verified": all_dock_ok,
        "max_reverse_cross_track_m": round(max_rev_cross, 4),
        "max_reverse_yaw_err_deg": round(max_rev_yaw, 2),
        "mppi_local_traj_samples": local_traj_samples,
        "duration_s": round(time.monotonic() - t0, 1),
    }


def run_test_e_final_e2e_5task() -> dict:
    print("\n=== Test E: Final E2E 5-Robot, 5-Task Integration Test (Pure Nav2-Native: NavFn A* + MPPI) ===")
    boot_s = restart_sim_clean()
    print(f"  Clean 5-robot Nav2-native sim ready in {boot_s}s")

    orders = [
        ("INBOUND_1", "SORTING_A", 3, "P79-01"),
        ("INBOUND_2", "SORTING_C", 2, "P79-02"),
        ("INBOUND_4", "SORTING_E", 2, "P79-03"),
        ("INBOUND_5", "SORTING_G", 3, "P79-04"),
        ("INBOUND_6", "SORTING_H", 2, "P79-05"),
    ]
    created_ids: list[str] = []
    for pu, do, pr, pid in orders:
        res = http_post("/api/tasks", {"pickup_station": pu, "dropoff_station": do, "priority": pr, "parcel_id": pid})
        tid = str((res or {}).get("result", {}).get("task_id", "") or (res or {}).get("task_id", ""))
        if tid:
            created_ids.append(tid)
    print(f"  Created 5 orders: {created_ids}")

    t_wall0 = time.monotonic()
    fl0 = http_get("/api/fleet") or {}
    t_sim0 = float(fl0.get("sim_time_s") or 0.0)
    host_cpus: list[float] = []
    proj_cpus: list[float] = []
    proj_rams: list[float] = []
    rtfs: list[float] = []
    last_log = 0.0
    final_fl = fl0

    while time.monotonic() - t_wall0 < 360.0:
        fl = http_get("/api/fleet")
        if not fl:
            time.sleep(1.5)
            continue
        final_fl = fl
        sm = fl.get("system_metrics", {})
        if sm.get("host_cpu_10s_pct") is not None:
            host_cpus.append(float(sm["host_cpu_10s_pct"]))
        if sm.get("project_cpu_10s_pct") is not None:
            proj_cpus.append(float(sm["project_cpu_10s_pct"]))
        if sm.get("project_ram_mb") is not None:
            proj_rams.append(float(sm["project_ram_mb"]))
        if sm.get("gazebo_rtf") is not None:
            rtfs.append(float(sm["gazebo_rtf"]))

        tmap = {t["task_id"]: t for t in fl.get("tasks", [])}
        done = [tid for tid in created_ids if tmap.get(tid, {}).get("status") == "COMPLETED"]
        active = [t for t in fl.get("tasks", []) if t.get("status") not in ("COMPLETED", "FAILED", "CANCELLED")]
        if time.monotonic() - last_log >= 15.0 or len(done) == len(created_ids):
            last_log = time.monotonic()
            print(
                f"  t=+{time.monotonic()-t_wall0:5.1f}s | done={len(done)}/{len(created_ids)} "
                f"active={len(active)} col={fl.get('traffic', {}).get('collision_count', 0)} "
                f"rtf={sm.get('gazebo_rtf', 'N/A')} proj_cpu={sm.get('project_cpu_10s_pct', 'N/A')}%"
            )
        if len(done) == len(created_ids) and len(active) == 0:
            break
        time.sleep(1.5)

    tmap = {t["task_id"]: t for t in final_fl.get("tasks", [])}
    completed = [tid for tid in created_ids if tmap.get(tid, {}).get("status") == "COMPLETED"]
    tm = final_fl.get("task_metrics", {})
    tr = final_fl.get("traffic", {})
    amr = final_fl.get("amr_metrics", {})
    dock_recs = [d for d in final_fl.get("docking_records", []) if d.get("action") in ("pickup", "dropoff")]
    all_dock_ok = len(dock_recs) >= 10 and all(bool(d.get("verified")) for d in dock_recs)
    max_pos = max((float(d.get("pos_err_m", 0.0)) for d in dock_recs), default=0.0)
    max_yaw = max((float(d.get("yaw_err_deg", 0.0)) for d in dock_recs), default=0.0)
    max_rev_cross = max((float(d.get("max_reverse_cross_track_m", 0.0)) for d in dock_recs), default=0.0)
    max_rev_yaw = max((float(d.get("max_reverse_yaw_err_deg", 0.0)) for d in dock_recs), default=0.0)
    makespan_s = round(max(1.0, float(final_fl.get("sim_time_s") or 0.0) - t_sim0), 1)
    collisions = int(tr.get("collision_count", 0))
    deadlocks = int(tr.get("deadlock_count", 0))
    min_obb = tr.get("min_obb_clearance_m")
    rmf_active = bool(final_fl.get("rmf_adapter_active"))

    verdict = (
        "PASS"
        if (
            len(completed) == 5
            and int(tm.get("pending_tasks", 0)) == 0
            and int(tm.get("active_tasks", 0)) == 0
            and collisions == 0
            and deadlocks == 0
            and all_dock_ok
            and not rmf_active
        )
        else "FAIL"
    )
    print(
        f"  -> Test E Verdict: {verdict} | {len(completed)}/5 in {makespan_s}s ({round(len(completed)/makespan_s*3600,1)}/hr) "
        f"col={collisions} dl={deadlocks} min_obb={min_obb} "
        f"dock={len(dock_recs)} verified={all_dock_ok} max_pos={max_pos:.3f}m max_yaw={max_yaw:.2f}deg "
        f"rev_cross={max_rev_cross:.3f}m rev_yaw={max_rev_yaw:.2f}deg"
    )
    return {
        "verdict": verdict,
        "boot_time_s": boot_s,
        "rmf_adapter_active": rmf_active,
        "planner_type": final_fl.get("planner_type"),
        "controller_type": final_fl.get("controller_type"),
        "navigation_mode": final_fl.get("navigation_mode"),
        "task_ids": created_ids,
        "completed_count": len(completed),
        "pending_end": int(tm.get("pending_tasks", 0)),
        "active_end": int(tm.get("active_tasks", 0)),
        "makespan_sim_s": makespan_s,
        "throughput_tasks_per_hr": round((len(completed) / makespan_s) * 3600.0, 1),
        "total_distance_m": amr.get("total_distance_m"),
        "total_nav2_goals_sent": amr.get("total_nav2_goals_sent"),
        "total_unnecessary_stops": amr.get("total_unnecessary_stops"),
        "work_dockings_count": len(dock_recs),
        "work_dockings_all_verified": all_dock_ok,
        "max_dock_pos_err_m": round(max_pos, 4),
        "max_dock_yaw_err_deg": round(max_yaw, 2),
        "max_reverse_cross_track_m": round(max_rev_cross, 4),
        "max_reverse_yaw_err_deg": round(max_rev_yaw, 2),
        "collision_count": collisions,
        "deadlock_count": deadlocks,
        "min_obb_clearance_m": min_obb,
        "host_cpu_avg_pct": round(sum(host_cpus) / len(host_cpus), 1) if host_cpus else None,
        "project_cpu_avg_pct": round(sum(proj_cpus) / len(proj_cpus), 1) if proj_cpus else None,
        "project_ram_avg_mb": round(sum(proj_rams) / len(proj_rams), 1) if proj_rams else None,
        "gazebo_rtf_avg": round(sum(rtfs) / len(rtfs), 3) if rtfs else None,
        "wall_elapsed_s": round(time.monotonic() - t_wall0, 1),
    }


def main() -> int:
    def _on_sig(signum, _frame):
        print(f"\n[SIGNAL] Caught signal {signum} -> stopping simulation cleanly...")
        raise KeyboardInterrupt()

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)

    suite_t0 = time.monotonic()
    only = set(a.upper() for a in sys.argv[1:] if a.upper() in ("A", "B", "C", "D", "E"))
    run_all = not only

    results: dict = {
        "suite": "phase79_nav2_native_validation",
        "timestamp_wall": round(time.time(), 2),
    }
    if not run_all and OUT_JSON.exists():
        try:
            results = json.loads(OUT_JSON.read_text(encoding="utf-8"))
        except Exception:
            pass

    try:
        if run_all or (only & {"A", "B", "C", "D"}):
            boot_s = restart_sim_clean()
            results["focused_boot_time_s"] = boot_s
            if run_all or "A" in only:
                results["test_a_native_nav2"] = run_test_a_native_nav2()
            if run_all or "B" in only:
                results["test_b_obstacle_avoidance"] = run_test_b_obstacle_avoidance()
            if run_all or "C" in only:
                results["test_c_multi_robot_conflict"] = run_test_c_multi_robot_conflict()
            if run_all or "D" in only:
                results["test_d_task_charging_continuation"] = run_test_d_task_charging_and_continuation()

        if run_all or "E" in only:
            results["test_e_final_e2e_5task"] = run_test_e_final_e2e_5task()

        verdicts = [
            results.get(k, {}).get("verdict")
            for k in (
                "test_a_native_nav2",
                "test_b_obstacle_avoidance",
                "test_c_multi_robot_conflict",
                "test_d_task_charging_continuation",
                "test_e_final_e2e_5task",
            )
            if k in results
        ]
        results["overall_verdict"] = "PASS" if verdicts and all(v == "PASS" for v in verdicts) else "FAIL"
        results["total_validation_wall_s"] = round(time.monotonic() - suite_t0, 1)
    finally:
        rem = cleanup_simulation()
        results["post_cleanup_sim_processes"] = rem
        OUT_JSON.parent.mkdir(parents=True, exist_ok=True)
        OUT_JSON.write_text(json.dumps(results, indent=2), encoding="utf-8")
        print(f"\n=== PHASE 7.9 OVERALL VERDICT: {results.get('overall_verdict')} ({results.get('total_validation_wall_s')}s) ===")
        print(f"Saved evidence to {OUT_JSON} (remaining sim procs={rem})")

    return 0 if results.get("overall_verdict") == "PASS" else 1


if __name__ == "__main__":
    raise SystemExit(main())
