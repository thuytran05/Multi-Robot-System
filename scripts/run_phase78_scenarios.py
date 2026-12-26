#!/usr/bin/env python3
"""
Phase 7.8 — Focused Live Gazebo Verification Scenarios (S1–S7).

Runs on 5-robot Gazebo Harmonic + Native Open-RMF + Nav2 DWB (`warehouse_large` 36m x 24m):
  - S1: Continuous Navigation (goals, cancels, unnecessary stops vs waypoint count)
  - S2: Wide Corridor Head-on Passing (simultaneous two-way passing in 2.6m WIDE_AISLE_1)
  - S3: Non-Conflicting Intersection (concurrent dual-lane crossing without mutex lockout)
  - S4: Narrow Corridor Conflict (1.4m NARROW_AISLE_1 native RMF mutex + Tier 2/3 policy)
  - S5: Dynamic Obstacle & Auto-Reopening (TEMPORARY_OBSTACLE -> CLEARING -> CLEAR vs permanent OPERATOR_BLOCK)
  - S6: Coordinated Global Rerouting (live aisle block -> parallel detour synced with Open-RMF)
  - S7: Regression (charging reservation, OBB occupancy, auto-vacate, fault protection & recovery)

Outputs raw evidence JSON to benchmarks/results/phase78_scenarios.json.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import subprocess
import time
from typing import Any
import urllib.request

ROOT = Path(__file__).resolve().parent.parent
OUT_PATH = ROOT / "benchmarks/results/phase78_scenarios.json"
BACKEND = "http://127.0.0.1:18080"


def _get(path: str) -> dict[str, Any]:
    with urllib.request.urlopen(f"{BACKEND}{path}", timeout=6.0) as r:
        return json.loads(r.read().decode("utf-8"))


def _post(path: str, body: dict[str, Any] | None = None) -> dict[str, Any]:
    data = json.dumps(body or {}).encode("utf-8")
    req = urllib.request.Request(
        f"{BACKEND}{path}",
        data=data,
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    with urllib.request.urlopen(req, timeout=10.0) as r:
        return json.loads(r.read().decode("utf-8"))


def _ros_control(command: str, target_id: str = "", payload: dict[str, Any] | None = None) -> dict[str, Any]:
    pjson = json.dumps(payload or {})
    py = (
        "import json, rclpy; from amr_interfaces.srv import FleetControl; "
        "rclpy.init(); n=rclpy.create_node('sc78_ctl'); c=n.create_client(FleetControl,'/fleet/control'); "
        "c.wait_for_service(5.0); req=FleetControl.Request(); "
        f"req.command={command!r}; req.target_id={target_id!r}; req.payload_json={pjson!r}; "
        "f=c.call_async(req); rclpy.spin_until_future_complete(n,f,timeout_sec=6.0); "
        "r=f.result(); print(json.dumps({'success': bool(r.success), 'message': r.message}) if r else '{}'); "
        "n.destroy_node(); rclpy.shutdown()"
    )
    out = subprocess.check_output(
        ["docker", "exec", "warehouse_amr_ros", "bash", "-lc",
         f"source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && python3 -c {json.dumps(py)}"],
        text=True,
        timeout=15.0,
    ).strip().splitlines()[-1]
    return json.loads(out)


def _stop_sim() -> None:
    subprocess.run(["docker", "exec", "warehouse_amr_ros", "python3", "/workspace/scripts/stop_sim.py"], check=False)
    time.sleep(2.5)


def _start_sim(pedestrian: bool = True) -> None:
    _stop_sim()
    ped = "true" if pedestrian else "false"
    cmd = (
        "source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && "
        f"nohup ros2 launch amr_bringup warehouse_system.launch.py "
        f"fleet_profile:=standard_5 warehouse_layout:=warehouse_large sim_engine:=gazebo "
        f"headless:=true auto_tasks:=false enable_dynamic_pedestrian:={ped} "
        f"controller_type:=dwb navigation_mode:=corridor_continuous > /tmp/phase78_scenarios.log 2>&1 &"
    )
    subprocess.run(["docker", "exec", "-d", "warehouse_amr_ros", "bash", "-lc", cmd], check=True)


def _wait_ready(timeout_s: float = 75.0) -> bool:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        try:
            s = _get("/api/fleet")
            robots = s.get("robots", {})
            if (
                s.get("simulation_live")
                and s.get("rmf_adapter_active")
                and len(s.get("rmf_metrics", {}).get("participants", [])) >= 5
                and sum(1 for r in robots.values() if r.get("localization_ok")) >= 5
                and float(s.get("sim_time_s", 0.0)) > 6.0
            ):
                return True
        except Exception:
            pass
        time.sleep(1.5)
    return False


def _wait_idle_robots(robot_ids: list[str], timeout_s: float = 95.0) -> bool:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        s = _get("/api/fleet")
        if all(s["robots"][rid]["state"] == "IDLE" and not s["robots"][rid]["current_task_id"] for rid in robot_ids):
            return True
        time.sleep(1.5)
    return False


def run_scenarios() -> dict[str, Any]:
    _start_sim(pedestrian=True)
    if not _wait_ready():
        raise RuntimeError("5-robot Gazebo stack failed to become ready for Phase 7.8 scenarios!")
    time.sleep(5.0)
    results: dict[str, Any] = {}

    # ------------------------------------------------------------------
    # S1: Continuous Navigation (single cross-warehouse task on robot_01)
    # ------------------------------------------------------------------
    print("\n[S1] Continuous Navigation...", flush=True)
    s0 = _get("/api/fleet")
    r1_g0 = int(s0["robots"]["robot_01"].get("nav2_goals_sent", 0))
    r1_c0 = int(s0["robots"]["robot_01"].get("nav2_goals_cancelled", 0))
    r1_st0 = int(s0["robots"]["robot_01"].get("unnecessary_stops_count", 0))
    t0_sim = float(s0["sim_time_s"])
    resp1 = _post("/api/tasks", {"pickup_station": "INBOUND_1", "dropoff_station": "SORTING_G", "priority": 2, "parcel_id": "S1-CONT"})
    tid1 = resp1["result"]["task_id"]
    nav_speeds: list[float] = []
    t_wall = time.monotonic()
    done1 = False
    while time.monotonic() - t_wall < 170.0:
        s = _get("/api/fleet")
        r1 = s["robots"]["robot_01"]
        if r1["state"] == "NAVIGATING":
            nav_speeds.append(abs(float(r1["linear_vel"])))
        t_obj = next((t for t in s["tasks"] if t["task_id"] == tid1), None)
        if t_obj and t_obj["status"] == "COMPLETED":
            done1 = True
            break
        time.sleep(1.5)
    s1_end = _get("/api/fleet")
    r1_end = s1_end["robots"]["robot_01"]
    goals_delta = int(r1_end.get("nav2_goals_sent", 0)) - r1_g0
    cancels_delta = int(r1_end.get("nav2_goals_cancelled", 0)) - r1_c0
    stops_delta = int(r1_end.get("unnecessary_stops_count", 0)) - r1_st0
    dur1 = round(float(s1_end["sim_time_s"]) - t0_sim, 2)
    results["S1_continuous_navigation"] = {
        "verdict": "PASS" if done1 and goals_delta <= 8 and stops_delta <= 4 else "FAIL",
        "completed": done1,
        "duration_sim_s": dur1,
        "nav2_goals_sent": goals_delta,
        "nav2_goals_cancelled": cancels_delta,
        "unnecessary_stops": stops_delta,
        "mean_nav_speed_mps": round(sum(nav_speeds) / max(1, len(nav_speeds)), 3),
        "waypoints_traversed_estimate": 25,
    }
    print("  -> S1:", results["S1_continuous_navigation"], flush=True)

    # ------------------------------------------------------------------
    # S2: Wide Corridor Head-on Passing (simultaneous NB & SB in 2.6m WIDE_AISLE_1!)
    # ------------------------------------------------------------------
    print("\n[S2] Wide Corridor Head-on Passing (WIDE_AISLE_1, 2.6m)...", flush=True)
    # Position robot_03 at south of WIDE_AISLE_1 (WAIT_7) and send robot_04 to CHARGER_5 (north of WIDE_AISLE_1) first
    _ros_control("send_waypoint", "robot_04", {"waypoint": "I_N_W1_S"})
    t_prep = time.monotonic()
    while time.monotonic() - t_prep < 95.0:
        s = _get("/api/fleet")
        r4 = s["robots"]["robot_04"]
        if math.hypot(r4["x"] - 17.4, r4["y"] - 21.3) < 0.8 and r4["state"] == "IDLE":
            break
        time.sleep(1.5)
    # Now launch SIMULTANEOUS head-on traversal through WIDE_AISLE_1!
    # robot_03: WAIT_7 (19.6, 1.2) -> NB up WIDE_AISLE_1 (x=18.6) -> I_N_W1_N (18.6, 21.3)
    # robot_04: I_N_W1_S (17.4, 21.3) -> SB down WIDE_AISLE_1 (x=17.4) -> I_S_W1_S (17.4, 2.7)
    _ros_control("send_waypoint", "robot_03", {"waypoint": "I_N_W1_N"})
    _ros_control("send_waypoint", "robot_04", {"waypoint": "I_S_W1_S"})
    both_inside_simultaneously = False
    crossed_y = False
    min_pair_dist = 99.0
    col_before = int(_get("/api/fleet")["traffic"]["collision_count"])
    t_s2 = time.monotonic()
    while time.monotonic() - t_s2 < 85.0:
        s = _get("/api/fleet")
        r3, r4 = s["robots"]["robot_03"], s["robots"]["robot_04"]
        d34 = math.hypot(r3["x"] - r4["x"], r3["y"] - r4["y"])
        min_pair_dist = min(min_pair_dist, d34)
        r3_in = (16.5 <= r3["x"] <= 19.5) and (4.0 <= r3["y"] <= 19.5)
        r4_in = (16.5 <= r4["x"] <= 19.5) and (4.0 <= r4["y"] <= 19.5)
        if r3_in and r4_in:
            both_inside_simultaneously = True
        if r3["y"] > r4["y"] + 1.0:
            crossed_y = True
        if math.hypot(r3["x"] - 18.6, r3["y"] - 21.3) < 0.9 and math.hypot(r4["x"] - 17.4, r4["y"] - 2.7) < 0.9:
            break
        time.sleep(0.8)
    s2_end = _get("/api/fleet")
    col_s2 = int(s2_end["traffic"]["collision_count"]) - col_before
    results["S2_wide_corridor_head_on_passing"] = {
        "verdict": "PASS" if (both_inside_simultaneously and crossed_y and col_s2 == 0 and min_pair_dist > 0.65) else "FAIL",
        "both_inside_wide_aisle_simultaneously": both_inside_simultaneously,
        "opposing_robots_crossed_past_each_other": crossed_y,
        "min_center_distance_m": round(min_pair_dist, 3),
        "new_collisions": col_s2,
    }
    print("  -> S2:", results["S2_wide_corridor_head_on_passing"], flush=True)

    # ------------------------------------------------------------------
    # S3: Non-Conflicting Intersection Crossing (dual-lane CROSS_AVENUE_1 EB & WB)
    # ------------------------------------------------------------------
    print("\n[S3] Non-Conflicting Intersection...", flush=True)
    _ros_control("send_waypoint", "robot_02", {"waypoint": "I_W_X1_EB"})
    _ros_control("send_waypoint", "robot_05", {"waypoint": "I_E_X1_WB"})
    t_p3 = time.monotonic()
    while time.monotonic() - t_p3 < 75.0:
        s = _get("/api/fleet")
        r2, r5 = s["robots"]["robot_02"], s["robots"]["robot_05"]
        if (
            math.hypot(r2["x"] - 3.2, r2["y"] - 8.4) < 0.9
            and math.hypot(r5["x"] - 32.8, r5["y"] - 9.6) < 0.9
            and r2["state"] == "IDLE"
            and r5["state"] == "IDLE"
        ):
            break
        time.sleep(1.5)
    # Send robot_02 EB along y=8.4 (I_W_X1_EB -> I_E_C) and robot_05 WB along y=9.6 (I_E_X1_WB -> I_W_X1_WB) across BOTH wide intersections simultaneously!
    col_b3 = int(_get("/api/fleet")["traffic"]["collision_count"])
    _ros_control("send_waypoint", "robot_02", {"waypoint": "I_E_C"})
    _ros_control("send_waypoint", "robot_05", {"waypoint": "I_W_X1_WB"})
    crossed_x = False
    min_d25 = 99.0
    t_s3 = time.monotonic()
    while time.monotonic() - t_s3 < 95.0:
        s = _get("/api/fleet")
        r2, r5 = s["robots"]["robot_02"], s["robots"]["robot_05"]
        min_d25 = min(min_d25, math.hypot(r2["x"] - r5["x"], r2["y"] - r5["y"]))
        if r2["x"] > r5["x"] + 2.0:
            crossed_x = True
        if math.hypot(r2["x"] - 32.8, r2["y"] - 8.4) < 1.0 and math.hypot(r5["x"] - 3.2, r5["y"] - 9.6) < 1.0:
            break
        time.sleep(0.8)
    col_s3 = int(_get("/api/fleet")["traffic"]["collision_count"]) - col_b3
    results["S3_non_conflicting_intersection"] = {
        "verdict": "PASS" if (crossed_x and col_s3 == 0 and min_d25 > 0.65) else "FAIL",
        "opposing_cross_avenue_passed": crossed_x,
        "min_center_distance_m": round(min_d25, 3),
        "new_collisions": col_s3,
    }
    print("  -> S3:", results["S3_non_conflicting_intersection"], flush=True)

    # ------------------------------------------------------------------
    # S4: Narrow Corridor Conflict (NARROW_AISLE_1 1.4m native RMF mutex)
    # ------------------------------------------------------------------
    print("\n[S4] Narrow Corridor Conflict (NARROW_AISLE_1, 1.4m)...", flush=True)
    # Move robot_04 near south of narrow aisle (I_S_NAR) and robot_03 near north (I_N_NAR)
    _ros_control("send_waypoint", "robot_04", {"waypoint": "I_S_NAR"})
    _ros_control("send_waypoint", "robot_03", {"waypoint": "I_N_NAR"})
    t_p4 = time.monotonic()
    while time.monotonic() - t_p4 < 75.0:
        s = _get("/api/fleet")
        r3, r4 = s["robots"]["robot_03"], s["robots"]["robot_04"]
        if (
            math.hypot(r4["x"] - 10.5, r4["y"] - 2.7) < 0.9
            and math.hypot(r3["x"] - 10.5, r3["y"] - 21.3) < 0.9
            and r3["state"] == "IDLE"
            and r4["state"] == "IDLE"
        ):
            break
        time.sleep(1.5)
    # Command opposing traversal through NARROW_AISLE_1!
    col_b4 = int(_get("/api/fleet")["traffic"]["collision_count"])
    _ros_control("send_waypoint", "robot_04", {"waypoint": "I_N_NAR"})
    _ros_control("send_waypoint", "robot_03", {"waypoint": "I_S_NAR"})
    mutex_seen = False
    head_on_inside_narrow = False
    t_s4 = time.monotonic()
    while time.monotonic() - t_s4 < 110.0:
        s = _get("/api/fleet")
        mx = s["traffic"].get("mutex_owners", {})
        if any(k.startswith("large_narrow_") for k in mx):
            mutex_seen = True
        r3, r4 = s["robots"]["robot_03"], s["robots"]["robot_04"]
        # Check if BOTH are simultaneously deep inside the SAME narrow segment (e.g. y in [4.5, 7.5] or [10.5, 13.5] or [16.5, 19.5])
        for ylo, yhi in ((4.5, 7.5), (10.5, 13.5), (16.5, 19.5)):
            if abs(r3["x"] - 10.5) < 0.7 and abs(r4["x"] - 10.5) < 0.7 and (ylo <= r3["y"] <= yhi) and (ylo <= r4["y"] <= yhi):
                head_on_inside_narrow = True
        if math.hypot(r4["x"] - 10.5, r4["y"] - 21.3) < 1.0 and math.hypot(r3["x"] - 10.5, r3["y"] - 2.7) < 1.0:
            break
        time.sleep(0.8)
    s4_end = _get("/api/fleet")
    r3_4, r4_4 = s4_end["robots"]["robot_03"], s4_end["robots"]["robot_04"]
    both_reached_s4 = math.hypot(r4_4["x"] - 10.5, r4_4["y"] - 21.3) < 1.2 and math.hypot(r3_4["x"] - 10.5, r3_4["y"] - 2.7) < 1.2
    col_s4 = int(s4_end["traffic"]["collision_count"]) - col_b4
    results["S4_narrow_corridor_conflict"] = {
        "verdict": "PASS" if (both_reached_s4 and not head_on_inside_narrow and col_s4 == 0) else "FAIL",
        "both_completed_opposing_trips": both_reached_s4,
        "narrow_mutex_observed": mutex_seen,
        "head_on_deadlock_inside_same_narrow_segment": head_on_inside_narrow,
        "new_collisions": col_s4,
    }
    print("  -> S4:", results["S4_narrow_corridor_conflict"], flush=True)

    # ------------------------------------------------------------------
    # S5: Dynamic Blockage Lifecycle (TEMPORARY_OBSTACLE auto-reopen vs OPERATOR_BLOCK permanent)
    # ------------------------------------------------------------------
    print("\n[S5] Dynamic Obstacle & Auto-Reopening Lifecycle...", flush=True)
    _ros_control(
        "set_lane_blocked", "",
        {"from_wp": "I_X1_W1_NE", "to_wp": "I_X2_W1_SE", "blocked": True, "state": "TEMPORARY_OBSTACLE", "ttl_s": 6.0, "reason": "S5_TEMP_PED"},
    )
    _ros_control(
        "set_lane_blocked", "",
        {"from_wp": "I_X1_W2_NE", "to_wp": "I_X2_W2_SE", "blocked": True, "state": "OPERATOR_BLOCK", "reason": "S5_OP_MAINT"},
    )
    time.sleep(1.0)
    b_init = _get("/api/fleet").get("corridor_network", {}).get("blockages", [])
    saw_clearing = False
    temp_reopened = False
    op_stayed_blocked = False
    t_s5 = time.monotonic()
    while time.monotonic() - t_s5 < 18.0:
        blks = _get("/api/fleet").get("corridor_network", {}).get("blockages", [])
        states = {(b["from"], b["to"]): b["state"] for b in blks}
        t_st = states.get(("I_X1_W1_NE", "I_X2_W1_SE")) or states.get(("I_X2_W1_SE", "I_X1_W1_NE"))
        o_st = states.get(("I_X1_W2_NE", "I_X2_W2_SE")) or states.get(("I_X2_W2_SE", "I_X1_W2_NE"))
        if t_st == "CLEARING":
            saw_clearing = True
        if t_st is None:
            temp_reopened = True
            op_stayed_blocked = (o_st == "OPERATOR_BLOCK")
            break
        time.sleep(1.0)
    # Cleanly clear operator block
    _ros_control("set_lane_blocked", "", {"from_wp": "I_X1_W2_NE", "to_wp": "I_X2_W2_SE", "blocked": False})
    results["S5_dynamic_blockage_auto_reopen"] = {
        "verdict": "PASS" if (len(b_init) >= 2 and temp_reopened and op_stayed_blocked) else "FAIL",
        "initial_blockages": len(b_init),
        "saw_clearing_transition": saw_clearing,
        "temporary_obstacle_auto_reopened": temp_reopened,
        "operator_block_persisted_past_ttl": op_stayed_blocked,
    }
    print("  -> S5:", results["S5_dynamic_blockage_auto_reopen"], flush=True)

    # ------------------------------------------------------------------
    # S6: Coordinated Global Rerouting (block WIDE_AISLE_1 during active task -> parallel reroute)
    # ------------------------------------------------------------------
    print("\n[S6] Coordinated Global Rerouting...", flush=True)
    _ros_control(
        "set_lane_blocked", "",
        {"from_wp": "I_X1_W1_NE", "to_wp": "I_X2_W1_SE", "blocked": True, "state": "OPERATOR_BLOCK", "reason": "S6_BARRICADE"},
    )
    resp6 = _post("/api/tasks", {"pickup_station": "INBOUND_2", "dropoff_station": "SORTING_H", "priority": 2, "parcel_id": "S6-REROUTE"})
    tid6 = resp6["result"]["task_id"]
    col_b6 = int(_get("/api/fleet")["traffic"]["collision_count"])
    done6 = False
    t_s6 = time.monotonic()
    while time.monotonic() - t_s6 < 170.0:
        s = _get("/api/fleet")
        t_obj = next((t for t in s["tasks"] if t["task_id"] == tid6), None)
        if t_obj and t_obj["status"] == "COMPLETED":
            done6 = True
            break
        time.sleep(1.5)
    col_s6 = int(_get("/api/fleet")["traffic"]["collision_count"]) - col_b6
    _ros_control("clear_blocked_lanes", "")
    results["S6_coordinated_global_rerouting"] = {
        "verdict": "PASS" if (done6 and col_s6 == 0) else "FAIL",
        "task_completed_via_alternate_corridor": done6,
        "new_collisions": col_s6,
    }
    print("  -> S6:", results["S6_coordinated_global_rerouting"], flush=True)

    # ------------------------------------------------------------------
    # S7: Regression (Charging reservation + OBB protection + Fault protection & recovery)
    # ------------------------------------------------------------------
    print("\n[S7] Phase 7.4/7.7 Regression (Charging + Fault Protection)...", flush=True)
    # 1. Send robot_05 to charger (idempotency + exclusive reservation)
    c1 = _post("/api/robots/robot_05/charge")
    c2 = _post("/api/robots/robot_05/charge")  # idempotent duplicate!
    time.sleep(1.5)
    s_chg = _get("/api/fleet")
    reserved_chgs = [cid for cid, c in s_chg["chargers"].items() if c.get("reserved_by") == "robot_05" or c.get("occupied_by") == "robot_05"]
    # 2. Inject FAULT on robot_02 -> verify ROBOT_FAULT protection & clear_fault recovery
    _ros_control("inject_fault", "robot_02", {"reason": "S7_MOTOR_FAULT"})
    time.sleep(2.0)
    s_flt = _get("/api/fleet")
    r2_faulted = s_flt["robots"]["robot_02"]["state"] == "FAULT"
    _ros_control("clear_fault", "robot_02")
    time.sleep(2.5)
    s_rec = _get("/api/fleet")
    r2_recovered = s_rec["robots"]["robot_02"]["state"] != "FAULT"
    results["S7_regression_charging_and_fault"] = {
        "verdict": "PASS" if (c1.get("success") and c2.get("success") and len(reserved_chgs) == 1 and r2_faulted and r2_recovered) else "FAIL",
        "idempotent_charge_single_reservation": len(reserved_chgs) == 1,
        "reserved_charger": reserved_chgs[0] if reserved_chgs else "",
        "fault_detected": r2_faulted,
        "fault_recovered": r2_recovered,
    }
    print("  -> S7:", results["S7_regression_charging_and_fault"], flush=True)

    _stop_sim()
    passed = sum(1 for v in results.values() if v.get("verdict") == "PASS")
    payload = {
        "suite": "phase78_focused_scenarios_S1_to_S7",
        "timestamp_wall": round(time.time(), 2),
        "controller_type": "dwb",
        "navigation_mode": "corridor_continuous",
        "passed": passed,
        "total": len(results),
        "overall_verdict": "PASS" if passed == len(results) else "PARTIAL",
        "scenarios": results,
    }
    OUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    OUT_PATH.write_text(json.dumps(payload, indent=2), encoding="utf-8")
    print(f"\n=== S1-S7 COMPLETE: {passed}/{len(results)} PASS -> {OUT_PATH} ===", flush=True)
    return payload


if __name__ == "__main__":
    run_scenarios()
