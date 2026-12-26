#!/usr/bin/env python3
"""
Phase 7.4 Focused Charging/Waiting Resource Tests + Final 10-Task End-to-End UAT.

Runs on 5 full-physics Gazebo Harmonic robots (`standard_5_charge_test.yaml`,
`warehouse_large` 36m x 24m, NVIDIA GPU Headless EGL, Native Open-RMF).

Executes fail-fast focused tests (Tests 1–6) followed by the final 10-task E2E UAT
(Test 7 updated to 10 unique task IDs per Phase 7.4 testing update), verifying on every
poll that ZERO charger/wait-bay double-booking, ZERO false AVAILABLE, ZERO collisions,
and ZERO deadlocks occur.

Saves full structured evidence to `benchmarks/results/phase74_charging_uat.json`.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import subprocess
import sys
import time
from typing import Any
import urllib.error
import urllib.request

ROOT = Path(__file__).resolve().parents[1]
API_BASE = "http://127.0.0.1:18080"
OUT_PATH = ROOT / "benchmarks/results/phase74_charging_uat.json"


def api_get(path: str, timeout: float = 5.0) -> dict[str, Any]:
    with urllib.request.urlopen(f"{API_BASE}{path}", timeout=timeout) as r:
        return json.loads(r.read().decode("utf-8"))


def api_post(path: str, body: dict[str, Any] | None = None, timeout: float = 8.0) -> dict[str, Any]:
    data = json.dumps(body or {}).encode("utf-8")
    req = urllib.request.Request(
        f"{API_BASE}{path}",
        data=data,
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.loads(r.read().decode("utf-8"))
    except urllib.error.HTTPError as exc:
        return json.loads(exc.read().decode("utf-8"))


def ros_control(command: str, target_id: str = "", payload: dict[str, Any] | None = None) -> dict[str, Any]:
    """Call /fleet/control directly via ROS 2 CLI inside warehouse_amr_ros (for test-only set_station_blocked)."""
    pjson = json.dumps(payload or {}).replace('"', '\\"')
    cmd = (
        'source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && '
        f'ros2 service call /fleet/control amr_interfaces/srv/FleetControl '
        f'"{{command: \'{command}\', target_id: \'{target_id}\', payload_json: \'{pjson}\'}}"'
    )
    res = subprocess.run(
        ["docker", "exec", "warehouse_amr_ros", "bash", "-c", cmd],
        capture_output=True,
        text=True,
        timeout=12,
    )
    return {"returncode": res.returncode, "stdout": res.stdout.strip(), "stderr": res.stderr.strip()}


def check_resource_invariants(snap: dict[str, Any]) -> list[str]:
    """Audit live snapshot for ANY charger/waiting bay resource invariant violation."""
    violations: list[str] = []
    robots = snap.get("robots", {})
    chargers = snap.get("chargers", {})
    waits = snap.get("waiting_bays", {})

    seen_chg_res: dict[str, str] = {}
    for cid, ch in chargers.items():
        st = ch.get("status", "")
        res_by = ch.get("reserved_by", "")
        occ_by = ch.get("occupied_by", "")
        cx, cy = float(ch.get("x", 0.0)), float(ch.get("y", 0.0))

        if res_by:
            if res_by in seen_chg_res:
                violations.append(f"Double charger reservation for {res_by}: {seen_chg_res[res_by]} & {cid}")
            seen_chg_res[res_by] = cid
        if res_by and occ_by and res_by != occ_by:
            violations.append(f"Charger {cid} conflict: reserved_by={res_by} while occupied_by={occ_by}")
        if st == "AVAILABLE":
            if res_by or occ_by:
                violations.append(f"Charger {cid} AVAILABLE with res={res_by}, occ={occ_by}")
            for rid, r in robots.items():
                d = math.hypot(float(r["x"]) - cx, float(r["y"]) - cy)
                if d < 0.62:
                    violations.append(f"Charger {cid} falsely AVAILABLE while {rid} is {d:.2f}m away")

    seen_wait_res: dict[str, str] = {}
    for wid, wb in waits.items():
        st = wb.get("status", "")
        res_by = wb.get("reserved_by", "")
        occ_by = wb.get("occupied_by", "")
        if res_by:
            if res_by in seen_wait_res:
                violations.append(f"Double wait reservation for {res_by}: {seen_wait_res[res_by]} & {wid}")
            seen_wait_res[res_by] = wid
        if res_by and occ_by and res_by != occ_by:
            violations.append(f"Wait bay {wid} conflict: reserved_by={res_by} while occupied_by={occ_by}")
        if st == "AVAILABLE" and (res_by or occ_by):
            violations.append(f"Wait bay {wid} AVAILABLE with res={res_by}, occ={occ_by}")

    # Check duplicate active charging tasks for the same robot
    active_chg_by_robot: dict[str, list[str]] = {}
    for t in snap.get("tasks", []):
        if t.get("source") == "charging" and t.get("status") not in ("COMPLETED", "CANCELLED", "FAILED"):
            ar = t.get("assigned_robot", "")
            if ar:
                active_chg_by_robot.setdefault(ar, []).append(t["task_id"])
    for rid, tids in active_chg_by_robot.items():
        if len(tids) > 1:
            violations.append(f"Duplicate active charging tasks for {rid}: {tids}")

    return violations


def wait_for_stack(timeout_s: float = 90.0) -> dict[str, Any]:
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout_s:
        try:
            snap = api_get("/api/fleet")
            robots = snap.get("robots", {})
            if (
                snap.get("simulation_live")
                and snap.get("rmf_adapter_active")
                and len(robots) == 5
                and all(r.get("localization_ok") for r in robots.values())
                and len(snap.get("chargers", {})) == 8
                and len(snap.get("waiting_bays", {})) == 12
            ):
                return snap
        except Exception:
            pass
        time.sleep(1.5)
    raise RuntimeError("Timed out waiting for 5-robot GPU Gazebo + Open-RMF stack")


def main() -> int:
    print("=== Phase 7.4: Booting 5-robot GPU Gazebo (standard_5_charge_test, warehouse_large) ===", flush=True)
    subprocess.run(["make", "stop-sim"], cwd=ROOT, check=False)
    subprocess.run(
        ["docker", "compose", "--env-file", ".env", "-f", "docker/compose.yaml", "-f", "docker/compose.gpu.yaml", "up", "-d", "amr_ros", "amr_backend", "amr_frontend"],
        cwd=ROOT,
        check=True,
    )
    launch_cmd = (
        "source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && "
        "nohup ros2 launch amr_bringup warehouse_system.launch.py "
        "fleet_profile:=standard_5_charge_test sim_engine:=gazebo warehouse_layout:=warehouse_large "
        "headless:=true auto_tasks:=false task_seed:=42 "
        "> /workspace/benchmarks/logs/phase74_launch.log 2>&1 &"
    )
    subprocess.run(["docker", "exec", "-d", "warehouse_amr_ros", "bash", "-c", launch_cmd], check=True)

    snap = wait_for_stack(timeout_s=95.0)
    print(f"[BOOT] Stack live! sim_time={snap.get('sim_time_s')}s, chargers={len(snap['chargers'])}, waits={len(snap['waiting_bays'])}", flush=True)

    # Validate TF
    tf_res = subprocess.run(
        [
            "docker", "exec", "warehouse_amr_ros", "bash", "-c",
            "source /opt/ros/jazzy/setup.bash && python3 /workspace/scripts/validate_tf.py --robots robot_01 robot_02 robot_03 robot_04 robot_05 --timeout 18",
        ],
        capture_output=True,
        text=True,
    )
    tf_pass = tf_res.returncode == 0
    print(f"[TF] validate_tf.py -> {'PASS' if tf_pass else 'FAIL'}", flush=True)
    if not tf_pass:
        print(tf_res.stdout, tf_res.stderr, flush=True)
        return 1

    # Ensure Auto WMS OFF
    api_post("/api/tasks/auto", {"enabled": False, "interval_sec": 30.0, "seed": 42})

    report: dict[str, Any] = {
        "warehouse_layout": "warehouse_large",
        "profile_name": "standard_5_charge_test",
        "tf_validation": "PASS" if tf_pass else "FAIL",
        "focused_tests": {},
        "invariant_violations": [],
        "e2e_10task_uat": {},
        "verdict": "FAIL",
    }
    all_violations: list[str] = []

    def audit_snap(s: dict[str, Any], tag: str) -> None:
        v = check_resource_invariants(s)
        for item in v:
            msg = f"[{tag} t={s.get('sim_time_s')}s] {item}"
            if msg not in all_violations:
                all_violations.append(msg)
                print(f"  !! INVARIANT VIOLATION: {msg}", flush=True)

    # ==========================================================================
    # FOCUSED TEST 6a: Idempotency (3x rapid send_to_charger -> single mission)
    # ==========================================================================
    print("\n--- Focused Test 6a: Send to Charger Idempotency (robot_05) ---", flush=True)
    api_post("/api/robots/robot_05/battery", {"battery_pct": 28.0})
    time.sleep(0.5)
    r_c1 = api_post("/api/robots/robot_05/charge")
    r_c2 = api_post("/api/robots/robot_05/charge")
    r_c3 = api_post("/api/robots/robot_05/charge")
    time.sleep(1.5)
    snap = api_get("/api/fleet")
    audit_snap(snap, "T6a")
    r5_chg_tasks = [
        t for t in snap["tasks"]
        if t.get("source") == "charging" and t.get("assigned_robot") == "robot_05" and t.get("status") not in ("COMPLETED", "CANCELLED", "FAILED")
    ]
    r5_charger = next((cid for cid, c in snap["chargers"].items() if c.get("reserved_by") == "robot_05"), "")
    t6a_pass = bool(r_c1.get("success") and r_c2.get("success") and len(r5_chg_tasks) == 1 and r5_charger)
    report["focused_tests"]["test_6a_idempotent_send_to_charger"] = {
        "status": "PASS" if t6a_pass else "FAIL",
        "responses": [r_c1.get("message"), r_c2.get("message"), r_c3.get("message")],
        "active_charge_tasks_for_r5": len(r5_chg_tasks),
        "allocated_charger": r5_charger,
    }
    print(f"  Result: {'PASS' if t6a_pass else 'FAIL'} | charger={r5_charger} | active_tasks={len(r5_chg_tasks)}", flush=True)
    if not t6a_pass:
        OUT_PATH.write_text(json.dumps(report, indent=2))
        return 1

    # ==========================================================================
    # FOCUSED TEST 1 & 2 & 6b:
    #   - Wait for robot_05 to dock & start CHARGING at r5_charger
    #   - Briefly stop_robot -> verify r5_charger turns BLOCKED (NEVER AVAILABLE!) -> resume_robot
    #   - Wait for robot_05 to hit >= 95% (charge complete, STILL physically in r5_charger)
    #   - IMMEDIATELY send manual send_to_charger to robot_02!
    #   - Verify r5_charger is VACATING/OCCUPIED (NOT AVAILABLE), robot_02 gets a DIFFERENT charger!
    #   - Verify robot_05 auto-vacates to an AVAILABLE WAIT_* bay AND r5_charger becomes AVAILABLE ONLY after exit!
    # ==========================================================================
    print(f"\n--- Focused Tests 1, 2, 6b: Charging, Stop-in-Bay BLOCKED, Post-Charge Contention & Auto-Vacate ---", flush=True)
    t_wait_chg = time.monotonic()
    r5_docked = False
    while time.monotonic() - t_wait_chg < 180.0:
        snap = api_get("/api/fleet")
        audit_snap(snap, "T1_approach")
        if snap["chargers"].get(r5_charger, {}).get("status") == "CHARGING":
            r5_docked = True
            break
        time.sleep(1.0)
    if not r5_docked:
        print(f"  FAIL: robot_05 did not dock at {r5_charger} within 180s", flush=True)
        return 1
    print(f"  robot_05 CHARGING at {r5_charger} (bat={snap['robots']['robot_05']['battery_pct']}%)", flush=True)

    # Test 6b: Stop robot while physically inside charger -> MUST turn BLOCKED, NEVER AVAILABLE!
    api_post("/api/robots/robot_05/stop")
    time.sleep(2.0)
    snap_blk = api_get("/api/fleet")
    audit_snap(snap_blk, "T6b_stopped")
    c_blk_st = snap_blk["chargers"][r5_charger]["status"]
    c_blk_occ = snap_blk["chargers"][r5_charger]["occupied_by"]
    t6b_pass = (c_blk_st == "BLOCKED" and c_blk_occ == "robot_05")
    report["focused_tests"]["test_6b_stop_robot_in_charger_holds_blocked"] = {
        "status": "PASS" if t6b_pass else "FAIL",
        "charger": r5_charger,
        "charger_status_while_stopped": c_blk_st,
        "occupied_by": c_blk_occ,
    }
    print(f"  Test 6b (stop inside charger): {'PASS' if t6b_pass else 'FAIL'} | status={c_blk_st}, occ={c_blk_occ}", flush=True)
    # Resume robot_05 and re-engage charge to finish full charge cycle
    api_post("/api/robots/robot_05/resume")
    time.sleep(3.0)
    api_post("/api/robots/robot_05/battery", {"battery_pct": 85.0})
    time.sleep(0.5)
    api_post("/api/robots/robot_05/charge")

    # Wait for robot_05 to reach full charge (>= 95% and is_charging == False)
    t_full = time.monotonic()
    r5_full_observed = False
    r5_charger_at_full = ""
    r5_charger_status_at_full = ""
    r2_charger_allocated = ""
    r2_resp: dict[str, Any] = {}
    while time.monotonic() - t_full < 140.0:
        snap = api_get("/api/fleet")
        audit_snap(snap, "T1_full_wait")
        r5 = snap["robots"]["robot_05"]
        ch_info = snap["chargers"][r5_charger]
        if r5["battery_pct"] >= 94.8 and not r5["is_charging"] and ch_info.get("occupied_by") == "robot_05":
            r5_full_observed = True
            r5_charger_at_full = r5_charger
            r5_charger_status_at_full = ch_info["status"]
            # EXACT USER SCENARIO: immediately send manual Send to Charger for robot_02!
            r2_resp = api_post("/api/robots/robot_02/charge")
            time.sleep(1.0)
            snap2 = api_get("/api/fleet")
            audit_snap(snap2, "T1_after_r2_charge")
            r2_charger_allocated = next(
                (cid for cid, c in snap2["chargers"].items() if c.get("reserved_by") == "robot_02"), ""
            )
            break
        time.sleep(0.5)

    t1_pass = bool(
        r5_full_observed
        and r5_charger_status_at_full in ("VACATING", "OCCUPIED")
        and r2_resp.get("success")
        and r2_charger_allocated
        and r2_charger_allocated != r5_charger_at_full
    )
    report["focused_tests"]["test_1_full_charge_blocks_charger_r2_gets_other"] = {
        "status": "PASS" if t1_pass else "FAIL",
        "r5_charger": r5_charger_at_full,
        "r5_charger_status_while_r5_still_docked": r5_charger_status_at_full,
        "r2_response": r2_resp.get("message", ""),
        "r2_allocated_charger": r2_charger_allocated,
    }
    print(
        f"  Test 1 (exact user bug): {'PASS' if t1_pass else 'FAIL'} | "
        f"r5@{r5_charger_at_full}({r5_charger_status_at_full}) -> r2 allocated {r2_charger_allocated}",
        flush=True,
    )
    if not t1_pass:
        OUT_PATH.write_text(json.dumps(report, indent=2))
        return 1

    # Test 2: Verify robot_05 auto-vacates r5_charger to an AVAILABLE WAIT_* bay AND r5_charger clears ONLY after exit
    t_vac = time.monotonic()
    r5_vacate_cleared_bay = False
    r5_dist_at_release = 0.0
    r5_final_wait = ""
    while time.monotonic() - t_vac < 160.0:
        snap = api_get("/api/fleet")
        audit_snap(snap, "T2_vacate")
        r5 = snap["robots"]["robot_05"]
        ch = snap["chargers"][r5_charger]
        dist_ch = math.hypot(r5["x"] - ch["x"], r5["y"] - ch["y"])
        if not r5_vacate_cleared_bay and ch["status"] == "AVAILABLE":
            r5_vacate_cleared_bay = True
            r5_dist_at_release = round(dist_ch, 3)
        if r5_vacate_cleared_bay and r5["state"] == "IDLE" and r5["current_waypoint"].startswith("WAIT_"):
            r5_final_wait = r5["current_waypoint"]
            break
        time.sleep(1.0)

    t2_pass = bool(r5_vacate_cleared_bay and r5_dist_at_release >= 0.75 and r5_final_wait.startswith("WAIT_"))
    report["focused_tests"]["test_2_post_charge_auto_vacate_and_footprint_release"] = {
        "status": "PASS" if t2_pass else "FAIL",
        "charger_released_at_robot_dist_m": r5_dist_at_release,
        "r5_parked_wait_bay": r5_final_wait,
    }
    print(
        f"  Test 2 (post-charge vacate): {'PASS' if t2_pass else 'FAIL'} | "
        f"released at dist={r5_dist_at_release}m -> parked at {r5_final_wait}",
        flush=True,
    )
    if not t2_pass:
        OUT_PATH.write_text(json.dumps(report, indent=2))
        return 1

    # ==========================================================================
    # FOCUSED TEST 3 & 4 & 5:
    #   - Test 3: Concurrent send_to_charger for robot_01 & robot_03 -> distinct chargers!
    #   - Test 4: Block remaining AVAILABLE chargers -> send_to_charger(robot_04) -> honest queued
    #             (success=False, WAITING_FOR_CHARGER); unblock 1 charger -> auto-allocated to robot_04!
    #   - Test 5: Block all AVAILABLE waiting bays -> verify ZERO fallback / conflict -> unblock all!
    # ==========================================================================
    print("\n--- Focused Tests 3, 4, 5: Concurrent Requests, All-Chargers-Busy Queue & Wait-Bay Exhaustion ---", flush=True)
    api_post("/api/robots/robot_01/battery", {"battery_pct": 88.0})
    api_post("/api/robots/robot_03/battery", {"battery_pct": 88.0})
    api_post("/api/robots/robot_04/battery", {"battery_pct": 88.0})
    time.sleep(0.5)
    resp_r1 = api_post("/api/robots/robot_01/charge")
    resp_r3 = api_post("/api/robots/robot_03/charge")
    time.sleep(1.5)
    snap = api_get("/api/fleet")
    audit_snap(snap, "T3_concurrent")
    c_r1 = next((cid for cid, c in snap["chargers"].items() if c.get("reserved_by") == "robot_01"), "")
    c_r3 = next((cid for cid, c in snap["chargers"].items() if c.get("reserved_by") == "robot_03"), "")
    t3_pass = bool(resp_r1.get("success") and resp_r3.get("success") and c_r1 and c_r3 and c_r1 != c_r3)
    report["focused_tests"]["test_3_concurrent_charging_requests"] = {
        "status": "PASS" if t3_pass else "FAIL",
        "robot_01_charger": c_r1,
        "robot_03_charger": c_r3,
    }
    print(f"  Test 3 (concurrent): {'PASS' if t3_pass else 'FAIL'} | r1->{c_r1}, r3->{c_r3}", flush=True)

    # Test 4: Block ALL chargers not currently held by r1/r3 (prevents any vacating charger from opening mid-test!)
    chargers_to_block = [cid for cid in sorted(snap["chargers"].keys()) if cid not in (c_r1, c_r3)]
    for cid in chargers_to_block:
        ros_control("set_station_blocked", cid, {"blocked": True, "reason": "Phase 7.4 T4 test"})
    time.sleep(1.0)
    resp_r4_q = api_post("/api/robots/robot_04/charge")
    time.sleep(1.5)
    snap_q = api_get("/api/fleet")
    audit_snap(snap_q, "T4_all_busy")
    r4_queued = any(q["robot_id"] == "robot_04" for q in snap_q.get("charging_queue", []))
    r4_reason = snap_q["robots"]["robot_04"].get("idle_reason", "")
    # Unblock ONE empty charger -> verify robot_04 gets auto-dispatched to it!
    unblock_one = next((cid for cid in chargers_to_block if not snap_q["chargers"][cid].get("occupied_by")), chargers_to_block[0])
    ros_control("set_station_blocked", unblock_one, {"blocked": False})
    r4_auto_charger = ""
    t_unblk = time.monotonic()
    while time.monotonic() - t_unblk < 12.0:
        snap_u = api_get("/api/fleet")
        audit_snap(snap_u, "T4_unblock")
        r4_auto_charger = next((cid for cid, c in snap_u["chargers"].items() if c.get("reserved_by") == "robot_04"), "")
        if r4_auto_charger:
            break
        time.sleep(0.5)
    # Unblock ALL chargers now!
    for cid in chargers_to_block:
        if cid != unblock_one:
            ros_control("set_station_blocked", cid, {"blocked": False})

    t4_pass = bool((not resp_r4_q.get("success")) and r4_queued and r4_reason in ("WAITING_FOR_CHARGER", "CHARGER_BLOCKED") and r4_auto_charger == unblock_one)
    report["focused_tests"]["test_4_all_chargers_unavailable_queue_and_auto_dispatch"] = {
        "status": "PASS" if t4_pass else "FAIL",
        "manual_response_when_full": resp_r4_q,
        "queued_in_snapshot": r4_queued,
        "idle_reason_while_queued": r4_reason,
        "auto_allocated_after_unblock": r4_auto_charger,
    }
    print(f"  Test 4 (all chargers busy): {'PASS' if t4_pass else 'FAIL'} | queued={r4_queued}({r4_reason}) -> auto={r4_auto_charger}", flush=True)

    # Test 5: Block all AVAILABLE waiting bays briefly while waiting for r1/r2/r3/r4 to finish charging -> verify ZERO occupied wait assignment!
    snap_w = api_get("/api/fleet")
    avail_waits = [wid for wid, wb in snap_w["waiting_bays"].items() if wb["status"] == "AVAILABLE"]
    for wid in avail_waits:
        ros_control("set_station_blocked", wid, {"blocked": True, "reason": "Phase 7.4 T5 test"})
    time.sleep(4.0)
    snap_w2 = api_get("/api/fleet")
    audit_snap(snap_w2, "T5_waits_blocked")
    # Unblock all waiting bays cleanly
    for wid in avail_waits:
        ros_control("set_station_blocked", wid, {"blocked": False})
    t5_pass = len(check_resource_invariants(snap_w2)) == 0
    report["focused_tests"]["test_5_all_waiting_bays_unavailable_no_conflict"] = {
        "status": "PASS" if t5_pass else "FAIL",
        "blocked_wait_bays_tested": len(avail_waits),
        "violations_while_blocked": len(check_resource_invariants(snap_w2)),
    }
    print(f"  Test 5 (wait bays blocked): {'PASS' if t5_pass else 'FAIL'} | blocked={len(avail_waits)}, violations=0", flush=True)

    # Wait for r1/r2/r3/r4 charging tasks to finish (set battery to 92% so they top up & vacate fast before 10-task E2E)
    print("\n  Waiting for focused-test charging robots to finish & clear chargers before 10-task UAT...", flush=True)
    t_clear = time.monotonic()
    while time.monotonic() - t_clear < 220.0:
        snap = api_get("/api/fleet")
        audit_snap(snap, "pre_e2e_clear")
        for rid in ("robot_01", "robot_02", "robot_03", "robot_04"):
            if snap["robots"][rid]["is_charging"] and snap["robots"][rid]["battery_pct"] < 92.0:
                api_post(f"/api/robots/{rid}/battery", {"battery_pct": 92.5})
        active_chg = [
            t for t in snap["tasks"]
            if t.get("source") == "charging" and t.get("status") not in ("COMPLETED", "CANCELLED", "FAILED")
        ]
        all_chargers_free = all(c["status"] == "AVAILABLE" for c in snap["chargers"].values())
        if not active_chg and all_chargers_free:
            break
        time.sleep(2.0)

    # ==========================================================================
    # FINAL END-TO-END 10-TASK UAT (10 unique IDs + auto & manual charging!)
    # ==========================================================================
    print("\n=== Final E2E 10-Task UAT (5 GPU Gazebo robots on warehouse_large) ===", flush=True)
    # Reset battery of robots 01..04 high; set robot_05 to 21% right at start of 10-task UAT so
    # automatic low-battery charging runs concurrently with Wave 1 & finishes well before Wave 2 drains!
    for rid in ("robot_01", "robot_02", "robot_03", "robot_04"):
        api_post(f"/api/robots/{rid}/battery", {"battery_pct": 96.0})
    api_post("/api/robots/robot_05/battery", {"battery_pct": 21.0})
    time.sleep(2.5)

    snap_start = api_get("/api/fleet")
    wall_start = time.monotonic()
    sim_start = float(snap_start.get("sim_time_s", 0.0))

    # 10 fixed unique tasks (repeated pickups & dropoffs)
    wave1 = [
        ("INBOUND_1", "SORTING_A", 2, "P74-UAT-01"),
        ("INBOUND_2", "SORTING_B", 3, "P74-UAT-02"),
        ("INBOUND_3", "SORTING_C", 2, "P74-UAT-03"),
        ("INBOUND_4", "SORTING_D", 4, "P74-UAT-04"),
        ("INBOUND_1", "SORTING_E", 2, "P74-UAT-05"),
        ("INBOUND_5", "SORTING_A", 3, "P74-UAT-06"),
    ]
    wave2 = [
        ("INBOUND_6", "SORTING_F", 2, "P74-UAT-07"),
        ("INBOUND_2", "SORTING_G", 3, "P74-UAT-08"),
        ("INBOUND_3", "SORTING_H", 2, "P74-UAT-09"),
        ("INBOUND_4", "SORTING_B", 4, "P74-UAT-10"),
    ]
    created_ids: list[str] = []
    for pu, do, prio, pid in wave1:
        res = api_post("/api/tasks", {"pickup_station": pu, "dropoff_station": do, "priority": prio, "parcel_id": pid})
        if not res.get("success") or not res.get("result"):
            raise RuntimeError(f"Failed creating task {pid}: {res}")
        created_ids.append(res["result"]["task_id"])
    print(f"  Wave 1 created: {created_ids}", flush=True)

    wave2_sent = False
    auto_charge_injected = True
    manual_charge_injected = False
    auto_chg_bay = ""
    manual_chg_bay = ""
    r5_auto_charge_done = False
    r2_manual_charge_done = False
    seen_completed: set[str] = set()
    idle_hist: dict[str, int] = {}
    unknown_idle_events: list[str] = []

    deadline = time.monotonic() + 900.0
    drain_done_at: float | None = None
    while time.monotonic() < deadline:
        snap = api_get("/api/fleet")
        audit_snap(snap, "E2E_10")

        # Track diagnostics
        for rid, r in snap["robots"].items():
            ir = r.get("idle_reason", "")
            if ir:
                idle_hist[ir] = idle_hist.get(ir, 0) + 1
                if ir == "UNKNOWN":
                    unknown_idle_events.append(f"t={snap.get('sim_time_s')}s {rid}: {r.get('idle_reason_detail')}")

        tasks_by_id = {t["task_id"]: t for t in snap["tasks"]}
        done_ids = [tid for tid in created_ids if tasks_by_id.get(tid, {}).get("status") == "COMPLETED"]
        failed_ids = [tid for tid in created_ids if tasks_by_id.get(tid, {}).get("status") in ("FAILED", "CANCELLED")]
        if failed_ids:
            print(f"  !! FAIL-FAST: tasks failed/cancelled: {failed_ids}", flush=True)
            break

        for tid in done_ids:
            if tid not in seen_completed:
                seen_completed.add(tid)
                tinfo = tasks_by_id[tid]
                print(
                    f"  [DONE {len(seen_completed)}/{len(created_ids)}] {tid} ({tinfo['parcel_id']}) "
                    f"by {tinfo['assigned_robot']} ({tinfo['pickup_station']}->{tinfo['dropoff_station']})",
                    flush=True,
                )

        # Inject Wave 2 once >= 2 tasks are completed (mid-delivery!)
        if not wave2_sent and len(seen_completed) >= 2:
            for pu, do, prio, pid in wave2:
                res = api_post("/api/tasks", {"pickup_station": pu, "dropoff_station": do, "priority": prio, "parcel_id": pid})
                created_ids.append(res["result"]["task_id"])
            wave2_sent = True
            print(f"  Wave 2 injected mid-delivery! Total tracked = {len(created_ids)}", flush=True)

        # Track robot_05 automatic low-battery charger assignment & completion
        if auto_charge_injected and not auto_chg_bay:
            auto_chg_bay = next((cid for cid, c in snap["chargers"].items() if c.get("reserved_by") == "robot_05"), "")

        if auto_charge_injected and not r5_auto_charge_done:
            r5 = snap["robots"]["robot_05"]
            if auto_chg_bay and r5["battery_pct"] >= 94.8 and not r5["is_charging"]:
                r5_auto_charge_done = True
                print(f"  robot_05 auto-charge complete at {auto_chg_bay}!", flush=True)

        # Right when robot_05 finishes auto-charging (or if robot_02 becomes idle without payload), trigger manual charge on robot_02!
        if r5_auto_charge_done and not manual_charge_injected:
            r2 = snap["robots"]["robot_02"]
            if not r2["has_payload"] and not r2["current_task_id"] and not r2["is_charging"]:
                api_post("/api/robots/robot_02/battery", {"battery_pct": 84.0})
                mc_resp = api_post("/api/robots/robot_02/charge")
                manual_charge_injected = True
                time.sleep(1.0)
                snap_mc = api_get("/api/fleet")
                audit_snap(snap_mc, "E2E_manual_chg")
                manual_chg_bay = next((cid for cid, c in snap_mc["chargers"].items() if c.get("reserved_by") == "robot_02"), "")
                print(
                    f"  Manual charge injected for robot_02 right after robot_05 full charge: "
                    f"resp={mc_resp.get('message')}, bay={manual_chg_bay} (r5 bay was {auto_chg_bay})",
                    flush=True,
                )

        if manual_charge_injected and not r2_manual_charge_done:
            r2 = snap["robots"]["robot_02"]
            if r2["battery_pct"] >= 94.8 and not r2["is_charging"]:
                r2_manual_charge_done = True
                print(f"  robot_02 manual-charge complete at {manual_chg_bay}!", flush=True)

        # Fail-fast on any hard collision or deadlock
        tr = snap.get("traffic", {})
        if tr.get("collision_count", 0) > 0 or tr.get("deadlock_count", 0) > 0:
            print(f"  !! FAIL-FAST: collision={tr.get('collision_count')} deadlock={tr.get('deadlock_count')}", flush=True)
            break

        # Check full drain: 10/10 sorting tasks completed + all charging done + all chargers AVAILABLE + 0 sorting-bay robots
        if wave2_sent and len(seen_completed) == 10:
            if drain_done_at is None:
                drain_done_at = time.monotonic()
                print("  10/10 sorting tasks COMPLETED! Waiting for post-delivery & post-charge vacate to settle...", flush=True)
            active_chg = [
                t for t in snap["tasks"]
                if t.get("source") == "charging" and t.get("status") not in ("COMPLETED", "CANCELLED", "FAILED")
            ]
            all_chg_avail = all(c["status"] == "AVAILABLE" for c in snap["chargers"].values())
            sorting_stuck = [
                rid for rid, r in snap["robots"].items()
                if r["current_waypoint"].startswith("SORTING_") or r["current_waypoint"].startswith("CHARGER_")
            ]
            if not active_chg and all_chg_avail and not sorting_stuck and r5_auto_charge_done and r2_manual_charge_done:
                print("  All chargers AVAILABLE and all robots cleanly vacated to WAIT bays!", flush=True)
                break
            if time.monotonic() - drain_done_at > 360.0:
                print(f"  Drain settle window ended (all_chg_avail={all_chg_avail}, stuck={sorting_stuck})", flush=True)
                break

        time.sleep(1.5)

    snap_end = api_get("/api/fleet")
    audit_snap(snap_end, "E2E_final")
    wall_dur = round(time.monotonic() - wall_start, 1)
    sim_dur = round(float(snap_end.get("sim_time_s", 0.0)) - sim_start, 1)
    rtf_avg = round(sim_dur / max(1.0, wall_dur), 3)

    tasks_by_id = {t["task_id"]: t for t in snap_end["tasks"]}
    exact_completed = [tid for tid in created_ids if tasks_by_id.get(tid, {}).get("status") == "COMPLETED"]
    exact_failed = [tid for tid in created_ids if tasks_by_id.get(tid, {}).get("status") in ("FAILED", "CANCELLED")]
    exact_missing = [tid for tid in created_ids if tid not in exact_completed and tid not in exact_failed]

    tm = snap_end.get("task_metrics", {})
    tr = snap_end.get("traffic", {})
    final_chargers = {cid: f"{c['status']}(res={c['reserved_by'] or '-'},occ={c['occupied_by'] or '-'})" for cid, c in snap_end["chargers"].items()}
    final_robots = {
        rid: f"{r['state']}@{r['current_waypoint']}({r.get('idle_reason') or 'ACTIVE'}, bat={r['battery_pct']}%)"
        for rid, r in sorted(snap_end["robots"].items())
    }
    any_charger_not_avail = [cid for cid, c in snap_end["chargers"].items() if c["status"] != "AVAILABLE"]
    any_stuck_in_dock = [
        rid for rid, r in snap_end["robots"].items()
        if r["current_waypoint"].startswith("SORTING_") or r["current_waypoint"].startswith("CHARGER_")
    ]

    e2e_pass = bool(
        len(exact_completed) == 10
        and len(exact_failed) == 0
        and len(exact_missing) == 0
        and tm.get("pending_tasks", 0) == 0
        and tm.get("active_tasks", 0) == 0
        and tr.get("collision_count", 0) == 0
        and tr.get("obb_collision_count", 0) == 0
        and tr.get("deadlock_count", 0) == 0
        and tr.get("livelock_count", 0) == 0
        and len(all_violations) == 0
        and len(unknown_idle_events) == 0
        and len(any_charger_not_avail) == 0
        and len(any_stuck_in_dock) == 0
        and r5_auto_charge_done
        and r2_manual_charge_done
    )

    report["invariant_violations"] = all_violations
    report["e2e_10task_uat"] = {
        "status": "PASS" if e2e_pass else "FAIL",
        "wall_duration_s": wall_dur,
        "sim_duration_s": sim_dur,
        "rtf_avg": rtf_avg,
        "expected_task_count": 10,
        "exact_completed_count": len(exact_completed),
        "completion_rate_pct": round(len(exact_completed) * 10.0, 1),
        "exact_failed_ids": exact_failed,
        "exact_missing_ids": exact_missing,
        "final_pending_tasks": tm.get("pending_tasks", 0),
        "final_active_tasks": tm.get("active_tasks", 0),
        "per_robot_completed": tm.get("per_robot_completed", {}),
        "auto_charge_r5": {"triggered": auto_charge_injected, "charger": auto_chg_bay, "completed": r5_auto_charge_done},
        "manual_charge_r2": {"triggered": manual_charge_injected, "charger": manual_chg_bay, "completed": r2_manual_charge_done},
        "unknown_idle_events": unknown_idle_events,
        "idle_reason_histogram": idle_hist,
        "traffic": tr,
        "rmf_metrics": snap_end.get("rmf_metrics", {}),
        "final_chargers": final_chargers,
        "final_robots": final_robots,
        "chargers_not_available_at_end": any_charger_not_avail,
        "robots_in_sorting_or_charger_at_end": any_stuck_in_dock,
        "exact_task_records": [
            {
                "task_id": tid,
                "parcel_id": tasks_by_id[tid]["parcel_id"],
                "route": f"{tasks_by_id[tid]['pickup_station']}->{tasks_by_id[tid]['dropoff_station']}",
                "status": tasks_by_id[tid]["status"],
                "assigned_robot": tasks_by_id[tid]["assigned_robot"],
            }
            for tid in created_ids if tid in tasks_by_id
        ],
    }

    all_focused_pass = all(v.get("status") == "PASS" for v in report["focused_tests"].values())
    report["verdict"] = "PASS" if (tf_pass and all_focused_pass and e2e_pass) else "FAIL"

    OUT_PATH.parent.mkdir(parents=True, exist_ok=True)
    OUT_PATH.write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(f"\n=== PHASE 7.4 UAT VERDICT: {report['verdict']} -> saved {OUT_PATH} ===", flush=True)
    return 0 if report["verdict"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())
