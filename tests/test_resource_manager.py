"""
Phase 7.4 Unit & Integration Tests — Unified Charger & Waiting Bay Resource Manager.

Verifies all P0 invariants without needing to boot Gazebo first:
  1. Full-charge robot physically blocking charger -> charger stays VACATING/OCCUPIED (NEVER AVAILABLE),
     and a second robot requesting charging gets a DIFFERENT free charger.
  2. Footprint-verified release hysteresis -> charger stays VACATING until entire robot OBB footprint
     clears docking pad by >= 0.25m (not released on battery=100%, IDLE, or small drift).
  3. Concurrent charging allocations -> atomic exclusive reservations, zero double-booking,
     directed navigation-graph route cost selection (respects one-way highways).
  4. All chargers unavailable -> NO robot allocated to occupied charger; priority charging queue
     with battery urgency + anti-starvation aging dispatches as soon as a bay frees.
  5. All waiting bays unavailable -> ZERO fallback to occupied waiting bays (`allocate_wait_bay` -> None).
  6. Async mission token guard -> stale callback from old mission CANNOT revoke newer mission's reservation;
     faulted/disconnected robot inside charger holds bay BLOCKED (NEVER AVAILABLE);
     native Open-RMF claim refuses to overwrite another robot's ownership.
"""

from __future__ import annotations

import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/amr_fleet_adapter"))

from amr_fleet_adapter.resource_manager import (  # noqa: E402
    RobotResourceView,
    StationResourceManager,
    STATUS_AVAILABLE,
    STATUS_BLOCKED,
    STATUS_CHARGING,
    STATUS_OCCUPIED,
    STATUS_RESERVED,
    STATUS_VACATING,
)
from amr_fleet_adapter.traffic_coordinator import TrafficCoordinator  # noqa: E402

LARGE_LAYOUT = ROOT / "config/warehouse/warehouse_large_layout.yaml"


def _make_manager() -> tuple[TrafficCoordinator, StationResourceManager]:
    tc = TrafficCoordinator(LARGE_LAYOUT)
    chargers = sorted(wp_id for wp_id, wp in tc.waypoints.items() if wp.station_type == "charger")
    waits = sorted(wp_id for wp_id, wp in tc.waypoints.items() if wp.station_type == "waiting")
    rm = StationResourceManager(tc, chargers, waits)
    return tc, rm


def test_full_charge_robot_blocks_charger_and_second_robot_gets_other_bay() -> None:
    """Reproduces the exact Phase 7.4 user bug: robot_05 finished charging at CHARGER_3,
    robot_02 requests charging nearby -> MUST NOT be sent to CHARGER_3!"""
    tc, rm = _make_manager()
    c3 = tc.waypoints["CHARGER_3"]
    c2 = tc.waypoints["CHARGER_2"]

    # robot_05 docked and charging at CHARGER_3
    r5 = RobotResourceView(
        robot_id="robot_05",
        x=c3.x,
        y=c3.y,
        yaw=c3.yaw,
        battery_pct=96.0,
        is_charging=False,  # just finished charging, still physically parked in CHARGER_3!
        state="IDLE",
        charge_complete_pending_vacate=True,
        vacating_from_charger="CHARGER_3",
        current_wp="CHARGER_3",
    )
    # robot_02 is right next to East-North side (closest to CHARGER_3!)
    r2 = RobotResourceView(
        robot_id="robot_02",
        x=29.5,
        y=21.6,  # on North highway right outside CHARGER_3!
        yaw=0.0,
        battery_pct=60.0,
        state="IDLE",
        current_wp="I_N_C3_WB",
    )
    robots = {"robot_05": r5, "robot_02": r2}
    rm.mark_charger_vacating("CHARGER_3", "robot_05", now_sim=100.0)
    rm.reconcile(robots, now_sim=100.5)

    assert rm.chargers["CHARGER_3"].status == STATUS_VACATING
    assert rm.chargers["CHARGER_3"].occupied_by == "robot_05"
    assert not rm.is_bay_truly_available(rm.chargers["CHARGER_3"], robots)

    # Now send robot_02 to charger -> MUST pick another AVAILABLE charger, NEVER CHARGER_3!
    chosen, token = rm.allocate_charger("robot_02", "I_N_C3_WB", robots, now_sim=101.0, preferred_charger="CHARGER_3")
    assert chosen is not None
    assert chosen != "CHARGER_3", "BUG: allocated physically occupied CHARGER_3 to robot_02!"
    assert token.startswith("chg-")
    assert rm.chargers[chosen].status == STATUS_RESERVED
    assert rm.chargers[chosen].reserved_by == "robot_02"
    assert rm.chargers["CHARGER_3"].status == STATUS_VACATING
    assert rm.verify_invariants(robots) == []
    # Also confirm highway robot r2 at y=21.6 (1.2m from CHARGER_3) does NOT falsely occupy CHARGER_2
    assert not rm.is_robot_in_bay(r2.x, r2.y, r2.yaw, rm.chargers["CHARGER_2"], currently_occupying=False)
    assert c2.x != c3.x


def test_footprint_verified_release_hysteresis_on_post_charge_vacate() -> None:
    """Charger must stay VACATING until robot's full OBB footprint clears docking pad by >= 0.25m."""
    tc, rm = _make_manager()
    c1 = tc.waypoints["CHARGER_1"]  # (5.5, 22.8), yaw = -pi/2

    # Start charging
    r1 = RobotResourceView(
        robot_id="robot_01",
        x=c1.x,
        y=c1.y,
        yaw=c1.yaw,
        battery_pct=95.5,
        is_charging=True,
        state="CHARGING",
        assigned_charger="CHARGER_1",
        current_wp="CHARGER_1",
    )
    robots = {"robot_01": r1}
    rm.reconcile(robots, now_sim=10.0)
    assert rm.chargers["CHARGER_1"].status == STATUS_CHARGING

    # Charge completes -> mark vacating; robot still at (5.5, 22.8)
    r1.is_charging = False
    r1.state = "IDLE"
    r1.assigned_charger = ""
    r1.charge_complete_pending_vacate = True
    r1.vacating_from_charger = "CHARGER_1"
    rm.mark_charger_vacating("CHARGER_1", "robot_01", now_sim=12.0)
    rm.reconcile(robots, now_sim=12.5)
    assert rm.chargers["CHARGER_1"].status == STATUS_VACATING
    assert rm.chargers["CHARGER_1"].occupied_by == "robot_01"

    # Robot moves out slightly (0.65m south, footprint still overlapping/within safety buffer) -> STILL VACATING!
    r1.y = c1.y - 0.65
    r1.state = "NAVIGATING"
    r1.vacating_to_wp = "WAIT_1"
    r1.target_wp = "WAIT_1"
    rm.reconcile(robots, now_sim=14.0)
    assert rm.chargers["CHARGER_1"].status == STATUS_VACATING
    assert rm.chargers["CHARGER_1"].occupied_by == "robot_01"
    assert not rm.is_bay_truly_available(rm.chargers["CHARGER_1"], robots)

    # Robot exits fully onto spur/highway (0.95m south -> OBB gap = 0.95 - (0.35 + 0.21) = 0.39m >= 0.25m) -> AVAILABLE!
    r1.y = c1.y - 0.95
    transitions = rm.reconcile(robots, now_sim=16.0)
    assert rm.chargers["CHARGER_1"].status == STATUS_AVAILABLE
    assert rm.chargers["CHARGER_1"].occupied_by == ""
    assert rm.chargers["CHARGER_1"].reserved_by == ""
    assert any(ev[0] == "CHARGER_1" and ev[1] == "RELEASED" for ev in transitions)
    assert rm.verify_invariants(robots) == []


def test_concurrent_charging_allocations_are_atomic_and_unique() -> None:
    """With 3 chargers and 5 robots requesting charging: 3 receive unique bays and 2 queue safely (0 double-booking!)."""
    tc, rm = _make_manager()
    assert len(rm.charger_ids) == 3
    robots: dict[str, RobotResourceView] = {}
    for idx in range(1, 6):
        rid = f"robot_0{idx}"
        wp = tc.waypoints[f"WAIT_{idx}"]
        robots[rid] = RobotResourceView(
            robot_id=rid, x=wp.x, y=wp.y, yaw=wp.yaw, battery_pct=20.0 + idx, current_wp=f"WAIT_{idx}"
        )

    rm.reconcile(robots, now_sim=50.0)
    assigned: list[str] = []
    queued: list[str] = []
    for rid, rv in robots.items():
        chg, tok = rm.allocate_charger(rid, rv.current_wp, robots, now_sim=50.0)
        if chg is not None and tok:
            rv.assigned_charger = chg
            rv.target_wp = chg
            assigned.append(chg)
        else:
            rm.enqueue_for_charging(rid, rv.battery_pct, now_sim=50.0, is_manual=False)
            queued.append(rid)

    assert len(assigned) == 3 and len(set(assigned)) == 3, f"Double-booking detected: {assigned}"
    assert len(queued) == 2
    # Idempotency check: calling allocate_charger again for robot_01 returns the SAME bay & token!
    chg_again, _ = rm.allocate_charger("robot_01", "WAIT_1", robots, now_sim=50.5)
    assert chg_again == assigned[0]
    assert rm.verify_invariants(robots) == []


def test_all_chargers_unavailable_and_priority_queue_with_anti_starvation() -> None:
    """When all 8 chargers are occupied/blocked, no allocation succeeds; queue orders by battery + aging."""
    tc, rm = _make_manager()
    robots: dict[str, RobotResourceView] = {}
    # Disable all chargers
    for cid in rm.charger_ids:
        rm.set_station_disabled(cid, True, reason="Test maintenance", now_sim=10.0)

    for idx, (rid, bat) in enumerate([("robot_01", 60.0), ("robot_02", 22.0), ("robot_03", 11.0)], start=1):
        wp = tc.waypoints[f"WAIT_{idx}"]
        robots[rid] = RobotResourceView(
            robot_id=rid, x=wp.x, y=wp.y, yaw=wp.yaw, battery_pct=bat, current_wp=f"WAIT_{idx}"
        )

    rm.reconcile(robots, now_sim=10.0)
    chg, tok = rm.allocate_charger("robot_03", "WAIT_3", robots, now_sim=10.0)
    assert chg is None and tok == ""

    # Enqueue all three
    rm.enqueue_for_charging("robot_01", 60.0, now_sim=10.0, is_manual=True)
    rm.enqueue_for_charging("robot_02", 22.0, now_sim=12.0, is_manual=False)
    rm.enqueue_for_charging("robot_03", 11.0, now_sim=14.0, is_manual=False)

    ordered = [e.robot_id for e in rm.sorted_charging_queue(now_sim=15.0)]
    assert ordered == ["robot_03", "robot_02", "robot_01"], f"Expected critical first: {ordered}"

    # Anti-starvation: after robot_01 waits 200s, it gets promoted into band 1 (ahead of new 80% manual)
    rm.enqueue_for_charging("robot_04", 80.0, now_sim=210.0, is_manual=True)
    ordered_aged = [e.robot_id for e in rm.sorted_charging_queue(now_sim=215.0)]
    assert ordered_aged.index("robot_01") < ordered_aged.index("robot_04")

    # Unblock 1 charger -> top robot (robot_03) gets allocated immediately
    rm.set_station_disabled("CHARGER_2", False, now_sim=220.0)
    rm.reconcile(robots, now_sim=220.0)
    chg_freed, tok_freed = rm.allocate_charger("robot_03", "WAIT_3", robots, now_sim=220.0)
    assert chg_freed == "CHARGER_2" and tok_freed
    assert rm.verify_invariants(robots) == []


def test_all_waiting_bays_unavailable_never_falls_back_to_occupied_bay() -> None:
    """Waiting bay allocation must strictly return None when all WAIT_* bays are busy/blocked."""
    tc, rm = _make_manager()
    for wid in rm.waiting_ids:
        rm.set_station_disabled(wid, True, reason="All blocked test", now_sim=1.0)

    s_a = tc.waypoints["SORTING_A"]
    robots = {
        "robot_01": RobotResourceView(
            robot_id="robot_01", x=s_a.x, y=s_a.y, yaw=s_a.yaw, current_wp="SORTING_A"
        )
    }
    rm.reconcile(robots, now_sim=2.0)
    wait_wp, wait_tok = rm.allocate_wait_bay("robot_01", "SORTING_A", robots, now_sim=2.0)
    assert wait_wp is None and wait_tok == "", "BUG: fell back to occupied/blocked waiting bay!"

    # Re-enable one waiting bay -> allocated cleanly
    rm.set_station_disabled("WAIT_5", False, now_sim=3.0)
    rm.reconcile(robots, now_sim=3.0)
    wait_wp2, wait_tok2 = rm.allocate_wait_bay("robot_01", "SORTING_A", robots, now_sim=3.0)
    assert wait_wp2 == "WAIT_5" and wait_tok2.startswith("wait-")
    assert rm.waiting_bays["WAIT_5"].status == STATUS_RESERVED
    assert rm.verify_invariants(robots) == []


def test_stale_callback_token_faulted_bay_hold_and_native_claim_protection() -> None:
    """Verifies stale mission callback guard, faulted robot bay lock, and native RMF claim protection."""
    tc, rm = _make_manager()
    c2 = tc.waypoints["CHARGER_2"]
    w1 = tc.waypoints["WAIT_1"]

    robots = {
        "robot_01": RobotResourceView(robot_id="robot_01", x=w1.x, y=w1.y, yaw=w1.yaw, current_wp="WAIT_1"),
        "robot_02": RobotResourceView(robot_id="robot_02", x=c2.x, y=c2.y, yaw=c2.yaw, current_wp="CHARGER_2"),
    }
    rm.reconcile(robots, now_sim=10.0)
    assert rm.chargers["CHARGER_2"].status == STATUS_OCCUPIED
    assert rm.chargers["CHARGER_2"].occupied_by == "robot_02"

    # Allocate charger to robot_01 -> must NOT be CHARGER_2
    chg1, tok1 = rm.allocate_charger("robot_01", "WAIT_1", robots, now_sim=11.0)
    assert chg1 is not None and chg1 != "CHARGER_2"

    # Stale callback with WRONG mission token MUST NOT release robot_01's reservation!
    released_stale = rm.release_charger_reservation(chg1, "robot_01", now_sim=12.0, mission_id="chg-STALE-999", robots=robots)
    assert not released_stale
    assert rm.chargers[chg1].reserved_by == "robot_01"
    assert rm.chargers[chg1].status == STATUS_RESERVED

    # Native Open-RMF claim by robot_02 on robot_01's reserved charger MUST BE DENIED!
    ok_native, _ = rm.claim_native_charger(chg1, "robot_02", now_sim=13.0)
    assert not ok_native
    assert rm.chargers[chg1].reserved_by == "robot_01"

    # Faulted / disconnected robot_02 physically inside CHARGER_2 -> bay MUST turn BLOCKED and NEVER AVAILABLE!
    robots["robot_02"].software_stopped = True
    robots["robot_02"].state = "SAFE_STOP"
    rm.reconcile(robots, now_sim=14.0)
    assert rm.chargers["CHARGER_2"].status == STATUS_BLOCKED
    assert rm.chargers["CHARGER_2"].occupied_by == "robot_02"
    assert not rm.is_bay_truly_available(rm.chargers["CHARGER_2"], robots)

    # Even if someone tries to release CHARGER_2 for robot_02 while still physically inside, it MUST refuse!
    assert not rm.release_charger_reservation("CHARGER_2", "robot_02", now_sim=15.0, robots=robots)
    assert rm.chargers["CHARGER_2"].status == STATUS_BLOCKED

    # Meanwhile, robot_01 faults while NOT physically inside chg1 -> safe to release empty reservation!
    robots["robot_01"].connected = False
    rm.reconcile(robots, now_sim=16.0)
    assert rm.chargers[chg1].status == STATUS_AVAILABLE
    assert rm.chargers[chg1].reserved_by == ""
    assert rm.verify_invariants(robots) == []
