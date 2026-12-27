"""
Legacy standalone unit tests for TrafficCoordinator graph/mutex utilities and TaskEngine WMS logic.

NOTE (Phase 7.2 Section 9 separation):
  - In production runtime, Open-RMF (`rmf_traffic_schedule`, `rmf_traffic_blockade`, `EasyFullControl`,
    `rmf_task_dispatcher`) is the single authority for multi-robot routing, bidding, and traffic negotiation.
  - These unit tests validate standalone `TrafficCoordinator` safety auditing (OBB/proximity collision,
    no-progress, livelock, blocked-zone routing) and `TaskEngine` deterministic WMS state machine logic.
  - Live native Open-RMF integration & continuous multi-task execution are validated separately by
    `tests/test_rmf_hardening.py` and `scripts/run_phase79_validation.py`.
"""

from pathlib import Path
import sys
import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "ros2_ws/src/amr_fleet_adapter"))
sys.path.insert(0, str(ROOT / "ros2_ws/src/amr_task_manager"))

from amr_fleet_adapter.traffic_coordinator import TrafficCoordinator
from amr_task_manager.task_engine import TaskEngine

LAYOUT = ROOT / "config/warehouse/warehouse_layout.yaml"


def test_intersection_conflict_hold_and_release():
    tc = TrafficCoordinator(LAYOUT)
    poses = {"robot_01": (2.8, 4.0), "robot_02": (8.85, 7.5)}

    ok1, _, _ = tc.request_step_clearance("robot_01", "I_W_S", "I_W_MID", poses)
    assert ok1 is True

    ok2, blocker, ctype = tc.request_step_clearance("robot_02", "I_NARROW_MID", "I_W_MID", poses)
    assert ok2 is False
    assert blocker == "robot_01"
    assert ctype == "INTERSECTION"

    tc.release_waypoint("robot_01", "I_W_MID")
    ok3, _, _ = tc.request_step_clearance("robot_02", "I_NARROW_MID", "I_W_MID", poses)
    assert ok3 is True


def test_narrow_aisle_head_on_mutex():
    tc = TrafficCoordinator(LAYOUT)
    poses = {"robot_01": (8.85, 2.0), "robot_02": (8.85, 13.0)}

    ok1, _, _ = tc.request_step_clearance("robot_01", "I_NARROW_S", "I_NARROW_MID", poses)
    assert ok1 is True
    assert tc.mutex_owners.get("narrow_aisle_south") == "robot_01"

    ok2, blocker, ctype = tc.request_step_clearance("robot_02", "I_NARROW_MID", "I_NARROW_S", poses)
    assert ok2 is False
    assert blocker == "robot_01"
    assert ctype == "NARROW_AISLE"


def test_deadlock_detection_and_faulted_zone_lock():
    tc = TrafficCoordinator(LAYOUT)
    tc.wait_for = {"robot_01": "robot_02", "robot_02": "robot_01"}
    victims = tc.detect_and_resolve_deadlocks()
    assert victims == ["robot_02"]
    assert tc.deadlock_count == 1

    tc.update_occupied_zones({"robot_01": (8.85, 7.5)}, faulted_robots={"robot_01"})
    assert "I_NARROW_MID" in tc.blocked_zones
    route = tc.plan_route("I_NARROW_S", "I_NARROW_N")
    assert "I_NARROW_MID" not in route


def test_progress_no_progress_livelock_and_collision_thresholds():
    tc = TrafficCoordinator(LAYOUT, no_progress_timeout_s=10.0)
    # 0.58m -> near-miss (< 0.65m), not collision (>= 0.50m)
    tc.update_occupied_zones({"robot_01": (5.0, 2.0), "robot_02": (5.58, 2.0)}, set())
    assert tc.collision_count == 0
    assert tc.near_miss_count == 1
    assert tc.min_inter_robot_dist_m == pytest.approx(0.58, abs=0.01)

    # 0.45m -> hard collision (< 0.50m)
    tc.update_occupied_zones({"robot_01": (5.0, 2.0), "robot_02": (5.45, 2.0)}, set())
    assert tc.collision_count == 1

    # No-progress timeout detection (robot stuck at same coordinate for >10s)
    stalled0, _ = tc.monitor_progress(0.0, {"robot_01": (4.5, 2.0)}, {"robot_01": "I_S_W1"})
    assert stalled0 == []
    stalled1, _ = tc.monitor_progress(12.0, {"robot_01": (4.55, 2.0)}, {"robot_01": "I_S_W1"})
    assert stalled1 == ["robot_01"]
    assert tc.no_progress_count == 1

    # Livelock detection (oscillating A -> B -> A -> B -> A -> B within 30s)
    for idx, wp in enumerate(["I_W_S", "I_W_MID", "I_W_S", "I_W_MID", "I_W_S", "I_W_MID"]):
        _, live = tc.monitor_progress(20.0 + idx * 2.0, {"robot_02": (2.8 + idx * 0.3, 4.0)}, {"robot_02": wp})
    assert "robot_02" in live
    assert tc.livelock_count == 1


def test_deterministic_seeded_wms_and_battery_guard():
    coords = {
        "INBOUND_1": (1.3, 4.0),
        "INBOUND_2": (1.3, 7.5),
        "SORTING_A": (18.7, 3.5),
        "SORTING_B": (18.7, 6.2),
    }
    e1 = TaskEngine(["INBOUND_1", "INBOUND_2"], ["SORTING_A", "SORTING_B"], coords, seed=99)
    e2 = TaskEngine(["INBOUND_1", "INBOUND_2"], ["SORTING_A", "SORTING_B"], coords, seed=99)

    seq1 = [(t.pickup_station, t.dropoff_station, t.priority) for t in [e1.generate_auto_task() for _ in range(5)]]
    seq2 = [(t.pickup_station, t.dropoff_station, t.priority) for t in [e2.generate_auto_task() for _ in range(5)]]
    assert seq1 == seq2

    task = e1.create_task("INBOUND_1", "SORTING_A", priority=3)
    robots = {
        "robot_01": {"state": "IDLE", "x": 1.5, "y": 4.0, "battery_pct": 20.0, "connected": True, "software_stopped": False},
        "robot_02": {"state": "IDLE", "x": 12.0, "y": 2.0, "battery_pct": 85.0, "connected": True, "software_stopped": False},
    }
    chosen = e1.select_best_robot(task, robots, [(4.5, 14.0)])
    assert chosen == "robot_02"

    # Pause/resume preserves exact status including IN_TRANSIT
    task.assigned_robot = "robot_02"
    task.status = "IN_TRANSIT"
    task.phase = "TO_DROPOFF"
    task.payload_picked_up = True
    assert e1.pause_task(task.task_id)[0] is True
    assert task.status == "PAUSED"
    assert e1.resume_task(task.task_id)[0] is True
    assert task.status == "IN_TRANSIT"

    # Payload integrity: cannot silently cancel while carrying parcel!
    ok_cancel, msg_cancel = e1.cancel_task(task.task_id)
    assert ok_cancel is False
    assert "carrying parcel" in msg_cancel

    # Duplicate active parcel_id rejected
    with pytest.raises(ValueError):
        e1.create_task("INBOUND_1", "SORTING_B", parcel_id=task.parcel_id)

    # Starvation detection & priority aging boost
    t_old = e1.create_task("INBOUND_2", "SORTING_B", priority=1, now_s=100.0)
    starved = e1.check_starvation(now_s=200.0)
    assert len(starved) == 1
    assert starved[0].task_id == t_old.task_id
    assert t_old.priority == 2
    assert e1.starvation_count == 1
