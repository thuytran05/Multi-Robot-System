"""Unit & integration tests for TrafficCoordinator and TaskEngine."""

from pathlib import Path
import sys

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

    # Second robot must yield for the same intersection
    ok2, blocker, ctype = tc.request_step_clearance("robot_02", "I_NARROW_MID", "I_W_MID", poses)
    assert ok2 is False
    assert blocker == "robot_01"
    assert ctype == "INTERSECTION"

    # Once robot_01 releases intersection, robot_02 can proceed
    tc.release_waypoint("robot_01", "I_W_MID")
    ok3, _, _ = tc.request_step_clearance("robot_02", "I_NARROW_MID", "I_W_MID", poses)
    assert ok3 is True


def test_narrow_aisle_head_on_mutex():
    tc = TrafficCoordinator(LAYOUT)
    # robot_01 at south entrance, robot_02 approaching from north (not standing on I_NARROW_MID)
    poses = {"robot_01": (8.85, 2.0), "robot_02": (8.85, 13.0)}

    # robot_01 enters narrow aisle northbound (I_NARROW_S -> I_NARROW_MID)
    ok1, _, _ = tc.request_step_clearance("robot_01", "I_NARROW_S", "I_NARROW_MID", poses)
    assert ok1 is True
    assert tc.mutex_owners.get("narrow_aisle_south") == "robot_01"

    # robot_02 attempting opposite direction must be blocked by narrow_aisle mutex!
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

    # Faulted robot keeps its zone locked so others route around it
    tc.update_occupied_zones({"robot_01": (8.85, 7.5)}, faulted_robots={"robot_01"})
    assert "I_NARROW_MID" in tc.blocked_zones
    route = tc.plan_route("I_NARROW_S", "I_NARROW_N")
    assert "I_NARROW_MID" not in route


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

    # Battery guard: robot_01 is closer but low battery (20%), so robot_02 (85%) MUST be chosen!
    task = e1.create_task("INBOUND_1", "SORTING_A", priority=3)
    robots = {
        "robot_01": {"state": "IDLE", "x": 1.5, "y": 4.0, "battery_pct": 20.0, "connected": True, "software_stopped": False},
        "robot_02": {"state": "IDLE", "x": 12.0, "y": 2.0, "battery_pct": 85.0, "connected": True, "software_stopped": False},
    }
    chosen = e1.select_best_robot(task, robots, [(4.5, 14.0)])
    assert chosen == "robot_02"

    # Pause, resume, cancel lifecycle
    assert e1.pause_task(task.task_id)[0] is True
    assert task.status == "PAUSED"
    assert e1.resume_task(task.task_id)[0] is True
    assert task.status == "PENDING"
    assert e1.cancel_task(task.task_id)[0] is True
    assert task.status == "CANCELLED"
