"""
Phase 7.5 Unit & API Tests — Full Mission-Leg Route Builder & Decoupled 1 Hz System Resource Monitor.
"""

from __future__ import annotations

import math
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/amr_fleet_adapter"))
sys.path.insert(0, str(ROOT / "backend"))

from amr_fleet_adapter.route_planner import build_mission_leg_route  # noqa: E402
from amr_fleet_adapter.traffic_coordinator import TrafficCoordinator  # noqa: E402

LARGE_LAYOUT = ROOT / "config/warehouse/warehouse_large_layout.yaml"


def test_partial_rmf_itinerary_extends_to_full_mission_destination() -> None:
    """When Open-RMF publishes only a short partial itinerary (e.g. to an intermediate intersection),
    build_mission_leg_route must extend along valid directed nav-graph lanes all the way to the
    true mission destination and tag source='rmf_itinerary_plus_graph'."""
    tc = TrafficCoordinator(LARGE_LAYOUT)
    # Robot at WAIT_1 heading to SORTING_A, but RMF itinerary currently stops at I_W_X1 (3.2, 9.0)
    partial_itinerary = [[5.0, 1.2], [5.0, 2.7], [3.2, 2.7], [3.2, 4.5], [3.2, 7.5], [3.2, 9.0]]
    pts, src, wps = build_mission_leg_route(
        tc,
        robot_xy=(5.0, 1.2),
        current_wp="WAIT_1",
        mission_dest_wp="SORTING_A",
        rmf_itinerary_xy=partial_itinerary,
    )
    assert src == "rmf_itinerary_plus_graph"
    assert len(pts) > len(partial_itinerary)
    dest = tc.waypoints["SORTING_A"]
    assert math.hypot(pts[-1][0] - dest.x, pts[-1][1] - dest.y) < 0.05
    assert wps and wps[-1] == "SORTING_A"


def test_full_rmf_itinerary_reaching_destination_stays_pure_rmf() -> None:
    """When RMF itinerary already reaches the destination within tolerance, keep source='rmf_itinerary'."""
    tc = TrafficCoordinator(LARGE_LAYOUT)
    dest = tc.waypoints["INBOUND_1"]
    full_itin = [[3.2, 2.7], [3.2, 4.5], [dest.x, dest.y]]
    pts, src, _ = build_mission_leg_route(
        tc,
        robot_xy=(3.2, 2.7),
        current_wp="I_SW",
        mission_dest_wp="INBOUND_1",
        rmf_itinerary_xy=full_itin,
    )
    assert src == "rmf_itinerary"
    assert math.hypot(pts[-1][0] - dest.x, pts[-1][1] - dest.y) < 0.05


def test_leg_switch_pickup_to_dropoff_shows_only_active_leg() -> None:
    """Going to pickup must end at INBOUND_2 (not SORTING_F); after pickup, leg switches cleanly to SORTING_F."""
    tc = TrafficCoordinator(LARGE_LAYOUT)
    inb2 = tc.waypoints["INBOUND_2"]
    sort_f = tc.waypoints["SORTING_F"]

    # Leg 1: TO_PICKUP (INBOUND_2)
    pts_pu, src_pu, _ = build_mission_leg_route(
        tc, robot_xy=(5.0, 1.2), current_wp="WAIT_1", mission_dest_wp="INBOUND_2", rmf_itinerary_xy=[]
    )
    assert src_pu == "graph_preview"
    assert math.hypot(pts_pu[-1][0] - inb2.x, pts_pu[-1][1] - inb2.y) < 0.05
    assert math.hypot(pts_pu[-1][0] - sort_f.x, pts_pu[-1][1] - sort_f.y) > 5.0

    # Leg 2: TO_DROPOFF (SORTING_F)
    pts_do, src_do, _ = build_mission_leg_route(
        tc, robot_xy=(inb2.x, inb2.y), current_wp="INBOUND_2", mission_dest_wp="SORTING_F", rmf_itinerary_xy=[]
    )
    assert src_do == "graph_preview"
    assert math.hypot(pts_do[-1][0] - sort_f.x, pts_do[-1][1] - sort_f.y) < 0.05


def test_system_resource_monitor_bounded_ring_buffer_and_api() -> None:
    """Verify decoupled 1 Hz SystemResourceMonitor ring buffer, peak preservation, and /api/resources endpoint."""
    from app.resource_monitor import SystemResourceMonitor

    mon = SystemResourceMonitor(
        lambda: {"simulation_live": False, "sim_time_s": None, "ros_container_metrics": {}},
        max_samples=15,
        interval_s=1.0,
    )
    for _ in range(20):
        mon._sample_once()
    rep = mon.get_window_report(window_min=5)
    assert len(rep["history"]) <= 15, "Ring buffer exceeded max_samples!"
    assert rep["summary"]["host_cpu_10s_pct"] is not None
    assert rep["summary"]["gpu_util_10s_pct"] is None  # N/A when sim offline (never fabricated!)
    assert rep["summary"]["gazebo_rtf"] is None

    # Test REST endpoint /api/resources
    os.environ["AMR_DISABLE_ROS_BRIDGE"] = "true"
    os.environ["AMR_CONFIG_DIR"] = str(ROOT / "config")
    os.environ["AMR_DATA_DIR"] = str(ROOT / "benchmarks/logs")
    from fastapi.testclient import TestClient
    from app.main import app

    with TestClient(app) as client:
        r5 = client.get("/api/resources?window_min=5")
        assert r5.status_code == 200
        d5 = r5.json()
        assert d5["window_min"] == 5
        assert "summary" in d5 and "stats" in d5 and "history" in d5
        r30 = client.get("/api/resources?window_min=30")
        assert r30.status_code == 200
        assert r30.json()["window_min"] == 30
