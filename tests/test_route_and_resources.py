"""
Phase 7.5 Unit & API Tests — Full Mission-Leg Route Builder & Decoupled 1 Hz System Resource Monitor.
"""

from __future__ import annotations

import math
import os
from pathlib import Path
import sys
import pytest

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


def test_resource_monitor_zero_false_zero_or_spike_on_duplicate_ros_samples():
    """Phase 7.6 P0: Sampling beat mismatch (duplicate ROS read then 2s jump) must NEVER cause 0% drop or 100% spike."""
    from app.resource_monitor import SystemResourceMonitor

    n_cpus = 16
    # Steady 40% ROS container CPU = 0.40 * 16 * 1e6 = 6,400,000 usec per second
    rate_usec_per_s = int(0.40 * n_cpus * 1_000_000)

    # Simulate realistic beat: seq 1 (t=10.0), seq 2 (t=11.0), DUPLICATE seq 2 (t=11.0 while nvidia-smi runs),
    # then seq 3 (t=12.4 with 1.4s of CPU), then PID restart (counter reset), then SIM STOPPED!
    ros_frames = [
        {"simulation_live": True, "sim_time_s": 10.0, "ros_container_metrics": {"cpu_usage_usec": 10_000_000, "ram_bytes": 2_000_000_000, "sample_mono_s": 100.0, "sample_seq": 1, "pid": 42}},
        {"simulation_live": True, "sim_time_s": 11.0, "ros_container_metrics": {"cpu_usage_usec": 10_000_000 + rate_usec_per_s, "ram_bytes": 2_000_000_000, "sample_mono_s": 101.0, "sample_seq": 2, "pid": 42}},
        # Duplicate read (same sample_seq=2, same sample_mono_s=101.0)
        {"simulation_live": True, "sim_time_s": 12.0, "ros_container_metrics": {"cpu_usage_usec": 10_000_000 + rate_usec_per_s, "ram_bytes": 2_000_000_000, "sample_mono_s": 101.0, "sample_seq": 2, "pid": 42}},
        # Next ROS sample arrives 1.4s later with 1.4s of accumulated CPU
        {"simulation_live": True, "sim_time_s": 13.4, "ros_container_metrics": {"cpu_usage_usec": 10_000_000 + int(2.4 * rate_usec_per_s), "ram_bytes": 2_000_000_000, "sample_mono_s": 102.4, "sample_seq": 3, "pid": 42}},
        # Container / process restart (counter reset + new pid=99)
        {"simulation_live": True, "sim_time_s": 14.4, "ros_container_metrics": {"cpu_usage_usec": 500_000, "ram_bytes": 2_000_000_000, "sample_mono_s": 103.4, "sample_seq": 1, "pid": 99}},
        # Simulation stopped
        {"simulation_live": False, "sim_time_s": None, "ros_container_metrics": {}},
    ]
    idx = {"i": 0}

    def _provider():
        i = min(idx["i"], len(ros_frames) - 1)
        return ros_frames[i]

    mon = SystemResourceMonitor(_provider, max_samples=50, interval_s=1.0)
    mon._n_cpus = n_cpus  # deterministic normalization matching rate_usec_per_s

    ros_readings = []
    for k in range(1, len(ros_frames)):
        idx["i"] = k
        mon._sample_once()
        ros_readings.append(mon._history[-1])

    # Frame 1 (seq 2): ~40.0%
    assert ros_readings[0]["ros_cpu_pct"] == pytest.approx(40.0, abs=0.2)
    # Frame 2 (DUPLICATE seq 2): must HOLD 40.0%, NOT drop to 0%!
    assert ros_readings[1]["ros_cpu_pct"] == pytest.approx(40.0, abs=0.2)
    # Frame 3 (seq 3 after 1.4s): must stay 40.0%, NOT spike to 56% or 98%!
    assert ros_readings[2]["ros_cpu_pct"] == pytest.approx(40.0, abs=0.2)
    # Frame 4 (counter reset): must NOT emit spike!
    assert ros_readings[3]["ros_cpu_pct"] is None or ros_readings[3]["ros_cpu_pct"] <= 45.0
    # Frame 5 (simulation stopped): explicitly marked stopped with ros_cpu_pct=None & gazebo_rtf=None
    assert ros_readings[4]["simulation_live"] is False
    assert ros_readings[4]["ros_cpu_pct"] is None
    assert ros_readings[4]["gazebo_rtf"] is None


def test_pedestrian_swept_volume_and_nav_graph_holding_policy():
    """Phase 7.6 P0/P1: Pedestrian swept volume clears racks/walls; terminal stations are never RMF holding points."""
    import yaml
    sys.path.insert(0, str(ROOT / "scripts"))
    import generate_warehouse_assets as gen

    layout = gen.load_layout(ROOT / "config/warehouse/warehouse_large_layout.yaml")
    # Valid layout must pass swept-volume check
    gen.validate_layout(layout)

    # Deliberately place pedestrian across rack_r2_c2 -> validate_layout MUST reject it
    bad_layout = yaml.safe_load(yaml.safe_dump(layout))
    bad_layout["dynamic_obstacles"][0]["start_x"] = 14.0
    bad_layout["dynamic_obstacles"][0]["end_x"] = 14.0
    with pytest.raises(ValueError, match="overlaps rack"):
        gen.validate_layout(bad_layout)

    # Verify RMF nav graph holding point policy
    with (ROOT / "config/rmf/warehouse_large_nav_graph.yaml").open("r", encoding="utf-8") as f:
        ng = yaml.safe_load(f)
    verts = ng["levels"]["L1"]["vertices"]
    for _x, _y, props in verts:
        name = props.get("name", "")
        if name.startswith(("INBOUND_", "SORTING_", "CHARGER_")):
            assert not props.get("is_holding_point", False), f"Terminal station {name} must NOT be holding point!"
        elif name.startswith("WAIT_"):
            assert props.get("is_holding_point", False), f"Wait bay {name} SHOULD be holding point!"
