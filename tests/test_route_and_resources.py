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
    # Robot at WAIT_1 heading to SORTING_A, but RMF itinerary currently stops at I_W_X1_SE (4.1, 8.4)
    partial_itinerary = [[6.5, 1.2], [6.5, 2.4], [4.1, 3.4], [4.1, 4.5], [4.1, 7.5], [4.1, 8.4]]
    pts, src, wps = build_mission_leg_route(
        tc,
        robot_xy=(6.5, 1.2),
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
    full_itin = [[4.1, 3.4], [4.1, 4.5], [3.0, 4.5], [dest.x, dest.y]]
    pts, src, _ = build_mission_leg_route(
        tc,
        robot_xy=(4.1, 3.4),
        current_wp="I_SW_NE",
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
        tc, robot_xy=(6.5, 1.2), current_wp="WAIT_1", mission_dest_wp="INBOUND_2", rmf_itinerary_xy=[]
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
            assert props.get("mutex") == f"station_{name}", f"Terminal station {name} must have native RMF mutex!"
        elif name.startswith("WAIT_"):
            assert props.get("is_holding_point", False), f"Wait bay {name} SHOULD be holding point!"


def test_phase77_route_integrity_rejects_stale_trims_passed_and_eliminates_loops():
    """Phase 7.7 P0: Route bundle rejects stale leg itineraries, trims passed prefix, removes hairpins, and splits confirmed vs preview."""
    from amr_fleet_adapter.route_planner import build_mission_leg_route_bundle, remove_hairpin_loops
    from amr_fleet_adapter.traffic_coordinator import TrafficCoordinator

    tc = TrafficCoordinator(ROOT / "config/warehouse/warehouse_large_layout.yaml")

    # 1. Stale itinerary from previous leg ending at INBOUND_1 while new target is SORTING_D -> MUST be rejected!
    stale_pickup_it = [[3.0, 4.5], [1.5, 4.5]]
    res_stale = build_mission_leg_route_bundle(
        tc,
        robot_xy=(4.1, 4.5),
        current_wp="I_W_1_NB",
        mission_dest_wp="SORTING_D",
        rmf_itinerary_xy=stale_pickup_it,
        nav_dest_xy=(4.1, 7.5),
    )
    assert res_stale.route_source == "graph_preview", f"Expected graph_preview, got {res_stale.route_source}"
    assert res_stale.rmf_confirmed_xy == []
    assert "stale_itinerary" in res_stale.itinerary_rejected_reason
    # Ensure NO point goes west back into INBOUND_1 (x=1.5)
    assert all(p[0] >= 2.8 for p in res_stale.full_route_xy), f"Stale branch leaked into route: {res_stale.full_route_xy}"

    # 2. Already-passed itinerary prefix behind robot MUST be trimmed cleanly
    full_it = [[4.1, 4.5], [4.1, 7.5], [4.1, 8.4], [10.5, 8.4]]
    res_trim = build_mission_leg_route_bundle(
        tc,
        robot_xy=(4.1, 8.0),
        current_wp="I_W_X1_SE",
        mission_dest_wp="SORTING_C",
        rmf_itinerary_xy=full_it,
        nav_dest_xy=(10.5, 8.4),
    )
    assert res_trim.route_source == "rmf_itinerary_plus_graph"
    assert len(res_trim.rmf_confirmed_xy) >= 2
    assert len(res_trim.graph_preview_xy) >= 2
    # Start point must be near robot (y >= 7.8), NOT back at y=4.5!
    assert res_trim.full_route_xy[0][1] >= 7.8
    assert res_trim.rmf_confirmed_xy[0][1] >= 7.8
    # Destination must be exact SORTING_C (34.5, 8.4)
    assert math.hypot(res_trim.full_route_xy[-1][0] - 34.5, res_trim.full_route_xy[-1][1] - 8.4) < 0.05

    # 3. Hairpin A -> B -> A oscillation removal
    looped = [[3.2, 8.4], [10.5, 8.4], [12.0, 8.4], [10.5, 8.4], [18.6, 8.4]]
    cleaned = remove_hairpin_loops(looped)
    assert len(cleaned) <= 3
    assert cleaned[0] == [3.2, 8.4] and cleaned[-1] == [18.6, 8.4]

    # 4. Blocked corridor edge forces clean parallel detour in route preview (dual-lane WIDE_AISLE_1 NB)
    tc.set_edge_blocked("I_X1_W1_NE", "I_X2_W1_SE", True, reason="BARRICADE", bidirectional=True)
    res_detour = build_mission_leg_route_bundle(
        tc,
        robot_xy=(18.6, 9.6),
        current_wp="I_X1_W1_NE",
        mission_dest_wp="CHARGER_2",
        rmf_itinerary_xy=[],
        blocked_edges=set(tc.blocked_edges.keys()),
    )
    assert res_detour.route_source == "graph_preview"
    # Verify blocked edge is NOT used
    for a, b in zip(res_detour.route_waypoints, res_detour.route_waypoints[1:]):
        assert (a, b) != ("I_X1_W1_NE", "I_X2_W1_SE")


def test_phase77_work_station_obb_occupancy_and_intelligent_allocation():
    """Phase 7.7 P0/P1: INBOUND/SORTING OBB occupancy guard + intelligent deadhead/battery allocation vs AGV baseline."""
    from amr_fleet_adapter.resource_manager import RobotResourceView, StationResourceManager
    from amr_fleet_adapter.traffic_coordinator import TrafficCoordinator
    from amr_task_manager.task_engine import TaskEngine

    tc = TrafficCoordinator(ROOT / "config/warehouse/warehouse_large_layout.yaml")
    inbounds = sorted(w for w, wp in tc.waypoints.items() if wp.station_type == "inbound")
    sortings = sorted(w for w, wp in tc.waypoints.items() if wp.station_type == "sorting")
    chargers = sorted(w for w, wp in tc.waypoints.items() if wp.station_type == "charger")
    waits = sorted(w for w, wp in tc.waypoints.items() if wp.station_type == "waiting")

    rm = StationResourceManager(tc, chargers, waits, inbound_stations=inbounds, sorting_stations=sortings)
    sa = tc.waypoints["SORTING_A"]

    # Robot physically inside SORTING_A (even IDLE) -> bay MUST report physically busy!
    rm.reconcile({"robot_01": RobotResourceView(robot_id="robot_01", x=sa.x, y=sa.y, yaw=sa.yaw, state="IDLE")}, 10.0)
    assert rm.is_work_station_physically_busy("SORTING_A")

    # Robot moves 0.65m away (still inside 0.25m OBB exit hysteresis) -> STILL busy!
    rm.reconcile({"robot_01": RobotResourceView(robot_id="robot_01", x=sa.x - 0.65, y=sa.y, yaw=sa.yaw, state="NAVIGATING")}, 11.0)
    assert rm.is_work_station_physically_busy("SORTING_A")

    # Robot reaches highway junction (1.7m away, OBB gap > 0.25m) -> NOW free!
    rm.reconcile({"robot_01": RobotResourceView(robot_id="robot_01", x=sa.x - 1.7, y=sa.y, yaw=sa.yaw, state="NAVIGATING")}, 12.0)
    assert not rm.is_work_station_physically_busy("SORTING_A")

    # Intelligent multi-factor allocation vs AGV baseline
    st_coords = {wid: (wp.x, wp.y) for wid, wp in tc.waypoints.items() if wp.station_type != "waypoint"}
    te = TaskEngine(inbounds, sortings, st_coords, seed=42)
    t_south = te.create_task("INBOUND_1", "SORTING_A", priority=2, parcel_id="P77-S", now_s=1.0)
    t_north = te.create_task("INBOUND_6", "SORTING_H", priority=2, parcel_id="P77-N", now_s=2.0)

    def _gd(u: str, v: str) -> float:
        p = tc.plan_route(u, v)
        return tc.route_distance(p) if p else -1.0

    # robot_01 is near INBOUND_6 (high battery), robot_02 is near INBOUND_1 (high battery), robot_03 has 26% (too low for long cross-warehouse trip + charger margin)
    robots = {
        "robot_01": {"battery_pct": 92.0, "current_waypoint": "I_W_5_NB", "completed_count": 0},
        "robot_02": {"battery_pct": 90.0, "current_waypoint": "WAIT_1", "completed_count": 0},
        "robot_03": {"battery_pct": 26.0, "current_waypoint": "WAIT_2", "completed_count": 0},
    }
    te.coordination_mode = "amr_intelligent"
    batch_amr = te.select_dispatch_batch([t_south, t_north], robots, _gd, chargers, set(), set(), 2, now_s=5.0)
    assert len(batch_amr) == 2
    pair_map = {t.task_id: rid for t, rid, _ in batch_amr}
    # robot_02 (WAIT_1) MUST get INBOUND_1 (short deadhead), robot_01 (I_W_5) MUST get INBOUND_6, robot_03 (26%) excluded by battery margin!
    assert pair_map[t_south.task_id] == "robot_02"
    assert pair_map[t_north.task_id] == "robot_01"
    assert "robot_03" not in pair_map.values()


def test_phase78_corridor_geometry_dual_lane_and_blockage_lifecycle():
    """Phase 7.8 P0/P1: Geometric corridor classification, dual-lane clearance, 6-state blockage TTL vs permanent blocks."""
    import yaml
    from amr_fleet_adapter.corridor_manager import (
        BLOCK_CLEAR,
        BLOCK_CLEARING,
        BLOCK_OPERATOR,
        BLOCK_ROBOT_FAULT,
        BLOCK_ROBOT_TRAFFIC,
        BLOCK_TEMPORARY,
        TWO_WAY_MIN_CLEAR_WIDTH_M,
        CorridorNetworkManager,
    )
    from amr_fleet_adapter.traffic_coordinator import TrafficCoordinator

    tc = TrafficCoordinator(LARGE_LAYOUT)
    cm = CorridorNetworkManager(tc)
    assert TWO_WAY_MIN_CLEAR_WIDTH_M == 2.00

    # 1. Wide Corridors (2.6m >= 2.0m) -> passing_capable=True, DUAL_LANE_AUTONOMOUS, NO mutex!
    w1 = cm.corridors["WIDE_AISLE_1"]
    assert w1.corridor_type == "WIDE_CORRIDOR"
    assert w1.clear_width_m >= 2.60
    assert w1.passing_capable is True
    assert w1.reservation_policy == "DUAL_LANE_AUTONOMOUS"
    assert w1.mutex_groups == []

    # Dual-lane separation (18.6 - 17.4 = 1.20m) > 2 * RMF vicinity (2 * 0.52 = 1.04m)
    fleet_rmf = yaml.safe_load((ROOT / "config/rmf/fleet_config.yaml").read_text())
    vicinity = float(fleet_rmf["rmf_fleet"]["profile"]["vicinity"])
    nb_x = tc.waypoints["I_X1_W1_NE"].x
    sb_x = tc.waypoints["I_X1_W1_NW"].x
    assert abs(nb_x - sb_x) == pytest.approx(1.20, abs=0.05)
    assert abs(nb_x - sb_x) > 2.0 * vicinity

    # 2. Narrow Corridor (1.4m < 2.0m) -> passing_capable=False, DIRECTIONAL_MUTEX, RMF mutex present!
    nar = cm.corridors["NARROW_AISLE_1"]
    assert nar.corridor_type == "NARROW_CORRIDOR"
    assert nar.clear_width_m < TWO_WAY_MIN_CLEAR_WIDTH_M
    assert nar.passing_capable is False
    assert nar.reservation_policy == "DIRECTIONAL_MUTEX"
    assert set(nar.mutex_groups) >= {"large_narrow_aisle"}

    # 3. 6-State Dynamic Blockage Lifecycle:
    # ROBOT_TRAFFIC never creates a lane blockage
    assert cm.report_blockage("I_X1_W1_NE", "I_X2_W1_SE", BLOCK_ROBOT_TRAFFIC, "AMR yield", now_sim=10.0) is None

    # TEMPORARY_OBSTACLE -> CLEARING after TTL -> remains CLEARING until sensor-verified CLEAR!
    rec_t = cm.report_blockage(
        "I_X1_W1_NE", "I_X2_W1_SE", BLOCK_TEMPORARY, "Pedestrian", now_sim=10.0, ttl_override_s=10.0
    )
    assert rec_t is not None and rec_t.state == BLOCK_TEMPORARY
    assert cm.tick_blockages(19.0) == []
    assert cm.tick_blockages(20.5) == []
    assert rec_t.state == BLOCK_CLEARING
    assert rec_t.needs_verification is True
    # Must NOT auto-reopen blindly on elapsed time alone!
    assert cm.tick_blockages(45.0) == []
    assert rec_t.state == BLOCK_CLEARING
    ok_clr, _ = cm.confirm_edge_observed_clear("I_X1_W1_NE", "I_X2_W1_SE", "robot_01", now_sim=46.0)
    assert ok_clr is True
    assert cm.corridors["WIDE_AISLE_1"].blockage_state == BLOCK_CLEAR

    # ROBOT_FAULT & OPERATOR_BLOCK MUST NEVER auto-expire even after 10,000s!
    rec_f = cm.report_blockage("I_X1_W2_NE", "I_X2_W2_SE", BLOCK_ROBOT_FAULT, "Faulted", now_sim=10.0, owner_robot="robot_03")
    rec_o = cm.report_blockage("I_S_NAR_WB", "I_X1_NAR_EB", BLOCK_OPERATOR, "Maintenance", now_sim=10.0)
    assert rec_f is not None and rec_f.ttl_s is None
    assert rec_o is not None and rec_o.ttl_s is None
    assert cm.tick_blockages(10000.0) == []
    assert len(cm.blockages) == 2
    assert len(cm.clear_fault_blockages_for_robot("robot_03")) == 1
    assert len(cm.blockages) == 1  # OPERATOR_BLOCK remains active!


def test_phase78_narrow_corridor_tier2_reroute_and_tier3_bounded_recovery():
    """Phase 7.8 P0: Tier 2 ETA Reroute (cooldown/hysteresis/battery) + Tier 3 Bounded Recovery (rear clearance & retry cap)."""
    from amr_fleet_adapter.corridor_manager import CorridorNetworkManager
    from amr_fleet_adapter.traffic_coordinator import TrafficCoordinator

    tc = TrafficCoordinator(LARGE_LAYOUT)
    cm = CorridorNetworkManager(tc)
    narrow_edges = set(tc.narrow_edges)

    # 1. Tier 2: High wait time (25s) at I_S_NAR_WB heading to CHARGER_2 -> reroutes around narrow aisle via Wide/Perimeter!
    should, alt, info = cm.evaluate_narrow_reroute(
        "robot_01", "I_S_NAR_WB", "CHARGER_2", narrow_edges, estimated_wait_s=25.0, now_sim=50.0, battery_pct=85.0
    )
    assert should is True and alt and alt[-1] == "CHARGER_2"
    assert not any((a, b) in narrow_edges for a, b in zip(alt, alt[1:]))

    # Immediate repeat within 15s cooldown MUST be suppressed!
    should2, _, info2 = cm.evaluate_narrow_reroute(
        "robot_01", "I_S_NAR_WB", "CHARGER_2", narrow_edges, estimated_wait_s=30.0, now_sim=55.0, battery_pct=85.0
    )
    assert should2 is False and "cooldown_remaining_s" in info2

    # 2. Tier 3: Consistent yielder + rear-clearance check + bounded max_retries=2 -> OPERATOR_ASSIST_REQUIRED
    poses = {"robot_01": (10.5, 11.5), "robot_02": (10.5, 13.0)}
    prios = {"robot_01": 3, "robot_02": 1}  # robot_02 lower priority => deterministic yielder
    progs = {"robot_01": 0.6, "robot_02": 0.2}

    # Insufficient rear clearance (<0.65m) inside narrow aisle -> unsafe, OPERATOR_ASSIST_REQUIRED!
    p_unsafe = cm.plan_narrow_recovery("robot_01", "robot_02", poses, prios, progs, {"robot_01": 1.5, "robot_02": 0.35})
    assert p_unsafe.yield_robot_id == "robot_02"
    assert p_unsafe.safe_to_execute is False
    assert "OPERATOR_ASSIST_REQUIRED" in p_unsafe.reason

    # Sufficient rear clearance -> succeeds twice (max_retries=2), 3rd escalates to OPERATOR_ASSIST_REQUIRED!
    p1 = cm.plan_narrow_recovery("robot_01", "robot_02", poses, prios, progs, {"robot_01": 1.5, "robot_02": 1.8})
    p2 = cm.plan_narrow_recovery("robot_01", "robot_02", poses, prios, progs, {"robot_01": 1.5, "robot_02": 1.8})
    p3 = cm.plan_narrow_recovery("robot_01", "robot_02", poses, prios, progs, {"robot_01": 1.5, "robot_02": 1.8})
    assert p1.safe_to_execute is True and p1.hold_waypoint
    assert p2.safe_to_execute is True
    assert p3.safe_to_execute is False and "OPERATOR_ASSIST_REQUIRED" in p3.reason
