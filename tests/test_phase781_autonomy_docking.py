"""
Phase 7.8.1 Unit Tests — Precision Docking, Unified Station Specs, Sensor-Verified Corridor Reopening,
and Asymmetric Cooperative Yield Anti-Deadlock Guarantees.
"""

from __future__ import annotations

import math
from pathlib import Path

import yaml

from amr_fleet_adapter.corridor_manager import (
    BLOCK_CLEAR,
    BLOCK_CLEARING,
    BLOCK_OPERATOR,
    BLOCK_PERSISTENT,
    BLOCK_ROBOT_FAULT,
    BLOCK_TEMPORARY,
    CorridorNetworkManager,
)
from amr_fleet_adapter.traffic_coordinator import TrafficCoordinator
from amr_robot_agent.docking_controller import (
    DOCK_ALIGNING,
    DOCK_DOCKED,
    DOCK_DOCKING,
    DOCK_FAILED,
    DOCK_IDLE,
    DOCK_UNDOCKING,
    DockingSensorSample,
    PrecisionDockingController,
    load_station_docking_specs,
    wrap_angle,
)


ROOT = Path(__file__).resolve().parent.parent
LARGE_LAYOUT = ROOT / "config" / "warehouse" / "warehouse_large_layout.yaml"


def test_all_22_stations_have_complete_docking_specs() -> None:
    specs = load_station_docking_specs(LARGE_LAYOUT)
    assert len(specs) == 22  # 6 inbound + 8 sorting + 3 charger + 5 waiting
    with LARGE_LAYOUT.open("r", encoding="utf-8") as f:
        layout = yaml.safe_load(f)
    wh = layout["warehouse"]
    wt = float(wh["wall_thickness"])

    for sid, sp in specs.items():
        assert sp.station_type in ("inbound", "sorting", "charger", "waiting")
        assert 0.04 <= sp.position_tolerance_m <= 0.12
        assert 2.0 <= sp.angular_tolerance_deg <= 6.0
        assert 0.08 <= sp.docking_speed_mps <= 0.18
        assert sp.approach_direction != ""
        assert sp.departure_direction != ""
        # Approach pose must be ~0.85..1.10m outward along dock_yaw and clear of walls
        dist_app = math.hypot(sp.approach_x - sp.dock_x, sp.approach_y - sp.dock_y)
        assert 0.80 <= dist_app <= 1.15, f"{sid} approach offset {dist_app:.2f}m out of range"
        assert wt + 0.5 <= sp.approach_x <= wh["width"] - wt - 0.5
        assert wt + 0.5 <= sp.approach_y <= wh["height"] - wt - 0.5


def test_precision_docking_closed_loop_converges_to_strict_pose_and_yaw() -> None:
    specs = load_station_docking_specs(LARGE_LAYOUT)
    for sid in ("INBOUND_2", "SORTING_G", "CHARGER_2", "WAIT_3"):
        sp = specs[sid]
        ctrl = PrecisionDockingController()
        # Start near approach_pose with 65-degree initial yaw error & 8cm lateral offset
        x = sp.approach_x + 0.05 * math.sin(sp.dock_yaw)
        y = sp.approach_y - 0.08 * math.cos(sp.dock_yaw)
        yaw = wrap_angle(sp.dock_yaw + math.radians(65.0))
        v, w = 0.0, 0.0
        t = 0.0
        dt = 0.05

        ctrl.begin_precision_docking(sp, t)
        saw_align = False
        saw_dock = False
        for _ in range(500):  # up to 25s simulated
            t += dt
            sample = DockingSensorSample(
                x=x,
                y=y,
                yaw=yaw,
                linear_vel=v,
                angular_vel=w,
                min_front_range_m=2.0,
                min_rear_range_m=1.0,
                min_all_range_m=0.8,
            )
            v_cmd, w_cmd, done = ctrl.step(sample, t, dt)
            if ctrl.state == DOCK_ALIGNING:
                saw_align = True
            if ctrl.state == DOCK_DOCKING:
                saw_dock = True
            v, w = v_cmd, w_cmd
            x += v * math.cos(yaw) * dt
            y += v * math.sin(yaw) * dt
            yaw = wrap_angle(yaw + w * dt)
            if done:
                break

        assert ctrl.state == DOCK_DOCKED, f"{sid} failed to dock: {ctrl.state} ({ctrl.fail_reason})"
        assert saw_align and saw_dock
        ver = ctrl.last_verification
        assert ver is not None and ver.verified
        assert ver.pos_err_m <= sp.position_tolerance_m
        assert ver.yaw_err_deg <= sp.angular_tolerance_deg


def test_docking_rejects_bad_yaw_even_at_exact_xy_and_aligns() -> None:
    specs = load_station_docking_specs(LARGE_LAYOUT)
    sp = specs["INBOUND_1"]
    ctrl = PrecisionDockingController()

    # Exact XY position (0.01m error) but 90-degree wrong orientation!
    bad_sample = DockingSensorSample(
        x=sp.dock_x + 0.01,
        y=sp.dock_y,
        yaw=wrap_angle(sp.dock_yaw + math.pi / 2.0),
        linear_vel=0.0,
        angular_vel=0.0,
        min_front_range_m=2.0,
        min_rear_range_m=1.0,
        min_all_range_m=0.8,
    )
    ver0 = ctrl.evaluate_docked_conditions(sp, bad_sample)
    assert not ver0.verified
    assert "yaw_err" in ver0.reason

    # Run controller -> must rotate cleanly in place to align within angular_tolerance_deg
    x, y, yaw, v, w = bad_sample.x, bad_sample.y, bad_sample.yaw, 0.0, 0.0
    t, dt = 0.0, 0.05
    ctrl.begin_precision_docking(sp, t)
    for _ in range(250):
        t += dt
        s = DockingSensorSample(x, y, yaw, v, w, 2.0, 1.0, 0.8)
        v, w, done = ctrl.step(s, t, dt)
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw = wrap_angle(yaw + w * dt)
        if done:
            break
    assert ctrl.state == DOCK_DOCKED
    assert ctrl.last_verification is not None and ctrl.last_verification.yaw_err_deg <= sp.angular_tolerance_deg


def test_docking_stops_safely_and_fails_bounded_on_bay_obstacle() -> None:
    specs = load_station_docking_specs(LARGE_LAYOUT)
    sp = specs["SORTING_C"]
    ctrl = PrecisionDockingController()
    t, dt = 0.0, 0.05
    ctrl.begin_precision_docking(sp, t)

    # Bay obstructed (min_rear_range = 0.30m < 0.46m): must command v=0 and fail cleanly after bounded retries!
    for _ in range(400):
        t += dt
        s = DockingSensorSample(
            x=sp.approach_x,
            y=sp.approach_y,
            yaw=sp.dock_yaw,
            linear_vel=0.0,
            angular_vel=0.0,
            min_front_range_m=2.0,
            min_rear_range_m=0.30,
            min_all_range_m=0.30,
        )
        v_cmd, w_cmd, done = ctrl.step(s, t, dt)
        assert v_cmd == 0.0 and w_cmd == 0.0 and not done
        if ctrl.state == DOCK_FAILED:
            break

    assert ctrl.state == DOCK_FAILED
    assert "obstructed" in ctrl.fail_reason.lower()


def test_undocking_exits_bay_straight_forward() -> None:
    specs = load_station_docking_specs(LARGE_LAYOUT)
    sp = specs["CHARGER_3"]
    ctrl = PrecisionDockingController()
    x, y, yaw = sp.dock_x, sp.dock_y, sp.dock_yaw
    t, dt = 0.0, 0.05
    ctrl.start_undocking(sp, t)
    assert ctrl.state == DOCK_UNDOCKING

    done = False
    for _ in range(150):
        t += dt
        s = DockingSensorSample(x, y, yaw, 0.0, 0.0, 2.5, 1.0, 0.8)
        v_cmd, w_cmd, done = ctrl.step(s, t, dt)
        assert v_cmd >= 0.0
        x += v_cmd * math.cos(yaw) * dt
        y += v_cmd * math.sin(yaw) * dt
        yaw = wrap_angle(yaw + w_cmd * dt)
        if done:
            break
    assert done and ctrl.state == DOCK_IDLE
    assert math.hypot(x - sp.dock_x, y - sp.dock_y) >= ctrl.UNDOCK_CLEARANCE_M - 0.02


def test_sensor_verified_corridor_reopening_never_blindly_clears_on_ttl() -> None:
    tc = TrafficCoordinator(LARGE_LAYOUT)
    cm = CorridorNetworkManager(tc)

    # 1. Report physical TEMPORARY_OBSTACLE with 20s TTL
    cm.report_blockage(
        "I_X1_W1_NE",
        "I_X2_W1_SE",
        BLOCK_TEMPORARY,
        "LIDAR_CRATE",
        now_sim=10.0,
        owner_robot="robot_01",
        ttl_override_s=20.0,
    )

    # 2. Advance well past TTL (10 + 20 + 60 = 90s) with ZERO sensor observation -> MUST NOT reopen!
    reopened = cm.tick_blockages(now_sim=90.0)
    assert reopened == [], "Physical blockage must NEVER auto-clear on TTL alone!"
    rec = cm.blockages[cm._canon_edge("I_X1_W1_NE", "I_X2_W1_SE", True)]
    assert rec.state == BLOCK_CLEARING
    assert rec.needs_verification is True
    assert ["I_X1_W1_NE", "I_X2_W1_SE"] in cm.get_all_blocked_directed_edges()

    # 3. If sensor re-observes obstacle during CLEARING -> escalates back to PERSISTENT_BLOCKAGE
    cm.reconfirm_edge_blocked("I_X1_W1_NE", "I_X2_W1_SE", "robot_02", now_sim=95.0)
    assert rec.state == BLOCK_PERSISTENT
    assert rec.needs_verification is False

    # 4. Once obstacle physically removed & LiDAR observes clear -> transitions cleanly to CLEAR!
    cm.tick_blockages(now_sim=150.0)  # TTL expires -> CLEARING
    assert rec.state == BLOCK_CLEARING
    ok, msg = cm.confirm_edge_observed_clear(
        "I_X1_W1_NE", "I_X2_W1_SE", "robot_03", now_sim=152.0, evidence="lidar_clear(dist=2.4m)"
    )
    assert ok and "robot_03" in msg
    assert ["I_X1_W1_NE", "I_X2_W1_SE"] not in cm.get_all_blocked_directed_edges()

    # 5. OPERATOR_BLOCK & ROBOT_FAULT NEVER clear via passive LiDAR observation or TTL!
    cm.report_blockage("I_X1_W2_NE", "I_X2_W2_SE", BLOCK_OPERATOR, "OP_LOCK", now_sim=160.0)
    cm.report_blockage("I_S_NAR_WB", "I_X1_NAR_EB", BLOCK_ROBOT_FAULT, "DRIVE_FAULT", now_sim=160.0, owner_robot="robot_04")
    assert cm.tick_blockages(now_sim=500.0) == []
    ok_op, _ = cm.confirm_edge_observed_clear("I_X1_W2_NE", "I_X2_W2_SE", "robot_01", now_sim=505.0)
    ok_flt, _ = cm.confirm_edge_observed_clear("I_S_NAR_WB", "I_X1_NAR_EB", "robot_01", now_sim=505.0)
    assert not ok_op and not ok_flt


def test_phase782_straight_reverse_docking_trajectory_from_lateral_offset() -> None:
    """Test A (Unit): Robot approaches off-center (+0.26m cross-track, +40 deg yaw) -> MUST capture
    centerline in open apron, align to <=3 deg, then reverse STRAIGHT (NO diagonal backing!)."""
    specs = load_station_docking_specs(LARGE_LAYOUT)
    for sid in ("INBOUND_2", "SORTING_D", "CHARGER_2", "WAIT_3"):
        sp = specs[sid]
        ctrl = PrecisionDockingController()
        ux, uy = math.cos(sp.dock_yaw), math.sin(sp.dock_yaw)
        lx, ly = -uy, ux  # bay left unit vector
        # Place robot 0.92m out, +0.26m off-center laterally, rotated +40 deg off dock_yaw
        x = sp.dock_x + 0.92 * ux + 0.26 * lx
        y = sp.dock_y + 0.92 * uy + 0.26 * ly
        yaw = wrap_angle(sp.dock_yaw + math.radians(40.0))
        v, w, t, dt = 0.0, 0.0, 0.0, 0.05

        ctrl.begin_precision_docking(sp, t)
        reverse_cross_samples: list[float] = []
        reverse_yaw_samples: list[float] = []
        for _ in range(600):  # up to 30s simulated
            t += dt
            s = DockingSensorSample(x, y, yaw, v, w, 2.0, 1.0, 0.8)
            v_cmd, w_cmd, done = ctrl.step(s, t, dt)
            if ctrl.state == DOCK_DOCKING and v_cmd < -0.01:
                dx, dy = x - sp.dock_x, y - sp.dock_y
                cross = abs(-dx * uy + dy * ux)
                yerr = math.degrees(abs(wrap_angle(sp.dock_yaw - yaw)))
                reverse_cross_samples.append(cross)
                reverse_yaw_samples.append(yerr)
            v, w = v_cmd, w_cmd
            x += v * math.cos(yaw) * dt
            y += v * math.sin(yaw) * dt
            yaw = wrap_angle(yaw + w * dt)
            if done:
                break

        assert ctrl.state == DOCK_DOCKED, f"{sid} straight dock failed: {ctrl.state} ({ctrl.fail_reason})"
        assert len(reverse_cross_samples) >= 5
        assert max(reverse_cross_samples) <= 0.08, (
            f"{sid} backed diagonally! max reverse cross-track={max(reverse_cross_samples):.3f}m > 0.08m"
        )
        assert max(reverse_yaw_samples) <= 6.0, (
            f"{sid} yaw drifted during reverse! max reverse yaw={max(reverse_yaw_samples):.2f}deg > 6.0deg"
        )
        assert ctrl.max_reverse_cross_track_m <= 0.08
        assert ctrl.max_reverse_yaw_err_deg <= 6.0
        assert ctrl.last_verification is not None and ctrl.last_verification.verified


def test_phase782_bidirectional_shortest_paths_no_one_way_detours() -> None:
    """Test C (Graph Unit): All 4 perimeter highways & interior corridors support bidirectional
    shortest paths without forced one-way warehouse loops."""
    tc = TrafficCoordinator(LARGE_LAYOUT)
    st_set = {s["id"] for s in tc.layout["stations"]}
    assert len(st_set) == 22

    # Verify all 4 perimeter corridors permit both directions in corridor metadata
    with LARGE_LAYOUT.open("r", encoding="utf-8") as f:
        layout = yaml.safe_load(f)
    for c in layout["corridors"]:
        assert len(c["permitted_directions"]) == 2, f"{c['corridor_id']} must be bidirectional!"

    # Verify direct shortest paths across all 4 edges (previously 65-85m loops!)
    checks = [
        ("INBOUND_1", "SORTING_A", 39.0),
        ("SORTING_A", "INBOUND_1", 39.0),
        ("INBOUND_6", "SORTING_H", 39.0),
        ("SORTING_H", "INBOUND_6", 39.0),
        ("INBOUND_2", "WAIT_1", 15.0),
        ("WAIT_1", "INBOUND_2", 15.0),
        ("SORTING_A", "CHARGER_3", 28.0),
        ("CHARGER_3", "SORTING_H", 12.0),
        ("CHARGER_1", "INBOUND_6", 15.0),
        ("WAIT_5", "SORTING_A", 11.0),
    ]
    for a, b, max_d in checks:
        route = tc.plan_route(a, b, avoid_waypoints=st_set - {a, b})
        assert route and route[-1] == b, f"No route {a}->{b}"
        d = tc.route_distance(route)
        assert d <= max_d, f"One-way detour detected {a}->{b}: {d:.2f}m > {max_d}m ({route})"
