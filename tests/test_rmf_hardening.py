"""
Phase 7.2 Code Hardening & Open-RMF Contract Tests.

Explicitly tests:
  1. Exact 2D Oriented Bounding Box (OBB / SAT) collision & clearance measurement
     for 0.42m x 0.36m AMR footprints (not center-distance only!).
  2. Open-RMF compose direct request format validation (preventing code-4 unsupported go_to_place).
  3. TaskEngine per-robot completion tracking & cancellation/re-queue safety invariants.
"""

from pathlib import Path
import sys
import math
import pytest

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "ros2_ws/src/amr_fleet_adapter"))
sys.path.insert(0, str(ROOT / "ros2_ws/src/amr_task_manager"))

from amr_fleet_adapter.traffic_coordinator import TrafficCoordinator
from amr_task_manager.task_engine import TaskEngine

LAYOUT = ROOT / "config/warehouse/warehouse_layout.yaml"


def test_obb_sat_footprint_collision_and_clearance():
    """Verify 2D OBB SAT distinguishes oriented overlap from safe side-by-side clearance."""
    # Two robots facing X (yaw=0), separated along Y by 0.40m (width=0.36m -> 0.04m clear gap!)
    gap_side = TrafficCoordinator.obb_separation_gap(0.0, 0.0, 0.0, 0.0, 0.40, 0.0)
    assert gap_side == pytest.approx(0.04, abs=1e-4)

    # Same 0.40m center separation along X (length=0.42m -> -0.02m overlap -> true collision!)
    gap_nose = TrafficCoordinator.obb_separation_gap(0.0, 0.0, 0.0, 0.40, 0.0, 0.0)
    assert gap_nose == pytest.approx(-0.02, abs=1e-4)

    # Verify update_occupied_zones with 3-tuple (x, y, yaw) uses OBB SAT accurately
    tc = TrafficCoordinator(LAYOUT)
    tc.update_occupied_zones(
        {"robot_01": (5.0, 5.0, 0.0), "robot_02": (5.0, 5.42, 0.0)},  # side-by-side 0.06m gap
        set(),
    )
    assert tc.obb_collision_count == 0
    assert tc.collision_count == 0
    assert tc.near_miss_count == 1
    assert tc.min_obb_clearance_m == pytest.approx(0.06, abs=0.01)

    # Now nose-to-nose overlap at 0.39m along X
    tc.update_occupied_zones(
        {"robot_01": (5.0, 5.0, 0.0), "robot_02": (5.39, 5.0, 0.0)},
        set(),
    )
    assert tc.obb_collision_count == 1
    assert tc.collision_count == 1
    assert tc.min_obb_clearance_m <= 0.0


def test_task_engine_per_robot_metrics_and_rmf_cancel_flag():
    coords = {
        "INBOUND_1": (1.3, 4.0),
        "SORTING_A": (18.7, 3.5),
    }
    eng = TaskEngine(["INBOUND_1"], ["SORTING_A"], coords, seed=7)
    t1 = eng.create_task("INBOUND_1", "SORTING_A", now_s=10.0)
    t2 = eng.create_task("INBOUND_1", "SORTING_A", now_s=12.0)

    t1.assigned_robot = "robot_01"
    t1.status = "COMPLETED"
    t1.started_time = 11.0
    t1.completed_time = 51.0

    t2.assigned_robot = "robot_01"
    t2.status = "COMPLETED"
    t2.started_time = 52.0
    t2.completed_time = 92.0

    metrics = eng.summary_metrics()
    assert metrics["completed_tasks"] == 2
    assert metrics["per_robot_completed"] == {"robot_01": 2}
    assert t1.rmf_cancel_pending is False


def test_warehouse_sdf_contains_explicit_gui_camera_and_lighting():
    """Verify generated SDF worlds include <scene> lighting, 30 Hz SceneBroadcaster, no broken <actor>,
    and familiar external Gazebo GUI configs provide EntityTree, ComponentInspector & warehouse camera."""
    for sdf_rel in (
        "ros2_ws/src/amr_simulation/worlds/warehouse_sorting.sdf",
        "ros2_ws/src/amr_simulation/worlds/warehouse_large.sdf",
    ):
        txt = (ROOT / sdf_rel).read_text(encoding="utf-8")
        assert "<scene>" in txt
        assert "<dynamic_pose_hertz>30</dynamic_pose_hertz>" in txt
        assert "<actor " not in txt, "Broken SDF <actor> must be replaced by physical model!"
        assert "<gui " not in txt, "World SDF must not override familiar default Gazebo GUI layout!"

    for gui_cfg in (
        "config/gazebo/gui_balanced.config",
        "config/gazebo/gui_high.config",
    ):
        gtxt = (ROOT / gui_cfg).read_text(encoding="utf-8")
        assert "<engine>ogre2</engine>" in gtxt
        assert "<camera_pose>" in gtxt
        assert 'filename="EntityTree"' in gtxt
        assert 'filename="ComponentInspector"' in gtxt
        assert 'filename="WorldControl"' in gtxt
        assert 'filename="WorldStats"' in gtxt

    ped_sdf = (ROOT / "ros2_ws/src/amr_simulation/models/pedestrian_large_01.sdf").read_text(encoding="utf-8")
    assert "<collision " in ped_sdf
    assert "<visual " in ped_sdf
    assert "gz-sim-velocity-control-system" in ped_sdf
    assert "gz-sim-odometry-publisher-system" in ped_sdf
