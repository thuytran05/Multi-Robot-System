"""Unit tests for ego-centric Keep-Right MPPI critic config, math, and plugin registration."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml


ROOT = Path(__file__).resolve().parent.parent
NAV_PKG = ROOT / "ros2_ws" / "src" / "amr_navigation"


def _ego_right_unit(ref_yaw: float) -> tuple[float, float]:
    """ROS REP-103 (+X forward, +Y left, -Y right): right unit vector in map/odom frame."""
    return (math.sin(ref_yaw), -math.cos(ref_yaw))


def _normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def _is_opposing_conflict(
    ego_yaw: float,
    peer_yaw: float,
    ego_xy: tuple[float, float],
    peer_xy: tuple[float, float],
    detection_distance: float = 4.5,
    head_on_angle_deg: float = 120.0,
) -> bool:
    dx = peer_xy[0] - ego_xy[0]
    dy = peer_xy[1] - ego_xy[1]
    dist = math.hypot(dx, dy)
    if dist <= 0.05 or dist > detection_distance:
        return False
    fx, fy = math.cos(ego_yaw), math.sin(ego_yaw)
    rel_fwd = dx * fx + dy * fy
    if rel_fwd <= 0.10:
        return False
    delta_yaw = abs(_normalize_angle(peer_yaw - ego_yaw))
    return delta_yaw >= math.radians(head_on_angle_deg)


def test_ego_centric_right_vectors_all_cardinal_directions():
    # West -> East (yaw = 0): right is South (0, -1)
    rx, ry = _ego_right_unit(0.0)
    assert math.isclose(rx, 0.0, abs_tol=1e-9)
    assert math.isclose(ry, -1.0, abs_tol=1e-9)

    # East -> West (yaw = pi): right is North (0, +1) -> opposite map side!
    rx_w, ry_w = _ego_right_unit(math.pi)
    assert math.isclose(rx_w, 0.0, abs_tol=1e-9)
    assert math.isclose(ry_w, 1.0, abs_tol=1e-9)
    assert rx * rx_w + ry * ry_w == -1.0

    # South -> North (yaw = +pi/2): right is East (+1, 0)
    rx_n, ry_n = _ego_right_unit(math.pi / 2.0)
    assert math.isclose(rx_n, 1.0, abs_tol=1e-9)
    assert math.isclose(ry_n, 0.0, abs_tol=1e-9)

    # North -> South (yaw = -pi/2): right is West (-1, 0)
    rx_s, ry_s = _ego_right_unit(-math.pi / 2.0)
    assert math.isclose(rx_s, -1.0, abs_tol=1e-9)
    assert math.isclose(ry_s, 0.0, abs_tol=1e-9)


def test_opposing_conflict_detection_and_release():
    # Head-on East vs West within detection distance
    assert _is_opposing_conflict(0.0, math.pi, (10.0, 9.0), (13.0, 9.0)) is True
    # Already passed behind ego -> no conflict (release)
    assert _is_opposing_conflict(0.0, math.pi, (13.0, 9.0), (10.0, 9.0)) is False
    # Same direction (following, not head-on) -> no Keep-Right conflict
    assert _is_opposing_conflict(0.0, 0.0, (10.0, 9.0), (13.0, 9.0)) is False
    # Too far away -> no Keep-Right conflict
    assert _is_opposing_conflict(0.0, math.pi, (10.0, 9.0), (20.0, 9.0)) is False


def test_keep_right_yaml_parameters_complete_and_bounded():
    cfg_path = NAV_PKG / "config" / "keep_right_params.yaml"
    assert cfg_path.exists()
    data = yaml.safe_load(cfg_path.read_text(encoding="utf-8"))
    kr = data["KeepRightCritic"]

    required_keys = [
        "enabled",
        "keep_right_enabled",
        "detection_distance",
        "head_on_angle_threshold",
        "time_to_collision_threshold",
        "right_side_preference_weight",
        "minimum_passing_clearance",
        "avoidance_release_distance",
        "commit_hysteresis_s",
        "goal_disable_distance",
    ]
    for key in required_keys:
        assert key in kr, f"Missing YAML key: {key}"

    assert kr["enabled"] is True
    assert kr["keep_right_enabled"] is True
    assert 2.0 <= kr["detection_distance"] <= 6.5
    assert 90.0 <= kr["head_on_angle_threshold"] <= 160.0
    assert 1.50 <= kr["minimum_passing_clearance"] <= 2.10  # distinguishes 1.4m narrow vs 2.2-2.6m wide
    assert 0.25 <= kr["avoidance_release_distance"] <= 1.5
    assert 0.15 <= kr["commit_hysteresis_s"] <= 1.0
    assert 0.0 < kr["right_side_preference_weight"] < 50.0  # strictly subordinate to CostCritic (300..1e6)


def test_mppi_critic_plugin_xml_and_launch_wiring():
    plugin_xml = NAV_PKG / "mppi_critics_plugin.xml"
    assert plugin_xml.exists()
    root = ET.fromstring(plugin_xml.read_text(encoding="utf-8"))
    cls = root.find("./library/class")
    assert cls is not None
    assert cls.attrib["name"] == "mppi::critics::KeepRightCritic"
    assert cls.attrib["type"] == "amr_navigation::KeepRightCritic"
    assert cls.attrib["base_class_type"] == "mppi::critics::CriticFunction"

    launch_txt = (NAV_PKG / "launch" / "navigation.launch.py").read_text(encoding="utf-8")
    assert '"KeepRightCritic"' in launch_txt
    assert "keep_right_params.yaml" in launch_txt
    assert "nav2_to_pose_keep_right.xml" in launch_txt

    bt_xml = NAV_PKG / "config" / "nav2_to_pose_keep_right.xml"
    assert bt_xml.exists()
    assert 'RateController hz="0.25"' in bt_xml.read_text(encoding="utf-8")
