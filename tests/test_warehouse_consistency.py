"""Coordinate consistency & multi-robot profile clearance tests."""

from pathlib import Path
import math
import yaml


ROOT = Path(__file__).resolve().parent.parent


def test_generated_warehouse_assets_exist():
    expected = [
        ROOT / "config/warehouse/warehouse_layout.yaml",
        ROOT / "config/warehouse/stations.yaml",
        ROOT / "config/rmf/warehouse_nav_graph.yaml",
        ROOT / "config/rmf/fleet_config.yaml",
        ROOT / "ros2_ws/src/amr_simulation/worlds/warehouse_sorting.sdf",
        ROOT / "ros2_ws/src/amr_simulation/maps/warehouse_sorting.pgm",
        ROOT / "ros2_ws/src/amr_simulation/maps/warehouse_sorting.yaml",
    ]
    for p in expected:
        assert p.exists(), f"Missing generated asset: {p}"


def test_map_and_nav_graph_match_layout():
    layout = yaml.safe_load((ROOT / "config/warehouse/warehouse_layout.yaml").read_text())
    stations = yaml.safe_load((ROOT / "config/warehouse/stations.yaml").read_text())
    nav_graph = yaml.safe_load((ROOT / "config/rmf/warehouse_nav_graph.yaml").read_text())
    map_meta = yaml.safe_load((ROOT / "ros2_ws/src/amr_simulation/maps/warehouse_sorting.yaml").read_text())

    assert map_meta["resolution"] == layout["warehouse"]["map_resolution"]
    assert map_meta["origin"] == [0.0, 0.0, 0.0]

    verts = nav_graph["levels"]["L1"]["vertices"]
    vert_by_name = {v[2]["name"]: (v[0], v[1]) for v in verts}

    for st in layout["stations"]:
        sid = st["id"]
        assert sid in stations["stations"]
        assert sid in vert_by_name
        assert math.isclose(vert_by_name[sid][0], st["x"], abs_tol=1e-4)
        assert math.isclose(vert_by_name[sid][1], st["y"], abs_tol=1e-4)


def test_all_fleet_profiles_have_valid_non_overlapping_spawns():
    layout = yaml.safe_load((ROOT / "config/warehouse/warehouse_layout.yaml").read_text())
    racks = layout["racks"]
    w, h = layout["warehouse"]["width"], layout["warehouse"]["height"]

    expected_counts = {"dev_1": 1, "standard_5": 5, "scale_10": 10, "stress_20": 20}
    for name, count in expected_counts.items():
        cfg = yaml.safe_load((ROOT / f"config/fleet/{name}.yaml").read_text())
        robots = cfg["robots"]
        assert len(robots) == count
        ids = [r["id"] for r in robots]
        assert len(set(ids)) == count, f"Duplicate robot IDs in {name}"

        coords = []
        for r in robots:
            x, y = r["spawn"]["x"], r["spawn"]["y"]
            assert 0.5 <= x <= w - 0.5, f"{r['id']} X out of bounds in {name}"
            assert 0.5 <= y <= h - 0.5, f"{r['id']} Y out of bounds in {name}"
            for rk in racks:
                in_rack = (rk["x_min"] - 0.3 <= x <= rk["x_max"] + 0.3) and (
                    rk["y_min"] - 0.3 <= y <= rk["y_max"] + 0.3
                )
                assert not in_rack, f"{r['id']} spawns inside rack {rk['id']} in {name}"
            for px, py in coords:
                assert math.hypot(x - px, y - py) >= 0.85, f"Spawn collision in {name}"
            coords.append((x, y))


def test_large_warehouse_assets_and_profiles_consistent():
    layout = yaml.safe_load((ROOT / "config/warehouse/warehouse_large_layout.yaml").read_text())
    stations = yaml.safe_load((ROOT / "config/warehouse/warehouse_large_stations.yaml").read_text())
    nav_graph = yaml.safe_load((ROOT / "config/rmf/warehouse_large_nav_graph.yaml").read_text())
    map_meta = yaml.safe_load((ROOT / "ros2_ws/src/amr_simulation/maps/warehouse_large.yaml").read_text())
    assert (ROOT / "ros2_ws/src/amr_simulation/worlds/warehouse_large.sdf").exists()
    assert (ROOT / "ros2_ws/src/amr_simulation/maps/warehouse_large.pgm").exists()
    assert layout["warehouse"]["width"] == 36.0
    assert layout["warehouse"]["height"] == 24.0
    assert map_meta["resolution"] == layout["warehouse"]["map_resolution"]

    verts = nav_graph["levels"]["L1"]["vertices"]
    vert_by_name = {v[2]["name"]: (v[0], v[1]) for v in verts}
    for st in layout["stations"]:
        sid = st["id"]
        assert sid in stations["stations"]
        assert sid in vert_by_name
        assert math.isclose(vert_by_name[sid][0], st["x"], abs_tol=1e-4)
        assert math.isclose(vert_by_name[sid][1], st["y"], abs_tol=1e-4)

    racks = layout["racks"]
    w, h = layout["warehouse"]["width"], layout["warehouse"]["height"]
    for name, count in {"scale_10_large": 10, "stress_20_large": 20}.items():
        cfg = yaml.safe_load((ROOT / f"config/fleet/{name}.yaml").read_text())
        robots = cfg["robots"]
        assert len(robots) == count
        coords = []
        for r in robots:
            x, y = r["spawn"]["x"], r["spawn"]["y"]
            assert 0.5 <= x <= w - 0.5 and 0.5 <= y <= h - 0.5
            for rk in racks:
                in_rack = (rk["x_min"] - 0.3 <= x <= rk["x_max"] + 0.3) and (
                    rk["y_min"] - 0.3 <= y <= rk["y_max"] + 0.3
                )
                assert not in_rack
            for px, py in coords:
                assert math.hypot(x - px, y - py) >= 1.8, f"Tight spawn spacing in {name}"
            coords.append((x, y))

