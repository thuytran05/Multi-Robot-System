"""Coordinate consistency, multi-robot profile clearance & full station reachability tests."""

from pathlib import Path
import math
import networkx as nx
import yaml


ROOT = Path(__file__).resolve().parent.parent


def test_generated_warehouse_assets_exist():
    expected = [
        ROOT / "config/warehouse/warehouse_large_layout.yaml",
        ROOT / "config/warehouse/warehouse_large_stations.yaml",
        ROOT / "config/rmf/warehouse_large_nav_graph.yaml",
        ROOT / "config/rmf/fleet_config.yaml",
        ROOT / "ros2_ws/src/amr_simulation/worlds/warehouse_large.sdf",
        ROOT / "ros2_ws/src/amr_simulation/maps/warehouse_large.pgm",
        ROOT / "ros2_ws/src/amr_simulation/maps/warehouse_large.yaml",
    ]
    for p in expected:
        assert p.exists(), f"Missing generated asset: {p}"


def test_large_warehouse_assets_and_profiles_consistent():
    layout = yaml.safe_load((ROOT / "config/warehouse/warehouse_large_layout.yaml").read_text())
    stations = yaml.safe_load((ROOT / "config/warehouse/warehouse_large_stations.yaml").read_text())
    nav_graph = yaml.safe_load((ROOT / "config/rmf/warehouse_large_nav_graph.yaml").read_text())
    map_meta = yaml.safe_load((ROOT / "ros2_ws/src/amr_simulation/maps/warehouse_large.yaml").read_text())

    assert layout["warehouse"]["width"] == 36.0
    assert layout["warehouse"]["height"] == 24.0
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


def test_all_operational_profiles_use_warehouse_large_with_valid_spawns():
    layout = yaml.safe_load((ROOT / "config/warehouse/warehouse_large_layout.yaml").read_text())
    racks = layout["racks"]
    w, h = layout["warehouse"]["width"], layout["warehouse"]["height"]
    station_ids = {s["id"] for s in layout["stations"]}

    expected_counts = {"dev_1": 1, "standard_5": 5, "standard_5_charge_test": 5}
    for name, count in expected_counts.items():
        cfg = yaml.safe_load((ROOT / f"config/fleet/{name}.yaml").read_text())
        assert cfg.get("warehouse_layout") == "warehouse_large", f"{name} must default to warehouse_large"
        robots = cfg["robots"]
        assert len(robots) == count
        ids = [r["id"] for r in robots]
        assert len(set(ids)) == count, f"Duplicate robot IDs in {name}"

        coords = []
        for r in robots:
            x, y = r["spawn"]["x"], r["spawn"]["y"]
            assert 0.5 <= x <= w - 0.5, f"{r['id']} X out of bounds in {name}"
            assert 0.5 <= y <= h - 0.5, f"{r['id']} Y out of bounds in {name}"
            assert r["charger"] in station_ids, f"Unknown charger {r['charger']} in {name}"
            for rk in racks:
                in_rack = (rk["x_min"] - 0.3 <= x <= rk["x_max"] + 0.3) and (
                    rk["y_min"] - 0.3 <= y <= rk["y_max"] + 0.3
                )
                assert not in_rack, f"{r['id']} spawns inside rack {rk['id']} in {name}"
            for px, py in coords:
                assert math.hypot(x - px, y - py) >= 2.0, f"Tight spawn spacing in {name}"
            coords.append((x, y))

    # Deprecated 10/20 operational profiles must not exist in config/fleet/
    for removed in ("scale_10.yaml", "scale_10_large.yaml", "stress_20.yaml", "stress_20_large.yaml"):
        assert not (ROOT / "config/fleet" / removed).exists(), f"Deprecated profile still present: {removed}"


def test_all_warehouse_large_stations_strongly_reachable():
    """Verify every single station (Inbound, Sorting, Charger, Waiting) in warehouse_large is mutually reachable."""
    nav_graph = yaml.safe_load((ROOT / "config/rmf/warehouse_large_nav_graph.yaml").read_text())
    layout = yaml.safe_load((ROOT / "config/warehouse/warehouse_large_layout.yaml").read_text())
    verts = nav_graph["levels"]["L1"]["vertices"]
    lanes = nav_graph["levels"]["L1"]["lanes"]

    g = nx.DiGraph()
    for idx, v in enumerate(verts):
        g.add_node(idx, name=v[2]["name"])
    for lane in lanes:
        g.add_edge(lane[0], lane[1])

    name_to_idx = {v[2]["name"]: idx for idx, v in enumerate(verts)}
    station_names = [s["id"] for s in layout["stations"]]
    assert len(station_names) == 22  # 6 inbound + 8 sorting + 3 charger + 5 waiting

    for src in station_names:
        reachable = nx.descendants(g, name_to_idx[src]) | {name_to_idx[src]}
        for dst in station_names:
            assert name_to_idx[dst] in reachable, f"Station {dst} unreachable from {src} in warehouse_large!"


def test_phase79_balanced_3c5w_rows_and_nav2_native_defaults():
    """Verify Phase 7.9 symmetric 3C/5W row spacing, centered spawns, and pure Nav2-native defaults."""
    layout = yaml.safe_load((ROOT / "config/warehouse/warehouse_large_layout.yaml").read_text())
    chargers = sorted((s for s in layout["stations"] if s["type"] == "charger"), key=lambda s: s["x"])
    waits = sorted((s for s in layout["stations"] if s["type"] == "waiting"), key=lambda s: s["x"])

    assert len(chargers) == 3
    assert len(waits) == 5
    # All 3 chargers on same North row with exact uniform 10.0m spacing symmetric around x=18.0
    assert len({round(c["y"], 3) for c in chargers}) == 1
    chg_xs = [c["x"] for c in chargers]
    assert chg_xs == [8.0, 18.0, 28.0], f"Expected balanced charger row [8, 18, 28], got {chg_xs}"

    # All 5 waiting bays on same South row with exact uniform 6.0m spacing symmetric around x=18.0
    assert len({round(w["y"], 3) for w in waits}) == 1
    wait_xs = [w["x"] for w in waits]
    assert wait_xs == [6.0, 12.0, 18.0, 24.0, 30.0], f"Expected balanced wait row [6, 12, 18, 24, 30], got {wait_xs}"

    # Robot spawns in standard_5 must sit centered inside WAIT_1..5
    std5 = yaml.safe_load((ROOT / "config/fleet/standard_5.yaml").read_text())
    for rob, wbay in zip(std5["robots"], waits):
        assert math.isclose(rob["spawn"]["x"], wbay["x"], abs_tol=1e-4)
        assert math.isclose(rob["spawn"]["y"], wbay["y"], abs_tol=1e-4)

    # Default launch files (and Makefile on host) must run pure Nav2-native (RMF OFF, NavFn A*, MPPI)
    if (ROOT / "Makefile").exists():
        mk = (ROOT / "Makefile").read_text()
        assert "ENABLE_RMF ?= false" in mk
        assert "PLANNER_TYPE ?= navfn" in mk
        assert "CONTROLLER_TYPE ?= mppi" in mk
    launch_txt = (ROOT / "ros2_ws/src/amr_bringup/launch/warehouse_system.launch.py").read_text()
    assert 'DeclareLaunchArgument("enable_rmf", default_value="false")' in launch_txt
    assert 'DeclareLaunchArgument("planner_type", default_value="navfn")' in launch_txt
    assert 'DeclareLaunchArgument("controller_type", default_value="mppi")' in launch_txt
    nav_launch_txt = (ROOT / "ros2_ws/src/amr_navigation/launch/navigation.launch.py").read_text()
    assert 'DeclareLaunchArgument("planner_type", default_value="navfn")' in nav_launch_txt
    assert 'DeclareLaunchArgument("controller_type", default_value="mppi")' in nav_launch_txt
