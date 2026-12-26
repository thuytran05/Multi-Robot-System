#!/usr/bin/env python3
"""
Single-Source-of-Truth Warehouse Asset Generator.

Reads config/warehouse/warehouse_layout.yaml and deterministically generates:
  1. ros2_ws/src/amr_simulation/worlds/warehouse_sorting.sdf  (Gazebo Harmonic)
  2. ros2_ws/src/amr_simulation/maps/warehouse_sorting.pgm    (Occupancy Grid)
  3. ros2_ws/src/amr_simulation/maps/warehouse_sorting.yaml   (Nav2 Map Server)
  4. config/warehouse/stations.yaml                           (Station Registry)
  5. config/rmf/warehouse_nav_graph.yaml                      (RMF Nav Graph)
  6. config/rmf/warehouse.building.yaml                       (RMF Building Map)

Also validates geometric clearance and coordinate consistency across all outputs.
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
from typing import Any

import yaml


ROOT = Path(__file__).resolve().parent.parent


def load_layout(path: Path) -> dict[str, Any]:
    with path.open("r", encoding="utf-8") as f:
        return yaml.safe_load(f)


def generate_occupancy_map(layout: dict[str, Any], out_dir: Path, prefix: str = "warehouse_sorting") -> tuple[Path, Path]:
    """Generate 2D PGM occupancy map + YAML matching warehouse walls & racks."""
    wh = layout["warehouse"]
    width_m = float(wh["width"])
    height_m = float(wh["height"])
    res = float(wh["map_resolution"])
    wall_t = float(wh["wall_thickness"])

    px_w = int(round(width_m / res))
    px_h = int(round(height_m / res))

    # 254 = free, 0 = occupied
    grid = bytearray([254] * (px_w * px_h))

    def mark_rect(x_min: float, x_max: float, y_min: float, y_max: float, val: int = 0) -> None:
        ix0 = max(0, int(math.floor(x_min / res)))
        ix1 = min(px_w - 1, int(math.ceil(x_max / res)))
        iy0 = max(0, int(math.floor(y_min / res)))
        iy1 = min(px_h - 1, int(math.ceil(y_max / res)))
        for iy in range(iy0, iy1 + 1):
            # PGM row 0 is top (max Y)
            row = (px_h - 1) - iy
            row_off = row * px_w
            for ix in range(ix0, ix1 + 1):
                grid[row_off + ix] = val

    # Outer perimeter walls
    mark_rect(0.0, width_m, 0.0, wall_t)
    mark_rect(0.0, width_m, height_m - wall_t, height_m)
    mark_rect(0.0, wall_t, 0.0, height_m)
    mark_rect(width_m - wall_t, width_m, 0.0, height_m)

    # Storage racks
    for rack in layout.get("racks", []):
        mark_rect(rack["x_min"], rack["x_max"], rack["y_min"], rack["y_max"])

    # Optionally mapped static obstacles
    for obs in layout.get("static_obstacles", []):
        if obs.get("include_in_static_map", False):
            hx = obs["size_x"] / 2.0
            hy = obs["size_y"] / 2.0
            mark_rect(obs["x"] - hx, obs["x"] + hx, obs["y"] - hy, obs["y"] + hy)

    out_dir.mkdir(parents=True, exist_ok=True)
    pgm_path = out_dir / f"{prefix}.pgm"
    yaml_path = out_dir / f"{prefix}.yaml"

    with pgm_path.open("wb") as f:
        header = f"P5\n{px_w} {px_h}\n255\n".encode("ascii")
        f.write(header)
        f.write(grid)

    map_meta = {
        "image": f"{prefix}.pgm",
        "mode": "trinary",
        "resolution": res,
        "origin": [0.0, 0.0, 0.0],
        "negate": 0,
        "occupied_thresh": 0.65,
        "free_thresh": 0.25,
    }
    with yaml_path.open("w", encoding="utf-8") as f:
        yaml.safe_dump(map_meta, f, sort_keys=False)

    return pgm_path, yaml_path


def _box_model(name: str, cx: float, cy: float, cz: float, sx: float, sy: float, sz: float, rgba: str) -> str:
    return f"""    <model name="{name}">
      <static>true</static>
      <pose>{cx:.3f} {cy:.3f} {cz:.3f} 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
        </collision>
        <visual name="visual">
          <geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>
          <material>
            <ambient>{rgba}</ambient>
            <diffuse>{rgba}</diffuse>
          </material>
        </visual>
      </link>
    </model>"""


def _floor_marker(name: str, cx: float, cy: float, sx: float, sy: float, rgba: str) -> str:
    return f"""    <model name="marker_{name}">
      <static>true</static>
      <pose>{cx:.3f} {cy:.3f} 0.002 0 0 0</pose>
      <link name="link">
        <visual name="visual">
          <geometry><box><size>{sx:.3f} {sy:.3f} 0.004</size></box></geometry>
          <material>
            <ambient>{rgba}</ambient>
            <diffuse>{rgba}</diffuse>
          </material>
        </visual>
      </link>
    </model>"""


def generate_sdf_world(layout: dict[str, Any], out_path: Path) -> Path:
    """Generate lightweight Gazebo Harmonic SDF world matching warehouse_layout.yaml."""
    wh = layout["warehouse"]
    w = float(wh["width"])
    h = float(wh["height"])
    wt = float(wh["wall_thickness"])
    wh_z = float(wh["wall_height"])

    models: list[str] = []

    # Outer walls
    models.append(_box_model("wall_south", w / 2.0, wt / 2.0, wh_z / 2.0, w, wt, wh_z, "0.65 0.68 0.72 1"))
    models.append(_box_model("wall_north", w / 2.0, h - wt / 2.0, wh_z / 2.0, w, wt, wh_z, "0.65 0.68 0.72 1"))
    models.append(_box_model("wall_west", wt / 2.0, h / 2.0, wh_z / 2.0, wt, h, wh_z, "0.65 0.68 0.72 1"))
    models.append(_box_model("wall_east", w - wt / 2.0, h / 2.0, wh_z / 2.0, wt, h, wh_z, "0.65 0.68 0.72 1"))

    # Storage racks
    for rack in layout.get("racks", []):
        cx = (rack["x_min"] + rack["x_max"]) / 2.0
        cy = (rack["y_min"] + rack["y_max"]) / 2.0
        sx = rack["x_max"] - rack["x_min"]
        sy = rack["y_max"] - rack["y_min"]
        sz = float(rack["height"])
        models.append(_box_model(rack["id"], cx, cy, sz / 2.0, sx, sy, sz, "0.22 0.38 0.58 1"))

    # Static obstacles (e.g., pallet)
    for obs in layout.get("static_obstacles", []):
        models.append(
            _box_model(
                obs["id"],
                float(obs["x"]),
                float(obs["y"]),
                float(obs["size_z"]) / 2.0,
                float(obs["size_x"]),
                float(obs["size_y"]),
                float(obs["size_z"]),
                "0.78 0.52 0.18 1",
            )
        )

    # Station floor markers (visual only, no collision)
    station_colors = {
        "inbound": "0.15 0.65 0.90 0.85",
        "sorting": "0.18 0.75 0.40 0.85",
        "charger": "0.95 0.78 0.10 0.85",
        "waiting": "0.55 0.55 0.65 0.75",
    }
    for st in layout.get("stations", []):
        rgba = station_colors.get(st["type"], "0.5 0.5 0.5 0.8")
        models.append(_floor_marker(st["id"], float(st["x"]), float(st["y"]), 0.75, 0.75, rgba))

    # Dynamic obstacles are generated as standalone physical SDF models in models/<id>.sdf
    # and spawned conditionally via `enable_dynamic_pedestrian` launch arg (Phase 7.6 P1).
    # This fixes the Gazebo Harmonic <actor> pose-doubling bug and provides real collision + LiDAR visibility.

    sdf = f"""<?xml version="1.0" ?>
<!-- Auto-generated from config/warehouse/warehouse_layout.yaml. Do not hand-edit. -->
<sdf version="1.9">
  <world name="{wh['name']}">
    <physics name="warehouse_physics" type="ode">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>250</real_time_update_rate>
    </physics>

    <scene>
      <ambient>0.65 0.65 0.68 1.0</ambient>
      <background>0.12 0.14 0.18 1.0</background>
      <shadows>false</shadows>
    </scene>

    <!-- Familiar Gazebo Harmonic GUI layout loaded via gz sim -g + config/gazebo/gui_*.config
         (keeps EntityTree, ComponentInspector, TransformControl, WorldControl, WorldStats) -->

    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster">
      <state_hertz>30</state_hertz>
      <dynamic_pose_hertz>30</dynamic_pose_hertz>
    </plugin>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>

    <light type="directional" name="warehouse_sun">
      <cast_shadows>false</cast_shadows>
      <pose>{w/2.0:.1f} {h/2.0:.1f} 14 0 0 0</pose>
      <diffuse>0.92 0.92 0.92 1</diffuse>
      <specular>0.25 0.25 0.25 1</specular>
      <direction>-0.3 -0.2 -0.9</direction>
    </light>

    <model name="warehouse_floor">
      <static>true</static>
      <pose>{w/2.0:.3f} {h/2.0:.3f} 0 0 0 0</pose>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>{w:.2f} {h:.2f}</size></plane></geometry>
          <surface>
            <friction>
              <ode><mu>1.0</mu><mu2>1.0</mu2></ode>
            </friction>
          </surface>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>{w:.2f} {h:.2f}</size></plane></geometry>
          <material>
            <ambient>0.86 0.87 0.89 1</ambient>
            <diffuse>0.86 0.87 0.89 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

{chr(10).join(models)}
  </world>
</sdf>
"""
    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_text(sdf, encoding="utf-8")
    return out_path


def generate_dynamic_obstacle_models(layout: dict[str, Any], models_dir: Path) -> list[Path]:
    """
    Generate standalone physical Gazebo Harmonic SDF models for dynamic obstacles (Phase 7.6 P1).
    Each model has real <collision> and <visual> geometry (detected by 2D gpu_lidar & Nav2)
    plus VelocityControl & OdometryPublisher so it patrols smoothly without wall/rack overlap.
    """
    models_dir.mkdir(parents=True, exist_ok=True)
    generated: list[Path] = []
    for dyn in layout.get("dynamic_obstacles", []):
        oid = str(dyn["id"])
        r = float(dyn["radius"])
        dz = float(dyn["height"])
        # High roll/pitch inertia + zero friction keeps the upright cylinder gliding smoothly on the floor
        model_sdf = f"""<?xml version="1.0" ?>
<!-- Auto-generated from warehouse layout YAML (Phase 7.6 P1 dynamic physical obstacle). -->
<sdf version="1.9">
  <model name="{oid}">
    <static>false</static>
    <link name="base_link">
      <pose>0 0 {dz / 2.0:.3f} 0 0 0</pose>
      <inertial>
        <mass>65.0</mass>
        <inertia>
          <ixx>100.0</ixx><ixy>0</ixy><ixz>0</ixz>
          <iyy>100.0</iyy><iyz>0</iyz>
          <izz>2.5</izz>
        </inertia>
      </inertial>
      <collision name="collision">
        <geometry>
          <cylinder>
            <radius>{r:.3f}</radius>
            <length>{dz:.3f}</length>
          </cylinder>
        </geometry>
        <surface>
          <friction>
            <ode><mu>0.0</mu><mu2>0.0</mu2></ode>
          </friction>
        </surface>
      </collision>
      <visual name="body_visual">
        <geometry>
          <cylinder>
            <radius>{r:.3f}</radius>
            <length>{dz * 0.78:.3f}</length>
          </cylinder>
        </geometry>
        <pose>0 0 {-dz * 0.11:.3f} 0 0 0</pose>
        <material>
          <ambient>0.88 0.34 0.18 1</ambient>
          <diffuse>0.88 0.34 0.18 1</diffuse>
        </material>
      </visual>
      <visual name="head_visual">
        <geometry>
          <sphere><radius>{min(0.16, r * 0.68):.3f}</radius></sphere>
        </geometry>
        <pose>0 0 {dz * 0.38:.3f} 0 0 0</pose>
        <material>
          <ambient>0.94 0.80 0.66 1</ambient>
          <diffuse>0.94 0.80 0.66 1</diffuse>
        </material>
      </visual>
    </link>
    <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl">
      <topic>/model/{oid}/cmd_vel</topic>
    </plugin>
    <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
      <odom_frame>world</odom_frame>
      <robot_base_frame>{oid}</robot_base_frame>
      <odom_topic>/model/{oid}/odometry</odom_topic>
      <odom_publish_frequency>10</odom_publish_frequency>
    </plugin>
  </model>
</sdf>
"""
        p = models_dir / f"{oid}.sdf"
        p.write_text(model_sdf, encoding="utf-8")
        generated.append(p)
    return generated


def generate_stations_and_rmf(
    layout: dict[str, Any],
    stations_out: Path,
    rmf_dir: Path,
    nav_graph_filename: str = "warehouse_nav_graph.yaml",
) -> tuple[Path, Path]:
    """Generate station registry YAML and Open-RMF compatible nav graph YAML."""
    stations_out.parent.mkdir(parents=True, exist_ok=True)
    rmf_dir.mkdir(parents=True, exist_ok=True)

    # Build vertex index table: stations + waypoints
    vertices: list[dict[str, Any]] = []
    name_to_idx: dict[str, int] = {}

    for st in layout["stations"]:
        idx = len(vertices)
        name_to_idx[st["id"]] = idx
        vertices.append({
            "index": idx,
            "name": st["id"],
            "x": float(st["x"]),
            "y": float(st["y"]),
            "yaw": float(st.get("yaw", 0.0)),
            "is_charger": st["type"] == "charger",
            "is_parking_spot": st["type"] in ("waiting", "charger"),
            "is_holding_point": st["type"] == "waiting",
            "station_type": st["type"],
        })

    for wp in layout["waypoints"]:
        idx = len(vertices)
        name_to_idx[wp["id"]] = idx
        is_narrow = bool(wp.get("is_narrow_aisle", False))
        # Keep is_holding_point strictly on non-narrow intersections (+ WAIT_* bays);
        # putting is_holding_point on straight spur junctions adjacent to WAIT_* triggers
        # a ResponsiveWait stack overflow in rmf_fleet_adapter 2.7.3.
        is_hold = bool(wp.get("is_intersection", False)) and not is_narrow
        vertices.append({
            "index": idx,
            "name": wp["id"],
            "x": float(wp["x"]),
            "y": float(wp["y"]),
            "yaw": 0.0,
            "is_charger": False,
            "is_parking_spot": False,
            "is_holding_point": is_hold,
            "is_intersection": bool(wp.get("is_intersection", False)),
            "is_narrow_aisle": is_narrow,
            "station_type": "waypoint",
        })

    # Write station registry (preserving full docking_pose / approach_pose / tolerances)
    dock_defaults = layout.get("docking_defaults", {})
    stations_dict: dict[str, Any] = {}
    for st in layout["stations"]:
        stype = str(st["type"])
        ddef = dock_defaults.get(stype, {})
        sx, sy, syaw = float(st["x"]), float(st["y"]), float(st.get("yaw", 0.0))
        off_m = float(ddef.get("approach_offset_m", 0.95))
        default_app = [round(sx + off_m * math.cos(syaw), 3), round(sy + off_m * math.sin(syaw), 3), syaw]
        stations_dict[st["id"]] = {
            "type": stype,
            "x": sx,
            "y": sy,
            "yaw": syaw,
            "capacity": int(st.get("capacity", 1)),
            "nav_vertex": name_to_idx[st["id"]],
            "approach_direction": str(st.get("approach_direction", ddef.get("approach_direction", ""))),
            "departure_direction": str(st.get("departure_direction", ddef.get("departure_direction", ""))),
            "entry_mode": str(st.get("entry_mode", ddef.get("entry_mode", "reverse_in"))),
            "approach_pose": [float(v) for v in st.get("approach_pose", default_app)],
            "docking_pose": [float(v) for v in st.get("docking_pose", [sx, sy, syaw])],
            "position_tolerance_m": float(st.get("position_tolerance_m", ddef.get("position_tolerance_m", 0.08))),
            "angular_tolerance_deg": float(st.get("angular_tolerance_deg", ddef.get("angular_tolerance_deg", 4.5))),
            "docking_speed_mps": float(st.get("docking_speed_mps", ddef.get("docking_speed_mps", 0.12))),
        }

    station_registry = {
        "warehouse_name": layout["warehouse"]["name"],
        "dimensions": {
            "width": layout["warehouse"]["width"],
            "height": layout["warehouse"]["height"],
        },
        "stations": stations_dict,
    }
    with stations_out.open("w", encoding="utf-8") as f:
        yaml.safe_dump(station_registry, f, sort_keys=False)

    # Open-RMF standard nav_graph YAML format (compatible with rmf_fleet_adapter.parse_graph)
    terminal_station_ids = {
        st["id"] for st in layout["stations"] if st["type"] in ("inbound", "sorting", "charger")
    }
    rmf_vertices = []
    for v in vertices:
        props: dict[str, Any] = {"name": v["name"]}
        if v["is_charger"]:
            props["is_charger"] = True
        if v["is_parking_spot"]:
            props["is_parking_spot"] = True
        if v["is_holding_point"]:
            props["is_holding_point"] = True
        # Phase 7.7 P0: Native Open-RMF mutex on every terminal work/charge bay vertex.
        # Because each terminal bay connects to an un-mutexed highway junction, this enforces
        # strict single-robot bay exclusivity inside rmf_mutex_group_supervisor with zero deadlock risk.
        if v["name"] in terminal_station_ids:
            props["mutex"] = f"station_{v['name']}"
        rmf_vertices.append([v["x"], v["y"], props])

    rmf_lanes = []
    for lane in layout["lanes"]:
        u = name_to_idx[lane["from"]]
        v = name_to_idx[lane["to"]]
        lane_props: dict[str, Any] = {}
        if lane.get("mutex_group"):
            lane_props["mutex"] = lane["mutex_group"]
        if lane.get("narrow_aisle"):
            lane_props["speed_limit"] = 0.40
        elif lane["from"] in terminal_station_ids or lane["to"] in terminal_station_ids:
            # Realistic industrial docking speed (0.35 m/s) on terminal station spurs:
            # strongly discourages RMF negotiation from ducking into unrelated SORTING/INBOUND/CHARGER bays
            # while keeping highway/WAIT holding preferred and avoiding rmf_traffic 2.7.3 close_lanes OOM.
            lane_props["speed_limit"] = 0.35
        rmf_lanes.append([u, v, lane_props])
        if lane.get("bidirectional", True):
            rmf_lanes.append([v, u, dict(lane_props)])

    rmf_graph = {
        "building_name": layout["warehouse"]["name"],
        "levels": {
            "L1": {
                "vertices": rmf_vertices,
                "lanes": rmf_lanes,
            }
        },
    }
    nav_graph_path = rmf_dir / nav_graph_filename
    with nav_graph_path.open("w", encoding="utf-8") as f:
        yaml.safe_dump(rmf_graph, f, sort_keys=False)

    return stations_out, nav_graph_path


def validate_layout(layout: dict[str, Any]) -> None:
    """Verify no station or waypoint overlaps walls or racks."""
    wh = layout["warehouse"]
    wt = float(wh["wall_thickness"])
    margin = 0.30

    def in_rack(x: float, y: float) -> str | None:
        for r in layout.get("racks", []):
            if (r["x_min"] - margin <= x <= r["x_max"] + margin) and (
                r["y_min"] - margin <= y <= r["y_max"] + margin
            ):
                return r["id"]
        return None

    for group in ("stations", "waypoints"):
        for item in layout.get(group, []):
            x, y = float(item["x"]), float(item["y"])
            if not (wt + margin <= x <= wh["width"] - wt - margin):
                raise ValueError(f"{item['id']} X={x} violates outer wall clearance")
            if not (wt + margin <= y <= wh["height"] - wt - margin):
                raise ValueError(f"{item['id']} Y={y} violates outer wall clearance")
            hit = in_rack(x, y)
            if hit:
                raise ValueError(f"{item['id']} ({x},{y}) overlaps rack {hit} (margin {margin}m)")

    # Validate entire swept volume of every dynamic obstacle against walls & racks (Phase 7.6 P1)
    for dyn in layout.get("dynamic_obstacles", []):
        oid = str(dyn["id"])
        rad = float(dyn.get("radius", 0.25))
        dyn_margin = rad + 0.30
        x0, y0 = float(dyn["start_x"]), float(dyn["start_y"])
        x1, y1 = float(dyn["end_x"]), float(dyn["end_y"])
        steps = max(20, int(math.ceil(math.hypot(x1 - x0, y1 - y0) / 0.25)))
        for s in range(steps + 1):
            t = s / steps
            px = x0 + (x1 - x0) * t
            py = y0 + (y1 - y0) * t
            if not (wt + dyn_margin <= px <= wh["width"] - wt - dyn_margin):
                raise ValueError(f"Dynamic obstacle {oid} at ({px:.2f},{py:.2f}) violates outer wall clearance")
            if not (wt + dyn_margin <= py <= wh["height"] - wt - dyn_margin):
                raise ValueError(f"Dynamic obstacle {oid} at ({px:.2f},{py:.2f}) violates outer wall clearance")
            for r in layout.get("racks", []):
                if (r["x_min"] - dyn_margin <= px <= r["x_max"] + dyn_margin) and (
                    r["y_min"] - dyn_margin <= py <= r["y_max"] + dyn_margin
                ):
                    raise ValueError(
                        f"Dynamic obstacle {oid} swept path ({px:.2f},{py:.2f}) overlaps rack {r['id']} "
                        f"(required clearance {dyn_margin:.2f}m)"
                    )


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate consistent warehouse assets.")
    parser.add_argument(
        "--layout",
        type=Path,
        default=ROOT / "config/warehouse/warehouse_layout.yaml",
    )
    parser.add_argument(
        "--prefix",
        default="warehouse_sorting",
        help="Asset prefix (`warehouse_sorting` default, or e.g. `warehouse_large`).",
    )
    args = parser.parse_args()

    layout = load_layout(args.layout)
    validate_layout(layout)

    prefix = args.prefix
    stations_out = (
        ROOT / "config/warehouse/stations.yaml"
        if prefix == "warehouse_sorting"
        else ROOT / f"config/warehouse/{prefix}_stations.yaml"
    )
    nav_filename = (
        "warehouse_nav_graph.yaml"
        if prefix == "warehouse_sorting"
        else f"{prefix}_nav_graph.yaml"
    )

    pgm_path, yaml_path = generate_occupancy_map(layout, ROOT / "ros2_ws/src/amr_simulation/maps", prefix=prefix)
    sdf_path = generate_sdf_world(layout, ROOT / f"ros2_ws/src/amr_simulation/worlds/{prefix}.sdf")
    dyn_models = generate_dynamic_obstacle_models(layout, ROOT / "ros2_ws/src/amr_simulation/models")
    stations_path, nav_graph_path = generate_stations_and_rmf(
        layout,
        stations_out,
        ROOT / "config/rmf",
        nav_graph_filename=nav_filename,
    )

    print("Generated & validated coordinate-consistent warehouse assets:")
    for p in (pgm_path, yaml_path, sdf_path, *dyn_models, stations_path, nav_graph_path):
        print(f"  - {p.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
