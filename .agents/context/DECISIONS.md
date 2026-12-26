# DECISIONS.md — Architecture & Engineering Decisions

## ADR-001: Docker & ROS 2 Isolation from Co-Existing Host Projects
- **Status:** Accepted
- **Context:** Host ThinkPad P15 Gen 2 runs `airport_guide_backend` (`ROS_DOMAIN_ID=44`, port `8000`) and `airport_guide_frontend` (port `5173`), plus host ROS 2 Humble (`ROS_DOMAIN_ID=0`).
- **Decision:** Use Compose project name `warehouse_amr_system`, dedicated bridge network `warehouse_amr_net`, configurable `ROS_DOMAIN_ID=77`, RMW `rmw_cyclonedds_cpp`, exposed ports `18080` (backend) and `15173` (frontend), and non-privileged containers without `--network=host`.
- **Consequences:** Zero risk of interfering with existing containers, DDS traffic, or ports.

## ADR-002: Antigravity Customization Structure
- **Status:** Accepted
- **Context:** Antigravity supports `AGENTS.md`, `.agents/rules/*.md`, and `.agents/skills/<name>/SKILL.md` (which replaced deprecated `.agents/workflows/*.md` and provides `/<name>` slash-command invocation).
- **Decision:** Put root summary in `AGENTS.md`, 16 detailed rules in `.agents/rules/`, 20 domain skills + 20 workflow skills in `.agents/skills/`, 12 context docs in `.agents/context/`, and 4 templates in `.agents/templates/`.

## ADR-003: Single-Source-of-Truth Warehouse Coordinate System
- **Status:** Accepted
- **Context:** Warehouse SDF world, occupancy grid map (`.pgm`/`.yaml`), Open-RMF nav graph, station YAML, and dashboard live map must never drift out of sync.
- **Decision:** Define `config/warehouse/warehouse_layout.yaml` (`20.0 m x 15.0 m`, origin `(0.0, 0.0)`) as the single source of truth, paired with a deterministic generator script that emits and validates the SDF world, occupancy map, RMF nav graph, and station registry.

## ADR-004: Multi-Robot TF Ownership & Frame Prefixing
- **Status:** Accepted
- **Context:** Multi-robot Gazebo + EKF + AMCL systems frequently fail due to duplicate `odom -> base_footprint` TF publishers or colliding unprefixed frame names.
- **Decision:** Use shared `map` frame and per-robot frame prefix `robot_XX/`. Strictly enforce single TF owner:
  - `map -> robot_XX/odom`: `/robot_XX/amcl`
  - `robot_XX/odom -> robot_XX/base_footprint`: `/robot_XX/ekf_filter_node` (Gazebo DiffDrive TF disabled)
  - `robot_XX/base_footprint -> ...`: `/robot_XX/robot_state_publisher`

## ADR-005: Open-RMF Native Jazzy Integration
- **Status:** Accepted
- **Context:** Verified `ros-jazzy-rmf-fleet-adapter-python` (`2.7.3`), `ros-jazzy-rmf-traffic-ros2` (`2.7.3`), `ros-jazzy-rmf-task-ros2` (`2.7.3`), `ros-jazzy-rmf-battery` (`0.3.1`), and `ros-jazzy-rmf-building-map-tools` (`1.9.4`) are natively available for ROS 2 Jazzy + Ubuntu 24.04.
- **Decision:** Integrate native Open-RMF (`rmf_traffic_schedule`, `rmf_traffic_blockade`, `rmf_task_dispatcher`, `rmf_fleet_adapter` EasyFullControl) directly rather than re-inventing a custom fleet/traffic core. Supplement with a thin domain-specific WMS sorting task generator (`amr_task_manager`) and fleet safety supervisor (`amr_fleet_adapter`) for warehouse sorting rules, battery guards, and software stop controls.

## ADR-006: Dual Simulation Backend (`gazebo` Physics + `lightweight` Scale Mode)
- **Status:** Accepted
- **Context:** Running 5 robots in Gazebo Harmonic with LiDAR + Nav2 + EKF + AMCL fits comfortably on ThinkPad P15 Gen 2 (i7-11850H, 31 GB RAM, RTX A3000), while 10–20 simultaneous full Gazebo+Nav2 instances may hit CPU/RTF limits.
- **Decision:** Support full Gazebo Harmonic physics for `dev_1`, `standard_5`, and scale probing (`scale_10`, `stress_20`), PLUS an explicitly labeled `lightweight` kinematic simulation profile using the exact same ROS 2 robot interfaces and Open-RMF stack for 10–20 robot fleet/traffic stress tests. Benchmark reports strictly separate Gazebo physics results from lightweight simulation results.

## ADR-007: Backend Architecture (FastAPI + Pluggable Storage)
- **Status:** Accepted
- **Context:** Dashboard needs low-latency live map telemetry, robot/task/traffic/charging/analytics views, and real command controls without requiring a separate database server in MVP.
- **Consequences:** Low latency, zero external DB setup for MVP, clean upgrade path to PostgreSQL/TimescaleDB.

## ADR-008: Phase 7.1 Open-RMF Single-Authority Unification & Scalable `warehouse_large` Layout
- **Status:** Accepted
- **Context:** Phase 7.1 independent audit revealed that commit `29b3955` launched Open-RMF nodes without registering any participants (`participants: []`) and relied on custom `TrafficCoordinator`/`TaskEngine` for routing and dispatch, creating architectural duplication; additionally, 20 robots in `20m × 15m` suffered 74% node saturation and ground-truth collisions.
- **Decision:**
  1. Make native Open-RMF (`rmf_adapter.Adapter` + `EasyFullControl` + `rmf_traffic_schedule` + `rmf_traffic_blockade` + `mutex_group_supervisor` + `rmf_task_dispatcher`) the single authoritative traffic/routing/dispatch engine, reducing `TrafficCoordinator` to a non-conflicting safety/progress/livelock auditor and `TaskEngine` to a WMS order book + physical station capacity & payload integrity gate.
  2. Retain `20m × 15m` (`warehouse_sorting`) as default for 1–5 robots and introduce geometrically engineered `warehouse_large` (`36m × 24m`, 6 inbound, 8 sorting, 8 chargers, 12 waiting bays, 20 off-highway spawn bays) parameterized purely via config with zero core logic changes.
  3. Parameterize `docker/compose.yaml` container/network/volume names with `${AMR_RESOURCE_PREFIX:-warehouse_amr}` to support parallel isolated clean-checkout testing.
- **Consequences:** Real RMF schedule registration/itineraries/negotiations verified across 1–20 robots, `0` GT collisions in `scale_10_large` Gazebo and `stress_20_large` Lightweight, and clean-checkout isolation verified alongside running host stacks.


## ADR-009: Phase 7.2 Continuous Task Execution, NVIDIA GPU EGL Offloading & 60 FPS Dual-Layer Dashboard
- **Status:** Accepted
- **Context:** Direct user testing after Phase 7.1 exposed post-delivery IDLE stalls at sorting bays (caused by invalid `category: "go_to_place"` vacate requests, station lock cascade on idle robots, and charging robots stealing bids), Gazebo GUI black screen on ThinkPad P15 Gen 2 (missing `$XAUTHORITY`, `/dev/dri`, NVIDIA PRIME/GLX vars, `10_nvidia.json` EGL ICD, and SDF `<gui>` camera), choppy 4 Hz Canvas rendering, undifferentiated paths, and shared state-based robot colors.
- **Decision:**
  1. **Continuous Open-RMF Task Lifecycle:** Wrap all direct `go_to_place` vacate/waypoint requests in valid `"category": "compose"`, restrict station blocking to active tasks or immovable/busy robots, use native Open-RMF `Commission` (`accept_dispatched_tasks=False` + `reassign_dispatched_tasks()`) during charging, require RMF cancel ACK before re-queueing, and return `amr_robot_agent` cleanly to `IDLE` after waiting-bay vacate.
  2. **NVIDIA GPU Headless EGL + 3D GUI Profiles:** Ship portable `docker/10_nvidia.json` (`libEGL_nvidia.so.0`) mounted in `docker/compose.gpu.yaml` and `docker/compose.gui.yaml`, embed explicit `<scene>` + `<gui>` elevated camera in generated SDF worlds, and expose 3 clean Makefile profiles (`make demo-5` CPU fallback, `make demo-5-gpu`/`make scale-10-gpu` NVIDIA EGL headless, `make demo-1-gui`/`make demo-5-gui` NVIDIA 3D GUI). Keep Nav2/AMCL/EKF/RMF on CPU where officially supported.
  3. **60 FPS Dual-Layer Dashboard & 20-Robot Identity Palette:** Stream telemetry at 10 Hz into a decoupled `useFleetStream` ref store (throttling React tables to ~3.5 Hz), render static map layers to an offscreen canvas and dynamic layers via `requestAnimationFrame` with bounded `±π` pose/yaw interpolation, distinguish RMF Planned (dashed) vs Nav2 Path (dotted) vs Actual Trail (solid ring buffer), and enforce a fixed 20-robot identity color palette separated from state indicators. Retain Dual-Layer Canvas 2D over WebGL/PixiJS because frame cost is <2 ms at 60 FPS for 5–20 robots without WebGL context fragility.
- **Consequences:** 36/36 tasks completed in 30-min GPU soak (`RTF=1.000`, `0` OBB collisions, `0` sorting-bay stalls), Gazebo 3D GUI visually verified on RTX A3000 (`100% RTF`), 10-robot Gazebo unlocked via GPU EGL (`35.6s` boot, `RTF=0.848`), and Dashboard verified at live `60 FPS` (`0` console errors).
