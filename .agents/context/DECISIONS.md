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
- **Consequences:** 36/36 finished tasks succeeded in 30-min GPU soak (`RTF=1.000`, `0` OBB collisions; audited in Phase 7.3 as `PARTIAL` due to 10 pending backlog, 3 unverified IDLE events, and unfinished 1× charge), Gazebo 3D GUI visually verified on RTX A3000 (`100% RTF`), and Dashboard verified at live `60 FPS`.

## ADR-010: Phase 7.3 5-Robot `warehouse_large` Operational Default, Real `idle_reason` Diagnostics & Clean 2-Layer Continuous Polyline LiveMap
- **Status:** Accepted
- **Context:** Direct user operation on ThinkPad P15 Gen 2 showed that: (1) 5 full-physics Gazebo robots are the realistic standard fleet for this workstation (10/20 operational targets are unnecessary clutter), while the larger `36m × 24m` `warehouse_large` map provides far better operational realism; (2) orange narrow-aisle dashes, red patrol dashes, base RMF graph lanes, waypoint dots, and Actual Trails visually cluttered the operator map; (3) discrete nearest-vertex `trimRouteAhead()` caused routes to pull backward behind moving robots on sparse corridors; and (4) robot IDLE states needed verified runtime cause reporting (`idle_reason`) rather than guesswork.
- **Decision:**
  1. **Default 5-Robot & 1-Robot on `warehouse_large` (`36m × 24m`):** Make `warehouse_large` the default layout across `standard_5`, `dev_1`, Docker Compose, launch files, Fleet Adapter, and Backend; remove `scale_10*`/`stress_20*` operational profiles and Makefile targets while preserving historical benchmark JSONs and keeping core code YAML-configurable for arbitrary N robots. Isolate accelerated charging verification in `config/fleet/standard_5_charge_test.yaml` (`charge_rate_multiplier: 18.0`) separate from physical default `1.0`.
  2. **Clean 2-Layer LiveMap & Continuous Polyline Segment Projection:** Remove base RMF lanes, narrow-aisle dashes, patrol dashes, waypoint dots, and Actual Trail (including ring buffer in `useFleetStream.ts`) from visualization ONLY while keeping all underlying Open-RMF/Nav2/obstacle logic intact. Keep strictly 2 independent layers — **RMF Planned Route** (dashed, default ON) and **Nav2 Navigation Path** (solid from `/<ns>/plan`, default OFF) — shortened every `requestAnimationFrame` via orthogonal segment projection + monotonic cumulative arc-length tracking (`frontend/src/utils/pathProjection.ts`) keyed by backend `rmf_itinerary_seq`/`nav2_path_seq` and path fingerprint.
  3. **Verified Runtime `idle_reason` Diagnostics & Per-Node Profiling:** Compute exact `idle_reason` + `idle_reason_detail` in `fleet_adapter_node.py` (logging `[WARN] [DIAGNOSTIC]` on `UNKNOWN`), add late-ACK & 15s cancel-ACK timeout guards, and keep Python `amr_robot_agent` (with NumPy-vectorized 360° LiDAR guard) since 5 GPU Gazebo robots use only `36.2%` host CPU at `RTF=1.000`.
- **Consequences:** Fixed-set 20-task continuous lifecycle + full charging recovery UAT achieved **`20/20 PASS`** (`phase73_20task_uat.json`, `RTF=0.999`, `0` collisions/OBB/deadlocks/unknown IDLE, `305` RMF itineraries, `81/82` negotiations), `22/22` automated tests PASS (`14` Python + `8` TS), and live browser verification confirmed clean **`60 FPS · 9.9 Hz`** path shrinking with zero backward pull.

## ADR-011: Phase 7.4 Unified Physical/Logical `StationResourceManager` & Crash-Free RMF Commission/Cancel
- **Status:** Accepted
- **Context:** Real user testing exposed a fleet resource bug where a freshly charged robot (`robot_05`) stayed parked inside a charger bay after logical occupancy was cleared at 95% SOC, causing a manual `Send to Charger` for `robot_02` to assign the physically occupied bay; additionally, stopping a robot while `perform_action(charge)` was active triggered a pybind11 SIGSEGV (`-11`) in `rmf_fleet_adapter_python 2.7.3` via `unstable_decommission()`/`kill_task()`.
- **Decision:**
  1. Introduce `StationResourceManager` (`ros2_ws/src/amr_fleet_adapter/amr_fleet_adapter/resource_manager.py`) as the single atomic authority for all charging bays and waiting bays, separating `reserved_by` (logical, guarded by `mission_id`), `occupied_by` (2D OBB SAT footprint with `0.15 m` enter / `0.25 m` exit hysteresis), and 6 explicit states (`AVAILABLE`, `RESERVED`, `OCCUPIED`, `CHARGING`, `VACATING`, `BLOCKED`), scored by directed navigation-graph route distance, with a priority anti-starvation `charging_queue` and zero fallback to occupied waiting bays.
  2. Keep chargers in `VACATING` upon full charge until footprint clearance is verified; include `charger_stations` in `_maybe_vacate_idle_robots()`; make `send_to_charger` strictly idempotent and check availability before preempting active tasks via RMF cancel ACK.
  3. Replace all `unstable_decommission()` / `unstable_declare_holding()` / `RobotUpdateHandle.kill_task/cancel_task` C++ pybind11 calls with stable `Commission` updates and ROS 2 `/task_api_requests` `cancel_task_request`; raise Open-RMF `vicinity` (`0.42 -> 0.50 m`) and Nav2 `local_costmap.inflation_radius` (`0.36 -> 0.42 m`).
  4. Standardize future E2E UAT task batches to **10 unique task IDs** on 5 GPU Gazebo robots (`warehouse_large`) with focused fail-fast tests before running E2E.
- **Consequences:** `28/28` automated tests PASS, 7/7 live Gazebo focused tests PASS, final 10-task E2E UAT **`PASS`** (`phase74_charging_uat.json`: `10/10`, `RTF=1.000`, `0` violations, `0` collisions/deadlocks/no-progress/unknown IDLE, `min_obb_clearance=0.094m`, `8/8` chargers `AVAILABLE`), and live browser Charging UI verified (`0` console/HTTP errors).

## ADR-012: Phase 7.5 Full Mission-Leg Route Preview, Industrial Light Theme & Decoupled 1 Hz Resource Telemetry
- **Status:** Accepted
- **Context:** Operator feedback identified four UX/observability gaps: (1) partial RMF itineraries truncated the dashed RMF Planned Route mid-corridor with a misplaced target marker; (2) dark theme and shared `#10b981` green between `CHARGER AVAILABLE` and `SORTING` reduced legibility; (3) calling `psutil.cpu_percent()` inside 10 Hz `get_snapshot()` displayed jumpy Host CPU (~50%) instead of Docker Project CPU (~38.5–41.6%); and (4) runtime CPU needed controlled before/after profiling without sacrificing any Phase 7.4 safety margins.
- **Decision:**
  1. Separate `mission_route` / `mission_route_source` (`rmf_itinerary`, `rmf_itinerary_plus_graph`, `graph_preview`) / `mission_destination_xy` from raw `rmf_itinerary` and `nav2_path` via cached `route_planner.py`, never merging pickup+dropoff legs or cutting across racks.
  2. Standardize Industrial Light Theme design tokens across all 9 pages + Canvas 2D (`#F1F5F9`/`#FFFFFF`/`#0F172A`/`#CBD5E1`) and lock station identity colors (`INBOUND=#2563EB`, `SORTING=#16A34A`, `CHARGER=#D97706` + `⚡` across all 6 states, `WAIT=#64748B`).
  3. Move all Host/cgroup Project CPU, RAM, NVIDIA GPU/VRAM, and Gazebo RTF sampling into a dedicated 1 Hz `SystemResourceMonitor` thread with bounded 30-min ring buffer (`GET /api/resources?window_min=5|15|30`), compact 10 Hz WS frames, broad-phase AABB filtering before exact OBB SAT, and single resource reconcile per fleet tick while keeping all Phase 7.4 safety parameters untouched.
- **Consequences:** `34/34` automated tests PASS, `-20.7%` to `-28.2%` smaller REST snapshots, `-31.6%` lower `backend_uvicorn` CPU, `-10.1 pp` lower Host CPU peak at `RTF=1.000`, `1,477/1,477` full mission-leg checks with `0` tail mismatches, `10/10` E2E UAT `PASS` (`phase75_10task_uat.json`, `min_obb_clearance=0.173m`, `0` violations), and live Light Theme browser audit `PASS` (`0` console/HTTP errors).

## ADR-013: Phase 7.6 Decoupled Gazebo Server/GUI, Physical Dynamic Pedestrian & Per-Source Monotonic Telemetry
- **Status:** Accepted
- **Context:** Real user operation exposed 7 issues: (1) passive React `onWheel` scrolled the page while zooming Live Map; (2) premature `0.35 m` spur-exit `exec_done.finished()` triggered RMF U-turns back into terminal bays; (3) Gazebo `<actor>` pose-doubling embedded `pedestrian_large_01` in walls without collision geometry; (4) monolithic `gz sim -r` + custom SDF `<gui>` stripped Entity Tree/Inspector and drove ~98.9% Host CPU; (5) closing GUI killed physics; (6) unsynchronized 1 Hz ROS/Backend cgroup sampling created 0%/100% Project CPU spikes; and (7) registering RMF robots before `/clock` synced caused `-1.8e9 s` delay & >20 GB RAM growth.
- **Decision:**
  1. Attach native `{ passive: false }` cursor-anchored wheel zoom on LiveMap `<canvas>` (`overscroll-contain`).
  2. Match legacy `thuytran05/ws` Linorobot2 launch architecture by always running `gz sim -r -s --headless-rendering` independently under `GZ_PARTITION=warehouse_amr_77` with `SceneBroadcaster` at `30 Hz`, and attaching/detaching familiar Gazebo Harmonic GUI (`gz sim -g --gui-config config/gazebo/gui_{balanced,high}.config`) via `make gazebo-gui` / `make gazebo-gui-stop`.
  3. Replace SDF `<actor>` with a generated physical `<model>` (`<collision>` + `<visual>` + `VelocityControl` + `OdometryPublisher`) driven by `pedestrian_controller_node.py` (`enable_dynamic_pedestrian:=true|false`, robot yielding `<1.25 m`, swept-volume validated).
  4. Tighten station-junction `arrive_tol=0.22 m`, set `default_max_merge_lane_distance=0.55 m` (keeping `merge_wp=0.001 m`), apply static `0.35 m/s` docking `speed_limit` on terminal spurs (avoiding upstream `rmf_traffic 2.7.3` `close_lanes()` memory leak), wait for `/clock` sync + `5 mm` init offset before `add_robot()`, and compute backend/ROS cgroup CPU deltas strictly from each source's own monotonic clock.
- **Consequences:** `36/36` unit tests PASS; Headless->GUI->Headless benchmark PASS (`Host CPU 57.7%` avg / `59.2%` peak with GUI ON at `RTF=1.001`, server PIDs unchanged on GUI close, flat `3.01–3.43 GB` RAM); browser wheel zoom (`0 px` scroll) & CPU trend (`0` false drops/spikes) PASS; `10/10` E2E tasks completed with `0` collisions, `0` invariant violations, `3.3 GB` peak RAM, and `0` true non-target station detours.

## ADR-014: Phase 7.7 Atomic Route Integrity, Deadlock-Free Native RMF Mutexes & Sensor-Driven Global Rerouting
- **Status:** Accepted
- **Context:** Post-Phase 7.6 live runs revealed residual architectural gaps: (1) RMF Planned Route could loop or show stale segments when leg switches didn't clear previous itineraries, passed prefixes weren't trimmed, and confirmed itinerary vs graph preview were drawn identically; (2) two robots could still contend for stations/bidirectional aisles because `INBOUND`/`SORTING` lacked OBB exit hysteresis and only the single narrow aisle had RMF mutexes; (3) blocked aisles lacked coordinated global Open-RMF rerouting distinct from Nav2 local obstacle avoidance; and (4) borderline-battery robots (`26%`) could win infeasible cross-warehouse bids from `rmf_task_dispatcher`.
- **Decision:**
  1. **Atomic Mission-Leg Routes:** Introduce `_set_mission_leg()` (atomically resetting itinerary/Nav2 state on every leg transition), subscribe to all 5 `/rmf_traffic/itinerary_*` topics with monotonic `(plan, version)` gating, and build loop-free, prefix-trimmed `MissionRouteResult` separating `rmf_confirmed_xy` (crisp dash) from `graph_preview_xy` (light dot).
  2. **Proactive Deadlock-Free Open-RMF Coordination:** Assign native `mutex` groups to all 22 terminal bays (`station_*`) and all 9 bidirectional single-centerline aisle segments (`large_narrow_*`, `large_wide1_*`, `large_wide2_*`) bordered strictly by un-mutexed `is_holding_point` intersections, sync `/mutex_group_states`, raise `vicinity=0.62 m` & `max_delay=8.0 s`, and extend 2D OBB `StationResourceManager` to `INBOUND`/`SORTING` stations.
  3. **Sensor-Driven Global Blocked-Aisle Rerouting & Intelligent Allocation:** Distinguish Nav2 local avoidance from full corridor blockage (`front_blocked_s >= 5.0 s` non-AMR or Nav2 costmap detour `> max(2.2 * direct, direct + 6.0 m)`), coordinate globally via Open-RMF `limit_lane_speeds(0.02 m/s)` (zero `close_lanes` RAM leak) + surgical `_trigger_replan_affected()`, protect faulted-robot corridors, and add graph-cost/deadhead/battery-margin `select_dispatch_batch()` alongside an identical-safety `agv_baseline` benchmark mode.
- **Consequences:** `38/38` unit tests PASS; `6/6` live Gazebo AMR proof scenarios PASS (`phase77_scenarios.json`); AMR vs AGV benchmark proved `-16.0%` deadhead & `-13.7%` total distance (with honest reporting of transient pedestrian blockage trade-off); final 10-task E2E UAT **`PASS`** (`phase77_10task_uat.json`: `10/10` in `702.3 s`, `RTF=1.000`, `min_obb_clearance=0.235 m`, `1,149/1,149` route checks `0` errors, `18` native RMF mutexes, `Proj CPU 38.8%`, `RAM 2.83 GB`).
