# ROADMAP.md — warehouse_amr_system

## Phase 0 — Project Foundation
- **Goal:** Read-only host & legacy audit, Antigravity Rules/Skills/Workflows/Context, architecture design, isolated Docker + DevContainer, verified ROS 2 Jazzy + Gazebo Harmonic + Nav2 + Open-RMF image.
- **Acceptance Criteria:**
  - `docker compose build` succeeds cleanly under project `warehouse_amr_system`.
  - Co-existing host containers (`airport_guide_*`) untouched.
  - Inside container: `ros2`, `gz sim --version`, `nav2`, `robot_localization`, and `python3 -c "import rmf_adapter"` all verified PASS.
  - Git milestone commit created.

## Phase 1 — Single Robot Simulation
- **Goal:** Configurable Differential Drive URDF/Xacro (`wheel_diameter=0.087 m`), Gazebo Harmonic world, 2D LiDAR + IMU + noise, EKF + AMCL + Nav2, single TF owner, safety watchdog.
- **Acceptance Criteria:**
  - Single robot (`robot_01`) spawns cleanly in Gazebo Harmonic headless mode.
  - `validate_tf.py` confirms single publisher per transform and valid `map -> robot_01/odom -> robot_01/base_footprint -> robot_01/laser_link`.
  - Robot localizes via AMCL (no ground-truth input) and navigates autonomously to target goal via Nav2 (Scenario 1 PASS).

## Phase 2 — Multi-Robot Simulation
- **Goal:** Configurable N-robot bringup (`dev_1`, `standard_5`, `scale_10`, `stress_20`), strict `/robot_XX` namespace & TF isolation, shared pre-built map.
- **Acceptance Criteria:**
  - 5 robots spawn simultaneously with zero topic/TF/action collisions (Scenario 2 PASS).
  - All 5 robots execute independent Nav2 goals concurrently (Scenario 3 PASS).
  - Switching robot count works purely via configuration (Scenario 14 PASS).

## Phase 3 — Open-RMF Fleet Management
- **Goal:** Native Open-RMF (`rmf_traffic_schedule`, `rmf_task_dispatcher`, `rmf_building_map_server`, `amr_fleet_adapter` using `rmf_adapter.easy_full_control`) integrated with Nav2 + `amr_robot_agent`.
- **Acceptance Criteria:**
  - Open-RMF schedule & dispatcher start cleanly and register all N configured robots.
  - Fleet adapter reports live robot pose, battery, route progress, ETA, and task states to RMF.
  - RMF dispatches navigation/patrol/delivery tasks and robots execute along coordinated nav graph lanes.

## Phase 4 — Task and Traffic Coordination
- **Goal:** Navigation graph (one-way/two-way lanes, intersections, narrow aisles, waiting points), space-time traffic negotiation, deadlock/conflict handling, deterministic WMS task generator (`amr_task_manager`).
- **Acceptance Criteria:**
  - Intersection conflict test (Scenario 4) and opposing narrow-aisle conflict test (Scenario 5) complete without collision or deadlock.
  - Static obstacle (Scenario 6) and dynamic obstacle (Scenario 7) handled safely.
  - Seeded automatic task generation & priority/battery/ETA-aware allocation verified (Scenario 8 PASS).

## Phase 5 — Warehouse Operations
- **Goal:** Complete `20 m x 15 m` Automated Sorting Warehouse (inbound, sorting, waiting, charging, racks, narrow/wide aisles, obstacles), full pickup -> transport -> drop-off -> confirm lifecycle, battery drain & automatic charging, Stop Robot & Stop Fleet safety.
- **Acceptance Criteria:**
  - Low-battery robot automatically routes to free charging bay without double-occupancy (Scenario 9 PASS).
  - Robot finishes charging and returns to available fleet (Scenario 10 PASS).
  - Stop Fleet halts all robots safely and holds occupied zones (Scenario 12 PASS).

## Phase 6 — Commercial-Style Dashboard & Backend
- **Goal:** FastAPI REST + WebSocket backend + React/TypeScript commercial AMR dashboard (9 pages: Overview, Live Map, Robot Management, Task Management, Traffic Management, Charging Management, Analytics, Event Logs, Settings).
- **Acceptance Criteria:**
  - Backend API & WebSocket unit/integration tests PASS.
  - Frontend TypeScript check & production Vite build PASS.
  - Dashboard creates real tasks, toggles auto-task generation, executes Stop Robot / Stop Fleet, and renders live robot poses, routes, stations, chargers, traffic state, and logs from the running system (Scenario 11 PASS).

## Phase 7 — Testing, Optimization, Documentation & Release
- **Goal:** Full automated regression suite, 15 mandatory test scenarios, reproducible benchmarks (1/5/10/20 profiles separating Gazebo physics vs lightweight sim), Sim2Real templates & `HARDWARE_MIGRATION.md`, complete 30-section Vietnamese `docs/INSTALLATION.md` + all handover docs, clean-start verification.
- **Acceptance Criteria:**
  - All 15 mandatory scenarios verified with real logs/metrics (`TEST_REPORT.md`).
  - Benchmark artifacts saved with seed, config, versions, commit SHA.
  - All required documentation verified against actual scripts/Makefile targets.
  - Clean Git history pushed to `thuytran05/Multi-Robot-System`.

## Phase 7.1 — Independent System Audit & Hardening (`PASS`)
- **Goal:** Independent forensic audit of Open-RMF integration, kinematics/localization/Nav2/safety, task lifecycle & payload integrity, fair benchmark methodology, scalable large warehouse (`36m × 24m`), 30-minute continuous Gazebo soak test, live 9-page browser dashboard audit, and clean-checkout installation verification.
- **Outcomes Verified:**
  - Replaced baseline "theater" Open-RMF check with full native `rmf_adapter.Adapter` + `EasyFullControl` + `rmf_traffic_schedule` + `rmf_traffic_blockade` + `mutex_group_supervisor` + `rmf_task_dispatcher` integration.
  - Hardened safety & task integrity (default-on heartbeat disconnect watchdog, LiDAR slowdown/stop + stale scan guard, ROS sim-clock alignment, payload cancel/charge guards, `resume_fleet` grace window, dead-end dock physical occupancy guard + auto-vacate, progress/starvation/livelock monitors, strict duplicate-publisher TF validation, `scripts/stop_sim.py`).
  - Engineered synchronized `warehouse_large` (`36m × 24m`) layout (`scale_10_large`, `stress_20_large`) -> `0` GT collisions for 10 & 20 robots without core code changes.
  - Executed 8 standardized fair benchmarks (`seed=42`, `warmup=12s`, `10 tasks @ 6s`, `180s`, GT collision + AMCL RMSE auditing), 30-min Gazebo soak test + post-fix 6-min regression, 9-page live browser audit, and isolated clean-checkout verification.
  - Published `docs/SYSTEM_AUDIT.md`, `OPEN_RMF_INTEGRATION_AUDIT.md`, `BENCHMARK_METHODOLOGY.md`, `SCALABILITY_REPORT.md`, `LONG_DURATION_TEST_REPORT.md`, `KNOWN_LIMITATIONS.md`.

## Phase 8 — Sim2Real Integration (`DEFERRED`)
- Hardware templates, micro-ROS ESP32-S3, YDLIDAR, MPU6050, encoder calibration, and `docs/HARDWARE_MIGRATION.md` prepared; real hardware bringup deferred until physical robot is available.

## Phase 9 — Real Robot Fleet (`DEFERRED`)
- 3-robot physical fleet rollout roadmap documented in `docs/HARDWARE_MIGRATION.md` and `docs/HANDOVER.md`.


---

## Phase 7.2 — Real UAT, Bug Fixing, 60 FPS Visualization & NVIDIA GPU Acceleration (`PARTIAL -> Resolved in 7.3` — 2026-12-26)
- [x] **P0 Continuous Multi-Task Execution:** Fixed invalid RMF `go_to_place` vacate request -> valid `compose`, fixed station-lock deadlock on idle robots, enabled native Open-RMF `Commission` charging exclusion, cancel ACK tracking, and clean post-vacate `IDLE` transition. (Phase 7.3 audit reconciled raw JSONs `p0_continuous_uat.json` 15/20 `FAIL` and `phase72_soak_30min.json` 36/49 `PARTIAL`.)
- [x] **P1 Gazebo GUI Black Screen & NVIDIA GPU Offloading:** Added portable `docker/10_nvidia.json`, `docker/compose.gpu.yaml` (EGL headless), fixed `docker/compose.gui.yaml` (X11 + `$XAUTHORITY` + `/dev/dri` + NVIDIA GLX/PRIME), added SDF `<scene>` + `<gui>` camera, verified visually (`benchmarks/results/gazebo_gui_5robots_live.png`), and benchmarked CPU vs GPU.
- [x] **P1/P2 60 FPS Dashboard & 20-Robot Identity Palette:** Upgraded `/ws` to 10 Hz, decoupled `useFleetStream` ref store, Dual-Layer 60 FPS `LiveMapCanvas` with bounded `±π` interpolation, fixed identity color palette + state indicators, highlight/dim, hover tooltip, zoom/pan/fit.
- [x] **Code Hardening & Documentation:** Nav2 async goal race guard, 360° LiDAR safety guard, 2D OBB SAT collision check, and Phase 7.2 + GPU documentation.

---

## Phase 7.3 — Final Validation, Task Reliability, CPU Profiling & Clean 2-Layer LiveMap (`PASS` — 2026-12-26)
- [x] **P0 Honest Phase 7.2 Audit:** Reconciled raw JSON evidence (`p0_continuous_uat.json`, `phase72_soak_30min.json`) with docs without mutating historical JSONs; separated completion rate from finished success rate.
- [x] **P0 Operational Scope & Default Map (`warehouse_large` 36m × 24m):** Standardized official operations on 5 full-physics Gazebo robots (`standard_5`) + 1 debug robot (`dev_1`) on `warehouse_large`, removing deprecated 10/20 profiles/targets while keeping YAML-driven extensibility and historical benchmark data intact.
- [x] **P0 Fixed-Set 20-Task Continuous Lifecycle + Full Charging Recovery UAT:** Passed **`20/20`** unique task IDs (`phase73_20task_uat.json`), `pending=0`, `active=0`, `robot_05` full charge (`>=94%`) + post-charge task completion (`TASK-0007`), `0` sorting-bay stalls, `0` `UNKNOWN` IDLE, `0` center/OBB collisions, `0` deadlocks/livelocks, `RTF=0.999`, `305` RMF itineraries, `81/82` negotiations.
- [x] **P0 Clean 2-Layer LiveMap & Continuous Polyline Segment Projection:** Removed floor debug lines/waypoints & Actual Trail; kept 2 independent layers (RMF Planned dashed default ON / Nav2 Path solid default OFF); replaced nearest-vertex trimming with `pathProjection.ts` (`8/8` unit tests PASS) synchronized per `requestAnimationFrame` (`60 FPS · 9.9 Hz` browser proof `dashboard_warehouse_large_60fps.png`).
- [x] **P1 Real `idle_reason` Diagnostics, RMF Edge-Case Guards & Per-Node CPU Profiling:** Surfaced verified `idle_reason` + `idle_reason_detail` end-to-end; profiled 17 ROS/Backend components (`36.2%` host CPU at `RTF=1.000`, `-17.4%` vs CPU fallback); published `docs/QUICK_START.md` & `docs/PHASE_7_3_REPORT.md`.

---

## Phase 7.4 — Unified Charging & Parking Resource Management (`PASS` — 2026-12-26)
- [x] **P0 Unified `StationResourceManager`:** Separated logical reservation, 2D OBB SAT physical occupancy (`0.15 m` enter / `0.25 m` exit hysteresis), and 6-state machine (`AVAILABLE / RESERVED / OCCUPIED / CHARGING / VACATING / BLOCKED`) across all 8 chargers and 12 waiting bays; atomic directed-graph route-cost allocation; priority anti-starvation charging queue; zero fallback to occupied waiting bays.
- [x] **P0 Post-Charge Auto-Vacate & Hardened `send_to_charger`:** Charger transitions to `VACATING` on full charge and releases ONLY after robot footprint clears `>= 0.25 m`; idempotent `send_to_charger`, availability check before preemption, cancel-ACK wait, `mission_id` stale-callback token guard, bounded 2-charger nav-failure fallback; fixed `rmf_fleet_adapter_python` pybind11 SIGSEGV `-11` on `stop_robot`.
- [x] **P1 Dashboard & Verification:** Live 6-state charger pads & hover tooltips on clean 2-layer LiveMap + upgraded Charging Management (queue + 12 waiting bays); `28/28` automated tests, 7/7 focused live Gazebo tests, and final 10-task E2E UAT **`PASS`** (`phase74_charging_uat.json`: `10/10`, `RTF=1.000`, `0` violations, `0` collisions/deadlocks/unknown IDLE, `min_obb_clearance=0.094m`).

---

## Phase 7.5 — UI Refinement, Full Mission-Leg Route & Runtime Performance Optimization (`PASS` — 2026-12-26)
- [x] **P0 Full Mission-Leg RMF Planned Route:** Built `route_planner.py` (`build_mission_leg_route()`) transparently distinguishing `rmf_itinerary`, `rmf_itinerary_plus_graph`, and `graph_preview` per active leg (`INBOUND_*`, `SORTING_*`, `CHARGER_*`, `WAIT_*`), placing target markers strictly at `mission_destination_xy`, and keeping `nav2_path` independent (`1,477/1,477` live checks `0` tail mismatches).
- [x] **P1 Industrial Light Theme & Standardized Station Colors:** Redesigned all 9 pages + Canvas 2D with unified Light Theme design tokens (`#F1F5F9`/`#FFFFFF`/`#0F172A`/`#CBD5E1`) and fixed `CHARGER` amber/orange (`#D97706` + `⚡`) identity across all 6 states distinct from `SORTING` green (`#16A34A`), `INBOUND` blue (`#2563EB`), and `WAIT` slate (`#64748B`).
- [x] **P1 Decoupled 1 Hz System Resource Monitor & Trend Chart:** Created `backend/app/resource_monitor.py` (1 Hz thread, cgroup v2 Project CPU/RAM vs Host CPU/RAM, GPU/VRAM, Gazebo RTF, 1800-sample 30-min ring buffer), `GET /api/resources?window_min=5|15|30`, and `SystemResourcesPanel.tsx` (10s rolling avg + raw peaks + fixed `0–100%` SVG chart).
- [x] **P0 Controlled CPU Investigation & Verification:** Proved zero Phase 7.4 CPU regression (`41.5% -> 41.6%` Project CPU), documented Python 250 Hz `/clock` floor (`docs/RUNTIME_PERFORMANCE_PROFILING.md`), reduced snapshot size `-20.7%` to `-28.2%`, `backend_uvicorn` CPU `-31.6%`, and Host CPU peak `-10.1 pp` at `RTF=1.000`; passed `34/34` unit tests, final 10-task E2E UAT (`phase75_10task_uat.json`: `10/10`, `min_obb_clearance=0.173m`, `0` violations), and live Light Theme browser audit (`dashboard_phase75_light_theme.png`, `0` console/HTTP errors).

---

## Phase 7.6 — Gazebo Server/GUI Split, Navigation Audit & Interaction Fixes (`PASS` — 2026-12-26)
- [x] **P0 LiveMap Wheel Zoom Without Page Scroll:** Replaced passive React `onWheel` with native `{ passive: false }` cursor-anchored wheel zoom + `overscroll-contain` (`0 px` page scroll delta verified on browser; outside canvas scrolls normally).
- [x] **P0 Non-Target Station Detour Audit & Hardening:** Forensically identified premature `0.35 m` spur-exit `exec_done.finished()` exceeding RMF's `0.30 m` lane-merge threshold (`phase74_launch.log:6785-6800`); tightened junction `arrive_tol=0.22 m`, relaxed `default_max_merge_lane_distance=0.55 m`, added `0.35 m/s` docking `speed_limit` on terminal spurs, added `[NAV_AUDIT]`/`[NAV_DETOUR]`/`[RMF_REPLAN]` logs (`0` true detours across 10 E2E tasks).
- [x] **P1 Physical Dynamic Pedestrian (`pedestrian_large_01`):** Fixed Gazebo `<actor>` pose-doubling wall overlap by generating a physical collision+visual `<model>` (`VelocityControl` + `OdometryPublisher`) + `pedestrian_controller_node.py` (yields `<1.25 m` to AMRs, `enable_dynamic_pedestrian:=true|false`, swept-volume validator -> `1.05 m` rack clearance verified live).
- [x] **P0/P1 Familiar Linorobot2 Gazebo Server/GUI Split & CPU Relief:** Split `gz sim -r -s --headless-rendering` from `gz sim -g --gui-config` (`gui_balanced.config` / `gui_high.config` restoring Entity Tree, Component Inspector, Transform Control, World Control), added `make gazebo-gui` / `make gazebo-gui-stop` + `GZ_PARTITION=warehouse_amr_77` + `30 Hz` SceneBroadcaster (`Host CPU 57.7%` avg / `59.2%` peak with GUI ON at `RTF=1.001`, server PIDs survived unchanged on GUI close).
- [x] **P0 Project CPU Trend Accuracy & RMF `/clock` Hardening:** Fixed 0%/100% beat spikes with per-source monotonic timestamps + `SIM STOPPED` badge (`0` false drops/spikes across 297 steady samples); eliminated RMF `ResponsiveWait` recursion (`5 mm` init offset) and `-57 yr` `/clock` RAM leak (`project_ram_peak_gb=3.3 GB` flat over 15.5 min); passed `36/36` unit tests and `10/10` E2E tasks (`phase76_10task_uat.json`).

---

## Phase 7.7 — AMR Autonomy, Traffic Coordination & Route Integrity (`PASS` — 2026-12-26)
- [x] **P0 Atomic RMF Planned Route Integrity:** Replaced naive itinerary stitching with `build_mission_leg_route_bundle()` + `_set_mission_leg()` + all 5 `/rmf_traffic/itinerary_*` subscriptions; rejects stale/wrong-terminal itineraries, trims already-passed trajectory, removes hairpin loops, and visually separates **RMF Confirmed** (crisp dash) from **Graph Preview** (light dot) while keeping only 2 toggles (`1,149/1,149` checks `0` errors).
- [x] **P0 Proactive Traffic Coordination:** Added native Open-RMF `mutex` groups across all 22 terminal bays & 9 bidirectional aisle segments (strictly separated by un-mutexed holding intersections -> deadlock-free), subscribed `/mutex_group_states`, raised `vicinity=0.62 m` & `max_delay=8.0 s`, and extended OBB `StationResourceManager` to `INBOUND`/`SORTING` bays (`min_obb_clearance` doubled from `0.104 m` to **`0.235 m`**).
- [x] **P1 True AMR Autonomy, 6 Proof Scenarios & Fair AGV Benchmark:** Added sensor-driven LiDAR+Nav2 blocked-aisle global rerouting (`limit_lane_speeds` + `_trigger_replan_affected`), faulted-robot corridor protection, multi-factor deadhead/battery-margin task allocation (`select_dispatch_batch`), and Dashboard AMR operational KPIs; passed `38/38` unit tests, `6/6` live Gazebo scenarios (`phase77_scenarios.json`), honest AMR vs AGV benchmark (`phase77_amr_vs_agv_bench.json`: `-16.0%` deadhead, `-13.7%` total dist), live browser audit (`0` errors), and final 10-task E2E UAT (`phase77_10task_uat.json`: **`10/10 PASS`**, `RTF=1.000`, `Proj CPU 38.8%`, `RAM 2.83 GB`).

### Phase 7.8 — Hybrid Corridor-Based Autonomous Multi-Robot Navigation (`PASS` Scenarios/Bench, `PARTIAL` UAT -> Resolved 7.8.1)
- [x] **Geometric Corridor Network, Dual-Lane Wide Passing & DWB Controller:** Classified `warehouse_large` corridors geometrically (`W_two_way_min=2.00 m`), enabled dual offset keep-right lanes without mutex on `2.6 m` wide corridors, unified `large_narrow_aisle` mutex + 3-tier recovery, benchmarked RPP/DWB/MPPI (`dwb` selected default), fixed URDF 360° LiDAR peer visibility, and achieved `-28.1%` makespan / `-82.0%` Nav2 goals / `-78.1%` stops vs Phase 7.7 (`phase78_vs_77_bench.json`).

### Phase 7.8.1 — Autonomous Graph-Based Navigation, Precision Docking & Manual Testing (`PASS`)
- [x] **P0 Per-Robot C++ Autonomous Graph Global Planner:** Implemented `amr_navigation::CorridorGraphPlanner` (`nav2_core::GlobalPlanner`) inside every `/<ns>/planner_server` reading unified `warehouse_large_layout.yaml` + `/fleet/corridor_constraints`, eliminating server-pushed guide poses and Navfn diagonal shortcuts (`596` Nav2 path samples audited, `0` rack violations).
- [x] **P0 Unified 34-Station Precision Docking & Sim2Real Interface:** Added `approach_pose`, `docking_pose`, `entry_mode: reverse_in`, tolerances & speeds across all 34 stations; implemented `PrecisionDockingController` (`PRE_DOCKING -> ALIGNING -> DOCKING -> DOCKED -> UNDOCKING`, lateral re-approach pullout, rear-LiDAR obstruction retry -> `DOCKING_FAILED`, strict verification gate, `DockingSensorInterface` for Phases 8–9).
- [x] **P0 Traffic Safety & Sensor-Verified Reopening:** Replaced blind TTL auto-clear with narrow-beam `±4°` median LiDAR verification (`S5 PASS`), replaced `coop_yield` goal cancels with deterministic Asymmetric Cooperative Speed Governor (`set_coop_speed_scale`), hardened AMCL (`alpha1..5=0.05`, `z_hit=0.65`, `z_rand=0.30`), and enabled DWB `min_vel_x=-0.15`.
- [x] **P1 Dashboard Refinement & Manual Testing Toolkit:** Added collapsible `TestingToolsPanel` (`+1/+3/+5/+10`, seed, Export JSON, confirmed Reset Session), station orientation debug arrows, Inspector `CorridorGraphPlanner` + `Docking State (Δp, Δψ)`, short `Makefile` + `scripts/manual_test.py` toolkit (`make run/gui/gui-stop/status/reset-sim/stop/test-3/5/10/test-summary`), `docs/PHASE_7_8_1_REPORT.md`, and Vietnamese `docs/MANUAL_TEST_GUIDE.md`.
- [x] **Full Verification (`PASS`):** `46/46` unit tests PASS, `8/8` live Gazebo S1–S7 + D3/D8 PASS (`phase781_scenarios_s1_s7.json`), final S8 10-task E2E UAT **`PASS`** (`phase781_10task_uat.json`: `10/10`, `28/28` dockings `100%` verified `max_yaw=0.97°`, `0` collisions, **`min_obb_clearance=+0.091 m`**, `RTF=0.998`), and live browser visual audit **`PASS`** (`0` console errors).

### Phase 7.8.2 — Navigation Efficiency, Straight Reverse Docking & Active Obstacle Avoidance (`PASS`)
- [x] **P0 Straight Reverse Docking:** Replaced `±38°` diagonal backing in `docking_controller.py` with open-apron centering (`|cross|<=0.065 m`), pure axis alignment (`<=3.0°`), straight-axis reverse with `±4.5°` Stanley micro-trim, mid-reverse abort & pullout re-approach, and full reverse-trajectory audit metrics (Test A: **`max_rev_cross=0.021 m`**, **`max_rev_yaw=1.32°`**).
- [x] **P0 Direct Task Continuation:** Eliminated `SORTING -> WAIT -> INBOUND` detours when pending tasks exist (`7.0 s` grace, immediate `_dispatch_pending_tasks_to_rmf()`, self-bay assignment, immediate vacate preemption -> Test B: **`went_to_wait_between=False`**).
- [x] **P0 Bidirectional Dual-Lane Perimeters & P1 Streamlined 22 Stations (3C/5W):** Converted all 4 perimeter highways into dual-lane keep-right bidirectional corridors (`large_narrow_aisle` mutex preserved) and streamlined `warehouse_large` to **`22` stations (`6` Inbound, `8` Sorting, `3` Chargers, `5` Waiting Bays)** (`462/462` pairs reachable, `-17.8%` distance/task).
- [x] **P0 One Coherent Global Plan & Dashboard Defaults:** Added stable per-leg strategic corridor hints (`0.82x` preference), route versioning + `3.0 s` cooldown + `2.5 s / 12%` hysteresis in `CorridorGraphPlanner` (`plan_versions` dropped **`-94%`**, `134 -> 8`), and updated `LiveMapCanvas.tsx` defaults to **`Nav2 Path` ON**, **`RMF Planned` OFF** (toggleable for debug, no `Actual Trail`).
- [x] **P0 Active Local Obstacle Avoidance (`MPPI` Default):** Switched default Nav2 controller to `nav2_mppi_controller::MPPIController` (dynamic `model_dt=1/controller_hz`, `batch_size=600`, `5×5 m @ 5 Hz` local costmap), added wide-corridor `±0.75 m` parallel bypass check, kept `coop_speed_scale >= 0.55` in wide corridors, and never zeroed `angular.z` (`1.123 m` live swerve around crate, `0` collisions).
- [x] **Incremental Verification & Handover (`PASS`):** `48/48` unit tests PASS, E2E 5-robot/5-task UAT **`PASS`** (`phase782_validation.json`: `5/5` in `209.2 s`, `86.0 tasks/hr`, `10/10` work dockings verified, `0` collisions, `min_obb_clearance=+0.200 m`, `Proj CPU 42.1%`, `RTF=0.996`), live browser audit **`PASS`** (`docs/assets/dashboard_phase782_mppi_3c5w.png`), and `docs/PHASE_7_8_2_REPORT.md` published.

### Phase 7.9 — Simplified Nav2-Native Multi-Robot System (`PASS`)
- [x] **P0 Remove Open-RMF & CorridorGraphPlanner from Default Runtime:** Created checkpoint `phase-7.8.2-baseline` & branch `phase-7.8.2-rmf-archive` (`0295211`); switched defaults to `ENABLE_RMF=false`, `PLANNER_TYPE=navfn`, `CONTROLLER_TYPE=mppi`, `NAVIGATION_MODE=nav2_native` (`0` RMF nodes/topics active by default; legacy mode preserved via `ENABLE_RMF=true`).
- [x] **P0 RMF-Free Fleet Management & Native Nav2 Execution:** Implemented `_tick_nav2_native()` in `fleet_adapter_node.py` reusing `TaskEngine`, `StationResourceManager` (OBB 2D 6-state chargers/waiting/work bays), and `RobotAgentNode` (`Straight Reverse Docking`, `Direct Task Continuation`, minimal head-on stall yield recovery).
- [x] **P1 Balanced 3C/5W Rows & Synchronized Assets:** Rearranged 3 Chargers (`y=22.8, x=[8, 18, 28]`, `10 m` spacing) and 5 Waiting Bays (`y=1.2, x=[6, 12, 18, 24, 30]`, `6 m` spacing, robot spawns centered) and regenerated all warehouse assets cleanly.
- [x] **P1 Simplified Nav2-Native Dashboard & Mandatory Auto-Stop:** Removed RMF toggles/legends/KPIs in default mode, kept ONE real Nav2 **Global Path** (ON) + Target + optional MPPI **Local Trajectory** (`odom->map` aligned, OFF default), and enforced `try/finally` + signal-driven `make stop-sim` auto-cleanup across automated test scripts (`post_cleanup_sim_processes=0`).
- [x] **Verification & Handover (`PASS`):** `49/49` unit tests PASS, `5/5` live Gazebo Tests A–E **`PASS`** (`phase79_validation.json`: E2E **`5/5` in `174.7 s` = `103.0 tasks/hr`**, `10/10` work dockings verified, `0` collisions/deadlocks, `min_obb_clearance=+1.307 m`, `Proj CPU 38.3%`, `RAM 2.63 GiB`, `RTF=0.999`), live browser audit **`PASS`** (`docs/assets/dashboard_phase79_nav2_native.png`).

### Phase 7.9.1 — Project Cleanup, Single `README.md` & Deployment Readiness (`PASS`)
- [x] **Repository Cleanup:** Removed 32 obsolete/overlapping Markdown docs, 23 superseded Phase 7.0–7.8.2 scripts, and 7 old PNG screenshots while preserving all raw benchmark JSONs, `docs/assets/{dashboard_phase79_nav2_native,gazebo_gui_3d}.png`, and the `phase-7.8.2-rmf-archive` branch.
- [x] **Single Authoritative `README.md`:** Consolidated architecture (Mermaid), confirmed vs assumed specs, host vs Docker requirements, 17-step blank-machine installation (GPU + CPU-only), daily commands, GitHub updates, Dashboard guide, testing/evaluation, 14-item Troubleshooting table, customization map, and real-hardware roadmap into root `README.md`.
- [x] **Clean-Checkout Deployment Verification & Context Sync:** Synced `AGENTS.md`, `.agents/rules/15-documentation.md`, `.agents/context/*`, `Makefile`, and `.env.example`; verified clean-checkout isolation, `49/49` unit tests PASS, and `0` lingering sim processes.
