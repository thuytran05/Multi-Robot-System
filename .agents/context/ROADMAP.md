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

## Phase 7.2 — Real UAT, Bug Fixing, 60 FPS Visualization & NVIDIA GPU Acceleration (`PASS` — 2026-12-26)
- [x] **P0 Continuous Multi-Task Execution:** Fixed invalid RMF `go_to_place` vacate request -> valid `compose`, fixed station-lock deadlock on idle robots, enabled native Open-RMF `Commission` charging exclusion, cancel ACK tracking, and clean post-vacate `IDLE` transition (`36/36` completed tasks in 30-min GPU soak, `0` sorting-bay stalls, `0` center/OBB collisions, `RTF = 1.000`).
- [x] **P1 Gazebo GUI Black Screen & NVIDIA GPU Offloading:** Added portable `docker/10_nvidia.json`, `docker/compose.gpu.yaml` (EGL headless), fixed `docker/compose.gui.yaml` (X11 + `$XAUTHORITY` + `/dev/dri` + NVIDIA GLX/PRIME), added SDF `<scene>` + `<gui>` camera, verified visually (`benchmarks/results/gazebo_gui_5robots_live.png`), and benchmarked CPU vs GPU across 1/5/10/20 Gazebo robots (unlocked 10-robot Gazebo at `RTF = 0.848`, `35.6s` boot, `0` collisions).
- [x] **P1/P2 60 FPS Dashboard, 3-Layer Paths & 20-Robot Identity Palette:** Upgraded `/ws` to 10 Hz, decoupled `useFleetStream` ref store, Dual-Layer 60 FPS `LiveMapCanvas` with bounded `±π` interpolation, separated RMF Planned / Nav2 Path / Actual Trail, 20-robot fixed color palette + state indicators, highlight/dim, hover tooltip, zoom/pan/fit (`60 FPS`, `0` console errors).
- [x] **Code Hardening & Documentation:** Nav2 async goal race guard, 360° LiDAR safety guard, 2D OBB SAT collision check, `14/14` pytest PASS, and full Phase 7.2 + GPU documentation (`PHASE_7_2_REPORT.md`, `USER_ACCEPTANCE_TEST.md`, `GAZEBO_GUI_TROUBLESHOOTING.md`, `DASHBOARD_RENDERING_ARCHITECTURE.md`, `GPU_ACCELERATION.md`).
