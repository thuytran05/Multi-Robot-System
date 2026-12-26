# TEST_STATUS.md — warehouse_amr_system

*Last Updated: 2026-12-25 — Phase 7.1 Independent System Audit & Hardening (commit `ed1b444` + post-soak fixes).*

## Automated Suites
| Suite | Command | Result | Evidence |
| --- | --- | --- | --- |
| Unit, Consistency & Backend API/WS | `make test` (`pytest -v tests/`) | `PASS` | `11 passed in 0.64s` (incl. `warehouse_large`, payload integrity, progress/livelock/starvation) |
| ROS 2 Workspace Build | `make build-ros` | `PASS` | `10 packages finished [1.92–2.09s]` |
| Frontend TypeScript + Vite Build | `docker compose build amr_frontend` | `PASS` | `tsc --noEmit && vite build` clean |
| Strict Single-Owner TF Validation | `scripts/validate_tf.py` | `PASS` | `dev_1` (3), `standard_5` (15), `scale_10_large` Gazebo (30), `stress_20_large` Light (21) — duplicate publishers strictly rejected |

## Phase 7.1 Audit & Hardening Verifications
| Check | Scope | Result | Measured Evidence |
| --- | --- | --- | --- |
| Open-RMF Native Integration | `dev_1`, `standard_5`, `scale_10_large`, `stress_20_large` | `PASS` | Real `/rmf_traffic/participants` (1/5/10/20), live `/rmf_traffic/itinerary_set`, real `rmf_task_dispatcher` bidding, `mutex_group_supervisor`, and concluded RMF traffic negotiations |
| Fair Benchmarks (`seed=42`, `12s` warmup, `10` tasks @ `6s`, `180s`) | 4 Gazebo (`standard_5` x2 trials) + 4 Lightweight | `PASS` | `standard_5` T1/T2: `1.33` vs `1.33 tasks/min`, `0` GT collisions, AMCL RMSE `0.101–0.105m`, `RTF=1.000`; `scale_10_large` Gazebo: `0` GT collisions, `min 1.466m`, `RTF=0.853`; `stress_20_large` Light: `0` GT collisions, `min 1.498m`, `1.33 tasks/min` |
| 30-Min Gazebo Soak + Post-Fix Regression | `standard_5` Gazebo (`1800s` + `360s` reg) | `PARTIAL -> PASS (reg)` | 30m soak: `RTF=0.997`, `100%` avail, AMCL RMSE `0.0604m`, `18` done, `robot_03` charged; minute-23 dock standoff fixed -> 6m reg: `0` GT collisions, `0` near-miss (`0.941m`), `RTF=1.000`, RSS `+2.2 MiB` |
| 9-Page Browser Dashboard E2E | `http://127.0.0.1:15173` on live `standard_5` Gazebo | `PASS` | 9/9 pages PASS, `0` JS console errors, `UI-AUDIT-01` completed end-to-end in `84.0s`, Stop/Resume Fleet + WS reconnect PASS |
| Clean-Checkout Installation Audit | `/tmp/warehouse_amr_clean_audit` (`ROS_DOMAIN_ID=88`, `18180/15273`) | `PASS` | `check-env`, `up`, `build-ros`, `11/11` pytest, `dev_1` TF PASS, `clean-project`; `airport_guide_*` & `warehouse_amr_*` untouched |


## Phase 7.2 — Real UAT, Continuous Execution, 60 FPS Visualization & NVIDIA GPU Acceleration (2026-12-26)
| Check | Scope | Result | Measured Evidence |
| --- | --- | --- | --- |
| Automated Unit & Hardening | `make test` (`pytest -v tests/`) | `PASS` | `14 passed in 1.04s` (adds 2D OBB SAT collision tests, per-robot task metrics, SDF GUI camera check) |
| P0 Continuous Task Execution + 30-Min GPU Soak (7.2) | `standard_5` GPU Gazebo (`1800.9s` soak + `600s` UAT) | `PARTIAL / FAIL` | **Audited in 7.3:** `p0_continuous_uat.json`: `15/20` (`75.0%` completion in 600s timeout, `FAIL`); `phase72_soak_30min.json`: `36/49` completed (`73.5%` completion, `100%` finished success), `3` active, `10` pending, `3` unverified `abnormal_idle_events` at `WAIT_4/5`, `robot_04` ended `IDLE@SORTING_A`, `charge_completed=false`, `RTF=1.000`, `0` center/OBB collisions (`PARTIAL`) |
| Gazebo 3D GUI Black Screen Fix | `make demo-5-gui` (ThinkPad P15 Gen 2, RTX A3000) | `PASS` | `glxinfo`: NVIDIA RTX A3000 OpenGL 4.6; `nvidia-smi`: `gz sim server` 79 MiB + `gz sim gui` 300 MiB (GPU 30%); visual X11 proof `benchmarks/results/gazebo_gui_5robots_live.png` (3D warehouse, racks, stations, moving robots, `100.00% RTF`) |
| CPU vs NVIDIA GPU Headless Benchmark | `scripts/run_gpu_benchmark.py` (`seed=42`, `45s`, 1/5/10/20 Gazebo robots) | `PASS` | 1 robot: `-32.7%` CPU avg (`7.2%`), `RTF=0.998`; 5 robots: `-13.9%` CPU peak (`35.4%`), `RTF=0.999`; **10 robots (`warehouse_large`): GPU unlocked `35.6s` boot, `RTF=0.848`, `108 MiB` VRAM, `0` collisions** (CPU failed boot); 20 Gazebo robots hit 8-core CPU limit |
| Live 60 FPS Dashboard & Visual Audit | `http://127.0.0.1:15173` on live 5-robot Gazebo | `PASS` | Measured **60 FPS** (`9.6–9.9 Hz` WS), 5 distinct fixed identity colors across all pages, separated RMF Planned / Nav2 Path / Actual Trail, highlight/dim, Selected Only, Clear Trails, Zoom/Fit, `0` console/HTTP errors |

## Phase 7.3 — Final Validation, Task Reliability, CPU Profiling & Clean 2-Layer LiveMap (2026-12-26)
| Check | Scope | Result | Measured Evidence |
| --- | --- | --- | --- |
| Automated Python + TypeScript Suites | `make test` (`pytest` + `node --test`) | `PASS` | **`22 / 22 PASS`**: `14/14` Python pytest (incl. `warehouse_large` 34-station reachability) + `8/8` TS polyline segment projection unit tests (`pathProjection.test.ts`) |
| Fixed-Set 20-Task Continuous Lifecycle + Full Charging Recovery UAT | `standard_5_charge_test` GPU Gazebo on `warehouse_large` (`36m × 24m`) | `PASS` | `benchmarks/results/phase73_20task_uat.json`: **`20/20`** unique IDs completed (`100%` completion & finished success), `pending=0`, `active=0`, `0` duplicates/lost/failed, `robot_05` charged `>=94%` & completed `TASK-0007`, `0` stuck in `SORTING_*`, `0` `UNKNOWN` IDLE, `0` center/OBB collisions, `0` deadlocks/livelocks, `305` RMF itineraries, `81/82` negotiations, `RTF=0.999` |
| Per-Node CPU Profiling & `warehouse_large` Benchmarks | `scripts/run_phase73_profile_and_bench.py` (`dev_1`, `standard_5` GPU vs CPU) | `PASS` | `benchmarks/results/phase73_cpu_profile_and_bench.json`: `dev_1` GPU `RTF=1.001` (`7.9%` CPU, `10.0 Hz` LiDAR); `standard_5` GPU `RTF=1.000` (`36.2%` CPU avg vs `43.8%` CPU fallback = `-17.4%` avg / `-20.1%` peak, `8.0 Hz` LiDAR, `0` collisions); full 17-component CPU/RSS breakdown recorded |
| Live Browser Audit (`warehouse_large` 2-Layer LiveMap & Polyline Projection) | `http://127.0.0.1:15173` on 5 live GPU Gazebo robots | `PASS` | `benchmarks/results/dashboard_warehouse_large_60fps.png`: **`60 FPS · 9.8–9.9 Hz`**, zero orange/red clutter lines, zero Actual Trail, independent RMF Planned (dashed, ON) & Nav2 Path (solid, OFF) shrinking smoothly per frame from rendered pose, live `Diagnostic Reason`, `0` console/HTTP errors |
| Mode-Switch Hygiene & Host Isolation | `make stop-sim` & `docker ps` | `PASS` | Zero stale ROS/Gazebo processes after stop; `airport_guide_backend` & `airport_guide_frontend` untouched |

## Phase 7.4 — Unified Charging & Parking Resource Management (2026-12-26)
| Check | Scope | Result | Measured Evidence |
| --- | --- | --- | --- |
| Automated Python + TypeScript Suites | `make test` (`pytest` + `node --test`) | `PASS` | **`28 / 28 PASS`**: `20/20` Python pytest (incl. `6/6` `tests/test_resource_manager.py`) + `8/8` TS polyline unit tests |
| Focused Live Gazebo Tests (Tests 1–6a/6b) | `standard_5_charge_test` GPU Gazebo on `warehouse_large` | `PASS` | `benchmarks/results/phase74_charging_uat.json`: `Test 6a` (3× idempotent -> 1 task), `Test 6b` (`stop_robot` in bay -> `BLOCKED`, 0 crash), `Test 1` (`r5@CHARGER_7 VACATING -> r2@CHARGER_3`), `Test 2` (`r5->WAIT_12`, release at `1.20m`), `Test 3` (`r1->CHARGER_1, r3->CHARGER_5`), `Test 4` (queue `WAITING_FOR_CHARGER` -> auto `CHARGER_2`), `Test 5` (`10` wait bays blocked, `0` violations) |
| Final 10-Task E2E UAT + Auto & Manual Charging | `standard_5_charge_test` GPU Gazebo on `warehouse_large` | `PASS` | `benchmarks/results/phase74_charging_uat.json`: **`10/10`** exact IDs (`100%`), `pending=0`, `active=0`, `RTF=1.000`, both `robot_05` auto-charge & `robot_02` manual-charge completed & vacated, **`8/8` chargers `AVAILABLE`**, **`0` invariant violations**, **`0` collisions/OBB/deadlocks/no-progress/livelocks**, `min_obb_clearance=0.094m`, `0` `UNKNOWN` IDLE, `266` RMF itineraries, `6/6` negotiations |
| Live Browser Charging Management & Live Map Audit | `http://127.0.0.1:15173` on 5 live GPU Gazebo robots | `PASS` | `benchmarks/results/dashboard_phase74_charging.png`: 6-state charger badges & Live Map pads verified (`CHARGER_7 CHARGING`, clicking `Charge` on `robot_02` -> `"Sending robot_02 to CHARGER_8"`, `CHARGER_8 RESERVED`, `WAIT_11 VACATING`), clean 2-layer map preserved, `0` console/HTTP errors |

## Phase 7.5 — Industrial Light Theme, Full Mission Route & Runtime Performance Profiling (2026-12-26)
| Check | Scope | Result | Measured Evidence |
| --- | --- | --- | --- |
| Automated Python + TypeScript Suites | `make test` (`pytest` + `node --test`) | `PASS` | **`34 / 34 PASS`**: `24/24` Python pytest (incl. `4/4` `tests/test_route_and_resources.py`) + `10/10` TS polyline & leg-transition unit tests (`pathProjection.test.ts`) |
| Controlled Before/After Runtime CPU Benchmark | `scripts/run_phase75_cpu_benchmark.py` (`standard_5`, `warehouse_large`, GPU Headless, `seed=42`) | `PASS` | `phase75_cpu_before.json` (`d4d8aa3`) vs `phase75_cpu_after.json`: proved zero Phase 7.4 CPU regression (`41.5%` vs `41.6%` Project CPU); achieved `-28.2%` IDLE / `-20.7%` ACTIVE snapshot size, `-21.1%` / `-31.6%` `backend_uvicorn` CPU, `-10.1 pp` Host CPU peak (`68.1% -> 58.0%`) at `RTF=1.000`, `0` collisions |
| Final 10-Task E2E UAT + Route Integrity + 1 Hz Resources + Phase 7.4 Regression | `scripts/run_phase75_uat.py` (`standard_5_charge_test`, GPU Gazebo, `warehouse_large`) | `PASS` | `benchmarks/results/phase75_10task_uat.json`: **`10/10`** exact IDs (`100%`), `pending=0`, `active=0`, `RTF=1.000`, **`1,477/1,477`** full mission-leg route tail checks (`0` mismatches), `1,496` live `nav2_path` samples, `/api/resources` 1 Hz (`701` samples), both `robot_05` auto-charge (`CHARGER_7`) & `robot_02` idempotent manual charge (`CHARGER_8`) completed & vacated, **`8/8` chargers `AVAILABLE`**, **`0` invariant violations**, **`0` collisions/OBB/deadlocks/no-progress/unknown IDLE**, `min_obb_clearance=0.173m`, `232` RMF itineraries, **`4/4` negotiations** |
| Live Browser Industrial Light Theme & Route Visual Audit | `http://127.0.0.1:15173` on 5 live GPU Gazebo robots | `PASS` | `benchmarks/results/dashboard_phase75_light_theme.png`: Industrial Light Theme verified across Overview, Charging Management, Analytics, Live Map; standardized station colors (amber `⚡` chargers never green), full mission-leg dashed RMF routes reaching true destinations (`CHARGER_7`, `INBOUND_5`, `SORTING_D`, `SORTING_A`), independent Nav2 toggle, 1 Hz `SystemResourcesPanel` SVG `0–100%` trend chart (`5m/15m/30m`), `0` console/HTTP errors |
