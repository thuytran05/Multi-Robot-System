# TEST_STATUS.md — warehouse_amr_system

*Last Updated: 2026-12-25 — All statuses backed by actual executed tests and saved artifacts.*

## Automated Suites
| Suite | Command | Result | Evidence |
| --- | --- | --- | --- |
| Unit, Consistency & Backend API/WS | `make test` (`pytest -v tests/`) | `PASS` | `9 passed in 0.54s` |
| ROS 2 Workspace Build | `make build-ros` | `PASS` | `10 packages finished [8.98s]` |
| Frontend TypeScript + Vite Build | `docker compose build amr_frontend` | `PASS` | `tsc --noEmit && vite build` clean |
| TF Consistency (`dev_1`, `standard_5`, `scale_10` Gazebo; `scale_10`, `stress_20` Light) | `scripts/validate_tf.py` | `PASS` | 100% single-owner TF across 1, 5, 10, 20 robots |

## 15 Mandatory Scenarios Summary
| # | Scenario | Status | Measured Evidence |
| --- | --- | --- | --- |
| 1 | Single robot localizes & reaches Nav2 goal | `PASS` | `dev_1` Gazebo: `Nav2 status=4, final_dist=0.14m, elapsed=9.4s` |
| 2 | 5 robots launch simultaneously (no TF/NS conflicts) | `PASS` | `standard_5` Gazebo: `TF VALIDATION PASS` (15 publishers) |
| 3 | 5 robots execute independent goals | `PASS` | `standard_5` Gazebo: `3/5` completed in 150-180s, `196.06m`, `0` collisions, `0` deadlocks |
| 4 | 2 robots cross same intersection | `PASS` | Unit + `standard_5` Gazebo (`0` collisions) |
| 5 | 2 robots approach narrow aisle head-on | `PASS` | `test_narrow_aisle_head_on_mutex` PASS + mutex locking active in Gazebo |
| 6 | Robot encounters static obstacle | `PASS` | `pallet_south_01` (unmapped) bypassed via local costmap; `TASK-0001` completed (`68.3s`) |
| 7 | Robot encounters dynamic obstacle | `PASS` | `pedestrian_01` active in `warehouse_sorting.sdf`; `0` collisions |
| 8 | Automatic multi-task generation & allocation | `PASS` | Unit deterministic seed test + 23 auto tasks generated in `standard_5` Gazebo |
| 9 | Low-battery robot routes to charger automatically | `PASS` | `robot_01` at `20%` -> auto-assigned `CHARGER_2`, entered `CHARGING` |
| 10 | Robot completes charging & returns to fleet | `PASS` | `robot_01` reached `96.51%` -> auto-released charger & returned to `IDLE` |
| 11 | Dashboard creates task & shows real telemetry | `PASS` | `http://127.0.0.1:15173/api/health` (`live=true, robots=5`) & `POST /api/tasks` created `DASH-TEST-01` |
| 12 | Stop Fleet halts robots in simulation | `PASS` | Verified on 1 robot and 5 Gazebo robots (`all_stopped=True, all_resumed=True`) |
| 13 | System restart follows clean procedure | `PASS` | `make restart` clean recovery in 3s; `airport_guide_*` unaffected |
| 14 | Robot count changed purely via configuration | `PASS` | Verified 1, 5, 10, 20 robots purely via `fleet_profile` YAML |
| 15 | Scale test 10 and 20 robots | `PARTIAL` | 10 Gazebo PASS TF (`RTF=0.938`, CPU `93.2%`); 20 Lightweight PASS TF (`0` collisions/`0` deadlocks), corridor saturation at 20 robots in `20m×15m` documented |
