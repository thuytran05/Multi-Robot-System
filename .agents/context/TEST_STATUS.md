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
