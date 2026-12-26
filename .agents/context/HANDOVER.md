# HANDOVER.md — Persistent Agent & Engineer Handover

*Updated: 2026-12-26 — Phase 7.7 AMR Autonomy, Traffic Coordination & Route Integrity Completed (`PASS`); Phases 8–9 Deferred.*

## Quick Resume Checklist
1. Read `AGENTS.md`, `.agents/context/PROJECT_CONTEXT.md`, `.agents/context/PROGRESS.md`, and `.agents/context/KNOWN_ISSUES.md`.
2. Verify `git remote -v` points solely to `https://github.com/thuytran05/Multi-Robot-System.git`.
3. Never touch host containers `airport_guide_backend`, `airport_guide_frontend`, or `/home/thuytran/ws`.
4. Official operational modes run **5 full-physics Gazebo robots (`standard_5`)** or **1 debug robot (`dev_1`)** on **`warehouse_large` (`36m × 24m`)** with decoupled Gazebo Server/GUI (`GZ_PARTITION=warehouse_amr_77`): `make demo-5-gpu`, `make gazebo-gui`, `make gazebo-gui-stop`, `make demo-5-gui`, `make demo-5`, `make demo-1-gpu`, `make demo-1-gui`, `make stop-sim`. Reproducible AMR scenarios: `make scenario-1..6`, `make scenarios-all`, `make bench-amr-vs-agv`. Default E2E UAT scale is **10 unique tasks** (`scripts/run_phase77_10task_uat.py`).

## Full Handover, Audit & Phase 7.7 Documentation
- Phase 7.7 AMR Autonomy, Traffic Coordination & Route Integrity: `docs/PHASE_7_7_REPORT.md`
- Quick start (Docker already installed): `docs/QUICK_START.md`
- Gazebo Server/GUI toggle guide & Headless vs GUI benchmark: `docs/GAZEBO_GUI_GUIDE.md`
- Vietnamese installation guide (30 sections): `docs/INSTALLATION.md`
- Vietnamese test & fair benchmark report: `docs/TEST_REPORT.md`
- Phase 7.6 Gazebo GUI, Navigation Audit & Interaction Fixes: `docs/PHASE_7_6_REPORT.md`
- Phase 7.5 Light Theme, Full Mission Route & Runtime Performance Profiling: `docs/PHASE_7_5_REPORT.md`, `docs/RUNTIME_PERFORMANCE_PROFILING.md`, `docs/DASHBOARD_RENDERING_ARCHITECTURE.md`
- Phase 7.4 Unified Charging & Parking Resource Management: `docs/PHASE_7_4_REPORT.md`, `docs/CHARGING_RESOURCE_MANAGEMENT.md`
- Phase 7.3 Final Validation, 20-Task UAT, CPU Profiling & LiveMap Overhaul: `docs/PHASE_7_3_REPORT.md`, `docs/DASHBOARD_RENDERING_ARCHITECTURE.md`, `docs/KNOWN_LIMITATIONS.md`
- Phase 7.2 Real UAT, Visualization & GPU Acceleration (honestly audited in 7.3): `docs/PHASE_7_2_REPORT.md`, `docs/USER_ACCEPTANCE_TEST.md`, `docs/GAZEBO_GUI_TROUBLESHOOTING.md`, `docs/GPU_ACCELERATION.md`
- Phase 7.1 Independent System Audit & Hardening: `docs/SYSTEM_AUDIT.md`, `docs/OPEN_RMF_INTEGRATION_AUDIT.md`, `docs/BENCHMARK_METHODOLOGY.md`, `docs/SCALABILITY_REPORT.md`, `docs/LONG_DURATION_TEST_REPORT.md`
- Vietnamese technical handover: `docs/HANDOVER.md`
- Vietnamese Sim2Real guide (Phases 8–9): `docs/HARDWARE_MIGRATION.md`
