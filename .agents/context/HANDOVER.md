# HANDOVER.md — Persistent Agent & Engineer Handover

*Updated: 2026-12-26 — Phases 0–7.2 + NVIDIA GPU Acceleration Completed & UAT-Verified; Phases 8–9 Deferred.*

## Quick Resume Checklist
1. Read `AGENTS.md`, `.agents/context/PROJECT_CONTEXT.md`, `.agents/context/PROGRESS.md`, and `.agents/context/KNOWN_ISSUES.md`.
2. Verify `git remote -v` points solely to `https://github.com/thuytran05/Multi-Robot-System.git`.
3. Never touch host containers `airport_guide_backend`, `airport_guide_frontend`, or `/home/thuytran/ws`.
4. All Docker commands use `docker compose --env-file .env -f docker/compose.yaml` (`COMPOSE_PROJECT_NAME=warehouse_amr_system`), with optional overlays `docker/compose.gpu.yaml` (`make up-gpu`) and `docker/compose.gui.yaml` (`make up-gui`).

## Full Handover, Audit & Phase 7.2 Documentation
- Vietnamese installation guide (30 sections): `docs/INSTALLATION.md`
- Vietnamese test & fair benchmark report: `docs/TEST_REPORT.md`
- Phase 7.2 Real UAT, Visualization & GPU Acceleration: `docs/PHASE_7_2_REPORT.md`, `docs/USER_ACCEPTANCE_TEST.md`, `docs/GAZEBO_GUI_TROUBLESHOOTING.md`, `docs/DASHBOARD_RENDERING_ARCHITECTURE.md`, `docs/GPU_ACCELERATION.md`
- Phase 7.1 Independent System Audit & Hardening: `docs/SYSTEM_AUDIT.md`, `docs/OPEN_RMF_INTEGRATION_AUDIT.md`, `docs/BENCHMARK_METHODOLOGY.md`, `docs/SCALABILITY_REPORT.md`, `docs/LONG_DURATION_TEST_REPORT.md`, `docs/KNOWN_LIMITATIONS.md`
- Vietnamese technical handover: `docs/HANDOVER.md`
- Vietnamese Sim2Real guide (Phases 8–9): `docs/HARDWARE_MIGRATION.md`
