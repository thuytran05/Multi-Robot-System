# HANDOVER.md — Persistent Agent & Engineer Handover

*Updated: 2026-12-25 — Phases 0–7 Completed & Verified; Phases 8–9 Deferred.*

## Quick Resume Checklist
1. Read `AGENTS.md`, `.agents/context/PROJECT_CONTEXT.md`, `.agents/context/PROGRESS.md`, and `.agents/context/KNOWN_ISSUES.md`.
2. Verify `git remote -v` points solely to `https://github.com/thuytran05/Multi-Robot-System.git`.
3. Never touch host containers `airport_guide_backend`, `airport_guide_frontend`, or `/home/thuytran/ws`.
4. All Docker commands use `docker compose --env-file .env -f docker/compose.yaml` (`COMPOSE_PROJECT_NAME=warehouse_amr_system`).

## Full Handover Documentation
- Vietnamese installation guide (30 sections): `docs/INSTALLATION.md`
- Vietnamese test & benchmark report: `docs/TEST_REPORT.md`
- Vietnamese technical handover: `docs/HANDOVER.md`
- Vietnamese Sim2Real guide (Phases 8–9): `docs/HARDWARE_MIGRATION.md`
