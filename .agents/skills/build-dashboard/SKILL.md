---
name: build-dashboard
description: Workflow: Build and verify FastAPI backend and React/TypeScript commercial AMR dashboard.
---

# Workflow Skill: /build-dashboard

> **Invocation:** Invoke directly in Antigravity via `/build-dashboard` (Antigravity implements reusable workflows as Skills under `.agents/skills/<name>/SKILL.md`).

## Steps
1. Run backend pytest suite (`tests/test_backend_api.py`).
2. Run `npm run build` and `tsc --noEmit` in `frontend/`.
3. Start full stack and verify live telemetry, task creation, and Stop Fleet control.

## Completion Gate
- [ ] All commands executed with captured output (no assumptions).
- [ ] Relevant `.agents/context/` files updated if state changed.
