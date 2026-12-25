---
name: run-demo
description: Workflow: Launch the end-to-end warehouse AMR demo (1 or 5 robots) with Open-RMF, WMS tasks, and web dashboard.
---

# Workflow Skill: /run-demo

> **Invocation:** Invoke directly in Antigravity via `/run-demo` (Antigravity implements reusable workflows as Skills under `.agents/skills/<name>/SKILL.md`).

## Steps
1. Start stack with `make up` (or `FLEET_PROFILE=dev_1 make up`).
2. Verify backend health on `http://127.0.0.1:18080/api/health`.
3. Open dashboard at `http://127.0.0.1:15173` and enable auto-tasks or submit manual tasks.

## Completion Gate
- [ ] All commands executed with captured output (no assumptions).
- [ ] Relevant `.agents/context/` files updated if state changed.
