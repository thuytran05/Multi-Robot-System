---
name: build-task-system
description: Workflow: Build and test automated WMS task generation, priority queues, battery checks, and sorting lifecycle.
---

# Workflow Skill: /build-task-system

> **Invocation:** Invoke directly in Antigravity via `/build-task-system` (Antigravity implements reusable workflows as Skills under `.agents/skills/<name>/SKILL.md`).

## Steps
1. Build `amr_task_manager` and configure stations/seed.
2. Run unit and integration tests for manual/auto seeded task creation, cancellation, and battery guards.

## Completion Gate
- [ ] All commands executed with captured output (no assumptions).
- [ ] Relevant `.agents/context/` files updated if state changed.
