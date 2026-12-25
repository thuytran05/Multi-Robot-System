---
name: regression-test
description: Workflow: Execute full automated regression suite across ROS 2 packages, TF, traffic, battery, backend, and frontend.
---

# Workflow Skill: /regression-test

> **Invocation:** Invoke directly in Antigravity via `/regression-test` (Antigravity implements reusable workflows as Skills under `.agents/skills/<name>/SKILL.md`).

## Steps
1. Run `make test`.
2. Verify all unit, integration, API, and frontend checks pass.
3. Update `.agents/context/TEST_STATUS.md`.

## Completion Gate
- [ ] All commands executed with captured output (no assumptions).
- [ ] Relevant `.agents/context/` files updated if state changed.
