---
name: check-environment
description: Workflow: Inspect host CPU, RAM, GPU, disk, Docker, ports, and ROS_DOMAIN_ID in strict read-only mode.
---

# Workflow Skill: /check-environment

> **Invocation:** Invoke directly in Antigravity via `/check-environment` (Antigravity implements reusable workflows as Skills under `.agents/skills/<name>/SKILL.md`).

## Steps
1. Execute `scripts/check_environment.sh`.
2. Verify no port conflicts (`18080`, `15173`) or `ROS_DOMAIN_ID` conflicts (`77`).
3. Confirm co-existing host containers remain untouched.

## Completion Gate
- [ ] All commands executed with captured output (no assumptions).
- [ ] Relevant `.agents/context/` files updated if state changed.
