---
name: setup-docker
description: Workflow: Build and verify the isolated warehouse_amr_system Docker Compose stack and Dev Container.
---

# Workflow Skill: /setup-docker

> **Invocation:** Invoke directly in Antigravity via `/setup-docker` (Antigravity implements reusable workflows as Skills under `.agents/skills/<name>/SKILL.md`).

## Steps
1. Ensure `.env` exists from `.env.example`.
2. Run `docker compose -f docker/compose.yaml build`.
3. Verify ROS 2 Jazzy, Gazebo Harmonic, Nav2, EKF, and Open-RMF Python bindings inside `warehouse_amr_ros`.

## Completion Gate
- [ ] All commands executed with captured output (no assumptions).
- [ ] Relevant `.agents/context/` files updated if state changed.
