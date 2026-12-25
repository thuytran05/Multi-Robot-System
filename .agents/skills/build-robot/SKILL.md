---
name: build-robot
description: Workflow: Build and validate Differential Drive URDF/Xacro, Gazebo plugins, and colcon packages.
---

# Workflow Skill: /build-robot

> **Invocation:** Invoke directly in Antigravity via `/build-robot` (Antigravity implements reusable workflows as Skills under `.agents/skills/<name>/SKILL.md`).

## Steps
1. Update `amr_description` and `amr_simulation` configs (`wheel_radius=0.0435 m`).
2. Build ROS 2 workspace via `make build-ros`.
3. Validate Xacro expansion, inertia, and sensor topic bridges.

## Completion Gate
- [ ] All commands executed with captured output (no assumptions).
- [ ] Relevant `.agents/context/` files updated if state changed.
