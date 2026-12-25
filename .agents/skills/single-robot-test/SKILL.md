---
name: single-robot-test
description: Workflow: Launch 1-robot Gazebo + EKF + AMCL + Nav2 profile and verify autonomous localization and navigation.
---

# Workflow Skill: /single-robot-test

> **Invocation:** Invoke directly in Antigravity via `/single-robot-test` (Antigravity implements reusable workflows as Skills under `.agents/skills/<name>/SKILL.md`).

## Steps
1. Launch `dev_1` profile in headless Gazebo.
2. Run `scripts/validate_tf.py --robots robot_01`.
3. Send Nav2 goal and verify arrival without ground-truth localization input.

## Completion Gate
- [ ] All commands executed with captured output (no assumptions).
- [ ] Relevant `.agents/context/` files updated if state changed.
