---
name: validate-tf
description: Workflow: Verify single TF publisher per transform and complete map->odom->base_footprint->sensor chains for all robots.
---

# Workflow Skill: /validate-tf

> **Invocation:** Invoke directly in Antigravity via `/validate-tf` (Antigravity implements reusable workflows as Skills under `.agents/skills/<name>/SKILL.md`).

## Steps
1. Run `scripts/validate_tf.py` inside `warehouse_amr_ros`.
2. Verify zero duplicate publishers for `odom -> base_footprint`.
3. Confirm lookup transform `map -> robot_XX/laser_link` succeeds for every robot.

## Completion Gate
- [ ] All commands executed with captured output (no assumptions).
- [ ] Relevant `.agents/context/` files updated if state changed.
