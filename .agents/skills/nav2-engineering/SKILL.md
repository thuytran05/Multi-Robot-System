---
name: nav2-engineering
description: Configure, launch, and tune namespaced Nav2 stacks with local/global costmaps and collision monitor.
---

# Skill: nav2-engineering

## Scope
Per-robot Nav2 planner, regulated pure pursuit/DWB controller, behavior server, BT navigator, and collision monitor.

## Procedure
1. Template Nav2 parameters per robot namespace (`robot_XX/base_footprint`, `robot_XX/odom`, `/robot_XX/scan`).
2. Tune inflation radius, footprint padding, and controller frequency for ThinkPad P15 Gen 2 performance.
3. Enable collision monitor / local obstacle stop zone.
4. Verify `NavigateToPose` success, obstacle avoidance, and goal tolerance.

## Output Standards
- Namespaced Nav2 YAML & launch files
- Verified autonomous goal navigation

## Verification Checklist
- [ ] Shared `/map` consumed cleanly
- [ ] Zero Nav2 action server collisions across robots
- [ ] Local obstacle avoidance verified
