---
name: fleet-adapters
description: Implement and test the Open-RMF Fleet Adapter bridging RMF EasyFullControl to per-robot agents and Nav2.
---

# Skill: fleet-adapters

## Scope
`amr_fleet_adapter` connecting Open-RMF route/task callbacks to `/robot_XX/*` agents, reporting pose, battery, ETA, and status.

## Procedure
1. Implement `EasyFullControl` robot callbacks (`navigate`, `stop`, `execute_action`, state update loop).
2. Translate RMF waypoint commands into coordinated robot agent / Nav2 goals along scheduled lanes.
3. Report live pose, battery SOC, route progress, ETA, and replanning triggers back to RMF.
4. Integrate fleet-wide `Stop Fleet` / `Stop Robot` safety overrides.

## Output Standards
- Tested `amr_fleet_adapter` ROS 2 package
- Unit + integration test coverage

## Verification Checklist
- [ ] Robot states live in RMF & backend
- [ ] Robots respect RMF lane holds
- [ ] Software stop immediately halts active navigation
