---
name: open-rmf-integration
description: Integrate native Open-RMF Jazzy traffic schedule, task dispatcher, building map, and battery models.
---

# Skill: open-rmf-integration

## Scope
Open-RMF core nodes (`rmf_traffic_schedule`, `rmf_traffic_blockade`, `rmf_task_dispatcher`, `rmf_building_map_server`) and nav graph.

## Procedure
1. Validate installed Jazzy RMF packages and Python bindings (`rmf_adapter`).
2. Generate consistent RMF building map / nav graph from `config/warehouse/warehouse_layout.yaml`.
3. Configure fleet parameters (footprint, nominal speeds, battery model, charger waypoints).
4. Verify traffic schedule participants and task bidding logs.

## Output Standards
- Working Open-RMF launch and config under `config/rmf/`
- Active schedule & dispatcher nodes

## Verification Checklist
- [ ] All N robots registered in RMF schedule
- [ ] Nav graph lanes match warehouse geometry
- [ ] Pinned Jazzy RMF versions documented
