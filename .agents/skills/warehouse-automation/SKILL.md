---
name: warehouse-automation
description: Design and operate the 20m x 15m Automated Sorting Warehouse scenario and parcel handling workflow.
---

# Skill: warehouse-automation

## Scope
Inbound stations, sorting stations, waiting zones, charging bays, racks, static/dynamic obstacles, and payload pickup/drop-off.

## Procedure
1. Maintain single-source layout in `config/warehouse/warehouse_layout.yaml`.
2. Generate matching SDF world, occupancy map (`.pgm`/`.yaml`), RMF nav graph, and station YAML.
3. Verify pickup/drop-off state transition and optional visual parcel payload handling.
4. Verify dynamic obstacle movement and safe robot reaction.

## Output Standards
- Consistent warehouse assets across Gazebo, Nav2, RMF, and Dashboard

## Verification Checklist
- [ ] Coordinate alignment verified (< 0.05 m error)
- [ ] All station types operational
- [ ] Dynamic obstacle scenario passes
