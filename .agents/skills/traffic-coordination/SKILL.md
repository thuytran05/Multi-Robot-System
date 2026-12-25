---
name: traffic-coordination
description: Design and validate multi-robot traffic graphs, lane rules, intersection and narrow-aisle conflict resolution.
---

# Skill: traffic-coordination

## Scope
One-way/two-way lanes, waiting points, space-time reservations, deadlock/livelock prevention and recovery.

## Procedure
1. Define explicit directional lanes, intersection nodes, narrow aisle mutex segments, and waiting bays in `warehouse_layout.yaml`.
2. Verify Open-RMF schedule negotiation and conflict resolution plus fleet-level deadlock watchdog.
3. Execute mandatory Scenario 4 (intersection) and Scenario 5 (narrow aisle head-on).
4. Record collisions (must be 0), deadlocks (must be 0 or safely recovered), and wait time.

## Output Standards
- Validated navigation graph & traffic monitor
- Passing Scenarios 4 & 5 test logs

## Verification Checklist
- [ ] Zero collisions
- [ ] Zero unresolved deadlocks
- [ ] Safety prioritized over throughput
