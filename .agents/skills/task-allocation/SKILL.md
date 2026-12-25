---
name: task-allocation
description: Build and verify WMS-style automated task generation, priority queues, and battery/ETA-aware allocation.
---

# Skill: task-allocation

## Scope
`amr_task_manager` manual/auto seeded parcel task creation, priority queue, assignment, cancellation, pause/resume, reassignment.

## Procedure
1. Support deterministic RNG seed (`TASK_SEED`) and configurable arrival rate.
2. Model parcel ID, pickup station, sorting destination, priority, and lifecycle FSM (`PENDING -> ASSIGNED -> PICKING_UP -> IN_TRANSIT -> DROPPING_OFF -> COMPLETED | CANCELLED | FAILED`).
3. Allocate tasks via Open-RMF bidding / multi-factor cost (ETA, distance, queue, battery margin, availability, priority, traffic).
4. Block task assignment when robot battery cannot complete trip + return to charger.

## Output Standards
- `amr_task_manager` package and tests
- Deterministic reproducible task streams

## Verification Checklist
- [ ] Battery-constrained robots skip infeasible tasks
- [ ] Cancelled/failed tasks cleanly reassigned or closed
