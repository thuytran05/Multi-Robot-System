---
name: setup-open-rmf
description: Workflow: Configure, launch, and verify Open-RMF traffic schedule, task dispatcher, nav graph, and fleet adapter.
---

# Workflow Skill: /setup-open-rmf

> **Invocation:** Invoke directly in Antigravity via `/setup-open-rmf` (Antigravity implements reusable workflows as Skills under `.agents/skills/<name>/SKILL.md`).

## Steps
1. Generate RMF nav graph and fleet config from `config/warehouse/warehouse_layout.yaml`.
2. Launch Open-RMF stack + `amr_fleet_adapter`.
3. Verify all robots register on RMF schedule and accept RMF tasks.

## Completion Gate
- [ ] All commands executed with captured output (no assumptions).
- [ ] Relevant `.agents/context/` files updated if state changed.
