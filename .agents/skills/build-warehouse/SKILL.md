---
name: build-warehouse
description: Workflow: Generate and verify the coordinate-consistent 20m x 15m Automated Sorting Warehouse assets.
---

# Workflow Skill: /build-warehouse

> **Invocation:** Invoke directly in Antigravity via `/build-warehouse` (Antigravity implements reusable workflows as Skills under `.agents/skills/<name>/SKILL.md`).

## Steps
1. Edit `config/warehouse/warehouse_layout.yaml`.
2. Run warehouse asset generator to produce SDF, `.pgm`/`.yaml` map, RMF nav graph, and stations YAML.
3. Run coordinate consistency test across all generated artifacts.

## Completion Gate
- [ ] All commands executed with captured output (no assumptions).
- [ ] Relevant `.agents/context/` files updated if state changed.
