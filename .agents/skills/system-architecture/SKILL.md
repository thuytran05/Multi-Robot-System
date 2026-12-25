---
name: system-architecture
description: Design and review centralized fleet management + distributed autonomous navigation architecture for warehouse_amr_system.
---

# Skill: system-architecture

## Scope
System-level package boundaries, interfaces, coordinate frames, and multi-robot data flow.

## Procedure
1. Inspect `.agents/context/ARCHITECTURE.md` and `DECISIONS.md`.
2. Verify clear separation between central Open-RMF/WMS layer and per-robot navigation/agent layer.
3. Ensure zero warehouse or robot-count hard-coding in core packages.
4. Document every architectural change as an ADR in `DECISIONS.md`.

## Output Standards
- Updated `ARCHITECTURE.md` and `DECISIONS.md`.
- Clean interface contract with no circular package dependencies.

## Verification Checklist
- [ ] No direct motor commands from central server
- [ ] Sim2Real topic contract preserved
- [ ] Single source of truth for map/graph/stations
