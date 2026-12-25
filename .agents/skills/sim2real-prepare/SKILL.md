---
name: sim2real-prepare
description: Workflow: Validate Sim2Real topic parity, hardware templates, and docs/HARDWARE_MIGRATION.md (no real hardware touched).
---

# Workflow Skill: /sim2real-prepare

> **Invocation:** Invoke directly in Antigravity via `/sim2real-prepare` (Antigravity implements reusable workflows as Skills under `.agents/skills/<name>/SKILL.md`).

## Steps
1. Verify `config/hardware_templates/` covers Pi, ESP32-S3, micro-ROS, YDLIDAR, MPU6050, encoder, motor, network.
2. Audit every `SIMULATION_ASSUMPTION` parameter against `docs/HARDWARE_MIGRATION.md`.

## Completion Gate
- [ ] All commands executed with captured output (no assumptions).
- [ ] Relevant `.agents/context/` files updated if state changed.
