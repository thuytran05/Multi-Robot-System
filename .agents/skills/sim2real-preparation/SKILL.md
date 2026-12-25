---
name: sim2real-preparation
description: Prepare hardware interface contracts, configuration templates, and migration guide for 3 real robots (Phases 8-9).
---

# Skill: sim2real-preparation

## Scope
`config/hardware_templates/`, `ros2_ws/src/amr_hardware/`, and `docs/HARDWARE_MIGRATION.md`.

## Procedure
1. Ensure simulation and real hardware share identical ROS 2 topic/TF interfaces.
2. Create templates for Raspberry Pi, ESP32-S3, micro-ROS Agent, YDLIDAR, MPU6050, encoder calibration, motor PID, and network config.
3. List every `SIMULATION_ASSUMPTION` parameter that must be physically measured before real testing.
4. Never flash firmware or connect real serial devices in Phases 0-7.

## Output Standards
- Complete hardware templates and `docs/HARDWARE_MIGRATION.md`

## Verification Checklist
- [ ] All assumed parameters explicitly listed
- [ ] Safety pre-flight checklist included
- [ ] Zero real hardware actions performed
