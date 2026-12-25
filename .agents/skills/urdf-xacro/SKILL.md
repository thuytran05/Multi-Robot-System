---
name: urdf-xacro
description: Author modular, YAML-parameterized URDF/Xacro robot descriptions for Differential Drive and future kinematics.
---

# Skill: urdf-xacro

## Scope
Robot geometry, inertia tensors, wheel/caster joints, sensor mounts, and multi-robot frame prefixes.

## Procedure
1. Load physical parameters from `amr_description/config/diff_drive_profile.yaml`.
2. Use `robot_name` prefix macro so every link/joint/frame is uniquely prefixed (`robot_01/base_footprint`).
3. Enforce confirmed wheel radius `0.0435 m` (`diameter=0.087 m`) and mark assumed dimensions `SIMULATION_ASSUMPTION`.
4. Validate generated URDF with `xacro` and `check_urdf` / `robot_state_publisher`.

## Output Standards
- Parameter-driven `.urdf.xacro` files
- Valid inertia & collision geometry

## Verification Checklist
- [ ] Wheel radius = 0.0435 m
- [ ] No link/frame collisions across robots
- [ ] Clean `xacro` expansion with zero warnings
