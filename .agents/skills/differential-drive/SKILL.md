---
name: differential-drive
description: Configure and tune Differential Drive kinematics, odometry, velocity limits, and braking behavior.
---

# Skill: differential-drive

## Scope
Two-wheel differential drive physics, wheel separation, velocity/acceleration limits, and non-holonomic motion constraints.

## Procedure
1. Verify `wheel_radius=0.0435 m` and configurable `wheel_separation`.
2. Configure Gazebo `DiffDrive` plugin topic namespacing (`/<ns>/cmd_vel`, `/<ns>/odom/unfiltered`).
3. Configure Nav2 controller velocity/accel limits matching `HARDWARE_SPEC.md`.
4. Verify straight-line and in-place rotation tracking accuracy.

## Output Standards
- Verified DiffDrive config in URDF and Nav2
- Accurate velocity tracking without wheel slip or tipping

## Verification Checklist
- [ ] Non-holonomic `vy=0` enforced
- [ ] Caster friction low (`mu=0.01`)
- [ ] Braking distance within safe clearance
