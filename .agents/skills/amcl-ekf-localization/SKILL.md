---
name: amcl-ekf-localization
description: Configure single-owner TF localization using robot_localization EKF and Nav2 AMCL.
---

# Skill: amcl-ekf-localization

## Scope
Sensor fusion (`odom/unfiltered` + `imu/data` -> `/<ns>/odom` + TF) and particle filter localization (`map -> <ns>/odom`).

## Procedure
1. Configure EKF with `publish_tf: true`, `two_d_mode: true`, fusing `vx`, `vyaw` from wheel odom and `vyaw` from IMU.
2. Configure AMCL with `set_initial_pose: true`, `odom_frame_id: <ns>/odom`, `base_frame_id: <ns>/base_footprint`, `global_frame_id: map`.
3. Verify ground-truth pose is NOT fed into EKF or AMCL.
4. Run `scripts/validate_tf.py` to confirm single TF publisher per edge.

## Output Standards
- EKF & AMCL configs per robot
- Passing TF ownership validation

## Verification Checklist
- [ ] Exact 1 publisher per TF transform
- [ ] Localization error within tolerance against ground truth
