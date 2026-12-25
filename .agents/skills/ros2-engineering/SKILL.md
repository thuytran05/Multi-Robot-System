---
name: ros2-engineering
description: Develop, build, and debug ROS 2 Jazzy packages using ament_cmake, ament_python, CycloneDDS, and launch files.
---

# Skill: ros2-engineering

## Scope
ROS 2 Jazzy nodes, custom messages/services, launch files, and colcon workspace builds inside `warehouse_amr_ros`.

## Procedure
1. Place packages under `ros2_ws/src/` following `amr_*` naming.
2. Build inside container via `docker compose -f docker/compose.yaml exec amr_ros bash -c 'cd /workspace/ros2_ws && colcon build --symlink-install'`.
3. Declare explicit QoS profiles and honor `use_sim_time`.
4. Run `colcon test` and `pytest` before marking changes ready.

## Output Standards
- Clean `colcon build` with zero errors
- Passing unit and launch tests

## Verification Checklist
- [ ] `ROS_DOMAIN_ID=77` used
- [ ] All topics properly namespaced
- [ ] `use_sim_time` configurable
