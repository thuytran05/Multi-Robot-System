---
name: gazebo-simulation
description: Build and tune Gazebo Harmonic SDF worlds, plugins, sensors, obstacles, and headless physics execution.
---

# Skill: gazebo-simulation

## Scope
Gazebo Harmonic (`ros_gz_sim`, `ros_gz_bridge`) worlds, physics step rates, LiDAR/IMU plugins, and multi-robot spawning.

## Procedure
1. Generate or update world SDF from `config/warehouse/warehouse_layout.yaml`.
2. Use lightweight collision primitives and tuned sensor rates (LiDAR 8 Hz, IMU 50 Hz, physics 250 Hz / max_step_size 0.004).
3. Disable Gazebo DiffDrive TF broadcast when EKF owns `odom -> base_footprint`.
4. Verify headless simulation (`gz sim -r -s`) RTF and CPU/RAM footprint.

## Output Standards
- Coordinate-consistent SDF world
- Clean `ros_gz_bridge` topic mapping per robot

## Verification Checklist
- [ ] RTF >= 0.7 for 5 robots (measured)
- [ ] Zero unhandled plugin errors
- [ ] No duplicate TF broadcasts
