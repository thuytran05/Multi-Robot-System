# Rule 09: Simulation-First
- Use Gazebo Harmonic for realistic physics, Differential Drive kinematics, wheel encoders, 2D LiDAR, IMU, noise, battery SOC, and payload handling.
- NEVER feed ground-truth simulation pose as primary robot localization input; use AMCL + EKF on the pre-built occupancy map.
- Ground-truth pose may only be used for evaluation, localization error measurement, and test assertions.
