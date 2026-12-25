# HARDWARE_SPEC.md — warehouse_amr_system

> **CRITICAL POLICY:** Every parameter below is explicitly labeled either **`CONFIRMED_SPEC`** (provided by the user for the target robot) or **`SIMULATION_ASSUMPTION`** (reasonable engineering assumption for Gazebo simulation, fully configurable via YAML/Xacro, and MUST be measured/calibrated before Phase 8 real hardware deployment). Legacy Mecanum parameters from `thuytran05/ws` are **NOT** treated as real specs for this Differential Drive robot.

## 1. Confirmed Hardware Parameters (`CONFIRMED_SPEC`)

| Parameter | Value | Status | Notes |
| --- | --- | --- | --- |
| Drive Kinematics | Differential Drive (2 active drive wheels + passive caster(s)) | `CONFIRMED_SPEC` | Extensible to Mecanum via robot profile |
| Wheel Diameter | `0.087 m` | `CONFIRMED_SPEC` | Exact wheel outer diameter |
| Wheel Radius | `0.0435 m` | `CONFIRMED_SPEC` | Derived: `0.087 / 2` |
| 2D LiDAR | YDLIDAR (exact model TBD) | `CONFIRMED_SPEC` | Generic 2D 360-deg LaserScan interface |
| IMU | MPU6050 (6-DOF accel + gyro) | `CONFIRMED_SPEC` | Publishes `imu/data` (`sensor_msgs/Imu`) |
| Onboard Compute | Raspberry Pi (running ROS 2 Jazzy) | `CONFIRMED_SPEC` | Connects to ESP32-S3 via micro-ROS Agent |
| MCU | ESP32-S3 | `CONFIRMED_SPEC` | Runs motor PID, encoder reading, MPU6050 |
| MCU Transport | micro-ROS (Agent on Raspberry Pi) | `CONFIRMED_SPEC` | Reference pattern from legacy `ws` |

## 2. Assumed Simulation Parameters (`SIMULATION_ASSUMPTION`)

All values below are defined in `ros2_ws/src/amr_description/config/diff_drive_profile.yaml` and can be updated without modifying source code.

| Parameter | Simulation Value | Status | Justification & Real-Hardware Action |
| --- | --- | --- | --- |
| Wheel Separation (`track_width`) | `0.32 m` | `SIMULATION_ASSUMPTION` | Proportional to compact warehouse AMR with 87 mm wheels; measure center-to-center on real chassis |
| Wheel Width | `0.032 m` | `SIMULATION_ASSUMPTION` | Typical rubber drive tire for 87 mm wheel |
| Chassis Length | `0.42 m` | `SIMULATION_ASSUMPTION` | Fits Pi + ESP32-S3 + LiDAR + battery + top parcel deck |
| Chassis Width | `0.36 m` | `SIMULATION_ASSUMPTION` | Clears wheel separation with protective bumper |
| Chassis Height | `0.18 m` (body) / `0.26 m` (with LiDAR) | `SIMULATION_ASSUMPTION` | Low center of gravity for sorting parcel tray |
| Ground Clearance | `0.035 m` | `SIMULATION_ASSUMPTION` | Derived from `wheel_radius=0.0435 m` |
| Footprint (Nav2) | `[[0.22, 0.19], [0.22, -0.19], [-0.22, -0.19], [-0.22, 0.19]]` | `SIMULATION_ASSUMPTION` | Includes 10 mm bumper margin |
| Total Robot Mass | `8.5 kg` (chassis `7.5 kg`, wheels `0.25 kg` x2, casters `0.1 kg` x2, sensors `0.3 kg`) | `SIMULATION_ASSUMPTION` | Weigh real robot before hardware tuning |
| Inertia Tensor | Box/cylinder solid analytical formulas in Xacro | `SIMULATION_ASSUMPTION` | Stable Gazebo Harmonic dynamics |
| Passive Casters | 2 low-friction casters (front & rear, `mu1=0.01`, `mu2=0.01`) | `SIMULATION_ASSUMPTION` | Prevents pitch tipping during acceleration/braking |
| Max Linear Velocity | `0.80 m/s` (nominal cruise `0.60 m/s`) | `SIMULATION_ASSUMPTION` | Safe indoor warehouse AMR speed |
| Max Angular Velocity | `1.50 rad/s` | `SIMULATION_ASSUMPTION` | Smooth turning in 1.2–2.0 m aisles |
| Max Linear Acceleration | `0.60 m/s^2` | `SIMULATION_ASSUMPTION` | Prevents wheel slip & parcel shift |
| Max Braking Deceleration | `1.00 m/s^2` (emergency software stop `1.80 m/s^2`) | `SIMULATION_ASSUMPTION` | Measure real stopping distance on warehouse floor |
| Encoder CPR | `1320 CPR` (output shaft) | `SIMULATION_ASSUMPTION` | Must verify encoder ticks/rev on real motor gearbox |
| LiDAR Sim Spec | `360 deg`, `180` rays (or `360` in dev), `0.12 m - 10.0 m`, `8 Hz`, Gaussian noise `sigma=0.015 m` | `SIMULATION_ASSUMPTION` | Lightweight & representative of YDLIDAR X4/G2/T-mini |
| IMU Sim Spec | `50 Hz`, gyro noise `sigma=0.002 rad/s`, accel noise `sigma=0.02 m/s^2` | `SIMULATION_ASSUMPTION` | Representative of MPU6050 |
| Battery Spec | `24.0 V`, `10.0 Ah` (`240 Wh`), idle draw `18 W`, moving draw `45 W`, charge power `120 W` | `SIMULATION_ASSUMPTION` | Configurable discharge rate multiplier for accelerated sim testing |
| Payload Capacity | `10.0 kg` max parcel weight (1 parcel/trip) | `SIMULATION_ASSUMPTION` | Validate chassis & motor torque on real hardware |

## 3. Shared Sim2Real ROS 2 Topic Contract (Per Robot `/robot_XX`)
- `/robot_XX/cmd_vel` (`geometry_msgs/msg/Twist`) — Velocity input
- `/robot_XX/odom/unfiltered` (`nav_msgs/msg/Odometry`) — Wheel encoder odometry
- `/robot_XX/odom` (`nav_msgs/msg/Odometry`) — EKF filtered odometry
- `/robot_XX/scan` (`sensor_msgs/msg/LaserScan`) — 2D LiDAR
- `/robot_XX/imu/data` (`sensor_msgs/msg/Imu`) — IMU data
- `/robot_XX/joint_states` (`sensor_msgs/msg/JointState`) — Wheel joint states
- `/robot_XX/battery_state` (`sensor_msgs/msg/BatteryState`) — Battery telemetry
- `/robot_XX/robot_status` (`amr_interfaces/msg/RobotTelemetry`) — Aggregated AMR state
