# ARCHITECTURE.md — warehouse_amr_system

## 1. Architectural Pattern
**Centralized Fleet Management + Distributed Autonomous Navigation**

```text
+-----------------------------------------------------------------------------+
|                    COMMERCIAL WEB DASHBOARD (React + TS)                    |
|  Overview | Live Map | Robots | Tasks | Traffic | Charging | Analytics | Log|
+----------------------------------+------------------------------------------+
                                   | REST API + WebSocket (Port 15173 -> 18080)
+----------------------------------v------------------------------------------+
|                  FLEET BACKEND SERVER (Python + FastAPI)                    |
|  Fleet State | Task Gateway | Traffic Monitor | Event Log | Storage IFace   |
+----------------------------------+------------------------------------------+
                                   | ROS 2 DDS (ROS_DOMAIN_ID=77, CycloneDDS)
+----------------------------------v------------------------------------------+
|              CENTRAL FLEET MANAGEMENT LAYER (Open-RMF + WMS)                |
|  +-----------------------+  +---------------------+  +-------------------+  |
|  | rmf_traffic_schedule  |  | rmf_task_dispatcher |  | amr_task_manager  |  |
|  | (space-time coord,    |  | (bidding, priority, |  | (WMS sim, seeded  |  |
|  |  negotiation, lanes)  |  |  battery-aware)     |  |  auto/manual gen) |  |
|  +-----------+-----------+  +----------+----------+  +---------+---------+  |
|              +-------------------------+-----------------------+            |
|                                        |                                    |
|                       +----------------v-----------------+                  |
|                       |       amr_fleet_adapter          |                  |
|                       | (Open-RMF EasyFullControl +      |                  |
|                       |  Safety Stop / Fleet Supervisor) |                  |
|                       +----------------+-----------------+                  |
+----------------------------------------+------------------------------------+
                                         | Per-robot namespaced actions/topics
         +-------------------------------+-------------------------------+
         |                               |                               |
+--------v-------------+       +---------v------------+       +----------v-----------+
|   /robot_01 Stack    |       |   /robot_02 Stack    |       |   /robot_NN Stack    |
| - amr_robot_agent    |       | - amr_robot_agent    |  ...  | - amr_robot_agent    |
|   (task FSM, safety  |       |   (task FSM, safety  |       |   (task FSM, safety  |
|    watchdog, batt)   |       |    watchdog, batt)   |       |    watchdog, batt)   |
| - Nav2 (local/global |       | - Nav2               |       | - Nav2               |
|   costmap, collision |       | - AMCL + EKF         |       | - AMCL + EKF         |
|   monitor)           |       | - robot_state_pub    |       | - robot_state_pub    |
| - AMCL (map->odom)   |       +----------------------+       +----------------------+
| - EKF (odom->base)   |
| - robot_state_pub    |
+----------+-----------+
           | Shared Sim2Real Interface:
           | cmd_vel | odom/unfiltered | scan | imu/data | joint_states | battery_state
+----------v------------------------------------------------------------------+
|    EXECUTION BACKEND (Switched via launch arg: mode:=sim | light | real)    |
|  [Gazebo Harmonic Physics]   [Lightweight Sim (Scale)]   [Real HW (Phase 8)]|
|  - DiffDrive, LiDAR, IMU     - Kinematic + sensor sim    - micro-ROS ESP32  |
|  - Payload attachment        - Fast 10-20 robot stress   - YDLIDAR + MPU6050|
+-----------------------------------------------------------------------------+
```

## 2. Multi-Robot Namespace & TF Strategy
- **Global Frames:** `map` (shared pre-built warehouse occupancy grid & RMF coordinate frame).
- **Per-Robot Namespaces:** `/robot_01`, `/robot_02`, ..., `/robot_NN`.
- **Per-Robot Frame Prefixing:**
  - `map` -> `robot_XX/odom` (owned exclusively by `/robot_XX/amcl`)
  - `robot_XX/odom` -> `robot_XX/base_footprint` (owned exclusively by `/robot_XX/ekf_filter_node`; Gazebo DiffDrive `tf_topic` is disabled/remapped away from `/tf`)
  - `robot_XX/base_footprint` -> `robot_XX/base_link` -> `robot_XX/laser_link`, `robot_XX/imu_link`, `robot_XX/left_wheel_link`, `robot_XX/right_wheel_link` (owned exclusively by `/robot_XX/robot_state_publisher`)
- **Single Global `/tf` & `/tf_static` with Prefixed Frames:** Enables RViz2, Open-RMF, and multi-robot visualization to inspect all robots simultaneously on one `map` frame without TF frame collisions, while keeping all topics/actions/services namespaced under `/robot_XX/*`.

## 3. Coordinate Consistency Single Source of Truth
All warehouse coordinates (`20.0 m x 15.0 m`, origin `[0.0, 0.0]` at bottom-left or `[-10.0, -7.5]` centered — we standardize on **origin `(0.0, 0.0)` at bottom-left, X in `[0, 20]`, Y in `[0, 15]`** for crystal-clear positive warehouse coordinates!) are generated/validated from a single master layout specification (`config/warehouse/warehouse_layout.yaml`), which drives:
1. Gazebo SDF world (`warehouse_sorting.sdf`)
2. 2D Occupancy Grid Map (`warehouse_sorting.pgm` + `warehouse_sorting.yaml`)
3. Open-RMF Navigation Graph (`warehouse_nav_graph.yaml` / `.building.yaml`)
4. Station & Charger Registry (`config/warehouse/stations.yaml`)
5. Live Map Dashboard rendering (served dynamically by Backend API from the same map + station config).

## 4. Safety Architecture
- **Velocity Command Watchdog:** Per-robot `amr_robot_agent` enforces zero-velocity stop if `cmd_vel` goes stale (> 0.5 s) or safety stop is active.
- **Local Collision Monitor:** Nav2 Collision Monitor / LiDAR safety zone slows/stops robot before impact.
- **Fleet Supervisor Heartbeat:** If central server heartbeat is lost (> 3.0 s), robot transitions to `SAFE_STOP` / stops accepting new tasks; central server retains the robot's last occupied lane/footprint lock and never assumes the zone is free.
- **Software Stop vs Hardware E-Stop:** `stop_robot` and `stop_fleet` services are explicitly labeled `SOFTWARE_STOP` in API, UI, and documentation; they do not replace SIL/PL-rated physical E-stop relays.
