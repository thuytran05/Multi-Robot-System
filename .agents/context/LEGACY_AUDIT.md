# LEGACY_AUDIT.md — Read-Only Audit of `thuytran05/ws`

- **Legacy Repository:** `https://github.com/thuytran05/ws`
- **Audited Commit SHA:** `69dc9bda633d2ca2221cce5bbb41f7ab131692cf` (2026-12-25)
- **Audit Method:** Read-only shallow clone into isolated conversation scratch directory. Zero modifications, commits, or pushes made to legacy repo or local `/home/thuytran/ws`.

## 1. Component Classification & License Audit

| Legacy Path | License | Decision | Rationale & Required Changes |
| --- | --- | --- | --- |
| `src/linorobot2/linorobot2_description` | Apache-2.0 | **ADAPT** | Good modular Xacro structure (`diff_drive` controller macro using `gz-sim-diff-drive-system` & `gz-sim-joint-state-publisher-system` for Gazebo Harmonic). Must rebuild cleanly for multi-robot frame prefixing (`robot_XX/`), YAML-driven properties, exact `wheel_radius=0.0435 m`, disabled Gazebo TF (so EKF is sole `odom->base_footprint` owner), and sensor noise. Do NOT reuse legacy Mecanum dimensions. |
| `src/linorobot2/linorobot2_base/config/ekf.yaml` | Apache-2.0 | **ADAPT** | Clean 2D EKF fusion config (`odom0: odom/unfiltered` vx/vy/vyaw + `imu0: imu/data` vyaw). Must parameterize `odom_frame` and `base_link_frame` per robot namespace (`robot_XX/odom`, `robot_XX/base_footprint`), set `use_sim_time`, and restrict differential-drive `odom0_config` (`vy=false` since diff-drive is non-holonomic). |
| `src/linorobot2/linorobot2_gazebo` | Apache-2.0 | **ADAPT** | Useful pattern for `ros_gz_sim` + `ros_gz_bridge` + `command_timeout` watchdog node. Must replace single-robot global topic bridge with namespaced multi-robot spawning, remove depth camera topics not present on our AMR, and replace `turtlebot3_world` with our `20 m x 15 m` automated sorting warehouse. |
| `src/linorobot2/linorobot2_navigation` | Apache-2.0 | **ADAPT** | Reference Nav2 Jazzy YAML structure. Legacy had known issues (`use_sim_time: true` hard-coded in `controller_server`, `amcl.set_initial_pose` disabled, single-robot global frames). Must create clean, parameterized multi-robot Nav2 + AMCL + Collision Monitor configs. |
| `src/linorobot2/linorobot2_bringup` | Apache-2.0 | **ADAPT** | Reference bringup separation between hardware sensors, micro-ROS, and base EKF. Replace with unified `amr_bringup` supporting `mode:=sim|light|real` and configurable N robots. |
| `src/micro-ROS-Agent` & `src/micro_ros_msgs` | Apache-2.0 | **REUSE (Phase 8 Deferred)** | Standard upstream eProsima micro-ROS Agent for Raspberry Pi <-> ESP32-S3 communication. Not needed during Phases 0–7 simulation; documented in `config/hardware_templates/` and `docs/HARDWARE_MIGRATION.md` for Phase 8. |
| `.devcontainer/Dockerfile` & `devcontainer.json` | Project-owned | **REPLACE** | Legacy Dev Container used `--privileged`, `--net=host`, `--pid=host`, `--ipc=host`, `ROS_DOMAIN_ID=0`, and mounted entire `/dev`. Violates host isolation rules! Replace with non-privileged, isolated Compose/DevContainer (`ROS_DOMAIN_ID=77`, bridge network `warehouse_amr_net`). |
| `.agents/` (`rules/`, `context/`, `skills/`, `templates/`) | Project-owned | **ADAPT** | Strong evidence-based reporting (`CONFIRMED` vs `UNVERIFIED`), safety guard discipline, and handover template structure. Adapt into a dedicated multi-robot Open-RMF rule/skill/workflow suite without copying airport-specific content or legacy paths. |
| `src/sllidar_ros2` | BSD | **EXCLUDE** | RPLIDAR driver (Slamtec). Target robot uses **YDLIDAR**, not RPLIDAR. Document YDLIDAR ROS 2 driver template for Phase 8 instead. |
| `src/ros2_astra_camera` | Unclear / `all copyrights reserved` | **EXCLUDE** | RGB-D Astra camera for airport person tracking; incompatible license and not part of warehouse AMR spec. |
| `src/airport_robot_voice` | MIT | **EXCLUDE** | Airport passenger voice assistant — out of scope for industrial warehouse AMR. |
| `src/person_tracking` | Apache-2.0 | **EXCLUDE** | Passenger escort tracking (`yolo26n-pose.pt`) — out of scope for warehouse AMR. |
| `src/teleop_pkg` | `TODO` | **EXCLUDE** | Use standard `ros-jazzy-teleop-twist-keyboard` if manual teleop is ever needed. |
| `kiem_tra_bringup.py`, `voice-test.wav`, `yolo26n-pose.pt` | N/A | **EXCLUDE** | Legacy ad-hoc test artifacts. |

## 2. Key Lessons Learned from Legacy Known Issues
1. **TF & Initial Pose:** Always enable parameterized `set_initial_pose: true` in AMCL for reproducible multi-robot simulation bringup so robots localize immediately at their spawn poses.
2. **EKF vs Gazebo TF:** Explicitly ensure Gazebo `DiffDrive` does NOT publish `/tf` when EKF is running (`publish_tf: true` ONLY on `ekf_filter_node`).
3. **Command Timeout Safety:** Carry forward and strengthen the velocity command timeout watchdog (`0.5 s` active zeroing) inside `amr_robot_agent`.
4. **Hardware Calibration Transparency:** Legacy firmware had verified hardware constants (e.g., battery voltage divider) clearly separated from unverified ones. We enforce the same rigor via `CONFIRMED_SPEC` vs `SIMULATION_ASSUMPTION`.
