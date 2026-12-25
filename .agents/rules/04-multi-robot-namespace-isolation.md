# Rule 04: Multi-Robot Namespace Isolation
- Robot IDs follow `robot_01`, `robot_02`, ..., `robot_NN`, loaded strictly from YAML fleet profiles (`config/fleet/*.yaml`). NEVER hard-code 5 robots in source code.
- Each robot operates in namespace `/robot_XX` with isolated topics (`/robot_XX/cmd_vel`, `/robot_XX/odom`, `/robot_XX/scan`, `/robot_XX/imu/data`, `/robot_XX/battery_state`, `/robot_XX/robot_status`), action servers (`/robot_XX/navigate_to_pose`), and Nav2/EKF/AMCL nodes.
- Shared global resources are limited to `/clock`, `/map`, `/tf`, `/tf_static`, `/fleet/*`, and Open-RMF topics.
