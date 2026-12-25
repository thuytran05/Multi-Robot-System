# Rule 03: ROS 2 Jazzy Standards
- Target Ubuntu 24.04 + ROS 2 Jazzy Jalisco (`rclpy` / `rclcpp`, `ament_cmake` / `ament_python`).
- Every node must honor `use_sim_time` parameter cleanly.
- Specify explicit QoS profiles (e.g., `TRANSIENT_LOCAL` for `/map` and static metadata, `BEST_EFFORT` for high-rate sensor streams when appropriate, `RELIABLE` for commands and fleet states).
- Source code, identifiers, topics, comments, and commit messages MUST be in English.
