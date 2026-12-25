# Rule 08: Reuse-First
- Reuse upstream ROS 2 Jazzy, Nav2, `robot_localization`, and Open-RMF packages instead of rebuilding core localization, path planning, or traffic scheduling from scratch.
- Adapt vetted patterns from `LEGACY_AUDIT.md` (EKF structure, DiffDrive Gazebo plugin pattern, command timeout watchdog) while excluding airport-specific code and Mecanum hardware parameters.
