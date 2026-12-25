# Rule 02: Architecture Consistency
- Follow **Centralized Fleet Management** (Open-RMF schedule, task dispatcher, WMS task manager, fleet adapter) + **Distributed Autonomous Navigation** (per-robot EKF, AMCL, Nav2, local collision monitor, robot agent).
- Central server must NEVER publish direct low-level motor/wheel velocities to robots.
- Keep strict separation across packages: `amr_interfaces`, `amr_description`, `amr_simulation`, `amr_localization`, `amr_navigation`, `amr_bringup`, `amr_robot_agent`, `amr_fleet_adapter`, `amr_task_manager`, `amr_hardware`, `backend`, `frontend`.
- Avoid unnecessary microservices or speculative abstractions.
