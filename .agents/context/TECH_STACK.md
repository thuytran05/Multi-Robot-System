# TECH_STACK.md — warehouse_amr_system

## 1. Verified Robotics & Simulation Stack (Locked & Tested 2026-12-25)
- **Container Base OS:** Ubuntu 24.04 LTS (`ros:jazzy`)
- **Middleware:** ROS 2 Jazzy Jalisco + `ros-jazzy-rmw-cyclonedds-cpp 2.2.4` (`config/rmf/cyclonedds.xml`, `ParticipantIndex=none`)
- **Physics Simulator:** Gazebo Harmonic `8.16.0` (`ros-jazzy-ros-gz 1.0.25`)
- **Navigation Stack (Default Phase 7.9+):** Native Nav2 (`ros-jazzy-navigation2 1.3.14`, `ros-jazzy-nav2-bringup 1.3.14`) with **`nav2_navfn_planner::NavfnPlanner` (A\*)** + **`nav2_mppi_controller::MPPIController` (DiffDrive)** + `PrecisionDockingController` (Straight Reverse Docking)
- **Localization:** `ros-jazzy-robot-localization 3.8.4` (EKF) + Nav2 AMCL
- **Open-RMF (Archived Legacy Opt-In Only — `ENABLE_RMF=true` / branch `phase-7.8.2-rmf-archive`):**
  - `ros-jazzy-rmf-dev 0.1.0`
  - `ros-jazzy-rmf-fleet-adapter 2.7.3`
  - `ros-jazzy-rmf-fleet-adapter-python 2.7.3`
  - `ros-jazzy-rmf-traffic-ros2 2.7.3`
  - `ros-jazzy-rmf-task-ros2 2.7.3`
  - `ros-jazzy-rmf-building-map-tools 1.9.4`
  - `ros-jazzy-rmf-demos-tasks 2.4.1`
  - `ros-jazzy-rmf-battery 0.3.1`
  - `ros-jazzy-rmf-visualization 2.3.2`
- **Robot Description:** `ros-jazzy-xacro 2.2.0`, `ros-jazzy-joint-state-publisher 2.4.3`

## 2. Backend & Web Dashboard Stack (Pinned & Verified)
- **Backend:** Python 3.12, `fastapi==0.115.6`, `uvicorn[standard]==0.34.0`, `pydantic==2.10.4`, `httpx==0.28.1`, `websockets==14.1`, `networkx==3.4.2`
- **Storage Interface:** Abstract `StorageBackend` (`FileBackedMemoryStorage` JSONL default; SQLite/PostgreSQL-ready)
- **Frontend:** Node 22 Alpine build -> Nginx `1.27-alpine`, `react 18.3.1`, `typescript 5.7.2`, `vite 6.0.3`, `tailwindcss 3.4.16`, `postcss 8.4.49`, `autoprefixer 10.4.20`, `lucide-react 0.468.0`

## 3. Container & DevOps Stack
- **Docker Compose Project:** `warehouse_amr_system`, bridge network `warehouse_amr_net`, named volumes `warehouse_amr_ros_{build,install,log}`
- **Dev Container:** `.devcontainer/devcontainer.json` (non-privileged, attached to `amr_ros`)
- **Automation & QA:** GNU Make (`Makefile`), `pytest 7.4.4`, `colcon-core 0.21.2`
