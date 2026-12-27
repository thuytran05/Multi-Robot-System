---
description: Core engineering rules and navigation index for warehouse_amr_system (ROS 2 Jazzy, Gazebo Harmonic, Native Nav2 NavFn A* + MPPI).
---

# AGENTS.md — warehouse_amr_system

This repository implements **warehouse_amr_system**, a modular, industrial-oriented Multi-Robot AMR platform built on **Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic + Native Nav2 (`NavFn A*` + `MPPI`) + FastAPI + React/TypeScript** (with Open-RMF archived as optional legacy mode on `phase-7.8.2-rmf-archive` / `ENABLE_RMF=true`).

## 1. Mandatory Project Rules (Always Active)

Full specifications live in `.agents/rules/`. Every change must satisfy all 16 rules:

1. **Project Boundary** (`.agents/rules/01-project-boundary.md`): Only operate inside `/home/thuytran/Multi-Robot-System` and remote `https://github.com/thuytran05/Multi-Robot-System`. Never modify, commit, or push to the legacy repository (`thuytran05/ws`) or reference absolute paths to legacy workspaces.
2. **Architecture Consistency** (`.agents/rules/02-architecture-consistency.md`): Centralized Fleet Management (`amr_fleet_adapter` Nav2-Native mode + `TaskEngine` + `StationResourceManager`, with Open-RMF optional legacy mode) + Distributed Autonomous Navigation (per-robot AMCL, EKF, Nav2 `NavFn A*` + `MPPI`, Straight Reverse Docking, local collision avoidance). Never send raw motor velocities from the central server. Keep core logic warehouse-agnostic and robot-profile-driven.
3. **ROS 2 Jazzy Standards** (`.agents/rules/03-ros2-jazzy-standards.md`): Target ROS 2 Jazzy (`ament_cmake`/`ament_python`), `use_sim_time` configurable, explicit QoS, clean lifecycle/shutdown, English identifiers/code/comments.
4. **Multi-Robot Namespace Isolation** (`.agents/rules/04-multi-robot-namespace-isolation.md`): Robot IDs follow `robot_01`, `robot_02`, ... configured via YAML (never hard-coded to 5). Every robot owns isolated namespace `/robot_XX/*` for topics, services, action servers, Nav2 stack, EKF, AMCL, and robot agent.
5. **TF Consistency** (`.agents/rules/05-tf-consistency.md`): Exactly ONE publisher per TF transform. `map -> <ns>/odom` owned by AMCL; `<ns>/odom -> <ns>/base_footprint` owned by EKF (Gazebo DiffDrive TF disabled when EKF active); `<ns>/base_footprint -> ...` owned by `robot_state_publisher`. Validate with `scripts/validate_tf.py`.
6. **Docker Isolation** (`.agents/rules/06-docker-isolation.md`): Compose project `warehouse_amr_system`, dedicated bridge network `warehouse_amr_net`, dedicated volumes, `ROS_DOMAIN_ID=77` (configurable), ports `18080`/`15173`. NEVER stop/remove other projects' containers/images/networks/volumes, NEVER run `docker system prune` or `docker volume prune`, NEVER modify Docker daemon or host ROS config, NEVER use `--privileged` unnecessarily.
7. **Dependency Management** (`.agents/rules/07-dependency-management.md`): Pin verified APT, Python, and npm versions. Check licenses before adding dependencies. No unpinned `latest` tags for third-party dependencies.
8. **Reuse-First** (`.agents/rules/08-reuse-first.md`): Prefer upstream ROS 2 Jazzy, Nav2, `robot_localization`, and Open-RMF components over custom re-implementations. Reuse vetted patterns from legacy audit (`LEGACY_AUDIT.md`) without copying airport-specific code or Mecanum hardware parameters.
9. **Simulation-First** (`.agents/rules/09-simulation-first.md`): Use Gazebo Harmonic with realistic physics, 2D LiDAR, IMU, encoder odometry, noise, and battery/payload simulation. Ground-truth pose is strictly for evaluation/debug — NEVER as primary localization input.
10. **Sim2Real Compatibility** (`.agents/rules/10-sim2real-compatibility.md`): Keep shared interfaces (`cmd_vel`, `odom`, `scan`, `imu/data`, `joint_states`, `tf`, `battery_state`, `robot_status`) identical between simulation and future real hardware. Mark every assumed robot parameter with `SIMULATION_ASSUMPTION`. Never flash firmware or touch real serial/motor hardware in Phases 0–7.
11. **Robot Safety** (`.agents/rules/11-robot-safety.md`): Implement local collision prevention, velocity command timeout watchdog, disconnect safe-stop policy, Stop Robot and Stop Fleet controls. Explicitly distinguish software stop from hardware E-stop. Never trade safety for throughput.
12. **Testing and Validation** (`.agents/rules/12-testing-and-validation.md`): Every phase requires automated verification (unit, launch, TF, namespace, navigation, traffic, API, E2E) and regression checks before marking PASS. Acceptance criteria must be defined before running benchmarks and never lowered retroactively.
13. **Performance Optimization** (`.agents/rules/13-performance-optimization.md`): Standard operational scope is 5 full-physics Gazebo robots (`standard_5`) + 1 debug robot (`dev_1`) on `warehouse_large` (`36 m × 24 m`, 22 stations) in NVIDIA GPU headless EGL mode (with CPU fallback & attachable GUI). Never launch per-robot RViz or multiple Gazebo GUIs by default, and always stop simulation (`make stop-sim`) after automated tests.
14. **Git Management** (`.agents/rules/14-git-management.md`): Verify `git remote -v` before pushing. Only push to `thuytran05/Multi-Robot-System`. Never force-push or rewrite history. Commit by milestone in English (`feat:`, `fix:`, `test:`, `docs:`, `chore:`). Never commit secrets, `.env`, or `build/install/log`.
15. **Documentation** (`.agents/rules/15-documentation.md`): Maintain a single authoritative Vietnamese `README.md` at the repository root covering architecture, specs, installation, daily usage, Dashboard, testing, troubleshooting, and Sim2Real guidance (no redundant scattered Markdown reports). Every documented command must match an actual verified script/target.
16. **Evidence-Based Reporting** (`.agents/rules/16-evidence-based-reporting.md`): Never fabricate test passes, logs, or benchmarks. Report exact status (`PASS`, `PARTIAL`, `FAIL`, `BLOCKED`), commit SHA, seed, config, and measured metrics.

## 2. Persistent Context & Skills

- **Persistent Context** (`.agents/context/`): Always read `PROJECT_CONTEXT.md`, `PROGRESS.md`, `DECISIONS.md`, and `KNOWN_ISSUES.md` when resuming work, and update them after every milestone.
- **Skills & Workflows** (`.agents/skills/`): Antigravity uses Skills (`.agents/skills/<name>/SKILL.md`) for both domain expertise and reusable slash-command workflows (`/<workflow-name>`, since `.agents/workflows/` is deprecated). See `.agents/skills/` for all 20 domain skills and 20 workflow skills.
- **Templates** (`.agents/templates/`): Standardized templates for plans, test reports, RCA, and handover.
