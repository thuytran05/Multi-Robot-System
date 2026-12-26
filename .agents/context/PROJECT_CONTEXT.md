# PROJECT_CONTEXT.md — warehouse_amr_system

## 1. Project Identity
- **Project Name:** `warehouse_amr_system`
- **Repository:** `https://github.com/thuytran05/Multi-Robot-System` (branch: `main`)
- **Legacy Reference (Read-Only):** `https://github.com/thuytran05/ws` (commit `69dc9bda633d2ca2221cce5bbb41f7ab131692cf`)
- **Long-Term Goal:** General-purpose, industrial-grade Multi-Robot AMR platform capable of scaling across scenarios and migrating cleanly from Gazebo simulation to real differential-drive (and future Mecanum) robot fleets.
- **First Application Scenario:** Automated Sorting Warehouse — **`warehouse_large` (`36 m × 24 m`, 34 stations)** default operational layout for the standard **5-robot** full-physics Gazebo fleet (`standard_5`) plus **1-robot** debug profile (`dev_1`), while retaining `warehouse_sorting` (`20 m × 15 m`) as a secondary layout and keeping the core YAML-configurable for arbitrary N robots.

## 2. Host Development Environment (Verified Read-Only)
- **Machine:** ThinkPad P15 Gen 2
- **OS:** Ubuntu 22.04.5 LTS (Kernel `6.8.0-149-generic`)
- **CPU:** Intel Core i7-11850H (8 cores / 16 threads @ 2.50 GHz)
- **RAM:** 31 GiB total (~25 GiB available)
- **GPU:** NVIDIA RTX A3000 Laptop GPU (6144 MiB VRAM, driver `580.196.07`, NVIDIA Container Toolkit / CDI available)
- **Disk:** 246 GiB root partition, 146 GiB free
- **Docker:** Engine `29.1.3`, Compose `2.40.3`
- **Co-existing Host Workloads (STRICT ISOLATION REQUIRED):**
  - `airport_guide_backend` (Up, ROS 2 Jazzy, `ROS_DOMAIN_ID=44`, port `8000`)
  - `airport_guide_frontend` (Up, port `5173`)
  - Host ROS 2 Humble sourced in shell (default `ROS_DOMAIN_ID=0`)
  - `thirsty_ishizaka`, `stoic_wilson` (Exited)

## 3. Isolation Parameters for `warehouse_amr_system`
- **Docker Compose Project Name:** `warehouse_amr_system`
- **Docker Network:** Dedicated bridge `warehouse_amr_net` (never `--network=host`)
- **ROS_DOMAIN_ID:** `77` (configurable in `.env`, avoids `0` and `44`)
- **RMW:** `rmw_cyclonedds_cpp` (isolated inside Docker bridge network)
- **Exposed Host Ports:** Backend API/WS `18080`, Frontend Dashboard `15173` (avoids `8000`, `5173`)
- **Privilege Policy:** Non-privileged containers; no host `/dev` mount; no legacy workspace mounts.

## 4. Antigravity Customization Mechanism
- Verified via `agy-customizations` and `migrate-workflows` built-in docs:
  - **Root Rules:** `AGENTS.md` (always-on, < 24 KB) + `.agents/rules/*.md` (16 structured rules).
  - **Skills & Reusable Workflows:** `.agents/skills/<name>/SKILL.md` (Antigravity deprecated `.agents/workflows/` in favor of Skills, which support both `/<name>` slash-command invocation and automatic semantic discovery).
  - **Context & Templates:** `.agents/context/` (12 persistent files) and `.agents/templates/` (4 templates).

## 5. Current Status Pointer
- See [PROGRESS.md](./PROGRESS.md), [TEST_STATUS.md](./TEST_STATUS.md), [DECISIONS.md](./DECISIONS.md), and [KNOWN_ISSUES.md](./KNOWN_ISSUES.md).
