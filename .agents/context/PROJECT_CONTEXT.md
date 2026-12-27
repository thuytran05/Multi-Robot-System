# PROJECT_CONTEXT.md — warehouse_amr_system

## 1. Project Identity
- **Project Name:** `warehouse_amr_system`
- **Repository:** `https://github.com/thuytran05/Multi-Robot-System` (branch: `main`)
- **Legacy Reference (Read-Only):** `https://github.com/thuytran05/ws` (commit `69dc9bda633d2ca2221cce5bbb41f7ab131692cf`)
- **Long-Term Goal:** General-purpose, industrial-grade Multi-Robot AMR platform capable of scaling across scenarios and migrating cleanly from Gazebo simulation to real differential-drive (and future Mecanum) robot fleets.
- **First Application Scenario:** Automated Sorting Warehouse — **`warehouse_large` (`36 m × 24 m`, 22 stations: 6 Inbound, 8 Sorting, 3 Chargers on North row `x=8,18,28`, 5 Waiting Bays on South row `x=6,12,18,24,30`)** default operational layout for **5 full-physics Gazebo robots (`standard_5`)** + **1-robot debug profile (`dev_1`)** running **Pure Nav2-Native (`ENABLE_RMF=false`, `NavfnPlanner A*` + `MPPIController`, Straight Reverse Docking)**, with Open-RMF archived on branch `phase-7.8.2-rmf-archive` and opt-in via `ENABLE_RMF=true`.
- **User Documentation:** Consolidated into a single authoritative Vietnamese `README.md` at the repository root (Phase 7.9.1); visual assets in `docs/assets/` and JSON test evidence in `benchmarks/results/`.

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
