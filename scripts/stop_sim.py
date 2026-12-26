#!/usr/bin/env python3
"""Cleanly terminate all simulation / ROS 2 processes inside warehouse_amr_ros without killing PID 1 or self."""

from __future__ import annotations

import os
import signal
import time

import psutil

TARGET_PATTERNS = (
    "warehouse_system.launch.py",
    "gz sim",
    "parameter_bridge",
    "controller_server",
    "planner_server",
    "smoother_server",
    "behavior_server",
    "bt_navigator",
    "velocity_smoother",
    "lifecycle_manager",
    "map_server",
    "amcl",
    "ekf_node",
    "robot_state_publisher",
    "rmf_traffic",
    "rmf_task",
    "mutex_group_supervisor",
    "fleet_adapter_node",
    "robot_agent_node",
    "wms_task_node",
    "lightweight_fleet_sim",
    "pedestrian_controller_node",
)


def matching_procs() -> list[psutil.Process]:
    my_pid = os.getpid()
    parent_pid = os.getppid()
    found: list[psutil.Process] = []
    for p in psutil.process_iter(["pid", "cmdline"]):
        try:
            pid = p.info["pid"]
            if pid in (1, my_pid, parent_pid):
                continue
            cmd = " ".join(p.info["cmdline"] or [])
            if any(pat in cmd for pat in TARGET_PATTERNS):
                found.append(p)
        except (psutil.NoSuchProcess, psutil.AccessDenied):
            continue
    return found


def main() -> None:
    procs = matching_procs()
    if not procs:
        return
    for p in procs:
        try:
            p.send_signal(signal.SIGINT)
        except (psutil.NoSuchProcess, psutil.AccessDenied):
            pass
    psutil.wait_procs(procs, timeout=3.0)

    rem = matching_procs()
    for p in rem:
        try:
            p.terminate()
        except (psutil.NoSuchProcess, psutil.AccessDenied):
            pass
    psutil.wait_procs(rem, timeout=2.0)

    rem = matching_procs()
    for p in rem:
        try:
            p.kill()
        except (psutil.NoSuchProcess, psutil.AccessDenied):
            pass
    # Remove stale Open-RMF schedule persistence file so subsequent profiles start clean
    for pth in (
        "/workspace/.rmf_schedule_node.yaml",
        "/home/amr/.rmf_schedule_node.yaml",
        "/home/amr/.ros/.rmf_schedule_node.yaml",
        "/root/.ros/.rmf_schedule_node.yaml",
    ):
        try:
            if os.path.exists(pth):
                os.remove(pth)
        except OSError:
            pass
    time.sleep(0.5)


if __name__ == "__main__":
    main()
