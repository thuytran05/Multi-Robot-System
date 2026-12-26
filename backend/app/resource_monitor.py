"""
Decoupled 1 Hz System & Project Resource Monitor (`backend/app/resource_monitor.py`).

Phase 7.5 P1 Architecture:
  - Runs on its own dedicated 1 Hz background daemon thread (NEVER invoked per WebSocket frame
    or REST request).
  - Strictly distinguishes:
      * Host-wide metrics (`host_cpu_pct`, `host_ram_pct`, `host_ram_used_gb`, `host_ram_total_gb`)
      * Docker project metrics (`project_cpu_pct`, `project_ram_gb`, `project_ram_pct`) from
        real Linux cgroup v2 counters (`amr_backend` + `amr_ros`), NEVER pretending host CPU
        is project-only CPU!
      * NVIDIA GPU metrics (`gpu_util_pct`, `gpu_vram_used_mib`, `gpu_vram_total_mib`) from
        `amr_ros`'s cached 0.5 Hz sampler (or `None` -> UI displays `N/A`).
      * Gazebo RTF (`gazebo_rtf`) computed from `delta(sim_time_s) / delta(wall_time_s)`.
  - Stores up to 30 minutes (1800 samples at 1 Hz) in a fixed-size bounded `deque` (no RAM growth).
  - Provides both 10-second rolling averages (for stable dashboard display) AND raw peaks
    (never hiding CPU spikes!).
"""

from __future__ import annotations

from collections import deque
import os
import threading
import time
from typing import Any, Callable

import psutil


def _read_self_cgroup_v2() -> tuple[int | None, int | None]:
    """Read this container's own cgroup v2 (cpu_usage_usec, memory_current_bytes)."""
    cpu_usec: int | None = None
    ram_bytes: int | None = None
    try:
        with open("/sys/fs/cgroup/cpu.stat", "r", encoding="utf-8") as f:
            for ln in f:
                if ln.startswith("usage_usec "):
                    cpu_usec = int(ln.split()[1])
                    break
    except Exception:
        cpu_usec = None
    try:
        with open("/sys/fs/cgroup/memory.current", "r", encoding="utf-8") as f:
            ram_bytes = int(f.read().strip())
    except Exception:
        ram_bytes = None
    return cpu_usec, ram_bytes


def _avg_or_none(vals: list[float | None]) -> float | None:
    clean = [v for v in vals if v is not None]
    return round(sum(clean) / len(clean), 1) if clean else None


def _max_or_none(vals: list[float | None]) -> float | None:
    clean = [v for v in vals if v is not None]
    return round(max(clean), 1) if clean else None


class SystemResourceMonitor:
    """Bounded 1 Hz resource sampler with rolling-10s averages and 5m/15m/30m trend history."""

    def __init__(
        self,
        get_ros_metrics_fn: Callable[[], dict[str, Any]],
        max_samples: int = 1800,
        interval_s: float = 1.0,
    ) -> None:
        self._get_ros_metrics = get_ros_metrics_fn
        self._interval_s = interval_s
        self._n_cpus = max(1, psutil.cpu_count(logical=True) or os.cpu_count() or 1)
        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

        self._history: deque[dict[str, Any]] = deque(maxlen=max_samples)
        self._prev_wall: float = 0.0
        self._prev_be_usec: int | None = None
        self._prev_ros_usec: int | None = None
        self._prev_sim_s: float | None = None

        # Prime psutil once and take an initial synchronous sample so API never starts empty
        psutil.cpu_percent(interval=None)
        self._sample_once()

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, name="resource_monitor_1hz", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=2.0)

    def _loop(self) -> None:
        while not self._stop.is_set():
            self._stop.wait(self._interval_s)
            if self._stop.is_set():
                break
            try:
                self._sample_once()
            except Exception:
                pass

    def _sample_once(self) -> None:
        now_wall = time.time()
        dt = (now_wall - self._prev_wall) if self._prev_wall > 0 else 0.0

        host_cpu = round(float(psutil.cpu_percent(interval=None)), 1)
        vm = psutil.virtual_memory()
        host_ram_pct = round(float(vm.percent), 1)
        host_ram_used_gb = round(vm.used / (1024 ** 3), 2)
        host_ram_total_gb = round(vm.total / (1024 ** 3), 2)

        be_usec, be_ram = _read_self_cgroup_v2()
        ros_info = self._get_ros_metrics() or {}
        sim_live = bool(ros_info.get("simulation_live", False))
        sim_time_s = ros_info.get("sim_time_s")
        rcm = ros_info.get("ros_container_metrics") or {}

        ros_usec = rcm.get("cpu_usage_usec") if sim_live else None
        ros_ram = rcm.get("ram_bytes") if sim_live else None

        # Project CPU% (sum of backend + ROS container cgroup deltas normalized to host logical CPUs)
        project_cpu: float | None = None
        if dt >= 0.25 and be_usec is not None and self._prev_be_usec is not None:
            d_be = max(0, be_usec - self._prev_be_usec)
            d_ros = 0
            if ros_usec is not None and self._prev_ros_usec is not None:
                d_ros = max(0, ros_usec - self._prev_ros_usec)
            project_cpu = round(min(100.0, ((d_be + d_ros) / (dt * 1e6 * self._n_cpus)) * 100.0), 1)

        # Project RAM (GB and % of host total RAM)
        project_ram_gb: float | None = None
        project_ram_pct: float | None = None
        if be_ram is not None:
            total_proj_bytes = be_ram + (int(ros_ram) if ros_ram is not None else 0)
            project_ram_gb = round(total_proj_bytes / (1024 ** 3), 2)
            if vm.total > 0:
                project_ram_pct = round((total_proj_bytes / vm.total) * 100.0, 1)

        # NVIDIA GPU metrics (only when reported by ROS container; else None -> N/A)
        gpu_util = rcm.get("gpu_util_pct") if sim_live else None
        gpu_vram_used = rcm.get("gpu_vram_used_mib") if sim_live else None
        gpu_vram_total = rcm.get("gpu_vram_total_mib") if sim_live else None
        gpu_vram_pct: float | None = None
        if gpu_vram_used is not None and gpu_vram_total and gpu_vram_total > 0:
            gpu_vram_pct = round((float(gpu_vram_used) / float(gpu_vram_total)) * 100.0, 1)

        # Gazebo Real-Time Factor (RTF)
        gazebo_rtf: float | None = None
        if sim_live and sim_time_s is not None and self._prev_sim_s is not None and dt >= 0.25:
            d_sim = float(sim_time_s) - self._prev_sim_s
            if 0.0 <= d_sim <= dt * 3.0:
                gazebo_rtf = round(d_sim / dt, 3)

        sample = {
            "ts": round(now_wall, 3),
            "host_cpu_pct": host_cpu,
            "project_cpu_pct": project_cpu,
            "host_ram_pct": host_ram_pct,
            "host_ram_used_gb": host_ram_used_gb,
            "host_ram_total_gb": host_ram_total_gb,
            "project_ram_gb": project_ram_gb,
            "project_ram_pct": project_ram_pct,
            "gpu_util_pct": round(float(gpu_util), 1) if gpu_util is not None else None,
            "gpu_vram_used_mib": round(float(gpu_vram_used), 1) if gpu_vram_used is not None else None,
            "gpu_vram_total_mib": round(float(gpu_vram_total), 1) if gpu_vram_total is not None else None,
            "gpu_vram_pct": gpu_vram_pct,
            "gazebo_rtf": gazebo_rtf,
        }

        with self._lock:
            self._history.append(sample)
            self._prev_wall = now_wall
            self._prev_be_usec = be_usec
            self._prev_ros_usec = ros_usec if sim_live else None
            self._prev_sim_s = float(sim_time_s) if (sim_live and sim_time_s is not None) else None

    def get_summary(self) -> dict[str, Any]:
        """Cached O(1) summary for 10 Hz WebSocket frames (zero syscalls!)."""
        with self._lock:
            if not self._history:
                return {
                    "cpu_pct": 0.0,
                    "ram_pct": 0.0,
                    "ram_used_gb": 0.0,
                    "ram_total_gb": 0.0,
                    "host_cpu_10s_pct": None,
                    "project_cpu_10s_pct": None,
                    "host_ram_10s_pct": None,
                    "project_ram_gb": None,
                    "gpu_util_10s_pct": None,
                    "gpu_vram_used_mib": None,
                    "gpu_vram_total_mib": None,
                    "gazebo_rtf": None,
                    "host_cpu_peak_pct": None,
                    "project_cpu_peak_pct": None,
                }
            latest = self._history[-1]
            tail10 = list(self._history)[-10:]
            tail300 = list(self._history)[-300:]

        return {
            # Legacy keys preserved for API compatibility (populated from 10s rolling avg)
            "cpu_pct": _avg_or_none([s["host_cpu_pct"] for s in tail10]) or latest["host_cpu_pct"],
            "ram_pct": _avg_or_none([s["host_ram_pct"] for s in tail10]) or latest["host_ram_pct"],
            "ram_used_gb": latest["host_ram_used_gb"],
            "ram_total_gb": latest["host_ram_total_gb"],
            # Detailed Phase 7.5 separated metrics (10s rolling avg + raw current & 5m peak)
            "host_cpu_current_pct": latest["host_cpu_pct"],
            "host_cpu_10s_pct": _avg_or_none([s["host_cpu_pct"] for s in tail10]),
            "host_cpu_peak_pct": _max_or_none([s["host_cpu_pct"] for s in tail300]),
            "project_cpu_current_pct": latest["project_cpu_pct"],
            "project_cpu_10s_pct": _avg_or_none([s["project_cpu_pct"] for s in tail10]),
            "project_cpu_peak_pct": _max_or_none([s["project_cpu_pct"] for s in tail300]),
            "host_ram_10s_pct": _avg_or_none([s["host_ram_pct"] for s in tail10]),
            "project_ram_gb": latest["project_ram_gb"],
            "project_ram_pct": latest["project_ram_pct"],
            "gpu_util_current_pct": latest["gpu_util_pct"],
            "gpu_util_10s_pct": _avg_or_none([s["gpu_util_pct"] for s in tail10]),
            "gpu_util_peak_pct": _max_or_none([s["gpu_util_pct"] for s in tail300]),
            "gpu_vram_used_mib": latest["gpu_vram_used_mib"],
            "gpu_vram_total_mib": latest["gpu_vram_total_mib"],
            "gpu_vram_pct": latest["gpu_vram_pct"],
            "gazebo_rtf": latest["gazebo_rtf"],
            "sample_count": len(tail300),
            "last_sample_ts": latest["ts"],
        }

    def get_window_report(self, window_min: int = 5) -> dict[str, Any]:
        """Return bounded history and exact avg/peak stats over 5m, 15m, or 30m window."""
        w_min = 30 if window_min >= 30 else (15 if window_min >= 15 else 5)
        cutoff = time.time() - w_min * 60.0
        with self._lock:
            pts = [s for s in self._history if s["ts"] >= cutoff]

        summary = self.get_summary()
        stats = {
            "window_min": w_min,
            "samples": len(pts),
            "host_cpu_avg": _avg_or_none([p["host_cpu_pct"] for p in pts]),
            "host_cpu_peak": _max_or_none([p["host_cpu_pct"] for p in pts]),
            "project_cpu_avg": _avg_or_none([p["project_cpu_pct"] for p in pts]),
            "project_cpu_peak": _max_or_none([p["project_cpu_pct"] for p in pts]),
            "host_ram_avg": _avg_or_none([p["host_ram_pct"] for p in pts]),
            "host_ram_peak": _max_or_none([p["host_ram_pct"] for p in pts]),
            "gpu_util_avg": _avg_or_none([p["gpu_util_pct"] for p in pts]),
            "gpu_util_peak": _max_or_none([p["gpu_util_pct"] for p in pts]),
        }

        # Keep response compact while preserving peak spikes for 15m/30m windows
        if len(pts) > 360:
            step = max(2, len(pts) // 300)
            downsampled: list[dict[str, Any]] = []
            for i in range(0, len(pts), step):
                chunk = pts[i : i + step]
                # Preserve exact peak CPU/GPU in each bucket so spikes are NEVER hidden!
                peak_pt = max(chunk, key=lambda c: c["host_cpu_pct"] or 0.0)
                downsampled.append({
                    **peak_pt,
                    "host_cpu_pct": _max_or_none([c["host_cpu_pct"] for c in chunk]),
                    "project_cpu_pct": _max_or_none([c["project_cpu_pct"] for c in chunk]),
                    "gpu_util_pct": _max_or_none([c["gpu_util_pct"] for c in chunk]),
                })
            pts = downsampled

        return {
            "window_min": w_min,
            "summary": summary,
            "stats": stats,
            "history": pts,
        }
