"""
Decoupled 1 Hz System & Project Resource Monitor (`backend/app/resource_monitor.py`).

Phase 7.5 + Phase 7.6 P0 Architecture:
  - Runs on its own dedicated 1 Hz background daemon thread (NEVER invoked per WebSocket frame
    or REST request).
  - Strictly distinguishes:
      * Host-wide metrics (`host_cpu_pct`, `host_ram_pct`, `host_ram_used_gb`, `host_ram_total_gb`)
      * Docker project metrics (`project_cpu_pct`, `be_cpu_pct`, `ros_cpu_pct`, `project_ram_gb`)
        from real Linux cgroup v2 counters (`amr_backend` + `amr_ros`).
      * NVIDIA GPU metrics (`gpu_util_pct`, `gpu_vram_used_mib`, `gpu_vram_total_mib`) from
        `amr_ros`'s cached 0.5 Hz sampler (or `None` -> UI displays `N/A`).
      * Gazebo RTF (`gazebo_rtf`) computed via monotonic elapsed time.
  - Phase 7.6 P0 Fix (Zero False 0% / 100% Sampling-Beat Spikes):
      * Backend CPU delta uses backend's own `time.monotonic()` interval.
      * ROS container CPU delta uses ROS's OWN `sample_mono_s` timestamp captured at the exact
        instant `/sys/fs/cgroup/cpu.stat` was read inside `amr_ros`.
      * Duplicate/unchanged ROS samples (when `sample_seq` / `sample_mono_s` has not advanced yet)
        NEVER produce `d_ros = 0` or double-counted spikes on the next tick!
      * Counter resets (container/process restart detected via `pid` change or `ros_usec < prev`)
        cleanly re-baseline without emitting false spikes.
      * Stopped simulation (`simulation_live = False` or stale ROS sample > 5s) sets
        `ros_cpu_pct = None` and explicitly exposes `simulation_live = False`.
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
    """Bounded 1 Hz resource sampler with per-source monotonic deltas and 5m/15m/30m history."""

    ROS_HOLD_MAX_AGE_S = 3.5
    ROS_STALE_CUTOFF_S = 5.0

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

        # Independent monotonic state for backend container
        self._prev_be_mono: float = 0.0
        self._prev_be_usec: int | None = None

        # Independent monotonic state for ROS container (keyed by ROS's OWN timestamps!)
        self._prev_ros_mono: float | None = None
        self._prev_ros_usec: int | None = None
        self._prev_ros_seq: int | None = None
        self._prev_ros_pid: int | None = None
        self._last_ros_rx_be_mono: float = 0.0
        self._last_valid_ros_cpu_pct: float | None = None

        # Independent monotonic state for Gazebo RTF
        self._prev_sim_s: float | None = None
        self._prev_sim_be_mono: float = 0.0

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
            t0 = time.monotonic()
            self._stop.wait(self._interval_s)
            if self._stop.is_set():
                break
            try:
                self._sample_once()
            except Exception:
                pass
            _ = t0

    def _compute_ros_cpu(
        self,
        sim_live: bool,
        rcm: dict[str, Any],
        now_be_mono: float,
    ) -> float | None:
        """
        Compute ROS container CPU% strictly from ROS's own monotonic timestamp delta.
        Never produces false 0% on duplicate sample reads or false 100% spikes on beat alignment.
        """
        if not sim_live:
            self._prev_ros_mono = None
            self._prev_ros_usec = None
            self._prev_ros_seq = None
            self._prev_ros_pid = None
            self._last_valid_ros_cpu_pct = None
            return None

        ros_usec = rcm.get("cpu_usage_usec")
        if ros_usec is None:
            return None
        ros_usec = int(ros_usec)

        ros_mono_raw = rcm.get("sample_mono_s")
        if ros_mono_raw is None:
            # Backward-compatible fallback for tests/callers passing only wall_ts
            ros_mono_raw = rcm.get("wall_ts")
        ros_mono = float(ros_mono_raw) if ros_mono_raw is not None else None
        ros_seq = rcm.get("sample_seq")
        ros_pid = rcm.get("pid")

        # Detect container / fleet_adapter restart or cgroup counter reset
        pid_changed = ros_pid is not None and self._prev_ros_pid is not None and int(ros_pid) != self._prev_ros_pid
        counter_reset = self._prev_ros_usec is not None and ros_usec < self._prev_ros_usec
        mono_reset = ros_mono is not None and self._prev_ros_mono is not None and ros_mono < self._prev_ros_mono

        if pid_changed or counter_reset or mono_reset:
            self._prev_ros_usec = ros_usec
            self._prev_ros_mono = ros_mono
            self._prev_ros_seq = int(ros_seq) if ros_seq is not None else None
            self._prev_ros_pid = int(ros_pid) if ros_pid is not None else None
            self._last_ros_rx_be_mono = now_be_mono
            return self._last_valid_ros_cpu_pct

        # Detect whether this is a genuinely NEW ROS sample
        is_duplicate = False
        if ros_seq is not None and self._prev_ros_seq is not None:
            is_duplicate = int(ros_seq) == self._prev_ros_seq
        elif ros_mono is not None and self._prev_ros_mono is not None:
            is_duplicate = abs(ros_mono - self._prev_ros_mono) < 1e-6

        if is_duplicate:
            age_s = now_be_mono - self._last_ros_rx_be_mono
            if age_s <= self.ROS_HOLD_MAX_AGE_S:
                return self._last_valid_ros_cpu_pct
            if age_s > self.ROS_STALE_CUTOFF_S:
                self._last_valid_ros_cpu_pct = None
            return self._last_valid_ros_cpu_pct

        # First sample ever -> establish baseline cleanly without spike
        if self._prev_ros_usec is None or self._prev_ros_mono is None or ros_mono is None:
            self._prev_ros_usec = ros_usec
            self._prev_ros_mono = ros_mono if ros_mono is not None else now_be_mono
            self._prev_ros_seq = int(ros_seq) if ros_seq is not None else None
            self._prev_ros_pid = int(ros_pid) if ros_pid is not None else None
            self._last_ros_rx_be_mono = now_be_mono
            return self._last_valid_ros_cpu_pct

        ros_dt = ros_mono - self._prev_ros_mono
        if ros_dt < 0.20:
            # Too short an interval to divide safely; hold previous valid reading
            return self._last_valid_ros_cpu_pct

        d_ros = max(0, ros_usec - self._prev_ros_usec)
        ros_cpu_pct = round(min(100.0, (d_ros / (ros_dt * 1e6 * self._n_cpus)) * 100.0), 1)

        self._prev_ros_usec = ros_usec
        self._prev_ros_mono = ros_mono
        self._prev_ros_seq = int(ros_seq) if ros_seq is not None else None
        self._prev_ros_pid = int(ros_pid) if ros_pid is not None else None
        self._last_ros_rx_be_mono = now_be_mono
        self._last_valid_ros_cpu_pct = ros_cpu_pct
        return ros_cpu_pct

    def _sample_once(self) -> None:
        now_wall = time.time()
        now_mono = time.monotonic()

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

        # 1. Backend container CPU% (strictly using backend monotonic delta)
        be_dt = (now_mono - self._prev_be_mono) if self._prev_be_mono > 0 else 0.0
        be_cpu_pct: float | None = None
        if be_dt >= 0.25 and be_usec is not None and self._prev_be_usec is not None and be_usec >= self._prev_be_usec:
            d_be = be_usec - self._prev_be_usec
            be_cpu_pct = round(min(100.0, (d_be / (be_dt * 1e6 * self._n_cpus)) * 100.0), 1)

        # 2. ROS container CPU% (strictly using ROS's own monotonic timestamp delta)
        ros_cpu_pct = self._compute_ros_cpu(sim_live, rcm, now_mono)

        # 3. Combined Docker Project CPU%
        project_cpu: float | None = None
        if sim_live:
            if be_cpu_pct is not None and ros_cpu_pct is not None:
                project_cpu = round(min(100.0, be_cpu_pct + ros_cpu_pct), 1)
            elif ros_cpu_pct is not None:
                project_cpu = ros_cpu_pct
            elif be_cpu_pct is not None:
                # ROS baseline still warming up on very first tick: do NOT publish misleading 0.2% drop!
                project_cpu = None
        else:
            # Simulation stopped: show backend-only container CPU (or None if not yet baselined)
            project_cpu = be_cpu_pct

        # 4. Project RAM (GB and % of host total RAM)
        ros_ram = rcm.get("ram_bytes") if sim_live else None
        project_ram_gb: float | None = None
        project_ram_pct: float | None = None
        if be_ram is not None:
            total_proj_bytes = be_ram + (int(ros_ram) if ros_ram is not None else 0)
            project_ram_gb = round(total_proj_bytes / (1024 ** 3), 2)
            if vm.total > 0:
                project_ram_pct = round((total_proj_bytes / vm.total) * 100.0, 1)

        # 5. NVIDIA GPU metrics (only when reported by ROS container; else None -> N/A)
        gpu_util = rcm.get("gpu_util_pct") if sim_live else None
        gpu_vram_used = rcm.get("gpu_vram_used_mib") if sim_live else None
        gpu_vram_total = rcm.get("gpu_vram_total_mib") if sim_live else None
        gpu_vram_pct: float | None = None
        if gpu_vram_used is not None and gpu_vram_total and gpu_vram_total > 0:
            gpu_vram_pct = round((float(gpu_vram_used) / float(gpu_vram_total)) * 100.0, 1)

        # 6. Gazebo Real-Time Factor (RTF) using monotonic elapsed time
        gazebo_rtf: float | None = None
        if sim_live and sim_time_s is not None:
            sim_f = float(sim_time_s)
            if self._prev_sim_s is not None and self._prev_sim_be_mono > 0:
                dt_sim_wall = now_mono - self._prev_sim_be_mono
                d_sim = sim_f - self._prev_sim_s
                if dt_sim_wall >= 0.25 and 0.0 <= d_sim <= dt_sim_wall * 3.0:
                    gazebo_rtf = round(d_sim / dt_sim_wall, 3)
            self._prev_sim_s = sim_f
            self._prev_sim_be_mono = now_mono
        else:
            self._prev_sim_s = None
            self._prev_sim_be_mono = 0.0

        sample = {
            "ts": round(now_wall, 3),
            "simulation_live": sim_live,
            "host_cpu_pct": host_cpu,
            "project_cpu_pct": project_cpu,
            "be_cpu_pct": be_cpu_pct,
            "ros_cpu_pct": ros_cpu_pct,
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
            self._prev_be_mono = now_mono
            self._prev_be_usec = be_usec

    def get_summary(self) -> dict[str, Any]:
        """Cached O(1) summary for 10 Hz WebSocket frames (zero syscalls!)."""
        with self._lock:
            if not self._history:
                return {
                    "cpu_pct": 0.0,
                    "ram_pct": 0.0,
                    "ram_used_gb": 0.0,
                    "ram_total_gb": 0.0,
                    "simulation_live": False,
                    "host_cpu_10s_pct": None,
                    "project_cpu_10s_pct": None,
                    "be_cpu_current_pct": None,
                    "ros_cpu_current_pct": None,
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
            # Detailed separated metrics (10s rolling avg + raw current & 5m peak)
            "simulation_live": bool(latest.get("simulation_live", False)),
            "host_cpu_current_pct": latest["host_cpu_pct"],
            "host_cpu_10s_pct": _avg_or_none([s["host_cpu_pct"] for s in tail10]),
            "host_cpu_peak_pct": _max_or_none([s["host_cpu_pct"] for s in tail300]),
            "project_cpu_current_pct": latest["project_cpu_pct"],
            "project_cpu_10s_pct": _avg_or_none([s["project_cpu_pct"] for s in tail10]),
            "project_cpu_peak_pct": _max_or_none([s["project_cpu_pct"] for s in tail300]),
            "be_cpu_current_pct": latest.get("be_cpu_pct"),
            "ros_cpu_current_pct": latest.get("ros_cpu_pct"),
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
                peak_pt = max(
                    chunk,
                    key=lambda c: (c["host_cpu_pct"] or 0.0, c["project_cpu_pct"] or 0.0),
                )
                downsampled.append(peak_pt)
            if downsampled[-1] is not pts[-1]:
                downsampled.append(pts[-1])
            pts = downsampled

        return {
            "window_min": w_min,
            "summary": summary,
            "stats": stats,
            "history": pts,
        }
