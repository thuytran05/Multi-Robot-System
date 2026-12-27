"""
Precision Straight-Axis Docking & Station Orientation Controller (`amr_robot_agent`).

Phase 7.8.2 P0 — Straight Reverse Docking:
  1. Global Navigation brings robot to `approach_pose` outside the bay (loose orientation).
  2. Open-apron centerline capture (`PRE_DOCKING`): if lateral cross-track error `|cross| > 0.065m`,
     robot smoothly moves onto the bay centerline in open space OUTSIDE the bay before reversing.
  3. Pure axis alignment (`ALIGNING`): rotates cleanly to exact `dock_yaw` (`<= 3.0 deg`) in open space.
  4. Straight-axis reverse entry (`DOCKING`): backs STRAIGHT along `dock_yaw` at low speed using
     Stanley cross-track + heading micro-correction strictly capped at `+-4.5 deg` (NO diagonal backing!).
  5. Mid-reverse excursion guard: if `|cross| > 0.13m` or `|yaw_err| > 9.0 deg` during reverse,
     stops immediately, pulls forward to safe pre-docking apron (`along >= 0.78m`), re-aligns,
     and retries straight entry (bounded by `MAX_RETRIES = 2` -> `DOCKING_FAILED`).
  6. Records full reverse-trajectory metrics (`max_reverse_cross_track_m`, `max_reverse_yaw_err_deg`)
     and enforces strict multi-condition verification (`pos`, `yaw`, `|v|`, `|w|`, `footprint`, `obstacle`)
     before confirming `DOCKED`.
  7. Hardware-extensible `DockingSensorInterface` ready for Phases 8-9 (AprilTag, contact, charger, lift).
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass
import math
from pathlib import Path
from typing import Any

import yaml


def wrap_angle(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


@dataclass
class StationDockingSpec:
    station_id: str
    station_type: str  # inbound | sorting | charger | waiting
    dock_x: float
    dock_y: float
    dock_yaw: float
    approach_x: float
    approach_y: float
    approach_yaw: float
    approach_direction: str = ""
    departure_direction: str = ""
    entry_mode: str = "reverse_in"  # reverse_in | forward_in
    position_tolerance_m: float = 0.08
    angular_tolerance_deg: float = 4.5
    docking_speed_mps: float = 0.14
    undocking_speed_mps: float = 0.28

    @property
    def angular_tolerance_rad(self) -> float:
        return math.radians(self.angular_tolerance_deg)

    def to_dict(self) -> dict[str, Any]:
        return {
            "station_id": self.station_id,
            "station_type": self.station_type,
            "docking_pose": [round(self.dock_x, 3), round(self.dock_y, 3), round(self.dock_yaw, 4)],
            "approach_pose": [round(self.approach_x, 3), round(self.approach_y, 3), round(self.approach_yaw, 4)],
            "approach_direction": self.approach_direction,
            "departure_direction": self.departure_direction,
            "entry_mode": self.entry_mode,
            "position_tolerance_m": self.position_tolerance_m,
            "angular_tolerance_deg": self.angular_tolerance_deg,
            "docking_speed_mps": self.docking_speed_mps,
        }


def load_station_docking_specs(layout_yaml_path: str | Path) -> dict[str, StationDockingSpec]:
    """Load unified station docking specs from warehouse layout YAML."""
    p = Path(layout_yaml_path)
    if not p.exists():
        return {}
    with p.open("r", encoding="utf-8") as f:
        layout = yaml.safe_load(f) or {}

    defaults = layout.get("docking_defaults", {})
    specs: dict[str, StationDockingSpec] = {}
    for st in layout.get("stations", []):
        sid = str(st["id"])
        stype = str(st.get("type", "waiting"))
        ddef = defaults.get(stype, {})
        dx = float(st["x"])
        dy = float(st["y"])
        dyaw = float(st.get("yaw", 0.0))
        dp = st.get("docking_pose", [dx, dy, dyaw])
        dock_x, dock_y = float(dp[0]), float(dp[1])
        dock_yaw = float(dp[2]) if len(dp) >= 3 else dyaw

        off_m = float(ddef.get("approach_offset_m", 0.95))
        default_app = [dock_x + off_m * math.cos(dock_yaw), dock_y + off_m * math.sin(dock_yaw), dock_yaw]
        ap = st.get("approach_pose", default_app)
        app_x, app_y = float(ap[0]), float(ap[1])
        app_yaw = float(ap[2]) if len(ap) >= 3 else dock_yaw

        specs[sid] = StationDockingSpec(
            station_id=sid,
            station_type=stype,
            dock_x=dock_x,
            dock_y=dock_y,
            dock_yaw=dock_yaw,
            approach_x=app_x,
            approach_y=app_y,
            approach_yaw=app_yaw,
            approach_direction=str(st.get("approach_direction", ddef.get("approach_direction", ""))),
            departure_direction=str(st.get("departure_direction", ddef.get("departure_direction", ""))),
            entry_mode=str(st.get("entry_mode", ddef.get("entry_mode", "reverse_in"))),
            position_tolerance_m=float(st.get("position_tolerance_m", ddef.get("position_tolerance_m", 0.08))),
            angular_tolerance_deg=float(st.get("angular_tolerance_deg", ddef.get("angular_tolerance_deg", 4.5))),
            docking_speed_mps=float(st.get("docking_speed_mps", ddef.get("docking_speed_mps", 0.14))),
            undocking_speed_mps=float(st.get("undocking_speed_mps", ddef.get("undocking_speed_mps", 0.28))),
        )
    return specs


# ------------------------------------------------------------------------------
# Hardware-Extensible Docking Sensor Interface (Sim2Real Phases 8-9 Ready)
# ------------------------------------------------------------------------------
@dataclass
class DockingSensorSample:
    x: float
    y: float
    yaw: float
    linear_vel: float
    angular_vel: float
    min_front_range_m: float
    min_rear_range_m: float
    min_all_range_m: float
    # Future real-hardware hooks (Phases 8-9; None/False in simulation)
    fiducial_pose_xyyaw: tuple[float, float, float] | None = None  # AprilTag / ArUco
    proximity_blocked: bool = False
    dock_contact_engaged: bool = False
    charger_voltage_ok: bool = False
    payload_sensor_detected: bool | None = None


class DockingSensorInterface(ABC):
    """Abstract sensor interface allowing drop-in replacement on Raspberry Pi + ESP32."""

    @abstractmethod
    def read_sample(self) -> DockingSensorSample:
        raise NotImplementedError


# ------------------------------------------------------------------------------
# Precision Straight-Axis Docking State Machine
# ------------------------------------------------------------------------------
DOCK_IDLE = "IDLE"
DOCK_NAVIGATING = "NAVIGATING_TO_STATION"
DOCK_PRE_DOCKING = "PRE_DOCKING"
DOCK_ALIGNING = "ALIGNING"
DOCK_DOCKING = "DOCKING"
DOCK_DOCKED = "DOCKED"
DOCK_UNDOCKING = "UNDOCKING"
DOCK_FAILED = "DOCKING_FAILED"


@dataclass
class DockingVerification:
    verified: bool
    station_id: str
    x_err_m: float
    y_err_m: float
    pos_err_m: float
    yaw_err_deg: float
    linear_vel_mps: float
    angular_vel_rps: float
    footprint_in_zone: bool
    obstacle_clear: bool
    max_reverse_cross_track_m: float = 0.0
    max_reverse_yaw_err_deg: float = 0.0
    reason: str = ""

    def to_dict(self) -> dict[str, Any]:
        return {
            "verified": self.verified,
            "station_id": self.station_id,
            "x_err_m": round(self.x_err_m, 4),
            "y_err_m": round(self.y_err_m, 4),
            "pos_err_m": round(self.pos_err_m, 4),
            "yaw_err_deg": round(self.yaw_err_deg, 2),
            "linear_vel_mps": round(self.linear_vel_mps, 3),
            "angular_vel_rps": round(self.angular_vel_rps, 3),
            "footprint_in_zone": self.footprint_in_zone,
            "obstacle_clear": self.obstacle_clear,
            "max_reverse_cross_track_m": round(self.max_reverse_cross_track_m, 4),
            "max_reverse_yaw_err_deg": round(self.max_reverse_yaw_err_deg, 2),
            "reason": self.reason,
        }


class PrecisionDockingController:
    """
    Closed-loop 20 Hz Straight-Axis Precision Docking & Undocking Controller for DiffDrive AMRs.

    Straight-Reverse Guarantees (Phase 7.8.2 P0):
      - Captures bay centerline (`|cross| <= 0.065m`) in open space OUTSIDE the bay before reversing.
      - Aligns robot cleanly to `dock_yaw` (`<= 3.0 deg`) before any reverse motion.
      - Reverses STRAIGHT along bay axis using Stanley cross-track + heading micro-trim capped at
        `+-4.5 deg` (NEVER aims diagonally at `docking_pose`!).
      - Aborts reverse immediately if `|cross| > 0.13m` or `|yaw_err| > 9.0 deg`, pulls forward to
        pre-docking apron (`along >= 0.78m`), re-aligns, and retries (bounded by `MAX_RETRIES = 2`).
      - Tracks `max_reverse_cross_track_m` and `max_reverse_yaw_err_deg` across the entire reverse leg.
    """

    MAX_LINEAR_STOP_MPS = 0.03
    MAX_ANGULAR_STOP_RPS = 0.05
    SETTLE_HOLD_S = 0.20
    DOCK_TIMEOUT_S = 32.0
    OBSTACLE_PAUSE_LIMIT_S = 4.0
    MAX_RETRIES = 2
    UNDOCK_CLEARANCE_M = 0.65
    UNDOCK_TIMEOUT_S = 8.0

    # Straight-reverse geometry thresholds (Phase 7.8.2 P0)
    PRE_DOCK_CROSS_TOL_M = 0.065        # Must be centered within +-6.5cm before starting reverse
    PRE_DOCK_CENTER_DONE_M = 0.042      # Hysteresis stop for open-apron centering
    PRE_DOCK_ALIGN_TOL_DEG = 3.0        # Must align within +-3.0 deg before reversing
    REVERSE_MAX_STEER_DEG = 4.5         # Max heading trim during reverse (+-4.5 deg, strictly straight!)
    REVERSE_ABORT_CROSS_M = 0.13        # Mid-reverse cross-track abort -> pull out & re-align
    REVERSE_ABORT_YAW_DEG = 9.0         # Mid-reverse yaw abort -> pull out & re-align
    REAPPROACH_ALONG_M = 0.78           # Safe pre-docking apron pullout distance

    def __init__(self) -> None:
        self.state: str = DOCK_IDLE
        self.spec: StationDockingSpec | None = None
        self.started_s: float = 0.0
        self.settle_since_s: float = 0.0
        self.obstacle_blocked_s: float = 0.0
        self.retry_count: int = 0
        self.fail_reason: str = ""
        self.last_verification: DockingVerification | None = None
        self._final_align_phase: bool = False
        self._reapproach_pullout: bool = False
        self._centering_in_apron: bool = False
        # Reverse trajectory audit metrics
        self.max_reverse_cross_track_m: float = 0.0
        self.max_reverse_yaw_err_deg: float = 0.0
        self.reverse_samples: int = 0
        self.reapproach_count: int = 0

    def reset(self) -> None:
        self.state = DOCK_IDLE
        self.spec = None
        self.started_s = 0.0
        self.settle_since_s = 0.0
        self.obstacle_blocked_s = 0.0
        self.retry_count = 0
        self.fail_reason = ""
        self.last_verification = None
        self._final_align_phase = False
        self._reapproach_pullout = False
        self._centering_in_apron = False
        self.max_reverse_cross_track_m = 0.0
        self.max_reverse_yaw_err_deg = 0.0
        self.reverse_samples = 0
        self.reapproach_count = 0

    def start_station_approach(self, spec: StationDockingSpec, now_s: float) -> None:
        """Begin Stage 1 (NAVIGATING_TO_STATION) targeting `spec.approach_pose`."""
        self.spec = spec
        self.state = DOCK_NAVIGATING
        self.started_s = now_s
        self.settle_since_s = 0.0
        self.obstacle_blocked_s = 0.0
        self.retry_count = 0
        self.fail_reason = ""
        self._final_align_phase = False
        self._reapproach_pullout = False
        self._centering_in_apron = False
        self.max_reverse_cross_track_m = 0.0
        self.max_reverse_yaw_err_deg = 0.0
        self.reverse_samples = 0
        self.reapproach_count = 0

    def begin_precision_docking(self, spec: StationDockingSpec, now_s: float) -> None:
        """Begin Stage 2 (PRE_DOCKING -> ALIGNING -> DOCKING -> DOCKED)."""
        self.spec = spec
        self.state = DOCK_PRE_DOCKING
        self.started_s = now_s
        self.settle_since_s = 0.0
        self.obstacle_blocked_s = 0.0
        self.retry_count = 0
        self.fail_reason = ""
        self._final_align_phase = False
        self._reapproach_pullout = False
        self._centering_in_apron = False
        self.max_reverse_cross_track_m = 0.0
        self.max_reverse_yaw_err_deg = 0.0
        self.reverse_samples = 0
        self.reapproach_count = 0

    def start_undocking(self, spec: StationDockingSpec, now_s: float) -> None:
        """Begin Stage 3 (UNDOCKING): straight forward exit out of bay to approach apron."""
        self.spec = spec
        self.state = DOCK_UNDOCKING
        self.started_s = now_s
        self.settle_since_s = 0.0
        self.obstacle_blocked_s = 0.0
        self.fail_reason = ""
        self._final_align_phase = False
        self._reapproach_pullout = False
        self._centering_in_apron = False

    def evaluate_docked_conditions(
        self, spec: StationDockingSpec, sample: DockingSensorSample
    ) -> DockingVerification:
        rx, ry, ryaw = sample.fiducial_pose_xyyaw or (sample.x, sample.y, sample.yaw)
        x_err = rx - spec.dock_x
        y_err = ry - spec.dock_y
        pos_err = math.hypot(x_err, y_err)
        yaw_err_rad = abs(wrap_angle(spec.dock_yaw - ryaw))
        yaw_err_deg = math.degrees(yaw_err_rad)

        footprint_ok = pos_err <= (spec.position_tolerance_m + 0.02)
        obstacle_ok = (not sample.proximity_blocked) and sample.min_all_range_m >= 0.24
        vel_ok = (
            abs(sample.linear_vel) <= self.MAX_LINEAR_STOP_MPS
            and abs(sample.angular_vel) <= self.MAX_ANGULAR_STOP_RPS
        )
        pos_ok = pos_err <= spec.position_tolerance_m
        yaw_ok = yaw_err_deg <= spec.angular_tolerance_deg

        reasons: list[str] = []
        if not pos_ok:
            reasons.append(f"pos_err={pos_err:.3f}m>{spec.position_tolerance_m:.2f}m")
        if not yaw_ok:
            reasons.append(f"yaw_err={yaw_err_deg:.1f}deg>{spec.angular_tolerance_deg:.1f}deg")
        if not vel_ok:
            reasons.append(f"moving(v={sample.linear_vel:.3f},w={sample.angular_vel:.3f})")
        if not obstacle_ok:
            reasons.append(f"obstacle_close(min={sample.min_all_range_m:.2f}m)")

        verified = pos_ok and yaw_ok and vel_ok and footprint_ok and obstacle_ok
        ver = DockingVerification(
            verified=verified,
            station_id=spec.station_id,
            x_err_m=x_err,
            y_err_m=y_err,
            pos_err_m=pos_err,
            yaw_err_deg=yaw_err_deg,
            linear_vel_mps=sample.linear_vel,
            angular_vel_rps=sample.angular_vel,
            footprint_in_zone=footprint_ok,
            obstacle_clear=obstacle_ok,
            max_reverse_cross_track_m=self.max_reverse_cross_track_m,
            max_reverse_yaw_err_deg=self.max_reverse_yaw_err_deg,
            reason="; ".join(reasons),
        )
        self.last_verification = ver
        return ver

    def step(self, sample: DockingSensorSample, now_s: float, dt: float) -> tuple[float, float, bool]:
        """
        Advance active precision straight-docking / undocking control step (called at 20 Hz).
        Returns `(linear_x, angular_z, finished_flag)`.
        """
        if self.spec is None or self.state in (DOCK_IDLE, DOCK_NAVIGATING, DOCK_FAILED):
            return 0.0, 0.0, False

        spec = self.spec
        rx, ry, ryaw = sample.fiducial_pose_xyyaw or (sample.x, sample.y, sample.yaw)
        elapsed = now_s - self.started_s

        # ------------------------------------------------------------------
        # Stage 3: Controlled Straight UNDOCKING (pull forward out of bay)
        # ------------------------------------------------------------------
        if self.state == DOCK_UNDOCKING:
            dx = rx - spec.dock_x
            dy = ry - spec.dock_y
            along_out = dx * math.cos(spec.dock_yaw) + dy * math.sin(spec.dock_yaw)
            if along_out >= self.UNDOCK_CLEARANCE_M or elapsed >= self.UNDOCK_TIMEOUT_S:
                self.state = DOCK_IDLE
                return 0.0, 0.0, True

            if sample.min_front_range_m < 0.46:
                return 0.0, 0.0, False

            yaw_err = wrap_angle(spec.dock_yaw - ryaw)
            if abs(yaw_err) > 0.30:
                v_cmd = 0.0
                w_cmd = max(-0.55, min(0.55, 1.5 * yaw_err))
            else:
                v_cmd = min(
                    spec.undocking_speed_mps,
                    max(0.10, 0.55 * (self.UNDOCK_CLEARANCE_M - along_out + 0.15)),
                )
                w_cmd = max(-0.35, min(0.35, 1.2 * yaw_err))
            return v_cmd, w_cmd, False

        ver = self.evaluate_docked_conditions(spec, sample)
        if self.state == DOCK_DOCKED:
            return 0.0, 0.0, True

        if elapsed > self.DOCK_TIMEOUT_S:
            self.state = DOCK_FAILED
            self.fail_reason = f"Docking timeout ({elapsed:.1f}s) at {spec.station_id}: {ver.reason}"
            return 0.0, 0.0, False

        # Bay frame coordinates (outward unit vector u = (cos(dock_yaw), sin(dock_yaw)))
        ux, uy = math.cos(spec.dock_yaw), math.sin(spec.dock_yaw)
        dx = rx - spec.dock_x
        dy = ry - spec.dock_y
        along = dx * ux + dy * uy       # >0 in front of dock toward approach_pose; 0 at dock_pose
        cross = -dx * uy + dy * ux      # signed lateral cross-track error (+ = left of bay axis)
        dist = math.hypot(dx, dy)
        yaw_err_dock = wrap_angle(spec.dock_yaw - ryaw)

        tight_pos_tol = max(0.035, spec.position_tolerance_m * 0.72)
        tight_yaw_tol = math.radians(max(1.8, spec.angular_tolerance_deg * 0.60))

        # Strict verification hold -> DOCKED
        if ver.verified:
            if self.settle_since_s <= 0.0:
                self.settle_since_s = now_s
            if (now_s - self.settle_since_s) >= self.SETTLE_HOLD_S:
                self.state = DOCK_DOCKED
                return 0.0, 0.0, True
            return 0.0, 0.0, False
        self.settle_since_s = 0.0

        # If robot is already at exact dock_pose (e.g., bad-yaw test D3 or tiny final trim):
        # perform gentle final yaw alignment without backing into the back wall
        if dist <= spec.position_tolerance_m * 0.90:
            self._final_align_phase = True
        elif dist > spec.position_tolerance_m * 1.45:
            self._final_align_phase = False

        if self._final_align_phase:
            self.state = DOCK_ALIGNING
            if abs(yaw_err_dock) > tight_yaw_tol:
                w_mag = max(0.14, min(0.55, 1.5 * abs(yaw_err_dock)))
                return 0.0, math.copysign(w_mag, yaw_err_dock), False
            if dist > tight_pos_tol:
                proj_along_robot = -(dx * math.cos(ryaw) + dy * math.sin(ryaw))
                if abs(proj_along_robot) > 0.015:
                    v_cmd = max(-0.07, min(0.07, 0.6 * proj_along_robot))
                    if (v_cmd < 0 and sample.min_rear_range_m < 0.42) or (
                        v_cmd > 0 and sample.min_front_range_m < 0.45
                    ):
                        return 0.0, 0.0, False
                    return v_cmd, 0.0, False
            return 0.0, 0.0, False

        # ------------------------------------------------------------------
        # Stage 2: Straight-Axis Reverse Docking (`reverse_in`)
        # ------------------------------------------------------------------
        if spec.entry_mode == "reverse_in":
            # 1. Bay obstruction guard (active during entire docking sequence)
            bay_obstructed = sample.proximity_blocked or (
                dist > 0.14 and sample.min_rear_range_m < 0.46
            )
            if bay_obstructed and not self._reapproach_pullout and not self._centering_in_apron:
                self.obstacle_blocked_s += dt
                if self.obstacle_blocked_s >= self.OBSTACLE_PAUSE_LIMIT_S:
                    self.retry_count += 1
                    self.obstacle_blocked_s = 0.0
                    if self.retry_count > self.MAX_RETRIES:
                        self.state = DOCK_FAILED
                        self.fail_reason = (
                            f"Docking bay {spec.station_id} obstructed "
                            f"(min_rear={sample.min_rear_range_m:.2f}m) after {self.MAX_RETRIES} retries"
                        )
                        return 0.0, 0.0, False
                return 0.0, 0.0, False
            self.obstacle_blocked_s = max(0.0, self.obstacle_blocked_s - dt)

            # 2. Controlled straight pullout to safe pre-docking apron when triggered
            if self._reapproach_pullout:
                self.state = DOCK_PRE_DOCKING
                if along >= self.REAPPROACH_ALONG_M:
                    self._reapproach_pullout = False
                    self._centering_in_apron = abs(cross) > self.PRE_DOCK_CROSS_TOL_M
                    self.state = DOCK_PRE_DOCKING if self._centering_in_apron else DOCK_ALIGNING
                    return 0.0, 0.0, False
                if sample.min_front_range_m < 0.46:
                    return 0.0, 0.0, False
                # Pull straight forward along dock_yaw (gentle alignment only; never spin inside bay!)
                if abs(yaw_err_dock) > math.radians(20.0):
                    w_mag = max(0.15, min(0.45, 1.4 * abs(yaw_err_dock)))
                    return 0.0, math.copysign(w_mag, yaw_err_dock), False
                return 0.15, max(-0.32, min(0.32, 1.3 * yaw_err_dock)), False

            # 3. Overshoot guard (backed slightly past dock_pose -> pull forward cleanly)
            if along < -0.04:
                self.state = DOCK_DOCKING
                if sample.min_front_range_m < 0.46:
                    return 0.0, 0.0, False
                v_cmd = min(0.09, max(0.04, 0.55 * (-along)))
                w_cmd = max(-0.28, min(0.28, 1.3 * yaw_err_dock))
                return v_cmd, w_cmd, False

            # 4. If robot is too deep in the bay (`along < 0.45m`) with excess lateral offset
            # or bad yaw -> NEVER spin inside the bay or back diagonally; pull straight out first!
            if (
                self.state in (DOCK_PRE_DOCKING, DOCK_ALIGNING)
                and along < 0.45
                and abs(cross) > self.PRE_DOCK_CROSS_TOL_M
            ):
                self._reapproach_pullout = True
                self.reapproach_count += 1
                return 0.0, 0.0, False

            # 5. Open-apron centerline capture (`PRE_DOCKING`):
            # If robot arrived at approach apron (`along >= 0.45m`) with `|cross| > 6.5cm`,
            # move onto the exact bay centerline in open space OUTSIDE the bay before reversing!
            if self.state == DOCK_PRE_DOCKING:
                if abs(cross) > self.PRE_DOCK_CROSS_TOL_M:
                    self._centering_in_apron = True
                if self._centering_in_apron:
                    if abs(cross) <= self.PRE_DOCK_CENTER_DONE_M and along >= 0.50:
                        self._centering_in_apron = False
                        self.state = DOCK_ALIGNING
                        return 0.0, 0.0, False
                    # Target centerline point directly on bay axis at safe apron distance
                    along_ref = max(0.82, min(1.05, max(along, 0.85)))
                    cx = spec.dock_x + along_ref * ux
                    cy = spec.dock_y + along_ref * uy
                    tvx, tvy = cx - rx, cy - ry
                    tdist = math.hypot(tvx, tvy)
                    if tdist <= 0.04:
                        self._centering_in_apron = False
                        self.state = DOCK_ALIGNING
                        return 0.0, 0.0, False
                    target_heading = math.atan2(tvy, tvx)
                    h_err = wrap_angle(target_heading - ryaw)
                    if abs(h_err) > math.radians(12.0):
                        w_mag = max(0.18, min(0.65, 1.6 * abs(h_err)))
                        return 0.0, math.copysign(w_mag, h_err), False
                    if sample.min_front_range_m < 0.44:
                        return 0.0, 0.0, False
                    v_cap = min(0.16, max(0.05, 0.55 * tdist))
                    w_cap = max(-0.40, min(0.40, 1.4 * h_err))
                    return v_cap, w_cap, False
                # Centered on bay axis -> proceed to pure axis alignment
                self.state = DOCK_ALIGNING

            # 6. Pure Axis Alignment in Open Space (`ALIGNING`):
            # Rotate cleanly to exact `dock_yaw` (`<= 3.0 deg`) and verify `|cross| <= 6.5cm`
            if self.state == DOCK_ALIGNING:
                if abs(cross) > self.PRE_DOCK_CROSS_TOL_M + 0.015:
                    if along >= 0.45:
                        self.state = DOCK_PRE_DOCKING
                        self._centering_in_apron = True
                    else:
                        self._reapproach_pullout = True
                        self.reapproach_count += 1
                    return 0.0, 0.0, False
                if abs(yaw_err_dock) > math.radians(self.PRE_DOCK_ALIGN_TOL_DEG):
                    w_mag = max(0.16, min(0.62, 1.6 * abs(yaw_err_dock)))
                    return 0.0, math.copysign(w_mag, yaw_err_dock), False
                # Aligned straight on bay axis -> begin straight reverse entry!
                self.state = DOCK_DOCKING

            # 7. Straight-Axis Reverse Entry (`DOCKING`):
            # Monitor cross-track & yaw continuously; NEVER allow diagonal reversing or in-bay spinning!
            if along > 0.08 and (
                abs(cross) > self.REVERSE_ABORT_CROSS_M
                or abs(yaw_err_dock) > math.radians(self.REVERSE_ABORT_YAW_DEG)
            ):
                self.retry_count += 1
                self.reapproach_count += 1
                if self.retry_count > self.MAX_RETRIES:
                    self.state = DOCK_FAILED
                    self.fail_reason = (
                        f"Straight reverse docking deviation at {spec.station_id} "
                        f"(cross={cross:.3f}m, yaw={math.degrees(yaw_err_dock):.1f}deg) "
                        f"after {self.MAX_RETRIES} re-approaches"
                    )
                    return 0.0, 0.0, False
                self._reapproach_pullout = True
                self.state = DOCK_PRE_DOCKING
                return 0.0, 0.0, False

            # Record full-trajectory reverse accuracy metrics (for Test A verification!)
            self.max_reverse_cross_track_m = max(self.max_reverse_cross_track_m, abs(cross))
            self.max_reverse_yaw_err_deg = max(
                self.max_reverse_yaw_err_deg, math.degrees(abs(yaw_err_dock))
            )
            self.reverse_samples += 1

            # Stanley-style straight-axis reverse controller:
            # While reversing (v < 0), d(cross)/dt = v * sin(ryaw - dock_yaw).
            # So cross > 0 needs small positive heading trim (+delta) capped at +-4.5 deg!
            max_corr = math.radians(self.REVERSE_MAX_STEER_DEG)
            cte_trim = max(-max_corr, min(max_corr, 1.15 * cross))
            desired_yaw = wrap_angle(spec.dock_yaw + cte_trim)
            steer_err = wrap_angle(desired_yaw - ryaw)

            speed = min(spec.docking_speed_mps, max(0.05, 0.42 * max(0.0, along)))
            w_cmd = max(-0.28, min(0.28, 1.45 * steer_err))
            return -speed, w_cmd, False

        # ------------------------------------------------------------------
        # Forward-in docking mode (configurable alternative per station)
        # ------------------------------------------------------------------
        bay_obstructed = sample.proximity_blocked or (dist > 0.14 and sample.min_front_range_m < 0.46)
        if bay_obstructed:
            self.obstacle_blocked_s += dt
            if self.obstacle_blocked_s >= self.OBSTACLE_PAUSE_LIMIT_S:
                self.retry_count += 1
                self.obstacle_blocked_s = 0.0
                if self.retry_count > self.MAX_RETRIES:
                    self.state = DOCK_FAILED
                    self.fail_reason = f"Forward docking bay {spec.station_id} obstructed"
                    return 0.0, 0.0, False
            return 0.0, 0.0, False
        self.obstacle_blocked_s = max(0.0, self.obstacle_blocked_s - dt)

        entry_yaw = wrap_angle(spec.dock_yaw + math.pi)
        fwd_err = wrap_angle(entry_yaw - ryaw)
        if abs(fwd_err) > math.radians(6.0):
            self.state = DOCK_ALIGNING
            w_mag = max(0.16, min(0.60, 1.5 * abs(fwd_err)))
            return 0.0, math.copysign(w_mag, fwd_err), False
        self.state = DOCK_DOCKING
        max_corr = math.radians(self.REVERSE_MAX_STEER_DEG)
        cte_trim = max(-max_corr, min(max_corr, -1.15 * cross))
        desired_yaw = wrap_angle(entry_yaw + cte_trim)
        steer_err = wrap_angle(desired_yaw - ryaw)
        speed = min(spec.docking_speed_mps, max(0.05, 0.42 * max(0.0, along)))
        w_cmd = max(-0.28, min(0.28, 1.45 * steer_err))
        return speed, w_cmd, False
