"""
Precision Docking & Station Orientation Controller (`amr_robot_agent`).

Phase 7.8.1 P0:
  - Separates Global Navigation (loose orientation at corridor waypoints) from
    Precision Docking (pre-docking alignment -> slow controlled entry -> strict
    position/yaw/velocity verification -> DOCKED -> controlled straight UNDOCKING).
  - Single Source of Truth: reads station `approach_pose`, `docking_pose`, tolerances,
    and speed limits directly from `warehouse_large_layout.yaml` (never hardcoded by robot ID).
  - Hardware-extensible `DockingSensorInterface` ready for future Phases 8-9 integration
    (AprilTag/ArUco, proximity/contact switches, charger feedback, lift/conveyor confirmation).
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
    docking_speed_mps: float = 0.12
    undocking_speed_mps: float = 0.22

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
            docking_speed_mps=float(st.get("docking_speed_mps", ddef.get("docking_speed_mps", 0.12))),
            undocking_speed_mps=float(st.get("undocking_speed_mps", ddef.get("undocking_speed_mps", 0.22))),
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
# Precision Docking State Machine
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
            "reason": self.reason,
        }


class PrecisionDockingController:
    """
    Closed-loop 20 Hz precision docking & undocking controller for Differential Drive AMRs.

    Guarantees:
      - Pre-aligns in open space at `approach_pose` before entering the station bay.
      - Enters slowly at `docking_speed_mps` (0.11-0.13 m/s) along the bay axis with
        360-degree LiDAR obstacle monitoring active at every tick.
      - Verifies ALL completion criteria simultaneously (x/y error, yaw error, |v|, |w|,
        footprint inside bay, clear approach) held stably before confirming `DOCKED`.
      - Bounded retries & timeout -> transitions to `DOCKING_FAILED` (NEVER infinite spin!).
    """

    MAX_LINEAR_STOP_MPS = 0.03
    MAX_ANGULAR_STOP_RPS = 0.05
    SETTLE_HOLD_S = 0.25
    DOCK_TIMEOUT_S = 28.0
    OBSTACLE_PAUSE_LIMIT_S = 4.0
    MAX_RETRIES = 2
    UNDOCK_CLEARANCE_M = 0.68
    UNDOCK_TIMEOUT_S = 10.0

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

    def start_undocking(self, spec: StationDockingSpec, now_s: float) -> None:
        """Begin Stage 3 (UNDOCKING): straight exit out of bay to approach apron."""
        self.spec = spec
        self.state = DOCK_UNDOCKING
        self.started_s = now_s
        self.settle_since_s = 0.0
        self.obstacle_blocked_s = 0.0
        self.fail_reason = ""
        self._final_align_phase = False

    def evaluate_docked_conditions(
        self, spec: StationDockingSpec, sample: DockingSensorSample
    ) -> DockingVerification:
        # Use AprilTag/ArUco pose if available on future real hardware, else AMCL+EKF localized pose
        rx, ry, ryaw = sample.fiducial_pose_xyyaw or (sample.x, sample.y, sample.yaw)
        x_err = rx - spec.dock_x
        y_err = ry - spec.dock_y
        pos_err = math.hypot(x_err, y_err)
        yaw_err_rad = abs(wrap_angle(spec.dock_yaw - ryaw))
        yaw_err_deg = math.degrees(yaw_err_rad)

        # Footprint inside bay check: robot center within bay tolerance envelope (+2cm margin)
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
            reason="; ".join(reasons),
        )
        self.last_verification = ver
        return ver

    def step(self, sample: DockingSensorSample, now_s: float, dt: float) -> tuple[float, float, bool]:
        """
        Advance active precision docking / undocking control step (called at 20 Hz).
        Returns `(linear_x, angular_z, finished_flag)`:
          - When `state == DOCKED`, returns `(0.0, 0.0, True)`.
          - When `state == DOCKING_FAILED`, returns `(0.0, 0.0, False)`.
          - When `UNDOCKING` finishes, resets to `DOCK_IDLE` and returns `(0.0, 0.0, True)`.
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

            # Safety guard: pause if obstacle directly ahead while exiting bay
            if sample.min_front_range_m < 0.48:
                return 0.0, 0.0, False

            yaw_err = wrap_angle(spec.dock_yaw - ryaw)
            if abs(yaw_err) > 0.35:
                v_cmd = 0.0
                w_cmd = max(-0.55, min(0.55, 1.5 * yaw_err))
            else:
                v_cmd = min(spec.undocking_speed_mps, max(0.08, 0.45 * (self.UNDOCK_CLEARANCE_M - along_out + 0.15)))
                w_cmd = max(-0.40, min(0.40, 1.2 * yaw_err))
            return v_cmd, w_cmd, False

        # Always compute live verification metrics during docking
        ver = self.evaluate_docked_conditions(spec, sample)

        if self.state == DOCK_DOCKED:
            return 0.0, 0.0, True

        # Hard bounded timeout -> NEVER spin or retry forever!
        if elapsed > self.DOCK_TIMEOUT_S:
            self.state = DOCK_FAILED
            self.fail_reason = f"Docking timeout ({elapsed:.1f}s) at {spec.station_id}: {ver.reason}"
            return 0.0, 0.0, False

        # Compute errors in bay frame (bay outward unit vector = (cos(dock_yaw), sin(dock_yaw)))
        ux, uy = math.cos(spec.dock_yaw), math.sin(spec.dock_yaw)
        dx = rx - spec.dock_x
        dy = ry - spec.dock_y
        along = dx * ux + dy * uy       # >0 in front of dock toward approach_pose; 0 at docking_pose
        cross = -dx * uy + dy * ux      # lateral deviation from bay centerline
        dist = math.hypot(dx, dy)
        yaw_err_dock = wrap_angle(spec.dock_yaw - ryaw)

        # Already inside docking zone -> check settle or final yaw alignment
        tight_pos_tol = max(0.035, spec.position_tolerance_m * 0.72)
        tight_yaw_tol = math.radians(max(2.0, spec.angular_tolerance_deg * 0.65))

        if ver.verified:
            if self.settle_since_s <= 0.0:
                self.settle_since_s = now_s
            if (now_s - self.settle_since_s) >= self.SETTLE_HOLD_S:
                self.state = DOCK_DOCKED
                return 0.0, 0.0, True
            return 0.0, 0.0, False
        else:
            self.settle_since_s = 0.0

        # If robot is already very close to docking_pose (e.g. arrived near dock with bad yaw):
        # go directly to final yaw alignment without backing into the wall!
        if dist <= spec.position_tolerance_m * 0.90:
            self._final_align_phase = True
        elif dist > spec.position_tolerance_m * 1.45:
            self._final_align_phase = False

        if self._final_align_phase:
            self.state = DOCK_ALIGNING
            if abs(yaw_err_dock) > tight_yaw_tol:
                w_mag = max(0.14, min(0.58, 1.5 * abs(yaw_err_dock)))
                return 0.0, math.copysign(w_mag, yaw_err_dock), False
            # Fine position trim if slightly outside tolerance
            if dist > tight_pos_tol:
                # Move purely along robot heading axis (small pulse)
                proj_along_robot = -(dx * math.cos(ryaw) + dy * math.sin(ryaw))
                if abs(proj_along_robot) > 0.02:
                    v_cmd = max(-0.07, min(0.07, 0.6 * proj_along_robot))
                    if (v_cmd < 0 and sample.min_rear_range_m < 0.42) or (
                        v_cmd > 0 and sample.min_front_range_m < 0.45
                    ):
                        return 0.0, 0.0, False
                    return v_cmd, 0.0, False
            return 0.0, 0.0, False

        # ------------------------------------------------------------------
        # Stage 2a: PRE_DOCKING -> ALIGNING -> DOCKING (reverse_in default)
        # ------------------------------------------------------------------
        if spec.entry_mode == "reverse_in":
            # Safety check: obstacle inside docking bay?
            # Note: back wall is >= 0.79m behind bumper at docking_pose, so rear_range < 0.44m
            # when still >0.15m from dock indicates a real obstacle inside the docking bay!
            bay_obstructed = sample.proximity_blocked or (
                dist > 0.14 and sample.min_rear_range_m < 0.46
            )
            if bay_obstructed:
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
            else:
                self.obstacle_blocked_s = max(0.0, self.obstacle_blocked_s - dt)

            # Nonholonomic lateral re-approach: if robot reached the back of the bay (`along < 0.14m`)
            # with lateral offset `|cross| > 0.65 * pos_tol` (cannot slide sideways!), smoothly pull
            # forward to `along >= 0.48m` while steering onto the bay centerline, then back straight in!
            if not self._reapproach_pullout and along < 0.14 and abs(cross) > spec.position_tolerance_m * 0.65:
                self._reapproach_pullout = True
            if self._reapproach_pullout:
                if along >= 0.48:
                    self._reapproach_pullout = False
                    self.state = DOCK_ALIGNING
                    return 0.0, 0.0, False
                self.state = DOCK_DOCKING
                if sample.min_front_range_m < 0.46:
                    return 0.0, 0.0, False
                # Steer slightly toward centerline (opposite sign of cross) while pulling forward
                target_pull_yaw = wrap_angle(spec.dock_yaw + max(-0.35, min(0.35, -1.2 * cross)))
                pull_err = wrap_angle(target_pull_yaw - ryaw)
                return 0.12, max(-0.45, min(0.45, 1.5 * pull_err)), False

            # Overshoot guard: if robot somehow backed slightly past dock_pose (`along < -0.04`)
            if along < -0.04:
                self.state = DOCK_DOCKING
                if sample.min_front_range_m < 0.46:
                    return 0.0, 0.0, False
                v_cmd = min(0.09, max(0.04, 0.5 * (-along)))
                w_cmd = max(-0.40, min(0.40, 1.4 * yaw_err_dock))
                return v_cmd, w_cmd, False

            # Compute desired outward heading so robot's REAR points straight at `docking_pose`
            # (with smooth blend to exact `dock_yaw` as robot enters the final 0.25m)
            if dist > 0.20:
                vec_out_yaw = math.atan2(dy, dx)
                # Cap angular offset from dock_yaw to +-38 deg so robot aligns cleanly along bay axis
                delta_from_dock = max(-0.66, min(0.66, wrap_angle(vec_out_yaw - spec.dock_yaw)))
                desired_yaw = wrap_angle(spec.dock_yaw + delta_from_dock)
            else:
                desired_yaw = spec.dock_yaw

            align_err = wrap_angle(desired_yaw - ryaw)

            # Pre-align in open space before reversing into the bay!
            if self.state in (DOCK_PRE_DOCKING, DOCK_ALIGNING):
                if abs(align_err) > math.radians(7.0):
                    self.state = DOCK_ALIGNING
                    w_mag = max(0.18, min(0.65, 1.5 * abs(align_err)))
                    return 0.0, math.copysign(w_mag, align_err), False
                self.state = DOCK_DOCKING

            # If yaw drifted > 18 deg during docking, re-align smoothly before continuing
            if abs(align_err) > math.radians(18.0):
                self.state = DOCK_ALIGNING
                w_mag = max(0.18, min(0.60, 1.5 * abs(align_err)))
                return 0.0, math.copysign(w_mag, align_err), False

            # Controlled straight reverse entry into `docking_pose`
            self.state = DOCK_DOCKING
            speed = min(spec.docking_speed_mps, max(0.045, 0.35 * dist))
            # Scale down if lateral alignment still tightening
            speed *= max(0.4, math.cos(align_err))
            w_cmd = max(-0.42, min(0.42, 1.6 * align_err))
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

        vec_in_yaw = math.atan2(-dy, -dx)
        align_err = wrap_angle(vec_in_yaw - ryaw)
        if abs(align_err) > math.radians(12.0):
            self.state = DOCK_ALIGNING
            w_mag = max(0.18, min(0.65, 1.5 * abs(align_err)))
            return 0.0, math.copysign(w_mag, align_err), False
        self.state = DOCK_DOCKING
        speed = min(spec.docking_speed_mps, max(0.045, 0.35 * dist))
        w_cmd = max(-0.45, min(0.45, 1.6 * align_err))
        return speed, w_cmd, False
