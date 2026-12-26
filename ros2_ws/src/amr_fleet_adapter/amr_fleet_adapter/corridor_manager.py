"""
Geometric Corridor Network, Dynamic Blockage Lifecycle & 3-Tier Narrow Corridor Controller (`amr_fleet_adapter`).

Phase 7.8 P0/P1 Architecture — Hybrid Corridor-Based Autonomous Multi-Robot Navigation:
  1. Geometric Corridor Classification (NEVER based on chassis width alone):
       - Robot body: L=0.42m, W=0.36m (Rc=0.277m)
       - Localization 2-sigma lateral error: e_loc=0.12m
       - Controller tracking sway: e_ctrl=0.08m
       - Per-side static wall clearance: c_wall=0.25m
       - Inter-robot physical passing gap: c_pass=0.38m
       => Minimum clear width for simultaneous two-way passing: W_two_way_min = 2.00m
       => Minimum clear width for single-robot passage: W_one_way_min = 1.20m
     Corridors are explicitly classified into:
       - WIDE_CORRIDOR (clear_width >= 2.00m): Dual offset keep-right lanes (+-0.60m, 1.20m apart),
         NO exclusive mutex lock, simultaneous two-way autonomous passing!
       - NARROW_CORRIDOR (1.20m <= clear_width < 2.00m): Native RMF mutex + 3-tier control
         (Prevent -> ETA Reroute -> Safe Bounded Recovery).
       - INTERSECTION: Non-exclusive 4-corner keep-right flow; only conflicting trajectories negotiate.
       - TERMINAL_STATION: Exclusive single-robot OBB reservation + native RMF station mutex.
  2. Explicit 6-State Dynamic Blockage Lifecycle:
       CLEAR | TEMPORARY_OBSTACLE | ROBOT_TRAFFIC | PERSISTENT_BLOCKAGE | ROBOT_FAULT | OPERATOR_BLOCK | CLEARING
     - TEMPORARY_OBSTACLE auto-transitions to CLEARING -> CLEAR after TTL (default 25s) when sensors clear.
     - PERSISTENT_BLOCKAGE probes CLEARING after TTL (default 45s) and reopens ONLY when verified clear.
     - ROBOT_FAULT and OPERATOR_BLOCK NEVER auto-expire on TTL!
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Any

from amr_fleet_adapter.traffic_coordinator import TrafficCoordinator


# Geometric safety constants (m)
ROBOT_LENGTH_M = 0.42
ROBOT_WIDTH_M = 0.36
LOCALIZATION_ERROR_M = 0.12
TRACKING_MARGIN_M = 0.08
WALL_CLEARANCE_M = 0.25
PASSING_GAP_M = 0.38
TWO_WAY_MIN_CLEAR_WIDTH_M = round(
    2 * WALL_CLEARANCE_M + 2 * (ROBOT_WIDTH_M + LOCALIZATION_ERROR_M + TRACKING_MARGIN_M) + PASSING_GAP_M,
    2,
)  # 2.00 m
ONE_WAY_MIN_CLEAR_WIDTH_M = round(
    2 * WALL_CLEARANCE_M + ROBOT_WIDTH_M + 2 * (LOCALIZATION_ERROR_M + TRACKING_MARGIN_M),
    2,
)  # 1.26 m

# Dynamic blockage states (Phase 7.8 Section 7)
BLOCK_CLEAR = "CLEAR"
BLOCK_TEMPORARY = "TEMPORARY_OBSTACLE"
BLOCK_ROBOT_TRAFFIC = "ROBOT_TRAFFIC"
BLOCK_PERSISTENT = "PERSISTENT_BLOCKAGE"
BLOCK_ROBOT_FAULT = "ROBOT_FAULT"
BLOCK_OPERATOR = "OPERATOR_BLOCK"
BLOCK_CLEARING = "CLEARING"


@dataclass
class CorridorDefinition:
    corridor_id: str
    corridor_type: str  # WIDE_CORRIDOR | NARROW_CORRIDOR | INTERSECTION | TERMINAL_STATION
    centerline: list[list[float]]
    polygon: list[list[float]]  # 4-vertex [x, y] bounding polygon
    clear_width_m: float
    permitted_directions: list[str]  # e.g. ["NORTH", "SOUTH"] or ["EAST"]
    speed_limit_mps: float
    holding_areas: list[str]
    entry_exit_boundaries: list[str]
    passing_capable: bool
    reservation_policy: str  # DUAL_LANE_AUTONOMOUS | DIRECTIONAL_MUTEX | TRAJECTORY_NEGOTIATION | EXCLUSIVE_OBB_BAY
    edges: list[tuple[str, str]] = field(default_factory=list)
    mutex_groups: list[str] = field(default_factory=list)
    blockage_state: str = BLOCK_CLEAR
    blockage_reason: str = ""

    def to_dict(self) -> dict[str, Any]:
        return {
            "corridor_id": self.corridor_id,
            "corridor_type": self.corridor_type,
            "centerline": self.centerline,
            "polygon": self.polygon,
            "clear_width_m": self.clear_width_m,
            "permitted_directions": self.permitted_directions,
            "speed_limit_mps": self.speed_limit_mps,
            "holding_areas": self.holding_areas,
            "entry_exit_boundaries": self.entry_exit_boundaries,
            "passing_capable": self.passing_capable,
            "reservation_policy": self.reservation_policy,
            "mutex_groups": self.mutex_groups,
            "blockage_state": self.blockage_state,
            "blockage_reason": self.blockage_reason,
        }


@dataclass
class EdgeBlockageRecord:
    edge: tuple[str, str]  # canonical sorted pair (u, v) or directed pair
    state: str = BLOCK_CLEAR
    reason: str = ""
    owner_robot: str = ""
    created_sim_s: float = 0.0
    last_confirmed_sim_s: float = 0.0
    ttl_s: float | None = None  # None => NEVER expires automatically (ROBOT_FAULT, OPERATOR_BLOCK)
    clearing_since_sim_s: float = 0.0
    bidirectional: bool = True
    corridor_id: str = ""
    needs_verification: bool = False
    is_traffic_hint: bool = False
    last_verified_by: str = ""
    verification_evidence: str = ""

    def to_dict(self) -> dict[str, Any]:
        return {
            "from": self.edge[0],
            "to": self.edge[1],
            "state": self.state,
            "reason": self.reason,
            "owner_robot": self.owner_robot,
            "corridor_id": self.corridor_id,
            "ttl_s": self.ttl_s,
            "needs_verification": self.needs_verification,
            "is_traffic_hint": self.is_traffic_hint,
            "last_verified_by": self.last_verified_by,
            "verification_evidence": self.verification_evidence,
            "created_sim_s": round(self.created_sim_s, 1),
            "last_confirmed_sim_s": round(self.last_confirmed_sim_s, 1),
        }


@dataclass
class NarrowRecoveryPlan:
    yield_robot_id: str
    hold_waypoint: str
    other_robot_id: str
    corridor_id: str
    mutex_group: str
    needs_backup: bool
    safe_to_execute: bool
    reason: str


class CorridorNetworkManager:
    """
    Single source of truth for geometric corridors, dynamic blockage lifecycle, and 3-tier
    narrow-corridor conflict management (Prevent -> ETA Reroute -> Safe Bounded Recovery).
    """

    TEMP_OBSTACLE_TTL_S = 25.0
    PERSISTENT_PROBE_TTL_S = 45.0
    CLEARING_VERIFY_S = 4.0
    REROUTE_COOLDOWN_S = 15.0
    REROUTE_HYSTERESIS_S = 4.0
    MAX_RECOVERY_RETRIES = 2

    def __init__(self, traffic: TrafficCoordinator) -> None:
        self.traffic = traffic
        self.corridors: dict[str, CorridorDefinition] = {}
        self.edge_to_corridor: dict[tuple[str, str], str] = {}
        self.blockages: dict[tuple[str, str], EdgeBlockageRecord] = {}
        self._last_reroute_sim_s: dict[str, float] = {}
        self._recovery_retries: dict[str, int] = {}
        self._build_corridors_from_layout()

    @staticmethod
    def _rect_poly(x_min: float, y_min: float, x_max: float, y_max: float) -> list[list[float]]:
        return [
            [round(x_min, 2), round(y_min, 2)],
            [round(x_max, 2), round(y_min, 2)],
            [round(x_max, 2), round(y_max, 2)],
            [round(x_min, 2), round(y_max, 2)],
        ]

    def _build_corridors_from_layout(self) -> None:
        layout = self.traffic.layout
        wh = layout.get("warehouse", {})
        w = float(wh.get("width", 36.0))
        h = float(wh.get("height", 24.0))

        # 1. Explicit corridor specs if present in YAML, else synthesize geometrically from warehouse_large/sorting
        raw_corridors = layout.get("corridors")
        if raw_corridors:
            for c in raw_corridors:
                cw = float(c["clear_width_m"])
                passing = cw >= TWO_WAY_MIN_CLEAR_WIDTH_M
                ctype = str(c["corridor_type"])
                edges = [(str(e[0]), str(e[1])) for e in c.get("edges", [])]
                cdef = CorridorDefinition(
                    corridor_id=str(c["corridor_id"]),
                    corridor_type=ctype,
                    centerline=[[float(p[0]), float(p[1])] for p in c.get("centerline", [])],
                    polygon=[[float(p[0]), float(p[1])] for p in c.get("polygon", [])],
                    clear_width_m=cw,
                    permitted_directions=list(c.get("permitted_directions", [])),
                    speed_limit_mps=float(c.get("speed_limit_mps", 0.55 if passing else 0.40)),
                    holding_areas=list(c.get("holding_areas", [])),
                    entry_exit_boundaries=list(c.get("entry_exit_boundaries", [])),
                    passing_capable=passing and ctype == "WIDE_CORRIDOR",
                    reservation_policy=str(
                        c.get(
                            "reservation_policy",
                            "DUAL_LANE_AUTONOMOUS" if (passing and ctype == "WIDE_CORRIDOR") else "DIRECTIONAL_MUTEX",
                        )
                    ),
                    edges=edges,
                    mutex_groups=list(c.get("mutex_groups", [])),
                )
                self.corridors[cdef.corridor_id] = cdef
                for u, v in edges:
                    self.edge_to_corridor[(u, v)] = cdef.corridor_id
        else:
            # Synthesize geometrically from layout lanes so any layout (compact or large) works seamlessly
            for lane in layout.get("lanes", []):
                u, v = str(lane["from"]), str(lane["to"])
                if u not in self.traffic.waypoints or v not in self.traffic.waypoints:
                    continue
                wu, wv = self.traffic.waypoints[u], self.traffic.waypoints[v]
                cw = float(lane.get("width", 2.0))
                is_nar = bool(lane.get("narrow_aisle", False)) or cw < TWO_WAY_MIN_CLEAR_WIDTH_M
                is_term = wu.station_type != "waypoint" or wv.station_type != "waypoint"
                ctype = "TERMINAL_STATION" if is_term else ("NARROW_CORRIDOR" if is_nar else "WIDE_CORRIDOR")
                cid = f"CORR_{u}_{v}"
                dx, dy = wv.x - wu.x, wv.y - wu.y
                length = max(0.01, math.hypot(dx, dy))
                nx_v, ny_v = -dy / length * (cw * 0.5), dx / length * (cw * 0.5)
                poly = [
                    [round(wu.x + nx_v, 2), round(wu.y + ny_v, 2)],
                    [round(wv.x + nx_v, 2), round(wv.y + ny_v, 2)],
                    [round(wv.x - nx_v, 2), round(wv.y - ny_v, 2)],
                    [round(wu.x - nx_v, 2), round(wu.y - ny_v, 2)],
                ]
                edges = [(u, v)] + ([(v, u)] if lane.get("bidirectional", True) else [])
                cdef = CorridorDefinition(
                    corridor_id=cid,
                    corridor_type=ctype,
                    centerline=[[wu.x, wu.y], [wv.x, wv.y]],
                    polygon=poly,
                    clear_width_m=cw,
                    permitted_directions=["BIDIRECTIONAL"] if lane.get("bidirectional", True) else ["ONE_WAY"],
                    speed_limit_mps=0.35 if is_term else (0.40 if is_nar else 0.55),
                    holding_areas=[u, v] if not is_term else [u],
                    entry_exit_boundaries=[u, v],
                    passing_capable=(cw >= TWO_WAY_MIN_CLEAR_WIDTH_M and ctype == "WIDE_CORRIDOR"),
                    reservation_policy=(
                        "EXCLUSIVE_OBB_BAY"
                        if is_term
                        else ("DIRECTIONAL_MUTEX" if is_nar else "DUAL_LANE_AUTONOMOUS")
                    ),
                    edges=edges,
                    mutex_groups=[str(lane["mutex_group"])] if lane.get("mutex_group") else [],
                )
                self.corridors[cid] = cdef
                for eu, ev in edges:
                    self.edge_to_corridor[(eu, ev)] = cid

        # Also map any remaining graph edges into nearest corridor by midpoint containment
        for u, v in self.traffic.graph.edges():
            if (u, v) in self.edge_to_corridor:
                continue
            wu, wv = self.traffic.waypoints[u], self.traffic.waypoints[v]
            mx, my = 0.5 * (wu.x + wv.x), 0.5 * (wu.y + wv.y)
            for cid, cdef in self.corridors.items():
                if self._point_in_poly(mx, my, cdef.polygon):
                    self.edge_to_corridor[(u, v)] = cid
                    if (u, v) not in cdef.edges:
                        cdef.edges.append((u, v))
                    break

    @staticmethod
    def _point_in_poly(x: float, y: float, poly: list[list[float]]) -> bool:
        if len(poly) < 3:
            return False
        xs = [p[0] for p in poly]
        ys = [p[1] for p in poly]
        return (min(xs) - 0.15) <= x <= (max(xs) + 0.15) and (min(ys) - 0.15) <= y <= (max(ys) + 0.15)

    def get_corridor_for_edge(self, u: str, v: str) -> CorridorDefinition | None:
        cid = self.edge_to_corridor.get((u, v)) or self.edge_to_corridor.get((v, u))
        return self.corridors.get(cid) if cid else None

    def get_corridor_for_point(self, x: float, y: float) -> CorridorDefinition | None:
        for cdef in self.corridors.values():
            if self._point_in_poly(x, y, cdef.polygon):
                return cdef
        return None

    def is_narrow_edge(self, u: str, v: str) -> bool:
        if (u, v) in self.traffic.narrow_edges or (v, u) in self.traffic.narrow_edges:
            return True
        cdef = self.get_corridor_for_edge(u, v)
        return bool(cdef and cdef.corridor_type == "NARROW_CORRIDOR")

    # --------------------------------------------------------------------------
    # Dynamic Blockage Lifecycle (Section 7)
    # --------------------------------------------------------------------------
    @staticmethod
    def _canon_edge(u: str, v: str, bidirectional: bool) -> tuple[str, str]:
        return (u, v) if (not bidirectional or u <= v) else (v, u)

    def report_blockage(
        self,
        u: str,
        v: str,
        state: str,
        reason: str,
        now_sim: float,
        owner_robot: str = "",
        bidirectional: bool = True,
        ttl_override_s: float | None = None,
        is_traffic_hint: bool = False,
    ) -> EdgeBlockageRecord | None:
        """
        Register or refresh a dynamic corridor blockage with explicit lifecycle classification.
        NEVER downgrades a ROBOT_FAULT or OPERATOR_BLOCK to TEMPORARY_OBSTACLE.
        ROBOT_TRAFFIC does NOT create a lane blockage record (it is transient AMR yield).
        """
        if state in (BLOCK_CLEAR, BLOCK_ROBOT_TRAFFIC):
            return None
        key = self._canon_edge(u, v, bidirectional)
        existing = self.blockages.get(key)
        # Never downgrade permanent blocks (ROBOT_FAULT / OPERATOR_BLOCK)
        if existing and existing.state in (BLOCK_ROBOT_FAULT, BLOCK_OPERATOR) and state not in (
            BLOCK_ROBOT_FAULT,
            BLOCK_OPERATOR,
        ):
            return existing

        if state == BLOCK_TEMPORARY:
            ttl = self.TEMP_OBSTACLE_TTL_S if ttl_override_s is None else ttl_override_s
        elif state == BLOCK_PERSISTENT:
            ttl = self.PERSISTENT_PROBE_TTL_S if ttl_override_s is None else ttl_override_s
        else:
            # ROBOT_FAULT & OPERATOR_BLOCK NEVER auto-expire!
            ttl = None

        cdef = self.get_corridor_for_edge(u, v)
        cid = cdef.corridor_id if cdef else ""

        if existing:
            # Escalate repeated temporary obstacles (or re-encountered CLEARING obstacles) -> PERSISTENT_BLOCKAGE
            if (
                existing.state == BLOCK_CLEARING
                or (existing.state == BLOCK_TEMPORARY and state == BLOCK_TEMPORARY and (now_sim - existing.created_sim_s) >= 12.0)
            ) and not is_traffic_hint:
                existing.state = BLOCK_PERSISTENT
                existing.ttl_s = self.PERSISTENT_PROBE_TTL_S
            else:
                existing.state = state
                existing.ttl_s = ttl
            existing.reason = reason or existing.reason
            existing.owner_robot = owner_robot or existing.owner_robot
            existing.last_confirmed_sim_s = now_sim
            existing.clearing_since_sim_s = 0.0
            existing.needs_verification = False
            existing.is_traffic_hint = existing.is_traffic_hint and is_traffic_hint
            rec = existing
        else:
            rec = EdgeBlockageRecord(
                edge=key,
                state=state,
                reason=reason,
                owner_robot=owner_robot,
                created_sim_s=now_sim,
                last_confirmed_sim_s=now_sim,
                ttl_s=ttl,
                bidirectional=bidirectional,
                corridor_id=cid,
                needs_verification=False,
                is_traffic_hint=is_traffic_hint,
            )
            self.blockages[key] = rec

        if cdef:
            cdef.blockage_state = rec.state
            cdef.blockage_reason = rec.reason
        return rec

    def clear_blockage(self, u: str, v: str, bidirectional: bool = True) -> bool:
        key = self._canon_edge(u, v, bidirectional)
        rec = self.blockages.pop(key, None)
        if rec is None:
            # Also try exact directed keys
            rec = self.blockages.pop((u, v), None) or self.blockages.pop((v, u), None)
        if rec is None:
            return False
        if rec.corridor_id and rec.corridor_id in self.corridors:
            # Keep corridor blocked if another edge in the same corridor is still blocked
            still = [r for r in self.blockages.values() if r.corridor_id == rec.corridor_id]
            if still:
                self.corridors[rec.corridor_id].blockage_state = still[0].state
                self.corridors[rec.corridor_id].blockage_reason = still[0].reason
            else:
                self.corridors[rec.corridor_id].blockage_state = BLOCK_CLEAR
                self.corridors[rec.corridor_id].blockage_reason = ""
        return True

    def clear_fault_blockages_for_robot(self, robot_id: str) -> list[tuple[str, str, bool]]:
        reopened: list[tuple[str, str, bool]] = []
        for key, rec in list(self.blockages.items()):
            if rec.state == BLOCK_ROBOT_FAULT and rec.owner_robot == robot_id:
                self.clear_blockage(key[0], key[1], bidirectional=rec.bidirectional)
                reopened.append((key[0], key[1], rec.bidirectional))
        return reopened

    def tick_blockages(self, now_sim: float) -> list[tuple[str, str, bool, str]]:
        """
        Phase 7.8.1 P0 Sensor-Verified Blockage Lifecycle:
          - Physical TEMPORARY_OBSTACLE / PERSISTENT_BLOCKAGE -> CLEARING (`needs_verification=True`)
            when TTL expires. NEVER auto-transitions CLEARING -> CLEAR on elapsed time alone!
            Must be explicitly verified clear via `confirm_edge_observed_clear()` using real
            LiDAR / costmap observation evidence!
          - Non-physical narrow traffic reroute hints (`is_traffic_hint=True`) may expire cleanly.
          - ROBOT_FAULT and OPERATOR_BLOCK NEVER auto-expire on TTL!
        Returns list of `(u, v, bidirectional, prev_reason)` edges that transitioned to CLEAR.
        """
        reopened: list[tuple[str, str, bool, str]] = []
        for key, rec in list(self.blockages.items()):
            if rec.state in (BLOCK_ROBOT_FAULT, BLOCK_OPERATOR) or rec.ttl_s is None:
                continue
            age = now_sim - rec.last_confirmed_sim_s
            if rec.is_traffic_hint and age >= rec.ttl_s:
                prev_reason = rec.reason
                self.clear_blockage(key[0], key[1], bidirectional=rec.bidirectional)
                reopened.append((key[0], key[1], rec.bidirectional, prev_reason))
                continue
            if rec.state in (BLOCK_TEMPORARY, BLOCK_PERSISTENT) and age >= rec.ttl_s:
                rec.state = BLOCK_CLEARING
                rec.needs_verification = True
                rec.clearing_since_sim_s = now_sim
                if rec.corridor_id and rec.corridor_id in self.corridors:
                    self.corridors[rec.corridor_id].blockage_state = BLOCK_CLEARING
        return reopened

    def confirm_edge_observed_clear(
        self,
        u: str,
        v: str,
        observer_robot: str,
        now_sim: float,
        evidence: str = "lidar_clear_observation",
        bidirectional: bool = True,
    ) -> tuple[bool, str]:
        """
        Reopen a physical blockage ONLY when backed by real sensor observation evidence
        (LiDAR / costmap scan confirming the corridor is physically unobstructed).
        NEVER clears ROBOT_FAULT or OPERATOR_BLOCK via passive observation.
        """
        key = self._canon_edge(u, v, bidirectional)
        rec = self.blockages.get(key) or self.blockages.get((u, v)) or self.blockages.get((v, u))
        if rec is None:
            return False, "not_blocked"
        if rec.state in (BLOCK_ROBOT_FAULT, BLOCK_OPERATOR):
            return False, f"locked_state:{rec.state}"
        if not evidence or not observer_robot:
            return False, "missing_observation_evidence"
        # Require minimum settle time after blockage creation (>= 3s) before passive clear
        if (now_sim - rec.last_confirmed_sim_s) < 3.0 and rec.state != BLOCK_CLEARING:
            return False, "too_recent_after_detection"
        prev_reason = rec.reason
        rec.last_verified_by = observer_robot
        rec.verification_evidence = evidence
        self.clear_blockage(rec.edge[0], rec.edge[1], bidirectional=rec.bidirectional)
        return True, f"verified_clear_by={observer_robot}({evidence}); prev={prev_reason}"

    def reconfirm_edge_blocked(
        self, u: str, v: str, observer_robot: str, now_sim: float, reason: str = ""
    ) -> EdgeBlockageRecord | None:
        """If an obstacle is still observed while in CLEARING, escalate to PERSISTENT_BLOCKAGE."""
        return self.report_blockage(
            u,
            v,
            state=BLOCK_PERSISTENT,
            reason=reason or f"OBSTACLE_STILL_PRESENT({observer_robot})",
            now_sim=now_sim,
            owner_robot=observer_robot,
            bidirectional=True,
        )

    def get_all_blocked_directed_edges(self) -> list[list[str]]:
        """Return every directed edge [u, v] currently blocked (including unverified CLEARING)."""
        pairs: set[tuple[str, str]] = set()
        for rec in self.blockages.values():
            if rec.state == BLOCK_CLEAR:
                continue
            u, v = rec.edge
            pairs.add((u, v))
            if rec.bidirectional:
                pairs.add((v, u))
        return [[u, v] for u, v in sorted(pairs)]

    # --------------------------------------------------------------------------
    # 3-Tier Narrow Corridor Control (Section 6: Prevent -> ETA Reroute -> Recovery)
    # --------------------------------------------------------------------------
    def evaluate_narrow_reroute(
        self,
        robot_id: str,
        current_wp: str,
        dest_wp: str,
        contested_narrow_edges: set[tuple[str, str]],
        estimated_wait_s: float,
        now_sim: float,
        battery_pct: float = 100.0,
        task_priority: int = 2,
    ) -> tuple[bool, list[str], dict[str, float]]:
        """
        Tier 2 (Reroute): Compare ETA_wait (continuing through narrow aisle) vs ETA_alt (bypassing
        contested narrow edges via parallel Wide Corridor), respecting cooldown & hysteresis.
        Returns `(should_reroute, alt_path_wps, metrics)`.
        """
        last_rr = self._last_reroute_sim_s.get(robot_id, -1e9)
        if (now_sim - last_rr) < self.REROUTE_COOLDOWN_S:
            return False, [], {"cooldown_remaining_s": round(self.REROUTE_COOLDOWN_S - (now_sim - last_rr), 1)}

        base_path = self.traffic.plan_route(current_wp, dest_wp)
        alt_path = self.traffic.plan_route(current_wp, dest_wp, blocked_edges=contested_narrow_edges)
        if not base_path or not alt_path or alt_path[-1] != dest_wp:
            return False, [], {}

        base_dist = self.traffic.route_distance(base_path)
        alt_dist = self.traffic.route_distance(alt_path)
        # Reject alt path if it was forced through a blocked edge (cost >= 1e6 -> route still uses contested edge)
        if any((a, b) in contested_narrow_edges for a, b in zip(alt_path, alt_path[1:])):
            return False, [], {}

        # Battery check: don't take a much longer detour if battery is tight (<30%)
        extra_dist = max(0.0, alt_dist - base_dist)
        if battery_pct < 30.0 and extra_dist > 10.0:
            return False, [], {"rejected": "low_battery_margin"}

        eta_wait_s = (base_dist / 0.45) + estimated_wait_s
        eta_alt_s = alt_dist / 0.52  # Wide corridors run faster (0.55 m/s) than narrow aisle (0.40 m/s)!
        # Priority weighting: high-priority tasks tolerate even less waiting
        priority_hyst = max(2.0, self.REROUTE_HYSTERESIS_S - (task_priority - 2) * 1.0)
        gain_s = eta_wait_s - eta_alt_s
        should = gain_s >= priority_hyst
        if should:
            self._last_reroute_sim_s[robot_id] = now_sim
        return should, alt_path if should else [], {
            "eta_wait_s": round(eta_wait_s, 1),
            "eta_alt_s": round(eta_alt_s, 1),
            "gain_s": round(gain_s, 1),
            "extra_dist_m": round(extra_dist, 2),
        }

    def plan_narrow_recovery(
        self,
        robot_a: str,
        robot_b: str,
        poses: dict[str, tuple[float, float]],
        priorities: dict[str, int],
        progress: dict[str, float],
        rear_clearances: dict[str, float],
        corridor_id: str = "NARROW_AISLE_1",
        mutex_group: str = "large_narrow_m",
    ) -> NarrowRecoveryPlan:
        """
        Tier 3 (Recovery): Consistent deterministic yielder selection + safe nearest holding point
        + rear-clearance verification + bounded retries (escalates to OPERATOR_ASSIST_REQUIRED after max_retries).
        """
        # Consistent deterministic policy: lower priority yields; tie-break by lower progress, then higher robot ID
        key_a = (priorities.get(robot_a, 2), progress.get(robot_a, 0.0), -int(robot_a.split("_")[-1]) if robot_a.split("_")[-1].isdigit() else 0)
        key_b = (priorities.get(robot_b, 2), progress.get(robot_b, 0.0), -int(robot_b.split("_")[-1]) if robot_b.split("_")[-1].isdigit() else 0)
        if key_a <= key_b:
            yielder, keeper = robot_a, robot_b
        else:
            yielder, keeper = robot_b, robot_a

        retries = self._recovery_retries.get(yielder, 0)
        if retries >= self.MAX_RECOVERY_RETRIES:
            return NarrowRecoveryPlan(
                yield_robot_id=yielder,
                hold_waypoint="",
                other_robot_id=keeper,
                corridor_id=corridor_id,
                mutex_group=mutex_group,
                needs_backup=False,
                safe_to_execute=False,
                reason=f"OPERATOR_ASSIST_REQUIRED: {yielder} exceeded max narrow recovery retries ({self.MAX_RECOVERY_RETRIES})",
            )

        # Find nearest un-mutexed holding point outside narrow aisle (away from keeper)
        yx, yy = poses.get(yielder, (10.5, 9.0))
        kx, ky = poses.get(keeper, (10.5, 15.0))
        hold_cands = [
            wp
            for wp in self.traffic.waypoints.values()
            if wp.is_intersection and not wp.is_narrow_aisle
        ]
        # Prefer holding points further from keeper than yielder is, closest to yielder
        best_hold = ""
        best_score = float("inf")
        for wp in hold_cands:
            d_y = math.hypot(wp.x - yx, wp.y - yy)
            d_k = math.hypot(wp.x - kx, wp.y - ky)
            if d_k < 2.2:
                continue
            score = d_y - 0.15 * min(10.0, d_k)
            if score < best_score:
                best_score = score
                best_hold = wp.wp_id

        rear_m = rear_clearances.get(yielder, 1.0)
        needs_backup = abs(yx - 10.5) < 0.65 and (4.3 <= yy <= 7.7 or 10.3 <= yy <= 13.7 or 16.3 <= yy <= 19.7)
        safe = bool(best_hold) and ((not needs_backup) or rear_m >= 0.65)
        if safe:
            self._recovery_retries[yielder] = retries + 1
        return NarrowRecoveryPlan(
            yield_robot_id=yielder,
            hold_waypoint=best_hold,
            other_robot_id=keeper,
            corridor_id=corridor_id,
            mutex_group=mutex_group,
            needs_backup=needs_backup,
            safe_to_execute=safe,
            reason=(
                f"{yielder} yielding to {keeper} -> escape to {best_hold}"
                if safe
                else f"OPERATOR_ASSIST_REQUIRED: insufficient rear clearance ({rear_m:.2f}m < 0.65m) in narrow corridor"
            ),
        )

    def reset_recovery_retries(self, robot_id: str) -> None:
        self._recovery_retries.pop(robot_id, None)

    def snapshot(self) -> dict[str, Any]:
        return {
            "geometry_spec": {
                "robot_width_m": ROBOT_WIDTH_M,
                "robot_length_m": ROBOT_LENGTH_M,
                "two_way_min_clear_width_m": TWO_WAY_MIN_CLEAR_WIDTH_M,
                "one_way_min_clear_width_m": ONE_WAY_MIN_CLEAR_WIDTH_M,
                "wide_dual_lane_separation_m": 1.20,
            },
            "corridors": [c.to_dict() for c in self.corridors.values()],
            "blockages": [b.to_dict() for b in self.blockages.values()],
            "active_blockage_count": len(self.blockages),
        }
