"""
Unified Physical & Logical Station Resource Manager (`amr_fleet_adapter`).

Phase 7.4 P0 Fix — Single Source of Truth for Charging Bays & Waiting Bays:
  - Strictly separates:
      1. Logical reservation (`reserved_by`, `mission_id`, `reservation_time`)
      2. Physical occupancy (`occupied_by`, detected from robot pose + yaw + footprint OBB)
      3. Operational state (`AVAILABLE`, `RESERVED`, `OCCUPIED`, `CHARGING`, `VACATING`, `BLOCKED`)
  - A bay is `AVAILABLE` ONLY when:
      * No valid reservation exists
      * No robot footprint physically overlaps the bay docking zone (with hysteresis)
      * No robot is vacating from it (must clear full footprint + safety clearance first)
      * No robot is actively navigating toward it
      * Not faulted/blocked and reachable in the directed navigation graph
  - Uses directed navigation-graph route cost (via TrafficCoordinator) instead of naive Euclidean
    distance when selecting the best charger or waiting bay.
  - Manages a prioritized anti-starvation charging queue when all chargers are busy.
  - Protects against stale async callbacks using unique `mission_id` reservation tokens.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Any

from amr_fleet_adapter.traffic_coordinator import TrafficCoordinator


# Valid operational states for managed stations (chargers & waiting bays)
STATUS_AVAILABLE = "AVAILABLE"
STATUS_RESERVED = "RESERVED"
STATUS_OCCUPIED = "OCCUPIED"
STATUS_CHARGING = "CHARGING"
STATUS_VACATING = "VACATING"
STATUS_BLOCKED = "BLOCKED"


@dataclass
class StationResource:
    station_id: str
    station_type: str  # "charger" | "waiting" | "inbound" | "sorting"
    x: float
    y: float
    yaw: float = 0.0
    status: str = STATUS_AVAILABLE
    reserved_by: str = ""
    occupied_by: str = ""
    mission_id: str = ""
    reservation_time: float = 0.0
    last_update: float = 0.0
    blocked_reason: str = ""
    vacate_started_time: float = 0.0
    manually_disabled: bool = False

    def to_charger_dict(self) -> dict[str, Any]:
        return {
            "charger_id": self.station_id,
            "x": round(self.x, 3),
            "y": round(self.y, 3),
            "status": self.status,
            "reserved_by": self.reserved_by,
            "occupied_by": self.occupied_by,
            "mission_id": self.mission_id,
            "reservation_time": round(self.reservation_time, 3),
            "last_update": round(self.last_update, 3),
            "blocked_reason": self.blocked_reason,
        }

    def to_wait_dict(self) -> dict[str, Any]:
        return {
            "station_id": self.station_id,
            "x": round(self.x, 3),
            "y": round(self.y, 3),
            "status": self.status,
            "reserved_by": self.reserved_by,
            "occupied_by": self.occupied_by,
            "mission_id": self.mission_id,
            "reservation_time": round(self.reservation_time, 3),
            "last_update": round(self.last_update, 3),
            "blocked_reason": self.blocked_reason,
        }


@dataclass
class RobotResourceView:
    """Minimal robot state snapshot needed to reconcile physical & logical station ownership."""

    robot_id: str
    x: float
    y: float
    yaw: float
    battery_pct: float = 100.0
    is_charging: bool = False
    state: str = "IDLE"
    connected: bool = True
    software_stopped: bool = False
    decommissioned: bool = False
    has_payload: bool = False
    active_task_id: str = ""
    active_task_is_charging: bool = False
    assigned_charger: str = ""
    charge_mission_id: str = ""
    charge_complete_pending_vacate: bool = False
    vacating_from_charger: str = ""
    vacating_to_wp: str = ""
    wait_mission_id: str = ""
    target_wp: str = ""
    nav_dest_name: str = ""
    current_wp: str = ""


@dataclass
class ChargingQueueEntry:
    robot_id: str
    requested_at_sim_s: float
    is_manual: bool = False
    battery_pct: float = 25.0

    def effective_priority_key(self, now_sim: float) -> tuple[int, float, float]:
        """
        Lower tuple sorts first (highest priority):
          - Band 0: critically low battery (<= 15%)
          - Band 1: low battery (<= 25%) or starved wait (> 180s)
          - Band 2: normal/manual request
        Within each band, lower battery wins with anti-starvation aging (-0.5% per 30s waited).
        """
        waited_s = max(0.0, now_sim - self.requested_at_sim_s)
        aged_bat = self.battery_pct - (waited_s / 30.0) * 0.5
        if self.battery_pct <= 15.0:
            band = 0
        elif self.battery_pct <= 25.0 or waited_s >= 180.0:
            band = 1
        else:
            band = 2
        return (band, aged_bat, self.requested_at_sim_s)


class StationResourceManager:
    """
    Unified atomic resource manager for charging bays and waiting bays.

    Physical footprint geometry (consistent with TrafficCoordinator & URDF):
      - Robot chassis: 0.42m x 0.36m (half_l=0.21m, half_w=0.18m)
      - Docking / parking bay pad: 0.70m x 0.70m (half=0.35m)
      - Enter physical occupancy threshold: OBB-to-bay SAT gap <= 0.15m (~0.71m center dist)
      - Full exit clearance threshold (VACATING -> AVAILABLE): OBB-to-bay SAT gap >= 0.25m (~0.81m center dist)
        * Guarantees entire robot footprint + 0.25m safety buffer cleared the bay,
          while remaining well inside the 1.5m bay-to-highway spur (highway gap ~0.94m).
    """

    DOCK_HALF_L_M = 0.35
    DOCK_HALF_W_M = 0.35
    ENTER_OBB_GAP_M = 0.15
    EXIT_OBB_GAP_M = 0.25
    ROBOT_HALF_L_M = TrafficCoordinator.ROBOT_HALF_LENGTH_M
    ROBOT_HALF_W_M = TrafficCoordinator.ROBOT_HALF_WIDTH_M

    def __init__(
        self,
        traffic: TrafficCoordinator,
        charger_stations: list[str],
        waiting_stations: list[str],
        inbound_stations: list[str] | None = None,
        sorting_stations: list[str] | None = None,
    ) -> None:
        self.traffic = traffic
        self.charger_ids = list(sorted(charger_stations))
        self.waiting_ids = list(sorted(waiting_stations))
        self.inbound_ids = list(sorted(inbound_stations or []))
        self.sorting_ids = list(sorted(sorting_stations or []))
        self._mission_seq = 0

        self.chargers: dict[str, StationResource] = {}
        for cid in self.charger_ids:
            wp = self.traffic.waypoints[cid]
            self.chargers[cid] = StationResource(
                station_id=cid,
                station_type="charger",
                x=wp.x,
                y=wp.y,
                yaw=wp.yaw,
            )

        self.waiting_bays: dict[str, StationResource] = {}
        for wid in self.waiting_ids:
            wp = self.traffic.waypoints[wid]
            self.waiting_bays[wid] = StationResource(
                station_id=wid,
                station_type="waiting",
                x=wp.x,
                y=wp.y,
                yaw=wp.yaw,
            )

        self.work_stations: dict[str, StationResource] = {}
        for sid in self.inbound_ids:
            wp = self.traffic.waypoints[sid]
            self.work_stations[sid] = StationResource(
                station_id=sid,
                station_type="inbound",
                x=wp.x,
                y=wp.y,
                yaw=wp.yaw,
            )
        for sid in self.sorting_ids:
            wp = self.traffic.waypoints[sid]
            self.work_stations[sid] = StationResource(
                station_id=sid,
                station_type="sorting",
                x=wp.x,
                y=wp.y,
                yaw=wp.yaw,
            )

        self.charging_queue: dict[str, ChargingQueueEntry] = {}  # robot_id -> entry
        self.double_booking_violations: int = 0
        self.false_available_violations: int = 0

    def next_mission_token(self, prefix: str = "res") -> str:
        self._mission_seq += 1
        return f"{prefix}-{self._mission_seq:05d}"

    # --------------------------------------------------------------------------
    # Exact 2D Footprint-vs-Docking-Bay SAT Gap
    # --------------------------------------------------------------------------
    def robot_bay_clearance_m(self, rx: float, ry: float, ryaw: float, res: StationResource) -> float:
        """
        Signed 2D OBB SAT separation between robot chassis (0.42x0.36m) and station pad (0.70x0.70m).
        <= 0.0 means physical footprint overlap with docking pad.
        >= EXIT_OBB_GAP_M (0.25m) means entire robot footprint cleared pad with >= 0.25m safety margin.
        """
        ca, sa = math.cos(ryaw), math.sin(ryaw)
        cb, sb = math.cos(res.yaw), math.sin(res.yaw)
        dx = res.x - rx
        dy = res.y - ry
        axes = (
            (ca, sa),
            (-sa, ca),
            (cb, sb),
            (-sb, cb),
        )
        max_gap = -float("inf")
        for ax, ay in axes:
            center_proj = abs(dx * ax + dy * ay)
            rad_robot = self.ROBOT_HALF_L_M * abs(ca * ax + sa * ay) + self.ROBOT_HALF_W_M * abs(-sa * ax + ca * ay)
            rad_bay = self.DOCK_HALF_L_M * abs(cb * ax + sb * ay) + self.DOCK_HALF_W_M * abs(-sb * ax + cb * ay)
            gap = center_proj - (rad_robot + rad_bay)
            if gap > max_gap:
                max_gap = gap
        return max_gap

    # Broad-phase AABB half-extent (robot 0.21m + bay 0.35m + exit buffer 0.25m = 0.81m; 1.25m is conservative & exact!)
    BROAD_PHASE_M = 1.25

    def is_robot_in_bay(
        self, rx: float, ry: float, ryaw: float, res: StationResource, currently_occupying: bool = False
    ) -> bool:
        if abs(rx - res.x) > self.BROAD_PHASE_M or abs(ry - res.y) > self.BROAD_PHASE_M:
            return False
        gap = self.robot_bay_clearance_m(rx, ry, ryaw, res)
        if currently_occupying:
            # Hysteresis: remain physically occupied until full footprint + 0.25m clearance exits!
            return gap < self.EXIT_OBB_GAP_M
        return gap <= self.ENTER_OBB_GAP_M

    def _is_station_graph_reachable(self, station_id: str) -> bool:
        g = self.traffic.graph
        if station_id not in g:
            return False
        return g.in_degree(station_id) > 0 and g.out_degree(station_id) > 0

    def _route_cost(
        self,
        start_wp: str,
        goal_wp: str,
        avoid_waypoints: set[str] | None = None,
    ) -> float | None:
        """Compute directed navigation-graph route cost; returns None if unreachable."""
        if not start_wp or start_wp not in self.traffic.waypoints or goal_wp not in self.traffic.waypoints:
            return None
        if start_wp == goal_wp:
            return 0.0
        route = self.traffic.plan_route(start_wp, goal_wp, avoid_waypoints=avoid_waypoints)
        if not route or route[-1] != goal_wp:
            return None
        # Reject routes forced through blocked_zones (edge_cost=1e6)
        blocked = set(self.traffic.blocked_zones.keys()) - {start_wp, goal_wp}
        if any(wp in blocked for wp in route[1:-1]):
            return None
        return self.traffic.route_distance(route)

    # --------------------------------------------------------------------------
    # Continuous Physical & Logical State Reconciliation (called every tick)
    # --------------------------------------------------------------------------
    def reconcile(
        self,
        robots: dict[str, RobotResourceView],
        now_sim: float,
    ) -> list[tuple[str, str, str]]:
        """
        Reconcile all charger & waiting bay statuses against live robot poses, footprints,
        faults, active missions, and vacating progress.
        Returns a list of notable transitions: `(station_id, event_type, message)`.
        """
        transitions: list[tuple[str, str, str]] = []

        # Reconcile chargers
        for cid, res in self.chargers.items():
            transitions.extend(self._reconcile_single(res, robots, now_sim, is_charger=True))

        # Reconcile waiting bays
        for wid, res in self.waiting_bays.items():
            transitions.extend(self._reconcile_single(res, robots, now_sim, is_charger=False))

        # Reconcile work stations (INBOUND_* & SORTING_*) with identical OBB physical footprint hysteresis!
        for sid, res in self.work_stations.items():
            transitions.extend(self._reconcile_single(res, robots, now_sim, is_charger=False))

        # Update battery snapshots in charging queue & prune invalid/already-charging robots
        for rid in list(self.charging_queue.keys()):
            rv = robots.get(rid)
            if rv is None or rv.is_charging or rv.active_task_is_charging:
                del self.charging_queue[rid]
                continue
            self.charging_queue[rid].battery_pct = rv.battery_pct

        return transitions

    def _reconcile_single(
        self,
        res: StationResource,
        robots: dict[str, RobotResourceView],
        now_sim: float,
        is_charger: bool,
    ) -> list[tuple[str, str, str]]:
        transitions: list[tuple[str, str, str]] = []
        prev_status = res.status
        prev_occ = res.occupied_by

        # 1. Determine physical occupant via exact 2D OBB footprint check (with hysteresis)
        phys_candidates: list[tuple[float, str]] = []
        for rid, rv in robots.items():
            was_occ = (prev_occ == rid)
            if self.is_robot_in_bay(rv.x, rv.y, rv.yaw, res, currently_occupying=was_occ):
                gap = self.robot_bay_clearance_m(rv.x, rv.y, rv.yaw, res)
                phys_candidates.append((gap, rid))

        phys_candidates.sort(key=lambda item: item[0])
        phys_occ = phys_candidates[0][1] if phys_candidates else ""
        res.occupied_by = phys_occ

        # 2. Check manual disable or graph unreachability
        if res.manually_disabled:
            res.status = STATUS_BLOCKED
            res.blocked_reason = res.blocked_reason or "Manually disabled"
            res.last_update = now_sim
            return transitions

        if not self._is_station_graph_reachable(res.station_id):
            res.status = STATUS_BLOCKED
            res.blocked_reason = "Unreachable in navigation graph"
            res.last_update = now_sim
            return transitions

        # 3. Check if physical occupant is faulted / disconnected / software-stopped -> BLOCKED (NEVER release!)
        if phys_occ:
            occ_rv = robots[phys_occ]
            if (
                not occ_rv.connected
                or occ_rv.software_stopped
                or occ_rv.state in ("FAULT", "SAFE_STOP")
                or occ_rv.decommissioned
            ):
                res.status = STATUS_BLOCKED
                res.blocked_reason = (
                    f"Occupied by unavailable robot {phys_occ} "
                    f"(state={occ_rv.state}, connected={occ_rv.connected}, stopped={occ_rv.software_stopped})"
                )
                res.last_update = now_sim
                if prev_status != STATUS_BLOCKED:
                    transitions.append((res.station_id, "BLOCKED", f"{res.station_id} BLOCKED by {phys_occ}"))
                return transitions

            # Physical occupant is healthy -> determine CHARGING / VACATING / OCCUPIED
            res.blocked_reason = ""
            if is_charger and (occ_rv.is_charging or occ_rv.state == "CHARGING"):
                res.status = STATUS_CHARGING
                if not res.reserved_by:
                    res.reserved_by = phys_occ
                    res.reservation_time = res.reservation_time or now_sim
            elif is_charger and (
                occ_rv.charge_complete_pending_vacate
                or occ_rv.vacating_from_charger == res.station_id
                or bool(occ_rv.vacating_to_wp)
                or (
                    bool(occ_rv.active_task_id)
                    and not occ_rv.active_task_is_charging
                    and occ_rv.target_wp != res.station_id
                )
            ):
                res.status = STATUS_VACATING
                if res.vacate_started_time <= 0.0:
                    res.vacate_started_time = now_sim
                if prev_status != STATUS_VACATING:
                    transitions.append(
                        (res.station_id, "VACATING", f"{phys_occ} finished at {res.station_id} -> VACATING")
                    )
            elif (not is_charger) and (
                (bool(occ_rv.active_task_id) and occ_rv.target_wp != res.station_id)
                or (bool(occ_rv.vacating_to_wp) and occ_rv.vacating_to_wp != res.station_id)
                or (bool(occ_rv.target_wp) and occ_rv.target_wp != res.station_id)
            ):
                res.status = STATUS_VACATING
                if res.vacate_started_time <= 0.0:
                    res.vacate_started_time = now_sim
            else:
                res.status = STATUS_OCCUPIED
                # If a waiting bay is physically occupied by a parked robot, clear obsolete inbound reservation if matched
                if not is_charger and res.reserved_by == phys_occ:
                    res.mission_id = occ_rv.wait_mission_id or res.mission_id

            # If another robot somehow holds a stale reservation on a bay physically occupied by phys_occ,
            # do NOT mark available; keep occupied/blocked awareness.
            res.last_update = now_sim
            return transitions

        # 4. Bay is PHYSICALLY EMPTY (footprint verified >= EXIT_OBB_GAP_M clear!)
        res.blocked_reason = ""

        # If it was VACATING or previously physically occupied by someone who has now fully cleared:
        if prev_occ and (prev_status == STATUS_VACATING or (res.reserved_by == prev_occ and self._robot_no_longer_targeting(robots.get(prev_occ), res.station_id, is_charger))):
            if res.reserved_by == prev_occ:
                res.reserved_by = ""
                res.mission_id = ""
                res.reservation_time = 0.0
            res.vacate_started_time = 0.0
            transitions.append(
                (
                    res.station_id,
                    "RELEASED",
                    f"{res.station_id} physically cleared by {prev_occ} (footprint gap >= {self.EXIT_OBB_GAP_M:.2f}m) -> AVAILABLE",
                )
            )

        # Validate any existing logical reservation while physically empty
        if res.reserved_by:
            owner_rv = robots.get(res.reserved_by)
            if owner_rv is None:
                res.reserved_by = ""
                res.mission_id = ""
                res.reservation_time = 0.0
            else:
                owner_unavailable = (
                    not owner_rv.connected
                    or owner_rv.software_stopped
                    or owner_rv.state in ("FAULT", "SAFE_STOP")
                    or owner_rv.decommissioned
                )
                if owner_unavailable:
                    # Robot is NOT physically in the bay and is unavailable -> safe to release reservation!
                    old_owner = res.reserved_by
                    res.reserved_by = ""
                    res.mission_id = ""
                    res.reservation_time = 0.0
                    res.vacate_started_time = 0.0
                    transitions.append(
                        (
                            res.station_id,
                            "RELEASED",
                            f"Released empty {res.station_id} reservation from unavailable {old_owner}",
                        )
                    )
                elif self._robot_no_longer_targeting(owner_rv, res.station_id, is_charger):
                    # Grace window 4.0s right after reservation while RMF/preempt ACK is in flight
                    if (now_sim - res.reservation_time) > 4.0:
                        old_owner = res.reserved_by
                        res.reserved_by = ""
                        res.mission_id = ""
                        res.reservation_time = 0.0
                        res.vacate_started_time = 0.0
                        transitions.append(
                            (
                                res.station_id,
                                "RELEASED",
                                f"Released stale reservation on empty {res.station_id} (former owner {old_owner})",
                            )
                        )

        # Safety net: if any healthy robot is actively navigating directly to this bay without a reservation, reflect RESERVED
        if not res.reserved_by:
            for rid, rv in robots.items():
                if rv.target_wp == res.station_id or rv.nav_dest_name == res.station_id:
                    if is_charger and (rv.active_task_is_charging or rv.assigned_charger == res.station_id):
                        res.reserved_by = rid
                        res.reservation_time = now_sim
                        break
                    if (not is_charger) and rv.vacating_to_wp == res.station_id:
                        res.reserved_by = rid
                        res.reservation_time = now_sim
                        break

        res.status = STATUS_RESERVED if res.reserved_by else STATUS_AVAILABLE
        if res.status == STATUS_AVAILABLE:
            res.vacate_started_time = 0.0
        res.last_update = now_sim
        return transitions

    @staticmethod
    def _robot_no_longer_targeting(rv: RobotResourceView | None, station_id: str, is_charger: bool) -> bool:
        if rv is None:
            return True
        if is_charger:
            return (
                rv.assigned_charger != station_id
                and rv.target_wp != station_id
                and rv.nav_dest_name != station_id
                and not rv.is_charging
            )
        return (
            rv.vacating_to_wp != station_id
            and rv.target_wp != station_id
            and rv.nav_dest_name != station_id
        )

    # --------------------------------------------------------------------------
    # Atomic Allocation & Reservation (Chargers & Waiting Bays)
    # --------------------------------------------------------------------------
    def is_bay_truly_available(
        self,
        res: StationResource,
        robots: dict[str, RobotResourceView],
    ) -> bool:
        """Strict availability invariant: NO reservation, NO physical occupant, NOT vacating/blocked, NO inbound robot."""
        if res.status != STATUS_AVAILABLE:
            return False
        if res.reserved_by or res.occupied_by or res.manually_disabled:
            return False
        if not self._is_station_graph_reachable(res.station_id):
            return False
        for rv in robots.values():
            if self.is_robot_in_bay(rv.x, rv.y, rv.yaw, res, currently_occupying=False):
                return False
            if rv.target_wp == res.station_id or rv.nav_dest_name == res.station_id:
                return False
            if res.station_type == "charger" and rv.assigned_charger == res.station_id:
                return False
            if res.station_type == "waiting" and rv.vacating_to_wp == res.station_id:
                return False
        return True

    def allocate_charger(
        self,
        robot_id: str,
        start_wp: str,
        robots: dict[str, RobotResourceView],
        now_sim: float,
        preferred_charger: str = "",
        avoid_chargers: set[str] | None = None,
    ) -> tuple[str | None, str]:
        """
        Atomically select & reserve the optimal AVAILABLE charger using directed nav-graph route cost.
        Returns `(charger_id, mission_id)` or `(None, "")`.
        """
        avoid = avoid_chargers or set()

        # Idempotent: if robot already owns a valid non-avoided charger reservation OR is already physically
        # parked inside an unreserved charger bay, reuse that bay cleanly!
        for cid, res in self.chargers.items():
            if cid in avoid or res.status == STATUS_BLOCKED:
                continue
            owns_res = res.reserved_by == robot_id and (not res.occupied_by or res.occupied_by == robot_id)
            already_docked_free = res.occupied_by == robot_id and (not res.reserved_by or res.reserved_by == robot_id)
            if owns_res or already_docked_free:
                res.reserved_by = robot_id
                if not res.mission_id:
                    res.mission_id = self.next_mission_token("chg")
                res.reservation_time = now_sim
                res.last_update = now_sim
                if not res.occupied_by:
                    res.status = STATUS_RESERVED
                return cid, res.mission_id

        # Collect genuinely available & reachable chargers scored by directed nav-graph route distance
        scored: list[tuple[float, str]] = []
        occupied_non_target_wps = {
            r.station_id for r in self.chargers.values() if r.occupied_by or r.status == STATUS_BLOCKED
        }
        for cid, res in self.chargers.items():
            if cid in avoid:
                continue
            if not self.is_bay_truly_available(res, robots):
                continue
            cost = self._route_cost(start_wp, cid, avoid_waypoints=occupied_non_target_wps - {cid})
            if cost is None:
                continue
            # Small tie-break preference for robot's nominal charger only if distance is essentially tied
            if cid == preferred_charger:
                cost = max(0.0, cost - 0.25)
            scored.append((cost, cid))

        if not scored:
            return None, ""

        scored.sort(key=lambda item: (item[0], item[1]))
        chosen_id = scored[0][1]
        chosen = self.chargers[chosen_id]
        token = self.next_mission_token("chg")
        chosen.reserved_by = robot_id
        chosen.mission_id = token
        chosen.status = STATUS_RESERVED
        chosen.reservation_time = now_sim
        chosen.last_update = now_sim
        return chosen_id, token

    def allocate_wait_bay(
        self,
        robot_id: str,
        start_wp: str,
        robots: dict[str, RobotResourceView],
        now_sim: float,
        avoid_bays: set[str] | None = None,
    ) -> tuple[str | None, str]:
        """
        Atomically select & reserve the optimal AVAILABLE waiting bay (`WAIT_*`) using directed graph cost.
        NEVER falls back to an occupied/reserved waiting bay!
        Returns `(wait_id, mission_id)` or `(None, "")`.
        """
        avoid = avoid_bays or set()

        # Idempotent check
        for wid, res in self.waiting_bays.items():
            if wid in avoid or res.status == STATUS_BLOCKED:
                continue
            if res.reserved_by == robot_id and (not res.occupied_by or res.occupied_by == robot_id):
                if not res.mission_id:
                    res.mission_id = self.next_mission_token("wait")
                res.reservation_time = now_sim
                res.last_update = now_sim
                if not res.occupied_by:
                    res.status = STATUS_RESERVED
                return wid, res.mission_id

        scored: list[tuple[float, str]] = []
        blocked_waits = {
            r.station_id for r in self.waiting_bays.values() if r.occupied_by or r.status == STATUS_BLOCKED
        }
        for wid, res in self.waiting_bays.items():
            if wid in avoid:
                continue
            if not self.is_bay_truly_available(res, robots):
                continue
            cost = self._route_cost(start_wp, wid, avoid_waypoints=blocked_waits - {wid})
            if cost is None:
                continue
            scored.append((cost, wid))

        if not scored:
            return None, ""

        scored.sort(key=lambda item: (item[0], item[1]))
        chosen_id = scored[0][1]
        chosen = self.waiting_bays[chosen_id]
        token = self.next_mission_token("wait")
        chosen.reserved_by = robot_id
        chosen.mission_id = token
        chosen.status = STATUS_RESERVED
        chosen.reservation_time = now_sim
        chosen.last_update = now_sim
        return chosen_id, token

    # --------------------------------------------------------------------------
    # Lifecycle Transitions (Vacating, Token-Guarded Release, Native Claim)
    # --------------------------------------------------------------------------
    def mark_charger_vacating(self, charger_id: str, robot_id: str, now_sim: float) -> None:
        """
        Called when charging finishes: keeps physical occupancy active and sets status=VACATING.
        NEVER marks AVAILABLE here — only `reconcile()` releases once footprint clears!
        """
        res = self.chargers.get(charger_id)
        if not res:
            return
        res.status = STATUS_VACATING
        res.vacate_started_time = now_sim
        res.last_update = now_sim
        if not res.occupied_by:
            res.occupied_by = robot_id
        if res.reserved_by == robot_id:
            # Keep reserved_by while physically vacating so nobody can steal it mid-departure
            res.reserved_by = robot_id

    def release_charger_reservation(
        self,
        charger_id: str,
        robot_id: str,
        now_sim: float,
        mission_id: str = "",
        robots: dict[str, RobotResourceView] | None = None,
    ) -> bool:
        """
        Safely revoke a logical charger reservation (e.g., on direct request rejection, cancel, or nav failure).
        - Token guard: if `mission_id` is provided and doesn't match `res.mission_id`, IGNORE stale callback!
        - Physical guard: if robot is STILL physically inside the bay, NEVER set AVAILABLE -> keep OCCUPIED/VACATING!
        """
        res = self.chargers.get(charger_id)
        if not res:
            return False
        if res.reserved_by != robot_id:
            return False
        if mission_id and res.mission_id and res.mission_id != mission_id:
            return False  # Stale callback from an older mission!

        # Check live physical presence before ever allowing AVAILABLE
        physically_present = (res.occupied_by == robot_id)
        if robots and robot_id in robots:
            rv = robots[robot_id]
            physically_present = self.is_robot_in_bay(rv.x, rv.y, rv.yaw, res, currently_occupying=physically_present)

        if physically_present:
            res.occupied_by = robot_id
            res.status = STATUS_VACATING if res.status == STATUS_VACATING else STATUS_OCCUPIED
            res.mission_id = ""
            res.last_update = now_sim
            return False  # Cannot release to AVAILABLE while robot footprint is inside bay!

        res.reserved_by = ""
        res.mission_id = ""
        res.reservation_time = 0.0
        res.vacate_started_time = 0.0
        if not res.occupied_by and res.status != STATUS_BLOCKED:
            res.status = STATUS_AVAILABLE
        res.last_update = now_sim
        return True

    def release_wait_reservation(
        self,
        wait_id: str,
        robot_id: str,
        now_sim: float,
        mission_id: str = "",
        robots: dict[str, RobotResourceView] | None = None,
    ) -> bool:
        res = self.waiting_bays.get(wait_id)
        if not res or res.reserved_by != robot_id:
            return False
        if mission_id and res.mission_id and res.mission_id != mission_id:
            return False

        physically_present = (res.occupied_by == robot_id)
        if robots and robot_id in robots:
            rv = robots[robot_id]
            physically_present = self.is_robot_in_bay(rv.x, rv.y, rv.yaw, res, currently_occupying=physically_present)

        if physically_present:
            res.occupied_by = robot_id
            res.status = STATUS_OCCUPIED
            res.mission_id = ""
            res.last_update = now_sim
            return False

        res.reserved_by = ""
        res.mission_id = ""
        res.reservation_time = 0.0
        if not res.occupied_by and res.status != STATUS_BLOCKED:
            res.status = STATUS_AVAILABLE
        res.last_update = now_sim
        return True

    def claim_native_charger(
        self,
        charger_id: str,
        robot_id: str,
        now_sim: float,
    ) -> tuple[bool, str]:
        """
        Safe claim when native Open-RMF docks a robot at a charger:
        REFUSES to overwrite another robot's active reservation or physical occupancy!
        """
        res = self.chargers.get(charger_id)
        if not res or res.status == STATUS_BLOCKED:
            return False, ""
        if res.reserved_by and res.reserved_by != robot_id:
            return False, ""
        if res.occupied_by and res.occupied_by != robot_id:
            return False, ""
        token = res.mission_id or self.next_mission_token("native-chg")
        res.reserved_by = robot_id
        res.occupied_by = robot_id
        res.mission_id = token
        res.status = STATUS_CHARGING
        res.reservation_time = res.reservation_time or now_sim
        res.last_update = now_sim
        return True, token

    def get_robot_charger(self, robot_id: str) -> str:
        for cid, res in self.chargers.items():
            if res.reserved_by == robot_id or res.occupied_by == robot_id:
                return cid
        return ""

    def get_physically_occupied_charger(self, robot_id: str) -> str:
        for cid, res in self.chargers.items():
            if res.occupied_by == robot_id:
                return cid
        return ""

    def set_station_disabled(self, station_id: str, disabled: bool, reason: str = "", now_sim: float = 0.0) -> bool:
        res = (
            self.chargers.get(station_id)
            or self.waiting_bays.get(station_id)
            or self.work_stations.get(station_id)
        )
        if not res:
            return False
        res.manually_disabled = disabled
        res.blocked_reason = reason if disabled else ""
        if disabled:
            res.status = STATUS_BLOCKED
        res.last_update = now_sim
        return True

    def is_work_station_physically_busy(self, station_id: str) -> bool:
        """
        Return True if an INBOUND_* or SORTING_* bay is physically occupied, vacating, or blocked.
        Ensures NO second robot is dispatched to a work bay before the previous robot's footprint
        has fully cleared (`EXIT_OBB_GAP_M = 0.25m`)!
        """
        res = self.work_stations.get(station_id)
        if not res:
            return False
        return bool(
            res.occupied_by
            or res.manually_disabled
            or res.status in (STATUS_OCCUPIED, STATUS_VACATING, STATUS_BLOCKED)
        )

    def get_work_station_occupant(self, station_id: str) -> str:
        res = self.work_stations.get(station_id)
        return res.occupied_by if res else ""

    def work_stations_snapshot(self) -> dict[str, dict[str, Any]]:
        return {
            sid: {
                **self.work_stations[sid].to_wait_dict(),
                "station_type": self.work_stations[sid].station_type,
            }
            for sid in (self.inbound_ids + self.sorting_ids)
            if sid in self.work_stations
        }

    # --------------------------------------------------------------------------
    # Prioritized Anti-Starvation Charging Queue
    # --------------------------------------------------------------------------
    def enqueue_for_charging(
        self,
        robot_id: str,
        battery_pct: float,
        now_sim: float,
        is_manual: bool = False,
    ) -> int:
        """Add robot to charging queue (idempotent). Returns 1-based queue position."""
        existing = self.charging_queue.get(robot_id)
        if existing is not None:
            existing.battery_pct = battery_pct
            existing.is_manual = existing.is_manual or is_manual
        else:
            self.charging_queue[robot_id] = ChargingQueueEntry(
                robot_id=robot_id,
                requested_at_sim_s=now_sim,
                is_manual=is_manual,
                battery_pct=battery_pct,
            )
        ordered = self.sorted_charging_queue(now_sim)
        for idx, entry in enumerate(ordered, start=1):
            if entry.robot_id == robot_id:
                return idx
        return len(ordered)

    def dequeue_for_charging(self, robot_id: str) -> None:
        self.charging_queue.pop(robot_id, None)

    def sorted_charging_queue(self, now_sim: float) -> list[ChargingQueueEntry]:
        return sorted(
            self.charging_queue.values(),
            key=lambda e: e.effective_priority_key(now_sim),
        )

    def has_available_charger(self, robots: dict[str, RobotResourceView]) -> bool:
        return any(self.is_bay_truly_available(res, robots) for res in self.chargers.values())

    def has_available_wait_bay(self, robots: dict[str, RobotResourceView]) -> bool:
        return any(self.is_bay_truly_available(res, robots) for res in self.waiting_bays.values())

    # --------------------------------------------------------------------------
    # Invariant Verification & Telemetry Export
    # --------------------------------------------------------------------------
    def verify_invariants(self, robots: dict[str, RobotResourceView]) -> list[str]:
        """Audit resource manager invariants; returns list of violation strings (empty = clean)."""
        violations: list[str] = []

        # 1. No robot holds exclusive reservation on two different chargers
        seen_chg_owners: dict[str, str] = {}
        for cid, res in self.chargers.items():
            if res.reserved_by:
                if res.reserved_by in seen_chg_owners:
                    violations.append(
                        f"Robot {res.reserved_by} holds duplicate charger reservations: "
                        f"{seen_chg_owners[res.reserved_by]} & {cid}"
                    )
                seen_chg_owners[res.reserved_by] = cid
            if res.status == STATUS_AVAILABLE:
                if res.reserved_by or res.occupied_by:
                    violations.append(f"Charger {cid} marked AVAILABLE while reserved={res.reserved_by}, occ={res.occupied_by}")
                for rv in robots.values():
                    if self.is_robot_in_bay(rv.x, rv.y, rv.yaw, res, currently_occupying=False):
                        violations.append(f"Charger {cid} marked AVAILABLE while {rv.robot_id} physically occupies it")
            if res.reserved_by and res.occupied_by and res.reserved_by != res.occupied_by:
                violations.append(
                    f"Charger {cid} conflict: reserved_by={res.reserved_by} while physically occupied_by={res.occupied_by}"
                )

        # 2. Same checks for waiting bays
        seen_wait_owners: dict[str, str] = {}
        for wid, res in self.waiting_bays.items():
            if res.reserved_by:
                if res.reserved_by in seen_wait_owners:
                    violations.append(
                        f"Robot {res.reserved_by} holds duplicate wait reservations: "
                        f"{seen_wait_owners[res.reserved_by]} & {wid}"
                    )
                seen_wait_owners[res.reserved_by] = wid
            if res.status == STATUS_AVAILABLE and (res.reserved_by or res.occupied_by):
                violations.append(f"Wait bay {wid} marked AVAILABLE while reserved={res.reserved_by}, occ={res.occupied_by}")
            if res.reserved_by and res.occupied_by and res.reserved_by != res.occupied_by:
                violations.append(
                    f"Wait bay {wid} conflict: reserved_by={res.reserved_by} while physically occupied_by={res.occupied_by}"
                )

        return violations

    def chargers_snapshot(self) -> dict[str, dict[str, Any]]:
        return {cid: self.chargers[cid].to_charger_dict() for cid in self.charger_ids}

    def waiting_bays_snapshot(self) -> dict[str, dict[str, Any]]:
        return {wid: self.waiting_bays[wid].to_wait_dict() for wid in self.waiting_ids}

    def charging_queue_snapshot(self, now_sim: float) -> list[dict[str, Any]]:
        return [
            {
                "position": idx,
                "robot_id": e.robot_id,
                "battery_pct": round(e.battery_pct, 1),
                "is_manual": e.is_manual,
                "waited_s": round(max(0.0, now_sim - e.requested_at_sim_s), 1),
            }
            for idx, e in enumerate(self.sorted_charging_queue(now_sim), start=1)
        ]
