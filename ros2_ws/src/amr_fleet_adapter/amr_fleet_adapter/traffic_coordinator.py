"""
Graph Routing, Traffic Safety Monitoring, Progress/Starvation/Livelock Detection,
and Deadlock Recovery (`amr_fleet_adapter`).

In the unified Phase 7.1 Open-RMF architecture:
  - Open-RMF (`rmf_traffic_schedule`, `rmf_traffic_blockade`, `EasyFullControl`)
    owns multi-robot itinerary scheduling, mutex enforcement, and space-time negotiation.
  - `TrafficCoordinator` provides:
      1. Warehouse graph utilities & station/waypoint coordinate lookups.
      2. Physical proximity collision (`< 0.50 m`) & near-miss (`< 0.65 m`) auditing.
      3. Progress monitoring, no-progress timeout, livelock detection, and deadlock tracking
         (never concluding "zero deadlocks" solely from a cycle counter!).
      4. Persistent occupied-zone lock tracking for faulted/disconnected robots (Rule 11).
      5. Standalone graph/mutex coordination APIs (tested independently in unit tests).
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
import math
from pathlib import Path
from typing import Any

import networkx as nx
import yaml


@dataclass
class WaypointInfo:
    wp_id: str
    x: float
    y: float
    yaw: float = 0.0
    is_intersection: bool = False
    is_narrow_aisle: bool = False
    station_type: str = "waypoint"


@dataclass
class TrafficConflict:
    robot_a: str
    robot_b: str
    conflict_type: str  # INTERSECTION | NARROW_AISLE | HEAD_ON | FOLLOWING | DEADLOCK | NO_PROGRESS | LIVELOCK
    location: str
    resolved_by: str


@dataclass
class RobotProgressState:
    last_progress_time: float = 0.0
    last_progress_xy: tuple[float, float] = (0.0, 0.0)
    stalled_reported: bool = False
    recent_waypoints: deque[tuple[float, str]] = field(default_factory=lambda: deque(maxlen=12))
    livelock_reported_at: float = -1e9


class TrafficCoordinator:
    """Traffic safety monitor, progress/livelock auditor, and graph coordinator."""

    # Robot chassis is 0.42m x 0.36m (half_length=0.21m, half_width=0.18m, circumscribed radius=0.277m).
    # Collision is detected via exact 2D OBB (SAT) footprint overlap when yaw is available,
    # with center-to-center fallback (< 0.44m) when yaw is omitted; near-miss warning = 0.65m center / 0.18m OBB gap.
    ROBOT_HALF_LENGTH_M = 0.21
    ROBOT_HALF_WIDTH_M = 0.18
    COLLISION_DIST_M = 0.50
    NEAR_MISS_DIST_M = 0.65
    OBB_NEAR_MISS_GAP_M = 0.18

    @staticmethod
    def obb_separation_gap(
        xa: float, ya: float, yawa: float,
        xb: float, yb: float, yawb: float,
        half_l: float = 0.21, half_w: float = 0.18,
    ) -> float:
        """
        Compute signed Separating Axis Theorem (SAT) gap between two oriented robot boxes.
        Returns <= 0.0 when boxes overlap (true footprint collision), or positive minimum gap (m).
        """
        ca, sa = math.cos(yawa), math.sin(yawa)
        cb, sb = math.cos(yawb), math.sin(yawb)
        dx = xb - xa
        dy = yb - ya
        axes = (
            (ca, sa),    # A local X
            (-sa, ca),   # A local Y
            (cb, sb),    # B local X
            (-sb, cb),   # B local Y
        )
        max_gap = -float("inf")
        for ax, ay in axes:
            center_proj = abs(dx * ax + dy * ay)
            rad_a = half_l * abs(ca * ax + sa * ay) + half_w * abs(-sa * ax + ca * ay)
            rad_b = half_l * abs(cb * ax + sb * ay) + half_w * abs(-sb * ax + cb * ay)
            gap = center_proj - (rad_a + rad_b)
            if gap > max_gap:
                max_gap = gap
        return max_gap

    def __init__(
        self,
        layout_path: Path,
        safe_clearance_m: float = 0.72,
        no_progress_timeout_s: float = 28.0,
    ) -> None:
        with layout_path.open("r", encoding="utf-8") as f:
            self.layout: dict[str, Any] = yaml.safe_load(f)

        self.safe_clearance_m = safe_clearance_m
        self.no_progress_timeout_s = no_progress_timeout_s
        self.graph = nx.DiGraph()
        self.waypoints: dict[str, WaypointInfo] = {}
        self.edge_mutex: dict[tuple[str, str], str] = {}
        self.narrow_edges: set[tuple[str, str]] = set()

        # Runtime lock & monitoring state
        self.vertex_locks: dict[str, str] = {}          # wp_id -> robot_id
        self.mutex_owners: dict[str, str] = {}          # mutex_group -> robot_id
        self.blocked_zones: dict[str, str] = {}         # wp_id -> reason (fault/disconnect/manual)
        self.blocked_edges: dict[tuple[str, str], str] = {}  # (u, v) -> reason (lidar_block/fault/manual)
        self.wait_for: dict[str, str] = {}              # waiting_robot -> blocking_robot
        self.active_conflicts: list[TrafficConflict] = []
        self.deadlock_count: int = 0
        self.collision_count: int = 0
        self.obb_collision_count: int = 0
        self.near_miss_count: int = 0
        self.no_progress_count: int = 0
        self.livelock_count: int = 0
        self.min_inter_robot_dist_m: float = 999.0
        self.min_obb_clearance_m: float = 999.0
        self._collision_pairs: set[tuple[str, str]] = set()
        self._near_miss_pairs: set[tuple[str, str]] = set()
        self._progress: dict[str, RobotProgressState] = {}

        self._build_graph()

    def _build_graph(self) -> None:
        for st in self.layout.get("stations", []):
            wp = WaypointInfo(
                wp_id=st["id"],
                x=float(st["x"]),
                y=float(st["y"]),
                yaw=float(st.get("yaw", 0.0)),
                station_type=st["type"],
            )
            self.waypoints[wp.wp_id] = wp
            self.graph.add_node(wp.wp_id, x=wp.x, y=wp.y, station_type=wp.station_type)

        for wp_cfg in self.layout.get("waypoints", []):
            wp = WaypointInfo(
                wp_id=wp_cfg["id"],
                x=float(wp_cfg["x"]),
                y=float(wp_cfg["y"]),
                is_intersection=bool(wp_cfg.get("is_intersection", False)),
                is_narrow_aisle=bool(wp_cfg.get("is_narrow_aisle", False)),
                station_type="waypoint",
            )
            self.waypoints[wp.wp_id] = wp
            self.graph.add_node(wp.wp_id, x=wp.x, y=wp.y, station_type="waypoint")

        for lane in self.layout.get("lanes", []):
            u = lane["from"]
            v = lane["to"]
            wu = self.waypoints[u]
            wv = self.waypoints[v]
            dist = math.hypot(wv.x - wu.x, wv.y - wu.y)
            is_narrow = bool(lane.get("narrow_aisle", False))
            mutex = lane.get("mutex_group", "")
            weight = dist * (1.25 if is_narrow else 1.0)
            self.graph.add_edge(u, v, distance=dist, weight=weight, narrow=is_narrow, mutex=mutex)
            if mutex:
                self.edge_mutex[(u, v)] = mutex
            if is_narrow:
                self.narrow_edges.add((u, v))
            if lane.get("bidirectional", True):
                self.graph.add_edge(v, u, distance=dist, weight=weight, narrow=is_narrow, mutex=mutex)
                if mutex:
                    self.edge_mutex[(v, u)] = mutex
                if is_narrow:
                    self.narrow_edges.add((v, u))

    def nearest_waypoint(self, x: float, y: float) -> str:
        best_id = ""
        best_d = float("inf")
        for wp_id, wp in self.waypoints.items():
            d = math.hypot(wp.x - x, wp.y - y)
            if d < best_d:
                best_d = d
                best_id = wp_id
        return best_id

    def plan_route(
        self,
        start_wp: str,
        goal_wp: str,
        avoid_waypoints: set[str] | None = None,
        avoid_mutex_groups: set[str] | None = None,
        blocked_edges: set[tuple[str, str]] | None = None,
    ) -> list[str]:
        if start_wp == goal_wp:
            return [start_wp]
        avoid_wps = set(avoid_waypoints or set()) | set(self.blocked_zones.keys())
        avoid_wps.discard(start_wp)
        avoid_wps.discard(goal_wp)
        avoid_mx = avoid_mutex_groups or set()
        all_blocked_edges = set(self.blocked_edges.keys()) | set(blocked_edges or set())

        def edge_cost(u: str, v: str, attr: dict[str, Any]) -> float:
            if (u, v) in all_blocked_edges:
                return 1e6
            if v in avoid_wps:
                return 1e6
            mx = attr.get("mutex", "")
            if mx and mx in avoid_mx:
                return 1e5
            return float(attr.get("weight", 1.0))

        try:
            path = nx.dijkstra_path(self.graph, start_wp, goal_wp, weight=edge_cost)
            return list(path)
        except (nx.NetworkXNoPath, nx.NodeNotFound):
            return []

    def set_edge_blocked(self, u: str, v: str, blocked: bool, reason: str = "", bidirectional: bool = True) -> None:
        pairs = [(u, v)]
        if bidirectional and self.graph.has_edge(v, u):
            pairs.append((v, u))
        for pair in pairs:
            if not self.graph.has_edge(pair[0], pair[1]):
                continue
            if blocked:
                self.blocked_edges[pair] = reason or "Blocked aisle"
            else:
                self.blocked_edges.pop(pair, None)

    def find_lane_containing_point(
        self, x: float, y: float, target_wp: str = "", max_dist_m: float = 1.6
    ) -> tuple[str, str] | None:
        """Identify the directed nav-graph lane `(u, v)` closest to `(x, y)` (optionally matching `target_wp`)."""
        best_edge: tuple[str, str] | None = None
        best_d = max_dist_m
        for u, v in self.graph.edges():
            if target_wp and v != target_wp and u != target_wp:
                continue
            wu = self.waypoints[u]
            wv = self.waypoints[v]
            dx, dy = wv.x - wu.x, wv.y - wu.y
            lsq = dx * dx + dy * dy
            if lsq < 1e-6:
                continue
            t = max(0.0, min(1.0, ((x - wu.x) * dx + (y - wu.y) * dy) / lsq))
            d = math.hypot(x - (wu.x + t * dx), y - (wu.y + t * dy))
            if d < best_d:
                best_d = d
                best_edge = (u, v)
        if best_edge is None and target_wp:
            return self.find_lane_containing_point(x, y, target_wp="", max_dist_m=max_dist_m)
        return best_edge

    def route_distance(self, path: list[str]) -> float:
        total = 0.0
        for i in range(len(path) - 1):
            a = self.waypoints[path[i]]
            b = self.waypoints[path[i + 1]]
            total += math.hypot(b.x - a.x, b.y - a.y)
        return total

    def update_occupied_zones(
        self,
        robot_poses: dict[str, tuple[float, ...]],
        faulted_robots: set[str],
    ) -> None:
        """Keep occupied zones updated, preserve faulted zones, and audit physical OBB + proximity collisions."""
        prev_blocked_wps = set(self.blocked_zones.keys())
        self.blocked_zones.clear()
        for rid, pose in robot_poses.items():
            rx, ry = float(pose[0]), float(pose[1])
            near = self.nearest_waypoint(rx, ry)
            if rid in faulted_robots:
                self.blocked_zones[near] = f"Robot {rid} stopped/faulted - zone held"
                self.vertex_locks[near] = rid
        # Release vertex_locks held solely because of a previously faulted robot that has now resumed
        for wp in prev_blocked_wps:
            if wp not in self.blocked_zones and wp in self.vertex_locks:
                if self.vertex_locks[wp] not in faulted_robots:
                    del self.vertex_locks[wp]

        # Check exact OBB footprint overlap (when yaw provided) + center-to-center proximity
        rids = sorted(robot_poses.keys())
        current_colliding: set[tuple[str, str]] = set()
        current_near: set[tuple[str, str]] = set()
        for i in range(len(rids)):
            for j in range(i + 1, len(rids)):
                ra, rb = rids[i], rids[j]
                pa = robot_poses[ra]
                pb = robot_poses[rb]
                xa, ya = float(pa[0]), float(pa[1])
                xb, yb = float(pb[0]), float(pb[1])
                dist = math.hypot(xa - xb, ya - yb)
                if dist < self.min_inter_robot_dist_m:
                    self.min_inter_robot_dist_m = round(dist, 3)

                has_yaw = len(pa) >= 3 and len(pb) >= 3
                if has_yaw:
                    obb_gap = self.obb_separation_gap(
                        xa, ya, float(pa[2]), xb, yb, float(pb[2]),
                        self.ROBOT_HALF_LENGTH_M, self.ROBOT_HALF_WIDTH_M,
                    )
                    if obb_gap < self.min_obb_clearance_m:
                        self.min_obb_clearance_m = round(obb_gap, 3)
                    is_collision = obb_gap <= 0.0
                    is_near = (not is_collision) and (obb_gap < self.OBB_NEAR_MISS_GAP_M or dist < self.NEAR_MISS_DIST_M)
                else:
                    is_collision = dist < self.COLLISION_DIST_M
                    is_near = (not is_collision) and dist < self.NEAR_MISS_DIST_M

                pair = (ra, rb)
                if is_collision:
                    current_colliding.add(pair)
                    if pair not in self._collision_pairs:
                        self.collision_count += 1
                        if has_yaw:
                            self.obb_collision_count += 1
                elif is_near:
                    current_near.add(pair)
                    if pair not in self._near_miss_pairs:
                        self.near_miss_count += 1
        self._collision_pairs = current_colliding
        self._near_miss_pairs = current_near

    def monitor_progress(
        self,
        now_s: float,
        active_robot_poses: dict[str, tuple[float, float]],
        active_robot_waypoints: dict[str, str] | None = None,
    ) -> tuple[list[str], list[str]]:
        """
        Independent progress & livelock monitor for active navigating robots.
        Returns: (stalled_robots, livelocked_robots)
        """
        stalled: list[str] = []
        livelocked: list[str] = []
        active_wps = active_robot_waypoints or {}

        # Reset progress state for robots no longer actively navigating
        for rid in list(self._progress.keys()):
            if rid not in active_robot_poses:
                del self._progress[rid]

        for rid, (rx, ry) in active_robot_poses.items():
            ps = self._progress.get(rid)
            if ps is None:
                ps = RobotProgressState(
                    last_progress_time=now_s,
                    last_progress_xy=(rx, ry),
                )
                wp0 = active_wps.get(rid, "")
                if wp0:
                    ps.recent_waypoints.append((now_s, wp0))
                self._progress[rid] = ps
                continue

            moved = math.hypot(rx - ps.last_progress_xy[0], ry - ps.last_progress_xy[1])
            if moved >= 0.20:
                ps.last_progress_time = now_s
                ps.last_progress_xy = (rx, ry)
                ps.stalled_reported = False
            elif (now_s - ps.last_progress_time) >= self.no_progress_timeout_s:
                if not ps.stalled_reported:
                    ps.stalled_reported = True
                    self.no_progress_count += 1
                    stalled.append(rid)
                    self._record_conflict(
                        rid, "TRAFFIC", "NO_PROGRESS",
                        active_wps.get(rid, self.nearest_waypoint(rx, ry)),
                        f"{rid} made <0.20m progress for {self.no_progress_timeout_s:.0f}s -> replanning",
                    )

            # Livelock check: oscillating A -> B -> A -> B within 30s
            wp = active_wps.get(rid, "")
            if wp and (not ps.recent_waypoints or ps.recent_waypoints[-1][1] != wp):
                ps.recent_waypoints.append((now_s, wp))
                window = [w for ts, w in ps.recent_waypoints if now_s - ts <= 30.0]
                if len(window) >= 6 and len(set(window[-6:])) <= 2 and (now_s - ps.livelock_reported_at) > 30.0:
                    ps.livelock_reported_at = now_s
                    self.livelock_count += 1
                    livelocked.append(rid)
                    self._record_conflict(
                        rid, "TRAFFIC", "LIVELOCK", wp,
                        f"{rid} oscillating on {sorted(set(window[-6:]))} -> replanning",
                    )

        return stalled, livelocked

    def request_step_clearance(
        self,
        robot_id: str,
        curr_wp: str,
        next_wp: str,
        robot_poses: dict[str, tuple[float, float]],
        robot_priorities: dict[str, int] | None = None,
    ) -> tuple[bool, str | None, str]:
        """Check if `robot_id` can safely advance from `curr_wp` -> `next_wp`."""
        if next_wp in self.blocked_zones and self.vertex_locks.get(next_wp) != robot_id:
            blocker = self.vertex_locks.get(next_wp, "BLOCKED_ZONE")
            return False, blocker, "BLOCKED_ZONE"

        mutex = self.edge_mutex.get((curr_wp, next_wp), "")
        if mutex:
            owner = self.mutex_owners.get(mutex)
            if owner is not None and owner != robot_id:
                self.wait_for[robot_id] = owner
                self._record_conflict(robot_id, owner, "NARROW_AISLE", mutex, f"{robot_id} yields to {owner}")
                return False, owner, "NARROW_AISLE"

        v_owner = self.vertex_locks.get(next_wp)
        if v_owner is not None and v_owner != robot_id:
            ctype = "INTERSECTION" if self.waypoints[next_wp].is_intersection else "HEAD_ON"
            self.wait_for[robot_id] = v_owner
            self._record_conflict(robot_id, v_owner, ctype, next_wp, f"{robot_id} holds before {next_wp}")
            return False, v_owner, ctype

        nx_pos = self.waypoints[next_wp]
        for other_id, (ox, oy) in robot_poses.items():
            if other_id == robot_id:
                continue
            d_other_to_next = math.hypot(ox - nx_pos.x, oy - nx_pos.y)
            if d_other_to_next < self.safe_clearance_m:
                self.wait_for[robot_id] = other_id
                self._record_conflict(
                    robot_id, other_id, "FOLLOWING", next_wp, f"{robot_id} maintains spacing behind {other_id}"
                )
                return False, other_id, "FOLLOWING"

        self.vertex_locks[next_wp] = robot_id
        if mutex:
            self.mutex_owners[mutex] = robot_id
        self.wait_for.pop(robot_id, None)
        return True, None, "CLEAR"

    def release_waypoint(self, robot_id: str, wp_id: str, keep_mutexes: set[str] | None = None) -> None:
        if self.vertex_locks.get(wp_id) == robot_id:
            del self.vertex_locks[wp_id]
        keep = keep_mutexes or set()
        for mx in list(self.mutex_owners.keys()):
            if self.mutex_owners[mx] == robot_id and mx not in keep:
                del self.mutex_owners[mx]

    def release_all_for_robot(self, robot_id: str, keep_current_wp: str | None = None) -> None:
        for wp in list(self.vertex_locks.keys()):
            if self.vertex_locks[wp] == robot_id and wp != keep_current_wp:
                del self.vertex_locks[wp]
        for mx in list(self.mutex_owners.keys()):
            if self.mutex_owners[mx] == robot_id:
                del self.mutex_owners[mx]
        self.wait_for.pop(robot_id, None)

    def detect_and_resolve_deadlocks(self) -> list[str]:
        """Detect cycles in wait_for graph and return lower-priority robots to reroute/yield."""
        yield_robots: list[str] = []
        visited: set[str] = set()
        for start in list(self.wait_for.keys()):
            if start in visited:
                continue
            chain: list[str] = []
            curr: str | None = start
            while curr and curr in self.wait_for:
                if curr in chain:
                    cycle = chain[chain.index(curr):]
                    self.deadlock_count += 1
                    victim = sorted(cycle)[-1]
                    if victim not in yield_robots:
                        yield_robots.append(victim)
                    self.wait_for.pop(victim, None)
                    self._record_conflict(
                        cycle[0], victim, "DEADLOCK", "wait_cycle", f"Deadlock broken: {victim} rerouting"
                    )
                    break
                chain.append(curr)
                visited.add(curr)
                curr = self.wait_for.get(curr)
        return yield_robots

    def _record_conflict(
        self, robot_a: str, robot_b: str, conflict_type: str, location: str, resolved_by: str
    ) -> None:
        for c in self.active_conflicts:
            if c.robot_a == robot_a and c.robot_b == robot_b and c.location == location and c.conflict_type == conflict_type:
                return
        self.active_conflicts.append(
            TrafficConflict(
                robot_a=robot_a,
                robot_b=robot_b,
                conflict_type=conflict_type,
                location=location,
                resolved_by=resolved_by,
            )
        )
        if len(self.active_conflicts) > 30:
            self.active_conflicts = self.active_conflicts[-30:]

    def clear_stale_conflicts(self) -> None:
        self.active_conflicts = [
            c for c in self.active_conflicts
            if c.robot_a in self.wait_for or c.conflict_type in ("NO_PROGRESS", "LIVELOCK", "RMF_NEGOTIATION")
        ][-25:]

    def snapshot(self) -> dict[str, Any]:
        return {
            "vertex_locks": dict(self.vertex_locks),
            "mutex_owners": dict(self.mutex_owners),
            "blocked_zones": dict(self.blocked_zones),
            "blocked_edges": [
                {
                    "from": u,
                    "to": v,
                    "reason": reason,
                    "from_xy": [self.waypoints[u].x, self.waypoints[u].y],
                    "to_xy": [self.waypoints[v].x, self.waypoints[v].y],
                }
                for (u, v), reason in sorted(self.blocked_edges.items())
                if u in self.waypoints and v in self.waypoints
            ],
            "active_conflicts": [
                {
                    "robot_a": c.robot_a,
                    "robot_b": c.robot_b,
                    "conflict_type": c.conflict_type,
                    "location": c.location,
                    "resolved_by": c.resolved_by,
                }
                for c in self.active_conflicts
            ],
            "deadlock_count": self.deadlock_count,
            "collision_count": self.collision_count,
            "obb_collision_count": self.obb_collision_count,
            "near_miss_count": self.near_miss_count,
            "no_progress_count": self.no_progress_count,
            "livelock_count": self.livelock_count,
            "min_inter_robot_dist_m": round(self.min_inter_robot_dist_m, 3) if self.min_inter_robot_dist_m < 900 else None,
            "min_obb_clearance_m": round(self.min_obb_clearance_m, 3) if self.min_obb_clearance_m < 900 else None,
            "active_conflict_count": len(self.active_conflicts),
        }
