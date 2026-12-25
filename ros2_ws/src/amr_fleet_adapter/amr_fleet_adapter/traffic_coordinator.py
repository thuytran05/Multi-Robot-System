"""
Graph Routing, Space-Time Reservation, Narrow-Aisle Mutex, and Deadlock Recovery.

Works in tandem with Open-RMF Traffic Schedule (`rmf_traffic_schedule`) to provide:
  - Shortest-path routing over `warehouse_layout.yaml` navigation graph (one-way & two-way lanes).
  - Node & narrow-aisle mutex locking (prevents head-on & intersection collisions).
  - Minimum safe following/proximity spacing enforcement.
  - Wait-for cycle detection (deadlock detection) and safe priority-based rerouting/yielding.
  - Persistent occupied-zone lock when a robot disconnects or faults (Safety Rule 11).
"""

from __future__ import annotations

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
    conflict_type: str  # INTERSECTION | NARROW_AISLE | HEAD_ON | FOLLOWING | DEADLOCK
    location: str
    resolved_by: str


class TrafficCoordinator:
    """Deterministic industrial traffic & route coordinator over warehouse navigation graph."""

    def __init__(self, layout_path: Path, safe_clearance_m: float = 0.72) -> None:
        with layout_path.open("r", encoding="utf-8") as f:
            self.layout: dict[str, Any] = yaml.safe_load(f)

        self.safe_clearance_m = safe_clearance_m
        self.graph = nx.DiGraph()
        self.waypoints: dict[str, WaypointInfo] = {}
        self.edge_mutex: dict[tuple[str, str], str] = {}
        self.narrow_edges: set[tuple[str, str]] = set()

        # Runtime lock state
        self.vertex_locks: dict[str, str] = {}          # wp_id -> robot_id
        self.mutex_owners: dict[str, str] = {}          # mutex_group -> robot_id
        self.blocked_zones: dict[str, str] = {}         # wp_id -> reason (fault/disconnect/manual)
        self.wait_for: dict[str, str] = {}              # waiting_robot -> blocking_robot
        self.active_conflicts: list[TrafficConflict] = []
        self.deadlock_count: int = 0
        self.collision_count: int = 0
        self._collision_pairs: set[tuple[str, str]] = set()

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
            # Slight cost bias against narrow aisle so robots prefer wide aisle unless shorter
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
    ) -> list[str]:
        if start_wp == goal_wp:
            return [start_wp]
        avoid_wps = set(avoid_waypoints or set()) | set(self.blocked_zones.keys())
        avoid_wps.discard(start_wp)
        avoid_wps.discard(goal_wp)
        avoid_mx = avoid_mutex_groups or set()

        def edge_cost(u: str, v: str, attr: dict[str, Any]) -> float:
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

    def route_distance(self, path: list[str]) -> float:
        total = 0.0
        for i in range(len(path) - 1):
            a = self.waypoints[path[i]]
            b = self.waypoints[path[i + 1]]
            total += math.hypot(b.x - a.x, b.y - a.y)
        return total

    def update_occupied_zones(self, robot_poses: dict[str, tuple[float, float]], faulted_robots: set[str]) -> None:
        """Keep occupied vertices locked and preserve locks for faulted/disconnected robots."""
        self.blocked_zones.clear()
        for rid, (rx, ry) in robot_poses.items():
            near = self.nearest_waypoint(rx, ry)
            if rid in faulted_robots:
                self.blocked_zones[near] = f"Robot {rid} stopped/faulted - zone held"
                self.vertex_locks[near] = rid

        # Check physical proximity collisions (< 0.42 m center-to-center)
        rids = sorted(robot_poses.keys())
        current_colliding: set[tuple[str, str]] = set()
        for i in range(len(rids)):
            for j in range(i + 1, len(rids)):
                ra, rb = rids[i], rids[j]
                xa, ya = robot_poses[ra]
                xb, yb = robot_poses[rb]
                if math.hypot(xa - xb, ya - yb) < 0.42:
                    pair = (ra, rb)
                    current_colliding.add(pair)
                    if pair not in self._collision_pairs:
                        self.collision_count += 1
        self._collision_pairs = current_colliding

    def request_step_clearance(
        self,
        robot_id: str,
        curr_wp: str,
        next_wp: str,
        robot_poses: dict[str, tuple[float, float]],
        robot_priorities: dict[str, int] | None = None,
    ) -> tuple[bool, str | None, str]:
        """
        Check if `robot_id` can safely advance from `curr_wp` -> `next_wp`.
        Returns: (allowed, blocking_robot_id, conflict_type)
        """
        # 1. Blocked zone check (faulted/disconnected robot)
        if next_wp in self.blocked_zones and self.vertex_locks.get(next_wp) != robot_id:
            blocker = self.vertex_locks.get(next_wp, "BLOCKED_ZONE")
            return False, blocker, "BLOCKED_ZONE"

        # 2. Narrow-aisle mutex group check (prevents head-on narrow-aisle conflicts)
        mutex = self.edge_mutex.get((curr_wp, next_wp), "")
        if mutex:
            owner = self.mutex_owners.get(mutex)
            if owner is not None and owner != robot_id:
                self.wait_for[robot_id] = owner
                self._record_conflict(robot_id, owner, "NARROW_AISLE", mutex, f"{robot_id} yields to {owner}")
                return False, owner, "NARROW_AISLE"

        # 3. Target vertex reservation check (intersections & stations)
        v_owner = self.vertex_locks.get(next_wp)
        if v_owner is not None and v_owner != robot_id:
            ctype = "INTERSECTION" if self.waypoints[next_wp].is_intersection else "HEAD_ON"
            self.wait_for[robot_id] = v_owner
            self._record_conflict(robot_id, v_owner, ctype, next_wp, f"{robot_id} holds before {next_wp}")
            return False, v_owner, ctype

        # 4. Dynamic spatial proximity check around next_wp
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

        # Grant reservation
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
                    # Deterministic tie-breaker: highest robot_id yields and replans around blocked node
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
        # Avoid duplicate consecutive entries
        for c in self.active_conflicts:
            if c.robot_a == robot_a and c.robot_b == robot_b and c.location == location:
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
        if len(self.active_conflicts) > 25:
            self.active_conflicts = self.active_conflicts[-25:]

    def clear_stale_conflicts(self) -> None:
        self.active_conflicts = [c for c in self.active_conflicts if c.robot_a in self.wait_for]

    def snapshot(self) -> dict[str, Any]:
        return {
            "vertex_locks": dict(self.vertex_locks),
            "mutex_owners": dict(self.mutex_owners),
            "blocked_zones": dict(self.blocked_zones),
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
            "active_conflict_count": len(self.active_conflicts),
        }
