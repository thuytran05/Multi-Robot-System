"""
Full Mission-Leg Route Builder (`amr_fleet_adapter`).

Phase 7.5 P0 Fix — Honest separation between:
  1. Scheduled Open-RMF traffic itinerary (`rmf_itinerary_xy`)
  2. Full remaining mission-leg route to current leg destination (`mission_route_xy`)
  3. Mission-leg destination (`mission_destination`, `mission_destination_xy`)
  4. Current navigation goal (`current_nav_goal_xy`)

Behavior:
  - Always spans all the way to the current mission leg's destination (`INBOUND_*` on pickup leg,
    `SORTING_*` on dropoff leg, `CHARGER_*` on charge leg, `WAIT_*` on vacate leg, or direct target).
  - NEVER merges pickup and dropoff legs simultaneously.
  - NEVER draws fake straight lines across racks/walls/blocked zones (always uses valid directed
    navigation-graph lanes when extending a partial RMF itinerary).
  - Transparently tags `source` as:
      * `"rmf_itinerary"` — Open-RMF's scheduled itinerary already reaches the mission destination.
      * `"rmf_itinerary_plus_graph"` — Open-RMF's scheduled prefix stitched with directed nav-graph
        preview for the remaining unscheduled portion to the mission destination.
      * `"graph_preview"` — Directed nav-graph preview when RMF itinerary has not been published yet.
"""

from __future__ import annotations

import math
from typing import Any

from amr_fleet_adapter.traffic_coordinator import TrafficCoordinator


def _dedup_points(pts: list[list[float]], min_step: float = 0.06) -> list[list[float]]:
    out: list[list[float]] = []
    for p in pts:
        px, py = round(float(p[0]), 3), round(float(p[1]), 3)
        if not out or math.hypot(px - out[-1][0], py - out[-1][1]) >= min_step:
            out.append([px, py])
    if pts and out:
        lx, ly = round(float(pts[-1][0]), 3), round(float(pts[-1][1]), 3)
        if math.hypot(lx - out[-1][0], ly - out[-1][1]) >= 0.02:
            out.append([lx, ly])
    return out


def build_mission_leg_route(
    traffic: TrafficCoordinator,
    robot_xy: tuple[float, float],
    current_wp: str,
    mission_dest_wp: str,
    rmf_itinerary_xy: list[list[float]],
    dest_arrival_tol_m: float = 0.45,
) -> tuple[list[list[float]], str, list[str]]:
    """
    Construct the full mission-leg polyline to `mission_dest_wp`.

    Returns:
      (route_xy, route_source, route_waypoints)
      where `route_source` in ("rmf_itinerary", "rmf_itinerary_plus_graph", "graph_preview", "none").
    """
    if not mission_dest_wp or mission_dest_wp not in traffic.waypoints:
        if len(rmf_itinerary_xy) >= 2:
            return _dedup_points(rmf_itinerary_xy), "rmf_itinerary", []
        return [], "none", []

    dest_wp = traffic.waypoints[mission_dest_wp]
    dest_xy = [round(dest_wp.x, 3), round(dest_wp.y, 3)]

    # Case 1: We have a live Open-RMF scheduled itinerary
    if len(rmf_itinerary_xy) >= 2:
        tail_x, tail_y = float(rmf_itinerary_xy[-1][0]), float(rmf_itinerary_xy[-1][1])
        dist_tail_to_dest = math.hypot(tail_x - dest_wp.x, tail_y - dest_wp.y)
        if dist_tail_to_dest <= dest_arrival_tol_m:
            # RMF scheduled itinerary already reaches the true mission-leg destination!
            pts = _dedup_points(rmf_itinerary_xy)
            if math.hypot(pts[-1][0] - dest_xy[0], pts[-1][1] - dest_xy[1]) > 0.03:
                pts.append(dest_xy)
            return pts, "rmf_itinerary", []

        # Partial RMF itinerary: stitch remaining directed nav-graph path from tail_wp -> mission_dest_wp
        tail_wp = traffic.nearest_waypoint(tail_x, tail_y)
        tail_graph_wps = traffic.plan_route(tail_wp, mission_dest_wp)
        if tail_graph_wps and tail_graph_wps[-1] == mission_dest_wp:
            combined: list[list[float]] = [list(p) for p in rmf_itinerary_xy]
            # Avoid backtracking to tail_wp center if tail is already past it toward tail_graph_wps[1]
            start_idx = 0
            if len(tail_graph_wps) >= 2:
                w0 = traffic.waypoints[tail_graph_wps[0]]
                w1 = traffic.waypoints[tail_graph_wps[1]]
                d_tail_w1 = math.hypot(w1.x - tail_x, w1.y - tail_y)
                d_w0_w1 = math.hypot(w1.x - w0.x, w1.y - w0.y)
                if d_tail_w1 < d_w0_w1 and math.hypot(tail_x - w0.x, tail_y - w0.y) < 1.2:
                    start_idx = 1
            for wid in tail_graph_wps[start_idx:]:
                w = traffic.waypoints[wid]
                combined.append([round(w.x, 3), round(w.y, 3)])
            return _dedup_points(combined), "rmf_itinerary_plus_graph", tail_graph_wps

        # Fallback if tail_wp was unreachable (e.g. blocked zone): keep authentic RMF itinerary without fake line
        return _dedup_points(rmf_itinerary_xy), "rmf_itinerary", []

    # Case 2: No RMF itinerary yet -> directed navigation graph preview from current_wp -> mission_dest_wp
    start_wp = current_wp if current_wp in traffic.waypoints else traffic.nearest_waypoint(robot_xy[0], robot_xy[1])
    graph_wps = traffic.plan_route(start_wp, mission_dest_wp)
    if graph_wps and graph_wps[-1] == mission_dest_wp:
        pts = [[round(robot_xy[0], 3), round(robot_xy[1], 3)]]
        start_idx = 0
        if len(graph_wps) >= 2:
            w0 = traffic.waypoints[graph_wps[0]]
            w1 = traffic.waypoints[graph_wps[1]]
            d_r_w1 = math.hypot(w1.x - robot_xy[0], w1.y - robot_xy[1])
            d_w0_w1 = math.hypot(w1.x - w0.x, w1.y - w0.y)
            if d_r_w1 < d_w0_w1 and math.hypot(robot_xy[0] - w0.x, robot_xy[1] - w0.y) < 1.2:
                start_idx = 1
        for wid in graph_wps[start_idx:]:
            w = traffic.waypoints[wid]
            pts.append([round(w.x, 3), round(w.y, 3)])
        return _dedup_points(pts), "graph_preview", graph_wps

    return [], "none", []
