"""
Atomic, Loop-Free Mission-Leg Route Builder (`amr_fleet_adapter`).

Phase 7.7 P0 Architectural Overhaul — Route Integrity & Honest Confirmed/Preview Separation:
  Fixes all root causes of looping, redundant, or stale RMF Planned Routes:
  1. Validates that any Open-RMF `ItinerarySet` polyline actually belongs to the current
     mission leg (rejects stale itineraries from previous tasks/legs or `ResponsiveWait`
     oscillations that head away from the active goal/destination).
  2. Projects the robot's current pose continuously onto the RMF itinerary and TRIMS ALL
     already-passed segments behind the robot so passed trajectory is never shown.
  3. Eliminates hairpin reversals / self-intersecting U-turn loops both inside the RMF
     itinerary and at the stitch seam where a partial RMF itinerary meets a directed
     navigation-graph preview suffix.
  4. Strictly avoids routing preview suffixes through unrelated terminal stations
     (`INBOUND_*`, `SORTING_*`, `CHARGER_*`, `WAIT_*`) or blocked lanes/zones.
  5. Separates `rmf_confirmed_xy` (confirmed Open-RMF schedule) from `graph_preview_xy`
     (unconfirmed directed-graph suffix to the true mission destination) so the UI
     never misrepresents predicted preview segments as confirmed Open-RMF itineraries.
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Iterable

from amr_fleet_adapter.traffic_coordinator import TrafficCoordinator


@dataclass
class MissionRouteResult:
    """Atomic mission-leg route bundle for one robot."""

    full_route_xy: list[list[float]] = field(default_factory=list)
    rmf_confirmed_xy: list[list[float]] = field(default_factory=list)
    graph_preview_xy: list[list[float]] = field(default_factory=list)
    route_source: str = "none"  # rmf_itinerary | rmf_itinerary_plus_graph | graph_preview | none
    route_waypoints: list[str] = field(default_factory=list)
    confirmed_length_m: float = 0.0
    total_length_m: float = 0.0
    itinerary_rejected_reason: str = ""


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


def polyline_length(pts: list[list[float]]) -> float:
    total = 0.0
    for i in range(len(pts) - 1):
        total += math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1])
    return total


def _project_point_on_segment(
    px: float, py: float, ax: float, ay: float, bx: float, by: float
) -> tuple[float, float, float, float]:
    """Return (proj_x, proj_y, t_clamped, dist)."""
    dx, dy = bx - ax, by - ay
    len_sq = dx * dx + dy * dy
    if len_sq < 1e-10:
        return ax, ay, 0.0, math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / len_sq))
    qx = ax + t * dx
    qy = ay + t * dy
    return qx, qy, t, math.hypot(px - qx, py - qy)


def _trim_passed_prefix(
    pts: list[list[float]],
    robot_xy: tuple[float, float],
    max_deviation_m: float = 2.0,
) -> tuple[list[list[float]], float]:
    """
    Project `robot_xy` onto segments of `pts` and return ONLY the remaining polyline
    from the projected point forward (eliminating already-passed trajectory behind the robot).
    Returns `(trimmed_pts, min_dist_to_polyline)`.
    """
    if len(pts) < 2:
        return [], float("inf")

    rx, ry = float(robot_xy[0]), float(robot_xy[1])
    best_dist = float("inf")
    best_seg = 0
    best_proj = (pts[0][0], pts[0][1])

    # Search all segments; prefer earliest segment on near-ties (<0.08m) so loops don't skip ahead
    for i in range(len(pts) - 1):
        qx, qy, _t, d = _project_point_on_segment(
            rx, ry, pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1]
        )
        if d < best_dist - 0.08:
            best_dist = d
            best_seg = i
            best_proj = (qx, qy)

    if best_dist > max_deviation_m:
        return [], best_dist

    out: list[list[float]] = [[round(best_proj[0], 3), round(best_proj[1], 3)]]
    for p in pts[best_seg + 1 :]:
        out.append([round(float(p[0]), 3), round(float(p[1]), 3)])
    return _dedup_points(out, min_step=0.05), best_dist


def remove_hairpin_loops(pts: list[list[float]], revisit_radius_m: float = 0.45) -> list[list[float]]:
    """
    Strip redundant backtrack / hairpin loops (e.g. A -> B -> A oscillation or stitch
    overshoot) while preserving legitimate 90-degree corridor turns.
    """
    clean = _dedup_points(pts, min_step=0.05)
    if len(clean) < 3:
        return clean

    # Pass 1: Collapse exact/near vertex revisits (simple cycle elimination: keep outer path)
    i = 0
    while i < len(clean) - 2:
        found_revisit = -1
        for j in range(len(clean) - 1, i + 1, -1):
            if math.hypot(clean[j][0] - clean[i][0], clean[j][1] - clean[i][1]) <= revisit_radius_m:
                # Only collapse if the loop between i and j is a spurious backtrack (not start==end full lap)
                if not (i == 0 and j == len(clean) - 1):
                    found_revisit = j
                    break
        if found_revisit > i + 1:
            clean = clean[: i + 1] + clean[found_revisit + 1 :]
        else:
            i += 1

    # Pass 2: Collapse immediate 180-degree spike reversals (A -> B -> C where C lies back along B->A)
    changed = True
    while changed and len(clean) >= 3:
        changed = False
        for k in range(1, len(clean) - 1):
            ax, ay = clean[k - 1]
            bx, by = clean[k]
            cx, cy = clean[k + 1]
            v1x, v1y = bx - ax, by - ay
            v2x, v2y = cx - bx, cy - by
            l1 = math.hypot(v1x, v1y)
            l2 = math.hypot(v2x, v2y)
            if l1 < 1e-4 or l2 < 1e-4:
                continue
            cos_ang = (v1x * v2x + v1y * v2y) / (l1 * l2)
            # Nearly exact reversal (>162 deg turn back onto incoming segment)
            if cos_ang < -0.95:
                # Project shorter leg out to remove the redundant spike tip B
                if l1 <= l2:
                    clean.pop(k)
                else:
                    # Keep A -> C directly if C falls onto segment A->B
                    _, _, _, d_c_ab = _project_point_on_segment(cx, cy, ax, ay, bx, by)
                    if d_c_ab <= 0.35:
                        clean.pop(k)
                    else:
                        continue
                changed = True
                break

    return _dedup_points(clean, min_step=0.05)


def _polyline_reaches_or_passes(pts: list[list[float]], target_xy: tuple[float, float], tol_m: float) -> bool:
    tx, ty = float(target_xy[0]), float(target_xy[1])
    for p in pts:
        if math.hypot(p[0] - tx, p[1] - ty) <= tol_m:
            return True
    for i in range(len(pts) - 1):
        _, _, _, d = _project_point_on_segment(tx, ty, pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1])
        if d <= tol_m:
            return True
    return False


def _terminal_avoid_set(
    traffic: TrafficCoordinator,
    start_wp: str,
    goal_wp: str,
    extra_avoid: Iterable[str] | None = None,
) -> set[str]:
    """Prevent graph previews from ever ducking through unrelated terminal stations."""
    avoid: set[str] = {
        wid
        for wid, wp in traffic.waypoints.items()
        if wp.station_type in ("inbound", "sorting", "charger", "waiting")
    }
    if extra_avoid:
        avoid.update(extra_avoid)
    avoid.discard(start_wp)
    avoid.discard(goal_wp)
    return avoid


def _build_graph_route_points(
    traffic: TrafficCoordinator,
    origin_xy: tuple[float, float],
    start_wp: str,
    goal_wp: str,
    avoid_waypoints: set[str] | None = None,
    blocked_edges: set[tuple[str, str]] | None = None,
) -> tuple[list[list[float]], list[str]]:
    """Build a valid directed-graph polyline from `origin_xy` (at `start_wp`) to `goal_wp`."""
    graph_wps = traffic.plan_route(
        start_wp,
        goal_wp,
        avoid_waypoints=avoid_waypoints,
        blocked_edges=blocked_edges,
    )
    if not graph_wps or graph_wps[-1] != goal_wp:
        return [], []

    ox, oy = round(float(origin_xy[0]), 3), round(float(origin_xy[1]), 3)
    pts: list[list[float]] = [[ox, oy]]
    start_idx = 0
    if len(graph_wps) >= 2:
        w0 = traffic.waypoints[graph_wps[0]]
        w1 = traffic.waypoints[graph_wps[1]]
        # Skip w0 ONLY if origin is already collinearly ahead of w0 along the valid lane w0 -> w1
        # (prevents cutting diagonally across racks when origin is on an orthogonal spur!)
        _, _, t_proj, d_seg = _project_point_on_segment(ox, oy, w0.x, w0.y, w1.x, w1.y)
        if d_seg <= 0.45 and t_proj > 0.02:
            start_idx = 1
        elif math.hypot(ox - w0.x, oy - w0.y) <= 0.25:
            start_idx = 1

    for wid in graph_wps[start_idx:]:
        w = traffic.waypoints[wid]
        pts.append([round(w.x, 3), round(w.y, 3)])
    return _dedup_points(pts, min_step=0.05), graph_wps


def build_mission_leg_route_bundle(
    traffic: TrafficCoordinator,
    robot_xy: tuple[float, float],
    current_wp: str,
    mission_dest_wp: str,
    rmf_itinerary_xy: list[list[float]],
    nav_dest_xy: tuple[float, float] | None = None,
    dest_arrival_tol_m: float = 0.45,
    blocked_edges: set[tuple[str, str]] | None = None,
) -> MissionRouteResult:
    """
    Construct the validated, atomic, loop-free mission-leg route to `mission_dest_wp`,
    explicitly separating confirmed Open-RMF itinerary from unconfirmed graph preview.
    """
    if not mission_dest_wp or mission_dest_wp not in traffic.waypoints:
        return MissionRouteResult()

    dest_wp = traffic.waypoints[mission_dest_wp]
    dest_xy = [round(dest_wp.x, 3), round(dest_wp.y, 3)]
    start_wp = current_wp if current_wp in traffic.waypoints else traffic.nearest_waypoint(robot_xy[0], robot_xy[1])

    # Already arrived at mission destination
    if math.hypot(robot_xy[0] - dest_wp.x, robot_xy[1] - dest_wp.y) <= 0.16:
        return MissionRouteResult()

    rejected_reason = ""
    valid_rmf: list[list[float]] = []

    # Step 1: Validate & trim Open-RMF scheduled itinerary against current pose & mission leg
    if len(rmf_itinerary_xy) >= 2:
        trimmed, dev_m = _trim_passed_prefix(rmf_itinerary_xy, robot_xy, max_deviation_m=2.0)
        if len(trimmed) < 2:
            rejected_reason = f"itinerary_off_pose(dev={dev_m:.2f}m)"
        else:
            trimmed = remove_hairpin_loops(trimmed, revisit_radius_m=0.40)
            if len(trimmed) < 2 or polyline_length(trimmed) < 0.12:
                rejected_reason = "itinerary_holding_or_trivial"
            else:
                tail_x, tail_y = trimmed[-1][0], trimmed[-1][1]
                reaches_dest = math.hypot(tail_x - dest_wp.x, tail_y - dest_wp.y) <= dest_arrival_tol_m
                matches_nav_goal = (
                    nav_dest_xy is not None
                    and _polyline_reaches_or_passes(trimmed, nav_dest_xy, tol_m=1.10)
                )
                # Guard against stale itinerary from a PREVIOUS mission leg:
                # If itinerary ends at a DIFFERENT terminal station (neither our destination nor our current bay),
                # reject it immediately so we NEVER stitch an old task's branch!
                tail_wp_id = traffic.nearest_waypoint(tail_x, tail_y)
                tail_wp_obj = traffic.waypoints.get(tail_wp_id)
                ends_at_wrong_terminal = (
                    tail_wp_obj is not None
                    and tail_wp_obj.station_type in ("inbound", "sorting", "charger", "waiting")
                    and tail_wp_id != mission_dest_wp
                    and math.hypot(tail_x - tail_wp_obj.x, tail_y - tail_wp_obj.y) <= 0.65
                )

                if ends_at_wrong_terminal:
                    rejected_reason = f"stale_itinerary_wrong_terminal({tail_wp_id}!={mission_dest_wp})"
                elif reaches_dest or matches_nav_goal or nav_dest_xy is None:
                    valid_rmf = trimmed
                else:
                    rejected_reason = "stale_itinerary_mismatched_nav_goal"

    # Step 2: Case A — Valid Open-RMF itinerary already reaches mission destination
    if len(valid_rmf) >= 2:
        tail_x, tail_y = valid_rmf[-1][0], valid_rmf[-1][1]
        if math.hypot(tail_x - dest_wp.x, tail_y - dest_wp.y) <= dest_arrival_tol_m:
            pts = list(valid_rmf)
            if math.hypot(pts[-1][0] - dest_xy[0], pts[-1][1] - dest_xy[1]) > 0.03:
                pts.append(dest_xy)
            pts = remove_hairpin_loops(pts, revisit_radius_m=0.35)
            conf_len = polyline_length(pts)
            return MissionRouteResult(
                full_route_xy=pts,
                rmf_confirmed_xy=pts,
                graph_preview_xy=[],
                route_source="rmf_itinerary",
                route_waypoints=[start_wp, mission_dest_wp],
                confirmed_length_m=round(conf_len, 3),
                total_length_m=round(conf_len, 3),
            )

        # Case B — Partial valid Open-RMF itinerary -> append loop-free directed-graph preview suffix
        tail_wp = traffic.nearest_waypoint(tail_x, tail_y)
        avoid_wps = _terminal_avoid_set(traffic, tail_wp, mission_dest_wp)
        suffix_pts, suffix_wps = _build_graph_route_points(
            traffic,
            (tail_x, tail_y),
            tail_wp,
            mission_dest_wp,
            avoid_waypoints=avoid_wps,
            blocked_edges=blocked_edges,
        )
        if len(suffix_pts) >= 2 and suffix_wps and suffix_wps[-1] == mission_dest_wp:
            # Check for stitch reversal (if suffix immediately backtracks along valid_rmf's final segment)
            combined = remove_hairpin_loops(valid_rmf + suffix_pts[1:], revisit_radius_m=0.45)
            # Re-verify confirmed prefix stays valid after any stitch cleanup
            conf_pts = valid_rmf
            if len(combined) < len(valid_rmf):
                # Stitch collapsed a backtracking RMF holding stub -> fall through cleanly to pure graph preview
                valid_rmf = []
                rejected_reason = "partial_itinerary_backtracked_from_dest"
            else:
                conf_len = polyline_length(conf_pts)
                tot_len = polyline_length(combined)
                return MissionRouteResult(
                    full_route_xy=combined,
                    rmf_confirmed_xy=conf_pts,
                    graph_preview_xy=suffix_pts,
                    route_source="rmf_itinerary_plus_graph",
                    route_waypoints=suffix_wps,
                    confirmed_length_m=round(conf_len, 3),
                    total_length_m=round(tot_len, 3),
                )

    # Step 3: Case C — No valid RMF itinerary for this leg yet -> honest directed-graph preview
    avoid_wps = _terminal_avoid_set(traffic, start_wp, mission_dest_wp)
    preview_pts, preview_wps = _build_graph_route_points(
        traffic,
        robot_xy,
        start_wp,
        mission_dest_wp,
        avoid_waypoints=avoid_wps,
        blocked_edges=blocked_edges,
    )
    if len(preview_pts) >= 2 and preview_wps and preview_wps[-1] == mission_dest_wp:
        preview_pts = remove_hairpin_loops(preview_pts, revisit_radius_m=0.35)
        tot_len = polyline_length(preview_pts)
        return MissionRouteResult(
            full_route_xy=preview_pts,
            rmf_confirmed_xy=[],
            graph_preview_xy=preview_pts,
            route_source="graph_preview",
            route_waypoints=preview_wps,
            confirmed_length_m=0.0,
            total_length_m=round(tot_len, 3),
            itinerary_rejected_reason=rejected_reason,
        )

    return MissionRouteResult(itinerary_rejected_reason=rejected_reason or "no_graph_path")


def build_mission_leg_route(
    traffic: TrafficCoordinator,
    robot_xy: tuple[float, float],
    current_wp: str,
    mission_dest_wp: str,
    rmf_itinerary_xy: list[list[float]],
    dest_arrival_tol_m: float = 0.45,
    nav_dest_xy: tuple[float, float] | None = None,
    blocked_edges: set[tuple[str, str]] | None = None,
) -> tuple[list[list[float]], str, list[str]]:
    """Backwards-compatible wrapper returning `(full_route_xy, route_source, route_waypoints)`."""
    res = build_mission_leg_route_bundle(
        traffic=traffic,
        robot_xy=robot_xy,
        current_wp=current_wp,
        mission_dest_wp=mission_dest_wp,
        rmf_itinerary_xy=rmf_itinerary_xy,
        nav_dest_xy=nav_dest_xy,
        dest_arrival_tol_m=dest_arrival_tol_m,
        blocked_edges=blocked_edges,
    )
    return res.full_route_xy, res.route_source, res.route_waypoints
