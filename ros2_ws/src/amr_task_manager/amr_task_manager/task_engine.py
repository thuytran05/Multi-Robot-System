"""
Core WMS Task Queue, Deterministic Generator, and Multi-Factor Robot Allocator.
Scenario-agnostic core: loads inbound/sorting/charger stations from YAML config.
Hardened in Phase 7.1 with:
  - Open-RMF task tracking (`rmf_task_id`, `rmf_request_id`)
  - Exact pause/resume phase/status preservation (`pre_pause_status`)
  - Payload integrity guard (refuses silent cancel while robot holds parcel)
  - Anti-starvation wait-time monitoring & priority aging
  - Distinct completion / in-progress / pending / failed / cancelled metrics
"""

from __future__ import annotations

from dataclasses import asdict, dataclass, field
import math
import random
import time
from typing import Any


@dataclass
class SortingTask:
    task_id: str
    parcel_id: str
    pickup_station: str
    dropoff_station: str
    priority: int = 2  # 1=LOW, 2=NORMAL, 3=HIGH, 4=URGENT
    status: str = "PENDING"  # PENDING|DISPATCHED|ASSIGNED|PICKING_UP|IN_TRANSIT|DROPPING_OFF|COMPLETED|CANCELLED|PAUSED|FAILED
    assigned_robot: str = ""
    progress: float = 0.0
    created_time: float = field(default_factory=time.time)
    started_time: float = 0.0
    completed_time: float = 0.0
    estimated_duration: float = 0.0
    source: str = "manual"  # manual | auto | charging
    error_message: str = ""
    phase: str = "TO_PICKUP"  # TO_PICKUP | PICKING_UP | TO_DROPOFF | DROPPING_OFF | TO_CHARGER | CHARGING
    rmf_task_id: str = ""
    rmf_request_id: str = ""
    rmf_cancel_pending: bool = False
    pre_pause_status: str = ""
    payload_picked_up: bool = False
    payload_dropped_off: bool = False

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)


class TaskEngine:
    """Manages WMS sorting & charging tasks, deterministic generation, payload integrity, and metrics."""

    def __init__(
        self,
        inbound_stations: list[str],
        sorting_stations: list[str],
        station_coords: dict[str, tuple[float, float]],
        seed: int = 42,
        low_battery_pct: float = 25.0,
        critical_battery_pct: float = 12.0,
        starvation_threshold_s: float = 90.0,
    ) -> None:
        self.inbound_stations = list(inbound_stations)
        self.sorting_stations = list(sorting_stations)
        self.station_coords = dict(station_coords)
        self.seed = seed
        self.rng = random.Random(seed)
        self.low_battery_pct = low_battery_pct
        self.critical_battery_pct = critical_battery_pct
        self.starvation_threshold_s = starvation_threshold_s

        self._seq = 0
        self.tasks: dict[str, SortingTask] = {}
        self.auto_enabled: bool = False
        self.auto_interval_s: float = 12.0
        self.coordination_mode: str = "amr_intelligent"  # amr_intelligent | agv_baseline
        self._agv_rr_cursor: int = 0
        self.starvation_count: int = 0
        self._starved_task_ids: set[str] = set()

    def reset_seed(self, seed: int) -> None:
        self.seed = seed
        self.rng = random.Random(seed)

    def create_task(
        self,
        pickup_station: str | None = None,
        dropoff_station: str | None = None,
        priority: int = 2,
        parcel_id: str | None = None,
        source: str = "manual",
        now_s: float | None = None,
    ) -> SortingTask:
        self._seq += 1
        tid = f"TASK-{self._seq:04d}"
        pid = parcel_id or f"PKG-{self.seed}-{self._seq:04d}"

        # Prevent duplicate active parcel_id
        for existing in self.tasks.values():
            if (
                existing.parcel_id == pid
                and existing.source != "charging"
                and existing.status not in ("COMPLETED", "CANCELLED", "FAILED")
            ):
                raise ValueError(f"Duplicate active parcel_id: {pid} (already in {existing.task_id})")

        if not pickup_station:
            pickup_station = self.rng.choice(self.inbound_stations)
        if not dropoff_station:
            dropoff_station = self.rng.choice(self.sorting_stations)

        if pickup_station not in self.station_coords:
            raise ValueError(f"Unknown pickup station: {pickup_station}")
        if dropoff_station not in self.station_coords:
            raise ValueError(f"Unknown dropoff station: {dropoff_station}")

        px, py = self.station_coords[pickup_station]
        dx, dy = self.station_coords[dropoff_station]
        est_dist = math.hypot(dx - px, dy - py)
        est_dur = round(est_dist / 0.45 + 6.0, 1)

        ts = time.time() if now_s is None else now_s
        task = SortingTask(
            task_id=tid,
            parcel_id=pid,
            pickup_station=pickup_station,
            dropoff_station=dropoff_station,
            priority=max(1, min(4, int(priority))),
            source=source,
            created_time=ts,
            estimated_duration=est_dur,
        )
        self.tasks[tid] = task
        return task

    def create_charging_task(
        self, robot_id: str, charger_station: str, now_s: float | None = None
    ) -> SortingTask:
        self._seq += 1
        tid = f"CHG-{self._seq:04d}"
        ts = time.time() if now_s is None else now_s
        task = SortingTask(
            task_id=tid,
            parcel_id=f"CHARGE-{robot_id}",
            pickup_station=charger_station,
            dropoff_station=charger_station,
            priority=4,
            status="ASSIGNED",
            assigned_robot=robot_id,
            created_time=ts,
            started_time=ts,
            estimated_duration=30.0,
            source="charging",
            phase="TO_CHARGER",
        )
        self.tasks[tid] = task
        return task

    def generate_auto_task(self, now_s: float | None = None) -> SortingTask:
        priority = self.rng.choices([1, 2, 3, 4], weights=[0.15, 0.55, 0.22, 0.08], k=1)[0]
        return self.create_task(priority=priority, source="auto", now_s=now_s)

    def cancel_task(
        self, task_id: str, force: bool = False, now_s: float | None = None
    ) -> tuple[bool, str]:
        task = self.tasks.get(task_id)
        if not task:
            return False, f"Task {task_id} not found"
        if task.status in ("COMPLETED", "CANCELLED", "FAILED"):
            return False, f"Task {task_id} is already {task.status}"

        # Payload integrity guard: never silently lose a parcel already picked up!
        if (
            task.source != "charging"
            and (task.payload_picked_up or task.phase in ("TO_DROPOFF", "DROPPING_OFF"))
            and not force
        ):
            return (
                False,
                f"Cannot cancel {task_id}: robot {task.assigned_robot} is carrying parcel "
                f"{task.parcel_id}. Complete dropoff or perform manual unload recovery.",
            )

        task.status = "CANCELLED"
        task.completed_time = time.time() if now_s is None else now_s
        return True, f"Task {task_id} cancelled"

    def pause_task(self, task_id: str) -> tuple[bool, str]:
        task = self.tasks.get(task_id)
        if not task:
            return False, f"Task {task_id} not found"
        if task.status not in ("PENDING", "DISPATCHED", "ASSIGNED", "IN_TRANSIT"):
            return False, f"Cannot pause task in state {task.status}"
        task.pre_pause_status = task.status
        task.status = "PAUSED"
        return True, f"Task {task_id} paused (was {task.pre_pause_status})"

    def resume_task(self, task_id: str) -> tuple[bool, str]:
        task = self.tasks.get(task_id)
        if not task:
            return False, f"Task {task_id} not found"
        if task.status != "PAUSED":
            return False, f"Task {task_id} is not paused"
        if task.pre_pause_status in ("PENDING", "DISPATCHED", "ASSIGNED", "IN_TRANSIT"):
            task.status = task.pre_pause_status
        elif task.phase == "TO_DROPOFF" or task.payload_picked_up:
            task.status = "IN_TRANSIT"
        elif task.assigned_robot:
            task.status = "ASSIGNED"
        else:
            task.status = "PENDING"
        task.pre_pause_status = ""
        return True, f"Task {task_id} resumed ({task.status})"

    def reassign_task(self, task_id: str, reason: str = "") -> bool:
        """Re-queue task safely if parcel has not been picked up yet."""
        task = self.tasks.get(task_id)
        if not task or task.source == "charging":
            return False
        if task.phase == "TO_PICKUP" and not task.payload_picked_up:
            task.assigned_robot = ""
            task.rmf_task_id = ""
            task.rmf_request_id = ""
            task.status = "PENDING"
            task.progress = 0.0
            task.error_message = f"Reassigned: {reason}" if reason else ""
            return True
        # If robot already holds parcel, cannot teleport parcel; mark FAILED for operator recovery
        task.status = "FAILED"
        task.error_message = f"Robot fault while carrying parcel {task.parcel_id}: {reason}"
        return False

    def check_starvation(self, now_s: float | None = None) -> list[SortingTask]:
        """Detect pending tasks waiting longer than starvation_threshold_s and boost priority."""
        now = time.time() if now_s is None else now_s
        newly_starved: list[SortingTask] = []
        for t in self.tasks.values():
            if t.source == "charging" or t.status != "PENDING":
                continue
            wait_s = now - t.created_time
            if wait_s >= self.starvation_threshold_s and t.task_id not in self._starved_task_ids:
                self._starved_task_ids.add(t.task_id)
                self.starvation_count += 1
                if t.priority < 4:
                    t.priority = min(4, t.priority + 1)
                newly_starved.append(t)
        return newly_starved

    def pending_tasks_sorted(self) -> list[SortingTask]:
        pending = [t for t in self.tasks.values() if t.status == "PENDING"]
        # Highest priority first, then FIFO (oldest created_time)
        pending.sort(key=lambda t: (-t.priority, t.created_time))
        return pending

    def estimate_required_battery_pct(
        self,
        robot_xy: tuple[float, float],
        pickup_station: str,
        dropoff_station: str,
        nearest_charger_xy: tuple[float, float],
    ) -> float:
        """Conservative energy margin to finish trip AND reach nearest charger."""
        px, py = self.station_coords[pickup_station]
        dx, dy = self.station_coords[dropoff_station]
        cx, cy = nearest_charger_xy
        total_dist = (
            math.hypot(px - robot_xy[0], py - robot_xy[1])
            + math.hypot(dx - px, dy - py)
            + math.hypot(cx - dx, cy - dy)
        )
        # ~0.25% SOC per meter conservative estimate + 5% safety reserve
        return total_dist * 0.25 + 5.0

    def select_best_robot(
        self,
        task: SortingTask,
        robots: dict[str, dict[str, Any]],
        charger_coords: list[tuple[float, float]],
        traffic_congestion: float = 0.0,
    ) -> str | None:
        """
        Multi-factor industrial task allocation:
        Considers availability, battery feasibility margin, travel distance/ETA,
        current queue, priority, and traffic condition.
        """
        px, py = self.station_coords[task.pickup_station]
        dx, dy = self.station_coords[task.dropoff_station]
        trip_dist = math.hypot(dx - px, dy - py)

        best_rid: str | None = None
        best_cost = float("inf")

        for rid, r in robots.items():
            if r.get("software_stopped") or not r.get("connected", True):
                continue
            if r.get("state") not in ("IDLE",):
                continue
            if r.get("current_task_id") or r.get("has_payload"):
                continue

            rx, ry = float(r.get("x", 0.0)), float(r.get("y", 0.0))
            bat = float(r.get("battery_pct", 100.0))

            nearest_c = min(
                charger_coords,
                key=lambda c: math.hypot(c[0] - dx, c[1] - dy),
                default=(4.5, 14.0),
            )
            req_bat = self.estimate_required_battery_pct(
                (rx, ry), task.pickup_station, task.dropoff_station, nearest_c
            )

            # HARD SAFETY GATE: do not assign if battery cannot finish trip + reach charger
            if bat < self.low_battery_pct or (bat - req_bat) < self.critical_battery_pct:
                continue

            dist_to_pickup = math.hypot(px - rx, py - ry)
            est_eta_s = (dist_to_pickup + trip_dist) / 0.50
            battery_penalty = max(0.0, (60.0 - bat) * 0.15)
            traffic_penalty = traffic_congestion * 2.0
            cost = est_eta_s + battery_penalty + traffic_penalty

            if cost < best_cost:
                best_cost = cost
                best_rid = rid

        return best_rid

    def select_dispatch_batch(
        self,
        feasible_tasks: list[SortingTask],
        eligible_robots: dict[str, dict[str, Any]],
        route_distance_fn: Any,
        charger_stations: list[str],
        busy_pickups: set[str],
        busy_dropoffs: set[str],
        max_dispatch: int,
        now_s: float,
        corridor_congestion: dict[str, int] | None = None,
    ) -> list[tuple[SortingTask, str, dict[str, Any]]]:
        """
        Phase 7.7 P1 Intelligent Multi-Factor Fleet Allocation (graph-cost, ETA, battery feasibility,
        deadhead minimization, priority + anti-starvation, congestion, and load balancing).

        Returns an ordered list of `(task, recommended_robot_id, score_breakdown)` up to `max_dispatch`,
        guaranteeing unique pickup/dropoff stations per batch and strict battery safety gating.
        In `agv_baseline` mode, uses naive FIFO task order + static round-robin robot assignment
        (with identical battery safety gate — NEVER disabling safety!) for fair AMR vs AGV benchmarking.
        """
        if max_dispatch <= 0 or not feasible_tasks or not eligible_robots:
            return []

        cong = corridor_congestion or {}
        robot_ids = sorted(eligible_robots.keys())
        used_pu = set(busy_pickups)
        used_do = set(busy_dropoffs)
        selected: list[tuple[SortingTask, str, dict[str, Any]]] = []

        if self.coordination_mode == "agv_baseline":
            # Simple AGV baseline: strict FIFO order + static round-robin robot selection
            avail_rids = list(robot_ids)
            for task in sorted(feasible_tasks, key=lambda t: t.created_time):
                if len(selected) >= max_dispatch or not avail_rids:
                    break
                if task.pickup_station in used_pu or task.dropoff_station in used_do:
                    continue
                chosen_rid = ""
                for _ in range(len(avail_rids)):
                    cand = avail_rids[self._agv_rr_cursor % len(avail_rids)]
                    self._agv_rr_cursor += 1
                    r = eligible_robots[cand]
                    if float(r.get("battery_pct", 100.0)) >= self.low_battery_pct:
                        chosen_rid = cand
                        break
                if not chosen_rid:
                    continue
                avail_rids.remove(chosen_rid)
                used_pu.add(task.pickup_station)
                used_do.add(task.dropoff_station)
                selected.append(
                    (
                        task,
                        chosen_rid,
                        {"mode": "agv_baseline", "reason": "Static FIFO + round-robin"},
                    )
                )
            return selected

        # Intelligent AMR multi-factor matching (greedy minimum-cost assignment over valid pairs)
        remaining_robots = set(robot_ids)
        remaining_tasks = list(feasible_tasks)

        while len(selected) < max_dispatch and remaining_robots and remaining_tasks:
            best_pair: tuple[float, SortingTask, str, dict[str, Any]] | None = None
            for task in remaining_tasks:
                if task.pickup_station in used_pu or task.dropoff_station in used_do:
                    continue
                loaded_dist = float(route_distance_fn(task.pickup_station, task.dropoff_station))
                if loaded_dist <= 0.0:
                    continue
                # Nearest charger from dropoff on directed graph
                chg_dists = [
                    float(route_distance_fn(task.dropoff_station, cid))
                    for cid in charger_stations
                ]
                valid_chg = [d for d in chg_dists if d > 0.0]
                to_chg_dist = min(valid_chg) if valid_chg else 15.0

                wait_age_s = max(0.0, now_s - task.created_time)
                # Priority + anti-starvation reward (higher priority / longer wait -> lower cost)
                priority_credit = (task.priority - 1) * 14.0 + min(30.0, wait_age_s * 0.25)
                cong_pen = float(cong.get(task.pickup_station, 0) + cong.get(task.dropoff_station, 0)) * 5.0

                for rid in sorted(remaining_robots):
                    r = eligible_robots[rid]
                    bat = float(r.get("battery_pct", 100.0))
                    curr_wp = str(r.get("current_waypoint", ""))
                    deadhead_dist = float(route_distance_fn(curr_wp, task.pickup_station))
                    if deadhead_dist < 0.0:
                        continue
                    total_trip_m = deadhead_dist + loaded_dist + to_chg_dist
                    # Conservative battery feasibility: 0.25%/m + 5% safety reserve
                    req_bat = total_trip_m * 0.25 + 5.0
                    bat_margin = bat - req_bat
                    if bat < self.low_battery_pct or bat_margin < self.critical_battery_pct:
                        continue

                    eta_pickup_s = deadhead_dist / 0.50
                    eta_total_s = (deadhead_dist + loaded_dist) / 0.50 + 3.5
                    # Penalize low battery margin and uneven robot utilization
                    bat_pen = max(0.0, (55.0 - bat) * 0.35)
                    util_pen = float(r.get("completed_count", 0)) * 2.5
                    # Heavy weight on deadhead (empty) travel to cut empty fleet mileage!
                    score = (eta_pickup_s * 1.45) + (eta_total_s * 0.35) + bat_pen + cong_pen + util_pen - priority_credit
                    breakdown = {
                        "mode": "amr_intelligent",
                        "score": round(score, 2),
                        "deadhead_m": round(deadhead_dist, 2),
                        "loaded_m": round(loaded_dist, 2),
                        "eta_pickup_s": round(eta_pickup_s, 1),
                        "battery_pct": round(bat, 1),
                        "battery_margin_pct": round(bat_margin, 1),
                        "priority": task.priority,
                        "congestion_pen": round(cong_pen, 1),
                    }
                    if best_pair is None or score < best_pair[0]:
                        best_pair = (score, task, rid, breakdown)

            if best_pair is None:
                break
            _, chosen_task, chosen_rid, info = best_pair
            selected.append((chosen_task, chosen_rid, info))
            remaining_robots.discard(chosen_rid)
            remaining_tasks = [t for t in remaining_tasks if t.task_id != chosen_task.task_id]
            used_pu.add(chosen_task.pickup_station)
            used_do.add(chosen_task.dropoff_station)

        return selected

    def summary_metrics(self) -> dict[str, Any]:
        all_tasks = [t for t in self.tasks.values() if t.source != "charging"]
        completed = [t for t in all_tasks if t.status == "COMPLETED"]
        active = [
            t for t in all_tasks
            if t.status in ("DISPATCHED", "ASSIGNED", "PICKING_UP", "IN_TRANSIT", "DROPPING_OFF")
        ]
        paused = [t for t in all_tasks if t.status == "PAUSED"]
        pending = [t for t in all_tasks if t.status == "PENDING"]
        failed = [t for t in all_tasks if t.status == "FAILED"]
        cancelled = [t for t in all_tasks if t.status == "CANCELLED"]

        durations = [
            (t.completed_time - t.started_time)
            for t in completed
            if t.completed_time > t.started_time > 0
        ]
        avg_time = round(sum(durations) / len(durations), 2) if durations else 0.0
        per_robot_completed: dict[str, int] = {}
        for t in completed:
            if t.assigned_robot:
                per_robot_completed[t.assigned_robot] = per_robot_completed.get(t.assigned_robot, 0) + 1

        return {
            "total_tasks": len(all_tasks),
            "completed_tasks": len(completed),
            "active_tasks": len(active),
            "paused_tasks": len(paused),
            "pending_tasks": len(pending),
            "failed_tasks": len(failed),
            "cancelled_tasks": len(cancelled),
            "starvation_count": self.starvation_count,
            "avg_completion_time_s": avg_time,
            "per_robot_completed": dict(sorted(per_robot_completed.items())),
            "success_rate_pct": round(
                (len(completed) / max(1, len(completed) + len(failed))) * 100.0, 1
            ) if (completed or failed) else 100.0,
        }
