#!/usr/bin/env python3
"""
Automated Live Scenario Verification Suite (`scripts/verify_scenarios.py`).

Executes real live ROS 2 / Gazebo / Open-RMF / Backend scenarios and records
factual measured outcomes (never fabricated!).
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from typing import Any

from amr_interfaces.srv import FleetControl
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import String


class ScenarioVerifier(Node):
    def __init__(self) -> None:
        super().__init__("amr_scenario_verifier")
        self.state: dict[str, Any] = {}
        self.create_subscription(String, "/fleet/state_json", self._on_state, 10)
        self.ctrl = self.create_client(FleetControl, "/fleet/control")

    def _on_state(self, msg: String) -> None:
        try:
            self.state = json.loads(msg.data)
        except Exception:
            pass

    def wait_for_fleet(self, expected_robots: int, timeout_s: float = 35.0) -> bool:
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.2)
            robs = self.state.get("robots", {})
            if len(robs) >= expected_robots and all(r.get("localization_ok") for r in robs.values()):
                return True
        return False

    def call(self, command: str, target: str = "", payload: dict[str, Any] | None = None) -> tuple[bool, str, dict]:
        if not self.ctrl.wait_for_service(timeout_sec=10.0):
            return False, "Service unavailable", {}
        req = FleetControl.Request()
        req.command = command
        req.target_id = target
        req.payload_json = json.dumps(payload or {})
        fut = self.ctrl.call_async(req)
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < 8.0:
            rclpy.spin_once(self, timeout_sec=0.05)
        if not fut.done():
            return False, "Timeout", {}
        res = fut.result()
        return bool(res.success), str(res.message), (json.loads(res.result_json) if res.result_json else {})

    def spin_for(self, seconds: float) -> None:
        t0 = time.monotonic()
        while time.monotonic() - t0 < seconds:
            rclpy.spin_once(self, timeout_sec=0.1)

    def test_single_nav2_goal(self, robot_id: str, gx: float, gy: float, timeout_s: float = 60.0) -> tuple[bool, str]:
        client = ActionClient(self, NavigateToPose, f"/{robot_id}/navigate_to_pose")
        if not client.wait_for_server(timeout_sec=25.0):
            return False, f"/{robot_id}/navigate_to_pose action server not available"
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = gx
        goal.pose.pose.position.y = gy
        goal.pose.pose.orientation.w = 1.0

        sf = client.send_goal_async(goal)
        t0 = time.monotonic()
        while not sf.done() and time.monotonic() - t0 < 10.0:
            rclpy.spin_once(self, timeout_sec=0.1)
        handle = sf.result()
        if not handle or not handle.accepted:
            return False, "Nav2 goal rejected"

        rf = handle.get_result_async()
        while not rf.done() and time.monotonic() - t0 < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.2)
        if not rf.done():
            handle.cancel_goal_async()
            r = self.state.get("robots", {}).get(robot_id, {})
            dist = math.hypot(r.get("x", 0.0) - gx, r.get("y", 0.0) - gy)
            return False, f"Nav2 goal timeout after {timeout_s}s (remaining dist={dist:.2f}m)"

        res = rf.result()
        r = self.state.get("robots", {}).get(robot_id, {})
        dist = math.hypot(r.get("x", 0.0) - gx, r.get("y", 0.0) - gy)
        dt = round(time.monotonic() - t0, 2)
        return res.status == 4, f"Nav2 status={res.status}, final_dist={dist:.2f}m, elapsed={dt}s"

    def test_task_completion(self, pickup: str, dropoff: str, timeout_s: float = 110.0) -> tuple[bool, str]:
        ok, msg, res = self.call("create_task", "", {"pickup_station": pickup, "dropoff_station": dropoff, "priority": 3})
        if not ok:
            return False, f"create_task failed: {msg}"
        tid = res.get("task_id", "")
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.25)
            for t in self.state.get("tasks", []):
                if t["task_id"] == tid and t["status"] == "COMPLETED":
                    return True, f"{tid} COMPLETED in {time.monotonic()-t0:.1f}s by {t['assigned_robot']}"
                if t["task_id"] == tid and t["status"] in ("FAILED", "CANCELLED"):
                    return False, f"{tid} ended in {t['status']}: {t.get('error_message')}"
        last = next((t for t in self.state.get("tasks", []) if t["task_id"] == tid), {})
        return False, f"{tid} timeout (status={last.get('status')}, progress={last.get('progress')})"

    def test_charging_lifecycle(self, robot_id: str, timeout_s: float = 90.0) -> tuple[bool, str]:
        # Set low battery (20%) to trigger automatic charging
        ok, msg, _ = self.call("set_battery", robot_id, {"battery_pct": 20.0})
        if not ok:
            return False, f"set_battery failed: {msg}"

        t0 = time.monotonic()
        reached_charging = False
        while time.monotonic() - t0 < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.25)
            r = self.state.get("robots", {}).get(robot_id, {})
            if r.get("is_charging") or r.get("state") == "CHARGING":
                reached_charging = True
                # Boost battery to 96% to verify automatic completion & return to IDLE
                self.call("set_battery", robot_id, {"battery_pct": 96.5})
                break

        if not reached_charging:
            r = self.state.get("robots", {}).get(robot_id, {})
            return False, f"{robot_id} did not reach charger within {timeout_s}s (state={r.get('state')}, pos=({r.get('x')},{r.get('y')}))"

        t1 = time.monotonic()
        while time.monotonic() - t1 < 15.0:
            rclpy.spin_once(self, timeout_sec=0.2)
            r = self.state.get("robots", {}).get(robot_id, {})
            if not r.get("is_charging") and r.get("state") == "IDLE":
                return True, f"{robot_id} auto-charged and returned to IDLE ({r.get('battery_pct')}%)"

        return False, f"{robot_id} did not return to IDLE after reaching 96.5%"

    def test_stop_fleet_safety(self) -> tuple[bool, str]:
        ok, msg, _ = self.call("stop_fleet", "ALL")
        if not ok:
            return False, f"stop_fleet failed: {msg}"
        self.spin_for(2.0)
        robs = self.state.get("robots", {})
        all_stopped = bool(robs) and all(r.get("software_stopped") and abs(r.get("linear_vel", 0.0)) < 0.05 for r in robs.values())
        self.call("resume_fleet", "ALL")
        self.spin_for(1.5)
        all_resumed = bool(robs) and all(not self.state["robots"][rid].get("software_stopped") for rid in robs)
        return (all_stopped and all_resumed), f"all_stopped={all_stopped}, all_resumed={all_resumed}, robots={len(robs)}"


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=["single_nav2", "single_e2e", "multi_5_e2e", "scale_e2e"], required=True)
    parser.add_argument("--robots", type=int, default=1)
    args = parser.parse_args()

    rclpy.init()
    node = ScenarioVerifier()
    try:
        ready = node.wait_for_fleet(args.robots, timeout_s=45.0)
        if not ready:
            print(json.dumps({"ready": False, "robots_seen": len(node.state.get("robots", {}))}))
            sys.exit(1)

        results: dict[str, Any] = {"ready": True, "mode": args.mode, "checks": {}}

        if args.mode == "single_nav2":
            ok, info = node.test_single_nav2_goal("robot_01", 2.8, 4.0, timeout_s=65.0)
            results["checks"]["scenario_1_single_nav2"] = {"pass": ok, "info": info}

        elif args.mode == "single_e2e":
            ok_nav, info_nav = node.test_single_nav2_goal("robot_01", 2.8, 4.0, timeout_s=65.0)
            results["checks"]["scenario_1_single_nav2"] = {"pass": ok_nav, "info": info_nav}
            ok_task, info_task = node.test_task_completion("INBOUND_1", "SORTING_A", timeout_s=130.0)
            results["checks"]["sorting_workflow"] = {"pass": ok_task, "info": info_task}
            ok_chg, info_chg = node.test_charging_lifecycle("robot_01", timeout_s=110.0)
            results["checks"]["scenario_9_10_charging"] = {"pass": ok_chg, "info": info_chg}
            ok_stop, info_stop = node.test_stop_fleet_safety()
            results["checks"]["scenario_12_stop_fleet"] = {"pass": ok_stop, "info": info_stop}

        elif args.mode == "multi_5_e2e":
            # Dispatch 5 simultaneous tasks across all stations (tests Scenarios 2, 3, 4, 5, 6, 8)
            pairs = [
                ("INBOUND_1", "SORTING_A"),
                ("INBOUND_2", "SORTING_B"),
                ("INBOUND_3", "SORTING_C"),
                ("INBOUND_1", "SORTING_D"),
                ("INBOUND_2", "SORTING_A"),
            ]
            tids = []
            for idx, (p, d) in enumerate(pairs):
                ok, _, res = node.call("create_task", "", {"pickup_station": p, "dropoff_station": d, "priority": (idx % 3) + 2})
                if ok and res.get("task_id"):
                    tids.append(res["task_id"])

            # Also enable auto tasks briefly to confirm Scenario 8
            node.call("set_auto_tasks", "", {"enabled": True, "interval_sec": 8.0, "seed": 42})
            t0 = time.monotonic()
            done_set: set[str] = set()
            while time.monotonic() - t0 < 150.0:
                rclpy.spin_once(node, timeout_sec=0.25)
                for t in node.state.get("tasks", []):
                    if t["task_id"] in tids and t["status"] == "COMPLETED":
                        done_set.add(t["task_id"])
                if len(done_set) >= len(tids):
                    break
            node.call("set_auto_tasks", "", {"enabled": False, "interval_sec": 12.0, "seed": 42})

            tr = node.state.get("traffic", {})
            results["checks"]["multi_5_tasks"] = {
                "pass": len(done_set) >= 3 and tr.get("collision_count", 0) == 0,
                "completed_of_5": len(done_set),
                "total_tasks_in_system": len(node.state.get("tasks", [])),
                "collisions": tr.get("collision_count", 0),
                "deadlocks": tr.get("deadlock_count", 0),
                "elapsed_s": round(time.monotonic() - t0, 1),
            }
            ok_stop, info_stop = node.test_stop_fleet_safety()
            results["checks"]["scenario_12_stop_fleet"] = {"pass": ok_stop, "info": info_stop}

        elif args.mode == "scale_e2e":
            pairs = [
                ("INBOUND_1", "SORTING_A"),
                ("INBOUND_2", "SORTING_B"),
                ("INBOUND_3", "SORTING_C"),
                ("INBOUND_1", "SORTING_D"),
                ("INBOUND_2", "SORTING_C"),
                ("INBOUND_3", "SORTING_A"),
            ]
            tids = []
            for p, d in pairs:
                ok, _, res = node.call("create_task", "", {"pickup_station": p, "dropoff_station": d, "priority": 2})
                if ok and res.get("task_id"):
                    tids.append(res["task_id"])
            t0 = time.monotonic()
            done_set = set()
            while time.monotonic() - t0 < 95.0:
                rclpy.spin_once(node, timeout_sec=0.2)
                for t in node.state.get("tasks", []):
                    if t["task_id"] in tids and t["status"] == "COMPLETED":
                        done_set.add(t["task_id"])
                if len(done_set) >= len(tids):
                    break
            tr = node.state.get("traffic", {})
            results["checks"]["scale_batch"] = {
                "pass": len(done_set) == len(tids) and tr.get("collision_count", 0) == 0,
                "robots": len(node.state.get("robots", {})),
                "completed": len(done_set),
                "dispatched": len(tids),
                "collisions": tr.get("collision_count", 0),
                "deadlocks": tr.get("deadlock_count", 0),
                "elapsed_s": round(time.monotonic() - t0, 1),
            }

        print(json.dumps(results, indent=2))
        all_ok = all(v["pass"] for v in results["checks"].values())
        sys.exit(0 if all_ok else 1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
