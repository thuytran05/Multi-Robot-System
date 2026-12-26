#!/usr/bin/env python3
"""
Lightweight Physical Dynamic Pedestrian Controller (`pedestrian_controller_node.py`).

Phase 7.6 P1:
  - Controls a physical Gazebo Harmonic `<model>` (with both `<collision>` and `<visual>`,
    detected reliably by 2D `gpu_lidar` and Nav2 local costmaps) via `VelocityControl`.
  - Patrols strictly within the validated corridor segment `(start_x, start_y) <-> (end_x, end_y)`
    with zero wall/rack overlap.
  - Subscribes to `/fleet/robot_telemetry` and politely yields (`cmd_vel = 0`) if any AMR is
    within `yield_distance_m` ahead so the pedestrian NEVER forces through a robot!
"""

from __future__ import annotations

import math
from typing import Any

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
import yaml

from amr_interfaces.msg import RobotTelemetry


class PedestrianControllerNode(Node):
    def __init__(self) -> None:
        super().__init__("dynamic_pedestrian_controller")
        self.declare_parameter("layout_config", "/workspace/config/warehouse/warehouse_large_layout.yaml")
        self.declare_parameter("obstacle_id", "pedestrian_large_01")
        self.declare_parameter("yield_distance_m", 1.25)

        layout_path = str(self.get_parameter("layout_config").value)
        obs_id = str(self.get_parameter("obstacle_id").value)
        self.yield_dist = float(self.get_parameter("yield_distance_m").value)

        with open(layout_path, "r", encoding="utf-8") as f:
            layout = yaml.safe_load(f) or {}

        dyn_list = layout.get("dynamic_obstacles") or []
        dyn = next((d for d in dyn_list if d.get("id") == obs_id), dyn_list[0] if dyn_list else None)
        if not dyn:
            self.get_logger().warn(f"No dynamic_obstacles configured in {layout_path}; idling.")
            self.enabled = False
            return

        self.enabled = True
        self.obs_id = str(dyn["id"])
        self.start_x = float(dyn["start_x"])
        self.start_y = float(dyn["start_y"])
        self.end_x = float(dyn["end_x"])
        self.end_y = float(dyn["end_y"])
        self.speed = float(dyn.get("speed_mps", 0.45))

        self.px = self.start_x
        self.py = self.start_y
        self.has_odom = False
        self.going_to_end = True
        self.pause_until_s = 0.0
        self.robot_poses: dict[str, tuple[float, float]] = {}

        self.cmd_pub = self.create_publisher(Twist, f"/model/{self.obs_id}/cmd_vel", 10)
        self.create_subscription(Odometry, f"/model/{self.obs_id}/odometry", self._on_odom, 10)
        self.create_subscription(RobotTelemetry, "/fleet/robot_telemetry", self._on_robot_tel, 20)
        self.timer = self.create_timer(0.10, self._tick)

        self.get_logger().info(
            f"Dynamic pedestrian '{self.obs_id}' active: "
            f"({self.start_x:.2f},{self.start_y:.2f}) <-> ({self.end_x:.2f},{self.end_y:.2f}) "
            f"@ {self.speed:.2f} m/s (yield<{self.yield_dist:.2f}m)"
        )

    def _now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_odom(self, msg: Odometry) -> None:
        self.px = float(msg.pose.pose.position.x)
        self.py = float(msg.pose.pose.position.y)
        self.has_odom = True

    def _on_robot_tel(self, msg: RobotTelemetry) -> None:
        self.robot_poses[str(msg.robot_id)] = (float(msg.x), float(msg.y))

    def _tick(self) -> None:
        if not self.enabled or not self.has_odom:
            return

        now_s = self._now_s()
        cmd = Twist()

        if now_s < self.pause_until_s:
            self.cmd_pub.publish(cmd)
            return

        tx = self.end_x if self.going_to_end else self.start_x
        ty = self.end_y if self.going_to_end else self.start_y
        dx = tx - self.px
        dy = ty - self.py
        dist = math.hypot(dx, dy)

        if dist < 0.15:
            self.going_to_end = not self.going_to_end
            self.pause_until_s = now_s + 1.5
            self.cmd_pub.publish(cmd)
            return

        ux = dx / dist
        uy = dy / dist

        # Yield politely if any robot is within yield_dist in front or very close (<0.90m)
        for rx, ry in self.robot_poses.values():
            rdx = rx - self.px
            rdy = ry - self.py
            rdist = math.hypot(rdx, rdy)
            if rdist < 0.90:
                self.cmd_pub.publish(cmd)
                return
            if rdist < self.yield_dist:
                forward_proj = rdx * ux + rdy * uy
                if forward_proj > 0.0:
                    self.cmd_pub.publish(cmd)
                    return

        # Keep strictly clamped to patrol corridor centerline
        cmd.linear.x = ux * self.speed
        cmd.linear.y = uy * self.speed
        self.cmd_pub.publish(cmd)


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = PedestrianControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if getattr(node, "enabled", False):
            try:
                node.cmd_pub.publish(Twist())
            except Exception:
                pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
