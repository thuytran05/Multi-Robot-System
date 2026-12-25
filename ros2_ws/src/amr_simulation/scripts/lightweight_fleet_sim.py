#!/usr/bin/env python3
"""
Lightweight Kinematic Multi-Robot Simulator for 10-20 Robot Scale/Stress Testing.

IMPORTANT: This node is explicitly separated from Gazebo Harmonic physics simulation.
Benchmark reports MUST label runs using this engine as `lightweight` (never `gazebo`).
It exposes the exact same ROS 2 topics and TF frames as Gazebo + EKF + AMCL so the
entire Open-RMF fleet adapter, task manager, traffic coordinator, backend, and
commercial dashboard run unmodified at scale (10-20 robots).
"""

from __future__ import annotations

import math
from pathlib import Path
from typing import Any

import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState, LaserScan
from tf2_ros import TransformBroadcaster
import yaml


def yaw_to_quat(yaw: float) -> tuple[float, float, float, float]:
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


class LightweightRobot:
    def __init__(self, robot_id: str, x: float, y: float, yaw: float) -> None:
        self.robot_id = robot_id
        self.x = x
        self.y = y
        self.yaw = yaw
        self.vx = 0.0
        self.wz = 0.0
        self.cmd_vx = 0.0
        self.cmd_wz = 0.0
        self.last_cmd_time = 0.0
        self.wheel_l = 0.0
        self.wheel_r = 0.0


class LightweightFleetSimNode(Node):
    def __init__(self) -> None:
        super().__init__("lightweight_fleet_sim")
        self.declare_parameter("fleet_config", "/workspace/config/fleet/standard_5.yaml")
        self.declare_parameter("layout_config", "/workspace/config/warehouse/warehouse_layout.yaml")
        self.declare_parameter("wheel_radius", 0.0435)
        self.declare_parameter("wheel_separation", 0.32)

        fleet_path = Path(self.get_parameter("fleet_config").value)
        layout_path = Path(self.get_parameter("layout_config").value)
        self.wheel_radius = float(self.get_parameter("wheel_radius").value)
        self.wheel_sep = float(self.get_parameter("wheel_separation").value)

        with fleet_path.open("r", encoding="utf-8") as f:
            fleet_cfg = yaml.safe_load(f)
        with layout_path.open("r", encoding="utf-8") as f:
            self.layout = yaml.safe_load(f)

        self.wh_w = float(self.layout["warehouse"]["width"])
        self.wh_h = float(self.layout["warehouse"]["height"])
        self.racks = self.layout.get("racks", [])

        self.tf_broadcaster = TransformBroadcaster(self)
        self.robots: dict[str, LightweightRobot] = {}
        self.odom_pubs: dict[str, Any] = {}
        self.scan_pubs: dict[str, Any] = {}
        self.imu_pubs: dict[str, Any] = {}
        self.joint_pubs: dict[str, Any] = {}
        self.gt_pubs: dict[str, Any] = {}

        for r in fleet_cfg["robots"]:
            rid = r["id"]
            sp = r["spawn"]
            rob = LightweightRobot(rid, float(sp["x"]), float(sp["y"]), float(sp["yaw"]))
            self.robots[rid] = rob
            self.create_subscription(
                Twist,
                f"/{rid}/cmd_vel",
                lambda msg, r_id=rid: self._on_cmd(r_id, msg),
                10,
            )
            self.odom_pubs[rid] = self.create_publisher(Odometry, f"/{rid}/odom", 10)
            self.scan_pubs[rid] = self.create_publisher(LaserScan, f"/{rid}/scan", 5)
            self.imu_pubs[rid] = self.create_publisher(Imu, f"/{rid}/imu/data", 10)
            self.joint_pubs[rid] = self.create_publisher(JointState, f"/{rid}/joint_states", 10)
            self.gt_pubs[rid] = self.create_publisher(PoseStamped, f"/{rid}/ground_truth_pose", 10)

        self.dt = 0.05  # 20 Hz kinematic step
        self.step_count = 0
        self.timer = self.create_timer(self.dt, self._step)
        self.get_logger().info(
            f"Lightweight kinematic simulator active for {len(self.robots)} robots "
            f"(explicitly non-Gazebo scale mode)."
        )

    def _on_cmd(self, rid: str, msg: Twist) -> None:
        rob = self.robots[rid]
        rob.cmd_vx = max(-0.4, min(0.8, msg.linear.x))
        rob.cmd_wz = max(-1.5, min(1.5, msg.angular.z))
        rob.last_cmd_time = self.get_clock().now().nanoseconds * 1e-9

    def _clamp_free_space(self, x: float, y: float) -> tuple[float, float]:
        x = max(0.45, min(self.wh_w - 0.45, x))
        y = max(0.45, min(self.wh_h - 0.45, y))
        return x, y

    def _step(self) -> None:
        now = self.get_clock().now()
        now_s = now.nanoseconds * 1e-9
        now_msg = now.to_msg()
        self.step_count += 1
        publish_scan = (self.step_count % 4 == 0)  # 5 Hz scan

        tfs: list[TransformStamped] = []
        for rid, rob in self.robots.items():
            # Command timeout watchdog
            if now_s - rob.last_cmd_time > 0.6:
                rob.cmd_vx = 0.0
                rob.cmd_wz = 0.0

            # Smooth accel limiting
            dv = max(-0.08, min(0.05, rob.cmd_vx - rob.vx))
            dw = max(-0.20, min(0.20, rob.cmd_wz - rob.wz))
            rob.vx += dv
            rob.wz += dw

            rob.yaw = math.atan2(
                math.sin(rob.yaw + rob.wz * self.dt),
                math.cos(rob.yaw + rob.wz * self.dt),
            )
            nx = rob.x + rob.vx * math.cos(rob.yaw) * self.dt
            ny = rob.y + rob.vx * math.sin(rob.yaw) * self.dt
            rob.x, rob.y = self._clamp_free_space(nx, ny)

            # Differential drive wheel kinematics
            vl = rob.vx - rob.wz * (self.wheel_sep / 2.0)
            vr = rob.vx + rob.wz * (self.wheel_sep / 2.0)
            rob.wheel_l += (vl / self.wheel_radius) * self.dt
            rob.wheel_r += (vr / self.wheel_radius) * self.dt

            qx, qy, qz, qw = yaw_to_quat(rob.yaw)

            # Single-owner TF: map -> <rid>/odom (identity) and <rid>/odom -> <rid>/base_footprint
            tf_map = TransformStamped()
            tf_map.header.stamp = now_msg
            tf_map.header.frame_id = "map"
            tf_map.child_frame_id = f"{rid}/odom"
            tf_map.transform.rotation.w = 1.0
            tfs.append(tf_map)

            tf_odom = TransformStamped()
            tf_odom.header.stamp = now_msg
            tf_odom.header.frame_id = f"{rid}/odom"
            tf_odom.child_frame_id = f"{rid}/base_footprint"
            tf_odom.transform.translation.x = rob.x
            tf_odom.transform.translation.y = rob.y
            tf_odom.transform.rotation.x = qx
            tf_odom.transform.rotation.y = qy
            tf_odom.transform.rotation.z = qz
            tf_odom.transform.rotation.w = qw
            tfs.append(tf_odom)

            # Odometry
            odom = Odometry()
            odom.header.stamp = now_msg
            odom.header.frame_id = f"{rid}/odom"
            odom.child_frame_id = f"{rid}/base_footprint"
            odom.pose.pose.position.x = rob.x
            odom.pose.pose.position.y = rob.y
            odom.pose.pose.orientation.x = qx
            odom.pose.pose.orientation.y = qy
            odom.pose.pose.orientation.z = qz
            odom.pose.pose.orientation.w = qw
            odom.twist.twist.linear.x = rob.vx
            odom.twist.twist.angular.z = rob.wz
            self.odom_pubs[rid].publish(odom)

            # Ground truth pose (evaluation only)
            gt = PoseStamped()
            gt.header.stamp = now_msg
            gt.header.frame_id = "map"
            gt.pose = odom.pose.pose
            self.gt_pubs[rid].publish(gt)

            # IMU
            imu = Imu()
            imu.header.stamp = now_msg
            imu.header.frame_id = f"{rid}/imu_link"
            imu.angular_velocity.z = rob.wz
            imu.linear_acceleration.z = 9.81
            self.imu_pubs[rid].publish(imu)

            # Joint states
            js = JointState()
            js.header.stamp = now_msg
            js.name = [f"{rid}/left_wheel_joint", f"{rid}/right_wheel_joint"]
            js.position = [rob.wheel_l, rob.wheel_r]
            self.joint_pubs[rid].publish(js)

            if publish_scan:
                scan = LaserScan()
                scan.header.stamp = now_msg
                scan.header.frame_id = f"{rid}/laser_link"
                scan.angle_min = -math.pi
                scan.angle_max = math.pi
                n_rays = 72
                scan.angle_increment = (2.0 * math.pi) / n_rays
                scan.range_min = 0.14
                scan.range_max = 10.0
                scan.ranges = [5.0] * n_rays
                self.scan_pubs[rid].publish(scan)

        self.tf_broadcaster.sendTransform(tfs)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = LightweightFleetSimNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
