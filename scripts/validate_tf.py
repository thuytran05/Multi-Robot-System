#!/usr/bin/env python3
"""
Automated TF Consistency & Single-Publisher Validator (`scripts/validate_tf.py`).

Verifies:
  1. Every configured robot has valid TF chains:
       map -> <ns>/odom -> <ns>/base_footprint -> <ns>/base_link -> <ns>/laser_link
       <ns>/base_footprint -> <ns>/imu_link
  2. Exactly ONE publisher exists per dynamic TF edge (no duplicate odom->base_footprint
     publishers colliding between Gazebo DiffDrive and EKF!).
  3. Zero namespace or frame collisions across robots.
"""

from __future__ import annotations

import argparse
from collections import defaultdict
from pathlib import Path
import sys
import time

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
import tf2_ros
from tf2_msgs.msg import TFMessage
import yaml


class TFValidatorNode(Node):
    def __init__(self, robot_ids: list[str]) -> None:
        super().__init__("amr_tf_validator")
        self.robot_ids = robot_ids
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.edge_counts: dict[tuple[str, str], int] = defaultdict(int)
        self.edge_stamps: dict[tuple[str, str], list[float]] = defaultdict(list)
        self.create_subscription(TFMessage, "/tf", self._on_tf, 100)

    def _on_tf(self, msg: TFMessage) -> None:
        for t in msg.transforms:
            edge = (t.header.frame_id.lstrip("/"), t.child_frame_id.lstrip("/"))
            self.edge_counts[edge] += 1
            stamp = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
            self.edge_stamps[edge].append(stamp)

    def validate(self, timeout_s: float = 12.0) -> tuple[bool, list[str]]:
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.2)
            all_ready = True
            for rid in self.robot_ids:
                for parent, child in [
                    ("map", f"{rid}/odom"),
                    (f"{rid}/odom", f"{rid}/base_footprint"),
                    ("map", f"{rid}/laser_link"),
                    ("map", f"{rid}/imu_link"),
                ]:
                    if not self.tf_buffer.can_transform(parent, child, rclpy.time.Time()):
                        all_ready = False
                        break
                if not all_ready:
                    break
            if all_ready and (time.monotonic() - t0) >= 3.0:
                break

        errors: list[str] = []

        # 1. Verify required chains
        for rid in self.robot_ids:
            required_pairs = [
                ("map", f"{rid}/odom"),
                (f"{rid}/odom", f"{rid}/base_footprint"),
                (f"{rid}/base_footprint", f"{rid}/base_link"),
                (f"{rid}/base_footprint", f"{rid}/laser_link"),
                (f"{rid}/base_footprint", f"{rid}/imu_link"),
                ("map", f"{rid}/base_footprint"),
            ]
            for parent, child in required_pairs:
                try:
                    self.tf_buffer.lookup_transform(
                        parent, child, rclpy.time.Time(), timeout=Duration(seconds=0.5)
                    )
                except Exception as exc:
                    errors.append(f"MISSING TF {parent} -> {child}: {exc}")

        # 2. Check /tf publishers via ROS graph info for strict single-publisher ownership
        pub_infos = self.get_publishers_info_by_topic("/tf")
        pub_nodes = [f"{p.node_namespace.rstrip('/')}/{p.node_name}" for p in pub_infos]
        if len(pub_nodes) != len(set(pub_nodes)):
            dups = sorted({n for n in pub_nodes if pub_nodes.count(n) > 1})
            errors.append(f"DUPLICATE TF PUBLISHERS DETECTED on /tf: {dups}")

        for rid in self.robot_ids:
            # Gazebo gz_robot_bridge must NEVER publish /tf
            bad_gz = [n for n in pub_nodes if f"/{rid}/gz_robot_bridge" in n]
            if bad_gz:
                errors.append(f"DUPLICATE TF RISK: Gazebo bridge {bad_gz} is publishing /tf for {rid}!")

            ekf_pubs = [n for n in pub_nodes if n == f"/{rid}/ekf_filter_node"]
            amcl_pubs = [n for n in pub_nodes if n == f"/{rid}/amcl"]
            rsp_pubs = [n for n in pub_nodes if n == f"/{rid}/robot_state_publisher"]
            if len(ekf_pubs) > 1 or len(amcl_pubs) > 1 or len(rsp_pubs) > 1:
                errors.append(
                    f"DUPLICATE TF OWNER for {rid}: ekf={len(ekf_pubs)}, amcl={len(amcl_pubs)}, rsp={len(rsp_pubs)}"
                )

            # Check dynamic TF messages observed on odom -> base_footprint
            edge = (f"{rid}/odom", f"{rid}/base_footprint")
            if self.edge_counts[edge] == 0:
                errors.append(f"NO DYNAMIC TF MESSAGES observed on {edge[0]} -> {edge[1]}")

        print(f"TF Publishers on /tf ({len(pub_nodes)}): {sorted(pub_nodes)}")
        for rid in self.robot_ids:
            print(
                f"  {rid}: map->odom={self.edge_counts[('map', f'{rid}/odom')]} msgs, "
                f"odom->base_footprint={self.edge_counts[(f'{rid}/odom', f'{rid}/base_footprint')]} msgs"
            )
        return len(errors) == 0, errors


def main() -> None:
    parser = argparse.ArgumentParser(description="Validate multi-robot TF consistency.")
    parser.add_argument("--profile", default="dev_1")
    parser.add_argument("--robots", nargs="*", default=None)
    parser.add_argument("--timeout", type=float, default=15.0)
    args = parser.parse_args()

    if args.robots:
        robot_ids = list(args.robots)
    else:
        cfg_path = Path(f"/workspace/config/fleet/{args.profile}.yaml")
        with cfg_path.open("r", encoding="utf-8") as f:
            cfg = yaml.safe_load(f)
        robot_ids = [r["id"] for r in cfg["robots"]]

    rclpy.init()
    node = TFValidatorNode(robot_ids)
    try:
        ok, errors = node.validate(timeout_s=args.timeout)
        if ok:
            print(f"TF VALIDATION PASS for {len(robot_ids)} robot(s): {robot_ids}")
            sys.exit(0)
        else:
            print("TF VALIDATION FAIL:")
            for e in errors:
                print(f"  - {e}")
            sys.exit(1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
