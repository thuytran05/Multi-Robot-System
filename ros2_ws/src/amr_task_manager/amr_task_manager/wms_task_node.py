"""
WMS Automated Task Generator ROS 2 Node (`amr_task_manager`).

Generates seeded automated parcel sorting orders at a configurable arrival rate
and publishes them to `/wms/orders` for consumption by the Open-RMF Fleet Adapter.
"""

from __future__ import annotations

import json
from pathlib import Path
import random

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import yaml


class WmsTaskNode(Node):
    def __init__(self) -> None:
        super().__init__("wms_task_node")
        self.declare_parameter("stations_config", "/workspace/config/warehouse/stations.yaml")
        self.declare_parameter("seed", 42)
        self.declare_parameter("auto_enabled", False)
        self.declare_parameter("interval_sec", 12.0)

        stations_path = Path(str(self.get_parameter("stations_config").value))
        with stations_path.open("r", encoding="utf-8") as f:
            data = yaml.safe_load(f)

        self.inbound = [k for k, v in data["stations"].items() if v["type"] == "inbound"]
        self.sorting = [k for k, v in data["stations"].items() if v["type"] == "sorting"]
        self.seed = int(self.get_parameter("seed").value)
        self.rng = random.Random(self.seed)
        self.auto_enabled = bool(self.get_parameter("auto_enabled").value)
        self.interval_sec = float(self.get_parameter("interval_sec").value)
        self.seq = 0

        self.order_pub = self.create_publisher(String, "/wms/orders", 10)
        self.create_subscription(String, "/wms/config", self._on_config, 10)

        self.timer = self.create_timer(self.interval_sec, self._tick)
        self.get_logger().info(
            f"WMS Task Generator ready (seed={self.seed}, auto={self.auto_enabled}, interval={self.interval_sec}s)."
        )

    def _on_config(self, msg: String) -> None:
        try:
            cfg = json.loads(msg.data)
        except Exception:
            return
        if "auto_enabled" in cfg:
            self.auto_enabled = bool(cfg["auto_enabled"])
        if "seed" in cfg:
            self.seed = int(cfg["seed"])
            self.rng = random.Random(self.seed)
        if "interval_sec" in cfg:
            new_interval = max(2.0, float(cfg["interval_sec"]))
            if abs(new_interval - self.interval_sec) > 0.1:
                self.interval_sec = new_interval
                self.timer.cancel()
                self.timer = self.create_timer(self.interval_sec, self._tick)
        self.get_logger().info(
            f"WMS config updated: auto={self.auto_enabled}, interval={self.interval_sec}s, seed={self.seed}"
        )

    def _tick(self) -> None:
        if not self.auto_enabled:
            return
        self.seq += 1
        pickup = self.rng.choice(self.inbound)
        dropoff = self.rng.choice(self.sorting)
        priority = self.rng.choices([1, 2, 3, 4], weights=[0.15, 0.55, 0.22, 0.08], k=1)[0]
        order = {
            "parcel_id": f"WMS-{self.seed}-{self.seq:04d}",
            "pickup_station": pickup,
            "dropoff_station": dropoff,
            "priority": priority,
            "source": "auto",
        }
        msg = String()
        msg.data = json.dumps(order)
        self.order_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = WmsTaskNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
