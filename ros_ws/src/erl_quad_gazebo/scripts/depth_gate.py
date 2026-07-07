#!/usr/bin/env python3
"""Forward depth to OREN until /quad/laps_done, then stop.

Cutting the stream after the laps keeps OREN idle during the low-altitude flight
(new close-range views drove its octree out of range -> CUDA assert). It stays alive
to serve /query_sdf; it just stops training.
"""

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import Image


class DepthGate(Node):
    def __init__(self):
        super().__init__("depth_gate")
        self.declare_parameter("input_topic", "/quad/depth_image")
        self.declare_parameter("output_topic", "/quad/depth_gated")
        in_topic = self.get_parameter("input_topic").value
        out_topic = self.get_parameter("output_topic").value

        self.open = True
        self.pub = self.create_publisher(Image, out_topic, qos_profile_sensor_data)
        self.create_subscription(Image, in_topic, self.on_depth, qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseStamped, "/quad/laps_done", self.on_laps_done, latched)
        self.get_logger().info(f"depth_gate: forwarding {in_topic} -> {out_topic}")

    def on_depth(self, msg):
        if self.open:
            self.pub.publish(msg)

    def on_laps_done(self, msg):
        if self.open:
            self.open = False
            self.get_logger().info("laps done; closing depth gate (OREN goes idle).")


def main():
    rclpy.init()
    node = DepthGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
