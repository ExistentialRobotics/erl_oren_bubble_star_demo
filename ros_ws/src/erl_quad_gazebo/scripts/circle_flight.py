#!/usr/bin/env python3
"""Fly circular passes (parallel `radii`/`altitudes` lists) around the obstacle
cluster, yawing to keep the camera pointed inward. After the last pass it lands, or
with `hold_after_passes` publishes the end pose on /quad/laps_done and yields cmd_vel.

MulticopterVelocityControl reads cmd_vel linear velocity in the heading frame, so we
rotate the desired world velocity into it before publishing.
"""

import math

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from std_msgs.msg import Bool


def yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clip(v, lo, hi):
    return max(lo, min(hi, v))


class CircleFlight(Node):
    def __init__(self):
        super().__init__("circle_flight")
        self.declare_parameter("center_x", 5.5)
        self.declare_parameter("center_y", 0.0)
        # One (radius, altitude) per pass, flown in order as full laps.
        self.declare_parameter("radii", [5.5, 6.0, 7.0])
        self.declare_parameter("altitudes", [1.5, 2.5, 3.0])
        self.declare_parameter("speed", 0.75)        # tangential, m/s
        self.declare_parameter("direction", 1)       # +1 CCW, -1 CW
        self.declare_parameter("face_center", True)  # camera points inward
        self.declare_parameter("duration", 0.0)      # >0: overall hard cap (backstop)
        # True: publish end pose on /quad/laps_done + go silent instead of landing.
        self.declare_parameter("hold_after_passes", False)
        # >0: fly only the first N of the configured passes (e.g. 1 for a short run).
        self.declare_parameter("num_passes", 0)
        # Gains / limits.
        self.declare_parameter("k_radial", 0.8)
        self.declare_parameter("k_z", 1.0)
        self.declare_parameter("k_yaw", 1.5)
        self.declare_parameter("max_linear", 1.5)
        self.declare_parameter("max_yaw_rate", 1.5)

        g = self.get_parameter
        self.cx = g("center_x").value
        self.cy = g("center_y").value
        radii = list(g("radii").value)
        alts = list(g("altitudes").value)
        n = min(len(radii), len(alts))
        if n == 0:
            radii, alts, n = [6.0], [2.5], 1
        elif len(radii) != len(alts):
            self.get_logger().warn(
                f"radii ({len(radii)}) and altitudes ({len(alts)}) differ; "
                f"using the first {n} of each")
        self.radii = radii[:n]
        self.alts = alts[:n]
        num_passes = int(g("num_passes").value)
        if num_passes > 0:
            self.radii = self.radii[:num_passes]
            self.alts = self.alts[:num_passes]
        self.speed = g("speed").value
        self.dir = 1.0 if g("direction").value >= 0 else -1.0
        self.face_center = g("face_center").value
        self.duration = g("duration").value
        self.hold_after_passes = g("hold_after_passes").value
        self.k_r = g("k_radial").value
        self.k_z = g("k_z").value
        self.k_yaw = g("k_yaw").value
        self.v_max = g("max_linear").value
        self.w_max = g("max_yaw_rate").value

        self.pass_idx = 0
        self.R = self.radii[0]
        self.alt = self.alts[0]

        self.cmd = self.create_publisher(Twist, "/quad/cmd_vel", 10)
        self.en = self.create_publisher(Bool, "/quad/enable", 1)
        # Latched so a late-subscribing planner still gets the end-of-laps pose.
        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.laps_done_pub = self.create_publisher(PoseStamped, "/quad/laps_done", latched)
        self.create_subscription(Odometry, "/quad/odometry", self.on_odom, 10)
        self.have = False
        self.q = None
        self.orbiting = False
        self.orbit_t0 = None
        self.landing = False
        self.lap_angle = 0.0     # accumulated |Δθ| in the current pass
        self.prev_theta = None
        self.timer = self.create_timer(0.02, self.tick)  # 50 Hz
        self.get_logger().info(
            f"circle_flight: center=({self.cx},{self.cy}) speed={self.speed} "
            f"dir={'CCW' if self.dir > 0 else 'CW'} "
            f"passes={list(zip(self.radii, self.alts))}")

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.x, self.y, self.z = p.x, p.y, p.z
        self.q = msg.pose.pose.orientation
        self.yaw = yaw_from_quat(msg.pose.pose.orientation)
        self.have = True

    def _finish_and_handoff(self):
        """Passes done: publish the end-of-laps pose (latched) and cancel the
        control timer so the trajectory planner can take over /quad/cmd_vel."""
        msg = PoseStamped()
        msg.header.frame_id = "quad_world"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = self.x
        msg.pose.position.y = self.y
        msg.pose.position.z = self.z
        msg.pose.orientation = self.q
        self.laps_done_pub.publish(msg)
        self.timer.cancel()
        self.get_logger().info(
            f"circle_flight: all passes complete; published /quad/laps_done at "
            f"({self.x:.2f}, {self.y:.2f}, {self.z:.2f}) and yielding cmd_vel.")

    def tick(self):
        # Keep the flight controller armed.
        b = Bool(); b.data = True; self.en.publish(b)
        if not self.have:
            return

        cmd = Twist()
        cmd.linear.z = clip(self.k_z * (self.alt - self.z), -self.v_max, self.v_max)

        # Climb in place until near the first pass's altitude, then start orbiting.
        if not self.orbiting and self.z < self.alts[0] - 0.4:
            self.cmd.publish(cmd)
            return
        if not self.orbiting:
            self.orbiting = True
            self.orbit_t0 = self.get_clock().now()

        # Hard-cap backstop in case a lap never completes.
        if self.duration > 0.0 and not self.landing:
            elapsed = (self.get_clock().now() - self.orbit_t0).nanoseconds * 1e-9
            if elapsed >= self.duration:
                self.landing = True
                self.get_logger().info(
                    f"circle_flight: {self.duration:.0f}s cap reached, landing.")
        if self.landing:
            land = Twist(); land.linear.z = -0.6
            self.cmd.publish(land)
            if self.z < 0.25:
                self.get_logger().info("circle_flight: landed, shutting down.")
                rclpy.shutdown()
            return

        dx, dy = self.x - self.cx, self.y - self.cy
        r = math.hypot(dx, dy)
        theta = math.atan2(dy, dx)

        # Advance to the next pass (or finish) after a full 360 deg.
        if self.prev_theta is not None:
            self.lap_angle += abs(wrap(theta - self.prev_theta))
        self.prev_theta = theta
        if self.lap_angle >= 2.0 * math.pi:
            self.lap_angle = 0.0
            self.pass_idx += 1
            if self.pass_idx >= len(self.radii):
                if self.hold_after_passes:
                    self._finish_and_handoff()
                    return
                self.get_logger().info("circle_flight: all passes complete, landing.")
                self.landing = True
                self.cmd.publish(cmd)   # hold altitude this tick; land next tick
                return
            self.R = self.radii[self.pass_idx]
            self.alt = self.alts[self.pass_idx]
            self.get_logger().info(
                f"circle_flight: pass {self.pass_idx + 1}/{len(self.radii)} "
                f"R={self.R} alt={self.alt}")

        # Desired world-frame horizontal velocity: tangential + radial pull to R.
        vt = self.speed * self.dir
        vwx = vt * (-math.sin(theta)) + self.k_r * (self.R - r) * math.cos(theta)
        vwy = vt * (math.cos(theta)) + self.k_r * (self.R - r) * math.sin(theta)

        # Desired yaw: face the center (camera inward), else face travel dir.
        if self.face_center:
            yaw_des = math.atan2(self.cy - self.y, self.cx - self.x)
        else:
            yaw_des = math.atan2(vwy, vwx)

        # Rotate world velocity into the heading frame (the cmd_vel frame).
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        cmd.linear.x = clip(c * vwx + s * vwy, -self.v_max, self.v_max)
        cmd.linear.y = clip(-s * vwx + c * vwy, -self.v_max, self.v_max)
        cmd.angular.z = clip(self.k_yaw * wrap(yaw_des - self.yaw), -self.w_max, self.w_max)
        self.cmd.publish(cmd)


def main():
    rclpy.init()
    node = CircleFlight()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
