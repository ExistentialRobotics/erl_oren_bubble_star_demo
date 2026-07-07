#!/usr/bin/env python3
"""Post-lap planning + trajectory flight.

On /quad/laps_done: query OREN's SDF once (via /query_sdf), then plan + optimize a
series of trajectories between random waypoints on a circle (`sample_radius`,
consecutive points >= `min_angle_deg` apart), and fly them in sequence. Each
segment is a Bubble* corridor optimized into a quad trajectory by erl_gcopter.
cmd_vel is in the heading frame (see circle_flight).
"""

import math
import os
import random
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from scipy.interpolate import RegularGridInterpolator
from std_msgs.msg import Bool, ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

import erl_bubble_star_py as bs
import erl_gcopter as eg
from oren_msgs.srv import QuerySdf, SaveMesh


def yaw_from_quat(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clip(v, lo, hi):
    return max(lo, min(hi, v))


class TrajectoryPlanner(Node):
    def __init__(self):
        super().__init__("trajectory_planner")
        p = self.declare_parameter
        p("planning_resolution", 0.2)
        p("plan_low", [-2.0, -7.5, -0.2])   # metric SDF-grid / planner lower bound
        p("plan_up", [13.0, 7.5, 4.0])      # upper bound (must contain the waypoints)
        p("max_radius", 2.0)                # largest Bubble* bubble (m)
        p("center_x", 5.75)                 # geometric center of the 4 obstacles
        p("center_y", -0.25)
        p("sample_radius", 3.5)             # waypoints sit on this circle about the center
        p("num_trajectories", 6)            # circle waypoints to visit in sequence
        p("min_angle_deg", 90.0)            # min angular gap between consecutive waypoints
        p("waypoint_clearance", 0.5)        # required free clearance at each waypoint (m)
        p("cruise_speed", 1.0)              # trajectory speed (gcopter max_velocity)
        p("max_velocity", 2.0)              # command clip (headroom above cruise to catch up)
        p("max_acceleration", 2.0)          # trajectory accel bound (< the controller's 3 m/s2 cap)
        p("vehicle_mass", 1.54)             # actual quad mass: base 1.5 + 4 rotors + camera
        p("max_thrust", 21.9)               # 4 * motorConstant(8.55e-6) * maxRotVel(800)^2
        p("min_thrust", 2.0)                # collective-thrust floor (quad-solver fallback)
        p("k_pos", 2.0)                     # position feedback gain (tracking + hover)
        p("k_yaw", 1.5)
        p("track_tol", 0.5)                 # waypoint-reached tolerance (m)
        p("flight_altitude", 1.0)           # descend to this z before flying; waypoints are at this z
        p("robot_radius", 0.4)              # subtracted from SDF clearance (safety half-width)
        p("pause_during_query", True)       # pause gz (freeze training) for the SDF snapshot
        p("gz_world", "quad_world")

        g = self.get_parameter
        self.res = float(g("planning_resolution").value)
        self.low = np.array(g("plan_low").value, dtype=float)
        self.up = np.array(g("plan_up").value, dtype=float)
        self.max_radius = float(g("max_radius").value)
        self.center = np.array([g("center_x").value, g("center_y").value], dtype=float)
        self.sample_radius = float(g("sample_radius").value)
        self.num_traj = int(g("num_trajectories").value)
        self.min_angle = math.radians(float(g("min_angle_deg").value))
        self.waypoint_clearance = float(g("waypoint_clearance").value)
        self.cruise = float(g("cruise_speed").value)
        self.v_max = float(g("max_velocity").value)
        self.a_max = float(g("max_acceleration").value)
        self.mass = float(g("vehicle_mass").value)
        self.max_thrust = float(g("max_thrust").value)
        self.min_thrust = float(g("min_thrust").value)
        self.k_pos = float(g("k_pos").value)
        self.k_yaw = float(g("k_yaw").value)
        self.track_tol = float(g("track_tol").value)
        self.flight_altitude = float(g("flight_altitude").value)
        self.robot_radius = float(g("robot_radius").value)
        self.pause_during_query = bool(g("pause_during_query").value)
        self.gz_world = g("gz_world").value

        self.out_dir = os.path.join(
            os.environ.get("ERL_QUAD_GAZEBO_PATH", os.getcwd()), "output")
        os.makedirs(self.out_dir, exist_ok=True)

        # WAIT -> HOVER (query + plan all segments) -> DESCEND -> TRACK -> DONE
        self.state = "WAIT"
        self.pose = None
        self.yaw = 0.0
        self.start = None
        self.hold_pos = None
        self.interp = None
        self.segs = []           # list of (traj, goal, pr) to fly in order
        self.seg_idx = 0
        self.traj = None
        self.traj_goal = None
        self.traj_start = None
        self.descend_target = None
        self.descend_t0 = None
        self.fixed_yaw = 0.0     # held constant through descent + flight
        self.done_flag = False

        self.cmd_pub = self.create_publisher(Twist, "/quad/cmd_vel", 10)
        self.en_pub = self.create_publisher(Bool, "/quad/enable", 1)
        self.create_subscription(Odometry, "/quad/odometry", self.on_odom, 10)
        latched = QoSProfile(depth=1, durability=QoSDurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(PoseStamped, "/quad/laps_done", self.on_laps_done, latched)
        self.sdf_cli = self.create_client(QuerySdf, "/query_sdf")
        self.mesh_cli = self.create_client(SaveMesh, "/save_mesh")
        self.viz_pub = self.create_publisher(MarkerArray, "/planner/bubbles", latched)
        self.create_timer(0.01, self.control_tick)  # 100 Hz
        self.get_logger().info("trajectory_planner: waiting for /quad/laps_done ...")

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.pose = np.array([p.x, p.y, p.z])
        self.yaw = yaw_from_quat(msg.pose.pose.orientation)

    def on_laps_done(self, msg):
        if self.state != "WAIT":
            return
        self.start = np.array(
            [msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
        self.hold_pos = self.start.copy()
        self.state = "HOVER"
        self.get_logger().info("laps done; hovering while planning the tour in background.")
        threading.Thread(target=self._prepare, daemon=True).start()

    # ----------------------- planning (background thread) ------------------
    def _sdf_query(self, pt):
        # Interpolated OREN clearance minus the robot half-width (obstacle inflation).
        return float(self.interp(np.asarray(pt, dtype=float).reshape(1, 3))[0]) - self.robot_radius

    def _prepare(self):
        try:
            # One batched SDF grid query (gz paused so training idles).
            xs = np.arange(self.low[0], self.up[0], self.res)
            ys = np.arange(self.low[1], self.up[1], self.res)
            zs = np.arange(self.low[2], self.up[2], self.res)
            X, Y, Z = np.meshgrid(xs, ys, zs, indexing="ij")
            pts = np.stack([X.ravel(), Y.ravel(), Z.ravel()], axis=1)
            if not self.sdf_cli.wait_for_service(timeout_sec=30.0):
                raise RuntimeError("/query_sdf service unavailable")
            req = QuerySdf.Request()
            req.points = [Point(x=float(a), y=float(b), z=float(c)) for a, b, c in pts]
            req.prior = False
            req.return_grad = False
            if self.pause_during_query:
                self._gz_pause(True)
            t0 = time.perf_counter()
            resp = self.sdf_cli.call(req)
            t_sdf = time.perf_counter() - t0
            if self.pause_during_query:
                self._gz_pause(False)
            sdf = np.array(resp.sdf, dtype=np.float32).reshape(X.shape)
            np.savez(os.path.join(self.out_dir, "sdf_grid.npz"),
                     sdf=sdf, origin=self.low, resolution=self.res)
            self.interp = RegularGridInterpolator(
                (xs, ys, zs), sdf, bounds_error=False, fill_value=float(self.max_radius + 5.0))
            bs.precompute_cache(dim=3, resolution=self.res, max_radius=self.max_radius)

            # Random tour on the sample circle: consecutive points >= min_angle apart,
            # each the clearest of a few candidates so start/goal sit in free space.
            def circle_pt(a):
                return np.array([self.center[0] + self.sample_radius * math.cos(a),
                                 self.center[1] + self.sample_radius * math.sin(a),
                                 self.flight_altitude])

            theta = random.uniform(0.0, 2.0 * math.pi)
            waypoints = []
            for _ in range(self.num_traj):
                best = None
                for _k in range(24):
                    a = theta + random.uniform(self.min_angle, 2.0 * math.pi - self.min_angle)
                    clr = self._sdf_query(circle_pt(a))
                    if best is None or clr > best[0]:
                        best = (clr, a)
                    if clr >= self.waypoint_clearance:   # good enough; accept it
                        break
                theta = best[1]
                waypoints.append(circle_pt(theta))

            # Plan each segment up front, chaining from the descended pose. An
            # unreachable waypoint is skipped rather than ending the whole tour.
            descended = np.array([self.start[0], self.start[1], self.flight_altitude])
            report = [f"SDF grid query  : {t_sdf:7.3f} s   (grid {sdf.shape}, res {self.res} m)"]
            tp_tot = to_tot = 0.0
            cur = descended
            for j, wp in enumerate(waypoints):
                out = self._plan_segment(len(self.segs), cur, wp)
                if out is None:
                    self.get_logger().warn(f"waypoint {j} unreachable; skipping.")
                    continue
                traj, pr, t_plan, t_opt, line = out
                self.segs.append((traj, wp, pr, t_plan, t_opt))
                report.append(line)
                tp_tot += t_plan
                to_tot += t_opt
                cur = wp
            report.append(f"TOTAL over {len(self.segs)} trajectories: plan {tp_tot:.3f} s, "
                          f"opt {to_tot:.3f} s, total {tp_tot + to_tot:.3f} s")
            text = "\n".join(report)
            self.get_logger().info(
                "\n===== PLANNING REPORT =====\n" + text + "\n===========================")
            with open(os.path.join(self.out_dir, "planning_report.txt"), "w") as f:
                f.write(text + "\n")
            if not self.segs:
                raise RuntimeError("no trajectories planned")
            self._save_mesh()

            self.descend_target = descended
            self.descend_t0 = self.get_clock().now()
            self.fixed_yaw = self.yaw   # freeze heading for the whole flight
            self.state = "DESCEND"
            self.get_logger().info(
                f"planned {len(self.segs)} trajectories on the {self.sample_radius:.1f} m "
                f"circle; descending to z={self.flight_altitude:.1f} m, then flying.")
        except Exception as e:  # noqa: BLE001
            import traceback
            traceback.print_exc()
            self.get_logger().error(f"planning failed: {e}")
            if self.pause_during_query:
                self._gz_pause(False)
            self.state = "DONE"
            self.done_flag = True

    def _plan_segment(self, idx, start, goal):
        """Bubble* + gcopter for one segment. Returns (traj, pr, t_plan, t_opt, report_line)."""
        cfg = bs.BubbleStarConfig(
            resolution=self.res, max_nodes=1_000_000,
            low_bound=self.low.astype(np.float32), up_bound=self.up.astype(np.float32),
            coarse_factor=1, max_radius=self.max_radius)
        planner = bs.BubbleStar3D(cfg, self._sdf_query)
        tp = time.perf_counter()
        pr = planner.plan(start.astype(np.float32), goal.astype(np.float32))
        t_plan = time.perf_counter() - tp
        if not pr.path or len(pr.bubbles) < 1:
            return None
        gbubbles = [eg.Bubble(np.asarray(b.center, dtype=float), float(b.radius))
                    for b in pr.bubbles]
        to = time.perf_counter()
        # General solver bounds linear acceleration to match the velocity-controlled
        # plant; the quadrotor solver bounds only thrust, demanding untrackable accel.
        solver = eg.Solver.general(
            3, max_velocity=self.cruise, max_acceleration=self.a_max)
        traj = solver.solve(start.astype(float), goal.astype(float), gbubbles)
        used = "general"
        if traj is None:
            solver = eg.Solver.quadrotor(
                vehicle_mass=self.mass, gravity=9.81, max_velocity=self.cruise,
                max_thrust=self.max_thrust, min_thrust=self.min_thrust)
            traj = solver.solve(start.astype(float), goal.astype(float), gbubbles)
            used = "quad"
        t_opt = time.perf_counter() - to
        if traj is None:
            return None
        line = (f"traj {idx}: plan {t_plan:6.3f} s  opt {t_opt:6.3f} s  "
                f"({used}, {len(pr.bubbles)} bubbles, {traj.getTotalDuration():.1f} s)  "
                f"-> ({goal[0]:.1f}, {goal[1]:.1f}, {goal[2]:.1f})")
        return traj, pr, t_plan, t_opt, line

    def _save_mesh(self):
        if not self.mesh_cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().warn("/save_mesh unavailable; skipping mesh save.")
            return
        req = SaveMesh.Request()
        req.path = os.path.join(self.out_dir, "oren_mesh.ply")
        req.prior = False
        req.use_bound = True
        req.bound_min = [-2.0, -7.0, -0.5]
        req.bound_max = [12.0, 7.0, 3.0]
        req.resolution = 0.1
        req.iso_value = 0.0
        self.mesh_cli.call(req)

    def _gz_pause(self, pause):
        """Pause/unpause the Gazebo world (stops depth). Best-effort."""
        import subprocess
        val = "true" if pause else "false"
        try:
            subprocess.run(
                ["ign", "service", "-s", f"/world/{self.gz_world}/control",
                 "--reqtype", "ignition.msgs.WorldControl",
                 "--reptype", "ignition.msgs.Boolean",
                 "--timeout", "3000", "--req", f"pause: {val}"],
                check=False, capture_output=True, timeout=5.0)
            self.get_logger().info(f"gz {'paused' if pause else 'resumed'}.")
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f"gz pause({val}) failed (continuing): {e}")

    def _publish_markers(self, pr, traj):
        """Latched MarkerArray: current segment's bubbles (spheres) + trajectory (line)."""
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL   # drop the previous segment's markers first
        arr.markers.append(clear)
        now = self.get_clock().now().to_msg()
        for i, b in enumerate(pr.bubbles):
            c = np.asarray(b.center, dtype=float)
            m = Marker()
            m.header.frame_id = "quad_world"
            m.header.stamp = now
            m.ns = "bubbles"
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = map(float, c)
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 2.0 * float(b.radius)
            m.color = ColorRGBA(r=0.1, g=0.6, b=1.0, a=0.22)
            arr.markers.append(m)
        line = Marker()
        line.header.frame_id = "quad_world"
        line.header.stamp = now
        line.ns = "trajectory"
        line.id = 0
        line.type = Marker.LINE_STRIP
        line.action = Marker.ADD
        line.pose.orientation.w = 1.0
        line.scale.x = 0.05
        line.color = ColorRGBA(r=1.0, g=0.85, b=0.1, a=1.0)
        dur = traj.getTotalDuration()
        for k in range(101):
            q = np.asarray(traj.getPos(dur * k / 100.0), dtype=float).reshape(-1)
            line.points.append(Point(x=float(q[0]), y=float(q[1]), z=float(q[2])))
        arr.markers.append(line)
        self.viz_pub.publish(arr)

    # ----------------------- flight control (100 Hz) -----------------------
    def _start_segment(self, idx):
        self.seg_idx = idx
        self.traj, self.traj_goal, pr, t_plan, t_opt = self.segs[idx]
        self._publish_markers(pr, self.traj)
        self.traj_start = self.get_clock().now()
        self.get_logger().info(
            f"flying trajectory {idx + 1}/{len(self.segs)}  "
            f"(plan {t_plan:.3f} s, opt {t_opt:.3f} s, total {t_plan + t_opt:.3f} s).")

    def control_tick(self):
        if self.state in ("WAIT", "DONE") or self.pose is None:
            return
        b = Bool(); b.data = True; self.en_pub.publish(b)   # keep armed

        if self.state == "HOVER":
            v_world = self.k_pos * (self.hold_pos - self.pose)
            yaw_des = self.yaw
        elif self.state == "DESCEND":
            v_world = self.k_pos * (self.descend_target - self.pose)
            yaw_des = self.fixed_yaw
            elapsed = (self.get_clock().now() - self.descend_t0).nanoseconds * 1e-9
            if np.linalg.norm(self.descend_target - self.pose) < 0.2 or elapsed > 15.0:
                self._start_segment(0)
                self.state = "TRACK"
        else:  # TRACK
            t = (self.get_clock().now() - self.traj_start).nanoseconds * 1e-9
            dur = self.traj.getTotalDuration()
            if t >= dur and (np.linalg.norm(self.traj_goal - self.pose) < self.track_tol
                             or t >= dur + 5.0):
                if self.seg_idx + 1 < len(self.segs):
                    self._start_segment(self.seg_idx + 1)
                    return
                self.get_logger().info(f"all {len(self.segs)} trajectories flown; shutting down.")
                self.state = "DONE"
                self.done_flag = True
                return
            if t >= dur:
                v_world = self.k_pos * (self.traj_goal - self.pose)
            else:
                p_ref = np.asarray(self.traj.getPos(t), dtype=float).reshape(-1)
                v_ref = np.asarray(self.traj.getVel(t), dtype=float).reshape(-1)
                v_world = v_ref + self.k_pos * (p_ref - self.pose)
            yaw_des = self.fixed_yaw

        # Clip by magnitude (preserve command direction) rather than per-axis.
        speed = float(np.linalg.norm(v_world))
        if speed > self.v_max:
            v_world = v_world * (self.v_max / speed)
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        cmd = Twist()
        cmd.linear.z = float(v_world[2])
        cmd.linear.x = float(c * v_world[0] + s * v_world[1])
        cmd.linear.y = float(-s * v_world[0] + c * v_world[1])
        cmd.angular.z = clip(self.k_yaw * wrap(yaw_des - self.yaw), -1.5, 1.5)
        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = TrajectoryPlanner()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        while rclpy.ok() and not node.done_flag:
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
