#!/usr/bin/env python3
"""Closed-loop obstacle-avoidance simulator for the Polaris stack.

A Scout Mini-like unicycle driven by ``cmd_vel`` (the real follower's output)
in a 2D world of circles and boxes. It publishes what the robot stack expects
from the real robot, so detector -> controller -> follower run unchanged:

* TF ``parent_frame -> child_frame`` (map -> base_link) at 50 Hz;
* ``scan``: a 1-degree LaserScan ray-cast in the world (optional noise);
* ``ref_path``: the world's reference path (latched), and the planner's
  ``is_path_closed`` service (open path);
* ``sim/clearance`` (Float64): the robot body's current gap to the world,
  negative on contact; ``sim/obstacles`` markers for RViz.

Worlds are presets (``world``) or custom ``circles`` / ``boxes`` / ``path``.
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
from nav_msgs.msg import Path
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float64
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

# name: (circles [x, y, r], boxes [x0, y0, x1, y1], path corners [x, y])
WORLDS = {
    # Pillar on the path: contour it and come back.
    'pillar': ([(3.0, 0.0, 0.15)], [], [(0.0, 0.0), (6.0, 0.0)]),
    # 1.2 m box across the path.
    'box': ([], [(3.0, -0.6, 3.4, 0.6)], [(0.0, 0.0), (6.5, 0.0)]),
    # Door 0.75 m wide in a wall (the path goes through it).
    'door': ([], [(3.0, 0.375, 3.1, 3.0), (3.0, -3.0, 3.1, -0.375)], [(0.0, 0.0), (6.0, 0.0)]),
    # Pillar in a 1.6 m corridor: too tight for lambda, must report BLOCKED.
    'corridor_blocked': (
        [(3.5, 0.0, 0.1)], [(0.5, 0.8, 7.0, 0.9), (0.5, -0.9, 7.0, -0.8)],
        [(0.0, 0.0), (6.5, 0.0)]),
    # A bit of everything: pillar, box, door.
    'course': (
        [(2.5, 0.0, 0.15)],
        [(5.0, -0.5, 5.4, 0.4), (8.0, 0.4, 8.1, 3.0), (8.0, -3.0, 8.1, -0.4)],
        [(0.0, 0.0), (10.0, 0.0)]),
}

HALF_LENGTH = 0.306   # Scout Mini 0.612 x 0.58 m
HALF_WIDTH = 0.29


def _segments(circles, boxes):
    segs = []
    for x0, y0, x1, y1 in boxes:
        segs += [(x0, y0, x1, y0), (x1, y0, x1, y1), (x1, y1, x0, y1), (x0, y1, x0, y0)]
    return np.array(segs, dtype=float).reshape(-1, 4), np.array(circles, dtype=float).reshape(-1, 3)


def ray_cast(ox, oy, angles, segs, circles, max_range):
    """Distance along each ray to the first hit (inf when none within max_range)."""
    dx, dy = np.cos(angles), np.sin(angles)
    best = np.full(angles.shape, np.inf)
    for cx, cy, r in circles:
        ocx, ocy = ox - cx, oy - cy
        b = dx * ocx + dy * ocy
        disc = b * b - (ocx * ocx + ocy * ocy - r * r)
        t = -b - np.sqrt(np.where(disc >= 0, disc, np.nan))
        hit = (disc >= 0) & (t > 0)
        best = np.where(hit & (t < best), t, best)
    for x0, y0, x1, y1 in segs:
        ex, ey = x1 - x0, y1 - y0
        den = dx * ey - dy * ex
        with np.errstate(divide='ignore', invalid='ignore'):
            aox, aoy = x0 - ox, y0 - oy
            t = (aox * ey - aoy * ex) / den
            u = (aox * dy - aoy * dx) / den
        hit = (np.abs(den) > 1e-12) & (t > 0) & (u >= 0) & (u <= 1)
        best = np.where(hit & (t < best), t, best)
    best[best > max_range] = np.inf
    return best


def body_clearance(x, y, yaw, segs, circles):
    """Smallest gap between the robot box and the world (negative = overlap)."""
    c, s = math.cos(yaw), math.sin(yaw)

    def box_dist(px, py):
        rx, ry = px - x, py - y
        lx, ly = abs(rx * c + ry * s) - HALF_LENGTH, abs(-rx * s + ry * c) - HALF_WIDTH
        return np.hypot(np.maximum(lx, 0), np.maximum(ly, 0)) + np.minimum(np.maximum(lx, ly), 0)

    best = math.inf
    for cx, cy, r in circles:
        a = np.linspace(0, 2 * math.pi, 72, endpoint=False)
        best = min(best, float(np.min(box_dist(cx + r * np.cos(a), cy + r * np.sin(a)))))
    for x0, y0, x1, y1 in segs:
        n = max(2, int(math.hypot(x1 - x0, y1 - y0) / 0.01))
        t = np.linspace(0, 1, n + 1)
        best = min(best, float(np.min(box_dist(x0 + t * (x1 - x0), y0 + t * (y1 - y0)))))
    return best


class AvoidanceSim(Node):
    def __init__(self):
        super().__init__('avoidance_sim')
        self.declare_parameter('world', 'pillar')
        self.declare_parameter('circles', [0.0])   # flat x, y, r,... (overrides the preset when set)
        self.declare_parameter('boxes', [0.0])     # flat x0, y0, x1, y1,...
        self.declare_parameter('path', [0.0])      # flat x, y,... corners
        self.declare_parameter('start', [0.0, 0.0, 0.0])
        self.declare_parameter('parent_frame', 'map')
        self.declare_parameter('child_frame', 'base_link')
        self.declare_parameter('scan_noise', 0.0)
        self.declare_parameter('scan_max_range', 8.0)
        self.declare_parameter('seed', 1)

        name = self.get_parameter('world').value
        if name not in WORLDS:
            raise ValueError(f"unknown world '{name}', choose from {sorted(WORLDS)}")
        circles, boxes, corners = WORLDS[name]

        def flat(param, width):
            values = list(self.get_parameter(param).value)
            if len(values) >= width and len(values) % width == 0:
                return [tuple(values[i:i + width]) for i in range(0, len(values), width)]
            return None

        circles = flat('circles', 3) or circles
        boxes = flat('boxes', 4) or boxes
        corners = flat('path', 2) or corners
        self.segs, self.circles = _segments(circles, boxes)
        self.boxes = boxes

        sx, sy, syaw = self.get_parameter('start').value
        self.x, self.y, self.yaw = float(sx), float(sy), float(syaw)
        self.v = self.w = 0.0
        self.parent = self.get_parameter('parent_frame').value
        self.child = self.get_parameter('child_frame').value
        self.noise = float(self.get_parameter('scan_noise').value)
        self.max_range = float(self.get_parameter('scan_max_range').value)
        self.rng = np.random.default_rng(int(self.get_parameter('seed').value))
        self.angles = np.radians(np.arange(-180.0, 180.0, 1.0))

        self.tf = TransformBroadcaster(self)
        self.scan_pub = self.create_publisher(LaserScan, 'scan', qos_profile_sensor_data)
        self.clear_pub = self.create_publisher(Float64, 'sim/clearance', 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.marker_pub = self.create_publisher(MarkerArray, 'sim/obstacles', latched)
        self.path_pub = self.create_publisher(
            Path, 'ref_path',
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd, 10)
        self.create_service(Trigger, 'is_path_closed', self._on_is_closed)

        self.last = self.get_clock().now()
        self.create_timer(0.02, self._step)
        self.create_timer(0.1, self._scan)
        self._publish_markers()
        self._publish_path(corners)
        self.get_logger().info(
            f"World '{name}': {len(circles)} circles, {len(boxes)} boxes, path {corners}")

    def _on_cmd(self, msg):
        self.v, self.w = msg.linear.x, msg.angular.z

    def _on_is_closed(self, _request, response):
        response.success = False
        response.message = 'open path (simulator)'
        return response

    def _step(self):
        now = self.get_clock().now()
        dt = min((now - self.last).nanoseconds / 1e9, 0.1)
        self.last = now
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        self.yaw = math.atan2(math.sin(self.yaw + self.w * dt), math.cos(self.yaw + self.w * dt))
        t = TransformStamped()
        t.header.stamp = now.to_msg()
        t.header.frame_id = self.parent
        t.child_frame_id = self.child
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.rotation.z = math.sin(self.yaw / 2.0)
        t.transform.rotation.w = math.cos(self.yaw / 2.0)
        self.tf.sendTransform(t)

    def _scan(self):
        # Ray-cast in the world, then express the ranges in the robot frame.
        ranges = ray_cast(self.x, self.y, self.angles + self.yaw, self.segs, self.circles,
                          self.max_range)
        if self.noise > 0.0:
            ranges = ranges + self.rng.normal(0.0, self.noise, ranges.shape)
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = self.child
        scan.angle_min = float(self.angles[0])
        scan.angle_max = float(self.angles[-1])
        scan.angle_increment = math.radians(1.0)
        scan.scan_time = 0.1
        scan.range_min = 0.1
        scan.range_max = self.max_range
        scan.ranges = [float(r) for r in ranges]
        self.scan_pub.publish(scan)
        self.clear_pub.publish(Float64(data=body_clearance(
            self.x, self.y, self.yaw, self.segs, self.circles)))

    def _publish_path(self, corners):
        path = Path()
        path.header.frame_id = self.parent
        path.header.stamp = self.get_clock().now().to_msg()
        for i in range(len(corners) - 1):
            (ax, ay), (bx, by) = corners[i], corners[i + 1]
            n = max(1, int(math.hypot(bx - ax, by - ay) / 0.2))
            for k in range(0 if i == 0 else 1, n + 1):
                pose = PoseStamped()
                pose.header.frame_id = self.parent
                pose.pose.position.x = ax + (bx - ax) * k / n
                pose.pose.position.y = ay + (by - ay) * k / n
                pose.pose.orientation.w = 1.0
                path.poses.append(pose)
        self.path_pub.publish(path)

    def _publish_markers(self):
        markers = MarkerArray()
        for i, (cx, cy, r) in enumerate(self.circles):
            m = Marker()
            m.header.frame_id = self.parent
            m.ns, m.id, m.type = 'sim_circles', i, Marker.CYLINDER
            m.pose.position.x, m.pose.position.y, m.pose.position.z = cx, cy, 0.25
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 2 * r
            m.scale.z = 0.5
            m.color.r, m.color.g, m.color.b, m.color.a = 0.2, 0.4, 1.0, 0.8
            markers.markers.append(m)
        for i, (x0, y0, x1, y1) in enumerate(self.boxes):
            m = Marker()
            m.header.frame_id = self.parent
            m.ns, m.id, m.type = 'sim_boxes', i, Marker.CUBE
            m.pose.position.x, m.pose.position.y, m.pose.position.z = (x0 + x1) / 2, (y0 + y1) / 2, 0.25
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = abs(x1 - x0), abs(y1 - y0), 0.5
            m.color.r, m.color.g, m.color.b, m.color.a = 0.6, 0.6, 0.6, 0.8
            markers.markers.append(m)
        self.marker_pub.publish(markers)


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = AvoidanceSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
