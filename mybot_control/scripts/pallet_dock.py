#!/usr/bin/env python3
"""Rotate to find the pallet AprilTag, then reverse (forks first) onto it.

Run after Nav2 reaches the staging pose and has no active goal.
Assumes forks point to base_footprint -x and TF odom->base_footprint exists.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class PalletDock(Node):
    def __init__(self):
        super().__init__("pallet_dock")
        self.tag_frame = self.declare_parameter("tag_frame", "pallet_tag").value
        # base_footprint-to-tag distance when fully inserted: tune this
        self.stop = self.declare_parameter("stop_distance", 0.50).value
        topic = self.declare_parameter("cmd_topic", "/cmd_vel_safe").value
        self.pub = self.create_publisher(Twist, topic, 10)
        self.buf = Buffer()
        TransformListener(self.buf, self)
        self.state = "SEARCH"
        self.tag = None          # (px, py, nx, ny) in odom
        self.last_stamp = None
        self.seen = 0
        self.turned = 0.0
        self.last_yaw = None
        self.retries = 0
        self.create_timer(0.1, self.step)

    def lookup(self, child):
        return self.buf.lookup_transform("odom", child, Time())

    def update_tag(self, rx, ry):
        try:
            t = self.lookup(self.tag_frame)
        except TransformException:
            return
        stamp = Time.from_msg(t.header.stamp)
        age = (self.get_clock().now() - stamp).nanoseconds * 1e-9
        if age > 0.5 or stamp == self.last_stamp:
            return
        self.last_stamp = stamp
        p, q = t.transform.translation, t.transform.rotation
        # tag z axis (the face normal), flattened to the floor plane
        nx = 2 * (q.x * q.z + q.w * q.y)
        ny = 2 * (q.y * q.z - q.w * q.x)
        d = math.hypot(nx, ny)
        if d < 0.5:
            return
        nx, ny = nx / d, ny / d
        if nx * (rx - p.x) + ny * (ry - p.y) < 0:  # point it toward the robot
            nx, ny = -nx, -ny
        new = (p.x, p.y, nx, ny)
        if self.tag:  # smooth the noisy pose
            new = tuple(0.7 * o + 0.3 * n for o, n in zip(self.tag, new))
            d = math.hypot(new[2], new[3])
            new = (new[0], new[1], new[2] / d, new[3] / d)
        self.tag = new
        self.seen += 1

    def send(self, v=0.0, w=0.0):
        msg = Twist()
        msg.linear.x, msg.angular.z = float(v), float(w)
        self.pub.publish(msg)

    def finish(self, text):
        self.send()
        self.state = "DONE"
        self.get_logger().info(text)

    def step(self):
        if self.state == "DONE":
            return
        try:
            t = self.lookup("base_footprint")
        except TransformException:
            return
        rx, ry = t.transform.translation.x, t.transform.translation.y
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        self.update_tag(rx, ry)

        if self.state == "SEARCH":
            if self.last_yaw is not None:
                self.turned += abs(wrap(yaw - self.last_yaw))
            self.last_yaw = yaw
            if self.tag:
                self.send()  # hold still and collect a few frames
                if self.seen >= 8:
                    self.state = "APPROACH"
            elif self.turned > 2 * math.pi + 0.3:
                self.finish("No tag found after a full turn")
            else:
                self.send(w=0.25)
            return

        px, py, nx, ny = self.tag
        s = (rx - px) * nx + (ry - py) * ny        # distance out from the tag
        lat = nx * (ry - py) - ny * (rx - px)      # offset from centre line
        yaw_err = wrap(math.atan2(ny, nx) - yaw)

        if self.state == "APPROACH":
            bad = abs(lat) > 0.03 or abs(yaw_err) > 0.07
            if s < self.stop + 0.25 and bad:
                self.retries += 1
                if self.retries > 3:
                    self.finish("Could not line up after 3 retries")
                else:
                    self.state = "RETRY"
                return
            if s <= self.stop:
                self.finish(f"Docked: lateral {lat:.3f} m, "
                            f"yaw {math.degrees(yaw_err):.1f} deg")
                return
            # reverse, steering the forks at a point on the tag's centre line
            tx, ty = px + nx * (s - 0.35), py + ny * (s - 0.35)
            err = wrap(math.atan2(ty - ry, tx - rx) - yaw - math.pi)
            v = -0.06
        else:  # RETRY: drive out forward along the line, then try again
            if s > self.stop + 0.7:
                self.state = "APPROACH"
                return
            tx, ty = px + nx * (s + 0.35), py + ny * (s + 0.35)
            err = wrap(math.atan2(ty - ry, tx - rx) - yaw)
            v = 0.08

        if abs(err) > 0.5:  # badly off: turn on the spot first
            v = 0.0
        self.send(v, max(-0.3, min(0.3, 1.2 * err)))


def main():
    rclpy.init()
    node = PalletDock()
    try:
        while rclpy.ok() and node.state != "DONE":
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.send()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
