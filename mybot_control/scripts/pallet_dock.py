#!/usr/bin/env python3
"""Rotate to find the pallet AprilTag, then reverse (forks first) onto it.

Run after Nav2 reaches the staging pose and has no active goal.
Assumes forks point to base_footprint -x and TF odom->base_footprint exists.
"""
import math
import os
import signal
import subprocess
import sys

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Range
from tf2_ros import Buffer, TransformException, TransformListener


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def start_detector(frame):
    """Run apriltag_ros for tag36h11 ID 0 (black square 0.12 m)."""
    params = ["use_sim_time:=true", "family:=36h11", "size:=0.12",
              "max_hamming:=0", "tag.ids:=[0]", f"tag.frames:=[{frame}]",
              "tag.sizes:=[0.12]"]
    cmd = ["ros2", "run", "apriltag_ros", "apriltag_node", "--ros-args",
           "-r", "image_rect:=/camera/image_raw",
           "-r", "camera_info:=/camera/camera_info"]
    for p in params:
        cmd += ["-p", p]
    # own process group, so stopping it also stops the node under "ros2 run"
    return subprocess.Popen(cmd, start_new_session=True)


class PalletDock(Node):
    def __init__(self):
        super().__init__("pallet_dock")
        self.set_parameters(
            [Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.tag_frame = self.declare_parameter("tag_frame", "pallet_tag").value
        # base_footprint-to-tag distance when fully inserted: tune this
        self.stop = self.declare_parameter("stop_distance", 0.47).value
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
        self.ok = False
        # safety limits for each drive leg
        self.leg = None          # (state, start time, odom distance, best s)
        self.odo = 0.0
        self.prev = None
        self.rear = {}           # latest rear ultrasonic ranges
        for name in ("ultrasonic_rear_left", "ultrasonic_rear_right"):
            self.create_subscription(
                Range, "/" + name,
                lambda m, n=name: self.rear.update({n: m.range}),
                qos_profile_sensor_data)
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
        if age > 0.5 or stamp.nanoseconds == self.last_stamp:
            return
        self.last_stamp = stamp.nanoseconds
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
        self.ok = text.startswith("Docked")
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

        now = self.get_clock().now().nanoseconds * 1e-9
        if self.prev:
            self.odo += math.hypot(rx - self.prev[0], ry - self.prev[1])
        self.prev = (rx, ry)
        if self.leg is None or self.leg[0] != self.state:
            limit_m = s - self.stop + 0.15 if self.state == "APPROACH" else 1.2
            self.leg = (self.state, now, self.odo, s, limit_m)
        _, t0, d0, best, limit_m = self.leg
        best = min(best, s)
        self.leg = (self.state, t0, d0, best, limit_m)
        self.get_logger().info(
            f"{self.state} s={s:.2f} lat={lat:.3f} "
            f"yaw={math.degrees(yaw_err):.1f} driven={self.odo - d0:.2f}",
            throttle_duration_sec=1.0)
        if self.odo - d0 > limit_m or now - t0 > 60.0:
            self.finish("SAFETY STOP: drive limit reached without arriving")
            return
        if self.state == "APPROACH" and s > best + 0.15:
            self.finish("SAFETY STOP: moving away from the tag")
            return
        if self.state == "APPROACH":
            if not self.rear:
                self.get_logger().warn("No rear ultrasonic data",
                                       throttle_duration_sec=5.0)
            elif min(self.rear.values()) < 0.25:
                self.send()  # wait until the way behind is clear
                self.get_logger().warn("Obstacle behind, waiting",
                                       throttle_duration_sec=2.0)
                return

        if self.state == "APPROACH":
            # fork tips reach the pallet face at about s = 0.92
            inside = s < 0.98
            limit = (0.022, 0.05) if inside else (0.015, 0.035)
            bad = abs(lat) > limit[0] or abs(yaw_err) > limit[1]
            if s < 1.02 and bad:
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
            if s > 1.5:
                self.state = "APPROACH"
                return
            tx, ty = px + nx * (s + 0.35), py + ny * (s + 0.35)
            err = wrap(math.atan2(ty - ry, tx - rx) - yaw)
            v = 0.08

        if abs(err) > 0.5:  # badly off: turn on the spot first
            v = 0.0
        wmax = 0.3
        if s < 0.98:  # forks in the pockets: barely steer, never pivot
            wmax = 0.04
            v = -0.04 if self.state == "APPROACH" else 0.04
            if self.state == "RETRY":
                err = 0.0
        self.send(v, max(-wmax, min(wmax, 1.2 * err)))


def main():
    rclpy.init()
    node = PalletDock()
    detector = start_detector(node.tag_frame)
    try:
        while rclpy.ok() and node.state != "DONE":
            if detector.poll() is not None:
                node.finish("apriltag_node stopped, see its error above")
                break
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        if detector.poll() is None:
            os.killpg(detector.pid, signal.SIGINT)
        if rclpy.ok():
            node.send()
            node.destroy_node()
            rclpy.shutdown()
    sys.exit(0 if node.ok else 1)


if __name__ == "__main__":
    main()