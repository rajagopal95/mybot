#!/usr/bin/env python3
"""Ultrasonic guard + sharp pivot assist for the forklift AMR.

Pipeline:
    Nav2 (/cmd_vel) -> ultrasonic_guard -> /cmd_vel_safe -> diff_drive

Behaviour
  * Pure rotate-to-heading (v≈0, w≠0) keeps yaw free (optional creep, never
    reverse). In-place spin stalls on this base without assist.
  * Driving forward/backward is scaled by front/rear ultrasonics.
  * Scale floors at min_scale — never hard-zero mid-path.
  * Side proximity slows linear only; yaw stays free.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range

GROUPS = {
    'front': ['ultrasonic_front_left', 'ultrasonic_front_right'],
    'rear': ['ultrasonic_rear_left', 'ultrasonic_rear_right'],
    'side': ['ultrasonic_side_left', 'ultrasonic_side_right'],
}


class UltrasonicGuard(Node):
    def __init__(self):
        super().__init__('ultrasonic_guard')
        defaults = {
            'input_topic': '/cmd_vel_raw',
            'output_topic': '/cmd_vel',
            'front_stop': 0.14,
            'front_slow': 0.40,
            'rear_stop': 0.14,
            'rear_slow': 0.40,
            'side_stop': 0.08,
            'stale_after': 0.5,
            'stop_on_stale': False,
            # Never hard-zero linear (mid-path freeze feel).
            'min_scale': 0.08,
            'pivot_assist': True,
            'pivot_w_min': 0.05,
            'pivot_v_eps': 0.02,
            # 0: never inject reverse creep.
            'pivot_creep': 0.0,
        }
        for key, value in defaults.items():
            self.declare_parameter(key, value)

        self.ranges = {}
        for names in GROUPS.values():
            for name in names:
                self.create_subscription(
                    Range, '/' + name,
                    lambda msg, n=name: self.on_range(n, msg),
                    qos_profile_sensor_data)

        self.pub = self.create_publisher(Twist, self.p('output_topic'), 10)
        self.create_subscription(Twist, self.p('input_topic'), self.on_cmd, 10)
        self.get_logger().info(
            f"guarding {self.p('input_topic')} -> {self.p('output_topic')} "
            f"(pivot_assist={'on' if self.p('pivot_assist') else 'off'})")

    def p(self, key):
        return self.get_parameter(key).value

    def on_range(self, name, msg):
        r = msg.range
        if math.isnan(r):
            return
        if r < msg.min_range:
            r = msg.min_range
        elif math.isinf(r) or r >= msg.max_range:
            r = math.inf
        self.ranges[name] = (r, self.get_clock().now())

    def group_min(self, group):
        now = self.get_clock().now()
        best = math.inf
        stale = False
        for name in GROUPS[group]:
            item = self.ranges.get(name)
            age = (now - item[1]).nanoseconds * 1e-9 if item else math.inf
            if age > self.p('stale_after'):
                stale = True
                continue
            best = min(best, item[0])
        return best, stale

    @staticmethod
    def scale(r, stop, slow, min_scale):
        if r <= stop:
            value = 0.0
        elif r >= slow:
            value = 1.0
        else:
            value = (r - stop) / (slow - stop)
        return max(min_scale, value)

    def on_cmd(self, cmd):
        v = cmd.linear.x
        w = cmd.angular.z
        pivoting = False
        min_scale = self.p('min_scale')

        if (self.p('pivot_assist') and
                abs(v) <= self.p('pivot_v_eps') and
                abs(w) >= self.p('pivot_w_min')):
            pivoting = True
            # Never inject reverse — yaw-only pivot.
            v = self.p('pivot_creep')

        k = 1.0
        reason = ''

        if v != 0.0:
            group = 'front' if v > 0.0 else 'rear'
            r, stale = self.group_min(group)
            k = self.scale(
                r, self.p(group + '_stop'), self.p(group + '_slow'), min_scale)
            reason = f'{group} {r:.2f} m'
            if stale and self.p('stop_on_stale'):
                k = min_scale
                reason = f'{group} sensor data stale'

            # Side proximity: slow linear only; never lock yaw while driving.
            if not pivoting:
                side, _ = self.group_min('side')
                if side <= self.p('side_stop'):
                    k = min(k, max(0.3, min_scale))
                    reason = f'side {side:.2f} m'
            else:
                k = 1.0
                v = 0.0

        out = Twist()
        out.linear.x = v * k
        out.linear.y = cmd.linear.y
        out.linear.z = cmd.linear.z
        out.angular.x = cmd.angular.x
        out.angular.y = cmd.angular.y
        # Keep yaw free while driving; only scale linear for side proximity.
        out.angular.z = w

        if pivoting:
            self.get_logger().info(
                f'sharp pivot assist: v={out.linear.x:.3f} w={out.angular.z:.3f}',
                throttle_duration_sec=2.0)
        if not pivoting and k <= min_scale + 1e-6 and abs(cmd.linear.x) > 1e-4:
            self.get_logger().warn(
                f'near object, creeping ({reason}), scale={k:.2f}',
                throttle_duration_sec=2.0)
        elif k < 1.0:
            self.get_logger().warn(
                f'limiting motion ({reason}), scale={k:.2f}',
                throttle_duration_sec=2.0)
        self.pub.publish(out)


def main():
    rclpy.init()
    node = UltrasonicGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
