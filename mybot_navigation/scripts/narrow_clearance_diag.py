#!/usr/bin/env python3
"""Live narrow-gap / aisle-centering diagnostic for Nav2.

IMPORTANT: local costmap is in `odom` (rolling). Clearance rays must use the
costmap `header.frame_id` pose — using map pose falsely reports TOO_NARROW.

Examples:
  python3 .../narrow_clearance_diag.py --once
  python3 .../narrow_clearance_diag.py --rate 2
  python3 .../narrow_clearance_diag.py --apply-centering
"""

from __future__ import annotations

import argparse
import ast
import math
import time
from typing import Optional, Tuple

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid, Path
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan, Range
from tf2_ros import Buffer, TransformListener


def _unwrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def _footprint_half_width(fp: str, default: float = 0.30) -> float:
    if not isinstance(fp, str) or not fp.strip().startswith('['):
        return default
    try:
        pts = ast.literal_eval(fp)
        return max(abs(float(p[1])) for p in pts)
    except Exception:
        return default


def _cost_at(grid: OccupancyGrid, wx: float, wy: float) -> int:
    res = grid.info.resolution
    ox = grid.info.origin.position.x
    oy = grid.info.origin.position.y
    i = int((wx - ox) / res)
    j = int((wy - oy) / res)
    if i < 0 or j < 0 or i >= grid.info.width or j >= grid.info.height:
        return 100
    return int(grid.data[j * grid.info.width + i])


def _ray_hit(
    grid: OccupancyGrid,
    x: float,
    y: float,
    yaw: float,
    max_r: float,
    thr: int,
) -> Optional[float]:
    res = grid.info.resolution
    d = res
    while d <= max_r + 1e-9:
        if _cost_at(grid, x + d * math.cos(yaw), y + d * math.sin(yaw)) >= thr:
            return d
        d += res
    return None


class NarrowClearanceDiag(Node):
    def __init__(self, args: argparse.Namespace):
        super().__init__('narrow_clearance_diag')
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)

        self.args = args
        self.buf = Buffer(cache_time=rclpy.duration.Duration(seconds=30.0))
        TransformListener(self.buf, self)

        self._state = {
            'nav': None,
            'safe': None,
            'plan': None,
            'local': None,
            'scan': None,
            'us': {},
        }

        be = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        latched = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
        )
        self.create_subscription(Clock, '/clock', lambda _m: None, be)
        self.create_subscription(Twist, '/cmd_vel_nav', self._on_nav, 10)
        self.create_subscription(Twist, '/cmd_vel_safe', self._on_safe, 10)
        self.create_subscription(Path, '/plan', self._on_plan, 10)
        self.create_subscription(OccupancyGrid, '/local_costmap/costmap', self._on_local, latched)
        self.create_subscription(LaserScan, '/scan_filtered', self._on_scan, be)
        for topic in (
            '/ultrasonic_front_left',
            '/ultrasonic_front_right',
            '/ultrasonic_side_left',
            '/ultrasonic_side_right',
        ):
            name = topic.rsplit('/', 1)[-1]
            self.create_subscription(
                Range, topic, lambda m, name=name: self._state['us'].__setitem__(name, m.range), be
            )

        self._half_w = 0.30
        self._infl = 0.10
        self._collision_on = True
        self._params_loaded = False

        if args.apply_centering:
            self._apply_centering_live()

        self.create_timer(max(0.2, 1.0 / max(args.rate, 0.1)), self._tick)

    def _on_nav(self, msg: Twist) -> None:
        self._state['nav'] = (msg.linear.x, msg.angular.z)

    def _on_safe(self, msg: Twist) -> None:
        self._state['safe'] = (msg.linear.x, msg.angular.z)

    def _on_plan(self, msg: Path) -> None:
        self._state['plan'] = msg

    def _on_local(self, msg: OccupancyGrid) -> None:
        self._state['local'] = msg

    def _on_scan(self, msg: LaserScan) -> None:
        self._state['scan'] = msg

    def _get_params(self, node_name: str, names: list) -> dict:
        cli = self.create_client(GetParameters, f'{node_name}/get_parameters')
        if not cli.wait_for_service(timeout_sec=1.5):
            return {}
        req = GetParameters.Request()
        req.names = names
        fut = cli.call_async(req)
        t0 = time.time()
        while not fut.done() and time.time() - t0 < 2.0:
            rclpy.spin_once(self, timeout_sec=0.05)
        out = {}
        if not fut.done() or fut.result() is None:
            return out
        for name, val in zip(names, fut.result().values):
            if val.type == ParameterType.PARAMETER_BOOL:
                out[name] = val.bool_value
            elif val.type == ParameterType.PARAMETER_INTEGER:
                out[name] = val.integer_value
            elif val.type == ParameterType.PARAMETER_DOUBLE:
                out[name] = val.double_value
            elif val.type == ParameterType.PARAMETER_STRING:
                out[name] = val.string_value
        return out

    def _set_params(
        self, node_name: str, doubles: dict = None, bools: dict = None, strings: dict = None
    ) -> None:
        cli = self.create_client(SetParameters, f'{node_name}/set_parameters')
        if not cli.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn(f'No set_parameters on {node_name}')
            return
        params = []
        for k, v in (doubles or {}).items():
            params.append(
                Parameter(
                    name=k,
                    value=ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(v)),
                )
            )
        for k, v in (bools or {}).items():
            params.append(
                Parameter(
                    name=k,
                    value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=bool(v)),
                )
            )
        for k, v in (strings or {}).items():
            params.append(
                Parameter(
                    name=k,
                    value=ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=str(v)),
                )
            )
        req = SetParameters.Request()
        req.parameters = params
        fut = cli.call_async(req)
        t0 = time.time()
        while not fut.done() and time.time() - t0 < 3.0:
            rclpy.spin_once(self, timeout_sec=0.05)
        self.get_logger().info(
            f'Set on {node_name}: doubles={doubles} bools={bools} strings={strings}'
        )

    def _apply_centering_live(self) -> None:
        """Soft centering: raise cost_travel, keep inflation low so ~0.85 m aisles stay open."""
        self.get_logger().info('Applying live narrow-aisle centering params...')
        # Exact drive-wheel outer width: 0.5776 m track + 0.040 m wheel width.
        fp = '[[0.12, 0.3088], [0.12, -0.3088], [-0.90, -0.3088], [-0.90, 0.3088]]'
        self._set_params('/planner_server', doubles={'GridBased.cost_travel_multiplier': 4.0})
        for node in ('/local_costmap/local_costmap', '/global_costmap/global_costmap'):
            self._set_params(
                node,
                doubles={
                    'inflation_layer.inflation_radius': 0.10,
                    'inflation_layer.cost_scaling_factor': 3.0,
                },
                strings={'footprint': fp},
            )
        self.get_logger().info('Centering applied. Re-send the Nav2 goal for a new path.')

    def _load_nav_params(self) -> None:
        local = self._get_params(
            '/local_costmap/local_costmap',
            ['footprint', 'inflation_layer.inflation_radius'],
        )
        if not local:
            local = self._get_params(
                '/global_costmap/global_costmap',
                ['footprint', 'inflation_layer.inflation_radius'],
            )
        ctrl = self._get_params(
            '/controller_server',
            [
                'FollowPath.use_collision_detection',
                'FollowPath.max_allowed_time_to_collision_up_to_carrot',
            ],
        )
        if 'footprint' in local:
            self._half_w = _footprint_half_width(local['footprint'], self._half_w)
        if 'inflation_layer.inflation_radius' in local:
            self._infl = float(local['inflation_layer.inflation_radius'])
        if 'FollowPath.use_collision_detection' in ctrl:
            self._collision_on = bool(ctrl['FollowPath.use_collision_detection'])
        self._params_loaded = True

    def _lookup(self, frame: str) -> Optional[Tuple[float, float, float]]:
        try:
            t = self.buf.lookup_transform(frame, 'base_footprint', rclpy.time.Time())
            x = t.transform.translation.x
            y = t.transform.translation.y
            q = t.transform.rotation
            yaw = math.atan2(2.0 * q.w * q.z, 1.0 - 2.0 * q.z * q.z)
            return x, y, yaw
        except Exception:
            return None

    def _scan_lateral(self, scan: LaserScan) -> Tuple[Optional[float], Optional[float], Optional[float]]:
        lefts, rights, fronts = [], [], []
        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r) or r < 0.05 or r > scan.range_max:
                continue
            a = _unwrap(scan.angle_min + i * scan.angle_increment)
            if abs(a) < math.radians(25):
                fronts.append(r)
            if math.radians(70) < a < math.radians(110):
                lefts.append(r * abs(math.sin(a)))
            if -math.radians(110) < a < -math.radians(70):
                rights.append(r * abs(math.sin(a)))
        return (
            min(fronts) if fronts else None,
            min(lefts) if lefts else None,
            min(rights) if rights else None,
        )

    def _tick(self) -> None:
        if not self._params_loaded:
            self._load_nav_params()

        grid = self._state['local']
        if grid is None:
            self.get_logger().warn('Waiting for /local_costmap/costmap...')
            return

        cmap_frame = grid.header.frame_id or 'odom'
        pose_cm = self._lookup(cmap_frame)
        pose_map = self._lookup('map')
        if pose_cm is None:
            self.get_logger().warn(f'Waiting for {cmap_frame}→base_footprint TF...')
            return
        x, y, yaw = pose_cm
        mx = my = None
        if pose_map is not None:
            mx, my, _ = pose_map

        under = _cost_at(grid, x, y)
        left90 = _ray_hit(grid, x, y, yaw + math.pi / 2, self.args.max_range, 90)
        right90 = _ray_hit(grid, x, y, yaw - math.pi / 2, self.args.max_range, 90)
        fwd90 = _ray_hit(grid, x, y, yaw, self.args.max_range, 90)
        left100 = _ray_hit(grid, x, y, yaw + math.pi / 2, self.args.max_range, 100)
        right100 = _ray_hit(grid, x, y, yaw - math.pi / 2, self.args.max_range, 100)

        scan_front = scan_left = scan_right = None
        if self._state['scan'] is not None:
            scan_front, scan_left, scan_right = self._scan_lateral(self._state['scan'])

        # Costmap gap from inscribed(90); physical gap prefers scan lateral.
        cost_gap = None if (left90 is None or right90 is None) else (left90 + right90)
        cost_offset = None if (left90 is None or right90 is None) else (right90 - left90)
        scan_gap = None if (scan_left is None or scan_right is None) else (scan_left + scan_right)
        scan_offset = None if (scan_left is None or scan_right is None) else (scan_right - scan_left)

        robot_w = 2.0 * self._half_w
        nav = self._state['nav']
        safe = self._state['safe']
        stopped = nav is None or (abs(nav[0]) < 0.02 and abs(nav[1]) < 0.05)

        plan = self._state['plan']
        plan_txt = 'none'
        has_plan = bool(plan is not None and plan.poses)
        if has_plan and mx is not None:
            bi = min(
                range(len(plan.poses)),
                key=lambda i: math.hypot(
                    plan.poses[i].pose.position.x - mx, plan.poses[i].pose.position.y - my
                ),
            )
            d = math.hypot(
                plan.poses[bi].pose.position.x - mx, plan.poses[bi].pose.position.y - my
            )
            pe = plan.poses[-1].pose.position
            plan_txt = f'n={len(plan.poses)} dist={d:.2f} end=({pe.x:.2f},{pe.y:.2f})'

        reasons = []
        if under >= 90:
            reasons.append(f'UNDER_ROBOT_COST={under} (in costmap frame {cmap_frame})')
        # Physical fit from lidar; costmap-only TOO_NARROW was often a frame bug.
        gap_for_fit = scan_gap if scan_gap is not None else cost_gap
        if gap_for_fit is not None and gap_for_fit < robot_w + 0.05:
            reasons.append(f'TOO_NARROW phys_gap={gap_for_fit:.2f}<width={robot_w:.2f}')
        offset = scan_offset if scan_offset is not None else cost_offset
        if offset is not None and abs(offset) > 0.08:
            side = 'LEFT' if offset > 0 else 'RIGHT'
            reasons.append(f'OFF_CENTER {offset:+.2f}m (robot {side} of aisle)')
        if stopped and not has_plan:
            reasons.append('IDLE_NO_PLAN (re-send Nav2 goal)')
        elif stopped and self._collision_on:
            reasons.append('NO_CMD + collision_detection ON')
        if nav is not None and safe is not None and (
            abs(nav[0] - safe[0]) > 0.05 or abs(nav[1] - safe[1]) > 0.1
        ):
            reasons.append('ULTRASONIC_GUARD modifying cmd')
        if not reasons:
            reasons.append('OK_OR_MOVING')

        def fmt(v):
            return 'None' if v is None else f'{v:.3f}'

        us = {
            k: (
                'inf'
                if (k in self._state['us'] and math.isinf(self._state['us'][k]))
                else (None if k not in self._state['us'] else round(self._state['us'][k], 3))
            )
            for k in (
                'ultrasonic_front_left',
                'ultrasonic_front_right',
                'ultrasonic_side_left',
                'ultrasonic_side_right',
            )
        }

        map_txt = 'None' if mx is None else f'({mx:.2f},{my:.2f})'
        print(
            f'map={map_txt} {cmap_frame}=({x:.2f},{y:.2f}) yaw={math.degrees(yaw):.0f}deg under={under} | '
            f'cost L90/R90/F90={fmt(left90)}/{fmt(right90)}/{fmt(fwd90)} '
            f'L100/R100={fmt(left100)}/{fmt(right100)} gap90={fmt(cost_gap)} | '
            f'scan F/L/R={fmt(scan_front)}/{fmt(scan_left)}/{fmt(scan_right)} '
            f'phys_gap={fmt(scan_gap)} need>={robot_w:.2f} | '
            f'nav={None if nav is None else (round(nav[0], 3), round(nav[1], 3))} '
            f'safe={None if safe is None else (round(safe[0], 3), round(safe[1], 3))} | '
            f'plan={plan_txt} | US={us} | '
            f'VERDICT={" ; ".join(reasons)}'
        )

        if self.args.once:
            raise SystemExit(0)


def main() -> None:
    parser = argparse.ArgumentParser(description='Narrow aisle clearance / centering diagnostic')
    parser.add_argument('--once', action='store_true', help='Print one sample and exit')
    parser.add_argument('--rate', type=float, default=2.0, help='Print rate Hz')
    parser.add_argument('--max-range', type=float, default=2.5, help='Ray length for costmap clearance')
    parser.add_argument(
        '--apply-centering',
        action='store_true',
        help='Live-set wheel-to-wheel footprint (half-width 0.3088 m), cost_travel=4.0, inflation=0.10 for aisle centering',
    )
    args, ros_args = parser.parse_known_args()

    rclpy.init(args=ros_args)
    node = NarrowClearanceDiag(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
