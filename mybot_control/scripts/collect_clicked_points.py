#!/usr/bin/env python3
"""Save RViz /clicked_point locations as named Nav2 goals in points.yaml."""

import math
import os
import re
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import PointStamped
from rclpy.node import Node
from tf2_ros import Buffer, TransformException, TransformListener


VALID_NAMES = ('dock', 'load_station', 'sub_point', 'unload_point')
POINTS_FILE = '/home/raja/mybot_ws/src/mybot/mybot_control/config/points.yaml'


class ClickedPointCollector(Node):
    """Collect named RViz points in one continuous terminal session."""

    def __init__(self):
        super().__init__('clicked_point_collector')
        self.declare_parameter('yaml_file', POINTS_FILE)
        self.declare_parameter('map_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')

        self.yaml_file = Path(str(self.get_parameter('yaml_file').value)).expanduser()
        self.map_frame = str(self.get_parameter('map_frame').value)
        self.base_frame = str(self.get_parameter('base_frame').value)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.subscription = self.create_subscription(
            PointStamped, '/clicked_point', self._clicked_point_callback, 10
        )
        self.get_logger().info(
            'In RViz select "Publish Point" and click a location. The terminal will ask '
            f'for its name and save it to {self.yaml_file}. Press Ctrl-C when finished.'
        )

    def _current_yaw(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, rclpy.time.Time()
            )
        except TransformException as error:
            self.get_logger().warn(
                f'No {self.map_frame}->{self.base_frame} transform; saving yaw=0.0: {error}'
            )
            return 0.0

        q = transform.transform.rotation
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def _load_points(self):
        if not self.yaml_file.exists():
            return {'points': {}}
        with self.yaml_file.open(encoding='utf-8') as stream:
            data = yaml.safe_load(stream) or {}
        if not isinstance(data, dict) or not isinstance(data.get('points', {}), dict):
            raise ValueError(f'{self.yaml_file} must contain a top-level "points" mapping.')
        return data

    def _clicked_point_callback(self, message):
        if message.header.frame_id and message.header.frame_id != self.map_frame:
            self.get_logger().warn(
                f'Ignoring point in {message.header.frame_id!r}; set RViz Fixed Frame to {self.map_frame!r}.'
            )
            return

        point = {
            'x': round(message.point.x, 4),
            'y': round(message.point.y, 4),
            'yaw': round(self._current_yaw(), 4),
        }
        point_name = self._ask_point_name(point)
        if point_name is None:
            self.get_logger().info('Point discarded. Click another location when ready.')
            return

        data = self._load_points()
        points = data.setdefault('points', {})
        if point_name == 'sub_point':
            # Each new sub_point gets the next number, so none is overwritten.
            used = [int(m.group(1)) for key in points
                    if (m := re.fullmatch(r'sub_point_(\d+)', key))]
            point_name = f'sub_point_{max(used, default=0) + 1}'
        # A re-collected name moves to the end, so file order is collection order.
        points.pop(point_name, None)
        points[point_name] = point
        self.yaml_file.parent.mkdir(parents=True, exist_ok=True)
        temporary = self.yaml_file.with_suffix(self.yaml_file.suffix + '.tmp')
        with temporary.open('w', encoding='utf-8') as stream:
            yaml.safe_dump(data, stream, default_flow_style=False, sort_keys=False)
        os.replace(temporary, self.yaml_file)
        self.get_logger().info(
            f'Saved {point_name}: x={point["x"]:.4f}, y={point["y"]:.4f}, '
            f'yaw={point["yaw"]:.4f} rad in {self.yaml_file}. '
            'Click the next location when ready.'
        )

    @staticmethod
    def _ask_point_name(point):
        prompt = (
            f'Clicked x={point["x"]:.4f}, y={point["y"]:.4f}. Name it '
            f'({", ".join(VALID_NAMES)}; Enter to discard): '
        )
        while True:
            try:
                name = input(prompt).strip().lower().replace(' ', '_')
            except EOFError:
                return None
            if not name:
                return None
            if name in VALID_NAMES or re.fullmatch(r'sub_point_\d+', name):
                return name
            print(f'Invalid name. Choose one of: {", ".join(VALID_NAMES)}.')


def main():
    rclpy.init()
    node = None
    try:
        node = ClickedPointCollector()
        rclpy.spin(node)
    except (ValueError, yaml.YAMLError) as error:
        print(f'Point collection failed: {error}')
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()