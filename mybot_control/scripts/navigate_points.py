#!/usr/bin/env python3
"""Interactive terminal navigator for the points saved in points.yaml."""

import math
import re
from pathlib import Path

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node


POINT_ORDER = ('dock', 'load_station', 'sub_point', 'unload_point')
POINTS_FILE = '/home/raja/mybot_ws/src/mybot/mybot_control/config/points.yaml'


def ordered_names(available):
    """Saved names in visiting order, with sub_point_1, sub_point_2, ... expanded."""
    names = []
    for base in POINT_ORDER:
        if base in available:
            names.append(base)
        if base == 'sub_point':
            numbered = [n for n in available if re.fullmatch(r'sub_point_\d+', n)]
            names += sorted(numbered, key=lambda n: int(n.rsplit('_', 1)[1]))
    return names


class SavedPointNavigator(Node):
    """Send named map-frame goals to Nav2, one at a time."""

    def __init__(self):
        super().__init__('saved_point_navigator')
        self.declare_parameter('yaml_file', POINTS_FILE)
        self.declare_parameter('action_name', 'navigate_to_pose')
        self.yaml_file = Path(str(self.get_parameter('yaml_file').value)).expanduser()
        self.action_client = ActionClient(
            self, NavigateToPose, str(self.get_parameter('action_name').value)
        )

    def load_points(self):
        try:
            with self.yaml_file.open(encoding='utf-8') as stream:
                data = yaml.safe_load(stream) or {}
        except FileNotFoundError as error:
            raise ValueError(f'Could not find {self.yaml_file}. Collect the points first.') from error
        points = data.get('points') if isinstance(data, dict) else None
        if not isinstance(points, dict):
            raise ValueError(f'{self.yaml_file} must contain a top-level "points" mapping.')
        return points

    def navigate(self, name, point):
        for field in ('x', 'y', 'yaw'):
            if field not in point:
                raise ValueError(f'Point {name!r} is missing {field!r}.')
        if not self.action_client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('Nav2 action server navigate_to_pose is unavailable.')

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(point['x'])
        goal.pose.pose.position.y = float(point['y'])
        yaw = float(point['yaw'])
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.get_logger().info(f'Navigating to {name}: x={point["x"]}, y={point["y"]}, yaw={yaw:.3f}')

        goal_handle = self._wait_future(
            self.action_client.send_goal_async(goal),
            'goal response',
        )
        if goal_handle is None:
            raise RuntimeError('Nav2 did not return a goal handle.')

        if not goal_handle.accepted:
            raise RuntimeError(f'Nav2 rejected the {name!r} goal.')
        result = self._wait_future(goal_handle.get_result_async(), 'navigation result')
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'Navigation to {name!r} failed (Nav2 status {result.status}).')
        self.get_logger().info(f'Arrived at {name}.')

    def _wait_future(self, future, description):
        while rclpy.ok() and not future.done():
            rclpy.spin_once(self, timeout_sec=0.1)
        if not future.done():
            raise RuntimeError(f'Stopped while waiting for {description}.')
        return future.result()


def choose_destination(available):
    options = ordered_names(available)
    print(f'Available points: {", ".join(options) or "none"}')
    return input('Go to dock, load station, sub point, unload point, all, reload, or quit: ').strip().lower().replace(' ', '_')


def main():
    rclpy.init()
    node = SavedPointNavigator()
    try:
        while rclpy.ok():
            points = node.load_points()
            choice = choose_destination(points)
            if choice in ('quit', 'q', 'exit'):
                break
            if choice == 'reload':
                continue
            if choice == 'all':
                targets = ordered_names(points)
            elif choice == 'sub_point':
                targets = [n for n in ordered_names(points) if n.startswith('sub_point')]
            else:
                targets = [choice]
            if not targets or any(name not in points for name in targets):
                print('That point is not saved in points.yaml.')
                continue
            for name in targets:
                node.navigate(name, points[name])
    except (RuntimeError, ValueError, yaml.YAMLError) as error:
        node.get_logger().error(str(error))
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()