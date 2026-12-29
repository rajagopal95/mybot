#!/usr/bin/env python3
"""Numbered menu for saved points, plus pallet pick-up, lift and drop."""

import math
import re
import subprocess
import time
from pathlib import Path

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Float64MultiArray
from tf2_ros import Buffer, TransformException, TransformListener


POINTS_FILE = '/home/raja/mybot_ws/src/mybot/mybot_control/config/points.yaml'
FORK_DOWN = 0.02    # slider value: bigger is lower
FORK_UP = -0.12


def route_to(names, points, target, here):
    """Points to visit, in file order (either direction), to reach target."""
    def gap(a, name):
        return math.hypot(a[0] - float(points[name]['x']),
                          a[1] - float(points[name]['y']))

    end = names.index(target)
    start = min(range(len(names)), key=lambda i: gap(here, names[i]))
    step = 1 if end >= start else -1
    route = names[start:end + step if end + step >= 0 else None:step]
    # skip the nearest point if the robot is on it or already past it
    if len(route) > 1:
        first = points[route[0]]
        leg = gap((float(first['x']), float(first['y'])), route[1])
        if gap(here, route[0]) < 0.3 or gap(here, route[1]) < leg:
            route = route[1:]
    return route


class SavedPointNavigator(Node):
    def __init__(self):
        super().__init__('saved_point_navigator')
        self.declare_parameter('yaml_file', POINTS_FILE)
        self.declare_parameter('action_name', 'navigate_to_pose')
        self.yaml_file = Path(str(self.get_parameter('yaml_file').value)).expanduser()
        self.action_client = ActionClient(
            self, NavigateToPose, str(self.get_parameter('action_name').value))
        self.fork_pub = self.create_publisher(
            Float64MultiArray, '/fork_position_controller/commands', 10)
        self.vel_pub = self.create_publisher(Twist, '/cmd_vel_safe', 10)
        self.fork = FORK_DOWN
        self.tf = Buffer()
        TransformListener(self.tf, self)

    def position(self):
        """Robot x, y on the map."""
        end = time.time() + 5.0
        fresh = time.time() + 1.0
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.time() < fresh:
                continue
            try:
                t = self.tf.lookup_transform('map', 'base_footprint', Time())
                return t.transform.translation.x, t.transform.translation.y
            except TransformException:
                pass
        raise RuntimeError('No map position. Is localisation running?')

    def load_points(self):
        try:
            with self.yaml_file.open(encoding='utf-8') as stream:
                data = yaml.safe_load(stream) or {}
        except FileNotFoundError as error:
            raise ValueError(f'Could not find {self.yaml_file}.') from error
        points = data.get('points') if isinstance(data, dict) else None
        if not isinstance(points, dict):
            raise ValueError(f'{self.yaml_file} needs a top-level "points" mapping.')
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
        goal.pose.pose.position.x = float(point['x'])
        goal.pose.pose.position.y = float(point['y'])
        yaw = float(point['yaw'])
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.get_logger().info(f'Navigating to {name} (Ctrl-C cancels)')
        handle = self._wait(self.action_client.send_goal_async(goal))
        if not handle.accepted:
            raise RuntimeError(f'Nav2 rejected the {name!r} goal.')
        try:
            result = self._wait(handle.get_result_async())
        except KeyboardInterrupt:
            self._wait(handle.cancel_goal_async())
            raise RuntimeError('Goal cancelled.')
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'Navigation to {name!r} failed (status {result.status}).')
        self.get_logger().info(f'Arrived at {name}.')

    def _wait(self, future):
        while rclpy.ok() and not future.done():
            rclpy.spin_once(self, timeout_sec=0.1)
        return future.result()

    def move_fork(self, target):
        """Move the forks slowly so the pallet is not thrown off."""
        end = time.time() + 3.0
        while self.fork_pub.get_subscription_count() == 0:
            if time.time() > end:
                raise RuntimeError('Fork controller is not running.')
            time.sleep(0.1)
        start = self.fork
        for i in range(1, 41):
            self.fork = start + (target - start) * i / 40
            self.fork_pub.publish(Float64MultiArray(data=[self.fork]))
            time.sleep(0.1)

    def pick(self):
        if self.fork != FORK_DOWN:
            self.move_fork(FORK_DOWN)
        done = subprocess.run(['ros2', 'run', 'mybot_control', 'pallet_dock.py'])
        if done.returncode != 0:
            raise RuntimeError('Docking failed, forks not lifted.')
        self.move_fork(FORK_UP)
        self.get_logger().info('Pallet lifted. Check it in Gazebo.')

    def drop(self):
        """Lower the pallet, then drive forward about 0.6 m to pull the forks out."""
        self.move_fork(FORK_DOWN)
        msg = Twist()
        msg.linear.x = 0.06
        try:
            for _ in range(100):
                self.vel_pub.publish(msg)
                time.sleep(0.1)
        finally:
            self.vel_pub.publish(Twist())


def menu(names):
    print('\nPoints:')
    for number, name in enumerate(names, 1):
        print(f'  {number}. {name.replace("_", " ")}')
    print('Commands: all, pick, lift, lower, drop, reload, q')
    return input('Number, name or command: ').strip().lower().replace(' ', '_')


def main():
    rclpy.init()
    node = SavedPointNavigator()
    try:
        while rclpy.ok():
            points = node.load_points()
            names = list(points)   # file order is the route
            choice = menu(names)
            try:
                if choice in ('q', 'quit', 'exit'):
                    break
                if choice in ('', 'reload'):
                    continue
                if choice == 'pick':
                    node.pick()
                    continue
                if choice == 'lift':
                    node.move_fork(FORK_UP)
                    continue
                if choice == 'lower':
                    node.move_fork(FORK_DOWN)
                    continue
                if choice == 'drop':
                    node.drop()
                    continue
                if choice.isdecimal() and 1 <= int(choice) <= len(names):
                    choice = names[int(choice) - 1]
                if choice == 'all':
                    targets = names
                elif choice in names:
                    targets = route_to(names, points, choice, node.position())
                else:
                    print('No such number, name or command.')
                    continue
                print('Route: ' + ' -> '.join(targets))
                carrying = False
                for name in targets:
                    node.navigate(name, points[name])
                    if choice == 'all' and name == 'load_station':
                        node.pick()
                        carrying = True
                    elif choice == 'all' and name == 'unload_point' and carrying:
                        node.drop()
                        carrying = False
            except (RuntimeError, ValueError) as error:
                node.get_logger().error(str(error))
    except (ValueError, yaml.YAMLError) as error:
        node.get_logger().error(str(error))
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()