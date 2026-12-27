#!/usr/bin/env python3
"""Reverse toward a camera-visible AprilTag with an OpenCV fail-safe controller."""

import cv2
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Twist
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


class AprilTagReverseController(Node):
    """Detect one AprilTag from the camera and command bounded reverse velocity."""

    def __init__(self):
        super().__init__('reverse_to_apriltag')
        self.declare_parameter('tag_id', 0)
        self.declare_parameter('tag_family', 'DICT_APRILTAG_36h11')
        self.declare_parameter('tag_size', 0.16)
        self.declare_parameter('image_topic', '/camera/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('target_distance', 0.45)
        self.declare_parameter('distance_tolerance', 0.04)
        self.declare_parameter('reverse_speed', 0.10)
        self.declare_parameter('steering_gain', 1.2)
        self.declare_parameter('max_angular_speed', 0.45)
        self.declare_parameter('detection_timeout', 0.5)

        self.tag_id = int(self.get_parameter('tag_id').value)
        self.tag_size = float(self.get_parameter('tag_size').value)
        self.target_distance = float(self.get_parameter('target_distance').value)
        self.distance_tolerance = float(self.get_parameter('distance_tolerance').value)
        self.reverse_speed = abs(float(self.get_parameter('reverse_speed').value))
        self.steering_gain = float(self.get_parameter('steering_gain').value)
        self.max_angular_speed = abs(float(self.get_parameter('max_angular_speed').value))
        self.detection_timeout = float(self.get_parameter('detection_timeout').value)
        if self.tag_size <= 0.0:
            raise ValueError('tag_size must be positive and expressed in metres.')

        family_name = str(self.get_parameter('tag_family').value)
        if not hasattr(cv2.aruco, family_name):
            raise ValueError(f'Unknown OpenCV AprilTag family {family_name!r}.')
        self.dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, family_name))
        self.detector_parameters = cv2.aruco.DetectorParameters_create()
        self.camera_matrix = None
        self.distortion = None
        self.bridge = CvBridge()
        self.last_detection_time = None
        self.latest_tvec = None
        self.complete = False
        self.timeout_reported = False

        self.command_publisher = self.create_publisher(
            Twist, str(self.get_parameter('cmd_vel_topic').value), 10
        )
        self.info_subscription = self.create_subscription(
            CameraInfo, str(self.get_parameter('camera_info_topic').value),
            self._camera_info_callback, 1
        )
        self.image_subscription = self.create_subscription(
            Image, str(self.get_parameter('image_topic').value), self._image_callback, 1
        )
        self.timer = self.create_timer(0.05, self._control_step)
        self.get_logger().info(
            f'Waiting for AprilTag {self.tag_id} ({family_name}) on '
            f'{self.get_parameter("image_topic").value}. Ctrl-C stops immediately.'
        )

    def _camera_info_callback(self, message):
        matrix = np.asarray(message.k, dtype=np.float64).reshape((3, 3))
        if matrix[0, 0] <= 0.0 or matrix[1, 1] <= 0.0:
            self.get_logger().warn('Ignoring camera info with invalid focal lengths.')
            return
        self.camera_matrix = matrix
        self.distortion = np.asarray(message.d, dtype=np.float64)

    def _image_callback(self, message):
        if self.camera_matrix is None or self.complete:
            return
        try:
            image = self.bridge.imgmsg_to_cv2(message, desired_encoding='bgr8')
        except CvBridgeError as error:
            self.get_logger().warn(f'Cannot convert camera image: {error}')
            return
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = cv2.aruco.detectMarkers(
            gray, self.dictionary, parameters=self.detector_parameters
        )
        if ids is None:
            return
        for index, found_id in enumerate(ids.flatten()):
            if int(found_id) != self.tag_id:
                continue
            _, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
                [corners[index]], self.tag_size, self.camera_matrix, self.distortion
            )
            self.latest_tvec = tvecs[0][0]
            self.last_detection_time = self.get_clock().now()
            self.timeout_reported = False
            return

    def _publish_stop(self):
        self.command_publisher.publish(Twist())

    def _control_step(self):
        if self.complete or self.last_detection_time is None:
            self._publish_stop()
            return
        age = (self.get_clock().now() - self.last_detection_time).nanoseconds / 1e9
        if age > self.detection_timeout:
            self._publish_stop()
            if not self.timeout_reported:
                self.get_logger().warn('AprilTag detection timed out; robot stopped.')
                self.timeout_reported = True
            return

        # Camera optical frame: x is image-right; z is forward from camera.
        lateral_error = float(self.latest_tvec[0])
        forward_distance = float(self.latest_tvec[2])
        if forward_distance <= 0.0:
            self._publish_stop()
            self.get_logger().warn('AprilTag has invalid forward distance; robot stopped.')
            return
        if forward_distance <= self.target_distance + self.distance_tolerance:
            self._publish_stop()
            self.complete = True
            self.get_logger().info(
                f'Dock distance reached ({forward_distance:.3f} m). Robot stopped.'
            )
            return

        command = Twist()
        command.linear.x = -self.reverse_speed
        correction = self.steering_gain * (lateral_error / forward_distance)
        command.angular.z = max(-self.max_angular_speed, min(self.max_angular_speed, correction))
        self.command_publisher.publish(command)

    def destroy_node(self):
        self._publish_stop()
        return super().destroy_node()


def main():
    rclpy.init()
    node = None
    try:
        node = AprilTagReverseController()
        rclpy.spin(node)
    except (KeyboardInterrupt, ValueError) as error:
        if not isinstance(error, KeyboardInterrupt):
            print(f'AprilTag docking setup failed: {error}')
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
