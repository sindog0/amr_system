#!/usr/bin/env python3
"""Estimate rack B's desired base pose from its AprilTag and the front RGB camera."""

import math

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import PoseStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_geometry_msgs import do_transform_pose_stamped
from tf2_ros import Buffer, TransformException, TransformListener


class RackTagDetector(Node):
    def __init__(self):
        super().__init__('rack_tag_detector')
        self.bridge = CvBridge()
        self.info = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        aruco = cv2.aruco
        self.dictionary = aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h11)
        if hasattr(aruco, 'ArucoDetector'):
            self.parameters = aruco.DetectorParameters()
            self.parameters.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
            self.detect = aruco.ArucoDetector(self.dictionary, self.parameters).detectMarkers
        else:
            self.parameters = aruco.DetectorParameters_create()
            self.parameters.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX
            self.detect = lambda image: aruco.detectMarkers(
                image, self.dictionary, parameters=self.parameters)
        half = 0.10
        self.object_points = np.array([
            [-half, half, 0], [half, half, 0],
            [half, -half, 0], [-half, -half, 0],
        ], dtype=np.float64)
        self.last_sample = None
        self.publisher = self.create_publisher(PoseStamped, '/rack_b/dock_pose', 10)
        self.create_subscription(CameraInfo, '/camera/camera_info', self.update_info,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/image_raw', self.process_image,
                                 qos_profile_sensor_data)

    def update_info(self, info):
        self.info = info

    @staticmethod
    def optical_to_camera(vector):
        return np.array([vector[2], -vector[0], -vector[1]])

    def process_image(self, image):
        if self.info is None or (self.info.width, self.info.height) != (image.width, image.height):
            return
        stamp = Time.from_msg(image.header.stamp)
        if self.last_sample is not None and 0 <= (
                stamp.nanoseconds - self.last_sample.nanoseconds) < 80000000:
            return
        self.last_sample = stamp
        try:
            gray = self.bridge.imgmsg_to_cv2(image, desired_encoding='mono8')
            corners, ids, _ = self.detect(gray)
            if ids is None:
                return
            matches = np.flatnonzero(ids.ravel() == 12)
            if len(matches) != 1:
                return
            pixels = corners[matches[0]].reshape(4, 2).astype(np.float64)
            camera = np.asarray(self.info.k).reshape(3, 3)
            if not np.isfinite(camera).all() or camera[0, 0] <= 0 or camera[1, 1] <= 0:
                return
            distortion = np.asarray(self.info.d, dtype=np.float64)
            ok, rotation, translation = cv2.solvePnP(
                self.object_points, pixels, camera, distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok or not 0.15 < translation[2, 0] < 3.0:
                return
            projected, _ = cv2.projectPoints(
                self.object_points, rotation, translation, camera, distortion)
            if np.max(np.linalg.norm(projected.reshape(4, 2) - pixels, axis=1)) > 2.5:
                return
            normal = cv2.Rodrigues(rotation)[0][:, 2]
            forward = self.optical_to_camera(-normal)
            if forward[0] < 0.5:
                return
            forward[2] = 0.0
            forward /= np.linalg.norm(forward)
            # The tag is on the rack face at y=5.340. Stop 0.74 m in front of it.
            location = self.optical_to_camera(translation.ravel()) - 0.74 * forward
            pose = PoseStamped()
            pose.header = image.header
            # Gazebo publishes camera_link; optical vectors were converted above.
            pose.header.frame_id = 'camera_link'
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float, location)
            yaw = math.atan2(forward[1], forward[0])
            pose.pose.orientation.z = math.sin(yaw / 2)
            pose.pose.orientation.w = math.cos(yaw / 2)
            transform = self.tf_buffer.lookup_transform(
                'odom', pose.header.frame_id, stamp, timeout=Duration())
            dock = do_transform_pose_stamped(pose, transform)
            dock.pose.position.z = 0.0
            dock.header.stamp = image.header.stamp
            self.publisher.publish(dock)
        except (CvBridgeError, cv2.error, TransformException):
            # No usable image or time-aligned TF. A missing detection times out docking.
            return


def main():
    rclpy.init()
    node = RackTagDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
