# Copyright 2026 xiami
# SPDX-License-Identifier: Apache-2.0

"""Detect a cube from synchronized sensor observations."""
import json

from geometry_msgs.msg import PoseStamped
import numpy as np
import rclpy
from robot_learning_interfaces.observation_node import ObservationNode
from std_msgs.msg import String

from .geometry import detect


class ObjectDetector(ObservationNode):
    """Reuse common image-time TF and state association."""

    def __init__(self):
        """Declare color/size settings and outputs."""
        super().__init__('object_detector')
        defaults = {
            'object_size_m': 0.03, 'min_area_px': 30,
            'hsv_lower': [0, 120, 80], 'hsv_upper': [10, 255, 255],
            'hsv_lower_wrap': [170, 120, 80], 'hsv_upper_wrap': [179, 255, 255],
            'min_depth_m': 0.1, 'max_depth_m': 2.0, 'top_band_m': 0.006,
            'min_top_extent_ratio': 0.75, 'max_top_extent_ratio': 1.3,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.config = {name: self.get_parameter(name).value for name in defaults}
        self.pose_pub = self.create_publisher(PoseStamped, '/perception/object_pose', 10)
        self.detection_pub = self.create_publisher(String, '/perception/detection', 10)
        self.last_stamp = None

    def process(self):
        """Segment each accepted RGB-D tuple once."""
        super().process()
        observation = self.latest_observation
        if observation is None:
            return
        metadata = observation['metadata']
        if metadata['image_stamp_s'] == self.last_stamp:
            return
        self.last_stamp = metadata['image_stamp_s']
        image = observation['rgb']
        rgb = np.ndarray(
            (image.height, image.width, 3), dtype=np.uint8, buffer=bytes(image.data),
            strides=(image.step, 3, 1),
        )
        if image.encoding == 'bgr8':
            rgb = rgb[:, :, ::-1]
        result = detect(
            rgb, observation['depth_m'], observation['camera_info'].k,
            metadata['camera_pose'], self.config,
        )
        if result is None:
            self.counts['object_not_found'] += 1
            return
        pose = PoseStamped()
        pose.header.stamp = image.header.stamp
        pose.header.frame_id = self.settings['base_frame']
        pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = result['center_m']
        pose.pose.orientation.w = 1.0
        self.pose_pub.publish(pose)
        result.update(stamp_s=self.last_stamp, frame_id=pose.header.frame_id)
        self.detection_pub.publish(String(data=json.dumps(result)))
        self.counts['object_detected'] += 1


def main(args=None):
    """Run the perception node."""
    rclpy.init(args=args)
    node = ObjectDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
