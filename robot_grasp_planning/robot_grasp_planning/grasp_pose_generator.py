# Copyright 2026 xiami
# SPDX-License-Identifier: Apache-2.0

"""
Generate top-down grasp and place poses from a detected cube center.

The generator consumes /perception/detection (JSON in String) and publishes
/grasp_plan (JSON in String).  It only uses the perceived object centre and
configured geometry; simulator ground truth is deliberately not read here.
"""
import json
import math

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

DEFAULTS = {
    'base_frame': 'g_base',
    'object_size_m': 0.03,
    'pregrasp_distance_m': 0.08,
    'approach_distance_m': 0.008,
    'lift_distance_m': 0.08,
    'retreat_distance_m': 0.08,
    'grasp_yaw_rad': 0.0,
    'gripper_open_rad': 0.12,
    'gripper_close_rad': -0.33,
    'place_center_m': [0.10, 0.10, -0.015],
    'place_pregrasp_distance_m': 0.08,
    'place_approach_distance_m': 0.008,
    'place_retreat_distance_m': 0.08,
}


def top_down_orientation_xyzw(yaw_rad):
    """Return Rz(yaw) * Rx(pi): tool +Z points down, pad axis keeps +X."""
    half = yaw_rad / 2.0
    return [math.cos(half), math.sin(half), 0.0, 0.0]


def offset_pose(center, dz, orientation):
    """Build a pose dict at center + (0, 0, dz) with an explicit quaternion."""
    return {
        'position_m': [round(float(center[0]), 6), round(float(center[1]), 6),
                       round(float(center[2] + dz), 6)],
        'orientation_xyzw': [round(float(v), 9) for v in orientation],
    }


def build_plan(center, config, stamp_s=None):
    """Return pregrasp/approach/lift/place poses for one detected centre."""
    orientation = top_down_orientation_xyzw(config['grasp_yaw_rad'])
    place_center = config['place_center_m']
    plan = {
        'stamp_s': stamp_s,
        'frame_id': config['base_frame'],
        'object_center_m': [round(float(v), 6) for v in center],
        'object_size_m': float(config['object_size_m']),
        'orientation_xyzw': [round(float(v), 9) for v in orientation],
        'pregrasp': offset_pose(center, config['pregrasp_distance_m'], orientation),
        'grasp': offset_pose(center, config['approach_distance_m'], orientation),
        'lift': offset_pose(center, config['lift_distance_m'], orientation),
        'retreat': offset_pose(
            center, config['lift_distance_m'] + config['retreat_distance_m'], orientation,
        ),
        'place_center_m': [round(float(v), 6) for v in place_center],
        'place_pregrasp': offset_pose(
            place_center, config['place_pregrasp_distance_m'], orientation,
        ),
        'place_release': offset_pose(
            place_center, config['place_approach_distance_m'], orientation,
        ),
        'place_retreat': offset_pose(
            place_center,
            config['place_pregrasp_distance_m'] + config['place_retreat_distance_m'],
            orientation,
        ),
        'gripper_open_rad': float(config['gripper_open_rad']),
        'gripper_close_rad': float(config['gripper_close_rad']),
    }
    return plan


class GraspPoseGenerator(Node):
    """Republish every valid detection as a grasp plan."""

    def __init__(self):
        """Load geometry parameters and wire the detection/plan topics."""
        super().__init__('grasp_pose_generator')
        for name, value in DEFAULTS.items():
            self.declare_parameter(name, value)
        self.config = {name: self.get_parameter(name).value for name in DEFAULTS}
        self.plan_pub = self.create_publisher(String, '/grasp_plan', 10)
        self.detection_sub = self.create_subscription(
            String, '/perception/detection', self.on_detection, 10,
        )
        self.published = 0
        self.rejected = 0

    def on_detection(self, message):
        """Validate one detection message and publish its plan."""
        try:
            detection = json.loads(message.data)
            center = [float(v) for v in detection['center_m']]
            if len(center) != 3 or not all(math.isfinite(v) for v in center):
                raise ValueError('center_m must contain three finite values')
        except (KeyError, TypeError, ValueError, json.JSONDecodeError) as error:
            self.rejected += 1
            self.get_logger().warning(
                'Rejected detection: ' + str(error), throttle_duration_sec=5.0,
            )
            return
        frame_id = detection.get('frame_id', self.config['base_frame'])
        if frame_id != self.config['base_frame']:
            self.rejected += 1
            self.get_logger().warning(
                'Rejected detection in frame ' + str(frame_id), throttle_duration_sec=5.0,
            )
            return
        plan = build_plan(center, self.config, detection.get('stamp_s'))
        self.plan_pub.publish(String(data=json.dumps(plan)))
        self.published += 1
        if self.published == 1:
            self.get_logger().info(
                'First grasp plan at ' + json.dumps(plan['grasp']['position_m']),
            )


def main(args=None):
    """Run the grasp pose generator until shutdown."""
    rclpy.init(args=args)
    node = GraspPoseGenerator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
