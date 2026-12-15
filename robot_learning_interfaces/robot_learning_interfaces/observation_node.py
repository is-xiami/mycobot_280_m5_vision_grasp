# Copyright 2026 xiami
# SPDX-License-Identifier: Apache-2.0

"""Synchronize RGB-D and associate timestamped robot state and TF."""
from collections import Counter, deque
import json
import time

import message_filters
import numpy as np
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener

from .camera_interface import depth_meters, stamp_seconds, validate_images
from .robot_state_interface import RobotStateBuffer


def pose_dict(transform):
    """Represent a transform with explicit translation and quaternion order."""
    t, q = transform.transform.translation, transform.transform.rotation
    return {'xyz_m': [t.x, t.y, t.z], 'xyzw': [q.x, q.y, q.z, q.w]}


class ObservationNode(Node):
    """Provide a latest observation in memory and lightweight ROS metadata."""

    def __init__(self, node_name='observation_node'):
        """Create bounded subscriptions, TF cache and wall-clock diagnostics."""
        super().__init__(node_name)
        defaults = {
            'rgb_topic': '/camera/image', 'depth_topic': '/camera/depth_image',
            'info_topic': '/camera/camera_info', 'joint_topic': '/joint_states',
            'base_frame': 'g_base', 'tcp_frame': 'gripper_tcp',
            'sync_slop_s': 0.02, 'state_tolerance_s': 0.05,
            'pending_timeout_s': 2.0, 'depth_uint16_scale': 0.001,
        }
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.settings = {name: self.get_parameter(name).value for name in defaults}
        self.counts = Counter()
        self.pending = deque(maxlen=30)
        self.states = RobotStateBuffer()
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.latest_observation = None
        self.maximum_state_delta = 0.0
        self.maximum_sync_delta = 0.0
        self.started = time.monotonic()
        self.last_accepted_wall = None
        self.subscribers = [
            message_filters.Subscriber(
                self, kind, self.settings[topic], qos_profile=qos_profile_sensor_data,
            )
            for kind, topic in [(Image, 'rgb_topic'), (Image, 'depth_topic'),
                                (CameraInfo, 'info_topic')]
        ]
        self.synchronizer = message_filters.ApproximateTimeSynchronizer(
            self.subscribers, queue_size=30, slop=self.settings['sync_slop_s'],
        )
        self.synchronizer.registerCallback(self.synchronized)
        for index, subscriber in enumerate(self.subscribers):
            subscriber.registerCallback(
                lambda message, key='input_' + str(index): self.counts.update([key]),
            )
        self.joint_subscription = self.create_subscription(
            JointState, self.settings['joint_topic'], self.states.add,
            qos_profile_sensor_data,
        )
        self.observation_pub = self.create_publisher(String, '/robot/observation_metadata', 10)
        self.status_pub = self.create_publisher(String, '/robot/observation_status', 10)
        steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.process_timer = self.create_timer(0.02, self.process, clock=steady)
        self.status_timer = self.create_timer(1.0, self.status, clock=steady)

    def synchronized(self, rgb, depth, info):
        """Queue a synchronized tuple without blocking TF callbacks."""
        self.counts['synchronized'] += 1
        if len(self.pending) == self.pending.maxlen:
            self.counts['queue_overflow'] += 1
        self.pending.append((time.monotonic(), rgb, depth, info))

    def process(self):
        """Wait briefly for timestamped TF/state, then validate and expose observations."""
        for _ in range(len(self.pending)):
            queued, rgb, depth, info = self.pending.popleft()
            state = self.states.nearest(
                rgb.header.stamp, self.settings['state_tolerance_s'],
            )
            try:
                if state is None:
                    raise LookupError('No nearby joint state')
                stamp = rclpy.time.Time.from_msg(rgb.header.stamp)
                camera_tf = self.tf.lookup_transform(
                    self.settings['base_frame'], rgb.header.frame_id, stamp,
                )
                tcp_tf = self.tf.lookup_transform(
                    self.settings['base_frame'], self.settings['tcp_frame'], stamp,
                )
            except (LookupError, TransformException):
                if time.monotonic() - queued < self.settings['pending_timeout_s']:
                    self.pending.append((queued, rgb, depth, info))
                else:
                    self.counts['timestamp_state_or_tf_timeout'] += 1
                continue
            try:
                joints, delta = state
                if len(joints.name) != len(joints.position):
                    raise ValueError('Joint name/position lengths differ')
                if joints.velocity and len(joints.velocity) != len(joints.name):
                    raise ValueError('Joint velocity length differs')
                if not np.isfinite(list(joints.position) + list(joints.velocity)).all():
                    raise ValueError('Non-finite joint state')
                validate_images(rgb, depth, info)
                values = depth_meters(depth, self.settings['depth_uint16_scale'])
                finite = values[np.isfinite(values)]
                if not finite.size:
                    raise ValueError('Depth has no positive finite pixels')
            except ValueError as error:
                self.counts['invalid_data'] += 1
                self.get_logger().warning(str(error))
                continue
            joints, delta = state
            stamps = [stamp_seconds(m.header.stamp) for m in (rgb, depth, info)]
            spread = max(stamps) - min(stamps)
            self.maximum_state_delta = max(self.maximum_state_delta, abs(delta))
            self.maximum_sync_delta = max(self.maximum_sync_delta, spread)
            metadata = {
                'image_stamp_s': stamps[0], 'sync_spread_s': spread,
                'joint_delta_s': delta,
                'joint_stamp_s': stamp_seconds(joints.header.stamp),
                'base_frame': self.settings['base_frame'],
                'optical_frame': rgb.header.frame_id,
                'tcp_frame': self.settings['tcp_frame'],
                'camera_pose': pose_dict(camera_tf), 'tcp_pose': pose_dict(tcp_tf),
                'width': rgb.width, 'height': rgb.height,
                'depth_finite_fraction': float(finite.size / values.size),
                'depth_median_m': float(np.median(finite)),
                'joint_names': list(joints.name),
                'joint_positions': list(joints.position),
                'joint_velocities': list(joints.velocity),
            }
            self.latest_observation = {
                'rgb': rgb, 'depth_m': values, 'camera_info': info,
                'joint_state': joints, 'metadata': metadata,
            }
            self.observation_pub.publish(String(data=json.dumps(metadata, allow_nan=False)))
            self.counts['accepted'] += 1
            self.last_accepted_wall = time.monotonic()

    def status(self):
        """Publish bounded-window health and cumulative validation counters."""
        payload = {
            'wall_elapsed_s': time.monotonic() - self.started,
            'counts': dict(self.counts), 'pending': len(self.pending),
            'max_state_delta_s': self.maximum_state_delta,
            'max_sync_spread_s': self.maximum_sync_delta,
            'seconds_since_observation': (
                None if self.last_accepted_wall is None
                else time.monotonic() - self.last_accepted_wall
            ),
        }
        self.status_pub.publish(String(data=json.dumps(payload)))


def main(args=None):
    """Run the interface node until ROS shutdown."""
    rclpy.init(args=args)
    node = ObservationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
