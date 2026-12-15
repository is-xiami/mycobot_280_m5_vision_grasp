# Copyright 2026 xiami
# SPDX-License-Identifier: Apache-2.0

"""
Randomized pick-and-place benchmark for the grasp/place packages.

Gazebo ground truth is read with the ``gz`` CLI after each trial and is used
only for scoring.  It is never published to /grasp_plan or /grasp_executor.
"""
import json
import math
from pathlib import Path
import random
import re
import subprocess
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

DEFAULTS = {
    'trials': 30,
    'random_seed': 20261215,
    'output_path': '/home/xiami/ROS/mycobot_280_m5/work/phase2/benchmark_results.json',
    'cube_model': 'red_cube',
    'world_name': 'default',
    'cube_center_z_m': 0.765,
    'base_origin_world_m': [0.30, 0.0],
    'sample_x_range_m': [0.155, 0.185],
    'sample_y_range_m': [-0.175, -0.145],
    'sample_yaw_range_rad': [-0.15, 0.15],
    'place_target_world_m': [0.40, 0.10],
    'place_tolerance_m': 0.035,
    'rest_z_tolerance_m': 0.02,
    'detection_match_tolerance_m': 0.015,
    'perception_wait_s': 8.0,
    'max_pose_retries': 2,
    'settle_after_set_pose_s': 2.0,
    'settle_before_start_s': 1.0,
    'settle_after_result_s': 2.0,
    'result_timeout_s': 360.0,
    'startup_delay_s': 5.0,
}


def parse_pose_xyz(text):
    """Return the translation of the last pose printed by ``gz model``."""
    matches = re.findall(r'\[([-\d.]+) ([-\d.]+) ([-\d.]+)\]', text)
    if len(matches) < 2:
        return None
    return [float(value) for value in matches[-2]]


class GraspBenchmark(Node):
    """Drive the executor trial by trial and score with Gazebo ground truth."""

    def __init__(self):
        """Load trial parameters and open the command/result endpoints."""
        super().__init__('grasp_benchmark')
        for name, value in DEFAULTS.items():
            self.declare_parameter(name, value)
        self.config = {name: self.get_parameter(name).value for name in DEFAULTS}
        self.command_pub = self.create_publisher(String, '/grasp_executor/command', 10)
        self.incoming = []
        self.create_subscription(String, '/grasp_result', self.on_result, 10)
        self.detections = []
        self.create_subscription(String, '/perception/detection', self.on_detection, 10)
        self.results = []

    def on_result(self, message):
        """Queue one executor result."""
        try:
            self.incoming.append(json.loads(message.data))
        except json.JSONDecodeError:
            self.incoming.append({'success': False, 'error': 'malformed result'})

    def on_detection(self, message):
        """Remember the perceived centre with its arrival time."""
        try:
            center = [float(v) for v in json.loads(message.data)['center_m']]
        except (KeyError, TypeError, ValueError, json.JSONDecodeError):
            return
        self.detections.append((time.monotonic(), center))

    def wait_detection(self, sample, timeout_s):
        """Wait for a detection consistent with the requested cube position."""
        tolerance = float(self.config['detection_match_tolerance_m'])
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            for _, center in self.detections:
                if math.hypot(center[0] - sample['x'], center[1] - sample['y']) < tolerance:
                    return center
        return None

    def pump(self, seconds):
        """Spin the node for a wall-clock duration."""
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_result(self, timeout_s):
        """Spin until one executor result arrives or the timeout expires."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.incoming:
                return self.incoming.pop(0)
        return None

    def set_cube_pose(self, world_xyz, yaw):
        """Move the simulated cube; randomization/evaluation only."""
        request = (
            'name: "' + self.config['cube_model'] + '", '
            'position: {x: %.6f, y: %.6f, z: %.6f}, '
            'orientation: {x: 0.0, y: 0.0, z: %.9f, w: %.9f}'
        ) % (
            world_xyz[0], world_xyz[1], world_xyz[2],
            math.sin(yaw / 2.0), math.cos(yaw / 2.0),
        )
        command = [
            'gz', 'service',
            '-s', '/world/' + str(self.config['world_name']) + '/set_pose',
            '--reqtype', 'gz.msgs.Pose', '--reptype', 'gz.msgs.Boolean',
            '--timeout', '3000', '--req', request,
        ]
        try:
            completed = subprocess.run(
                command, capture_output=True, text=True, timeout=20,
            )
        except subprocess.TimeoutExpired:
            return False, 'set_pose timeout'
        if completed.returncode != 0:
            return False, completed.stderr.strip() or 'set_pose failed'
        if 'data: true' not in completed.stdout:
            return False, completed.stdout.strip() or 'set_pose rejected'
        return True, None

    def cube_world(self):
        """Read the cube model pose (ground truth, evaluation only)."""
        try:
            completed = subprocess.run(
                ['gz', 'model', '-m', str(self.config['cube_model']), '-p'],
                capture_output=True, text=True, timeout=20,
            )
        except subprocess.TimeoutExpired:
            return None
        return parse_pose_xyz(completed.stdout)

    def run_trial(self, index, sample):
        """Run one trial and return its record."""
        record = {
            'trial': index + 1,
            'requested_g_base_m': [round(sample['x'], 4), round(sample['y'], 4)],
            'requested_yaw_rad': round(sample['yaw'], 4),
            'success': False,
        }
        world = [
            self.config['base_origin_world_m'][0] + sample['x'],
            self.config['base_origin_world_m'][1] + sample['y'],
            float(self.config['cube_center_z_m']),
        ]
        ok, error = self.set_cube_pose(world, sample['yaw'])
        record['cube_world_requested_m'] = [round(v, 4) for v in world]
        detected = None
        if ok:
            for attempt in range(int(self.config['max_pose_retries']) + 1):
                self.detections.clear()
                self.pump(float(self.config['settle_after_set_pose_s']))
                detected = self.wait_detection(
                    sample, float(self.config['perception_wait_s']),
                )
                record['perception_attempts'] = attempt + 1
                if detected is not None:
                    break
                if attempt < int(self.config['max_pose_retries']):
                    ok, error = self.set_cube_pose(world, sample['yaw'])
                    if not ok:
                        break
        if ok and detected is not None:
            record['detected_center_g_base_m'] = [round(v, 5) for v in detected]
            record['cube_world_before_m'] = self.cube_world()
            self.pump(float(self.config['settle_before_start_s']))
            self.incoming.clear()
            self.command_pub.publish(String(data='start'))
            started = time.monotonic()
            result = self.wait_result(float(self.config['result_timeout_s']))
            record['wall_s'] = round(time.monotonic() - started, 1)
            if result is None:
                record['failure_reason'] = 'result_timeout'
            else:
                record.update({
                    'executor_success': bool(result.get('success')),
                    'executor_error': result.get('error'),
                    'executor_steps': result.get('steps'),
                    'gripper_stall': result.get('gripper_stall'),
                    'closed_measured_rad': result.get('closed_measured_rad'),
                    'plan_stamp_s': result.get('plan_stamp_s'),
                    'home_error': result.get('home_error'),
                })
                self.pump(float(self.config['settle_after_result_s']))
                record['cube_world_after_m'] = self.cube_world()
                record['success'], record['failure_reason'] = self.score(record)
        elif ok:
            record['failure_reason'] = 'perception_not_found'
        else:
            record['failure_reason'] = 'set_pose_failed: ' + str(error)
        return record

    def score(self, record):
        """Combine executor outcome with measured cube pose."""
        if not record.get('executor_success'):
            steps = record.get('executor_steps') or []
            failed_after = steps[-1] if steps else 'setup'
            return False, 'executor_error_at_' + str(failed_after) + ': ' + str(
                record.get('executor_error'),
            )
        after = record.get('cube_world_after_m')
        if after is None:
            return False, 'ground_truth_unavailable'
        target = self.config['place_target_world_m']
        offset = math.hypot(after[0] - target[0], after[1] - target[1])
        record['place_offset_m'] = round(offset, 4)
        record['rest_height_error_m'] = round(
            after[2] - float(self.config['cube_center_z_m']), 4,
        )
        if abs(after[2] - float(self.config['cube_center_z_m'])) > float(
            self.config['rest_z_tolerance_m'],
        ):
            return False, 'cube_not_placed_at_rest_height'
        if offset > float(self.config['place_tolerance_m']):
            return False, 'cube_place_offset'
        return True, None

    def summarize(self):
        """Aggregate success rate and failure categories."""
        trials = len(self.results)
        successes = sum(1 for r in self.results if r['success'])
        reasons = {}
        for record in self.results:
            reason = record.get('failure_reason')
            if reason:
                reasons[reason] = reasons.get(reason, 0) + 1
        return {
            'trials': trials,
            'successes': successes,
            'success_rate': round(successes / trials, 4) if trials else 0.0,
            'failure_reasons': reasons,
            'random_seed': int(self.config['random_seed']),
            'sample_x_range_m': self.config['sample_x_range_m'],
            'sample_y_range_m': self.config['sample_y_range_m'],
            'sample_yaw_range_rad': self.config['sample_yaw_range_rad'],
            'place_target_world_m': self.config['place_target_world_m'],
            'place_tolerance_m': self.config['place_tolerance_m'],
        }

    def write(self, summary=None):
        """Persist trial records, and optionally the summary, as JSON."""
        payload = {'summary': summary, 'trials': self.results}
        Path(self.config['output_path']).write_text(
            json.dumps(payload, indent=2), encoding='utf-8',
        )

    def run(self):
        """Run all configured trials sequentially."""
        count = int(self.config['trials'])
        rng = random.Random(int(self.config['random_seed']))
        self.pump(float(self.config['startup_delay_s']))
        for index in range(count):
            sample = {
                'x': rng.uniform(*self.config['sample_x_range_m']),
                'y': rng.uniform(*self.config['sample_y_range_m']),
                'yaw': rng.uniform(*self.config['sample_yaw_range_rad']),
            }
            record = self.run_trial(index, sample)
            self.results.append(record)
            self.write()
            self.get_logger().info(json.dumps({
                'trial': record['trial'], 'success': record['success'],
                'reason': record.get('failure_reason'),
                'offset_m': record.get('place_offset_m'),
            }))
        summary = self.summarize()
        self.write(summary)
        self.get_logger().info('Benchmark summary: ' + json.dumps(summary))


def main(args=None):
    """Run the benchmark node to completion."""
    rclpy.init(args=args)
    node = GraspBenchmark()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
