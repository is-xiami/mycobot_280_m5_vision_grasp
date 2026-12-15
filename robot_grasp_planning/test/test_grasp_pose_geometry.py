# Copyright 2026 xiami
# SPDX-License-Identifier: Apache-2.0

"""Unit tests for the analytic grasp/place pose geometry."""
import math

from robot_grasp_planning.grasp_pose_generator import (
    build_plan, DEFAULTS, top_down_orientation_xyzw,
)


def rotation_matrix(quaternion_xyzw):
    """Convert an xyzw quaternion into a 3x3 rotation matrix."""
    x, y, z, w = quaternion_xyzw
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ]


def transform_direction(quaternion_xyzw, direction):
    """Apply a quaternion rotation to one direction vector."""
    matrix = rotation_matrix(quaternion_xyzw)
    return [sum(row[i] * direction[i] for i in range(3)) for row in matrix]


def test_tool_z_points_down_and_pad_axis_keeps_x():
    """The top-down orientation maps +Z down and +X along world +X."""
    quaternion = top_down_orientation_xyzw(0.0)
    assert transform_direction(quaternion, [0, 0, 1]) == [0, 0, -1]
    x_axis = transform_direction(quaternion, [1, 0, 0])
    assert all(abs(a - b) < 1e-9 for a, b in zip(x_axis, [1, 0, 0]))


def test_yaw_rotates_pad_axis_about_world_z():
    """A 90 degree grasp yaw rotates the pad axis onto world +Y."""
    quaternion = top_down_orientation_xyzw(math.pi / 2)
    x_axis = transform_direction(quaternion, [1, 0, 0])
    assert all(abs(a - b) < 1e-9 for a, b in zip(x_axis, [0, 1, 0]))
    assert transform_direction(quaternion, [0, 0, 1]) == [0, 0, -1]


def test_plan_offsets_follow_configured_distances():
    """Grasp, lift, retreat and place heights match the configuration."""
    config = dict(DEFAULTS, grasp_yaw_rad=0.0, place_center_m=[0.10, 0.10, -0.015])
    plan = build_plan([0.16, -0.16, -0.015], config, stamp_s=12.5)
    assert plan['grasp']['position_m'] == [0.16, -0.16, -0.007]
    assert plan['pregrasp']['position_m'] == [0.16, -0.16, 0.065]
    assert plan['lift']['position_m'] == [0.16, -0.16, 0.065]
    assert plan['retreat']['position_m'] == [0.16, -0.16, 0.145]
    assert plan['place_pregrasp']['position_m'] == [0.10, 0.10, 0.065]
    assert plan['place_release']['position_m'] == [0.10, 0.10, -0.007]
    assert plan['place_retreat']['position_m'] == [0.10, 0.10, 0.145]
    assert plan['gripper_open_rad'] > plan['gripper_close_rad']
